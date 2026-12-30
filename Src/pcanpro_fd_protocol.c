#include <stdint.h>
#include <string.h>
#include "usbd_ctlreq.h"
#include "usbd_ioreq.h"
#include "pcanpro_can.h"
#include "pcan_usbpro_fw.h"
#include "pcanfd_usb_fw.h"
#include "pcanpro_timestamp.h"
#include "pcanpro_protocol.h"
#include "pcanpro_led.h"
#include "pcanpro_usbd.h"
#include "usb_device.h"

#ifndef MIN
#define MIN(a, b) (((a) < (b)) ? (a) : (b))
#endif

#define CAN_CHANNEL_MAX            (2u)
#define PCAN_USB_DATA_BUFFER_SIZE  (2048u)
#define PCAN_TX_REASM_BUFFER_SIZE  (512u)

struct pcan_usbfd_fw_info
{
  uint16_t  size_of;        /* sizeof this */
  uint16_t  type;           /* type of this structure */
  uint8_t   hw_type;        /* Type of hardware (HW_TYPE_xxx) */
  uint8_t   bl_version[3];  /* Bootloader version */
  uint8_t   hw_version;     /* Hardware version (PCB) */
  uint8_t   fw_version[3];  /* Firmware version */
  uint32_t  dev_id[2];      /* "device id" per CAN */
  uint32_t  ser_no;         /* S/N */
  uint32_t  flags;          /* special functions */
  uint8_t   unk[8];
} __attribute__ ((packed));

static struct
{
  uint32_t device_nr;
  uint32_t last_bus_load_update;
  uint32_t last_time_sync;
  uint32_t last_time_flush;
  uint8_t  can_drv_loaded;
  uint8_t  lin_drv_loaded;
  uint8_t  cal_enabled;
  uint8_t  fast_fwd;

  struct
  {
    /* config */
    uint8_t   silient;
    uint8_t   bus_active;
    uint8_t   loopback;
    uint8_t   err_mask;
    uint32_t  channel_nr;
    uint16_t  opt_mask;
    uint16_t  pending_tx_delay_us;

    uint8_t   led_is_busy;

    /* slow speed */
    struct ucan_timing_slow slow_br;
    /* can fd , data fast speed */
    struct ucan_timing_fast fast_br;

    /* clock */
    uint32_t can_clock;

    uint32_t nominal_qt;
    uint32_t data_qt;
    uint32_t tx_time_ns;
    uint32_t rx_time_ns;

    uint32_t bus_load;
  }
  can[CAN_CHANNEL_MAX];
}
pcan_device =
{
  .device_nr = 0xFFFFFFFFu,
  .cal_enabled = 1u,
  .fast_fwd = 0u,

  .can[0] =
  {
    .channel_nr = 0xFFFFFFFFu,
    .can_clock = 80000000u,
    .nominal_qt = 2000u,
    .data_qt = 500u,
  },
  .can[1] =
  {
    .channel_nr = 0xFFFFFFFFu,
    .can_clock = 80000000u,
    .nominal_qt = 2000u,
    .data_qt = 500u,
  },
};

static uint8_t resp_buffer[2][PCAN_USB_DATA_BUFFER_SIZE];
static uint8_t drv_load_packet[16];
static uint16_t data_pos = 0u;
static uint8_t data_buffer[PCAN_USB_DATA_BUFFER_SIZE];
static uint8_t tx_reasm_buf[CAN_CHANNEL_MAX][PCAN_TX_REASM_BUFFER_SIZE];
static uint16_t tx_reasm_len[CAN_CHANNEL_MAX];

static struct t_m2h_fsm resp_fsm[2] =
{
  [0] = {
    .state = 0u,
    .ep_addr = PCAN_USB_EP_CMDIN,
    .pdbuf = resp_buffer[0],
    .dbsize = PCAN_USB_DATA_BUFFER_SIZE,
  },
  [1] = {
    .state = 0u,
    .ep_addr = PCAN_USB_EP_MSGIN_CH1,
    .pdbuf = resp_buffer[1],
    .dbsize = PCAN_USB_DATA_BUFFER_SIZE,
  }
};

static int pcan_protocol_try_flush_data( void )
{
  if( data_pos == 0u )
    return 1;

  uint16_t flush_size = (uint16_t)( ( data_pos + 4u + 63u ) & ~63u );
  if( flush_size > (uint16_t)sizeof( data_buffer ) )
  {
    flush_size = (uint16_t)sizeof( data_buffer );
  }
  if( flush_size > data_pos )
  {
    memset( &data_buffer[data_pos], 0, (size_t)( flush_size - data_pos ) );
  }

  if( pcan_flush_data( &resp_fsm[1], data_buffer, (int)flush_size ) != 0 )
  {
    data_pos = 0u;
    pcan_device.last_time_flush = pcan_timestamp_us();
    return 1;
  }

  return 0;
}

void *pcan_data_alloc_buffer( uint16_t type, uint16_t size )
{
  uint16_t aligned_size = (uint16_t)( ( size + 3u ) & ~3u );
  if( (uint32_t)sizeof( data_buffer ) < ( (uint32_t)aligned_size + (uint32_t)data_pos + 4u ) )
  {
    if( pcan_protocol_try_flush_data() == 0 )
      return NULL;
    if( (uint32_t)sizeof( data_buffer ) < ( (uint32_t)aligned_size + (uint32_t)data_pos + 4u ) )
      return NULL;
  }

  struct ucan_msg *pmsg = (struct ucan_msg *)&data_buffer[data_pos];
  uint64_t ts = pcan_timestamp_us64();

  pmsg->size = aligned_size;
  pmsg->type = type;
  pmsg->ts_low = (uint32_t)ts;
  pmsg->ts_high = (uint32_t)( ts >> 32u );

  data_pos = (uint16_t)( data_pos + aligned_size );
  return pmsg;
}

/* low level requests */
uint8_t pcan_protocol_device_setup( USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req )
{
  switch( req->bRequest )
  {
    case USB_VENDOR_REQUEST_INFO:
      switch( req->wValue )
      {
        case USB_VENDOR_REQUEST_wVALUE_INFO_BOOTLOADER:
        {
          static struct pcan_usbpro_bootloader_info bli =
          {
            .ctrl_type = BOOTLOADER_INFO_STRUCT_TYPE,
            .version = { 2u, 1u, 0u, 0u },
            .day = 1u,
            .month = 1u,
            .year = 26u,
            .dummy = 0u,
            .serial_num_high = 0u,
            .serial_num_low = 1u,
            .hw_type = 0u,
            .hw_rev = 0u,
          };

          if( req->wLength == 0u )
          {
            USBD_CtlError( pdev, req );
            return (uint8_t)USBD_FAIL;
          }

          bli.serial_num_low = pcan_device.device_nr;
          uint16_t send_len = MIN( req->wLength, (uint16_t)sizeof( bli ) );
          return (uint8_t)USBD_CtlSendData( pdev, (uint8_t *)&bli, send_len );
        }

        case USB_VENDOR_REQUEST_wVALUE_INFO_FIRMWARE:
        {
          static struct pcan_usbfd_fw_info fwi =
          {
            .size_of = (uint16_t)sizeof( struct pcan_usbfd_fw_info ),
            .type = 2u,
            .hw_type = 1u,
#if ( PCAN_X6 == 1 )
            .bl_version = { 1u, 1u, 0u },
            .hw_version = 3u,
#else
            .bl_version = { 2u, 1u, 0u }, /* bootloader v > 2 support massstorage mode */
            .hw_version = 2u,
#endif
            .fw_version = { 3u, 2u, 0u },
            .dev_id[0] = 0xFFFFFFFFu,
            .dev_id[1] = 0xFFFFFFFFu,
            .ser_no = 0xFFFFFFFFu,
            .flags = 0x00000000u,
            .unk = {
              0x01u, /* cmd_out */
              0x81u, /* cmd_in */
              0x02u, /* write */
              0x03u, /* write */
              0x82u, /* read */
              0x00u,
              0x00u,
              0x00u
            }
          };

          if( req->wLength == 0u )
          {
            USBD_CtlError( pdev, req );
            return (uint8_t)USBD_FAIL;
          }

          /* windows/linux has different struct size; clamp to prevent OOB read */
          uint16_t send_len = MIN( req->wLength, (uint16_t)sizeof( fwi ) );
          fwi.size_of = send_len;
          fwi.dev_id[0] = pcan_device.can[0].channel_nr;
          fwi.dev_id[1] = pcan_device.can[1].channel_nr;
          fwi.ser_no = pcan_device.device_nr;
          return (uint8_t)USBD_CtlSendData( pdev, (uint8_t *)&fwi, send_len );
        }

        default:
          USBD_CtlError( pdev, req );
          return (uint8_t)USBD_FAIL;
      }

    case USB_VENDOR_REQUEST_FKT:
      switch( req->wValue )
      {
        case USB_VENDOR_REQUEST_wVALUE_SETFKT_BOOT:
          USBD_CtlError( pdev, req );
          return (uint8_t)USBD_FAIL;

        case USB_VENDOR_REQUEST_wVALUE_SETFKT_INTERFACE_DRIVER_LOADED:
        {
          uint16_t rx_len = MIN( req->wLength, (uint16_t)sizeof( drv_load_packet ) );
          memset( drv_load_packet, 0, sizeof( drv_load_packet ) );
          if( rx_len > 0u )
          {
            (void)USBD_CtlPrepareRx( pdev, drv_load_packet, rx_len );
          }
          else if( ( req->bmRequest & 0x1Fu ) != USB_REQ_RECIPIENT_INTERFACE )
          {
            (void)USBD_CtlSendStatus( pdev );
          }
          return (uint8_t)USBD_OK;
        }

        default:
          USBD_CtlError( pdev, req );
          return (uint8_t)USBD_FAIL;
      }

    case USB_VENDOR_REQUEST_ZERO:
      if( req->wLength == 0u )
      {
        if( ( req->bmRequest & 0x1Fu ) != USB_REQ_RECIPIENT_INTERFACE )
        {
          (void)USBD_CtlSendStatus( pdev );
        }
        return (uint8_t)USBD_OK;
      }
      USBD_CtlError( pdev, req );
      return (uint8_t)USBD_FAIL;

    default:
      USBD_CtlError( pdev, req );
      return (uint8_t)USBD_FAIL;
  }
}

void pcan_ep0_receive( void )
{
  if( drv_load_packet[0] == 0u )
  {
    (void)pcan_flush_ep( PCAN_USB_EP_MSGIN_CH1 );
    (void)pcan_flush_ep( PCAN_USB_EP_CMDIN );
    resp_fsm[0].state = 0u;
    resp_fsm[1].state = 0u;
    data_pos = 0u;
    memset( tx_reasm_len, 0, sizeof( tx_reasm_len ) );
    pcan_device.can_drv_loaded = drv_load_packet[1];
    pcan_led_set_mode( LED_STAT,
                       ( pcan_device.can_drv_loaded != 0u ) ? LED_MODE_BLINK_SLOW : LED_MODE_BLINK_FAST,
                       0xFFFFFFFFu );
  }
  else
  {
    pcan_device.lin_drv_loaded = drv_load_packet[1];
  }
}

int pcan_protocol_rx_frame( uint8_t channel, struct t_can_msg *pmsg )
{
  static const uint8_t pcan_fd_len2dlc[65] =
  {
     0,  1,  2,  3,  4,  5,  6,  7,  8,
     9,  9,  9,  9,
    10, 10, 10, 10,
    11, 11, 11, 11,
    12, 12, 12, 12,
    13, 13, 13, 13, 13, 13, 13, 13,
    14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14,
    15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15
  };

  if( ( channel >= CAN_CHANNEL_MAX ) || ( pmsg == NULL ) )
    return -1;

  uint8_t payload_len = ( pmsg->size > CAN_PAYLOAD_MAX_SIZE ) ? (uint8_t)CAN_PAYLOAD_MAX_SIZE : pmsg->size;
  struct ucan_rx_msg *pcan_msg = pcan_data_alloc_buffer(
      UCAN_MSG_CAN_RX, (uint16_t)( sizeof( struct ucan_rx_msg ) + payload_len ) );
  if( pcan_msg == NULL )
    return -1;

  if( ( pmsg->flags & MSG_FLAG_ECHO ) == 0u )
  {
    uint32_t nqt = pcan_device.can[channel].nominal_qt;
    uint32_t dqt = pcan_device.can[channel].data_qt;
    pcan_device.can[channel].rx_time_ns += pcan_can_msg_time( pmsg, nqt, dqt );
    if( pcan_device.can[channel].led_is_busy == 0u )
    {
      pcan_led_set_mode( ( channel != 0u ) ? LED_CH1_RX : LED_CH0_RX, LED_MODE_BLINK_FAST, 237u );
    }
  }

  pcan_msg->channel_dlc = (uint8_t)UCAN_MSG_CHANNEL_DLC( channel, pcan_fd_len2dlc[payload_len] );
  pcan_msg->client = 0u;
  pcan_msg->flags = 0u;
  pcan_msg->tag_low = 0u;
  pcan_msg->tag_high = 0u;

  if( ( pmsg->flags & MSG_FLAG_RTR ) != 0u )
    pcan_msg->flags |= UCAN_MSG_RTR;
  if( ( pmsg->flags & MSG_FLAG_EXT ) != 0u )
    pcan_msg->flags |= UCAN_MSG_EXT_ID;
  if( ( pmsg->flags & MSG_FLAG_FD ) != 0u )
  {
    pcan_msg->flags |= UCAN_MSG_EXT_DATA_LEN;
    if( ( pmsg->flags & MSG_FLAG_BRS ) != 0u )
      pcan_msg->flags |= UCAN_MSG_BITRATE_SWITCH;
    if( ( pmsg->flags & MSG_FLAG_ESI ) != 0u )
      pcan_msg->flags |= UCAN_MSG_ERROR_STATE_IND;
  }
  if( ( pmsg->flags & MSG_FLAG_SINGLE_SHOT ) != 0u )
    pcan_msg->flags |= UCAN_MSG_SINGLE_SHOT;

  if( ( pmsg->flags & MSG_FLAG_ECHO ) != 0u )
  {
    if( ( pmsg->flags & MSG_FLAG_ECHO_API ) != 0u )
      pcan_msg->flags |= UCAN_MSG_API_SRR;
    if( ( pmsg->flags & MSG_FLAG_ECHO_HW ) != 0u )
      pcan_msg->flags |= UCAN_MSG_HW_SRR;
    pcan_msg->client = pmsg->dummy;
    pcan_msg->tag_low = pmsg->tag_low;
    pcan_msg->tag_high = pmsg->tag_high;
  }

  pcan_msg->ts_low = pmsg->timestamp;
  pcan_msg->ts_high = pmsg->timestamp_hi;
  pcan_msg->can_id = pmsg->id;

  if( payload_len > 0u )
  {
    memcpy( pcan_msg->d, pmsg->data, payload_len );
  }
  if( pcan_device.fast_fwd != 0u )
  {
    (void)pcan_protocol_try_flush_data();
  }
  return 0;
}

int pcan_protocol_tx_frame_cb( uint8_t channel, struct t_can_msg *pmsg )
{
  if( ( channel >= CAN_CHANNEL_MAX ) || ( pmsg == NULL ) )
    return -1;

  if( ( pmsg->flags & MSG_FLAG_ECHO ) != 0u )
  {
    (void)pcan_protocol_rx_frame( channel, pmsg );
  }

  if( pcan_device.can[channel].led_is_busy == 0u )
  {
    pcan_led_set_mode( ( channel != 0u ) ? LED_CH1_TX : LED_CH0_TX, LED_MODE_BLINK_FAST, 237u );
  }

  uint32_t nqt = pcan_device.can[channel].nominal_qt;
  uint32_t dqt = pcan_device.can[channel].data_qt;
  pcan_device.can[channel].tx_time_ns += pcan_can_msg_time( pmsg, nqt, dqt );
  return 0;
}

int pcan_protocol_tx_frame( const struct ucan_tx_msg *pmsg, uint16_t msg_bytes )
{
  static const uint8_t pcan_fd_dlc2len[16] =
  {
    0u, 1u, 2u, 3u, 4u, 5u, 6u, 7u,
    8u, 12u, 16u, 20u, 24u, 32u, 48u, 64u
  };

  if( pmsg == NULL )
    return -1;

  uint8_t channel = UCAN_MSG_CHANNEL( pmsg );
  if( channel >= CAN_CHANNEL_MAX )
    return -1;

  uint8_t dlc = UCAN_MSG_DLC( pmsg );
  if( dlc >= 16u )
    return -1;

  struct t_can_msg msg = { 0 };
  msg.id = pmsg->can_id;

  /* CAN-FD frame */
  if( ( pmsg->flags & UCAN_MSG_EXT_DATA_LEN ) != 0u )
  {
    msg.flags |= MSG_FLAG_FD;
    if( ( pmsg->flags & UCAN_MSG_BITRATE_SWITCH ) != 0u )
      msg.flags |= MSG_FLAG_BRS;
    if( ( pmsg->flags & UCAN_MSG_ERROR_STATE_IND ) != 0u )
      msg.flags |= MSG_FLAG_ESI;

    msg.size = pcan_fd_dlc2len[dlc];
  }
  else
  {
    msg.size = ( dlc > 8u ) ? 8u : dlc;
  }

  if( ( msg.size > sizeof( msg.data ) ) ||
      ( (uint32_t)msg_bytes < (uint32_t)( sizeof( struct ucan_tx_msg ) + msg.size ) ) )
    return -1;

  if( ( pmsg->flags & UCAN_MSG_RTR ) != 0u )
    msg.flags |= MSG_FLAG_RTR;
  if( ( pmsg->flags & UCAN_MSG_EXT_ID ) != 0u )
    msg.flags |= MSG_FLAG_EXT;
  if( ( pmsg->flags & UCAN_MSG_SINGLE_SHOT ) != 0u )
    msg.flags |= MSG_FLAG_SINGLE_SHOT;
  if( ( pmsg->flags & UCAN_MSG_API_SRR ) != 0u )
    msg.flags |= MSG_FLAG_ECHO_API;
  if( ( pmsg->flags & UCAN_MSG_HW_SRR ) != 0u )
    msg.flags |= MSG_FLAG_ECHO_HW;
  if( ( msg.flags & MSG_FLAG_ECHO ) != 0u )
  {
    msg.dummy = pmsg->client;
    msg.tag_low = pmsg->tag_low;
    msg.tag_high = pmsg->tag_high;
  }

  if( msg.size > 0u )
  {
    memcpy( msg.data, pmsg->d, msg.size );
  }

  uint64_t ts64 = pcan_timestamp_us64();
  msg.timestamp = (uint32_t)ts64;
  msg.timestamp_hi = (uint32_t)( ts64 >> 32u );
  msg.tx_delay_us = pcan_device.can[channel].pending_tx_delay_us;
  pcan_device.can[channel].pending_tx_delay_us = 0u;

  (void)pcan_can_write( channel, &msg );
  return 0;
}

static int pcan_protocol_send_status( uint8_t channel, uint8_t status )
{
  struct ucan_status_msg *ps = pcan_data_alloc_buffer(
      UCAN_MSG_STATUS, (uint16_t)sizeof( struct ucan_status_msg ) );
  if( ps == NULL )
    return -1;

  ps->channel_p_w_b = (uint8_t)( ( channel & 0x0Fu ) | ( ( status & 0x0Fu ) << 4u ) );
  ps->unused[0] = 0u;
  ps->unused[1] = 0u;
  ps->unused[2] = 0u;
  return 0;
}

int pcan_protocol_set_baudrate( uint8_t channel, struct t_can_bitrate *pbitrate, struct t_can_bitrate *pdata_bitrate )
{
  struct t_can_bitrate *pcur;

  if( channel >= CAN_CHANNEL_MAX )
    return -1;

  if( pbitrate != NULL )
    pcur = pbitrate;
  else if( pdata_bitrate != NULL )
    pcur = pdata_bitrate;
  else
    return -1;

  uint32_t clk = pcan_device.can[channel].can_clock;
  uint32_t total_tq = 1u + (uint32_t)pcur->tseg1 + (uint32_t)pcur->tseg2;
  if( ( pcur->brp == 0u ) || ( total_tq <= 1u ) || ( clk == 0u ) )
    return -1;

  uint32_t bitrate = ( clk / pcur->brp ) / total_tq;
  if( bitrate == 0u )
    return -1;

  pcan_can_set_bitrate( channel, bitrate, ( pcur == pdata_bitrate ) ? 1 : 0 );

  if( pcur == pdata_bitrate )
  {
    pcan_device.can[channel].data_qt = 1000000000u / bitrate;
  }
  else
  {
    pcan_device.can[channel].nominal_qt = 1000000000u / bitrate;
  }

  return 0;
}

static void pcan_protocol_process_cmd( const uint8_t *ptr, uint16_t size )
{
  while( size >= sizeof( struct ucan_command ) )
  {
    struct ucan_command cmd;
    memcpy( &cmd, ptr, sizeof( cmd ) );

    uint16_t opcode = UCAN_CMD_OPCODE( &cmd );
    uint8_t channel = (uint8_t)UCAN_CMD_CHANNEL( &cmd );

    switch( opcode )
    {
      case UCAN_CMD_NOP:
        break;

      case UCAN_CMD_RESET_MODE:
        if( channel < CAN_CHANNEL_MAX )
        {
          pcan_device.can[channel].pending_tx_delay_us = 0u;
          pcan_can_set_bus_active( channel, 0u );
          pcan_device.can[channel].bus_active = 0u;

          /* update ISO mode only on inactive bus */
          uint8_t bus_iso_mode = ( pcan_device.can[channel].opt_mask & UCAN_OPTION_ISO_MODE ) != 0u;
          pcan_can_set_iso_mode( channel, bus_iso_mode );
        }
        break;

      case UCAN_CMD_NORMAL_MODE:
        if( channel < CAN_CHANNEL_MAX )
        {
          if( pcan_device.can[channel].silient != 0u )
          {
            pcan_can_set_silent( channel, 0u );
            pcan_device.can[channel].silient = 0u;
          }
          pcan_device.can[channel].bus_active = 1u;
          pcan_can_set_bus_active( channel, 1u );
          (void)pcan_protocol_send_status( channel, 0u );
        }
        break;

      case UCAN_CMD_LISTEN_ONLY_MODE:
        if( channel < CAN_CHANNEL_MAX )
        {
          pcan_can_set_silent( channel, 1u );
          pcan_can_set_bus_active( channel, 1u );
          pcan_device.can[channel].silient = 1u;
          pcan_device.can[channel].bus_active = 1u;
          (void)pcan_protocol_send_status( channel, 0u );
        }
        break;

      case UCAN_CMD_TIMING_SLOW:
        if( channel < CAN_CHANNEL_MAX )
        {
          struct ucan_timing_slow timing;
          struct t_can_bitrate br;
          memcpy( &timing, ptr, sizeof( timing ) );
          pcan_device.can[channel].slow_br = timing;

          br.brp = (uint16_t)( ( (uint32_t)timing.brp & (uint32_t)UCAN_TSLOW_BRP_MASK ) + 1u );
          br.tseg1 = (uint16_t)( ( (uint32_t)timing.tseg1 & (uint32_t)UCAN_TSLOW_TSEG1_MASK ) + 1u );
          br.tseg2 = (uint8_t)( ( (uint32_t)timing.tseg2 & (uint32_t)UCAN_TSLOW_TSEG2_MASK ) + 1u );
          br.sjw = (uint8_t)( ( (uint32_t)timing.sjw_t & (uint32_t)UCAN_TSLOW_SJW_MASK ) + 1u );

          (void)pcan_protocol_set_baudrate( channel, &br, NULL );
        }
        break;

      /* only for CAN-FD */
      case UCAN_CMD_TIMING_FAST:
        if( channel < CAN_CHANNEL_MAX )
        {
          struct ucan_timing_fast timing;
          struct t_can_bitrate br;
          memcpy( &timing, ptr, sizeof( timing ) );
          pcan_device.can[channel].fast_br = timing;

          br.brp = (uint16_t)( ( (uint32_t)timing.brp & (uint32_t)UCAN_TFAST_BRP_MASK ) + 1u );
          br.tseg1 = (uint16_t)( ( (uint32_t)timing.tseg1 & (uint32_t)UCAN_TFAST_TSEG1_MASK ) + 1u );
          br.tseg2 = (uint8_t)( ( (uint32_t)timing.tseg2 & (uint32_t)UCAN_TFAST_TSEG2_MASK ) + 1u );
          br.sjw = (uint8_t)( ( (uint32_t)timing.sjw & (uint32_t)UCAN_TFAST_SJW_MASK ) + 1u );

          (void)pcan_protocol_set_baudrate( channel, NULL, &br );
        }
        break;

      case UCAN_CMD_SET_STD_FILTER:
      case UCAN_CMD_FILTER_STD:
        if( channel < CAN_CHANNEL_MAX )
        {
          (void)pcan_can_set_filter_mask( channel, 0, 0, 0u, 0u );
        }
        break;

      case UCAN_CMD_TX_ABORT:
        if( channel < CAN_CHANNEL_MAX )
        {
          pcan_device.can[channel].pending_tx_delay_us = 0u;
          pcan_can_tx_abort( channel );
        }
        break;

      case UCAN_CMD_SET_EN_OPTION:
        if( channel < CAN_CHANNEL_MAX )
        {
          struct ucan_usb_option opt;
          memcpy( &opt, ptr, sizeof( opt ) );
          pcan_device.can[channel].opt_mask |= opt.ext_mask;
          if( ( opt.usb_mask & UCAN_USB_OPTION_CALIBRATION ) != 0u )
          {
            pcan_device.cal_enabled = 1u;
          }
          if( ( opt.usb_mask & UCAN_USB_OPTION_FAST_FWD ) != 0u )
          {
            pcan_device.fast_fwd = 1u;
          }
        }
        break;

      case UCAN_CMD_CLR_DIS_OPTION:
        if( channel < CAN_CHANNEL_MAX )
        {
          struct ucan_usb_option opt;
          memcpy( &opt, ptr, sizeof( opt ) );
          pcan_device.can[channel].opt_mask &= (uint16_t)( ~opt.ext_mask );
          if( ( opt.usb_mask & UCAN_USB_OPTION_CALIBRATION ) != 0u )
          {
            pcan_device.cal_enabled = 0u;
          }
          if( ( opt.usb_mask & UCAN_USB_OPTION_FAST_FWD ) != 0u )
          {
            pcan_device.fast_fwd = 0u;
          }
        }
        break;

      case UCAN_CMD_RX_BARRIER:
        if( channel < CAN_CHANNEL_MAX )
        {
          /* UCAN_STMSG_RB is bit 4 (0x10) of channel_p_w_b */
          (void)pcan_protocol_send_status( channel, 0x01u );
        }
        break;

      case UCAN_USB_CMD_CLK_SET:
        if( channel < CAN_CHANNEL_MAX )
        {
          struct ucan_usb_clock clk;
          memcpy( &clk, ptr, sizeof( clk ) );
          switch( clk.mode )
          {
            default:
            case UCAN_USB_CLK_80MHZ:
              pcan_device.can[channel].can_clock = 80000000u;
              break;
            case UCAN_USB_CLK_60MHZ:
              pcan_device.can[channel].can_clock = 60000000u;
              break;
            case UCAN_USB_CLK_40MHZ:
              pcan_device.can[channel].can_clock = 40000000u;
              break;
            case UCAN_USB_CLK_30MHZ:
              pcan_device.can[channel].can_clock = 30000000u;
              break;
            case UCAN_USB_CLK_24MHZ:
              pcan_device.can[channel].can_clock = 24000000u;
              break;
            case UCAN_USB_CLK_20MHZ:
              pcan_device.can[channel].can_clock = 20000000u;
              break;
          }
        }
        break;

      case UCAN_USB_CMD_LED_SET:
        if( channel < CAN_CHANNEL_MAX )
        {
          struct ucan_usb_led led;
          memcpy( &led, ptr, sizeof( led ) );
          pcan_device.can[channel].led_is_busy = led.mode;
          pcan_led_set_mode( channel, led.mode, 0xFFFFFFFFu );
        }
        break;

      case UCAN_USB_CMD_DEVID_SET:
        if( channel < CAN_CHANNEL_MAX )
        {
          struct ucan_usb_device_id devid;
          memcpy( &devid, ptr, sizeof( devid ) );
          pcan_device.can[channel].channel_nr = devid.device_id;
        }
        break;

      case 0x87: /* CAN FD ISO MODE, 0xff - enable, 0x55 - disable */
        break;

      case UCAN_CMD_END_OF_COLLECTION:
        return;

      case UCAN_CMD_RESERVED2:
      case UCAN_CMD_WR_ERR_CNT:
      case UCAN_CMD_SET_ERR_GEN1:
      case UCAN_CMD_SET_ERR_GEN2:
      case UCAN_CMD_DIS_ERR_GEN:
      case UCAN_CMD_SET_ERR_GEN_S:
      default:
        break;
    }

    size = (uint16_t)( size - sizeof( struct ucan_command ) );
    ptr += sizeof( struct ucan_command );
  }
}

void pcan_protocol_process_data( uint8_t ep, uint8_t *ptr, uint16_t size )
{
  if( ptr == NULL )
    return;

  if( ep == PCAN_USB_EP_CMDOUT )
  {
    pcan_protocol_process_cmd( ptr, size );
    return;
  }

  uint8_t ch;
  if( ep == PCAN_USB_EP_MSGOUT_CH1 )
  {
    ch = CAN_BUS_1;
  }
  else if( ep == PCAN_USB_EP_MSGOUT_CH2 )
  {
    ch = CAN_BUS_2;
  }
  else
  {
    return;
  }

  if( size > PCAN_TX_REASM_BUFFER_SIZE )
  {
    tx_reasm_len[ch] = 0u;
    return;
  }

  uint8_t *buf = tx_reasm_buf[ch];
  uint16_t len = tx_reasm_len[ch];

  if( ( (uint32_t)len + (uint32_t)size ) > PCAN_TX_REASM_BUFFER_SIZE )
  {
    len = 0u;
  }

  if( size > 0u )
  {
    memcpy( &buf[len], ptr, size );
    len = (uint16_t)( len + size );
  }

  uint16_t pos = 0u;
  uint8_t saw_endmark = 0u;

  while( (uint16_t)( len - pos ) >= 4u )
  {
    uint16_t msg_size = 0u;
    uint16_t msg_type = 0u;
    memcpy( &msg_size, &buf[pos], sizeof( msg_size ) );
    memcpy( &msg_type, &buf[pos + 2u], sizeof( msg_type ) );

    if( ( msg_size == 0u ) || ( msg_type == 0u ) ||
        ( msg_type == UCAN_CMD_END_OF_COLLECTION ) || ( msg_type == 0xFFFFu ) )
    {
      saw_endmark = 1u;
      break;
    }

    if( ( msg_size < 4u ) || ( msg_size > PCAN_TX_REASM_BUFFER_SIZE ) )
    {
      saw_endmark = 1u;
      break;
    }

    if( (uint16_t)( len - pos ) < msg_size )
      break;

    switch( msg_type )
    {
      case UCAN_MSG_CAN_TX:
        if( msg_size >= sizeof( struct ucan_tx_msg ) )
        {
          (void)pcan_protocol_tx_frame( (const struct ucan_tx_msg *)&buf[pos], msg_size );
        }
        break;

      case UCAN_MSG_CAN_TX_PAUSE:
        if( msg_size >= sizeof( struct ucan_tx_pause ) )
        {
          struct ucan_tx_pause pause;
          memcpy( &pause, &buf[pos], sizeof( pause ) );
          uint32_t next_delay = (uint32_t)pcan_device.can[ch].pending_tx_delay_us +
                                (uint32_t)UCAN_TXPAUSE_DELAY( pause.delay );
          pcan_device.can[ch].pending_tx_delay_us =
              ( next_delay > 0xFFFFu ) ? 0xFFFFu : (uint16_t)next_delay;
        }
        break;

      default:
        break;
    }

    pos = (uint16_t)( pos + msg_size );
  }

  if( ( saw_endmark != 0u ) || ( size < pcan_usb_get_mps() ) )
  {
    tx_reasm_len[ch] = 0u;
  }
  else
  {
    uint16_t rem = (uint16_t)( len - pos );
    if( ( rem > 0u ) && ( pos > 0u ) )
    {
      memmove( buf, &buf[pos], rem );
    }
    tx_reasm_len[ch] = rem;
  }
}

void pcan_protocol_init( void )
{
  memset( tx_reasm_len, 0, sizeof( tx_reasm_len ) );

  (void)pcan_can_init_ex( CAN_BUS_1, 500000u );
  (void)pcan_can_set_filter_mask( CAN_BUS_1, 0, 0, 0u, 0u );
  (void)pcan_can_init_ex( CAN_BUS_2, 500000u );
  (void)pcan_can_set_filter_mask( CAN_BUS_2, 0, 0, 0u, 0u );

  pcan_can_set_iso_mode( CAN_BUS_1, 0u );
  pcan_can_set_iso_mode( CAN_BUS_2, 0u );

  pcan_can_install_rx_callback( CAN_BUS_1, pcan_protocol_rx_frame );
  pcan_can_install_rx_callback( CAN_BUS_2, pcan_protocol_rx_frame );

  pcan_can_install_tx_callback( CAN_BUS_1, pcan_protocol_tx_frame_cb );
  pcan_can_install_tx_callback( CAN_BUS_2, pcan_protocol_tx_frame_cb );
}

void pcan_protocol_poll( void )
{
  uint32_t ts_ms = pcan_timestamp_millis();

  pcan_can_poll();
  (void)pcan_protocol_try_flush_data();

  /* timesync part */
  if( pcan_device.can_drv_loaded == 0u )
    return;

  /* update bus load each 250ms */
  if( (uint32_t)( ts_ms - pcan_device.last_bus_load_update ) >= 250u )
  {
    pcan_device.last_bus_load_update = ts_ms;
    for( uint8_t i = 0u; i < CAN_CHANNEL_MAX; i++ )
    {
      uint32_t total_ns = pcan_device.can[i].tx_time_ns + pcan_device.can[i].rx_time_ns;
      /* get bus in percents 0 - 100% */
      uint32_t pct = total_ns / ( 250000000u / 100u );
      pcan_device.can[i].bus_load = ( pct > 100u ) ? 100u : pct;

      pcan_device.can[i].tx_time_ns = 0u;
      pcan_device.can[i].rx_time_ns = 0u;
    }
  }

  if( (uint32_t)( ts_ms - pcan_device.last_time_sync ) < 1000u )
    return;

  pcan_device.last_time_sync = ts_ms;

  if( pcan_device.cal_enabled != 0u )
  {
    struct ucan_usb_ts_msg *pts = pcan_data_alloc_buffer(
        UCAN_USB_MSG_CALIBRATION, (uint16_t)sizeof( struct ucan_usb_ts_msg ) );
    if( pts == NULL )
      return;

    pts->usb_frame_index = pcan_usb_frame_number();
    pts->unused = 0u;
  }

  for( uint8_t i = 0u; i < CAN_CHANNEL_MAX; i++ )
  {
    if( ( pcan_device.can[i].opt_mask & UCAN_OPTION_BUSLOAD ) == 0u )
      continue;
    if( pcan_device.can[i].bus_active == 0u )
      continue;
    struct ucan_bus_load_msg *pbs = pcan_data_alloc_buffer(
        UCAN_MSG_BUSLOAD, (uint16_t)sizeof( struct ucan_bus_load_msg ) );
    if( pbs == NULL )
      return;

    pbs->channel = i;
    pbs->unused = 0u;
    /* 0 ... 100% => 0 ... 4095 */
    pbs->bus_load = (uint16_t)( ( pcan_device.can[i].bus_load * 4095u ) / 100u );
  }
}
