#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "board.h"
#include "hpm_soc.h"
#include "hpm_interrupt.h"

#ifndef BOARD_USB_BASE
#define BOARD_USB_BASE HPM_USB0
#endif
#ifndef BOARD_USB_IRQn
#define BOARD_USB_IRQn IRQn_USB0
#endif

#include "usbd_core.h"
#include "hpm_usbd_compat.h"
#include "pcan_usb_ids.h"
#include "pcanpro_usbd.h"
#include "pcanpro_can.h"
#include "pcanpro_protocol.h"
#include "pcan_usb_device.h"
#include "plin_protocol.h"

#define PCAN_USB_CONFIG_DESC_LEN      (111U)
#define PCAN_RX_RING_SLOTS            (16U)
#define PCAN_RX_BACKPRESSURE_MIN      (6U)
#define PCAN_CAN_TX_BACKPRESSURE_MIN  (36U)
#define PCAN_EP0_OUT_RING_SLOTS   (4U)
#define PCAN_TX_BOUNCE_SLOTS      (4U)
#define PCAN_TX_BOUNCE_SIZE       (2048U)

/* USB Descriptors (HS 512B + FS 64B, genuine Pro FD bInterfaceClass = 0x00) */
#define PCAN_CFG_DESC_BODY(desc_type, mps_lo, mps_hi)                                     \
  /* Configuration Descriptor */                                                          \
  0x09U, (desc_type), (uint8_t)(PCAN_USB_CONFIG_DESC_LEN & 0xFFU),                        \
  (uint8_t)(PCAN_USB_CONFIG_DESC_LEN >> 8U),                                              \
  0x02U,                                      /* bNumInterfaces: CAN-FD + LIN */          \
  0x01U,                                      /* bConfigurationValue */                   \
  USB_STRING_CONFIG_INDEX,                    /* iConfiguration */                        \
  0x80U,                                      /* bmAttributes: Bus-powered */             \
  0x78U,                                      /* MaxPower: 240 mA */                      \
  /* Interface 0: PCAN-USB Pro FD (CAN-FD) */                                             \
  0x09U, USB_DESCRIPTOR_TYPE_INTERFACE, 0x00U, 0x00U, 0x06U, 0x00U, 0x00U, 0x00U,         \
  USB_STRING_INTERFACE_INDEX,                                                             \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PCAN_USB_EP_CMDIN,      0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PCAN_USB_EP_CMDOUT,     0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PCAN_USB_EP_MSGIN_CH1,  0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PCAN_USB_EP_MSGOUT_CH1, 0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PCAN_USB_EP_MSGIN_CH2,  0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PCAN_USB_EP_MSGOUT_CH2, 0x02U, (mps_lo), (mps_hi), 0x00U, \
  /* Interface 1: PCAN-USB Pro FD (LIN placeholder, distinct EPs 0x84..0x06) */           \
  0x09U, USB_DESCRIPTOR_TYPE_INTERFACE, 0x01U, 0x00U, 0x06U, 0x00U, 0x00U, 0x00U,         \
  PCAN_LIN_INTERFACE_STR_INDEX,                                                           \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PLIN_EP_CMDIN,    0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PLIN_EP_CMDOUT,   0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PLIN_EP_DATA0IN,  0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PLIN_EP_DATA0OUT, 0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PLIN_EP_DATA1IN,  0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PLIN_EP_DATA1OUT, 0x02U, (mps_lo), (mps_hi), 0x00U

static const uint8_t pcan_device_descriptor[] =
{
  18U, USB_DESCRIPTOR_TYPE_DEVICE, 0x00U, 0x02U,
  0U, 0U, 0U, 64U,
  PCAN_USB_VID & 0xffU, PCAN_USB_VID >> 8U,
  PCAN_USB_PID & 0xffU, PCAN_USB_PID >> 8U,
  0U, 0U, 1U, 2U, 0U, 1U /* No serial string at index 3. */
};

static const uint8_t pcan_device_quality_descriptor[] =
{
  USB_DEVICE_QUALIFIER_DESCRIPTOR_INIT(USB_2_0, 0x00U, 0x00U, 0x00U, 0x01U),
};

static const uint8_t pcan_config_desc_hs[] =
{
  PCAN_CFG_DESC_BODY(USB_DESCRIPTOR_TYPE_CONFIGURATION, 0x00U, 0x02U)
};

static const uint8_t pcan_config_desc_fs[] =
{
  PCAN_CFG_DESC_BODY(USB_DESCRIPTOR_TYPE_CONFIGURATION, 0x40U, 0x00U)
};

static const uint8_t pcan_other_speed_desc_hs[] =
{
  PCAN_CFG_DESC_BODY(USB_DESCRIPTOR_TYPE_OTHER_SPEED, 0x40U, 0x00U)
};

static const uint8_t pcan_other_speed_desc_fs[] =
{
  PCAN_CFG_DESC_BODY(USB_DESCRIPTOR_TYPE_OTHER_SPEED, 0x00U, 0x02U)
};

_Static_assert(sizeof(pcan_config_desc_hs) == PCAN_USB_CONFIG_DESC_LEN,
               "Invalid PCAN_PRO_FD HS config descriptor size");
_Static_assert(sizeof(pcan_config_desc_fs) == PCAN_USB_CONFIG_DESC_LEN,
               "Invalid PCAN_PRO_FD FS config descriptor size");

static const uint8_t *device_descriptor_cb(uint8_t speed)
{
  UNUSED(speed);
  return pcan_device_descriptor;
}

static const uint8_t *config_descriptor_cb(uint8_t speed)
{
  return (speed == USB_SPEED_HIGH) ? pcan_config_desc_hs : pcan_config_desc_fs;
}

static const uint8_t *device_quality_cb(uint8_t speed)
{
  UNUSED(speed);
  return pcan_device_quality_descriptor;
}

static const uint8_t *other_speed_cb(uint8_t speed)
{
  return (speed == USB_SPEED_HIGH) ? pcan_other_speed_desc_hs : pcan_other_speed_desc_fs;
}

static const char *string_descriptor_cb(uint8_t speed, uint8_t index)
{
  static const char langid[2] = { 0x09, 0x04 };
  UNUSED(speed);

  switch (index)
  {
    case USB_STRING_LANGID_INDEX:
      return langid;
    case USB_STRING_MFC_INDEX:
      return PCAN_USB_MANUFACTURER_STR;
    case USB_STRING_PRODUCT_INDEX:
      return PCAN_USB_PRODUCT_STR;
    case USB_STRING_SERIAL_INDEX:
      return NULL;
    case USB_STRING_CONFIG_INDEX:
      return PCAN_USB_CONFIG_STR;
    case USB_STRING_INTERFACE_INDEX:
      return PCAN_USB_IF_CAN_STR;
    case PCAN_LIN_INTERFACE_STR_INDEX:
      return PCAN_USB_IF_LIN_STR;
    default:
      return NULL;
  }
}

static const struct usb_descriptor pcan_cherry_desc =
{
  .device_descriptor_callback = device_descriptor_cb,
  .config_descriptor_callback = config_descriptor_cb,
  .device_quality_descriptor_callback = device_quality_cb,
  .other_speed_descriptor_callback = other_speed_cb,
  .string_descriptor_callback = string_descriptor_cb,
};

/* Control staging & ISR-to-main rings (non-cacheable DMA buffers) */
struct t_rx_slot
{
  uint8_t  ep;
  uint16_t len;
  uint8_t  data[PCAN_HS_MAX_BULK_PACKET_SIZE];
};

struct t_ep0_out_slot
{
  uint16_t len;
  uint8_t  data[16];
};

static USBD_HandleTypeDef g_compat_pdev;
static uint8_t g_ctl_in_shadow[128];
static uint16_t g_ctl_in_len;
static uint8_t *g_ctl_out_dst;
static uint16_t g_ctl_out_len;
static volatile bool g_ctl_failed;

static struct t_ep0_out_slot g_ep0_out_ring[PCAN_EP0_OUT_RING_SLOTS];
static volatile uint32_t g_ep0_out_head;
static volatile uint32_t g_ep0_out_tail;

static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t g_ep1_rx_buf[PCAN_HS_MAX_BULK_PACKET_SIZE];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t g_ep2_rx_buf[PCAN_HS_MAX_BULK_PACKET_SIZE];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t g_ep3_rx_buf[PCAN_HS_MAX_BULK_PACKET_SIZE];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t g_ep4_rx_buf[PCAN_HS_MAX_BULK_PACKET_SIZE];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t g_ep5_rx_buf[PCAN_HS_MAX_BULK_PACKET_SIZE];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t g_ep6_rx_buf[PCAN_HS_MAX_BULK_PACKET_SIZE];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t g_tx_bounce[PCAN_TX_BOUNCE_SLOTS][PCAN_TX_BOUNCE_SIZE];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t g_lin_tx_buf[3][PLIN_EP_SIZE];

static struct t_rx_slot g_rx_ring[PCAN_RX_RING_SLOTS];
static volatile uint32_t g_rx_head;
static volatile uint32_t g_rx_tail;

static volatile uint8_t g_ep_rx_paused[8];
static volatile uint8_t g_ep_tx_in_use[8];
static volatile uint8_t g_ep_tx_need_zlp[8];
static volatile uint16_t g_negotiated_mps = PCAN_FS_MAX_BULK_PACKET_SIZE;

static const uint8_t g_out_ep_addrs[6] =
{
  PCAN_USB_EP_CMDOUT,
  PCAN_USB_EP_MSGOUT_CH1,
  PCAN_USB_EP_MSGOUT_CH2,
  PLIN_EP_CMDOUT,
  PLIN_EP_DATA0OUT,
  PLIN_EP_DATA1OUT,
};

uint8_t USBD_CtlSendData(USBD_HandleTypeDef *pdev, uint8_t *pbuf, uint16_t len)
{
  UNUSED(pdev);
  if (len > (uint16_t)sizeof(g_ctl_in_shadow))
  {
    len = (uint16_t)sizeof(g_ctl_in_shadow);
  }
  if ((pbuf != NULL) && (len > 0U))
  {
    memcpy(g_ctl_in_shadow, pbuf, len);
  }
  g_ctl_in_len = len;
  return USBD_OK;
}

uint8_t USBD_CtlPrepareRx(USBD_HandleTypeDef *pdev, uint8_t *pbuf, uint16_t len)
{
  UNUSED(pdev);
  g_ctl_out_dst = pbuf;
  g_ctl_out_len = len;
  return USBD_OK;
}

uint8_t USBD_CtlSendStatus(USBD_HandleTypeDef *pdev)
{
  UNUSED(pdev);
  return USBD_OK;
}

void USBD_CtlError(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req)
{
  UNUSED(pdev);
  UNUSED(req);
  g_ctl_failed = true;
}

static int pcan_vendor_handler(uint8_t busid, struct usb_setup_packet *setup,
                               uint8_t **data, uint32_t *len)
{
  UNUSED(busid);

  bool out_with_data = (setup->wLength != 0U) && ((setup->bmRequestType & 0x80U) == 0U);
  g_ctl_in_len = 0U;
  g_ctl_out_dst = NULL;
  g_ctl_out_len = 0U;
  g_ctl_failed = false;

  uint8_t st = pcan_protocol_device_setup(&g_compat_pdev, (USBD_SetupReqTypedef *)setup);
  if (g_ctl_failed || (st != USBD_OK))
  {
    return -1;
  }

  if (g_ctl_in_len > 0U)
  {
    *data = g_ctl_in_shadow;
    *len = g_ctl_in_len;
    return 0;
  }

  if (out_with_data)
  {
    uint32_t n = 0U;
    if (*data != NULL)
    {
      uint32_t limit = (g_ctl_out_dst != NULL) ? (uint32_t)g_ctl_out_len : (uint32_t)sizeof(g_ep0_out_ring[0].data);
      n = MIN(*len, limit);
      if (n > (uint32_t)sizeof(g_ep0_out_ring[0].data))
      {
        n = (uint32_t)sizeof(g_ep0_out_ring[0].data);
      }
      if ((g_ctl_out_dst != NULL) && (n > 0U))
      {
        memcpy(g_ctl_out_dst, *data, n);
      }
    }

    uint32_t next_ep0 = (g_ep0_out_head + 1U) % PCAN_EP0_OUT_RING_SLOTS;
    if ((next_ep0 != g_ep0_out_tail) && (*data != NULL) && (n > 0U))
    {
      g_ep0_out_ring[g_ep0_out_head].len = (uint16_t)n;
      memcpy(g_ep0_out_ring[g_ep0_out_head].data, *data, n);
      __asm volatile("" ::: "memory");
      g_ep0_out_head = next_ep0;
    }
  }

  return 0;
}

static uint8_t *ep_rx_buf_for_addr(uint8_t ep_addr)
{
  switch (ep_addr)
  {
    case PCAN_USB_EP_CMDOUT:
      return g_ep1_rx_buf;
    case PCAN_USB_EP_MSGOUT_CH1:
      return g_ep2_rx_buf;
    case PCAN_USB_EP_MSGOUT_CH2:
      return g_ep3_rx_buf;
    case PLIN_EP_CMDOUT:
      return g_ep4_rx_buf;
    case PLIN_EP_DATA0OUT:
      return g_ep5_rx_buf;
    case PLIN_EP_DATA1OUT:
      return g_ep6_rx_buf;
    default:
      return NULL;
  }
}

static uint8_t *ep_tx_buf_for_idx(uint8_t idx)
{
  if ((idx >= 1U) && (idx < PCAN_TX_BOUNCE_SLOTS))
  {
    return g_tx_bounce[idx];
  }
  if ((idx >= 4U) && (idx <= 6U))
  {
    return g_lin_tx_buf[idx - 4U];
  }
  return NULL;
}

static void pcan_ep_in_cb(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
  UNUSED(nbytes);
  uint8_t idx = (uint8_t)(ep & 0x0FU);
  if (idx >= 8U)
  {
    return;
  }

  if (g_ep_tx_need_zlp[idx] != 0U)
  {
    uint8_t *zlp_buf = ep_tx_buf_for_idx(idx);
    g_ep_tx_need_zlp[idx] = 0U;
    if (zlp_buf != NULL)
    {
      (void)usbd_ep_start_write(busid, ep, zlp_buf, 0U);
      return;
    }
  }

  g_ep_tx_in_use[idx] = 0U;
}

static uint32_t rx_ring_free_slots(void)
{
  uint32_t head = g_rx_head;
  uint32_t tail = g_rx_tail;
  uint32_t used = (head + PCAN_RX_RING_SLOTS - tail) % PCAN_RX_RING_SLOTS;
  return (PCAN_RX_RING_SLOTS - 1U) - used;
}

static bool ep_can_accept_rx(uint8_t ep)
{
  if (rx_ring_free_slots() < PCAN_RX_BACKPRESSURE_MIN)
  {
    return false;
  }
  if (ep == PCAN_USB_EP_MSGOUT_CH1)
  {
    return pcan_can_tx_free_slots(CAN_BUS_1) >= PCAN_CAN_TX_BACKPRESSURE_MIN;
  }
  if (ep == PCAN_USB_EP_MSGOUT_CH2)
  {
    return pcan_can_tx_free_slots(CAN_BUS_2) >= PCAN_CAN_TX_BACKPRESSURE_MIN;
  }
  return true;
}

static void pcan_ep_out_cb(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
  uint8_t *rx_buf = ep_rx_buf_for_addr(ep);
  uint8_t ep_idx = (uint8_t)(ep & 0x0FU);
  if (rx_buf == NULL)
  {
    return;
  }

  uint32_t next_head = (g_rx_head + 1U) % PCAN_RX_RING_SLOTS;
  if (next_head != g_rx_tail)
  {
    uint16_t copy_len = (nbytes <= PCAN_HS_MAX_BULK_PACKET_SIZE)
                            ? (uint16_t)nbytes
                            : PCAN_HS_MAX_BULK_PACKET_SIZE;
    g_rx_ring[g_rx_head].ep = ep;
    g_rx_ring[g_rx_head].len = copy_len;
    if (copy_len > 0U)
    {
      memcpy(g_rx_ring[g_rx_head].data, rx_buf, copy_len);
    }
    __asm volatile("" ::: "memory");
    g_rx_head = next_head;
  }

  if (ep_can_accept_rx(ep))
  {
    uint16_t mps = g_negotiated_mps;
    if ((mps != PCAN_HS_MAX_BULK_PACKET_SIZE) && (mps != PCAN_FS_MAX_BULK_PACKET_SIZE))
    {
      mps = PCAN_HS_MAX_BULK_PACKET_SIZE;
    }
    (void)usbd_ep_start_read(busid, ep, rx_buf, mps);
  }
  else if (ep_idx < 8U)
  {
    g_ep_rx_paused[ep_idx] = 1U;
  }
}

static void pcan_usbd_event_cb(uint8_t busid, uint8_t event)
{
  switch (event)
  {
    case USBD_EVENT_RESET:
      memset((void *)g_ep_rx_paused, 0, sizeof(g_ep_rx_paused));
      memset((void *)g_ep_tx_in_use, 0, sizeof(g_ep_tx_in_use));
      memset((void *)g_ep_tx_need_zlp, 0, sizeof(g_ep_tx_need_zlp));
      g_rx_head = 0U;
      g_rx_tail = 0U;
      g_ep0_out_head = 0U;
      g_ep0_out_tail = 0U;
      g_compat_pdev.dev_state = 0U;
      break;

    case USBD_EVENT_CONFIGURED:
    {
      uint16_t mps = usbd_get_ep_mps(busid, PCAN_USB_EP_MSGOUT_CH1);
      if (mps == 0U)
      {
        mps = PCAN_FS_MAX_BULK_PACKET_SIZE;
      }
      g_negotiated_mps = mps;
      g_compat_pdev.dev_state = 1U;
      memset((void *)g_ep_rx_paused, 0, sizeof(g_ep_rx_paused));
      memset((void *)g_ep_tx_in_use, 0, sizeof(g_ep_tx_in_use));
      memset((void *)g_ep_tx_need_zlp, 0, sizeof(g_ep_tx_need_zlp));

      for (uint8_t i = 0U; i < (uint8_t)(sizeof(g_out_ep_addrs) / sizeof(g_out_ep_addrs[0])); i++)
      {
        uint8_t ep = g_out_ep_addrs[i];
        (void)usbd_ep_start_read(busid, ep, ep_rx_buf_for_addr(ep), mps);
      }
      break;
    }

    default:
      break;
  }
}

static struct usbd_interface g_intf_can =
{
  .vendor_handler = pcan_vendor_handler,
};

static struct usbd_interface g_intf_lin;

static struct usbd_endpoint g_ep_cmd_in      = { .ep_addr = PCAN_USB_EP_CMDIN,      .ep_cb = pcan_ep_in_cb };
static struct usbd_endpoint g_ep_cmd_out     = { .ep_addr = PCAN_USB_EP_CMDOUT,     .ep_cb = pcan_ep_out_cb };
static struct usbd_endpoint g_ep_ch1_in      = { .ep_addr = PCAN_USB_EP_MSGIN_CH1,  .ep_cb = pcan_ep_in_cb };
static struct usbd_endpoint g_ep_ch1_out     = { .ep_addr = PCAN_USB_EP_MSGOUT_CH1, .ep_cb = pcan_ep_out_cb };
static struct usbd_endpoint g_ep_ch2_in      = { .ep_addr = PCAN_USB_EP_MSGIN_CH2,  .ep_cb = pcan_ep_in_cb };
static struct usbd_endpoint g_ep_ch2_out     = { .ep_addr = PCAN_USB_EP_MSGOUT_CH2, .ep_cb = pcan_ep_out_cb };
static struct usbd_endpoint g_ep_lin_cmd_in  = { .ep_addr = PLIN_EP_CMDIN,          .ep_cb = pcan_ep_in_cb };
static struct usbd_endpoint g_ep_lin_cmd_out = { .ep_addr = PLIN_EP_CMDOUT,         .ep_cb = pcan_ep_out_cb };
static struct usbd_endpoint g_ep_lin_d0_in   = { .ep_addr = PLIN_EP_DATA0IN,        .ep_cb = pcan_ep_in_cb };
static struct usbd_endpoint g_ep_lin_d0_out  = { .ep_addr = PLIN_EP_DATA0OUT,       .ep_cb = pcan_ep_out_cb };
static struct usbd_endpoint g_ep_lin_d1_in   = { .ep_addr = PLIN_EP_DATA1IN,        .ep_cb = pcan_ep_in_cb };
static struct usbd_endpoint g_ep_lin_d1_out  = { .ep_addr = PLIN_EP_DATA1OUT,       .ep_cb = pcan_ep_out_cb };

void pcan_usb_device_init(void)
{
  board_init_usb(BOARD_USB_BASE);
  intc_set_irq_priority(BOARD_USB_IRQn, 2U);

  memset(&g_compat_pdev, 0, sizeof(g_compat_pdev));

  usbd_desc_register(0U, &pcan_cherry_desc);
  usbd_add_interface(0U, &g_intf_can);
  usbd_add_interface(0U, &g_intf_lin);
  usbd_add_endpoint(0U, &g_ep_cmd_in);
  usbd_add_endpoint(0U, &g_ep_cmd_out);
  usbd_add_endpoint(0U, &g_ep_ch1_in);
  usbd_add_endpoint(0U, &g_ep_ch1_out);
  usbd_add_endpoint(0U, &g_ep_ch2_in);
  usbd_add_endpoint(0U, &g_ep_ch2_out);
  usbd_add_endpoint(0U, &g_ep_lin_cmd_in);
  usbd_add_endpoint(0U, &g_ep_lin_cmd_out);
  usbd_add_endpoint(0U, &g_ep_lin_d0_in);
  usbd_add_endpoint(0U, &g_ep_lin_d0_out);
  usbd_add_endpoint(0U, &g_ep_lin_d1_in);
  usbd_add_endpoint(0U, &g_ep_lin_d1_out);

  (void)usbd_initialize(0U, (uintptr_t)BOARD_USB_BASE, pcan_usbd_event_cb);
}

void pcan_usb_device_poll(void)
{
  while (g_ep0_out_tail != g_ep0_out_head)
  {
    struct t_ep0_out_slot ep0_slot;
    ep0_slot.len = g_ep0_out_ring[g_ep0_out_tail].len;
    if (ep0_slot.len > 0U)
    {
      memcpy(ep0_slot.data, g_ep0_out_ring[g_ep0_out_tail].data, ep0_slot.len);
    }
    __asm volatile("" ::: "memory");
    g_ep0_out_tail = (g_ep0_out_tail + 1U) % PCAN_EP0_OUT_RING_SLOTS;

    pcan_ep0_receive_data(ep0_slot.data, ep0_slot.len);
  }

  while (g_rx_tail != g_rx_head)
  {
    struct t_rx_slot slot;
    slot.ep = g_rx_ring[g_rx_tail].ep;
    slot.len = g_rx_ring[g_rx_tail].len;
    if (slot.len > 0U)
    {
      memcpy(slot.data, g_rx_ring[g_rx_tail].data, slot.len);
    }
    __asm volatile("" ::: "memory");
    g_rx_tail = (g_rx_tail + 1U) % PCAN_RX_RING_SLOTS;

    switch (slot.ep)
    {
      case PLIN_EP_CMDOUT:
        plin_protocol_process_command(slot.data, slot.len);
        break;
      case PLIN_EP_DATA0OUT:
        plin_protocol_process_data(0U, slot.data, slot.len);
        break;
      case PLIN_EP_DATA1OUT:
        plin_protocol_process_data(1U, slot.data, slot.len);
        break;
      default:
        pcan_protocol_process_data(slot.ep, slot.data, slot.len);
        break;
    }
  }

  if (usb_device_is_configured(0U))
  {
    uint16_t mps = g_negotiated_mps;
    if ((mps != PCAN_HS_MAX_BULK_PACKET_SIZE) && (mps != PCAN_FS_MAX_BULK_PACKET_SIZE))
    {
      mps = PCAN_HS_MAX_BULK_PACKET_SIZE;
    }

    intc_m_disable_irq(BOARD_USB_IRQn);
    if (usb_device_is_configured(0U))
    {
      for (uint8_t i = 0U; i < (uint8_t)(sizeof(g_out_ep_addrs) / sizeof(g_out_ep_addrs[0])); i++)
      {
        uint8_t ep = g_out_ep_addrs[i];
        uint8_t idx = (uint8_t)(ep & 0x0FU);
        if ((idx < 8U) && (g_ep_rx_paused[idx] != 0U) && ep_can_accept_rx(ep))
        {
          g_ep_rx_paused[idx] = 0U;
          (void)usbd_ep_start_read(0U, ep, ep_rx_buf_for_addr(ep), mps);
        }
      }
    }
    intc_m_enable_irq(BOARD_USB_IRQn);
  }
}

uint16_t pcan_usb_frame_number(void)
{
  return (uint16_t)(BOARD_USB_BASE->FRINDEX & 0x3FFFU);
}

uint16_t pcan_usb_get_mps(void)
{
  return g_negotiated_mps;
}

int pcan_flush_ep(uint8_t ep)
{
  uint8_t idx = (uint8_t)(ep & 0x0FU);
  if (idx >= 8U)
  {
    return 0;
  }

  g_ep_tx_in_use[idx] = 0U;
  g_ep_tx_need_zlp[idx] = 0U;
  return 1;
}

int pcan_flush_data(struct t_m2h_fsm *pfsm, void *src, int size)
{
  if ((pfsm == NULL) || !usb_device_is_configured(0U))
  {
    return 0;
  }

  uint8_t ep_idx = (uint8_t)(pfsm->ep_addr & 0x0FU);
  if ((ep_idx >= PCAN_TX_BOUNCE_SLOTS) || (ep_idx == 0U))
  {
    return 0;
  }

  switch (pfsm->state)
  {
    case 1:
      if (g_ep_tx_in_use[ep_idx] != 0U)
      {
        return 0;
      }
      pfsm->state = 0U;
      /* fall through */

    case 0:
      if ((g_ep_tx_in_use[ep_idx] != 0U) || (size < 0) ||
          ((uint32_t)size > pfsm->dbsize) || ((uint32_t)size > PCAN_TX_BOUNCE_SIZE))
      {
        return 0;
      }

      if ((size > 0) && (src != NULL))
      {
        memcpy(g_tx_bounce[ep_idx], src, (size_t)size);
      }

      g_ep_tx_in_use[ep_idx] = 1U;
      g_ep_tx_need_zlp[ep_idx] =
          ((size > 0) && (g_negotiated_mps > 0U) && (((uint32_t)size % g_negotiated_mps) == 0U)) ? 1U : 0U;

      if (usbd_ep_start_write(0U, pfsm->ep_addr, g_tx_bounce[ep_idx], (uint32_t)size) != 0)
      {
        g_ep_tx_in_use[ep_idx] = 0U;
        g_ep_tx_need_zlp[ep_idx] = 0U;
        return 0;
      }

      pfsm->total_tx += (uint32_t)size;
      pfsm->state = 1U;
      return 1;

    default:
      pfsm->state = 0U;
      return 0;
  }
}

int pcan_usb_send_lin_ep(uint8_t ep_addr, const void *src, uint16_t size)
{
  if (!usb_device_is_configured(0U) || (src == NULL) || (size == 0U) || (size > PLIN_EP_SIZE))
  {
    return 0;
  }

  uint8_t idx = (uint8_t)(ep_addr & 0x0FU);
  if ((idx < 4U) || (idx > 6U) || ((ep_addr & 0x80U) == 0U))
  {
    return 0;
  }
  if (g_ep_tx_in_use[idx] != 0U)
  {
    return 0;
  }

  uint8_t *dst = g_lin_tx_buf[idx - 4U];
  memcpy(dst, src, size);
  g_ep_tx_in_use[idx] = 1U;
  g_ep_tx_need_zlp[idx] = 0U;

  if (usbd_ep_start_write(0U, ep_addr, dst, size) != 0)
  {
    g_ep_tx_in_use[idx] = 0U;
    return 0;
  }

  return 1;
}

void pcan_usb_flush_lin_eps(void)
{
  for (uint8_t idx = 4U; idx <= 6U; idx++)
  {
    g_ep_tx_in_use[idx] = 0U;
    g_ep_tx_need_zlp[idx] = 0U;
  }
}
