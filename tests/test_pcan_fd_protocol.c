#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "stm32f4xx.h"
#include "usbd_def.h"
#include "usbd_ioreq.h"
#include "usbd_ctlreq.h"
#include "pcanpro_can.h"
#include "pcanpro_timestamp.h"
#include "pcanpro_protocol.h"
#include "pcanpro_led.h"
#include "pcanpro_usbd.h"
#include "pcan_usbpro_fw.h"
#include "pcanfd_usb_fw.h"
#include "usb_device.h"

/* Hardware / USB stubs */
CAN_TypeDef stub_can1 = { 0 };
CAN_TypeDef stub_can2 = { 0 };
GPIO_TypeDef stub_gpio = { 0 };
RCC_TypeDef stub_rcc = { 0 };

static uint64_t g_now_us = 0x00000001FFFFFFF0ULL; /* near 32-bit wrap */
static uint32_t g_mailboxes_free = 3U;
static uint32_t g_abort_mask = 0U;
static uint32_t g_last_auto_retx = 0U;
static uint32_t g_hw_tx_count = 0U;
static uint32_t g_hw_tx_ids[512];
static uint8_t  g_hw_tx_data[512][8];
static uint8_t  g_hw_tx_len[512];

static uint8_t  g_ctl_in_buf[256];
static uint16_t g_ctl_in_len = 0U;
static uint8_t *g_ctl_out_ptr = NULL;
static uint16_t g_ctl_out_len = 0U;
static uint32_t g_ctl_status_count = 0U;
static uint32_t g_ctl_error_count = 0U;

static uint8_t  g_usb_in_buf[8192];
static uint32_t g_usb_in_len = 0U;

uint32_t pcan_timestamp_millis(void) { return (uint32_t)(g_now_us / 1000ULL); }
uint32_t pcan_timestamp_us(void) { return (uint32_t)g_now_us; }
uint64_t pcan_timestamp_us64(void) { return g_now_us; }
void pcan_led_set_mode(int led, int mode, uint32_t arg) { (void)led; (void)mode; (void)arg; }
uint16_t pcan_usb_frame_number(void) { return 0x123U; }
uint16_t pcan_usb_get_mps(void) { return 64U; }
int pcan_flush_ep(uint8_t ep) { (void)ep; return 1; }

int pcan_flush_data(struct t_m2h_fsm *pfsm, void *src, int size)
{
  (void)pfsm;
  assert(size > 0 && size <= 2048);
  assert((g_usb_in_len + (uint32_t)size) <= sizeof(g_usb_in_buf));
  memcpy(&g_usb_in_buf[g_usb_in_len], src, (size_t)size);
  g_usb_in_len += (uint32_t)size;
  return 1;
}

USBD_StatusTypeDef USBD_CtlSendData(USBD_HandleTypeDef *pdev, uint8_t *pbuf, uint16_t len)
{
  (void)pdev;
  assert(len <= sizeof(g_ctl_in_buf));
  memcpy(g_ctl_in_buf, pbuf, len);
  g_ctl_in_len = len;
  return USBD_OK;
}

USBD_StatusTypeDef USBD_CtlPrepareRx(USBD_HandleTypeDef *pdev, uint8_t *pbuf, uint16_t len)
{
  (void)pdev;
  g_ctl_out_ptr = pbuf;
  g_ctl_out_len = len;
  return USBD_OK;
}

USBD_StatusTypeDef USBD_CtlSendStatus(USBD_HandleTypeDef *pdev)
{
  (void)pdev;
  g_ctl_status_count++;
  return USBD_OK;
}

void USBD_CtlError(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req)
{
  (void)pdev;
  (void)req;
  g_ctl_error_count++;
}

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h, CAN_FilterTypeDef *f) { (void)h; (void)f; return HAL_OK; }
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h) { (void)h; return g_mailboxes_free; }

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, CAN_TxHeaderTypeDef *hdr, const uint8_t *d, uint32_t *mb)
{
  (void)h;
  assert(g_mailboxes_free > 0U);
  g_mailboxes_free--;
  *mb = g_mailboxes_free;
  assert(g_hw_tx_count < 512U);
  g_hw_tx_ids[g_hw_tx_count] = (hdr->IDE == CAN_ID_EXT) ? hdr->ExtId : hdr->StdId;
  g_hw_tx_len[g_hw_tx_count] = (uint8_t)hdr->DLC;
  memcpy(g_hw_tx_data[g_hw_tx_count], d, hdr->DLC);
  g_hw_tx_count++;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *h)
{
  if (h->Instance == CAN1)
  {
    g_last_auto_retx = h->Init.AutoRetransmission;
  }
  return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h, uint32_t it) { (void)h; (void)it; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *h, uint32_t mb) { (void)h; g_abort_mask |= mb; g_mailboxes_free = 3U; return HAL_OK; }
void HAL_CAN_IRQHandler(CAN_HandleTypeDef *h) { (void)h; }
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h, uint32_t fifo, CAN_RxHeaderTypeDef *hdr, uint8_t *d) { (void)h; (void)fifo; (void)hdr; (void)d; return HAL_ERROR; }
uint32_t HAL_CAN_GetError(CAN_HandleTypeDef *h) { (void)h; return 0U; }
HAL_StatusTypeDef HAL_CAN_ResetError(CAN_HandleTypeDef *h) { (void)h; return HAL_OK; }

static void send_cmd(uint16_t opcode, uint8_t ch, const uint8_t *payload)
{
  struct ucan_command cmd;
  memset(&cmd, 0, sizeof(cmd));
  cmd.opcode_channel = (uint16_t)((opcode & 0x03FFU) | ((uint16_t)(ch & 0x0FU) << 12U));
  if (payload != NULL)
  {
    memcpy(cmd.args, payload, 6U);
  }
  pcan_protocol_process_data(PCAN_USB_EP_CMDOUT, (uint8_t *)&cmd, sizeof(cmd));
}

int main(void)
{
  USBD_HandleTypeDef pdev = { 0 };
  USBD_SetupReqTypedef req = { 0 };

  pcan_protocol_init();
  assert(g_last_auto_retx == ENABLE);
  printf("PASS 1: AutoRetransmission == ENABLE\n");

  /* 2. Vendor requests (0xC3 / 0x43): INFO_BOOTLOADER, INFO_FIRMWARE(84->36), SETFKT, ZERO, unknown */
  req.bmRequest = 0xC3U;
  req.bRequest = USB_VENDOR_REQUEST_INFO;
  req.wValue = USB_VENDOR_REQUEST_wVALUE_INFO_BOOTLOADER;
  req.wLength = 32U;
  g_ctl_in_len = 0U;
  assert(pcan_protocol_device_setup(&pdev, &req) == USBD_OK);
  assert(g_ctl_in_len == sizeof(struct pcan_usbpro_bootloader_info));

  req.wValue = USB_VENDOR_REQUEST_wVALUE_INFO_FIRMWARE;
  req.wLength = 84U;
  g_ctl_in_len = 0U;
  assert(pcan_protocol_device_setup(&pdev, &req) == USBD_OK);
  assert(g_ctl_in_len == 36U);
  uint16_t size_of_field = 0U;
  memcpy(&size_of_field, g_ctl_in_buf, 2U);
  assert(size_of_field == 36U);

  req.bmRequest = 0x43U;
  req.bRequest = USB_VENDOR_REQUEST_ZERO;
  req.wValue = 0U;
  req.wLength = 0U;
  uint32_t st0 = g_ctl_status_count;
  assert(pcan_protocol_device_setup(&pdev, &req) == USBD_OK);
  assert(g_ctl_status_count == st0 + 1U);

  req.bmRequest = 0xC3U;
  req.bRequest = 0xFEU;
  req.wValue = 0x1234U;
  req.wLength = 8U;
  uint32_t err0 = g_ctl_error_count;
  assert(pcan_protocol_device_setup(&pdev, &req) == USBD_FAIL);
  assert(g_ctl_error_count == err0 + 1U);
  printf("PASS 2: INFO_BOOTLOADER, INFO_FIRMWARE(84->36), ZERO, unknown opcode safe\n");

  /* 3. SETFKT_INTERFACE_DRIVER_LOADED */
  req.bmRequest = 0x43U;
  req.bRequest = USB_VENDOR_REQUEST_FKT;
  req.wValue = USB_VENDOR_REQUEST_wVALUE_SETFKT_INTERFACE_DRIVER_LOADED;
  req.wLength = 16U;
  assert(pcan_protocol_device_setup(&pdev, &req) == USBD_OK);
  assert(g_ctl_out_ptr != NULL && g_ctl_out_len == 16U);
  g_ctl_out_ptr[0] = 0U;
  g_ctl_out_ptr[1] = 1U;
  pcan_ep0_receive();

  /* 4. TIMING_SLOW brp=1 @ 80MHz + NORMAL_MODE + RX_BARRIER -> UCAN_STMSG_RB */
  uint8_t tslow[6] = { 0, 0, 0, 12, 1, 0 };
  send_cmd(UCAN_CMD_TIMING_SLOW, 0U, tslow);
  send_cmd(UCAN_CMD_NORMAL_MODE, 0U, NULL);
  g_usb_in_len = 0U;
  send_cmd(UCAN_CMD_RX_BARRIER, 0U, NULL);
  pcan_protocol_poll();
  assert(g_usb_in_len > 0U);
  int saw_rb = 0;
  for (uint32_t pos = 0; pos + 4 <= g_usb_in_len;)
  {
    uint16_t sz = 0, ty = 0;
    memcpy(&sz, &g_usb_in_buf[pos], 2);
    memcpy(&ty, &g_usb_in_buf[pos + 2], 2);
    if (sz == 0) break;
    if (ty == UCAN_MSG_STATUS)
    {
      struct ucan_status_msg sm;
      memcpy(&sm, &g_usb_in_buf[pos], sizeof(sm));
      if ((sm.channel_p_w_b & 0x0FU) == 0U && UCAN_STMSG_RB(&sm)) saw_rb = 1;
    }
    pos += sz;
  }
  assert(saw_rb == 1);
  printf("PASS 3: TIMING_SLOW no div0 + UCAN_CMD_RX_BARRIER -> UCAN_STMSG_RB\n");

  /* 5. Split 64B Bulk OUT reassembly + 3 mailboxes + exact echo flags/tag/client + 64b wrap */
  g_usb_in_len = 0U;
  g_hw_tx_count = 0U;
  g_mailboxes_free = 3U;
  uint8_t pkt[3 * 32];
  memset(pkt, 0, sizeof(pkt));
  const uint16_t echo_flags[3] = {
    UCAN_MSG_API_SRR | UCAN_MSG_SINGLE_SHOT,
    UCAN_MSG_HW_SRR,
    UCAN_MSG_API_SRR | UCAN_MSG_HW_SRR
  };
  const uint8_t clients[3] = { 0x11U, 0x22U, 0x33U };
  const uint32_t tags_lo[3] = { 0xAABBCC01U, 0xAABBCC02U, 0xAABBCC03U };
  const uint32_t tags_hi[3] = { 0x11223301U, 0x11223302U, 0x11223303U };
  for (int i = 0; i < 3; i++)
  {
    struct ucan_tx_msg tx;
    memset(&tx, 0, sizeof(tx));
    tx.size = 32U;
    tx.type = UCAN_MSG_CAN_TX;
    tx.channel_dlc = UCAN_MSG_CHANNEL_DLC(0U, 8U);
    tx.flags = echo_flags[i];
    tx.can_id = 0x7E0U;
    tx.client = clients[i];
    tx.tag_low = tags_lo[i];
    tx.tag_high = tags_hi[i];
    memcpy(&pkt[i * 32], &tx, sizeof(tx));
    uint8_t uds[8] = { 0x02, 0x10, 0x01, (uint8_t)i, 0x55, 0x55, 0x55, 0x55 };
    memcpy(&pkt[i * 32 + sizeof(tx)], uds, 8U);
  }
  pcan_protocol_process_data(PCAN_USB_EP_MSGOUT_CH1, pkt, 64U);
  pcan_protocol_process_data(PCAN_USB_EP_MSGOUT_CH1, pkt + 64U, 32U);
  g_now_us = 0x0000000200000040ULL;
  pcan_protocol_poll();
  assert(g_hw_tx_count == 3U);
  int echo_hits = 0;
  for (uint32_t pos = 0; pos + 4 <= g_usb_in_len;)
  {
    uint16_t sz = 0, ty = 0;
    memcpy(&sz, &g_usb_in_buf[pos], 2);
    memcpy(&ty, &g_usb_in_buf[pos + 2], 2);
    if (sz == 0) break;
    if (ty == UCAN_MSG_CAN_RX)
    {
      struct ucan_rx_msg rx;
      memcpy(&rx, &g_usb_in_buf[pos], sizeof(rx));
      assert(rx.flags == echo_flags[echo_hits]);
      assert(rx.client == clients[echo_hits]);
      assert(rx.tag_low == tags_lo[echo_hits]);
      assert(rx.tag_high == tags_hi[echo_hits]);
      assert(rx.ts_high == 0x00000002U);
      assert(rx.ts_low == 0x00000040U);
      echo_hits++;
    }
    pos += sz;
  }
  assert(echo_hits == 3);
  printf("PASS 4: split 64B reasm + 3 mailboxes + exact API/HW/SINGLE_SHOT echo + tag/client + 64b wrap\n");

  /* 6. TX_PAUSE + 128-frame burst + backpressure + TX_ABORT */
  g_usb_in_len = 0U;
  g_hw_tx_count = 0U;
  g_mailboxes_free = 3U;
  struct ucan_tx_pause pause = { .size = 8U, .type = UCAN_MSG_CAN_TX_PAUSE, .delay = 500U, .reserved = 0U };
  struct ucan_tx_msg tx;
  memset(&tx, 0, sizeof(tx));
  tx.size = 32U;
  tx.type = UCAN_MSG_CAN_TX;
  tx.channel_dlc = UCAN_MSG_CHANNEL_DLC(0U, 8U);
  tx.flags = UCAN_MSG_API_SRR;
  tx.can_id = 0x7E0U;
  tx.client = 0x5AU;
  tx.tag_low = 0x36U;
  uint8_t burst[40];
  memcpy(burst, &pause, 8U);
  memcpy(burst + 8U, &tx, sizeof(tx));
  uint8_t cf[8] = { 0x21, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x00 };
  memcpy(burst + 8U + sizeof(tx), cf, 8U);
  pcan_protocol_process_data(PCAN_USB_EP_MSGOUT_CH1, burst, 40U);
  g_now_us += 100ULL;
  pcan_protocol_poll();
  assert(g_hw_tx_count == 0U);
  g_now_us += 450ULL;
  pcan_protocol_poll();
  assert(g_hw_tx_count == 1U);

  g_mailboxes_free = 0U;
  for (int i = 0; i < 128; i++)
  {
    uint8_t f[32] = { 0 };
    tx.tag_low = (uint32_t)i;
    memcpy(f, &tx, sizeof(tx));
    memcpy(f + sizeof(tx), cf, 8U);
    pcan_protocol_process_data(PCAN_USB_EP_MSGOUT_CH1, f, 32U);
  }
  assert(pcan_can_tx_free_slots(CAN_BUS_1) == (255U - 128U));
  g_abort_mask = 0U;
  send_cmd(UCAN_CMD_TX_ABORT, 0U, NULL);
  assert(g_abort_mask == (CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2));
  assert(pcan_can_tx_free_slots(CAN_BUS_1) == 255U);
  printf("PASS 5: TX_PAUSE pacing + 128-frame burst FIFO + backpressure + TX_ABORT\n");

  printf("ALL STM32F407 HOST TESTS PASSED\n");
  return 0;
}
