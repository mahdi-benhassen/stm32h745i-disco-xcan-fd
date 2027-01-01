#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "hpm_usbd_compat.h"
#include "pcanpro_can.h"
#include "pcan_usbpro_fw.h"
#include "pcanfd_usb_fw.h"
#include "pcanpro_timestamp.h"
#include "pcanpro_protocol.h"
#include "pcanpro_led.h"
#include "pcanpro_usbd.h"
#include "pcan_usb_device.h"
#include "plin_protocol.h"

/* Fake OTP UUID */
static uint32_t stub_otp_read(uint32_t idx) { (void)idx; return 0x12345678U; }
static const hpm_otp_driver_if_t stub_otp_if = { .read_from_shadow = stub_otp_read };
static const hpm_rom_api_table_t stub_rom_table = { .otp_driver_if = &stub_otp_if };
const hpm_rom_api_table_t *ROM_API_TABLE_ROOT = &stub_rom_table;

/* Test state & stubs */
static uint64_t g_now_us = 0x00000001FFFFFFF0ULL;
static uint8_t  g_ctl_in_buf[256];
static uint16_t g_ctl_in_len = 0U;
static uint8_t *g_ctl_out_ptr = NULL;
static uint16_t g_ctl_out_len = 0U;
static uint32_t g_ctl_status_count = 0U;
static uint32_t g_ctl_error_count = 0U;
static uint8_t  g_usb_in_buf[8192];
static uint32_t g_usb_in_len = 0U;
static uint16_t g_usb_mps = 512U;

static struct t_can_msg g_tx_queue[128];
static uint32_t g_tx_count = 0U;
static uint32_t g_tx_abort_count = 0U;
static int (*g_rx_cb[CAN_BUS_TOTAL])(uint8_t, struct t_can_msg *);
static int (*g_tx_cb[CAN_BUS_TOTAL])(uint8_t, struct t_can_msg *);
static void (*g_status_cb[CAN_BUS_TOTAL])(uint8_t, uint8_t);

uint32_t pcan_timestamp_millis(void) { return (uint32_t)(g_now_us / 1000ULL); }
uint32_t pcan_timestamp_us(void) { return (uint32_t)g_now_us; }
uint64_t pcan_timestamp_us64(void) { return g_now_us; }
void pcan_led_set_mode(int led, int mode, uint32_t arg) { (void)led; (void)mode; (void)arg; }
uint16_t pcan_usb_frame_number(void) { return 0x042U; }
uint16_t pcan_usb_get_mps(void) { return g_usb_mps; }
int pcan_flush_ep(uint8_t ep) { (void)ep; return 1; }
void pcan_usb_flush_lin_eps(void) {}
void plin_protocol_on_driver_state(uint8_t loaded) { (void)loaded; }

int pcan_flush_data(struct t_m2h_fsm *pfsm, void *src, int size)
{
  (void)pfsm;
  assert(size > 0 && size <= 2048);
  assert((g_usb_in_len + (uint32_t)size) <= sizeof(g_usb_in_buf));
  memcpy(&g_usb_in_buf[g_usb_in_len], src, (size_t)size);
  g_usb_in_len += (uint32_t)size;
  return 1;
}

uint8_t USBD_CtlSendData(USBD_HandleTypeDef *pdev, uint8_t *pbuf, uint16_t len)
{
  (void)pdev;
  assert(len <= sizeof(g_ctl_in_buf));
  memcpy(g_ctl_in_buf, pbuf, len);
  g_ctl_in_len = len;
  return USBD_OK;
}
uint8_t USBD_CtlPrepareRx(USBD_HandleTypeDef *pdev, uint8_t *pbuf, uint16_t len)
{
  (void)pdev;
  g_ctl_out_ptr = pbuf;
  g_ctl_out_len = len;
  return USBD_OK;
}
uint8_t USBD_CtlSendStatus(USBD_HandleTypeDef *pdev) { (void)pdev; g_ctl_status_count++; return USBD_OK; }
void USBD_CtlError(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req) { (void)pdev; (void)req; g_ctl_error_count++; }

/* CAN driver stubs */
void pcan_can_poll(void)
{
  uint32_t count = g_tx_count;
  g_tx_count = 0U;
  for (uint32_t i = 0; i < count; i++)
  {
    g_tx_queue[i].timestamp64 = g_now_us;
    g_tx_queue[i].timestamp = (uint32_t)g_now_us;
    if (g_tx_cb[CAN_BUS_1] != NULL)
    {
      (void)g_tx_cb[CAN_BUS_1](CAN_BUS_1, &g_tx_queue[i]);
    }
  }
}
uint32_t pcan_can_msg_time(const struct t_can_msg *pmsg, uint32_t nt, uint32_t dt) { (void)pmsg; (void)nt; (void)dt; return 1000U; }
int pcan_can_stats(int bus, struct t_can_stats *p_stats) { (void)bus; memset(p_stats, 0, sizeof(*p_stats)); return (int)sizeof(*p_stats); }
int pcan_can_init_ex(int bus, uint32_t bitrate) { (void)bus; (void)bitrate; return 0; }
void pcan_can_set_silent(int bus, uint8_t silent_mode) { (void)bus; (void)silent_mode; }
void pcan_can_set_iso_mode(int bus, uint8_t iso_mode) { (void)bus; (void)iso_mode; }
void pcan_can_set_20ab_mode(int bus, uint8_t force_classic) { (void)bus; (void)force_classic; }
void pcan_can_set_loopback(int bus, uint8_t loopback) { (void)bus; (void)loopback; }
int pcan_can_set_bus_active(int bus, uint16_t mode) { (void)bus; (void)mode; return 0; }
void pcan_can_tx_abort(int bus) { (void)bus; g_tx_abort_count++; g_tx_count = 0U; }
uint32_t pcan_can_tx_free_slots(int bus) { (void)bus; return 127U - g_tx_count; }
void pcan_can_set_bitrate(int bus, uint32_t bitrate, int is_data_bitrate) { (void)bus; (void)bitrate; (void)is_data_bitrate; }
void pcan_can_set_bitrate_ex(int bus, uint16_t brp, uint8_t tseg1, uint8_t tseg2, uint8_t sjw) { (void)bus; (void)brp; (void)tseg1; (void)tseg2; (void)sjw; }
int pcan_can_set_nominal_timing(int bus, uint32_t brp, uint32_t tseg1, uint32_t tseg2, uint32_t sjw) { (void)bus; (void)brp; (void)tseg1; (void)tseg2; (void)sjw; return 0; }
static uint32_t fast_cycles;
int pcan_can_set_data_timing(int bus, uint32_t brp, uint32_t tseg1, uint32_t tseg2, uint32_t sjw)
{
  assert(bus == 0 && sjw && sjw <= tseg2);
  fast_cycles = brp * (1U + tseg1 + tseg2);
  return 0;
}
int pcan_can_write(int bus, struct t_can_msg *p_msg) { (void)bus; assert(g_tx_count < 128U); g_tx_queue[g_tx_count++] = *p_msg; return 0; }
void pcan_can_install_rx_callback(int bus, int (*rx_isr)(uint8_t, struct t_can_msg *)) { g_rx_cb[bus] = rx_isr; }
void pcan_can_install_tx_callback(int bus, int (*tx_isr)(uint8_t, struct t_can_msg *)) { g_tx_cb[bus] = tx_isr; }
void pcan_can_install_err_callback(int bus, void (*cb)(int, uint32_t)) { (void)bus; (void)cb; }
void pcan_can_install_status_callback(int bus, void (*cb)(uint8_t, uint8_t)) { g_status_cb[bus] = cb; }
int pcan_can_set_filter_mask(int bus, int num, int format, uint32_t id, uint32_t mask) { (void)bus; (void)num; (void)format; (void)id; (void)mask; return 0; }
int pcan_can_filter_init_stdid_list(int bus, const uint16_t *id_list, int id_len) { (void)bus; (void)id_list; (void)id_len; return 0; }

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

  /* Encoded BRP, TSEG1, TSEG2 and SJW fields are one less than actual. */
  const uint8_t fast_fields[][4] = {
    {3, 14, 3, 3}, {1, 14, 3, 3}, {0, 14, 3, 3},
    {0, 10, 3, 3}, {0, 6, 1, 1}, {0, 4, 1, 1}
  };
  const uint32_t mbps[] = {1, 2, 4, 5, 8, 10};
  for (unsigned i = 0; i < sizeof(mbps) / sizeof(mbps[0]); ++i)
  {
    const uint8_t *f = fast_fields[i];
    struct ucan_timing_fast fast = {UCAN_CMD_TIMING_FAST, 0, f[3], f[2], f[1], f[0]};
    fast_cycles = 0;
    send_cmd(UCAN_CMD_TIMING_FAST, 0U, ((const uint8_t *)&fast) + 2);
    assert(fast_cycles * mbps[i] == 80);
  }

  /* 1. Vendor requests (0xC3 / 0x43) */
  req.bmRequestType = 0xC3U;
  req.bRequest = USB_VENDOR_REQUEST_INFO;
  req.wValue = USB_VENDOR_REQUEST_wVALUE_INFO_BOOTLOADER;
  req.wLength = 32U;
  assert(pcan_protocol_device_setup(&pdev, &req) == USBD_OK);
  assert(g_ctl_in_len == sizeof(struct pcan_usbpro_bootloader_info));

  req.wValue = USB_VENDOR_REQUEST_wVALUE_INFO_FIRMWARE;
  req.wLength = 84U;
  assert(pcan_protocol_device_setup(&pdev, &req) == USBD_OK);
  assert(g_ctl_in_len == 36U);
  uint16_t sz_field = 0U;
  memcpy(&sz_field, g_ctl_in_buf, 2U);
  assert(sz_field == 36U);

  req.bmRequestType = 0x43U;
  req.bRequest = USB_VENDOR_REQUEST_ZERO;
  req.wValue = 0U;
  req.wLength = 0U;
  assert(pcan_protocol_device_setup(&pdev, &req) == USBD_OK);
  assert(g_ctl_status_count == 1U);

  req.bmRequestType = 0xC3U;
  req.bRequest = 0xFEU;
  req.wValue = 0U;
  req.wLength = 8U;
  assert(pcan_protocol_device_setup(&pdev, &req) == USBD_FAIL);
  assert(g_ctl_error_count == 1U);
  printf("PASS 1: INFO_BOOTLOADER, INFO_FIRMWARE(84->36), ZERO, unknown opcode safe\n");

  /* 2. Driver loaded + NORMAL_MODE + RX_BARRIER -> UCAN_STMSG_RB */
  uint8_t drv[2] = { 0U, 1U };
  pcan_ep0_receive_data(drv, 2U);
  send_cmd(UCAN_CMD_NORMAL_MODE, 0U, NULL);
  g_usb_in_len = 0U;
  send_cmd(UCAN_CMD_RX_BARRIER, 0U, NULL);
  pcan_protocol_poll();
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
  printf("PASS 2: UCAN_CMD_RX_BARRIER -> UCAN_STMSG_RB\n");

  /* 3. Split Bulk OUT reassembly (FS 64B & HS 512B) + exact echo flags/tag/client + 64-bit wrap */
  g_usb_mps = 64U;
  g_usb_in_len = 0U;
  g_tx_count = 0U;
  uint8_t pkt[3 * 32];
  memset(pkt, 0, sizeof(pkt));
  const uint16_t echo_flags[3] = {
    UCAN_MSG_API_SRR | UCAN_MSG_SINGLE_SHOT,
    UCAN_MSG_HW_SRR,
    UCAN_MSG_API_SRR | UCAN_MSG_HW_SRR
  };
  const uint8_t clients[3] = { 0x11U, 0x22U, 0x33U };
  const uint32_t tags_lo[3] = { 0xCAFE0001U, 0xCAFE0002U, 0xCAFE0003U };
  const uint32_t tags_hi[3] = { 0x0001BEEFU, 0x0002BEEFU, 0x0003BEEFU };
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
  assert(g_tx_count == 3U);
  g_now_us = 0x0000000200000040ULL;
  pcan_protocol_poll();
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
  printf("PASS 3: split Bulk OUT reasm + exact API/HW/SINGLE_SHOT echo + tag/client + 64b wrap\n");

  /* 4. TX_PAUSE attaches tx_delay_us, TX_ABORT clears queue & pending delay */
  g_tx_count = 0U;
  struct ucan_tx_pause pause = { .size = 8U, .type = UCAN_MSG_CAN_TX_PAUSE, .delay = 350U, .reserved = 0U };
  uint8_t burst[40];
  memcpy(burst, &pause, 8U);
  memcpy(burst + 8U, pkt, 32U);
  g_usb_mps = 512U;
  pcan_protocol_process_data(PCAN_USB_EP_MSGOUT_CH1, burst, 40U);
  assert(g_tx_count == 1U);
  assert(g_tx_queue[0].tx_delay_us == 350U);

  send_cmd(UCAN_CMD_TX_ABORT, 0U, NULL);
  assert(g_tx_abort_count == 1U && g_tx_count == 0U);
  printf("PASS 4: TX_PAUSE delay attachment + TX_ABORT\n");

  /* 5. ucan_usb_option usb_mask disables calibration cleanly */
  struct ucan_usb_option opt;
  memset(&opt, 0, sizeof(opt));
  opt.opcode_channel = (uint16_t)UCAN_CMD_CLR_DIS_OPTION;
  opt.usb_mask = UCAN_USB_OPTION_CALIBRATION;
  pcan_protocol_process_data(PCAN_USB_EP_CMDOUT, (uint8_t *)&opt, sizeof(opt));
  g_usb_in_len = 0U;
  g_now_us += 2000000ULL;
  pcan_protocol_poll();
  int saw_cal = 0;
  for (uint32_t pos = 0; pos + 4 <= g_usb_in_len;)
  {
    uint16_t sz = 0, ty = 0;
    memcpy(&sz, &g_usb_in_buf[pos], 2);
    memcpy(&ty, &g_usb_in_buf[pos + 2], 2);
    if (sz == 0) break;
    if (ty == UCAN_USB_MSG_CALIBRATION) saw_cal = 1;
    pos += sz;
  }
  assert(saw_cal == 0);
  printf("PASS 5: ucan_usb_option UCAN_USB_OPTION_CALIBRATION disable honored\n");

  printf("ALL HPM5300EVK HOST TESTS PASSED\n");
  return 0;
}
