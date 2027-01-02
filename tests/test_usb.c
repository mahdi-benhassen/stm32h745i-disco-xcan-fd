/* Exercise the actual CherryUSB device core, board callbacks, and PCAN
 * protocol. Only the DWC2 hardware, clock, GPIO and CAN backend are mocks. */
#include <assert.h>
#include <stdio.h>
#include "main.h"
#include "usbd_core.h"
#include "pcanpro_protocol.h"
#include "pcanpro_can.h"
#include "pcanpro_usbd.h"
#include "pcan_usb_device.h"
#include "pcanfd_usb_fw.h"
#include "pcan_usbpro_fw.h"

#ifdef XCAN_DASHBOARD
#include "dashboard.h"
static int clocks_ready;
int check_lcd_clock(const RCC_PeriphCLKInitTypeDef *c)
{
  assert(c->PeriphClockSelection == (RCC_PERIPHCLK_USB | RCC_PERIPHCLK_LTDC));
  assert(c->UsbClockSelection == RCC_USBCLKSOURCE_PLL3);
  uint32_t vco = 25000000U / c->PLL3.PLL3M * c->PLL3.PLL3N;
  assert(vco / c->PLL3.PLL3Q == 48000000U && vco / c->PLL3.PLL3R == 9600000U);
  assert(!clocks_ready);
  clocks_ready = 1;
  return HAL_OK;
}
void dashboard_init(void) { assert(clocks_ready); }
#endif

USB_OTG_DeviceTypeDef mock_usb;
static uint8_t *out[7];
static uint8_t in[2048];
static uint32_t in_len, writes, stalls, starts, timings, last_cycles, can_free = 127U;
static struct t_can_msg sent;
static int (*receive[2])(uint8_t, struct t_can_msg *);

int usb_dc_init(uint8_t id) { return id; }
int usb_dc_deinit(uint8_t id) { return id; }
int usbd_set_address(uint8_t id, uint8_t addr) { return id; }
int usbd_set_remote_wakeup(uint8_t id) { return id; }
uint8_t usbd_get_port_speed(uint8_t id) { return USB_SPEED_FULL; }
int usbd_ep_open(uint8_t id, const struct usb_endpoint_descriptor *ep) { return id; }
int usbd_ep_close(uint8_t id, uint8_t ep) { return id; }
int usbd_ep_set_stall(uint8_t id, uint8_t ep) { ++stalls; return id; }
int usbd_ep_clear_stall(uint8_t id, uint8_t ep) { return id; }
int usbd_ep_is_stalled(uint8_t id, uint8_t ep, uint8_t *s) { *s = 0; return id; }
int usbd_ep_start_write(uint8_t id, uint8_t ep, const uint8_t *data, uint32_t n)
{
  assert(ep == 0x80 || ep == 0x82);
  assert(n <= sizeof(in));
  if (n) memcpy(in, data, n);
  in_len = n;
  ++writes;
  return 0;
}
int usbd_ep_start_read(uint8_t id, uint8_t ep, uint8_t *data, uint32_t n)
{
  assert(ep <= 6);
  if (ep) assert(n == 64U);
  out[ep] = data;
  return 0;
}
static void send_out(uint8_t ep, const void *data, uint32_t n)
{
  assert(out[ep] && n <= 64U);
  if (n) memcpy(out[ep], data, n);
  out[ep] = NULL;
  usbd_event_ep_out_complete_handler(0U, ep, n);
}

uint32_t pcan_timestamp_millis(void) { return 0U; }
uint64_t pcan_timestamp_us64(void) { return 42U; }
void pcan_led_set_mode(int led, int mode, uint32_t arg) {}
void pcan_can_poll(void) {}
uint32_t pcan_can_msg_time(const struct t_can_msg *m, uint32_t n, uint32_t d) { return 1; }
int pcan_can_init_ex(int bus, uint32_t rate) { return 0; }
void pcan_can_set_silent(int b, uint8_t mode) {}
void pcan_can_set_iso_mode(int b, uint8_t mode) {}
void pcan_can_set_20ab_mode(int b, uint8_t mode) {}
static unsigned active[CAN_BUS_TOTAL];
static int fail_start = -1;
static void (*report_status[CAN_BUS_TOTAL])(uint8_t, uint8_t);
int pcan_can_set_bus_active(int b, uint16_t on)
{
  starts += on;
  active[b] = on && b != fail_start;
  return on && !active[b] ? -1 : 0;
}
void pcan_can_tx_abort(int b) {}
uint32_t pcan_can_tx_free_slots(int b) { return can_free; }
int pcan_can_set_nominal_timing(int b, uint32_t brp, uint32_t t1, uint32_t t2, uint32_t sjw)
{
  ++timings;
  last_cycles = brp * (1U + t1 + t2);
  return 0;
}
static uint32_t fast_cycles;
int pcan_can_set_data_timing(int bus, uint32_t brp, uint32_t tseg1, uint32_t tseg2, uint32_t sjw)
{
  assert(bus == 0 && sjw && sjw <= tseg2);
  fast_cycles = brp * (1U + tseg1 + tseg2);
  return 0;
}
int pcan_can_write(int b, struct t_can_msg *m) { sent = *m; return 0; }
void pcan_can_install_rx_callback(int b, int (*cb)(uint8_t, struct t_can_msg *)) { receive[b] = cb; }
void pcan_can_install_tx_callback(int b, int (*cb)(uint8_t, struct t_can_msg *)) {}
void pcan_can_install_status_callback(int b, void (*cb)(uint8_t, uint8_t))
{
  report_status[b] = cb;
}

static void setup(uint8_t type, uint8_t req, uint16_t value, uint16_t len)
{
  struct usb_setup_packet packet = { type, req, value, 0U, len };
  usbd_event_ep0_setup_complete_handler(0U, (uint8_t *)&packet);
}

static void expect_result(unsigned channel, uint16_t type, uint8_t flags)
{
  unsigned before = writes;
  pcan_protocol_poll();
  assert(writes == before + 1 && in_len == 20);
  struct ucan_status_msg status;
  memcpy(&status, in, sizeof(status));
  assert(status.type == type && status.channel_p_w_b == (flags | channel));
  usbd_event_ep_in_complete_handler(0, 0x82, in_len);
}

static void check_dual_start(void)
{
  /* At 80 MHz these bit periods include the fractional nominal rates. */
  const uint32_t ns[] = {2000, 1000, 1250, 4000, 5000, 8000, 10000, 10500,
                         12000, 20000, 21000, 25000, 30000, 50000, 100000, 200000};
  const struct ucan_command stop = { .opcode_channel = UCAN_CMD_RESET_MODE };
  const struct ucan_command start = { .opcode_channel = UCAN_CMD_NORMAL_MODE };
  uint8_t ended[64] = {0};
  memset(ended, 0xff, 8);
  memcpy(ended + 8, &stop, 8); /* stale command after EOC must never run */
  for (unsigned i = 0; i < sizeof(ns) / sizeof(ns[0]); ++i)
  {
    for (unsigned ch = 0; ch < 2; ++ch)
    {
      struct ucan_command reset = { .opcode_channel = UCAN_CMD_OPCODE_CHANNEL(ch, UCAN_CMD_RESET_MODE) };
      struct ucan_timing_slow timing = {
        UCAN_CMD_OPCODE_CHANNEL(ch, UCAN_CMD_TIMING_SLOW), 0, 1, 1, 12, ns[i] / 200U - 1U
      };
      /* 800k, 95.238k, 47.619k use 10 TQ instead of 16. */
      if (ns[i] % 200U)
      {
        timing.tseg1 = 6;
        timing.brp = ns[i] / 125U - 1U;
      }
      struct ucan_command normal = { .opcode_channel = UCAN_CMD_OPCODE_CHANNEL(ch, UCAN_CMD_NORMAL_MODE) };
      send_out(1, &reset, 8);
      send_out(1, &timing, 8);
      send_out(1, ended, sizeof(ended));
      send_out(1, &normal, 8); /* a new command without an intervening ZLP */
      pcan_usb_device_poll();
      assert(last_cycles == ns[i] * 80U / 1000U && active[ch]);
      assert(ch == 0 || active[0]);
      expect_result(ch, UCAN_MSG_STATUS, 0);
    }
  }

  fail_start = 0;
  send_out(1, &stop, 8);
  send_out(1, &start, 8);
  pcan_usb_device_poll();
  assert(!active[0] && active[1]);
  expect_result(0, UCAN_MSG_ERROR, UCAN_ERMSG_OTHER_ERROR << 4);
  fail_start = -1;

  const struct ucan_timing_slow invalid = { .opcode_channel = UCAN_CMD_TIMING_SLOW };
  send_out(1, &invalid, 8);
  send_out(1, &start, 8);
  pcan_usb_device_poll();
  assert(!active[0] && active[1]);
  expect_result(0, UCAN_MSG_ERROR, UCAN_ERMSG_OTHER_ERROR << 4);

  const struct ucan_timing_slow good = { UCAN_CMD_TIMING_SLOW, 0, 1, 1, 12, 9 };
  send_out(1, &good, 8);
  send_out(1, &start, 8);
  pcan_usb_device_poll();
  assert(active[0] && active[1] && last_cycles == 160);
  expect_result(0, UCAN_MSG_STATUS, 0);
  report_status[0](0, 8);
  expect_result(0, UCAN_MSG_STATUS, 0x80);
}

int main(void)
{
  pcan_protocol_init();
  pcan_usb_device_init();
  usbd_event_reset_handler(0U);
  setup(0x80, 6, 0x100, 18);
  assert(in_len == 18 && in[16] == 0 && in[17] == 1);
  setup(0x80, 6, 0x200, 111);
  assert(in_len == 111 && in[4] == 2);
  for (unsigned i = 0; i < 12; ++i)
  {
    const uint8_t *ep = &in[18 + i * 7 + (i >= 6 ? 9 : 0)];
    assert(ep[2] == ((1 + i/2) | (i%2 ? 0U : 128U)));
    assert(ep[3] == 2 && ep[4] == 64 && ep[5] == 0);
  }
  for (int i = 4; i <= 6; ++i)
  {
    setup(0x80, 6, 0x300 + i, 255);
    assert(in_len > 2 && in[1] == 3);
  }
  setup(0, 9, 1, 0);
  pcan_usb_device_poll();
  assert(usb_device_is_configured(0U));
  setup(0xc3, USB_VENDOR_REQUEST_INFO, USB_VENDOR_REQUEST_wVALUE_INFO_FIRMWARE, 84);
  assert(in_len == 36 && in[0] == 36 && stalls == 0);
  setup(0x43, USB_VENDOR_REQUEST_FKT, USB_VENDOR_REQUEST_wVALUE_SETFKT_INTERFACE_DRIVER_LOADED, 2);
  const uint8_t loaded[] = { 0, 1 };
  send_out(0, loaded, 2);
  pcan_usb_device_poll();
  assert(stalls == 0);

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
    send_out(1, &fast, sizeof(fast));
    pcan_usb_device_poll();
    assert(fast_cycles * mbps[i] == 80);
  }

  struct ucan_timing_slow slow = { UCAN_CMD_TIMING_SLOW, 0, 1, 1, 12, 999 };
  uint8_t packet[64] = { 0 };
  memcpy(packet, &slow, 8);
  packet[8] = packet[9] = 0xff;
  send_out(1, packet, 64);
  slow.brp = 19;
  memcpy(packet, &slow, 8);
  for (unsigned i = 1; i < 8; ++i) send_out(1, packet, 64);
  assert(!timings); /* ISR must not program CAN */
  pcan_usb_device_poll();
  pcan_usb_device_poll();
  assert(timings == 1 && last_cycles == 16000 && !starts);
  send_out(1, &slow, 8);
  pcan_usb_device_poll();
  assert(timings == 2 && last_cycles == 320);
  send_out(1, packet, 64);
  send_out(1, NULL, 0);
  send_out(1, &slow, 8);
  pcan_usb_device_poll();
  assert(timings == 4);
  memset(packet, 0, sizeof(packet));
  for (unsigned i = 0; i < 7; ++i) send_out(1, packet, 64);
  memcpy(&packet[48], &slow, 8);
  packet[56] = UCAN_CMD_NORMAL_MODE;
  send_out(1, packet, 64);
  pcan_usb_device_poll();
  pcan_usb_device_poll();
  assert(timings == 5 && starts == 1);
#ifdef XCAN_DASHBOARD
  struct dashboard_channel ch;
  dashboard_channel_read(0, &ch);
  assert(ch.active && !ch.invalid && ch.nominal_bps == 250000 && ch.data_bps == 10000000);
  dashboard_channel_read(1, &ch);
  assert(!ch.active && !ch.load_pct);
#endif
  pcan_protocol_poll();
  usbd_event_ep_in_complete_handler(0, 0x82, in_len);

  struct t_can_msg msg = { .size = 8, .id = 0x7e8 };
  writes = 0;
  assert(receive[0](0, &msg) == 0);
  assert(writes == 1 && in_len == 40);
  assert(!memcmp(in + 36, "\0\0\0\0", 4));
  msg.size = 32;
  assert(receive[1](1, &msg) == 0);
  assert(writes == 1); /* busy, hold for retry */
  usbd_event_ep_in_complete_handler(0, 0x82, 40);
  pcan_protocol_poll();
  assert(writes == 2 && in_len == 64);
  usbd_event_ep_in_complete_handler(0, 0x82, 64);
  assert(writes == 3 && in_len == 0);
  usbd_event_ep_in_complete_handler(0, 0x82, 0);
  assert(writes == 3);

  /* 64-byte CAN FD payload spans two FS bulk packets. */
  uint8_t fd[sizeof(struct ucan_tx_msg) + 64] = { 0 };
  struct ucan_tx_msg header = {
    .size = sizeof(fd), .type = UCAN_MSG_CAN_TX, .can_id = 0x18daf110,
    .channel_dlc = UCAN_MSG_CHANNEL_DLC(1, 15), .client = 7, .tag_low = 42,
    .flags = UCAN_MSG_EXT_ID | UCAN_MSG_EXT_DATA_LEN | UCAN_MSG_BITRATE_SWITCH | UCAN_MSG_API_SRR
  };
  memcpy(fd, &header, sizeof(header));
  fd[sizeof(fd) - 1] = 0xab;
  send_out(3, fd, 64);
  pcan_usb_device_poll();
  assert(sent.size == 0);
  send_out(3, fd + 64, sizeof(fd) - 64);
  pcan_usb_device_poll();
  assert(sent.size == 64 && sent.data[63] == 0xab && sent.id == header.can_id);
  assert(sent.dummy == 7 && sent.tag_low == 42 && (sent.flags & MSG_FLAG_BRS));

  can_free = 0;
  send_out(2, NULL, 0);
  assert(!out[2] && out[1] && out[3]);
  can_free = 127;
  pcan_usb_device_poll();
  assert(out[2]);
  check_dual_start();
  unsigned before_reset = timings;
  setup(0x80, 6, 0x700, 111); /* FS only, stall other-speed descriptor */
  assert(stalls > 0);
  send_out(1, &slow, 8);
  usbd_event_reset_handler(0);
  pcan_usb_device_poll();
  assert(timings == before_reset);
  puts("PASS: dual-channel startup at 16 rates, error reporting, descriptors, vendor OTHER, CMDOUT/EOC, bus start, IN 40/64/ZLP, backpressure and reset");
  return 0;
}
