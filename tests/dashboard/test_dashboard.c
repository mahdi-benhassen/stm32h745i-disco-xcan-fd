#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "stm32h745i_discovery_lcd.h"
#include "dashboard.h"
#include "pcanpro_can.h"
#include "pcan_usb_device.h"
#include "pcanpro_protocol.h"

uint16_t ram[512 * 1024];
static uint16_t initial[480 * 272];
static unsigned tick, polls, samples, fail = 1;
static int display_on;

int BSP_LCD_InitEx(unsigned id, int orientation, int format, unsigned w, unsigned h)
{
  assert(!id && orientation == 1 && format == 2 && w == 480 && h == 272);
  return fail;
}
void BSP_LCD_DisplayOn(unsigned id) { assert(!id); display_on = 1; }
void BSP_LCD_SetBrightness(unsigned id, unsigned percent) { assert(!id && percent <= 100); }
uint32_t HAL_GetTick(void) { return tick; }
void pcan_usb_device_poll(void) { ++polls; }
void pcan_protocol_poll(void) { ++polls; }

void dashboard_channel_read(unsigned bus, struct dashboard_channel *s)
{
  assert(bus < CAN_BUS_TOTAL);
  ++samples;
  *s = (struct dashboard_channel){500000, 2000000, tick ? 43 : 0, !!tick, 0, bus, 0};
}

int pcan_can_stats(int bus, struct t_can_stats *s)
{
  *s = (struct t_can_stats){.rx_msgs = tick * 7, .tx_msgs = tick, .status = bus && tick ? 8 : 0};
  return sizeof(*s);
}

int main(void)
{
  dashboard_init();
  dashboard_poll();
  assert(!display_on && !samples && !polls);
  fail = 0;
  dashboard_init();
  assert(display_on && samples == 2 && !polls);
  memcpy(initial, ram, sizeof(initial));
  tick = 249;
  dashboard_poll();
  assert(samples == 2 && !polls);
  tick = 250;
  dashboard_poll();
  assert(samples == 4 && polls > 0 && !(polls % 2));
  assert(memcmp(initial, ram, sizeof(initial)) != 0);
  for (unsigned i = 480 * 272; i < 0x80000 / 2; ++i) assert(ram[i] == 0);
#ifdef XCAN_SAVE_FRAME
  FILE *image = fopen("dashboard.rgb565", "wb");
  assert(image && fwrite(ram, sizeof(initial), 1, image) == 1);
  fclose(image);
#endif
  puts("PASS: LCD unavailable, initial render, 250 ms refresh, framebuffer bounds, transport polls");
  return 0;
}
