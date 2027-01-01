#include <stdio.h>
#include <string.h>
#include "dashboard.h"
#include "lvgl.h"
#include "stm32h745i_discovery_lcd.h"
#include "pcanpro_can.h"
#include "pcanpro_protocol.h"
#include "pcan_usb_device.h"

#define WIDTH 480
#define HEIGHT 272
#define ROWS 12
#define MINT 0x56e2ba
#define AMBER 0xffbe70
#define WHITE 0xf0f6ff
#define MUTED 0xa0b6cc

struct panel
{
  lv_obj_t *state, *timing, *counts, *load;
};
static struct panel panels[CAN_BUS_TOTAL];
static lv_disp_drv_t driver;
static lv_disp_draw_buf_t buffer;
static uint32_t last_update;
static int ready;

/* USB and LTDC already share PLL3. Do not let the BSP replace the USB clock. */
HAL_StatusTypeDef MX_LTDC_ClockConfig(LTDC_HandleTypeDef *handle)
{
  (void)handle;
  return HAL_OK;
}

static void flush(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *pixels)
{
  lv_color_t *frame = (lv_color_t *)LCD_LAYER_0_ADDRESS;
  const unsigned width = lv_area_get_width(area);
  for (int y = area->y1; y <= area->y2; ++y)
  {
    memcpy(frame + WIDTH * y + area->x1, pixels, width * sizeof(*pixels));
    pixels += width;
  }
  lv_disp_flush_ready(drv);
  /* Service the adapter between tiles, including a full-screen repaint.
   * The first render happens before USB initialization. */
  if (ready)
  {
    pcan_usb_device_poll();
    pcan_protocol_poll();
  }
}

static lv_obj_t *label(lv_obj_t *parent, int x, int y, const lv_font_t *font,
                       uint32_t color, const char *text)
{
  lv_obj_t *obj = lv_label_create(parent);
  lv_obj_set_style_text_color(obj, lv_color_hex(color), 0);
  lv_obj_set_style_text_font(obj, font, 0);
  lv_label_set_text(obj, text);
  lv_obj_set_pos(obj, x, y);
  return obj;
}

static void set_text(lv_obj_t *obj, const char *text)
{
  if (strcmp(lv_label_get_text(obj), text) != 0) lv_label_set_text(obj, text);
}

static void update_panel(unsigned i)
{
  struct dashboard_channel ch;
  struct t_can_stats stats = {0};
  dashboard_channel_read(i, &ch);
  pcan_can_stats(i, &stats);
  struct panel *p = &panels[i];
  const char *state = ch.invalid ? "TIMING" : !ch.active ? "IDLE" :
                      (stats.status & 8U) ? "BUS OFF" : (stats.status & 2U) ? "PASSIVE" :
                      (stats.status & 4U) ? "WARNING" : ch.listen ? "LISTEN" : "ACTIVE";
  if (strcmp(lv_label_get_text(p->state), state) != 0)
  {
    lv_obj_set_style_text_color(p->state, lv_color_hex(ch.invalid || stats.status ?
                                AMBER : ch.active ? MINT : MUTED), 0);
    lv_label_set_text(p->state, state);
  }
  char line[80];
  if (ch.classic)
    snprintf(line, sizeof(line), "CAN    %lu bit/s", (unsigned long)ch.nominal_bps);
  else
    snprintf(line, sizeof(line), "FD    %lu bit/s    /    %lu kbit/s",
             (unsigned long)ch.nominal_bps, (unsigned long)(ch.data_bps / 1000U));
  set_text(p->timing, line);
  snprintf(line, sizeof(line), "RX %lu    TX %lu    ERR %lu    LOST %lu",
           (unsigned long)stats.rx_msgs, (unsigned long)stats.tx_msgs,
           (unsigned long)(stats.rx_errs + stats.tx_errs), (unsigned long)stats.rx_ovfs);
  set_text(p->counts, line);
  snprintf(line, sizeof(line), "LOAD  %lu%%", (unsigned long)ch.load_pct);
  set_text(p->load, line);
}

void dashboard_init(void)
{
  if (BSP_LCD_InitEx(0, LCD_ORIENTATION_LANDSCAPE, LCD_PIXEL_FORMAT_RGB565,
                     WIDTH, HEIGHT) != BSP_ERROR_NONE) return;
  lv_init();
  lv_disp_draw_buf_init(&buffer, (void *)(LCD_LAYER_0_ADDRESS + 0x80000U), NULL, WIDTH * ROWS);
  lv_disp_drv_init(&driver);
  driver.hor_res = WIDTH;
  driver.ver_res = HEIGHT;
  driver.flush_cb = flush;
  driver.draw_buf = &buffer;
  lv_disp_t *disp = lv_disp_drv_register(&driver);
  if (!disp) return;
  lv_obj_t *screen = lv_scr_act();
  lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);
  lv_obj_set_style_bg_color(screen, lv_color_hex(0x0b1623), 0);
  label(screen, 16, 9, &lv_font_montserrat_20, WHITE, "XCAN   /   Bus monitor");
  label(screen, 333, 13, &lv_font_montserrat_14, MUTED, "STM32H745I");
  for (unsigned i = 0; i < CAN_BUS_TOTAL; ++i)
  {
    lv_obj_t *card = lv_obj_create(screen);
    lv_obj_remove_style_all(card);
    lv_obj_set_size(card, 456, 104);
    lv_obj_set_pos(card, 12, 42 + 112 * i);
    lv_obj_set_style_bg_color(card, lv_color_hex(0x182c40), 0);
    lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(card, 8, 0);
    lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);
    label(card, 12, 9, &lv_font_montserrat_20, i ? 0x78bcff : MINT, i ? "CAN 2" : "CAN 1");
    panels[i].state = label(card, 112, 12, &lv_font_montserrat_16, MUTED, "");
    panels[i].load = label(card, 334, 12, &lv_font_montserrat_16, WHITE, "");
    panels[i].timing = label(card, 12, 41, &lv_font_montserrat_16, WHITE, "");
    panels[i].counts = label(card, 12, 74, &lv_font_montserrat_14, MUTED, "");
    lv_obj_set_width(panels[i].counts, 432);
    lv_label_set_long_mode(panels[i].counts, LV_LABEL_LONG_DOT);
    update_panel(i);
  }
  lv_refr_now(disp);
  BSP_LCD_SetBrightness(0, 80);
  BSP_LCD_DisplayOn(0);
  last_update = HAL_GetTick();
  ready = 1;
}

void dashboard_poll(void)
{
  if (!ready) return;
  uint32_t now = HAL_GetTick();
  uint32_t elapsed = now - last_update;
  if (elapsed < 250U) return;
  last_update = now;
  lv_tick_inc(elapsed);
  for (unsigned i = 0; i < CAN_BUS_TOTAL; ++i) update_panel(i);
  lv_timer_handler();
}
