#pragma once
#include <stdint.h>

typedef int HAL_StatusTypeDef;
typedef int LTDC_HandleTypeDef;
#define HAL_OK 0
#define BSP_ERROR_NONE 0
#define LCD_ORIENTATION_LANDSCAPE 1
#define LCD_PIXEL_FORMAT_RGB565 2
extern uint16_t ram[512 * 1024];
#define LCD_LAYER_0_ADDRESS ((uintptr_t)ram)
int BSP_LCD_InitEx(unsigned id, int orientation, int format, unsigned w, unsigned h);
void BSP_LCD_DisplayOn(unsigned id);
void BSP_LCD_SetBrightness(unsigned id, unsigned percent);
uint32_t HAL_GetTick(void);
