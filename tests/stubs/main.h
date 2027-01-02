#pragma once
#include <stdint.h>
#include <assert.h>

#define HAL_OK 0
#define RCC_PERIPHCLK_USB 1
#define RCC_PERIPHCLK_LTDC 2
#define RCC_PLL3VCIRANGE_2 2
#define RCC_USBCLKSOURCE_PLL3 3
#define USB_OTG_FS2_P_Pin 1
#define USB_OTG_FS2_N_Pin 2
#define GPIO_MODE_AF_PP 0
#define GPIO_SPEED_FREQ_VERY_HIGH 0
#define GPIO_AF10_OTG1_FS 0
#define OTG_FS_IRQn 0
#define __DMB() ((void)0)
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_USB_OTG_FS_CLK_ENABLE() ((void)0)
#define HAL_PWREx_EnableUSBVoltageDetector() ((void)0)
#define HAL_NVIC_SetPriority(...) ((void)0)
#define HAL_NVIC_EnableIRQ(...) ((void)0)
#define HAL_NVIC_DisableIRQ(...) ((void)0)
#define HAL_GPIO_Init(port, pins) ((void)(pins))
#ifdef XCAN_DASHBOARD
#define HAL_RCCEx_PeriphCLKConfig(clocks) check_lcd_clock(clocks)
#else
#define HAL_RCCEx_PeriphCLKConfig(clocks) ((void)(clocks), HAL_OK)
#endif
#define Error_Handler() assert(0)
#define HAL_GetUIDw0() 1234U
typedef struct {
  uint32_t PeriphClockSelection, UsbClockSelection;
  struct { uint32_t PLL3M, PLL3N, PLL3P, PLL3Q, PLL3R, PLL3RGE; } PLL3;
} RCC_PeriphCLKInitTypeDef;
int check_lcd_clock(const RCC_PeriphCLKInitTypeDef *clocks);
typedef struct { uint32_t Pin, Mode, Speed, Alternate; } GPIO_InitTypeDef;
typedef struct { uint32_t DSTS; } USB_OTG_DeviceTypeDef;
extern USB_OTG_DeviceTypeDef mock_usb;
#define USB_OTG_FS_PERIPH_BASE ((uintptr_t)&mock_usb)
#define USB_OTG_DEVICE_BASE 0U
#define __HAL_RCC_USB_OTG_FS_CLK_DISABLE() ((void)0)
