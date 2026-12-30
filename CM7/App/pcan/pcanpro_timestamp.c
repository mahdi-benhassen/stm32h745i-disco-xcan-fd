#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_tim.h"
#include "tim.h"
#include "pcanpro_timestamp.h"

void pcan_timestamp_init(void)
{
  if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
}

uint32_t pcan_timestamp_millis(void)
{
  return HAL_GetTick();
}

uint32_t pcan_timestamp_us(void)
{
  return TIM2->CNT;
}
