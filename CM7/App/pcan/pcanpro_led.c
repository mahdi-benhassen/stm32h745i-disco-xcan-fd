#include "gpio.h"
#include "main.h"
#include "pcanpro_led.h"
#include "pcanpro_timestamp.h"
#include "pcanpro_variant.h"
#include <assert.h>

static struct
{
  uint32_t arg;
  uint32_t delay;
  uint32_t timestamp;
  uint16_t mode;
  uint8_t state;
} led_mode_array[LED_TOTAL] = {0};

void pcan_led_init(void)
{
  IO_HW_INIT();
  HAL_GPIO_WritePin(LED_STAT_PORT, LED_STAT_PIN, LED_OFF);
  HAL_GPIO_WritePin(LED_CH0_TX_PORT, LED_CH0_TX_PIN, LED_OFF);
  HAL_GPIO_WritePin(LED_CH0_RX_PORT, LED_CH0_RX_PIN, LED_OFF);
  HAL_GPIO_WritePin(LED_CH1_TX_PORT, LED_CH1_TX_PIN, LED_OFF);
  HAL_GPIO_WritePin(LED_CH1_RX_PORT, LED_CH1_RX_PIN, LED_OFF);
}

void pcan_led_set_mode(int led, int mode, uint32_t arg)
{
  assert(led >= 0 && led < LED_TOTAL);

  led_mode_array[led].mode = (uint16_t)mode;
  if (!led_mode_array[led].timestamp)
  {
    uint32_t now = pcan_timestamp_millis();
    led_mode_array[led].timestamp = (now != 0U) ? now : 1U;
  }
  led_mode_array[led].delay = 0U;

  if (mode == LED_MODE_BLINK_FAST || mode == LED_MODE_BLINK_SLOW)
  {
    led_mode_array[led].delay = (mode == LED_MODE_BLINK_FAST) ? 50U : 200U;
    if (arg != 0xFFFFFFFFU)
    {
      arg = pcan_timestamp_millis() + arg;
    }
  }

  led_mode_array[led].arg = arg;
}

static void _led_update_state(int led, uint8_t state)
{
  GPIO_PinState pin_state = state ? LED_ON : LED_OFF;

  switch (led)
  {
    case LED_STAT:
      HAL_GPIO_WritePin(LED_STAT_PORT, LED_STAT_PIN, pin_state);
      break;
    case LED_CH0_TX:
      HAL_GPIO_WritePin(LED_CH0_TX_PORT, LED_CH0_TX_PIN, pin_state);
      break;
    case LED_CH0_RX:
      HAL_GPIO_WritePin(LED_CH0_RX_PORT, LED_CH0_RX_PIN, pin_state);
      break;
    case LED_CH1_TX:
      HAL_GPIO_WritePin(LED_CH1_TX_PORT, LED_CH1_TX_PIN, pin_state);
      break;
    case LED_CH1_RX:
      HAL_GPIO_WritePin(LED_CH1_RX_PORT, LED_CH1_RX_PIN, pin_state);
      break;
    default:
      break;
  }
}

void pcan_led_poll(void)
{
  uint32_t ts_ms = pcan_timestamp_millis();

  for (int i = 0; i < LED_TOTAL; i++)
  {
    if (!led_mode_array[i].timestamp)
    {
      continue;
    }
    if ((uint32_t)(ts_ms - led_mode_array[i].timestamp) < led_mode_array[i].delay)
    {
      continue;
    }

    switch (led_mode_array[i].mode)
    {
      default:
      case LED_MODE_DEVICE:
        led_mode_array[i].timestamp = 0U;
        break;
      case LED_MODE_OFF:
      case LED_MODE_ON:
        led_mode_array[i].state = (led_mode_array[i].mode == LED_MODE_ON) ? 1U : 0U;
        led_mode_array[i].timestamp = 0U;
        break;
      case LED_MODE_BLINK_FAST:
      case LED_MODE_BLINK_SLOW:
        led_mode_array[i].state ^= 1U;
        led_mode_array[i].timestamp += led_mode_array[i].delay;
        if ((led_mode_array[i].arg != 0xFFFFFFFFU) &&
            ((int32_t)(ts_ms - led_mode_array[i].arg) >= 0))
        {
          pcan_led_set_mode(i, LED_MODE_OFF, 0U);
        }
        break;
    }

    _led_update_state(i, led_mode_array[i].state);
  }
}
