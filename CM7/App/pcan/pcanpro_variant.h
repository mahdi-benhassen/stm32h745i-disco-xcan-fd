#pragma once
#include "main.h"

/* STM32H745I-DISCO LED mapping matching thakurpaudel/PCAN 2-LED scheme.
 * Onboard LED1 (Green, PJ2) and LED2 (Red, PI13) are active-LOW. */
#define LED_STAT_PORT    LED1_GPIO_Port
#define LED_STAT_PIN     LED1_Pin

#define LED_CH0_TX_PORT  LED2_GPIO_Port
#define LED_CH0_TX_PIN   LED2_Pin
#define LED_CH0_RX_PORT  LED2_GPIO_Port
#define LED_CH0_RX_PIN   LED2_Pin

#define LED_CH1_TX_PORT  LED2_GPIO_Port
#define LED_CH1_TX_PIN   LED2_Pin
#define LED_CH1_RX_PORT  LED2_GPIO_Port
#define LED_CH1_RX_PIN   LED2_Pin

#define LED_ON           GPIO_PIN_RESET
#define LED_OFF          GPIO_PIN_SET

#define IO_HW_INIT()     do { } while (0)
