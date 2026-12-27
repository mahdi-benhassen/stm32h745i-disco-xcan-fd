#pragma once
#include <stdint.h>

#define __IO volatile

typedef struct { volatile uint32_t ESR; } CAN_TypeDef;
typedef struct { volatile uint32_t IDR, BSRR, ODR; } GPIO_TypeDef;
typedef struct { volatile uint32_t AHB1ENR; } RCC_TypeDef;
typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;

typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;

#define ENABLE  1U
#define DISABLE 0U

#define CAN_MODE_NORMAL   0U
#define CAN_MODE_LOOPBACK 1U
#define CAN_MODE_SILENT   2U
#define CAN_ID_STD        0U
#define CAN_ID_EXT        4U
#define CAN_RTR_DATA      0U
#define CAN_RTR_REMOTE    2U
#define CAN_TX_MAILBOX0   1U
#define CAN_TX_MAILBOX1   2U
#define CAN_TX_MAILBOX2   4U
#define CAN_RX_FIFO0      0U
#define CAN_RX_FIFO1      1U
#define CAN_FILTERMODE_IDMASK 0U
#define CAN_FILTERMODE_IDLIST 1U
#define CAN_FILTERSCALE_32BIT 1U
#define CAN_FILTERSCALE_16BIT 0U
#define CAN_FILTER_FIFO0      0U
#define CAN_SJW_1TQ 1U
#define CAN_SJW_2TQ 2U
#define CAN_SJW_3TQ 3U
#define CAN_SJW_4TQ 4U
#define CAN_BS1_1TQ 1U
#define CAN_BS1_2TQ 2U
#define CAN_BS1_3TQ 3U
#define CAN_BS1_4TQ 4U
#define CAN_BS1_5TQ 5U
#define CAN_BS1_6TQ 6U
#define CAN_BS1_7TQ 7U
#define CAN_BS1_8TQ 8U
#define CAN_BS1_9TQ 9U
#define CAN_BS1_10TQ 10U
#define CAN_BS1_11TQ 11U
#define CAN_BS1_12TQ 12U
#define CAN_BS1_13TQ 13U
#define CAN_BS1_14TQ 14U
#define CAN_BS1_15TQ 15U
#define CAN_BS1_16TQ 16U
#define CAN_BS2_1TQ 1U
#define CAN_BS2_2TQ 2U
#define CAN_BS2_3TQ 3U
#define CAN_BS2_4TQ 4U
#define CAN_BS2_5TQ 5U
#define CAN_BS2_6TQ 6U
#define CAN_BS2_7TQ 7U
#define CAN_BS2_8TQ 8U

#define CAN_IT_TX_MAILBOX_EMPTY     (1U << 0)
#define CAN_IT_RX_FIFO0_MSG_PENDING (1U << 1)
#define CAN_IT_RX_FIFO1_MSG_PENDING (1U << 4)
#define CAN_IT_ERROR_WARNING        (1U << 8)
#define CAN_IT_ERROR_PASSIVE        (1U << 9)
#define CAN_IT_LAST_ERROR_CODE      (1U << 11)
#define CAN_IT_ERROR                (1U << 15)
#define HAL_CAN_ERROR_TX_TERR0      (1U << 17)
#define HAL_CAN_ERROR_TX_TERR1      (1U << 19)
#define HAL_CAN_ERROR_TX_TERR2      (1U << 21)

#define GPIO_MODE_AF_PP             2U
#define GPIO_MODE_OUTPUT_PP         1U
#define GPIO_NOPULL                 0U
#define GPIO_PULLUP                 1U
#define GPIO_SPEED_FREQ_VERY_HIGH   3U
#define GPIO_SPEED_FREQ_LOW         0U
#define GPIO_AF9_CAN1               9U
#define GPIO_AF9_CAN2               9U
#define GPIO_PIN_0                  (1U << 0)
#define GPIO_PIN_1                  (1U << 1)
#define GPIO_PIN_5                  (1U << 5)
#define GPIO_PIN_6                  (1U << 6)
#define GPIO_PIN_8                  (1U << 8)
#define GPIO_PIN_9                  (1U << 9)
#define GPIO_PIN_11                 (1U << 11)
#define GPIO_PIN_12                 (1U << 12)
#define GPIO_PIN_13                 (1U << 13)
#define GPIO_PIN_14                 (1U << 14)

#define RCC_AHB1ENR_GPIOAEN         (1U << 0)
#define RCC_AHB1ENR_GPIOBEN         (1U << 1)
#define RCC_AHB1ENR_GPIOCEN         (1U << 2)
#define RCC_AHB1ENR_GPIODEN         (1U << 3)
#define RCC_AHB1ENR_GPIOEEN         (1U << 4)

#define __HAL_RCC_CAN1_IS_CLK_ENABLED() (1)
#define __HAL_RCC_CAN2_IS_CLK_ENABLED() (1)
#define __HAL_RCC_CAN1_CLK_ENABLE()     do {} while (0)
#define __HAL_RCC_CAN2_CLK_ENABLE()     do {} while (0)
#define __HAL_RCC_CAN1_CLK_DISABLE()    do {} while (0)
#define __HAL_RCC_CAN2_CLK_DISABLE()    do {} while (0)
#define HAL_NVIC_SetPriority(a, b, c)   do {} while (0)
#define HAL_NVIC_EnableIRQ(a)           do {} while (0)
#define HAL_NVIC_DisableIRQ(a)          do {} while (0)

#define CAN1_TX_IRQn   19
#define CAN1_RX0_IRQn  20
#define CAN1_RX1_IRQn  21
#define CAN1_SCE_IRQn  22
#define CAN2_TX_IRQn   63
#define CAN2_RX0_IRQn  64
#define CAN2_RX1_IRQn  65
#define CAN2_SCE_IRQn  66

typedef struct
{
  uint32_t Mode, TimeTriggeredMode, AutoBusOff, AutoWakeUp, AutoRetransmission;
  uint32_t ReceiveFifoLocked, TransmitFifoPriority, SyncJumpWidth, Prescaler, TimeSeg1, TimeSeg2;
} CAN_InitTypeDef;

typedef struct
{
  CAN_TypeDef    *Instance;
  CAN_InitTypeDef Init;
} CAN_HandleTypeDef;

typedef struct
{
  uint32_t FilterMode, FilterScale, FilterIdHigh, FilterIdLow, FilterMaskIdHigh, FilterMaskIdLow;
  uint32_t FilterFIFOAssignment, FilterActivation, FilterBank, SlaveStartFilterBank;
} CAN_FilterTypeDef;

typedef struct
{
  uint32_t StdId, ExtId, IDE, RTR, DLC, TransmitGlobalTime;
} CAN_TxHeaderTypeDef;

typedef struct
{
  uint32_t StdId, ExtId, IDE, RTR, DLC;
} CAN_RxHeaderTypeDef;

extern CAN_TypeDef stub_can1, stub_can2;
extern GPIO_TypeDef stub_gpio;
extern RCC_TypeDef stub_rcc;

#define CAN1  (&stub_can1)
#define CAN2  (&stub_can2)
#define RCC   (&stub_rcc)
#define GPIOA (&stub_gpio)
#define GPIOB (&stub_gpio)
#define GPIOC (&stub_gpio)
#define GPIOD (&stub_gpio)
#define GPIOE (&stub_gpio)

static inline void HAL_GPIO_Init(GPIO_TypeDef *g, GPIO_InitTypeDef *i) { (void)g; (void)i; }
static inline void HAL_GPIO_DeInit(GPIO_TypeDef *g, uint32_t p) { (void)g; (void)p; }

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h, CAN_FilterTypeDef *f);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, CAN_TxHeaderTypeDef *hdr, const uint8_t *d, uint32_t *mb);
HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h, uint32_t it);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *h, uint32_t mb);
void HAL_CAN_IRQHandler(CAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h, uint32_t fifo, CAN_RxHeaderTypeDef *hdr, uint8_t *d);
uint32_t HAL_CAN_GetError(CAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_CAN_ResetError(CAN_HandleTypeDef *h);
