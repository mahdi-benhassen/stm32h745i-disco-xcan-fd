#pragma once
#include <stdint.h>

typedef enum
{
  USBD_OK = 0,
  USBD_BUSY = 1,
  USBD_EMEM = 2,
  USBD_FAIL = 3
} USBD_StatusTypeDef;

typedef struct
{
  uint8_t  bmRequest;
  uint8_t  bRequest;
  uint16_t wValue;
  uint16_t wIndex;
  uint16_t wLength;
} USBD_SetupReqTypedef;

typedef struct
{
  uint32_t dev_speed;
  uint32_t dev_state;
  void    *pClassData;
  void    *pData;
} USBD_HandleTypeDef;

typedef struct
{
  uint32_t dummy;
} USBD_ClassTypeDef;

#define USB_REQ_RECIPIENT_DEVICE    0x00U
#define USB_REQ_RECIPIENT_INTERFACE 0x01U
#define USB_REQ_RECIPIENT_ENDPOINT  0x02U
#define USB_REQ_RECIPIENT_OTHER     0x03U
#define USBD_SPEED_HIGH             0U
#define USBD_SPEED_FULL             1U
#define USBD_STATE_CONFIGURED       3U
