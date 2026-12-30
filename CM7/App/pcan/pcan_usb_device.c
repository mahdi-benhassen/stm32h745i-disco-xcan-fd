#include "pcan_usb_device.h"
#include "pcan_usbd_desc.h"
#include "pcanpro_led.h"
#include "pcanpro_usbd.h"
#include "usbd_core.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

USBD_HandleTypeDef h_pcan_usb_device;
extern void Error_Handler(void);

#ifndef USB_MODULE_ID
#define USB_MODULE_ID DEVICE_FS
#endif

void pcan_usb_device_init(void)
{
  if (USBD_Init(&h_pcan_usb_device, &pcan_usbd_desc, USB_MODULE_ID) != USBD_OK)
  {
    Error_Handler();
  }
  if (USBD_RegisterClass(&h_pcan_usb_device, &usbd_pcanpro) != USBD_OK)
  {
    Error_Handler();
  }
  if (USBD_Stop(&h_pcan_usb_device) != USBD_OK)
  {
    Error_Handler();
  }

  HAL_Delay(1000);

  if (USBD_Start(&h_pcan_usb_device) != USBD_OK)
  {
    Error_Handler();
  }
}

void pcan_usb_device_poll(void)
{
  HAL_PCD_IRQHandler((PCD_HandleTypeDef *)h_pcan_usb_device.pData);
}

uint16_t pcan_usb_frame_number(void)
{
  uint32_t USBx_BASE =
      (uint32_t)(((PCD_HandleTypeDef *)h_pcan_usb_device.pData)->Instance);

  return (uint16_t)((USBx_DEVICE->DSTS >> 8u) & 0x3FFFu);
}

int pcan_flush_ep(uint8_t ep)
{
  USBD_HandleTypeDef *pdev = &h_pcan_usb_device;
  struct t_class_data *p_data = (void *)pdev->pClassData;
  if (!p_data)
  {
    return 0;
  }
  printf("called pcan_flush_ep(%d, 0x%02X)\r\n", ep, ep);
  p_data->ep_tx_in_use[ep & 0x0F] = 0;
  return USBD_LL_FlushEP(pdev, ep) == USBD_OK;
}

int pcan_flush_data(struct t_m2h_fsm *pfsm, void *src, int size)
{
  USBD_HandleTypeDef *pdev = &h_pcan_usb_device;
  struct t_class_data *p_data = (void *)pdev->pClassData;

  if (!p_data)
  {
    printf("USB ERR: p_data is NULL\r\n");
    return 0;
  }

  switch (pfsm->state)
  {
    case 1:
      if (p_data->ep_tx_in_use[pfsm->ep_addr & 0x0F])
      {
        return 0;
      }
      pfsm->state = 0;
      /* fall through */
    case 0:
      assert(p_data->ep_tx_in_use[pfsm->ep_addr & 0x0F] == 0);
      if (size <= 0 || (uint32_t)size > pfsm->dbsize)
      {
        printf("USB ERR: Size too large %d > %lu\r\n", size, (unsigned long)pfsm->dbsize);
        break;
      }
      memcpy(pfsm->pdbuf, src, (size_t)size);
      p_data->ep_tx_in_use[pfsm->ep_addr & 0x0F] = 1;
      pdev->ep_in[pfsm->ep_addr & EP_ADDR_MSK].total_length = (uint32_t)size;
      if (USBD_LL_Transmit(pdev, pfsm->ep_addr, pfsm->pdbuf, (uint32_t)size) != USBD_OK)
      {
        printf("USB TX ERR: Transmit failed EP=0x%02X\r\n", pfsm->ep_addr);
        p_data->ep_tx_in_use[pfsm->ep_addr & 0x0F] = 0;
        return 0;
      }

      pfsm->total_tx += (uint32_t)size;
      pfsm->state = 1;
      return 1;
  }

  return 0;
}
