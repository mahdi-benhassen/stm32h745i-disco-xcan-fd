#include "main.h"
#include "usbd_core.h"
#include "pcan_usb_ids.h"
#include "pcanpro_usbd.h"
#include "pcanpro_can.h"
#include "pcanpro_protocol.h"
#include "pcan_usb_device.h"
#ifdef XCAN_DASHBOARD
#include "dashboard.h"
#endif
#include "pcan_usbpro_fw.h"

#define PLIN_EP_CMDOUT 0x04U
#define PLIN_EP_CMDIN 0x84U
#define PLIN_EP_DATA0OUT 0x05U
#define PLIN_EP_DATA0IN 0x85U
#define PLIN_EP_DATA1OUT 0x06U
#define PLIN_EP_DATA1IN 0x86U
#define PCAN_USB_CONFIG_DESC_LEN 111U

#define PCAN_CFG_DESC_BODY(desc_type, mps_lo, mps_hi)                                     \
  /* Configuration Descriptor */                                                          \
  0x09U, (desc_type), (uint8_t)(PCAN_USB_CONFIG_DESC_LEN & 0xFFU),                        \
  (uint8_t)(PCAN_USB_CONFIG_DESC_LEN >> 8U),                                              \
  0x02U,                                      /* bNumInterfaces: CAN-FD + LIN */          \
  0x01U,                                      /* bConfigurationValue */                   \
  USB_STRING_CONFIG_INDEX,                    /* iConfiguration */                        \
  0x80U,                                      /* bmAttributes: Bus-powered */             \
  0x78U,                                      /* MaxPower: 240 mA */                      \
  /* Interface 0: PCAN-USB Pro FD (CAN-FD) */                                             \
  0x09U, USB_DESCRIPTOR_TYPE_INTERFACE, 0x00U, 0x00U, 0x06U, 0x00U, 0x00U, 0x00U,         \
  USB_STRING_INTERFACE_INDEX,                                                             \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PCAN_USB_EP_CMDIN,      0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PCAN_USB_EP_CMDOUT,     0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PCAN_USB_EP_MSGIN_CH1,  0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PCAN_USB_EP_MSGOUT_CH1, 0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PCAN_USB_EP_MSGIN_CH2,  0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PCAN_USB_EP_MSGOUT_CH2, 0x02U, (mps_lo), (mps_hi), 0x00U, \
  /* Interface 1: PCAN-USB Pro FD (LIN placeholder, distinct EPs 0x84..0x06) */           \
  0x09U, USB_DESCRIPTOR_TYPE_INTERFACE, 0x01U, 0x00U, 0x06U, 0x00U, 0x00U, 0x00U,         \
  PCAN_LIN_INTERFACE_STR_INDEX,                                                           \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PLIN_EP_CMDIN,    0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PLIN_EP_CMDOUT,   0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PLIN_EP_DATA0IN,  0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PLIN_EP_DATA0OUT, 0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PLIN_EP_DATA1IN,  0x02U, (mps_lo), (mps_hi), 0x00U, \
  0x07U, USB_DESCRIPTOR_TYPE_ENDPOINT, PLIN_EP_DATA1OUT, 0x02U, (mps_lo), (mps_hi), 0x00U

static const uint8_t pcan_device_descriptor[] =
{
  18U, USB_DESCRIPTOR_TYPE_DEVICE, 0x00U, 0x02U,
  0U, 0U, 0U, 64U,
  PCAN_USB_VID & 0xffU, PCAN_USB_VID >> 8U,
  PCAN_USB_PID & 0xffU, PCAN_USB_PID >> 8U,
  0U, 0U, 1U, 2U, 0U, 1U /* No serial string at index 3. */
};

static const uint8_t pcan_config_desc_fs[] =
{
  PCAN_CFG_DESC_BODY(USB_DESCRIPTOR_TYPE_CONFIGURATION, 0x40U, 0x00U)
};

_Static_assert(sizeof(pcan_device_descriptor) == 18U, "Invalid USB device descriptor");
_Static_assert(sizeof(pcan_config_desc_fs) == PCAN_USB_CONFIG_DESC_LEN,
               "Invalid PCAN_PRO_FD FS config descriptor size");

static const uint8_t *device_descriptor_cb(uint8_t speed)
{
  (void)speed;
  return pcan_device_descriptor;
}

static const uint8_t *config_descriptor_cb(uint8_t speed)
{
  (void)speed;
  return pcan_config_desc_fs;
}

static const char *string_descriptor_cb(uint8_t speed, uint8_t index)
{
  static const char langid[2] = { 0x09, 0x04 };
  (void)speed;

  switch (index)
  {
    case USB_STRING_LANGID_INDEX:
      return langid;
    case USB_STRING_MFC_INDEX:
      return PCAN_USB_MANUFACTURER_STR;
    case USB_STRING_PRODUCT_INDEX:
      return PCAN_USB_PRODUCT_STR;
    case USB_STRING_SERIAL_INDEX:
      return NULL;
    case USB_STRING_CONFIG_INDEX:
      return PCAN_USB_CONFIG_STR;
    case USB_STRING_INTERFACE_INDEX:
      return PCAN_USB_IF_CAN_STR;
    case PCAN_LIN_INTERFACE_STR_INDEX:
      return PCAN_USB_IF_LIN_STR;
    default:
      return NULL;
  }
}

static const uint8_t *no_other_speed(uint8_t speed)
{
  (void)speed;
  return NULL;
}

static const struct usb_descriptor pcan_cherry_desc =
{
  .device_descriptor_callback = device_descriptor_cb,
  .config_descriptor_callback = config_descriptor_cb,
  .other_speed_descriptor_callback = no_other_speed,
  .string_descriptor_callback = string_descriptor_cb,
};

/* All OUT completions, including driver notifications, have a single
 * producer (OTG_FS IRQ). Only the foreground calls the CAN driver. */
#define RX_SLOTS 16U
#define MPS PCAN_FS_MAX_BULK_PACKET_SIZE
struct rx_packet
{
  uint8_t ep;
  uint8_t len;
  uint8_t data[MPS];
};

static struct rx_packet packets[RX_SLOTS];
static volatile uint32_t head, tail, generation;
static uint32_t active_generation;
static volatile uint8_t paused[4];
static USB_MEM_ALIGNX uint8_t rx[6][MPS];
static USB_MEM_ALIGNX uint8_t tx[2048];
static volatile uint8_t tx_busy;

static uint32_t free_slots(void)
{
  return (tail + RX_SLOTS - head - 1U) % RX_SLOTS;
}

static void enqueue(uint8_t ep, const uint8_t *data, uint32_t length)
{
  struct rx_packet *slot = &packets[head];
  slot->ep = ep;
  slot->len = (uint8_t)length;
  memcpy(slot->data, data, length);
  __DMB();
  head = (head + 1U) % RX_SLOTS;
}

static int vendor_request(uint8_t busid, struct usb_setup_packet *setup,
                          uint8_t **data, uint32_t *length)
{
  (void)busid;
  /* Windows also addresses these vendor requests to recipient OTHER. */
  if (setup->bRequest == USB_VENDOR_REQUEST_ZERO && !setup->wLength)
    return 0;
  if (setup->bRequest == USB_VENDOR_REQUEST_INFO && (setup->bmRequestType & 0x80U))
    return pcan_protocol_info(setup->wValue, data, length);
  if (setup->bRequest == USB_VENDOR_REQUEST_FKT && !(setup->bmRequestType & 0x80U) &&
      setup->wValue == USB_VENDOR_REQUEST_wVALUE_SETFKT_INTERFACE_DRIVER_LOADED)
  {
    if (!setup->wLength) return 0;
    if (setup->wLength < 2U || *length < 2U || free_slots() <= 3U) return -1;
    enqueue(0U, *data, 2U);
    return 0;
  }
  return -1;
}

static void arm_out(uint8_t ep)
{
  /* Reserve space for the other armed CAN endpoints. A 64 B packet
   * contains at most four TX records, including a partial first record. */
  if (ep <= 3U)
  {
    paused[ep] = 1U;
    if (free_slots() < 3U) return;
    if (ep >= 2U && pcan_can_tx_free_slots(ep - 2U) < RX_SLOTS * 4U) return;
  }
  int rc = usbd_ep_start_read(0U, ep, rx[ep - 1U], MPS);
  if (ep <= 3U && rc == 0) paused[ep] = 0U;
}

static void out_complete(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
  (void)busid;
  if (ep < 1U || ep > 6U) return;
  if (ep <= 3U && nbytes <= MPS) enqueue(ep, rx[ep - 1U], nbytes);
  arm_out(ep);
}

static void in_complete(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
  if (ep != PCAN_USB_EP_MSGIN_CH1) return;
  if (nbytes && nbytes % MPS == 0U &&
      usbd_ep_start_write(busid, ep, tx, 0U) == 0) return;
  tx_busy = 0U;
}

static void usb_event(uint8_t busid, uint8_t event)
{
  (void)busid;
  if (event == USBD_EVENT_RESET || event == USBD_EVENT_DISCONNECTED ||
      event == USBD_EVENT_CONFIGURED)
  {
    ++generation;
    head = tail = 0U;
    tx_busy = 0U;
    for (uint8_t ep = 1U; ep <= 3U; ++ep) paused[ep] = 0U;
    if (event == USBD_EVENT_CONFIGURED)
      for (uint8_t ep = 1U; ep <= 6U; ++ep) arm_out(ep);
  }
}

static struct usbd_interface can_interface = { .vendor_handler = vendor_request };
static struct usbd_interface lin_interface;
static struct usbd_endpoint endpoints[12];

static void configure_usb_clock(void)
{
  RCC_PeriphCLKInitTypeDef clocks = { 0 };
  clocks.PeriphClockSelection = RCC_PERIPHCLK_USB;
  clocks.PLL3.PLL3M = 5U;
  clocks.PLL3.PLL3N = 96U;
  clocks.PLL3.PLL3P = 2U;
  clocks.PLL3.PLL3Q = 10U;
#ifdef XCAN_DASHBOARD
  /* HSE 25 MHz / 5 x 96 = 480 MHz. Q feeds USB, R feeds LTDC. */
  clocks.PeriphClockSelection |= RCC_PERIPHCLK_LTDC;
  clocks.PLL3.PLL3R = 50U;
#else
  clocks.PLL3.PLL3R = 10U;
#endif
  clocks.PLL3.PLL3RGE = RCC_PLL3VCIRANGE_2;
  clocks.UsbClockSelection = RCC_USBCLKSOURCE_PLL3;
  if (HAL_RCCEx_PeriphCLKConfig(&clocks) != HAL_OK) Error_Handler();
}

void usb_dc_low_level_init(uint8_t busid)
{
  (void)busid;
#ifndef XCAN_DASHBOARD
  configure_usb_clock();
#endif
  HAL_PWREx_EnableUSBVoltageDetector();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  GPIO_InitTypeDef pins = { 0 };
  pins.Pin = USB_OTG_FS2_P_Pin | USB_OTG_FS2_N_Pin;
  pins.Mode = GPIO_MODE_AF_PP;
  pins.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  pins.Alternate = GPIO_AF10_OTG1_FS;
  HAL_GPIO_Init(GPIOA, &pins);
  __HAL_RCC_USB_OTG_FS_CLK_ENABLE();
}

void usb_dc_low_level_deinit(uint8_t busid)
{
  (void)busid;
  HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
  __HAL_RCC_USB_OTG_FS_CLK_DISABLE();
}

void pcan_usb_device_init(void)
{
#ifdef XCAN_DASHBOARD
  configure_usb_clock();
  dashboard_init();
#endif
  usbd_desc_register(0U, &pcan_cherry_desc);
  usbd_add_interface(0U, &can_interface);
  usbd_add_interface(0U, &lin_interface);
  for (uint8_t i = 0U; i < 12U; ++i)
  {
    endpoints[i].ep_addr = (uint8_t)((1U + i / 2U) | ((i & 1U) ? 0x80U : 0U));
    endpoints[i].ep_cb = (i & 1U) ? in_complete : out_complete;
    usbd_add_endpoint(0U, &endpoints[i]);
  }
  HAL_NVIC_SetPriority(OTG_FS_IRQn, 5U, 0U);
  if (usbd_initialize(0U, USB_OTG_FS_PERIPH_BASE, usb_event) != 0) Error_Handler();
  HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
}

uint16_t pcan_usb_frame_number(void)
{
  USB_OTG_DeviceTypeDef *dev = (USB_OTG_DeviceTypeDef *)(USB_OTG_FS_PERIPH_BASE + USB_OTG_DEVICE_BASE);
  return (uint16_t)((dev->DSTS >> 8U) & 0x3FFFU);
}

int pcan_flush_data(const uint8_t *src, uint16_t size)
{
  if (tx_busy || !size || size > sizeof(tx)) return 0;
  memcpy(tx, src, size);
  /* Serialize DWC2 register updates with reset and TX FIFO interrupts. */
  HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
  if (active_generation == generation && usb_device_is_configured(0U))
    tx_busy = usbd_ep_start_write(0U, PCAN_USB_EP_MSGIN_CH1, tx, size) == 0;
  int submitted = tx_busy;
  HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
  return submitted;
}

void pcan_usb_device_poll(void)
{
  /* Bound work per iteration so CAN TX/RX and pending IN retries run
   * even under continuous OUT traffic. */
  for (unsigned i = 0U; i < 4U; ++i)
  {
    if (active_generation != generation)
    {
      active_generation = generation;
      pcan_protocol_driver_state(0U, 0U);
      pcan_protocol_driver_state(1U, 0U);
    }
    uint32_t pos = tail;
    if (pos == head) break;
    __DMB();
    struct rx_packet packet = packets[pos];
    __DMB();
    HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
    int valid = active_generation == generation;
    if (valid) tail = (pos + 1U) % RX_SLOTS;
    HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
    if (!valid) continue;
    if (packet.ep == 0U)
      pcan_protocol_driver_state(packet.data[0], packet.data[1]);
    else
      pcan_protocol_process_data(packet.ep, packet.data, packet.len);
  }
  for (uint8_t ep = 1U; ep <= 3U; ++ep)
  {
    if (!paused[ep]) continue;
    HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
    if (paused[ep] && usb_device_is_configured(0U)) arm_out(ep);
    HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
  }
}
