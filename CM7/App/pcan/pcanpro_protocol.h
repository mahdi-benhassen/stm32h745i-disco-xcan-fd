#pragma once
#include <stdint.h>


#define PCAN_USB_BUFFER_CMD   (0)
#define PCAN_USB_BUFFER_DATA  (1)

void pcan_protocol_init(void);
void pcan_protocol_poll(void);
void pcan_protocol_process_data(uint8_t ep, uint8_t *ptr, uint16_t size);
int pcan_protocol_info(uint16_t value, uint8_t **data, uint32_t *length);
void pcan_protocol_driver_state(uint8_t interface, uint8_t loaded);
