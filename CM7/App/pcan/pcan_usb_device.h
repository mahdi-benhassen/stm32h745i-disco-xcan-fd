#pragma once
#include <stdint.h>

void pcan_usb_device_init(void);
void pcan_usb_device_poll(void);
uint16_t pcan_usb_frame_number(void);
int pcan_flush_data(const uint8_t *src, uint16_t size);
