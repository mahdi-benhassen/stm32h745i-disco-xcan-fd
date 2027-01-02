#pragma once
#include <stdint.h>

struct dashboard_channel
{
  uint32_t nominal_bps, data_bps, load_pct;
  uint8_t active, listen, classic, invalid;
};

void dashboard_init(void);
void dashboard_poll(void);
void dashboard_channel_read(unsigned bus, struct dashboard_channel *sample);
