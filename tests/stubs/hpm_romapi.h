#pragma once
#include <stdint.h>

#define OTP_SOC_UUID_IDX (0U)

typedef struct
{
  uint32_t (*read_from_shadow)(uint32_t addr);
} hpm_otp_driver_if_t;

typedef struct
{
  const hpm_otp_driver_if_t *otp_driver_if;
} hpm_rom_api_table_t;

extern const hpm_rom_api_table_t *ROM_API_TABLE_ROOT;
