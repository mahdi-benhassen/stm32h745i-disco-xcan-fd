#include <assert.h>
#include <stdio.h>
#include "pcan_timing.h"

int main(void)
{
  /* Periods are exact, even for rounded display labels 95.238, 83.333,
   * 47.619 and 33.333 kbit/s. */
  const uint32_t ns[] = {1000,1250,2000,4000,5000,8000,10000,10500,
                         12000,20000,21000,25000,30000,50000,100000,200000};
  const uint32_t mhz[] = {20,24,30,40,60,80};
  unsigned int tested = 0;
  struct t_can_bitrate hw;
  for (unsigned i = 0; i < sizeof(ns)/sizeof(ns[0]); ++i)
  {
    uint32_t target = (PCAN_FDCAN_CLOCK_HZ / 1000000U) * ns[i] / 1000U;
    assert(pcan_nominal_preset(1000000000U / ns[i], &hw) == 0);
    assert(pcan_cycles(&hw) == target);
    for (unsigned j = 0; j < sizeof(mhz)/sizeof(mhz[0]); ++j)
    {
      /* 800 kbit/s would take 37.5 host cycles at 30 MHz. A uCAN
       * timing command can only encode a whole number of cycles. */
      if ((ns[i] * mhz[j]) % 1000U)
      {
        assert(ns[i] == 1250U && mhz[j] == 30U);
        continue;
      }
      uint32_t cycles = ns[i] * mhz[j] / 1000U;
      uint32_t tq = 16U;
      while (cycles % tq || cycles / tq > 1024U) ++tq;
      assert(tq <= 256U);
      uint32_t seg2 = (tq + 4U) / 8U;
      struct t_can_bitrate in = { cycles / tq, tq - seg2 - 1U, seg2, 2U };
      assert(pcan_map_timing(mhz[j] * 1000000U, &in, 0, &hw) == 0);
      assert(pcan_cycles(&hw) == target);
      assert(hw.brp && hw.brp <= 512 && hw.tseg1 >= 2 && hw.tseg1 <= 256);
      assert(hw.tseg2 && hw.tseg2 <= 128 && hw.sjw && hw.sjw <= hw.tseg2);
      if (mhz[j] * 1000000U == PCAN_FDCAN_CLOCK_HZ && in.brp <= 512U)
      {
        assert(hw.brp == in.brp && hw.tseg1 == in.tseg1);
        assert(hw.tseg2 == in.tseg2 && hw.sjw == in.sjw);
      }
      ++tested;
    }
  }
  assert(tested == 95U);
  struct t_can_bitrate five = { 1000, 13, 2, 2 };
  assert(!pcan_map_timing(80000000U, &five, 0, &hw));
  assert(pcan_cycles(&hw) == PCAN_FDCAN_CLOCK_HZ / 5000U);
  assert(8U * hw.tseg2 == pcan_tq(&hw));
  const uint32_t rates[] = {500000, 1000000, 2000000, 4000000, 5000000, 8000000, 10000000};
  for (unsigned i = 0; i < sizeof(rates) / sizeof(rates[0]); ++i)
  {
    struct t_can_bitrate preset;
    assert(pcan_data_preset(rates[i], &preset) == 0);
    assert(pcan_cycles(&preset) * rates[i] == PCAN_FDCAN_CLOCK_HZ);
    assert(preset.tseg2 >= 2 && preset.sjw <= preset.tseg2);
    assert(pcan_map_timing(80000000U, &preset, 1, &hw) == 0);
    assert(hw.brp == preset.brp && hw.tseg1 == preset.tseg1);
    assert(hw.tseg2 == preset.tseg2 && hw.sjw == preset.sjw);
  }
  assert(pcan_data_preset(3000000U, &hw) < 0);
  assert(pcan_cycles(&hw) == 8U);
  assert(pcan_data_preset(0U, &hw) < 0);
  assert(pcan_data_preset(8000000U, NULL) < 0);
  struct t_can_bitrate fast = { 2, 15, 4, 4 };
  assert(!pcan_map_timing(80000000U, &fast, 1, &hw));
  assert(pcan_cycles(&hw) == PCAN_FDCAN_CLOCK_HZ / 2000000U);
  assert(pcan_map_timing(0, &five, 0, &hw) < 0);
  assert(pcan_map_timing(20000000U, &five, 1, &hw) < 0);
  assert(pcan_nominal_preset(0U, &hw) < 0);
  assert(pcan_nominal_preset(1U, &hw) < 0);
  puts("PASS: 16 presets, 95 exact host encodings, sample point, 7 FD presets and invalid input");
  return 0;
}
