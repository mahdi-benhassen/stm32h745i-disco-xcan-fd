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
      struct pcan_at_clock c = pcan_at_select(target, 80U);
      assert(c.divider >= 1U && c.divider <= 32U);
      assert(c.nominal_tq >= 3U && c.nominal_tq <= 641U);
      assert(c.nominal_tq * c.divider * 1000U == ns[i] * (c.use_pllu ? 48U : 160U));
      if (c.brs_ok)
        assert(c.data_tq * c.divider == (c.use_pllu ? 24U : 80U));
      if (ns[i] == 200000U) assert(c.use_pllu && !c.brs_ok);
      ++tested;
    }
  }
  assert(tested == 95U);
  struct t_can_bitrate five = { 1000, 13, 2, 2 };
  assert(!pcan_map_timing(80000000U, &five, 0, &hw));
  assert(pcan_cycles(&hw) == PCAN_FDCAN_CLOCK_HZ / 5000U);
  assert(8U * hw.tseg2 == pcan_tq(&hw));
  struct t_can_bitrate fast = { 2, 15, 4, 4 };
  assert(!pcan_map_timing(80000000U, &fast, 1, &hw));
  assert(pcan_cycles(&hw) == PCAN_FDCAN_CLOCK_HZ / 2000000U);
  assert(pcan_map_timing(0, &five, 0, &hw) < 0);
  assert(pcan_map_timing(20000000U, &five, 1, &hw) < 0);
  assert(pcan_nominal_preset(0U, &hw) < 0);
  assert(pcan_nominal_preset(1U, &hw) < 0);
  puts("PASS: 16 presets, 95 exact host encodings, sample point, FD and invalid input");
  return 0;
}
