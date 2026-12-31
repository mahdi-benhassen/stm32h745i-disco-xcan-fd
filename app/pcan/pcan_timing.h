#pragma once
#include "pcanpro_can.h"

/* Work in controller cycles per bit. Rounding to integer bit/s first loses
 * the fractional PCAN presets (e.g. 80 MHz / 840 = 95238.095... bit/s). */
static inline uint32_t pcan_tq(const struct t_can_bitrate *t)
{
  return 1U + t->tseg1 + t->tseg2;
}

static inline uint32_t pcan_cycles(const struct t_can_bitrate *t)
{
  return t->brp * pcan_tq(t);
}

/* Select the closest sample point for each candidate, then compare errors
 * as fractions. Prefer the original segmentation on an exact tie. */
static inline int pcan_solve_timing(uint64_t numerator, uint32_t denominator,
                                    const struct t_can_bitrate *request,
                                    int data, struct t_can_bitrate *timing)
{
  const uint32_t brp_limit = data ? 32U : 512U;
  const uint32_t seg1_limit = data ? 32U : 256U;
  const uint32_t seg2_limit = data ? 16U : 128U;
  const uint32_t min_seg2 = 1U;
  uint32_t best_cycles = 0U, best_tq = 0U, best_sp = 0U;
  uint64_t best_err = 0U;

  if (!request || !timing || !numerator || !denominator || !request->brp ||
      !request->tseg1 || !request->tseg2 || !request->sjw)
    return -1;
  const uint32_t src_tq = pcan_tq(request);
  const uint64_t one_bit = (uint64_t)denominator * src_tq;
  if (numerator % one_bit == 0U && numerator / one_bit <= brp_limit &&
      request->tseg1 >= 2U && request->tseg1 <= seg1_limit &&
      request->tseg2 >= min_seg2 && request->tseg2 <= seg2_limit &&
      request->sjw <= request->tseg2)
  {
    *timing = *request;
    timing->brp = (uint16_t)(numerator / one_bit);
    return 0;
  }
  for (uint32_t brp = 1U; brp <= brp_limit; ++brp)
  {
    const uint64_t unit = (uint64_t)denominator * brp;
    uint32_t tq = (uint32_t)((numerator + unit / 2U) / unit);
    if (tq > 1U + seg1_limit + seg2_limit)
      continue;
    if (tq < 3U + min_seg2)
      break;

    const uint32_t cycles = brp * tq;
    const uint64_t actual = (uint64_t)cycles * denominator;
    const uint64_t err = actual > numerator ? actual - numerator : numerator - actual;
    /* Reject requests outside 0.5% instead of silently applying another preset. */
    if (err * 200U > actual || (best_cycles && err * best_cycles > best_err * cycles))
      continue;

    uint32_t s2 = (request->tseg2 * tq + src_tq / 2U) / src_tq;
    if (s2 < min_seg2) s2 = min_seg2;
    if (s2 > seg2_limit) s2 = seg2_limit;
    if (s2 > tq - 3U) s2 = tq - 3U;
    if (tq - 1U - s2 > seg1_limit) s2 = tq - 1U - seg1_limit;
    const uint32_t a = s2 * src_tq, b = request->tseg2 * tq;
    const uint32_t sp = a > b ? a - b : b - a;
    if (best_cycles && err * best_cycles == best_err * cycles &&
        (sp * best_tq > best_sp * tq ||
         (sp * best_tq == best_sp * tq && tq != src_tq)))
      continue;

    uint32_t sjw = (request->sjw * tq + src_tq / 2U) / src_tq;
    if (sjw == 0U) sjw = 1U;
    if (sjw > s2) sjw = s2;
    *timing = (struct t_can_bitrate){ (uint16_t)brp, (uint16_t)(tq - 1U - s2),
                                     (uint8_t)s2, (uint8_t)sjw };
    best_cycles = cycles;
    best_tq = tq;
    best_sp = sp;
    best_err = err;
    if (!err && !sp && tq == src_tq) break;
  }
  return best_cycles ? 0 : -1;
}

static inline int pcan_map_timing(uint32_t host_hz, const struct t_can_bitrate *in,
                                  int data, struct t_can_bitrate *out)
{
  if (!in || !host_hz) return -1;
  return pcan_solve_timing((uint64_t)PCAN_FDCAN_CLOCK_HZ * pcan_cycles(in),
                           host_hz, in, data, out);
}

static inline int pcan_nominal_preset(uint32_t rate, struct t_can_bitrate *out)
{
  const struct t_can_bitrate target = rate >= 800000U
      ? (struct t_can_bitrate){ 1U, 7U, 2U, 2U }
      : (struct t_can_bitrate){ 1U, 13U, 2U, 2U };
  return pcan_solve_timing(PCAN_FDCAN_CLOCK_HZ, rate, &target, 0, out);
}

/* Both phases share a 5-bit divider. PCLK alone bottoms out at 7.8 kbit/s.
 * PLLU is already running at 48 MHz for USB. Never retune the PLL itself. */
struct pcan_at_clock
{
  uint16_t nominal_tq, data_tq;
  uint8_t divider, use_pllu, brs_ok;
};

static inline struct pcan_at_clock pcan_at_select(uint32_t nom_cycles, uint32_t data_cycles)
{
  struct pcan_at_clock best = { 0 };
  for (uint32_t pllu = 0U; pllu <= 1U; ++pllu)
  {
    const uint32_t mult = pllu ? 3U : 1U;
    for (uint32_t div = 1U; div <= 32U; ++div)
    {
      const uint32_t den = div * (pllu ? 10U : 1U);
      const uint32_t nom = nom_cycles * mult / den;
      const uint32_t data = data_cycles * mult / den;
      if (nom < 3U || nom > 641U || (nom_cycles * mult) % den) continue;
      int exact_data = data >= 3U && data <= 385U && (data_cycles * mult) % den == 0U;
      if (!best.divider || exact_data)
      {
        best = (struct pcan_at_clock){ (uint16_t)nom, (uint16_t)(exact_data ? data : 3U),
                                      (uint8_t)div, (uint8_t)pllu, (uint8_t)exact_data };
        if (exact_data) return best;
      }
    }
  }
  return best;
}
