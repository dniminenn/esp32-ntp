// SPDX-License-Identifier: Unlicense
#include "../components/ntp_server/ntp_stamp.h"
#include <assert.h>
#include <math.h>

/* error in ns against the exact value, relative to the anchor second */
static double err_ns(uint32_t aFrac, uint64_t dUs, double ppm) {
  uint32_t sec, frac;
  ntp_stamp_from_anchor(1000, aFrac, dUs, ppm, sec, frac);
  long double got = (long double)(sec - 1000) + (long double)frac / 4294967296.0L;
  long double want = (long double)aFrac / 4294967296.0L
                   + (long double)dUs * 1e-6L * (1.0L - (long double)ppm * 1e-6L);
  return (double)((got - want) * 1e9L);
}

int main() {
  uint32_t sec, frac;
  ntp_stamp_from_anchor(1000, 0, 0, -20.78, sec, frac);
  assert(sec == 1000 && frac == 0);
  ntp_stamp_from_anchor(1000, 0x80000000u, 500000, 0.0, sec, frac);
  assert(sec == 1001 && frac == 0);
  ntp_stamp_from_anchor(1000, 0, 10, 20.0, sec, frac);
  assert(sec == 1000 && frac < 43000);
  /* a fast timer on a whole second borrows from the second before */
  ntp_stamp_from_anchor(1000, 0, 1000000, 20.0, sec, frac);
  assert(sec == 1000 && frac > 0xFFFE0000u);
  /* no sawtooth: within a nanosecond anywhere in 20 s, either sign of rate */
  const double ppms[] = {-20.781536, 20.781536, -0.3, 0.0};
  for (double ppm : ppms)
    for (uint64_t d = 0; d < 20000000; d += 977)
      for (uint32_t f = 0; f < 3; f++)
        assert(fabs(err_ns(f * 0x7FFFFFFFu, d, ppm)) < 1.0);
}
