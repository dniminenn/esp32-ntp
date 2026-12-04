// SPDX-License-Identifier: Unlicense
#pragma once
#include <stdint.h>

/* NTP time `deltaUs` after a pulse anchor, on a timer that runs `freqPpm` fast.
 * The rate correction stays in 2^-32 s: rounded to whole microseconds it puts a
 * 1 us sawtooth on the stamp. */
static inline __attribute__((always_inline)) void ntp_stamp_from_anchor(
    uint32_t anchorSec1900, uint32_t anchorFrac, uint64_t deltaUs,
    double freqPpm, uint32_t& sec1900, uint32_t& frac) {
  double corr = -freqPpm * 1e-12 * (double)deltaUs * 4294967296.0;
  int64_t frac64 = (int64_t)anchorFrac
                 + (int64_t)(((deltaUs % 1000000ULL) << 32) / 1000000ULL)
                 + (int64_t)(corr < 0 ? corr - 0.5 : corr + 0.5);
  /* arithmetic shift: a negative correction can borrow a second */
  sec1900 = anchorSec1900 + (uint32_t)(deltaUs / 1000000ULL)
          + (uint32_t)(frac64 >> 32);
  frac = (uint32_t)frac64;
}
