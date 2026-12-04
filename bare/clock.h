// SPDX-License-Identifier: Unlicense
// GPS-disciplined timescale on the capture counter. Integer arithmetic only.
#pragma once
#include <stdint.h>

struct clk_stats {
  uint32_t pulses;      /* pulses accepted */
  uint32_t rejects;     /* pulses outside the gate */
  uint32_t mislabels;   /* sentence disagreed with the running count */
  uint32_t resets;      /* fit thrown away */
  int32_t rate_q16;     /* fitted rate minus nominal, ticks per second, Q16 */
  int32_t resid_rms_q8; /* fit residual RMS, ticks, Q8 */
  int32_t last_resid_q8;
  uint8_t count;        /* points in the fit */
  uint8_t valid;
};

void clk_init(void);
/* A pulse was captured at `cap`. `label` is the NTP second the receiver's last
 * sentence gives this pulse; pass have_label=0 if no fresh sentence arrived. */
void clk_pulse(uint32_t cap, int have_label, uint32_t label);
/* The fit can no longer be trusted (no pulse for too long). */
void clk_expire(void);
int clk_valid(void);
/* NTP time of capture tick `cap` plus `extra_q16` ticks (Q16, signed).
 * Returns 0 when there is no valid fit. */
int clk_ntp(uint32_t cap, int32_t extra_q16, uint32_t* sec, uint32_t* frac);
/* NTP second of the latest pulse. */
uint32_t clk_last_sec(void);
const struct clk_stats* clk_get_stats(void);

/* exposed for the host test */
uint64_t clk_div_2p96(uint64_t d);
uint64_t clk_mulhi64(uint64_t a, uint64_t b);
