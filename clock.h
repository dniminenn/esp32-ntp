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
  int32_t drift_q16;    /* how fast the rate is moving, ticks per second squared, Q16 */
  uint8_t count;        /* points in the fit */
  uint8_t valid;
};

void clk_init(void);
/* A pulse was captured at `cap`; the receiver says the second began `corr_q16`
 * ticks (Q16) after that edge, 0 if it does not say. `label` is the NTP second
 * the receiver's last sentence gives this pulse; pass have_label=0 if no fresh
 * sentence arrived. */
void clk_pulse(uint32_t cap, int32_t corr_q16, int have_label, uint32_t label);
/* Once a second, with the current capture tick. Without a fresh pulse the
 * served time coasts: at `hold_rate_q16` ticks per second (Q16) if nonzero,
 * else at the last fitted rate. */
void clk_second(uint32_t now_cap, int64_t hold_rate_q16);
/* Stop serving: the coasting time can no longer be trusted. */
void clk_unlock(void);
int clk_valid(void);
/* The pulse fit is running on a full window (rate good enough to learn from). */
int clk_fit_full(void);
/* The rate across the window, which is the rate at its middle. */
int64_t clk_fit_rate_q16(void);
int clk_coasting(void);
/* Seconds served since the last pulse-disciplined one. */
uint32_t clk_coast_s(void);
/* NTP time of capture tick `cap` plus `extra_q16` ticks (Q16, signed).
 * Returns 0 when there is no valid fit. */
int clk_ntp(uint32_t cap, int32_t extra_q16, uint32_t* sec, uint32_t* frac);
/* NTP second of the latest pulse. */
uint32_t clk_last_sec(void);
const struct clk_stats* clk_get_stats(void);

/* exposed for the host test */
uint64_t clk_div_2p96(uint64_t d);
uint64_t clk_mulhi64(uint64_t a, uint64_t b);
int64_t clk_muldiv(int64_t a, int64_t b, int64_t d);
