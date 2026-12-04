// SPDX-License-Identifier: Unlicense
// DS3231 32 kHz output as a holdover reference, with its error against GPS
// learned per quarter degree of die temperature, the step the chip itself
// retunes in. Integer arithmetic only.
#pragma once
#include <stdint.h>

#define TCXO_BINS 500           /* -40..85 C in 0.25 C steps */
#define TCXO_EVENT_TICKS 625000 /* 256 cycles of 32768 Hz at 80 MHz */

/* what survives a restart; ppt is parts in 10^12, TCXO fast is positive */
struct tcxo_table {
  int32_t bin_ppt[TCXO_BINS];
  uint16_t bin_n[TCXO_BINS];
  int32_t global_ppt;
  uint32_t global_n;
};

enum { TCXO_FROM_GLOBAL, TCXO_FROM_NEAR, TCXO_FROM_BIN };

struct tcxo_stats {
  uint8_t ratio_valid; /* 32 kHz flowing and the crystal measured against it */
  uint8_t hold_ok;     /* a holdover rate is available */
  uint8_t from;        /* where this second's correction came from */
  int32_t xtal_ppt;    /* crystal against the TCXO */
  int32_t err_ppt;     /* TCXO against GPS, newest */
  int32_t resid_ppt;   /* how far the corrected TCXO has been from GPS */
  int32_t bin_ppt;     /* the bin for the present temperature */
  uint16_t bin_n;
  uint32_t bad_spacing;
};

void tcxo_init(void);
/* The capture channel fired at tick `cap` (every 256 cycles of the 32 kHz). */
void tcxo_event(uint32_t cap);
/* Once a second. `fit_rate_q16` is the GPS-fitted crystal rate, or 0 when it
 * must not be learned from. `temp_q4` is the die temperature in quarter
 * degrees, valid only if `temp_fresh`. */
void tcxo_second(int64_t fit_rate_q16, int temp_fresh, int temp_q4);
/* Crystal ticks per second (Q16) as the corrected TCXO sees it; 0 if none. */
int64_t tcxo_hold_rate_q16(void);
const struct tcxo_stats* tcxo_get_stats(void);
struct tcxo_table* tcxo_get_table(void);
/* A restored table was put in place: distrust the residual until measured. */
void tcxo_table_loaded(void);
