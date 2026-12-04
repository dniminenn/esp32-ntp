// SPDX-License-Identifier: Unlicense
// DS3231 32 kHz output as a holdover reference. The chip retunes only when
// its quarter-degree temperature reading changes, so its error against GPS is
// a sawtooth: it drifts across each quarter degree and jumps at the edges.
// Learned here are the error at both edges of every quarter degree and how
// the crystal moves against the TCXO in between. Integer arithmetic only.
#pragma once
#include <stdint.h>

#define TCXO_BINS 500           /* -40..85 C in 0.25 C steps */
#define TCXO_EVENT_CYCLES 256   /* 32 kHz cycles between captures */
#define TCXO_EVENT_TICKS 625000 /* which is this long at 80 MHz */
#define TCXO_EDGE_PPT 500       /* unit of the stored edge errors */

/* what survives a restart; TCXO fast is positive */
struct tcxo_table {
  int16_t hi[TCXO_BINS];  /* error at the warm edge of each quarter degree */
  int16_t lo[TCXO_BINS];  /* and at its cold edge */
  uint8_t hi_n[TCXO_BINS], lo_n[TCXO_BINS];
  int64_t m_xr, m_rr;     /* crystal drift against ratio drift inside a step */
  int32_t global_ppt;     /* ppt is parts in 10^12 */
  uint32_t global_n;
};

/* what the holdover rate rests on */
enum {
  TCXO_FROM_FREE,  /* carried through a retune whose edge is not learned */
  TCXO_FROM_TRACK, /* the last GPS rate, tracked inside one quarter degree */
  TCXO_FROM_EDGE,  /* a learned edge crossed since GPS was lost */
};

struct tcxo_stats {
  uint8_t ratio_valid; /* 32 kHz flowing and the crystal measured against it */
  uint8_t hold_ok;     /* a holdover rate is available */
  uint8_t from;
  uint8_t hi_n, lo_n;  /* the present quarter degree's edges */
  int32_t hi_ppt, lo_ppt;
  int32_t xtal_ppt;      /* crystal against the TCXO */
  int32_t err_ppt;       /* TCXO against GPS, newest */
  int32_t k_ppm;         /* share of a ratio change that is the crystal's */
  int32_t step_err_ppt;  /* how far learned edges have been from GPS */
  int32_t track_err_ppt; /* and the tracking inside a step */
  int32_t resid_ppt;     /* the larger of the two */
  uint32_t slips;        /* spacings a few whole cycles off, accounted for */
  uint32_t bad_spacing;  /* spacings refused: the measurement started over */
  int32_t bad_off;       /* the last refused spacing: ticks off, */
  uint32_t bad_n;        /* over this many events */
};

void tcxo_init(void);
/* The capture channel fired at tick `cap` (every 256 cycles of the 32 kHz). */
void tcxo_event(uint32_t cap);
/* Once a second. `fit_rate_q16` is the GPS-fitted crystal rate, or 0 when it
 * must not be learned from. `temp_q4` is the die temperature in quarter
 * degrees, valid only if `temp_fresh`. */
void tcxo_second(int64_t fit_rate_q16, int temp_fresh, int temp_q4);
/* Crystal ticks per second (Q16) for holdover; 0 if none. */
int64_t tcxo_hold_rate_q16(void);
/* The newest capture and the 32 kHz cycles counted up to it; 0 right after the count started over. */
int tcxo_last(uint32_t* cap, uint32_t* cycles);
const struct tcxo_stats* tcxo_get_stats(void);
struct tcxo_table* tcxo_get_table(void);
/* A restored table was put in place. */
void tcxo_table_loaded(void);
