// SPDX-License-Identifier: Unlicense
#include "tcxo.h"
#include "config.h"

#define RING 17
#define NOMINAL_Q16 ((int64_t)TICK_HZ << 16)

static struct tcxo_table tb;
static struct tcxo_stats st;

static int have_last;
static uint32_t last_cap;
static int64_t tick_ext;
static uint32_t count;

static struct { int64_t tick; uint32_t count; } ring[RING];
static int ring_head, ring_n;
static int64_t ratio_q16; /* crystal ticks per TCXO second */
static int64_t hold_q16;

void tcxo_init(void) {
  have_last = 0;
  ring_head = ring_n = 0;
  st.ratio_valid = st.hold_ok = 0;
  st.resid_ppt = 500000;
}

struct tcxo_table* tcxo_get_table(void) { return &tb; }
const struct tcxo_stats* tcxo_get_stats(void) { return &st; }
void tcxo_table_loaded(void) { st.resid_ppt = 500000; }
int64_t tcxo_hold_rate_q16(void) { return st.hold_ok ? hold_q16 : 0; }

void tcxo_event(uint32_t cap) {
  if (!have_last) { have_last = 1; last_cap = cap; return; }
  uint32_t d = cap - last_cap;
  /* the loop can miss events; their spacing says how many went by */
  uint32_t n = (d + TCXO_EVENT_TICKS / 2) / TCXO_EVENT_TICKS;
  int32_t off = (int32_t)(d - n * TCXO_EVENT_TICKS);
  if (n == 0 || n > 3000 || off > (int32_t)(n * 600) || off < -(int32_t)(n * 600)) {
    /* not the divisor this code assumes, or edges were lost: start over */
    st.bad_spacing++;
    have_last = 0;
    ring_n = 0;
    st.ratio_valid = 0;
    return;
  }
  last_cap = cap;
  tick_ext += d;
  count += n;
}

static int corr_ppt(int temp_fresh, int temp_q4, int32_t* out, int* from_bin) {
  *from_bin = 0;
  if (temp_fresh) {
    int bin = (temp_q4 + 160) / 2;
    for (int r = 0; r <= 4; r++) { /* outward to 2 C either side */
      for (int sgn = -1; sgn <= 1; sgn += 2) {
        int b = bin + sgn * r;
        if (b >= 0 && b < TCXO_BINS && tb.bin_n[b] >= 32) {
          *out = tb.bin_ppt[b];
          *from_bin = 1;
          return 1;
        }
        if (r == 0) break;
      }
    }
  }
  if (tb.global_n >= 60) { *out = tb.global_ppt; return 1; }
  return 0;
}

void tcxo_second(int64_t fit_rate_q16, int temp_fresh, int temp_q4) {
  int oldest = (ring_head + RING - ring_n) % RING;
  int have_base = ring_n >= 2;
  int64_t base_tick = ring[oldest].tick;
  uint32_t base_count = ring[oldest].count;
  ring[ring_head].tick = tick_ext;
  ring[ring_head].count = count;
  ring_head = (ring_head + 1) % RING;
  if (ring_n < RING) ring_n++;
  if (have_base) {
    uint32_t dc = count - base_count;
    if (dc == 0) { /* 32 kHz stopped */
      ring_n = 0;
      st.ratio_valid = st.hold_ok = 0;
      return;
    }
    /* ticks per TCXO second: 128 events of 256 cycles make one */
    int64_t r = ((tick_ext - base_tick) << 23) / dc;
    int64_t lim = NOMINAL_Q16 / 2000; /* 500 ppm */
    if (r > NOMINAL_Q16 - lim && r < NOMINAL_Q16 + lim) {
      ratio_q16 = r;
      st.ratio_valid = 1;
      st.xtal_ppt = (int32_t)((r - NOMINAL_Q16) * 1000000 / (NOMINAL_Q16 / 1000000));
    } else {
      st.ratio_valid = 0;
    }
  }
  int32_t corr;
  int from_bin;
  /* learn the TCXO's error while GPS says what the crystal really does */
  if (st.ratio_valid && fit_rate_q16) {
    int64_t e64 = (fit_rate_q16 - ratio_q16) * 1000000 / (ratio_q16 / 1000000);
    if (e64 > -50000000 && e64 < 50000000) {
      int32_t e = (int32_t)e64;
      st.err_ppt = e;
      if (corr_ppt(temp_fresh, temp_q4, &corr, &from_bin)) {
        int32_t a = e > corr ? e - corr : corr - e;
        st.resid_ppt += (a - st.resid_ppt) / 100;
      } else {
        st.resid_ppt = 500000;
      }
      if (tb.global_n == 0) tb.global_ppt = e;
      else tb.global_ppt += (e - tb.global_ppt) / 100;
      tb.global_n++;
      if (temp_fresh) {
        int bin = (temp_q4 + 160) / 2;
        if (bin >= 0 && bin < TCXO_BINS) {
          if (tb.bin_n[bin] == 0) tb.bin_ppt[bin] = e;
          else tb.bin_ppt[bin] += (e - tb.bin_ppt[bin]) / 20;
          if (tb.bin_n[bin] < 65535) tb.bin_n[bin]++;
        }
      }
    }
  }
  if (st.ratio_valid && corr_ppt(temp_fresh, temp_q4, &corr, &from_bin)) {
    hold_q16 = ratio_q16 + (int64_t)corr * (ratio_q16 / 1000000) / 1000000;
    st.from_bin = (uint8_t)from_bin;
    st.hold_ok = 1;
  } else {
    st.hold_ok = 0;
  }
}
