// SPDX-License-Identifier: Unlicense
#include "tcxo.h"

#define TICK_HZ 80000000u /* the MCPWM capture clock */

#define RING 17
#define SETTLE (RING + 2) /* seconds at one reading before the window is wholly inside it */
#define GAP_MAX 30        /* seconds the last rate outlives the 32 kHz */
#define SPAN_MAX 7200     /* seconds one drift comparison may run: past that it is ageing */
#define DR_MIN 20000      /* ppt of ratio drift worth learning from */
#define NOMINAL_Q16 ((int64_t)TICK_HZ << 16)
#define CYCLE_TICKS (TCXO_EVENT_TICKS / TCXO_EVENT_CYCLES)
#define Q16_PER_PPM (NOMINAL_Q16 / 1000000)
#define K_PRIOR_PPM 250000
#define K_PRIOR_W ((int64_t)DR_MIN * DR_MIN)

static struct tcxo_table tb;
static struct tcxo_stats st;

static int have_last;
static uint32_t last_cap;
static int64_t tick_ext;
static uint32_t count; /* 32 kHz cycles */

static struct { int64_t tick; uint32_t count; } ring[RING];
static int ring_head, ring_n;
static int64_t ratio_q16; /* crystal ticks per TCXO second */

static int have_bin, cur_bin, temp_run;
static int settling, step_dir; /* a retune is still inside the window; -1 cooled into this step */
static int have_ref, have_span, span_s, gap_s, clean_run, e_head;
static int64_t ref_x, ref_r;   /* crystal rate and ratio the holdover rate is tracked from */
static int64_t span_x, span_r; /* the same pair where this stretch of learning began */
static int64_t est_x;
static int drifted; /* the rate has been tracked since GPS last set it */
static int32_t e_hist[4];

static int32_t to_ppt(int64_t dq) {
  int64_t lim = 50 * Q16_PER_PPM;
  if (dq > lim) dq = lim;
  if (dq < -lim) dq = -lim;
  return (int32_t)(dq * 1000000 / Q16_PER_PPM);
}

static int64_t from_ppt(int64_t ppt) { return ppt * Q16_PER_PPM / 1000000; }

static void k_update(void) {
  if (tb.m_rr < K_PRIOR_W) {
    tb.m_rr = K_PRIOR_W;
    tb.m_xr = K_PRIOR_W / 1000000 * K_PRIOR_PPM;
  }
  int64_t k = tb.m_xr / (tb.m_rr / 1000000);
  st.k_ppm = (int32_t)(k < 0 ? 0 : k > 1000000 ? 1000000 : k);
}

void tcxo_init(void) {
  have_last = 0;
  ring_head = ring_n = 0;
  have_bin = have_ref = have_span = drifted = 0;
  settling = step_dir = temp_run = clean_run = e_head = gap_s = 0;
  st.ratio_valid = st.hold_ok = 0;
  st.from = TCXO_FROM_FREE;
  st.step_err_ppt = st.track_err_ppt = st.resid_ppt = 0;
  k_update();
}

struct tcxo_table* tcxo_get_table(void) { return &tb; }
const struct tcxo_stats* tcxo_get_stats(void) { return &st; }
void tcxo_table_loaded(void) { k_update(); }
int64_t tcxo_hold_rate_q16(void) { return st.hold_ok ? est_x : 0; }

int tcxo_last(uint32_t* cap, uint32_t* cycles) {
  *cap = last_cap;
  *cycles = count;
  return have_last;
}

void tcxo_event(uint32_t cap) {
  if (!have_last) { have_last = 1; last_cap = cap; return; }
  uint32_t d = cap - last_cap;
  /* the loop can miss events; their spacing says how many went by */
  int64_t per_q16 = ratio_q16 ? ratio_q16 >> 7 : (int64_t)TCXO_EVENT_TICKS << 16;
  uint32_t n = (uint32_t)((((int64_t)d << 16) + per_q16 / 2) / per_q16);
  int32_t off = (int32_t)(d - (uint32_t)((n * per_q16) >> 16));
  int32_t tol = ratio_q16 ? 32 + (int32_t)(n / 8) : (int32_t)n * 150;
  int32_t slip = 0;
  if (tol < CYCLE_TICKS / 2) {
    /* a stray edge on the input makes one spacing a whole cycle short */
    slip = (off * 2 + (off >= 0 ? CYCLE_TICKS : -CYCLE_TICKS)) / (2 * CYCLE_TICKS);
    off -= slip * TCXO_EVENT_TICKS / TCXO_EVENT_CYCLES;
  }
  if (n == 0 || n > 3000 || slip > 3 || slip < -3 || off > tol || off < -tol) {
    /* not the divisor this code assumes, or edges were lost: start over */
    st.bad_spacing++;
    st.bad_off = off;
    st.bad_n = n;
    have_last = 0;
    ring_n = 0;
    st.ratio_valid = 0;
    return;
  }
  if (slip) st.slips++;
  last_cap = cap;
  tick_ext += d;
  count += n * TCXO_EVENT_CYCLES + (uint32_t)slip;
}

static int temp_bin(int temp_q4) {
  int bin = temp_q4 + 160;
  return bin < 0 ? 0 : bin >= TCXO_BINS ? TCXO_BINS - 1 : bin;
}

/* One more sighting of an edge; `score` when the stored value was a forecast. */
static void edge_learn(int16_t* v, uint8_t* n, int32_t e, int score) {
  int32_t u = (e + (e >= 0 ? TCXO_EDGE_PPT / 2 : -TCXO_EDGE_PPT / 2)) / TCXO_EDGE_PPT;
  if (u > 32767) u = 32767;
  if (u < -32768) u = -32768;
  if (*n) {
    if (score) {
      int32_t a = (u > *v ? u - *v : *v - u) * TCXO_EDGE_PPT;
      st.step_err_ppt += (a - st.step_err_ppt) / 4;
    }
    u = *v + (u - *v) / 4;
  }
  *v = (int16_t)u;
  if (*n < 255) (*n)++;
}

/* Measures the crystal against the TCXO over the ring; returns 1 on a full window. */
static int ratio_second(void) {
  int oldest = (ring_head + RING - ring_n) % RING;
  int span = ring_n;
  int64_t base_tick = ring[oldest].tick;
  uint32_t base_count = ring[oldest].count;
  ring[ring_head].tick = tick_ext;
  ring[ring_head].count = count;
  ring_head = (ring_head + 1) % RING;
  if (ring_n < RING) ring_n++;
  st.ratio_valid = 0;
  if (span < 2) return 0;
  uint32_t dc = count - base_count;
  int64_t dt = tick_ext - base_tick;
  if (dc == 0 || dt >> 32) { ring_n = 0; return 0; } /* 32 kHz stopped, or this was not called */
  /* ticks per TCXO second: 32768 cycles make one */
  int64_t r = (dt << 31) / dc;
  int64_t lim = NOMINAL_Q16 / 2000; /* 500 ppm */
  if (r <= NOMINAL_Q16 - lim || r >= NOMINAL_Q16 + lim) return 0;
  ratio_q16 = r;
  st.ratio_valid = 1;
  st.xtal_ppt = (int32_t)((r - NOMINAL_Q16) * 1000000 / Q16_PER_PPM);
  return span == RING;
}

/* Follows the temperature reading; a change of it is a retune. */
static void temp_second(int temp_fresh, int temp_q4) {
  if (!temp_fresh) { have_bin = 0; return; }
  int bin = temp_bin(temp_q4);
  if (!have_bin) {
    have_bin = 1;
    step_dir = 0;
  } else if (bin != cur_bin) {
    int d = bin - cur_bin;
    step_dir = d == 1 ? 1 : d == -1 ? -1 : 0;
    /* the error a few seconds back was this step's edge, before the retune */
    if (clean_run >= 4 && step_dir < 0) edge_learn(&tb.lo[cur_bin], &tb.lo_n[cur_bin], e_hist[e_head], 0);
    if (clean_run >= 4 && step_dir > 0) edge_learn(&tb.hi[cur_bin], &tb.hi_n[cur_bin], e_hist[e_head], 0);
  } else {
    if (temp_run < SETTLE) temp_run++;
    return;
  }
  cur_bin = bin;
  settling = 1;
  temp_run = have_span = clean_run = 0;
}

void tcxo_second(int64_t fit_rate_q16, int temp_fresh, int temp_q4) {
  int full = ratio_second();
  temp_second(temp_fresh, temp_q4);
  int clean = full && have_bin && temp_run >= SETTLE;
  int64_t r = ratio_q16;
  int32_t e = full ? to_ppt(fit_rate_q16 - r) : 0;

  if (fit_rate_q16) {
    /* GPS says what the crystal does: learn the TCXO against it */
    est_x = fit_rate_q16;
    drifted = 0;
    st.from = TCXO_FROM_TRACK;
    if (!clean) clean_run = 0;
    if (full) {
      st.err_ppt = e;
      if (tb.global_n == 0) tb.global_ppt = e;
      else tb.global_ppt += (e - tb.global_ppt) / 100;
      tb.global_n++;
      ref_x = fit_rate_q16;
      ref_r = r;
      have_ref = 1;
    }
    if (clean) {
      if (settling) {
        settling = 0;
        if (step_dir < 0) edge_learn(&tb.hi[cur_bin], &tb.hi_n[cur_bin], e, 1);
        if (step_dir > 0) edge_learn(&tb.lo[cur_bin], &tb.lo_n[cur_bin], e, 1);
        step_dir = 0;
      }
      if (!have_span || ++span_s > SPAN_MAX) {
        span_x = fit_rate_q16;
        span_r = r;
        span_s = 0;
        have_span = 1;
      } else {
        int64_t dx = to_ppt(fit_rate_q16 - span_x), dr = to_ppt(r - span_r);
        int64_t a = dx - dr * st.k_ppm / 1000000;
        if (a < 0) a = -a;
        st.track_err_ppt += (int32_t)((a - st.track_err_ppt) / 256);
        if (dr >= DR_MIN || dr <= -DR_MIN) {
          tb.m_xr += (dx * dr - tb.m_xr) / 16384;
          tb.m_rr += (dr * dr - tb.m_rr) / 16384;
          k_update();
        }
      }
      e_hist[e_head] = e;
      e_head = (e_head + 1) & 3;
      if (clean_run < 4) clean_run++;
    }
  } else {
    /* holdover: the TCXO says what the crystal does */
    clean_run = have_span = 0;
    if (!have_ref) {
      /* never locked: nothing to carry */
    } else if (!have_bin) {
      st.from = TCXO_FROM_FREE; /* a retune would go unseen */
    } else if (settling) {
      if (clean) {
        /* the retune is behind the window: a learned edge says where the TCXO now is */
        int n = step_dir < 0 ? tb.hi_n[cur_bin] : step_dir > 0 ? tb.lo_n[cur_bin] : 0;
        if (n) {
          int32_t v = step_dir < 0 ? tb.hi[cur_bin] : tb.lo[cur_bin];
          est_x = r + from_ppt((int64_t)v * TCXO_EDGE_PPT);
          st.from = TCXO_FROM_EDGE;
        } else if (drifted) {
          st.from = TCXO_FROM_FREE;
        }
        settling = step_dir = 0;
        ref_x = est_x;
        ref_r = r;
      }
    } else if (full) {
      est_x = ref_x + (r - ref_r) * st.k_ppm / 1000000;
      drifted = 1;
    }
  }

  if (have_bin) {
    st.hi_ppt = tb.hi[cur_bin] * TCXO_EDGE_PPT;
    st.lo_ppt = tb.lo[cur_bin] * TCXO_EDGE_PPT;
    st.hi_n = tb.hi_n[cur_bin];
    st.lo_n = tb.lo_n[cur_bin];
  }
  st.resid_ppt = st.step_err_ppt > st.track_err_ppt ? st.step_err_ppt : st.track_err_ppt;
  if (st.ratio_valid) gap_s = 0;
  else if (gap_s <= GAP_MAX) gap_s++;
  st.hold_ok = have_ref && gap_s <= GAP_MAX;
}
