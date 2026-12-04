// SPDX-License-Identifier: Unlicense
#include "clock.h"
#include "config.h"

#define N FIT_N

static uint64_t ring_y[N]; /* unwrapped capture ticks */
static uint32_t ring_s[N]; /* NTP second of each pulse */
static int32_t ring_c[N];  /* where the edge should have been: ticks to add, Q16 */
static int head, cnt;

static int have_prev, have_sec, cand_ok;
static uint32_t prev_cap, cur_sec, cand_label, mis_label;
static uint64_t prev_y;
static int mis_streak, rej_streak;

static int fit_ok;  /* the pulse fit has enough points */
static int64_t fit_rate_q16;
/* The served model: time ref_sec is at tick ref_cap + b_q16 / 65536 and runs
 * at rate_q16. The fit rewrites it each pulse; without pulses it coasts. */
static int served, coasting;
static uint32_t ref_cap, ref_sec, coast_s, idle_s;
static int64_t b_q16;
static int64_t rate_q16; /* ticks per second */
static uint64_t inv96;   /* 2^96 / rate_q16 */
static struct clk_stats st;

uint64_t clk_div_2p96(uint64_t d) {
  uint64_t q = 0, rem = 0;
  for (int i = 96; i >= 0; i--) {
    rem = (rem << 1) | (i == 96);
    if (rem >= d) {
      rem -= d;
      if (i < 64) q |= 1ull << i;
    }
  }
  return q;
}

uint64_t clk_mulhi64(uint64_t a, uint64_t b) {
  uint64_t al = (uint32_t)a, ah = a >> 32, bl = (uint32_t)b, bh = b >> 32;
  uint64_t ll = al * bl, lh = al * bh, hl = ah * bl, hh = ah * bh;
  uint64_t mid = (ll >> 32) + (uint32_t)lh + (uint32_t)hl;
  return hh + (lh >> 32) + (hl >> 32) + (mid >> 32);
}

/* a * b / d toward zero through 128 bits; d > 0. 0 if the quotient does not fit. */
int64_t clk_muldiv(int64_t a, int64_t b, int64_t d) {
  uint64_t ua = a < 0 ? 0 - (uint64_t)a : (uint64_t)a, ub = b < 0 ? 0 - (uint64_t)b : (uint64_t)b;
  uint64_t hi = clk_mulhi64(ua, ub), lo = ua * ub, q = 0;
  if (hi >= (uint64_t)d >> 1) return 0;
  for (int i = 0; i < 64; i++) {
    hi = hi << 1 | lo >> 63;
    lo <<= 1;
    q <<= 1;
    if (hi >= (uint64_t)d) { hi -= (uint64_t)d; q |= 1; }
  }
  return (a < 0) != (b < 0) ? -(int64_t)q : (int64_t)q;
}

static uint32_t isqrt64(uint64_t v) {
  uint64_t r = 0, bit = 1ull << 62;
  while (bit > v) bit >>= 2;
  while (bit) {
    if (v >= r + bit) { v -= r + bit; r = (r >> 1) + bit; }
    else r >>= 1;
    bit >>= 2;
  }
  return (uint32_t)r;
}

static void drop_fit(void) {
  head = cnt = 0;
  fit_ok = 0;
  st.count = 0;
}

/* Forget the pulse train; the served model, if any, keeps coasting. */
static void front_reset(void) {
  if (have_prev || cnt) st.resets++;
  drop_fit();
  have_prev = have_sec = cand_ok = 0;
  mis_streak = rej_streak = 0;
}

void clk_init(void) {
  front_reset();
  served = coasting = 0;
  coast_s = idle_s = 0;
  st.valid = 0;
}

void clk_unlock(void) {
  served = coasting = 0;
  st.valid = 0;
}

void clk_second(uint32_t now_cap, int64_t hold_rate_q16) {
  /* past 40 s the 32-bit pulse spacing can no longer be counted in seconds */
  if (have_prev && ++idle_s > 40) front_reset();
  if (!served) return;
  /* no pulse moved the reference for this second: step it along the model */
  while ((int32_t)(now_cap - ref_cap) > (int32_t)(rate_q16 >> 16) * 3 / 2) {
    b_q16 += rate_q16 & 0xFFFF;
    ref_cap += (uint32_t)(rate_q16 >> 16) + (uint32_t)(b_q16 >> 16);
    b_q16 &= 0xFFFF;
    ref_sec++;
    coast_s++;
    coasting = 1;
    if (hold_rate_q16 && hold_rate_q16 != rate_q16) {
      rate_q16 = hold_rate_q16;
      inv96 = clk_div_2p96((uint64_t)rate_q16);
    }
  }
}

/* A line through the pulses, then the bend the line leaves in its residuals.
 * The served time is the curve at the newest pulse and runs on along its
 * tangent, so a crystal whose rate is moving is followed and not trailed. */
static void fit(void) {
  int newest = (head + N - 1) % N;
  uint64_t y0 = ring_y[newest];
  uint32_t s0 = ring_s[newest];
  int64_t sx = 0, sxx = 0, sr = 0, sxr = 0;
  int n = 0;
  for (int k = 0; k < cnt; k++) {
    int i = (head + N - 1 - k) % N;
    int64_t x = (int32_t)(ring_s[i] - s0);
    if (x < -2 * N) break; /* points before a long gap do not belong */
    int64_t r = ((int64_t)(ring_y[i] - y0) - x * (int64_t)TICK_HZ) * 65536 + ring_c[i];
    sx += x; sxx += x * x; sr += r; sxr += x * r;
    n++;
  }
  st.count = (uint8_t)n;
  if (n < 8) { fit_ok = 0; return; }
  int64_t den = n * sxx - sx * sx;
  int64_t slope = (n * sxr - sx * sr) / den;
  int64_t b = (sr - slope * sx) / n;
  /* u counts seconds from the middle of the window, which keeps the sums small */
  int64_t xc = (2 * sx - n) / (2 * n);
  int64_t su = 0, suu = 0, su3 = 0, su4 = 0, bend = 0;
  uint64_t sq = 0;
  for (int k = 0; k < n; k++) {
    int i = (head + N - 1 - k) % N;
    int64_t x = (int32_t)(ring_s[i] - s0), u = x - xc;
    int64_t r = ((int64_t)(ring_y[i] - y0) - x * (int64_t)TICK_HZ) * 65536 + ring_c[i];
    int64_t e = r - (b + slope * x);
    su += u; suu += u * u; su3 += u * u * u; su4 += u * u * u * u;
    bend += u * u * e;
    sq += (uint64_t)((e / 256) * (e / 256)); /* Q8 */
  }
  int64_t tangent = slope;
  st.drift_q16 = 0;
  if (n >= CLK_BEND_MIN) {
    /* q(u) = dq u^2 - aq u - bq is the square with its line taken out; the bend is q * bend / dd */
    int64_t dq = n * suu - su * su, aq = n * su3 - su * suu, bq = suu * suu - su * su3;
    int64_t dd = dq * su4 - aq * su3 - bq * suu;
    if (dd > 0) {
      b += clk_muldiv(bend, dq * xc * xc + aq * xc - bq, dd);
      tangent += clk_muldiv(bend, -2 * dq * xc - aq, dd);
      int64_t half = clk_muldiv(bend, dq, dd);
      st.drift_q16 = (int32_t)(2 * half);
      /* the bend's share of the squared residuals */
      uint64_t took = (uint64_t)clk_muldiv(bend / 256, half, 256);
      sq = took < sq ? sq - took : 0;
    }
  }
  fit_ok = 1;
  fit_rate_q16 = (int64_t)TICK_HZ * 65536 + slope;
  /* keep 0 <= b < 1 tick so the coasting step can carry it */
  ref_cap = prev_cap + (uint32_t)(int32_t)(b >> 16);
  b_q16 = b & 0xFFFF;
  rate_q16 = (int64_t)TICK_HZ * 65536 + tangent;
  inv96 = clk_div_2p96((uint64_t)rate_q16);
  ref_sec = s0;
  served = 1;
  coasting = 0;
  coast_s = 0;
  st.rate_q16 = (int32_t)slope;
  st.resid_rms_q8 = (int32_t)isqrt64(sq / (uint64_t)n);
  st.last_resid_q8 = (int32_t)((ring_c[newest] - b) / 256);
  st.valid = 1;
}

void clk_pulse(uint32_t cap, int32_t corr_q16, int have_label, uint32_t label) {
  if (!have_prev) {
    have_prev = 1;
    idle_s = 0;
    prev_cap = cap;
    prev_y = 0;
    cand_ok = have_label;
    cand_label = label;
    return;
  }
  uint32_t dt = cap - prev_cap;
  uint32_t rate = served ? (uint32_t)(rate_q16 >> 16) : TICK_HZ;
  uint32_t n = (dt + rate / 2) / rate;
  if (n == 0) { st.rejects++; return; } /* an extra edge inside the second */
  if (n > 40) { front_reset(); clk_pulse(cap, corr_q16, have_label, label); return; }
  int64_t err = (int64_t)dt - (int64_t)n * rate;
  int64_t gate = (fit_ok ? 160 : 16000) * (int64_t)n;
  if (err > gate || err < -gate) {
    st.rejects++;
    if (++rej_streak >= 5) { front_reset(); clk_pulse(cap, corr_q16, have_label, label); }
    return;
  }
  rej_streak = 0;
  idle_s = 0;
  prev_y += dt;
  prev_cap = cap;

  uint32_t sec;
  if (have_sec) {
    sec = cur_sec + n;
    if (have_label && label != sec) {
      st.mislabels++;
      mis_streak = (mis_streak && label == mis_label + n) ? mis_streak + 1 : 1;
      mis_label = label;
      /* three in a row that agree with each other: the receiver is right */
      if (mis_streak >= 3) {
        st.resets++;
        drop_fit();
        clk_unlock(); /* what was being served was whole seconds off */
        mis_streak = 0;
        sec = label;
      }
    } else if (have_label) {
      mis_streak = 0;
    }
  } else {
    /* start counting only after two sentences agree across a pulse */
    if (have_label && cand_ok && label == cand_label + n) {
      have_sec = 1;
      sec = label;
    } else {
      cand_ok = have_label;
      cand_label = label;
      return;
    }
  }
  cur_sec = sec;
  ring_y[head] = prev_y;
  ring_s[head] = sec;
  ring_c[head] = corr_q16;
  head = (head + 1) % N;
  if (cnt < N) cnt++;
  st.pulses++;
  fit();
}

int clk_valid(void) { return served; }
int clk_fit_full(void) { return fit_ok && cnt == N; }
int64_t clk_fit_rate_q16(void) { return fit_rate_q16; }
int clk_coasting(void) { return coasting; }
uint32_t clk_coast_s(void) { return coast_s; }
uint32_t clk_last_sec(void) { return ref_sec; }
const struct clk_stats* clk_get_stats(void) { return &st; }

int clk_ntp(uint32_t cap, int32_t extra_q16, uint32_t* sec, uint32_t* frac) {
  if (!served) return 0;
  int64_t d = (int64_t)(int32_t)(cap - ref_cap) * 65536 + extra_q16 - b_q16;
  uint64_t t = (uint64_t)ref_sec << 32;
  if (d >= 0) t += clk_mulhi64((uint64_t)d, inv96);
  else t -= clk_mulhi64((uint64_t)(-d), inv96);
  *sec = (uint32_t)(t >> 32);
  *frac = (uint32_t)t;
  return 1;
}
