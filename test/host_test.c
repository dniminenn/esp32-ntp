// SPDX-License-Identifier: Unlicense
// Host test for the parts with no hardware in them: make test
#include "clock.h"
#include "config.h"
#include "nmea.h"
#include "ubx.h"
#include "proto.h"
#include "ptp.h"
#include "tcxo.h"
#include "store.h"
#include "flash.h"
#include "disp.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint64_t rng = 88172645463325252ull;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return (uint32_t)(rng >> 16); }

static void test_math(void) {
  for (int i = 0; i < 100000; i++) {
    uint64_t a = ((uint64_t)rnd() << 32) | rnd(), b = ((uint64_t)rnd() << 32) | rnd();
    assert(clk_mulhi64(a, b) == (uint64_t)(((unsigned __int128)a * b) >> 64));
    uint64_t d = ((uint64_t)TICK_HZ << 16) + (int32_t)rnd() / 8;
    assert(clk_div_2p96(d) == (uint64_t)((((unsigned __int128)1) << 96) / d));
  }
}

/* A crystal `ppm` off nominal, pulses with `jit` ticks of noise either way. */
static double run_clock(double ppm, int jit, double drift_ppm_per_s, int secs) {
  clk_init();
  long double rate = TICK_HZ * (1.0L + ppm * 1e-6L);
  long double tick = 123456789.0L; /* true tick position of pulse 0 */
  uint32_t sec0 = 3900000000u;
  long double last_true = 0;
  long double last_rate = rate;
  for (int k = 0; k < secs; k++) {
    long double t = tick;
    int j = jit ? (int)(rnd() % (2 * jit + 1)) - jit : 0;
    uint32_t cap = (uint32_t)(uint64_t)floorl(t + j);
    clk_pulse(cap, 0, 1, sec0 + k);
    last_true = t;
    last_rate = rate;
    tick += rate;
    rate += TICK_HZ * drift_ppm_per_s * 1e-6L;
  }
  assert(clk_valid());
  double worst = 0;
  for (int i = 0; i < 2000; i++) {
    long double off = (long double)(rnd() % 80000000u) + 0.37L;
    uint32_t cap = (uint32_t)(uint64_t)floorl(last_true + off);
    long double frac_tick = (last_true + off) - floorl(last_true + off);
    uint32_t s, f;
    assert(clk_ntp(cap, (int32_t)(frac_tick * 65536), &s, &f));
    long double got = (long double)(s - (sec0 + secs - 1)) + f / 4294967296.0L;
    long double want = off / last_rate;
    double e = fabs((double)((got - want) * 1e9L));
    if (e > worst) worst = e;
  }
  return worst;
}

static void test_clock(void) {
  /* no noise, steady rate: the arithmetic alone */
  double e = run_clock(-20.85, 0, 0, 60);
  printf("clock exact: worst %.3f ns\n", e);
  assert(e < 0.3); /* one unit of the NTP fraction is 0.233 ns */
  e = run_clock(+35.1, 0, 0, 60);
  assert(e < 0.3);
  /* 25 ns of pulse noise, 60 s */
  e = run_clock(-20.85, 2, 0, 90);
  printf("clock noisy: worst %.1f ns\n", e);
  assert(e < 30.0);
  const struct clk_stats* st = clk_get_stats();
  assert(st->count == FIT_N && st->valid);

  /* a missing pulse keeps the count right */
  clk_init();
  uint32_t rate = 79998332, cap = 1000, sec = 3900000000u;
  for (int k = 0; k < 20; k++) {
    if (k != 10) clk_pulse(cap, 0, 1, sec);
    cap += rate; sec++;
  }
  assert(clk_valid() && clk_last_sec() == sec - 1);
  /* a spurious edge mid-second is ignored */
  clk_pulse(cap - rate / 2, 0, 0, 0);
  clk_pulse(cap, 0, 1, sec);
  assert(clk_last_sec() == sec);
  /* a pulse 10 us out is rejected, the next good one accepted */
  cap += rate; sec++;
  clk_pulse(cap + 800, 0, 1, sec);
  assert(clk_last_sec() == sec - 1);
  cap += rate; sec++;
  clk_pulse(cap, 0, 1, sec);
  assert(clk_last_sec() == sec);
  /* one wrong sentence does not move the count; three do */
  cap += rate; sec++;
  clk_pulse(cap, 0, 1, sec + 7);
  assert(clk_last_sec() == sec);
  for (int k = 0; k < 3; k++) { cap += rate; sec++; clk_pulse(cap, 0, 1, sec + 5); }
  assert(clk_get_stats()->count == 1);
  for (int k = 0; k < 10; k++) { cap += rate; sec++; clk_pulse(cap, 0, 1, sec + 5); }
  assert(clk_valid() && clk_last_sec() == sec + 5);
  /* no sentences at all: nothing is served */
  clk_init();
  for (int k = 0; k < 20; k++) { clk_pulse(cap, 0, 0, 0); cap += rate; }
  assert(!clk_valid());
  /* the tick counter wrapping mid-fit changes nothing */
  clk_init();
  cap = 0xFFFFFFFFu - 5 * rate;
  for (int k = 0; k < 20; k++) { clk_pulse(cap, 0, 1, sec + k); cap += rate; }
  uint32_t s, f;
  assert(clk_ntp(cap - rate + rate / 2, 0, &s, &f));
  assert(s == sec + 19 && f > 0x7FFFF000u && f < 0x80001000u);
}

static long double true_ns(long double tick, long double t0, long double rate, uint32_t sec0) {
  (void)sec0;
  return (tick - t0) / rate * 1e9L;
}

static double model_err_ns(long double tick, long double t0, long double rate, uint32_t sec0) {
  uint32_t s, f;
  assert(clk_ntp((uint32_t)(uint64_t)floorl(tick), (int32_t)((tick - floorl(tick)) * 65536), &s, &f));
  long double got = ((long double)(int32_t)(s - sec0) + f / 4294967296.0L) * 1e9L;
  return (double)(got - true_ns(tick, t0, rate, sec0));
}

static void test_coast(void) {
  clk_init();
  long double rate = TICK_HZ * (1.0L - 20.85e-6L), t0 = 5000000.0L, tick = t0;
  int64_t rate_q16 = (int64_t)(rate * 65536.0L);
  uint32_t sec0 = 3900000000u;
  int k = 0;
  for (; k < 60; k++, tick += rate) {
    clk_pulse((uint32_t)(uint64_t)floorl(tick), 0, 1, sec0 + k);
    clk_second((uint32_t)(uint64_t)(tick + rate * 0.3L), rate_q16);
  }
  assert(clk_valid() && clk_fit_full() && !clk_coasting());
  /* pulses stop: an hour on a perfect holdover rate stays within the fit's error */
  for (int i = 0; i < 3600; i++, k++, tick += rate)
    clk_second((uint32_t)(uint64_t)(tick + rate * 0.3L), rate_q16);
  assert(clk_valid() && clk_coasting() && clk_coast_s() >= 3599 && clk_coast_s() <= 3601);
  double e = model_err_ns(tick + rate * 0.41L, t0, rate, sec0);
  printf("coast 1 h on a true rate: %.2f ns\n", e);
  assert(fabs(e) < 2.0);
  /* a holdover rate 0.1 ppm off moves it 100 ns a second */
  for (int i = 0; i < 100; i++, k++, tick += rate)
    clk_second((uint32_t)(uint64_t)(tick + rate * 0.3L), rate_q16 + (int64_t)(0.1e-6 * 80e6 * 65536));
  double e2 = model_err_ns(tick + rate * 0.41L, t0, rate, sec0);
  printf("then 100 s at +0.1 ppm: %.1f ns\n", e2 - e);
  assert(fabs(fabs(e2 - e) - 10000.0) < 250.0);
  /* pulses return: the fit takes over again and the error is gone */
  for (int i = 0; i < 12; i++, k++, tick += rate) {
    clk_pulse((uint32_t)(uint64_t)floorl(tick), 0, 1, sec0 + k);
    clk_second((uint32_t)(uint64_t)(tick + rate * 0.3L), rate_q16);
  }
  assert(clk_valid() && !clk_coasting() && clk_coast_s() == 0);
  e = model_err_ns(tick - rate * 0.5L, t0, rate, sec0);
  assert(fabs(e) < 1.0);
  /* a single missing pulse does not disturb served time */
  tick += rate; k++;
  clk_second((uint32_t)(uint64_t)(tick + rate * 0.3L), rate_q16);
  e = model_err_ns(tick + rate * 0.35L, t0, rate, sec0);
  assert(fabs(e) < 1.0);
  clk_unlock();
  assert(!clk_valid());
}

/* A crystal whose rate moves: tick position of pulse k, exact. */
static long double bent(long double t0, long double rate, long double acc, long double k) {
  return t0 + rate * k + acc * k * k / 2;
}

/* The same curve by least squares in long double: value and slope at the newest point. */
static void ref_fit(const long double* x, const long double* y, int n, long double* b, long double* slope) {
  long double m[3][4] = {{0}};
  for (int i = 0; i < n; i++) {
    long double p[3] = {1, x[i], x[i] * x[i]};
    for (int r = 0; r < 3; r++) {
      for (int c = 0; c < 3; c++) m[r][c] += p[r] * p[c];
      m[r][3] += p[r] * y[i];
    }
  }
  for (int c = 0; c < 3; c++)
    for (int r = 0; r < 3; r++) {
      if (r == c) continue;
      long double f = m[r][c] / m[c][c];
      for (int j = 0; j < 4; j++) m[r][j] -= f * m[c][j];
    }
  *b = m[0][3] / m[0][0];
  *slope = m[1][3] / m[1][1];
}

static void test_bend(void) {
  for (int i = 0; i < 100000; i++) {
    int64_t a = (int64_t)(((uint64_t)rnd() << 32) | rnd()) >> (rnd() % 40);
    int64_t b = (int64_t)(((uint64_t)rnd() << 32) | rnd()) >> (rnd() % 40);
    int64_t d = (int64_t)((((uint64_t)rnd() << 32) | rnd()) >> (1 + rnd() % 40)) + 1;
    __int128 q = (__int128)a * b / d;
    int64_t got = clk_muldiv(a, b, d);
    if (q > -((__int128)1 << 62) && q < ((__int128)1 << 62)) assert(got == (int64_t)q);
  }
  /* the rate moves 5.6 parts in 1e9 each second: a line through 32 s would trail by 478 ns */
  long double rate = TICK_HZ * (1.0L - 20.85e-6L), acc = -5.6e-9L * TICK_HZ, t0 = 7654321.25L;
  uint32_t sec0 = 3900000000u;
  clk_init();
  int k = 0;
  for (; k < 90; k++) {
    long double t = bent(t0, rate, acc, k);
    clk_pulse((uint32_t)(uint64_t)floorl(t), (int32_t)((t - floorl(t)) * 65536), 1, sec0 + k);
  }
  assert(clk_fit_full());
  double worst = 0;
  for (int i = 0; i <= 100; i++) {
    long double at = k - 1 + i / 100.0L, t = bent(t0, rate, acc, at);
    uint32_t s, f;
    assert(clk_ntp((uint32_t)(uint64_t)floorl(t), (int32_t)((t - floorl(t)) * 65536), &s, &f));
    long double got = (long double)(int32_t)(s - sec0) + f / 4294967296.0L;
    double e = fabs((double)((got - at) * 1e9L));
    if (e > worst) worst = e;
  }
  printf("moving rate: worst %.2f ns, drift %.4f of %.4f ticks/s2\n", worst,
         clk_get_stats()->drift_q16 / 65536.0, (double)acc);
  assert(worst < 3.3); /* the second after the pulse runs on the tangent: half the drift, 2.8 ns */
  assert(fabs(clk_get_stats()->drift_q16 / 65536.0 - (double)acc) < 0.001);
  assert(clk_get_stats()->resid_rms_q8 < 2);

  /* noise, missing pulses and corrections: the integer fit against the long double one */
  double worst_ref = 0;
  for (int round = 0; round < 300; round++) {
    clk_init();
    long double hx[FIT_N], hy[FIT_N], x[FIT_N], y[FIT_N];
    int have = 0, last = 0;
    acc = ((int)(rnd() % 2001) - 1000) * 1e-12L * TICK_HZ;
    int len = 40 + (int)(rnd() % 60);
    uint32_t cap0 = 0;
    for (k = 0; k < len; k++) {
      if (k > 2 && rnd() % 9 == 0) continue;
      long double t = bent(t0, rate, acc, k) + (int)(rnd() % 9) - 4;
      int32_t corr = (int32_t)(rnd() % 400000) - 200000;
      uint32_t cap = (uint32_t)(uint64_t)floorl(t);
      uint32_t before = clk_get_stats()->pulses;
      clk_pulse(cap, corr, 1, sec0 + k);
      if (clk_get_stats()->pulses == before) continue;
      if (have == FIT_N) { memmove(hx, hx + 1, sizeof hx - sizeof hx[0]); memmove(hy, hy + 1, sizeof hy - sizeof hy[0]); have--; }
      hx[have] = k;
      hy[have] = floorl(t) + corr / 65536.0L;
      have++;
      last = k;
      cap0 = cap;
    }
    assert(have >= CLK_BEND_MIN && clk_get_stats()->count == have);
    for (int i = 0; i < have; i++) { x[i] = hx[i] - last; y[i] = hy[i] - (long double)cap0 - x[i] * TICK_HZ; }
    long double b, slope;
    ref_fit(x, y, have, &b, &slope);
    /* the tick the model puts at second `last`, and half a second on */
    for (int half = 0; half < 2; half++) {
      long double tick = (long double)cap0 + b + half * (TICK_HZ + slope) / 2;
      uint32_t s, f;
      assert(clk_ntp((uint32_t)(uint64_t)floorl(tick), (int32_t)((tick - floorl(tick)) * 65536), &s, &f));
      long double got = (long double)(int32_t)(s - (sec0 + last)) + f / 4294967296.0L;
      double e = fabs((double)((got - half * 0.5L) * 1e9L));
      if (e > worst_ref) worst_ref = e;
    }
  }
  printf("against the long double fit: worst %.3f ns\n", worst_ref);
  assert(worst_ref < 0.5); /* one unit of the NTP fraction is 0.233 ns */
}

static void test_tcxo(void) {
  memset(tcxo_get_table(), 0, sizeof(struct tcxo_table));
  tcxo_init();
  long double rate = TICK_HZ * (1.0L - 20.85e-6L);
  long double et = 1.5e-6L; /* TCXO fast by 1.5 ppm */
  long double period = 256.0L / (32768.0L * (1.0L + et)) * rate;
  long double ev = 12345.0L, now = 0;
  int64_t fit_q16 = (int64_t)(rate * 65536.0L);
  for (int sec = 0; sec < 300; sec++) {
    now += rate;
    int n = 0;
    for (; ev < now; ev += period, n++)
      if (n % 3 != 1) tcxo_event((uint32_t)(uint64_t)floorl(ev)); /* the loop misses some */
    tcxo_second(sec >= 20 && sec < 200 ? fit_q16 : 0, 1, 100);
    if (sec == 199) assert(tcxo_get_stats()->from == TCXO_FROM_TRACK);
  }
  const struct tcxo_stats* t = tcxo_get_stats();
  printf("tcxo err %d ppt (want 1500000), resid %d, xtal %d ppt\n", t->err_ppt, t->resid_ppt, t->xtal_ppt);
  assert(t->ratio_valid && t->hold_ok && t->from == TCXO_FROM_TRACK && t->bad_spacing == 0);
  assert(abs(t->err_ppt - 1500000) < 3000);
  assert(llabs(tcxo_hold_rate_q16() - fit_q16) < 80 * 65536 / 1000); /* 1 ppb, 100 s into holdover */
  assert(tcxo_get_table()->global_n == 180);
  /* a different divisor is refused, not mistaken for a frequency */
  uint32_t c = 777;
  for (int i = 0; i < 10; i++) { tcxo_event(c); c += 1246117; }
  assert(tcxo_get_stats()->bad_spacing > 0 && !tcxo_get_stats()->ratio_valid);
  /* and the rate it had is kept through the gap */
  tcxo_second(0, 1, 100);
  assert(tcxo_get_stats()->hold_ok && llabs(tcxo_hold_rate_q16() - fit_q16) < 80 * 65536 / 1000);
}

/* A DS3231 and a crystal over a temperature that falls and rises. The chip
 * converts every 64 s and retunes when its quarter-degree reading changes;
 * between retunes its error follows the true temperature. */
struct saw {
  long double ev, now, err_ns, worst_ppb;
  int reg, sec, glitch;
};


static void saw_run(struct saw* w, int seconds, long double t_start, long double slope, int locked) {
  for (int i = 0; i < seconds; i++, w->sec++) {
    long double temp = t_start + slope * i;
    if (w->sec % 64 == 0) w->reg = (int)lroundl(temp * 4);
    long double base = 245e-9L + 12e-9L * ((w->reg % 3) - 1);
    long double et = base + 0.6e-6L * (temp - w->reg / 4.0L);          /* 150 ppb a quarter degree */
    long double rate = TICK_HZ * (1.0L - 20.76e-6L - 0.2e-6L * (temp - 6.0L)); /* k = 0.25 */
    long double period = 256.0L / (32768.0L * (1.0L + et)) * rate;
    w->now += rate;
    for (; w->ev < w->now; w->ev += period) tcxo_event((uint32_t)(uint64_t)floorl(w->ev));
    if (w->glitch && i % 700 == 350) tcxo_event((uint32_t)(uint64_t)floorl(w->ev) - 200000);
    if (w->glitch && i % 70 == 35) w->ev -= period / 256; /* a stray edge: every capture after it a cycle early */
    tcxo_second(locked ? (int64_t)(rate * 65536.0L) : 0, 1, w->reg);
    if (!locked) {
      assert(tcxo_get_stats()->hold_ok && tcxo_hold_rate_q16());
      long double ppb = ((long double)tcxo_hold_rate_q16() / 65536.0L - rate) / rate * 1e9L;
      w->err_ns += ppb;
      if (fabsl(ppb) > w->worst_ppb) w->worst_ppb = fabsl(ppb);
    }
  }
}

static void test_tcxo_sawtooth(void) {
  struct tcxo_table* tb = tcxo_get_table();
  memset(tb, 0, sizeof *tb);
  tcxo_init();
  struct saw w = {.ev = 999.0L};
  const long double sl = 0.0002L;
  /* locked: 6.6 C down to 5.4 C and back, twice */
  for (int lap = 0; lap < 2; lap++) {
    saw_run(&w, 6000, 6.6L, -sl, 1);
    saw_run(&w, 6000, 5.4L, +sl, 1);
  }
  const struct tcxo_stats* t = tcxo_get_stats();
  printf("tcxo sawtooth: at 6.0 C edges %d and %d ppb (want 308, 158), k %d ppm (want 250000), step err %d ppt, track err %d ppt\n",
         tb->hi[184] * TCXO_EDGE_PPT / 1000, tb->lo[184] * TCXO_EDGE_PPT / 1000, t->k_ppm, t->step_err_ppt, t->track_err_ppt);
  assert(tb->hi_n[184] >= 2 && tb->lo_n[184] >= 2);
  assert(abs(tb->hi[184] * TCXO_EDGE_PPT - 308000) < 10000 && abs(tb->lo[184] * TCXO_EDGE_PPT - 158000) < 10000);
  assert(abs(t->k_ppm - 250000) < 30000);
  assert(t->step_err_ppt < 20000 && t->track_err_ppt < 10000);
  /* holdover over the same ground, with the 32 kHz glitching now and then */
  w.glitch = 1;
  saw_run(&w, 6000, 6.6L, -sl, 0);
  saw_run(&w, 6000, 5.4L, +sl, 0);
  printf("  3.3 h holdover through 10 retunes: %.1f us, worst rate error %.1f ppb, %u slips, %u bad spacings\n",
         (double)(w.err_ns / 1000), (double)w.worst_ppb, t->slips, t->bad_spacing);
  assert(t->from == TCXO_FROM_EDGE && t->bad_spacing >= 10 && t->bad_spacing < 30 && t->slips >= 150);
  assert(fabsl(w.err_ns) < 60000 && w.worst_ppb < 25);
  /* colder than ever learned: carried through the retunes, and said so */
  w.err_ns = w.worst_ppb = 0;
  saw_run(&w, 6000, 6.6L, -sl, 1);
  saw_run(&w, 5000, 5.4L, -sl, 0);
  printf("  1.4 h holdover into 4 unlearned retunes: %.1f us, worst rate error %.1f ppb\n",
         (double)(w.err_ns / 1000), (double)w.worst_ppb);
  assert(t->from == TCXO_FROM_FREE && w.worst_ppb < 150);
}

/* A flash chip in memory: programming can only clear bits. */
static uint8_t fake[2 * FL_SECTOR];
static int fake_ops, fake_fail_after = -1;
int fl_init(uint32_t base, uint32_t size) { assert(base == STORE_ADDR && size == sizeof fake); return 1; }
uint32_t fl_id(void) { return 0x1640ef; }
int fl_busy(void) { return 0; }
void fl_read(uint32_t addr, uint8_t* buf, uint32_t n) { memcpy(buf, fake + (addr - STORE_ADDR), n); }
void fl_erase_sector(uint32_t addr) {
  if (fake_fail_after >= 0 && fake_ops++ >= fake_fail_after) return;
  memset(fake + (addr - STORE_ADDR), 0xFF, FL_SECTOR);
}
void fl_program(uint32_t addr, const uint8_t* buf, uint32_t n) {
  assert(n <= FL_CHUNK && (addr & 255) + n <= 256);
  if (fake_fail_after >= 0 && fake_ops++ >= fake_fail_after) return;
  for (uint32_t i = 0; i < n; i++) fake[addr - STORE_ADDR + i] &= buf[i];
}

static void store_run(void) {
  uint32_t t = 0;
  store_second();
  for (int i = 0; i < 1000 && store_get_stats()->busy; i++) store_step(t += TICK_HZ / 1000);
  assert(!store_get_stats()->busy);
}

static void test_store(void) {
  struct tcxo_table* tb = tcxo_get_table();
  memset(fake, 0xFF, sizeof fake);
  memset(tb, 0, sizeof *tb);
  store_init();
  assert(store_get_stats()->ready && !store_get_stats()->loaded);
  /* nothing learned: nothing written, even when asked */
  store_request(); store_run();
  assert(store_get_stats()->saves == 0 && fake[0] == 0xFF);
  tb->hi[184] = 640; tb->hi_n[184] = 3; tb->global_ppt = 300000; tb->global_n = 50;
  store_request(); store_run();
  assert(store_get_stats()->saves == 1 && store_get_stats()->seq == 1);
  /* not again until the hour is up and enough is new */
  tb->global_n += STORE_MIN_NEW;
  for (int i = 0; i < STORE_PERIOD_S - 2; i++) store_run();
  assert(store_get_stats()->saves == 1);
  tb->lo[185] = 340;
  store_run(); store_run();
  assert(store_get_stats()->saves == 2 && store_get_stats()->seq == 2);
  /* the two copies are in different sectors */
  assert(fake[0] != 0xFF && fake[FL_SECTOR] != 0xFF);
  memset(tb, 0, sizeof *tb);
  store_init();
  assert(store_get_stats()->loaded && store_get_stats()->seq == 2 && tb->lo[185] == 340 &&
         tb->global_n == 50 + STORE_MIN_NEW);
  /* a write cut short leaves the older copy to restore from */
  tb->lo[185] = 1; tb->global_n++;
  fake_ops = 0; fake_fail_after = 20;
  store_request(); store_run();
  fake_fail_after = -1;
  assert(store_get_stats()->errors == 1 && store_get_stats()->saves == 0);
  memset(tb, 0, sizeof *tb);
  store_init();
  assert(store_get_stats()->loaded && store_get_stats()->seq == 2 && tb->lo[185] == 340);
  /* and the next save goes over the torn copy, not the good one */
  tb->lo[185] = 2; tb->global_n++;
  store_request(); store_run();
  assert(store_get_stats()->saves == 1 && store_get_stats()->seq == 3);
  memset(tb, 0, sizeof *tb);
  store_init();
  assert(store_get_stats()->seq == 3 && tb->lo[185] == 2);
  /* one flipped bit is caught */
  fake[(store_get_stats()->seq & 1 ? 0 : FL_SECTOR) + 100] ^= 4;
  memset(tb, 0, sizeof *tb);
  store_init();
  assert(store_get_stats()->loaded && store_get_stats()->seq == 2 && tb->lo[185] == 340);
  assert(store_crc32((const uint8_t*)"123456789", 9) == 0xCBF43926u);
}

/* The chain of four MAX7219s as the wire sees it. */
static uint8_t chip_reg[4][16];
static int disp_frames;
void disp_hw_init(void) {}
int disp_hw_busy(void) { return 0; }
void disp_hw_send(const uint8_t f[8]) {
  for (int i = 0; i < 4; i++) chip_reg[i][f[2 * i] & 15] = f[2 * i + 1];
  disp_frames++;
}

/* The ESP-IDF firmware's Max7219Chain::setColumn and flush, transcribed. */
static uint8_t ref_rev(uint8_t b) {
  b = (uint8_t)((b & 0xF0) >> 4 | (b & 0x0F) << 4);
  b = (uint8_t)((b & 0xCC) >> 2 | (b & 0x33) << 2);
  return (uint8_t)((b & 0xAA) >> 1 | (b & 0x55) << 1);
}
static void ref_frames(const uint8_t scr[32], uint8_t out[8][4]) {
  uint8_t shadow[32] = {0};
  for (int col = 0; col < 32; col++) {
    int dev = 3 - col / 8, cid = 7 - col % 8;
    for (int row = 0; row < 8; row++)
      if ((scr[col] >> (7 - row)) & 1) shadow[dev * 8 + row] |= (uint8_t)(1 << cid);
  }
  for (int row = 0; row < 8; row++)
    for (int i = 0; i < 4; i++) out[row][i] = ref_rev(shadow[i * 8 + row]);
}
/* MatrixDisplay::drawTime and drawTopRowFromCentiseconds, transcribed. */
static void ref_screen(uint8_t scr[32], int h, int m, int s, uint32_t cs) {
  static const uint8_t f[10][3] = {{0x1F, 0x11, 0x1F}, {0x00, 0x1F, 0x00}, {0x1D, 0x15, 0x17},
      {0x11, 0x15, 0x1F}, {0x07, 0x04, 0x1F}, {0x17, 0x15, 0x1D}, {0x1F, 0x15, 0x1D},
      {0x01, 0x01, 0x1F}, {0x1F, 0x15, 0x1F}, {0x17, 0x15, 0x1F}};
  int d[6] = {h / 10, h % 10, m / 10, m % 10, s / 10, s % 10}, col = 2, k = 0;
  memset(scr, 0, 32);
  for (int g = 0; g < 3; g++) {
    for (int j = 0; j < 2; j++, k++, col += 4)
      for (int i = 0; i < 3; i++) scr[col + i] = (uint8_t)(f[d[k]][i] << 2);
    if (g < 2) { scr[col] = 0x14 << 1; col += 2; }
  }
  for (int c = 0; c < 32; c++) scr[c] = (uint8_t)((scr[c] & 0xFE) | ((cs >> (31 - c)) & 1));
}

static void test_disp(void) {
  int h, m, s;
  /* Atlantic time: UTC-4, UTC-3 between the two changes */
  disp_local(civil_to_ntp(2026, 12, 4, 4, 30, 9), &h, &m, &s);
  assert(h == 0 && m == 30 && s == 9);
  disp_local(civil_to_ntp(2026, 3, 8, 5, 59, 59), &h, &m, &s);
  assert(h == 1 && m == 59 && s == 59);
  disp_local(civil_to_ntp(2026, 3, 8, 6, 0, 0), &h, &m, &s);
  assert(h == 3 && m == 0);
  disp_local(civil_to_ntp(2026, 11, 1, 4, 59, 59), &h, &m, &s);
  assert(h == 1 && m == 59);
  disp_local(civil_to_ntp(2026, 11, 1, 5, 0, 0), &h, &m, &s);
  assert(h == 1 && m == 0);
  disp_local(civil_to_ntp(2027, 3, 14, 6, 0, 0), &h, &m, &s);
  assert(h == 3);
  disp_local(civil_to_ntp(2027, 7, 1, 2, 0, 0), &h, &m, &s);
  assert(h == 23);

  /* every frame the old firmware would have put on the wire, bit for bit */
  static const int times[][3] = {{0, 0, 0}, {12, 34, 56}, {23, 59, 59}, {8, 17, 40}, {19, 26, 3}};
  for (unsigned t = 0; t < sizeof times / sizeof times[0]; t++) {
    uint32_t cs = 0x9E3779B9u * (t + 1);
    uint8_t scr[32], want[8][4], got[4];
    ref_screen(scr, times[t][0], times[t][1], times[t][2], cs);
    ref_frames(scr, want);
    disp_draw_time(times[t][0], times[t][1], times[t][2]);
    disp_draw_top(cs);
    for (int row = 0; row < 8; row++) {
      disp_row(row, got);
      assert(memcmp(got, want[row], 4) == 0);
    }
  }

  /* through the loop: set-up frames, then the time, then only what changed */
  clk_init();
  long double rate = TICK_HZ, tick = 1000;
  uint32_t sec0 = civil_to_ntp(2026, 12, 4, 16, 20, 0);
  for (int k = 0; k < 12; k++, tick += rate) clk_pulse((uint32_t)tick, 0, 1, sec0 + k);
  assert(clk_valid());
  uint32_t now = (uint32_t)tick - TICK_HZ / 2; /* half a second after the last pulse */
  disp_init(now);
  memset(chip_reg, 0xEE, sizeof chip_reg);
  for (int i = 0; i < 4000; i++) { now += 2000; disp_step(now, now + 2000); }
  for (int i = 0; i < 4; i++)
    assert(chip_reg[i][0x0C] == 1 && chip_reg[i][0x0A] == 1 && chip_reg[i][0x09] == 0 &&
           chip_reg[i][0x0B] == 7 && chip_reg[i][0x0F] == 0);
  uint8_t scr[32], want[8][4];
  ref_screen(scr, 12, 20, 11, 10); /* 16:20:11 UTC, ten hundredths in */
  ref_frames(scr, want);
  for (int row = 0; row < 8; row++)
    for (int i = 0; i < 4; i++) assert(chip_reg[i][1 + row] == want[row][i]);
  /* between seconds only the top row is rewritten: one frame a hundredth */
  disp_frames = 0;
  for (int i = 0; i < 8000; i++) { now += 2000; disp_step(now, now + 2000); }
  assert(disp_frames == 20);
}

static void test_civil(void) {
  int y, mo, d, h, mi, sc, wd;
  uint32_t t = civil_to_ntp(2026, 12, 4, 3, 21, 9);
  ntp_to_civil(t, &y, &mo, &d, &h, &mi, &sc, &wd);
  assert(y == 2026 && mo == 12 && d == 4 && h == 3 && mi == 21 && sc == 9 && wd == 5);
  ntp_to_civil(civil_to_ntp(2028, 2, 29, 23, 59, 59), &y, &mo, &d, &h, &mi, &sc, &wd);
  assert(y == 2028 && mo == 2 && d == 29 && wd == 2);
}

static void test_nmea(void) {
  const char* s = "$GNRMC,123519.00,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*";
  uint8_t x = 0;
  for (const char* p = s + 1; *p != '*'; p++) x ^= (uint8_t)*p;
  char buf[128];
  snprintf(buf, sizeof buf, "%s%02X\r\n", s, x);
  uint32_t sec = 0;
  int got = 0;
  for (char* p = buf; *p; p++) got |= nmea_feed(*p, &sec);
  assert(got);
  /* 1994-03-23 12:35:19 UTC */
  assert(sec == 764426119u + 2208988800u);
  /* bad checksum, and status V, are refused */
  buf[10] ^= 1;
  got = 0;
  for (char* p = buf; *p; p++) got |= nmea_feed(*p, &sec);
  assert(!got);
  const char* v = "$GPRMC,123519.00,V,,,,,,,230394,,*";
  x = 0;
  for (const char* p = v + 1; *p != '*'; p++) x ^= (uint8_t)*p;
  snprintf(buf, sizeof buf, "%s%02X\r\n", v, x);
  got = 0;
  for (char* p = buf; *p; p++) got |= nmea_feed(*p, &sec);
  assert(!got);
}

static void test_proto(void) {
  const uint8_t mac[6] = CFG_MAC, ip[4] = CFG_IP;
  const uint8_t pmac[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x02}, pip[4] = {192, 168, 1, 24};
  uint8_t f[128], g[128];
  /* RFC 1071 example */
  const uint8_t ex[8] = {0x00, 0x01, 0xf2, 0x03, 0xf4, 0xf5, 0xf6, 0xf7};
  assert(csum16(ex, 8, 0) == 0xddf2);

  /* a request from a peer to us */
  uint8_t req[48] = {0x23};
  for (int i = 40; i < 48; i++) req[i] = (uint8_t)(0xA0 + i);
  int len = build_udp(f, pmac, pip, mac, ip, 40000, 123, req, 48);
  udp_finish(f);
  assert(len == 90);
  struct udp_in u;
  assert(frame_classify(f, len, mac, ip, &u) == F_UDP);
  assert(u.dport == 123 && u.sport == 40000 && u.plen == 48);
  assert(memcmp(u.src_mac, pmac, 6) == 0 && memcmp(u.src_ip, pip, 4) == 0);
  assert(ntp_request_ok(u.payload, u.plen));
  /* corrupt payload: checksum catches it */
  f[70] ^= 0x10;
  assert(frame_classify(f, len, mac, ip, &u) == F_NONE);
  f[70] ^= 0x10;
  /* someone else's MAC */
  f[5] ^= 1;
  assert(frame_classify(f, len, mac, ip, &u) == F_NONE);
  f[5] ^= 1;

  /* first exchange is basic */
  struct ntp_peer* p = ntp_peer_for(pip);
  uint8_t rsp[48];
  assert(ntp_reply(rsp, req, p, 1, 1000, 0x1111, 999, 1) == 0);
  assert(memcmp(rsp + 24, req + 40, 8) == 0);
  assert((rsp[0] >> 6) == 0 && rsp[1] == 1 && (rsp[0] & 7) == 4);
  put32(rsp + 40, 1000); put32(rsp + 44, 0x2222);
  ntp_sent(p, rsp, 1000, 0x3333);
  /* client echoes our receive stamp: interleaved, carrying the measured stamp */
  uint8_t req2[48] = {0x23};
  memcpy(req2 + 24, rsp + 32, 8);
  for (int i = 32; i < 40; i++) req2[i] = (uint8_t)i;
  for (int i = 40; i < 48; i++) req2[i] = (uint8_t)(i * 3);
  uint8_t rsp2[48];
  assert(ntp_reply(rsp2, req2, p, 1, 1001, 0x4444, 1000, 1) == 1);
  assert(memcmp(rsp2 + 24, req2 + 32, 8) == 0);
  uint8_t want[8];
  put32(want, 1000); put32(want + 4, 0x3333);
  assert(memcmp(rsp2 + 40, want, 8) == 0);
  /* a stale origin falls back to basic */
  req2[24] ^= 1;
  assert(ntp_reply(rsp2, req2, p, 1, 1001, 0x4444, 1000, 1) == 0);
  /* unlocked: alarm bits, never interleaved */
  req2[24] ^= 1;
  assert(ntp_reply(rsp2, req2, p, 0, 0, 0, 0, 65536) == 0 && (rsp2[0] >> 6) == 3);

  /* ARP request for us, reply goes back to the asker */
  memset(f, 0, 60);
  memset(f, 0xFF, 6); memcpy(f + 6, pmac, 6); f[12] = 8; f[13] = 6;
  uint8_t* a = f + 14;
  a[1] = 1; a[2] = 8; a[4] = 6; a[5] = 4; a[7] = 1;
  memcpy(a + 8, pmac, 6); memcpy(a + 14, pip, 4); memcpy(a + 24, ip, 4);
  assert(frame_classify(f, 60, mac, ip, &u) == F_ARP_REQ);
  assert(build_arp_reply(g, f, mac, ip) == 60);
  assert(memcmp(g, pmac, 6) == 0 && g[21] == 2 && memcmp(g + 22, mac, 6) == 0);
  assert(memcmp(g + 28, ip, 4) == 0 && memcmp(g + 38, pip, 4) == 0);
  a[27] ^= 1; /* asking for another address */
  assert(frame_classify(f, 60, mac, ip, &u) == F_NONE);
  assert(build_arp_announce(g, mac, ip, 90) == 90 && g[0] == 0xFF);
}

static void test_arp(void) {
  static const uint8_t mac[6] = {2, 0, 0, 0, 0, 1}, ip[4] = {10, 0, 0, 1}, peer[4] = {10, 0, 0, 9};
  uint8_t req[64], rep[64];
  const uint8_t *m, *a;
  assert(build_arp_request(req, mac, ip, peer) == 60);
  assert(req[0] == 0xFF && req[5] == 0xFF && req[12] == 0x08 && req[13] == 0x06 && req[21] == 1);
  assert(memcmp(req + 38, peer, 4) == 0);
  assert(arp_sender(req, 60, &m, &a) && memcmp(m, mac, 6) == 0 && memcmp(a, ip, 4) == 0);
  /* the peer answers it as this code would */
  static const uint8_t pmac[6] = {2, 0, 0, 0, 0, 9};
  assert(frame_classify(req, 60, pmac, peer, &(struct udp_in){0}) == F_ARP_REQ);
  assert(build_arp_reply(rep, req, pmac, peer) == 60 && rep[21] == 2);
  assert(arp_sender(rep, 60, &m, &a) && memcmp(m, pmac, 6) == 0 && memcmp(a, peer, 4) == 0);
  assert(!arp_sender(rep, 41, &m, &a));
  rep[12] = 0x08; rep[13] = 0x00;
  assert(!arp_sender(rep, 60, &m, &a));
}

static void test_ptp(void) {
  static const uint8_t m[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55};
  static const uint8_t id[10] = {0x02, 0x11, 0x22, 0xFF, 0xFE, 0x33, 0x44, 0x55, 0, 1};
  struct ptp_port p;
  struct ptp_time t;
  uint8_t b[PTP_ANNOUNCE_LEN], r[PTP_DELAY_RESP_LEN];
  ptp_port_init(&p, m, 7);
  assert(memcmp(p.id, id, 10) == 0 && p.domain == 7);

  ptp_from_ntp(3900000000u, 0x80000000u, 37, &t);
  assert(t.sec == 1691011237u && t.ns == 500000000 && t.sub == 0);
  ptp_from_ntp(100, 1, 37, &t); /* era 1, and a quarter of a nanosecond */
  assert(t.sec == 100 + 4294967296ull - 2208988800u + 37 && t.ns == 0 && t.sub == 15258);

  assert(ptp_sync(b, &p, 0x1234) == 44);
  assert(b[0] == 0 && b[1] == 2 && b[2] == 0 && b[3] == 44 && b[4] == 7 && b[6] == 0x02 && b[7] == 0);
  assert(memcmp(b + 20, id, 10) == 0 && b[30] == 0x12 && b[31] == 0x34 && b[32] == 0 && b[33] == 0);

  t.sec = 0x0102030405ull; t.ns = 0x3B9AC9FF; t.sub = 0xABCD;
  assert(ptp_follow_up(b, &p, 0x1234, &t) == 44);
  static const uint8_t ts[10] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x3B, 0x9A, 0xC9, 0xFF};
  assert(b[0] == 8 && b[6] == 0 && b[32] == 2 && memcmp(b + 34, ts, 10) == 0);
  assert(b[13] == 0 && b[14] == 0xAB && b[15] == 0xCD && b[30] == 0x12 && b[31] == 0x34);

  struct ptp_quality q = {6, 0x21, 0x20, 1, 37};
  assert(ptp_announce(b, &p, 9, &q) == 64);
  assert(b[0] == 0x0B && b[3] == 64 && b[7] == 0x3C && b[32] == 5 && b[33] == 1);
  assert(b[44] == 0 && b[45] == 37 && b[47] == 128 && b[48] == 6 && b[49] == 0x21 && b[52] == 128);
  assert(memcmp(b + 53, id, 8) == 0 && b[61] == 0 && b[62] == 0 && b[63] == 0x20);
  q.traceable = 0;
  ptp_announce(b, &p, 9, &q);
  assert(b[7] == 0x0C);

  /* a Delay_Req from another clock, with a correction a switch put in */
  uint8_t req[44];
  memset(req, 0, sizeof req);
  req[0] = 0x01; req[1] = 0x12; req[3] = 44; req[4] = 7; req[15] = 0x99;
  for (int i = 0; i < 10; i++) req[20 + i] = (uint8_t)(0xA0 + i);
  req[30] = 0xBE; req[31] = 0xEF;
  assert(ptp_delay_req_ok(req, 44, &p) && !ptp_delay_req_ok(req, 43, &p));
  req[4] = 8; assert(!ptp_delay_req_ok(req, 44, &p)); req[4] = 7;
  req[0] = 0x00; assert(!ptp_delay_req_ok(req, 44, &p)); req[0] = 0x01;
  assert(ptp_delay_resp(r, &p, req, &t, 1) == 54);
  assert(r[0] == 9 && r[3] == 54 && r[6] == 0x04 && r[15] == 0x99 && r[30] == 0xBE && r[31] == 0xEF);
  assert(r[32] == 3 && memcmp(r + 34, ts, 10) == 0 && memcmp(r + 44, req + 20, 10) == 0);
  assert(memcmp(r + 20, id, 10) == 0);
  ptp_delay_resp(r, &p, req, &t, 0);
  assert(r[6] == 0);

  assert(ptp_accuracy(25) == 0x20 && ptp_accuracy(26) == 0x21 && ptp_accuracy(1000) == 0x23);
  assert(ptp_accuracy(10000000) == 0x2B && ptp_accuracy(20000000000ll) == 0x31);

  /* the group frame: one hop, checksums good */
  static const uint8_t ip4[4] = {192, 168, 1, 123};
  uint8_t f[128];
  int n = ptp_sync(b, &p, 1);
  int len = build_udp(f, m, ip4, ptp_group_mac, ptp_group_ip, 319, 319, b, n);
  ip_set_ttl(f, 1);
  udp_finish(f);
  assert(len == 86 && f[ETH_HDR + 8] == 1 && csum16(f + ETH_HDR, 20, 0) == 0xFFFF);
}

/* what the firmware sends the receiver */
static uint8_t gps_out[64];
static int gps_out_n;
void gps_putc(uint8_t c) { if (gps_out_n < 64) gps_out[gps_out_n++] = c; }

static void ubx_tp(uint32_t tow_ms, int32_t err, uint8_t flags, int spoil) {
  uint8_t f[24] = {0xB5, 0x62, 0x0D, 0x01, 16, 0}, a = 0, b = 0;
  memcpy(f + 6, &tow_ms, 4);
  memcpy(f + 14, &err, 4);
  f[20] = flags;
  for (int i = 2; i < 22; i++) { a = (uint8_t)(a + f[i]); b = (uint8_t)(b + a); }
  f[22] = a;
  f[23] = (uint8_t)(b + spoil);
  for (int i = 0; i < 24; i++) assert(ubx_feed(f[i]));
}

static void test_ubx(void) {
  static const uint8_t want[] = {0xB5, 0x62, 0x0A, 0x04, 0, 0, 0x0E, 0x34,
                                 0xB5, 0x62, 0x06, 0x01, 3, 0, 0x0D, 0x01, 1, 0x19, 0x69};
  ubx_second();
  assert(gps_out_n == sizeof want && !memcmp(gps_out, want, sizeof want));
  ubx_second();
  assert(gps_out_n == sizeof want);

  /* 2026-12-15 23:52:26 UTC is 258746 s into the week, 258764 of GPS time */
  uint32_t sec = civil_to_ntp(2026, 12, 15, 23, 52, 26);
  int32_t ps = 1;
  assert(!ubx_pulse_err(sec, &ps) && ps == 1);
  ubx_tp(258764000, 7074, 2, 0);
  assert(ubx_pulse_err(sec, &ps) && ps == 7074);
  ubx_tp(258765000, -9992, 2, 0); /* already the next one */
  assert(ubx_pulse_err(sec, &ps) && ps == 7074);
  assert(ubx_pulse_err(sec + 1, &ps) && ps == -9992);
  ps = 5;
  assert(!ubx_pulse_err(sec + 2, &ps) && ps == 5);
  ubx_tp(258748000, 300, 1, 0); /* the same by UTC */
  assert(ubx_pulse_err(sec + 2, &ps) && ps == 300);
  ubx_tp(258749000, 400, 0x11, 0); /* error not known */
  assert(!ubx_pulse_err(sec + 3, &ps));
  ubx_tp(258750000, 500, 1, 1); /* checksum wrong */
  assert(!ubx_pulse_err(sec + 4, &ps) && ubx_get_stats()->bad == 1);
  assert(!ubx_feed('$'));
  gps_out_n = 0;
  for (int i = 0; i < 10; i++) ubx_second(); /* silent: asked again */
  assert(gps_out_n == sizeof want);

  /* pulses on the edges of a 48 MHz clock: the stated error brings the fit to the second */
  double rms[2];
  for (int use = 0; use < 2; use++) {
    clk_init();
    for (int k = 0; k < 60; k++) {
      double t = 80000000.0 * (k + 1), step = 80e6 / 48e6, ph = 0.37 * k;
      double late = (ph - floor(ph) - 0.5) * step; /* ticks from the second to the edge */
      int32_t err = (int32_t)(-late * 12500);
      clk_pulse((uint32_t)(int64_t)floor(t + late), use ? (int32_t)((int64_t)err * 65536 / 12500) : 0, 1, sec + (uint32_t)k);
    }
    rms[use] = clk_get_stats()->resid_rms_q8 * 12.5 / 256;
  }
  printf("receiver clock steps: fit residual %.1f ns as they come, %.1f corrected\n", rms[0], rms[1]);
  assert(rms[1] < rms[0] * 0.75);
}

int main(void) {
  setvbuf(stdout, NULL, _IONBF, 0);
  test_math();
  test_clock();
  test_coast();
  test_bend();
  test_tcxo();
  test_tcxo_sawtooth();
  test_store();
  test_disp();
  test_civil();
  test_nmea();
  test_ubx();
  test_proto();
  test_arp();
  test_ptp();
  puts("host tests passed");
  return 0;
}
