// SPDX-License-Identifier: Unlicense
// cc -I../components/gps tcxo_test.c ../components/gps/tcxo.c -lm && ./a.out
#include "tcxo.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TICK_HZ 80000000u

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

int main(void) {
  test_tcxo();
  test_tcxo_sawtooth();
  printf("tcxo tests passed\n");
  return 0;
}
