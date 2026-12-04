// SPDX-License-Identifier: Unlicense
#include "disp.h"
#include "clock.h"
#include "config.h"
#include "nmea.h"
#include <string.h>

#define DEVS 4
#define COLS (DEVS * 8)
#define ROW_TOP 7          /* the register row that is the top line */
#define ROWS_TIME 0x3E     /* rows the digits and colons use */
#define CS_TICKS (TICK_HZ / 100)

/* 3x5 digits, one byte a column, bit 0 the top pixel */
static const uint8_t font[10][3] = {
    {0x1F, 0x11, 0x1F}, {0x00, 0x1F, 0x00}, {0x1D, 0x15, 0x17}, {0x11, 0x15, 0x1F},
    {0x07, 0x04, 0x1F}, {0x17, 0x15, 0x1D}, {0x1F, 0x15, 0x1D}, {0x01, 0x01, 0x1F},
    {0x1F, 0x15, 0x1F}, {0x17, 0x15, 0x1F}};

/* test off, scan all rows, no decode, run, intensity 1 */
static const uint8_t setup[5][2] = {{0x0F, 0}, {0x0B, 7}, {0x09, 0}, {0x0C, 1}, {0x0A, 1}};

static uint8_t screen[COLS]; /* one byte a column, left to right */
static uint8_t dirty, setup_i, on, shown;
static uint32_t t_cs, hundredths, last_sec, setup_age;

/* The nth Sunday of a month, at `hour` local, as NTP seconds of local time. */
static uint32_t nth_sunday(int y, int month, int n, int hour) {
  int yy, mm, dd, h, mi, s, wd;
  ntp_to_civil(civil_to_ntp(y, month, 1, 0, 0, 0), &yy, &mm, &dd, &h, &mi, &s, &wd);
  return civil_to_ntp(y, month, 1 + (7 - wd) % 7 + 7 * (n - 1), hour, 0, 0);
}

void disp_local(uint32_t ntp, int* h, int* m, int* s) {
  int y, mo, d, wd;
  ntp_to_civil(ntp, &y, &mo, &d, h, m, s, &wd);
  int32_t off = TZ_STD_MIN * 60;
#if TZ_HAS_DST
  uint32_t start = nth_sunday(y, TZ_DST_START_MONTH, TZ_DST_START_WEEK, TZ_DST_HOUR) -
                   (uint32_t)(TZ_STD_MIN * 60);
  uint32_t end = nth_sunday(y, TZ_DST_END_MONTH, TZ_DST_END_WEEK, TZ_DST_HOUR) -
                 (uint32_t)(TZ_DST_MIN * 60);
  if (ntp >= start && ntp < end) off = TZ_DST_MIN * 60;
#endif
  ntp_to_civil(ntp + (uint32_t)off, &y, &mo, &d, h, m, s, &wd);
}

static void digit(int v, int col) {
  for (int i = 0; i < 3; i++)
    screen[col + i] = (uint8_t)((font[v][i] << 2) | (screen[col + i] & 1));
}

static void colon(int col) { screen[col] = (uint8_t)(0x28 | (screen[col] & 1)); }

void disp_draw_time(int h, int m, int s) {
  digit(h / 10, 2);  digit(h % 10, 6);  colon(10);
  digit(m / 10, 12); digit(m % 10, 16); colon(20);
  digit(s / 10, 22); digit(s % 10, 26);
}

void disp_draw_top(uint32_t v) {
  for (int c = 0; c < COLS; c++)
    screen[c] = (uint8_t)((screen[c] & 0xFE) | ((v >> (31 - c)) & 1));
}

/* What each chip's row register must hold; data[0] is sent first and ends up
 * in the chip furthest down the chain, which is the leftmost module. */
void disp_row(int row, uint8_t data[4]) {
  for (int i = 0; i < DEVS; i++) {
    uint8_t v = 0;
    for (int k = 0; k < 8; k++)
      v |= (uint8_t)(((screen[(DEVS - 1 - i) * 8 + k] >> (7 - row)) & 1) << k);
    data[i] = v;
  }
}

void disp_init(uint32_t now) {
  disp_hw_init();
  t_cs = now;
  hundredths = setup_age = 0;
  memset(screen, 0, sizeof screen);
  on = 1;
  shown = 0;
  setup_i = 0;
  dirty = 0xFF;
}

void disp_enable(int e) {
  on = (uint8_t)e;
  if (e == 2) return; /* frozen: whatever it shows stays lit, nothing is sent */
  shown = 0;
  memset(screen, 0, sizeof screen);
  dirty = 0xFF;
}

void disp_step(uint32_t now, uint32_t cap) {
  if ((uint32_t)(now - t_cs) >= CS_TICKS) {
    t_cs += CS_TICKS;
    hundredths++;
    uint32_t sec, frac;
    if (on == 2) {
    } else if (on && clk_ntp(cap, 0, &sec, &frac)) {
      if (!shown || sec != last_sec) {
        int h, m, s;
        disp_local(sec, &h, &m, &s);
        disp_draw_time(h, m, s);
        last_sec = sec;
        shown = 1;
        dirty |= ROWS_TIME;
      }
      disp_draw_top(hundredths);
      dirty |= 1 << ROW_TOP;
    } else if (shown) {
      shown = 0;
      memset(screen, 0, sizeof screen);
      dirty = 0xFF;
    }
    /* a module that lost power comes back blank and shut down: set it up
     * again every ten seconds */
    if (++setup_age >= 1000 && on != 2) { setup_age = 0; setup_i = 0; dirty = 0xFF; }
  }
  if (on == 2 || disp_hw_busy()) return;
  uint8_t f[8];
  if (setup_i < 5) {
    for (int i = 0; i < DEVS; i++) { f[2 * i] = setup[setup_i][0]; f[2 * i + 1] = setup[setup_i][1]; }
    setup_i++;
  } else if (dirty) {
    int row = __builtin_ctz(dirty);
    uint8_t d[4];
    dirty &= (uint8_t)~(1 << row);
    disp_row(row, d);
    for (int i = 0; i < DEVS; i++) { f[2 * i] = (uint8_t)(1 + row); f[2 * i + 1] = d[i]; }
  } else {
    return;
  }
  disp_hw_send(f);
}
