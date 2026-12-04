// SPDX-License-Identifier: Unlicense
#include "ds3231.h"
#include "hw.h"
#include "nmea.h"
#include <string.h>

#define ADDR 0x68
#define HALF_BIT 400 /* ticks: 5 us, a 100 kHz bus */

/* --- bus engine ---------------------------------------------------------- */

enum { B_IDLE, B_START, B_TXBIT, B_TXACK, B_RSTART, B_RXBIT, B_RXACK, B_STOP };
static struct {
  uint8_t state, ph, bit, cur, reading, err, done;
  uint8_t w[9], r[8];
  uint8_t wn, wi, rn, ri;
  uint32_t t_next;
} b;

/* Write w[0..wn), then read rn bytes. w[0] is the register. */
static void bus_start(int wn, int rn) {
  b.wn = (uint8_t)wn; b.rn = (uint8_t)rn;
  b.wi = b.ri = 0;
  b.reading = b.err = b.done = 0;
  b.state = B_START; b.ph = 0;
  b.t_next = ccount() + HALF_BIT;
}

static void tx_load(uint8_t v) { b.cur = v; b.bit = 0; b.ph = 0; b.state = B_TXBIT; }

static void bus_step(void) {
  if (b.state == B_IDLE) return;
  uint32_t now = ccount();
  if ((int32_t)(now - b.t_next) < 0) return;
  b.t_next = now + HALF_BIT;
  switch (b.state) {
    case B_START:
      if (b.ph == 0) { i2c_sda(0); b.ph = 1; }
      else { i2c_scl(0); tx_load(ADDR << 1); }
      break;
    case B_TXBIT:
      if (b.ph == 0) { i2c_sda(b.cur >> 7); b.ph = 1; }
      else if (b.ph == 1) { i2c_scl(1); b.ph = 2; }
      else {
        i2c_scl(0); b.cur = (uint8_t)(b.cur << 1); b.ph = 0;
        if (++b.bit == 8) b.state = B_TXACK;
      }
      break;
    case B_TXACK:
      if (b.ph == 0) { i2c_sda(1); b.ph = 1; }
      else if (b.ph == 1) { i2c_scl(1); b.ph = 2; }
      else {
        int nack = i2c_sda_in();
        i2c_scl(0); b.ph = 0;
        if (nack) { b.err = 1; b.state = B_STOP; }
        else if (b.reading) { b.state = B_RXBIT; b.bit = 0; b.cur = 0; }
        else if (b.wi < b.wn) tx_load(b.w[b.wi++]);
        else if (b.rn) b.state = B_RSTART;
        else b.state = B_STOP;
      }
      break;
    case B_RSTART:
      if (b.ph == 0) { i2c_sda(1); b.ph = 1; }
      else if (b.ph == 1) { i2c_scl(1); b.ph = 2; }
      else if (b.ph == 2) { i2c_sda(0); b.ph = 3; }
      else { i2c_scl(0); b.reading = 1; tx_load((ADDR << 1) | 1); }
      break;
    case B_RXBIT:
      if (b.ph == 0) { i2c_sda(1); b.ph = 1; }
      else if (b.ph == 1) { i2c_scl(1); b.ph = 2; }
      else {
        b.cur = (uint8_t)((b.cur << 1) | i2c_sda_in());
        i2c_scl(0); b.ph = 1;
        if (++b.bit == 8) { b.r[b.ri++] = b.cur; b.state = B_RXACK; b.ph = 0; }
      }
      break;
    case B_RXACK:
      if (b.ph == 0) { i2c_sda(b.ri < b.rn ? 0 : 1); b.ph = 1; }
      else if (b.ph == 1) { i2c_scl(1); b.ph = 2; }
      else {
        i2c_scl(0); b.ph = 0;
        if (b.ri < b.rn) { b.state = B_RXBIT; b.bit = 0; b.cur = 0; }
        else b.state = B_STOP;
      }
      break;
    default: /* B_STOP */
      if (b.ph == 0) { i2c_sda(0); b.ph = 1; }
      else if (b.ph == 1) { i2c_scl(1); b.ph = 2; }
      else { i2c_sda(1); b.state = B_IDLE; b.done = 1; }
      break;
  }
}

/* --- the clock chip ------------------------------------------------------- */

enum { J_NONE, J_RD_CS, J_WR_CTL, J_WR_ST, J_TEMP, J_TIME_RD, J_TIME_WR };
static struct rtc_stats st;
static uint8_t job, want_cs, want_temp, want_time_rd, want_time_wr, clear_osf;
static uint8_t ctl, status, osf, wrote_once;
static uint32_t secs, temp_age, since_write, job_sec;

static uint8_t bcd2bin(uint8_t v) { return (uint8_t)((v >> 4) * 10 + (v & 0x0F)); }
static uint8_t bin2bcd(int v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }

void rtc_init(void) {
  i2c_pins_init();
  want_cs = 1;
  temp_age = 1000;
}

const struct rtc_stats* rtc_get_stats(void) { return &st; }

static void start(uint8_t j, uint8_t reg, int wn, int rn) {
  job = j;
  b.w[0] = reg;
  bus_start(1 + wn, rn);
}

static void finish(void) {
  uint8_t j = job;
  job = J_NONE;
  if (b.err) {
    st.errors++;
    if (j == J_RD_CS) st.present = 0;
    return;
  }
  switch (j) {
    case J_RD_CS:
      ctl = b.r[0]; status = b.r[1];
      osf = (status & 0x80) != 0;
      st.present = 1;
      if (ctl & 0x80) { /* keep the oscillator running on battery */
        b.w[1] = ctl & 0x7F;
        start(J_WR_CTL, 0x0E, 1, 0);
        break;
      }
      /* fall through */
    case J_WR_CTL: {
      uint8_t want = (uint8_t)(status | 0x08); /* 32 kHz output on */
      if (clear_osf) want &= 0x7F;
      if (want != status) {
        b.w[1] = want;
        status = want;
        start(J_WR_ST, 0x0F, 1, 0);
      }
      break;
    }
    case J_WR_ST:
      if (clear_osf) { clear_osf = 0; osf = 0; }
      break;
    case J_TEMP:
      st.temp_q4 = (int16_t)((int8_t)b.r[0] * 4 + (b.r[1] >> 6));
      temp_age = 0;
      break;
    case J_TIME_RD: {
      int sec = bcd2bin(b.r[0] & 0x7F), min = bcd2bin(b.r[1] & 0x7F);
      int hour = (b.r[2] & 0x40)
                     ? bcd2bin(b.r[2] & 0x1F) % 12 + ((b.r[2] & 0x20) ? 12 : 0)
                     : bcd2bin(b.r[2] & 0x3F);
      int date = bcd2bin(b.r[4] & 0x3F), month = bcd2bin(b.r[5] & 0x1F);
      int year = 2000 + bcd2bin(b.r[6]) + ((b.r[5] & 0x80) ? 100 : 0);
      int ok = !osf && month >= 1 && month <= 12 && date >= 1 && date <= 31;
      if (ok)
        st.offset_s = (int32_t)(civil_to_ntp(year, month, date, hour, min, sec) - job_sec);
      /* set it when it was never set this boot, is off, or once a day */
      if (!ok || st.offset_s != 0 || !wrote_once || since_write >= 86400)
        want_time_wr = 1;
      break;
    }
    case J_TIME_WR:
      wrote_once = 1;
      since_write = 0;
      st.offset_s = 0;
      st.writes++;
      clear_osf = 1;
      want_cs = 1;
      break;
    default:
      break;
  }
}

void rtc_step(void) {
  bus_step();
  if (job != J_NONE) {
    if (b.done) { b.done = 0; finish(); }
    return;
  }
  if (b.state != B_IDLE) return;
  if (want_cs) { want_cs = 0; start(J_RD_CS, 0x0E, 0, 2); }
  else if (want_temp && st.present) { want_temp = 0; start(J_TEMP, 0x11, 0, 2); }
}

void rtc_second(void) {
  secs++;
  since_write++;
  if (temp_age < 100000) temp_age++;
  st.temp_fresh = st.present && temp_age < 5;
  /* the chip retunes itself when this changes, so follow it closely */
  if (st.present) want_temp = 1;
  else if (secs % 10 == 0) want_cs = 1;
  if (secs % 60 == 30) want_time_rd = 1;
}

void rtc_mid(uint32_t sec) {
  if (!want_time_rd || !st.present || job != J_NONE || b.state != B_IDLE) return;
  want_time_rd = 0;
  job_sec = sec;
  start(J_TIME_RD, 0x00, 0, 7);
}

void rtc_pps(uint32_t sec) {
  if (!want_time_wr || !st.present || job != J_NONE || b.state != B_IDLE) return;
  want_time_wr = 0;
  int y, mo, d, h, mi, s, wd;
  ntp_to_civil(sec, &y, &mo, &d, &h, &mi, &s, &wd);
  b.w[1] = bin2bcd(s);
  b.w[2] = bin2bcd(mi);
  b.w[3] = bin2bcd(h); /* 24-hour mode */
  b.w[4] = (uint8_t)(wd + 1);
  b.w[5] = bin2bcd(d);
  b.w[6] = (uint8_t)(bin2bcd(mo) | (y >= 2100 ? 0x80 : 0));
  b.w[7] = bin2bcd(y % 100);
  start(J_TIME_WR, 0x00, 7, 0);
}
