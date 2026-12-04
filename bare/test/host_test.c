// SPDX-License-Identifier: Unlicense
// Host test for the parts with no hardware in them: cc -I.. host_test.c ../clock.c ../proto.c ../nmea.c -lm
#include "clock.h"
#include "config.h"
#include "nmea.h"
#include "proto.h"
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
    clk_pulse(cap, 1, sec0 + k);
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
    if (k != 10) clk_pulse(cap, 1, sec);
    cap += rate; sec++;
  }
  assert(clk_valid() && clk_last_sec() == sec - 1);
  /* a spurious edge mid-second is ignored */
  clk_pulse(cap - rate / 2, 0, 0);
  clk_pulse(cap, 1, sec);
  assert(clk_last_sec() == sec);
  /* a pulse 10 us out is rejected, the next good one accepted */
  cap += rate; sec++;
  clk_pulse(cap + 800, 1, sec);
  assert(clk_last_sec() == sec - 1);
  cap += rate; sec++;
  clk_pulse(cap, 1, sec);
  assert(clk_last_sec() == sec);
  /* one wrong sentence does not move the count; three do */
  cap += rate; sec++;
  clk_pulse(cap, 1, sec + 7);
  assert(clk_last_sec() == sec);
  for (int k = 0; k < 3; k++) { cap += rate; sec++; clk_pulse(cap, 1, sec + 5); }
  assert(clk_get_stats()->count == 1);
  for (int k = 0; k < 10; k++) { cap += rate; sec++; clk_pulse(cap, 1, sec + 5); }
  assert(clk_valid() && clk_last_sec() == sec + 5);
  /* no sentences at all: nothing is served */
  clk_init();
  for (int k = 0; k < 20; k++) { clk_pulse(cap, 0, 0); cap += rate; }
  assert(!clk_valid());
  /* the tick counter wrapping mid-fit changes nothing */
  clk_init();
  cap = 0xFFFFFFFFu - 5 * rate;
  for (int k = 0; k < 20; k++) { clk_pulse(cap, 1, sec + k); cap += rate; }
  uint32_t s, f;
  assert(clk_ntp(cap - rate + rate / 2, 0, &s, &f));
  assert(s == sec + 19 && f > 0x7FFFF000u && f < 0x80001000u);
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
  assert(ntp_reply(rsp, req, p, 1, 1000, 0x1111, 999) == 0);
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
  assert(ntp_reply(rsp2, req2, p, 1, 1001, 0x4444, 1000) == 1);
  assert(memcmp(rsp2 + 24, req2 + 32, 8) == 0);
  uint8_t want[8];
  put32(want, 1000); put32(want + 4, 0x3333);
  assert(memcmp(rsp2 + 40, want, 8) == 0);
  /* a stale origin falls back to basic */
  req2[24] ^= 1;
  assert(ntp_reply(rsp2, req2, p, 1, 1001, 0x4444, 1000) == 0);
  /* unlocked: alarm bits, never interleaved */
  req2[24] ^= 1;
  assert(ntp_reply(rsp2, req2, p, 0, 0, 0, 0) == 0 && (rsp2[0] >> 6) == 3);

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

int main(void) {
  setvbuf(stdout, NULL, _IONBF, 0);
  test_math();
  test_clock();
  test_nmea();
  test_proto();
  puts("host tests passed");
  return 0;
}
