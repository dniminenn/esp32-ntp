// SPDX-License-Identifier: Unlicense
#include "ntpc.h"
#include "lib.h"
#include <string.h>

#define MAX_DELAY_NS 100000000 /* a longer round trip is not a measurement */

static uint64_t get64(const uint8_t* p) {
  uint64_t v = 0;
  for (int i = 0; i < 8; i++) v = v << 8 | p[i];
  return v;
}

static uint32_t get32(const uint8_t* p) {
  return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

static uint32_t rnd(struct ntpc* c) {
  uint32_t x = c->rng;
  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  return c->rng = x;
}

/* A difference of two times in nanoseconds. */
static int64_t ns_of(int64_t d) {
  int64_t s = d >> 32;
  uint64_t f = (uint32_t)d;
  return s * 1000000000 + (int64_t)(f * 1000000000u >> 32);
}

static struct ntpc_sample* slot(struct ntpc* c) {
  struct ntpc_sample* s = &c->ring[c->seq % NTPC_RING];
  *s = (struct ntpc_sample){0};
  s->seq = c->seq;
  return s;
}

static void fail(struct ntpc* c, int status) {
  slot(c)->status = (uint8_t)status;
  c->pending = 0;
  c->chain = 0;
}

void ntpc_init(struct ntpc* c, uint32_t seed) {
  *c = (struct ntpc){0};
  c->rng = seed ? seed : 1;
}

void ntpc_request(struct ntpc* c, uint8_t req[48]) {
  if (c->pending) fail(c, NTPC_TIMEOUT);
  c->seq++;
  c->sent++;
  for (int i = 0; i < 8; i += 4) {
    uint32_t a = rnd(c), b = rnd(c);
    for (int k = 0; k < 4; k++) {
      c->xmt[i + k] = (uint8_t)(a >> 8 * k);
      c->rxc[i + k] = (uint8_t)(b >> 8 * k);
    }
  }
  /* the server tells the two apart by which one it echoes */
  if (memcmp(c->xmt, c->rxc, 8) == 0) c->rxc[7] ^= 1;
  memset(req, 0, 48);
  req[0] = 4 << 3 | 3;
  req[3] = 0x20;
  if (c->chain) memcpy(req + 24, c->origin, 8);
  memcpy(req + 32, c->rxc, 8);
  memcpy(req + 40, c->xmt, 8);
  c->pending = 1;
  c->have_t1 = 0;
}

void ntpc_sent(struct ntpc* c, int ok, uint64_t t1) {
  if (!c->pending) return;
  if (!ok) { fail(c, NTPC_NO_STAMP); return; }
  c->t1 = t1;
  c->have_t1 = 1;
}

void ntpc_skip(struct ntpc* c) {
  if (c->pending) fail(c, NTPC_TIMEOUT);
  c->seq++;
  fail(c, NTPC_SKIPPED);
}

int ntpc_reply(struct ntpc* c, const uint8_t* rsp, int len, int ok, uint64_t t4) {
  if (!c->pending || len < 48 || (rsp[0] & 7) != 4) return 0;
  int mode;
  if (memcmp(rsp + 24, c->xmt, 8) == 0) mode = NTPC_BASIC;
  else if (memcmp(rsp + 24, c->rxc, 8) == 0) mode = NTPC_INTERLEAVED;
  else return 0;
  if (!ok || !c->have_t1) { fail(c, NTPC_NO_STAMP); return 1; }
  struct ntpc_sample* s = slot(c);
  c->pending = 0;
  s->mode = (uint8_t)mode;
  s->leap = rsp[0] >> 6;
  s->stratum = rsp[1];
  s->precision = (int8_t)rsp[3];
  s->root_delay = get32(rsp + 4);
  s->root_disp = get32(rsp + 8);
  s->refid = get32(rsp + 12);
  uint64_t srv_rx = get64(rsp + 32);
  uint64_t t1 = c->t1, t2 = srv_rx, t3 = get64(rsp + 40), t4s = t4;
  int had = c->chain;
  /* an interleaved reply carries the transmit time of the reply before it */
  if (mode == NTPC_INTERLEAVED) {
    t1 = c->c_t1;
    t2 = c->c_rx;
    t4s = c->c_t4;
  }
  /* what the next exchange is scored against, whatever this one is worth */
  c->chain = 1;
  c->c_t1 = c->t1;
  c->c_t4 = t4;
  c->c_rx = srv_rx;
  memcpy(c->origin, rsp + 32, 8);
  if (mode == NTPC_INTERLEAVED && !had) { s->status = NTPC_NO_CHAIN; return 1; }
  if (s->leap == 3 || s->stratum == 0 || s->stratum >= 16) { s->status = NTPC_UNSYNC; return 1; }
  int64_t out = (int64_t)(t2 - t1), back = (int64_t)(t3 - t4s);
  int64_t delay = ns_of(out - back);
  if ((int64_t)(t3 - t2) < 0 || delay < 0 || delay > MAX_DELAY_NS) { s->status = NTPC_REJECTED; return 1; }
  s->offset_ns = ns_of((out + back) / 2);
  s->delay_ns = delay;
  s->status = NTPC_OK;
  c->ok++;
  return 1;
}

void ntpc_text(const struct ntpc* c, int n, struct ob* o) {
  for (uint32_t q = c->seq >= NTPC_RING ? c->seq - NTPC_RING + 1 : 1; q <= c->seq; q++) {
    const struct ntpc_sample* s = &c->ring[q % NTPC_RING];
    /* the newest slot is still open until its reply or the next request */
    if (s->seq != q) continue;
    const int64_t v[] = {n, s->seq, s->status, s->mode, s->offset_ns, s->delay_ns, s->stratum,
                         s->leap, s->precision, s->root_delay, s->root_disp, s->refid};
    for (unsigned i = 0; i < sizeof v / sizeof v[0]; i++) {
      ob_d(o, v[i]);
      ob_s(o, i + 1 < sizeof v / sizeof v[0] ? " " : "\n");
    }
  }
}
