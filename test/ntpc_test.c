// SPDX-License-Identifier: Unlicense
// The NTP client against this firmware's own server code, both modes.
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "lib.h"
#include "ntpc.h"
#include "proto.h"

#define BASE 3900000000ull
static const uint8_t client_ip[4] = {10, 0, 0, 1};

static uint64_t t64(int64_t ns) {
  uint64_t s = BASE + (uint64_t)(ns / 1000000000), r = (uint64_t)(ns % 1000000000);
  return s << 32 | ((r << 32) / 1000000000u);
}

/* One exchange: the server's clock is `off` ns ahead; the reply is dropped when lost. */
static int64_t now_ns = 1000000000;
static int exchange(struct ntpc* c, int64_t off, int64_t d1, int64_t d2, int locked, int lost, int stamped) {
  uint8_t req[48], rsp[48];
  struct ntp_peer* p = ntp_peer_for(client_ip);
  now_ns += 1000000000;
  ntpc_request(c, req);
  int64_t t1 = now_ns, t2 = t1 + d1, t3 = t2 + 300000, t4 = t3 + d2;
  ntpc_sent(c, stamped, t64(t1));
  if (!stamped) return 0;
  assert(ntp_request_ok(req, 48));
  uint64_t s2 = t64(t2 + off), s3 = t64(t3 + off);
  int il = ntp_reply(rsp, req, p, locked, (uint32_t)(s2 >> 32), (uint32_t)s2, (uint32_t)(s2 >> 32), 1);
  if (!il) {
    put32(rsp + 40, (uint32_t)(s3 >> 32));
    put32(rsp + 44, (uint32_t)s3);
  }
  if (locked) ntp_sent(p, rsp, (uint32_t)(s3 >> 32), (uint32_t)s3);
  if (lost) return il;
  assert(ntpc_reply(c, rsp, 48, 1, t64(t4)) == 1);
  return il;
}

static const struct ntpc_sample* last(const struct ntpc* c) { return &c->ring[c->seq % NTPC_RING]; }

static int near(int64_t a, int64_t b) { return llabs(a - b) <= 2; }

int main(void) {
  struct ntpc c;
  ntpc_init(&c, 12345);
  /* the first is basic, the rest interleaved, each scoring the exchange before it */
  assert(exchange(&c, 700, 9000, 8000, 1, 0, 1) == 0);
  assert(last(&c)->status == NTPC_OK && last(&c)->mode == NTPC_BASIC && last(&c)->seq == 1);
  assert(near(last(&c)->offset_ns, 700 + 500) && near(last(&c)->delay_ns, 17000));
  assert(last(&c)->stratum == 1 && last(&c)->leap == 0);
  assert(exchange(&c, 700, 20000, 20000, 1, 0, 1) == 1);
  assert(last(&c)->status == NTPC_OK && last(&c)->mode == NTPC_INTERLEAVED && last(&c)->seq == 2);
  assert(near(last(&c)->offset_ns, 700 + 500) && near(last(&c)->delay_ns, 17000));
  assert(exchange(&c, -250, 9000, 9000, 1, 0, 1) == 1);
  assert(near(last(&c)->offset_ns, 700) && near(last(&c)->delay_ns, 40000));
  assert(exchange(&c, -250, 9000, 9000, 1, 0, 1) == 1);
  assert(near(last(&c)->offset_ns, -250) && near(last(&c)->delay_ns, 18000));
  assert(c.ok == 4 && c.sent == 4);

  /* a lost reply is a timeout at the next request, and the chain starts again in basic mode */
  exchange(&c, -250, 9000, 9000, 1, 1, 1);
  assert(c.seq == 5 && last(&c)->seq != 5);
  assert(exchange(&c, -250, 9000, 9000, 1, 0, 1) == 0);
  assert(c.ring[5 % NTPC_RING].seq == 5 && c.ring[5 % NTPC_RING].status == NTPC_TIMEOUT);
  assert(last(&c)->seq == 6 && last(&c)->status == NTPC_OK && last(&c)->mode == NTPC_BASIC);

  /* a reply to an older request, a short one and a request are not answers */
  uint8_t req[48], old[48];
  ntpc_request(&c, req);
  memset(old, 0, 48);
  old[0] = 0x24;
  assert(ntpc_reply(&c, old, 48, 1, t64(now_ns)) == 0);
  memcpy(old + 24, req + 40, 8);
  assert(ntpc_reply(&c, old, 47, 1, t64(now_ns)) == 0);
  old[0] = 0x23;
  assert(ntpc_reply(&c, old, 48, 1, t64(now_ns)) == 0);
  /* our stamp of the request is missing */
  ntpc_sent(&c, 0, 0);
  assert(last(&c)->seq == 7 && last(&c)->status == NTPC_NO_STAMP);
  old[0] = 0x24;
  assert(ntpc_reply(&c, old, 48, 1, t64(now_ns)) == 0);

  /* a server that is not set */
  exchange(&c, 0, 9000, 9000, 0, 0, 1);
  assert(last(&c)->seq == 8 && last(&c)->status == NTPC_UNSYNC);
  /* times that contradict each other: the reply arrives before the request left */
  exchange(&c, 0, 9000, -40000, 1, 0, 1);
  assert(last(&c)->status == NTPC_REJECTED);
  /* a slot with nothing asked */
  ntpc_skip(&c);
  assert(last(&c)->seq == 10 && last(&c)->status == NTPC_SKIPPED);
  /* far apart: whole seconds survive */
  exchange(&c, 37000000000ll, 9000, 9000, 1, 0, 1);
  assert(last(&c)->status == NTPC_OK && near(last(&c)->offset_ns, 37000000000ll));
  exchange(&c, -5000000000ll, 9000, 9000, 1, 0, 1);

  char buf[1024];
  struct ob o = {buf, buf + sizeof buf};
  ntpc_text(&c, 2, &o);
  *o.p = 0;
  int lines = 0;
  for (char* q = buf; *q; q++) lines += *q == '\n';
  assert(lines == NTPC_RING);
  long long n, seq, st, mode, offv;
  char* lastline = buf;
  for (char* q = buf; *q; q++)
    if (*q == '\n' && q[1]) lastline = q + 1;
  assert(sscanf(lastline, "%lld %lld %lld %lld %lld", &n, &seq, &st, &mode, &offv) == 5);
  assert(n == 2 && seq == 12 && st == NTPC_OK && mode == NTPC_INTERLEAVED && near(offv, 37000000000ll));
  printf("ntpc tests passed\n");
  return 0;
}
