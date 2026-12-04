// SPDX-License-Identifier: Unlicense
// NTP client that measures other servers against this clock: one exchange a
// second for each, basic or interleaved (RFC 9769). Pure.
#pragma once
#include <stdint.h>

enum {
  NTPC_OK,
  NTPC_TIMEOUT,   /* no reply before the next request */
  NTPC_NO_STAMP,  /* one of our own two stamps is missing */
  NTPC_REJECTED,  /* the four times contradict each other */
  NTPC_UNSYNC,    /* the server says its clock is not set */
  NTPC_NO_CHAIN,  /* interleaved reply with no exchange before it */
  NTPC_SKIPPED    /* no request was sent in this slot */
};
enum { NTPC_BASIC, NTPC_INTERLEAVED };

struct ntpc_sample {
  uint32_t seq; /* 0: empty */
  uint8_t status, mode, stratum, leap;
  int8_t precision;
  int64_t offset_ns, delay_ns;
  uint32_t root_delay, root_disp, refid;
};

#define NTPC_RING 6
struct ntpc {
  uint32_t seq, rng;
  int pending, have_t1, chain;
  uint8_t xmt[8], rxc[8], origin[8];
  uint64_t t1;                 /* this exchange */
  uint64_t c_t1, c_t4, c_rx;   /* the one before: ours, ours, the server's receive */
  uint32_t sent, ok;
  struct ntpc_sample ring[NTPC_RING];
};

/* Times are NTP seconds in the high word and fraction in the low word. */
void ntpc_init(struct ntpc* c, uint32_t seed);
/* Opens the next slot and fills a request. An exchange still open is closed as a timeout. */
void ntpc_request(struct ntpc* c, uint8_t req[48]);
/* The request left at t1; ok 0: it did not leave, or has no stamp. */
void ntpc_sent(struct ntpc* c, int ok, uint64_t t1);
/* A datagram from the server arrived at t4 (ok 0: no stamp). 1 if it answered the open request. */
int ntpc_reply(struct ntpc* c, const uint8_t* rsp, int len, int ok, uint64_t t4);
/* A slot in which nothing was asked. */
void ntpc_skip(struct ntpc* c);
/* The ring as lines of "n seq status mode offset_ns delay_ns stratum leap precision
 * root_delay root_disp refid", oldest first. */
struct ob;
void ntpc_text(const struct ntpc* c, int n, struct ob* o);
