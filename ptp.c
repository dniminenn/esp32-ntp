// SPDX-License-Identifier: Unlicense
#include "ptp.h"
#include <string.h>

enum { SYNC = 0x0, DELAY_REQ = 0x1, FOLLOW_UP = 0x8, DELAY_RESP = 0x9, ANNOUNCE = 0xB };

#define FLAG0_TWO_STEP 0x02
#define FLAG0_UNICAST 0x04
#define FLAG1_UTC_VALID 0x04
#define FLAG1_PTP_TIMESCALE 0x08
#define FLAG1_TIME_TRACEABLE 0x10
#define FLAG1_FREQ_TRACEABLE 0x20

const uint8_t ptp_group_ip[4] = {224, 0, 1, 129};
const uint8_t ptp_group_mac[6] = {0x01, 0x00, 0x5E, 0x00, 0x01, 0x81};

static void put16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }

void ptp_from_ntp(uint32_t sec, uint32_t frac, int utc_offset, struct ptp_time* t) {
  /* NTP era 0 ends in 2036; small seconds belong to era 1 */
  uint64_t s = sec < 0x80000000u ? (uint64_t)sec + 0x100000000ull : sec;
  uint64_t n = (uint64_t)frac * 1000000000u;
  t->sec = s - 2208988800u + (uint64_t)(int64_t)utc_offset;
  t->ns = (uint32_t)(n >> 32);
  t->sub = (uint16_t)((uint32_t)n >> 16);
}

void ptp_port_init(struct ptp_port* p, const uint8_t mac[6], uint8_t domain) {
  /* the EUI-64 of the MAC address, port 1 */
  memcpy(p->id, mac, 3);
  p->id[3] = 0xFF;
  p->id[4] = 0xFE;
  memcpy(p->id + 5, mac + 3, 3);
  p->id[8] = 0;
  p->id[9] = 1;
  p->domain = domain;
}

uint8_t ptp_accuracy(int64_t err_ns) {
  /* 0x20 is 25 ns; each code after it is the next of 25, 100, 250 per decade */
  static const int64_t lim[] = {25, 100, 250, 1000, 2500, 10000, 25000, 100000, 250000,
                                1000000, 2500000, 10000000, 25000000, 100000000,
                                250000000, 1000000000, 10000000000};
  for (unsigned i = 0; i < sizeof lim / sizeof lim[0]; i++)
    if (err_ns <= lim[i]) return (uint8_t)(0x20 + i);
  return 0x31;
}

/* The 34-byte header every message starts with. */
static void header(uint8_t* m, int type, int len, const struct ptp_port* p, uint16_t seq,
                   int control, int log_interval) {
  memset(m, 0, (size_t)len);
  m[0] = (uint8_t)type;
  m[1] = 2; /* PTP version */
  put16(m + 2, (uint16_t)len);
  m[4] = p->domain;
  memcpy(m + 20, p->id, 10);
  put16(m + 30, seq);
  m[32] = (uint8_t)control;
  m[33] = (uint8_t)log_interval;
}

static void put_time(uint8_t* m, const struct ptp_time* t) {
  put16(m, (uint16_t)(t->sec >> 32));
  put16(m + 2, (uint16_t)(t->sec >> 16));
  put16(m + 4, (uint16_t)t->sec);
  put16(m + 6, (uint16_t)(t->ns >> 16));
  put16(m + 8, (uint16_t)t->ns);
}

int ptp_sync(uint8_t* out, const struct ptp_port* p, uint16_t seq) {
  /* the time follows in the Follow_Up */
  header(out, SYNC, PTP_MSG_LEN, p, seq, 0, 0);
  out[6] = FLAG0_TWO_STEP;
  return PTP_MSG_LEN;
}

int ptp_follow_up(uint8_t* out, const struct ptp_port* p, uint16_t seq,
                  const struct ptp_time* t) {
  header(out, FOLLOW_UP, PTP_MSG_LEN, p, seq, 2, 0);
  put16(out + 14, t->sub); /* correction, in 2^-16 ns */
  put_time(out + 34, t);
  return PTP_MSG_LEN;
}

int ptp_announce(uint8_t* out, const struct ptp_port* p, uint16_t seq,
                 const struct ptp_quality* q) {
  header(out, ANNOUNCE, PTP_ANNOUNCE_LEN, p, seq, 5, 1);
  out[7] = FLAG1_PTP_TIMESCALE | FLAG1_UTC_VALID |
           (q->traceable ? FLAG1_TIME_TRACEABLE | FLAG1_FREQ_TRACEABLE : 0);
  put16(out + 44, (uint16_t)q->utc_offset);
  out[47] = 128; /* priority 1 */
  out[48] = q->clock_class;
  out[49] = q->accuracy;
  put16(out + 50, 0xFFFF); /* variance not known */
  out[52] = 128;           /* priority 2 */
  memcpy(out + 53, p->id, 8);
  out[63] = q->time_source;
  return PTP_ANNOUNCE_LEN;
}

int ptp_delay_req_ok(const uint8_t* req, int len, const struct ptp_port* p) {
  if (len < PTP_MSG_LEN) return 0;
  if ((req[0] & 0x0F) != DELAY_REQ || (req[1] & 0x0F) != 2) return 0;
  return req[4] == p->domain;
}

int ptp_delay_resp(uint8_t* out, const struct ptp_port* p, const uint8_t* req,
                   const struct ptp_time* t, int unicast) {
  header(out, DELAY_RESP, PTP_DELAY_RESP_LEN, p, (uint16_t)((req[30] << 8) | req[31]), 3, 0);
  if (unicast) out[6] = FLAG0_UNICAST;
  memcpy(out + 8, req + 8, 8); /* its correction comes back with it */
  put_time(out + 34, t);
  memcpy(out + 44, req + 20, 10);
  return PTP_DELAY_RESP_LEN;
}
