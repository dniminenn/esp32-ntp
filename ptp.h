// SPDX-License-Identifier: Unlicense
// PTP (IEEE 1588) grandmaster messages over UDP/IPv4: two-step, end-to-end
// delay. Pure functions.
#pragma once
#include <stdint.h>

#define PTP_EVENT_PORT 319   /* Sync, Delay_Req: the timed ones */
#define PTP_GENERAL_PORT 320 /* everything else */

#define PTP_MSG_LEN 44        /* Sync, Follow_Up, Delay_Req */
#define PTP_DELAY_RESP_LEN 54
#define PTP_ANNOUNCE_LEN 64

/* 224.0.1.129 and its Ethernet group address */
extern const uint8_t ptp_group_ip[4], ptp_group_mac[6];

struct ptp_time {
  uint64_t sec; /* TAI */
  uint32_t ns;
  uint16_t sub; /* 2^-16 ns, for the correction field */
};
/* An NTP time (UTC) on the PTP timescale; `utc_offset` is TAI minus UTC. */
void ptp_from_ntp(uint32_t sec, uint32_t frac, int utc_offset, struct ptp_time* t);

struct ptp_port {
  uint8_t id[10]; /* clock identity and port number */
  uint8_t domain;
};
void ptp_port_init(struct ptp_port* p, const uint8_t mac[6], uint8_t domain);

/* what an Announce says about the clock */
struct ptp_quality {
  uint8_t clock_class; /* 6 locked to GPS, 7 holding over */
  uint8_t accuracy;    /* from ptp_accuracy() */
  uint8_t time_source; /* 0x20 GPS, 0xA0 internal oscillator */
  uint8_t traceable;
  int16_t utc_offset;
};
/* The accuracy code for an error of at most `err_ns`. */
uint8_t ptp_accuracy(int64_t err_ns);

/* Each fills `out` and returns the message length. */
int ptp_sync(uint8_t* out, const struct ptp_port* p, uint16_t seq);
/* `t` is when that Sync left. */
int ptp_follow_up(uint8_t* out, const struct ptp_port* p, uint16_t seq,
                  const struct ptp_time* t);
int ptp_announce(uint8_t* out, const struct ptp_port* p, uint16_t seq,
                 const struct ptp_quality* q);
/* 1 if `req` is a Delay_Req in this port's domain. */
int ptp_delay_req_ok(const uint8_t* req, int len, const struct ptp_port* p);
/* `t` is when `req` arrived; `unicast` when the answer goes to its sender alone. */
int ptp_delay_resp(uint8_t* out, const struct ptp_port* p, const uint8_t* req,
                   const struct ptp_time* t, int unicast);
