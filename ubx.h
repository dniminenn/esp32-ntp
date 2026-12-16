// SPDX-License-Identifier: Unlicense
// u-blox binary protocol, beside NMEA on the same line: how far off the edge
// of each pulse is, which the receiver knows and says if asked. Pure, but for
// gps_putc.
#pragma once
#include <stdint.h>

struct ubx_stats {
  uint32_t tp_n;       /* UBX-TIM-TP messages: one for each pulse to come */
  uint32_t paired;     /* pulses that had theirs */
  uint32_t unpaired;   /* pulses that did not, taken as they came */
  uint32_t bad;        /* frames with a wrong length or checksum */
  int32_t err_ps;      /* the last error used */
  uint8_t ack;         /* the request for TIM-TP: 0 no answer, 1 accepted, 2 refused */
  char version[64];    /* the receiver's software and hardware, empty until it answers */
};

/* Takes one received byte. Returns 1 if it belongs to a binary frame, and so
 * is not NMEA. */
int ubx_feed(uint8_t c);
/* Once a second: asks for the messages, and again whenever they stop. */
void ubx_second(void);
/* Picoseconds from the edge of the pulse that began NTP second `sec` to the
 * second itself. Returns 0 if the receiver did not say. */
int ubx_pulse_err(uint32_t sec, int32_t* ps);
const struct ubx_stats* ubx_get_stats(void);
