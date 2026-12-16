// SPDX-License-Identifier: Unlicense
// Build-time settings. There is no settings store in this firmware.
#pragma once

/* A board's own address and MAC go in config.local.h, which is not tracked. */
#if __has_include("config.local.h")
#include "config.local.h"
#endif
#ifndef CFG_IP
#define CFG_IP {192, 168, 1, 123}
#endif
#ifndef CFG_MAC
#define CFG_MAC {0x02, 0x00, 0x00, 0x00, 0x00, 0x01}
#endif
/* CFG_PROBES lists up to four NTP servers to measure against this clock, as
 * {{10, 0, 0, 2}, {10, 0, 0, 3}}. They must be on the same network. */
/* CFG_UPDATE_KEY, 64 hex digits kept in config.local.h, lets a new image be
 * sent over the network by whoever holds it. Left out, there is no such door. */
/* PTP grandmaster: the domain to announce in, or -1 for no PTP. A grandmaster
 * locked to GPS wins the election in any domain it joins. */
#ifndef CFG_PTP_DOMAIN
#define CFG_PTP_DOMAIN (-1)
#endif
#define PTP_UTC_OFFSET 37 /* TAI minus UTC, seconds: one more at each leap second */

/* wiring */
#define PIN_W5_SCLK 32
#define PIN_W5_MOSI 33
#define PIN_W5_MISO 35
#define PIN_W5_CS 25
#define PIN_W5_RST 26
#define PIN_W5_INT 34
#define PIN_PPS 19
#define PIN_GPS_RX 16 /* the receiver's TX */
#define PIN_GPS_TX 17 /* the receiver's RX */
#define PIN_DISP_CS 5
#define PIN_DISP_SCLK 18
#define PIN_DISP_MOSI 23
#define PIN_RTC_SDA 21
#define PIN_RTC_SCL 22
#define PIN_RTC_32K 27
#define GPS_BAUD 9600

/* capture channels on MCPWM0 */
#define CAP_PPS 0
#define CAP_NET 1
#define CAP_TCXO 2

#define TICK_HZ 80000000u /* nominal capture and CPU rate */

/* Chip latency from the wire to the interrupt edge, in nanoseconds:
 * subtracted from receive stamps and from transmit stamps respectively. */
#define CAL_RX_NS 1520
#define CAL_TX_NS 200

#define FIT_N 32          /* pulses in the clock fit */
#define CLK_BEND_MIN 16   /* pulses before the fit may bend: fewer and noise bends it */
#define FIRE_LEAD 12000   /* ticks from planning a transmit to firing it */
#define FIRE_CS_AFTER 240 /* ticks from firing to releasing chip select */
/* Wall clock: Atlantic time, daylight time from the second Sunday of March
 * to the first Sunday of November, changing at 02:00 local. */
#define CFG_DISPLAY 1
#define TZ_STD_MIN (-240)
#define TZ_HAS_DST 1
#define TZ_DST_MIN (-180)
#define TZ_DST_START_MONTH 3
#define TZ_DST_START_WEEK 2
#define TZ_DST_END_MONTH 11
#define TZ_DST_END_WEEK 1
#define TZ_DST_HOUR 2

#define DEBUG_PORT 9123   /* UDP: statistics, 0 to leave out */
#ifndef DEBUG_CMDS
#define DEBUG_CMDS 0      /* 1 adds commands that change the running clock */
#endif
