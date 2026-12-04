// SPDX-License-Identifier: Unlicense
// Build-time settings. There is no settings store in this firmware.
#pragma once

#define CFG_IP {192, 168, 1, 123}
#define CFG_MAC {0x02, 0x00, 0x00, 0x00, 0x00, 0x01}

/* wiring */
#define PIN_W5_SCLK 32
#define PIN_W5_MOSI 33
#define PIN_W5_MISO 35
#define PIN_W5_CS 25
#define PIN_W5_RST 26
#define PIN_W5_INT 34
#define PIN_PPS 19
#define PIN_GPS_RX 16
#define GPS_BAUD 9600

/* capture channels on MCPWM0 */
#define CAP_PPS 0
#define CAP_NET 1

#define TICK_HZ 80000000u /* nominal capture and CPU rate */

/* Chip latency from the wire to the interrupt edge, in nanoseconds:
 * subtracted from receive stamps and from transmit stamps respectively. */
#define CAL_RX_NS 1520
#define CAL_TX_NS 200

#define FIT_N 32          /* pulses in the clock fit */
#define HOLDOVER_S 20     /* serve this long without a pulse */
#define FIRE_LEAD 12000   /* ticks from planning a transmit to firing it */
#define FIRE_CS_AFTER 240 /* ticks from firing to releasing chip select */
#define DEBUG_PORT 9123   /* UDP: statistics and calibration, 0 to leave out */
