// SPDX-License-Identifier: Unlicense
#pragma once
#include <stdint.h>

/* Feed one received character. Returns 1 when a valid RMC sentence with a fix
 * has just ended; *ntp_sec is then the second it names (NTP era seconds). */
int nmea_feed(char c, uint32_t* ntp_sec);
