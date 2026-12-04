// SPDX-License-Identifier: Unlicense
#pragma once
#include <stdint.h>

/* Feed one received character. Returns 1 when a valid RMC sentence with a fix
 * has just ended; *ntp_sec is then the second it names (NTP era seconds). */
int nmea_feed(char c, uint32_t* ntp_sec);

/* Calendar conversions, UTC, on NTP-era seconds. wd: 0 is Sunday. */
uint32_t civil_to_ntp(int y, int mo, int d, int h, int mi, int s);
void ntp_to_civil(uint32_t ntp, int* y, int* mo, int* d, int* h, int* mi,
                  int* s, int* wd);
