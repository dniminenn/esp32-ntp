// SPDX-License-Identifier: Unlicense
// DS3231 on a bit-banged I2C bus that never waits: every call moves the bus
// by at most one edge, so the main loop is not held up.
#pragma once
#include <stdint.h>

struct rtc_stats {
  uint8_t present;
  uint8_t temp_fresh;  /* read within the last five minutes */
  int16_t temp_q4;     /* die temperature, quarter degrees C */
  int32_t offset_s;    /* RTC minus GPS at the last comparison */
  uint32_t writes, errors;
};

void rtc_init(void);
/* Every pass of the main loop. */
void rtc_step(void);
/* Once a second. */
void rtc_second(void);
/* Just after a pulse that began NTP second `sec`, while GPS-disciplined. */
void rtc_pps(uint32_t sec);
/* Half a second after that pulse. */
void rtc_mid(uint32_t sec);
const struct rtc_stats* rtc_get_stats(void);
