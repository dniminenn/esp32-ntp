// SPDX-License-Identifier: Unlicense
#include "nmea.h"

static char line[96];
static int n;

static int hexv(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

static int two(const char* s, int* v) {
  if (s[0] < '0' || s[0] > '9' || s[1] < '0' || s[1] > '9') return 0;
  *v = (s[0] - '0') * 10 + (s[1] - '0');
  return 1;
}

/* days since 1970-01-01, proleptic Gregorian */
static int32_t days_from_civil(int y, int m, int d) {
  y -= m <= 2;
  int era = (y >= 0 ? y : y - 399) / 400;
  int yoe = y - era * 400;
  int doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + doe - 719468;
}

/* $GPRMC / $GNRMC with status A and a good checksum. */
static int parse_rmc(const char* s, int len, uint32_t* ntp_sec) {
  if (len < 20 || s[0] != '$') return 0;
  if (!(s[3] == 'R' && s[4] == 'M' && s[5] == 'C' && s[1] == 'G' &&
        (s[2] == 'P' || s[2] == 'N')))
    return 0;
  int star = -1;
  uint8_t x = 0;
  for (int i = 1; i < len; i++) {
    if (s[i] == '*') { star = i; break; }
    x ^= (uint8_t)s[i];
  }
  if (star < 0 || star + 2 >= len) return 0;
  int h1 = hexv(s[star + 1]), h2 = hexv(s[star + 2]);
  if (h1 < 0 || h2 < 0 || x != (uint8_t)((h1 << 4) | h2)) return 0;
  const char* f[12];
  int nf = 0;
  f[nf++] = s;
  for (int i = 0; i < star && nf < 12; i++)
    if (s[i] == ',') f[nf++] = &s[i + 1];
  if (nf < 10) return 0;
  if (f[2][0] != 'A') return 0;
  /* each field must be long enough before it is read */
  if (f[2] - f[1] < 7 || f[9] + 6 > s + star) return 0;
  int hh, mi, ss, dd, mo, yy;
  if (!two(f[1], &hh) || !two(f[1] + 2, &mi) || !two(f[1] + 4, &ss)) return 0;
  if (!two(f[9], &dd) || !two(f[9] + 2, &mo) || !two(f[9] + 4, &yy)) return 0;
  if (hh > 23 || mi > 59 || ss > 60 || mo < 1 || mo > 12 || dd < 1 || dd > 31) return 0;
  int year = yy >= 70 ? 1900 + yy : 2000 + yy;
  *ntp_sec = civil_to_ntp(year, mo, dd, hh, mi, ss);
  return 1;
}

uint32_t civil_to_ntp(int y, int mo, int d, int h, int mi, int s) {
  return (uint32_t)days_from_civil(y, mo, d) * 86400u +
         (uint32_t)(h * 3600 + mi * 60 + s) + 2208988800u;
}

void ntp_to_civil(uint32_t ntp, int* y, int* mo, int* d, int* h, int* mi,
                  int* s, int* wd) {
  uint32_t u = ntp - 2208988800u;
  uint32_t days = u / 86400u, rem = u % 86400u;
  *h = (int)(rem / 3600); *mi = (int)(rem % 3600 / 60); *s = (int)(rem % 60);
  *wd = (int)((days + 4) % 7); /* 1970-01-01 was a Thursday; 0 is Sunday */
  int z = (int)days + 719468;
  int era = z / 146097;
  int doe = z - era * 146097;
  int yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  int doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  int mp = (5 * doy + 2) / 153;
  *d = doy - (153 * mp + 2) / 5 + 1;
  *mo = mp < 10 ? mp + 3 : mp - 9;
  *y = yoe + era * 400 + (*mo <= 2);
}

int nmea_feed(char c, uint32_t* ntp_sec) {
  if (c == '$') n = 0;
  if (c == '\r' || c == '\n') {
    int ok = n > 0 && parse_rmc(line, n, ntp_sec);
    n = 0;
    return ok;
  }
  if (n < (int)sizeof(line)) line[n++] = c;
  else n = 0;
  return 0;
}
