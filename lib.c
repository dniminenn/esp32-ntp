// SPDX-License-Identifier: Unlicense
// The few library routines the compiler and the rest of the firmware need.
#include "lib.h"

void* memcpy(void* d, const void* s, size_t n) {
  uint8_t* a = d;
  const uint8_t* b = s;
  while (n--) *a++ = *b++;
  return d;
}

void* memset(void* d, int c, size_t n) {
  uint8_t* a = d;
  while (n--) *a++ = (uint8_t)c;
  return d;
}

int memcmp(const void* x, const void* y, size_t n) {
  const uint8_t* a = x;
  const uint8_t* b = y;
  for (; n--; a++, b++)
    if (*a != *b) return *a - *b;
  return 0;
}

void ob_s(struct ob* o, const char* s) {
  while (*s && o->p < o->e) *o->p++ = *s++;
}

void ob_d(struct ob* o, int64_t v) {
  char b[21];
  int n = 0;
  uint64_t u = v < 0 ? (uint64_t)(-v) : (uint64_t)v;
  do { b[n++] = (char)('0' + (int)(u % 10)); u /= 10; } while (u);
  if (v < 0 && o->p < o->e) *o->p++ = '-';
  while (n && o->p < o->e) *o->p++ = b[--n];
}

void ob_x(struct ob* o, uint32_t v) {
  for (int i = 28; i >= 0 && o->p < o->e; i -= 4)
    *o->p++ = "0123456789abcdef"[(v >> i) & 15];
}

void ob_kv(struct ob* o, const char* k, int64_t v) {
  ob_s(o, k);
  ob_s(o, " ");
  ob_d(o, v);
  ob_s(o, "\n");
}

const char* parse_int(const char* s, const char* e, int32_t* v) {
  int neg = 0;
  int32_t x = 0;
  while (s < e && *s == ' ') s++;
  if (s < e && (*s == '-' || *s == '+')) neg = *s++ == '-';
  if (s >= e || *s < '0' || *s > '9') return 0;
  while (s < e && *s >= '0' && *s <= '9') {
    if (x > 100000000) return 0;
    x = x * 10 + (*s++ - '0');
  }
  *v = neg ? -x : x;
  return s;
}
