// SPDX-License-Identifier: Unlicense
// SHA-256 and HMAC-SHA-256 (FIPS 180-4, RFC 2104). Pure.
#pragma once
#include <stdint.h>

struct sha256 {
  uint32_t h[8];
  uint64_t n; /* bytes taken so far */
  uint8_t buf[64];
};

void sha256_init(struct sha256* s);
void sha256_add(struct sha256* s, const uint8_t* p, uint32_t n);
void sha256_end(struct sha256* s, uint8_t out[32]);
void hmac_sha256(const uint8_t* key, uint32_t klen, const uint8_t* msg, uint32_t mlen,
                 uint8_t out[32]);
