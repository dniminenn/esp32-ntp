// SPDX-License-Identifier: Unlicense
// Keeps the learned TCXO table across restarts, in two flash sectors written
// in turn so that a write cut short leaves the previous copy intact.
#pragma once
#include <stdint.h>

#define STORE_ADDR 0x1FE000u /* the last two sectors of the app partition */
#define STORE_MAGIC 0x314C4254u /* "TBL1" */
#define STORE_PERIOD_S 3600
#define STORE_MIN_NEW 300 /* learning samples since the last save */

struct store_stats {
  uint8_t ready;  /* flash usable */
  uint8_t loaded; /* a saved table was restored at start */
  uint8_t busy;
  uint32_t seq, saves, errors;
};

void store_init(void);
/* Every pass of the main loop: at most one short flash transaction. */
void store_step(uint32_t now_tick);
/* Once a second. */
void store_second(void);
/* Save now if anything was learned since the last save. */
void store_request(void);
const struct store_stats* store_get_stats(void);
uint32_t store_crc32(const uint8_t* p, uint32_t n);
