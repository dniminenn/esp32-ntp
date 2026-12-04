// SPDX-License-Identifier: Unlicense
// The board's own SPI flash, driven directly on SPI1. Nothing here may run
// while code or data is fetched from flash; this firmware lives in RAM.
#pragma once
#include <stdint.h>

#define FL_SECTOR 4096
#define FL_CHUNK 64 /* most bytes in one program call */

/* Only [base, base + size) can ever be erased or programmed. Returns 1 when
 * the chip answers, reads back the image it booted from and is unprotected. */
int fl_init(uint32_t base, uint32_t size);
void fl_read(uint32_t addr, uint8_t* buf, uint32_t n);
int fl_busy(void);
/* Both start the operation and return; wait for !fl_busy(). */
void fl_erase_sector(uint32_t addr);
/* At most FL_CHUNK bytes, not crossing a 256-byte page. */
void fl_program(uint32_t addr, const uint8_t* buf, uint32_t n);
uint32_t fl_id(void);
