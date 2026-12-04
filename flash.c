// SPDX-License-Identifier: Unlicense
#include "flash.h"
#include "reg.h"

#define F SPI1_BASE
#define APP_ADDR 0x10000u

static uint32_t win_lo[FL_WINDOWS], win_hi[FL_WINDOWS], chip_id;
static int ready;

/* One transaction: command byte, optional 24-bit address, then data out or in
 * through the data buffer. Register use follows ESP-IDF's spi_flash_ll.h. */
static void run(uint8_t cmd, int with_addr, uint32_t addr, uint32_t out_bytes, uint32_t in_bytes) {
  uint32_t user = SPI_USER_COMMAND | SPI_USER_CS_SETUP | SPI_USER_CS_HOLD;
  if (with_addr) user |= SPI_USER_ADDR;
  if (out_bytes) user |= SPI_USER_MOSI;
  if (in_bytes) user |= SPI_USER_MISO;
  SPI_CTRL(F) = 0;
  SPI_USER(F) = user;
  SPI_USER1(F) = 23u << 26;
  SPI_USER2(F) = (7u << 28) | cmd;
  SPI_ADDR(F) = addr << 8;
  SPI_MOSI_DLEN(F) = out_bytes ? out_bytes * 8 - 1 : 0;
  SPI_MISO_DLEN(F) = in_bytes ? in_bytes * 8 - 1 : 0;
  SPI_CMD(F) = SPI_CMD_USR;
  while (SPI_CMD(F)) {}
}

static uint32_t status(void) {
  run(0x05, 0, 0, 0, 1);
  return SPI_W(F, 0) & 0xFF;
}

int fl_busy(void) { return (status() & 1) != 0; }
uint32_t fl_id(void) { return chip_id; }

void fl_read(uint32_t addr, uint8_t* buf, uint32_t n) {
  while (n) {
    uint32_t k = n < FL_CHUNK ? n : FL_CHUNK;
    run(0x03, 1, addr, 0, k);
    for (uint32_t i = 0; i < k; i++) buf[i] = (uint8_t)(SPI_W(F, i / 4) >> (8 * (i % 4)));
    addr += k; buf += k; n -= k;
  }
}

static int writable(uint32_t addr, uint32_t n) {
  for (int i = 0; i < FL_WINDOWS; i++)
    if (win_hi[i] && addr >= win_lo[i] && n <= win_hi[i] - win_lo[i] && addr <= win_hi[i] - n) return 1;
  return 0;
}

void fl_window(int i, uint32_t base, uint32_t size) {
  if (i < 0 || i >= FL_WINDOWS || !ready) return;
  win_lo[i] = base;
  win_hi[i] = size ? base + size : 0;
}

void fl_erase_sector(uint32_t addr) {
  if (!writable(addr, FL_SECTOR) || addr % FL_SECTOR) return;
  run(0x06, 0, 0, 0, 0);
  run(0x20, 1, addr, 0, 0);
}

void fl_program(uint32_t addr, const uint8_t* buf, uint32_t n) {
  if (!n || n > FL_CHUNK || !writable(addr, n) || (addr & 255) + n > 256) return;
  run(0x06, 0, 0, 0, 0);
  for (uint32_t i = 0; i < n; i += 4) {
    uint32_t w = 0xFFFFFFFFu;
    for (uint32_t j = 0; j < 4 && i + j < n; j++)
      w = (w & ~(0xFFu << (8 * j))) | ((uint32_t)buf[i + j] << (8 * j));
    SPI_W(F, i / 4) = w;
  }
  run(0x02, 1, addr, n, 0);
}

int fl_init(uint32_t base, uint32_t size) {
  ready = 0;
  for (int i = 0; i < FL_WINDOWS; i++) win_lo[i] = win_hi[i] = 0;
  /* 20 MHz: slow enough for the plain read command on any part */
  SPI_SLAVE(F) = 0;
  SPI_CTRL2(F) = 1u << 4;
  SPI_CLOCK(F) = (3u << 12) | (1u << 6) | 3u;
  SPI_PIN(F) = (SPI_PIN(F) & ~7u) | 6u; /* chip select 0 */
  run(0x9F, 0, 0, 0, 3);
  chip_id = SPI_W(F, 0) & 0xFFFFFF;
  if (chip_id == 0 || chip_id == 0xFFFFFF) return 0;
  uint8_t magic[4];
  fl_read(APP_ADDR, magic, 4);
  if (magic[0] != 0xE9) return 0;
  /* busy, or block protection set: leave it alone */
  if (status() & 0x1D) return 0;
  ready = 1;
  fl_window(0, base, size);
  return 1;
}
