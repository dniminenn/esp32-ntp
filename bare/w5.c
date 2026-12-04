// SPDX-License-Identifier: Unlicense
// W5500 as a bare MAC: socket 0 in MACRAW, no IP address given to the chip, so
// it never transmits anything by itself.
#include "w5.h"
#include "hw.h"
#include <string.h>

static uint16_t tx_wr, rx_rd;

void w5_wr(uint16_t addr, uint8_t bsb, const uint8_t* d, int len) {
  uint8_t b[64];
  while (len > 0) {
    int n = len > 61 ? 61 : len;
    b[0] = (uint8_t)(addr >> 8); b[1] = (uint8_t)addr; b[2] = (uint8_t)(bsb | 0x04);
    memcpy(b + 3, d, (size_t)n);
    spi_xfer(b, 0, n + 3);
    addr = (uint16_t)(addr + n); d += n; len -= n;
  }
}

void w5_rd(uint16_t addr, uint8_t bsb, uint8_t* d, int len) {
  uint8_t b[64], r[64];
  memset(b, 0, sizeof b);
  while (len > 0) {
    int n = len > 61 ? 61 : len;
    b[0] = (uint8_t)(addr >> 8); b[1] = (uint8_t)addr; b[2] = bsb;
    spi_xfer(b, r, n + 3);
    memcpy(d, r + 3, (size_t)n);
    addr = (uint16_t)(addr + n); d += n; len -= n;
  }
}

uint8_t w5_rd8(uint16_t addr, uint8_t bsb) { uint8_t v; w5_rd(addr, bsb, &v, 1); return v; }
void w5_wr8(uint16_t addr, uint8_t bsb, uint8_t v) { w5_wr(addr, bsb, &v, 1); }
static uint16_t rd16(uint16_t addr, uint8_t bsb) {
  uint8_t b[2];
  w5_rd(addr, bsb, b, 2);
  return (uint16_t)((b[0] << 8) | b[1]);
}
static void wr16(uint16_t addr, uint8_t bsb, uint16_t v) {
  uint8_t b[2] = {(uint8_t)(v >> 8), (uint8_t)v};
  w5_wr(addr, bsb, b, 2);
}

static int wait_cr(void) {
  for (int i = 0; i < 2000; i++)
    if (w5_rd8(S0_CR, W5_S0) == 0) return 0;
  return -1;
}

int w5_init(const uint8_t mac[6]) {
  w5_reset_pin(0);
  delay_us(2000);
  w5_reset_pin(1);
  delay_us(100000);
  w5_wr8(W5_MR, W5_COMMON, 0x80);
  for (int i = 0; i < 2000 && (w5_rd8(W5_MR, W5_COMMON) & 0x80); i++) {}
  if (w5_rd8(W5_VERSIONR, W5_COMMON) != 0x04) return -1;
  w5_wr8(W5_MR, W5_COMMON, 0x10); /* no hardwired ping reply */
  w5_wr(W5_SHAR, W5_COMMON, mac, 6);
  /* all 16 KB of each buffer to socket 0 */
  for (int sn = 7; sn >= 0; sn--) {
    uint8_t bsb = (uint8_t)((sn * 4 + 1) << 3);
    w5_wr8(Sn_RXBUF_SIZE, bsb, sn ? 0 : 16);
    w5_wr8(Sn_TXBUF_SIZE, bsb, sn ? 0 : 16);
  }
  wr16(W5_INTLEVEL, W5_COMMON, 0);
  /* MACRAW; accept our own address and broadcast, drop multicast and IPv6 */
  w5_wr8(S0_MR, W5_S0, 0xB4);
  w5_wr8(S0_CR, W5_S0, CR_OPEN);
  if (wait_cr() != 0 || w5_rd8(S0_SR, W5_S0) != 0x42) return -2;
  w5_wr8(S0_IR, W5_S0, 0xFF);
  w5_wr8(W5_IMR, W5_COMMON, 0);
  w5_wr8(S0_IMR, W5_S0, IR_RECV | IR_SENDOK);
  w5_wr8(W5_SIMR, W5_COMMON, 0x01);
  tx_wr = rd16(S0_TX_WR, W5_S0);
  rx_rd = rd16(S0_RX_RD, W5_S0);
  return 0;
}

int w5_link(void) { return w5_rd8(W5_PHYCFGR, W5_COMMON) & 7; }

uint16_t w5_rx_size(void) {
  /* the register can change between its two bytes: read until it repeats */
  uint16_t a = rd16(S0_RX_RSR, W5_S0), b;
  for (int i = 0; i < 8; i++) {
    b = rd16(S0_RX_RSR, W5_S0);
    if (a == b) break;
    a = b;
  }
  return a;
}

int w5_rx_frame(uint8_t* buf, int max, int* used) {
  uint8_t first[61];
  /* the length word and the first 59 bytes in one transfer */
  w5_rd(rx_rd, W5_S0_RX, first, 61);
  int total = (first[0] << 8) | first[1];
  int flen = total - 2;
  if (flen < 14 || flen > 1518) return -1;
  *used = total;
  int keep = flen > max ? max : flen;
  memcpy(buf, first + 2, (size_t)(keep > 59 ? 59 : keep));
  if (keep > 59) w5_rd((uint16_t)(rx_rd + 61), W5_S0_RX, buf + 59, keep - 59);
  rx_rd = (uint16_t)(rx_rd + total);
  wr16(S0_RX_RD, W5_S0, rx_rd);
  w5_wr8(S0_CR, W5_S0, CR_RECV);
  return flen > max ? 0 : flen;
}

void w5_tx_write(const uint8_t* frame, int len) { w5_wr(tx_wr, W5_S0_TX, frame, len); }

void w5_tx_rewrite(const uint8_t* frame, int len) {
  w5_wr((uint16_t)(tx_wr - len), W5_S0_TX, frame, len);
}

void w5_tx_commit(int len) {
  tx_wr = (uint16_t)(tx_wr + len);
  wr16(S0_TX_WR, W5_S0, tx_wr);
}
