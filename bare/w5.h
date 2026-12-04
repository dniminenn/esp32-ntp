// SPDX-License-Identifier: Unlicense
#pragma once
#include <stdint.h>

/* block select bytes (read form; writes OR in 0x04) */
#define W5_COMMON 0x00
#define W5_S0 0x08
#define W5_S0_TX 0x10
#define W5_S0_RX 0x18

#define W5_MR 0x0000
#define W5_SHAR 0x0009
#define W5_INTLEVEL 0x0013
#define W5_IMR 0x0016
#define W5_SIMR 0x0018
#define W5_PHYCFGR 0x002E
#define W5_VERSIONR 0x0039

#define S0_MR 0x0000
#define S0_CR 0x0001
#define S0_IR 0x0002
#define S0_SR 0x0003
#define Sn_RXBUF_SIZE 0x001E
#define Sn_TXBUF_SIZE 0x001F
#define S0_TX_WR 0x0024
#define S0_RX_RSR 0x0026
#define S0_RX_RD 0x0028
#define S0_IMR 0x002C

#define CR_OPEN 0x01
#define CR_SEND 0x20
#define CR_RECV 0x40
#define IR_RECV 0x04
#define IR_SENDOK 0x10

void w5_wr(uint16_t addr, uint8_t bsb, const uint8_t* d, int len);
void w5_rd(uint16_t addr, uint8_t bsb, uint8_t* d, int len);
uint8_t w5_rd8(uint16_t addr, uint8_t bsb);
void w5_wr8(uint16_t addr, uint8_t bsb, uint8_t v);

int w5_init(const uint8_t mac[6]);
/* PHYCFGR low bits: 1 link, 2 100 Mb/s, 4 full duplex */
int w5_link(void);
uint16_t w5_rx_size(void);
/* Take the next frame. Returns its length, 0 if it was longer than `max`
 * (skipped), -1 if the receive ring is out of step. `used` gets the bytes it
 * took from the ring. */
int w5_rx_frame(uint8_t* buf, int max, int* used);
/* Put a frame in the transmit ring; commit makes it the next to be sent.
 * A frame may be rewritten in place after its commit, before SEND. */
void w5_tx_write(const uint8_t* frame, int len);
void w5_tx_commit(int len);
void w5_tx_rewrite(const uint8_t* frame, int len);
