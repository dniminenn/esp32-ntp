// SPDX-License-Identifier: Unlicense
#pragma once
#include "config.h"
#include "reg.h"
#include <stdint.h>

void hw_init(void);
void wdt_feed(void);
/* Restarts the whole chip, through the bootloader. */
void hw_reset(void);
uint32_t hw_rng(void);
void delay_us(uint32_t us);

/* console (UART0, transmit only, never blocks: output is dropped when full) */
void con_putc(char c);
void con_puts(const char* s);
void con_hex(uint32_t v);
void con_dec(int32_t v);

/* GPS UART: returns -1 when nothing is waiting */
int gps_getc(void);
void gps_putc(uint8_t c);

/* capture */
static inline int pps_pending(void) { return (PWM0_INT_RAW & PWM0_CAP_INT(CAP_PPS)) != 0; }
static inline uint32_t pps_take(void) {
  uint32_t v = PWM0_CAP_CH(CAP_PPS);
  PWM0_INT_CLR = PWM0_CAP_INT(CAP_PPS);
  return v;
}
static inline uint32_t net_cap(void) { return PWM0_CAP_CH(CAP_NET); }
static inline int net_int_low(void) { return (GPIO_IN1 & BIT(PIN_W5_INT - 32)) == 0; }

/* DS3231: its 32 kHz output on the third capture channel, and an open-drain
 * I2C bus driven by hand */
void hw_tcxo_begin(void);
static inline int tcxo_pending(void) { return (PWM0_INT_RAW & PWM0_CAP_INT(CAP_TCXO)) != 0; }
static inline uint32_t tcxo_take(void) {
  uint32_t v = PWM0_CAP_CH(CAP_TCXO);
  PWM0_INT_CLR = PWM0_CAP_INT(CAP_TCXO);
  return v;
}
void i2c_pins_init(void);
static inline void i2c_sda(int v) {
  if (v) GPIO_OUT_W1TS = BIT(PIN_RTC_SDA); else GPIO_OUT_W1TC = BIT(PIN_RTC_SDA);
}
static inline void i2c_scl(int v) {
  if (v) GPIO_OUT_W1TS = BIT(PIN_RTC_SCL); else GPIO_OUT_W1TC = BIT(PIN_RTC_SCL);
}
static inline int i2c_sda_in(void) { return (GPIO_IN >> PIN_RTC_SDA) & 1; }

/* W5500 SPI: one chip-select cycle of `n` bytes, 3-byte header included.
 * `rx` may be 0. n <= 64. */
void spi_xfer(const uint8_t* tx, uint8_t* rx, int n);
static inline void w5_cs_low(void) { GPIO_OUT_W1TC = BIT(PIN_W5_CS); }
static inline void w5_cs_high(void) { GPIO_OUT_W1TS = BIT(PIN_W5_CS); }
void w5_reset_pin(int level);

/* Send socket 0's SEND command so that it starts on CPU cycle `x`. Returns 0,
 * with nothing sent, if `x` was too close to meet. */
uint32_t w5_fire_send(uint32_t x);
extern uint32_t hw_cs_early; /* times chip select would have risen mid-transfer */
/* Capture counter minus cycle counter: constant while both run from one clock. */
uint32_t hw_cc2cap(void);
/* CPU cycles a 4-byte transfer takes, start to finish. */
uint32_t hw_spi_cycles(void);

/* fire.S */
uint32_t fire_at(uint32_t target, volatile uint32_t* reg, uint32_t value);
