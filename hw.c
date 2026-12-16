// SPDX-License-Identifier: Unlicense
#include "hw.h"

static uint32_t iomux(int pin) {
  switch (pin) {
    case 5: return 0x6c;
    case 16: return 0x4c;
    case 17: return 0x50;
    case 18: return 0x70;
    case 19: return 0x74;
    case 21: return 0x7c;
    case 22: return 0x80;
    case 27: return 0x2c;
    case 23: return 0x8c;
    case 25: return 0x24;
    case 26: return 0x28;
    case 32: return 0x1c;
    case 33: return 0x20;
    case 34: return 0x14;
    default: return 0x18; /* 35 */
  }
}

static void pin_in(int pin, int sig, int pullup) {
  REG(IO_MUX_BASE + iomux(pin)) =
      IO_MUX_SEL_GPIO | IO_MUX_FUN_IE | IO_MUX_DRV2 | (pullup ? IO_MUX_FUN_PU : 0);
  if (sig >= 0) GPIO_FUNC_IN_SEL(sig) = IN_SEL_MATRIX | (uint32_t)pin;
}

static void pin_out(int pin, int sig) {
  REG(IO_MUX_BASE + iomux(pin)) = IO_MUX_SEL_GPIO | IO_MUX_DRV2;
  GPIO_FUNC_OUT_SEL(pin) = (uint32_t)sig | OUT_SEL_OEN;
  if (pin < 32) GPIO_ENABLE_W1TS = BIT(pin);
  else GPIO_ENABLE1_W1TS = BIT(pin - 32);
}

void wdt_feed(void) {
  RTC_WDTWPROTECT = WDT_WKEY;
  RTC_WDTFEED = BIT(31);
  RTC_WDTWPROTECT = 0;
}

void hw_reset(void) {
  RTC_OPTIONS0 |= RTC_SW_SYS_RST;
  for (;;) {}
}

uint32_t hw_rng(void) { return RNG_DATA; }

void delay_us(uint32_t us) {
  uint32_t t0 = ccount(), n = us * (TICK_HZ / 1000000u);
  while ((uint32_t)(ccount() - t0) < n) {}
}

void con_putc(char c) {
  if (((UART_STATUS(UART0_BASE) >> 16) & 0xFF) < 120) UART0_FIFO_AHB = (uint8_t)c;
}
void con_puts(const char* s) { while (*s) con_putc(*s++); }
void con_hex(uint32_t v) {
  for (int i = 28; i >= 0; i -= 4) con_putc("0123456789abcdef"[(v >> i) & 15]);
}
void con_dec(int32_t v) {
  char b[12];
  int n = 0;
  uint32_t u = v < 0 ? (uint32_t)(-v) : (uint32_t)v;
  if (v < 0) con_putc('-');
  do { b[n++] = (char)('0' + u % 10); u /= 10; } while (u);
  while (n) con_putc(b[--n]);
}

int gps_getc(void) {
  /* the FIFO count field is unreliable on this chip; compare the pointers */
  uint32_t st = UART_MEM_RX_STATUS(UART2_BASE);
  if (((st >> 2) & 0x7FF) == ((st >> 13) & 0x7FF)) return -1;
  return (int)(UART_FIFO(UART2_BASE) & 0xFF);
}

void gps_putc(uint8_t c) {
  if (((UART_STATUS(UART2_BASE) >> 16) & 0xFF) < 120) UART2_FIFO_AHB = c;
}

uint32_t hw_cc2cap(void) {
  uint32_t c = ccount();
  PWM0_CAP_CH_CFG(2) = CAP_CFG_EN | CAP_CFG_SW;
  for (volatile int i = 0; i < 8; i++) {}
  return PWM0_CAP_CH(2) - c;
}

uint32_t hw_spi_cycles(void) {
  SPI_W(SPI2_BASE, 0) = 0;
  SPI_MOSI_DLEN(SPI2_BASE) = 31;
  SPI_MISO_DLEN(SPI2_BASE) = 31;
  SPI_USER(SPI2_BASE) = SPI_USER_DOUTDIN | SPI_USER_MOSI;
  uint32_t t0 = ccount();
  SPI_CMD(SPI2_BASE) = SPI_CMD_USR;
  while (SPI_CMD(SPI2_BASE) & SPI_CMD_USR) {}
  return ccount() - t0;
}

uint32_t hw_cs_early;

uint32_t w5_fire_send(uint32_t x) {
  /* write 0x20 (SEND) to socket 0's command register */
  SPI_W(SPI2_BASE, 0) = 0x200C0100u;
  SPI_MOSI_DLEN(SPI2_BASE) = 31;
  SPI_MISO_DLEN(SPI2_BASE) = 31;
  SPI_USER(SPI2_BASE) = SPI_USER_DOUTDIN | SPI_USER_MOSI;
  w5_cs_low();
  uint32_t r = fire_at(x, &SPI_CMD(SPI2_BASE), SPI_CMD_USR);
  /* release chip select on a fixed cycle too, in case the chip acts on it */
  if (r) fire_at(x + FIRE_CS_AFTER, &GPIO_OUT_W1TS, BIT(PIN_W5_CS));
  if (SPI_CMD(SPI2_BASE) & SPI_CMD_USR) {
    hw_cs_early++;
    while (SPI_CMD(SPI2_BASE) & SPI_CMD_USR) {}
  }
  w5_cs_high();
  return r;
}

/* SPI3 master, mode 0, 10 MHz, write only, chip select by the peripheral */
void disp_hw_init(void) {
  DPORT_PERIP_CLK_EN |= PERIP_SPI3;
  DPORT_PERIP_RST_EN |= PERIP_SPI3;
  DPORT_PERIP_RST_EN &= ~PERIP_SPI3;
  SPI_SLAVE(SPI3_BASE) = 0;
  SPI_CTRL(SPI3_BASE) = 0;
  SPI_CTRL2(SPI3_BASE) = 1u << 4;
  SPI_USER1(SPI3_BASE) = 0;
  SPI_USER2(SPI3_BASE) = 0;
  SPI_PIN(SPI3_BASE) = 6;
  SPI_CLOCK(SPI3_BASE) = (7u << 12) | (3u << 6) | 7u;
  SPI_USER(SPI3_BASE) = SPI_USER_MOSI | SPI_USER_CS_SETUP | SPI_USER_CS_HOLD;
  SPI_MOSI_DLEN(SPI3_BASE) = 63;
  pin_out(PIN_DISP_CS, SIG_VSPICS0_OUT);
  pin_out(PIN_DISP_SCLK, SIG_VSPICLK_OUT);
  pin_out(PIN_DISP_MOSI, SIG_VSPID_OUT);
}

int disp_hw_busy(void) { return (SPI_CMD(SPI3_BASE) & SPI_CMD_USR) != 0; }

void disp_hw_send(const uint8_t f[8]) {
  SPI_W(SPI3_BASE, 0) = f[0] | (uint32_t)f[1] << 8 | (uint32_t)f[2] << 16 | (uint32_t)f[3] << 24;
  SPI_W(SPI3_BASE, 1) = f[4] | (uint32_t)f[5] << 8 | (uint32_t)f[6] << 16 | (uint32_t)f[7] << 24;
  SPI_CMD(SPI3_BASE) = SPI_CMD_USR;
}

void hw_tcxo_begin(void) {
  /* open-drain output: needs the pull-up. Falling edges, every 256th: the
   * register holds half the divisor. */
  pin_in(PIN_RTC_32K, SIG_PWM0_CAP0_IN + CAP_TCXO, 1);
  PWM0_CAP_CH_CFG(CAP_TCXO) = CAP_CFG_EN | CAP_CFG_NEG | (128u << 3);
  PWM0_INT_CLR = PWM0_CAP_INT(CAP_TCXO);
}

void i2c_pins_init(void) {
  static const int pins[2] = {PIN_RTC_SDA, PIN_RTC_SCL};
  GPIO_OUT_W1TS = BIT(PIN_RTC_SDA) | BIT(PIN_RTC_SCL);
  for (int i = 0; i < 2; i++) {
    REG(IO_MUX_BASE + iomux(pins[i])) =
        IO_MUX_SEL_GPIO | IO_MUX_FUN_IE | IO_MUX_FUN_PU | IO_MUX_DRV2;
    GPIO_PIN(pins[i]) = GPIO_PIN_OPEN_DRAIN;
    GPIO_FUNC_OUT_SEL(pins[i]) = SIG_GPIO_OUT | OUT_SEL_OEN;
    GPIO_ENABLE_W1TS = BIT(pins[i]);
  }
}

void w5_reset_pin(int level) {
  if (level) GPIO_OUT_W1TS = BIT(PIN_W5_RST);
  else GPIO_OUT_W1TC = BIT(PIN_W5_RST);
}

void spi_xfer(const uint8_t* tx, uint8_t* rx, int n) {
  for (int i = 0; i < n; i += 4) {
    uint32_t w = tx[i];
    if (i + 1 < n) w |= (uint32_t)tx[i + 1] << 8;
    if (i + 2 < n) w |= (uint32_t)tx[i + 2] << 16;
    if (i + 3 < n) w |= (uint32_t)tx[i + 3] << 24;
    SPI_W(SPI2_BASE, i / 4) = w;
  }
  SPI_MOSI_DLEN(SPI2_BASE) = (uint32_t)n * 8 - 1;
  SPI_MISO_DLEN(SPI2_BASE) = (uint32_t)n * 8 - 1;
  SPI_USER(SPI2_BASE) = SPI_USER_DOUTDIN | SPI_USER_MOSI | (rx ? SPI_USER_MISO : 0);
  w5_cs_low();
  SPI_CMD(SPI2_BASE) = SPI_CMD_USR;
  while (SPI_CMD(SPI2_BASE) & SPI_CMD_USR) {}
  w5_cs_high();
  if (rx) {
    for (int i = 0; i < n; i += 4) {
      uint32_t w = SPI_W(SPI2_BASE, i / 4);
      rx[i] = (uint8_t)w;
      if (i + 1 < n) rx[i + 1] = (uint8_t)(w >> 8);
      if (i + 2 < n) rx[i + 2] = (uint8_t)(w >> 16);
      if (i + 3 < n) rx[i + 3] = (uint8_t)(w >> 24);
    }
  }
}

void hw_init(void) {
  wdt_feed();
  /* the bootloader leaves only the RTC watchdog running; make sure of it */
  TIMG0_WDTWPROTECT = WDT_WKEY;
  TIMG0_WDTCONFIG0 = 0;
  TIMG0_WDTWPROTECT = 0;
  /* CPU at the PLL's 80 MHz setting, so its cycle counter and the capture
   * timer count the same clock */
  DPORT_CPU_PER_CONF = 0;
  DPORT_PERIP_CLK_EN |= PERIP_UART0 | PERIP_SPI2 | PERIP_PWM0 | PERIP_UART2 | PERIP_UART_MEM;
  DPORT_PERIP_RST_EN |= PERIP_SPI2 | PERIP_PWM0 | PERIP_UART2;
  DPORT_PERIP_RST_EN &= ~(PERIP_SPI2 | PERIP_PWM0 | PERIP_UART2 | PERIP_UART_MEM);

  /* W5500 control pins idle high before the bus is touched */
  GPIO_OUT_W1TS = BIT(PIN_W5_CS) | BIT(PIN_W5_RST);
  pin_out(PIN_W5_CS, SIG_GPIO_OUT);
  pin_out(PIN_W5_RST, SIG_GPIO_OUT);
  pin_out(PIN_W5_SCLK, SIG_HSPICLK_OUT);
  pin_out(PIN_W5_MOSI, SIG_HSPID_OUT);
  pin_in(PIN_W5_MISO, SIG_HSPIQ_IN, 0);

  /* SPI2 master, mode 0, 20 MHz, full duplex, chip select by hand */
  SPI_SLAVE(SPI2_BASE) = 0;
  SPI_CTRL(SPI2_BASE) = 0;
  SPI_CTRL2(SPI2_BASE) = 0;
  SPI_USER1(SPI2_BASE) = 0;
  SPI_USER2(SPI2_BASE) = 0;
  SPI_PIN(SPI2_BASE) = 7;
  SPI_CLOCK(SPI2_BASE) = (3u << 12) | (1u << 6) | 3u;
  SPI_USER(SPI2_BASE) = SPI_USER_DOUTDIN | SPI_USER_MOSI;

  /* capture timer and two channels: pulse rising, W5500 INTn falling */
  PWM0_CLK = 1;
  PWM0_INT_ENA = 0;
  pin_in(PIN_PPS, SIG_PWM0_CAP0_IN + CAP_PPS, 0);
  pin_in(PIN_W5_INT, SIG_PWM0_CAP0_IN + CAP_NET, 0);
  PWM0_CAP_TIMER_CFG = 1;
  PWM0_CAP_CH_CFG(CAP_PPS) = CAP_CFG_EN | CAP_CFG_POS;
  PWM0_CAP_CH_CFG(CAP_NET) = CAP_CFG_EN | CAP_CFG_NEG;
  PWM0_CAP_CH_CFG(2) = CAP_CFG_EN; /* software captures only */
  PWM0_INT_CLR = 0xFFFFFFFFu;

  /* GPS receiver */
  uint32_t div16 = (uint32_t)(((uint64_t)TICK_HZ << 4) / GPS_BAUD);
  UART_CLKDIV(UART2_BASE) = (div16 >> 4) | ((div16 & 15) << 20);
  UART_CONF0(UART2_BASE) = UART_CONF0_8N1_APB;
  pin_in(PIN_GPS_RX, SIG_U2RXD_IN, 1);
  pin_out(PIN_GPS_TX, SIG_U2TXD_OUT);
  while (gps_getc() >= 0) {}
}
