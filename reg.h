// SPDX-License-Identifier: Unlicense
// ESP32 registers used by the bare firmware. Addresses are the silicon's.
#pragma once
#include <stdint.h>

#define REG(a) (*(volatile uint32_t*)(a))
#define BIT(n) (1u << (n))

/* DPORT */
#define DPORT_CPU_PER_CONF REG(0x3FF0003C)
#define DPORT_PERIP_CLK_EN REG(0x3FF000C0)
#define DPORT_PERIP_RST_EN REG(0x3FF000C4)
#define PERIP_UART0 BIT(2)
#define PERIP_SPI2 BIT(6)
#define PERIP_SPI3 BIT(16)
#define PERIP_PWM0 BIT(17)
#define PERIP_UART2 BIT(23)
#define PERIP_UART_MEM BIT(24)

/* GPIO */
#define GPIO_OUT_W1TS REG(0x3FF44008)
#define GPIO_OUT_W1TC REG(0x3FF4400C)
#define GPIO_OUT1_W1TS REG(0x3FF44014)
#define GPIO_OUT1_W1TC REG(0x3FF44018)
#define GPIO_ENABLE_W1TS REG(0x3FF44024)
#define GPIO_ENABLE1_W1TS REG(0x3FF44030)
#define GPIO_IN REG(0x3FF4403C)
#define GPIO_IN1 REG(0x3FF44040)
#define GPIO_PIN(n) REG(0x3FF44088 + 4 * (n))
#define GPIO_PIN_OPEN_DRAIN BIT(2)
#define GPIO_FUNC_IN_SEL(sig) REG(0x3FF44130 + 4 * (sig))
#define GPIO_FUNC_OUT_SEL(pin) REG(0x3FF44530 + 4 * (pin))
#define IN_SEL_MATRIX BIT(7)
#define OUT_SEL_OEN BIT(10) /* output enable from GPIO_ENABLE, not the peripheral */
#define SIG_GPIO_OUT 256

/* GPIO matrix signals */
#define SIG_HSPICLK_OUT 8
#define SIG_HSPIQ_IN 9
#define SIG_HSPID_OUT 10
#define SIG_VSPICLK_OUT 63
#define SIG_VSPID_OUT 65
#define SIG_VSPICS0_OUT 68
#define SIG_PWM0_CAP0_IN 109
#define SIG_PWM0_CAP1_IN 110
#define SIG_U2RXD_IN 198
#define SIG_U2TXD_OUT 198

/* IO_MUX: the pad registers are not in pin order */
#define IO_MUX_BASE 0x3FF49000
#define IO_MUX_FUN_PU BIT(8)
#define IO_MUX_FUN_IE BIT(9)
#define IO_MUX_DRV2 (2u << 10)
#define IO_MUX_SEL_GPIO (2u << 12)

/* RTC and timer-group watchdogs */
#define RTC_WDTCONFIG0 REG(0x3FF4808C)
#define RTC_WDTFEED REG(0x3FF480A0)
#define RTC_WDTWPROTECT REG(0x3FF480A4)
#define TIMG0_WDTCONFIG0 REG(0x3FF5F048)
#define TIMG0_WDTWPROTECT REG(0x3FF5F064)
#define WDT_WKEY 0x50D83AA1u
#define RTC_OPTIONS0 REG(0x3FF48000)
#define RTC_SW_SYS_RST BIT(31)
#define RNG_DATA REG(0x3FF75144)

/* UART: receive through the register address, transmit through the AHB one */
#define UART0_BASE 0x3FF40000
#define UART2_BASE 0x3FF6E000
#define UART0_FIFO_AHB REG(0x60000000)
#define UART2_FIFO_AHB REG(0x6002E000)
#define UART_FIFO(b) REG((b) + 0x00)
#define UART_CLKDIV(b) REG((b) + 0x14)
#define UART_STATUS(b) REG((b) + 0x1C)
#define UART_CONF0(b) REG((b) + 0x20)
#define UART_CONF1(b) REG((b) + 0x24)
#define UART_MEM_RX_STATUS(b) REG((b) + 0x60)
#define UART_CONF0_8N1_APB (BIT(27) | (1u << 4) | (3u << 2))
#define UART_RXFIFO_RST BIT(17)

/* SPI */
#define SPI2_BASE 0x3FF64000
#define SPI3_BASE 0x3FF65000
#define SPI1_BASE 0x3FF42000 /* the board's flash */
#define SPI_CMD(b) REG((b) + 0x00)
#define SPI_ADDR(b) REG((b) + 0x04)
#define SPI_CTRL(b) REG((b) + 0x08)
#define SPI_CTRL2(b) REG((b) + 0x14)
#define SPI_CLOCK(b) REG((b) + 0x18)
#define SPI_USER(b) REG((b) + 0x1C)
#define SPI_USER1(b) REG((b) + 0x20)
#define SPI_USER2(b) REG((b) + 0x24)
#define SPI_MOSI_DLEN(b) REG((b) + 0x28)
#define SPI_MISO_DLEN(b) REG((b) + 0x2C)
#define SPI_PIN(b) REG((b) + 0x34)
#define SPI_SLAVE(b) REG((b) + 0x38)
#define SPI_W(b, n) REG((b) + 0x80 + 4 * (n))
#define SPI_CMD_USR BIT(18)
#define SPI_USER_DOUTDIN BIT(0)
#define SPI_USER_MOSI BIT(27)
#define SPI_USER_MISO BIT(28)
#define SPI_USER_ADDR BIT(30)
#define SPI_USER_COMMAND BIT(31)
#define SPI_USER_CS_HOLD BIT(4)
#define SPI_USER_CS_SETUP BIT(5)

/* MCPWM0 capture: a free-running 32-bit counter on the 80 MHz APB clock */
#define PWM0_BASE 0x3FF5E000
#define PWM0_CLK_CFG REG(PWM0_BASE + 0x000)
#define PWM0_CAP_TIMER_CFG REG(PWM0_BASE + 0x0E8)
#define PWM0_CAP_CH_CFG(n) REG(PWM0_BASE + 0x0F0 + 4 * (n))
#define PWM0_CAP_CH(n) REG(PWM0_BASE + 0x0FC + 4 * (n))
#define PWM0_INT_ENA REG(PWM0_BASE + 0x110)
#define PWM0_INT_RAW REG(PWM0_BASE + 0x114)
#define PWM0_INT_CLR REG(PWM0_BASE + 0x11C)
#define PWM0_CLK REG(PWM0_BASE + 0x120)
#define PWM0_CAP_INT(n) BIT(27 + (n))
#define CAP_CFG_EN BIT(0)
#define CAP_CFG_NEG BIT(1)
#define CAP_CFG_POS BIT(2)
#define CAP_CFG_SW BIT(12)

static inline uint32_t ccount(void) {
  uint32_t v;
  __asm__ __volatile__("rsr %0, ccount" : "=a"(v));
  return v;
}
