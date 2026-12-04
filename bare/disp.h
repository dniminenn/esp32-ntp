// SPDX-License-Identifier: Unlicense
// Wall clock on four cascaded MAX7219 8x8 matrices: local HH:MM:SS, and a
// binary count of hundredths of a second since start along the top row.
// It only ever starts one SPI frame per call and never waits for it.
#pragma once
#include <stdint.h>

void disp_init(uint32_t now);
/* Every pass of the main loop. `now` is the cycle counter, `cap` the same
 * instant on the capture timer. */
void disp_step(uint32_t now, uint32_t cap);
/* 0 blank, 1 run, 2 leave it lit as it is and send nothing (for tests) */
void disp_enable(int mode);

/* The port, in hw.c. A frame is one register write to each of the four chips. */
void disp_hw_init(void);
int disp_hw_busy(void);
void disp_hw_send(const uint8_t frame[8]);

/* Exposed for the host tests. */
void disp_local(uint32_t ntp, int* h, int* m, int* s);
void disp_draw_time(int h, int m, int s);
void disp_draw_top(uint32_t hundredths);
void disp_row(int row, uint8_t data[4]);
