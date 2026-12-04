// SPDX-License-Identifier: Unlicense
// uint32_t fire_at(uint32_t target, volatile uint32_t* reg, uint32_t value)
//
// Stores `value` to `reg` a fixed number of CPU cycles after the cycle counter
// reads `target`. Returns the counter read just after the store, or 0 if the
// target could not be met. Nothing can interrupt this: there are no
// interrupts. The delay loop is a zero-overhead loop of one-cycle
// instructions, so the store lands on the same cycle every time whatever the
// counter read when the routine was entered.

    .section .text.fire_at, "ax"
    .global fire_at
    .type   fire_at, @function
    .align  4
    .literal_position
fire_at:
    entry   a1, 16
    movi    a6, 96
1:  rsr     a5, ccount
    sub     a5, a2, a5
    bge     a5, a6, 1b          /* coarse wait until under 96 cycles remain */
    blti    a5, 32, 3f          /* already too close, or past */
    rsr     a5, ccount
    sub     a5, a2, a5          /* cycles remaining, at least 16 */
    loop    a5, 2f
    nop
2:  s32i    a4, a3, 0
    rsr     a2, ccount
    bnez    a2, 4f
    movi    a2, 1               /* 0 is the failure value */
4:  retw
3:  movi    a2, 0
    retw
    .size   fire_at, . - fire_at
