// SPDX-License-Identifier: Unlicense
// Entry from the second-stage bootloader. No interrupts are ever enabled.

    .section .entry, "ax"
    .global _start
    .type   _start, @function
    .align  4
    .literal_position
_start:
    movi    a0, 0
    wsr     a0, intenable
    movi    a2, _vectors
    wsr     a2, vecbase
    /* one live register window, starting at frame 0 */
    movi    a1, 1
    wsr     a1, windowstart
    wsr     a0, windowbase
    rsync
    movi    a0, 0
    movi    a1, _stack_top
    /* window overflow enabled, user vector mode, every interrupt level masked */
    movi    a2, 0x4002F
    wsr     a2, ps
    rsync
    movi    a2, _bss_start
    movi    a3, _bss_end
    movi    a4, 0
1:  bgeu    a2, a3, 2f
    s32i    a4, a2, 0
    addi    a2, a2, 4
    j       1b
    /* call4: the outermost frame has no caller to hold a larger save area */
2:  call4   bare_main
3:  j       3b
    .size   _start, . - _start

/* the bootloader insists on one flash-mapped code segment; nothing runs here */
    .section .flash.text, "ax"
    .align  4
    ill
