// SPDX-License-Identifier: Unlicense
// Exception vectors. The register-window handlers are the only ones that
// return; every other vector reports on the console and stops, and the RTC
// watchdog restarts the chip.

    .section .vectors, "ax"
    .global _vectors
_vectors:
    .org    0x000
    s32e    a0, a5, -16
    s32e    a1, a5, -12
    s32e    a2, a5, -8
    s32e    a3, a5, -4
    rfwo

    .org    0x040
    l32e    a0, a5, -16
    l32e    a1, a5, -12
    l32e    a2, a5, -8
    l32e    a3, a5, -4
    rfwu

    .org    0x080
    s32e    a0, a9, -16
    l32e    a0, a1, -12
    s32e    a1, a9, -12
    s32e    a2, a9, -8
    s32e    a3, a9, -4
    s32e    a4, a0, -32
    s32e    a5, a0, -28
    s32e    a6, a0, -24
    s32e    a7, a0, -20
    rfwo

    .org    0x0C0
    l32e    a0, a9, -16
    l32e    a1, a9, -12
    l32e    a2, a9, -8
    l32e    a7, a1, -12
    l32e    a3, a9, -4
    l32e    a4, a7, -32
    l32e    a5, a7, -28
    l32e    a6, a7, -24
    l32e    a7, a7, -20
    rfwu

    .org    0x100
    s32e    a0, a13, -16
    l32e    a0, a1, -12
    s32e    a1, a13, -12
    s32e    a2, a13, -8
    s32e    a3, a13, -4
    s32e    a4, a0, -48
    s32e    a5, a0, -44
    s32e    a6, a0, -40
    s32e    a7, a0, -36
    s32e    a8, a0, -32
    s32e    a9, a0, -28
    s32e    a10, a0, -24
    s32e    a11, a0, -20
    rfwo

    .org    0x140
    l32e    a0, a13, -16
    l32e    a1, a13, -12
    l32e    a2, a13, -8
    l32e    a11, a1, -12
    l32e    a3, a13, -4
    l32e    a4, a11, -48
    l32e    a5, a11, -44
    l32e    a6, a11, -40
    l32e    a7, a11, -36
    l32e    a8, a11, -32
    l32e    a9, a11, -28
    l32e    a10, a11, -24
    l32e    a11, a11, -20
    rfwu

    .org    0x180       /* level 2 */
    j       _stop
    .org    0x1C0       /* level 3 */
    j       _stop
    .org    0x200       /* level 4 */
    j       _stop
    .org    0x240       /* level 5 */
    j       _stop
    .org    0x280       /* debug */
    j       _stop
    .org    0x2C0       /* NMI */
    j       _stop
    .org    0x300       /* kernel exception */
    j       _stop
    .org    0x340       /* user exception */
    j       _stop
    .org    0x3C0       /* double exception */
    j       _stop

    .org    0x400
    .literal_position
    .align  4
/* print "!" cause pc address, then wait for the watchdog */
_stop:
    movi    a2, 0x60000000      /* UART0 transmit FIFO */
    movi    a5, '\n'
    s32i    a5, a2, 0
    movi    a5, '!'
    s32i    a5, a2, 0
    rsr     a3, exccause
    call0   _hex
    rsr     a3, epc1
    call0   _hex
    rsr     a3, excvaddr
    call0   _hex
    movi    a5, '\n'
    s32i    a5, a2, 0
1:  j       1b

_hex:
    movi    a5, ' '
    s32i    a5, a2, 0
    movi    a4, 8
1:  extui   a5, a3, 28, 4
    slli    a3, a3, 4
    blti    a5, 10, 2f
    addi    a5, a5, 39
2:  addi    a5, a5, 48
    s32i    a5, a2, 0
    addi    a4, a4, -1
    bnez    a4, 1b
    ret
