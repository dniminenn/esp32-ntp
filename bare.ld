/* SPDX-License-Identifier: Unlicense */
/* Everything that runs is in internal RAM. The two flash-mapped sections hold
 * nothing that is used: the bootloader refuses an image without them. */
ENTRY(_start)

MEMORY
{
  drom (r)   : org = 0x3F400020, len = 0x10000
  irom (rx)  : org = 0x400D0020, len = 0x10000
  iram (rwx) : org = 0x40080000, len = 0x20000
  dram (rw)  : org = 0x3FFB0000, len = 0x10000
}

SECTIONS
{
  .flash.rodata : { KEEP(*(.flash.rodata)) } > drom
  .flash.text : { KEEP(*(.flash.text)) } > irom

  .iram0.text :
  {
    _text_start = .;
    KEEP(*(.vectors))
    . = ALIGN(4);
    KEEP(*(.entry))
    *(.literal .literal.* .text .text.*)
    . = ALIGN(4);
    _text_end = .;
  } > iram

  .dram0.data :
  {
    *(.rodata .rodata.* .data .data.*)
    . = ALIGN(4);
  } > dram

  .dram0.bss (NOLOAD) :
  {
    _bss_start = .;
    *(.bss .bss.* COMMON)
    . = ALIGN(4);
    _bss_end = .;
  } > dram

  /* the stack grows down from the end of the region toward the bss */
  _stack_top = ORIGIN(dram) + LENGTH(dram);
}
