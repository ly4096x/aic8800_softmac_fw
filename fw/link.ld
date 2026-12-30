/* SPDX-License-Identifier: MIT */
/*
 * Where our firmware lives in the chip's RAM (docs/firmware.md).
 *
 * The host's loader puts the image file at 0x120000. In it: the head
 * (src/head.rs), the code with its constants, and at the end, at a fixed
 * place, the initialised data (src/data.rs). What lies between code and data
 * is free: 0xde in the file (fw/mkimage.py), which faults when executed.
 */
MEMORY
{
    CODE (rx) : ORIGIN = 0x00120000, LENGTH = 0x0016ea74 - 0x00120000
    DATA (rw) : ORIGIN = 0x0016ea74, LENGTH = 0x00173fe0 - 0x0016ea74

    /*
     * Our zero-initialised data. In front of it is the memory the MAC shares
     * (from 0x179718, laid out at the start: start::memory), behind it
     * another block of variables at fixed places (src/vendor.rs).
     */
    RAM (rw) : ORIGIN = 0x0017e678, LENGTH = 0x00182000 - 0x0017e678
}

/* struct Info (src/info.rs), 32 bytes, up to the host's table at 0x174000 */
INFO = 0x00173fe0;

ENTRY(_start)

SECTIONS
{
    .head : { KEEP(*(.head)) } > CODE

    .text :
    {
        *(.text.entry)
        *(.text .text.*)
        *(.rodata .rodata.*)
        . = ALIGN(4);
    } > CODE

    .chip_data 0x0016ea74 : { KEEP(*(.chip_data)) } > DATA

    /* Zero-initialised data: _start clears it before anything else. */
    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        __bss_start = .;
        *(.bss .bss.* COMMON)
        . = ALIGN(4);
        __bss_end = .;
    } > RAM

    /* Other initialised data has no place in the image: src/data.rs is the
     * place for it. */
    .data : { *(.data .data.*) } > RAM
    ASSERT(SIZEOF(.data) == 0, "initialised data outside src/data.rs")

    /* ABI version and entry count, for mkimage.py to compare with fw/abi.h.
     * In the ELF only: not allocated, not in the image. */
    .abi 0 (INFO) : { KEEP(*(.abi)) }

    /* Functions an emulator can call by their signature (src/tested.rs): that
     * something refers to them keeps the compiler from changing it. In the
     * ELF only, too. */
    .tested 0 (INFO) : { KEEP(*(.tested)) }

    /DISCARD/ : { *(.ARM.exidx .ARM.exidx.* .ARM.extab .ARM.extab.*) }
}
