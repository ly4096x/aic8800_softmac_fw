// SPDX-License-Identifier: MIT
//! What is burnt into the chip: crystal trim, power offsets, MAC address. A
//! module can have it in its flash instead; strap bit 1 (`in_efuse`) says
//! which. The words come through functions of the boot ROM, whose pointers are
//! at fixed addresses in low memory.
//!
//! Efuse bits can only be set, so a field that may have to be corrected has
//! two or three slots: the last slot that is not 0 counts. The readers
//! answer with the number of slots left: 0, the last one is used; the
//! highest number, none is, and the value is 0.
//!
//! An offset in dB/2 is its size times two, and bit 0 its sign.
//!
//! Only the efuse's have run on a chip; the flash's have not.

use crate::mem::{rd32, reg_rd, vendor_critical, wr32};

/// The ROM's functions: a word of the efuse; the flash's size; (address,
/// length, buffer) reads the flash.
const ROM_EFUSE: usize = 0x1fc;
const ROM_FLASH_SIZE: usize = 0x1c8;
const ROM_FLASH_READ: usize = 0x1d8;

const REG_STRAPS: usize = 0x4050_0000;

/// What is in which word.
const TRIM: u32 = 6;
const MAC: u32 = 7;
/// Offsets of a channel group, a byte each, two slots in it: 2.4 GHz for all
/// rates, 5 GHz for all; then for each row of the tables in `phy.rs`.
const OFFSET_24: u32 = 10;
const OFFSET_5: u32 = 11;
pub const VENDOR: u32 = 15;
const OFFSETS_24: u32 = 0x12;
const OFFSETS_5: [u32; 3] = [0x15, 0x17, 0x19];
/// Two offsets of five bits, three slots each: in the top bytes of
/// `OFFSETS_24`'s first two words, and in the top of this one.
const EXTRA_5: u32 = 0x16;
const LAST: u32 = 0x1b;
const NO_HE: u32 = 1 << 19;
const NO_5GHZ: u32 = 1 << 20;

/// The flash's copy: where it begins, "that is known" (the vendor's
/// variables); a block has a magic word, bits for what it holds, the values.
const FLASH_SIZE: *mut u8 = 0x0018_236c as *mut u8;
const FLASH_BASE: *mut u8 = 0x0018_2370 as *mut u8;
const FLASH_KNOWN: *mut u8 = 0x0018_2374 as *mut u8;
const FLASH_FROM_SIZE: u32 = 0x03ff_c000;
const MAGIC_CALIBRATION: u32 = u32::from_le_bytes(*b"CALI");
const MAGIC_WIFI: u32 = u32::from_le_bytes(*b"WIFI");

unsafe fn rom(at: usize) -> usize {
    (at as *const usize).read_volatile()
}

/// A word of the efuse.
#[inline(never)]
pub unsafe extern "C" fn word(n: u32) -> u32 {
    // SAFETY: the ROM's function, a Thumb address in its table
    let f: unsafe extern "C" fn(u32) -> u32 = core::mem::transmute(rom(ROM_EFUSE));
    f(n)
}

/// Whether the values are in the efuse; if not, in the flash.
pub unsafe fn in_efuse() -> bool {
    reg_rd(REG_STRAPS) & (2 << 24) != 0
}

/// The last of the slots that is not 0, and how many are after it.
fn last_slot<const N: usize>(slots: [u32; N]) -> (u32, u32) {
    for left in 0..N {
        let v = slots[N - 1 - left];
        if v != 0 {
            return (v, left as u32);
        }
    }
    (0, N as u32)
}

fn offset(v: u32) -> i8 {
    let size = (v >> 1) as i8;
    if v & 1 != 0 {
        -size
    } else {
        size
    }
}

/// An offset in byte `n` of a word: two slots of four bits.
fn offset_in(w: u32, n: usize) -> (i8, u32) {
    let b = w >> (8 * (n & 3));
    let (v, left) = last_slot([b & 0xf, b >> 4 & 0xf]);
    (offset(v), left)
}

/// The crystal's trim.
#[inline(never)]
pub unsafe extern "C" fn trim(to: *mut u8) -> u32 {
    let w = word(TRIM);
    let (v, left) = last_slot([w & 0xff, w >> 8 & 0xff]);
    to.write(v as u8 & 0x7f);
    left
}

/// Its fine part.
#[inline(never)]
pub unsafe extern "C" fn trim_fine(to: *mut u8) -> u32 {
    let w = word(TRIM);
    let (v, left) = last_slot([w >> 16 & 0xff, w >> 24]);
    to.write(v as u8 & 0x7f);
    left
}

/// The MAC address: the last four bytes, the last byte first, and the first
/// two.
#[inline(never)]
pub unsafe extern "C" fn mac(last4: *mut u32, first2: *mut u32) -> u32 {
    let w = [word(MAC + 1), word(MAC + 2)];
    if w[0] >> 16 != 0 || w[1] != 0 {
        last4.write(w[1] << 16 | w[0] >> 16);
        first2.write(w[1] >> 16);
        return 0;
    }
    let w = [word(MAC), word(MAC + 1) & 0xffff];
    last4.write(w[0]);
    first2.write(w[1]);
    if w[0] == 0 && w[1] == 0 {
        2
    } else {
        1
    }
}

/// The offsets of a row on 2.4 GHz, one for each third of the band; four bits
/// each of "slots left".
#[inline(never)]
pub unsafe extern "C" fn offsets_24(row: u32, to: *mut i8) -> u32 {
    let w = word(OFFSETS_24 + row);
    offsets(&[w], to, 3)
}

/// On 5 GHz, one for each sixth.
#[inline(never)]
pub unsafe extern "C" fn offsets_5(row: u32, to: *mut i8) -> u32 {
    let first = OFFSETS_5[row as usize % 3];
    let w = [word(first), word(first + 1)];
    offsets(&w, to, 6)
}

unsafe fn offsets(words: &[u32], to: *mut i8, n: usize) -> u32 {
    let mut all = 0;
    for i in 0..n {
        let (v, left) = offset_in(words[i / 4], i);
        to.add(i).write(v);
        all |= left << (4 * i);
    }
    all
}

/// The offset for all rates on a third of 2.4 GHz, on one of four parts of 5
/// GHz.
#[inline(never)]
pub unsafe extern "C" fn offset_24(third: u32, to: *mut i8) -> u32 {
    one_offset(OFFSET_24, third, to)
}

#[inline(never)]
pub unsafe extern "C" fn offset_5(part: u32, to: *mut i8) -> u32 {
    one_offset(OFFSET_5, part, to)
}

unsafe fn one_offset(n: u32, at: u32, to: *mut i8) -> u32 {
    let (v, left) = offset_in(word(n), at as usize);
    to.write(v);
    left
}

/// The two offsets of five bits [I: for the second antenna, or what the
/// first ones lack].
#[inline(never)]
pub unsafe extern "C" fn extra_24(to: *mut i8) -> u32 {
    let w = word(OFFSETS_24) >> 24 | word(OFFSETS_24 + 1) >> 24 << 8;
    three_slots(w, to)
}

#[inline(never)]
pub unsafe extern "C" fn extra_5(to: *mut i8) -> u32 {
    three_slots(word(EXTRA_5) >> 16, to)
}

unsafe fn three_slots(w: u32, to: *mut i8) -> u32 {
    let (v, left) = last_slot([w & 0x1f, w >> 5 & 0x1f, w >> 10 & 0x1f]);
    to.write(offset(v));
    left
}

/// The word the start looks at for the calibration.
#[inline(never)]
pub unsafe extern "C" fn last_word() -> u32 {
    word(LAST)
}

/// The vendor's information, a byte: bit 5, the module does 5 GHz.
pub unsafe fn vendor_info() -> u8 {
    let w = word(VENDOR);
    last_slot([w & 0xff, w >> 8 & 0xff]).0 as u8
}

/// The chip must not do HE, not 5 GHz.
pub unsafe fn no_he() -> bool {
    word(VENDOR) & NO_HE != 0
}

pub unsafe fn no_5ghz() -> bool {
    word(VENDOR) & NO_5GHZ != 0
}

/// The MAC address, from where this module has it; zeros without one.
pub unsafe fn mac_address() -> [u8; 6] {
    let mut a = [0u8; 6];
    if in_efuse() {
        let (mut last4, mut first2) = (0, 0);
        mac(&mut last4, &mut first2);
        a[..2].copy_from_slice(&(first2 as u16).to_be_bytes());
        a[2..].copy_from_slice(&last4.to_be_bytes());
    } else {
        flash_mac(a.as_mut_ptr());
    }
    a
}

// ---- the flash ------------------------------------------------------------------

/// A block's place behind the flash's base, and its length.
const CALIBRATION: (u32, u32) = (0x2000, 0x4c);
const WIFI: (u32, u32) = (0x1000, 0x140);

unsafe fn flash_base() -> u32 {
    if rd32(FLASH_KNOWN, 0) == 0 {
        if rd32(FLASH_SIZE, 0) == 0 {
            // SAFETY: the ROM's function; the vendor masks interrupts for it
            let size: unsafe extern "C" fn() -> u32 = core::mem::transmute(rom(ROM_FLASH_SIZE));
            wr32(FLASH_SIZE, 0, vendor_critical(|| size()));
        }
        if rd32(FLASH_BASE, 0) == 0 {
            wr32(FLASH_BASE, 0, rd32(FLASH_SIZE, 0).wrapping_add(FLASH_FROM_SIZE));
        }
        wr32(FLASH_KNOWN, 0, 1);
    }
    rd32(FLASH_BASE, 0)
}

/// Value `bit` of a block, `len` bytes at `at`: 0, there; 1, the block has
/// none; -1, there is no block.
#[inline(never)]
unsafe fn from_flash(block: (u32, u32), magic: u32, bit: u32, at: usize, to: *mut u8, len: usize) -> i32 {
    let mut buf = [0u32; 0x140 / 4];
    // SAFETY: the ROM's function; the buffer holds the longest block
    let read: unsafe extern "C" fn(u32, u32, *mut u32) = core::mem::transmute(rom(ROM_FLASH_READ));
    read(flash_base() + block.0, block.1, buf.as_mut_ptr());
    let b = buf.as_ptr();
    if b.read_volatile() != magic {
        return -1;
    }
    if b.add(1).read_volatile() & bit == 0 {
        return 1;
    }
    for i in 0..len {
        to.add(i).write(b.cast::<u8>().add(at + i).read_volatile());
    }
    0
}

/// The crystal's trim and its fine part.
#[inline(never)]
pub unsafe extern "C" fn flash_trim(to: *mut u8) -> i32 {
    from_flash(CALIBRATION, MAGIC_CALIBRATION, 1 << 0, 0x10, to, 4)
}

/// The offsets on 2.4 GHz, three rows of three, and on 5 GHz, three of six
/// (with the padding behind them).
#[inline(never)]
pub unsafe extern "C" fn flash_offsets_24(to: *mut u8) -> i32 {
    from_flash(CALIBRATION, MAGIC_CALIBRATION, 1 << 1, 0x14, to, 12)
}

#[inline(never)]
pub unsafe extern "C" fn flash_offsets_5(to: *mut u8) -> i32 {
    from_flash(CALIBRATION, MAGIC_CALIBRATION, 1 << 2, 0x20, to, 20)
}

/// A byte in `last_word`'s place.
#[inline(never)]
pub unsafe extern "C" fn flash_extra(to: *mut u8) -> i32 {
    from_flash(CALIBRATION, MAGIC_CALIBRATION, 1 << 7, 0x44, to, 4)
}

/// The MAC address.
#[inline(never)]
pub unsafe extern "C" fn flash_mac(to: *mut u8) -> i32 {
    from_flash(WIFI, MAGIC_WIFI, 1 << 1, 0x14, to, 6)
}
