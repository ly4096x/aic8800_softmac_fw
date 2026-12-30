// SPDX-License-Identifier: MIT
//! The power management unit's registers (0x7000xxxx, 0x500xxxxx), which the
//! processor reaches only through three functions of the boot ROM, and what is
//! set there at start. The Bluetooth side uses them too: a hardware semaphore
//! goes around each access.

use crate::{mem::vendor_critical, phy};

/// Where the ROM has the pointers to its functions: (address), (address,
/// value), (address, value, mask).
const ROM_READ: usize = 0x1b0;
const ROM_WRITE: usize = 0x1b4;
const ROM_CHANGE: usize = 0x1b8;
/// The semaphore: read as not 0, it is ours; a 1 written gives it back.
const LOCK: usize = 0x4003_505c;

/// `f` with the semaphore; interrupts masked. (The vendor's functions take
/// an argument for "without"; nobody had a use for it.)
unsafe fn locked<R>(f: impl FnOnce() -> R) -> R {
    vendor_critical(|| {
        phy::take(LOCK);
        let r = f();
        phy::give(LOCK);
        r
    })
}

unsafe fn rom(at: usize) -> usize {
    (at as *const usize).read_volatile()
}

#[inline(never)]
pub unsafe extern "C" fn read(addr: u32) -> u32 {
    // SAFETY: the ROM's function, a Thumb address in its table; so below
    let f: unsafe extern "C" fn(u32) -> u32 = core::mem::transmute(rom(ROM_READ));
    locked(|| f(addr))
}

#[inline(never)]
pub unsafe extern "C" fn write(addr: u32, value: u32) {
    let f: unsafe extern "C" fn(u32, u32) = core::mem::transmute(rom(ROM_WRITE));
    locked(|| f(addr, value))
}

#[inline(never)]
pub unsafe extern "C" fn change(addr: u32, value: u32, mask: u32) {
    let f: unsafe extern "C" fn(u32, u32, u32) = core::mem::transmute(rom(ROM_CHANGE));
    locked(|| f(addr, value, mask))
}

/// (address, value, mask) in order. What the bits are is not known but for the
/// supplies'.
const START: [(u32, u32, u32); 23] = [
    (0x7000_0000, 0x0000_0100, 0x0000_0108),
    (0x7000_0008, 0x0800_0000, 0x0800_0000),
    (0x7000_1040, 0x0001_8535, 0x0003_ffff),
    (0x7000_103c, 0x0050_8014, 0x007f_801f),
    (0x7000_10a0, 0x0000_0a00, 0x0000_0a00),
    (0x7000_2144, 0x0000_00ff, 0x0000_00ff),
    (0x7000_1030, 0x0000_0000, 0x0600_0000),
    (0x7000_1098, 0x0000_0000, 0x0600_0000),
    (0x7000_1034, 0x0000_0000, 0x000f_0000),
    (0x7000_21d0, 0x0000_0060, 0x0000_0060),
    (0x7000_1038, 0x0000_0100, 0x0000_0100),
    (0x7000_102c, 0x1c00_0000, 0x1c00_0000),
    (0x7000_216c, 0x0000_0068, 0x0000_00fc),
    (0x7000_10a8, 0x0000_0006, 0x0000_0066),
    (0x7000_1024, 0x0000_0140, 0x0000_03e0),
    (0x7000_1084, 0x8380_0000, 0x9f80_0000),
    (0x7000_1044, 0x0040_0000, 0x00f0_0000),
    (0x7000_21c4, 0x0000_0024, 0x0000_003f),
    (0x7000_1028, 0x0000_0000, 0x0000_003c),
    (0x7000_21cc, 0x0000_0000, 0x0000_0100),
    (0x7000_2190, 0x0000_0800, 0x0000_3f00),
    (0x7000_1000, 0x0000_0001, 0x0000_0001),
    (0x7000_2130, 0x0000_0010, 0x0000_0010),
];
/// Then, for a chip on SDIO: two whole words, and more fields.
const START_SDIO: [(u32, u32); 2] = [(0x7000_1014, 0x21eb_ed0e), (0x7000_1010, 0x0829_b800)];
const START_SDIO_FIELDS: [(u32, u32, u32); 7] = [
    (0x7000_1000, 0x0010_0000, 0x0010_0000),
    (0x7000_1008, 0x0000_0002, 0x0000_001f),
    (0x7000_21dc, 0x0000_0001, 0x0000_0001),
    (0x7000_21cc, 0x0000_0100, 0x0000_0100),
    (0x7000_2190, 0x0000_2000, 0x0000_3f00),
    (0x7000_1030, 0x0024_0000, 0x00fc_0000),
    (0x7000_1000, 0x0000_0100, 0x0000_0100),
];

unsafe fn changes(list: &[(u32, u32, u32)]) {
    for &(addr, value, mask) in list {
        change(addr, value, mask);
    }
}

#[inline(never)]
pub unsafe extern "C" fn start() {
    changes(&START);
    for (addr, value) in START_SDIO {
        write(addr, value);
    }
    changes(&START_SDIO_FIELDS);
}

/// The crystal's load capacitance, 0-31.
#[inline(never)]
pub unsafe extern "C" fn crystal(trim: u32) {
    change(0x7000_101c, trim << 11 & 0xf800, 0xf800);
}

/// A bit cleared before the main loop [I: "a restart was asked for"]. (The
/// unit's watchdog, is not set up: the configuration has no time for it.)
pub unsafe fn started() {
    change(0x7000_1408, 0, 2);
}
