// SPDX-License-Identifier: MIT
//! The first words of the image: what the boot ROM and the host's loader look
//! for. The ROM ("auto boot") jumps to what the second word says; the loader
//! (`aic8800_bsp`, `aicwifi_patch_config_8800d80`) reads the version, where
//! the configuration is, and where it may leave a table of changes to it.

use crate::data::place;

const WORDS: usize = 0x1ac / 4;
/// The version the vendor's firmware has here, 6.9.1.1; above 6.9.1.0 the
/// loader takes the place for its table from `CHANGES`.
const VERSION: u32 = 0x0609_0101;
/// "WFFW"; nothing we know of reads it.
const MAGIC: u32 = u32::from_le_bytes(*b"WFFW");
/// The loader's table (`start::host_table`): what describes it, and its
/// (address, value) pairs. The second is in the MAC's shared memory, which is
/// laid out after the table was read.
const TABLE: u32 = 0x0017_4000;
const CHANGES: u32 = 0x0017_9718;

extern "C" {
    fn _start();
}

#[repr(C)]
struct Head {
    stack: u32,
    entry: unsafe extern "C" fn(),
    _0: [u32; 5],
    version: u32,
    magic: u32,
    _1: [u32; 0x198 / 4 - 9],
    config: u32,
    _2: u32,
    table: u32,
    changes: u32,
    _3: u32,
}

#[used]
#[link_section = ".head"]
static HEAD: Head = Head {
    stack: crate::vectors::STACK_TOP,
    entry: _start,
    _0: [0; 5],
    version: VERSION,
    magic: MAGIC,
    _1: [0; 0x198 / 4 - 9],
    config: place!(config) as u32,
    _2: 0,
    table: TABLE,
    changes: CHANGES,
    _3: 0,
};

const _: () = {
    assert!(size_of::<Head>() == 4 * WORDS);
    assert!(core::mem::offset_of!(Head, version) == 0x1c);
    assert!(core::mem::offset_of!(Head, config) == 0x198);
    assert!(core::mem::offset_of!(Head, table) == 0x1a0);
};
