// SPDX-License-Identifier: MIT
//! From the boot ROM to the main loop.
//!
//! What the vendor's functions did for another chip, another
//! host interface, or a console is not here. The RF's part is `rfstart`.

use crate::data::place;
use crate::tables::TxGain;
use crate::{
    config, efuse, gpio, kernel, log, mainloop,
    mem::{rd16, rd32, rd8, reg_rd, reg_wr, wr32, wr8},
    mm, phy, pktmem, pmu, rfstart, sdio, timer, vectors, vendor,
};

// ---- the vendor's memory

/// Its zero-initialised data.
const BSS: usize = 0x0018_2198;
const BSS_END: usize = 0x0019_aec4;
/// The end of what the stack may take.
const STACK_END: usize = 0x0019_ec00;
/// "This is the M4"; bytes 2 and 3 of the chip id register.
const IS_M4: usize = 0x0018_2378;
const REVISION: usize = 0x0018_237c;
const STRAPS: usize = 0x0018_237d;
/// Byte 3's bits: a 26 MHz crystal (40 without), 240 MHz for the core (120
/// without) [I], and one that goes to the RF [I].
const STRAP_26_MHZ: u32 = 1 << 2;
const STRAP_FAST: u32 = 1 << 3;
const STRAP_RF: u32 = 1 << 4;
/// The crystal in Hz and in MHz.
const CRYSTAL_HZ: usize = place!(crystal_hz);
const CRYSTAL_MHZ: usize = place!(crystal_mhz);
/// The processor's clock and its peripherals', Hz.
const CPU_HZ: usize = place!(cpu_hz);
const PERIPHERAL_HZ: usize = place!(peripheral_hz);
/// i8: the version of the factory's calibration, -1 without one.
const FACTORY_VERSION: usize = 0x0018_22b4;
/// {u8 "set", u8 MHz}: the MAC core's clock.
const CORE_CLOCK: usize = 0x0018_2198;
/// Timeouts of the configuration, for `txreset`.
const TIMEOUTS_FROM: usize = place!(config.timeouts);
const TIMEOUTS: usize = 0x0018_2938;

/// A phase for the SDIO clock from the configuration, or "none".
const SDIO_PHASE: usize = place!(config.sdio_phase);
const NO_PHASE: u32 = 0x8000_0000;

/// The host's table: magic, pairs, magic, how many; four blocks to copy.
const HOST_TABLE: usize = 0x0017_4000;
const HOST_MAGIC: [u32; 2] = [u32::from_le_bytes(*b"PTCH"), u32::from_le_bytes(*b"HCTP")];
const HOST_PAIRS_MOST: u32 = 64;

// ---- registers

const FPU_ACCESS: usize = 0xe000_ed88;
const NVIC_IPR: usize = 0xe000_e400;
/// Clocks: which PLL runs the processor and through what; divider.
const CLOCK_SOURCE: usize = 0x4050_0010;
const CLOCK_BOOT: usize = 0x4050_001c;
const CLOCK_DIVIDER: usize = 0x4050_0020;
const CLOCK_PLL: usize = 0x4050_0024;
const PERIPHERAL_DIVIDER: usize = 0x4010_0024;
/// The power domains: requests, state.
const POWER: usize = 0x4050_6000;
const POWER_STATE: usize = 0x4050_6030;
/// The supply of the core and its clock [I].
const CORE_PLL: usize = 0x4058_0008;
const FINE_TRIM: usize = 0x4050_9008;
const FRONT_END: usize = 0x4034_50e0;

/// How long a power domain is waited for, µs. (The vendor waited for ever.)
const POWER_LIMIT: u32 = 100_000;

unsafe fn change(reg: usize, clear: u32, put: u32) {
    reg_wr(reg, reg_rd(reg) & !clear | put);
}

unsafe fn or(reg: usize, bits: u32) {
    change(reg, 0, bits);
}

unsafe fn isb() {
    core::arch::asm!("isb", options(nostack, preserves_flags));
}

/// The rest of the start; never returns.
pub unsafe fn run(chip_id: u32) -> ! {
    let mut p = BSS;
    while p < BSS_END {
        wr32(p as *mut u8, 0, 0);
        p += 4;
    }
    vectors::install();
    or(FPU_ACCESS, 0x00f0_0000);
    core::arch::asm!("dsb", "isb", options(nostack, preserves_flags));
    for i in 0..22 {
        reg_wr(NVIC_IPR + 4 * i, 0xffff_ffff);
    }
    wr32(IS_M4 as *mut u8, 0, 1);
    chip(chip_id);
    cpu_clock();
    host_table();

    memory();
    // the clock of the host interface [I]
    change(0x4050_0058, 1, 0);
    or(0x4024_1050, 1);
    change(0x4024_1050, 2, 0);
    mailboxes();
    for i in 0..6 {
        wr32(TIMEOUTS as *mut u8, 4 * i, rd32(TIMEOUTS_FROM as *mut u8, 4 * i));
    }
    platform();
    core_clock();
    vectors::enable();

    config::init();
    mm::init();
    kernel::init();
    log::event("started", &[chip_id, rd32(CPU_HZ as *mut u8, 0), reg_rd(vendor::REG_TIME)]);
    pktmem::init();
    sdio::init();
    mainloop::mainloop_entry()
}

/// What the chip id register says of the board.
unsafe fn chip(id: u32) {
    let straps = id >> 24;
    wr8(STRAPS as *mut u8, 0, straps as u8);
    wr8(REVISION as *mut u8, 0, (id >> 16) as u8);
    if straps & STRAP_26_MHZ != 0 {
        wr32(CRYSTAL_HZ as *mut u8, 0, 26_000_000);
        wr32(CRYSTAL_MHZ as *mut u8, 0, 26);
    }
    if straps & STRAP_RF == 0 {
        change(0x4050_900c, 0x4000, 0);
    }
}

/// The processor's clock, from the registers.
#[inline(never)]
pub unsafe extern "C" fn cpu_clock() {
    // the PLL's dividers by four bits; bit 7: twice the PLL
    const DIVIDERS: [u8; 16] = [24, 16, 12, 8, 7, 6, 0x8b, 5, 0x89, 4, 0x87, 3, 0x85, 2, 24, 1];
    let source = reg_rd(CLOCK_SOURCE);
    let hz = if source & 2 != 0 {
        let d = DIVIDERS[(reg_rd(CLOCK_PLL) & 0xf) as usize] as u32;
        let pll = if source & 4 != 0 { 320_000_000 } else { 480_000_000 };
        (pll << (d >> 7)) / (d & 0x7f)
    } else {
        rd32(CRYSTAL_HZ as *mut u8, 0) << 1
    };
    let hz = divide(hz, reg_rd(CLOCK_DIVIDER) & 0xff);
    wr32(CPU_HZ as *mut u8, 0, hz);
    wr32(PERIPHERAL_HZ as *mut u8, 0, divide(hz, reg_rd(PERIPHERAL_DIVIDER) & 0xff));
}

/// As the processor's instruction does it: by 0 gives 0.
fn divide(a: u32, b: u32) -> u32 {
    a.checked_div(b).unwrap_or(0)
}

/// The words of the configuration that the host's loader changes: a table of
/// (address, value) it leaves behind (`aicwifi_patch_config` in the vendor's
/// driver).
#[inline(never)]
pub unsafe extern "C" fn host_table() {
    let t = HOST_TABLE as *mut u8;
    let (pairs, count) = (rd32(t, 4), rd32(t, 12));
    if rd32(t, 0) != HOST_MAGIC[0] || rd32(t, 8) != HOST_MAGIC[1] || pairs & 3 != 0 {
        log::event("host_table_none", &[rd32(t, 0)]);
        return;
    }
    if count > HOST_PAIRS_MOST {
        log::event("host_table_long", &[count]);
        return;
    }
    for i in 0..count as usize {
        let pair = (pairs as usize + 8 * i) as *mut u8;
        wr32(rd32(pair, 0) as *mut u8, 0, rd32(pair, 4));
    }
    // It could have blocks of code copied as well; the loader has none.
    let blocks = (0..4).filter(|i| rd32(t, 0x30 + 4 * i) != 0).count() as u32;
    log::event("host_table", &[count, blocks]);
}

/// Where the arrays go whose length the configuration gives: for each of five
/// queues how many A-MPDUs may be under way, and an eighth of it, three at
/// least, as descriptors; the frames' descriptors behind the vendor's data,
/// their hardware parts and the A-MPDUs' in the shared RAM.
#[inline(never)]
pub unsafe extern "C" fn memory() {
    const HOST_CFG: *mut u8 = vendor::HOST_CFG as *mut u8;
    const LIMITS: *mut u8 = 0x0018_2390 as *mut u8;
    const COUNTS: *mut u8 = place!(config.ampdu_counts) as *mut u8;
    const AMPDUS: *mut u8 = 0x0017_668c as *mut u8;
    const FRAMES: *mut u8 = 0x0018_9100 as *mut u8;
    const FRAMES_HARDWARE: *mut u8 = 0x0017_724c as *mut u8;
    const SHARED: usize = 0x0017_9718;
    const OURS: usize = 0x0017_e678;
    const FRAME: usize = 0x58;
    const FRAME_HARDWARE: usize = 0x50;
    const AMPDU: usize = 0x168;
    let frames = rd16(HOST_CFG, 8) as usize + 1;
    wr32(FRAMES, 0, BSS_END as u32);
    wr32(FRAMES_HARDWARE, 0, SHARED as u32);
    let mut at = SHARED + frames * FRAME_HARDWARE;
    for i in 0..5 {
        let limit = rd32(HOST_CFG, 0x24 + 4 * i);
        let count = (limit >> 3).max(3);
        wr32(LIMITS, 4 * i, limit);
        wr32(COUNTS, 4 * i, count);
        wr32(AMPDUS, 4 * i, at as u32);
        at += count as usize * AMPDU;
    }
    if BSS_END + frames * FRAME > STACK_END || at > OURS {
        log::event("memory_overlap", &[(BSS_END + frames * FRAME) as u32, at as u32]);
    }
}

/// The hardware between the processors: semaphores and mailboxes [I].
#[inline(never)]
pub unsafe extern "C" fn mailboxes() {
    const M: usize = 0x4003_5000;
    reg_wr(M + 8, 0x00cc_0000);
    reg_wr(M + 0xc, 0x00cc_0000);
    for field in [0x30, 0xc0, 0x3000, 0xc000] {
        change(M + 0x18, field, 0);
    }
    reg_wr(M + 8, 0x0800_0000);
    reg_wr(M + 0xc, 0x0800_0000);
    change(M + 0x18, 0x00c0_0000, 0);
}

/// Power, clocks, lines, then the RF's part.
#[inline(never)]
pub unsafe extern "C" fn platform() {
    let straps = rd8(STRAPS as *mut u8, 0) as u32;
    change(POWER + 0x50, 0x4_0000, 0);
    reg_wr(0x4050_0100, 8);
    change(POWER + 8, 0x1_8000, 0);
    isb();
    change(POWER + 8, 0x4_0000, 0x2_0000);
    let from = reg_rd(vendor::REG_TIME);
    while reg_rd(POWER_STATE) & 0x22 != 2 {
        if reg_rd(vendor::REG_TIME).wrapping_sub(from) > POWER_LIMIT {
            log::event("power_timeout", &[reg_rd(POWER_STATE)]);
            break;
        }
    }
    change(POWER + 8, 0x800, 0x1_8401);
    reg_wr(0x4058_0010, 6);
    or(POWER + 0x54, 0x80);
    reg_wr(0x4050_0144, 0x10);
    or(POWER, 0x80);
    or(POWER, 8);
    or(POWER + 0x54, 8);
    gpio::init();
    or(POWER, 0x10);
    or(POWER + 0x54, 0x10);
    change(0x4050_0058, 0x3e, 0);
    or(0x4050_0058, 0x26);
    front_end();

    or(POWER + 0x50, 0x4_0000);
    change(CLOCK_BOOT, 0x100, 0);
    change(POWER + 0x24, 0xff, 0x60);
    change(POWER + 0x24, 0xff00, 0xdf00);
    timer::start_clock();
    reg_wr(0x4003_5000, 0x0200_0000);

    let slow = rd8(REVISION as *mut u8, 0) & 0xc0 == 0xc0 && straps & STRAP_FAST == 0;
    if reg_rd(0x4050_0150) & 0x2_0000 != 0 {
        reg_wr(0x4050_0064, 0x103);
    } else {
        let v = if slow { 0x0014_0050 } else { 0x0014_0078 };
        reg_wr(CORE_PLL, v);
        isb();
        reg_wr(CORE_PLL, v | 0x8000_0000);
        isb();
        reg_wr(0x4050_0064, 0x102);
    }
    if slow {
        or(CLOCK_SOURCE, 4);
    }
    or(CLOCK_SOURCE, 2);
    cpu_clock();

    pmu::start();
    rfstart::supply_core();
    let phase = rd32(SDIO_PHASE as *mut u8, 0);
    if phase != NO_PHASE {
        sdio::phase_set(phase);
    }
    rfstart::supply_rf();
    rfstart::registers();
    crystal();
    tx_offsets();
    rf_tables();
    amplifiers();
}

/// The radio's front end shared with Bluetooth or not: the configuration
/// says whether it may be (byte 1 of the image's low-power word), and the
/// power state whether the other side is up [I].
unsafe fn front_end() {
    const ALLOWED: *mut u8 = place!(config.coex) as *mut u8;
    const SETTING: *mut u8 = place!(config.front_end) as *mut u8;
    const COEXISTENCE: *mut u8 = 0x0018_2978 as *mut u8;
    let shared = rd8(ALLOWED, 0) != 0 && reg_rd(POWER_STATE) & 0x40 == 0 && reg_rd(POWER_STATE) & 4 != 0;
    if shared {
        wr8(COEXISTENCE, 0, 1);
        reg_wr(FRONT_END, rd32(SETTING, 0) | 0x0200_0000);
        or(0x4050_0038, 0x10);
    } else {
        reg_wr(FRONT_END, rd32(SETTING, 0));
    }
}

/// The crystal's trim, coarse in the PMU and fine in the RF. Without a value
/// the middle, and the fine part as it is.
#[inline(never)]
pub unsafe extern "C" fn crystal() {
    const MIDDLE: u8 = 15;
    let (mut coarse, mut fine) = (None, None);
    let mut v = [0u8; 4];
    if efuse::in_efuse() {
        if efuse::trim(v.as_mut_ptr()) < 2 {
            coarse = Some(v[0]);
        }
        if efuse::trim_fine(v.as_mut_ptr()) < 2 {
            fine = Some(v[0]);
        }
    } else if efuse::flash_trim(v.as_mut_ptr()) == 0 {
        coarse = Some(v[0]);
        fine = Some(v[1]);
    }
    let to = coarse.unwrap_or(MIDDLE).min(31) as u32;
    pmu::crystal(to);
    if let Some(f) = fine {
        change(FINE_TRIM, 0x00fc_0000, (f.min(63) as u32) << 18);
    }
    log::event("crystal", &[to, fine.map_or(u32::MAX, |f| f as u32)]);
}

/// The TX power's offsets that were measured in the factory, into the tables
/// `phy::tx_level` reads; "there are some"; the calibration's version there
/// (-1: none).
#[inline(never)]
pub unsafe extern "C" fn tx_offsets() {
    let given = phy::EFUSE_OFFSETS as *mut u8;
    let t24 = phy::OFFSETS_24 as *mut i8;
    let t5 = phy::OFFSETS_5 as *mut i8;
    let mut extra = [0i8; 2];
    let version;
    if efuse::in_efuse() {
        let mut any = false;
        for row in 0..3 {
            any |= efuse::offsets_24(row, t24.add(3 * row as usize)) != 0x222;
        }
        if !any {
            for third in 0..3 {
                let mut v = 0;
                if efuse::offset_24(third, &mut v) < 2 {
                    for row in 0..3 {
                        t24.add(third as usize + 3 * row).write(v);
                    }
                }
            }
        }
        let mut any5 = false;
        for row in 0..3 {
            any5 |= efuse::offsets_5(row, t5.add(6 * row as usize)) != 0x22_2222;
        }
        if !any5 {
            // four parts of the band, over the tables' six
            for (part, sixths) in [0..2, 2..3, 3..5, 5..6].into_iter().enumerate() {
                let mut v = 0;
                if efuse::offset_5(part as u32, &mut v) < 2 {
                    for i in sixths {
                        for row in 0..3 {
                            t5.add(i + 6 * row).write(v);
                        }
                    }
                }
            }
        }
        if any || any5 {
            wr8(given, 0, rd8(given, 0) | 1);
        }
        version = 31 - efuse::last_word().leading_zeros() as i32;
        efuse::extra_24(&mut extra[0]);
        efuse::extra_5(&mut extra[1]);
    } else {
        let mut v = [0i8; 20];
        if efuse::flash_offsets_24(v.as_mut_ptr().cast()) == 0 {
            core::ptr::copy(v.as_ptr(), t24, 9);
            wr8(given, 0, rd8(given, 0) | 1);
            extra[0] = v[9];
        }
        if efuse::flash_offsets_5(v.as_mut_ptr().cast()) == 0 {
            core::ptr::copy(v.as_ptr(), t5, 18);
            wr8(given, 0, rd8(given, 0) | 1);
            extra[1] = v[18];
        }
        version = if efuse::flash_extra(v.as_mut_ptr().cast()) == 0 { v[0] as i32 } else { -1 };
    }
    wr8(FACTORY_VERSION as *mut u8, 0, version as u8);
    wr8(phy::EXTRA_24 as *mut u8, 0, extra[0] as u8);
    wr8(phy::EXTRA_5 as *mut u8, 0, extra[1] as u8);
    log::event("tx_offsets", &[rd8(given, 0) as u32 & 1, version as u32, extra[0] as u32, extra[1] as u32]);
}

/// The gain tables into the RF, the clock's duty for both of the converters'
/// clocks, the first tables of the predistortion.
#[inline(never)]
pub unsafe extern "C" fn rf_tables() {
    /// Six tables of 32 words, each to its place in a record of 0x180.
    const DPD_FROM: usize = place!(tx_gain_5_third);
    const DPD_TO: usize = place!(tx_gain_5) + 2 * size_of::<TxGain>();
    change(0x4034_4084, 0x38, 0);
    phy::first_tables();
    phy::clock_320();
    rfstart::clock_duty(2);
    phy::clock_280(0, 1);
    rfstart::clock_duty(1);
    phy::clock_280(0, 0);
    for i in 0..6 {
        for w in 0..32 {
            let v = rd32((DPD_FROM + 0x80 * i) as *mut u8, 4 * w);
            wr32((DPD_TO + 0x180 * i) as *mut u8, 4 * w, v);
        }
    }
    wr32(phy::TX_GAIN_24 as *mut u8, 0, place!(tx_gain_24) as u32);
    // (the vendor then took bits out of the predistortion's records by six
    // masks of the configuration, which take nothing out)
    or(0x4032_0440, 0x0800_0000);
}

/// The efuse's offsets are of a module that was measured, but not by a
/// calibration of the kind that has a version [I].
pub unsafe fn measured_without_version() -> bool {
    rd8(phy::EFUSE_OFFSETS as *mut u8, 0) & 1 != 0 && (rd8(FACTORY_VERSION as *mut u8, 0) as i8) < 0
}

/// The amplifiers' current, to a target that follows the temperature.
#[inline(never)]
pub unsafe extern "C" fn amplifiers() {
    /// mA, at 35 °C.
    const TARGET: i32 = 120;
    const NO_CURRENT: u32 = 1 << 13;
    if rd32(phy::CFG_OVER_EFUSE as *mut u8, 0) & NO_CURRENT != 0 {
        return;
    }
    let degrees = rfstart::temperature();
    let target = TARGET + (degrees - 35) * 3 / 4;
    let five = rfstart::current_to_5(target + 25);
    if measured_without_version() {
        change(0x4034_4030, 0x78, 0x40);
        change(0x4034_4034, 0x7_8000, 0x4_0000);
    }
    let two = rfstart::current_to_24(target);
    log::event("amplifiers", &[degrees as u32, target as u32, five as u32, two as u32]);
}

/// The MAC core's clock and the PHY's: for this chip (HE, not the fast one)
/// 120 MHz both, whatever the channel's width.
#[inline(never)]
pub unsafe extern "C" fn core_clock() {
    wr32(CORE_CLOCK as *mut u8, 4, 0);
    reg_wr(0x4034_006c, 120);
    wr32(CORE_CLOCK as *mut u8, 0, 120 << 8 | 0xff);
}
