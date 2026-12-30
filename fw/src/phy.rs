// SPDX-License-Identifier: MIT
//! The channel switch in the MAC's timing, the modem and the RF, and the TX
//! power.
//!
//! Every write is the vendor's, in its order (all of them were compared in an
//! emulator, on every channel). What is different and does not
//! show in the writes:
//! - whole numbers of 64 bits where the vendor computes in double;
//! - a semaphore is waited for with a limit and a line in the log, not for
//!   ever;
//! - the calibration the vendor could do at a switch is left out: it hung on
//!   two tasks of the upper MAC that are gone, and never ran here.
//!
//! The calibration at start (`rfcal`, `rfcaltx`) reads the pointers to the
//! tables in use that a switch leaves in `data`.

use crate::{
    data::{self, place},
    log,
    mem::{rd32, rd8, reg_rd, reg_wr, wr32, wr8},
    tables::{self, Dc, TxGain},
    vendor,
};
use core::arch::asm;
use core::mem::offset_of;

// ---- registers; those that only appear in a table of steps are named there by address

const MAC_BAND: usize = 0x4032_004c;
const MAC_POWER: usize = 0x4032_00a0;
/// Bits 18-27: the receiver's delay in clocks [I].
const MAC_RX_DELAY: usize = 0x4032_00e4;
/// The same for a 240 MHz clock, bits 20-29.
const MAC_RX_DELAY_240: usize = 0x4032_00ec;
/// SIFS and what goes with it, 2.4 and 5 GHz [I].
const MAC_SIFS_24: usize = 0x4032_00f4;
const MAC_SIFS_5: usize = 0x4032_00f8;
const MAC_SIFS_LESS_DELAY: usize = 0x4032_00fc;
const MAC_WIDTH: usize = 0x4032_0310;
const MAC_RADAR: usize = 0x4032_0324;
const MAC_INT_ACK: usize = 0x4032_8064;
const MAC_INT_MASK: usize = 0x4032_8068;
/// The interrupt that is off during a switch.
const MAC_INT_SWITCH: u32 = 4;

const MODEM_RATE: usize = 0x4033_0800;
const MODEM_FILTER: usize = 0x4033_0804;
const MODEM_BAND: usize = 0x4033_0820;
const MODEM_WIDTH: usize = 0x4033_0824;
const MODEM_CLOCK_RATIO: usize = 0x4033_084c;
const MODEM_PRIMARY: usize = 0x4033_0850;
const MODEM_WIDTH_GAIN: usize = 0x4033_088c;
const MODEM_CARRIER_RATIO: usize = 0x4033_08ec;
const AGC_SIDE: usize = 0x4033_b080;
const AGC_ANTENNA_LOSS: usize = 0x4033_b300;
const AGC_CONTROL: usize = 0x4033_b390;
const AGC_RADAR_INT: usize = 0x4033_b414;
const DFE_RATES: usize = 0x4034_0008;
const DFE_CLOCKS: usize = 0x4034_0010;
const DFE_RADAR: usize = 0x4034_0014;
const DFE_RESET: usize = 0x4034_0018;

const SYN_DIVIDER: usize = 0x4034_2010;
const SYN_CHANNEL: usize = 0x4034_201c;
const RESAMPLER_STEP: usize = 0x4034_2054;
const RESAMPLER_RATE: usize = 0x4034_2058;
const DPD_DONE: usize = 0x4034_20c8;
const SYN_CONTROL: usize = 0x4034_2148;
const SYN_START: usize = 0x4034_2184;
const SAMPLE_CLOCK: usize = 0x4034_21d4;
const TX_GAIN_CONTROL: usize = 0x4034_2248;
const TX_GAIN_IN_HAND: u32 = 1 << 26;
const TX_SCALE: usize = 0x4034_224c;
const DFE_MODE: usize = 0x4034_226c;
const DPD_PORT: usize = 0x4034_2274;
const DPD_DATA: usize = 0x4034_2280;
const DPD_PAGE: usize = 0x4034_22c4;
const TX_GAIN_TABLE: usize = 0x4034_2400;
const DPD_TABLE: usize = 0x4034_2600;
const RF_BAND: usize = 0x4034_3050;
const RF_MODE: usize = 0x4034_3004;
const RF_38: usize = 0x4034_4038;
const RF_70: usize = 0x4034_4070;
const RF_74: usize = 0x4034_4074;
const RF_84: usize = 0x4034_4084;
const RF_88: usize = 0x4034_4088;
const RF_TABLE_PORT: usize = 0x4034_4094;
/// The RF's tables, open to the CPU only through the port: DC offsets and
/// filters, five words an entry 0x20 apart; RX gain, three words 0x10 apart.
pub const RF_DC_TABLE: usize = 0x4034_6000;
pub const RF_GAIN_TABLE: usize = 0x4034_6c00;

const CLOCK_START: usize = 0x4050_9000;
const CLOCK_MULTIPLIER: usize = 0x4050_900c;
pub const CLOCK_DUTY: usize = 0x4050_9010;
pub const CLOCK_IN_USE: usize = 0x4050_902c;
const CLOCK_SELECT: usize = 0x4050_9030;

/// Shared with the Bluetooth side [I]: bit 1 tells it our band.
const COEX_BAND: usize = 0x4003_5094;
/// Semaphores [I: against the Bluetooth side]: a read that gives something
/// other than 0 has taken it, a write of 1 gives it back.
pub const LOCK_CLOCK: usize = 0x4003_5240;
pub const LOCK_TABLES: usize = 0x4003_5248;
/// How long a semaphore is waited for, microseconds.
const LOCK_LIMIT: u32 = 100_000;

// ---- the state and the tables

/// The channel set last, ten bytes as `set_channel` takes them.
const CHANNEL: usize = 0x0018_272c;
/// The core's clock, MHz: 120 on our chip, 240 when bit 3 of the chip id's
/// third byte is set.
const CORE_CLOCK: usize = 0x0018_2199;
const CHIP_ID: usize = 0x0018_237d;
pub const EXTERNAL_FRONT_END: usize = 0x0018_2979;
/// The crystal, MHz.
const CRYSTAL: usize = place!(crystal_mhz);
/// The multiplier's duty cycle: at 280 MHz on 2.4 and on 5 GHz, at 320 MHz.
pub const DUTY: usize = 0x0018_2700;
/// Where the pointers to the two RX gain tables of 2.4 GHz are.
const GAIN_24: [usize; 2] = [place!(gain_24), place!(gain_24) + size_of::<data::Gains<1>>()];
const DC_24_20: usize = place!(dc_24);
const DC_24_40: usize = place!(dc_24) + size_of::<Dc>();
/// What calibration measured of the DC offsets of 2.4 GHz: per MHz, 20 f32
/// for I and for Q; and whether it has.
pub const DC_SLOPE_I: usize = 0x0018_21a0;
pub const DC_SLOPE_Q: usize = 0x0018_21f4;
pub const DC_SLOPES_VALID: usize = 0x0018_21f0;
/// Which of the three sets of DC offsets of 5 GHz the RF holds.
const DC_SET: usize = 0x0018_22bc;
/// The sets (the third lies in front), and in each a table for 20, 40 and
/// 80 MHz.
const DC_5: [usize; 3] = [data::dc_5(1, 0) as usize, data::dc_5(2, 0) as usize, data::dc_5(0, 0) as usize];
const DC_5_NEXT_WIDTH: usize = size_of::<Dc>();
/// Pointers for the calibration: the DC tables in use at 20, 40 and 80 MHz,
/// the RX gain tables in use on 5 GHz.
const DC_5_USED: [usize; 3] = [place!(dc_5_used) + 8, place!(dc_5_used) + 4, place!(dc_5_used)];
const GAIN_5_USED: [usize; 3] = [place!(gain_5_low.used), place!(gain_5_high.used), place!(gain_5_top_used)];
/// Where the pointer to the TX gain table of 2.4 GHz is; the tables of 5 GHz.
pub const TX_GAIN_24: usize = 0x0018_2740;
const TX_GAIN_5: usize = place!(tx_gain_5);
const TX_GAIN_5_NEXT: usize = 3 * size_of::<TxGain>();
/// The predistortion, one record for 2.4 GHz and one a sub-band of 5 GHz.
const DPD: usize = place!(predistortion);
const DPD_NEXT: usize = size_of::<data::Predistortion>();
/// Where a record has its table and the corrections `rfcaltx` finds.
const DPD_WORDS: usize = offset_of!(data::Predistortion, curves);
pub const CORRECTIONS: usize = offset_of!(data::Predistortion, corrections);

//  signed bytes: levels in dB(m), offsets in half dB
pub const LEVELS_VALID: usize = place!(config.levels.valid);
const LEVELS_24: [usize; 3] = [place!(config.levels.legacy_24), place!(config.levels.vht_24), place!(config.levels.he_24)];
const LEVELS_5: [usize; 3] = [place!(config.levels.legacy_5), place!(config.levels.vht_5), place!(config.levels.he_5)];
/// "The offsets are the host's", in front of them; the efuse has given some
/// (bit 0); the host's go over those (bit 0).
pub const OFFSETS_VALID: usize = place!(config.offsets_valid);
pub const EFUSE_OFFSETS: usize = 0x0018_22b5;
pub const CFG_OVER_EFUSE: usize = place!(config.power_flags);
pub const OFFSETS_24: usize = place!(config.offsets_24);
pub const OFFSETS_5: usize = place!(config.offsets_5);
pub const ADJUST: usize = place!(config.adjust_valid);
const ADJUST_24: usize = place!(config.adjust_24);
const ADJUST_5: usize = place!(config.adjust_5);
const TEMPERATURE_24: usize = 0x0018_26ec;
const TEMPERATURE_5: usize = 0x0018_26ef;
pub const EXTRA_24: usize = 0x0018_22b0;
pub const EXTRA_5: usize = 0x0018_22b1;

/// What the switch has done, for `tools/exp-smac.sh phy`.
#[repr(C)]
struct Seen {
    /// Switches made, and calls for the channel that was set already.
    switches: u32,
    same: u32,
    /// Microseconds: the last switch, the longest.
    last: u32,
    longest: u32,
    /// Semaphores that had to be waited for, and given up on.
    waits: u32,
    timeouts: u32,
}

#[used]
static mut SEEN: Seen = Seen { switches: 0, same: 0, last: 0, longest: 0, waits: 0, timeouts: 0 };

// ---- small things

unsafe fn byte(at: usize) -> u32 {
    rd8(at as *mut u8, 0) as u32
}

unsafe fn signed(at: usize) -> i32 {
    rd8(at as *mut u8, 0) as i8 as i32
}

unsafe fn word(at: usize) -> u32 {
    rd32(at as *mut u8, 0)
}

unsafe fn time() -> u32 {
    reg_rd(vendor::REG_TIME)
}

/// `clear` off, then `put` on, in one read and one write.
#[inline(never)]
pub unsafe fn change(reg: usize, clear: u32, put: u32) {
    reg_wr(reg, reg_rd(reg) & !clear | put);
}

/// `change`, as an entry of a table: register, clear, put.
pub struct Step(pub u32, pub u32, pub u32);

pub unsafe fn steps(list: &[Step]) {
    for s in list {
        change(s.0 as usize, s.1, s.2);
    }
}

pub unsafe fn wait_us(us: u32) {
    let start = time();
    while time().wrapping_sub(start) <= us {}
}

/// The vendor's empty loop, `n` times round, in its instructions: how long
/// the RF needs behind it is not known, and a trace of the writes does not
/// show it.
pub unsafe fn spin(n: u32) {
    asm!(
        "2:",
        "nop",
        "subs {n}, {n}, #1",
        "ands.w {n}, {n}, #255",
        "bne 2b",
        n = inout(reg) n => _,
        options(nomem, nostack)
    );
}

pub unsafe fn take(lock: usize) {
    if reg_rd(lock) != 0 {
        return;
    }
    let seen = &raw mut SEEN;
    (*seen).waits += 1;
    let start = time();
    while reg_rd(lock) == 0 {
        if time().wrapping_sub(start) > LOCK_LIMIT {
            (*seen).timeouts += 1;
            log::event("phy_lock", &[lock as u32]);
            return;
        }
    }
}

pub unsafe fn give(lock: usize) {
    reg_wr(lock, 1);
}

/// The sub-band of 5 GHz: TX gain, predistortion, TX power.
pub fn sixth(center: u32) -> usize {
    [5254, 5489, 5574, 5654, 5734].iter().filter(|&&x| center > x).count()
}

/// The third of 2.4 GHz the RF's scales go by.
fn third(center: u32) -> usize {
    [2427, 2442].iter().filter(|&&x| center > x).count()
}

/// The third of 2.4 GHz the TX power goes by.
fn power_third(center: u32) -> usize {
    [2427, 2452].iter().filter(|&&x| center > x).count()
}

// ---- the RF's tables

/// The port of the RF's tables, the CPU's: `gain` the RX gain's, else the DC
/// offsets'.
pub unsafe extern "C" fn table_open(gain: u32) {
    let (a, b, c) = if gain == 0 { (0x10, 0x20, 0x40) } else { (1, 2, 4) };
    change(RF_TABLE_PORT, a, 0);
    spin(50);
    change(RF_TABLE_PORT, b, 0);
    change(RF_TABLE_PORT, 0, c);
    spin(50);
    change(RF_TABLE_PORT, 0, a);
}

/// ... and the RF's again.
pub unsafe extern "C" fn table_close(gain: u32) {
    let (a, b, c) = if gain == 0 { (0x10, 0x20, 0x40) } else { (1, 2, 4) };
    change(RF_TABLE_PORT, c, 0);
    spin(200);
    change(RF_TABLE_PORT, a, 0);
    spin(50);
    change(RF_TABLE_PORT, 0, b);
    spin(50);
    change(RF_TABLE_PORT, 0, a);
}

/// `count` entries from entry `first` on.
pub unsafe extern "C" fn table_load(gain: u32, first: u32, count: u32, from: *const u32) {
    let (table, next, words) = if gain == 0 { (RF_DC_TABLE, 0x20, 5) } else { (RF_GAIN_TABLE, 0x10, 3) };
    take(LOCK_TABLES);
    table_open(gain);
    let mut from = from;
    for entry in first..first + count {
        for k in 0..words {
            reg_wr(table + next * entry as usize + 4 * k, from.read());
            from = from.add(1);
        }
    }
    table_close(gain);
    give(LOCK_TABLES);
}

/// The RAM's copy of the RF's DC offset table `n`: 0 and 1 are 2.4 GHz's at
/// 20 and 40 MHz, 2 to 4 those of 5 GHz at 20, 40 and 80 that are in use.
pub unsafe fn dc_table(n: usize) -> usize {
    match n {
        0 => DC_24_20,
        1 => DC_24_40,
        _ => word(DC_5_USED[n - 2]) as usize,
    }
}

/// The tables the RF starts with: the DC offsets; RX gain of 2.4 GHz, two
/// parts.
pub unsafe fn first_tables() {
    for n in 0..5 {
        table_load(0, 16 * n as u32, 16, dc_table(n) as *const u32);
    }
    for (i, at) in GAIN_24.into_iter().enumerate() {
        table_load(1, 16 * i as u32, 16, word(at) as *const u32);
    }
}

// ---- the TX gain table

/// The table of a channel into the DFE; an odd half dB of a group's offset,
/// which the level of a frame cannot say (`tx_level`), is put in here.
pub unsafe extern "C" fn tx_gain_load(band: u32, center: u32) {
    let (table, offsets, next, temperature, next_temperature, extra) = if band == 0 {
        (word(TX_GAIN_24) as usize, OFFSETS_24 + power_third(center), 3, TEMPERATURE_24, 1, EXTRA_24)
    } else {
        let s = sixth(center);
        (TX_GAIN_5 + TX_GAIN_5_NEXT * s, OFFSETS_5 + s, 6, TEMPERATURE_5 + s / 2, 3, EXTRA_5)
    };
    let old = reg_rd(TX_GAIN_CONTROL);
    reg_wr(TX_GAIN_CONTROL, old | TX_GAIN_IN_HAND);
    for group in 0..3 {
        let from = table + 0x80 * group;
        let to = TX_GAIN_TABLE + 0x80 * group;
        let half = byte(offsets + next * group) + byte(temperature + next_temperature * group) + byte(extra);
        if half & 1 == 0 {
            for i in 0..32 {
                reg_wr(to + 4 * i, word(from + 4 * i));
            }
            continue;
        }
        let full = word(from + 4 * 15);
        for i in (16..32).chain(0..16) {
            let mut v = word(from + 4 * i);
            if v != full {
                // one step up, and half a step down in its fine gain [I]
                v = word(from + 4 * ((i + 1) % 32));
                let fine = v & 0xff;
                let base = if fine <= 0x97 { fine.wrapping_sub(1) & 0xff } else { fine };
                v = v & !0xff | fine.wrapping_sub((base + 10) / 18);
            }
            reg_wr(to + 4 * i, v);
        }
    }
    if band == 0 {
        let e = 0x20 + 0x12 - tables::SCALE_24[3 * third(center) + 1] as usize;
        change(TX_GAIN_TABLE + 4 * e, 1 << 14, 0);
        change(TX_GAIN_TABLE + 4 * (e + 1), 1 << 14, 0);
    }
    reg_wr(TX_GAIN_CONTROL, old & !TX_GAIN_IN_HAND);
}

// ---- the predistortion

/// One of its 24 coefficients.
pub unsafe extern "C" fn dpd_coefficient(index: u32, value: u32) {
    const CLOCK: u32 = 1 << 24;
    let keep = reg_rd(DFE_CLOCKS) & CLOCK;
    change(DFE_CLOCKS, 0, CLOCK);
    change(DPD_PORT, 0, 0x8000);
    change(DPD_PORT, 0x40_0000, 0);
    change(DPD_PORT, 0x20_0000, 0);
    change(DPD_PORT, 0, 0x20_0000);
    reg_wr(DPD_DATA, value);
    change(DPD_PORT, 0x1f << 16, (index & 0x1f) << 16);
    change(DPD_PORT, 0x20_0000, 0);
    change(DPD_PORT, 0, 0x20_0000);
    change(DPD_PORT, 0x8000, 0);
    change(DPD_PORT, 0, 0x40_0000);
    change(DPD_PORT, 0, 0x20_0000);
    change(DFE_CLOCKS, CLOCK, keep);
}

/// Its table (288 words) and coefficients (24).
pub unsafe extern "C" fn dpd_load(table: *const u32, coefficients: *const u32) {
    change(TX_SCALE, 0, 0x100);
    let mut from = table;
    for (page, words) in [128, 128, 32].into_iter().enumerate() {
        change(DPD_PAGE, 3 << 16, (page as u32) << 16);
        for k in 0..words {
            reg_wr(DPD_TABLE + 4 * k, from.read());
            from = from.add(1);
        }
    }
    change(TX_SCALE, 0x100, 0);
    change(DFE_CLOCKS, 0, 1 << 24);
    for k in 0..24 {
        dpd_coefficient(k, coefficients.add(k as usize).read());
    }
    change(DPD_DONE, 2, 0);
}

// ---- the clock multiplier

/// 280 MHz, for `band`; `first`: the multiplier does not run yet, nothing to
/// restart.
pub unsafe extern "C" fn clock_280(first: u32, band: u32) {
    let field = if band == 0 { 14 } else { 7 };
    let old = reg_rd(CLOCK_MULTIPLIER) >> 5 & 0x1f;
    change(CLOCK_MULTIPLIER, 0, 0x18);
    change(CLOCK_MULTIPLIER, 7, 4);
    change(CLOCK_DUTY, 0, 0x8_0000);
    change(CLOCK_DUTY, 0, 0x4_0000);
    change(CLOCK_MULTIPLIER, 0x400, if band == 0 { 0 } else { 0x400 });
    change(CLOCK_DUTY, 0x7f << 10, (byte(DUTY + (band != 0) as usize) & 0x7f) << 10);
    change(CLOCK_MULTIPLIER, 0x1f << 5, field << 5);
    change(CLOCK_SELECT, 2, 0);
    change(CLOCK_SELECT, 0, 1);
    if first == 0 {
        clock_restart(old, field);
    }
}

/// 320 MHz, 5 GHz only.
pub unsafe extern "C" fn clock_320() {
    let old = reg_rd(CLOCK_MULTIPLIER) >> 5 & 0x1f;
    change(CLOCK_DUTY, 0x7f << 10, (byte(DUTY + 2) & 0x7f) << 10);
    change(CLOCK_MULTIPLIER, 0x18, 0x10);
    change(CLOCK_MULTIPLIER, 7, 1);
    change(CLOCK_DUTY, 0x8_0000, 0);
    change(CLOCK_DUTY, 0x4_0000, 0);
    change(CLOCK_MULTIPLIER, 0, 0x400);
    change(CLOCK_MULTIPLIER, 0x1f << 5, 4 << 5);
    change(CLOCK_SELECT, 0, 2);
    change(CLOCK_SELECT, 1, 0);
    clock_restart(old, 4);
}

unsafe fn clock_restart(old: u32, new: u32) {
    if old == new {
        return;
    }
    change(CLOCK_START, 0, 0x80);
    change(CLOCK_START, 0x40, 0);
    asm!(".rept 16", "nop", ".endr", options(nomem, nostack, preserves_flags));
    change(CLOCK_START, 0, 0x40);
    change(CLOCK_START, 0x80, 0);
}

/// The multiplier's clock as its registers have it, MHz.
unsafe fn clock() -> u32 {
    let (a, b) = (reg_rd(CLOCK_MULTIPLIER), reg_rd(CLOCK_DUTY));
    let mut n = a >> 5 & 0x1f;
    if a & 0x400 != 0 {
        n *= 2;
    }
    if b & 0xc_0000 == 0xc_0000 {
        n /= 2;
    }
    if n == 0 {
        // (only when the multiplier was left alone and is off)
        log::event("phy_no_clock", &[a, b]);
        return 280;
    }
    byte(CRYSTAL) * n
}

// ---- what the modem can ----------------------------------------------------

pub unsafe fn he_supported() -> bool {
    reg_rd(MODEM_KIND) & MODEM_HE != 0
}

pub unsafe fn sends_ldpc() -> bool {
    reg_rd(MODEM_KIND) & MODEM_SENDS_LDPC != 0
}

/// Which answered one less.
pub unsafe fn streams() -> u32 {
    reg_rd(MODEM_KIND) >> MODEM_STREAMS & 0xf
}

/// Our association ID, for HE.
#[inline(never)]
pub unsafe extern "C" fn set_aid(aid: u32) {
    reg_wr(HE_AID, reg_rd(HE_AID) & !HE_AID_BITS | aid & HE_AID_BITS);
    reg_wr(HE_AID + 4, reg_rd(HE_AID + 4) & !HE_AID_BITS);
    reg_wr(HE_AID + 8, reg_rd(HE_AID + 8) | HE_AID_BITS);
}

// ---- the start of the modem [step 4]

/// Where the modem has the program of the gain control.
const AGC_MEMORY: usize = 0x4033_a000;
const MODEM_KIND: usize = 0x4033_0000;
const MODEM_VERSION: usize = 0x4033_003c;
/// "Major" in byte 3, "minor" in byte 2: 1.2 on our chip.
const VERSION_KNOWN: u32 = 0x0102;
/// `MODEM_KIND` (`vendor::REG_PHY_VERSION`): HE; it sends LDPC; from bit 8
/// the spatial streams, 4 bits.
const MODEM_HE: u32 = 1 << 21;
const MODEM_SENDS_LDPC: u32 = 1 << 26;
const MODEM_STREAMS: u32 = 8;
/// The association ID the modem looks for in HE signal fields (11 bits), and
/// two more places for one [I]: 0, for everybody, and 2047, for nobody.
const HE_AID: usize = 0x4033_08c0;
const HE_AID_BITS: u32 = 0x7ff;
/// The channel a start tunes to first, before MM's.
const FIRST_CENTER: u32 = 2437;

unsafe fn dfe_reset() {
    reg_wr(DFE_RESET, 0x11);
    wait_us(10);
    reg_wr(DFE_RESET, 0);
    wait_us(10);
}

/// The gain control's program and a first TX gain table; the modem's
/// registers; a first channel, which `CHANNEL` then does not name, so that
/// MM's first is set in full. What the registers' fields are
/// is not known.
#[inline(never)]
pub unsafe extern "C" fn modem_start() {
    change(AGC_CONTROL, 0, 0x1000);
    change(DFE_CLOCKS, 0, 1 << 29);
    for (i, w) in tables::AGC_PROGRAM.iter().enumerate() {
        reg_wr(AGC_MEMORY + 4 * i, *w);
    }
    // (the vendor's reads the last word back; so that all are there [I])
    reg_rd(AGC_MEMORY + 4 * (tables::AGC_PROGRAM.len() - 1));
    change(AGC_CONTROL, 0, 0x8_0000);
    change(AGC_CONTROL, 0x1000, 0);
    change(DFE_CLOCKS, 1 << 29, 0);
    tx_gain_load(0, 2412);

    let version = reg_rd(MODEM_VERSION);
    if version >> 16 != VERSION_KNOWN {
        log::event("modem_version", &[version]);
    }
    dfe_reset();
    steps(&[Step(DFE_CLOCKS as u32, 0, 0x0800_0000), Step(DFE_RADAR as u32, 0, 8)]);
    let kind = reg_rd(MODEM_KIND);
    if kind >> 8 & 0xf == 2 {
        change(AGC_CONTROL, 0, 3);
    }
    if kind >> 4 & 0xf == 2 {
        reg_wr(0x4033_b104, 0x0034_3434);
    }
    change(0x4033_b3b4, 0x7ff, 0x700);
    reg_wr(0x4034_1000, 0x100);
    steps(&[
        Step(0x4033_08d4, 0x1fff, 0x580),
        Step(0x4033_0820, 0, 0x0001_0000),
        Step(0x4033_0820, 0, 0x1000_0000),
        Step(0x4033_0820, 0, 2),
        Step(0x4033_0824, 0, 2),
    ]);
    reg_wr(0x4033_b004, 1);
    change(0x4033_0820, 0x70, 0);
    reg_wr(0x4034_100c, 1);
    steps(&[
        Step(0x4034_1000, 0x300, 0x100),
        Step(DFE_CLOCKS as u32, 0, 0x0800_0000),
        Step(0x4033_0800, 0xf00, 0),
        Step(0x4033_08f8, 0, 0x0080_0000),
        Step(0x4033_08f8, 0, 0x0040_0000),
        Step(0x4033_08f8, 0, 1),
        Step(0x4033_08f8, 0xc0, 0x80),
    ]);
    if reg_rd(0x4034_1424) > 1 {
        reg_wr(0x4034_100c, 1);
        steps(&[Step(0x4034_10a4, 0xff00_0000, 0xa000_0000), Step(0x4034_1000, 0x300, 0x100)]);
    }
    reg_wr(0x4033_0304, 0x2950_6000);
    reg_wr(0x4033_0320, 0x0002_d15e);
    steps(&[Step(0x4033_b198, 0, 0x10), Step(0x4034_2030, 0, 0x0040_0000)]);

    switch(0, FIRST_CENTER, FIRST_CENTER, 0, 0, 0);
    reg_wr(0x4033_b300, 0xc);
    reg_wr(0x4033_b3c0, 0x2828_a0a0);
    wr32(CHANNEL as *mut u8, 0, 0x00ff_0501);
    wr32(CHANNEL as *mut u8, 4, 0x00ff_00ff);
}

// ---- the switch

struct Channel {
    five: bool,
    primary: u32,
    center: u32,
    /// 0: 20 MHz, 1: 40, 2: 80.
    width: u32,
    radar: bool,
}

///  MAC and modem: band, width, where the primary channel lies.
unsafe fn mode(c: &Channel) {
    dfe_reset();
    steps(&[
        Step(AGC_CONTROL as u32, 0x800, 0),
        Step(DFE_RADAR as u32, 0x20, 0),
        Step(AGC_RADAR_INT as u32, 0x1000, 0),
        Step(MAC_RADAR as u32, 0x40, 0),
    ]);
    if c.five {
        change(MAC_BAND, 0x1_c000, 0x1_8000);
        change(MODEM_BAND, 1, 0);
        change(AGC_CONTROL, 0, 0x100);
        if c.radar {
            steps(&[
                Step(AGC_CONTROL as u32, 0, 0x800),
                Step(DFE_RADAR as u32, 0, 0x20),
                Step(AGC_RADAR_INT as u32, 0, 0x1000),
                Step(MAC_RADAR as u32, 0, 0x40),
            ]);
        }
    } else {
        change(MAC_BAND, 0x1_c000, 0xc000);
        change(MODEM_BAND, 0, 1);
        change(AGC_CONTROL, 0x100, 0);
    }
    let above = c.center as i32 - c.primary as i32;
    let (side, position) = match c.width {
        0 => (0, 0),
        1 if above > 0 => (1, 0),
        1 => (2, 1),
        _ => {
            let side = if above > 10 {
                0
            } else if above > 0 {
                1
            } else if above >= -10 {
                2
            } else {
                3
            };
            (side, ((30 - above) / 20) as u32 & 7)
        }
    };
    reg_wr(AGC_SIDE, side);
    change(MODEM_PRIMARY, 7, position);
    change(MODEM_WIDTH, 3 << 24, c.width << 24);
    change(MAC_WIDTH, 3 << 16, c.width << 16);
    change(MODEM_RATE, 0xf, c.width);
    change(MODEM_BAND, 3 << 24, c.width << 24);
    if c.width < 2 {
        let (filter, rate, gain) = if c.width == 0 { (0x19, 0, 0x9c00) } else { (0x18, 0x10, 0x6c00) };
        change(MODEM_FILTER, 0xff << 24, filter << 24);
        change(DFE_RATES, 0x30, rate);
        change(MODEM_WIDTH_GAIN, 0xff00, gain);
    }
}

///  The MAC's allowance for the receiver's delay.
unsafe fn mac_timing(c: &Channel) {
    let clock = byte(CORE_CLOCK);
    if clock == 240 {
        change(MAC_RX_DELAY_240, 0x3ff << 20, if c.width < 2 { 384 } else { 240 } << 20);
    } else {
        // 4.54 us and 3.94 us at 120 MHz
        change(MAC_RX_DELAY, 0x3ff << 18, if c.width < 2 { 545 } else { 473 } << 18);
    }
    let delay = (reg_rd(MAC_RX_DELAY) >> 18 & 0x3ff) + clock;
    let sifs = reg_rd(if c.five { MAC_SIFS_5 } else { MAC_SIFS_24 }) >> 8;
    reg_wr(MAC_SIFS_LESS_DELAY, reg_rd(MAC_SIFS_LESS_DELAY) & 0xffff | sifs.wrapping_sub(delay) << 16);
}

const RF_24_FIRST: [Step; 18] = [
    Step(0x4034_4000, 0, 0x400),
    Step(0x4034_4000, 0, 0x800),
    Step(0x4034_4084, 4, 0),
    Step(0x4034_4018, 0x8_0000, 0),
    Step(0x4034_4018, 0, 0x10_0000),
    Step(0x4034_401c, 0x400, 0),
    Step(0x4034_401c, 0, 0x100),
    Step(0x4034_401c, 0x80, 0),
    Step(0x4034_4040, 0x8000, 0),
    Step(0x4034_4044, 1, 0),
    Step(0x4034_4044, 2, 0),
    Step(0x4034_4070, 0x3f_e000, 0x3_a000),
    Step(0x4034_4028, 0x40, 0),
    Step(0x4034_4078, 0, 0x8000),
    Step(0x4034_4078, 0x4000, 0),
    Step(0x4034_4074, 0x6_0000, 0),
    Step(0x4034_4048, 1, 0),
    Step(0x4034_226c, 0, 8),
];

const RF_24_THEN: [Step; 9] = [
    Step(0x4033_b600, 0x3_ff00, 0x800),
    Step(0x4033_0850, 0xff_0000, 0x2f_0000),
    Step(0x4034_2148, 0, 8),
    Step(0x4034_2148, 0, 4),
    Step(0x4034_224c, 0x3_8000, 0),
    Step(0x4034_224c, 0x7000, 0x1000),
    Step(0x4034_402c, 0x3800, 0),
    Step(0x4034_4040, 0x1c00, 0x1000),
    Step(0x4034_4048, 0x7c0, 0x400),
];

/// Without an external front end.
const RF_24_OWN: [Step; 2] = [Step(0x4034_4040, 0x380, 0x100), Step(0x4034_4054, 0, 0x8000)];

const RF_24_LAST: [Step; 11] = [
    Step(0x4034_4044, 0, 0xc00),
    Step(0x4034_4040, 0x78, 0x48),
    Step(0x4034_226c, 0, 4),
    Step(0x4034_4048, 2, 0),
    Step(0x4034_404c, 0, 0x2_0000),
    Step(0x4034_4038, 0x7_0000, 0x2_0000),
    Step(0x4034_4038, 0xf, 8),
    Step(0x4034_4030, 0x1c00, 0x800),
    Step(0x4034_4034, 0x380_0000, 0x100_0000),
    Step(0x4034_4048, 0x20, 0),
    Step(0x4034_4040, 0, 0xe_0000),
];

///  The RF for 2.4 GHz.
unsafe fn rf_24(c: &Channel, front_end: bool) {
    steps(&RF_24_FIRST);
    table_load(1, 0, 16, word(GAIN_24[0]) as *const u32);
    table_load(1, 16, 16, word(GAIN_24[1]) as *const u32);
    tx_gain_load(0, c.center);
    let scale = &tables::SCALE_24[3 * third(c.center)..][..3];
    change(TX_GAIN_CONTROL, 0xff << 17, (scale[0] as u32) << 17);
    change(TX_GAIN_CONTROL, 0xff, scale[1] as u32);
    change(TX_SCALE, 0xff, scale[2] as u32);
    reg_wr(AGC_ANTENNA_LOSS, 0xc);
    steps(&RF_24_THEN);
    if !front_end {
        steps(&RF_24_OWN);
    }
    steps(&RF_24_LAST);
    take(LOCK_CLOCK);
    if reg_rd(CLOCK_IN_USE) & 1 == 0 {
        clock_280(0, 0);
    }
    give(LOCK_CLOCK);
    if byte(DC_SLOPES_VALID) != 0 && c.center != 2484 {
        dc_by_frequency(c);
    }
}

/// The DC offsets of 2.4 GHz were measured at both ends of the band: moved
/// along the line between them.
unsafe fn dc_by_frequency(c: &Channel) {
    let (table, first) = if c.width == 0 { (DC_24_20, 0) } else { (DC_24_40, 16) };
    let distance = (2482 - c.center as i32) as f32;
    let moved = |old: u32, slope: usize| {
        // each operation rounded by itself, as the vendor's
        let step = f32::from_bits(word(slope)) * distance;
        let x = old as f32 - step + 0.5;
        if x > 0.0 && x < 255.0 {
            x as u32
        } else {
            old
        }
    };
    take(LOCK_TABLES);
    table_open(0);
    for i in 0..16 {
        let v = word(table + 0x14 * i + 0x10);
        let k = if c.width == 1 && i >= 12 { i + 4 } else { i };
        let in_phase = moved(v >> 11 & 0xff, DC_SLOPE_I + 4 * k);
        let quadrature = moved(v >> 19 & 0xff, DC_SLOPE_Q + 4 * k);
        change(RF_DC_TABLE + 0x20 * (first + i) + 0x10, 0xffff << 11, quadrature << 19 | in_phase << 11);
    }
    table_close(0);
    give(LOCK_TABLES);
}

const RF_5_FIRST: [Step; 12] = [
    Step(0x4034_4000, 0x400, 0),
    Step(0x4034_4000, 0x800, 0),
    Step(0x4034_4084, 0, 4),
    Step(0x4034_4018, 0, 0x8_0000),
    Step(0x4034_4018, 0x10_0000, 0),
    Step(0x4034_401c, 0, 0x400),
    Step(0x4034_401c, 0x100, 0),
    Step(0x4034_401c, 0, 0x80),
    Step(0x4034_4040, 0, 0x8000),
    Step(0x4034_4044, 0, 1),
    Step(0x4034_4044, 2, 0),
    Step(0x4034_4028, 0, 0x40),
];

const RF_5_THEN: [Step; 16] = [
    Step(0x4034_4078, 0x8000, 0),
    Step(0x4034_4078, 0, 0x4000),
    Step(0x4034_4074, 0x6_0000, 0x4_0000),
    Step(0x4034_4030, 0x1c00, 0x800),
    Step(0x4034_4034, 0x380_0000, 0x100_0000),
    Step(0x4034_402c, 0x3800, 0),
    Step(0x4034_4048, 0x7c0, 0x400),
    Step(0x4034_4040, 0x1c00, 0x1000),
    Step(0x4034_4044, 0, 0xc00),
    Step(0x4034_4040, 0x78, 0x48),
    Step(0x4034_4048, 1, 0),
    Step(0x4034_226c, 0, 8),
    Step(0x4034_226c, 0, 4),
    Step(0x4034_4048, 2, 0),
    Step(0x4034_404c, 0x2_0000, 0),
    Step(0x4034_4048, 0, 0x20),
];

const RF_5_SCALES: [Step; 4] = [
    Step(0x4034_2148, 0, 8),
    Step(0x4034_2148, 0, 4),
    Step(0x4034_224c, 0x3_8000, 0x1_0000),
    Step(0x4034_224c, 0x7000, 0x3000),
];

const RF_5_OWN: [Step; 2] = [Step(0x4034_4040, 0x380, 0), Step(0x4034_4054, 0x8000, 0)];

const RF_5_LAST: [Step; 3] =
    [Step(0x4034_4030, 0x4000, 0), Step(0x4034_4038, 0x7_0000, 0x2_0000), Step(0x4034_4040, 0, 0xe_0000)];

/// The RX gain tables of 5 GHz: up to which center, which one (of the low
/// ones for entries 0-15 and 32-47, of the high ones for 16-31). (Its borders are not those of `sixth`, nor are the DC
/// offsets'.)
const GAIN_5: [(u32, usize); 6] = [
    (5250, 4),
    (5320, 5),
    (5570, 0),
    (5650, 1),
    (5730, 2),
    (u32::MAX, 3),
];

///  The RF for 5 GHz.
unsafe fn rf_5(c: &Channel, front_end: bool) {
    let s = sixth(c.center);
    steps(&RF_5_FIRST);
    change(RF_70, 0x3f_e000, if c.center == 5290 { 0x2_e000 } else { 0x3_2000 });
    steps(&RF_5_THEN);

    let &(_, i) = GAIN_5.iter().find(|g| c.center <= g.0).unwrap_or(&GAIN_5[5]);
    let (a, b) = (data::gain_5_low(i) as usize, data::gain_5_high(i) as usize);
    for (used, table) in GAIN_5_USED.into_iter().zip([a, b, a]) {
        wr32(used as *mut u8, 0, table as u32);
    }
    table_load(1, 0, 16, a as *const u32);
    table_load(1, 16, 16, b as *const u32);
    table_load(1, 32, 16, a as *const u32);
    tx_gain_load(1, c.center);

    steps(&RF_5_SCALES);
    change(TX_SCALE, 0xff, tables::SCALE_5[2 * s] as u32);
    change(TX_GAIN_CONTROL, 0xff, tables::SCALE_5[2 * s + 1] as u32);
    if !front_end {
        steps(&RF_5_OWN);
    }
    change(MODEM_PRIMARY, 0xff_0000, if s < 2 { 0x1f_0000 } else { 0 });
    steps(&RF_5_LAST);
    if c.center <= 5320 {
        change(RF_38, 0, 0xf);
    } else {
        change(RF_38, 0xf, 8);
    }

    let set = [5334, 5604].iter().filter(|&&x| c.center > x).count();
    for (width, used) in DC_5_USED.into_iter().enumerate() {
        wr32(used as *mut u8, 0, (DC_5[set] + DC_5_NEXT_WIDTH * width) as u32);
    }
    if byte(DC_SET) != set as u32 {
        for width in 0..3 {
            table_load(0, 32 + 16 * width as u32, 16, (DC_5[set] + DC_5_NEXT_WIDTH * width) as *const u32);
        }
        wr8(DC_SET as *mut u8, 0, set as u8);
    }
    reg_wr(AGC_ANTENNA_LOSS, if set == 2 { 11 } else { 10 });
    change(0x4033_b600, 0x3_ff00, 0x500);

    take(LOCK_CLOCK);
    if reg_rd(CLOCK_IN_USE) & 1 == 0 {
        // away from the harmonics of 280 MHz [I]
        if matches!(c.center, 5270..=5320 | 5550..=5650) {
            clock_320();
        } else {
            clock_280(0, 1);
        }
    }
    give(LOCK_CLOCK);
}

/// `a / b`, rounded half up.
fn ratio(a: u64, b: u64) -> u64 {
    (2 * a + b) / (2 * b)
}

///  The synthesizer, and the ratios of the sampling clock derived from it.
/// `clock` is the multiplier's, MHz.
unsafe fn synthesizer(c: &Channel, clock: u32) {
    let (k, clock) = (if c.five { 24 } else { 25 }, clock as u64);
    let divider = ratio((c.center as u64) << k, 5 * clock);
    // the frequency really made, and the primary channel's, MHz << k
    let made = 5 * clock * divider;
    let primary = (made as i64 + (c.primary as i64 - c.center as i64) * (1 << k)) as u64;

    reg_wr(MAC_POWER, reg_rd(MAC_POWER) & 0x00ff_ffff);
    change(SYN_CONTROL, 0xf00, 0x800);
    reg_wr(SYN_DIVIDER, divider as u32 & 0x7fff_ffff);
    let channel = ratio(if c.five { 2 } else { 4 } * c.center as u64, 5) as u32;
    change(SYN_CHANNEL, 0x1_ffff << 13, (channel & 0x1_ffff) << 13);
    change(SYN_START, 0, 1);
    let step = ratio(if c.five { 80 } else { 40 } << (32 + k), made) as u32;
    change(RESAMPLER_STEP, 0x0fff_ffff, step & 0x0fff_ffff);

    // the sampling clock is the frequency by 31.25, 28.75 (5290) or 18.125
    let (by_eight, rate_by) = match (c.five, c.center) {
        (true, 5290) => (230, 460),
        (true, _) => (250, 500),
        (false, _) => (145, 290),
    };
    reg_wr(RESAMPLER_RATE, ratio(clock * divider, rate_by) as u32 & 0x0fff_ffff);
    change(MODEM_RATE, 0xf << 28, if c.five { 2 } else { 1 } << 28);
    change(DFE_MODE, 3, c.five as u32);
    if c.five {
        change(SAMPLE_CLOCK, 0xff00, (ratio(8 * made, by_eight << k) as u32 & 0xff) << 8);
    }
    change(MODEM_CLOCK_RATIO, 0x7fff, ratio(1 << (26 + k), made) as u32 & 0x7fff);
    change(MODEM_CARRIER_RATIO, 0xffff, ratio(made << 15, primary) as u32 & 0xffff);
    change(MODEM_CARRIER_RATIO, 0x7fff << 16, (ratio(1 << (26 + k), primary) as u32 & 0x7fff) << 16);
}

/// The synthesizer alone to `mhz` on 2.4 GHz, for the calibration.
pub unsafe fn synthesizer_24(mhz: u32) {
    change(RF_84, 1, 0);
    let divider = ratio((mhz as u64) << 25, 5 * clock() as u64);
    reg_wr(SYN_DIVIDER, divider as u32 & 0x7fff_ffff);
    change(SYN_CHANNEL, 0x1_ffff << 13, (ratio(4 * mhz as u64, 5) as u32 & 0x1_ffff) << 13);
}

///  The rates of the converters.
unsafe fn converters(c: &Channel) {
    let w = c.width as usize;
    let wide = c.width == 2;
    change(MODEM_RATE, 0xf, c.width);
    change(DFE_RATES, 0x30, c.width << 4);
    change(DFE_RATES, 0xc_0000, if wide { 0x8_0000 } else { 0 });
    change(DFE_RATES, 0x30_0000, if wide && byte(CHIP_ID) & 8 != 0 { 0x30_0000 } else { 0x10_0000 });
    change(MODEM_FILTER, 0xff << 24, if w == 0 { 0x19 } else { 0x18 } << 24);
    change(MODEM_FILTER, 0xff, [0xa, 0xb, 0xd][w]);
    change(DFE_MODE, 0x100, if wide { 0x100 } else { 0 });
}

/// Of a channel: the record of its predistortion and its TX gain table.
pub unsafe fn records(five: bool, center: u32) -> (usize, usize) {
    if five {
        let s = sixth(center);
        (DPD + DPD_NEXT * (s + 1), TX_GAIN_5 + TX_GAIN_5_NEXT * s)
    } else {
        (DPD, word(TX_GAIN_24) as usize)
    }
}

/// The RAM's copy of the RF's gain table `n` of 5 GHz that is in use.
pub unsafe fn gain_table_5(n: usize) -> usize {
    word(GAIN_5_USED[n]) as usize
}

/// A channel of 20 MHz, as MM's messages set one.
pub unsafe fn set_20mhz(mhz: u32) {
    let five = (mhz > 5000) as u32;
    let op = [five | mhz << 16, mhz | five * mhz << 16, 0];
    set_channel(op.as_ptr().cast(), 0);
}

/// The switch itself, whatever is set. `phy_hw_set_channel`: the vendor's
/// calibration goes to its channels through it.
pub unsafe extern "C" fn switch(band: u32, primary: u32, center: u32, width: u32, flags: u32, _index: u32) {
    let c = Channel { five: band & 0xff != 0, primary, center, width: (width & 0xff).min(2), radar: flags & 4 != 0 };
    let start = time();
    let front_end = byte(EXTERNAL_FRONT_END) != 0;
    mode(&c);
    mac_timing(&c);
    change(MAC_INT_MASK, MAC_INT_SWITCH, 0);
    change(RF_74, 0x1_e000, if c.five { 0xe000 } else { 0 });
    let told = reg_rd(COEX_BAND);
    if (told & 2 != 0) != c.five {
        reg_wr(COEX_BAND, told ^ 2);
    }
    // which of the DC offset tables the RF takes: 0, 1 for 2.4 GHz, 2 to 4
    let dc_table = if c.five {
        rf_5(&c, front_end);
        if front_end {
            change(RF_84, 0x1_0000, 0);
            change(RF_88, 0xff, 0x80);
        }
        reg_wr(RF_BAND, 1);
        change(RF_MODE, 0xe000_0001, 0xc000_0000);
        c.width + 2
    } else {
        rf_24(&c, front_end);
        if front_end {
            change(RF_84, 0, 0x1_0000);
        }
        reg_wr(RF_BAND, 0);
        change(RF_MODE, 0xe000_0001, 0x2000_0001);
        c.width
    };
    change(RF_84, 0x38, dc_table << 3);
    synthesizer(&c, clock());
    converters(&c);
    wait_us(2);
    reg_wr(MAC_INT_ACK, MAC_INT_SWITCH);
    change(MAC_INT_MASK, 0, MAC_INT_SWITCH);
    let record = records(c.five, center).0;
    dpd_load((record + DPD_WORDS) as *const u32, (record + CORRECTIONS) as *const u32);

    let seen = &raw mut SEEN;
    (*seen).switches += 1;
    (*seen).last = time().wrapping_sub(start);
    (*seen).longest = (*seen).longest.max((*seen).last);
}

/// The channel `op`, unless it is the one set: `{u8 band, u8 width, u16
/// primary, u16 center, u16 second center, i8 power, u8 flags}`. A change of
/// the power alone is none. `phy_set_channel`.
pub unsafe extern "C" fn set_channel(op: *const u8, index: u32) {
    if index != 0 {
        return;
    }
    change(AGC_CONTROL, 0x200, 0);
    let now = CHANNEL as *mut u8;
    if (0..10).all(|i| i == 8 || op.add(i).read() == now.add(i).read()) {
        (*(&raw mut SEEN)).same += 1;
        return;
    }
    let half = |at: usize| op.add(at).cast::<u16>().read_unaligned() as u32;
    switch(op.read() as u32, half(2), half(4), op.add(1).read() as u32, op.add(9).read() as u32, 0);
    core::ptr::copy(op, now, 10);
}

/// The channel set, its first eight bytes. `phy_get_channel`.
pub unsafe extern "C" fn get_channel(to: *mut u8, _index: u32) {
    core::ptr::copy(CHANNEL as *const u8, to, 8);
}

// ---- the TX power

/// Half dB to dB, what is left over dropped (`tx_gain_load` puts it in).
fn whole(half_db: i32) -> i32 {
    half_db as i8 as i32 >> 1
}

/// The host's adjustment, dB.
unsafe fn adjustment(at: usize) -> i32 {
    if byte(ADJUST) != 0 {
        signed(at)
    } else {
        0
    }
}

/// How far below 127 dBm the host wants us to stay (0: no limit).
static mut LIMIT_BELOW: i32 = 0;

/// No frame of ours louder than `dbm`: what the country, the access point and
/// the user leave of the channel's power. The vendor's has no such thing.
pub unsafe fn limit_power(dbm: i32) {
    LIMIT_BELOW = 127 - dbm.clamp(-10, 127);
}

/// A table's level, within the limit. (The efuse's offsets go on top: they
/// make the level true, they do not change what it is.)
unsafe fn limited(level: i32) -> i32 {
    match LIMIT_BELOW {
        0 => level,
        below => level.min(127 - below),
    }
}

/// The level of a frame of ours by its rate, on the channel `op`: from the
/// table the host filled, within the host's limit, with the offsets of the
/// efuse and of the temperature. The vendor's took a dBm of the host's as an
/// argument and did not look at it, and its limit by channel is off in our
/// configuration. `phy_get_txpwr_level`.
#[inline(never)]
pub unsafe extern "C" fn tx_level(format: u32, mcs: u32, op: *const u8) -> u32 {
    let center = op.add(4).cast::<u16>().read_unaligned() as u32;
    let kind = match format {
        0 | 1 => 0,
        2..=4 => 1,
        _ => 2,
    };
    let at = mcs as usize;
    let level = if op.read() == 0 {
        let third = power_third(center);
        let row = match kind {
            0 if format == 0 && mcs <= 3 => 0,
            0 if mcs <= 7 => 2,
            0 => 1,
            _ if mcs <= 2 => 2,
            _ => 1,
        };
        let offset = signed(OFFSETS_24 + 3 * row + third) + signed(TEMPERATURE_24 + row) + signed(EXTRA_24);
        limited(signed(LEVELS_24[kind] + at) + adjustment(ADJUST_24 + third)) + whole(offset)
    } else {
        let s = sixth(center);
        let (low, middle) = if kind == 0 { (7, 11) } else { (2, 7) };
        let row = if mcs <= low {
            0
        } else if mcs <= middle {
            2
        } else {
            1
        };
        let offset = signed(OFFSETS_5 + 6 * row + s) + signed(TEMPERATURE_5 + 3 * row + s / 2) + signed(EXTRA_5);
        limited(signed(LEVELS_5[kind] + at) + adjustment(ADJUST_5 + s)) + whole(offset)
    };
    level as i8 as i32 as u32
}

/// The power of the frames the MAC makes itself (ACK, BlockAck), for the
/// channel set. The argument, the host's dBm, has no effect.
#[inline(never)]
pub unsafe extern "C" fn own_frames_power(_dbm: u32) {
    let op = CHANNEL as *mut u8;
    let center = rd32(op, 4) & 0xffff;
    let (cck, ofdm) = if rd8(op, 0) == 0 {
        let third = power_third(center);
        let adjust = adjustment(ADJUST_24 + third);
        // (the first leaves the extra offset out, as the vendor's does)
        let cck = signed(OFFSETS_24 + third) + signed(TEMPERATURE_24);
        let ofdm = signed(OFFSETS_24 + 6 + third) + signed(TEMPERATURE_24 + 2) + signed(EXTRA_24);
        (limited(signed(LEVELS_24[0]) + adjust) + whole(cck), limited(signed(LEVELS_24[1]) + adjust) + whole(ofdm))
    } else {
        let s = sixth(center);
        let offset = signed(OFFSETS_5 + s) + signed(TEMPERATURE_5 + s / 2) + signed(EXTRA_5);
        let level = limited(signed(LEVELS_5[0] + 4) + adjustment(ADJUST_5 + s)) + whole(offset);
        (level, level)
    };
    change(MAC_POWER, 0xff00, (cck as u32 & 0xff) << 8);
    change(MAC_POWER, 0xff, ofdm as u32 & 0xff);
}

/// The power of one of the lower MAC's own frames into its policy table, by
/// the rate there and the interface's channel.
#[inline(never)]
pub unsafe extern "C" fn frame_power(vif: *mut u8, frame: *mut u8) {
    if byte(LEVELS_VALID) == 0 {
        return;
    }
    let policy = rd32(rd32(frame, 0x4c) as *mut u8, 0x30) as *mut u8;
    let rate = rd32(policy, 0x14);
    let op = (rd32(vif, 0x48) as *const u8).add(4);
    let level = tx_level(rate >> 11 & 7, rate & 0x7f, op) & 0xff;
    wr32(policy, 0x24, level << 8 | level);
}

// ---- the RF's interrupt

const RF_INT: usize = 0x4032_8060;
const RF_INT_ACK: usize = 0x4032_8064;
const RF_INT_ON: usize = 0x4032_8068;
/// The path to the external front end [I], in the low byte of this.
const RF_PATH: usize = 0x4034_4088;
const SYNTH_POWER: usize = 0x4034_4010;
const SYNTH_BAND: usize = 0x4034_4074;
const SYNTH_UNLOCK: usize = 0x4034_2184;
const SYNTH_STROBE: usize = 0x4034_001c;

/// IRQ 6: bits 0 and 1 [I: transmission begins, ends, for an external front
/// end]; bit 2, the synthesizer has lost its lock: it is started again, 36 µs.
/// Counted in the log.
#[inline(never)]
pub unsafe extern "C" fn rf_irq() {
    let what = reg_rd(RF_INT) & reg_rd(RF_INT_ON);
    reg_wr(RF_INT_ACK, what);
    let on_24 = byte(CHANNEL) == 0;
    if what & 3 != 0 {
        if byte(EXTERNAL_FRONT_END) != 0 && on_24 && what & 2 != 0 {
            change(RF_PATH, 0xff, 0xfb);
        } else if reg_rd(RF_PATH) & 0xff == 0x7b {
            change(RF_PATH, 0xff, 0x80);
        }
    }
    if what & 4 == 0 {
        return;
    }
    if reg_rd(SYNTH_POWER) & 1 == 0 {
        change(SYNTH_UNLOCK, 0, 1);
        log::event("rf_unlock", &[0]);
        return;
    }
    change(RF_PATH, 0, 0x40_0000);
    let from = time();
    let until = |us: u32| while time().wrapping_sub(from) <= us {};
    until(3);
    change(SYNTH_BAND, 0x1_e000, if on_24 { 0 } else { 0xe000 });
    change(SYNTH_UNLOCK, 0, 1);
    reg_wr(SYNTH_STROBE, 0);
    until(4);
    change(SYNTH_POWER, 1, 0);
    reg_wr(SYNTH_STROBE, 1);
    until(5);
    reg_wr(SYNTH_STROBE, 0);
    until(6);
    change(SYNTH_POWER, 0, 1);
    reg_wr(SYNTH_STROBE, 1);
    until(36);
    change(RF_PATH, 0x60_0000, 0);
    log::event("rf_unlock", &[1]);
}
