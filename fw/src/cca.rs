// SPDX-License-Identifier: MIT
//! When the medium counts as busy: the clear channel assessment's energy
//! threshold. The names are ours; the vendor prints "cca" and "update#" with
//! it.
//!
//! - `set` writes it;
//! - `init` sets up what follows: -62 dBm, and up to -40 when frames do not
//!   get out;
//! - `timed_out` and `step_up` are the TX timeout's (`machw.rs`): the medium
//!   was busy all the time, so the threshold goes up by 6 to 9 dB;
//! - `step_back`, a timer 60 s later, takes it down again the same way, every
//!   30 s until it is at -62;
//! - `beacon` keeps the average strength of the access point's beacons: the
//!   threshold never goes above that less a margin, or frames of its own
//!   network would not count either.
//!
//! Not ported: the vendor's "EDCA switch", by which its traffic detection
//! (gone by now) changed the threshold and the EDCA parameters, and the
//! longer TXOPs of the configuration byte 0x1734d1. Both are off in the
//! image, and no message of the host's reaches them.

use crate::{
    log,
    mem::{rd16, rd8, reg_rd, reg_wr, wr16, wr32, wr8},
    timer, vendor,
};

/// The threshold for the primary and the other channels [I: which is
/// which]: bits 0-7 busy above, bits 12-19 idle again below, dBm.
const THRESHOLDS: [usize; 2] = [0x4033_b3ac, 0x4033_b3d4];
const HYSTERESIS: i32 = 3;
/// Bit 9: something for weak signals, set while the beacons are below
/// -65 dBm [I].
const WEAK: usize = 0x4033_b3b0;
const WEAK_BIT: u32 = 1 << 9;
const REG_RANDOM: usize = 0x4032_011c;

/// The state, where the vendor has it: in use; never above this; the
/// beacons' average; the margin below it; at rest; "the host has fixed the
/// limit" (never); the limit; the step; "a timeout with the MAC not idle";
/// the threshold now; the time until it goes back, in 60 ms; "the timer
/// runs"; the timer.
const STATE: *mut u8 = 0x0018_2914 as *mut u8;
const IN_USE: usize = 0;
const CEILING: usize = 1;
const AVERAGE: usize = 2;
const MARGIN: usize = 3;
const AT_REST: usize = 4;
const FIXED: usize = 5;
const LIMIT: usize = 6;
const STEP: usize = 7;
const WANTED: usize = 8;
const NOW: usize = 9;
const HOLD: usize = 10;
const RUNS: usize = 13;
const TIMER: usize = 16;
const TIMER_FUNC: usize = TIMER + 4;
const REST_DBM: i8 = -62;
const FIRST_UNIT: u32 = 60_000;
const NEXT_UNIT: u32 = 30_000;

/// The configuration: "short A-MPDUs", with which nothing of this is used.
const CFG_AMPDU_SHORT: usize = crate::data::place!(config.ampdu_short);
/// The beacons' configuration and state: the weak threshold, its hysteresis,
/// "weak now", the average itself.
const BEACONS: *mut u8 = crate::data::place!(config.beacons) as *mut u8;
const B_WEAK: usize = 0;
const B_HYSTERESIS: usize = 1;
const B_IS_WEAK: usize = 2;
const B_AVERAGE: usize = 4;
/// Access point interfaces: with one the weak bit stays off.
const VIF_AP_COUNT: usize = 0x0018_fb02;

unsafe fn signed(off: usize) -> i32 {
    rd8(STATE, off) as i8 as i32
}

/// The threshold, dBm.
#[inline(never)]
pub unsafe extern "C" fn set(dbm: i32) {
    let field = |mask: u32, bits: u32| {
        for r in THRESHOLDS {
            reg_wr(r, reg_rd(r) & !mask | bits);
        }
    };
    field(0xff, dbm as u32 & 0xff);
    field(0xff000, ((dbm - HYSTERESIS) as u32 & 0xff) << 12);
}

/// At start.
#[inline(never)]
pub unsafe extern "C" fn init() {
    if rd8(CFG_AMPDU_SHORT as *mut u8, 0) != 0 {
        wr8(STATE, IN_USE, 0);
        return;
    }
    let bytes = [1, -40i8 as u8, -30i8 as u8, 3, REST_DBM as u8, 0, -40i8 as u8, 6, 0, REST_DBM as u8];
    for (i, b) in bytes.into_iter().enumerate() {
        wr8(STATE, i, b);
    }
    wr16(STATE, HOLD, 1000);
    wr16(STATE, HOLD + 2, 0);
    wr32(STATE, TIMER_FUNC, step_back as *const () as usize as u32);
}

/// Back to where it is at rest: the last station has gone.
pub unsafe fn at_rest() {
    if rd8(CFG_AMPDU_SHORT as *mut u8, 0) == 0 {
        set(signed(AT_REST));
    }
}

/// A TX timeout with the MAC not idle: `step_up` is to do its work.
pub unsafe fn timed_out() {
    if rd8(STATE, IN_USE) != 0 {
        wr8(STATE, WANTED, 1);
    }
}

/// The step, with a random 0 to 3 dB.
unsafe fn step() -> i32 {
    rd8(STATE, STEP).wrapping_add((reg_rd(REG_RANDOM) & 3) as u8) as i8 as i32
}

/// After the MAC's reset that a TX timeout led to.
pub unsafe fn step_up() {
    if rd8(STATE, IN_USE) != 0 && rd8(STATE, WANTED) != 0 {
        let to = (signed(NOW) + step()).min(signed(LIMIT));
        set(to);
        wr8(STATE, NOW, to as u8);
        wr8(STATE, RUNS, 1);
        again_in(FIRST_UNIT);
        log::event("cca_up", &[to as u32]);
    }
    wr8(STATE, WANTED, 0);
}

unsafe fn again_in(unit: u32) {
    let at = reg_rd(vendor::REG_TIME).wrapping_add(rd16(STATE, HOLD) as u32 * unit);
    timer::set(STATE.add(TIMER), at);
}

/// The timer.
#[inline(never)]
pub unsafe extern "C" fn step_back(_: u32) {
    let step = step();
    let to = (signed(NOW) - step).max(signed(AT_REST));
    set(to);
    wr8(STATE, NOW, to as u8);
    log::event("cca_back", &[to as u32]);
    if signed(AT_REST) < to {
        again_in(NEXT_UNIT);
    } else {
        wr8(STATE, RUNS, 0);
    }
}

/// A beacon of the access point came in with this strength, dBm.
#[inline(never)]
pub unsafe extern "C" fn beacon(rssi: i32) {
    let weak = rd8(BEACONS, B_WEAK) as i8 as i32;
    if weak == 0 {
        return;
    }
    let kept = BEACONS.add(B_AVERAGE).cast::<f32>();
    let average = (kept.read_volatile() * 63.0 + rssi as f32) * (1.0 / 64.0);
    kept.write_volatile(average);
    let average = average as i32 as u8 as i8 as i32;

    let is_weak = if average < weak - rd8(BEACONS, B_HYSTERESIS) as i8 as i32 {
        true
    } else {
        average <= weak && rd8(BEACONS, B_IS_WEAK) != 0
    };
    let bit = if is_weak && rd8(VIF_AP_COUNT as *mut u8, 0) == 0 { WEAK_BIT } else { 0 };
    reg_wr(WEAK, reg_rd(WEAK) & !WEAK_BIT | bit);
    wr8(BEACONS, B_IS_WEAK, is_weak as u8);

    wr8(STATE, AVERAGE, average as u8);
    if rd8(STATE, FIXED) == 0 {
        let limit = average.wrapping_sub(rd8(STATE, MARGIN) as i32) as i8 as i32;
        wr8(STATE, LIMIT, limit.max(REST_DBM as i32).min(signed(CEILING)) as u8);
    }
}
