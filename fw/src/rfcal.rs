// SPDX-License-Identifier: MIT
//! The RF's calibration, MM_SET_RF_CALIB_REQ (whose sections are in brackets).
//!
//! Here: the DC offsets of the receiver, thirteen measurements on both bands.
//! The transmitter's part, LO leakage and what hangs on it, is `rfcaltx`.
//!
//! Every write of the DC part is the vendor's,
//! in its order. What is different:
//! - the crystal's trim is not set again: the start has done it, from the same
//!   words of the efuse;
//! - the transmitter is calibrated with nothing around it: the frame of the
//!   predistortion's calibration, which never runs, is gone;
//! - what to calibrate is not taken from the request: the vendor's ignores
//!   half of it, and its driver always sends the same;
//! - a measurement is waited for with a limit; without an answer the table
//!   stays as it was;
//! - the confirm's four words, addresses of tables, are 0: no driver reads
//!   them.

use crate::{
    log,
    mem::{rd32, reg_rd, reg_wr, wr32, wr8},
    phy::{self, change, steps, Step},
    rfcaltx, vendor,
};
use core::ops::Range;

/// The gain steps of the receiver, the largest gain last; each has its DC
/// offset for I and Q.
const GAINS: usize = 16;
/// How often a step is measured in a round, and the rounds: at 0x80, then at
/// three codes chosen by what came before.
const TIMES: usize = 10;
const ROUNDS: usize = 4;
/// No offset; what a step gets that finds none.
const MIDDLE: u8 = 0x80;

type Pair = [u8; 2];
type Codes = [Pair; GAINS];

// ---- registers

const RF_GAIN: usize = 0x4034_4088;
const RF_DC: usize = 0x4034_4028;
const RF_STATE: usize = 0x4034_40a8;
const RF_TABLES: usize = 0x4034_4084;
const DFE_FILTER: usize = 0x4034_2064;
const DFE_START: usize = 0x4034_2184;
const DFE_RESULT: usize = 0x4034_2200;
/// The DFE's correction filter while it measures [I].
const FILTER: u32 = 0x0c34_c008;
/// Empty loops around the start: no less time than the vendor's 50, whose
/// loop has an instruction more.
const SETTLE: u32 = 60;
/// µs, for the RF to come up and for a result.
const LIMIT: u32 = 100_000;

/// Before and after a run of measurements.
const BEFORE: [Step; 2] = [Step(0x4034_2030, 4, 0), Step(0x4034_2060, 0xf000, 0)];
const BEFORE_THEN: [Step; 16] = [
    Step(0x4034_205c, 0, 0x80),
    Step(0x4034_2064, 0, 0x8000_0000),
    Step(0x4034_2030, 0, 4),
    Step(0x4033_c044, 0xffff, 0),
    Step(0x4033_c040, 0x3000_0000, 0x1000_0000),
    Step(0x4034_2030, 4, 0),
    Step(0x4034_2064, 0x8000_0000, 0),
    Step(0x4034_205c, 0x80, 0),
    Step(0x4034_2030, 0, 4),
    Step(0x4034_2180, 0, 2),
    Step(0x4034_205c, 0x7000, 0x4000),
    Step(0x4034_205c, 0x0700_0000, 0x0600_0000),
    Step(0x4034_205c, 0x700, 0x100),
    Step(0x4034_205c, 4, 0),
    Step(0x4034_205c, 0, 1),
    Step(0x4034_205c, 0, 8),
];
const BEFORE_LAST: [Step; 2] = [Step(RF_DC as u32, 0, 0x0200_0000), Step(RF_DC as u32, 0, 0x1_0000)];
const AFTER: [Step; 9] = [
    Step(0x4034_2180, 2, 0),
    Step(0x4034_205c, 0, 4),
    Step(0x4034_205c, 0x7000, 0x3000),
    Step(0x4034_205c, 0x700, 0x600),
    Step(0x4034_205c, 8, 0),
    Step(0x4034_205c, 1, 0),
    Step(0x4033_c040, 0x3000_0000, 0),
    Step(RF_DC as u32, 0x0200_0000, 0),
    Step(RF_DC as u32, 0x1_0000, 0),
];
const AFTER_LAST: [Step; 3] =
    [Step(RF_GAIN as u32, 0x1_ff00, 0), Step(RF_GAIN as u32, 0x2_0000, 0), Step(RF_GAIN as u32, 0, 0x4_0000)];

// ---- the receiver on and off, by hand

/// Until `done`, at most `LIMIT`.
pub unsafe fn until(what: &str, done: impl Fn() -> bool) -> bool {
    let from = reg_rd(vendor::REG_TIME);
    while !done() {
        if reg_rd(vendor::REG_TIME).wrapping_sub(from) > LIMIT {
            log::event(what, &[]);
            return false;
        }
    }
    true
}

unsafe fn receiver_on() {
    change(RF_TABLES, 0, 1);
    until("cal_rf_not_on", || reg_rd(RF_STATE) & 0x10 != 0);
    steps(&[Step(RF_GAIN as u32, 0, 0x8_0000), Step(RF_GAIN as u32, 0, 0x10_0000)]);
    until("cal_rf_not_ready", || reg_rd(RF_STATE) & 8 != 0);
    steps(&[
        Step(0x4034_202c, 0, 0x2_0000),
        Step(0x4034_0010, 0, 0x0100_0000),
        Step(0x4034_0010, 0, 0x0800_0000),
        Step(0x4034_2030, 0, 0x524),
    ]);
}

unsafe fn receiver_off() {
    steps(&[
        Step(0x4034_2030, 0x5ac, 0),
        Step(0x4034_202c, 0x2_0000, 0),
        Step(0x4034_0010, 0x0100_0000, 0),
        Step(RF_GAIN as u32, 0x18_0000, 0),
    ]);
    phy::wait_us(10);
}

// ---- one measurement

/// The mean of what the receiver gives without a signal, I and Q.
unsafe fn measure() -> Option<[i16; 2]> {
    phy::spin(SETTLE);
    reg_wr(DFE_START, 2);
    phy::spin(SETTLE);
    if !until("cal_no_result", || reg_rd(DFE_RESULT) & 1 != 0) {
        return None;
    }
    let v = reg_rd(DFE_RESULT) as i32;
    Some([(v >> 17) as i16, (v << 16 >> 17) as i16])
}

/// The offset of I and of Q: always the same code in both fields, whichever
/// of the two is asked for.
unsafe fn set_code(code: u8) {
    change(RF_DC, 0xff << 17, (code as u32) << 17);
    change(RF_DC, 0xff << 8, (code as u32) << 8);
}

/// `v` into the `n` values of a list that falls.
fn insert(list: &mut [i16; TIMES], n: usize, v: i16) {
    let mut i = n;
    while i > 0 && list[i - 1] < v {
        list[i] = list[i - 1];
        i -= 1;
    }
    list[i] = v;
}

/// One value for a list that falls: the middle of its largest group of
/// neighbours no more than `gap` apart (of equal ones the flatter); of the
/// whole list if there is none. A group is three or more; half the list, if it
/// lies at an end of the converter or around zero.
fn middle(list: &[i16; TIMES], gap: i32) -> i16 {
    const HALF: usize = (TIMES - 1) / 2;
    let v = |i: usize| list[i] as i32;
    let mut best = (0, 0, HALF);
    let mut first = 0;
    for i in 1..=TIMES {
        if i < TIMES && v(i - 1) - v(i) <= gap {
            continue;
        }
        let last = i - 1;
        let (high, low) = (v(first), v(last));
        let doubtful = high > 14000 || low < -14000 || high < 1000 && low > -1000;
        if last >= first + if doubtful { HALF } else { 2 } {
            let size = i - first;
            let slope = (high - low) / size as i32;
            if size > best.0 || size == best.0 && slope < best.1 {
                best = (size, slope, first + size / 2);
            }
        }
        first = i;
    }
    list[best.2]
}

// ---- the search for the offset

/// The code for round 1, 2 or 3 of a step, by the values `y` at 0x80 and at
/// the codes `tried` so far; they rise with the code.
fn next_code(round: usize, gain: usize, tried: &[u8], y: &[i16]) -> u8 {
    const FULL: i16 = 0x2000;
    let largest = gain == GAINS - 1;
    let either = |yes: bool, a: u8, b: u8| if yes { a } else { b };
    if round == 1 {
        let (far, near) = if largest { (0x30, 0x50) } else { (0x20, 0x40) };
        return match y[0] {
            FULL.. => far,
            1.. => near,
            ..=-0x2000 => far.wrapping_neg(),
            _ => near.wrapping_neg(),
        };
    }
    if largest {
        // where the zero may lie, by the first two values; the vendor's
        // steps to one side only in all three cases of the lower half
        let (second, up, down) = match y[0] {
            FULL.. => (0x10, 0x20, 0x70),
            1.. if y[1] < 0 => (0x10, 0x40, 0x90),
            1.. => (-0x10, 0x38, 0x38),
            ..=-0x2000 => (-0x10, 0x90, 0xe0),
            _ if y[1] > 0 => (-0x10, 0x70, 0xc0),
            _ => (-0x10i8, 0xc8, 0xc8),
        };
        return if round == 2 { tried[0].wrapping_add_signed(second) } else { either(y[2] > 0, up, down) };
    }
    let (a, b) = (y[0] as i32, y[1] as i32);
    if round == 2 {
        let by: i8 = if a > 0 {
            if b < 0 {
                0x20
            } else if a > 2 * b {
                -0x10
            } else {
                -0x18
            }
        } else if b > 0 {
            -0x20
        } else if a < 2 * b {
            0x10
        } else {
            0x18
        };
        return tried[0].wrapping_add_signed(by);
    }
    match tried[1] {
        0..=0x10 => 0x30,
        0x11..=0x30 => 0x18,
        c @ 0x31..=0x60 => either(y[2] < 0, 0xa0, either(c == 0x60, 0x20, 0x30)),
        c @ 0x61..=0xc0 => either(y[2] > 0, 0x60, either(c == 0xa0, 0xe0, 0xd0)),
        0xc1..=0xd8 => 0xe8,
        _ => 0xd0,
    }
}

/// Where the line through three points (least squares) crosses zero, and how
/// far the points are from it. None when it rises by less than `least` a code.
/// Each operation is rounded, in the vendor's order.
fn crossing(x: [f32; 3], y: [f32; 3], least: f32) -> Option<(u8, f32)> {
    let squares = x[0] * x[0] + x[1] * x[1] + x[2] * x[2];
    let sum = x[0] + x[1] + x[2];
    let inverse = 1.0 / (squares * 3.0 - sum * sum);
    let (n, r, q) = (inverse * 3.0, -(inverse * sum), squares * inverse);
    let a = (n * x[0] + r) * y[0] + (n * x[1] + r) * y[1] + (n * x[2] + r) * y[2];
    let b = (r * x[0] + q) * y[0] + (r * x[1] + q) * y[1] + (r * x[2] + q) * y[2];
    if a < least {
        return None;
    }
    let zero = -b / a;
    let code = if zero > 255.0 {
        255
    } else if zero < 0.0 {
        0
    } else {
        (zero + 0.5) as u8
    };
    let d = |i: usize| a * x[i] + b - y[i];
    Some((code, (d(0) * d(0) + d(1) * d(1) + d(2) * d(2)) / (a * a + 1.0)))
}

/// The code of a step's offset from its four points: for the small gains by
/// the first three; for the others by the three that fit best among those that
/// rise, if there are any with a zero between them. None: no line, or one too
/// flat.
fn offset(gain: usize, tried: &[u8; ROUNDS - 1], y: &[i16; ROUNDS]) -> Option<u8> {
    let x = [MIDDLE as f32, tried[0] as f32, tried[1] as f32, tried[2] as f32];
    let y = y.map(|v| v as f32);
    let least = if gain > 13 { 20.0 } else { 1e-5 };
    if gain < 10 {
        return crossing([x[0], x[1], x[2]], [y[0], y[1], y[2]], least).map(|c| c.0);
    }
    let mut best: [Option<(u8, f32)>; 2] = [None; 2];
    for leave in 0..4 {
        let take = [(leave == 0) as usize, 1 + (leave <= 1) as usize, 2 + (leave <= 2) as usize];
        let (x, y) = (take.map(|i| x[i]), take.map(|i| y[i]));
        let falls = |i: usize, j: usize| x[i] < x[j] && y[i] >= y[j] || x[i] > x[j] && y[i] <= y[j];
        if falls(0, 1) || falls(0, 2) || falls(1, 2) {
            continue;
        }
        let one_side = y.iter().all(|&v| v > 0.0) || y.iter().all(|&v| v < 0.0);
        let line = crossing(x, y, least)?;
        let best = &mut best[one_side as usize];
        if best.is_none_or(|b| line.1 <= b.1) {
            *best = Some(line);
        }
    }
    best[0].or(best[1]).map(|c| c.0)
}

// ---- a run over the gain steps

/// The offsets of the steps from `first` on, measured on the channel that is
/// set.
unsafe fn offsets(first: usize) -> Option<Codes> {
    steps(&BEFORE);
    reg_wr(0x4034_2068, 0);
    steps(&BEFORE_THEN);
    reg_wr(DFE_FILTER, FILTER | reg_rd(DFE_FILTER) & 0x8000_0000);
    steps(&BEFORE_LAST);
    let codes = search(first);
    steps(&AFTER);
    set_code(MIDDLE);
    steps(&AFTER_LAST);
    codes
}

unsafe fn search(first: usize) -> Option<Codes> {
    // of each step, for I and Q: the codes tried, a value for each
    let mut tried = [[[0u8; ROUNDS - 1]; 2]; GAINS];
    let mut y = [[[0i16; ROUNDS]; 2]; GAINS];
    let table = reg_rd(RF_TABLES) >> 3 & 7;
    for round in 0..ROUNDS {
        let mut lists = [[[0i16; TIMES]; 2]; GAINS];
        if round > 0 {
            for gain in first..GAINS {
                for q in 0..2 {
                    let t = &mut tried[gain][q];
                    t[round - 1] = next_code(round, gain, t, &y[gain][q]);
                }
            }
        }
        for n in 0..TIMES {
            for gain in first..GAINS {
                steps(&[
                    Step(RF_GAIN as u32, 0x1_ff00, (table << 6 | (gain as u32) << 2 | 1) << 8 & 0x1_ff00),
                    Step(RF_GAIN as u32, 0, 0x2_0000),
                    Step(RF_GAIN as u32, 0, 0x4_0000),
                ]);
                phy::wait_us(1);
                let [i, q] = if round == 0 { [MIDDLE; 2] } else { tried[gain].map(|t| t[round - 1]) };
                set_code(i);
                let mut v = measure()?;
                if q != i {
                    set_code(q);
                    v[1] = measure()?[1];
                }
                for k in 0..2 {
                    insert(&mut lists[gain][k], n, v[k]);
                }
            }
        }
        for gain in first..GAINS {
            for q in 0..2 {
                y[gain][q][round] = middle(&lists[gain][q], if gain < 6 { 50 } else { 100 });
            }
        }
    }
    let mut codes = [[MIDDLE; 2]; GAINS];
    for gain in first..GAINS {
        for q in 0..2 {
            match offset(gain, &tried[gain][q], &y[gain][q]) {
                Some(code) => codes[gain][q] = code,
                None => log::event("cal_no_offset", &[gain as u32, q as u32]),
            }
        }
    }
    Some(codes)
}

/// A run: how far the primary channel is below the center, the width, the
/// first gain step, whether the synthesizer goes above the band, and for
/// which of the RF's tables the result is (0, 1: 2.4 GHz at 20 and 40 MHz; 2
/// to 4: 5 GHz at 20, 40 and 80).
struct Run {
    below: u32,
    width: u32,
    first: usize,
    above: bool,
    tables: Range<usize>,
}
const RUNS_24: [Run; 2] = [
    Run { below: 0, width: 0, first: 0, above: false, tables: 0..2 },
    Run { below: 10, width: 1, first: 12, above: true, tables: 1..2 },
];
const RUNS_5: [Run; 3] = [
    Run { below: 10, width: 1, first: 0, above: false, tables: 2..5 },
    Run { below: 30, width: 2, first: 12, above: false, tables: 4..5 },
    Run { below: 0, width: 0, first: 12, above: false, tables: 2..3 },
];
/// Above the 2.4 GHz band.
const ABOVE: u32 = 2489;

impl Run {
    /// The DC offsets.
    unsafe fn measure(&self, five: bool, center: u32) -> Option<Codes> {
        phy::switch(five as u32, center - self.below, center, self.width, 0, 0);
        phy::take(phy::LOCK_TABLES);
        if self.above {
            phy::synthesizer_24(ABOVE);
        }
        receiver_on();
        let codes = offsets(self.first);
        receiver_off();
        phy::give(phy::LOCK_TABLES);
        codes
    }

    /// The result into the RF's tables and the RAM's they are loaded from.
    unsafe fn store(&self, codes: &Codes) {
        let field = |gain: usize| (codes[gain][1] as u32) << 19 | (codes[gain][0] as u32) << 11;
        phy::take(phy::LOCK_TABLES);
        phy::table_open(0);
        for table in self.tables.clone() {
            for gain in self.first..GAINS {
                change(phy::RF_DC_TABLE + 0x200 * table + 0x20 * gain + 0x10, 0xffff << 11, field(gain));
            }
        }
        phy::table_close(0);
        phy::give(phy::LOCK_TABLES);
        for table in self.tables.clone() {
            for gain in self.first..GAINS {
                let at = (phy::dc_table(table) + 0x14 * gain + 0x10) as *mut u8;
                wr32(at, 0, rd32(at, 0) & !(0xffff << 11) | field(gain));
            }
        }
    }
}

/// The channels of 5 GHz, one in each of the three sets of tables.
const CENTERS_5: [u32; 3] = [5700, 5250, 5500];
/// Both ends of 2.4 GHz: the switch moves the offsets along the line
/// between them.
const CENTERS_24: [u32; 2] = [2402, 2482];

/// The DC offsets of both bands.
#[inline(never)]
pub unsafe extern "C" fn dc_offsets() {
    wr8(phy::DC_SLOPES_VALID as *mut u8, 0, 0);
    let mut ends: [[Option<Codes>; 2]; 2] = [[None; 2]; 2];
    for (end, center) in ends.iter_mut().zip(CENTERS_24) {
        for (codes, run) in end.iter_mut().zip(&RUNS_24) {
            *codes = run.measure(false, center);
            if let Some(codes) = codes {
                run.store(codes);
            }
        }
    }
    if let [[Some(low), Some(low_40)], [Some(high), Some(high_40)]] = &ends {
        // 16 for a width of 20 MHz, the last four for 40 again
        for k in 0..20 {
            let (low, high, gain) = if k < 16 { (low, high, k) } else { (low_40, high_40, k - 4) };
            for (q, slopes) in [phy::DC_SLOPE_I, phy::DC_SLOPE_Q].into_iter().enumerate() {
                let slope = (high[gain][q] as i32 - low[gain][q] as i32) as f32 / 80.0;
                wr32((slopes + 4 * k) as *mut u8, 0, slope.to_bits());
            }
        }
        wr8(phy::DC_SLOPES_VALID as *mut u8, 0, 1);
    }
    if crate::mm::has_5ghz() {
        for center in CENTERS_5 {
            for run in &RUNS_5 {
                if let Some(codes) = run.measure(true, center) {
                    run.store(&codes);
                }
            }
        }
    }
}

// ---- the transmitter

/// The transmitter, on 5500: with the receiver on by hand.
#[inline(never)]
pub unsafe extern "C" fn transmitter() {
    phy::switch(1, 5490, 5500, 1, 0, 0);
    receiver_on();
    rfcaltx::all(!crate::start::measured_without_version() as u32);
    receiver_off();
}

/// The whole calibration, then back to channel 6.
#[inline(never)]
pub unsafe extern "C" fn run() {
    let from = reg_rd(vendor::REG_TIME);
    dc_offsets();
    let dc = reg_rd(vendor::REG_TIME).wrapping_sub(from);
    if crate::mm::has_5ghz() {
        transmitter();
    }
    phy::set_20mhz(2437);
    log::event("calibrated", &[dc, reg_rd(vendor::REG_TIME).wrapping_sub(from)]);
}
