// SPDX-License-Identifier: MIT
//! The transmitter's calibration: with the transmitter looped back into a
//! power detector, at seven frequencies,
//! - the LO leakage: the DC on I and Q that cancels the carrier, and a second
//!   pair of corrections for a tone's image [I], for three analog gains of
//!   each of the RF's TX tables; and in the TX gain tables, which of the
//!   three a gain takes;
//! - on 5 GHz a capacitor of the driver stage: the setting with the largest
//!   amplitude.
//!
//! The writes
//! are the vendor's, in its order, but for these:
//! - 2437 is tuned to with a primary channel (the vendor's had 0 there);
//! - every wait for the hardware has a limit, and the search for the DC's
//!   weight ends;
//! - bits 17 to 19 of the RF's DC tables are set back in all 16 entries, not
//!   in 15 (another part mended that, the predistortion's, which else did
//!   nothing);
//! - the capacitor of the first of three tables is not looked for: the third
//!   shares its place in RAM, which decides from the next switch on;
//! - what was noted for the predistortion's calibration, which never runs.
//!
//! What most of the fields are is not known; the names are guesses.

use crate::{
    log,
    mem::{rd32, reg_rd, reg_wr, wr32},
    phy::{self, change, steps, Step},
    rfcal::until,
};

// ---- registers of the RF (0x40344000) and of the DFE (0x40342000)

const RF_00: u32 = 0x4034_4000;
const RF_04: u32 = 0x4034_4004;
const RF_10: u32 = 0x4034_4010;
const RF_20: u32 = 0x4034_4020;
const RF_24: u32 = 0x4034_4024;
const RF_3C: u32 = 0x4034_403c;
const RF_4C: u32 = 0x4034_404c;
const RF_50: u32 = 0x4034_4050;
const RF_5C: u32 = 0x4034_405c;
const RF_60: u32 = 0x4034_4060;
const RF_88: u32 = 0x4034_4088;
const RF_9C: u32 = 0x4034_409c;
const CLOCK_14: u32 = 0x4050_9014;
const MODEM_RATE: u32 = 0x4033_0800;
const AGC_610: u32 = 0x4033_b610;

const DFE_CLOCKS: u32 = 0x4034_0010;
const DFE_04: u32 = 0x4034_2004;
const DFE_08: u32 = 0x4034_2008;
const DFE_24: u32 = 0x4034_2024;
const DFE_2C: u32 = 0x4034_202c;
const DFE_30: u32 = 0x4034_2030;
const DFE_34: u32 = 0x4034_2034;
const DFE_4C: u32 = 0x4034_204c;
/// A tone: its level in bits 0 to 11, its frequency in 12 to 25 [I].
const TONE: u32 = 0x4034_206c;
const DFE_78: u32 = 0x4034_2078;
const MEASURE: u32 = 0x4034_20c8;
/// Four fields of six bits each.
const SHIFTS: [u32; 2] = [0x4034_20cc, 0x4034_20d0];
const LOOP: u32 = 0x4034_20d4;
const FILTERS: u32 = 0x4034_20e0;
const SHAPE: u32 = 0x4034_20f4;
const FOUND: usize = 0x4034_220c;
const FOUND_READY: usize = 0x4034_2210;
const POWER: usize = 0x4034_2214;
const AMPLITUDE: usize = 0x4034_2218;
const DFE_24C: u32 = 0x4034_224c;
const DFE_26C: u32 = 0x4034_226c;
/// Which of the TX tables and which analog gain in it, bits 12 and 8 on.
const SELECT: u32 = 0x4034_2270;
const DPD_PORT: u32 = 0x4034_2274;
/// The two pairs that are looked for: DC, and the image's [I]; the first
/// (I, "phase") in bits 16 to 27, the second in 0 to 11.
const DC: u32 = 0x4034_2278;
const IMAGE: u32 = 0x4034_227c;

// ---- small things

/// `v` into the bits of `mask`.
unsafe fn field(reg: u32, mask: u32, v: u32) {
    change(reg as usize, mask, v << mask.trailing_zeros() & mask);
}

unsafe fn on(reg: u32, bits: u32) {
    change(reg as usize, 0, bits);
}

unsafe fn off(reg: u32, bits: u32) {
    change(reg as usize, bits, 0);
}

unsafe fn pair(reg: u32, high: u32, low: u32) {
    field(reg, 0xfff << 16, high);
    field(reg, 0xfff, low);
}

/// Registers as they were, to set back field by field.
struct Kept<const N: usize> {
    of: &'static [u32; N],
    was: [u32; N],
}

impl<const N: usize> Kept<N> {
    unsafe fn new(of: &'static [u32; N]) -> Self {
        Kept { of, was: of.map(|r| reg_rd(r as usize)) }
    }

    fn was(&self, reg: u32) -> u32 {
        self.of.iter().zip(self.was).find(|(r, _)| **r == reg).map_or(0, |(_, v)| v)
    }

    unsafe fn back(&self, fields: &[(u32, u32)]) {
        for &(reg, mask) in fields {
            change(reg as usize, mask, self.was(reg) & mask);
        }
    }
}

const OFF_THEN_WIDE: [Step; 3] = [Step(RF_88, 0x1_ff00, 0), Step(RF_88, 0x2_0000, 0), Step(RF_88, 0, 0x4_0000)];

/// The transmitter's stages on, by hand; the loops are no shorter than the
/// vendor's (90 and 60 of one instruction more).
unsafe fn stages_on() {
    on(RF_00, 0x80_0000);
    on(RF_00, 0x40_0000);
    phy::spin(108);
    off(RF_00, 0x10_0000);
    on(RF_00, 0x20_0000);
    phy::spin(72);
    on(RF_00, 0x10_0000);
    on(RF_04, 0x2_0000);
    on(RF_04, 0x1_0000);
    phy::spin(108);
    off(RF_04, 0x4_0000);
    on(RF_04, 0x8_0000);
    phy::spin(72);
    on(RF_04, 0x4_0000);
    on(RF_04, 0x8000);
    on(RF_04, 0x4000);
    phy::spin(108);
    steps(&[
        Step(RF_20, 0, 0x4_0000),
        Step(CLOCK_14, 0, 0x3000),
        Step(RF_5C, 3, 1),
        Step(RF_60, 7 << 18, 3 << 18),
        Step(RF_5C, 0, 4),
        Step(RF_04, 0, 0x80_0000),
        Step(RF_04, 0, 0x40_0000),
    ]);
}

/// The converters to the RF started anew.
unsafe fn converters_reset() {
    off(RF_88, 0x40_0000);
    off(RF_88, 0x20_0000);
    phy::wait_us(2);
    on(RF_88, 0x20_0000);
    phy::wait_us(2);
    on(RF_88, 0x40_0000);
    off(RF_88, 0x10_0000);
    off(RF_88, 0x8_0000);
    phy::wait_us(2);
    off(RF_88, 0x8_0000);
    phy::wait_us(2);
    on(RF_88, 0x10_0000);
}

unsafe fn agc_pulse() {
    on(AGC_610, 0x400);
    off(AGC_610, 0x400);
}

// ---- the loop back

unsafe fn shape(v: [u32; 5]) {
    for (i, v) in v.into_iter().enumerate() {
        field(SHAPE, 0xf << (16 - 4 * i), v);
    }
}

unsafe fn loop_on() {
    steps(&[Step(DFE_08, 0, 0x0200_0000), Step(DFE_2C, 0x2_0000, 0)]);
    phy::wait_us(2);
    steps(&[Step(DFE_2C, 0, 0x1_0000), Step(DFE_2C, 0, 0x2_0000), Step(DPD_PORT, 0, 0x8000_0000)]);
    reg_wr(SELECT as usize, 0xff_dc80);
    steps(&[
        Step(DFE_2C, 0, 0x8_0000),
        Step(DFE_2C, 0x4_0000, 0),
        Step(DFE_2C, 0xf000, 0x6000),
        Step(LOOP, 0x40, 0),
        Step(LOOP, 0x80, 0),
        Step(TONE, 0, 0x1000_0000),
        Step(TONE, 0x3fff << 12, 0x666 << 12),
        Step(TONE, 0xfff, 0xc0),
    ]);
    phy::wait_us(10);
    steps(&[
        Step(MEASURE, 2, 0),
        Step(DFE_CLOCKS, 0, 0x0100_0000),
        Step(MEASURE, 7 << 28, 2 << 28),
        Step(MEASURE, 7 << 24, 0),
        Step(MEASURE, 7 << 4, 4 << 4),
        Step(LOOP, 7 << 16, 2 << 16),
        Step(LOOP, 7 << 12, 2 << 12),
        Step(LOOP, 0xf << 8, 6 << 8),
    ]);
    const COEFFICIENTS: [(u32, u32); 5] = [(0x351d, 0xf9f), (0x375c, 0xf9d), (0x35bb, 0xf06), (0x3719, 0xf02), (0x367a, 0xeca)];
    for (i, (low, high)) in COEFFICIENTS.into_iter().enumerate() {
        field(FILTERS + 4 * i as u32, 0x3fff, low);
        field(FILTERS + 4 * i as u32, 0x3fff << 16, high);
    }
    shape([1; 5]);
    off(DPD_PORT, 0x4000);
}

unsafe fn loop_off() {
    steps(&[
        Step(DPD_PORT, 0x8000_0000, 0),
        Step(DFE_2C, 0xf000, 0xa000),
        Step(LOOP, 0x3000_0000, 0),
        Step(LOOP, 0x4000_0000, 0),
        Step(MEASURE, 7 << 24, 5 << 24),
        Step(MEASURE, 7 << 4, 5 << 4),
        Step(DFE_2C, 0x8_0000, 0),
        Step(DFE_2C, 0x4_0000, 0),
        Step(DFE_2C, 0x2_0000, 0),
        Step(DFE_2C, 0x1_0000, 0),
        Step(TONE, 0x1000_0000, 0),
        Step(LOOP, 0, 1 << 22),
        Step(LOOP, 0, 1 << 23),
        Step(LOOP, 0, 1 << 21),
        Step(LOOP, 0, 1 << 20),
        Step(LOOP, 0x40, 0),
        Step(DFE_CLOCKS, 0x0100_0000, 0),
        Step(DFE_08, 0x0200_0000, 0),
        Step(DFE_24, 0x2000_0000, 0),
        Step(DFE_26C, 0x200, 0),
    ]);
    for reg in SHIFTS {
        shift(reg, 0);
    }
    off(LOOP, 0x3f);
    on(DPD_PORT, 0x4000);
}

unsafe fn shift(reg: u32, v: u32) {
    for at in [24, 16, 8, 0] {
        field(reg, 0x3f << at, v);
    }
}

unsafe fn shifts() {
    shift(SHIFTS[0], 3);
    shift(SHIFTS[1], 0);
    off(LOOP, 0x3f);
}

/// What the power detector says (always after 20 µs or more).
unsafe fn power() -> u32 {
    on(LOOP, 1 << 26);
    let p = reg_rd(POWER) & 0x7fff;
    off(LOOP, 1 << 26);
    p
}

/// The receiver's gain in the loop, in steps of 3 dB [I].
struct Loop {
    gain: i32,
    most: i32,
}

impl Loop {
    unsafe fn set(&mut self, gain: i32) {
        const RF_3C_GAIN: [u32; 9] = [0, 0, 6, 3, 5, 7, 5, 7, 5];
        const RF_9C_GAIN: [u32; 9] = [0, 0, 0, 0, 0, 0, 1, 1, 2];
        self.gain = gain.clamp(0, self.most);
        let g = self.gain as usize;
        field(RF_3C, 7 << 12, RF_3C_GAIN[g]);
        on(RF_9C, 0x400);
        field(RF_9C, 3 << 8, RF_9C_GAIN[g]);
    }

    /// So much gain that the largest reading comes to -1 dB of the detector's
    /// range (`below` 1), or to -4 (2). The vendor's computed a logarithm;
    /// these are the readings at which its answer changes, 3 dB apart.
    unsafe fn fit(&mut self, largest: u32, below: i32) {
        const LIMITS: [u32; 9] = [26028, 13045, 6538, 3277, 1642, 823, 413, 207, 104];
        let steps = LIMITS.iter().filter(|&&l| largest < l).count() as i32;
        self.set(self.gain + steps - below);
    }

    /// More gain, for what is left in the middle of `area`. Without it the
    /// search ends next to the minimum: with little signal it left 51 of 59
    /// where 7 are possible (on the board). In the vendor's two words of the
    /// stack that nobody sets say whether it is done and what level it aims
    /// at; on the chip it is done [I, from its results]. -4 dB leaves room for
    /// the next points; -1 left more at times.
    unsafe fn more(&mut self, area: &Area) {
        shifts();
        off(MEASURE, 1);
        phy::wait_us(20);
        on(MEASURE, 4);
        on(MEASURE, 8);
        on(LOOP, 1 << 20);
        on(LOOP, 1 << 21);
        pair(IMAGE, area.at.1 as u32, area.at.0 as u32);
        phy::wait_us(40);
        let p = power();
        off(LOOP, 1 << 20);
        off(LOOP, 1 << 21);
        self.fit(p, 2);
        off(MEASURE, 4);
        off(MEASURE, 8);
        pair(IMAGE, 0, 0);
        off(LOOP, 1 << 24);
        off(LOOP, 1 << 25);
    }

    /// A gain at which the DC of I (or Q) can be measured: the power with four
    /// values of it.
    unsafe fn fit_dc(&mut self, q: bool) {
        let (part, path) = if q { (0xfff, 1 << 22) } else { (0xfff << 16, 1 << 23) };
        self.set(self.gain);
        on(LOOP, 1 << 24);
        on(LOOP, 1 << 25);
        shifts();
        off(MEASURE, 1);
        phy::wait_us(20);
        on(MEASURE, 4);
        on(MEASURE, 8);
        phy::wait_us(20);
        on(LOOP, path);
        let at = |v: u32| {
            field(DC, part, v);
            phy::wait_us(20);
            power()
        };
        let (low, high) = (at(0xc00), at(0x400));
        let (a, b) = if low > high { (0x600, 0x200) } else { (0xe00, 0xa00) };
        let largest = low.max(high).max(at(a)).max(at(b));
        off(LOOP, path);
        self.fit(largest, 1);
        off(MEASURE, 4);
        off(MEASURE, 8);
        field(DC, part, 0);
        off(LOOP, 1 << 24);
        off(LOOP, 1 << 25);
    }

    /// The DC of I and of Q as the hardware finds them, added to what is set.
    /// None: no answer.
    unsafe fn find_dc(&mut self, from: Option<(u32, u32)>) -> Option<(u32, u32)> {
        for q in [false, true] {
            if let Some((i0, q0)) = from {
                field(DC, if q { 0xfff } else { 0xfff << 16 }, if q { q0 } else { i0 });
            }
            self.fit_dc(q);
            shifts();
            off(MEASURE, 1);
            phy::wait_us(1);
            field(LOOP, 3 << 28, q as u32);
            on(LOOP, 1 << 30);
            phy::wait_us(1);
            on(MEASURE, 1);
            if q {
                on(MEASURE, 1);
            }
            let answered = until("cal_no_dc", || reg_rd(FOUND_READY) & 1 != 0);
            off(MEASURE, 1);
            if !answered {
                return None;
            }
            let (now, more) = (reg_rd(DC as usize), reg_rd(FOUND));
            if q {
                field(DC, 0xfff, (now + (more >> 4)) & 0xfff);
                on(LOOP, 1 << 22);
            } else {
                field(DC, 0xfff << 16, ((now >> 16) + (more >> 20)) & 0xfff);
                on(LOOP, 1 << 23);
            }
        }
        let v = reg_rd(DC as usize);
        Some((v >> 16 & 0xfff, v & 0xfff))
    }

    /// Whether less power is left with `high`, `low` in `reg` than without.
    unsafe fn better(&mut self, reg: u32, dc: bool, high: u32, low: u32) -> bool {
        pair(reg, 0, 0);
        let left = left_coarse(dc);
        self.fit(left, 1);
        let without = left_fine(dc);
        pair(reg, high, low);
        without > left_fine(dc)
    }
}

const PATHS: [u32; 4] = [1 << 22, 1 << 23, 1 << 21, 1 << 20];

/// The power that is left, of the carrier (`dc`) or of the image.
unsafe fn left_coarse(dc: bool) -> u32 {
    on(MEASURE, 4);
    on(MEASURE, 8);
    on(LOOP, 1 << 24);
    field(LOOP, 1 << 25, dc as u32);
    PATHS.iter().for_each(|&p| on(LOOP, p));
    shifts();
    off(MEASURE, 1);
    phy::wait_us(100);
    let p = power();
    phy::wait_us(5);
    off(LOOP, 1 << 24);
    off(LOOP, 1 << 25);
    off(MEASURE, 4);
    off(MEASURE, 8);
    PATHS.iter().for_each(|&p| off(LOOP, p));
    p
}

unsafe fn left_fine(dc: bool) -> u32 {
    field(MEASURE, 7 << 4, 5);
    off(MEASURE, 4);
    off(MEASURE, 8);
    PATHS.iter().for_each(|&p| on(LOOP, p));
    on(LOOP, 1 << 24);
    field(LOOP, 1 << 25, dc as u32);
    shifts();
    off(MEASURE, 1);
    phy::wait_us(140);
    let p = power();
    phy::wait_us(5);
    off(LOOP, 1 << 24);
    off(LOOP, 1 << 25);
    PATHS.iter().for_each(|&p| off(LOOP, p));
    field(MEASURE, 7 << 4, 4);
    p
}

// ---- the search in the plane of the second pair

/// A field of the plane: how wide, how high, its center.
#[derive(Clone, Copy)]
struct Area {
    size: (i32, i32),
    at: (i32, i32),
}

/// A point: the power there, where it is, its number from 1 on.
#[derive(Clone, Copy)]
struct Point {
    power: u32,
    at: (i32, i32),
    number: usize,
}

impl Area {
    /// The best two of nine points, the first of equals.
    unsafe fn measure(&self) -> (Point, Point) {
        let first = |at: i32, size: i32| at - size / 2 + size / 3 - size / 6;
        let (x, y) = (first(self.at.0, self.size.0), first(self.at.1, self.size.1));
        on(LOOP, 1 << 24);
        off(LOOP, 1 << 25);
        let mut best = Point { power: 10000, at: (1, 1), number: 1 };
        let mut second = best;
        for k in 0..9 {
            let at = (x + k % 3 * (self.size.0 / 3), y + k / 3 * (self.size.1 / 3));
            pair(IMAGE, at.1 as u32, at.0 as u32);
            phy::wait_us(40);
            let p = Point { power: power(), at, number: k as usize + 1 };
            if p.power < best.power {
                second = best;
                best = p;
            } else if p.power < second.power {
                second = p;
            }
        }
        off(LOOP, 1 << 24);
        off(LOOP, 1 << 25);
        (best, second)
    }

    /// The next area: a third of this one around the best point; between the
    /// two best if they are equal (its test for "in one row" is off by one,
    /// and is kept).
    fn next(&self, best: &Point, second: &Point) -> Area {
        let third = (self.size.0 / 3, self.size.1 / 3);
        let nearer = |a: i32, b: i32| 2 * a / 3 + b / 3;
        let column = (best.number - 1) % 3 == (second.number - 1) % 3;
        let row = best.number / 3 == second.number / 3;
        let (a, b) = (best.at, second.at);
        if second.power > best.power || column && row {
            Area { size: third, at: a }
        } else if column {
            Area { size: (third.0, 2 * third.1), at: (a.0, nearer(a.1, b.1)) }
        } else if row {
            Area { size: (2 * third.0, third.1), at: (nearer(a.0, b.0), a.1) }
        } else {
            Area { size: (2 * third.0, 2 * third.1), at: ((a.0 + b.0) / 2, (a.1 + b.1) / 2) }
        }
    }
}

// ---- one analog gain of one of the RF's TX tables

/// Both pairs, packed as the DFE takes them; 0 where a pair does not help.
/// `weight` goes from one gain to the next. None: the hardware does not
/// answer.
unsafe fn corrections(table: usize, gain: u32, tone: u32, weight: &mut u32) -> Option<[u32; 2]> {
    let mut back = Loop { gain: 0, most: if table == 1 { 8 } else { 5 } };
    reg_wr(SELECT as usize, (table as u32) << 12 | gain << 8 | 0xff_c080);
    back.set(0);
    let (i, q) = loop {
        field(LOOP, 0xf << 8, *weight);
        pair(IMAGE, 0, 0);
        pair(DC, 0, 0);
        let found = back.find_dc(None)?;
        // too large for half the weight, if positive; the vendor's went on
        // below 0
        let large = |v: u32| (0x401..0x800).contains(&v);
        if *weight == 0 || !large(found.0) && !large(found.1) {
            break found;
        }
        *weight -= 1;
    };
    field(LOOP, 0xf << 8, *weight + 1);
    let (i, q) = back.find_dc(Some((i << 1, q << 1)))?;
    let mut dc = i << 16 | q | (*weight + 1 & 0xf) << 28;
    if !back.better(DC, true, i, q) {
        dc = 0;
    }

    pair(DC, dc >> 16, dc);
    off(LOOP, 1 << 30);
    off(LOOP, 3 << 28);
    field(TONE, 0xfff, tone);
    field(MEASURE, 7 << 4, 5);
    shape([1, 1, 1, 2, 3]);
    back.set(3);
    let mut area = Area { size: (600, 600), at: (0, 0) };
    let (mut round, mut louder) = (0, 0);
    while round < 5 {
        let (best, second) = area.measure();
        if round < 4 && best.power < 50 {
            back.more(&area);
        }
        if round == 0 && best.power == 0 && second.power == 0 {
            // nothing to see: more gain, three times
            back.set(back.gain + 2);
            louder += 1;
            round = (louder > 2) as u32;
        } else {
            area = area.next(&best, &second);
            round += 1;
        }
    }
    let (x, y) = (area.at.0 as u32 & 0xfff, area.at.1 as u32 & 0xfff);
    let v = reg_rd(LOOP as usize);
    let mut image = y << 16 | (v >> 12 & 7) << 28 | x | (v >> 16 & 7) << 12;
    let better = back.better(IMAGE, false, y, x);
    field(TONE, 0xfff, 0xc0);
    field(MEASURE, 7 << 4, 4);
    shape([1; 5]);
    if !better {
        image = 0;
    }
    Some([dc, image])
}

// ---- one frequency

/// The analog gains measured, by the RF's TX table; the others take the
/// nearest below, the lowest the first.
type Gains = [[u32; 3]; 3];
const GAINS_24: Gains = [[9, 11, 13], [0; 3], [0; 3]];
const GAINS_5: Gains = [[9, 12, 13], [8, 9, 12], [12, 13, 14]];

const FREQUENCIES: [u32; 7] = [2437, 5210, 5290, 5530, 5610, 5690, 5775];

const LEAK_KEPT: [u32; 19] = [
    RF_24, RF_04, RF_5C, RF_9C, RF_88, RF_3C, FILTERS, FILTERS + 4, FILTERS + 8, FILTERS + 12, FILTERS + 16, SHAPE, RF_00,
    RF_20, CLOCK_14, RF_60, DPD_PORT, SELECT, MODEM_RATE,
];
const LEAK_BACK: [(u32, u32); 31] = [
    (RF_3C, 1 << 15),
    (RF_3C, 7 << 12),
    (RF_24, 7 << 24),
    (RF_3C, 1 << 11),
    (RF_04, 1 << 18),
    (RF_04, 1 << 19),
    (RF_00, 1 << 23),
    (RF_00, 1 << 22),
    (RF_00, 1 << 20),
    (RF_00, 1 << 21),
    (RF_04, 1 << 17),
    (RF_04, 1 << 16),
    (RF_04, 1 << 15),
    (RF_04, 1 << 14),
    (RF_20, 1 << 18),
    (CLOCK_14, 3 << 12),
    (RF_5C, 3),
    (RF_60, 7 << 18),
    (RF_5C, 4),
    (RF_04, 1 << 23),
    (RF_04, 1 << 22),
    (RF_04, 1 << 21),
    (RF_04, 1 << 20),
    (RF_5C, 0xf0),
    (RF_9C, 1 << 7),
    (RF_9C, 7 << 4),
    (RF_9C, 1 << 10),
    (RF_9C, 3 << 8),
    (RF_88, 1 << 22),
    (RF_88, 1 << 21),
    (RF_88, 1 << 20),
];
const LEAK_BACK_THEN: [(u32, u32); 16] = [
    (FILTERS, 0x3fff),
    (FILTERS, 0x3fff << 16),
    (FILTERS + 4, 0x3fff),
    (FILTERS + 4, 0x3fff << 16),
    (FILTERS + 8, 0x3fff),
    (FILTERS + 8, 0x3fff << 16),
    (FILTERS + 12, 0x3fff),
    (FILTERS + 12, 0x3fff << 16),
    (FILTERS + 16, 0x3fff),
    (FILTERS + 16, 0x3fff << 16),
    (SHAPE, 0xf << 16),
    (SHAPE, 0xf << 12),
    (SHAPE, 0xf << 8),
    (SHAPE, 0xf << 4),
    (SHAPE, 0xf),
    (DPD_PORT, 1 << 31),
];

/// The corrections of the frequency that is set into its record, which every
/// switch loads. `sub_band`: 0 for 2.4 GHz, 1 to 6. False: gave up, what was
/// not reached stays as it was.
unsafe fn leakage(record: usize, sub_band: usize, gains: &Gains) -> bool {
    let kept = Kept::new(&LEAK_KEPT);
    steps(&[
        Step(RF_24, 7 << 24, 1 << 24),
        Step(RF_04, 0, 0x10_0000),
        Step(RF_04, 0, 0x20_0000),
        Step(RF_5C, 0xf0, 0xc0),
        Step(RF_9C, 0, 0x80),
        Step(RF_9C, 0x70, 0),
        Step(RF_9C, 0, 0x400),
        Step(RF_9C, 3 << 8, 1 << 8),
        Step(RF_88, 0x1_ff00, 0),
        Step(RF_88, 0, 0x2_0000),
        Step(RF_88, 0, 0x4_0000),
        Step(RF_3C, 0, 0x8000),
        Step(RF_3C, 0x7000, 0),
        Step(RF_3C, 0x800, 0),
    ]);
    stages_on();
    converters_reset();
    field(MODEM_RATE, 0xf << 28, 1);
    for k in 0..32 {
        phy::dpd_coefficient(k, 0);
    }
    steps(&[Step(DFE_26C, 0x200, 0), Step(DFE_26C, 0, 0x200), Step(DFE_26C, 0x200, 0)]);
    loop_on();

    let mut weight = 6;
    let mut answered = true;
    'tables: for table in [2, 1, 0] {
        if sub_band == 0 && table != 0 {
            continue;
        }
        for (k, &gain) in gains[table].iter().enumerate() {
            let tone = match (sub_band, gain) {
                (1 | 2, 13 | 14) => 0x600,
                (0, 13) => 0x190,
                (0 | 3.., 14) => 0x285,
                _ => 0x300,
            };
            let Some(found) = corrections(table, gain, tone, &mut weight) else {
                answered = false;
                break 'tables;
            };
            // the first pair of each table is "none"
            let to = (record + phy::CORRECTIONS + 0x20 * table + 8 * (k + 1)) as *mut u8;
            wr32(to, 0, found[0]);
            wr32(to, 4, found[1]);
        }
    }
    loop_off();
    kept.back(&LEAK_BACK);
    kept.back(&[(RF_88, 1 << 19)]);
    steps(&OFF_THEN_WIDE);
    kept.back(&LEAK_BACK_THEN);
    reg_wr(SELECT as usize, kept.was(SELECT));
    kept.back(&[(MODEM_RATE, 0xf << 28)]);
    answered
}

/// Which of the three corrections each entry of the TX gain table takes, into
/// the entry's bits 27 and 28. A group of 32 entries goes to one of the RF's
/// tables; those of the smallest gains stay without.
unsafe fn select(table: usize, five: bool, gains: &Gains) {
    // (group, the RF's table, the smallest gain)
    let groups: &[(usize, usize, u32)] = if five { &[(0, 2, 9), (1, 1, 8), (2, 0, 9)] } else { &[(1, 0, 0), (2, 0, 0)] };
    for &(group, of, least) in groups {
        for i in 0..32 {
            let at = (table + 0x80 * group + 4 * i) as *mut u8;
            let v = rd32(at, 0);
            let gain = v >> 8 & 0xf;
            if gain >= least {
                let which = 1 + (gain >= gains[of][1]) as u32 + (gain >= gains[of][2]) as u32;
                wr32(at, 0, v & !(3 << 27) | which << 27);
            }
        }
    }
}

/// Bits 2 and 3 of three gains' settings on the lower two sub-bands of
/// 5 GHz: which amplifiers run [I].
unsafe fn amplifiers(v: u32) {
    const AT: [usize; 3] = [0x4034_6cd4, 0x4034_6ed4, 0x4034_6ee4];
    phy::table_open(1);
    let was = AT.map(|a| reg_rd(a));
    for (a, w) in AT.into_iter().zip(was) {
        reg_wr(a, w & !0xc | v << 2);
    }
    phy::table_close(1);
}

// ---- the capacitor of the driver stage

const TONE_ON: [Step; 13] = [
    Step(DFE_2C, 0, 0x1_0000),
    Step(DFE_2C, 0, 0x2_0000),
    Step(DFE_2C, 0xf000, 0x6000),
    Step(DFE_2C, 0, 0x8_0000),
    Step(LOOP, 0, 0x80),
    Step(MEASURE, 0, 8),
    Step(DFE_26C, 3 << 10, 2 << 10),
    Step(DFE_24, 7 << 24, 6 << 24),
    Step(DFE_78, 0, 0x2000_0000),
    Step(DFE_78, 0x1000_0000, 0),
    Step(DPD_PORT, 0, 0x8000_0000),
    Step(DFE_30, 0, 0x100),
    Step(DFE_04, 0, 0x0100_0000),
];

unsafe fn tone_on() {
    steps(&[Step(DFE_24C, 0x200, 0), Step(TONE, 0x3fff << 12, 0x333 << 12)]);
    reg_wr(DFE_34 as usize, 8);
    steps(&[Step(DFE_CLOCKS, 0, 0x0100_0000), Step(DFE_08, 0, 0x0200_0000), Step(DFE_2C, 0x2_0000, 0)]);
    phy::wait_us(2);
    steps(&TONE_ON);
}

const TONE_OFF: [Step; 15] = [
    Step(DFE_CLOCKS, 0x0100_0000, 0),
    Step(DFE_2C, 0xf000, 0xa000),
    Step(DFE_2C, 0x2_0000, 0),
    Step(DFE_2C, 0x1_0000, 0),
    Step(DFE_2C, 0x8_0000, 0),
    Step(DFE_78, 0x2000_0000, 0),
    Step(DFE_78, 0x1000_0000, 0),
    Step(DFE_24, 0x1800_0000, 0),
    Step(DFE_08, 0x0200_0000, 0),
    Step(DFE_4C, 0x3ff << 16, 0x10 << 16),
    Step(LOOP, 0x80, 0),
    Step(MEASURE, 8, 0),
    Step(TONE, 0xfff, 0x80),
    Step(DFE_24, 7 << 24, 5 << 24),
    Step(DFE_04, 0x0100_0000, 0),
];

unsafe fn tone_off() {
    steps(&[Step(TONE, 0x1000_0000, 0), Step(DFE_24C, 0x200, 0), Step(TONE, 0x3fff << 12, 0x333 << 12)]);
    reg_wr(DFE_34 as usize, 0);
    steps(&TONE_OFF);
}

/// The tone's amplitude as it comes back.
unsafe fn amplitude() -> u32 {
    const LEVEL: u32 = 0x800;
    let (tone, dfe) = (reg_rd(TONE as usize), reg_rd(DFE_24 as usize));
    steps(&[
        Step(DFE_24, 0x2000_0000, 0),
        Step(DFE_24, 3 << 27, 1 << 27),
        Step(TONE, 3 << 26, 0),
        Step(TONE, 0xfff, 0x80),
    ]);
    phy::wait_us(300);
    field(TONE, 0xfff, LEVEL);
    reg_wr(DFE_34 as usize, 0);
    phy::wait_us(2);
    reg_wr(DFE_34 as usize, 8);
    phy::wait_us(300);
    on(DFE_24, 0x4000_0000);
    let v = reg_rd(AMPLITUDE) >> 16 & 0x3fff;
    off(DFE_24, 0x4000_0000);
    change(TONE as usize, 3 << 26, tone & 3 << 26);
    change(DFE_24 as usize, 3 << 27, dfe & 3 << 27);
    field(TONE, 0xfff, 0x80);
    v
}

const CAP_KEPT: [u32; 15] = [
    RF_3C, RF_24, RF_04, RF_5C, RF_9C, RF_88, RF_4C, RF_50, RF_00, RF_20, CLOCK_14, RF_60, DPD_PORT, SELECT, DFE_26C,
];
const CAP_BACK: [(u32, u32); 29] = [
    (RF_24, 7 << 24),
    (RF_4C, 1 << 6),
    (RF_50, 7 << 12),
    (RF_00, 1 << 23),
    (RF_00, 1 << 22),
    (RF_00, 1 << 20),
    (RF_00, 1 << 21),
    (RF_04, 1 << 18),
    (RF_04, 1 << 19),
    (RF_04, 1 << 17),
    (RF_04, 1 << 16),
    (RF_04, 1 << 15),
    (RF_04, 1 << 14),
    (RF_20, 1 << 18),
    (CLOCK_14, 3 << 12),
    (RF_5C, 3),
    (RF_60, 7 << 18),
    (RF_5C, 4),
    (RF_04, 1 << 23),
    (RF_04, 1 << 22),
    (RF_3C, 1 << 5),
    (RF_04, 1 << 21),
    (RF_04, 1 << 20),
    (RF_5C, 0xf0),
    (RF_9C, 1 << 7),
    (RF_9C, 7 << 4),
    (RF_9C, 1 << 10),
    (RF_9C, 3 << 8),
    (RF_3C, 7 << 2),
];

/// The setting of the capacitor with the largest amplitude, for all gains of
/// the RF's gain table `table` and for the RAM's behind it. Table 1 has
/// another stage's, two bits; the others four.
#[inline(never)]
pub unsafe extern "C" fn capacitor(table: u32) {
    let other = table == 1;
    let kept = Kept::new(&CAP_KEPT);
    agc_pulse();
    steps(&[
        Step(RF_3C, 0, 0x20),
        Step(RF_24, 7 << 24, 2 << 24),
        Step(RF_04, 0, 0x10_0000),
        Step(RF_04, 0, 0x20_0000),
        Step(RF_5C, 0xf0, 0xc0),
        Step(RF_4C, 7 << 3, 4 << 3),
        Step(RF_9C, 0, 0x400),
        Step(RF_9C, 3 << 8, 1 << 8),
        Step(RF_88, 0x1_ff00, 1 << 8),
        Step(RF_88, 0, 0x2_0000),
        Step(RF_88, 0, 0x4_0000),
        Step(RF_4C, 0, 0x40),
        Step(RF_50, 7 << 12, 0),
    ]);
    stages_on();
    off(DFE_26C, 0x100);
    converters_reset();
    tone_on();
    on(TONE, 0x1000_0000);
    on(DFE_24, 0x1800_0000);

    // the gain it is measured at, and the receiver's behind the coupler
    let (gain, select, receiver) = if other { (9, 0xff_d980, 1) } else { (12, 0xff_cc80 | table << 12, 0) };
    reg_wr(SELECT as usize, select);
    field(RF_4C, 7 << 3, receiver);
    field(RF_3C, 7 << 2, 4);

    // the words of an entry that hold the setting
    let set = |entry: usize, v: u32, put: &dyn Fn(usize, u32, u32)| {
        if other {
            put(entry, 1 << 31, 0);
            put(entry + 4, 1, 0);
            put(entry, 0, (v & 1) << 31);
            put(entry + 4, 0, v >> 1 & 1);
        } else {
            put(entry + 8, 0xf << 13, v << 13);
        }
    };
    let in_rf = |at: usize, clear: u32, v: u32| unsafe { change(at, clear, v) };
    let in_ram = |at: usize, clear: u32, v: u32| unsafe { wr32(at as *mut u8, 0, rd32(at as *mut u8, 0) & !clear | v) };
    let entry = |k: usize| phy::RF_GAIN_TABLE + 0x100 * table as usize + 0x10 * k;

    let (mut best, mut most) = (0, 0);
    for v in 0..if other { 4 } else { 16 } {
        phy::table_open(1);
        set(entry(gain), v, &in_rf);
        phy::table_close(1);
        let a = amplitude();
        if a > most {
            (best, most) = (v, a);
        }
    }
    let ram = phy::gain_table_5(table as usize);
    phy::table_open(1);
    for k in 0..16 {
        set(entry(k), best, &in_rf);
        set(ram + 0xc * k, best, &in_ram);
    }
    phy::table_close(1);

    kept.back(&[(RF_88, 1 << 22), (RF_88, 1 << 21), (RF_88, 1 << 20), (RF_88, 1 << 19)]);
    tone_off();
    kept.back(&CAP_BACK);
    steps(&OFF_THEN_WIDE);
    kept.back(&[(DPD_PORT, 1 << 31)]);
    reg_wr(SELECT as usize, kept.was(SELECT));
    kept.back(&[(DFE_26C, 1 << 8)]);
    agc_pulse();
}

// ---- all of it

/// Bits 17 to 19 of the second word of every entry of the RF's DC tables
/// are off meanwhile.
const DC_TABLES: [usize; 5] = [0, 2, 1, 3, 4];
const DC_WORD: u32 = 7 << 17;

#[inline(never)]
pub unsafe extern "C" fn all(capacitors: u32) {
    let entry = |table: usize, k: usize| phy::RF_DC_TABLE + 0x200 * table + 0x20 * k + 4;
    let bit = reg_rd(RF_10 as usize) & 1;
    off(RF_10, 1);
    let mut words = [[0u32; 16]; 5];
    phy::table_open(0);
    for (words, table) in words.iter_mut().zip(DC_TABLES) {
        for (k, w) in words.iter_mut().enumerate() {
            *w = reg_rd(entry(table, k)) & DC_WORD;
            change(entry(table, k), DC_WORD, 0);
        }
    }
    phy::table_close(0);
    agc_pulse();
    for mhz in FREQUENCIES {
        agc_pulse();
        let five = mhz > 5000;
        let gains = if five { &GAINS_5 } else { &GAINS_24 };
        phy::set_20mhz(mhz);
        let (record, table) = phy::records(five, mhz);
        let sub_band = if five { phy::sixth(mhz) + 1 } else { 0 };
        let lower = matches!(sub_band, 1 | 2);
        if lower {
            amplifiers(1);
        }
        let answered = leakage(record, sub_band, gains);
        if lower {
            amplifiers(3);
        }
        phy::wait_us(10_000);
        if !answered {
            log::event("cal_leakage_given_up", &[mhz]);
            break;
        }
        select(table, five, gains);
        if five && capacitors != 0 {
            capacitor(1);
            capacitor(2);
        }
    }
    phy::table_open(0);
    for (words, table) in words.iter().zip(DC_TABLES) {
        for (k, w) in words.iter().enumerate() {
            change(entry(table, k), DC_WORD, *w);
        }
    }
    phy::table_close(0);
    change(RF_10 as usize, 1, bit);
}
