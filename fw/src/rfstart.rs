// SPDX-License-Identifier: MIT
//! The start of the RF: the two supplies, the registers, the converters'
//! clocks, the thermometer and the amplifiers' current. Each but the registers
//! is a short search: set, measure, set again. One converter measures all of
//! them.
//!
//! The vendor's functions computed in double
//! precision; whole numbers (and `f32` for the current) say the same here.
//! They waited for the converter for ever: here a search that gets no answer
//! leaves what it found.

use crate::{
    log,
    mem::{rd32, rd8, reg_rd, reg_wr, wr32, wr8},
    phy::{self, change, steps, Step},
    pmu, vendor,
};

// ---- the converter

const ADC: usize = 0x4010_d000;
const ADC_START: usize = ADC + 4;
/// What it measures and how [I], per use.
const ADC_INPUT: u32 = ADC as u32 + 8;
const ADC_MODE: u32 = ADC as u32 + 0xc;
const ADC_RESULT: usize = ADC + 0x10;
/// 1: a result is there; written back.
const ADC_DONE: usize = ADC + 0x1c;
/// Its clock [I]; every use writes the same.
const ADC_CLOCK: usize = 0x4010_0038;
/// What it reads at zero volts; it goes both ways from there.
const HALF: i32 = 0x8080;
/// How long a result is waited for, µs.
const ADC_LIMIT: u32 = 100_000;

/// One conversion, as a difference from zero. None: no result in time.
unsafe fn convert() -> Option<i32> {
    reg_wr(ADC_START, 1);
    let from = reg_rd(vendor::REG_TIME);
    while reg_rd(ADC_DONE) != 1 {
        if reg_rd(vendor::REG_TIME).wrapping_sub(from) > ADC_LIMIT {
            log::event("adc_timeout", &[reg_rd(ADC_INPUT as usize)]);
            return None;
        }
    }
    reg_wr(ADC_DONE, 1);
    Some(reg_rd(ADC_RESULT) as i32 - HALF)
}

// ---- the supplies

/// A supply that the PMU sets in steps.
struct Supply {
    register: u32,
    mask: u32,
    lowest: i32,
    highest: i32,
    /// mV: what is wanted, and what the converter's half range stands for.
    target: i32,
    half_range: i32,
    /// From this many mV off, a first jump: steps for a volt.
    far: i32,
    steps_a_volt: i32,
    /// Take the setting that is nearest, not the lowest that is enough.
    nearest: bool,
}

const CORE: Supply = Supply {
    register: 0x7000_103c,
    mask: 0x1f,
    lowest: 13,
    highest: 31,
    target: 880,
    half_range: 1214,
    far: 48,
    steps_a_volt: 55,
    nearest: false,
};
const RF: Supply = Supply {
    register: 0x7000_1030,
    mask: 0x3f,
    lowest: 12,
    highest: 32,
    target: 1350,
    half_range: 1619,
    far: 50,
    steps_a_volt: 40,
    nearest: true,
};

impl Supply {
    unsafe fn set(&self, to: i32) {
        pmu::change(self.register, to as u32, self.mask);
    }

    /// mV above the target.
    unsafe fn off(&self) -> Option<i32> {
        Some(convert()? * self.half_range / HALF - self.target)
    }

    /// The setting to take, from `start` that gave `off`. After a first jump
    /// that went too far the vendor's went on from the wrong side of `start`;
    /// this one goes back from where it is, and stays when it is right on the
    /// target (the vendor's took one step more). Where the jump would leave
    /// the range (the vendor: 7 to 13 steps on) the measurement is not to be
    /// trusted: `start` stays.
    unsafe fn search(&self, start: i32, mut off: i32) -> Option<i32> {
        let range = self.lowest..=self.highest;
        let mut at = start;
        if off.abs() >= self.far {
            at -= off * self.steps_a_volt / 1000;
            if !range.contains(&at) {
                return Some(start);
            }
            self.set(at);
            off = self.off()?;
        }
        let up = if off < 0 { 1 } else { -1 };
        while off != 0 && range.contains(&(at + up)) {
            self.set(at + up);
            let now = self.off()?;
            if now == 0 || (now < 0) != (off < 0) {
                let take = if self.nearest { now.abs() <= off.abs() } else { now >= 0 };
                return Some(if take { at + up } else { at });
            }
            at += up;
            off = now;
        }
        Some(at)
    }

    unsafe fn trim(&self, name: &str) {
        let before = self.off();
        let start = pmu::read(self.register) & self.mask;
        let to = match before {
            Some(off) => self.search(start as i32, off),
            None => None,
        };
        self.set(to.unwrap_or(start as i32));
        let after = if to.is_some() { self.off() } else { None };
        let mv = |off: Option<i32>| off.map_or(0, |o| (o + self.target) as u32);
        log::event(name, &[mv(before), start, mv(after), to.map_or(u32::MAX, |t| t as u32)]);
    }
}

/// The core's supply, 0.88 V.
#[inline(never)]
pub unsafe extern "C" fn supply_core() {
    reg_wr(ADC_CLOCK, 0x128);
    steps(&[Step(ADC_INPUT, 0x1fff_000f, 0x0200_000b), Step(ADC_MODE, 0x1fff_ffff, 0x0a0e_a5e5)]);
    CORE.trim("supply_core");
}

/// The RF's supply, 1.35 V, which the PMU has to put on the converter's
/// input first.
#[inline(never)]
pub unsafe extern "C" fn supply_rf() {
    const TEST_POINT: u32 = 0x7000_1004;
    const TEST_MASK: u32 = 0x3c00;
    reg_wr(ADC_CLOCK, 0x128);
    steps(&[Step(ADC_MODE, 0x1fff_ffff, 0x0a0e_a5e4)]);
    pmu::change(TEST_POINT, 0x400, TEST_MASK);
    steps(&[Step(ADC_INPUT, 0x1fff_000f, 0x1200_000f)]);
    RF.trim("supply_rf");
    pmu::change(TEST_POINT, 0, TEST_MASK);
}

// ---- the registers

/// "The front end's lines are ours" [I], and the byte the PHY asks.
const LINES: usize = 0x4003_5094;
const LINES_OURS: u32 = 0x20;
const CRYSTAL_MHZ: usize = crate::data::place!(crystal_mhz);

/// The converters' clock multiplier started, on 280 MHz, if it is not; the
/// digital front end's and the RF's registers as every channel wants them.
/// What the fields are is not known.
#[inline(never)]
pub unsafe extern "C" fn registers() {
    let duty = phy::DUTY as *mut u8;
    for (i, d) in [0x4a, 0x50, 0x4e].into_iter().enumerate() {
        wr8(duty, i, d);
    }
    phy::take(phy::LOCK_CLOCK);
    change(0x4058_0018, 2, 0);
    if reg_rd(phy::CLOCK_IN_USE) & 1 == 0 {
        phy::clock_280(1, 0);
        steps(&[Step(0x4050_9004, 0xf, 4), Step(0x4050_9010, 0, 2)]);
    }
    phy::give(phy::LOCK_CLOCK);
    steps(&[
        Step(0x4034_4068, 0x3c00_0000, 0x3000_0000),
        Step(0x4050_9010, 0x01c0_0000, 0x0040_0000),
        Step(0x4050_900c, 0, 0x0007_8000),
        Step(0x4050_9010, 0x0000_0002, 0),
        Step(0x4034_4074, 0, 0x0000_00f0),
        Step(0x4034_4074, 0, 0x0000_000f),
        Step(0x4034_4048, 0x0000_001c, 0x0000_000c),
        Step(0x4034_4048, 0x0078_0000, 0x0020_0000),
        Step(0x4034_4068, 0x0000_00f0, 0x0000_0060),
        Step(0x4034_4010, 0x0000_0001, 0),
        Step(0x4034_4074, 0x0000_1f00, 0x0000_1000),
        Step(0x4034_405c, 0, 0x0000_0008),
        Step(0x4034_405c, 0x0000_0003, 0),
        Step(0x4034_4020, 0x0004_0000, 0),
        Step(0x4034_405c, 0x0000_0004, 0),
        Step(0x4034_4010, 0x0000_0c00, 0x0000_0800),
        Step(0x4034_4008, 0x0000_c000, 0),
        Step(0x4034_2138, 0xff00_0000, 0x1000_0000),
    ]);
    change(0x4034_2018, 0x0003_ff00, (rd8(CRYSTAL_MHZ as *mut u8, 0) as u32) << 8);
    steps(&[
        Step(0x4034_201c, 0, 0x8000_0000),
        Step(0x4034_2014, 0, 0x0000_1000),
        Step(0x4034_2018, 0x0004_0000, 0),
        Step(0x4034_201c, 0x4000_0000, 0),
        Step(0x4034_4084, 0x0000_0002, 0),
        Step(0x4034_4084, 0, 0x0000_0001),
        Step(0x4034_4050, 0xfc00_0000, 0x7c00_0000),
        Step(0x4034_4050, 0x03f8_0000, 0x03d0_0000),
        Step(0x4034_4068, 0x00f0_0000, 0x00e0_0000),
    ]);
    let external = reg_rd(LINES) & LINES_OURS != 0;
    wr8(phy::EXTERNAL_FRONT_END as *mut u8, 0, external as u8);
    if external {
        steps(&[
            Step(0x4034_403c, 0x000f_0000, 0),
            Step(0x4034_403c, 0x00f0_0000, 0),
            Step(0x4034_4054, 0x0000_8000, 0),
            Step(0x4034_4040, 0x0000_0380, 0x0000_0200),
        ]);
    }
    steps(&[
        Step(0x4034_4014, 0xfc00_0000, 0xa000_0000),
        Step(0x4034_4014, 0x03f0_0000, 0x0180_0000),
        Step(0x4058_0010, 0, 0x0000_0010),
        Step(0x4034_401c, 0x0000_0038, 0),
        Step(0x4034_4024, 0x0000_0003, 0x0000_0002),
        Step(0x4034_402c, 0, 0x0000_c000),
        Step(0x4034_402c, 0, 0x0003_0000),
        Step(0x4034_4000, 0, 0x4000_0000),
        Step(0x4034_4000, 0, 0x8000_0000),
    ]);
}

// ---- the clock's duty

/// The duty of the converters' clock as it runs, measured, set and kept for
/// `phy` in `DUTY` at `index` (1: 280 MHz, 2: 320 MHz). A comparator says
/// "more" or "less" of a setting: from four sides, both ways round and from
/// below and above, until it turns over; the mean.
///
/// The multiplier has only just been started: without a wait the first
/// answer was wrong in three of thirteen starts at 320 MHz (0x3f where the
/// other three searches say 0x45 and 0x46, the mean 0x44). The vendor's had
/// none and was not seen to go wrong.
#[inline(never)]
pub unsafe extern "C" fn clock_duty(index: u32) {
    const DUTY_CONTROL: usize = phy::CLOCK_DUTY;
    const COMPARE: usize = 0x4050_901c;
    const COMPARE_GO: u32 = 1 << 14;
    const COMPARE_MORE: u32 = 1 << 3;
    const SETTLE: u32 = 200;
    let set = |duty: u32| change(DUTY_CONTROL, 0x7f << 10, duty << 10);
    change(DUTY_CONTROL, 0, 0x10);
    change(COMPARE, 0x3f00, 0x300);
    phy::wait_us(SETTLE);
    let (mut start, mut sum, mut each) = (0x40u32, 0, 0);
    for swapped in [false, true] {
        change(DUTY_CONTROL, 1 << 9, (swapped as u32) << 9);
        for away in [10i32, -10] {
            set(start);
            let mut duty = start;
            let mut last = None;
            for _ in 0..128 {
                change(COMPARE, 0, COMPARE_GO);
                phy::wait_us(5);
                change(COMPARE, COMPARE_GO, 0);
                phy::wait_us(5);
                let more = reg_rd(DUTY_CONTROL) & COMPARE_MORE != 0;
                if last.is_some_and(|l| l != more) {
                    break;
                }
                duty = if more == swapped { duty.saturating_sub(1) } else { (duty + 1).min(0x7f) };
                set(duty);
                last = Some(more);
            }
            sum += duty;
            each = each << 8 | duty;
            let next = duty as i32 + if duty > 0x40 { away } else { -away };
            start = next.clamp(0, 0x7f) as u32;
        }
    }
    let mean = (sum + 2) / 4;
    set(mean);
    wr8(phy::DUTY as *mut u8, index as usize, mean as u8);
    log::event("clock_duty", &[index, mean, each]);
}

// ---- the thermometer

/// °C, no more than 127.
#[inline(never)]
pub unsafe extern "C" fn temperature() -> i32 {
    reg_wr(ADC, 0);
    reg_wr(ADC_CLOCK, 0x128);
    steps(&[
        Step(ADC_INPUT, 0x0fff_0000, 0x0200_0000),
        Step(ADC_MODE, 0x1fe7_f002, 0x0a06_a000),
        Step(ADC_MODE, 0x0018_07fc, 0x0010_0230),
    ]);
    // (without an answer: what the target of the current is made for)
    convert().map_or(35, |v| ((v * 330 + 47 * HALF) / HALF).min(127))
}

// ---- the amplifiers' current

/// The channel each is measured on: {band, width, primary, center, second
/// center, power, flags}.
const CHANNEL_5: [u16; 5] = [1, 5610, 5610, 0, 0];
const CHANNEL_24: [u16; 5] = [0, 2442, 2442, 0, 0];
/// The transmitter without a signal: a register's bit 31 each [I], and a
/// constant in place of the signal.
const TX_CONSTANT: usize = 0x4034_2270;
const TX_CONSTANT_ON: usize = 0x4034_2274;
const TX_ON: usize = 0x4034_4004;
/// Bits 19 to 22: parts of the transmitter switched by hand [I].
const TX_PARTS: usize = 0x4034_4088;
/// The fields that set the current: on 5 GHz one of three bits and one of
/// four, each in two registers; on 2.4 GHz one of three bits.
const BIAS_5: [usize; 2] = [0x4034_4030, 0x4034_4034];
const BIAS_24: usize = 0x4034_4038;
/// The TX gain table of 5 GHz, three words an entry; bits 2 and 3 of the
/// second word say which of the two amplifiers are on [I].
const GAIN_5: usize = crate::data::gain_5_high(1) as usize;
/// mA for one of the converter's units [I], over a resistor's 1.552.
const MA: f32 = 1214.0 / HALF as f32 * 32.0 * 1.06 / 1552.0;

unsafe fn amplifiers_on(which: u32) {
    for i in 0..16 {
        let at = (GAIN_5 + 12 * i) as *mut u8;
        wr32(at, 4, rd32(at, 4) & !0xc | which << 2);
    }
    phy::table_load(1, 16, 16, GAIN_5 as *const u32);
}

unsafe fn current_5() -> Option<f32> {
    amplifiers_on(1);
    let a = convert();
    amplifiers_on(2);
    let b = convert();
    amplifiers_on(3);
    Some((8 * a? + 6 * b?) as f32 * MA)
}

unsafe fn current_24() -> Option<f32> {
    Some((16 * convert()?) as f32 * MA)
}

/// The first field takes what it can of the offset, the second the rest.
unsafe fn bias_5(offset: i32) {
    let first = (4 + offset).clamp(0, 7);
    let second = (8 + 4 + offset - first).clamp(0, 15);
    change(BIAS_5[0], 7, first as u32);
    change(BIAS_5[1], 7 << 12, (first as u32) << 12);
    change(BIAS_5[0], 0xf << 3, (second as u32) << 3);
    change(BIAS_5[1], 0xf << 15, (second as u32) << 15);
}

unsafe fn bias_24(offset: i32) {
    change(BIAS_24, 7 << 26, ((4 + offset).clamp(0, 7) as u32) << 26);
}

/// `set` in steps from the middle until `current` passes `target`; the
/// nearer of the last two. None (and the middle) without an answer.
unsafe fn settle(set: unsafe fn(i32), most: i32, current: unsafe fn() -> Option<f32>, target: i32) -> Option<i32> {
    let off = || Some(current()? - target as f32);
    let run = || {
        let mut last = off()?;
        let up = if last < 0.0 { 1 } else { -1 };
        let mut at = 0;
        while last != 0.0 && at != up * most {
            set(at + up);
            let now = off()?;
            if last * now <= 0.0 {
                if last.abs() <= now.abs() {
                    set(at);
                    return Some(at);
                }
                return Some(at + up);
            }
            at += up;
            last = now;
        }
        Some(at)
    };
    set(0);
    let to = run();
    if to.is_none() {
        set(0);
    }
    to
}

/// The transmitter on and without a signal while `f` measures: `own` is the
/// register's bit that puts this band's current on the converter [I].
unsafe fn transmitting<R>(channel: &[u16; 5], own: (usize, u32), constant: u32, f: impl FnOnce() -> R) -> R {
    const PARTS: [(u32, bool); 4] = [(1 << 19, false), (1 << 20, true), (1 << 21, true), (1 << 22, true)];
    reg_wr(ADC_CLOCK, 0x128);
    steps(&[Step(ADC_MODE, 0x1fff_ffff, 0x0a0e_a5e4), Step(ADC_INPUT, 0x1fff_000f, 0x1200_000d)]);
    change(own.0, 0, own.1);
    change(0x4034_403c, 1, 0);
    phy::set_channel(channel.as_ptr().cast(), 0);
    change(TX_CONSTANT_ON, 0, 1 << 31);
    reg_wr(TX_CONSTANT, constant);
    change(TX_ON, 0, 1 << 31);
    let parts = reg_rd(TX_PARTS);
    for (bit, on) in PARTS {
        change(TX_PARTS, bit, if on { bit } else { 0 });
    }
    let r = f();
    change(TX_CONSTANT_ON, 1 << 31, 0);
    change(TX_ON, 1 << 31, 0);
    change(own.0, own.1, 0);
    for (bit, _) in PARTS {
        change(TX_PARTS, bit, parts & bit);
    }
    r
}

/// The current on 5 GHz to `target` mA: the steps from the middle it took.
#[inline(never)]
pub unsafe extern "C" fn current_to_5(target: i32) -> i32 {
    let f = || settle(bias_5, 7, current_5, target);
    transmitting(&CHANNEL_5, (0x4034_403c, 2), 0x00ff_dc90, f).unwrap_or(-99)
}

/// The same on 2.4 GHz.
#[inline(never)]
pub unsafe extern "C" fn current_to_24(target: i32) -> i32 {
    let f = || settle(bias_24, 4, current_24, target);
    transmitting(&CHANNEL_24, (0x4034_4040, 0x2000_0000), 0x00ff_cb80, f).map_or(-99, |at| at.min(3))
}
