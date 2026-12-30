// SPDX-License-Identifier: MIT
//! The chip's lines that wake the host, and the one the host wakes Bluetooth
//! with. Bluetooth's own firmware runs on a processor of its own [I]; what
//! goes between it and the host by wire goes through ours.
//!
//! - line 1, out: Wi-Fi wakes the host (`hostmsg::wake_host`,
//!   `sdio::host_took`);
//! - line 2, out: Bluetooth wakes the host. Its firmware asks with a bit of
//!   the mailbox between the two, and gets one back; the line goes back when
//!   the host answers on line 3;
//! - line 3, in: the host wakes Bluetooth, passed on through the mailbox.
//!
//! `CFG_WAKE_LOW` in the image's configuration turns 1 and 2 round.
//!
//! The vendor's code has a table of handlers for eight lines, of
//! which only line 3's was ever set. Not ported: bit 27 of the mailbox, the
//! coexistence grant that the vendor's connection code asked for before it
//! authenticated (it is only acknowledged).

use crate::{
    log,
    mem::{reg_rd, reg_wr, rd8, wr32},
    timer,
    vendor::{self, hostif},
};

/// Pads: the function of line n in bits 0-3, 0 = GPIO.
const PADS: usize = 0x4050_4080;
const LEVEL: usize = 0x4050_5000;
const ENABLE: usize = 0x4050_5004;
const OUTPUT: usize = 0x4050_5008;
/// Interrupt on a level (1) or an edge (0) [I].
const INT_LEVEL: usize = 0x4050_500c;
const INT_BOTH: usize = 0x4050_5010;
const INT_ON: usize = 0x4050_5018;
const INT_STATUS: usize = 0x4050_5020;
const INT_ACK: usize = 0x4050_5024;
/// Two that belong to an input with an interrupt [I: debouncing]: the line's
/// bit, and three bits for each four lines.
const INPUT_A: usize = 0x4050_5028;
const INPUT_B: usize = 0x4050_502c;

/// The mailbox between the two processors: set, acknowledge, what is set
/// for us.
const MAIL_SET: usize = 0x4003_5000;
const MAIL_ACK: usize = 0x4003_5008;
const MAIL_STATUS: usize = 0x4003_501c;
const MAIL_HOST_AWAKE: u32 = 1 << 18;
const MAIL_HOST_LOW: u32 = 1 << 19;
/// Bluetooth's answer to one of ours, and its request; the same bits.
const MAIL_ANSWER: u32 = 1 << 22;
const MAIL_WAKE_HOST: u32 = 1 << 23;
const MAIL_COEX_GRANT: u32 = 1 << 27;
/// Wakes Bluetooth's processor [I].
const PMU_WAKE: usize = 0x4050_6004;
const PMU_WAKE_BT: u32 = 1 << 22;

const BT_WAKES_HOST: u32 = 2;
const HOST_WAKES_BT: u32 = 3;
/// How long until Bluetooth's line goes back by itself, µs (with
/// `CFG_WAKE_TIMER`, which is off).
const LINE_BACK: u32 = 6000;

/// The interrupt controller: the lines' interrupt is 23.
const NVIC_ISER: usize = 0xe000_e100;
const NVIC_IPR: usize = 0xe000_e400;
const IRQ: usize = 23;
const PRIORITY: u8 = 0xfc;

/// A timer's fields: function and argument.
const T_FUNC: usize = 4;
const T_ARG: usize = 8;

unsafe fn or(reg: usize, bits: u32) {
    reg_wr(reg, reg_rd(reg) | bits);
}

unsafe fn and_not(reg: usize, bits: u32) {
    reg_wr(reg, reg_rd(reg) & !bits);
}

/// Line `n` high or low.
unsafe fn drive(n: u32, high: bool) {
    if high {
        or(LEVEL, 1 << n);
    } else {
        and_not(LEVEL, 1 << n);
    }
}

/// A line that wakes the host, active or at rest: the configuration says
/// which level that is.
pub unsafe fn wake_line(n: u32, active: bool) {
    let low = rd8(hostif::CFG_WAKE_LOW as *mut u8, 0) != 0;
    drive(n, active != low);
}

unsafe extern "C" fn wifi_line_back(_: u32) {
    wake_line(hostif::WAKE_LINE, false);
}

unsafe extern "C" fn bt_line_back(_: u32) {
    wake_line(BT_WAKES_HOST, false);
}

/// The pad is the line's.
unsafe fn take_pad(n: u32) {
    and_not(PADS + 4 * n as usize, 0xf);
    or(ENABLE, 1 << n);
}

/// The lines at start, both outputs at rest.
#[inline(never)]
pub unsafe extern "C" fn init() {
    for n in [hostif::WAKE_LINE, BT_WAKES_HOST] {
        take_pad(n);
        or(OUTPUT, 1 << n);
    }
    for n in [hostif::WAKE_LINE, BT_WAKES_HOST] {
        wake_line(n, false);
    }
    and_not(OUTPUT, 1 << HOST_WAKES_BT);
    watch(HOST_WAKES_BT);
    for (t, f) in [
        (hostif::WAKE_TIMER, wifi_line_back as unsafe extern "C" fn(u32)),
        (hostif::BT_WAKE_TIMER, bt_line_back),
    ] {
        wr32(t as *mut u8, T_FUNC, f as usize as u32);
        wr32(t as *mut u8, T_ARG, 0);
    }
}

/// An interrupt on each edge of an input .
unsafe fn watch(n: u32) {
    let bit = 1 << n;
    take_pad(n);
    and_not(OUTPUT, bit);
    or(INPUT_A, bit);
    and_not(INT_LEVEL, bit);
    or(INT_BOTH, bit);
    reg_wr(INT_ACK, bit);
    or(INT_ON, bit);
    or(INPUT_B, 7 << (n & !3));
    if reg_rd(NVIC_ISER) & (1 << IRQ) == 0 {
        ((NVIC_IPR + IRQ) as *mut u8).write_volatile(PRIORITY);
        reg_wr(NVIC_ISER, 1 << IRQ);
    }
}

/// IRQ 23: a line has changed. Highest line first.
pub unsafe extern "C" fn lines_irq() {
    loop {
        let status = reg_rd(INT_STATUS);
        if status == 0 || status >= 1 << 8 {
            return;
        }
        let n = 31 - status.leading_zeros();
        reg_wr(INT_ACK, 1 << n);
        core::arch::asm!("isb", options(nostack, preserves_flags));
        if n == HOST_WAKES_BT {
            host_wakes_bt();
        }
    }
}

/// Line 3 has changed: high, the host is awake; low, Bluetooth's own line
/// goes back [I: the host has answered]. Bluetooth hears of both.
unsafe fn host_wakes_bt() {
    let high = reg_rd(LEVEL) & (1 << HOST_WAKES_BT) != 0;
    log::event("host_wakes_bt", &[high as u32]);
    if !high {
        wake_line(BT_WAKES_HOST, false);
    }
    reg_wr(MAIL_SET, if high { MAIL_HOST_AWAKE } else { MAIL_HOST_LOW });
    or(PMU_WAKE, PMU_WAKE_BT);
}

/// IRQ 38: the mailbox from Bluetooth's processor. One bit at a time: the
/// interrupt comes again for the others.
pub unsafe extern "C" fn mail_irq() {
    let status = reg_rd(MAIL_STATUS);
    for bit in [MAIL_HOST_AWAKE, MAIL_HOST_LOW, MAIL_ANSWER] {
        if status & bit != 0 {
            reg_wr(MAIL_ACK, bit);
            return;
        }
    }
    if status & MAIL_WAKE_HOST != 0 {
        reg_wr(MAIL_ACK, MAIL_WAKE_HOST);
        log::event("bt_wakes_host", &[status]);
        wake_line(BT_WAKES_HOST, true);
        reg_wr(MAIL_SET, MAIL_ANSWER);
        if rd8(hostif::CFG_WAKE_TIMER as *mut u8, 0) == 1 {
            let at = reg_rd(vendor::REG_TIME).wrapping_add(LINE_BACK);
            timer::set(hostif::BT_WAKE_TIMER as *mut u8, at);
        }
    } else if status & MAIL_COEX_GRANT != 0 {
        reg_wr(MAIL_ACK, MAIL_COEX_GRANT);
    }
}
