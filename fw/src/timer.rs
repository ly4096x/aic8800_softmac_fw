// SPDX-License-Identifier: MIT
//! MM's timers, which are the firmware's timer service: the vendor's
//! `mm_timer_set`, `mm_timer_clear`, `mm_timer_active` and
//! `mm_timer_schedule`, and the interrupt of the always-on timer block behind
//! them (IRQ 21).
//!
//! A timer is `{next, callback, argument, time}`, the time in microseconds
//! of the always-on counter. The running timers are one list sorted by time
//! (0x190ff8, `{first, last}`; a timer goes
//! behind those with the same time), the first one's time in the
//! block's compare register. Its interrupt sets kernel event 29; the event's
//! handler calls, in thread mode and with interrupts on, every timer due
//! within 50 µs, and sets the compare for the next. Set and clear may be
//! called from anywhere (the vendor's kind of critical section).
//!
//! Unlike the vendor's: a timer set for a time already past fires at once
//! (the vendor's printed "timer past" and stopped the firmware in an
//! assertion); a timer without a callback is logged and dropped (the same).

use crate::mem::{rd32, reg_rd, reg_wr, vendor_critical, wr32};
use crate::{log, vendor};

/// The list of running timers.
const LIST: usize = 0x0019_0ff8;
const L_FIRST: usize = 0;
const L_LAST: usize = 4;
/// A timer.
const T_NEXT: usize = 0;
const T_CB: usize = 4;
const T_ARG: usize = 8;
const T_TIME: usize = 12;
/// The always-on timer block: command (clear the compare event, enable and
/// disable its interrupt, acknowledge the other source), status (bit 10 the
/// compare, bit 14 the other source), compare.
const REG_CONTROL: usize = 0x4050_1000;
const REG_RATE: usize = 0x4050_1004;
const REG_TIMES: [usize; 2] = [0x4050_1010, 0x4050_1014];
const NVIC_ISER: usize = 0xe000_e100;
const REG_CMD: usize = 0x4050_1008;
const REG_STATUS: usize = 0x4050_100c;
const REG_COMPARE: usize = 0x4050_1030;
const CMD_CLEAR: u32 = 0x4_0000;
const CMD_ENABLE: u32 = 4;
const CMD_DISABLE: u32 = 0x400;
const CMD_ACK_OTHER: u32 = 0x40_0000;
const STATUS_COMPARE: u32 = 1 << 10;
const STATUS_OTHER: u32 = 1 << 14;
/// The kernel's timer event.
const EVT_TIMER: u32 = 0x2000_0000;
/// A timer due sooner than this is called now rather than waited for.
const SOON: i32 = 50;

/// What the timers have done (`tools/exp-smac.sh timers`).
#[repr(C)]
struct Seen {
    sets: u32,
    clears: u32,
    /// Set for a time already past (the vendor's stopped there).
    past: u32,
    fired: u32,
    /// Interrupts; event runs; timers without a callback.
    irqs: u32,
    runs: u32,
    no_callback: u32,
}

#[used]
static mut SEEN: Seen = Seen { sets: 0, clears: 0, past: 0, fired: 0, irqs: 0, runs: 0, no_callback: 0 };

macro_rules! count {
    ($field:ident) => {
        let s = &raw mut SEEN;
        (*s).$field = (*s).$field.wrapping_add(1);
    };
}

#[inline(always)]
unsafe fn now() -> u32 {
    reg_rd(vendor::REG_TIME)
}

#[inline(always)]
unsafe fn first() -> *mut u8 {
    rd32(LIST as *mut u8, L_FIRST) as *mut u8
}

/// The time from now to `time`, signed (the counter wraps).
#[inline(always)]
unsafe fn until(time: u32) -> i32 {
    time.wrapping_sub(now()) as i32
}

/// The compare register for the first timer, or its interrupt off.
unsafe fn program() {
    let f = first();
    if f.is_null() {
        reg_wr(REG_CMD, CMD_DISABLE);
    } else {
        reg_wr(REG_CMD, CMD_CLEAR);
        reg_wr(REG_COMPARE, rd32(f, T_TIME));
        reg_wr(REG_CMD, CMD_ENABLE);
    }
}

/// `t` out of the list, wherever it is (nothing if it is not in it).
unsafe fn extract(t: *mut u8) {
    let list = LIST as *mut u8;
    let mut prev: *mut u8 = core::ptr::null_mut();
    let mut e = first();
    while !e.is_null() && e != t {
        prev = e;
        e = rd32(e, T_NEXT) as *mut u8;
    }
    if e.is_null() {
        return;
    }
    let next = rd32(t, T_NEXT);
    if prev.is_null() {
        wr32(list, L_FIRST, next);
    } else {
        wr32(prev, T_NEXT, next);
    }
    if rd32(list, L_LAST) == t as u32 {
        wr32(list, L_LAST, prev as u32);
    }
    wr32(t, T_NEXT, 0);
}

/// `t` into the list behind every timer due no later.
unsafe fn insert(t: *mut u8) {
    let list = LIST as *mut u8;
    let time = rd32(t, T_TIME);
    let mut prev: *mut u8 = core::ptr::null_mut();
    let mut e = first();
    while !e.is_null() && (time.wrapping_sub(rd32(e, T_TIME)) as i32) >= 0 {
        prev = e;
        e = rd32(e, T_NEXT) as *mut u8;
    }
    wr32(t, T_NEXT, e as u32);
    if prev.is_null() {
        wr32(list, L_FIRST, t as u32);
    } else {
        wr32(prev, T_NEXT, t as u32);
    }
    if e.is_null() {
        wr32(list, L_LAST, t as u32);
    }
}

/// No timer running (from `mm::init`).
pub unsafe fn init_list() {
    let list = LIST as *mut u8;
    wr32(list, L_FIRST, 0);
    wr32(list, L_LAST, 0);
}

/// `mm_timer_set`: `t` runs out at `time` (set again if it was running).
pub unsafe extern "C" fn set(t: *mut u8, time: u32) {
    count!(sets);
    vendor_critical(|| {
        let was_first = first() == t;
        extract(t);
        wr32(t, T_TIME, time);
        insert(t);
        if was_first || first() == t {
            program();
        }
    });
    if until(time) < 0 {
        count!(past);
        crate::kernel::evt_set(EVT_TIMER);
    }
}

/// `mm_timer_clear`: `t` does not run any more (running or not).
pub unsafe extern "C" fn clear(t: *mut u8) {
    count!(clears);
    vendor_critical(|| {
        let was_first = first() == t;
        extract(t);
        if was_first {
            program();
        }
    });
}

/// `mm_timer_active`: is `t` running (1) or not (0)?
pub unsafe extern "C" fn active(t: *mut u8) -> u32 {
    let mut e = first();
    while !e.is_null() {
        if e == t {
            return 1;
        }
        e = rd32(e, T_NEXT) as *mut u8;
    }
    0
}

/// The block started, unless it runs, and its interrupt on.
#[inline(never)]
pub unsafe extern "C" fn start_clock() {
    let mut control = reg_rd(REG_CONTROL);
    if control & 1 == 0 {
        control = control & !0x300 | 0x101;
        for r in REG_TIMES {
            reg_wr(r, 0);
        }
        reg_wr(REG_RATE, 0x11);
        reg_wr(REG_CONTROL, control);
    }
    if control & 0x4000 == 0 {
        reg_wr(REG_CONTROL, control | 0x4040);
    }
    reg_wr(NVIC_ISER, 1 << 21);
}

/// The always-on timer's interrupt (IRQ 21).
pub unsafe extern "C" fn irq() {
    count!(irqs);
    let status = reg_rd(REG_STATUS);
    if status & STATUS_OTHER != 0 {
        reg_wr(REG_CMD, CMD_ACK_OTHER);
    }
    if status & STATUS_COMPARE != 0 {
        reg_wr(REG_CMD, CMD_CLEAR);
        crate::kernel::evt_set(EVT_TIMER);
    }
}

// ---- a test timer, for the host -----------------------------------------------

/// A word the host writes (`tools/exp-smac.sh timertest <µs>`, through
/// `poke`): the main loop arms the test timer that many microseconds ahead
/// and clears the word. The timer logs how late it fired. (In our use
/// nothing else fires a timer.)
#[used]
static mut TEST_REQUEST: u32 = 0;
static mut TEST_TIMER: [u32; 4] = [0; 4];

/// From the main loop, every pass.
pub unsafe fn poll_test() {
    let r = (&raw const TEST_REQUEST).read_volatile();
    if r == 0 {
        return;
    }
    (&raw mut TEST_REQUEST).write_volatile(0);
    let t = (&raw mut TEST_TIMER).cast::<u8>();
    wr32(t, T_CB, test_fired as *const () as u32);
    wr32(t, T_ARG, r);
    set(t, now().wrapping_add(r));
}

/// The test timer: after `delay` µs; logs the delay and how late it came.
unsafe extern "C" fn test_fired(delay: u32) {
    let t = (&raw mut TEST_TIMER).cast::<u8>();
    log::event("timer_test", &[delay, now().wrapping_sub(rd32(t, T_TIME))]);
}

/// `mm_timer_schedule`, the handler of event 29: every timer due (within 50
/// µs) called, the compare set for the next.
pub unsafe extern "C" fn schedule() {
    count!(runs);
    loop {
        crate::kernel::evt_clear(EVT_TIMER);
        let due = vendor_critical(|| {
            let f = first();
            if f.is_null() {
                reg_wr(REG_CMD, CMD_DISABLE);
                return core::ptr::null_mut();
            }
            let time = rd32(f, T_TIME);
            if until(time) >= SOON {
                program();
                if until(time) >= 0 {
                    return core::ptr::null_mut();
                }
            }
            extract(f);
            f
        });
        if due.is_null() {
            return;
        }
        let cb = rd32(due, T_CB);
        if cb == 0 {
            count!(no_callback);
            log::event("timer_no_callback", &[due as u32]);
            continue;
        }
        count!(fired);
        // SAFETY: a timer's callback, a Thumb function taking its argument
        let f: unsafe extern "C" fn(u32) = core::mem::transmute(cb as usize);
        f(rd32(due, T_ARG));
    }
}
