// SPDX-License-Identifier: MIT
//! Power save (`docs/power-save.md`): a station's MAC dozes
//! between its access point's beacons. When it may is `ps.rs`'s business; this
//! is what it takes: the PM bit and the Nulls, the TIM out of a beacon, a timer,
//! and the doze itself.
//!
//! **While the MAC dozes its registers have no clock: whoever reads one never
//! comes back** (on the board). So there is one place it can doze in:
//! `sleep`, where the main loop waits for an interrupt with interrupts masked. The
//! first thing after the wait is the MAC's wake-up, then interrupts are let in.
//! No other code ever runs with the MAC asleep, and none has to think of it.
//!
//! `enter` and `leave` are the vendor's without what they do
//! for an SDIO host's deep sleep (0x40240100, 0x40506050, 0x4050605c: the supply
//! and the clocks, which the Bluetooth side has to agree to), and with an end to
//! each wait.

use crate::mem::{rd32, rd8, reg_rd, reg_wr, wr32};
use crate::ps::{self, Do, Ps, State};
use crate::vendor::{self, vif_info};
use crate::{chan, log, machw, rx, timer, txframe};

const REG_STATE: usize = 0x4032_0038;
const REG_CONTROL: usize = 0x4032_004c;
const PM_BIT: u32 = 4;
const REG_INT_STATUS: usize = 0x4032_806c;
const REG_INT_ACK: usize = 0x4032_8070;
const REG_INT_ENABLE: usize = 0x4032_8074;
/// The doze's control: bit 31 "wake up", bit 30 "awake", bit 27 [I: the MAC's
/// own wake-up is wanted].
const REG_DOZE: usize = 0x4032_8048;
const REG_MODEM_HOLD: usize = 0x4034_0018;
const MODEM_HOLD: u32 = 0x111;
/// Who has the radio's front end while the MAC sleeps: with Bluetooth on the
/// chip a bit in each is turned round for the time of the wake-up.
const REG_FRONT_END: usize = 0x4034_50e0;
const REG_CLOCKS: usize = 0x4050_0038;
const SHARED: *mut u8 = 0x0018_2978 as *mut u8;
const FRONT_END_SHARED: u32 = 1 << 25;
const CLOCKS_SHARED: u32 = 1 << 4;
/// The processor's interrupt state: which exception is waiting, of those that
/// are enabled. (Bit 22, "an interrupt is waiting", is always set here: 12, 14,
/// 32 and 34 are pending and nobody has enabled them.)
const REG_ICSR: usize = 0xe000_ed04;
const VECT_PENDING: u32 = 0x1ff << 12;
const MASTER: u32 = 1 << 31;
const INT_IDLE: u32 = 1 << 2;
const STATE_DOZE: u32 = 2;
const STATE_ACTIVE: u32 = 3;
const TASK_MM: u32 = 0;
const MM_ACTIVE: u32 = 1;
const EVT_RESET: u32 = 0x8000_0000;
/// How long the MAC may take to go idle (a frame may be coming in), and to wake
/// (µs). Interrupts are masked meanwhile.
const IDLE_LIMIT: u32 = 2_000;
const WAKE_LIMIT: u32 = 20_000;
/// A frame's header, and the elements of a beacon behind it (time stamp,
/// interval, capabilities).
const HDR_LEN: usize = 24;
const BEACON_ELEMENTS: usize = 36;
const FC_DATA: u16 = 0x08;
const FC_TYPE: u16 = 0x0c;
const FC_NO_DATA: u16 = 0x40;
const FC_MORE_DATA: u16 = 0x2000;

static mut PS: Ps = Ps::new();
/// The interface, and what its access point calls us.
static mut VIF: u32 = 0;
static mut AID: u16 = 0;
static mut TIMER: [u32; 4] = [0; 4];

/// For the host to read out of the chip (`tools/exp-smac.sh ps`).
#[repr(C)]
struct Seen {
    /// `ps::State`, as of the last thing that happened.
    state: u32,
    dozes: u32,
    /// Together, in ms, and what is left of the last one in µs.
    dozed_ms: u32,
    dozed_us: u32,
    /// Beacons heard while asleep; with our bit; with the group's.
    beacons: u32,
    ours: u32,
    group: u32,
    /// Nulls: PM 1, PM 0, not acknowledged, not sent for want of a frame.
    nulls_asleep: u32,
    nulls_awake: u32,
    nulls_lost: u32,
    nulls_none: u32,
    /// Woken by a frame of the host's.
    sent: u32,
    /// The MAC did not go idle, or did not wake, in time.
    idle_late: u32,
    wake_late: u32,
    /// The most a wake-up, and going to sleep, took (µs).
    wake_max: u32,
    enter_max: u32,
    /// Something was in the way of a doze: the last one's reason (bits).
    kept_awake: u32,
    kept_by: u32,
    /// From a beacon with our bit to the acknowledged Null, and to the first
    /// frame the access point then sends us: how often, together and the most (µs).
    told: u32,
    told_max: u32,
    fetched: u32,
    fetched_us: u32,
    fetched_max: u32,
}

#[used]
static mut SEEN: Seen = Seen {
    state: 0,
    dozes: 0,
    dozed_ms: 0,
    dozed_us: 0,
    beacons: 0,
    ours: 0,
    group: 0,
    nulls_asleep: 0,
    nulls_awake: 0,
    nulls_lost: 0,
    nulls_none: 0,
    sent: 0,
    idle_late: 0,
    wake_late: 0,
    wake_max: 0,
    enter_max: 0,
    kept_awake: 0,
    kept_by: 0,
    told: 0,
    told_max: 0,
    fetched: 0,
    fetched_us: 0,
    fetched_max: 0,
};
/// When the beacon with our bit came, while what it promised has not (else 0).
static mut PROMISED: u32 = 0;

macro_rules! count {
    ($field:ident) => {
        let s = &raw mut SEEN;
        (*s).$field = (*s).$field.wrapping_add(1);
    };
}

unsafe fn now() -> u32 {
    reg_rd(vendor::REG_TIME)
}

unsafe fn set(reg: usize, bits: u32) {
    reg_wr(reg, reg_rd(reg) | bits);
}

unsafe fn clear(reg: usize, bits: u32) {
    reg_wr(reg, reg_rd(reg) & !bits);
}

// ---- the doze ------------------------------------------------------------------

/// The MAC idle, its interrupt for that taken away.
unsafe fn idle() -> bool {
    if reg_rd(REG_STATE) & 0xf == 0 {
        clear(REG_DOZE, 1 << 27);
        return true;
    }
    clear(REG_INT_ENABLE, MASTER);
    reg_wr(REG_STATE, 0);
    let t0 = now();
    let mut there = true;
    while reg_rd(REG_INT_STATUS) & INT_IDLE == 0 {
        if now().wrapping_sub(t0) > IDLE_LIMIT {
            there = false;
            break;
        }
    }
    if !there {
        reg_wr(REG_STATE, STATE_ACTIVE << 4);
    }
    reg_wr(REG_INT_ACK, INT_IDLE);
    set(REG_INT_ENABLE, MASTER);
    there
}

/// The MAC asleep. False: it was busy, and is active as before. With interrupts
/// masked, and nothing may touch a register of the MAC's until `leave`.
#[inline(never)]
pub unsafe extern "C" fn enter() -> bool {
    if !idle() {
        return false;
    }
    set(REG_MODEM_HOLD, MODEM_HOLD);
    reg_wr(REG_STATE, STATE_DOZE << 4);
    core::arch::asm!("nop", "nop", "nop", "nop", options(nostack, preserves_flags));
    clear(REG_MODEM_HOLD, MODEM_HOLD);
    true
}

/// The MAC awake again, and idle.
#[inline(never)]
pub unsafe extern "C" fn leave() -> bool {
    let t0 = now();
    set(REG_CLOCKS, CLOCKS_SHARED);
    clear(REG_FRONT_END, FRONT_END_SHARED);
    core::arch::asm!("nop", "nop", "nop", options(nostack, preserves_flags));
    set(REG_DOZE, 1 << 31);
    let mut awake = true;
    while reg_rd(REG_DOZE) & 1 << 30 == 0 {
        if now().wrapping_sub(t0) > WAKE_LIMIT {
            awake = false;
            break;
        }
    }
    clear(REG_DOZE, 1 << 30);
    clear(REG_DOZE, 1 << 31);
    if rd8(SHARED, 0) != 0 {
        set(REG_FRONT_END, FRONT_END_SHARED);
    } else {
        clear(REG_CLOCKS, CLOCKS_SHARED);
    }
    awake
}

/// What is in the way of a doze now (0: nothing).
unsafe fn in_the_way() -> u32 {
    let vif = interface();
    (reg_rd(REG_ICSR) & VECT_PENDING != 0) as u32
        | ((vendor::ke_state_get(TASK_MM) != MM_ACTIVE) as u32) << 1
        | (machw::sending() as u32) << 2
        | ((rx::waiting() != 0) as u32) << 3
        | ((vif.is_null() || chan::is_tx_allowed(vif) == 0) as u32) << 4
        | ((reg_rd(REG_STATE) & 0xf != STATE_ACTIVE) as u32) << 5
}

/// The main loop's wait for an interrupt, when the MAC can doze meanwhile. With
/// interrupts masked. False: it cannot; the caller waits as ever.
pub unsafe fn sleep() -> bool {
    let ps = &*(&raw const PS);
    if ps.state() != State::Asleep {
        return false;
    }
    let t0 = now();
    if !ps.may_doze(t0) {
        return false;
    }
    let s = &raw mut SEEN;
    let why = in_the_way();
    if why != 0 {
        count!(kept_awake);
        (*s).kept_by = why;
        return false;
    }
    if !enter() {
        count!(idle_late);
        return false;
    }
    let t1 = now();
    core::arch::asm!("dsb", "wfi", "isb", options(nostack, preserves_flags));
    let t2 = now();
    let awake = leave();
    let t3 = now();
    // (listening again, as before)
    reg_wr(REG_STATE, STATE_ACTIVE << 4);
    count!(dozes);
    let us = (*s).dozed_us + t2.wrapping_sub(t1);
    (*s).dozed_ms = (*s).dozed_ms.wrapping_add(us / 1000);
    (*s).dozed_us = us % 1000;
    (*s).enter_max = (*s).enter_max.max(t1.wrapping_sub(t0));
    (*s).wake_max = (*s).wake_max.max(t3.wrapping_sub(t2));
    if !awake {
        count!(wake_late);
        vendor::ke_evt_set(EVT_RESET);
    }
    true
}

// ---- the protocol --------------------------------------------------------------

/// Our interface, or null when it is no station with an access point any more.
unsafe fn interface() -> *mut u8 {
    let idx = VIF as usize;
    if idx >= vendor::VIF_MAX {
        return core::ptr::null_mut();
    }
    let vif = (vendor::VIF_INFO_TAB + idx * vendor::VIF_INFO_SIZE) as *mut u8;
    if rd8(vif, vif_info::ACTIVE) == 0
        || rd8(vif, vif_info::TYPE) != 0
        || rd8(vif, vif_info::AP_STA_IDX) as usize >= vendor::STA_MAX
    {
        return core::ptr::null_mut();
    }
    vif
}

/// Does what the logic wants, and sets the timer for what it waits for.
unsafe fn act(mut d: Do) {
    let ps = &mut *(&raw mut PS);
    loop {
        d = match d {
            Do::Nothing => break,
            Do::Awake => {
                count!(sent);
                clear(REG_CONTROL, PM_BIT);
                break;
            }
            Do::Null(pm) => {
                let vif = interface();
                if vif.is_null() {
                    clear(REG_CONTROL, PM_BIT);
                    ps.gone();
                    break;
                }
                if pm {
                    count!(nulls_asleep);
                    set(REG_CONTROL, PM_BIT);
                } else {
                    count!(nulls_awake);
                    clear(REG_CONTROL, PM_BIT);
                }
                let ap = rd8(vif, vif_info::AP_STA_IDX) as u32;
                if txframe::send_proper_null(ap, null_cfm as *const () as usize as u32, pm as u32) == 0 {
                    break;
                }
                count!(nulls_none);
                ps.null_done(now(), pm, false)
            }
        };
    }
    let s = &raw mut SEEN;
    let state = ps.state() as u32;
    if (*s).state != state {
        (*s).state = state;
        // (not a line for each beacon that has something: the log is 2 KB)
        if ps.state() == State::Off {
            log::event("ps_off", &[(*s).dozes, (*s).dozed_ms]);
        }
    }
    let t = (&raw mut TIMER).cast::<u8>();
    match ps.next(now()) {
        Some(at) => {
            wr32(t, 4, tick as *const () as usize as u32);
            timer::set(t, at);
        }
        None => timer::clear(t),
    }
}

unsafe extern "C" fn tick(_: u32) {
    let d = (*(&raw mut PS)).tick(now(), machw::sending());
    act(d);
}

unsafe extern "C" fn null_cfm(pm: u32, status: u32) {
    let acked = status & vendor::txdesc::cfm::ST_SUCCESS != 0;
    if !acked {
        count!(nulls_lost);
    } else if pm == 0 && PROMISED != 0 {
        count!(told);
        let s = &raw mut SEEN;
        (*s).told_max = (*s).told_max.max(now().wrapping_sub(PROMISED));
    }
    let d = (*(&raw mut PS)).null_done(now(), pm != 0, acked);
    act(d);
}

/// The host's word: `{vif, on, aid, beacon interval (µs), idle (µs)}`.
pub unsafe fn host(vif: u32, on: bool, aid: u16, interval: u32, idle: u32) {
    let ps = &mut *(&raw mut PS);
    let d = if on && interval != 0 {
        VIF = vif;
        AID = aid;
        ps.on(now(), interval, idle)
    } else {
        ps.off(now())
    };
    act(d);
}

/// The frame about to go to the MAC is the host's.
#[inline(always)]
pub unsafe fn sending() {
    if (*(&raw const PS)).state() != State::Off {
        sending_on();
    }
}

#[inline(never)]
unsafe fn sending_on() {
    let ps = &mut *(&raw mut PS);
    let d = ps.sending(now());
    if d != Do::Nothing {
        act(d);
    }
    // (awake before: the timer finds the later time when it comes)
}

/// A frame of our access point's: `len` bytes at `hdr`, `there` of them in one
/// piece; whether it is on a channel of 5 GHz.
pub unsafe fn received(vif: *mut u8, hdr: *const u8, len: usize, there: usize) {
    let ps = &mut *(&raw mut PS);
    if ps.state() == State::Off || rd8(vif, vif_info::INDEX) as u32 != VIF || there < HDR_LEN {
        return;
    }
    let hdr = core::slice::from_raw_parts(hdr, len.min(there));
    let fc = u16::from_le_bytes([hdr[0], hdr[1]]);
    if fc & 0xfc == 0x80 {
        if len < BEACON_ELEMENTS || there < BEACON_ELEMENTS {
            return;
        }
        let tim = ps::tim(&hdr[BEACON_ELEMENTS..], AID);
        if ps.state() == State::Asleep {
            count!(beacons);
            PROMISED = 0;
            if tim.is_some_and(|t| t.ours) {
                count!(ours);
                PROMISED = now() | 1;
            }
            if tim.is_some_and(|t| t.count == 0 && t.group) {
                count!(group);
            }
        }
        let ctxt = rd32(vif, vif_info::CHAN_CTXT) as *mut u8;
        let five = !ctxt.is_null() && rd8(ctxt, vendor::CHAN_CTXT_BAND) == 1;
        let d = ps.beacon(now(), tim, ps::airtime(len as u32, five));
        act(d);
        return;
    }
    // a Null, a QoS Null and a control frame are no traffic
    if fc & FC_TYPE == 0x04 || fc & FC_TYPE == FC_DATA && fc & FC_NO_DATA != 0 {
        return;
    }
    let group = hdr[4] & 1 != 0;
    if !group && PROMISED != 0 {
        let us = now().wrapping_sub(PROMISED);
        PROMISED = 0;
        count!(fetched);
        let s = &raw mut SEEN;
        (*s).fetched_us = (*s).fetched_us.wrapping_add(us);
        (*s).fetched_max = (*s).fetched_max.max(us);
    }
    let was = ps.next(now());
    ps.received(now(), group, fc & FC_MORE_DATA != 0);
    if ps.state() == State::Asleep && ps.next(now()) != was {
        act(Do::Nothing);
    }
}

/// The interface's channel is another now.
pub unsafe fn moved() {
    let ps = &mut *(&raw mut PS);
    if ps.state() != State::Off {
        ps.moved(now());
        act(Do::Nothing);
    }
}

/// The MAC was reset, or the radio was away and the access point was told that we
/// are back: the PM bit is off.
pub unsafe fn restarted() {
    let ps = &mut *(&raw mut PS);
    if ps.state() != State::Off {
        let d = ps.restarted(now());
        act(d);
    }
}

/// At the firmware's start, and when MM starts anew: no timer runs then.
pub unsafe fn init() {
    let ps = &mut *(&raw mut PS);
    ps.gone();
    (*(&raw mut SEEN)).state = 0;
}
