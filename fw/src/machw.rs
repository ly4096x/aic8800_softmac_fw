// SPDX-License-Identifier: MIT
//! The MAC hardware's own layer: its initialisation, clock and register
//! defaults, going to idle (asked for, and by force), the general interrupt
//! with the MAC's timers, and the recovery: the reset of its state machines
//! and the whole reset after a recoverable assertion.
//!
//! What each function writes is the vendor's, register by register, in the
//! vendor's order (the two were compared in an emulator). What the fields mean is known for a few
//! of them only: the constants are the vendor's.
//!
//! Unlike the vendor's:
//! - an error bit of the general interrupt, or a TX queue's timeout, is
//!   logged with the whole status word (`machw_error`, `machw_timer`), where
//!   the vendor's printed the first bit's name; what follows is the same: the
//!   MAC's interrupts off and the reset event;
//! - the interrupts of a second beacon and "sleep info" are acknowledged and
//!   counted, nothing more: none is enabled, and their events have no handler
//!   any more;
//! - the two MAC timers nothing arms (the vendor's stopped for ever) and the
//!   RX one are masked and logged;
//! - the wait for the MAC to go idle in the reset ends after 10 ms (the
//!   vendor's waited for ever, with interrupts masked).

use crate::mem::{rd32, rd8, reg_rd, reg_wr, vendor_critical, wr16};
use crate::{cca, kernel, log, mm, power, rxring, txbw, txctl, txframe, txreset, vendor};

// ---- registers -----------------------------------------------------------------

/// Version 1 (features: bit 15 HE, bit 17 MU [I: as `mm::version` reads it]),
/// the state (bits 0-3 now, 4-7 next; 0 idle, 3 active), the control
/// register, the state machines' resets.
const REG_VERSION: usize = 0x4032_0004;
const REG_STATE: usize = 0x4032_0038;
const REG_CONTROL: usize = 0x4032_004c;
const REG_FSM_RESET: usize = 0x4032_0054;
/// Its time (µs), and the timers' comparators, four bytes apart: TX queues 0
/// to 5, HE, idle.
const REG_MAC_TIME: usize = 0x4032_0120;
const REG_TIMER_IDLE: usize = 0x4032_0144;
/// Timings, scaled with the core clock (`clock`); the clock itself in MHz is
/// the low byte of the first.
const REG_TIMING_1: usize = 0x4032_00e4;
const REG_TIMING_2: usize = 0x4032_00e8;
const REG_TIMING_3: usize = 0x4032_00ec;
const REG_TIMING_4: usize = 0x4032_00f0;
const REG_TIMING_5: usize = 0x4032_00f4;
const REG_TIMING_6: usize = 0x4032_00f8;
const REG_TIMING_7: usize = 0x4032_00fc;
const REG_TIMING_8: usize = 0x4032_0104;
/// The soft reset; the general interrupt's status, acknowledge, enable; the
/// TX/RX interrupt's acknowledge and enable; a third enable mask [I: whose
/// interrupt it is is not read]. Bit 31 of each mask is its master.
const REG_INT_ENABLE_3: usize = 0x4032_8068;
const REG_SOFT_RESET: usize = 0x4032_8050;
const REG_INT_STATUS: usize = 0x4032_806c;
const REG_INT_ACK: usize = 0x4032_8070;
const REG_INT_ENABLE: usize = 0x4032_8074;
const REG_TXRX_ACK: usize = 0x4032_807c;
const REG_TXRX_ENABLE: usize = 0x4032_8080;
/// The timers' events: status, acknowledge, unmask.
const REG_TIMER_STATUS: usize = 0x4032_8084;
const REG_TIMER_CLEAR: usize = 0x4032_8088;
const REG_TIMER_MASK: usize = 0x4032_808c;
/// The TX queues' DMA: "a new head" (bit 9 + queue; queue 5: bit 14), the
/// heads (four, and queue 5's), and the heads the hardware is at.
const REG_DMA_TRIGGER: usize = 0x4032_8180;
const REG_DMA_HEAD: usize = 0x4032_819c;
const REG_DMA_HEAD_HIQ: usize = 0x4032_8334;
const REG_DMA_AT: usize = 0x4032_8528;
const REG_DMA_AT_HIQ: usize = 0x4032_853c;
/// The PHY's version (chains, HE, MU), the modem's hold (bits 0, 4, 8), its
/// clock divider, a register whose low byte the MAC's initialisation and
/// reset set to 0x80 [I: what it is is not read].
const REG_PHY_VERSION: usize = 0x4033_0000;
const REG_MODEM_HOLD: usize = 0x4034_0018;
const REG_MODEM_CLOCK: usize = 0x4034_0008;
const REG_MODEM_4088: usize = 0x4034_4088;
const MODEM_HOLD: u32 = 0x111;
/// The MAC's debug port and reset helper [I].
const REG_0400: usize = 0x4032_0400;

// ---- bits ----------------------------------------------------------------------

const MASTER: u32 = 1 << 31;
/// The general interrupt: idle, timers; TBTT and DTIM (two each), "sleep
/// info"; the errors (PHY, FIFOs, the TX and RX DMA channels dead, the
/// hardware's own).
const INT_IDLE: u32 = 1 << 2;
const INT_TIMERS: u32 = 1 << 3;
const INT_BEACONS: u32 = 0x1008_0002;
/// A beacon of ours is due soon, a DTIM one: an access point's (`ap.rs`).
const INT_TBTT: u32 = 0x0004_0001;
const INT_ERRORS: u32 = 0x0b73_f140;
/// What `init` enables: idle, timers and the errors.
const INT_ENABLED: u32 = MASTER | INT_IDLE | INT_TIMERS | INT_ERRORS;
/// The timers' events: the TX queues but the beacons', the beacons', HE,
/// idle; those nothing arms.
const TIMER_TX: u32 = 0x2f;
const TIMER_BCN: u32 = 1 << 4;
const TIMER_HE: u32 = 1 << 6;
const TIMER_IDLE: u32 = 1 << 7;
const TIMER_UNUSED: u32 = 0x700;
/// The control register: the MAC runs (cleared while its state machines are
/// reset) [I].
const CONTROL_RUN: u32 = 1 << 7;

// ---- the vendor's variables ------------------------------------------------------

/// The PHY's and MAC's configuration in the image: a byte that switches the
/// whole TX timeout handling off, the response powers (OFDM, DSSS).
const CFG_NO_TIMEOUTS: usize = crate::data::place!(config.ampdu_short);
const CFG_POWER: usize = crate::data::place!(config.response_power);
/// The configuration's flags for the timeouts, and the host type (1 SDIO).
const CFG_FLAGS: usize = crate::data::place!(config.flags);
const CFG_BAR_MODE: usize = crate::data::place!(config.bar_mode);
const HOST_KIND: usize = crate::data::place!(config.host.kind);
/// The core clock in MHz.
const CORE_CLOCK: usize = 0x0018_2199;
/// The number of channel contexts scheduled; MM's kept states (two bytes).
const CHAN_SCHEDULED: usize = 0x0019_18ba;
const MM_KEPT_STATES: usize = 0x0019_0fba;
/// "TX paused", and the frames the hardware has of a queue (0x54 bytes a
/// queue; 0: none).
const TXLIST: usize = 0x0018_91f8;
const TXLIST_SIZE: usize = 0x54;
const TXLIST_PAUSED: usize = 0x1ff;
const BCN_QUEUE: u32 = 4;
const QUEUES: usize = 6;

/// Events: the reset, the MAC is idle.
const EVT_RESET: u32 = 0x8000_0000;
const EVT_IDLE: u32 = 0x0200_0000;
/// MM's states as the forced idle sets and refuses them.
const TASK_MM: u32 = 0;
const MM_IDLE: u32 = 0;
const MM_ACTIVE: u32 = 1;
const MM_HOST_BYPASSED: u32 = 3;
const MM_NO_IDLE: u32 = 4;

/// How long the MAC may take to go idle: asked for (the timer), by force
/// (polled), its interrupt behind that, in a reset (µs).
const IDLE_ASKED: u32 = 25_000;
const IDLE_FORCED: u32 = 30_000;
const IDLE_INTERRUPT: u32 = 500;
const IDLE_IN_RESET: u32 = 10_000;

/// For the host to read out of the chip (`tools/exp-smac.sh machw`).
#[repr(C)]
struct Seen {
    /// Initialisations; the general interrupt: runs, idle, timers, beacon
    /// interrupts (none expected).
    inits: u32,
    irqs: u32,
    idles: u32,
    timers: u32,
    beacons: u32,
    /// Idle asked for; forced; the forced ones that ran out of time, and
    /// whose interrupt did not come.
    asked: u32,
    forced: u32,
    forced_late: u32,
    forced_no_irq: u32,
    /// Errors that end in a reset: interrupt status bits, timers, others;
    /// the status word of the last one.
    errors: u32,
    timeouts: u32,
    others: u32,
    last_status: u32,
    /// (TX timeouts under the vendor's "EDCA switch", which is gone.)
    timeouts_ignored: u32,
    /// Resets of the state machines, refused ones, whole resets, those whose
    /// wait for the MAC ran out.
    fsm_resets: u32,
    fsm_refused: u32,
    resets: u32,
    resets_late: u32,
    /// The most a forced idle took (µs).
    forced_max: u32,
}

#[used]
static mut SEEN: Seen = Seen {
    inits: 0,
    irqs: 0,
    idles: 0,
    timers: 0,
    beacons: 0,
    asked: 0,
    forced: 0,
    forced_late: 0,
    forced_no_irq: 0,
    errors: 0,
    timeouts: 0,
    others: 0,
    last_status: 0,
    timeouts_ignored: 0,
    fsm_resets: 0,
    fsm_refused: 0,
    resets: 0,
    resets_late: 0,
    forced_max: 0,
};

macro_rules! count {
    ($field:ident) => {
        let s = &raw mut SEEN;
        (*s).$field = (*s).$field.wrapping_add(1);
    };
}

// ---- small helpers -------------------------------------------------------------

unsafe fn set(reg: usize, bits: u32) {
    reg_wr(reg, reg_rd(reg) | bits);
}

unsafe fn clear(reg: usize, bits: u32) {
    reg_wr(reg, reg_rd(reg) & !bits);
}

/// The field `mask` of a register becomes `value` (in place).
unsafe fn field(reg: usize, mask: u32, value: u32) {
    reg_wr(reg, reg_rd(reg) & !mask | value & mask);
}

unsafe fn flag(at: usize) -> bool {
    rd8(at as *mut u8, 0) != 0
}

unsafe fn time() -> u32 {
    reg_rd(vendor::REG_TIME)
}

/// The MAC is idle.
unsafe fn idle() -> bool {
    reg_rd(REG_STATE) & 0xf == 0
}

/// Division as the CPU does it: by zero gives zero.
fn div(a: u32, b: u32) -> u32 {
    a.checked_div(b).unwrap_or(0)
}

/// What a recoverable assertion of the vendor's does behind its message: with
/// no reset pending yet, the MAC's interrupts off and the reset event.
pub unsafe fn recover() {
    vendor_critical(|| {
        if rd32(kernel::EVT_FIELD as *mut u8, 0) & EVT_RESET == 0 {
            disable_interrupts();
            kernel::evt_set(EVT_RESET);
        }
    });
}

// ---- initialisation ------------------------------------------------------------

/// `hal_machw_stop`: the MAC's soft reset, done when the register reads 0
/// again.
#[inline(never)]
pub unsafe extern "C" fn stop() {
    reg_wr(REG_SOFT_RESET, 1);
    while reg_rd(REG_SOFT_RESET) & 0xff != 0 {}
}

/// `hal_machw_disable_int` [I]: the master bits of the three interrupt masks
/// off (also from the vendor's recoverable assertion).
pub unsafe extern "C" fn disable_interrupts() {
    clear(REG_INT_ENABLE, MASTER);
    clear(REG_TXRX_ENABLE, MASTER);
    clear(REG_INT_ENABLE_3, MASTER);
}

/// A timing field: `bits` bits at `shift`, from the clock `old` to `new`.
unsafe fn scale(reg: usize, shift: u32, bits: u32, new: u32, old: u32) {
    let mask = ((1 << bits) - 1) << shift;
    let f = (reg_rd(reg) & mask) >> shift;
    field(reg, mask, div(new * f, old) << shift);
}

/// The MAC's timings for a core clock of `mhz` (nothing when it is what they
/// are for already).
#[inline(never)]
pub unsafe extern "C" fn clock(mhz: u32) {
    let old = reg_rd(REG_TIMING_1) & 0xff;
    if mhz == old {
        return;
    }
    field(REG_MODEM_CLOCK, 0xf00, div(240, mhz) << 8);
    reg_wr(REG_TIMING_1, reg_rd(REG_TIMING_1) & !0xff | mhz);
    scale(REG_TIMING_1, 8, 10, mhz, old);
    scale(REG_TIMING_1, 18, 10, mhz, old);
    // (that field again, by itself: 3.94 µs, but 2.94 µs at 240 MHz; the
    // vendor's in floating point, rounded)
    let cycles = if mhz == 240 { 706 } else { (394 * mhz + 50) / 100 };
    field(REG_TIMING_1, 0x0ffc_0000, cycles << 18);
    if mhz == 240 {
        field(REG_TIMING_3, 0x3ff0_0000, 240 << 20);
    }
    scale(REG_TIMING_2, 8, 16, mhz, old);
    scale(REG_TIMING_3, 20, 10, mhz, old);
    scale(REG_TIMING_3, 0, 10, mhz, old);
    let range = match mhz {
        0..=29 => 3,
        30..=59 => 2,
        _ => 1,
    };
    field(REG_TIMING_4, 3, range);
    scale(REG_TIMING_5, 8, 16, mhz, old);
    scale(REG_TIMING_6, 8, 16, mhz, old);
    reg_wr(REG_TIMING_7, reg_rd(REG_TIMING_7) & 0xffff | mhz << 19);
    scale(REG_TIMING_8, 20, 10, mhz, old);
    scale(REG_TIMING_8, 0, 10, mhz, old);
}

/// `hal_machw_init`: soft reset, clock, interrupt masks, the RX filter for no
/// interface, the response powers, the chains, HE.
#[inline(never)]
pub unsafe extern "C" fn init() {
    count!(inits);
    stop();
    clock(rd8(CORE_CLOCK as *mut u8, 0) as u32);
    reg_wr(REG_INT_ENABLE, INT_ENABLED);
    reg_wr(REG_INT_ENABLE_3, MASTER | 3);
    field(REG_MODEM_4088, 0xff, 0x80);
    clear(REG_CONTROL, 0x800);
    // (the vendor's asserts here that the key RAM has room for its stations:
    // bits 24 up of 0x403200d8 at least 0x2f)
    let keys = reg_rd(0x4032_00d8);
    if keys < 0x2f00_0000 {
        log::event("machw_keys", &[keys]);
    }
    reg_wr(0x4032_00d8, 0x0004_2f10);
    reg_wr(REG_TXRX_ENABLE, 0x80f9_07c0);
    set(REG_CONTROL, 0x0400_07c0);
    clear(REG_CONTROL, 0x0400_0000);
    set(REG_FSM_RESET, 0x1_0000);
    reg_wr(0x4032_0060, 0x7fff_ffde);
    set(0x4032_0064, 0xff00_0000);
    set(0x4032_0064, 0x0080_0000);
    field(0x4032_0064, 0x007f_0000, 0x0010_0000);
    field(0x4032_0064, 0xffff, 100);
    reg_wr(0x4032_0158, 0x3000);
    reg_wr(0x4032_0224, 0);
    let a = rd8(CFG_POWER as *mut u8, 0) as u32;
    let b = rd8(CFG_POWER as *mut u8, 1) as u32;
    reg_wr(0x4032_00a0, a << 8 | b << 16 | a);
    set(REG_CONTROL, 0x1000);
    set(REG_CONTROL, 0x2000);
    set(0x4032_0310, 0x8_0000);
    clear(0x4032_0310, 0x80);
    let phy = reg_rd(REG_PHY_VERSION);
    field(0x4032_009c, 0x1c00_0000, (phy >> 4 & 0xf) << 26);
    set(REG_CONTROL, 0x20);
    clear(0x4032_8048, 1);
    set(0x4032_006c, 2);
    if rd8(HOST_KIND as *mut u8, 0) == 1 {
        clear(0x4032_0044, 0x7f00_0000);
    }
    set(REG_CONTROL, 0x0200_0000);
    let mac = reg_rd(REG_VERSION);
    if mac & 1 << 17 != 0 && phy & 1 << 28 != 0 {
        field(0x4032_0350, 0x700, (phy >> 8 & 0xf).wrapping_sub(1) << 8);
        field(0x4032_0350, 0xe0, 0x60);
        set(0x4032_0350, 4);
        set(0x4032_0350, 1);
        if mac & 1 << 15 != 0 && phy & 1 << 21 != 0 {
            set(REG_CONTROL, 0x8_0000);
            field(0x4032_0350, 0x0e00_0000, 0x0400_0000);
        }
        if phy & 1 << 30 != 0 {
            set(0x4032_0350, 2);
        }
    }
    set(REG_0400, 1);
}

/// The end of the vendor's `mm_init`: register defaults.
#[inline(never)]
pub unsafe extern "C" fn defaults() {
    field(REG_TIMING_4, 0xffc0_0000, 0x0280_0000);
    set(0x4032_0440, 0x0800_0000);
    field(0x4032_0434, 0x00f0_0000, 0x0020_0000);
    set(0x4032_0434, 0x2000_0000);
    clear(0x4032_0428, 0xf);
    field(0x4032_042c, 0x700, 0x600);
    field(0x4032_042c, 0x3800, 0x2000);
    field(0x4032_042c, 0x1_c000, 0xc000);
    set(0x4032_042c, 0xe_0000);
    field(0x4032_0420, 0xffff, 1500);
    field(0x4032_0444, 0xffff, 3000);
    field(0x4032_0100, 0xff00, 0xda00);
    clear(0x4032_0350, 0x00ff_0000);
    let flags = rd8(CFG_FLAGS as *mut u8, 0);
    if rd8(CFG_NO_TIMEOUTS as *mut u8, 0) != 0 {
        set(0x4032_0480, 1 << 31);
        set(0x4032_0480, 1 << 30);
    } else if flags & 0x10 != 0 {
        clear(0x4032_0480, 1 << 31);
    } else {
        set(0x4032_0480, 1 << 31);
    }
    field(0x4032_0310, 0x4_0000, if flags & 1 != 0 { 0x4_0000 } else { 0 });
    reg_wr(0x4032_0580, 0x8000_000b);
    if rd8(CFG_BAR_MODE as *mut u8, 0) != 0 {
        set(0x4032_0224, 0x40);
    }
    clear(0x4032_062c, 0xf);
    reg_wr(0x4032_060c, 0xffff);
    reg_wr(0x4032_0608, 0xffff_ffff);
    reg_wr(0x4032_061c, 0xffff);
    reg_wr(0x4032_0618, 0xffff_ffff);
    set(0x4032_062c, 0xe000);
    set(0x4032_062c, 0x1000);
    if matches!(rd8(HOST_KIND as *mut u8, 0), 1 | 2 | 4) {
        set(0x4032_006c, 1 << 31);
    }
}

// ---- idle ----------------------------------------------------------------------

/// `hal_machw_idle_req`: the MAC is asked to go idle: its next state, and 25
/// ms for the idle interrupt to come.
#[inline(never)]
pub unsafe extern "C" fn idle_req() {
    count!(asked);
    if idle() {
        count!(others);
        log::event("machw_idle_already", &[reg_rd(REG_STATE)]);
        recover();
        return;
    }
    vendor_critical(|| {
        reg_wr(REG_TIMER_IDLE, reg_rd(REG_MAC_TIME).wrapping_add(IDLE_ASKED));
        reg_wr(REG_TIMER_CLEAR, TIMER_IDLE);
        set(REG_TIMER_MASK, TIMER_IDLE);
        reg_wr(REG_STATE, 0);
    });
}

/// `hal_machw_idle_irq_handler`: the MAC went idle; when it was asked to, MM
/// hears of it.
unsafe fn idle_irq() {
    if reg_rd(REG_TIMER_MASK) & TIMER_IDLE == 0 {
        return;
    }
    if !idle() {
        count!(others);
        log::event("machw_idle_not", &[reg_rd(REG_STATE)]);
        recover();
        return;
    }
    clear(REG_TIMER_MASK, TIMER_IDLE);
    kernel::evt_set(EVT_IDLE);
}

/// The MAC did not go idle: its state machines are reset, or all of it.
unsafe fn force(wait: u32) {
    if fsm_reset(wait) == 0 {
        reset_evt(1);
    }
}

/// `mm_force_idle_req` [I]: the MAC idle now, polled with interrupts masked;
/// TX paused when a channel is in use; MM HOST_BYPASSED.
#[inline(never)]
pub unsafe extern "C" fn force_idle() {
    count!(forced);
    if vendor::ke_state_get(TASK_MM) == MM_NO_IDLE {
        // (the vendor's stopped the firmware here)
        log::event("machw_force_no_idle", &[]);
    }
    vendor_critical(|| {
        let was = reg_rd(REG_STATE);
        reg_wr(REG_STATE, 0);
        let t0 = time();
        let mut late = false;
        while !idle() {
            txbw::drop_polled();
            if time().wrapping_sub(t0) > IDLE_FORCED {
                late = true;
                break;
            }
        }
        let s = &raw mut SEEN;
        (*s).forced_max = (*s).forced_max.max(time().wrapping_sub(t0));
        if late {
            count!(forced_late);
            log::event("machw_idle_late", &[was, reg_rd(REG_STATE)]);
            force(0);
        } else {
            if was & 0xf != 0 {
                let t0 = time();
                while reg_rd(REG_INT_STATUS) & reg_rd(REG_INT_ENABLE) & INT_IDLE == 0 {
                    if time().wrapping_sub(t0) > IDLE_INTERRUPT {
                        count!(forced_no_irq);
                        log::event("machw_idle_no_irq", &[was, reg_rd(REG_INT_STATUS), reg_rd(REG_INT_ENABLE)]);
                        force(1);
                        break;
                    }
                }
            }
        }
        reg_wr(REG_INT_ACK, INT_IDLE);
        if flag(CHAN_SCHEDULED) {
            txreset::pause();
        }
        vendor::ke_state_set(TASK_MM, MM_HOST_BYPASSED);
        wr16(MM_KEPT_STATES as *mut u8, 0, 0);
    });
}

// ---- the general interrupt (IRQ 2) -----------------------------------------------

/// `hal_machw_gen_handler`, the handler of IRQ 2.
pub unsafe extern "C" fn gen_irq() {
    count!(irqs);
    let status = reg_rd(REG_INT_STATUS) & reg_rd(REG_INT_ENABLE);
    reg_wr(REG_INT_ACK, status);
    if status & INT_TBTT != 0 {
        kernel::evt_set(crate::ap::EVT_TBTT);
    }
    if status & INT_BEACONS != 0 {
        count!(beacons);
        log::event("machw_beacon_irq", &[status]);
    }
    if status & INT_IDLE != 0 {
        count!(idles);
        idle_irq();
    }
    if status & INT_TIMERS != 0 {
        count!(timers);
        timer_irq();
    }
    if status & INT_ERRORS != 0 {
        count!(errors);
        (&raw mut SEEN.last_status).write(status);
        log::event("machw_error", &[status, reg_rd(REG_STATE)]);
        recover();
    }
}

/// `hal_machw_abs_timer_handler`: a TX queue's frame did not come back in
/// time, or the MAC did not go idle: the reset. (The beacon queue's is only
/// halted and flushed.)
unsafe fn timer_irq() {
    let status = reg_rd(REG_TIMER_STATUS);
    reg_wr(REG_TIMER_CLEAR, status);
    if status & TIMER_UNUSED != 0 {
        log::event("machw_timer_unused", &[status]);
        clear(REG_TIMER_MASK, TIMER_UNUSED);
    }
    if status & TIMER_BCN != 0 {
        txctl::halt_ac(BCN_QUEUE);
        txreset::flush_ac(BCN_QUEUE);
    }
    if status & TIMER_TX != 0 {
        if rd8(CFG_NO_TIMEOUTS as *mut u8, 0) != 0 {
            set(REG_CONTROL, 0x700);
            return;
        }
        if !idle() {
            cca::timed_out();
        }
    }
    if status & (TIMER_TX | TIMER_HE | TIMER_IDLE) != 0 {
        count!(timeouts);
        (&raw mut SEEN.last_status).write(status);
        log::event("machw_timer", &[status, reg_rd(REG_STATE)]);
        recover();
    }
}

// ---- recovery -------------------------------------------------------------

unsafe fn queue_busy(q: usize) -> bool {
    rd32((TXLIST + q * TXLIST_SIZE) as *mut u8, 0) != 0
}

/// Has the hardware any frame to send?
pub unsafe fn sending() -> bool {
    (0..QUEUES).any(|q| queue_busy(q))
}

/// The MAC's state machines are reset with the modem held, and the TX queues
/// put back to where they were. `wait`: 20 µs of the MAC's time behind the
/// reset. The MAC is left idle. 0 when it may not be done: TX paused, or a
/// beacon under way. (The vendor's could also give the MAC its old state back
/// and call a function before the modem was let go: none of the callers left
/// asks for either.)
#[inline(never)]
pub unsafe extern "C" fn fsm_reset(wait: u32) -> u32 {
    let mut done = 0;
    vendor_critical(|| {
        if rd8(TXLIST as *mut u8, TXLIST_PAUSED) != 0 || queue_busy(BCN_QUEUE as usize) {
            count!(fsm_refused);
            return;
        }
        count!(fsm_resets);
        let mut heads = [0u32; 4];
        for (i, h) in heads.iter_mut().enumerate() {
            *h = reg_rd(REG_DMA_AT + 4 * i);
        }
        let hiq = reg_rd(REG_DMA_AT_HIQ);
        clear(REG_CONTROL, CONTROL_RUN);
        reg_wr(REG_FSM_RESET, 0x3c);
        while reg_rd(REG_FSM_RESET) & 4 != 0 {}
        if wait != 0 {
            let t0 = reg_rd(REG_MAC_TIME);
            while reg_rd(REG_MAC_TIME).wrapping_sub(t0) < 20 {}
        }
        set(REG_MODEM_HOLD, MODEM_HOLD);
        for (q, h) in heads.iter().enumerate() {
            if *h != 0 && queue_busy(q) {
                reg_wr(REG_DMA_HEAD + 4 * q, *h);
                reg_wr(REG_DMA_TRIGGER, 1 << (q + 9));
            }
        }
        if hiq != 0 && queue_busy(5) {
            reg_wr(REG_DMA_HEAD_HIQ, hiq);
            reg_wr(REG_DMA_TRIGGER, 1 << 14);
        }
        set(REG_FSM_RESET, 0x1_0000);
        set(REG_CONTROL, CONTROL_RUN);
        clear(REG_MODEM_HOLD, MODEM_HOLD);
        if reg_rd(REG_TIMER_MASK) & TIMER_IDLE != 0 {
            // idle had been asked for: it is now
            reg_wr(REG_TIMER_CLEAR, TIMER_IDLE);
            clear(REG_TIMER_MASK, TIMER_IDLE);
            kernel::evt_set(EVT_IDLE);
        }
        log::event("machw_fsm_reset", &[wait, reg_rd(REG_STATE)]);
        done = 1;
    });
    done
}

/// `hal_machw_reset` [I]: the MAC idle with its state machines reset, nothing
/// pending, its interrupts on.
unsafe fn reset_hw() {
    clear(REG_CONTROL, CONTROL_RUN);
    reg_wr(REG_STATE, 0);
    reg_wr(REG_FSM_RESET, 0x3c);
    let t0 = time();
    while !idle() {
        if time().wrapping_sub(t0) > IDLE_IN_RESET {
            count!(resets_late);
            log::event("machw_reset_late", &[reg_rd(REG_STATE)]);
            break;
        }
    }
    set(REG_FSM_RESET, 0x1_0000);
    clear(REG_TIMER_MASK, 0xff);
    reg_wr(REG_TXRX_ACK, 0xffff_ffff);
    reg_wr(REG_INT_ACK, INT_ERRORS | INT_IDLE);
    set(REG_INT_ENABLE, MASTER);
    set(REG_TXRX_ENABLE, MASTER);
    set(REG_INT_ENABLE_3, MASTER);
    set(REG_CONTROL, CONTROL_RUN);
}

/// `rwnxl_reset_evt`, the handler of event 31 (`in_idle` 0) and the forced
/// idle's last resort (1): the MAC is reset, the frames it had are confirmed
/// or sent again, MM gets it back active when it was; reception goes on where
/// it was.
pub unsafe extern "C" fn reset_evt(in_idle: u32) {
    count!(resets);
    vendor_critical(|| {
        log::event("machw_reset", &[in_idle, reg_rd(REG_STATE), reg_rd(REG_INT_STATUS), reg_rd(REG_TXRX_ACK - 4)]);
        kernel::evt_clear(EVT_RESET);
        reset_hw();
        field(REG_MODEM_4088, 0xff, 0x80);
        clear(REG_0400, 0xff00_0000);
        set(REG_0400, 0x10);
        let t0 = time();
        while time().wrapping_sub(t0) <= 100 {}
        set(REG_MODEM_HOLD, MODEM_HOLD);
        txreset::reset();
        clear(REG_0400, 0x10);
        clear(REG_MODEM_HOLD, MODEM_HOLD);
        if in_idle == 0 {
            if vendor::ke_state_get(TASK_MM) == MM_ACTIVE {
                mm::active();
            } else {
                vendor::ke_state_set(TASK_MM, MM_IDLE);
            }
        }
        if vendor::ke_state_get(TASK_MM) == MM_IDLE {
            kernel::evt_clear(EVT_IDLE);
        }
        txframe::repush_all();
        cca::step_up();
        rxring::resume();
    });
    power::restarted();
}
