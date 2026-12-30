// SPDX-License-Identifier: MIT
//! The lower MAC's channel contexts: the context table, a context's link to an
//! interface and the channel switch that comes with the first link, the retune
//! on `MM_CHAN_CTXT_UPDATE_REQ`, the unlink, "may this interface send", the TX
//! power of self-made frames by context. What our driver asks for: a context
//! created and linked at `add_interface` (`softmac::chan_ctxt_create`),
//! updated at every channel change (mac80211's software scan included),
//! unlinked at `remove_interface`: one scheduled context.
//!
//! The environment (0x191860) and the five contexts (0x1918c0, 0x1c bytes
//! each: three for traffic, the scan's, the remain-on-channel's) stay where
//! they were and as they were: the TX path reads the current context and an
//! interface's (`vif + 0x48`).
//!
//! Not ported: remain-on-channel, the lower MAC's scan, the timed and
//! multi-context switch, P2P absence, CSA, the monitor link; what would need
//! them is logged. Two of the vendor's quirks are kept as they are for
//! now (the basic-rate register from `mm_env`; the context's power 15 dBm
//! after a link). Unlike the vendor's: no Null frame to an interface without
//! its AP station (the vendor's sent one for station 0xff at presence).
//!
//! The switch: `switch_start` sends MM its forced idle (0x97); with the MAC
//! idle MM calls `goto_idle_cb`, which has the MAC idle by force (the vendor's
//! `mm_force_idle_req`), sends the PM=1 Nulls of "absence" on the old channel
//! and, once they are confirmed (or with none to send), switches: PHY, power,
//! basic rates, the indication to the host, the presence Nulls, postponed
//! frames, MM active.

use crate::mem::{rd16, rd32, rd8, reg_rd, reg_wr, vendor_critical, wr16, wr32, wr8};
use crate::vendor::{self, vif_info};
use crate::{hetb, hostmsg, log, machw, mm, phy, power, rxring, txframe, txreset};

const ENV: usize = 0x0019_1860;
const ENV_SIZE: usize = 0x60;
/// Free contexts, scheduled ones, the TBTT switch list, free and pending
/// switch elements (`co_list`s); the current context, the one being
/// switched to; two timers (`{next, callback, argument, time}`); status
/// bits; Nulls awaited before a switch; scheduled contexts; interfaces in
/// TBTT presence.
const E_FREE: usize = 0x00;
const E_SCHED: usize = 0x08;
const E_TBTT: usize = 0x10;
const E_SW_FREE: usize = 0x18;
const E_SW_PENDING: usize = 0x20;
const E_CURRENT: usize = 0x28;
const E_TARGET: usize = 0x2c;
const E_CONN_LESS_TIMER: usize = 0x30;
const E_SWITCH_TIMER: usize = 0x40;
const E_STATUS: usize = 0x58;
const E_NULLS: usize = 0x59;
const E_NB_SCHED: usize = 0x5a;
const E_TBTT_PRESENCE: usize = 0x5b;
const T_CB: usize = 4;
const T_ARG: usize = 8;
/// Status bits: remain-on-channel and scan running; beacon detection.
const ST_ROC_SCAN: u8 = 0x0c;
const ST_BCN_DETECT: u8 = 0x20;
/// The four switch elements (0x10 bytes each).
const SW_ELEMS: usize = 0x0019_1820;
const SW_ELEM_SIZE: usize = 0x10;

const CTX_TAB: usize = 0x0019_18c0;
const CTX_SIZE: usize = 0x1c;
const CTX_TRAFFIC: usize = 3;
const CTX_ALL: usize = 5;
/// A context: its channel (`struct mac_chan_op`, 10 bytes: band, width,
/// primary 20 MHz, centres 1 and 2, TX power, flags), the task to confirm
/// to, status, index (0-2 traffic, 3 scan, 4 remain-on-channel; 0xff
/// unused), interfaces linked, its interface (scan, ROC), the GO using it.
const C_CHAN: usize = 0x04;
const C_BAND: usize = 0x04;
const C_WIDTH: usize = 0x05;
const C_PRIM20: usize = 0x06;
const C_CENTER1: usize = 0x08;
const C_CENTER2: usize = 0x0a;
const C_POWER: usize = 0x0c;
const C_FLAGS: usize = 0x0d;
const C_TASK: usize = 0x0e;
const C_STATUS: usize = 0x10;
const C_IDX: usize = 0x18;
const C_LINKED: usize = 0x19;
const C_VIF: usize = 0x1a;
const C_GO_VIF: usize = 0x1b;
const CHAN_OP_SIZE: usize = 10;
const WIDTH_160: u8 = 3;
const NONE: u8 = 0xff;
const CTX_SCAN: u8 = 3;
const CTX_ROC: u8 = 4;
/// Statuses: not scheduled, not on the air yet, going idle for it, waiting
/// for the absence Nulls, on the air, sending the absence Nulls.
const S_NOT_SCHED: u8 = 0;
const S_NOT_PROGRAMMED: u8 = 1;
const S_GOING_IDLE: u8 = 2;
const S_WAIT_NULLS: u8 = 3;
const S_PRESENT: u8 = 4;
const S_SENDING_NULLS: u8 = 6;

/// An interface: its TBTT element and flags (bit 0 on the TBTT list, bit 1
/// in TBTT presence), the GO it follows, its two power bytes.
const V_TBTT_ELEM: usize = 0x4c;
const V_TBTT_FLAGS: usize = 0x55;
const V_GO_VIF: usize = 0x56;
const V_POWER_2: usize = 0x6e;
const POWER_DEFAULT: i8 = 15;
const POWER_UNSET: i8 = 0x7f;

const MM_CHANNEL_SWITCH_IND: u32 = 0x44;
const MM_CHANNEL_PRE_SWITCH_IND: u32 = 0x45;
const MM_FORCE_IDLE_REQ: u32 = 0x97;
const TASK_MM: u32 = 0;
const TASK_API: u32 = 0x0d;
const TASK_NONE: u32 = 0xff;

/// The PM bit of the MAC's control register; a register whose bit 31 goes
/// with it when the configuration byte says so [I]; the basic-rate
/// register and `mm_env`'s basic rates by band.
const REG_CONTROL: usize = 0x4032_004c;
const PM_BIT: u32 = 4;
const REG_ABSENCE: usize = 0x4032_0434;
const CFG_ABSENCE: usize = 0x0018_297a;
const REG_BASIC_RATES: usize = 0x4032_00dc;
const MM_BASIC_RATES: usize = 0x0019_0fbc;
/// TX paused, "a switch waits for the absence Nulls".
const TX_PAUSED: usize = 0x0018_93f7;
const NULLS_AWAITED: usize = 0x0018_2579;
/// Configuration: a timer after a link with one context (0 in the image,
/// not ported).
const CFG_LINK_TIMER: usize = crate::data::place!(config.link_timer);

#[repr(C)]
struct Seen {
    links: u32,
    unlinks: u32,
    switches: u32,
    updates: u32,
    retunes: u32,
    nulls: u32,
    /// Something only the vendor's multi-context, scan or remain-on-channel
    /// code would do, logged.
    not_ported: u32,
    stray_timers: u32,
}

#[used]
static mut SEEN: Seen = Seen {
    links: 0,
    unlinks: 0,
    switches: 0,
    updates: 0,
    retunes: 0,
    nulls: 0,
    not_ported: 0,
    stray_timers: 0,
};

macro_rules! count {
    ($field:ident) => {
        let s = &raw mut SEEN;
        (*s).$field = (*s).$field.wrapping_add(1);
    };
}

#[inline(always)]
unsafe fn env() -> *mut u8 {
    ENV as *mut u8
}

#[inline(always)]
unsafe fn ctx(idx: usize) -> *mut u8 {
    (CTX_TAB + idx * CTX_SIZE) as *mut u8
}

unsafe fn vif_entry(idx: usize) -> *mut u8 {
    (vendor::VIF_INFO_TAB + idx * vendor::VIF_INFO_SIZE) as *mut u8
}

unsafe fn current() -> *mut u8 {
    rd32(env(), E_CURRENT) as *mut u8
}

unsafe fn target() -> *mut u8 {
    rd32(env(), E_TARGET) as *mut u8
}

unsafe fn not_ported(what: &str, values: &[u32]) {
    count!(not_ported);
    log::event(what, values);
}

/// The two timers' callback: nothing that runs arms them (remain-on-channel,
/// scan, the timed switch).
unsafe extern "C" fn stray_timer(env: *mut u8) {
    count!(stray_timers);
    log::event("chan_stray_timer", &[env as u32]);
}

/// `chan_init` (from `mm::init`).
pub unsafe extern "C" fn init() {
    core::ptr::write_bytes(env(), 0, ENV_SIZE);
    for i in 0..CTX_ALL {
        let c = ctx(i);
        core::ptr::write_bytes(c, 0, CTX_SIZE);
        wr16(c, C_TASK, NONE as u16);
        wr8(c, C_IDX, NONE);
        wr8(c, C_GO_VIF, NONE);
        if i < CTX_TRAFFIC {
            vendor::co_list_push_back(env().add(E_FREE), c);
        }
    }
    vendor::co_list_init(env().add(E_SW_FREE));
    vendor::co_list_init(env().add(E_SW_PENDING));
    for i in 0..4 {
        vendor::co_list_push_back(env().add(E_SW_FREE), (SW_ELEMS + i * SW_ELEM_SIZE) as *mut u8);
    }
    let cb = stray_timer as *const () as usize as u32;
    wr32(env(), E_CONN_LESS_TIMER + T_CB, cb);
    wr32(env(), E_SWITCH_TIMER + T_CB, cb);
    wr32(env(), E_SWITCH_TIMER + T_ARG, 0);
}

/// `chan_ctxt_add`: a traffic context for `op` (10 bytes), shared with a used
/// one on the same band and primary channel when the widths allow (the
/// vendor's rule); 0 and its index, or 1.
pub unsafe extern "C" fn add(op: *const u8, idx_out: *mut u8) -> u32 {
    let op = op as *mut u8;
    let (band, width, prim20) = (rd8(op, 0), rd8(op, 1), rd16(op, 2));
    for i in 0..CTX_TRAFFIC {
        let c = ctx(i);
        if rd8(c, C_IDX) == NONE || rd8(c, C_BAND) != band || rd16(c, C_PRIM20) != prim20 {
            continue;
        }
        let w = rd8(c, C_WIDTH);
        let share = if w == width {
            rd16(c, C_CENTER1) == rd16(op, 4) && rd16(c, C_CENTER2) == rd16(op, 6)
        } else if w > width {
            width != WIDTH_160
        } else if w != WIDTH_160 {
            // wider now
            wr8(c, C_WIDTH, width);
            wr16(c, C_CENTER2, rd16(op, 6));
            wr16(c, C_CENTER1, rd16(op, 4));
            if current() == c && rd8(env(), E_NB_SCHED) == 1 {
                phy::set_channel(c.add(C_CHAN), 0);
            }
            true
        } else {
            false
        };
        if share {
            idx_out.write(i as u8);
            return 0;
        }
    }
    let c = vendor::co_list_pop_front(env().add(E_FREE));
    if c.is_null() {
        log::event("chan_add_none_free", &[band as u32, prim20 as u32]);
        return 1;
    }
    let i = ((c as usize - CTX_TAB) / CTX_SIZE) as u8;
    wr8(c, C_IDX, i);
    idx_out.write(i);
    core::ptr::copy_nonoverlapping(op, c.add(C_CHAN), CHAN_OP_SIZE);
    0
}

/// `chan_ctxt_del`: the context free again.
pub unsafe extern "C" fn del(idx: u32) {
    let c = ctx(idx as usize);
    if rd8(c, C_IDX) == NONE || rd8(c, C_LINKED) != 0 {
        log::event("chan_del_odd", &[idx, rd8(c, C_IDX) as u32, rd8(c, C_LINKED) as u32]);
    }
    vendor::co_list_push_back(env().add(E_FREE), c);
    core::ptr::write_bytes(c, 0, CTX_SIZE);
    wr16(c, C_TASK, NONE as u16);
    wr8(c, C_IDX, NONE);
    wr8(c, C_GO_VIF, NONE);
}

/// `chan_ctxt_link`: interface `vif_idx` on context `ctx_idx`; the first
/// interface schedules the context and switches to it.
pub unsafe extern "C" fn link(vif_idx: u32, ctx_idx: u32) {
    let c = ctx(ctx_idx as usize);
    let vif = vif_entry(vif_idx as usize);
    if rd32(vif, vif_info::CHAN_CTXT) != 0 || rd8(c, C_IDX) == NONE {
        log::event("chan_link_odd", &[vif_idx, ctx_idx, rd32(vif, vif_info::CHAN_CTXT)]);
    }
    count!(links);
    let linked = rd8(c, C_LINKED).wrapping_add(1);
    wr8(c, C_LINKED, linked);
    wr32(vif, vif_info::CHAN_CTXT, c as u32);
    wr8(vif, V_TBTT_FLAGS, 0);
    if linked == 1 {
        wr8(c, C_STATUS, S_NOT_PROGRAMMED);
        let nb = rd8(env(), E_NB_SCHED).wrapping_add(1);
        wr8(env(), E_NB_SCHED, nb);
        if nb > 1 {
            not_ported("chan_link_second_context", &[ctx_idx, nb as u32]);
        }
        vendor::co_list_push_back(env().add(E_SCHED), c);
        if rd8(env(), E_STATUS) & ST_ROC_SCAN != 0 {
            not_ported("chan_link_during_roc_scan", &[ctx_idx]);
        } else if !target().is_null() {
            wr32(env(), E_TARGET, c as u32);
        } else {
            switch_start(c);
        }
    }
    log::event("chan_link", &[vif_idx, ctx_idx, rd8(env(), E_NB_SCHED) as u32]);
    wr8(vif, V_GO_VIF, NONE);
    update_tx_power(c);
    if rd8(CFG_LINK_TIMER as *mut u8, 0) != 0 {
        not_ported("chan_link_timer", &[]);
    }
}

/// `chan_ctxt_unlink`: interface `vif_idx` off its context; the last one
/// unschedules and frees it (the MAC stays on the channel).
pub unsafe extern "C" fn unlink(vif_idx: u32) {
    let vif = vif_entry(vif_idx as usize);
    let c = rd32(vif, vif_info::CHAN_CTXT) as *mut u8;
    if c.is_null() {
        log::event("chan_unlink_none", &[vif_idx]);
        return;
    }
    count!(unlinks);
    log::event("chan_unlink", &[vif_idx, rd8(c, C_IDX) as u32, rd8(c, C_STATUS) as u32]);
    vendor::co_list_extract(env().add(E_TBTT), vif.add(V_TBTT_ELEM));
    if rd8(vif, V_TBTT_FLAGS) & 2 != 0 {
        wr8(env(), E_TBTT_PRESENCE, rd8(env(), E_TBTT_PRESENCE).wrapping_sub(1));
    }
    wr8(vif, V_TBTT_FLAGS, 0);
    wr32(vif, vif_info::CHAN_CTXT, 0);
    let linked = rd8(c, C_LINKED).wrapping_sub(1);
    wr8(c, C_LINKED, linked);
    if linked != 0 {
        update_tx_power(c);
        return;
    }
    if rd8(c, C_STATUS) != S_NOT_SCHED {
        vendor::co_list_extract(env().add(E_SCHED), c);
        wr8(c, C_STATUS, S_NOT_SCHED);
        let nb = rd8(env(), E_NB_SCHED).wrapping_sub(1);
        wr8(env(), E_NB_SCHED, nb);
        if nb != 0 {
            not_ported("chan_unlink_other_context", &[nb as u32]);
        }
        if current() == c {
            wr32(env(), E_CURRENT, 0);
        } else if target() == c {
            wr32(env(), E_TARGET, 0);
        }
    }
    del(rd8(c, C_IDX) as u32);
}

/// MM_CHAN_CTXT_UPDATE_REQ `{u8 index, pad, mac_chan_op}` (with the MAC idle):
/// the context's channel anew; retuned when it is current.
pub unsafe extern "C" fn update(req: *const u8) {
    let req = req as *mut u8;
    let c = ctx(rd8(req, 0) as usize);
    count!(updates);
    core::ptr::copy_nonoverlapping(req.add(2), c.add(C_CHAN), CHAN_OP_SIZE);
    if current() != c {
        return;
    }
    count!(retunes);
    vendor_critical(|| {
        rxring::mpdu_isr();
        rxring::cntrl_evt(0);
    });
    phy::set_channel(req.add(2), 0);
    phy::own_frames_power(rd8(c, C_POWER) as i8 as i32 as u32);
    power::moved();
}

/// `chan_switch_start`: to `c`, through MM's forced idle.
pub unsafe extern "C" fn switch_start(c: *mut u8) {
    if !target().is_null() {
        wr32(env(), E_TARGET, c as u32);
        return;
    }
    let cur = current();
    if cur == c {
        wr8(c, C_STATUS, S_PRESENT);
        return;
    }
    if !cur.is_null() && rd8(cur, C_IDX) != CTX_SCAN {
        let m = vendor::ke_msg_alloc(MM_CHANNEL_PRE_SWITCH_IND, TASK_API, TASK_MM, 1);
        wr8(m, 0, rd8(cur, C_IDX));
        hostmsg::ke_msg_send(m);
    }
    wr32(env(), E_TARGET, c as u32);
    wr8(c, C_STATUS, S_GOING_IDLE);
    let m = vendor::ke_msg_alloc(MM_FORCE_IDLE_REQ, TASK_MM, TASK_NONE, 4);
    wr32(m, 0, goto_idle_cb as *const () as usize as u32);
    hostmsg::ke_msg_send(m);
}

/// The forced idle's callback, MM idle: the MAC idle by force, the absence
/// Nulls; with none to wait for, the switch.
unsafe extern "C" fn goto_idle_cb() {
    machw::force_idle();
    if absence() == 0 {
        pre_switch();
    }
}

/// An absence Null confirmed: the last one lets the switch go on.
unsafe extern "C" fn nulls_cfm(_env: *mut u8, _status: u32) {
    let n = rd8(env(), E_NULLS);
    if n == 0 {
        return;
    }
    wr8(env(), E_NULLS, n - 1);
    if n == 1 && rd8(NULLS_AWAITED as *mut u8, 0) == 1 {
        wr8(NULLS_AWAITED as *mut u8, 0, 0);
        machw::force_idle();
        pre_switch();
    }
}

/// To the context being switched to.
unsafe fn pre_switch() {
    if rd8(env(), E_STATUS) & ST_ROC_SCAN != 0 {
        not_ported("chan_switch_roc_scan", &[rd8(env(), E_STATUS) as u32]);
        return;
    }
    if target().is_null() {
        log::event("chan_switch_none", &[]);
        return;
    }
    switch_channel();
}

/// The interfaces on context `c` that are active station interfaces with
/// their AP station.
unsafe fn for_station_vifs(c: *mut u8, mut f: impl FnMut(*mut u8, u32)) {
    let mut v = rd32(vendor::VIF_LIST as *mut u8, 0) as *mut u8;
    while !v.is_null() {
        let ap = rd8(v, vif_info::AP_STA_IDX) as u32;
        if rd32(v, vif_info::CHAN_CTXT) as *mut u8 == c
            && rd8(v, vif_info::TYPE) == 0
            && rd8(v, vif_info::ACTIVE) != 0
            && (ap as usize) < vendor::STA_MAX
        {
            f(v, ap);
        }
        v = rd32(v, 0) as *mut u8;
    }
}

/// `chan_notify_absence`: PM bit on, a PM=1 Null to the AP of each active
/// station interface on the current context; returns how many more Nulls the
/// switch now waits for.
unsafe fn absence() -> u32 {
    let before = rd8(env(), E_NULLS) as u32;
    hetb::off();
    let cur = current();
    if cur.is_null() {
        return 0;
    }
    reg_wr(REG_CONTROL, reg_rd(REG_CONTROL) | PM_BIT);
    if rd8(CFG_ABSENCE as *mut u8, 0) != 0 {
        reg_wr(REG_ABSENCE, reg_rd(REG_ABSENCE) | 1 << 31);
    }
    let mut n = before;
    for_station_vifs(cur, |_, ap| {
        let saved = rd8(cur, C_STATUS);
        wr8(cur, C_STATUS, S_SENDING_NULLS);
        if txframe::send_proper_null(ap, nulls_cfm as *const () as usize as u32, 0) == 0 {
            count!(nulls);
            n += 1;
            wr8(NULLS_AWAITED as *mut u8, 0, 1);
        }
        wr8(cur, C_STATUS, saved);
    });
    wr8(env(), E_NULLS, n as u8);
    let new = n - before;
    if !target().is_null() {
        if new != 0 {
            wr8(cur, C_STATUS, S_WAIT_NULLS);
            mm::active();
        }
        return new;
    }
    mm::active();
    if n != 0 {
        wr8(env(), E_NULLS, (n - 1) as u8);
    }
    0
}

/// `chan_notify_presence`: HE trigger response on, PM bit off, a PM=0 Null to
/// the AP of each active station interface on the current context.
unsafe fn presence() {
    hetb::on();
    reg_wr(REG_CONTROL, reg_rd(REG_CONTROL) & !PM_BIT);
    for_station_vifs(current(), |_, ap| {
        if rd8(CFG_ABSENCE as *mut u8, 0) != 0 {
            reg_wr(REG_ABSENCE, reg_rd(REG_ABSENCE) & !(1 << 31));
        }
        count!(nulls);
        txframe::send_proper_null(ap, 0, 0);
    });
    power::restarted();
}

/// `chan_switch_channel`: the PHY on the target's channel, the power and basic
/// rates for it, the host told; it is current and present, TX resumed, the
/// presence Nulls, its interfaces' postponed frames; MM active.
unsafe fn switch_channel() {
    let c = target();
    if rd8(c, C_IDX) as usize >= CTX_TRAFFIC {
        not_ported("chan_switch_to_roc_scan", &[rd8(c, C_IDX) as u32]);
        return;
    }
    count!(switches);
    phy::set_channel(c.add(C_CHAN), 0);
    phy::own_frames_power(rd8(c, C_POWER) as i8 as i32 as u32);
    reg_wr(REG_BASIC_RATES, rd32(MM_BASIC_RATES as *mut u8, 4 * rd8(c, C_BAND) as usize));
    let m = vendor::ke_msg_alloc(MM_CHANNEL_SWITCH_IND, TASK_API, TASK_MM, 4);
    wr8(m, 0, rd8(c, C_IDX));
    wr8(m, 1, 0);
    wr8(m, 2, rd8(c, C_VIF));
    wr8(m, 3, 0);
    hostmsg::ke_msg_send(m);
    let cur = current();
    if !cur.is_null() {
        wr8(cur, C_STATUS, S_NOT_PROGRAMMED);
    }
    wr32(env(), E_CURRENT, c as u32);
    wr32(env(), E_TARGET, 0);
    wr8(c, C_STATUS, S_PRESENT);
    log::event("chan_switch", &[rd8(c, C_IDX) as u32, rd16(c, C_PRIM20) as u32, rd8(c, C_WIDTH) as u32]);
    if rd8(TX_PAUSED as *mut u8, 0) != 0 {
        txreset::resume();
    }
    presence();
    let mut v = rd32(vendor::VIF_LIST as *mut u8, 0) as *mut u8;
    while !v.is_null() {
        if rd32(v, vif_info::CHAN_CTXT) as *mut u8 == c {
            txframe::repush_postponed(v);
        }
        v = rd32(v, 0) as *mut u8;
    }
    mm::active();
}

/// `chan_update_tx_power`: the context's power from its first interface (the
/// lower of its two power bytes; unset: 15 dBm), the self-made frames' power
/// register when it is current.
pub unsafe extern "C" fn update_tx_power(c: *mut u8) {
    let mut p = POWER_DEFAULT;
    if rd8(c, C_LINKED) != 0 {
        for i in 0..vendor::VIF_MAX {
            let v = vif_entry(i);
            if rd32(v, vif_info::CHAN_CTXT) as *mut u8 == c {
                let a = rd8(v, vif_info::POWER_ARG) as i8;
                let b = rd8(v, V_POWER_2) as i8;
                p = if a < b { a } else { b };
                if p == POWER_UNSET {
                    p = POWER_DEFAULT;
                }
                break;
            }
        }
    }
    wr8(c, C_POWER, p as u8);
    if current() == c {
        phy::own_frames_power(p as i32 as u32);
    }
}

/// `chan_is_on_channel`: is the radio on `vif`'s channel?
pub unsafe extern "C" fn is_on_channel(vif: *mut u8) -> u32 {
    let cur = current();
    if cur.is_null() {
        return 0;
    }
    let idx = rd8(cur, C_IDX);
    if (idx as usize) < CTX_TRAFFIC {
        return (rd32(vif, vif_info::CHAN_CTXT) as *mut u8 == cur) as u32;
    }
    let own = rd32(vif, vif_info::CHAN_CTXT) as *mut u8;
    if !own.is_null() && rd8(vif, vif_info::P2P) == 0 && idx == CTX_ROC {
        return same_channel(cur, own) as u32;
    }
    (rd8(cur, C_VIF) == rd8(vif, vif_info::INDEX)) as u32
}

/// Two contexts on the same channel (band and width, flags, primary, centres).
unsafe fn same_channel(a: *mut u8, b: *mut u8) -> bool {
    rd16(a, C_BAND) == rd16(b, C_BAND)
        && rd8(a, C_FLAGS) == rd8(b, C_FLAGS)
        && rd16(a, C_PRIM20) == rd16(b, C_PRIM20)
        && rd16(a, C_CENTER1) == rd16(b, C_CENTER1)
        && rd16(a, C_CENTER2) == rd16(b, C_CENTER2)
}

/// `chan_is_tx_allowed`: on its channel and no switch under way (but while the
/// current context sends its absence Nulls).
pub unsafe extern "C" fn is_tx_allowed(vif: *mut u8) -> u32 {
    if is_on_channel(vif) == 0 {
        return 0;
    }
    if target().is_null() {
        return 1;
    }
    (rd8(current(), C_STATUS) == S_SENDING_NULLS) as u32
}

/// `chan_bcn_detect_start`: a remain-on-channel to detect the AP's beacons,
/// with two scheduled contexts only.
pub unsafe extern "C" fn bcn_detect_start(vif: *mut u8) {
    if rd8(env(), E_STATUS) & ST_BCN_DETECT == 0 && rd8(env(), E_NB_SCHED) > 1 {
        not_ported("chan_bcn_detect", &[rd8(vif, vif_info::INDEX) as u32]);
    }
}
