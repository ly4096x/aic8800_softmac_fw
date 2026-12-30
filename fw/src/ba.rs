// SPDX-License-Identifier: MIT
//! TX Block Ack agreements (we are the originator) and their windows, in
//! place of the vendor's Block Ack manager.
//!
//! mac80211 negotiates an agreement and the host tells us (`proto`). From
//! then on the frames of that station and TID go out under it: the lower MAC
//! may aggregate them, a frame that was not acknowledged is sent again while
//! it has time to live, and the host interface holds frames back while the
//! window is full.
//!
//! The lower MAC keeps two words of its own about an agreement, set and
//! cleared by MM's MM_BA_ADD_REQ and MM_BA_DEL_REQ (`mm`): we send it those
//! and act on its confirms, which come to our task. Its handlers take "is
//! there an agreement" from one byte of the station's entry, which is kept
//! here: the agreement's index, or `NONE`.
//!
//! Everything here runs from the kernel's main loop (message handlers, the
//! host interface's and the lower MAC's events): nothing is locked.

use crate::mem::{rd16, rd32, rd8, reg_rd, wr16, wr32};
use crate::vendor::{self, sta_info, txdesc};
use crate::{log, proto};

/// No agreement: what `add` and `del` return then, and what the station's
/// entry holds.
pub const NONE: u32 = 0x21;

const AGREEMENTS: usize = 16;
const TIDS: usize = 8;

const FREE: u8 = 0;
/// The lower MAC has been told; its confirm is not here yet.
const WAIT_ADD: u8 = 1;
const ACTIVE: u8 = 2;
/// The lower MAC has been told to forget it.
const WAIT_DEL: u8 = 3;

/// A window slot: the frame with that sequence number has not been given to
/// the lower MAC, is with it, or is done with (acknowledged or given up).
const SLOT_FREE: u8 = 0;
const SLOT_SENT: u8 = 1;
const SLOT_DONE: u8 = 2;

struct Agreement {
    state: u8,
    sta: u8,
    tid: u8,
    /// The slot of `fsn`: the slots are a ring.
    first: u8,
    /// The peer's reordering buffer, in frames: 1 to 256.
    bufsz: u16,
    /// The oldest sequence number not done with: where the window starts.
    fsn: u16,
    /// The sequence number after the newest frame the host has given us.
    next: u16,
    /// Credits that did not fit the byte of the confirm they came with.
    owed: u16,
    slots: [u8; 256],
}

static mut TABLE: [Agreement; AGREEMENTS] = [const {
    Agreement { state: FREE, sta: 0, tid: 0, first: 0, bufsz: 0, fsn: 0, next: 0, owed: 0, slots: [0; 256] }
}; AGREEMENTS];

unsafe fn entry(idx: usize) -> *mut Agreement {
    (&raw mut TABLE).cast::<Agreement>().add(idx)
}

unsafe fn sta_entry(sta: usize) -> *mut u8 {
    (vendor::STA_INFO_TAB + sta * vendor::STA_INFO_SIZE) as *mut u8
}

/// The byte of the station's entry that says which agreement its TID has.
unsafe fn sta_agreement(sta: usize, tid: usize) -> *mut u8 {
    sta_entry(sta).add(sta_info::BA_INFO + sta_info::BA_INFO_SIZE * tid + sta_info::BA_INFO_TX_IDX)
}

/// The agreement of a station and TID, in whatever state; null without one.
unsafe fn find(sta: usize, tid: usize) -> *mut Agreement {
    if sta >= vendor::STA_MAX || tid >= TIDS {
        return core::ptr::null_mut();
    }
    let idx = sta_agreement(sta, tid).read() as usize;
    if idx >= AGREEMENTS {
        return core::ptr::null_mut();
    }
    let a = entry(idx);
    if (*a).state == FREE || (*a).sta as usize != sta || (*a).tid as usize != tid {
        return core::ptr::null_mut();
    }
    a
}

unsafe fn find_active(sta: usize, tid: usize) -> *mut Agreement {
    let a = find(sta, tid);
    if !a.is_null() && (*a).state != ACTIVE {
        return core::ptr::null_mut();
    }
    a
}

unsafe fn slot(a: *mut Agreement, offset: u16) -> *mut u8 {
    (&raw mut (*a).slots).cast::<u8>().add((*a).first.wrapping_add(offset as u8) as usize)
}

/// Milliseconds (1024 us), 16 bits of them: what a frame's expiry is in.
unsafe fn now_ms() -> u16 {
    (reg_rd(vendor::REG_TIME) >> 10) as u16
}

// ---- what the host asks for (proto.rs) -------------------------------------

/// A TX agreement the host has negotiated: `ssn` is the sequence number of
/// the first frame it will send under it, `bufsz` the peer's buffer. Returns
/// its index, `NONE` if the station and TID have one already or none is free.
/// Frames go out under it once the lower MAC has confirmed.
pub unsafe fn add(sta: u32, tid: u32, ssn: u32, bufsz: u32) -> u32 {
    let (s, t) = (sta as usize, tid as usize);
    if s >= vendor::STA_MAX || t >= TIDS || bufsz == 0 || rd8(sta_entry(s), sta_info::VALID) == 0 {
        return NONE;
    }
    if !find(s, t).is_null() {
        return NONE;
    }
    // A free one, or one whose station no longer points at it (the station
    // went without its agreements being ended: its entry was set up anew).
    let mut idx = 0;
    loop {
        if idx == AGREEMENTS {
            return NONE;
        }
        let a = entry(idx);
        if (*a).state == FREE
            || sta_agreement((*a).sta as usize, (*a).tid as usize).read() as usize != idx
        {
            break;
        }
        idx += 1;
    }
    let a = entry(idx);
    (*a).state = WAIT_ADD;
    (*a).sta = sta as u8;
    (*a).tid = tid as u8;
    (*a).bufsz = if bufsz > 256 { 256 } else { bufsz as u16 };
    (*a).fsn = ssn as u16 & 0xfff;
    (*a).next = ssn as u16 & 0xfff;
    (*a).owed = 0;
    sta_agreement(s, t).write(idx as u8);

    let m = vendor::ke_msg_alloc(vendor::MM_BA_ADD_REQ, vendor::TASK_MM, proto::TASK, 8);
    // m[0] = 0: we are the originator
    m.add(1).write(sta as u8);
    m.add(2).write(tid as u8);
    wr16(m, 4, (*a).bufsz);
    wr16(m, 6, (*a).fsn);
    crate::hostmsg::ke_msg_send(m);
    idx as u32
}

/// The lower MAC's answer to `add`.
pub unsafe fn add_cfm(sta: u32, tid: u32, status: u32) {
    let a = find(sta as usize, tid as usize);
    if a.is_null() || (*a).state != WAIT_ADD {
        return;
    }
    if status != 0 {
        (*a).state = FREE;
        sta_agreement(sta as usize, tid as usize).write(NONE as u8);
        log::event("ba_tx_refused", &[sta, tid, status]);
        return;
    }
    // The window starts after whatever went out meanwhile.
    (*a).fsn = (*a).next;
    (*a).first = 0;
    let slots = (&raw mut (*a).slots).cast::<u8>();
    let mut i = 0;
    while i < 256 {
        slots.add(i).write(SLOT_FREE);
        i += 1;
    }
    (*a).state = ACTIVE;
    log::event("ba_tx_on", &[sta, tid, (*a).fsn as u32, (*a).bufsz as u32]);
}

/// The end of an agreement (nothing is sent to the peer: that is the
/// host's). From here on its frames go out one by one; the lower MAC is told
/// and the agreement is free again when it has confirmed. Returns the index,
/// `NONE` without an agreement.
pub unsafe fn del(sta: u32, tid: u32) -> u32 {
    let a = find(sta as usize, tid as usize);
    if a.is_null() {
        return NONE;
    }
    if (*a).state != WAIT_DEL {
        (*a).state = WAIT_DEL;
        let m = vendor::ke_msg_alloc(vendor::MM_BA_DEL_REQ, vendor::TASK_MM, proto::TASK, 3);
        m.add(1).write(sta as u8);
        m.add(2).write(tid as u8);
        crate::hostmsg::ke_msg_send(m);
    }
    sta_agreement(sta as usize, tid as usize).read() as u32
}

/// The lower MAC's answer to `del`.
pub unsafe fn del_cfm(sta: u32, tid: u32, status: u32) {
    let a = find(sta as usize, tid as usize);
    if a.is_null() || (*a).state != WAIT_DEL {
        return;
    }
    (*a).state = FREE;
    sta_agreement(sta as usize, tid as usize).write(NONE as u8);
    log::event("ba_tx_off", &[sta, tid, status]);
}

/// Every agreement of a station that is about to be removed.
pub unsafe fn del_all(sta: u32) {
    let mut tid = 0;
    while tid < TIDS as u32 {
        del(sta, tid);
        tid += 1;
    }
}

/// The host has reset the firmware: no station is left, and no agreement.
pub unsafe fn reset() {
    let mut idx = 0;
    while idx < AGREEMENTS {
        (*entry(idx)).state = FREE;
        idx += 1;
    }
}

// ---- frames (tx.rs) ---------------------------------------------------------

/// A frame of the host's with this sequence number is on its way to the
/// lower MAC, under the agreement or not.
pub unsafe fn note(sta: usize, tid: usize, sn: u16) {
    let a = find(sta, tid);
    if a.is_null() {
        return;
    }
    let next = sn.wrapping_add(1) & 0xfff;
    if next.wrapping_sub((*a).next) & 0x800 == 0 {
        (*a).next = next;
    }
}

/// Before a data frame goes to the lower MAC: if its station and TID have an
/// agreement and its sequence number is in the window, it goes out under the
/// agreement (the lower MAC may put it into an A-MPDU when the rate control
/// has aggregation on) and takes its slot.
pub unsafe fn check(desc: *mut u8) {
    let sta = rd8(desc, txdesc::STAID) as usize;
    let a = find_active(sta, rd8(desc, txdesc::TID) as usize);
    if a.is_null() {
        return;
    }
    let flags = rd16(desc, txdesc::FLAGS);
    wr16(desc, txdesc::SN_WIN, (*a).fsn);
    // sent again by the lower MAC, and not under the agreement the first time
    if flags & txdesc::FLAG_RETRY != 0 && flags & txdesc::FLAG_UNDER_BA == 0 {
        return;
    }
    let offset = rd16(desc, txdesc::SN).wrapping_sub((*a).fsn) & 0xfff;
    if offset >= (*a).bufsz {
        // From before the window (it was queued here while the agreement was
        // being made), or not of this agreement at all: by itself.
        wr16(desc, txdesc::FLAGS, flags & !txdesc::FLAG_UNDER_BA);
        wr32(desc, txdesc::UMAC_FLAGS, rd32(desc, txdesc::UMAC_FLAGS) & !txdesc::UMAC_AMPDU);
        return;
    }
    if crate::rate::aggregate(sta) {
        wr32(desc, txdesc::UMAC_FLAGS, rd32(desc, txdesc::UMAC_FLAGS) | txdesc::UMAC_AMPDU);
    }
    wr16(desc, txdesc::FLAGS, flags | txdesc::FLAG_UNDER_BA);
    slot(a, offset).write(SLOT_SENT);
    if flags & txdesc::FLAG_RETRY == 0 {
        // until when it may be sent again
        let lifetime = rd16(vendor::ME_ENV as *mut u8, vendor::me_env::TX_LIFETIME);
        wr16(desc, txdesc::EXPIRY, lifetime.wrapping_add(now_ms()));
    }
}

/// The lower MAC is done with a frame of a QoS TID. `hw` is the frame's
/// confirmation, `success` whether it was acknowledged, `flushing` whether
/// the lower MAC is emptying its queues. A frame under an agreement that
/// went out in an A-MPDU and was not acknowledged is asked for again while
/// it has time left; otherwise its slot is done with and the window moves.
/// Returns the credits for the host: the slots that came free (1 for a frame
/// outside an agreement). At most 255, for the confirmation has a byte for
/// them (a window of 256 can move by all of it at once); what is over goes
/// with the agreement's next confirm.
pub unsafe fn cfm(desc: *mut u8, hw: *mut u8, success: bool, flushing: bool) -> u32 {
    if rd16(desc, txdesc::FLAGS) & txdesc::FLAG_UNDER_BA == 0 {
        return 1;
    }
    let a = find_active(rd8(desc, txdesc::STAID) as usize, rd8(desc, txdesc::TID) as usize);
    if a.is_null() {
        return 1;
    }
    if rd32(desc, txdesc::UMAC_FLAGS) & txdesc::UMAC_AMPDU != 0 && !success && !flushing {
        let left = rd16(desc, txdesc::EXPIRY).wrapping_sub(now_ms()) as i16;
        if left >= 0 {
            let status = rd32(hw, txdesc::cfm::STATUS);
            wr32(hw, txdesc::cfm::STATUS, status | txdesc::cfm::ST_RETRY_REQUIRED);
            return 0;
        }
    }
    let offset = rd16(desc, txdesc::SN).wrapping_sub((*a).fsn) & 0xfff;
    if offset < (*a).bufsz {
        let s = slot(a, offset);
        if s.read() == SLOT_SENT {
            s.write(SLOT_DONE);
        }
    }
    let mut freed = 0;
    loop {
        let s = slot(a, 0);
        if s.read() != SLOT_DONE {
            break;
        }
        s.write(SLOT_FREE);
        (*a).fsn = (*a).fsn.wrapping_add(1) & 0xfff;
        (*a).first = (*a).first.wrapping_add(1);
        freed += 1;
    }
    let credits = freed + (*a).owed as u32;
    let given = if credits > 255 { 255 } else { credits };
    (*a).owed = (credits - given) as u16;
    given
}

// ---- for the TX scheduler and the lower MAC -----------------------------------

/// The TX scheduler, before it hands the lower MAC the next new frame of a station and TID,
/// whose sequence number is `sn`: may it go now? Not when the window has no room for it.
///
/// The host's frames come in order. So a number in front of `sn` that was never handed on
/// is that of a frame that was given up here (`tx::discard_with`: a client slept too long, a
/// key went), and the window does not wait for it. (At first it did, for ever: the
/// station got nothing any more.)
pub unsafe fn may_go(sta: usize, tid: usize, sn: u16) -> bool {
    let a = find_active(sta, tid);
    if a.is_null() {
        return true;
    }
    let mut ahead = sn.wrapping_sub((*a).fsn) & 0xfff;
    if ahead & 0x800 != 0 {
        // from before the window: it goes by itself (`check`)
        return true;
    }
    while ahead != 0 && slot(a, 0).read() != SLOT_SENT {
        slot(a, 0).write(SLOT_FREE);
        (*a).fsn = (*a).fsn.wrapping_add(1) & 0xfff;
        (*a).first = (*a).first.wrapping_add(1);
        ahead -= 1;
    }
    ahead < (*a).bufsz
}

/// The lower MAC's confirm path: is this time (`now_ms` units) past? It was
/// a helper in the vendor's Block Ack manager.
pub unsafe extern "C" fn time_past(t: u32) -> u32 {
    (t.wrapping_sub(reg_rd(vendor::REG_TIME) >> 10) >> 15) & 1
}
