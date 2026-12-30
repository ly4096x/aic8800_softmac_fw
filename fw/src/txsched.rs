// SPDX-License-Identifier: MIT
//! The TX scheduler: the handler of the kernel event that `fromhost` sets when frames from the host
//! wait on their interfaces' lists (the vendor's `replenish_send`).
//!
//! For every interface the lower MAC takes frames from: the management
//! frames go to the TX entry (`tx::push`) at once; then, an access category
//! at a time from the highest, the frames that came back to be sent again
//! and the new ones, as far as their station's Block Ack window has room. A
//! frame for a station that is gone is confirmed unsent; one for a station
//! that sleeps is put on that station's lists (an access point's business:
//! no station of ours sleeps).
//!
//! The lower MAC shares the lists with this (`vendor::hostif`): where it is done with a frame it looks whether the
//! frame's station was waiting for its window and, if so, sets this event
//! again; and it looks at the head of a list to tell whether more frames
//! are coming for what it is collecting.

use crate::mem::{rd16, rd32, rd8, vendor_critical};
use crate::vendor::{self, hostif, sta_info, txdesc, vif_info};
use crate::{ba, power, softmac, tx, txagg};

const ACS: usize = 5;
/// The access category management frames are pushed under.
const AC_MGMT: u32 = 3;
/// `hostdesc.flags`
const TXU_MGMT: u16 = 0x0008;
/// `vif_info::TYPE` of an access point.
const VIF_AP: u8 = 2;
/// The status a frame is confirmed with when its station is gone.
const STATUS_GONE: u32 = 0x8000_0000;

/// For the host to read out of the chip (`tools/exp-smac.sh txsched`).
#[repr(C)]
struct Seen {
    /// Runs of the scheduler; runs ended by the air time limit.
    runs: u32,
    limited: u32,
    /// Frames pushed: management, sent again, new.
    mgmt: u32,
    again: u32,
    new: u32,
    /// Times a station's window had no room; frames for a station that is
    /// gone; frames held for one that sleeps; frames that came back for
    /// one that sleeps and were not marked as sent again (the vendor's
    /// code lost those).
    window: u32,
    gone: u32,
    held: u32,
    lost: u32,
}

// (`used`: read as one block by the host)
#[used]
static mut SEEN: Seen =
    Seen { runs: 0, limited: 0, mgmt: 0, again: 0, new: 0, window: 0, gone: 0, held: 0, lost: 0 };

#[inline(always)]
unsafe fn byte(addr: usize) -> u8 {
    (addr as *const u8).read_volatile()
}

/// With the air time limit on: is this period's time used up?
unsafe fn limited() -> bool {
    if byte(hostif::TX_LIMIT_ON) == 0 {
        return false;
    }
    let used = rd32(hostif::TX_AIR_TIME as *mut u8, 0) / 1000;
    let limit = byte(hostif::TX_LIMIT) as u32 * 102 / 100;
    used >= limit || byte(hostif::TX_LIMIT_OPEN) == 0
}

/// A station's entry, or null for a number that is none (the vendor's code
/// read past the table for it). The table has an entry for each peer and,
/// behind those, one an interface for its group-addressed frames.
#[inline(always)]
unsafe fn station(sta: usize) -> *mut u8 {
    if sta < vendor::STA_MAX + vendor::VIF_MAX {
        (vendor::STA_INFO_TAB + sta * vendor::STA_INFO_SIZE) as *mut u8
    } else {
        core::ptr::null_mut()
    }
}

/// The kernel event.
pub unsafe extern "C" fn evt() {
    let seen = &raw mut SEEN;
    vendor::ke_evt_clear(hostif::EVT_TX_SCHED);
    (*seen).runs = (*seen).runs.wrapping_add(1);
    crate::txreset::poll_request();
    let mut vif = rd32(vendor::VIF_LIST as *mut u8, 0) as *mut u8;
    while !vif.is_null() {
        if limited() {
            (*seen).limited = (*seen).limited.wrapping_add(1);
            return;
        }
        // an interface that is not active yet still sends management frames
        if crate::txctl::tx_check(vif) != 0 || rd8(vif, vif_info::ACTIVE) == 0 {
            let mgmt = vif.add(hostif::VIF_TX_MGMT);
            while rd32(mgmt, 0) != 0 {
                let desc = vendor_critical(|| vendor::co_list_pop_front(mgmt));
                if crate::ap::keep_for_dtim(vif, desc) {
                    continue;
                }
                (*seen).mgmt = (*seen).mgmt.wrapping_add(1);
                power::sending();
                tx::push(desc, AC_MGMT);
            }
            if byte(hostif::TX_PAUSED) == 0 {
                let mut ac = ACS;
                while ac != 0 {
                    ac -= 1;
                    again(vif, ac);
                    new(vif, ac);
                    txagg::check(ac as u32);
                }
            }
        }
        vif = rd32(vif, 0) as *mut u8;
    }
}

/// The frames of an access category that came back to be sent again.
unsafe fn again(vif: *mut u8, ac: usize) {
    let seen = &raw mut SEEN;
    let list = vif.add(hostif::VIF_TX_AGAIN + ac * 8);
    while rd32(list, 0) != 0 {
        let desc = vendor::co_list_pop_front(list);
        let flags = rd16(desc, txdesc::FLAGS);
        let sta = station(rd8(desc, txdesc::STAID) as usize);
        let valid = !sta.is_null() && rd8(sta, sta_info::VALID) != 0;
        if !valid && flags & TXU_MGMT == 0 {
            (*seen).gone = (*seen).gone.wrapping_add(1);
            tx::discard_with(desc, ac as u32, STATUS_GONE);
        } else if !sta.is_null() && flags & TXU_MGMT == 0 && !crate::ap::worth_sending(vif, rd8(desc, txdesc::STAID) as usize) {
            tx::discard_with(desc, ac as u32, STATUS_GONE);
        } else if sta.is_null() || rd8(sta, hostif::STA_PS) != 1 {
            (*seen).again = (*seen).again.wrapping_add(1);
            power::sending();
            tx::push(desc, ac as u32);
        } else if flags & txdesc::FLAG_RETRY != 0 {
            (*seen).held = (*seen).held.wrapping_add(1);
            crate::ap::hold(sta, hostif::STA_HELD_AGAIN, desc, ac);
        } else {
            // (the vendor's code took the frame off the list and did
            // nothing with it; the lower MAC marks what it hands back)
            (*seen).lost = (*seen).lost.wrapping_add(1);
            tx::discard_with(desc, ac as u32, STATUS_GONE);
        }
    }
}

/// The new frames of an access category, as far as they may go. A station whose window has
/// no room keeps its frames on the list; those of an access point's other clients pass them
/// by.
unsafe fn new(vif: *mut u8, ac: usize) {
    let seen = &raw mut SEEN;
    let list = vif.add(hostif::VIF_TX_LISTS + ac * 8);
    let clients = rd8(vif, vif_info::TYPE) == VIF_AP;
    // whose window is shut, a bit each; the last frame that stays
    let mut shut = 0u32;
    let mut before: *mut u8 = core::ptr::null_mut();
    loop {
        let desc = rd32(if before.is_null() { list } else { before }, 0) as *mut u8;
        if desc.is_null() {
            return;
        }
        let idx = rd8(desc, txdesc::STAID) as usize;
        if idx < 32 && shut & 1 << idx != 0 {
            before = desc;
            continue;
        }
        let sta = station(idx);
        let take = || vendor_critical(|| crate::list::unlink(list, before, desc));
        if sta.is_null() || rd8(sta, sta_info::VALID) == 0 {
            take();
            (*seen).gone = (*seen).gone.wrapping_add(1);
            tx::discard_with(desc, ac as u32, STATUS_GONE);
        } else if rd8(sta, hostif::STA_PS) == 1 && !crate::ap::though_asleep(desc) {
            take();
            (*seen).held = (*seen).held.wrapping_add(1);
            crate::ap::hold(sta, hostif::STA_HELD, desc, ac);
        } else if !crate::ap::worth_sending(vif, idx) {
            take();
            tx::discard_with(desc, ac as u32, STATUS_GONE);
        } else if !may_go(desc, idx) {
            // the confirm that moves the window has the list looked at again
            let waiting = (hostif::BA_WAITING + (idx >> 5) * 4) as *mut u32;
            waiting.write_volatile(waiting.read_volatile() | 1 << (idx & 31));
            (*seen).window = (*seen).window.wrapping_add(1);
            if !clients || idx >= 32 {
                return;
            }
            shut |= 1 << idx;
            before = desc;
        } else {
            take();
            (*seen).new = (*seen).new.wrapping_add(1);
            power::sending();
            tx::push(desc, ac as u32);
        }
    }
}

/// Has the frame's Block Ack window room for it, if it has one?
unsafe fn may_go(desc: *mut u8, sta: usize) -> bool {
    let tid = rd8(desc, txdesc::TID) as usize;
    tid >= 8 || !softmac::is_raw(desc) || ba::may_go(sta, tid, softmac::sequence_number(desc))
}

/// Are more frames for a station on their way on an interface's list? (The lower MAC asks
/// before it ends the A-MPDU it is putting together.)
pub unsafe fn more_for(vif: *mut u8, ac: usize, sta: u8) -> bool {
    let mut e = rd32(vif.add(hostif::VIF_TX_LISTS + ac * 8), 0) as *mut u8;
    if rd8(vif, vif_info::TYPE) != VIF_AP {
        return !e.is_null();
    }
    while !e.is_null() && rd8(e, txdesc::STAID) != sta {
        e = rd32(e, 0) as *mut u8;
    }
    !e.is_null()
}
