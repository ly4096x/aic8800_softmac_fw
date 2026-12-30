// SPDX-License-Identifier: MIT
//! The confirmation of transmitted frames, in thread mode: the vendor's
//! `txl_cfm_evt`, the handler of the kernel events 0x1000 << ac.
//!
//! The lower MAC's TX interrupt (`txirq`) puts every frame the
//! hardware is done with on the list of its queue (`CFM_LISTS`) and sets the
//! queue's event; an A-MPDU's members are put there without the event, which
//! comes when the A-MPDU is done (its descriptor's status 0x10), with or
//! without a Block Ack (0x40: one for this A-MPDU). Here each frame is
//! confirmed: the rate control is told (ours, `rate.rs`), the frame's fate
//! goes to the layer above (ours, `tx::cfm`: the Block Ack window), to the
//! host if it asked, and the frame's buffer and descriptor go back. A frame
//! the hardware gave up on, or one that `tx::cfm` wants again, goes back on
//! its interface's list of frames to send again, in sequence order.
//!
//! What the vendor's code did that this does not: for a station number of
//! 36 or more it went on with the previous frame's station; it looked at a
//! P2P interface's absence (no interface of ours is one); it ordered the
//! frames to send again by a comparison that only held within 63 and across
//! all stations and TIDs of the list (`again`).

use crate::mem::{rd16, rd32, rd32u, rd8, reg_rd, vendor_critical, wr16, wr32, wr8};
use crate::vendor::{self, hostif, policy, txdesc, vif_info};
use crate::txagg::release as txl_agg_release;
use crate::{ba, fromhost, hostmsg, pktmem, rate, tx};

/// The lists of frames the hardware is done with: one `co_list` (first,
/// last) a queue, 0-3 the access categories, 4 the beacon queue.
const CFM_LISTS: usize = 0x0018_940c;
const QUEUES: u32 = 5;
/// The event of queue `ac`.
pub const fn event(ac: u32) -> u32 {
    0x1000 << ac
}

/// `txl_cfm_push`: a frame the hardware is done with (or one confirmed unsent,
/// `tx::discard_with`) goes on its queue's list with its status; the queue's
/// event is set unless the frame is an A-MPDU's member, whose event comes when
/// the A-MPDU is done. Interrupts masked.
pub unsafe extern "C" fn queue(desc: *mut u8, status: u32, ac: u32) {
    if ac >= QUEUES {
        // (the vendor's code would write past the lists)
        crate::log::event("txcfm_bad_queue", &[ac, desc as u32]);
        vendor::ke_evt_set(0x8000_0000);
        return;
    }
    wr32(rd32(desc, txdesc::HW_DESC) as *mut u8, 4, status);
    vendor::co_list_push_back((CFM_LISTS + 8 * ac as usize) as *mut u8, desc);
    if rd32(desc, txdesc::UMAC_FLAGS) & txdesc::UMAC_AMPDU == 0 {
        vendor::ke_evt_set(event(ac));
    }
}

/// In the hardware part of a TX descriptor (`txdesc::HW_DESC`): the MAC
/// hardware's own status word (bit 23 acknowledged), the length of the frame
/// it sent, the frame's data (none for ours: their header is in the buffer)
/// and its first buffer descriptor, whose data pointer is at +8.
const HW_STATUS: usize = 0x48;
const HW_FRAME_LEN: usize = 0x24;
const HW_DATA: usize = 0x1c;
const HW_FIRST_PBD: usize = 0x18;
const PBD_DATA: usize = 0x08;
/// Cleared when a frame goes back to be sent again: the medium time used.
const HW_MEDIUM_TIME: usize = 0x4c;
/// The status bit the confirmation of an A-MPDU's member gets when a Block
/// Ack came (the hardware's "Block Ack received").
const ST_BA_RECEIVED: u32 = 0x0004_0000;

/// An A-MPDU's descriptor: its status (u8), the Block Ack's starting
/// sequence control and bitmap (a pointer to u16s; 0: everything
/// acknowledged).
const AGG_STATUS: usize = 0x08;
const AGG_DONE: u8 = 0x10;
const AGG_BA_VALID: u8 = 0x40;
const AGG_BITMAP: usize = 0xe0;

/// In a station's entry: frames failed and acknowledged, bytes sent (u32
/// each; read by the lower MAC's statistics [I]), and the EAPOL count the
/// lower MAC's push path looks at, with the length of the last EAPOL frame.
const STA_FAILED: usize = 0x2c0;
const STA_SENT: usize = 0x2c4;
const STA_BYTES: usize = 0x2c8;
const STA_EAPOL: usize = 0x29d;
const STA_EAPOL_LEN: usize = 0x29e;
/// Stations with an entry; the counters are kept for the first 32.
const STATIONS: usize = 36;
const ETHERTYPE_EAPOL: u16 = 0x8e88;

/// The host's confirmation: a packet of this type, `{status & 0xf, hostid
/// without its two top bits}`.
const HOST_CFM: u32 = 0x12;
/// `hostid` bit 31: the host asked for a confirmation (the push path copies
/// `hostid` to `HOSTID_COPY` then).
const HOSTID_COPY: usize = 0x54;

/// For the host to read out of the chip (`tools/exp-smac.sh txcfm`).
#[repr(C)]
struct Seen {
    /// Events handled; and those left early at an A-MPDU not yet done.
    runs: u32,
    early: u32,
    /// Frames by themselves: confirmed, acknowledged, sent again.
    single: u32,
    single_acked: u32,
    single_again: u32,
    /// Members of A-MPDUs: confirmed, acknowledged, sent again; A-MPDUs
    /// ended, without a Block Ack for them; their frames pushed again at
    /// once.
    members: u32,
    members_acked: u32,
    members_again: u32,
    ampdus: u32,
    ampdus_no_ba: u32,
    pushed_again: u32,
    /// Confirmations to the host; members without a buffer; an A-MPDU's
    /// last member without its first.
    to_host: u32,
    no_buffer: u32,
    no_first: u32,
}

#[used]
static mut SEEN: Seen = Seen {
    runs: 0,
    early: 0,
    single: 0,
    single_acked: 0,
    single_again: 0,
    members: 0,
    members_acked: 0,
    members_again: 0,
    ampdus: 0,
    ampdus_no_ba: 0,
    pushed_again: 0,
    to_host: 0,
    no_buffer: 0,
    no_first: 0,
};

macro_rules! count {
    ($field:ident) => {
        let s = &raw mut SEEN;
        (*s).$field = (*s).$field.wrapping_add(1);
    };
}

unsafe fn station(idx: usize) -> *mut u8 {
    if idx < STATIONS {
        (vendor::STA_INFO_TAB + idx * vendor::STA_INFO_SIZE) as *mut u8
    } else {
        core::ptr::null_mut()
    }
}

unsafe fn interface(idx: usize) -> *mut u8 {
    (vendor::VIF_INFO_TAB + idx * vendor::VIF_INFO_SIZE) as *mut u8
}

unsafe fn asleep(sta: *mut u8) -> bool {
    !sta.is_null() && rd8(sta, hostif::STA_PS) == 1
}

/// The station waited for its Block Ack window: a confirmation may have
/// moved it, the scheduler looks again.
unsafe fn window_waiter(idx: usize) {
    if idx >= STATIONS {
        return;
    }
    let word = (hostif::BA_WAITING + (idx >> 5) * 4) as *mut u32;
    let bit = 1 << (idx & 31);
    if word.read_volatile() & bit != 0 {
        word.write_volatile(word.read_volatile() & !bit);
        vendor::ke_evt_set(hostif::EVT_TX_SCHED);
    }
}

/// The packet count, and the host's TX descriptors' free list.
const PKT_COUNT: usize = 0x0018_93f0;
const DESC_FREE: usize = 0x0018_23a4;

/// `txl_desc_release`: a host frame's descriptor goes back: the packet count
/// down when the frame was counted (pushed, or confirmed unsent) or is a
/// retry, the frame off its queue's count of frames on their way, the
/// descriptor on its free list; a station that waited for its window has the
/// scheduler look again (the vendor's "block recovery").
pub unsafe extern "C" fn desc_release(ac: u32, desc: *mut u8) {
    vendor_critical(|| {
        if rd16(desc, txdesc::LMAC_STATUS_HI) & 1 != 0 || rd16(desc, txdesc::FLAGS) & txdesc::FLAG_RETRY != 0 {
            let count = PKT_COUNT as *mut u32;
            count.write_volatile(count.read_volatile().wrapping_sub(1));
        }
        vendor::co_list_push_back(DESC_FREE as *mut u8, desc);
        if ac < QUEUES {
            let pending = (hostif::TX_PENDING + ac as usize) as *mut u8;
            pending.write_volatile(pending.read_volatile().wrapping_sub(1));
        }
        if rd16(desc, txdesc::FLAGS) & txdesc::FLAG_MGMT == 0 {
            crate::stamgmt::frame_out(rd8(desc, txdesc::STAID) as usize);
        }
        window_waiter(rd8(desc, txdesc::STAID) as usize);
    });
}

/// A station's counters (the first 32): acknowledged or failed, and the
/// bytes of a frame that is neither a retry nor a management frame.
unsafe fn counters(desc: *mut u8, hw: *mut u8, acked: bool) {
    let idx = rd8(desc, txdesc::STAID) as usize;
    if idx >= vendor::STA_MAX {
        return;
    }
    let sta = station(idx);
    let at = if acked { STA_SENT } else { STA_FAILED };
    wr32(sta, at, rd32(sta, at).wrapping_add(1));
    crate::ap::answered(idx, acked);
    if rd16(desc, txdesc::FLAGS) & (txdesc::FLAG_RETRY | txdesc::FLAG_MGMT) == 0 {
        wr32(sta, STA_BYTES, rd32(sta, STA_BYTES).wrapping_add(rd32(hw, HW_FRAME_LEN)));
    }
}

/// The station's EAPOL count, which the lower MAC's push path reads (our
/// frames carry no ethertype in the descriptor, so it never counts: kept as
/// the vendor had it until the push path is ours).
unsafe fn eapol(desc: *mut u8, hw: *mut u8, sta: *mut u8) {
    if rd16(desc, txdesc::ETHERTYPE) != ETHERTYPE_EAPOL
        || sta.is_null()
        || rd32(hw, txdesc::cfm::STATUS) & 0xf != 9
        || rd8(sta, STA_EAPOL) >= 2
    {
        return;
    }
    let len = rd32(hw, HW_FRAME_LEN);
    if len != rd16(sta, STA_EAPOL_LEN) as u32 {
        wr8(sta, STA_EAPOL, rd8(sta, STA_EAPOL) + 1);
        wr16(sta, STA_EAPOL_LEN, len as u16);
    }
}

/// An acknowledged frame with an HE Operating Mode control (an HT Control
/// field of the HE variant, control ID 1): the peer has taken the new mode,
/// and the policy table's "HE station" flag goes (the vendor's reading;
/// ours send no such field).
unsafe fn om_sent(desc: *mut u8, hw: *mut u8, status: u32) {
    let table = rd32(desc, txdesc::BUF_CONTROL) as *mut u8;
    if table.is_null() || rd32(table, policy::FLAGS) & policy::F_HE_STA == 0 {
        return;
    }
    if status & txdesc::cfm::ST_SUCCESS == 0 {
        return;
    }
    let mut hdr = rd32(hw, HW_DATA) as *mut u8;
    if hdr.is_null() {
        let pbd = rd32(hw, HW_FIRST_PBD) as *mut u8;
        if pbd.is_null() {
            return;
        }
        hdr = rd32(pbd, PBD_DATA) as *mut u8;
    }
    let fc = rd16(hdr, 0);
    if fc & 0x8000 != 0 && fc & 0xc == 8 && rd32u(hdr, 26) & 0x3f == 7 {
        wr32(table, policy::FLAGS, rd32(table, policy::FLAGS) & !policy::F_HE_STA);
    }
}

/// The byte count of the station's TID goes down by the frame.
pub unsafe fn bytes_gone(desc: *mut u8) {
    let idx = rd8(desc, txdesc::STAID) as usize;
    let tid = rd8(desc, txdesc::TID) as usize;
    if idx < vendor::STA_MAX && tid < 9 {
        let at = (hostif::TX_BYTES + (idx * 9 + tid) * 4) as *mut u32;
        let len = rd16(desc, txdesc::PACKET_LEN) as u32;
        vendor_critical(|| at.write_volatile(at.read_volatile().wrapping_sub(len)));
    }
}

/// The host asked for the frame's confirmation.
pub unsafe fn to_host(desc: *mut u8, hw: *mut u8) {
    let hostid = rd32(desc, HOSTID_COPY);
    if hostid & 0x8000_0000 == 0 {
        return;
    }
    let packet = [rd32(hw, txdesc::cfm::STATUS) & 0xf, hostid & 0x3fff_ffff];
    hostmsg::packet(HOST_CFM, packet.as_ptr().cast(), 8);
    count!(to_host);
}

/// The frame goes back on its interface's list of frames to send again, as
/// it was before the lower MAC had it, and the scheduler looks.
///
/// Placed before the first frame of the same station and TID that does not
/// come before it (sequence numbers modulo 4096); frames of other stations
/// and TIDs are passed over. (The vendor's comparison put it before any
/// frame up to 63 numbers after it, of whatever station or TID.)
pub unsafe fn again(desc: *mut u8, hw: *mut u8, ac: u32) {
    wr32(desc, txdesc::LMAC_AGG_DESC, 0);
    wr32(hw, HW_STATUS, 0);
    wr32(hw, txdesc::cfm::STATUS, 0);
    wr16(desc, txdesc::LMAC_STATUS_HI, 0);
    wr32(hw, HW_MEDIUM_TIME, 0);
    wr16(desc, txdesc::FLAGS, rd16(desc, txdesc::FLAGS) | txdesc::FLAG_RETRY);
    wr32(desc, txdesc::BUF_CONTROL, 0);
    wr32(desc, txdesc::UMAC_FLAGS, 0);

    let vif = interface(rd8(desc, txdesc::VIF_IDX) as usize);
    let list = vif.add(hostif::VIF_TX_AGAIN + ac as usize * 8);
    let sta = rd8(desc, txdesc::STAID);
    let tid = rd8(desc, txdesc::TID);
    let sn = rd16(desc, txdesc::SN);
    let mut prev: *mut u8 = core::ptr::null_mut();
    let mut e = rd32(list, 0) as *mut u8;
    while !e.is_null() {
        if rd8(e, txdesc::STAID) == sta
            && rd8(e, txdesc::TID) == tid
            && rd16(e, txdesc::SN).wrapping_sub(sn) & 0xfff < 0x800
        {
            break;
        }
        prev = e;
        e = rd32(e, 0) as *mut u8;
    }
    wr32(desc, 0, e as u32);
    if prev.is_null() {
        wr32(list, 0, desc as u32);
    } else {
        wr32(prev, 0, desc as u32);
    }
    if e.is_null() {
        wr32(list, 4, desc as u32);
    }
}

/// After an A-MPDU some of whose frames went back to be sent again: they go
/// out again at once, before anything new (as the vendor's code had it).
unsafe fn push_again(sta: *mut u8, desc_vif: usize, ac: u32) {
    let vif = interface(desc_vif);
    if sta.is_null() || asleep(sta) || crate::txctl::tx_check(vif) == 0 {
        return;
    }
    let list = vif.add(hostif::VIF_TX_AGAIN + ac as usize * 8);
    let paused = hostif::TX_PAUSED as *const u8;
    while paused.read_volatile() == 0 {
        if rd32(list, 0) == 0 {
            break;
        }
        let desc = vendor::co_list_pop_front(list);
        count!(pushed_again);
        tx::push(desc, ac);
    }
}

/// Kernel events 0x1000 << ac: the frames of queue `ac` the hardware is done
/// with.
pub unsafe extern "C" fn evt(ac: u32) {
    if ac >= QUEUES {
        return;
    }
    vendor::ke_evt_clear(event(ac));
    count!(runs);
    let list = (CFM_LISTS + 8 * ac as usize) as *mut u8;

    // the A-MPDU being confirmed: its frames so far, those acknowledged,
    // its first frame; whether one of its frames went back
    let mut frames = 0u32;
    let mut acked = 0u32;
    let mut first: *mut u8 = core::ptr::null_mut();
    let mut went_back = false;

    loop {
        let desc = rd32(list, 0) as *mut u8;
        if desc.is_null() {
            return;
        }
        let hw = rd32(desc, txdesc::HW_DESC) as *mut u8;
        let agg = rd32(desc, txdesc::LMAC_AGG_DESC) as *mut u8;
        let idx = rd8(desc, txdesc::STAID) as usize;
        window_waiter(idx);
        let sta = station(idx);

        if agg.is_null() {
            single(list, desc, hw, sta, ac);
            continue;
        }

        // a member of an A-MPDU: only once the A-MPDU is done (the interrupt
        // sets the event again then)
        let agg_status = rd8(agg, AGG_STATUS);
        if agg_status & AGG_DONE == 0 {
            count!(early);
            return;
        }
        count!(members);
        frames += 1;
        let mut status = rd32(hw, txdesc::cfm::STATUS) & !txdesc::cfm::ST_SUCCESS;
        if agg_status & AGG_BA_VALID != 0 {
            status |= ST_BA_RECEIVED;
            if acknowledged(agg, rd16(desc, txdesc::SN)) {
                status |= txdesc::cfm::ST_SUCCESS;
                acked += 1;
                count!(members_acked);
            }
        }
        wr32(hw, txdesc::cfm::STATUS, status);
        counters(desc, hw, status & txdesc::cfm::ST_SUCCESS != 0);

        let again_wanted = tx::cfm(desc, 0);
        let which = rd32(desc, txdesc::UMAC_FLAGS) & txdesc::UMAC_WHICH;
        if which == txdesc::UMAC_FIRST {
            first = desc;
        }
        let last = which == txdesc::UMAC_WHICH;
        vendor_critical(|| {
            vendor::co_list_pop_front(list);
            if last {
                if first.is_null() {
                    count!(no_first);
                } else if !asleep(sta) || agg_status & AGG_BA_VALID != 0 {
                    rate::sent_ampdu(first, frames, acked, agg);
                }
                txl_agg_release(agg);
            }
        });
        if last {
            count!(ampdus);
            if agg_status & AGG_BA_VALID == 0 {
                count!(ampdus_no_ba);
            }
            frames = 0;
            acked = 0;
        }

        eapol(desc, hw, sta);
        om_sent(desc, hw, status);

        let vif_idx = rd8(desc, txdesc::VIF_IDX) as usize;
        if status & txdesc::cfm::ST_SUCCESS == 0
            && again_wanted != 0
            && rd8(interface(vif_idx), vif_info::ACTIVE) != 0
        {
            count!(members_again);
            again(desc, hw, ac);
            if !last {
                went_back = true;
                continue;
            }
            push_again(sta, vif_idx, ac);
        } else {
            bytes_gone(desc);
            to_host(desc, hw);
            if rd16(desc, txdesc::FLAGS) & txdesc::FLAG_RETRY != 0 {
                vendor::ke_evt_set(hostif::EVT_TX_SCHED);
            }
            let buffer = rd32(desc, txdesc::BUFFER) as *mut u8;
            if buffer.is_null() {
                count!(no_buffer);
            } else {
                pktmem::free(buffer);
                wr32(desc, txdesc::BUFFER, 0);
                let cfg = hostif::CFG as *mut u8;
                if reg_rd(FREE_COUNT) < rd16(cfg, hostif::CFG_DATA_BUFFERS) as u32 {
                    fromhost::replenish_one();
                }
            }
            desc_release(ac, desc);
            if !last {
                continue;
            }
            if went_back {
                push_again(sta, vif_idx, ac);
            }
        }
        // the A-MPDU's end
        vendor::ke_evt_set(hostif::EVT_TX_SCHED);
        went_back = false;
        first = core::ptr::null_mut();
    }
}

/// The controller's count of free buffers for data from the host.
const FREE_COUNT: usize = vendor::REG_SDIO + 0x154;

/// Was the member with sequence number `sn` acknowledged by the A-MPDU's
/// Block Ack? (No bitmap: all were.)
unsafe fn acknowledged(agg: *mut u8, sn: u16) -> bool {
    let p = rd32(agg, AGG_BITMAP) as *mut u8;
    if p.is_null() {
        return true;
    }
    let ssc = rd16(p, 0);
    let off = sn.wrapping_sub(ssc >> 4) as u32;
    let at = off & 0xfff;
    if at >= 0x7ff {
        return false;
    }
    let words = if ssc & 0xf == 4 { 16 } else { 4 };
    let word = (at >> 4) as usize;
    word < words && rd16(p, 2 + 2 * word) >> (off & 0xf) & 1 != 0
}

/// A frame by itself.
unsafe fn single(list: *mut u8, desc: *mut u8, hw: *mut u8, sta: *mut u8, ac: u32) {
    vendor_critical(|| vendor::co_list_pop_front(list));
    count!(single);
    let status = rd32(hw, txdesc::cfm::STATUS);
    let acked_hw = rd32(hw, HW_STATUS) & txdesc::cfm::ST_SUCCESS != 0;
    counters(desc, hw, acked_hw);
    if acked_hw {
        count!(single_acked);
    }
    let given_up = status & (txdesc::cfm::ST_SUCCESS | txdesc::cfm::ST_RETRY_LIMIT) == txdesc::cfm::ST_RETRY_LIMIT;
    // the rate control first: the layer above rewrites the status
    if !(asleep(sta) && given_up) {
        rate::sent(desc);
    }

    // given up: sent again by the lower MAC itself, unasked, while the
    // station sleeps or while its Block Ack agreement leaves the frame time
    let idx = rd8(desc, txdesc::STAID) as usize;
    let flags = rd16(desc, txdesc::FLAGS);
    let vif = interface(rd8(desc, txdesc::VIF_IDX) as usize);
    if idx < vendor::STA_MAX
        && flags & txdesc::FLAG_MGMT == 0
        && given_up
        && rd8(vif, vif_info::ACTIVE) != 0
        && (asleep(sta)
            || (flags & txdesc::FLAG_UNDER_BA != 0 && ba::time_past(rd16(desc, txdesc::EXPIRY) as u32) == 0))
    {
        count!(single_again);
        again(desc, hw, ac);
        vendor::ke_evt_set(hostif::EVT_TX_SCHED);
        return;
    }

    om_sent(desc, hw, status);
    if tx::cfm(desc, 0) != 0 {
        count!(single_again);
        again(desc, hw, ac);
        vendor::ke_evt_set(hostif::EVT_TX_SCHED);
        return;
    }
    eapol(desc, hw, sta);
    bytes_gone(desc);
    // the buffer, unless the frame was one that may be aggregated (its
    // buffer is the A-MPDU's then [I])
    let buffer = rd32(desc, txdesc::BUFFER) as *mut u8;
    if rd16(desc, txdesc::PACKET_LEN) != 0
        && !buffer.is_null()
        && rd32(desc, txdesc::UMAC_FLAGS) & txdesc::UMAC_AMPDU == 0
    {
        pktmem::free(buffer);
        wr32(desc, txdesc::BUFFER, 0);
    }
    to_host(desc, hw);
    if rd16(desc, txdesc::FLAGS) & txdesc::FLAG_RETRY != 0 {
        vendor::ke_evt_set(hostif::EVT_TX_SCHED);
    }
    desc_release(ac, desc);
}
