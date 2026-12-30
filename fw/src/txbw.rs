// SPDX-License-Identifier: MIT
//! The bandwidth drop: IRQ 3, the vendor's `txl_prot_trigger`, with
//! `txl_agg_bw_drop_handle`, `txl_agg_reconfig_ampdu` and
//! `txl_agg_change_to_singleton`.
//!
//! When the hardware finds the secondary channel busy at the start of an
//! A-MPDU that is wider than 20 MHz, it sends the A-MPDU narrower, up to the
//! split point the builder kept for that width (`txagg`), and says so with
//! a bit of its access category in IRQ 3. The A-MPDU then ends at the split
//! point; the frames behind it become an A-MPDU of their own (a second
//! descriptor, its lengths and split points computed again, behind the
//! first in the queue's list of A-MPDUs that wait for a Block Ack), or
//! frames by themselves when one is left, no descriptor is free or they do
//! not fit; and that is chained between the A-MPDU and the exchange that
//! followed it. IRQ 3 also carries the HE protocol trigger (bit 4), which
//! goes to `hetb`.
//!
//! Left out: the BAR mode (as in `txagg`); the HT Control strip of
//! `txl_agg_change_to_singleton`, which reads the frame control through the
//! THD's data pointer, 0 for our frames (the boot ROM's first word: as in
//! `txctl::config_post`). The vendor's asserts here (no frame, the
//! head not an A-MPDU's first, a split point that is the last frame or
//! none) reset the MAC as its recoverable assert does, and are counted; an
//! A-MPDU too long for its widest width (the vendor's `ASSERT_ERR("0")`,
//! which would stop the chip) is counted and goes on.

use crate::mem::{rd16, rd32, rd8, reg_rd, reg_wr, wr16, wr32, wr8};
use crate::vendor::{self, txdesc};
use crate::{hetb, log, txagg, txctl};

/// The MAC hardware's TX/RX interrupt status and its acknowledgement; the
/// bits IRQ 3 keeps: the protocol triggers (0-3), the HE protocol trigger
/// (4), a bandwidth drop of access category 0-3 (20-23); with bit 4, bit 12
/// (the HE trigger-based TX was cancelled) is taken here too.
const REG_INT_STATUS: usize = 0x4032_8078;
const REG_INT_ACK: usize = 0x4032_807c;
const INT_KEPT: u32 = 0x00f0_001f;
const INT_HE_PROT: u32 = 0x10;
const INT_HE_CANCEL: u32 = 0x1000;
const INT_BW_DROP: u32 = 0x00f0_0000;
const INT_BW_SHIFT: u32 = 20;
/// The width the hardware dropped to (low byte: an index of the split
/// points, 0 = 20 MHz).
const REG_BW_WIDTH: usize = 0x4032_8330;

/// The queues' state (`txctl`): the last exchange's A-MPDU header and its
/// flag, the frames with the hardware, the A-MPDUs waiting for their Block
/// Ack, the exchanges with the hardware; the free A-MPDU descriptors.
const TXLIST: usize = 0x0018_91f8;
const TXLIST_SIZE: usize = 0x54;
const TL_LAST_AGG_THD: usize = 0x04;
const TL_LAST_IS_AGG: usize = 0x08;
const TL_TRANSMITTING: usize = 0x0c;
const TL_AGGREGATES: usize = 0x1c;
const TL_PPDU_CNT: usize = 0x50;
const FREE_LISTS: usize = 0x0018_9444;
/// The build state `txagg::constraints` fills (as `TXLIST + 0x2c`): the
/// length limit for each width, the widest width.
const B_MAX_LEN: usize = 0x0c;
const B_BW: usize = 0x22;
const B_SIZE_WORDS: usize = 9;

/// An A-MPDU's descriptor (0x168 bytes; `txagg`): status (bit 0 closed;
/// 0x400 [I: "reuse me", nothing sets it]), TID, a sum over its frames of
/// their u16 at `txdesc + 0x50` [I], its header's THD (+0x10; next exchange
/// +0x14, next MPDU +0x18, length +0x28, policy +0x34, the split points'
/// lengths +0x38.., status +0x4c, medium time +0x50), its first and last
/// frame, the frames at the split points, its free list, its own copy of
/// the policy table.
mod agg {
    pub const SIZE: usize = 0x168;
    pub const STATUS: usize = 0x08;
    pub const STATUS_CLOSED: u16 = 0x1;
    pub const STATUS_REUSE: u16 = 0x400;
    pub const STATUS_RECONFIGURED: u16 = 0x3;
    pub const SUM: usize = 0x0a;
    pub const TID: usize = 0x0d;
    pub const HDR: usize = 0x10;
    pub const HDR_NEXT_EXCHANGE: usize = 0x14;
    pub const HDR_NEXT_MPDU: usize = 0x18;
    pub const HDR_LEN: usize = 0x28;
    pub const HDR_POLICY: usize = 0x34;
    pub const HDR_OPT_LEN: usize = 0x38;
    pub const HDR_STATUS: usize = 0x4c;
    pub const HDR_MEDIUM_TIME: usize = 0x50;
    pub const POLICY_COPY: usize = 0x110;
    pub const POLICY_COPY_WORDS: usize = 13;
    pub const FIRST: usize = 0x10c;
    pub const LAST: usize = 0x144;
    pub const SPLIT_FRAMES: usize = 0x148;
    pub const SPLITS: u32 = 3;
    pub const FREE_LIST: usize = 0x154;
}

/// In a frame's hardware part: the A-MPDU size, its THD (+0x0c) with the
/// next exchange, the next MPDU, the frame's length, the PHY info, the
/// policy, MAC words 1 and 2, the hardware's status.
const HW_AMPDU_SIZE: usize = 0x01;
const HW_THD: usize = 0x0c;
const HW_NEXT_MPDU: usize = 0x14;
const HW_FRAME_LEN: usize = 0x24;
const HW_PHY_INFO: usize = 0x2c;
const HW_POLICY: usize = 0x30;
const HW_MAC1: usize = 0x40;
const HW_MAC2: usize = 0x44;
const HW_STATUS: usize = 0x48;
const ST_DONE: u32 = 0x8000_0000;
/// In a THD: the next exchange, MAC word 2.
const THD_NEXT_EXCHANGE: usize = 0x04;
const THD_MAC2: usize = 0x38;
/// `MAC2` of a frame by itself, and the bits an A-MPDU's position takes.
const MAC2_INT: u32 = 0x100;
const MAC2_POS_FIRST: u32 = 0x28_0000;
const MAC2_POS_MASK: u32 = 0xffc7_ffff;
/// `UMAC_FLAGS`: the positions (bits 19-20, with "may be aggregated"), the
/// blank delimiters before a frame (bits 9-18).
const UMAC_MIDDLE: u32 = 0x30_0000;
const UMAC_POS_CLEAR: u32 = 0xffe7_ffff;
const DELIMS_SHIFT: u32 = 9;
const DELIMS_MASK: u32 = 0x7_ffff;
/// In a frame's buffer: its copy of the policy table (16 words), its MAC
/// and PHY control words.
const BUF_TABLE: usize = 0x2c;
const BUF_TABLE_WORDS: usize = 16;
const BUF_MAC_INFO: usize = 0x60;
const BUF_PHY_INFO: usize = 0x64;
/// `txdesc + 0x50`, a u16 summed into the A-MPDU's descriptor [I].
const TXDESC_SUMMED: usize = 0x50;
/// `LMAC_STATUS_HI`: the frame went out by itself after an A-MPDU of one
/// closed, and was prepared (bits 1, 2).
const LMAC_ALONE_PREPARED: u16 = 0x6;

/// The kernel event of a reset of the MAC.
const EVT_RESET: u32 = 0x8000_0000;

/// For the host to read out of the chip (`tools/exp-smac.sh txbw`).
#[repr(C)]
struct Seen {
    /// IRQ 3 interrupts; HE protocol triggers; bandwidth drops of access
    /// categories 0-3, and found by the idle wait's poll; drops to each width
    /// (20, 40, 80 MHz).
    irqs: u32,
    he_prot: u32,
    drops: [u32; 4],
    polled: u32,
    widths: [u32; 3],
    /// The head was a frame by itself not yet done (nothing to do); no
    /// A-MPDU on the list.
    single_ahead: u32,
    no_ampdu: u32,
    /// What was behind the split point: one frame, now by itself; a new
    /// A-MPDU (a second descriptor, or the same one); frames by themselves
    /// for want of a descriptor or because they did not fit; their frames;
    /// the A-MPDU was not closed yet (nothing done); the rest began an
    /// A-MPDU already.
    one_left: u32,
    new_ampdu: u32,
    reused: u32,
    no_desc: u32,
    no_fit: u32,
    singles: u32,
    not_closed: u32,
    already_first: u32,
    /// Asserts: no frame at all, the head not an A-MPDU's first, a width
    /// with no split point, the split point the last frame, nothing behind
    /// it; an A-MPDU too long for its widest width (goes on).
    no_frame: u32,
    not_first: u32,
    bad_width: u32,
    split_last: u32,
    no_rest: u32,
    too_long: u32,
}

#[used]
static mut SEEN: Seen = Seen {
    irqs: 0,
    he_prot: 0,
    drops: [0; 4],
    polled: 0,
    widths: [0; 3],
    single_ahead: 0,
    no_ampdu: 0,
    one_left: 0,
    new_ampdu: 0,
    reused: 0,
    no_desc: 0,
    no_fit: 0,
    singles: 0,
    not_closed: 0,
    already_first: 0,
    no_frame: 0,
    not_first: 0,
    bad_width: 0,
    split_last: 0,
    no_rest: 0,
    too_long: 0,
};

macro_rules! count {
    ($field:ident) => {
        let s = &raw mut SEEN;
        (*s).$field = (*s).$field.wrapping_add(1);
    };
    ($field:ident[$i:expr]) => {
        let s = &raw mut SEEN;
        (*s).$field[$i] = (*s).$field[$i].wrapping_add(1);
    };
}

unsafe fn txlist(q: u32) -> *mut u8 {
    (TXLIST + q as usize * TXLIST_SIZE) as *mut u8
}

unsafe fn hw_of(desc: *mut u8) -> *mut u8 {
    rd32(desc, txdesc::HW_DESC) as *mut u8
}

unsafe fn next_of(desc: *mut u8) -> *mut u8 {
    rd32(desc, 0) as *mut u8
}

/// The vendor's recoverable assert: the MAC is reset.
unsafe fn reset(what: &str, a: u32, b: u32) {
    log::event(what, &[a, b]);
    vendor::ke_evt_set(EVT_RESET);
}

/// The queue of a TID (the vendor's table).
unsafe fn queue_of(tid: u8) -> u32 {
    vendor::TID_TO_AC[tid as usize] as u32
}

/// `txl_prot_trigger`, the handler of IRQ 3.
pub unsafe extern "C" fn prot_trigger() {
    count!(irqs);
    let st = reg_rd(REG_INT_STATUS);
    let mut ack = st & INT_KEPT;
    if st & INT_HE_PROT != 0 {
        count!(he_prot);
        if st & INT_HE_CANCEL != 0 {
            hetb::cancelled_early();
            ack |= INT_HE_CANCEL;
        }
        hetb::due();
    }
    if ack & INT_BW_DROP != 0 {
        let ac = 31 - (ack & INT_BW_DROP).leading_zeros() - INT_BW_SHIFT;
        count!(drops[ac as usize]);
        drop_handle(ac);
    }
    reg_wr(REG_INT_ACK, ack);
}

/// The same for the bandwidth drop alone, polled while the MAC is made idle
/// with interrupts masked (`mm_force_idle_req`).
pub unsafe extern "C" fn drop_polled() {
    let st = reg_rd(REG_INT_STATUS) & INT_BW_DROP;
    if st == 0 {
        reg_wr(REG_INT_ACK, 0);
        return;
    }
    count!(polled);
    drop_handle(31 - st.leading_zeros() - INT_BW_SHIFT);
    reg_wr(REG_INT_ACK, st);
}

/// `txl_agg_bw_drop_handle`: the A-MPDU at the head of queue `q` went out
/// narrower and ends at the split point of that width; what was behind it is
/// chained after it.
unsafe fn drop_handle(q: u32) {
    let tl = txlist(q);
    let mut desc = rd32(tl, TL_TRANSMITTING) as *mut u8;
    if desc.is_null() {
        count!(no_frame);
        reset("txbw_no_frame", q, 0);
        return;
    }
    // past the frames by themselves the hardware is done with
    while rd32(desc, txdesc::UMAC_FLAGS) & txdesc::UMAC_AMPDU == 0 {
        if rd32(hw_of(desc), HW_STATUS) & ST_DONE == 0 {
            count!(single_ahead);
            return;
        }
        desc = next_of(desc);
        if desc.is_null() {
            count!(no_ampdu);
            return;
        }
    }
    if rd32(desc, txdesc::UMAC_FLAGS) & txdesc::UMAC_WHICH != txdesc::UMAC_FIRST {
        count!(not_first);
        reset("txbw_not_first", q, rd32(desc, txdesc::UMAC_FLAGS));
        return;
    }
    let a = rd32(desc, txdesc::LMAC_AGG_DESC) as *mut u8;
    let width = reg_rd(REG_BW_WIDTH) & 0xff;
    let last = if width < agg::SPLITS {
        rd32(a, agg::SPLIT_FRAMES + 4 * width as usize) as *mut u8
    } else {
        core::ptr::null_mut()
    };
    if last.is_null() {
        count!(bad_width);
        reset("txbw_bad_width", q, width);
        return;
    }
    count!(widths[width as usize]);
    let u = rd32(last, txdesc::UMAC_FLAGS);
    if u & txdesc::UMAC_WHICH == txdesc::UMAC_WHICH {
        count!(split_last);
        reset("txbw_split_last", q, u);
        return;
    }
    // the split point's frame is the A-MPDU's last now
    let hw_last = hw_of(last);
    wr32(last, txdesc::UMAC_FLAGS, u | txdesc::UMAC_WHICH);
    wr32(hw_last, HW_MAC2, u & UMAC_POS_CLEAR | txdesc::UMAC_WHICH | MAC2_INT);
    wr32(hw_last, HW_NEXT_MPDU, 0);
    let followed = rd32(a, agg::HDR_NEXT_EXCHANGE);
    let rest = next_of(last);
    if rest.is_null() {
        count!(no_rest);
        reset("txbw_no_rest", q, last as u32);
        return;
    }
    let mut rest_last: *mut u8 = core::ptr::null_mut();
    let rest_first = reconfig(rest, &mut rest_last);
    if rest_first.is_null() {
        return;
    }
    // the A-MPDU, then the rest, then what followed it
    wr32(a, agg::HDR_NEXT_EXCHANGE, rest_first as u32);
    if rd32(rest_last, THD_MAC2) & txdesc::UMAC_AMPDU != 0 {
        wr32(rest_first, THD_NEXT_EXCHANGE, followed);
    } else {
        wr32(rest_last, THD_NEXT_EXCHANGE, followed);
    }
    if followed != 0 {
        return;
    }
    // the rest is the queue's last exchange now (its last THD is the one
    // the queue had as last)
    if rd32(rest_first, THD_MAC2) & txdesc::UMAC_AMPDU == 0 {
        wr32(tl, TL_LAST_AGG_THD, 0);
        wr32(tl, TL_LAST_IS_AGG, 0);
    } else {
        wr32(tl, TL_LAST_AGG_THD, rest_first as u32);
        wr32(tl, TL_LAST_IS_AGG, 1);
    }
}

/// The length a frame takes in an A-MPDU: its delimiters, itself on a word
/// boundary and its own delimiter.
unsafe fn subframe(desc: *mut u8) -> u32 {
    let u = rd32(desc, txdesc::UMAC_FLAGS);
    let len = rd32(hw_of(desc), HW_FRAME_LEN);
    ((len + 3) & !3) + ((u & DELIMS_MASK) >> DELIMS_SHIFT) * 4 + 4 & 0xffff
}

/// `txl_agg_reconfig_ampdu`: the frames from `desc` to its A-MPDU's last
/// become an exchange of their own; returns its first THD (null when the
/// A-MPDU was not closed yet) and its last in `last`.
unsafe fn reconfig(desc: *mut u8, last: &mut *mut u8) -> *mut u8 {
    let a = rd32(desc, txdesc::LMAC_AGG_DESC) as *mut u8;
    let status = rd16(a, agg::STATUS);
    let ac = queue_of(rd8(a, agg::TID));
    if status & agg::STATUS_CLOSED == 0 {
        count!(not_closed);
        return core::ptr::null_mut();
    }
    let pos = rd32(desc, txdesc::UMAC_FLAGS) & txdesc::UMAC_WHICH;
    if pos == txdesc::UMAC_WHICH {
        // one frame left: it goes by itself
        count!(one_left);
        let tl = txlist(ac);
        wr8(tl, TL_PPDU_CNT, rd8(tl, TL_PPDU_CNT).wrapping_add(1));
        let t = change_to_singleton(desc);
        *last = t;
        if rd16(a, agg::STATUS) & agg::STATUS_REUSE != 0 {
            vendor::co_list_push_back(rd32(a, agg::FREE_LIST) as *mut u8, a);
        }
        return t;
    }
    let n = if pos == UMAC_MIDDLE {
        match new_ampdu(desc, a, status, ac) {
            Some(n) => n,
            None => return singles(desc, ac, last),
        }
    } else {
        count!(already_first);
        a
    };
    wr16(n, agg::STATUS, agg::STATUS_RECONFIGURED);
    *last = hw_of(rd32(n, agg::LAST) as *mut u8).add(HW_THD);
    n.add(agg::HDR)
}

/// Two or more frames from the middle of an A-MPDU: a descriptor of their
/// own (`None`: frames by themselves).
unsafe fn new_ampdu(desc: *mut u8, a: *mut u8, status: u16, ac: u32) -> Option<*mut u8> {
    wr16(a, agg::STATUS, status & !agg::STATUS_REUSE);
    let reuse = status & agg::STATUS_REUSE != 0;
    let (n, q2) = if reuse {
        count!(reused);
        (a, ac)
    } else {
        let n = vendor::co_list_pop_front((FREE_LISTS + 8 * ac as usize) as *mut u8);
        if n.is_null() {
            count!(no_desc);
            return None;
        }
        let mut i = 0;
        while i < agg::SIZE {
            wr32(n, i, rd32(a, i));
            i += 4;
        }
        (n, queue_of(rd8(n, agg::TID)))
    };
    let mut b = [0u32; B_SIZE_WORDS];
    let bp = b.as_mut_ptr() as *mut u8;
    txagg::constraints(n, q2, bp);
    let hw0 = hw_of(desc);
    wr32(desc, txdesc::LMAC_AGG_DESC, n as u32);
    wr32(n, agg::FIRST, desc as u32);
    wr32(n, agg::HDR_OPT_LEN, 0);
    wr32(n, agg::HDR_OPT_LEN + 4, 0);
    wr32(n, agg::HDR_OPT_LEN + 8, 0);
    wr16(n, agg::SUM, rd16(desc, TXDESC_SUMMED));
    // the lengths and split points again (`txl_agg_recompute_lengths`)
    let mut before = subframe(desc);
    let mut total;
    let mut bw_idx: usize = 0;
    let mut cnt: u8 = 1;
    let mut prev = desc;
    let mut cur = next_of(desc);
    loop {
        total = subframe(cur) + before;
        if rd32(bp, B_MAX_LEN + 4 * bw_idx) < total {
            if bw_idx < rd8(bp, B_BW) as usize {
                if cnt == 1 || rd32(bp, B_MAX_LEN + 4 * (bw_idx + 1)) < total {
                    count!(no_fit);
                    if reuse {
                        vendor::co_list_extract(txlist(ac).add(TL_AGGREGATES), n);
                    }
                    vendor::co_list_push_back(rd32(n, agg::FREE_LIST) as *mut u8, n);
                    return None;
                }
                wr32(n, agg::SPLIT_FRAMES + 4 * bw_idx, prev as u32);
                wr32(n, agg::HDR_OPT_LEN + 4 * bw_idx, before);
                bw_idx += 1;
            } else {
                count!(too_long);
                log::event("txbw_too_long", &[total, bw_idx as u32]);
            }
        }
        cnt = cnt.wrapping_add(1);
        wr16(n, agg::SUM, rd16(n, agg::SUM).wrapping_add(rd16(cur, TXDESC_SUMMED)));
        wr32(cur, txdesc::LMAC_AGG_DESC, n as u32);
        if rd32(cur, txdesc::UMAC_FLAGS) & txdesc::UMAC_WHICH == txdesc::UMAC_WHICH {
            break;
        }
        prev = cur;
        cur = next_of(cur);
        if cur.is_null() {
            // (the vendor's assert; the A-MPDU's last frame was not found)
            count!(no_rest);
            reset("txbw_no_last", ac, prev as u32);
            break;
        }
        before = total;
    }
    let hw_last = hw_of(if cur.is_null() { prev } else { cur });
    wr32(n, agg::HDR_LEN, total);
    wr8(hw_last, HW_AMPDU_SIZE, cnt);
    wr32(n, agg::LAST, if cur.is_null() { prev } else { cur } as u32);
    wr32(hw_last, HW_NEXT_MPDU, 0);
    let tl = txlist(ac);
    wr8(tl, TL_PPDU_CNT, rd8(tl, TL_PPDU_CNT).wrapping_add(1));
    if !reuse {
        count!(new_ampdu);
        vendor::co_list_insert_after(tl.add(TL_AGGREGATES), a, n);
    }
    // the policy table the A-MPDU went out with, into the new first frame's
    // buffer; the new header points at the descriptor's own copy
    let buffer = rd32(desc, txdesc::BUFFER) as *mut u8;
    if !buffer.is_null() {
        let mut i = 0;
        while i < agg::POLICY_COPY_WORDS {
            wr32(buffer, BUF_TABLE + 4 * i, rd32(a, agg::POLICY_COPY + 4 * i));
            i += 1;
        }
    }
    wr32(n, agg::HDR_NEXT_MPDU, hw0.add(HW_THD) as u32);
    wr32(n, agg::HDR_STATUS, 0);
    wr32(n, agg::HDR_MEDIUM_TIME, 0);
    wr32(n, agg::HDR_POLICY, n.add(agg::POLICY_COPY) as u32);
    wr32(desc, txdesc::UMAC_FLAGS, rd32(desc, txdesc::UMAC_FLAGS) & UMAC_POS_CLEAR | txdesc::UMAC_FIRST);
    wr32(hw0, HW_MAC2, rd32(hw0, HW_MAC2) & MAC2_POS_MASK | MAC2_POS_FIRST);
    Some(n)
}

/// Every frame from `desc` to its A-MPDU's last goes by itself, each
/// chained to the one before; returns the first THD, the last in `last`.
unsafe fn singles(mut desc: *mut u8, ac: u32, last: &mut *mut u8) -> *mut u8 {
    let tl = txlist(ac);
    let mut first: *mut u8 = core::ptr::null_mut();
    let mut prev: *mut u8 = core::ptr::null_mut();
    loop {
        let u = rd32(desc, txdesc::UMAC_FLAGS);
        count!(singles);
        wr8(tl, TL_PPDU_CNT, rd8(tl, TL_PPDU_CNT).wrapping_add(1));
        let t = change_to_singleton(desc);
        if !t.is_null() {
            if prev.is_null() {
                first = t;
            } else {
                wr32(prev, THD_NEXT_EXCHANGE, t as u32);
            }
            prev = t;
        }
        if u & txdesc::UMAC_WHICH == txdesc::UMAC_WHICH {
            break;
        }
        desc = next_of(desc);
        if desc.is_null() {
            count!(no_rest);
            reset("txbw_singles_no_last", ac, 0);
            break;
        }
    }
    *last = prev;
    first
}

/// `txl_agg_change_to_singleton`: a frame of an A-MPDU goes by itself, with a
/// fresh copy of its station's policy table (the trial layout for a trial
/// frame); returns its THD (null while it has no buffer: the control path
/// prepares it when the buffer comes).
unsafe fn change_to_singleton(desc: *mut u8) -> *mut u8 {
    let buffer = rd32(desc, txdesc::BUFFER) as *mut u8;
    let hw = hw_of(desc);
    wr32(desc, txdesc::UMAC_FLAGS, 0);
    wr32(desc, txdesc::LMAC_AGG_DESC, 0);
    wr32(hw, HW_NEXT_MPDU, 0);
    wr32(hw, HW_MAC2, MAC2_INT);
    if buffer.is_null() {
        return core::ptr::null_mut();
    }
    let table = rd32(desc, txdesc::BUF_CONTROL) as *mut u8;
    let mut i = 0;
    while i < BUF_TABLE_WORDS {
        wr32(buffer, BUF_TABLE + 4 * i, rd32(table, 4 * i));
        i += 1;
    }
    if rd16(desc, txdesc::FLAGS) & txdesc::FLAG_TRIAL != 0 {
        txctl::trial(desc, buffer, table);
    }
    wr8(hw, HW_AMPDU_SIZE, 1);
    txctl::protect_long_frame(desc);
    wr16(desc, txdesc::LMAC_STATUS_HI, rd16(desc, txdesc::LMAC_STATUS_HI) | LMAC_ALONE_PREPARED);
    wr32(hw, HW_PHY_INFO, rd32(buffer, BUF_PHY_INFO));
    wr32(hw, HW_POLICY, buffer.add(BUF_TABLE) as u32);
    wr32(hw, HW_MAC1, rd32(buffer, BUF_MAC_INFO));
    hw.add(HW_THD)
}
