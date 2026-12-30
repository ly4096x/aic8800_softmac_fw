// SPDX-License-Identifier: MIT
//! The lower MAC's A-MPDU builder, its push side: frames pushed one by one
//! become A-MPDUs.
//!
//! A frame that may be aggregated (`UMAC_AMPDU`, an HT or better rate)
//! opens an A-MPDU, or joins the one being put together on its queue when
//! it is for the same station and TID, is not marked "first" in advance
//! (our trial mark) and fits: the length limit of the rate at the width the
//! A-MPDU is at (an A-MPDU wider than 20 MHz keeps a split point for a
//! bandwidth drop), and the count. What does not fit closes the A-MPDU; so
//! does `check` when nothing of the queue is with the hardware. A closed
//! A-MPDU of one frame goes out by itself; one of two or more is chained
//! behind its own header descriptor and waits on the queue's list for its
//! Block Ack.
//!
//! The TX interrupt (`txirq`) closes the A-MPDU being put together
//! when the queue's last exchange is done (`finish_after_exchange`). The BAR
//! mode (a BlockAckReq behind every A-MPDU, configuration
//! byte 1, which is 0 and which nothing writes) is not ported.

use crate::mem::{rd16, rd32, rd8, vendor_critical, wr16, wr32, wr8};
use crate::vendor::{self, txdesc};
use crate::airtime::Rate;
use crate::{log, txctl};

/// A queue's state (`txctl`'s `TXLIST`): the list of closed A-MPDUs that
/// wait for their Block Ack, and the A-MPDU being put together: its
/// descriptor, first and last frame, the length limit for each width, the
/// minimum MPDU start spacing (bytes), the blank delimiters of the last
/// frame, the count limit and count, the A-MPDU's width and the width its
/// length is at; then the exchanges with the hardware.
const TXLIST: usize = 0x0018_91f8;
const TXLIST_SIZE: usize = 0x54;
const TL_AGGREGATES: usize = 0x1c;
const TL_AGG: usize = 0x2c;
const TL_FIRST: usize = 0x30;
const TL_LAST: usize = 0x34;
const TL_MAX_LEN: usize = 0x38;
const TL_MMSS: usize = 0x48;
const TL_DELIMS: usize = 0x4a;
const TL_MAX_CNT: usize = 0x4c;
const TL_CNT: usize = 0x4d;
const TL_BW: usize = 0x4e;
const TL_BW_IDX: usize = 0x4f;
const TL_PPDU_CNT: usize = 0x50;
/// The free A-MPDU descriptors of each queue.
const FREE_LISTS: usize = 0x0018_9444;

/// An A-MPDU's descriptor (0x168 bytes): the rate word of its first frame,
/// status (bit 0 closed, 1 a frame prepared, 2 the buffer list's, 0x10
/// done, 0x20/0x40 Block Ack), station, TID, users, its header descriptor
/// (from +0x10: next MPDU +0x18, first PBD +0x1c, length +0x28, policy
/// +0x34, the optional lengths +0x38.., status +0x4c, medium time +0x50),
/// the split points' lengths, the first and last frame, the frames at the
/// split points, its free list, the rate control byte of its first frame.
mod agg {
    pub const PHY_FLAGS: usize = 0x04;
    pub const STATUS: usize = 0x08;
    pub const STATUS_CLOSED: u16 = 0x1;
    pub const STATUS_PREPARED: u16 = 0x2;
    pub const STATUS_LISTED: u16 = 0x4;
    pub const STA: usize = 0x0c;
    pub const TID: usize = 0x0d;
    pub const USERS: usize = 0x0e;
    pub const HDR: usize = 0x10;
    pub const HDR_NEXT_EXCHANGE: usize = 0x14;
    pub const HDR_NEXT_MPDU: usize = 0x18;
    pub const HDR_FIRST_PBD: usize = 0x1c;
    pub const HDR_LEN: usize = 0x28;
    pub const HDR_POLICY: usize = 0x34;
    pub const HDR_OPT_LEN: usize = 0x38;
    pub const HDR_STATUS: usize = 0x4c;
    pub const HDR_MEDIUM_TIME: usize = 0x50;
    pub const BUF_LAST: usize = 0x108;
    pub const FIRST: usize = 0x10c;
    pub const LAST: usize = 0x144;
    pub const SPLIT_FRAMES: usize = 0x148;
    pub const FREE_LIST: usize = 0x154;
    pub const RC_BYTE: usize = 0x158;
}

/// In a frame's hardware part: its THD (from +0x0c) with the next MPDU, the
/// length, the policy, MAC word 2; and the confirmation's A-MPDU size byte.
const HW_THD: usize = 0x0c;
const HW_AMPDU_SIZE: usize = 0x01;
const HW_NEXT_MPDU: usize = 0x14;
const HW_FRAME_LEN: usize = 0x24;
const HW_POLICY: usize = 0x30;
const HW_MAC2: usize = 0x44;
const MAC2_INT: u32 = 0x100;
/// `txdesc::UMAC_FLAGS`: the frame is under a Block Ack agreement; the
/// positions in an A-MPDU; the blank delimiters (bits 9-18).
const UMAC_UNDER_BA: u32 = 0x40_0000;
const UMAC_MIDDLE: u32 = 0x30_0000;
const UMAC_POS_CLEAR: u32 = 0xffe7_ffff;
const DELIMS_SHIFT: u32 = 9;
/// `txdesc::LMAC_STATUS_HI` bit 1: the frame went out by itself after an
/// A-MPDU of one closed.
const LMAC_ALONE: u16 = 0x2;

/// The time an A-MPDU may take, per queue (u16, in 32 µs); the station's
/// A-MPDU limits: maximum length (HE and VHT u32, HT u16), spacing (µs),
/// count per TID (u8 every 6 bytes, set by the lower MAC's
/// `MM_BA_ADD_REQ`).
const AMPDU_MAX_DUR: usize = 0x0019_0fb0;
const STA_MAX_HE: usize = 0x0c;
const STA_MAX_VHT: usize = 0x10;
const STA_MAX_HT: usize = 0x14;
const STA_SPACING: usize = 0x1c;
const STA_COUNT: usize = 0x162;
/// A fixed count from the configuration (0 in the image) and the flag that
/// overrides it; the vendor driver's "max agg count" message (enable, MCS
/// threshold, a count per queue); none of them set by ours.
const CFG_COUNT: usize = crate::data::place!(config.ampdu_count);
const CFG_COUNT_OFF: usize = 0x0018_255d;
const AGG_COUNT_ON: usize = 0x0018_9400;
const AGG_COUNT_MCS: usize = 0x0018_9401;
const AGG_COUNT: usize = 0x0018_9402;
/// The configuration block (`*0x18295c`): byte 1, the BAR mode.
const CFG_BAR_MODE: usize = crate::data::place!(config.bar_mode);

/// For the host to read out of the chip (`tools/exp-smac.sh txagg`).
#[repr(C)]
struct Seen {
    /// A-MPDUs opened; frames that joined one; frames by themselves
    /// (not to be aggregated, a legacy rate, no descriptor free).
    opened: u32,
    joined: u32,
    alone: u32,
    no_desc: u32,
    /// What closed an A-MPDU: another station or TID or a frame that may
    /// not join, a frame marked first, the length, the count, the queue
    /// with nothing in flight (`check`), the vendor's code (`finish` from
    /// outside: the TX interrupt, the bandwidth drop, the
    /// firmware's own frames).
    closed_other: u32,
    closed_first: u32,
    closed_len: u32,
    closed_cnt: u32,
    closed_check: u32,
    closed_outside: u32,
    /// Closed A-MPDUs: of one frame (sent by itself), of two or more; their
    /// frames; split points kept for a bandwidth drop.
    single: u32,
    multi: u32,
    multi_frames: u32,
    splits: u32,
    /// The BAR mode was found on (not ported).
    bar_mode: u32,
    /// Closed by the TX interrupt: the queue's last exchange was done
    /// (`closed_outside` counts the vendor's code left).
    closed_irq: u32,
}

#[used]
static mut SEEN: Seen = Seen {
    opened: 0,
    joined: 0,
    alone: 0,
    no_desc: 0,
    closed_other: 0,
    closed_first: 0,
    closed_len: 0,
    closed_cnt: 0,
    closed_check: 0,
    closed_outside: 0,
    single: 0,
    multi: 0,
    multi_frames: 0,
    splits: 0,
    bar_mode: 0,
    closed_irq: 0,
};

macro_rules! count {
    ($field:ident) => {
        let s = &raw mut SEEN;
        (*s).$field = (*s).$field.wrapping_add(1);
    };
}

unsafe fn txlist(q: u32) -> *mut u8 {
    (TXLIST + q as usize * TXLIST_SIZE) as *mut u8
}

unsafe fn hw_of(desc: *mut u8) -> *mut u8 {
    rd32(desc, txdesc::HW_DESC) as *mut u8
}

unsafe fn station(idx: usize) -> *mut u8 {
    (vendor::STA_INFO_TAB + idx * vendor::STA_INFO_SIZE) as *mut u8
}

/// A subframe's length: the frame (its THD length) on a word boundary, and
/// the 4-byte delimiter.
fn subframe(frame_len: u32) -> u32 {
    ((frame_len + 3) & !3) + 4 & 0xffff
}

/// Blank delimiters to bring a subframe to the minimum start spacing.
fn delimiters(sub: u32, mmss: u32) -> u32 {
    if sub < mmss {
        ((mmss - sub) & 0xffff) + 3 >> 2
    } else {
        0
    }
}

/// `txl_agg_push_mpdu`: the A-MPDU decision for a frame that is being pushed
/// (from `txctl::push`, interrupts masked).
pub unsafe fn push(desc: *mut u8, q: u32) {
    let tl = txlist(q);
    let hw = hw_of(desc);
    loop {
        let a = rd32(tl, TL_AGG) as *mut u8;
        if a.is_null() {
            open(desc, q);
            return;
        }
        let u = rd32(desc, txdesc::UMAC_FLAGS);
        if u & txdesc::UMAC_AMPDU == 0
            || rd8(a, agg::STA) != rd8(desc, txdesc::STAID)
            || rd8(a, agg::TID) != rd8(desc, txdesc::TID)
        {
            count!(closed_other);
            finish_inner(q);
            continue;
        }
        if u & txdesc::UMAC_WHICH == txdesc::UMAC_FIRST {
            count!(closed_first);
            finish_inner(q);
            continue;
        }
        let sub = subframe(rd32(hw, HW_FRAME_LEN));
        let delims = delimiters(sub, rd16(tl, TL_MMSS) as u32);
        let before = rd32(a, agg::HDR_LEN);
        let total = before + delims * 4 + sub;
        wr16(tl, TL_DELIMS, delims as u16);
        let bw_idx = rd8(tl, TL_BW_IDX) as usize;
        if total > rd32(tl, TL_MAX_LEN + 4 * bw_idx) {
            // past the limit at this width: at the next width, the A-MPDU
            // keeps where it ends at this one for a bandwidth drop
            if bw_idx < rd8(tl, TL_BW) as usize
                && rd8(tl, TL_CNT) != 1
                && total <= rd32(tl, TL_MAX_LEN + 4 * (bw_idx + 1))
            {
                count!(splits);
                wr32(a, agg::SPLIT_FRAMES + 4 * bw_idx, rd32(tl, TL_LAST));
                wr32(a, agg::HDR_OPT_LEN + 4 * bw_idx, before);
                wr8(tl, TL_BW_IDX, bw_idx as u8 + 1);
            } else {
                count!(closed_len);
                finish_inner(q);
                continue;
            }
        }
        // the frame joins
        count!(joined);
        wr32(desc, txdesc::LMAC_AGG_DESC, a as u32);
        let u = (u | delims << DELIMS_SHIFT) & UMAC_POS_CLEAR | UMAC_UNDER_BA | UMAC_MIDDLE;
        wr32(desc, txdesc::UMAC_FLAGS, u);
        wr32(hw, HW_MAC2, u);
        let last = rd32(tl, TL_LAST) as *mut u8;
        wr32(hw_of(last), HW_NEXT_MPDU, hw.add(HW_THD) as u32);
        wr32(a, agg::HDR_LEN, total);
        wr32(tl, TL_LAST, desc as u32);
        let cnt = rd8(tl, TL_CNT) + 1;
        wr8(tl, TL_CNT, cnt);
        if cnt >= rd8(tl, TL_MAX_CNT) {
            count!(closed_cnt);
            finish_inner(q);
        }
        return;
    }
}

/// No A-MPDU is being put together on the queue: the frame begins one, or
/// goes by itself.
unsafe fn open(desc: *mut u8, q: u32) {
    let tl = txlist(q);
    let hw = hw_of(desc);
    let u = rd32(desc, txdesc::UMAC_FLAGS);
    let rate = rd32(desc, txdesc::PHY_FLAGS);
    if u & txdesc::UMAC_AMPDU == 0 || (rate >> 11) & 6 == 0 {
        count!(alone);
        wr8(tl, TL_PPDU_CNT, rd8(tl, TL_PPDU_CNT).wrapping_add(1));
        return;
    }
    let a = vendor::co_list_pop_front((FREE_LISTS + 8 * q as usize) as *mut u8);
    wr32(tl, TL_AGG, a as u32);
    if a.is_null() {
        count!(no_desc);
        wr32(desc, txdesc::UMAC_FLAGS, 0);
        wr8(tl, TL_PPDU_CNT, rd8(tl, TL_PPDU_CNT).wrapping_add(1));
        return;
    }
    count!(opened);
    wr8(a, agg::STA, rd8(desc, txdesc::STAID));
    wr8(a, agg::TID, rd8(desc, txdesc::TID));
    wr8(a, agg::USERS, 1);
    wr32(a, agg::FIRST, desc as u32);
    wr32(a, agg::PHY_FLAGS, rate);
    wr32(a, agg::STATUS, 0);
    wr32(a, agg::BUF_LAST, 0);
    wr8(a, agg::RC_BYTE, rd8(desc, txdesc::RC_CONTROL));
    constraints(a, q, tl.add(TL_AGG));
    let sub = subframe(rd32(hw, HW_FRAME_LEN));
    wr32(a, agg::HDR_NEXT_MPDU, hw.add(HW_THD) as u32);
    wr32(a, agg::HDR_OPT_LEN, 0);
    wr32(a, agg::HDR_OPT_LEN + 4, 0);
    wr32(a, agg::HDR_STATUS, 0);
    wr32(a, agg::HDR_FIRST_PBD, 0);
    wr32(a, agg::HDR_OPT_LEN + 8, 0);
    wr8(tl, TL_CNT, 1);
    let delims = delimiters(sub, rd16(tl, TL_MMSS) as u32);
    let u = (u | delims << DELIMS_SHIFT) & UMAC_POS_CLEAR | UMAC_UNDER_BA | txdesc::UMAC_FIRST;
    wr16(tl, TL_DELIMS, delims as u16);
    wr32(a, agg::HDR_LEN, sub + delims * 4);
    wr32(tl, TL_FIRST, desc as u32);
    wr32(tl, TL_LAST, desc as u32);
    wr32(desc, txdesc::UMAC_FLAGS, u);
    wr32(desc, txdesc::LMAC_AGG_DESC, a as u32);
    wr32(hw, HW_MAC2, u);
}

/// `txl_agg_finish`, for the vendor code that closes an A-MPDU (the TX
/// interrupt, the firmware's own frames on the same queue).
pub unsafe extern "C" fn finish(q: u32) {
    count!(closed_outside);
    finish_inner(q);
}

/// The same from the TX interrupt (`txirq`): the queue's last exchange is
/// done and nothing more is on its way for the A-MPDU.
pub unsafe fn finish_after_exchange(q: u32) {
    count!(closed_irq);
    finish_inner(q);
}

/// Closes the A-MPDU being put together on queue `q`. (The vendor's code took
/// the first step's power from the PHY's tables once more here. It is in the
/// frame's table already, and may be less than the tables': `rate.rs`.)
unsafe fn finish_inner(q: u32) {
    let tl = txlist(q);
    let a = rd32(tl, TL_AGG) as *mut u8;
    let last = rd32(tl, TL_LAST) as *mut u8;
    let buffer = rd32(last, txdesc::BUFFER);
    let hw = hw_of(last);
    let thd = hw.add(HW_THD);
    let status = rd16(a, agg::STATUS);
    if rd8(CFG_BAR_MODE as *mut u8, 0) != 0 {
        count!(bar_mode);
    }

    if rd8(tl, TL_CNT) == 1 {
        // one frame: it goes by itself
        count!(single);
        wr32(last, txdesc::UMAC_FLAGS, 0);
        wr32(hw, HW_NEXT_MPDU, 0);
        wr32(hw, HW_MAC2, MAC2_INT);
        wr32(last, txdesc::LMAC_AGG_DESC, 0);
        if buffer != 0 {
            txctl::config_post(last, q);
        }
        if status & agg::STATUS_PREPARED != 0 {
            wr16(last, txdesc::LMAC_STATUS_HI, rd16(last, txdesc::LMAC_STATUS_HI) | LMAC_ALONE);
            let policy = rd32(hw, HW_POLICY) as *mut u8;
            if rd8(vendor::CFG_TXPWR as *mut u8, 0) != 0 && !policy.is_null() {
                // HE extended range on the 106-tone unit: no long frames
                // with the option bit
                let mut i = 0;
                while i < 4 {
                    let r = rd32(policy, vendor::policy::RATE + 4 * i);
                    if (r & 0x3fff) >> 11 == 7 && (r & 0x1ff) >> 7 == 1 && rd32(hw, HW_FRAME_LEN) > 1000 {
                        let at = vendor::policy::POWER + 4 * i;
                        wr32(policy, at, rd32(policy, at) & !0x4_0000);
                    }
                    i += 1;
                }
            }
            txctl::chain(thd, thd, q);
        } else if status & agg::STATUS_LISTED != 0 || buffer != 0 {
            // (the vendor's code also appended a buffer to a list
            // that nothing reads)
            wr16(last, txdesc::LMAC_STATUS_HI, rd16(last, txdesc::LMAC_STATUS_HI) | LMAC_ALONE);
        }
        vendor::co_list_push_back(rd32(a, agg::FREE_LIST) as *mut u8, a);
    } else {
        count!(multi);
        {
            let s = &raw mut SEEN;
            (*s).multi_frames = (*s).multi_frames.wrapping_add(rd8(tl, TL_CNT) as u32);
        }
        let first = rd32(tl, TL_FIRST) as *mut u8;
        wr32(last, txdesc::UMAC_FLAGS, rd32(last, txdesc::UMAC_FLAGS) | txdesc::UMAC_WHICH);
        wr32(a, agg::LAST, last as u32);
        txctl::protect_long_ampdu(first);
        wr8(hw, HW_AMPDU_SIZE, rd8(tl, TL_CNT));
        wr32(a, agg::HDR_MEDIUM_TIME, 0);
        wr32(a, agg::HDR_NEXT_EXCHANGE, 0);
        wr32(hw, HW_MAC2, rd32(last, txdesc::UMAC_FLAGS) | MAC2_INT);
        wr16(a, agg::STATUS, status | agg::STATUS_CLOSED);
        if status & agg::STATUS_PREPARED != 0 {
            let policy = rd32(a, agg::HDR_POLICY) as *mut u8;
            let rate = rd32(a, agg::PHY_FLAGS);
            wr32(policy, vendor::policy::RATE, rate);
            txctl::chain(a.add(agg::HDR), thd, q);
        } else if buffer != 0 && status & agg::STATUS_LISTED == 0 {
            // (here too the list nobody reads)
            wr16(a, agg::STATUS, status | agg::STATUS_CLOSED | agg::STATUS_LISTED);
        }
        vendor::co_list_push_back(tl.add(TL_AGGREGATES), a);
    }
    wr32(tl, TL_AGG, 0);
    wr8(tl, TL_PPDU_CNT, rd8(tl, TL_PPDU_CNT).wrapping_add(1));
}

/// `txl_agg_check`: the scheduler is through with the queue; when nothing of
/// it is with the hardware, the A-MPDU being put together goes now.
pub unsafe extern "C" fn check(q: u32) {
    vendor_critical(|| {
        let tl = txlist(q);
        if rd8(tl, TL_PPDU_CNT) == 0 && rd32(tl, TL_AGG) != 0 {
            count!(closed_check);
            finish_inner(q);
        }
    });
}

/// The A-MPDU descriptors: a pointer to each queue's array (six), the
/// configuration's pointers for the first five (copied in when they
/// differ), and each array's count.
const POOLS: usize = crate::data::place!(config.ampdu_pools);
const POOLS_CONFIGURED: usize = 0x0017_668c;
const POOL_COUNTS: usize = crate::data::place!(config.ampdu_counts);
const AGG_QUEUES: usize = 6;
const AGG_SIZE: usize = 0x168;

/// From the lower MAC's initialisation: every A-MPDU descriptor set up (its
/// header THD's constant words, a policy table of its own with the PHY's
/// chains and antennas) and on its queue's free list.
pub unsafe fn init_descs() {
    let pools = POOLS as *mut u8;
    if rd32(pools, 0) != rd32(POOLS_CONFIGURED as *mut u8, 0) {
        let mut i = 0;
        while i < 5 {
            wr32(pools, 4 * i, rd32(POOLS_CONFIGURED as *mut u8, 4 * i));
            i += 1;
        }
    }
    let mut i = 0;
    while i < 0x30 {
        wr32(FREE_LISTS as *mut u8, i, 0);
        i += 4;
    }
    let phy = crate::mem::reg_rd(vendor::REG_PHY_VERSION);
    let chains = ((phy & 0xff) >> 4).wrapping_sub(1) & 0xff;
    let antennas = ((1u32 << ((chains + 1) & 0xff)) - 1) & 0xff;
    let mut q = 0;
    while q < AGG_QUEUES {
        let base = rd32(pools, 4 * q) as *mut u8;
        let n = rd32(POOL_COUNTS as *mut u8, 4 * q) as usize;
        let free = (FREE_LISTS + 8 * q) as *mut u8;
        let mut j = 0;
        while j < n * AGG_SIZE {
            wr32(base, j, 0);
            j += 4;
        }
        let mut k = 0;
        while k < n {
            let a = base.add(k * AGG_SIZE);
            wr32(a, 0x48, 0x0020_0100);
            wr32(a, 0xac, vendor::policy::PATTERN_VALUE);
            wr8(a, 0x9b, 5);
            wr32(a, 0x78, a.add(0xac) as u32);
            wr32(a, 0x64, a.add(0x98) as u32);
            wr32(a, 0x68, a.add(0xaf) as u32);
            wr32(a, 0x6c, 0x18);
            wr32(a, 0x88, 0x600);
            wr32(a, 0x8c, 0x143);
            wr8(a, 0x98, 0x84);
            wr32(a, agg::FREE_LIST, free as u32);
            wr32(a, agg::HDR, 0xcafe_babe);
            wr32(a, 0x54, 0xcafe_babe);
            wr32(a, 0xb0, chains << 14);
            wr32(a, 0xb4, antennas);
            wr32(a, 0xb8, 0);
            wr32(a, 0xbc, vendor::policy::MAC2_VALUE);
            vendor::co_list_push_back(free, a);
            k += 1;
        }
        q += 1;
    }
}

/// From the reset: every descriptor back on its free list.
pub unsafe fn reset_descs() {
    let mut q = 0;
    while q < AGG_QUEUES {
        let free = (FREE_LISTS + 8 * q) as *mut u8;
        vendor::co_list_init(free);
        let base = rd32(POOLS as *mut u8, 4 * q) as *mut u8;
        let n = rd32(POOL_COUNTS as *mut u8, 4 * q) as usize;
        let mut k = 0;
        while k < n {
            vendor::co_list_push_back(free, base.add(k * AGG_SIZE));
            k += 1;
        }
        q += 1;
    }
}

/// `txl_agg_release`: an A-MPDU descriptor has one user fewer; at none it goes
/// back to its free list.
pub unsafe extern "C" fn release(a: *mut u8) {
    let users = rd8(a, agg::USERS).wrapping_sub(1);
    wr8(a, agg::USERS, users);
    if users == 0 {
        vendor::co_list_push_back(rd32(a, agg::FREE_LIST) as *mut u8, a);
    }
}

/// `txl_ampdu_constraints_get`: the limits of an A-MPDU at the rate it begins
/// with, into the queue's build state `b` (`TXLIST + 0x2c`): the length for
/// each width up to the rate's, the start spacing, the count.
pub unsafe extern "C" fn constraints(a: *mut u8, q: u32, b: *mut u8) {
    let rate = rd32(a, agg::PHY_FLAGS);
    let format = (rate & 0x3fff) >> 11;
    let width = (rate & 0x1ff) >> 7;
    let sta = station(rd8(a, agg::STA) as usize);
    let max_len: u32;
    let streams: u32;
    let carried: Rate;
    let mut shift = 0;
    let mut bw = width;
    if format < 5 {
        let mcs;
        if format == 4 {
            streams = ((rate & 0x7f) >> 4) + 1;
            mcs = rate & 0xf;
            max_len = rd32(sta, STA_MAX_VHT);
        } else {
            streams = ((rate & 0x1f) >> 3) + 1;
            mcs = rate & 7;
            max_len = rd16(sta, STA_MAX_HT) as u32;
        }
        carried = Rate::ht(mcs, rate & 0x200 != 0);
    } else {
        // (`txl_he_ampdu_param_get`)
        streams = ((rate & 0x7f) >> 4) + 1;
        max_len = rd32(sta, STA_MAX_HE);
        let (mcs, gi) = (rate & 0xf, rate >> 9);
        carried = if format == 7 && width == 1 { Rate::he_narrow(mcs, gi) } else { Rate::he(mcs, gi) };
        shift = (rd8(a, agg::RC_BYTE) & 0x3f) as u32 >> 5;
        if format == 7 {
            bw = 0;
        }
    }
    wr8(b, TL_BW - TL_AGG, bw as u8);
    wr8(b, TL_BW_IDX - TL_AGG, 0);
    let dur = rd16(AMPDU_MAX_DUR as *mut u8, 2 * q as usize) as u32;
    let mut i = 0;
    while i <= bw {
        let len = carried.in_32us(i).wrapping_mul(streams).wrapping_mul(dur) >> shift;
        wr32(b, TL_MAX_LEN - TL_AGG + 4 * i as usize, if len < max_len { len } else { max_len });
        i += 1;
    }
    let mmss = carried.in_1us(width).wrapping_mul(streams).wrapping_mul(rd8(sta, STA_SPACING) as u32) >> shift;
    wr16(b, TL_MMSS - TL_AGG, mmss as u16);
    let cfg_count = rd8(CFG_COUNT as *mut u8, 0);
    let mut count = if cfg_count == 0 || rd8(CFG_COUNT_OFF as *mut u8, 0) != 0 {
        rd8(sta, STA_COUNT + 6 * rd8(a, agg::TID) as usize)
    } else {
        cfg_count
    };
    let mcs = if format & 4 != 0 { rate & 0xf } else { rate & 7 };
    if format & 6 != 0 && rd8(AGG_COUNT_ON as *mut u8, 0) != 0 && mcs <= rd8(AGG_COUNT_MCS as *mut u8, 0) as u32 {
        let c = rd8(AGG_COUNT as *mut u8, q as usize);
        if c <= count {
            count = c;
        }
    }
    wr8(b, TL_MAX_CNT - TL_AGG, count);
    if format & 6 == 0 {
        log::event("txagg_legacy_rate", &[rate]);
    }
}
