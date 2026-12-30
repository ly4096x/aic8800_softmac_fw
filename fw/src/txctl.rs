// SPDX-License-Identifier: MIT
//! The lower MAC's TX control path: a frame from `txl_cntrl_push` to the MAC hardware. The frame's
//! buffer gets its copy of the policy table, its hardware descriptor (THD) and payload buffer
//! descriptor (PBD) are pointed at it and completed, and the frame is chained into its queue: as
//! the queue's new head when the hardware has halted the queue, else behind the last frame exchange
//! with a "new tail".
//!
//! Which frames go out together `txagg` decides.
//!
//! Left out of the vendor's code: the HT Control strip of `txl_hwdesc_config_post`, which for our
//! frames read the boot ROM for the frame control; the 2 ms busy wait with interrupts masked before
//! an EAPOL frame (our frames carry no ethertype); the SM task's retry limit for Authentication
//! frames (the task is cut); the hooks for robust management frames (ours are no-ops) and for TKIP.
//! `halt_ac` masks the queue's timer inside its critical section and gives up waiting for the DMA
//! after a while.

use crate::mem::{rd16, rd32, rd8, reg_rd, reg_wr, vendor_critical, wr16, wr32, wr8};
use crate::vendor::{self, txdesc};
use crate::airtime::Rate;
use crate::{log, txagg};

/// The six queues' state, 0x54 bytes each (q 0-3 the access categories, 4
/// the beacon queue, 5 the firmware's own frames).
const TXLIST: usize = 0x0018_91f8;
const TXLIST_SIZE: usize = 0x54;
const QUEUES: u32 = 6;
/// In a queue's state: the last frame exchange chained (its THD; 0: the
/// hardware has halted the queue), the A-MPDU header of the last exchange
/// when it was one (no-BAR mode) and its flag, the frames handed over.
const TL_LAST: usize = 0x00;
const TL_LAST_AGG_THD: usize = 0x04;
const TL_LAST_IS_AGG: usize = 0x08;
const TL_TRANSMITTING: usize = 0x0c;
/// The packet count, and the lower MAC's sequence number for non-QoS
/// frames.
const PKT_COUNT: usize = 0x0018_93f0;
const NON_QOS_SN: usize = 0x0018_93f4;
/// The TX timeouts, a u32 each queue, in microseconds.
const TIMEOUTS: usize = 0x0018_91e0;
/// The configuration block (`*0x18295c`): byte 1 non-zero is the BAR mode
/// (a BlockAckReq behind every A-MPDU); 0 in the image.
const CFG_BAR_MODE: usize = crate::data::place!(config.bar_mode);
/// The configuration's `rts_en` (bit 0: protect frames by themselves; 2:
/// no protection of A-MPDUs either) and a short retry limit for data frames
/// (0: none). Both 0 in the image; only the vendor driver's channel access
/// message sets them.
const CFG_RTS_EN: usize = crate::data::place!(config.rts_en);
const CFG_SHORT_RETRY: usize = crate::data::place!(config.short_retry);

/// MAC hardware registers.
const REG_TIMER_NOW: usize = 0x4032_0120;
const REG_TIMER_ABS: usize = 0x4032_0128;
const REG_TIMER_CLEAR: usize = 0x4032_8088;
const REG_TIMER_MASK: usize = 0x4032_808c;
const REG_DMA_SET: usize = 0x4032_8180;
const REG_DMA_CLEAR: usize = 0x4032_8184;
const REG_DMA_STATUS: usize = 0x4032_8188;
/// Per queue: the head pointer register, its "new head" and "new tail"
/// bits, the halt bit, and where its state is in the DMA status (state 2:
/// active).
const HEAD: [usize; 6] = [0x4032_819c, 0x4032_81a0, 0x4032_81a4, 0x4032_81a8, 0x4032_8198, 0x4032_8334];
const NEW_HEAD: [u32; 6] = [0x200, 0x400, 0x800, 0x1000, 0x100, 0x4000];
const NEW_TAIL: [u32; 6] = [0x2, 0x4, 0x8, 0x10, 0x1, 0x20];
const HALT: [u32; 6] = [0x1_0000, 0x2_0000, 0x4_0000, 0x8_0000, 0x8000, 0x20_0000];
const STATE_SHIFT: [u32; 6] = [4, 8, 12, 16, 0, 24];
const ACTIVE: u32 = 2;
/// How long `newhead` waits for an active queue (ticks of the MAC timer, as
/// the vendor's), and how long `halt_ac` waits for the DMA to stop.
const NEWHEAD_WAIT: u32 = 2;
const HALT_WAIT: u32 = 10_000;
/// The kernel event of a reset of the MAC, which the vendor's recoverable
/// asserts set.
const EVT_RESET: u32 = 0x8000_0000;

/// In the hardware part of a descriptor (`txdesc::HW_DESC`): the THD from
/// +0x0c.
mod hw {
    pub const PATTERN: usize = 0x0c;
    pub const NEXT_EXCHANGE: usize = 0x10;
    pub const NEXT_MPDU: usize = 0x14;
    pub const FIRST_PBD: usize = 0x18;
    pub const DATA_START: usize = 0x1c;
    pub const DATA_END: usize = 0x20;
    pub const FRAME_LEN: usize = 0x24;
    pub const LIFETIME: usize = 0x28;
    pub const PHY_INFO: usize = 0x2c;
    pub const POLICY: usize = 0x30;
    pub const OPT_LEN: usize = 0x34;
    pub const MAC1: usize = 0x40;
    pub const MAC2: usize = 0x44;
    pub const STATUS: usize = 0x48;
    pub const MEDIUM_TIME: usize = 0x4c;
    pub const PATTERN_VALUE: u32 = 0xcafe_babe;
    /// `MAC2`: interrupt when done; the position in an A-MPDU and "under a
    /// Block Ack agreement"
    pub const MAC2_INT: u32 = 0x100;
    pub const MAC2_AMPDU: u32 = 0x0078_0000;
    /// `MAC1`: normal acknowledgement policy; a retry
    pub const MAC1_ACK: u32 = 0x200;
    pub const MAC1_ACK_MASK: u32 = 0x600;
    pub const MAC1_RETRY: u32 = 0x1;
}

/// In the frame's buffer (the packet memory's data block): the descriptor
/// (twice), the PBD, a user index, flags, and the copy of the policy table
/// the frame goes out with (`txdesc::BUF_POLICY`): its PHY word, MAC word 2,
/// the four rate and power steps, the MAC and PHY control words.
mod buf {
    pub const DESC_A: usize = 0x08;
    pub const DESC_B: usize = 0x0c;
    pub const PBD: usize = 0x10;
    pub const PBD_PATTERN_VALUE: u32 = 0xcafe_fade;
    pub const PBD_NEXT: usize = 0x14;
    pub const PBD_START: usize = 0x18;
    pub const PBD_END: usize = 0x1c;
    pub const PBD_CTRL: usize = 0x20;
    pub const USER: usize = 0x24;
    pub const FLAGS: usize = 0x28;
    pub const TABLE: usize = 0x2c;
    pub const TABLE_WORDS: usize = 16;
    pub const PHY1: usize = 0x30;
    pub const PHY1_STBC: u32 = 0x180;
    pub const PHY1_SET: u32 = 0x2;
    pub const MAC2: usize = 0x3c;
    pub const RATE: usize = 0x40;
    pub const POWER: usize = 0x50;
    pub const MAC_INFO: usize = 0x60;
    pub const PHY_INFO: usize = 0x64;
}

/// In an A-MPDU's descriptor: its first frame's rate word, status, its
/// header descriptor's PHY info, policy and MAC word 1, the copy of the
/// policy table for the rate feedback, the rate control byte.
mod agg {
    pub const PHY_FLAGS: usize = 0x04;
    pub const HDR_LEN: usize = 0x28;
    pub const STATUS: usize = 0x08;
    pub const STATUS_PREPARED: u16 = 0x2;
    pub const HDR_PHY_INFO: usize = 0x30;
    pub const HDR_POLICY: usize = 0x34;
    pub const HDR_MAC1: usize = 0x44;
    pub const HDR_MAC1_BA: u32 = 0x600;
    pub const POLICY_COPY: usize = 0x110;
    pub const POLICY_COPY_LEN: usize = 0x34;
    pub const RC_BYTE: usize = 0x158;
}

const TXDESC_HOSTID: usize = 0x08;
const TXDESC_HOSTID_COPY: usize = 0x54;
const TXDESC_MACHEAD_LEN: usize = 0x32;
const TXDESC_HEAD_LEN: usize = 0x33;
const TXDESC_TAIL_LEN: usize = 0x35;
const ETHERTYPE_EAPOL: u16 = 0x8e88;
/// The status bits of `txdesc::LMAC_STATUS_HI`: counted in the packet
/// count; a frame of an A-MPDU that closed with it alone; prepared.
const LMAC_COUNTED: u16 = 0x1;
const LMAC_PREPARED: u16 = 0x4;

/// For the host to read out of the chip (`tools/exp-smac.sh txctl`).
#[repr(C)]
struct Seen {
    /// Frames pushed; of them by themselves (chained here), the rest went
    /// into A-MPDUs.
    pushed: u32,
    chained_single: u32,
    /// Chains: as a new head, behind the last exchange.
    new_heads: u32,
    new_tails: u32,
    /// A queue still active after the wait: no new head (the vendor's
    /// recoverable assert); a chain onto the exchange itself.
    head_busy: u32,
    chain_self: u32,
    /// Queues halted; DMAs that did not stop in time.
    halts: u32,
    halt_slow: u32,
    /// EAPOL frames (by the descriptor's ethertype; ours carry none).
    eapol: u32,
    /// THDs completed: of A-MPDU members, management frames, data frames.
    post_agg: u32,
    post_mgmt: u32,
    post_data: u32,
}

#[used]
static mut SEEN: Seen = Seen {
    pushed: 0,
    chained_single: 0,
    new_heads: 0,
    new_tails: 0,
    head_busy: 0,
    chain_self: 0,
    halts: 0,
    halt_slow: 0,
    eapol: 0,
    post_agg: 0,
    post_mgmt: 0,
    post_data: 0,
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

unsafe fn buffer_of(desc: *mut u8) -> *mut u8 {
    rd32(desc, txdesc::BUFFER) as *mut u8
}

/// The 802.11 header of a frame: in the THD when the frame has its header
/// there (not ours), else at the start of its first buffer.
unsafe fn header(hw: *mut u8) -> *mut u8 {
    let start = rd32(hw, hw::DATA_START) as *mut u8;
    if !start.is_null() {
        return start;
    }
    let pbd = rd32(hw, hw::FIRST_PBD) as *mut u8;
    rd32(pbd, buf::PBD_START - buf::PBD) as *mut u8
}

unsafe fn umac(desc: *mut u8) -> u32 {
    rd32(desc, txdesc::UMAC_FLAGS)
}

unsafe fn may_aggregate(desc: *mut u8) -> bool {
    umac(desc) & txdesc::UMAC_AMPDU != 0
}

unsafe fn bar_mode() -> bool {
    rd8(CFG_BAR_MODE as *mut u8, 0) != 0
}

/// The lower MAC's TX is being reset (byte of the queues' state).
const RESET_FLAG: usize = 0x0018_93f6;

/// `txl_cntrl_tx_check`: may frames of interface `vif` go now? Not while TX is
/// being reset, nor while the radio may not send (MM). Non-zero: they may.
/// (The vendor's asked further for a P2P interface whether its peer is there;
/// `vif` makes none.)
pub unsafe extern "C" fn tx_check(vif: *mut u8) -> u32 {
    (rd8(RESET_FLAG as *mut u8, 0) == 0 && crate::chan::is_tx_allowed(vif) != 0) as u32
}

/// `txl_cntrl_inc_pck_cnt`: the packet count goes up by one (a frame confirmed
/// unsent, whose release counts it down).
pub unsafe extern "C" fn inc_pck_cnt() {
    let count = PKT_COUNT as *mut u32;
    vendor_critical(|| count.write_volatile(count.read_volatile().wrapping_add(1)));
}

/// `txl_cntrl_push`: a frame of the host goes to queue `q`.
pub unsafe extern "C" fn push(desc: *mut u8, q: u32) {
    let hw = hw_of(desc);
    let flags = rd16(desc, txdesc::FLAGS);
    // the THD as the frame begins its way
    let len = rd8(desc, TXDESC_HEAD_LEN) as u32
        + rd8(desc, TXDESC_TAIL_LEN) as u32
        + rd16(desc, txdesc::PACKET_LEN) as u32
        + 4;
    wr32(hw, hw::FRAME_LEN, len);
    for at in [
        hw::DATA_END,
        hw::OPT_LEN,
        hw::OPT_LEN + 4,
        hw::NEXT_EXCHANGE,
        hw::NEXT_MPDU,
        hw::FIRST_PBD,
        hw::DATA_START,
        hw::OPT_LEN + 8,
        hw::POLICY,
        hw::MAC2,
        hw::LIFETIME,
    ] {
        wr32(hw, at, 0);
    }
    wr32(hw, hw::PATTERN, hw::PATTERN_VALUE);
    // a frame sent again keeps the status the confirmation path cleared
    if flags & txdesc::FLAG_RETRY == 0 {
        wr32(hw, hw::STATUS, 0);
    }
    // (a wake-up request to the MAC here while the lower MAC had a
    // power-save interface: it is never set now)

    vendor_critical(|| {
        count!(pushed);
        txagg::push(desc, q);
        vendor::co_list_push_back(txlist(q).add(TL_TRANSMITTING), desc);
        // (the traffic detection and MM's power save heard of every frame
        // here: the one only counted, the other does nothing
        // with power save off)
        if flags & txdesc::FLAG_RETRY == 0 {
            let count = PKT_COUNT as *mut u32;
            count.write_volatile(count.read_volatile().wrapping_add(1));
        }
        prepare(desc, q);
        wr16(desc, txdesc::LMAC_STATUS_HI, rd16(desc, txdesc::LMAC_STATUS_HI) | LMAC_COUNTED);
    });
}

/// The frame's buffer: its copy of the policy table, the THD and PBD; then the
/// frame is completed and chained (`payload`).
unsafe fn prepare(desc: *mut u8, q: u32) {
    let buffer = buffer_of(desc);
    let u = umac(desc);
    // a frame by itself, or an A-MPDU's first: its own copy of the table
    // (the A-MPDU goes out with its first frame's)
    if u & txdesc::UMAC_AMPDU == 0 || u & txdesc::UMAC_WHICH == txdesc::UMAC_FIRST {
        let table = rd32(desc, txdesc::BUF_CONTROL) as *mut u8;
        let mut i = 0;
        while i < buf::TABLE_WORDS {
            wr32(buffer, buf::TABLE + 4 * i, rd32(table, 4 * i));
            i += 1;
        }
        if rd16(desc, txdesc::FLAGS) & txdesc::FLAG_TRIAL != 0 {
            trial(desc, buffer, table);
        }
    }
    wr8(buffer, buf::USER, 0);
    update_thd(desc, q);

    let hostid = rd32(desc, TXDESC_HOSTID);
    if rd16(desc, txdesc::ETHERTYPE) == ETHERTYPE_EAPOL {
        // (the vendor's code waited 2 ms here, interrupts masked, when the
        // station's count of EAPOL frames, +0x29d, was not 0)
        count!(eapol);
        if hostid & 0x8000_0000 != 0 {
            wr32(desc, TXDESC_HOSTID_COPY, hostid);
            // short retry limit 14
            wr32(buffer, buf::MAC2, rd32(buffer, buf::MAC2) & 0xffff_00ff | 0xe00);
        }
    } else if hostid & 0x8000_0000 != 0 {
        wr32(desc, TXDESC_HOSTID_COPY, hostid);
    }
    let short_retry = rd8(CFG_SHORT_RETRY as *mut u8, 0);
    if short_retry != 0 && rd16(desc, txdesc::FLAGS) & txdesc::FLAG_MGMT == 0 && hostid & 0x4000_0000 == 0 {
        wr8(buffer, buf::MAC2 + 1, short_retry);
    }

    let hw = hw_of(desc);
    wr32(hw, hw::MEDIUM_TIME, 0);
    wr32(buffer, buf::PBD, buf::PBD_PATTERN_VALUE);
    wr32(buffer, buf::DESC_A, desc as u32);
    wr32(buffer, buf::DESC_B, desc as u32);
    payload(desc, desc, buffer, q);
}

/// A trial frame: its first step is the trial rate and power (from the
/// station's block of the rate control), its second the table's first; an
/// HE trial rate brings its guard interval and the option bit; no STBC
/// unless the table allows it for trials.
pub unsafe fn trial(desc: *mut u8, buffer: *mut u8, table: *mut u8) {
    let sta = (vendor::STA_INFO_TAB + rd8(desc, txdesc::STAID) as usize * vendor::STA_INFO_SIZE) as *mut u8;
    let rc = rd32(sta, vendor::sta_info::RC_STATE) as *mut u8;
    let rate = rd32(rc, vendor::rc_block::TRIAL_RATE);
    let power = rd32(rc, vendor::rc_block::TRIAL_POWER);
    wr32(buffer, buf::RATE + 4, rd32(table, buf::RATE - buf::TABLE));
    wr32(buffer, buf::POWER + 4, rd32(table, buf::POWER - buf::TABLE));
    wr32(buffer, buf::RATE, rate);
    wr32(buffer, buf::POWER, power);
    if (rate >> 11) & 5 == 5 {
        let gi = if rate & 0x600 == 0x400 { 0x2_0000 } else { 0x1_0000 };
        let p = if rd8(rc, vendor::rc_block::TRIAL_HE_OPTION) == 0 {
            power & 0xfff8_ffff | gi
        } else {
            power & 0xfffc_ffff | gi | 0x4_0000
        };
        wr32(buffer, buf::POWER, p);
    }
    if rd32(table, vendor::policy::FLAGS) & vendor::policy::F_TRIAL_STBC == 0 {
        wr32(buffer, buf::PHY1, rd32(buffer, buf::PHY1) & !buf::PHY1_STBC);
    }
}

/// `txl_buffer_update_thd`: the THD and the PBD pointed at the frame in its
/// buffer. Ours have no header in the THD (`machead_len` 0): the whole frame
/// is in the PBD.
unsafe fn update_thd(desc: *mut u8, _q: u32) {
    let buffer = buffer_of(desc);
    let hw = hw_of(desc);
    let htc = rd8(desc, txdesc::HEAD_LEN_HTC) as u32;
    let machead = rd8(desc, TXDESC_MACHEAD_LEN) as u32;
    let head = rd8(desc, TXDESC_HEAD_LEN) as u32;
    let tail = rd8(desc, TXDESC_TAIL_LEN) as u32;
    let len = rd16(desc, txdesc::PACKET_LEN) as u32;
    let flags = rd32(buffer, buf::FLAGS);
    let start = buffer as u32 + txdesc::BUF_FRAME as u32 - htc;
    let after_header = start + machead;
    wr32(buffer, buf::FLAGS, flags & !2);
    if machead != 0 {
        wr32(hw, hw::DATA_START, start);
        wr32(hw, hw::DATA_END, after_header - 1);
    }
    wr32(buffer, buf::PBD_START, after_header + htc - head);
    wr32(buffer, buf::PBD_END, start + tail + htc + len - 1);
    wr32(buffer, buf::PBD_NEXT, 0);
    wr32(hw, hw::FIRST_PBD, buffer as u32 + buf::PBD as u32);
    wr32(buffer, buf::PBD_CTRL, 0);
    wr32(hw, hw::MAC2, rd32(hw, hw::MAC2) | hw::MAC2_INT);
    let u = umac(desc);
    if flags & 1 == 0 && (u & txdesc::UMAC_WHICH == txdesc::UMAC_WHICH || u & txdesc::UMAC_AMPDU == 0) {
        // (and a count of the vendor's that nothing reads)
        wr32(buffer, buf::FLAGS, flags & !2 | 1);
    }
}

/// `txl_payload_handle`: the frame's header gets what the lower MAC puts there
/// (the sequence number of a non-QoS frame), its THD is completed, and a frame
/// by itself is chained; an A-MPDU's member waits for the A-MPDU to close. `a`
/// and `b` are the same frame.
pub unsafe extern "C" fn payload(a: *mut u8, b: *mut u8, _buffer: *mut u8, q: u32) {
    wr16(a, txdesc::LMAC_STATUS_HI, rd16(a, txdesc::LMAC_STATUS_HI) | LMAC_PREPARED);
    if rd16(b, txdesc::PACKET_LEN) != 0 {
        if !may_aggregate(b) {
            let hdr = header(hw_of(b));
            if q == 4 {
                // the More Data bit of a group frame, for an access point's
                // interface (not ours)
                let vif = (vendor::VIF_INFO_TAB + rd8(b, txdesc::VIF_IDX) as usize * vendor::VIF_INFO_SIZE) as *mut u8;
                let more = rd16(hdr, 0) & 0x2000 != 0;
                let v = rd8(vif, 0xe6);
                wr8(vif, 0xe6, if more { v | 2 } else { v & !2 });
            }
            if rd8(b, txdesc::TID) == 0xff {
                let sn = NON_QOS_SN as *mut u16;
                let seq = rd16(hdr, 22);
                if seq & 0xf == 0 {
                    sn.write_volatile(sn.read_volatile().wrapping_add(1));
                }
                wr16(hdr, 22, seq & 0xf | sn.read_volatile() << 4);
            }
        }
        config_post(b, q);
    }
    if may_aggregate(a) {
        let agg = rd32(a, txdesc::LMAC_AGG_DESC) as *mut u8;
        wr16(agg, agg::STATUS, rd16(agg, agg::STATUS) | agg::STATUS_PREPARED);
        return;
    }
    count!(chained_single);
    let thd = hw_of(a).add(hw::PATTERN);
    chain(thd, thd, q);
}

/// `txl_hwdesc_config_post`: the THD completed from the buffer's copy of the
/// policy table. An A-MPDU's first frame sets up the A-MPDU's header
/// descriptor; a management frame and a data frame by themselves get their
/// acknowledgement policy and, with `rts_en`, protection.
pub unsafe extern "C" fn config_post(desc: *mut u8, _q: u32) {
    let buffer = buffer_of(desc);
    let hw = hw_of(desc);
    let table_copy = buffer as u32 + buf::TABLE as u32;
    let flags = rd16(desc, txdesc::FLAGS);
    let retry = flags & txdesc::FLAG_RETRY != 0;

    if may_aggregate(desc) {
        count!(post_agg);
        if umac(desc) & txdesc::UMAC_WHICH == txdesc::UMAC_FIRST {
            let a = rd32(desc, txdesc::LMAC_AGG_DESC) as *mut u8;
            wr32(a, agg::HDR_POLICY, table_copy);
            let rate = rd32(a, agg::PHY_FLAGS);
            if (rate >> 11) & 5 == 5 {
                let gi = if rate & 0x600 == 0x400 { 0x2_0000 } else { 0x1_0000 };
                let power = rd32(buffer, buf::POWER);
                let p = if rd8(a, agg::RC_BYTE) & 0x20 != 0 {
                    power & 0xfffc_ffff | gi | 0x4_0000
                } else {
                    power & 0xfff8_ffff | gi
                };
                wr32(buffer, buf::POWER, p);
            }
            if rd8(CFG_RTS_EN as *mut u8, 0) != 2 {
                protection(a.add(agg::PHY_FLAGS), buffer.add(buf::POWER));
            }
            wr32(buffer, buf::RATE, rd32(a, agg::PHY_FLAGS));
            wr32(a, agg::HDR_PHY_INFO, rd32(buffer, buf::PHY_INFO));
            wr32(a, agg::HDR_MAC1, rd32(buffer, buf::MAC_INFO) | agg::HDR_MAC1_BA);
            wr32(buffer, buf::PHY1, rd32(buffer, buf::PHY1) | buf::PHY1_SET);
            crate::mem::copy(a.add(agg::POLICY_COPY), buffer.add(buf::TABLE), agg::POLICY_COPY_LEN);
        }
        if retry {
            let hdr = header(hw);
            wr16(hdr, 0, rd16(hdr, 0) | 0x800);
            wr32(hw, hw::MAC1, rd32(hw, hw::MAC1) | hw::MAC1_RETRY);
        }
        return;
    }

    let hdr;
    if flags & txdesc::FLAG_MGMT != 0 {
        count!(post_mgmt);
        hdr = header(hw);
        wr32(hw, hw::MAC2, rd32(hw, hw::MAC2) & !hw::MAC2_AMPDU);
        wr32(hw, hw::POLICY, table_copy);
        wr32(hw, hw::MAC1, if rd8(hdr, 4) & 1 == 0 { hw::MAC1_ACK } else { 0 });
        if !retry {
            wr32(hw, hw::STATUS, 0);
        }
    } else {
        count!(post_data);
        // (the vendor's HT Control strip is left out here)
        wr32(hw, hw::POLICY, table_copy);
        hdr = header(hw);
        let mac1 = rd32(buffer, buf::MAC_INFO) & !hw::MAC1_ACK_MASK;
        wr32(hw, hw::MAC1, if rd8(hdr, 4) & 1 == 0 { mac1 | hw::MAC1_ACK } else { mac1 });
    }
    if retry {
        wr16(hdr, 0, rd16(hdr, 0) | 0x800);
        wr32(hw, hw::MAC1, rd32(hw, hw::MAC1) | hw::MAC1_RETRY);
    }
    let table = rd32(desc, txdesc::BUF_CONTROL) as usize;
    if rd8(CFG_RTS_EN as *mut u8, 0) & 1 != 0
        && rd8(hdr, 4) & 1 == 0
        && table != vendor::POLICY_24G
        && table != vendor::POLICY_NO_CCK
    {
        let mut i = 0;
        while i < 4 {
            protection(buffer.add(buf::RATE + 4 * i), buffer.add(buf::POWER + 4 * i));
            i += 1;
        }
    }
    wr32(hw, hw::PHY_INFO, rd32(buffer, buf::PHY_INFO));
    wr32(buffer, buf::PHY1, rd32(buffer, buf::PHY1) | buf::PHY1_SET);
    protect_long_frame(desc);
}

/// The configuration's power of the legacy rates, a signed byte each (the
/// protection frames' power).
const CFG_LEGACY_POWER: usize = crate::data::place!(config.levels.legacy_24);

/// `txl_agg_set_ampdu_protection`: a rate step gets protection unless it has
/// some: RTS/CTS at a rate chosen from the step's (a legacy one of 2 or 4
/// Mbit/s or of 24 Mbit/s, or none for a slow legacy rate), and the protection
/// frame's power. (The power byte is a signed one of the configuration,
/// shifted into bits 8-15 sign and all, as the vendor's code did.)
unsafe fn protection(rate_at: *mut u8, power_at: *mut u8) {
    let r = rd32(rate_at, 0);
    if r & 0x1_c000 != 0 {
        return;
    }
    let mcs = if r & 0x2000 != 0 { r & 0xf } else { r & 7 };
    let modern = (r >> 11) & 6 != 0;
    let (bits, idx) = if rd8(vendor::CFG_NO_CCK as *mut u8, 0) == 1 {
        if !modern {
            if mcs < 4 { (0x4_0000, 2) } else { (0x8_0000, 4) }
        } else {
            (0x8_0000, 4)
        }
    } else if modern {
        if mcs < 3 { (0x8_0000, 4) } else { (0x10_0000, 8) }
    } else if mcs < 4 {
        (0, 0)
    } else {
        (0x8_0000, 4)
    };
    wr32(rate_at, 0, bits | ((r & 0x1ff) >> 7) << 24 | r & 0xe000_3fff | 0x0400_8000);
    let power = rd8(CFG_LEGACY_POWER as *mut u8, idx) as i8 as i32;
    wr32(power_at, 0, rd32(power_at, 0) & 0xffff_00ff | (power << 8) as u32);
}

/// HE: an interface's limit for a frame without protection (u16, in 32 µs:
/// the TXOP duration RTS threshold of the access point's HE Operation
/// element), and "none".
const V_RTS_DURATION: usize = 0x4c6;
const NO_RTS_DURATION: u32 = 0x3ff;
/// `CFG_RTS_EN`: no protection.
const RTS_NEVER: u8 = 2;

unsafe fn rts_duration(desc: *mut u8) -> Option<u32> {
    let vif = vendor::VIF_INFO_TAB + rd8(desc, txdesc::VIF_IDX) as usize * vendor::VIF_INFO_SIZE;
    let limit = rd16(vif as *mut u8, V_RTS_DURATION) as u32;
    (limit != NO_RTS_DURATION && rd8(CFG_RTS_EN as *mut u8, 0) != RTS_NEVER).then_some(limit)
}

/// A step at an HE rate gets RTS/CTS if `len` bytes take it longer than the
/// limit: as `protection` gives it, or in place of the protection it has. (The
/// vendor's takes every rate for one stream's: with two it reads behind its
/// table.)
unsafe fn protect_long(rate_at: *mut u8, len: u32, limit: u32) {
    let r = rd32(rate_at, 0);
    if (r >> 11) & 5 != 5 {
        return;
    }
    let (mcs, width) = (r & 0xf, (r & 0x1ff) >> 7);
    let streams = ((r >> 4) & 7) + 1;
    let fits = Rate::he(mcs, r >> 9).in_32us(width) * streams;
    if len <= limit.wrapping_sub(1).wrapping_mul(fits) {
        return;
    }
    let r = if r & 0x1_c000 == 0 {
        let at = if mcs < 3 { 0x8_0000 } else { 0x10_0000 };
        at | width << 24 | r & 0xe000_3fff | 0x0400_8000
    } else {
        r & !0x1_c000 | 0x8000
    };
    wr32(rate_at, 0, r);
}

/// The same for a frame by itself, each of its rates.
#[inline(never)]
pub unsafe extern "C" fn protect_long_frame(desc: *mut u8) {
    let Some(limit) = rts_duration(desc) else { return };
    let buffer = rd32(desc, txdesc::BUFFER) as *mut u8;
    let len = rd32(rd32(desc, txdesc::HW_DESC) as *mut u8, hw::FRAME_LEN);
    let mut i = 0;
    while i < 4 {
        protect_long(buffer.add(buf::RATE + 4 * i), len, limit);
        i += 1;
    }
}

/// The same for an A-MPDU, by its first frame: its one rate and its whole
/// length.
#[inline(never)]
pub unsafe extern "C" fn protect_long_ampdu(first: *mut u8) {
    let Some(limit) = rts_duration(first) else { return };
    let a = rd32(first, txdesc::LMAC_AGG_DESC) as *mut u8;
    protect_long(a.add(agg::PHY_FLAGS), rd32(a, agg::HDR_LEN), limit);
}

/// `txl_frame_exchange_chain`: the frame exchange from `first` to `last`
/// (THDs) goes behind the last of queue `q`, or becomes the queue's new head
/// when the hardware has halted the queue. (The vendor's asks whether HE keeps
/// the queue for itself: `hetb`.)
pub unsafe extern "C" fn chain(first: *mut u8, last: *mut u8, q: u32) {
    let tl = txlist(q);
    let prev = rd32(tl, TL_LAST) as *mut u8;
    if prev == first {
        // (the vendor's recoverable assert)
        count!(chain_self);
        log::event("txctl_chain_self", &[q, first as u32]);
        vendor::ke_evt_set(EVT_RESET);
        return;
    }
    let bar = bar_mode();
    if prev.is_null() {
        newhead(first, q);
    } else {
        if !bar && rd32(tl, TL_LAST_IS_AGG) != 0 {
            let agg_thd = rd32(tl, TL_LAST_AGG_THD) as *mut u8;
            wr32(agg_thd, hw::NEXT_EXCHANGE - hw::PATTERN, first as u32);
        } else {
            wr32(prev, hw::NEXT_EXCHANGE - hw::PATTERN, first as u32);
        }
        newtail(q);
    }
    if !bar {
        // the last THD's MAC word 2: an A-MPDU's member, so the exchange
        // was an A-MPDU and its header is the one to chain behind
        if rd32(last, hw::MAC2 - hw::PATTERN) & txdesc::UMAC_AMPDU != 0 {
            wr32(tl, TL_LAST_AGG_THD, first as u32);
            wr32(tl, TL_LAST_IS_AGG, 1);
        } else {
            wr32(tl, TL_LAST_AGG_THD, 0);
            wr32(tl, TL_LAST_IS_AGG, 0);
        }
    }
    wr32(tl, TL_LAST, last as u32);
}

unsafe fn state(q: u32) -> u32 {
    (reg_rd(REG_DMA_STATUS) >> STATE_SHIFT[q as usize]) & 3
}

/// `txl_cntrl_newhead`: the hardware takes `thd` as the head of queue `q`, and
/// the queue's TX timer starts.
pub unsafe extern "C" fn newhead(thd: *mut u8, q: u32) {
    if q >= QUEUES {
        return;
    }
    let i = q as usize;
    if state(q) == ACTIVE {
        if q != 4 {
            let start = reg_rd(REG_TIMER_NOW);
            while state(q) == ACTIVE && reg_rd(REG_TIMER_NOW).wrapping_sub(start) < NEWHEAD_WAIT {}
        }
        if state(q) == ACTIVE {
            // (the vendor's recoverable assert: the MAC is reset)
            count!(head_busy);
            log::event("txctl_head_busy", &[q, reg_rd(REG_DMA_STATUS)]);
            vendor::ke_evt_set(EVT_RESET);
            return;
        }
    }
    count!(new_heads);
    reg_wr(HEAD[i], thd as u32);
    reg_wr(REG_DMA_SET, NEW_HEAD[i]);
    let timeout = rd32(TIMEOUTS as *mut u8, 4 * i);
    reg_wr(REG_TIMER_ABS + 4 * i, reg_rd(REG_TIMER_NOW).wrapping_add(timeout));
    reg_wr(REG_TIMER_CLEAR, 1 << q);
    vendor_critical(|| reg_wr(REG_TIMER_MASK, reg_rd(REG_TIMER_MASK) | 1 << q));
}

/// `txl_cntrl_newtail`: the hardware looks again behind the last frame
/// exchange of queue `q`.
pub unsafe extern "C" fn newtail(q: u32) {
    if q < QUEUES {
        count!(new_tails);
        reg_wr(REG_DMA_SET, NEW_TAIL[q as usize]);
    }
}

/// `txl_cntrl_halt_ac`: queue `q` is stopped, its timer masked.
pub unsafe extern "C" fn halt_ac(q: u32) {
    if q >= QUEUES {
        return;
    }
    let i = q as usize;
    count!(halts);
    vendor_critical(|| reg_wr(REG_TIMER_MASK, reg_rd(REG_TIMER_MASK) & !(1 << q)));
    reg_wr(REG_TIMER_CLEAR, 1 << q);
    reg_wr(REG_DMA_SET, HALT[i]);
    let start = reg_rd(REG_TIMER_NOW);
    while state(q) != 0 {
        if reg_rd(REG_TIMER_NOW).wrapping_sub(start) > HALT_WAIT {
            count!(halt_slow);
            log::event("txctl_halt_slow", &[q, reg_rd(REG_DMA_STATUS)]);
            break;
        }
    }
    reg_wr(REG_DMA_CLEAR, HALT[i]);
}
