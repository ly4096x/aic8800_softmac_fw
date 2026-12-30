// SPDX-License-Identifier: MIT
//! The frames the lower MAC sends by itself: the vendor's `txl_frame`, with `txl_cntrl_push_int`.
//!
//! A pool of four descriptors, each with its buffer (the frame at +0x6c,
//! room for 512 bytes) and its hardware part; the builders the channel code
//! calls (Null, QoS Null, the "proper" one of the two); the push onto queue 5, which postpones a frame for an
//! interface that may not send now; and the confirmation, in thread mode
//! (kernel event 0x20000): the frame's callback gets the hardware's status
//! (bit 23 acknowledged, bit 16 retry limit), the descriptor goes back.
//! The vendor's unicast probe request is not ported; an access point's beacon is
//! `ap.rs`'s, on a descriptor of its own.
//!
//! Left out: the asserts of `vif_mgmt_get_txtype` (an interface without a
//! channel context, or a band "MAX": the vendor's code would stop there;
//! ours counts and takes the table without 802.11b) and of an odd data
//! pointer; the AP's TIM update in the postponement (host flag bit 12,
//! which nothing of ours sets). The proper null keeps the vendor's test of
//! the station's flag bit 5 (HE), not bit 0 (QoS), for a QoS Null.

use crate::mem::{rd16, rd32, rd8, reg_rd, reg_wr, vendor_critical, wr16, wr32, wr8};
use crate::vendor::{self, hostif, policy, sta_info, txdesc, vif_info};
use crate::{log, phy, txagg, txctl};

/// The pool: descriptors (0x64 bytes), their buffers (0x26c), their
/// hardware parts (0x50); the free list and the list of frames done.
const FRAMES: usize = 0x0018_23ac;
pub const FRAME_SIZE: usize = 0x64;
const POOL: usize = 4;
const BUFFERS: usize = 0x0017_5cdc;
const BUFFER_SIZE: usize = 0x26c;
const HWDESCS: usize = 0x0017_49c4;
pub const HWDESC_SIZE: usize = 0x50;
const FREE: usize = 0x0018_9434;
const DONE: usize = 0x0018_943c;
/// The kernel event of frames done.
pub const EVT_DONE: u32 = 0x2_0000;

/// A descriptor (`txdesc` with more): the confirmation callback and its
/// argument, the type (0 the pool's, 1 another's: an AP's beacon), "keep",
/// "postponed".
pub const F_CFM: usize = 0x58;
const F_ENV: usize = 0x5c;
const F_TYPE: usize = 0x60;
const F_POSTPONED: usize = 0x61;
const F_KEEP: usize = 0x62;
const F_TID: usize = 0x1b;
/// In a buffer: the PBD (pattern, and the descriptor twice before it), a
/// word cleared at each use, the policy table (16 words; the first 13 come
/// from a default table), its first power step, the MAC and PHY control
/// words, the frame.
const B_DESC_A: usize = 0x08;
const B_DESC_B: usize = 0x0c;
const B_PBD: usize = 0x10;
const B_PBD_PATTERN: u32 = 0xcafe_fade;
const B_CLEARED: usize = 0x28;
pub const B_TABLE: usize = 0x2c;
const B_TABLE_COPY: usize = 0x34;
const B_RATE: usize = 0x40;
const B_POWER: usize = 0x50;
const B_MAC_INFO: usize = 0x60;
const B_PHY_INFO: usize = 0x64;
pub const B_FRAME: usize = 0x6c;
/// In the hardware part: the confirmation status, the THD (pattern, next
/// exchange, next MPDU, first PBD, data start and end, frame length,
/// lifetime, PHY info, policy, the optional lengths, MAC words 1 and 2,
/// status, medium time).
const HW_THD: usize = 0x0c;
const HW_NEXT_EXCHANGE: usize = 0x10;
const HW_NEXT_MPDU: usize = 0x14;
const HW_FIRST_PBD: usize = 0x18;
const HW_DATA_START: usize = 0x1c;
const HW_DATA_END: usize = 0x20;
const HW_FRAME_LEN: usize = 0x24;
const HW_LIFETIME: usize = 0x28;
const HW_PHY_INFO: usize = 0x2c;
const HW_POLICY: usize = 0x30;
const HW_OPT_LEN: usize = 0x34;
const HW_MAC1: usize = 0x40;
pub const HW_MAC2: usize = 0x44;
const HW_STATUS: usize = 0x48;
const HW_MEDIUM_TIME: usize = 0x4c;
const THD_PATTERN: u32 = 0xcafe_babe;
const MAC1_ACK: u32 = 0x200;
const MAC2_INT: u32 = 0x100;
const MAC2_POS_CLEAR: u32 = 0xff87_ffff;

/// The queue of these frames; the queues' state (`txctl`): the A-MPDU being
/// put together, the frames handed over, "first to download" [I], the
/// exchanges with the hardware.
const QUEUE: u32 = 5;
const TXLIST: usize = 0x0018_91f8;
const TXLIST_SIZE: usize = 0x54;
const TL_TRANSMITTING: usize = 0x0c;
const TL_FIRST_TO_DOWNLOAD: usize = 0x14;
const TL_AGG: usize = 0x2c;
const TL_PPDU_CNT: usize = 0x50;
/// The packet count, and the lower MAC's sequence number for non-QoS
/// frames (`txctl`).
const PKT_COUNT: usize = 0x0018_93f0;
const NON_QOS_SN: usize = 0x0018_93f4;
/// The MAC: the PHY's maximum TX power (low byte OFDM, next DSSS/CCK); the
/// TX interrupt enables.
const REG_MAX_POWER: usize = 0x4032_00a0;
const REG_INT_ENABLE: usize = 0x4032_8080;
const INT_TX: u32 = 0x0008_07c0;
/// "Low power off" is not supported: a flag and the two registers the
/// vendor's code clears then.
const LP_POFF_FLAG: usize = 0x0018_2967;
const REG_LP_A: usize = 0x4058_0010;
const REG_LP_B: usize = 0x4058_0048;
/// The channel context the radio is on, and how far it is (+0x18 above 2:
/// on it) [I]; a station's list of postponed frames.
const CUR_CHAN: usize = 0x0019_1888;
const CUR_CHAN_STATE: usize = 0x18;
const STA_POSTPONED: usize = 0x23c;
/// An interface's stations (a list).
const VIF_STA_LIST: usize = 0xf0;
/// Stations with an entry.
const STATIONS: u8 = 0x24;
const NO_STATION: u8 = 0xff;

/// Frame controls (low byte) and flags of the frames built here.
const FC_NULL: u8 = 0x48;
const FC_QOS_NULL: u8 = 0xc8;
const FC_TO_DS: u8 = 1;
const FC_FROM_DS: u8 = 2;
const LEN_NULL: u32 = 24;
const LEN_QOS_NULL: u32 = 26;
/// The QoS control of the proper null's QoS Null: TID 7.
const PROPER_QOS: u32 = 7;
/// Interface types: station, access point.
const VIF_STA: u8 = 0;
const VIF_AP: u8 = 2;
/// Default tables: 2.4 GHz with 802.11b, without.
const TYPE_24G: u32 = 0;
const TYPE_NO_CCK: u32 = 1;

/// For the host to read out of the chip (`tools/exp-smac.sh txframe`).
#[repr(C)]
struct Seen {
    /// Frames taken from the pool; none free; pushed to the hardware;
    /// postponed (the interface may not send); dropped (no station).
    got: u32,
    none_free: u32,
    pushed: u32,
    postponed: u32,
    dropped: u32,
    /// Done: confirmed (callbacks called), acknowledged, retry limit
    /// reached; kept by their owner; released unsent.
    done: u32,
    callbacks: u32,
    acked: u32,
    retry_limit: u32,
    kept: u32,
    released: u32,
    /// Built: Null, QoS Null (of them the proper null's).
    nulls: u32,
    qos_nulls: u32,
    proper_qos: u32,
    /// An A-MPDU of the queue closed first; low power off seen; an
    /// interface without a usable channel context (the vendor's assert).
    agg_closed: u32,
    lp_poff: u32,
    no_band: u32,
}

#[used]
static mut SEEN: Seen = Seen {
    got: 0,
    none_free: 0,
    pushed: 0,
    postponed: 0,
    dropped: 0,
    done: 0,
    callbacks: 0,
    acked: 0,
    retry_limit: 0,
    kept: 0,
    released: 0,
    nulls: 0,
    qos_nulls: 0,
    proper_qos: 0,
    agg_closed: 0,
    lp_poff: 0,
    no_band: 0,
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

unsafe fn station(idx: usize) -> *mut u8 {
    (vendor::STA_INFO_TAB + idx * vendor::STA_INFO_SIZE) as *mut u8
}

unsafe fn interface(idx: usize) -> *mut u8 {
    (vendor::VIF_INFO_TAB + idx * vendor::VIF_INFO_SIZE) as *mut u8
}

unsafe fn copy6(dst: *mut u8, src: *mut u8) {
    let mut i = 0;
    while i < 6 {
        wr8(dst, i, rd8(src, i));
        i += 1;
    }
}

/// `txl_frame_init_desc`: a descriptor with its buffer and hardware part; and policy
/// table, of type 1: not the pool's, its owner gets it back by the confirmation.
#[inline(never)]
pub unsafe extern "C" fn init_desc(f: *mut u8, b: *mut u8, hw: *mut u8, table: *mut u8) {
    let mut j = 0;
    while j < FRAME_SIZE {
        wr32(f, j, 0);
        j += 4;
    }
    wr32(f, txdesc::BUF_CONTROL, table as u32);
    wr32(f, txdesc::BUFFER, b as u32);
    wr32(f, txdesc::HW_DESC, hw as u32);
    wr32(hw, HW_OPT_LEN, 0);
    wr32(hw, HW_OPT_LEN + 4, 0);
    wr32(hw, HW_THD, THD_PATTERN);
    wr32(table, 0, policy::PATTERN_VALUE);
    wr8(f, F_TYPE, 1);
    wr32(hw, HW_LIFETIME, 0);
    wr32(hw, HW_OPT_LEN + 8, 0);
    wr32(hw, HW_DATA_START, b.add(B_FRAME) as u32);
}

/// The next number of the lower MAC's own frames.
pub unsafe fn sequence_number() -> u16 {
    let sn = (NON_QOS_SN as *mut u16).read_volatile().wrapping_add(1);
    (NON_QOS_SN as *mut u16).write_volatile(sn);
    sn
}

/// `txl_frame_init`: the pool (with `reset`, descriptors postponed on a
/// station's list stay where they are), and the two default policy tables.
pub unsafe extern "C" fn init(reset: u32) {
    vendor::co_list_init(FREE as *mut u8);
    vendor::co_list_init(DONE as *mut u8);
    let mut i = 0;
    while i < POOL {
        let f = (FRAMES + i * FRAME_SIZE) as *mut u8;
        let b = (BUFFERS + i * BUFFER_SIZE) as *mut u8;
        let hw = (HWDESCS + i * HWDESC_SIZE) as *mut u8;
        if reset == 0 || rd8(f, F_POSTPONED) == 0 {
            init_desc(f, b, hw, b.add(B_TABLE));
            wr8(f, F_TYPE, 0);
            wr32(b, B_MAC_INFO, 0);
            wr32(b, B_PHY_INFO, 0);
            vendor::co_list_push_back(FREE as *mut u8, f);
        }
        i += 1;
    }
    // the default tables: as the rate control's, at 1 Mbit/s (2.4 GHz) or
    // 6 Mbit/s; their first power step comes with each frame
    let phy = reg_rd(vendor::REG_PHY_VERSION);
    let chains = ((phy & 0xff) >> 4).wrapping_sub(1) & 0xff;
    let antennas = ((1u32 << ((chains + 1) & 0xff)) - 1) & 0xff;
    for (table, rate) in [(vendor::POLICY_24G, 0x400u32), (vendor::POLICY_NO_CCK, 4)] {
        let t = table as *mut u8;
        wr32(t, policy::PATTERN, policy::PATTERN_VALUE);
        wr32(t, policy::PHY1, chains << 14);
        wr32(t, policy::PHY2, antennas);
        wr32(t, policy::MAC1, 0);
        wr32(t, policy::MAC2, policy::MAC2_VALUE);
        wr32(t, policy::RATE, rate);
        for at in [0x18, 0x1c, 0x20, 0x28, 0x2c, 0x30, 0x34, 0x38, 0x3c] {
            wr32(t, at, 0);
        }
    }
}

/// `txl_frame_get` (with `txl_frame_prepare`): a frame of the pool for `len`
/// bytes, with the default table of `kind` (0 2.4 GHz, 1 without 802.11b, else
/// the frame's own) and the PHY's maximum power; null when none is free.
pub unsafe extern "C" fn get(kind: u32, len: u32) -> *mut u8 {
    let f = vendor_critical(|| vendor::co_list_pop_front(FREE as *mut u8));
    if f.is_null() {
        count!(none_free);
        log::event("txframe_none_free", &[kind, len]);
        return f;
    }
    count!(got);
    prepare(f, kind, len);
    f
}

/// The descriptor `f` made ready for a frame of `len` bytes: see `get`.
pub unsafe fn prepare(f: *mut u8, kind: u32, len: u32) {
    let b = rd32(f, txdesc::BUFFER) as *mut u8;
    let hw = rd32(f, txdesc::HW_DESC) as *mut u8;
    wr32(hw, HW_DATA_END, rd32(hw, HW_DATA_START).wrapping_add(len).wrapping_sub(1));
    wr32(hw, HW_FRAME_LEN, len + 4);
    wr32(hw, HW_FIRST_PBD, 0);
    let src = match kind {
        TYPE_24G => vendor::POLICY_24G as *mut u8,
        TYPE_NO_CCK => vendor::POLICY_NO_CCK as *mut u8,
        _ => b.add(B_TABLE),
    };
    let mut i = 0;
    while i < B_TABLE_COPY {
        wr32(b, B_TABLE + i, rd32(src, i));
        i += 4;
    }
    let p = reg_rd(REG_MAX_POWER);
    let rate = rd32(b, B_RATE);
    let power = if rate & 0x7c == 0 && (rate >> 11) & 6 == 0 {
        // DSSS/CCK
        p & 0xff00 | (p & 0xffff) >> 8
    } else {
        (p & 0xff) << 8 | p & 0xff
    };
    wr32(b, B_POWER, power);
    wr32(hw, HW_PHY_INFO, 0);
    wr32(hw, HW_POLICY, b.add(B_TABLE) as u32);
    wr32(hw, HW_MAC2, 0);
    wr32(f, F_CFM, 0);
    wr32(f, F_ENV, 0);
    wr32(b, B_CLEARED, 0);
    wr16(f, txdesc::LMAC_STATUS_HI, 0);
}

/// `vif_mgmt_get_txtype`, as the builders have it: the table without
/// 802.11b unless the interface is on 2.4 GHz and may use it.
pub unsafe fn kind_of(vif: *mut u8) -> u32 {
    let ctxt = rd32(vif, vif_info::CHAN_CTXT) as *mut u8;
    if ctxt.is_null() || rd8(ctxt, vendor::CHAN_CTXT_BAND) == 2 {
        count!(no_band);
        return TYPE_NO_CCK;
    }
    (rd8(vif, vif_info::P2P) != 0 || rd8(ctxt, vendor::CHAN_CTXT_BAND) != 0) as u32
}

/// `txl_frame_push`: a frame built in a pool buffer goes to queue `q`.
pub unsafe extern "C" fn push(f: *mut u8, q: u32) -> u32 {
    let b = rd32(f, txdesc::BUFFER) as *mut u8;
    let hw = rd32(f, txdesc::HW_DESC) as *mut u8;
    let phy_info = rd32(hw, HW_PHY_INFO);
    wr32(hw, HW_MAC2, rd32(hw, HW_MAC2) & MAC2_POS_CLEAR);
    wr32(hw, HW_NEXT_EXCHANGE, 0);
    wr32(hw, HW_NEXT_MPDU, 0);
    let addr1 = rd32(hw, HW_DATA_START) as *mut u8;
    wr32(hw, HW_STATUS, 0);
    let mac1 = if rd8(addr1, 4) & 1 == 0 { MAC1_ACK } else { 0 };
    wr32(hw, HW_MAC1, mac1);
    wr32(b, B_MAC_INFO, mac1);
    wr32(b, B_PHY_INFO, phy_info);
    push_int(f, q)
}

/// The vendor's "is on channel": an authentication, deauthentication or
/// (re)association request of a station interface goes only while the radio is
/// on the interface's channel. (None of our frames is one: they come from the
/// host, not from here.)
unsafe fn on_channel(desc: *mut u8) -> bool {
    let vif = interface(rd8(desc, txdesc::VIF_IDX) as usize);
    if rd8(vif, vif_info::TYPE) != VIF_STA || rd8(desc, txdesc::STAID) >= STATIONS || rd16(desc, txdesc::PACKET_LEN) != 0 {
        return true;
    }
    let fc = rd16(rd32(desc, txdesc::BUFFER) as *mut u8, B_FRAME);
    let b = fc as u8;
    let cur = rd32(CUR_CHAN as *mut u8, 0) as *mut u8;
    let ctxt = rd32(vif, vif_info::CHAN_CTXT) as *mut u8;
    if (b == 0xc0 || b == 0xb0 || fc & 0xdf == 0) && !cur.is_null() && rd8(cur, CUR_CHAN_STATE) > 2 && !ctxt.is_null() {
        return cur == ctxt;
    }
    true
}

/// `txl_cntrl_push_int`: one of the firmware's own frames (or a postponed one
/// sent again) goes to the hardware on queue `q`; postponed while its
/// interface may not send, or dropped when it has no station. Returns 0 when
/// it was dropped.
pub unsafe extern "C" fn push_int(desc: *mut u8, q: u32) -> u32 {
    let vif_idx = rd8(desc, txdesc::VIF_IDX) as usize;
    let vif = interface(vif_idx);
    let hw = rd32(desc, txdesc::HW_DESC) as *mut u8;
    if txctl::tx_check(vif) == 0 || !on_channel(desc) {
        if rd8(desc, txdesc::STAID) == NO_STATION {
            count!(dropped);
            release(desc, 0);
            return 0;
        }
        count!(postponed);
        postpone(desc, q);
        return 1;
    }
    count!(pushed);
    wr32(hw, HW_MAC2, rd32(hw, HW_MAC2) | MAC2_INT);
    let tl = txlist(q);
    vendor_critical(|| {
        wr8(tl, TL_PPDU_CNT, rd8(tl, TL_PPDU_CNT).wrapping_add(1));
        if rd32(tl, TL_AGG) != 0 {
            count!(agg_closed);
            txagg::finish(q);
        }
        if rd32(tl, TL_FIRST_TO_DOWNLOAD) == 0 {
            let b = rd32(desc, txdesc::BUFFER) as *mut u8;
            wr32(b, B_PBD, B_PBD_PATTERN);
            wr32(b, B_DESC_A, desc as u32);
            wr32(b, B_DESC_B, desc as u32);
        }
        vendor::co_list_push_back(tl.add(TL_TRANSMITTING), desc);
        let count = PKT_COUNT as *mut u32;
        count.write_volatile(count.read_volatile().wrapping_add(1));
        // (with the lower MAC's power-save interface set, a wake-up request
        // to the MAC and the interface's last TX time here: it
        // is never set since)
        let lp = hostif::LOW_POWER as *mut u8;
        if rd8(lp, 0) == 2 && reg_rd(REG_INT_ENABLE) & INT_TX == 0 {
            // ("lp_level=poff not support")
            count!(lp_poff);
            if rd8(LP_POFF_FLAG as *mut u8, 0) != 0 {
                reg_wr(REG_LP_A, reg_rd(REG_LP_A) & 0xffff_fff7);
                reg_wr(REG_LP_B, reg_rd(REG_LP_B) & 0xffff_fff0);
                wr8(LP_POFF_FLAG as *mut u8, 0, 0);
            }
        }
    });
    vendor_critical(|| wr16(desc, txdesc::LMAC_STATUS_HI, rd16(desc, txdesc::LMAC_STATUS_HI) | 1));
    wr32(hw, HW_MEDIUM_TIME, 0);
    let b = rd32(desc, txdesc::BUFFER) as *mut u8;
    vendor_critical(|| txctl::payload(desc, desc, b, q));
    1
}

/// `txl_cntrl_postpone`: the frame waits on its station's list until its
/// interface may send again (it is pushed then, or the station's reset
/// releases it with its callback).
unsafe fn postpone(desc: *mut u8, q: u32) {
    wr8(desc, F_TID, q as u8);
    wr8(desc, F_POSTPONED, 1);
    let sta = station(rd8(desc, txdesc::STAID) as usize);
    vendor::co_list_push_back(sta.add(STA_POSTPONED), desc);
}

/// `txl_frame_cfm`: the hardware is done with a frame (from the TX interrupt,
/// the flushes, HE): it is confirmed in thread mode.
pub unsafe extern "C" fn cfm(f: *mut u8) {
    vendor::co_list_push_back(DONE as *mut u8, f);
    vendor::ke_evt_set(EVT_DONE);
}

/// `txl_frame_release`: a frame goes back unsent; with `postponed`, its
/// callback hears "not sent" (status 0).
pub unsafe extern "C" fn release(f: *mut u8, postponed: u32) {
    count!(released);
    if rd8(f, F_TYPE) == 0 {
        vendor::co_list_push_back(FREE as *mut u8, f);
    }
    let cb = rd32(f, F_CFM);
    if postponed != 0 && cb != 0 {
        let cb: unsafe extern "C" fn(u32, u32) = core::mem::transmute(cb as usize);
        cb(rd32(f, F_ENV), 0);
    }
}

/// `txl_frame_evt`, the handler of kernel event 0x20000: each frame done is
/// confirmed to its owner with the hardware's status.
pub unsafe extern "C" fn evt() {
    vendor::ke_evt_clear(EVT_DONE);
    loop {
        let f = vendor_critical(|| {
            let f = vendor::co_list_pop_front(DONE as *mut u8);
            if !f.is_null() {
                let count = PKT_COUNT as *mut u32;
                count.write_volatile(count.read_volatile().wrapping_sub(1));
            }
            f
        });
        if f.is_null() {
            return;
        }
        count!(done);
        let status = rd32(rd32(f, txdesc::HW_DESC) as *mut u8, HW_STATUS);
        if status & txdesc::cfm::ST_SUCCESS != 0 {
            count!(acked);
        }
        if status & txdesc::cfm::ST_RETRY_LIMIT != 0 {
            count!(retry_limit);
        }
        let cb = rd32(f, F_CFM);
        let mut back = true;
        if cb != 0 {
            count!(callbacks);
            let cb: unsafe extern "C" fn(u32, u32) = core::mem::transmute(cb as usize);
            cb(rd32(f, F_ENV), status);
            if rd8(f, F_KEEP) != 0 {
                count!(kept);
                wr8(f, F_KEEP, 0);
                back = false;
            }
        }
        if back && rd8(f, F_TYPE) == 0 {
            vendor::co_list_push_back(FREE as *mut u8, f);
        }
    }
}

/// The station's peer address (+0x26) and the interface's own, as a frame
/// header's addresses; and the frame's interface and station.
unsafe fn address(frame: *mut u8, sta: *mut u8, vif: *mut u8, to_ds: bool) {
    let peer = sta.add(STA_MAC);
    let own = vif.add(vif_info::MAC_ADDR);
    wr8(frame, 2, 0);
    wr8(frame, 3, 0);
    copy6(frame.add(4), peer);
    copy6(frame.add(10), own);
    copy6(frame.add(16), if to_ds { peer } else { own });
}

/// A station's MAC address.
const STA_MAC: usize = 0x26;

/// `txl_frame_send_null_frame`: a Null frame to station `sta_idx` (from a
/// station interface ToDS, from an AP FromDS), numbered by the lower MAC;
/// `cfm(env, status)` when done. Returns 1 when no frame was free.
pub unsafe extern "C" fn send_null(sta_idx: u32, cfm: u32, env: u32) -> u32 {
    let sta = station(sta_idx as usize);
    let vif_idx = rd8(sta, sta_info::VIF_IDX);
    let vif = interface(vif_idx as usize);
    let f = get(kind_of(vif), LEN_NULL);
    if f.is_null() {
        return 1;
    }
    count!(nulls);
    phy::frame_power(vif, f);
    let frame = (rd32(f, txdesc::BUFFER) as *mut u8).add(B_FRAME);
    let ap = rd8(vif, vif_info::TYPE) == VIF_AP;
    wr8(frame, 0, FC_NULL);
    wr8(frame, 1, if ap { FC_FROM_DS } else { FC_TO_DS });
    address(frame, sta, vif, !ap);
    wr16(frame, 22, sequence_number().wrapping_mul(16));
    finish_build(f, cfm, env, vif_idx, sta_idx);
    0
}

/// `txl_frame_send_qosnull_frame`: a QoS Null frame with QoS control `qos`
/// (from a station interface ToDS, else FromDS).
pub unsafe extern "C" fn send_qos_null(sta_idx: u32, qos: u32, cfm: u32, env: u32) -> u32 {
    let sta = station(sta_idx as usize);
    let vif_idx = rd8(sta, sta_info::VIF_IDX);
    let vif = interface(vif_idx as usize);
    let f = get(kind_of(vif), LEN_QOS_NULL);
    if f.is_null() {
        return 1;
    }
    count!(qos_nulls);
    phy::frame_power(vif, f);
    let frame = (rd32(f, txdesc::BUFFER) as *mut u8).add(B_FRAME);
    let sta_vif = rd8(vif, vif_info::TYPE) == VIF_STA;
    wr8(frame, 0, FC_QOS_NULL);
    wr8(frame, 1, if sta_vif { FC_TO_DS } else { FC_FROM_DS });
    address(frame, sta, vif, sta_vif);
    wr16(frame, 24, qos as u16);
    wr8(frame, 22, 0);
    wr8(frame, 23, 0);
    finish_build(f, cfm, env, vif_idx, sta_idx);
    0
}

unsafe fn finish_build(f: *mut u8, cfm: u32, env: u32, vif_idx: u8, sta_idx: u32) {
    wr32(f, F_CFM, cfm);
    wr32(f, F_ENV, env);
    wr8(f, txdesc::VIF_IDX, vif_idx);
    wr8(f, txdesc::STAID, sta_idx as u8);
    push(f, QUEUE);
}

/// `txl_frame_send_proper_null_frame`: a QoS Null (TID 7) to a station with
/// the HE flag, else a Null (the vendor's test, bit 5).
pub unsafe extern "C" fn send_proper_null(sta_idx: u32, cfm: u32, env: u32) -> u32 {
    if rd32(station(sta_idx as usize), sta_info::FLAGS) & sta_info::F_HE != 0 {
        count!(proper_qos);
        send_qos_null(sta_idx, PROPER_QOS, cfm, env)
    } else {
        send_null(sta_idx, cfm, env)
    }
}

/// The frames that waited for interface `vif` to be able to
/// send are pushed, station by station, as long as it may (a station
/// interface's: an access point's power save looked at each frame first).
pub unsafe fn repush_postponed(vif: *mut u8) {
    let mut sta = rd32(vif, VIF_STA_LIST) as *mut u8;
    while !sta.is_null() {
        loop {
            let f = rd32(sta, STA_POSTPONED) as *mut u8;
            if f.is_null() || txctl::tx_check(vif) == 0 || !on_channel(f) {
                break;
            }
            vendor::co_list_pop_front(sta.add(STA_POSTPONED));
            wr8(f, F_POSTPONED, 0);
            push_int(f, rd8(f, F_TID) as u32);
        }
        sta = rd32(sta, 0) as *mut u8;
    }
}

/// At the end of a MAC reset: every interface's.
pub unsafe fn repush_all() {
    let mut vif = rd32(vendor::VIF_LIST as *mut u8, 0) as *mut u8;
    while !vif.is_null() {
        repush_postponed(vif);
        vif = rd32(vif, 0) as *mut u8;
    }
}
