// SPDX-License-Identifier: MIT
//! The lower MAC's TX initialisation, reset and flushes, the TX timeouts, and
//! TX pause and resume.
//!
//! The initialisation (`txl_init` [I], from the MM reset handler) sets up the
//! A-MPDU descriptors, the host's TX descriptors, the stations' policy tables,
//! the confirmation lists, the lower MAC's own frames, HE (`hetb`) and the
//! queues. The reset (`txl_reset`, from the MAC reset event and the MM reset
//! handler) confirms every frame the lower MAC still has as done by software,
//! rebuilds the lists, and hands the host frames the layer above wants again
//! back to it; the sequence number of non-QoS frames survives it. A flush
//! confirms a list's frames that way; `flush_ac` does it for a queue and stops
//! its timer.
//!
//! Unlike the vendor's, a reset does not take a frame for sent that the peer
//! waits for (`awaited`): it goes out again.
//!
//! For a reset under traffic (the quick check), `RESET_REQUEST` is a word
//! the host writes 1 to (`tools/exp-smac.sh reset`): the TX scheduler sets
//! the MAC reset event when it finds it.

use crate::mem::{rd16, rd32, rd8, reg_rd, reg_wr, vendor_critical, wr16, wr32, wr8};
use crate::vendor::{self, hostif, policy, sta_info, txdesc, vif_info};
use crate::{ba, hetb, log, pktmem, tx, txagg, txcfm, txctl, txframe};

/// The queues' state (six of 0x54 bytes, then the packet count, the
/// sequence number of non-QoS frames, the reset flag, "TX paused", the
/// bitmap of stations waiting for their window): 0x208 bytes.
const TXLIST: usize = 0x0018_91f8;
const TXLIST_SIZE: usize = 0x54;
const TXLIST_ALL: usize = 0x208;
const TL_LAST: usize = 0x00;
const TL_TRANSMITTING: usize = 0x0c;
const TL_FIRST_TO_DOWNLOAD: usize = 0x14;
const TL_STATE: usize = 0x1a;
const TL_AGGREGATES: usize = 0x1c;
const TL_AWAITED: usize = 0x24;
const TL_PREVIOUS: usize = 0x28;
const TL_PPDU_CNT: usize = 0x50;
const NON_QOS_SN: usize = 0x0018_93f4;
const RESET_FLAG: usize = 0x0018_93f6;
const PKT_COUNT: usize = 0x0018_93f0;
/// The confirmation lists (five), and their kernel events.
const CFM_LISTS: usize = 0x0018_940c;
const CFM_LISTS_SIZE: usize = 0x28;
const EVT_CFM_ALL: u32 = 0x1_f000;
/// The TX timeouts (six u32, µs), the configuration's defaults for queues
/// 0-3 and its values for queues 4 and 5 (ms).
const TIMEOUTS: usize = 0x0018_91e0;
const TIMEOUT_DEFAULTS: usize = 0x0018_2938;
const TIMEOUT_Q4: usize = 0x0018_2948;
const TIMEOUT_Q5: usize = 0x0018_294c;
/// The per-queue buffer state of the vendor's `txl_buffer` [I] (0x24 bytes a
/// queue), and its list that nothing reads.
const BUFFER_QUEUES: usize = 0x0018_9104;
const BUFFER_QUEUE_SIZE: usize = 0x24;
const BUFFER_LISTS: usize = 0x0018_91b8;
/// The host's TX descriptors: their free list, pointers to the descriptor
/// array and to their hardware parts' array, and the configuration (a
/// pointer; +8: the count, less one).
const DESC_FREE: usize = 0x0018_23a4;
const DESC_ARRAY_PTR: usize = 0x0018_9100;
const HWDESC_ARRAY_PTR: usize = 0x0017_724c;
const FRAMES: usize = crate::data::place!(config.host.counts) + 6;
const DESC_SIZE: usize = 0x58;
const HWDESC_SIZE: usize = 0x50;
/// The policy tables of the stations (32), and four more [I: the
/// interfaces'], 0x40 bytes each.
const STA_TABLES: usize = 0x0017_4144;
const STA_TABLES_END: usize = 0x0017_4944;
const OTHER_TABLES: usize = 0x0017_4044;
const TABLE_SIZE: usize = 0x40;
/// The PHY's maximum TX power (low byte: OFDM).
const REG_MAX_POWER: usize = 0x4032_00a0;
/// The MAC's timer, the queues' TX timers, their event clear and mask.
const REG_TIMER_NOW: usize = 0x4032_0120;
const REG_TIMER_ABS: usize = 0x4032_0128;
const REG_TIMER_CLEAR: usize = 0x4032_8088;
const REG_TIMER_MASK: usize = 0x4032_808c;
/// In the hardware part: the confirmation's status; done by software, an
/// A-MPDU member's "last", acknowledged.
const HW_CFM_STATUS: usize = 0x04;
const ST_DONE: u32 = 0x8000_0000;
const ST_DONE_SW: u32 = 0x4000_0000;
const ST_AMPDU_FLUSHED: u32 = 0x7c00_0000;
const ST_ACKED: u32 = 0x0080_0000;
/// The kernel event of a reset of the MAC.
const EVT_RESET: u32 = 0x8000_0000;
const QUEUES: u32 = 5;

/// The host writes 1 here for a MAC reset (`tools/exp-smac.sh reset`).
#[used]
static mut RESET_REQUEST: u32 = 0;

/// For the host to read out of the chip (`tools/exp-smac.sh txreset`).
#[repr(C)]
struct Seen {
    /// Initialisations, resets, resets the host asked for; flushes of a
    /// list, of a queue; frames flushed: the host's, the lower MAC's own;
    /// the host's handed back to be sent again; a host frame on queue 5
    /// (the vendor's assert).
    inits: u32,
    resets: u32,
    requested: u32,
    flushes: u32,
    queue_flushes: u32,
    flushed_host: u32,
    flushed_own: u32,
    again: u32,
    hiq_host: u32,
    /// TX paused, resumed; timeouts set.
    pauses: u32,
    resumes: u32,
    timeouts: u32,
    /// Host frames kept by a reset, to go out again.
    kept: u32,
}

#[used]
static mut SEEN: Seen = Seen {
    inits: 0,
    resets: 0,
    requested: 0,
    flushes: 0,
    queue_flushes: 0,
    flushed_host: 0,
    flushed_own: 0,
    again: 0,
    hiq_host: 0,
    pauses: 0,
    resumes: 0,
    timeouts: 0,
    kept: 0,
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

unsafe fn zero(p: *mut u8, len: usize) {
    let mut i = 0;
    while i < len {
        wr32(p, i, 0);
        i += 4;
    }
}

/// From the TX scheduler: a reset the host asked for.
pub unsafe fn poll_request() {
    let r = &raw mut RESET_REQUEST;
    if r.read_volatile() != 0 {
        r.write_volatile(0);
        count!(requested);
        log::event("txreset_requested", &[]);
        vendor::ke_evt_set(EVT_RESET);
    }
}

/// The queues 0-4 empty, as the initialisation and the reset leave them.
unsafe fn queues_init() {
    let mut q = 0;
    while q < QUEUES {
        let tl = txlist(q);
        vendor::co_list_init(tl.add(TL_TRANSMITTING));
        wr32(tl, TL_LAST, 0);
        wr8(tl, TL_STATE, 0);
        wr8(tl, TL_PPDU_CNT, 0);
        wr32(tl, TL_AWAITED, 0);
        wr32(tl, TL_PREVIOUS, 0);
        vendor::co_list_init(tl.add(TL_AGGREGATES));
        q += 1;
    }
}

/// `txl_cfm_init`: the confirmation lists empty.
unsafe fn cfm_init() {
    zero(CFM_LISTS as *mut u8, CFM_LISTS_SIZE);
    let mut ac = 0;
    while ac < QUEUES as usize {
        vendor::co_list_init((CFM_LISTS + 8 * ac) as *mut u8);
        ac += 1;
    }
}

/// `tx_txdesc_init`: the host's TX descriptors, each with its hardware part,
/// on their free list.
pub unsafe extern "C" fn txdesc_init() {
    vendor::co_list_init(DESC_FREE as *mut u8);
    let descs = rd32(DESC_ARRAY_PTR as *mut u8, 0) as *mut u8;
    let hws = rd32(HWDESC_ARRAY_PTR as *mut u8, 0);
    if descs.is_null() || hws == 0 {
        // (the vendor's assert)
        log::event("txreset_no_descs", &[descs as u32, hws]);
        return;
    }
    let count = rd16(FRAMES as *mut u8, 0) as usize;
    zero(descs, (count + 1) * DESC_SIZE);
    let mut i = 0;
    while i <= count {
        let d = descs.add(i * DESC_SIZE);
        wr32(d, txdesc::HW_DESC, hws + (i * HWDESC_SIZE) as u32);
        vendor::co_list_push_back(DESC_FREE as *mut u8, d);
        i += 1;
    }
}

/// `tx_txdesc_get`: a free TX descriptor of the host's (there is one for every
/// data block; null, the vendor's assert, when none is).
pub unsafe extern "C" fn txdesc_get() -> *mut u8 {
    let d = vendor_critical(|| vendor::co_list_pop_front(DESC_FREE as *mut u8));
    if d.is_null() {
        log::event("txreset_no_txdesc", &[]);
    }
    d
}

/// The policy tables' constant words: the PHY's chains and antennas, MAC word
/// 2, the maximum OFDM power in every step (the stations') or the first (the
/// others), the MAC and PHY control words.
unsafe fn tables_init() {
    let phy = reg_rd(vendor::REG_PHY_VERSION);
    let chains = ((phy & 0xff) >> 4).wrapping_sub(1) & 0xff;
    let antennas = ((1u32 << ((chains + 1) & 0xff)) - 1) & 0xff;
    let p = reg_rd(REG_MAX_POWER) & 0xff;
    let power = p << 8 | p;
    let mut t = STA_TABLES;
    while t < STA_TABLES_END {
        table(t as *mut u8, chains, antennas, [power; 4], 0x2200);
        t += TABLE_SIZE;
    }
    let mut t = OTHER_TABLES;
    while t < STA_TABLES {
        table(t as *mut u8, chains, antennas, [power, 0, 0, 0], 0);
        t += TABLE_SIZE;
    }
}

unsafe fn table(t: *mut u8, chains: u32, antennas: u32, power: [u32; 4], mac_info: u32) {
    wr32(t, policy::PATTERN, policy::PATTERN_VALUE);
    wr32(t, policy::PHY1, chains << 14);
    wr32(t, policy::PHY2, antennas);
    wr32(t, policy::MAC1, 0);
    wr32(t, policy::MAC2, policy::MAC2_VALUE);
    let mut i = 0;
    while i < 4 {
        wr32(t, policy::RATE + 4 * i, 0);
        wr32(t, policy::POWER + 4 * i, power[i]);
        i += 1;
    }
    wr32(t, policy::MAC_INFO, mac_info);
    wr32(t, policy::PHY_INFO, 0x3f_0000);
}

/// The lower MAC's TX initialisation.
pub unsafe extern "C" fn init() {
    count!(inits);
    txagg::init_descs();
    txdesc_init();
    tables_init();
    cfm_init();
    txframe::init(0);
    hetb::init();
    zero(TXLIST as *mut u8, TXLIST_ALL);
    queues_init();
    let q5 = txlist(5);
    vendor::co_list_init(q5.add(TL_TRANSMITTING));
    wr32(q5, TL_AWAITED, 0);
    wr32(q5, TL_PREVIOUS, 0);
    wr32(q5, TL_LAST, 0);
    wr8(q5, TL_STATE, 0);
    wr8(q5, TL_PPDU_CNT, 0);
    vendor::co_list_init(q5.add(TL_AGGREGATES));
    wr16(NON_QOS_SN as *mut u8, 0, 0);
}

/// `txl_cfm_flush`: every frame of `list` is confirmed as done by software
/// (the host's as acknowledged, so that their Block Ack windows move on); one
/// the layer above wants again goes on `repush`.
pub unsafe extern "C" fn flush(ac: u32, list: *mut u8, repush: *mut u8) {
    count!(flushes);
    loop {
        let d = vendor::co_list_pop_front(list);
        if d.is_null() {
            break;
        }
        flushed_status(d);
        if rd16(d, txdesc::PACKET_LEN) == 0 {
            count!(flushed_own);
            txframe::cfm(d);
            continue;
        }
        flush_host(ac, d, repush);
    }
    txframe::evt();
}

/// A flushed frame's status: an A-MPDU member's "flushed", else "done by
/// software" unless the hardware had done it.
unsafe fn flushed_status(d: *mut u8) {
    let hw = rd32(d, txdesc::HW_DESC) as *mut u8;
    if rd32(d, txdesc::LMAC_AGG_DESC) != 0 {
        wr32(hw, HW_CFM_STATUS, ST_AMPDU_FLUSHED);
    } else if rd32(hw, HW_CFM_STATUS) & ST_DONE == 0 {
        wr32(hw, HW_CFM_STATUS, ST_DONE_SW);
    }
}

/// Is a host frame one that the peer waits for? A frame under a Block Ack agreement has a
/// number, and the peer keeps back everything behind a number it has not got: one was seen to for
/// 256 ms, the answers to the traffic the other way among it.
/// Not when nobody would send it: the interface is not in use, or the station is not there
/// or on its way out (as `txcfm` asks before it sends a frame again).
unsafe fn awaited(d: *mut u8) -> bool {
    let flags = rd16(d, txdesc::FLAGS);
    let (vif, sta) = (rd8(d, txdesc::VIF_IDX) as usize, rd8(d, txdesc::STAID) as usize);
    if flags & txdesc::FLAG_UNDER_BA == 0
        || flags & txdesc::FLAG_MGMT != 0
        || ba::time_past(rd16(d, txdesc::EXPIRY) as u32) != 0
        || vif >= vendor::VIF_MAX
        || sta >= vendor::STA_MAX
    {
        return false;
    }
    let vif = (vendor::VIF_INFO_TAB + vif * vendor::VIF_INFO_SIZE) as *mut u8;
    let sta = (vendor::STA_INFO_TAB + sta * vendor::STA_INFO_SIZE) as *mut u8;
    rd8(vif, vif_info::ACTIVE) != 0 && rd8(sta, sta_info::VALID) != 0 && rd8(sta, sta_info::LEAVING) == 0
}

/// A host frame flushed: acknowledged, confirmed to the host if it asked,
/// its bytes off the count, its buffer freed, confirmed to the layer above
/// (`tx::cfm` with "flushing"), released or handed back.
unsafe fn flush_host(ac: u32, d: *mut u8, repush: *mut u8) {
    count!(flushed_host);
    let hw = rd32(d, txdesc::HW_DESC) as *mut u8;
    if !repush.is_null() && awaited(d) {
        // a reset of the MAC: it goes out again, in its order, whether it had gone out or
        // not (the vendor's took it for sent). One that arrives twice the peer knows by its
        // number.
        count!(kept);
        wr16(d, txdesc::FLAGS, rd16(d, txdesc::FLAGS) & !txdesc::FLAG_TRIAL);
        txcfm::again(d, hw, ac);
        return;
    }
    wr32(hw, HW_CFM_STATUS, rd32(hw, HW_CFM_STATUS) | ST_ACKED);
    txcfm::to_host(d, hw);
    txcfm::bytes_gone(d);
    let buffer = rd32(d, txdesc::BUFFER) as *mut u8;
    if !buffer.is_null() {
        pktmem::free(buffer);
        wr32(d, txdesc::BUFFER, 0);
    }
    if tx::cfm(d, 1) == 0 {
        txcfm::desc_release(ac, d);
    } else if repush.is_null() {
        // (the vendor's assert: no list to hand it back on; ours keeps the
        // frame from leaking)
        log::event("txreset_no_repush", &[ac, d as u32]);
        txcfm::desc_release(ac, d);
    } else {
        count!(again);
        vendor::co_list_push_back(repush, d);
    }
}

/// `txl_cfm_flush_hiq`: the frames of queue 5, the lower MAC's own. (A host
/// frame there is the vendor's assert, and its frame was lost; ours is flushed
/// as any other.)
unsafe fn flush_hiq(list: *mut u8) {
    loop {
        let d = vendor::co_list_pop_front(list);
        if d.is_null() {
            break;
        }
        flushed_status(d);
        if rd16(d, txdesc::PACKET_LEN) == 0 {
            count!(flushed_own);
            txframe::cfm(d);
        } else {
            count!(hiq_host);
            log::event("txreset_hiq_host", &[d as u32]);
            flush_host(5, d, core::ptr::null_mut());
        }
    }
    txframe::evt();
}

/// A queue's buffer state as at the start [I].
unsafe fn buffer_queue_reset(q: u32) {
    let b = (BUFFER_QUEUES + q as usize * BUFFER_QUEUE_SIZE) as *mut u8;
    wr32(b, 0x00, 0);
    wr32(b, 0x04, 0);
    wr32(b, 0x08, 0x1372);
    wr32(b, 0x0c, 0xffff_ffff);
    wr32(b, 0x10, 0xffff_ffff);
    wr32(b, 0x14, 0);
    wr8(b, 0x20, 0);
    let l = (BUFFER_LISTS + 8 * q as usize) as *mut u8;
    wr32(l, 0, 0);
    wr32(l, 4, 0);
}

/// Queue `q`'s frames flushed (its confirmation list, then what the hardware
/// has), its timer stopped.
pub unsafe extern "C" fn flush_ac(q: u32) {
    count!(queue_flushes);
    let tl = txlist(q);
    flush(q, (CFM_LISTS + 8 * q as usize) as *mut u8, core::ptr::null_mut());
    flush(q, tl.add(TL_TRANSMITTING), core::ptr::null_mut());
    wr32(tl, TL_LAST, 0);
    wr32(tl, TL_FIRST_TO_DOWNLOAD, 0);
    buffer_queue_reset(q);
    vendor_critical(|| reg_wr(REG_TIMER_MASK, reg_rd(REG_TIMER_MASK) & !(1 << q)));
    reg_wr(REG_TIMER_CLEAR, 1 << q);
}

/// `txl_reset`: everything the lower MAC has is flushed, its lists rebuilt;
/// the host frames the layer above wants again are handed back to it
/// (`tx::retry`) and their queues looked at again.
pub unsafe extern "C" fn reset() {
    count!(resets);
    let kept = SEEN.kept;
    vendor::ke_evt_clear(EVT_CFM_ALL);
    wr8(RESET_FLAG as *mut u8, 0, 1);
    let mut repush = [[0u32; 2]; QUEUES as usize];
    let mut ac = 0;
    while ac < QUEUES {
        let r = repush[ac as usize].as_mut_ptr() as *mut u8;
        vendor::co_list_init(r);
        flush(ac, (CFM_LISTS + 8 * ac as usize) as *mut u8, r);
        flush(ac, txlist(ac).add(TL_TRANSMITTING), r);
        ac += 1;
    }
    flush_hiq(txlist(5).add(TL_TRANSMITTING));
    txagg::reset_descs();
    cfm_init();
    hetb::reset();
    let sn = rd16(NON_QOS_SN as *mut u8, 0);
    zero(TXLIST as *mut u8, TXLIST_ALL);
    wr16(NON_QOS_SN as *mut u8, 0, sn);
    // (their release counts them down)
    wr32(PKT_COUNT as *mut u8, 0, SEEN.kept.wrapping_sub(kept));
    queues_init();
    let mut ac = 0;
    while ac < QUEUES {
        let r = repush[ac as usize].as_mut_ptr() as *mut u8;
        let mut any = false;
        loop {
            let d = vendor::co_list_pop_front(r);
            if d.is_null() {
                break;
            }
            any = true;
            tx::retry(d, ac);
        }
        if any {
            txagg::check(ac);
        }
        ac += 1;
    }
    if SEEN.kept != kept {
        vendor::ke_evt_set(hostif::EVT_TX_SCHED);
    }
}

/// From `MM_START_REQ`: the TX timeouts of queues 0-3 (`args`, ms; 0: the
/// configuration's default) and 4, 5, in µs.
pub unsafe extern "C" fn timeouts(args: *const u32) {
    count!(timeouts);
    let t = TIMEOUTS as *mut u8;
    let mut i = 0;
    while i < 4 {
        let mut v = args.add(i).read();
        if v == 0 {
            v = rd32(TIMEOUT_DEFAULTS as *mut u8, 4 * i);
        }
        wr32(t, 4 * i, v.wrapping_mul(1000));
        i += 1;
    }
    wr32(t, 16, rd32(TIMEOUT_Q4 as *mut u8, 0).wrapping_mul(1000));
    wr32(t, 20, rd32(TIMEOUT_Q5 as *mut u8, 0).wrapping_mul(1000));
}

/// TX paused: every queue with an exchange is halted. (Neither this nor
/// `resume` asks whether HE keeps a queue for itself: `hetb`.)
pub unsafe extern "C" fn pause() {
    count!(pauses);
    vendor_critical(|| {
        let mut ac = QUEUES;
        while ac > 0 {
            ac -= 1;
            if rd32(txlist(ac), TL_LAST) != 0 {
                txctl::halt_ac(ac);
            }
        }
        wr8(hostif::TX_PAUSED as *mut u8, 0, 1);
    });
}

/// TX resumed: a queue with an exchange is told to look behind it again, its
/// timer restarted; an A-MPDU being put together goes when nothing is in
/// flight; the scheduler looks.
pub unsafe extern "C" fn resume() {
    count!(resumes);
    vendor_critical(|| {
        wr8(hostif::TX_PAUSED as *mut u8, 0, 0);
        let mut ac = QUEUES;
        while ac > 0 {
            ac -= 1;
            if rd32(txlist(ac), TL_LAST) != 0 {
                txctl::newtail(ac);
                let timeout = rd32(TIMEOUTS as *mut u8, 4 * ac as usize);
                reg_wr(REG_TIMER_ABS + 4 * ac as usize, reg_rd(REG_TIMER_NOW).wrapping_add(timeout));
                reg_wr(REG_TIMER_CLEAR, 1 << ac);
                vendor_critical(|| reg_wr(REG_TIMER_MASK, reg_rd(REG_TIMER_MASK) | 1 << ac));
            }
            txagg::check(ac);
        }
    });
    vendor::ke_evt_set(hostif::EVT_TX_SCHED);
}
