// SPDX-License-Identifier: MIT
//! The lower MAC's TX interrupt (sections 2.1-2.3 and 8): IRQ 4,
//! `txl_transmit_trigger`, with `txl_frame_exchange_done` and the Block Ack
//! (`txl_ba_push`).
//!
//! An interrupt handles one queue, the highest whose bit is set (queue 5
//! first), and acknowledges that bit before the work; the HE trigger-based
//! bits come first and go to `hetb`. For the queue, the frames
//! at the head of the list the hardware has are taken off while the
//! hardware has done them: a frame by itself only once the exchange behind
//! it has begun (the hardware reads its "next" pointer until then), an
//! A-MPDU's members as they come, and the A-MPDU itself when its header is
//! done, with the Block Ack fetched from the hardware's second RX ring,
//! which has no interrupt of its own (`ba_push`, from `rxring`, which the
//! poll calls). Done frames go to the confirmation lists
//! (`txcfm::queue`); the queue's TX timer moves with every completion and
//! stops when the queue is empty.
//!
//! Left out: the BAR mode (configuration byte 1, which our A-MPDU builder
//! does not follow either: `txagg`), the configuration byte 0x173476's
//! clearing of bits 8-10 of 0x4032004c (0 in the image, nothing writes it),
//! and the air-time limit's stop of all TX (on only by a message of the
//! vendor driver's; counted when found on). The vendor's asserts here (an
//! A-MPDU header with no first frame, a Block Ack with no A-MPDU, a key
//! index below 16, an RTS given up without "retry limit") reset the MAC, as
//! the vendor's recoverable assert does, and are counted.

use crate::mem::{rd16, rd32, rd8, reg_rd, reg_wr, vendor_critical, wr16, wr32, wr8};
use crate::vendor::{self, hostif, txdesc};
use crate::{hetb, log, rxring, txagg, txcfm, txctl, txframe};

/// The MAC hardware's TX/RX interrupt status and its acknowledgement.
const REG_INT_STATUS: usize = 0x4032_8078;
const REG_INT_ACK: usize = 0x4032_807c;
/// Its bits: HE trigger-based TX cancelled, HE trigger-based TX (two), the
/// queues' TX done (6-10: queues 0-4; 19: queue 5).
const INT_HE_CANCEL: u32 = 0x1000;
const INT_HE_TB: u32 = 0x2000_0800;
const INT_HE_ANY: u32 = 0x2000_1800;
const INT_TX: u32 = 0x0008_07c0;
const INT_TX_Q5: u32 = 0x0008_0000;
const INT_TX_SHIFT: u32 = 6;
/// After an HE trigger-based interrupt, while the DMA of queue 5 is idle,
/// bit 9 of this register is set [I: what it does is not read].
const REG_DMA_STATUS: usize = 0x4032_8188;
const DMA_Q5_STATE: u32 = 0x30_0000;
const REG_HE_TB_CTRL: usize = 0x4032_0324;
const HE_TB_CTRL_BIT: u32 = 0x200;
/// The MAC's timer, the queues' TX timers, their event clear and mask.
const REG_TIMER_NOW: usize = 0x4032_0120;
const REG_TIMER_ABS: usize = 0x4032_0128;
const REG_TIMER_CLEAR: usize = 0x4032_8088;
const REG_TIMER_MASK: usize = 0x4032_808c;
/// The microsecond clock.
const REG_US: usize = 0x4050_1010;

/// The queues' state (`txctl`): the last exchange chained, the frames with
/// the hardware, the state of the head (0 frames, 1 an A-MPDU's header),
/// the A-MPDUs that wait for their Block Ack, the A-MPDU whose header is
/// awaited, the one before it (kept until the next frame is done), the
/// A-MPDU being put together and its first frame, the exchanges with the
/// hardware.
const TXLIST: usize = 0x0018_91f8;
const TXLIST_SIZE: usize = 0x54;
const TL_LAST: usize = 0x00;
const TL_TRANSMITTING: usize = 0x0c;
const TL_STATE: usize = 0x1a;
const TL_AGGREGATES: usize = 0x1c;
const TL_AWAITED: usize = 0x24;
const TL_PREVIOUS: usize = 0x28;
const TL_AGG: usize = 0x2c;
const TL_AGG_FIRST: usize = 0x30;
const TL_PPDU_CNT: usize = 0x50;
/// The TX timeouts, a u32 a queue, in microseconds.
const TIMEOUTS: usize = 0x0018_91e0;

/// In a frame's hardware part: the confirmation's status, the THD's next
/// exchange, the hardware's status (bit 31 done, 23 acknowledged), the
/// medium time used (in 32 µs).
const HW_CFM_STATUS: usize = 0x04;
const HW_NEXT_EXCHANGE: usize = 0x10;
const HW_STATUS: usize = 0x48;
const HW_MEDIUM_TIME: usize = 0x4c;
const ST_DONE: u32 = 0x8000_0000;
const ST_ACKED: u32 = 0x0080_0000;
const ST_RETRY_LIMIT: u32 = 0x0001_0000;
/// In a THD: its next MPDU, the policy table, MAC word 2 (an A-MPDU's
/// header has "A-MPDU" and position 0 there), the hardware's status.
const THD_NEXT_MPDU: usize = 0x08;
const THD_POLICY: usize = 0x24;
const THD_MAC2: usize = 0x38;
const THD_STATUS: usize = 0x3c;
const MAC2_AMPDU_HEADER: u32 = 0x20_0000;
/// In a policy table: the first rate step; its protection (bits 14-16; 1
/// CTS-to-self).
const POLICY_RATE: usize = 0x14;
const PROT_MASK: u32 = 0xfffe_3fff;
const PROT_CTS_SELF: u32 = 0x4000;

/// An A-MPDU's descriptor: its status (0x10 done, 0x20 a Block Ack came,
/// 0x40 it is this A-MPDU's), station, TID, users, its header's THD
/// (+0x10; next exchange +0x14, status +0x4c, medium time +0x50), the Block
/// Ack's pointer and copy, its free list.
mod agg {
    pub const STATUS: usize = 0x08;
    pub const DONE: u16 = 0x10;
    pub const BA_RECEIVED: u16 = 0x20;
    pub const BA_VALID: u16 = 0x40;
    pub const STA: usize = 0x0c;
    pub const TID: usize = 0x0d;
    pub const USERS: usize = 0x0e;
    pub const HDR: usize = 0x10;
    pub const HDR_NEXT_EXCHANGE: usize = 0x14;
    pub const HDR_STATUS: usize = 0x4c;
    pub const HDR_MEDIUM_TIME: usize = 0x50;
    pub const BA_PTR: usize = 0xe0;
    pub const BA_COPY: usize = 0xe4;
    pub const BA_COPY_LEN: usize = 0x22;
}

/// In a station's entry: when it last acknowledged a frame (µs; read by
/// other code of the lower MAC [I]); entries with one.
const STA_LAST_ACK: usize = 0x298;
const STA_TIMES: usize = 0x24;
/// In a TX descriptor: the packet length (u16; 0 for the firmware's own
/// frames).
const TXDESC_PACKET_LEN: usize = 0x04;
/// The position "last" in `UMAC_FLAGS`.
const UMAC_LAST: u32 = 0x38_0000;

/// A received frame's descriptor (RHD): its first buffer descriptor (data
/// at +8), the frame's length, the RX status (bits 11-12 the queue, 9 [I],
/// 15-24 the key index, 25 the key index is valid).
const RHD_FIRST_RBD: usize = 0x1c;
const RBD_DATA: usize = 0x08;
const RHD_LEN: usize = 0x30;
const RHD_STATUS: usize = 0x54;
const RX_KEY_VALID: u32 = 1 << 25;
const RX_BIT9: u32 = 1 << 9;
/// In a Block Ack: the BA control, from +0x12 the starting sequence control
/// and bitmap; a multi-station one by its type bits; the lengths of a
/// compressed one with a 64-bit and a 256-bit bitmap.
const BA_CONTROL: usize = 0x10;
const BA_SSC: usize = 0x12;
const BA_TYPE_MASK: u16 = 0x1e;
const BA_TYPE_MULTI_STA: u16 = 0x16;
const BA_LEN_64: u16 = 0x1c;
const BA_LEN_256: u16 = 0x34;
/// Set while the HE protocol trigger polls the ring itself: a Block Ack
/// found then is dropped ("BA WARN!").
use crate::hetb::POLLING as HE_POLLING;
/// How many times the second RX ring is polled for a Block Ack.
const BA_POLLS: u32 = 5;

/// The kernel events: the TX scheduler, a reset of the MAC.
const EVT_RESET: u32 = 0x8000_0000;

/// For the host to read out of the chip (`tools/exp-smac.sh txirq`).
#[repr(C)]
struct Seen {
    /// Interrupts; of them for queues 0-5; with no queue's bit; HE
    /// trigger-based ones (cancelled, done).
    irqs: u32,
    queue: [u32; 6],
    none: u32,
    he_cancel: u32,
    he_tb: u32,
    /// Frames taken off; frames by themselves held for the exchange behind
    /// them; interrupts that found the head not done.
    frames: u32,
    held: u32,
    not_done: u32,
    /// A-MPDUs done; with a Block Ack found before the poll, by the poll,
    /// none; polls.
    ampdus: u32,
    ba_before: u32,
    ba_polled: u32,
    ba_none: u32,
    polls: u32,
    /// RTS/CTS given up: the A-MPDU again behind CTS-to-self.
    rts_gave_up: u32,
    /// Queues run empty (the timer stopped).
    emptied: u32,
    /// Block Acks: pushed, valid for their A-MPDU, multi-station, not ours
    /// (key, station, TID, length, bit 9), dropped while HE polls.
    ba_pushed: u32,
    ba_valid: u32,
    ba_multi: u32,
    ba_other: u32,
    ba_he_polling: u32,
    /// The vendor's asserts: no A-MPDU for a Block Ack, a key index below
    /// 16, an A-MPDU header without a first frame, an RTS given up without
    /// "retry limit".
    ba_no_ampdu: u32,
    ba_bad_key: u32,
    no_next: u32,
    rts_no_limit: u32,
    /// The air-time limit was found on (not ported).
    air_limit_on: u32,
}

#[used]
static mut SEEN: Seen = Seen {
    irqs: 0,
    queue: [0; 6],
    none: 0,
    he_cancel: 0,
    he_tb: 0,
    frames: 0,
    held: 0,
    not_done: 0,
    ampdus: 0,
    ba_before: 0,
    ba_polled: 0,
    ba_none: 0,
    polls: 0,
    rts_gave_up: 0,
    emptied: 0,
    ba_pushed: 0,
    ba_valid: 0,
    ba_multi: 0,
    ba_other: 0,
    ba_he_polling: 0,
    ba_no_ampdu: 0,
    ba_bad_key: 0,
    no_next: 0,
    rts_no_limit: 0,
    air_limit_on: 0,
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

/// The vendor's recoverable assert: the MAC is reset.
unsafe fn reset(what: &str, a: u32, b: u32) {
    log::event(what, &[a, b]);
    vendor::ke_evt_set(EVT_RESET);
}

/// `txl_transmit_trigger`, the handler of IRQ 4.
pub unsafe extern "C" fn transmit_trigger() {
    count!(irqs);
    let st = reg_rd(REG_INT_STATUS);
    if st & INT_HE_CANCEL != 0 {
        count!(he_cancel);
        hetb::cancelled();
        reg_wr(REG_INT_ACK, INT_HE_CANCEL);
    }
    if st & INT_HE_TB != 0 {
        count!(he_tb);
        hetb::done();
        reg_wr(REG_INT_ACK, INT_HE_TB);
    }
    if st & INT_HE_ANY != 0 && reg_rd(REG_DMA_STATUS) & DMA_Q5_STATE == 0 {
        reg_wr(REG_HE_TB_CTRL, reg_rd(REG_HE_TB_CTRL) | HE_TB_CTRL_BIT);
    }
    let tx = st & INT_TX;
    if tx == 0 {
        count!(none);
        return;
    }
    let q = if tx & INT_TX_Q5 != 0 {
        reg_wr(REG_INT_ACK, INT_TX_Q5);
        5
    } else {
        let bit = 31 - tx.leading_zeros();
        reg_wr(REG_INT_ACK, 1 << bit);
        bit - INT_TX_SHIFT
    };
    {
        let s = &raw mut SEEN;
        (*s).queue[q as usize] = (*s).queue[q as usize].wrapping_add(1);
    }
    exchange_done(q);
    if rd8(hostif::TX_LIMIT_ON as *mut u8, 0) != 0 {
        count!(air_limit_on);
    }
}

/// The queue's TX timer runs again from now.
unsafe fn move_timer(q: u32) {
    let timeout = rd32(TIMEOUTS as *mut u8, 4 * q as usize);
    reg_wr(REG_TIMER_ABS + 4 * q as usize, reg_rd(REG_TIMER_NOW).wrapping_add(timeout));
}

/// Nothing of the queue is with the hardware any more: its timer stops.
unsafe fn emptied(q: u32) {
    count!(emptied);
    stop_timer(q);
}

unsafe fn stop_timer(q: u32) {
    wr32(txlist(q), TL_LAST, 0);
    vendor_critical(|| reg_wr(REG_TIMER_MASK, reg_rd(REG_TIMER_MASK) & !(1 << q)));
    reg_wr(REG_TIMER_CLEAR, 1 << q);
}

/// The queue's last exchange is done and one frame exchange is left
/// counted: the A-MPDU being put together goes now, unless more frames for
/// it are on their way (its interface has new ones for the queue and its
/// station does not wait for its Block Ack window) or TX is paused.
unsafe fn close_collected(q: u32) {
    let tl = txlist(q);
    if rd32(tl, TL_AGG) == 0 {
        return;
    }
    let first = rd32(tl, TL_AGG_FIRST) as *mut u8;
    let vif = (vendor::VIF_INFO_TAB + rd8(first, txdesc::VIF_IDX) as usize * vendor::VIF_INFO_SIZE) as *mut u8;
    let sta = rd8(first, txdesc::STAID) as usize;
    let more = crate::txsched::more_for(vif, q as usize, sta as u8);
    let waits = rd32(hostif::BA_WAITING as *mut u8, 4 * (sta >> 5)) & 1 << (sta & 31) != 0;
    if (!more || waits) && rd8(hostif::TX_PAUSED as *mut u8, 0) == 0 {
        txagg::finish_after_exchange(q);
    }
}

/// `txl_agg_check_rtscts_retry_limit`: when the hardware has given up on the
/// RTS in front of an A-MPDU, the A-MPDU goes again behind a CTS-to-self.
unsafe fn rts_check(a_thd: *mut u8, q: u32) {
    let st = rd32(a_thd, THD_STATUS);
    if st & ST_DONE == 0 {
        return;
    }
    if st & ST_RETRY_LIMIT == 0 {
        count!(rts_no_limit);
        reset("txirq_rts_no_limit", q, st);
        return;
    }
    count!(rts_gave_up);
    let policy = rd32(a_thd, THD_POLICY) as *mut u8;
    wr32(a_thd, THD_STATUS, 0);
    wr32(policy, POLICY_RATE, rd32(policy, POLICY_RATE) & PROT_MASK | PROT_CTS_SELF);
    txctl::newhead(a_thd, q);
}

/// `txl_frame_exchange_done`: takes off what the hardware has done of queue
/// `q`.
unsafe fn exchange_done(q: u32) {
    let tl = txlist(q);
    loop {
        if rd8(tl, TL_STATE) == 0 {
            // a frame
            let first = rd32(tl, TL_TRANSMITTING) as *mut u8;
            if first.is_null() {
                emptied(q);
                return;
            }
            let hw = hw_of(first);
            let s = rd32(hw, HW_STATUS);
            let u = rd32(first, txdesc::UMAC_FLAGS);
            if s & ST_DONE == 0 {
                count!(not_done);
                if u & txdesc::UMAC_WHICH == txdesc::UMAC_FIRST {
                    let a = rd32(first, txdesc::LMAC_AGG_DESC) as *mut u8;
                    rts_check(a.add(agg::HDR), q);
                }
                return;
            }
            wr32(hw, HW_CFM_STATUS, s);
            // the A-MPDU before
            let prev = rd32(tl, TL_PREVIOUS) as *mut u8;
            if !prev.is_null() {
                txagg::release(prev);
                wr32(tl, TL_PREVIOUS, 0);
            }
            if u & txdesc::UMAC_AMPDU == 0 {
                let next = rd32(hw, HW_NEXT_EXCHANGE) as *mut u8;
                if next.is_null() {
                    wr32(tl, TL_LAST, 0);
                    txctl::halt_ac(q);
                    if rd8(tl, TL_PPDU_CNT) == 1 {
                        close_collected(q);
                    }
                } else {
                    let (thd, header) = if rd32(next, THD_MAC2) & txdesc::UMAC_WHICH == MAC2_AMPDU_HEADER {
                        (rd32(next, THD_NEXT_MPDU) as *mut u8, next)
                    } else {
                        (next, core::ptr::null_mut())
                    };
                    if thd.is_null() {
                        count!(no_next);
                        reset("txirq_no_next", q, next as u32);
                        return;
                    }
                    if rd32(thd, THD_STATUS) & ST_DONE == 0 {
                        // kept until the hardware has begun the next one
                        count!(held);
                        if !header.is_null() {
                            rts_check(header, q);
                        }
                        move_timer(q);
                        return;
                    }
                }
            }
            let idx = rd8(first, txdesc::STAID) as usize;
            if s & ST_ACKED != 0 && idx < STA_TIMES {
                let sta = (vendor::STA_INFO_TAB + idx * vendor::STA_INFO_SIZE) as *mut u8;
                wr32(sta, STA_LAST_ACK, reg_rd(REG_US));
            }
            add_air_time(rd32(hw_of(first), HW_MEDIUM_TIME));
            vendor::co_list_pop_front(tl.add(TL_TRANSMITTING));
            count!(frames);
            if rd16(first, TXDESC_PACKET_LEN) == 0 {
                txframe::cfm(first);
            } else {
                txcfm::queue(first, s, q);
            }
            if u & txdesc::UMAC_AMPDU != 0 {
                if u & txdesc::UMAC_WHICH == UMAC_LAST {
                    wr32(tl, TL_AWAITED, rd32(first, txdesc::LMAC_AGG_DESC));
                    wr8(tl, TL_STATE, 1);
                    vendor::ke_evt_set(hostif::EVT_TX_SCHED);
                }
            } else {
                wr8(tl, TL_PPDU_CNT, rd8(tl, TL_PPDU_CNT).wrapping_sub(1));
            }
            move_timer(q);
        } else {
            // an A-MPDU's header
            let a = rd32(tl, TL_AWAITED) as *mut u8;
            if rd32(a, agg::HDR_STATUS) & ST_DONE == 0 {
                return;
            }
            if rd32(a, agg::HDR_NEXT_EXCHANGE) == 0 && rd8(tl, TL_PPDU_CNT) == 1 {
                close_collected(q);
            }
            move_timer(q);
            if rd16(a, agg::STATUS) & agg::BA_RECEIVED != 0 {
                count!(ba_before);
            } else {
                let mut i = 0;
                while i < BA_POLLS && rd16(a, agg::STATUS) & agg::BA_RECEIVED == 0 {
                    count!(polls);
                    rxring::immediate_frame_get();
                    i += 1;
                }
                if rd16(a, agg::STATUS) & agg::BA_RECEIVED != 0 {
                    count!(ba_polled);
                } else {
                    // no Block Ack came: the A-MPDU leaves the list here
                    count!(ba_none);
                    vendor::co_list_pop_front(tl.add(TL_AGGREGATES));
                }
            }
            count!(ampdus);
            add_air_time(rd32(a, agg::HDR_MEDIUM_TIME));
            wr16(a, agg::STATUS, rd16(a, agg::STATUS) | agg::DONE);
            vendor::ke_evt_set(txcfm::event(q));
            wr8(tl, TL_PPDU_CNT, rd8(tl, TL_PPDU_CNT).wrapping_sub(1));
            wr8(tl, TL_STATE, 0);
            wr32(tl, TL_AWAITED, 0);
            if rd32(a, agg::HDR_NEXT_EXCHANGE) != 0 {
                // kept until the next frame is done
                wr32(tl, TL_PREVIOUS, a as u32);
                wr8(a, agg::USERS, rd8(a, agg::USERS).wrapping_add(1));
            } else {
                // (the list is empty too: counted when the loop finds it so)
                stop_timer(q);
            }
        }
    }
}

unsafe fn add_air_time(medium_time: u32) {
    let at = hostif::TX_AIR_TIME as *mut u8;
    wr32(at, 0, rd32(at, 0).wrapping_add(medium_time << 5));
}

/// A Block Ack for several stations: whether it has something for the A-MPDU
/// (non-zero), which has its bitmap then.
#[inline(never)]
pub unsafe extern "C" fn multi_station(rhd: *mut u8, a: *mut u8) -> u32 {
    hetb::block_ack(rhd, rd8(a, agg::STA) as usize, rd8(a, agg::TID), a.add(agg::BA_COPY), a.add(agg::BA_PTR)) as u32
}

/// `txl_ba_push`: the RX path has a Block Ack that answers our transmission
/// (`rxl_rxcntrl_frame`, while the ring is polled): it goes with the oldest
/// A-MPDU that waits for one, and is that A-MPDU's when it is from its
/// station, for its TID, and of a kind the confirmation reads.
pub unsafe extern "C" fn ba_push(rhd: *mut u8) {
    if rd8(HE_POLLING as *mut u8, 0) != 0 {
        count!(ba_he_polling);
        return;
    }
    count!(ba_pushed);
    let st = rd32(rhd, RHD_STATUS);
    let q = (st & 0x1fff) >> 11;
    let a = vendor::co_list_pop_front(txlist(q).add(TL_AGGREGATES));
    if a.is_null() {
        count!(ba_no_ampdu);
        reset("txirq_ba_no_ampdu", q, st);
        return;
    }
    wr16(a, agg::STATUS, rd16(a, agg::STATUS) | agg::BA_RECEIVED);
    if st & RX_KEY_VALID == 0 {
        count!(ba_other);
        return;
    }
    let key = (st & 0x1ff_ffff) >> 15;
    if key < 16 {
        count!(ba_bad_key);
        reset("txirq_ba_bad_key", q, st);
        return;
    }
    if key - 16 != rd8(a, agg::STA) as u32 {
        count!(ba_other);
        return;
    }
    let frame = rd32(rd32(rhd, RHD_FIRST_RBD) as *mut u8, RBD_DATA) as *mut u8;
    let control = rd16(frame, BA_CONTROL);
    if control & BA_TYPE_MASK == BA_TYPE_MULTI_STA {
        count!(ba_multi);
        if multi_station(rhd, a) == 0 {
            return;
        }
    } else {
        let len = rd16(rhd, RHD_LEN);
        if st & RX_BIT9 != 0 || (len != BA_LEN_256 && len != BA_LEN_64) || rd8(a, agg::TID) as u16 != control >> 12 {
            count!(ba_other);
            return;
        }
        let mut i = 0;
        while i < agg::BA_COPY_LEN {
            wr8(a, agg::BA_COPY + i, rd8(frame, BA_SSC + i));
            i += 1;
        }
        wr32(a, agg::BA_PTR, a.add(agg::BA_COPY) as u32);
    }
    count!(ba_valid);
    wr16(a, agg::STATUS, rd16(a, agg::STATUS) | agg::BA_VALID);
}
