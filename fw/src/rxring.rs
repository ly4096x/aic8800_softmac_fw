// SPDX-License-Identifier: MIT
//! The lower MAC's RX rings.
//!
//! The MAC hardware writes received frames one after the other into two byte
//! rings in RAM: ring 1 for frames in general, ring 2 for the control frames
//! that answer our transmissions. A frame is a 0x80-byte RX descriptor (the
//! hardware's header at +0x14, the software's fields around it) followed by
//! buffer descriptors with the data. Each ring has a hardware write pointer
//! and a hardware read pointer (the space up to it is free for the
//! hardware), the software keeps its own read pointer; all carry a phase
//! bit (31) that toggles at every wrap.
//!
//! Ring 1: its interrupt masks itself and sets the RX event; the event takes
//! the frames off, has each one asked about (`rxframe`) and uploaded
//! (`rx::entry`) or released, and unmasks the interrupt when the ring is
//! empty. Ring space goes back in ring order: a frame not uploaded at once
//! only when nothing is on its way to the host before it, else behind the
//! uploads on their list.
//!
//! Ring 2, which has no interrupt, is drained from the TX
//! interrupt (`txirq`, for the Block Ack of an A-MPDU), from IRQ 3 (the HE
//! protocol trigger) and from `phy_hw_set_channel`, always with interrupts
//! off; a Trigger frame goes to `hetb`, a Block Ack to
//! `txirq::ba_push`, and every entry is released at once. Also the
//! preparation of an RX descriptor and the release of ring space.
//!
//! Unlike the vendor's code: a ring 2 entry whose length and buffer
//! descriptor disagree is released (the vendor asserted and returned without
//! moving the read pointer, so its drain found the same entry again for
//! ever, in an interrupt); a wrong pattern makes the firmware give all of
//! ring 2 back to the hardware rather than stop (`ASSERT_ERR`).

use crate::mem::{rd16, rd32, rd8, reg_rd, reg_wr, vendor_critical, wr16, wr32, wr8};
use crate::{hetb, log, txirq, vendor};

/// The rings' software state (`rx_hwdesc_env`): start, end, read for ring 1
/// and ring 2.
const RING1: usize = 0x0018_9578;
const RING2: usize = 0x0018_9584;
/// Ring 1's hardware write pointer.
const REG_WRPTR1: usize = 0x4032_81d4;
/// The MAC's TX/RX interrupt: acknowledge and enable; the bit of ring 1.
const REG_INT_ACK: usize = 0x4032_807c;
const REG_INT_ENABLE: usize = 0x4032_8080;
const INT_RX: u32 = 0x1_0000;
/// The kernel's RX event, and its field of pending events.
const EVT_RX: u32 = 0x8_0000;
const KE_EVT_FIELD: usize = 0x0019_37a0;
/// How many frames a run takes before it lets other events in (with
/// batching; without, the vendor's 4).
const BUDGET: u32 = 32;
const BUDGET_NO_BATCH: u32 = 4;
/// Set while reception waits for the host to take a packet ("no host
/// buffer"); `rx::upload_done` restarts it.
pub const NO_HOST_BUFFER: usize = 0x0019_63ed;
/// The upload list: the frames of ring 1 not given back yet, in ring order
/// (the vendor's `rxl_init` empties it).
pub const UPLOAD_LIST: usize = 0x0018_9548;
const R_START: usize = 0x0;
const R_END: usize = 0x4;
const R_READ: usize = 0x8;
/// The rings' configuration (start and size of ring 1, then of ring 2), a
/// pointer to it.
const RING_CONFIG: usize = crate::data::place!(config.rx_rings);
/// Each ring's registers: start, end (its last word), read and write
/// pointers.
const REG_RING1: usize = 0x4032_81c8;
const REG_RING2: usize = 0x4032_81d8;
/// Two registers the vendor's initialisation writes with these values [I: what
/// their fields are is not read], keeping bit 19 of the second: the monitor
/// mode, with bit 10 of the third.
const REG_RX_CFG: usize = 0x4032_81e8;
const RX_CFG: u32 = 0x0400_0a05;
const REG_RX_CNTRL: usize = 0x4032_010c;
const RX_CNTRL: u32 = 0x0007_8025;
const RX_CNTRL_MONITOR: u32 = 1 << 19;
const REG_MONITOR: usize = 0x4032_0324;
const MONITOR: u32 = 1 << 10;
/// The hardware's read pointers of ring 1 and 2, and ring 2's write pointer.
const REG_RDPTR1: usize = 0x4032_81d0;
const REG_RDPTR2: usize = 0x4032_81e0;
const REG_WRPTR2: usize = 0x4032_81e4;
const PHASE: u32 = 0x8000_0000;

/// An RX descriptor: the callback when released from the upload list and the
/// element to release, flags, the hardware's pattern, first buffer
/// descriptor, frame length, status; where the frame ends in the ring, the
/// ring.
pub mod rxdesc {
    pub const SIZE: usize = 0x80;
    pub const CALLBACK: usize = 0x04;
    pub const ELEMENT: usize = 0x0c;
    pub const FLAGS: usize = 0x10;
    pub const PATTERN: usize = 0x14;
    pub const PATTERN_VALUE: u32 = 0xbaad_f00d;
    pub const FIRST_RBD: usize = 0x1c;
    pub const FRMLEN: usize = 0x30;
    pub const STATUS: usize = 0x54;
    pub const NEW_READ: usize = 0x78;
    pub const BUF_ID: usize = 0x7c;
}
/// A buffer descriptor: the next, the data's start and end (inclusive), the
/// status (bit 0: the frame's last).
const RBD_NEXT: usize = 0x04;
const RBD_DATA_START: usize = 0x08;
const RBD_DATA_END: usize = 0x0c;
const RBD_STATUS: usize = 0x10;
/// `rxdesc::FLAGS` bit 0: not uploaded, only to be released.
const FLAG_NOT_SENT: u8 = 1;
/// Status bits: received well; a response to our transmission (with it); the
/// decryption status; "out of sync" (cleared on ring 2).
const ST_SUCCESS: u32 = 1 << 13;
const ST_RESPONSE: u32 = 1 << 1;
const ST_DECR: u32 = 0x7c;
const ST_OUT_OF_SYNC: u32 = 1 << 24;
/// Frame controls (type and subtype) of a Trigger and of a Block Ack.
const FC_TRIGGER: u16 = 0x24;
const FC_BLOCK_ACK: u16 = 0x94;

/// For the host to read out of the chip (`tools/exp-smac.sh rxring`).
#[repr(C)]
struct Seen {
    /// RX descriptors prepared (both rings); ring 2: drains, entries, Trigger
    /// frames, Block Acks answering us, other frames, empty ones (an NDP);
    /// malformed entries (length and buffer descriptor disagree, released),
    /// wrong patterns (ring 2 given back whole); ring space released on ring
    /// 1 and on ring 2.
    prepared: u32,
    drains: u32,
    entries: u32,
    triggers: u32,
    block_acks: u32,
    others: u32,
    empty: u32,
    malformed: u32,
    bad_pattern: u32,
    released1: u32,
    released2: u32,
    /// Ring 1: interrupts; event runs; frames taken; handed on to the upload;
    /// kept back by the lower MAC; refused by the upload (released); released
    /// at once, queued behind the uploads; runs ended: ring empty, budget, no
    /// host buffer; batches flushed; a frame's buffer chain without its last;
    /// a wrong pattern.
    irqs: u32,
    runs: u32,
    frames: u32,
    uploaded: u32,
    kept: u32,
    refused: u32,
    freed_now: u32,
    freed_queued: u32,
    ended_empty: u32,
    ended_budget: u32,
    ended_no_buffer: u32,
    flushes: u32,
    broken_chain: u32,
    bad_pattern1: u32,
    ///  Frames the upload marked "not sent" (no descriptor).
    not_sent: u32,
    ///  Initialisations of both rings.
    inits: u32,
}

#[used]
static mut SEEN: Seen = Seen {
    prepared: 0,
    drains: 0,
    entries: 0,
    triggers: 0,
    block_acks: 0,
    others: 0,
    empty: 0,
    malformed: 0,
    bad_pattern: 0,
    released1: 0,
    released2: 0,
    irqs: 0,
    runs: 0,
    frames: 0,
    uploaded: 0,
    kept: 0,
    refused: 0,
    freed_now: 0,
    freed_queued: 0,
    ended_empty: 0,
    ended_budget: 0,
    ended_no_buffer: 0,
    flushes: 0,
    broken_chain: 0,
    bad_pattern1: 0,
    not_sent: 0,
    inits: 0,
};

macro_rules! count {
    ($field:ident) => {
        let s = &raw mut SEEN;
        (*s).$field = (*s).$field.wrapping_add(1);
    };
}

/// `new` with the phase of `old` (a pointer word), toggled when `new` lies
/// below `old`: the ring has wrapped.
fn advance(old: u32, new: u32) -> u32 {
    let phase = if new < old & !PHASE { (old & PHASE) ^ PHASE } else { old & PHASE };
    new | phase
}

/// `rxl_rxdesc_ready_for_processing`: an RX descriptor ready for the code
/// above: its length without the FCS and what the hardware left of the cipher
/// (ICV, MIC), and the software fields for the release (ring 1, the descriptor
/// itself; no callback: the vendor's, `rxl_desc_release`, was never called for
/// a descriptor of the ring).
pub unsafe extern "C" fn ready(d: *mut u8) {
    count!(prepared);
    if rd32(d, rxdesc::PATTERN) != rxdesc::PATTERN_VALUE {
        // (the vendor's ASSERT_ERR stops the firmware here)
        log::event("rxring_bad_pattern", &[d as u32, rd32(d, rxdesc::PATTERN)]);
    }
    let len = rd16(d, rxdesc::FRMLEN);
    if len != 0 {
        let cut = match rd32(d, rxdesc::STATUS) & ST_DECR {
            0x04 | 0x08 => 8,
            0x0c => 12,
            0x10 | 0x14 | 0x18 | 0x1c => 20,
            _ => 4,
        };
        wr16(d, rxdesc::FRMLEN, len.wrapping_sub(cut));
    }
    wr8(d, rxdesc::FLAGS, 2);
    wr8(d, rxdesc::BUF_ID, 0);
    wr32(d, rxdesc::ELEMENT, d as u32);
    wr32(d, rxdesc::CALLBACK, 0);
}

/// `rxl_frame_release`: the hardware's read pointer of the descriptor's ring
/// moves to where its frame ends: the space before it is the hardware's again.
/// Frames are released in ring order.
pub unsafe extern "C" fn release(d: *mut u8) {
    let reg = if rd8(d, rxdesc::BUF_ID) == 0 {
        count!(released1);
        REG_RDPTR1
    } else {
        count!(released2);
        REG_RDPTR2
    };
    reg_wr(reg, advance(reg_rd(reg), rd32(d, rxdesc::NEW_READ)));
}

/// `rxl_rxcntrl_frame`: a ring 2 entry: a Trigger to the HE code, a Block Ack
/// that answers us to ours; then released.
unsafe fn control_frame(d: *mut u8) {
    let ring = RING2 as *mut u8;
    let rbd = rd32(d, rxdesc::FIRST_RBD) as *mut u8;
    let len = rd16(d, rxdesc::FRMLEN);
    let end = if len == 0 || rbd.is_null() {
        if (len == 0) != rbd.is_null() {
            count!(malformed);
            log::event("rxring_malformed", &[d as u32, len as u32]);
        }
        if len == 0 {
            count!(empty);
        }
        if rbd.is_null() {
            d.add(rxdesc::SIZE) as u32
        } else {
            (rd32(rbd, RBD_DATA_END) & !3) + 4
        }
    } else {
        let st = rd32(d, rxdesc::STATUS);
        let fc = rd16(rd32(rbd, RBD_DATA_START) as *mut u8, 0) & 0xfc;
        wr32(d, rxdesc::STATUS, st & !ST_OUT_OF_SYNC);
        if fc == FC_TRIGGER {
            count!(triggers);
            if st & ST_SUCCESS != 0 {
                hetb::received(d);
            }
        } else if fc == FC_BLOCK_ACK && st & (ST_SUCCESS | ST_RESPONSE) == ST_SUCCESS | ST_RESPONSE {
            count!(block_acks);
            txirq::ba_push(d);
        } else {
            count!(others);
        }
        (rd32(rbd, RBD_DATA_END) & !3) + 4
    };
    let end = if end == rd32(ring, R_END) { rd32(ring, R_START) } else { end };
    wr32(d, rxdesc::NEW_READ, end);
    wr32(ring, R_READ, advance(rd32(ring, R_READ), end));
    release(d);
}

// ---- initialisation -----------------------------------------------------

/// `rxl_init`, from MM's initialisation (at the start and at the host's
/// `MM_RESET_REQ`): both rings start over, empty, and the upload list with
/// them (a frame on its way to the host is forgotten, as the vendor's did).
/// (The vendor's also set the two counts of `rxl_desc_release`, which nothing
/// calls any more.)
pub unsafe extern "C" fn init() {
    count!(inits);
    hwdesc_init();
    vendor::co_list_init(UPLOAD_LIST as *mut u8);
    crate::rx::init();
}

/// `rxl_hwdesc_init`: each ring's registers and software state from the
/// configuration, all pointers at its start.
unsafe fn hwdesc_init() {
    let cfg = RING_CONFIG as *mut u8;
    for (at, ring, reg) in [(0, RING1, REG_RING1), (8, RING2, REG_RING2)] {
        ring_start(ring as *mut u8, reg, rd32(cfg, at), rd32(cfg, at + 4));
    }
    reg_wr(REG_RX_CFG, RX_CFG);
    reg_wr(REG_RX_CNTRL, reg_rd(REG_RX_CNTRL) & RX_CNTRL_MONITOR | RX_CNTRL);
}

/// A ring's registers and software state: all pointers at its start.
unsafe fn ring_start(ring: *mut u8, reg: usize, start: u32, size: u32) {
    reg_wr(reg, start);
    reg_wr(reg + 4, start + size - 4);
    reg_wr(reg + 8, start);
    reg_wr(reg + 12, start);
    wr32(ring, R_START, start);
    wr32(ring, R_END, start + size);
    wr32(ring, R_READ, start);
}

/// After a MAC reset (the end of `rwnxl_reset_evt`): ring 1 goes on where it
/// was, looked at at once when it has a frame; ring 2 starts over.
pub unsafe fn resume() {
    if !rxdesc_get().is_null() {
        vendor::ke_evt_set(EVT_RX);
    }
    let cfg = RING_CONFIG as *mut u8;
    ring_start(RING2 as *mut u8, REG_RING2, rd32(cfg, 8), rd32(cfg, 12));
}

/// `rxl_hwdesc_monitor`: the hardware's monitor mode on or off (off at every
/// interface registration, on from the monitor set-up). In a critical section:
/// the TX interrupt writes the same register (`txirq`).
pub unsafe extern "C" fn hwdesc_monitor(on: u32) {
    let on = on & 1 != 0;
    vendor_critical(|| {
        let m = reg_rd(REG_MONITOR) & !MONITOR;
        reg_wr(REG_MONITOR, if on { m | MONITOR } else { m });
        let c = reg_rd(REG_RX_CNTRL) & !RX_CNTRL_MONITOR;
        reg_wr(REG_RX_CNTRL, if on { c | RX_CNTRL_MONITOR } else { c });
    });
}

// ---- ring 1 -------------------------------------------------------------

/// Every frame in ring 1 handed on now: true when it is empty then, false
/// when the host has as many waiting as may.
pub unsafe fn work_off() -> bool {
    let empty = (*(&raw const SEEN)).ended_empty;
    vendor_critical(|| mpdu_isr());
    cntrl_evt(1);
    (*(&raw const SEEN)).ended_empty != empty
}

/// `rxl_mpdu_isr`, the handler of IRQ 5 and 7: ring 1 has frames; the
/// interrupt is acknowledged and masked, the event does the work.
pub unsafe extern "C" fn mpdu_isr() {
    count!(irqs);
    reg_wr(REG_INT_ACK, INT_RX);
    vendor_critical(|| reg_wr(REG_INT_ENABLE, reg_rd(REG_INT_ENABLE) & !INT_RX));
    vendor::ke_evt_set(EVT_RX);
}

/// `rxl_rxdesc_get`: the RX descriptor at ring 1's software read pointer, null
/// when the ring is empty. (It does not move the read pointer: that happens
/// when the frame's end is known.)
pub unsafe extern "C" fn rxdesc_get() -> *mut u8 {
    let ring = RING1 as *mut u8;
    let read = rd32(ring, R_READ);
    if read == reg_rd(REG_WRPTR1) {
        return core::ptr::null_mut();
    }
    let at = read & !PHASE;
    if rd32(ring, R_END).wrapping_sub(at) < rxdesc::SIZE as u32 {
        let start = rd32(ring, R_START);
        wr32(ring, R_READ, advance(read, start));
        return (start & !PHASE) as *mut u8;
    }
    at as *mut u8
}

/// `rxl_go_to_last_rbd`: ring 1's software read pointer moves past the frame
/// of `d`, whose buffer chain begins at `rbd`; its end goes to the descriptor
/// for the release. (A chain without its last buffer, the vendor's recoverable
/// assert that left the pointer where it was, ends at the last buffer there
/// is.)
pub unsafe extern "C" fn go_to_last_rbd(d: *mut u8, rbd: *mut u8) {
    let ring = RING1 as *mut u8;
    let end = if rbd.is_null() {
        d.add(rxdesc::SIZE) as u32
    } else {
        let mut b = rbd;
        while rd16(b, RBD_STATUS) & 1 == 0 {
            let next = rd32(b, RBD_NEXT) as *mut u8;
            if next.is_null() {
                count!(broken_chain);
                log::event("rxring_broken_chain", &[d as u32, b as u32]);
                break;
            }
            b = next;
        }
        (rd32(b, RBD_DATA_END) & !3) + 4
    };
    let end = if end == rd32(ring, R_END) { rd32(ring, R_START) } else { end };
    wr32(d, rxdesc::NEW_READ, end);
    wr32(ring, R_READ, advance(rd32(ring, R_READ), end));
}

/// `rxl_mpdu_free`: a frame that does not go to the host: past it, and its
/// ring space back now when nothing is on its way to the host before it, else
/// in ring order with the next upload's release.
unsafe fn mpdu_free(d: *mut u8) {
    go_to_last_rbd(d, rd32(d, rxdesc::FIRST_RBD) as *mut u8);
    release_in_order(d);
}

/// A frame of ring 1 the read pointer is past and that does not go to the
/// host: its ring space back now when nothing is ahead of it on the upload
/// list, else onto the list as "not sent", to go back with the frame in
/// front of it. (The vendor's looked at the former upper MAC's list at
/// 0x1963e0 first, which nothing fills in our image.)
pub unsafe fn release_in_order(d: *mut u8) {
    let list = UPLOAD_LIST as *mut u8;
    if rd32(list, 0) == 0 {
        count!(freed_now);
        release(d);
        return;
    }
    count!(freed_queued);
    wr8(d, rxdesc::FLAGS, rd8(d, rxdesc::FLAGS) | FLAG_NOT_SENT);
    wr32(d, rxdesc::CALLBACK, 0);
    vendor::co_list_push_back(list, d);
}

/// `rxl_cntrl_evt`, the handler of kernel event 0x80000 (also called by the
/// channel update and `phy_hw_set_channel`): frames off ring 1, each prepared,
/// asked about (the vendor's `rxl_frame_handle`) and uploaded or released;
/// with `no_limit` 0 a run lets higher events in between frames and stops
/// after `BUDGET`. Ring empty: the batch for the host is flushed and the RX
/// interrupt unmasked. As many frames waiting for the host as may ("no host
/// buffer"): the run stops with the interrupt masked; `rx::upload_done`
/// restarts it when the host takes a packet. (The vendor's also asked the host
/// interface for a buffer, which an SDIO host always has, and released a frame
/// at once for host type 3.)
pub unsafe extern "C" fn cntrl_evt(no_limit: u32) {
    count!(runs);
    let batching = crate::rx::batching();
    let mut n: u32 = 0;
    loop {
        let d = rxdesc_get();
        reg_wr(REG_INT_ACK, INT_RX);
        vendor::ke_evt_clear(EVT_RX);
        if d.is_null() {
            count!(ended_empty);
            if crate::rx::flush_batch() {
                count!(flushes);
            }
            vendor_critical(|| reg_wr(REG_INT_ENABLE, reg_rd(REG_INT_ENABLE) | INT_RX));
            return;
        }
        if no_limit == 0 {
            let over = if batching {
                rd32(KE_EVT_FIELD as *mut u8, 0) > EVT_RX || n >= BUDGET
            } else {
                n >= BUDGET_NO_BATCH
            };
            if over {
                count!(ended_budget);
                vendor::ke_evt_set(EVT_RX);
                return;
            }
        }
        if !crate::rx::room() {
            // (counted, not logged: under a full uplink it comes hundreds of
            // times a second and pushed everything else out of the log)
            count!(ended_no_buffer);
            wr8(NO_HOST_BUFFER as *mut u8, 0, 1);
            return;
        }
        if rd32(d, rxdesc::PATTERN) != rxdesc::PATTERN_VALUE {
            // (the vendor's code printed "rxbuf1" and stopped in the
            // preparation's assert)
            count!(bad_pattern1);
        }
        count!(frames);
        ready(d);
        if crate::rxframe::frame_handle(d) == crate::rxframe::KEEP {
            count!(kept);
            mpdu_free(d);
        } else {
            match crate::rx::entry(d) {
                crate::rx::Upload::Sent => {
                    count!(uploaded);
                }
                crate::rx::Upload::NotSent => {
                    count!(not_sent);
                }
                crate::rx::Upload::Refused => {
                    count!(refused);
                    mpdu_free(d);
                }
            }
        }
        n += 1;
    }
}

/// `rxl_immediate_frame_get`: everything in ring 2, taken and released.
/// Interrupts off (an interrupt, or masked by the caller).
pub unsafe extern "C" fn immediate_frame_get() {
    count!(drains);
    let ring = RING2 as *mut u8;
    while rd32(ring, R_READ) != reg_rd(REG_WRPTR2) {
        let read = rd32(ring, R_READ);
        let start = rd32(ring, R_START);
        if rd32(ring, R_END).wrapping_sub(read & !PHASE) < rxdesc::SIZE as u32 {
            // no room for a descriptor before the end: the hardware went on
            // at the start
            wr32(ring, R_READ, advance(read, start));
        }
        let d = (rd32(ring, R_READ) & !PHASE) as *mut u8;
        if rd32(d, rxdesc::PATTERN) != rxdesc::PATTERN_VALUE {
            // the vendor's code printed this and stopped in the assert of
            // the preparation; ours gives the hardware all of ring 2 back
            count!(bad_pattern);
            let wr = reg_rd(REG_WRPTR2);
            log::event("rxring2_bad_pattern", &[d as u32, rd32(d, rxdesc::PATTERN), wr]);
            wr32(ring, R_READ, wr);
            reg_wr(REG_RDPTR2, wr);
            return;
        }
        count!(entries);
        ready(d);
        wr8(d, rxdesc::BUF_ID, 1);
        control_frame(d);
    }
}
