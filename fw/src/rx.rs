// SPDX-License-Identifier: MIT
//! Received frames to the host: the lower MAC's upload and the release of what
//! the host has taken.
//!
//! Every frame of ring 1 that goes up goes as the 802.11 MPDU it is: no
//! duplicate detection, decryption, defragmentation or reordering here, all
//! of that is mac80211's on the host, which tells good frames from bad by
//! the status word in the header. A frame becomes one packet for the SDIO
//! controller: a header descriptor over 58 bytes of its RX descriptor
//! (length, TSF, RX vectors, status, the PHY's channel, the flag word ...)
//! and one descriptor for each buffer descriptor its length (without the
//! FCS) reaches, pointing into the ring: nothing is copied. Packets go to
//! the host interface (`tohost::queue`) one at a time or, as the image's
//! configuration says, in batches of up to 5120 bytes, which the RX event
//! flushes when the ring runs empty.
//!
//! Ring space goes back in ring order. A frame on its way to the host waits
//! on the upload list (0x189548), the RX descriptor itself the element, as a
//! frame released without upload does when something is ahead of it (with
//! the mark "not sent"). When the host has taken a packet, the first frame
//! that was sent goes back, with every "not sent" one around it. At most 192
//! frames wait for the host; with as many the RX event stops, and the next
//! packet the host takes starts it again.
//!
//! At first the upload was the vendor's (`rxl_mpdu_transfer`,
//! `rxl_payload_transfer_sdio`, the batch, `rxl_upload_done`), and a frame
//! on the list was one of the vendor host interface's 192 RX status
//! descriptors, filled here in place of the upper MAC. Unlike the vendor's:
//! a frame longer than 0x3000 bytes is released without upload (the vendor
//! returned before moving past it, and its upper MAC filed it as sent all
//! the same); a buffer chain shorter than the length marks the frame not
//! sent (the vendor stopped in an assert). Left out: the other hosts' paths
//! (host type 3, IPC), the upper MAC's offset into the first buffer (0 in
//! our image), the count of returned descriptors (it called an empty
//! function), and with the event that is never set (0x200000) the release of
//! the whole list at once and the timer it armed (`release_evt`).

use crate::mem::{rd16, rd32, rd8, vendor_critical, wr32, wr8};
use crate::rxring::{self, rxdesc};
use crate::{log, phy, pktmem, tohost, vendor};

/// Frames that may wait for the host at once (the vendor's RX status
/// descriptors were 192).
const MAX_WAITING: u32 = 192;
/// The longest frame the vendor uploads (`RWNX_MAX_AMSDU_RX`).
const MAX_LEN: u32 = 0x3000;
/// The part of the RX descriptor that is the packet's header: 58 bytes from
/// the frame length on (the host finds the frame at 60 [I: the controller
/// pads to words]); in it the PHY's channel, and the flag word for the
/// host: no station, no interface, an 802.11 MPDU as received.
const HDR_AT: usize = 0x30;
const HDR_LEN: u32 = 58;
const PHY_INFO: usize = 0x58;
const HOST_FLAGS_AT: usize = 0x60;
const HOST_FLAGS: u32 = 0x00ff_ff82;
/// A buffer descriptor: the next, the data's start and end (inclusive).
const RBD_NEXT: usize = 0x04;
const RBD_DATA_START: usize = 0x08;
const RBD_DATA_END: usize = 0x0c;
/// A packet descriptor of the controller: the buffer, the next, and its
/// length (bits 0-15), in a packet's first how many it has (bits 24-30),
/// "last of the packet" (bit 31). The vendor kept bits 16-30 of the third
/// word as they were (its `sdio_desc_fill`), and so do we.
const D_BUF: usize = 0;
const D_NEXT: usize = 4;
const D_CTRL: usize = 8;
const D_KEEP: u32 = 0x7fff_0000;
const D_COUNT_SHIFT: u32 = 24;
const D_COUNT: u32 = 0x7f00_0000;
const D_LAST: u32 = 1 << 31;
/// Configuration bytes: batch the packets for the host (1 in the image), a
/// batch's size in 512 bytes (10).
const CFG_BATCH: usize = crate::data::place!(config.batch);
const CFG_BATCH_SIZE: usize = crate::data::place!(config.batch_size);
/// The RX descriptor's flag bit 0: not sent.
const FLAG_NOT_SENT: u8 = 1;
/// The kernel's RX event, and the byte that says it stopped for the host.
const EVT_RX: u32 = 0x8_0000;
/// The MAC reset event (the one the vendor's recoverable asserts set).
const EVT_RESET: u32 = 0x8000_0000;
/// The vendor's event that released the whole upload list.
const EVT_RELEASE: u32 = 0x20_0000;

/// Descriptors chained for the host: the first, the last, how many, bytes.
struct Chain {
    first: *mut u8,
    last: *mut u8,
    count: u32,
    bytes: u32,
}

impl Chain {
    const EMPTY: Chain = Chain { first: core::ptr::null_mut(), last: core::ptr::null_mut(), count: 0, bytes: 0 };

    unsafe fn add(&mut self, d: *mut u8, bytes: u32) {
        if self.count == 0 {
            self.first = d;
        } else {
            wr32(self.last, D_NEXT, d as u32);
        }
        self.last = d;
        self.count += 1;
        self.bytes += bytes;
    }
}

/// The batch of packets not yet queued for the host.
static mut BATCH: Chain = Chain::EMPTY;
/// Frames on the upload list that were sent (wait for the host).
static mut WAITING: u32 = 0;

/// What the upload has done (`tools/exp-smac.sh rxupload`).
#[repr(C)]
struct Seen {
    /// Frames: sent; not sent (descriptors ran out, the buffer chain was
    /// short); refused (length 0 or above 0x3000). Descriptors taken, frames
    /// in more than one buffer.
    sent: u32,
    no_desc: u32,
    short_chain: u32,
    refused: u32,
    descs: u32,
    multi_rbd: u32,
    /// Packets queued by themselves, batches queued full (those the RX
    /// event flushes are `rxring`'s count).
    queued: u32,
    batches_full: u32,
    /// Packets the host has taken; frames released with them: sent, not
    /// sent; packets with no sent frame on the list (should not happen);
    /// restarts of the RX event; the most frames waiting.
    taken: u32,
    released_sent: u32,
    released_not_sent: u32,
    nothing_sent: u32,
    restarts: u32,
    most_waiting: u32,
}

#[used]
static mut SEEN: Seen = Seen {
    sent: 0,
    no_desc: 0,
    short_chain: 0,
    refused: 0,
    descs: 0,
    multi_rbd: 0,
    queued: 0,
    batches_full: 0,
    taken: 0,
    released_sent: 0,
    released_not_sent: 0,
    nothing_sent: 0,
    restarts: 0,
    most_waiting: 0,
};

macro_rules! count {
    ($field:ident) => {
        let s = &raw mut SEEN;
        (*s).$field = (*s).$field.wrapping_add(1);
    };
}

/// Nothing waits for the host: the end of the RX initialisation, at every
/// start and reset of the MAC.
pub unsafe extern "C" fn init() {
    (&raw mut WAITING).write(0);
}

/// Does the batching of packets apply (the configuration's)?
pub unsafe fn batching() -> bool {
    rd8(CFG_BATCH as *mut u8, 0) != 0
}

/// May another frame go up? The RX event asks before each frame.
pub unsafe fn room() -> bool {
    (&raw const WAITING).read() < MAX_WAITING
}

/// Frames on their way to the host.
pub unsafe fn waiting() -> u32 {
    (&raw const WAITING).read()
}

/// What `entry` did with a frame.
pub enum Upload {
    /// On its way to the host.
    Sent,
    /// Moved past, and released or listed as not sent.
    NotSent,
    /// Not touched: the caller releases it.
    Refused,
}

/// A frame of ring 1 that goes up (in place of the vendor's
/// `rxu_cntrl_frame_handle` and `rxl_mpdu_transfer`).
pub unsafe fn entry(d: *mut u8) -> Upload {
    let len = rd16(d, rxdesc::FRMLEN) as u32;
    if len == 0 || len > MAX_LEN {
        count!(refused);
        log::event("rx_bad_length", &[d as u32, len]);
        vendor::ke_evt_set(EVT_RESET);
        return Upload::Refused;
    }
    wr32(d, HOST_FLAGS_AT, HOST_FLAGS);
    if transfer(d, len) {
        count!(sent);
        wr32(d, rxdesc::CALLBACK, 0);
        vendor::co_list_push_back(rxring::UPLOAD_LIST as *mut u8, d);
        let waiting = (&raw const WAITING).read() + 1;
        (&raw mut WAITING).write(waiting);
        let s = &raw mut SEEN;
        if waiting > (*s).most_waiting {
            (*s).most_waiting = waiting;
        }
        Upload::Sent
    } else {
        rxring::release_in_order(d);
        Upload::NotSent
    }
}

/// The frame of `d` as a packet for the host, queued or batched; the ring's
/// read pointer past it either way. False: not sent (marked so).
unsafe fn transfer(d: *mut u8, len: u32) -> bool {
    let mut payload = Chain::EMPTY;
    let (whole, end) = payload_chain(rd32(d, rxdesc::FIRST_RBD) as *mut u8, len, &mut payload);
    phy::get_channel(d.add(PHY_INFO), 0);
    let hdr = if whole { pktmem::desc_alloc_for(transfer as *const () as u32) } else { core::ptr::null_mut() };
    let sent = !hdr.is_null();
    if sent {
        let count = payload.count + 1;
        wr32(hdr, D_CTRL, rd32(hdr, D_CTRL) & !D_COUNT | (count << D_COUNT_SHIFT) & D_COUNT);
        fill(hdr, d.add(HDR_AT) as u32, payload.first as u32, HDR_LEN, false);
        let s = &raw mut SEEN;
        (*s).descs = (*s).descs.wrapping_add(count);
        if payload.count > 1 {
            count!(multi_rbd);
        }
        let bytes = payload.bytes + HDR_LEN;
        if batching() {
            batch(hdr, payload.last, count, bytes);
        } else {
            count!(queued);
            tohost::queue(hdr, count, payload.last);
        }
    } else {
        if whole {
            count!(no_desc);
        }
        log::event("rx_not_sent", &[d as u32, len, payload.count]);
        wr8(d, rxdesc::FLAGS, rd8(d, rxdesc::FLAGS) | FLAG_NOT_SENT);
        let mut p = payload.first;
        let mut i = 0;
        while i < payload.count {
            let next = rd32(p, D_NEXT) as *mut u8;
            pktmem::desc_free(p);
            p = next;
            i += 1;
        }
    }
    rxring::go_to_last_rbd(d, end);
    sent
}

/// `sdio_desc_fill`.
unsafe fn fill(d: *mut u8, buf: u32, next: u32, len: u32, last: bool) {
    wr32(d, D_CTRL, rd32(d, D_CTRL) & D_KEEP | len & 0xffff | if last { D_LAST } else { 0 });
    wr32(d, D_BUF, buf);
    wr32(d, D_NEXT, next);
}

/// `rxl_payload_transfer_sdio`: a descriptor for each buffer the frame's `len`
/// bytes reach, from `rbd` on, into `chain`. Returns whether all of them are
/// there (descriptors may run out, and the buffer chain may end early), and
/// the buffer it stopped in.
unsafe fn payload_chain(mut rbd: *mut u8, len: u32, chain: &mut Chain) -> (bool, *mut u8) {
    let mut rest = len;
    loop {
        let start = rd32(rbd, RBD_DATA_START);
        let space = (rd32(rbd, RBD_DATA_END).wrapping_add(1) as u16).wrapping_sub(start as u16) as u32;
        let (n, last) = if space > rest { (rest, true) } else { (space, space == rest) };
        let d = pktmem::desc_alloc_for(payload_chain as *const () as u32);
        if d.is_null() {
            return (false, rbd);
        }
        fill(d, start, 0, n, last);
        chain.add(d, n);
        if last {
            return (true, rbd);
        }
        rest -= n;
        let next = rd32(rbd, RBD_NEXT) as *mut u8;
        if next.is_null() {
            count!(short_chain);
            return (false, rbd);
        }
        rbd = next;
    }
}

/// A packet (`first` to `last`, `count` descriptors, `bytes`) into the
/// batch, which goes to the host when it holds the configuration's size.
unsafe fn batch(first: *mut u8, last: *mut u8, count: u32, bytes: u32) {
    let b = &raw mut BATCH;
    if (*b).count == 0 {
        (*b).first = first;
    } else {
        wr32((*b).last, D_NEXT, first as u32);
    }
    (*b).last = last;
    (*b).count += count;
    (*b).bytes += bytes;
    if (*b).bytes >= (rd8(CFG_BATCH_SIZE as *mut u8, 0) as u32) << 9 {
        count!(batches_full);
        queue_batch();
    }
}

unsafe fn queue_batch() {
    let b = &raw mut BATCH;
    tohost::queue((*b).first, (*b).count, (*b).last);
    b.write(Chain::EMPTY);
}

/// The RX event found the ring empty: the batch, if any, goes to the host.
/// Returns whether there was one.
pub unsafe fn flush_batch() -> bool {
    let any = (*(&raw const BATCH)).count != 0;
    if any {
        queue_batch();
    }
    any
}

/// `rxl_upload_done`: the host has taken a packet (called by
/// `tohost::done_evt` for each one). The first sent frame on the upload list
/// goes back to the ring, with the frames not sent in front of it and behind
/// it up to the next sent one. If the RX event stopped for the host, it starts
/// again.
pub unsafe fn upload_done() {
    count!(taken);
    let list = rxring::UPLOAD_LIST as *mut u8;
    let mut sent = false;
    loop {
        let e = rd32(list, 0) as *mut u8;
        if e.is_null() {
            break;
        }
        let not_sent = rd8(e, rxdesc::FLAGS) & FLAG_NOT_SENT != 0;
        if !not_sent {
            if sent {
                break;
            }
            sent = true;
        }
        vendor::co_list_pop_front(list);
        vendor_critical(|| {
            wr8(e, rxdesc::FLAGS, 0);
            rxring::release(e);
        });
        if not_sent {
            count!(released_not_sent);
        } else {
            count!(released_sent);
            let w = &raw mut WAITING;
            w.write(w.read().saturating_sub(1));
        }
    }
    if !sent {
        count!(nothing_sent);
    }
    let stopped = rxring::NO_HOST_BUFFER as *mut u8;
    if rd8(stopped, 0) != 0 {
        count!(restarts);
        vendor::ke_evt_set(EVT_RX);
        wr8(stopped, 0, 0);
    }
}

/// The kernel event the IPC host interface raises for RX status descriptors
/// waiting for it (bit 20); set only by an interrupt the SDIO host never
/// has, and there are no such descriptors any more.
pub unsafe extern "C" fn upload_evt() {
    vendor::ke_evt_clear(vendor::KE_EVT_RX_UPLOAD);
}

/// The kernel event of the vendor's that released every frame on the upload
/// list at once (bit 21, the other hosts' interrupt mitigation): set only by
/// IRQ 55, which is never enabled. Should it come, it is noted and cleared.
pub unsafe extern "C" fn release_evt() {
    vendor::ke_evt_clear(EVT_RELEASE);
    log::event("rx_release_evt", &[]);
}
