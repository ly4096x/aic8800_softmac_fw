// SPDX-License-Identifier: MIT
//! Data packets for the host: received frames.
//!
//! The lower MAC's RX upload (`rx`) makes a chain of
//! descriptors of each frame (a status header and the frame's pieces in the
//! MAC hardware's RX buffers) and has it queued at the controller: `queue`
//! here. When the host has read packets the controller's interrupt (`sdio`)
//! notes their descriptors and sets a kernel event: the handler here gives
//! the descriptors back and tells the upload, a frame at a time, that it
//! may release what it received the frame into.

use crate::mem::{rd16, rd32, rd8, reg_rd, reg_wr, vendor_critical, wr32};
use crate::vendor::{self, hostif};
use crate::{hostmsg, pktmem};

/// The controller's registers used here.
const LOCK: usize = vendor::REG_SDIO + 0x148;
const UNLOCK: usize = vendor::REG_SDIO + 0x14c;
/// The queue of data packets for the host: its first descriptor, and how
/// many descriptors there are.
const OUT_HEAD: usize = vendor::REG_SDIO + 0x170;
const OUT_COUNT: usize = vendor::REG_SDIO + 0x174;
const LOCK_OUT: u32 = 0x100;

/// A descriptor: the next one, and in the first of a packet, in the top
/// byte of its third word, how many the packet has (bits 0 to 6).
const D_NEXT: usize = 4;
const D_COUNT: usize = 11;

/// For the host to read out of the chip (`tools/exp-smac.sh tohost`).
#[repr(C)]
struct Seen {
    /// Calls that queued descriptors, and the descriptors.
    queued: u32,
    queued_descs: u32,
    /// Packets the host has taken, and their descriptors.
    packets: u32,
    descs: u32,
}

// (`used`: read as one block by the host)
#[used]
static mut SEEN: Seen = Seen { queued: 0, queued_descs: 0, packets: 0, descs: 0 };

/// `count` descriptors from `first` to `last`, one packet or several, go
/// behind what the controller has for the host.
pub unsafe extern "C" fn queue(first: *mut u8, count: u32, last: *mut u8) {
    let seen = &raw mut SEEN;
    (*seen).queued = (*seen).queued.wrapping_add(1);
    (*seen).queued_descs = (*seen).queued_descs.wrapping_add(count);
    // the section is the vendor's kind: the lower MAC's timer is set in it
    vendor_critical(|| {
        hostmsg::wake_host();
        reg_wr(LOCK, LOCK_OUT);
        while reg_rd(LOCK) & (LOCK_OUT << 1) != 0 {}
        if reg_rd(OUT_HEAD) == 0 {
            reg_wr(OUT_HEAD, first as u32);
        } else {
            let tail = rd32(hostif::DATA_OUT_LAST as *mut u8, 0) as *mut u8;
            wr32(tail, D_NEXT, first as u32);
        }
        reg_wr(OUT_COUNT, reg_rd(OUT_COUNT).wrapping_add(count));
        let flags = hostif::OUT_FLAGS as *mut u8;
        flags.write_volatile(flags.read_volatile() | 1);
        reg_wr(UNLOCK, LOCK_OUT);
        wr32(hostif::DATA_OUT_LAST as *mut u8, 0, last as u32);
    });
}

/// The kernel event of data packets that have gone to the host.
pub unsafe extern "C" fn done_evt() {
    let seen = &raw mut SEEN;
    let list = hostif::DATA_OUT_DONE as *mut u8;
    loop {
        let entry = rd32(list, 0) as *mut u8;
        if entry.is_null() {
            // (cleared only when the list is empty with interrupts masked:
            // the vendor's cleared it over what the interrupt had just noted)
            let empty = vendor_critical(|| {
                let empty = rd32(list, 0) == 0;
                if empty {
                    vendor::ke_evt_clear(hostif::EVT_DATA_OUT_DONE);
                }
                empty
            });
            if empty {
                return;
            }
            continue;
        }
        let count = rd16(entry, hostif::DONE_COUNT);
        let mut desc = rd32(entry, hostif::DONE_FIRST) as *mut u8;
        // the descriptors of one packet after the other: `first` is where
        // the next packet begins
        let mut i: u16 = 0;
        let mut first: u16 = 0;
        while i < count && !desc.is_null() {
            let next = rd32(desc, D_NEXT) as *mut u8;
            if i == first {
                crate::rx::upload_done();
                first = first.wrapping_add((rd8(desc, D_COUNT) & 0x7f) as u16);
                (*seen).packets = (*seen).packets.wrapping_add(1);
            }
            pktmem::desc_free(desc);
            (*seen).descs = (*seen).descs.wrapping_add(1);
            desc = next;
            i += 1;
        }
        vendor_critical(|| {
            vendor::co_list_pop_front(list);
            let used = hostif::DATA_OUT_USED as *mut u8;
            used.write_volatile(used.read_volatile().wrapping_sub(1));
        });
    }
}
