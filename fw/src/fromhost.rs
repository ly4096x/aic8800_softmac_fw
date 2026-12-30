// SPDX-License-Identifier: MIT
//! Data packets from the host.
//!
//! The controller receives each packet into a data block it was given (a
//! descriptor a block, in a queue of free ones); its interrupt (`sdio`)
//! notes the descriptors and sets a kernel event. The event's handler here
//! makes a TX descriptor of each packet and hangs it on its interface's list
//! for the TX scheduler (`txsched`). And the
//! controller is kept supplied with free blocks: up to a number from the
//! configuration by a kernel event of its own, and one for one where the
//! lower MAC has freed a TX buffer.

use crate::mem::{irq_restore, irq_save, rd16, rd32, rd8, reg_rd, reg_wr, vendor_critical, wr16, wr32, wr8};
use crate::vendor::{self, hostif, txdesc, vif_info};
use crate::{hostmsg, log, pktmem};

/// The controller's registers used here.
const LOCK: usize = vendor::REG_SDIO + 0x148;
const UNLOCK: usize = vendor::REG_SDIO + 0x14c;
/// The queue of free buffers for data from the host: its first descriptor,
/// and how many there are (what the host reads as its flow control [I]).
const FREE_HEAD: usize = vendor::REG_SDIO + 0x150;
const FREE_COUNT: usize = vendor::REG_SDIO + 0x154;
const LOCK_FREE: u32 = 0x1;

/// A descriptor: the buffer, the next descriptor, the length.
const D_BUFFER: usize = 0;
const D_NEXT: usize = 4;
const D_LENGTH: usize = 8;

/// What arrives in a buffer: the 28 bytes of `struct hostdesc`, then the
/// frame.
const HOSTDESC: usize = 28;
const HD_AC: usize = 22;
const HD_VIF: usize = 24;
const HD_FLAGS: usize = 26;
/// `hostdesc.flags`: a management frame (or any frame that is complete as
/// it is); a bit that is the firmware's to set, not the host's [I: the
/// reference's "under a Block Ack agreement"].
const TXU_MGMT: u16 = 0x0008;
const TXU_UNDER_BA: u16 = 0x0002;
/// Access categories, and the one management frames are counted under.
const ACS: usize = 5;
const AC_MGMT: usize = 3;
/// The vendor's code hands the controller no more blocks when fewer than
/// this are free.
const BLOCKS_KEPT: usize = 5;

/// For the host to read out of the chip (`tools/exp-smac.sh fromhost`).
#[repr(C)]
struct Seen {
    /// Packets made into frames: data, management.
    data: u32,
    mgmt: u32,
    /// Packets with a checksum error; for an interface that is not active;
    /// that made no sense (no buffer, no such interface or category, no TX
    /// descriptor).
    crc: u32,
    inactive: u32,
    bad: u32,
    /// Blocks handed to the controller; times there was no block, or no
    /// descriptor, to hand.
    given: u32,
    no_block: u32,
    no_desc: u32,
    /// Times `replenish` stopped to wait for a block to come back.
    waits: u32,
}

// (`used`: read as one block by the host)
#[used]
static mut SEEN: Seen = Seen { data: 0, mgmt: 0, crc: 0, inactive: 0, bad: 0, given: 0, no_block: 0, no_desc: 0, waits: 0 };

/// Counts, and logs the first eight of a kind.
unsafe fn note(count: *mut u32, name: &str, values: &[u32]) {
    let n = count.read().wrapping_add(1);
    count.write(n);
    if n <= 8 {
        log::event(name, values);
    }
}

#[inline(always)]
unsafe fn headroom() -> usize {
    rd32(hostif::HEADROOM as *mut u8, 0) as usize
}

// ---- packets ----------------------------------------------------------------

/// The kernel event of data packets from the host (the vendor's
/// `sdio_rx_evt`).
pub unsafe extern "C" fn arrived_evt() {
    let seen = &raw mut SEEN;
    let list = hostif::DATA_IN as *mut u8;
    let buffers = hostif::BUFFERS as *mut u8;
    let headroom = headroom();
    loop {
        let entry = rd32(list, 0) as *mut u8;
        if entry.is_null() {
            let empty = vendor_critical(|| {
                let empty = rd32(list, 0) == 0;
                if empty {
                    vendor::ke_evt_clear(hostif::EVT_DATA_IN);
                }
                empty
            });
            if empty {
                break;
            }
            continue;
        }
        let count = rd8(entry, hostif::IN_COUNT);
        let errors = rd8(entry, hostif::IN_ERRORS);
        let mut desc = rd32(entry, hostif::IN_FIRST) as *mut u8;
        let mut left = count;
        while left != 0 && !desc.is_null() {
            let buffer = rd32(desc, D_BUFFER) as *mut u8;
            let next = rd32(desc, D_NEXT) as *mut u8;
            pktmem::desc_free(desc);
            if buffer.is_null() {
                note(&raw mut (*seen).bad, "fromhost_bad", &[0, desc as u32]);
            } else if errors != 0 {
                note(&raw mut (*seen).crc, "fromhost_crc", &[errors as u32]);
                pktmem::free(buffer.sub(headroom));
            } else {
                frame(buffer, headroom);
            }
            desc = next;
            left -= 1;
        }
        if left != 0 {
            note(&raw mut (*seen).bad, "fromhost_bad", &[1, left as u32]);
        }
        wr16(
            buffers,
            hostif::BUF_DATA_QUEUED,
            rd16(buffers, hostif::BUF_DATA_QUEUED).wrapping_sub(count as u16),
        );
        vendor_critical(|| {
            vendor::co_list_pop_front(list);
            let used = hostif::DATA_IN_USED as *mut u8;
            used.write_volatile(used.read_volatile().wrapping_sub(1));
        });
    }
    vendor::ke_evt_set(hostif::EVT_TX_SCHED);
    vendor::ke_evt_set(hostif::EVT_REPLENISH);
}

/// One packet: a TX descriptor for it, on its interface's list.
unsafe fn frame(buffer: *mut u8, headroom: usize) {
    let seen = &raw mut SEEN;
    let block = buffer.sub(headroom);
    let vif_idx = rd8(buffer, HD_VIF) as usize;
    let mgmt = rd16(buffer, HD_FLAGS) & TXU_MGMT != 0;
    if vif_idx >= vendor::VIF_MAX {
        // (the vendor's took any number for an interface)
        note(&raw mut (*seen).bad, "fromhost_bad", &[2, vif_idx as u32]);
        pktmem::free(block);
        return;
    }
    let vif = (vendor::VIF_INFO_TAB + vif_idx * vendor::VIF_INFO_SIZE) as *mut u8;
    let ac = if mgmt {
        AC_MGMT
    } else {
        if rd8(vif, vif_info::ACTIVE) == 0 {
            (*seen).inactive = (*seen).inactive.wrapping_add(1);
            pktmem::free(block);
            return;
        }
        let ac = rd8(buffer, HD_AC) as usize;
        if ac >= ACS {
            // (the vendor's logged it and went on with the number)
            note(&raw mut (*seen).bad, "fromhost_bad", &[3, ac as u32]);
            pktmem::free(block);
            return;
        }
        ac
    };
    let desc = crate::txreset::txdesc_get();
    if desc.is_null() {
        note(&raw mut (*seen).bad, "fromhost_bad", &[4, 0]);
        pktmem::free(block);
        return;
    }

    let hw = rd32(desc, txdesc::HW_DESC) as *mut u8;
    wr32(desc, txdesc::LMAC_AGG_DESC, 0);
    let pending = (hostif::TX_PENDING + ac) as *mut u8;
    pending.write_volatile(pending.read_volatile().wrapping_add(1));
    wr32(hw, 0x48, 0);
    wr32(hw, 0x04, 0);
    wr32(desc, txdesc::BUF_CONTROL, 0);
    crate::mem::copy(desc.add(4), buffer, HOSTDESC);
    let flags = rd16(desc, txdesc::FLAGS);
    // hostdesc.flags_ext is the host's stale memory
    wr16(desc, 0x06, 0);
    wr32(desc, 0x54, 0);
    wr16(desc, txdesc::LMAC_STATUS_HI, 0);
    wr8(desc, 0x42, 0);
    wr32(desc, txdesc::UMAC_FLAGS, 0);
    wr32(desc, txdesc::BUFFER, block as u32);
    wr16(desc, txdesc::FLAGS, flags & !TXU_UNDER_BA);

    if mgmt {
        (*seen).mgmt = (*seen).mgmt.wrapping_add(1);
        vendor::co_list_push_back(vif.add(hostif::VIF_TX_MGMT), desc);
        return;
    }
    let sta = rd8(desc, txdesc::STAID) as usize;
    let tid = rd8(desc, txdesc::TID) as usize;
    if sta < 32 && tid < 9 {
        let bytes = (hostif::TX_BYTES + (sta * 9 + tid) * 4) as *mut u32;
        bytes.write_volatile(bytes.read_volatile().wrapping_add(rd16(desc, txdesc::PACKET_LEN) as u32));
    }
    crate::stamgmt::frame_in(sta);
    (*seen).data = (*seen).data.wrapping_add(1);
    vendor::co_list_push_back(vif.add(hostif::VIF_TX_LISTS + ac * 8), desc);
}

// ---- blocks for the controller ------------------------------------------------

/// A free data block for the controller, behind the ones it has. `caller`
/// names who asked, for the packet memory's count of missing descriptors.
unsafe fn give(caller: u32) -> bool {
    let seen = &raw mut SEEN;
    let buffers = hostif::BUFFERS as *mut u8;
    let block = pktmem::data_alloc();
    if block.is_null() {
        (*seen).no_block = (*seen).no_block.wrapping_add(1);
        return false;
    }
    let desc = pktmem::desc_alloc_for(caller);
    if desc.is_null() {
        pktmem::free(block);
        (*seen).no_desc = (*seen).no_desc.wrapping_add(1);
        return false;
    }
    wr32(desc, D_BUFFER, block.add(headroom()) as u32);
    wr32(desc, D_NEXT, 0);
    wr32(desc, D_LENGTH, 0);
    let primask = irq_save();
    reg_wr(LOCK, LOCK_FREE);
    while reg_rd(LOCK) & (LOCK_FREE << 1) != 0 {}
    let last = rd32(buffers, hostif::BUF_DATA_LAST) as *mut u8;
    if reg_rd(FREE_COUNT) == 0 {
        reg_wr(FREE_HEAD, desc as u32);
    } else if !last.is_null() {
        wr32(last, D_NEXT, desc as u32);
    }
    wr32(buffers, hostif::BUF_DATA_LAST, desc as u32);
    wr16(buffers, hostif::BUF_DATA_QUEUED, rd16(buffers, hostif::BUF_DATA_QUEUED).wrapping_add(1));
    reg_wr(FREE_COUNT, reg_rd(FREE_COUNT).wrapping_add(1) & 0xffff);
    reg_wr(UNLOCK, LOCK_FREE);
    irq_restore(primask);
    (*seen).given = (*seen).given.wrapping_add(1);
    true
}

/// The vendor's `host_sdio_replenish_rx_queue`: the message buffers first,
/// then data blocks until the controller has as many as the configuration
/// says, as long as the packet memory keeps a few.
pub unsafe extern "C" fn replenish() -> u32 {
    let buffers = hostif::BUFFERS as *mut u8;
    let cfg = hostif::CFG as *mut u8;
    let wanted = rd16(cfg, hostif::CFG_DATA_BUFFERS);
    hostmsg::replenish(buffers);
    while rd16(buffers, hostif::BUF_DATA_QUEUED) < wanted {
        if pktmem::data_free() < BLOCKS_KEPT {
            wait_for_block();
            break;
        }
        if !give(replenish as *const () as u32) {
            if rd16(buffers, hostif::BUF_DATA_QUEUED) < rd16(cfg, hostif::CFG_DATA_BUFFERS_LOW) {
                wait_for_block();
            }
            break;
        }
    }
    1
}

/// Set while the controller is short of blocks and none could be given: the
/// next block or descriptor that comes back starts `replenish` again. (The
/// vendor's set the event again at once, and the kernel ran it again and
/// again until a block came back: 22.7 million runs for 521 thousand blocks
/// in a session's downlink.)
static mut WAITING: bool = false;

unsafe fn wait_for_block() {
    let s = &raw mut SEEN;
    (*s).waits = (*s).waits.wrapping_add(1);
    (&raw mut WAITING).write_volatile(true);
}

/// A data block or a descriptor has come back to the packet memory (from
/// thread mode or an interrupt): `replenish` again if it waits for one.
pub unsafe fn block_back() {
    let primask = irq_save();
    let waiting = (&raw const WAITING).read_volatile();
    if waiting {
        (&raw mut WAITING).write_volatile(false);
    }
    irq_restore(primask);
    if waiting {
        vendor::ke_evt_set(hostif::EVT_REPLENISH);
    }
}

/// The kernel event that asks for it.
pub unsafe extern "C" fn replenish_evt() {
    vendor::ke_evt_clear(hostif::EVT_REPLENISH);
    replenish();
}

/// The lower MAC has freed a TX buffer, and the controller gets a block for it
/// at once.
pub unsafe extern "C" fn replenish_one() {
    give(replenish_one as *const () as u32);
}
