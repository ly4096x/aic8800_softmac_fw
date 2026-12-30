// SPDX-License-Identifier: MIT
//! Messages between the host and the firmware.
//!
//! From the host: the controller receives a message into a buffer it was
//! given, its interrupt (`sdio`) notes the descriptor and sets a
//! kernel event; the event's handler here makes a kernel message of what
//! arrived, source "the host", and sends it to its task. To the host: a
//! kernel message whose destination is no local task, a TX confirm or a
//! line of debug output becomes a packet in a block of the packet memory,
//! hung on the controller's queue of messages for the host; when the host
//! has taken it the interrupt sets another event, whose handler here gives
//! block and descriptor back.

use crate::mem::{irq_restore, irq_save, rd16, rd32, rd8, reg_rd, reg_wr, vendor_critical, wr16, wr32, wr8};
use crate::vendor::{self, hostif, ke_msg};
use crate::{log, pktmem};

/// The controller's registers used here.
const LOCK: usize = vendor::REG_SDIO + 0x148;
const UNLOCK: usize = vendor::REG_SDIO + 0x14c;
/// The queue of messages for the host: its first descriptor, and how many.
const OUT_HEAD: usize = vendor::REG_SDIO + 0x168;
const OUT_COUNT: usize = vendor::REG_SDIO + 0x16c;
/// The queue of free buffers for messages from the host.
const IN_HEAD: usize = vendor::REG_SDIO + 0x1b4;
const IN_COUNT: usize = vendor::REG_SDIO + 0x1b8;
/// The two queues' lock bits; the bit above each reads 1 until the lock is had.
const LOCK_OUT: u32 = 0x40;
const LOCK_IN: u32 = 0x400;

/// A descriptor: the buffer, the next descriptor, and the length with bit
/// 31 on the last descriptor of a packet.
const D_BUFFER: usize = 0;
const D_NEXT: usize = 4;
const D_LENGTH: usize = 8;
const D_LAST: u32 = 0x8000_0000;

/// A packet's bus header, and the types of packets that are not data.
const BUS_HEADER: usize = 4;
const TYPE_MSG: u8 = 0x11;
/// A message packet behind the bus header: id, destination, source and
/// length of the parameters (u16 each), a pattern, the parameters.
const M_ID: usize = 4;
const M_DEST: usize = 6;
const M_SRC: usize = 8;
const M_LEN: usize = 10;
const M_PATTERN: usize = 12;
const M_PARAM: usize = 16;
const PATTERN: u32 = 0xadde_de2a;
/// A message with fewer bytes of parameters than this goes into a small
/// block, a longer one into a data block.
const SMALL_PARAM: usize = 109;
/// The parameters copied at most (the length fields say what the message
/// has: the vendor's did the same).
const PARAM_MAX: usize = 1024;
/// What a message block holds behind the packet's 12 bytes of header.
const IN_PARAM_MAX: usize = 1596 - 12;
/// What a small block holds behind the bus header.
const SMALL_DATA_MAX: usize = 124 - BUS_HEADER;

/// The wake-up is repeated after this many microseconds.
const WAKE_AGAIN: u32 = 10_000;

/// What went wrong, for the host to read out of the chip
/// (`tools/exp-smac.sh hostmsg`). Each also writes a line into the log, the
/// first few times.
#[repr(C)]
struct Seen {
    /// Messages from the host, and to it (kernel messages, other packets).
    from_host: u32,
    to_host: u32,
    packets: u32,
    /// A message from the host with a checksum error, or too long.
    bad_in: u32,
    /// No block, no descriptor or no kernel message for one.
    no_block: u32,
    no_desc: u32,
    no_kmsg: u32,
    /// Messages for the host dropped because the lower MAC said so.
    held: u32,
    /// Packets for the host cut to what a small block holds.
    cut: u32,
}

// (`used`: the host reads it as one block, so the compiler must not take
// the structure apart, as it does when every access names a field)
#[used]
static mut SEEN: Seen =
    Seen { from_host: 0, to_host: 0, packets: 0, bad_in: 0, no_block: 0, no_desc: 0, no_kmsg: 0, held: 0, cut: 0 };

/// Counts, and logs the first eight of a kind.
unsafe fn note(count: *mut u32, name: &str, values: &[u32]) {
    let n = count.read().wrapping_add(1);
    count.write(n);
    if n <= 8 {
        log::event(name, values);
    }
}

#[inline(always)]
unsafe fn header(param: *mut u8, field: usize) -> u16 {
    param.sub(field).cast::<u16>().read()
}

// ---- to the host --------------------------------------------------------------

/// The kernel's `ke_msg_send`: the message `param` belongs to goes to its
/// task's queue, or, when the destination is no local task, to the host.
#[inline(never)]
pub unsafe extern "C" fn ke_msg_send(param: *mut u8) {
    let msg = param.sub(ke_msg::HEADER);
    if header(param, ke_msg::DEST) as u8 <= ke_msg::LAST_LOCAL_TASK {
        vendor::co_list_push_back(vendor::KE_QUEUE_SENT as *mut u8, msg);
        vendor::ke_evt_set(vendor::KE_EVT_MESSAGE);
        return;
    }
    let seen = &raw mut SEEN;
    if (vendor::KE_NO_HOST_MSG as *const u8).read_volatile() != 0 {
        (*seen).held = (*seen).held.wrapping_add(1);
    } else {
        forward(param);
    }
    vendor::ke_free(msg);
}

/// A kernel message as a packet for the host.
unsafe fn forward(param: *mut u8) {
    let seen = &raw mut SEEN;
    let id = header(param, ke_msg::ID);
    let len = header(param, ke_msg::LEN) as usize;
    let block = if len < SMALL_PARAM { pktmem::small_alloc() } else { pktmem::data_alloc() };
    if block.is_null() {
        note(&raw mut (*seen).no_block, "hostmsg_no_block", &[id as u32, len as u32]);
        return;
    }
    let desc = pktmem::desc_alloc_for(forward as *const () as u32);
    if desc.is_null() {
        // (the vendor's lost the block here)
        pktmem::free(block);
        note(&raw mut (*seen).no_desc, "hostmsg_no_desc", &[id as u32, len as u32]);
        return;
    }
    wr8(block, 0, (len + 12) as u8);
    wr8(block, 1, ((len + 12) >> 8) as u8);
    wr8(block, 2, TYPE_MSG);
    wr8(block, 3, 0);
    wr16(block, M_ID, id);
    wr16(block, M_DEST, header(param, ke_msg::DEST));
    wr16(block, M_SRC, header(param, ke_msg::SRC));
    wr16(block, M_LEN, len as u16);
    block.add(M_PATTERN).cast::<u32>().write_unaligned(PATTERN);
    if len != 0 {
        crate::mem::copy(block.add(M_PARAM), param, if len > PARAM_MAX { PARAM_MAX } else { len });
    }
    wr32(desc, D_BUFFER, block as u32);
    wr32(desc, D_NEXT, 0);
    wr32(desc, D_LENGTH, ((len + M_PARAM) as u32 & 0xffff) | D_LAST);
    (*seen).to_host = (*seen).to_host.wrapping_add(1);
    queue(desc);
}

/// A packet of `kind` for the host with `len` bytes of `data`, in a small
/// block. The lower MAC's TX confirm (type 0x12) and the debug output for the
/// host (0x13) come this way.
pub unsafe extern "C" fn packet(kind: u32, data: *const u8, len: u32) {
    let seen = &raw mut SEEN;
    let mut len = len as usize;
    if len > SMALL_DATA_MAX {
        // (the vendor's wrote past the block: its debug output hands over
        // up to 124 bytes, four more than a small block holds)
        note(&raw mut (*seen).cut, "hostmsg_cut", &[kind, len as u32]);
        len = SMALL_DATA_MAX;
    }
    let block = pktmem::small_alloc_for(4);
    if block.is_null() {
        note(&raw mut (*seen).no_block, "hostmsg_no_block", &[kind << 16, len as u32]);
        return;
    }
    let desc = pktmem::desc_alloc_for(packet as *const () as u32);
    if desc.is_null() {
        pktmem::free(block);
        note(&raw mut (*seen).no_desc, "hostmsg_no_desc", &[kind << 16, len as u32]);
        return;
    }
    wr8(block, 0, len as u8);
    wr8(block, 1, (len >> 8) as u8 & 0xf);
    wr8(block, 2, kind as u8);
    wr8(block, 3, 0);
    crate::mem::copy(block.add(BUS_HEADER), data, len);
    wr32(desc, D_BUFFER, block as u32);
    wr32(desc, D_NEXT, 0);
    // (the vendor's kept bits 16 to 30 of whatever the descriptor held
    // before; its other path for messages writes zeroes there, as here)
    wr32(desc, D_LENGTH, (len + BUS_HEADER) as u32 | D_LAST);
    (*seen).packets = (*seen).packets.wrapping_add(1);
    queue(desc);
}

/// Hangs a packet's descriptor on the controller's queue of messages for the
/// host.
pub unsafe extern "C" fn queue(desc: *mut u8) {
    // the section is the vendor's kind: the lower MAC's timer is set in it
    vendor_critical(|| {
        wake_host();
        reg_wr(LOCK, LOCK_OUT);
        while reg_rd(LOCK) & (LOCK_OUT << 1) != 0 {}
        if reg_rd(OUT_HEAD) == 0 {
            reg_wr(OUT_HEAD, desc as u32);
        } else {
            let last = rd32(hostif::MSG_OUT_LAST as *mut u8, 0) as *mut u8;
            wr32(last, D_NEXT, desc as u32);
        }
        reg_wr(OUT_COUNT, reg_rd(OUT_COUNT).wrapping_add(1));
        let flags = hostif::OUT_FLAGS as *mut u8;
        flags.write_volatile(flags.read_volatile() | 2);
        reg_wr(UNLOCK, LOCK_OUT);
        wr32(hostif::MSG_OUT_LAST as *mut u8, 0, desc as u32);
    });
}

/// Before a packet is queued for a host that has put the interface into
/// low power: its wake-up line is driven, once until it has taken a packet
/// (the interrupt takes the line back), and again when the configuration
/// asks for it and 10 ms have gone by. In a critical section of the
/// vendor's kind.
pub unsafe fn wake_host() {
    let low_power = hostif::LOW_POWER as *const u8;
    if low_power.read_volatile() != 1 {
        return;
    }
    let woken = hostif::HOST_WOKEN as *mut u8;
    let timer = hostif::WAKE_TIMER as *mut u8;
    let again = (hostif::CFG_WAKE_TIMER as *const u8).read_volatile() == 1;
    if woken.read_volatile() == 0 {
        woken.write_volatile(1);
    } else if !again || vendor::mm_timer_active(timer) != 0 {
        return;
    }
    crate::gpio::wake_line(hostif::WAKE_LINE, true);
    if again {
        vendor::mm_timer_set(timer, reg_rd(vendor::REG_TIME).wrapping_add(WAKE_AGAIN));
    }
}

/// The kernel event of messages that have gone to the host: their blocks
/// and descriptors come back.
pub unsafe extern "C" fn done_evt() {
    let list = hostif::MSG_OUT_DONE as *mut u8;
    loop {
        let entry = rd32(list, 0) as *mut u8;
        if entry.is_null() {
            // (the vendor's cleared the event whatever the interrupt had
            // noted since it found the list empty)
            if vendor_critical(|| quiet(list, hostif::EVT_MSG_OUT_DONE)) {
                return;
            }
            continue;
        }
        let mut desc = rd32(entry, hostif::DONE_FIRST) as *mut u8;
        let mut left = rd16(entry, hostif::DONE_COUNT);
        while left != 0 && !desc.is_null() {
            let next = rd32(desc, D_NEXT) as *mut u8;
            pktmem::free(rd32(desc, D_BUFFER) as *mut u8);
            pktmem::desc_free(desc);
            desc = next;
            left -= 1;
        }
        vendor_critical(|| {
            vendor::co_list_pop_front(list);
            let used = hostif::MSG_OUT_USED as *mut u8;
            used.write_volatile(used.read_volatile().wrapping_sub(1));
        });
    }
}

/// With interrupts masked: clears a kernel event when the list its handler
/// works off is empty, and says whether it was.
unsafe fn quiet(list: *mut u8, event: u32) -> bool {
    if rd32(list, 0) != 0 {
        return false;
    }
    vendor::ke_evt_clear(event);
    true
}

// ---- from the host ------------------------------------------------------------

/// The kernel event of messages from the host.
pub unsafe extern "C" fn arrived_evt() {
    let seen = &raw mut SEEN;
    let list = hostif::MSG_IN as *mut u8;
    let buffers = hostif::BUFFERS as *mut u8;
    loop {
        let entry = rd32(list, 0) as *mut u8;
        if entry.is_null() {
            let done = vendor_critical(|| {
                let empty = quiet(list, hostif::EVT_MSG_IN);
                if empty {
                    vendor::ke_evt_set(hostif::EVT_REPLENISH);
                }
                empty
            });
            if done {
                return;
            }
            continue;
        }
        let count = rd8(entry, hostif::IN_COUNT);
        let errors = rd8(entry, hostif::IN_ERRORS);
        let mut desc = rd32(entry, hostif::IN_FIRST) as *mut u8;
        let mut left = count;
        while left != 0 && !desc.is_null() {
            let block = rd32(desc, D_BUFFER) as *mut u8;
            let next = rd32(desc, D_NEXT) as *mut u8;
            pktmem::desc_free(desc);
            if errors == 0 {
                deliver(block);
            } else {
                note(&raw mut (*seen).bad_in, "hostmsg_crc", &[errors as u32]);
            }
            pktmem::msg_free(block);
            // (as the vendor's: the count of buffers at the controller goes
            // down only below, so this queues one only when the controller
            // was short already; the event set at the end sees to the rest)
            replenish(buffers);
            desc = next;
            left -= 1;
        }
        wr16(buffers, hostif::BUF_MSG_QUEUED, rd16(buffers, hostif::BUF_MSG_QUEUED).wrapping_sub(count as u16));
        vendor_critical(|| {
            vendor::co_list_pop_front(list);
            let used = hostif::MSG_IN_USED as *mut u8;
            used.write_volatile(used.read_volatile().wrapping_sub(1));
        });
    }
}

/// The vendor's `emb_kmsg_hdlr`: what the host sent, in a message block (the
/// packet without its bus header: a word that says nothing, id, destination,
/// source, length, parameters), becomes a kernel message from "the host",
/// whatever source it names, and is sent.
pub unsafe extern "C" fn deliver(block: *mut u8) {
    let seen = &raw mut SEEN;
    let id = rd16(block, 4) as u32;
    let dest = rd16(block, 6) as u32;
    let len = rd16(block, 10) as usize;
    if len > IN_PARAM_MAX {
        note(&raw mut (*seen).bad_in, "hostmsg_long", &[id, len as u32]);
        return;
    }
    let param = vendor::ke_msg_alloc(id, dest, ke_msg::TASK_HOST, len as u32);
    if param.is_null() {
        note(&raw mut (*seen).no_kmsg, "hostmsg_no_kmsg", &[id, len as u32]);
        return;
    }
    if len != 0 {
        crate::mem::copy(param, block.add(12), len);
    }
    (*seen).from_host = (*seen).from_host.wrapping_add(1);
    ke_msg_send(param);
}

/// The vendor's `sdio_replenish_rx_msgqueue`: keeps two buffers for messages
/// from the host at the controller. `buffers` is the vendor's record of what
/// is there (`hostif::BUFFERS`); the vendor's code for the data buffers still
/// calls this first.
pub unsafe extern "C" fn replenish(buffers: *mut u8) {
    let seen = &raw mut SEEN;
    while rd16(buffers, hostif::BUF_MSG_QUEUED) < 2 {
        let block = pktmem::msg_alloc();
        if block.is_null() {
            note(&raw mut (*seen).no_block, "hostmsg_no_block", &[0xffff_ffff, 0]);
            break;
        }
        let desc = pktmem::desc_alloc_for(replenish as *const () as u32);
        if desc.is_null() {
            pktmem::msg_free(block);
            note(&raw mut (*seen).no_desc, "hostmsg_no_desc", &[0xffff_ffff, 0]);
            break;
        }
        wr32(desc, D_BUFFER, block as u32);
        wr32(desc, D_NEXT, 0);
        wr32(desc, D_LENGTH, 0);
        let primask = irq_save();
        reg_wr(LOCK, LOCK_IN);
        while reg_rd(LOCK) & (LOCK_IN << 1) != 0 {}
        let last = rd32(buffers, hostif::BUF_MSG_LAST) as *mut u8;
        if reg_rd(IN_COUNT) & 0xff == 0 {
            reg_wr(IN_HEAD, desc as u32);
        } else if !last.is_null() {
            wr32(last, D_NEXT, desc as u32);
        }
        wr32(buffers, hostif::BUF_MSG_LAST, desc as u32);
        wr16(buffers, hostif::BUF_MSG_QUEUED, rd16(buffers, hostif::BUF_MSG_QUEUED) + 1);
        reg_wr(IN_COUNT, reg_rd(IN_COUNT).wrapping_add(1) & 0xff);
        reg_wr(UNLOCK, LOCK_IN);
        irq_restore(primask);
    }
    if rd16(buffers, hostif::BUF_MSG_QUEUED) < 2 {
        vendor::ke_evt_set(hostif::EVT_REPLENISH);
    }
}
