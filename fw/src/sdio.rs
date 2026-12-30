// SPDX-License-Identifier: MIT
//! The SDIO slave controller: its interrupt, and the set-up of the host
//! interface at start.
//!
//! The controller works on queues of descriptors. Its interrupt says what
//! has happened to them; the handler here notes each transfer in an entry
//! of a ring, hangs the entry on a list and sets a kernel event, and the
//! events' handlers (`fromhost`, `hostmsg`, `tohost`) do the rest outside
//! the interrupt. The rings and lists lie where the vendor's code had them:
//! the room is there, and ours is short.

use crate::mem::{rd32, reg_rd, reg_wr, wr16, wr32, wr8};
use crate::vendor::{self, hostif};
use crate::{fromhost, hostmsg, log, pktmem};

const R: usize = vendor::REG_SDIO;
/// Bit 2: the host has enabled the function (the boot ROM saw to that).
const FUNC_STATE: usize = R + 0x04;
/// A timing value in its low 12 bits [not known what of].
const TIMING: usize = R + 0x0c;
/// The interrupt: status, and acknowledged by writing the bit.
const ACK: usize = R + 0x18;
const STATUS: usize = R + 0x1c;
/// A clock phase the host has chosen.
const PHASE: usize = R + 0x48;
/// Function 1: control bits, errors, other events (the last two are
/// cleared by writing back what was read).
const F1_CONTROL: usize = R + 0x100;
const F1_ERRORS: usize = R + 0x110;
const F1_OTHERS: usize = R + 0x118;
/// A word from the host (acknowledged by writing it back), and one to it.
const FROM_HOST: usize = R + 0x120;
const TO_HOST: usize = R + 0x124;
/// The longest packet function 1 takes from the host, in words.
const F1_PACKET_MAX: usize = R + 0x12c;
/// Two timeouts, 15 bits each.
const TIMEOUTS: usize = R + 0x140;
const LOCK: usize = R + 0x148;
const UNLOCK: usize = R + 0x14c;
/// The head of what has been received and not yet taken; its lock bit.
const RECEIVED: usize = R + 0x160;
const LOCK_RECEIVED: u32 = 0x10;
/// The queues of messages and of data for the host: their first descriptor.
const OUT_MSG: usize = R + 0x168;
const OUT_DATA: usize = R + 0x170;
/// What a "done" interrupt is about: for data from the host the first and
/// the last descriptor and, in a third word, how many and three flags; for
/// the other three a descriptor and a count.
const DATA_IN_FIRST: usize = R + 0x188;
const DATA_IN_LAST: usize = R + 0x18c;
const DATA_IN_INFO: usize = R + 0x190;
const MSG_OUT_FIRST: usize = R + 0x194;
const MSG_OUT_COUNT: usize = R + 0x198;
const DATA_OUT_FIRST: usize = R + 0x19c;
const DATA_OUT_COUNT: usize = R + 0x1a0;
const MSG_IN_FIRST: usize = R + 0x1a4;
const MSG_IN_INFO: usize = R + 0x1ac;
/// Function 2, which nothing uses: its errors and other events.
const F2_ERRORS: usize = R + 0x210;
const F2_OTHERS: usize = R + 0x218;

/// Bits of `STATUS`.
const ST_HOST_RESET: u32 = 1 << 0;
const ST_2: u32 = 1 << 2;
const ST_3: u32 = 1 << 3;
const ST_PHASE: u32 = 1 << 5;
const ST_MSG_IN: u32 = 1 << 8;
const ST_UNEXPECTED: u32 = 1 << 9;
const ST_DATA_IN: u32 = 1 << 10;
const ST_MSG_OUT: u32 = 1 << 11;
const ST_DATA_OUT: u32 = 1 << 12;
const ST_HOST_WORD: u32 = 1 << 13;
const ST_F1_ERROR: u32 = 1 << 14;
const ST_F1_OTHER: u32 = 1 << 15;
const ST_F2_ERROR: u32 = 1 << 22;
const ST_F2_OTHER: u32 = 1 << 23;

/// The Cortex-M's vector table offset register, and the interrupt enable
/// word of interrupts 64 to 95; the controller's is 65.
const NVIC_ENABLE_2: usize = 0xe000_e108;

/// A ring of notes the interrupt leaves for an event's handler, in the
/// vendor's memory: the entries, a byte each for the last entry used, how
/// many are in use (the handler counts down) and how many there are, and
/// the list the handler works off.
struct Ring {
    entries: usize,
    size: usize,
    count: u8,
    last: usize,
    used: usize,
    total: usize,
    list: usize,
    event: u32,
}

const DATA_IN: Ring = Ring {
    entries: 0x0018_4654,
    size: 20,
    count: 136,
    last: 0x0018_50f4,
    used: hostif::DATA_IN_USED,
    total: 0x0018_50f6,
    list: hostif::DATA_IN,
    event: hostif::EVT_DATA_IN,
};
const MSG_IN: Ring = Ring {
    entries: 0x0018_5100,
    size: 20,
    count: 68,
    last: 0x0018_5650,
    used: hostif::MSG_IN_USED,
    total: 0x0018_5652,
    list: hostif::MSG_IN,
    event: hostif::EVT_MSG_IN,
};
const DATA_OUT: Ring = Ring {
    entries: 0x0018_29a4,
    size: 16,
    count: 192,
    last: 0x0018_35a4,
    used: hostif::DATA_OUT_USED,
    total: 0x0018_35a5,
    list: hostif::DATA_OUT_DONE,
    event: hostif::EVT_DATA_OUT_DONE,
};
const MSG_OUT: Ring = Ring {
    entries: 0x0018_35b4,
    size: 16,
    count: 192,
    last: 0x0018_41b4,
    used: hostif::MSG_OUT_USED,
    total: 0x0018_41b5,
    list: hostif::MSG_OUT_DONE,
    event: hostif::EVT_MSG_OUT_DONE,
};

impl Ring {
    unsafe fn init(&self) {
        (self.last as *mut u8).write_volatile(self.count - 1);
        (self.used as *mut u8).write_volatile(0);
        (self.total as *mut u8).write_volatile(self.count);
        vendor::co_list_init(self.list as *mut u8);
    }

    /// The next entry, or null when all are in use.
    unsafe fn next(&self) -> *mut u8 {
        let used = (self.used as *mut u8).read_volatile();
        if used >= (self.total as *const u8).read_volatile() {
            return core::ptr::null_mut();
        }
        let mut i = (self.last as *mut u8).read_volatile() as usize + 1;
        if i >= self.count as usize {
            i = 0;
        }
        (self.last as *mut u8).write_volatile(i as u8);
        (self.used as *mut u8).write_volatile(used + 1);
        (self.entries + i * self.size) as *mut u8
    }

    /// The entry is filled in: the event's handler gets it.
    unsafe fn note(&self, entry: *mut u8) {
        vendor::co_list_push_back(self.list as *mut u8, entry);
        vendor::ke_evt_set(self.event);
    }
}

/// What the interrupt has seen since the start, for the host to read out of
/// the chip (`tools/exp-smac.sh sdio`). Counters wrap.
#[repr(C)]
struct Seen {
    interrupts: u32,
    /// packets from the host: data, messages
    data_in: u32,
    msg_in: u32,
    /// packets gone to the host: data, messages
    data_out: u32,
    msg_out: u32,
    /// errors of function 1, and the error register at the last four
    errors: u32,
    error_bits: [u32; 4],
    /// other events of function 1, and their register at the last
    others: u32,
    other_bits: u32,
    /// every status bit that was ever set
    status_bits: u32,
    /// transfers that found their ring full, in the order above: they are
    /// acknowledged and lost
    ring_full: [u32; 4],
    /// words from the host, and the last
    host_words: u32,
    host_word: u32,
}

// (`used`: read as one block by the host)
#[used]
static mut SEEN: Seen = Seen {
    interrupts: 0,
    data_in: 0,
    msg_in: 0,
    data_out: 0,
    msg_out: 0,
    errors: 0,
    error_bits: [0; 4],
    others: 0,
    other_bits: 0,
    status_bits: 0,
    ring_full: [0; 4],
    host_words: 0,
    host_word: 0,
};

#[inline(always)]
unsafe fn byte(addr: usize) -> *mut u8 {
    addr as *mut u8
}

/// The controller's interrupt (the vendor's `sdio_isr`).
pub unsafe extern "C" fn isr() {
    let seen = &raw mut SEEN;
    let status = reg_rd(STATUS);
    (*seen).interrupts = (*seen).interrupts.wrapping_add(1);
    (*seen).status_bits |= status;

    if status & ST_HOST_WORD != 0 {
        host_word();
    }
    if status & ST_HOST_RESET != 0 {
        reg_wr(ACK, ST_HOST_RESET);
    }
    if status & ST_PHASE != 0 {
        phase_set(reg_rd(PHASE));
        reg_wr(ACK, ST_PHASE);
    }
    if status & ST_F1_ERROR != 0 {
        let bits = reg_rd(F1_ERRORS);
        reg_wr(F1_ERRORS, bits);
        (*seen).error_bits[((*seen).errors & 3) as usize] = bits;
        (*seen).errors = (*seen).errors.wrapping_add(1);
    }
    if status & ST_F1_OTHER != 0 {
        let bits = reg_rd(F1_OTHERS);
        reg_wr(F1_OTHERS, bits);
        (*seen).other_bits = bits;
        (*seen).others = (*seen).others.wrapping_add(1);
        if bits & 4 != 0 {
            reg_wr(F1_CONTROL, reg_rd(F1_CONTROL) & !1);
        }
        if bits & 8 != 0 {
            reg_wr(F1_CONTROL, reg_rd(F1_CONTROL) & !4);
        }
    }
    if status & ST_F2_ERROR != 0 {
        reg_wr(F2_ERRORS, reg_rd(F2_ERRORS));
    }
    if status & ST_F2_OTHER != 0 {
        reg_wr(F2_OTHERS, reg_rd(F2_OTHERS));
    }

    if status & ST_DATA_IN != 0 {
        // packets from the host, in as many buffers: the first and the
        // last descriptor, their number and the checksum's verdict
        let entry = DATA_IN.next();
        if entry.is_null() {
            (*seen).ring_full[0] = (*seen).ring_full[0].wrapping_add(1);
        } else {
            let info = reg_rd(DATA_IN_INFO);
            wr32(entry, hostif::IN_FIRST, reg_rd(DATA_IN_FIRST));
            let last = reg_rd(DATA_IN_LAST);
            wr32(entry, 8, last);
            wr8(entry, hostif::IN_COUNT, info as u8);
            let flags = (info >> 8) as u8 & 7;
            wr8(entry, hostif::IN_ERRORS, flags);
            // what has been received and not taken now begins behind them
            reg_wr(LOCK, LOCK_RECEIVED);
            while reg_rd(LOCK) & (LOCK_RECEIVED << 1) != 0 {}
            let next = if flags & 4 != 0 { 0 } else { rd32(last as *mut u8, 4) };
            reg_wr(RECEIVED, next);
            reg_wr(UNLOCK, LOCK_RECEIVED);
            DATA_IN.note(entry);
            (*seen).data_in = (*seen).data_in.wrapping_add(1);
        }
        reg_wr(ACK, ST_DATA_IN);
    }
    if status & ST_UNEXPECTED != 0 {
        reg_wr(ACK, ST_UNEXPECTED);
    }
    if status & ST_MSG_IN != 0 {
        let entry = MSG_IN.next();
        if entry.is_null() {
            (*seen).ring_full[1] = (*seen).ring_full[1].wrapping_add(1);
        } else {
            let info = reg_rd(MSG_IN_INFO);
            let desc = reg_rd(MSG_IN_FIRST);
            wr32(entry, hostif::IN_FIRST, desc);
            wr32(entry, 8, desc);
            wr8(entry, hostif::IN_COUNT, info as u8);
            wr8(entry, hostif::IN_ERRORS, (info >> 8) as u8 & 7);
            MSG_IN.note(entry);
            (*seen).msg_in = (*seen).msg_in.wrapping_add(1);
        }
        reg_wr(ACK, ST_MSG_IN);
    }
    if status & ST_DATA_OUT != 0 {
        host_took();
        let entry = DATA_OUT.next();
        if entry.is_null() {
            (*seen).ring_full[2] = (*seen).ring_full[2].wrapping_add(1);
        } else {
            wr32(entry, hostif::DONE_FIRST, reg_rd(DATA_OUT_FIRST));
            wr16(entry, hostif::DONE_COUNT, reg_rd(DATA_OUT_COUNT) as u16);
            DATA_OUT.note(entry);
            (*seen).data_out = (*seen).data_out.wrapping_add(1);
        }
        reg_wr(ACK, ST_DATA_OUT);
        if reg_rd(OUT_DATA) == 0 {
            let flags = byte(hostif::OUT_FLAGS);
            flags.write_volatile(flags.read_volatile() & !1);
        }
    }
    if status & ST_MSG_OUT != 0 {
        host_took();
        let entry = MSG_OUT.next();
        if entry.is_null() {
            (*seen).ring_full[3] = (*seen).ring_full[3].wrapping_add(1);
        } else {
            wr32(entry, hostif::DONE_FIRST, reg_rd(MSG_OUT_FIRST));
            wr16(entry, hostif::DONE_COUNT, reg_rd(MSG_OUT_COUNT) as u16);
            MSG_OUT.note(entry);
            (*seen).msg_out = (*seen).msg_out.wrapping_add(1);
        }
        reg_wr(ACK, ST_MSG_OUT);
        if reg_rd(OUT_MSG) == 0 {
            let flags = byte(hostif::OUT_FLAGS);
            flags.write_volatile(flags.read_volatile() & !2);
        }
    }
    if status & ST_2 != 0 {
        reg_wr(ACK, ST_2);
    }
    if status & ST_3 != 0 {
        reg_wr(ACK, ST_3);
    }
}

/// The host has taken a packet: the wake-up line that `hostmsg::wake_host`
/// drove for it goes back, and the timer that would repeat the wake-up is
/// stopped.
unsafe fn host_took() {
    let woken = byte(hostif::HOST_WOKEN);
    if woken.read_volatile() == 0 {
        return;
    }
    woken.write_volatile(0);
    crate::gpio::wake_line(hostif::WAKE_LINE, false);
    if byte(hostif::CFG_WAKE_TIMER).read_volatile() == 1 {
        vendor::mm_timer_clear(hostif::WAKE_TIMER as *mut u8);
    }
}

/// A word from the host: bit 0, it is awake (answered: the bus driver sends it
/// once when it starts); bit 3, the interface's low power on or off, for which
/// `hostmsg::wake_host` wakes the host. Bits 2 ("about to sleep") and 1 let
/// the MAC doze in the vendor's firmware; here nothing dozes, and they
/// are only counted and shown.
unsafe fn host_word() {
    let seen = &raw mut SEEN;
    let word = reg_rd(FROM_HOST);
    reg_wr(FROM_HOST, word);
    reg_wr(F1_CONTROL, reg_rd(F1_CONTROL) & !0x20);
    (*seen).host_words = (*seen).host_words.wrapping_add(1);
    (*seen).host_word = word;
    if word & 1 != 0 {
        reg_wr(TO_HOST, 0x10);
    }
    if word & 8 != 0 {
        let low_power = hostif::LOW_POWER as *mut u8;
        if low_power.read_volatile() == 1 {
            low_power.write_volatile(0);
            return;
        }
        low_power.write_volatile(1);
    }
}

// ---- the start --------------------------------------------------------------

/// The start of the host interface (which its `main` calls behind the packet
/// memory's): the rings, the record of the buffers at the controller and the
/// first buffers for it, and the controller.
pub unsafe extern "C" fn init() -> u32 {
    DATA_IN.init();
    MSG_IN.init();
    DATA_OUT.init();
    MSG_OUT.init();
    wr32(hostif::MSG_OUT_LAST as *mut u8, 0, 0);
    wr32(hostif::DATA_OUT_LAST as *mut u8, 0, 0);
    byte(hostif::OUT_FLAGS).write_volatile(0);
    let mut p = hostif::TX_BYTES;
    while p < hostif::TX_BYTES + 32 * 9 * 4 {
        (p as *mut u32).write_volatile(0);
        p += 4;
    }

    let buffers = hostif::BUFFERS as *mut u8;
    let mut i = 0;
    while i < hostif::BUFFERS_SIZE {
        wr32(buffers, i, 0);
        i += 4;
    }
    fromhost::replenish();

    controller();
    1
}

/// The controller as the vendor's code leaves it when the boot ROM has
/// brought the function up, which is how this firmware is loaded: two
/// timeouts, a timing value, the request that started the firmware
/// answered, the interrupt on.
unsafe fn controller() {
    reg_wr(TO_HOST, 0x10);
    if reg_rd(FUNC_STATE) & 4 != 0 {
        reg_wr(TIMEOUTS, (reg_rd(TIMEOUTS) & 0x8000_ffff) | (20000 << 16));
        reg_wr(TIMEOUTS, (reg_rd(TIMEOUTS) & 0xffff_8000) | 20000);
        reg_wr(TIMING, (reg_rd(TIMING) & 0xffff_f000) | 0x960);
        // The longest packet the controller takes from the host, in words:
        // what a data block holds behind its headroom. (The boot ROM
        // leaves 385 here, 1540 bytes, and the vendor's code left that:
        // a longer packet is dropped, with nothing but an error interrupt
        // to say so.)
        let room = pktmem::data_size() - rd32(hostif::HEADROOM as *mut u8, 0) as usize;
        reg_wr(F1_PACKET_MAX, (room / 4) as u32);
        // The host's request to start the firmware went to the boot ROM;
        // the debug task gets it again from here, as if from the host, and
        // the host its confirm [I].
        let param = vendor::ke_msg_alloc(vendor::DBG_START_APP_REQ, vendor::TASK_DBG, vendor::ke_msg::TASK_HOST, 8);
        if !param.is_null() {
            hostmsg::ke_msg_send(param);
        }
    } else {
        // (the vendor's code would go through the card's start by itself
        // here, for a firmware that the boot ROM did not load over SDIO)
        log::event("sdio_not_enabled", &[reg_rd(FUNC_STATE)]);
    }
    reg_wr(NVIC_ENABLE_2, 1 << (65 - 64));
}

/// The host's choice of a phase for the SDIO clock: bits 0 to 21 the value,
/// bit 22 which of two ways it is taken over.
#[inline(never)]
pub unsafe extern "C" fn phase_set(chosen: u32) {
    const PHASE_IN_USE: usize = R + 0x4c;
    const VALUE: u32 = 0x3f_ffff;
    const ONE_WAY: u32 = 1 << 22;
    const OTHER_WAY: u32 = 1 << 23;
    unsafe fn put(v: u32) {
        reg_wr(PHASE_IN_USE, v);
        core::arch::asm!(".rept 6", "nop", ".endr", options(nomem, nostack, preserves_flags));
    }
    let (old, new) = (reg_rd(PHASE_IN_USE) & VALUE, chosen & VALUE);
    if chosen & ONE_WAY != 0 {
        put(old | OTHER_WAY);
        put(old);
        put(new);
        put(new | OTHER_WAY);
    } else {
        put(old | ONE_WAY);
        put(new | ONE_WAY);
    }
    put(new | ONE_WAY | OTHER_WAY);
}
