// SPDX-License-Identifier: MIT
//! A log the host can read: text, in a ring, in our RAM.
//!
//! The host reads it with a message of our protocol (`proto::LOG_READ_REQ`;
//! `driver/smac`: the `smac_fwlog` parameter); the info block has its address
//! too, for reading it out of a firmware that no longer answers. It is for
//! events (the start, requests from the host, things that should not happen),
//! not for frames: a line is written with interrupts masked.

use crate::mem::{irq_restore, irq_save};

pub const MAGIC: u32 = u32::from_le_bytes(*b"LOG1");

/// Bytes of text kept; a power of two.
pub const SIZE: usize = 2048;

/// `struct aicfw_log` in `fw/abi.h`.
#[repr(C)]
pub struct Log {
    pub magic: u32,
    pub size: u32,
    /// Bytes written since the start; the next one goes to
    /// `data[written % size]`.
    pub written: u32,
    pub data: [u8; SIZE],
}

static mut LOG: Log = Log { magic: 0, size: 0, written: 0, data: [0; SIZE] };

/// Where the host finds it.
pub fn addr() -> u32 {
    (&raw const LOG) as u32
}

/// After our RAM is cleared, before the first line.
pub unsafe fn init() {
    let log = &raw mut LOG;
    (*log).size = SIZE as u32;
    (*log).written = 0;
    (*log).magic = MAGIC;
}

struct Cursor {
    at: u32,
}

impl Cursor {
    #[inline(always)]
    unsafe fn put(&mut self, b: u8) {
        let data = (&raw mut LOG.data).cast::<u8>();
        data.add(self.at as usize & (SIZE - 1)).write(b);
        self.at = self.at.wrapping_add(1);
    }

    unsafe fn hex(&mut self, v: u32) {
        let mut shift = 28;
        while shift > 0 && (v >> shift) & 0xf == 0 {
            shift -= 4;
        }
        loop {
            self.put(b"0123456789abcdef"[((v >> shift) & 0xf) as usize]);
            if shift == 0 {
                break;
            }
            shift -= 4;
        }
    }
}

/// For the host: copies up to `max` bytes of the log from position `pos` on
/// (a count of bytes written, as `written` is) to `dst`. Returns `written`,
/// the position the copy starts at (later than `pos` when the ring has lost
/// what was there) and the number of bytes copied.
pub unsafe fn read(pos: u32, dst: *mut u8, max: usize) -> (u32, u32, u32) {
    let primask = irq_save();
    let written = (&raw const LOG.written).read();
    let mut pos = pos;
    if written.wrapping_sub(pos) > SIZE as u32 {
        pos = written.wrapping_sub(SIZE as u32);
    }
    let mut len = written.wrapping_sub(pos);
    if len > max as u32 {
        len = max as u32;
    }
    let data = (&raw const LOG.data).cast::<u8>();
    let mut i = 0;
    while i < len {
        dst.add(i as usize).write(data.add(pos.wrapping_add(i) as usize & (SIZE - 1)).read());
        i += 1;
    }
    irq_restore(primask);
    (written, pos, len)
}

/// One line: `name`, then the values in hexadecimal.
pub fn event(name: &str, values: &[u32]) {
    // A line is written whole whoever writes it: main loop or interrupt.
    let primask = irq_save();
    unsafe {
        let log = &raw mut LOG;
        let mut c = Cursor { at: (*log).written };
        for &b in name.as_bytes() {
            c.put(b);
        }
        for &v in values {
            c.put(b' ');
            c.hex(v);
        }
        c.put(b'\n');
        (*log).written = c.at;
    }
    irq_restore(primask);
}
