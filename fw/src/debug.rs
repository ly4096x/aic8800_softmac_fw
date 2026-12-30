// SPDX-License-Identifier: MIT
//! The debug task, task 1: of the vendor's fourteen messages the two our side
//! uses.
//!
//! - `DBG_MEM_READ_REQ`: a word of the chip's memory or a register; the
//!   driver reads our info block and the chip id with it before anything of
//!   ours is trusted, and `tools/chipmem.py` (through the stock driver)
//!   reads with it. Addresses 0x500xxxxx and 0x700xxxxx (the always-on and
//!   power blocks) go through the vendor's helper, which uses the boot ROM's
//!   access function under a hardware semaphore.
//! - `DBG_START_APP_REQ`: the start confirm, which `sdio::init` provokes and
//!   the host waits for, carrying the low byte of efuse word 0xf. The boot
//!   types the vendor's printed (or rebooted the chip for, type 3) are
//!   logged here and nothing else.
//!
//! The others (filters, statistics, block reads and writes, the second
//! core's start, PWM, the masked write, which wrote two RF registers only,
//! and the plain write, which wrote nothing for an SDIO host) are gone:
//! without a handler the kernel logs and frees them (`kernel`).

use crate::mem::rd32;
use crate::proto::{Handler, MsgHandler};
use crate::{efuse, hostmsg, log, pmu, vendor};

const MEM_READ_REQ: u32 = 0x400;
const START_APP_REQ: u32 = 0x40d;

/// What the task has done: reads, of them through the always-on bus, start
/// confirms (`tools/exp-smac.sh messages`).
#[repr(C)]
struct Seen {
    reads: u32,
    aon_reads: u32,
    starts: u32,
}

#[used]
static mut SEEN: Seen = Seen { reads: 0, aon_reads: 0, starts: 0 };

/// `DBG_MEM_READ_REQ`: {address} -> {address, value}.
unsafe extern "C" fn mem_read(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let s = &raw mut SEEN;
    (*s).reads = (*s).reads.wrapping_add(1);
    let addr = param.read();
    let value = if (addr >> 20) & !0x200 == 0x500 {
        (*s).aon_reads = (*s).aon_reads.wrapping_add(1);
        pmu::read(addr)
    } else {
        rd32(addr as *mut u8, 0)
    };
    let p = vendor::ke_msg_alloc(id + 1, src, dest, 8).cast::<u32>();
    p.write(addr);
    p.add(1).write(value);
    hostmsg::ke_msg_send(p.cast());
    0
}

/// `DBG_START_APP_REQ`: {address or delay, boot type} -> {low byte of efuse
/// word 0xf}.
unsafe extern "C" fn start_app(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let s = &raw mut SEEN;
    (*s).starts = (*s).starts.wrapping_add(1);
    let kind = param.add(1).read();
    if kind != 0 {
        log::event("start_app", &[kind, param.read()]);
    }
    let p = vendor::ke_msg_alloc(id + 1, src, dest, 4).cast::<u32>();
    p.write(efuse::word(efuse::VENDOR) & 0xff);
    hostmsg::ke_msg_send(p.cast());
    0
}

/// Task 1's messages (`kernel::handlers`).
pub static HANDLERS: [MsgHandler; 2] = [
    MsgHandler { id: MEM_READ_REQ, func: mem_read as Handler },
    MsgHandler { id: START_APP_REQ, func: start_app as Handler },
];
