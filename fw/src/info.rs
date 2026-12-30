// SPDX-License-Identifier: MIT
//! What the firmware tells the host about itself: one block at a fixed
//! address (`INFO` in link.ld), written at every start, read by the host
//! driver with the debug task's memory-read message before it does anything
//! else. A chip that runs another firmware has something else there.
//!
//! The block and the messages of `proto` are the interface between this
//! firmware and `driver/smac`. Change either and `ABI` changes.

use crate::{log, proto};

pub const MAGIC: u32 = u32::from_le_bytes(*b"RUST");

/// In place of it after a fault, for as long as the firmware goes on answering
/// messages (`vectors`): the host's driver looks here now and then, and
/// starts the chip anew.
pub const MAGIC_FAULT: u32 = u32::from_le_bytes(*b"DEAD");

/// Version of this block's layout and of the protocol.
/// 2: the log. 3: messages to a task of ours in place of calls through a gate.
/// 4: an RX Block Ack agreement takes nothing in the firmware to release.
/// 5: stations are added and removed with messages of ours.
/// 6: the rate control is the firmware's own; `proto::RATE_FIX_REQ`. A
/// driver for 6 can drive a 5 (it lacks only that message).
/// 7: `proto::MEM_WRITE_REQ`.
/// 8: a data packet from the host may carry a frame of 1558 bytes, an IP
/// packet of 1500 with all that goes around it (1512 before: `sdio.rs`).
/// 9: `proto::POWER_LIMIT_REQ`; the block says when there was a fault.
/// 10: `proto::KEY_SET_REQ`, `KEY_DEL_REQ`, and frames the MAC encrypts.
pub const ABI: u32 = 12;

#[repr(C)]
pub struct Info {
    /// `MAGIC`: this is our firmware.
    pub magic: u32,
    /// `ABI`
    pub abi: u32,
    /// Starts seen since the RAM last lost its contents (it does at every
    /// load of the host driver, so: 1).
    pub boots: u32,
    /// Stack pointer the boot ROM left us (its own stack).
    pub rom_sp: u32,
    /// Return address the boot ROM left us: inside its start-app handler.
    pub rom_lr: u32,
    /// The chip id register as read at start.
    pub chip_id: u32,
    /// Our log (`log::Log`), in our RAM.
    pub log: u32,
    /// The kernel task that takes the messages of our protocol.
    pub task: u32,
}

/// For `mkimage.py`, which compares it with `fw/abi.h`: the ABI version and
/// the number of message ids. In the ELF only.
#[used]
#[link_section = ".abi"]
static ABI_NOTE: [u32; 2] = [ABI, proto::MESSAGES];

extern "C" {
    /// Placed by the linker script; not part of the image file.
    pub static mut INFO: Info;
}

/// There was a fault: nothing but messages works any more.
pub unsafe fn fault() {
    (&raw mut INFO.magic).write_volatile(MAGIC_FAULT);
}

/// Fill in the block. `sp` and `lr` are what the boot ROM entered us with.
pub unsafe fn publish(sp: u32, lr: u32, chip_id: u32) {
    let info = &raw mut INFO;
    let boots = if (&raw const (*info).magic).read() == MAGIC {
        (&raw const (*info).boots).read().wrapping_add(1)
    } else {
        1
    };
    info.write(Info {
        magic: MAGIC,
        abi: ABI,
        boots,
        rom_sp: sp,
        rom_lr: lr,
        chip_id,
        log: log::addr(),
        task: proto::TASK,
    });
}
