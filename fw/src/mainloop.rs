// SPDX-License-Identifier: MIT
//! The main loop.
//!
//! `start` ends in it. It does what the vendor's did: the kernel's events, then with interrupts
//! masked (the vendor's critical section) "anything left to do?", and if not `wfi` with interrupts
//! still masked, and the interrupts back. Left out: the UART console's command queue (nobody types
//! on that UART) and the build banner; the vendor's sleep decision and its deep-sleep
//! request, neither of which ever happened here. The MAC's doze is back, for the host's power save
//! (`power.rs`), and only in this place. The watchdog's set-up and stop and the PMU steps stay as
//! the vendor's did them.
//!
//! The stack is ours from here: the loop begins at the top of the 5 KB the
//! vendor's start-up gave it (0x19ec00–0x1a0000; `main`'s frame is gone by
//! then), and paints what lies below with a pattern, so that the deepest any
//! code ever went (interrupts included) can be read:
//! `tools/exp-smac.sh mainloop`.

use crate::mem::{irq_restore, irq_save, rd32, reg_rd, reg_wr, vendor_critical};
use crate::pmu;

/// The stack: from its top down to its end, and the pattern below its use.
const STACK_TOP: u32 = 0x001a_0000;
const STACK_END: u32 = 0x0019_ec00;
const PATTERN: u32 = 0x5ac3_5ac3;
/// How often the loop looks for the deepest use of the stack.
const STACK_SCAN_EVERY: u32 = 4096;

/// What the loop has done (`tools/exp-smac.sh mainloop`).
#[repr(C)]
struct Seen {
    /// Passes (each runs the kernel's events); `wfi`s.
    passes: u32,
    sleeps: u32,
    /// The deepest address the stack reached, and the bytes below it never
    /// touched (0 until the first look).
    stack_low: u32,
    stack_unused: u32,
    /// The vendor's prints: lines, and those cut at 255 bytes.
    prints: u32,
    prints_cut: u32,
}

#[used]
static mut SEEN: Seen = Seen {
    passes: 0,
    sleeps: 0,
    stack_low: 0,
    stack_unused: 0,
    prints: 0,
    prints_cut: 0,
};

macro_rules! count {
    ($field:ident) => {
        let s = &raw mut SEEN;
        (*s).$field = (*s).$field.wrapping_add(1);
    };
}

/// The processor's watchdog as the vendor's start leaves it when the
/// configuration has no use for it: set up, stopped.
unsafe fn watchdog_off() {
    const BLOCK: usize = 0x4010_3000;
    const TICKS: u32 = 16 << 15;
    reg_wr(0x4010_004c, 1);
    reg_wr(BLOCK, TICKS);
    reg_wr(BLOCK + 0xc, 1);
    reg_wr(BLOCK + 8, 3);
    reg_wr(BLOCK + 8, reg_rd(BLOCK + 8) & !2);
}

// The start ends here: the stack begins again at its top (nothing is left on
// it), then the loop.
core::arch::global_asm!(
    ".section .text.mainloop_entry, \"ax\"",
    ".global mainloop_entry",
    ".type mainloop_entry, %function",
    ".thumb_func",
    "mainloop_entry:",
    "    ldr r0, ={top}",
    "    mov sp, r0",
    "    b {run}",
    ".ltorg",
    ".size mainloop_entry, . - mainloop_entry",
    top = const STACK_TOP,
    run = sym run,
);

extern "C" {
    pub fn mainloop_entry() -> !;
}

/// Everything below the stack's present use gets the pattern (interrupts
/// masked: they use the same stack).
unsafe fn paint_stack() {
    let primask = irq_save();
    let sp: u32;
    core::arch::asm!("mov {0}, sp", out(reg) sp, options(nomem, nostack, preserves_flags));
    let mut at = STACK_END;
    while at < sp - 64 {
        (at as *mut u32).write_volatile(PATTERN);
        at += 4;
    }
    irq_restore(primask);
}

/// The deepest the stack has gone: the first word from its end up that is
/// not the pattern.
unsafe fn look_at_stack() {
    let mut at = STACK_END;
    while at < STACK_TOP && (at as *const u32).read_volatile() == PATTERN {
        at += 4;
    }
    let s = &raw mut SEEN;
    (*s).stack_low = at;
    (*s).stack_unused = at - STACK_END;
}

/// The loop; never returns.
unsafe extern "C" fn run() -> ! {
    paint_stack();
    pmu::started();
    watchdog_off();
    core::arch::asm!("cpsie i", "dsb", "isb", options(nostack, preserves_flags));
    let mut pass: u32 = 0;
    loop {
        count!(passes);
        pass = pass.wrapping_add(1);
        if pass % STACK_SCAN_EVERY == 0 {
            look_at_stack();
        }
        crate::timer::poll_test();
        crate::vectors::poll_test();
        crate::kernel::evt_schedule();
        vendor_critical(|| {
            if rd32(crate::kernel::EVT_FIELD as *mut u8, 0) != 0 {
                return;
            }
            count!(sleeps);
            if crate::power::sleep() {
                return;
            }
            core::arch::asm!("dsb", "wfi", "isb", options(nostack, preserves_flags));
        });
    }
}
