// SPDX-License-Identifier: MIT
//! Firmware for the AIC8800D80: a lower MAC for a SoftMAC driver, with the PHY
//! and the RF. It took the vendor firmware's place piece by piece;
//! nothing of that is in the image but the values of the chip's tables
//! (`tables.rs`).
//!
//! The boot ROM enters `_start` (`head.rs`), on a stack of ours from there;
//! we publish what the host needs to know about us, and `start` goes on.
#![no_std]
#![no_main]

use core::arch::global_asm;
use core::panic::PanicInfo;

mod airtime;
mod ap;
mod ba;
mod beacon;
mod cca;
mod chan;
mod config;
mod data;
mod debug;
mod efuse;
mod fromhost;
mod gpio;
mod head;
mod heap;
mod hetb;
mod hostmsg;
mod info;
mod kernel;
mod list;
mod log;
mod machw;
mod mainloop;
mod mem;
mod mm;
mod phy;
mod pktmem;
mod pmu;
mod pool;
mod power;
mod proto;
mod ps;
mod rate;
mod rc;
mod rfcal;
mod rfcaltx;
mod rfstart;
mod rx;
mod rxframe;
mod rxring;
mod sdio;
mod softmac;
mod sta;
mod stamgmt;
mod start;
mod tables;
mod tested;
mod timer;
mod tohost;
mod tx;
mod txagg;
mod txbw;
mod txcfm;
mod txctl;
mod txframe;
mod txirq;
mod txreset;
mod txsched;
mod vectors;
mod vendor;
mod vif;

extern "C" {
    /// Our zero-initialised data, in our RAM (link.ld).
    static mut __bss_start: u32;
    static mut __bss_end: u32;
}

// The boot ROM enters here: interrupts masked, its stack, lr pointing back
// into it. Nothing may be assumed about RAM beyond what the loader wrote.
global_asm!(
    ".section .text.entry, \"ax\"",
    ".global _start",
    ".type _start, %function",
    ".thumb_func",
    "_start:",
    "    mov r0, sp",
    "    mov r1, lr",
    "    ldr r2, =0x1a0000",
    "    msr msp, r2",
    "    b {start}",
    ".ltorg",
    ".size _start, . - _start",
    start = sym start,
);

unsafe extern "C" fn start(sp: u32, lr: u32) -> ! {
    // Our RAM holds whatever it held: nothing has cleared it.
    let mut p = &raw mut __bss_start;
    while p < &raw mut __bss_end {
        p.write_volatile(0);
        p = p.add(1);
    }
    log::init();

    let chip_id = mem::reg_rd(vendor::REG_CHIP_ID);
    info::publish(sp, lr, chip_id);
    log::event("start", &[info::ABI, sp, lr, chip_id]);

    start::run(chip_id)
}

#[panic_handler]
fn panic(_: &PanicInfo) -> ! {
    loop {}
}
