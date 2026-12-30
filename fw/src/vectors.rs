// SPDX-License-Identifier: MIT
//! Our vector table and fault handler.
//!
//! `install` fills the table (in our RAM, 512-byte aligned as VTOR wants it)
//! before anything else can interrupt: our fault entry for the NMI, the four
//! faults and the two watchdogs (75, 76), `HANDLERS` for the interrupts of
//! the hardware we use, `unexpected_irq` for all others. `enable` turns the
//! interrupts of the MAC and the lines on (the timer's and the SDIO
//! controller's are turned on where those are started).
//!
//! A fault (or the NMI, or a watchdog's interrupt) is recorded (`FAULT`: the
//! exception, the stacked registers, the fault status registers) and logged,
//! and the firmware goes into "post-mortem": in the fault's own context,
//! on a fresh stack, it keeps answering the host's messages (it polls the
//! SDIO controller's interrupt and runs only the kernel events host
//! messages need), so that `tools/exp-smac.sh fault` and `fwlog` can read
//! what happened. Nothing else runs any more. A fault in post-mortem hangs.
//! The vendor's dumped to a UART nobody reads here and then served a console
//! on it for ever.
//!
//! `FAULT_TEST` (written by the host, `tools/exp-smac.sh faulttest`) makes
//! the main loop fault on purpose: 1 an undefined instruction (a usage
//! fault, escalated to a hard fault), 2 a read from 0x30000000 [I: nothing
//! there; whether this chip's bus faults on it is what the test shows].

use crate::mem::{reg_rd, reg_wr};
use crate::{gpio, info, kernel, log, machw, phy, rxring, sdio, timer, txbw, txirq, vendor};

const ENTRIES: usize = 102;
const REG_VTOR: usize = 0xe000_ed08;
/// The interrupt controller's "off", a bit an interrupt.
const NVIC_ICER: usize = 0xe000_e180;
const REG_CFSR: usize = 0xe000_ed28;
const REG_HFSR: usize = 0xe000_ed2c;
const REG_MMFAR: usize = 0xe000_ed34;
const REG_BFAR: usize = 0xe000_ed38;
/// The exceptions that come to us: NMI, hard fault, memory management, bus
/// and usage fault; the two watchdogs' interrupts.
const FAULT_VECTORS: [usize; 7] = [2, 3, 4, 5, 6, 16 + 75, 16 + 76];
/// The SDIO controller's interrupt (65): its pending bit, to clear.
const REG_ISPR2: usize = 0xe000_e208;
const REG_ICPR2: usize = 0xe000_e288;
const SDIO_IRQ_BIT: u32 = 1 << (65 - 64);
/// The kernel events host messages need: arrived (22), dispatched (26),
/// sent (6), buffers given back to the controller (5).
const POST_MORTEM_EVENTS: u32 = 1 << 22 | 1 << 26 | 1 << 6 | 1 << 5;
/// The stack post-mortem starts afresh on (the main loop's).
pub const STACK_TOP: u32 = 0x001a_0000;
/// An address with nothing behind it [I].
const NOWHERE: usize = 0x3000_0000;
const NVIC_ISER: usize = 0xe000_e100;
const NVIC_IPR: usize = 0xe000_e400;

/// The interrupts' handlers. 3 has another priority than the rest, which
/// have the lowest: it comes first when several wait [as in the vendor's].
const HANDLERS: [(usize, unsafe extern "C" fn()); 10] = [
    (2, machw::gen_irq),
    (3, txbw::prot_trigger),
    (4, txirq::transmit_trigger),
    (5, rxring::mpdu_isr),
    (6, phy::rf_irq),
    (7, rxring::mpdu_isr),
    (21, timer::irq),
    (23, gpio::lines_irq),
    (38, gpio::mail_irq),
    (65, sdio::isr),
];

#[repr(C, align(512))]
struct Table([u32; ENTRIES]);

static mut TABLE: Table = Table([0; ENTRIES]);

/// The last fault: how many there were, the exception number, the stacked
/// r0-r3, r12, lr, pc, xPSR, the EXC_RETURN, the stack pointer, CFSR, HFSR,
/// MMFAR, BFAR, the time (`tools/exp-smac.sh fault`).
#[repr(C)]
struct Fault {
    count: u32,
    exception: u32,
    frame: [u32; 8],
    exc_return: u32,
    sp: u32,
    cfsr: u32,
    hfsr: u32,
    mmfar: u32,
    bfar: u32,
    time: u32,
    /// Post-mortem passes, and host message events run in it.
    passes: u32,
    events: u32,
}

#[used]
static mut FAULT: Fault = Fault {
    count: 0,
    exception: 0,
    frame: [0; 8],
    exc_return: 0,
    sp: 0,
    cfsr: 0,
    hfsr: 0,
    mmfar: 0,
    bfar: 0,
    time: 0,
    passes: 0,
    events: 0,
};

/// Written by the host: the main loop faults on purpose (1: undefined
/// instruction, 2: a read from nowhere).
#[used]
static mut FAULT_TEST: u32 = 0;

/// Our table, and VTOR to it.
pub unsafe fn install() {
    let to = (&raw mut TABLE).cast::<u32>();
    to.write_volatile(STACK_TOP);
    for i in 1..ENTRIES {
        to.add(i).write_volatile(unexpected_irq as *const () as usize as u32);
    }
    for v in FAULT_VECTORS {
        to.add(v).write_volatile(fault_entry as *const () as usize as u32);
    }
    for (irq, f) in HANDLERS {
        to.add(16 + irq).write_volatile(f as *const () as usize as u32);
    }
    core::arch::asm!("dsb", options(nostack, preserves_flags));
    reg_wr(REG_VTOR, to as u32);
    core::arch::asm!("dsb", "isb", options(nostack, preserves_flags));
}

/// The MAC's interrupts and the lines' on, and interrupts as such.
#[inline(never)]
pub unsafe extern "C" fn enable() {
    for irq in [4, 5, 7, 2, 6] {
        reg_wr(NVIC_ISER, 1 << irq);
    }
    ((NVIC_IPR + 3) as *mut u8).write_volatile(0xf8);
    reg_wr(NVIC_ISER, 1 << 3);
    reg_wr(NVIC_ISER, 1 << 23);
    reg_wr(NVIC_ISER + 4, 1 << (38 - 32));
    core::arch::asm!("cpsie i", options(nostack, preserves_flags));
}

/// The main loop's test: a fault on request.
pub unsafe fn poll_test() {
    let t = (&raw const FAULT_TEST).read_volatile();
    if t == 0 {
        return;
    }
    (&raw mut FAULT_TEST).write_volatile(0);
    log::event("fault_test", &[t]);
    match t {
        1 => core::arch::asm!("udf #0xfa", options(nostack)),
        2 => {
            let _ = (NOWHERE as *const u32).read_volatile();
        }
        _ => {}
    }
}

/// An interrupt nothing is there for: logged and turned off.
pub unsafe extern "C" fn unexpected_irq() {
    let exception: usize;
    core::arch::asm!("mrs {}, ipsr", out(reg) exception, options(nomem, nostack, preserves_flags));
    let irq = (exception & 0x1ff).wrapping_sub(16);
    if irq < ENTRIES {
        reg_wr(NVIC_ICER + 4 * (irq / 32), 1 << (irq % 32));
    }
    log::event("irq_unexpected", &[irq as u32]);
}

// The exception entry: the stack the frame went on, and EXC_RETURN.
core::arch::global_asm!(
    ".section .text.fault_entry, \"ax\"",
    ".global fault_entry",
    ".type fault_entry, %function",
    ".thumb_func",
    "fault_entry:",
    "    tst lr, #4",
    "    ite eq",
    "    mrseq r0, msp",
    "    mrsne r0, psp",
    "    mov r1, lr",
    "    b {record}",
    ".size fault_entry, . - fault_entry",
    record = sym record,
);

extern "C" {
    pub fn fault_entry();
}

/// What happened, then post-mortem on a fresh stack.
unsafe extern "C" fn record(frame: *const u32, exc_return: u32) -> ! {
    let f = &raw mut FAULT;
    (*f).count = (*f).count.wrapping_add(1);
    if (*f).count > 1 {
        // a fault in post-mortem (or in the recording): stop here
        loop {
            core::arch::asm!("cpsid i", "wfi", options(nostack));
        }
    }
    let ipsr: u32;
    core::arch::asm!("mrs {0}, ipsr", out(reg) ipsr, options(nomem, nostack, preserves_flags));
    (*f).exception = ipsr & 0x1ff;
    for i in 0..8 {
        (*f).frame[i] = frame.add(i).read_volatile();
    }
    (*f).exc_return = exc_return;
    (*f).sp = frame as u32;
    (*f).cfsr = reg_rd(REG_CFSR);
    (*f).hfsr = reg_rd(REG_HFSR);
    (*f).mmfar = reg_rd(REG_MMFAR);
    (*f).bfar = reg_rd(REG_BFAR);
    (*f).time = reg_rd(vendor::REG_TIME);
    log::event(
        "fault",
        &[(*f).exception, (*f).frame[6], (*f).frame[5], (*f).cfsr, (*f).hfsr, (*f).bfar, (*f).frame[7], frame as u32],
    );
    info::fault();
    core::arch::asm!(
        "mov sp, {top}",
        "b {pm}",
        top = in(reg) STACK_TOP,
        pm = sym post_mortem,
        options(noreturn),
    );
}

/// Answer the host's messages, nothing else, for ever.
unsafe extern "C" fn post_mortem() -> ! {
    let f = &raw mut FAULT;
    loop {
        (*f).passes = (*f).passes.wrapping_add(1);
        if reg_rd(REG_ISPR2) & SDIO_IRQ_BIT != 0 {
            reg_wr(REG_ICPR2, SDIO_IRQ_BIT);
            sdio::isr();
        }
        if kernel::evt_schedule_only(POST_MORTEM_EVENTS) {
            (*f).events = (*f).events.wrapping_add(1);
        }
    }
}
