// SPDX-License-Identifier: MIT
//! The kernel: events, messages, task states, the heap.
//!
//! Events.
//!
//! An event is a bit of one word (0x1937a0, which `rxring` reads directly);
//! `evt_set` and `evt_clear` change it in the
//! vendor's kind of critical section, from thread mode or an interrupt.
//! `evt_schedule`, the main loop's, runs the handler of the highest bit set
//! (`event`), until no bit is left; a handler clears its own bit.
//!
//! Unlike the vendor's: a bit without a handler (bits 3 to 0, or an empty
//! entry) is logged and cleared, where the vendor's stopped in an assertion.
//! Each bit's runs are counted (`tools/exp-smac.sh events`).
//!
//! Messages: `task_schedule`, the handler of event 26, takes one message off
//! the queue of messages for local tasks, finds its handler in the task's
//! table (`handlers`; the vendor's had one for each state of a task, too, all
//! empty) and calls it with (id, parameters, destination, source). Its status:
//! 0 the message is freed, 1 the handler keeps it, 2 it waits on the saved
//! queue until the task's state changes (`state_set` puts it back). Unlike the
//! vendor's: a message without a handler is logged (the vendor printed it to
//! the UART), and one to a task that does not exist, or an unknown status, too
//! instead of an assertion. Counted by task: `tools/exp-smac.sh messages`.
//!
//! The rest of the kernel: its start (`init`), the heap (`heap.rs`, in the
//! vendor's memory), the allocation of messages, the task states (`state_set`
//! gives a task the messages it saved once more). The vendor's kernel timers
//! are gone with their last users. Nobody checks what an allocation returns,
//! so a full heap ends in post-mortem (`vectors`), with a line in the log; the
//! vendor's asserted.

use crate::heap::Heap;
use crate::mem::{rd16, rd32, vendor_critical, wr16, wr32};
use crate::proto::{Handler, MsgHandler};
use crate::{
    config, debug, fromhost, hostmsg, list, log, machw, mm, proto, rx, rxring, timer, tohost, txcfm, txframe, txsched, vendor,
};

/// The event word. The highest bit goes first; bits 0-3 have no event.
pub const EVT_FIELD: usize = 0x0019_37a0;
const EVT_ENTRIES: usize = 28;

/// The handler of an event, by its bit; false when it has none.
unsafe fn event(bit: u32) -> bool {
    match bit {
        31 => machw::reset_evt(0),
        29 => timer::schedule(),
        26 => task_schedule(),
        25 => mm::idle_evt(0),
        24 => crate::ap::tbtt(),
        22 => hostmsg::arrived_evt(),
        21 => rx::release_evt(),
        20 => rx::upload_evt(),
        19 => rxring::cntrl_evt(0),
        17 => txframe::evt(),
        // a TX queue has confirmations: 4 to 0
        12..=16 => txcfm::evt(bit - 12),
        9 => txsched::evt(),
        8 => fromhost::arrived_evt(),
        7 => tohost::done_evt(),
        6 => hostmsg::done_evt(),
        5 => fromhost::replenish_evt(),
        _ => return false,
    }
    true
}

/// Runs of each event, by bit (index 31 - bit, as the table); bits without
/// a handler.
#[repr(C)]
struct Seen {
    runs: [u32; EVT_ENTRIES],
    unexpected: u32,
}

#[used]
static mut SEEN: Seen = Seen { runs: [0; EVT_ENTRIES], unexpected: 0 };

/// `ke_evt_set`: sets events (a bit each).
pub unsafe extern "C" fn evt_set(events: u32) {
    vendor_critical(|| {
        let w = EVT_FIELD as *mut u8;
        wr32(w, 0, rd32(w, 0) | events);
    });
}

/// `ke_evt_clear`: clears events.
pub unsafe extern "C" fn evt_clear(events: u32) {
    vendor_critical(|| {
        let w = EVT_FIELD as *mut u8;
        wr32(w, 0, rd32(w, 0) & !events);
    });
}

/// `ke_evt_schedule`: the pending events' handlers, highest bit first, until
/// none is left.
pub unsafe extern "C" fn evt_schedule() {
    loop {
        let word = rd32(EVT_FIELD as *mut u8, 0);
        if word == 0 {
            return;
        }
        let bit = 31 - word.leading_zeros();
        if !counted(bit) {
            let s = &raw mut SEEN;
            (*s).unexpected = (*s).unexpected.wrapping_add(1);
            log::event("evt_unexpected", &[bit]);
            evt_clear(1 << bit);
        }
    }
}

/// `event`, counted.
unsafe fn counted(bit: u32) -> bool {
    let runs = &raw mut SEEN.runs;
    let ran = event(bit);
    if ran {
        (*runs)[31 - bit as usize] = (&(*runs))[31 - bit as usize].wrapping_add(1);
    }
    ran
}

/// Post-mortem's (`vectors`): the handler of the highest pending event of
/// `mask` only, once; false when none of them is pending.
pub unsafe fn evt_schedule_only(mask: u32) -> bool {
    let word = rd32(EVT_FIELD as *mut u8, 0) & mask;
    if word == 0 {
        return false;
    }
    let bit = 31 - word.leading_zeros();
    if !counted(bit) {
        evt_clear(1 << bit);
    }
    true
}

// ---- messages -------------------------------------------------------------

/// The queues of messages for local tasks and of those a handler deferred.
const QUEUE_SENT: usize = vendor::KE_QUEUE_SENT;
const QUEUE_SAVED: usize = 0x0019_37ac;
/// The message event.
const EVT_MESSAGES: u32 = 0x0400_0000;
/// The local tasks, each of one instance; those of the vendor's upper MAC (2,
/// 4, 6 to 12) are gone. 13 is the host.
fn handlers(task: u32) -> &'static [MsgHandler] {
    match task {
        0 => &mm::HANDLERS,
        1 => &debug::HANDLERS,
        proto::TASK => &proto::HANDLERS,
        5 => &config::HANDLERS,
        _ => &[],
    }
}
/// Where the states (u16) of MM and of the configuration's task are; the
/// others have none.
const MM_STATE: usize = 0x0019_0fec;
const CONFIG_STATE: usize = 0x0019_3800;
const TASK_LOCAL_MAX: u32 = 13;
/// A message: its id, destination, source (u16 each), then the parameters.
const M_ID: usize = 4;
const M_DEST: usize = 6;
const M_SRC: usize = 8;
const M_LEN: usize = 10;
const M_PARAM: usize = 12;

/// Messages handled, by task; without a handler; deferred; kept by their
/// handler; with a status no handler should return.
#[repr(C)]
struct MsgSeen {
    by_task: [u32; TASK_LOCAL_MAX as usize],
    no_handler: u32,
    saved: u32,
    kept: u32,
    odd_status: u32,
}

#[used]
static mut MSG_SEEN: MsgSeen = MsgSeen { by_task: [0; TASK_LOCAL_MAX as usize], no_handler: 0, saved: 0, kept: 0, odd_status: 0 };

/// `ke_task_handler_get`: the handler of message `id` for `dest` (task in the
/// low byte, instance in the high one).
fn handler_get(id: u32, dest: u32) -> Option<Handler> {
    if dest >> 8 != 0 {
        return None;
    }
    handlers(dest & 0xff).iter().find(|h| h.id == id).map(|h| h.func)
}

/// `ke_task_schedule`, the handler of event 26: one message.
pub unsafe extern "C" fn task_schedule() {
    let msg = vendor_critical(|| vendor::co_list_pop_front(QUEUE_SENT as *mut u8));
    if !msg.is_null() {
        let id = rd16(msg, M_ID) as u32;
        let dest = rd16(msg, M_DEST) as u32;
        let src = rd16(msg, M_SRC) as u32;
        let s = &raw mut MSG_SEEN;
        match handler_get(id, dest) {
            None => {
                (*s).no_handler = (*s).no_handler.wrapping_add(1);
                log::event("msg_no_handler", &[id, dest, src]);
                vendor::ke_free(msg);
            }
            Some(f) => {
                let task = (dest & 0xff) as usize;
                (*s).by_task[task] = (*s).by_task[task].wrapping_add(1);
                if task == 0 {
                    crate::mm::count(id);
                }
                match f(id, msg.add(M_PARAM).cast(), dest, src) {
                    0 => vendor::ke_free(msg),
                    1 => (*s).kept = (*s).kept.wrapping_add(1),
                    2 => {
                        (*s).saved = (*s).saved.wrapping_add(1);
                        vendor::co_list_push_back(QUEUE_SAVED as *mut u8, msg);
                    }
                    status => {
                        // (the vendor's asserted; the message is left alone)
                        (*s).odd_status = (*s).odd_status.wrapping_add(1);
                        log::event("msg_status", &[id, dest, status]);
                    }
                }
            }
        }
    }
    vendor_critical(|| {
        if rd32(QUEUE_SENT as *mut u8, 0) == 0 {
            evt_clear(EVT_MESSAGES);
        }
    });
}

// ---- the kernel's start and its heap --------------------------------------

/// The heap's memory, the vendor's (its free list's head was at 0x1937bc).
const HEAP_MEMORY: usize = 0x0019_1ba0;
const HEAP_SIZE: u32 = 0x1c00;

/// Read out by `tools/exp-smac.sh heap`.
#[used]
static mut HEAP: Heap = Heap::new();

/// `ke_init`, from the start-up: an empty heap, no messages, no timers, no
/// events.
pub unsafe extern "C" fn init() {
    vendor_critical(|| (*(&raw mut HEAP)).init(HEAP_MEMORY as *mut u8, HEAP_SIZE));
    list::init(QUEUE_SAVED as *mut u8);
    list::init(QUEUE_SENT as *mut u8);
    evt_clear(u32::MAX);
}

/// `ke_malloc`: `size` bytes, not cleared.
#[inline(never)]
pub unsafe extern "C" fn malloc(size: u32) -> *mut u8 {
    let block = vendor_critical(|| (*(&raw mut HEAP)).take(size));
    if block.is_null() {
        log::event("heap_full", &[size, (*(&raw const HEAP)).used]);
        core::arch::asm!("udf #0xfb", options(nostack));
    }
    block
}

/// `ke_free`.
#[inline(never)]
pub unsafe extern "C" fn free(block: *mut u8) {
    if !vendor_critical(|| (*(&raw mut HEAP)).give(block)) {
        log::event("heap_no_block", &[block as u32]);
    }
}

/// `ke_msg_alloc`: a message with `len` bytes of parameters, zeroed; its
/// parameters.
#[inline(never)]
pub unsafe extern "C" fn msg_alloc(id: u32, dest: u32, src: u32, len: u32) -> *mut u8 {
    let msg = malloc(len + M_PARAM as u32);
    wr32(msg, 0, 0);
    wr16(msg, M_ID, id as u16);
    wr16(msg, M_DEST, dest as u16);
    wr16(msg, M_SRC, src as u16);
    wr16(msg, M_LEN, len as u16);
    let param = msg.add(M_PARAM);
    core::ptr::write_bytes(param, 0, len as usize);
    param
}

/// `ke_msg_send_basic`: a message without parameters.
#[inline(never)]
pub unsafe extern "C" fn msg_send_basic(id: u32, dest: u32, src: u32) {
    hostmsg::ke_msg_send(msg_alloc(id, dest, src, 0));
}

// ---- the task states ------------------------------------------------------

/// Where the state of the task instance `id` (task, instance << 8) is.
unsafe fn state_word(id: u32) -> Option<*mut u16> {
    match id {
        0 => Some(MM_STATE as *mut u16),
        5 => Some(CONFIG_STATE as *mut u16),
        _ => {
            log::event("state_no_task", &[id]);
            None
        }
    }
}

/// `ke_state_get`. (The vendor's asserted for a task that is none; ours logs
/// it and says 0.)
pub unsafe extern "C" fn state_get(id: u32) -> u32 {
    state_word(id).map_or(0, |w| w.read_volatile() as u32)
}

/// `ke_state_set`: a new state; when it is another one, the messages the task
/// had saved go back to the queue, in their order.
pub unsafe extern "C" fn state_set(id: u32, state: u32) {
    let Some(w) = state_word(id) else { return };
    if w.read_volatile() as u32 == state {
        return;
    }
    w.write_volatile(state as u16);
    loop {
        let msg = list::extract_first(QUEUE_SAVED as *mut u8, |m| rd16(m, M_DEST) as u32 == id);
        if msg.is_null() {
            return;
        }
        vendor_critical(|| list::push_back(QUEUE_SENT as *mut u8, msg));
        evt_set(EVT_MESSAGES);
    }
}
