// SPDX-License-Identifier: MIT
//! The host interface's packet memory: descriptors for the SDIO controller's
//! queues, and blocks for packets: small ones for the host (messages,
//! confirms), messages from the host, data from the host. How many there are
//! of each and where they lie is the image's configuration, laid out by the
//! vendor's rule (`pool.rs`).


use crate::mem::{irq_restore, irq_save, rd16, rd32};
use crate::pool::{Given, Pool, HEADER, USER};
use crate::vendor::host_cfg;
use crate::{log, vendor};

const DESC: usize = 0;
const SMALL: usize = 1;
const MSG: usize = 2;
const DATA: usize = 3;
const POOLS: usize = 4;

/// What a block's header says of its pool: the vendor's numbers (the
/// descriptors were pool 0 of a region of their own).
const IDS: [u8; POOLS] = [0, 0, 2, 3];
/// A block's size; a data block's is the configuration's.
const SIZES: [usize; POOLS] = [12, 124, 1596, 0];

/// Who asked for a descriptor when none was there, and how often.
#[derive(Clone, Copy)]
#[repr(C)]
struct Short {
    /// The return address of the call (the last entry: any other caller).
    caller: u32,
    times: u32,
}
const CALLERS: usize = 6;

/// Read out of the chip by `tools/exp-smac.sh pktmem`: the four pools, nine
/// words each, two counts, and the callers that found no descriptor.
#[repr(C)]
struct State {
    pools: [Pool; POOLS],
    /// Frees of something that is no block, and of blocks that were free.
    not_ours: u32,
    twice: u32,
    no_desc: [Short; CALLERS],
}

static mut STATE: State = State {
    pools: [Pool::new(), Pool::new(), Pool::new(), Pool::new()],
    not_ours: 0,
    twice: 0,
    no_desc: [Short { caller: 0, times: 0 }; CALLERS],
};

#[inline(always)]
unsafe fn pool(i: usize) -> *mut Pool {
    (&raw mut STATE.pools).cast::<Pool>().add(i)
}

/// The vendor's start-up calls this where it set up its own block manager:
/// places the pools and queues every block. (The vendor queued them a call
/// later, in four functions that are returns now.)
pub unsafe extern "C" fn init() {
    let cfg = vendor::HOST_CFG as *mut u8;
    let region = |at: usize| {
        let base = rd32(cfg, at) as usize;
        (base, base + rd32(cfg, at + 4) as usize)
    };
    let (a, a_end) = region(host_cfg::REGION_A);
    let (b, b_end) = region(host_cfg::REGION_B);
    let data_size = rd16(vendor::DATA_BLOCK_STRIDE as *mut u8, 0) as usize - HEADER;

    let mut at = a;
    let mut i = 0;
    while i < POOLS {
        if i == SMALL {
            at = b;
        }
        let limit = if i == DESC { a_end } else { b_end };
        let size = if i == DATA { data_size } else { SIZES[i] };
        let count = rd16(cfg, host_cfg::COUNTS[i]) as usize;
        let p = pool(i);
        at = (*p).place(at, size, count, limit);
        if (*p).count != count {
            // the vendor's code would have run over the region's end
            log::event("pktmem_short", &[i as u32, count as u32, (*p).count as u32]);
        }
        (*p).fill(IDS[i]);
        i += 1;
    }
    log::event(
        "pktmem",
        &[
            (*pool(DESC)).first as u32,
            (*pool(SMALL)).first as u32,
            (*pool(MSG)).first as u32,
            (*pool(DATA)).first as u32,
            (*pool(DATA)).stride as u32,
            at as u32,
            b_end as u32,
        ],
    );
}

// (The vendor's code kept counts of the free data and message blocks at
// 0x182360 and 0x182364. Their last readers were the functions that keep
// buffers at the controller, ours by now.)

/// How many data blocks are free.
pub unsafe fn data_free() -> usize {
    (*pool(DATA)).free
}

/// How many bytes a data block has.
pub unsafe fn data_size() -> usize {
    (*pool(DATA)).stride - HEADER
}

unsafe fn take(i: usize) -> *mut u8 {
    let p = pool(i);
    let primask = irq_save();
    let block = (*p).take();
    irq_restore(primask);
    block
}

unsafe fn give(i: usize, block: *mut u8) {
    let p = pool(i);
    let primask = irq_save();
    let given = (*p).give(block);
    irq_restore(primask);
    if given != Given::Freed {
        refused(given, i, block);
    }
}

/// A free that was not one: counted, and the first few logged. The vendor's
/// code queued whatever it was given.
unsafe fn refused(given: Given, i: usize, block: *mut u8) {
    let state = &raw mut STATE;
    let (count, name) = match given {
        Given::Twice => (&raw mut (*state).twice, "pktmem_twice"),
        _ => (&raw mut (*state).not_ours, "pktmem_not_ours"),
    };
    count.write(count.read().wrapping_add(1));
    if count.read() <= 8 {
        log::event(name, &[i as u32, block as u32]);
    }
}

/// A descriptor, or null. `caller` says who asks: an address in the caller's
/// code. The descriptors were the one pool that ran empty (on the board, under
/// TCP traffic from it): who then went without one
/// is noted.
pub unsafe extern "C" fn desc_alloc_for(caller: u32) -> *mut u8 {
    let desc = take(DESC);
    if desc.is_null() {
        let short = (&raw mut STATE.no_desc).cast::<Short>();
        let primask = irq_save();
        let mut i = 0;
        while i < CALLERS - 1 && (*short.add(i)).times != 0 && (*short.add(i)).caller != caller {
            i += 1;
        }
        (*short.add(i)).caller = if i < CALLERS - 1 { caller } else { u32::MAX };
        (*short.add(i)).times = (*short.add(i)).times.wrapping_add(1);
        irq_restore(primask);
    }
    desc
}

pub unsafe extern "C" fn desc_free(desc: *mut u8) {
    give(DESC, desc);
    crate::fromhost::block_back();
}

/// A block for a data packet from the host, or null.
pub unsafe extern "C" fn data_alloc() -> *mut u8 {
    take(DATA)
}

/// A block for a message from the host, or null.
pub unsafe extern "C" fn msg_alloc() -> *mut u8 {
    take(MSG)
}

pub unsafe extern "C" fn msg_free(block: *mut u8) {
    give(MSG, block)
}

/// A block for a small packet to the host, or null.
pub unsafe extern "C" fn small_alloc() -> *mut u8 {
    take(SMALL)
}

/// The same, with a byte in the block's header that says who took it.
pub unsafe extern "C" fn small_alloc_for(user: u32) -> *mut u8 {
    let block = take(SMALL);
    if !block.is_null() {
        block.sub(USER).write(user as u8);
    }
    block
}

/// The vendor's `pkt_mem_free`: a block of any kind goes back to its pool.
/// (The vendor's told the pool from the header and put what it did not know
/// with the small blocks.)
pub unsafe extern "C" fn free(block: *mut u8) -> u32 {
    let at = block as usize;
    let mut i = POOLS;
    while i != 0 {
        i -= 1;
        if (*pool(i)).holds(at) {
            give(i, block);
            if i == DATA {
                crate::fromhost::block_back();
            }
            return 0;
        }
    }
    refused(Given::NotOurs, POOLS, block);
    0
}
