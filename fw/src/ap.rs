// SPDX-License-Identifier: MIT
//! An access point's beacons (`docs/ap-mode.md`). The host gives the
//! beacon in two pieces, what goes before the TIM and what goes behind it, says for
//! whom frames wait, and starts and stops the interface; the rest is here.
//!
//! About 3 ms before a beacon is due the MAC says so (general interrupt, bits 0 and
//! 18). `tbtt` puts the beacon together in one piece and pushes it on queue 4, which
//! the MAC sends at its time [I: nothing in the vendor's code waits for that time;
//! the board has to show it].
//!
//! Unlike the vendor's `mm_bcn`: one buffer instead of a chain of four, so that a
//! beacon is copied each time (some 400 bytes; the vendor's copies it when the host
//! changes it and patches the TIM); a beacon that is not out when the next is due is
//! given up, where the vendor's stopped in an assertion; one interface; no P2P and no
//! channel switch count.

use crate::beacon::{Tim, AIDS, BYTES, TIM_MAX};
use crate::mem::{rd16, rd16u, rd32, rd8, reg_rd, vendor_critical, wr16, wr32, wr8};
use crate::vendor::{self, hostif, sta_info, txdesc, vif_info};
use crate::{log, mm, tx, txctl, txframe, txreset};

/// The kernel event of the interrupt (the vendor's).
pub const EVT_TBTT: u32 = 0x0100_0000;
/// The time to the next beacon, in units of 32 µs. Between 50 µs and 3 ms of it left
/// a beacon can still be handed over (the vendor's limits).
const REG_TO_TBTT: usize = 0x4032_8040;
const LEAST_LEFT: u32 = 50;
const MOST_LEFT: u32 = 2999;
const QUEUE: u32 = 4;
/// The MAC's word 2 of the beacon: its type and subtype, valid (bits 0 to 6: from
/// them the MAC knows that it puts the time stamp in [I]), and bit 24 [the vendor's
/// for beacons; not read].
const MAC2_BEACON: u32 = 0x0100_0041;
const NO_STATION: u8 = 0xff;
/// In the frame: the sequence number.
const SEQUENCE: usize = 22;
/// The shortest beacon there can be before the TIM: header, time stamp, interval,
/// capabilities.
const HEAD_MIN: usize = 24 + 12;

/// What was the vendor's beacons' memory (tables, descriptors, buffers for four
/// interfaces), which nothing else of ours uses: the descriptor, its hardware part,
/// its buffer, the host's pieces twice: those in use, those coming in.
const DESC: usize = 0x0017_4bec;
const HW: usize = DESC + txframe::FRAME_SIZE;
const BUFFER: usize = HW + txframe::HWDESC_SIZE;
const BEACON: usize = BUFFER + txframe::B_FRAME;
/// The longest head and tail together.
pub const PIECES_MAX: usize = 704;
const PIECES: [usize; 2] = [BEACON + PIECES_MAX + TIM_MAX.next_multiple_of(4), BEACON + 2 * PIECES_MAX + TIM_MAX.next_multiple_of(4)];
const MEMORY_END: usize = 0x0017_58cc;
const _: () = assert!(PIECES[1] + PIECES_MAX <= MEMORY_END && BEACON % 4 == 0);

struct Ap {
    /// The interface's index and one, or 0: none is an access point.
    vif: u8,
    /// Which of the two copies is in use; the lengths of its pieces (0: none yet).
    at: u8,
    head: u16,
    tail: u16,
    /// Bytes that have come of the other.
    coming: u16,
    /// A beacon is with the MAC.
    out: bool,
}

static mut AP: Ap = Ap { vif: 0, at: 0, head: 0, tail: 0, coming: 0, out: false };
static mut TIM: Tim = Tim::new();

/// For the host to read out of the chip (`tools/exp-smac.sh ap`).
#[repr(C)]
struct Seen {
    /// Beacons due; handed over; out; without the MAC's "sent".
    due: u32,
    pushed: u32,
    sent: u32,
    failed: u32,
    /// Not handed over: none from the host, too late, not on the channel, the last
    /// one still there.
    none: u32,
    late: u32,
    away: u32,
    stuck: u32,
    /// The least time that was left, the most (µs).
    left_min: u32,
    left_max: u32,
    /// Beacons from the host, TIM changes.
    changes: u32,
    tims: u32,
    /// Group frames kept for a DTIM, sent behind one, given up; clients that fell asleep,
    /// that woke; frames held for one asleep, given up.
    group_kept: u32,
    group_sent: u32,
    group_lost: u32,
    asleep: u32,
    awake: u32,
    held: u32,
    held_lost: u32,
    /// frames for a client that is away, given up
    unheard: u32,
}

#[used]
static mut SEEN: Seen = Seen {
    due: 0,
    pushed: 0,
    sent: 0,
    failed: 0,
    none: 0,
    late: 0,
    away: 0,
    stuck: 0,
    left_min: 0,
    left_max: 0,
    changes: 0,
    tims: 0,
    group_kept: 0,
    group_sent: 0,
    group_lost: 0,
    asleep: 0,
    awake: 0,
    held: 0,
    held_lost: 0,
    unheard: 0,
};

macro_rules! count {
    ($field:ident) => {
        let s = &raw mut SEEN;
        (*s).$field = (*s).$field.wrapping_add(1);
    };
}

unsafe fn vif_entry(idx: u8) -> *mut u8 {
    (vendor::VIF_INFO_TAB + idx as usize * vendor::VIF_INFO_SIZE) as *mut u8
}

/// Interface `idx` is an access point's from now on, without a beacon yet.
pub unsafe fn begin(idx: u8) {
    txframe::init_desc(DESC as *mut u8, BUFFER as *mut u8, HW as *mut u8, (BUFFER + txframe::B_TABLE) as *mut u8);
    AP = Ap { vif: idx + 1, at: 0, head: 0, tail: 0, coming: 0, out: false };
    (*(&raw mut TIM)).start(1);
}

/// It is none any more. (With the MAC idle, and what it had flushed.)
pub unsafe fn end(idx: u8) {
    if is(idx) {
        AP.vif = 0;
        group_drop();
    }
}

/// At MM's start.
pub unsafe fn init() {
    AP.vif = 0;
    AP.out = false;
    GROUP = [0; 2];
    KEPT = 0;
    BEHIND = 0;
}

pub unsafe fn is(idx: u8) -> bool {
    AP.vif as u32 == idx as u32 + 1
}

/// A part of the host's beacon: `len` bytes for `pos` on, of `head` and `tail` bytes
/// one behind the other. With the last part it takes the place of the one before,
/// from the next beacon on, a DTIM every `period`. False: it does not fit together.
pub unsafe fn beacon(idx: u8, period: u8, head: usize, tail: usize, pos: usize, data: *const u8, len: usize) -> bool {
    let ap = &mut *(&raw mut AP);
    if !is(idx)
        || !(HEAD_MIN..=PIECES_MAX).contains(&head)
        || head + tail > PIECES_MAX
        || (pos != 0 && pos != ap.coming as usize)
        || pos + len > head + tail
    {
        ap.coming = 0;
        return false;
    }
    let other = ap.at ^ 1;
    core::ptr::copy_nonoverlapping(data, (PIECES[other as usize & 1] + pos) as *mut u8, len);
    ap.coming = (pos + len) as u16;
    if pos + len == head + tail {
        if ap.head == 0 {
            (*(&raw mut TIM)).start(period);
        }
        ap.at = other;
        ap.head = head as u16;
        ap.tail = tail as u16;
        ap.coming = 0;
        count!(changes);
    }
    true
}

/// Frames wait for the station the access point calls `aid`, or no more.
pub unsafe fn waiting(idx: u8, aid: usize, on: bool) -> bool {
    count!(tims);
    is(idx) && (*(&raw mut TIM)).set(aid, on)
}

/// The beacon about to go, whole, behind the descriptor's buffer. Its length.
unsafe fn compose(vif_idx: u8, group: bool) -> usize {
    let ap = &*(&raw const AP);
    let tim = &*(&raw const TIM);
    let from = PIECES[ap.at as usize & 1] as *const u8;
    let to = BEACON as *mut u8;
    let (head, tail) = (ap.head as usize, ap.tail as usize);
    let mut element = [0u8; TIM_MAX];
    let n = tim.element(&held_for(vif_idx), group, &mut element);
    core::ptr::copy_nonoverlapping(from, to, head);
    core::ptr::copy_nonoverlapping(element.as_ptr(), to.add(head), n);
    core::ptr::copy_nonoverlapping(from.add(head), to.add(head + n), tail);
    wr16(to, SEQUENCE, txframe::sequence_number() << 4);
    head + n + tail
}

/// The kernel event: a beacon is due in some 3 ms.
pub unsafe extern "C" fn tbtt() {
    vendor::ke_evt_clear(EVT_TBTT);
    let ap = &mut *(&raw mut AP);
    if ap.vif == 0 {
        return;
    }
    let vif = vif_entry(ap.vif - 1);
    if rd8(vif, vif_info::ACTIVE) == 0 {
        return;
    }
    count!(due);
    // what the last one left on the queue
    vendor_critical(|| {
        txctl::halt_ac(QUEUE);
        txreset::flush_ac(QUEUE);
    });
    if ap.out {
        // its confirmation comes now, and the descriptor with it
        count!(stuck);
    } else if ap.head == 0 {
        count!(none);
    } else if crate::chan::is_tx_allowed(vif) == 0 {
        count!(away);
    } else {
        push(vif);
    }
    (*(&raw mut TIM)).next();
}

unsafe fn push(vif: *mut u8) {
    let group = if (*(&raw const TIM)).dtim() { KEPT } else { 0 };
    let len = compose(rd8(vif, vif_info::INDEX), group != 0);
    let left = reg_rd(REG_TO_TBTT).wrapping_mul(32);
    let s = &raw mut SEEN;
    (*s).left_min = if (*s).left_min == 0 { left } else { (*s).left_min.min(left) };
    (*s).left_max = (*s).left_max.max(left);
    if left.wrapping_sub(LEAST_LEFT) >= MOST_LEFT {
        count!(late);
        return;
    }
    let f = DESC as *mut u8;
    txframe::prepare(f, txframe::kind_of(vif), len as u32);
    crate::phy::frame_power(vif, f);
    let hw = rd32(f, txdesc::HW_DESC) as *mut u8;
    wr32(hw, txframe::HW_MAC2, MAC2_BEACON);
    wr32(f, txframe::F_CFM, confirmed as *const () as usize as u32);
    wr8(f, txdesc::VIF_IDX, rd8(vif, vif_info::INDEX));
    wr8(f, txdesc::STAID, NO_STATION);
    // (without a station it is pushed or dropped, never put aside)
    if txframe::push(f, QUEUE) != 0 {
        AP.out = true;
        BEHIND = group;
        count!(pushed);
        mm::no_idle_start();
    }
}

/// The MAC is done with the beacon.
unsafe extern "C" fn confirmed(_env: u32, status: u32) {
    AP.out = false;
    mm::no_idle_stop();
    if status & txdesc::cfm::ST_SUCCESS != 0 {
        count!(sent);
        group_out(BEHIND);
    } else {
        count!(failed);
        if (*(&raw const SEEN)).failed < 8 {
            log::event("beacon_failed", &[status]);
        }
    }
}

// ---- the group, and stations that sleep (A3) -----------------------------------
//
// Who sleeps: every frame of a client's says it (the PM bit), and here it is seen before
// the host sees it. From then on what is on its way to the client is held in its entry's
// lists (`txsched`), also what the MAC did not get through any more; its bit is in the
// TIM; awake, it gets all of it, in front of anything new. mac80211 hears the same and
// keeps what is to come, with TIM bits of its own (`waiting`). So nothing is lost when a
// client falls asleep under traffic, and none of it has to go back over the bus.
//
// Group frames: the host marks those that sleeping clients are to hear. They go behind
// the next DTIM beacon, which says so.

/// What the driver says of a frame, in hostdesc.eth_dest_addr, which nothing else uses
/// (`AICFW_TX_AFTER_DTIM` and `AICFW_TX_THOUGH_ASLEEP` of `fw/abi.h`).
const MARKS: usize = txdesc::ETH_DST;
const AFTER_DTIM: u16 = 1;
/// (an answer to the client's PS-Poll)
const THOUGH_ASLEEP: u16 = 2;
/// The access category group frames go out under, as the management frames.
const AC_GROUP: u32 = 3;
/// The status of a frame that is given up.
const STATUS_GONE: u32 = 0x8000_0000;
/// Frames kept for a DTIM at most, and for sleeping clients, all together. There are
/// 136 blocks for everybody's frames: 32 are always left to who is awake. No client has
/// more than its share of what is held, but `HELD_LEAST` in any case: one that sleeps
/// (or says so to do harm) does not cost the others theirs.
const GROUP_MAX: u32 = 24;
const HELD_MAX: u32 = 80;
const HELD_LEAST: u32 = 16;
/// So long frames are held for a client that sleeps (µs): it listens to beacons, and
/// one that does not come has gone.
const HELD_LONGEST: u32 = 2_000_000;
const VIF_AP: u8 = 2;
const ACS: usize = 5;
const FC_CONTROL: u16 = 0x04;
const FC_TYPE: u16 = 0x0c;
const FC_MORE_FRAGMENTS: u16 = 0x0400;
const FC_PM: u16 = 0x1000;
/// "More data", in the second byte of the frame control.
const MORE_DATA: u8 = 0x20;

/// Group frames for the next DTIM (a `co_list`), how many; how many of them go behind the
/// beacon that is with the MAC.
static mut GROUP: [u32; 2] = [0; 2];
static mut KEPT: u32 = 0;
static mut BEHIND: u32 = 0;
/// Since when each station has slept.
static mut SINCE: [u32; vendor::STA_MAX] = [0; vendor::STA_MAX];

unsafe fn group_list() -> *mut u8 {
    (&raw mut GROUP).cast()
}

unsafe fn now() -> u32 {
    reg_rd(vendor::REG_TIME)
}

/// A management path frame of the host's: true when it waits for the next DTIM.
pub unsafe fn keep_for_dtim(vif: *mut u8, desc: *mut u8) -> bool {
    if rd16u(desc, MARKS) & AFTER_DTIM == 0 || !is(rd8(vif, vif_info::INDEX)) {
        return false;
    }
    if KEPT >= GROUP_MAX {
        count!(group_lost);
        tx::discard_with(desc, AC_GROUP, STATUS_GONE);
    } else {
        count!(group_kept);
        KEPT += 1;
        vendor::co_list_push_back(group_list(), desc);
    }
    true
}

/// The first `n` of the group's frames, each but the last with "more data": who sleeps
/// stays awake until it has heard the last.
unsafe fn group_out(n: u32) {
    for left in (0..n).rev() {
        let desc = vendor::co_list_pop_front(group_list());
        if desc.is_null() {
            break;
        }
        KEPT -= 1;
        if left != 0 {
            let fc = (rd32(desc, txdesc::BUFFER) as *mut u8).add(txdesc::BUF_FRAME + 1);
            wr8(fc, 0, rd8(fc, 0) | MORE_DATA);
        }
        count!(group_sent);
        tx::push(desc, AC_GROUP);
    }
}

unsafe fn group_drop() {
    BEHIND = 0;
    KEPT = 0;
    loop {
        let desc = vendor::co_list_pop_front(group_list());
        if desc.is_null() {
            return;
        }
        tx::discard_with(desc, AC_GROUP, STATUS_GONE);
    }
}

unsafe fn sta_entry(idx: usize) -> *mut u8 {
    (vendor::STA_INFO_TAB + idx * vendor::STA_INFO_SIZE) as *mut u8
}

/// A station's lists of held frames of an access category: those to be sent again,
/// which are older, and new ones; and where they came from in the interface.
const HELD: [(usize, usize); 2] =
    [(hostif::STA_HELD_AGAIN, hostif::VIF_TX_AGAIN), (hostif::STA_HELD, hostif::VIF_TX_LISTS)];

/// Is there room to hold one more for this client? (Asked for a sleeping one's frame only.)
unsafe fn room_to_hold(whose: *mut u8) -> bool {
    let (mut all, mut its, mut clients) = (0, 0, 0);
    for idx in 0..vendor::STA_MAX {
        let sta = sta_entry(idx);
        if rd8(sta, sta_info::VALID) == 0 {
            continue;
        }
        clients += 1;
        if rd8(sta, hostif::STA_PS) != 1 {
            continue;
        }
        let before = all;
        for (held, _) in HELD {
            for ac in 0..ACS {
                let mut e = rd32(sta.add(held + 8 * ac), 0) as *mut u8;
                while !e.is_null() {
                    all += 1;
                    e = rd32(e, 0) as *mut u8;
                }
            }
        }
        if sta == whose {
            its = all - before;
        }
    }
    all < HELD_MAX && its < (HELD_MAX / clients.max(1)).max(HELD_LEAST)
}

/// A frame for a client that sleeps, on the list `held` of its entry.
pub unsafe fn hold(sta: *mut u8, held: usize, desc: *mut u8, ac: usize) {
    if room_to_hold(sta) {
        count!(held);
        vendor::co_list_push_back(sta.add(held + 8 * ac), desc);
    } else {
        count!(held_lost);
        tx::discard_with(desc, ac as u32, STATUS_GONE);
    }
}

/// Does the frame go to its client although that sleeps?
pub unsafe fn though_asleep(desc: *mut u8) -> bool {
    rd16u(desc, MARKS) & THOUGH_ASLEEP != 0
}

/// A frame of a client's, well received. (What counts is what mac80211 counts: the PM
/// bit of data and management frames to us, at the end of an exchange.)
pub unsafe fn heard(vif: *mut u8, sta: *mut u8, hdr: *mut u8, fc: u16) {
    if fc & FC_TYPE == FC_CONTROL || fc & FC_MORE_FRAGMENTS != 0 || rd8(hdr, 4) & 1 != 0 {
        return;
    }
    answered(rd8(sta, sta_info::STA_IDX) as usize, true);
    let sleeps = rd8(sta, hostif::STA_PS) == 1;
    if fc & FC_PM != 0 && !sleeps {
        count!(asleep);
        SINCE[rd8(sta, sta_info::STA_IDX) as usize % vendor::STA_MAX] = now();
        wr8(sta, hostif::STA_PS, 1);
    } else if fc & FC_PM == 0 && sleeps {
        count!(awake);
        wake(vif, sta);
    }
}

/// The client is awake: what was held for it goes in front of what waits on the
/// interface's lists, in its order.
unsafe fn wake(vif: *mut u8, sta: *mut u8) {
    wr8(sta, hostif::STA_PS, 0);
    for (held, to) in HELD {
        for ac in 0..ACS {
            let (from, to) = (sta.add(held + 8 * ac), vif.add(to + 8 * ac));
            let (first, last) = (rd32(from, 0), rd32(from, 4) as *mut u8);
            if first == 0 {
                continue;
            }
            vendor::co_list_init(from);
            vendor_critical(|| {
                let next = rd32(to, 0);
                wr32(last, 0, next);
                wr32(to, 0, first);
                if next == 0 {
                    wr32(to, 4, last as u32);
                }
            });
        }
    }
    vendor::ke_evt_set(hostif::EVT_TX_SCHED);
}

/// What is held for a client is given up.
pub unsafe fn give_up(sta: *mut u8) {
    for (held, _) in HELD {
        for ac in 0..ACS {
            let list = sta.add(held + 8 * ac);
            while rd32(list, 0) != 0 {
                count!(held_lost);
                tx::discard_with(vendor::co_list_pop_front(list), ac as u32, STATUS_GONE);
            }
        }
    }
}

// ---- a client that has gone without saying so -------------------------------------
//
// hostapd finds out after minutes (`ap_max_inactivity`). Until then what the host has for
// it goes out again and again at the lowest rates, and fills the blocks that the others'
// frames need. So one that has answered nothing for a while gets a frame now and then to
// show itself, and the rest is given up.

/// When each client was last heard, or had last acknowledged a frame; how many it has not
/// since; when one was last tried.
static mut ALIVE: [u32; vendor::STA_MAX] = [0; vendor::STA_MAX];
static mut UNANSWERED: [u8; vendor::STA_MAX] = [0; vendor::STA_MAX];
static mut TRIED: [u32; vendor::STA_MAX] = [0; vendor::STA_MAX];
/// It is away with so many unanswered in so long (µs), and is tried so often.
const UNANSWERED_MAX: u8 = 32;
const SILENT_MAX: u32 = 300_000;
const TRY_EVERY: u32 = 100_000;

/// The MAC is done with a frame for a station (`txcfm`).
pub unsafe fn answered(idx: usize, acked: bool) {
    let idx = idx % vendor::STA_MAX;
    if acked {
        ALIVE[idx] = now();
        UNANSWERED[idx] = 0;
    } else {
        UNANSWERED[idx] = UNANSWERED[idx].saturating_add(1);
    }
}

/// May a frame for the client go to the MAC, or is it one of too many for a client that
/// is away?
pub unsafe fn worth_sending(vif: *mut u8, idx: usize) -> bool {
    let idx = idx % vendor::STA_MAX;
    if rd8(vif, vif_info::TYPE) != VIF_AP
        || UNANSWERED[idx] < UNANSWERED_MAX
        || now().wrapping_sub(ALIVE[idx]) < SILENT_MAX
    {
        return true;
    }
    if now().wrapping_sub(TRIED[idx]) < TRY_EVERY {
        count!(unheard);
        return false;
    }
    TRIED[idx] = now();
    true
}

/// For whom frames are held, as the TIM has it; what has been for too long is given up.
unsafe fn held_for(vif_idx: u8) -> [u8; BYTES] {
    let mut bits = [0; BYTES];
    for idx in 0..vendor::STA_MAX {
        let sta = sta_entry(idx);
        if rd8(sta, sta_info::VALID) == 0 || rd8(sta, sta_info::VIF_IDX) != vif_idx || rd8(sta, hostif::STA_PS) != 1 {
            continue;
        }
        if now().wrapping_sub(SINCE[idx]) > HELD_LONGEST {
            give_up(sta);
        }
        let mut some = false;
        for (held, _) in HELD {
            for ac in 0..ACS {
                some |= rd32(sta.add(held + 8 * ac), 0) != 0;
            }
        }
        let aid = rd16(sta, sta_info::AID) as usize;
        if some && aid < AIDS {
            bits[aid / 8] |= 1 << (aid % 8);
        }
    }
    bits
}
