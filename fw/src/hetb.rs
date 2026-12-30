// SPDX-License-Identifier: MIT
//! HE: the answer to a Trigger frame.
//!
//! The access point asks stations to send at the same time, each on its own
//! tones, with a Trigger frame; the answer has to be on the air a SIFS later.
//! The MAC's receiver puts the frame into ring 2 and raises IRQ 3 (bit 4,
//! "HE protocol trigger") while it still receives; the firmware reads what
//! the hardware has understood of it, hangs one descriptor into queue 5 and
//! starts its DMA. There are three answers, and none of them carries data:
//!
//! - the frame is not for us, or asks for less than fits: a descriptor with
//!   no frame (padding);
//! - a Buffer Status Report Poll: a QoS Null that says "nothing queued for
//!   TID 0";
//! - every other: a QoS Null with an HT Control field, the UL power headroom.
//!
//! The vendor's image has code for answers with data out of the queues, and
//! for the MU EDCA parameters that go with it, but nothing ever sets the two
//! flags they hang on (bit 0 of the state's last word is only cleared, and
//! "MU EDCA on" is set by a function without a caller): they are left out,
//! and with them what the vendor notes of a Trigger frame only for them. So
//! is the PS-Poll for an announced target wake time (no such agreement
//! exists without the vendor's task for them).
//!
//! Differences: a Trigger frame too short, or with a key index that is no
//! station's, resets the vendor's MAC (a recoverable assert); here it is not
//! for us. The waits for the hardware end. The longest A-MPDU a station
//! takes is the station's that asks, not the one's before it.
//!
//! **None of this has been on the air**: no access point that sends Trigger
//! frames was at hand. It was compared with the vendor's in an emulator, which
//! says nothing about its time.

use crate::mem::{rd16, rd16u, rd32, rd8, reg_rd, reg_wr, vendor_critical, wr16, wr32, wr8};
use crate::rxring::{self, rxdesc};
use crate::vendor::{self, sta_info, vif_info};
use crate::{log, phy, vif};

/// The state (cleared at each start), where the vendor has it: the interface
/// it answers for; of the last Trigger frame for us, its station, the HT
/// Control field of the answer, the type; whether it is to be answered with a
/// frame; whether one is on its way.
const STATE: usize = 0x0018_9474;
const STATE_SIZE: usize = 0xd4;
const S_VIF: usize = 0x10;
const S_STATION: usize = 0xa8;
const S_HT_CONTROL: usize = 0xac;
const S_TYPE: usize = 0xbf;
const S_FOR_US: usize = 0xc8;
const S_PROGRESS: usize = 0xd0;
/// `S_PROGRESS`: an answer is with the hardware; the hardware has cancelled
/// the one that is still to come.
const ANSWERED: u32 = 2;
const CANCELLED: u32 = 4;
/// Set while the ring is walked for the Trigger frame (`txirq` drops a Block
/// Ack found then).
pub const POLLING: usize = 0x0018_253c;

/// The answers, in memory the DMA reads. A descriptor ("THD") starts with a
/// pattern; its fields as in `txframe`, less the 12 bytes before the pattern
/// there.
const FRAMES: usize = 0x0017_6c40;
const REPORT_FRAME: usize = FRAMES + 0x44;
const REPORT: usize = FRAMES + 0x5c;
const REPORT_PBD: usize = FRAMES + 0xa0;
const REPORT_QOS: usize = FRAMES + 0xb4;
const NULL: usize = FRAMES + 0x398;
const NULL_FRAME: usize = FRAMES + 0x3dc;
const PADDING: usize = FRAMES + 0x3fc;
const POLICY: usize = FRAMES + 0x440;
const FRAMES_SIZE: usize = 0x4c8;
const D_NEXT_EXCHANGE: usize = 0x04;
const D_NEXT_MPDU: usize = 0x08;
const D_FIRST_PBD: usize = 0x0c;
const D_START: usize = 0x10;
const D_END: usize = 0x14;
const D_LENGTH: usize = 0x18;
const D_POLICY: usize = 0x24;
const D_MAC2: usize = 0x38;
const D_STATUS: usize = 0x3c;
const THD_PATTERN: u32 = 0xcafe_babe;
const PBD_PATTERN: u32 = 0xcafe_fade;
const POLICY_PATTERN: u32 = 0xbadc_ab1e;
/// `D_MAC2`: an interrupt when it is done; `D_STATUS`: what the firmware
/// leaves alone.
const MAC2_INT: u32 = 0x100;
const STATUS_KEPT: u32 = 0xff00;
/// A buffer descriptor: the data's start and end.
const PBD_START: usize = 0x08;
const PBD_END: usize = 0x0c;
/// The policy table's two MAC control words.
const P_MAC1: usize = 0x0c;
const P_MAC2: usize = 0x10;

/// The frames: QoS Null to the DS, with "+HTC" for the HT Control field; the
/// addresses; the QoS control: no acknowledgement and "queue size" (bits 4,
/// 5), the size in the upper byte (0xff: not known).
const FC_QOS_NULL: u16 = 0x01c8;
const FC_QOS_NULL_HTC: u16 = 0x81c8;
const H_ADDR1: usize = 4;
const H_ADDR2: usize = 10;
const H_ADDR3: usize = 16;
const H_QOS: usize = 24;
const H_HTC: usize = 26;
const HEADER: usize = 24;
const QOS_EMPTY: u16 = 0x0030;
const QOS_UNKNOWN: u16 = 0xff30;
const LEN_REPORT: u32 = 30;
const LEN_NULL: u32 = 34;
/// The HT Control field's HE variant with one control: UL power headroom.
const HTC_HEADROOM: u32 = 0x13;
const HTC_VALUE: u32 = 6;
const HEADROOM_AT_START: u32 = 7;

/// The Trigger frame's types: every one but this gets the QoS Null.
const TYPE_REPORT_POLL: u8 = 4;
/// A received frame: the shortest Trigger frame; the status word's "the key
/// index is valid" and the index, stations from 16 on.
const SHORTEST: u16 = 0x1d;
const RX_KEY_VALID: u32 = 1 << 25;
const FIRST_STATION_KEY: u32 = 16;
const STATIONS: u32 = 0x24;
/// The station's entry: its address; the longest HE A-MPDU it takes.
const STA_MAC: usize = 0x26;
const STA_MAX_HE: usize = 0x0c;
/// An answer needs more than this many bytes.
const ROOM: u32 = 0x27;

const REG_VERSION_1: usize = 0x4032_0004;
const VERSION_1_HE: u32 = 1 << 15;
const REG_TIMER_NOW: usize = 0x4032_0120;
/// Bits 7 and 9: Trigger frames are answered. (`txirq` sets bit 9 again after
/// each answer.)
const REG_CONTROL: usize = 0x4032_0324;
const CONTROL_ON: u32 = 0x200;
const CONTROL_BIT7: u32 = 0x80;
/// Bits 0-5 have to be above `MARGIN` for an answer [I: the time left before
/// it has to start; the vendor's margin is 3 and a byte of its
/// configuration, 5]; bits 28-31 are set at the start, bit 29 if the modem sends
/// LDPC.
const REG_UPLINK: usize = 0x4032_0630;
const MARGIN: u32 = 8;
const UPLINK_LDPC: u32 = 0xb000_0000;
const UPLINK_NO_LDPC: u32 = 0x9000_0000;
const REG_INT_STATUS: usize = 0x4032_8078;
const REG_INT_ENABLE: usize = 0x4032_8080;
const INT_TRIGGER: u32 = 0x10;
const INT_CANCELLED: u32 = 0x1000;
/// Queue 5's DMA: its head, and in the set, clear and status registers its
/// "new head" and "halt" bits and its state.
const REG_DMA_SET: usize = 0x4032_8180;
const REG_DMA_CLEAR: usize = 0x4032_8184;
const REG_DMA_STATUS: usize = 0x4032_8188;
const REG_HEAD: usize = 0x4032_81ac;
const DMA_NEW_HEAD: u32 = 0x2000;
const DMA_HALT: u32 = 0x10_0000;
const DMA_STATE: u32 = 0x30_0000;
/// What the hardware has read out of the Trigger frame: the Common Info field
/// (the type in bits 0-3), the User Info field meant for us, the bytes that
/// fit (bit 31: valid), and the UL power headroom (bits 24-31).
const REG_COMMON: usize = 0x4032_8358;
const REG_USER: usize = 0x4032_835c;
const REG_LENGTH: usize = 0x4032_8360;
const REG_HEADROOM: usize = 0x4032_8364;
const LENGTH_VALID: u32 = 1 << 31;
const LENGTH: u32 = 0xf_fffc;

/// How long the hardware may take, in microseconds. (The vendor waits for
/// ever.)
const WAIT: u32 = 1000;

/// For the host to read out of the chip (`tools/exp-smac.sh hetb`).
#[repr(C)]
struct Seen {
    /// Trigger frames: all, not for us, too late for an answer, asking for
    /// too little; by type.
    triggers: u32,
    not_ours: u32,
    too_late: u32,
    no_room: u32,
    types: [u32; 16],
    /// Answers: padding, buffer status, QoS Null; not given because the
    /// hardware had cancelled it.
    paddings: u32,
    reports: u32,
    nulls: u32,
    withheld: u32,
    /// Their ends: done, cancelled, cancelled before they were given, done
    /// without having been given.
    done: u32,
    cancelled: u32,
    cancelled_early: u32,
    strays: u32,
    /// The hardware took longer than `WAIT`.
    slow: u32,
    /// The last one for us as the hardware has read it: the Common Info, the
    /// User Info, the bytes that fit; when it was seen and answered (the
    /// MAC's microseconds).
    common: u32,
    user: u32,
    length: u32,
    seen_at: u32,
    answered_at: u32,
}

#[used]
static mut SEEN: Seen = Seen {
    triggers: 0,
    not_ours: 0,
    too_late: 0,
    no_room: 0,
    types: [0; 16],
    paddings: 0,
    reports: 0,
    nulls: 0,
    withheld: 0,
    done: 0,
    cancelled: 0,
    cancelled_early: 0,
    strays: 0,
    slow: 0,
    common: 0,
    user: 0,
    length: 0,
    seen_at: 0,
    answered_at: 0,
};

macro_rules! count {
    ($($field:tt)+) => {
        let s = &raw mut SEEN;
        (*s).$($field)+ = (*s).$($field)+.wrapping_add(1);
    };
}

fn state() -> *mut u8 {
    STATE as *mut u8
}

/// Reads a register until `done` of it, for `WAIT` at most.
unsafe fn until(reg: usize, done: impl Fn(u32) -> bool) -> Option<u32> {
    let start = reg_rd(REG_TIMER_NOW);
    loop {
        let v = reg_rd(reg);
        if done(v) {
            return Some(v);
        }
        if reg_rd(REG_TIMER_NOW).wrapping_sub(start) > WAIT {
            count!(slow);
            log::event("hetb_slow", &[reg as u32, v]);
            return None;
        }
    }
}

// ---- set up, on and off ----------------------------------------------------

/// A descriptor, its frame (if any) from `start` to `end`, both included.
unsafe fn descriptor(d: usize, start: usize, end: usize, length: u32) {
    let d = d as *mut u8;
    wr32(d, 0, THD_PATTERN);
    wr32(d, D_START, start as u32);
    wr32(d, D_END, end as u32);
    wr32(d, D_LENGTH, length);
    wr32(d, D_POLICY, POLICY as u32);
}

/// `txl_he_init`, with the start of the lower MAC's transmitter: no interface,
/// the three answers made ready.
#[inline(never)]
pub unsafe extern "C" fn init() {
    core::ptr::write_bytes(state(), 0, STATE_SIZE);
    core::ptr::write_bytes(FRAMES as *mut u8, 0, FRAMES_SIZE);
    wr32(state(), S_HT_CONTROL, HTC_HEADROOM | HEADROOM_AT_START << HTC_VALUE);
    wr32(POLICY as *mut u8, 0, POLICY_PATTERN);

    descriptor(REPORT, REPORT_FRAME, REPORT_FRAME + HEADER - 1, LEN_REPORT);
    wr32(REPORT as *mut u8, D_FIRST_PBD, REPORT_PBD as u32);
    let pbd = REPORT_PBD as *mut u8;
    wr32(pbd, 0, PBD_PATTERN);
    wr32(pbd, PBD_START, REPORT_QOS as u32);
    wr32(pbd, PBD_END, REPORT_QOS as u32 + 1);
    wr16(REPORT_FRAME as *mut u8, 0, FC_QOS_NULL);

    // (its data end counts the checksum, which the hardware makes)
    descriptor(NULL, NULL_FRAME, NULL_FRAME + LEN_NULL as usize - 1, LEN_NULL);
    wr16(NULL_FRAME as *mut u8, 0, FC_QOS_NULL_HTC);
    wr16(NULL_FRAME as *mut u8, H_QOS, QOS_UNKNOWN);

    descriptor(PADDING, 0, 0, 0);

    let coding = if phy::sends_ldpc() { UPLINK_LDPC } else { UPLINK_NO_LDPC };
    reg_wr(REG_UPLINK, reg_rd(REG_UPLINK) & 0x0fff_ffff | coding);
}

/// `txl_he_reset`, with a reset of the MAC: the same, but it still answers for
/// its interface.
#[inline(never)]
pub unsafe extern "C" fn reset() {
    let vif = rd32(state(), S_VIF);
    init();
    wr32(state(), S_VIF, vif);
}

/// With an HE association: it answers for the interface, if that is the only
/// one, a station's, and MAC and modem can HE.
#[inline(never)]
pub unsafe extern "C" fn choose() {
    let vif = vif::only_station();
    if reg_rd(REG_VERSION_1) & VERSION_1_HE != 0 && phy::he_supported() && !vif.is_null() {
        wr32(state(), S_VIF, vif as u32);
        on();
    } else {
        off();
        wr32(state(), S_VIF, 0);
    }
}

/// The interface is gone.
pub unsafe fn forget(vif: *mut u8) {
    if rd32(state(), S_VIF) == vif as u32 {
        wr32(state(), S_VIF, 0);
    }
}

/// Trigger frames are answered.
#[inline(never)]
pub unsafe extern "C" fn on() {
    reg_wr(REG_INT_ENABLE, reg_rd(REG_INT_ENABLE) | INT_TRIGGER);
    reg_wr(REG_CONTROL, reg_rd(REG_CONTROL) | CONTROL_ON);
    reg_wr(REG_CONTROL, reg_rd(REG_CONTROL) | CONTROL_BIT7);
}

/// They are not.
#[inline(never)]
pub unsafe extern "C" fn off() {
    reg_wr(REG_CONTROL, reg_rd(REG_CONTROL) & !CONTROL_ON);
    reg_wr(REG_INT_ENABLE, reg_rd(REG_INT_ENABLE) & !INT_TRIGGER);
}

// ---- a Trigger frame -------------------------------------------------------

/// The station a received Trigger frame is from, if it is one of our
/// interface's.
unsafe fn sender(d: *mut u8) -> Option<*mut u8> {
    let st = rd32(d, rxdesc::STATUS);
    let key = (st & 0x1ff_ffff) >> 15;
    if rd16(d, rxdesc::FRMLEN) < SHORTEST || st & RX_KEY_VALID == 0 || !(FIRST_STATION_KEY..FIRST_STATION_KEY + STATIONS).contains(&key) {
        return None;
    }
    let sta = (vendor::STA_INFO_TAB + (key - FIRST_STATION_KEY) as usize * vendor::STA_INFO_SIZE) as *mut u8;
    let vif = vendor::VIF_INFO_TAB + rd8(sta, sta_info::VIF_IDX) as usize * vendor::VIF_INFO_SIZE;
    if rd8(sta, sta_info::VALID) == 0 || rd32(state(), S_VIF) != vif as u32 {
        return None;
    }
    Some(sta)
}

/// `txl_he_trigger_push`: a Trigger frame from ring 2; what is needed for the
/// answer is noted.
#[inline(never)]
pub unsafe extern "C" fn received(d: *mut u8) {
    let s = state();
    count!(triggers);
    wr8(s, S_FOR_US, 0);
    let Some(sta) = sender(d) else {
        count!(not_ours);
        return;
    };
    if reg_rd(REG_UPLINK) & 0x3f <= MARGIN {
        count!(too_late);
        return;
    }
    let common = reg_rd(REG_COMMON);
    let kind = common & 0xf;
    count!(types[kind as usize]);
    let Some(length) = until(REG_LENGTH, |v| v & LENGTH_VALID != 0) else {
        return;
    };
    wr8(s, S_TYPE, kind as u8);
    wr32(s, S_STATION, sta as u32);
    wr32(s, S_HT_CONTROL, HTC_HEADROOM | (reg_rd(REG_HEADROOM) >> 24) << HTC_VALUE);
    let room = (length & LENGTH).min(rd32(sta, STA_MAX_HE));
    if room > ROOM {
        wr8(s, S_FOR_US, 1);
    } else {
        count!(no_room);
    }
    let seen = &raw mut SEEN;
    (*seen).common = common;
    (*seen).user = reg_rd(REG_USER);
    (*seen).length = length;
    (*seen).seen_at = reg_rd(REG_TIMER_NOW);
}

unsafe fn address(from: *mut u8, frame: *mut u8, at: usize) {
    wr16(frame, at, rd16u(from, 0));
    wr16(frame, at + 2, rd16u(from, 2));
    wr16(frame, at + 4, rd16u(from, 4));
}

/// The addresses of an answer: to the station, from the interface, the BSS's.
unsafe fn addresses(frame: usize) {
    let frame = frame as *mut u8;
    let sta = (rd32(state(), S_STATION) as *mut u8).add(STA_MAC);
    address(sta, frame, H_ADDR1);
    address((rd32(state(), S_VIF) as *mut u8).add(vif_info::MAC_ADDR), frame, H_ADDR2);
    address(sta, frame, H_ADDR3);
}

/// The answer, unless the hardware has cancelled it by now.
#[inline(never)]
pub unsafe extern "C" fn answer() {
    let s = state();
    let progress = rd32(s, S_PROGRESS);
    if progress & CANCELLED != 0 {
        count!(withheld);
        wr32(s, S_PROGRESS, progress & !CANCELLED);
        return;
    }
    wr32(s, S_PROGRESS, progress | ANSWERED);
    let d = if rd8(s, S_FOR_US) == 0 {
        count!(paddings);
        PADDING
    } else if rd8(s, S_TYPE) == TYPE_REPORT_POLL {
        count!(reports);
        addresses(REPORT_FRAME);
        wr16(REPORT_QOS as *mut u8, 0, QOS_EMPTY);
        REPORT
    } else {
        count!(nulls);
        addresses(NULL_FRAME);
        let htc = rd32(s, S_HT_CONTROL);
        wr16(NULL_FRAME as *mut u8, H_HTC, htc as u16);
        wr16(NULL_FRAME as *mut u8, H_HTC + 2, (htc >> 16) as u16);
        NULL
    };
    wr8(s, S_FOR_US, 0);
    wr32(POLICY as *mut u8, P_MAC1, 0);
    wr32(POLICY as *mut u8, P_MAC2, 0);
    let thd = d as *mut u8;
    wr32(thd, D_NEXT_EXCHANGE, 0);
    wr32(thd, D_NEXT_MPDU, 0);
    wr32(thd, D_MAC2, MAC2_INT);
    wr32(thd, D_STATUS, rd32(thd, D_STATUS) & STATUS_KEPT);
    reg_wr(REG_HEAD, d as u32);
    reg_wr(REG_DMA_SET, DMA_NEW_HEAD);
    (*(&raw mut SEEN)).answered_at = reg_rd(REG_TIMER_NOW);
}

/// From IRQ 3: the Trigger frame is looked for in ring 2, and answered.
#[inline(never)]
pub unsafe extern "C" fn due() {
    wr8(POLLING as *mut u8, 0, 1);
    rxring::immediate_frame_get();
    wr8(POLLING as *mut u8, 0, 0);
    answer();
}

/// IRQ 3 finds that the hardware has cancelled the answer it asks for.
pub unsafe fn cancelled_early() {
    count!(cancelled_early);
    wr32(state(), S_PROGRESS, rd32(state(), S_PROGRESS) | CANCELLED);
}

/// `txl_he_tb_transmit_cancelled`, from IRQ 4: the hardware does not send the
/// answer (the channel is taken [I]).
#[inline(never)]
pub unsafe extern "C" fn cancelled() {
    count!(cancelled);
    reg_wr(REG_DMA_SET, DMA_HALT);
    until(REG_DMA_STATUS, |v| v & DMA_STATE == 0);
    reg_wr(REG_DMA_CLEAR, DMA_HALT);
    let s = state();
    let progress = rd32(s, S_PROGRESS);
    if progress & ANSWERED != 0 {
        wr32(s, S_PROGRESS, progress & !ANSWERED);
        return;
    }
    // before it was given: IRQ 3, which has yet to come, gives none; it may
    // have come just now and taken the interrupt's bit
    vendor_critical(|| {
        if reg_rd(REG_INT_STATUS) & INT_CANCELLED != 0 {
            count!(cancelled_early);
            wr32(s, S_PROGRESS, rd32(s, S_PROGRESS) | CANCELLED);
        }
    });
}

/// `txl_he_tb_transmit_trigger`, from IRQ 4: the answer is sent.
#[inline(never)]
pub unsafe extern "C" fn done() {
    let progress = rd32(state(), S_PROGRESS);
    if progress & ANSWERED != 0 {
        count!(done);
        wr32(state(), S_PROGRESS, progress & !ANSWERED);
    } else {
        count!(strays);
    }
}

// ---- a Block Ack for several stations --------------------------------------

/// The frame's "per AID and TID" records start here; its length counts the
/// checksum.
const MBA_RECORDS: usize = 0x12;
/// A record's first half word: the AID, "acknowledged as a whole" (no more
/// follows), the TID; 2045 is a station without an association (its address
/// follows).
const MBA_AID: u16 = 0x7ff;
const MBA_ALL: u16 = 0x800;
const MBA_UNASSOCIATED: u16 = 0x7fd;
const MBA_UNASSOCIATED_LEN: usize = 12;
/// The starting sequence control's fragment number says how long the bitmap
/// is, in bits 1 and 2; bit 3 is reserved.
const MBA_RESERVED: u16 = 8;
const MBA_BITMAP: [u8; 4] = [8, 16, 32, 4];

/// `d`: the frame; `aid`, `tid`: whose record is looked for. None there, or
/// the frame ends in the middle of one: `None`. With "all", `Some(None)`;
/// else where its starting sequence control is, and how much from there.
unsafe fn record(d: *mut u8, aid: u16, tid: u16) -> Option<Option<(*mut u8, usize)>> {
    let mut left = (rd16(d, rxdesc::FRMLEN) as usize).saturating_sub(MBA_RECORDS);
    let mut at = (rd32(rd32(d, rxdesc::FIRST_RBD) as *mut u8, 8) as *mut u8).add(MBA_RECORDS);
    while left > 1 {
        let who = rd16(at, 0);
        let len = if who & MBA_AID == MBA_UNASSOCIATED {
            MBA_UNASSOCIATED_LEN
        } else if who & MBA_ALL != 0 {
            2
        } else {
            if left < 4 || rd16(at, 2) & MBA_RESERVED != 0 {
                return None;
            }
            let len = 4 + MBA_BITMAP[(rd16(at, 2) >> 1 & 3) as usize] as usize;
            if left < len {
                return None;
            }
            len
        };
        if who & MBA_AID == aid {
            if who & MBA_ALL != 0 {
                return Some(None);
            }
            // (only the station's first record counts, as in the vendor's)
            return (who >> 12 == tid).then(|| Some((at.add(2), len - 2)));
        }
        left = left.saturating_sub(len);
        at = at.add(len);
    }
    None
}

/// A Block Ack for several stations: whether it has something for the A-MPDU,
/// whose copy of the bitmap (at `copy`, with its starting sequence control
/// before it) and pointer to it (at `ptr`; 0: everything has arrived) are set
/// then.
pub unsafe fn block_ack(d: *mut u8, sta: usize, tid: u8, copy: *mut u8, ptr: *mut u8) -> bool {
    // (bit 9 without bit 10 of the status [I: not received well])
    if rd32(d, rxdesc::STATUS) & 0x600 == 0x200 {
        return false;
    }
    let sta = (vendor::STA_INFO_TAB + sta * vendor::STA_INFO_SIZE) as *mut u8;
    match record(d, rd16(sta, sta_info::AID), tid as u16) {
        None => false,
        Some(None) => {
            wr32(ptr, 0, 0);
            true
        }
        Some(Some((from, len))) => {
            let mut i = 0;
            while i < len {
                wr8(copy, i, rd8(from, i));
                i += 1;
            }
            wr32(ptr, 0, copy as u32);
            true
        }
    }
}
