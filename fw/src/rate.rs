// SPDX-License-Identifier: MIT
//! The rates of a station's frames, as the lower MAC wants them: the policy
//! table it copies into every frame (four rates to try in turn, with their
//! powers and flags), a trial frame now and then, and what became of each
//! frame fed back.
//!
//! Which rates: `rc.rs`, the logic, which knows nothing of the chip. Here
//! is everything around it that does: what a station can do (from its entry
//! and our configuration), the table, the fields a trial frame is made
//! from, the clock.
//!
//! In place of the vendor's rate control (rc_init, rc_check, its two
//! feedback entries, rc_update_bw_nss_max) and of the two functions of its
//! upper MAC that filled the table (me_update_buffer_control,
//! me_sta_bw_nss_max_upd).

use crate::phy;
use crate::mem::{rd16, rd32, rd8, reg_rd, vendor_critical, wr16, wr32, wr8};
use crate::rc::{word::QUIET, Caps, Format, Rc, Step, TRIAL_FRAMES};
use crate::vendor::{self, me_env, policy, rc_block, sta_info, txdesc, vif_info};

/// What of the table is stale (`sta_info::POLICY_STALE`). The lower MAC
/// sets `STALE_POWERS` itself after a change of TX power.
const STALE_RATES: u32 = 0x01;
const STALE_PROTECTION: u32 = 0x02;
const STALE_WIDTH: u32 = 0x08;
const STALE_POWERS: u32 = 0x10;
const STALE_TRIAL: u32 = 0x20;
const STALE_COLOUR: u32 = 0x40;

/// A station's statistics are closed and its chain chosen anew this often
/// (microseconds), on the first frame after.
const PERIOD: u32 = 100_000;

/// A rate word: the rate in bits 0-13 (format 11-13, guard interval 9-10,
/// width 7-8, streams and MCS below), then what `update` adds.
mod rate {
    pub const RATE: u32 = 0x3fff;
    /// what a new rate keeps of the word: the protection bits
    pub const KEPT: u32 = 0x1fff_c000;
    pub const PROTECTION: u32 = 0x1fff_c000;
    pub const TRIES_SHIFT: u32 = 29;
    /// how much more quietly a candidate marked so is sent (`rc::word::QUIET`),
    /// dB. Measured on one module, on a channel of 5 GHz: the uplink
    /// was 112 Mbit/s with the tables' levels, 133, 134 and 129 with all of
    /// them 2, 4 and 6 dB lower; on 2.4 GHz 2 to 4 dB were the best. With 3
    /// here the rate control lost 8 Mbit/s against a pinned rate, with 4 one.
    pub const QUIETER: i32 = 4;

    pub fn format(r: u32) -> u32 {
        (r & RATE) >> 11
    }
    /// HT, VHT or HE
    pub fn modern(r: u32) -> bool {
        (r >> 11) & 6 != 0
    }
    /// spatial streams - 1 of a VHT or HE rate, and of an HT one
    pub fn streams_vht(r: u32) -> u32 {
        (r & 0x7f) >> 4
    }
    pub fn streams_ht(r: u32) -> u32 {
        (r & 0x1f) >> 3
    }
    pub fn width(r: u32) -> u32 {
        (r & 0x1ff) >> 7
    }
}

// ---- a rate control per station ------------------------------------------------

/// Stations that have a rate control at a time: an access point's clients. (A
/// station interface has one peer.)
const SLOTS: usize = 8;

/// (`repr(C)`: read by the host in tests, as `rc::Rc`; `tools/rcstate.py`
/// knows the layout. Ten bytes, then the candidates, 14 bytes each, then
/// their count and the chain.)
#[repr(C)]
struct Slot {
    used: bool,
    /// the station's index
    sta: u8,
    /// the rate of the trial under way: a rate word's low 14 bits, and
    /// `rc::word::QUIET`
    trial: u16,
    /// when the statistics were last closed (`REG_TIME`)
    updated: u32,
    /// frames to go before the one that ends the trial's A-MPDU
    close: u8,
    rc: Rc,
    /// what happened, counted for the host to read (`seen`)
    seen: [u16; seen::COUNT],
}

impl Slot {
    const fn new() -> Slot {
        Slot { used: false, sta: 0, trial: 0, updated: 0, close: 0, rc: Rc::new(), seen: [0; seen::COUNT] }
    }
}

/// Counters of a slot, since the station's set-up; they wrap.
mod seen {
    /// trials begun, and how many of them as the first frame of an A-MPDU
    pub const TRIALS: usize = 0;
    pub const TRIALS_AMPDU: usize = 1;
    /// A-MPDUs fed back; with no frame acknowledged; whose first frame was
    /// a trial frame; both
    pub const AMPDUS: usize = 2;
    pub const AMPDUS_LOST: usize = 3;
    pub const AMPDUS_TRIAL: usize = 4;
    pub const AMPDUS_TRIAL_LOST: usize = 5;
    /// frames sent by themselves fed back; given up; that were trial frames
    pub const FRAMES: usize = 6;
    pub const FRAMES_FAILED: usize = 7;
    pub const FRAMES_TRIAL: usize = 8;
    /// feedback for frames that are not counted (management path, basic
    /// rates)
    pub const NOT_COUNTED: usize = 9;
    /// lone frames fed back as neither acknowledged nor given up
    pub const NOT_SENT: usize = 10;
    /// feedback at a rate that is no candidate
    pub const NO_CANDIDATE: usize = 11;
    /// frames the lower MAC sends again that are still marked as trial
    /// frames: nothing has been fed back for them
    pub const RETRIED_TRIAL: usize = 12;
    /// A-MPDUs fed back without their first frame
    pub const NO_FIRST: usize = 13;
    pub const COUNT: usize = 14;
}

unsafe fn saw(s: *mut Slot, what: usize) {
    (*s).seen[what] = (*s).seen[what].wrapping_add(1);
}

static mut SLOT: [Slot; SLOTS] = [const { Slot::new() }; SLOTS];

unsafe fn slot(i: usize) -> *mut Slot {
    (&raw mut SLOT).cast::<Slot>().add(i)
}

/// The slot of a station, or null.
unsafe fn slot_of(sta_idx: usize) -> *mut Slot {
    let mut i = 0;
    while i < SLOTS {
        let s = slot(i);
        if (*s).used && (*s).sta as usize == sta_idx {
            return s;
        }
        i += 1;
    }
    core::ptr::null_mut()
}

unsafe fn entry(sta_idx: usize) -> *mut u8 {
    (vendor::STA_INFO_TAB + sta_idx * vendor::STA_INFO_SIZE) as *mut u8
}

unsafe fn vif_of(sta: *mut u8) -> *mut u8 {
    (vendor::VIF_INFO_TAB + rd8(sta, sta_info::VIF_IDX) as usize * vendor::VIF_INFO_SIZE) as *mut u8
}

unsafe fn mark(sta: *mut u8, stale: u32) {
    wr8(sta, sta_info::POLICY_STALE, rd8(sta, sta_info::POLICY_STALE) | stale as u8);
}

/// Can one more station have a rate control?
pub unsafe fn room() -> bool {
    let mut i = 0;
    while i < SLOTS {
        if !(*slot(i)).used {
            return true;
        }
        i += 1;
    }
    false
}

/// The station is going: its slot is free again.
pub unsafe fn release(sta_idx: u32) {
    let s = slot_of(sta_idx as usize);
    if !s.is_null() {
        (*s).used = false;
    }
}

/// No station has a rate control any more (a reset of the firmware's
/// state).
pub unsafe fn reset() {
    let mut i = 0;
    while i < SLOTS {
        (*slot(i)).used = false;
        i += 1;
    }
}

// ---- what a station can do -----------------------------------------------------

/// The highest spatial stream (0-based) an MCS map of VHT or HE has: two
/// bits a stream, 3 = none.
fn map_streams(map: u32) -> u32 {
    let mut s = 7;
    while s != 0 {
        if (map >> (2 * s)) & 3 != 3 {
            return s;
        }
        s -= 1;
    }
    0
}

/// The same of an HT MCS set (`mcs` points at its first byte): one byte a
/// stream.
unsafe fn ht_streams(mcs: *mut u8) -> u32 {
    let mut s = 3;
    while s != 0 {
        if rd8(mcs, s as usize) != 0 {
            return s;
        }
        s -= 1;
    }
    0
}

fn min(a: u32, b: u32) -> u32 {
    if a < b {
        a
    } else {
        b
    }
}

/// The legacy rates of a rate set (a length, then rates in units of 500
/// kbit/s, bit 7 marking a basic one) as a bitmap: bit 0-3 the CCK rates 1,
/// 2, 5.5, 11, bit 4-11 the OFDM rates 6 to 54.
unsafe fn legacy_rates(set: *mut u8) -> u16 {
    let n = rd8(set, 0) as usize;
    let mut bits = 0;
    let mut i = 0;
    while i < n && i < 12 {
        let bit = match rd8(set, 1 + i) & 0x7f {
            2 => 0,
            4 => 1,
            11 => 2,
            22 => 3,
            12 => 4,
            18 => 5,
            24 => 6,
            36 => 7,
            48 => 8,
            72 => 9,
            96 => 10,
            108 => 11,
            _ => 16,
        };
        if bit < 12 {
            bits |= 1 << bit;
        }
        i += 1;
    }
    bits
}

/// Streams and the highest MCS of each from the two ends' MCS maps (the
/// peer's for receiving, ours for sending): two bits a stream, 0 to 2 for
/// the three sets of MCS a format has (`top`), 3 for none.
fn from_maps(caps: &mut Caps, theirs: u32, ours: u32, top: [u8; 3]) {
    let streams = min(min(map_streams(theirs), map_streams(ours)), 3);
    caps.streams = streams as u8 + 1;
    let mut s = 0;
    while s <= streams {
        let (a, b) = ((theirs >> (2 * s)) & 3, (ours >> (2 * s)) & 3);
        caps.mcs_max[s as usize] = if a == 3 || b == 3 { 0xff } else { top[min(a, b) as usize] };
        s += 1;
    }
}

/// What both ends can do, from the station's entry (its capabilities as
/// the host gave them, the width in use) and our configuration. As the
/// vendor's rc_init took it; the HE guard interval is ours to choose and is
/// the shortest (the vendor's samples had all three).
unsafe fn caps_of(sta: *mut u8) -> Caps {
    let env = vendor::ME_ENV as *mut u8;
    let flags = rd32(sta, sta_info::FLAGS);
    let mut caps = Caps {
        format: Format::Legacy,
        streams: 1,
        mcs_max: [0xff; 4],
        width: 0,
        short_gi: false,
        he_gi: 0,
        legacy: legacy_rates(sta.add(sta_info::RATES)),
        long_preamble: flags & sta_info::F_SHORT_PREAMBLE == 0,
        quieter: rd8(vendor::CFG_TXPWR as *mut u8, 0) != 0,
    };
    if flags & sta_info::F_HT == 0 {
        return caps;
    }
    // beside HT or better only the CCK rates stay
    caps.legacy &= 0x000f;
    caps.width = (rd8(sta, sta_info::BW_CUR) & 3) as u8;
    if flags & sta_info::F_HE != 0 {
        caps.format = Format::He;
        let theirs = rd16(sta, sta_info::HE_CAP + 0x12) as u32;
        from_maps(&mut caps, theirs, rd16(env, me_env::HE_CAP + 0x14) as u32, [7, 9, 11]);
    } else if flags & sta_info::F_VHT != 0 {
        caps.format = Format::Vht;
        let theirs = rd16(sta, sta_info::VHT_CAP + 4) as u32;
        from_maps(&mut caps, theirs, rd16(env, me_env::VHT_CAP + 8) as u32, [7, 8, 9]);
    } else {
        caps.format = Format::Ht;
        // the MCS set follows three bytes of an HT capability
        let streams = min(ht_streams(sta.add(sta_info::HT_CAP + 3)), ht_streams(env.add(me_env::HT_CAP + 3)));
        caps.streams = streams as u8 + 1;
        let mut s = 0;
        while s <= streams {
            caps.mcs_max[s as usize] = 7;
            s += 1;
        }
    }
    // the short guard interval of HT and VHT: both ends, at this width
    let ht = rd16(sta, sta_info::HT_CAP) & rd16(env, me_env::HT_CAP);
    let vht = rd32(sta, sta_info::VHT_CAP) & rd32(env, me_env::VHT_CAP);
    caps.short_gi = match caps.width {
        0 => ht & 0x20 != 0,
        1 => ht & 0x40 != 0,
        2 => vht & 0x20 != 0,
        _ => vht & 0x40 != 0,
    };
    caps
}

/// The candidates of a station from what it can do now, capped at
/// `streams` (0-based). A station nothing is known of gets the band's
/// lowest rate.
unsafe fn candidates(s: *mut Slot, sta: *mut u8, streams: u32) {
    let mut caps = caps_of(sta);
    if caps.streams as u32 > streams + 1 {
        caps.streams = streams as u8 + 1;
    }
    (*s).rc.init(&caps);
    if (*s).rc.count() == 0 {
        let band = (rd32(vif_of(sta), vif_info::CHAN_CTXT) as *mut u8).add(vendor::CHAN_CTXT_BAND);
        caps.format = Format::Legacy;
        caps.legacy = if band.read() == 0 { 0x001 } else { 0x010 };
        (*s).rc.init(&caps);
    }
    (*s).trial = 0;
    (*s).close = 0;
    (*s).updated = reg_rd(vendor::REG_TIME);
}

// ---- a new station -------------------------------------------------------------

/// The part of a policy table that does not change with the rates. As the
/// vendor's rc_init wrote it, but for the last word, which it left as the RAM
/// came up.
unsafe fn table_init(sta: *mut u8) {
    let table = rd32(sta, sta_info::POLICY) as *mut u8;
    let env = vendor::ME_ENV as *mut u8;
    let flags = rd32(sta, sta_info::FLAGS);
    let phy = reg_rd(vendor::REG_PHY_VERSION);
    let chains = ((phy >> 4) & 0xf).wrapping_sub(1) & 0xff;
    let streams = ((phy >> 8) & 0xf).wrapping_sub(1) & 0xff;

    let mut phy1 = chains << 14;
    // LDPC when the PHY sends it and both ends say so (an HE peer on more
    // than 20 MHz has to take it)
    let ldpc = if flags & sta_info::F_HT == 0 {
        false
    } else if flags & sta_info::F_HE != 0 {
        rd8(env, me_env::HE_CAP + 7) & 0x20 != 0
            && (rd8(sta, sta_info::BW_CUR) != 0 || rd8(sta, sta_info::HE_CAP + 7) & 0x20 != 0)
    } else if flags & sta_info::F_VHT != 0 {
        rd32(env, me_env::VHT_CAP) & rd32(sta, sta_info::VHT_CAP) & 0x10 != 0
    } else {
        rd16(env, me_env::HT_CAP) & rd16(sta, sta_info::HT_CAP) & 1 != 0
    };
    if ldpc && phy & (1 << 26) != 0 {
        phy1 |= policy::PHY1_LDPC;
    }

    // the antennas, a bit each
    let mut phy2 = ((1u32 << ((chains + 1) & 0xff)) - 1) & 0xff;
    let mut last = 0;
    if flags & sta_info::F_HT != 0 && flags & sta_info::F_HE != 0 {
        let vif = vif_of(sta);
        let kind = rd8(vif, vif_info::TYPE);
        let colour = rd32(vif, vif_info::BSS_COLOUR);
        if kind == 0 && colour & 0x1_0000 == 0 {
            last = policy::F_HE_STA;
        }
        if colour & 0x8000_0000 == 0 {
            phy2 |= ((colour & 0x3fff_ffff) >> 24) << 20;
        }
        phy2 |= if kind == 2 { policy::PHY2_HE_AP } else { policy::PHY2_HE };
    }
    if streams != 0 {
        phy2 |= policy::PHY2_STREAMS;
    }

    wr32(table, policy::PATTERN, policy::PATTERN_VALUE);
    wr32(table, policy::PHY1, phy1);
    wr32(table, policy::PHY2, phy2);
    wr32(table, policy::MAC1, mac1(sta));
    wr32(table, policy::MAC2, policy::MAC2_VALUE);
    let mut i = 0;
    while i < 4 {
        // no protection yet, no HE bits; the powers stay until `update`
        wr32(table, policy::RATE + 4 * i, 0);
        wr32(table, policy::POWER + 4 * i, rd32(table, policy::POWER + 4 * i) & 0xffff);
        i += 1;
    }
    wr32(table, policy::MAC_INFO, policy::MAC_INFO_VALUE);
    wr32(table, policy::PHY_INFO, rd32(sta, sta_info::PAID_GID));
    wr32(table, policy::FLAGS, last);
}

/// A rate control for a new station, and its policy table. The caller has
/// made sure of `room`.
pub unsafe fn init(sta: *mut u8) {
    let idx = rd8(sta, sta_info::STA_IDX) as usize;
    // an entry that is used again without having been given up
    release(idx as u32);
    let mut i = 0;
    while i < SLOTS && (*slot(i)).used {
        i += 1;
    }
    if i == SLOTS {
        return;
    }
    let s = slot(i);
    (*s).used = true;
    (*s).sta = idx as u8;
    (*s).seen = [0; seen::COUNT];
    candidates(s, sta, 3);

    // what the lower MAC reads of the vendor's state: nothing yet
    let block = (vendor::RC_BLOCKS + idx * vendor::RC_BLOCK_SIZE) as *mut u8;
    let mut i = 0;
    while i < vendor::RC_BLOCK_SIZE {
        wr8(block, i, 0);
        i += 1;
    }
    wr32(sta, sta_info::RC_STATE, block as u32);
    table_init(sta);
    mark(sta, STALE_RATES | STALE_POWERS);
    update(sta);
    let chain = (*s).rc.chain();
    crate::log::event("rate_init", &[idx as u32, (*s).rc.count() as u32, chain[0] as u32, chain[3] as u32]);
}

/// Caps the width (0xff: as wide as it goes) and the spatial streams
/// (0-based) used for a station, to what both ends and the BSS can do: the
/// candidates are made anew. In place of the vendor's
/// me_sta_bw_nss_max_upd.
pub unsafe fn cap(sta_idx: u32, width: u32, streams: u32) {
    let sta = entry(sta_idx as usize);
    let vif = vif_of(sta);
    // 4 is 80+80 MHz: as 160 here
    let no_80p80 = |w: u32| if w == 4 { 3 } else { w };
    let theirs = no_80p80(rd8(sta, sta_info::BW_MAX) as u32);
    let bss = no_80p80(rd8(vif, vif_info::BSS_INFO + vendor::BSS_CHAN_TYPE) as u32);
    wr8(sta, sta_info::BW_CUR, min(min(width, theirs), bss) as u8);
    let s = slot_of(sta_idx as usize);
    if !s.is_null() {
        candidates(s, sta, streams);
        mark(sta, STALE_RATES | STALE_POWERS | STALE_WIDTH);
    }
}

/// The host pins a station's frames to one rate (a rate word's low 14
/// bits, and bit 14 for the quieter copy), or with 0xffff_ffff lets go
/// again. False: no such station, or it has no such rate.
pub unsafe fn fix(sta_idx: u32, word: u32) -> bool {
    let s = slot_of(sta_idx as usize);
    if s.is_null() {
        return false;
    }
    let ok = (*s).rc.fix(if word == 0xffff_ffff { None } else { Some(word as u16 & (rate::RATE as u16 | QUIET)) });
    if ok {
        mark(entry(sta_idx as usize), STALE_RATES | STALE_POWERS);
    }
    ok
}

// ---- every frame ---------------------------------------------------------------

/// May the station's frames go out in A-MPDUs? Not with a legacy rate
/// among the chain's first three.
pub unsafe fn aggregate(sta_idx: usize) -> bool {
    let s = slot_of(sta_idx);
    !s.is_null() && (*s).rc.chain_modern()
}

/// A data-path frame is about to go to the lower MAC: the period's end if
/// it is time (or the chain's first rate has stopped working), and whether
/// a trial begins with this frame. In place of the vendor's rc_check.
///
/// A trial frame that may be aggregated begins a new A-MPDU, and the lower
/// MAC sends the whole A-MPDU with the trial frame's table: the frames that
/// follow it go at the trial's rate too, as many as an A-MPDU holds. So
/// that a trial stays `TRIAL_FRAMES` long, the frame after them is made the
/// first of a new A-MPDU again.
pub unsafe fn frame(desc: *mut u8, sta: *mut u8) {
    // the chain's step the frame starts at, and a period number: we have
    // neither (the lower MAC only passes the byte on)
    wr8(desc, txdesc::RC_CONTROL, 0);
    let s = slot_of(rd8(sta, sta_info::STA_IDX) as usize);
    if s.is_null() {
        return;
    }
    let mut umac = rd32(desc, txdesc::UMAC_FLAGS);
    let flags = rd16(desc, txdesc::FLAGS);
    if flags & txdesc::FLAG_RETRY != 0 && flags & txdesc::FLAG_TRIAL != 0 {
        saw(s, seen::RETRIED_TRIAL);
    }
    let now = reg_rd(vendor::REG_TIME);
    if now.wrapping_sub((*s).updated) > PERIOD || (*s).rc.failing() {
        (*s).updated = now;
        if (*s).rc.update() {
            mark(sta, STALE_RATES | STALE_POWERS);
            if !(*s).rc.chain_modern() {
                umac &= !txdesc::UMAC_AMPDU;
            }
        }
    }
    if (*s).close != 0 {
        (*s).close -= 1;
        if (*s).close == 0 && umac & txdesc::UMAC_AMPDU != 0 {
            umac |= txdesc::UMAC_FIRST;
        }
    }
    if let Some(word) = (*s).rc.next_frame() {
        (*s).trial = word;
        wr16(desc, txdesc::FLAGS, rd16(desc, txdesc::FLAGS) | txdesc::FLAG_TRIAL);
        saw(s, seen::TRIALS);
        if umac & txdesc::UMAC_AMPDU != 0 {
            umac |= txdesc::UMAC_FIRST;
            (*s).close = TRIAL_FRAMES;
            saw(s, seen::TRIALS_AMPDU);
        }
        mark(sta, STALE_TRIAL);
    }
    wr32(desc, txdesc::UMAC_FLAGS, umac);
}

/// The slot a frame's fate is counted in, or null, and whether the frame
/// was a trial frame: a data-path frame that went out with its station's
/// table. A frame that comes back is no trial any more.
unsafe fn counted(desc: *mut u8) -> (*mut Slot, bool) {
    let idx = rd8(desc, txdesc::STAID) as usize;
    if idx >= vendor::STA_MAX {
        return (core::ptr::null_mut(), false);
    }
    let flags = rd16(desc, txdesc::FLAGS);
    wr16(desc, txdesc::FLAGS, flags & !txdesc::FLAG_TRIAL);
    let s = slot_of(idx);
    if flags & txdesc::FLAG_MGMT != 0 || rd32(desc, txdesc::BUF_CONTROL) != rd32(entry(idx), sta_info::POLICY) {
        if !s.is_null() {
            saw(s, seen::NOT_COUNTED);
        }
        return (core::ptr::null_mut(), false);
    }
    (s, flags & txdesc::FLAG_TRIAL != 0)
}

/// The lower MAC is done with a frame it sent by itself. The tries went to
/// the steps of the table the frame carried (for a trial: the trial rate
/// first), as many to each as it allows.
pub unsafe extern "C" fn sent(desc: *mut u8) {
    let hw = rd32(desc, txdesc::HW_DESC) as *mut u8;
    let status = rd32(hw, txdesc::cfm::STATUS);
    // neither acknowledged nor given up: not sent
    if status & (txdesc::cfm::ST_SUCCESS | txdesc::cfm::ST_RETRY_LIMIT) == 0 {
        let s = slot_of(rd8(desc, txdesc::STAID) as usize);
        if !s.is_null() {
            saw(s, seen::NOT_SENT);
        }
        return;
    }
    let (s, trial) = counted(desc);
    if s.is_null() {
        return;
    }
    let buffer = rd32(desc, txdesc::BUFFER) as *mut u8;
    if buffer.is_null() {
        return;
    }
    saw(s, seen::FRAMES);
    if trial {
        saw(s, seen::FRAMES_TRIAL);
    }
    if status & txdesc::cfm::ST_RETRY_LIMIT != 0 {
        saw(s, seen::FRAMES_FAILED);
    }
    let table = buffer.add(txdesc::BUF_POLICY);
    let mut steps = [Step { word: 0, tries: 0 }; 4];
    let mut i = 0;
    while i < 4 {
        let w = rd32(table, policy::RATE + 4 * i);
        let word = candidate(s, entry((*s).sta as usize), w, rd32(table, policy::POWER + 4 * i));
        steps[i] = Step { word, tries: (w >> rate::TRIES_SHIFT) as u8 };
        i += 1;
    }
    let tries = ((status >> txdesc::cfm::ST_RETRIES_SHIFT) & 0xff) + 1;
    (*s).rc.sent(&steps, tries, status & txdesc::cfm::ST_RETRY_LIMIT == 0);
}

/// The lower MAC is done with an A-MPDU: `desc` is its first frame, `agg`
/// its descriptor, which has the table it went out with; all its frames
/// went at the first step's rate.
pub unsafe extern "C" fn sent_ampdu(desc: *mut u8, frames: u32, acknowledged: u32, agg: *mut u8) {
    if agg.is_null() {
        return;
    }
    // Whose it is and at which rate it went is in the A-MPDU's descriptor.
    // The first frame is not to be relied on: the lower MAC's confirm
    // function notes it in a local variable as it passes it, and has
    // forgotten it when it is entered again before the A-MPDU's last frame
    // (it then hands over a null pointer, and counts of the frames of its
    // last pass only).
    let mut trial = false;
    if !desc.is_null() {
        let flags = rd16(desc, txdesc::FLAGS);
        trial = flags & txdesc::FLAG_TRIAL != 0;
        wr16(desc, txdesc::FLAGS, flags & !txdesc::FLAG_TRIAL);
    }
    let s = slot_of(rd8(agg, txdesc::AGG_STA) as usize);
    if s.is_null() {
        return;
    }
    if desc.is_null() {
        saw(s, seen::NO_FIRST);
    }
    let table = agg.add(txdesc::AGG_POLICY);
    let word = candidate(s, entry((*s).sta as usize), rd32(table, policy::RATE), rd32(table, policy::POWER));
    saw(s, seen::AMPDUS);
    if acknowledged == 0 {
        saw(s, seen::AMPDUS_LOST);
    }
    if trial {
        saw(s, seen::AMPDUS_TRIAL);
        if acknowledged == 0 {
            saw(s, seen::AMPDUS_TRIAL_LOST);
        }
    }
    if !(*s).rc.has(word) {
        saw(s, seen::NO_CANDIDATE);
    }
    (*s).rc.sent_ampdu(word, frames, acknowledged);
}

// ---- the table -----------------------------------------------------------------

/// A power word's HE part: the guard interval and LTF type in bits 16-17
/// (2 for a rate whose guard interval field is 2, else 1); bit 18, the HE
/// option, stays clear.
fn he_power(power: u32, rate_word: u32) -> u32 {
    let gi = if rate_word & 0x600 == 0x400 { 0x2_0000 } else { 0x1_0000 };
    power & 0xfff8_ffff | gi
}

/// The key RAM's entries for a station's frames: its own, for the address, and
/// for the encryption if it has a key the MAC is to use.
unsafe fn mac1(sta: *mut u8) -> u32 {
    let idx = rd8(sta, sta_info::STA_IDX) as u32;
    let entry = (idx + 0x10) & 0xff;
    entry << 10 | if crate::stamgmt::has_key(idx as usize) { entry } else { 0 }
}

/// The station has got a key, or lost it: into its table, from which every
/// copy is made that a frame or an A-MPDU goes out with. (That is the vendor's
/// way, too.) A frame that is not marked as protected is not
/// encrypted for it.
pub unsafe fn key_changed(sta: *mut u8) {
    let table = rd32(sta, sta_info::POLICY) as *mut u8;
    if !table.is_null() {
        wr32(table, policy::MAC1, mac1(sta));
    }
}

/// The level of a candidate for this station, a signed byte: the tables', or
/// for a quieter copy less.
unsafe fn level(sta: *mut u8, word: u16) -> u8 {
    let band = (rd32(vif_of(sta), vif_info::CHAN_CTXT) as *mut u8).add(vendor::CHAN_CTXT_BAND);
    let l = phy::tx_level(rate::format(word as u32), word as u32 & 0x7f, band) as i32;
    (if word & QUIET != 0 { l - rate::QUIETER } else { l }) as u8
}

/// The power of a candidate, twice in a word's low half.
unsafe fn power_of(sta: *mut u8, word: u16) -> u32 {
    let p = level(sta, word) as u32;
    p | p << 8
}

/// Which candidate a step of a frame's table was: its rate, and by its power
/// whether the quieter copy.
unsafe fn candidate(s: *mut Slot, sta: *mut u8, rate_word: u32, power: u32) -> u16 {
    let word = (rate_word & rate::RATE) as u16;
    let quiet = word | QUIET;
    if (*s).rc.has(quiet) && power as u8 == level(sta, quiet) {
        quiet
    } else {
        word
    }
}

/// The flags a trial rate has in the table's last word: STBC only when the
/// trial has the chain's number of streams, and the copy of "all steps are
/// HT or better".
unsafe fn trial_flags(table: *mut u8, trial: u32, stbc: bool, stbc_streams: u32, all_modern: bool) {
    let mut w = rd32(table, policy::FLAGS);
    if rate::modern(trial) {
        let streams = if rate::format(trial) & 7 == 4 { rate::streams_vht(trial) } else { rate::streams_ht(trial) };
        if stbc && streams == stbc_streams {
            w |= policy::F_TRIAL_STBC;
        } else {
            w &= !policy::F_TRIAL_STBC;
        }
        if all_modern {
            wr32(table, policy::FLAGS, w | policy::F_TRIAL_MODERN);
            return;
        }
    }
    wr32(table, policy::FLAGS, w & !policy::F_TRIAL_MODERN);
}

/// Brings the station's policy table up to date with what its entry says is
/// stale, and returns it. Called before every data-path frame. In place of
/// the vendor's me_update_buffer_control.
pub unsafe fn update(sta: *mut u8) -> *mut u8 {
    let table = rd32(sta, sta_info::POLICY) as *mut u8;
    let mut stale = rd8(sta, sta_info::POLICY_STALE) as u32;
    let s = slot_of(rd8(sta, sta_info::STA_IDX) as usize);
    if stale == 0 || s.is_null() {
        return table;
    }
    let mut phy1 = rd32(table, policy::PHY1);
    let mut phy2 = rd32(table, policy::PHY2);
    let mut rates = [0u32; 4];
    let mut powers = [0u32; 4];
    let mut i = 0;
    while i < 4 {
        rates[i] = rd32(table, policy::RATE + 4 * i);
        powers[i] = rd32(table, policy::POWER + 4 * i);
        i += 1;
    }

    let all_modern;
    let chain = (*s).rc.chain();
    if stale & STALE_RATES == 0 {
        all_modern = rd32(table, policy::FLAGS) & policy::F_ALL_MODERN != 0;
    } else {
        let mut modern = true;
        // STBC: when the first step has fewer streams than we can send
        // STBC for, and the other steps have as many as the first
        let stbc_max = rd8(sta, sta_info::STBC_NSS) as u32;
        let mut stbc = false;
        let mut stbc_streams = 0;
        let cfg = vendor::CFG_TRIES as *mut u8;
        i = 0;
        while i < 4 {
            // the configuration block may set the tries of the first three
            let tries = if rd8(cfg, 3) == 0 || i == 3 { 2 } else { rd8(cfg, i) as u32 };
            let word = chain[i] as u32 & rate::RATE;
            if !rate::modern(word) {
                modern = false;
            } else {
                let streams = match rate::format(word) {
                    4 => rate::streams_vht(word),
                    5.. => {
                        powers[i] = he_power(powers[i], word);
                        rate::streams_vht(word)
                    }
                    _ => rate::streams_ht(word),
                };
                if i == 0 {
                    if streams < stbc_max {
                        stbc = true;
                        stbc_streams = streams;
                    }
                } else if stbc {
                    stbc = streams == stbc_streams;
                }
            }
            rates[i] = rates[i] & rate::KEPT | word | tries << rate::TRIES_SHIFT;
            i += 1;
        }
        phy1 &= !policy::PHY1_STBC;
        if stbc {
            phy1 |= (stbc_streams + 1) << 7;
        }
        let flags = rd32(table, policy::FLAGS);
        wr32(table, policy::FLAGS, if modern { flags | policy::F_ALL_MODERN } else { flags & !policy::F_ALL_MODERN });
        stale |= STALE_PROTECTION;
        wr8(sta, sta_info::POLICY_STALE, stale as u8);
        all_modern = modern;
    }

    if stale & STALE_TRIAL != 0 {
        // The trial rate, where the lower MAC reads it: as step 0's word
        // with the trial's rate in it and two tries, and its power.
        let block = rd32(sta, sta_info::RC_STATE) as *mut u8;
        let step0 = rd32(table, policy::RATE);
        let mut power = rd32(table, policy::POWER);
        let word = (*s).trial as u32 & rate::RATE;
        if rd8(vendor::CFG_TXPWR as *mut u8, 0) != 0 {
            power = power & 0xffff_0000 | power_of(sta, (*s).trial);
        }
        let trial = step0 & rate::KEPT | word | 2 << rate::TRIES_SHIFT;
        wr32(block, rc_block::TRIAL_POWER, power);
        wr8(block, rc_block::TRIAL_HE_OPTION, 0);
        wr32(block, rc_block::TRIAL_RATE, trial);
        trial_flags(
            table,
            trial,
            phy1 & policy::PHY1_STBC != 0,
            (((phy1 & 0x1ff) >> 7).wrapping_sub(1)) & 0xff,
            all_modern,
        );
        stale = rd8(sta, sta_info::POLICY_STALE) as u32;
    }

    if stale & STALE_PROTECTION != 0 {
        // not for the lowest legacy rates
        let protection = rd32(sta, sta_info::PROTECTION);
        i = 0;
        while i < 4 {
            let r = rates[i];
            if rate::format(r) != 0 || r & 0x7c != 0 {
                rates[i] = r & !rate::PROTECTION | protection | rate::width(r) << 24;
            }
            i += 1;
        }
    }

    if stale & STALE_POWERS != 0 {
        i = 0;
        while i < 4 {
            powers[i] &= 0xffff_0000;
            if rd8(vendor::CFG_TXPWR as *mut u8, 0) != 0 {
                powers[i] |= power_of(sta, chain[i]);
            }
            i += 1;
        }
        stale = rd8(sta, sta_info::POLICY_STALE) as u32;
    }

    if stale & STALE_COLOUR != 0 {
        let colour = rd32(vif_of(sta), vif_info::BSS_COLOUR);
        phy2 &= !policy::PHY2_COLOUR;
        if colour & 0x8000_0000 == 0 {
            phy2 |= ((colour & 0x3fff_ffff) >> 24) << 20;
        }
    }

    // the lower MAC copies the table into frames from an interrupt
    vendor_critical(|| {
        wr32(table, policy::PHY1, phy1);
        wr32(table, policy::PHY2, phy2);
        let mut i = 0;
        while i < 4 {
            wr32(table, policy::RATE + 4 * i, rates[i]);
            wr32(table, policy::POWER + 4 * i, powers[i]);
            i += 1;
        }
    });
    wr8(sta, sta_info::POLICY_STALE, 0);
    table
}
