// SPDX-License-Identifier: MIT
//! The lower MAC's stations: `mm_sta_add` (the table entry, the vendor's
//! `sta_mgmt_register`, and the station's entry in the MAC's key RAM,
//! `mm_sec_machwaddr_wr`) and `mm_sta_del` (the frames held for it
//! flushed, its key RAM entry cleared, `sta_mgmt_unregister`). `sta.rs` adds
//! stations (`AICFW_STA_ADD`), MM_STA_DEL removes them (`mm`).
//!
//! The key RAM entry 16 + n of station n holds its address and no key: the
//! MAC needs it to answer the station's A-MPDUs with a BlockAck; the keys
//! are the host's (software GCMP).
//!
//! A station interface has one, its access point; an access point's interface
//! (`docs/ap-mode.md`) one for each client.
//!
//! Unlike the vendor's: a station on an interface that is neither, or not
//! registered, and one for the transmitting
//! BSSID of a multiple-BSSID set (the vendor's "shadow" entry: `sta.rs`
//! leaves those bytes 0), are refused; the key RAM's busy bits are polled a
//! bounded time (the vendor's waited for ever), a time-out counted and
//! logged. Counted: `tools/exp-smac.sh mm`, fourth line.

use crate::mem::{rd16, rd32, rd8, reg_rd, reg_wr, vendor_critical, wr16, wr32, wr8};
use crate::vendor::{self, hostif, mm_sta_add_req as req, sta_info, vif_info};
use crate::{cca, kernel, log, rate, rxring, txframe, txreset};

/// The free station entries (a `co_list`).
const FREE: usize = 0x0018_fae8;
/// `mm_sta_add_req` beyond `vendor::mm_sta_add_req`: the capability flags,
/// the multiple-BSSID index and its maximum.
const REQ_FLAGS: usize = 0x00;
const REQ_BSSID_INDEX: usize = 0x1d;
const REQ_MAX_BSSID_IND: usize = 0x1e;
/// A station entry beyond `vendor::sta_info`: the A-MPDU maxima (HE, VHT:
/// u32; HT: u16), the beacon interval (µs), the MPDU spacing, the address,
/// the port state, the key pointer (and the station's own key info), per
/// TID (12 bytes apart) two times and the Block Ack indices, the last
/// sequence numbers [I], a word of flags [I], held frames ("postponed"),
/// the last RX times [I], two bytes `txcfm` counts EAPOL in.
const S_AMPDU_HE: usize = 0x0c;
const S_AMPDU_VHT: usize = 0x10;
const S_AMPDU_HT: usize = 0x14;
const S_BCN_INT: usize = 0x08;
const S_SPACING: usize = 0x1c;
const S_MAC: usize = 0x26;
const S_PORT: usize = 0x34;
const S_KEY_PTR: usize = 0xbc;
const S_OWN_KEY: usize = 0xb8;
const S_TID_TIME_A: usize = 0x1bc;
const S_TID_TIME_B: usize = 0x1c0;
const S_BA_RX_IDX: usize = 0x1c4;
const S_BA_TX_IDX: usize = 0x1c5;
const S_LAST_SN: usize = 0x228;
const S_POSTPONED: usize = 0x23c;
const S_244: usize = 0x244;
const S_HELD: usize = hostif::STA_HELD;
const S_HELD_AGAIN: usize = 0x270;
const S_RX_TIME_A: usize = 0x298;
const S_29C: usize = 0x29c;
const S_EAPOL_COUNT: usize = 0x29d;
const S_EAPOL_LEN: usize = 0x29e;
const S_RX_TIME_B: usize = 0x2bc;
const NO_BA: u8 = 0x21;
const NO_VIF: u8 = 0xff;
/// `vif_info::TYPE`.
const VIF_STATION: u8 = 0;
const VIF_AP: u8 = 2;
const BCN_INT_DEFAULT: u32 = 102_400;
const SPACING_MIN: u8 = 16;
/// The policy tables, 0x40 bytes a station: the four group entries', then
/// the peers'.
const GROUP_POLICY_TAB: usize = 0x0017_4044;
const POLICY_TAB: usize = 0x0017_4144;
/// An interface's station list, its flags (bit 3: keys per station; bit 4:
/// management frame protection), its default key info.
const V_STA_LIST: usize = 0xf0;
const V_FLAGS: usize = 0x4b8;
const V_KEY_INFO: usize = 0x4b0;
const V_BSSID_INDEX: usize = 0x76;
const V_MAX_BSSID_IND: usize = 0x77;
/// The TX scheduler's "stations changed" event.
const EVT_TX_STA: u32 = 0x200;
/// Configuration: the EDCA switch is on; the A-MPDU short limit (and no
/// PHY gain reset with it); the PHY gain offset's default.

/// The key RAM: key words 0-3, the address, control (bit 30 write, 29 search,
/// both busy while set; 28 not found; 16-23 the entry; 4-7 the interface; 1
/// "the interface's default keys").
const REG_KEY: [usize; 4] = [0x4032_00ac, 0x4032_00b0, 0x4032_00b4, 0x4032_00b8];
const REG_KEY_ADDR_LOW: usize = 0x4032_00bc;
const REG_KEY_ADDR_HIGH: usize = 0x4032_00c0;
const REG_KEY_CTRL: usize = 0x4032_00c4;
const KEY_WRITE: u32 = 1 << 30;
const KEY_SEARCH: u32 = 1 << 29;
const KEY_NOT_FOUND: u32 = 1 << 28;
const KEY_DEFAULT_KEYS: u32 = 2;
/// The cipher (bits 8-10): CCMP-128.
const KEY_CCMP: u32 = 3 << 8;
const KEY_STA_FIRST: u32 = 16;
/// The interfaces' group keys are in the entries before that, four each.
const GROUP_KEYS: usize = 4;
/// How many reads of the control register a write or search may take.
const KEY_POLL_MAX: u32 = 100_000;

#[repr(C)]
struct Seen {
    added: u32,
    removed: u32,
    refused: u32,
    /// The station's address was at another key RAM entry, cleared there.
    moved_keys: u32,
    key_timeouts: u32,
}

#[used]
static mut SEEN: Seen = Seen { added: 0, removed: 0, refused: 0, moved_keys: 0, key_timeouts: 0 };

macro_rules! count {
    ($field:ident) => {
        let s = &raw mut SEEN;
        (*s).$field = (*s).$field.wrapping_add(1);
    };
}

unsafe fn entry(idx: usize) -> *mut u8 {
    (vendor::STA_INFO_TAB + idx * vendor::STA_INFO_SIZE) as *mut u8
}

unsafe fn vif_entry(idx: usize) -> *mut u8 {
    (vendor::VIF_INFO_TAB + idx * vendor::VIF_INFO_SIZE) as *mut u8
}

#[inline(always)]
unsafe fn now() -> u32 {
    reg_rd(vendor::REG_TIME)
}

/// `sta_mgmt_init` (from `mm::init`): the 32 peer entries free, the four
/// interfaces' group entries (32 + n: interface n, its policy table and
/// default key info).
pub unsafe fn init() {
    vendor::co_list_init(FREE as *mut u8);
    for idx in 0..vendor::STA_MAX {
        let sta = entry(idx);
        reinit(sta);
        vendor::co_list_push_back(FREE as *mut u8, sta);
    }
    for n in 0..vendor::VIF_MAX {
        let sta = entry(vendor::STA_MAX + n);
        reinit(sta);
        wr16(sta, sta_info::AID, 0);
        wr8(sta, sta_info::VIF_IDX, n as u8);
        wr8(sta, sta_info::STA_IDX, (vendor::STA_MAX + n) as u8);
        wr32(sta, sta_info::POLICY, (GROUP_POLICY_TAB + 0x40 * n) as u32);
        wr32(sta, S_KEY_PTR, vif_entry(n).add(V_KEY_INFO) as u32);
        wr8(sta, S_PORT, 0);
    }
}

/// `mm_sta_add`: 0 and the station's index and key RAM entry, or 1.
pub unsafe fn add(r: *const u8, sta_idx: *mut u8, hw_sta_idx: *mut u8) -> u32 {
    let r = r as *mut u8;
    let vif_idx = rd8(r, req::VIF_IDX) as usize;
    let vif = if vif_idx < vendor::VIF_MAX { vif_entry(vif_idx) } else { core::ptr::null_mut() };
    let station = !vif.is_null() && rd8(vif, vif_info::TYPE) == VIF_STATION;
    if vif.is_null() || !(station || rd8(vif, vif_info::TYPE) == VIF_AP) || rd8(r, REQ_BSSID_INDEX) != 0 {
        count!(refused);
        log::event("sta_add_refused", &[vif_idx as u32, rd8(r, REQ_BSSID_INDEX) as u32]);
        return 1;
    }
    let sta = vendor::co_list_pop_front(FREE as *mut u8);
    if sta.is_null() {
        count!(refused);
        log::event("sta_add_no_entry", &[vif_idx as u32]);
        return 1;
    }
    let idx = (sta as usize - vendor::STA_INFO_TAB) / vendor::STA_INFO_SIZE;
    register(r, sta, idx, vif_idx, vif);
    sta_idx.write(idx as u8);
    wr8(sta, S_EAPOL_COUNT, 0);
    wr16(sta, S_EAPOL_LEN, 0);
    hw_sta_idx.write(key_station(sta, idx, vif_idx));
    if station {
        // its access point; an access point's interface has many
        wr8(vif, vif_info::AP_STA_IDX, idx as u8);
        wr8(vif, V_BSSID_INDEX, rd8(r, REQ_BSSID_INDEX));
        wr8(vif, V_MAX_BSSID_IND, rd8(r, REQ_MAX_BSSID_IND));
    }
    count!(added);
    0
}

/// `sta_mgmt_register`: the entry from the request, the defaults, onto the
/// interface's list, valid.
unsafe fn register(r: *mut u8, sta: *mut u8, idx: usize, vif_idx: usize, vif: *mut u8) {
    core::ptr::copy_nonoverlapping(r.add(req::MAC), sta.add(S_MAC), 6);
    wr32(sta, sta_info::FLAGS, rd32(r, REQ_FLAGS));
    wr8(sta, S_SPACING, rd8(r, req::AMPDU_SPACING).max(SPACING_MIN));
    wr16(sta, S_AMPDU_HT, rd16(r, req::AMPDU_MAX_HT));
    wr32(sta, S_AMPDU_VHT, rd32(r, req::AMPDU_MAX_VHT));
    wr32(sta, S_AMPDU_HE, rd32(r, req::AMPDU_MAX_HE));
    wr32(sta, sta_info::PAID_GID, rd32(r, req::PAID_GID));
    wr8(sta, sta_info::VIF_IDX, vif_idx as u8);
    wr8(sta, sta_info::STA_IDX, idx as u8);
    crate::ap::answered(idx, true); // whoever was here before
    log::event("sta_add", &[idx as u32, vif_idx as u32, rd32(sta, sta_info::FLAGS)]);
    wr32(sta, S_BCN_INT, BCN_INT_DEFAULT);
    for i in 0..10 {
        wr16(sta, S_LAST_SN + 2 * i, 0xffff);
    }
    wr8(sta, S_PORT, 0);
    wr32(sta, sta_info::POLICY, (POLICY_TAB + 0x40 * idx) as u32);
    let vflags = rd32(vif, V_FLAGS);
    let key = if vflags & 8 != 0 { sta.add(S_OWN_KEY) } else { vif.add(V_KEY_INFO) };
    wr32(sta, S_KEY_PTR, key as u32);
    let t = now();
    for tid in 0..9 {
        wr32(sta, S_TID_TIME_A + 12 * tid, t.wrapping_sub(1_000_000));
        wr32(sta, S_TID_TIME_B + 12 * tid, t.wrapping_sub(500_000));
    }
    if vflags & 0x10 != 0 {
        wr32(sta, sta_info::FLAGS, rd32(sta, sta_info::FLAGS) | sta_info::F_MFP);
    }
    vendor::co_list_push_back(vif.add(V_STA_LIST), sta);
    wr32(sta, S_244, 0xffff_cc0f);
    vendor_critical(|| wr8(sta, sta_info::VALID, 1));
    wr32(sta, S_RX_TIME_A, now());
    wr32(sta, S_RX_TIME_B, now());
    wr8(sta, S_29C, 0);
    let bytes = hostif::TX_BYTES as *mut u8;
    for tid in 0..9 {
        wr32(bytes, 4 * (9 * idx + tid), 0);
    }
}

/// Poll the key RAM's control register until `busy` clears: false on a
/// time-out.
unsafe fn key_wait(busy: u32) -> bool {
    for _ in 0..KEY_POLL_MAX {
        if reg_rd(REG_KEY_CTRL) & busy == 0 {
            return true;
        }
    }
    count!(key_timeouts);
    log::event("sta_key_timeout", &[busy, reg_rd(REG_KEY_CTRL)]);
    false
}

unsafe fn key_addr(sta: *mut u8) {
    reg_wr(REG_KEY_ADDR_LOW, rd16(sta, S_MAC) as u32 | (rd16(sta, S_MAC + 2) as u32) << 16);
    reg_wr(REG_KEY_ADDR_HIGH, rd16(sta, S_MAC + 4) as u32);
}

/// `mm_sec_machwaddr_wr`: the station's address, no key, into entry 16 + index
/// (cleared first where the address already was); returns the entry.
unsafe fn key_station(sta: *mut u8, idx: usize, vif_idx: usize) -> u8 {
    let entry = KEY_STA_FIRST + idx as u32;
    key_addr(sta);
    for r in REG_KEY {
        reg_wr(r, 0);
    }
    reg_wr(REG_KEY_CTRL, KEY_SEARCH);
    key_wait(KEY_SEARCH);
    let ctrl = reg_rd(REG_KEY_CTRL);
    let found = (ctrl >> 16) & 0xff;
    if ctrl & KEY_NOT_FOUND == 0 && found != entry {
        count!(moved_keys);
        log::event("sta_key_moved", &[found, entry]);
        reg_wr(REG_KEY_ADDR_LOW, 0xffff_ffff);
        reg_wr(REG_KEY_ADDR_HIGH, 0xffff_ffff);
        reg_wr(REG_KEY_CTRL, found << 16 | KEY_WRITE);
        key_wait(KEY_WRITE);
        key_addr(sta);
    }
    reg_wr(REG_KEY_CTRL, entry << 16 | (vif_idx as u32) << 4 | KEY_WRITE | KEY_DEFAULT_KEYS);
    key_wait(KEY_WRITE);
    bit(&raw mut HAS_KEY, idx, false);
    bit(&raw mut ENCRYPTS, idx, false);
    entry as u8
}

// ---- keys for the hardware
//
// The MAC encrypts a frame whose policy table names an entry with a cipher
// (`policy::MAC1`, `rate::key_changed`) and whose header says
// "protected", and decrypts what comes from a station whose entry has one; group
// frames by the interface's entries. CCMP-128 only: the chip has no GCMP. The
// CCMP header is in the frame already, the MIC the MAC's own.
//
// Taking a key away is where it can go wrong, and mac80211 does it at every
// new key:
// - A frame that is still on its way would leave in the clear, or under the
//   next key with the old one's high packet number, after which the peer takes
//   every frame for a replay. So the entry is cleared only when none of the
//   host's frames is left in here; and each says under which generation of keys
//   it was numbered, so that one the host's bus layer still had then is
//   discarded when it comes (`may_go`).
// - A frame that was decrypted under the old key and reaches the host after the
//   new one is there would do the same to the host's count of the peer. So the
//   key is reported gone only when the RX ring has been worked off since, and
//   every decrypted frame carries which generation of keys it was decrypted
//   under (`generation`); the host drops those of another one.
// Both are answered with a number that is not 0, "not yet", and the host asks
// again; when that takes too long, with `force`: what is left is discarded.

/// Stations whose entry has a key, and those whose frames may go out under it,
/// a bit each.
static mut HAS_KEY: u32 = 0;
static mut ENCRYPTS: u32 = 0;
/// The generation of keys, of each station's pairwise one (it outlives the station: the next
/// in its place begins with it) and of the group's. Of a received frame bit 0 is told, which
/// is enough, for what was received before a key went is handed on before the answer that
/// says so. A frame to send has all of it: it may wait on the host for longer than one key
/// lasts. Then: whose entry was cleared, so that the ring is still to be worked off for it;
/// since when, the last.
static mut GENERATION: [u16; vendor::STA_MAX] = [0; vendor::STA_MAX];
static mut GENERATION_GROUP: bool = false;
static mut CLEARED: u32 = 0;
static mut CLEARED_GROUP: bool = false;
static mut CLEARED_AT: u32 = 0;
/// The host's data frames for each station in here, from their arrival to the release of
/// their descriptors.
static mut HELD: [u16; vendor::STA_MAX] = [0; vendor::STA_MAX];
/// Longer than any frame that was being received takes (µs).
const FRAME_AT_MOST: u32 = 6_000;
unsafe fn bit(of: *mut u32, idx: usize, on: bool) {
    if idx < 32 {
        of.write_volatile(if on { of.read_volatile() | 1 << idx } else { of.read_volatile() & !(1 << idx) });
    }
}

/// Has the station's entry a key?
pub unsafe fn has_key(idx: usize) -> bool {
    idx < 32 && (&raw const HAS_KEY).read_volatile() >> idx & 1 != 0
}

/// Does the MAC encrypt this station's frames?
unsafe fn encrypts(idx: usize) -> bool {
    idx < 32 && (&raw const ENCRYPTS).read_volatile() >> idx & 1 != 0
}

/// May a frame go out that the MAC is to encrypt with the station's key, and
/// that has its packet number from this generation of it?
pub unsafe fn may_go(idx: usize, generation: u32) -> bool {
    encrypts(idx) && generation == generation_of(Some(idx))
}

/// The generation of a station's pairwise key, or of the group's (`rxframe`: of the key
/// that a received frame was decrypted under).
pub unsafe fn generation_of(sta: Option<usize>) -> u32 {
    match sta {
        Some(idx) => GENERATION[idx & 31] as u32,
        None => GENERATION_GROUP as u32,
    }
}

/// (15 bits: the host has a value beyond them for "none")
unsafe fn next_generation(idx: usize) {
    GENERATION[idx & 31] = GENERATION[idx & 31].wrapping_add(1) & 0x7fff;
}

/// One of the host's data frames for a station has come (`fromhost`), or its descriptor
/// goes back (`txcfm`).
pub unsafe fn frame_in(sta: usize) {
    if sta < vendor::STA_MAX {
        vendor_critical(|| HELD[sta] = HELD[sta].wrapping_add(1));
    }
}

pub unsafe fn frame_out(sta: usize) {
    if sta < vendor::STA_MAX {
        vendor_critical(|| HELD[sta] = HELD[sta].saturating_sub(1));
    }
}

unsafe fn held(sta: usize) -> u32 {
    (&raw const HELD[sta & 31]).read_volatile() as u32
}

/// The answer "done", with the generation the host is to take from now on.
unsafe fn done(whose: Option<usize>) -> u32 {
    KEY_DONE | generation_of(whose)
}

/// The station's entry, or a group key's, was cleared: is everything handed on that was
/// decrypted under it? Then its next generation begins.
unsafe fn gone(whose: Option<usize>) -> u32 {
    let waits = match whose {
        Some(idx) => CLEARED >> (idx & 31) & 1 != 0,
        None => CLEARED_GROUP,
    };
    if !waits {
        return done(whose);
    }
    if now().wrapping_sub(CLEARED_AT) < FRAME_AT_MOST || !rxring::work_off() {
        return 1;
    }
    match whose {
        Some(idx) => {
            CLEARED &= !(1 << (idx & 31));
            next_generation(idx);
        }
        None => {
            CLEARED_GROUP = false;
            GENERATION_GROUP = !GENERATION_GROUP;
        }
    }
    done(whose)
}

unsafe fn cleared(whose: Option<usize>) {
    match whose {
        Some(idx) => CLEARED |= 1 << (idx & 31),
        None => CLEARED_GROUP = true,
    }
    CLEARED_AT = now();
}

/// `mm_sec_machwkey_wr` for CCMP-128: a key into its entry. The address (the
/// station's, or all ones) is in the registers already.
unsafe fn key_write(entry: u32, vif_idx: u32, key: *const u32) -> bool {
    for (i, r) in REG_KEY.into_iter().enumerate() {
        reg_wr(r, key.add(i).read_unaligned());
    }
    reg_wr(REG_KEY_CTRL, entry << 16 | vif_idx << 4 | KEY_CCMP | KEY_WRITE);
    key_wait(KEY_WRITE)
}

/// A station's key: `KEY_DONE` with the generation, or `NO_KEY` (one that is
/// there has to go first: `key_pairwise_clear`).
#[inline(never)]
pub unsafe extern "C" fn key_pairwise(idx: usize, key: *const u32) -> u32 {
    if idx >= vendor::STA_MAX || rd8(entry(idx), sta_info::VALID) == 0 || has_key(idx) || CLEARED >> idx & 1 != 0 {
        return NO_KEY;
    }
    let sta = entry(idx);
    key_addr(sta);
    if !key_write(KEY_STA_FIRST + idx as u32, rd8(sta, sta_info::VIF_IDX) as u32, key) {
        return NO_KEY;
    }
    bit(&raw mut HAS_KEY, idx, true);
    rate::key_changed(sta);
    bit(&raw mut ENCRYPTS, idx, true);
    done(Some(idx))
}

/// No key for the station any more: `KEY_DONE` with the next generation, or how
/// many frames are in the way yet. `force`: they are not waited for: those the
/// scheduler has are discarded (`tx::push`), and the MAC is reset, which brings
/// back those it has. What is held for a client that sleeps is given up at once: it may
/// sleep for longer than anybody waits, and has a new key by the time it asks.
pub unsafe fn key_pairwise_clear(idx: usize, force: bool) -> u32 {
    if has_key(idx) && rd8(entry(idx), sta_info::VALID) != 0 {
        crate::ap::give_up(entry(idx));
        let frames = held(idx);
        if frames != 0 {
            if force && encrypts(idx) {
                bit(&raw mut ENCRYPTS, idx, false);
                log::event("key_forced", &[idx as u32, frames]);
                crate::machw::recover();
            }
            return frames;
        }
        let sta = entry(idx);
        key_station(sta, idx, rd8(sta, sta_info::VIF_IDX) as usize);
        rate::key_changed(sta);
        cleared(Some(idx));
    }
    gone(Some(idx))
}

/// A group key of an interface, for receiving: as `key_pairwise`.
#[inline(never)]
pub unsafe extern "C" fn key_group(vif_idx: usize, key_idx: usize, key: *const u32) -> u32 {
    if vif_idx >= vendor::VIF_MAX || key_idx >= GROUP_KEYS || CLEARED_GROUP {
        return NO_KEY;
    }
    reg_wr(REG_KEY_ADDR_LOW, 0xffff_ffff);
    reg_wr(REG_KEY_ADDR_HIGH, 0xffff_ffff);
    if key_write((key_idx + GROUP_KEYS * vif_idx) as u32, vif_idx as u32, key) {
        done(None)
    } else {
        NO_KEY
    }
}

/// And away. `first`: this is not the host asking again.
pub unsafe fn key_group_clear(vif_idx: usize, key_idx: usize, first: bool) -> u32 {
    if first && vif_idx < vendor::VIF_MAX && key_idx < GROUP_KEYS {
        key_clear((key_idx + GROUP_KEYS * vif_idx) as u32);
        cleared(None);
    }
    gone(None)
}

/// "Done"; the generation is in bit 0.
pub const KEY_DONE: u32 = 0x8000_0000;
/// The answer for a key that is not taken: the host encrypts itself.
pub const NO_KEY: u32 = 0xffff_ffff;

/// Key RAM entry `entry` emptied: no address, no key.
unsafe fn key_clear(entry: u32) {
    reg_wr(REG_KEY_ADDR_LOW, 0xffff_ffff);
    reg_wr(REG_KEY_ADDR_HIGH, 0xffff_ffff);
    for r in REG_KEY {
        reg_wr(r, 0);
    }
    reg_wr(REG_KEY_CTRL, (entry & 0xff) << 16 | KEY_WRITE);
    key_wait(KEY_WRITE);
}

/// `mm_sta_del`: false if there is no such station.
pub unsafe fn del(idx: usize) -> bool {
    if idx >= vendor::STA_MAX || rd8(entry(idx), sta_info::VALID) == 0 {
        count!(refused);
        log::event("sta_del_refused", &[idx as u32]);
        return false;
    }
    let sta = entry(idx);
    for ac in 0..5 {
        for list in [S_HELD, S_HELD_AGAIN] {
            let l = sta.add(list + 8 * ac);
            if rd32(l, 0) != 0 {
                txreset::flush(ac as u32, l, core::ptr::null_mut());
            }
        }
    }
    let vif_idx = rd8(sta, sta_info::VIF_IDX) as usize;
    let vif = vif_entry(vif_idx);
    if vif_idx < vendor::VIF_MAX {
        if rd8(vif, vif_info::TYPE) == VIF_STATION {
            wr8(vif, vif_info::AP_STA_IDX, 0xff);
        }
        // (the vendor's leaves an access point's station in the key RAM)
        if !has_key(idx) || held(idx) == 0 {
            key_clear(KEY_STA_FIRST + idx as u32);
        }
        // else (the host takes the key away before the station, so this is
        // not the way it goes): what the MAC still has of it goes out under
        // the key it is meant for; the entry is written anew for the next
        // station, and nobody is told of what is received under it
        if has_key(idx) || CLEARED >> (idx & 31) & 1 != 0 {
            CLEARED &= !(1 << (idx & 31));
            next_generation(idx);
        }
        bit(&raw mut HAS_KEY, idx, false);
        bit(&raw mut ENCRYPTS, idx, false);
    }
    unregister(sta, idx, vif);
    count!(removed);
    true
}

/// `sta_mgmt_unregister`: off the interface's list, not valid, re-initialised
/// and free; with no station left on an active station interface the CCA
/// threshold back to rest; the TX scheduler told.
unsafe fn unregister(sta: *mut u8, idx: usize, vif: *mut u8) {
    log::event("sta_del", &[idx as u32]);
    vendor::co_list_extract(vif.add(V_STA_LIST), sta);
    vendor_critical(|| wr8(sta, sta_info::VALID, 0));
    reinit(sta);
    vendor::co_list_push_back(FREE as *mut u8, sta);
    if stations_left() == 0 {
        cca::at_rest();
    }
    kernel::evt_set(EVT_TX_STA);
}

/// A station entry as free: frames it still held released, all cleared, no
/// Block Ack agreement, no interface.
unsafe fn reinit(sta: *mut u8) {
    loop {
        let f = vendor::co_list_pop_front(sta.add(S_POSTPONED));
        if f.is_null() {
            break;
        }
        txframe::release(f, 1);
    }
    core::ptr::write_bytes(sta, 0, vendor::STA_INFO_SIZE);
    for tid in 0..9 {
        wr8(sta, S_BA_RX_IDX + 12 * tid, NO_BA);
        wr8(sta, S_BA_TX_IDX + 12 * tid, NO_BA);
    }
    wr8(sta, sta_info::VIF_IDX, NO_VIF);
}

/// The stations of active station interfaces that have their AP station; 0 as
/// soon as an interface of another kind is registered.
unsafe fn stations_left() -> u32 {
    let mut n = 0;
    let mut v = rd32(vendor::VIF_LIST as *mut u8, 0) as *mut u8;
    while !v.is_null() {
        if rd8(v, vif_info::TYPE) != 0 {
            return 0;
        }
        if rd8(v, vif_info::ACTIVE) != 0 && rd8(v, vif_info::AP_STA_IDX) != 0xff {
            let mut s = rd32(v, V_STA_LIST) as *mut u8;
            while !s.is_null() {
                n += 1;
                s = rd32(s, 0) as *mut u8;
            }
        }
        v = rd32(v, 0) as *mut u8;
    }
    n
}
