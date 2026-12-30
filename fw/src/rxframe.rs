// SPDX-License-Identifier: MIT
//! The lower MAC's per-frame RX handling: what the RX event
//! (`rxring::cntrl_evt`) asks about every frame of ring 1 before it is uploaded.
//!
//! Only a frame the hardware received well from a station in its key RAM
//! (status bits 13 and 25) is looked at. That leaves out the protected frames
//! the host decrypts (no key for them in the key RAM). One the MAC has decrypted
//! (CCMP-128) gets a mark in its status, bit 24: under which generation
//! of keys (`stamgmt::generation_of`). Of a
//! beacon on a station interface the radio gets its signal strength (the
//! vendor's average, which sets a modem bit and a gain offset).
//!
//! Every frame is uploaded but a zero-length one, one without a buffer
//! descriptor, and on a station interface a frame from the DS with our own
//! address as its source (the access point echoing ours).
//!
//! MM hears nothing of it: no beacon tracking
//! (`mm_check_beacon`: the beacon-loss count, TBTT, the keep-alive Null
//! every 60 s), no power save (`ps_check_beacon`, `vif_mgmt_bcn_recv`,
//! `ps_check_frame`; with power save off the first sent Nulls of its own when
//! the AP set our TIM bit), no traffic detection, no time of the last frame
//! for the link-loss test, no probe response for MM's link check. mac80211
//! does beacon and connection monitoring itself; the chip never dozed.
//!
//! Left out of the vendor's: the power-save tracking an access point
//! does for its stations (`rxl_pm_check`), its RSSI average and the P2P calls,
//! which a station interface without P2P never runs; the "out of sync" store
//! through the TID's reorder pointer, which is null in our image (status bit 24
//! is cleared, as the vendor does, and counted); the beacon's "unchanged, keep
//! it back" (every beacon is uploaded: mac80211 wants them). Unlike the
//! vendor's: a key index below 16 or beyond the station table is uploaded
//! untouched (the vendor asserted and reset the MAC, or read past its table); a
//! frame without a buffer descriptor is kept back and the MAC reset (the vendor
//! reset it and uploaded the frame).

use crate::mem::{rd16, rd32, rd8, wr32};
use crate::rxring::rxdesc;
use crate::vendor::{self, sta_info, vif_info};
use crate::{cca, log, power, stamgmt};

/// What `frame_handle` returns: upload the frame, or keep it back (its ring
/// space released without an upload).
pub const HAND_ON: u32 = 0;
pub const KEEP: u32 = 1;

/// The RX status word: received well, the key index valid, "out of sync"
/// (this firmware's own bit; in what the MAC has decrypted: the generation of
/// the key), the key index; the decryption's result, CCMP-128's.
const ST_OK: u32 = 1 << 13;
const ST_KEY_VALID: u32 = 1 << 25;
const ST_OUT_OF_SYNC: u32 = 1 << 24;
const ST_GENERATION: u32 = 1 << 24;
const ST_DECRYPTION: u32 = 0x7c;
const ST_CCMP: u32 = 0x0c;
const ST_KEY_SHIFT: u32 = 15;
const ST_KEY_MASK: u32 = 0x1ff;
/// Key RAM indexes below this are the default keys; a station's is its
/// index plus this.
const KEY_STA_BASE: u32 = 16;
/// The signal strength of the frame (dBm, signed), in the RX vector.
const RSSI: usize = 0x41;
/// A buffer descriptor's data start.
const RBD_DATA_START: usize = 0x08;
const RBD_DATA_END: usize = 0x0c;
/// A station entry: the AID that marks the shadow entry of a transmitted
/// BSSID, and the link between the shadow and the real one.
const STA_SHADOW_LINK: usize = 0x2c;
const AID_SHADOW: u16 = 0xffff;
/// A station interface.
const VIF_STA: u8 = 0;
/// An access point's.
const VIF_AP: u8 = 2;
/// How many station interfaces there are (`vif_mgmt_env`); the RSSI average
/// is the vendor's for exactly one.
const STA_VIF_COUNT: usize = 0x0018_fb01;
/// Frame control: type and subtype, beacon; the DS bits and "from the DS
/// only"; QoS data or a management subtype of 8 and above (where the vendor
/// stored "out of sync").
const FC_TYPE_SUBTYPE: u16 = 0xfc;
const FC_BEACON: u16 = 0x80;
const FC_DS: u16 = 0x300;
const FC_FROM_DS: u16 = 0x200;
const FC_BIT7: u16 = 0x80;
/// Addresses 1 and 3 in the header.
const HDR_ADDR1: usize = 4;
const HDR_ADDR3: usize = 16;
/// The MAC reset event (the one the vendor's recoverable asserts set).
const EVT_RESET: u32 = 0x8000_0000;

/// What the handling has done (`tools/exp-smac.sh rxframe`).
#[repr(C)]
struct Seen {
    /// Frames asked about. Kept back: zero length, no buffer descriptor (MAC
    /// reset), our own source echoed. Handed on untouched: not received
    /// well or not from the key RAM; a key index below 16 or beyond the
    /// table; a station entry not valid; an interface not active.
    frames: u32,
    zero_len: u32,
    no_rbd: u32,
    own_echo: u32,
    not_ok: u32,
    bad_key: u32,
    invalid_sta: u32,
    inactive_vif: u32,
    /// Status bit 24 ("out of sync") seen; of those, with frame control bit
    /// 7 (where the vendor stored through the reorder pointer).
    out_of_sync: u32,
    out_of_sync_qos: u32,
    /// The shadow entry of a transmitted BSSID: beacons taken as the real
    /// station's, other frames.
    shadow_beacons: u32,
    shadow_others: u32,
    /// Looked at: on a station interface, on another; beacons on a station
    /// interface, of them into the RSSI average.
    station_vif: u32,
    other_vif: u32,
    beacons: u32,
    rssi_samples: u32,
}

#[used]
static mut SEEN: Seen = Seen {
    frames: 0,
    zero_len: 0,
    no_rbd: 0,
    own_echo: 0,
    not_ok: 0,
    bad_key: 0,
    invalid_sta: 0,
    inactive_vif: 0,
    out_of_sync: 0,
    out_of_sync_qos: 0,
    shadow_beacons: 0,
    shadow_others: 0,
    station_vif: 0,
    other_vif: 0,
    beacons: 0,
    rssi_samples: 0,
};

macro_rules! count {
    ($field:ident) => {
        let s = &raw mut SEEN;
        (*s).$field = (*s).$field.wrapping_add(1);
    };
}

unsafe fn same_addr(a: *const u8, b: *const u8) -> bool {
    (0..6).all(|i| *a.add(i) == *b.add(i))
}

/// `rxl_frame_handle`: what to do with the frame of the RX descriptor `d`
/// (prepared: its length trimmed of the FCS).
pub unsafe fn frame_handle(d: *mut u8) -> u32 {
    count!(frames);
    let len = rd16(d, rxdesc::FRMLEN);
    if len == 0 {
        count!(zero_len);
        return KEEP;
    }
    let rbd = rd32(d, rxdesc::FIRST_RBD) as *mut u8;
    if rbd.is_null() {
        count!(no_rbd);
        log::event("rxframe_no_rbd", &[d as u32, len as u32]);
        vendor::ke_evt_set(EVT_RESET);
        return KEEP;
    }
    let mut st = rd32(d, rxdesc::STATUS);
    if st & (ST_OK | ST_DECRYPTION) == ST_OK | ST_CCMP {
        let group = rd8(rd32(rbd, RBD_DATA_START) as *mut u8, HDR_ADDR1) & 1 != 0;
        let whose = if group { None } else { Some((((st >> ST_KEY_SHIFT) & ST_KEY_MASK).wrapping_sub(KEY_STA_BASE)) as usize) };
        let mark = if stamgmt::generation_of(whose) & 1 != 0 { ST_GENERATION } else { 0 };
        wr32(d, rxdesc::STATUS, st & !ST_GENERATION | mark);
        // (and is not "out of sync" for what follows)
        st &= !ST_OUT_OF_SYNC;
    }
    if st & (ST_OK | ST_KEY_VALID) != ST_OK | ST_KEY_VALID {
        count!(not_ok);
        return HAND_ON;
    }
    let key = (st >> ST_KEY_SHIFT) & ST_KEY_MASK;
    let idx = key.wrapping_sub(KEY_STA_BASE) as usize;
    if key < KEY_STA_BASE || idx >= vendor::STA_MAX + vendor::VIF_MAX {
        count!(bad_key);
        return HAND_ON;
    }
    let mut sta = (vendor::STA_INFO_TAB + idx * vendor::STA_INFO_SIZE) as *mut u8;
    if rd8(sta, sta_info::VALID) == 0 {
        count!(invalid_sta);
        wr32(d, rxdesc::STATUS, rd32(d, rxdesc::STATUS) & !ST_KEY_VALID);
        return HAND_ON;
    }
    let hdr = rd32(rbd, RBD_DATA_START) as *mut u8;
    let fc = rd16(hdr, 0);
    if st & ST_OUT_OF_SYNC != 0 {
        count!(out_of_sync);
        if fc & FC_BIT7 != 0 {
            count!(out_of_sync_qos);
        }
        wr32(d, rxdesc::STATUS, st & !ST_OUT_OF_SYNC);
    }

    if rd16(sta, sta_info::AID) == AID_SHADOW {
        let real = rd32(sta, STA_SHADOW_LINK) as *mut u8;
        if fc & FC_TYPE_SUBTYPE != FC_BEACON || real.is_null() {
            count!(shadow_others);
            wr32(d, rxdesc::STATUS, rd32(d, rxdesc::STATUS) & !ST_KEY_VALID);
            return HAND_ON;
        }
        count!(shadow_beacons);
        sta = real;
        let key = rd8(sta, sta_info::STA_IDX) as u32 + KEY_STA_BASE;
        let mask = ST_KEY_MASK << ST_KEY_SHIFT;
        wr32(d, rxdesc::STATUS, (rd32(d, rxdesc::STATUS) & !mask) | key << ST_KEY_SHIFT);
    }

    let vif_idx = rd8(sta, sta_info::VIF_IDX) as usize;
    let vif = (vendor::VIF_INFO_TAB + vif_idx * vendor::VIF_INFO_SIZE) as *mut u8;
    if vif_idx >= vendor::VIF_MAX || rd8(vif, vif_info::ACTIVE) == 0 {
        count!(inactive_vif);
        return HAND_ON;
    }
    if rd8(vif, vif_info::TYPE) != VIF_STA {
        count!(other_vif);
        if rd8(vif, vif_info::TYPE) == VIF_AP {
            crate::ap::heard(vif, sta, hdr, fc);
        }
        return HAND_ON;
    }
    count!(station_vif);
    if fc & FC_DS == FC_FROM_DS && same_addr(hdr.add(HDR_ADDR3), vif.add(vif_info::MAC_ADDR)) {
        count!(own_echo);
        return KEEP;
    }
    let there = (rd32(rbd, RBD_DATA_END) + 1).wrapping_sub(hdr as u32) as usize;
    power::received(vif, hdr, len as usize, there);
    if fc & FC_TYPE_SUBTYPE == FC_BEACON {
        count!(beacons);
        if rd8(STA_VIF_COUNT as *mut u8, 0) == 1 {
            count!(rssi_samples);
            cca::beacon(rd8(d, RSSI) as i8 as i32);
        }
    }
    HAND_ON
}
