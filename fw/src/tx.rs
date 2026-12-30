// SPDX-License-Identifier: MIT
//! Frames from the host to the lower MAC: the entry the TX scheduler hands
//! every TX descriptor to, in place of the vendor's txu_cntrl_push.
//!
//! Two kinds of frame come from our driver, both complete 802.11 frames as
//! mac80211 made them:
//!   - "management path" (`FLAG_MGMT`): sent by itself at a basic rate, with
//!     a confirmation each: management frames, and data frames before the
//!     firmware data path is up;
//!   - "data path": data frames to a station we know, marked `"SMAC"` in the
//!     descriptor: the station's rate control picks the rate, and under a
//!     Block Ack agreement they are aggregated.
//! A data-path frame without the mark would need a header built for it,
//! which is the FullMAC's business: discarded.
//!
//! What the vendor's function did besides is left out: hardware encryption
//! of robust management frames (the host encrypts), and a coexistence hook
//! on Authentication frames that only its own connection code armed.
//!
//! The lower MAC's queues are `txctl.rs`, the rates `rate.rs`, Block Ack
//! agreements and their windows `ba.rs`.

use crate::ba;
use crate::mem::{rd16, rd32, rd8, wr16, wr32, wr8};
use crate::phy;
use crate::rate;
use crate::softmac;
use crate::txctl;
use crate::vendor::{self, sta_info, txdesc, vif_info};

unsafe fn discard(desc: *mut u8, ac: u32) {
    discard_with(desc, ac, 0x8000_0000);
}

/// A frame that will not be sent is confirmed to the host with a status
/// that says so. In place of the vendor's txu_cntrl_discard, which the host
/// interface calls too.
pub unsafe extern "C" fn discard_with(desc: *mut u8, ac: u32, status: u32) {
    if rd16(desc, txdesc::FLAGS) & txdesc::FLAG_RETRY == 0 {
        txctl::inc_pck_cnt();
        wr16(desc, txdesc::LMAC_STATUS_HI, rd16(desc, txdesc::LMAC_STATUS_HI) | 1);
    }
    crate::mem::vendor_critical(|| crate::txcfm::queue(desc, status, ac));
}

/// The lower MAC sends a frame again that it did not get through: as it is.
/// In place of the vendor's wrapper around its TX entry.
pub unsafe extern "C" fn retry(desc: *mut u8, ac: u32) {
    wr32(desc, txdesc::LMAC_AGG_DESC, 0);
    wr32(desc, txdesc::LMAC_STATUS, 0);
    wr16(desc, txdesc::FLAGS, rd16(desc, txdesc::FLAGS) | txdesc::FLAG_RETRY);
    push(desc, ac);
}

/// The lower MAC is done with a frame, sent or not: what the host is told,
/// and the Block Ack window. In place of the vendor's txu_cntrl_cfm;
/// `flushing` is non-zero when the lower MAC is emptying its queues. Returns
/// whether the lower MAC is to send the frame again instead of confirming
/// it.
pub unsafe extern "C" fn cfm(desc: *mut u8, flushing: u32) -> u32 {
    let hw = rd32(desc, txdesc::HW_DESC) as *mut u8;
    let flags = rd16(desc, txdesc::FLAGS);
    let staid = rd8(desc, txdesc::STAID) as usize;
    let sta = sta_or_null(staid);
    long_frame("tx_long_cfm", desc, rd32(hw, txdesc::cfm::STATUS));
    // the MAC hardware's verdict, as the lower MAC left it
    let success = rd32(hw, txdesc::cfm::STATUS) & txdesc::cfm::ST_SUCCESS != 0;
    let mut status = (rd16(desc, txdesc::SN) as u32) << 4;
    if success {
        status |= txdesc::cfm::ST_ACKNOWLEDGED;
    }
    wr32(hw, txdesc::cfm::STATUS, status);

    // end of a service period of a power-saving station (not ours to start)
    if flags & txdesc::FLAG_EOSP != 0 && !sta.is_null() {
        if flags & txdesc::FLAG_MGMT != 0 {
            // a QoS Null with TID 7 and EOSP
            crate::txframe::send_qos_null(staid as u32, 0x17, 0, 0);
        }
        wr8(sta, sta_info::SP_STATE, 0);
    }

    let umac = rd32(desc, txdesc::UMAC_FLAGS);
    let credits;
    if rd8(desc, txdesc::TID) == 0xff {
        credits = 1;
        if umac & txdesc::UMAC_AMPDU == 0 {
            wr8(hw, txdesc::cfm::AMPDU_SIZE, 1);
        }
    } else {
        credits = ba::cfm(desc, hw, success, flushing != 0);
        if umac & txdesc::UMAC_AMPDU == 0 {
            wr8(hw, txdesc::cfm::AMPDU_SIZE, 1);
        } else if umac & txdesc::UMAC_WHICH != txdesc::UMAC_WHICH {
            wr8(hw, txdesc::cfm::AMPDU_SIZE, 0);
        }
    }
    wr8(hw, txdesc::cfm::CREDITS, credits as u8);
    let status = rd32(hw, txdesc::cfm::STATUS);
    wr32(hw, txdesc::cfm::STATUS, status | txdesc::cfm::ST_DONE);
    // not for a station that is going
    (status & txdesc::cfm::ST_RETRY_REQUIRED != 0 && !sta.is_null() && rd8(sta, sta_info::LEAVING) == 0)
        as u32
}

/// After a change of TX power or channel the lower MAC has each interface's
/// peer take its powers anew. In place of a helper of the vendor's upper MAC
/// that three of its MM handlers call.
pub unsafe extern "C" fn power_changed() {
    let mut vif = rd32(vendor::VIF_LIST as *mut u8, 0) as *mut u8;
    while !vif.is_null() {
        if rd8(vif, vif_info::ACTIVE) != 0 {
            let peer = match rd8(vif, vif_info::TYPE) {
                0 => rd8(vif, vif_info::AP_STA_IDX) as usize,
                2 => (rd8(vif, vif_info::INDEX).wrapping_add(0x20)) as usize,
                _ => 0xff,
            };
            if peer != 0xff {
                let s = (vendor::STA_INFO_TAB + peer * vendor::STA_INFO_SIZE) as *mut u8;
                if rd8(s, sta_info::VALID) != 0 {
                    wr8(s, sta_info::POLICY_STALE, rd8(s, sta_info::POLICY_STALE) | 0x10);
                }
            }
        }
        phy::own_frames_power(rd8(vif, vif_info::POWER_ARG) as i8 as u32);
        vif = rd32(vif, 0) as *mut u8;
    }
}

/// The fixed policy table (rates and powers of the four attempts) for frames
/// sent at a basic rate: without 802.11b rates on 5 GHz or when asked.
unsafe fn basic_table(vif: *mut u8, no_cck: bool) -> (*mut u8, *mut u8) {
    let chan = rd32(vif, vif_info::CHAN_CTXT) as *mut u8;
    let band = chan.add(vendor::CHAN_CTXT_BAND);
    let table = if no_cck || band.read() != 0 { vendor::POLICY_NO_CCK } else { vendor::POLICY_24G };
    (table as *mut u8, band)
}

/// The power of one attempt of a policy table, from the PHY's tables.
unsafe fn set_power(table: *mut u8, step: usize, rate: u32, band: *mut u8) {
    if rd8(vendor::CFG_TXPWR as *mut u8, 0) == 0 {
        return;
    }
    let p = phy::tx_level((rate & 0x3fff) >> 11, rate & 0x7f, band) & 0xff;
    wr32(table, vendor::policy::POWER + 4 * step, p | p << 8);
}

unsafe fn sta_or_null(staid: usize) -> *mut u8 {
    if staid < vendor::STA_MAX {
        (vendor::STA_INFO_TAB + staid * vendor::STA_INFO_SIZE) as *mut u8
    } else {
        core::ptr::null_mut()
    }
}

/// The longest 802.11 frame the interface allows (`AICFW_FRAME_MAX` of
/// `fw/abi.h`: what a data block holds, and the SDIO controller is told to
/// take no longer packet, `sdio.rs`). A longer one that arrives here is an
/// experiment's (the driver's `smac_max_frame`).
const LONG_FRAME: u16 = 1558;
/// How many of the lines below have been logged since the start.
static mut LONG_LOGGED: u8 = 0;

/// A line in the log for a frame longer than `LONG_FRAME`, for the first
/// few: that it got as far as the place named, and a word of what it was
/// there.
unsafe fn long_frame(what: &str, desc: *mut u8, word: u32) {
    let len = rd16(desc, txdesc::PACKET_LEN);
    let logged = &raw mut LONG_LOGGED;
    if len > LONG_FRAME && *logged < 24 {
        *logged += 1;
        crate::log::event(what, &[len as u32, rd16(desc, txdesc::FLAGS) as u32, word]);
    }
}

/// The entry. `ac`: the access category's queue of the lower MAC.
pub unsafe extern "C" fn push(desc: *mut u8, ac: u32) {
    let vif_idx = rd8(desc, txdesc::VIF_IDX) as usize;
    let staid = rd8(desc, txdesc::STAID) as usize;
    let flags = rd16(desc, txdesc::FLAGS);
    long_frame("tx_long", desc, ac);
    if vif_idx >= vendor::VIF_MAX {
        return discard(desc, ac);
    }
    let vif = (vendor::VIF_INFO_TAB + vif_idx * vendor::VIF_INFO_SIZE) as *mut u8;
    let sta = sta_or_null(staid);
    if staid != 0xff {
        // a station that is gone, or one the lower MAC is taking down
        if sta.is_null() || rd8(sta, sta_info::VALID) == 0 || rd8(sta, sta_info::LEAVING) != 0 {
            return discard(desc, ac);
        }
    }
    if flags & txdesc::FLAG_MGMT != 0 {
        return mgmt(desc, ac, vif);
    }
    if sta.is_null() {
        return discard(desc, ac);
    }

    // The port: closed, only the port's own ethertype (EAPOL) passes.
    let port = rd8(sta, sta_info::PORT_STATE);
    let ours = rd16(sta, sta_info::PORT_ETHERTYPE) == rd16(desc, txdesc::ETHERTYPE).swap_bytes();
    if ours {
        wr16(desc, txdesc::FLAGS, flags & !txdesc::FLAG_USE_4ADDR);
    }
    if !(port == 2 || (ours && port == 1)) {
        return discard(desc, ac);
    }
    if rd8(vif, vif_info::ACTIVE) == 0 || !softmac::is_raw(desc) {
        return discard(desc, ac);
    }
    if softmac::is_plain(desc) && !crate::stamgmt::may_go(staid, softmac::key_generation(desc)) {
        // its key is gone: it would go out in the clear, or under another
        return discard(desc, ac);
    }
    softmac::tx_prep(desc);

    // Rates: the station's rate control, once the port is open and the
    // interface past its first moments; a basic rate before that.
    let settled = match rd8(vif, vif_info::TYPE) {
        0 => rd8(vif, vif_info::JUST_CONNECTED) == 0,
        2 => rd8(sta, sta_info::JUST_ADDED) == 0,
        _ => true,
    };
    if port == 2 && settled {
        if rd8(vendor::AGG_DISABLED as *mut u8, 0) == 0 {
            ba::check(desc);
        }
        rate::frame(desc, sta);
        let table = rate::update(sta);
        wr32(desc, txdesc::BUF_CONTROL, table as u32);
        // the rate word the frame starts with: the trial's, when the rate
        // control has made this frame one, else the chain's first
        let first = if rd16(desc, txdesc::FLAGS) & txdesc::FLAG_TRIAL != 0 {
            rd32(rd32(sta, sta_info::RC_STATE) as *mut u8, vendor::rc_block::TRIAL_RATE)
        } else {
            rd32(table, vendor::policy::RATE)
        };
        wr32(desc, txdesc::PHY_FLAGS, first);
        // not an HT, VHT or HE rate: no aggregation
        if (first >> 11) & 6 == 0 {
            wr32(desc, txdesc::UMAC_FLAGS, rd32(desc, txdesc::UMAC_FLAGS) & !txdesc::UMAC_AMPDU);
        }
    } else {
        if softmac::is_plain(desc) {
            // this table names no key: the frame would go out in the clear
            return discard(desc, ac);
        }
        let (table, band) = basic_table(vif, false);
        wr32(desc, txdesc::BUF_CONTROL, table as u32);
        set_power(table, 0, rd32(table, vendor::policy::RATE), band);
    }
    txctl::push(desc, ac);
}

/// A frame for the management path: as it is, at a basic rate, or at the
/// rate the host names in `hostid` (bit 30 set: MCS in bits 0-6, format in
/// bits 11-13).
unsafe fn mgmt(desc: *mut u8, ac: u32, vif: *mut u8) {
    let flags = rd16(desc, txdesc::FLAGS);
    let no_cck = flags & txdesc::FLAG_MGMT_NO_CCK != 0 || rd8(vif, vif_info::P2P) != 0;
    let (table, band) = basic_table(vif, no_cck);
    wr32(desc, txdesc::BUF_CONTROL, table as u32);
    // we have no key for the hardware to protect a robust frame with
    wr16(desc, txdesc::FLAGS, flags & !txdesc::FLAG_MGMT_ROBUST);

    let hostid = rd32(desc, txdesc::HOSTID);
    let mut step = 0;
    while step < 4 {
        let at = vendor::policy::RATE + 4 * step;
        let rate = if hostid & (1 << 30) != 0 {
            let r = hostid & 0x387f | 0x2000_0000;
            wr32(table, at, r);
            r
        } else {
            rd32(table, at)
        };
        set_power(table, step, rate, band);
        step += 1;
    }
    wr32(desc, txdesc::UMAC_FLAGS, 0);
    wr32(desc, txdesc::PHY_FLAGS, 0);
    wr8(desc, txdesc::MACHEAD_LEN, 0);
    wr8(desc, txdesc::HEAD_LEN, 0);
    wr8(desc, txdesc::HEAD_LEN_HTC, 0);
    wr8(desc, txdesc::TAIL_LEN, 0);
    txctl::push(desc, ac);
}
