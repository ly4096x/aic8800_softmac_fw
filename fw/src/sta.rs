// SPDX-License-Identifier: MIT
//! Stations: what the firmware has to know about a peer.
//!
//! The host says who the peer is and what it can do (`proto::STA_ADD_REQ`,
//! with the parameters of the vendor's ME_STA_ADD_REQ: address, rates, HT, VHT
//! and HE capabilities as the peer sent them). Here that becomes
//!   - a station of the lower MAC (`mm_sta_add`: its table entry and
//!     the hardware's key RAM, without which A-MPDUs get no BlockAck), with
//!     the limits the peer puts on what we aggregate for it;
//!   - the fields of that entry the rate control and the TX path read: the
//!     capabilities themselves, the widest channel, STBC;
//!   - the station's rate control and its policy table (`rate.rs`).
//!
//! This is what the vendor's me_sta_add_req_handler did, for a station
//! interface: what it did for the stations of an AP (power save, a timer) and
//! for TDLS is left out.

use crate::mem::{rd16, rd32, rd32u, rd8, wr16, wr32, wr8};
use crate::vendor::{self, sta_info, vif_info};

/// Offsets in the request (the vendor's `struct me_sta_add_req`).
mod req {
    pub const MAC: usize = 0x00;
    /// u8 length, then up to 12 rates
    pub const RATES: usize = 0x06;
    pub const RATES_LEN: usize = 13;
    pub const HT_CAP: usize = 0x14;
    pub const HT_CAP_LEN: usize = 32;
    pub const VHT_CAP: usize = 0x34;
    pub const VHT_CAP_LEN: usize = 12;
    pub const HE_CAP: usize = 0x40;
    pub const HE_CAP_LEN: usize = 56;
    pub const FLAGS: usize = 0x78;
    pub const AID: usize = 0x7c;
    pub const UAPSD_QUEUES: usize = 0x7e;
    pub const MAX_SP_LEN: usize = 0x7f;
    pub const VIF_IDX: usize = 0x81;
    pub const F_QOS: u32 = 0x01;
    pub const F_HT: u32 = 0x02;
    pub const F_VHT: u32 = 0x04;
    /// the peer does management frame protection (the driver's
    /// STA_MFP_CAPA; nothing in the firmware acts on it any more)
    pub const F_MFP: u32 = 0x08;
    pub const F_HE: u32 = 0x20;
    /// the peer takes the short preamble (the rate control reads it)
    pub const F_SHORT_PREAMBLE: u32 = 0x40;
}

fn sta(idx: u32) -> *mut u8 {
    (vendor::STA_INFO_TAB + idx as usize * vendor::STA_INFO_SIZE) as *mut u8
}

unsafe fn copy(dst: *mut u8, src: *const u8, n: usize) {
    let mut i = 0;
    while i < n {
        dst.add(i).write(src.add(i).read());
        i += 1;
    }
}

/// The partial AID and group id the lower MAC puts into VHT frames for the
/// peer: from an address and the association id.
unsafe fn paid_gid(addr: *const u8, aid: u32) -> u32 {
    let b = addr.add(5).read() as u32;
    ((((b ^ (b >> 4)) & 0xf) * 0x20 + (aid & 0x1ff)) * 0x40_0000) & 0x7fc0_0000 | 0x3f_0000
}

/// What the peer can take in one A-MPDU: (bytes as an HT, as a VHT, as an HE
/// frame; shortest spacing of MPDU starts, in a unit of the lower MAC's).
unsafe fn ampdu_limits(ht: *const u8, vht: *const u8, he: *const u8) -> (u16, u32, u32, u8) {
    let param = ht.add(2).read() as u32; // A-MPDU parameters
    let exp = param & 3;
    let density = (param & 0x1f) >> 2;
    let spacing = if density < 3 { 1 } else { 1u32 << (density - 3) };
    let ht_max = (1u32 << (exp + 13)) - 1;
    let (mut vht_max, mut he_max) = (0, 0);
    // the HE exponent extends the VHT one (or the HT one, without VHT)
    let he_exp = if he.is_null() { 0 } else { ((he.add(3).read() & 0x1f) >> 3) as u32 };
    if vht.is_null() {
        if !he.is_null() {
            he_max = if exp == 3 { (1u32 << (he_exp + 16)) - 1 } else { ht_max & 0xffff };
        }
    } else {
        let vexp = (rd32u(vht as *mut u8, 0) & 0x03ff_ffff) >> 23;
        vht_max = (1u32 << (vexp + 13)) - 1;
        if !he.is_null() {
            he_max = if vexp == 7 { (1u32 << (he_exp + 20)) - 1 } else { vht_max };
        }
    }
    (ht_max as u16, vht_max, he_max, spacing as u8)
}

/// The station's widest channel, the width in use (capped by the BSS's), and
/// how many STBC streams it takes: from its capabilities and ours. Returns
/// whether the peer saves power on its receive chains (SM power save).
unsafe fn widths(sta: *mut u8, bss: *mut u8) -> bool {
    let me = vendor::ME_ENV as *mut u8;
    let our_stbc = rd8(me, vendor::me_env::STBC_NSS) as u32;
    let mut stbc = our_stbc;
    let mut bw_max = rd8(me, vendor::me_env::BW_MAX) as u32;
    if rd8(vendor::CHIP_FLAGS as *mut u8, 0) & 0x08 == 0 && bw_max != 0 {
        // This version of the chip is to send 40 MHz at most, the vendor's
        // firmware says. It can do 80, and gains
        // little by it; why it should not we do not know.
        bw_max = 1;
    }
    let flags = rd32(sta, sta_info::FLAGS);
    let ht_info = rd16(sta, sta_info::HT_CAP) as u32;
    let bss_bw = rd8(bss, vendor::BSS_CHAN_TYPE) as u32;

    let cur;
    if flags & (sta_info::F_HE | sta_info::F_VHT) != 0 {
        let bw;
        if flags & sta_info::F_HE != 0 {
            let phy0 = rd8(sta, sta_info::HE_CAP + 6) as u32;
            let mut s = (rd8(sta, sta_info::HE_CAP + 8) >> 3) as u32;
            let set = phy0 >> 1; // the channel width set
            if phy0 & 0x10 != 0 || set & 4 != 0 {
                bw = if phy0 & 0x10 != 0 { 4 } else { 3 };
                s &= (rd8(sta, sta_info::HE_CAP + 13) >> 7) as u32;
            } else {
                bw = if set & 2 != 0 { 2 } else { set & 1 };
                s &= 1;
            }
            let ours = rd8(me, vendor::me_env::HE_STBC) as u32;
            stbc = if s <= ours { s } else { ours };
        } else {
            let vht = rd32(sta, sta_info::VHT_CAP);
            bw = match vht & 0xc {
                4 => 3,
                8 => 4,
                _ => 2,
            };
            let s = (vht & 0x7ff) >> 8;
            if s >= 5 {
                stbc = 0;
            } else if s <= our_stbc {
                stbc = s;
            }
        }
        if bw <= bw_max {
            bw_max = bw;
        }
        wr8(sta, sta_info::BW_MAX, bw_max as u8);
        cur = width_in_use(bw_max, bss_bw, bw_max != 4);
    } else {
        let s = (ht_info & 0x3ff) >> 8;
        if s <= our_stbc {
            stbc = s;
        }
        if ht_info & 2 == 0 {
            wr8(sta, sta_info::BW_MAX, 0);
            cur = 0;
        } else {
            if bw_max != 0 {
                bw_max = 1;
            }
            wr8(sta, sta_info::BW_MAX, bw_max as u8);
            cur = width_in_use(bw_max, bss_bw, true);
        }
    }
    wr8(sta, sta_info::BW_CUR, cur as u8);
    wr8(sta, sta_info::STBC_NSS, stbc as u8);
    ht_info & 0xc != 0xc
}

/// The narrower of the station's and the BSS's width, in the lower MAC's
/// numbering (0: 20 MHz ... 3: 160 MHz; a BSS of 4, 80+80 MHz, counts as 80
/// unless the station does 80+80 too).
fn width_in_use(sta_bw: u32, bss_bw: u32, not_both_80p80: bool) -> u32 {
    if bss_bw == 4 {
        if not_both_80p80 {
            return if sta_bw > 1 { 2 } else { sta_bw };
        }
        return 3;
    }
    let w = if sta_bw <= bss_bw { sta_bw } else { bss_bw };
    if w == 4 {
        3
    } else {
        w
    }
}

/// The station's rate control and policy table (`rate.rs`), after taking
/// out of its rates the 802.11b ones a configuration excludes.
unsafe fn init_rates(sta: *mut u8) {
    let no_cck = rd8(vendor::CFG_NO_CCK as *mut u8, 0) == 1;
    // as the vendor's code has it: with aggregation turned off (a test
    // message of its lower MAC) 5.5 Mbit/s goes too
    let no_cck_bss = rd8(vendor::AGG_DISABLED as *mut u8, 0) != 0;
    if no_cck || no_cck_bss {
        let n = rd8(sta, sta_info::RATES) as usize;
        let mut kept = 0;
        let mut i = 0;
        while i < n && i < 12 {
            let r = rd8(sta, sta_info::RATES + 1 + i);
            let drop = match r & 0x7f {
                2 | 4 => true,     // 1 and 2 Mbit/s
                0x0b => no_cck_bss, // 5.5 Mbit/s
                _ => false,
            };
            if !drop {
                wr8(sta, sta_info::RATES + 1 + kept, r);
                kept += 1;
            }
            i += 1;
        }
        // with nothing left the set stays as it was (nothing was moved)
        if kept != 0 {
            wr8(sta, sta_info::RATES, kept as u8);
        }
    }
    crate::rate::init(sta);
}

/// A new station from the host's description of it. Returns the lower MAC's
/// station index and its status (0: added).
pub unsafe fn add(r: *const u8) -> (u32, u32) {
    let r = r as *mut u8;
    let flags = rd32u(r, req::FLAGS);
    let aid = crate::mem::rd16u(r, req::AID) as u32;
    let vif_idx = rd8(r, req::VIF_IDX) as usize;
    let vif = (vendor::VIF_INFO_TAB + vif_idx * vendor::VIF_INFO_SIZE) as *mut u8;
    let ours = rd8(vendor::ME_ENV as *mut u8, vendor::me_env::CAPS) as u32;

    let ht = r.add(req::HT_CAP);
    let vht = if flags & req::F_VHT != 0 { r.add(req::VHT_CAP) } else { core::ptr::null_mut() };
    let he = if flags & req::F_HE != 0 { r.add(req::HE_CAP) } else { core::ptr::null_mut() };

    // the lower MAC's station
    let mut mm = [0u32; 8];
    let m = (&raw mut mm).cast::<u8>();
    if flags & req::F_HT != 0 {
        if !vht.is_null() {
            let id = match rd8(vif, vif_info::TYPE) {
                0 => paid_gid(vif.add(vif_info::BSSID), aid),
                2 => paid_gid(vif.add(vif_info::MAC_ADDR), aid),
                _ => 0,
            };
            wr32(m, vendor::mm_sta_add_req::PAID_GID, id);
        }
        let (ht_max, vht_max, he_max, spacing) = ampdu_limits(ht, vht, he);
        wr32(m, vendor::mm_sta_add_req::AMPDU_MAX_HE, he_max);
        wr32(m, vendor::mm_sta_add_req::AMPDU_MAX_VHT, vht_max);
        wr16(m, vendor::mm_sta_add_req::AMPDU_MAX_HT, ht_max);
        wr8(m, vendor::mm_sta_add_req::AMPDU_SPACING, spacing);
    }
    copy(m.add(vendor::mm_sta_add_req::MAC), r.add(req::MAC), 6);
    wr8(m, vendor::mm_sta_add_req::VIF_IDX, vif_idx as u8);
    let (mut idx, mut hw_idx) = (0u8, 0u8);
    // no station without a rate control (the status is ours; the host
    // takes any but 0 as "not added")
    if !crate::rate::room() {
        return (0xff, 1);
    }
    let status = crate::stamgmt::add(m, &mut idx, &mut hw_idx);
    if status != 0 {
        return (idx as u32, status);
    }

    // what the rate control and the TX path read in its entry
    let s = sta(idx as u32);
    copy(s.add(sta_info::RATES), r.add(req::RATES), req::RATES_LEN);
    let mut f = rd32(s, sta_info::FLAGS);
    if flags & req::F_SHORT_PREAMBLE != 0 {
        f |= sta_info::F_SHORT_PREAMBLE;
    }
    let mut sm_power_save = false;
    if flags & req::F_QOS != 0 {
        f |= sta_info::F_QOS;
        if flags & req::F_HT != 0 && ours & vendor::me_env::CAP_HT != 0 {
            copy(s.add(sta_info::HT_CAP), ht, req::HT_CAP_LEN);
            f |= sta_info::F_HT;
            if !he.is_null() && ours & vendor::me_env::CAP_HE != 0 {
                copy(s.add(sta_info::HE_CAP), he, req::HE_CAP_LEN);
                f |= sta_info::F_HE;
                wr32(s, sta_info::FLAGS, f);
                // (The vendor's code called a function here when the host's
                // configuration had `he_ul_on`. That is an access point's
                // trigger scheduler, a Basic Trigger every 5 ms: a station
                // must not send them. Ours does not call it.)
            }
            if !vht.is_null() && (ours & vendor::me_env::CAP_VHT != 0 || f & sta_info::F_HE != 0) {
                copy(s.add(sta_info::VHT_CAP), vht, req::VHT_CAP_LEN);
                f |= sta_info::F_VHT;
            }
            wr32(s, sta_info::FLAGS, f);
            sm_power_save = widths(s, vif.add(vif_info::BSS_INFO));
        }
    }
    if flags & req::F_MFP != 0 {
        f |= sta_info::F_MFP;
    }
    wr32(s, sta_info::FLAGS, f);
    wr8(s, sta_info::UAPSD_QUEUES, rd8(r, req::UAPSD_QUEUES));
    wr8(s, sta_info::MAX_SP_LEN, rd8(r, req::MAX_SP_LEN));
    wr16(s, sta_info::AID, aid as u16);
    init_rates(s);
    if sm_power_save {
        // one spatial stream for a peer that powers its receive chains down
        crate::rate::cap(rd8(s, sta_info::STA_IDX) as u32, 0xff, 0);
    }

    // the port: open unless the interface says the host controls it
    wr8(s, sta_info::PORT_STATE, 2 - (rd32(vif, vif_info::FLAGS) & 1) as u8);
    // its powers are to be worked out (rate.rs)
    wr8(s, sta_info::POLICY_STALE, rd8(s, sta_info::POLICY_STALE) | 0x10);
    wr16(s, sta_info::PORT_ETHERTYPE, rd16(vif, vif_info::PORT_ETHERTYPE).swap_bytes());
    wr8(vendor::ME_STA_ADDED as *mut u8, 0, 1);
    (idx as u32, 0)
}

/// Before the host removes the station from the lower MAC (MM_STA_DEL_REQ):
/// what else holds on to it, which is its Block Ack agreements. The lower
/// MAC gets to know of their end before it gets the host's request.
pub unsafe fn del(idx: u32) {
    crate::ba::del_all(idx);
    crate::rate::release(idx);
}
