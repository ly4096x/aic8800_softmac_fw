// SPDX-License-Identifier: MIT
//! The lower MAC's interfaces: registration (`MM_ADD_IF_REQ`, the vendor's `vif_mgmt_register`),
//! removal (`MM_REMOVE_IF_REQ`, `vif_mgmt_unregister`) and activation (`MM_SET_VIF_STATE_REQ`), for
//! station interfaces, or for one access point interface by itself (its beacons are `ap.rs`'s).
//! Called by `mm::hw_config` with the MAC idle.
//!
//! Unlike the vendor's:
//! - a monitor or P2P interface is refused (status 1), and an access point's
//!   beside any other; so is a state or a removal for an index that is not a
//!   registered interface (the vendor's removal would have put a free entry
//!   on the free list a second time);
//! - nothing of the vendor's power save at activation: no "UPM" interface
//!   (`ps_upm_enter` / `exit`, the MAC's beacon interval register), no TBTT
//!   timer, no traffic detection reset at removal. An interface's three timers (TBTT, beacon timeout,
//!   "just connected") are armed by nothing that runs; their callbacks are
//!   ours, which count and log (`stray_timer`), where the vendor's went
//!   into beacon tracking.
//!
//! Counted: `tools/exp-smac.sh mm`, third line.

use crate::mem::{rd16, rd16u, rd32, rd32u, rd8, reg_rd, reg_wr, wr16, wr32, wr8};
use crate::vendor::{self, hostif, sta_info, vif_info};
use crate::{ap, hetb, hostmsg, log, phy, rxring, timer};

/// `vif_mgmt_env`: the free entries (a `co_list`), the registered ones,
/// the monitor interface's index, the counts of station, access point and
/// P2P interfaces, of active interfaces and of active station interfaces.
const ENV: usize = 0x0018_faf0;
const ENV_FREE: usize = 0x00;
const ENV_USED: usize = 0x08;
const ENV_MONITOR: usize = 0x10;
const ENV_STA: usize = 0x11;
const ENV_AP: usize = 0x12;
const ENV_ACTIVE: usize = 0x15;
const ENV_ACTIVE_STA: usize = 0x16;
/// `mm_env`: the RX filter's host half and lower MAC half, the A-MPDU
/// durations by access category (`txagg` reads them), the low-power
/// clock's accuracy (ppm).
const MM_ENV: usize = 0x0019_0fa8;
const MM_FILTER_HOST: usize = 0x00;
const MM_FILTER_LMAC: usize = 0x04;
const MM_AMPDU_TXOP: usize = 0x08;
const MM_LP_CLK_PPM: usize = 0x1c;
/// The lower MAC's half of the RX filter: other BSSIDs, probe requests.
const LMAC_OTHER_BSSID: u32 = 0x10;
const LMAC_PROBE_REQ: u32 = 0x100;
/// The host's half as the vendor sets it: a station, no interface.
const FILTER_STATION: u32 = 0x3503_848c;
const FILTER_NONE: u32 = 0x7fff_ffde;
/// The same for an access point.
const FILTER_AP: u32 = 0x3507_a48c;
/// The address mask as kept for the other code (low, high).
const ADDR_MASK_LOW: usize = 0x0018_2544;
const ADDR_MASK_HIGH: usize = 0x0018_2540;
/// Configuration: four EDCA words that override the defaults (0: not); a
/// byte that halves the A-MPDU duration limit.
const CFG_EDCA_OVERRIDE: usize = crate::data::place!(config.edca);
const CFG_AMPDU_SHORT: usize = crate::data::place!(config.ampdu_short);

/// The MAC's registers.
const REG_VERSION_1: usize = 0x4032_0004;
const VERSION_1_HE: u32 = 1 << 15;
const REG_MAC_ADDR_LOW: usize = 0x4032_0010;
const REG_MAC_ADDR_HIGH: usize = 0x4032_0014;
const REG_ADDR_MASK_LOW: usize = 0x4032_0018;
const REG_ADDR_MASK_HIGH: usize = 0x4032_001c;
const REG_BSSID_LOW: usize = 0x4032_0020;
const REG_BSSID_HIGH: usize = 0x4032_0024;
const REG_BSSID_MASK: usize = 0x4032_002c;
const REG_CONTROL: usize = 0x4032_004c;
const REG_RX_FILTER: usize = 0x4032_0060;
const REG_AID: usize = 0x4032_0068;
const REG_EDCA: usize = 0x4032_0200;
const REG_TSF_LOW: usize = 0x4032_80a4;
const REG_TSF_HIGH: usize = 0x4032_80a8;
const REG_INT_ACK: usize = 0x4032_8070;
const REG_INT_ENABLE: usize = 0x4032_8074;
/// "A beacon of ours is due", and a DTIM one; the beacon interval (TU, the low
/// half); the control register's bit for an access point.
const INT_TBTT: u32 = 0x0004_0001;
const REG_BEACON: usize = 0x4032_0064;
const CONTROL_AP: u32 = 2;
/// The word for the Bluetooth side about our channel, and its bell; bit 9 of
/// `REG_COEX`: an access point is on the air [I]. With the "null CTS" of
/// `mm::set_coex` two more registers [not read].
const REG_BT_CHANNEL: usize = 0x4003_5098;
const REG_BT_BELL: usize = 0x4003_5000;
const COEX_AP: u32 = 0x200;
const REG_COEX_NULLCTS: usize = 0x4034_3048;
const REG_0420: usize = 0x4032_0420;
const REG_0434: usize = 0x4032_0434;
/// Coexistence: bit 0 Wi-Fi on [I], the bits cleared with no interface.
const REG_COEX: usize = 0x4003_5094;
const COEX_NO_VIF: u32 = 0x3d7;
/// Modem: bit 23 set with no active interface [I].
const REG_MODEM_IDLE: usize = 0x4033_0808;
const MODEM_IDLE: u32 = 1 << 23;

/// An interface entry, beyond `vendor::vif_info`: flags, the four EDCA
/// words (BK, BE, VI, VO), three timers (`{next, callback, argument,
/// time}`), the BSSID (`MM_SET_BSSID`'s), its index again, two power
/// bytes, the "just connected" type word, ARP offload, the RTS threshold.
const V_FLAGS: usize = 0x04;
const V_EDCA: usize = 0x08;
const V_TIMER_TBTT: usize = 0x18;
const V_TIMER_BCN_TO: usize = 0x30;
const V_TIMER_JUST_CONNECTED: usize = 0x98;
const T_CB: usize = 4;
const T_ARG: usize = 8;
const V_BSSID: usize = 0x40;
const V_INDEX_2: usize = 0x54;
/// An access point's: the beacon interval (TU); its channel (`mac_chan_op`: band,
/// width, primary, centre).
const V_BCN_TU: usize = 0xde;
const V_BSS_CHAN: usize = 0x19c;
const V_POWER_2: usize = 0x6e;
const V_TYPE_WORD: usize = 0x92;
const V_ARP: usize = 0x4cb;
const V_ARP_ADDR: usize = 0x4cc;
const V_RTS_THRESHOLD: usize = 0x4c6;
/// Activation resets (power save's and beacon tracking's [I: nothing that
/// runs now reads them]): listen interval, "no group wait", a byte,
/// the beacon-loss count, the beacon CRC, the last beacon's time.
const V_LISTEN: usize = 0x70;
const V_NO_GROUP_WAIT: usize = 0x72;
const V_94: usize = 0x94;
const V_BCN_LOSS: usize = 0x80;
const V_BCN_CRC: usize = 0x7c;
const V_BCN_TIME: usize = 0x78;
/// The vendor's defaults: EDCA (AIFSN, CWmin, CWmax, TXOP) BK BE VI VO, the
/// RTS threshold, TX power, a free entry's type.
const EDCA_DEFAULT: [u32; 4] = [0xa47, 0xa43, 0x5e432, 0x2f322];
const RTS_DEFAULT: u16 = 0x3ff;
const POWER_DEFAULT: u8 = 0x7f;
const TYPE_STATION: u8 = 0;
const TYPE_AP: u8 = 2;
const TYPE_FREE: u8 = 5;
const NO_AP: u8 = 0xff;
/// A station entry: flags (bit 5: HE), beacon interval (µs), the beacon's
/// drift over an interval (µs), the AID.
const S_FLAGS: usize = 0x04;
const S_HE: u32 = 1 << 5;
const S_BCN_INT: usize = 0x08;
const S_BCN_DRIFT: usize = 0x1e;
const S_AID: usize = 0x20;
/// The A-MPDU duration limit (32 µs units), and halved.
const AMPDU_TXOP_MAX: u32 = 150;
const AMPDU_TXOP_SHORT: u32 = 75;
const MM_ADD_IF_CFM: u32 = 0x07;

#[repr(C)]
struct Seen {
    added: u32,
    removed: u32,
    active: u32,
    inactive: u32,
    refused: u32,
    stray_timers: u32,
}

#[used]
static mut SEEN: Seen = Seen { added: 0, removed: 0, active: 0, inactive: 0, refused: 0, stray_timers: 0 };

macro_rules! count {
    ($field:ident) => {
        let s = &raw mut SEEN;
        (*s).$field = (*s).$field.wrapping_add(1);
    };
}

#[inline(always)]
unsafe fn env() -> *mut u8 {
    ENV as *mut u8
}

#[inline(always)]
unsafe fn entry(idx: usize) -> *mut u8 {
    (vendor::VIF_INFO_TAB + idx * vendor::VIF_INFO_SIZE) as *mut u8
}

unsafe fn sta_entry(idx: u8) -> *mut u8 {
    (vendor::STA_INFO_TAB + idx as usize * vendor::STA_INFO_SIZE) as *mut u8
}

/// The registered interfaces, first to last.
unsafe fn first_used() -> *mut u8 {
    rd32(env(), ENV_USED) as *mut u8
}

unsafe fn next(vif: *mut u8) -> *mut u8 {
    rd32(vif, 0) as *mut u8
}

unsafe fn registered(vif: *mut u8) -> bool {
    let mut v = first_used();
    while !v.is_null() {
        if v == vif {
            return true;
        }
        v = next(v);
    }
    false
}

/// Station and access point interfaces.
unsafe fn total() -> u32 {
    rd8(env(), ENV_STA) as u32 + rd8(env(), ENV_AP) as u32
}

/// The one interface, if there is only one and it is a station's.
pub unsafe fn only_station() -> *mut u8 {
    let vif = rd32(env(), ENV_USED) as *mut u8;
    if total() == 1 && rd8(vif, vif_info::TYPE) == TYPE_STATION {
        vif
    } else {
        core::ptr::null_mut()
    }
}

/// The RX filter register from its two halves.
unsafe fn write_filter() {
    let m = MM_ENV as *mut u8;
    reg_wr(REG_RX_FILTER, rd32(m, MM_FILTER_HOST) | rd32(m, MM_FILTER_LMAC));
}

unsafe fn lmac_filter(set: u32, clear: u32) {
    let m = MM_ENV as *mut u8;
    wr32(m, MM_FILTER_LMAC, (rd32(m, MM_FILTER_LMAC) & !clear) | set);
    write_filter();
}

/// The callback of an interface's timers: nothing that runs arms them.
unsafe extern "C" fn stray_timer(vif: *mut u8) {
    count!(stray_timers);
    log::event("vif_stray_timer", &[vif as u32]);
}

/// `stray_timer` as a timer's callback word.
fn stray_cb() -> u32 {
    stray_timer as *const () as usize as u32
}

/// `vif_mgmt_init` (from `mm::init`): no interface, every entry free (type 5,
/// powers 0x7f, the beacon timeout's callback ours), no monitor interface.
pub unsafe fn init() {
    core::ptr::write_bytes(env(), 0, 0x18);
    vendor::co_list_init(env().add(ENV_FREE));
    vendor::co_list_init(env().add(ENV_USED));
    for idx in 0..vendor::VIF_MAX {
        let vif = entry(idx);
        core::ptr::write_bytes(vif, 0, vendor::VIF_INFO_SIZE);
        wr32(vif, V_TIMER_BCN_TO + T_CB, stray_cb());
        wr32(vif, V_TIMER_BCN_TO + T_ARG, vif as u32);
        wr8(vif, vif_info::TYPE, TYPE_FREE);
        wr8(vif, vif_info::POWER_ARG, POWER_DEFAULT);
        wr8(vif, V_POWER_2, POWER_DEFAULT);
        vendor::co_list_push_back(env().add(ENV_FREE), vif);
    }
    wr8(env(), ENV_MONITOR, 0xff);
}

/// MM_ADD_IF_REQ `{u8 type, pad, mac[6], u8 p2p}` -> `{status, index}`.
pub unsafe fn add(p: *const u8, dest: u32, src: u32) {
    let p = p as *mut u8;
    let (status, idx) = register(p.add(2), rd8(p, 0), rd8(p, 8));
    let c = vendor::ke_msg_alloc(MM_ADD_IF_CFM, src, dest, 2);
    wr8(c, 0, status);
    wr8(c, 1, idx);
    hostmsg::ke_msg_send(c);
}

/// `vif_mgmt_register`: (status, index).
unsafe fn register(mac: *mut u8, kind: u8, p2p: u8) -> (u8, u8) {
    let free = rd32(env(), ENV_FREE);
    let alone = first_used().is_null();
    if !(kind == TYPE_STATION && rd8(env(), ENV_AP) == 0 || kind == TYPE_AP && alone) || p2p != 0 || free == 0 {
        count!(refused);
        log::event("vif_add_refused", &[kind as u32, p2p as u32, free]);
        return (1, 0xff);
    }
    let (lo, hi) = (rd32u(mac, 0), rd16u(mac, 4) as u32);
    if first_used().is_null() {
        first_interface(lo, hi);
    } else {
        // the address bits in which the interfaces differ
        let (mut mlo, mut mhi) = (0, 0);
        let mut v = first_used();
        while !v.is_null() {
            mlo |= rd32(v, vif_info::MAC_ADDR) ^ lo;
            mhi |= rd16(v, vif_info::MAC_ADDR + 4) as u32 ^ hi;
            v = next(v);
        }
        reg_wr(REG_ADDR_MASK_HIGH, mhi);
        reg_wr(REG_ADDR_MASK_LOW, mlo);
        wr32(ADDR_MASK_LOW as *mut u8, 0, mlo);
        wr32(ADDR_MASK_HIGH as *mut u8, 0, mhi);
        reg_wr(REG_MAC_ADDR_LOW, lo);
        reg_wr(REG_MAC_ADDR_HIGH, hi);
    }
    let vif = vendor::co_list_pop_front(env().add(ENV_FREE));
    let idx = ((vif as usize - vendor::VIF_INFO_TAB) / vendor::VIF_INFO_SIZE) as u8;
    wr8(vif, vif_info::TYPE, kind);
    wr32(vif, vif_info::MAC_ADDR, lo);
    wr16(vif, vif_info::MAC_ADDR + 4, hi as u16);
    wr8(vif, vif_info::P2P, 0);
    for ac in 0..4 {
        wr32(vif, V_EDCA + 4 * ac, edca_default(ac));
    }
    wr16(vif, V_RTS_THRESHOLD, RTS_DEFAULT);
    wr8(vif, vif_info::INDEX, idx);
    wr8(vif, V_INDEX_2, idx);
    wr8(vif, vif_info::POWER_ARG, POWER_DEFAULT);
    wr8(vif, V_POWER_2, POWER_DEFAULT);
    wr32(vif, vif_info::CHAN_CTXT, 0);
    wr8(vif, 0x8c, 0);
    // (the beacon timeout's callback: the vendor's left `vif_mgmt_init`'s)
    wr32(vif, V_TIMER_BCN_TO + T_CB, stray_cb());
    wr32(vif, V_TIMER_BCN_TO + T_ARG, vif as u32);
    // station
    wr32(vif, V_TIMER_TBTT + T_CB, stray_cb());
    wr32(vif, V_TIMER_TBTT + T_ARG, vif as u32);
    wr16(vif, V_TYPE_WORD, kind as u16);
    wr32(vif, V_TIMER_JUST_CONNECTED + T_CB, stray_cb());
    wr32(vif, V_TIMER_JUST_CONNECTED + T_ARG, vif as u32);
    wr8(vif, vif_info::AP_STA_IDX, NO_AP);
    if kind == TYPE_AP {
        ap_mode_on();
        wr8(env(), ENV_AP, 1);
        wr8(group_entry(idx), sta_info::VALID, 1);
        ap::begin(idx);
    } else {
        wr8(env(), ENV_STA, rd8(env(), ENV_STA).wrapping_add(1));
    }
    let total = total();
    if total > 1 || rd8(env(), ENV_AP) != 0 {
        lmac_filter(LMAC_PROBE_REQ, 0);
    }
    if total == 1 {
        reg_wr(REG_COEX, reg_rd(REG_COEX) | 1);
    }
    vendor::co_list_push_back(env().add(ENV_USED), vif);
    for ac in 0..5 {
        vendor::co_list_init(vif.add(hostif::VIF_TX_LISTS + 8 * ac));
        vendor::co_list_init(vif.add(hostif::VIF_TX_AGAIN + 8 * ac));
    }
    vendor::co_list_init(vif.add(hostif::VIF_TX_MGMT));
    reg_wr(REG_BSSID_MASK, 0);
    if total <= 1 {
        bssid_mask();
    }
    count!(added);
    log::event("vif_add", &[idx as u32, lo, hi, total]);
    filter_by_types();
    mac_regs();
    (0, idx)
}

/// The interface's own entry behind the stations', for frames to its group.
unsafe fn group_entry(idx: u8) -> *mut u8 {
    sta_entry(vendor::STA_MAX as u8 + idx)
}

/// `mm_hw_ap_info_set`: the MAC as an access point's, its filter, the interrupts
/// that say when a beacon is due.
#[inline(never)]
pub unsafe extern "C" fn ap_mode_on() {
    reg_wr(REG_CONTROL, reg_rd(REG_CONTROL) | CONTROL_AP);
    wr32(MM_ENV as *mut u8, MM_FILTER_HOST, FILTER_AP);
    write_filter();
    rxring::hwdesc_monitor(0);
    tbtt_interrupts(true);
}

/// As a station's again.
#[inline(never)]
pub unsafe extern "C" fn ap_mode_off() {
    reg_wr(REG_CONTROL, reg_rd(REG_CONTROL) & !CONTROL_AP);
    wr32(MM_ENV as *mut u8, MM_FILTER_HOST, FILTER_STATION);
    write_filter();
    rxring::hwdesc_monitor(0);
    tbtt_interrupts(false);
}

unsafe fn tbtt_interrupts(on: bool) {
    reg_wr(REG_INT_ACK, INT_TBTT);
    let e = reg_rd(REG_INT_ENABLE);
    reg_wr(REG_INT_ENABLE, if on { e | INT_TBTT } else { e & !INT_TBTT });
}

/// `vif_mgmt_set_ap_bcn_int` for the one access point: a beacon every `tu` units
/// of 1024 µs.
pub unsafe fn beacon_interval(vif: *mut u8, tu: u32) {
    wr16(vif, V_BCN_TU, tu as u16);
    reg_wr(REG_BEACON, tu | reg_rd(REG_BEACON) & 0xffff_0000);
}

/// The first interface: the MAC's address, no address mask, TSF 0, the station
/// filter.
unsafe fn first_interface(lo: u32, hi: u32) {
    reg_wr(REG_CONTROL, reg_rd(REG_CONTROL) & !2);
    reg_wr(REG_CONTROL, reg_rd(REG_CONTROL) | 1);
    reg_wr(REG_ADDR_MASK_HIGH, 0);
    reg_wr(REG_ADDR_MASK_LOW, 0);
    reg_wr(REG_TSF_LOW, 0);
    reg_wr(REG_TSF_HIGH, 0);
    reg_wr(REG_MAC_ADDR_LOW, lo);
    reg_wr(REG_MAC_ADDR_HIGH, hi);
    reg_wr(REG_CONTROL, reg_rd(REG_CONTROL) & !0x700);
    wr32(MM_ENV as *mut u8, MM_FILTER_HOST, FILTER_STATION);
    write_filter();
    rxring::hwdesc_monitor(0);
}

/// The host's half of the RX filter by the kinds of interfaces there are:
/// stations, an access point, or none.
unsafe fn filter_by_types() {
    if first_used().is_null() {
        no_interface();
        return;
    }
    let host = if rd8(env(), ENV_AP) != 0 { FILTER_AP } else { FILTER_STATION };
    wr32(MM_ENV as *mut u8, MM_FILTER_HOST, host);
    write_filter();
    reg_wr(REG_CONTROL, reg_rd(REG_CONTROL) & !0x700);
    rxring::hwdesc_monitor(0);
}

/// No interface left: TBTT interrupts off, the filter for none, the monitor
/// descriptors, the MAC's mode bits [I].
unsafe fn no_interface() {
    reg_wr(REG_INT_ENABLE, reg_rd(REG_INT_ENABLE) & !1);
    reg_wr(REG_INT_ENABLE, reg_rd(REG_INT_ENABLE) & !2);
    wr32(MM_ENV as *mut u8, MM_FILTER_HOST, FILTER_NONE);
    write_filter();
    rxring::hwdesc_monitor(1);
    reg_wr(REG_CONTROL, (reg_rd(REG_CONTROL) & !0x1_c000) | 0x1_0000);
    reg_wr(REG_CONTROL, reg_rd(REG_CONTROL) | 0x2000);
}

/// The MAC's address and BSSID registers from the interface that matters most:
/// an active station interface before an inactive one.
unsafe fn mac_regs() {
    let mut best = first_used();
    if best.is_null() {
        return;
    }
    let mut best_rank = 0;
    let mut v = best;
    while !v.is_null() {
        let rank = if rd8(v, vif_info::ACTIVE) != 0 { 10 } else { 2 };
        if rank > best_rank {
            best_rank = rank;
            best = v;
        }
        v = next(v);
    }
    reg_wr(REG_MAC_ADDR_LOW, rd32(best, vif_info::MAC_ADDR));
    reg_wr(REG_MAC_ADDR_HIGH, rd16(best, vif_info::MAC_ADDR + 4) as u32);
    reg_wr(REG_BSSID_LOW, rd32(best, V_BSSID));
    reg_wr(REG_BSSID_HIGH, rd16(best, V_BSSID + 4) as u32);
}

/// The multiple-BSSID mask: for the first interface when it is an active
/// station interface whose AP has a non-transmitted BSSID (never with our
/// driver: `sta.rs` leaves the multi-BSSID bytes 0).
unsafe fn bssid_mask() {
    let v = first_used();
    if v.is_null() || rd8(v, vif_info::TYPE) != TYPE_STATION || rd8(v, vif_info::ACTIVE) == 0 {
        return;
    }
    let (index, max) = (rd8(v, 0x76), rd8(v, 0x77) as u32);
    if index != 0 && max <= 8 {
        reg_wr(REG_BSSID_MASK, ((1 << max) - 1) << 8);
    }
}

/// MM_REMOVE_IF_REQ `{u8 index}`.
pub unsafe fn remove(p: *const u8) {
    let idx = rd8(p as *mut u8, 0) as usize;
    if idx < vendor::VIF_MAX && registered(entry(idx)) {
        unregister(entry(idx));
    } else {
        count!(refused);
        log::event("vif_remove_refused", &[idx as u32]);
    }
}

/// `vif_mgmt_unregister`.
unsafe fn unregister(vif: *mut u8) {
    vendor::co_list_extract(env().add(ENV_USED), vif);
    if rd8(vif, vif_info::TYPE) == TYPE_AP {
        let own = rd8(vif, vif_info::INDEX);
        wr8(env(), ENV_AP, 0);
        wr8(group_entry(own), sta_info::VALID, 0);
        ap_mode_off();
        ap::end(own);
    } else {
        wr8(env(), ENV_STA, rd8(env(), ENV_STA).wrapping_sub(1));
    }
    let total = total();
    if total == 1 {
        lmac_filter(0, LMAC_OTHER_BSSID);
        let head = first_used();
        reg_wr(REG_BSSID_LOW, rd32(head, V_BSSID));
        reg_wr(REG_BSSID_HIGH, rd16(head, V_BSSID + 4) as u32);
        if rd8(env(), ENV_AP) == 0 {
            lmac_filter(0, LMAC_PROBE_REQ);
        }
    } else if total == 0 {
        lmac_filter(0, LMAC_PROBE_REQ);
        reg_wr(REG_COEX, reg_rd(REG_COEX) & !COEX_NO_VIF);
    }
    timer::clear(vif.add(V_TIMER_TBTT));
    timer::clear(vif.add(V_TIMER_BCN_TO));
    timer::clear(vif.add(V_TIMER_JUST_CONNECTED));
    hetb::forget(vif);
    reg_wr(REG_BSSID_MASK, 0);
    if total <= 1 {
        bssid_mask();
    }
    let idx = rd8(vif, vif_info::INDEX) as u32;
    core::ptr::write_bytes(vif, 0, vendor::VIF_INFO_SIZE);
    wr8(vif, vif_info::TYPE, TYPE_FREE);
    wr32(vif, V_TIMER_BCN_TO + T_CB, stray_cb());
    wr32(vif, V_TIMER_BCN_TO + T_ARG, vif as u32);
    wr8(vif, vif_info::POWER_ARG, POWER_DEFAULT);
    wr8(vif, V_POWER_2, POWER_DEFAULT);
    count!(removed);
    log::event("vif_remove", &[idx, total]);
    vendor::co_list_push_back(env().add(ENV_FREE), vif);
    filter_by_types();
    mac_regs();
}

/// MM_SET_VIF_STATE_REQ `{u16 aid, u8 active, u8 index}`.
pub unsafe fn set_state(p: *const u8) {
    let p = p as *mut u8;
    let (aid, active, idx) = (rd16(p, 0), rd8(p, 2), rd8(p, 3) as usize);
    if idx >= vendor::VIF_MAX || !registered(entry(idx)) {
        count!(refused);
        log::event("vif_state_refused", &[idx as u32, active as u32]);
        return;
    }
    let vif = entry(idx);
    let was = rd8(vif, vif_info::ACTIVE);
    wr8(vif, vif_info::ACTIVE, active);
    if rd8(vif, vif_info::TYPE) == TYPE_AP {
        if (was != 0) != (active != 0) {
            ap_state(vif, active != 0);
        }
    } else if active != 0 {
        activate(vif, aid);
    } else {
        count!(inactive);
        wr8(env(), ENV_ACTIVE, rd8(env(), ENV_ACTIVE).wrapping_sub(1));
        wr8(env(), ENV_ACTIVE_STA, rd8(env(), ENV_ACTIVE_STA).wrapping_sub(1));
        timer::clear(vif.add(V_TIMER_TBTT));
        hetb::off();
        log::event("vif_inactive", &[idx as u32]);
        wr8(vif, V_ARP, 0);
        wr32(vif, V_ARP_ADDR, 0);
    }
    if rd8(env(), ENV_ACTIVE) == 0 {
        reg_wr(REG_MODEM_IDLE, reg_rd(REG_MODEM_IDLE) | MODEM_IDLE);
    }
    mac_regs();
}

/// A station interface becomes active: its AP station's AID, the MAC's AID
/// register, HE, the AP's EDCA and the A-MPDU durations.
unsafe fn activate(vif: *mut u8, aid: u16) {
    count!(active);
    wr8(env(), ENV_ACTIVE, rd8(env(), ENV_ACTIVE).wrapping_add(1));
    wr8(env(), ENV_ACTIVE_STA, rd8(env(), ENV_ACTIVE_STA).wrapping_add(1));
    let ap = rd8(vif, vif_info::AP_STA_IDX);
    // the vendor's wrote into a station entry that is not there
    let sta = if (ap as usize) < vendor::STA_MAX { sta_entry(ap) } else { core::ptr::null_mut() };
    if sta.is_null() {
        count!(refused);
        log::event("vif_active_no_ap", &[ap as u32]);
    } else {
        wr16(sta, S_AID, aid);
    }
    reg_wr(REG_BSSID_MASK, 0);
    if total() <= 1 {
        bssid_mask();
    }
    log::event("vif_active", &[rd8(vif, vif_info::INDEX) as u32, aid as u32, ap as u32]);
    reg_wr(REG_AID, (reg_rd(REG_AID) & 0xffff) | (aid as u32) << 16);
    if !sta.is_null()
        && reg_rd(REG_VERSION_1) & VERSION_1_HE != 0
        && phy::he_supported()
        && rd32(sta, S_FLAGS) & S_HE != 0
    {
        phy::set_aid(aid as u32);
        hetb::choose();
        log::event("vif_he", &[aid as u32]);
        hetb::on();
    }
    if !sta.is_null() {
        let ppm = rd16(MM_ENV as *mut u8, MM_LP_CLK_PPM) as u32;
        let drift = rd32(sta, S_BCN_INT).wrapping_mul(ppm + 20) / 1_000_000;
        wr16(sta, S_BCN_DRIFT, drift as u16);
    }
    wr16(vif, V_LISTEN, 0);
    wr8(vif, V_NO_GROUP_WAIT, 0);
    wr8(vif, V_94, 0);
    wr8(vif, V_BCN_LOSS, 0);
    wr32(vif, V_BCN_CRC, 0);
    wr32(vif, V_FLAGS, rd32(vif, V_FLAGS) | 1);
    wr32(vif, V_BCN_TIME, reg_rd(vendor::REG_TIME));
    crate::chan::bcn_detect_start(vif);
    edca(vif);
    ampdu_durations();
}

/// The access point's interface goes on the air, or off it.
unsafe fn ap_state(vif: *mut u8, on: bool) {
    log::event("vif_ap", &[rd8(vif, vif_info::INDEX) as u32, on as u32]);
    let n = rd8(env(), ENV_ACTIVE);
    wr8(env(), ENV_ACTIVE, if on { n.wrapping_add(1) } else { n.wrapping_sub(1) });
    let null_cts = reg_rd(REG_COEX_NULLCTS) >> 31 != 0;
    if rd8(vif, V_BSS_CHAN) == 0 {
        // on 2.4 GHz: the Bluetooth side hears where we are
        if on {
            count!(active);
            bt_channel(rd8(vif, V_BSS_CHAN + 1) as u32 | rd16(vif, V_BSS_CHAN + 4) as u32 | 1 << 31);
            reg_wr(REG_COEX, reg_rd(REG_COEX) | COEX_AP);
            if null_cts {
                reg_wr(REG_0420, reg_rd(REG_0420) & 0xffff | 0x0bb8_0000);
                reg_wr(REG_0434, reg_rd(REG_0434) & !(1 << 31));
            }
        } else {
            count!(inactive);
            bt_channel(0);
            reg_wr(REG_COEX, reg_rd(REG_COEX) & !COEX_AP);
            if null_cts {
                reg_wr(REG_0434, reg_rd(REG_0434) | 1 << 31);
                reg_wr(REG_0420, reg_rd(REG_0420) & 0xffff | 0x05dc_0000);
            }
        }
    }
    tbtt_interrupts(on);
    if on {
        edca(vif);
        ampdu_durations();
    } else {
        reg_wr(REG_BEACON, reg_rd(REG_BEACON) & 0xffff_0000);
        lmac_filter(0, LMAC_OTHER_BSSID);
    }
}

unsafe fn bt_channel(word: u32) {
    reg_wr(REG_BT_CHANNEL, word);
    reg_wr(REG_BT_BELL, 0x0100_0000);
}

/// The EDCA registers from the interface's words.
unsafe fn edca(vif: *mut u8) {
    for ac in 0..4 {
        reg_wr(REG_EDCA + 4 * ac, rd32(vif, V_EDCA + 4 * ac));
    }
}

/// What a new interface has for `ac` until the host says otherwise: the
/// default, or the configuration's word where it is not 0 (for BE one
/// without AIFSN and CW replaces only the TXOP: the image has 10 ms there).
/// The vendor's put the configuration's word over the host's too; ours takes
/// what the access point asks for.
unsafe fn edca_default(ac: usize) -> u32 {
    let own = EDCA_DEFAULT[ac & 3];
    let ovr = CFG_EDCA_OVERRIDE as *mut u8;
    let o = rd32(ovr, 4 * ac);
    if o == 0 {
        own
    } else if ac == 1 && o & 0xfff == 0 {
        o | (own & 0xfff)
    } else {
        o
    }
}

/// MM_SET_EDCA_REQ `{u32 word (AIFSN, CWmin, CWmax, TXOP), bool U-APSD, u8 ac
/// (BK, BE, VI, VO), u8 index}`: the interface's word; on an active one the
/// register and the A-MPDU durations too. The driver sends the access point's
/// WMM parameters (mac80211's `conf_tx`). False: refused (no such interface or
/// access category).
pub unsafe fn set_edca(p: *const u8) -> bool {
    let p = p as *mut u8;
    let (word, ac, idx) = (rd32(p, 0), rd8(p, 5) as usize, rd8(p, 6) as usize);
    if ac >= 4 || idx >= vendor::VIF_MAX {
        log::event("vif_edca_refused", &[idx as u32, ac as u32]);
        return false;
    }
    let vif = entry(idx);
    wr32(vif, V_EDCA + 4 * ac, word);
    if rd8(vif, vif_info::ACTIVE) != 0 {
        reg_wr(REG_EDCA + 4 * ac, word);
        ampdu_durations();
    }
    true
}

/// The A-MPDU durations by access category: the TXOP of the EDCA register (32
/// µs units), the limit where it is 0 or longer. VO's twice.
pub unsafe fn ampdu_durations() {
    let limit = if rd8(CFG_AMPDU_SHORT as *mut u8, 0) != 0 { AMPDU_TXOP_SHORT } else { AMPDU_TXOP_MAX };
    let m = MM_ENV as *mut u8;
    for ac in 0..4 {
        let txop = (reg_rd(REG_EDCA + 4 * ac) >> 12) & 0xffff;
        let d = if txop == 0 || txop > limit { limit } else { txop };
        wr16(m, MM_AMPDU_TXOP + 2 * ac, d as u16);
        if ac == 3 {
            wr16(m, MM_AMPDU_TXOP + 8, d as u16);
        }
    }
}
