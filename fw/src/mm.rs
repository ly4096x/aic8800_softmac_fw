// SPDX-License-Identifier: MIT
//! MM, the lower MAC's management task (task 0): its messages.
//!
//! The task's handler table has the 28 messages that run in our use
//! (the driver's start-up, mac80211's interface, station, filter, BSSID,
//! Block Ack and channel messages, our own `ba.rs`, MM's two internal ones;
//! SET_BASIC_RATES, SET_EDCA and SET_SLOTTIME); the 32 that nobody sends here
//! have no handler (the kernel logs and frees such a message,
//! `kernel::task_schedule`). Counted by message (the kernel calls `count`):
//! `tools/exp-smac.sh mm`.
//!
//! The configuration messages (those that need the MAC idle) are done
//! by `hw_config` (the vendor's `mm_hw_config_handler`): with MM active the
//! MAC is asked to go idle, its state and MM's are kept, and the message waits
//! (status 2) until the MAC's idle interrupt has made MM idle and the kernel
//! hands it over again; then the message is done and the MAC is given its old
//! state back as its next one, MM its old state. SET_FILTER, SET_BSSID,
//! SET_BEACON_INT, SET_BASIC_RATES, SET_SLOTTIME and BA_ADD are done here, the
//! interface messages in `vif`, CHAN_CTXT_UPDATE in `chan`. Unlike the
//! vendor's: SET_BEACON_INT for anything but a station interface with its AP
//! station is refused (the vendor's wrote into the host's packet memory
//! without the station); the internal "move the TSF" message (0x9a, of the P2P
//! absence code, which nothing of ours starts) and unknown ones are logged and
//! dropped (the vendor's asserted at an unknown one); a message arriving with
//! the MAC not idle where it must be is logged (asserted).

//!
//! Here, too: START, VERSION, STA_ADD, STA_DEL, SET_EDCA, BA_DEL,
//! CHAN_CTXT_UNLINK and the forced idle; what they do to the PHY, the channel
//! contexts and the stations is in `phy`, `chan` and `stamgmt`. Unlike the
//! vendor's: a message in a state its handler does not expect is logged (the
//! vendor's asserted), and BA_DEL, SET_EDCA check their indices.

//!
//! And MM_RESET and `mm_init` (`reset`, `init`), with `mm_env`, the interfaces'
//! and the stations' initialisation.
//!
//! The initialisers of traffic detection, power save, P2P, scan, beacons
//! and the DMA lists are gone (nothing that runs reads what they set);
//! SET_COEX, SET_STACK_START and GET_FW_VERSION are ours; the TX power
//! messages as well; SET_RF_CALIB is `rfcal`'s.

use crate::mem::{rd16, rd32, rd8, reg_rd, reg_wr, vendor_critical, wr16, wr32, wr8};
use crate::proto::MsgHandler;
use crate::vendor::{self, vif_info};
use crate::{cca, chan, config, efuse, hostmsg, kernel, log, machw, phy, rfcal, rxring, stamgmt, timer, tx, txreset, vif};

/// A handler's status: done (the message is freed), saved until MM's state
/// changes.
const DONE: u32 = 0;
const SAVED: u32 = 2;
/// MM's states.
const MM_IDLE: u32 = 0;
const MM_ACTIVE: u32 = 1;
const MM_GOING_TO_IDLE: u32 = 2;
/// `mm_env`: the host's and the lower MAC's halves of the RX filter, the
/// MM state and MAC state kept on the way to idle, the basic rates by band.
const MM_ENV: usize = 0x0019_0fa8;
const ENV_FILTER_HOST: usize = 0x00;
const ENV_FILTER_LMAC: usize = 0x04;
const ENV_KEPT_MM_STATE: usize = 0x12;
const ENV_KEPT_MAC_STATE: usize = 0x13;
const ENV_BASIC_RATES: usize = 0x14;
/// `vif_mgmt_env`: station interfaces, access point interfaces.
const VIF_STA_COUNT: usize = 0x0018_fb01;
const VIF_AP_COUNT: usize = 0x0018_fb02;
/// The channel contexts' environment: the current context; a context's band.
const CHAN_CURRENT: usize = 0x0019_1888;
const CTX_BAND: usize = 4;
/// The MAC's registers: state (bits 0-3 now, 4-7 next), RX filter, BSSID
/// (low four bytes, high two), basic rates, slot time and its clock, the
/// BlockAck bitmap reset (bit 7).
const REG_MAC_STATE: usize = 0x4032_0038;
const REG_RX_FILTER: usize = 0x4032_0060;
const REG_BSSID_LOW: usize = 0x4032_0020;
const REG_BSSID_HIGH: usize = 0x4032_0024;
const REG_BASIC_RATES: usize = 0x4032_00dc;
const REG_SLOT_CLOCK: usize = 0x4032_00e4;
const REG_SLOT_TIME: usize = 0x4032_00e8;
const REG_BA_RESET: usize = 0x4032_0054;
const BA_RESET: u32 = 0x80;
/// Basic rates 36, 48 and 54 Mbit/s (kept only when there are no others).
const RATES_HIGH: u32 = 0xe00;
/// The A-MPDU frame count limit of each access category.
const AC_COUNT_LIMIT: usize = 0x0018_2390;
/// An interface entry: its BSSID (the one `MM_SET_BSSID` gives; `bss_info`
/// has another copy); a station entry: the beacon interval (µs).
const VIF_BSSID: usize = 0x40;
const STA_BCN_INT: usize = 0x08;
/// A station entry: per TID (6 bytes apart) the A-MPDU frame count `txagg`
/// uses, and the agreement's buffer size.
const STA_BA_COUNT: usize = 0x162;
const STA_BA_BUFSZ: usize = 0x164;
const NO_AP: u8 = 0xff;

/// The configuration messages, by what was done (`tools/exp-smac.sh mm`'s
/// second line): deferred to go idle, done, refused or dropped, the MAC not
/// idle where it had to be.
#[repr(C)]
struct HwSeen {
    deferred: u32,
    done: u32,
    refused: u32,
    not_idle: u32,
}

#[used]
static mut HW_SEEN: HwSeen = HwSeen { deferred: 0, done: 0, refused: 0, not_idle: 0 };

macro_rules! hw_count {
    ($field:ident) => {
        let s = &raw mut HW_SEEN;
        (*s).$field = (*s).$field.wrapping_add(1);
    };
}

/// `mm_no_idle_start`: a beacon is with the MAC, which may not go idle until it
/// is out; what needs it idle waits (`SAVED`). A request on its way is taken
/// back.
#[inline(never)]
pub unsafe extern "C" fn no_idle_start() {
    if vendor::ke_state_get(TASK_MM) == MM_GOING_TO_IDLE {
        reg_wr(REG_MAC_STATE, MAC_NEXT_ACTIVE);
        vendor_critical(|| {
            kernel::evt_clear(EVT_IDLE);
            if reg_rd(REG_INT_STATUS) & INT_IDLE != 0 {
                reg_wr(REG_INT_ACK, INT_IDLE);
            }
        });
    }
    vendor::ke_state_set(TASK_MM, MM_NO_IDLE);
}

/// `mm_no_idle_stop`: it is out.
#[inline(never)]
pub unsafe extern "C" fn no_idle_stop() {
    if vendor::ke_state_get(TASK_MM) == MM_NO_IDLE {
        vendor::ke_state_set(TASK_MM, MM_ACTIVE);
    }
}

/// The confirm of `id` with no parameters, back to who sent it.
unsafe fn confirm(id: u32, dest: u32, src: u32) {
    vendor::ke_msg_send_basic(id + 1, src, dest);
}

/// `mm_hw_config_handler`.
unsafe extern "C" fn hw_config(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let state = vendor::ke_state_get(dest);
    if state != MM_IDLE {
        if state != MM_ACTIVE {
            return SAVED;
        }
        hw_count!(deferred);
        let env = MM_ENV as *mut u8;
        wr8(env, ENV_KEPT_MAC_STATE, (reg_rd(REG_MAC_STATE) & 0xf) as u8);
        wr8(env, ENV_KEPT_MM_STATE, state as u8);
        machw::idle_req();
        vendor::ke_state_set(dest, MM_GOING_TO_IDLE);
        return SAVED;
    }
    if reg_rd(REG_MAC_STATE) & 0xf != 0 {
        hw_count!(not_idle);
        log::event("mm_hw_config_not_idle", &[id, reg_rd(REG_MAC_STATE)]);
    }
    let p = param.cast::<u8>();
    hw_count!(done);
    match id {
        0x06 => vif::add(p, dest, src),
        0x08 => {
            vif::remove(p);
            confirm(id, dest, src);
        }
        0x0e => {
            set_filter(p);
            confirm(id, dest, src);
        }
        0x14 => {
            if !set_beacon_int(p) {
                hw_count!(refused);
            }
            confirm(id, dest, src);
        }
        0x16 => {
            set_basic_rates(p);
            confirm(id, dest, src);
        }
        0x18 => {
            set_bssid(p);
            confirm(id, dest, src);
        }
        0x1e => {
            vif::set_state(p);
            confirm(id, dest, src);
        }
        0x20 => {
            set_slottime(p);
            confirm(id, dest, src);
        }
        0x28 => ba_add(p, dest, src),
        0x3b => {
            chan::update(param.cast());
            confirm(id, dest, src);
        }
        _ => {
            hw_count!(refused);
            log::event("mm_hw_config_dropped", &[id, src]);
        }
    }
    back(dest, DONE)
}

/// The end of a configuration message: the MAC's old state as its next one,
/// MM's old state.
unsafe fn back(dest: u32, status: u32) -> u32 {
    let env = MM_ENV as *mut u8;
    reg_wr(REG_MAC_STATE, ((rd8(env, ENV_KEPT_MAC_STATE) as u32) << 4) & 0xff);
    vendor::ke_state_set(dest, rd8(env, ENV_KEPT_MM_STATE) as u32);
    status
}

/// MM_SET_FILTER_REQ `{u32 filter}`: the host's half of the RX filter.
unsafe fn set_filter(p: *const u8) {
    let env = MM_ENV as *mut u8;
    let host = rd32(p as *mut u8, 0);
    wr32(env, ENV_FILTER_HOST, host);
    reg_wr(REG_RX_FILTER, host | rd32(env, ENV_FILTER_LMAC));
}

/// MM_SET_BSSID_REQ `{mac[6], u8 vif}`: the interface's BSSID; the MAC's
/// when it has exactly one interface.
unsafe fn set_bssid(p: *const u8) {
    let idx = rd8(p as *mut u8, 6) as usize;
    if idx < vendor::VIF_MAX {
        let vif = (vendor::VIF_INFO_TAB + idx * vendor::VIF_INFO_SIZE) as *mut u8;
        crate::mem::copy(vif.add(VIF_BSSID), p, 6);
    }
    if rd8(VIF_STA_COUNT as *mut u8, 0) as u32 + rd8(VIF_AP_COUNT as *mut u8, 0) as u32 == 1 {
        reg_wr(REG_BSSID_LOW, rd32(p as *mut u8, 0));
        reg_wr(REG_BSSID_HIGH, rd16(p as *mut u8, 4) as u32);
    }
}

/// MM_SET_BEACON_INT_REQ `{u16 TU, u8 vif}`: a station interface's AP
/// station gets the interval (µs), an access point interface's own beacons. False:
/// refused (no such interface, or a station's without its AP station yet).
unsafe fn set_beacon_int(p: *const u8) -> bool {
    let tu = rd16(p as *mut u8, 0) as u32;
    let idx = rd8(p as *mut u8, 2) as usize;
    if idx >= vendor::VIF_MAX {
        return false;
    }
    let vif = (vendor::VIF_INFO_TAB + idx * vendor::VIF_INFO_SIZE) as *mut u8;
    if rd8(vif, vif_info::TYPE) == 2 {
        vif::beacon_interval(vif, tu);
        return true;
    }
    let ap = rd8(vif, vif_info::AP_STA_IDX);
    if rd8(vif, vif_info::TYPE) != 0 || ap == NO_AP || ap as usize >= vendor::STA_MAX {
        log::event("mm_beacon_int_refused", &[idx as u32, rd8(vif, vif_info::TYPE) as u32, ap as u32, tu]);
        return false;
    }
    let sta = (vendor::STA_INFO_TAB + ap as usize * vendor::STA_INFO_SIZE) as *mut u8;
    wr32(sta, STA_BCN_INT, tu << 10);
    true
}

/// MM_SET_BASIC_RATES_REQ `{u32 rates, u8 band (at +5)}`: kept for the band
/// (36/48/54 Mbit/s only when nothing else is basic); the MAC's when the
/// current channel is on that band.
unsafe fn set_basic_rates(p: *const u8) {
    let rates = rd32(p as *mut u8, 0);
    let band = rd8(p as *mut u8, 5) as usize;
    let low = rates & !RATES_HIGH;
    let kept = if low != 0 { low } else { rates };
    let env = MM_ENV as *mut u8;
    wr32(env, ENV_BASIC_RATES + 4 * band, kept);
    let ctx = rd32(CHAN_CURRENT as *mut u8, 0) as *mut u8;
    if !ctx.is_null() && rd8(ctx, CTX_BAND) as usize == band {
        reg_wr(REG_BASIC_RATES, kept);
    }
}

/// MM_SET_SLOTTIME_REQ `{u8 µs}`: the slot time, and in the MAC's clock.
unsafe fn set_slottime(p: *const u8) {
    let slot = rd8(p as *mut u8, 0) as u32;
    let clock = reg_rd(REG_SLOT_CLOCK) & 0xff;
    reg_wr(REG_SLOT_TIME, slot | (slot * clock) << 8);
}

/// MM_BA_ADD_REQ `{u8 type (0 TX, 1 RX), u8 sta, u8 tid, pad, u16 bufsz,
/// u16 ssn}` -> `{sta, tid, status}`. TX: the A-MPDU frame count for the
/// TID (`txagg`'s), from the buffer size and the access category's limit;
/// RX: the hardware's BlockAck bitmap reset (no reordering here: the host's).
unsafe fn ba_add(p: *const u8, dest: u32, src: u32) {
    let p = p as *mut u8;
    let (kind, sta_idx, tid) = (rd8(p, 0), rd8(p, 1) as usize, rd8(p, 2) as usize);
    let bufsz = rd16(p, 4) as u32;
    let mut status = 0u8;
    if kind == 0 {
        if sta_idx < vendor::STA_MAX && tid < 8 {
            let ac = vendor::TID_TO_AC[tid] as usize;
            let limit = rd32(AC_COUNT_LIMIT as *mut u8, 4 * ac);
            let count = if bufsz < limit {
                bufsz >> 1
            } else if bufsz <= 64 {
                limit / 2
            } else {
                limit
            };
            log::event("mm_ba_add", &[sta_idx as u32, tid as u32, bufsz, count]);
            let sta = (vendor::STA_INFO_TAB + sta_idx * vendor::STA_INFO_SIZE) as *mut u8;
            wr16(sta, STA_BA_COUNT + 6 * tid, count as u16);
            wr16(sta, STA_BA_BUFSZ + 6 * tid, bufsz as u16);
        } else {
            status = 1;
        }
    } else {
        reg_wr(REG_BA_RESET, reg_rd(REG_BA_RESET) | BA_RESET);
    }
    let c = vendor::ke_msg_alloc(vendor::MM_BA_ADD_CFM, src, dest, 3);
    wr8(c, 0, sta_idx as u8);
    wr8(c, 1, tid as u8);
    wr8(c, 2, status);
    hostmsg::ke_msg_send(c);
}

/// Confirms and the states beyond those above (HOST_BYPASSED: the forced
/// idle's callback runs with the MAC idle).
const MM_START_CFM: u32 = 0x03;
const MM_VERSION_CFM: u32 = 0x05;
const MM_STA_ADD_CFM: u32 = 0x0b;
const MM_STA_DEL_CFM: u32 = 0x0d;
const MM_SET_EDCA_CFM: u32 = 0x1b;
const MM_CHAN_CTXT_UNLINK_CFM: u32 = 0x3a;
const MM_HOST_BYPASSED: u32 = 3;
/// [I: the reference's MM_NO_IDLE; the vendor's asserted a forced idle in it]
const MM_NO_IDLE: u32 = 4;
/// The task of MM itself, and the first task of the host's.
const TASK_MM: u32 = 0;
const TASK_FIRST_HOST: u32 = 13;
/// MAC state register: "active" as the next state.
const MAC_NEXT_ACTIVE: u32 = 0x30;
/// `mm_env.lp_clk_accuracy` (ppm); MM_START_REQ's copy of it.
const ENV_LP_CLK_PPM: usize = 0x1c;
const START_LP_CLK_PPM: usize = 0x44;
/// The channel MM_START sets: 2.4 GHz, 20 MHz, 2484 MHz (the reference
/// has 2412), as `struct mac_chan_op` (10 bytes).
const START_CHAN_FREQ: u16 = 2484;
/// MM_VERSION_CFM: the firmware's version (6.9.1.1), the MAC's two version
/// registers, the PHY's two, the features the vendor's always has, 32
/// stations, 4 interfaces.
const FW_VERSION: u32 = 0x0609_0101;
const REG_MAC_VERSION_1: usize = 0x4032_0004;
const REG_MAC_VERSION_2: usize = 0x4032_0008;
const REG_PHY_VERSION_1: usize = 0x4033_0000;
const REG_PHY_VERSION_2: usize = 0x4033_003c;
const REG_PHY_CHAINS: usize = 0x4034_1424;
const FEATURES: u32 = 0x0100_21d7 | 0x0060_0000;
/// A station entry: per TID (12 bytes apart) the TX and RX Block Ack
/// agreement indices (0x21: none), `ba.rs`'s.
const STA_BA_RX_IDX: usize = 0x1c4;
const STA_BA_TX_IDX: usize = 0x1c5;
const BA_NONE: u8 = 0x21;

/// MM_RESET_REQ's confirm; the MAC register it keeps across a reset [I]; the
/// "resume from deep sleep" byte (MM then leaves the MAC's initialisation
/// out); `mm_env`'s size, its "host idle" byte and its timer's callback; the
/// host's half of the RX filter with no interface.
const MM_RESET_CFM: u32 = 0x01;
const MM_SET_COEX_CFM: u32 = 0x66;
const MM_SET_RF_CALIB_CFM: u32 = 0x6a;
const MM_SET_TXPWR_IDX_LVL_REQ: u32 = 0x77;
const MM_SET_TXPWR_LVL_ADJ_REQ: u32 = 0x89;
/// The kernel event of the MAC going idle, and its interrupt.
const EVT_IDLE: u32 = 1 << 25;
const REG_INT_STATUS: usize = 0x4032_806c;
const REG_INT_ACK: usize = 0x4032_8070;
const INT_IDLE: u32 = 1 << 2;
const MM_SET_STACK_START_CFM: u32 = 0x7c;
const MM_GET_MAC_ADDR_CFM: u32 = 0x74;
const MM_GET_FW_VERSION_CFM: u32 = 0x81;
const REG_RESET_KEEP: usize = 0x4032_0510;
const ENV_SIZE: usize = 0x34;
const ENV_HOST_IDLE: usize = 0x1f;
const ENV_TIMER_CB: usize = 0x24;
const FILTER_NONE: u32 = 0x7fff_ffde;

/// What GET_FW_VERSION answers.
const FW_VERSION_TEXT: &[u8] = b"aicfw-rs on macsw 6.9.1.1";
/// SET_COEX: "coexistence is in the image's configuration", "it is on" (and
/// two bytes on, the periodic timer's flag), its registers.
const CFG_COEX: usize = crate::data::place!(config.coex);
const COEX_ON: usize = 0x0018_2978;
const REG_COEX: usize = 0x4034_50e0;
const REG_CLOCKS: usize = 0x4050_0038;
const REG_COEX_NULLCTS: usize = 0x4034_3048;
const REG_COEX_SLOTS: usize = 0x4060_00f4;
/// SET_STACK_START: the configuration's log flags (u16) and "the chip does
/// 5 GHz".
const CFG_LOG_FLAGS: usize = crate::data::place!(config.trace_mask);
const CFG_5GHZ: usize = crate::data::place!(config.five_ghz);

/// `mm_init` (at start-up from the vendor's initialisation, and from
/// MM_RESET): MM's state, the interfaces, the stations, the TX and RX paths,
/// the timers and the MAC ours; the PHY's gain structure the vendor's.
pub unsafe extern "C" fn init() {
    machw::init();
    env_init();
    vif::init();
    stamgmt::init();
    txreset::init();
    rxring::init();
    timer::init_list();
    crate::power::init();
    crate::ap::init();
    chan::init();
    cca::init();
    machw::defaults();
}

/// `mm_env`: cleared, the filter for no interface, the host idle, the A-MPDU
/// durations from the EDCA registers; its timer's callback ours (only P2P's
/// absence code armed it, for the TSF move, 0x9a).
unsafe fn env_init() {
    let env = MM_ENV as *mut u8;
    core::ptr::write_bytes(env, 0, ENV_SIZE);
    wr32(env, ENV_FILTER_HOST, FILTER_NONE);
    wr8(env, ENV_HOST_IDLE, 1);
    if reg_rd(REG_MAC_STATE) & 0xf != 0 {
        hw_count!(not_idle);
        log::event("mm_init_not_idle", &[reg_rd(REG_MAC_STATE)]);
    }
    reg_wr(REG_RX_FILTER, FILTER_NONE);
    vif::ampdu_durations();
    wr32(env, ENV_TIMER_CB, env_timer as *const () as usize as u32);
}

/// `mm_env`'s timer: nothing that runs arms it.
unsafe extern "C" fn env_timer(_env: *mut u8) {
    log::event("mm_env_timer", &[]);
}

/// MM_RESET_REQ: with interrupts masked, the MAC stopped (the PHY has nothing to stop), the
/// kernel's timers dropped, the configuration, the TX path and MM initialised anew (one MAC
/// register kept); the confirm; MM IDLE.
unsafe extern "C" fn reset(_id: u32, _param: *const u32, dest: u32, src: u32) -> u32 {
    vendor_critical(|| {
        let kept = reg_rd(REG_RESET_KEEP);
        machw::stop();
        config::init();
        txreset::reset();
        init();
        reg_wr(REG_RESET_KEEP, kept);
    });
    vendor::ke_msg_send_basic(MM_RESET_CFM, src, dest);
    vendor::ke_state_set(TASK_MM, MM_IDLE);
    DONE
}

/// MM_START_REQ `{phy_cfg[0x40], u32 uapsd_timeout, u16 lp_clk_accuracy}`: the
/// PHY from the host's configuration, a first channel, TX power 15 dBm for the
/// frames the MAC makes itself, the clock accuracy, the TX timeouts' defaults;
/// the confirm to a host task; then the MAC is made active and sent to idle at
/// once (MM GOING_TO_IDLE).
unsafe extern "C" fn start(_id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let p = param as *mut u8;
    let state = vendor::ke_state_get(dest);
    if state != MM_IDLE {
        log::event("mm_start_not_idle", &[state]);
    }
    // (its `phy_cfg` is for another PHY: the vendor's kept a copy nobody read)
    phy::modem_start();
    let mut chan = [0u8; 10];
    chan[2..4].copy_from_slice(&START_CHAN_FREQ.to_le_bytes());
    chan[4..6].copy_from_slice(&START_CHAN_FREQ.to_le_bytes());
    phy::set_channel(chan.as_ptr(), 0);
    phy::own_frames_power(15);
    wr16(MM_ENV as *mut u8, ENV_LP_CLK_PPM, rd16(p, START_LP_CLK_PPM));
    let defaults = [0u32; 6];
    txreset::timeouts(defaults.as_ptr());
    if src & 0xff >= TASK_FIRST_HOST {
        vendor::ke_msg_send_basic(MM_START_CFM, src, dest);
    }
    active();
    machw::idle_req();
    vendor::ke_state_set(dest, MM_GOING_TO_IDLE);
    DONE
}

/// `mm_active`: the MAC active as its next state, MM ACTIVE.
pub unsafe fn active() {
    reg_wr(REG_MAC_STATE, MAC_NEXT_ACTIVE);
    vendor::ke_state_set(TASK_MM, MM_ACTIVE);
}

/// The chip does 5 GHz (and the efuse does not forbid it).
pub unsafe fn has_5ghz() -> bool {
    rd8(CFG_5GHZ as *mut u8, 0) != 0
}

/// MM_SET_RF_CALIB_REQ: the request says nothing `rfcal` does not know; the
/// confirm's four words were addresses of the vendor's tables.
unsafe extern "C" fn set_rf_calib(_id: u32, _param: *const u32, dest: u32, src: u32) -> u32 {
    let c = vendor::ke_msg_alloc(MM_SET_RF_CALIB_CFM, src, dest, 0x10);
    rfcal::run();
    hostmsg::ke_msg_send(c);
    DONE
}

/// MM_VERSION_REQ.
unsafe extern "C" fn version(_id: u32, _param: *const u32, dest: u32, src: u32) -> u32 {
    let c = vendor::ke_msg_alloc(MM_VERSION_CFM, src, dest, 0x1c);
    let mac = reg_rd(REG_MAC_VERSION_1);
    let phy = reg_rd(REG_PHY_VERSION_1);
    wr32(c, 0, FW_VERSION);
    wr32(c, 4, mac);
    wr32(c, 8, reg_rd(REG_MAC_VERSION_2));
    wr32(c, 0xc, phy);
    wr32(c, 0x10, reg_rd(REG_PHY_VERSION_2));
    // (a PHY capability, always answers 1: 0x200)
    let mut f = FEATURES | 0x200;
    if mac & 1 << 17 != 0 {
        if phy & 1 << 28 != 0 {
            f |= 0x400;
        }
        if phy & 1 << 30 != 0 {
            f |= 0x4000;
        }
    }
    if mac & 1 << 13 != 0 {
        f |= 0x1000;
    }
    if mac & 1 << 15 != 0 && phy & 1 << 21 != 0 {
        f |= 0x80_0000;
    }
    if reg_rd(REG_PHY_CHAINS) > 1 {
        f |= 0x8_0000;
    }
    wr32(c, 0x14, f);
    log::event("mm_version", &[mac, phy, reg_rd(REG_PHY_CHAINS), f]);
    wr16(c, 0x18, vendor::STA_MAX as u16);
    wr8(c, 0x1a, vendor::VIF_MAX as u8);
    hostmsg::ke_msg_send(c);
    DONE
}

/// MM_SET_COEX_REQ `{u8 bt_on, u8 disable_coexnull, u8 enable_nullcts, u8
/// enable_periodic_timer, u8 set_timeslot, u32 timeslot[2]}`: coexistence with
/// Bluetooth in the MAC (0x403450e0 bit 25) and in the clocks (0x40500038 bit
/// 4 [I]), when the host asks and the configuration has it; the periodic timer
/// (bit 11) off whatever is asked, as in the vendor's; Null or CTS for the
/// requests [I]; the arbiter's time slots.
pub unsafe extern "C" fn set_coex(_id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let p = param as *mut u8;
    let on = rd8(p, 0) != 0 && rd8(CFG_COEX as *mut u8, 0) != 0;
    let bit = |reg: usize, bit: u32, set: bool| {
        let v = reg_rd(reg) & !bit;
        reg_wr(reg, if set { v | bit } else { v });
    };
    wr8(COEX_ON as *mut u8, 0, on as u8);
    bit(REG_COEX, 1 << 25, on);
    bit(REG_CLOCKS, 1 << 4, on);
    bit(REG_COEX, 1 << 11, false);
    wr8(COEX_ON as *mut u8, 2, 0);
    bit(REG_COEX_NULLCTS, 1 << 31, rd8(p, 2) != 0);
    if rd8(p, 4) != 0 {
        reg_wr(REG_COEX_SLOTS, rd32(p, 8));
        reg_wr(REG_COEX_SLOTS + 4, reg_rd(REG_COEX_SLOTS + 4) & 0xf_ffff);
        reg_wr(REG_COEX_SLOTS + 4, reg_rd(REG_COEX_SLOTS + 4) | rd32(p, 12) << 20);
    }
    vendor::ke_msg_send_basic(MM_SET_COEX_CFM, src, dest);
    DONE
}

/// The TX power's tables from the host: MM_SET_TXPWR_IDX_LVL_REQ (69 bytes,
/// the levels), MM_SET_TXPWR_LVL_ADJ_REQ (10 bytes, the adjustments),
/// MM_SET_TXPWR_OFST_REQ (28 bytes, the offsets: only with its first byte set,
/// and over offsets the efuse has given only when the configuration says so).
pub unsafe extern "C" fn set_tx_power(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let p = param as *const u8;
    let (to, len) = match id {
        MM_SET_TXPWR_IDX_LVL_REQ => (phy::LEVELS_VALID, 69),
        MM_SET_TXPWR_LVL_ADJ_REQ => (phy::ADJUST, 10),
        _ => (phy::OFFSETS_VALID, 28),
    };
    let from_efuse = rd8(phy::EFUSE_OFFSETS as *mut u8, 0) & 1 != 0;
    let over_efuse = rd8(phy::CFG_OVER_EFUSE as *mut u8, 0) & 1 != 0;
    if to != phy::OFFSETS_VALID || p.read() != 0 && (!from_efuse || over_efuse) {
        for i in 0..len {
            wr8(to as *mut u8, i, p.add(i).read());
        }
    }
    tx::power_changed();
    vendor::ke_msg_send_basic(id + 1, src, dest);
    DONE
}

/// The MAC has gone idle after `hw_config` asked it to (event 25): MM is idle,
/// which brings the messages back that waited for it.
pub unsafe extern "C" fn idle_evt(_: u32) {
    kernel::evt_clear(EVT_IDLE);
    vendor::ke_state_set(TASK_MM, MM_IDLE);
}

/// MM_SET_STACK_START_REQ `{u8 start, u8 use the efuse's, u8 vendor_info, u8
/// trace}` -> `{u8 5 GHz, u8 the efuse's vendor_info}`: the low-power level (0
/// while the driver runs, 3 after; the image starts with 3), and whether the
/// chip does 5 GHz: bit 5 of the vendor information (the efuse's or the
/// host's), unless the efuse forbids it.
pub unsafe extern "C" fn set_stack_start(_id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let p = param as *mut u8;
    let c = vendor::ke_msg_alloc(MM_SET_STACK_START_CFM, src, dest, 2);
    let start = rd8(p, 0) != 0;
    wr8(vendor::hostif::LOW_POWER as *mut u8, 0, if start { 0 } else { 3 });
    let fused = efuse::vendor_info();
    let info = if rd8(p, 1) != 0 { fused } else { rd8(p, 2) };
    let five = info >> 5 & 1 != 0 && !efuse::no_5ghz();
    wr8(CFG_5GHZ as *mut u8, 0, five as u8);
    if start && rd8(p, 3) != 0 {
        let w = CFG_LOG_FLAGS as *mut u8;
        wr16(w, 0, rd16(w, 0) | 0x4000);
    }
    log::event("stack_start", &[start as u32, info as u32, fused as u32, five as u32]);
    wr8(c, 0, five as u8);
    wr8(c, 1, fused);
    hostmsg::ke_msg_send(c);
    DONE
}

/// MM_GET_MAC_ADDR_REQ -> `{u8 addr[6]}`.
#[inline(never)]
pub unsafe extern "C" fn get_mac_addr(_id: u32, _param: *const u32, dest: u32, src: u32) -> u32 {
    let c = vendor::ke_msg_alloc(MM_GET_MAC_ADDR_CFM, src, dest, 6);
    for (i, b) in efuse::mac_address().iter().enumerate() {
        wr8(c, i, *b);
    }
    hostmsg::ke_msg_send(c);
    DONE
}

/// MM_GET_FW_VERSION_REQ -> `{u8 length, u8 text[63]}`: a text for people (the
/// driver keeps 32 bytes of it for `ethtool -i`); what the driver goes by is
/// the interface version in our own messages.
unsafe extern "C" fn fw_version(_id: u32, _param: *const u32, dest: u32, src: u32) -> u32 {
    let c = vendor::ke_msg_alloc(MM_GET_FW_VERSION_CFM, src, dest, 0x40);
    wr8(c, 0, FW_VERSION_TEXT.len() as u8);
    for (i, b) in FW_VERSION_TEXT.iter().enumerate() {
        wr8(c, 1 + i, *b);
    }
    wr8(c, 1 + FW_VERSION_TEXT.len(), 0);
    hostmsg::ke_msg_send(c);
    DONE
}

/// MM_STA_ADD_REQ (`struct mm_sta_add_req`) -> `{status, sta, hw sta}`: only
/// with the driver's `smac_datapath=0`; ours adds stations with
/// `AICFW_STA_ADD` (`sta.rs`).
unsafe extern "C" fn sta_add(_id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let c = vendor::ke_msg_alloc(MM_STA_ADD_CFM, src, dest, 3);
    let status = stamgmt::add(param.cast(), c.add(1), c.add(2));
    wr8(c, 0, status as u8);
    hostmsg::ke_msg_send(c);
    DONE
}

/// MM_STA_DEL_REQ `{u8 sta}`.
unsafe extern "C" fn sta_del(_id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    stamgmt::del(rd8(param as *mut u8, 0) as usize);
    vendor::ke_msg_send_basic(MM_STA_DEL_CFM, src, dest);
    DONE
}

/// MM_SET_EDCA_REQ: `vif::set_edca`.
unsafe extern "C" fn set_edca(_id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    vif::set_edca(param.cast());
    vendor::ke_msg_send_basic(MM_SET_EDCA_CFM, src, dest);
    DONE
}

/// MM_BA_DEL_REQ `{u8 type (0 TX, 1 RX), u8 sta, u8 tid}` -> `{sta, tid,
/// status}`: 2 deleted, 3 no such agreement. TX: `txagg`'s frame count for the
/// TID goes to 0; RX: nothing to do here (the reordering is the host's).
unsafe extern "C" fn ba_del(_id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let p = param as *mut u8;
    let (kind, sta_idx, tid) = (rd8(p, 0), rd8(p, 1) as usize, rd8(p, 2) as usize);
    let mut status = 3u8;
    if sta_idx < vendor::STA_MAX && tid < 8 {
        let sta = (vendor::STA_INFO_TAB + sta_idx * vendor::STA_INFO_SIZE) as *mut u8;
        let at = if kind == 0 { STA_BA_TX_IDX } else { STA_BA_RX_IDX };
        if rd8(sta, at + 12 * tid) != BA_NONE {
            if kind == 0 {
                wr16(sta, STA_BA_COUNT + 6 * tid, 0);
            }
            status = 2;
        }
    }
    let c = vendor::ke_msg_alloc(vendor::MM_BA_DEL_CFM, src, dest, 3);
    wr8(c, 0, sta_idx as u8);
    wr8(c, 1, tid as u8);
    wr8(c, 2, status);
    hostmsg::ke_msg_send(c);
    DONE
}

/// MM_CHAN_CTXT_UNLINK_REQ `{u8 vif}`.
unsafe extern "C" fn chan_ctxt_unlink(_id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    chan::unlink(rd8(param as *mut u8, 0) as u32);
    vendor::ke_msg_send_basic(MM_CHAN_CTXT_UNLINK_CFM, src, dest);
    DONE
}

/// MM's "idle by force" `{callback}` (0x97, the channel code's): with MM idle
/// the callback runs, MM HOST_BYPASSED; otherwise the MAC is sent to idle and
/// the message waits.
unsafe extern "C" fn force_idle(_id: u32, param: *const u32, dest: u32, _src: u32) -> u32 {
    let state = vendor::ke_state_get(dest);
    match state {
        MM_IDLE => {
            if reg_rd(REG_MAC_STATE) & 0xf != 0 {
                hw_count!(not_idle);
                log::event("mm_force_idle_not_idle", &[reg_rd(REG_MAC_STATE)]);
            }
            vendor::ke_state_set(dest, MM_HOST_BYPASSED);
            let cb: unsafe extern "C" fn() = core::mem::transmute(param.read() as usize);
            cb();
            DONE
        }
        MM_GOING_TO_IDLE => SAVED,
        _ => {
            if state == MM_NO_IDLE {
                log::event("mm_force_idle_no_idle", &[state]);
            }
            machw::idle_req();
            vendor::ke_state_set(dest, MM_GOING_TO_IDLE);
            SAVED
        }
    }
}

/// The messages that have a handler, in the order of `SEEN`.
const IDS: [u32; 28] = [
    0x00, 0x02, 0x04, 0x06, 0x08, 0x0a, 0x0c, 0x0e, 0x14, 0x16, 0x18, 0x1a, 0x1e, 0x20, 0x28, 0x2a, 0x39, 0x3b,
    0x65, 0x69, 0x73, 0x77, 0x79, 0x7b, 0x80, 0x89, 0x97, 0x9a,
];

/// Each message's runs (a deferred one counts each time it runs), by its
/// place in `IDS`.
#[used]
static mut SEEN: [u32; 28] = [0; 28];

/// A message for MM is about to be handled (from the kernel's dispatch).
pub fn count(id: u32) {
    let mut i = 0;
    while i < IDS.len() {
        if IDS[i] == id {
            // SAFETY: thread mode only (the kernel's message handling)
            unsafe {
                let s = (&raw mut SEEN).cast::<u32>().add(i);
                s.write(s.read().wrapping_add(1));
            }
            return;
        }
        i += 1;
    }
}

/// MM's messages, whatever its state (`kernel::handlers`).
pub static HANDLERS: [MsgHandler; 28] = [
    MsgHandler { id: 0x00, func: reset },
    MsgHandler { id: 0x02, func: start },
    MsgHandler { id: 0x04, func: version },
    MsgHandler { id: 0x06, func: hw_config },
    MsgHandler { id: 0x08, func: hw_config },
    MsgHandler { id: 0x0a, func: sta_add },
    MsgHandler { id: 0x0c, func: sta_del },
    MsgHandler { id: 0x0e, func: hw_config },
    MsgHandler { id: 0x14, func: hw_config },
    MsgHandler { id: 0x16, func: hw_config },
    MsgHandler { id: 0x18, func: hw_config },
    MsgHandler { id: 0x1a, func: set_edca },
    MsgHandler { id: 0x1e, func: hw_config },
    MsgHandler { id: 0x20, func: hw_config },
    MsgHandler { id: 0x28, func: hw_config },
    MsgHandler { id: 0x2a, func: ba_del },
    MsgHandler { id: 0x39, func: chan_ctxt_unlink },
    MsgHandler { id: 0x3b, func: hw_config },
    MsgHandler { id: 0x65, func: set_coex },
    MsgHandler { id: 0x69, func: set_rf_calib },
    MsgHandler { id: 0x73, func: get_mac_addr },
    MsgHandler { id: 0x77, func: set_tx_power },
    MsgHandler { id: 0x79, func: set_tx_power },
    MsgHandler { id: 0x7b, func: set_stack_start },
    MsgHandler { id: 0x80, func: fw_version },
    MsgHandler { id: 0x89, func: set_tx_power },
    MsgHandler { id: 0x97, func: force_idle },
    MsgHandler { id: 0x9a, func: hw_config },
];
