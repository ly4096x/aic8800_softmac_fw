// SPDX-License-Identifier: MIT
//! What the host tells the firmware at start: what this device can do and
//! which channels it may use. In place of the configuration half of the
//! vendor's `me` task (kernel task 5).
//!
//! The two messages are the vendor's own, ME_CONFIG_REQ and
//! ME_CHAN_CONFIG_REQ: the vendor's part of the driver's start-up sends them
//! and is left as it is. Nothing else is sent to that task.
//!
//! What they say is kept where the vendor kept it (`vendor::ME_ENV`): the
//! PHY, the rate control and our own `sta` and `ba` read it there.

use crate::mem::{rd16, rd8, wr16, wr8};
use crate::proto::MsgHandler;
use crate::vendor::{self, me_env};
use crate::{ba, efuse, log, phy, rate, tx};

/// The vendor's messages, and its `struct me_config_req`.
const ME_CONFIG_REQ: u32 = 0x1400;
const ME_CHAN_CONFIG_REQ: u32 = 0x1402;
mod req {
    /// 32 bytes
    pub const HT_CAP: usize = 0x00;
    /// 12 bytes
    pub const VHT_CAP: usize = 0x20;
    /// 56 bytes
    pub const HE_CAP: usize = 0x2c;
    /// u16, ms
    pub const TX_LIFETIME: usize = 0x64;
    pub const BW_MAX: usize = 0x66;
    pub const HT: usize = 0x67;
    pub const VHT: usize = 0x68;
    pub const HE: usize = 0x69;
    pub const HE_UL: usize = 0x6a;
    pub const PS_ON: usize = 0x6b;
    /// non-zero: the dynamic kind of power save
    pub const PS_DYNAMIC: usize = 0x6d;
}

/// Task 5's messages (`kernel::handlers`).
pub static HANDLERS: [MsgHandler; 3] = [
    MsgHandler { id: ME_CONFIG_REQ, func: me_config },
    MsgHandler { id: ME_CHAN_CONFIG_REQ, func: me_chan_config },
    // the lower MAC's answer to the power-save request of `me_config`
    MsgHandler { id: vendor::MM_SET_PS_MODE_CFM, func: done },
];

unsafe fn copy(dst: *mut u8, src: *const u8, n: usize) {
    let mut i = 0;
    while i < n {
        dst.add(i).write(src.add(i).read());
        i += 1;
    }
}

/// At start-up and at every reset by the host (MM_RESET_REQ): nothing is
/// configured. In place of the vendor's initialisation of `me`, which the
/// lower MAC calls.
pub unsafe extern "C" fn init() {
    let env = vendor::ME_ENV as *mut u8;
    let mut i = me_env::CLEARED;
    while i < me_env::SIZE {
        env.add(i).write(0);
        i += 1;
    }
    ba::reset();
    rate::reset();
    log::event("config_init", &[]);
}

/// The device's capabilities as the host wants them used.
unsafe extern "C" fn me_config(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let r = param.cast::<u8>() as *mut u8;
    let env = vendor::ME_ENV as *mut u8;

    let mut caps = 0;
    if rd8(r, req::HT) != 0 {
        caps |= me_env::CAP_HT;
        copy(env.add(me_env::HT_CAP), r.add(req::HT_CAP), 32);
    }
    if rd8(r, req::VHT) != 0 {
        caps |= me_env::CAP_VHT;
        copy(env.add(me_env::VHT_CAP), r.add(req::VHT_CAP), 12);
    }
    // a chip whose efuse says so does no HE, whatever the host asks
    if !efuse::no_he() {
        if rd8(r, req::HE) != 0 {
            caps |= me_env::CAP_HE;
            copy(env.add(me_env::HE_CAP), r.add(req::HE_CAP), 56);
        }
        if rd8(r, req::HE_UL) != 0 {
            caps |= me_env::CAP_BIT3;
        }
    }
    wr8(env, me_env::CAPS, caps as u8);
    let bw_max = rd8(r, req::BW_MAX);
    wr8(env, me_env::BW_MAX, bw_max);
    vendor::ke_msg_send_basic(id + 1, src, dest);

    let mut stbc = 0;
    if caps & me_env::CAP_HT != 0 {
        // one STBC stream per two streams
        stbc = phy::streams() >> 1;
        if caps & me_env::CAP_HE != 0 {
            // our HE PHY capabilities: STBC TX up to 80 MHz, and above it
            // when we go above it
            let mut he_stbc = rd8(env, me_env::HE_CAP + 8) >> 2;
            if bw_max > 2 {
                he_stbc &= rd8(env, me_env::HE_CAP + 13) >> 6;
            }
            wr8(env, me_env::HE_STBC, he_stbc & 1);
        }
    }
    wr8(env, me_env::STBC_NSS, stbc as u8);

    let ps_on = rd8(r, req::PS_ON);
    wr8(env, me_env::PS_ON, ps_on);
    wr16(env, me_env::TX_LIFETIME, rd16(r, req::TX_LIFETIME));
    let ps_mode = if rd8(r, req::PS_DYNAMIC) == 0 { 1 } else { 2 };
    wr8(env, me_env::PS_MODE, ps_mode);
    log::event("me_config", &[caps, bw_max as u32, stbc, ps_on as u32, ps_mode as u32]);
    // (`ps_on` turned the lower MAC's power save on, as the
    // vendor's code did; it never dozed in our use, and stays
    // off; real power save is ps.rs's)
    let _ = dest;
    0
}

/// The channels of both bands, with their flags and powers: 14 and 28 entries
/// of 6 bytes and a count for each band, as the request has them.
unsafe extern "C" fn me_chan_config(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let env = vendor::ME_ENV as *mut u8;
    copy(env.add(me_env::CHANNELS), param.cast(), me_env::CHANNELS_SIZE);
    // how many channels of each band
    let counts = me_env::CHANNELS + me_env::CHANNELS_SIZE - 2;
    log::event("me_chan_config", &[rd8(env, counts) as u32, rd8(env, counts + 1) as u32]);
    tx::power_changed();
    vendor::ke_msg_send_basic(id + 1, src, dest);
    0
}

unsafe extern "C" fn done(_id: u32, _param: *const u32, _dest: u32, _src: u32) -> u32 {
    0
}
