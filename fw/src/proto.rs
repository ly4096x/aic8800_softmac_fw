// SPDX-License-Identifier: MIT
//! Our host protocol: what the host driver asks of this firmware beyond the
//! vendor's own messages, as messages to a kernel task of ours.
//!
//! The kernel delivers a message to the handler the destination task's table
//! names (`kernel::handlers`). Ours is task 3, which the vendor's firmware has
//! no use for (TDLS). A handler gets (message id, parameters,
//! destination, source) and answers with a confirm, id + 1, to the source:
//! the kernel passes a message for a task that is not local to the host.
//!
//! The transport (SDIO framing, the message header) is the vendor's
//! (`hostmsg`). `fw/abi.h` is the same thing for the driver.

use crate::{ap, ba, log, phy, power, rate, softmac, sta, stamgmt, tx, vendor};

/// The kernel task our messages go to.
pub const TASK: u32 = 3;

const fn msg(index: u32) -> u32 {
    TASK << 10 | index
}

/// `{pos}` -> `{written, pos, len, text[LOG_CHUNK]}`: the log from `pos` on
pub const LOG_READ_REQ: u32 = msg(0);
/// `{vif, mac_chan_op}` -> `{context index, or 0xffffff00 + status}`
pub const CHAN_CTXT_CREATE_REQ: u32 = msg(2);
/// `{vif, bssid, pad, mac_chan_op}` -> `{0}`
pub const BSS_SET_REQ: u32 = msg(4);
/// `{sta, tid, ssn, bufsz}` -> `{agreement index, or ba::NONE}`
pub const BA_TX_ADD_REQ: u32 = msg(6);
/// `{sta, tid}` -> `{agreement index, or ba::NONE}`
pub const BA_TX_DEL_REQ: u32 = msg(8);
/// the vendor's `struct me_sta_add_req` -> `{station index | status << 8}`
pub const STA_ADD_REQ: u32 = msg(10);
/// `{sta}` -> `{0}`; the host then removes the station from the lower MAC
/// (MM_STA_DEL_REQ)
pub const STA_DEL_REQ: u32 = msg(12);
/// `{sta, rate}`: every data frame to the station at one rate (a rate
/// word's low 14 bits), or with 0xffff_ffff the rate control's choice
/// again -> `{0, or 1: no such station, or it has no such rate}`. For
/// tests.
pub const RATE_FIX_REQ: u32 = msg(14);
/// `{address, value}`: the word is written, a register or memory ->
/// `{what it reads back}`. For experiments: nothing checks the address.
/// (The vendor's DBG_MEM_WRITE_REQ is confirmed by this firmware's debug
/// task and writes nothing.)
pub const MEM_WRITE_REQ: u32 = msg(16);
/// `{dBm, signed}`: no frame louder than that, from now on -> `{0}`
pub const POWER_LIMIT_REQ: u32 = msg(18);
/// `{sta or 0xff, vif, key index, what, key[4]}`: a CCMP-128 key for the MAC, a
/// station's or (0xff) an interface's group key -> `{stamgmt::KEY_DONE | the
/// generation of what is received under it, or NO_KEY: not taken}`
pub const KEY_SET_REQ: u32 = msg(20);
/// The same without the key: that key away -> `{KEY_DONE | the next generation, or
/// how many frames are in the way: ask again}`. `what`: 0 the first time, 1 when
/// asking again, 2 when the frames are not to be waited for
pub const KEY_DEL_REQ: u32 = msg(22);

/// `{vif, on, aid, beacon interval (TU), idle (ms)}`: a station's power save ->
/// `{0}`
pub const PS_SET_REQ: u32 = msg(24);

/// `{vif, DTIM period, head, tail, pos, len, data[AP_CHUNK]}`: a part of an access
/// point's beacon, what goes before the TIM (`head` bytes) and behind it (`tail`), one
/// after the other -> `{0, or 1: does not fit}`. In use when the last part has come
pub const AP_BEACON_REQ: u32 = msg(26);
/// `{vif, association id, on}`: frames wait for that station, or no more -> `{0 or 1}`
pub const AP_TIM_REQ: u32 = msg(28);
/// Bytes of a beacon in one message.
pub const AP_CHUNK: usize = 240;

/// Message ids in use, confirms included: `fw/abi.h` must list as many.
pub const MESSAGES: u32 = 30;

/// Bytes of log text in one confirm.
pub const LOG_CHUNK: usize = 240;

/// The handler has dealt with the message: the kernel frees it.
const CONSUMED: u32 = 0;

pub type Handler = unsafe extern "C" fn(id: u32, param: *const u32, dest: u32, src: u32) -> u32;

/// What a task does with a message.
pub struct MsgHandler {
    pub id: u32,
    pub func: Handler,
}

/// The messages of `TASK` (`kernel::handlers`).
pub static HANDLERS: [MsgHandler; 17] = [
    MsgHandler { id: LOG_READ_REQ, func: log_read },
    MsgHandler { id: CHAN_CTXT_CREATE_REQ, func: chan_ctxt_create },
    MsgHandler { id: BSS_SET_REQ, func: bss_set },
    MsgHandler { id: BA_TX_ADD_REQ, func: ba_tx_add },
    MsgHandler { id: BA_TX_DEL_REQ, func: ba_tx_del },
    MsgHandler { id: STA_ADD_REQ, func: sta_add },
    MsgHandler { id: STA_DEL_REQ, func: sta_del },
    MsgHandler { id: RATE_FIX_REQ, func: rate_fix },
    MsgHandler { id: MEM_WRITE_REQ, func: mem_write },
    MsgHandler { id: POWER_LIMIT_REQ, func: power_limit },
    MsgHandler { id: KEY_SET_REQ, func: key_set },
    MsgHandler { id: KEY_DEL_REQ, func: key_del },
    MsgHandler { id: PS_SET_REQ, func: ps_set },
    MsgHandler { id: AP_BEACON_REQ, func: ap_beacon },
    MsgHandler { id: AP_TIM_REQ, func: ap_tim },
    // the lower MAC's answers to what `ba` asked of it: this task is who asked
    MsgHandler { id: vendor::MM_BA_ADD_CFM, func: mm_ba_add_cfm },
    MsgHandler { id: vendor::MM_BA_DEL_CFM, func: mm_ba_del_cfm },
];

/// The confirm of request `id`, one word, back to where the request came from.
unsafe fn confirm(id: u32, dest: u32, src: u32, result: u32) {
    let p = vendor::ke_msg_alloc(id + 1, src, dest, 4).cast::<u32>();
    p.write(result);
    crate::hostmsg::ke_msg_send(p.cast());
}

unsafe extern "C" fn log_read(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let p = vendor::ke_msg_alloc(id + 1, src, dest, 12 + LOG_CHUNK as u32).cast::<u32>();
    let (written, pos, len) = log::read(*param, p.add(3).cast(), LOG_CHUNK);
    p.write(written);
    p.add(1).write(pos);
    p.add(2).write(len);
    crate::hostmsg::ke_msg_send(p.cast());
    CONSUMED
}

unsafe extern "C" fn chan_ctxt_create(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let vif = *param;
    let r = softmac::chan_ctxt_create(vif, param.add(1).cast());
    log::event("chan_ctxt_create", &[vif, r]);
    confirm(id, dest, src, r);
    CONSUMED
}

unsafe extern "C" fn bss_set(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let vif = *param;
    let r = softmac::bss_set(vif, param.add(1).cast());
    log::event("bss_set", &[vif, r]);
    confirm(id, dest, src, r);
    CONSUMED
}

unsafe extern "C" fn ba_tx_add(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let (sta, tid, ssn, bufsz) = (*param, *param.add(1), *param.add(2), *param.add(3));
    let r = ba::add(sta, tid, ssn, bufsz);
    log::event("ba_tx_add", &[sta, tid, ssn, bufsz, r]);
    confirm(id, dest, src, r);
    CONSUMED
}

unsafe extern "C" fn sta_add(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let (idx, status) = sta::add(param.cast());
    log::event("sta_add", &[idx, status]);
    confirm(id, dest, src, idx | status << 8);
    CONSUMED
}

unsafe extern "C" fn sta_del(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let idx = *param;
    sta::del(idx);
    log::event("sta_del", &[idx]);
    confirm(id, dest, src, 0);
    CONSUMED
}

unsafe extern "C" fn rate_fix(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let (idx, word) = (*param, *param.add(1));
    let refused = !rate::fix(idx, word) as u32;
    log::event("rate_fix", &[idx, word, refused]);
    confirm(id, dest, src, refused);
    CONSUMED
}

unsafe extern "C" fn mem_write(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let (addr, value) = (*param, *param.add(1));
    let word = (addr & !3) as *mut u32;
    word.write_volatile(value);
    let back = word.read_volatile();
    log::event("mem_write", &[addr, value, back]);
    confirm(id, dest, src, back);
    CONSUMED
}

unsafe extern "C" fn power_limit(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let dbm = *param as i32;
    phy::limit_power(dbm);
    tx::power_changed();
    log::event("power_limit", &[dbm as u32]);
    confirm(id, dest, src, 0);
    CONSUMED
}

unsafe extern "C" fn key_set(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let (sta, vif, key_idx, key) = (*param, *param.add(1), *param.add(2), param.add(4));
    let r = if sta == 0xff {
        stamgmt::key_group(vif as usize, key_idx as usize, key)
    } else {
        stamgmt::key_pairwise(sta as usize, key)
    };
    // (the key stays out of the log, and not in the message's memory)
    core::ptr::write_bytes(key.cast_mut(), 0, 4);
    log::event("key_set", &[sta, vif, key_idx, r]);
    confirm(id, dest, src, r);
    CONSUMED
}

unsafe extern "C" fn key_del(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let (sta, vif, key_idx, what) = (*param, *param.add(1), *param.add(2), *param.add(3));
    let r = if sta == 0xff {
        stamgmt::key_group_clear(vif as usize, key_idx as usize, what == 0)
    } else {
        stamgmt::key_pairwise_clear(sta as usize, what == 2)
    };
    if what != 1 || r & stamgmt::KEY_DONE != 0 {
        log::event("key_del", &[sta, vif, key_idx, what, r]);
    }
    confirm(id, dest, src, r);
    CONSUMED
}

unsafe extern "C" fn ps_set(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let (vif, on, aid, interval, idle) = (*param, *param.add(1), *param.add(2), *param.add(3), *param.add(4));
    log::event("ps_set", &[vif, on, aid, interval, idle]);
    power::host(vif, on != 0, aid as u16, interval.min(0xffff) << 10, idle.clamp(10, 10_000) * 1000);
    confirm(id, dest, src, 0);
    CONSUMED
}

unsafe extern "C" fn ap_beacon(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let w = |i: usize| *param.add(i) as usize;
    let (vif, period, head, tail, pos, len) = (w(0), w(1), w(2), w(3), w(4), w(5));
    let fits = len <= AP_CHUNK
        && head <= ap::PIECES_MAX
        && tail <= ap::PIECES_MAX
        && pos <= 2 * ap::PIECES_MAX
        && ap::beacon(vif as u8, period as u8, head, tail, pos, param.add(6).cast(), len);
    if !fits || pos + len == head + tail {
        log::event("ap_beacon", &[vif as u32, period as u32, head as u32, tail as u32, fits as u32]);
    }
    confirm(id, dest, src, !fits as u32);
    CONSUMED
}

unsafe extern "C" fn ap_tim(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let ok = ap::waiting(*param as u8, *param.add(1) as usize, *param.add(2) != 0);
    confirm(id, dest, src, !ok as u32);
    CONSUMED
}

unsafe extern "C" fn ba_tx_del(id: u32, param: *const u32, dest: u32, src: u32) -> u32 {
    let (sta, tid) = (*param, *param.add(1));
    let r = ba::del(sta, tid);
    log::event("ba_tx_del", &[sta, tid, r]);
    confirm(id, dest, src, r);
    CONSUMED
}

/// `{u8 station, u8 tid, u8 status}` from the lower MAC.
unsafe extern "C" fn mm_ba_add_cfm(_id: u32, param: *const u32, _dest: u32, _src: u32) -> u32 {
    let p = param.cast::<u8>();
    ba::add_cfm(p.read() as u32, p.add(1).read() as u32, p.add(2).read() as u32);
    CONSUMED
}

unsafe extern "C" fn mm_ba_del_cfm(_id: u32, param: *const u32, _dest: u32, _src: u32) -> u32 {
    let p = param.cast::<u8>();
    ba::del_cfm(p.read() as u32, p.add(1).read() as u32, p.add(2).read() as u32);
    CONSUMED
}
