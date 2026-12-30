// SPDX-License-Identifier: MIT
//! SoftMAC behaviour on top of the lower MAC's interface state: the
//! descriptor of a frame the host made (`tx_prep`, for `tx.rs`), and what
//! the host driver asks for with the messages of `proto` about the channel
//! context and the BSS.

use crate::ba;
use crate::mem::{rd16, rd16u, rd32, rd32u, rd8, wr16, wr32, wr8};
use crate::vendor::{self, txdesc};

/// "SMAC" in hostdesc.eth_src_addr: a data-path frame that is complete as the
/// host sent it (header, sequence number, encryption).
pub const TX_RAW_MAGIC: u32 = u32::from_le_bytes(*b"SMAC");
/// The same but for the encryption, which is the MAC's: the CCMP header is in
/// the frame, the MIC is not.
pub const TX_PLAIN_MAGIC: u32 = u32::from_le_bytes(*b"SMAK");
/// The bytes the MAC adds: CCMP-128's MIC.
const MIC: u8 = 8;

fn vif(idx: u32) -> *mut u8 {
    (vendor::VIF_INFO_TAB + idx as usize * vendor::VIF_INFO_SIZE) as *mut u8
}

/// Is this a data-path frame with everything the host is to put in?
pub unsafe fn is_raw(desc: *mut u8) -> bool {
    matches!(rd32u(desc, txdesc::ETH_SRC), TX_RAW_MAGIC | TX_PLAIN_MAGIC)
}

/// Is it one the MAC has to encrypt?
pub unsafe fn is_plain(desc: *mut u8) -> bool {
    rd32u(desc, txdesc::ETH_SRC) == TX_PLAIN_MAGIC
}

/// The sequence number in a complete QoS data frame.
pub unsafe fn sequence_number(desc: *mut u8) -> u16 {
    rd16u(rd32(desc, txdesc::BUFFER) as *mut u8, txdesc::BUF_FRAME + 22) >> 4
}

/// And under which generation of the station's key it has its packet number:
/// behind the magic.
pub unsafe fn key_generation(desc: *mut u8) -> u32 {
    rd16u(desc, txdesc::ETH_SRC + 4) as u32
}

/// The descriptor of a data-path frame, before it is given rates (`tx::push`).
/// Nothing goes in front of or behind the host's bytes, and the sequence
/// number is the one in the frame.
pub unsafe fn tx_prep(desc: *mut u8) {
    let flags = rd16(desc, txdesc::FLAGS);
    // the firmware's own retransmission: everything stays from the first try
    if flags & txdesc::FLAG_RETRY != 0 {
        return;
    }
    wr32(desc, txdesc::UMAC_FLAGS, 0);
    wr32(desc, txdesc::PHY_FLAGS, 0);
    wr16(desc, txdesc::MACHEAD_LEN, 0);
    wr16(desc, txdesc::HDR_LEN_802_2, 0);
    wr8(desc, txdesc::HEAD_LEN_HTC, 0);
    wr16(desc, txdesc::PAYL_LEN, rd16(desc, txdesc::PACKET_LEN));
    if is_plain(desc) {
        // (room for it behind the frame: the MAC reads that far)
        wr8(desc, txdesc::TAIL_LEN, MIC);
    }

    let tid = rd8(desc, txdesc::TID) as usize;
    let staid = rd8(desc, txdesc::STAID) as usize;
    if tid >= 8 || staid >= vendor::STA_MAX {
        return; // not a QoS frame (0xff): the LMAC numbers it
    }
    let sn = sequence_number(desc);
    wr16(desc, txdesc::SN, sn);
    // a Block Ack agreement of this station and TID follows the numbers
    ba::note(staid, tid, sn);
}

// ---- what the host asks for (proto.rs) -------------------------------------

/// A channel context for `op` (a `struct mac_chan_op` the host put into the
/// scratch block's argument space), linked to the interface. The FullMAC
/// firmware has no message for either. Returns the context's index, or
/// 0xffff_ff00 + the vendor function's status.
pub unsafe extern "C" fn chan_ctxt_create(vif_idx: u32, op: *const u8) -> u32 {
    let mut idx: u8 = 0xff;
    let status = crate::chan::add(op, &mut idx);
    if status != 0 || idx == 0xff || vif_idx as usize >= vendor::VIF_MAX {
        return 0xffff_ff00 | status;
    }
    crate::chan::link(vif_idx, idx as u32);
    idx as u32
}

/// What the firmware's own connection code would have noted about the BSS in
/// the interface: its address and channel. `info` is 6 bytes of BSSID, 2 of
/// padding, then a `struct mac_chan_op`. The LMAC counts a beacon as the AP's
/// only when the channel in it is this one, and the station's bandwidth is
/// capped by it. Returns 0.
pub unsafe extern "C" fn bss_set(vif_idx: u32, info: *const u8) -> u32 {
    if vif_idx as usize >= vendor::VIF_MAX {
        return 1;
    }
    let vif = vif(vif_idx);
    crate::mem::copy(vif.add(vendor::VIF_BSS_BSSID), info, 6);
    crate::mem::copy(vif.add(vendor::VIF_BSS_CHAN), info.add(8), vendor::MAC_CHAN_OP_SIZE);
    0
}
