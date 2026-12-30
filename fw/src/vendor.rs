// SPDX-License-Identifier: MIT
//! What is laid out as in the vendor's firmware `fmacfw_8800d80_h_u02.bin`:
//! variables at fixed places in RAM, the structures in them, registers. None
//! of its code is in the image any more; the places and the layouts stay,
//! because they let our functions be compared with the vendor's while they were
//! written.

pub use crate::kernel::{
    free as ke_free, msg_alloc as ke_msg_alloc, msg_send_basic as ke_msg_send_basic, state_get as ke_state_get,
    state_set as ke_state_set,
};
pub use crate::list::{
    extract as co_list_extract, init as co_list_init, insert_after as co_list_insert_after,
    pop_front as co_list_pop_front, push_back as co_list_push_back,
};

// ---- kernel ----------------------------------------------------------------
/// The lower MAC's task, and its messages that we send: a TX Block Ack
/// agreement for it to aggregate under, and the end of one. The confirms
/// (id + 1) carry `{station, tid, status}`.
pub const TASK_MM: u32 = 0;
/// `{u8 type (0: we originate), u8 station, u8 tid, pad, u16 bufsz, u16 ssn}`
pub const MM_BA_ADD_REQ: u32 = 0x28;
pub const MM_BA_ADD_CFM: u32 = 0x29;
/// `{u8 type, u8 station, u8 tid}`
pub const MM_BA_DEL_REQ: u32 = 0x2a;
pub const MM_BA_DEL_CFM: u32 = 0x2b;
/// The confirm of `MM_SET_PS_MODE_REQ` (0x31, `{u8 mode}`: the lower MAC's
/// power save, 0 off, 1 on, 2 dynamic), which `config` once sent.
pub const MM_SET_PS_MODE_CFM: u32 = 0x32;

/// The access category (lower MAC queue) of each TID, 0-8, a byte each
/// (`mac_tid2ac` [I: reference]: 1 0 0 1 2 2 3 3 3).
pub const TID_TO_AC: [u8; 9] = [1, 0, 0, 1, 2, 2, 3, 3, 3];
pub use crate::kernel::{evt_clear as ke_evt_clear, evt_set as ke_evt_set};
/// The kernel event of RX descriptors waiting for the host interface.
pub const KE_EVT_RX_UPLOAD: u32 = 0x0010_0000;

// ---- TX --------------------------------------------------------------------
/// The interfaces in use: a list through their first word.
pub const VIF_LIST: usize = 0x0018_faf8;
/// The vendor's critical sections: how deep, and whether it masked.
pub const INT_NESTING: usize = 0x0018_2380;
pub const INT_MASKED_BY_US: usize = 0x0018_90f4;
/// The policy tables of frames sent at a basic rate: 2.4 GHz, and without
/// 802.11b rates.
pub const POLICY_24G: usize = 0x0017_4984;
pub const POLICY_NO_CCK: usize = 0x0017_4944;
/// A policy table (`struct txl_buffer_control`, 0x40 bytes): the four
/// steps of a retry chain and what goes with them. The lower MAC copies it
/// into every frame.
pub mod policy {
    pub const PATTERN: usize = 0x00;
    pub const PATTERN_VALUE: u32 = 0xbadc_ab1e;
    /// bits 14 and up: TX chains - 1; bit 6: LDPC; bits 7-8: STBC streams
    /// + 1
    pub const PHY1: usize = 0x04;
    pub const PHY1_LDPC: u32 = 0x40;
    pub const PHY1_STBC: u32 = 0x180;
    /// bits 0-7: the antennas, a bit each; bit 9: more than one stream;
    /// bits 20-25: the BSS colour; for HE `PHY2_HE`, or `PHY2_HE_AP` on an
    /// access point interface [what the bits are is not read]
    pub const PHY2: usize = 0x08;
    pub const PHY2_STREAMS: u32 = 0x200;
    pub const PHY2_COLOUR: u32 = 0x03f0_0000;
    pub const PHY2_HE: u32 = 0x1006_0000;
    pub const PHY2_HE_AP: u32 = 0x1002_0000;
    /// bits 10-19: the peer's entry in the key RAM, station index + 0x10;
    /// bits 0-9: the entry whose key a protected frame is encrypted with
    /// (entry 0 has none)
    pub const MAC1: usize = 0x0c;
    pub const MAC2: usize = 0x10;
    pub const MAC2_VALUE: u32 = 0xffff_0704;
    /// u32 [4], the rate words: the rate in bits 0-13 (format 11-13, MCS
    /// or rate index 0-6), protection in 14-28, tries in 29-31
    pub const RATE: usize = 0x14;
    /// u32 [4], the power words
    pub const POWER: usize = 0x24;
    /// what the lower MAC copies into the frame's descriptor for the MAC
    /// hardware: the peer is to acknowledge (0x200), a retry may go to the
    /// chain's next step (0x2000)
    pub const MAC_INFO: usize = 0x34;
    pub const MAC_INFO_VALUE: u32 = 0x2200;
    /// the station's partial AID and group id
    pub const PHY_INFO: usize = 0x38;
    pub const FLAGS: usize = 0x3c;
    /// the trial rate may use the chain's STBC
    pub const F_TRIAL_STBC: u32 = 0x04;
    /// no step of the chain is a legacy rate (with a legacy one in it the
    /// lower MAC takes the HT Control field off an HE peer's frames)
    pub const F_ALL_MODERN: u32 = 0x08;
    /// the same, for a trial rate that is not a legacy one
    pub const F_TRIAL_MODERN: u32 = 0x10;
    /// set for an HE peer of a station interface whose BSS colour word
    /// has bit 16 clear; the lower MAC's confirm path clears it [not read]
    pub const F_HE_STA: u32 = 0x8000_0000;
}
/// Configuration: non-zero, the powers of a policy table come from the PHY.
pub const CFG_TXPWR: usize = crate::data::place!(config.levels.valid);
/// Configuration: the tries of the first three steps of a retry chain, a
/// byte each, used when the fourth byte is not zero (else 2).
pub const CFG_TRIES: usize = crate::data::place!(config.tries);
/// Where the vendor's rate control kept its state, 200 bytes a station
/// (`sta_info::RC_STATE` points at the station's). The rate control is ours
/// (`rate.rs`, `rc.rs`) and keeps its state elsewhere; of the block only
/// what the lower MAC reads there is left: for a trial frame it takes the
/// rate word, the power word and the HE option (dual carrier modulation
/// [I], which we never set) from it. It also writes two u16 at 0x82 and
/// 0x84 on its HE trigger path [not read].
pub const RC_BLOCKS: usize = 0x0019_7a1c;
pub const RC_BLOCK_SIZE: usize = 200;
pub mod rc_block {
    pub const TRIAL_RATE: usize = 0x9c;
    pub const TRIAL_POWER: usize = 0xa0;
    pub const TRIAL_HE_OPTION: usize = 0xa5;
}
/// In a channel context: the band (0: 2.4 GHz).
pub const CHAN_CTXT_BAND: usize = 4;

/// `struct txdesc`
pub mod txdesc {
    pub const PACKET_LEN: usize = 0x04;
    pub const HOSTID: usize = 0x08;
    pub const ETHERTYPE: usize = 0x18;
    pub const VIF_IDX: usize = 0x1c;
    pub const BUF_CONTROL: usize = 0x2c;
    pub const HEAD_LEN: usize = 0x33;
    pub const TAIL_LEN: usize = 0x35;
    /// bits 0-1: which of the policy table's attempts; bit 5 [not read]
    pub const RC_CONTROL: usize = 0x36;
    pub const LMAC_AGG_DESC: usize = 0x44;
    /// what the lower MAC writes the frame's fate into (`cfm`)
    pub const HW_DESC: usize = 0x4c;
    /// in the frame's buffer (`BUFFER`): the copy of the policy table it
    /// goes out with (for a trial: the trial rate in front of the chain)
    pub const BUF_POLICY: usize = 0x2c;
    /// the same in an A-MPDU's descriptor
    pub const AGG_POLICY: usize = 0x110;
    /// in an A-MPDU's descriptor: its station (u8; the TID follows)
    pub const AGG_STA: usize = 0x0c;
    pub const LMAC_STATUS: usize = 0x50;
    pub const LMAC_STATUS_HI: usize = 0x52;
    /// u16, milliseconds: until when a frame under a Block Ack agreement may
    /// be sent again
    pub const EXPIRY: usize = 0x40;
    pub mod cfm {
        /// u8: credits the host gets back
        pub const CREDITS: usize = 0;
        /// u8, the vendor driver's `ampdu_size`: 1 for a frame by itself; in
        /// an A-MPDU 0, except what the lower MAC wrote for the frame that
        /// has all of `UMAC_WHICH` set [I: the A-MPDU's size, in its last
        /// frame]
        pub const AMPDU_SIZE: usize = 1;
        /// u32: the sequence number in bits 4-15, flags below
        pub const STATUS: usize = 4;
        pub const ST_DONE: u32 = 0x01;
        /// the lower MAC is to send the frame again
        pub const ST_RETRY_REQUIRED: u32 = 0x02;
        /// what the host reads: the peer acknowledged the frame
        pub const ST_ACKNOWLEDGED: u32 = 0x08;
        /// set by the lower MAC (the MAC hardware's status): transmitted and
        /// acknowledged
        pub const ST_SUCCESS: u32 = 0x0080_0000;
        /// the MAC hardware's status: given up after the last retry; and
        /// the retries before the last try, in bits 8-15
        pub const ST_RETRY_LIMIT: u32 = 0x0001_0000;
        pub const ST_RETRIES_SHIFT: u32 = 8;
    }
    /// the frame is under a Block Ack agreement (set by us, never by the host)
    pub const FLAG_UNDER_BA: u16 = 0x0002;
    pub const FLAG_MGMT: u16 = 0x0008;
    pub const FLAG_MGMT_NO_CCK: u16 = 0x0010;
    pub const FLAG_MGMT_ROBUST: u16 = 0x0080;
    pub const FLAG_USE_4ADDR: u16 = 0x0100;
    pub const FLAG_EOSP: u16 = 0x0200;
    /// in `UMAC_FLAGS`, bits 19-21 (`UMAC_AMPDU` is the top one): the lower
    /// MAC's note of the frame's place in an A-MPDU
    pub const UMAC_WHICH: u32 = 0x0038_0000;
    /// set by the rate control: the frame is a trial, sent at the trial rate
    pub const FLAG_TRIAL: u16 = 0x2000;
    /// in `UMAC_FLAGS`: the frame may be aggregated
    pub const UMAC_AMPDU: u32 = 0x0020_0000;
    /// in `UMAC_FLAGS`, a value of `UMAC_WHICH`: the first frame of an
    /// A-MPDU. Set before the lower MAC gets the frame it makes the frame
    /// end the A-MPDU being put together and begin a new one, which goes
    /// out with this frame's copy of the policy table (`txagg::push`): so
    /// a trial frame takes the frames after it along at its rate.
    pub const UMAC_FIRST: u32 = 0x0028_0000;
    /// hostdesc.eth_src_addr: unused for a frame that brings its own header.
    pub const ETH_DST: usize = 0x0c;
    pub const ETH_SRC: usize = 0x12;
    pub const TID: usize = 0x1b;
    pub const STAID: usize = 0x1d;
    pub const FLAGS: usize = 0x1e;
    pub const SN: usize = 0x20;
    /// u16: where the agreement's window started when the frame was pushed
    pub const SN_WIN: usize = 0x22;
    pub const UMAC_FLAGS: usize = 0x24;
    pub const PHY_FLAGS: usize = 0x28;
    pub const PAYL_LEN: usize = 0x30;
    /// 0x32 machead_len, 0x33 head_len
    pub const MACHEAD_LEN: usize = 0x32;
    /// 0x34 hdr_len_802_2, 0x35 tail_len
    pub const HDR_LEN_802_2: usize = 0x34;
    /// head_len, +4 when an HT Control field may be added
    pub const HEAD_LEN_HTC: usize = 0x42;
    pub const BUFFER: usize = 0x48;
    /// Where the host's bytes start in the buffer.
    pub const BUF_FRAME: usize = 0xac;
    pub const FLAG_RETRY: u16 = 0x0001;
}

// ---- stations --------------------------------------------------------------
pub const STA_INFO_TAB: usize = 0x0018_95a8;
pub const STA_INFO_SIZE: usize = 0x2d0;
pub const STA_MAX: usize = 32;
/// The request of `mm_sta_add`, 0x20 bytes.
pub mod mm_sta_add_req {
    pub const AMPDU_MAX_HE: usize = 0x04;
    pub const AMPDU_MAX_VHT: usize = 0x08;
    pub const PAID_GID: usize = 0x0c;
    /// u16
    pub const AMPDU_MAX_HT: usize = 0x10;
    pub const MAC: usize = 0x12;
    pub const AMPDU_SPACING: usize = 0x18;
    pub const VIF_IDX: usize = 0x19;
}
/// The lower MAC's station entry, as far as a new station needs it.
pub mod sta_info {
    pub const FLAGS: usize = 0x04;
    /// u32: the partial AID and group id of `mm_sta_add_req`
    pub const PAID_GID: usize = 0x18;
    pub const F_QOS: u32 = 0x01;
    pub const F_HT: u32 = 0x02;
    pub const F_VHT: u32 = 0x04;
    /// management frame protection (the driver's STA_MFP_CAPA)
    pub const F_MFP: u32 = 0x08;
    pub const F_HE: u32 = 0x20;
    /// the peer takes the short preamble (read by the rate control's
    /// initialisation)
    pub const F_SHORT_PREAMBLE: u32 = 0x40;
    /// u16
    pub const AID: usize = 0x20;
    /// the interface the station belongs to
    pub const VIF_IDX: usize = 0x22;
    pub const STA_IDX: usize = 0x23;
    /// non-zero: the entry is in use
    pub const VALID: usize = 0x25;
    /// non-zero: no more frames for it [I: being removed]
    pub const LEAVING: usize = 0x30;
    /// pointer to the station's policy table (`policy`)
    pub const POLICY: usize = 0x150;
    /// pointer to the station's block of `RC_BLOCKS`
    pub const RC_STATE: usize = 0x154;
    /// u32: protection bits for the policy table's rate words (nothing
    /// writes it any more: 0)
    pub const PROTECTION: usize = 0x158;
    /// on an AP interface: set for the first seconds of a station
    pub const JUST_ADDED: usize = 0x2b0;
    /// 2: open, 1: only the port's own ethertype passes
    pub const PORT_STATE: usize = 0x34;
    /// power-save service period in progress
    pub const SP_STATE: usize = 0x36;
    /// u16, big-endian
    pub const PORT_ETHERTYPE: usize = 0x38;
    /// u8 length, 12 rates
    pub const RATES: usize = 0xc0;
    pub const HT_CAP: usize = 0xd0;
    pub const VHT_CAP: usize = 0xf0;
    pub const HE_CAP: usize = 0xfc;
    pub const BW_MAX: usize = 0x134;
    pub const BW_CUR: usize = 0x135;
    pub const UAPSD_QUEUES: usize = 0x136;
    pub const MAX_SP_LEN: usize = 0x137;
    pub const STBC_NSS: usize = 0x138;
    /// what of the policy table is stale (`rate.rs`): bit 0 rates, 1
    /// protection, 3 width or streams, 4 powers, 5 trial rate, 6 BSS colour
    pub const POLICY_STALE: usize = 0x15e;
    /// 12 bytes per TID; at `BA_INFO_TX_IDX` the index of the TID's TX Block
    /// Ack agreement, 0x21 without one (set so when the entry is set up).
    /// The lower MAC's MM_BA_DEL_REQ handler reads it; the index is ours
    /// (`ba.rs`).
    pub const BA_INFO: usize = 0x1bc;
    pub const BA_INFO_SIZE: usize = 12;
    pub const BA_INFO_TX_IDX: usize = 9;
}
/// What the host's configuration says about this device, where the vendor's
/// upper MAC kept it (its `me_env`); written by `config.rs`. The first word
/// is the kernel's state of task 5.
pub const ME_ENV: usize = 0x0019_3800;
pub mod me_env {
    /// what a reset clears: from here to `SIZE`
    pub const CLEARED: usize = 0x04;
    pub const SIZE: usize = 0x180;
    /// our capabilities as the host gave them: 32, 12 and 56 bytes
    pub const HT_CAP: usize = 0x10;
    pub const VHT_CAP: usize = 0x34;
    pub const HE_CAP: usize = 0x40;
    /// u16, milliseconds: how long a frame may be retransmitted
    pub const TX_LIFETIME: usize = 0x30;
    /// 1: we send STBC as an HE transmitter (bit 2 of our HE PHY capability
    /// byte 2, and bit 6 of byte 7 when we go above 80 MHz)
    pub const HE_STBC: usize = 0x78;
    /// the channels: 14 entries of 6 bytes for 2.4 GHz, 28 for 5 GHz (u16
    /// frequency first), then a count for each band
    pub const CHANNELS: usize = 0x7a;
    pub const CHANNELS_SIZE: usize = 0xfe;
    /// the host asked for power save, and of which kind (1, or 2: dynamic)
    pub const PS_ON: usize = 0x17b;
    pub const PS_MODE: usize = 0x17c;
    /// STBC streams we take
    pub const STBC_NSS: usize = 0x178;
    /// our widest channel (0: 20 MHz ...)
    pub const BW_MAX: usize = 0x179;
    pub const CAPS: usize = 0x17a;
    pub const CAP_HT: u32 = 0x01;
    pub const CAP_VHT: u32 = 0x02;
    pub const CAP_HE: u32 = 0x04;
    /// the host's `he_ul_on` (the vendor driver's module parameter, off by
    /// default): no longer looked at (`sta.rs`)
    pub const CAP_BIT3: u32 = 0x08;
}
/// Non-zero once the upper MAC has added a station.
pub const ME_STA_ADDED: usize = 0x0018_26f8;
/// Non-zero: TX aggregation is off. Set by a message of the vendor's lower
/// MAC that our driver does not send ("set agg disable");
/// the vendor's station set-up also drops 1, 2 and 5.5 Mbit/s when it is on.
pub const AGG_DISABLED: usize = 0x0018_26fc;
/// Configuration block, 1: no 802.11b rates.
pub const CFG_NO_CCK: usize = crate::data::place!(config.no_cck);
/// Chip variant flags; bit 3 clear: 40 MHz at most.
pub const CHIP_FLAGS: usize = 0x0018_237d;

// ---- interfaces ------------------------------------------------------------
pub const VIF_INFO_TAB: usize = 0x0018_fb08;
pub const VIF_INFO_SIZE: usize = 0x528;
pub const VIF_MAX: usize = 4;
/// bss_info.bssid
pub const VIF_BSS_BSSID: usize = 0x170;
/// bss_info.chan: struct mac_chan_op, 10 bytes
pub const VIF_BSS_CHAN: usize = 0x19c;
pub const MAC_CHAN_OP_SIZE: usize = 10;
pub mod vif_info {
    /// pointer to the interface's channel context
    pub const CHAN_CTXT: usize = 0x48;
    pub const MAC_ADDR: usize = 0x64;
    /// 0: station, 2: access point
    pub const TYPE: usize = 0x6a;
    pub const INDEX: usize = 0x6b;
    pub const ACTIVE: usize = 0x6c;
    /// i8, what `vif_power_update` is called with
    pub const POWER_ARG: usize = 0x6d;
    /// station interface: the AP's station index, 0xff without one
    pub const AP_STA_IDX: usize = 0x75;
    /// station interface: set until the connection has settled
    pub const JUST_CONNECTED: usize = 0x95;
    /// non-zero: a P2P interface (the reference's `p2p`; the lower MAC's TX
    /// check reads it as such), which sends no 802.11b rates. Nothing of
    /// ours sets it.
    pub const P2P: usize = 0x4c8;
    /// u16: the ethertype that passes a closed port
    pub const PORT_ETHERTYPE: usize = 0xec;
    pub const BSS_INFO: usize = 0xf8;
    /// u32: the BSS colour in bits 24-29; bit 31: none; bit 16 [not read]
    pub const BSS_COLOUR: usize = 0x1d4;
    pub const BSSID: usize = 0x170;
    /// u32; bit 0: the host controls the port
    pub const FLAGS: usize = 0x4b8;
}
/// In `bss_info`: the channel's width (the `type` of its mac_chan_op).
pub const BSS_CHAN_TYPE: usize = 0xa5;

// ---- registers -------------------------------------------------------------
/// Chip id and revision: the first thing the host reads through the ROM.
pub const REG_CHIP_ID: usize = 0x4050_0000;
/// Free-running microseconds.
pub const REG_TIME: usize = 0x4050_1010;
/// The host interface's configuration, in the image's.data (the vendor's code
/// reaches it through a pointer, 0x1829a0): how many blocks the packet memory
/// has of each kind, and the two regions they lie in.
pub const HOST_CFG: usize = crate::data::place!(config.host);
pub mod host_cfg {
    /// u16 each: descriptors, small blocks, blocks for messages from the
    /// host, blocks for data from the host
    pub const COUNTS: [usize; 4] = [0x02, 0x04, 0x06, 0x08];
    /// base and size (u32 each): the descriptors' region, the blocks'
    pub const REGION_A: usize = 0x14;
    pub const REGION_B: usize = 0x1c;
}
/// u16: from one data block to the next, which is a block and its 4-byte
/// header (1724).
pub const DATA_BLOCK_STRIDE: usize = crate::data::place!(config.data_block_stride);

/// What the parts of the host interface share: the controller's interrupt
/// handler (`sdio`), which notes what has arrived and what has gone, and the
/// code that works on it.
pub mod hostif {
    /// The interrupt's notes of messages from the host: a `co_list` of
    /// entries (the first descriptor at +4, how many at +0xc, error flags
    /// at +0xd; a byte each), and how many entries are in use (u8).
    pub const MSG_IN: usize = 0x0018_5654;
    pub const MSG_IN_USED: usize = 0x0018_5651;
    pub const IN_FIRST: usize = 0x04;
    pub const IN_COUNT: usize = 0x0c;
    pub const IN_ERRORS: usize = 0x0d;
    /// Its notes of messages that have gone to the host: entries with the
    /// first descriptor at +4 and how many at +8 (u16); entries in use (u8).
    pub const MSG_OUT_DONE: usize = 0x0018_41bc;
    pub const MSG_OUT_USED: usize = 0x0018_41b6;
    pub const DONE_FIRST: usize = 0x04;
    pub const DONE_COUNT: usize = 0x08;
    /// The last descriptor queued for the host's messages, and a byte of
    /// flags: bit 1, that queue is not empty; bit 0, the queue of data for
    /// the host is not (the interrupt clears them).
    pub const MSG_OUT_LAST: usize = 0x0018_41b8;
    pub const OUT_FLAGS: usize = 0x0018_41c4;
    /// The interrupt's notes of data packets that have gone to the host
    /// (entries as for the messages), how many entries are in use (u8), and
    /// the last descriptor queued for the host's data.
    pub const DATA_OUT_DONE: usize = 0x0018_35ac;
    pub const DATA_OUT_USED: usize = 0x0018_35a6;
    pub const DATA_OUT_LAST: usize = 0x0018_35a8;
    /// The buffers at the controller: the descriptor of the last message
    /// buffer queued, and how many message buffers are queued (u16).
    pub const BUFFERS: usize = 0x0018_7a70;
    pub const BUF_MSG_LAST: usize = 0x14;
    pub const BUF_MSG_QUEUED: usize = 0x1c;

    /// The interrupt's notes of data packets from the host: entries as for
    /// the messages, and how many are in use (u8).
    pub const DATA_IN: usize = 0x0018_50f8;
    pub const DATA_IN_USED: usize = 0x0018_50f5;
    /// In `BUFFERS`: the descriptor of the last data buffer queued at the
    /// controller, and how many data buffers are queued (u16). (No vendor
    /// code left in the image reads or writes `BUFFERS`: the lower MAC's
    /// `txl_cfm_evt` queues no buffer by itself, it calls ours.)
    pub const BUF_DATA_LAST: usize = 0x04;
    pub const BUF_DATA_QUEUED: usize = 0x0c;
    /// How many data buffers the controller is to have (u16), and below
    /// how many the queueing is tried again (u16).
    pub const CFG: usize = crate::data::place!(config.data_buffers);
    pub const CFG_DATA_BUFFERS: usize = 0;
    pub const CFG_DATA_BUFFERS_LOW: usize = 2;
    /// u32: the bytes of a data block in front of what the controller
    /// receives into (room for the lower MAC's headers).
    pub const HEADROOM: usize = crate::data::place!(config.headroom);
    /// Frames from the host on their way, a byte an access category
    /// (management frames count as category 3); the confirm counts down.
    pub const TX_PENDING: usize = 0x0018_2388;
    /// Bytes the host has sent, a u32 for each station (32) and TID (9).
    pub const TX_BYTES: usize = 0x0018_41c8;
    /// In an interface's structure: the lists of frames from the host that
    /// the TX scheduler takes, one an access category (8 bytes each), the
    /// lists of frames that come back to it to be sent again (the same
    /// way), and the list of management frames.
    pub const VIF_TX_LISTS: usize = 0x4d0;
    pub const VIF_TX_AGAIN: usize = 0x4f8;
    pub const VIF_TX_MGMT: usize = 0x520;
    /// In a station's entry: 1 while it is asleep (a station of an access
    /// point interface), and the lists of frames held for it then, new ones
    /// and ones to be sent again, one an access category.
    pub const STA_PS: usize = 0x24;
    pub const STA_HELD: usize = 0x248;
    pub const STA_HELD_AGAIN: usize = 0x270;
    /// A bit a station: frames for it wait for its Block Ack window (the
    /// lower MAC's confirm path looks at it when a window moves).
    pub const BA_WAITING: usize = 0x0018_93f8;
    /// u8: the lower MAC has TX stopped.
    pub const TX_PAUSED: usize = 0x0018_93f7;
    /// A limit on air time, set by a message to the lower MAC [I]: on (u8),
    /// the limit (u8, milliseconds [I]), the time used in this period (u32,
    /// microseconds [I]: the lower MAC adds every frame exchange), and a
    /// byte that is 0 once the period's limit was hit.
    pub const TX_LIMIT_ON: usize = 0x0018_9408;
    pub const TX_LIMIT: usize = 0x0018_9409;
    pub const TX_AIR_TIME: usize = 0x0019_0ff0;
    pub const TX_LIMIT_OPEN: usize = crate::data::place!(config.tx_limit_open);

    /// The kernel's events: messages from the host have arrived, messages
    /// have gone to the host, the controller wants buffers, data packets
    /// from the host have arrived, the TX scheduler has work.
    pub const EVT_MSG_IN: u32 = 0x0040_0000;
    pub const EVT_MSG_OUT_DONE: u32 = 0x0000_0040;
    pub const EVT_REPLENISH: u32 = 0x0000_0020;
    pub const EVT_DATA_IN: u32 = 0x0000_0100;
    pub const EVT_TX_SCHED: u32 = 0x0000_0200;
    /// Data packets have gone to the host.
    pub const EVT_DATA_OUT_DONE: u32 = 0x0000_0080;

    /// A byte: 1 while the host has put the interface into low power (a word
    /// from it to the controller toggles that).
    pub const LOW_POWER: usize = crate::data::place!(config.host_away);
    /// u8: the host has been woken for a packet and has not taken one since.
    pub const HOST_WOKEN: usize = 0x0018_236a;
    /// Configuration bytes: the wake-up line is active low; the wake-up is
    /// repeated when a 10 ms timer has run out.
    pub const CFG_WAKE_LOW: usize = crate::data::place!(config.wake_low);
    pub const CFG_WAKE_TIMER: usize = crate::data::place!(config.wake_timer);
    pub const WAKE_TIMER: usize = 0x0018_28f0;
    pub const BT_WAKE_TIMER: usize = 0x0018_2900;
    /// The wake-up line (`gpio.rs`).
    pub const WAKE_LINE: u32 = 1;
    /// `BUFFERS` is 32 bytes.
    pub const BUFFERS_SIZE: usize = 0x20;
}
pub use crate::timer::{active as mm_timer_active, clear as mm_timer_clear, set as mm_timer_set};
/// The debug task, and its message that starts the firmware (the boot ROM
/// has the same).
pub const TASK_DBG: u32 = 1;
pub const DBG_START_APP_REQ: u32 = 0x40d;
/// The kernel's queue of messages sent to local tasks, and the event that
/// has it looked at.
pub const KE_QUEUE_SENT: usize = 0x0019_37a4;
pub const KE_EVT_MESSAGE: u32 = 0x0400_0000;
/// u8: while it is set, messages for the host are dropped (the handler of
/// `MM_SET_RESUME_RESTORE_REQ` sets and clears it).
pub const KE_NO_HOST_MSG: usize = 0x0018_257c;
/// A kernel message's header, in front of its parameters.
pub mod ke_msg {
    pub const HEADER: usize = 12;
    /// by distance in front of the parameters (u16 each)
    pub const ID: usize = 8;
    pub const DEST: usize = 6;
    pub const SRC: usize = 4;
    pub const LEN: usize = 2;
    /// A destination's low byte is its task: local up to this one.
    pub const LAST_LOCAL_TASK: u8 = 12;
    /// The source of every message from the host.
    pub const TASK_HOST: u32 = 13;
}

/// The SDIO slave controller.
pub const REG_SDIO: usize = 0x4024_0000;
/// What the PHY is: TX chains in bits 4-7, spatial streams in bits 8-11
/// (each a count), bit 21: HE, bit 26: it sends LDPC. (The names of the
/// fields are the reference's.)
pub const REG_PHY_VERSION: usize = 0x4033_0000;
