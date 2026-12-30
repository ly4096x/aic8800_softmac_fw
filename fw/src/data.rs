// SPDX-License-Identifier: MIT
//! The initialised data of the firmware: the chip's tables (`tables.rs`) and
//! the configuration, one structure at a fixed place in the image (`BASE`).
//!
//! The order and the places are the vendor's. Nothing on the chip asks for
//! that; it let our functions be compared with the vendor's while this was
//! written. What our code does not use is left out: a hole (`_...`), 0.
//!
//! The host's loader knows the configuration, too: the image's head says where
//! it is (`head`), and the loader leaves a table of words to change in it,
//! by their offsets (`start::host_table`): +0xb4 and +0x188, with other build
//! options of the vendor's driver +0x170.
//!
//! The rest of the code reads and writes it by address, as everything that is
//! shared with interrupts or hardware: `place!(config.tries)`.

use crate::tables::{self, Dc, Gain, TxGain};

pub const BASE: usize = 0x0016_ea74;
const END: usize = 0x0017_355c;

/// The address of a field of `Data`.
macro_rules! place {
    ($($field:tt)+) => {
        $crate::data::BASE + core::mem::offset_of!($crate::data::Data, $($field)+)
    };
}
pub(crate) use place;

/// The predistortion of the transmitter for 2.4 GHz or a sixth of 5 GHz: 24
/// curves of 12 words, and the corrections `rfcaltx` finds.
#[repr(C)]
pub struct Predistortion {
    _head: [u32; 4],
    pub curves: [[u32; 12]; 24],
    pub corrections: [u32; 24],
}

impl Predistortion {
    /// Curves that correct nothing.
    const NONE: Self = Self { _head: [0; 4], curves: [tables::PREDISTORTION; 24], corrections: [0; 24] };
}

/// RX gain tables and which of them (its address) the RF has now.
#[repr(C)]
pub struct Gains<const N: usize> {
    pub used: u32,
    pub tables: [Gain; N],
}

#[repr(C)]
pub struct Data {
    pub predistortion: [Predistortion; 7],
    pub tx_gain_24: [TxGain; 3],
    pub tx_gain_5_third: [TxGain; 6],
    pub tx_gain_5: [[TxGain; 3]; 6],
    _1: [u32; 4],
    /// The crystal and the clocks of the processor and its peripherals, Hz.
    pub crystal_hz: u32,
    pub peripheral_hz: u32,
    pub cpu_hz: u32,
    pub crystal_mhz: u32,
    pub dc_24: [Dc; 2],
    /// Which tables (their addresses) the RF has now: 80, 40, 20 MHz.
    pub dc_5_used: [u32; 3],
    _2: [u32; 2],
    pub dc_5: [[Dc; 3]; 3],
    pub gain_24: [Gains<1>; 2],
    pub gain_5_low: Gains<6>,
    pub gain_5_high: Gains<6>,
    pub gain_5_top_used: u32,
    pub config: Config,
}

/// The vendor's configuration block, as far as something reads it.
#[repr(C)]
pub struct Config {
    _0: u8,
    /// Not 0: a BlockAckReq behind every A-MPDU.
    pub bar_mode: u8,
    /// Bit 4: how the MAC's TX timeouts are set up (`machw::defaults`).
    pub flags: u8,
    _1: [u8; 33],
    /// The TX queues' timeouts, ms, and one more [I].
    pub timeouts: [u32; 6],
    /// How many data buffers the SDIO controller is to have; below how many
    /// queueing them is tried again.
    pub data_buffers: u16,
    pub data_buffers_low: u16,
    _2: [u32; 3],
    pub host: Host,
    _3: u32,
    /// Start and end of the MAC's two RX rings, the second's behind the
    /// first's.
    pub rx_rings: [u32; 4],
    /// EDCA words that go over the host's, by access category; 0: none.
    pub edca: [u32; 4],
    /// The register of the front end that Bluetooth may share.
    pub front_end: u32,
    _4: u32,
    /// 0 while the host has started the interface, 3 before and after.
    pub host_away: u8,
    /// Coexistence with Bluetooth is possible.
    pub coex: u8,
    /// Which of the vendor's traces are shown.
    pub trace_mask: u16,
    /// The host writes it; nothing reads it.
    _host: u32,
    _5: u32,
    /// The chip does 5 GHz.
    pub five_ghz: u8,
    _6: [u8; 3],
    /// Packets for the host are batched; a batch's size in 512 bytes.
    pub batch: u8,
    pub batch_size: u8,
    _7: [u8; 3],
    pub levels: Levels,
    /// Set: the offsets are the host's.
    pub offsets_valid: u8,
    /// In half dB: by kind of rate and third or sixth of the band.
    pub offsets_24: [i8; 9],
    pub offsets_5: [i8; 18],
    /// The power of responses, dBm [I]: OFDM, DSSS.
    pub response_power: [i8; 2],
    _8: [u8; 10],
    /// From one data block of the packet memory to the next: a block and its
    /// header of 4 bytes.
    pub data_block_stride: u16,
    _9: [u8; 48],
    /// The tries of the first three steps of a retry chain, if the fourth
    /// byte is not 0.
    pub tries: [u8; 4],
    /// A short retry limit for data frames; 0: none.
    pub short_retry: u8,
    /// Bit 0: RTS for frames by themselves; 2: no protection of A-MPDUs.
    pub rts_en: u8,
    /// Short A-MPDUs, no TX timeouts.
    pub ampdu_short: u8,
    _10: [u8; 6],
    /// The line that wakes the host is active low.
    pub wake_low: u8,
    _11: [u8; 4],
    /// The host is woken again when a timer of 10 ms has run out.
    pub wake_timer: u8,
    _12: u8,
    /// A phase for the SDIO clock; bit 31: none.
    pub sdio_phase: u32,
    _13: u8,
    /// A fixed number of frames an A-MPDU; 0: none.
    pub ampdu_count: u8,
    _14: [u8; 10],
    /// Bit 0: the host's TX power offsets go over the efuse's; bit 13: the
    /// amplifiers' current is not set. The host writes it.
    pub power_flags: u32,
    /// Set: adjustments of the TX power, dB, by third and sixth of the bands.
    pub adjust_valid: u8,
    pub adjust_24: [i8; 3],
    pub adjust_5: [i8; 6],
    _15: u8,
    /// No 802.11b rates.
    pub no_cck: u8,
    _16: [u8; 10],
    /// A timer after a channel context is linked.
    pub link_timer: u8,
    _17: [u8; 37],
    /// The bytes of a data block in front of what the host sends.
    pub headroom: u32,
    _18: [u8; 44],
    /// The A-MPDU descriptors' arrays, by queue, and their lengths; the first
    /// five are filled in at the start.
    pub ampdu_pools: [u32; 6],
    pub ampdu_counts: [u32; 6],
    _19: [u32; 2],
    pub beacons: Beacons,
    _20: [u32; 5],
    /// 0 once the limit of the air time is reached.
    pub tx_limit_open: u32,
}

/// The host interface and the packet memory (`pktmem`).
#[repr(C)]
pub struct Host {
    /// 1: SDIO.
    pub kind: u8,
    _0: u8,
    /// Descriptors; small blocks; blocks for messages and for data from the
    /// host.
    pub counts: [u16; 4],
    _1: [u8; 10],
    /// The regions of the descriptors and of the blocks: base, size.
    pub region_a: [u32; 2],
    pub region_b: [u32; 2],
    /// How many frames each TX queue takes.
    pub queues: [u32; 5],
}

/// The TX power in dBm: by band, for DSSS and OFDM, HT and VHT, HE. A pair of
/// bytes that is 0x80 is no rate of the band.
#[repr(C)]
pub struct Levels {
    pub valid: u8,
    pub legacy_24: [u8; 12],
    pub vht_24: [u8; 10],
    pub he_24: [u8; 12],
    pub legacy_5: [u8; 12],
    pub vht_5: [u8; 10],
    pub he_5: [u8; 12],
}

/// The strength of the access point's beacons (`cca`), dBm.
#[repr(C)]
pub struct Beacons {
    pub weak: i8,
    pub hysteresis: i8,
    pub is_weak: u8,
    _0: u8,
    pub average: f32,
}

/// `N` of the power levels, from `at` on.
const fn levels<const N: usize>(at: usize) -> [u8; N] {
    let mut of = [0; N];
    let mut i = 0;
    while i < N {
        of[i] = tables::LEVELS[at + i];
        i += 1;
    }
    of
}

#[used]
#[link_section = ".chip_data"]
static mut DATA: Data = Data {
    predistortion: [Predistortion::NONE; 7],
    tx_gain_24: tables::TX_GAIN_24,
    tx_gain_5_third: tables::TX_GAIN_5_THIRD,
    tx_gain_5: tables::TX_GAIN_5,
    _1: [0; 4],
    crystal_hz: 40_000_000,
    peripheral_hz: 20_000_000,
    cpu_hz: 80_000_000,
    crystal_mhz: 40,
    dc_24: tables::DC_24,
    dc_5_used: [dc_5(1, 2), dc_5(1, 1), dc_5(1, 0)],
    _2: [0; 2],
    dc_5: tables::DC_5,
    gain_24: [
        Gains { used: place!(gain_24) as u32 + 4, tables: [tables::GAIN_24[0]] },
        Gains { used: (place!(gain_24) + size_of::<Gains<1>>()) as u32 + 4, tables: [tables::GAIN_24[1]] },
    ],
    gain_5_low: Gains { used: gain_5_low(4), tables: tables::GAIN_5_LOW },
    gain_5_high: Gains { used: gain_5_high(4), tables: tables::GAIN_5_HIGH },
    gain_5_top_used: gain_5_low(4),
    config: Config {
        _0: 0,
        bar_mode: 0,
        flags: 0x10,
        _1: [0; 33],
        timeouts: [500, 500, 500, 500, 10, 200],
        data_buffers: 124,
        data_buffers_low: 32,
        _2: [0; 3],
        host: Host {
            kind: 1,
            _0: 0,
            counts: [896, 32, 4, 136],
            _1: [0; 10],
            region_a: [0x001a_0000, 0x3820],
            region_b: [0x001a_3820, 0x3_c7e0],
            queues: [8, 64, 64, 32, 0],
        },
        _3: 0,
        rx_rings: [0x0010_0000, 0x1_fc00, 0x0011_fc00, 0x3f4],
        // best effort: a TXOP of 10 ms
        edca: [0, 0x0013_8000, 0, 0],
        front_end: 0x0471_ff02,
        _4: 0,
        host_away: 3,
        coex: 1,
        trace_mask: 0x9d08,
        _host: 0,
        _5: 0,
        five_ghz: 0,
        _6: [0; 3],
        batch: 1,
        batch_size: 10,
        _7: [0; 3],
        levels: Levels {
            valid: 1,
            legacy_24: levels(0),
            vht_24: levels(12),
            he_24: levels(22),
            legacy_5: levels(34),
            vht_5: levels(46),
            he_5: levels(56),
        },
        offsets_valid: 0,
        offsets_24: [0; 9],
        offsets_5: [0; 18],
        response_power: tables::RESPONSE_POWER,
        _8: [0; 10],
        data_block_stride: 1736,
        _9: [0; 48],
        tries: [0; 4],
        short_retry: 0,
        rts_en: 0,
        ampdu_short: 0,
        _10: [0; 6],
        wake_low: 0,
        _11: [0; 4],
        wake_timer: 0,
        _12: 0,
        sdio_phase: 0x8000_0000,
        _13: 0,
        ampdu_count: 0,
        _14: [0; 10],
        power_flags: 1,
        adjust_valid: 0,
        adjust_24: [0; 3],
        adjust_5: [0; 6],
        _15: 0,
        no_cck: 0,
        _16: [0; 10],
        link_timer: 0,
        _17: [0; 37],
        headroom: 0x90,
        _18: [0; 44],
        ampdu_pools: [0, 0, 0, 0, 0, 0x0017_66a0],
        ampdu_counts: [0, 0, 0, 0, 0, 4],
        _19: [0; 2],
        beacons: Beacons { weak: -62, hysteresis: 3, is_weak: 0, _0: 0, average: 0.0 },
        _20: [0; 5],
        tx_limit_open: 1,
    },
};

/// Where a table is: DC offsets of 5 GHz (set; 20, 40 or 80 MHz), RX gain of
/// 5 GHz.
pub const fn dc_5(set: usize, width: usize) -> u32 {
    (place!(dc_5) + (3 * set + width) * size_of::<Dc>()) as u32
}
pub const fn gain_5_low(i: usize) -> u32 {
    (place!(gain_5_low.tables) + i * size_of::<Gain>()) as u32
}
pub const fn gain_5_high(i: usize) -> u32 {
    (place!(gain_5_high.tables) + i * size_of::<Gain>()) as u32
}

/// The places as they are to be; two of them the host's loader relies on.
const _: () = {
    assert!(BASE + size_of::<Data>() == END);
    assert!(size_of::<Predistortion>() == 0x4f0);
    assert!(place!(tx_gain_24) == 0x0017_0d04);
    assert!(place!(tx_gain_5) == 0x0017_1184);
    assert!(place!(crystal_hz) == 0x0017_1a94);
    assert!(place!(dc_5_used) == 0x0017_1d24);
    assert!(place!(dc_5) == 0x0017_1d38);
    assert!(place!(gain_24) == 0x0017_2878);
    assert!(place!(gain_5_low) == 0x0017_2a00);
    assert!(place!(gain_5_high) == 0x0017_2e84);
    assert!(place!(config) == 0x0017_330c);
    assert!(place!(config.timeouts) == 0x0017_3330);
    assert!(place!(config.data_buffers) == 0x0017_3348);
    assert!(place!(config.host) == 0x0017_3358);
    assert!(place!(config.host.region_a) == 0x0017_336c);
    assert!(place!(config.host.queues) == 0x0017_337c);
    assert!(place!(config.rx_rings) == 0x0017_3394);
    assert!(place!(config.edca) == 0x0017_33a4);
    assert!(place!(config.front_end) == 0x0017_33b4);
    assert!(place!(config.host_away) == 0x0017_33bc);
    assert!(place!(config._host) - place!(config) == 0xb4);
    assert!(place!(config.five_ghz) == 0x0017_33c8);
    assert!(place!(config.batch) == 0x0017_33cc);
    assert!(place!(config.levels) == 0x0017_33d1);
    assert!(place!(config.levels.he_5) == 0x0017_340a);
    assert!(place!(config.offsets_valid) == 0x0017_3416);
    assert!(place!(config.offsets_5) == 0x0017_3420);
    assert!(place!(config.response_power) == 0x0017_3432);
    assert!(place!(config.data_block_stride) == 0x0017_343e);
    assert!(place!(config.tries) == 0x0017_3470);
    assert!(place!(config.ampdu_short) == 0x0017_3476);
    assert!(place!(config.wake_low) == 0x0017_347d);
    assert!(place!(config.wake_timer) == 0x0017_3482);
    assert!(place!(config.sdio_phase) == 0x0017_3484);
    assert!(place!(config.ampdu_count) == 0x0017_3489);
    assert!(place!(config.power_flags) - place!(config) == 0x188);
    assert!(place!(config.adjust_5) == 0x0017_349c);
    assert!(place!(config.no_cck) == 0x0017_34a3);
    assert!(place!(config.link_timer) == 0x0017_34ae);
    assert!(place!(config.headroom) == 0x0017_34d4);
    assert!(place!(config.ampdu_pools) == 0x0017_3504);
    assert!(place!(config.beacons) == 0x0017_353c);
    assert!(place!(config.tx_limit_open) == 0x0017_3558);
};
