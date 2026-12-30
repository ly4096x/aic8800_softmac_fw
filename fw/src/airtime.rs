// SPDX-License-Identifier: MIT
//! How much a spatial stream carries in a time, by rate: what limits the
//! length of an A-MPDU (`txagg`) and tells a long frame from a short one
//! (`txctl`). The vendor has a table for each (HT and VHT, HE, the HE extended
//! range's 106 tones); these are the formulas behind them.

/// Data bits a tone carries in a symbol, times 12, by MCS: the bits of the
/// constellation point times the code rate.
const CODED: [u8; 12] = [6, 12, 18, 24, 36, 48, 54, 60, 72, 80, 90, 100];
/// Data tones of a channel, HT and VHT, by width (20, 40, 80, 160 MHz).
const TONES: [u16; 4] = [52, 108, 234, 468];
/// The same for HE, 20 and 80 MHz; the vendor counts 40 and 160 MHz as twice
/// those.
const TONES_HE: [u16; 2] = [234, 980];
/// Data tones of the narrow half of the HE extended range.
const TONES_ER_106: u16 = 102;
/// A symbol with its guard interval, in 0.1 µs: HT and VHT with the long and
/// the short one; HE with 0.8, 1.6 and 3.2 µs (the fourth value of the field
/// is not a guard interval).
const SYMBOL: [u8; 2] = [40, 36];
const SYMBOL_HE: [u8; 4] = [136, 144, 160, 160];

#[derive(Clone, Copy)]
enum Kind {
    Ht,
    He,
    /// The HE extended range on 106 tones, whatever width is asked for.
    HeNarrow,
}

/// A rate, for one spatial stream.
#[derive(Clone, Copy)]
pub struct Rate {
    kind: Kind,
    coded: u32,
    symbol: u32,
}

fn coded(mcs: u32) -> u32 {
    let last = CODED.len() - 1;
    CODED[(mcs as usize).min(last)] as u32
}

impl Rate {
    /// HT (MCS of the one stream, 0 to 7) or VHT.
    pub fn ht(mcs: u32, short_gi: bool) -> Rate {
        Rate { kind: Kind::Ht, coded: coded(mcs), symbol: SYMBOL[short_gi as usize] as u32 }
    }

    pub fn he(mcs: u32, gi: u32) -> Rate {
        Rate { kind: Kind::He, coded: coded(mcs), symbol: SYMBOL_HE[(gi & 3) as usize] as u32 }
    }

    pub fn he_narrow(mcs: u32, gi: u32) -> Rate {
        Rate { kind: Kind::HeNarrow, ..Rate::he(mcs, gi) }
    }

    /// Data bits of a symbol, times 12, and how often to double what comes
    /// of them.
    fn bits(&self, width: u32) -> (u32, u32) {
        let (tones, doubled) = match self.kind {
            Kind::Ht => (TONES[(width & 3) as usize], 0),
            Kind::He => (TONES_HE[(width >> 1 & 1) as usize], width & 1),
            Kind::HeNarrow => (TONES_ER_106, 0),
        };
        (tones as u32 * self.coded, doubled)
    }

    /// Bytes in 32 µs, rounded down.
    pub fn in_32us(&self, width: u32) -> u32 {
        let (bits, doubled) = self.bits(width);
        (bits * 40 / (12 * self.symbol)) << doubled
    }

    /// Bytes in 1 µs, rounded up.
    pub fn in_1us(&self, width: u32) -> u32 {
        let (bits, doubled) = self.bits(width);
        let all = 96 * self.symbol;
        ((bits * 10 + all - 1) / all) << doubled
    }
}
