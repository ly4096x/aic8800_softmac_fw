// SPDX-License-Identifier: MIT
//! Our rate control: which rates a station's frames are tried at. The logic
//! only: no chip, no vendor address. What the lower MAC needs of it is a chain
//! of four rates and a trial rate; what it gets back is how many tries a frame
//! took at the rates it went out with.
//!
//! - The **candidates** of a station are every rate both ends can do at the
//!   station's width, slowest first: the legacy rates it has, then every
//!   (streams, MCS) of its best format. The upper ones are there twice: as
//!   loud as the tables have it, and quieter (`word::QUIET`). A transmitter
//!   that is driven hard distorts, and what a rate with many bits a symbol
//!   needs is a clean signal; how loud is too loud differs from channel to
//!   channel and from module to module. Far away the louder one is
//!   the better one. Which it is the trials find out, as for the rates.
//! - Each has the tries and successes of the current period and a success
//!   probability smoothed over periods.
//! - Every period the **chain** is chosen anew: the best estimated
//!   throughput (from probability and nominal rate), the best of the other
//!   rates, the most reliable, the slowest.
//! - Every few frames one is a **trial** at a candidate next to the best,
//!   mostly the next faster one: that is how a candidate gets a probability
//!   at all.
//!
//! Not a port of the vendor's: the shape is the lower MAC's, the
//! bookkeeping ours. It keeps statistics for every candidate (the vendor's
//! keeps ten samples and swaps them), and it takes the nominal rates from
//! the standard's numbers.
//!
//! Tested on the host: `fw/test-rc.sh`.

/// The most candidates a station has: two streams of HE, the lowest rate
/// on 20 MHz and the four CCK rates below them make 29. (With one stream,
/// which is what this chip sends, and the quieter copies: 24.)
pub const CANDIDATES: usize = 32;

/// A probability: a 16-bit fraction, `ONE` is certain.
const ONE: u32 = 0x1_0000;
/// Below this a rate's throughput counts as nothing.
const USABLE: u32 = ONE / 10;
/// How much of the old probability stays at an update, in 128ths.
const KEEP: u32 = 96;
/// Every so many frames a trial may begin, if a candidate is due for one.
const TRIAL_PERIOD: u8 = 50;
/// A trial is this many frames: under a Block Ack agreement the lower MAC
/// sends a trial frame as the first of an A-MPDU, and what follows it in
/// that A-MPDU goes at the trial's rate too. Whoever sends the frames ends
/// the A-MPDU after this many (`rate.rs`).
pub const TRIAL_FRAMES: u8 = 8;
/// Every so many times the next slower candidate is looked at, not the
/// faster ones.
const TRIAL_DOWN_EVERY: u8 = 4;
/// A candidate with this many tries in the period needs no trial: the
/// trials move on to the next one. Enough tries that a first probability
/// is not a matter of one lucky frame: three trials.
const TRIED_ENOUGH: u16 = 24;
/// So many transmissions in a period with nothing through in any of them:
/// the rate has stopped working.
const DEAD_SENDS: u8 = 3;
/// A candidate is due for a trial when it has not been tried for this many
/// periods: a faster one that is a rival of the best, one that gets something
/// through but not half as much, one that does not get through, the next
/// slower one. One nothing is known of is due at
/// once. (A trial
/// at a rate that does not get through loses its frames once; one at a
/// slower rate takes air time. Neither is worth much once known.) The other
/// copy of the best rate, louder or quieter, is due as the slower one is: it
/// can win only what the best loses. Trying it as often as a rival cost 3
/// Mbit/s on a channel where the tables' power is right.
const DUE_FASTER: u8 = 2;
const DUE_FASTER_WEAK: u8 = 4;
const DUE_FASTER_DEAD: u8 = 8;
const DUE_SLOWER: u8 = 10;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Format {
    Legacy,
    Ht,
    Vht,
    He,
}

/// What both ends can do, as the station's entry and our configuration
/// have it.
#[derive(Clone, Copy)]
pub struct Caps {
    pub format: Format,
    /// spatial streams, 1 to 4
    pub streams: u8,
    /// the highest MCS of each stream count (index 0: one stream); 0xff
    /// for a count the peer does not do
    pub mcs_max: [u8; 4],
    /// 0: 20 MHz ... 3: 160 MHz
    pub width: u8,
    /// HT, VHT: both ends do the short guard interval at that width
    pub short_gi: bool,
    /// HE: the guard interval field of the rate word (0: 0.8 us, 1: 1.6,
    /// 2: 3.2)
    pub he_gi: u8,
    /// bit n: legacy rate n (0-3 CCK 1, 2, 5.5, 11; 4-11 OFDM 6 ... 54)
    pub legacy: u16,
    /// legacy: long preamble only
    pub long_preamble: bool,
    /// the power can be chosen for each rate: quieter copies, too
    pub quieter: bool,
}

/// The rate of a rate word: bits 0-13, as the lower MAC's policy table has
/// them.
pub mod word {
    pub const FORMAT_SHIFT: u16 = 11;
    pub const LEGACY: u16 = 0;
    pub const HT: u16 = 2;
    pub const VHT: u16 = 4;
    pub const HE: u16 = 5;
    pub const WIDTH_SHIFT: u16 = 7;
    pub const GI_SHIFT: u16 = 9;
    pub const LONG_PREAMBLE: u16 = 1 << 10;
    /// Ours, above the rate word's bits: the rate sent more quietly than the
    /// tables have it (by how much, `rate.rs` says).
    pub const QUIET: u16 = 1 << 14;
}

/// The lowest MCS that has a quieter copy, the first with 64-QAM. (What is
/// below it gets through a distorted signal, and is for the far end of the
/// range.)
const QUIET_FROM: u16 = 5;

/// Mbit/s x 10 of the legacy rates.
const LEGACY_RATE: [u16; 12] = [10, 20, 55, 110, 60, 90, 120, 180, 240, 360, 480, 540];

/// (bits per subcarrier, coding rate as numerator and denominator) of MCS
/// 0 to 11.
const MCS: [(u32, u32, u32); 12] = [
    (1, 1, 2),
    (2, 1, 2),
    (2, 3, 4),
    (4, 1, 2),
    (4, 3, 4),
    (6, 2, 3),
    (6, 3, 4),
    (6, 5, 6),
    (8, 3, 4),
    (8, 5, 6),
    (10, 3, 4),
    (10, 5, 6),
];

/// The nominal rate in units of 100 kbit/s: data subcarriers x bits per
/// subcarrier x coding rate x streams / symbol time.
pub fn nominal(format: Format, mcs: u8, streams: u8, width: u8, gi: u8) -> u16 {
    let (bits, num, den) = MCS[mcs as usize];
    // data subcarriers of 20, 40, 80, 160 MHz; symbol time in 0.1 us
    let (carriers, symbol) = match format {
        Format::He => ([234, 468, 980, 1960][width as usize], [136, 144, 160][gi as usize]),
        _ => ([52, 108, 234, 468][width as usize], if gi != 0 { 36 } else { 40 }),
    };
    // bits per symbol / symbol time in us = Mbit/s
    (carriers * bits * num * streams as u32 * 100 / (den * symbol)) as u16
}

/// The spatial streams of a rate word, less one.
fn streams(w: u16) -> usize {
    match w >> word::FORMAT_SHIFT & 7 {
        word::LEGACY | 1 => 0,
        word::HT | 3 => (w >> 3 & 3) as usize,
        _ => (w >> 4 & 3) as usize,
    }
}

/// 802.11ac leaves a few combinations out (the bits of a symbol would not
/// fill whole code words): MCS 9 at 20 MHz but for three streams, MCS 6 at
/// 80 MHz and MCS 9 at 160 MHz with three.
fn vht_has(mcs: u8, streams: u8, width: u8) -> bool {
    !matches!((width, mcs, streams), (0, 9, 1) | (0, 9, 2) | (0, 9, 4) | (2, 6, 3) | (3, 9, 3))
}

/// (`repr(C)` here and below: the host reads a station's candidates out of
/// the chip's memory when a test wants to see them, 14 bytes each.)
#[repr(C)]
#[derive(Clone, Copy)]
struct Candidate {
    /// the rate word's low 14 bits, and `word::QUIET`
    word: u16,
    /// nominal, 100 kbit/s
    rate: u16,
    /// this period: frames tried at it, and how many got through
    tries: u16,
    successes: u16,
    /// smoothed, a 16-bit fraction; meaningless until `known`
    probability: u16,
    known: bool,
    /// periods since it was last tried (it stops counting at 255)
    idle: u8,
    /// this period: transmissions at it (each try of a frame sent by
    /// itself, an A-MPDU as one), and how many of them got anything
    /// through (they stop counting at 255)
    sends: u8,
    sends_through: u8,
}

const NO_CANDIDATE: Candidate = Candidate {
    word: 0,
    rate: 0,
    tries: 0,
    successes: 0,
    probability: 0,
    known: false,
    idle: 0,
    sends: 0,
    sends_through: 0,
};

impl Candidate {
    /// Has it stopped working: several transmissions this period, and
    /// nothing through in any? (One A-MPDU lost whole says little about its
    /// rate: something else may have been on the air.)
    fn dead(&self) -> bool {
        self.sends >= DEAD_SENDS && self.sends_through == 0
    }
}

/// One step of the chain as a frame was sent with it.
#[derive(Clone, Copy)]
pub struct Step {
    /// the rate word's low 14 bits, and `word::QUIET`
    pub word: u16,
    pub tries: u8,
}

/// The rate control of one station.
#[repr(C)]
pub struct Rc {
    candidates: [Candidate; CANDIDATES],
    count: u8,
    /// candidates of the chain: best, second, most reliable, slowest
    chain: [u8; 4],
    /// the candidate of the next trial frame; `count` when there is none
    trial: u8,
    /// frames since the last trial
    since_trial: u8,
    trials: u8,
    /// pinned by the host: the candidate, or `count`
    fixed: u8,
}

impl Rc {
    pub const fn new() -> Rc {
        Rc { candidates: [NO_CANDIDATE; CANDIDATES], count: 0, chain: [0; 4], trial: 0, since_trial: 0, trials: 0, fixed: 0 }
    }

    /// The candidates of a station, and a first chain: nothing is known,
    /// so it starts in the middle and lets the trials find the way.
    pub fn init(&mut self, caps: &Caps) {
        self.count = 0;
        let mut i = 0;
        while i < 12 {
            if caps.legacy & (1 << i) != 0 {
                let preamble = if i < 4 && caps.long_preamble { word::LONG_PREAMBLE } else { 0 };
                self.add(word::LEGACY << word::FORMAT_SHIFT | preamble | i as u16, LEGACY_RATE[i]);
            }
            i += 1;
        }
        if caps.format != Format::Legacy {
            let (format, stream_shift, gi) = match caps.format {
                Format::Ht => (word::HT, 3, caps.short_gi as u8),
                Format::Vht => (word::VHT, 4, caps.short_gi as u8),
                _ => (word::HE, 4, caps.he_gi),
            };
            // Below a wider channel's rates: the lowest MCS on 20 MHz, the
            // last resort of a chain (the long guard interval for HT and
            // VHT: the short one is known for the station's width only).
            if caps.width != 0 && caps.mcs_max[0] != 0xff {
                let narrow_gi = if caps.format == Format::He { gi } else { 0 };
                let w = format << word::FORMAT_SHIFT | (narrow_gi as u16) << word::GI_SHIFT;
                self.add(w, nominal(caps.format, 0, 1, 0, narrow_gi));
            }
            let mut streams = 1;
            while streams <= caps.streams && streams <= 4 {
                let top = caps.mcs_max[streams as usize - 1];
                let mut mcs = 0;
                while top != 0xff && mcs <= top && mcs < 12 {
                    if caps.format != Format::Vht || vht_has(mcs, streams, caps.width) {
                        let w = format << word::FORMAT_SHIFT
                            | (gi as u16) << word::GI_SHIFT
                            | (caps.width as u16) << word::WIDTH_SHIFT
                            | ((streams - 1) as u16) << stream_shift
                            | mcs as u16;
                        self.add(w, nominal(caps.format, mcs, streams, caps.width, gi));
                    }
                    mcs += 1;
                }
                streams += 1;
            }
        }
        self.sort();
        let mut middle = self.count / 2;
        // (more than one stream would not leave room for them)
        if caps.quieter && caps.streams == 1 && self.count != 0 {
            let start = self.candidates[middle as usize].word;
            let n = self.count as usize;
            i = 0;
            while i < n {
                let c = self.candidates[i];
                if c.word >> word::FORMAT_SHIFT != word::LEGACY && c.word & 0xf >= QUIET_FROM {
                    self.add(c.word | word::QUIET, c.rate);
                }
                i += 1;
            }
            self.sort();
            middle = self.find(start).unwrap_or(0) as u8;
        }
        self.fixed = self.count;
        self.trial = self.count;
        self.since_trial = 0;
        self.trials = 0;
        self.chain = [middle, middle / 2, 0, 0];
    }

    fn add(&mut self, word: u16, rate: u16) {
        if (self.count as usize) < CANDIDATES {
            self.candidates[self.count as usize] = Candidate { word, rate, ..NO_CANDIDATE };
            self.count += 1;
        }
    }

    /// Slowest first; of two with the same rate the one added first (fewer
    /// streams; the louder one, whose quieter copy is so the next) stays
    /// first.
    fn sort(&mut self) {
        let n = self.count as usize;
        let mut i = 1;
        while i < n {
            let c = self.candidates[i];
            let mut j = i;
            while j > 0 && self.candidates[j - 1].rate > c.rate {
                self.candidates[j] = self.candidates[j - 1];
                j -= 1;
            }
            self.candidates[j] = c;
            i += 1;
        }
    }

    pub fn count(&self) -> usize {
        self.count as usize
    }

    /// The rate word (low 14 bits, and `word::QUIET`) of each step of the
    /// chain.
    pub fn chain(&self) -> [u16; 4] {
        let mut words = [0; 4];
        let mut i = 0;
        while i < 4 {
            words[i] = self.candidates[self.chain[i] as usize].word;
            i += 1;
        }
        words
    }

    /// Is no step of the chain's first three a legacy rate? (The lower MAC
    /// aggregates only then.)
    pub fn chain_modern(&self) -> bool {
        let mut i = 0;
        while i < 3 {
            if self.candidates[self.chain[i] as usize].word >> word::FORMAT_SHIFT == word::LEGACY {
                return false;
            }
            i += 1;
        }
        true
    }

    fn find(&self, word: u16) -> Option<usize> {
        let mut i = 0;
        while i < self.count as usize {
            if self.candidates[i].word == word {
                return Some(i);
            }
            i += 1;
        }
        None
    }

    /// Is the rate one of the station's candidates?
    pub fn has(&self, word: u16) -> bool {
        self.find(word).is_some()
    }

    /// The host pins every frame to one rate, or (`None`) lets go again.
    /// False when the station has no such rate.
    pub fn fix(&mut self, word: Option<u16>) -> bool {
        match word {
            None => {
                self.fixed = self.count;
                true
            }
            Some(w) => match self.find(w) {
                Some(i) => {
                    self.fixed = i as u8;
                    self.chain = [i as u8; 4];
                    self.trial = self.count;
                    true
                }
                None => false,
            },
        }
    }

    /// A frame is about to go: the rate word of a trial, when one begins
    /// with this frame. (A trial is this frame and the `TRIAL_FRAMES - 1`
    /// after it where frames are aggregated, this frame alone where they
    /// are not.)
    pub fn next_frame(&mut self) -> Option<u16> {
        if self.fixed != self.count || self.count < 2 {
            return None;
        }
        self.since_trial += 1;
        if self.since_trial < TRIAL_PERIOD {
            return None;
        }
        self.since_trial = 0;
        self.trials = self.trials.wrapping_add(1);
        let best = self.chain[0] as usize;
        let down = self.trials % TRIAL_DOWN_EVERY == 0;
        let pick = if down { self.neighbour(best, false) } else { self.neighbour(best, true) };
        // nothing that way: the other way
        let pick = match pick {
            Some(p) => Some(p),
            None => self.neighbour(best, down),
        };
        match pick {
            Some(p) => {
                self.trial = p as u8;
                Some(self.candidates[p].word)
            }
            None => None,
        }
    }

    /// The next slower rate below a candidate, as loud as it if there are
    /// two.
    fn slower(&self, from: usize) -> Option<usize> {
        let c = &self.candidates[from];
        let mut i = from;
        while i > 0 {
            i -= 1;
            let s = &self.candidates[i];
            if s.rate < c.rate {
                let twin = i > 0 && self.candidates[i - 1].rate == s.rate;
                return Some(if twin && (s.word ^ c.word) & word::QUIET != 0 { i - 1 } else { i });
            }
        }
        None
    }

    /// Has a candidate not been tried for so many periods, or never, and not
    /// had enough tries in this one?
    fn due(&self, i: usize, wait: u8) -> bool {
        let c = &self.candidates[i];
        (!c.known || c.idle >= wait) && c.tries < TRIED_ENOUGH
    }

    /// After how many periods a candidate faster than the best is due.
    fn wait(&self, i: usize, best: usize) -> u8 {
        if (self.candidates[i].probability as u32) < USABLE {
            DUE_FASTER_DEAD
        } else if self.throughput(i) < self.throughput(best) / 2 {
            DUE_FASTER_WEAK
        } else {
            DUE_FASTER
        }
    }

    /// The candidate a trial is due at: of those faster than `from` the
    /// nearest that is due (before them the other copy of `from`), or the
    /// next slower one if it is due. Not one
    /// that has had enough tries this period. The chain's second step is one
    /// like the others: it gets tries of its own only where frames are sent
    /// by themselves, and is not due then; an A-MPDU goes at the first step
    /// alone. Never the slowest: it is the
    /// chain's last resort whatever is known of it, and a try at it costs
    /// the most air time (on a wide channel it is the 20 MHz rate, a
    /// quarter of the next one or less).
    fn neighbour(&self, from: usize, faster: bool) -> Option<usize> {
        if !faster {
            // only the next: each further one costs more
            return self.slower(from).filter(|&i| i != 0 && self.due(i, DUE_SLOWER));
        }
        if let Some(i) = self.find(self.candidates[from].word ^ word::QUIET) {
            if self.due(i, DUE_SLOWER) {
                return Some(i);
            }
        }
        // Upwards as long as something gets through: above a rate that does
        // not, no faster one as loud and with as many streams is looked at.
        let mut dead = [false; 8];
        let mut i = from + 1;
        while i < self.count as usize {
            let c = &self.candidates[i];
            let kind = streams(c.word) * 2 + (c.word & word::QUIET != 0) as usize;
            if !dead[kind] && c.rate != self.candidates[from].rate {
                if self.due(i, self.wait(i, from)) {
                    return Some(i);
                }
                // (tried enough for now, or known: the probability says
                // something)
                dead[kind] = c.known && (c.probability as u32) < USABLE;
            }
            i += 1;
        }
        None
    }

    /// A frame sent by itself is done with: `steps` is the chain it went
    /// out with, `tries` how often it was sent, `acknowledged` whether the
    /// last try got through. The tries went to the steps in order, as many
    /// to each as it allows.
    pub fn sent(&mut self, steps: &[Step; 4], tries: u32, acknowledged: bool) {
        let mut left = tries;
        let mut i = 0;
        while i < 4 && left != 0 {
            let here = if (steps[i].tries as u32) < left && i < 3 { steps[i].tries as u32 } else { left };
            left -= here;
            if let Some(c) = self.find(steps[i].word) {
                let c = &mut self.candidates[c];
                c.tries = c.tries.saturating_add(here as u16);
                c.sends = c.sends.saturating_add(if here > 255 { 255 } else { here as u8 });
                if left == 0 && acknowledged {
                    c.successes = c.successes.saturating_add(1);
                    c.sends_through = c.sends_through.saturating_add(1);
                }
            }
            i += 1;
        }
    }

    /// An A-MPDU is done with: all its frames went out at one rate, in one
    /// transmission.
    pub fn sent_ampdu(&mut self, word: u16, frames: u32, acknowledged: u32) {
        if let Some(c) = self.find(word) {
            let c = &mut self.candidates[c];
            c.tries = c.tries.saturating_add(frames as u16);
            c.successes = c.successes.saturating_add(acknowledged as u16);
            c.sends = c.sends.saturating_add(1);
            if acknowledged != 0 {
                c.sends_through = c.sends_through.saturating_add(1);
            }
        }
    }

    /// Has the chain's first rate stopped working since the last update?
    /// Then the update is not to wait for the period's end: every frame
    /// until then would go through the same failing tries.
    pub fn failing(&self) -> bool {
        self.fixed == self.count && self.count != 0 && self.candidates[self.chain[0] as usize].dead()
    }

    /// The estimate of a candidate's throughput: rate x probability squared;
    /// none for one that hardly gets through or that nothing is known of.
    ///
    /// Squared, because a frame that is lost costs more than its own air
    /// time: the Block Ack window waits for it, and the A-MPDUs after it are
    /// shorter. Measured on the board, pinned at each in turn: MCS
    /// 8 with 98 % through carried 128 Mbit/s, MCS 9 with 90 % 119, MCS 7 with
    /// 98 % 117; rate x probability has MCS 9 in front.
    fn throughput(&self, i: usize) -> u32 {
        let c = &self.candidates[i];
        if !c.known || (c.probability as u32) < USABLE {
            return 0;
        }
        let p = c.probability as u32;
        (p * p >> 16) * c.rate as u32
    }

    /// The candidate with the best estimate, of those with another nominal
    /// rate than this; none when none gets through.
    fn best_but(&self, rate: u16) -> Option<usize> {
        let mut best = None;
        let mut most = 0;
        let mut i = 0;
        while i < self.count as usize {
            let t = self.throughput(i);
            if t > most && self.candidates[i].rate != rate {
                best = Some(i);
                most = t;
            }
            i += 1;
        }
        best
    }

    /// The end of a period (or, with `failing`, before it): probabilities
    /// from what the period saw, then the chain. Returns whether the chain
    /// changed.
    pub fn update(&mut self) -> bool {
        let n = self.count as usize;
        let mut i = 0;
        while i < n {
            let c = &mut self.candidates[i];
            if c.tries != 0 {
                let now = (c.successes as u32 * (ONE - 1) / c.tries as u32) as u16;
                // Smoothed, unless the channel has changed under the rate
                // and what was known says nothing any more: a rate that
                // has stopped working (smoothed, it would hold its place in
                // the chain for eight more periods), and one that had
                // stopped working and is tried again.
                let anew = c.dead() || (c.probability as u32) < USABLE;
                c.probability = if c.known && !anew {
                    ((c.probability as u32 * KEEP + now as u32 * (128 - KEEP)) / 128) as u16
                } else {
                    now
                };
                c.known = true;
                c.tries = 0;
                c.successes = 0;
                c.sends = 0;
                c.sends_through = 0;
                c.idle = 0;
            } else {
                c.idle = c.idle.saturating_add(1);
            }
            i += 1;
        }
        if self.fixed != self.count || n == 0 {
            return false;
        }

        // the best by throughput, and the best of the other rates; a tie
        // goes to the slower one
        let mut best = self.best_but(0).unwrap_or(n);
        if best == n {
            // nothing gets through, or nothing is known yet: down a step,
            // and the trials go on from there
            best = self.chain[0] as usize;
            if self.candidates[best].known {
                best = self.slower(best).unwrap_or(best);
            }
        }
        let second = match self.best_but(self.candidates[best].rate) {
            Some(i) => i,
            None => self.slower(best).unwrap_or(0),
        };
        // the most reliable one slower than the second: the faster of
        // those with the highest probability
        let mut reliable = 0;
        i = 0;
        while i < second {
            let c = &self.candidates[i];
            if c.known && c.probability >= self.candidates[reliable].probability {
                reliable = i;
            }
            i += 1;
        }
        let chain = [best as u8, second as u8, reliable as u8, 0];
        let changed = chain != self.chain;
        self.chain = chain;
        changed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const HE80: Caps = Caps {
        format: Format::He,
        streams: 1,
        mcs_max: [11, 0xff, 0xff, 0xff],
        width: 2,
        short_gi: false,
        he_gi: 0,
        legacy: 0,
        long_preamble: false,
        quieter: false,
    };
    /// An HE peer at 40 MHz.
    const PEER: Caps = Caps { width: 1, quieter: true, ..HE80 };

    fn steps(rc: &Rc) -> [Step; 4] {
        let w = rc.chain();
        [
            Step { word: w[0], tries: 2 },
            Step { word: w[1], tries: 2 },
            Step { word: w[2], tries: 2 },
            Step { word: w[3], tries: 2 },
        ]
    }

    /// The trial under way: its rate, and how many of its frames are to
    /// come.
    struct Trial {
        word: u16,
        left: u8,
    }

    /// What the next frame goes out with: the chain, or for the frames of
    /// a trial, as the lower MAC sends them, the trial's rate in front of
    /// it.
    fn next(rc: &mut Rc, trial: &mut Trial) -> [Step; 4] {
        let chain = steps(rc);
        if let Some(word) = rc.next_frame() {
            *trial = Trial { word, left: TRIAL_FRAMES };
        }
        if trial.left == 0 {
            return chain;
        }
        trial.left -= 1;
        [Step { word: trial.word, tries: 2 }, chain[0], chain[2], chain[3]]
    }

    /// A channel in which every rate up to `limit` (100 kbit/s) always
    /// gets through and none above it ever does: `frames` frames, each
    /// with its feedback, and an update every `period` frames. Returns how
    /// many trials began.
    fn run(rc: &mut Rc, limit: u16, frames: u32, period: u32) -> u32 {
        let rate_of = |rc: &Rc, w: u16| rc.candidates[rc.find(w).unwrap()].rate;
        let mut trial = Trial { word: 0, left: 0 };
        let mut trials = 0;
        let mut f = 0;
        while f < frames {
            let chain = next(rc, &mut trial);
            if trial.left == TRIAL_FRAMES - 1 {
                trials += 1;
            }
            let mut tries = 0;
            let mut ok = false;
            for s in chain.iter() {
                if rate_of(rc, s.word) <= limit {
                    tries += 1;
                    ok = true;
                    break;
                }
                tries += s.tries as u32;
            }
            rc.sent(&chain, tries, ok);
            f += 1;
            if f % period == 0 || rc.failing() {
                rc.update();
            }
        }
        trials
    }

    /// A channel in which a try at a rate gets through with a probability
    /// that falls from certain at `good` to never at `bad` (100 kbit/s).
    /// Returns what was carried, as a fraction (in thousandths) of what the
    /// best single rate would have carried in the same air time.
    fn run_noisy(rc: &mut Rc, good: u32, bad: u32, frames: u32, period: u32, seed: &mut u32) -> u32 {
        let p = |rate: u32| -> u32 {
            // thousandths
            if rate <= good {
                1000
            } else if rate >= bad {
                0
            } else {
                1000 * (bad - rate) / (bad - good)
            }
        };
        let mut best_single = 0;
        for i in 0..rc.count() {
            let r = rc.candidates[i].rate as u32;
            best_single = best_single.max(p(r) * r);
        }
        let mut air = 0u64; // in units of 1 / (100 kbit/s), scaled
        let mut delivered = 0u64;
        let mut trial = Trial { word: 0, left: 0 };
        let mut f = 0;
        while f < frames {
            let chain = next(rc, &mut trial);
            let mut tries = 0;
            let mut ok = false;
            'frame: for s in chain.iter() {
                let rate = rc.candidates[rc.find(s.word).unwrap()].rate as u32;
                for _ in 0..s.tries {
                    tries += 1;
                    air += 1_000_000 / rate as u64;
                    *seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                    if (*seed >> 8) % 1000 < p(rate) {
                        ok = true;
                        break 'frame;
                    }
                }
            }
            if ok {
                delivered += 1;
            }
            rc.sent(&chain, tries, ok);
            f += 1;
            if f % period == 0 || rc.failing() {
                rc.update();
            }
        }
        // delivered / air is the rate carried, in 100 kbit/s / 1e6
        let carried = delivered * 1_000_000 * 1000 / air; // 100 kbit/s x 1000
        (carried * 1000 / best_single as u64) as u32
    }

    #[test]
    fn close_to_the_best_rate_in_noise() {
        let mut seed = 12345;
        // good up to MCS 5 (258 Mbit/s), nothing from MCS 10 (540) on: the
        // best single rate is in between
        let mut rc = Rc::new();
        rc.init(&HE80);
        let warm = run_noisy(&mut rc, 2580, 5400, 20000, 500, &mut seed);
        let settled = run_noisy(&mut rc, 2580, 5400, 50000, 500, &mut seed);
        assert!(warm > 700, "warming up carried {warm} thousandths of the best single rate");
        assert!(settled > 880, "settled carried {settled} thousandths of the best single rate");
        // a channel that gets better, then much worse
        let better = run_noisy(&mut rc, 5000, 7000, 50000, 500, &mut seed);
        assert!(better > 880, "after the channel got better: {better}");
        let worse = run_noisy(&mut rc, 500, 1500, 50000, 500, &mut seed);
        assert!(worse > 850, "after the channel got worse: {worse}");
        // light traffic: an update every 20 frames
        let light = run_noisy(&mut rc, 2580, 5400, 20000, 20, &mut seed);
        assert!(light > 800, "light traffic: {light}");
        // shown with `fw/test-rc.sh --nocapture`
        println!("thousandths of the best single rate: warming up {warm}, settled {settled}, better {better}, worse {worse}, light traffic {light}");
    }

    #[test]
    fn nominal_rates() {
        // 802.11ax, 80 MHz, MCS 11, one stream, 0.8 us: 600.5 Mbit/s
        assert_eq!(nominal(Format::He, 11, 1, 2, 0), 6004);
        // 20 MHz, MCS 0: 8.6 Mbit/s
        assert_eq!(nominal(Format::He, 0, 1, 0, 0), 86);
        // 160 MHz, MCS 11, two streams, 0.8 us: 2402 Mbit/s
        assert_eq!(nominal(Format::He, 11, 2, 3, 0), 24019);
        // 802.11n, 20 MHz, MCS 7, long and short guard interval: 65, 72.2
        assert_eq!(nominal(Format::Ht, 7, 1, 0, 0), 650);
        assert_eq!(nominal(Format::Ht, 7, 1, 0, 1), 722);
        // 802.11ac, 80 MHz, MCS 9, two streams, short: 866.7
        assert_eq!(nominal(Format::Vht, 9, 2, 2, 1), 8666);
    }

    #[test]
    fn candidates_in_order() {
        let mut rc = Rc::new();
        rc.init(&HE80);
        assert_eq!(rc.count(), 13);
        for i in 1..rc.count() {
            assert!(rc.candidates[i - 1].rate <= rc.candidates[i].rate);
        }
        // HE: MCS 0 on 20 MHz, then 80 MHz, MCS 0 to MCS 11
        assert_eq!(rc.candidates[0].word, 5 << 11);
        assert_eq!(rc.candidates[0].rate, 86);
        assert_eq!(rc.candidates[1].word, 5 << 11 | 2 << 7);
        assert_eq!(rc.candidates[12].word, 5 << 11 | 2 << 7 | 11);

        // 802.11n on 2.4 GHz with the CCK rates below: 4 + 8, CCK first
        let ht = Caps { format: Format::Ht, mcs_max: [7, 0xff, 0xff, 0xff], width: 0, legacy: 0xf, ..HE80 };
        rc.init(&ht);
        assert_eq!(rc.count(), 12);
        assert_eq!(rc.candidates[0].word, 0);
        assert_eq!(rc.candidates[0].rate, 10);
        // 5.5 Mbit/s CCK is slower than MCS 0 (6.5), 11 Mbit/s is not
        assert_eq!(rc.candidates[2].rate, 55);
        assert_eq!(rc.candidates[3].rate, 65);
        assert_eq!(rc.candidates[4].rate, 110);

        // two streams: 24 candidates and the one on 20 MHz
        let two = Caps { streams: 2, mcs_max: [11, 11, 0xff, 0xff], ..HE80 };
        rc.init(&two);
        assert_eq!(rc.count(), 25);

        // 802.11ac at 20 MHz has no MCS 9 for one stream; at 80 MHz it has,
        // and the short guard interval is the wide channel's only
        let vht = Caps { format: Format::Vht, mcs_max: [9, 0xff, 0xff, 0xff], width: 0, short_gi: true, ..HE80 };
        rc.init(&vht);
        assert_eq!(rc.count(), 9);
        rc.init(&Caps { width: 2, ..vht });
        assert_eq!(rc.count(), 11);
        assert_eq!(rc.candidates[0].word, 4 << 11);
        assert_eq!(rc.candidates[10].word, 4 << 11 | 1 << 9 | 2 << 7 | 9);
    }

    #[test]
    fn tries_go_to_the_steps_in_order() {
        let mut rc = Rc::new();
        rc.init(&HE80);
        let chain = steps(&rc);
        let at = |rc: &Rc, w: u16| rc.candidates[rc.find(w).unwrap()];
        // five tries, the last one got through: 2 + 2 + 1
        rc.sent(&chain, 5, true);
        assert_eq!((at(&rc, chain[0].word).tries, at(&rc, chain[0].word).successes), (2, 0));
        assert_eq!((at(&rc, chain[1].word).tries, at(&rc, chain[1].word).successes), (2, 0));
        // steps 2 and 3 are the same candidate at the start (the slowest)
        assert_eq!((at(&rc, chain[2].word).tries, at(&rc, chain[2].word).successes), (1, 1));
        // more tries than the chain allows: the rest is the last step's
        let mut rc = Rc::new();
        rc.init(&HE80);
        rc.sent(&chain, 12, false);
        assert_eq!(at(&rc, chain[0].word).tries, 2);
        assert_eq!(at(&rc, chain[1].word).tries, 2);
        assert_eq!(at(&rc, chain[3].word).tries, 8);
        assert_eq!(at(&rc, chain[3].word).successes, 0);
    }

    #[test]
    fn climbs_to_what_the_channel_carries() {
        let mut rc = Rc::new();
        rc.init(&HE80);
        // everything gets through: the top
        run(&mut rc, 10000, 4000, 100);
        assert_eq!(rc.chain()[0], rc.candidates[12].word);
        // the channel gets worse: nothing above MCS 7 (360.3 Mbit/s)
        run(&mut rc, 3603, 4000, 100);
        assert_eq!(rc.chain()[0] & 0xf, 7);
        // and better again
        run(&mut rc, 10000, 6000, 100);
        assert_eq!(rc.chain()[0] & 0xf, 11);
    }

    #[test]
    fn falls_when_nothing_gets_through() {
        let mut rc = Rc::new();
        rc.init(&HE80);
        // only MCS 0 gets through, from a start in the middle
        run(&mut rc, 400, 3000, 100);
        assert_eq!(rc.chain()[0] & 0xf, 0);
    }

    #[test]
    fn a_fixed_rate_stays() {
        let mut rc = Rc::new();
        rc.init(&HE80);
        let w = rc.candidates[5].word;
        assert!(rc.fix(Some(w)));
        run(&mut rc, 10000, 2000, 100);
        assert_eq!(rc.chain(), [w; 4]);
        assert!(!rc.fix(Some(0x1234)));
        assert!(rc.fix(None));
        run(&mut rc, 10000, 6000, 100);
        assert_eq!(rc.chain()[0] & 0xf, 11);
    }

    #[test]
    fn trials_are_few_once_the_rates_are_known() {
        let mut rc = Rc::new();
        rc.init(&HE80);
        // nothing above MCS 7 gets through, everything up to it does
        run(&mut rc, 3603, 20000, 500);
        assert_eq!(rc.chain()[0] & 0xf, 7);
        let trials = run(&mut rc, 3603, 20000, 500);
        // 40 periods: the rates above that do not get through are due
        // every ninth, the one below every eleventh, three trials each
        // time; not one in every 50 frames (400)
        assert!(trials > 10 && trials < 80, "{trials} trials in 20000 frames");
        println!("{trials} trials in 20000 frames once the rates are known");
    }

    /// Frames in A-MPDUs, as under a Block Ack agreement: `periods` periods
    /// of `per_period` frames, 24 to an A-MPDU at the chain's first rate, a
    /// trial as one A-MPDU of its own. `through(rate)` says how many of
    /// `n` frames at a rate (100 kbit/s) get through. Returns, for each
    /// candidate, in how many periods it was tried.
    fn run_ampdus(rc: &mut Rc, periods: u32, per_period: u32, through: impl Fn(u16, u32) -> u32) -> [u32; CANDIDATES] {
        run_ampdus_by(rc, periods, per_period, |c, n| through(c.rate, n))
    }

    /// The same with `through` asked for a candidate.
    fn run_ampdus_by(rc: &mut Rc, periods: u32, per_period: u32, through: impl Fn(&Candidate, u32) -> u32) -> [u32; CANDIDATES] {
        let mut tried_in = [0; CANDIDATES];
        for _ in 0..periods {
            let mut tried = [false; CANDIDATES];
            let mut f = 0;
            let mut pending = 0; // frames of the A-MPDU being put together
            while f < per_period {
                let trial = rc.next_frame();
                f += 1;
                if let Some(word) = trial {
                    // the A-MPDU under way goes out, the trial's follows
                    let best = rc.chain()[0];
                    if pending != 0 {
                        rc.sent_ampdu(best, pending, through(&rc.candidates[rc.find(best).unwrap()], pending));
                        pending = 0;
                    }
                    let n = TRIAL_FRAMES as u32;
                    for _ in 1..n {
                        rc.next_frame();
                        f += 1;
                    }
                    let c = rc.find(word).unwrap();
                    tried[c] = true;
                    rc.sent_ampdu(word, n, through(&rc.candidates[c], n));
                    continue;
                }
                pending += 1;
                if pending == 24 {
                    let best = rc.chain()[0];
                    rc.sent_ampdu(best, pending, through(&rc.candidates[rc.find(best).unwrap()], pending));
                    pending = 0;
                }
                if rc.failing() {
                    rc.update();
                }
            }
            rc.update();
            for i in 0..CANDIDATES {
                tried_in[i] += tried[i] as u32;
            }
        }
        tried_in
    }

    #[test]
    fn faster_candidates_are_tried_when_due() {
        // HE at 40 MHz, as measured once:
        // MCS 9 nearly always gets through, MCS 10 four frames in five, MCS
        // 11 never
        let mut rc = Rc::new();
        rc.init(&Caps { width: 1, ..HE80 });
        let through = |rate: u16, n: u32| match rate {
            r if r <= 2294 => n - n / 12,
            r if r <= 2581 => n * 4 / 5,
            _ => 0,
        };
        run_ampdus(&mut rc, 30, 900, through);
        assert_eq!(rc.chain()[0] & 0xf, 9);
        let tried = run_ampdus(&mut rc, 90, 900, through);
        let (mcs10, mcs11) = (rc.find(5 << 11 | 1 << 7 | 10).unwrap(), rc.find(5 << 11 | 1 << 7 | 11).unwrap());
        // one that gets through nearly as well: every third period; one that
        // does not: every ninth
        assert!(tried[mcs10] >= 25 && tried[mcs10] <= 35, "MCS 10 tried in {} of 90 periods", tried[mcs10]);
        assert!(tried[mcs11] >= 8 && tried[mcs11] <= 12, "MCS 11 tried in {} of 90 periods", tried[mcs11]);
        // one that gets through a little is no rival: every fifth
        let little = |rate: u16, n: u32| match rate {
            r if r <= 2294 => n - n / 12,
            r if r <= 2581 => n / 5,
            _ => 0,
        };
        run_ampdus(&mut rc, 30, 900, little);
        let tried = run_ampdus(&mut rc, 90, 900, little);
        assert!(tried[mcs10] >= 14 && tried[mcs10] <= 22, "MCS 10 tried in {} of 90 periods", tried[mcs10]);
        // and none above one that does not
        let tried = run_ampdus(&mut rc, 90, 900, |rate, n| if rate <= 1720 { n - n / 12 } else { 0 });
        assert_eq!(rc.chain()[0] & 0xf, 7);
        let mcs8 = rc.find(5 << 11 | 1 << 7 | 8).unwrap();
        assert!(tried[mcs8] >= 8 && tried[mcs8] <= 13, "MCS 8 tried in {} of 90 periods", tried[mcs8]);
        assert!(tried[mcs11] <= 2, "MCS 11 tried in {} of 90 periods", tried[mcs11]);
        // two streams are another matter: here they get through where one
        // stream is at its end
        rc.init(&Caps { streams: 2, mcs_max: [11, 11, 0xff, 0xff], width: 1, ..HE80 });
        let by_mcs = |c: &Candidate, n: u32| if c.word & 0xf <= 5 { n - n / 24 } else { 0 };
        run_ampdus_by(&mut rc, 30, 900, by_mcs);
        assert_eq!(rc.chain()[0], 5 << 11 | 1 << 7 | 1 << 4 | 5);
    }

    /// Under a Block Ack agreement every A-MPDU goes at the chain's first
    /// rate, those of frames sent again too: the second gets no tries but
    /// trials. Without any, a rate that was the best until something else on
    /// the air made it lose half its frames for half a second keeps the
    /// estimate of that half second for good (seen: MCS 5
    /// for seconds at a place where MCS 6 lost nothing).
    #[test]
    fn the_second_rate_comes_back_after_a_disturbance() {
        let mut rc = Rc::new();
        rc.init(&Caps { width: 1, ..HE80 });
        // up to MCS 6 (154.8 Mbit/s) nearly all, MCS 7 six in ten
        let quiet = |rate: u16, n: u32| match rate {
            r if r <= 1548 => n - n / 24,
            r if r <= 1720 => n * 6 / 10,
            _ => 0,
        };
        let disturbed = |rate: u16, n: u32| if rate >= 1548 { n / 2 } else { n - n / 24 };
        run_ampdus(&mut rc, 50, 900, quiet);
        assert_eq!(rc.chain()[0] & 0xf, 6);
        run_ampdus(&mut rc, 5, 900, disturbed);
        assert_eq!(rc.chain()[0] & 0xf, 5);
        // two seconds of a quiet channel
        let mut periods = 0;
        while rc.chain()[0] & 0xf != 6 && periods < 600 {
            run_ampdus(&mut rc, 1, 900, quiet);
            periods += 1;
        }
        println!("back at the best rate after {periods} periods");
        assert!(periods <= 20, "still not at the best rate after {periods} periods");
    }

    #[test]
    fn quieter_copies() {
        let mut rc = Rc::new();
        rc.init(&PEER);
        // 13 rates, and MCS 5 to 11 once more, each behind its louder one
        assert_eq!(rc.count(), 20);
        for i in 1..rc.count() {
            let (a, b) = (rc.candidates[i - 1], rc.candidates[i]);
            assert!(a.rate <= b.rate);
            assert_eq!(b.word & word::QUIET != 0, a.rate == b.rate);
            assert_eq!(b.word & word::QUIET != 0, b.word == a.word | word::QUIET);
        }
        // the start is where it would be without them
        assert_eq!(rc.chain()[0], 5 << 11 | 1 << 7 | 5);
        // the next slower rate, as loud
        let at = |w: u16| rc.find(5 << 11 | 1 << 7 | w).unwrap();
        assert_eq!(rc.slower(at(word::QUIET | 8)), Some(at(word::QUIET | 7)));
        assert_eq!(rc.slower(at(8)), Some(at(7)));
        assert_eq!(rc.slower(at(word::QUIET | 5)), Some(at(4)));
        assert_eq!(rc.slower(at(5)), Some(at(4)));
        assert_eq!(rc.slower(0), None);
        // none for more than one stream, and none for legacy rates
        rc.init(&Caps { streams: 2, mcs_max: [11, 11, 0xff, 0xff], ..PEER });
        assert_eq!(rc.count(), 25);
        rc.init(&Caps { format: Format::Legacy, legacy: 0xfff, ..PEER });
        assert_eq!(rc.count(), 12);
    }

    /// A channel as measured once: as loud as the tables
    /// have it nothing above MCS 6 gets through; 3 dB quieter MCS 8 does.
    #[test]
    fn a_distorted_signal_is_sent_more_quietly() {
        let mut rc = Rc::new();
        rc.init(&PEER);
        let near = |c: &Candidate, n: u32| {
            let mcs = if c.rate == 86 { 0 } else { c.word & 0xf };
            match (c.word & word::QUIET != 0, mcs) {
                (false, 0..=4) | (false, 6) => n - n / 24,
                (false, 5) => n * 6 / 7,
                (false, 7) => n / 8,
                (true, ..=8) => n - n / 24,
                (true, 9) => n * 3 / 10,
                _ => 0,
            }
        };
        let mut periods = 0;
        while rc.chain()[0] != 5 << 11 | 1 << 7 | word::QUIET | 8 && periods < 100 {
            run_ampdus_by(&mut rc, 1, 900, near);
            periods += 1;
        }
        println!("at the best rate, more quietly, after {periods} periods");
        assert!(periods <= 10, "{periods} periods");
        let tried = run_ampdus_by(&mut rc, 90, 900, near);
        assert_eq!(rc.chain()[0], 5 << 11 | 1 << 7 | word::QUIET | 8);
        // the second is another rate, not the same again
        assert_eq!(rc.chain()[1], 5 << 11 | 1 << 7 | word::QUIET | 7);
        // what the looking around costs: of 90 periods with 1350 frames each
        let frames: u32 = tried.iter().sum::<u32>() * TRIAL_FRAMES as u32 * 3;
        println!("at most {frames} of {} frames in trials", 90 * 900);
        assert!(frames < 90 * 900 / 25);

        // Far away: the quieter ones do not get as far as the louder ones.
        let far = |c: &Candidate, n: u32| {
            let mcs = if c.rate == 86 { 0 } else { c.word & 0xf };
            let top = if c.word & word::QUIET != 0 { 5 } else { 6 };
            if mcs <= top { n - n / 24 } else { 0 }
        };
        let mut periods = 0;
        while rc.chain()[0] != 5 << 11 | 1 << 7 | 6 && periods < 100 {
            run_ampdus_by(&mut rc, 1, 900, far);
            periods += 1;
        }
        println!("back at the louder one after {periods} periods");
        assert!(periods <= 20, "{periods} periods");
        run_ampdus_by(&mut rc, 90, 900, far);
        assert_eq!(rc.chain()[0], 5 << 11 | 1 << 7 | 6);
    }

    /// Where both copies do as well, the looking around costs little.
    #[test]
    fn quieter_copies_cost_little() {
        let mut seed = 4711;
        let mut rc = Rc::new();
        rc.init(&Caps { quieter: true, ..HE80 });
        let warm = run_noisy(&mut rc, 2580, 5400, 20000, 500, &mut seed);
        let settled = run_noisy(&mut rc, 2580, 5400, 50000, 500, &mut seed);
        let light = run_noisy(&mut rc, 2580, 5400, 20000, 20, &mut seed);
        println!("with quieter copies, thousandths of the best single rate: warming up {warm}, settled {settled}, light traffic {light}");
        assert!(warm > 700 && settled > 870 && light > 780);
    }

    /// As measured (`throughput`): a tenth of the frames lost at MCS 9 is
    /// worse than next to none at MCS 8, a thirtieth is not.
    #[test]
    fn a_loss_costs_more_than_its_air_time() {
        let mut rc = Rc::new();
        rc.init(&PEER);
        let at = |mcs9: u32| {
            move |c: &Candidate, n: u32| match (c.word & word::QUIET != 0, c.word & 0xf) {
                (_, ..=4) => n,
                (true, ..=8) => n - n / 24,
                // (in A-MPDUs of 24 and trials of 8, on the average)
                (true, 9) => (n * mcs9 + 50) / 100,
                _ => 0,
            }
        };
        run_ampdus_by(&mut rc, 60, 900, at(88));
        assert_eq!(rc.chain()[0], 5 << 11 | 1 << 7 | word::QUIET | 8);
        run_ampdus_by(&mut rc, 60, 900, at(97));
        assert_eq!(rc.chain()[0], 5 << 11 | 1 << 7 | word::QUIET | 9);
    }

    #[test]
    fn one_lost_ampdu_does_not_end_a_rate() {
        let mut rc = Rc::new();
        rc.init(&HE80);
        run(&mut rc, 10000, 4000, 100);
        let best = rc.chain()[0];
        assert_eq!(best & 0xf, 11);
        // one A-MPDU lost whole among good ones: something else on the air (a
        // period of full traffic has some forty of them)
        for i in 0..10 {
            rc.sent_ampdu(best, 32, if i == 4 { 0 } else { 32 - i % 2 });
        }
        assert!(!rc.failing());
        rc.update();
        assert_eq!(rc.chain()[0], best);
        // three in a row and nothing through: the rate has stopped working,
        // and the update does not wait
        rc.sent_ampdu(best, 32, 0);
        rc.sent_ampdu(best, 32, 0);
        assert!(!rc.failing());
        rc.sent_ampdu(best, 32, 0);
        assert!(rc.failing());
        rc.update();
        assert_ne!(rc.chain()[0], best);
        assert!(!rc.failing());
        // tried again later and through: it is back at once, not smoothed
        // up from nothing
        rc.sent_ampdu(best, 8, 8);
        rc.update();
        assert_eq!(rc.chain()[0], best);
    }

    #[test]
    fn an_ampdu_counts_for_its_rate() {
        let mut rc = Rc::new();
        rc.init(&HE80);
        let w = rc.candidates[9].word;
        rc.sent_ampdu(w, 32, 24);
        rc.update();
        let c = rc.candidates[9];
        assert!(c.known);
        // three quarters
        assert!((c.probability as i32 - 0xc000).abs() < 4);
        // it is the only one known, and gets through: the best
        assert_eq!(rc.chain()[0], w);
    }
}
