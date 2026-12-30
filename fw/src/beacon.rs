// SPDX-License-Identifier: MIT
//! What changes in an access point's beacon from one to the next
//! (`docs/ap-mode.md`): the TIM, with its count to the next DTIM. No chip and no
//! address in here: `ap.rs` is around it, `fw/test-beacon.sh` tests it on the host.

/// Association ids below this can have frames announced. hostapd gives the lowest
/// free one, and there are far fewer stations.
pub const AIDS: usize = 256;
pub const BYTES: usize = AIDS / 8;
/// The longest element there can be.
pub const TIM_MAX: usize = 5 + BYTES;
const ELEMENT_TIM: u8 = 5;

pub struct Tim {
    /// For whom frames wait, by association id (bit 0 of byte 0 is not used: the
    /// group's bit has its own place in the element).
    waiting: [u8; BYTES],
    /// Beacons until the next DTIM, 0: the next beacon is one; a DTIM every so many (0
    /// before `start`: as 1).
    count: u8,
    period: u8,
}

impl Tim {
    pub const fn new() -> Tim {
        Tim { waiting: [0; BYTES], count: 0, period: 0 }
    }

    /// Nobody waits; the first beacon is a DTIM.
    pub fn start(&mut self, period: u8) {
        *self = Tim { period: period.max(1), ..Tim::new() };
    }

    /// Frames wait for station `aid`, or no more. False: there is no such id.
    pub fn set(&mut self, aid: usize, on: bool) -> bool {
        if aid == 0 || aid >= AIDS {
            return false;
        }
        let bit = 1 << (aid % 8);
        if on {
            self.waiting[aid / 8] |= bit;
        } else {
            self.waiting[aid / 8] &= !bit;
        }
        true
    }

    /// Is the next beacon a DTIM?
    pub fn dtim(&self) -> bool {
        self.count == 0
    }

    /// The element of the beacon about to go. `held`: for whom the firmware itself has
    /// frames, bits as the host's own (`set`). `group`: frames for the group are to
    /// follow it. They do behind a DTIM only, and only there it says so. Its length.
    pub fn element(&self, held: &[u8; BYTES], group: bool, out: &mut [u8; TIM_MAX]) -> usize {
        let mut bits = *held;
        bits.iter_mut().zip(&self.waiting).for_each(|(b, w)| *b |= w);
        // the part of the bitmap that is not empty, from an even byte on
        let first = bits.iter().position(|b| *b != 0).unwrap_or(0) & !1;
        let last = bits.iter().rposition(|b| *b != 0).unwrap_or(0);
        let n = last + 1 - first;
        out[0] = ELEMENT_TIM;
        out[1] = 3 + n as u8;
        out[2] = self.count;
        out[3] = self.period.max(1);
        out[4] = first as u8 | (group && self.dtim()) as u8;
        out[5..5 + n].copy_from_slice(&bits[first..=last]);
        5 + n
    }

    /// A beacon's time has passed, whether one went or not.
    pub fn next(&mut self) {
        self.count = if self.count == 0 { self.period.max(1) - 1 } else { self.count - 1 };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn element(t: &Tim, group: bool) -> Vec<u8> {
        let mut out = [0xee; TIM_MAX];
        let n = t.element(&[0; BYTES], group, &mut out);
        assert!(out[n..].iter().all(|b| *b == 0xee));
        out[..n].to_vec()
    }

    /// As a station reads it (9.4.2.5 of the standard).
    fn has(e: &[u8], aid: usize) -> bool {
        assert_eq!((e[0], e[1] as usize), (5, e.len() - 2));
        let first = (e[4] & 0xfe) as usize;
        aid / 8 >= first && e.get(5 + aid / 8 - first).is_some_and(|b| b >> (aid % 8) & 1 != 0)
    }

    #[test]
    fn nobody_waits() {
        let mut t = Tim::new();
        t.start(2);
        // one byte of the bitmap is always there
        assert_eq!(element(&t, false), [5, 4, 0, 2, 0, 0]);
    }

    #[test]
    fn every_station_by_itself() {
        for aid in 1..AIDS {
            let mut t = Tim::new();
            assert!(t.set(aid, true));
            let e = element(&t, false);
            assert!(e.len() <= 7, "{aid}: {e:?}");
            for other in 1..AIDS {
                assert_eq!(has(&e, other), other == aid, "{aid} {other}");
            }
            assert!(t.set(aid, false));
            assert_eq!(element(&t, false).len(), 6);
        }
    }

    #[test]
    fn some_together() {
        let mut t = Tim::new();
        let who = [1usize, 7, 8, 40, 41, 200, 255];
        for a in who {
            t.set(a, true);
        }
        let e = element(&t, true);
        assert!(e.len() <= TIM_MAX);
        for aid in 1..AIDS {
            assert_eq!(has(&e, aid), who.contains(&aid), "{aid}");
        }
        t.set(1, false);
        t.set(7, false);
        t.set(8, false);
        t.set(200, false);
        t.set(255, false);
        let e = element(&t, false);
        assert_eq!(e.len(), 7);
        assert!(has(&e, 40) && has(&e, 41) && !has(&e, 1));
    }

    #[test]
    fn the_firmware_has_some_too() {
        let mut t = Tim::new();
        t.set(3, true);
        let mut held = [0; BYTES];
        held[2] = 1 << 1; // 17
        let mut out = [0; TIM_MAX];
        let n = t.element(&held, false, &mut out);
        for aid in 1..AIDS {
            assert_eq!(has(&out[..n], aid), aid == 3 || aid == 17, "{aid}");
        }
        // and forgets it: what is held is asked for at every beacon
        assert!(!has(&element(&t, false), 17));
    }

    #[test]
    fn no_such_station() {
        let mut t = Tim::new();
        assert!(!t.set(0, true));
        assert!(!t.set(AIDS, true));
        assert_eq!(element(&t, false), [5, 4, 0, 1, 0, 0]);
    }

    #[test]
    fn the_count() {
        for period in 1..=5u8 {
            let mut t = Tim::new();
            t.start(period);
            for i in 0..20u8 {
                let e = element(&t, true);
                let left = (period - i % period) % period;
                assert_eq!(e[2], left, "{period} {i}");
                assert_eq!(e[3], period);
                // the group's bit in a DTIM only
                assert_eq!(e[4] & 1, (left == 0) as u8);
                assert_eq!(t.dtim(), left == 0);
                t.next();
            }
        }
        // a period of 0 is no period
        let mut t = Tim::new();
        t.start(0);
        t.next();
        assert!(t.dtim());
    }
}
