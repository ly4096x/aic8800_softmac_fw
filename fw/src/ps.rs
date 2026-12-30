// SPDX-License-Identifier: MIT
//! Power save's logic (`docs/power-save.md`): when a station
//! tells its access point that it sleeps, when the MAC may doze, when it has to
//! listen. No chip and no address in here: `power.rs` is around it, and
//! `fw/test-ps.sh` tests it on the host.
//!
//! Times are microseconds of a counter that wraps. Whoever calls passes the time,
//! does what comes back (`Do`), and calls `tick` at the time `next` says.
//!
//! The access point knows us as awake (`Off`, `Awake`) or as asleep (`Asleep`),
//! and keeps what it has for us in the second case until it hears otherwise. It
//! says so in every beacon (the TIM). So a mistake about what it believes shows
//! there: a beacon with our bit while we are awake is answered with a Null.

/// What the caller is to do.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Do {
    Nothing,
    /// The PM bit as given, and a Null frame that says so; then `null_done`.
    Null(bool),
    /// The PM bit off: the frame about to go says that we are awake.
    Awake,
}

#[derive(Clone, Copy, PartialEq, Debug)]
#[repr(u8)]
pub enum State {
    /// The host does not want it.
    Off,
    /// Wanted, but there was traffic a moment ago, or it does not work now.
    Awake,
    /// The Null with PM 1 is on its way.
    Asking,
    /// The access point keeps our frames: the MAC may doze between beacons.
    Asleep,
}

/// What a beacon's TIM says to one station.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Tim {
    /// Beacons until the next DTIM; 0: this is one.
    pub count: u8,
    /// Group-addressed frames follow this beacon (in a DTIM).
    pub group: bool,
    /// Frames for us wait.
    pub ours: bool,
}

const ELEMENT_TIM: u8 = 5;

/// The TIM among a beacon's elements, as station `aid` reads it. None: there is
/// none, or it is not whole.
pub fn tim(mut elements: &[u8], aid: u16) -> Option<Tim> {
    while let [id, len, rest @ ..] = elements {
        let len = *len as usize;
        if len > rest.len() {
            return None;
        }
        let (body, behind) = rest.split_at(len);
        if *id == ELEMENT_TIM {
            let [count, _period, control, bitmap @ ..] = body else {
                return None;
            };
            // the bitmap begins at an even byte of the whole one
            let first = (control & 0xfe) as usize;
            let aid = (aid & 0x3fff) as usize;
            let byte = (aid / 8).checked_sub(first).and_then(|i| bitmap.get(i)).copied().unwrap_or(0);
            return Some(Tim {
                count: *count,
                group: control & 1 != 0,
                ours: aid != 0 && byte & 1 << (aid % 8) != 0,
            });
        }
        elements = behind;
    }
    None
}

/// How long a beacon of `len` bytes is on the air, at the lowest rate of its band.
pub fn airtime(len: u32, five_ghz: bool) -> u32 {
    if five_ghz {
        20 + len * 8 / 6
    } else {
        192 + len * 8
    }
}

/// Awake so long before a beacon can begin.
const EARLY: u32 = 1_500;
/// A beacon that much behind its time is not coming.
const LATE: u32 = 10_000;
/// A doze shorter than this is not worth it.
const DOZE_MIN: u32 = 3_000;
/// A Null again after this; one without an answer is lost after that.
const RETRY: u32 = 5_000;
const ANSWER: u32 = 50_000;
const TRIES: u8 = 3;
/// So many beacons missed in a row, or Nulls not acknowledged, and it is not
/// tried again before so many beacons were heard.
const MISSED_MAX: u8 = 3;
const HOLD: u8 = 10;
/// Awake for the group's frames, for the first of ours, for our own to go out.
const GROUP_WAIT: u32 = 20_000;
const FETCH_WAIT: u32 = 30_000;
const BUSY_WAIT: u32 = 10_000;

/// `a - b`, for times.
fn from(b: u32, a: u32) -> i32 {
    a.wrapping_sub(b) as i32
}

fn later(a: u32, b: u32) -> u32 {
    if from(a, b) > 0 {
        b
    } else {
        a
    }
}

/// When beacons come. A beacon is never early, but often late (the channel is
/// busy, or we are): the earliest ones say when they are due. What it is late by
/// is not carried on, and a little is given each time for the two clocks' drift.
struct Beacons {
    interval: u32,
    /// The time the last one was due; whether there was one.
    at: u32,
    heard: bool,
    /// How many in a row came well behind that, and by how much at least.
    late: u8,
    least: u32,
}

impl Beacons {
    const DRIFT: u32 = 20;
    /// Well behind so often in a row, and it is not the channel: the access
    /// point's time has moved. Not taken for that too soon: the next one in time
    /// would be missed, where one that is late only costs the wait. It is
    /// another thing for those that come when they are not waited for any more.
    const WELL_BEHIND: u32 = 2_000;
    const MOVED: u8 = 32;
    const MOVED_FAR: u8 = 4;
    const FORGET: u32 = 16;

    fn anchor(&mut self, now: u32) {
        self.at = now;
        self.heard = true;
        self.late = 0;
    }

    fn hear(&mut self, now: u32) {
        let since = now.wrapping_sub(self.at);
        if self.interval == 0 || !self.heard || since > Self::FORGET * self.interval {
            self.anchor(now);
            return;
        }
        let n = (since + self.interval / 2) / self.interval;
        let due = self.at.wrapping_add(n * (self.interval + Self::DRIFT));
        let behind = from(due, now);
        if n == 0 || behind <= 0 {
            self.anchor(now);
            return;
        }
        let behind = behind as u32;
        self.at = due;
        if behind < Self::WELL_BEHIND {
            self.late = 0;
            return;
        }
        self.least = if self.late == 0 { behind } else { self.least.min(behind) };
        self.late += 1;
        if self.late >= Self::MOVED || self.least >= LATE && self.late >= Self::MOVED_FAR {
            self.at = due.wrapping_add(self.least);
            self.late = 0;
        }
    }

    /// Is it known when the next one comes?
    fn known(&self, now: u32) -> bool {
        self.interval != 0 && self.heard && now.wrapping_sub(self.at) < 3 * self.interval
    }

    /// The first one due after `now`.
    fn next(&self, now: u32) -> u32 {
        if !self.known(now) {
            return now.wrapping_add(self.interval);
        }
        let mut t = self.at.wrapping_add(self.interval);
        while from(now, t) <= 0 {
            t = t.wrapping_add(self.interval);
        }
        t
    }
}

pub struct Ps {
    state: State,
    /// Asleep after so long without traffic.
    idle: u32,
    /// `Awake`: ask then; `Asking`: the Null again, or given up for lost.
    until: u32,
    /// `Asking`: Nulls not acknowledged; one is on its way.
    tries: u8,
    waiting: bool,
    /// Beacons to hear before asking again.
    hold: u8,
    /// Nulls with PM 0 the access point may still need, and when the next.
    owed: u8,
    owed_at: u32,
    /// `Asleep`: the next beacon is due then; missed in a row; awake until one
    /// is heard; awake for the group's frames, until then.
    due: u32,
    missed: u8,
    listen: bool,
    group: bool,
    group_until: u32,
    /// The last beacon's time on the air.
    airtime: u32,
    beacons: Beacons,
}

impl Ps {
    pub const fn new() -> Ps {
        Ps {
            state: State::Off,
            idle: 0,
            until: 0,
            tries: 0,
            waiting: false,
            hold: 0,
            owed: 0,
            owed_at: 0,
            due: 0,
            missed: 0,
            listen: false,
            group: false,
            group_until: 0,
            airtime: 0,
            beacons: Beacons { interval: 0, at: 0, heard: false, late: 0, least: 0 },
        }
    }

    pub fn state(&self) -> State {
        self.state
    }

    /// The host wants it (with the beacons `interval` apart, asleep after `idle`).
    pub fn on(&mut self, now: u32, interval: u32, idle: u32) -> Do {
        if self.beacons.interval != interval {
            self.beacons.interval = interval;
            self.beacons.heard = false;
        }
        self.idle = idle;
        if self.state == State::Off {
            self.hold = 0;
            self.awake(now, idle);
        }
        Do::Nothing
    }

    /// The host does not want it (any more).
    pub fn off(&mut self, now: u32) -> Do {
        let told = matches!(self.state, State::Asking | State::Asleep);
        self.state = State::Off;
        if told {
            self.say_awake(now)
        } else {
            Do::Nothing
        }
    }

    /// There is no access point any more.
    pub fn gone(&mut self) {
        self.state = State::Off;
        self.owed = 0;
        self.beacons.heard = false;
    }

    /// The radio is on another channel, or was: when beacons come is not known.
    pub fn moved(&mut self, now: u32) {
        self.beacons.heard = false;
        self.listen = true;
        self.due = now.wrapping_add(self.beacons.interval);
    }

    /// The MAC was started anew: its PM bit is off, and a Null may be lost.
    pub fn restarted(&mut self, now: u32) -> Do {
        if matches!(self.state, State::Off | State::Awake) {
            return Do::Nothing;
        }
        self.awake(now, self.idle);
        self.say_awake(now)
    }

    fn awake(&mut self, now: u32, stay: u32) {
        self.state = State::Awake;
        self.until = now.wrapping_add(stay);
    }

    fn say_awake(&mut self, now: u32) -> Do {
        self.owed = TRIES;
        self.owed_at = now.wrapping_add(ANSWER);
        Do::Null(false)
    }

    /// It does not work now: not again before some beacons were heard.
    fn give_up(&mut self, now: u32) -> Do {
        self.hold = HOLD;
        self.awake(now, self.idle);
        self.say_awake(now)
    }

    fn ask(&mut self, now: u32) -> Do {
        self.state = State::Asking;
        self.waiting = true;
        self.until = now.wrapping_add(ANSWER);
        Do::Null(true)
    }

    /// A frame of the host's is about to go out.
    pub fn sending(&mut self, now: u32) -> Do {
        match self.state {
            State::Off => Do::Nothing,
            State::Awake => {
                self.until = later(self.until, now.wrapping_add(self.idle));
                Do::Nothing
            }
            State::Asking | State::Asleep => {
                // should the access point not get it, its next beacon says so
                self.awake(now, self.idle);
                Do::Awake
            }
        }
    }

    /// A frame of the access point's that is no beacon: to the group or to us;
    /// "more data" set.
    pub fn received(&mut self, now: u32, group: bool, more: bool) {
        match self.state {
            State::Awake if !group => self.until = later(self.until, now.wrapping_add(self.idle)),
            State::Asleep if group && self.group => {
                self.group = more;
                self.group_until = now.wrapping_add(GROUP_WAIT);
            }
            _ => {}
        }
    }

    pub fn beacon(&mut self, now: u32, tim: Option<Tim>, airtime: u32) -> Do {
        self.beacons.hear(now);
        self.airtime = airtime;
        self.missed = 0;
        match self.state {
            State::Off | State::Asking => Do::Nothing,
            State::Awake => {
                self.hold = self.hold.saturating_sub(1);
                if self.owed == 0 && tim.is_some_and(|t| t.ours) {
                    // it takes us to be asleep
                    self.until = later(self.until, now.wrapping_add(FETCH_WAIT));
                    return self.say_awake(now);
                }
                Do::Nothing
            }
            State::Asleep => {
                self.due = self.beacons.next(now);
                self.group = false;
                // one that does not say what waits: awake until one does
                self.listen = tim.is_none();
                let Some(tim) = tim else {
                    return Do::Nothing;
                };
                if tim.ours {
                    self.awake(now, FETCH_WAIT);
                    return self.say_awake(now);
                }
                if tim.count == 0 && tim.group {
                    self.group = true;
                    self.group_until = now.wrapping_add(GROUP_WAIT);
                }
                Do::Nothing
            }
        }
    }

    /// A Null with this PM bit is through, or could not be sent.
    pub fn null_done(&mut self, now: u32, pm: bool, acked: bool) -> Do {
        if !pm {
            if acked {
                self.owed = 0;
            } else if self.owed != 0 {
                self.owed_at = now.wrapping_add(RETRY);
            }
            return Do::Nothing;
        }
        if self.state != State::Asking || !self.waiting {
            return Do::Nothing;
        }
        self.waiting = false;
        if acked {
            self.state = State::Asleep;
            self.tries = 0;
            self.missed = 0;
            self.group = false;
            self.listen = !self.beacons.known(now);
            self.due = self.beacons.next(now);
            return Do::Nothing;
        }
        self.tries += 1;
        if self.tries >= TRIES {
            self.tries = 0;
            return self.give_up(now);
        }
        self.until = now.wrapping_add(RETRY);
        Do::Nothing
    }

    /// The time `next` said is there. `busy`: frames are with the MAC.
    pub fn tick(&mut self, now: u32, busy: bool) -> Do {
        let past = |t: u32| from(t, now) >= 0;
        match self.state {
            State::Off | State::Awake if self.owed != 0 && past(self.owed_at) => {
                self.owed -= 1;
                if self.owed != 0 {
                    self.owed_at = now.wrapping_add(ANSWER);
                    return Do::Null(false);
                }
                Do::Nothing
            }
            State::Awake if past(self.until) => {
                if busy {
                    self.until = now.wrapping_add(BUSY_WAIT);
                } else if self.hold != 0 || self.owed != 0 || !self.beacons.known(now) {
                    self.until = now.wrapping_add(self.idle.max(BUSY_WAIT));
                } else {
                    self.tries = 0;
                    return self.ask(now);
                }
                Do::Nothing
            }
            State::Asking if past(self.until) => {
                if self.waiting {
                    self.null_done(now, true, false)
                } else {
                    self.ask(now)
                }
            }
            State::Asleep => {
                if self.group && past(self.group_until) {
                    self.group = false;
                }
                if past(self.due.wrapping_add(LATE)) {
                    self.missed += 1;
                    if self.missed >= MISSED_MAX {
                        self.missed = 0;
                        return self.give_up(now);
                    }
                    self.due = self.due.wrapping_add(self.beacons.interval);
                    self.listen = true;
                }
                Do::Nothing
            }
            _ => Do::Nothing,
        }
    }

    /// The MAC has to listen from then on.
    fn wake(&self) -> u32 {
        self.due.wrapping_sub(self.airtime + EARLY)
    }

    /// When `tick` is to be called next.
    pub fn next(&self, now: u32) -> Option<u32> {
        let sooner = |a: u32, b: u32| if from(a, b) < 0 { b } else { a };
        match self.state {
            State::Off if self.owed == 0 => None,
            State::Off => Some(self.owed_at),
            State::Awake if self.owed != 0 => Some(sooner(self.until, self.owed_at)),
            State::Awake | State::Asking => Some(self.until),
            State::Asleep => {
                let mut t = self.due.wrapping_add(LATE);
                if !self.listen && from(now, self.wake()) > 0 {
                    t = self.wake();
                }
                Some(if self.group { sooner(t, self.group_until) } else { t })
            }
        }
    }

    /// Is there time for a doze? It ends at the latest when `next` says.
    pub fn may_doze(&self, now: u32) -> bool {
        self.state == State::Asleep && !self.listen && !self.group && from(now, self.wake()) > DOZE_MIN as i32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TU100: u32 = 102_400;
    const IDLE: u32 = 100_000;
    const AIR: u32 = 420;
    const NONE_FOR_US: Tim = Tim { count: 1, group: false, ours: false };

    /// An access point's beacons and our side, driven the way `power.rs` does it.
    struct Bench {
        ps: Ps,
        now: u32,
        next_beacon: u32,
        /// What the access point does: acknowledges, beacons at all, the TIM.
        acks: bool,
        beacons: bool,
        tim: Tim,
        /// What it believes, and what was seen.
        pm: bool,
        nulls: Vec<bool>,
        dozed: u64,
        missed_asleep: u32,
    }

    impl Bench {
        fn new(start: u32) -> Bench {
            Bench {
                ps: Ps::new(),
                now: start,
                next_beacon: start.wrapping_add(7_000),
                acks: true,
                beacons: true,
                tim: NONE_FOR_US,
                pm: false,
                nulls: vec![],
                dozed: 0,
                missed_asleep: 0,
            }
        }

        fn act(&mut self, d: Do) {
            if let Do::Null(pm) = d {
                self.nulls.push(pm);
                self.now = self.now.wrapping_add(300);
                if self.acks {
                    self.pm = pm;
                }
                let d = self.ps.null_done(self.now, pm, self.acks);
                self.act(d);
            } else if d == Do::Awake && self.acks {
                self.pm = false;
            }
        }

        /// The time goes on by `us`, with ticks when they are asked for.
        fn run(&mut self, us: u32) {
            let end = self.now.wrapping_add(us);
            while from(self.now, end) > 0 {
                let mut to = later(self.now, end);
                let mut what = 0;
                if let Some(t) = self.ps.next(self.now) {
                    if from(to, t) < 0 {
                        to = t;
                        what = 1;
                    }
                }
                if from(to, self.next_beacon) < 0 {
                    to = self.next_beacon;
                    what = 2;
                }
                let step = from(self.now, to).max(0) as u32;
                // on the air from `airtime` before it is through
                let dozing = self.ps.may_doze(self.now);
                if dozing {
                    self.dozed += step as u64;
                }
                self.now = self.now.wrapping_add(step);
                match what {
                    1 => {
                        let d = self.ps.tick(self.now, false);
                        self.act(d);
                    }
                    2 => {
                        self.next_beacon = self.next_beacon.wrapping_add(TU100);
                        if dozing {
                            self.missed_asleep += 1;
                        } else if self.beacons {
                            let d = self.ps.beacon(self.now, Some(self.tim), AIR);
                            self.act(d);
                        }
                    }
                    _ => {}
                }
            }
        }

        fn on(&mut self) {
            let d = self.ps.on(self.now, TU100, IDLE);
            self.act(d);
        }
    }

    fn asleep(start: u32) -> Bench {
        let mut b = Bench::new(start);
        b.on();
        b.run(300_000);
        assert_eq!(b.ps.state(), State::Asleep);
        assert_eq!(b.nulls, [true]);
        assert!(b.pm);
        b
    }

    fn element(id: u8, body: &[u8]) -> Vec<u8> {
        let mut v = vec![id, body.len() as u8];
        v.extend_from_slice(body);
        v
    }

    #[test]
    fn tim_bits() {
        let mut e = element(0, b"net");
        e.extend(element(1, &[0x8c, 0x12]));
        e.extend(element(5, &[0, 2, 1, 0b0000_0110]));
        assert_eq!(tim(&e, 1), Some(Tim { count: 0, group: true, ours: true }));
        assert_eq!(tim(&e, 3), Some(Tim { count: 0, group: true, ours: false }));
        // the bits beyond the bitmap are not set
        assert_eq!(tim(&e, 9).unwrap().ours, false);
        // as in the association response, with its two upper bits
        assert_eq!(tim(&e, 0xc001).unwrap().ours, true);
    }

    #[test]
    fn tim_with_an_offset() {
        // the bitmap begins at byte 4: stations 32 to 47
        let e = element(5, &[1, 3, 4, 0x01, 0x80]);
        assert_eq!(tim(&e, 32).unwrap().ours, true);
        assert_eq!(tim(&e, 47).unwrap().ours, true);
        assert_eq!(tim(&e, 1).unwrap().ours, false);
        assert_eq!(tim(&e, 48).unwrap().ours, false);
        assert_eq!(tim(&e, 33).unwrap(), Tim { count: 1, group: false, ours: false });
    }

    #[test]
    fn tim_not_whole() {
        assert_eq!(tim(&[], 1), None);
        assert_eq!(tim(&[5], 1), None);
        assert_eq!(tim(&[5, 4, 0, 1, 0], 1), None);
        assert_eq!(tim(&[5, 2, 0, 1], 1), None);
        assert_eq!(tim(&element(0, b"net"), 1), None);
    }

    #[test]
    fn off_does_nothing() {
        let mut b = Bench::new(0);
        b.run(2_000_000);
        assert!(b.nulls.is_empty());
        assert_eq!(b.dozed, 0);
        assert_eq!(b.ps.next(b.now), None);
        assert_eq!(b.ps.sending(b.now), Do::Nothing);
        b.tim.ours = true;
        b.run(200_000);
        assert!(b.nulls.is_empty());
    }

    #[test]
    fn sleeps_and_hears_every_beacon() {
        let mut b = asleep(1000);
        b.dozed = 0;
        b.run(100 * TU100);
        assert_eq!(b.missed_asleep, 0);
        assert_eq!(b.nulls, [true]);
        let share = b.dozed as f64 / (100 * TU100) as f64;
        assert!(share > 0.95, "{share}");
    }

    #[test]
    fn the_counter_wraps() {
        for before in [50_000u32, 250_000, 400_000, 1_000_000] {
            let mut b = asleep(0u32.wrapping_sub(before));
            b.run(20 * TU100);
            assert_eq!(b.ps.state(), State::Asleep);
            assert_eq!(b.nulls, [true]);
            assert_eq!(b.missed_asleep, 0);
        }
    }

    #[test]
    fn traffic_keeps_awake() {
        let mut b = Bench::new(0);
        b.on();
        for _ in 0..50 {
            b.run(60_000);
            assert_eq!(b.ps.sending(b.now), Do::Nothing);
            b.run(30_000);
            b.ps.received(b.now, false, false);
        }
        assert_eq!(b.ps.state(), State::Awake);
        assert!(b.nulls.is_empty());
        b.run(IDLE + 1000);
        assert_eq!(b.ps.state(), State::Asleep);
        // the group's frames do not
        let mut b = Bench::new(0);
        b.on();
        for _ in 0..10 {
            b.run(30_000);
            b.ps.received(b.now, true, false);
        }
        assert_eq!(b.ps.state(), State::Asleep);
    }

    #[test]
    fn frames_with_the_mac_come_first() {
        let mut p = Ps::new();
        p.on(0, TU100, IDLE);
        p.beacon(50_000, Some(NONE_FOR_US), AIR);
        assert_eq!(p.tick(IDLE, true), Do::Nothing);
        assert_eq!(p.next(IDLE), Some(IDLE + BUSY_WAIT));
        assert_eq!(p.tick(IDLE + BUSY_WAIT, false), Do::Null(true));
    }

    #[test]
    fn a_frame_to_send_wakes_at_once() {
        let mut b = asleep(0);
        let d = b.ps.sending(b.now);
        assert_eq!(d, Do::Awake);
        assert!(!b.ps.may_doze(b.now));
        b.act(d);
        assert!(!b.pm);
        b.run(IDLE + 5_000);
        assert_eq!(b.nulls, [true, true]);
    }

    #[test]
    fn a_frame_that_said_awake_and_was_lost() {
        let mut b = asleep(0);
        assert_eq!(b.ps.sending(b.now), Do::Awake);
        // the access point did not hear it, and has something for us
        b.tim.ours = true;
        while b.nulls.len() < 2 {
            b.run(1_000);
            assert_eq!(b.ps.state(), State::Awake);
        }
        assert_eq!(b.nulls, [true, false]);
        assert!(!b.pm);
    }

    #[test]
    fn fetches_what_waits() {
        let mut b = asleep(0);
        b.tim.ours = true;
        let since = b.now;
        while b.nulls.len() < 2 {
            b.run(1_000);
        }
        assert!(b.now - since < TU100 + 2_000);
        assert_eq!(b.nulls, [true, false]);
        assert!(!b.pm);
        assert_eq!(b.ps.state(), State::Awake);
        b.tim.ours = false;
        b.ps.received(b.now, false, true);
        b.run(IDLE / 2);
        assert_eq!(b.ps.state(), State::Awake);
        b.run(IDLE);
        assert_eq!(b.ps.state(), State::Asleep);
        assert_eq!(b.nulls, [true, false, true]);
    }

    #[test]
    fn nothing_comes_after_all() {
        let mut b = asleep(0);
        b.tim.ours = true;
        while b.nulls.len() < 2 {
            b.run(1_000);
        }
        b.tim.ours = false;
        b.run(FETCH_WAIT + 2_000);
        assert_eq!(b.ps.state(), State::Asleep);
    }

    #[test]
    fn the_groups_frames() {
        let mut b = asleep(0);
        b.tim = Tim { count: 0, group: true, ours: false };
        while b.ps.next(b.now) != Some(b.ps.group_until) || !b.ps.group {
            b.run(1_000);
        }
        assert!(!b.ps.may_doze(b.now));
        b.ps.received(b.now, true, true);
        assert!(!b.ps.may_doze(b.now));
        b.ps.received(b.now, true, false);
        assert!(b.ps.may_doze(b.now));
        // and when none comes
        b.run(TU100);
        let mut waited = 0;
        while !b.ps.may_doze(b.now) {
            b.run(1_000);
            waited += 1;
            assert!(waited < 40);
        }
        assert_eq!(b.nulls, [true]);
        // a beacon that is no DTIM has none behind it
        b.tim.count = 1;
        b.run(TU100);
        assert!(!b.ps.group);
    }

    #[test]
    fn no_acknowledgement() {
        let mut b = Bench::new(0);
        b.acks = false;
        b.on();
        b.run(300_000);
        // three times, then awake, and said so
        assert_eq!(b.nulls[..3], [true; 3]);
        assert_eq!(b.nulls[3..], [false; 3]);
        assert_eq!(b.ps.state(), State::Awake);
        assert_eq!(b.dozed, 0);
        b.run(400_000);
        assert_eq!(b.nulls.len(), 6);
        b.acks = true;
        b.run(HOLD as u32 * TU100);
        assert_eq!(b.ps.state(), State::Asleep);
    }

    #[test]
    fn a_null_nobody_confirms() {
        let mut p = Ps::new();
        p.on(0, TU100, IDLE);
        p.beacon(50_000, Some(NONE_FOR_US), AIR);
        assert_eq!(p.tick(IDLE, false), Do::Null(true));
        let mut now = IDLE;
        let mut sent = 1;
        while p.state() == State::Asking {
            now = p.next(now).unwrap();
            if p.tick(now, false) == Do::Null(true) {
                sent += 1;
            }
            assert!(now < 1_000_000);
        }
        assert_eq!(sent, TRIES as u32);
        assert_eq!(p.state(), State::Awake);
        // one that comes after all changes nothing
        assert_eq!(p.null_done(now, true, true), Do::Nothing);
        assert_eq!(p.state(), State::Awake);
    }

    #[test]
    fn the_access_point_is_gone() {
        let mut b = asleep(0);
        b.beacons = false;
        b.run(TU100 + LATE);
        b.dozed = 0;
        b.run(TU100);
        assert_eq!(b.dozed, 0);
        assert_eq!(b.ps.state(), State::Asleep);
        b.run(2 * TU100);
        assert_eq!(b.ps.state(), State::Awake);
        assert_eq!(b.nulls, [true, false]);
        b.run(20 * TU100);
        assert_eq!(b.nulls.len(), 2);
        b.beacons = true;
        b.run((HOLD as u32 + 4) * TU100);
        assert_eq!(b.ps.state(), State::Asleep);
    }

    #[test]
    fn one_beacon_missed() {
        let mut b = asleep(0);
        b.beacons = false;
        b.run(TU100);
        b.beacons = true;
        b.run(2 * TU100);
        assert_eq!(b.ps.state(), State::Asleep);
        assert_eq!(b.nulls, [true]);
        b.dozed = 0;
        b.run(10 * TU100);
        assert!(b.dozed > 9 * TU100 as u64);
    }

    #[test]
    fn beacons_that_are_late() {
        // up to 8 ms behind, in no order, and one in five on time
        let mut b = asleep(0);
        let grid = b.next_beacon;
        let mut x = 12345u32;
        for i in 0..400u32 {
            x = x.wrapping_mul(1103515245).wrapping_add(12345);
            let late = if i % 5 == 0 { 0 } else { (x >> 16) % 8_000 };
            b.next_beacon = grid + i * TU100 + late;
            let to = b.next_beacon + 9_000;
            b.run(to - b.now);
        }
        assert_eq!(b.missed_asleep, 0);
        assert_eq!(b.nulls, [true]);
    }

    #[test]
    fn clocks_that_differ() {
        // 100 ppm either way is 10 us an interval
        for d in [-10i32, 10] {
            let mut b = asleep(0);
            for _ in 0..3_000 {
                b.run(TU100);
                b.next_beacon = b.next_beacon.wrapping_add(d as u32);
            }
            assert_eq!(b.missed_asleep, 0, "{d}");
            assert_eq!(b.nulls, [true], "{d}");
        }
    }

    #[test]
    fn beacons_at_another_time() {
        // the access point has begun anew: earlier and later by any amount
        for by in [3_000u32, 20_000, 51_000, 60_000, 99_000] {
            let mut b = asleep(0);
            b.next_beacon += by;
            b.run(30 * TU100);
            b.missed_asleep = 0;
            b.dozed = 0;
            b.run(20 * TU100);
            assert_eq!(b.missed_asleep, 0, "{by}");
            assert_eq!(b.ps.state(), State::Asleep, "{by}");
            assert!(b.dozed > 18 * TU100 as u64, "{by}: {}", b.dozed);
        }
    }

    #[test]
    fn off_while_asleep() {
        let mut b = asleep(0);
        let d = b.ps.off(b.now);
        assert_eq!(d, Do::Null(false));
        b.act(d);
        assert!(!b.pm);
        assert_eq!(b.ps.next(b.now), None);
        b.run(10 * TU100);
        assert_eq!(b.nulls, [true, false]);
    }

    #[test]
    fn off_and_not_acknowledged() {
        let mut b = asleep(0);
        b.acks = false;
        let d = b.ps.off(b.now);
        b.act(d);
        b.run(500_000);
        assert_eq!(b.nulls[1..], [false; 3]);
        assert_eq!(b.ps.next(b.now), None);
    }

    #[test]
    fn off_and_on_again_quickly() {
        let mut b = asleep(0);
        let d = b.ps.off(b.now);
        assert_eq!(d, Do::Null(false));
        // on again before that one is through
        b.on();
        assert_eq!(b.ps.state(), State::Awake);
        b.act(d);
        b.run(2 * TU100);
        assert_eq!(b.ps.state(), State::Asleep);
        assert_eq!(b.nulls, [true, false, true]);
    }

    #[test]
    fn another_channel() {
        let mut b = asleep(0);
        b.ps.moved(b.now);
        assert!(!b.ps.may_doze(b.now));
        b.next_beacon = b.now + 40_000;
        b.run(39_000);
        assert!(!b.ps.may_doze(b.now));
        b.run(2_000);
        assert!(b.ps.may_doze(b.now));
        assert_eq!(b.nulls, [true]);
    }

    #[test]
    fn the_mac_started_anew() {
        let mut b = asleep(0);
        let d = b.ps.restarted(b.now);
        assert_eq!(d, Do::Null(false));
        b.act(d);
        b.run(2 * TU100);
        assert_eq!(b.ps.state(), State::Asleep);
        b.ps.gone();
        assert_eq!(b.ps.next(b.now), None);
        assert_eq!(b.ps.restarted(b.now), Do::Nothing);
    }

    #[test]
    fn a_beacon_without_a_tim() {
        let mut b = asleep(0);
        assert_eq!(b.ps.beacon(b.now, None, AIR), Do::Nothing);
        assert!(!b.ps.may_doze(b.now));
    }
}
