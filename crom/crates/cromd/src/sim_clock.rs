// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! How the clock of a domain follows `/clock` (D-148): between two of its messages time
//! goes on at the pace the simulator has shown, for a short while and no more.
//!
//! `/clock` reaches the daemon through a bridge and a router, and now and then a message
//! is late. A clock that only moved when one arrives would make every cycle of the domain
//! late with it. So, once a steady stream of them has shown how fast the simulator goes,
//! the clock runs on by itself between messages; one that says a later time moves it
//! forward; one that says an earlier time than the clock shows was late, or the simulator
//! slowed down: the clock is never taken back, it goes on more slowly until the simulator
//! is there. Without a message that advances time for [`HORIZON_NS`], or with messages
//! that repeat a time the clock is well past, the clock stands still: a simulator that
//! pauses leaves it at most that far ahead.

use std::collections::VecDeque;

/// How long, on the wall, the clock goes on by itself after the last message that
/// advanced time.
pub const HORIZON_NS: u64 = 50_000_000;
/// How many of the last messages say how fast the simulator goes.
const WINDOW: usize = 64;
/// The fewest of them that do, and the least time they must span on the wall.
const STEADY: usize = 8;
const STEADY_SPAN_NS: u64 = 5_000_000;
/// Older than this on the wall, a message says nothing of the pace of now.
const RECENT_NS: u64 = 500_000_000;
/// This far ahead of what a message says, by the time of the simulator, the clock goes at
/// half the pace (less ahead, in proportion), and stops if the simulator does not move.
const AHEAD_NS: i64 = 5_000_000;
/// No simulator is taken to go faster than this.
const FASTEST: f64 = 100.0;

/// What to do with the clock for a message of `/clock`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Move {
    /// It is this time, and it goes on at this pace.
    Set(i64, f64),
    /// It goes on from what it shows, at this pace.
    Pace(f64),
    /// Time went back: the simulator started again.
    Reset(i64),
}

/// What the messages of `/clock` have shown of the simulator.
#[derive(Debug, Default)]
pub struct Follower {
    // When each of the last messages came (monotonic) and the time it said.
    seen: VecDeque<(u64, i64)>,
    // The time the last message said, taught something or not.
    said: Option<i64>,
    // When the last one that advanced time came.
    advanced: Option<u64>,
}

impl Follower {
    /// A message that says `sim_ns` came at `mono_ns`, while the clock showed `shown_ns`.
    pub fn message(&mut self, mono_ns: u64, sim_ns: i64, shown_ns: i64) -> Move {
        let last = self.said.replace(sim_ns);
        if last.is_some_and(|said| sim_ns < said) {
            self.seen.clear();
            self.seen.push_back((mono_ns, sim_ns));
            self.advanced = Some(mono_ns);
            return Move::Reset(sim_ns);
        }
        let moved = !last.is_some_and(|said| sim_ns <= said);
        if moved {
            self.advanced = Some(mono_ns);
        }
        let ahead = shown_ns.saturating_sub(sim_ns);
        self.seen.push_back((mono_ns, sim_ns));
        while self.seen.len() > WINDOW
            || self.seen.front().is_some_and(|(came, _)| mono_ns.saturating_sub(*came) > RECENT_NS)
        {
            self.seen.pop_front();
        }
        let pace = self.pace();
        if ahead <= 0 {
            Move::Set(sim_ns, pace)
        } else if ahead > AHEAD_NS && !moved {
            // Well past a simulator that stands still: it waits there.
            Move::Pace(0.0)
        } else {
            // A message that was late, or a simulator that slowed down: never back, and
            // the further ahead the slower, so that the simulator catches up.
            let slower = 0.5 * (ahead as f64 / AHEAD_NS as f64).min(1.0);
            Move::Pace(pace * (1.0 - slower))
        }
    }

    /// How fast the simulator goes, by its last messages: its time over the wall's. Zero
    /// until a steady stream of them says.
    ///
    /// A message that came late says an older time than it should, never a newer one. So
    /// the pace is told by the messages that were least late: the one of the older half of
    /// those seen and the one of the newer half, and the slope between the two. One held
    /// somewhere for a while, and those that come in a burst behind it, do not count.
    pub fn pace(&self) -> f64 {
        let (Some((first_came, first_said)), Some((last_came, last_said))) = (self.seen.front(), self.seen.back())
        else {
            return 0.0;
        };
        let wall = last_came.saturating_sub(*first_came);
        if self.seen.len() < STEADY || wall < STEADY_SPAN_NS {
            return 0.0;
        }
        // A first idea of the pace, to tell which were least late.
        let rough = last_said.saturating_sub(*first_said) as f64 / wall as f64;
        let lead =
            |&&(came, said): &&(u64, i64)| (said - first_said) as f64 - came.saturating_sub(*first_came) as f64 * rough;
        let least_late =
            |half: &mut dyn Iterator<Item = &(u64, i64)>| half.max_by(|a, b| lead(a).total_cmp(&lead(b))).copied();
        let middle = self.seen.len() / 2;
        let older = least_late(&mut self.seen.iter().take(middle));
        let newer = least_late(&mut self.seen.iter().skip(middle));
        let pace = match (older, newer) {
            (Some((came_a, said_a)), Some((came_b, said_b))) if came_b > came_a => {
                said_b.saturating_sub(said_a) as f64 / (came_b - came_a) as f64
            }
            _ => rough,
        };
        if pace.is_finite() && pace > 0.0 {
            pace.min(FASTEST)
        } else {
            0.0
        }
    }

    /// Whether, at `mono_ns`, the clock went on by itself for long enough: it stands
    /// still from now on, until a message advances time again. Said once.
    pub fn overdue(&mut self, mono_ns: u64) -> bool {
        match self.advanced {
            Some(at) if mono_ns.saturating_sub(at) >= HORIZON_NS => {
                self.advanced = None;
                // What was seen says nothing of the pace after a pause.
                self.seen.clear();
                true
            }
            _ => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: u64 = 1_000_000;

    // A simulator at `pace`, a message every `every` ms of the wall, all on time: what the
    // clock is told, and what it shows after each (as the shared clock would).
    struct Shown {
        base: i64,
        base_mono: u64,
        pace: f64,
    }

    impl Shown {
        fn at(&self, mono: u64) -> i64 {
            self.base + ((mono - self.base_mono) as f64 * self.pace) as i64
        }

        fn apply(&mut self, mono: u64, m: Move) {
            *self = match m {
                Move::Set(t, pace) => Shown { base: t, base_mono: mono, pace },
                Move::Reset(t) => Shown { base: t, base_mono: mono, pace: 0.0 },
                Move::Pace(pace) => Shown { base: self.at(mono), base_mono: mono, pace },
            };
        }
    }

    fn pace_of(m: Move) -> f64 {
        match m {
            Move::Set(_, pace) | Move::Pace(pace) => pace,
            Move::Reset(_) => 0.0,
        }
    }

    fn feed(f: &mut Follower, shown: &mut Shown, mono: u64, sim: i64) -> Move {
        let m = f.message(mono, sim, shown.at(mono));
        shown.apply(mono, m);
        m
    }

    #[test]
    fn a_few_messages_move_the_clock_and_it_stands_still_between_them() {
        let (mut f, mut shown) = (Follower::default(), Shown { base: 0, base_mono: 0, pace: 0.0 });
        assert_eq!(f.pace(), 0.0);
        for i in 1..STEADY as u64 {
            let m = feed(&mut f, &mut shown, i * MS, (i * MS) as i64);
            assert_eq!(m, Move::Set((i * MS) as i64, 0.0), "message {i}");
            assert_eq!(shown.at(i * MS + MS / 2), (i * MS) as i64);
        }
    }

    #[test]
    fn messages_too_close_together_say_no_pace() {
        let (mut f, mut shown) = (Follower::default(), Shown { base: 0, base_mono: 0, pace: 0.0 });
        // Sixteen in a burst of 1.5 ms: nothing to tell a pace by.
        for i in 0..16u64 {
            feed(&mut f, &mut shown, 100 * MS + i * 100_000, (i * MS) as i64);
        }
        assert_eq!(f.pace(), 0.0);
    }

    #[test]
    fn a_steady_stream_shows_the_pace_at_any_speed() {
        for pace in [0.1, 0.5, 1.0, 3.0] {
            let (mut f, mut shown) = (Follower::default(), Shown { base: 0, base_mono: 0, pace: 0.0 });
            for i in 0..40u64 {
                feed(&mut f, &mut shown, i * MS, (i as f64 * MS as f64 * pace) as i64);
            }
            assert!((f.pace() - pace).abs() < pace * 0.01, "{} is not {pace}", f.pace());
            // Between two messages the clock goes on at that pace.
            let between = shown.at(39 * MS + MS / 2);
            let true_time = (39.5 * MS as f64 * pace) as i64;
            assert!((between - true_time).abs() < 20_000, "{between} is not {true_time} at pace {pace}");
        }
    }

    #[test]
    fn a_pace_beyond_belief_is_bounded_and_one_that_is_not_a_pace_is_none() {
        let mut f = Follower::default();
        for i in 0..16u64 {
            f.message(i * MS, (i * MS * 10_000) as i64, 0);
        }
        assert_eq!(f.pace(), FASTEST);
        // Messages that repeat the same time: a simulator that stands still.
        let mut f = Follower::default();
        for i in 0..16u64 {
            f.message(i * MS, 7, 7);
        }
        assert_eq!(f.pace(), 0.0);
    }

    #[test]
    fn a_late_message_does_not_stop_the_clock_nor_take_it_back() {
        let (mut f, mut shown) = (Follower::default(), Shown { base: 0, base_mono: 0, pace: 0.0 });
        for i in 0..20u64 {
            feed(&mut f, &mut shown, i * MS, (i * MS) as i64);
        }
        // Messages 20 to 23 are held somewhere and come together at 24 ms.
        let mut last = shown.at(20 * MS);
        for at in [21 * MS, 22 * MS, 23 * MS] {
            let now = shown.at(at);
            assert!(now > last, "the clock went on by itself");
            assert!((now - at as i64).abs() < 50_000, "{now} at {at}");
            last = now;
        }
        for i in 20..=24u64 {
            let before = shown.at(24 * MS);
            let m = feed(&mut f, &mut shown, 24 * MS, (i * MS) as i64);
            assert!(shown.at(24 * MS) >= before, "message {i} took time back: {m:?}");
            assert!(pace_of(m) > 0.0, "message {i} stopped the clock: {m:?}");
            assert!(!matches!(m, Move::Reset(_)), "message {i}: {m:?}");
        }
        assert!((shown.at(24 * MS) - (24 * MS) as i64).abs() < 50_000);
        // And the stream goes on as if nothing had happened.
        for i in 25..60u64 {
            feed(&mut f, &mut shown, i * MS, (i * MS) as i64);
            assert!((shown.at(i * MS + MS / 2) - (i * MS + MS / 2) as i64).abs() < 100_000, "at {i}");
        }
        assert!((f.pace() - 1.0).abs() < 0.01, "{}", f.pace());
    }

    #[test]
    fn duplicates_between_steps_of_physics_do_not_stop_it() {
        // A step of 5 ms of physics every 5 ms, told every 1 ms: four of five say nothing new.
        let (mut f, mut shown) = (Follower::default(), Shown { base: 0, base_mono: 0, pace: 0.0 });
        let mut moves = Vec::new();
        for i in 0..60u64 {
            moves.push(feed(&mut f, &mut shown, i * MS, ((i / 5) * 5 * MS) as i64));
        }
        assert!((f.pace() - 1.0).abs() < 0.4, "{}", f.pace());
        assert!(moves[30..].iter().all(|m| pace_of(*m) > 0.0), "{:?}", &moves[30..]);
        // And never more than a step ahead of what the simulator said.
        assert!(shown.at(59 * MS) - (55 * MS) as i64 <= (5 * MS) as i64 + AHEAD_NS);
    }

    #[test]
    fn a_simulator_that_pauses_stops_the_clock_within_the_horizon() {
        let (mut f, mut shown) = (Follower::default(), Shown { base: 0, base_mono: 0, pace: 0.0 });
        for i in 0..=30u64 {
            feed(&mut f, &mut shown, i * MS, (i * MS) as i64);
            assert!(!f.overdue(i * MS));
        }
        // Silent from 30 ms on: the clock runs on until the horizon, and no further.
        let pause = 30 * MS;
        assert!(!f.overdue(pause + HORIZON_NS - 1));
        assert!(f.overdue(pause + HORIZON_NS));
        shown.apply(pause + HORIZON_NS, Move::Pace(0.0));
        assert!(!f.overdue(pause + 10 * HORIZON_NS), "said once");
        let stopped = shown.at(pause + HORIZON_NS);
        assert_eq!(shown.at(pause + 100 * HORIZON_NS), stopped);
        assert!(stopped - (pause as i64) <= HORIZON_NS as i64 + 100_000, "{stopped}");
        assert_eq!(f.pace(), 0.0);

        // It goes on: the clock is never taken back; it goes slowly until the simulator is
        // there, and then with it.
        let resume = pause + 1_000 * MS;
        let mut caught_up = None;
        for i in 1..=400u64 {
            let (mono, sim) = (resume + i * MS, (pause + i * MS) as i64);
            let before = shown.at(mono);
            let m = feed(&mut f, &mut shown, mono, sim);
            assert!(shown.at(mono) >= before, "time went back at {i}: {m:?}");
            assert!(!matches!(m, Move::Reset(_)), "a pause is not a reset: {m:?}");
            if caught_up.is_none() && matches!(m, Move::Set(..)) {
                caught_up = Some(i);
            }
            if caught_up.is_none() {
                assert!(pace_of(m) < 1.0, "it waits for the simulator at {i}: {m:?}");
            }
        }
        // Half of the horizon away in 120 ms; the rest, closer and closer.
        assert!(caught_up.is_some_and(|i| i <= 300), "{caught_up:?}");
        assert!((shown.at(resume + 400 * MS) - (pause + 400 * MS) as i64).abs() < 100_000);
        assert!((f.pace() - 1.0).abs() < 0.01);
    }

    #[test]
    fn a_simulator_that_slows_down_is_followed_without_stopping() {
        let (mut f, mut shown) = (Follower::default(), Shown { base: 0, base_mono: 0, pace: 0.0 });
        for i in 0..=50u64 {
            feed(&mut f, &mut shown, i * MS, (i * MS) as i64);
        }
        // From 50 ms on, a fifth as fast.
        let mut worst = 0;
        for i in 1..=400u64 {
            let (mono, sim) = (50 * MS + i * MS, (50 * MS + i * MS / 5) as i64);
            let before = shown.at(mono);
            let m = feed(&mut f, &mut shown, mono, sim);
            assert!(shown.at(mono) >= before && !matches!(m, Move::Reset(_)), "{i}: {m:?}");
            worst = worst.max(shown.at(mono) - sim);
        }
        assert!((f.pace() - 0.2).abs() < 0.01, "{}", f.pace());
        assert!(worst < 20 * MS as i64, "{worst} ns ahead at worst");
        assert!((shown.at(450 * MS) - (130 * MS) as i64).abs() < MS as i64, "{}", shown.at(450 * MS));
    }

    #[test]
    fn a_simulator_that_keeps_saying_the_same_time_stops_the_clock_too() {
        let (mut f, mut shown) = (Follower::default(), Shown { base: 0, base_mono: 0, pace: 0.0 });
        for i in 0..=30u64 {
            feed(&mut f, &mut shown, i * MS, (i * MS) as i64);
        }
        // Paused, and still publishing /clock.
        let mut stopped_at = None;
        for i in 31..200u64 {
            feed(&mut f, &mut shown, i * MS, (30 * MS) as i64);
            if f.overdue(i * MS) {
                shown.apply(i * MS, Move::Pace(0.0));
            }
            if shown.pace == 0.0 && stopped_at.is_none() {
                stopped_at = Some(i);
            }
        }
        // As soon as it is too far ahead, well before the horizon.
        assert!(stopped_at.is_some_and(|i| i <= 31 + 10), "{stopped_at:?}");
        assert_eq!(shown.pace, 0.0);
        assert!(shown.at(200 * MS) - (30 * MS) as i64 <= AHEAD_NS + (2 * MS) as i64);
    }

    #[test]
    fn a_pause_right_after_late_messages_stops_the_clock_all_the_same() {
        let (mut f, mut shown) = (Follower::default(), Shown { base: 0, base_mono: 0, pace: 0.0 });
        for i in 0..=30u64 {
            feed(&mut f, &mut shown, i * MS, (i * MS) as i64);
        }
        // 31 and 32 come 3 ms late, and then the simulator pauses at 32 and keeps saying so.
        feed(&mut f, &mut shown, 34 * MS, (31 * MS) as i64);
        feed(&mut f, &mut shown, 35 * MS, (32 * MS) as i64);
        for i in 36..400u64 {
            feed(&mut f, &mut shown, i * MS, (32 * MS) as i64);
            if f.overdue(i * MS) {
                shown.apply(i * MS, Move::Pace(0.0));
            }
        }
        assert_eq!(shown.pace, 0.0);
        assert!(shown.at(400 * MS) - (32 * MS) as i64 <= AHEAD_NS + (3 * MS) as i64, "{}", shown.at(400 * MS));
    }

    #[test]
    fn messages_that_come_unevenly_keep_the_clock_close_to_the_simulator() {
        // A message per millisecond, each late by 0 to 0.8 ms (always the same sequence),
        // and one in fifty by 10 ms more, with those behind it.
        let (mut f, mut shown) = (Follower::default(), Shown { base: 0, base_mono: 0, pace: 0.0 });
        let mut seed = 12345u64;
        let mut random = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (seed >> 33) % 800_000
        };
        let (mut came, mut worst, mut last_shown) = (0u64, 0i64, 0i64);
        for i in 1..=3_000u64 {
            let held = if i % 50 == 0 { 10 * MS } else { 0 };
            came = came.max(i * MS + random() + held);
            let m = feed(&mut f, &mut shown, came, (i * MS) as i64);
            assert!(!matches!(m, Move::Reset(_)), "{i}: {m:?}");
            assert!(shown.at(came) >= last_shown, "time went back at {i}");
            last_shown = shown.at(came);
            if i > 100 {
                // Against the time of the simulator at that instant.
                worst = worst.max((shown.at(came) - came as i64).abs());
            }
        }
        assert!(worst < 2 * MS as i64, "{worst} ns from the simulator at worst");
        assert!((f.pace() - 1.0).abs() < 0.1, "{}", f.pace());
    }

    #[test]
    fn time_that_goes_back_is_a_reset_and_the_pace_is_learnt_again() {
        let (mut f, mut shown) = (Follower::default(), Shown { base: 0, base_mono: 0, pace: 0.0 });
        for i in 0..30u64 {
            feed(&mut f, &mut shown, i * MS, (1_000 * MS + i * MS) as i64);
        }
        assert!(f.pace() > 0.9);
        let m = feed(&mut f, &mut shown, 30 * MS, 5);
        assert_eq!(m, Move::Reset(5));
        assert_eq!((f.pace(), shown.at(40 * MS)), (0.0, 5));
        // One nanosecond back is back.
        let mut f = Follower::default();
        f.message(0, 10, 0);
        assert_eq!(f.message(MS, 9, 10), Move::Reset(9));
        // The same time again is not.
        assert_eq!(f.message(2 * MS, 9, 9), Move::Set(9, 0.0));
    }

    #[test]
    fn old_messages_say_nothing_of_the_pace_of_now() {
        let mut f = Follower::default();
        for i in 0..16u64 {
            f.message(i * MS, (i * MS) as i64, 0);
        }
        assert!(f.pace() > 0.9);
        // One message a second later: the stream is not steady any more.
        f.message(16 * MS + 1_000 * MS, (17 * MS) as i64, 0);
        assert_eq!(f.pace(), 0.0);
    }
}
