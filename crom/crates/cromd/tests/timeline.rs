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

//! The clocks of the publishers outside (D-28): how far each is, and when the stamps of
//! their headers are moved.

use cromd::timeline::{
    how_far, shift_stamps, stamp_at, Change, SourceClock, MOVE_ABOVE_NS, SAME_CLOCK_RUN, STOP_BELOW_NS, WINDOW_SECONDS,
};

const S: i64 = 1_000_000_000;
const MS: i64 = 1_000_000;
// Some instant of this machine's clock.
const T0: i64 = 1_796_000_000 * S;

// A publisher whose clock is `offset` behind, seen for `seconds` at 10 Hz, with delays
// that go from 1 to 20 ms.
fn feed(clock: &mut SourceClock, start: i64, offset: i64, seconds: i64) -> i64 {
    let mut last = 0;
    for i in 0..seconds * 10 {
        let arrival = start + i * 100 * MS;
        let delay = MS + (i * 7 % 20) * MS;
        last = clock.observe(arrival - delay - offset, arrival);
    }
    last
}

#[test]
fn how_far_a_clock_is_is_the_least_delay() {
    let mut c = SourceClock::default();
    assert_eq!(c.offset(), None);
    // The first sample says all there is: its delay counts as the clock.
    assert_eq!(c.observe(T0 - 1_440 * MS - 5 * MS, T0), 1_445 * MS);
    let offset = feed(&mut c, T0, 1_440 * MS, 5);
    assert_eq!(offset, 1_441 * MS, "the clock and the shortest delay");
    // Ahead instead of behind.
    let mut ahead = SourceClock::default();
    assert_eq!(feed(&mut ahead, T0, -300 * MS, 3), -299 * MS);
    assert!(how_far(1_441 * MS).starts_with("1441 ms behind"));
    assert_eq!(how_far(-299 * MS), "299 ms ahead");
    assert_eq!(how_far(1_200_000), "1.2 ms behind");
}

#[test]
fn a_clock_that_changes_is_followed() {
    let mut c = SourceClock::default();
    feed(&mut c, T0, 1_000 * MS, 5);
    // Set right over there: the delays drop, and that is seen at once.
    assert_eq!(feed(&mut c, T0 + 5 * S, 0, 1), MS);
    // Set back: the delays grow, and the old least ones are forgotten after the window.
    let after = feed(&mut c, T0 + 6 * S, 500 * MS, WINDOW_SECONDS - 1);
    assert_eq!(after, MS, "still the least of the window");
    let later = feed(&mut c, T0 + 6 * S + (WINDOW_SECONDS - 1) * S, 500 * MS, 2);
    assert_eq!(later, 501 * MS);
}

// Judges `n` samples whose header goes `header_offset` from the time they were sent.
fn judge(c: &mut SourceClock, n: u32, header_offset: Option<i64>) -> Vec<Change> {
    (0..n).filter_map(|i| c.judge(header_offset.map(|h| T0 + i64::from(i) * MS + h), T0 + i64::from(i) * MS)).collect()
}

#[test]
fn stamps_are_moved_when_the_headers_go_by_a_clock_that_is_off() {
    let mut c = SourceClock::default();
    feed(&mut c, T0, 1_440 * MS, 2);
    // A few headers to know which clock they go by, then moved.
    assert!(judge(&mut c, SAME_CLOCK_RUN - 1, Some(-30 * MS)).is_empty());
    assert!(!c.moving());
    assert_eq!(judge(&mut c, 1, Some(-30 * MS)), [Change::Started(1_441 * MS)]);
    assert!(c.moving() && c.headers_same_clock() == Some(true));
    assert!(judge(&mut c, 10, Some(-30 * MS)).is_empty(), "said once");
    // A message without header, or with a zero stamp, says nothing.
    assert!(judge(&mut c, 5, None).is_empty());
    assert!(c.moving());
}

#[test]
fn a_clock_close_enough_is_left_alone_and_the_change_has_a_margin() {
    // Synchronized: what is seen is the delay of the network.
    let mut synced = SourceClock::default();
    feed(&mut synced, T0, 0, 3);
    assert!(judge(&mut synced, 10, Some(-5 * MS)).is_empty());
    assert!(!synced.moving());
    // Off by less than the threshold: not moved.
    let mut close = SourceClock::default();
    feed(&mut close, T0, MOVE_ABOVE_NS - 5 * MS, 3);
    assert!(judge(&mut close, 10, Some(0)).is_empty());
    // Moved, then the clock comes closer: still moved above the lower threshold...
    let mut c = SourceClock::default();
    feed(&mut c, T0, 100 * MS, 2);
    assert_eq!(judge(&mut c, SAME_CLOCK_RUN, Some(0)).len(), 1);
    feed(&mut c, T0 + 2 * S, STOP_BELOW_NS + 2 * MS, WINDOW_SECONDS + 1);
    assert!(judge(&mut c, 3, Some(0)).is_empty() && c.moving());
    // ...and left alone below it.
    feed(&mut c, T0 + 20 * S, STOP_BELOW_NS - 5 * MS, WINDOW_SECONDS + 1);
    assert!(matches!(judge(&mut c, 1, Some(0))[..], [Change::Stopped(_)]));
    assert!(!c.moving());
}

#[test]
fn headers_that_go_by_another_clock_are_never_moved() {
    // Simulated time, or a recording: far from the time of sending, whatever the clock.
    let mut c = SourceClock::default();
    feed(&mut c, T0, 1_440 * MS, 2);
    let sim = -(T0 - 120 * S);
    assert!(judge(&mut c, 20, Some(sim)).is_empty());
    assert_eq!(c.headers_same_clock(), Some(false));
    // Moved, and then the headers change clock: no longer.
    let mut d = SourceClock::default();
    feed(&mut d, T0, 1_440 * MS, 2);
    assert_eq!(judge(&mut d, SAME_CLOCK_RUN, Some(0)).len(), 1);
    assert!(judge(&mut d, SAME_CLOCK_RUN - 1, Some(sim)).is_empty(), "a few do not decide");
    assert!(matches!(judge(&mut d, 1, Some(sim))[..], [Change::Stopped(_)]));
}

fn time_le(sec: i32, nanosec: u32) -> Vec<u8> {
    let mut b = vec![0x00, 0x01, 0, 0];
    b.extend_from_slice(&sec.to_le_bytes());
    b.extend_from_slice(&nanosec.to_le_bytes());
    b
}

#[test]
fn moving_stamps_in_the_bytes() {
    // Carries into the seconds.
    let mut b = time_le(100, 900_000_000);
    assert_eq!(shift_stamps(&mut b, &[4], 1_200 * MS), 1);
    assert_eq!(stamp_at(&b, 4), Some(102 * S + 100 * MS));
    // Backwards, borrowing from the seconds.
    assert_eq!(shift_stamps(&mut b, &[4], -1_150 * MS), 1);
    assert_eq!(stamp_at(&b, 4), Some(100 * S + 950 * MS));
    // Big endian.
    let mut be = vec![0x00, 0x00, 0, 0];
    be.extend_from_slice(&7i32.to_be_bytes());
    be.extend_from_slice(&5u32.to_be_bytes());
    assert_eq!(shift_stamps(&mut be, &[4], S), 1);
    assert_eq!(i32::from_be_bytes(be[4..8].try_into().unwrap()), 8);
    assert_eq!(u32::from_be_bytes(be[8..12].try_into().unwrap()), 5);
    // What stays as it is: zero ("the latest"), not a time, before 1970, beyond 2038,
    // out of the message.
    for (sec, nanosec) in [(0, 0), (5, 1_000_000_000), (1, 0)] {
        let mut z = time_le(sec, nanosec);
        let before = z.clone();
        let shift = if sec == 1 { -2 * S } else { S };
        assert_eq!(shift_stamps(&mut z, &[4], shift), 0, "{sec} {nanosec}");
        assert_eq!(z, before);
    }
    let mut late = time_le(i32::MAX - 1, 0);
    assert_eq!(shift_stamps(&mut late, &[4], 5 * S), 0);
    let mut short = time_le(10, 0);
    assert_eq!(shift_stamps(&mut short, &[4, 9, 1000], S), 1, "only the one that is there");
    assert_eq!(stamp_at(&short, 4), Some(11 * S));
    assert_eq!(stamp_at(&[0, 1], 4), None);
}
