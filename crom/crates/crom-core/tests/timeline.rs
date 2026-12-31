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

use crom_core::timeline::{
    how_far, shift_stamps, stamp_at, Change, Clocks, HOLD_NS, MOVE_ABOVE_NS, SAME_CLOCK_RUN, STOP_BELOW_NS,
    WINDOW_SECONDS,
};

const S: i64 = 1_000_000_000;
const MS: i64 = 1_000_000;
// Some instant of this machine's clock.
const T0: i64 = 1_796_000_000 * S;
const SCAN: [u8; 16] = [1; 16];
const TF: [u8; 16] = [2; 16];
const ODOM: [u8; 16] = [3; 16];

// A publisher whose clock is `offset` behind, seen for `seconds` at 10 Hz, with delays
// from `least` to `least` + 19 ms; its headers stamped `header` from the time of sending.
fn feed(
    c: &mut Clocks,
    (gid, topic): ([u8; 16], &str),
    start: i64,
    offset: i64,
    least: i64,
    seconds: i64,
    header: Option<i64>,
) -> Vec<Change> {
    let mut changes = Vec::new();
    for i in 0..seconds * 10 {
        let arrival = start + i * 100 * MS;
        let delay = least + (i * 7 % 20) * MS;
        let sent = arrival - delay - offset;
        changes.extend(c.observe(gid, topic, sent, arrival).1);
        changes.extend(c.judge(gid, header.map(|h| sent + h), sent));
    }
    changes
}

#[test]
fn how_far_a_clock_is_is_the_least_delay() {
    let mut c = Clocks::default();
    assert_eq!(c.offset(&SCAN), None);
    // The first sample says all there is: its delay counts as the clock.
    assert_eq!(c.observe(SCAN, "/scan", T0 - 1_440 * MS - 5 * MS, T0).0, 1_445 * MS);
    feed(&mut c, (SCAN, "/scan"), T0, 1_440 * MS, MS, 5, None);
    assert_eq!(c.offset(&SCAN), Some(1_441 * MS), "the clock and the shortest delay");
    assert!(how_far(1_441 * MS).starts_with("1441 ms behind"));
    assert_eq!(how_far(-299 * MS), "299 ms ahead");
    assert_eq!(how_far(1_200_000), "1.2 ms behind");
}

#[test]
fn the_topics_of_one_machine_are_moved_by_exactly_the_same() {
    // The scans travel in at least 1 ms, the transforms in at least 6: measured apart, they
    // would be 5 ms apart. One clock: one offset, the least.
    let mut c = Clocks::default();
    feed(&mut c, (SCAN, "/scan"), T0, 1_500 * MS, MS, 3, Some(-10 * MS));
    let changes = feed(&mut c, (TF, "/tf"), T0, 1_500 * MS, 6 * MS, 3, Some(-2 * MS));
    assert_eq!(c.offset(&SCAN), c.offset(&TF));
    assert_eq!(c.offset(&SCAN), Some(1_501 * MS));
    assert_eq!(c.shift(&SCAN), c.shift(&TF), "the same amount for both");
    assert!(c.shift(&SCAN).is_some());
    // A scan and its transform, 8 ms apart over there, are 8 ms apart here.
    let (scan, tf) = (T0 - 10 * MS, T0 - 2 * MS);
    assert_eq!((tf + c.shift(&TF).unwrap()) - (scan + c.shift(&SCAN).unwrap()), 8 * MS);
    let _ = changes;
    assert_eq!(c.report().len(), 1, "{:?}", c.report());
    assert!(c.report()[0].contains("/scan, /tf"), "{:?}", c.report());
}

#[test]
fn the_offset_is_held_while_what_is_measured_stays_close() {
    let mut c = Clocks::default();
    feed(&mut c, (SCAN, "/scan"), T0, 1_500 * MS, MS, 3, Some(0));
    let held = c.offset(&SCAN).unwrap();
    // The least delays of the window change a little: the offset does not.
    let changes = feed(&mut c, (SCAN, "/scan"), T0 + 3 * S, 1_500 * MS, MS + HOLD_NS / 2, WINDOW_SECONDS + 2, Some(0));
    assert!(changes.is_empty(), "{changes:?}");
    assert_eq!(c.offset(&SCAN), Some(held));
    // It drifts beyond what is held: corrected once, for all of its topics.
    feed(&mut c, (TF, "/tf"), T0 + 15 * S, 1_500 * MS, MS, 1, Some(0));
    let changes = feed(&mut c, (SCAN, "/scan"), T0 + 16 * S, 1_510 * MS, MS, WINDOW_SECONDS + 2, Some(0));
    let corrected: Vec<&Change> = changes.iter().filter(|ch| matches!(ch, Change::Corrected(..))).collect();
    assert_eq!(corrected.len(), 1, "{changes:?}");
    assert_eq!(c.offset(&SCAN), c.offset(&TF));
}

#[test]
fn two_machines_are_two_clocks() {
    let mut c = Clocks::default();
    feed(&mut c, (SCAN, "/scan"), T0, 1_500 * MS, MS, 3, Some(0));
    feed(&mut c, (ODOM, "/odom"), T0, 300 * MS, MS, 3, Some(0));
    assert_eq!(c.offset(&SCAN), Some(1_501 * MS));
    assert_eq!(c.offset(&ODOM), Some(301 * MS));
    assert_eq!(c.report().len(), 2);
}

#[test]
fn stamps_are_moved_when_the_headers_go_by_a_clock_that_is_off() {
    let mut c = Clocks::default();
    let changes = feed(&mut c, (SCAN, "/scan"), T0, 1_440 * MS, MS, 2, Some(-30 * MS));
    let started: Vec<&Change> = changes.iter().filter(|ch| matches!(ch, Change::Started(..))).collect();
    assert_eq!(started.len(), 1, "said once: {changes:?}");
    assert!(matches!(started[0], Change::Started(_, topics) if topics == &["/scan".to_string()]));
    assert_eq!(c.shift(&SCAN), c.offset(&SCAN));
    // A publisher of that machine on simulated time: its headers are left alone.
    let sim = -(T0 - 120 * S);
    feed(&mut c, (TF, "/tf"), T0, 1_440 * MS, MS, 2, Some(sim));
    assert_eq!(c.offset(&TF), c.offset(&SCAN), "the same clock");
    assert_eq!(c.shift(&TF), None, "but not the same time in its headers");
    assert!(c.report()[0].contains("not those on another clock"), "{:?}", c.report());
}

#[test]
fn a_clock_close_enough_is_left_alone_and_the_change_has_a_margin() {
    let mut synced = Clocks::default();
    feed(&mut synced, (SCAN, "/scan"), T0, 0, MS, 3, Some(-5 * MS));
    assert_eq!(synced.shift(&SCAN), None);
    let mut close = Clocks::default();
    feed(&mut close, (SCAN, "/scan"), T0, MOVE_ABOVE_NS - 5 * MS, MS, 3, Some(0));
    assert_eq!(close.shift(&SCAN), None);
    // Moved, then the clock comes closer: still moved above the lower threshold...
    let mut c = Clocks::default();
    feed(&mut c, (SCAN, "/scan"), T0, 100 * MS, MS, 2, Some(0));
    assert!(c.shift(&SCAN).is_some());
    feed(&mut c, (SCAN, "/scan"), T0 + 2 * S, STOP_BELOW_NS + 2 * MS, MS, WINDOW_SECONDS + 1, Some(0));
    assert!(c.shift(&SCAN).is_some());
    // ...and left alone below it.
    let changes = feed(&mut c, (SCAN, "/scan"), T0 + 20 * S, STOP_BELOW_NS - 5 * MS, MS, WINDOW_SECONDS + 1, Some(0));
    assert!(changes.iter().any(|ch| matches!(ch, Change::Stopped(..))), "{changes:?}");
    assert_eq!(c.shift(&SCAN), None);
    // Fewer headers than decide which clock they go by: not moved yet.
    let mut young = Clocks::default();
    for i in 0..i64::from(SAME_CLOCK_RUN - 1) {
        let sent = T0 + i * 100 * MS;
        young.observe(SCAN, "/scan", sent - S, sent);
        young.judge(SCAN, Some(sent - S), sent - S);
    }
    assert_eq!(young.shift(&SCAN), None);
}

#[test]
fn a_publisher_gone_is_forgotten() {
    let mut c = Clocks::default();
    feed(&mut c, (SCAN, "/scan"), T0, 1_500 * MS, MS, 2, Some(0));
    feed(&mut c, (ODOM, "/odom"), T0 + 70 * S, 300 * MS, MS, 1, Some(0));
    assert_eq!(c.offset(&SCAN), None);
    assert_eq!(c.report().len(), 1);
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

#[test]
fn two_clocks_that_come_to_measure_the_same_are_one() {
    let mut c = Clocks::default();
    feed(&mut c, (SCAN, "/scan"), T0, 1_500 * MS, MS, 2, Some(0));
    // The first transform arrived very late: alone, it looked like another clock.
    c.observe(TF, "/tf", T0 + 2 * S - 1_500 * MS - 80 * MS, T0 + 2 * S);
    assert_ne!(c.offset(&TF), c.offset(&SCAN));
    // Its next ones tell the truth: one clock again, and moved like the scans.
    feed(&mut c, (TF, "/tf"), T0 + 2 * S, 1_500 * MS, 3 * MS, 1, Some(0));
    assert_eq!(c.offset(&TF), c.offset(&SCAN));
    assert_eq!(c.shift(&TF), c.shift(&SCAN));
    assert_eq!(c.report().len(), 1, "{:?}", c.report());
}

#[test]
fn a_machine_whose_clock_is_set_keeps_its_topics_together() {
    let mut c = Clocks::default();
    for k in 0..3 {
        feed(&mut c, (SCAN, "/scan"), T0 + k * S, 1_500 * MS, MS, 1, Some(0));
        feed(&mut c, (TF, "/tf"), T0 + k * S, 1_500 * MS, 4 * MS, 1, Some(0));
    }
    // NTP sets it 600 ms forward: both change, one after the other, and stay one clock.
    let mut changes = Vec::new();
    for k in 3..6 {
        changes.extend(feed(&mut c, (SCAN, "/scan"), T0 + k * S, 900 * MS, MS, 1, Some(0)));
        changes.extend(feed(&mut c, (TF, "/tf"), T0 + k * S, 900 * MS, 4 * MS, 1, Some(0)));
    }
    assert_eq!(c.report().len(), 1, "{:?}", c.report());
    assert_eq!(c.offset(&SCAN), Some(901 * MS));
    assert_eq!(c.shift(&SCAN), c.shift(&TF));
    // Corrected once, for both, and nothing else: they never were apart.
    assert_eq!(changes.len(), 1, "{changes:?}");
    assert!(
        matches!(&changes[0], Change::Corrected(from, to, topics) if *from == 1_501 * MS && *to == 901 * MS && topics.len() == 2),
        "{changes:?}"
    );
}

#[test]
fn a_publisher_of_another_clock_leaves_after_a_while() {
    let mut c = Clocks::default();
    feed(&mut c, (SCAN, "/scan"), T0, 1_500 * MS, MS, 2, Some(0));
    // Another machine, 5 ms from that one at first: one clock with it, for now.
    feed(&mut c, (ODOM, "/odom"), T0 + 2 * S, 1_505 * MS, MS, 1, Some(0));
    assert_eq!(c.offset(&ODOM), c.offset(&SCAN));
    // Then that machine's clock is set 300 ms back, and the scans go on as they were: after
    // a few seconds apart, it is a clock of its own.
    for k in 3..8 {
        feed(&mut c, (SCAN, "/scan"), T0 + k * S, 1_500 * MS, MS, 1, Some(0));
        feed(&mut c, (ODOM, "/odom"), T0 + k * S, 1_205 * MS, MS, 1, Some(0));
        // The scans are never moved by what the other clock does.
        assert_eq!(c.shift(&SCAN), Some(1_501 * MS), "at {k} s");
    }
    assert_eq!(c.offset(&ODOM), Some(1_206 * MS));
    assert_eq!(c.offset(&SCAN), Some(1_501 * MS));
    assert_eq!(c.report().len(), 2, "{:?}", c.report());
}

#[test]
fn a_machine_whose_clock_is_set_back_is_followed_too() {
    let mut c = Clocks::default();
    for k in 0..3 {
        feed(&mut c, (SCAN, "/scan"), T0 + k * S, 900 * MS, MS, 1, Some(0));
        feed(&mut c, (TF, "/tf"), T0 + k * S, 900 * MS, 4 * MS, 1, Some(0));
    }
    // Set 600 ms back: the delays grow, seen when the window forgets the old ones.
    let mut changes = Vec::new();
    for k in 3..(4 + WINDOW_SECONDS) {
        changes.extend(feed(&mut c, (SCAN, "/scan"), T0 + k * S, 1_500 * MS, MS, 1, Some(0)));
        changes.extend(feed(&mut c, (TF, "/tf"), T0 + k * S, 1_500 * MS, 4 * MS, 1, Some(0)));
        assert_eq!(c.shift(&SCAN), c.shift(&TF), "always together, at {k} s");
    }
    assert_eq!(c.offset(&SCAN), Some(1_501 * MS));
    assert_eq!(c.report().len(), 1, "{:?}", c.report());
    assert_eq!(changes.len(), 1, "once: {changes:?}");
}
