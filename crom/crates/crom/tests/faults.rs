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

//! Faults made on purpose (D-106), in a process that accepts them (`CROM_FAULTS=1`, set by
//! every test of this file before its first component): what each one does to a topic or
//! to a component. That a process that does not accept them never sees them is tested
//! with processes of their own (crom-cli, crom_examples).

use crom::faults::{declare, Fault, Kind};
use crom::{Component, Domain, Options, Schedule, Transition};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

const NUM: &str = "test_msgs/msg/Num";

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        std::env::set_var(crom::faults::VARIABLE, "1");
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-faults-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(9, &self.dir).unwrap()
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        let mut s = MemorySource::new();
        s.insert(NUM, "uint32 n");
        Component::builder(name).domain(self.domain()).interfaces(s).build().unwrap()
    }

    fn fault(&self, target: &str, kind: Kind, seed: u64, lasting: Option<Duration>) {
        let now = crom_shm::monotonic_now_ns();
        let until_ns = lasting.map_or(0, |d| now + d.as_nanos() as u64);
        let fault = Fault { target: target.into(), kind, seed, declared_ns: now, until_ns };
        declare(&self.domain(), &[fault]).unwrap();
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn num(n: u32) -> Vec<u8> {
    let mut out = vec![0, 1, 0, 0];
    out.extend_from_slice(&n.to_le_bytes());
    out
}

fn read_num(bytes: &[u8]) -> u32 {
    u32::from_le_bytes(bytes[4..8].try_into().unwrap())
}

// Which of the messages 1..=count reach a reader of `topic` under the faults declared.
fn delivered(t: &TestDomain, topic: &str, count: u32) -> Vec<u32> {
    let mut c = t.component("writer");
    let mut out = c.connect_out_bytes(topic, NUM, Options::default()).unwrap();
    let mut reader = c.connect_in_bytes(topic, NUM, Options::default()).unwrap();
    let mut seen = Vec::new();
    for n in 1..=count {
        out.set(&num(n)).unwrap();
        if let Some((bytes, _)) = reader.take().unwrap() {
            seen.push(read_num(bytes));
        }
    }
    seen
}

#[test]
fn a_share_of_a_topic_is_lost_and_the_same_seed_loses_the_same_messages() {
    let t = TestDomain::new();
    t.fault("/a", Kind::Drop(0.3), 7, None);
    let first = delivered(&t, "/a", 1000);
    assert!((650..750).contains(&first.len()), "{}", first.len());
    // Another topic with the same fault and seed: the same messages.
    t.fault("/b", Kind::Drop(0.3), 7, None);
    assert_eq!(delivered(&t, "/b", 1000), first);
    t.fault("/c", Kind::Drop(0.3), 8, None);
    assert_ne!(delivered(&t, "/c", 1000), first, "another seed, other messages");
    // One in four, exactly.
    t.fault("/d", Kind::DropEvery(4), 0, None);
    let every = delivered(&t, "/d", 100);
    assert_eq!(every.len(), 75);
    assert!(every.iter().all(|n| n % 4 != 0));
    // Another topic is not touched.
    assert_eq!(delivered(&t, "/untouched", 50).len(), 50);
}

#[test]
fn a_topic_stops_for_a_while_and_comes_back() {
    let t = TestDomain::new();
    let mut c = t.component("writer");
    let mut out = c.connect_out_bytes("/scan", NUM, Options::default()).unwrap();
    let mut reader = c.connect_in_bytes("/scan", NUM, Options::default()).unwrap();
    out.set(&num(1)).unwrap();
    assert!(reader.take().unwrap().is_some());
    t.fault("/scan", Kind::Stop, 0, Some(Duration::from_millis(300)));
    let start = Instant::now();
    while start.elapsed() < Duration::from_millis(250) {
        out.set(&num(2)).unwrap();
        assert!(reader.take().unwrap().is_none(), "published while stopped");
        std::thread::sleep(Duration::from_millis(10));
    }
    std::thread::sleep(Duration::from_millis(100));
    // Over: published again.
    out.set(&num(3)).unwrap();
    assert_eq!(read_num(reader.take().unwrap().unwrap().0), 3);
}

#[test]
fn corrupted_bytes_keep_their_header_and_stamps_move() {
    let t = TestDomain::new();
    let mut c = t.component("writer");
    let mut out = c.connect_out_bytes("/x", NUM, Options::default()).unwrap();
    let mut reader = c.connect_in_bytes("/x", NUM, Options::default()).unwrap();
    t.fault("/x", Kind::Corrupt, 0, None);
    out.set(&num(42)).unwrap();
    let (bytes, _) = reader.take().unwrap().unwrap();
    assert_eq!(&bytes[..4], &[0, 1, 0, 0], "the header says what it is");
    assert_ne!(read_num(bytes), 42);
    // In place too.
    out.set_with(|buf| {
        buf[..8].copy_from_slice(&num(42));
        Ok(8)
    })
    .unwrap();
    assert_ne!(read_num(reader.take().unwrap().unwrap().0), 42);
    // A clock half a second ahead.
    t.fault("/x", Kind::Stamp(500_000_000), 0, None);
    out.set(&num(1)).unwrap();
    let (_, info) = reader.take().unwrap().unwrap();
    let ahead = info.stamp.nanoseconds() - c.clock().now().nanoseconds();
    assert!((400_000_000..=500_000_000).contains(&ahead), "{ahead}");
}

#[test]
fn a_reader_sees_each_message_later() {
    let t = TestDomain::new();
    let mut c = t.component("writer");
    let mut out = c.connect_out_bytes("/late", NUM, Options::default()).unwrap();
    let mut reader = c.connect_in_bytes("/late", NUM, Options::default()).unwrap();
    t.fault("/late", Kind::Delay(Duration::from_millis(150)), 0, None);
    let written = Instant::now();
    out.set(&num(5)).unwrap();
    // Held back; a writer that comes meanwhile does not lose it.
    assert!(reader.take().unwrap().is_none());
    let mut other = t.component("other");
    let _other = other.connect_out_bytes("/late", NUM, Options::default()).unwrap();
    let seen = loop {
        if let Some((bytes, _)) = reader.take().unwrap() {
            break read_num(bytes);
        }
        assert!(written.elapsed() < Duration::from_secs(5), "never seen");
        std::thread::sleep(Duration::from_millis(5));
    };
    assert_eq!(seen, 5);
    assert!(written.elapsed() >= Duration::from_millis(150), "{:?}", written.elapsed());
}

#[test]
fn steps_of_a_component_take_longer_and_a_transition_from_outside_is_refused() {
    let t = TestDomain::new();
    t.fault("/slowpoke", Kind::Slow(Duration::from_millis(30)), 0, None);
    let mut c = t.component("slowpoke");
    let report = c.run(Schedule::hz(20.0).max_cycles(5), (), |_, _| Ok(())).unwrap();
    assert!(report.max_step >= Duration::from_millis(30), "{:?}", report.max_step);
    // Another component is not touched.
    let mut other = t.component("quick");
    let report = other.run(Schedule::hz(20.0).max_cycles(5), (), |_, _| Ok(())).unwrap();
    assert!(report.max_step < Duration::from_millis(20), "{:?}", report.max_step);

    // Asked from outside, the transition is refused; the component stays where it was.
    t.fault("/picky", Kind::Refuse(Transition::Deactivate), 0, None);
    let mut picky = t.component("picky");
    let domain = t.domain();
    let asker = std::thread::spawn(move || {
        let start = Instant::now();
        let refused = loop {
            match crom::manage::transition(&domain, "/picky", Transition::Deactivate, Duration::from_secs(2)) {
                Err(crom::manage::Refused::NotRunning(_)) if start.elapsed() < Duration::from_secs(10) => {
                    std::thread::sleep(Duration::from_millis(10));
                }
                other => break other,
            }
        };
        let shut = crom::manage::transition(&domain, "/picky", Transition::Shutdown, Duration::from_secs(5));
        (refused, shut)
    });
    // Bounded: if the shutdown is not made, the test fails saying why instead of hanging.
    let _ = picky.run(Schedule::hz(50.0).max_cycles(1500), (), |_, _| Ok(()));
    let (refused, shut) = asker.join().unwrap();
    assert!(matches!(refused, Err(crom::manage::Refused::Failed(_, _, Transition::Deactivate))), "{refused:?}");
    assert!(shut.is_ok(), "shutdown is not refused: {shut:?}");
}

// Verifies SR-28.
#[test]
fn a_step_that_stalls_is_seen_stuck() {
    let t = TestDomain::new();
    t.fault("/stuck", Kind::Stall, 0, None);
    let mut c = t.component("stuck");
    let domain = t.domain();
    std::thread::spawn(move || {
        let _ = c.run(Schedule::hz(10.0).on_stuck(Duration::from_millis(300), crom::Stuck::Warn), (), |_, _| Ok(()));
    });
    // What watches the steps says it stuck (D-104), in the status of the component.
    let start = Instant::now();
    loop {
        // Said in a word of its own (what the daemon reads) and in words, for people.
        if let Ok(look) = crom::manage::look(&domain, "/stuck") {
            if look.stuck.is_some() && look.cause.starts_with("stuck in its step") {
                break;
            }
        }
        assert!(start.elapsed() < Duration::from_secs(10), "never seen stuck");
        std::thread::sleep(Duration::from_millis(20));
    }
}

#[test]
fn a_fault_for_a_while_ends_by_itself() {
    let t = TestDomain::new();
    t.fault("/brief", Kind::DropEvery(1), 0, Some(Duration::from_millis(100)));
    assert!(delivered(&t, "/brief", 5).is_empty(), "every message lost while it lasts");
    std::thread::sleep(Duration::from_millis(150));
    assert_eq!(delivered(&t, "/brief", 5).len(), 5);
}

// Written in place (set_with, the way of large messages): lost all the same.
// Verifies SR-25.
#[test]
fn what_is_written_in_place_is_lost_as_any_other() {
    let t = TestDomain::new();
    t.fault("/inplace", Kind::DropEvery(4), 0, None);
    let mut c = t.component("writer");
    let mut out = c.connect_out_bytes("/inplace", NUM, Options::default()).unwrap();
    let mut reader = c.connect_in_bytes("/inplace", NUM, Options::default()).unwrap();
    let mut seen = Vec::new();
    for n in 1..=100u32 {
        let bytes = num(n);
        out.set_with(|buf| {
            buf[..bytes.len()].copy_from_slice(&bytes);
            Ok(bytes.len())
        })
        .unwrap();
        if let Some((got, _)) = reader.take().unwrap() {
            seen.push(read_num(got));
        }
    }
    assert_eq!(seen.len(), 75);
    assert!(seen.iter().all(|n| n % 4 != 0));
}
