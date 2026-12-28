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

//! What one machine has, as another reads it (D-95).

// Only what crom gives: a tool outside CROM names every part of a picture (D-125).
use crom::picture::{CycleStatus, Direction, EndpointRecord, Picture, ReaderInfo, SlotInfo, StatusInfo, TypeHash};
use crom::{Component, Domain, Options};
use crom_idl::MemorySource;
use std::path::PathBuf;

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new(name: &str) -> Self {
        // A number of its own too: two tests that run at once never share a domain.
        static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let dir = PathBuf::from(format!("/dev/shm/crom-picture-test-{}-{n}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(9, &self.dir).unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    s.insert("test_msgs/msg/Text", "string data");
    s
}

fn text(data: &str) -> Vec<u8> {
    let mut out = crom::cdr::HEADER_LE.to_vec();
    out.extend_from_slice(&(data.len() as u32 + 1).to_le_bytes());
    out.extend_from_slice(data.as_bytes());
    out.push(0);
    out
}

#[test]
fn a_machine_read_back_is_the_machine() {
    let t = TestDomain::new("machine");
    let mut a = Component::builder("talker").domain(t.domain()).interfaces(interfaces()).build().unwrap();
    let mut b = Component::builder("listener").domain(t.domain()).interfaces(interfaces()).build().unwrap();
    let mut out = a.connect_out_bytes("/chatter", "test_msgs/msg/Text", Options::default()).unwrap();
    let mut input = b.connect_in_bytes("/chatter", "test_msgs/msg/Text", Options::default()).unwrap();
    out.set(&text("hello")).unwrap();
    assert!(input.updated().unwrap(), "the listener sees it");

    let p = Picture::take(&t.domain(), "robot\tone").unwrap();
    assert_eq!(p.host, "robot\tone");
    assert_eq!(p.records.len(), 2, "{:?}", p.records);
    assert_eq!(p.slots.len(), 1);
    assert_eq!(p.slots[0].topic, "/chatter");
    assert_eq!(p.slots[0].info.seq, 1);
    assert_eq!(p.slots[0].info.readers.len(), 1, "the listener reads it");
    let me = std::process::id();
    assert!(p.is_alive(me) && !p.is_alive(u32::MAX - 1));

    // What travels is all there is: the same picture comes back.
    let back = Picture::decode(&p.encode()).unwrap();
    assert_eq!(back, p);
}

#[test]
fn what_is_in_a_name_and_in_a_cycle_comes_back_whole() {
    let t = TestDomain::new("names");
    let mut p = Picture::take(&t.domain(), "lab").unwrap();
    assert!(p.records.is_empty() && p.slots.is_empty() && p.cycles.is_empty());
    p.cycles.push(StatusInfo {
        stuck: None,
        name: "/odd\tname\nwith\\slashes".into(),
        pid: 42,
        alive: true,
        status: CycleStatus {
            period_ns: 10_000_000,
            deadline_ns: 5_000_000,
            cycle: 7,
            steps: 6,
            held: 1,
            deadline_misses: 2,
            skipped: 3,
            last_step_ns: 100,
            max_step_ns: 900,
            last_late_ns: 4,
            max_late_ns: u64::MAX,
            updated_mono_ns: 123,
            state: 3,
            rt_priority: 80,
            lifecycle: 1,
            lock_waits: 2,
            lock_max_wait_ns: 1_800_000,
            lock_max_hold_ns: u64::MAX,
            // Not carried to other machines: read back as 0.
            cpu: 0,
            // What real-time steps allocated, and that it is watched (Aud-4): carried.
            allocations: 7,
            watched: 1,
            // What its inputs lost (D-171) and found busy (D-177): carried.
            lost: 5,
            busy: 9,
            // What it gave to its life cycle (D-182): carried.
            withheld: 4,
            // Why its worst late cycle was late (D-184): carried.
            late_cause: crom_shm::LATE_OWN_WORK,
            late_cause_ns: 3_000_000,
            // The console lines its process lost (D-186): carried.
            console_lost: 3,
        },
        cause: "deadline\tmissed".into(),
        role: "chain rt".into(),
    });
    p.alive.insert(42);
    let back = Picture::decode(&p.encode()).unwrap();
    assert_eq!(back, p);
    assert_eq!(back.cycles[0].name, "/odd\tname\nwith\\slashes");
    // A cycle from a machine of before the busy reads (22 numbers): none.
    let older = p.encode().replace(" 5 9 4 2 3000000 3\n", " 5\n");
    assert_ne!(older, p.encode());
    let back = Picture::decode(&older).unwrap();
    assert_eq!((back.cycles[0].status.lost, back.cycles[0].status.busy), (5, 0));
    // One of before the cycles withheld (23 numbers): none, and held as it was (D-182).
    let older = p.encode().replace(" 5 9 4 2 3000000 3\n", " 5 9\n");
    assert_ne!(older, p.encode());
    let back = Picture::decode(&older).unwrap();
    let s = back.cycles[0].status;
    assert_eq!((s.held, s.busy, s.withheld), (1, 9, 0));
    // One of before the causes of late cycles (24 numbers): none (D-184).
    let older = p.encode().replace(" 5 9 4 2 3000000 3\n", " 5 9 4\n");
    assert_ne!(older, p.encode());
    let s = Picture::decode(&older).unwrap().cycles[0].status;
    assert_eq!((s.withheld, s.late_cause, s.late_cause_ns), (4, crom_shm::LATE_UNKNOWN, 0));
    // One of before the console count (26 numbers): none (D-186).
    let older = p.encode().replace(" 5 9 4 2 3000000 3\n", " 5 9 4 2 3000000\n");
    assert_ne!(older, p.encode());
    let s = Picture::decode(&older).unwrap().cycles[0].status;
    assert_eq!((s.late_cause_ns, s.console_lost), (3_000_000, 0));
}

#[test]
fn what_is_not_a_picture_is_said_with_its_line() {
    assert!(Picture::decode("").unwrap_err().contains("empty"));
    assert!(Picture::decode("hello\n").unwrap_err().contains("not a picture"));
    let head = "picture\tlab\t5\n";
    for (bad, says) in [
        ("alive\t1,x\n", "line 2"),
        ("slot\t/a\tw\tzz\t1\t1\t1\t1\t1\t1\t1\t1\t1\t1\t\n", "type hash"),
        ("cycle\t/a\t1\t1\t\t\t1 2 3\n", "3 numbers of a cycle"),
        ("record\tnot a record\n", "line 2"),
        ("mystery\t1\n", "what is 'mystery'"),
    ] {
        let e = Picture::decode(&format!("{head}{bad}")).unwrap_err();
        assert!(e.contains(says), "{bad:?}: {e}");
    }
}

#[test]
fn the_machines_that_told_nothing_come_before_the_pictures_and_old_readers_skip_them() {
    use crom::remote::{silent_text, Machines, Silent};
    use std::time::Duration;
    let mut lab = Picture::decode("picture\tlab\t5\nalive\t1\n").unwrap();
    lab.alive.insert(7);
    let silent = vec![
        Silent { host: "robot-c".into(), gone_for: None },
        Silent { host: "robot-d".into(), gone_for: Some(Duration::from_millis(1500)) },
        // Answered after all: not silent.
        Silent { host: "lab".into(), gone_for: None },
    ];
    let answer = format!("{}{}", silent_text(&silent), lab.encode());
    let told = Machines::parse(&answer);
    assert_eq!(told.pictures, vec![lab.clone()]);
    assert_eq!(told.silent, silent[..2].to_vec());
    // A reader of before this: the pictures, nothing lost.
    assert_eq!(Picture::decode_all(&answer), vec![lab.clone()]);
    // What does not read is left out; a host with a tab cannot break the lines.
    let odd = "silent\t\t-\nsilent\tx\tsoon\nsilent\nnoise\nsilent\tok\t-\n";
    assert_eq!(Machines::parse(odd).silent, vec![Silent { host: "ok".into(), gone_for: None }]);
    let tabbed = silent_text(&[Silent { host: "a\tb".into(), gone_for: None }]);
    assert_eq!(Machines::parse(&tabbed).silent[0].host, "a\tb", "whole (D-118)");
    // `silent` lines after a picture belong to no one: they do not break it either.
    assert!(Machines::parse(&format!("{}silent\tlate\t-\n", lab.encode())).silent.is_empty());
    // Twice the same machine: once.
    let twice = silent_text(&[silent[0].clone(), silent[0].clone()]);
    assert_eq!(Machines::parse(&twice).silent.len(), 1);
    // Words, in seconds and then minutes, rounded as every tool rounds (`units::human_duration`).
    assert_eq!(silent[1].why(), "its daemon left the network 1.5 s ago");
    let long = Silent { host: "x".into(), gone_for: Some(Duration::from_secs(600)) };
    assert_eq!(long.why(), "its daemon left the network 10 min ago");
    assert_eq!(silent[0].why(), "it did not answer within 1 s");
    assert!(Machines::parse("").pictures.is_empty());
}

#[test]
fn a_cycle_from_an_older_or_a_newer_machine_is_read() {
    let head = "picture\tlab\t5\n";
    let numbers: Vec<String> = (1..=22).map(|n| n.to_string()).collect();
    let line = |n: usize| format!("{head}cycle\t/a\t1\t1\t\t\t{}\n", numbers[..n].join(" "));
    // Older, before the guarded states: their words are zero.
    let old = Picture::decode(&line(15)).unwrap();
    let s = old.cycles[0].status;
    assert_eq!((s.period_ns, s.lifecycle, s.lock_waits, s.lock_max_hold_ns), (1, 15, 0, 0));
    // Before the watched allocations (Aud-4): not watched, nothing counted.
    let s = Picture::decode(&line(18)).unwrap().cycles[0].status;
    assert_eq!((s.lock_max_hold_ns, s.allocations, s.watched), (18, 0, 0));
    // Ours, and a newer one that adds: what it added is left.
    for n in [20, 22] {
        let s = Picture::decode(&line(n)).unwrap().cycles[0].status;
        assert_eq!((s.lifecycle, s.lock_waits, s.lock_max_wait_ns, s.lock_max_hold_ns), (15, 16, 17, 18), "{n}");
        assert_eq!((s.allocations, s.watched), (19, 20), "{n}");
    }
}

#[test]
fn a_reader_from_an_older_or_a_newer_machine_is_read() {
    let head = "picture\tlab\t5\n";
    let hash = "00".repeat(32);
    let slot = |reader: &str| format!("{head}slot\t/a\tw\t{hash}\t1\t4\t2\t7\t1\t3\t0\t0\t0\t100\t{reader}\n");
    let reader = |r: &str| Picture::decode(&slot(r)).unwrap().slots[0].info.readers[0];
    // Before the refused samples (D-110) and before the retries (Aud-1): zero.
    let r = reader("9:1:-:0:3");
    assert_eq!((r.pid, r.read_seq, r.rejected, r.retries), (9, 3, 0, 0));
    assert_eq!(reader("9:1:2:1:3:4").rejected, 4);
    // Before the losses (D-171): zero.
    let r = reader("9:1:2:1:3:4:5");
    assert_eq!((r.pinned, r.waiting, r.rejected, r.retries, r.lost), (Some(2), true, 4, 5, 0));
    // Ours, and a newer one that adds: what it added is left.
    for line in ["9:1:2:1:3:4:5:6", "9:1:2:1:3:4:5:6:7"] {
        let r = reader(line);
        assert_eq!((r.pinned, r.waiting, r.rejected, r.retries, r.lost), (Some(2), true, 4, 5, 6), "{line}");
    }
    assert!(Picture::decode(&slot("9:1:2")).unwrap_err().contains("a reader"));
}

// Every part of a picture can be named by whoever gets one, through crom alone.
#[test]
fn every_part_of_a_picture_has_a_name_of_crom() {
    fn parts(p: &Picture) -> (Vec<&EndpointRecord>, Vec<&SlotInfo>, Vec<&ReaderInfo>, Vec<&StatusInfo>) {
        let records: Vec<&EndpointRecord> = p.records.iter().chain(&p.services).chain(&p.internal).collect();
        let slots: Vec<&SlotInfo> = p.slots.iter().chain(&p.service_slots).map(|s| &s.info).collect();
        let readers: Vec<&ReaderInfo> = slots.iter().flat_map(|s| &s.readers).collect();
        (records, slots, readers, p.cycles.iter().collect())
    }
    let t = TestDomain::new("parts");
    let mut c = Component::builder("namer").domain(t.domain()).interfaces(interfaces()).build().unwrap();
    let mut out = c.connect_out_bytes("/named", "test_msgs/msg/Text", Options::default()).unwrap();
    let mut input = c.connect_in_bytes("/named", "test_msgs/msg/Text", Options::default()).unwrap();
    out.set(&text("hi")).unwrap();
    let _ = input.take().unwrap();
    let picture = Picture::take(&t.domain(), "here").unwrap();
    let (records, slots, readers, cycles) = parts(&picture);
    let directions: Vec<Direction> = records.iter().map(|r| r.direction).collect();
    assert!(directions.contains(&Direction::Publisher) && directions.contains(&Direction::Subscription));
    let _hashes: Vec<&TypeHash> = records.iter().map(|r| &r.type_hash).collect();
    assert!(!slots.is_empty() && !readers.is_empty(), "{picture:?}");
    let _states: Vec<&CycleStatus> = cycles.iter().map(|c| &c.status).collect();
}

// A reader (D-158) says, look after look, what a picture taken now says.
fn same_as_now(t: &TestDomain, reader: &mut crom::picture::Reader) -> Picture {
    let mut followed = reader.take("robot").unwrap();
    let now = Picture::take(&t.domain(), "robot").unwrap();
    followed.mono_ns = now.mono_ns;
    assert_eq!(followed, now);
    followed
}

#[test]
fn a_reader_follows_the_machine_as_components_come_and_go() {
    let t = TestDomain::new("reader");
    let mut reader = crom::picture::Reader::new(&t.domain());
    assert!(same_as_now(&t, &mut reader).records.is_empty(), "nothing yet, no directory");
    let mut a = Component::builder("talker").domain(t.domain()).interfaces(interfaces()).build().unwrap();
    let mut out = a.connect_out_bytes("/chatter", "test_msgs/msg/Text", Options::default()).unwrap();
    out.set(&text("one")).unwrap();
    let seen = same_as_now(&t, &mut reader);
    assert_eq!((seen.records.len(), seen.slots.len(), seen.slots[0].info.seq), (1, 1, 1));
    // A listener comes, reads; the figures move with no new file.
    let mut b = Component::builder("listener").domain(t.domain()).interfaces(interfaces()).build().unwrap();
    let mut input = b.connect_in_bytes("/chatter", "test_msgs/msg/Text", Options::default()).unwrap();
    out.set(&text("two")).unwrap();
    assert!(input.updated().unwrap());
    let seen = same_as_now(&t, &mut reader);
    assert_eq!((seen.records.len(), seen.slots[0].info.seq, seen.slots[0].info.readers.len()), (2, 2, 1));
    for n in 3..6 {
        out.set(&text("more")).unwrap();
        assert_eq!(same_as_now(&t, &mut reader).slots[0].info.seq, n);
    }
    // What does not read as a record is left out, as before.
    std::fs::write(t.domain().endpoints_dir().join("broken.ep"), "not a record").unwrap();
    assert_eq!(same_as_now(&t, &mut reader).records.len(), 2);
    // The listener goes: its record and its place among the readers with it.
    drop(input);
    drop(b);
    let seen = same_as_now(&t, &mut reader);
    assert_eq!((seen.records.len(), seen.slots[0].info.readers.len()), (1, 0));
    // The talker goes: nothing is left but the broken file.
    drop(out);
    drop(a);
    let seen = same_as_now(&t, &mut reader);
    assert!(seen.records.is_empty() && seen.slots.is_empty(), "{seen:?}");
}
