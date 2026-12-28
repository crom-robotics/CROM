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

//! Tests of the user API: components talking to each other through shared memory.

use crom::{Component, Domain, Error, Message, MessageError, Options, Value};
use crom_core::endpoint::{scan, Direction};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

const TIMEOUT: Duration = Duration::from_secs(10);

// A private domain directory per test, removed at the end.
struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-api-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn at(dir: &str) -> Self {
        TestDomain { dir: PathBuf::from(dir) }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(7, &self.dir).unwrap()
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        self.component_in("/", name)
    }

    fn component_in(&self, namespace: &str, name: &str) -> Component<MemorySource> {
        Component::builder(name).namespace(namespace).domain(self.domain()).interfaces(interfaces()).build().unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    s.insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec")
        .insert("std_msgs/msg/Header", "builtin_interfaces/Time stamp\nstring frame_id")
        .insert(
            "sensor_msgs/msg/Image",
            "std_msgs/Header header\nuint32 height\nuint32 width\nstring encoding\nuint8 is_bigendian\n\
             uint32 step\nuint8[] data",
        );
    s.insert("test_msgs/msg/Text", "string data")
        .insert("test_msgs/msg/Counter", "uint64 value\nfloat64 x")
        .insert("test_msgs/msg/Picky", "string data");
    s
}

#[derive(Debug, Clone, PartialEq)]
struct Text(String);

impl Message for Text {
    const TYPE: &'static str = "test_msgs/msg/Text";

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        out.extend_from_slice(&crom::cdr::HEADER_LE);
        out.extend_from_slice(&(self.0.len() as u32 + 1).to_le_bytes());
        out.extend_from_slice(self.0.as_bytes());
        out.push(0);
        Ok(())
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        let len = bytes.get(4..8).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize);
        match len.and_then(|l| bytes.get(8..8 + l.checked_sub(1)?)) {
            Some(text) => Ok(Text(String::from_utf8(text.to_vec()).map_err(|e| MessageError(e.to_string()))?)),
            None => Err(MessageError("truncated string".into())),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Counter {
    value: u64,
    x: f64,
}

impl Message for Counter {
    const TYPE: &'static str = "test_msgs/msg/Counter";

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        out.extend_from_slice(&crom::cdr::HEADER_LE);
        out.extend_from_slice(&self.value.to_le_bytes());
        out.extend_from_slice(&self.x.to_le_bytes());
        Ok(())
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        let field = |o: usize| -> Result<[u8; 8], MessageError> {
            bytes.get(o..o + 8).and_then(|b| b.try_into().ok()).ok_or(MessageError("truncated".into()))
        };
        Ok(Counter { value: u64::from_le_bytes(field(4)?), x: f64::from_le_bytes(field(12)?) })
    }
}

// Refuses to encode or decode the text "poison".
#[derive(Debug, Clone, PartialEq)]
struct Picky(String);

impl Message for Picky {
    const TYPE: &'static str = "test_msgs/msg/Picky";

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        if self.0 == "unsendable" {
            return Err(MessageError("refused to encode".into()));
        }
        Text(self.0.clone()).encode(out)
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        match Text::decode(bytes)?.0.as_str() {
            "poison" => Err(MessageError("refused to decode".into())),
            other => Ok(Picky(other.to_string())),
        }
    }
}

// Polls until `f` gives a value; fails the test after TIMEOUT.
fn eventually<R>(what: &str, mut f: impl FnMut() -> Option<R>) -> R {
    let deadline = Instant::now() + TIMEOUT;
    loop {
        if let Some(r) = f() {
            return r;
        }
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(5));
    }
}

#[test]
fn nothing_to_read_before_anyone_writes() {
    let t = TestDomain::new();
    let mut c = t.component("reader");
    let mut input = c.connect_in::<Text>("/chatter").unwrap();
    assert_eq!(input.topic(), "/chatter");
    assert_eq!(input.get().unwrap(), None);
    assert!(!input.updated().unwrap());
    assert!(!input.has_writer());
    assert_eq!(input.info(), None);
}

#[test]
fn an_output_knows_how_many_read_it() {
    let t = TestDomain::new();
    let (mut a, mut b) = (t.component("a"), t.component("b"));
    let mut out = a.connect_out::<Text>("/chatter").unwrap();
    let other = b.connect_out::<Text>("/chatter").unwrap();
    assert_eq!((out.readers(), other.readers()), (0, 0));
    // An input reads every writer of its topic, from the moment it connects.
    let first = a.connect_in::<Text>("/chatter").unwrap();
    assert_eq!((out.readers(), other.readers()), (1, 1));
    let mut second = b.connect_in::<Text>("/chatter").unwrap();
    let _elsewhere = b.connect_in::<Text>("/other").unwrap();
    assert_eq!((out.readers(), other.readers()), (2, 2));
    // A writer that arrives later is read by every input of its topic, the discoverer of the
    // process connects them all at once (D-170).
    let late = b.connect_out::<Text>("/chatter").unwrap();
    second.get().unwrap();
    assert_eq!(late.readers(), 2);
    // Publishing changes nothing, and an input that goes away is one less.
    out.set(&Text("one".into())).unwrap();
    assert_eq!(out.readers(), 2);
    drop(first);
    assert_eq!((out.readers(), other.readers()), (1, 1));
    // An input moved to another topic reads the other topic.
    second.remap("/other").unwrap();
    second.get().unwrap();
    assert_eq!(out.readers(), 0);
    // The same for the outputs without a type known at compile time.
    let dynamic = a.connect_out_dyn("/dynamic", Text::TYPE, Options::default()).unwrap();
    let bytes = a.connect_out_bytes("/bytes", Text::TYPE, Options::default()).unwrap();
    assert_eq!((dynamic.readers(), bytes.readers()), (0, 0));
    let mut reader = b.connect_in_bytes("/bytes", Text::TYPE, Options::default()).unwrap();
    let _ = reader.updated();
    let _ = reader.latest();
    assert_eq!(bytes.readers(), 1);
}

#[test]
fn set_then_get() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out::<Text>("/chatter").unwrap();
    let mut input = c.connect_in::<Text>("/chatter").unwrap();
    assert!(input.has_writer());
    assert_eq!(input.get().unwrap(), None, "connected but nothing written yet");

    assert_eq!(out.set(&Text("one".into())).unwrap(), 1);
    assert!(input.updated().unwrap());
    assert_eq!(input.get().unwrap(), Some(&Text("one".into())));
    assert!(!input.updated().unwrap(), "taken: no longer new");
    let info = input.info().unwrap();
    assert_eq!(info.seq, 1);
    let age = input.age().unwrap();
    assert!(age < Duration::from_secs(5), "stamp is the time of writing: {age:?}");

    // Without a new write, the same value stays available.
    assert_eq!(input.get().unwrap(), Some(&Text("one".into())));
    assert_eq!(input.info().unwrap(), info);

    assert_eq!(out.set(&Text("two".into())).unwrap(), 2);
    assert_eq!(out.set(&Text(String::new())).unwrap(), 3);
    assert!(input.updated().unwrap());
    assert_eq!(input.get().unwrap(), Some(&Text(String::new())), "only the latest value is kept");
    assert_eq!(input.info().unwrap().seq, 3);
}

#[test]
fn a_late_reader_gets_the_last_value() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out::<Counter>("/count").unwrap();
    for value in 1..=5 {
        out.set(&Counter { value, x: 0.5 }).unwrap();
    }
    let mut late = t.component("late");
    let mut input = late.connect_in::<Counter>("/count").unwrap();
    assert!(input.updated().unwrap());
    assert_eq!(input.get().unwrap(), Some(&Counter { value: 5, x: 0.5 }));
    assert_eq!(input.info().unwrap().seq, 5);
}

#[test]
fn a_reader_attaches_when_the_writer_appears_later() {
    let t = TestDomain::new();
    let mut reader = t.component("reader");
    let mut input = reader.connect_in::<Text>("/later").unwrap();
    assert_eq!(input.get().unwrap(), None);

    let mut writer = t.component("writer");
    let mut out = writer.connect_out::<Text>("/later").unwrap();
    out.set(&Text("hello".into())).unwrap();
    let got = eventually("the reader to attach", || input.get().unwrap().cloned());
    assert_eq!(got, Text("hello".into()));
    assert!(input.has_writer());
}

#[test]
fn several_readers_see_the_same_values() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let options = Options { max_readers: 8, ..Options::default() };
    let mut out = c.connect_out_with::<Counter>("/count", options).unwrap();
    let mut readers: Vec<_> = (0..8).map(|_| c.connect_in::<Counter>("/count").unwrap()).collect();
    for value in 1..=3 {
        out.set(&Counter { value, x: value as f64 }).unwrap();
        for r in &mut readers {
            assert_eq!(r.get().unwrap(), Some(&Counter { value, x: value as f64 }));
        }
    }
    // The ninth exceeds the limit declared.
    assert!(matches!(c.connect_in::<Counter>("/count"), Err(Error::Shm(crom_shm::Error::TooManyReaders))));
    // Dropping one frees its place.
    readers.pop();
    assert!(c.connect_in::<Counter>("/count").is_ok());
}

// Ids of the writers that have a slot in a topic of the test domain.
fn slots(t: &TestDomain, topic: &str) -> Vec<String> {
    crom_shm::writers(&t.dir, topic).unwrap()
}

#[test]
fn a_topic_admits_several_writers() {
    let t = TestDomain::new();
    let mut a = t.component("a");
    let mut b = t.component("b");
    let mut reader = t.component("reader");
    let mut input = reader.connect_in::<Text>("/chatter").unwrap();
    assert_eq!(input.writers(), 0);

    let mut out_a = a.connect_out::<Text>("/chatter").unwrap();
    let mut out_b = b.connect_out::<Text>("/chatter").unwrap();
    // Each writer has its own record and its own slot.
    let records: Vec<_> = scan(&t.domain().endpoints_dir()).unwrap().into_iter().map(|(_, r)| r.unwrap()).collect();
    let mut recorded: Vec<String> =
        records.iter().filter(|r| r.direction == Direction::Publisher).map(|r| r.slot.clone()).collect();
    recorded.sort();
    assert_eq!(recorded.len(), 2);
    assert_ne!(recorded[0], recorded[1]);
    assert_eq!(slots(&t, "/chatter"), recorded);
    assert!(records.iter().filter(|r| r.direction == Direction::Subscription).all(|r| r.slot.is_empty()));

    // The reader gets whatever was published last, whoever wrote it.
    assert_eq!(out_a.set(&Text("a1".into())).unwrap(), 1);
    assert_eq!(input.get().unwrap(), Some(&Text("a1".into())));
    assert_eq!(input.writers(), 2);
    assert_eq!(out_b.set(&Text("b1".into())).unwrap(), 1, "each writer counts on its own");
    assert!(input.updated().unwrap());
    assert_eq!(input.get().unwrap(), Some(&Text("b1".into())));
    assert!(!input.updated().unwrap());
    // Both published since the last read: the newest wins and the older one is not handed out later.
    out_b.set(&Text("b2".into())).unwrap();
    out_a.set(&Text("a2".into())).unwrap();
    assert_eq!(input.get().unwrap(), Some(&Text("a2".into())));
    assert_eq!(input.info().unwrap().seq, 2);
    assert!(!input.updated().unwrap());
    assert_eq!(input.get().unwrap(), Some(&Text("a2".into())));

    // One writer leaves: the other keeps feeding the topic, and the value read stays.
    drop(out_a);
    assert_eq!(slots(&t, "/chatter").len(), 1);
    assert!(!input.updated().unwrap());
    assert_eq!(input.writers(), 1);
    assert!(input.has_writer());
    assert_eq!(input.get().unwrap(), Some(&Text("a2".into())));
    out_b.set(&Text("b3".into())).unwrap();
    assert_eq!(input.get().unwrap(), Some(&Text("b3".into())));
    drop(out_b);
    assert!(!input.updated().unwrap());
    assert_eq!((input.writers(), input.has_writer()), (0, false));
    assert_eq!(input.get().unwrap(), Some(&Text("b3".into())), "the value outlives every writer");
    assert!(slots(&t, "/chatter").is_empty());
}

#[test]
fn one_component_may_write_a_topic_twice() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut first = c.connect_out::<Text>("/twice").unwrap();
    let mut second = c.connect_out::<Text>("/twice").unwrap();
    let mut input = c.connect_in::<Text>("/twice").unwrap();
    first.set(&Text("first".into())).unwrap();
    second.set(&Text("second".into())).unwrap();
    assert_eq!(input.get().unwrap(), Some(&Text("second".into())));
    assert_eq!(slots(&t, "/twice").len(), 2);
}

#[test]
fn a_value_published_before_its_writer_left_is_still_read() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut stays = c.connect_out::<Text>("/t").unwrap();
    let mut input = c.connect_in::<Text>("/t").unwrap();
    stays.set(&Text("old".into())).unwrap();
    assert_eq!(input.get().unwrap(), Some(&Text("old".into())));
    {
        let mut leaves = c.connect_out::<Text>("/t").unwrap();
        // The reader attaches to a writer when it looks at the topic.
        assert!(!input.updated().unwrap());
        leaves.set(&Text("last words".into())).unwrap();
    }
    // The slot is gone from the directory, but this reader was attached to it.
    assert_eq!(slots(&t, "/t").len(), 1);
    assert_eq!(input.get().unwrap(), Some(&Text("last words".into())));
    assert_eq!(input.writers(), 1);
    // A writer that comes and goes between two looks of the reader is never seen.
    {
        let mut ghost = c.connect_out::<Text>("/t").unwrap();
        ghost.set(&Text("unseen".into())).unwrap();
    }
    assert!(!input.updated().unwrap());
    assert_eq!(input.get().unwrap(), Some(&Text("last words".into())));
}

#[test]
fn a_writer_the_discoverer_connected_that_left_before_the_reader_looked_is_never_seen() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut stays = c.connect_out::<Text>("/t").unwrap();
    let mut input = c.connect_in::<Text>("/t").unwrap();
    stays.set(&Text("old".into())).unwrap();
    assert_eq!(input.get().unwrap(), Some(&Text("old".into())));
    {
        let mut ghost = c.connect_out::<Text>("/t").unwrap();
        ghost.set(&Text("unseen".into())).unwrap();
        // The discoverer connects the ghost for the input while it is alive (D-170).
        crom_shm::discoverer::settle(t.domain().shm_dir(), Duration::from_secs(2));
    }
    // It left before the input looked: the same as if the discoverer had come later.
    assert!(!input.updated().unwrap());
    assert_eq!(input.get().unwrap(), Some(&Text("old".into())));
    assert_eq!(input.writers(), 1);
}

#[test]
fn drain_gives_the_latest_of_each_writer() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut input = c.connect_in::<Counter>("/tf").unwrap();
    let mut seen = Vec::new();
    assert_eq!(input.drain(|v, _| seen.push(v.value)).unwrap(), 0, "nothing before anyone writes");

    let mut outs: Vec<_> = (0..3).map(|_| c.connect_out::<Counter>("/tf").unwrap()).collect();
    // Writer 1 publishes twice: only its newest value counts.
    for (writer, value) in [(1usize, 10u64), (0, 20), (1, 11), (2, 30)] {
        outs[writer].set(&Counter { value, x: writer as f64 }).unwrap();
    }
    let (mut infos, mut who) = (Vec::new(), Vec::new());
    let n = input
        .drain(|v, info| {
            seen.push(v.value);
            infos.push(info.seq);
            who.push(info.writer);
        })
        .unwrap();
    assert_eq!((n, seen.as_slice()), (3, [20, 11, 30].as_slice()), "one per writer, oldest first");
    assert_eq!(infos, [1, 2, 1]);
    // Each sample says which writer it comes from.
    assert!(who[0] != who[1] && who[1] != who[2] && who[0] != who[2], "{who:?}");
    // Everything was taken; the last one is what `get` holds.
    assert!(!input.updated().unwrap());
    assert_eq!(input.drain(|_, _| panic!("nothing new")).unwrap(), 0);
    assert_eq!(input.get().unwrap().map(|c| c.value), Some(30));
    assert_eq!(input.info().unwrap().seq, 1);

    // `get` and `drain` are two readings: what `get` read, a drain still brings, once.
    outs[0].set(&Counter { value: 21, x: 0.0 }).unwrap();
    outs[2].set(&Counter { value: 31, x: 0.0 }).unwrap();
    assert_eq!(input.get().unwrap().map(|c| c.value), Some(31));
    assert_eq!(input.info().unwrap().writer, who[2], "a writer keeps its number");
    seen.clear();
    assert_eq!(input.drain(|v, _| seen.push(v.value)).unwrap(), 2);
    assert_eq!(seen, [21, 31]);
    assert_eq!(input.drain(|_, _| panic!("handed out twice")).unwrap(), 0);

    // A writer that left still delivers what it published before leaving.
    outs[1].set(&Counter { value: 12, x: 0.0 }).unwrap();
    outs.remove(1);
    outs[0].set(&Counter { value: 22, x: 0.0 }).unwrap();
    seen.clear();
    assert_eq!(input.drain(|v, _| seen.push(v.value)).unwrap(), 2);
    assert_eq!(seen, [12, 22]);
    assert_eq!(input.writers(), 2);
}

#[test]
fn drain_reports_a_bad_sample_and_still_delivers_the_others() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut input = c.connect_in::<Picky>("/mixed").unwrap();
    let mut outs: Vec<_> = (0..3).map(|_| c.connect_out::<Picky>("/mixed").unwrap()).collect();
    for (out, text) in outs.iter_mut().zip(["one", "poison", "three"]) {
        out.set(&Picky(text.into())).unwrap();
    }
    let mut seen = Vec::new();
    match input.drain(|v, _| seen.push(v.0.clone())) {
        Err(Error::Message { topic, reason }) => {
            assert_eq!((topic.as_str(), reason.as_str()), ("/mixed", "refused to decode"));
        }
        other => panic!("expected a message error, got {other:?}"),
    }
    assert_eq!(seen, ["one", "three"]);
    // The bad one counts as taken: it is not retried.
    assert_eq!(input.drain(|_, _| panic!("nothing new")).unwrap(), 0);
    assert_eq!(input.get().unwrap(), Some(&Picky("three".into())));
}

#[test]
fn wait_is_woken_by_any_writer() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut input = c.connect_in::<Counter>("/any").unwrap();
    let mut outs: Vec<_> = (0..3).map(|_| c.connect_out::<Counter>("/any").unwrap()).collect();
    assert!(!input.wait(Duration::from_millis(30)).unwrap(), "three silent writers");
    for round in 0..3u64 {
        for (writer, out) in outs.iter_mut().enumerate() {
            let value = round * 10 + writer as u64;
            let start = Instant::now();
            std::thread::scope(|scope| {
                scope.spawn(|| {
                    std::thread::sleep(Duration::from_millis(40));
                    out.set(&Counter { value, x: 0.0 }).unwrap();
                });
                assert!(input.wait(TIMEOUT).unwrap());
            });
            assert!(start.elapsed() >= Duration::from_millis(30), "{:?}", start.elapsed());
            assert!(start.elapsed() < Duration::from_secs(2), "{:?}", start.elapsed());
            assert_eq!(input.get().unwrap().map(|c| c.value), Some(value));
        }
    }
}

#[test]
fn a_writer_that_joins_wakes_a_waiting_reader() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut input = c.connect_in::<Text>("/join").unwrap();
    // A live but silent writer is already there.
    let _silent = c.connect_out::<Text>("/join").unwrap();
    let mut other = t.component("other");
    let start = Instant::now();
    std::thread::scope(|scope| {
        scope.spawn(|| {
            std::thread::sleep(Duration::from_millis(50));
            let mut late = other.connect_out::<Text>("/join").unwrap();
            late.set(&Text("joined".into())).unwrap();
            // Kept alive until the reader has it.
            std::thread::sleep(Duration::from_millis(300));
        });
        assert!(input.wait(TIMEOUT).unwrap());
    });
    assert_eq!(input.get().unwrap(), Some(&Text("joined".into())));
    assert!(start.elapsed() < Duration::from_secs(3), "{:?}", start.elapsed());
}

#[test]
fn several_writers_and_readers_under_load() {
    const WRITERS: u64 = 4;
    const SAMPLES: u64 = 3000;
    let t = TestDomain::new();
    std::thread::scope(|scope| {
        let mut readers = Vec::new();
        for r in 0..3 {
            let mut c = t.component(&format!("reader{r}"));
            let mut input = c.connect_in::<Counter>("/load").unwrap();
            readers.push(scope.spawn(move || {
                // The value of every writer only grows, and all of them reach the end.
                let mut last = [0u64; WRITERS as usize];
                let deadline = Instant::now() + TIMEOUT;
                while last.iter().any(|v| *v < SAMPLES) {
                    assert!(Instant::now() < deadline, "reader {r} stuck at {last:?}");
                    if r == 0 {
                        // One reader blocks, the others spin.
                        input.wait(Duration::from_millis(50)).unwrap();
                    }
                    input
                        .drain(|c, _| {
                            let (writer, n) = ((c.value >> 32) as usize, c.value & 0xffff_ffff);
                            assert!(n > last[writer], "writer {writer} went back from {} to {n}", last[writer]);
                            assert_eq!(c.x, n as f64, "torn sample");
                            last[writer] = n;
                        })
                        .unwrap();
                }
            }));
        }
        for w in 0..WRITERS {
            let mut c = t.component(&format!("writer{w}"));
            scope.spawn(move || {
                let mut out = c.connect_out::<Counter>("/load").unwrap();
                for n in 1..=SAMPLES {
                    out.set(&Counter { value: (w << 32) | n, x: n as f64 }).unwrap();
                    if n % 64 == 0 {
                        std::thread::yield_now();
                    }
                }
                // The last value must stay readable until every reader has it.
                std::thread::sleep(Duration::from_millis(500));
            });
        }
        for r in readers {
            r.join().unwrap();
        }
    });
}

// In a step the view is of the picture taken when the cycle began, as get is.
// Verifies SR-29.
#[test]
fn in_a_step_the_view_is_of_the_picture_of_the_cycle() {
    let t = TestDomain::new();
    let mut c = t.component("camera");
    let options = Options::with_capacity(4096);
    let mut out = c.connect_out_with::<crom::testing::msg::sensor::Image>("/image", options).unwrap();
    let mut input = c.connect_in_with::<crom::testing::msg::sensor::Image>("/image", options).unwrap();
    out.set(&image(7, 10)).unwrap();
    let seen = std::cell::Cell::new(0u8);
    let schedule = crom::Schedule::every(Duration::from_millis(2)).handle_signals(false).max_cycles(1);
    let report = c
        .run(schedule, (&mut input, &mut out), |_, (input, out)| {
            // A publication in the step is for the next cycle: the view still shows 7.
            out.set(&image(8, 10))?;
            seen.set(input.view()?.map_or(0, |v| v.data[0]));
            Ok(())
        })
        .unwrap();
    assert_eq!((report.steps, seen.get()), (1, 7));
}

#[test]
fn the_view_shows_the_newest_value_of_any_writer() {
    let t = TestDomain::new();
    let mut c = t.component("camera");
    let options = Options::with_capacity(4096);
    let mut left = c.connect_out_with::<crom::testing::msg::sensor::Image>("/image", options).unwrap();
    let mut right = c.connect_out_with::<crom::testing::msg::sensor::Image>("/image", options).unwrap();
    let mut input = c.connect_in_with::<crom::testing::msg::sensor::Image>("/image", options).unwrap();
    assert!(input.view().unwrap().is_none());
    left.set(&image(1, 100)).unwrap();
    assert_eq!(input.view().unwrap().unwrap().data[0], 1);
    right.set(&image(2, 200)).unwrap();
    let view = input.view().unwrap().unwrap();
    assert_eq!((view.data[0], view.data.len()), (2, 200));
    // Asking again without news gives the same value, not an older one of another writer.
    assert_eq!(input.view().unwrap().unwrap().data[0], 2);
    left.set(&image(3, 50)).unwrap();
    assert_eq!(input.view().unwrap().unwrap().data[0], 3);
    // The newest value stays after its writer leaves.
    drop(left);
    let view = input.view().unwrap().unwrap();
    assert_eq!((view.data[0], view.data.len()), (3, 50));
    right.set(&image(4, 10)).unwrap();
    assert_eq!(input.view().unwrap().unwrap().data[0], 4);
}

#[test]
fn a_writer_of_another_type_among_good_ones_is_reported() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut good = c.connect_out::<Text>("/mixed_types").unwrap();
    let mut input = c.connect_in::<Text>("/mixed_types").unwrap();
    good.set(&Text("fine".into())).unwrap();
    assert_eq!(input.get().unwrap(), Some(&Text("fine".into())));
    {
        let _intruder = c.connect_out::<Counter>("/mixed_types").unwrap();
        assert!(matches!(input.get(), Err(Error::TypeMismatch { .. })));
        assert!(matches!(input.updated(), Err(Error::TypeMismatch { .. })));
    }
    // Once it is gone the reader works again and has lost nothing.
    good.set(&Text("fine again".into())).unwrap();
    let got = eventually("the reader to recover", || input.get().ok().flatten().cloned());
    assert_eq!(got.0, "fine again");
}

#[test]
fn readers_keep_the_last_value_and_follow_a_new_writer() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut input = c.connect_in::<Text>("/chatter").unwrap();
    {
        let mut first = c.connect_out::<Text>("/chatter").unwrap();
        first.set(&Text("from the first".into())).unwrap();
        eventually("the first value", || input.get().unwrap().cloned());
    }
    assert!(!input.has_writer());
    assert_eq!(input.get().unwrap(), Some(&Text("from the first".into())), "the value outlives its writer");

    let mut second = c.connect_out::<Text>("/chatter").unwrap();
    second.set(&Text("from the second".into())).unwrap();
    let got = eventually("the reader to follow the new writer", || {
        input.get().unwrap().filter(|v| v.0 == "from the second").cloned()
    });
    assert_eq!(got.0, "from the second");
    assert!(input.has_writer());
    assert_eq!(input.info().unwrap().seq, 1, "a new writer starts its own sequence");
}

#[test]
fn type_clashes_are_reported() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let _out = c.connect_out::<Text>("/topic").unwrap();
    match c.connect_in::<Counter>("/topic") {
        Err(Error::TypeMismatch { topic, requested }) => {
            assert_eq!((topic.as_str(), requested.as_str()), ("/topic", "test_msgs/msg/Counter"));
        }
        other => panic!("expected TypeMismatch, got {other:?}"),
    }
    // The failed connection left no record.
    assert_eq!(scan(&t.domain().endpoints_dir()).unwrap().len(), 1);

    // Reader first, writer of another type later: the reader finds out when it looks.
    let mut early = c.connect_in::<Counter>("/other").unwrap();
    let _late_writer = c.connect_out::<Text>("/other").unwrap();
    let err = eventually("the clash to surface", || early.get().err());
    assert!(matches!(err, Error::TypeMismatch { .. }), "{err:?}");
}

#[test]
fn a_message_that_does_not_fit_makes_an_elastic_output_larger() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let options = Options { history: 16, ..Options::with_capacity(16) };
    let mut out = c.connect_out_with::<Text>("/grows", options).unwrap();
    let mut every = c.connect_in::<Text>("/grows").unwrap();
    let mut latest = c.connect_in::<Text>("/grows").unwrap();
    let (small, first) = (out.capacity(), slots(&t, "/grows"));
    assert_eq!(out.set(&Text("a".into())).unwrap(), 1);
    let big = "x".repeat(3 * small);
    // Published, numbered after the last, in a larger slot that replaced the first.
    assert_eq!(out.set(&Text(big.clone())).unwrap(), 2);
    assert!(out.capacity() > big.len() && out.capacity().is_power_of_two(), "{}", out.capacity());
    assert_eq!(out.set(&Text("b".into())).unwrap(), 3);
    let now = slots(&t, "/grows");
    assert_eq!(now.len(), 1);
    assert_ne!(now, first, "a new writer took over");
    // Who takes everything gets everything, in order, with no gap; who takes the
    // latest gets the latest.
    let mut got = Vec::new();
    every.drain(|m, info| got.push((m.0.clone(), info.seq))).unwrap();
    assert_eq!(got, [("a".to_string(), 1), (big, 2), ("b".to_string(), 3)]);
    assert_eq!(latest.get().unwrap(), Some(&Text("b".into())));
    // A reader that arrives now finds the larger slot.
    let mut late = c.connect_in::<Text>("/grows").unwrap();
    assert_eq!(late.get().unwrap(), Some(&Text("b".into())));
}

#[test]
fn readers_holding_every_buffer_make_an_elastic_output_add_buffers() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out::<Counter>("/held").unwrap();
    let mut readers: Vec<_> = (0..12).map(|_| c.connect_in::<Counter>("/held").unwrap()).collect();
    // Each reader keeps the value it took, and the buffer under it, while the writer
    // goes on: the writer never runs out, it makes room.
    for (value, reader) in (1..=12).zip(&mut readers) {
        assert_eq!(out.set(&Counter { value, x: 0.0 }).unwrap(), value);
        let got = eventually("the reader to take its value", || reader.get().unwrap().cloned());
        assert_eq!(got.value, value);
    }
    assert_eq!(out.set(&Counter { value: 13, x: 0.0 }).unwrap(), 13);
    for reader in &mut readers {
        assert_eq!(eventually("the last value", || reader.get().unwrap().cloned()).value, 13);
    }
}

#[test]
fn a_fixed_output_never_grows() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    // Fixed needs to know its size: from the type, or declared.
    match c.connect_out_with::<Text>("/f", Options { fixed: true, ..Options::default() }) {
        Err(Error::Options { topic, reason }) => {
            assert_eq!(topic, "/f");
            assert!(reason.contains("capacity"), "{reason}");
        }
        other => panic!("expected an options error, got {other:?}"),
    }
    let options = Options { fixed: true, wait_free_readers: 2, ..Options::with_capacity(64) };
    let mut out = c.connect_out_with::<Counter>("/f", options).unwrap();
    let first = slots(&t, "/f");
    let mut readers: Vec<_> = (0..5).map(|_| c.connect_in::<Counter>("/f").unwrap()).collect();
    // Two readers, as declared, never wait and are never waited for: each may hold two
    // buffers while its writer helps it (Aud-1), so 6 buffers.
    let shm = crom::inspect::slots(&t.domain(), "/f");
    assert_eq!(shm[0].1.n_buffers, 6);
    // Each reader holds a different message: five held and the latest take all six.
    for (value, reader) in (1..=5).zip(&mut readers) {
        out.set(&Counter { value, x: 0.0 }).unwrap();
        assert_eq!(reader.get().unwrap().unwrap().value, value);
    }
    out.set(&Counter { value: 6, x: 0.0 }).unwrap();
    // Beyond what was declared: no room, and no growing.
    assert!(matches!(out.set(&Counter { value: 7, x: 0.0 }), Err(Error::Shm(crom_shm::Error::NoFreeBuffer))));
    assert_eq!(slots(&t, "/f"), first);
}

#[test]
fn an_elastic_output_starts_from_the_size_of_its_type() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    // Bounded: its largest message, exactly; never grows. Not bounded: a small start.
    let counter = c.connect_out::<Counter>("/bounded").unwrap();
    assert_eq!(counter.capacity(), 4 + 8 + 8);
    let text = c.connect_out::<Text>("/unbounded").unwrap();
    assert_eq!(text.capacity(), 4096);
    // Declared wins.
    let declared = c.connect_out_with::<Counter>("/declared", Options::with_capacity(1000)).unwrap();
    assert_eq!(declared.capacity(), 1000);
}

#[test]
fn oversized_messages_are_refused_without_harm() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_with::<Text>("/small", Options { fixed: true, ..Options::with_capacity(16) }).unwrap();
    let mut input = c.connect_in::<Text>("/small").unwrap();
    assert!(out.capacity() >= 16);
    let fits = "x".repeat(out.capacity() - 9);
    let too_big = "x".repeat(out.capacity() - 8);

    out.set(&Text(fits.clone())).unwrap();
    match out.set(&Text(too_big)) {
        Err(Error::TooLarge { topic, len, capacity }) => {
            assert_eq!(topic, "/small");
            assert_eq!((len, capacity), (out.capacity() + 1, out.capacity()));
        }
        other => panic!("expected TooLarge, got {other:?}"),
    }
    assert_eq!(input.get().unwrap(), Some(&Text(fits)), "the refused message changed nothing");
    assert_eq!(out.set(&Text("ok".into())).unwrap(), 2, "the sequence has no gap");
    assert_eq!(input.get().unwrap(), Some(&Text("ok".into())));
}

#[test]
fn a_message_that_fails_to_decode_is_reported_once() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out::<Picky>("/picky").unwrap();
    let mut input = c.connect_in::<Picky>("/picky").unwrap();
    out.set(&Picky("good".into())).unwrap();
    assert_eq!(input.get().unwrap(), Some(&Picky("good".into())));

    out.set(&Picky("poison".into())).unwrap();
    match input.get() {
        Err(Error::Message { topic, reason }) => {
            assert_eq!((topic.as_str(), reason.as_str()), ("/picky", "refused to decode"))
        }
        other => panic!("expected a decode error, got {other:?}"),
    }
    // Not retried: the previous good value is what remains.
    assert!(!input.updated().unwrap());
    assert_eq!(input.get().unwrap(), Some(&Picky("good".into())));
    assert_eq!(input.info().unwrap().seq, 1);

    out.set(&Picky("fine again".into())).unwrap();
    assert_eq!(input.get().unwrap(), Some(&Picky("fine again".into())));
    assert_eq!(input.info().unwrap().seq, 3);
}

#[test]
fn a_message_that_fails_to_encode_publishes_nothing() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out::<Picky>("/picky").unwrap();
    let mut input = c.connect_in::<Picky>("/picky").unwrap();
    match out.set(&Picky("unsendable".into())) {
        Err(Error::Message { reason, .. }) => assert_eq!(reason, "refused to encode"),
        other => panic!("expected an encode error, got {other:?}"),
    }
    assert_eq!(input.get().unwrap(), None);
    assert_eq!(out.set(&Picky("ok".into())).unwrap(), 1);
}

#[test]
fn names_are_resolved_like_ros() {
    let t = TestDomain::new();
    let mut c = t.component_in("/robot1", "driver");
    assert_eq!((c.name(), c.namespace()), ("driver", "/robot1"));
    assert_eq!(c.domain().id(), 7);
    assert_eq!(c.connect_out::<Text>("status").unwrap().topic(), "/robot1/status");
    assert_eq!(c.connect_out::<Text>("~/debug").unwrap().topic(), "/robot1/driver/debug");
    assert_eq!(c.connect_out::<Text>("/global").unwrap().topic(), "/global");
    assert_eq!(c.connect_in::<Text>("status").unwrap().topic(), "/robot1/status");
    assert_eq!(c.resolve("~").unwrap(), "/robot1/driver");
    for bad in ["", "a//b", "~x", "/a/", "with space", "/"] {
        assert!(matches!(c.connect_in::<Text>(bad), Err(Error::Name(_))), "{bad:?}");
        assert!(matches!(c.connect_out::<Text>(bad), Err(Error::Name(_))), "{bad:?}");
    }
}

#[test]
fn invalid_component_names_are_refused() {
    let t = TestDomain::new();
    for (ns, name) in [("/", ""), ("/", "a b"), ("/", "a/b"), ("/", "1a"), ("ns", "ok"), ("/ns/", "ok"), ("", "ok")] {
        let r = Component::builder(name).namespace(ns).domain(t.domain()).interfaces(interfaces()).build();
        assert!(matches!(r, Err(Error::Name(_))), "{ns:?} {name:?}");
    }
    assert!(!t.dir.exists(), "nothing is created for an invalid component");
}

#[test]
fn unknown_message_types_are_refused() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    struct Unknown;
    impl Message for Unknown {
        const TYPE: &'static str = "nowhere_msgs/msg/Unknown";
        fn encode(&self, _: &mut Vec<u8>) -> Result<(), MessageError> {
            Ok(())
        }
        fn decode(_: &[u8]) -> Result<Self, MessageError> {
            Ok(Unknown)
        }
    }
    assert!(matches!(c.connect_in::<Unknown>("/x"), Err(Error::Type(crom_idl::Error::NotFound(_)))));
    assert!(matches!(c.connect_out::<Unknown>("/x"), Err(Error::Type(_))));
    assert!(matches!(c.connect_in_dyn("/x", "not a type", Options::default()), Err(Error::Type(_))));
    assert!(scan(&t.domain().endpoints_dir()).unwrap().is_empty());
}

#[test]
fn endpoints_are_recorded_for_the_daemon() {
    let t = TestDomain::new();
    let mut c = t.component_in("/robot1", "driver");
    let options = Options {
        capacity: 4096,
        max_readers: 2,
        depth: 3,
        reliable: false,
        transient_local: true,
        history: 0,
        local: false,
        wait_free_readers: 0,
        fixed: false,
        integrity: false,
        valid_for: None,
        wait_free: false,
    };
    let out = c.connect_out_with::<Text>("status", options).unwrap();
    let input = c.connect_in::<Counter>("/count").unwrap();

    let records: Vec<_> = scan(&t.domain().endpoints_dir()).unwrap().into_iter().map(|(_, r)| r.unwrap()).collect();
    assert_eq!(records.len(), 2);
    let publisher = records.iter().find(|r| r.direction == Direction::Publisher).unwrap();
    assert_eq!(publisher.pid, std::process::id());
    assert_eq!((publisher.namespace.as_str(), publisher.node.as_str()), ("/robot1", "driver"));
    assert_eq!((publisher.topic.as_str(), publisher.ros_type.as_str()), ("/robot1/status", "test_msgs/msg/Text"));
    assert_eq!((publisher.capacity, publisher.depth), (4096, 3));
    assert!(!publisher.reliable && publisher.transient_local);
    let subscription = records.iter().find(|r| r.direction == Direction::Subscription).unwrap();
    assert_eq!((subscription.topic.as_str(), subscription.ros_type.as_str()), ("/count", "test_msgs/msg/Counter"));
    assert_ne!(publisher.type_hash, subscription.type_hash);
    assert!(subscription.reliable && !subscription.transient_local);

    drop(out);
    assert_eq!(scan(&t.domain().endpoints_dir()).unwrap().len(), 1);
    drop(input);
    assert!(scan(&t.domain().endpoints_dir()).unwrap().is_empty());
}

#[test]
fn dynamic_and_typed_endpoints_interoperate() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let text = |s: &str| Value::Struct(vec![Value::String(s.into())]);

    // Dynamic writer, typed and dynamic readers.
    let mut out = c.connect_out_dyn("/dyn", "test_msgs/msg/Text", Options::default()).unwrap();
    let mut typed = c.connect_in::<Text>("/dyn").unwrap();
    let mut dynamic = c.connect_in_dyn("/dyn", "test_msgs/msg/Text", Options::default()).unwrap();
    assert_eq!((out.topic(), dynamic.topic()), ("/dyn", "/dyn"));
    assert_eq!(dynamic.get().unwrap(), None);
    assert_eq!(out.set(&text("ñandú")).unwrap(), 1);
    assert!(dynamic.updated().unwrap());
    assert_eq!(typed.get().unwrap(), Some(&Text("ñandú".into())));
    assert_eq!(dynamic.get().unwrap(), Some(&text("ñandú")));
    assert_eq!(dynamic.info().unwrap().seq, 1);
    assert!(dynamic.has_writer());

    // Typed writer, dynamic reader: the hand-written encoding is real CDR.
    let mut typed_out = c.connect_out::<Counter>("/count").unwrap();
    let mut dyn_in = c.connect_in_dyn("/count", "test_msgs/msg/Counter", Options::default()).unwrap();
    typed_out.set(&Counter { value: u64::MAX, x: -2.5 }).unwrap();
    assert_eq!(dyn_in.get().unwrap(), Some(&Value::Struct(vec![Value::U64(u64::MAX), Value::F64(-2.5)])));

    // A value of the wrong shape is refused and publishes nothing.
    assert!(matches!(out.set(&Value::Struct(vec![Value::U8(1)])), Err(Error::Message { .. })));
    assert!(!dynamic.updated().unwrap());
}

#[test]
fn a_fast_writer_and_a_reader_in_other_threads() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out::<Counter>("/fast").unwrap();
    let mut input = c.connect_in::<Counter>("/fast").unwrap();
    const N: u64 = 200_000;
    let writer = std::thread::spawn(move || {
        for value in 1..=N {
            out.set(&Counter { value, x: value as f64 * 0.5 }).unwrap();
        }
        out
    });
    let deadline = Instant::now() + Duration::from_secs(60);
    let (mut last, mut reads) = (0u64, 0u64);
    while last < N {
        assert!(Instant::now() < deadline, "stuck at {last}");
        if let Some(c) = input.get().unwrap().copied() {
            assert!(c.value >= last, "went back from {last} to {}", c.value);
            assert_eq!(c.x, c.value as f64 * 0.5, "torn value");
            assert_eq!(input.info().unwrap().seq, c.value);
            last = c.value;
            reads += 1;
        }
    }
    let _out = writer.join().unwrap();
    assert!(reads > 0);
}

fn image(fill: u8, len: usize) -> crom::testing::msg::sensor::Image {
    crom::testing::msg::sensor::Image {
        header: crom::testing::msg::sensor::Header {
            stamp: crom::testing::msg::sensor::Time { sec: 7, nanosec: 9 },
            frame_id: "cam".into(),
        },
        height: 1,
        width: len as u32,
        encoding: "mono8".into(),
        is_bigendian: 0,
        step: len as u32,
        data: vec![fill; len],
    }
}

#[test]
fn images_are_written_in_place_and_read_without_copy() {
    use crom::testing::msg::sensor::Image;
    let t = TestDomain::new();
    let mut c = t.component("camera");
    let mut out = c.connect_out_with::<Image>("/image", Options::with_capacity(4096)).unwrap();
    let mut input = c.connect_in::<Image>("/image").unwrap();
    assert!(input.view().unwrap().is_none(), "nothing written yet");

    assert_eq!(out.set(&image(0x11, 1000)).unwrap(), 1);
    assert!(input.updated().unwrap());
    let view = input.view().unwrap().expect("an image");
    assert_eq!((view.header.frame_id, view.header.stamp.sec, view.encoding), ("cam", 7, "mono8"));
    assert_eq!((view.width, view.data.len()), (1000, 1000));
    assert!(view.data.iter().all(|b| *b == 0x11));
    // The view points into shared memory: it survives the writer publishing more,
    // because the buffer stays pinned.
    let pinned = view.data.as_ptr();
    for n in 0..20u8 {
        out.set(&image(n, 1000)).unwrap();
    }
    assert!(view.data.iter().all(|b| *b == 0x11), "a pinned sample must not change");
    assert_eq!(input.info().unwrap().seq, 1);

    // The next view is the newest sample, somewhere else.
    let view = input.view().unwrap().unwrap();
    assert!(view.data.iter().all(|b| *b == 19));
    assert_ne!(view.data.as_ptr(), pinned);
    assert_eq!(input.info().unwrap().seq, 21);
    assert!(!input.updated().unwrap(), "viewing takes the sample, like get");

    // get() still works on the same reader and gives an owned copy.
    out.set(&image(0x55, 10)).unwrap();
    assert_eq!(input.get().unwrap(), Some(&image(0x55, 10)));
}

#[test]
fn an_image_larger_than_the_topic_is_refused_with_its_size() {
    use crom::testing::msg::sensor::Image;
    let t = TestDomain::new();
    let mut c = t.component("camera");
    let mut out =
        c.connect_out_with::<Image>("/image", Options { fixed: true, ..Options::with_capacity(256) }).unwrap();
    let mut input = c.connect_in::<Image>("/image").unwrap();
    let capacity = out.capacity();
    // Everything but the pixels takes 48 bytes in this image: CDR header, stamp,
    // frame id, sizes, encoding, step and the length of the data.
    let fits = image(1, capacity - 48);
    let too_big = image(2, capacity - 47);
    assert_eq!(out.set(&fits).unwrap(), 1);
    match out.set(&too_big) {
        Err(Error::TooLarge { topic, len, capacity: c }) => {
            assert_eq!((topic.as_str(), len, c), ("/image", capacity + 1, capacity))
        }
        other => panic!("expected TooLarge, got {other:?}"),
    }
    // Nothing was published by the refused call, and the sequence has no gap.
    assert_eq!(input.view().unwrap().unwrap().data.len(), capacity - 48);
    assert_eq!(out.set(&image(3, 8)).unwrap(), 2);
    // A message that cannot be encoded is refused the same way.
    let mut bad = image(4, 8);
    bad.encoding = "mo\0no".into();
    assert!(matches!(out.set(&bad), Err(Error::Message { .. })));
    assert_eq!(out.set(&image(5, 8)).unwrap(), 3);
    assert!(input.view().unwrap().unwrap().data.iter().all(|b| *b == 5));
}

#[test]
fn a_view_of_garbage_is_an_error() {
    use crom::testing::msg::sensor::Image;
    let t = TestDomain::new();
    let mut c = t.component("node");
    // Same type name and hash, but a writer that publishes nonsense.
    struct Garbage;
    impl Message for Garbage {
        const TYPE: &'static str = "sensor_msgs/msg/Image";
        fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
            out.extend_from_slice(&[0, 1, 0, 0, 0xff, 0xff]);
            Ok(())
        }
        fn decode(_: &[u8]) -> Result<Self, MessageError> {
            Ok(Garbage)
        }
    }
    let mut out = c.connect_out::<Garbage>("/image").unwrap();
    let mut input = c.connect_in::<Image>("/image").unwrap();
    out.set(&Garbage).unwrap();
    assert!(matches!(input.view(), Err(Error::Message { .. })));
    assert!(matches!(input.get(), Ok(None)), "the bad sample was taken; nothing valid was ever read");
}

fn recorded(t: &TestDomain) -> Vec<(Direction, String)> {
    let mut v: Vec<(Direction, String)> = scan(&t.domain().endpoints_dir())
        .unwrap()
        .into_iter()
        .map(|(_, r)| r.unwrap())
        .map(|r| (r.direction, r.topic))
        .collect();
    v.sort_by(|a, b| a.1.cmp(&b.1));
    v
}

#[test]
fn an_input_can_be_remapped_while_running() {
    let t = TestDomain::new();
    let mut c = t.component_in("/robot", "controller");
    let mut front =
        c.connect_out_with::<Text>("/scan_front", Options { max_readers: 1, ..Options::default() }).unwrap();
    let mut back = c.connect_out::<Text>("/scan_back").unwrap();
    front.set(&Text("front 1".into())).unwrap();
    back.set(&Text("back 1".into())).unwrap();

    let mut scan_in = c.connect_in::<Text>("/scan_front").unwrap();
    assert_eq!(scan_in.get().unwrap(), Some(&Text("front 1".into())));
    assert_eq!(scan_in.topic(), "/scan_front");

    scan_in.remap("/scan_back").unwrap();
    assert_eq!(scan_in.topic(), "/scan_back");
    assert!(scan_in.info().is_none(), "the old value is forgotten");
    assert_eq!(scan_in.get().unwrap(), Some(&Text("back 1".into())));
    assert_eq!(scan_in.info().unwrap().seq, 1);
    // Only the new topic feeds it from now on.
    front.set(&Text("front 2".into())).unwrap();
    assert!(!scan_in.updated().unwrap());
    back.set(&Text("back 2".into())).unwrap();
    assert_eq!(scan_in.get().unwrap(), Some(&Text("back 2".into())));

    // Its place in the old topic (which admits one reader) is free again.
    let other = c.connect_in::<Text>("/scan_front").unwrap();
    drop(other);
    // The daemon sees the subscription under its new name only.
    let subs: Vec<String> =
        recorded(&t).into_iter().filter(|(d, _)| *d == Direction::Subscription).map(|(_, t)| t).collect();
    assert_eq!(subs, ["/scan_back"]);

    // Names resolve like in connect; remapping to the current topic changes nothing.
    scan_in.remap("status").unwrap();
    assert_eq!(scan_in.topic(), "/robot/status");
    scan_in.remap("/scan_back").unwrap();
    scan_in.get().unwrap();
    let info = scan_in.info();
    scan_in.remap("/scan_back").unwrap();
    assert_eq!(scan_in.info(), info, "a no-op keeps the current value");
}

#[test]
fn remapping_to_a_topic_nobody_writes_yet() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut a = c.connect_out::<Text>("/a").unwrap();
    a.set(&Text("a".into())).unwrap();
    let mut input = c.connect_in::<Text>("/a").unwrap();
    assert!(input.get().unwrap().is_some());

    input.remap("/later").unwrap();
    assert_eq!(input.get().unwrap(), None);
    assert!(!input.has_writer());
    let mut later = c.connect_out::<Text>("/later").unwrap();
    later.set(&Text("here now".into())).unwrap();
    let got = eventually("the remapped input to attach", || input.get().unwrap().cloned());
    assert_eq!(got.0, "here now");
}

#[test]
fn a_refused_remap_changes_nothing() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut texts = c.connect_out::<Text>("/texts").unwrap();
    let _counters = c.connect_out::<Counter>("/counters").unwrap();
    texts.set(&Text("still here".into())).unwrap();
    let mut input = c.connect_in::<Text>("/texts").unwrap();
    assert!(input.get().unwrap().is_some());
    let before = recorded(&t);

    // Another type.
    assert!(matches!(input.remap("/counters"), Err(Error::TypeMismatch { .. })));
    // Not a name.
    for bad in ["", "a//b", "~x", "/"] {
        assert!(matches!(input.remap(bad), Err(Error::Name(_))), "{bad:?}");
    }
    assert_eq!(input.topic(), "/texts");
    assert_eq!(input.get().unwrap(), Some(&Text("still here".into())));
    assert_eq!(input.info().unwrap().seq, 1);
    assert_eq!(recorded(&t), before, "the records are untouched");
    texts.set(&Text("and still fed".into())).unwrap();
    assert_eq!(input.get().unwrap(), Some(&Text("and still fed".into())));
}

#[test]
fn remap_when_ready_never_leaves_the_input_empty() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut main = c.connect_out::<Text>("/main").unwrap();
    main.set(&Text("main".into())).unwrap();
    let mut input = c.connect_in::<Text>("/main").unwrap();
    assert!(input.get().unwrap().is_some());

    // The backup does not exist: after the timeout, nothing has changed.
    let start = Instant::now();
    assert!(!input.remap_when_ready("/backup", Duration::from_millis(80)).unwrap());
    assert!(start.elapsed() >= Duration::from_millis(80) && start.elapsed() < Duration::from_secs(2));
    assert_eq!(input.topic(), "/main");
    assert_eq!(input.get().unwrap(), Some(&Text("main".into())));

    // It exists but has published nothing: still no switch.
    let mut backup = c.connect_out::<Text>("/backup").unwrap();
    assert!(!input.remap_when_ready("/backup", Duration::from_millis(60)).unwrap());
    assert_eq!(input.topic(), "/main");

    // Data arrives while we wait: the switch happens then, with a value ready.
    let writer = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(60));
        backup.set(&Text("backup".into())).unwrap();
        backup
    });
    let start = Instant::now();
    assert!(input.remap_when_ready("/backup", TIMEOUT).unwrap());
    assert!(start.elapsed() < Duration::from_secs(3), "{:?}", start.elapsed());
    assert_eq!(input.topic(), "/backup");
    assert_eq!(input.get().unwrap(), Some(&Text("backup".into())));
    let _backup = writer.join().unwrap();
    // A type clash is still an error, not a timeout.
    let _counters = c.connect_out::<Counter>("/counters").unwrap();
    assert!(matches!(input.remap_when_ready("/counters", Duration::from_millis(10)), Err(Error::TypeMismatch { .. })));
    // Already there: immediate success.
    assert!(input.remap_when_ready("/backup", Duration::ZERO).unwrap());
}

#[test]
fn an_output_can_be_remapped_while_running() {
    let t = TestDomain::new();
    let mut c = t.component_in("/robot", "driver");
    let mut out = c.connect_out::<Text>("/cmd").unwrap();
    let mut old_reader = c.connect_in::<Text>("/cmd").unwrap();
    let mut new_reader = c.connect_in::<Text>("/cmd_safe").unwrap();
    out.set(&Text("one".into())).unwrap();
    assert_eq!(old_reader.get().unwrap(), Some(&Text("one".into())));

    out.remap("/cmd_safe").unwrap();
    assert_eq!(out.topic(), "/cmd_safe");
    assert_eq!(out.set(&Text("two".into())).unwrap(), 1, "a new topic starts its own sequence");
    let got = eventually("the reader of the new name", || new_reader.get().unwrap().cloned());
    assert_eq!(got.0, "two");
    // The old name keeps its last value and has no writer any more.
    assert_eq!(old_reader.get().unwrap(), Some(&Text("one".into())));
    eventually("the old topic to lose its writer", || (!old_reader.has_writer()).then_some(()));
    let pubs: Vec<String> =
        recorded(&t).into_iter().filter(|(d, _)| *d == Direction::Publisher).map(|(_, t)| t).collect();
    assert_eq!(pubs, ["/cmd_safe"]);

    // A bad name is refused, and the output keeps working.
    assert!(matches!(out.remap("bad name"), Err(Error::Name(_))));
    assert_eq!(out.topic(), "/cmd_safe");
    assert_eq!(out.set(&Text("three".into())).unwrap(), 2);
    // A name that already has a writer is joined: both write it from then on.
    let mut taken = c.connect_out::<Text>("/taken").unwrap();
    let mut taken_reader = c.connect_in::<Text>("/taken").unwrap();
    out.remap("/taken").unwrap();
    taken.set(&Text("theirs".into())).unwrap();
    assert_eq!(out.set(&Text("ours".into())).unwrap(), 1);
    let mut both = Vec::new();
    assert_eq!(taken_reader.drain(|v, _| both.push(v.0.clone())).unwrap(), 2);
    assert_eq!(both, ["theirs", "ours"]);
    // Relative names resolve against the component; the freed name can be reused.
    out.remap("status").unwrap();
    assert_eq!(out.topic(), "/robot/status");
    assert!(c.connect_out::<Text>("/cmd_safe").is_ok());
    out.remap("status").unwrap();
}

#[test]
fn dynamic_endpoints_can_be_remapped_too() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let text = |s: &str| Value::Struct(vec![Value::String(s.into())]);
    let mut out = c.connect_out_dyn("/a", "test_msgs/msg/Text", Options::default()).unwrap();
    let mut input = c.connect_in_dyn("/a", "test_msgs/msg/Text", Options::default()).unwrap();
    out.set(&text("on a")).unwrap();
    assert_eq!(input.get().unwrap(), Some(&text("on a")));
    out.remap("/b").unwrap();
    out.set(&text("on b")).unwrap();
    input.remap("/b").unwrap();
    assert_eq!(input.info(), None);
    assert_eq!(input.get().unwrap(), Some(&text("on b")));
    assert_eq!((out.topic(), input.topic()), ("/b", "/b"));
}

#[test]
fn stale_values_are_not_handed_out_as_fresh() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut input = c.connect_in::<Text>("/sensor").unwrap();
    assert_eq!(input.get_fresh(Duration::from_secs(1)).unwrap(), None, "nothing written yet");
    {
        let mut out = c.connect_out::<Text>("/sensor").unwrap();
        out.set(&Text("reading".into())).unwrap();
        // The reader was created first: give it a moment to find the writer.
        let got = eventually("the first value", || input.get_fresh(Duration::from_secs(5)).unwrap().cloned());
        assert_eq!(got, Text("reading".into()));
        // A limit of zero accepts nothing that already exists.
        assert_eq!(input.get_fresh(Duration::ZERO).unwrap(), None);
    }
    // The writer is gone. Its last value is still there for get(), but it ages.
    std::thread::sleep(Duration::from_millis(120));
    assert_eq!(input.get().unwrap(), Some(&Text("reading".into())));
    assert_eq!(input.get_fresh(Duration::from_millis(100)).unwrap(), None, "older than accepted");
    assert_eq!(input.get_fresh(Duration::from_secs(60)).unwrap(), Some(&Text("reading".into())));
    assert!(input.age().unwrap() >= Duration::from_millis(120));

    // A new value is fresh again.
    let mut out = c.connect_out::<Text>("/sensor").unwrap();
    // The limit is below the age of the old value, so only the new one can pass.
    let got = eventually("the new value", || {
        out.set(&Text("new reading".into())).unwrap();
        input.get_fresh(Duration::from_millis(100)).unwrap().cloned()
    });
    assert_eq!(got.0, "new reading");
}

#[test]
fn wait_times_out_without_data_and_returns_at_once_with_it() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut input = c.connect_in::<Text>("/waited").unwrap();

    // No writer at all.
    let start = Instant::now();
    assert!(!input.wait(Duration::from_millis(60)).unwrap());
    let elapsed = start.elapsed();
    assert!(elapsed >= Duration::from_millis(60) && elapsed < Duration::from_millis(400), "{elapsed:?}");
    assert!(!input.wait(Duration::ZERO).unwrap());

    // A writer with nothing written.
    let mut out = c.connect_out::<Text>("/waited").unwrap();
    let start = Instant::now();
    assert!(!input.wait(Duration::from_millis(60)).unwrap());
    assert!(start.elapsed() >= Duration::from_millis(60));

    // Data pending: immediate, and it stays true until taken.
    out.set(&Text("ready".into())).unwrap();
    let start = Instant::now();
    assert!(input.wait(TIMEOUT).unwrap());
    assert!(input.wait(TIMEOUT).unwrap());
    assert!(start.elapsed() < Duration::from_millis(500));
    assert_eq!(input.get().unwrap(), Some(&Text("ready".into())));
    assert!(!input.wait(Duration::from_millis(20)).unwrap(), "taken: waits for the next one");
}

#[test]
fn wait_is_woken_by_a_publication_from_another_thread() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut input = c.connect_in::<Counter>("/woken").unwrap();
    let mut out = c.connect_out::<Counter>("/woken").unwrap();
    assert_eq!(input.get().unwrap(), None);
    let writer = std::thread::spawn(move || {
        for value in 1..=50u64 {
            std::thread::sleep(Duration::from_millis(4));
            out.set(&Counter { value, x: 0.0 }).unwrap();
        }
        out
    });
    let mut last = 0;
    while last < 50 {
        assert!(input.wait(TIMEOUT).unwrap(), "stuck after {last}");
        let value = input.get().unwrap().expect("wait said there is data").value;
        assert!(value > last, "{value} after {last}");
        last = value;
    }
    let _out = writer.join().unwrap();
}

#[test]
fn wait_notices_a_writer_that_appears_while_waiting() {
    let t = TestDomain::new();
    let mut reader = t.component("reader");
    let mut input = reader.connect_in::<Text>("/appears").unwrap();
    let domain = t.domain();
    let writer = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(80));
        let mut c = Component::builder("writer").domain(domain).interfaces(interfaces()).build().unwrap();
        let mut out = c.connect_out::<Text>("/appears").unwrap();
        out.set(&Text("late writer".into())).unwrap();
        // Keep the topic alive until the reader has seen it.
        std::thread::sleep(Duration::from_millis(400));
    });
    let start = Instant::now();
    assert!(input.wait(TIMEOUT).unwrap());
    assert!(start.elapsed() < Duration::from_secs(2), "{:?}", start.elapsed());
    assert_eq!(input.get().unwrap(), Some(&Text("late writer".into())));
    writer.join().unwrap();
}

// Entry point of the helper process used by the tests below. Does nothing in a normal run.
#[test]
fn child_writer_entry() {
    let Ok(dir) = std::env::var("CROM_API_TEST_CHILD_DIR") else { return };
    let t = TestDomain::at(&dir);
    let mut c = t.component("child");
    let mut out = c.connect_out::<Counter>("/from_child").unwrap();
    // Children tell their values apart with an offset.
    let base: u64 = std::env::var("CROM_API_TEST_CHILD_BASE").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
    let mut value = 0u64;
    loop {
        value += 1;
        out.set(&Counter { value: base + value, x: 1.0 }).unwrap();
        std::thread::sleep(Duration::from_millis(2));
        // Bounded even if the parent forgets about us.
        if value > 30_000 {
            std::process::exit(3);
        }
    }
}

fn spawn_child_writer(t: &TestDomain) -> std::process::Child {
    spawn_child_writer_from(t, 0)
}

fn spawn_child_writer_from(t: &TestDomain, base: u64) -> std::process::Child {
    Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "child_writer_entry", "--nocapture", "--test-threads=1"])
        .env("CROM_API_TEST_CHILD_DIR", &t.dir)
        .env("CROM_API_TEST_CHILD_BASE", base.to_string())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .unwrap()
}

#[test]
fn reading_from_another_process_and_surviving_its_death() {
    let t = TestDomain::new();
    std::fs::create_dir_all(&t.dir).unwrap();
    let mut c = t.component("parent");
    let mut input = c.connect_in::<Counter>("/from_child").unwrap();
    let mut child = spawn_child_writer(&t);

    let first = eventually("data from the child process", || input.get().unwrap().map(|c| c.value));
    let later = eventually("newer data", || input.get().unwrap().map(|c| c.value).filter(|v| *v > first + 5));
    assert!(later > first);
    assert!(input.has_writer());
    // The child announced its endpoint with its own pid.
    let records: Vec<_> = scan(&t.domain().endpoints_dir()).unwrap().into_iter().map(|(_, r)| r.unwrap()).collect();
    assert!(records.iter().any(|r| r.direction == Direction::Publisher && r.pid == child.id()));

    child.kill().unwrap();
    child.wait().unwrap();
    eventually("the writer to be seen as dead", || (!input.has_writer()).then_some(()));
    let last = input.get().unwrap().copied().expect("the last value survives the writer");
    assert!(last.value >= later);

    // The topic of a dead writer can be taken over, and the reader follows.
    let mut out = c.connect_out::<Counter>("/from_child").unwrap();
    out.set(&Counter { value: 1_000_000, x: 9.0 }).unwrap();
    let got = eventually("the reader to follow the new writer", || {
        input.get().unwrap().copied().filter(|c| c.value == 1_000_000)
    });
    assert_eq!(got.x, 9.0);
}

#[test]
fn one_of_several_writer_processes_is_killed() {
    const SECOND: u64 = 1 << 40;
    let t = TestDomain::new();
    std::fs::create_dir_all(&t.dir).unwrap();
    let mut c = t.component("parent");
    let mut input = c.connect_in::<Counter>("/from_child").unwrap();
    let mut first = spawn_child_writer_from(&t, 0);
    let mut second = spawn_child_writer_from(&t, SECOND);

    // Both feed the topic, each with values that only grow.
    let mut last = [0u64; 2];
    let pump = |input: &mut crom::In<Counter>, last: &mut [u64; 2]| {
        input
            .drain(|c, _| {
                let who = usize::from(c.value >= SECOND);
                assert!(c.value > last[who], "{} after {}", c.value, last[who]);
                last[who] = c.value;
            })
            .unwrap();
    };
    eventually("data from both children", || {
        pump(&mut input, &mut last);
        (last[0] > 5 && last[1] > SECOND + 5).then_some(())
    });
    assert_eq!(input.writers(), 2);
    assert_eq!(slots(&t, "/from_child").len(), 2);

    first.kill().unwrap();
    first.wait().unwrap();
    eventually("the dead writer to stop counting", || (input.writers() == 1).then_some(()));
    // The survivor is still read, and the dead one says nothing more.
    let (dead_last, alive_then) = (last[0], last[1]);
    eventually("more data from the survivor", || {
        pump(&mut input, &mut last);
        (last[1] > alive_then + 20).then_some(())
    });
    assert!(last[0] >= dead_last && last[0] < dead_last + 3, "{} then {}", dead_last, last[0]);
    assert!(input.wait(TIMEOUT).unwrap(), "waiting still works with a dead writer in the topic");

    // What the dead one left is still there, until another writer arrives and sweeps it.
    assert_eq!(slots(&t, "/from_child").len(), 2);
    // A reader that arrives now only sees the survivor: nothing of the dead writer reaches it.
    let mut late = c.connect_in::<Counter>("/from_child").unwrap();
    assert_eq!(late.writers(), 1);
    for _ in 0..20 {
        late.wait(TIMEOUT).unwrap();
        late.drain(|c, _| assert!(c.value > SECOND, "a value of the dead writer: {}", c.value)).unwrap();
    }
    drop(late);
    let mut out = c.connect_out::<Counter>("/from_child").unwrap();
    let mine: Vec<String> = slots(&t, "/from_child");
    assert_eq!(mine.len(), 2, "the survivor and the new one: {mine:?}");
    assert!(mine.iter().all(|id| !id.starts_with(&format!("{}-", first.id()))));
    out.set(&Counter { value: 3, x: 0.0 }).unwrap();
    eventually("the new writer to count", || {
        input.updated().unwrap();
        (input.writers() == 2).then_some(())
    });

    second.kill().unwrap();
    second.wait().unwrap();
    eventually("only the local writer to remain", || (input.writers() == 1).then_some(()));
}

#[test]
fn what_a_dead_writer_of_another_type_left_is_not_a_clash() {
    let t = TestDomain::new();
    std::fs::create_dir_all(&t.dir).unwrap();
    let mut c = t.component("parent");
    let mut probe = c.connect_in::<Counter>("/from_child").unwrap();
    let mut child = spawn_child_writer(&t);
    eventually("data from the child process", || probe.get().unwrap().map(|c| c.value));
    // While it lives, reading its topic as another type is refused.
    assert!(matches!(c.connect_in::<Text>("/from_child"), Err(Error::TypeMismatch { .. })));
    child.kill().unwrap();
    child.wait().unwrap();
    eventually("the writer to be seen as dead", || (!probe.has_writer()).then_some(()));
    drop(probe);
    assert_eq!(slots(&t, "/from_child").len(), 1);
    // Its leftovers are removed instead of blocking the topic for ever.
    let mut input = c.connect_in::<Text>("/from_child").unwrap();
    assert!(slots(&t, "/from_child").is_empty());
    let mut out = c.connect_out::<Text>("/from_child").unwrap();
    out.set(&Text("reused".into())).unwrap();
    assert_eq!(input.get().unwrap(), Some(&Text("reused".into())));
}

#[test]
fn the_domain_is_private_to_the_user() {
    use std::os::unix::fs::PermissionsExt;
    let t = TestDomain::new();
    // The directory exists already and is open to everybody, as an older version left it.
    std::fs::create_dir_all(&t.dir).unwrap();
    std::fs::set_permissions(&t.dir, std::fs::Permissions::from_mode(0o777)).unwrap();
    let mut c = t.component("node");
    let mut out = c.connect_out::<Text>("/secret").unwrap();
    let mut input = c.connect_in::<Text>("/secret").unwrap();
    out.set(&Text("for my eyes only".into())).unwrap();
    assert!(input.get().unwrap().is_some());

    // Nothing in the domain can be opened by another user: directories 700, files 600. A
    // link to sealed memory (D-113) leads to /proc, where only this user goes; its memory is
    // 600 too.
    fn walk(dir: &std::path::Path, found: &mut Vec<(String, u32, bool)>) {
        for entry in std::fs::read_dir(dir).unwrap() {
            let entry = entry.unwrap();
            let mut meta = entry.metadata().unwrap();
            if meta.file_type().is_symlink() {
                let target = std::fs::read_link(entry.path()).unwrap();
                assert!(target.starts_with("/proc/"), "{}: {}", entry.path().display(), target.display());
                meta = std::fs::metadata(entry.path()).unwrap();
            }
            found.push((entry.path().display().to_string(), meta.permissions().mode() & 0o777, meta.is_dir()));
            if meta.is_dir() {
                walk(&entry.path(), found);
            }
        }
    }
    let mode = std::fs::metadata(&t.dir).unwrap().permissions().mode() & 0o777;
    assert_eq!(mode, 0o700, "the domain directory was closed");
    let mut found = Vec::new();
    walk(&t.dir, &mut found);
    assert!(found.len() >= 6, "{found:?}");
    for (path, mode, is_dir) in &found {
        assert_eq!(*mode, if *is_dir { 0o700 } else { 0o600 }, "{path}");
    }

    // A directory that belongs to somebody else is refused, and nothing is written into it.
    if crom_core::domain::own_uid() != 0 {
        let foreign = Component::builder("node")
            .domain(Domain::with_dir(7, "/dev/shm").unwrap())
            .interfaces(interfaces())
            .build();
        assert!(matches!(&foreign, Err(Error::Domain(crom_core::domain::DomainError::Insecure(_)))), "{foreign:?}");
        assert!(!std::path::Path::new("/dev/shm/endpoints").exists());
    }
    // So is a symbolic link where the directory should be.
    let link = PathBuf::from(format!("{}-link", t.dir.display()));
    let _ = std::fs::remove_file(&link);
    std::os::unix::fs::symlink(&t.dir, &link).unwrap();
    let linked =
        Component::builder("node").domain(Domain::with_dir(7, &link).unwrap()).interfaces(interfaces()).build();
    assert!(matches!(linked, Err(Error::Domain(_))), "{linked:?}");
    std::fs::remove_file(&link).unwrap();
}

#[test]
fn defaults() {
    let o = Options::default();
    assert_eq!((o.capacity, o.max_readers, o.depth, o.reliable, o.transient_local), (0, 64, 10, true, false));
    assert_eq!((o.wait_free_readers, o.fixed, o.history, o.local), (0, false, 0, false));
    assert_eq!(Options::with_capacity(1), Options { capacity: 1, ..o });
}

#[test]
fn errors_have_readable_text() {
    let texts = [
        Error::Name(crom_core::names::NameError("x".into())).to_string(),
        Error::Domain(crom_core::domain::DomainError::InvalidId("x".into())).to_string(),
        Error::Type(crom_idl::Error::NotFound("a/msg/B".into())).to_string(),
        Error::TypeMismatch { topic: "/t".into(), requested: "a/msg/B".into() }.to_string(),
        Error::TooLarge { topic: "/t".into(), len: 2, capacity: 1 }.to_string(),
        Error::Message { topic: "/t".into(), reason: "why".into() }.to_string(),
        Error::Shm(crom_shm::Error::NotFound).to_string(),
        Error::Io(std::io::Error::other("disk")).to_string(),
        MessageError("m".into()).to_string(),
    ];
    let mut unique = texts.to_vec();
    unique.sort();
    unique.dedup();
    assert_eq!(unique.len(), texts.len());
    assert!(texts.iter().all(|t| !t.is_empty()));
}

#[test]
fn the_command_line_moves_a_component_to_a_namespace() {
    let dir = std::path::PathBuf::from(format!("/dev/shm/crom-api-ns-test-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let make = |name: &str, args: &[&str]| {
        crom::Component::builder(name)
            .domain(crom::Domain::with_dir(5, &dir).unwrap())
            .interfaces(crom_idl::MemorySource::new())
            .arguments(args.iter().copied())
            .build()
    };
    let robot = make("planner", &["prog", "--ros-args", "-r", "__ns:=/robot1"]).unwrap();
    assert_eq!((robot.namespace(), robot.name()), ("/robot1", "planner"));
    assert_eq!(robot.resolve("plan").unwrap(), "/robot1/plan", "relative names go with it");
    assert_eq!(robot.resolve("/clock").unwrap(), "/clock", "absolute ones do not");
    let renamed = make("planner", &["prog", "--ros-args", "-r", "planner:__node:=astar"]).unwrap();
    assert_eq!((renamed.namespace(), renamed.name()), ("/", "astar"));
    // A namespace that is no name is refused, as one given in the code.
    assert!(make("planner", &["prog", "--ros-args", "-r", "__ns:=/bad name"]).is_err());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn the_command_line_remaps_topics_services_and_actions_as_ros_2_does() {
    let t = TestDomain::new();
    let make = |name: &str, args: &[&str]| {
        Component::builder(name).domain(t.domain()).interfaces(interfaces()).arguments(args.iter().copied()).build()
    };
    let rules = [
        "prog",
        "--ros-args",
        "-r",
        "chatter:=/talk",
        "-r",
        "/add:=sum",
        "-r",
        "planner:~/state:=/state",
        "-r",
        "other:chatter:=/never",
    ];
    let mut talker = make("planner", &rules).unwrap();
    assert_eq!(talker.resolve("chatter").unwrap(), "/talk");
    assert_eq!(talker.resolve("/chatter").unwrap(), "/talk");
    assert_eq!(talker.resolve("/add").unwrap(), "/sum");
    assert_eq!(talker.resolve("~/state").unwrap(), "/state");
    assert_eq!(talker.resolve("chatter2").unwrap(), "/chatter2");
    // Renamed, a rule for it by either name.
    let renamed =
        make("planner", &["prog", "--ros-args", "-r", "__node:=astar", "-r", "astar:a:=b", "-r", "planner:c:=d"])
            .unwrap();
    assert_eq!((renamed.resolve("a").unwrap().as_str(), renamed.resolve("c").unwrap().as_str()), ("/b", "/d"));

    // What flows goes by the new name: a reader of /talk hears it, and the records say so.
    let mut out = talker.connect_out::<Text>("chatter").unwrap();
    let mut listener = make("listener", &["prog"]).unwrap();
    let mut heard = listener.connect_in::<Text>("/talk").unwrap();
    out.set(&Text("hello".into())).unwrap();
    let start = Instant::now();
    while heard.get().unwrap().is_none() {
        assert!(start.elapsed() < Duration::from_secs(5), "/talk heard nothing");
        std::thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(heard.get().unwrap().unwrap().0, "hello");
    assert_eq!(out.topic(), "/talk");
    let topics: Vec<String> = scan(&t.domain().endpoints_dir())
        .unwrap()
        .into_iter()
        .filter_map(|(_, r)| r.ok())
        .filter(|r| r.node == "planner")
        .map(|r| r.topic)
        .collect();
    assert!(topics.contains(&"/talk".to_string()) && !topics.contains(&"/chatter".to_string()), "{topics:?}");

    // A rule that cannot be read: the component is not made, and it says why.
    for bad in ["chatter", "chatter:=", "-bad:=x"] {
        match make("planner", &["prog", "--ros-args", "-r", bad]) {
            Err(e @ Error::Remap { .. }) => {
                assert!(e.to_string().starts_with(&format!("remapping rule '{bad}'")), "{e}")
            }
            other => panic!("{bad}: {:?}", other.map(|_| ())),
        }
    }
    assert!(matches!(make("planner", &["prog", "--ros-args", "-r"]), Err(Error::Remap { .. })));
}

// Looks at the records of the domain only when its change counter moves, as `crom bag
// record -a` and `crom graph` do: what it saw after the last change.
struct Watcher {
    seen: std::sync::Arc<std::sync::Mutex<Vec<String>>>,
    looks: std::sync::Arc<AtomicU32>,
    stop: std::sync::Arc<std::sync::atomic::AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Watcher {
    fn start(t: &TestDomain) -> Self {
        let (dir, endpoints) = (t.domain().shm_dir().to_path_buf(), t.domain().endpoints_dir());
        let epoch = crom_shm::Epoch::open(&dir).unwrap();
        let seen = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let looks = std::sync::Arc::new(AtomicU32::new(0));
        let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let (s, l, st) = (seen.clone(), looks.clone(), stop.clone());
        let thread = std::thread::spawn(move || {
            let mut last = None;
            while !st.load(Ordering::SeqCst) {
                let now = epoch.value();
                if last != Some(now) {
                    last = Some(now);
                    let topics = scan(&endpoints).unwrap_or_default().into_iter();
                    *s.lock().unwrap() = topics.filter_map(|(_, r)| r.ok()).map(|r| r.topic).collect();
                    l.fetch_add(1, Ordering::SeqCst);
                } else {
                    std::hint::spin_loop();
                }
            }
        });
        Watcher { seen, looks, stop, thread: Some(thread) }
    }

    // What it saw once the counter has been still for a while.
    fn settled(&self) -> Vec<String> {
        let mut before = self.looks.load(Ordering::SeqCst);
        loop {
            std::thread::sleep(Duration::from_millis(50));
            let now = self.looks.load(Ordering::SeqCst);
            if now == before {
                return self.seen.lock().unwrap().clone();
            }
            before = now;
        }
    }
}

impl Drop for Watcher {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

#[test]
fn whoever_looks_when_the_domain_changes_finds_an_output_as_it_comes_and_goes() {
    let t = TestDomain::new();
    let mut c = t.component("comer");
    let watcher = Watcher::start(&t);
    // Many times, with and without history: the record was once announced before it was
    // written, and a watcher that looked in between missed it until it looked again.
    for n in 0..40 {
        let options = Options { history: if n % 2 == 0 { 0 } else { 8 }, ..Options::default() };
        let topic = format!("/come_{n}");
        let out = c.connect_out_dyn(&topic, "builtin_interfaces/msg/Time", options).unwrap();
        assert!(watcher.settled().contains(&topic), "{topic} not seen when it came");
        drop(out);
        assert!(!watcher.settled().contains(&topic), "{topic} still seen when it was gone");
    }
    // Moved to another name: the new one is there, the old one is not.
    let mut out = c.connect_out_dyn("/before", "builtin_interfaces/msg/Time", Options::default()).unwrap();
    for n in 0..20 {
        let (from, to) =
            (if n == 0 { "/before".to_string() } else { format!("/moved_{}", n - 1) }, format!("/moved_{n}"));
        out.remap(&to).unwrap();
        let seen = watcher.settled();
        assert!(seen.contains(&to) && !seen.contains(&from), "{from} -> {to}: {seen:?}");
    }
}

#[test]
fn a_domain_used_by_another_format_of_the_store_is_not_joined() {
    // D-114: one format per domain. A component of this format in use keeps the domain; a
    // program of another one (here: the format written by hand) is refused, with why.
    let t = TestDomain::new();
    let mut first = t.component("first");
    let _out = first.connect_out::<Text>("/x").unwrap();
    let file = crom::Domain::file_in(&t.dir, crom::Domain::format_mark);
    assert_eq!(std::fs::read_to_string(&file).unwrap().trim(), crom_shm::STORE_FORMAT.to_string());
    std::fs::write(&file, "999\n").unwrap();
    let refused = Component::builder("second").domain(t.domain()).interfaces(interfaces()).build().unwrap_err();
    assert!(
        matches!(refused, Error::Domain(crom_core::domain::DomainError::OtherFormat { found: 999, .. })),
        "{refused}"
    );
    assert!(refused.to_string().contains("a domain runs one version of CROM"), "{refused}");
    // Once nobody alive uses it, the next one takes it over.
    drop((_out, first));
    std::fs::write(&file, "999\n").unwrap();
    let _again = t.component("again");
    assert_eq!(std::fs::read_to_string(&file).unwrap().trim(), crom_shm::STORE_FORMAT.to_string());
}
