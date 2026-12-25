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

//! Outputs that keep their last messages: a reader that drains the topic misses none.

use crom::{Component, Domain, Error, Message, MessageError, Options};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};

const TEXT: &str = "test_msgs/msg/Text";

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-history-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        let mut source = MemorySource::new();
        source.insert(TEXT, "string data");
        let domain = Domain::with_dir(7, &self.dir).unwrap();
        Component::builder(name).domain(domain).interfaces(source).build().unwrap()
    }

    fn files(&self, suffix: &str) -> usize {
        std::fs::read_dir(&self.dir)
            .unwrap()
            .filter(|e| e.as_ref().unwrap().file_name().to_string_lossy().ends_with(suffix))
            .count()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

#[derive(Debug, Clone, PartialEq)]
struct Text(String);

impl Message for Text {
    const TYPE: &'static str = TEXT;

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

fn kept(history: u32) -> Options {
    Options { capacity: 256, history, ..Options::default() }
}

#[test]
fn a_drain_gets_every_message_of_a_writer_that_keeps_them() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut events = c.connect_out_with::<Text>("/events", kept(8)).unwrap();
    let mut input = c.connect_in::<Text>("/events").unwrap();
    assert_eq!((t.files(".hist"), t.files(".data")), (1, 1));
    let mut drained = Vec::new();
    assert_eq!(input.drain(|m, i| drained.push((m.0.clone(), i.seq))).unwrap(), 0);

    // Several between two looks: all of them, in order, each with its number.
    for n in 1..=5 {
        events.set(&Text(format!("event {n}"))).unwrap();
    }
    assert!(input.updated().unwrap());
    assert_eq!(input.drain(|m, i| drained.push((m.0.clone(), i.seq))).unwrap(), 5);
    assert_eq!(drained, (1..=5).map(|n| (format!("event {n}"), n)).collect::<Vec<_>>());
    // Taken: neither news nor delivered again; `get` holds the last one.
    assert!(!input.updated().unwrap());
    assert_eq!(input.drain(|_, _| panic!("delivered twice")).unwrap(), 0);
    assert_eq!(input.get().unwrap(), Some(&Text("event 5".into())));
    assert_eq!(input.info().unwrap().seq, 5);

    // More than it keeps between two looks: the newest ones, still in order. (It has
    // room for eight of the largest messages, and for more of them when they are small.)
    drained.clear();
    for n in 6..=40 {
        events.set(&Text(format!("event {n:<230}"))).unwrap();
    }
    let count = input.drain(|m, i| drained.push((m.0.trim_end().to_string(), i.seq))).unwrap();
    assert!((8..=10).contains(&count), "{count} of a history of 8");
    assert_eq!(drained.last().unwrap(), &("event 40".to_string(), 40));
    assert!(drained.windows(2).all(|w| w[1].1 == w[0].1 + 1), "{drained:?}");

    // `get` is still the latest value, for whoever only wants that.
    let mut state = c.connect_in::<Text>("/events").unwrap();
    assert_eq!(state.get().unwrap().unwrap().0.trim_end(), "event 40");
    // A reader that arrives late starts with the latest value, like on any topic...
    let mut late = c.connect_in::<Text>("/events").unwrap();
    let mut backlog = Vec::new();
    late.drain(|m, _| backlog.push(m.0.trim_end().to_string())).unwrap();
    assert_eq!(backlog, ["event 40"]);
    // ...unless it asks for the past too: then it finds what the writer still keeps.
    let wants_the_past = Options { transient_local: true, ..Options::default() };
    let mut latched = c.connect_in_with::<Text>("/events", wants_the_past).unwrap();
    backlog.clear();
    latched.drain(|m, _| backlog.push(m.0.trim_end().to_string())).unwrap();
    assert!(backlog.len() >= 8 && backlog.last().unwrap() == "event 40", "{}", backlog.len());
    assert_eq!(latched.drain(|_, _| panic!("delivered twice")).unwrap(), 0);

    // Reading the latest value is another reading: a drain still brings it, once.
    let mut mixed = c.connect_in::<Text>("/events").unwrap();
    assert_eq!(mixed.get().unwrap().unwrap().0.trim_end(), "event 40");
    let mut again = Vec::new();
    mixed.drain(|m, _| again.push(m.0.trim_end().to_string())).unwrap();
    assert_eq!(again, ["event 40"]);
    assert_eq!(mixed.drain(|_, _| panic!("handed out twice")).unwrap(), 0);
    events.set(&Text("event 41".into())).unwrap();
    events.set(&Text("event 42".into())).unwrap();
    let mut after = Vec::new();
    mixed.drain(|m, _| after.push(m.0.clone())).unwrap();
    assert_eq!(after, ["event 41", "event 42"]);

    // The bytes and the dynamic values come the same way.
    let mut bytes = c.connect_in_bytes("/events", TEXT, Options::default()).unwrap();
    let mut dynamic = c.connect_in_dyn("/events", TEXT, Options::default()).unwrap();
    let (mut raw, mut values) = (0, 0);
    for n in 43..=47 {
        events.set(&Text(format!("event {n}"))).unwrap();
    }
    bytes.drain(|b, _| raw += usize::from(!b.is_empty())).unwrap();
    dynamic.drain(|_, _| values += 1).unwrap();
    // What was written since they arrived.
    assert_eq!((raw, values), (5, 5));

    // The history goes away with its writer, and comes back on the topic it moves to.
    events.remap("/elsewhere").unwrap();
    assert_eq!((t.files(".hist"), t.files(".data")), (1, 1));
    let mut moved = c.connect_in::<Text>("/elsewhere").unwrap();
    events.set(&Text("a".into())).unwrap();
    events.set(&Text("b".into())).unwrap();
    assert_eq!(moved.drain(|_, _| {}).unwrap(), 2);
    drop(events);
    assert_eq!((t.files(".hist"), t.files(".data")), (0, 0));
}

#[test]
fn a_reader_that_missed_a_slot_between_two_looks_still_gets_what_it_held() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_with::<Text>("/moves", Options { history: 16, ..Options::with_capacity(16) }).unwrap();
    let (mut early, mut late) = (c.connect_in::<Text>("/moves").unwrap(), c.connect_in::<Text>("/moves").unwrap());
    let mut said = vec![Text("a".into())];
    out.set(&said[0]).unwrap();
    let mut got = Vec::new();
    early.drain(|m, i| got.push((m.clone(), i.seq, i.writer))).unwrap();
    // Two larger slots, one after the other, while neither reader looks: the middle one
    // lives between two of their looks.
    for big in ["x".repeat(48), "y".repeat(200)] {
        for m in [Text(big), Text("b".into())] {
            out.set(&m).unwrap();
            said.push(m);
        }
    }
    let numbered = |from: usize| said[from..].iter().cloned().zip(from as u64 + 1..).collect::<Vec<_>>();
    let mut rest = Vec::new();
    early.drain(|m, i| rest.push((m.clone(), i.seq, i.writer))).unwrap();
    got.extend(rest);
    let mut all = Vec::new();
    late.drain(|m, i| all.push((m.clone(), i.seq, i.writer))).unwrap();
    // Every message once, in order, from one writer: the same one, moved.
    for got in [&got, &all] {
        assert_eq!(got.iter().map(|(m, s, _)| (m.clone(), *s)).collect::<Vec<_>>(), numbered(0));
        assert!(got.iter().all(|(_, _, w)| *w == got[0].2), "{got:?}");
    }
    assert_eq!(early.drain(|_, _| panic!("delivered twice")).unwrap(), 0);
    assert_eq!(late.drain(|_, _| panic!("delivered twice")).unwrap(), 0);
    out.set(&Text("c".into())).unwrap();
    assert_eq!(late.drain(|m, i| assert_eq!((m.0.as_str(), i.seq), ("c", 6))).unwrap(), 1);
}

// Found by the stress bench (`soak`): a reader that takes the latest value of a writer that
// grew got nothing more. Both slots of the writer share one key (D-165), and the sample was
// looked for by that key alone, in the slot before (still kept: it was the one taken last).
#[test]
fn a_reader_that_takes_gets_the_values_of_a_writer_that_grew() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_with::<Text>("/grows", Options { history: 16, ..Options::with_capacity(16) }).unwrap();
    let mut input = c.connect_in_bytes("/grows", TEXT, Options::default()).unwrap();
    let mut typed = c.connect_in::<Text>("/grows").unwrap();
    let taken = |input: &mut crom::BytesIn| input.take().unwrap().map(|(b, i)| (b.len(), i.seq));
    out.set(&Text("a".into())).unwrap();
    let first = taken(&mut input).expect("the first value");
    assert_eq!(first.1, 1);
    assert_eq!(typed.get().unwrap().map(|m| m.0.clone()), Some("a".to_string()));
    for (n, m) in ["x".repeat(48), "b".into(), "y".repeat(200), "c".into()].into_iter().enumerate() {
        out.set(&Text(m.clone())).unwrap();
        // Each value of each slot it grows to, taken once, with its number.
        let seq = n as u64 + 2;
        assert_eq!(taken(&mut input).map(|(_, s)| s), Some(seq), "the value {seq}, after growing");
        assert_eq!(taken(&mut input), None, "taken once");
        assert_eq!(typed.get().unwrap().map(|m| m.0.clone()), Some(m));
    }
    // A reader that comes after it grew takes its latest value, then what it writes.
    let mut late = c.connect_in_bytes("/grows", TEXT, Options::default()).unwrap();
    assert_eq!(taken(&mut late).map(|(_, s)| s), Some(5));
    out.set(&Text("d".into())).unwrap();
    assert_eq!(taken(&mut late).map(|(_, s)| s), Some(6));
}

#[test]
fn writers_with_and_without_history_share_a_topic() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut keeper = c.connect_out_with::<Text>("/mixed", kept(16)).unwrap();
    let mut plain = c.connect_out_with::<Text>("/mixed", kept(0)).unwrap();
    let mut other = c.connect_out_with::<Text>("/mixed", kept(16)).unwrap();
    let mut input = c.connect_in::<Text>("/mixed").unwrap();
    assert_eq!(t.files(".hist"), 2);
    // Interleaved, a little apart so that their times tell them apart.
    let mut said = Vec::new();
    for n in 0..4 {
        for (who, out) in [("keeper", &mut keeper), ("plain", &mut plain), ("other", &mut other)] {
            out.set(&Text(format!("{who} {n}"))).unwrap();
            said.push(format!("{who} {n}"));
            std::thread::sleep(std::time::Duration::from_micros(200));
        }
    }
    let mut heard = Vec::new();
    let mut writers = std::collections::BTreeSet::new();
    input
        .drain(|m, info| {
            heard.push(m.0.clone());
            writers.insert(info.writer);
        })
        .unwrap();
    // Everything of the two that keep their messages; of the plain one, the last.
    let expected: Vec<String> = said.iter().filter(|s| !s.starts_with("plain") || *s == "plain 3").cloned().collect();
    assert_eq!(heard, expected);
    assert_eq!(writers.len(), 3);
    assert_eq!(input.get().unwrap(), Some(&Text("other 3".into())));

    // A message that does not fit a fixed output is refused, and its history does not get it.
    let mut strict = c.connect_out_with::<Text>("/mixed", Options { fixed: true, ..kept(16) }).unwrap();
    assert!(matches!(strict.set(&Text("x".repeat(300))), Err(Error::TooLarge { .. })));
    assert_eq!(input.drain(|_, _| panic!("a refused message was delivered")).unwrap(), 0);
    drop(strict);
    // An elastic one makes room for it, and it arrives with the rest.
    let big = "y".repeat(300);
    keeper.set(&Text(big.clone())).unwrap();
    let mut got = Vec::new();
    assert_eq!(input.drain(|m, _| got.push(m.0.clone())).unwrap(), 1);
    assert_eq!(got, [big]);
    // A bad message among good ones: the others are delivered, and it is reported.
    let mut raw = c.connect_out_bytes("/mixed", TEXT, kept(4)).unwrap();
    keeper.set(&Text("good 1".into())).unwrap();
    raw.set(&[0, 1, 0, 0, 0xff, 0xff, 0xff, 0x7f]).unwrap();
    keeper.set(&Text("good 2".into())).unwrap();
    let mut good = Vec::new();
    assert!(input.drain(|m, _| good.push(m.0.clone())).is_err());
    assert_eq!(good, ["good 1", "good 2"]);
    assert_eq!(input.drain(|_, _| panic!("a bad message was retried")).unwrap(), 0);
}
