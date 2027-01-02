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

//! A loss is never silent (D-171, rule 2): what a history reader counts as lost reaches a
//! drain (with the next message of its writer), the counters of the port, the place of the
//! reader in the slot (`crom ps`), and the status page of its cycles.

use crom::{Component, Domain, Message, MessageError, Options, Schedule};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Duration;

const TEXT: &str = "test_msgs/msg/Text";

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-losses-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(7, &self.dir).unwrap()
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        let mut source = MemorySource::new();
        source.insert(TEXT, "string data");
        Component::builder(name).domain(self.domain()).interfaces(source).build().unwrap()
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

fn text(n: u64) -> Text {
    Text(format!("m{n}"))
}

// A history of about four of its largest messages: small and fixed, so that it overflows.
fn small_history() -> Options {
    Options { history: 4, capacity: 32, fixed: true, ..Options::default() }
}

#[test]
fn a_drain_says_what_was_lost_with_the_next_message_of_its_writer_and_the_ports_count_it() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_with::<Text>("/events", small_history()).unwrap();
    let mut steady = c.connect_out_with::<Text>("/events", small_history()).unwrap();
    let mut typed = c.connect_in::<Text>("/events").unwrap();
    let mut bytes = c.connect_in_bytes("/events", TEXT, Options::default()).unwrap();
    let mut dynamic = c.connect_in_dyn("/events", TEXT, Options::default()).unwrap();
    out.set(&text(1)).unwrap();
    let mut first = Vec::new();
    typed.drain(|v, i| first.push((v.clone(), i.seq, i.lost))).unwrap();
    assert_eq!(first, [(text(1), 1, 0)], "nothing lost yet");
    bytes.drain(|_, _| {}).unwrap();
    dynamic.drain(|_, _| {}).unwrap();
    // Thirty more of one writer before anybody looks, two of the other.
    for n in 2..=31 {
        out.set(&text(n)).unwrap();
    }
    steady.set(&text(100)).unwrap();
    steady.set(&text(101)).unwrap();
    let mut got = Vec::new();
    typed.drain(|v, i| got.push((v.clone(), i.writer, i.seq, i.lost))).unwrap();
    let writer = got.iter().find(|g| g.0 == text(31)).map(|g| g.1).unwrap();
    let of_out: Vec<_> = got.iter().filter(|g| g.1 == writer).collect();
    let lost = of_out[0].3;
    assert!(lost > 0, "the history keeps about four: {got:?}");
    assert_eq!(of_out[0].2, 2 + lost, "lost just before the first it got: {got:?}");
    assert!(of_out[1..].iter().all(|g| g.3 == 0), "{got:?}");
    assert_eq!(of_out.len() as u64 + lost, 30, "every message delivered or counted");
    assert!(got.iter().filter(|g| g.1 != writer).all(|g| g.3 == 0), "the other writer lost nothing: {got:?}");
    assert_eq!(typed.lost(), lost);
    // Every reading of the topic counts what it lost itself.
    let mut said = 0;
    bytes.drain(|_, i| said += i.lost).unwrap();
    assert_eq!((said, bytes.lost()), (lost, lost));
    let mut said = 0;
    dynamic.drain(|_, i| said += i.lost).unwrap();
    assert_eq!((said, dynamic.lost()), (lost, lost));
    // The places of the three readers in the slot of that writer say it to the tools.
    let slots = crom::inspect::slots(&t.domain(), "/events");
    let seen: u64 = slots.iter().flat_map(|(_, s)| s.readers.iter().map(|r| r.lost)).sum();
    assert_eq!(seen, 3 * lost);
    // `crom ps` sums them by component.
    let ps = crom::system::answer(&t.domain(), "ps", None).unwrap();
    assert!(ps.contains(&format!("\"lost\": {}", 3 * lost)) || ps.contains(&format!("\"lost\":{}", 3 * lost)), "{ps}");
    // Read as they come, nothing more is lost.
    out.set(&text(32)).unwrap();
    let mut last = Vec::new();
    typed.drain(|_, i| last.push(i.lost)).unwrap();
    assert_eq!((last, typed.lost()), (vec![0], lost));
}

// A drain that comes between a writer's slot and its history takes the message as the latest
// value; overwritten in the history before the next drain, it is not counted lost (D-171).
// A raw writer of the slot and its history makes that moment.
#[test]
fn the_latest_value_a_drain_took_before_its_history_had_it_is_not_lost() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let hash = crom_idl::Registry::new({
        let mut s = MemorySource::new();
        s.insert(TEXT, "string data");
        s
    })
    .description(TEXT)
    .unwrap()
    .hash();
    let slot = crom_shm::slot_name("/raw", "99-0").unwrap();
    let mut w = crom_shm::Writer::create(&t.dir, &slot, &hash.0, crom_shm::WriterConfig::new(64, 4)).unwrap();
    let history = crom_shm::HistoryWriter::create(&crom_shm::history_path(&t.dir, &slot).unwrap(), 32, 4).unwrap();
    let encoded = |n: u64| {
        let mut out = Vec::new();
        text(n).encode(&mut out).unwrap();
        out
    };
    // Into the slot, and then into its history as an output does, unless held back: what it
    // pushes is returned.
    let mut publish = |n: u64, kept: bool| {
        let bytes = encoded(n);
        assert_eq!(w.set(&bytes, n as i64).unwrap(), n);
        let mono = w.written_at();
        let written = crom_shm::Written { mono, meta: w.header_check(n, mono), skipped: w.skipped() };
        let push = move |history: &crom_shm::HistoryWriter| {
            history.push_checked(&bytes, n, n as i64, crom::integrity::Check::NONE, written).unwrap();
        };
        if kept {
            push(&history);
        }
        push
    };
    let _ = publish(1, true);
    let mut input = c.connect_in_bytes("/raw", TEXT, Options::default()).unwrap();
    let mut got = Vec::new();
    input.drain(|_, i| got.push((i.seq, i.lost))).unwrap();
    assert_eq!(got, [(1, 0)]);
    // In the slot, not in its history yet: the drain takes it as the latest value.
    let later = publish(2, false);
    got.clear();
    input.drain(|_, i| got.push((i.seq, i.lost))).unwrap();
    assert_eq!(got, [(2, 0)]);
    // Then in its history, and overwritten there with what came after it.
    later(&history);
    for n in 3..=12 {
        let _ = publish(n, true);
    }
    got.clear();
    input.drain(|_, i| got.push((i.seq, i.lost))).unwrap();
    let (first, lost) = got[0];
    assert!(first > 3, "the history overwrote what came after it: {got:?}");
    assert_eq!(lost, first - 3, "lost just before, but for the one taken already: {got:?}");
    assert_eq!(got.last().map(|g| g.0), Some(12));
}

// Two drains in a row took the latest value before its history had it, and the history
// never showed the first one to the reader (overwritten as it was read: here, never pushed):
// neither is counted lost (D-171).
#[test]
fn two_latest_values_taken_before_their_history_had_them_are_not_lost() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let hash = crom_idl::Registry::new({
        let mut s = MemorySource::new();
        s.insert(TEXT, "string data");
        s
    })
    .description(TEXT)
    .unwrap()
    .hash();
    let slot = crom_shm::slot_name("/twice", "99-0").unwrap();
    let mut w = crom_shm::Writer::create(&t.dir, &slot, &hash.0, crom_shm::WriterConfig::new(64, 4)).unwrap();
    let history = crom_shm::HistoryWriter::create(&crom_shm::history_path(&t.dir, &slot).unwrap(), 32, 4).unwrap();
    // Into the slot, and into its history unless held back: what to push later is returned.
    let mut publish = |n: u64, kept: bool| {
        let mut bytes = Vec::new();
        text(n).encode(&mut bytes).unwrap();
        assert_eq!(w.set(&bytes, n as i64).unwrap(), n);
        let mono = w.written_at();
        let written = crom_shm::Written { mono, meta: w.header_check(n, mono), skipped: w.skipped() };
        let push = move |history: &crom_shm::HistoryWriter| {
            history.push_checked(&bytes, n, n as i64, crom::integrity::Check::NONE, written).unwrap();
        };
        if kept {
            push(&history);
        }
        push
    };
    let _ = publish(1, true);
    let mut input = c.connect_in_bytes("/twice", TEXT, Options::default()).unwrap();
    let mut got = Vec::new();
    input.drain(|_, i| got.push((i.seq, i.lost))).unwrap();
    for n in [2, 3] {
        let _ = publish(n, false);
        input.drain(|_, i| got.push((i.seq, i.lost))).unwrap();
    }
    assert_eq!(got, [(1, 0), (2, 0), (3, 0)]);
    // What its history shows next comes after both: nothing was lost.
    let _ = publish(4, true);
    got.clear();
    input.drain(|_, i| got.push((i.seq, i.lost))).unwrap();
    assert_eq!((got, input.lost()), (vec![(4, 0)], 0));
    // And what it really lost after them is counted whole.
    let _ = publish(5, false);
    let _ = publish(6, false);
    let _ = publish(7, true);
    let mut got = Vec::new();
    input.drain(|_, i| got.push((i.seq, i.lost))).unwrap();
    assert_eq!((got, input.lost()), (vec![(7, 2)], 2));
    // Two taken early again, and the history gets to the first only: it is not handed out
    // again, and the second, still to come there, is not counted lost when it is overwritten.
    let eighth = publish(8, false);
    input.drain(|_, _| {}).unwrap();
    let _ = publish(9, false);
    input.drain(|_, _| {}).unwrap();
    eighth(&history);
    let mut got = Vec::new();
    input.drain(|_, i| got.push((i.seq, i.lost))).unwrap();
    assert_eq!(got, [], "what was handed out is not handed out again");
    let _ = publish(10, true);
    input.drain(|_, i| got.push((i.seq, i.lost))).unwrap();
    assert_eq!((got, input.lost()), (vec![(10, 0)], 2));
}

#[test]
fn what_a_drain_could_not_say_with_a_refused_message_it_says_with_the_next_one() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_bytes("/e", TEXT, small_history()).unwrap();
    let mut input = c.connect_in::<Text>("/e").unwrap();
    let mut good = vec![];
    text(0).encode(&mut good).unwrap();
    out.set(&good).unwrap();
    input.drain(|_, _| {}).unwrap();
    // Thirty that cannot be decoded, the history keeps the last few, then a good one.
    for _ in 0..30 {
        out.set(&[0, 1, 0, 0]).unwrap();
    }
    out.set(&good).unwrap();
    let mut got = vec![];
    assert!(input.drain(|_, i| got.push((i.seq, i.lost))).is_err(), "the bad ones are said");
    let lost = input.lost();
    assert!(lost > 0);
    assert_eq!(got, [(32, lost)], "the good one says the loss the bad one could not");
    assert_eq!(lost + input.refused() + 1, 31);
}

#[test]
fn the_status_page_of_a_cycle_says_what_its_inputs_lost() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_with::<Text>("/events", small_history()).unwrap();
    let mut input = c.connect_in::<Text>("/events").unwrap();
    out.set(&text(1)).unwrap();
    input.drain(|_, _| {}).unwrap();
    for n in 2..=40 {
        out.set(&text(n)).unwrap();
    }
    let domain = t.domain();
    let mut pages = Vec::new();
    let schedule = Schedule::every(Duration::from_millis(5)).handle_signals(false).max_cycles(4);
    c.run(schedule, &mut input, |cycle, input| {
        input.drain(|_, _| {})?;
        if cycle.number() >= 3 {
            pages.push(crom::system::answer(&domain, "ps", None).map_err(crom::Error::Argument)?);
        }
        Ok(())
    })
    .unwrap();
    let lost = input.lost();
    assert!(lost > 0);
    let cycle_says = format!("\"lost\": {lost}");
    assert!(pages.iter().any(|p| p.contains(&cycle_says) || p.contains(&cycle_says.replace(' ', ""))), "{pages:?}");
}
