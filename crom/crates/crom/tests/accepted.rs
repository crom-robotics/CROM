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

//! A value is accepted whole, or not at all (D-166): the probes of the audit of 2026-12-24
//! (I01, MEM-07, I06, I07, I09, I18, TIME-01), as assertions.

use crom::remote;
use crom::{ClockDriver, ClockSource, Component, Domain, Error, Message, MessageError, Options, Schedule, Time};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

const TEXT: &str = "test_msgs/msg/Text";
const MS: Duration = Duration::from_millis(1);
// Only a CDR header: no string after it.
const BAD: &[u8] = &[0, 1, 0, 0];

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-accepted-test-{}-{}",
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

impl crom::Viewable for Text {
    type View<'a> = &'a [u8];

    fn view(bytes: &[u8]) -> Result<&[u8], MessageError> {
        Text::decode(bytes).map(|_| &bytes[8..])
    }
}

fn text(s: &str) -> Text {
    Text(s.to_string())
}

fn enc(s: &str) -> Vec<u8> {
    let mut b = vec![];
    text(s).encode(&mut b).unwrap();
    b
}

fn every(ms: u64) -> Schedule {
    Schedule::every(Duration::from_millis(ms)).handle_signals(false)
}

fn expiring(ms: u64) -> Options {
    Options::default().valid_for(Duration::from_millis(ms))
}

#[test]
fn a_stale_value_never_comes_back_after_a_sample_that_cannot_be_decoded() {
    // I01: A valid, A expired, then B that cannot be decoded: A stays expired.
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_bytes("/cmd", TEXT, expiring(100)).unwrap();
    let mut typed = c.connect_in::<Text>("/cmd").unwrap();
    let mut dynamic = c.connect_in_dyn("/cmd", TEXT, Options::default()).unwrap();
    out.set(&enc("A")).unwrap();
    assert_eq!(typed.get().unwrap(), Some(&text("A")));
    assert!(dynamic.get().unwrap().is_some());
    let a = typed.info();
    std::thread::sleep(160 * MS);
    assert_eq!(typed.get().unwrap(), None);
    assert!(dynamic.get().unwrap().is_none());
    out.set(BAD).unwrap();
    assert!(matches!(typed.get(), Err(Error::Message { .. })));
    assert!(matches!(dynamic.get(), Err(Error::Message { .. })));
    // Read again with nothing new: still none, with A's information; the refusal counted.
    assert_eq!(typed.get().unwrap(), None);
    assert!(dynamic.get().unwrap().is_none());
    assert_eq!((typed.info(), typed.refused(), dynamic.refused()), (a, 1, 1));
}

#[test]
fn a_value_keeps_its_own_expiry_when_another_writer_sends_what_cannot_be_decoded() {
    // I01 b: B comes from a second writer that declares no validity.
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut other = t.component("other");
    let mut out = c.connect_out_bytes("/cmd", TEXT, expiring(100)).unwrap();
    let mut out2 = other.connect_out_bytes("/cmd", TEXT, Options::default()).unwrap();
    let mut input = c.connect_in::<Text>("/cmd").unwrap();
    out.set(&enc("A")).unwrap();
    assert_eq!(input.get().unwrap(), Some(&text("A")));
    out2.set(BAD).unwrap();
    assert!(input.get().is_err());
    assert_eq!(input.get().unwrap(), Some(&text("A")), "not expired yet: kept");
    std::thread::sleep(160 * MS);
    assert_eq!(input.get().unwrap(), None, "A expires when its own writer said");
}

#[test]
fn ten_bad_samples_then_a_good_one_is_accepted_with_its_own_number_and_age() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_bytes("/s", TEXT, Options::default()).unwrap();
    let mut input = c.connect_in::<Text>("/s").unwrap();
    out.set(&enc("first")).unwrap();
    assert_eq!(input.get().unwrap(), Some(&text("first")));
    for _ in 0..10 {
        out.set(BAD).unwrap();
        assert!(input.get().is_err());
        assert_eq!(input.info().unwrap().seq, 1, "the value it had, with its information");
    }
    let seq = out.set(&enc("good")).unwrap();
    assert_eq!(seq, 12);
    assert_eq!(input.get().unwrap(), Some(&text("good")));
    assert_eq!(input.info().unwrap().seq, 12);
    assert!(input.age().unwrap() < Duration::from_secs(1));
    assert_eq!(input.refused(), 10);
}

#[test]
fn a_cycle_is_judged_on_what_it_accepted_not_on_a_sample_it_refused() {
    // I01 c: A is stale, B cannot be decoded: the cycle with a freshness contract is held.
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_bytes("/s", TEXT, Options::default()).unwrap();
    let mut input = c.connect_in::<Text>("/s").unwrap();
    input.set_max_age(Some(50 * MS));
    out.set(&enc("A")).unwrap();
    assert!(input.get().unwrap().is_some());
    std::thread::sleep(120 * MS);
    out.set(BAD).unwrap();
    let report = c.run(every(1).max_cycles(2), &mut input, |_, _| Ok(())).unwrap();
    assert_eq!((report.steps, report.held), (0, 2));
    assert_eq!(input.refused(), 1);
    // A new good sample: the step runs and reads it.
    out.set(&enc("C")).unwrap();
    let mut read = vec![];
    c.run(every(1).max_cycles(1), &mut input, |_, i| {
        read.push(i.get()?.cloned());
        Ok(())
    })
    .unwrap();
    assert_eq!(read, [Some(text("C"))]);
}

#[test]
fn a_bytes_input_with_a_freshness_contract_has_its_samples_checked_by_the_core() {
    // What a binding decodes in its step: with max_age, the core checks the sample against
    // the type before the cycle accepts it, as a typed input decodes it; a malformed sample
    // does not make the cycle run. Without max_age, the bytes are the value, as before.
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_bytes("/b", TEXT, Options::default()).unwrap();
    let mut input = c.connect_in_bytes("/b", TEXT, Options::default()).unwrap();
    input.set_max_age(Some(50 * MS));
    out.set(&enc("A")).unwrap();
    let mut taken = vec![];
    let report = c
        .run(every(1).max_cycles(1), &mut input, |_, i| {
            taken.push(i.take()?.map(|(b, _)| b.to_vec()));
            Ok(())
        })
        .unwrap();
    assert_eq!((report.steps, taken), (1, vec![Some(enc("A"))]));
    std::thread::sleep(120 * MS);
    out.set(BAD).unwrap();
    let report = c.run(every(1).max_cycles(2), &mut input, |_, _| Ok(())).unwrap();
    assert_eq!((report.steps, report.held), (0, 2), "A is stale and the malformed sample is not a value");
    assert_eq!((input.refused(), input.info().unwrap().seq), (1, 1));
    // A good one overtaken by a malformed one: the newest is what a cycle takes, refused.
    out.set(&enc("C")).unwrap();
    out.set(BAD).unwrap();
    let report = c.run(every(1).max_cycles(1), &mut input, |_, _| Ok(())).unwrap();
    assert_eq!((report.steps, report.held, input.refused()), (0, 1, 2));
    out.set(&enc("D")).unwrap();
    let mut read = vec![];
    c.run(every(1).max_cycles(1), &mut input, |_, i| {
        read.push(i.take()?.map(|(b, _)| b.to_vec()));
        Ok(())
    })
    .unwrap();
    assert_eq!(read, [Some(enc("D"))]);
    // Without a contract nothing is looked at: the step gets the bytes, and may refuse them.
    input.set_max_age(None);
    out.set(BAD).unwrap();
    let mut raw = vec![];
    c.run(every(1).max_cycles(1), &mut input, |_, i| {
        raw.push(i.take()?.map(|(b, _)| b.to_vec()));
        Ok(())
    })
    .unwrap();
    assert_eq!((raw, input.refused()), (vec![Some(BAD.to_vec())], 2));
}

#[test]
fn a_sample_with_a_good_check_that_cannot_be_decoded_is_refused_too() {
    // I01 d, MEM-07: integrity on, the check matches, the bytes are not a message.
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_bytes("/ci", TEXT, expiring(100).integrity()).unwrap();
    let mut input = c.connect_in_with::<Text>("/ci", Options::default().integrity()).unwrap();
    out.set(&enc("A")).unwrap();
    assert_eq!(input.get().unwrap(), Some(&text("A")));
    std::thread::sleep(160 * MS);
    out.set(BAD).unwrap();
    assert!(input.get().is_err());
    assert_eq!(input.get().unwrap(), None);
    assert_eq!(input.refused(), 1);
}

#[test]
fn take_drain_and_remap_leave_get_with_what_was_accepted() {
    // I18 in the core: what drain accepted is what get gives; a remap forgets it.
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out::<Text>("/cmd").unwrap();
    let mut input = c.connect_in::<Text>("/cmd").unwrap();
    let mut bytes = c.connect_in_bytes("/cmd", TEXT, Options::default()).unwrap();
    out.set(&text("A")).unwrap();
    assert_eq!(input.get().unwrap(), Some(&text("A")));
    out.set(&text("B")).unwrap();
    assert_eq!(bytes.take().unwrap().map(|(b, i)| (b.to_vec(), i.seq)), Some((enc("B"), 2)));
    assert_eq!(bytes.info().unwrap().seq, 2);
    let seq = out.set(&text("C")).unwrap();
    let mut drained = vec![];
    // Without a history, the latest of its writer.
    assert_eq!(input.drain(|v, i| drained.push((v.clone(), i.seq))).unwrap(), 1);
    assert_eq!(drained, [(text("C"), seq)]);
    assert_eq!(input.get().unwrap(), Some(&text("C")));
    assert_eq!(input.info().unwrap().seq, 3);
    bytes.drain(|_, _| {}).unwrap();
    assert_eq!(bytes.info().unwrap().seq, 3);
    let generation = bytes.generation();
    input.remap("/empty").unwrap();
    bytes.remap("/empty").unwrap();
    assert_eq!(input.get().unwrap(), None);
    assert_eq!(input.info(), None);
    assert_eq!((bytes.info(), bytes.age()), (None, None));
    assert_ne!(bytes.generation(), generation);
}

#[test]
fn what_get_refused_is_not_offered_again_by_a_drain_of_the_history() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_bytes("/h", TEXT, Options { history: 8, ..Options::default() }).unwrap();
    let mut input = c.connect_in::<Text>("/h").unwrap();
    out.set(&enc("one")).unwrap();
    out.set(BAD).unwrap();
    assert!(input.get().is_err());
    out.set(&enc("three")).unwrap();
    let mut drained = vec![];
    input.drain(|v, i| drained.push((v.0.clone(), i.seq))).unwrap();
    assert_eq!(drained, [("one".to_string(), 1), ("three".to_string(), 3)]);
    assert_eq!(input.refused(), 1);
}

#[test]
fn a_bytes_input_refused_in_a_step_has_no_value_for_the_rest_of_it() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_bytes("/s", TEXT, Options::default()).unwrap();
    let mut input = c.connect_in_bytes("/s", TEXT, Options::default()).unwrap();
    out.set(&enc("A")).unwrap();
    assert!(input.take().unwrap().is_some());
    out.set(BAD).unwrap();
    let mut seen = vec![];
    c.run(every(1).max_cycles(1), &mut input, |_, i| {
        assert!(i.take()?.is_some());
        assert!(i.fresh(Duration::from_secs(10)));
        i.reject()?;
        seen.push((i.latest()?.is_some(), i.fresh(Duration::from_secs(10)), i.expired()));
        Ok(())
    })
    .unwrap();
    assert_eq!(seen, [(false, false, true)]);
    assert_eq!((input.info().unwrap().seq, input.refused()), (1, 1));
}

#[test]
fn a_drain_refuses_what_cannot_be_decoded_and_keeps_the_last_good_one() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_bytes("/h", TEXT, Options { history: 8, ..Options::default() }).unwrap();
    let mut input = c.connect_in::<Text>("/h").unwrap();
    out.set(&enc("one")).unwrap();
    out.set(BAD).unwrap();
    let mut drained = vec![];
    let result = input.drain(|v, i| drained.push((v.clone(), i.seq)));
    assert!(matches!(result, Err(Error::Message { .. })), "{result:?}");
    assert_eq!(drained, [(text("one"), 1)]);
    assert_eq!(input.get().unwrap(), Some(&text("one")));
    assert_eq!(input.info().unwrap().seq, 1);
    // A bytes input that decodes: the same, by its decoder.
    let mut bytes = c.connect_in_bytes("/h", TEXT, Options { transient_local: true, ..Options::default() }).unwrap();
    let mut seen = vec![];
    let accepted = bytes.drain_decoding(|b, i| {
        seen.push(i.seq);
        Text::decode(b).map(drop)
    });
    assert!(matches!(&accepted, Err(Error::Message { topic, .. }) if topic == "/h"), "{accepted:?}");
    assert_eq!(bytes.info().unwrap().seq, 1);
    assert!(bytes.refused() >= 1);
}

#[test]
fn a_bytes_input_puts_back_what_it_had_when_its_decoder_refuses() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_bytes("/b", TEXT, expiring(100)).unwrap();
    let mut input = c.connect_in_bytes("/b", TEXT, Options::default()).unwrap();
    assert!(input.reject().is_err(), "nothing handed out");
    out.set(&enc("A")).unwrap();
    assert!(input.take().unwrap().is_some());
    let a = input.info();
    std::thread::sleep(160 * MS);
    assert!(input.expired());
    out.set(BAD).unwrap();
    assert!(input.take().unwrap().is_some(), "handed out: the bytes are the value");
    input.reject().unwrap();
    assert!(input.reject().is_err(), "once");
    assert_eq!((input.info(), input.expired(), input.refused()), (a, true, 1));
    // The refused one is not offered again, not even as the newest.
    assert!(input.take().unwrap().is_none());
    assert!(input.latest().unwrap().is_none());
    assert_eq!(input.drain(|_, _| panic!("refused before")).unwrap(), 0, "nor by a drain");
}

#[test]
fn a_view_that_cannot_be_read_is_refused_and_not_offered_again() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_bytes("/v", TEXT, Options::default()).unwrap();
    let mut other = t.component("other");
    let mut out2 = other.connect_out_bytes("/v", TEXT, Options::default()).unwrap();
    let mut input = c.connect_in::<Text>("/v").unwrap();
    let mut expiring_out = c.connect_out_bytes("/ve", TEXT, expiring(50)).unwrap();
    let mut expiring_in = c.connect_in::<Text>("/ve").unwrap();
    expiring_out.set(&enc("E")).unwrap();
    assert!(expiring_in.view().unwrap().is_some());
    std::thread::sleep(80 * MS);
    assert_eq!(expiring_in.view().unwrap(), None, "past its validity, no view");
    out.set(&enc("A")).unwrap();
    assert_eq!(input.view().unwrap(), Some(&b"A\0"[..]));
    out2.set(BAD).unwrap();
    assert!(input.view().is_err());
    // A is still pinned by its own writer's slot: the view gives it again.
    assert_eq!(input.view().unwrap(), Some(&b"A\0"[..]));
    assert_eq!((input.info().unwrap().seq, input.refused()), (1, 1));
}

#[test]
fn a_remap_from_outside_forgets_what_the_old_topic_gave() {
    // I18: `crom remap` while the program reads; get gives nothing, and info neither.
    let t = TestDomain::new();
    let mut talker = t.component("talker");
    let mut out = talker.connect_out::<Text>("/chatter").unwrap();
    out.set(&text("A")).unwrap();
    let mut listener = t.component("listener");
    let input = Arc::new(Mutex::new(listener.connect_in::<Text>("/chatter").unwrap()));
    assert_eq!(input.lock().unwrap().get().unwrap(), Some(&text("A")));
    let reader = input.clone();
    let stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let s = stop.clone();
    let busy = std::thread::spawn(move || {
        while !s.load(Ordering::SeqCst) {
            let _ = reader.lock().unwrap().get();
            std::thread::sleep(MS);
        }
    });
    remote::remap(&t.domain(), "/listener", &[("/chatter", "/empty")], None, Duration::from_secs(5)).unwrap();
    stop.store(true, Ordering::SeqCst);
    busy.join().unwrap();
    let mut input = input.lock().unwrap();
    assert_eq!(input.topic(), "/empty");
    assert_eq!(input.get().unwrap(), None);
    assert_eq!((input.info(), input.age()), (None, None));
}

fn fault(domain: &Domain, target: &str, kind: crom::faults::Kind) {
    let now = crom_shm::monotonic_now_ns();
    let f = crom::faults::Fault { target: target.into(), kind, seed: 0, declared_ns: now, until_ns: 0 };
    crom::faults::declare(domain, &[f]).unwrap();
}

#[test]
fn a_stamp_from_the_future_has_no_age_and_is_never_fresh() {
    // TIME-01: a stamp 10 s ahead is invalid time, not age zero.
    std::env::set_var(crom::faults::VARIABLE, "1");
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_bytes("/f", TEXT, Options::default()).unwrap();
    let mut input = c.connect_in::<Text>("/f").unwrap();
    let mut bytes = c.connect_in_bytes("/f", TEXT, Options::default()).unwrap();
    fault(&t.domain(), "/f", crom::faults::Kind::Stamp(10_000_000_000));
    out.set(&enc("future")).unwrap();
    assert_eq!(input.get_fresh(Duration::from_secs(1)).unwrap(), None);
    assert_eq!(input.get().unwrap(), Some(&text("future")), "kept, as a value");
    assert_eq!((input.age(), input.invalid_times()), (None, 1));
    assert!(bytes.take().unwrap().is_some());
    assert!(!bytes.fresh(Duration::from_secs(1)));
    input.set_max_age(Some(Duration::from_secs(1)));
    let report = c.run(every(1).max_cycles(3), &mut input, |_, _| Ok(())).unwrap();
    assert_eq!((report.steps, report.held), (0, 3), "held: invalid time");
}

#[test]
fn a_clock_that_starts_again_makes_every_input_forget_its_freshness() {
    // TIME-01 b: values are kept and stale until a sample of the new epoch arrives.
    let t = TestDomain::new();
    let mut c = t.component("node");
    let clock = ClockDriver::claim(&t.domain(), ClockSource::Simulation, Time::from_nanoseconds(10_000_000_000), 0.0)
        .unwrap()
        .unwrap();
    let mut out = c.connect_out::<Text>("/g").unwrap();
    let mut input = c.connect_in::<Text>("/g").unwrap();
    out.set(&text("before")).unwrap();
    assert!(input.get_fresh(Duration::from_secs(100)).unwrap().is_some());
    // Forward: the age would be 1 s, but it is of the time before.
    clock.reset(Time::from_nanoseconds(11_000_000_000), 0.0);
    assert_eq!(input.get_fresh(Duration::from_secs(100)).unwrap(), None);
    assert_eq!(input.get().unwrap(), Some(&text("before")));
    assert_eq!(input.age(), None);
    input.set_max_age(Some(Duration::from_secs(100)));
    let report = c.run(every(1).max_cycles(1), &mut input, |_, _| Ok(())).unwrap();
    assert_eq!(report.held, 1);
    // Back: the stamp is now ahead of the clock.
    clock.reset(Time::from_nanoseconds(5_000_000_000), 0.0);
    assert_eq!(input.get_fresh(Duration::from_secs(100)).unwrap(), None);
    // A sample of the new time: fresh again.
    out.set(&text("after")).unwrap();
    assert_eq!(input.get_fresh(Duration::from_secs(100)).unwrap(), Some(&text("after")));
}

#[test]
fn a_drain_keeps_the_order_of_a_writer_when_the_clock_goes_back() {
    // I06: a history of four; the clock goes back between two messages of one writer.
    let t = TestDomain::new();
    let mut c = t.component("node");
    let clock = ClockDriver::claim(&t.domain(), ClockSource::Simulation, Time::from_nanoseconds(10_000_000), 0.0)
        .unwrap()
        .unwrap();
    let mut h = c.connect_out_with::<Text>("/hist", Options { history: 4, ..Options::default() }).unwrap();
    let mut other = t.component("other");
    let mut h2 = other.connect_out_with::<Text>("/hist", Options { history: 4, ..Options::default() }).unwrap();
    let mut r = c.connect_in::<Text>("/hist").unwrap();
    h.set(&text("first")).unwrap();
    clock.reset(Time::from_nanoseconds(5_000_000), 0.0);
    h2.set(&text("between")).unwrap();
    h.set(&text("second")).unwrap();
    let mut got = vec![];
    r.drain(|v, i| got.push((v.0.clone(), i.seq))).unwrap();
    assert_eq!(got, [("first".into(), 1), ("between".into(), 1), ("second".into(), 2)], "by when they wrote");
    assert_eq!(r.get().unwrap(), Some(&text("second")));
}

#[test]
fn a_drain_does_not_hand_out_what_already_expired() {
    // I07: a reader that comes after the validity, with and without a history.
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_bytes("/e", TEXT, expiring(100)).unwrap();
    out.set(&enc("A")).unwrap();
    let mut hist = c.connect_out_bytes("/eh", TEXT, Options { history: 4, ..expiring(100) }).unwrap();
    let mut keeps = c.connect_in::<Text>("/eh").unwrap();
    hist.set(&enc("h1")).unwrap();
    hist.set(&enc("h2")).unwrap();
    std::thread::sleep(160 * MS);
    let mut late = c.connect_in_bytes("/e", TEXT, Options::default()).unwrap();
    assert_eq!(late.drain(|_, _| panic!("expired")).unwrap(), 0);
    assert_eq!(keeps.drain(|_, _| panic!("expired")).unwrap(), 0);
    // A fresh one still comes.
    hist.set(&enc("h3")).unwrap();
    let mut got = vec![];
    keeps.drain(|v, _| got.push(v.0.clone())).unwrap();
    assert_eq!(got, ["h3"]);
}

#[test]
fn a_damaged_table_of_the_domain_is_an_error_where_a_port_needs_it() {
    // I09: damaged is not "nothing declared", and a failed read is not kept.
    use crom::DomainTable;
    let t = TestDomain::new();
    let d = t.domain();
    std::fs::create_dir_all(&t.dir).unwrap();
    let mut c = t.component("node");
    std::fs::write(d.valid_for_table(), "incomplete").unwrap();
    let e = c.connect_out::<Text>("/cmd").unwrap_err().to_string();
    assert!(e.contains(".valid_for"), "{e}");
    let table = crom::validity::ValidFor([("/cmd".into(), Duration::from_millis(100))].into());
    std::fs::write(d.valid_for_table(), table.encode()).unwrap();
    let mut out = c.connect_out::<Text>("/cmd").unwrap();
    let mut input = c.connect_in::<Text>("/cmd").unwrap();
    out.set(&text("cmd")).unwrap();
    std::thread::sleep(160 * MS);
    assert_eq!(input.get().unwrap(), None, "the table that reads now holds");
    // The table of integrity, damaged before any port read it.
    let t = TestDomain::new();
    std::fs::create_dir_all(&t.dir).unwrap();
    std::fs::write(t.domain().integrity_table(), "crom-integrity\t1\nnot a topic\n").unwrap();
    let mut c = t.component("node");
    let e = c.connect_in::<Text>("/other").unwrap_err().to_string();
    assert!(e.contains("integrity"), "{e}");
    std::fs::remove_file(t.domain().integrity_table()).unwrap();
    assert!(c.connect_in::<Text>("/other").is_ok(), "absent: nothing more checked");
}

#[test]
fn a_duration_that_would_round_to_nothing_is_an_error() {
    // I20: one conversion, strict.
    assert!(crom::lasting(1e-10, "valid_for").is_err());
    assert_eq!(crom::lasting(1e-9, "valid_for").unwrap(), Duration::from_nanos(1));
    assert!(crom::lasting(-0.1, "max_age").is_err());
    assert!(crom::lasting(f64::NAN, "period").is_err());
    assert!(crom::lasting(f64::INFINITY, "deadline").is_err());
}
