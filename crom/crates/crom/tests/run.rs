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

//! The cycle of a component: rate, picture of the inputs, freshness contracts and monitors.

use crom::{
    Component, Domain, Error, Message, MessageError, Miss, Options, Port, Realtime, RunReport, Schedule, Sequence, Stop,
};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

const TEXT: &str = "test_msgs/msg/Text";
// A type with a largest message: a string of 8 characters at most.
const TINY: &str = "test_msgs/msg/Tiny";

// A private domain directory per test, removed at the end.
struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-run-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        component_in(&self.dir, name)
    }
}

// A component of the domain at `dir`.
fn component_in(dir: &std::path::Path, name: &str) -> Component<MemorySource> {
    let mut source = MemorySource::new();
    source.insert(TEXT, "string data");
    source.insert(TINY, "string<=8 data");
    let domain = Domain::with_dir(7, dir).unwrap();
    Component::builder(name).domain(domain).interfaces(source).build().unwrap()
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

fn text(s: &str) -> Text {
    Text(s.to_string())
}

// Signals are left alone here: the tests of this file run in parallel in one process.
// A schedule in real time where the machine permits it: rates, lateness and step times are
// promised only to real-time cycles (16.18, the rule of time; `real_time_permitted` says).
fn rt_every(ms: u64) -> Schedule {
    every(ms).realtime(crom::Realtime::IfPermitted)
}

fn every(ms: u64) -> Schedule {
    Schedule::every(Duration::from_millis(ms)).handle_signals(false)
}

#[test]
fn schedules_that_make_no_sense_are_refused() {
    // Said when the cycles are made, with what makes no sense (D-136).
    let refused = |schedule: Schedule, why: &str| match crom::Cycle::new(schedule.handle_signals(false)) {
        Err(Error::Cycle { reason, .. }) => assert!(reason.contains(why), "{reason}"),
        other => panic!("{why}: {other:?}"),
    };
    for hz in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1e12, 1e-9] {
        assert!(Schedule::hz(hz).validate().is_err(), "{hz} Hz was accepted");
        refused(Schedule::hz(hz), "hz: ");
    }
    refused(Schedule::every(Duration::ZERO), "every: 0");
    refused(Schedule::every(Duration::from_secs(86_401)), "at most a day");
    // What comes after it does not hide it.
    refused(Schedule::hz(0.0).max_cycles(3).deadline(Duration::from_millis(1)), "hz: 0");
    assert_eq!(Schedule::hz(100.0).period(), Duration::from_millis(10));
    assert_eq!(Schedule::hz(1e9).period(), Duration::from_nanos(1));
    assert_eq!(Schedule::every(Duration::from_secs(86_400)).period(), Duration::from_secs(86_400));
}

// Verifies SR-27.
#[test]
fn the_step_runs_at_the_rate_without_drift() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let start = Instant::now();
    let mut cycles = Vec::new();
    let report = c
        .run(rt_every(5).max_cycles(40), (), |ctx, _| {
            cycles.push(ctx.number());
            assert_eq!(ctx.period(), Duration::from_millis(5));
            // Work of varying length inside the period must not shift the schedule.
            std::thread::sleep(Duration::from_micros(300 * (ctx.number() % 4)));
            Ok(())
        })
        .unwrap();
    let elapsed = start.elapsed();
    // The first cycle starts at once: 40 cycles are 39 periods.
    assert!(elapsed >= Duration::from_millis(195), "too fast: {elapsed:?}");
    assert_eq!(cycles, (1..=40).collect::<Vec<u64>>());
    assert_eq!((report.stop, report.steps, report.held), (Stop::MaxCycles, 40, 0));
    assert!(report.max_step >= Duration::from_micros(900));
    // In real time: on time, nothing skipped, no step stretched by the machine.
    if real_time_permitted() {
        assert!(elapsed < Duration::from_millis(300), "drifted: {elapsed:?}");
        assert_eq!(report.skipped, 0, "{report:?}");
        assert!(report.max_step < Duration::from_millis(5), "{report:?}");
    }
}

// Verifies SR-29.
#[test]
fn a_cycle_works_on_a_picture_of_its_inputs() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out::<Text>("/t").unwrap();
    let mut input = c.connect_in::<Text>("/t").unwrap();
    let mut dynamic = c.connect_in_dyn("/t", TEXT, Options::default()).unwrap();
    let mut bytes = c.connect_in_bytes("/t", TEXT, Options::default()).unwrap();
    out.set(&text("zero")).unwrap();
    let mut seen = Vec::new();
    c.run(
        every(2).max_cycles(3),
        (&mut input, &mut dynamic, &mut bytes, &mut out),
        |ctx, (input, dynamic, bytes, out)| {
            let before = input.get()?.cloned();
            let fresh = (input.updated()?, dynamic.updated()?, bytes.updated()?);
            let taken = bytes.take()?.map(|(b, info)| (b.to_vec(), info.seq));
            // What is published during the step is for the next cycle.
            out.set(&text(&format!("from cycle {}", ctx.number())))?;
            out.set(&text(&format!("again from cycle {}", ctx.number())))?;
            assert_eq!(input.get()?.cloned(), before, "the picture changed during the step");
            assert_eq!(input.updated()?, fresh.0, "the picture changed during the step");
            let dynamic_value = dynamic.get()?.map(|v| format!("{v:?}")).unwrap_or_default();
            assert!(dynamic_value.contains(&before.clone().unwrap().0), "{dynamic_value}");
            // The bytes are handed out once per cycle, and stay the ones of the picture.
            assert!(bytes.take()?.is_none());
            let latest = bytes.latest()?.map(|(b, info)| (b.to_vec(), info.seq));
            assert_eq!(latest, taken);
            seen.push((before.unwrap().0, input.info().unwrap().seq, fresh, taken.unwrap().1));
            Ok(())
        },
    )
    .unwrap();
    assert_eq!(
        seen,
        vec![
            ("zero".to_string(), 1, (true, true, true), 1),
            ("again from cycle 1".to_string(), 3, (true, true, true), 3),
            ("again from cycle 2".to_string(), 5, (true, true, true), 5),
        ]
    );
    // Outside a cycle the inputs follow the topic again.
    assert!(input.updated().unwrap());
    assert_eq!(input.get().unwrap(), Some(&text("again from cycle 3")));
    assert_eq!(bytes.take().unwrap().unwrap().1.seq, 7);
    assert!(dynamic.updated().unwrap());
}

#[test]
fn a_cycle_without_news_says_so_and_keeps_the_value() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out::<Text>("/t").unwrap();
    let mut input = c.connect_in::<Text>("/t").unwrap();
    let mut bytes = c.connect_in_bytes("/t", TEXT, Options::default()).unwrap();
    let mut log = Vec::new();
    c.run(every(1).max_cycles(4), (&mut input, &mut bytes), |ctx, (input, bytes)| {
        log.push((input.updated()?, input.get()?.cloned(), bytes.updated()?, bytes.take()?.is_some()));
        if ctx.number() == 2 {
            out.set(&text("news"))?;
        }
        Ok(())
    })
    .unwrap();
    assert_eq!(
        log,
        vec![
            (false, None, false, false),
            (false, None, false, false),
            (true, Some(text("news")), true, true),
            (false, Some(text("news")), false, false),
        ]
    );
}

// Verifies SR-29.
#[test]
fn what_a_cycle_took_and_did_not_read_is_not_lost() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out::<Text>("/t").unwrap();
    let mut input = c.connect_in::<Text>("/t").unwrap();
    let mut dynamic = c.connect_in_dyn("/t", TEXT, Options::default()).unwrap();
    out.set(&text("taken, not read")).unwrap();
    c.run(every(1).max_cycles(2), (&mut input, &mut dynamic), |_, _| Ok(())).unwrap();
    assert!(!input.updated().unwrap(), "the cycle took it");
    assert_eq!(input.get().unwrap(), Some(&text("taken, not read")));
    assert_eq!(input.info().unwrap().seq, 1);
    assert!(format!("{:?}", dynamic.get().unwrap().unwrap()).contains("taken, not read"));
    out.set(&text("later")).unwrap();
    assert_eq!(input.get().unwrap(), Some(&text("later")));
    // And the bytes: owed until taken, unless something newer came meanwhile.
    let mut bytes = c.connect_in_bytes("/t", TEXT, Options::default()).unwrap();
    c.run(every(1).max_cycles(2), &mut bytes, |_, _| Ok(())).unwrap();
    assert!(bytes.updated().unwrap());
    assert_eq!(bytes.take().unwrap().unwrap().1.seq, 2);
    assert!(!bytes.updated().unwrap() && bytes.take().unwrap().is_none());
    out.set(&text("owed")).unwrap();
    c.run(every(1).max_cycles(1), &mut bytes, |_, _| Ok(())).unwrap();
    out.set(&text("newer")).unwrap();
    assert_eq!(bytes.take().unwrap().unwrap().1.seq, 4, "the newer one wins");
    assert!(bytes.take().unwrap().is_none());
    // The same through drain, which looks at the topic itself.
    out.set(&text("for the cycle")).unwrap();
    c.run(every(1).max_cycles(1), &mut input, |_, _| Ok(())).unwrap();
    out.set(&text("for drain")).unwrap();
    let mut drained = Vec::new();
    input.drain(|m, _| drained.push(m.0.clone())).unwrap();
    assert_eq!(drained, ["for drain"]);
    assert_eq!(input.get().unwrap(), Some(&text("for drain")));
}

// Verifies SR-5.
#[test]
fn what_a_drain_brought_is_good_for_what_its_writer_says_too() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let ms = Duration::from_millis;
    let mut out = c.connect_out_with::<Text>("/cmd", Options::default().valid_for(ms(40))).unwrap();
    let mut input = c.connect_in::<Text>("/cmd").unwrap();
    let mut dynamic = c.connect_in_dyn("/cmd", TEXT, Options::default()).unwrap();
    let mut bytes = c.connect_in_bytes("/cmd", TEXT, Options::default()).unwrap();
    for round in ["one", "two"] {
        out.set(&text(round)).unwrap();
        assert_eq!(input.drain(|_, _| ()).unwrap(), 1);
        assert_eq!(dynamic.drain(|_, _| ()).unwrap(), 1);
        assert_eq!(bytes.drain(|_, _| ()).unwrap(), 1);
        assert_eq!(input.get().unwrap(), Some(&text(round)));
        assert!(dynamic.get().unwrap().is_some() && !bytes.expired());
        std::thread::sleep(ms(70));
        // Nothing new to drain, and what came last is not good any more.
        assert_eq!(input.drain(|_, _| ()).unwrap(), 0);
        assert_eq!(input.get().unwrap(), None, "past its 40 ms");
        assert!(dynamic.get().unwrap().is_none() && bytes.expired());
    }
}

// Verifies SR-5.
#[test]
fn a_message_is_good_for_what_its_writer_says_whatever_its_readers_ask() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let ms = Duration::from_millis;
    let good = Options::default().valid_for(ms(40));
    let mut out = c.connect_out_with::<Text>("/cmd", good).unwrap();
    // Readers that declare nothing: the writer's word holds.
    let mut input = c.connect_in::<Text>("/cmd").unwrap();
    let mut dynamic = c.connect_in_dyn("/cmd", TEXT, Options::default()).unwrap();
    let mut bytes = c.connect_in_bytes("/cmd", TEXT, Options::default()).unwrap();
    out.set(&text("forward")).unwrap();
    assert_eq!(input.get().unwrap(), Some(&text("forward")));
    assert!(dynamic.get().unwrap().is_some());
    assert!(bytes.latest().unwrap().is_some());
    std::thread::sleep(ms(70));
    assert_eq!(input.get().unwrap(), None, "past its 40 ms");
    assert_eq!(input.get_fresh(Duration::from_secs(60)).unwrap(), None);
    assert!(dynamic.get().unwrap().is_none());
    assert!(bytes.latest().unwrap().is_none() && !bytes.fresh(Duration::from_secs(60)));
    // A new one is good again.
    out.set(&text("again")).unwrap();
    assert_eq!(input.get().unwrap(), Some(&text("again")));
    assert_eq!(bytes.take().unwrap().map(|(_, info)| info.seq), Some(2));

    // A cycle is held while its input is past it, as with a stale one, counted for the
    // reactions; a new message brings it back.
    std::thread::sleep(ms(70));
    let mut ran = 0;
    let report = c
        .run(every(2).max_cycles(5), &mut input, |_, _| {
            ran += 1;
            Ok(())
        })
        .unwrap();
    assert_eq!((ran, report.steps, report.held), (0, 0, 5));
    out.set(&text("go")).unwrap();
    let report = c
        .run(every(1).max_cycles(1), &mut input, |_, input| {
            assert_eq!(input.get()?, Some(&text("go")));
            Ok(())
        })
        .unwrap();
    assert_eq!((report.steps, report.held), (1, 0));

    // A reader that comes when the message is already past it gets none.
    std::thread::sleep(ms(70));
    let mut late = c.connect_in::<Text>("/cmd").unwrap();
    assert_eq!(late.get().unwrap(), None);
    let mut late_bytes = c.connect_in_bytes("/cmd", TEXT, Options::default()).unwrap();
    assert!(late_bytes.take().unwrap().is_none());

    // The writer goes: its last message still expires for whoever kept it.
    out.set(&text("last")).unwrap();
    assert_eq!(input.get().unwrap(), Some(&text("last")));
    drop(out);
    std::thread::sleep(ms(70));
    assert_eq!(input.get().unwrap(), None);
}

// Verifies SR-5.
#[test]
fn what_the_system_declares_holds_for_every_writer_and_the_shorter_wins() {
    use crom::DomainTable as _;
    let t = TestDomain::new();
    let ms = Duration::from_millis;
    // Before any writer: what `crom deploy` gives its domain (valid_for: of the system).
    crom::validity::ValidFor([("/cmd".to_string(), ms(40)), ("/slow".to_string(), ms(40))].into())
        .write(&Domain::with_dir(7, &t.dir).unwrap())
        .unwrap();
    let mut c = t.component("node");
    // A writer that says nothing: the system's 40 ms.
    let mut out = c.connect_out::<Text>("/cmd").unwrap();
    let mut input = c.connect_in::<Text>("/cmd").unwrap();
    out.set(&text("go")).unwrap();
    assert!(input.get().unwrap().is_some());
    std::thread::sleep(ms(70));
    assert_eq!(input.get().unwrap(), None);
    // One that says more: still the system's 40 ms, the shorter.
    let mut slow = c.connect_out_with::<Text>("/slow", Options::default().valid_for(Duration::from_secs(60))).unwrap();
    let mut read = c.connect_in::<Text>("/slow").unwrap();
    slow.set(&text("go")).unwrap();
    std::thread::sleep(ms(70));
    assert_eq!(read.get().unwrap(), None);
    // A topic the system does not name: as the code says.
    let mut free = c.connect_out::<Text>("/free").unwrap();
    let mut kept = c.connect_in::<Text>("/free").unwrap();
    free.set(&text("kept")).unwrap();
    std::thread::sleep(ms(70));
    assert_eq!(kept.get().unwrap(), Some(&text("kept")));
}

// Verifies SR-5.
#[test]
fn without_valid_for_a_message_is_good_for_ever() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out::<Text>("/state").unwrap();
    let mut input = c.connect_in::<Text>("/state").unwrap();
    out.set(&text("kept")).unwrap();
    std::thread::sleep(Duration::from_millis(60));
    assert_eq!(input.get().unwrap(), Some(&text("kept")));
    // Zero is the same as none.
    let mut zero = c.connect_out_with::<Text>("/zero", Options::default().valid_for(Duration::ZERO)).unwrap();
    let mut read = c.connect_in::<Text>("/zero").unwrap();
    zero.set(&text("kept")).unwrap();
    std::thread::sleep(Duration::from_millis(30));
    assert_eq!(read.get().unwrap(), Some(&text("kept")));
}

// Verifies SR-33.
#[test]
fn a_cycle_reacts_when_the_daemon_it_saw_is_gone() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    std::fs::create_dir_all(&t.dir).unwrap();
    // The daemon of the domain, as its beat says: there for half a second, then gone.
    let watch = std::sync::Arc::new(crom_shm::lifeline::Watch::create(&t.dir).unwrap());
    let beating = std::sync::Arc::new(AtomicBool::new(true));
    let (w, b) = (watch.clone(), beating.clone());
    let beater = std::thread::spawn(move || {
        while b.load(Ordering::SeqCst) {
            w.beat();
            std::thread::sleep(Duration::from_millis(50));
        }
    });
    let stopper = {
        let b = beating.clone();
        std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(500));
            b.store(false, Ordering::SeqCst);
        })
    };
    let started = Instant::now();
    let schedule = every(10).max_cycles(1000).on_daemon_lost(Miss::Stop, Duration::from_millis(500));
    let report = c.run(schedule, (), |_, ()| Ok(())).unwrap();
    // A second after its last beat it is not believed, and half a second after that it is gone.
    assert_eq!(report.stop, Stop::DaemonLost, "{report:?}");
    let took = started.elapsed();
    assert!(took >= Duration::from_millis(1800) && took < Duration::from_secs(6), "{took:?}");
    stopper.join().unwrap();
    beater.join().unwrap();

    // Back, it is seen again; a short silence is nothing.
    watch.beat();
    let report =
        c.run(every(10).max_cycles(30).on_daemon_lost(Miss::Stop, Duration::from_secs(5)), (), |_, ()| Ok(())).unwrap();
    assert_eq!(report.stop, Stop::MaxCycles);
}

// Verifies SR-33.
#[test]
fn a_cycle_without_a_daemon_from_the_start_says_nothing_of_it() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let schedule = every(10).max_cycles(250).on_daemon_lost(Miss::Stop, Duration::from_millis(500));
    let report = c.run(schedule, (), |_, ()| Ok(())).unwrap();
    assert_eq!(report.stop, Stop::MaxCycles, "never seen, never lost: {report:?}");
    // Shorter than its beat can tell: refused, saying the least.
    let e = c.run(every(10).on_daemon_lost(Miss::Warn, Duration::from_millis(100)), (), |_, ()| Ok(())).unwrap_err();
    assert!(e.to_string().contains("on_daemon_lost"), "{e}");
}

// The byte-level input that every other language reads through: what its writer says is
// good no longer is neither taken nor the latest, in a cycle and out of it.
// Verifies SR-5.
#[test]
fn a_byte_input_hands_out_nothing_past_what_its_writer_said_it_is_good_for() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_dyn("/t", TEXT, Options::default().valid_for(Duration::from_millis(20))).unwrap();
    let mut bytes = c.connect_in_bytes("/t", TEXT, Options::default()).unwrap();
    let value = crom::Value::Struct(vec![crom::Value::String("soon old".into())]);
    out.set(&value).unwrap();
    assert!(bytes.take().unwrap().is_some());
    assert!(bytes.fresh(Duration::from_secs(1)) && !bytes.expired());
    assert!(!bytes.fresh(Duration::ZERO), "older than a reader that takes nothing old");
    std::thread::sleep(Duration::from_millis(60));
    // Out of a cycle: past it, though younger than any age a reader asks.
    assert!(bytes.expired() && !bytes.fresh(Duration::from_secs(1)));
    assert!(bytes.latest().unwrap().is_none());
    out.set(&value).unwrap();
    std::thread::sleep(Duration::from_millis(60));
    assert!(bytes.take().unwrap().is_none(), "new, but already past it");
    // In a cycle: an input past it holds the cycle, as one that never came; a fresh one is
    // seen in the step as it was when the cycle began.
    out.set(&value).unwrap();
    std::thread::sleep(Duration::from_millis(60));
    let report = c.run(every(2).max_cycles(1), &mut bytes, |_, _| panic!("no step on an input past it")).unwrap();
    assert_eq!((report.stop, report.steps, report.held), (Stop::MaxCycles, 0, 1));
    // What the held cycle took and nobody read is not handed out later, past it as it is.
    assert!(bytes.take().unwrap().is_none());
    out.set(&value).unwrap();
    let steps = AtomicU32::new(0);
    let report = c
        .run(every(2).max_cycles(1), &mut bytes, |_, bytes| {
            steps.fetch_add(1, Ordering::SeqCst);
            assert!(!bytes.expired());
            assert!(bytes.latest()?.is_some());
            Ok(())
        })
        .unwrap();
    assert_eq!((report.stop, steps.load(Ordering::SeqCst)), (Stop::MaxCycles, 1), "{report:?}");
}

// Waiting no time is looking; pointing an input at the topic it reads changes nothing.
// Verifies SR-29.
#[test]
fn waiting_no_time_looks_and_remapping_to_the_same_topic_keeps_what_was_read() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out::<Text>("/t").unwrap();
    let mut input = c.connect_in::<Text>("/t").unwrap();
    assert!(!input.wait(Duration::ZERO).unwrap());
    out.set(&text("one")).unwrap();
    assert!(input.wait(Duration::ZERO).unwrap());
    assert_eq!(input.get().unwrap().map(|t| t.0.clone()).as_deref(), Some("one"));
    input.remap("/t").unwrap();
    assert_eq!(input.get().unwrap().map(|t| t.0.clone()).as_deref(), Some("one"), "kept");
    // The same for the input of values and the one of bytes.
    let mut dynamic = c.connect_in_dyn("/t", TEXT, Options::default()).unwrap();
    let mut bytes = c.connect_in_bytes("/t", TEXT, Options::default()).unwrap();
    assert!(dynamic.wait(Duration::ZERO).unwrap() && bytes.wait(Duration::ZERO).unwrap());
    assert!(dynamic.get().unwrap().is_some() && bytes.take().unwrap().is_some());
    dynamic.remap("/t").unwrap();
    bytes.remap("/t").unwrap();
    assert!(dynamic.get().unwrap().is_some(), "kept");
    assert!(bytes.latest().unwrap().is_some(), "kept");
}

// A daemon whose beat is already old when the cycles start was never seen: nothing is
// said of it, and no reaction is taken.
// Verifies SR-33.
#[test]
fn a_daemon_beat_that_was_old_before_the_cycles_is_not_a_daemon_lost() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    std::fs::create_dir_all(&t.dir).unwrap();
    let watch = crom_shm::lifeline::Watch::create(&t.dir).unwrap();
    watch.stop();
    let schedule = every(10).max_cycles(200).on_daemon_lost(Miss::Stop, Duration::from_millis(500));
    let report = c.run(schedule, (), |_, ()| Ok(())).unwrap();
    assert_eq!(report.stop, Stop::MaxCycles, "{report:?}");
}

// A daemon that comes after the cycles started beats from `came` to `went`, while ports come
// and go in the domain if `ports`; the cycles stop when it is lost. How long they ran.
fn run_while_a_late_daemon_comes_and_goes(t: &TestDomain, c: &mut Component<MemorySource>, ports: bool) -> Duration {
    let (came, went) = (Duration::from_millis(300), Duration::from_millis(3500));
    let dir = t.dir.clone();
    let churn = std::thread::spawn(move || {
        let started = Instant::now();
        std::thread::sleep(came);
        let watch = crom_shm::lifeline::Watch::create(&dir).unwrap();
        let mut other = ports.then(|| component_in(&dir, "other"));
        let mut made = Vec::new();
        while started.elapsed() < went {
            watch.beat();
            // Ports made once it can be found: rounds of the discoverer with nothing new for it.
            if let Some(other) = other.as_mut().filter(|_| started.elapsed() > Duration::from_millis(2300)) {
                if made.len() < 8 {
                    made.push(other.connect_out::<Text>(&format!("/late_{}", made.len())).unwrap());
                }
            }
            std::thread::sleep(Duration::from_millis(50));
        }
    });
    let started = Instant::now();
    let schedule = rt_every(10).on_daemon_lost(Miss::Stop, Duration::from_millis(500));
    let report = c.run(schedule, (), |_, ()| Ok(())).unwrap();
    let took = started.elapsed();
    churn.join().unwrap();
    // Found though it was not there at the start, and lost once it went.
    assert_eq!(report.stop, Stop::DaemonLost, "{report:?}");
    took
}

// A real-time cycle opens no file: the discoverer of its process finds the beat of a daemon
// that came late (D-187), and the cycle reacts when it goes.
// Verifies SR-33.
#[test]
fn a_real_time_cycle_finds_a_daemon_that_came_late_through_the_discoverer() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let took = run_while_a_late_daemon_comes_and_goes(&t, &mut c, true);
    // Gone at 3.5 s, not believed a second later and lost half a second after that.
    assert!(took >= Duration::from_millis(4500) && took < Duration::from_secs(12), "{took:?}");
}

// Where the discoverer cannot join the domain (its epoch cannot be opened), a real-time cycle
// looks for the beat itself, as an ordinary cycle does.
// Verifies SR-33.
#[test]
fn a_real_time_cycle_the_discoverer_cannot_help_looks_for_the_daemon_itself() {
    use std::os::unix::fs::PermissionsExt;
    let t = TestDomain::new();
    let mut c = t.component("node");
    // Made unreadable, as a domain of another user would be.
    let epoch = t.dir.join(".epoch");
    drop(std::fs::OpenOptions::new().create(true).append(true).open(&epoch).unwrap());
    std::fs::set_permissions(&epoch, std::fs::Permissions::from_mode(0o000)).unwrap();
    // Root opens it anyway: nothing to see then.
    if std::fs::OpenOptions::new().read(true).write(true).open(&epoch).is_ok() {
        return;
    }
    let took = run_while_a_late_daemon_comes_and_goes(&t, &mut c, false);
    std::fs::set_permissions(&epoch, std::fs::Permissions::from_mode(0o600)).unwrap();
    assert!(took >= Duration::from_millis(4500) && took < Duration::from_secs(12), "{took:?}");
}

// Verifies SR-25.
#[test]
fn a_step_never_sees_an_input_that_breaks_its_contract() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out::<Text>("/sensor").unwrap();
    let mut input = c.connect_in::<Text>("/sensor").unwrap();
    assert_eq!(input.max_age(), None);
    input.set_max_age(Some(Duration::from_millis(30)));
    assert_eq!(input.max_age(), Some(Duration::from_millis(30)));

    // Nothing was ever written: every cycle is held.
    let mut ran = 0;
    let report = c
        .run(every(2).max_cycles(5), &mut input, |_, _| {
            ran += 1;
            Ok(())
        })
        .unwrap();
    assert_eq!((ran, report.steps, report.held, report.stop), (0, 0, 5, Stop::MaxCycles));

    // A value arrives: the step runs while it is recent enough, and not afterwards.
    out.set(&text("reading")).unwrap();
    let published = Instant::now();
    let mut ages = Vec::new();
    let report = c
        .run(every(5).max_cycles(20), &mut input, |_, input| {
            ages.push(published.elapsed());
            assert_eq!(input.get()?, Some(&text("reading")));
            Ok(())
        })
        .unwrap();
    assert!(report.steps >= 3 && report.held >= 10, "{report:?}");
    assert_eq!(report.steps + report.held, 20);
    // The contract is checked when the cycle begins; the margin is for a busy machine.
    assert!(ages.iter().all(|age| *age <= Duration::from_millis(60)), "a stale value was seen: {ages:?}");

    // A new value brings it back.
    out.set(&text("again")).unwrap();
    let report = c.run(every(1).max_cycles(1), &mut input, |_, _| Ok(())).unwrap();
    assert_eq!((report.steps, report.held), (1, 0));
    // Without a contract, an old value is as good as any.
    input.set_max_age(None);
    std::thread::sleep(Duration::from_millis(40));
    let report = c.run(every(1).max_cycles(2), &mut input, |_, _| Ok(())).unwrap();
    assert_eq!((report.steps, report.held), (2, 0));
}

// Verifies SR-25.
#[test]
fn the_contract_holds_for_every_kind_of_input() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out::<Text>("/t").unwrap();
    let mut dynamic = c.connect_in_dyn("/t", TEXT, Options::default()).unwrap();
    let mut bytes = c.connect_in_bytes("/t", TEXT, Options::default()).unwrap();
    dynamic.set_max_age(Some(Duration::from_secs(60)));
    bytes.set_max_age(Some(Duration::from_secs(60)));
    assert_eq!((dynamic.max_age(), bytes.max_age()), (Some(Duration::from_secs(60)), Some(Duration::from_secs(60))));
    for port in [&mut dynamic as &mut dyn Port, &mut bytes as &mut dyn Port] {
        assert_eq!(port.port_topic(), "/t");
        let report = c.run(every(1).max_cycles(2), port, |_, _| Ok(())).unwrap();
        assert_eq!((report.steps, report.held), (0, 2));
    }
    out.set(&text("x")).unwrap();
    // A value read before the run counts: the contract is about its age.
    assert!(bytes.take().unwrap().is_some());
    assert!(dynamic.get().unwrap().is_some());
    let mut ports: Vec<&mut dyn Port> = vec![&mut dynamic, &mut bytes, &mut out];
    let report = c.run(every(1).max_cycles(2), ports.as_mut_slice(), |_, _| Ok(())).unwrap();
    assert_eq!((report.steps, report.held), (2, 0));
    let report = c.run(every(1).max_cycles(2), ports, |_, _| Ok(())).unwrap();
    assert_eq!((report.steps, report.held), (2, 0));
    // After a remap the old value says nothing about the new topic.
    bytes.remap("/elsewhere").unwrap();
    dynamic.remap("/elsewhere").unwrap();
    let report = c.run(every(1).max_cycles(1), (&mut bytes,), |_, _| Ok(())).unwrap();
    assert_eq!((report.steps, report.held), (0, 1));
    let report = c.run(every(1).max_cycles(1), (&mut dynamic,), |_, _| Ok(())).unwrap();
    assert_eq!((report.steps, report.held), (0, 1));
}

// Verifies SR-27.
#[test]
fn late_cycles_are_counted_and_not_replayed() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut starts = Vec::new();
    let start = Instant::now();
    // Long periods, so that a busy machine does not change what happens.
    let report = c
        .run(rt_every(40).deadline(Duration::from_millis(16)).max_cycles(6), (), |ctx, _| {
            starts.push((start.elapsed(), ctx.late()));
            // Cycle 2 takes three and a half periods; cycle 4 breaks the deadline only.
            match ctx.number() {
                2 => std::thread::sleep(Duration::from_millis(140)),
                4 => std::thread::sleep(Duration::from_millis(24)),
                _ => {}
            }
            Ok(())
        })
        .unwrap();
    // What the slow cycles cause, on any machine.
    assert!(report.deadline_misses >= 3 && report.skipped >= 2, "{report:?} {starts:?}");
    assert!(
        report.max_late >= Duration::from_millis(20) && report.max_step >= Duration::from_millis(140),
        "{report:?}"
    );
    if !real_time_permitted() {
        return;
    }
    // Cycle 2 by its own length, cycle 3 because it starts 20 ms late, cycle 4 by 8 ms.
    assert_eq!(report.deadline_misses, 3, "{report:?} {starts:?}");
    // Cycle 2 started at 40 ms and ended at 180: the ticks at 80 and 120 are gone, the
    // one at 160 starts late, and the one at 200 is on time again: the phase is kept.
    assert_eq!(report.skipped, 2, "{report:?} {starts:?}");
    assert!(report.max_late < Duration::from_millis(36), "{report:?}");
    let at = |i: usize| starts[i].0.as_millis();
    assert!((180..196).contains(&at(2)), "the late cycle starts at once: {starts:?}");
    assert!((200..216).contains(&at(3)), "the schedule keeps its phase: {starts:?}");
    assert!((240..256).contains(&at(4)) && (280..296).contains(&at(5)), "{starts:?}");
}

// Verifies SR-27.
#[test]
fn a_budget_is_checked_and_a_step_over_it_is_counted() {
    let t = TestDomain::new();
    let mut c = t.component("budgeted");
    let ms = Duration::from_millis;
    // What makes no sense: zero, or more than the deadline (by default the period).
    for wrong in [every(10).budget(Duration::ZERO), every(10).budget(ms(11)), every(10).deadline(ms(5)).budget(ms(6))] {
        let refused = c.run(wrong.max_cycles(1), (), |_, _| Ok(()));
        assert!(matches!(&refused, Err(Error::Cycle { reason, .. }) if reason.contains("budget")), "{refused:?}");
    }
    // At the deadline itself, fine.
    assert_eq!(c.run(every(10).budget(ms(10)).max_cycles(2), (), |_, _| Ok(())).unwrap().budget_overruns, 0);
    // Steps of 3 ms on a budget of 1 ms: each counted; on 50 ms, none.
    let slow = |_: &crom::Ctx<'_>, _: &mut ()| {
        std::thread::sleep(ms(3));
        Ok(())
    };
    let over = c.run(rt_every(20).budget(ms(1)).max_cycles(4), (), slow).unwrap();
    assert_eq!((over.steps, over.budget_overruns), (4, 4));
    let within = c.run(rt_every(20).budget(ms(50).min(ms(20))).max_cycles(4), (), slow).unwrap();
    // In real time a step of 3 ms stays within 20 ms and its deadline.
    let rt = real_time_permitted();
    assert!(!rt || (over.deadline_misses == 0 && within.budget_overruns == 0), "{over:?} {within:?}");
    // Without one, nothing is counted however long the step takes.
    assert_eq!(c.run(every(20).max_cycles(2), (), slow).unwrap().budget_overruns, 0);
}

#[test]
fn the_step_can_stop_the_run_and_knows_its_cycle() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut times = Vec::new();
    let report = c
        .run(every(2), (), |ctx, _| {
            let now = ctx.now();
            std::thread::sleep(Duration::from_micros(200));
            assert_eq!(ctx.now(), now, "the time of a cycle is one");
            times.push(now.nanoseconds());
            if ctx.number() == 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    assert_eq!(report, RunReport { stop: Stop::Step, steps: 3, held: 0, ..report.clone() });
    // Each cycle has a later time; two periods separate the first from the third (a cycle
    // that starts late does not move the ones after it).
    assert!(times.windows(2).all(|w| w[1] > w[0]) && times[2] - times[0] >= 3_000_000, "{times:?}");
    let unix_now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_nanos() as i64;
    assert!((unix_now - times[2]).abs() < 1_000_000_000);
}

#[test]
fn an_error_in_the_step_ends_the_run_and_frees_the_inputs() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out::<Text>("/t").unwrap();
    let mut input = c.connect_in::<Text>("/t").unwrap();
    let mut small =
        c.connect_out_with::<Text>("/small", Options { fixed: true, ..Options::with_capacity(16) }).unwrap();
    out.set(&text("one")).unwrap();
    let mut steps = 0;
    let result = c.run(every(1), (&mut input, &mut small), |_, (input, small)| {
        steps += 1;
        input.get()?;
        small.set(&text("this does not fit in sixteen bytes"))?;
        Ok(())
    });
    assert!(matches!(result, Err(Error::TooLarge { .. })), "{result:?}");
    assert_eq!(steps, 1);
    // The input is not left looking at the picture of the cycle that failed.
    out.set(&text("two")).unwrap();
    assert!(input.updated().unwrap());
    assert_eq!(input.get().unwrap(), Some(&text("two")));
}

// Verifies SR-29.
#[test]
fn a_message_that_cannot_be_decoded_is_refused_when_the_cycle_begins() {
    // D-166: the picture of a cycle accepts its inputs before the step: a message that cannot
    // be decoded is refused and counted there, and the step reads the value the input had.
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut raw = c.connect_out_bytes("/t", TEXT, Options::default()).unwrap();
    let mut out = c.connect_out::<Text>("/t").unwrap();
    let mut input = c.connect_in::<Text>("/t").unwrap();
    out.set(&text("good")).unwrap();
    assert_eq!(input.get().unwrap(), Some(&text("good")));
    let good = input.info();
    raw.set(&[0, 1, 0, 0, 0xff, 0xff, 0xff, 0x7f, b'x']).unwrap();
    let mut read = vec![];
    let report = c
        .run(every(1).max_cycles(3), &mut input, |_, input| {
            read.push((input.get()?.cloned(), input.updated()?));
            Ok(())
        })
        .unwrap();
    assert_eq!(report.steps, 3);
    assert_eq!(read, vec![(Some(text("good")), false); 3], "the value it had, and nothing new");
    assert_eq!((input.refused(), input.info()), (1, good));
    // Consumed: never offered again.
    assert_eq!(input.get().unwrap(), Some(&text("good")));
    assert!(!input.updated().unwrap());
}

#[test]
fn a_producer_and_a_consumer_at_different_rates() {
    let t = TestDomain::new();
    let done = Arc::new(AtomicBool::new(false));
    let producer = {
        let mut c = t.component("producer");
        let done = done.clone();
        std::thread::spawn(move || {
            let mut out = c.connect_out_with::<Text>("/count", crom::Options::with_capacity(64)).unwrap();
            c.run(rt_every(1), &mut out, |ctx, out| {
                out.set(&Text(ctx.number().to_string()))?;
                if done.load(Ordering::SeqCst) {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap()
        })
    };
    let mut c = t.component("consumer");
    let mut input = c.connect_in::<Text>("/count").unwrap();
    input.set_max_age(Some(Duration::from_millis(500)));
    let mut seen: Vec<u64> = Vec::new();
    let report = c
        .run(rt_every(5).max_cycles(60), &mut input, |_, input| {
            let first: u64 = input.get()?.unwrap().0.parse().unwrap();
            std::thread::sleep(Duration::from_millis(2));
            let second: u64 = input.get()?.unwrap().0.parse().unwrap();
            assert_eq!(first, second, "the producer was seen moving inside a step");
            seen.push(first);
            Ok(())
        })
        .unwrap();
    done.store(true, Ordering::SeqCst);
    let produced = producer.join().unwrap();
    // Never back, on any machine.
    assert!(seen.windows(2).all(|w| w[1] >= w[0]), "values went back: {seen:?}");
    // In real time: forward nearly always (a producer that is slow to start may be seen twice).
    if real_time_permitted() {
        assert!(report.steps >= 50, "{report:?}");
        let repeated = seen.windows(2).filter(|w| w[1] == w[0]).count();
        assert!(repeated <= seen.len() / 10, "the consumer hardly saw the producer move: {seen:?}");
        assert!(produced.steps >= 250, "{produced:?}");
    }
}

// Whether this machine lets us ask for real time at all (a build farm usually does not).
fn real_time_permitted() -> bool {
    let entered = std::thread::spawn(|| crom_shm::rt::RealTime::enter(1, None).map(drop)).join().unwrap();
    let ok = entered.is_ok();
    // With CROM_REQUIRE_RT set (the CI), a machine without it is a failure, not a skip.
    assert!(
        ok || std::env::var_os("CROM_REQUIRE_RT").is_none(),
        "CROM_REQUIRE_RT: this machine does not allow real time: {entered:?}"
    );
    ok
}

#[test]
fn cycles_run_in_real_time_when_asked_and_the_thread_goes_back() {
    let permitted = real_time_permitted();
    let t = TestDomain::new();
    // In a thread of its own: real time belongs to the thread that runs the cycles.
    std::thread::spawn(move || {
        let mut c = t.component("node");
        let mut seen = Vec::new();
        // Off by default.
        let report = c
            .run(every(1).max_cycles(2), (), |_, _| {
                seen.push(crom_shm::rt::current_priority());
                Ok(())
            })
            .unwrap();
        assert_eq!((report.realtime, &seen[..]), (None, &[None, None][..]));

        // Asked for: the priority follows from the deadline, and the step runs with it.
        let schedule = every(10).deadline(Duration::from_millis(1)).max_cycles(3).realtime(Realtime::IfPermitted);
        let mut inside = Vec::new();
        let report = c
            .run(schedule, (), |_, _| {
                inside.push(crom_shm::rt::current_priority());
                Ok(())
            })
            .unwrap();
        let expected = permitted.then_some(80);
        assert_eq!(report.realtime, expected, "a deadline of 1 ms is priority 80");
        assert_eq!(inside, vec![expected; 3]);
        assert_eq!(report.steps, 3);
        assert_eq!(crom_shm::rt::current_priority(), None, "the thread was left in real time");

        // Required: either it runs in real time or it does not run.
        let mut ran = 0;
        let result = c.run(every(1).max_cycles(2).realtime(Realtime::Required), (), |_, _| {
            ran += 1;
            Ok(())
        });
        if permitted {
            assert_eq!((result.unwrap().realtime, ran), (Some(80), 2));
        } else {
            assert!(matches!(result, Err(Error::Io(_))) && ran == 0, "{result:?}");
        }
        // Tied to the processor it is on.
        if permitted {
            let here = crom_shm::rt::current_cpu().unwrap();
            let mut cpus = Vec::new();
            c.run(every(1).max_cycles(5).realtime(Realtime::Required).cpu(here), (), |_, _| {
                cpus.push(crom_shm::rt::current_cpu());
                Ok(())
            })
            .unwrap();
            assert_eq!(cpus, vec![Some(here); 5]);
            // A processor that is not there: nothing runs, and nothing is left changed.
            let result = c.run(every(1).realtime(Realtime::Required).cpu(1023), (), |_, _| Ok(()));
            assert!(matches!(result, Err(Error::Io(_))), "{result:?}");
            // Real time may be done without; a processor asked for and not there may not.
            let result = c.run(every(1).realtime(Realtime::IfPermitted).cpu(1023).max_cycles(1), (), |_, _| Ok(()));
            assert!(matches!(result, Err(Error::Io(_))), "{result:?}");
        }
        assert_eq!(crom_shm::rt::current_priority(), None);
        // An error in the step also gives the thread back.
        let result = c.run(every(1).realtime(Realtime::IfPermitted), (), |_, _| {
            Err(Error::Io(std::io::Error::other("the step failed")))
        });
        assert!(result.is_err());
        assert_eq!(crom_shm::rt::current_priority(), None);
    })
    .join()
    .unwrap();
}

// The processors the calling thread may run on, as the kernel says them.
fn allowed_cpus() -> String {
    let status = std::fs::read_to_string("/proc/thread-self/status").unwrap();
    status.lines().find_map(|l| l.strip_prefix("Cpus_allowed_list:")).unwrap().trim().to_string()
}

#[test]
fn a_cycle_is_tied_to_its_processor_without_real_time_too() {
    std::thread::spawn(|| {
        let t = TestDomain::new();
        let mut c = t.component("pinned");
        let before = allowed_cpus();
        let here = crom_shm::rt::current_cpu().unwrap();
        let mut seen = Vec::new();
        let report = c
            .run(every(1).max_cycles(5).cpu(here), (), |_, _| {
                seen.push((allowed_cpus(), crom_shm::rt::current_cpu()));
                Ok(())
            })
            .unwrap();
        // No real time was asked, and none was taken: only the processor.
        assert_eq!(report.realtime, None);
        assert_eq!(crom_shm::rt::current_priority(), None);
        assert_eq!(seen, vec![(here.to_string(), Some(here)); 5]);
        // The thread has its processors back when the run ends, also when the step fails.
        assert_eq!(allowed_cpus(), before);
        let result = c.run(every(1).cpu(here), (), |_, _| Err(Error::Io(std::io::Error::other("the step failed"))));
        assert!(result.is_err());
        assert_eq!(allowed_cpus(), before);
        // A processor that is not there: nothing runs, and the error says which.
        let mut ran = 0;
        let result = c.run(every(1).cpu(1023), (), |_, _| {
            ran += 1;
            Ok(())
        });
        match result {
            Err(Error::Io(e)) => assert!(e.to_string().contains("processor 1023"), "{e}"),
            other => panic!("{other:?}"),
        }
        assert_eq!(ran, 0);
        assert_eq!(allowed_cpus(), before);
        // Beyond what any machine can have, refused before asking the system.
        let result = c.run(every(1).cpu(100_000), (), |_, _| Ok(()));
        assert!(matches!(&result, Err(Error::Io(e)) if e.to_string().contains("no processor 100000")), "{result:?}");
    })
    .join()
    .unwrap();
}

#[test]
fn every_step_is_traced_and_a_step_can_add_stretches_of_its_own() {
    let t = TestDomain::new();
    let trace_dir = Domain::with_dir(7, &t.dir).unwrap().trace_dir();
    let mut c = t.component("tracer");
    let mut out = c.connect_out::<Text>("/t").unwrap();
    let mut input = c.connect_in::<Text>("/t").unwrap();
    // Fresh for the first cycles, whatever a busy machine takes to get going.
    input.set_max_age(Some(Duration::from_millis(60)));
    let mut spans: Vec<(String, u64, u64, u64)> = Vec::new();
    let before = crom::monotonic_now_ns();
    out.set(&text("fresh")).unwrap();
    let report = c
        .run(every(5).max_cycles(40), &mut input, |ctx, _| {
            {
                let _plan = ctx.span("plan");
                std::thread::sleep(Duration::from_millis(1));
                let _inner = ctx.span("inner");
            }
            // The trace is there while the component runs: read here what it holds so far.
            let mut found = crom_shm::scan_traces(&trace_dir).unwrap();
            assert_eq!(found.len(), 1);
            assert_eq!(
                (found[0].1.owner(), found[0].1.pid(), found[0].1.alive()),
                ("/tracer", std::process::id(), true)
            );
            spans.clear();
            found[0].1.read(|s| spans.push((s.name.to_string(), s.start_ns, s.end_ns, s.extra)));
            Ok(())
        })
        .unwrap();
    let after = crom::monotonic_now_ns();
    // Fresh for some cycles, then held until the run ends.
    assert!(report.steps >= 2 && report.held >= 6, "{report:?}");
    let of = |name: &str| spans.iter().filter(|s| s.0 == name).cloned().collect::<Vec<_>>();
    let (steps, plans, inner, held) = (of("step"), of("plan"), of("inner"), of("held"));
    // What the last step saw: every step before it, and its own stretches.
    assert_eq!(steps.len() as u64, report.steps - 1, "{spans:?}");
    assert_eq!((plans.len() as u64, inner.len() as u64), (report.steps, report.steps));
    assert!(held.is_empty(), "the last step ran before any cycle was held: {spans:?}");
    for (_, start, end, scheduled) in &steps {
        assert!(before <= *scheduled && scheduled <= start && start < end && *end <= after, "{spans:?}");
        assert!(end - start >= 1_000_000, "a step holds its stretch of 1 ms: {spans:?}");
    }
    for (plan, inner) in plans.iter().zip(&inner) {
        assert!(plan.2 - plan.1 >= 1_000_000, "{spans:?}");
        // The inner one starts and ends inside the outer one, and was written first.
        assert!(plan.1 <= inner.1 && inner.2 <= plan.2, "{spans:?}");
    }
    // One after the other, each in a cycle of its own: their scheduled starts are whole
    // periods apart (a step that takes long makes the next one start late, not move).
    assert!(
        steps.windows(2).all(|w| w[1].1 >= w[0].2 && w[1].3 > w[0].3 && (w[1].3 - w[0].3) % 5_000_000 == 0),
        "{spans:?}"
    );
    // Nothing is left behind.
    assert!(crom_shm::scan_traces(&trace_dir).unwrap().is_empty());
}

// A sensor, a filter and a controller in one process, in that order or in the opposite one.
// Returns, per cycle, what the controller saw: (cycle, the reading it works on).
fn pipeline(t: &TestDomain, forward: bool, cycles: u64) -> (Vec<(u64, u64)>, crom::ChainReport) {
    let (mut sensor, mut filter, mut control) = (t.component("sensor"), t.component("filter"), t.component("control"));
    let mut raw_out = sensor.connect_out_with::<Text>("/raw", crom::Options::with_capacity(64)).unwrap();
    let mut raw_in = filter.connect_in::<Text>("/raw").unwrap();
    let mut filtered_out = filter.connect_out_with::<Text>("/filtered", crom::Options::with_capacity(64)).unwrap();
    let mut filtered_in = control.connect_in::<Text>("/filtered").unwrap();
    let seen = std::cell::RefCell::new(Vec::new());
    let mut sequence = Sequence::new();
    assert!(sequence.is_empty());
    macro_rules! add_sensor {
        () => {
            sequence
                .add(&sensor, &mut raw_out, |ctx, out| out.set(&Text(ctx.number().to_string())).map(|_| ()))
                .unwrap()
        };
    }
    macro_rules! add_filter {
        () => {
            sequence
                .add(&filter, (&mut raw_in, &mut filtered_out), |_, (input, out)| {
                    if let Some(reading) = input.get()? {
                        out.set(reading)?;
                    }
                    Ok(())
                })
                .unwrap()
        };
    }
    macro_rules! add_control {
        () => {
            sequence
                .add(&control, &mut filtered_in, |ctx, input| {
                    if let Some(reading) = input.get()? {
                        seen.borrow_mut().push((ctx.number(), reading.0.parse().unwrap()));
                    }
                    Ok(())
                })
                .unwrap()
        };
    }
    if forward {
        add_sensor!();
        add_filter!();
        add_control!();
    } else {
        add_control!();
        add_filter!();
        add_sensor!();
    }
    assert_eq!(sequence.len(), 3);
    let report = sequence.run(every(2).max_cycles(cycles)).unwrap();
    (seen.into_inner(), report)
}

#[test]
fn components_of_a_sequence_run_in_order_and_data_crosses_it_in_one_cycle() {
    let t = TestDomain::new();
    // Sensor, filter, controller: what the sensor reads in a cycle reaches the controller in it.
    let (seen, report) = pipeline(&t, true, 10);
    assert_eq!(seen, (1..=10).map(|n| (n, n)).collect::<Vec<_>>());
    assert_eq!((report.whole.stop, report.whole.steps), (Stop::MaxCycles, 10));
    let names: Vec<&str> = report.stages.iter().map(|(name, _)| name.as_str()).collect();
    assert_eq!(names, ["/sensor", "/filter", "/control"]);
    // A stage skips nothing of its own (what a loaded machine skips is the sequence's).
    let skipped = report.whole.skipped;
    assert!(report.stages.iter().all(|(_, r)| r.steps == 10 && r.held == 0 && r.skipped <= skipped), "{report:?}");
}

#[test]
fn the_other_order_delays_the_data_one_cycle_per_stage() {
    let t = TestDomain::new();
    // Controller, filter, sensor: each one works on what the next one left the cycle before.
    let (seen, _) = pipeline(&t, false, 10);
    assert_eq!(seen, (3..=10).map(|n| (n, n - 2)).collect::<Vec<_>>());
}

#[test]
fn each_component_of_a_sequence_keeps_its_contracts_and_is_seen_on_its_own() {
    let t = TestDomain::new();
    let domain = Domain::with_dir(7, &t.dir).unwrap();
    let (mut feeder, mut picky, mut slow) = (t.component("feeder"), t.component("picky"), t.component("slow"));
    let mut feed = feeder.connect_out_with::<Text>("/feed", crom::Options::with_capacity(64)).unwrap();
    let mut starving = picky.connect_in::<Text>("/nobody_writes").unwrap();
    starving.set_max_age(Some(Duration::from_millis(100)));
    let mut fed = slow.connect_in::<Text>("/feed").unwrap();
    let observed = std::cell::RefCell::new((Vec::new(), Vec::new()));
    let mut sequence = Sequence::new();
    sequence.add(&feeder, &mut feed, |ctx, out| out.set(&Text(ctx.number().to_string())).map(|_| ())).unwrap();
    sequence.add(&picky, &mut starving, |_, _| panic!("a step ran on an input that breaks its contract")).unwrap();
    sequence
        .add(&slow, &mut fed, |ctx, input| {
            assert_eq!(input.get()?.map(|m| m.0.clone()), Some(ctx.number().to_string()));
            if ctx.number() == 3 {
                // Seen from outside while they run: one line and one trace per component.
                let mut names: Vec<String> =
                    crom_shm::scan_status(&domain.status_dir()).unwrap().into_iter().map(|(_, s)| s.name).collect();
                names.sort();
                observed.borrow_mut().0 = names;
                for (_, mut reader) in crom_shm::scan_traces(&domain.trace_dir()).unwrap() {
                    let owner = reader.owner().to_string();
                    reader.read(|span| {
                        observed.borrow_mut().1.push((owner.clone(), span.name.to_string(), span.start_ns))
                    });
                }
            }
            std::thread::sleep(Duration::from_millis(15));
            Ok(())
        })
        .unwrap();
    let schedule = every(40).deadline(Duration::from_millis(10)).max_cycles(5);
    let report = sequence.run(schedule).unwrap();
    let stage = |name: &str| report.stages.iter().find(|(n, _)| n == name).unwrap().1.clone();
    // The one without data was held every cycle; the others ran every cycle.
    assert_eq!(
        (stage("/feeder").steps, stage("/picky").steps, stage("/picky").held, stage("/slow").steps),
        (5, 0, 5, 5)
    );
    // The deadline counts from the start of the cycle: the slow one ends after it, and so
    // does the sequence; the ones that were done in time did not miss it.
    assert_eq!((stage("/slow").deadline_misses, report.whole.deadline_misses), (5, 5));
    // A cycle a loaded machine starts late is late for the feeder too: never more than for
    // the whole sequence.
    assert!(stage("/feeder").deadline_misses <= report.whole.deadline_misses, "{report:?}");
    assert!(report.whole.max_step >= Duration::from_millis(15));
    let (names, spans) = observed.into_inner();
    assert_eq!(names, ["/feeder", "/picky", "/slow"]);
    // In the traces, the steps of a cycle are in the order of the sequence.
    let feeder: Vec<u64> = spans.iter().filter(|s| s.0 == "/feeder" && s.1 == "step").map(|s| s.2).collect();
    let slow: Vec<u64> = spans.iter().filter(|s| s.0 == "/slow" && s.1 == "step").map(|s| s.2).collect();
    let held = spans.iter().filter(|s| s.0 == "/picky" && s.1 == "held").count();
    assert_eq!((feeder.len(), slow.len(), held), (3, 2, 3), "{spans:?}");
    assert!(feeder[0] < slow[0] && slow[0] < feeder[1] && feeder[1] < slow[1] && slow[1] < feeder[2], "{spans:?}");
    // Nothing is left behind.
    assert!(crom_shm::scan_status(&domain.status_dir()).unwrap().is_empty());
    assert!(crom_shm::scan_traces(&domain.trace_dir()).unwrap().is_empty());
}

#[test]
fn a_sequence_ends_when_a_step_says_so_or_fails() {
    let t = TestDomain::new();
    let (a, b) = (t.component("a"), t.component("b"));
    let ran = std::cell::RefCell::new(Vec::new());
    let mut sequence = Sequence::new();
    sequence
        .add(&a, (), |ctx, _| {
            ran.borrow_mut().push(("a", ctx.number()));
            if ctx.number() == 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    sequence
        .add(&b, (), |ctx, _| {
            ran.borrow_mut().push(("b", ctx.number()));
            Ok(())
        })
        .unwrap();
    let report = sequence.run(every(1)).unwrap();
    // The cycle in which a step asks to stop is finished by everyone.
    assert_eq!(*ran.borrow(), [("a", 1), ("b", 1), ("a", 2), ("b", 2), ("a", 3), ("b", 3)]);
    assert_eq!((report.whole.stop, report.whole.steps), (Stop::Step, 3));

    // An error ends the cycle where it happens: who comes after does not run.
    ran.borrow_mut().clear();
    let mut sequence = Sequence::new();
    sequence
        .add(&a, (), |ctx, _| {
            ran.borrow_mut().push(("a", ctx.number()));
            Ok(())
        })
        .unwrap();
    sequence
        .add(&b, (), |ctx, _| {
            if ctx.number() == 2 {
                return Err(Error::Io(std::io::Error::other("the step failed")));
            }
            Ok(())
        })
        .unwrap();
    sequence
        .add(&a, (), |ctx, _| {
            ran.borrow_mut().push(("again", ctx.number()));
            Ok(())
        })
        .unwrap()
        .cycle("again");
    let result = sequence.run(every(1));
    assert!(matches!(result, Err(Error::Io(_))), "{result:?}");
    assert_eq!(*ran.borrow(), [("a", 1), ("again", 1), ("a", 2)]);

    // A sequence with nothing in it keeps its rate and ends like any other.
    let report = Sequence::new().run(every(1).max_cycles(3)).unwrap();
    assert_eq!((report.whole.steps, report.stages.len()), (3, 0));
}

#[test]
fn a_step_looks_at_its_inputs_it_does_not_wait_for_them() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut input = c.connect_in::<Text>("/chatter").unwrap();
    let mut refused = None;
    let report = c
        .run(every(1).max_cycles(3), &mut input, |ctx, input| {
            if ctx.number() == 1 {
                refused = Some(input.wait(Duration::from_secs(20)));
            }
            // Looking is always allowed, and so is a wait of no time at all.
            assert!(!input.updated()?);
            assert!(!input.wait(Duration::ZERO)?);
            Ok(())
        })
        .unwrap();
    match refused {
        Some(Err(Error::WouldBlock { name, what })) => {
            assert_eq!(name, "/chatter");
            assert!(what.contains("updated()"), "{what}");
        }
        other => panic!("not refused: {other:?}"),
    }
    assert_eq!(report.steps, 3);
    assert!(report.max_step < Duration::from_secs(1), "the step waited: {:?}", report.max_step);
    // Outside a step, an input waits as it says.
    let started = Instant::now();
    assert!(!input.wait(Duration::from_millis(30)).unwrap());
    assert!(started.elapsed() >= Duration::from_millis(30));
}

// Verifies SR-32.
#[test]
fn a_real_time_cycle_takes_the_memory_of_its_outputs_before_it_starts() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let realtime = || every(1).realtime(Realtime::IfPermitted);
    // Nothing says how large its messages can be: the run does not start, and says why.
    let mut free = c.connect_out::<Text>("/free").unwrap();
    let mut ran = 0;
    let result = c.run(realtime().max_cycles(1), &mut free, |_, _| {
        ran += 1;
        Ok(())
    });
    match result {
        Err(Error::Options { topic, reason }) => {
            assert_eq!(topic, "/free");
            assert!(reason.contains("declare its capacity"), "{reason}");
        }
        other => panic!("expected an options error, got {other:?}"),
    }
    assert_eq!(ran, 0);
    // Declared: fixed at it, and a larger message is refused from then on. Bounded:
    // fixed at its largest message, whatever it started with.
    let mut declared = c.connect_out_with::<Text>("/declared", Options::with_capacity(64)).unwrap();
    let mut tiny = c.connect_out_bytes("/tiny", TINY, Options::with_capacity(4)).unwrap();
    let mut input = c.connect_in::<Text>("/declared").unwrap();
    let report = c
        .run(realtime().max_cycles(2), (&mut declared, &mut tiny), |_, (declared, _)| {
            declared.set(&text("from the cycle"))?;
            Ok(())
        })
        .unwrap();
    assert_eq!(report.steps, 2);
    // A bounded string counts four bytes a character (UTF-8): 4 + 4 + 8 * 4 + 1.
    assert_eq!((declared.capacity(), tiny.capacity()), (64, 41));
    assert!(matches!(declared.set(&text(&"x".repeat(100))), Err(Error::TooLarge { .. })));
    assert_eq!(input.get().unwrap(), Some(&text("from the cycle")), "the reader followed the new slot");
    // Its record says it: what the live checks and the tools read.
    let records: Vec<_> = crom_core::endpoint::scan(&Domain::with_dir(7, &t.dir).unwrap().endpoints_dir())
        .unwrap()
        .into_iter()
        .filter_map(|(_, r)| r.ok())
        .filter(|r| r.direction == crom_core::endpoint::Direction::Publisher)
        .map(|r| (r.topic, r.fixed))
        .collect();
    assert!(records.contains(&("/declared".to_string(), true)), "{records:?}");
    assert!(records.contains(&("/free".to_string(), false)), "{records:?}");
    // A cycle that is not real time leaves an output elastic.
    let mut elastic = c.connect_out_with::<Text>("/elastic", Options::with_capacity(16)).unwrap();
    c.run(every(1).max_cycles(1), &mut elastic, |_, _| Ok(())).unwrap();
    elastic.set(&text(&"y".repeat(100))).unwrap();
    assert!(elastic.capacity() >= 100);
}

// Verifies SR-32.
#[test]
fn a_real_time_input_looks_for_new_writers_only_between_cycles() {
    let t = TestDomain::new();
    let mut c = t.component("reader");
    let mut writer_side = t.component("writer");
    let mut late = c.connect_in::<Text>("/late").unwrap();
    let mut ordinary = c.connect_in::<Text>("/late").unwrap();
    late.prepare_realtime().unwrap();
    let mut kept = None;
    let mut inside = None;
    c.run(every(1).max_cycles(1), (), |_, _| {
        let mut out = writer_side.connect_out::<Text>("/late")?;
        out.set(&text("hello"))?;
        kept = Some(out);
        // Inside a cycle a real-time input reads what it had: no look for the writer
        // that just came. An ordinary one looks.
        late.begin_cycle(crom::Time::ZERO)?;
        late.end_cycle();
        inside = Some((late.get()?.cloned(), ordinary.get()?.cloned()));
        Ok(())
    })
    .unwrap();
    assert_eq!(inside, Some((None, Some(text("hello")))));
    // Between cycles it takes it once the discoverer prepared it (D-170), and nothing was
    // missed.
    let start = Instant::now();
    loop {
        late.between_cycles();
        if let Some(got) = late.get().unwrap() {
            assert_eq!(got, &text("hello"));
            break;
        }
        assert!(start.elapsed() < Duration::from_secs(5), "never found the writer");
        std::thread::sleep(Duration::from_millis(1));
    }
    drop(kept);
}

// Verifies SR-32.
#[test]
fn a_real_time_run_never_misses_what_a_growing_writer_publishes() {
    let t = TestDomain::new();
    let mut c = t.component("reader");
    let mut writer_side = t.component("writer");
    let mut input = c.connect_in::<Text>("/news").unwrap();
    let mut out = writer_side.connect_out_with::<Text>("/news", Options::with_capacity(16)).unwrap();
    let long = "a message much longer than sixteen bytes".to_string();
    let mut got = Vec::new();
    let mut cycle = 0;
    c.run(every(20).max_cycles(4).realtime(Realtime::IfPermitted), &mut input, |_, input| {
        cycle += 1;
        if cycle == 2 {
            // The writer grows in the middle of the run: a new slot, found between cycles.
            out.set(&text("short"))?;
            out.set(&text(&long))?;
        }
        got.push(input.get()?.map(|m| m.0.clone()));
        Ok(())
    })
    .unwrap();
    // Found between cycles: the cycle after it grew already reads from the new slot.
    assert_eq!(got, [None, None, Some(long.clone()), Some(long)]);
}

#[test]
fn a_drain_in_a_step_gets_what_arrived_between_cycles() {
    // The picture of the cycle and a drain are two readings: the one does not take from
    // the other.
    let t = TestDomain::new();
    let mut c = t.component("reader");
    let mut writer_side = t.component("writer");
    let mut kept = c.connect_in::<Text>("/kept").unwrap();
    let mut plain = c.connect_in::<Text>("/plain").unwrap();
    let mut with_history =
        writer_side.connect_out_with::<Text>("/kept", Options { history: 8, ..Options::default() }).unwrap();
    let mut latest_only = writer_side.connect_out::<Text>("/plain").unwrap();
    let (mut drained, mut pictured) = (Vec::new(), Vec::new());
    let mut cycle = 0;
    c.run(every(10).max_cycles(3), (&mut kept, &mut plain), |_, (kept, plain)| {
        cycle += 1;
        pictured.push((kept.get()?.cloned(), plain.get()?.cloned()));
        kept.drain(|m, _| drained.push(m.0.clone()))?;
        plain.drain(|m, _| drained.push(m.0.clone()))?;
        if cycle == 1 {
            // Between this cycle and the next.
            with_history.set(&text("one"))?;
            with_history.set(&text("two"))?;
            latest_only.set(&text("only"))?;
        }
        Ok(())
    })
    .unwrap();
    assert_eq!(drained, ["one", "two", "only"]);
    assert_eq!(pictured[1], (Some(text("two")), Some(text("only"))));
    // And outside a cycle, a drain after a get still brings what the get read.
    with_history.set(&text("three")).unwrap();
    assert_eq!(kept.get().unwrap(), Some(&text("three")));
    let mut after = Vec::new();
    kept.drain(|m, _| after.push(m.0.clone())).unwrap();
    assert_eq!(after, ["three"]);
    assert_eq!(kept.drain(|_, _| panic!("handed out twice")).unwrap(), 0);
}

// Verifies SR-31.
#[test]
fn a_stage_of_a_real_time_sequence_finds_a_writer_that_comes_later() {
    // The sequence waits for all its stages: what their inputs do between cycles (look for
    // new writers, in real time only then) happens in its wait.
    let t = TestDomain::new();
    let (feeder, mut reader) = (t.component("feeder"), t.component("reader"));
    let mut late_writer = t.component("late_writer");
    let mut pose = reader.connect_in::<Text>("/late_pose").unwrap();
    pose.set_max_age(Some(Duration::from_millis(200)));
    let writer = std::cell::RefCell::new(None);
    let ran = std::cell::Cell::new(0u32);
    let mut sequence = Sequence::new();
    sequence
        .add(&feeder, (), |ctx, _| {
            // The writer appears while the sequence already runs.
            if ctx.number() == 3 {
                *writer.borrow_mut() = Some(late_writer.connect_out::<Text>("/late_pose")?);
            }
            if let Some(out) = writer.borrow_mut().as_mut() {
                out.set(&text("here"))?;
            }
            Ok(())
        })
        .unwrap();
    sequence
        .add(&reader, &mut pose, |_, pose| {
            assert_eq!(pose.get()?, Some(&text("here")), "a step ran without a fresh pose");
            ran.set(ran.get() + 1);
            Ok(())
        })
        .unwrap();
    sequence.run(every(10).max_cycles(20).realtime(Realtime::IfPermitted)).unwrap();
    assert!(ran.get() >= 10, "the stage ran {} times of 20: it never found the writer", ran.get());
}

// A port whose bookkeeping between cycles takes longer than half the period.
struct Slow {
    looks: Arc<std::sync::atomic::AtomicU32>,
}

impl Port for Slow {
    fn begin_cycle(&mut self, _now: crom::Time) -> Result<crom::PortState, crom::Error> {
        Ok(crom::PortState::Ready)
    }

    fn end_cycle(&mut self) {}

    fn port_topic(&self) -> &str {
        "/slow"
    }

    fn between_cycles(&mut self) {
        self.looks.fetch_add(1, Ordering::SeqCst);
        std::thread::sleep(Duration::from_millis(4));
    }
}

// Verifies SR-31.
#[test]
fn the_bookkeeping_between_cycles_is_done_once_in_every_wait() {
    // What a port does between cycles is cheap since the discoverer finds the writers
    // (D-170): no admission by cost, once per wait, whatever it takes.
    let looks = Arc::new(std::sync::atomic::AtomicU32::new(0));
    let mut port = Slow { looks: looks.clone() };
    let mut cycle = crom::Cycle::new(every(5).max_cycles(100)).unwrap();
    let mut steps = 0u32;
    loop {
        match cycle.begin(&mut port).unwrap() {
            crom::Begin::Step(_) => {
                steps += 1;
                cycle.end(&mut port);
            }
            crom::Begin::Stop(_) => break,
            _ => {}
        }
    }
    let looks = looks.load(Ordering::SeqCst);
    assert!(looks + 1 >= steps && looks <= steps + 1, "{looks} looks for {steps} cycles");
}

// Verifies SR-31.
#[test]
fn a_real_time_sequence_finds_a_writer_that_comes_after_it_started() {
    // A stage whose input has a freshness contract, in a sequence in real time: the input
    // looks for writers only between cycles. A writer that comes once the sequence runs
    // (in EasyNav, another component of the process) must be found, and the stage run.
    let t = TestDomain::new();
    let mut reader = t.component("controller");
    let mut writer = t.component("localizer");
    let mut input = reader.connect_in::<Text>("/pose").unwrap();
    input.set_max_age(Some(Duration::from_millis(500)));
    let stepped = AtomicBool::new(false);
    std::thread::scope(|s| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stepped.store(true, Ordering::SeqCst));
        let feeder = s.spawn(|| {
            // Once the sequence runs.
            std::thread::sleep(Duration::from_millis(300));
            let mut out = writer.connect_out::<Text>("/pose").unwrap();
            for n in 0..200 {
                out.set(&text(&n.to_string())).unwrap();
                std::thread::sleep(Duration::from_millis(10));
            }
        });
        let mut sequence = Sequence::new();
        sequence
            .add(&reader, &mut input, |ctx, input| {
                assert!(input.get()?.is_some());
                stepped.store(true, Ordering::SeqCst);
                ctx.stop();
                Ok(())
            })
            .unwrap();
        let report = sequence.run(every(5).realtime(Realtime::IfPermitted).max_cycles(600)).unwrap();
        feeder.join().unwrap();
        assert!(stepped.load(Ordering::SeqCst), "the writer was never found: {report:?}");
    });
}

// Verifies SR-32.
#[test]
fn a_real_time_input_keeps_up_with_two_writers_whose_memory_grows() {
    // What the controller of EasyNav sees: its pose comes from two writers of the localizer
    // (one fast, one slow), both started after the sequence, with messages that grow (their
    // slots are made again larger). In real time the input looks for writers only between
    // cycles; it must still follow both, and its contract hold.
    let t = TestDomain::new();
    let reader = t.component("controller");
    let mut localizer = t.component("localizer");
    let mut input = {
        let mut r = t.component("controller_inputs");
        let mut i = r.connect_in::<Text>("/pose").unwrap();
        i.set_max_age(Some(Duration::from_millis(200)));
        std::mem::forget(r);
        i
    };
    let stop = AtomicBool::new(false);
    let steps = std::sync::atomic::AtomicU32::new(0);
    std::thread::scope(|s| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        let feeder = s.spawn(|| {
            std::thread::sleep(Duration::from_millis(200));
            let mut fast = localizer.connect_out::<Text>("/pose").unwrap();
            let mut slow = localizer.connect_out::<Text>("/pose").unwrap();
            let mut n = 0usize;
            while !stop.load(Ordering::SeqCst) {
                n += 1;
                // Longer and longer: the slots are made again, larger.
                fast.set(&text(&"x".repeat(n % 3000))).unwrap();
                if n % 10 == 0 {
                    slow.set(&text(&"y".repeat(n % 5000))).unwrap();
                }
                std::thread::sleep(Duration::from_millis(5));
            }
        });
        let mut sequence = Sequence::new();
        sequence
            .add(&reader, &mut input, |ctx, input| {
                assert!(input.get()?.is_some());
                if steps.fetch_add(1, Ordering::SeqCst) >= 200 {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap();
        let report = sequence.run(every(5).realtime(Realtime::IfPermitted).max_cycles(1200)).unwrap();
        stop.store(true, Ordering::SeqCst);
        feeder.join().unwrap();
        assert!(steps.load(Ordering::SeqCst) > 200, "held: {report:?}");
    });
}

// The cause the page of status of the cycles of `component` says now.
fn causes(t: &TestDomain) -> Vec<String> {
    let status = Domain::with_dir(7, &t.dir).unwrap().status_dir();
    crom_shm::scan_status(&status).unwrap().into_iter().map(|(_, i)| i.cause).collect()
}

// Verifies SR-28.
#[test]
fn a_step_that_does_not_end_is_said_and_its_cause_is_seen() {
    let t = TestDomain::new();
    let mut c = t.component("slow");
    let ms = Duration::from_millis;
    // Zero makes no sense.
    let refused = c.run(every(10).on_stuck(Duration::ZERO, crom::Stuck::Warn).max_cycles(1), (), |_, _| Ok(()));
    assert!(matches!(&refused, Err(Error::Cycle { reason, .. }) if reason.contains("on_stuck")), "{refused:?}");
    let seen: std::sync::Mutex<Vec<String>> = std::sync::Mutex::default();
    std::thread::scope(|scope| {
        let watcher = scope.spawn(|| {
            // While the second step goes on, the cause appears; once it ended, it goes.
            let until = Instant::now() + Duration::from_secs(5);
            while Instant::now() < until {
                let now = causes(&t);
                if now.iter().any(|c| c.starts_with("stuck in its step for")) {
                    seen.lock().unwrap().push("stuck".into());
                }
                std::thread::sleep(ms(20));
            }
        });
        let report = c
            .run(every(20).on_stuck(ms(300), crom::Stuck::Warn).max_cycles(3), (), |ctx, _| {
                if ctx.number() == 2 {
                    std::thread::sleep(ms(900));
                }
                Ok(())
            })
            .unwrap();
        assert_eq!(report.steps, 3);
        watcher.join().unwrap();
    });
    assert!(!seen.lock().unwrap().is_empty(), "the cause was never seen");
}

// Verifies SR-28.
#[test]
fn a_long_step_within_what_it_may_take_says_nothing() {
    let t = TestDomain::new();
    let mut c = t.component("patient");
    let ms = Duration::from_millis;
    let (mut stuck, mut longest) = (false, Duration::ZERO);
    c.run(every(20).on_stuck(ms(800), crom::Stuck::Warn).max_cycles(3), (), |_, _| {
        let started = Instant::now();
        std::thread::sleep(ms(150));
        stuck |= causes(&t).iter().any(|c| c.starts_with("stuck"));
        longest = longest.max(started.elapsed());
        Ok(())
    })
    .unwrap();
    // Said stuck only past 800 ms: a loaded machine may stretch a step that far, then it is.
    assert!(!stuck || longest >= ms(800), "said stuck after {longest:?}");
}

// The process a stuck step ends: the test binary run again for this test, which does
// nothing unless told to.
#[test]
fn child_stuck_for_ever() {
    let Ok(dir) = std::env::var("CROM_TEST_STUCK_DIR") else { return };
    let domain = Domain::with_dir(5, std::path::Path::new(&dir)).unwrap();
    let mut c = Component::builder("frozen").domain(domain).interfaces(MemorySource::new()).build().unwrap();
    let _ = c.run(every(10).on_stuck(Duration::from_millis(200), crom::Stuck::Exit), (), |_, _| {
        std::thread::sleep(Duration::from_secs(30));
        Ok(())
    });
    unreachable!("the step never ends");
}

// Verifies SR-28.
#[test]
fn a_stuck_step_that_says_exit_ends_its_process() {
    let t = TestDomain::new();
    std::fs::create_dir_all(&t.dir).unwrap();
    let started = Instant::now();
    let out = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "child_stuck_for_ever", "--test-threads=1", "--nocapture"])
        .env("CROM_TEST_STUCK_DIR", &t.dir)
        .output()
        .unwrap();
    let said = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(crom::STUCK_EXIT), "{said}");
    assert!(said.contains("[/frozen]: stuck in its step for") && said.contains("the process ends (70)"), "{said}");
    // Soon after it was stuck, not when its step would have ended.
    assert!(started.elapsed() < Duration::from_secs(10), "{:?}", started.elapsed());
}

// The thread of /proc/self/task named `name`: its status and the fields of its stat after
// the name.
fn task(name: &str) -> Option<(String, Vec<String>)> {
    for entry in std::fs::read_dir("/proc/self/task").ok()?.flatten() {
        let dir = entry.path();
        if std::fs::read_to_string(dir.join("comm")).ok()?.trim() == name {
            let status = std::fs::read_to_string(dir.join("status")).ok()?;
            let stat = std::fs::read_to_string(dir.join("stat")).ok()?;
            let fields = stat[stat.rfind(')')? + 1..].split_whitespace().map(String::from).collect();
            return Some((status, fields));
        }
    }
    None
}

fn status_field(status: &str, key: &str) -> String {
    status.lines().find_map(|l| l.strip_prefix(key)).map(|v| v.trim().to_string()).unwrap_or_default()
}

// Only as a child of the test below: a component made on a thread tied to processor 0 (in
// real time too, where the system allows it), and no cycles.
#[test]
fn child_component_made_on_a_pinned_thread() {
    let Ok(dir) = std::env::var("CROM_TEST_WATCH_DIR") else { return };
    let mine = status_field(&std::fs::read_to_string("/proc/self/status").unwrap(), "Cpus_allowed_list:");
    std::thread::spawn(move || {
        let rt = crom_shm::rt::RealTime::enter(10, Some(0));
        let _pinned = if rt.is_err() { Some(crom_shm::rt::Pinned::enter(0).unwrap()) } else { None };
        let domain = Domain::with_dir(6, std::path::Path::new(&dir)).unwrap();
        let _c = Component::builder("maker").domain(domain).interfaces(MemorySource::new()).build().unwrap();
        // Time to free itself and to start waiting.
        std::thread::sleep(Duration::from_millis(300));
        let (status, stat) = task("crom-watch").expect("the watch is born with the component");
        let switches = |s: &str| status_field(s, "voluntary_ctxt_switches:").parse::<u64>().unwrap();
        let before = switches(&status);
        std::thread::sleep(Duration::from_secs(1));
        let after = switches(&task("crom-watch").unwrap().0);
        // Field 41 of stat, the policy: 38 after the name.
        println!(
            "WATCH rt={} cpus={} mine={} policy={} wakes={}",
            rt.is_ok(),
            status_field(&status, "Cpus_allowed_list:"),
            mine,
            stat[38],
            after - before
        );
    })
    .join()
    .unwrap();
}

// Verifies SR-28.
#[test]
fn the_watch_keeps_nothing_of_the_thread_that_made_it_and_sleeps_without_cycles() {
    let t = TestDomain::new();
    std::fs::create_dir_all(&t.dir).unwrap();
    let out = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "child_component_made_on_a_pinned_thread", "--test-threads=1", "--nocapture"])
        .env("CROM_TEST_WATCH_DIR", &t.dir)
        .output()
        .unwrap();
    let said = format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr));
    assert!(out.status.success(), "{said}");
    let line = said.lines().find_map(|l| l.find("WATCH ").map(|at| &l[at..])).unwrap_or_else(|| panic!("{said}"));
    let field = |k: &str| line.split_whitespace().find_map(|w| w.strip_prefix(k)).unwrap().to_string();
    // On every processor of the process, not on processor 0 alone; ordinary scheduling (0).
    assert_eq!(field("cpus="), field("mine="), "{line}");
    assert_eq!(field("policy="), "0", "{line}");
    // Nothing to look at: it does not wake.
    assert_eq!(field("wakes="), "0", "{line}");
}

// A clock driven by a simulator that does not wait for the cycles (not lockstep): the
// cycles follow it as they follow the system's.
// Verifies SR-27.
#[test]
fn cycles_follow_a_simulated_clock_that_does_not_wait_for_them() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    std::fs::create_dir_all(&t.dir).unwrap();
    let source = crom_shm::ClockWriter::claim(&t.dir, crom_shm::ClockSource::Simulation, 1_000_000_000_000, 1.0)
        .unwrap()
        .unwrap();
    let report = c.run(every(2).max_cycles(3), (), |_, ()| Ok(())).unwrap();
    assert_eq!((report.stop, report.steps), (Stop::MaxCycles, 3));
    drop(source);
}

// A daemon that goes while the component is not at work: nothing to take out of work.
// Verifies SR-33.
#[test]
fn a_daemon_lost_while_not_at_work_takes_nothing_out() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    std::fs::create_dir_all(&t.dir).unwrap();
    let watch = Arc::new(crom_shm::lifeline::Watch::create(&t.dir).unwrap());
    let (beats, beating) = (watch.clone(), Arc::new(AtomicBool::new(true)));
    let on = beating.clone();
    let beater = std::thread::spawn(move || {
        while on.load(Ordering::SeqCst) {
            beats.beat();
            std::thread::sleep(Duration::from_millis(50));
        }
    });
    let domain = Domain::with_dir(7, &t.dir).unwrap();
    let ender = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(400));
        beating.store(false, Ordering::SeqCst);
        // Lost a second after its last beat and half a second more, seen by a look that an
        // inactive component makes once a second: then ended by hand.
        std::thread::sleep(Duration::from_millis(5000));
        crom::manage::transition(&domain, "/node", crom::Transition::Shutdown, Duration::from_secs(3)).unwrap();
    });
    c.start_in(crom::State::Inactive);
    c.on_transition(|_| Ok(()));
    let schedule = every(10).on_daemon_lost(Miss::Stop, Duration::from_millis(500));
    let report = c.run(schedule, (), |_, ()| Ok(())).unwrap();
    assert_eq!(report.stop, Stop::Finalized, "not stopped for the daemon: {report:?}");
    ender.join().unwrap();
    beater.join().unwrap();
}

// A stage of a sequence whose component is shut down sits out for good; the others go on.
// Verifies SR-38.
#[test]
fn a_stage_whose_component_is_shut_down_sits_out_and_the_others_go_on() {
    let t = TestDomain::new();
    let (mut a, b) = (t.component("first"), t.component("second"));
    let mut out = a.connect_out::<Text>("/s").unwrap();
    // The steps of the second, as they were when its shutdown was answered; the first goes on
    // a hundred cycles after that (at most 10 s).
    let (second, at_answer) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(u64::MAX)));
    let mut sequence = Sequence::new();
    {
        let at_answer = at_answer.clone();
        let mut after = 0u32;
        sequence
            .add(&a, &mut out, move |ctx, out| {
                out.set(&text("x"))?;
                after += u32::from(at_answer.load(Ordering::SeqCst) != u64::MAX);
                if after > 100 || ctx.number() > 5000 {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap();
    }
    {
        let second = second.clone();
        sequence
            .add(&b, (), move |_, ()| {
                second.fetch_add(1, Ordering::SeqCst);
                Ok(())
            })
            .unwrap();
    }
    let domain = Domain::with_dir(7, &t.dir).unwrap();
    let ender = {
        let (second, at_answer) = (second.clone(), at_answer.clone());
        std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(100));
            crom::manage::transition(&domain, "/second", crom::Transition::Shutdown, Duration::from_secs(3)).unwrap();
            at_answer.store(second.load(Ordering::SeqCst), Ordering::SeqCst);
        })
    };
    let report = sequence.run(every(2)).unwrap();
    ender.join().unwrap();
    let steps = |stage: &str| report.stages.iter().find(|(name, _)| name == stage).unwrap().1.steps;
    // The first went on a hundred cycles more; the second ran no step after it was shut down.
    assert!(steps("/first") > 100, "{report:?}");
    assert_eq!(steps("/second"), at_answer.load(Ordering::SeqCst), "it stopped when it was shut down: {report:?}");
    drop(a);
}

// Two inputs without data: the cycle is held for the first, and named by it once.
// Verifies SR-25.
#[test]
fn of_two_stale_inputs_the_first_is_named() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut one = c.connect_in::<Text>("/one").unwrap();
    let mut two = c.connect_in::<Text>("/two").unwrap();
    one.set_max_age(Some(Duration::from_millis(5)));
    two.set_max_age(Some(Duration::from_millis(5)));
    let report = c.run(every(2).on_stale(Miss::Stop, 3).max_cycles(100), (&mut one, &mut two), |_, _| Ok(())).unwrap();
    assert_eq!((report.stop, report.held), (Stop::Stale, 3));
}

// A writer of another type on the topic of an input: the cycle says so, it does not read.
// Verifies SR-11.
#[test]
fn a_writer_of_another_type_ends_the_run_of_who_reads_it() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut input = c.connect_in::<Text>("/mixed").unwrap();
    let mut other = t.component("other");
    let mut wrong = other.connect_out_dyn("/mixed", TINY, Options::default()).unwrap();
    wrong.set(&crom::Value::Struct(vec![crom::Value::String("x".into())])).unwrap();
    let result = c.run(every(2).max_cycles(10), &mut input, |_, _| Ok(()));
    assert!(result.is_err(), "{result:?}");
}

// Without the services of ROS 2 for its life cycle, a component still obeys from outside.
// Verifies SR-38.
#[test]
fn without_life_cycle_services_a_component_still_obeys_from_outside() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let domain = Domain::with_dir(7, &t.dir).unwrap();
    let ender = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(100));
        crom::manage::transition(&domain, "/node", crom::Transition::Shutdown, Duration::from_secs(3)).unwrap();
    });
    c.on_transition(|_| Ok(()));
    let schedule = every(2).lifecycle_services(false).max_cycles(5000);
    let report = c.run(schedule, (), |_, ()| Ok(())).unwrap();
    ender.join().unwrap();
    assert_eq!(report.stop, Stop::Finalized);
}

// An output that is fixed already keeps its memory when a real-time cycle prepares it.
// Verifies SR-32.
#[test]
fn a_fixed_output_is_kept_as_it_is_by_a_real_time_cycle() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut out = c.connect_out_with::<Text>("/fixed", Options::with_capacity(64).fixed()).unwrap();
    let schedule = every(2).realtime(Realtime::IfPermitted).max_cycles(3);
    let report = c.run(schedule, &mut out, |_, out| out.set(&text("x")).map(|_| ())).unwrap();
    assert_eq!((report.stop, report.steps), (Stop::MaxCycles, 3));
}

// A component not at work under a simulated clock that does not wait for the cycles: it
// waits on the wall, and does what it is asked.
// Verifies SR-27.
#[test]
fn a_component_not_at_work_under_a_simulated_clock_waits_and_obeys() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    std::fs::create_dir_all(&t.dir).unwrap();
    let source = crom_shm::ClockWriter::claim(&t.dir, crom_shm::ClockSource::Simulation, 1_000_000_000_000, 1.0)
        .unwrap()
        .unwrap();
    let domain = Domain::with_dir(7, &t.dir).unwrap();
    let ender = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(200));
        crom::manage::transition(&domain, "/node", crom::Transition::Shutdown, Duration::from_secs(3)).unwrap();
    });
    c.start_in(crom::State::Inactive);
    c.on_transition(|_| Ok(()));
    let report = c.run(every(10), (), |_, ()| Ok(())).unwrap();
    ender.join().unwrap();
    assert_eq!((report.stop, report.steps), (Stop::Finalized, 0));
    drop(source);
}

// A writer that comes while a real-time run reads its topic is read within one change of the
// discoverer of the process (D-170): a few cycles, not a second.
// Verifies SR-32.
#[test]
fn a_new_writer_of_a_real_time_input_is_read_within_one_change_of_the_discoverer() {
    let t = TestDomain::new();
    let mut c = t.component("reader");
    let mut writer_side = t.component("writer");
    let mut input = c.connect_in::<Text>("/arrives").unwrap();
    let fixed = Options { fixed: true, ..Options::with_capacity(64) };
    let mut out = None;
    let (mut came, mut read) = (None, None);
    let mut cycle = 0u32;
    // Until it is read (at most 10 s): the discoverer runs no real time, so how soon is the
    // machine's; read at all, and only after it came, is what holds (16.18).
    c.run(every(2).realtime(Realtime::IfPermitted), &mut input, |ctx, input| {
        cycle += 1;
        if cycle == 20 {
            let mut o = writer_side.connect_out_with::<Text>("/arrives", fixed)?;
            o.set(&text("here"))?;
            out = Some(o);
            came = Some(Instant::now());
        }
        if read.is_none() && input.get()?.is_some() {
            read = Some((cycle, Instant::now()));
        }
        if read.is_some() || cycle >= 5000 {
            ctx.stop();
        }
        Ok(())
    })
    .unwrap();
    let (at, when) = read.expect("the writer that came was never read");
    let after = when - came.unwrap();
    assert!(at > 20, "read at cycle {at}, {after:?} after it came");
    drop(out);
}

// A real-time input whose writer gives it no help (an elastic writer) reads it in a bounded
// number of tries, whatever its cycles require, and says so; one that asks for wait-free reads
// refuses it: its run does not start (D-177).
// Verifies SR-32.
#[test]
fn a_writer_without_help_of_a_real_time_input_is_read_bounded_and_refused_when_wait_free_is_asked() {
    let t = TestDomain::new();
    let mut writer_side = t.component("writer");
    let mut elastic = writer_side.connect_out::<Text>("/elastic").unwrap();
    elastic.set(&text("grows")).unwrap();
    let mut c = t.component("reader");
    let mut input = c.connect_in_with::<Text>("/elastic", Options::default().wait_free()).unwrap();
    let refused = c.run(every(5).max_cycles(3).realtime(Realtime::IfPermitted), &mut input, |_, _| Ok(()));
    match refused {
        Err(Error::Options { topic, reason }) => {
            assert_eq!(topic, "/elastic");
            assert!(reason.contains("gives it no help"), "{reason}");
        }
        other => panic!("not refused: {other:?}"),
    }
    // Not asked: it runs, and reads it.
    let mut c = t.component("lenient");
    let mut input = c.connect_in::<Text>("/elastic").unwrap();
    let mut got = None;
    c.run(every(5).max_cycles(3).realtime(Realtime::IfPermitted), &mut input, |_, input| {
        got = input.get()?.cloned();
        Ok(())
    })
    .unwrap();
    assert_eq!(got, Some(text("grows")));
    assert_eq!(input.busy(), 0);
}
