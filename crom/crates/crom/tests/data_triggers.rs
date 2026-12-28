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

//! Triggers by data (D-156): the core raises them when new data comes on their topics, and
//! the sequence wakes up for the stages that listen to them, between its cycles; its clock
//! keeps its place, the other stages wait for it, and at_most bounds the runs for data.

use crom::{Component, DataTrigger, Domain, Message, MessageError, Schedule, Sequence};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const TEXT: &str = "test_msgs/msg/Text";

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-data-trigger-test-{}-{}",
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
            Some(text) => Ok(Text(String::from_utf8_lossy(text).into_owned())),
            None => Err(MessageError("truncated string".into())),
        }
    }
}

fn every(ms: u64) -> Schedule {
    Schedule::every(Duration::from_millis(ms)).handle_signals(false)
}

// Whether this machine lets a thread run real time. A latency or a rate is promised only to
// real-time cycles: without it a test asserts only what holds on any load (16, timing rule).
fn realtime() -> bool {
    std::thread::spawn(|| crom_shm::rt::RealTime::enter(1, None).is_ok()).join().unwrap()
}

// A writer of `topic` in a thread of its own, publishing at the instants `at` after it
// starts (once its slot exists), and saying when each publication was made.
struct Publisher {
    done: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
    published: Arc<Mutex<Vec<Instant>>>,
}

impl Publisher {
    fn start(t: &TestDomain, name: &str, topic: &str, delay: Duration, at: Vec<Duration>) -> Publisher {
        let mut component = t.component(name);
        let topic = topic.to_string();
        let done = Arc::new(AtomicBool::new(false));
        let published = Arc::new(Mutex::new(Vec::new()));
        let (d, p) = (done.clone(), published.clone());
        let thread = std::thread::spawn(move || {
            // Real time where the machine permits it: its publications come when it says.
            let _rt = crom_shm::rt::RealTime::enter(20, None).ok();
            let mut out = component.connect_out::<Text>(&topic).unwrap();
            std::thread::sleep(delay);
            let start = Instant::now();
            for when in at {
                if d.load(Ordering::SeqCst) {
                    return;
                }
                std::thread::sleep((start + when).saturating_duration_since(Instant::now()));
                // Noted before it is published: whoever reads it runs after this instant.
                p.lock().unwrap().push(Instant::now());
                out.set(&Text("x".into())).unwrap();
            }
            while !d.load(Ordering::SeqCst) {
                std::thread::sleep(Duration::from_millis(5));
            }
        });
        Publisher { done, thread: Some(thread), published }
    }

    fn times(&self) -> Vec<Instant> {
        self.published.lock().unwrap().clone()
    }
}

impl Drop for Publisher {
    fn drop(&mut self) {
        self.done.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

#[test]
fn a_stage_on_data_runs_as_soon_as_it_comes_and_the_clock_keeps_its_place() {
    let t = TestDomain::new();
    // Publications at odd instants, between the cycles of a sequence of 10 Hz.
    let at: Vec<Duration> = [130, 270, 460, 610, 880].iter().map(|ms| Duration::from_millis(*ms)).collect();
    let publisher = Publisher::start(&t, "lidar", "/scan", Duration::from_millis(200), at);
    let (clock, perception) = (t.component("clock"), t.component("perception"));
    let mut sequence = Sequence::new();
    let scans = sequence.trigger_on("scans", &["/scan"]).unwrap();
    let ticks = Arc::new(Mutex::new(Vec::new()));
    let runs = Arc::new(Mutex::new(Vec::new()));
    let (k, r, s) = (ticks.clone(), runs.clone(), scans.clone());
    // A stage by the clock only, and one on data (no rate of its own: also in every cycle).
    sequence
        .add(&clock, (), move |_, ()| {
            k.lock().unwrap().push(Instant::now());
            Ok(())
        })
        .unwrap();
    sequence
        .add(&perception, (), move |_, ()| {
            r.lock().unwrap().push((Instant::now(), s.fired(), s.has_new(0), s.has_new("/scan"), s.has_new(3)));
            Ok(())
        })
        .unwrap()
        .on(&scans)
        .at_most(100.0);
    let rt = realtime();
    let report = sequence.run(every(100).max_cycles(15).realtime(crom::Realtime::IfPermitted)).unwrap();
    let published = publisher.times();
    drop(publisher);
    let (ticks, runs) = (ticks.lock().unwrap().clone(), runs.lock().unwrap().clone());
    // The clock: 15 cycles, whatever data came in between.
    assert_eq!(ticks.len(), 15, "{ticks:?}");
    // Each publication made while the run went on is seen by a run for data after it.
    for p in published.iter().filter(|p| **p < ticks[14]) {
        let seen = runs.iter().find(|(when, fired, ..)| *fired && when >= p).map(|(when, ..)| *when - *p);
        let seen = seen.unwrap_or_else(|| panic!("a publication never seen: {runs:?}"));
        // In real time: soon, not at the next cycle of the clock (up to 100 ms later), and the
        // clock a period apart.
        assert!(!rt || seen < Duration::from_millis(30), "seen {seen:?} after it was published");
    }
    if rt {
        assert_eq!(published.len(), 5, "the publisher ran: {published:?}");
        for pair in ticks.windows(2) {
            let gap = pair[1] - pair[0];
            assert!(gap > Duration::from_millis(70) && gap < Duration::from_millis(130), "{gap:?}");
        }
    }
    // Runs for data say so; those of the clock without data do not. A topic of another place
    // has nothing.
    assert!(runs.iter().all(|(_, fired, first, named, other)| fired == first && first == named && !other));
    assert!(runs.iter().any(|(_, fired, ..)| !fired));
    assert_eq!(report.stages[1].1.steps as usize, runs.len());
    assert!(!rt || runs.len() >= 15 + 5 - 1, "clock runs and runs for data: {}", runs.len());
}

#[test]
fn two_topics_say_which_brought_data_and_a_stage_that_does_not_listen_waits_for_the_clock() {
    let t = TestDomain::new();
    let odom = Publisher::start(&t, "odom", "/odom", Duration::from_millis(150), vec![Duration::from_millis(120)]);
    let imu = Publisher::start(&t, "imu", "/imu", Duration::from_millis(150), vec![Duration::from_millis(320)]);
    let (other, listener) = (t.component("other"), t.component("listener"));
    let mut sequence = Sequence::new();
    let data: DataTrigger = sequence.trigger_on("motion", &["/odom", "/imu"]).unwrap();
    assert_eq!((data.name(), data.topics().len()), ("motion", 2));
    let seen = Arc::new(Mutex::new(Vec::new()));
    let others = Arc::new(AtomicU64::new(0));
    let (s, d, o) = (seen.clone(), data.clone(), others.clone());
    sequence
        .add(&other, (), move |_, ()| {
            o.fetch_add(1, Ordering::SeqCst);
            Ok(())
        })
        .unwrap();
    sequence
        .add(&listener, (), move |_, ()| {
            if d.fired() {
                s.lock().unwrap().push((d.has_new("/odom"), d.has_new("/imu"), d.has_new("/nowhere")));
            }
            Ok(())
        })
        .unwrap()
        .every(Duration::from_secs(3600))
        .on(&data);
    let report = sequence.run(every(200).max_cycles(5)).unwrap();
    drop((odom, imu));
    let seen = seen.lock().unwrap().clone();
    assert!(seen.contains(&(true, false, false)), "{seen:?}");
    assert!(seen.contains(&(false, true, false)), "{seen:?}");
    // The stage that does not listen ran by the clock only: the cycles of the sequence.
    assert_eq!(others.load(Ordering::SeqCst), 5);
    assert_eq!(report.stages[0].1.steps, 5);
}

#[test]
fn at_most_bounds_the_runs_for_data_and_none_is_lost() {
    let t = TestDomain::new();
    // 200 publications a second for half a second, on a stage on data at most 20 times a second.
    let at: Vec<Duration> = (0..100).map(|i| Duration::from_millis(5 * i)).collect();
    let fast = Publisher::start(&t, "fast", "/fast", Duration::from_millis(100), at);
    let stage = t.component("stage");
    let mut sequence = Sequence::new();
    let data = sequence.trigger_on("fast", &["/fast"]).unwrap();
    let fired = Arc::new(AtomicU64::new(0));
    let f = fired.clone();
    let d = data.clone();
    sequence
        .add(&stage, (), move |_, ()| {
            if d.fired() {
                f.fetch_add(1, Ordering::SeqCst);
            }
            Ok(())
        })
        .unwrap()
        .every(Duration::from_secs(3600))
        .on(&data)
        .at_most(20.0);
    sequence.run(every(250).max_cycles(4)).unwrap();
    drop(fast);
    // About 20 a second for the time data came (0.6 s): bounded, and not none.
    let n = fired.load(Ordering::SeqCst);
    assert!((3..=16).contains(&n), "{n} runs for data");
}

#[test]
fn on_new_data_watches_the_inputs_of_the_stage_and_a_writer_that_comes_later() {
    let t = TestDomain::new();
    let mut stage = t.component("stage");
    let mut input = stage.connect_in::<Text>("/late").unwrap();
    // Its writer comes after the sequence started: followed from the change of the domain.
    let late = Publisher::start(&t, "late", "/late", Duration::from_millis(300), vec![Duration::from_millis(200)]);
    let mut sequence = Sequence::new();
    let got = Arc::new(Mutex::new(Vec::new()));
    let g = got.clone();
    sequence
        .add(&stage, &mut input, move |_, input| {
            if input.updated()? {
                g.lock().unwrap().push(Instant::now());
            }
            Ok(())
        })
        .unwrap()
        .every(Duration::from_secs(3600))
        .on_new_data();
    let rt = realtime();
    sequence.run(every(250).max_cycles(5).realtime(crom::Realtime::IfPermitted)).unwrap();
    let published = late.times();
    drop(late);
    let got = got.lock().unwrap().clone();
    assert_eq!(published.len(), 1);
    let after = got.iter().find(|g| **g >= published[0]).map(|g| *g - published[0]);
    // Seen; in real time, soon.
    assert!(after.is_some_and(|a| !rt || a < Duration::from_millis(60)), "{after:?} ({got:?})");
}

#[test]
fn what_cannot_be_is_refused() {
    let t = TestDomain::new();
    let (a, b) = (t.component("a"), t.component("b"));
    let mut sequence = Sequence::new();
    // The topics: one at least, at most 64, names of topics, each once.
    assert!(sequence.trigger_on("none", &[]).is_err());
    let many: Vec<String> = (0..65).map(|i| format!("/t{i}")).collect();
    let many: Vec<&str> = many.iter().map(String::as_str).collect();
    assert!(sequence.trigger_on("many", &many).unwrap_err().to_string().contains("at most 64"));
    assert!(sequence.trigger_on("bad", &["sc an"]).unwrap_err().to_string().contains("name of a topic"));
    assert!(sequence.trigger_on("twice", &["/a", "/a"]).unwrap_err().to_string().contains("twice"));
    assert!(sequence.trigger_on("max", &many[..64]).is_ok());
    // No step raises it; a stage that says it does is refused.
    let data = sequence.trigger_on("data", &["/x"]).unwrap();
    assert!(data.trigger().raise().unwrap_err().to_string().contains("raised by the core"));
    sequence.add(&a, (), |_, ()| Ok(())).unwrap().raises(data.trigger());
    sequence.add(&b, (), |_, ()| Ok(())).unwrap().on(&data);
    let refused = sequence.run(every(5).max_cycles(2)).unwrap_err().to_string();
    assert!(refused.contains("raised by the core"), "{refused}");
    // on_new_data without inputs.
    let mut sequence = Sequence::new();
    sequence.add(&a, (), |_, ()| Ok(())).unwrap().on_new_data();
    let refused = sequence.run(every(5).max_cycles(2)).unwrap_err().to_string();
    assert!(refused.contains("no input"), "{refused}");
    // A trigger by data nobody listens to.
    let mut sequence = Sequence::new();
    sequence.trigger_on("alone", &["/y"]).unwrap();
    sequence.add(&a, (), |_, ()| Ok(())).unwrap();
    let refused = sequence.run(every(5).max_cycles(2)).unwrap_err().to_string();
    assert!(refused.contains("no stage runs on"), "{refused}");
}

#[test]
fn the_inputs_of_a_stage_are_its_topics_once_and_its_outputs_are_not() {
    let t = TestDomain::new();
    let mut stage = t.component("stage");
    let mut first = stage.connect_in::<Text>("/same").unwrap();
    let mut second = stage.connect_in::<Text>("/same").unwrap();
    let mut out = stage.connect_out::<Text>("/out").unwrap();
    let publisher = Publisher::start(&t, "w", "/same", Duration::from_millis(100), vec![Duration::from_millis(100)]);
    let runs = Arc::new(AtomicU64::new(0));
    let r = runs.clone();
    let mut sequence = Sequence::new();
    sequence
        .add(&stage, (&mut first, &mut second, &mut out), move |_, (a, _, _)| {
            if a.updated()? {
                r.fetch_add(1, Ordering::SeqCst);
            }
            Ok(())
        })
        .unwrap()
        .every(Duration::from_secs(3600))
        .on_new_data()
        // A rate asked with a function: its runs for data, besides those of the clock.
        .at_most_from(|| 50.0);
    sequence.run(every(150).max_cycles(4)).unwrap();
    drop(publisher);
    assert_eq!(runs.load(Ordering::SeqCst), 1, "the publication, once");
}

#[test]
fn a_notice_held_back_is_taken_by_the_next_run_of_the_clock() {
    let t = TestDomain::new();
    // Two publications 20 ms apart, on a stage of every cycle (100 ms) at most 1 for data a
    // second: the second waits, and the next cycle of the clock takes it.
    let at = vec![Duration::from_millis(30), Duration::from_millis(50)];
    let publisher = Publisher::start(&t, "w", "/held", Duration::from_millis(150), at);
    let stage = t.component("stage");
    let mut sequence = Sequence::new();
    let data = sequence.trigger_on("held", &["/held"]).unwrap();
    let fired = Arc::new(AtomicU64::new(0));
    let (f, d) = (fired.clone(), data.clone());
    sequence
        .add(&stage, (), move |_, ()| {
            if d.fired() {
                f.fetch_add(1, Ordering::SeqCst);
            }
            Ok(())
        })
        .unwrap()
        .on(&data)
        .at_most(1.0);
    sequence.run(every(100).max_cycles(6)).unwrap();
    drop(publisher);
    // One run for data at once, the other publication taken by the clock: no run for nothing.
    assert_eq!(fired.load(Ordering::SeqCst), 2);
}

#[test]
fn a_relative_topic_is_the_one_the_stage_that_listens_resolves() {
    let t = TestDomain::new();
    let mut source = MemorySource::new();
    source.insert(TEXT, "string data");
    let listener =
        Component::builder("listener").namespace("/robot").domain(t.domain()).interfaces(source).build().unwrap();
    let publisher =
        Publisher::start(&t, "w", "/robot/scan", Duration::from_millis(100), vec![Duration::from_millis(100)]);
    let mut sequence = Sequence::new();
    let data = sequence.trigger_on("scans", &["scan"]).unwrap();
    let fired = Arc::new(AtomicU64::new(0));
    let (f, d) = (fired.clone(), data.clone());
    sequence
        .add(&listener, (), move |_, ()| {
            // Asked by the name it was given.
            if d.has_new("scan") {
                f.fetch_add(1, Ordering::SeqCst);
            }
            Ok(())
        })
        .unwrap()
        .every(Duration::from_secs(3600))
        .on(&data);
    sequence.run(every(150).max_cycles(3)).unwrap();
    drop(publisher);
    assert_eq!(fired.load(Ordering::SeqCst), 1);
}

#[test]
fn an_activity_on_new_data_runs_as_soon_as_it_comes_between_the_cycles_of_its_clock() {
    // D-161: the data of its own inputs wakes an activity; its clock (here once a second)
    // keeps its instants.
    let t = TestDomain::new();
    let mut listener = t.component("listener");
    let input = listener.connect_in::<Text>("/chatter").unwrap();
    let at: Vec<Duration> = (1..=5).map(|i| Duration::from_millis(100 * i)).collect();
    let talker = Publisher::start(&t, "talker", "/chatter", Duration::from_millis(100), at);
    let got = Arc::new(Mutex::new(Vec::new()));
    let mut activity = listener.activity("listen", every(1000).on_new_data().at_most(200.0)).unwrap();
    let g = got.clone();
    activity
        .step(input, move |ctx, input| {
            if input.updated()? {
                g.lock().unwrap().push(Instant::now());
            }
            if g.lock().unwrap().len() >= 5 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    let reports = crom::run(&[&listener], vec![activity], vec![]).map(|r| r.activities).unwrap();
    let published = talker.times();
    drop(talker);
    let got = got.lock().unwrap().clone();
    assert_eq!((published.len(), got.len()), (5, 5), "{reports:?}");
    for (p, g) in published.iter().zip(&got) {
        let after = g.saturating_duration_since(*p);
        assert!(after < Duration::from_millis(60), "seen {after:?} after it was published");
    }
    // Five runs for data, and at most two of its clock in the second it lasted.
    assert!(reports[0].steps >= 5 && reports[0].steps <= 8, "{reports:?}");
    assert_eq!(reports[0].stop, crom::Stop::Step);
}

#[test]
fn an_activity_on_new_data_is_held_to_at_most_and_loses_no_notice() {
    let t = TestDomain::new();
    let mut listener = t.component("listener");
    let input = listener.connect_in::<Text>("/burst").unwrap();
    // Ten messages 5 ms apart; at most 20 runs per second for data: 50 ms between runs.
    let at: Vec<Duration> = (0..10).map(|i| Duration::from_millis(5 * i)).collect();
    let talker = Publisher::start(&t, "talker", "/burst", Duration::from_millis(100), at);
    let runs = Arc::new(Mutex::new(Vec::new()));
    let mut activity = listener.activity("listen", every(1000).on_new_data().at_most(20.0)).unwrap();
    let r = runs.clone();
    activity
        .step(input, move |ctx, input| {
            let mut runs = r.lock().unwrap();
            if input.updated()? {
                runs.push(Instant::now());
            }
            // The last message seen: the burst is over.
            if runs.len() >= 2 && runs[runs.len() - 1] - runs[0] > Duration::from_millis(40) {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    crom::run(&[&listener], vec![activity], vec![]).map(|r| r.activities).unwrap();
    drop(talker);
    let runs = runs.lock().unwrap().clone();
    assert!(runs.len() >= 2, "{runs:?}");
    for pair in runs.windows(2) {
        assert!(pair[1] - pair[0] >= Duration::from_millis(45), "runs for data closer than at_most: {runs:?}");
    }
}

#[test]
fn at_most_that_is_no_rate_is_said_when_the_activity_is_made() {
    let t = TestDomain::new();
    let listener = t.component("listener");
    assert!(listener.activity("listen", every(10).on_new_data().at_most(0.0)).is_err());
    assert!(listener.activity("listen", every(10).on_new_data().at_most(f64::NAN)).is_err());
}

fn data_only() -> Schedule {
    Schedule::on_data().handle_signals(false)
}

#[test]
fn an_activity_on_data_only_runs_only_when_data_comes() {
    let t = TestDomain::new();
    let mut listener = t.component("listener");
    let input = listener.connect_in::<Text>("/chatter").unwrap();
    let at = vec![Duration::from_millis(100), Duration::from_millis(400), Duration::from_millis(700)];
    let talker = Publisher::start(&t, "talker", "/chatter", Duration::from_millis(100), at);
    let got = Arc::new(Mutex::new(Vec::new()));
    let mut activity = listener.activity("listen", data_only().max_cycles(3)).unwrap();
    let g = got.clone();
    activity
        .step(input, move |_, input| {
            assert!(input.updated()?, "a run of an activity on data only has data");
            g.lock().unwrap().push(Instant::now());
            Ok(())
        })
        .unwrap();
    // It ends after its third step: max_cycles counts its steps, not the looks in between.
    let reports = crom::run(&[&listener], vec![activity], vec![]).map(|r| r.activities).unwrap();
    let published = talker.times();
    drop(talker);
    let got = got.lock().unwrap().clone();
    assert_eq!(reports[0].steps, 3, "{reports:?}");
    assert_eq!(got.len(), 3);
    for (p, g) in published.iter().zip(&got) {
        assert!(g.saturating_duration_since(*p) < Duration::from_millis(60));
    }
}

#[test]
fn a_run_of_a_component_on_data_counts_its_steps_and_needs_inputs() {
    let t = TestDomain::new();
    let mut listener = t.component("listener");
    let input = listener.connect_in::<Text>("/chatter").unwrap();
    let at: Vec<Duration> = (1..=4).map(|i| Duration::from_millis(80 * i)).collect();
    let talker = Publisher::start(&t, "talker", "/chatter", Duration::from_millis(100), at);
    let seen = Arc::new(AtomicU64::new(0));
    let s = seen.clone();
    let report = listener
        .run(data_only().max_cycles(3), input, move |_, input| {
            if input.updated()? {
                s.fetch_add(1, Ordering::SeqCst);
            }
            Ok(())
        })
        .unwrap();
    drop(talker);
    assert_eq!((report.steps, seen.load(Ordering::SeqCst)), (3, 3), "{report:?}");
    // Its steps done, as an activity that did its cycles says (one rule for both, D-167).
    assert_eq!(report.stop, crom::Stop::MaxCycles);
    // On data with no input to watch: said before anything runs.
    let lone = t.component("lone");
    let mut refused = lone.activity("nothing", data_only()).unwrap();
    refused.step((), |_, _| Ok(())).unwrap();
    let err = crom::run(&[&lone], vec![refused], vec![]).map(|r| r.activities).unwrap_err();
    assert!(err.to_string().contains("no input"), "{err}");
}

// A run of a component woken by data keeps the deadline and the budget of its schedule, and
// its report says what its step did (N01, N03): before, the step took the look of 100 ms as
// its deadline and the report hid the overruns.
#[test]
fn a_run_on_data_keeps_its_contract_and_its_report_says_its_step() {
    let t = TestDomain::new();
    let mut listener = t.component("strict");
    let input = listener.connect_in::<Text>("/chatter").unwrap();
    let at: Vec<Duration> = (1..=3).map(|i| Duration::from_millis(80 * i)).collect();
    let talker = Publisher::start(&t, "talker", "/chatter", Duration::from_millis(100), at);
    let schedule = data_only().deadline(Duration::from_millis(5)).budget(Duration::from_millis(2)).max_cycles(3);
    let report = listener
        .run(schedule, input, |_, input| {
            if input.updated()? {
                std::thread::sleep(Duration::from_millis(12));
            }
            Ok(())
        })
        .unwrap();
    drop(talker);
    assert_eq!(report.steps, 3, "{report:?}");
    assert_eq!((report.deadline_misses, report.budget_overruns), (3, 3), "{report:?}");
    assert!(report.max_step >= Duration::from_millis(12), "{report:?}");
}

#[test]
fn on_new_data_in_the_schedule_of_a_chain_is_refused() {
    let t = TestDomain::new();
    let stage = t.component("stage");
    let mut sequence = Sequence::new();
    sequence.add(&stage, (), |_, _| Ok(())).unwrap();
    let err = sequence.run(every(10).on_new_data()).unwrap_err();
    assert!(err.to_string().contains("on the steps of a chain"), "{err}");
    let mut sequence = Sequence::new();
    sequence.add(&stage, (), |_, _| Ok(())).unwrap();
    assert!(sequence.run(data_only()).is_err());
}

#[test]
fn a_run_for_data_is_late_only_if_its_step_overruns() {
    // A stage woken by data counts its deadline from when its sequence woke.
    let t = TestDomain::new();
    let mut listener = t.component("listener");
    let input = listener.connect_in::<Text>("/late").unwrap();
    let at: Vec<Duration> = (1..=5).map(|i| Duration::from_millis(150 * i)).collect();
    let talker = Publisher::start(&t, "talker", "/late", Duration::from_millis(100), at);
    let mut activity = listener.activity("listen", data_only().max_cycles(5)).unwrap();
    activity.step(input, |_, input| input.updated().map(|_| ())).unwrap();
    let reports = crom::run(&[&listener], vec![activity], vec![]).unwrap();
    drop(talker);
    assert_eq!(reports.activities[0].steps, 5, "{reports:?}");
    assert_eq!(reports.activities[0].deadline_misses, 0, "{reports:?}");
}

// D-174: a component that runs in one way on its data declares it; the run sees one activity
// with the component's name, woken only by data, in the calling thread.
#[test]
fn a_component_that_declares_its_schedule_on_data_runs_only_when_data_comes() {
    let t = TestDomain::new();
    let mut listener = t.component("listener");
    let input = listener.connect_in::<Text>("/chatter").unwrap();
    let at = vec![Duration::from_millis(100), Duration::from_millis(400), Duration::from_millis(700)];
    let talker = Publisher::start(&t, "talker", "/chatter", Duration::from_millis(100), at);
    let got = Arc::new(Mutex::new(Vec::new()));
    let mut own = listener.schedule(data_only().max_cycles(3)).unwrap();
    assert_eq!(own.name(), "listener");
    let g = got.clone();
    own.step(input, move |_, input| {
        assert!(input.updated()?, "a run on data only has data");
        g.lock().unwrap().push(std::thread::current().id());
        Ok(())
    })
    .unwrap();
    let reports = crom::run(&[&listener], vec![own], vec![]).map(|r| r.activities).unwrap();
    drop(talker);
    assert_eq!(reports.len(), 1);
    assert_eq!(reports[0].steps, 3, "{reports:?}");
    let got = got.lock().unwrap().clone();
    assert_eq!(got.len(), 3);
    assert!(got.iter().all(|id| *id == std::thread::current().id()), "the only activity runs in the calling thread");
}

// An activity woken by data it does not own (D-162, D-173): on an input another part of the
// program reads, and on a topic by name. Under a clock of a minute, every run but the first
// was woken by the data; the input is still read where the program keeps it.
#[test]
fn an_activity_wakes_on_inputs_it_does_not_own_and_on_topics_by_name() {
    for by_name in [false, true] {
        let t = TestDomain::new();
        let mut c = t.component("watcher");
        let mut input = c.connect_in::<Text>("/news").unwrap();
        let seen = Arc::new(Mutex::new(Vec::new()));
        // Besides its clock, at most 100 runs a second for the data (without at_most, as many
        // as its clock has cycles).
        let mut work = c.activity("work", every(60_000).at_most(100.0)).unwrap();
        if by_name {
            work.on_topics(&["/news"]).unwrap();
        } else {
            work.on_new_data_of(&[&input]).unwrap();
        }
        let s = seen.clone();
        work.step((), move |ctx, ()| {
            let mut got = s.lock().unwrap();
            input.drain(|m, _| got.push(m.0.clone()))?;
            if got.len() >= 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
        let ms = Duration::from_millis;
        let _publisher = Publisher::start(&t, "talker", "/news", ms(200), vec![ms(0), ms(100), ms(200)]);
        let started = Instant::now();
        crom::run(&[&c], vec![work], vec![]).unwrap();
        assert!(started.elapsed() < Duration::from_secs(30), "woken by its clock, not by the data");
        assert_eq!(seen.lock().unwrap().len(), 3, "by name: {by_name}");
    }
}

// What wakes an activity besides its step is said before the step, and checked.
#[test]
fn what_wakes_an_activity_is_said_before_its_step_and_checked() {
    let t = TestDomain::new();
    let c = t.component("watcher");
    let mut work = c.activity("work", every(1000)).unwrap();
    assert!(work.on_topics(&[]).is_err(), "no topic");
    assert!(work.on_topics(&["/a", "/a"]).is_err(), "twice");
    assert!(work.on_topics(&["not a name"]).is_err(), "not a topic");
    work.step((), |_, ()| Ok(())).unwrap();
    assert!(work.on_topics(&["/a"]).is_err(), "after its step");
}
