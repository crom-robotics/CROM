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

//! A cycle whose steps are made outside the threads of CROM (D-120).

use crom::bridge::{Bridge, Reply, Turn};
use crom::{Component, Cycle, Domain, Schedule, State, Stop, Transition};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

struct TestDomain(PathBuf);

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-bridge-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain(dir)
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        let domain = Domain::with_dir(7, &self.0).unwrap();
        Component::builder(name).domain(domain).interfaces(MemorySource::new()).build().unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn every(ms: u64) -> Schedule {
    Schedule::every(Duration::from_millis(ms)).handle_signals(false)
}

#[test]
fn the_steps_are_made_here_and_the_cycle_counts_them() {
    let t = TestDomain::new();
    let c = t.component("node");
    // Before its cycles start: an instant taken after the first would shorten what is measured
    // by however late this thread got here (16.18).
    let start = Instant::now();
    let bridge = Bridge::start(Cycle::for_component(&c, every(10)).unwrap(), ()).unwrap();
    let mut steps = 0;
    while steps < 20 {
        match bridge.next(Some(Duration::from_secs(5))) {
            Some(Turn::Step(tick)) => {
                steps += 1;
                assert_eq!(tick.cycle, steps, "one tick per step, in order");
                bridge.done(Reply::Stepped(true));
            }
            other => panic!("{other:?}"),
        }
    }
    // Twenty cycles of 10 ms: about 200 ms, at their pace.
    assert!(start.elapsed() >= Duration::from_millis(180), "{:?}", start.elapsed());
    bridge.stop();
    assert!(matches!(bridge.next(Some(Duration::from_secs(5))), Some(Turn::Stop(Stop::Together))));
    // Its end again and again, and the report.
    assert!(matches!(bridge.next(None), Some(Turn::Stop(_))));
    assert_eq!(bridge.report().unwrap().steps, 20);
}

#[test]
fn transitions_are_answered_and_a_failed_step_ends_the_run() {
    let t = TestDomain::new();
    let c = t.component("managed");
    let schedule = every(10).managed(true).start_in(State::Unconfigured);
    let bridge = Bridge::start(Cycle::for_component(&c, schedule).unwrap(), ()).unwrap();
    // Nothing until it is asked from outside: it starts unconfigured.
    assert_eq!(bridge.next(Some(Duration::from_millis(100))), None);
    let asked = std::thread::spawn({
        let domain = c.domain().clone();
        move || crom::manage::transition(&domain, "/managed", Transition::Configure, Duration::from_secs(5)).map(|_| ())
    });
    assert_eq!(bridge.next(Some(Duration::from_secs(5))), Some(Turn::Transition(Transition::Configure)));
    bridge.done(Reply::Transition(true));
    asked.join().unwrap().unwrap();
    // Refused: the component stays where it was.
    let refused = std::thread::spawn({
        let domain = c.domain().clone();
        move || crom::manage::transition(&domain, "/managed", Transition::Activate, Duration::from_secs(5))
    });
    assert_eq!(bridge.next(Some(Duration::from_secs(5))), Some(Turn::Transition(Transition::Activate)));
    bridge.done(Reply::Transition(false));
    assert!(refused.join().unwrap().is_err());
    assert_eq!(c.state(), State::Inactive);
    let up = std::thread::spawn({
        let domain = c.domain().clone();
        move || crom::manage::transition(&domain, "/managed", Transition::Activate, Duration::from_secs(5)).map(|_| ())
    });
    assert_eq!(bridge.next(Some(Duration::from_secs(5))), Some(Turn::Transition(Transition::Activate)));
    bridge.done(Reply::Transition(true));
    up.join().unwrap().unwrap();
    // A step that fails ends the run.
    assert!(matches!(bridge.next(Some(Duration::from_secs(5))), Some(Turn::Step(_))));
    bridge.done(Reply::Stepped(false));
    assert!(matches!(bridge.next(Some(Duration::from_secs(5))), Some(Turn::Stop(Stop::Step))));
    assert_eq!(bridge.report().unwrap().steps, 1);
}

#[test]
fn a_bridge_dropped_in_the_middle_of_a_step_ends_without_hanging() {
    let t = TestDomain::new();
    let c = t.component("dropped");
    let bridge = Bridge::start(Cycle::for_component(&c, every(10)).unwrap(), ()).unwrap();
    assert!(matches!(bridge.next(Some(Duration::from_secs(5))), Some(Turn::Step(_))));
    let start = Instant::now();
    drop(bridge);
    assert!(start.elapsed() < Duration::from_secs(2), "{:?}", start.elapsed());
}

// The spans of the trace that `owner` named `name`: (start, end).
fn spans_named(domain: &Domain, name: &str) -> Vec<(u64, u64)> {
    let mut found = Vec::new();
    for (_, mut reader) in crom_shm::scan_traces(&domain.trace_dir()).unwrap() {
        reader.read(|span| {
            if span.name == name {
                found.push((span.start_ns, span.end_ns));
            }
        });
    }
    found
}

#[test]
fn a_step_made_here_names_its_stretches_in_the_trace_of_its_cycle() {
    let t = TestDomain::new();
    let c = t.component("node");
    let domain = Domain::with_dir(7, &t.0).unwrap();
    let bridge = Bridge::start(Cycle::for_component(&c, every(5)).unwrap(), ()).unwrap();
    // Outside a step: refused.
    let refused = bridge.trace_span("work", 1, 2).unwrap_err().to_string();
    assert!(refused.contains("only inside a step"), "{refused}");
    let mut made = Vec::new();
    for step in 1..=3u64 {
        let Some(Turn::Step(_)) = bridge.next(Some(Duration::from_secs(5))) else { panic!("a step") };
        let start = crom::monotonic_now_ns();
        let end = start + 1000 * step;
        bridge.trace_span("work", start, end).unwrap();
        // An end before its start is taken as a stretch of nothing; an empty name, refused.
        bridge.trace_span("instant", end, start).unwrap();
        assert!(bridge.trace_span("", start, end).unwrap_err().to_string().contains("empty"));
        made.push((start, end));
        if step == 3 {
            // No more than its most in one step: the rest refused, the step goes on.
            for _ in 2..crom::bridge::MAX_SPANS_PER_STEP {
                bridge.trace_span("many", start, end).unwrap();
            }
            let over = bridge.trace_span("many", start, end).unwrap_err().to_string();
            assert!(over.contains("more than 64 stretches in one step"), "{over}");
        }
        bridge.done(Reply::Stepped(true));
        // Answered: the step is over, its stretches no longer taken.
        assert!(bridge.trace_span("late", start, end).is_err());
    }
    // Recorded by the thread of the cycle once the step is answered: wait for the next turn.
    let Some(Turn::Step(_)) = bridge.next(Some(Duration::from_secs(5))) else { panic!("a step") };
    assert_eq!(spans_named(&domain, "work"), made);
    let instants = spans_named(&domain, "instant");
    assert_eq!(instants, made.iter().map(|&(_, e)| (e, e)).collect::<Vec<_>>());
    assert_eq!(spans_named(&domain, "many").len(), crom::bridge::MAX_SPANS_PER_STEP - 2);
    assert!(spans_named(&domain, "late").is_empty());
    bridge.done(Reply::Stepped(true));
    bridge.stop();
}

#[test]
fn the_stretches_of_a_step_cut_short_by_the_end_are_dropped() {
    let t = TestDomain::new();
    let c = t.component("node");
    let domain = Domain::with_dir(7, &t.0).unwrap();
    let bridge = Bridge::start(Cycle::for_component(&c, every(5)).unwrap(), ()).unwrap();
    let Some(Turn::Step(_)) = bridge.next(Some(Duration::from_secs(5))) else { panic!("a step") };
    bridge.trace_span("work", 1, 2).unwrap();
    // The end comes before the answer: the step counts as failed and names nothing; the
    // trace goes away with the cycle.
    bridge.stop();
    assert!(matches!(bridge.next(Some(Duration::from_secs(5))), Some(Turn::Stop(_))));
    assert!(spans_named(&domain, "work").is_empty());
    assert!(bridge.trace_span("work", 1, 2).is_err());
}
