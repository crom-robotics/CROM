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
    Schedule::every(Duration::from_millis(ms)).unwrap().handle_signals(false)
}

#[test]
fn the_steps_are_made_here_and_the_cycle_counts_them() {
    let t = TestDomain::new();
    let c = t.component("node");
    let bridge = Bridge::start(Cycle::for_component(&c, every(10)).unwrap(), ()).unwrap();
    let start = Instant::now();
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
