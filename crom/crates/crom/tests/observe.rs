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

//! Other components and topics seen from a program, and asked things without waiting
//! (D-123).

use crom::manage::{AskedOutcome, Refused};
use crom::modes::ModeHow;
use crom::observe::{component, TopicWatch};
use crom::{Component, Domain, ParamValue, Schedule, State, Transition};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-observe-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(7, &self.dir).unwrap()
    }

    // With the installed interfaces: parameters are served with those of rcl_interfaces.
    fn component(&self, name: &str) -> Component {
        Component::builder(name).domain(self.domain()).build().unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn eventually<R>(what: &str, mut f: impl FnMut() -> Option<R>) -> R {
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        if let Some(r) = f() {
            return r;
        }
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(10));
    }
}

#[test]
fn a_component_is_seen_with_its_cycles_and_a_missing_one_says_so() {
    let t = TestDomain::new();
    let stop = Arc::new(AtomicBool::new(false));
    let mut c = t.component("pilot");
    let stopping = stop.clone();
    let pilot = std::thread::spawn(move || {
        let _ = c.run(Schedule::hz(50.0).handle_signals(false), (), |ctx, _| {
            if stopping.load(Ordering::SeqCst) {
                ctx.stop();
            }
            Ok(())
        });
    });
    let domain = t.domain();
    let seen = eventually("the pilot", || component(&domain, "/pilot").ok().filter(|v| v.state == Some(State::Active)));
    assert_eq!((seen.node.as_str(), seen.pid), ("/pilot", std::process::id()));
    assert_eq!(seen.cycles.len(), 1, "{:?}", seen.cycles);
    assert_eq!(seen.cycles[0].name, "/pilot");
    assert_eq!(seen.cycles[0].status.period_ns, 20_000_000);
    assert!(seen.cause.is_empty() && seen.stuck.is_none());
    assert!(matches!(component(&domain, "/nobody"), Err(Refused::NotRunning(_))));
    stop.store(true, Ordering::SeqCst);
    pilot.join().unwrap();
}

#[test]
fn a_topic_is_measured_without_subscribing() {
    let t = TestDomain::new();
    let stop = Arc::new(AtomicBool::new(false));
    let mut c = t.component("talker");
    let mut out = c.connect_out::<crom::testing::msg::StdString>("/chatter").unwrap();
    let stopping = stop.clone();
    let talker = std::thread::spawn(move || {
        let _ = c.run(Schedule::hz(100.0).handle_signals(false), &mut out, |ctx, out| {
            out.set(&crom::testing::msg::StdString::new(format!("hello {}", ctx.number())))?;
            if stopping.load(Ordering::SeqCst) {
                ctx.stop();
            }
            Ok(())
        });
    });
    let mut waiting = TopicWatch::new(&t.domain(), "/chatter").unwrap();
    eventually("a message", || Some(waiting.look()).filter(|v| v.size.is_some()));
    // A new watch: at its first look, no rate yet.
    let mut watch = TopicWatch::new(&t.domain(), "/chatter").unwrap();
    let first = watch.look();
    assert_eq!((first.writers, first.hz), (1, None), "no rate at the first look");
    std::thread::sleep(Duration::from_millis(500));
    let second = watch.look();
    let hz = second.hz.unwrap();
    assert!((60.0..140.0).contains(&hz), "{hz}");
    assert!(second.age.unwrap() < Duration::from_millis(200), "{:?}", second.age);
    assert!(second.memory > 0);
    // A topic nobody writes: nothing, and no rate.
    let mut empty = TopicWatch::new(&t.domain(), "/silence").unwrap();
    empty.look();
    let quiet = empty.look();
    assert_eq!((quiet.writers, quiet.size, quiet.age), (0, None, None));
    assert!(TopicWatch::new(&t.domain(), "chatter").is_err(), "not a full name");
    stop.store(true, Ordering::SeqCst);
    talker.join().unwrap();
}

#[test]
fn other_components_are_asked_without_waiting() {
    let t = TestDomain::new();
    let speed = Arc::new(Mutex::new(0.0));
    let mut c = t.component("pilot");
    let seen = speed.clone();
    let pilot = std::thread::spawn(move || {
        let limits = crom::ParamOptions::new().range(0.0, 2.0);
        let mut max_speed = c.param_with("max_speed", 1.0, limits).unwrap();
        let _ = c.run(Schedule::hz(50.0).handle_signals(false), (), |_, _| {
            *seen.lock().unwrap() = *max_speed.get();
            Ok(())
        });
    });
    let domain = t.domain();
    eventually("the pilot", || component(&domain, "/pilot").ok().filter(|v| v.state == Some(State::Active)));
    let mut me = t.component("manager");
    let manager = crom::manage::Manager::new(&domain, Duration::from_secs(3)).unwrap();
    // Parameters, judged by the pilot: one it takes, one out of its range.
    let fine = manager.set_parameters("/pilot", &[("max_speed", ParamValue::Double(0.5))]);
    assert_eq!(fine.wait(Duration::from_secs(5)).unwrap(), AskedOutcome::Done);
    eventually("max_speed 0.5", || (*speed.lock().unwrap() == 0.5).then_some(()));
    let wrong = manager.set_parameters("/pilot", &[("max_speed", ParamValue::Double(9.0))]);
    match wrong.wait(Duration::from_secs(5)).unwrap() {
        AskedOutcome::NotDone { how: ModeHow::Failed, why } => assert!(why.contains("/pilot"), "{why}"),
        other => panic!("{other:?}"),
    }
    // A transition, then one it cannot make from there, then to nobody.
    let down = manager.transition("/pilot", Transition::Deactivate);
    assert_eq!(down.wait(Duration::from_secs(5)).unwrap(), AskedOutcome::Done);
    assert_eq!(component(&domain, "/pilot").unwrap().state, Some(State::Inactive));
    let again = manager.transition("/pilot", Transition::Deactivate);
    assert!(matches!(again.wait(Duration::from_secs(5)).unwrap(), AskedOutcome::NotDone { how: ModeHow::Failed, .. }));
    let nobody = manager.transition("/nobody", Transition::Activate);
    match nobody.wait(Duration::from_secs(5)).unwrap() {
        AskedOutcome::NotDone { how: ModeHow::Failed, why } => assert!(why.contains("/nobody"), "{why}"),
        other => panic!("{other:?}"),
    }
    // From a step: asked and looked at without waiting; waiting there is refused.
    let up = manager.transition("/pilot", Transition::Activate);
    let refused = me.run(Schedule::hz(50.0).handle_signals(false).max_cycles(1), (), |_, _| {
        assert!(matches!(up.wait(Duration::from_secs(1)), Err(crom::Error::WouldBlock { .. })));
        let _ = up.outcome();
        Ok(())
    });
    assert!(refused.is_ok(), "{refused:?}");
    assert_eq!(up.wait(Duration::from_secs(5)).unwrap(), AskedOutcome::Done);
    // A request dropped before its answer: nothing is kept for it.
    drop(manager.transition("/pilot", Transition::Deactivate));
    let _ = crom::manage::transition(&domain, "/pilot", Transition::Shutdown, Duration::from_secs(3));
    pilot.join().unwrap();
}
