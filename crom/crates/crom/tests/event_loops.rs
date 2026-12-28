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

//! Event loops (D-178): threads of a run for events from outside CROM (the executors of
//! ROS 2), with no schedule and no life cycle, asked to stop when the run ends.

use crom::{Component, Domain, Error, Schedule, State, Stop, Transition, TRANSITION_OK};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

const LONG: Duration = Duration::from_secs(20);

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-event-loop-test-{}-{}",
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
        Component::builder(name).domain(self.domain()).interfaces(MemorySource::new()).build().unwrap()
    }

    fn page(&self, name: &str) -> Option<(PathBuf, crom_shm::StatusInfo)> {
        crom_shm::scan_status(&self.domain().status_dir()).unwrap().into_iter().find(|(_, info)| info.name == name)
    }

    fn wait_page(&self, name: &str) -> (PathBuf, crom_shm::StatusInfo) {
        let deadline = Instant::now() + LONG;
        loop {
            if let Some(found) = self.page(name) {
                return found;
            }
            assert!(Instant::now() < deadline, "{name} never appeared");
            std::thread::sleep(Duration::from_millis(2));
        }
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn every(ms: u64) -> Schedule {
    Schedule::every(Duration::from_millis(ms)).handle_signals(false)
}

fn now_ns() -> i64 {
    crom_shm::monotonic_now_ns() as i64
}

// A loop that waits on a condition until it is told to stop: what an executor does.
#[derive(Default)]
struct Waiting {
    stopped: Mutex<bool>,
    wake: Condvar,
    stops: AtomicU64,
    served: AtomicBool,
    ended_ns: AtomicI64,
}

impl Waiting {
    fn serve(&self) {
        self.served.store(true, Ordering::SeqCst);
        let mut stopped = self.stopped.lock().unwrap();
        while !*stopped {
            stopped = self.wake.wait(stopped).unwrap();
        }
        self.ended_ns.store(now_ns(), Ordering::SeqCst);
    }

    fn stop(&self) {
        self.stops.fetch_add(1, Ordering::SeqCst);
        *self.stopped.lock().unwrap() = true;
        self.wake.notify_all();
    }

    fn of(component: &Component<MemorySource>, name: &str) -> Arc<Waiting> {
        let waiting = Arc::new(Waiting::default());
        let (serve, stop) = (waiting.clone(), waiting.clone());
        component
            .event_loop(
                name,
                "an executor",
                move || {
                    serve.serve();
                    Ok(())
                },
                move || stop.stop(),
            )
            .unwrap();
        waiting
    }
}

#[test]
fn an_event_loop_serves_while_the_activities_run_and_stops_after_them() {
    let t = TestDomain::new();
    let c = t.component("robot");
    let waiting = Waiting::of(&c, "ros");
    let last_step = Arc::new(AtomicI64::new(0));
    let mut a = c.activity("work", every(2)).unwrap();
    let (seen, last) = (Arc::new(AtomicBool::new(false)), last_step.clone());
    {
        let (seen, waiting) = (seen.clone(), waiting.clone());
        a.step((), move |ctx, _| {
            last.store(now_ns(), Ordering::SeqCst);
            // It serves in a thread of its own while the activity runs.
            if waiting.served.load(Ordering::SeqCst) {
                seen.store(true, Ordering::SeqCst);
            }
            if ctx.number() >= 50 && seen.load(Ordering::SeqCst) {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    }
    let reports = crom::run(&[&c], vec![a], vec![]).unwrap();
    assert_eq!(reports.activities.len(), 1, "an event loop has no report");
    assert_eq!(reports.activities[0].stop, Stop::Step);
    assert!(seen.load(Ordering::SeqCst));
    // The activities stop first; then the loop is asked to stop, once is enough here.
    assert!(waiting.ended_ns.load(Ordering::SeqCst) >= last_step.load(Ordering::SeqCst));
    assert_eq!(waiting.stops.load(Ordering::SeqCst), 1);
    // Its page went with it, and its name is free again.
    assert!(t.page("/robot:ros").is_none());
    Waiting::of(&c, "ros");
}

#[test]
fn a_component_with_only_an_event_loop_runs_until_its_loop_ends() {
    let t = TestDomain::new();
    let c = t.component("robot");
    let calls = Arc::new(AtomicU64::new(0));
    let counted = calls.clone();
    c.event_loop(
        "ros",
        "an executor",
        move || {
            // Events for a while, then it ends by itself: the run ends with it.
            for _ in 0..5 {
                counted.fetch_add(1, Ordering::SeqCst);
                std::thread::sleep(Duration::from_millis(5));
            }
            Ok(())
        },
        || {},
    )
    .unwrap();
    let started = Instant::now();
    crom::run(&[&c], vec![], vec![]).unwrap();
    assert_eq!(calls.load(Ordering::SeqCst), 5);
    assert!(started.elapsed() < LONG);
}

#[test]
fn an_event_loop_that_fails_ends_the_run_with_its_error() {
    let t = TestDomain::new();
    let c = t.component("robot");
    c.event_loop("ros", "", || Err(Error::Argument("the executor broke".into())), || {}).unwrap();
    let mut a = c.activity("work", every(5)).unwrap();
    a.step((), |_, _| Ok(())).unwrap();
    let error = crom::run(&[&c], vec![a], vec![]).unwrap_err().to_string();
    assert!(error.contains("/robot:ros") && error.contains("the executor broke"), "{error}");
}

#[test]
fn an_event_loop_that_panics_ends_the_run_instead_of_hanging_it() {
    let t = TestDomain::new();
    let c = t.component("robot");
    c.event_loop("ros", "", || panic!("inside the executor"), || {}).unwrap();
    let mut a = c.activity("work", every(5)).unwrap();
    a.step((), |_, _| Ok(())).unwrap();
    let error = crom::run(&[&c], vec![a], vec![]).unwrap_err().to_string();
    assert!(error.contains("inside the executor"), "{error}");
}

#[test]
fn a_stop_asked_before_the_loop_waits_is_asked_again_until_it_ends() {
    let t = TestDomain::new();
    let c = t.component("robot");
    // An executor cancelled before it spins misses the first stop: only the third one counts.
    let stops = Arc::new(AtomicU64::new(0));
    let (seen, counted) = (stops.clone(), stops.clone());
    c.event_loop(
        "ros",
        "",
        move || {
            while seen.load(Ordering::SeqCst) < 3 {
                std::thread::sleep(Duration::from_millis(1));
            }
            Ok(())
        },
        move || {
            counted.fetch_add(1, Ordering::SeqCst);
        },
    )
    .unwrap();
    let mut a = c.activity("work", every(2)).unwrap();
    a.step((), |ctx, _| {
        ctx.stop();
        Ok(())
    })
    .unwrap();
    crom::run(&[&c], vec![a], vec![]).unwrap();
    assert!(stops.load(Ordering::SeqCst) >= 3);
}

#[test]
fn crom_ps_sees_an_event_loop_serving_with_its_role() {
    let t = TestDomain::new();
    let c = t.component("robot");
    let waiting = Waiting::of(&c, "ros");
    let mut a = c.activity("work", every(5)).unwrap();
    let seen = Arc::new(Mutex::new(None));
    {
        let (seen, dir) = (seen.clone(), t.domain().status_dir());
        a.step((), move |ctx, _| {
            let found = crom_shm::scan_status(&dir).unwrap().into_iter().find(|(_, i)| i.name == "/robot:ros");
            if let Some((_, info)) = found {
                *seen.lock().unwrap() = Some(info);
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    }
    crom::run(&[&c], vec![a], vec![]).unwrap();
    let info = seen.lock().unwrap().clone().expect("the page of the loop");
    assert_eq!(info.status.state, crom_shm::CYCLE_SERVING);
    assert_eq!(info.role, "an executor");
    // Never stalled, however long it is quiet: it has no cycles.
    let mut old = info.status;
    old.updated_mono_ns = 0;
    let row = crom::system::monitor::CycleRow::new(old, crom_shm::monotonic_now_ns() + 3_600_000_000_000)
        .with_role(&info.role);
    assert_eq!(row.state(), "serving");
    assert!(row.text().contains("serving") && row.text().contains("an executor"), "{}", row.text());
    assert!(waiting.served.load(Ordering::SeqCst));
}

#[test]
fn deactivating_the_component_does_not_stop_its_event_loop() {
    let t = TestDomain::new();
    let c = t.component("robot");
    let events = Arc::new(AtomicU64::new(0));
    let quit = Arc::new(AtomicBool::new(false));
    {
        let (events, quit2) = (events.clone(), quit.clone());
        c.event_loop(
            "ros",
            "",
            move || {
                while !quit2.load(Ordering::SeqCst) {
                    events.fetch_add(1, Ordering::SeqCst);
                    std::thread::sleep(Duration::from_millis(2));
                }
                Ok(())
            },
            {
                let quit = quit.clone();
                move || quit.store(true, Ordering::SeqCst)
            },
        )
        .unwrap();
    }
    let mut a = c.activity("work", every(5)).unwrap();
    let steps = Arc::new(AtomicU64::new(0));
    {
        let steps = steps.clone();
        a.step((), move |_, _| {
            steps.fetch_add(1, Ordering::SeqCst);
            Ok(())
        })
        .unwrap();
    }
    let dir = t.domain().status_dir();
    let checked = std::thread::scope(|s| {
        let asker = s.spawn(|| {
            let (page, _) = t.wait_page("/robot");
            // The run is shut down on any way out of here, a failed assertion included: never a
            // scope that waits for ever.
            let _end = crom_shm::guard::defer(|| {
                let _ = crom_shm::request(&page, Transition::Shutdown as u64, LONG);
            });
            std::thread::sleep(Duration::from_millis(50));
            assert_eq!(crom_shm::request(&page, Transition::Deactivate as u64, LONG).unwrap(), TRANSITION_OK);
            let state = crom_shm::read_status(&page).unwrap().map(|i| State::from_code(i.status.lifecycle));
            assert_eq!(state, Some(Some(State::Inactive)));
            let (steps_then, events_then) = (steps.load(Ordering::SeqCst), events.load(Ordering::SeqCst));
            std::thread::sleep(Duration::from_millis(200));
            let checked = (steps.load(Ordering::SeqCst) - steps_then, events.load(Ordering::SeqCst) - events_then);
            assert_eq!(crom_shm::request(&page, Transition::Shutdown as u64, LONG).unwrap(), TRANSITION_OK);
            checked
        });
        crom::run(&[&c], vec![a], vec![]).unwrap();
        asker.join().unwrap()
    });
    let _ = dir;
    assert_eq!(checked.0, 0, "no step while inactive");
    assert!(checked.1 > 20, "the event loop went on: {} events", checked.1);
}

#[test]
fn names_are_checked_and_a_loop_given_up_never_runs() {
    let t = TestDomain::new();
    let c = t.component("robot");
    let wrong = |name: &str| c.event_loop(name, "", || Ok(()), || {}).unwrap_err().to_string();
    assert!(wrong("").contains("not a name"));
    assert!(wrong("has space").contains("not a name"));
    assert!(c.event_loop("ros", &"x".repeat(crom_shm::MAX_ROLE + 1), || Ok(()), || {}).is_err());
    // One name for each activity or event loop of a component.
    let _work = c.activity("work", every(5)).unwrap();
    assert!(wrong("work").contains("already has"));
    let ran = Arc::new(AtomicBool::new(false));
    let kept = {
        let ran = ran.clone();
        c.event_loop(
            "ros",
            "",
            move || {
                ran.store(true, Ordering::SeqCst);
                Ok(())
            },
            || {},
        )
        .unwrap()
    };
    assert!(wrong("ros").contains("already has"));
    // Given up before a run took it (the C interface destroys it): never run, name free.
    drop(kept.lock().unwrap().take());
    drop(_work);
    let mut once = c.activity("once", every(2)).unwrap();
    once.step((), |ctx, _| {
        ctx.stop();
        Ok(())
    })
    .unwrap();
    crom::run(&[&c], vec![once], vec![]).unwrap();
    assert!(!ran.load(Ordering::SeqCst));
    c.event_loop("ros", "", || Ok(()), || {}).unwrap();
}

#[test]
fn the_component_of_the_process_runs_its_event_loops() {
    let t = TestDomain::new();
    let _ = t;
    let process = crom::process::component().unwrap();
    let waiting = Arc::new(Waiting::default());
    let (serve, stop) = (waiting.clone(), waiting.clone());
    process
        .event_loop(
            "ros",
            "",
            move || {
                serve.serve();
                Ok(())
            },
            move || stop.stop(),
        )
        .unwrap();
    let mut a = process.activity("work", every(2)).unwrap();
    a.step((), |ctx, _| {
        if ctx.number() >= 5 {
            ctx.stop();
        }
        Ok(())
    })
    .unwrap();
    crom::run(&[process], vec![a], vec![]).unwrap();
    assert!(waiting.served.load(Ordering::SeqCst));
    assert!(waiting.stops.load(Ordering::SeqCst) >= 1);
}
