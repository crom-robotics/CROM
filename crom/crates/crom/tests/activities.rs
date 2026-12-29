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

//! Activities (D-87): several ways one component runs, each in a thread CROM makes, with
//! one life cycle that never overlaps a step of any of them.

use crom::{
    Chain, Component, Domain, Error, Message, MessageError, Port, Ports, Schedule, State, Stop, Transition,
    TRANSITION_OK,
};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const TEXT: &str = "test_msgs/msg/Text";
const LONG: Duration = Duration::from_secs(20);

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-activity-test-{}-{}",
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

    fn status_of(&self, name: &str) -> PathBuf {
        let deadline = Instant::now() + LONG;
        loop {
            let found = crom_shm::scan_status(&self.domain().status_dir()).unwrap();
            if let Some((path, _)) = found.into_iter().find(|(_, info)| info.name == name) {
                return path;
            }
            assert!(Instant::now() < deadline, "{name} never appeared");
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    fn state_of(&self, name: &str) -> Option<State> {
        let info = crom_shm::read_status(&self.status_of(name)).unwrap()?;
        State::from_code(info.status.lifecycle)
    }

    fn ask(&self, name: &str, transition: Transition) -> u64 {
        crom_shm::request(&self.status_of(name), transition as u64, LONG).unwrap()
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

fn every(ms: u64) -> Schedule {
    Schedule::every(Duration::from_millis(ms)).handle_signals(false)
}

fn wait_for(what: &str, mut done: impl FnMut() -> bool) {
    let deadline = Instant::now() + LONG;
    while !done() {
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(1));
    }
}

// An output shared with code outside the step, to try writing it from where it does not
// belong: what C, C++, Python and Ada handles allow and Rust ownership does not.
struct Shared(Arc<Mutex<crom::Out<Text>>>);

impl Ports for Shared {
    fn each(&mut self, f: &mut dyn FnMut(&mut dyn Port)) {
        f(&mut *self.0.lock().unwrap());
    }
}

#[test]
fn activities_run_in_their_own_threads_and_end_together() {
    let t = TestDomain::new();
    let c = t.component("robot");
    let (fast, slow) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)));
    let threads = Arc::new(Mutex::new(Vec::new()));
    // In real time where permitted: their rates are then what they say (16.18).
    let mut a = c.activity("fast", every(1).realtime(crom::Realtime::IfPermitted)).unwrap();
    let mut b = c.activity("slow", every(20).realtime(crom::Realtime::IfPermitted)).unwrap();
    assert_eq!((a.name(), b.name()), ("fast", "slow"));
    {
        let (fast, threads) = (fast.clone(), threads.clone());
        a.step((), move |_, _| {
            if fast.fetch_add(1, Ordering::SeqCst) == 0 {
                let me = std::thread::current();
                threads.lock().unwrap().push((me.id(), me.name().map(str::to_string)));
            }
            Ok(())
        })
        .unwrap();
    }
    {
        let (slow, threads) = (slow.clone(), threads.clone());
        b.step((), move |ctx, _| {
            if slow.fetch_add(1, Ordering::SeqCst) == 0 {
                let me = std::thread::current();
                threads.lock().unwrap().push((me.id(), me.name().map(str::to_string)));
            }
            // The slow one ends the run after five steps; the fast one ends with it.
            if slow.load(Ordering::SeqCst) == 5 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    }
    // A step is given once.
    assert!(matches!(b.step((), |_, _| Ok(())), Err(Error::Cycle { .. })));
    let reports = crom::run(&[&c], vec![a, b], vec![]).map(|r| r.activities).unwrap();
    assert_eq!(reports.len(), 2);
    assert_eq!((reports[0].stop, reports[1].stop), (Stop::Together, Stop::Step));
    assert_eq!(reports[1].steps, 5, "{reports:?}");
    assert!(reports[0].steps > reports[1].steps * 5 || (!realtime() && reports[0].steps > 0), "{reports:?}");
    // Each in a thread of its own, none of them this one, called by its activity.
    let mut threads = threads.lock().unwrap().clone();
    threads.sort_by(|a, b| a.1.cmp(&b.1));
    assert!(threads.len() == 2 && threads[0].0 != threads[1].0);
    assert!(threads.iter().all(|(id, _)| *id != std::thread::current().id()));
    assert_eq!(threads.iter().map(|(_, name)| name.as_deref()).collect::<Vec<_>>(), [Some("fast"), Some("slow")]);
    // The names were given back: the same activities can be made again.
    let mut again = c.activity("fast", every(1)).unwrap();
    again
        .step((), |ctx, _| {
            ctx.stop();
            Ok(())
        })
        .unwrap();
    assert_eq!(crom::run(&[&c], vec![again], vec![]).map(|r| r.activities).unwrap()[0].stop, Stop::Step);
}

#[test]
fn what_cannot_run_is_refused_before_anything_starts() {
    let t = TestDomain::new();
    let c = t.component("robot");
    // (Nothing at all: a run of what the component keeps, D-161.)
    let lazy = c.activity("lazy", every(1)).unwrap();
    assert!(matches!(crom::run(&[&c], vec![lazy], vec![]).map(|r| r.activities), Err(Error::Cycle { .. })));
    // Names: letters, digits and '_', and one activity with each name at a time.
    assert!(c.activity("bad name", every(1)).is_err());
    let held = c.activity("twice", every(1)).unwrap();
    assert!(c.activity("twice", every(1)).is_err());
    drop(held);
    assert!(c.activity("twice", every(1)).is_ok());
}

// An activity whose step asks to stop and fails ends the run with its error, not as a stop.
#[test]
fn an_activity_that_asks_to_stop_and_fails_returns_its_error() {
    let t = TestDomain::new();
    let c = t.component("robot");
    // Two, so that one runs in a thread of its own and one in the calling thread.
    let activities = ["first", "second"].map(|name| {
        let mut activity = c.activity(name, every(1)).unwrap();
        activity
            .step((), |ctx, _| {
                if ctx.number() == 3 {
                    ctx.stop();
                    return Err(Error::Argument("stopped and failed".into()));
                }
                Ok(())
            })
            .unwrap();
        activity
    });
    match crom::run(&[&c], activities.into(), vec![]).map(|r| r.activities) {
        Err(Error::Argument(text)) => assert_eq!(text, "stopped and failed"),
        other => panic!("{other:?}"),
    }
}

#[test]
fn the_first_error_of_an_activity_ends_the_run_and_is_returned() {
    let t = TestDomain::new();
    let c = t.component("robot");
    let mut good = c.activity("good", every(1)).unwrap();
    good.step((), |_, _| Ok(())).unwrap();
    let mut bad = c.activity("bad", every(2)).unwrap();
    bad.step((), |ctx, _| {
        if ctx.number() == 3 {
            return Err(Error::Argument("the step failed on purpose".into()));
        }
        Ok(())
    })
    .unwrap();
    let started = Instant::now();
    match crom::run(&[&c], vec![good, bad], vec![]).map(|r| r.activities) {
        Err(Error::Argument(text)) => assert_eq!(text, "the step failed on purpose"),
        other => panic!("{other:?}"),
    }
    assert!(started.elapsed() < Duration::from_secs(5));
}

// An activity whose step panics ends the run of all, whatever comes of the panic: never a
// process that hangs with the others still running (D-118).
#[test]
fn an_activity_that_panics_ends_the_run_instead_of_hanging_it() {
    let t = TestDomain::new();
    let c = t.component("robot");
    let mut good = c.activity("good", every(1)).unwrap();
    good.step((), |_, _| Ok(())).unwrap();
    let mut bad = c.activity("bad", every(2)).unwrap();
    bad.step((), |ctx, _| {
        if ctx.number() == 3 {
            panic!("a step that breaks");
        }
        Ok(())
    })
    .unwrap();
    let started = Instant::now();
    let ended = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        crom::run(&[&c], vec![good, bad], vec![]).map(|r| r.activities)
    }));
    assert!(started.elapsed() < Duration::from_secs(5), "the run hung");
    assert!(!matches!(ended, Ok(Ok(_))), "it ended as if all went well: {ended:?}");
}

#[test]
fn an_output_is_written_only_by_its_activity_while_it_runs() {
    let t = TestDomain::new();
    let mut c = t.component("robot");
    let out = Arc::new(Mutex::new(c.connect_out::<Text>("/news").unwrap()));
    let mut reader = c.connect_in::<Text>("/news").unwrap();
    // Before the run, anybody sets it up.
    out.lock().unwrap().set(&Text("before".into())).unwrap();
    let mut writer = c.activity("writer", every(2)).unwrap();
    let mut other = c.activity("other", every(2)).unwrap();
    let written = Arc::new(AtomicU64::new(0));
    {
        let written = written.clone();
        writer
            .step(Shared(out.clone()), move |_, shared| {
                let mut wrote = None;
                shared.each(&mut |_| {});
                if let Ok(mut out) = shared.0.try_lock() {
                    wrote = Some(out.set(&Text("from its step".into())));
                }
                if let Some(result) = wrote {
                    result?;
                    written.fetch_add(1, Ordering::SeqCst);
                }
                Ok(())
            })
            .unwrap();
    }
    let refused = Arc::new(Mutex::new(Vec::new()));
    {
        let (out, refused) = (out.clone(), refused.clone());
        other
            .step((), move |ctx, _| {
                // Another activity: refused, and nothing is written.
                if let Ok(mut out) = out.try_lock() {
                    refused.lock().unwrap().push(out.set(&Text("from elsewhere".into())));
                }
                if ctx.number() >= 40 {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap();
    }
    // From the thread that runs them, while they run: refused too.
    let from_outside = Arc::new(Mutex::new(None));
    let report = std::thread::scope(|s| {
        let (out, from_outside) = (out.clone(), from_outside.clone());
        let c = &c;
        let run = s.spawn(move || crom::run(&[c], vec![writer, other], vec![]).map(|r| r.activities));
        wait_for("the writer to write", || written.load(Ordering::SeqCst) > 3);
        *from_outside.lock().unwrap() = Some(out.lock().unwrap().set(&Text("from outside".into())));
        run.join().unwrap()
    });
    report.unwrap();
    let refused = refused.lock().unwrap();
    assert!(!refused.is_empty());
    for result in refused.iter() {
        match result {
            Err(Error::Activity { port, what }) => {
                assert_eq!(port, "/news");
                assert!(what.contains("activity 'writer'"), "{what}");
            }
            other => panic!("written from another activity: {other:?}"),
        }
    }
    assert!(matches!(from_outside.lock().unwrap().take(), Some(Err(Error::Activity { .. }))));
    // What is there is what its step wrote.
    assert_eq!(reader.get().unwrap().map(|t| t.0.as_str()), Some("from its step"));
    // After the run, it is anybody's again.
    out.lock().unwrap().set(&Text("after".into())).unwrap();
}

#[test]
fn no_step_of_any_activity_runs_during_a_transition() {
    let t = TestDomain::new();
    let c = t.component("robot");
    // Steps in progress, and whether one was seen during a transition.
    let inside = Arc::new(AtomicI64::new(0));
    let transitioning = Arc::new(AtomicBool::new(false));
    let overlaps = Arc::new(AtomicU64::new(0));
    let steps = Arc::new(AtomicU64::new(0));
    let stop = Arc::new(AtomicBool::new(false));
    let mut activities = Vec::new();
    for (name, ms) in [("a", 1), ("b", 1), ("c", 3)] {
        let mut activity = c.activity(name, every(ms)).unwrap();
        let (inside, transitioning, overlaps, steps, stop) =
            (inside.clone(), transitioning.clone(), overlaps.clone(), steps.clone(), stop.clone());
        activity
            .step((), move |ctx, _| {
                inside.fetch_add(1, Ordering::SeqCst);
                if transitioning.load(Ordering::SeqCst) {
                    overlaps.fetch_add(1, Ordering::SeqCst);
                }
                std::thread::sleep(Duration::from_micros(300));
                if transitioning.load(Ordering::SeqCst) {
                    overlaps.fetch_add(1, Ordering::SeqCst);
                }
                inside.fetch_sub(1, Ordering::SeqCst);
                steps.fetch_add(1, Ordering::SeqCst);
                if stop.load(Ordering::SeqCst) {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap();
        activities.push(activity);
    }
    let made = Arc::new(Mutex::new(Vec::new()));
    let busy_inside = Arc::new(AtomicU64::new(0));
    let reports = std::thread::scope(|s| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| transitioning.store(true, Ordering::SeqCst));
        let c = &c;
        let (inside, transitioning, made, busy_inside) =
            (inside.clone(), transitioning.clone(), made.clone(), busy_inside.clone());
        let run = s.spawn(move || {
            {
                c.on_transition(move |transition| {
                    transitioning.store(true, Ordering::SeqCst);
                    if inside.load(Ordering::SeqCst) != 0 {
                        busy_inside.fetch_add(1, Ordering::SeqCst);
                    }
                    // Long enough for the steps of the others to try to start meanwhile.
                    std::thread::sleep(Duration::from_millis(2));
                    made.lock().unwrap().push(transition);
                    transitioning.store(false, Ordering::SeqCst);
                    Ok(())
                });
                crom::run(&[c], activities, vec![]).map(|r| r.activities)
            }
        });
        // Up from the start: configure and activate, then a hundred down and up.
        wait_for("the steps", || steps.load(Ordering::SeqCst) > 20);
        for _ in 0..50 {
            assert_eq!(t.ask("/robot", Transition::Deactivate), TRANSITION_OK);
            assert_eq!(t.state_of("/robot"), Some(State::Inactive));
            assert_eq!(t.ask("/robot", Transition::Activate), TRANSITION_OK);
            let now = steps.load(Ordering::SeqCst);
            wait_for("steps after activating", || steps.load(Ordering::SeqCst) > now);
        }
        stop.store(true, Ordering::SeqCst);
        run.join().unwrap()
    })
    .unwrap();
    assert_eq!(overlaps.load(Ordering::SeqCst), 0, "a step ran during a transition");
    assert_eq!(busy_inside.load(Ordering::SeqCst), 0, "a transition started with a step in progress");
    let made = made.lock().unwrap();
    assert_eq!(made.len(), 102, "configure, activate and a hundred more");
    assert_eq!(&made[..2], &[Transition::Configure, Transition::Activate]);
    // Steps that would have started meanwhile were withheld, not made to wait, and never
    // counted as held: no contract broke (D-182).
    assert!(reports.iter().map(|r| r.withheld).sum::<u64>() > 0, "{reports:?}");
    assert!(reports.iter().all(|r| r.held == 0), "{reports:?}");
}

// Stops a writer and shuts a component down if the test fails while they run, so that both end.
struct ShutsDown<'a>(&'a TestDomain, &'a str, &'a AtomicBool);

impl Drop for ShutsDown<'_> {
    fn drop(&mut self) {
        if std::thread::panicking() {
            self.2.store(false, Ordering::SeqCst);
            let _ = crom_shm::request(&self.0.status_of(self.1), Transition::Shutdown as u64, LONG);
        }
    }
}

// D-182: a cycle given to a transition is withheld, one whose input broke its freshness
// contract is held; one run with both counts each in its own counter.
#[test]
fn a_transition_withholds_cycles_and_a_stale_input_holds_them() {
    let t = TestDomain::new();
    let mut robot = t.component("robot");
    let mut cmd = robot.connect_in::<Text>("/cmd").unwrap();
    cmd.set_max_age(Some(Duration::from_millis(50)));
    let mut commander = t.component("commander");
    let mut out = commander.connect_out::<Text>("/cmd").unwrap();
    let steps = Arc::new(AtomicU64::new(0));
    // Two activities: whichever does not drive the life cycle has cycles due during its code.
    let mut a = robot.activity("a", every(1).realtime(crom::Realtime::IfPermitted)).unwrap();
    {
        let steps = steps.clone();
        a.step(cmd, move |_, cmd| {
            cmd.get()?;
            steps.fetch_add(1, Ordering::SeqCst);
            Ok(())
        })
        .unwrap();
    }
    let mut b = robot.activity("b", every(1)).unwrap();
    b.step((), |_, ()| Ok(())).unwrap();
    // Long enough for several cycles of the activities to be due meanwhile.
    robot.on_transition(|_| {
        std::thread::sleep(Duration::from_millis(5));
        Ok(())
    });
    let page = |t: &TestDomain, name: &str| crom_shm::read_status(&t.status_of(name)).unwrap().unwrap().status;
    let both = |t: &TestDomain| {
        let (a, b) = (page(t, "/robot:a"), page(t, "/robot:b"));
        (a.held, b.held, a.withheld + b.withheld)
    };
    let writing = AtomicBool::new(true);
    let report = std::thread::scope(|s| {
        let (t, writing, steps) = (&t, &writing, &steps);
        s.spawn(move || {
            // Real time where permitted: data fresher than its 50 ms on a loaded machine too.
            let _rt = crom_shm::rt::RealTime::enter(20, None).ok();
            while writing.load(Ordering::SeqCst) {
                out.set(&Text("go".into())).unwrap();
                std::thread::sleep(Duration::from_millis(5));
            }
        });
        let run = s.spawn(|| crom::run(&[&robot], vec![a, b], vec![]));
        let _ends = ShutsDown(t, "/robot", writing);
        wait_for("the steps", || steps.load(Ordering::SeqCst) > 20);
        // Transitions with fresh data: withheld cycles, none held.
        for _ in 0..5 {
            assert_eq!(t.ask("/robot", Transition::Deactivate), TRANSITION_OK);
            assert_eq!(t.ask("/robot", Transition::Activate), TRANSITION_OK);
            let now = steps.load(Ordering::SeqCst);
            wait_for("steps after activating", || steps.load(Ordering::SeqCst) > now);
        }
        // None held: in real time (a loaded machine may make the data stale for real: 16.18).
        let (a_held, b_held, given) = both(t);
        assert!(given > 0 && b_held == 0 && (a_held == 0 || !realtime()), "{:?}", both(t));
        // The input goes stale with no transition: held cycles of its activity, none withheld.
        writing.store(false, Ordering::SeqCst);
        wait_for("held cycles", || both(t).0 > 5);
        assert_eq!((both(t).1, both(t).2), (0, given));
        assert_eq!(t.ask("/robot", Transition::Shutdown), TRANSITION_OK);
        run.join().unwrap()
    })
    .unwrap();
    let reports = &report.activities;
    assert!(reports.iter().all(|r| r.stop == Stop::Finalized), "{reports:?}");
    let [a, b] = [&reports[0], &reports[1]];
    assert!(a.held > 5 && b.held == 0 && a.withheld + b.withheld > 0 && a.steps > 20, "{reports:?}");
}

#[test]
fn a_cycle_is_never_held_by_the_activation_that_starts_it() {
    // An activity is seen active once its activation is over: none of its cycles is withheld
    // by it, so `max_cycles(n)` gives n steps when nothing else holds the component.
    let t = TestDomain::new();
    let c = t.component("robot");
    for run in 0..100 {
        let mut counted = c.activity("count", every(1)).unwrap();
        counted.step((), |_, _| Ok(())).unwrap();
        let mut once = c.activity("once", every(1).max_cycles(1)).unwrap();
        once.step((), |_, _| Ok(())).unwrap();
        let reports = crom::run(&[&c], vec![counted, once], vec![]).map(|r| r.activities).unwrap();
        assert_eq!((reports[1].steps, reports[1].held, reports[1].withheld), (1, 0, 0), "run {run}: {reports:?}");
    }
}

#[test]
fn a_refused_transition_leaves_every_activity_working() {
    let t = TestDomain::new();
    let c = t.component("robot");
    let steps = Arc::new(AtomicU64::new(0));
    let stop = Arc::new(AtomicBool::new(false));
    let mut worker = c.activity("worker", every(1)).unwrap();
    {
        let (steps, stop) = (steps.clone(), stop.clone());
        worker
            .step((), move |ctx, _| {
                steps.fetch_add(1, Ordering::SeqCst);
                if stop.load(Ordering::SeqCst) {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap();
    }
    std::thread::scope(|s| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        let c = &c;
        let run = s.spawn(move || {
            c.on_transition(|transition| match transition {
                Transition::Deactivate => Err(crom::refuse("not now")),
                _ => Ok(()),
            });
            crom::run(&[c], vec![worker], vec![]).map(|r| r.activities)
        });
        wait_for("the steps", || steps.load(Ordering::SeqCst) > 5);
        assert_ne!(t.ask("/robot", Transition::Deactivate), TRANSITION_OK);
        assert_eq!(t.state_of("/robot"), Some(State::Active));
        // The barrier was let go: the steps go on.
        let now = steps.load(Ordering::SeqCst);
        wait_for("steps after the refusal", || steps.load(Ordering::SeqCst) > now + 5);
        stop.store(true, Ordering::SeqCst);
        run.join().unwrap().unwrap();
    });
}

#[test]
fn shutting_the_component_down_ends_every_activity() {
    let t = TestDomain::new();
    let c = t.component("robot");
    let started = Arc::new(AtomicU64::new(0));
    let mut activities = Vec::new();
    for name in ["one", "two"] {
        let mut activity = c.activity(name, every(5)).unwrap();
        let started = started.clone();
        activity
            .step((), move |_, _| {
                started.fetch_add(1, Ordering::SeqCst);
                Ok(())
            })
            .unwrap();
        activities.push(activity);
    }
    let reports = std::thread::scope(|s| {
        // On a failed assertion the run is shut down, and the scope returns.
        let domain = t.domain();
        let _end = crom::testing::shutdown_on_panic(&domain, &["/robot"]);
        let c = &c;
        let run = s.spawn(move || crom::run(&[c], activities, vec![]).map(|r| r.activities));
        wait_for("the steps", || started.load(Ordering::SeqCst) > 4);
        assert_eq!(t.ask("/robot", Transition::Shutdown), TRANSITION_OK);
        run.join().unwrap()
    })
    .unwrap();
    assert!(reports.iter().all(|r| r.stop == Stop::Finalized), "{reports:?}");
}

#[test]
fn loops_run_components_in_order_in_their_own_thread_with_one_life_cycle() {
    let t = TestDomain::new();
    let system = t.component("system");
    let (mut a, mut b) = (t.component("a"), t.component("b"));
    a.follow(&system).unwrap();
    b.follow(&system).unwrap();
    let out = a.connect_out::<Text>("/relay").unwrap();
    let input = b.connect_in::<Text>("/relay").unwrap();
    let order = Arc::new(Mutex::new(Vec::new()));
    let transitioning = Arc::new(AtomicBool::new(false));
    let overlaps = Arc::new(AtomicU64::new(0));
    let threads = Arc::new(Mutex::new(Vec::new()));
    let mut fast = Chain::new("fast", every(2));
    assert_eq!(fast.name(), "fast");
    {
        let (order, transitioning, overlaps, threads) =
            (order.clone(), transitioning.clone(), overlaps.clone(), threads.clone());
        fast.add(&a, out, move |ctx, out| {
            if transitioning.load(Ordering::SeqCst) {
                overlaps.fetch_add(1, Ordering::SeqCst);
            }
            threads.lock().unwrap().push(std::thread::current().id());
            order.lock().unwrap().push(format!("a{}", ctx.number()));
            out.set(&Text(ctx.number().to_string()))?;
            Ok(())
        })
        .unwrap();
    }
    {
        let (order, threads) = (order.clone(), threads.clone());
        fast.add(&b, input, move |ctx, input| {
            threads.lock().unwrap().push(std::thread::current().id());
            // What a published in this same cycle is here already.
            let seen = input.get()?.map(|t| t.0.clone());
            order.lock().unwrap().push(format!("b{}:{}", ctx.number(), seen.unwrap_or_default()));
            if ctx.number() >= 200 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap()
        .hz(250.0);
    }
    let mut watcher = system.activity("watch", every(5)).unwrap();
    watcher.step((), |_, _| Ok(())).unwrap();
    let made = Arc::new(AtomicU64::new(0));
    let reports = std::thread::scope(|s| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| transitioning.store(true, Ordering::SeqCst));
        let system = &system;
        let (transitioning, made) = (transitioning.clone(), made.clone());
        let run = s.spawn(move || {
            system.on_transition(move |_| {
                transitioning.store(true, Ordering::SeqCst);
                std::thread::sleep(Duration::from_millis(3));
                made.fetch_add(1, Ordering::SeqCst);
                transitioning.store(false, Ordering::SeqCst);
                Ok(())
            });
            crom::run(&[system], vec![watcher], vec![fast])
        });
        wait_for("the loop", || order.lock().unwrap().len() > 20);
        for _ in 0..10 {
            assert_eq!(t.ask("/system", Transition::Deactivate), TRANSITION_OK);
            assert_eq!(t.ask("/system", Transition::Activate), TRANSITION_OK);
        }
        run.join().unwrap()
    })
    .unwrap();
    assert_eq!(overlaps.load(Ordering::SeqCst), 0, "a stage ran during a transition");
    assert_eq!(made.load(Ordering::SeqCst), 22, "configure, activate and twenty more");
    // b ran when its rate said (every other cycle of the loop), after a, on what a published.
    // A transition that begins between the two holds a (it would start during it) and not b
    // (it starts after): then b runs on what a published before, as when a contract holds a.
    let order = order.lock().unwrap();
    let a_held = reports.chains[0].stages[0].1.withheld;
    let mut after_a_held = 0;
    for (i, entry) in order.iter().enumerate() {
        if let Some(rest) = entry.strip_prefix('b') {
            // b counts its own cycles (half as many); it runs right after a, on what a
            // published in that same cycle of the loop.
            let (_, seen) = rest.split_once(':').unwrap();
            if order[i - 1].starts_with('b') {
                after_a_held += 1;
                continue;
            }
            assert_eq!(order[i - 1], format!("a{seen}"), "b right after a, seeing what a just published");
        }
    }
    assert!(after_a_held <= a_held, "b ran alone {after_a_held} times, but a was withheld only {a_held}");
    assert!(reports.chains[0].stages.iter().all(|(_, r)| r.held == 0), "{reports:?}");
    // One thread for the whole loop, not this one.
    let threads = threads.lock().unwrap();
    assert!(threads.iter().all(|id| *id == threads[0]) && threads[0] != std::thread::current().id());
    // The loop ended; the activity ended with it.
    assert_eq!(reports.chains.len(), 1);
    assert_eq!(reports.activities[0].stop, Stop::Together);
    assert_eq!(reports.chains[0].stages.len(), 2);
}

#[test]
fn what_a_chain_is_given_is_its_own() {
    let t = TestDomain::new();
    let mut c = t.component("robot");
    let out = Arc::new(Mutex::new(c.connect_out::<Text>("/news").unwrap()));
    let mut owner = Chain::new("owner", every(2));
    owner.add(&c, Shared(out.clone()), |_, _| Ok(())).unwrap();
    // The same output to a second loop: refused, saying whose it is.
    let mut other = Chain::new("other", every(2));
    match other.add(&c, Shared(out.clone()), |_, _| Ok(())) {
        Err(Error::Activity { what, .. }) => assert!(what.contains("'owner'"), "{what}"),
        other => panic!("{other:?}"),
    }
    let empty = Chain::new("empty", every(2));
    assert!(matches!(crom::run(&[&c], vec![], vec![empty]), Err(Error::Cycle { .. })));
}

#[test]
fn a_chain_is_traced_as_a_whole_next_to_its_steps() {
    // `crom trace` shows each cycle of a loop of a run, from its first stage to its last,
    // under `<component>:chain.<name>` (D-143): what the stages take together, and how late
    // the loop itself starts. Read while it runs, from the traces of the domain.
    let t = TestDomain::new();
    let (system, sense, act) = (t.component("system"), t.component("sense"), t.component("act"));
    let trace_dir = t.domain().trace_dir();
    type Spans = Vec<(String, u64, u64, u64)>;
    let seen: Mutex<std::collections::BTreeMap<String, Spans>> = Mutex::new(Default::default());
    let before = crom::monotonic_now_ns();
    let mut fast = Chain::new("fast", every(10));
    fast.add(&sense, (), |_, ()| {
        std::thread::sleep(Duration::from_millis(1));
        Ok(())
    })
    .unwrap();
    fast.add(&act, (), |ctx, ()| {
        std::thread::sleep(Duration::from_millis(2));
        if ctx.number() >= 12 {
            let mut seen = seen.lock().unwrap();
            for (_, mut reader) in crom_shm::scan_traces(&trace_dir).unwrap() {
                assert_eq!((reader.pid(), reader.alive()), (std::process::id(), true));
                let spans = seen.entry(reader.owner().to_string()).or_default();
                reader.read(|s| spans.push((s.name.to_string(), s.start_ns, s.end_ns, s.extra)));
            }
            ctx.stop();
        }
        Ok(())
    })
    .unwrap();
    // A second loop of the same run has a trace of its own.
    let mut slow = Chain::new("slow", every(20));
    slow.add(&system, (), |_, ()| Ok(())).unwrap().cycle("watch");
    let reports = crom::run(&[&system], vec![], vec![fast, slow]).unwrap();
    let after = crom::monotonic_now_ns();
    let seen = seen.lock().unwrap();
    let names: Vec<&str> = seen.keys().map(String::as_str).collect();
    assert_eq!(names, ["/act", "/sense", "/system", "/system:chain.fast", "/system:chain.slow", "/system:watch"]);

    let steps = |owner: &str| -> Spans { seen[owner].iter().filter(|s| s.0 == "step").cloned().collect() };
    let (whole, first, last) = (steps("/system:chain.fast"), steps("/sense"), steps("/act"));
    // Read from the last stage of cycle 12: the eleven whole cycles before it, the twelve
    // steps of the first stage and the eleven of the last.
    assert_eq!((whole.len(), first.len(), last.len()), (11, 12, 11), "{seen:?}");
    assert!(seen["/system:chain.fast"].iter().all(|s| s.0 == "step"), "nothing but its cycles: {seen:?}");
    for (i, (_, start, end, scheduled)) in whole.iter().enumerate() {
        assert!(before <= *scheduled && scheduled <= start && start < end && *end <= after, "{whole:?}");
        // A cycle of the loop holds the steps of its stages, one after the other.
        assert!(end - start >= 3_000_000, "1 ms and 2 ms of work in each: {whole:?}");
        assert!(*start <= first[i].1 && first[i].2 <= last[i].1 && last[i].2 <= *end, "{whole:?} {first:?} {last:?}");
    }
    // Whole periods apart: the schedule of the loop, of which the stages are part.
    assert!(whole.windows(2).all(|w| w[1].3 > w[0].3 && (w[1].3 - w[0].3) % 10_000_000 == 0), "{whole:?}");
    assert!(!steps("/system:chain.slow").is_empty() || reports.chains[1].whole.steps <= 1, "{seen:?}");
    assert_eq!(reports.chains[0].whole.steps, 12);
    // Nothing is left behind.
    assert!(crom_shm::scan_traces(&trace_dir).unwrap().is_empty());
}

#[test]
fn a_sequence_that_is_no_chain_of_a_run_has_no_trace_of_its_own() {
    // It has no name to be told by: only its components are traced, as before.
    let t = TestDomain::new();
    let (a, b) = (t.component("a"), t.component("b"));
    let trace_dir = t.domain().trace_dir();
    let owners: Mutex<Vec<String>> = Mutex::new(Vec::new());
    let mut alone = Chain::new("alone", every(2).max_cycles(5));
    alone.add(&a, (), |_, ()| Ok(())).unwrap();
    alone
        .add(&b, (), |_, ()| {
            let mut found: Vec<String> =
                crom_shm::scan_traces(&trace_dir).unwrap().iter().map(|(_, r)| r.owner().to_string()).collect();
            found.sort();
            *owners.lock().unwrap() = found;
            Ok(())
        })
        .unwrap();
    alone.run_alone().unwrap();
    assert_eq!(*owners.lock().unwrap(), ["/a", "/b"]);
}

#[test]
fn crom_ps_tells_the_chain_of_each_step_and_who_drives_the_life_cycle() {
    // What `crom ps` shows of a run: `[chain rt]` next to each stage, `[drives the life
    // cycle]` next to the cycles that do; read while it runs, from the status pages.
    let t = TestDomain::new();
    let (system, sensor) = (t.component("system"), t.component("sensor"));
    let seen: Mutex<Vec<(String, String)>> = Mutex::new(Vec::new());
    let mut rt = Chain::new("rt", every(1));
    rt.add(&sensor, (), |_, ()| Ok(())).unwrap().cycle("rt");
    let mut idle = system.activity("idle", every(5)).unwrap();
    idle.step((), |ctx, ()| {
        let found = crom_shm::scan_status(&t.domain().status_dir()).unwrap();
        let mut roles: Vec<(String, String)> = found.into_iter().map(|(_, i)| (i.name, i.role)).collect();
        roles.sort();
        // The page of a stage is there a moment before its loop starts and says whose it is:
        // what is read is the run once it is under way, or what there is after a second.
        let started = roles.iter().any(|(_, role)| role.starts_with("chain "));
        if roles.len() >= 3 && (started || ctx.number() >= 200) {
            *seen.lock().unwrap() = roles;
            ctx.stop();
        }
        Ok(())
    })
    .unwrap();
    crom::run(&[&system], vec![idle], vec![rt]).unwrap();
    assert_eq!(
        *seen.lock().unwrap(),
        [
            ("/sensor:rt".to_string(), "chain rt".to_string()),
            ("/system".to_string(), "drives the life cycle".to_string()),
            ("/system:idle".to_string(), String::new()),
        ]
    );
}

#[test]
fn among_several_activities_an_output_is_written_only_by_the_one_that_owns_it() {
    // D-161: an output reached from the step (a member of a class) is owned by the activity
    // that names it; with several activities, one named by none is written by none of them.
    let t = TestDomain::new();
    let mut c = t.component("robot");
    let out = Arc::new(Mutex::new(c.connect_out::<Text>("/cmd").unwrap()));
    let make = |c: &Component<MemorySource>, owned: bool| {
        let mut writer = c.activity("writer", every(2)).unwrap();
        if owned {
            writer.owns(&mut Shared(out.clone())).unwrap();
        }
        let o = out.clone();
        let writes = Arc::new(AtomicU64::new(0));
        let w = writes.clone();
        writer
            .step((), move |ctx, _| {
                o.lock().unwrap().set(&Text("go".into()))?;
                if w.fetch_add(1, Ordering::SeqCst) + 1 >= 5 {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap();
        let mut other = c.activity("other", every(2)).unwrap();
        other.step((), |_, _| Ok(())).unwrap();
        (writer, other, writes)
    };
    let (writer, other, writes) = make(&c, false);
    let err = crom::run(&[&c], vec![writer, other], vec![]).unwrap_err();
    assert!(matches!(err, Error::Activity { ref what, .. } if what.contains("/robot:writer")), "{err}");
    assert_eq!(writes.load(Ordering::SeqCst), 0);
    // Named by the one that writes it: written.
    let (writer, other, writes) = make(&c, true);
    crom::run(&[&c], vec![writer, other], vec![]).unwrap();
    assert_eq!(writes.load(Ordering::SeqCst), 5);
    // A component with one activity names nothing: it writes what it reaches.
    let mut lone = t.component("lone");
    let lone_out = Arc::new(Mutex::new(lone.connect_out::<Text>("/lone").unwrap()));
    let mut single = lone.activity("single", every(2)).unwrap();
    let (o, n) = (lone_out.clone(), Arc::new(AtomicU64::new(0)));
    single
        .step((), move |ctx, _| {
            o.lock().unwrap().set(&Text("alone".into()))?;
            if n.fetch_add(1, Ordering::SeqCst) + 1 >= 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    crom::run(&[&lone], vec![single], vec![]).unwrap();
}

// D-174: a reaction of an activity (here, to a stale input) is made by the cycle that drives
// its component, with the component's code, as in a run of the component itself.
#[test]
fn a_reaction_of_an_activity_takes_its_component_through_its_code() {
    // The component's declared schedule makes it itself (D-174); an activity of it posts it to
    // the cycle that drives the component.
    for declared in [true, false] {
        reaction_through_the_code(declared);
    }
}

fn reaction_through_the_code(declared: bool) {
    let t = TestDomain::new();
    let mut actuator = t.component("actuator");
    let mut cmd = actuator.connect_in::<Text>("/cmd").unwrap();
    cmd.set_max_age(Some(Duration::from_millis(60)));
    let told = Arc::new(Mutex::new(Vec::new()));
    let code = told.clone();
    actuator.on_transition(move |transition| {
        code.lock().unwrap().push(transition);
        Ok(())
    });
    let schedule = every(10).on_stale(crom::Miss::Deactivate, 1);
    let mut own = if declared { actuator.schedule(schedule) } else { actuator.activity("apply", schedule) }.unwrap();
    own.step(cmd, |_, cmd| cmd.get().map(|_| ())).unwrap();
    let mut commander = t.component("commander");
    let mut out = commander.connect_out::<Text>("/cmd").unwrap();
    std::thread::scope(|s| {
        let t = &t;
        let told = told.clone();
        s.spawn(move || {
            for _ in 0..10 {
                out.set(&Text("go".into())).unwrap();
                std::thread::sleep(Duration::from_millis(20));
            }
            // Silent: the input goes stale, and the reaction deactivates the component.
            wait_for("the reaction", || told.lock().unwrap().contains(&Transition::Deactivate));
            assert_eq!(t.state_of("/actuator"), Some(State::Inactive));
            assert_eq!(t.ask("/actuator", Transition::Shutdown), TRANSITION_OK);
        });
        let reports = crom::run(&[&actuator], vec![own], vec![]).unwrap();
        assert_eq!(reports.activities[0].stop, Stop::Finalized, "{reports:?}");
    });
    let told = told.lock().unwrap();
    assert!(told.starts_with(&[Transition::Configure, Transition::Activate, Transition::Deactivate]), "{told:?}");
}

// The code of the transitions of a component uses what its cycles use (8.9, 9): a guarded
// state shared by its activities, declared with Component::uses or by its users, is reached
// from that code while they run, every time; the transitions of another component of the run,
// which does not use it, are refused it every time.
#[test]
fn the_transitions_of_a_component_use_the_guarded_states_its_activities_use() {
    let t = TestDomain::new();
    let robot = t.component("robot");
    let other = t.component("other");
    let mut a = robot.activity("a", every(1).realtime(crom::Realtime::IfPermitted)).unwrap();
    let mut b = robot.activity("b", every(2)).unwrap();
    let mut idle = other.activity("idle", every(5)).unwrap();
    let map = crom::Guarded::new("map", 0u64, &[]).unwrap();
    robot.uses(&map);
    let plan = crom::Guarded::new("plan", 0u64, &[a.owner(), b.owner()]).unwrap();
    let (steps, stop) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicBool::new(false)));
    for activity in [&mut a, &mut b] {
        let (map, plan, steps, stop) = (map.clone(), plan.clone(), steps.clone(), stop.clone());
        activity
            .step((), move |ctx, _| {
                map.with(|v| *v += 1)?;
                plan.with(|v| *v += 1)?;
                steps.fetch_add(1, Ordering::SeqCst);
                if stop.load(Ordering::SeqCst) {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap();
    }
    idle.step((), |_, _| Ok(())).unwrap();
    // What each transition found: its own (robot) and another component's (other).
    let (reached, refused) = (Arc::new(AtomicU64::new(0)), Arc::new(Mutex::new(Vec::new())));
    {
        let (map, plan, reached, refused) = (map.clone(), plan.clone(), reached.clone(), refused.clone());
        robot.on_transition(move |_| {
            match (map.with(|v| *v), plan.with(|v| *v)) {
                (Ok(_), Ok(_)) => reached.fetch_add(1, Ordering::SeqCst),
                other => {
                    refused.lock().unwrap().push(format!("robot: {other:?}"));
                    0
                }
            };
            Ok(())
        });
    }
    let others = Arc::new(AtomicU64::new(0));
    {
        let (map, others, refused) = (map.clone(), others.clone(), refused.clone());
        other.on_transition(move |_| {
            match map.with(|_| ()) {
                Err(Error::Activity { what, .. }) if what.contains("a, b") => others.fetch_add(1, Ordering::SeqCst),
                found => {
                    refused.lock().unwrap().push(format!("other: {found:?}"));
                    0
                }
            };
            Ok(())
        });
    }
    std::thread::scope(|s| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        let run = s.spawn(|| crom::run(&[&robot, &other], vec![a, b, idle], vec![]).map(|r| r.activities));
        wait_for("the steps", || steps.load(Ordering::SeqCst) > 20);
        for _ in 0..20 {
            assert_eq!(t.ask("/robot", Transition::Deactivate), TRANSITION_OK);
            assert_eq!(t.ask("/robot", Transition::Activate), TRANSITION_OK);
            assert_eq!(t.ask("/other", Transition::Deactivate), TRANSITION_OK);
            assert_eq!(t.ask("/other", Transition::Activate), TRANSITION_OK);
            let now = steps.load(Ordering::SeqCst);
            wait_for("steps after activating", || steps.load(Ordering::SeqCst) > now);
        }
        stop.store(true, Ordering::SeqCst);
        run.join().unwrap().unwrap();
    });
    assert_eq!(*refused.lock().unwrap(), Vec::<String>::new());
    // Configure and activate, and forty more, while the activities ran.
    assert_eq!(reached.load(Ordering::SeqCst), 42);
    assert!(others.load(Ordering::SeqCst) >= 40, "{}", others.load(Ordering::SeqCst));
}

// A follower's code for the transitions of its group uses what its own activities use (8.9),
// while they run; not what only the leader's use.
#[test]
fn the_code_of_a_follower_uses_the_guarded_states_of_its_own_activities() {
    let t = TestDomain::new();
    let robot = t.component("robot");
    let mut arm = t.component("arm");
    let wheels = crom::Guarded::new("wheels", 0u64, &[]).unwrap();
    let joints = crom::Guarded::new("joints", 0u64, &[]).unwrap();
    let found = Arc::new(Mutex::new(Vec::new()));
    {
        let (wheels, joints, found) = (wheels.clone(), joints.clone(), found.clone());
        arm.follow_with(&robot, move |_| {
            let own = joints.with(|_| ()).is_ok();
            let leaders = matches!(wheels.with(|_| ()), Err(Error::Activity { .. }));
            found.lock().unwrap().push((own, leaders));
            Ok(())
        })
        .unwrap();
    }
    robot.uses(&wheels);
    arm.uses(&joints);
    let mut drive = robot.activity("drive", every(1)).unwrap();
    let mut reach = arm.activity("reach", every(1)).unwrap();
    let (steps, stop) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicBool::new(false)));
    for (activity, state) in [(&mut drive, wheels.clone()), (&mut reach, joints.clone())] {
        let (steps, stop) = (steps.clone(), stop.clone());
        activity
            .step((), move |ctx, _| {
                state.with(|v| *v += 1)?;
                steps.fetch_add(1, Ordering::SeqCst);
                if stop.load(Ordering::SeqCst) {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap();
    }
    std::thread::scope(|s| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        let run = s.spawn(|| crom::run(&[&robot, &arm], vec![drive, reach], vec![]).map(|r| r.activities));
        wait_for("the steps", || steps.load(Ordering::SeqCst) > 20);
        for _ in 0..5 {
            assert_eq!(t.ask("/robot", Transition::Deactivate), TRANSITION_OK);
            assert_eq!(t.ask("/robot", Transition::Activate), TRANSITION_OK);
        }
        stop.store(true, Ordering::SeqCst);
        run.join().unwrap().unwrap();
    });
    let found = found.lock().unwrap();
    // Configure and activate, and ten more, while the activities ran.
    assert_eq!(found.len(), 12, "{found:?}");
    assert!(found.iter().all(|f| *f == (true, true)), "{found:?}");
}

// ---- What fmrico met writing programs by hand (D-179) ----

#[test]
fn each_report_carries_the_name_of_what_ran() {
    let t = TestDomain::new();
    let c = t.component("named");
    let mut a = c.activity("fast", every(2)).unwrap();
    a.step((), |_, _| Ok(())).unwrap();
    let mut b = c.activity("slow", every(5)).unwrap();
    b.step((), |ctx, _| {
        if ctx.number() == 2 {
            ctx.stop();
        }
        Ok(())
    })
    .unwrap();
    let reports = crom::run(&[&c], vec![a, b], vec![]).unwrap();
    let names: Vec<&str> = reports.activities.iter().map(|r| r.name.as_str()).collect();
    assert_eq!(names, ["/named:fast", "/named:slow"]);
    // The schedule of a component is its one cycle, named as the component (8.31).
    let declared = t.component("declared");
    let mut own = declared.schedule(every(2)).unwrap();
    own.step((), |ctx, _| {
        if ctx.number() == 2 {
            ctx.stop();
        }
        Ok(())
    })
    .unwrap();
    let reports = crom::run(&[&declared], vec![own], vec![]).unwrap();
    assert_eq!(reports.activities.iter().map(|r| r.name.as_str()).collect::<Vec<_>>(), ["/declared"]);
}

// Whether this machine lets a thread run real time. When a cycle wakes is promised only to
// real-time cycles: without it a test asserts only what holds on any load (16, timing rule).
fn realtime() -> bool {
    std::thread::spawn(|| crom_shm::rt::RealTime::enter(1, None).is_ok()).join().unwrap()
}

// When each step of `activities` (period, offset) started, after the origin of their run: in
// real time where the machine permits it.
fn starts(activities: &[(u64, u64)], cycles: u64) -> Vec<Vec<Instant>> {
    let t = TestDomain::new();
    let c = t.component("grid");
    let seen = Arc::new(Mutex::new(vec![Vec::new(); activities.len()]));
    let mut made = Vec::new();
    for (i, (period, offset)) in activities.iter().enumerate() {
        let schedule = every(*period).offset(Duration::from_millis(*offset)).realtime(crom::Realtime::IfPermitted);
        let mut a = c.activity(&format!("a{i}"), schedule).unwrap();
        let seen = seen.clone();
        a.step((), move |ctx, _| {
            seen.lock().unwrap()[i].push(Instant::now());
            if i == 0 && ctx.number() == cycles {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
        made.push(a);
    }
    crom::run(&[&c], made, vec![]).unwrap();
    let seen = seen.lock().unwrap().clone();
    seen
}

#[test]
fn the_periodic_activities_of_a_run_share_its_origin() {
    // Five of the same rate fall on the same instants (each was made at its own time before
    // the run): every start is a whole number of periods after the first one, give or take
    // the wake-up of a loaded machine; one whose thread came late starts a period later, on
    // the same instants.
    // How far each start is from the instants they share, in their period: measured from the
    // phase most starts are near, not from one start (the first may itself be late).
    let phase = |seen: &[Vec<Instant>], period: u64| {
        let p = period * 1_000_000;
        let t0 = seen[0][0];
        let phases: Vec<u64> =
            seen.iter().flatten().map(|t| t.saturating_duration_since(t0).as_nanos() as u64 % p).collect();
        let apart = |a: u64, b: u64| {
            let d = a.abs_diff(b);
            d.min(p - d)
        };
        let middle = *phases.iter().min_by_key(|&&r| phases.iter().map(|&x| apart(x, r)).sum::<u64>()).unwrap();
        let mut off: Vec<Duration> = phases.iter().map(|&x| Duration::from_nanos(apart(x, middle))).collect();
        off.sort();
        off
    };
    // Without real time when a thread wakes is the machine's: the run is made, nothing more.
    let rt = realtime();
    let seen = starts(&[(50, 0), (50, 0), (50, 0), (50, 0), (50, 0)], 6);
    let off = phase(&seen, 50);
    assert!(
        !rt || (off[off.len() / 2] < Duration::from_millis(2) && off[off.len() * 9 / 10] < Duration::from_millis(8)),
        "{off:?}"
    );
    // A faster one of a multiple rate falls on the same instants too.
    let seen = starts(&[(40, 0), (20, 0)], 5);
    let off = phase(&seen, 20);
    assert!(!rt || off[off.len() / 2] < Duration::from_millis(2), "{off:?}");
}

#[test]
fn an_offset_shifts_an_activity_from_the_origin_of_its_run() {
    let seen = starts(&[(60, 0), (60, 20), (60, 40)], 6);
    // How far, in the period, one activity's starts fall after another's: by their phase, not
    // by their number (a thread that came late begins a period later, on the same instants);
    // the median, as a loaded machine delays a wake-up now and then.
    let period = Duration::from_millis(60).as_nanos();
    let median = |from: usize, to: usize| {
        let t0 = seen[from][0];
        let phase = |t: &Instant| t.saturating_duration_since(t0).as_nanos() % period;
        let mut gaps: Vec<Duration> = seen[to]
            .iter()
            .flat_map(|b| seen[from].iter().map(move |a| (a, b)))
            .filter(|(a, b)| *b >= *a && b.duration_since(**a) < Duration::from_millis(60))
            .map(|(a, b)| Duration::from_nanos(((phase(b) + period - phase(a)) % period) as u64))
            .collect();
        gaps.sort();
        gaps.get(gaps.len() / 2).copied().unwrap_or_default()
    };
    let near = |d: Duration| d > Duration::from_millis(15) && d < Duration::from_millis(25);
    let rt = realtime();
    assert!(!rt || (near(median(0, 1)) && near(median(1, 2))), "{:?} {:?} {seen:?}", median(0, 1), median(1, 2));
}

#[test]
fn an_offset_and_a_priority_are_checked_and_carried_by_the_contract() {
    use crom::contract::ExecutionContract;
    use crom::Realtime;
    let wrong = |s: Schedule| s.validate().unwrap_err().to_string();
    assert!(wrong(every(10).offset(Duration::from_millis(10))).contains("not within its period"));
    assert!(wrong(Schedule::on_data().offset(Duration::from_millis(1))).contains("it has none"));
    assert!(Schedule::on_data().validate().is_ok(), "no clock, no offset: nothing to say");
    assert!(wrong(every(10).priority(40)).contains("without real time"));
    assert!(wrong(every(10).realtime(Realtime::IfPermitted).priority(0)).contains("not a real-time priority"));
    assert!(wrong(every(10).realtime(Realtime::IfPermitted).priority(91)).contains("not a real-time priority"));
    // The one given is the one used; without one, the one its deadline gives.
    let given = ExecutionContract::of(&every(10).realtime(Realtime::IfPermitted).priority(42)).unwrap();
    assert_eq!(given.executor.priority, Some(42));
    let computed = ExecutionContract::of(&every(10).realtime(Realtime::IfPermitted)).unwrap();
    assert_eq!(computed.executor.priority, Some(crom::rt::priority_for(10_000_000)));
    assert!(given.canonical().contains("priority: 42"), "{}", given.canonical());
}

#[test]
fn a_mailbox_wakes_an_activity_as_a_topic_does() {
    let t = TestDomain::new();
    let c = t.component("boxed");
    let mailbox = crom::MailboxBytes::new("numbers", 8, 16).unwrap();
    let receiver = mailbox.receiver().unwrap();
    let sender = mailbox.sender();
    let woke = Arc::new(Mutex::new(Vec::new()));
    let sent = Arc::new(Mutex::new(Vec::<Instant>::new()));
    let mut a = c.activity("listen", Schedule::on_data().max_cycles(3).handle_signals(false)).unwrap();
    {
        let woke = woke.clone();
        a.step(receiver, move |_, receiver: &mut crom::MailboxBytesReceiver| {
            let mut n = 0;
            while receiver.take()?.is_some() {
                n += 1;
            }
            woke.lock().unwrap().push((Instant::now(), n));
            Ok(())
        })
        .unwrap();
    }
    let speaking = {
        let sent = sent.clone();
        std::thread::spawn(move || {
            for _ in 0..3 {
                std::thread::sleep(Duration::from_millis(40));
                sent.lock().unwrap().push(Instant::now());
                assert!(sender.send(b"x").unwrap());
            }
        })
    };
    let reports = crom::run(&[&c], vec![a], vec![]).unwrap();
    speaking.join().unwrap();
    assert_eq!(reports.activities[0].steps, 3);
    let (woke, sent) = (woke.lock().unwrap().clone(), sent.lock().unwrap().clone());
    // Each message woke it at once, alone: no look of its own between them.
    for ((at, n), when) in woke.iter().zip(&sent) {
        assert_eq!(*n, 1, "{woke:?}");
        assert!(at.saturating_duration_since(*when) < Duration::from_millis(15), "{woke:?} {sent:?}");
    }
}
