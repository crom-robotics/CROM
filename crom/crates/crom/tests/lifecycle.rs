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

//! The life cycle of a component: states, transitions asked from outside, and a step
//! that only runs while the component is active.

use crom::{
    Component, Domain, Schedule, Sequence, State, Stop, Transition, TRANSITION_FAILED, TRANSITION_INVALID,
    TRANSITION_OK, TRANSITION_UNKNOWN,
};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const LONG: Duration = Duration::from_secs(20);

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-life-test-{}-{}",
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

    // The status file of component `name`, once it is there.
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

    // Asks for a transition and returns the answer.
    fn ask(&self, name: &str, transition: Transition) -> u64 {
        crom_shm::request(&self.status_of(name), transition as u64, LONG).unwrap()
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

fn wait_for(what: &str, mut done: impl FnMut() -> bool) {
    let deadline = Instant::now() + LONG;
    while !done() {
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn the_table_of_states_and_transitions() {
    use State::*;
    use Transition::*;
    let table = [
        (Configure, Unconfigured, Some(Inactive)),
        (Activate, Inactive, Some(Active)),
        (Deactivate, Active, Some(Inactive)),
        (Cleanup, Inactive, Some(Unconfigured)),
        (Shutdown, Unconfigured, Some(Finalized)),
        (Shutdown, Inactive, Some(Finalized)),
        (Shutdown, Active, Some(Finalized)),
    ];
    for transition in Transition::ALL {
        for state in [Unconfigured, Inactive, Active, Finalized] {
            let expected = table.iter().find(|(t, s, _)| *t == transition && *s == state).and_then(|(_, _, to)| *to);
            assert_eq!(transition.from(state), expected, "{transition:?} from {state:?}");
        }
        assert_eq!(Transition::from_name(transition.name()), Some(transition));
        assert_eq!(Transition::from_code(transition as u64), Some(transition));
    }
    // The error processing of ROS 2: from anywhere but finalized, to unconfigured if its
    // code recovers.
    for state in [Unconfigured, Inactive, Active] {
        assert_eq!(Transition::Error.from(state), Some(Unconfigured), "{state:?}");
    }
    assert_eq!(Transition::Error.from(Finalized), None);
    // The numbers are the ones of lifecycle_msgs.
    assert_eq!((Unconfigured as u64, Inactive as u64, Active as u64, Finalized as u64), (1, 2, 3, 4));
    assert_eq!(
        (Configure as u64, Cleanup as u64, Activate as u64, Deactivate as u64, Shutdown as u64),
        (1, 2, 3, 4, 5)
    );
    assert_eq!((State::from_code(3), State::from_code(0), State::from_code(9)), (Some(Active), None, None));
    assert_eq!((Transition::from_code(0), Transition::from_name("explode")), (None, None));
    assert_eq!(Active.name(), "active");
}

#[test]
fn a_plain_component_is_active_from_the_start_and_obeys_from_outside() {
    let t = TestDomain::new();
    let steps = Arc::new(AtomicU64::new(0));
    let runner = {
        let (mut c, steps) = (t.component("plain"), steps.clone());
        std::thread::spawn(move || {
            // In real time where permitted: what it skips is then only what it is made to.
            c.run(every(1).realtime(crom::Realtime::IfPermitted), (), |_, _| {
                steps.fetch_add(1, Ordering::SeqCst);
                Ok(())
            })
            .unwrap()
        })
    };
    wait_for("the first steps", || steps.load(Ordering::SeqCst) >= 3);
    assert_eq!(t.state_of("/plain"), Some(State::Active));
    // What does not start from the state it is in is refused, and changes nothing.
    assert_eq!(t.ask("/plain", Transition::Configure), TRANSITION_INVALID);
    assert_eq!(t.ask("/plain", Transition::Cleanup), TRANSITION_INVALID);
    assert_eq!(crom_shm::request(&t.status_of("/plain"), 99, LONG).unwrap(), TRANSITION_UNKNOWN);
    assert_eq!(t.state_of("/plain"), Some(State::Active));

    // Deactivated: the step stops running, at once.
    assert_eq!(t.ask("/plain", Transition::Deactivate), TRANSITION_OK);
    assert_eq!(t.state_of("/plain"), Some(State::Inactive), "the state is there with the answer");
    let frozen = steps.load(Ordering::SeqCst);
    std::thread::sleep(Duration::from_millis(30));
    assert_eq!(steps.load(Ordering::SeqCst), frozen, "a step ran while inactive");
    // Activated again: it goes on.
    assert_eq!(t.ask("/plain", Transition::Activate), TRANSITION_OK);
    wait_for("steps after activating", || steps.load(Ordering::SeqCst) > frozen + 3);
    // Down to unconfigured and back up.
    for (transition, state) in [
        (Transition::Deactivate, State::Inactive),
        (Transition::Cleanup, State::Unconfigured),
        (Transition::Configure, State::Inactive),
        (Transition::Activate, State::Active),
    ] {
        assert_eq!(t.ask("/plain", transition), TRANSITION_OK);
        assert_eq!(t.state_of("/plain"), Some(state));
    }
    // Shut down: the run ends, and says why.
    assert_eq!(t.ask("/plain", Transition::Shutdown), TRANSITION_OK);
    let report = runner.join().unwrap();
    assert_eq!(report.stop, Stop::Finalized);
    // Counted as lateness, the 30 ms inactive would skip ~30 ticks of 1 ms; real time keeps
    // the rest on time (without it a loaded machine skips for real, 16.18).
    let rt = std::thread::spawn(|| crom_shm::rt::RealTime::enter(1, None).is_ok()).join().unwrap();
    assert!(report.steps >= 6 && (!rt || report.skipped < 10), "inactivity is not lateness: {report:?}");
    assert!(crom_shm::scan_status(&t.domain().status_dir()).unwrap().is_empty());
}

#[test]
fn a_managed_component_runs_its_code_for_every_transition_and_can_refuse() {
    let t = TestDomain::new();
    let log = Arc::new(Mutex::new(Vec::<String>::new()));
    let refuse = Arc::new(Mutex::new(None::<Transition>));
    let runner = {
        let (mut c, log, refuse) = (t.component("managed"), log.clone(), refuse.clone());
        std::thread::spawn(move || {
            c.start_in(State::Unconfigured);
            {
                let log = log.clone();
                c.on_transition(move |transition| {
                    log.lock().unwrap().push(transition.name().to_string());
                    if *refuse.lock().unwrap() == Some(transition) {
                        return Err(crom::refuse("not now"));
                    }
                    Ok(())
                });
            }
            c.run(every(1), (), |ctx, _| {
                let mut log = log.lock().unwrap();
                if log.last().map(String::as_str) != Some("step") {
                    log.push("step".to_string());
                }
                let _ = ctx.number();
                Ok(())
            })
            .unwrap()
        })
    };
    let logged = || log.lock().unwrap().clone();
    // It waits, unconfigured, without running anything.
    assert_eq!(t.state_of("/managed"), Some(State::Unconfigured));
    std::thread::sleep(Duration::from_millis(20));
    assert_eq!(logged(), Vec::<String>::new());
    assert_eq!(t.ask("/managed", Transition::Activate), TRANSITION_INVALID);
    assert_eq!(logged(), Vec::<String>::new(), "an invalid transition does not reach the component");

    assert_eq!(t.ask("/managed", Transition::Configure), TRANSITION_OK);
    assert_eq!((logged(), t.state_of("/managed")), (vec!["configure".to_string()], Some(State::Inactive)));
    // Refused: it stays where it was, and whoever asked is told.
    *refuse.lock().unwrap() = Some(Transition::Activate);
    assert_eq!(t.ask("/managed", Transition::Activate), TRANSITION_FAILED);
    assert_eq!(t.state_of("/managed"), Some(State::Inactive));
    std::thread::sleep(Duration::from_millis(10));
    assert_eq!(logged(), ["configure", "activate"], "no step ran after a refused activation");
    *refuse.lock().unwrap() = None;
    assert_eq!(t.ask("/managed", Transition::Activate), TRANSITION_OK);
    wait_for("a step", || logged().last().map(String::as_str) == Some("step"));
    assert_eq!(t.ask("/managed", Transition::Deactivate), TRANSITION_OK);
    assert_eq!(t.ask("/managed", Transition::Shutdown), TRANSITION_OK);
    assert_eq!(runner.join().unwrap().stop, Stop::Finalized);
    assert_eq!(logged(), ["configure", "activate", "activate", "step", "deactivate", "shutdown"]);
}

#[test]
fn the_transitions_to_the_starting_state_are_made_like_any_other() {
    let t = TestDomain::new();
    let mut c = t.component("starter");
    // Active by default: configured and activated before the first step. Code for the
    // transitions is enough: nothing else to say besides (D-136, D-161).
    let log = Arc::new(Mutex::new(Vec::new()));
    logging(&mut c, &log, None);
    let report = c.run(every(1).max_cycles(2), (), stepping(&log)).unwrap();
    assert_eq!((taken(&log), report.steps), (vec!["configure", "activate", "step", "step"], 2));

    // If its own code refuses on the way, it stays where it got to, and waits.
    let log = Arc::new(Mutex::new(Vec::new()));
    let t2 = TestDomain::new();
    let asker = {
        let dir = t2.dir.clone();
        std::thread::spawn(move || {
            let t = TestDomain { dir };
            // Refused the first time; asked again from outside, it goes on.
            wait_for("the component to stay inactive", || t.state_of("/stubborn") == Some(State::Inactive));
            std::thread::sleep(Duration::from_millis(10));
            let answer = t.ask("/stubborn", Transition::Activate);
            std::mem::forget(t);
            answer
        })
    };
    let mut c = t2.component("stubborn");
    logging(&mut c, &log, Some(Transition::Activate));
    let report = c.run(every(1).max_cycles(2), (), stepping(&log)).unwrap();
    assert_eq!(asker.join().unwrap(), TRANSITION_OK);
    assert_eq!(taken(&log), ["configure", "activate", "activate", "step", "step"]);
    assert_eq!(report.steps, 2);

    // One that starts inactive, and one that is over before it starts.
    let log = Arc::new(Mutex::new(Vec::new()));
    let mut c = t.component("ender");
    c.start_in(State::Finalized);
    logging(&mut c, &log, None);
    let report = c.run(every(1), (), stepping(&log)).unwrap();
    assert_eq!((taken(&log), report.stop, report.steps), (vec!["shutdown"], Stop::Finalized, 0));
}

// Its code for the transitions writes each one in `log`, refusing `refuse_first` the first
// time it is asked.
fn logging(c: &mut Component<MemorySource>, log: &Arc<Mutex<Vec<&'static str>>>, refuse_first: Option<Transition>) {
    let (log, mut refused) = (log.clone(), false);
    c.on_transition(move |transition| {
        log.lock().unwrap().push(transition.name());
        if Some(transition) == refuse_first && !refused {
            refused = true;
            return Err(crom::refuse("not yet"));
        }
        Ok(())
    });
}

// A step that writes "step" in `log`.
fn stepping(log: &Arc<Mutex<Vec<&'static str>>>) -> impl FnMut(&crom::Ctx<'_>, &mut ()) -> Result<(), crom::Error> {
    let log = log.clone();
    move |_, _| {
        log.lock().unwrap().push("step");
        Ok(())
    }
}

fn taken(log: &Arc<Mutex<Vec<&'static str>>>) -> Vec<&'static str> {
    std::mem::take(&mut *log.lock().unwrap())
}

#[test]
fn a_component_of_a_sequence_that_is_not_active_sits_out() {
    let t = TestDomain::new();
    let (a, b) = (t.component("a"), t.component("b"));
    let counts = (AtomicU64::new(0), AtomicU64::new(0));
    let asked = AtomicU64::new(0);
    let mut sequence = Sequence::new();
    sequence
        .add(&a, (), |ctx, _| {
            counts.0.fetch_add(1, Ordering::SeqCst);
            if ctx.number() >= 400 || asked.load(Ordering::SeqCst) == 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    sequence
        .add(&b, (), |_, _| {
            counts.1.fetch_add(1, Ordering::SeqCst);
            Ok(())
        })
        .unwrap();
    std::thread::scope(|scope| {
        scope.spawn(|| {
            wait_for("both to run", || counts.1.load(Ordering::SeqCst) >= 3);
            assert_eq!(t.ask("/b", Transition::Deactivate), TRANSITION_OK);
            asked.store(1, Ordering::SeqCst);
            let (frozen, other) = (counts.1.load(Ordering::SeqCst), counts.0.load(Ordering::SeqCst));
            wait_for("the other one to go on", || counts.0.load(Ordering::SeqCst) >= other + 5);
            assert_eq!(counts.1.load(Ordering::SeqCst), frozen, "an inactive component ran");
            assert_eq!(t.ask("/b", Transition::Activate), TRANSITION_OK);
            wait_for("it to run again", || counts.1.load(Ordering::SeqCst) > frozen);
            asked.store(3, Ordering::SeqCst);
        });
        let report = sequence.run(every(2)).unwrap();
        assert_eq!(report.whole.stop, Stop::Step);
        let (a_steps, b_steps) = (report.stages[0].1.steps, report.stages[1].1.steps);
        assert!(b_steps >= 4 && a_steps >= b_steps + 5, "{a_steps} and {b_steps}");
    });
}

// One run of `c` from where it is to `start`: what its code was told, and how it ended. While
// it waits in `start`, asked `then` from outside.
fn run_to(
    t: &TestDomain,
    c: &mut Component<MemorySource>,
    start: State,
    then: Option<Transition>,
) -> (Vec<&'static str>, Stop) {
    let asker = then.map(|transition| {
        let dir = t.dir.clone();
        std::thread::spawn(move || {
            let t = TestDomain { dir };
            wait_for("the starting state", || t.state_of("/again") == Some(start));
            let answer = t.ask("/again", transition);
            std::mem::forget(t);
            answer
        })
    });
    let log = Arc::new(Mutex::new(Vec::new()));
    c.start_in(start);
    logging(c, &log, None);
    let report = c.run(every(1).max_cycles(2), (), stepping(&log)).unwrap();
    if let Some(asker) = asker {
        assert_eq!(asker.join().unwrap(), TRANSITION_OK);
    }
    (taken(&log), report.stop)
}

#[test]
fn run_again_a_component_goes_from_where_it_is_to_where_it_starts() {
    let t = TestDomain::new();
    let mut c = t.component("again");
    let (log, _) = run_to(&t, &mut c, State::Active, None);
    assert_eq!(log, ["configure", "activate", "step", "step"]);
    // Active, to start inactive: deactivated, and it waits to be activated.
    let (log, _) = run_to(&t, &mut c, State::Inactive, Some(Transition::Activate));
    assert_eq!(log, ["deactivate", "activate", "step", "step"]);
    // Active, to start unconfigured: deactivated and cleaned up, both; shut down from there.
    let (log, stop) = run_to(&t, &mut c, State::Unconfigured, Some(Transition::Shutdown));
    assert_eq!((log, stop), (vec!["deactivate", "cleanup", "shutdown"], Stop::Finalized));
    // Finalized: it starts over, as a new one.
    let (log, _) = run_to(&t, &mut c, State::Inactive, Some(Transition::Activate));
    assert_eq!(log, ["configure", "activate", "step", "step"]);
    // A run leaves it where it got to (active): to start inactive, deactivated; shut down there.
    let (log, stop) = run_to(&t, &mut c, State::Inactive, Some(Transition::Shutdown));
    assert_eq!((log, stop), (vec!["deactivate", "shutdown"], Stop::Finalized));
    // Zero cycles makes no run.
    let e = c.run(every(1).max_cycles(0), (), |_, _| Ok(())).unwrap_err();
    assert!(e.to_string().contains("max_cycles: zero cycles makes no sense"), "{e}");
}
