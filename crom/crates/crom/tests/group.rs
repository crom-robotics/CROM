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

//! A group: components that follow a leader, each with its code for the transitions of
//! their one life cycle. Order, all or none going up, everybody going down, and never
//! during a step of the group.

use crom::{
    Component, Cycle, Domain, Error, Event, Schedule, Sequence, State, Stop, Transition, TRANSITION_FAILED,
    TRANSITION_OK,
};
use crom_idl::MemorySource;
use std::collections::HashSet;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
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
            "/dev/shm/crom-group-test-{}-{}",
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

    fn ask(&self, name: &str, transition: Transition) -> u64 {
        let deadline = Instant::now() + LONG;
        loop {
            let found = crom_shm::scan_status(&self.domain().status_dir()).unwrap();
            if let Some((path, _)) = found.into_iter().find(|(_, info)| info.name == name) {
                return crom_shm::request(&path, transition as u64, LONG).unwrap();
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

fn wait_for(what: &str, mut done: impl FnMut() -> bool) {
    let deadline = Instant::now() + LONG;
    while !done() {
        assert!(Instant::now() < deadline, "waited too long for {what}");
        std::thread::sleep(Duration::from_millis(1));
    }
}

fn wrong<T: std::fmt::Debug>(result: Result<T, Error>) -> String {
    match result {
        Err(Error::Cycle { name, reason }) => format!("{name}: {reason}"),
        other => panic!("not refused: {other:?}"),
    }
}

type Log = Arc<Mutex<Vec<String>>>;

// What each member said, "who:transition", and who refuses which transitions.
struct Group {
    leader: Component<MemorySource>,
    followers: Vec<Component<MemorySource>>,
    log: Log,
    refuse: Arc<Mutex<HashSet<String>>>,
}

impl Group {
    fn new(t: &TestDomain, followers: &[&str]) -> Self {
        let log: Log = Arc::default();
        let refuse: Arc<Mutex<HashSet<String>>> = Arc::default();
        let leader = t.component("system");
        let followers = followers
            .iter()
            .map(|name| {
                let mut c = t.component(name);
                let (log, refuse, name) = (log.clone(), refuse.clone(), name.to_string());
                c.follow_with(&leader, move |transition| {
                    let said = format!("{name}:{}", transition.name());
                    log.lock().unwrap().push(said.clone());
                    let refused = refuse.lock().unwrap().contains(&said);
                    assert!(!refuse.lock().unwrap().contains(&format!("{name}:panics")), "a hook that panics");
                    if refused {
                        return Err(crom::refuse(said));
                    }
                    Ok(())
                })
                .unwrap();
                c
            })
            .collect();
        Group { leader, followers, log, refuse }
    }

    fn refuse(&self, said: &str) {
        self.refuse.lock().unwrap().insert(said.to_string());
    }

    fn allow_all(&self) {
        self.refuse.lock().unwrap().clear();
    }

    // A transition by hand, the leader's code logging as "system".
    fn make(&self, transition: Transition) -> bool {
        let (log, refuse) = (self.log.clone(), self.refuse.clone());
        self.leader
            .transition_with(transition, move |t| {
                let said = format!("system:{}", t.name());
                log.lock().unwrap().push(said.clone());
                if refuse.lock().unwrap().contains(&said) {
                    return Err(crom::refuse(said));
                }
                Ok(())
            })
            .unwrap()
    }

    fn said(&self) -> Vec<String> {
        std::mem::take(&mut *self.log.lock().unwrap())
    }

    fn states(&self) -> Vec<State> {
        std::iter::once(self.leader.state()).chain(self.followers.iter().map(Component::state)).collect()
    }
}

// Runs the leader's main cycles (one stage of a sequence), its code logging as "system",
// until `stop`, or for `cycles` cycles.
fn lead(g: &Group, start: State, cycles: Option<u64>, stop: &AtomicBool) -> crom::ChainReport {
    let (log, refuse) = (g.log.clone(), g.refuse.clone());
    let mut sequence = Sequence::new();
    sequence
        .add_managed(&g.leader, (), move |event, ()| {
            match event {
                Event::Transition(t) => {
                    let said = format!("system:{}", t.name());
                    log.lock().unwrap().push(said.clone());
                    if refuse.lock().unwrap().contains(&said) {
                        return Err(crom::refuse(said));
                    }
                }
                Event::Step(ctx) => {
                    if stop.load(Ordering::SeqCst) {
                        ctx.stop();
                    }
                }
            }
            Ok(())
        })
        .unwrap()
        .start_in(start);
    let schedule = cycles.map_or(every(2), |n| every(2).max_cycles(n));
    sequence.run(schedule).unwrap()
}

fn all(state: State) -> Vec<State> {
    vec![state; 4]
}

#[test]
fn going_up_the_leader_goes_first_and_then_its_followers_in_their_order() {
    let t = TestDomain::new();
    let g = Group::new(&t, &["a", "b", "c"]);
    assert!(g.make(Transition::Configure));
    assert_eq!(g.said(), ["system:configure", "a:configure", "b:configure", "c:configure"]);
    assert_eq!(g.states(), all(State::Inactive));
    assert!(g.make(Transition::Activate));
    assert_eq!(g.said(), ["system:activate", "a:activate", "b:activate", "c:activate"]);
    assert_eq!(g.states(), all(State::Active));
}

#[test]
fn going_down_the_followers_go_first_in_reverse_order_and_the_leader_last() {
    let t = TestDomain::new();
    let g = Group::new(&t, &["a", "b", "c"]);
    assert!(g.make(Transition::Configure) && g.make(Transition::Activate));
    g.said();
    assert!(g.make(Transition::Deactivate));
    assert_eq!(g.said(), ["c:deactivate", "b:deactivate", "a:deactivate", "system:deactivate"]);
    assert!(g.make(Transition::Cleanup));
    assert_eq!(g.said(), ["c:cleanup", "b:cleanup", "a:cleanup", "system:cleanup"]);
    assert_eq!(g.states(), all(State::Unconfigured));
    assert!(g.make(Transition::Shutdown));
    assert_eq!(g.said(), ["c:shutdown", "b:shutdown", "a:shutdown", "system:shutdown"]);
    assert_eq!(g.states(), all(State::Finalized));
}

#[test]
fn a_follower_that_refuses_to_configure_leaves_everybody_unconfigured() {
    let t = TestDomain::new();
    let g = Group::new(&t, &["a", "b", "c"]);
    g.refuse("c:configure");
    assert!(!g.make(Transition::Configure));
    // Done in reverse what was done, the leader last.
    assert_eq!(
        g.said(),
        ["system:configure", "a:configure", "b:configure", "c:configure", "b:cleanup", "a:cleanup", "system:cleanup"]
    );
    assert_eq!(g.states(), all(State::Unconfigured));
    // Once it accepts, it goes as always.
    g.allow_all();
    assert!(g.make(Transition::Configure));
    assert_eq!(g.said(), ["system:configure", "a:configure", "b:configure", "c:configure"]);
}

#[test]
fn the_first_follower_that_refuses_to_activate_leaves_everybody_inactive() {
    let t = TestDomain::new();
    let g = Group::new(&t, &["a", "b", "c"]);
    assert!(g.make(Transition::Configure));
    g.said();
    g.refuse("a:activate");
    assert!(!g.make(Transition::Activate));
    assert_eq!(g.said(), ["system:activate", "a:activate", "system:deactivate"], "b and c were never asked");
    assert_eq!(g.states(), all(State::Inactive));
}

#[test]
fn a_leader_that_refuses_to_go_up_asks_no_follower() {
    let t = TestDomain::new();
    let g = Group::new(&t, &["a", "b"]);
    g.refuse("system:configure");
    assert!(!g.make(Transition::Configure));
    assert_eq!(g.said(), ["system:configure"]);
    assert_eq!(g.leader.state(), State::Unconfigured);
}

#[test]
fn going_down_everybody_is_asked_and_the_group_goes_down_whoever_refuses() {
    let t = TestDomain::new();
    let g = Group::new(&t, &["a", "b", "c"]);
    assert!(g.make(Transition::Configure) && g.make(Transition::Activate));
    g.said();
    for said in ["b:deactivate", "system:deactivate", "a:cleanup", "c:shutdown", "system:shutdown"] {
        g.refuse(said);
    }
    assert!(g.make(Transition::Deactivate));
    assert_eq!(g.said(), ["c:deactivate", "b:deactivate", "a:deactivate", "system:deactivate"]);
    assert_eq!(g.states(), all(State::Inactive));
    assert!(g.make(Transition::Cleanup));
    assert_eq!(g.said().len(), 4);
    assert_eq!(g.states(), all(State::Unconfigured));
    assert!(g.make(Transition::Shutdown));
    assert_eq!(g.said().len(), 4);
    assert_eq!(g.states(), all(State::Finalized));
}

#[test]
fn a_hook_that_panics_starts_the_error_processing_of_the_group() {
    // A panic is not a decision to refuse: nothing is undone, the group goes to the error
    // processing of ROS 2, followers first. b panics there too: not recovered, finalized for
    // good, and nothing makes it work again.
    let t = TestDomain::new();
    let g = Group::new(&t, &["a", "b"]);
    g.refuse("b:panics");
    let failed = g.leader.transition_with(Transition::Configure, |_| Ok(()));
    assert!(wrong(failed).contains("b: its code for configure failed: it panicked"));
    assert_eq!(g.said(), ["a:configure", "b:configure", "b:error", "a:error"]);
    assert_eq!(g.states(), [State::Finalized; 3]);
    g.allow_all();
    let again = g.leader.transition_with(Transition::Configure, |_| Ok(()));
    assert!(wrong(again).contains("make the component anew"));
    assert!(g.said().is_empty(), "nobody was asked");
    // The leader's own code, recovered by its error processing: unconfigured, and usable.
    let t = TestDomain::new();
    let g = Group::new(&t, &["a"]);
    let panics = g.leader.transition_with(Transition::Configure, |t| {
        if t == Transition::Configure {
            panic!("the leader's code");
        }
        Ok(())
    });
    assert!(wrong(panics).contains("its code for configure failed: it panicked: the leader's code"));
    assert_eq!(g.said(), ["a:error"]);
    assert_eq!(g.states(), [State::Unconfigured; 2]);
    // Said once, taken: the next transition is not blamed for it.
    assert!(g.make(Transition::Configure));
}

#[test]
fn a_hook_that_fails_ends_the_run_of_the_leader() {
    // A follower whose code fails while the leader's cycles run: the run ends with that
    // error, instead of waiting for ever unconfigured.
    let t = TestDomain::new();
    let g = Group::new(&t, &["a", "b"]);
    g.refuse("b:panics");
    let log = g.log.clone();
    let mut sequence = Sequence::new();
    sequence
        .add_managed(&g.leader, (), move |event, ()| {
            if let Event::Transition(t) = event {
                log.lock().unwrap().push(format!("system:{}", t.name()));
            }
            Ok(())
        })
        .unwrap()
        .start_in(State::Active);
    let started = Instant::now();
    let failed = sequence.run(every(2));
    assert!(started.elapsed() < Duration::from_secs(5), "it waited");
    assert!(wrong(failed).contains("b: its code for configure failed: it panicked"));
    // Its error processing: b panics there too, so the group is finalized, not undone.
    let said = g.said();
    assert!(!said.contains(&"system:cleanup".to_string()), "{said:?}");
    assert!(said.ends_with(&["b:error".to_string(), "a:error".to_string(), "system:error".to_string()]), "{said:?}");
    assert_eq!(g.states(), [State::Finalized; 3]);
}

#[test]
fn refusing_is_said_with_refuse_and_any_other_error_is_a_failure() {
    // D-136: `crom::refuse` refuses and the component stays; any other error ends the run.
    let t = TestDomain::new();
    // (A refusal while it runs: lifecycle.rs, a component refused on its way up that waits.)
    let mut d = t.component("broken");
    d.on_transition(|transition| match transition {
        Transition::Configure => Err(crom::Error::Argument("the device is gone".into())),
        _ => Ok(()),
    });
    let failed = d.run(every(1), (), |_, ()| Ok(()));
    assert!(wrong(failed).contains("its code for configure failed: the device is gone"));
    assert_eq!(d.state(), State::Unconfigured);
    // By hand, the same: a refusal is "not made", a failure an error.
    let e = t.component("by_hand");
    assert!(!e.transition_with(Transition::Configure, |_| Err(crom::refuse("no"))).unwrap());
    let fails = |t| if t == Transition::Configure { Err(crom::Error::Argument("broken".into())) } else { Ok(()) };
    assert!(e.transition_with(Transition::Configure, fails).is_err());
    // Its error processing (accepted) took it back to unconfigured: it can be configured.
    assert_eq!(e.state(), State::Unconfigured);
    assert!(e.transition_with(Transition::Configure, |_| Ok(())).unwrap());
    assert_eq!(crom::refuse("why").to_string(), "refused: why");
}

// Verifies SR-38.
#[test]
fn code_that_says_it_failed_ends_the_run_and_only_its_own_transition() {
    // What a binding does for an exception of its language: `fail_transition`, then false.
    let t = TestDomain::new();
    let mut c = t.component("robot");
    let asked = std::sync::Arc::new(AtomicU32::new(0));
    {
        let asked = asked.clone();
        c.on_transition(move |transition| {
            if transition == Transition::Activate {
                asked.fetch_add(1, Ordering::SeqCst);
                crom::fail_transition("the device is gone");
                return Err(crom::refuse("refused"));
            }
            Ok(())
        });
    }
    let failed = c.run(every(2), (), |_, ()| Ok(()));
    assert!(wrong(failed).contains("its code for activate failed: the device is gone"));
    // Its error processing recovered it (its code accepts `error`): unconfigured.
    assert_eq!((asked.load(Ordering::SeqCst), c.state()), (1, State::Unconfigured));
    // Said outside code for a transition, it is not kept for the next one: this run
    // configures and activates, and ends when its step says so.
    crom::fail_transition("nobody asked");
    c.on_transition(|_| Ok(()));
    let report = c
        .run(every(2), (), |ctx, ()| {
            if ctx.number() >= 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    assert_eq!(report.stop, crom::Stop::Step);
}

#[test]
fn code_of_a_run_of_activities_that_fails_ends_the_run() {
    // The thread that drives a run of activities: its code fails at configure, and the run
    // ends with the error at once, the activities with it.
    let t = TestDomain::new();
    let c = t.component("robot");
    let mut idle = c.activity("idle", every(1)).unwrap();
    idle.step((), |_, ()| Ok(())).unwrap();
    let started = Instant::now();
    let failed = {
        c.on_transition(|transition| {
            if transition == Transition::Configure {
                crom::fail_transition("no map");
            }
            Ok(())
        });
        crom::run(&[&c], vec![idle], vec![])
    };
    assert!(started.elapsed() < Duration::from_secs(5), "it waited");
    assert!(wrong(failed).contains("its code for configure failed: no map"));
    assert_eq!(c.state(), State::Unconfigured);
}

#[test]
fn a_panic_in_the_code_of_a_run_is_its_error_processing_recovered_or_not() {
    // As ROS 2 does with an exception in a callback of its life cycle: the error processing;
    // recovered, unconfigured and usable again; not, finalized and made anew.
    for recovers in [true, false] {
        let t = TestDomain::new();
        let mut c = t.component("robot");
        let seen: Log = Arc::default();
        let seen2 = seen.clone();
        c.on_transition(move |transition| {
            seen2.lock().unwrap().push(transition.name().to_string());
            match transition {
                Transition::Activate => panic!("the motors are gone"),
                Transition::Error if !recovers => panic!("cannot recover either"),
                _ => Ok(()),
            }
        });
        let failed = c.run(every(2), (), |_, ()| Ok(()));
        assert!(wrong(failed).contains("its code for activate failed: it panicked: the motors are gone"));
        assert_eq!(*seen.lock().unwrap(), ["configure", "activate", "error"]);
        let again = c.run(every(2), (), |ctx, ()| {
            if ctx.number() >= 2 {
                ctx.stop();
            }
            Ok(())
        });
        if recovers {
            // Usable: configured again, and its code panicked again.
            assert!(wrong(again).contains("its code for activate failed"));
            assert_eq!(seen.lock().unwrap().len(), 6);
            assert_eq!(c.state(), State::Unconfigured);
        } else {
            assert!(wrong(again).contains("make the component anew"));
            assert_eq!(c.state(), State::Finalized);
            assert!(wrong(c.transition_with(Transition::Configure, |_| Ok(()))).contains("make the component anew"));
            // Made anew, it works.
            let mut fresh = t.component("robot");
            let report = fresh
                .run(every(2), (), |ctx, ()| {
                    if ctx.number() >= 2 {
                        ctx.stop();
                    }
                    Ok(())
                })
                .unwrap();
            assert_eq!(report.stop, Stop::Step);
        }
    }
}

#[test]
fn a_panic_in_the_code_of_a_run_of_activities_leaves_it_to_its_error_processing() {
    // The code, held by the run, is poisoned by the panic: only its error processing runs on
    // it again (D-168), and its answer decides.
    for recovers in [true, false] {
        let t = TestDomain::new();
        let c = t.component("robot");
        let mut idle = c.activity("idle", every(1)).unwrap();
        idle.step((), |_, ()| Ok(())).unwrap();
        let errors = Arc::new(AtomicU32::new(0));
        let errors2 = errors.clone();
        c.on_transition(move |transition| match transition {
            Transition::Configure => panic!("no map"),
            Transition::Error => {
                errors2.fetch_add(1, Ordering::SeqCst);
                if recovers {
                    Ok(())
                } else {
                    Err(crom::refuse("the map is lost"))
                }
            }
            _ => Ok(()),
        });
        let started = Instant::now();
        let failed = crom::run(&[&c], vec![idle], vec![]);
        assert!(started.elapsed() < Duration::from_secs(5), "it waited");
        assert!(wrong(failed).contains("its code for configure failed: it panicked: no map"));
        assert_eq!(errors.load(Ordering::SeqCst), 1);
        let expected = if recovers { State::Unconfigured } else { State::Finalized };
        assert_eq!(c.state(), expected);
    }
}

// Verifies SR-38.
#[test]
fn a_follower_that_fails_in_a_run_takes_its_group_to_the_error_processing() {
    // b fails at activate while the leader's cycles run: nothing is undone (no deactivate),
    // everybody is told of the error, and the leader's code recovers the group.
    let t = TestDomain::new();
    let g = Group::new(&t, &["a", "b"]);
    let log = g.log.clone();
    let mut b = t.component("c");
    b.follow_with_verdict(&g.leader, |transition| {
        if transition == Transition::Activate {
            crom::fail_transition("the arm is stuck");
        }
        true
    })
    .unwrap();
    let mut sequence = Sequence::new();
    sequence
        .add_managed(&g.leader, (), move |event, ()| {
            if let Event::Transition(t) = event {
                log.lock().unwrap().push(format!("system:{}", t.name()));
            }
            Ok(())
        })
        .unwrap()
        .start_in(State::Active);
    let failed = sequence.run(every(2));
    assert!(wrong(failed).contains("/c: its code for activate failed: the arm is stuck"));
    let said = g.said();
    assert!(!said.iter().any(|s| s.ends_with(":deactivate")), "undone: {said:?}");
    assert!(said.ends_with(&["b:error".to_string(), "a:error".to_string(), "system:error".to_string()]), "{said:?}");
    assert_eq!(g.leader.state(), State::Unconfigured);
    drop(b);
}

#[test]
fn a_transition_by_hand_without_code_uses_the_code_of_the_component() {
    // Its own code (on_transition), as a run would use it; without any, simply made.
    let t = TestDomain::new();
    let c = t.component("robot");
    assert!(c.transition(Transition::Configure).unwrap(), "no code: made");
    let said: Log = Arc::default();
    let said2 = said.clone();
    c.on_transition(move |transition| {
        said2.lock().unwrap().push(transition.name().to_string());
        match transition {
            Transition::Activate => Err(crom::refuse("not yet")),
            _ => Ok(()),
        }
    });
    assert!(!c.transition(Transition::Activate).unwrap(), "its code refused it");
    assert!(c.transition(Transition::Cleanup).unwrap());
    assert_eq!(*said.lock().unwrap(), ["activate", "cleanup"]);
    assert_eq!(c.state(), State::Unconfigured);
    // Code given by hand is used instead.
    assert!(c.transition_with(Transition::Configure, |_| Ok(())).unwrap());
    assert_eq!(said.lock().unwrap().len(), 2);
}

#[test]
fn transitions_by_hand_before_a_run_are_where_the_run_goes_on_from() {
    // A component that starts unconfigured, taken to work by its program before its run: the
    // run goes on from there, without undoing them to reach its start_in (9.11).
    let t = TestDomain::new();
    let mut c = t.component("blinker");
    c.start_in(State::Unconfigured);
    let said: Log = Arc::default();
    let said2 = said.clone();
    c.on_transition(move |transition| {
        said2.lock().unwrap().push(transition.name().to_string());
        Ok(())
    });
    assert!(c.transition(Transition::Configure).unwrap());
    assert!(c.transition(Transition::Activate).unwrap());
    let report = c.run(every(1).max_cycles(3), (), |_, ()| Ok(())).unwrap();
    assert_eq!(report.steps, 3, "active from the start");
    assert_eq!(*said.lock().unwrap(), ["configure", "activate"]);
    // After the run, by hand again; the next run with nothing moved starts as it says.
    assert!(c.transition(Transition::Deactivate).unwrap());
    assert!(c.transition(Transition::Shutdown).unwrap());
    assert_eq!(c.state(), State::Finalized);
    // With activities, which have cycles before the run: by hand is not refused, only while
    // a run drives the group.
    let t = TestDomain::new();
    let a = t.component("worker");
    a.start_in(State::Unconfigured);
    let mut work = a.activity("work", every(1).max_cycles(3)).unwrap();
    let steps = Arc::new(AtomicU32::new(0));
    let steps2 = steps.clone();
    work.step((), move |_, ()| {
        steps2.fetch_add(1, Ordering::SeqCst);
        Ok(())
    })
    .unwrap();
    assert!(a.transition(Transition::Configure).unwrap());
    assert!(a.transition(Transition::Activate).unwrap());
    crom::run(&[&a], vec![work], vec![]).unwrap();
    assert_eq!(steps.load(Ordering::SeqCst), 3);
}

#[test]
fn a_component_shut_down_by_hand_starts_over_in_its_next_run() {
    // Finalized by hand (not by an error processing): the run starts it over, to its start_in.
    let t = TestDomain::new();
    let mut c = t.component("robot");
    assert!(c.transition(Transition::Configure).unwrap());
    assert!(c.transition(Transition::Shutdown).unwrap());
    let report = c.run(every(1).max_cycles(2), (), |_, ()| Ok(())).unwrap();
    assert_eq!(report.steps, 2);
}

#[test]
fn a_group_whose_undoing_fails_ends_the_run_and_whose_leader_fails_going_down_is_its_error_processing() {
    // A follower refuses to activate: the leader is undone (deactivate), and its code for it
    // fails: the run ends with that failure.
    let t = TestDomain::new();
    let g = Group::new(&t, &["a"]);
    g.refuse("a:activate");
    let mut sequence = Sequence::new();
    sequence
        .add_managed(&g.leader, (), |event, ()| match event {
            Event::Transition(Transition::Deactivate) => Err(Error::Argument("the brakes do not answer".into())),
            _ => Ok(()),
        })
        .unwrap()
        .start_in(State::Active);
    assert!(wrong(sequence.run(every(2))).contains("its code for deactivate failed: the brakes do not answer"));
    // Asked from outside to go down, the leader's code fails: error processing, not a refusal.
    let t = TestDomain::new();
    let g = Group::new(&t, &["a"]);
    let stop = AtomicBool::new(false);
    std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        let leader = &g.leader;
        let main = scope.spawn(move || {
            let mut sequence = Sequence::new();
            sequence
                .add_managed(leader, (), |event, ()| match event {
                    Event::Transition(Transition::Deactivate) => Err(Error::Argument("stuck".into())),
                    _ => Ok(()),
                })
                .unwrap()
                .start_in(State::Active);
            sequence.run(every(2))
        });
        wait_for("active", || g.leader.state() == State::Active);
        assert_eq!(t.ask("/system", Transition::Deactivate), crom::TRANSITION_ERROR);
        let failed = main.join().unwrap();
        assert!(wrong(failed).contains("its code for deactivate failed: stuck"));
        stop.store(true, Ordering::SeqCst);
    });
    assert_eq!(g.leader.state(), State::Unconfigured);
}

#[test]
fn a_transition_that_does_not_start_from_where_the_group_is_is_not_made() {
    let t = TestDomain::new();
    let g = Group::new(&t, &["a"]);
    for transition in [Transition::Activate, Transition::Deactivate, Transition::Cleanup] {
        assert!(!g.make(transition), "{transition:?}");
    }
    assert!(g.said().is_empty(), "nobody was asked");
    assert!(g.make(Transition::Configure));
    assert!(!g.make(Transition::Configure));
    assert!(!g.make(Transition::Deactivate));
    assert!(g.make(Transition::Shutdown));
    g.said();
    for transition in [Transition::Configure, Transition::Shutdown, Transition::Cleanup] {
        assert!(!g.make(transition), "finalized is the end: {transition:?}");
    }
    assert!(g.said().is_empty());
}

#[test]
fn transitions_by_hand_are_the_leaders_and_only_while_no_run_drives_the_group() {
    let t = TestDomain::new();
    let g = Group::new(&t, &["a"]);
    assert!(wrong(g.followers[0].transition(Transition::Configure)).contains("leader's to change"));
    // A cycle that drives the group (the leader's main one): asked of it.
    let driving = Cycle::for_component(&g.leader, every(5)).unwrap();
    assert!(wrong(g.leader.transition(Transition::Configure)).contains("a run drives its group"));
    drop(driving);
    assert!(g.said().is_empty());
    // Cycles that only follow (a follower's, one with a name: activities made before their
    // run) drive nothing: by hand, as before a run.
    let follows = [
        Cycle::for_component(&g.followers[0], every(5)).unwrap(),
        Cycle::for_component_as(&g.followers[0], "fast", every(1)).unwrap(),
    ];
    assert!(g.make(Transition::Configure));
    drop(follows);
    // A component on its own, without code: it just changes state.
    let alone = t.component("alone");
    assert!(alone.transition(Transition::Configure).unwrap());
    assert_eq!(alone.state(), State::Inactive);
}

#[test]
fn who_joins_a_group_and_when() {
    let t = TestDomain::new();
    let leader = t.component("system");
    let mut a = t.component("a");
    a.follow_with(&leader, |_| Ok(())).unwrap();
    // Once, to one group.
    let other = t.component("other");
    assert!(wrong(a.follow_with(&other, |_| Ok(()))).contains("already follows"));
    // A leader follows nobody: those who follow it would be left in a group of their own.
    let mut boss = t.component("boss");
    let mut sub = t.component("sub");
    sub.follow(&boss).unwrap();
    assert!(wrong(boss.follow(&leader)).contains("others follow it"));
    // Through a follower, into its group.
    let mut b = t.component("b");
    b.follow_with(&a, |_| Ok(())).unwrap();
    // Before the transitions: its own, or the leader's when it brings code for them.
    let mut late = t.component("late");
    assert!(leader.transition(Transition::Configure).unwrap());
    assert!(wrong(late.follow_with(&leader, |_| Ok(()))).contains("leader is past unconfigured"));
    let mut configured = t.component("configured");
    assert!(configured.transition(Transition::Configure).unwrap());
    let fresh = t.component("fresh");
    assert!(wrong(configured.follow(&fresh)).contains("past unconfigured"));
    late.follow(&leader).unwrap();
    assert_eq!(late.state(), State::Inactive);
}

#[test]
fn a_follower_that_is_gone_is_not_asked_any_more() {
    let t = TestDomain::new();
    let mut g = Group::new(&t, &["a", "b", "c"]);
    let b = g.followers.remove(1);
    drop(b);
    assert!(g.make(Transition::Configure));
    assert_eq!(g.said(), ["system:configure", "a:configure", "c:configure"]);
}

#[test]
fn the_main_cycle_goes_on_from_where_the_component_was_taken_by_hand() {
    let t = TestDomain::new();
    let g = Group::new(&t, &["a"]);
    assert!(g.make(Transition::Configure));
    g.said();
    lead(&g, State::Active, Some(3), &AtomicBool::new(false));
    // Configured already: only activated, the leader and its follower.
    assert_eq!(g.said(), ["system:activate", "a:activate"]);
    assert_eq!(g.states(), [State::Active; 2]);
    // And after the run, by hand again.
    assert!(g.make(Transition::Deactivate));
    assert_eq!(g.said(), ["a:deactivate", "system:deactivate"]);
}

#[test]
fn asked_from_outside_a_refusal_undoes_the_leader_too() {
    let t = TestDomain::new();
    let g = Group::new(&t, &["a", "b"]);
    g.refuse("b:activate");
    let stop = AtomicBool::new(false);
    std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        let main = scope.spawn(|| lead(&g, State::Inactive, None, &stop));
        wait_for("the group to be configured", || g.log.lock().unwrap().len() >= 3);
        assert_eq!(g.said(), ["system:configure", "a:configure", "b:configure"]);
        assert_eq!(t.ask("/system", Transition::Activate), TRANSITION_FAILED);
        wait_for("the leader to be undone", || g.log.lock().unwrap().len() >= 5);
        assert_eq!(g.said(), ["system:activate", "a:activate", "b:activate", "a:deactivate", "system:deactivate"]);
        assert_eq!(g.states(), [State::Inactive; 3]);
        g.allow_all();
        assert_eq!(t.ask("/system", Transition::Activate), TRANSITION_OK);
        assert_eq!(g.states(), [State::Active; 3]);
        // Going down, refused or not, it is made: the answer says it was.
        g.refuse("a:deactivate");
        g.refuse("system:deactivate");
        assert_eq!(t.ask("/system", Transition::Deactivate), TRANSITION_OK);
        assert_eq!(g.states(), [State::Inactive; 3]);
        // A leader that refuses to go up asks nobody.
        g.said();
        g.refuse("system:activate");
        assert_eq!(t.ask("/system", Transition::Activate), TRANSITION_FAILED);
        assert_eq!(g.said(), ["system:activate"]);
        g.allow_all();
        assert_eq!(t.ask("/system", Transition::Activate), TRANSITION_OK);
        stop.store(true, Ordering::SeqCst);
        assert_eq!(main.join().unwrap().whole.stop, Stop::Step);
    });
}

#[test]
fn no_code_for_a_transition_runs_while_a_step_of_the_group_does() {
    let t = TestDomain::new();
    let leader = t.component("system");
    let mut slow = t.component("slow");
    let mut fast = t.component("fast");
    // Steps in progress, in two other threads; the code for the transitions sees none.
    let in_step = Arc::new(AtomicU64::new(0));
    let overlaps = Arc::new(AtomicU64::new(0));
    let hooks = Arc::new(AtomicU64::new(0));
    for c in [&mut slow, &mut fast] {
        let (in_step, overlaps, hooks) = (in_step.clone(), overlaps.clone(), hooks.clone());
        c.follow_with(&leader, move |_| {
            hooks.fetch_add(1, Ordering::SeqCst);
            if in_step.load(Ordering::SeqCst) > 0 {
                overlaps.fetch_add(1, Ordering::SeqCst);
            }
            Ok(())
        })
        .unwrap();
    }
    let steps = AtomicU64::new(0);
    let stop = AtomicBool::new(false);
    let (mut answers, mut stepping) = (Vec::new(), 0);
    let step = |ctx: &crom::Ctx, sleep: u64| {
        in_step.fetch_add(1, Ordering::SeqCst);
        steps.fetch_add(1, Ordering::SeqCst);
        std::thread::sleep(Duration::from_millis(sleep));
        in_step.fetch_sub(1, Ordering::SeqCst);
        if stop.load(Ordering::SeqCst) {
            ctx.stop();
        }
        Ok(())
    };
    std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        let threads = [
            scope.spawn(|| {
                slow.run(every(1), (), |ctx, ()| step(ctx, 7)).unwrap();
            }),
            scope.spawn(|| {
                let mut sequence = Sequence::new();
                sequence.add(&fast, (), |ctx, ()| step(ctx, 1)).unwrap().cycle("rt");
                sequence.run(every(1)).unwrap();
            }),
        ];
        let main = scope.spawn(|| {
            let mut sequence = Sequence::new();
            sequence
                .add_managed(&leader, (), |event, ()| {
                    if let Event::Step(ctx) = event {
                        if stop.load(Ordering::SeqCst) {
                            ctx.stop();
                        }
                    }
                    Ok(())
                })
                .unwrap();
            sequence.run(every(1)).unwrap()
        });
        for _ in 0..15 {
            // Long enough for the slow steps (7 ms) to be in progress now and then.
            std::thread::sleep(Duration::from_millis(12));
            answers.push(t.ask("/system", Transition::Deactivate));
            stepping += in_step.load(Ordering::SeqCst);
            answers.push(t.ask("/system", Transition::Activate));
        }
        // Whatever was seen, everybody stops: the checks come after.
        stop.store(true, Ordering::SeqCst);
        for thread in threads {
            thread.join().unwrap();
        }
        main.join().unwrap();
    });
    assert!(answers.iter().all(|a| *a == TRANSITION_OK), "{answers:?}");
    assert_eq!(stepping, 0, "a step ran in an inactive group");
    assert!(steps.load(Ordering::SeqCst) > 30, "the group worked between transitions");
    assert_eq!(hooks.load(Ordering::SeqCst), 2 * (2 + 2 * 15), "configure, activate and 15 times down and up");
    assert_eq!(overlaps.load(Ordering::SeqCst), 0, "code for a transition ran during a step");
}

#[test]
fn code_for_a_transition_that_touches_its_own_group_is_told_no_and_hangs_nobody() {
    let t = TestDomain::new();
    let leader = Arc::new(t.component("system"));
    let victim: Arc<Mutex<Option<Component<MemorySource>>>> = Arc::default();
    let errors: Log = Arc::default();
    let log: Log = Arc::default();
    let mut meddler = t.component("meddler");
    {
        let (leader, victim, errors, log) = (leader.clone(), victim.clone(), errors.clone(), log.clone());
        let stranger = Mutex::new(Some(t.component("stranger")));
        let other = t.component("other");
        meddler
            .follow_with(&leader.clone(), move |transition| {
                log.lock().unwrap().push(format!("meddler:{}", transition.name()));
                // Another transition inside this one, and a new member: refused, not waited for.
                for said in [leader.transition(Transition::Activate).map(|_| ()), {
                    let mut stranger = stranger.lock().unwrap();
                    stranger.as_mut().map_or(Ok(()), |s| s.follow(&other))
                }] {
                    errors.lock().unwrap().push(wrong(said));
                }
                // A member of the group dropped from here is left out, at once.
                drop(victim.lock().unwrap().take());
                Ok(())
            })
            .unwrap();
    }
    let mut v = t.component("victim");
    let victim_log = log.clone();
    v.follow_with(&leader, move |transition| {
        victim_log.lock().unwrap().push(format!("victim:{}", transition.name()));
        Ok(())
    })
    .unwrap();
    *victim.lock().unwrap() = Some(v);

    assert!(leader.transition(Transition::Configure).unwrap());
    assert_eq!(*log.lock().unwrap(), ["meddler:configure"], "the victim went before its turn");
    let errors = errors.lock().unwrap().clone();
    assert_eq!(errors.len(), 2);
    assert!(errors[0].contains("inside code for a transition"), "{}", errors[0]);
    assert!(errors[1].contains("inside code for a transition"), "{}", errors[1]);
    // The group goes on without it.
    assert!(leader.transition(Transition::Activate).unwrap());
    assert_eq!(log.lock().unwrap().last().unwrap(), "meddler:activate");
    assert_eq!(leader.state(), State::Active);
    drop(meddler);
}

// A leader without code of its own (not managed) is undone too when a follower refuses:
// the cycle makes its way back by itself.
// Verifies SR-38.
#[test]
fn a_leader_without_code_is_undone_when_a_follower_refuses() {
    let t = TestDomain::new();
    let g = Group::new(&t, &["a", "b"]);
    g.refuse("b:activate");
    let stop = Arc::new(AtomicBool::new(false));
    std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        let (quit, leader) = (stop.clone(), &g.leader);
        let main = scope.spawn(move || {
            let mut sequence = Sequence::new();
            sequence
                .add(leader, (), move |ctx, ()| {
                    if quit.load(Ordering::SeqCst) {
                        ctx.stop();
                    }
                    Ok(())
                })
                .unwrap()
                .start_in(State::Inactive);
            sequence.run(every(2)).unwrap()
        });
        wait_for("the group to be configured", || g.log.lock().unwrap().len() >= 2);
        g.said();
        assert_eq!(t.ask("/system", Transition::Activate), TRANSITION_FAILED);
        wait_for("the follower to be undone", || g.log.lock().unwrap().len() >= 3);
        assert_eq!(g.said(), ["a:activate", "b:activate", "a:deactivate"]);
        assert_eq!(g.states(), [State::Inactive; 3]);
        stop.store(true, Ordering::SeqCst);
        g.allow_all();
        assert_eq!(t.ask("/system", Transition::Activate), TRANSITION_OK);
        assert_eq!(main.join().unwrap().whole.stop, Stop::Step);
    });
}

// A leader alone, with no follower yet: its transitions are made as any other's.
// Verifies SR-38.
#[test]
fn a_leader_alone_makes_its_transitions() {
    let t = TestDomain::new();
    let g = Group::new(&t, &[]);
    let stop = AtomicBool::new(false);
    std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        let main = scope.spawn(|| lead(&g, State::Inactive, None, &stop));
        wait_for("the leader to be configured", || !g.log.lock().unwrap().is_empty());
        g.said();
        assert_eq!(t.ask("/system", Transition::Activate), TRANSITION_OK);
        assert_eq!(g.said(), ["system:activate"]);
        stop.store(true, Ordering::SeqCst);
        assert_eq!(main.join().unwrap().whole.stop, Stop::Step);
    });
}

// A group whose only follower went away: its leader goes on making its transitions, and
// asks nobody.
// Verifies SR-38.
#[test]
fn a_leader_whose_followers_all_went_makes_its_transitions_alone() {
    let t = TestDomain::new();
    let mut g = Group::new(&t, &["a"]);
    drop(g.followers.remove(0));
    let stop = AtomicBool::new(false);
    std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        let main = scope.spawn(|| lead(&g, State::Inactive, None, &stop));
        wait_for("the leader to be configured", || !g.log.lock().unwrap().is_empty());
        g.said();
        assert_eq!(t.ask("/system", Transition::Activate), TRANSITION_OK);
        assert_eq!(g.said(), ["system:activate"]);
        stop.store(true, Ordering::SeqCst);
        assert_eq!(main.join().unwrap().whole.stop, Stop::Step);
    });
}
