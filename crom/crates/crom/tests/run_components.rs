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

//! A run of several components (D-161): the calling thread drives the life cycle of each
//! one, from the state it says and with its own code for the transitions.

use crom::{Component, Domain, Error, Schedule, State, Stop, Transition, TRANSITION_OK};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

const LONG: Duration = Duration::from_secs(20);

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-run-components-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        let domain = Domain::with_dir(7, &self.dir).unwrap();
        Component::builder(name).domain(domain).interfaces(MemorySource::new()).build().unwrap()
    }

    fn status_of(&self, name: &str) -> PathBuf {
        let deadline = Instant::now() + LONG;
        let dir = Domain::with_dir(7, &self.dir).unwrap().status_dir();
        loop {
            let found = crom_shm::scan_status(&dir).unwrap();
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

// Ends the run when dropped: a failed check inside a scope stops the run instead of
// leaving the scope waiting for it forever.
struct EndsRun(Arc<AtomicBool>);

impl Drop for EndsRun {
    fn drop(&mut self) {
        self.0.store(true, Ordering::SeqCst);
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

// An activity of `component` that counts its steps and ends the run when `stop` is set.
fn counting<'a>(
    component: &Component<MemorySource>,
    name: &str,
    steps: &Arc<AtomicU64>,
    stop: &Arc<AtomicBool>,
) -> crom::Activity<'a> {
    let mut activity = component.activity(name, every(2)).unwrap();
    let (steps, stop) = (steps.clone(), stop.clone());
    activity
        .step((), move |ctx, _| {
            steps.fetch_add(1, Ordering::SeqCst);
            if stop.load(Ordering::SeqCst) {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    activity
}

#[test]
fn each_component_has_its_own_life_cycle_and_its_own_code_for_it() {
    let t = TestDomain::new();
    let (camera, detector) = (t.component("camera"), t.component("detector"));
    // The camera refuses to be deactivated; the detector accepts it.
    camera.on_transition(|transition| match transition {
        Transition::Deactivate => Err(crom::refuse("still recording")),
        _ => Ok(()),
    });
    let detector_saw = Arc::new(AtomicU64::new(0));
    {
        let detector_saw = detector_saw.clone();
        detector.on_transition(move |_| {
            detector_saw.fetch_add(1, Ordering::SeqCst);
            Ok(())
        });
    }
    let (grabbed, detected) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)));
    let stop = Arc::new(AtomicBool::new(false));
    let grab = counting(&camera, "grab", &grabbed, &stop);
    let detect = counting(&detector, "detect", &detected, &stop);
    let reports = std::thread::scope(|s| {
        let (camera, detector) = (&camera, &detector);
        let run = s.spawn(move || crom::run_components(&[camera, detector], vec![grab, detect], vec![]));
        let _ends = EndsRun(stop.clone());
        wait_for("both working", || grabbed.load(Ordering::SeqCst) > 5 && detected.load(Ordering::SeqCst) > 5);
        // Starting active, its code already saw configure and activate.
        let before = detector_saw.load(Ordering::SeqCst);
        assert_eq!(before, 2);
        assert_ne!(t.ask("/camera", Transition::Deactivate), TRANSITION_OK);
        assert_eq!(t.state_of("/camera"), Some(State::Active));
        assert_eq!(t.ask("/detector", Transition::Deactivate), TRANSITION_OK);
        assert_eq!(t.state_of("/detector"), Some(State::Inactive));
        assert_eq!(detector_saw.load(Ordering::SeqCst), before + 1);
        // The detector stopped; the camera goes on.
        let (g, d) = (grabbed.load(Ordering::SeqCst), detected.load(Ordering::SeqCst));
        wait_for("the camera after the detector stopped", || grabbed.load(Ordering::SeqCst) > g + 10);
        assert_eq!(detected.load(Ordering::SeqCst), d);
        assert_eq!(t.ask("/detector", Transition::Activate), TRANSITION_OK);
        wait_for("the detector again", || detected.load(Ordering::SeqCst) > d + 5);
        stop.store(true, Ordering::SeqCst);
        run.join().unwrap()
    })
    .unwrap();
    assert_eq!(reports.activities.len(), 2);
    assert!(reports.activities.iter().any(|r| r.stop == Stop::Step), "{reports:?}");
    // The code for the transitions stays with the component, for a later run.
    let saw = detector_saw.load(Ordering::SeqCst);
    let stop = Arc::new(AtomicBool::new(false));
    let again = counting(&detector, "detect", &detected, &stop);
    std::thread::scope(|s| {
        let detector = &detector;
        let run = s.spawn(move || crom::run_components(&[detector], vec![again], vec![]));
        let _ends = EndsRun(stop.clone());
        assert_eq!(t.ask("/detector", Transition::Deactivate), TRANSITION_OK);
        stop.store(true, Ordering::SeqCst);
        assert_eq!(t.ask("/detector", Transition::Activate), TRANSITION_OK);
        run.join().unwrap().unwrap();
    });
    assert!(detector_saw.load(Ordering::SeqCst) >= saw + 2, "the code saw the transitions of the second run");
}

#[test]
fn a_component_starts_in_the_state_it_says() {
    let t = TestDomain::new();
    let (camera, detector) = (t.component("camera"), t.component("detector"));
    camera.start_in(State::Unconfigured);
    let (grabbed, detected) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)));
    let stop = Arc::new(AtomicBool::new(false));
    let grab = counting(&camera, "grab", &grabbed, &stop);
    let detect = counting(&detector, "detect", &detected, &stop);
    std::thread::scope(|s| {
        let (camera, detector) = (&camera, &detector);
        let run = s.spawn(move || crom::run_components(&[camera, detector], vec![grab, detect], vec![]));
        let _ends = EndsRun(stop.clone());
        wait_for("the detector", || detected.load(Ordering::SeqCst) > 10);
        assert_eq!(t.state_of("/camera"), Some(State::Unconfigured));
        assert_eq!(grabbed.load(Ordering::SeqCst), 0);
        assert_eq!(t.ask("/camera", Transition::Configure), TRANSITION_OK);
        assert_eq!(t.ask("/camera", Transition::Activate), TRANSITION_OK);
        wait_for("the camera once activated", || grabbed.load(Ordering::SeqCst) > 5);
        stop.store(true, Ordering::SeqCst);
        run.join().unwrap().unwrap();
    });
}

#[test]
fn one_component_finalized_ends_the_run_of_all() {
    let t = TestDomain::new();
    let (camera, detector) = (t.component("camera"), t.component("detector"));
    let (grabbed, detected) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)));
    let stop = Arc::new(AtomicBool::new(false));
    let grab = counting(&camera, "grab", &grabbed, &stop);
    let detect = counting(&detector, "detect", &detected, &stop);
    let reports = std::thread::scope(|s| {
        let (camera, detector) = (&camera, &detector);
        let run = s.spawn(move || crom::run_components(&[camera, detector], vec![grab, detect], vec![]));
        wait_for("both working", || grabbed.load(Ordering::SeqCst) > 3 && detected.load(Ordering::SeqCst) > 3);
        assert_eq!(t.ask("/detector", Transition::Shutdown), TRANSITION_OK);
        run.join().unwrap()
    })
    .unwrap();
    assert_eq!(reports.activities.len(), 2, "{reports:?}");
}

#[test]
fn components_without_activities_stay_alive_until_the_run_is_ended() {
    let t = TestDomain::new();
    let (holder, other) = (t.component("holder"), t.component("other"));
    std::thread::scope(|s| {
        let (holder, other) = (&holder, &other);
        let run = s.spawn(move || crom::run_components(&[holder, other], vec![], vec![]));
        // Alive: its services answer.
        assert_eq!(t.ask("/holder", Transition::Deactivate), TRANSITION_OK);
        assert_eq!(t.state_of("/holder"), Some(State::Inactive));
        assert_eq!(t.state_of("/other"), Some(State::Active));
        assert_eq!(t.ask("/other", Transition::Shutdown), TRANSITION_OK);
        let reports = run.join().unwrap().unwrap();
        assert!(reports.activities.is_empty() && reports.loops.is_empty());
    });
}

#[test]
fn a_follower_is_driven_by_its_leader_in_the_same_run() {
    let t = TestDomain::new();
    let robot = t.component("robot");
    let mut arm = t.component("arm");
    arm.follow(&robot).unwrap();
    let (moved, stop) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicBool::new(false)));
    let wave = counting(&arm, "wave", &moved, &stop);
    std::thread::scope(|s| {
        let (robot, arm) = (&robot, &arm);
        let run = s.spawn(move || crom::run_components(&[robot, arm], vec![wave], vec![]));
        let _ends = EndsRun(stop.clone());
        wait_for("the arm", || moved.load(Ordering::SeqCst) > 3);
        assert_eq!(t.ask("/robot", Transition::Deactivate), TRANSITION_OK);
        let now = moved.load(Ordering::SeqCst);
        std::thread::sleep(Duration::from_millis(30));
        assert!(moved.load(Ordering::SeqCst) <= now + 1, "the arm follows the robot");
        assert_eq!(t.ask("/robot", Transition::Activate), TRANSITION_OK);
        wait_for("the arm again", || moved.load(Ordering::SeqCst) > now + 3);
        stop.store(true, Ordering::SeqCst);
        run.join().unwrap().unwrap();
    });
}

#[test]
fn what_cannot_be_run_together_is_refused_before_anything_starts() {
    let t = TestDomain::new();
    let (camera, detector) = (t.component("camera"), t.component("detector"));
    let none: [&Component<MemorySource>; 0] = [];
    assert!(matches!(crom::run_components(&none, vec![], vec![]), Err(Error::Argument(_))));
    let twice = crom::run_components(&[&camera, &camera], vec![], vec![]);
    assert!(matches!(twice, Err(Error::Argument(ref e)) if e.contains("twice")), "{twice:?}");
    // A follower without its leader.
    let robot = t.component("robot");
    let mut arm = t.component("arm");
    arm.follow(&robot).unwrap();
    let alone = crom::run_components(&[&arm, &camera], vec![], vec![]);
    assert!(matches!(alone, Err(Error::Argument(ref e)) if e.contains("leader")), "{alone:?}");
    // An activity of a component that is not in the run.
    let (steps, stop) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicBool::new(true)));
    let stranger = counting(&robot, "stranger", &steps, &stop);
    let refused = crom::run_components(&[&camera, &detector], vec![stranger], vec![]);
    assert!(matches!(refused, Err(Error::Argument(ref e)) if e.contains("/robot:stranger")), "{refused:?}");
    assert_eq!(steps.load(Ordering::SeqCst), 0);
}

// An activity of `component` that counts its steps and ends the run after `steps` of them.
fn ending_after<'a>(
    component: &Component<MemorySource>,
    name: &str,
    steps: u64,
    done: &Arc<AtomicU64>,
) -> crom::Activity<'a> {
    let mut activity = component.activity(name, every(1)).unwrap();
    let done = done.clone();
    activity
        .step((), move |ctx, _| {
            if done.fetch_add(1, Ordering::SeqCst) + 1 >= steps {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    activity
}

#[test]
fn a_run_takes_every_activity_its_components_keep() {
    let t = TestDomain::new();
    let (camera, detector) = (t.component("camera"), t.component("detector"));
    let (grabbed, detected, given) =
        (Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)));
    let stop = Arc::new(AtomicBool::new(false));
    camera.keep(counting(&camera, "grab", &grabbed, &stop)).unwrap();
    detector.keep(counting(&detector, "detect", &detected, &stop)).unwrap();
    // What is given goes with what is kept, after it.
    let extra = ending_after(&camera, "extra", 20, &given);
    let reports = crom::run_components(&[&camera, &detector], vec![extra], vec![]).unwrap();
    assert_eq!(reports.activities.len(), 3, "{reports:?}");
    assert!(grabbed.load(Ordering::SeqCst) > 0 && detected.load(Ordering::SeqCst) > 0);
    assert_eq!(reports.activities[2].stop, Stop::Step, "the given one ended the run: {reports:?}");
    // Taken by the run: a later run does not run them again.
    let g = grabbed.load(Ordering::SeqCst);
    let again = ending_after(&camera, "again", 5, &given);
    let reports = crom::run_components(&[&camera], vec![again], vec![]).unwrap();
    assert_eq!(reports.activities.len(), 1);
    assert_eq!(grabbed.load(Ordering::SeqCst), g);
}

#[test]
fn a_component_keeps_only_its_own_activities_with_their_step() {
    let t = TestDomain::new();
    let (camera, detector) = (t.component("camera"), t.component("detector"));
    let (steps, stop) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicBool::new(true)));
    let theirs = counting(&detector, "detect", &steps, &stop);
    assert!(matches!(camera.keep(theirs), Err(Error::Argument(ref e)) if e.contains("/detector:detect")));
    let stepless = camera.activity("lazy", every(1)).unwrap();
    assert!(matches!(camera.keep(stepless), Err(Error::Cycle { .. })));
    // One emptied by its maker before the run (a destroyed C handle) does not run.
    let slot = camera.keep_shared(counting(&camera, "gone", &steps, &stop)).unwrap();
    drop(slot.lock().unwrap().take());
    let done = Arc::new(AtomicU64::new(0));
    let reports = crom::run_components(&[&camera], vec![ending_after(&camera, "real", 3, &done)], vec![]).unwrap();
    assert_eq!(reports.activities.len(), 1, "{reports:?}");
    assert_eq!(steps.load(Ordering::SeqCst), 0);
}
