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

use crom::{Begin, Chain, Component, Cycle, Domain, Error, Schedule, State, Stop, Transition, TRANSITION_OK};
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

// Whether this machine lets a thread run real time: rates are promised only then (16.18).
fn real_time_permitted() -> bool {
    std::thread::spawn(|| crom_shm::rt::RealTime::enter(1, None).is_ok()).join().unwrap()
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
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        let (camera, detector) = (&camera, &detector);
        let run = s.spawn(move || crom::run(&[camera, detector], vec![grab, detect], vec![]));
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
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        let detector = &detector;
        let run = s.spawn(move || crom::run(&[detector], vec![again], vec![]));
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
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        let (camera, detector) = (&camera, &detector);
        let run = s.spawn(move || crom::run(&[camera, detector], vec![grab, detect], vec![]));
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
fn a_run_that_starts_a_component_inactive_runs_no_step_on_the_state_an_earlier_run_left() {
    let t = TestDomain::new();
    let camera = t.component("camera");
    // A first run leaves it active.
    let (first, stopped) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicBool::new(true)));
    crom::run(&[&camera], vec![counting(&camera, "grab", &first, &stopped)], vec![]).unwrap();
    assert_eq!(camera.state(), State::Active);
    // The next starts it inactive: its deactivation takes a while, and no step runs on the
    // state the first run left, in it or before it, whichever thread comes first.
    camera.start_in(State::Inactive);
    camera.on_transition(|transition| {
        if transition == Transition::Deactivate {
            std::thread::sleep(Duration::from_millis(200));
        }
        Ok(())
    });
    let (grabbed, stop) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicBool::new(false)));
    let grab = counting(&camera, "grab", &grabbed, &stop);
    std::thread::scope(|s| {
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        let camera = &camera;
        let run = s.spawn(move || crom::run(&[camera], vec![grab], vec![]));
        wait_for("the camera inactive", || t.state_of("/camera") == Some(State::Inactive));
        assert_eq!(grabbed.load(Ordering::SeqCst), 0, "a step ran before the camera was taken to inactive");
        assert_eq!(t.ask("/camera", Transition::Activate), TRANSITION_OK);
        wait_for("the camera once activated", || grabbed.load(Ordering::SeqCst) > 2);
        stop.store(true, Ordering::SeqCst);
        run.join().unwrap().unwrap();
    });
}

// The threads of a run go before its driver makes its first transition: a step of one of them
// that came first entered on the state the run before left (active) although this run starts the
// component inactive. Here the driver is made and never drives, so the order is certain.
#[test]
fn no_step_enters_until_the_driver_of_the_run_took_its_component_to_its_starting_state() {
    let t = TestDomain::new();
    let camera = t.component("camera");
    let (first, stopped) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicBool::new(true)));
    crom::run(&[&camera], vec![counting(&camera, "grab", &first, &stopped)], vec![]).unwrap();
    assert_eq!(camera.state(), State::Active);
    let driver = Cycle::for_component(&camera, every(10).start_in(State::Inactive)).unwrap();
    let stepped = Arc::new(AtomicBool::new(false));
    std::thread::scope(|s| {
        let (camera, told) = (&camera, stepped.clone());
        let grab = s.spawn(move || {
            let mut cycle = Cycle::for_component_as(camera, "grab", every(1)).unwrap();
            let deadline = Instant::now() + LONG;
            while Instant::now() < deadline {
                if let Begin::Step(_) = cycle.begin(&mut ()).unwrap() {
                    told.store(true, Ordering::SeqCst);
                    cycle.end(&mut ());
                    return;
                }
            }
        });
        std::thread::sleep(Duration::from_millis(100));
        assert!(!stepped.load(Ordering::SeqCst), "a step entered before the run took the camera to inactive");
        // Without a run that drives it, it is where it is: active, and its steps go.
        drop(driver);
        wait_for("the step once nothing drives it", || stepped.load(Ordering::SeqCst));
        grab.join().unwrap();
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
        // On a failed assertion the run is shut down, and the scope returns.
        let domain = Domain::with_dir(7, &t.dir).unwrap();
        let _end = crom::testing::shutdown_on_panic(&domain, &["/camera", "/detector"]);
        let (camera, detector) = (&camera, &detector);
        let run = s.spawn(move || crom::run(&[camera, detector], vec![grab, detect], vec![]));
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
        // On a failed assertion the run is shut down, and the scope returns.
        let domain = Domain::with_dir(7, &t.dir).unwrap();
        let _end = crom::testing::shutdown_on_panic(&domain, &["/holder", "/other"]);
        let (holder, other) = (&holder, &other);
        let run = s.spawn(move || crom::run(&[holder, other], vec![], vec![]));
        // A failed check ends the run instead of leaving the scope waiting for it.
        struct ShutsDown<'a>(&'a TestDomain);
        impl Drop for ShutsDown<'_> {
            fn drop(&mut self) {
                if std::thread::panicking() {
                    let _ = crom_shm::request(&self.0.status_of("/other"), Transition::Shutdown as u64, LONG);
                }
            }
        }
        let _ends = ShutsDown(&t);
        // The run takes each to where it starts (active) on its own pace: asked before, a
        // transition would find it unconfigured.
        for name in ["/holder", "/other"] {
            wait_for(name, || t.state_of(name) == Some(State::Active));
        }
        // Alive: its services answer.
        assert_eq!(t.ask("/holder", Transition::Deactivate), TRANSITION_OK);
        assert_eq!(t.state_of("/holder"), Some(State::Inactive));
        // The other is taken to work in its own turn of the same cycle, maybe still to come.
        wait_for("the other active", || t.state_of("/other") == Some(State::Active));
        assert_eq!(t.ask("/other", Transition::Shutdown), TRANSITION_OK);
        let reports = run.join().unwrap().unwrap();
        assert!(reports.activities.is_empty() && reports.chains.is_empty());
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
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        let (robot, arm) = (&robot, &arm);
        let run = s.spawn(move || crom::run(&[robot, arm], vec![wave], vec![]));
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
    assert!(matches!(crom::run(&none, vec![], vec![]), Err(Error::Argument(_))));
    let twice = crom::run(&[&camera, &camera], vec![], vec![]);
    assert!(matches!(twice, Err(Error::Argument(ref e)) if e.contains("twice")), "{twice:?}");
    // A follower without its leader.
    let robot = t.component("robot");
    let mut arm = t.component("arm");
    arm.follow(&robot).unwrap();
    let alone = crom::run(&[&arm, &camera], vec![], vec![]);
    assert!(matches!(alone, Err(Error::Argument(ref e)) if e.contains("leader")), "{alone:?}");
    // An activity of a component that is not in the run.
    let (steps, stop) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicBool::new(true)));
    let stranger = counting(&robot, "stranger", &steps, &stop);
    let refused = crom::run(&[&camera, &detector], vec![stranger], vec![]);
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
    let reports = crom::run(&[&camera, &detector], vec![extra], vec![]).unwrap();
    assert_eq!(reports.activities.len(), 3, "{reports:?}");
    assert!(grabbed.load(Ordering::SeqCst) > 0 && detected.load(Ordering::SeqCst) > 0);
    assert_eq!(reports.activities[2].stop, Stop::Step, "the given one ended the run: {reports:?}");
    // Taken by the run: a later run does not run them again.
    let g = grabbed.load(Ordering::SeqCst);
    let again = ending_after(&camera, "again", 5, &given);
    let reports = crom::run(&[&camera], vec![again], vec![]).unwrap();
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
    let reports = crom::run(&[&camera], vec![ending_after(&camera, "real", 3, &done)], vec![]).unwrap();
    assert_eq!(reports.activities.len(), 1, "{reports:?}");
    assert_eq!(steps.load(Ordering::SeqCst), 0);
}

// An activity that says in which thread each step ran, and ends the run after `steps`.
fn telling<'a>(
    component: &Component<MemorySource>,
    name: &str,
    schedule: Schedule,
    steps: u64,
    threads: &Arc<std::sync::Mutex<Vec<std::thread::ThreadId>>>,
) -> crom::Activity<'a> {
    let mut activity = component.activity(name, schedule).unwrap();
    let threads = threads.clone();
    let count = AtomicU64::new(0);
    activity
        .step((), move |ctx, _| {
            threads.lock().unwrap().push(std::thread::current().id());
            if count.fetch_add(1, Ordering::SeqCst) + 1 >= steps {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    activity
}

#[test]
fn a_run_of_one_activity_runs_it_in_the_calling_thread_with_its_transitions() {
    let t = TestDomain::new();
    let viewer = t.component("viewer");
    let threads = Arc::new(std::sync::Mutex::new(Vec::new()));
    // 30 Hz: slower than the drivers would be on their own, which keep its pace.
    let draw = telling(&viewer, "draw", Schedule::hz(30.0).handle_signals(false), 40, &threads);
    let asked = std::thread::scope(|s| {
        let t = &t;
        let asker = s.spawn(move || {
            std::thread::sleep(Duration::from_millis(200));
            let off = t.ask("/viewer", Transition::Deactivate);
            let state = t.state_of("/viewer");
            let on = t.ask("/viewer", Transition::Activate);
            (off, state, on)
        });
        let reports = crom::run(&[&viewer], vec![draw], vec![]).unwrap();
        assert_eq!(reports.activities.len(), 1);
        assert_eq!(reports.activities[0].stop, Stop::Step, "{reports:?}");
        asker.join().unwrap()
    });
    assert_eq!(asked, (TRANSITION_OK, Some(State::Inactive), TRANSITION_OK));
    let threads = threads.lock().unwrap();
    assert_eq!(threads.len(), 40);
    assert!(threads.iter().all(|id| *id == std::thread::current().id()), "a step ran outside the calling thread");
}

#[test]
fn one_activity_of_several_runs_in_the_calling_thread_when_it_says_so() {
    let t = TestDomain::new();
    let viewer = t.component("viewer");
    let (drawn, recorded) = (Arc::new(std::sync::Mutex::new(Vec::new())), Arc::new(std::sync::Mutex::new(Vec::new())));
    let draw = telling(&viewer, "draw", every(5).in_calling_thread(), 20, &drawn);
    let record = telling(&viewer, "record", every(5), 1_000_000, &recorded);
    let reports = crom::run(&[&viewer], vec![record, draw], vec![]).unwrap();
    // The reports keep the order given: record, then draw.
    assert_eq!(reports.activities.len(), 2);
    assert_eq!((reports.activities[0].stop, reports.activities[1].stop), (Stop::Together, Stop::Step), "{reports:?}");
    let me = std::thread::current().id();
    assert!(drawn.lock().unwrap().iter().all(|id| *id == me));
    let recorded = recorded.lock().unwrap();
    assert!(!recorded.is_empty() && recorded.iter().all(|id| *id != me));
}

#[test]
fn a_chain_runs_in_the_calling_thread_with_the_life_cycles_between_its_cycles() {
    let t = TestDomain::new();
    let robot = t.component("robot");
    let mut wheels = t.component("wheels");
    wheels.follow(&robot).unwrap();
    let order = Arc::new(std::sync::Mutex::new(Vec::new()));
    let mut rt = Chain::new("rt", every(5).in_calling_thread());
    for (component, name) in [(&robot, "robot"), (&wheels, "wheels")] {
        let order = order.clone();
        // Cycles of their own, named: the main cycle of the robot drives its life cycle.
        rt.add(component, (), move |ctx, _| {
            let mut order = order.lock().unwrap();
            order.push((name, std::thread::current().id()));
            if order.len() >= 20 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap()
        .cycle("rt");
    }
    let reports = crom::run(&[&robot, &wheels], vec![], vec![rt]).unwrap();
    assert_eq!(reports.chains.len(), 1);
    assert_eq!(reports.chains[0].stages.len(), 2, "the drivers are not steps of the report: {reports:?}");
    let order = order.lock().unwrap();
    let me = std::thread::current().id();
    assert!(order.iter().all(|(_, id)| *id == me));
    assert!(order.chunks(2).all(|pair| pair[0].0 == "robot" && pair.get(1).map_or(true, |p| p.0 == "wheels")));
}

#[test]
fn the_calling_thread_is_asked_for_by_one_at_most() {
    let t = TestDomain::new();
    let viewer = t.component("viewer");
    let threads = Arc::new(std::sync::Mutex::new(Vec::new()));
    let one = telling(&viewer, "one", every(5).in_calling_thread(), 3, &threads);
    let two = telling(&viewer, "two", every(5).in_calling_thread(), 3, &threads);
    let err = crom::run(&[&viewer], vec![one, two], vec![]).unwrap_err();
    assert!(matches!(err, Error::Argument(ref e) if e.contains("at most one")), "{err}");
    assert!(threads.lock().unwrap().is_empty(), "nothing ran");
    // One alone that asks for it: it runs there.
    let lone = telling(&viewer, "lone", every(5).in_calling_thread(), 3, &threads);
    crom::run(&[&viewer], vec![lone], vec![]).unwrap();
    assert!(threads.lock().unwrap().iter().all(|id| *id == std::thread::current().id()));
}

#[test]
fn a_guarded_state_of_a_component_is_shared_by_its_activities_and_by_nobody_else() {
    let t = TestDomain::new();
    let (planner, other) = (t.component("planner"), t.component("other"));
    let map = planner.guarded("map", 0u64).unwrap();
    // Before a run, any thread may use it: to prepare the state.
    map.with(|v| *v = 100).unwrap();
    let steps = Arc::new(AtomicU64::new(0));
    let mut activities = Vec::new();
    for name in ["update", "use_it"] {
        let mut activity = planner.activity(name, every(2)).unwrap();
        let (map, steps) = (map.clone(), steps.clone());
        activity
            .step((), move |ctx, _| {
                map.with(|v| *v += 1)?;
                if steps.fetch_add(1, Ordering::SeqCst) + 1 >= 20 {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap();
        activities.push(activity);
    }
    crom::run(&[&planner], activities, vec![]).unwrap();
    let total = steps.load(Ordering::SeqCst);
    assert_eq!(map.with(|v| *v).unwrap(), 100 + total, "every step of both reached it");
    // An activity of another component of the run is not among its users.
    let (map2, reached) = (map.clone(), Arc::new(AtomicBool::new(false)));
    let mut stranger = other.activity("stranger", every(2)).unwrap();
    let r = reached.clone();
    stranger
        .step((), move |_, _| {
            r.store(true, Ordering::SeqCst);
            map2.with(|v| *v += 1)?;
            Ok(())
        })
        .unwrap();
    let mut owner = planner.activity("owner", every(2)).unwrap();
    let m = map.clone();
    owner.step((), move |_, _| m.with(|_| ()).map(|_| ())).unwrap();
    let err = crom::run(&[&planner, &other], vec![owner, stranger], vec![]).unwrap_err();
    assert!(matches!(err, Error::Activity { .. }), "{err}");
    assert!(reached.load(Ordering::SeqCst));
}

// A state of several components (EasyNav's navigation state): each that uses it says so, and
// a run shares it among the activities and the chains with a step of all of them, once each.
#[test]
fn a_guarded_state_used_by_several_components_is_shared_by_all_of_them_and_by_nobody_else() {
    let t = TestDomain::new();
    let (planner, controller, stranger) = (t.component("planner"), t.component("controller"), t.component("stranger"));
    let map = planner.guarded("map", 0u64).unwrap();
    controller.uses(&map);
    controller.uses(&map);
    // One made by nobody, used by both.
    let board = crom::Guarded::new("board*", 0u64, &[]).unwrap();
    planner.uses(&board);
    controller.uses(&board);
    // One of its family, made before: used by the users of the family, never of its own.
    let early = crom::Guarded::new("board_early", 0u64, &[]).unwrap();
    let mut someone = stranger.activity("someone", every(2)).unwrap();
    let err = crom::Guarded::new("board_mine", 0u64, &[someone.owner()]).unwrap_err();
    assert!(matches!(err, Error::Argument(ref e) if e.contains("those of its family")), "{err}");
    someone.step((), |_, _| Ok(())).unwrap();
    drop(someone);
    let both = |activity: &mut crom::Activity<'static>, map: &crom::Guarded<u64>, board: &crom::Guarded<u64>| {
        let (map, board, steps) = (map.clone(), board.clone(), Arc::new(AtomicU64::new(0)));
        activity
            .step((), move |ctx, _| {
                map.with(|v| *v += 1)?;
                board.with(|v| *v += 1)?;
                if steps.fetch_add(1, Ordering::SeqCst) + 1 >= 10 {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap();
    };
    let mut update = planner.activity("update", every(2)).unwrap();
    both(&mut update, &map, &board);
    let mut follow = controller.activity("follow", every(2)).unwrap();
    both(&mut follow, &map, &board);
    // And a chain with a step of the controller.
    let mut rt = Chain::new("rt", every(2).max_cycles(10));
    let (m, b) = (map.clone(), board.clone());
    rt.add(&controller, (), move |_, _| {
        m.with(|v| *v += 1)?;
        b.with(|v| *v += 1).map(|_| ())
    })
    .unwrap()
    .cycle("rt");
    // One made while they run is of the family too.
    let late: Arc<std::sync::Mutex<Option<crom::Guarded<u64>>>> = Arc::default();
    let mut maker = planner.activity("maker", every(2)).unwrap();
    let (l, e) = (late.clone(), early.clone());
    maker
        .step((), move |_, _| {
            let mut made = l.lock().unwrap();
            if made.is_none() {
                e.with(|v| *v += 1)?;
                *made = Some(crom::Guarded::new("board_late", 0u64, &[])?);
            }
            Ok(())
        })
        .unwrap();
    crom::run(&[&planner, &controller], vec![update, follow, maker], vec![rt]).unwrap();
    assert_eq!(early.with(|v| *v).unwrap(), 1, "a user of the family reached one of it");
    let late = late.lock().unwrap().clone().expect("made in the run");
    assert_eq!(late.users().len(), 4, "{:?}", late.users());
    assert_eq!(early.users().len(), 4, "{:?}", early.users());
    let total = map.with(|v| *v).unwrap();
    assert!(total >= 10, "the steps of the three reached it: {total}");
    assert_eq!(board.with(|v| *v).unwrap(), total);
    let mut users = map.users();
    users.sort();
    assert_eq!(users.len(), 4, "once each, though said twice: {users:?}");
    assert!(users.iter().any(|u| u.contains("update")) && users.iter().any(|u| u.contains("follow")), "{users:?}");
    assert_eq!(board.users().len(), 4, "{:?}", board.users());
    // An activity of a component of the run that does not use it is refused while they run.
    let (m, e, reached) = (map.clone(), early.clone(), Arc::new(AtomicBool::new(false)));
    let mut strange = stranger.activity("strange", every(2)).unwrap();
    let r = reached.clone();
    strange
        .step((), move |_, _| {
            r.store(true, Ordering::SeqCst);
            // One of the family is refused as the family is.
            assert!(matches!(e.with(|_| ()), Err(Error::Activity { .. })));
            m.with(|v| *v += 1).map(|_| ())
        })
        .unwrap();
    let mut owner = controller.activity("owner", every(2)).unwrap();
    let m = map.clone();
    owner.step((), move |_, _| m.with(|_| ()).map(|_| ())).unwrap();
    let err = crom::run(&[&planner, &controller, &stranger], vec![owner, strange], vec![]).unwrap_err();
    assert!(matches!(err, Error::Activity { .. }), "{err}");
    assert!(reached.load(Ordering::SeqCst));
}

#[test]
fn an_activity_asks_its_rate_each_time_its_component_becomes_active() {
    let t = TestDomain::new();
    let node = t.component("node");
    // At most every millisecond by its schedule; 100 Hz by what it asks for.
    let (asked, steps) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)));
    let mut work = node.activity("work", every(1).realtime(crom::Realtime::IfPermitted)).unwrap();
    let a = asked.clone();
    work.hz_from(move || {
        a.fetch_add(1, Ordering::SeqCst);
        100.0
    })
    .unwrap();
    let (s, started) = (steps.clone(), Instant::now());
    work.step((), move |ctx, _| {
        s.fetch_add(1, Ordering::SeqCst);
        if started.elapsed() >= Duration::from_millis(300) {
            ctx.stop();
        }
        Ok(())
    })
    .unwrap();
    crom::run(&[&node], vec![work], vec![]).unwrap();
    // A third of a second at 100 Hz, not at 1 kHz: about thirty steps, its rate asked once.
    let took = started.elapsed();
    assert_eq!(asked.load(Ordering::SeqCst), 1);
    let ran = steps.load(Ordering::SeqCst) as f64;
    // Never more often than asked; in real time, about as often (16.18, the rule of time).
    let enough = ran >= 20.0 || !real_time_permitted();
    assert!(enough && ran <= took.as_secs_f64() * 100.0 + 3.0, "{ran} steps in {took:?}");
    // Said after its step: refused.
    let mut late = node.activity("late", every(1)).unwrap();
    late.step((), |_, _| Ok(())).unwrap();
    assert!(late.hz_from(|| 10.0).is_err());
}

#[test]
fn one_activity_that_did_its_cycles_says_max_cycles_and_one_that_stopped_says_step() {
    // Alone in a run (it then runs in the calling thread), its report says why it ended.
    let t = TestDomain::new();
    let c = t.component("alone");
    let mut work = c.activity("work", Schedule::every(Duration::from_millis(2)).max_cycles(3)).unwrap();
    work.step((), |_, _| Ok(())).unwrap();
    let reports = crom::run(&[&c], vec![work], vec![]).unwrap();
    assert_eq!((reports.activities[0].steps, reports.activities[0].stop), (3, Stop::MaxCycles));
    let mut asks = c.activity("asks", Schedule::every(Duration::from_millis(2))).unwrap();
    asks.step((), |ctx, _| {
        if ctx.number() >= 2 {
            ctx.stop();
        }
        Ok(())
    })
    .unwrap();
    let reports = crom::run(&[&c], vec![asks], vec![]).unwrap();
    assert_eq!((reports.activities[0].steps, reports.activities[0].stop), (2, Stop::Step));
}

// A declared schedule (D-174) that counts its steps and ends the run after `steps`, saying in
// which thread each ran.
fn declared<'a>(
    component: &Component<MemorySource>,
    schedule: Schedule,
    steps: u64,
    threads: &Arc<std::sync::Mutex<Vec<std::thread::ThreadId>>>,
) -> crom::Activity<'a> {
    let mut own = component.schedule(schedule).unwrap();
    let threads = threads.clone();
    let count = AtomicU64::new(0);
    own.step((), move |ctx, _| {
        threads.lock().unwrap().push(std::thread::current().id());
        if count.fetch_add(1, Ordering::SeqCst) + 1 >= steps {
            ctx.stop();
        }
        Ok(())
    })
    .unwrap();
    own
}

#[test]
fn a_declared_schedule_is_an_activity_with_the_name_of_its_component_run_here_when_alone() {
    let t = TestDomain::new();
    let talker = t.component("talker");
    let threads = Arc::new(std::sync::Mutex::new(Vec::new()));
    let own = declared(&talker, every(2), 10, &threads);
    assert_eq!(own.name(), "talker");
    assert_eq!(own.owner().name(), "talker");
    let reports = crom::run(&[&talker], vec![own], vec![]).unwrap();
    assert_eq!(reports.activities.len(), 1);
    assert_eq!((reports.activities[0].stop, reports.activities[0].steps), (Stop::Step, 10), "{reports:?}");
    let threads = threads.lock().unwrap();
    assert!(threads.iter().all(|id| *id == std::thread::current().id()), "a step ran outside the calling thread");
}

#[test]
fn several_components_with_their_own_schedules_run_each_in_its_thread_at_its_rate() {
    let t = TestDomain::new();
    let (fast, middle, slow) = (t.component("fast"), t.component("middle"), t.component("slow"));
    let (f, m, s) = (
        Arc::new(std::sync::Mutex::new(Vec::new())),
        Arc::new(std::sync::Mutex::new(Vec::new())),
        Arc::new(std::sync::Mutex::new(Vec::new())),
    );
    // 100 Hz ends the run after 100 steps (about a second): 50 Hz and 20 Hz run meanwhile.
    let reports = crom::run(
        &[&fast, &middle, &slow],
        vec![
            declared(&fast, every(10).realtime(crom::Realtime::IfPermitted), 100, &f),
            declared(&middle, every(20).realtime(crom::Realtime::IfPermitted), u64::MAX, &m),
            declared(&slow, every(50).realtime(crom::Realtime::IfPermitted), u64::MAX, &s),
        ],
        vec![],
    )
    .unwrap();
    let stops: Vec<Stop> = reports.activities.iter().map(|r| r.stop).collect();
    assert_eq!(stops, [Stop::Step, Stop::Together, Stop::Together], "{reports:?}");
    let (at50, at20) = (reports.activities[1].steps, reports.activities[2].steps);
    // At their rates, in real time; elsewhere they ran meanwhile.
    let rt = real_time_permitted();
    assert!(if rt { (40..=60).contains(&at50) } else { at50 > 0 }, "50 Hz for a second ran {at50} times");
    assert!(if rt { (15..=25).contains(&at20) } else { at20 > 0 }, "20 Hz for a second ran {at20} times");
    // Each in a thread of its own, none in the calling thread.
    let me = std::thread::current().id();
    let one = |list: &std::sync::Mutex<Vec<std::thread::ThreadId>>| {
        let list = list.lock().unwrap();
        assert!(list.iter().all(|id| *id == list[0] && *id != me));
        list[0]
    };
    let (a, b, c) = (one(&f), one(&m), one(&s));
    assert!(a != b && b != c && a != c);
}

#[test]
fn a_component_says_once_how_it_runs_its_schedule_or_activities() {
    let t = TestDomain::new();
    let threads = Arc::new(std::sync::Mutex::new(Vec::new()));
    // Its schedule and an activity: refused, saying to make the step one more activity.
    let both = t.component("both");
    let own = declared(&both, every(2), 1, &threads);
    let other = telling(&both, "report", every(2), 1, &threads);
    let refused = crom::run(&[&both], vec![own, other], vec![]);
    assert!(
        matches!(refused, Err(Error::Argument(ref e))
            if e.contains("/both declares its schedule and also has activities")
                && e.contains("one more activity (activity(\"both\", schedule, step))")),
        "{refused:?}"
    );
    // The same when the component keeps them.
    let kept = t.component("kept");
    kept.keep(telling(&kept, "report", every(2), 1, &threads)).unwrap();
    kept.keep(declared(&kept, every(2), 1, &threads)).unwrap();
    let refused = crom::run(&[&kept], vec![], vec![]);
    assert!(matches!(refused, Err(Error::Argument(ref e)) if e.contains("also has activities")), "{refused:?}");
    // Declared twice: said at once.
    let twice = t.component("twice");
    let _first = declared(&twice, every(2), 1, &threads);
    let again = twice.schedule(every(3));
    assert!(
        matches!(again, Err(Error::Cycle { ref reason, .. }) if reason.contains("already has a schedule")),
        "{again:?}"
    );
    assert!(threads.lock().unwrap().is_empty(), "nothing ran");
    // A schedule of nothing that wakes it is said when it is given its step, as for an activity.
    let lone = t.component("lone");
    let mut nothing = lone.schedule(Schedule::on_triggers()).unwrap();
    assert!(nothing.step((), |_, _| Ok(())).is_err());
}

// The names of the pages of status of the domain of `t`: what `crom ps` lists.
fn listed(t: &TestDomain) -> Vec<String> {
    let dir = Domain::with_dir(7, &t.dir).unwrap().status_dir();
    let mut names: Vec<String> = crom_shm::scan_status(&dir).unwrap().into_iter().map(|(_, i)| i.name).collect();
    names.sort();
    names
}

// The transitions the code of `component` makes, with the thread each one runs in.
type Made = Arc<std::sync::Mutex<Vec<(Transition, std::thread::ThreadId)>>>;

fn telling_transitions(component: &Component<MemorySource>) -> Made {
    let made = Made::default();
    let into = made.clone();
    component.on_transition(move |transition| {
        into.lock().unwrap().push((transition, std::thread::current().id()));
        Ok(())
    });
    made
}

#[test]
fn a_declared_schedule_is_one_cycle_with_the_name_of_its_component_that_drives_it() {
    let t = TestDomain::new();
    let talker = t.component("talker");
    let made = telling_transitions(&talker);
    let threads = Arc::new(std::sync::Mutex::new(Vec::new()));
    let own = declared(&talker, every(2), 5, &threads);
    assert_eq!(own.label(), "/talker");
    // Seen before it runs as one page, the component's.
    assert_eq!(listed(&t), ["/talker"]);
    assert!(talker.schedule(every(2)).is_err(), "declared twice");
    let seen = Arc::new(std::sync::Mutex::new(Vec::new()));
    let into = seen.clone();
    // While it runs: one page, `/talker`, which drives its life cycle itself.
    let lister = std::thread::spawn({
        let dir = t.dir.clone();
        move || {
            let dir = Domain::with_dir(7, &dir).unwrap().status_dir();
            let deadline = Instant::now() + LONG;
            loop {
                let found = crom_shm::scan_status(&dir).unwrap();
                if found.iter().any(|(_, i)| State::from_code(i.status.lifecycle) == Some(State::Active)) {
                    *into.lock().unwrap() = found.into_iter().map(|(_, i)| (i.name, i.role)).collect::<Vec<_>>();
                    return;
                }
                assert!(Instant::now() < deadline, "never active");
                std::thread::sleep(Duration::from_millis(1));
            }
        }
    });
    let reports = crom::run(&[&talker], vec![own], vec![]).unwrap();
    lister.join().unwrap();
    assert_eq!((reports.activities[0].stop, reports.activities[0].steps), (Stop::Step, 5), "{reports:?}");
    let seen = seen.lock().unwrap();
    assert_eq!(seen.len(), 1, "{seen:?}");
    assert_eq!(seen[0].0, "/talker");
    assert!(!seen[0].1.contains("drives the life cycle"), "{seen:?}");
    // Its transitions were made by its own cycle, in the thread of its steps.
    let me = std::thread::current().id();
    let made = made.lock().unwrap();
    assert_eq!(made.iter().map(|(t, _)| *t).collect::<Vec<_>>(), [Transition::Configure, Transition::Activate]);
    assert!(made.iter().all(|(_, id)| *id == me), "{made:?}");
    assert!(threads.lock().unwrap().iter().all(|id| *id == me));
}

#[test]
fn declared_schedules_drive_each_the_life_of_its_component_in_its_own_thread() {
    let t = TestDomain::new();
    let (clocked, woken) = (t.component("clocked"), t.component("woken"));
    let (clocked_made, woken_made) = (telling_transitions(&clocked), telling_transitions(&woken));
    // One by its clock (a cycle of its own), one woken by a trigger the other raises (a step of
    // a chain of its own): each in a thread of its own.
    let tick = clocked.trigger("tick").unwrap();
    let steps: Arc<std::sync::Mutex<Vec<(&'static str, std::thread::ThreadId)>>> = Arc::default();
    let mut by_clock = clocked.schedule(every(3)).unwrap();
    by_clock.raises(&tick).unwrap();
    let (raised, into) = (tick.clone(), steps.clone());
    by_clock
        .step((), move |_, _| {
            into.lock().unwrap().push(("clocked", std::thread::current().id()));
            raised.raise()
        })
        .unwrap();
    let mut by_trigger = woken.schedule(Schedule::on_triggers().handle_signals(false)).unwrap();
    by_trigger.on(&tick).unwrap();
    let into = steps.clone();
    by_trigger
        .step((), move |_, _| {
            into.lock().unwrap().push(("woken", std::thread::current().id()));
            Ok(())
        })
        .unwrap();
    let reports = std::thread::scope(|s| {
        let t = &t;
        let seen = steps.clone();
        let asker = s.spawn(move || {
            wait_for("both active", || {
                t.state_of("/clocked") == Some(State::Active) && t.state_of("/woken") == Some(State::Active)
            });
            // Each has stepped once in its thread before one of them goes down.
            wait_for("both stepping", || {
                let seen = seen.lock().unwrap();
                ["clocked", "woken"].iter().all(|who| seen.iter().any(|(w, _)| w == who))
            });
            // One page each, with its name: nothing that only drives, no `/x:x`.
            assert_eq!(listed(t), ["/clocked", "/woken"]);
            // Each answers for itself: one goes down, the other goes on.
            assert_eq!(t.ask("/woken", Transition::Deactivate), TRANSITION_OK);
            assert_eq!(t.state_of("/woken"), Some(State::Inactive));
            assert_eq!(t.state_of("/clocked"), Some(State::Active));
            // Finalized, its run ends, and with it the others.
            assert_eq!(t.ask("/woken", Transition::Shutdown), TRANSITION_OK);
        });
        let reports = crom::run(&[&clocked, &woken], vec![by_clock, by_trigger], vec![]).unwrap();
        asker.join().unwrap();
        reports
    });
    let stops: Vec<Stop> = reports.activities.iter().map(|r| r.stop).collect();
    assert_eq!(stops, [Stop::Together, Stop::Finalized], "{reports:?}");
    // Each component's transitions in the thread of its own steps, none in the calling thread.
    let me = std::thread::current().id();
    let steps = steps.lock().unwrap();
    let thread_of = |who: &str| steps.iter().find(|(w, _)| *w == who).map(|(_, id)| *id).unwrap();
    let (clocked_thread, woken_thread) = (thread_of("clocked"), thread_of("woken"));
    assert!(clocked_thread != woken_thread && clocked_thread != me && woken_thread != me);
    let clocked_made = clocked_made.lock().unwrap();
    assert_eq!(clocked_made.iter().map(|(t, _)| *t).collect::<Vec<_>>(), [Transition::Configure, Transition::Activate]);
    assert!(clocked_made.iter().all(|(_, id)| *id == clocked_thread), "{clocked_made:?}");
    let woken_made = woken_made.lock().unwrap();
    assert_eq!(
        woken_made.iter().map(|(t, _)| *t).collect::<Vec<_>>(),
        [Transition::Configure, Transition::Activate, Transition::Deactivate, Transition::Shutdown]
    );
    assert!(woken_made.iter().all(|(_, id)| *id == woken_thread), "{woken_made:?}");
}

#[test]
fn a_declared_schedule_cannot_be_driven_from_outside_and_comes_back_after_a_failed_run() {
    let t = TestDomain::new();
    let c = t.component("lone");
    let threads = Arc::new(std::sync::Mutex::new(Vec::new()));
    let own = declared(&c, every(2), 3, &threads);
    // The driver the bindings make for activities given in lists: refused, saying why.
    let driver = crom::driver(&c, State::Active);
    assert!(
        matches!(driver, Err(Error::Cycle { ref reason, .. }) if reason.contains("declares its schedule")),
        "{driver:?}"
    );
    // A run that fails before it starts (an activity of a stranger) leaves the component as it
    // was: its code is back, and its schedule runs in the next run.
    let made = telling_transitions(&c);
    let stranger = telling(&t.component("stranger"), "work", every(2), 1, &threads);
    let failed = crom::run(&[&c], vec![own, stranger], vec![]);
    assert!(matches!(failed, Err(Error::Argument(ref e)) if e.contains("is not of")), "{failed:?}");
    assert_eq!(listed(&t), Vec::<String>::new(), "nothing left behind");
    let again = declared(&c, every(2), 3, &threads);
    let reports = crom::run(&[&c], vec![again], vec![]).unwrap();
    assert_eq!(reports.activities[0].steps, 3);
    assert_eq!(made.lock().unwrap().len(), 2, "its code was given back");
}

// A component whose main cycle is a stage of a chain cannot also be given to the run, which
// drives its life cycle with a main cycle of its own: the run says what is wrong and what to do.
#[test]
fn the_component_of_a_chain_given_to_the_run_is_said_clearly() {
    let t = TestDomain::new();
    let sensor = t.component("sensor_of_chain");
    let mut chain = Chain::new("rt", every(5).max_cycles(3));
    chain.add(&sensor, (), |_, _| Ok(())).unwrap();
    let refused = crom::run(&[&sensor], vec![], vec![chain]).unwrap_err().to_string();
    assert!(!refused.contains("give the others a name"), "{refused}");
    assert!(refused.contains("chain 'rt'") && refused.contains(".cycle("), "{refused}");
}
