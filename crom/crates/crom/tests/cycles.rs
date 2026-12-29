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

//! More than one cycle in a component, stages of a sequence at a rate of their own, and
//! stages with code for their transitions.

use crom::{
    Begin, Component, Cycle, Domain, Error, Event, Schedule, Sequence, State, Stop, Transition, TRANSITION_INVALID,
    TRANSITION_OK,
};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::Mutex;
use std::time::{Duration, Instant};

const LONG: Duration = Duration::from_secs(20);

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-cycles-test-{}-{}",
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

    // What `crom ps` would show: the names of the cycles there are, in order.
    fn names(&self) -> Vec<String> {
        let found = crom_shm::scan_status(&self.domain().status_dir()).unwrap();
        let mut names: Vec<String> = found.into_iter().map(|(_, info)| info.name).collect();
        names.sort();
        names
    }

    fn status(&self, name: &str) -> crom_shm::StatusInfo {
        let deadline = Instant::now() + LONG;
        loop {
            let found = crom_shm::scan_status(&self.domain().status_dir()).unwrap();
            if let Some((_, info)) = found.into_iter().find(|(_, info)| info.name == name) {
                return info;
            }
            assert!(Instant::now() < deadline, "{name} never appeared");
            std::thread::sleep(Duration::from_millis(2));
        }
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

fn refused(result: Result<Cycle, Error>) -> String {
    match result {
        Err(Error::Cycle { name, reason }) => format!("{name}: {reason}"),
        other => panic!("not refused as a cycle: {other:?}"),
    }
}

#[test]
fn a_component_has_one_main_cycle_and_others_with_a_name() {
    let t = TestDomain::new();
    let c = t.component("robot");
    let main = Cycle::for_component(&c, every(5)).unwrap();
    let fast = Cycle::for_component_as(&c, "fast", every(1)).unwrap();
    assert_eq!(t.names(), ["/robot", "/robot:fast"]);

    // One with each name at a time.
    assert!(refused(Cycle::for_component(&c, every(5))).contains("already has a main cycle"));
    assert!(refused(Cycle::for_component_as(&c, "fast", every(1))).contains("already has a cycle 'fast'"));
    // Names a person can type and a file can have.
    for bad in ["", "two words", "a:b", "a/b", "ñ", "a.b", "-x"] {
        let said = refused(Cycle::for_component_as(&c, bad, every(1)));
        assert!(said.contains("not a name for a cycle"), "{bad}: {said}");
    }
    assert_eq!(t.names(), ["/robot", "/robot:fast"], "a refused cycle left something behind");
    let _other = Cycle::for_component_as(&c, "slow_2", every(50)).unwrap();

    // A name is free again when its cycles are gone.
    drop(fast);
    drop(main);
    let _fast = Cycle::for_component_as(&c, "fast", every(1)).unwrap();
    let _main = Cycle::for_component(&c, every(5)).unwrap();
    // Another component has its own names.
    let d = t.component("other");
    let _theirs = Cycle::for_component_as(&d, "fast", every(1)).unwrap();
}

// Shuts the component `name` down if the test fails, so that its cycles end and the scope that
// runs them returns. Nothing here may panic again: that would abort the whole test binary.
fn end_on_panic(t: &TestDomain, name: &str) {
    if !std::thread::panicking() {
        return;
    }
    let found = crom_shm::scan_status(&t.domain().status_dir()).unwrap_or_default();
    if let Some((path, _)) = found.into_iter().find(|(_, info)| info.name == name) {
        let _ = crom_shm::request(&path, Transition::Shutdown as u64, Duration::from_secs(5));
    }
}

#[test]
fn the_cycles_with_a_name_follow_the_life_cycle_the_main_one_drives() {
    let t = TestDomain::new();
    let c = t.component("robot");
    assert_eq!(c.state(), State::Unconfigured);
    let (slow, fast) = (AtomicU64::new(0), AtomicU64::new(0));
    let stop = AtomicBool::new(false);
    std::thread::scope(|scope| {
        // An assertion that fails ends the cycles too: otherwise the scope waits for them
        // for ever, and the failure is never told.
        let _end = crom::testing::defer(|| end_on_panic(&t, "/robot"));
        // Cycles with a name of their own (what an activity has): they follow the life cycle
        // the main one drives.
        let quick = scope.spawn(|| {
            let mut cycle =
                Cycle::for_component_as(&c, "fast", every(1).realtime(crom::Realtime::IfPermitted)).unwrap();
            loop {
                match cycle.begin(&mut ()).unwrap() {
                    Begin::Step(tick) => {
                        fast.fetch_add(1, Ordering::SeqCst);
                        assert!(tick.cycle >= 1);
                        cycle.end(&mut ());
                    }
                    Begin::Stop(_) => return cycle.report(),
                    _ => {}
                }
            }
        });
        // No main cycle yet: nobody took the component anywhere, so nothing runs.
        std::thread::sleep(Duration::from_millis(30));
        assert_eq!(fast.load(Ordering::SeqCst), 0, "ran in a component that is not active");
        assert_eq!(State::from_code(t.status("/robot:fast").status.lifecycle), Some(State::Unconfigured));

        let main = scope.spawn(|| {
            let schedule = every(10).start_in(State::Inactive).realtime(crom::Realtime::IfPermitted);
            let mut cycle = Cycle::for_component(&c, schedule).unwrap();
            loop {
                match cycle.begin(&mut ()).unwrap() {
                    Begin::Step(_) => {
                        slow.fetch_add(1, Ordering::SeqCst);
                        if stop.load(Ordering::SeqCst) {
                            cycle.stop();
                        }
                        cycle.end(&mut ());
                    }
                    Begin::Stop(stop) => return stop,
                    _ => {}
                }
            }
        });
        // Inactive: still nothing, and both say where the component is.
        wait_for("the component to be inactive", || c.state() == State::Inactive);
        wait_for("the fast cycles to see it", || {
            State::from_code(t.status("/robot:fast").status.lifecycle) == Some(State::Inactive)
        });
        std::thread::sleep(Duration::from_millis(20));
        assert_eq!((slow.load(Ordering::SeqCst), fast.load(Ordering::SeqCst)), (0, 0));

        // Active: both run, each at its rate.
        assert_eq!(t.ask("/robot", Transition::Activate), TRANSITION_OK);
        wait_for("both to run", || slow.load(Ordering::SeqCst) >= 5);
        let (s, f) = (slow.load(Ordering::SeqCst), fast.load(Ordering::SeqCst));
        // Each at its rate: a loaded machine makes cycles of no real time run fewer (16.18).
        let rt = std::thread::spawn(|| crom_shm::rt::RealTime::enter(1, None).is_ok()).join().unwrap();
        assert!(f >= 3 * s || (!rt && f > 0), "the fast cycles ran {f} times and the slow ones {s}");
        assert_eq!(c.state(), State::Active);

        // The life cycle is asked of the component, not of its other cycles.
        assert_eq!(t.ask("/robot:fast", Transition::Deactivate), TRANSITION_INVALID);
        assert_eq!(c.state(), State::Active);

        // Inactive again: the fast cycles stop with the component.
        assert_eq!(t.ask("/robot", Transition::Deactivate), TRANSITION_OK);
        wait_for("the fast cycles to see it", || {
            State::from_code(t.status("/robot:fast").status.lifecycle) == Some(State::Inactive)
        });
        let frozen = fast.load(Ordering::SeqCst);
        std::thread::sleep(Duration::from_millis(20));
        assert!(fast.load(Ordering::SeqCst) <= frozen + 1, "the fast cycles went on in an inactive component");

        // Shut down: the run of the fast cycles ends, as the main one does.
        assert_eq!(t.ask("/robot", Transition::Shutdown), TRANSITION_OK);
        assert_eq!(main.join().unwrap(), Stop::Finalized);
        let report = quick.join().unwrap();
        assert_eq!(report.stop, Stop::Finalized);
        assert!(report.steps >= 15, "{report:?}");
        assert_eq!(c.state(), State::Finalized);
    });
}

#[test]
fn components_of_a_process_share_one_life_cycle() {
    let t = TestDomain::new();
    let leader = t.component("system");
    let (mut sensors, mut control) = (t.component("sensors"), t.component("control"));
    sensors.follow(&leader).unwrap();
    control.follow(&leader).unwrap();
    // Said once, before it has cycles, and never of itself.
    let refused = |result: Result<(), Error>| match result {
        Err(Error::Cycle { name, reason }) => format!("{name}: {reason}"),
        other => panic!("not refused: {other:?}"),
    };
    let mut alone = t.component("alone");
    let same = t.component("alone");
    assert!(refused(control.follow(&leader)).contains("already follows"));
    assert!(refused(control.follow(&sensors)).contains("already follows"), "the same life cycle, through another");
    let busy = Cycle::for_component(&alone, every(5)).unwrap();
    assert!(refused(alone.follow(&leader)).contains("already has cycles"));
    drop(busy);
    drop(same);
    assert_eq!(
        (leader.state(), sensors.state(), control.state()),
        (State::Unconfigured, State::Unconfigured, State::Unconfigured)
    );

    let counts = [AtomicU64::new(0), AtomicU64::new(0), AtomicU64::new(0)];
    let log: Mutex<Vec<String>> = Mutex::new(Vec::new());
    let stop = AtomicBool::new(false);
    std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        // A fast sequence with cycles "rt" of the two followers, in its own thread.
        let fast = scope.spawn(|| {
            let mut sequence = Sequence::new();
            sequence
                .add(&sensors, (), |ctx, ()| {
                    counts[0].fetch_add(1, Ordering::SeqCst);
                    if stop.load(Ordering::SeqCst) {
                        ctx.stop();
                    }
                    Ok(())
                })
                .unwrap()
                .cycle("rt");
            sequence
                .add(&control, (), |_, ()| {
                    counts[1].fetch_add(1, Ordering::SeqCst);
                    Ok(())
                })
                .unwrap()
                .cycle("rt");
            sequence.run(every(1)).unwrap()
        });
        // The slow one: the leader, with code for its transitions, and the main cycles of
        // a follower after it.
        let slow = scope.spawn(|| {
            let mut sequence = Sequence::new();
            sequence
                .add_managed(&leader, (), |event, ()| {
                    match event {
                        Event::Transition(transition) => log.lock().unwrap().push(transition.name().to_string()),
                        Event::Step(ctx) => {
                            if stop.load(Ordering::SeqCst) {
                                ctx.stop();
                            }
                        }
                    }
                    Ok(())
                })
                .unwrap()
                .start_in(State::Inactive);
            sequence
                .add(&control, (), |_, ()| {
                    counts[2].fetch_add(1, Ordering::SeqCst);
                    Ok(())
                })
                .unwrap();
            sequence.run(every(5)).unwrap()
        });
        // Inactive: configured once, and nobody works.
        wait_for("the leader to be inactive", || leader.state() == State::Inactive);
        std::thread::sleep(Duration::from_millis(20));
        assert_eq!(counts.iter().map(|c| c.load(Ordering::SeqCst)).sum::<u64>(), 0);
        assert_eq!((sensors.state(), control.state()), (State::Inactive, State::Inactive));
        // The life cycle is asked of the leader: nobody else makes transitions.
        assert_eq!(t.ask("/control", Transition::Activate), TRANSITION_INVALID);
        assert_eq!(t.ask("/sensors:rt", Transition::Activate), TRANSITION_INVALID);
        assert_eq!(leader.state(), State::Inactive);

        assert_eq!(t.ask("/system", Transition::Activate), TRANSITION_OK);
        wait_for("everybody to work", || counts.iter().all(|c| c.load(Ordering::SeqCst) >= 3));
        assert_eq!((sensors.state(), control.state()), (State::Active, State::Active));
        for name in ["/system", "/sensors:rt", "/control:rt", "/control"] {
            assert_eq!(State::from_code(t.status(name).status.lifecycle), Some(State::Active), "{name}");
        }

        assert_eq!(t.ask("/system", Transition::Deactivate), TRANSITION_OK);
        wait_for("the followers to see it", || {
            State::from_code(t.status("/sensors:rt").status.lifecycle) == Some(State::Inactive)
                && State::from_code(t.status("/control").status.lifecycle) == Some(State::Inactive)
        });
        let frozen: Vec<u64> = counts.iter().map(|c| c.load(Ordering::SeqCst)).collect();
        std::thread::sleep(Duration::from_millis(20));
        let later: Vec<u64> = counts.iter().map(|c| c.load(Ordering::SeqCst)).collect();
        assert!(later.iter().zip(&frozen).all(|(l, f)| l <= &(f + 1)), "{frozen:?} then {later:?}");

        assert_eq!(t.ask("/system", Transition::Activate), TRANSITION_OK);
        wait_for("everybody to work again", || counts[2].load(Ordering::SeqCst) > later[2]);
        stop.store(true, Ordering::SeqCst);
        fast.join().unwrap();
        slow.join().unwrap();
        // Only the leader ran code for the transitions, once each.
        assert_eq!(*log.lock().unwrap(), ["configure", "activate", "deactivate", "activate"]);
    });
}

// Runs a sequence of `cycles` cycles every 10 ms whose first stage counts them, and returns
// in which of them each of the other stages ran, with the report.
fn paced(t: &TestDomain, cycles: u64, periods_us: &[u64]) -> (Vec<Vec<u64>>, crom::ChainReport) {
    let counter = t.component("counter");
    let stages: Vec<_> = (0..periods_us.len()).map(|i| t.component(&format!("stage{i}"))).collect();
    let now = AtomicU64::new(0);
    let ran: Vec<Mutex<Vec<u64>>> = periods_us.iter().map(|_| Mutex::new(Vec::new())).collect();
    let mut sequence = Sequence::new();
    sequence
        .add(&counter, (), |ctx, ()| {
            now.store(ctx.number(), Ordering::SeqCst);
            Ok(())
        })
        .unwrap();
    for (i, stage) in stages.iter().enumerate() {
        let (now, ran) = (&now, &ran[i]);
        sequence
            .add(stage, (), move |_, ()| {
                ran.lock().unwrap().push(now.load(Ordering::SeqCst));
                Ok(())
            })
            .unwrap()
            .every(Duration::from_micros(periods_us[i]));
    }
    let report = sequence.run(every(10).max_cycles(cycles)).unwrap();
    (ran.iter().map(|r| r.lock().unwrap().clone()).collect(), report)
}

#[test]
fn a_stage_goes_at_a_rate_of_its_own_without_drift() {
    // Every cycle, every third one, and a rate the sequence does not divide: 25 ms in
    // cycles of 10 ms runs at 0, 30 (for 25), 50, 80 (for 75), 100...
    // The pattern is exact while the sequence itself loses no cycle: on a machine that
    // is busy with other things it may, so a run that did is tried again.
    let mut clean = None;
    for _ in 0..10 {
        let t = TestDomain::new();
        let (ran, report) = paced(&t, 30, &[10_000, 30_000, 25_000]);
        // However it went, nobody runs more often than its rate, nor is held. The instants
        // that passed are the cycles that ran and those skipped (16.18: what holds on any load).
        assert_eq!(report.whole.steps, 30);
        assert_eq!(ran[0], (1..=30).collect::<Vec<u64>>());
        let passed = 30 + report.whole.skipped;
        let most = |period: u64| (passed * 10).div_ceil(period);
        assert!(ran[1].len() as u64 <= most(30) && ran[2].len() as u64 <= most(25), "{ran:?} {passed}");
        assert!(report.stages.iter().all(|(_, stage)| stage.held == 0), "{report:?}");
        if report.whole.skipped == 0 {
            clean = Some((ran, report));
            break;
        }
    }
    let (ran, report) = clean.expect("the sequence lost cycles in every one of ten runs");
    assert_eq!(ran[1], [1, 4, 7, 10, 13, 16, 19, 22, 25, 28]);
    assert_eq!(ran[2], [1, 4, 6, 9, 11, 14, 16, 19, 21, 24, 26, 29]);
    let steps: Vec<u64> = report.stages.iter().map(|(_, stage)| stage.steps).collect();
    assert_eq!(steps, [30, 30, 10, 12]);
    // The cycles of the sequence that are not its own are neither held nor skipped.
    assert!(report.stages.iter().all(|(_, stage)| stage.skipped == 0), "{report:?}");
    // Each one says its own rate to whoever looks.
    let t2 = TestDomain::new();
    let (a, b) = (t2.component("a"), t2.component("b"));
    let build = || {
        let mut sequence = Sequence::new();
        sequence.add(&a, (), |_, ()| Ok(())).unwrap();
        sequence
            .add(&b, (), |ctx, ()| {
                if ctx.number() == 2 {
                    ctx.stop();
                }
                assert_eq!(ctx.period(), Duration::from_millis(10));
                Ok(())
            })
            .unwrap()
            .hz(100.0);
        sequence
    };
    std::thread::scope(|scope| {
        let run = scope.spawn(|| build().run(every(2)).unwrap());
        assert_eq!(t2.status("/b").status.period_ns, 10_000_000);
        assert_eq!(t2.status("/a").status.period_ns, 2_000_000);
        run.join().unwrap();
    });
}

#[test]
fn a_stage_cannot_go_faster_than_its_sequence_nor_at_no_rate() {
    let t = TestDomain::new();
    let a = t.component("a");
    let run = |setup: &dyn Fn(&mut crom::StageSetup)| {
        let mut sequence = Sequence::new();
        setup(sequence.add(&a, (), |_, ()| Ok(())).unwrap());
        match sequence.run(every(10).max_cycles(1)) {
            Err(Error::Cycle { name, reason }) => format!("{name}: {reason}"),
            other => panic!("not refused: {other:?}"),
        }
    };
    let said = run(&|stage| {
        stage.every(Duration::from_millis(5));
    });
    assert!(said.contains("/a") && said.contains("more often than its sequence"), "{said}");
    assert!(run(&|stage| {
        stage.hz(1000.0);
    })
    .contains("more often"));
    for hz in [0.0, -3.0, f64::NAN, f64::INFINITY] {
        let said = run(&|stage| {
            stage.hz(hz);
        });
        assert!(said.contains("is not a rate for a stage"), "{hz}: {said}");
    }
    assert!(run(&|stage| {
        stage.every(Duration::ZERO);
    })
    .contains("is not a rate"));
    assert!(run(&|stage| {
        stage.deadline(Duration::ZERO);
    })
    .contains("deadline"));
    // Nothing of what was refused is left: the component can be used.
    let mut sequence = Sequence::new();
    sequence.add(&a, (), |_, ()| Ok(())).unwrap().hz(100.0);
    assert_eq!(sequence.run(every(10).max_cycles(2)).unwrap().stages[0].1.steps, 2);
}

#[test]
fn the_deadline_of_a_stage_is_the_one_of_its_sequence_unless_it_has_one() {
    let t = TestDomain::new();
    let (a, b) = (t.component("a"), t.component("b"));
    let slow = |_: &crom::Ctx<'_>, _: &mut ()| {
        std::thread::sleep(Duration::from_millis(25));
        Ok(())
    };
    // Its own cycles are 60 ms apart, but it is part of cycles that must end in 20.
    let mut sequence = Sequence::new();
    sequence.add(&a, (), slow).unwrap().every(Duration::from_millis(60));
    let report = sequence.run(every(20).max_cycles(6)).unwrap();
    let stage = report.stages[0].1.clone();
    assert!(stage.steps >= 1 && stage.deadline_misses == stage.steps, "{report:?}");
    // Unless it says how long it may take.
    let mut sequence = Sequence::new();
    sequence.add(&b, (), slow).unwrap().every(Duration::from_millis(60)).deadline(Duration::from_secs(5));
    let report = sequence.run(every(20).max_cycles(6)).unwrap();
    let stage = report.stages[0].1.clone();
    assert!(stage.steps >= 1 && stage.deadline_misses == 0, "{report:?}");
}

#[test]
fn a_stage_that_falls_behind_does_not_catch_up() {
    let t = TestDomain::new();
    let (stall, paced) = (t.component("stall"), t.component("paced"));
    let ran = AtomicU64::new(0);
    let mut sequence = Sequence::new();
    sequence
        .add(&stall, (), |ctx, ()| {
            // One cycle of the sequence takes as long as five of the other's.
            if ctx.number() == 3 {
                std::thread::sleep(Duration::from_millis(52));
            }
            Ok(())
        })
        .unwrap();
    sequence
        .add(&paced, (), |_, ()| {
            ran.fetch_add(1, Ordering::SeqCst);
            Ok(())
        })
        .unwrap()
        .every(Duration::from_millis(10));
    let started = Instant::now();
    let report = sequence.run(every(5).max_cycles(20)).unwrap();
    let elapsed = started.elapsed();
    let stage = report.stages[1].1.clone();
    // What went by is counted and not replayed: about one run per 10 ms of the run, no more.
    assert!(stage.skipped >= 3, "{report:?}");
    let most = u64::try_from(elapsed.as_millis() / 10).unwrap() + 2;
    assert!(stage.steps <= most, "{} steps in {elapsed:?}: {report:?}", stage.steps);
    assert_eq!(stage.steps, ran.load(Ordering::SeqCst));
}

#[test]
fn a_stage_runs_its_code_for_its_transitions_and_can_refuse() {
    let t = TestDomain::new();
    let (a, b, c) = (t.component("a"), t.component("b"), t.component("c"));
    let log: Mutex<Vec<String>> = Mutex::new(Vec::new());
    let said = |what: String| log.lock().unwrap().push(what);
    let stop = AtomicBool::new(false);
    let b_steps = AtomicU64::new(0);
    let build = || {
        let mut sequence = Sequence::new();
        sequence
            .add_managed(&a, (), |event, ()| {
                match event {
                    Event::Transition(transition) => said(format!("a {}", transition.name())),
                    Event::Step(ctx) => {
                        if ctx.number() == 1 {
                            said("a step".to_string());
                        }
                        if stop.load(Ordering::SeqCst) {
                            ctx.stop();
                        }
                    }
                }
                Ok(())
            })
            .unwrap();
        sequence
            .add_managed(&b, (), |event, ()| match event {
                // It does not want to work until it is asked twice.
                Event::Transition(Transition::Activate) if b_steps.load(Ordering::SeqCst) == 0 && !said_twice(&log) => {
                    said("b refuses".to_string());
                    Err(crom::refuse("not yet"))
                }
                Event::Transition(transition) => {
                    said(format!("b {}", transition.name()));
                    Ok(())
                }
                Event::Step(_) => {
                    b_steps.fetch_add(1, Ordering::SeqCst);
                    Ok(())
                }
            })
            .unwrap();
        // One that starts further back than the others, and has no code for its transitions.
        sequence
            .add(&c, (), |ctx, ()| {
                if ctx.number() == 1 {
                    said("c step".to_string());
                }
                Ok(())
            })
            .unwrap()
            .start_in(State::Inactive);
        sequence
    };
    std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        let run = scope.spawn(|| build().run(every(2)).unwrap());
        // In the first cycle each one is taken to where it starts, in order, and runs.
        wait_for("a to run", || log.lock().unwrap().iter().any(|l| l == "a step"));
        wait_for("b to settle", || c.state() == State::Inactive);
        assert_eq!(
            log.lock().unwrap()[..5],
            ["a configure", "a activate", "a step", "b configure", "b refuses"].map(String::from)
        );
        assert_eq!((a.state(), b.state(), c.state()), (State::Active, State::Inactive, State::Inactive));
        std::thread::sleep(Duration::from_millis(10));
        assert_eq!(b_steps.load(Ordering::SeqCst), 0);

        // From outside, each one by its name; the others go on.
        assert_eq!(t.ask("/b", Transition::Activate), TRANSITION_OK);
        wait_for("b to run", || b_steps.load(Ordering::SeqCst) >= 3);
        assert_eq!(t.ask("/c", Transition::Activate), TRANSITION_OK);
        wait_for("c to run", || log.lock().unwrap().iter().any(|l| l == "c step"));
        assert_eq!(t.ask("/a", Transition::Deactivate), TRANSITION_OK);
        assert!(log.lock().unwrap().contains(&"a deactivate".to_string()));
        let frozen = b_steps.load(Ordering::SeqCst);
        wait_for("b to go on without a", || b_steps.load(Ordering::SeqCst) >= frozen + 3);
        assert_eq!(t.ask("/a", Transition::Activate), TRANSITION_OK);
        stop.store(true, Ordering::SeqCst);
        let report = run.join().unwrap();
        assert_eq!(report.whole.stop, Stop::Step);
        assert_eq!(report.stages.len(), 3);
    });
}

// Whether `b` was already asked to activate once.
fn said_twice(log: &Mutex<Vec<String>>) -> bool {
    log.lock().unwrap().iter().any(|l| l == "b refuses")
}

#[test]
fn two_sequences_share_components_one_cycle_each() {
    let t = TestDomain::new();
    let (sensors, control) = (t.component("sensors"), t.component("control"));
    let counts = [AtomicU64::new(0), AtomicU64::new(0), AtomicU64::new(0), AtomicU64::new(0)];
    let stop = AtomicBool::new(false);
    std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        // The fast one: both components, in their cycles "rt".
        let fast = scope.spawn(|| {
            let mut sequence = Sequence::new();
            sequence
                .add(&sensors, (), |ctx, ()| {
                    counts[0].fetch_add(1, Ordering::SeqCst);
                    if stop.load(Ordering::SeqCst) {
                        ctx.stop();
                    }
                    Ok(())
                })
                .unwrap()
                .cycle("rt");
            sequence
                .add(&control, (), |_, ()| {
                    counts[1].fetch_add(1, Ordering::SeqCst);
                    Ok(())
                })
                .unwrap()
                .cycle("rt")
                .every(Duration::from_millis(3));
            sequence.run(every(1).realtime(crom::Realtime::IfPermitted)).unwrap()
        });
        // The slow one: the same components, in their main cycles.
        let slow = scope.spawn(|| {
            let mut sequence = Sequence::new();
            sequence
                .add(&sensors, (), |ctx, ()| {
                    counts[2].fetch_add(1, Ordering::SeqCst);
                    if stop.load(Ordering::SeqCst) {
                        ctx.stop();
                    }
                    Ok(())
                })
                .unwrap();
            sequence
                .add(&control, (), |_, ()| {
                    counts[3].fetch_add(1, Ordering::SeqCst);
                    Ok(())
                })
                .unwrap();
            sequence.run(every(10).realtime(crom::Realtime::IfPermitted)).unwrap()
        });
        wait_for("the slow ones to run", || counts[3].load(Ordering::SeqCst) >= 5);
        assert_eq!(t.names(), ["/control", "/control:rt", "/sensors", "/sensors:rt"]);
        let seen: Vec<u64> = counts.iter().map(|c| c.load(Ordering::SeqCst)).collect();
        // Each at its rate, in real time (16.18); on any machine, every one ran.
        let rt = std::thread::spawn(|| crom_shm::rt::RealTime::enter(1, None).is_ok()).join().unwrap();
        assert!(!rt || (seen[0] >= 3 * seen[2] && seen[1] >= seen[3]), "{seen:?}");
        assert!(!rt || seen[0] >= 2 * seen[1], "{seen:?}");
        stop.store(true, Ordering::SeqCst);
        let (fast, slow) = (fast.join().unwrap(), slow.join().unwrap());
        assert_eq!(fast.stages[1].0, "/control:rt");
        assert_eq!(slow.stages[1].0, "/control");
        assert!(fast.stages.iter().chain(&slow.stages).all(|(_, stage)| stage.steps > 0), "{fast:?} {slow:?}");
    });
}

// The cycle whose step asks to stop is the last: the periods after it are not skipped.
#[test]
fn no_period_is_skipped_after_the_last_cycle() {
    let t = TestDomain::new();
    let mut alone = t.component("alone");
    let mut before = u64::MAX;
    let report = alone
        .run(every(10), (), |ctx, ()| {
            if ctx.number() == 3 {
                // Five periods past its instant, and the last.
                before = ctx.skipped();
                std::thread::sleep(Duration::from_millis(50));
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    assert_eq!((report.stop, report.steps, report.skipped), (Stop::Step, 3, before), "{report:?}");
    // In a sequence, asked by a stage after the slow one.
    let (first, second) = (t.component("first"), t.component("second"));
    let before = AtomicU64::new(u64::MAX);
    let mut sequence = Sequence::new();
    sequence
        .add(&first, (), |ctx, ()| {
            if ctx.number() == 3 {
                before.store(ctx.skipped(), Ordering::SeqCst);
                std::thread::sleep(Duration::from_millis(50));
            }
            Ok(())
        })
        .unwrap();
    sequence
        .add(&second, (), |ctx, ()| {
            if ctx.number() == 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    let report = sequence.run(every(10)).unwrap();
    let whole = report.whole;
    assert_eq!((whole.stop, whole.steps, whole.skipped), (Stop::Step, 3, before.load(Ordering::SeqCst)), "{whole:?}");
}

// A step that asks to stop and fails ends the run with its error, not as a stop it asked for.
#[test]
fn a_step_that_asks_to_stop_and_fails_returns_its_error() {
    let t = TestDomain::new();
    let mut alone = t.component("alone");
    let result = alone.run(every(1), (), |ctx, ()| {
        if ctx.number() == 3 {
            ctx.stop();
            return Err(Error::Argument("stopped and failed".into()));
        }
        Ok(())
    });
    match result {
        Err(Error::Argument(text)) => assert_eq!(text, "stopped and failed"),
        other => panic!("{other:?}"),
    }
}
