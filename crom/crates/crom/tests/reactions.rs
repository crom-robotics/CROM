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

//! What the cycles do when they keep missing their deadline, or an input keeps being stale:
//! a warning by default; deactivate, fault or stop when the schedule says so.

use crom::{Component, Domain, Error, Miss, Options, Schedule, State, Stop, Transition, TRANSITION_OK};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

const MS: Duration = Duration::from_millis(1);
const SECOND: Duration = Duration::from_secs(1);

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-reactions-test-{}-{}",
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
        let mut s = MemorySource::new();
        s.insert("t/msg/Text", "string data");
        Component::builder(name).domain(self.domain()).interfaces(s).build().unwrap()
    }

    fn status(&self, name: &str) -> Option<crom_shm::StatusInfo> {
        crom_shm::scan_status(&self.domain().status_dir()).unwrap().into_iter().map(|(_, i)| i).find(|i| i.name == name)
    }

    fn ask(&self, name: &str, transition: Transition) -> u64 {
        let start = Instant::now();
        loop {
            let found = crom_shm::scan_status(&self.domain().status_dir()).unwrap();
            if let Some((path, _)) = found.into_iter().find(|(_, info)| info.name == name) {
                return crom_shm::request(&path, transition as u64, Duration::from_secs(5)).unwrap();
            }
            assert!(start.elapsed() < Duration::from_secs(5), "{name} never appeared");
            std::thread::sleep(MS);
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

// Which cycles missed their deadline, from what each step was told of the cycles before it
// and what the report says of all: a loaded machine misses more than the slow steps of a
// test, and those misses are as real (deadlines follow the monotonic clock, 10.4).
fn missed(before: &[u64], total: u64) -> Vec<bool> {
    let after = before.iter().skip(1).copied().chain(std::iter::once(total));
    before.iter().zip(after).map(|(b, a)| a > *b).collect()
}

// The cycle at which a reaction to `after` misses in the last `within` cycles comes (D-82).
fn reaction_at(missed: &[bool], after: usize, within: usize) -> Option<usize> {
    (0..missed.len()).find(|&k| missed[k.saturating_sub(within - 1)..=k].iter().filter(|m| **m).count() >= after)
}

fn wait_for(what: &str, mut f: impl FnMut() -> bool) {
    let start = Instant::now();
    while !f() {
        assert!(start.elapsed() < Duration::from_secs(10), "{what}");
        std::thread::sleep(MS);
    }
}

// Verifies SR-26.
#[test]
fn reactions_that_make_no_sense_are_refused() {
    let t = TestDomain::new();
    for (schedule, part) in [
        (every(10).on_miss(Miss::Fault, 0, 3), "0 misses in 3 cycles"),
        (every(10).on_miss(Miss::Fault, 4, 3), "4 misses in 3 cycles"),
        (every(10).on_miss(Miss::Fault, 1, 0), "1 misses in 0 cycles"),
        (every(10).on_miss(Miss::Fault, 1, crom::MAX_MISS_WINDOW + 1), "from 1 to 64 cycles"),
        (every(10).on_stale(Miss::Stop, 0), "on_stale: after 0 cycles"),
    ] {
        let mut c = t.component("c");
        match c.run(schedule, (), |_, ()| Ok(())) {
            Err(e @ Error::Cycle { .. }) => assert!(e.to_string().contains(part), "{e}"),
            other => panic!("{part}: {other:?}"),
        }
    }
}

// Verifies SR-26.
#[test]
fn a_cycle_that_keeps_missing_its_deadline_stops_when_asked() {
    let t = TestDomain::new();
    let mut c = t.component("slow");
    let before = std::sync::Mutex::new(Vec::new());
    // Two slow cycles in four: on the second, the run ends (on a quiet machine, the sixth).
    let schedule = every(5).deadline(2 * MS).on_miss(Miss::Stop, 2, 4);
    let report = c
        .run(schedule, (), |ctx, ()| {
            let mut before = before.lock().unwrap();
            before.push(ctx.deadline_misses());
            if before.len() == 4 || before.len() == 6 {
                std::thread::sleep(6 * MS);
            }
            Ok(())
        })
        .unwrap();
    assert_eq!(report.stop, Stop::DeadlineMissed);
    let missed = missed(&before.into_inner().unwrap(), report.deadline_misses);
    assert!([3, 5].iter().all(|&i| missed.get(i).map_or(true, |m| *m)), "a slow step is a miss: {missed:?}");
    assert_eq!(reaction_at(&missed, 2, 4), Some(missed.len() - 1), "it stopped at the second miss: {missed:?}");
}

// A window of 64 cycles, the most a schedule takes: misses in all of it count.
// Verifies SR-26.
#[test]
fn a_window_of_sixty_four_cycles_counts_them_all() {
    let t = TestDomain::new();
    let mut c = t.component("slow");
    let before = std::sync::Mutex::new(Vec::new());
    let schedule = every(5).deadline(2 * MS).on_miss(Miss::Stop, 2, 64);
    let report = c
        .run(schedule, (), |ctx, ()| {
            let mut before = before.lock().unwrap();
            before.push(ctx.deadline_misses());
            // Two misses, sixty cycles apart: still in one window (on a quiet machine, the
            // run ends at the 62nd cycle).
            if before.len() == 2 || before.len() == 62 {
                std::thread::sleep(6 * MS);
            }
            Ok(())
        })
        .unwrap();
    assert_eq!(report.stop, Stop::DeadlineMissed);
    let missed = missed(&before.into_inner().unwrap(), report.deadline_misses);
    assert!(missed[1] && missed.get(61).map_or(true, |m| *m), "a slow step is a miss: {missed:?}");
    assert_eq!(reaction_at(&missed, 2, 64), Some(missed.len() - 1), "the second miss in 64 cycles: {missed:?}");
}

// A real-time cycle kept from its processor by a thread of more priority says so (D-184): the
// cause of its late cycle in its status page is the wait for its processor.
#[test]
fn a_real_time_cycle_kept_from_its_processor_says_it_waited_for_it() {
    let Some(cpu) = crom_shm::rt::current_cpu() else { return };
    let t = TestDomain::new();
    let c = t.component("kept");
    let schedule = every(2).deadline(MS).cpu(cpu).realtime(crom::Realtime::IfPermitted);
    let mut cycle = crom::Cycle::for_component(&c, schedule).unwrap();
    let (go, done) = (Arc::new(AtomicBool::new(false)), Arc::new(AtomicBool::new(false)));
    // A thread of more priority on the same processor, busy 15 ms once told.
    let hog = {
        let (go, done) = (go.clone(), done.clone());
        std::thread::spawn(move || {
            let Ok(_rt) = crom_shm::rt::RealTime::enter(99, Some(cpu)) else { return false };
            while !go.load(Ordering::SeqCst) && !done.load(Ordering::SeqCst) {
                std::thread::sleep(MS);
            }
            let start = Instant::now();
            while start.elapsed() < 15 * MS {
                std::hint::spin_loop();
            }
            true
        })
    };
    let _stop = crom_shm::guard::defer(|| done.store(true, Ordering::SeqCst));
    let mut page = None;
    for n in 0..40 {
        match cycle.begin(&mut ()).unwrap() {
            crom::Begin::Step(_) => cycle.end(&mut ()),
            other => panic!("unexpected {other:?}"),
        }
        if n == 5 {
            go.store(true, Ordering::SeqCst);
        }
    }
    if cycle.report().realtime.is_some() {
        page = t.status("/kept").map(|i| i.status);
    }
    drop(cycle);
    let hogged = hog.join().unwrap();
    // Only where real time is permitted is the cycle kept from its processor at all.
    if let (true, Some(page)) = (hogged, page) {
        assert_eq!(page.late_cause, crom_shm::LATE_PREEMPTED, "{page:?}");
        assert!(page.late_cause_ns >= 5_000_000, "{page:?}");
    }
}

// A reaction is taken once: an input that stays stale after it deactivated its component
// does not deactivate it again, nor say it again.
// Verifies SR-26.
#[test]
fn a_reaction_is_taken_once_while_what_caused_it_goes_on() {
    let t = TestDomain::new();
    let mut c = t.component("planner");
    let mut scan = c.connect_in_dyn("/never", "t/msg/Text", Options::default()).unwrap();
    scan.set_max_age(Some(5 * MS));
    // Out of work after three held cycles; looked at a while later, then shut down: bounded.
    let watcher = std::thread::spawn(move || {
        let start = Instant::now();
        let mut first = None;
        while start.elapsed() < 5 * SECOND {
            if let Some(s) = t.status("/planner").filter(|s| !s.cause.is_empty()) {
                first = Some(s.cause.clone());
                break;
            }
            std::thread::sleep(2 * MS);
        }
        std::thread::sleep(200 * MS);
        let later = t.status("/planner").map(|s| s.cause).unwrap_or_default();
        t.ask("/planner", Transition::Shutdown);
        (first, later)
    });
    let schedule = every(2).on_stale(Miss::Deactivate, 3).max_cycles(100_000);
    let report = c.run(schedule, &mut scan, |_, _| Ok(())).unwrap();
    let (first, later) = watcher.join().unwrap();
    assert_eq!(report.stop, Stop::Finalized);
    let first = first.expect("deactivated, with its cause");
    assert!(first.starts_with("deactivated: stale /never: 3 cycle(s)"), "{first}");
    assert_eq!(later, first, "taken once, not again while it goes on");
}

// A stale input said, fresh again, and stale again within ten seconds: said once.
// Verifies SR-26.
#[test]
fn a_stale_input_said_is_not_said_again_within_ten_seconds() {
    let out = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "program", "--nocapture", "--test-threads", "1", "--quiet"])
        .env("CROM_TEST_PROGRAM", "stale_twice")
        .output()
        .unwrap();
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    let err = String::from_utf8_lossy(&out.stderr);
    assert_eq!(err.lines().filter(|l| l.contains("without fresh data")).count(), 1, "{err}");
}

// Verifies SR-26.
#[test]
fn misses_out_of_the_window_do_not_count() {
    // The window itself is judged without the clock (run.rs, miss_window_tests): here, that a
    // run whose slow cycles are spaced counts each of them. Whether a fast cycle of a loaded
    // machine is late too is the machine's, not what is checked (D-173).
    let t = TestDomain::new();
    let mut c = t.component("sometimes");
    let n = AtomicU32::new(0);
    let schedule = every(5).deadline(2 * MS).max_cycles(30);
    let report = c
        .run(schedule, (), |_, ()| {
            if n.fetch_add(1, Ordering::SeqCst) % 5 == 0 {
                std::thread::sleep(6 * MS);
            }
            Ok(())
        })
        .unwrap();
    assert_eq!(report.stop, Stop::MaxCycles);
    assert!(report.deadline_misses >= 5, "{report:?}");
}

// Verifies SR-26.
#[test]
fn a_cycle_deactivated_by_its_misses_says_why_and_works_again_when_activated() {
    let t = TestDomain::new();
    let slow = Arc::new(AtomicBool::new(true));
    let steps = Arc::new(AtomicU32::new(0));
    // The misses before the first step once fixed: what a deactivation after it counts.
    let fixed_at = Arc::new(std::sync::atomic::AtomicU64::new(u64::MAX));
    let (s, n, f, dir) = (slow.clone(), steps.clone(), fixed_at.clone(), t.dir.clone());
    let runner = std::thread::spawn(move || {
        let t = TestDomain { dir };
        let mut c = t.component("worker");
        let schedule = every(5).deadline(2 * MS).on_miss(Miss::Deactivate, 2, 2);
        let report = c.run(schedule, (), |ctx, ()| {
            n.fetch_add(1, Ordering::SeqCst);
            if s.load(Ordering::SeqCst) {
                std::thread::sleep(6 * MS);
            } else {
                let _ = f.compare_exchange(u64::MAX, ctx.deadline_misses(), Ordering::SeqCst, Ordering::SeqCst);
            }
            Ok(())
        });
        std::mem::forget(t);
        report
    });
    // Inactive after having worked: not the inactive of its start, between configure and
    // activate, which has no cause.
    wait_for("deactivated", || {
        t.status("/worker").is_some_and(|i| i.status.lifecycle == State::Inactive as u64 && i.status.steps > 0)
    });
    let info = t.status("/worker").unwrap();
    assert_eq!(info.cause, "deactivated: deadline: 2 of the last 2 cycles over 2ms");
    // Inactive: no step runs.
    let frozen = steps.load(Ordering::SeqCst);
    std::thread::sleep(30 * MS);
    assert_eq!(steps.load(Ordering::SeqCst), frozen);
    // Fixed, and activated from outside: it works again, and the cause is gone.
    slow.store(false, Ordering::SeqCst);
    assert_eq!(t.ask("/worker", Transition::Activate), TRANSITION_OK);
    wait_for("working again", || steps.load(Ordering::SeqCst) > frozen + 3);
    let info = t.status("/worker").unwrap();
    if !info.cause.is_empty() {
        // A loaded machine made two cycles in a row late again since: deactivated again, as
        // it must be (the cause of before was gone, and the misses of before forgotten).
        let since = info.status.deadline_misses - fixed_at.load(Ordering::SeqCst);
        assert!(since >= 2, "deactivated again with {since} misses since it was activated: {}", info.cause);
        assert_eq!(info.cause, "deactivated: deadline: 2 of the last 2 cycles over 2ms");
    }
    assert_eq!(t.ask("/worker", Transition::Shutdown), TRANSITION_OK);
    assert_eq!(runner.join().unwrap().unwrap().stop, Stop::Finalized);
}

// Verifies SR-26.
#[test]
fn a_fault_runs_the_error_processing_of_ros_2_recovered_or_not() {
    for recovers in [true, false] {
        let t = TestDomain::new();
        let seen = Arc::new(std::sync::Mutex::new(Vec::new()));
        let n = Arc::new(AtomicU32::new(0));
        // A step after a missed deadline: the fault came too late. On a loaded machine the
        // first miss may come before the slow step: the fault follows it, whichever it is.
        let after_miss = Arc::new(AtomicBool::new(false));
        let (seen2, n2, after2, dir) = (seen.clone(), n.clone(), after_miss.clone(), t.dir.clone());
        let runner = std::thread::spawn(move || {
            let t = TestDomain { dir };
            let mut c = t.component("faulty");
            let schedule = every(5).deadline(2 * MS).on_miss(Miss::Fault, 1, 1);
            c.on_transition(move |tr| {
                seen2.lock().unwrap().push(tr);
                if tr == Transition::Error && !recovers {
                    return Err(crom::refuse("cannot recover"));
                }
                Ok(())
            });
            let report = c.run(schedule, (), |ctx, ()| {
                after2.fetch_or(ctx.deadline_misses() > 0, Ordering::SeqCst);
                if n2.fetch_add(1, Ordering::SeqCst) == 2 {
                    std::thread::sleep(6 * MS);
                }
                Ok(())
            });
            std::mem::forget(t);
            (report, c)
        });
        if recovers {
            // Recovered: unconfigured, saying why, and no step runs until it is set up again.
            // It starts unconfigured too: the cause says it is the fault that put it there.
            wait_for("unconfigured", || {
                t.status("/faulty")
                    .is_some_and(|i| i.status.lifecycle == State::Unconfigured as u64 && !i.cause.is_empty())
            });
            let info = t.status("/faulty").unwrap();
            assert!(info.cause.contains("deadline: 1 of the last 1 cycles over 2ms"), "{}", info.cause);
            let steps = n.load(Ordering::SeqCst);
            std::thread::sleep(30 * MS);
            assert_eq!(n.load(Ordering::SeqCst), steps, "no step after the fault");
            assert!(steps <= 3 && !after_miss.load(Ordering::SeqCst), "at the first miss: {steps} steps");
            assert_eq!(t.ask("/faulty", Transition::Shutdown), TRANSITION_OK);
            assert_eq!(runner.join().unwrap().0.unwrap().stop, Stop::Finalized);
        } else {
            // Not recovered: finalized, the run ends, and it is not used again: made anew.
            let (report, mut c) = runner.join().unwrap();
            assert_eq!(report.unwrap().stop, Stop::Finalized);
            let steps = n.load(Ordering::SeqCst);
            assert!(steps <= 3 && !after_miss.load(Ordering::SeqCst), "at the first miss: {steps} steps");
            match c.run(every(5), (), |_, ()| Ok(())) {
                Err(Error::Cycle { reason, .. }) => assert!(reason.contains("make the component anew"), "{reason}"),
                other => panic!("{other:?}"),
            }
        }
        let seen = seen.lock().unwrap().clone();
        assert!(seen.contains(&Transition::Error), "{seen:?}");
    }
}

// Verifies SR-26.
#[test]
fn a_transition_asked_from_outside_whose_code_panics_is_answered_as_failed() {
    // Whoever asked is told it failed; the component goes through its error processing, and
    // its run ends with the failure.
    let t = TestDomain::new();
    let dir = t.dir.clone();
    let runner = std::thread::spawn(move || {
        let t = TestDomain { dir };
        let mut c = t.component("arm");
        c.start_in(State::Inactive);
        c.on_transition(|tr| {
            assert_ne!(tr, Transition::Activate, "the arm is stuck");
            Ok(())
        });
        let report = c.run(every(5), (), |_, ()| Ok(()));
        let state = c.state();
        std::mem::forget(t);
        (report, state)
    });
    wait_for("inactive", || t.status("/arm").is_some_and(|i| i.status.lifecycle == State::Inactive as u64));
    assert_eq!(t.ask("/arm", Transition::Activate), crom::TRANSITION_ERROR);
    let (report, state) = runner.join().unwrap();
    match report {
        Err(Error::Cycle { reason, .. }) => {
            assert!(reason.contains("its code for activate failed: it panicked"), "{reason}")
        }
        other => panic!("{other:?}"),
    }
    assert_eq!(state, State::Unconfigured);
}

// Verifies SR-26.
#[test]
fn an_input_that_keeps_being_stale_reacts_with_its_name() {
    let t = TestDomain::new();
    let mut writer = t.component("sensor");
    let mut out = writer.connect_out_dyn("/scan", "t/msg/Text", Options::default()).unwrap();
    out.set(&crom::Value::Struct(vec![crom::Value::String("old".into())])).unwrap();
    std::thread::sleep(20 * MS);
    let mut c = t.component("planner");
    let mut scan = c.connect_in_dyn("/scan", "t/msg/Text", Options::default()).unwrap();
    scan.set_max_age(Some(5 * MS));
    let ran = AtomicBool::new(false);
    let report = c
        .run(every(5).on_stale(Miss::Stop, 3), &mut scan, |_, _| {
            ran.store(true, Ordering::SeqCst);
            Ok(())
        })
        .unwrap();
    assert_eq!(report.stop, Stop::Stale);
    assert_eq!(report.held, 3);
    assert!(!ran.load(Ordering::SeqCst));
}

// The warning of a cycle that misses its deadline with nothing declared: in a process of
// its own, to read what it says.
#[test]
fn program() {
    match std::env::var("CROM_TEST_PROGRAM").as_deref() {
        Ok("slow") => slow_program(),
        Ok("stale") => stale_program(),
        Ok("late_together") => late_together_program(),
        Ok("missing") => missing_program(),
        Ok("daemon") => daemon_program(),
        Ok("stale_twice") => stale_twice_program(),
        _ => {}
    }
}

fn stale_program() {
    let t = TestDomain::new();
    let mut writer = t.component("sensor");
    let mut out = writer.connect_out_dyn("/scan", "t/msg/Text", Options::default()).unwrap();
    out.set(&crom::Value::Struct(vec![crom::Value::String("old".into())])).unwrap();
    std::thread::sleep(20 * MS);
    let mut c = t.component("planner");
    let mut scan = c.connect_in_dyn("/scan", "t/msg/Text", Options::default()).unwrap();
    scan.set_max_age(Some(5 * MS));
    let report = c.run(every(2).on_stale(Miss::Warn, 3).max_cycles(30), &mut scan, |_, _| Ok(())).unwrap();
    assert_eq!(report.stop, Stop::MaxCycles, "a warning only: it goes on");
    assert_eq!(report.held, 30);
}

// A daemon that beats, falls silent for two and a half seconds and beats again, under a cycle that
// only warns.
fn daemon_program() {
    let t = TestDomain::new();
    let mut c = t.component("watcher");
    let watch = Arc::new(crom_shm::lifeline::Watch::create(&t.dir).unwrap());
    let beats = watch.clone();
    let beater = std::thread::spawn(move || {
        let started = Instant::now();
        while started.elapsed() < 5 * SECOND {
            let silent = (300 * MS..2800 * MS).contains(&started.elapsed());
            if !silent {
                beats.beat();
            }
            std::thread::sleep(50 * MS);
        }
    });
    let schedule = every(10).on_daemon_lost(Miss::Warn, 500 * MS).max_cycles(420);
    let report = c.run(schedule, (), |_, ()| Ok(())).unwrap();
    assert_eq!(report.stop, Stop::MaxCycles, "a warning only: it goes on");
    beater.join().unwrap();
}

// A stale input, fresh again for a while, then stale again, within ten seconds.
fn stale_twice_program() {
    let t = TestDomain::new();
    let mut writer = t.component("sensor");
    let mut out = writer.connect_out_dyn("/scan", "t/msg/Text", Options::default()).unwrap();
    let text = |s: &str| crom::Value::Struct(vec![crom::Value::String(s.into())]);
    out.set(&text("old")).unwrap();
    std::thread::sleep(20 * MS);
    let mut c = t.component("planner");
    let mut scan = c.connect_in_dyn("/scan", "t/msg/Text", Options::default()).unwrap();
    scan.set_max_age(Some(5 * MS));
    let fresh = std::thread::spawn(move || {
        // Fresh from 60 ms to 120 ms after the start, stale before and after.
        std::thread::sleep(60 * MS);
        let start = Instant::now();
        while start.elapsed() < 60 * MS {
            out.set(&text("new")).unwrap();
            std::thread::sleep(MS);
        }
    });
    let report = c.run(every(2).on_stale(Miss::Warn, 3).max_cycles(100), &mut scan, |_, _| Ok(())).unwrap();
    assert_eq!(report.stop, Stop::MaxCycles);
    assert!(report.held < 100, "it was fresh for a while: {}", report.held);
    fresh.join().unwrap();
}

fn missing_program() {
    let t = TestDomain::new();
    let mut c = t.component("planner");
    let mut scan = c.connect_in_dyn("/never", "t/msg/Text", Options::default()).unwrap();
    scan.set_max_age(Some(5 * MS));
    let report = c.run(every(2).on_stale(Miss::Warn, 3).max_cycles(10), &mut scan, |_, _| Ok(())).unwrap();
    assert_eq!((report.stop, report.held), (Stop::MaxCycles, 10));
}

fn slow_program() {
    let t = TestDomain::new();
    let mut c = t.component("slow");
    let n = AtomicU32::new(0);
    let report = c
        .run(every(5).max_cycles(40), (), |_, ()| {
            if n.fetch_add(1, Ordering::SeqCst) % 4 == 0 {
                std::thread::sleep(8 * MS);
            }
            Ok(())
        })
        .unwrap();
    assert_eq!(report.stop, Stop::MaxCycles, "nothing declared: it goes on");
}

// A sequence and a loop of a run, each late as a whole though its stages declare nothing.
fn late_together_program() {
    let t = TestDomain::new();
    let (a, b) = (t.component("first"), t.component("second"));
    let slow = |_: &crom::Ctx<'_>, _: &mut ()| {
        std::thread::sleep(8 * MS);
        Ok(())
    };
    let mut sequence = crom::Sequence::new();
    sequence.add(&a, (), slow).unwrap();
    sequence.add(&b, (), slow).unwrap();
    sequence.run(every(5).max_cycles(3)).unwrap();
    let mut c = t.component("third");
    c.follow(&a).unwrap();
    let mut rt = crom::Chain::new("rt", every(5).max_cycles(3));
    rt.add(&c, (), slow).unwrap();
    crom::run(&[&a], vec![], vec![rt]).unwrap();
}

// Verifies SR-26.
#[test]
fn a_chain_and_a_sequence_that_are_late_say_who_they_are() {
    let out = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "program", "--nocapture", "--test-threads", "1", "--quiet"])
        .env("CROM_TEST_PROGRAM", "late_together")
        .output()
        .unwrap();
    let err = String::from_utf8_lossy(&out.stderr);
    assert!(out.status.success(), "{err}");
    for who in ["[/first:chain.sequence]: ", "[/first:chain.rt]: "] {
        assert!(err.lines().any(|l| l.contains(who) && l.contains("over their deadline")), "{who} in {err}");
    }
    assert!(!err.contains("[]"), "{err}");
}

// Verifies SR-33.
#[test]
fn a_daemon_that_goes_is_said_once_and_so_is_its_return() {
    let out = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "program", "--nocapture", "--test-threads", "1", "--quiet"])
        .env("CROM_TEST_PROGRAM", "daemon")
        .output()
        .unwrap();
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    let err = String::from_utf8_lossy(&out.stderr);
    let gone: Vec<&str> = err.lines().filter(|l| l.contains("the daemon of the domain is gone for")).collect();
    let back: Vec<&str> = err.lines().filter(|l| l.contains("the daemon of the domain is back")).collect();
    assert_eq!((gone.len(), back.len()), (1, 1), "{err}");
    assert!(gone[0].starts_with("[WARN] [") && gone[0].contains("[/watcher]"), "{}", gone[0]);
    let (at_gone, at_back) = (err.find(gone[0]).unwrap(), err.find(back[0]).unwrap());
    assert!(at_gone < at_back, "gone, then back: {err}");
}

// Verifies SR-26.
#[test]
fn with_nothing_declared_a_missed_deadline_is_only_said_and_not_too_often() {
    let out = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "program", "--nocapture", "--test-threads", "1", "--quiet"])
        .env("CROM_TEST_PROGRAM", "slow")
        .output()
        .unwrap();
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    let err = String::from_utf8_lossy(&out.stderr);
    let warnings: Vec<&str> = err.lines().filter(|l| l.contains("over their deadline")).collect();
    assert_eq!(warnings.len(), 1, "once, then at most every 10 s: {err}");
    assert!(warnings[0].starts_with("[WARN] ["), "{}", warnings[0]);
    assert!(warnings[0].contains("[/slow]: 1 cycle(s) over their deadline of 5ms (the worst took "), "{}", warnings[0]);
}

// Verifies SR-26.
#[test]
fn a_stale_input_with_a_warning_declared_is_said_once_with_its_name() {
    let out = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "program", "--nocapture", "--test-threads", "1", "--quiet"])
        .env("CROM_TEST_PROGRAM", "stale")
        .output()
        .unwrap();
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    let err = String::from_utf8_lossy(&out.stderr);
    let warnings: Vec<&str> = err.lines().filter(|l| l.contains("without fresh data")).collect();
    assert_eq!(warnings.len(), 1, "once for the whole run: {err}");
    assert!(warnings[0].starts_with("[WARN] ["), "{}", warnings[0]);
    assert!(warnings[0].contains("[/planner]: stale /scan: 3 cycle(s) in a row without fresh data"), "{}", warnings[0]);
}

// Verifies SR-25.
#[test]
fn an_input_that_never_had_data_is_named_too() {
    let out = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "program", "--nocapture", "--test-threads", "1", "--quiet"])
        .env("CROM_TEST_PROGRAM", "missing")
        .output()
        .unwrap();
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    let err = String::from_utf8_lossy(&out.stderr);
    assert!(err.contains("[/planner]: stale /never: 3 cycle(s) in a row without fresh data"), "{err}");
}
