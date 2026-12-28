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

//! Triggers of a component between its activities and chains, each in its own thread
//! (D-161): raised in the step of one, they wake the others that run on them at once.

use crom::{Chain, Component, Domain, Error, Schedule, Sequence, Stop};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-shared-triggers-test-{}-{}",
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
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

// In real time where the machine permits it: a wake-up, a gap and one run per raise are
// promised only to real-time cycles (16.18, the rule of time); `realtime` says which.
fn every(ms: u64) -> Schedule {
    Schedule::every(Duration::from_millis(ms)).handle_signals(false).realtime(crom::Realtime::IfPermitted)
}

fn on_triggers() -> Schedule {
    Schedule::on_triggers().handle_signals(false).realtime(crom::Realtime::IfPermitted)
}

fn realtime() -> bool {
    std::thread::spawn(|| crom_shm::rt::RealTime::enter(1, None).is_ok()).join().unwrap()
}

// An activity that raises `trigger` in its steps `raise_at`, says when, and ends the run
// after its last step.
fn raiser<'a>(
    planner: &Component<MemorySource>,
    trigger: &crom::Trigger,
    raise_at: &'static [u64],
    raised: &Arc<Mutex<Vec<Instant>>>,
) -> crom::Activity<'a> {
    let mut plan = planner.activity("plan", every(20)).unwrap();
    plan.raises(trigger).unwrap();
    let (trigger, raised) = (trigger.clone(), raised.clone());
    let last = *raise_at.last().unwrap();
    let steps = AtomicU64::new(0);
    plan.step((), move |ctx, _| {
        let n = steps.fetch_add(1, Ordering::SeqCst) + 1;
        if raise_at.contains(&n) {
            raised.lock().unwrap().push(Instant::now());
            trigger.raise()?;
        }
        // Long enough after the last raise for a run held back by at_most to be taken.
        if n >= last + 15 {
            ctx.stop();
        }
        Ok(())
    })
    .unwrap();
    plan
}

#[test]
fn an_activity_runs_as_soon_as_another_one_raises_its_trigger() {
    let t = TestDomain::new();
    let planner = t.component("planner");
    let path_ready = planner.trigger("path_ready").unwrap();
    let raised = Arc::new(Mutex::new(Vec::new()));
    let plan = raiser(&planner, &path_ready, &[3, 6, 9], &raised);
    // Its clock is a second: what runs it in between is the trigger.
    let follow_runs = Arc::new(Mutex::new(Vec::new()));
    let mut follow = planner.activity("follow", every(1000)).unwrap();
    follow.on(&path_ready).unwrap();
    let r = follow_runs.clone();
    follow
        .step((), move |_, _| {
            r.lock().unwrap().push(Instant::now());
            Ok(())
        })
        .unwrap();
    let reports = crom::run(&[&planner], vec![plan, follow], vec![]).map(|r| r.activities).unwrap();
    let (raised, runs) = (raised.lock().unwrap().clone(), follow_runs.lock().unwrap().clone());
    assert_eq!(raised.len(), 3, "{reports:?}");
    for at in &raised {
        let woke = runs.iter().find(|run| *run >= at).map(|run| *run - *at);
        assert!(
            woke.is_some_and(|w| !realtime() || w < Duration::from_millis(20)),
            "woke {woke:?} after the raise ({runs:?})"
        );
    }
    assert_eq!(reports[0].stop, Stop::Step);
}

#[test]
fn an_activity_on_triggers_only_runs_once_for_each_raise_and_never_by_a_clock() {
    let t = TestDomain::new();
    let planner = t.component("planner");
    let path_ready = planner.trigger("path_ready").unwrap();
    let raised = Arc::new(Mutex::new(Vec::new()));
    let plan = raiser(&planner, &path_ready, &[2, 4, 6, 8], &raised);
    let runs = Arc::new(AtomicU64::new(0));
    let mut follow = planner.activity("follow", on_triggers()).unwrap();
    follow.on(&path_ready).unwrap();
    let r = runs.clone();
    follow
        .step((), move |_, _| {
            r.fetch_add(1, Ordering::SeqCst);
            Ok(())
        })
        .unwrap();
    let reports = crom::run(&[&planner], vec![plan, follow], vec![]).map(|r| r.activities).unwrap();
    // Once for each raise, in real time; elsewhere raises before the listener ran are one.
    let (runs, rt) = (runs.load(Ordering::SeqCst), realtime());
    assert!(if rt { runs == 4 } else { (1..=4).contains(&runs) }, "{runs} runs");
    // A run woken by a trigger is late only if its step overruns, counted from when it woke.
    assert!(!rt || reports[1].deadline_misses == 0, "{reports:?}");
}

#[test]
fn a_step_of_a_chain_raises_a_trigger_an_activity_runs_on() {
    let t = TestDomain::new();
    let planner = t.component("planner");
    let mut sensors = t.component("sensors");
    sensors.follow(&planner).unwrap();
    let scan_done = planner.trigger("scan_done").unwrap();
    let mut rt = Chain::new("rt", every(10));
    let (trigger, steps) = (scan_done.clone(), Arc::new(AtomicU64::new(0)));
    let s = steps.clone();
    rt.add(&sensors, (), move |_, _| {
        if s.fetch_add(1, Ordering::SeqCst) % 5 == 4 {
            trigger.raise()?;
        }
        Ok(())
    })
    .unwrap()
    .raises(&scan_done);
    let runs = Arc::new(AtomicU64::new(0));
    let mut react = planner.activity("react", on_triggers()).unwrap();
    react.on(&scan_done).unwrap();
    let r = runs.clone();
    react
        .step((), move |ctx, _| {
            if r.fetch_add(1, Ordering::SeqCst) + 1 >= 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    let reports = crom::run(&[&planner, &sensors], vec![react], vec![rt]).unwrap();
    assert_eq!(runs.load(Ordering::SeqCst), 3, "{reports:?}");
    assert!(steps.load(Ordering::SeqCst) >= 15);
}

#[test]
fn at_most_bounds_the_runs_for_a_trigger_and_loses_no_raise() {
    let t = TestDomain::new();
    let planner = t.component("planner");
    let burst = planner.trigger("burst").unwrap();
    // Raised in five steps in a row, 20 ms apart; at most 10 runs per second for it.
    let raised = Arc::new(Mutex::new(Vec::new()));
    let plan = raiser(&planner, &burst, &[1, 2, 3, 4, 5], &raised);
    let runs = Arc::new(Mutex::new(Vec::new()));
    let mut follow = planner.activity("follow", on_triggers().at_most(10.0)).unwrap();
    follow.on(&burst).unwrap();
    let r = runs.clone();
    // The instant each run was due (its time less how late it began): at_most spaces those; a
    // run that began late on a loaded machine comes closer to the next (16.18).
    follow
        .step((), move |ctx, _| {
            r.lock().unwrap().push(ctx.now().nanoseconds() - ctx.late().as_nanos() as i64);
            Ok(())
        })
        .unwrap();
    crom::run(&[&planner], vec![plan, follow], vec![]).map(|r| r.activities).unwrap();
    let runs = runs.lock().unwrap().clone();
    assert!(!runs.is_empty(), "{runs:?}");
    // In real time each run starts when it may: the gaps of their starts are what at_most says.
    if realtime() {
        assert!(runs.len() >= 2, "{runs:?}");
        for pair in runs.windows(2) {
            assert!(pair[1] - pair[0] >= 95_000_000, "closer than at_most: {runs:?}");
        }
    }
}

#[test]
fn what_cannot_work_with_triggers_between_threads_is_refused_before_anything_runs() {
    let t = TestDomain::new();
    let planner = t.component("planner");
    assert!(planner.trigger("bad name").is_err());
    assert!(planner.trigger("").is_err());
    let lonely = planner.trigger("lonely").unwrap();
    // Run on, raised by nobody.
    let mut follow = planner.activity("follow", every(10)).unwrap();
    follow.on(&lonely).unwrap();
    follow.step((), |_, _| Ok(())).unwrap();
    let mut idle = planner.activity("idle", every(10)).unwrap();
    idle.step((), |ctx, _| {
        ctx.stop();
        Ok(())
    })
    .unwrap();
    let err = crom::run(&[&planner], vec![follow, idle], vec![]).map(|r| r.activities).unwrap_err();
    assert!(
        matches!(err, Error::Cycle { ref name, ref reason } if name == "lonely" && reason.contains("raises")),
        "{err}"
    );
    // Raised, run on by nobody.
    let unheard = planner.trigger("unheard").unwrap();
    let mut shout = planner.activity("shout", every(10)).unwrap();
    shout.raises(&unheard).unwrap();
    shout.step((), |_, _| Ok(())).unwrap();
    let err = crom::run(&[&planner], vec![shout], vec![]).map(|r| r.activities).unwrap_err();
    assert!(matches!(err, Error::Cycle { ref name, .. } if name == "unheard"), "{err}");
    // A trigger of a sequence is not for an activity; triggers are said before the step.
    let mut sequence = Sequence::new();
    let of_sequence = sequence.trigger("of_sequence");
    let mut late = planner.activity("late", every(10)).unwrap();
    assert!(late.on(&of_sequence).is_err());
    late.step((), |_, _| Ok(())).unwrap();
    assert!(late.on(&lonely).is_err());
    // Raised outside the step of an activity that declared it: an error, and nothing raised.
    assert!(lonely.raise().is_err());
}

#[test]
fn two_steps_of_a_chain_listen_to_the_same_trigger_of_their_component() {
    let t = TestDomain::new();
    let planner = t.component("planner");
    let ready = planner.trigger("ready").unwrap();
    let raised = Arc::new(Mutex::new(Vec::new()));
    let plan = raiser(&planner, &ready, &[2, 4, 6], &raised);
    // Two steps, an hour apart by their clock: what runs them is the trigger, heard once.
    let (a, b) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)));
    let mut pair = Chain::new("pair", every(10));
    for (cycle, count) in [("first", a.clone()), ("second", b.clone())] {
        pair.add(&planner, (), move |_, _| {
            count.fetch_add(1, Ordering::SeqCst);
            Ok(())
        })
        .unwrap()
        .cycle(cycle)
        .every(Duration::from_secs(3600))
        .on(&ready);
    }
    let reports = crom::run(&[&planner], vec![plan], vec![pair]).unwrap();
    // Once by the clock at the start, and once for each raise.
    let (a, b) = (a.load(Ordering::SeqCst), b.load(Ordering::SeqCst));
    let heard = if realtime() { (3..=4).contains(&a) } else { (1..=4).contains(&a) };
    assert!(heard && a == b, "{a} and {b}: {reports:?}");
}

#[test]
fn a_chain_is_not_woken_by_data_or_requests_of_its_own_schedule() {
    let t = TestDomain::new();
    let c = t.component("c");
    let mut chain = Chain::new("odd", every(10).on_new_data());
    chain.add(&c, (), |_, _| Ok(())).unwrap();
    let err = chain.run_alone().unwrap_err();
    assert!(err.to_string().contains("on the steps of a chain"), "{err}");
    // Nor by requests.
    let mut chain = Chain::new("odd", every(10).on_request());
    chain.add(&c, (), |_, _| Ok(())).unwrap();
    let err = chain.run_alone().unwrap_err();
    assert!(err.to_string().contains("on the steps of a chain"), "{err}");
}

// D-174: two components that each run in one way, one woken by a trigger the other raises.
#[test]
fn a_declared_schedule_runs_on_a_trigger_raised_by_another_component() {
    let t = TestDomain::new();
    let (planner, follower) = (t.component("planner"), t.component("follower"));
    let path_ready = planner.trigger("path_ready").unwrap();
    let mut plan = planner.schedule(every(10)).unwrap();
    plan.raises(&path_ready).unwrap();
    let (trigger, steps) = (path_ready.clone(), AtomicU64::new(0));
    plan.step((), move |ctx, _| {
        let n = steps.fetch_add(1, Ordering::SeqCst) + 1;
        if n % 2 == 0 && n <= 8 {
            trigger.raise()?;
        }
        if n >= 20 {
            ctx.stop();
        }
        Ok(())
    })
    .unwrap();
    let runs = Arc::new(AtomicU64::new(0));
    let mut follow = follower.schedule(on_triggers()).unwrap();
    follow.on(&path_ready).unwrap();
    let r = runs.clone();
    follow
        .step((), move |_, _| {
            r.fetch_add(1, Ordering::SeqCst);
            Ok(())
        })
        .unwrap();
    let reports = crom::run(&[&planner, &follower], vec![plan, follow], vec![]).map(|r| r.activities).unwrap();
    let runs = runs.load(Ordering::SeqCst);
    assert!(if realtime() { runs == 4 } else { (1..=4).contains(&runs) }, "{runs}: {reports:?}");
    assert_eq!(reports[0].stop, Stop::Step);
}
