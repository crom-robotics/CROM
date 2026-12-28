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

//! A program that configures itself again without ending its run (D-147): work done with no
//! step of the group in progress, and rates that are asked each time the group is active.

use crom::{Chain, Component, Domain, Error, Schedule, Sequence, State, Stop, Transition};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering::SeqCst};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

type Node = Component<MemorySource>;

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!("/dev/shm/crom-quiet-test-{}-{}", std::process::id(), N.fetch_add(1, SeqCst)));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(7, &self.dir).unwrap()
    }

    fn component(&self, name: &str) -> Node {
        Component::builder(name).domain(self.domain()).interfaces(MemorySource::new()).build().unwrap()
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

// A rate under test, changed from anywhere.
#[derive(Clone)]
struct Rate(Arc<Mutex<f64>>, Arc<AtomicU64>);

impl Rate {
    fn new(hz: f64) -> Self {
        Rate(Arc::new(Mutex::new(hz)), Arc::default())
    }
    fn set(&self, hz: f64) {
        *self.0.lock().unwrap() = hz;
    }
    fn asked(&self) -> u64 {
        self.1.load(SeqCst)
    }
    fn function(&self) -> impl FnMut() -> f64 + Send + 'static {
        let rate = self.clone();
        move || {
            rate.1.fetch_add(1, SeqCst);
            *rate.0.lock().unwrap()
        }
    }
}

// Down and up again, by hand, as a program that configures itself does.
fn around(c: &Node, meanwhile: impl FnOnce()) -> Result<(), Error> {
    assert!(c.transition(Transition::Deactivate)?);
    assert!(c.transition(Transition::Cleanup)?);
    meanwhile();
    assert!(c.transition(Transition::Configure)?);
    assert!(c.transition(Transition::Activate)?);
    Ok(())
}

fn reason(e: Error) -> String {
    e.to_string()
}

#[test]
fn work_runs_with_no_step_in_progress_in_any_chain() {
    let t = TestDomain::new();
    let system = Arc::new(t.component("system"));
    let mut other = t.component("other");
    other.follow(&system).unwrap();
    let (inside, overlaps, done) =
        (Arc::new(AtomicU32::new(0)), Arc::new(AtomicU32::new(0)), Arc::new(AtomicU32::new(0)));
    let mut loops = Vec::new();
    for (name, node) in [("one", &*system), ("two", &other)] {
        let inside = inside.clone();
        let mut each = Chain::new(name, every(1));
        each.add(node, (), move |_, ()| {
            inside.fetch_add(1, SeqCst);
            std::thread::sleep(Duration::from_micros(300));
            inside.fetch_sub(1, SeqCst);
            Ok(())
        })
        .unwrap()
        .cycle(name);
        loops.push(each);
    }
    let mut asking = Chain::new("asking", every(5));
    {
        let (inside, overlaps, done, from) = (inside.clone(), overlaps.clone(), done.clone(), system.clone());
        asking
            .add(&system, (), move |ctx, ()| {
                if ctx.number() > 20 {
                    ctx.stop();
                } else {
                    let (inside, overlaps, done) = (inside.clone(), overlaps.clone(), done.clone());
                    from.when_quiet(move || {
                        for _ in 0..10 {
                            overlaps.fetch_add(inside.load(SeqCst), SeqCst);
                            std::thread::sleep(Duration::from_micros(200));
                        }
                        done.fetch_add(1, SeqCst);
                        Ok(())
                    });
                }
                Ok(())
            })
            .unwrap()
            .cycle("asking");
    }
    loops.push(asking);
    let reports = crom::run(&[&*system], vec![], loops).unwrap();
    assert_eq!(overlaps.load(SeqCst), 0, "a step ran during the work");
    assert!(done.load(SeqCst) >= 5, "{}", done.load(SeqCst));
    assert!(reports.chains[0].whole.steps > 5);
}

#[test]
fn a_group_goes_down_and_up_inside_a_run_with_its_new_rates() {
    let t = TestDomain::new();
    let system = Arc::new(t.component("system"));
    let mut planner = t.component("planner");
    let hooks = Arc::new(Mutex::new(Vec::new()));
    {
        let hooks = hooks.clone();
        planner
            .follow_with(&*system, move |t| {
                hooks.lock().unwrap().push(t);
                Ok(())
            })
            .unwrap();
    }
    let rate = Rate::new(20.0);
    let ran: Arc<Mutex<Vec<Instant>>> = Arc::default();
    let changed: Arc<Mutex<Option<Instant>>> = Arc::default();
    let mut rt = Chain::new("rt", every(2).realtime(crom::Realtime::IfPermitted));
    {
        let (from, rate, changed) = (system.clone(), rate.clone(), changed.clone());
        rt.add(&system, (), move |ctx, ()| {
            if ctx.number() == 200 {
                let (c, rate, changed) = (from.clone(), rate.clone(), changed.clone());
                from.when_quiet(move || {
                    around(&c, || rate.set(100.0))?;
                    *changed.lock().unwrap() = Some(Instant::now());
                    Ok(())
                });
            }
            if ctx.number() == 400 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap()
        .cycle("rt");
    }
    {
        let ran = ran.clone();
        rt.add(&planner, (), move |_, ()| {
            ran.lock().unwrap().push(Instant::now());
            Ok(())
        })
        .unwrap()
        .hz_from(rate.function());
    }
    crom::run(&[&*system], vec![], vec![rt]).unwrap();
    use Transition::{Activate, Cleanup, Configure, Deactivate};
    let hooks = hooks.lock().unwrap();
    let at = hooks.iter().position(|t| *t == Deactivate).expect("it never went down");
    assert_eq!(hooks[at..at + 4], [Deactivate, Cleanup, Configure, Activate]);
    let (ran, changed) = (ran.lock().unwrap(), changed.lock().unwrap().expect("the work was not done"));
    let before = ran.iter().filter(|at| **at < changed).count();
    let after = ran.len() - before;
    // 400 ms at 20 Hz, and 400 ms at 100 Hz, in real time; elsewhere it ran on both sides.
    let rt = realtime();
    assert!(if rt { (6..=10).contains(&before) } else { before > 0 }, "{before} before");
    assert!(if rt { (30..=42).contains(&after) } else { after > 0 }, "{after} after");
    // Asked once for each time the group was active, and never in between.
    assert_eq!(rate.asked(), 2);
}

#[test]
fn a_rate_is_not_asked_until_the_component_is_active() {
    let t = TestDomain::new();
    let c = t.component("c");
    let (configured, early) = (Arc::new(AtomicBool::new(false)), Arc::new(AtomicU32::new(0)));
    let mut sequence = Sequence::new();
    let (made, seen) = (configured.clone(), early.clone());
    sequence
        .add_managed(&c, (), move |event, ()| {
            match event {
                crom::Event::Transition(Transition::Configure) => {
                    std::thread::sleep(Duration::from_millis(20));
                    made.store(true, SeqCst);
                }
                crom::Event::Step(ctx) if ctx.number() == 5 => ctx.stop(),
                _ => {}
            }
            Ok(())
        })
        .unwrap()
        .hz_from(move || {
            seen.fetch_add(u32::from(!configured.load(SeqCst)), SeqCst);
            500.0
        });
    let report = sequence.run(every(1)).unwrap();
    assert_eq!((early.load(SeqCst), report.stages[0].1.steps), (0, 5));
}

#[test]
fn a_rate_that_cannot_be_ends_the_run_and_says_why() {
    for (hz, why) in [
        (0.0, "0 is not a rate for a stage"),
        (-1.0, "-1 is not a rate for a stage"),
        (f64::NAN, "NaN is not a rate for a stage"),
        (f64::INFINITY, "inf is not a rate for a stage"),
        (1000.0, "a stage cannot run more often than its sequence"),
    ] {
        let t = TestDomain::new();
        let (c, steps) = (t.component("c"), Arc::new(AtomicU32::new(0)));
        let mut sequence = Sequence::new();
        let counted = steps.clone();
        sequence
            .add(&c, (), move |_, ()| {
                counted.fetch_add(1, SeqCst);
                Ok(())
            })
            .unwrap()
            .hz_from(move || hz);
        let said = reason(sequence.run(every(2).max_cycles(50)).unwrap_err());
        assert!(said.contains(why), "{hz}: {said}");
        assert_eq!(steps.load(SeqCst), 0, "{hz}: it ran at a rate that cannot be");
    }
}

#[test]
fn a_rate_equal_to_the_one_of_its_sequence_runs_in_every_cycle() {
    let t = TestDomain::new();
    let c = t.component("c");
    let mut sequence = Sequence::new();
    sequence.add(&c, (), |_, ()| Ok(())).unwrap().hz_from(|| 500.0);
    let report = sequence.run(Schedule::hz(500.0).handle_signals(false).max_cycles(20)).unwrap();
    assert_eq!(report.stages[0].1.steps, 20);
}

// "a" raises in every cycle of 2 ms; "b" listens, with a clock of its own that never comes.
fn listened(own: f64, most: f64, cycles: u64) -> Result<u64, Error> {
    let t = TestDomain::new();
    let (a, b) = (t.component("a"), t.component("b"));
    let mut sequence = Sequence::new();
    let news = sequence.trigger("news");
    let raiser = news.clone();
    sequence.add(&a, (), move |_, ()| raiser.raise()).unwrap().raises(&news);
    sequence.add(&b, (), |_, ()| Ok(())).unwrap().hz_from(move || own).on(&news).at_most_from(move || most);
    Ok(sequence.run(every(2).max_cycles(cycles).realtime(crom::Realtime::IfPermitted))?.stages[1].1.steps)
}

#[test]
fn the_most_often_is_asked_too() {
    // 100 cycles of 2 ms, at most every 20 ms: 10, not 100.
    let steps = listened(0.01, 50.0, 100).unwrap();
    // 200 ms of a real-time sequence; elsewhere a skipped period stretches it.
    assert!(if realtime() { (9..=11).contains(&steps) } else { steps >= 1 }, "{steps}");
    let less = reason(listened(50.0, 10.0, 10).unwrap_err());
    assert!(less.contains("at_most is less often than its own rate"), "{less}");
    let more = reason(listened(50.0, 1000.0, 10).unwrap_err());
    assert!(more.contains("at_most is more often than its sequence"), "{more}");
    let none = reason(listened(50.0, 0.0, 10).unwrap_err());
    assert!(none.contains("0 is not a rate for at_most"), "{none}");
}

#[test]
fn the_most_often_needs_a_trigger_also_when_it_is_asked() {
    let t = TestDomain::new();
    let c = t.component("c");
    let mut sequence = Sequence::new();
    sequence.add(&c, (), |_, ()| Ok(())).unwrap().at_most_from(|| 10.0);
    let said = reason(sequence.run(every(2).max_cycles(5)).unwrap_err());
    assert!(said.contains("at_most without a trigger"), "{said}");
}

#[test]
fn one_of_its_two_rates_may_be_asked_and_the_other_given() {
    // 100 cycles of 2 ms, at most every 20 ms: 10, not 100, whichever of the two is asked.
    for asks_own in [true, false] {
        let run = |most: f64| {
            let t = TestDomain::new();
            let (a, b) = (t.component("a"), t.component("b"));
            let mut sequence = Sequence::new();
            let news = sequence.trigger("news");
            let raiser = news.clone();
            sequence.add(&a, (), move |_, ()| raiser.raise()).unwrap().raises(&news);
            let setup = sequence.add(&b, (), |_, ()| Ok(())).unwrap();
            if asks_own {
                setup.hz_from(|| 0.01).on(&news).at_most(most);
            } else {
                setup.hz(0.01).on(&news).at_most_from(move || most);
            }
            Ok::<u64, Error>(
                sequence.run(every(2).max_cycles(100).realtime(crom::Realtime::IfPermitted))?.stages[1].1.steps,
            )
        };
        let steps = run(50.0).unwrap();
        assert!(if realtime() { (9..=11).contains(&steps) } else { steps >= 1 }, "{asks_own}: {steps}");
        let more = reason(run(1000.0).unwrap_err());
        assert!(more.contains("at_most is more often than its sequence"), "{asks_own}: {more}");
    }
}

#[test]
fn the_last_rate_given_is_the_one_it_has() {
    let t = TestDomain::new();
    let (a, b) = (t.component("a"), t.component("b"));
    let rate = Rate::new(1.0);
    let mut sequence = Sequence::new();
    sequence.add(&a, (), |_, ()| Ok(())).unwrap().hz_from(rate.function()).hz(500.0);
    sequence.add(&b, (), |_, ()| Ok(())).unwrap().hz(1.0).hz_from(|| 500.0);
    let report = sequence.run(Schedule::hz(500.0).handle_signals(false).max_cycles(20)).unwrap();
    assert_eq!((report.stages[0].1.steps, report.stages[1].1.steps, rate.asked()), (20, 20, 0));
}

#[test]
fn what_is_asked_from_outside_during_the_work_waits_and_is_made() {
    let t = TestDomain::new();
    let (c, working) = (Arc::new(t.component("c")), Arc::new(AtomicBool::new(false)));
    let mut rt = Chain::new("rt", every(2));
    let (from, flag) = (c.clone(), working.clone());
    rt.add(&c, (), move |ctx, ()| {
        if ctx.number() == 5 {
            let (c, flag) = (from.clone(), flag.clone());
            from.when_quiet(move || {
                flag.store(true, SeqCst);
                around(&c, || std::thread::sleep(Duration::from_millis(150)))
            });
        }
        Ok(())
    })
    .unwrap()
    .cycle("rt");
    let domain = t.domain();
    let flag = working.clone();
    let asker = std::thread::spawn(move || {
        while !flag.load(SeqCst) {
            std::thread::sleep(Duration::from_millis(1));
        }
        std::thread::sleep(Duration::from_millis(20));
        crom::manage::transition(&domain, "/c", Transition::Shutdown, Duration::from_secs(5))
    });
    crom::run(&[&*c], vec![], vec![rt]).unwrap();
    assert!(asker.join().unwrap().is_ok(), "the shutdown was lost");
    assert_eq!(c.state(), State::Finalized);
}

#[test]
fn work_that_fails_or_panics_ends_the_run() {
    let run = |work: fn() -> Result<(), Error>| {
        let t = TestDomain::new();
        let c = Arc::new(t.component("c"));
        let mut rt = Chain::new("rt", every(2).max_cycles(2000));
        let from = c.clone();
        rt.add(&c, (), move |ctx, ()| {
            if ctx.number() == 3 {
                from.when_quiet(work);
            }
            Ok(())
        })
        .unwrap()
        .cycle("rt");
        crom::run(&[&*c], vec![], vec![rt]).map(|_| ()).map_err(reason)
    };
    let failed = run(|| Err(crom::refuse("the device is gone"))).unwrap_err();
    assert!(failed.contains("its work between cycles failed") && failed.contains("the device is gone"), "{failed}");
    let panicked = run(|| panic!("boom")).unwrap_err();
    assert!(panicked.contains("it panicked: boom"), "{panicked}");
}

#[test]
fn work_can_shut_the_component_down() {
    let t = TestDomain::new();
    let c = Arc::new(t.component("c"));
    let after = Arc::new(AtomicBool::new(false));
    let mut rt = Chain::new("rt", every(2));
    let (from, later) = (c.clone(), after.clone());
    rt.add(&c, (), move |ctx, ()| {
        if ctx.number() == 3 {
            let (c, later) = (from.clone(), later.clone());
            from.when_quiet(move || c.transition(Transition::Shutdown).map(|made| assert!(made)));
            from.when_quiet(move || {
                later.store(true, SeqCst);
                Ok(())
            });
        }
        Ok(())
    })
    .unwrap()
    .cycle("rt");
    let reports = crom::run(&[&*c], vec![], vec![rt]).unwrap();
    // The loop ends with the one that drives the run.
    assert_eq!((c.state(), reports.chains[0].whole.stop), (State::Finalized, Stop::Together));
    assert!(!after.load(SeqCst), "work was done after the component was finalized");
}

#[test]
fn work_left_before_a_shutdown_from_outside_is_not_done_over_it() {
    let t = TestDomain::new();
    let c = Arc::new(t.component("c"));
    let (asked, after) = (Arc::new(AtomicBool::new(false)), Arc::new(AtomicBool::new(false)));
    let mut rt = Chain::new("rt", every(2));
    rt.add(&c, (), |_, ()| Ok(())).unwrap().cycle("rt");
    let (from, flag, done) = (c.clone(), asked.clone(), after.clone());
    // The code of the shutdown leaves work: whatever it was for, the component is over.
    {
        c.on_transition(move |t| {
            if t == Transition::Shutdown {
                let done = done.clone();
                from.when_quiet(move || {
                    done.store(true, SeqCst);
                    Ok(())
                });
            }
            flag.store(true, SeqCst);
            Ok(())
        });
        crom::run(
            &[&*c],
            vec![],
            vec![{
                let domain = t.domain();
                std::thread::spawn(move || {
                    std::thread::sleep(Duration::from_millis(50));
                    crom::manage::transition(&domain, "/c", Transition::Shutdown, Duration::from_secs(5)).unwrap();
                });
                rt
            }],
        )
    }
    .unwrap();
    assert!(asked.load(SeqCst) && !after.load(SeqCst), "work was done over a component that was shut down");
    assert_eq!(c.state(), State::Finalized);
}

#[test]
fn work_is_done_in_its_order_and_may_leave_more() {
    let t = TestDomain::new();
    let mut c = t.component("c");
    let order = Arc::new(Mutex::new(Vec::new()));
    let note = |n: u32| {
        let order = order.clone();
        move || {
            order.lock().unwrap().push(n);
            Ok(())
        }
    };
    // Asked before the run: done when it starts, by a component with no loops at all.
    c.when_quiet(note(1));
    c.when_quiet(note(2));
    let report = c.run(every(1).max_cycles(5), (), |_, ()| Ok(())).unwrap();
    assert_eq!((report.steps, order.lock().unwrap().clone()), (5, vec![1, 2]));

    // Work that leaves more work: also done, after what was waiting.
    let c = Arc::new(c);
    let (from, first, third) = (c.clone(), note(3), note(5));
    c.when_quiet(move || {
        from.when_quiet(third);
        first()
    });
    c.when_quiet(note(4));
    let mut rt = Chain::new("rt", every(2).max_cycles(20));
    rt.add(&c, (), |_, ()| Ok(())).unwrap().cycle("rt");
    crom::run(&[&*c], vec![], vec![rt]).unwrap();
    assert_eq!(*order.lock().unwrap(), [1, 2, 3, 4, 5]);
}

#[test]
fn work_nobody_did_is_dropped_with_the_run_and_transitions_stay_refused_outside_it() {
    let t = TestDomain::new();
    let c = Arc::new(t.component("c"));
    let held = Arc::new(());
    let mut rt = Chain::new("rt", every(2));
    let (from, kept, refused) = (c.clone(), held.clone(), Arc::new(Mutex::new(None)));
    let said = refused.clone();
    rt.add(&c, (), move |ctx, ()| {
        *said.lock().unwrap() = from.transition(Transition::Deactivate).err().map(reason);
        // Left in the last step, behind work that ends the run.
        let kept = kept.clone();
        from.when_quiet(|| Err(crom::refuse("over")));
        from.when_quiet(move || {
            let _kept = kept;
            panic!("done after the run failed")
        });
        ctx.stop();
        Ok(())
    })
    .unwrap()
    .cycle("rt");
    let _ = crom::run(&[&*c], vec![], vec![rt]);
    assert!(refused.lock().unwrap().as_ref().is_some_and(|r| r.contains("a run drives its group")), "{refused:?}");
    assert_eq!(Arc::strong_count(&held), 1, "work that nobody did is still kept");
    // And it is not done in a later run.
    let mut rt = Chain::new("rt", every(2).max_cycles(10));
    rt.add(&c, (), |_, ()| Ok(())).unwrap().cycle("rt");
    crom::run(&[&*c], vec![], vec![rt]).unwrap();
}

#[test]
fn a_step_sees_what_its_chain_counts_so_far() {
    let t = TestDomain::new();
    let (a, b) = (t.component("a"), t.component("b"));
    let seen = Arc::new(Mutex::new(Vec::new()));
    let mut sequence = Sequence::new();
    let notes = seen.clone();
    sequence
        .add(&a, (), move |ctx, ()| {
            notes.lock().unwrap().push((ctx.deadline_misses(), ctx.skipped()));
            Ok(())
        })
        .unwrap();
    // Another stage takes three periods in cycles 3 and 6.
    sequence
        .add(&b, (), |ctx, ()| {
            if ctx.number() == 3 || ctx.number() == 6 {
                std::thread::sleep(Duration::from_millis(65));
            }
            Ok(())
        })
        .unwrap();
    let report = sequence.run(every(20).max_cycles(9).realtime(crom::Realtime::IfPermitted)).unwrap();
    let seen = seen.lock().unwrap();
    // What a step sees grows, and is what the run counts.
    assert!(seen.windows(2).all(|w| w[0].0 <= w[1].0 && w[0].1 <= w[1].1), "{seen:?}");
    assert_eq!(*seen.last().unwrap(), (report.whole.deadline_misses, report.whole.skipped));
    // The slow cycle 3 is late and skips two periods after it.
    assert!(seen[3].0 >= 1 && seen[3].1 >= 2, "{seen:?}");
    // In real time, nothing else is late.
    if realtime() {
        assert_eq!(seen[..3], [(0, 0); 3], "nothing late yet: {seen:?}");
        assert!(seen[3].0 == 1, "{seen:?}");
        assert_eq!(report.whole.deadline_misses, 2);
    }
}

const LONG: Duration = Duration::from_secs(20);

// Whether this machine lets a thread run real time: rates and lateness are promised only then
// (16.18, the rule of time).
fn realtime() -> bool {
    std::thread::spawn(|| crom_shm::rt::RealTime::enter(1, None).is_ok()).join().unwrap()
}

fn wait_for(what: &str, mut done: impl FnMut() -> bool) {
    let deadline = Instant::now() + LONG;
    while !done() {
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(1));
    }
}

// Shuts the components down if the test fails while they run, so the run ends.
struct Ends<'a>(&'a Domain, &'a [&'a str]);

impl Drop for Ends<'_> {
    fn drop(&mut self) {
        if std::thread::panicking() {
            for node in self.1 {
                let _ = crom::manage::transition(self.0, node, Transition::Shutdown, Duration::from_secs(5));
            }
        }
    }
}

fn refused_as_activity(found: Result<u64, Error>) -> bool {
    matches!(found, Err(Error::Activity { .. }))
}

// Work in quiet is code of the transitions of the component that asked for it (D-180): from
// when_quiet and in_quiet it uses the guarded states its activities use, active and inactive
// inside one run; another thread, and a state only another component uses, are refused it.
// in_quiet from a step of its own group is Error::Activity, from another's WouldBlock; in the
// code of its transitions it runs at once, in that of another group driven by the same thread
// it is WouldBlock at once; before and after the run it runs at once.
#[test]
fn work_in_quiet_uses_the_guarded_states_of_its_component_active_and_inactive() {
    let t = TestDomain::new();
    let robot = Arc::new(t.component("robot"));
    let other = Arc::new(t.component("other"));
    let mut a = robot.activity("a", every(1)).unwrap();
    let mut b = other.activity("b", every(2)).unwrap();
    let plan = crom::Guarded::new("plan", 0u64, &[a.owner()]).unwrap();
    let theirs = crom::Guarded::new("theirs", 0u64, &[b.owner()]).unwrap();
    let (steps, stop) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicBool::new(false)));
    let from_steps = Arc::new(Mutex::new(Vec::new()));
    {
        let (plan, steps, stop, robot, seen) =
            (plan.clone(), steps.clone(), stop.clone(), robot.clone(), from_steps.clone());
        a.step((), move |ctx, _| {
            plan.with(|v| *v += 1)?;
            if steps.fetch_add(1, SeqCst) == 0 {
                seen.lock().unwrap().push(("own", robot.in_quiet(|| Ok(()), LONG).map_err(reason)));
            }
            if stop.load(SeqCst) {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    }
    {
        let (theirs, stop, robot, seen, once) =
            (theirs.clone(), stop.clone(), robot.clone(), from_steps.clone(), Arc::new(AtomicBool::new(true)));
        b.step((), move |ctx, _| {
            theirs.with(|v| *v += 1)?;
            if once.swap(false, SeqCst) {
                seen.lock().unwrap().push(("other", robot.in_quiet(|| Ok(()), LONG).map_err(reason)));
            }
            if stop.load(SeqCst) {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    }
    // In its own code for a transition the group is held: at once, in that thread, with the
    // states its cycles use.
    let in_hook = Arc::new(Mutex::new(Vec::new()));
    {
        let (from, seen, plan) = (robot.clone(), in_hook.clone(), plan.clone());
        robot.on_transition(move |_| {
            let hook = std::thread::current().id();
            let plan = plan.clone();
            let found = from.in_quiet(move || Ok((std::thread::current().id() == hook, plan.with(|v| *v)?)), LONG);
            seen.lock().unwrap().push(found.map_err(reason));
            Ok(())
        });
    }
    // In the code of another group, driven by the same thread: it could never start, so it
    // is refused at once, not after its timeout.
    let in_other = Arc::new(Mutex::new(Vec::new()));
    {
        let (from, seen) = (robot.clone(), in_other.clone());
        other.on_transition(move |_| {
            let asked = Instant::now();
            let found = from.in_quiet(|| Ok(()), LONG);
            seen.lock().unwrap().push((matches!(found, Err(Error::WouldBlock { .. })), asked.elapsed()));
            Ok(())
        });
    }
    // Before the run, at once in this thread.
    let here = std::thread::current().id();
    assert!(robot.in_quiet(move || Ok(std::thread::current().id() == here), LONG).unwrap());
    let quiet = |state: &crom::Guarded<u64>| {
        let state = state.clone();
        robot.in_quiet(move || state.with(|v| *v), LONG)
    };
    let left = |state: &crom::Guarded<u64>| {
        let (state, (tx, rx)) = (state.clone(), std::sync::mpsc::channel());
        robot.when_quiet(move || {
            tx.send(state.with(|v| *v)).unwrap();
            Ok(())
        });
        rx.recv_timeout(LONG).unwrap()
    };
    let domain = t.domain();
    let ask = |transition| crom::manage::transition(&domain, "/robot", transition, LONG).unwrap();
    std::thread::scope(|s| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, SeqCst));
        let run = s.spawn(|| crom::run(&[&*robot, &*other], vec![a, b], vec![]).map(|r| r.activities));
        // A failed assertion ends the run too, whatever state it is in.
        let _ends = Ends(&domain, &["/robot", "/other"]);
        wait_for("the steps", || steps.load(SeqCst) > 5);
        for (state, next) in [(State::Active, Transition::Deactivate), (State::Inactive, Transition::Cleanup)] {
            assert_eq!(robot.state(), state);
            assert!(quiet(&plan).unwrap() > 0, "{state:?}");
            assert!(left(&plan).unwrap() > 0, "{state:?}");
            // A state only another component's activity uses, and any other thread: refused.
            assert!(refused_as_activity(quiet(&theirs)), "{state:?}");
            assert!(refused_as_activity(left(&theirs)), "{state:?}");
            assert!(refused_as_activity(plan.with(|v| *v)), "{state:?}");
            ask(next);
        }
        ask(Transition::Configure);
        // An error of the work is the caller's; the run goes on.
        let failed = robot.in_quiet(|| Err::<(), _>(crom::refuse("not now")), LONG).unwrap_err();
        assert!(matches!(failed, Error::Refused(ref why) if why == "not now"), "{failed:?}");
        ask(Transition::Activate);
        let now = steps.load(SeqCst);
        wait_for("steps after activating", || steps.load(SeqCst) > now);
        stop.store(true, SeqCst);
        run.join().unwrap().unwrap();
    });
    // After the run, at once again, and the state is anybody's.
    assert!(robot.in_quiet(move || Ok(std::thread::current().id() == here), LONG).unwrap());
    assert!(quiet(&plan).unwrap() > 0);
    let seen = from_steps.lock().unwrap();
    assert_eq!(seen.len(), 2, "{seen:?}");
    for (who, found) in seen.iter() {
        let why = found.as_ref().unwrap_err();
        match *who {
            "own" => assert!(why.contains("would wait for itself"), "{why}"),
            _ => assert!(why.contains("in_quiet waits"), "{why}"),
        }
    }
    let in_hook = in_hook.lock().unwrap();
    // Configure and activate, and the four asked from outside.
    assert!(in_hook.len() >= 6 && in_hook.iter().all(|r| matches!(r, Ok((true, _)))), "in the hook: {in_hook:?}");
    let in_other = in_other.lock().unwrap();
    assert!(
        in_other.len() >= 2 && in_other.iter().all(|(refused, took)| *refused && *took < Duration::from_secs(1)),
        "in another group's code: {in_other:?}"
    );
}

// D-182: reads through in_quiet withhold the cycles due meanwhile: counted as withheld, never
// as held, since no contract broke.
#[test]
fn reads_in_quiet_withhold_cycles_and_leave_held_at_zero() {
    let t = TestDomain::new();
    let robot = t.component("robot");
    // Two activities: whichever does not drive the life cycle has cycles due during the work.
    let (mut a, mut b) = (robot.activity("a", every(1)).unwrap(), robot.activity("b", every(1)).unwrap());
    let state = crom::Guarded::new("state", 0u64, &[a.owner(), b.owner()]).unwrap();
    let (steps, stop) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicBool::new(false)));
    {
        let (state, steps, stop) = (state.clone(), steps.clone(), stop.clone());
        a.step((), move |ctx, _| {
            state.with(|v| *v += 1)?;
            steps.fetch_add(1, SeqCst);
            if stop.load(SeqCst) {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    }
    {
        let (state, stop) = (state.clone(), stop.clone());
        b.step((), move |ctx, _| {
            state.with(|v| *v += 1)?;
            if stop.load(SeqCst) {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    }
    let domain = t.domain();
    let reports = std::thread::scope(|s| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, SeqCst));
        let run = s.spawn(|| crom::run(&[&robot], vec![a, b], vec![]).map(|r| r.activities));
        let _ends = Ends(&domain, &["/robot"]);
        wait_for("the steps", || steps.load(SeqCst) > 5);
        for _ in 0..3 {
            let state = state.clone();
            // Long enough for several cycles of the activity to be due meanwhile.
            let read = robot.in_quiet(
                move || {
                    std::thread::sleep(Duration::from_millis(5));
                    state.with(|v| *v)
                },
                LONG,
            );
            assert!(read.unwrap() > 0);
        }
        stop.store(true, SeqCst);
        run.join().unwrap().unwrap()
    });
    assert!(reports.iter().map(|r| r.withheld).sum::<u64>() > 0, "{reports:?}");
    assert!(reports.iter().all(|r| r.held == 0), "{reports:?}");
}

// Work left with when_quiet that the end of the run leaves undone is said once (D-180).
#[test]
fn plain_work_left_at_the_end_of_a_run_is_said_once() {
    let t = TestDomain::new();
    std::fs::create_dir_all(&t.dir).unwrap();
    std::fs::write(Domain::file_in(&t.dir, Domain::blackbox_settings), "ring\t262144\n").unwrap();
    let c = Arc::new(t.component("c"));
    let mut rt = Chain::new("rt", every(2));
    let from = c.clone();
    rt.add(&c, (), move |ctx, ()| {
        // The first ends the run; the two behind it are left.
        if ctx.number() == 1 {
            from.when_quiet(|| Err(crom::refuse("over")));
            from.when_quiet(|| Ok(()));
            from.when_quiet(|| Ok(()));
        }
        Ok(())
    })
    .unwrap()
    .cycle("rt");
    let _ = crom::run(&[&*c], vec![], vec![rt]);
    let ring = crom_shm::blackbox::BoxRing::open(&t.dir, 0).unwrap();
    let (mut said, mut pos) = (Vec::new(), 0);
    while let crom_shm::boxring::Read::Good(record, next) = ring.read(pos) {
        let e = crom::blackbox::Entry::of(&record);
        if e.text.contains("asked with when_quiet not done") {
            said.push(e);
        }
        pos = next;
    }
    assert_eq!(said.len(), 1, "{said:?}");
    assert!(said[0].text.contains("2 work(s)") && said[0].level == crom::Level::Warn, "{:?}", said[0]);
}

// Its code, as the component has it: what it saw, in order.
fn recorded(c: &Node) -> Arc<Mutex<Vec<Transition>>> {
    let seen = Arc::new(Mutex::new(Vec::new()));
    let into = seen.clone();
    c.on_transition(move |t| {
        into.lock().unwrap().push(t);
        Ok(())
    });
    seen
}

// A transition made by hand inside a run runs the component's own code: a brake in its
// deactivate is never skipped because a run drives it.
#[test]
fn transitions_made_by_hand_inside_a_run_run_the_code_of_the_component() {
    use Transition::{Activate, Deactivate};
    let t = TestDomain::new();
    let c = Arc::new(t.component("c"));
    let seen = recorded(&c);
    let mut rt = Chain::new("rt", every(2));
    let (from, made) = (c.clone(), Arc::new(Mutex::new(Vec::new())));
    let said = made.clone();
    rt.add(&c, (), move |ctx, ()| {
        if ctx.number() == 3 {
            let (c, said) = (from.clone(), said.clone());
            from.when_quiet(move || {
                said.lock().unwrap().push((c.transition(Deactivate)?, c.state()));
                said.lock().unwrap().push((c.transition(Activate)?, c.state()));
                Ok(())
            });
        }
        if ctx.number() == 10 {
            ctx.stop();
        }
        Ok(())
    })
    .unwrap()
    .cycle("rt");
    crom::run(&[&*c], vec![], vec![rt]).unwrap();
    assert_eq!(*made.lock().unwrap(), [(true, State::Inactive), (true, State::Active)]);
    {
        let seen = seen.lock().unwrap();
        let at = seen.iter().position(|t| *t == Deactivate).expect("its deactivate never ran");
        assert_eq!(seen[at..at + 2], [Deactivate, Activate], "{seen:?}");
    }
    // After the run it is still its code.
    assert!(c.transition(Deactivate).unwrap());
    assert_eq!(seen.lock().unwrap().last(), Some(&Deactivate));
}

// Also in the run of one component in this thread; and a refusal going up is its code's.
#[test]
fn a_component_that_runs_alone_runs_its_code_for_transitions_made_in_quiet() {
    use Transition::{Activate, Deactivate};
    let t = TestDomain::new();
    let mut c = t.component("c");
    let seen = Arc::new(Mutex::new(Vec::new()));
    let into = seen.clone();
    c.on_transition(move |t| {
        let mut seen = into.lock().unwrap();
        seen.push(t);
        // The first activate by hand is refused: still cooling down.
        if t == Activate && seen.iter().filter(|s| **s == Activate).count() == 2 {
            return Err(crom::refuse("still cooling down"));
        }
        Ok(())
    });
    let by_hand = c.transitions().unwrap();
    let made = Arc::new(Mutex::new(Vec::new()));
    let said = made.clone();
    c.when_quiet(move || {
        let mut said = said.lock().unwrap();
        said.push(by_hand.make_own(Deactivate)?);
        said.push(by_hand.make_own(Activate)?);
        said.push(by_hand.make_own(Activate)?);
        Ok(())
    });
    let report = c.run(every(1).max_cycles(5), (), |_, ()| Ok(())).unwrap();
    assert_eq!(report.steps, 5);
    assert_eq!(*made.lock().unwrap(), [true, false, true], "the refusal of its code was not its answer");
    let seen = seen.lock().unwrap();
    assert!(seen.ends_with(&[Deactivate, Activate, Activate]), "{seen:?}");
}

// Code given during a run is the code of the next transition, and code may give the
// component other code from inside (it is not held while it runs).
#[test]
fn code_given_during_a_run_is_the_one_its_next_transition_runs() {
    use Transition::{Activate, Deactivate};
    let t = TestDomain::new();
    let c = Arc::new(t.component("c"));
    let first = recorded(&c);
    let second = Arc::new(Mutex::new(Vec::new()));
    let mut rt = Chain::new("rt", every(2));
    let (from, into) = (c.clone(), second.clone());
    rt.add(&c, (), move |ctx, ()| {
        if ctx.number() == 3 {
            let (c, into) = (from.clone(), into.clone());
            from.when_quiet(move || {
                c.transition(Deactivate)?;
                let (inner, into) = (c.clone(), into.clone());
                // Its activate gives the component the code of the transitions after it.
                c.on_transition(move |t| {
                    let into = into.clone();
                    inner.on_transition(move |t| {
                        into.lock().unwrap().push(t);
                        Ok(())
                    });
                    assert_eq!(t, Activate);
                    Ok(())
                });
                c.transition(Activate)?;
                c.transition(Deactivate)?;
                c.transition(Activate)?;
                Ok(())
            });
        }
        if ctx.number() == 10 {
            ctx.stop();
        }
        Ok(())
    })
    .unwrap()
    .cycle("rt");
    crom::run(&[&*c], vec![], vec![rt]).unwrap();
    assert!(first.lock().unwrap().ends_with(&[Deactivate]), "{:?}", first.lock().unwrap());
    assert_eq!(*second.lock().unwrap(), [Deactivate, Activate]);
}
