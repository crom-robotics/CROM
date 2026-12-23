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

use crom::{Component, Domain, Error, Loop, Schedule, Sequence, State, Stop, Transition};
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
fn work_runs_with_no_step_in_progress_in_any_loop() {
    let t = TestDomain::new();
    let system = Arc::new(t.component("system"));
    let mut other = t.component("other");
    other.follow(&system).unwrap();
    let (inside, overlaps, done) =
        (Arc::new(AtomicU32::new(0)), Arc::new(AtomicU32::new(0)), Arc::new(AtomicU32::new(0)));
    let mut loops = Vec::new();
    for (name, node) in [("one", &*system), ("two", &other)] {
        let inside = inside.clone();
        let mut each = Loop::new(name, every(1));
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
    let mut asking = Loop::new("asking", every(5));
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
    let reports = crom::run_all(&*system, State::Active, |_| Ok(()), vec![], loops).unwrap();
    assert_eq!(overlaps.load(SeqCst), 0, "a step ran during the work");
    assert!(done.load(SeqCst) >= 5, "{}", done.load(SeqCst));
    assert!(reports.loops[0].whole.steps > 5);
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
    let mut rt = Loop::new("rt", every(2));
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
    crom::run_all(&*system, State::Active, |_| Ok(()), vec![], vec![rt]).unwrap();
    use Transition::{Activate, Cleanup, Configure, Deactivate};
    let hooks = hooks.lock().unwrap();
    let at = hooks.iter().position(|t| *t == Deactivate).expect("it never went down");
    assert_eq!(hooks[at..at + 4], [Deactivate, Cleanup, Configure, Activate]);
    let (ran, changed) = (ran.lock().unwrap(), changed.lock().unwrap().expect("the work was not done"));
    let before = ran.iter().filter(|at| **at < changed).count();
    let after = ran.len() - before;
    // 400 ms at 20 Hz, and 400 ms at 100 Hz.
    assert!((6..=10).contains(&before), "{before} before");
    assert!((30..=42).contains(&after), "{after} after");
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
    Ok(sequence.run(every(2).max_cycles(cycles))?.stages[1].1.steps)
}

#[test]
fn the_most_often_is_asked_too() {
    // 100 cycles of 2 ms, at most every 20 ms: 10, not 100.
    let steps = listened(0.01, 50.0, 100).unwrap();
    assert!((9..=11).contains(&steps), "{steps}");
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
            Ok::<u64, Error>(sequence.run(every(2).max_cycles(100))?.stages[1].1.steps)
        };
        let steps = run(50.0).unwrap();
        assert!((9..=11).contains(&steps), "{asks_own}: {steps}");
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
    let mut rt = Loop::new("rt", every(2));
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
    crom::run_all(&*c, State::Active, |_| Ok(()), vec![], vec![rt]).unwrap();
    assert!(asker.join().unwrap().is_ok(), "the shutdown was lost");
    assert_eq!(c.state(), State::Finalized);
}

#[test]
fn work_that_fails_or_panics_ends_the_run() {
    let run = |work: fn() -> Result<(), Error>| {
        let t = TestDomain::new();
        let c = Arc::new(t.component("c"));
        let mut rt = Loop::new("rt", every(2).max_cycles(2000));
        let from = c.clone();
        rt.add(&c, (), move |ctx, ()| {
            if ctx.number() == 3 {
                from.when_quiet(work);
            }
            Ok(())
        })
        .unwrap()
        .cycle("rt");
        crom::run_all(&*c, State::Active, |_| Ok(()), vec![], vec![rt]).map(|_| ()).map_err(reason)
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
    let mut rt = Loop::new("rt", every(2));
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
    let reports = crom::run_all(&*c, State::Active, |_| Ok(()), vec![], vec![rt]).unwrap();
    // The loop ends with the one that drives the run.
    assert_eq!((c.state(), reports.loops[0].whole.stop), (State::Finalized, Stop::Together));
    assert!(!after.load(SeqCst), "work was done after the component was finalized");
}

#[test]
fn work_left_before_a_shutdown_from_outside_is_not_done_over_it() {
    let t = TestDomain::new();
    let c = Arc::new(t.component("c"));
    let (asked, after) = (Arc::new(AtomicBool::new(false)), Arc::new(AtomicBool::new(false)));
    let mut rt = Loop::new("rt", every(2));
    rt.add(&c, (), |_, ()| Ok(())).unwrap().cycle("rt");
    let (from, flag, done) = (c.clone(), asked.clone(), after.clone());
    // The code of the shutdown leaves work: whatever it was for, the component is over.
    crom::run_all(
        &*c,
        State::Active,
        move |t| {
            if t == Transition::Shutdown {
                let done = done.clone();
                from.when_quiet(move || {
                    done.store(true, SeqCst);
                    Ok(())
                });
            }
            flag.store(true, SeqCst);
            Ok(())
        },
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
    let mut rt = Loop::new("rt", every(2).max_cycles(20));
    rt.add(&c, (), |_, ()| Ok(())).unwrap().cycle("rt");
    crom::run_all(&*c, State::Active, |_| Ok(()), vec![], vec![rt]).unwrap();
    assert_eq!(*order.lock().unwrap(), [1, 2, 3, 4, 5]);
}

#[test]
fn work_nobody_did_is_dropped_with_the_run_and_transitions_stay_refused_outside_it() {
    let t = TestDomain::new();
    let c = Arc::new(t.component("c"));
    let held = Arc::new(());
    let mut rt = Loop::new("rt", every(2));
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
    let _ = crom::run_all(&*c, State::Active, |_| Ok(()), vec![], vec![rt]);
    assert!(refused.lock().unwrap().as_ref().is_some_and(|r| r.contains("cycles of its group exist")), "{refused:?}");
    assert_eq!(Arc::strong_count(&held), 1, "work that nobody did is still kept");
    // And it is not done in a later run.
    let mut rt = Loop::new("rt", every(2).max_cycles(10));
    rt.add(&c, (), |_, ()| Ok(())).unwrap().cycle("rt");
    crom::run_all(&*c, State::Active, |_| Ok(()), vec![], vec![rt]).unwrap();
}

#[test]
fn a_step_sees_what_its_loop_counts_so_far() {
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
    let report = sequence.run(every(20).max_cycles(9)).unwrap();
    let seen = seen.lock().unwrap();
    assert_eq!(seen[..3], [(0, 0); 3], "nothing late yet: {seen:?}");
    assert!(seen[3].0 == 1 && seen[3].1 >= 2, "{seen:?}");
    assert!(seen.windows(2).all(|w| w[0].0 <= w[1].0 && w[0].1 <= w[1].1), "{seen:?}");
    assert_eq!(*seen.last().unwrap(), (report.whole.deadline_misses, report.whole.skipped));
    assert_eq!(report.whole.deadline_misses, 2);
}
