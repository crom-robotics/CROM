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

//! Large state shared by activities behind a lock with priority inheritance (D-98).

use crom::{Component, Domain, Error, Guarded, Schedule};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Duration;

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-guarded-test-{}-{}",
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

fn every(ms: u64) -> Schedule {
    Schedule::every(Duration::from_millis(ms)).handle_signals(false)
}

// Runs for `d` of processor time of this thread: a hold outside real time is measured so.
fn busy(d: Duration) {
    let start = crom_shm::rt::thread_cpu_now();
    while crom_shm::rt::thread_cpu_now().saturating_sub(start) < d {
        std::hint::spin_loop();
    }
}

#[test]
fn the_state_is_reached_inside_with_only_and_clones_are_the_same_state() {
    let g = Guarded::new("costmap", vec![0u8; 1000], &[]).unwrap();
    assert_eq!(g.name(), "costmap");
    // What `with` returns, and what it changed, stays.
    assert_eq!(
        g.with(|cells| {
            cells[3] = 7;
            cells.len()
        })
        .unwrap(),
        1000
    );
    let other = g.clone();
    assert_eq!(other.with(|cells| cells[3]).unwrap(), 7);
    let stats = g.stats();
    assert_eq!((stats.uses, stats.waits), (2, 0));
    // A name that is not one: refused when made.
    assert!(matches!(Guarded::new("cost map", 0, &[]), Err(Error::Argument(_))));
    assert!(matches!(Guarded::new("", 0, &[]), Err(Error::Argument(_))));
}

#[test]
fn with_inside_with_is_refused_and_nothing_runs() {
    let (a, b) = (Guarded::new("a", 1, &[]).unwrap(), Guarded::new("b", 2, &[]).unwrap());
    let ran = AtomicU64::new(0);
    let inner = a
        .with(|_| {
            // The same one, or another: never nested.
            let same = a.with(|_| ran.fetch_add(1, Ordering::SeqCst));
            let other = b.with(|_| ran.fetch_add(1, Ordering::SeqCst));
            (same, other)
        })
        .unwrap();
    for refused in [inner.0.map(|_| ()), inner.1.map(|_| ())] {
        match refused {
            Err(Error::Activity { what, .. }) => assert!(what.contains("never nested"), "{what}"),
            other => panic!("{other:?}"),
        }
    }
    assert_eq!(ran.load(Ordering::SeqCst), 0, "nothing ran inside");
    // Out of it, both work again.
    assert_eq!((a.with(|v| *v).unwrap(), b.with(|v| *v).unwrap()), (1, 2));
}

// A panic inside with gives the lock back and poisons the state (D-168): the next access is
// refused, never handed the half-written state as if whole, until its owner recovers it.
#[test]
fn a_panic_inside_with_poisons_it_until_recovered() {
    let g = Guarded::new("state", 5u32, &[]).unwrap();
    assert!(!g.poisoned());
    let in_thread = g.clone();
    let died = std::thread::spawn(move || {
        in_thread
            .with(|v| {
                *v = 6;
                panic!("a defect inside with");
            })
            .unwrap();
    })
    .join();
    assert!(died.is_err());
    assert!(g.poisoned());
    // Given back (no wait), but poisoned: another thread is refused, and nothing runs.
    let ran = AtomicU64::new(0);
    match g.with(|_| ran.fetch_add(1, Ordering::SeqCst)) {
        Err(Error::Poisoned { name }) => assert_eq!(name, "state"),
        other => panic!("{other:?}"),
    }
    assert_eq!(ran.load(Ordering::SeqCst), 0);
    let elsewhere = std::thread::spawn({
        let g = g.clone();
        move || g.with(|v| *v).map_err(|e| e.to_string())
    });
    assert!(elsewhere.join().unwrap().unwrap_err().contains("recover()"));
    // Its owner sees what the panic left, and makes it whole.
    let seen = g
        .recover(|v| {
            let seen = *v;
            *v = 0;
            seen
        })
        .unwrap();
    assert_eq!(seen, 6);
    assert!(!g.poisoned());
    assert_eq!(g.with(|v| *v + 1).unwrap(), 1);
    // A panic inside recover poisons it again.
    let again = g.clone();
    assert!(std::thread::spawn(move || again.recover(|_| panic!("no way back"))).join().is_err());
    assert!(matches!(g.with(|v| *v), Err(Error::Poisoned { .. })));
    // Recover inside with is refused: never nested.
    let other = Guarded::new("other", 1u32, &[]).unwrap();
    let nested = other.with(|_| g.recover(|_| ())).unwrap();
    assert!(matches!(nested, Err(Error::Activity { .. })));
    g.recover(|v| *v = 2).unwrap();
    assert_eq!(g.with(|v| *v).unwrap(), 2);
}

#[test]
fn the_activities_declared_share_it_and_the_others_may_not_while_they_run() {
    let t = TestDomain::new();
    let c = t.component("base");
    let mut map = c.activity("map", every(2)).unwrap();
    let mut control = c.activity("control", every(1)).unwrap();
    let mut other = c.activity("other", every(1)).unwrap();
    let grid = Guarded::new("grid", vec![0u64; 4096], &[map.owner(), control.owner()]).unwrap();
    // Before they run, anybody prepares it.
    grid.with(|cells| cells.fill(1)).unwrap();
    let (torn, refused) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)));
    {
        let grid = grid.clone();
        map.step((), move |ctx, _| {
            // Paints every cell with the number of the cycle: never seen half painted.
            grid.with(|cells| cells.iter_mut().for_each(|c| *c = ctx.number()))?;
            if ctx.number() >= 50 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    }
    {
        let (grid, torn) = (grid.clone(), torn.clone());
        control
            .step((), move |_, _| {
                let whole = grid.with(|cells| cells.iter().all(|c| *c == cells[0]))?;
                if !whole {
                    torn.fetch_add(1, Ordering::SeqCst);
                }
                Ok(())
            })
            .unwrap();
    }
    {
        let (grid, refused) = (grid.clone(), refused.clone());
        // It runs until map ends the run (when one ends, all do).
        other
            .step((), move |_, _| {
                match grid.with(|_| ()) {
                    Err(Error::Activity { what, .. }) if what.contains("map, control") => {
                        refused.fetch_add(1, Ordering::SeqCst);
                    }
                    other => panic!("an activity not declared used it: {other:?}"),
                }
                Ok(())
            })
            .unwrap();
    }
    crom::run(&[&c], vec![map, control, other], vec![]).map(|r| r.activities).unwrap();
    assert_eq!(torn.load(Ordering::SeqCst), 0, "a reader saw a state half written");
    assert!(refused.load(Ordering::SeqCst) >= 3);
    // After the run, anybody reads what is left: the last cycle of map painted it.
    assert_eq!(grid.with(|cells| cells[0]).unwrap(), 50);
    let stats = grid.stats();
    assert!(stats.uses > 50, "{stats:?}");
    assert!(stats.max_hold > Duration::ZERO, "{stats:?}");
    assert_eq!(grid.users(), ["map", "control"]);
}

#[test]
fn a_state_nobody_was_declared_for_is_anybodys_also_while_activities_run() {
    // What something shared by the whole of a program is: its activities, the code of its
    // transitions and any other thread use it, and none sees it half written.
    let t = TestDomain::new();
    let c = t.component("base");
    let mut writer = c.activity("writer", every(1)).unwrap();
    let mut reader = c.activity("reader", every(1)).unwrap();
    let board = Guarded::new("board", vec![0u64; 2048], &[]).unwrap();
    assert!(board.users().is_empty());
    let torn = Arc::new(AtomicU64::new(0));
    {
        let board = board.clone();
        writer
            .step((), move |ctx, _| {
                board.with(|cells| cells.iter_mut().for_each(|c| *c = ctx.number()))?;
                if ctx.number() >= 60 {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap();
    }
    {
        let (board, torn) = (board.clone(), torn.clone());
        reader
            .step((), move |_, _| {
                if !board.with(|cells| cells.iter().all(|c| *c == cells[0]))? {
                    torn.fetch_add(1, Ordering::SeqCst);
                }
                Ok(())
            })
            .unwrap();
    }
    // A thread that is of no activity, while they run.
    let stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let outside = {
        let (board, torn, stop) = (board.clone(), torn.clone(), stop.clone());
        std::thread::spawn(move || {
            let mut looks = 0u64;
            while !stop.load(Ordering::SeqCst) {
                if !board.with(|cells| cells.iter().all(|c| *c == cells[0])).unwrap() {
                    torn.fetch_add(1, Ordering::SeqCst);
                }
                looks += 1;
            }
            looks
        })
    };
    crom::run(&[&c], vec![writer, reader], vec![]).map(|r| r.activities).unwrap();
    stop.store(true, Ordering::SeqCst);
    assert!(outside.join().unwrap() > 0);
    assert_eq!(torn.load(Ordering::SeqCst), 0, "somebody saw the state half written");
    assert_eq!(board.with(|cells| cells[0]).unwrap(), 60);
    // Inside another with() it is refused as any other.
    assert!(matches!(board.with(|_| board.with(|_| ()).is_err()), Ok(true)));
}

#[test]
fn a_thread_that_waits_is_counted_with_how_long_it_waited() {
    let g = Guarded::new("slow", 0u64, &[]).unwrap();
    let holder = {
        let g = g.clone();
        std::thread::spawn(move || {
            g.with(|v| {
                *v = 1;
                busy(Duration::from_millis(60));
            })
            .unwrap()
        })
    };
    // Until the holder has it.
    while g.stats().uses == 0 {
        std::thread::yield_now();
    }
    assert_eq!(g.with(|v| *v).unwrap(), 1);
    holder.join().unwrap();
    let stats = g.stats();
    assert_eq!((stats.uses, stats.waits), (2, 1), "{stats:?}");
    assert!(stats.max_wait >= Duration::from_millis(30), "{stats:?}");
    assert!(stats.max_hold >= Duration::from_millis(60), "{stats:?}");
}

// The first transitions of a run come while its activities start: a user of the state is
// taken by its run from before them (D-179), so its most held cannot be declared there,
// whichever thread comes first (it depended on that: a user ran only once its thread did).
// Verifies SR-45.
#[test]
fn the_most_it_is_held_is_refused_in_the_first_transitions_of_its_run() {
    let t = TestDomain::new();
    let c = t.component("early");
    let mut user = c.activity("user", every(2)).unwrap();
    let g = Guarded::new("plan", 0u64, &[user.owner()]).unwrap();
    let found = Arc::new(std::sync::Mutex::new(Vec::new()));
    {
        let (g, found) = (g.clone(), found.clone());
        c.on_transition(move |transition| {
            let refused = |r: Result<(), Error>| matches!(r, Err(Error::Activity { .. }));
            let most = refused(g.max_hold(Duration::from_millis(1)));
            let of = refused(g.max_hold_of("/early:user", Duration::from_millis(1)));
            found.lock().unwrap().push((transition, most, of));
            Ok(())
        });
    }
    user.step((), |ctx, _| {
        if ctx.number() >= 3 {
            ctx.stop();
        }
        Ok(())
    })
    .unwrap();
    crom::run(&[&c], vec![user], vec![]).map(|r| r.activities).unwrap();
    let found = found.lock().unwrap();
    assert!(!found.is_empty() && found.iter().all(|(_, most, of)| *most && *of), "{found:?}");
    assert_eq!((g.declared_hold(), g.declared_hold_of("/early:user")), (None, None));
}

// The most it is held, declared (D-139): more than zero, before its users run, and every
// longer hold counted; a shorter one is not.
// Verifies SR-45.
#[test]
fn the_most_it_is_held_is_declared_and_every_longer_hold_counted() {
    let t = TestDomain::new();
    let c = t.component("holder");
    let mut user = c.activity("user", every(2)).unwrap();
    let g = Guarded::new("plan", 0u64, &[user.owner()]).unwrap();
    assert_eq!(g.declared_hold(), None);
    assert!(matches!(g.max_hold(Duration::ZERO), Err(Error::Argument(m)) if m.contains("more than zero")));
    g.max_hold(Duration::from_millis(5)).unwrap();
    assert_eq!(g.declared_hold(), Some(Duration::from_millis(5)));
    // Declared again before it runs: the last one holds.
    g.max_hold(Duration::from_millis(20)).unwrap();
    g.with(|v| *v = 1).unwrap();
    g.with(|_| busy(Duration::from_millis(30))).unwrap();
    g.with(|_| busy(Duration::from_millis(1))).unwrap();
    assert_eq!(g.stats().hold_overruns, 1, "{:?}", g.stats());
    // While its user runs, its most cannot change.
    let refused = Arc::new(AtomicU64::new(0));
    {
        let (g, refused) = (g.clone(), refused.clone());
        user.step((), move |ctx, _| {
            if matches!(g.max_hold(Duration::from_millis(1)), Err(Error::Activity { what, .. }) if what.contains("while user run"))
            {
                refused.fetch_add(1, Ordering::SeqCst);
            }
            if ctx.number() >= 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    }
    crom::run(&[&c], vec![user], vec![]).map(|r| r.activities).unwrap();
    assert_eq!(refused.load(Ordering::SeqCst), 3);
    assert_eq!(g.declared_hold(), Some(Duration::from_millis(20)));
}

// A program of its own, run by a test, to read what it says.
#[test]
fn program() {
    if std::env::var("CROM_TEST_PROGRAM").as_deref() == Ok("late") {
        late_program();
    }
}

// `map` holds the state 12 ms every 20; `control`, every 5 ms, waits for it and is late.
fn late_program() {
    let t = TestDomain::new();
    let c = t.component("base");
    let mut map = c.activity("map", every(20)).unwrap();
    let mut control = c.activity("control", every(5)).unwrap();
    let grid = Guarded::new("grid", vec![0u64; 64], &[map.owner(), control.owner()]).unwrap();
    // Declared shorter than map holds it: every hold of map is over it (D-139).
    grid.max_hold(Duration::from_millis(5)).unwrap();
    // The holds of map, counted by its steps: a skipped cycle moves its number, not its steps.
    // It goes on until control read its page (on a loaded machine control may get no step for
    // a while), at most a thousand cycles.
    let holds = Arc::new(AtomicU64::new(0));
    let page = Arc::new(std::sync::Mutex::new(None));
    {
        let (grid, holds, page) = (grid.clone(), holds.clone(), page.clone());
        map.step((), move |ctx, _| {
            grid.with(|_| busy(Duration::from_millis(12)))?;
            let held = holds.fetch_add(1, Ordering::SeqCst) + 1;
            if (held >= 10 && page.lock().unwrap().is_some()) || ctx.number() >= 1000 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    }
    {
        let (grid, page, dir) = (grid.clone(), page.clone(), c.domain().status_dir());
        control
            .step((), move |ctx, _| {
                grid.with(|cells| cells[0] += 1)?;
                // Its own page, once it says it waited a few times: what `crom ps` reads.
                if ctx.number() >= 40 && page.lock().unwrap().is_none() {
                    let found = crom_shm::scan_status(&dir).unwrap();
                    *page.lock().unwrap() = found
                        .into_iter()
                        .find(|(_, i)| i.name.ends_with("control") && i.status.lock_waits >= 3)
                        .map(|(_, i)| i.status);
                }
                Ok(())
            })
            .unwrap();
    }
    crom::run(&[&c], vec![map, control], vec![]).map(|r| r.activities).unwrap();
    let status = page.lock().unwrap().expect("the page of control");
    // Whether control was late, for the test that reads what it said: waiting is not always
    // being late (a wait that ends within its deadline), and a loaded machine is late anyway.
    println!("control late {}", status.deadline_misses);
    assert!(status.lock_waits >= 3, "{status:?}");
    assert!(status.lock_max_wait_ns >= 2_000_000, "{status:?}");
    assert!(status.lock_max_hold_ns > 0, "{status:?}");
    let stats = grid.stats();
    assert!(stats.waits >= 3 && stats.max_hold >= Duration::from_millis(12), "{stats:?}");
    let holds = holds.load(Ordering::SeqCst);
    assert!(holds >= 10 && stats.hold_overruns >= holds, "{holds} holds, {stats:?}");
}

// Verifies SR-45.
#[test]
fn a_cycle_late_for_waiting_says_for_what_and_for_whom_and_its_page_counts_it() {
    let out = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "program", "--nocapture", "--test-threads", "1", "--quiet"])
        .env("CROM_TEST_PROGRAM", "late")
        .output()
        .unwrap();
    let err = String::from_utf8_lossy(&out.stderr);
    assert!(out.status.success(), "{err}");
    let late: Vec<&str> =
        err.lines().filter(|l| l.contains("[/base:control]") && l.contains("over their deadline")).collect();
    let said = String::from_utf8_lossy(&out.stdout);
    let misses: u64 = said.lines().find_map(|l| l.strip_prefix("control late ")).and_then(|n| n.parse().ok()).unwrap();
    // Late, it says so at once; when the cycle it says waited, for what and for whom.
    assert_eq!(late.is_empty(), misses == 0, "{misses} late: {err}");
    for line in late.iter().filter(|l| l.contains("; it waited ")) {
        assert!(line.contains(" for 'grid', held by map;"), "{line}");
    }
    // map, late on a loaded machine, names control when it waited for it.
    for line in err.lines().filter(|l| l.contains("[/base:map]") && l.contains("; it waited ")) {
        assert!(line.contains(" for 'grid', held by control;"), "{line}");
    }
    // And map, which holds it longer than declared, says so: once, the rest later.
    let over: Vec<&str> = err.lines().filter(|l| l.contains("over their declared most")).collect();
    assert_eq!(over.len(), 1, "{err}");
    assert!(over[0].contains("map") && over[0].contains("the worst: 'grid' held 1"), "{}", over[0]);
    assert!(over[0].contains(" of 5ms; said at most every 10 s): crom check counts on it"), "{}", over[0]);
}

#[test]
fn a_family_is_named_with_a_last_star_and_used_as_any_other() {
    let states = Guarded::new("state*", 1u8, &[]).unwrap();
    assert_eq!((states.name(), states.with(|v| *v).unwrap()), ("state*", 1));
    for wrong in ["*", "st*ate", "state**", "*state", "state *", ""] {
        assert!(matches!(Guarded::new(wrong, 1u8, &[]), Err(Error::Argument(_))), "{wrong:?}");
    }
    assert!(crom::describe::in_family("state_pose", "state*") && crom::describe::in_family("state*", "state*"));
    assert!(!crom::describe::in_family("other", "state*") && !crom::describe::in_family("state", "state"));
}

// A hold outside a real-time step is what its thread ran, not what passed: a holder that
// sleeps, or that the real-time ones preempt, holds for its processor time (crom ps, the
// statistics and the overruns say that).
#[test]
fn a_hold_outside_real_time_is_measured_by_what_its_thread_ran() {
    let g = Guarded::new("pose", 0u64, &[]).unwrap();
    g.max_hold(Duration::from_millis(10)).unwrap();
    let start = std::time::Instant::now();
    g.with(|_| std::thread::sleep(Duration::from_millis(40))).unwrap();
    assert!(start.elapsed() >= Duration::from_millis(40));
    let stats = g.stats();
    assert!(stats.max_hold < Duration::from_millis(10), "{stats:?}");
    assert_eq!(stats.hold_overruns, 0, "{stats:?}");
    // What it ran counts, all of it.
    g.with(|_| busy(Duration::from_millis(15))).unwrap();
    let stats = g.stats();
    assert!(stats.max_hold >= Duration::from_millis(15), "{stats:?}");
    assert_eq!(stats.hold_overruns, 1, "{stats:?}");
}

// A holder of no real time, preempted inside its hold by a busy real-time thread on its
// processor, reports what it ran, not the wall time the real-time thread took from it.
#[test]
fn a_holder_preempted_by_a_real_time_thread_reports_its_processor_time() {
    let Some(cpu) = crom_shm::rt::current_cpu() else { return };
    let g = Guarded::new("nav", 0u64, &[]).unwrap();
    let (inside, done) =
        (Arc::new(std::sync::atomic::AtomicBool::new(false)), Arc::new(std::sync::atomic::AtomicBool::new(false)));
    let busy_rt = {
        let (inside, done) = (inside.clone(), done.clone());
        std::thread::spawn(move || {
            // Without the permission there is nothing to show: the test says so and passes.
            let Ok(_rt) = crom_shm::rt::RealTime::enter(10, Some(cpu)) else {
                done.store(true, Ordering::SeqCst);
                return false;
            };
            // Asleep (the holder runs) until the holder is inside; then 40 ms of its processor.
            while !inside.load(Ordering::SeqCst) {
                std::thread::sleep(Duration::from_millis(1));
            }
            let start = std::time::Instant::now();
            while start.elapsed() < Duration::from_millis(40) {
                std::hint::spin_loop();
            }
            done.store(true, Ordering::SeqCst);
            true
        })
    };
    let holder = {
        let g = g.clone();
        std::thread::spawn(move || {
            let _pinned = crom_shm::rt::Pinned::enter(cpu).unwrap();
            let start = std::time::Instant::now();
            let ran_before = crom_shm::rt::thread_cpu_now();
            let inside_ran = g
                .with(|_| {
                    let from = crom_shm::rt::thread_cpu_now();
                    inside.store(true, Ordering::SeqCst);
                    while !done.load(Ordering::SeqCst) {
                        std::hint::spin_loop();
                    }
                    crom_shm::rt::thread_cpu_now().saturating_sub(from)
                })
                .unwrap();
            (start.elapsed(), inside_ran, crom_shm::rt::thread_cpu_now().saturating_sub(ran_before))
        })
    };
    let (wall, inside_ran, around_ran) = holder.join().unwrap();
    if !busy_rt.join().unwrap() {
        eprintln!("no real-time scheduling allowed here: nothing preempted the holder");
        return;
    }
    let held = g.stats().max_hold;
    assert!(wall >= Duration::from_millis(40), "{wall:?}");
    // What its thread ran while it held it, not what passed: between what it ran inside the
    // closure and what it ran around the call. How much of the 40 ms the real-time thread
    // took is the machine's (other real-time threads, real-time throttling): on a quiet one,
    // nearly all of it.
    assert!(
        held >= inside_ran && held <= around_ran,
        "held {held:?}, ran {inside_ran:?} inside, {around_ran:?} around"
    );
    assert!(around_ran < wall, "it was preempted: ran {around_ran:?} in {wall:?}");
}

// The most each holder holds it (D-139): named as crom ps names it, zero for one that never
// holds it, before they run, of its users only; each hold is watched against the most of its
// own holder, and the state's for the others.
// Verifies SR-45.
#[test]
fn the_most_each_holder_holds_it_is_declared_and_watched_per_holder() {
    let ms = Duration::from_millis;
    let t = TestDomain::new();
    let c = t.component("base");
    let mut quick = c.activity("quick", every(2)).unwrap();
    let mut slow = c.activity("slow", every(2)).unwrap();
    let g = Guarded::new("plan", 0u64, &[quick.owner(), slow.owner()]).unwrap();
    for bad in ["", "two words", "/base:", "base:quick", "/base/"] {
        assert!(matches!(g.max_hold_of(bad, ms(1)), Err(Error::Argument(m)) if m.contains("names no holder")), "{bad}");
    }
    let stranger = g.max_hold_of("/other:x", ms(1));
    assert!(matches!(stranger, Err(Error::Argument(m)) if m.contains("not one of its users")));
    g.max_hold(ms(1)).unwrap();
    g.max_hold_of("/base:quick", Duration::ZERO).unwrap();
    g.max_hold_of("/base:slow", ms(1)).unwrap();
    // Said again: the last holds. Its own thread (its transitions) is one of its holders too.
    g.max_hold_of("/base:slow", ms(50)).unwrap();
    g.max_hold_of("/base", ms(50)).unwrap();
    assert_eq!(g.declared_hold_of("/base:quick"), Some(Duration::ZERO));
    assert_eq!(g.declared_hold_of("/base:slow"), Some(ms(50)));
    assert_eq!(g.declared_hold_of("/base:other"), None);
    assert_eq!(g.declared_hold(), Some(ms(1)));
    // From no holder: the state's most.
    g.with(|_| busy(ms(3))).unwrap();
    assert_eq!(g.stats().hold_overruns, 1);
    let (quick_holds, refused) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)));
    {
        let (g, quick_holds, refused) = (g.clone(), quick_holds.clone(), refused.clone());
        quick
            .step((), move |ctx, _| {
                g.with(|v| *v += 1)?;
                quick_holds.fetch_add(1, Ordering::SeqCst);
                if matches!(g.max_hold_of("/base:quick", ms(1)), Err(Error::Activity { .. })) {
                    refused.fetch_add(1, Ordering::SeqCst);
                }
                if ctx.number() >= 5 {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap();
    }
    {
        let g = g.clone();
        // Longer than the state's most, shorter than its own: never an overrun.
        slow.step((), move |_, _| g.with(|_| busy(ms(3)))).unwrap();
    }
    crom::run(&[&c], vec![quick, slow], vec![]).map(|r| r.activities).unwrap();
    let holds = quick_holds.load(Ordering::SeqCst);
    assert_eq!(refused.load(Ordering::SeqCst), holds);
    // Every hold of the one that never holds it is over its most, and none of the other's.
    assert_eq!(g.stats().hold_overruns, 1 + holds, "{:?}", g.stats());
    assert_eq!(g.declared_hold_of("/base:quick"), Some(Duration::ZERO));
}
