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
    Schedule::every(Duration::from_millis(ms)).unwrap().handle_signals(false)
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

#[test]
fn a_panic_inside_with_gives_it_back_and_the_state_stays() {
    let g = Guarded::new("state", 5u32, &[]).unwrap();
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
    // Given back: another thread takes it at once, with what was written before the panic.
    assert_eq!(g.with(|v| *v).unwrap(), 6);
    // And with inside with is refused only while inside: the panic did not leave it marked.
    let reused = std::thread::spawn({
        let g = g.clone();
        move || g.with(|v| *v + 1)
    });
    assert_eq!(reused.join().unwrap().unwrap(), 7);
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
            grid.with(|cells| cells.iter_mut().for_each(|c| *c = ctx.cycle()))?;
            if ctx.cycle() >= 50 {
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
    crom::run(&c, vec![map, control, other]).unwrap();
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
fn a_thread_that_waits_is_counted_with_how_long_it_waited() {
    let g = Guarded::new("slow", 0u64, &[]).unwrap();
    let holder = {
        let g = g.clone();
        std::thread::spawn(move || {
            g.with(|v| {
                *v = 1;
                std::thread::sleep(Duration::from_millis(60));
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
    {
        let grid = grid.clone();
        map.step((), move |ctx, _| {
            grid.with(|_| std::thread::sleep(Duration::from_millis(12)))?;
            if ctx.cycle() >= 15 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    }
    let page = Arc::new(std::sync::Mutex::new(None));
    {
        let (grid, page, dir) = (grid.clone(), page.clone(), c.domain().status_dir());
        control
            .step((), move |ctx, _| {
                grid.with(|cells| cells[0] += 1)?;
                // Its own page, once it waited a few times: what `crom ps` reads.
                if ctx.cycle() == 40 {
                    let found = crom_shm::scan_status(&dir).unwrap();
                    *page.lock().unwrap() =
                        found.into_iter().find(|(_, i)| i.name.ends_with("control")).map(|(_, i)| i.status);
                }
                Ok(())
            })
            .unwrap();
    }
    crom::run(&c, vec![map, control]).unwrap();
    let status = page.lock().unwrap().expect("the page of control");
    assert!(status.lock_waits >= 3, "{status:?}");
    assert!(status.lock_max_wait_ns >= 2_000_000, "{status:?}");
    assert!(status.lock_max_hold_ns > 0, "{status:?}");
    let stats = grid.stats();
    assert!(stats.waits >= 3 && stats.max_hold >= Duration::from_millis(12), "{stats:?}");
}

#[test]
fn a_cycle_late_for_waiting_says_for_what_and_for_whom_and_its_page_counts_it() {
    let out = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "program", "--nocapture", "--test-threads", "1", "--quiet"])
        .env("CROM_TEST_PROGRAM", "late")
        .output()
        .unwrap();
    let err = String::from_utf8_lossy(&out.stderr);
    assert!(out.status.success(), "{err}");
    let late: Vec<&str> = err.lines().filter(|l| l.contains("control") && l.contains("over their deadline")).collect();
    assert!(!late.is_empty(), "{err}");
    assert!(late[0].contains("; it waited ") && late[0].contains(" for 'grid', held by map;"), "{}", late[0]);
}
