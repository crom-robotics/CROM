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

//! The allocations of real-time steps, watched (Aud-4, D-139): counted by the cycle, in its
//! report and its page, said, and a reaction if the schedule asks for one.

use crom::{Component, Domain, Miss, Realtime, Schedule, Stop};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Duration;

#[global_allocator]
static ALLOCATOR: crom::rt::Watching = crom::rt::Watching;

struct TestDomain(PathBuf);

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-watch-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain(dir)
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(7, &self.0).unwrap()
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        Component::builder(name).domain(self.domain()).interfaces(MemorySource::new()).build().unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

// Real time as declared: on a machine that does not give it, the steps are still watched.
fn rt(cycles: u64) -> Schedule {
    Schedule::every(Duration::from_millis(2)).realtime(Realtime::IfPermitted).handle_signals(false).max_cycles(cycles)
}

// Verifies SR-46.
#[test]
fn every_allocation_of_a_real_time_step_is_counted_and_none_of_the_core() {
    let t = TestDomain::new();
    let mut c = t.component("planner");
    // Before and after the steps, allocating counts for nothing.
    let mut kept: Vec<Vec<u8>> = Vec::with_capacity(16);
    let report = c
        .run(rt(12), (), |ctx, _| {
            // Every third step allocates twice; the others nothing, and nor does the core.
            if ctx.number() % 3 == 0 {
                kept.push(vec![0u8; 64]);
                kept.push(Vec::with_capacity(8));
            }
            Ok(())
        })
        .unwrap();
    assert!(crom::rt::allocations_watched());
    assert_eq!((report.steps, report.allocations, report.stop), (12, 8, Stop::MaxCycles), "{report:?}");
    assert_eq!(kept.len(), 8);
    // Without real time nothing is watched: the same step counts none.
    let report = c
        .run(rt(6).realtime(Realtime::Off), (), |_, _| {
            drop(std::hint::black_box(vec![1u8; 32]));
            Ok(())
        })
        .unwrap();
    assert_eq!((report.steps, report.allocations), (6, 0), "{report:?}");
    // Nor once the step is over: the mark is the step's, not the thread's.
    drop(std::hint::black_box(vec![0u8; 16]));
    assert!(!crom::rt::marked_now());
}

// Verifies SR-46.
#[test]
fn a_real_time_step_that_allocates_stops_the_run_if_the_schedule_says_so() {
    let t = TestDomain::new();
    let mut c = t.component("strict");
    let report = c
        .run(rt(50).on_alloc(Miss::Stop), (), |ctx, _| {
            if ctx.number() == 4 {
                drop(std::hint::black_box(String::from("allocated")));
            }
            Ok(())
        })
        .unwrap();
    // It ends with that cycle, and says why.
    assert_eq!((report.stop, report.steps, report.allocations), (Stop::Allocated, 4, 1), "{report:?}");
}

// Verifies SR-46.
#[test]
fn the_page_of_the_cycles_says_what_the_steps_allocated_and_that_it_is_watched() {
    let t = TestDomain::new();
    let mut c = t.component("paged");
    let domain = t.domain();
    let mut seen = None;
    c.run(rt(20), (), |ctx, _| {
        if ctx.number() <= 5 {
            drop(std::hint::black_box(vec![0u8; 8]));
        }
        // The page is written as each cycle ends: what the earlier ones did.
        if ctx.number() == 20 {
            seen = crom_shm::scan_status(&domain.status_dir())
                .unwrap()
                .into_iter()
                .find(|(_, s)| s.name == "/paged")
                .map(|(_, s)| (s.status.watched, s.status.allocations));
        }
        Ok(())
    })
    .unwrap();
    assert_eq!(seen, Some((1, 5)));
}

// Verifies SR-46.
#[test]
fn activities_and_their_threads_are_watched_each_on_its_own() {
    let t = TestDomain::new();
    let c = t.component("base");
    let mut quiet = c.activity("quiet", rt(10)).unwrap();
    quiet.step((), |_, _| Ok(())).unwrap();
    let mut noisy = c.activity("noisy", rt(10)).unwrap();
    noisy
        .step((), |_, _| {
            drop(std::hint::black_box(vec![0u8; 4]));
            Ok(())
        })
        .unwrap();
    let reports = crom::run(&[&c], vec![quiet, noisy], vec![]).map(|r| r.activities).unwrap();
    assert_eq!(reports[0].allocations, 0, "{reports:?}");
    assert_eq!(reports[1].allocations, reports[1].steps, "{reports:?}");
}

// A declared schedule that allocates nothing (rt_metronome): its cycle, which also drives the
// life cycle of its component (D-174), counts nothing and says nothing.
#[test]
fn a_declared_schedule_that_allocates_nothing_counts_nothing() {
    let t = TestDomain::new();
    let c = t.component("metronome");
    let mut tick = c.schedule(rt(50).priority(70)).unwrap();
    tick.step((), |_, _| Ok(())).unwrap();
    // It runs here, in the step of the whole of the run: what that step counted is seen here.
    let before = crom_shm::watch::seen();
    let report = crom::run(&[&c], vec![tick], vec![]).unwrap().activities.remove(0);
    assert_eq!((report.steps, report.allocations), (50, 0), "{report:?}");
    assert_eq!(crom_shm::watch::seen() - before, 0, "the core counted as the step of the whole");
}
