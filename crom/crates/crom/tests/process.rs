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

//! The component of the process (D-124) from Rust: one per process, called as the program,
//! out of the graph of ROS 2, its activities run as any. A test binary of its own.

use crom::{Realtime, Schedule, Stop};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;

// A step of the process that says things allocates nothing: its cycle counts it (D-139).
#[global_allocator]
static ALLOCATOR: crom::rt::Watching = crom::rt::Watching;

#[test]
fn the_component_of_the_process_is_one_and_runs_its_activities() {
    let dir = std::path::PathBuf::from(format!("/dev/shm/crom-process-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::env::set_var("CROM_SHM_DIR", &dir);
    std::env::set_var("ROS_DOMAIN_ID", "43");
    std::env::set_var("CROM_AUTOSTART", "0");
    let me = crom::process::component().unwrap();
    assert!(std::ptr::eq(me, crom::process::component().unwrap()), "one per process");
    assert_eq!(me.name(), crom::process::name());
    assert!(me.now().nanoseconds() > 0);
    let steps = AtomicU64::new(0);
    let mut tick = me.activity("tick", Schedule::every(Duration::from_millis(2))).unwrap();
    tick.step((), |ctx, _: &mut ()| {
        if steps.fetch_add(1, Ordering::SeqCst) + 1 == 5 {
            ctx.stop();
        }
        Ok(())
    })
    .unwrap();
    let reports = crom::run(&[me], vec![tick], vec![]).map(|r| r.activities).unwrap();
    assert_eq!(reports[0].steps, 5);
    assert_eq!(reports[0].stop, Stop::Step);
    // Nothing of it on record for ROS 2: no services, no topics.
    let node = me.name();
    let offered: Vec<_> = crom_core::endpoint::scan(&crom::Domain::from_env().unwrap().endpoints_dir())
        .unwrap_or_default()
        .into_iter()
        .filter_map(|(_, r)| r.ok())
        .filter(|r| r.node == node)
        .collect();
    assert!(offered.is_empty(), "{offered:?}");
    // It says things as the process, from a step of a real-time activity of the process,
    // with nothing in hand: no allocation (D-186), and what is below the level is left out.
    let said = AtomicU64::new(0);
    let every = Schedule::every(Duration::from_millis(2)).realtime(Realtime::IfPermitted).max_cycles(20);
    let mut talk = me.activity("talk", every).unwrap();
    talk.step((), |ctx, _: &mut ()| {
        let told = crom::process::info("a step of the process says this")
            & crom::process::warn("and warns")
            & !crom::process::debug("but not this, below the level");
        said.fetch_add(u64::from(told), Ordering::SeqCst);
        let _ = ctx;
        Ok(())
    })
    .unwrap();
    let report = crom::run(&[me], vec![talk], vec![]).unwrap().activities.remove(0);
    assert_eq!((report.steps, report.allocations), (20, 0), "{report:?}");
    assert_eq!(said.load(Ordering::SeqCst), 20);
    let _ = std::fs::remove_dir_all(&dir);
}
