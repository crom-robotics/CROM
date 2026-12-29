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
//! without services but with its `/rosout` (D-189), its activities run as any. A test binary
//! of its own.

use crom::msg::Log;
use crom::{Options, Realtime, Schedule, Stop};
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
    // On record for ROS 2 as a node called as the program, with its /rosout only (D-189): no
    // services, no other topics.
    let node = me.name();
    let offered: Vec<_> = crom_core::endpoint::scan(&crom::Domain::from_env().unwrap().endpoints_dir())
        .unwrap_or_default()
        .into_iter()
        .filter_map(|(_, r)| r.ok())
        .filter(|r| r.node == node)
        .map(|r| (r.direction, r.topic))
        .collect();
    assert_eq!(offered, [(crom_core::endpoint::Direction::Publisher, "/rosout".to_string())]);
    // Whoever reads /rosout, there before the process says anything.
    let mut watcher = crom::Component::builder("watcher").build().unwrap();
    let options = Options { depth: 100, ..Options::default() };
    let mut rosout = watcher.connect_in_with::<Log>("/rosout", options).unwrap();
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
    // Every line of the steps and of main reached /rosout, named as the program (D-189).
    assert!(crom::process::error("and main says this"));
    let mut lines = Vec::new();
    rosout.drain(|m, _| lines.push((m.name.clone(), m.level, m.msg.clone()))).unwrap();
    let from_steps = [(20, "a step of the process says this"), (30, "and warns")];
    let mut expected: Vec<_> = (0..20).flat_map(|_| from_steps).collect();
    expected.push((40, "and main says this"));
    let expected: Vec<_> = expected.into_iter().map(|(l, t)| (node.to_string(), l, t.to_string())).collect();
    assert_eq!(lines, expected);
    // One writer of /rosout for the process however much it says, and the watcher's.
    assert_eq!(rosout.writers(), 2);
    drop((rosout, watcher));
    let _ = std::fs::remove_dir_all(&dir);
}
