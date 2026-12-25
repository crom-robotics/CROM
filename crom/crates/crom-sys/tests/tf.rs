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

//! Transforms between frames through the C interface: good use and misuse.

use crom_c::*;
use std::ffi::{CStr, CString};
use std::path::PathBuf;
use std::ptr::{null, null_mut};
use std::sync::atomic::{AtomicU32, Ordering};

const MS: i64 = 1_000_000;
const T0: i64 = 1_000_000_000_000;

struct Test {
    dir: PathBuf,
    teller: *mut crom_component_t,
    asker: *mut crom_component_t,
    broadcaster: *mut crom_tf_broadcaster_t,
    tf: *mut crom_tf_t,
}

fn c(text: &str) -> CString {
    CString::new(text).unwrap()
}

fn last_error() -> String {
    unsafe { CStr::from_ptr(crom_last_error()) }.to_str().unwrap().to_string()
}

fn planar(x: f64, y: f64, yaw: f64) -> crom_transform_t {
    let mut out = crom_transform_t { translation: [0.0; 3], rotation: [0.0; 4] };
    assert_eq!(unsafe { crom_transform_from_xy_yaw(x, y, yaw, &mut out) }, CROM_OK);
    out
}

fn empty() -> crom_stamped_transform_t {
    crom_stamped_transform_t { transform: planar(0.0, 0.0, 0.0), stamp_ns: -1, extrapolated: false }
}

impl Test {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir =
            PathBuf::from(format!("/dev/shm/crom-sys-tf-{}-{}", std::process::id(), N.fetch_add(1, Ordering::Relaxed)));
        let _ = std::fs::remove_dir_all(&dir);
        let c_dir = c(dir.to_str().unwrap());
        let component = |name: &str| {
            let (name, mut made) = (c(name), null_mut());
            let status = unsafe { crom_component_create_in(name.as_ptr(), null(), 6, c_dir.as_ptr(), &mut made) };
            assert_eq!(status, CROM_OK, "{}", last_error());
            made
        };
        let (teller, asker) = (component("teller"), component("asker"));
        let (mut broadcaster, mut tf) = (null_mut(), null_mut());
        assert_eq!(unsafe { crom_tf_broadcaster_create(teller, &mut broadcaster) }, CROM_OK, "{}", last_error());
        assert_eq!(unsafe { crom_tf_create(asker, &mut tf) }, CROM_OK, "{}", last_error());
        Test { dir, teller, asker, broadcaster, tf }
    }

    fn send(&self, parent: &str, child: &str, stamp_ns: i64, transform: crom_transform_t) -> crom_status_t {
        let (parent, child) = (c(parent), c(child));
        unsafe { crom_tf_send(self.broadcaster, parent.as_ptr(), child.as_ptr(), stamp_ns, &transform) }
    }

    fn send_static(&self, parent: &str, child: &str, transform: crom_transform_t) -> crom_status_t {
        let (parent, child) = (c(parent), c(child));
        unsafe { crom_tf_send_static(self.broadcaster, parent.as_ptr(), child.as_ptr(), &transform) }
    }

    fn update(&self) {
        assert_eq!(unsafe { crom_tf_update(self.tf) }, CROM_OK, "{}", last_error());
    }

    fn at(&self, target: &str, source: &str, when_ns: i64) -> Result<crom_stamped_transform_t, String> {
        let (target, source, mut found) = (c(target), c(source), empty());
        match unsafe { crom_tf_at(self.tf, target.as_ptr(), source.as_ptr(), when_ns, &mut found) } {
            CROM_OK => Ok(found),
            status => {
                assert_eq!(status, CROM_ERR_TRANSFORM, "{}", last_error());
                assert_eq!(found, empty(), "a failed lookup writes nothing");
                Err(last_error())
            }
        }
    }
}

impl Drop for Test {
    fn drop(&mut self) {
        unsafe {
            crom_tf_destroy(self.tf);
            crom_tf_broadcaster_destroy(self.broadcaster);
            crom_component_destroy(self.asker);
            crom_component_destroy(self.teller);
        }
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-9
}

#[test]
fn what_one_component_tells_another_finds_interpolated_and_a_little_ahead() {
    let t = Test::new();
    assert_eq!(t.send_static("base", "laser", planar(0.5, 0.0, 0.0)), CROM_OK, "{}", last_error());
    for i in 0..=10 {
        let x = f64::from(i) * 0.1;
        assert_eq!(t.send("odom", "base", T0 + i64::from(i) * 10 * MS, planar(x, 0.0, 0.0)), CROM_OK);
    }
    // Nothing is known until the buffer takes it in.
    assert!(t.at("odom", "base", T0).unwrap_err().contains("does not exist"));
    t.update();

    // On a transform, and between two of them.
    let on = t.at("odom", "base", T0 + 50 * MS).unwrap();
    assert!(close(on.transform.translation[0], 0.5) && !on.extrapolated && on.stamp_ns == T0 + 50 * MS);
    let between = t.at("odom", "laser", T0 + 55 * MS).unwrap();
    assert!(close(between.transform.translation[0], 1.05), "{between:?}");
    assert!(!between.extrapolated);

    // A little ahead: a guess at the speed it had (10 m/s), and it says so.
    let ahead = t.at("odom", "base", T0 + 120 * MS).unwrap();
    assert!(close(ahead.transform.translation[0], 1.2) && ahead.extrapolated, "{ahead:?}");
    // Too far ahead, and before what is kept: errors that say which way.
    assert!(t.at("odom", "base", T0 + 151 * MS).unwrap_err().contains("the future"));
    assert!(t.at("odom", "base", T0 - MS).unwrap_err().contains("the past"));

    // Without guessing it is tf2: what is ahead is an error.
    assert_eq!(unsafe { crom_tf_set_future_extrapolation(t.tf, 0) }, CROM_OK);
    assert!(t.at("odom", "base", T0 + 101 * MS).unwrap_err().contains("the future"));
    assert_eq!(unsafe { crom_tf_set_future_extrapolation(t.tf, 500 * MS) }, CROM_OK);
    assert_eq!(unsafe { crom_tf_set_extrapolation_window(t.tf, 20 * MS) }, CROM_OK);
    let far = t.at("odom", "base", T0 + 500 * MS).unwrap();
    assert!(close(far.transform.translation[0], 5.0) && far.extrapolated, "{far:?}");

    // The latest there is, and the other way round.
    let (target, source, mut latest) = (c("laser"), c("odom"), empty());
    assert_eq!(unsafe { crom_tf_latest(t.tf, target.as_ptr(), source.as_ptr(), &mut latest) }, CROM_OK);
    assert!(close(latest.transform.translation[0], -1.5) && latest.stamp_ns == T0 + 100 * MS, "{latest:?}");

    // Where what the laser saw at one instant is at another, with odom standing still.
    let (target, source, fixed, mut through) = (c("laser"), c("laser"), c("odom"), empty());
    let status = unsafe {
        crom_tf_at_through(t.tf, target.as_ptr(), T0 + 100 * MS, source.as_ptr(), T0, fixed.as_ptr(), &mut through)
    };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert!(close(through.transform.translation[0], -1.0), "{through:?}");

    // Frames that are not there, or not joined.
    assert!(t.at("odom", "nowhere", T0).unwrap_err().contains("'nowhere' does not exist"));
    assert_eq!(t.send("island", "palm", T0, planar(1.0, 0.0, 0.0)), CROM_OK);
    t.update();
    assert!(t.at("odom", "palm", T0).unwrap_err().contains("not connected"));
}

#[test]
fn a_buffer_takes_what_its_component_knows() {
    let t = Test::new();
    let set = |parent: &str, child: &str, stamp_ns: i64, transform: crom_transform_t, fixed: bool| {
        let (parent, child, mut taken) = (c(parent), c(child), false);
        let status =
            unsafe { crom_tf_set(t.tf, parent.as_ptr(), child.as_ptr(), stamp_ns, &transform, fixed, &mut taken) };
        assert_eq!(status, CROM_OK, "{}", last_error());
        taken
    };
    assert!(set("map", "odom", T0, planar(1.0, 2.0, 0.0), false));
    assert!(set("base", "laser", 0, planar(0.2, 0.0, 0.0), true));
    assert!(close(t.at("map", "odom", T0).unwrap().transform.translation[1], 2.0));
    // What comes on /tf joins what was told here.
    assert_eq!(t.send("odom", "base", T0, planar(1.0, 0.0, 0.0)), CROM_OK);
    t.update();
    assert!(close(t.at("map", "laser", T0).unwrap().transform.translation[0], 2.2));
    // Not kept: no rotation, its own parent, older than the cache.
    let none = crom_transform_t { translation: [0.0; 3], rotation: [0.0; 4] };
    assert!(!set("map", "odom", T0, none, false));
    assert!(!set("map", "map", T0, planar(0.0, 0.0, 0.0), false));
    assert!(!set("map", "odom", T0 - 60_000 * MS, planar(0.0, 0.0, 0.0), false));

    // Misuse is an error, and nothing is written.
    let (map, odom, good, mut taken) = (c("map"), c("odom"), planar(0.0, 0.0, 0.0), true);
    unsafe {
        assert_eq!(
            crom_tf_set(null_mut(), map.as_ptr(), odom.as_ptr(), T0, &good, false, &mut taken),
            CROM_ERR_ARGUMENT
        );
        assert_eq!(crom_tf_set(t.tf, null(), odom.as_ptr(), T0, &good, false, &mut taken), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_set(t.tf, map.as_ptr(), null(), T0, &good, false, &mut taken), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_set(t.tf, map.as_ptr(), odom.as_ptr(), T0, null(), false, &mut taken), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_set(t.tf, map.as_ptr(), odom.as_ptr(), T0, &good, false, null_mut()), CROM_ERR_ARGUMENT);
    }
    assert!(taken, "a refused call writes nothing");
}

#[test]
fn the_cycles_of_a_component_take_the_transforms_in() {
    let t = Test::new();
    let schedule = crom_schedule_t {
        size: std::mem::size_of::<crom_schedule_t>(),
        period_ns: MS,
        max_cycles: 3,
        ..Default::default()
    };
    let mut cycle = null_mut();
    assert_eq!(unsafe { crom_cycle_create(t.asker, &schedule, &mut cycle) }, CROM_OK, "{}", last_error());
    let mut tick = crom_tick_t { size: std::mem::size_of::<crom_tick_t>(), ..Default::default() };
    for i in 0..3 {
        assert_eq!(t.send("odom", "base", T0 + i * MS, planar(i as f64, 0.0, 0.0)), CROM_OK);
        assert_eq!(unsafe { crom_cycle_begin(cycle, null(), 0, &mut tick) }, CROM_OK, "{}", last_error());
        assert_eq!(tick.kind, CROM_TICK_STEP);
        // No crom_tf_update: the cycle did it. What is told during the step waits.
        assert_eq!(t.send("odom", "base", T0 + i * MS + MS / 2, planar(100.0, 0.0, 0.0)), CROM_OK);
        let (target, source, mut latest) = (c("odom"), c("base"), empty());
        assert_eq!(unsafe { crom_tf_latest(t.tf, target.as_ptr(), source.as_ptr(), &mut latest) }, CROM_OK);
        assert!(close(latest.transform.translation[0], i as f64), "cycle {i}: {latest:?}");
        assert_eq!(unsafe { crom_cycle_end(cycle, null(), 0) }, CROM_OK, "{}", last_error());
    }
    // A buffer that is gone is not looked for by the cycles that go on.
    let mut other = null_mut();
    assert_eq!(unsafe { crom_tf_create(t.asker, &mut other) }, CROM_OK, "{}", last_error());
    unsafe { crom_tf_destroy(other) };
    let unbounded =
        crom_schedule_t { size: std::mem::size_of::<crom_schedule_t>(), period_ns: MS, ..Default::default() };
    // The first cycles are over: the component may have main cycles again.
    unsafe { crom_cycle_destroy(cycle) };
    let cycle = null_mut();
    let mut again = null_mut();
    assert_eq!(unsafe { crom_cycle_create(t.asker, &unbounded, &mut again) }, CROM_OK, "{}", last_error());
    assert_eq!(unsafe { crom_cycle_begin(again, null(), 0, &mut tick) }, CROM_OK, "{}", last_error());
    assert_eq!(unsafe { crom_cycle_end(again, null(), 0) }, CROM_OK);
    unsafe {
        crom_cycle_destroy(again);
        crom_cycle_destroy(cycle);
    }
}

#[test]
fn a_cycle_takes_in_its_own_buffer_and_those_of_the_component() {
    let t = Test::new();
    let schedule =
        crom_schedule_t { size: std::mem::size_of::<crom_schedule_t>(), period_ns: MS, ..Default::default() };
    let (name, mut main, mut fast, mut fast_tf) = (c("fast"), null_mut(), null_mut(), null_mut());
    unsafe {
        assert_eq!(crom_cycle_create(t.asker, &schedule, &mut main), CROM_OK, "{}", last_error());
        assert_eq!(crom_cycle_create_named(t.asker, name.as_ptr(), &schedule, &mut fast), CROM_OK, "{}", last_error());
        assert_eq!(crom_tf_create_for(t.asker, name.as_ptr(), &mut fast_tf), CROM_OK, "{}", last_error());
    }
    let latest = |tf: *mut crom_tf_t| {
        let (target, source, mut found) = (c("odom"), c("base"), empty());
        match unsafe { crom_tf_latest(tf, target.as_ptr(), source.as_ptr(), &mut found) } {
            CROM_OK => Some(found.transform.translation[0]),
            _ => None,
        }
    };
    let mut tick = crom_tick_t { size: std::mem::size_of::<crom_tick_t>(), ..Default::default() };
    let step = |cycle: *mut crom_cycle_t, tick: &mut crom_tick_t| {
        assert_eq!(unsafe { crom_cycle_begin(cycle, null(), 0, tick) }, CROM_OK, "{}", last_error());
        assert_eq!(tick.kind, CROM_TICK_STEP);
        assert_eq!(unsafe { crom_cycle_end(cycle, null(), 0) }, CROM_OK);
    };
    // The main cycles take in what arrived for their buffer, and leave the other alone.
    assert_eq!(t.send("odom", "base", T0, planar(1.0, 0.0, 0.0)), CROM_OK);
    step(main, &mut tick);
    assert_eq!((latest(t.tf), latest(fast_tf)), (Some(1.0), None));
    // A cycle with a name takes in its own buffer, and those of the whole component: an
    // activity reads a buffer made with crom_tf_create without updating it by hand (8.25).
    assert_eq!(t.send("odom", "base", T0 + MS, planar(2.0, 0.0, 0.0)), CROM_OK);
    step(fast, &mut tick);
    assert_eq!((latest(t.tf), latest(fast_tf)), (Some(2.0), Some(2.0)));
    // And the main cycles still leave the buffer of another cycle alone.
    assert_eq!(t.send("odom", "base", T0 + 2 * MS, planar(3.0, 0.0, 0.0)), CROM_OK);
    step(main, &mut tick);
    assert_eq!((latest(t.tf), latest(fast_tf)), (Some(3.0), Some(2.0)));

    // Misuse.
    let (mut none, empty_name) = (null_mut(), c(""));
    unsafe {
        assert_eq!(crom_tf_create_for(null_mut(), name.as_ptr(), &mut none), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_create_for(t.asker, null(), &mut none), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_create_for(t.asker, empty_name.as_ptr(), &mut none), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_create_for(t.asker, name.as_ptr(), null_mut()), CROM_ERR_ARGUMENT);
        assert!(none.is_null());
        crom_tf_destroy(fast_tf);
        crom_cycle_destroy(fast);
        crom_cycle_destroy(main);
    }
}

#[test]
fn the_time_is_the_one_of_the_domain() {
    let t = Test::new();
    let mut now = 0i64;
    assert_eq!(unsafe { crom_now_ns(t.asker, &mut now) }, CROM_OK, "{}", last_error());
    let wall = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_nanos() as i64;
    assert!((now - wall).abs() < 1_000_000_000);
    // A simulator says what time it is: the component, its cycles and its stamps follow.
    let simulator = crom_shm::ClockWriter::claim(&t.dir, crom_shm::ClockSource::Simulation, T0, 0.0).unwrap().unwrap();
    assert_eq!(unsafe { crom_now_ns(t.asker, &mut now) }, CROM_OK);
    assert_eq!(now, T0);
    let schedule = crom_schedule_t {
        size: std::mem::size_of::<crom_schedule_t>(),
        period_ns: MS,
        max_cycles: 2,
        ..Default::default()
    };
    let mut cycle = null_mut();
    assert_eq!(unsafe { crom_cycle_create(t.asker, &schedule, &mut cycle) }, CROM_OK, "{}", last_error());
    let mut tick = crom_tick_t { size: std::mem::size_of::<crom_tick_t>(), ..Default::default() };
    assert_eq!(unsafe { crom_cycle_begin(cycle, null(), 0, &mut tick) }, CROM_OK, "{}", last_error());
    assert_eq!((tick.kind, tick.now_ns), (CROM_TICK_STEP, T0));
    assert_eq!(unsafe { crom_cycle_end(cycle, null(), 0) }, CROM_OK);
    simulator.set(T0 + 5 * MS, 0.0);
    assert_eq!(unsafe { crom_cycle_begin(cycle, null(), 0, &mut tick) }, CROM_OK, "{}", last_error());
    assert_eq!((tick.kind, tick.now_ns), (CROM_TICK_STEP, T0 + 5 * MS));
    assert_eq!(unsafe { crom_cycle_end(cycle, null(), 0) }, CROM_OK);
    unsafe { crom_cycle_destroy(cycle) };
    drop(simulator);
    // A NULL component is the component of the process (D-124, tests/process.rs).
    assert_eq!(unsafe { crom_now_ns(t.asker, null_mut()) }, CROM_ERR_ARGUMENT);
}

#[test]
fn transforms_compose_undo_and_move_points() {
    let quarter = std::f64::consts::FRAC_PI_2;
    let (a, b) = (planar(1.0, 0.0, quarter), planar(2.0, 0.0, 0.0));
    let mut ab = planar(0.0, 0.0, 0.0);
    assert_eq!(unsafe { crom_transform_then(&a, &b, &mut ab) }, CROM_OK);
    // Two metres ahead of something that looks along y, one metre along x.
    assert!(close(ab.translation[0], 1.0) && close(ab.translation[1], 2.0), "{ab:?}");
    assert!(close(unsafe { crom_transform_yaw(&ab) }, quarter));
    let mut back = planar(0.0, 0.0, 0.0);
    assert_eq!(unsafe { crom_transform_inverse(&ab, &mut back) }, CROM_OK);
    let mut same = planar(9.0, 9.0, 9.0);
    assert_eq!(unsafe { crom_transform_then(&ab, &back, &mut same) }, CROM_OK);
    assert!(same.translation.iter().all(|v| close(*v, 0.0)) && close(same.rotation[3].abs(), 1.0), "{same:?}");
    let mut point = [1.0, 0.0, 0.0];
    assert_eq!(unsafe { crom_transform_apply(&a, point.as_mut_ptr()) }, CROM_OK);
    assert!(close(point[0], 1.0) && close(point[1], 1.0) && close(point[2], 0.0), "{point:?}");

    assert_eq!(unsafe { crom_transform_then(null(), &b, &mut ab) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_transform_then(&a, null(), &mut ab) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_transform_then(&a, &b, null_mut()) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_transform_inverse(null(), &mut ab) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_transform_inverse(&a, null_mut()) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_transform_apply(&a, null_mut()) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_transform_apply(null(), point.as_mut_ptr()) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_transform_from_xy_yaw(0.0, 0.0, 0.0, null_mut()) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_transform_yaw(null()) }, 0.0);
}

#[test]
fn misuse_is_an_error_and_changes_nothing() {
    let t = Test::new();
    let good = planar(1.0, 0.0, 0.0);
    let (odom, base) = (c("odom"), c("base"));
    unsafe {
        assert_eq!(crom_tf_create(null_mut(), &mut null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_create(t.asker, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_broadcaster_create(null_mut(), &mut null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_broadcaster_create(t.teller, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_broadcaster_create_with(null_mut(), null(), &mut null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_broadcaster_create_with(t.teller, null(), null_mut()), CROM_ERR_ARGUMENT);
        // Options that cannot be: refused, nothing made.
        let mut bad = options_default();
        bad.fixed = 2;
        let mut none = null_mut();
        assert_eq!(crom_tf_broadcaster_create_with(t.teller, &bad, &mut none), CROM_ERR_ARGUMENT);
        assert!(none.is_null());
        bad.fixed = 0;
        bad.wait_free = 2;
        assert_eq!(crom_tf_broadcaster_create_with(t.teller, &bad, &mut none), CROM_ERR_ARGUMENT);
        // A program of 1.0 gives options without wait_free: read as not asked.
        bad.wait_free = 0;
        bad.size = 48;
        assert_eq!(crom_tf_broadcaster_create_with(t.teller, &bad, &mut none), CROM_OK, "{}", last_error());
        crom_tf_broadcaster_destroy(none);
        crom_tf_destroy(null_mut());
        crom_tf_broadcaster_destroy(null_mut());
        assert_eq!(crom_tf_update(null_mut()), CROM_ERR_ARGUMENT);

        let mut found = empty();
        assert_eq!(crom_tf_at(null_mut(), odom.as_ptr(), base.as_ptr(), T0, &mut found), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_at(t.tf, null(), base.as_ptr(), T0, &mut found), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_at(t.tf, odom.as_ptr(), null(), T0, &mut found), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_at(t.tf, odom.as_ptr(), base.as_ptr(), T0, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_latest(t.tf, odom.as_ptr(), base.as_ptr(), null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_latest(t.tf, null(), base.as_ptr(), &mut found), CROM_ERR_ARGUMENT);
        assert_eq!(
            crom_tf_at_through(t.tf, odom.as_ptr(), T0, base.as_ptr(), T0, null(), &mut found),
            CROM_ERR_ARGUMENT
        );
        let not_text = [0xffu8 as std::ffi::c_char, 0];
        assert_eq!(crom_tf_at(t.tf, not_text.as_ptr(), base.as_ptr(), T0, &mut found), CROM_ERR_ARGUMENT);
        assert_eq!(found, empty());

        assert_eq!(crom_tf_set_future_extrapolation(t.tf, -1), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_set_extrapolation_window(t.tf, 0), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_set_extrapolation_window(t.tf, -5), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_set_cache(t.tf, 0), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_set_cache(t.tf, -1), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_set_cache(null_mut(), MS), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_set_cache(t.tf, 1000 * MS), CROM_OK);

        assert_eq!(crom_tf_send(null_mut(), odom.as_ptr(), base.as_ptr(), T0, &good), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_send(t.broadcaster, null(), base.as_ptr(), T0, &good), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_send(t.broadcaster, odom.as_ptr(), null(), T0, &good), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_send(t.broadcaster, odom.as_ptr(), base.as_ptr(), T0, null()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_tf_send_static(t.broadcaster, odom.as_ptr(), base.as_ptr(), null()), CROM_ERR_ARGUMENT);
    }
    // Transforms that make no sense are refused where they are told.
    let no_rotation = crom_transform_t { translation: [0.0; 3], rotation: [0.0; 4] };
    let not_a_number = crom_transform_t { translation: [f64::NAN, 0.0, 0.0], rotation: [0.0, 0.0, 0.0, 1.0] };
    let endless = crom_transform_t { translation: [0.0; 3], rotation: [0.0, 0.0, f64::INFINITY, 1.0] };
    for bad in [no_rotation, not_a_number, endless] {
        assert_eq!(t.send("odom", "base", T0, bad), CROM_ERR_ARGUMENT);
        assert_eq!(t.send_static("odom", "base", bad), CROM_ERR_ARGUMENT);
    }
    assert_eq!(t.send("odom", "odom", T0, good), CROM_ERR_ARGUMENT);
    assert_eq!(t.send("odom", "/odom", T0, good), CROM_ERR_ARGUMENT);
    assert_eq!(t.send("", "base", T0, good), CROM_ERR_ARGUMENT);
    assert_eq!(t.send_static("odom", "", good), CROM_ERR_ARGUMENT);
    assert!(last_error().contains("two different frames"), "{}", last_error());
    // None of it was told.
    t.update();
    assert!(t.at("odom", "base", T0).unwrap_err().contains("does not exist"));
    // A rotation that is not of length one is one all the same.
    let long = crom_transform_t { translation: [1.0, 0.0, 0.0], rotation: [0.0, 0.0, 0.0, 2.0] };
    assert_eq!(t.send("odom", "base", T0, long), CROM_OK, "{}", last_error());
    t.update();
    let found = t.at("odom", "base", T0).unwrap();
    assert!(close(found.transform.rotation[3], 1.0) && close(found.transform.translation[0], 1.0), "{found:?}");
}

const FIXTURES: &str = include_str!("../../crom/tests/fixtures/tf2_parity.txt");

fn numbers(words: &[&str]) -> Vec<f64> {
    words.iter().map(|w| w.parse().unwrap()).collect()
}

fn near(got: &[f64], want: &[f64], what: &str) {
    for (g, w) in got.iter().zip(want) {
        assert!((g - w).abs() <= 1e-9 * w.abs().max(1.0), "{what}: {got:?} != {want:?}");
    }
}

fn of(v: &[f64]) -> crom_transform_t {
    crom_transform_t { translation: [v[0], v[1], v[2]], rotation: [v[3], v[4], v[5], v[6]] }
}

fn vector(v: &[f64]) -> crom_vector3_t {
    crom_vector3_t { x: v[0], y: v[1], z: v[2] }
}

fn flat(v: crom_vector3_t) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[test]
fn the_values_of_geometry_msgs_move_as_tf2_moves_them() {
    let mut seen = 0;
    for l in FIXTURES.lines().filter(|l| !l.starts_with('#')) {
        let w: Vec<&str> = l.split(' ').collect();
        if !["vector", "quaternion", "wrench", "pose_cov", "point"].contains(&w[0]) {
            continue;
        }
        let (t, v) = (of(&numbers(&w[1..8])), numbers(&w[8..]));
        match w[0] {
            "point" => {
                let mut p = [v[0], v[1], v[2]];
                assert_eq!(unsafe { crom_transform_apply(&t, p.as_mut_ptr()) }, CROM_OK);
                near(&p, &v[3..], l);
            }
            "vector" => near(&flat(crom_transform_rotate(t, vector(&v))), &v[3..], l),
            "quaternion" => {
                let q = crom_transform_quaternion(t, crom_quaternion_t { x: v[0], y: v[1], z: v[2], w: v[3] });
                near(&[q.x, q.y, q.z, q.w], &v[4..], l);
            }
            "wrench" => {
                let moved =
                    crom_transform_wrench(t, crom_wrench_t { force: vector(&v[..3]), torque: vector(&v[3..6]) });
                near(&flat(moved.force), &v[6..9], l);
                near(&flat(moved.torque), &v[9..12], l);
            }
            _ => {
                let covariance = crom_covariance_t { values: v[7..43].try_into().unwrap() };
                let moved =
                    crom_transform_pose_with_covariance(t, crom_pose_with_covariance_t { pose: of(&v), covariance });
                near(&moved.pose.translation, &v[43..46], l);
                let q = moved.pose.rotation;
                let sign = if (q[3] - v[49]).abs() < 1e-6 { 1.0 } else { -1.0 };
                near(&q.map(|x| x * sign), &v[46..50], l);
                near(&moved.covariance.values, &v[50..], l);
                near(&crom_transform_covariance(t, covariance).values, &v[50..], l);
            }
        }
        seen += 1;
    }
    assert_eq!(seen, 15 * 5);
}

impl Test {
    fn set(&self, parent: &str, child: &str, stamp_ns: i64, transform: crom_transform_t, fixed: bool) {
        let (parent, child, mut taken) = (c(parent), c(child), false);
        let status =
            unsafe { crom_tf_set(self.tf, parent.as_ptr(), child.as_ptr(), stamp_ns, &transform, fixed, &mut taken) };
        assert!(status == CROM_OK && taken, "{}", last_error());
    }

    #[allow(clippy::too_many_arguments)]
    fn velocity(
        &self,
        tracking: &str,
        observation: &str,
        reference: Option<&str>,
        point: [f64; 3],
        point_frame: Option<&str>,
        time_ns: i64,
        averaging_ns: i64,
    ) -> Result<crom_velocity_t, crom_status_t> {
        let (tracking, observation) = (c(tracking), c(observation));
        let (reference, point_frame) = (reference.map(c), point_frame.map(c));
        let ptr = |t: &Option<CString>| t.as_ref().map_or(null(), |t| t.as_ptr());
        let mut found = crom_velocity_t::default();
        match unsafe {
            crom_tf_velocity(
                self.tf,
                tracking.as_ptr(),
                observation.as_ptr(),
                ptr(&reference),
                vector(&point),
                ptr(&point_frame),
                time_ns,
                averaging_ns,
                &mut found,
            )
        } {
            CROM_OK => Ok(found),
            status => Err(status),
        }
    }
}

#[test]
fn velocities_are_those_of_tf2_and_an_instant_of_zero_is_the_latest() {
    let t = Test::new();
    for l in FIXTURES.lines().filter(|l| l.starts_with("set ")) {
        let w: Vec<&str> = l.split(' ').collect();
        let stamp: i64 = w[3].parse().unwrap();
        t.set(w[1], w[2], stamp.max(0), of(&numbers(&w[4..])), stamp < 0);
    }
    let mut seen = 0;
    for l in FIXTURES.lines().filter(|l| l.starts_with("velocity ")) {
        let w: Vec<&str> = l.split(' ').collect();
        let v = numbers(&w[5..11]);
        let got = t.velocity(w[1], w[2], None, [0.0; 3], None, w[3].parse().unwrap(), w[4].parse().unwrap()).unwrap();
        for (g, want) in flat(got.linear).iter().chain(&flat(got.angular)).zip(&v) {
            assert!((g - want).abs() < 1e-7, "{l}: {got:?}");
        }
        let stamp: i64 = w[11].parse().unwrap();
        assert!(stamp < 0 || got.stamp_ns == stamp, "{l}: {got:?}");
        seen += 1;
    }
    assert_eq!(seen, 7);
    // Of a point of the frame, in another frame: a spinner at the origin of odom, seen from
    // map (which does not turn): a point one metre along its x (at 0.08 rad at 1.1 s) goes
    // round at 0.8 m/s.
    let at = 1_100 * MS;
    let v = t.velocity("spinner", "odom", Some("map"), [1.0, 0.0, 0.0], Some("spinner"), at, 100 * MS).unwrap();
    let round = |a: f64, b: f64| (a - b).abs() < 1e-7;
    assert!(round(v.linear.x, -0.8 * 0.08f64.sin()) && round(v.linear.y, 0.8 * 0.08f64.cos()), "{v:?}");
    assert!(round(v.angular.z, 0.8) && v.stamp_ns == at, "{v:?}");
    // Zero is the latest, for a lookup and for a velocity.
    let latest = t.at("map", "turner", 0).unwrap();
    assert_eq!(latest.stamp_ns, 2_000 * MS);
    assert_eq!(t.velocity("base", "odom", None, [0.0; 3], None, 0, 100 * MS).unwrap().stamp_ns, 1_950 * MS);
    // Misuse, and what cannot be told.
    assert_eq!(t.velocity("base", "odom", None, [0.0; 3], None, at, 0), Err(CROM_ERR_ARGUMENT));
    assert_eq!(t.velocity("base", "odom", None, [0.0; 3], None, at, -5), Err(CROM_ERR_ARGUMENT));
    assert_eq!(t.velocity("base", "nowhere", None, [0.0; 3], None, at, MS), Err(CROM_ERR_TRANSFORM));
    assert!(last_error().contains("nowhere"), "{}", last_error());
    let name = c("base");
    let mut found = crom_velocity_t::default();
    unsafe {
        assert_eq!(
            crom_tf_velocity(
                null_mut(),
                name.as_ptr(),
                name.as_ptr(),
                null(),
                vector(&[0.0; 3]),
                null(),
                at,
                MS,
                &mut found
            ),
            CROM_ERR_ARGUMENT
        );
        assert_eq!(
            crom_tf_velocity(t.tf, null(), name.as_ptr(), null(), vector(&[0.0; 3]), null(), at, MS, &mut found),
            CROM_ERR_ARGUMENT
        );
        assert_eq!(
            crom_tf_velocity(t.tf, name.as_ptr(), name.as_ptr(), null(), vector(&[0.0; 3]), null(), at, MS, null_mut()),
            CROM_ERR_ARGUMENT
        );
    }
}

// Two cycles of a component share its buffer (8.25, case 16): one in another thread is in its
// step while this one begins and takes in more; the step of the other sees what it took.
#[test]
fn each_cycle_sees_the_buffer_as_it_took_it() {
    let t = Test::new();
    let schedule =
        crom_schedule_t { size: std::mem::size_of::<crom_schedule_t>(), period_ns: MS, ..Default::default() };
    let (name, mut main, mut fast) = (c("fast"), null_mut(), null_mut());
    unsafe {
        assert_eq!(crom_cycle_create(t.asker, &schedule, &mut main), CROM_OK, "{}", last_error());
        assert_eq!(crom_cycle_create_named(t.asker, name.as_ptr(), &schedule, &mut fast), CROM_OK, "{}", last_error());
    }
    let latest = |tf: usize| {
        let (target, source, mut found) = (c("odom"), c("base"), empty());
        assert_eq!(
            unsafe { crom_tf_latest(tf as *mut crom_tf_t, target.as_ptr(), source.as_ptr(), &mut found) },
            CROM_OK
        );
        found.transform.translation[0]
    };
    assert_eq!(t.send("odom", "base", T0, planar(1.0, 0.0, 0.0)), CROM_OK);
    let (begun, go_on) = (std::sync::mpsc::channel(), std::sync::mpsc::channel::<()>());
    let (main_cycle, tf) = (main as usize, t.tf as usize);
    let other = std::thread::spawn(move || {
        let mut tick = crom_tick_t { size: std::mem::size_of::<crom_tick_t>(), ..Default::default() };
        let cycle = main_cycle as *mut crom_cycle_t;
        assert_eq!(unsafe { crom_cycle_begin(cycle, null(), 0, &mut tick) }, CROM_OK, "{}", last_error());
        begun.0.send(latest(tf)).unwrap();
        go_on.1.recv().unwrap();
        let still = latest(tf);
        assert_eq!(unsafe { crom_cycle_end(cycle, null(), 0) }, CROM_OK);
        still
    });
    assert_eq!(begun.1.recv().unwrap(), 1.0);
    assert_eq!(t.send("odom", "base", T0 + MS, planar(2.0, 0.0, 0.0)), CROM_OK);
    let mut tick = crom_tick_t { size: std::mem::size_of::<crom_tick_t>(), ..Default::default() };
    assert_eq!(unsafe { crom_cycle_begin(fast, null(), 0, &mut tick) }, CROM_OK, "{}", last_error());
    assert_eq!(latest(tf), 2.0, "this cycle took in what came");
    go_on.0.send(()).unwrap();
    assert_eq!(other.join().unwrap(), 1.0, "the other one still sees what it took");
    // A step made for an activity by a thread that is not its own (TypeScript) sees its view:
    // an activity that is not running sees everything; null, back to this thread's cycle.
    let (activity_name, mut activity) = (c("handed"), null_mut());
    let hz = crom_schedule_t { size: std::mem::size_of::<crom_schedule_t>(), period_ns: 10 * MS, ..Default::default() };
    assert_eq!(unsafe { crom_activity_create(t.asker, activity_name.as_ptr(), &hz, null(), &mut activity) }, CROM_OK);
    assert_eq!(t.send("odom", "base", T0 + 2 * MS, planar(3.0, 0.0, 0.0)), CROM_OK);
    assert_eq!(unsafe { crom_tf_update(t.tf) }, CROM_OK);
    unsafe { crom_tf_view_of(activity) };
    assert_eq!(latest(tf), 3.0);
    unsafe { crom_tf_view_of(null()) };
    assert_eq!(latest(tf), 3.0, "an update inside a cycle moves its view");
    assert_eq!(unsafe { crom_cycle_end(fast, null(), 0) }, CROM_OK);
    unsafe {
        crom_activity_destroy(activity);
        crom_cycle_destroy(fast);
        crom_cycle_destroy(main);
    }
}

// A broadcaster whose outputs take options (D-177): fixed, a message larger than its capacity
// is an error; null options are the defaults.
#[test]
fn a_broadcaster_takes_options() {
    let t = Test::new();
    let mut options = options_default();
    options.capacity = 2048;
    options.fixed = 1;
    let mut fixed = null_mut();
    assert_eq!(unsafe { crom_tf_broadcaster_create_with(t.teller, &options, &mut fixed) }, CROM_OK, "{}", last_error());
    let (odom, base) = (c("odom"), c("base"));
    let one = planar(1.0, 0.0, 0.0);
    assert_eq!(unsafe { crom_tf_send(fixed, odom.as_ptr(), base.as_ptr(), T0, &one) }, CROM_OK);
    let mut refused = false;
    for i in 0..200 {
        let child = c(&format!("a_frame_with_a_long_name_{i}"));
        if unsafe { crom_tf_send_static(fixed, base.as_ptr(), child.as_ptr(), &one) } != CROM_OK {
            refused = true;
            break;
        }
    }
    assert!(refused, "a fixed broadcaster grew");
    let mut plain = null_mut();
    assert_eq!(unsafe { crom_tf_broadcaster_create_with(t.teller, null(), &mut plain) }, CROM_OK, "{}", last_error());
    unsafe {
        crom_tf_broadcaster_destroy(fixed);
        crom_tf_broadcaster_destroy(plain);
    }
}
