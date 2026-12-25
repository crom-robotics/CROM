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
