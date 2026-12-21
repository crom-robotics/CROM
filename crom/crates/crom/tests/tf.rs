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

//! Transforms between components: told on `/tf` and `/tf_static`, asked of a buffer.

use crom::{Component, Domain, Schedule, TfError, Time, Transform};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Duration;

const MS: i64 = 1_000_000;

// The interfaces of TF, as ROS 2 defines them.
fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    s.insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec")
        .insert("std_msgs/msg/Header", "builtin_interfaces/Time stamp\nstring frame_id")
        .insert("geometry_msgs/msg/Vector3", "float64 x\nfloat64 y\nfloat64 z")
        .insert("geometry_msgs/msg/Quaternion", "float64 x 0\nfloat64 y 0\nfloat64 z 0\nfloat64 w 1")
        .insert("geometry_msgs/msg/Transform", "Vector3 translation\nQuaternion rotation")
        .insert(
            "geometry_msgs/msg/TransformStamped",
            "std_msgs/Header header\nstring child_frame_id\nTransform transform",
        )
        .insert("tf2_msgs/msg/TFMessage", "geometry_msgs/TransformStamped[] transforms");
    s
}

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-tf-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        Component::builder(name)
            .domain(Domain::with_dir(7, &self.dir).unwrap())
            .interfaces(interfaces())
            .build()
            .unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-6
}

#[test]
fn what_a_component_tells_another_one_can_ask() {
    let t = TestDomain::new();
    let (mut robot, mut planner) = (t.component("robot"), t.component("planner"));
    let mut tf = planner.tf().unwrap();
    assert_eq!(tf.update().unwrap(), 0);
    assert_eq!(tf.latest("map", "base"), Err(TfError::UnknownFrame("map".into())));

    let mut told = robot.tf_broadcaster().unwrap();
    told.send_static("base", "laser", Transform::from_translation(0.2, 0.0, 0.3)).unwrap();
    // A hundred transforms between two looks of whoever asks: none is lost.
    for step in 0..=100i64 {
        let moved = step as f64 * 0.01;
        told.send(
            "odom",
            "base",
            Time::from_nanoseconds(1_000 * MS + step * 10 * MS),
            Transform::from_xy_yaw(moved, 0.0, 0.0),
        )
        .unwrap();
    }
    assert_eq!(tf.latest("odom", "base").err(), Some(TfError::UnknownFrame("odom".into())), "not looked yet");
    assert_eq!(tf.update().unwrap(), 102);
    assert_eq!(tf.tree().frames(), ["base", "laser", "odom"]);
    // Every one of them is there to interpolate between.
    for step in [0i64, 1, 37, 99] {
        let at = tf.at("odom", "base", Time::from_nanoseconds(1_000 * MS + step * 10 * MS + 5 * MS)).unwrap();
        assert!(near(at.transform.translation[0], step as f64 * 0.01 + 0.005), "step {step}: {at:?}");
        assert!(!at.extrapolated);
    }
    let laser = tf.latest("odom", "laser").unwrap();
    assert_eq!(laser.stamp.nanoseconds(), 2_000 * MS);
    assert!(near(laser.transform.translation[0], 1.2) && near(laser.transform.translation[2], 0.3));
    // A little ahead of the last one: at the speed it had. Too far ahead: not known.
    let ahead = tf.at("odom", "base", Time::from_nanoseconds(2_030 * MS)).unwrap();
    assert!(ahead.extrapolated && near(ahead.transform.translation[0], 1.03), "{ahead:?}");
    assert!(matches!(tf.at("odom", "base", Time::from_nanoseconds(2_100 * MS)), Err(TfError::Extrapolation { .. })));
    tf.tree_mut().set_future_extrapolation(Duration::ZERO);
    assert!(tf.at("odom", "base", Time::from_nanoseconds(2_030 * MS)).is_err(), "turned off, it is the tf of ROS 2");

    // Whoever arrives later still gets what does not move, and of what moves, where it
    // is now (a topic holds its latest value) and what comes from now on.
    let mut late = t.component("late").tf().unwrap();
    late.update().unwrap();
    assert_eq!(late.tree().frames(), ["base", "laser", "odom"]);
    assert_eq!(late.latest("odom", "base").unwrap().stamp.nanoseconds(), 2_000 * MS);
    assert!(
        late.at("odom", "base", Time::from_nanoseconds(1_500 * MS)).is_err(),
        "the past of what moves is not for the late"
    );
    assert!(near(late.latest("base", "laser").unwrap().transform.translation[0], 0.2));
    // A second fixed frame of the same broadcaster does not hide the first one.
    told.send_static("base", "camera", Transform::from_translation(0.0, 0.1, 0.5)).unwrap();
    told.send_static("base", "laser", Transform::from_translation(0.25, 0.0, 0.3)).unwrap();
    let mut later = t.component("later").tf().unwrap();
    later.update().unwrap();
    assert_eq!(later.tree().frames(), ["base", "camera", "laser", "odom"]);
    assert!(near(later.latest("base", "laser").unwrap().transform.translation[0], 0.25), "the last word counts");
    assert!(near(later.latest("laser", "camera").unwrap().transform.translation[1], 0.1));

    // What is not a transform is told, and the rest is taken.
    let mut noise = robot.connect_out_bytes("/tf", "tf2_msgs/msg/TFMessage", crom::Options::default()).unwrap();
    noise.set(&[0, 1, 0, 0, 9, 9]).unwrap();
    told.send("odom", "base", Time::from_nanoseconds(3_000 * MS), Transform::IDENTITY).unwrap();
    assert!(matches!(tf.update(), Err(crom::Error::Message { .. })));
    assert_eq!(tf.latest("odom", "base").unwrap().stamp.nanoseconds(), 3_000 * MS);
}

#[test]
fn a_step_sees_one_tree_from_start_to_end() {
    let t = TestDomain::new();
    let (mut robot, mut planner) = (t.component("robot"), t.component("planner"));
    let mut told = robot.tf_broadcaster().unwrap();
    let mut tf = planner.tf().unwrap();
    told.send("odom", "base", Time::from_nanoseconds(1_000 * MS), Transform::from_translation(1.0, 0.0, 0.0)).unwrap();
    let schedule = Schedule::every(Duration::from_millis(1)).handle_signals(false).max_cycles(3);
    let mut seen = Vec::new();
    planner
        .run(schedule, &mut tf, |ctx, tf| {
            let before = tf.latest("odom", "base").unwrap().stamp.nanoseconds();
            // Told while the step runs: for the next cycle.
            told.send("odom", "base", Time::from_nanoseconds((1_000 + ctx.number() as i64) * MS), Transform::IDENTITY)?;
            let after = tf.latest("odom", "base").unwrap().stamp.nanoseconds();
            seen.push((before, after));
            Ok(())
        })
        .unwrap();
    assert_eq!(seen, [(1_000 * MS, 1_000 * MS), (1_001 * MS, 1_001 * MS), (1_002 * MS, 1_002 * MS)]);
}

#[test]
fn many_components_ask_one_broadcaster() {
    let t = TestDomain::new();
    let mut teller = t.component("teller");
    let mut told = teller.tf_broadcaster().unwrap();
    told.send_static("base", "laser", Transform::from_translation(0.5, 0.0, 0.0)).unwrap();
    // A navigation stack: far more listeners than an output admits by default.
    let mut askers: Vec<_> = (0..24).map(|i| t.component(&format!("asker_{i}"))).collect();
    let mut buffers: Vec<_> = askers.iter_mut().map(|c| c.tf().unwrap()).collect();
    told.send("odom", "base", Time::from_nanoseconds(1_000 * MS), Transform::from_translation(2.0, 0.0, 0.0)).unwrap();
    for tf in &mut buffers {
        tf.update().unwrap();
        assert_eq!(tf.latest("odom", "laser").unwrap().transform.translation[0], 2.5);
    }
    // Past what it admits, the one that does not fit is told why, and the others go on.
    let mut more: Vec<_> = (0..48).map(|i| t.component(&format!("more_{i}"))).collect();
    // Each keeps its buffer: the ones that fit, and the ones that are told they do not.
    let tried: Vec<_> = more.iter_mut().map(|c| c.tf().and_then(|mut tf| tf.update().map(|_| tf))).collect();
    let refused: Vec<String> = tried.iter().filter_map(|t| t.as_ref().err()).map(|e| e.to_string()).collect();
    assert_eq!(refused.len(), 8, "64 fit, of 72");
    assert!(!refused.is_empty());
    assert!(
        refused.iter().all(|why| why.contains("no place for another reader") && why.contains("max_readers")),
        "{refused:?}"
    );
    told.send("odom", "base", Time::from_nanoseconds(1_010 * MS), Transform::from_translation(3.0, 0.0, 0.0)).unwrap();
    for tf in &mut buffers {
        tf.update().unwrap();
        assert_eq!(tf.latest("odom", "laser").unwrap().transform.translation[0], 3.5);
    }
}
