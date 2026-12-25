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

//! The first real-time cycle is on time: what a cycle does once is done before its first
//! period, not inside it (§8.22).

use crom::{Component, Domain, Realtime, Schedule, Sequence};
use crom_idl::MemorySource;
use std::sync::Mutex;
use std::time::Duration;

fn component(dir: &str, name: &str) -> Component<MemorySource> {
    let mut source = MemorySource::new();
    source
        .insert("std_msgs/msg/String", "string data")
        .insert("tf2_msgs/msg/TFMessage", "geometry_msgs/TransformStamped[] transforms")
        .insert(
            "geometry_msgs/msg/TransformStamped",
            "std_msgs/Header header\nstring child_frame_id\nTransform transform",
        )
        .insert("geometry_msgs/msg/Transform", "Vector3 translation\nQuaternion rotation")
        .insert("geometry_msgs/msg/Vector3", "float64 x\nfloat64 y\nfloat64 z")
        .insert("geometry_msgs/msg/Quaternion", "float64 x 0\nfloat64 y 0\nfloat64 z 0\nfloat64 w 1")
        .insert("std_msgs/msg/Header", "builtin_interfaces/Time stamp\nstring frame_id")
        .insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec");
    let domain = Domain::with_dir(7, std::path::Path::new(dir)).unwrap();
    Component::builder(name).domain(domain).interfaces(source).build().unwrap()
}

// A chain of real-time stages, each with the transforms of its component, that a backlog
// waits for when it starts (as when the components are activated): the first cycle takes it
// in before its period, and is no later than the others.
#[test]
fn the_first_cycle_of_a_real_time_chain_is_on_time() {
    let dir = format!("/dev/shm/crom-first-cycle-{}", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut tellers: Vec<_> = (0..3).map(|i| component(&dir, &format!("teller{i}"))).collect();
    let mut tf_outs: Vec<_> = tellers.iter_mut().map(|c| c.tf_broadcaster().unwrap()).collect();
    let mut stages: Vec<_> = (0..10).map(|i| component(&dir, &format!("stage{i}"))).collect();
    let mut tfs: Vec<_> = stages.iter_mut().map(|c| c.tf().unwrap()).collect();
    // A backlog of transforms waits for the first cycle: all three histories, full.
    for k in 0..100 {
        let at = crom::Time::from_nanoseconds(1_000_000_000 + k * 1_000_000);
        for (i, out) in tf_outs.iter_mut().enumerate() {
            let pose = crom::Transform::from_xy_yaw(0.0, 0.0, 0.0);
            out.send(&format!("frame{i}"), &format!("child{i}"), at, pose).unwrap();
        }
    }
    let late: Vec<Mutex<Vec<Duration>>> = (0..10).map(|_| Mutex::new(Vec::new())).collect();
    let mut sequence = Sequence::new();
    for ((stage, tf), late) in stages.iter().zip(tfs.iter_mut()).zip(&late) {
        sequence
            .add(stage, tf, move |ctx, _tf| {
                late.lock().unwrap().push(ctx.late());
                Ok(())
            })
            .unwrap();
    }
    let schedule =
        Schedule::every(Duration::from_millis(5)).realtime(Realtime::IfPermitted).handle_signals(false).max_cycles(40);
    let report = sequence.run(schedule).unwrap();
    assert_eq!(report.whole.steps, 40);
    // The last stage: what every stage before it took in its first cycle is its lateness.
    let last = late[9].lock().unwrap();
    let steady = last[1..].iter().max().copied().unwrap_or_default();
    println!("the last stage: first cycle {:?} late, then at most {steady:?}", last[0]);
    assert!(
        last[0] <= steady.max(Duration::from_millis(1)) * 2,
        "the first cycle came late: {:?}, then at most {steady:?}",
        last[0]
    );
    drop(tf_outs);
    let _ = std::fs::remove_dir_all(&dir);
}
