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
    // A read waits a second at most for the discoverer to take a writer that came (5.19); one
    // of no real time on an overloaded machine may take longer: it is waited for here.
    let shm = crom::Domain::with_dir(7, &t.dir).unwrap().shm_dir().to_path_buf();
    assert!(crom_shm::discoverer::settle(&shm, std::time::Duration::from_secs(30)), "the discoverer never took it");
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

// Two activities share the buffer of their component (8.25, case 16): what the fast one takes
// in when its cycles begin, the slow one does not see in the middle of its step, only when
// its next cycle begins. Nothing of the buffer is copied for that.
#[test]
fn each_activity_sees_the_transforms_its_cycle_took_while_another_takes_in_more() {
    use std::sync::atomic::AtomicU64;
    use std::sync::{Arc, Mutex};
    let t = TestDomain::new();
    let (mut robot, mut planner) = (t.component("robot"), t.component("planner"));
    let told = Arc::new(Mutex::new(robot.tf_broadcaster().unwrap()));
    let tf = planner.tf().unwrap().share();
    told.lock().unwrap().send("odom", "base", Time::from_nanoseconds(1_000 * MS), Transform::IDENTITY).unwrap();
    let every = |ms| Schedule::every(Duration::from_millis(ms)).handle_signals(false);
    let fast_steps = Arc::new(AtomicU64::new(0));
    let mut fast = planner.activity("fast", every(1)).unwrap();
    {
        let (told, steps) = (told.clone(), fast_steps.clone());
        fast.step(tf.clone(), move |ctx, tf| {
            // Its own view sees what it took: at least what it told before this cycle.
            let n = steps.fetch_add(1, Ordering::SeqCst) as i64;
            let latest = tf.view(|tf| tf.latest("odom", "base").unwrap().stamp.nanoseconds());
            assert!(n == 0 || latest >= (1_000 + n) * MS - MS, "{n} {latest}");
            let stamp = Time::from_nanoseconds((1_001 + ctx.number() as i64) * MS);
            told.lock().unwrap().send("odom", "base", stamp, Transform::from_translation(1.0, 0.0, 0.0))?;
            Ok(())
        })
        .unwrap();
    }
    let seen = Arc::new(Mutex::new(Vec::new()));
    let mut slow = planner.activity("slow", every(5)).unwrap();
    {
        let (seen, steps) = (seen.clone(), fast_steps.clone());
        slow.step(tf.clone(), move |ctx, tf| {
            let look = || tf.view(|tf| tf.latest("odom", "base").map(|s| s.stamp.nanoseconds()).unwrap_or(0));
            let before = look();
            // Meanwhile the fast activity begins cycles, takes in what it told, and tells more.
            let from = steps.load(Ordering::SeqCst);
            let give_up = std::time::Instant::now() + Duration::from_secs(5);
            while steps.load(Ordering::SeqCst) < from + 3 && std::time::Instant::now() < give_up {
                std::thread::sleep(Duration::from_millis(1));
            }
            seen.lock().unwrap().push((before, look(), steps.load(Ordering::SeqCst) - from));
            if ctx.number() >= 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    }
    crom::run(&[&planner], vec![fast, slow], vec![]).unwrap();
    let seen = seen.lock().unwrap();
    assert!(seen.len() >= 3, "{seen:?}");
    for (before, after, fast_cycles) in seen.iter() {
        assert!(*fast_cycles >= 3, "the fast activity ran meanwhile: {seen:?}");
        assert_eq!(before, after, "still during the step: {seen:?}");
    }
    // Each step of the slow one saw more than the one before: taken in when it began.
    assert!(seen.windows(2).all(|w| w[1].0 > w[0].0), "{seen:?}");
    // Outside the cycles, everything there is.
    assert!(tf.view(|tf| tf.latest("odom", "base").unwrap().stamp.nanoseconds()) >= seen.last().unwrap().1);
}

// The views of a shared buffer, cycle by cycle: by thread, by a step handed over, and by hand.
#[test]
fn a_shared_buffer_gives_each_cycle_its_own_view() {
    use crom::Port;
    let t = TestDomain::new();
    let (mut robot, mut planner) = (t.component("robot"), t.component("planner"));
    let mut told = robot.tf_broadcaster().unwrap();
    let tf = planner.tf().unwrap().share();
    let weak = tf.downgrade();
    let latest =
        |tf: &crom::SharedTf| tf.view(|v| v.latest("odom", "base").map(|s| s.stamp.nanoseconds()).unwrap_or(0));
    let tell = |told: &mut crom::TfBroadcaster, ms: i64| {
        told.send("odom", "base", Time::from_nanoseconds(ms * MS), Transform::IDENTITY).unwrap();
    };
    tell(&mut told, 1_000);
    // A cycle in another thread begins; this one takes in more, outside any cycle.
    let (begun, go_on) = (std::sync::mpsc::channel(), std::sync::mpsc::channel::<()>());
    let other = {
        let mut tf = tf.clone();
        let (begun, go_on) = (begun.0, go_on.1);
        std::thread::spawn(move || {
            tf.prepare_realtime().unwrap();
            tf.begin_cycle(Time::ZERO).unwrap();
            begun.send(latest(&tf)).unwrap();
            go_on.recv().unwrap();
            let still = latest(&tf);
            tf.end_cycle();
            tf.between_cycles();
            (still, latest(&tf))
        })
    };
    assert_eq!(begun.1.recv().unwrap(), 1_000 * MS);
    tell(&mut told, 1_010);
    assert_eq!(tf.update().unwrap(), 1);
    assert_eq!(latest(&tf), 1_010 * MS, "outside cycles, everything");
    // A cycle of this thread, and an update inside it: its view moves with what it took.
    let mut mine = tf.clone();
    tell(&mut told, 1_020);
    mine.begin_cycle(Time::ZERO).unwrap();
    tell(&mut told, 1_030);
    assert_eq!(latest(&tf), 1_020 * MS);
    tf.update().unwrap();
    assert_eq!(latest(&tf), 1_030 * MS, "what it took itself");
    go_on.0.send(()).unwrap();
    assert_eq!(other.join().unwrap(), (1_000 * MS, 1_030 * MS), "still in its step, everything after it");
    // A step made for an activity by this thread (a binding that hands steps over) sees what
    // that activity's cycle took: here none, so everything.
    let activity = planner.activity("handed", Schedule::hz(10.0)).unwrap();
    crom::tf::view_as(Some(activity.owner()));
    tell(&mut told, 1_040);
    tf.update().unwrap();
    assert_eq!(latest(&tf), 1_040 * MS);
    crom::tf::view_as(None);
    assert_eq!(latest(&tf), 1_030 * MS, "back to the cycle of this thread");
    mine.end_cycle();
    assert_eq!(latest(&tf), 1_040 * MS);
    // Changes and transforms told by hand.
    tf.with_tree(|tree| tree.set("odom", "base", Time::from_nanoseconds(1_050 * MS), Transform::IDENTITY, false));
    assert_eq!(latest(&tf), 1_050 * MS);
    assert!(weak.upgrade().is_some() && !weak.is_gone());
    drop((tf, mine));
    assert!(weak.upgrade().is_none() && weak.is_gone());
}

// Hand-written stamped messages, as any generated type is: the component's Tf moves them by
// their CDR (one rule for every type of those messages), as tf2's Buffer::transform.
#[derive(Debug, Clone, PartialEq)]
struct PointStamped {
    sec: i32,
    nanosec: u32,
    frame_id: String,
    point: [f64; 3],
}

impl crom::Message for PointStamped {
    const TYPE: &'static str = "geometry_msgs/msg/PointStamped";
    fn encode(&self, out: &mut Vec<u8>) -> Result<(), crom::MessageError> {
        let mut w = crom::msg::cdr::Writer::new(out);
        w.i32(self.sec);
        w.u32(self.nanosec);
        w.string(&self.frame_id)?;
        for v in self.point {
            w.f64(v);
        }
        Ok(())
    }
    fn decode(bytes: &[u8]) -> Result<Self, crom::MessageError> {
        let mut r = crom::msg::cdr::Reader::new(bytes)?;
        Ok(PointStamped {
            sec: r.i32()?,
            nanosec: r.u32()?,
            frame_id: r.string()?,
            point: [r.f64()?, r.f64()?, r.f64()?],
        })
    }
}

#[derive(Debug, Clone, PartialEq)]
struct TransformStamped {
    frame_id: String,
    child: String,
    translation: [f64; 3],
    rotation: [f64; 4],
}

impl crom::Message for TransformStamped {
    const TYPE: &'static str = "geometry_msgs/msg/TransformStamped";
    fn encode(&self, out: &mut Vec<u8>) -> Result<(), crom::MessageError> {
        let mut w = crom::msg::cdr::Writer::new(out);
        w.i32(0);
        w.u32(0);
        w.string(&self.frame_id)?;
        w.string(&self.child)?;
        for v in self.translation.iter().chain(&self.rotation) {
            w.f64(*v);
        }
        Ok(())
    }
    fn decode(bytes: &[u8]) -> Result<Self, crom::MessageError> {
        let mut r = crom::msg::cdr::Reader::new(bytes)?;
        let (_, _) = (r.i32()?, r.u32()?);
        let (frame_id, child) = (r.string()?, r.string()?);
        let mut v = [0.0; 7];
        for x in &mut v {
            *x = r.f64()?;
        }
        Ok(TransformStamped { frame_id, child, translation: [v[0], v[1], v[2]], rotation: [v[3], v[4], v[5], v[6]] })
    }
}

#[derive(Debug, Clone, PartialEq)]
struct Odd;

impl crom::Message for Odd {
    const TYPE: &'static str = "std_msgs/msg/Empty";
    fn encode(&self, out: &mut Vec<u8>) -> Result<(), crom::MessageError> {
        crom::msg::cdr::Writer::new(out).u8(0);
        Ok(())
    }
    fn decode(_: &[u8]) -> Result<Self, crom::MessageError> {
        Ok(Odd)
    }
}

#[test]
fn the_component_tf_moves_stamped_messages_and_tells_velocities() {
    let t = TestDomain::new();
    let (mut robot, mut planner) = (t.component("robot_s"), t.component("planner_s"));
    let mut tf = planner.tf().unwrap();
    let mut told = robot.tf_broadcaster().unwrap();
    told.send_static("base", "laser", Transform::from_translation(0.2, 0.0, 0.3)).unwrap();
    for step in 0..=10i64 {
        let at = Time::from_nanoseconds(1_000 * MS + step * 100 * MS);
        told.send("odom", "base", at, Transform::from_xy_yaw(step as f64 * 0.1, 0.0, 0.0)).unwrap();
    }
    tf.update().unwrap();
    // A point of the laser at 1.5 s, in odom: moved by the transform of that instant.
    let point = PointStamped { sec: 1, nanosec: 500_000_000, frame_id: "laser".into(), point: [1.0, 0.0, 0.0] };
    let moved = tf.transform(&point, "odom").unwrap();
    assert_eq!(moved.frame_id, "odom");
    assert_eq!((moved.sec, moved.nanosec), (1, 500_000_000), "the instant of the transform used");
    assert!(near(moved.point[0], 1.0 + 0.2 + 0.5) && near(moved.point[2], 0.3), "{moved:?}");
    // Zero: the latest; a TransformStamped keeps its child.
    let pose = TransformStamped {
        frame_id: "base".into(),
        child: "tool".into(),
        translation: [1.0, 0.0, 0.0],
        rotation: [0.0, 0.0, 0.0, 1.0],
    };
    let latest = tf.transform(&pose, "odom").unwrap();
    assert_eq!((latest.frame_id.as_str(), latest.child.as_str()), ("odom", "tool"));
    assert!(near(latest.translation[0], 2.0), "{latest:?}");
    // Not known, not of geometry_msgs: said, nothing made up.
    let lost = PointStamped { frame_id: "moon".into(), ..point.clone() };
    assert_eq!(tf.transform(&lost, "odom"), Err(TfError::UnknownFrame("moon".into())));
    assert!(matches!(tf.transform(&Odd, "odom"), Err(TfError::Message(why)) if why.contains("std_msgs/msg/Empty")));
    // How fast base moves in odom: 1 m/s along x, as from the view.
    let v = tf.lookup_velocity("base", "odom", Time::from_nanoseconds(1_500 * MS), Duration::from_millis(200)).unwrap();
    assert!(near(v.linear[0], 1.0) && near(v.angular[2], 0.0), "{v:?}");
    assert_eq!(
        v,
        tf.view()
            .lookup_velocity("base", "odom", Time::from_nanoseconds(1_500 * MS), Duration::from_millis(200))
            .unwrap()
    );
    // The same from a buffer the cycles share.
    let shared = tf.share();
    assert_eq!(shared.transform(&point, "odom").unwrap(), moved);
    assert!(near(
        shared.lookup_velocity("base", "odom", Time::ZERO, Duration::from_millis(200)).unwrap().linear[0],
        1.0
    ));
}

// A recording played again starts its time anew (D-101): what moved, written before (still
// waiting to be taken in), is of the other time and never enters the tree; nothing is
// interpolated towards it. What does not move stays.
#[test]
fn transforms_written_before_the_time_was_reset_are_not_taken() {
    let t = TestDomain::new();
    let (mut robot, mut listener) = (t.component("robot"), t.component("listener"));
    let mut tf = listener.tf().unwrap();
    let mut told = robot.tf_broadcaster().unwrap();
    let start = 1_000_000 * MS;
    let at = |ms: i64| Time::from_nanoseconds(start + ms * MS);
    let replay = crom::ClockDriver::claim(robot.domain(), crom::ClockSource::Replay, at(0), 0.0).unwrap().unwrap();
    told.send_static("base", "laser", Transform::from_translation(0.2, 0.0, 0.3)).unwrap();
    for ms in [0, 100, 200] {
        replay.set(at(ms), 0.0);
        told.send("odom", "base", at(ms), Transform::from_xy_yaw(ms as f64 / 100.0, 0.0, 0.0)).unwrap();
    }
    tf.update().unwrap();
    assert_eq!(tf.latest("odom", "base").unwrap().stamp, at(200));
    // The last one of the first time, left for the next look.
    replay.set(at(300), 0.0);
    told.send("odom", "base", at(300), Transform::from_xy_yaw(3.0, 0.0, 0.0)).unwrap();
    // Played again from its start: its first transform comes.
    replay.reset(at(0), 0.0);
    told.send("odom", "base", at(0), Transform::from_xy_yaw(0.0, 0.0, 0.0)).unwrap();
    replay.set(at(50), 0.0);
    tf.update().unwrap();
    assert_eq!(tf.latest("odom", "base").unwrap().stamp, at(0), "the one of the other time was taken");
    // Never between it and the one of before: one transform, nothing to go on from.
    assert!(tf.at("odom", "base", at(50)).is_err());
    assert!(near(tf.latest("base", "laser").unwrap().transform.translation[0], 0.2), "what does not move stays");
}
