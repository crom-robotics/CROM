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

//! CROM's TF against what tf2 answers (tests/fixtures/tf2_parity.txt, made by
//! tools/tf2_fixtures.py with tf2_geometry_msgs, tf_transformations and tf2).

use crom::{Point, Pose, PoseWithCovariance, Quaternion, TfTree, Time, Transform, Vector3, Wrench};
use std::time::Duration;

const FIXTURES: &str = include_str!("fixtures/tf2_parity.txt");

fn near(got: &[f64], want: &[f64], what: &str) {
    assert_eq!(got.len(), want.len(), "{what}");
    for (g, w) in got.iter().zip(want) {
        assert!((g - w).abs() <= 1e-9 * w.abs().max(1.0), "{what}: {got:?} != {want:?}");
    }
}

// A rotation is the same as its opposite quaternion.
fn near_rotation(got: &[f64], want: &[f64], what: &str) {
    let flipped: Vec<f64> = want.iter().map(|v| -v).collect();
    let close = |w: &[f64]| got.iter().zip(w).all(|(g, w)| (g - w).abs() <= 1e-9);
    assert!(close(want) || close(&flipped), "{what}: {got:?} != {want:?}");
}

fn transform(v: &[f64]) -> Transform {
    Transform { translation: [v[0], v[1], v[2]], rotation: [v[3], v[4], v[5], v[6]] }
}

fn pose(v: &[f64]) -> Pose {
    Pose { position: [v[0], v[1], v[2]], orientation: [v[3], v[4], v[5], v[6]] }
}

fn flat(t: &Transform) -> Vec<f64> {
    t.translation.iter().chain(&t.rotation).copied().collect()
}

fn flat_pose(p: &Pose) -> Vec<f64> {
    p.position.iter().chain(&p.orientation).copied().collect()
}

fn numbers(words: &[&str]) -> Vec<f64> {
    words.iter().map(|w| w.parse().unwrap()).collect()
}

fn three(v: &[f64]) -> [f64; 3] {
    [v[0], v[1], v[2]]
}

// The cases of one kind, as (transform, input, expected).
fn cases(kind: &str) -> Vec<(Vec<f64>, Vec<f64>)> {
    FIXTURES
        .lines()
        .filter(|l| l.split(' ').next() == Some(kind))
        .map(|l| {
            let words: Vec<&str> = l.split(' ').skip(1).collect();
            (numbers(&words[..7]), numbers(&words[7..]))
        })
        .collect()
}

#[test]
fn every_kind_of_message_moves_as_tf2_moves_it() {
    let mut seen = 0;
    for (t, rest) in cases("point") {
        let got = transform(&t) * Point(three(&rest[..3]));
        near(&got.0, &rest[3..], "point");
        // The same as apply, and as the trait.
        near(&transform(&t).apply(three(&rest[..3])), &rest[3..], "apply");
        seen += 1;
    }
    for (t, rest) in cases("vector") {
        near(&(transform(&t) * Vector3(three(&rest[..3]))).0, &rest[3..], "vector");
        near(&transform(&t).rotate(three(&rest[..3])), &rest[3..], "rotate");
        seen += 1;
    }
    for (t, rest) in cases("quaternion") {
        let q = [rest[0], rest[1], rest[2], rest[3]];
        near(&(transform(&t) * Quaternion(q)).0, &rest[4..], "quaternion");
        seen += 1;
    }
    for (t, rest) in cases("pose") {
        let got = transform(&t).transform(&pose(&rest[..7]));
        near(&got.position, &rest[7..10], "pose position");
        near_rotation(&got.orientation, &rest[10..], "pose orientation");
        seen += 1;
    }
    for kind in ["transform", "compose"] {
        for (t, rest) in cases(kind) {
            let got = transform(&t) * transform(&rest[..7]);
            near(&got.translation, &rest[7..10], kind);
            near_rotation(&got.rotation, &rest[10..], kind);
            near(&flat(&got)[..3], &flat(&transform(&t).then(&transform(&rest[..7])))[..3], "then");
            seen += 1;
        }
    }
    for (t, rest) in cases("inverse") {
        let got = transform(&t).inverse();
        near(&got.translation, &rest[..3], "inverse");
        near_rotation(&got.rotation, &rest[3..], "inverse");
        seen += 1;
    }
    for (t, rest) in cases("wrench") {
        let got = transform(&t) * Wrench { force: three(&rest[..3]), torque: three(&rest[3..6]) };
        near(&got.force, &rest[6..9], "force");
        near(&got.torque, &rest[9..12], "torque");
        seen += 1;
    }
    for (t, rest) in cases("pose_cov") {
        let covariance: [f64; 36] = rest[7..43].try_into().unwrap();
        let got = transform(&t) * PoseWithCovariance { pose: pose(&rest[..7]), covariance };
        near(&got.pose.position, &rest[43..46], "pose_cov position");
        near_rotation(&got.pose.orientation, &rest[46..50], "pose_cov orientation");
        near(&got.covariance, &rest[50..], "covariance");
        near(&transform(&t).rotate_covariance(&covariance), &rest[50..], "rotate_covariance");
        seen += 1;
    }
    assert_eq!(seen, 15 * 9, "every case was checked");
}

// The tree of the fixtures, told as tf2 was told.
fn told() -> TfTree {
    let mut tree = TfTree::new();
    for l in FIXTURES.lines().filter(|l| l.starts_with("set ")) {
        let w: Vec<&str> = l.split(' ').collect();
        let stamp: i64 = w[3].parse().unwrap();
        let t = transform(&numbers(&w[4..]));
        assert!(tree.set(w[1], w[2], Time::from_nanoseconds(stamp.max(0)), t, stamp < 0), "{l}");
    }
    tree
}

#[test]
fn stamped_messages_move_by_the_transform_at_their_header_as_tf2_does() {
    let tree = told();
    let mut seen = 0;
    for l in FIXTURES.lines().filter(|l| l.starts_with("stamped_")) {
        let w: Vec<&str> = l.split(' ').collect();
        let (target, frame, stamp) = (w[1], w[2], Time::from_nanoseconds(w[3].parse().unwrap()));
        let v = numbers(&w[4..w.len() - 1]);
        let out_stamp: i64 = w[w.len() - 1].parse().unwrap();
        if w[0] == "stamped_point" {
            let (got, used) = tree.view().transform(&Point(three(&v)), frame, stamp, target).unwrap();
            near(&got.0, &v[3..], l);
            assert_eq!(used.stamp.nanoseconds(), out_stamp, "{l}");
        } else {
            let (got, used) = tree.view().transform(&pose(&v[..7]), frame, stamp, target).unwrap();
            near(&flat_pose(&got)[..3], &v[7..10], l);
            near_rotation(&got.orientation, &v[10..], l);
            assert_eq!(used.stamp.nanoseconds(), out_stamp, "{l}");
        }
        seen += 1;
    }
    assert_eq!(seen, 12);
    // A frame nobody told about, as a lookup says it; never a wait.
    assert!(tree.view().transform(&Point([0.0; 3]), "nowhere", Time::ZERO, "map").is_err());
}

#[test]
fn velocities_are_those_of_tf2_where_tf2_agrees_with_its_documentation() {
    let tree = told();
    let mut seen = 0;
    for l in FIXTURES.lines().filter(|l| l.starts_with("velocity ")) {
        let w: Vec<&str> = l.split(' ').collect();
        let (time, averaging) = (w[3].parse::<i64>().unwrap(), w[4].parse::<u64>().unwrap());
        let v = numbers(&w[5..11]);
        let got = tree
            .view()
            .lookup_velocity(w[1], w[2], Time::from_nanoseconds(time), Duration::from_nanos(averaging))
            .unwrap();
        // Speeds from differences of positions: a few digits are lost to the division.
        for (g, want) in got.linear.iter().chain(&got.angular).zip(&v) {
            assert!((g - want).abs() < 1e-7, "{l}: {got:?}");
        }
        let stamp: i64 = w[11].parse().unwrap();
        assert!(stamp < 0 || got.stamp.nanoseconds() == stamp, "{l}: {got:?}");
        seen += 1;
    }
    assert_eq!(seen, 7);
}
