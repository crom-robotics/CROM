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

//! The generated code against messages serialized by ROS 2 itself (rclpy) and
//! against the generic CDR codec, which is already validated against ROS.

use crom::{Message, Viewable};
use crom_gentest::generated::{geometry_msgs, sensor_msgs, std_msgs};
use crom_idl::cdr::Codec;
use crom_idl::{Registry, ShareDirs};

const FIXTURES: &str = include_str!("../../crates/crom-idl/tests/data/cdr_fixtures.txt");

fn unhex(s: &str) -> Vec<u8> {
    (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
}

#[test]
fn generated_code_matches_ros_for_every_fixture() {
    let mut registry = Registry::new(ShareDirs::from_env());
    let (mut checked, mut skipped) = (0usize, 0usize);
    let mut types = std::collections::BTreeSet::new();
    let mut failures = Vec::new();
    for (n, line) in FIXTURES.lines().enumerate() {
        let mut cols = line.split('\t');
        let (ty, ros) = (cols.next().unwrap(), unhex(cols.next().unwrap()));
        let Some(result) = crom_gentest::check(ty, &ros) else {
            skipped += 1;
            continue;
        };
        let ours = match result {
            Ok(bytes) => bytes,
            Err(e) => {
                failures.push(format!("line {}: {ty}: {e}", n + 1));
                continue;
            }
        };
        // Byte for byte what the generic codec writes for the same message.
        let codec = Codec::new(&mut registry, ty).unwrap();
        let reference = codec.encode(&codec.decode(&ros).unwrap()).unwrap();
        if ours != reference {
            failures.push(format!("line {}: {ty}: differs from the generic codec", n + 1));
            continue;
        }
        // And, alignment padding aside (ROS does not zero it), what ROS wrote.
        if ours.len() > ros.len() || !ours.iter().zip(&ros).all(|(a, b)| a == b || *a == 0) {
            failures.push(format!("line {}: {ty}: differs from ROS", n + 1));
            continue;
        }
        types.insert(ty);
        checked += 1;
    }
    println!("fixtures checked: {checked} over {} types; without generated type: {skipped}", types.len());
    assert!(failures.is_empty(), "{} failures:\n{}", failures.len(), failures.join("\n"));
    assert!(checked >= 700 && types.len() >= 250, "too few: {checked} cases over {} types", types.len());
}

#[test]
fn everything_installed_was_generated_or_explicitly_skipped() {
    println!("generated {} types; skipped {:?}", crom_gentest::GENERATED.len(), crom_gentest::SKIPPED);
    assert!(crom_gentest::GENERATED.len() >= 300, "only {} types", crom_gentest::GENERATED.len());
    // The only reason to skip today is wstring.
    for (name, reason) in crom_gentest::SKIPPED {
        assert!(reason.contains("wstring"), "{name}: {reason}");
    }
    assert!(crom_gentest::SKIPPED.len() <= 3, "{:?}", crom_gentest::SKIPPED);
    // Every generated name dispatches, and garbage is an error rather than a panic.
    for name in crom_gentest::GENERATED {
        let r = crom_gentest::check(name, &[0xff, 0xff]).expect("known type");
        assert!(r.is_err(), "{name} accepted garbage");
    }
    assert!(crom_gentest::check("nowhere/msg/Nothing", &[]).is_none());
}

#[test]
fn defaults_written_in_the_definitions_are_honoured() {
    let q = geometry_msgs::msg::Quaternion::default();
    assert_eq!((q.x, q.y, q.z, q.w), (0.0, 0.0, 0.0, 1.0));
    assert_eq!(std_msgs::msg::String::default().data, "");
    assert_eq!(sensor_msgs::msg::Image::default().data, Vec::<u8>::new());
    // A 36-element array, beyond what `Default` derives for.
    assert_eq!(geometry_msgs::msg::PoseWithCovariance::default().covariance, [0.0; 36]);
}

#[test]
fn constants_and_names() {
    assert_eq!(sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX, -1);
    assert_eq!(sensor_msgs::msg::PointField::FLOAT32, 7);
    assert_eq!(sensor_msgs::msg::Image::TYPE, "sensor_msgs/msg/Image");
    assert!(sensor_msgs::msg::Image::TYPE_HASH.starts_with("RIHS01_"));
    assert_eq!(
        sensor_msgs::msg::Image::TYPE_HASH,
        Registry::new(ShareDirs::from_env()).hash("sensor_msgs/msg/Image").unwrap().to_string()
    );
}

// The generated Image is interchangeable with the hand-written one in `crom::msg`.
#[test]
fn generated_image_equals_the_hand_written_one() {
    let mut hand = crom::msg::sensor::Image::default();
    hand.header.frame_id = "camera".into();
    hand.header.stamp.sec = 12;
    hand.height = 2;
    hand.width = 3;
    hand.encoding = "rgb8".into();
    hand.step = 9;
    hand.data = (0..18).collect();
    let mut bytes = Vec::new();
    hand.encode(&mut bytes).unwrap();

    let generated = sensor_msgs::msg::Image::decode(&bytes).unwrap();
    assert_eq!((generated.header.frame_id.as_str(), generated.header.stamp.sec), ("camera", 12));
    assert_eq!((generated.height, generated.width, generated.step, generated.data.len()), (2, 3, 9, 18));
    let mut again = Vec::new();
    generated.encode(&mut again).unwrap();
    assert_eq!(again, bytes);

    // Its view borrows the pixels and the strings.
    let view = sensor_msgs::msg::Image::view(&bytes).unwrap();
    assert_eq!((view.header.frame_id, view.encoding), ("camera", "rgb8"));
    assert!(bytes.as_ptr_range().contains(&view.data.as_ptr()), "the pixels must not be copied");
    assert_eq!(view.data, &hand.data[..]);
}

#[test]
fn bounds_are_enforced_when_writing() {
    // rcl_interfaces/msg/ParameterDescriptor has bounded sequences (<=1).
    let mut d = crom_gentest::generated::rcl_interfaces::msg::ParameterDescriptor::default();
    d.floating_point_range = vec![Default::default(), Default::default()];
    assert!(d.encode(&mut Vec::new()).is_err(), "two elements in a sequence bounded to one");
    d.floating_point_range.pop();
    assert!(d.encode(&mut Vec::new()).is_ok());
}
