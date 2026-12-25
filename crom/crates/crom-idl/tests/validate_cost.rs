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

//! What the core's check of a sample costs (D-166: a bytes input with a freshness contract),
//! on typical types read from the ROS 2 definitions installed. A measure, run on demand:
//! `cargo test --release -p crom-idl --test validate_cost -- --ignored --nocapture`.

use crom_idl::cdr::{Codec, Value};
use crom_idl::{Registry, ShareDirs};
use std::time::Instant;

fn time(id: &str, codec: &Codec, bytes: &[u8]) {
    assert_eq!(codec.validate(bytes), Ok(()), "{id}");
    let rounds = (20_000_000 / bytes.len().max(64)).clamp(200, 200_000);
    let per = |f: &dyn Fn() -> bool| {
        let start = Instant::now();
        for _ in 0..rounds {
            assert!(std::hint::black_box(f()));
        }
        start.elapsed().as_nanos() as f64 / rounds as f64
    };
    let validate = per(&|| codec.validate(std::hint::black_box(bytes)).is_ok());
    let decode = per(&|| codec.decode(std::hint::black_box(bytes)).is_ok());
    println!("{id:<28} {:>9} bytes  validate {validate:>10.0} ns  decode {decode:>10.0} ns", bytes.len());
}

#[test]
#[ignore = "a measure, with ROS 2 sourced: run on demand in release"]
fn what_checking_a_sample_costs() {
    let mut registry = Registry::new(ShareDirs::from_env());
    let string = Codec::new(&mut registry, "std_msgs/msg/String").expect("ROS 2 sourced");
    let bytes = string.encode(&Value::Struct(vec![Value::String("hello world 1234".into())])).unwrap();
    time("std_msgs/String", &string, &bytes);

    let scan = Codec::new(&mut registry, "sensor_msgs/msg/LaserScan").unwrap();
    let mut value = scan.zero();
    if let Value::Struct(fields) = &mut value {
        // header, the angles and times, then ranges and intensities: 720 readings each.
        if let Value::Struct(header) = &mut fields[0] {
            header[1] = Value::String("base_laser".into());
        }
        fields[8] = Value::List((0..720).map(|i| Value::F32(i as f32 * 0.01)).collect());
        fields[9] = Value::List((0..720).map(|_| Value::F32(1.0)).collect());
    }
    let bytes = scan.encode(&value).unwrap();
    time("sensor_msgs/LaserScan 720", &scan, &bytes);

    let cloud = Codec::new(&mut registry, "sensor_msgs/msg/PointCloud2").unwrap();
    let field = |name: &str, offset: u32| {
        Value::Struct(vec![Value::String(name.into()), Value::U32(offset), Value::U8(7), Value::U32(1)])
    };
    let mut value = cloud.zero();
    if let Value::Struct(fields) = &mut value {
        // 640 x 480 points of x, y, z, intensity (16 bytes each).
        fields[1] = Value::U32(480);
        fields[2] = Value::U32(640);
        fields[3] = Value::List(vec![field("x", 0), field("y", 4), field("z", 8), field("intensity", 12)]);
        fields[5] = Value::U32(16);
        fields[6] = Value::U32(16 * 640);
        fields[7] = Value::Bytes(vec![0; 16 * 640 * 480]);
    }
    let bytes = cloud.encode(&value).unwrap();
    time("sensor_msgs/PointCloud2 VGA", &cloud, &bytes);
}
