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

//! Where the headers of a type are (D-131), as the definitions of ROS 2 say.

use crom_core::headers::{header_layout, HeaderLayout, FIRST_STAMP_AT, HEADER_TYPE};

#[test]
fn where_the_headers_of_a_type_are_is_known_once_and_agrees_with_a_walk() {
    let mut registry = crom_idl::Registry::new(crom_idl::ShareDirs::from_env());
    if registry.description("sensor_msgs/msg/Image").is_err() {
        eprintln!("the ROS 2 messages are not installed here: not tried");
        return;
    }
    for (ros_type, layout) in [
        ("std_msgs/msg/String", HeaderLayout::Without),
        ("geometry_msgs/msg/Twist", HeaderLayout::Without),
        ("std_msgs/msg/Header", HeaderLayout::First),
        ("sensor_msgs/msg/Image", HeaderLayout::First),
        ("nav_msgs/msg/Odometry", HeaderLayout::First),
        ("tf2_msgs/msg/TFMessage", HeaderLayout::Inside),
        ("visualization_msgs/msg/MarkerArray", HeaderLayout::Inside),
    ] {
        let description = registry.description(ros_type).unwrap();
        assert_eq!(header_layout(&description), layout, "{ros_type}");
        // Where it says the first stamp is, a walk of a message of that type says so too.
        let codec = crom_idl::cdr::Codec::new(&mut registry, ros_type).unwrap();
        let bytes = codec.encode(&codec.zero()).unwrap();
        let walked = codec.find(&bytes, HEADER_TYPE).unwrap();
        match layout {
            HeaderLayout::First => assert_eq!(walked.first(), Some(&FIRST_STAMP_AT), "{ros_type}"),
            HeaderLayout::Without => assert!(walked.is_empty(), "{ros_type}"),
            HeaderLayout::Inside => {}
        }
    }
}
