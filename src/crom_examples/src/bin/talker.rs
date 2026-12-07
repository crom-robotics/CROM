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

//! The ROS 2 demo talker, as a CROM component.
//!
//! Publishes `example_interfaces/msg/String` on `/chatter` once per second.
//! With `cromd` and a Zenoh router running, `ros2 run demo_nodes_cpp listener`
//! and `ros2 topic echo /chatter` receive it.

use crom::msg::ExampleString;
use crom::{Component, Rate};

fn main() -> Result<(), crom::Error> {
    let mut component = Component::new("talker")?;
    let mut chatter = component.connect_out::<ExampleString>("/chatter")?;
    let mut rate = Rate::new(1.0);
    let mut count = 0u64;
    loop {
        count += 1;
        let message = ExampleString::new(format!("Hello World: {count}"));
        println!("Publishing: '{}'", message.data);
        chatter.set(&message)?;
        rate.sleep();
    }
}
