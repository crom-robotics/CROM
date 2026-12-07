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

//! A component that asks where a frame is: `ros2 run crom_examples tf_listener`.
//!
//! Twice per second it says where `moon` is in `world` right now (two other frames can
//! be given: `tf_listener map base_link`). "Right now" is always a little ahead of the
//! last transform that was told: the answer is then where the frame would be by going
//! on at the speed it had, and it is said so. A lookup never waits: when the transform
//! is not there, the step says why and asks again in its next cycle.

use crom::{Component, Schedule};

fn main() -> Result<(), crom::Error> {
    let frames: Vec<String> = std::env::args().skip(1).filter(|a| !a.starts_with('-')).collect();
    let target = frames.first().map_or("world", String::as_str);
    let source = frames.get(1).map_or("moon", String::as_str);

    let mut component = Component::new("tf_listener")?;
    let mut tf = component.tf()?;
    let schedule = Schedule::hz(2.0).expect("a valid rate");
    component.run(schedule, &mut tf, |ctx, tf| {
        match tf.at(target, source, ctx.now_ns()) {
            Ok(found) => {
                let [x, y, z] = found.transform.translation;
                let how = if found.extrapolated { " (a little ahead of what was told)" } else { "" };
                println!(
                    "Cycle {}: {source} is at ({x:.2}, {y:.2}, {z:.2}) in {target}, turned {:.2} rad{how}",
                    ctx.cycle(),
                    found.transform.yaw()
                );
            }
            Err(why) => println!("Cycle {}: not known yet: {why}", ctx.cycle()),
        }
        Ok(())
    })?;
    Ok(())
}
