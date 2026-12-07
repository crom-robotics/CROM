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

//! A component that tells where frames are: `ros2 run crom_examples tf_broadcaster`.
//!
//! A planet goes round the origin of `world`, once every twelve seconds or so, and a
//! moon hangs half a metre from it. Twenty times per second the step tells where the
//! planet is, on `/tf`; where the moon is with respect to the planet never changes, and
//! is told once, on `/tf_static`. `tf_listener` asks where the moon is, and so can
//! `ros2 run tf2_ros tf2_echo world moon`.

use crom::{Component, Schedule, Transform};

fn main() -> Result<(), crom::Error> {
    let mut component = Component::new("tf_broadcaster")?;
    let mut tf = component.tf_broadcaster()?;
    tf.send_static("planet", "moon", Transform::from_translation(0.5, 0.0, 0.0))?;
    let mut log = component.logger();
    log.info("Telling where the planet and its moon are");

    let schedule = Schedule::hz(20.0).expect("a valid rate");
    let start = crom::monotonic_now_ns();
    component.run(schedule, (), |ctx, _| {
        // Half a radian per second, two metres from the origin, looking where it goes.
        let angle = 0.5 * (crom::monotonic_now_ns() - start) as f64 / 1e9;
        let planet = Transform::from_xy_yaw(2.0 * angle.cos(), 2.0 * angle.sin(), angle + std::f64::consts::FRAC_PI_2);
        tf.send("world", "planet", ctx.now_ns(), planet)
    })?;
    Ok(())
}
