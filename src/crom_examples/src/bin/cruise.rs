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

//! A component with parameters: `ros2 run crom_examples cruise`.
//!
//! Twice per second it says how fast it is going, on the console and on `/cruise`. How
//! fast is a parameter, `max_speed`, declared with its limits: between 0 and 2 m/s. It
//! can be given when the component starts and changed while it runs:
//!
//!     ros2 run crom_examples cruise --ros-args -p max_speed:=0.5
//!     ros2 param set /cruise max_speed 1.5
//!
//! There is no callback: the step reads the parameter like it reads an input, a change
//! is applied between two steps, and one that breaks what was declared (`max_speed 9`)
//! is refused before it reaches the component.

use crom::msg::ExampleString;
use crom::{Component, ParamOptions, Schedule};

fn main() -> Result<(), crom::Error> {
    let mut component = Component::new("cruise")?;
    let limits = ParamOptions::new().description("How fast to go, in m/s").range(0.0, 2.0);
    let mut max_speed = component.param_with("max_speed", 1.0, limits)?;
    let mut label = component.param("label", String::from("Cruising"))?;
    // Said once, when it starts: nobody changes it afterwards.
    let mut wheels = component.param_with("wheels", 4i64, ParamOptions::new().read_only())?;
    let mut cruise = component.connect_out::<ExampleString>("/cruise")?;
    let mut log = component.logger();
    log.info(&format!("{} wheels, at most {} m/s", wheels.get(), max_speed.get()));

    let schedule = Schedule::hz(2.0).expect("a valid rate");
    let report = component.run(schedule, &mut cruise, |ctx, cruise| {
        if max_speed.updated() {
            log.info(&format!("max_speed is now {} m/s", max_speed.get()));
        }
        // The same value from the start of the step to its end, whatever is asked meanwhile.
        let text = format!("{} at {} m/s", label.get(), max_speed.get());
        println!("Cycle {}: {text}", ctx.cycle());
        cruise.set(&ExampleString::new(text))?;
        Ok(())
    })?;
    println!("Stopped: {} steps", report.steps);
    Ok(())
}
