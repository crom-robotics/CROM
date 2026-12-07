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

//! The ROS 2 demo service, served by a CROM component: `ros2 run crom_examples add_two_ints_server`.
//!
//! Serves `example_interfaces/srv/AddTwoInts` on `/add_two_ints`. There is no callback:
//! a hundred times per second the step looks at the requests that arrived and answers them.

use crom::msg::{AddTwoInts, AddTwoIntsResponse};
use crom::{Component, Schedule};

fn main() -> Result<(), crom::Error> {
    let mut component = Component::new("add_two_ints_server")?;
    let mut service = component.serve::<AddTwoInts>("/add_two_ints")?;
    let mut log = component.logger();
    log.info("Ready to add two ints");
    let schedule = Schedule::hz(100.0).expect("a valid rate");
    component.run(schedule, &mut service, |_, service| {
        service.serve(|request| {
            log.info(&format!("Incoming request a: {} b: {}", request.a, request.b));
            AddTwoIntsResponse { sum: request.a.wrapping_add(request.b) }
        })?;
        Ok(())
    })?;
    Ok(())
}
