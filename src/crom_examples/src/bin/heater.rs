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

//! A component with a life cycle of its own: `ros2 run crom_examples heater`.
//!
//! It starts unconfigured and does nothing until it is told from outside:
//!
//!     crom lifecycle list
//!     crom lifecycle set /heater configure
//!     crom lifecycle set /heater activate
//!     crom lifecycle set /heater deactivate
//!     crom lifecycle set /heater shutdown
//!
//! While it is active it heats, twice per second. It refuses to be cleaned up while it
//! is still hot: the code of a transition can say no.

use crom::{Component, Error, Event, Schedule, State, Transition};

fn main() -> Result<(), Error> {
    let mut component = Component::new("heater")?;
    // What it has to say goes to the console and to /rosout.
    let mut log = component.logger();
    let schedule = Schedule::hz(2.0).expect("a valid rate").start_in(State::Unconfigured);
    let mut temperature = 20.0_f64;
    let mut target = 0.0;
    log.info("Waiting to be configured (crom lifecycle set /heater configure)");
    let report = component.run_managed(schedule.managed(true), (), |event, _| match event {
        Event::Transition(Transition::Configure) => {
            target = 23.0;
            log.info(&format!("Configured: the target is {target:.1} degrees"));
            Ok(())
        }
        Event::Transition(Transition::Activate) => {
            log.info("Activated: heating");
            Ok(())
        }
        Event::Transition(Transition::Deactivate) => {
            log.info("Deactivated: not heating");
            Ok(())
        }
        Event::Transition(Transition::Cleanup) if temperature > 21.0 => {
            log.warn(&format!("Refusing to clean up: still at {temperature:.1} degrees"));
            Err(Error::Io(std::io::Error::other("still hot")))
        }
        Event::Transition(Transition::Cleanup) => {
            target = 0.0;
            log.info("Cleaned up");
            Ok(())
        }
        Event::Transition(Transition::Shutdown) => {
            log.info("Shutting down");
            Ok(())
        }
        Event::Step(ctx) => {
            temperature += (target - temperature) * 0.25;
            println!("Cycle {}: {temperature:.1} degrees", ctx.cycle());
            Ok(())
        }
    })?;
    log.info(&format!("Stopped: {} steps", report.steps));
    Ok(())
}
