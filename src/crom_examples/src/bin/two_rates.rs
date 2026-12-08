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

//! A component with a fast loop and a slow one: `ros2 run crom_examples two_rates`.
//!
//! A controller that plans five times per second, and commands fifty times per second on
//! what a sensor reads a hundred times per second. Two sequences, each in its thread:
//!
//!     fast, 100 Hz:   sensor, controller (its cycles "fast", at 50 Hz)
//!     slow, 5 Hz:     controller (its main cycles)
//!
//! The controller is one component with two kinds of cycles. Its main ones take it through
//! its life cycle; the others follow, each at its own rate.
//!
//!     two_rates          until Ctrl-C
//!     two_rates 10       stop after 10 plans
//!
//! `crom ps` shows `/sensor`, `/controller` and `/controller:fast`, each with its rate.

use crom::{Component, Schedule, Sequence};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

fn main() -> Result<(), crom::Error> {
    let plans: Option<u64> = std::env::args().skip(1).find_map(|a| a.parse().ok()).filter(|n| *n > 0);
    let sensor = Component::new("sensor")?;
    let controller = Component::new("controller")?;
    let (readings, commands) = (AtomicU64::new(0), AtomicU64::new(0));
    let done = AtomicBool::new(false);

    std::thread::scope(|threads| {
        let fast = threads.spawn(|| {
            let mut sequence = Sequence::new();
            sequence.add(&sensor, (), |ctx, ()| {
                readings.fetch_add(1, Ordering::Relaxed);
                if done.load(Ordering::Relaxed) {
                    ctx.stop();
                }
                Ok(())
            })?;
            // The same controller as below, in other cycles: half as often as the sensor.
            sequence
                .add(&controller, (), |_, ()| {
                    commands.fetch_add(1, Ordering::Relaxed);
                    Ok(())
                })?
                .cycle("fast")
                .hz(50.0);
            sequence.run(Schedule::hz(100.0).expect("a valid rate"))
        });

        let mut sequence = Sequence::new();
        sequence.add(&controller, (), |ctx, ()| {
            println!(
                "Plan {}: {} commands on {} readings so far",
                ctx.cycle(),
                commands.load(Ordering::Relaxed),
                readings.load(Ordering::Relaxed)
            );
            if plans.is_some_and(|plans| ctx.cycle() >= plans) {
                ctx.stop();
            }
            Ok(())
        })?;
        let slow = sequence.run(Schedule::hz(5.0).expect("a valid rate"));
        // Whatever ended the slow loop ends the fast one.
        done.store(true, Ordering::Relaxed);
        let fast = fast.join().expect("the fast loop does not panic")?;
        let slow = slow?;
        println!(
            "Stopped: {} plans, {} commands on {} readings",
            slow.whole.steps, fast.stages[1].1.steps, fast.stages[0].1.steps
        );
        Ok(())
    })
}
