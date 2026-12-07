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

//! The action of the ROS 2 tutorials, served by a CROM component:
//! `ros2 run crom_examples fibonacci_action_server`.
//!
//! Serves `example_interfaces/action/Fibonacci` on `/fibonacci`: asked for an order, it
//! computes that many numbers of the sequence, one per cycle, and tells each as news.
//! There is no callback and no thread: five times per second the step asks for the goal
//! to work on, moves it one number forward, and says how it is going or how it ended.

use crom::msg::{Fibonacci, FibonacciFeedback, FibonacciResult, FibonacciSequence};
use crom::{Component, Schedule};

fn main() -> Result<(), crom::Error> {
    let mut component = Component::new("fibonacci_action_server")?;
    let mut fibonacci = component.serve_action::<Fibonacci>("/fibonacci")?;
    // The orders whose numbers fit in the message: the others never reach the step.
    fibonacci.accept_if(|goal| (0..=45).contains(&goal.order));
    let mut log = component.logger();
    log.info("Ready to compute Fibonacci sequences");
    let mut sequence = Vec::new();

    let schedule = Schedule::hz(5.0).expect("a valid rate");
    component.run(schedule, &mut fibonacci, |_, fibonacci| {
        let Some(goal) = fibonacci.goal()? else { return Ok(()) };
        let length = goal.order as usize + 2;
        if fibonacci.started() {
            log.info(&format!("Working on a goal: order {}", length - 2));
            sequence = vec![0, 1];
        }
        let so_far = FibonacciSequence { sequence: sequence.clone() };
        if fibonacci.stop_requested()? {
            log.info(&format!("Stopped after {} numbers", sequence.len()));
            fibonacci.canceled(&FibonacciResult(so_far))
        } else if sequence.len() >= length {
            log.info("Goal reached");
            fibonacci.succeed(&FibonacciResult(so_far))
        } else {
            sequence.push(sequence[sequence.len() - 1] + sequence[sequence.len() - 2]);
            fibonacci.feedback(&FibonacciFeedback(FibonacciSequence { sequence: sequence.clone() }))
        }
    })?;
    Ok(())
}
