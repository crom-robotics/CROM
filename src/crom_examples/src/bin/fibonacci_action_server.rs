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
//! There is no callback and no thread per goal: five times per second the step looks at
//! the goals that were asked for, moves the ones it pursues one number forward, and
//! stops the ones that were asked to stop.

use crom::msg::{Fibonacci, FibonacciFeedback, FibonacciResult, FibonacciSequence};
use crom::{Component, GoalId, Schedule};

// The largest order whose numbers fit in the message.
const MAX_ORDER: i32 = 45;

fn main() -> Result<(), crom::Error> {
    let mut component = Component::new("fibonacci_action_server")?;
    let mut fibonacci = component.serve_action::<Fibonacci>("/fibonacci")?;
    let mut log = component.logger();
    log.info("Ready to compute Fibonacci sequences");
    // The goals being pursued: how long each sequence has to get, and how far it is.
    let mut goals: Vec<(GoalId, usize, Vec<i32>)> = Vec::new();

    let schedule = Schedule::hz(5.0).expect("a valid rate");
    component.run(schedule, &mut fibonacci, |_, fibonacci| {
        while let Some((id, goal)) = fibonacci.take_goal()? {
            if (0..=MAX_ORDER).contains(&goal.order) {
                log.info(&format!("Accepted a goal: order {}", goal.order));
                fibonacci.accept(id)?;
                goals.push((id, goal.order as usize + 2, vec![0, 1]));
            } else {
                log.warn(&format!("Rejected a goal: order {} is not between 0 and {MAX_ORDER}", goal.order));
                fibonacci.reject(id)?;
            }
        }
        let mut ended = Vec::new();
        for (id, length, sequence) in &mut goals {
            let so_far = FibonacciSequence { sequence: sequence.clone() };
            if fibonacci.cancel_requested(*id)? {
                log.info(&format!("Goal canceled after {} numbers", sequence.len()));
                fibonacci.canceled(*id, &FibonacciResult(so_far))?;
                ended.push(*id);
            } else if sequence.len() >= *length {
                log.info("Goal succeeded");
                fibonacci.succeed(*id, &FibonacciResult(so_far))?;
                ended.push(*id);
            } else {
                sequence.push(sequence[sequence.len() - 1] + sequence[sequence.len() - 2]);
                fibonacci.feedback(*id, &FibonacciFeedback(FibonacciSequence { sequence: sequence.clone() }))?;
            }
        }
        goals.retain(|(id, _, _)| !ended.contains(id));
        Ok(())
    })?;
    Ok(())
}
