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

//! The action client of the ROS 2 tutorials, as a CROM component:
//! `ros2 run crom_examples fibonacci_action_client 10`.
//!
//! Asks `/fibonacci` for the first numbers of the sequence (order 10 if none is given),
//! prints the news while they are computed, and the result. With a second number, it
//! asks the server to stop after that many news: `fibonacci_action_client 30 3`.

use crom::msg::{Fibonacci, FibonacciGoal};
use crom::{Component, GoalStatus};
use std::time::Duration;

fn text(sequence: &[i32]) -> String {
    sequence.iter().map(i32::to_string).collect::<Vec<_>>().join(" ")
}

fn run() -> Result<GoalStatus, crom::Error> {
    let numbers: Vec<i32> = std::env::args().skip(1).filter_map(|a| a.parse().ok()).collect();
    let goal = FibonacciGoal { order: *numbers.first().unwrap_or(&10) };
    let stop_after = numbers.get(1).copied();

    let mut component = Component::new("fibonacci_action_client")?;
    let mut fibonacci = component.action_client::<Fibonacci>("/fibonacci")?;
    println!("Sending goal: order {}", goal.order);
    let outcome = match stop_after {
        // One call: wait for the server, send the goal, hear the news, get the result.
        None => fibonacci.ask(&goal, Duration::from_secs(60), |news| {
            println!("Feedback: {}", text(&news.0.sequence));
        })?,
        // Or send it and look now and then, as the step of a component would.
        Some(count) => {
            while !fibonacci.server_ready() {
                std::thread::sleep(Duration::from_millis(20));
            }
            fibonacci.send(&goal)?;
            let mut heard = 0;
            loop {
                fibonacci.wait(Duration::from_millis(50))?;
                if let Some(news) = fibonacci.feedback()? {
                    println!("Feedback: {}", text(&news.0.sequence));
                    heard += 1;
                    if heard == count {
                        println!("Asking the server to stop");
                        fibonacci.stop()?;
                    }
                }
                if let Some(outcome) = fibonacci.result()? {
                    break outcome;
                }
            }
        }
    };
    let how = match outcome.status {
        GoalStatus::Succeeded => "Result",
        GoalStatus::Canceled => "Canceled, with",
        _ => "Aborted, with",
    };
    println!("{how}: {}", text(&outcome.result.0.sequence));
    Ok(outcome.status)
}

fn main() {
    match run() {
        Ok(status) => std::process::exit(i32::from(status == GoalStatus::Aborted)),
        Err(e) => {
            eprintln!("fibonacci_action_client: {e}");
            std::process::exit(1);
        }
    }
}
