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
use crom::{ActionEvent, Component, GoalStatus};
use std::time::{Duration, Instant};

fn text(sequence: &[i32]) -> String {
    sequence.iter().map(i32::to_string).collect::<Vec<_>>().join(" ")
}

fn main() -> Result<(), crom::Error> {
    let numbers: Vec<i32> = std::env::args().skip(1).filter_map(|a| a.parse().ok()).collect();
    let order = *numbers.first().unwrap_or(&10);
    let stop_after = numbers.get(1).copied();

    let mut component = Component::new("fibonacci_action_client")?;
    let mut fibonacci = component.action_client::<Fibonacci>("/fibonacci")?;
    // A goal sent while nobody serves is asked of nobody: wait for the server first.
    let deadline = Instant::now() + Duration::from_secs(10);
    while !fibonacci.server_ready() {
        if Instant::now() >= deadline {
            eprintln!("fibonacci_action_client: no server of /fibonacci after 10 s");
            std::process::exit(1);
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    let goal = fibonacci.send_goal(&FibonacciGoal { order })?;
    println!("Sending goal: order {order}");
    let mut news = 0;
    loop {
        // This program has nothing else to do: it waits. A component with a step looks
        // at what happened to its goals in each cycle instead.
        fibonacci.wait(Duration::from_millis(100))?;
        while let Some(event) = fibonacci.take()? {
            match event {
                ActionEvent::Accepted(_) => println!("Goal accepted"),
                ActionEvent::Rejected(_) => {
                    println!("Goal rejected");
                    std::process::exit(1);
                }
                ActionEvent::Feedback(_, feedback) => {
                    println!("Feedback: {}", text(&feedback.0.sequence));
                    news += 1;
                    if stop_after == Some(news) {
                        println!("Asking the server to stop");
                        fibonacci.cancel(goal)?;
                    }
                }
                ActionEvent::Finished(_, status, result) => {
                    let how = match status {
                        GoalStatus::Succeeded => "Result",
                        GoalStatus::Canceled => "Canceled, with",
                        _ => "Aborted, with",
                    };
                    println!("{how}: {}", text(&result.0.sequence));
                    std::process::exit(i32::from(status == GoalStatus::Aborted));
                }
            }
        }
    }
}
