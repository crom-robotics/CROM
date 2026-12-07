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

//! The ROS 2 demo client, as a CROM component: `ros2 run crom_examples add_two_ints_client 2 3`.
//!
//! Asks `/add_two_ints` for the sum of two numbers (2 and 3 if none are given) and
//! prints the answer.

use crom::msg::{AddTwoInts, AddTwoIntsRequest};
use crom::Component;
use std::time::{Duration, Instant};

fn main() -> Result<(), crom::Error> {
    let numbers: Vec<i64> = std::env::args().skip(1).filter_map(|a| a.parse().ok()).collect();
    let request = AddTwoIntsRequest { a: *numbers.first().unwrap_or(&2), b: *numbers.get(1).unwrap_or(&3) };

    let mut component = Component::new("add_two_ints_client")?;
    let mut service = component.client::<AddTwoInts>("/add_two_ints")?;
    // A request made while nobody serves is asked to nobody: wait for the server first.
    let deadline = Instant::now() + Duration::from_secs(10);
    while !service.server_ready() {
        if Instant::now() >= deadline {
            eprintln!("add_two_ints_client: no server of /add_two_ints after 10 s");
            std::process::exit(1);
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    match service.call_wait(&request, Duration::from_secs(5))? {
        Some(response) => println!("Result of add_two_ints: {}", response.sum),
        None => {
            eprintln!("add_two_ints_client: no answer after 5 s");
            std::process::exit(1);
        }
    }
    Ok(())
}
