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
use std::time::Duration;

fn run() -> Result<(), crom::Error> {
    let numbers: Vec<i64> = std::env::args().skip(1).filter_map(|a| a.parse().ok()).collect();
    let request = AddTwoIntsRequest { a: *numbers.first().unwrap_or(&2), b: *numbers.get(1).unwrap_or(&3) };

    let mut component = Component::new("add_two_ints_client")?;
    let mut service = component.client::<AddTwoInts>("/add_two_ints")?;
    // One call: wait for the server, ask, and get the answer.
    let response = service.ask(&request, Duration::from_secs(10))?;
    println!("Result of add_two_ints: {}", response.sum);
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("add_two_ints_client: {e}");
        std::process::exit(1);
    }
}
