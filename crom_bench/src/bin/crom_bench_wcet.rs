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

//! The worst case of the primitives of CROM: `ros2 run crom_bench crom_bench_wcet`.
//!
//! A component at 1 kHz times, in every cycle, setting and getting a short string and an
//! image, and how late the cycle started; then the median, the 99th and 99.99th
//! percentiles and the worst:
//!
//!     crom_bench_wcet            10 s, ordinary scheduling
//!     crom_bench_wcet rt 60      60 s, in real time if the system allows it
//!
//! Run it on the machine and kernel of the robot (PREEMPT_RT), with the load it will have.

use crom_bench::wcet::{measure, micros, PER_CYCLE};

fn main() {
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    let realtime = arguments.iter().any(|a| a == "rt");
    let seconds: f64 = arguments.iter().find_map(|a| a.parse().ok()).unwrap_or(10.0);
    println!("1000 Hz for {seconds} s, {PER_CYCLE} of each primitive per cycle...");
    let m = match measure(seconds, realtime) {
        Ok(m) => m,
        Err(e) => {
            eprintln!("crom_bench_wcet: {e}");
            std::process::exit(1);
        }
    };
    match m.realtime {
        Some(priority) => println!("Real time, priority {priority}"),
        None if realtime => println!("Real time is not allowed here (see `ulimit -r` and `ulimit -l`)"),
        None => println!("Ordinary scheduling"),
    }
    println!("{:<26} {:>9} {:>9} {:>9} {:>9} {:>9}", "us", "samples", "p50", "p99", "p99.99", "max");
    for row in &m.rows {
        println!(
            "{:<26} {:>9} {:>9} {:>9} {:>9} {:>9}",
            row.what,
            row.samples,
            micros(row.p50),
            micros(row.p99),
            micros(row.p9999),
            micros(row.max)
        );
    }
    println!("{} cycles over their deadline", m.late_cycles);
}
