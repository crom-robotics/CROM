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

//! What the check of a message costs (D-185): the gateway makes one for every message it
//! sends to another machine and verifies one for every message it receives. Measured, not
//! judged: `cargo test --release -p crom-shm --test check_cost -- --ignored --nocapture`.

use crom_shm::integrity::{topic_id, Check};
use std::time::Instant;

#[test]
#[ignore = "a measurement: run in release, by hand"]
fn what_the_check_of_a_message_costs() {
    let id = topic_id("/scan", &[7; 32]);
    for size in [64usize, 1024, 16 << 10, 48 << 10, 1 << 20] {
        let bytes: Vec<u8> = (0..size).map(|i| (i * 31 % 251) as u8).collect();
        let rounds = (64 << 20) / size.max(1024);
        let mut sink = 0u64;
        // Warm, then timed: one check made and one verified per message, as two gateways do.
        for round in 0..rounds.min(1000) {
            sink ^= Check::of(id, round as u64, 1, &bytes).word();
        }
        let start = Instant::now();
        for round in 0..rounds {
            let check = Check::of(id, round as u64, 1, &bytes);
            sink ^= check.word()
                ^ u64::from(check.verify(id, round as u64, 1, &bytes) == crom_shm::integrity::Verdict::Good);
        }
        let per = start.elapsed().as_secs_f64() * 1e6 / rounds as f64;
        println!(
            "{size:>8} bytes: {per:8.2} us per message (made and verified), {:.2} GB/s ({sink:x})",
            2.0 * size as f64 / per / 1e3
        );
    }
}
