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

//! A description of every version (`--crom-describe`) is read by every version after it
//! (D-114): the file of each version is kept in `tests/formats/describe/v<n>.yaml`.

use std::time::Duration;

#[test]
fn a_description_of_version_1_is_read() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/formats/describe/v1.yaml");
    let text = std::fs::read_to_string(&path).expect("a kept format is never removed");
    let cs = crom_cli::check::read(&text, "v1.yaml").unwrap();
    let pilot = &cs[0];
    assert_eq!(pilot.fqn, "/pilot");
    let cycle = &pilot.cycles[0];
    assert_eq!(
        (cycle.period(), cycle.deadline(), cycle.contract.executor.policy),
        (Some(Duration::from_millis(20)), Some(Duration::from_millis(10)), crom::contract::Policy::Try)
    );
    assert_eq!(cycle.contract.budget, Some(Duration::from_millis(2)));
    let scan = &pilot.ports["inputs"]["/scan"];
    assert_eq!((scan.max_age, scan.integrity), (Some(Duration::from_millis(100)), true));
    let cmd = &pilot.ports["outputs"]["/cmd_vel"];
    assert!(cmd.fixed && cmd.integrity && cmd.bytes == Some(1024));
}

#[test]
fn a_description_of_version_2_is_read() {
    use crom::contract::{Arrival, Policy, Source};
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/formats/describe/v2.yaml");
    let text = std::fs::read_to_string(&path).expect("a kept format is never removed");
    let cs = crom_cli::check::read(&text, "v2.yaml").unwrap();
    let pilot = &cs[0];
    let main = &pilot.cycles[0].contract;
    assert_eq!(main.arrival, Arrival::Periodic { period: Duration::from_millis(20) });
    assert_eq!(
        (main.executor.policy, main.executor.priority, main.executor.cpus.clone()),
        (Policy::Required, Some(70), vec![1])
    );
    let listen = &pilot.cycles[1].contract;
    assert_eq!(
        listen.arrival,
        Arrival::Sporadic { min_gap: Some(Duration::from_millis(25)), sources: vec![Source::Data] }
    );
    assert_eq!(listen.locks[0].max_hold, Some(Duration::from_micros(300)));
    assert!(listen.locks[1].open && listen.locks[1].max_hold.is_none());
}

#[test]
fn a_description_of_version_3_is_read() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/formats/describe/v3.yaml");
    let text = std::fs::read_to_string(&path).expect("a kept format is never removed");
    let cs = crom_cli::check::read(&text, "v3.yaml").unwrap();
    let system = &cs[0];
    let holds: Vec<Option<Duration>> = system.cycles.iter().map(|y| y.contract.locks[0].max_hold).collect();
    assert_eq!(holds, [Some(Duration::from_micros(100)), Some(Duration::ZERO)]);
    assert_eq!(system.transitions.len(), 1);
    assert_eq!(system.transitions[0].max_hold, Some(Duration::from_micros(200)));
}
