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
        (cycle.period, cycle.deadline, cycle.realtime),
        (Duration::from_millis(20), Duration::from_millis(10), true)
    );
    assert_eq!(cycle.budget, Some(Duration::from_millis(2)));
    let scan = &pilot.ports["inputs"]["/scan"];
    assert_eq!((scan.max_age, scan.integrity), (Some(Duration::from_millis(100)), true));
    let cmd = &pilot.ports["outputs"]["/cmd_vel"];
    assert!(cmd.fixed && cmd.integrity && cmd.bytes == Some(1024));
}
