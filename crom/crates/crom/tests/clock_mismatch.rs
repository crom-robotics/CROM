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

//! A component that asks for a clock (`CROM_CLOCK`) the daemon of its domain does not keep
//! is told. A test binary of its own: it changes the environment of the process.

use crom::daemon::{clock_mismatch, running_clock};
use crom::Domain;
use crom_shm::FileLock;
use std::path::PathBuf;

#[test]
fn a_component_that_asks_for_another_clock_than_the_daemons_is_told() {
    let dir = PathBuf::from(format!("/dev/shm/crom-clock-mismatch-test-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let domain = Domain::with_dir(9, &dir).unwrap();
    domain.ensure_private().unwrap();
    std::env::remove_var("CROM_CLOCK");

    // No daemon: nothing to compare with.
    std::fs::write(domain.daemon_clock(), "system\n").unwrap();
    assert_eq!(running_clock(&domain), None, "a file left behind is no daemon");
    std::env::set_var("CROM_CLOCK", "sim");
    assert_eq!(clock_mismatch(&domain), None);

    // A daemon that keeps the system clock, held as cromd holds it.
    let held = FileLock::try_acquire(&domain.daemon_lock()).unwrap().expect("the lock");
    assert_eq!(running_clock(&domain).as_deref(), Some("system"));
    let said = clock_mismatch(&domain).expect("told");
    assert!(said.contains("CROM_CLOCK=sim") && said.contains("keeps the system clock"), "{said}");
    assert!(said.contains("domain 9"), "{said}");
    // The same clock, or none asked for: nothing to say.
    std::env::set_var("CROM_CLOCK", "system");
    assert_eq!(clock_mismatch(&domain), None);
    std::env::remove_var("CROM_CLOCK");
    assert_eq!(clock_mismatch(&domain), None);
    std::env::set_var("CROM_CLOCK", "");
    assert_eq!(clock_mismatch(&domain), None);
    // A daemon of an older CROM says nothing: nothing to compare with.
    std::fs::remove_file(domain.daemon_clock()).unwrap();
    std::env::set_var("CROM_CLOCK", "sim");
    assert_eq!(clock_mismatch(&domain), None);
    drop(held);
    std::env::remove_var("CROM_CLOCK");
    let _ = std::fs::remove_dir_all(&dir);
}
