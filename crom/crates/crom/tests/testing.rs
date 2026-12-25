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

//! The kit for testing what uses CROM (D-125 Ext-7), used as an extension would use it.

use crom::testing::{wait_until, FakeDaemon, TestDomain};
use std::time::Duration;

#[test]
fn each_test_domain_is_its_own_and_goes_when_dropped() {
    let (a, b) = (TestDomain::new(), TestDomain::new());
    assert_ne!(a.dir, b.dir);
    let domain = a.domain();
    assert!(a.dir.is_dir(), "made private, so it exists");
    assert_eq!(domain.shm_dir(), a.dir.as_path());
    let dir = a.dir.clone();
    drop(a);
    assert!(!dir.exists(), "removed when dropped");
}

// Kept, its directory stays for whoever takes it, and nothing of it is forgotten (LeakSanitizer).
#[test]
fn a_kept_test_domain_leaves_its_directory_to_whoever_keeps_it() {
    let t = TestDomain::new();
    let (expected, id) = (t.dir.clone(), t.id);
    let (dir, number) = t.keep();
    assert_eq!((dir.as_path(), number), (expected.as_path(), id));
    assert!(dir.is_dir(), "made and not removed");
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn a_fake_daemon_is_found_by_what_needs_one() {
    let t = TestDomain::new();
    let domain = t.domain();
    assert!(!crom::daemon::held(&domain));
    let pin = crom::clock::Pin::Sim;
    assert!(crom::clock::pin(&domain, &pin).is_err(), "no daemon yet");
    {
        let _daemon = FakeDaemon::of(&domain);
        assert!(crom::daemon::held(&domain));
        crom::clock::pin(&domain, &pin).unwrap();
        assert_eq!(crom::clock::pinned(&domain), Some(pin));
    }
    assert!(!crom::daemon::held(&domain), "let go when dropped");
}

#[test]
fn a_wait_says_what_it_waited_for() {
    let mut n = 0;
    wait_until(
        || {
            n += 1;
            n > 3
        },
        "three looks",
        Duration::from_secs(2),
    );
    let gave_up = std::panic::catch_unwind(|| wait_until(|| false, "the impossible", Duration::from_millis(50)));
    let said = gave_up.unwrap_err();
    let said = said.downcast_ref::<String>().cloned().unwrap_or_default();
    assert!(said.contains("waiting for the impossible"), "{said}");
}
