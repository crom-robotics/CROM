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

//! The leases of the tools that look outside (D-191): held while kept, worth nothing once
//! their process is gone, and swept.

use crom::daemon::{looked_within, observers, Observing};
use crom::testing::TestDomain;
use std::process::{Command, Stdio};
use std::time::Duration;

// No daemon is started by these tests: the leases alone are looked at.
fn no_autostart() {
    std::env::set_var("CROM_AUTOSTART", "0");
}

#[test]
fn start_starts_no_daemon_when_autostart_is_off() {
    no_autostart();
    let t = TestDomain::new();
    let observing = Observing::start(&t.domain());
    assert!(!observing.started());
    assert_eq!(observers(&t.domain()).into_iter().collect::<Vec<_>>(), [std::process::id()]);
}

fn leases(t: &TestDomain) -> usize {
    std::fs::read_dir(t.domain().observers_dir()).map_or(0, Iterator::count)
}

#[test]
fn a_lease_lives_while_it_is_kept_and_each_is_its_own() {
    no_autostart();
    let t = TestDomain::new();
    let me = std::process::id();
    let first = Observing::keep(&t.domain());
    assert!(!first.started(), "keep never starts a daemon");
    let second = Observing::keep(&t.domain());
    assert_eq!(observers(&t.domain()).into_iter().collect::<Vec<_>>(), [me]);
    assert_eq!(leases(&t), 2);
    drop(first);
    assert_eq!(observers(&t.domain()).into_iter().collect::<Vec<_>>(), [me], "the second still looks");
    drop(second);
    assert!(observers(&t.domain()).is_empty());
    assert_eq!(leases(&t), 0);
}

#[test]
fn a_lease_whose_process_is_gone_keeps_nothing_and_is_swept() {
    no_autostart();
    let t = TestDomain::new();
    let dir = t.domain().observers_dir();
    let _ = Observing::keep(&t.domain());
    // A process that runs, with its lease; one that is gone; a name that is no lease.
    let mut child = Command::new("/bin/sh").args(["-c", "read x; exit 0"]).stdin(Stdio::piped()).spawn().unwrap();
    let live = crom_shm::Identity::of(child.id()).unwrap();
    std::fs::write(dir.join(format!("{}-{}-0", live.pid, live.start)), b"").unwrap();
    std::fs::write(dir.join(format!("{}-{}-0", live.pid, live.start + 1)), b"").unwrap();
    std::fs::write(dir.join("not-a-lease"), b"").unwrap();
    assert_eq!(observers(&t.domain()).into_iter().collect::<Vec<_>>(), [live.pid]);
    assert_eq!(crom::sweep::domain(&t.domain()).others, 2);
    assert_eq!(leases(&t), 1);
    // Killed: its lease is nobody's.
    child.kill().unwrap();
    child.wait().unwrap();
    assert!(observers(&t.domain()).is_empty());
    assert_eq!(crom::sweep::domain(&t.domain()).others, 1);
    assert_eq!(leases(&t), 0);
}

#[test]
fn a_watch_looks_outside_while_it_lives_and_an_answer_while_it_is_made() {
    no_autostart();
    let t = TestDomain::new();
    let watch = crom::system::Watch::new(&t.domain()).unwrap();
    assert_eq!(observers(&t.domain()).into_iter().collect::<Vec<_>>(), [std::process::id()]);
    drop(watch);
    assert!(observers(&t.domain()).is_empty());
    crom::system::answer(&t.domain(), "ps", None).unwrap();
    assert_eq!(leases(&t), 0, "given back once answered");
    assert!(crom::system::looks_outside("ps") && crom::system::looks_outside("topic list"));
    assert!(!crom::system::looks_outside("audit") && !crom::system::looks_outside("blackbox"));
}

#[test]
fn a_short_look_is_seen_for_a_while_after_it() {
    // A command shorter than the daemon's look: the daemon still sees that it looked.
    no_autostart();
    let t = TestDomain::new();
    drop(Observing::keep(&t.domain()));
    assert!(looked_within(&t.domain(), Duration::from_secs(60)));
    assert!(!looked_within(&t.domain(), Duration::ZERO), "and not for ever");
}

#[test]
fn a_daemon_is_started_only_for_the_domain_the_environment_names() {
    no_autostart();
    let t = TestDomain::new();
    // The domain of the environment of this process, and one of its own.
    assert!(crom::daemon::named_by_environment(&crom::Domain::from_env().unwrap()));
    assert!(!crom::daemon::named_by_environment(&t.domain()));
    // Looking at one of its own only keeps a daemon: none was started.
    let observing = Observing::looking(&t.domain());
    assert!(!observing.started());
    assert_eq!(observers(&t.domain()).into_iter().collect::<Vec<_>>(), [std::process::id()]);
}
