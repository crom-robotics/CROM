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

//! Who did what (Aud-36, D-140): what changes a running system leaves an entry where it is
//! asked and where it is made, with who asked and on behalf of whom.

use crom::{Component, Domain, ParamValue, Schedule, State, Transition};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

struct TestDomain(PathBuf);

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-audit-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain(dir)
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(7, &self.0).unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn eventually<R>(what: &str, mut f: impl FnMut() -> Option<R>) -> R {
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        if let Some(r) = f() {
            return r;
        }
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(10));
    }
}

// Verifies SR-47.
#[test]
fn an_entry_says_what_on_what_how_who_and_for_whom_and_the_ring_comes_round() {
    let t = TestDomain::new();
    let domain = t.domain();
    // No domain yet: a note makes nothing.
    crom::audit::note(&domain, "remap", "/x", "", "made", "nobody");
    assert!(!t.0.exists());
    domain.ensure_private().unwrap();
    // Nothing done: nothing to read, and reading makes no ring.
    assert!(crom::audit::entries(&domain).is_empty());
    assert!(!t.0.join("audit").exists());
    crom::audit::note(&domain, "remap", "/planner", "/scan:=/scan_front", "made", "crom (pid 1) on robot");
    crom::audit::note_for(&domain, "mode", "robot", "safe", "refused: no mode 'safe'", "laptop", Some("crom-web:bob"));
    let entries = crom::audit::entries(&domain);
    assert_eq!(entries.len(), 2);
    let (first, second) = (&entries[0], &entries[1]);
    assert_eq!(
        (&*first.op, &*first.target, &*first.detail, &*first.result, &*first.by),
        ("remap", "/planner", "/scan:=/scan_front", "made", "crom (pid 1) on robot")
    );
    assert_eq!(first.pid, std::process::id());
    assert!(first.wall_ns > 0 && first.wall_ns <= second.wall_ns);
    assert_eq!((second.result.as_str(), second.actor.as_deref()), ("refused: no mode 'safe'", Some("crom-web:bob")));
    // On behalf of whom: what the program says, over the variable; nothing, nobody.
    crom::audit::set_actor("crom-web:alice");
    assert_eq!(crom::audit::actor().as_deref(), Some("crom-web:alice"));
    crom::audit::note(&domain, "clock", "this domain", "pin sim", "made", "me");
    assert_eq!(crom::audit::entries(&domain)[2].actor.as_deref(), Some("crom-web:alice"));
    // A command line names the actor, or user@machine without one.
    assert_eq!(crom::audit::operator(), "crom-web:alice");
    crom::audit::set_actor("");
    assert_eq!(crom::audit::actor(), None);
    assert_eq!(crom::audit::operator(), crom_core::host::operator());
    // What could break a record is cleaned out of it.
    crom::audit::note(&domain, "parameter", "/a", "x:=1\u{1f}2\nthree", "made", "me");
    assert_eq!(crom::audit::entries(&domain)[3].detail, "x:=1 2 three");
    // Many more than it holds: the newest stay, whole, in order.
    for n in 0..20_000 {
        crom::audit::note(&domain, "parameter", "/a", &format!("n:={n}"), "made", "me");
    }
    let kept = crom::audit::entries(&domain);
    assert!(kept.len() > 1000 && kept.len() < 20_000, "{}", kept.len());
    assert_eq!(kept.last().unwrap().detail, "n:=19999");
    let numbers: Vec<u32> = kept.iter().map(|e| e.detail.trim_start_matches("n:=").parse().unwrap()).collect();
    assert!(numbers.windows(2).all(|w| w[1] == w[0] + 1), "in order, none lost in between");
    assert!(crom::audit::process(std::process::id()).contains(&format!("(pid {})", std::process::id())));
}

// Verifies SR-47.
#[test]
fn a_transition_and_a_parameter_asked_from_outside_are_written_where_asked_and_where_made() {
    let t = TestDomain::new();
    let domain = t.domain();
    let mut c = Component::builder("pilot").domain(domain.clone()).build().unwrap();
    let pilot = std::thread::spawn(move || {
        let mut speed = c.param_with("max_speed", 1.0, crom::ParamOptions::new().range(0.0, 2.0)).unwrap();
        let _ = c.run(Schedule::hz(50.0).handle_signals(false), (), |_, _| {
            let _ = speed.get();
            Ok(())
        });
    });
    eventually("the pilot", || {
        crom::observe::component(&domain, "/pilot").ok().filter(|v| v.state == Some(State::Active))
    });
    let mut me = Component::builder("manager").domain(domain.clone()).build().unwrap();
    crom::manage::set_parameters(&mut me, "/pilot", &[("max_speed", ParamValue::Double(0.5))], Duration::from_secs(5))
        .unwrap();
    let refused = crom::manage::set_parameters(
        &mut me,
        "/pilot",
        &[("max_speed", ParamValue::Double(9.0))],
        Duration::from_secs(5),
    );
    assert!(refused.is_err());
    crom::manage::transition(&domain, "/pilot", Transition::Deactivate, Duration::from_secs(5)).unwrap();
    // From where it cannot be made: refused, and written so.
    assert!(crom::manage::transition(&domain, "/pilot", Transition::Deactivate, Duration::from_secs(5)).is_err());
    let me_here = crom::audit::this_process();
    let entries = eventually("the entries of the pilot", || {
        let e = crom::audit::entries(&domain);
        (e.iter().filter(|e| e.op == "transition").count() >= 4).then_some(e)
    });
    let find = |op: &str, detail: &str, result: &str| {
        entries.iter().filter(|e| e.op == op && e.detail.contains(detail) && e.result.starts_with(result)).count()
    };
    // Each asked here (by this process) and made by the pilot (asked by this process).
    assert_eq!(find("parameter", "max_speed:=0.5", "made"), 2, "{entries:#?}");
    assert_eq!(find("parameter", "max_speed:=9", "refused"), 2, "{entries:#?}");
    assert_eq!(find("transition", "deactivate", "made"), 2, "{entries:#?}");
    assert_eq!(find("transition", "deactivate", "refused"), 2, "{entries:#?}");
    assert!(entries.iter().all(|e| e.by == me_here), "{entries:#?}");
    assert!(entries.iter().all(|e| e.target == "/pilot"), "{entries:#?}");
    let _ = crom::manage::transition(&domain, "/pilot", Transition::Shutdown, Duration::from_secs(3));
    pilot.join().unwrap();
}
