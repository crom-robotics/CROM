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

//! What the domain kept, as any tool asks it (D-149): the audit trail, the modes and the
//! black box, through `crom::system::answer`.

use crom::system::json::{parse, Value};
use crom::system::{answer, asks_well, Takes, ANSWERS};
use crom::Domain;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-journal-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        TestDomain { dir }
    }

    // Its black box kept inside it, never in the user's.
    fn domain(&self) -> Domain {
        let domain = Domain::with_dir(11, &self.dir).unwrap();
        std::fs::write(domain.blackbox_where(), self.dir.join("box").display().to_string()).unwrap();
        domain
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn said(domain: &Domain, what: &str, argument: Option<&str>) -> Value {
    let json = answer(domain, what, argument).unwrap_or_else(|e| panic!("{what}: {e}"));
    let v = parse(&json).unwrap();
    assert_eq!(v.get("version"), Some(&Value::Int(1)), "{json}");
    v
}

#[test]
fn every_answer_says_what_it_takes() {
    for (what, takes) in ANSWERS {
        let one = asks_well(what, Some("/x"));
        let none = asks_well(what, None);
        match takes {
            Takes::Nothing => assert!(none.is_ok() && one.is_err(), "{what}"),
            Takes::One => assert!(one.is_ok() && none.is_err(), "{what}"),
            Takes::Since => assert!(none.is_ok() && one.is_err() && asks_well(what, Some("5min")).is_ok(), "{what}"),
        }
    }
    // A time back that is not one is refused with what a time is.
    for bad in ["5x", "-1", "", "soon"] {
        let why = asks_well("audit", Some(bad)).unwrap_err();
        assert!(why.starts_with("'audit': "), "{why}");
    }
    assert!(asks_well("blackbox", Some("30")).is_ok(), "bare seconds");
}

#[test]
fn the_audit_trail_says_each_change_and_who_asked_for_it() {
    let t = TestDomain::new();
    let domain = t.domain();
    assert_eq!(said(&domain, "audit", None).get("entries").and_then(Value::as_list).map(<[Value]>::len), Some(0));
    let by = crom::audit::this_process();
    crom::audit::note_for(&domain, "parameter", "/motor", "max_speed:=0.5", "made", &by, Some("crom-manager:tester"));
    let v = said(&domain, "audit", Some("1h"));
    let entries = v.get("entries").and_then(Value::as_list).unwrap();
    assert_eq!(entries.len(), 1);
    let e = &entries[0];
    assert_eq!(e.get("op").and_then(Value::as_str), Some("parameter"));
    assert_eq!(e.get("target").and_then(Value::as_str), Some("/motor"));
    assert_eq!(e.get("actor").and_then(Value::as_str), Some("crom-manager:tester"));
    // As text, the same line `crom audit` prints.
    let line = crom::system::journal::audit_line(&crom::audit::entries(&domain)[0]);
    assert!(
        line.contains("parameter /motor (max_speed:=0.5): made; by ") && line.ends_with("for crom-manager:tester\n"),
        "{line}"
    );
}

#[test]
fn a_domain_without_modes_says_so_and_the_black_box_says_it_is_off() {
    let t = TestDomain::new();
    let domain = t.domain();
    for what in ["mode", "mode log"] {
        let why = answer(&domain, what, None).unwrap_err();
        assert!(why.contains("no modes in this domain"), "{what}: {why}");
    }
    let v = said(&domain, "blackbox", None);
    assert_eq!(v.get("on"), Some(&Value::Bool(false)));
    assert_eq!(v.get("events").and_then(Value::as_list).map(<[Value]>::len), Some(0));
    assert_eq!(
        said(&domain, "blackbox incidents", None).get("incidents").and_then(Value::as_list).map(<[Value]>::len),
        Some(0)
    );
}

#[test]
fn an_incident_is_named_from_the_list_never_by_a_path() {
    let t = TestDomain::new();
    let domain = t.domain();
    // An incident kept in the box, and a file outside it.
    let incidents = crom::blackbox::disk::dir(&domain).join("incidents");
    assert!(incidents.starts_with(&t.dir));
    std::fs::create_dir_all(&incidents).unwrap();
    let name = "20261223-101010-mark.crombox";
    std::fs::write(incidents.join(name), []).unwrap();
    let outside = t.dir.join("secret.crombox");
    std::fs::write(&outside, []).unwrap();

    let listed = said(&domain, "blackbox incidents", None);
    let found = listed.get("incidents").and_then(Value::as_list).unwrap();
    assert_eq!(found.len(), 1);
    assert_eq!(found[0].get("name").and_then(Value::as_str), Some(name));
    // By its name, or how it starts.
    for given in [name, "20261223-101010"] {
        assert_eq!(
            said(&domain, "blackbox show", Some(given)).get("events").and_then(Value::as_list).map(<[Value]>::len),
            Some(0)
        );
    }
    // A path, even of a real file, or a way out of the box: refused.
    let path = outside.display().to_string();
    for given in [path.as_str(), "../secret.crombox", "..", ".", "/", "incidents/x", ""] {
        let why = answer(&domain, "blackbox show", Some(given)).unwrap_err();
        assert!(why.starts_with(&format!("no incident '{given}'")), "{given}: {why}");
    }
}
