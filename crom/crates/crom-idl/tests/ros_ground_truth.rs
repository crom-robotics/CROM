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

//! Compares our type hashes with the ones ROS 2 itself generated.
//!
//! Every installed interface ships a `<Name>.json` next to its definition with
//! the hash of the type and of every type it references. All of them must match.

use crom_idl::{Registry, ShareDirs, TypeHash};
use std::collections::BTreeMap;

// Extracts ("type_name", "hash_string") pairs from the "type_hashes" array.
fn ros_hashes(json: &str) -> Vec<(String, String)> {
    let start = json.find("\"type_hashes\"").expect("no type_hashes key");
    let mut out = Vec::new();
    let mut rest = &json[start..];
    while let Some(p) = rest.find("\"type_name\"") {
        rest = &rest[p + 11..];
        let name = quoted(rest);
        let h = rest.find("\"hash_string\"").expect("type_name without hash_string");
        rest = &rest[h + 13..];
        out.push((name.to_string(), quoted(rest).to_string()));
    }
    out
}

// First double-quoted string in `s`.
fn quoted(s: &str) -> &str {
    let a = s.find('"').expect("opening quote") + 1;
    let b = a + s[a..].find('"').expect("closing quote");
    &s[a..b]
}

// Verifies TL-1.
#[test]
fn hashes_match_every_installed_ros_interface() {
    let dirs = ShareDirs::from_env();
    assert!(
        !dirs.dirs().is_empty(),
        "no ROS share directory found: run inside a ROS environment (AMENT_PREFIX_PATH or CONDA_PREFIX)"
    );
    let interfaces = dirs.list();
    let mut registry = Registry::new(dirs.clone());
    let mut checked = 0usize;
    let mut per_kind: BTreeMap<&str, usize> = BTreeMap::new();
    let mut failures = Vec::new();

    for t in &interfaces {
        let json_path = dirs.dirs().iter().find_map(|d| {
            let p = d.join(&t.package).join(t.kind.as_str()).join(format!("{}.json", t.name));
            p.is_file().then_some(p)
        });
        // Interfaces from packages built without type descriptions have no ground truth.
        let Some(json_path) = json_path else { continue };
        let json = std::fs::read_to_string(&json_path).unwrap();
        let expected = ros_hashes(&json);
        assert!(expected.iter().any(|(n, _)| *n == t.to_string()), "{t}: own hash missing in {json_path:?}");
        *per_kind.entry(t.kind.as_str()).or_default() += 1;

        for (name, hash) in expected {
            checked += 1;
            assert!(TypeHash::parse(&hash).is_some(), "{name}: malformed ROS hash {hash}");
            match registry.hash(&name) {
                Ok(ours) if ours.to_string() == hash => {}
                Ok(ours) => failures.push(format!("{name}: ours {ours}, ROS {hash}")),
                Err(e) => failures.push(format!("{name}: {e}")),
            }
        }
    }

    println!("interfaces with ground truth: {per_kind:?}; hashes compared: {checked}");
    assert!(failures.is_empty(), "{} mismatches:\n{}", failures.len(), failures.join("\n"));
    // Guards against the test silently checking nothing.
    assert!(per_kind.get("msg").copied().unwrap_or(0) >= 100, "too few messages found: {per_kind:?}");
    assert!(per_kind.get("srv").copied().unwrap_or(0) >= 20, "too few services found: {per_kind:?}");
    assert!(per_kind.get("action").copied().unwrap_or(0) >= 1, "no actions found: {per_kind:?}");
}

#[test]
fn ground_truth_json_reader() {
    let json = r#"{"type_description_msg": {"type_description": {"type_name": "a/msg/X", "fields": []}},
      "type_hashes": [{"type_name": "a/msg/X", "hash_string": "RIHS01_00"},
                      {"type_name": "b/msg/Y", "hash_string": "RIHS01_11"}]}"#;
    assert_eq!(
        ros_hashes(json),
        [("a/msg/X".to_string(), "RIHS01_00".to_string()), ("b/msg/Y".to_string(), "RIHS01_11".to_string())]
    );
}
