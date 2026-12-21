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

// The code generated for Rust, C++ and Ada carries, for an interface and each of its parts, the
// hash ROS 2 generated for it (C-2, D-138). Python and TypeScript take it from the core at run
// time, and their tests compare it there.
// Verifies TL-1.
#[test]
fn the_generated_code_of_every_language_carries_the_hashes_of_ros() {
    let fixtures = include_str!("data/cdr_fixtures.txt");
    let packages: std::collections::BTreeSet<&str> = fixtures.lines().filter_map(|l| l.split('/').next()).collect();
    let dirs = ShareDirs::from_env();
    let tmp = std::env::temp_dir().join(format!("crom-idl-hashes-{}", std::process::id()));
    let mut checked = 0usize;
    let mut failures = Vec::new();
    for t in dirs.list().iter().filter(|t| packages.contains(t.package.as_str())) {
        let Some(json) = dirs.dirs().iter().find_map(|d| {
            std::fs::read_to_string(d.join(&t.package).join(t.kind.as_str()).join(format!("{}.json", t.name))).ok()
        }) else {
            continue;
        };
        let full = t.to_string();
        let own: Vec<(String, String)> = ros_hashes(&json).into_iter().filter(|(n, _)| n.starts_with(&full)).collect();
        let mut registry = Registry::new(dirs.clone());
        let types = [full.as_str()];
        let read_dir = |dir: &std::path::Path| -> String {
            let mut text = String::new();
            for entry in walk(dir) {
                text.push_str(&std::fs::read_to_string(entry).unwrap_or_default());
            }
            text
        };
        let _ = std::fs::remove_dir_all(&tmp);
        let rust = crom_idl::rust::generate(&mut registry, &types).unwrap();
        crom_idl::cpp::generate_to_dir(&mut registry, &types, &tmp.join("cpp")).unwrap();
        crom_idl::ada::generate_to_dir(&mut registry, &types, &tmp.join("ada")).unwrap();
        let (cpp, ada) = (read_dir(&tmp.join("cpp")), read_dir(&tmp.join("ada")));
        for (name, hash) in &own {
            // Services and actions keep their event parts out of the generated code.
            if name.ends_with("_Event") {
                continue;
            }
            for (language, text) in [("Rust", &rust), ("C++", &cpp), ("Ada", &ada)] {
                if !text.contains(hash.as_str()) {
                    failures.push(format!("{language}: {name}: {hash} not in its generated code"));
                }
            }
            checked += 1;
        }
    }
    let _ = std::fs::remove_dir_all(&tmp);
    assert!(failures.is_empty(), "{} of them:\n{}", failures.len(), failures.join("\n"));
    assert!(checked > 300, "only {checked} hashes checked");
}

fn walk(dir: &std::path::Path) -> Vec<std::path::PathBuf> {
    let mut out = Vec::new();
    if let Ok(entries) = std::fs::read_dir(dir) {
        for e in entries.flatten() {
            let p = e.path();
            if p.is_dir() {
                out.extend(walk(&p));
            } else {
                out.push(p);
            }
        }
    }
    out
}

// What the generator makes depends on the definitions only: made twice, from nothing, it is the
// same to the byte, in every language (a build that is reproducible starts here).
// Verifies TL-1.
#[test]
fn generating_twice_gives_the_same_code_in_every_language() {
    let types = [
        "sensor_msgs/msg/Image",
        "example_interfaces/srv/AddTwoInts",
        "example_interfaces/action/Fibonacci",
        "test_msgs/msg/WStrings",
    ];
    let make = |n: usize| -> Vec<String> {
        let dirs = ShareDirs::from_env();
        let mut registry = Registry::new(dirs);
        let tmp = std::env::temp_dir().join(format!("crom-idl-twice-{}-{n}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        let rust = crom_idl::rust::generate(&mut registry, &types).unwrap();
        let ts = crom_idl::ts::generate_all(&mut registry, &types, |t, e| panic!("{t}: {e}")).unwrap();
        crom_idl::cpp::generate_to_dir(&mut registry, &types, &tmp.join("cpp")).unwrap();
        crom_idl::ada::generate_to_dir(&mut registry, &types, &tmp.join("ada")).unwrap();
        let mut files: Vec<(String, String)> = walk(&tmp)
            .into_iter()
            .map(|p| (p.strip_prefix(&tmp).unwrap().display().to_string(), std::fs::read_to_string(&p).unwrap()))
            .collect();
        files.sort();
        let _ = std::fs::remove_dir_all(&tmp);
        let mut all = vec![rust, ts];
        all.extend(files.into_iter().map(|(name, text)| format!("{name}\n{text}")));
        all
    };
    let (first, second) = (make(1), make(2));
    assert!(first.len() > 4, "{}", first.len());
    assert_eq!(first, second);
}
