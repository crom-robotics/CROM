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

//! Generates Rust code for every interface installed in the ROS environment,
//! plus a dispatch function so the tests can exercise any type by name.

use crom_idl::{InterfaceKind, Registry, ShareDirs};
use std::fmt::Write as _;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-env-changed=AMENT_PREFIX_PATH");
    println!("cargo:rerun-if-env-changed=CONDA_PREFIX");
    let dirs = ShareDirs::from_env();
    assert!(!dirs.dirs().is_empty(), "no ROS share directory found: run inside a ROS environment");

    // Messages, and the request and response of every service.
    let mut wanted: Vec<String> = Vec::new();
    for t in dirs.list() {
        match t.kind {
            InterfaceKind::Msg => wanted.push(t.to_string()),
            InterfaceKind::Srv => {
                wanted.push(format!("{t}_Request"));
                wanted.push(format!("{t}_Response"));
            }
            InterfaceKind::Action => {
                for part in ["Goal", "Result", "Feedback"] {
                    wanted.push(format!("{t}_{part}"));
                }
            }
        }
    }

    // Types the generator refuses (today: those with wstring) are listed, not hidden.
    let mut registry = Registry::new(dirs);
    let (mut supported, mut skipped) = (Vec::new(), Vec::new());
    for t in &wanted {
        match crom_idl::rust::generate(&mut registry, &[t.as_str()]) {
            Ok(_) => supported.push(t.clone()),
            Err(e) => skipped.push((t.clone(), e.to_string())),
        }
    }
    let names: Vec<&str> = supported.iter().map(String::as_str).collect();
    let code = crom_idl::rust::generate(&mut registry, &names).expect("generation of the supported set");

    let mut dispatch = String::from("/// Runs `check_type` for the generated type with that ROS name.\n");
    dispatch.push_str("pub fn check(ty: &str, bytes: &[u8]) -> Option<Result<Vec<u8>, String>> {\n    match ty {\n");
    for t in &supported {
        let path = t.replace('/', "::");
        let _ = writeln!(dispatch, "        {t:?} => Some(check_type::<generated::{path}>(bytes)),");
    }
    dispatch.push_str("        _ => None,\n    }\n}\n\n");
    let _ = writeln!(dispatch, "/// ROS names of every generated type.\npub const GENERATED: &[&str] = &{names:?};\n");
    let _ = writeln!(dispatch, "/// Types the generator refused, with the reason.\npub const SKIPPED: &[(&str, &str)] = &{skipped:?};");

    let out = PathBuf::from(std::env::var_os("OUT_DIR").unwrap());
    std::fs::write(out.join("crom_messages.rs"), code).unwrap();
    std::fs::write(out.join("dispatch.rs"), dispatch).unwrap();
}
