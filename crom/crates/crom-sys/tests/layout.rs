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

//! The layout of the C interface, written once (D-118 I): what a C compiler makes of every
//! struct of `crom.h` is kept in `abi/layout.txt`, under its `CROM_ABI_MAJOR`.`CROM_ABI_MINOR`. The library
//! (here), Python and Ada compare their own structs with it: a field added, moved or of
//! another size where one of them did not follow is a failed test, not corrupt memory.
//! Changing a layout without a new version of the interface is refused too.
//! `CROM_ABI_LAYOUT=write` writes the file again, once the version is raised.

use crom_c::*;
use std::path::{Path, PathBuf};
use std::process::Command;

fn manifest() -> &'static Path {
    Path::new(env!("CARGO_MANIFEST_DIR"))
}

// Every `typedef struct name { ... } name;` of the header, with the names of its fields.
fn structs(header: &str) -> Vec<(String, Vec<String>)> {
    // Without comments.
    let mut text = String::new();
    let mut rest = header;
    while let Some(at) = rest.find("/*") {
        text.push_str(&rest[..at]);
        rest = rest[at..].find("*/").map_or("", |end| &rest[at + end + 2..]);
    }
    text.push_str(rest);
    let text: String = text.lines().map(|l| l.split("//").next().unwrap_or("")).collect::<Vec<_>>().join("\n");
    let mut out = Vec::new();
    let mut rest = text.as_str();
    while let Some(at) = rest.find("typedef struct") {
        rest = &rest[at + "typedef struct".len()..];
        let (Some(open), Some(semi)) = (rest.find('{'), rest.find(';')) else { break };
        if semi < open {
            continue; // An opaque type.
        }
        let close = rest.find('}').expect("a struct is closed");
        let body = &rest[open + 1..close];
        let after = &rest[close + 1..];
        let name = after[..after.find(';').unwrap()].trim().to_string();
        let fields = body
            .split(';')
            .map(str::trim)
            .filter(|d| !d.is_empty())
            .map(|d| {
                let d = d.split('[').next().unwrap().trim_end();
                d.rsplit(|c: char| !(c.is_alphanumeric() || c == '_')).next().unwrap().to_string()
            })
            .collect();
        out.push((name, fields));
        rest = after;
    }
    out
}

// What a C compiler says of them: `name size align` and `name.field offset size`.
fn compiled_layout(structs: &[(String, Vec<String>)]) -> String {
    let mut c = String::from("#include <stdio.h>\n#include <stddef.h>\n#include <crom/crom.h>\nint main(void) {\n");
    for (name, fields) in structs {
        c.push_str(&format!("  printf(\"{name} %zu %zu\\n\", sizeof({name}), (size_t)_Alignof({name}));\n"));
        for f in fields {
            c.push_str(&format!(
                "  printf(\"{name}.{f} %zu %zu\\n\", offsetof({name}, {f}), sizeof((({name} *)0)->{f}));\n"
            ));
        }
    }
    c.push_str("  return 0;\n}\n");
    // One directory per call: tests of this process compile at once (a shared program is
    // rewritten while another runs it: "text file busy").
    static CALL: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
    let call = CALL.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("crom-layout-{}-{call}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let (source, program) = (dir.join("layout.c"), dir.join("layout"));
    std::fs::write(&source, c).unwrap();
    let cc = std::env::var("CC").unwrap_or_else(|_| "cc".to_string());
    let built = Command::new(&cc)
        .args(["-std=c11", "-Wall", "-Werror", "-I"])
        .arg(manifest().join("include"))
        .arg(&source)
        .arg("-o")
        .arg(&program)
        .output()
        .unwrap_or_else(|e| panic!("cannot run {cc}: {e}"));
    assert!(built.status.success(), "{cc} failed:\n{}", String::from_utf8_lossy(&built.stderr));
    let run = Command::new(&program).output().unwrap();
    let _ = std::fs::remove_dir_all(&dir);
    String::from_utf8(run.stdout).unwrap()
}

fn header() -> String {
    std::fs::read_to_string(manifest().join("include/crom/crom.h")).unwrap()
}

fn kept() -> PathBuf {
    manifest().join("abi/layout.txt")
}

// A kept layout: its version (major, minor) and, by struct, its size, its alignment and its
// fields in order, with their offsets and sizes.
type Fields = Vec<(String, usize, usize)>;
struct Layout {
    version: (u32, u32),
    structs: std::collections::BTreeMap<String, (usize, usize, Fields)>,
}

fn parse_layout(text: &str) -> Layout {
    let mut lines = text.lines();
    let head = lines.next().unwrap_or_default().trim_start_matches("abi ");
    let version = match head.split_once('.') {
        Some((major, minor)) => (major.parse().unwrap_or(0), minor.parse().unwrap_or(0)),
        // The versions before 1.0 were one number.
        None => (0, head.parse().unwrap_or(0)),
    };
    let mut structs: std::collections::BTreeMap<String, (usize, usize, Fields)> = Default::default();
    for line in lines {
        let parts: Vec<&str> = line.split(' ').collect();
        let [name, a, b] = parts[..] else { continue };
        let (a, b) = (a.parse().unwrap_or(0), b.parse().unwrap_or(0));
        match name.split_once('.') {
            Some((t, field)) => structs.entry(t.to_string()).or_default().2.push((field.to_string(), a, b)),
            None => {
                let entry = structs.entry(name.to_string()).or_default();
                (entry.0, entry.1) = (a, b);
            }
        }
    }
    Layout { version, structs }
}

// Verifies SR-43.
#[test]
fn the_layout_of_the_header_is_the_one_kept_under_its_version() {
    let found = structs(&header());
    assert!(found.len() >= 19, "{found:?}");
    let layout = format!("abi {ABI_MAJOR}.{ABI_MINOR}\n{}", compiled_layout(&found));
    if std::env::var("CROM_ABI_LAYOUT").as_deref() == Ok("write") {
        std::fs::write(kept(), &layout).unwrap();
    }
    let was = std::fs::read_to_string(kept()).unwrap_or_default();
    if was == layout {
        return;
    }
    let (was, now) = (parse_layout(&was), parse_layout(&layout));
    assert_ne!(
        was.version, now.version,
        "the layout of the C interface changed under the same version: raise CROM_ABI_MINOR (or, if it \
         breaks what is there, CROM_ABI_MAJOR) in crom.h and crom-sys, and write abi/layout.txt again with \
         CROM_ABI_LAYOUT=write"
    );
    // Within a major version (Aud-23), a struct keeps every field where it was; only one that
    // starts with its size may grow, and only at its end.
    if was.version.0 == now.version.0 && was.version.0 >= 1 {
        for (name, (size, align, fields)) in &was.structs {
            let Some((now_size, now_align, now_fields)) = now.structs.get(name) else {
                panic!("{name} went away within major version {}", now.version.0)
            };
            assert_eq!(align, now_align, "{name}: its alignment changed");
            assert!(now_fields.starts_with(fields), "{name}: a field moved or changed: {fields:?} -> {now_fields:?}");
            if now_size != size {
                assert!(
                    fields.first().is_some_and(|f| f.0 == "size"),
                    "{name} grew, and it does not start with its size"
                );
            }
        }
    }
    panic!("the version of the C interface is new: write abi/layout.txt with CROM_ABI_LAYOUT=write");
}

// Verifies SR-41.
#[test]
fn the_structs_that_grow_start_with_their_size_and_the_others_are_fixed() {
    // Aud-23: these start with `size_t size`; the others never grow, as each says.
    let sized = [
        "crom_options_t",
        "crom_sample_info_t",
        "crom_remote_port_t",
        "crom_remote_component_t",
        "crom_remote_change_t",
        "crom_mode_status_t",
        "crom_mode_event_t",
        "crom_schedule_t",
        "crom_tick_t",
        "crom_run_report_t",
        "crom_param_options_t",
        "crom_cycle_view_t",
        "crom_component_view_t",
        "crom_topic_view_t",
        "crom_stage_t",
        "crom_guarded_stats_t",
    ];
    let now = parse_layout(&format!("abi 0\n{}", compiled_layout(&structs(&header()))));
    for (name, (_, _, fields)) in &now.structs {
        let starts_sized = fields.first().is_some_and(|f| f.0 == "size" && f.1 == 0);
        assert_eq!(starts_sized, sized.contains(&name.as_str()), "{name}: {fields:?}");
    }
    for name in sized {
        assert!(now.structs.contains_key(name), "{name} is not in the header");
    }
}

// Verifies SR-43.
#[test]
fn the_structs_of_the_library_are_as_the_header_says() {
    // What Rust makes of each: the same size and alignment as C.
    macro_rules! of {
        ($($t:ident),* $(,)?) => {
            vec![$((stringify!($t), std::mem::size_of::<$t>(), std::mem::align_of::<$t>())),*]
        };
    }
    let rust = of![
        crom_options_t,
        crom_sample_info_t,
        crom_remote_port_t,
        crom_remote_component_t,
        crom_remote_change_t,
        crom_remote_rule_t,
        crom_mode_status_t,
        crom_mode_event_t,
        crom_schedule_t,
        crom_tick_t,
        crom_run_report_t,
        crom_guarded_stats_t,
        crom_cycle_view_t,
        crom_component_view_t,
        crom_topic_view_t,
        crom_ticket_t,
        crom_goal_id_t,
        crom_param_value_t,
        crom_param_options_t,
        crom_port_t,
        crom_stage_t,
        crom_transform_t,
        crom_stamped_transform_t,
        crom_vector3_t,
        crom_quaternion_t,
        crom_wrench_t,
        crom_covariance_t,
        crom_pose_with_covariance_t,
        crom_velocity_t,
    ];
    let kept = std::fs::read_to_string(kept()).unwrap();
    let sizes: Vec<(&str, usize, usize)> = kept
        .lines()
        .skip(1)
        .filter(|l| !l.split(' ').next().unwrap().contains('.'))
        .map(|l| {
            let w: Vec<&str> = l.split(' ').collect();
            (w[0], w[1].parse().unwrap(), w[2].parse().unwrap())
        })
        .collect();
    for (name, size, align) in &sizes {
        let Some((_, s, a)) = rust.iter().find(|(n, _, _)| n == name) else {
            panic!("{name} of the header is not checked here: add it to this list");
        };
        assert_eq!((s, a), (size, align), "{name}: Rust and C disagree");
    }
    assert_eq!(rust.len(), sizes.len(), "a struct checked here is not in the header any more");
}

// Verifies SR-43.
#[test]
fn the_header_is_read_as_a_compiler_reads_it() {
    let found = structs(
        "/* typedef struct no { int a; } no; */\ntypedef struct o o;\n// typedef struct x { int y; } x;\n\
         typedef struct s {\n  int a; /* one */\n  char name[8];\n  const char *const *list;\n} s;\n",
    );
    assert_eq!(found, [("s".to_string(), vec!["a".to_string(), "name".to_string(), "list".to_string()])]);
}
