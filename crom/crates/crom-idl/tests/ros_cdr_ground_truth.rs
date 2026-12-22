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

//! Checks the CDR codec against messages serialized by ROS 2 itself.
//!
//! `tests/data/cdr_fixtures.txt` is produced by `tools/gen_cdr_fixtures.py`
//! with rclpy: for each case, the type, the bytes ROS wrote and the values it
//! put in, flattened in declaration order. For every case we must decode the
//! same values and encode the same bytes.

use crom_idl::cdr::{CdrError, Codec, Value};
use crom_idl::{Arity, BaseType, Error, Registry, ShareDirs, Source};

const FIXTURES: &str = include_str!("data/cdr_fixtures.txt");
// The hash of each type where the fixtures were made: a distribution with another
// definition of a type has another hash, and its fixtures are not of that definition.
const HASHES: &str = include_str!("data/cdr_fixture_hashes.txt");

fn recorded_hashes() -> std::collections::BTreeMap<&'static str, &'static str> {
    HASHES.lines().filter(|l| !l.starts_with('#')).filter_map(|l| l.split_once('\t')).collect()
}

fn unhex(s: &str) -> Vec<u8> {
    assert!(s.len() % 2 == 0, "odd hex length");
    (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
}

fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

// Flattens a decoded value exactly as the fixture generator does.
fn leaves<S: Source>(reg: &mut Registry<S>, type_name: &str, value: &Value, out: &mut Vec<String>) {
    let spec = reg.spec(type_name).unwrap().clone();
    let Value::Struct(values) = value else { panic!("{type_name}: not a struct") };
    assert_eq!(values.len(), spec.fields.len(), "{type_name}: field count");
    if spec.fields.is_empty() {
        out.push("00".into());
    }
    for (field, v) in spec.fields.iter().zip(values) {
        let is_sequence = matches!(field.ty.arity, Arity::BoundedSequence(_) | Arity::UnboundedSequence);
        match (&field.ty.arity, v) {
            (Arity::Single, v) => leaf(reg, &field.ty.base, v, out),
            (_, Value::Bytes(b)) => {
                if is_sequence {
                    out.push(format!("n{}", b.len()));
                }
                out.extend(b.iter().map(|x| format!("{x:02x}")));
            }
            (_, Value::List(l)) => {
                if is_sequence {
                    out.push(format!("n{}", l.len()));
                }
                for e in l {
                    leaf(reg, &field.ty.base, e, out);
                }
            }
            (_, other) => panic!("{type_name}.{}: unexpected {other:?}", field.name),
        }
    }
}

fn leaf<S: Source>(reg: &mut Registry<S>, base: &BaseType, v: &Value, out: &mut Vec<String>) {
    match (base, v) {
        (BaseType::Nested(n), v) => leaves(reg, n, v, out),
        (_, Value::Bool(x)) => out.push(hex(&[*x as u8])),
        (_, Value::I8(x)) => out.push(hex(&x.to_le_bytes())),
        (_, Value::U8(x)) => out.push(hex(&[*x])),
        (_, Value::I16(x)) => out.push(hex(&x.to_le_bytes())),
        (_, Value::U16(x)) => out.push(hex(&x.to_le_bytes())),
        (_, Value::I32(x)) => out.push(hex(&x.to_le_bytes())),
        (_, Value::U32(x)) => out.push(hex(&x.to_le_bytes())),
        (_, Value::I64(x)) => out.push(hex(&x.to_le_bytes())),
        (_, Value::U64(x)) => out.push(hex(&x.to_le_bytes())),
        (_, Value::F32(x)) => out.push(hex(&x.to_le_bytes())),
        (_, Value::F64(x)) => out.push(hex(&x.to_le_bytes())),
        (_, Value::String(s)) => out.push(format!("s{}", hex(s.as_bytes()))),
        (b, other) => panic!("unexpected {other:?} for {b:?}"),
    }
}

// Verifies TL-1.
#[test]
fn codec_matches_ros_serialization() {
    let dirs = ShareDirs::from_env();
    assert!(
        !dirs.dirs().is_empty(),
        "no ROS share directory found: run inside a ROS environment (AMENT_PREFIX_PATH or CONDA_PREFIX)"
    );
    let mut reg = Registry::new(dirs);
    let (mut checked, mut skipped, mut padded, mut bounded) = (0usize, 0usize, 0usize, 0usize);
    let mut types = std::collections::BTreeSet::new();
    let mut failures = Vec::new();
    let recorded = recorded_hashes();
    let mut other_definition = std::collections::BTreeSet::new();

    for (n, line) in FIXTURES.lines().enumerate() {
        let mut cols = line.split('\t');
        let (Some(ty), Some(cdr), Some(expected), None) = (cols.next(), cols.next(), cols.next(), cols.next()) else {
            panic!("fixture line {}: malformed", n + 1);
        };
        let codec = match Codec::new(&mut reg, ty) {
            Ok(c) => c,
            // The fixtures cover more packages than a minimal install has.
            Err(CdrError::Idl(Error::NotFound(_))) => {
                skipped += 1;
                continue;
            }
            Err(e) => panic!("{ty}: {e}"),
        };
        // Defined otherwise here than where the fixtures were made: not of this definition.
        let here = reg.hash(ty).map(|h| h.to_string()).unwrap_or_default();
        if recorded.get(ty).is_some_and(|r| *r != here) {
            other_definition.insert(ty);
            continue;
        }
        let ros = unhex(cdr);
        let (value, used) = match codec.decode_prefix(&ros) {
            Ok(v) => v,
            Err(e) => {
                failures.push(format!("line {}: {ty}: decode: {e}", n + 1));
                continue;
            }
        };
        let mut got = Vec::new();
        leaves(&mut reg, ty, &value, &mut got);
        if got.join(",") != expected {
            failures.push(format!("line {}: {ty}: decoded values differ", n + 1));
            continue;
        }
        let ours = codec.encode(&value).unwrap();
        // rclpy returns a buffer sized from an estimate, so unused bytes may follow
        // the message, and ROS does not zero its alignment padding. So: our encoding
        // is exactly as long as what we consumed, any byte that differs must be a
        // zero of ours (padding), and decoding ours gives the same value.
        let same_shape = ours.len() == used && used <= ros.len();
        let only_padding_differs = same_shape && ours.iter().zip(&ros).all(|(a, b)| a == b || *a == 0);
        if !only_padding_differs || codec.decode(&ours).as_ref() != Ok(&value) {
            failures.push(format!("line {}: {ty}: encoded bytes differ ({} vs {})", n + 1, ours.len(), ros.len()));
            continue;
        }
        // A type with a largest size never has a message larger than it; one without
        // anything that varies takes exactly that.
        if let Some(max) = codec.max_size() {
            if used > max {
                failures.push(format!("line {}: {ty}: {used} bytes, past its largest size {max}", n + 1));
                continue;
            }
            bounded += 1;
        }
        padded += (ros.len() != ours.len()) as usize;
        types.insert(ty);
        checked += 1;
    }

    println!(
        "CDR cases checked: {checked} over {} types ({padded} with unused bytes at the end, {bounded} of a bounded \
         type), skipped: {skipped}; defined otherwise here: {other_definition:?}",
        types.len()
    );
    // A few types of another release of ROS 2; more would be a codec that misreads them.
    assert!(
        other_definition.len() * 20 <= recorded.len(),
        "{} of {} types defined otherwise here: {other_definition:?}",
        other_definition.len(),
        recorded.len()
    );
    assert!(bounded >= 20, "too few cases of a bounded type: {bounded}");
    assert!(failures.is_empty(), "{} failures:\n{}", failures.len(), failures.join("\n"));
    assert!(checked >= 100 && types.len() >= 40, "too few cases checked: {checked} over {} types", types.len());
}

#[test]
fn fixture_file_is_well_formed() {
    let mut lines = 0;
    for line in FIXTURES.lines() {
        let cols: Vec<&str> = line.split('\t').collect();
        assert_eq!(cols.len(), 3, "{line}");
        assert!(cols[0].split('/').count() == 3);
        assert!(cols[1].starts_with("00010000"), "little-endian CDR header expected");
        assert!(!cols[2].is_empty());
        lines += 1;
    }
    assert!(lines >= 500, "only {lines} fixtures");
    // Every type has the hash it had where the fixtures were made (made with them).
    let recorded = recorded_hashes();
    for line in FIXTURES.lines() {
        let ty = line.split('\t').next().unwrap();
        assert!(recorded.get(ty).is_some_and(|h| h.starts_with("RIHS01_")), "{ty} has no recorded hash");
    }
}

// Every type of the packages of the fixtures that is installed here has its cases: a message,
// both halves of a service and every part of an action (C-2, D-138). What ROS 2 writes is
// then checked for all of them in every language.
// Verifies TL-1.
#[test]
fn every_type_of_the_fixture_packages_installed_here_has_cases() {
    let dirs = ShareDirs::from_env();
    let types: std::collections::BTreeSet<&str> = FIXTURES.lines().filter_map(|l| l.split('\t').next()).collect();
    let packages: std::collections::BTreeSet<&str> = types.iter().filter_map(|t| t.split('/').next()).collect();
    let mut missing = Vec::new();
    for t in dirs.list().iter().filter(|t| packages.contains(t.package.as_str())) {
        let full = t.to_string();
        let parts: Vec<String> = match t.kind.as_str() {
            "msg" => vec![full],
            "srv" => vec![format!("{full}_Request"), format!("{full}_Response")],
            _ => [
                "_Goal",
                "_Result",
                "_Feedback",
                "_SendGoal_Request",
                "_SendGoal_Response",
                "_GetResult_Request",
                "_GetResult_Response",
                "_FeedbackMessage",
            ]
            .iter()
            .map(|s| format!("{full}{s}"))
            .collect(),
        };
        missing.extend(parts.into_iter().filter(|p| !types.contains(p.as_str())));
    }
    // The fixtures are made on Rolling: there, every type has its cases. Another distribution
    // may have a type Rolling dropped (geometry_msgs/msg/Pose2D in Jazzy): as in every
    // language, at most one in twenty.
    let rolling = std::env::var("ROS_DISTRO").map_or(true, |d| d == "rolling");
    assert!(
        missing.is_empty() || (!rolling && missing.len() * 20 <= types.len()),
        "installed, without cases (tools/gen_cdr_fixtures.py <types>): {missing:?}"
    );
}
