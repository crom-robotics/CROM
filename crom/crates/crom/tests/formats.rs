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

//! What is kept on disk is read by every version after it (D-114): a file of each version of
//! each format is kept in `tests/formats/<format>/v<n>`, and read here as it was written. A
//! new version adds its file; none is ever removed. `CROM_WRITE_FORMATS=1` writes the files of
//! the versions of today, when a version is new.

use crom::blackbox::disk;
use crom::sealed::{Sealed, SealedComponent, SealedPort};
use crom_shm::boxring::Record;
use std::path::PathBuf;

fn file(format: &str, name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/formats").join(format).join(name)
}

// The file of a version: written when asked, then read as it is.
fn kept(format: &str, name: &str, today: impl FnOnce() -> Vec<u8>) -> Vec<u8> {
    let path = file(format, name);
    if std::env::var("CROM_WRITE_FORMATS").is_ok_and(|v| v == "1") && !path.exists() {
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, today()).unwrap();
    }
    std::fs::read(&path).unwrap_or_else(|e| panic!("{}: {e} (a kept format is never removed)", path.display()))
}

fn records() -> Vec<Record> {
    vec![
        Record {
            kind: 2,
            level: 40,
            pid: 4242,
            mono_ns: 1_000,
            wall_ns: 1_797_000_000_000_000_000,
            domain_ns: 5_000,
            bytes: b"/pilot\tdeadline: 3 of the last 5 cycles over 10ms: fault".to_vec(),
        },
        Record {
            kind: 14,
            level: 30,
            pid: 7,
            mono_ns: 2_000,
            wall_ns: 1,
            domain_ns: 2,
            bytes: b"mark\tby hand".to_vec(),
        },
    ]
}

#[test]
fn a_black_box_of_version_1_is_read() {
    let bytes = kept("blackbox", "v1.crombox", || records().iter().flat_map(disk::encode).collect());
    assert_eq!(disk::decode(&bytes), records());
}

fn seal() -> Sealed {
    let mut s = Sealed {
        external: vec!["/scan".into()],
        multi: vec!["/cmd_vel".into()],
        faults: true,
        blackbox: true,
        integrity: vec!["/cmd_vel".into()],
        ..Sealed::default()
    };
    let mut c = SealedComponent { machine: "robot".into(), ..SealedComponent::default() };
    c.ports.entry("inputs".into()).or_default().insert(
        "/scan".into(),
        SealedPort { ros_type: "sensor_msgs/msg/LaserScan".into(), hash: "RIHS01_aa".into(), max_age: None },
    );
    s.components.insert("/pilot".into(), c);
    s
}

#[test]
fn a_seal_of_version_1_is_read_with_its_fingerprint() {
    let bytes = kept("seal", "v1.yaml", || seal().text().into_bytes());
    let back = Sealed::parse(std::str::from_utf8(&bytes).unwrap()).unwrap();
    assert_eq!(back.fingerprint(), seal().fingerprint(), "the same seal, the same fingerprint");
    assert_eq!(back.components["/pilot"].machine, "robot");
    assert!(back.faults && back.blackbox);
}

// A seal of version 2 also covers the contract of each cycle and the freshness of each input
// (D-167).
fn seal_v2() -> Sealed {
    use crom::contract::ExecutionContract;
    let mut s = seal();
    let c = s.components.get_mut("/pilot").unwrap();
    c.ports.get_mut("inputs").unwrap().get_mut("/scan").unwrap().max_age = Some(std::time::Duration::from_millis(100));
    let schedule = crom::Schedule::every(std::time::Duration::from_millis(20))
        .deadline(std::time::Duration::from_millis(10))
        .realtime(crom::Realtime::Required)
        .on_miss(crom::Miss::Deactivate, 3, 10);
    c.contracts.insert(String::new(), ExecutionContract::of(&schedule).unwrap());
    s
}

#[test]
fn a_seal_of_version_2_is_read_with_its_fingerprint() {
    let bytes = kept("seal", "v2.yaml", || seal_v2().text().into_bytes());
    let back = Sealed::parse(std::str::from_utf8(&bytes).unwrap()).unwrap();
    assert_eq!(back.fingerprint(), seal_v2().fingerprint(), "the same seal, the same fingerprint");
    let pilot = &back.components["/pilot"];
    assert_eq!(pilot.ports["inputs"]["/scan"].max_age, Some(std::time::Duration::from_millis(100)));
    assert_eq!(pilot.contracts[""].executor.policy, crom::contract::Policy::Required);
}
