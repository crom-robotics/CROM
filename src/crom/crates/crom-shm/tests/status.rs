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

//! The status block of a component's cycles: written without system calls, read without
//! disturbing the writer, and never a crash whatever the file holds.
#![cfg(not(loom))]

mod common;

use common::TestDir;
use crom_shm::{read_status, scan_status, CycleStatus, StatusWriter, CYCLE_HELD, MAX_STATUS_NAME};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

fn all(value: u64) -> CycleStatus {
    CycleStatus {
        period_ns: value,
        deadline_ns: value,
        cycle: value,
        steps: value,
        held: value,
        deadline_misses: value,
        skipped: value,
        last_step_ns: value,
        max_step_ns: value,
        last_late_ns: value,
        max_late_ns: value,
        updated_mono_ns: value,
        state: value,
        rt_priority: value,
    }
}

#[test]
fn what_is_written_is_what_is_read() {
    let dir = TestDir::new("status");
    let sub = dir.path().join("status");
    assert!(scan_status(&sub).unwrap().is_empty(), "a directory that does not exist has none");
    let writer = StatusWriter::create(&sub, "/robot/controller").unwrap();
    let other = StatusWriter::create(&sub, "/other").unwrap();
    assert_ne!(writer.path(), other.path(), "two runs of one process have a file each");

    // Before the first cycle everything is zero.
    let info = read_status(writer.path()).unwrap().unwrap();
    assert_eq!((info.name.as_str(), info.pid, info.alive), ("/robot/controller", std::process::id(), true));
    assert_eq!(info.status, CycleStatus::default());

    let status = CycleStatus {
        period_ns: 10_000_000,
        deadline_ns: 5_000_000,
        cycle: 12,
        steps: 9,
        held: 3,
        deadline_misses: 2,
        skipped: 1,
        last_step_ns: 300,
        max_step_ns: u64::MAX,
        last_late_ns: 7,
        max_late_ns: 8,
        updated_mono_ns: 123_456_789,
        state: CYCLE_HELD,
        rt_priority: 80,
    };
    writer.write(&status);
    assert_eq!(read_status(writer.path()).unwrap().unwrap().status, status);
    writer.write(&all(5));
    assert_eq!(read_status(writer.path()).unwrap().unwrap().status, all(5));

    let found = scan_status(&sub).unwrap();
    let names: Vec<&str> = found.iter().map(|(_, info)| info.name.as_str()).collect();
    assert_eq!(names, ["/robot/controller", "/other"]);
    assert!(found.iter().all(|(path, info)| path.exists() && info.alive));

    // The file goes away with its writer.
    let path = writer.path().to_path_buf();
    drop(writer);
    assert!(!path.exists());
    assert!(matches!(read_status(&path), Err(crom_shm::Error::NotFound)));
    assert_eq!(scan_status(&sub).unwrap().len(), 1);
    drop(other);
    std::fs::remove_dir(&sub).unwrap();
}

#[test]
fn names_have_limits() {
    let dir = TestDir::new("status-names");
    assert!(matches!(StatusWriter::create(dir.path(), ""), Err(crom_shm::Error::InvalidName)));
    let long = "n".repeat(MAX_STATUS_NAME + 1);
    assert!(matches!(StatusWriter::create(dir.path(), &long), Err(crom_shm::Error::InvalidName)));
    assert!(dir.files().is_empty(), "a refused name left a file");
    let longest = "ñ".repeat(MAX_STATUS_NAME / 2);
    let writer = StatusWriter::create(dir.path(), &longest).unwrap();
    assert_eq!(read_status(writer.path()).unwrap().unwrap().name, longest);
    // Somewhere that cannot be a directory.
    assert!(StatusWriter::create(writer.path(), "x").is_err());
}

#[test]
fn files_that_are_not_a_status_are_ignored_not_trusted() {
    let dir = TestDir::new("status-garbage");
    let writer = StatusWriter::create(dir.path(), "/node").unwrap();
    writer.write(&all(3));
    let good = std::fs::read(writer.path()).unwrap();
    assert_eq!(good.len(), 4096);

    let mut cases: Vec<(&str, Vec<u8>)> = vec![
        ("empty", Vec::new()),
        ("short", good[..100].to_vec()),
        ("one byte short", good[..4095].to_vec()),
        ("zeroes", vec![0; 4096]),
        ("noise", (0..4096u32).map(|i| (i.wrapping_mul(2_654_435_761) >> 13) as u8).collect()),
    ];
    let patch = |offset: usize, bytes: &[u8]| {
        let mut copy = good.clone();
        copy[offset..offset + bytes.len()].copy_from_slice(bytes);
        copy
    };
    cases.push(("another version", patch(4, &99u32.to_le_bytes())));
    cases.push(("a name longer than the file allows", patch(32, &100_000u64.to_le_bytes())));
    cases.push(("an empty name", patch(32, &0u64.to_le_bytes())));
    cases.push(("a name that is not text", patch(40, &[0xff, 0xfe])));
    cases.push(("a pid that is not one", patch(16, &u64::MAX.to_le_bytes())));
    cases.push(("frozen in the middle of an update", patch(8, &7u32.to_le_bytes())));
    for (what, bytes) in &cases {
        let path = dir.path().join("0-0.status");
        std::fs::write(&path, bytes).unwrap();
        assert_eq!(read_status(&path).unwrap(), None, "{what}");
        std::fs::remove_file(&path).unwrap();
    }
    // Files with other names are not even looked at; a status of a process that is gone
    // is read and says so.
    std::fs::write(dir.path().join("notes.txt"), b"hello").unwrap();
    std::fs::write(dir.path().join("1-0.status"), patch(16, &1u64.to_le_bytes())).unwrap();
    std::fs::write(dir.path().join("2-0.status"), b"junk").unwrap();
    let found = scan_status(dir.path()).unwrap();
    assert_eq!(found.len(), 2, "{found:?}");
    let foreign = found.iter().find(|(path, _)| path.ends_with("1-0.status")).unwrap();
    assert!(!foreign.1.alive, "a start time that is not the one of pid 1");
    for name in ["notes.txt", "1-0.status", "2-0.status"] {
        std::fs::remove_file(dir.path().join(name)).unwrap();
    }
}

#[test]
fn readers_never_see_half_an_update() {
    let dir = TestDir::new("status-race");
    let writer = StatusWriter::create(dir.path(), "/fast").unwrap();
    // The writer belongs to one thread; the readers only know where the file is.
    let path = writer.path().to_path_buf();
    let (done, path) = (AtomicBool::new(false), &path);
    let done = &done;
    std::thread::scope(|scope| {
        let readers: Vec<_> = (0..3)
            .map(|_| {
                scope.spawn(move || {
                    let (mut copies, mut torn) = (0u64, None);
                    while !done.load(Ordering::Relaxed) {
                        // Giving up is allowed; a mixed copy is not.
                        if let Some(info) = read_status(path).unwrap() {
                            copies += 1;
                            if info.status != all(info.status.cycle) {
                                torn.get_or_insert(info.status);
                            }
                        }
                    }
                    (copies, torn)
                })
            })
            .collect();
        let deadline = Instant::now() + Duration::from_millis(400);
        let mut value = 0;
        while Instant::now() < deadline {
            value += 1;
            writer.write(&all(value));
            // Far busier than any real cycle, but with gaps: a writer that never pauses
            // would only show that readers give up, which is allowed.
            if value % 8 == 0 {
                std::thread::yield_now();
            }
        }
        // The readers are stopped before anything is asserted.
        done.store(true, Ordering::Relaxed);
        let results: Vec<_> = readers.into_iter().map(|h| h.join().unwrap()).collect();
        assert!(value > 10_000, "the writer hardly ran: {value}");
        for (copies, torn) in results {
            assert_eq!(torn, None, "a reader saw half an update");
            assert!(copies >= 10, "a reader hardly got a copy: {copies}");
        }
    });
}

// Entry point of the helper process of the next test. Does nothing in a normal run.
#[test]
fn status_owner_entry() {
    let Ok(dir) = std::env::var("CROM_STATUS_TEST_DIR") else { return };
    let writer = StatusWriter::create(std::path::Path::new(&dir), "/doomed").unwrap();
    writer.write(&all(4));
    println!("ready");
    std::thread::sleep(Duration::from_secs(120));
}

#[test]
fn the_status_of_a_killed_process_says_it_is_dead() {
    let dir = TestDir::new("status-kill");
    let mut child = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "status_owner_entry", "--nocapture", "--test-threads=1"])
        .env("CROM_STATUS_TEST_DIR", dir.path())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(30);
    let path = loop {
        assert!(Instant::now() < deadline, "the child never wrote its status");
        let found = scan_status(dir.path()).unwrap();
        if let Some((path, info)) = found.into_iter().find(|(_, info)| info.status.cycle == 4) {
            assert!(info.alive && info.pid == child.id() && info.name == "/doomed");
            break path;
        }
        std::thread::sleep(Duration::from_millis(5));
    };
    child.kill().unwrap();
    child.wait().unwrap();
    // Nobody removed the file: it stays, and tells that its owner is gone.
    let info = read_status(&path).unwrap().unwrap();
    assert!(!info.alive);
    assert_eq!(info.status, all(4));
    std::fs::remove_file(&path).unwrap();
}
