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

//! A shared memory that is full: an error that says so when a segment is made, never a
//! process killed by SIGBUS when it writes.
//!
//! It needs a small tmpfs of its own: the test runs itself again in a user and mount
//! namespace (`unshare -rm`) with a tmpfs of 1 MiB. Where that is not allowed it says so and
//! passes. With files (`CROM_SEAL=0`): sealed memory (D-113) is not in the tmpfs, and what
//! limits it is the memory of the process, not the size of `/dev/shm`.

use crom_shm::{Writer, WriterConfig};
use std::path::PathBuf;
use std::process::Command;

const INSIDE: &str = "CROM_SHM_TINY_TMPFS";

// Verifies SR-14.
#[test]
fn a_full_shared_memory_is_an_error_not_a_crash() {
    if let Ok(dir) = std::env::var(INSIDE) {
        inside(PathBuf::from(dir));
        return;
    }
    let dir = std::env::temp_dir().join(format!("crom-shm-full-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let exe = std::env::current_exe().unwrap();
    let script = format!(
        "mount -t tmpfs -o size=1m none '{d}' && CROM_SEAL=0 {INSIDE}='{d}' exec '{e}' --exact a_full_shared_memory_is_an_error_not_a_crash --nocapture",
        d = dir.display(),
        e = exe.display()
    );
    let Ok(out) = Command::new("unshare").args(["-rm", "sh", "-c", &script]).output() else {
        eprintln!("no unshare here: not tried");
        return;
    };
    let said = format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr));
    if said.contains("mount:") || said.contains("unshare:") {
        eprintln!("a tmpfs of our own cannot be mounted here: not tried ({})", said.trim());
        let _ = std::fs::remove_dir_all(&dir);
        return;
    }
    let _ = std::fs::remove_dir_all(&dir);
    assert!(out.status.success(), "{said}");
    assert!(said.contains("1 passed"), "{said}");
}

fn inside(dir: PathBuf) {
    // A topic that fits: fine.
    let small = Writer::create(&dir, "/small", &[1; 32], WriterConfig::new(16 * 1024, 4)).unwrap();
    // One that does not: an error that says what to do, and nothing left behind.
    let before: Vec<_> = std::fs::read_dir(&dir).unwrap().collect();
    let e = Writer::create(&dir, "/big", &[2; 32], WriterConfig::new(512 * 1024, 4)).unwrap_err().to_string();
    assert!(e.contains("no room in shared memory") && e.contains("--shm-size"), "{e}");
    let after: Vec<_> = std::fs::read_dir(&dir).unwrap().collect();
    assert_eq!(before.len(), after.len(), "nothing of it is left");
    // What was there still works.
    drop(small);
}
