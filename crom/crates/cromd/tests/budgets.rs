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

//! The memory of the daemon at rest (D-31, Aud-26): less than 10 MiB of its own. What counts
//! is its proportional share (PSS): the code of libzenohc and libc is shared with every other
//! process that maps it, and its pages are dropped when memory is short; its resident set
//! counts them whole. Its private dirty memory, what nobody else shares, is said too.

use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

const CROMD: &str = env!("CARGO_BIN_EXE_cromd");

// A field of the smaps_rollup of `pid`, in KiB.
fn kib(pid: u32, field: &str) -> u64 {
    let text = std::fs::read_to_string(format!("/proc/{pid}/smaps_rollup")).unwrap();
    text.lines()
        .find_map(|l| l.strip_prefix(field)?.strip_prefix(':')?.split_whitespace().next()?.parse().ok())
        .unwrap_or_else(|| panic!("no {field} in smaps_rollup"))
}

#[test]
fn the_daemon_at_rest_takes_less_than_ten_mebibytes_of_its_own() {
    let dir = PathBuf::from(format!("/dev/shm/cromd-budget-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let domain = crom::Domain::with_dir(96, &dir).unwrap();
    let mut child = Command::new(CROMD)
        .env("ROS_DOMAIN_ID", "96")
        .env("CROM_SHM_DIR", &dir)
        .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
        .env("CROM_SECURITY_DIR", dir.join("no-security"))
        .env_remove("ZENOH_SESSION_CONFIG_URI")
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let start = Instant::now();
    while !(domain.daemon_network().exists() && domain.daemon_clock().exists()) {
        assert!(start.elapsed() < Duration::from_secs(20), "cromd did not settle");
        std::thread::sleep(Duration::from_millis(50));
    }
    // At rest: what it made on starting is made.
    std::thread::sleep(Duration::from_secs(2));
    let pid = child.id();
    let (rss, pss, private) = (kib(pid, "Rss"), kib(pid, "Pss"), kib(pid, "Private_Dirty"));
    let _ = child.kill();
    let _ = child.wait();
    let _ = std::fs::remove_dir_all(&dir);
    println!("cromd at rest: resident {rss} KiB, its share {pss} KiB, private and dirty {private} KiB");
    // The budget is of what runs on a robot: a build without optimizations has more code.
    if cfg!(debug_assertions) {
        println!("(a debug build: the budget is checked in release, as the CI does)");
        return;
    }
    assert!(pss < 10 * 1024, "cromd at rest takes {pss} KiB of its own: more than 10 MiB (D-31)");
}
