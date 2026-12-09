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

//! `cromd` asked to stop (SIGTERM, SIGINT) leaves in order: it removes what it wrote in the
//! domain and lets another take it.

use crom_core::domain::Domain;
use crom_core::graph::GraphSnapshot;
use crom_shm::FileLock;
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

const CROMD: &str = env!("CARGO_BIN_EXE_cromd");

fn until(what: &str, limit: Duration, mut f: impl FnMut() -> bool) {
    let deadline = Instant::now() + limit;
    while !f() {
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(20));
    }
}

fn stops_in_order(signal: i32) {
    let dir = PathBuf::from(format!("/dev/shm/cromd-shutdown-{}-{signal}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let domain = Domain::with_dir(93, &dir).unwrap();
    let mut child = Command::new(CROMD)
        .env("ROS_DOMAIN_ID", "93")
        .env("CROM_SHM_DIR", &dir)
        .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
        .env("CROM_SECURITY_DIR", dir.join("no-security"))
        .env_remove("ZENOH_SESSION_CONFIG_URI")
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    until("cromd to settle", Duration::from_secs(20), || {
        domain.daemon_network().exists() && domain.daemon_clock().exists() && GraphSnapshot::path(&dir).exists()
    });
    assert!(FileLock::is_held(&domain.daemon_lock()).unwrap());

    // SIGTERM is what crom daemon stop sends; SIGINT what systemd does (KillSignal=SIGINT).
    let name = if signal == SIGINT { "-INT" } else { "-TERM" };
    assert!(Command::new("kill").args([name, &child.id().to_string()]).status().unwrap().success());
    let deadline = Instant::now() + Duration::from_secs(10);
    let status = loop {
        if let Some(s) = child.try_wait().unwrap() {
            break s;
        }
        assert!(Instant::now() < deadline, "cromd did not leave when asked");
        std::thread::sleep(Duration::from_millis(20));
    };
    assert!(status.success(), "it leaves in order, not killed: {status:?}");
    for (what, path) in [
        ("what it said of the network", domain.daemon_network()),
        ("what it said of the clock", domain.daemon_clock()),
        ("the snapshot of the graph", GraphSnapshot::path(&dir)),
    ] {
        assert!(!path.exists(), "{what} is left: {}", path.display());
    }
    assert!(!FileLock::is_held(&domain.daemon_lock()).unwrap(), "the domain is free for another");
    let _ = std::fs::remove_dir_all(&dir);
}

const SIGINT: i32 = 2;

#[test]
fn sigterm_stops_it_in_order() {
    stops_in_order(15);
}

#[test]
fn sigint_stops_it_in_order() {
    stops_in_order(SIGINT);
}
