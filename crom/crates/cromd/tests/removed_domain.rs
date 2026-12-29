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

//! A daemon whose domain was removed (by a test, a tool, a person) does not make it again,
//! while it looks nor when it stops.

use crom::Domain;
use crom_zenoh::session::Config;
use cromd::{Gateway, GatewayConfig};
use std::net::TcpListener;
use std::path::PathBuf;
use std::time::{Duration, Instant};

// What Linux says of a directory that is not empty (ErrorKind::DirectoryNotEmpty needs Rust 1.83).
const ENOTEMPTY: i32 = 39;

#[test]
fn a_daemon_does_not_make_a_removed_domain_again() {
    let dir = PathBuf::from(format!("/dev/shm/cromd-removed-test-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let gateway = (0..10)
        .find_map(|_| {
            let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
            let mut config = GatewayConfig::new(
                Domain::with_dir(66, &dir).unwrap(),
                Config::listening_peer(&format!("tcp/127.0.0.1:{port}")),
            );
            config.scan_period = Duration::from_millis(10);
            Gateway::start(config).ok()
        })
        .expect("a gateway");
    // Until it keeps the record of who did what: every part of it is running.
    let deadline = Instant::now() + Duration::from_secs(10);
    while !dir.join("audit.kept").exists() {
        assert!(Instant::now() < deadline, "the record is not kept");
        std::thread::sleep(Duration::from_millis(10));
    }
    std::fs::remove_dir_all(&dir).unwrap();
    // It goes on looking a while, then stops.
    std::thread::sleep(Duration::from_millis(300));
    let looking = dir.exists();
    drop(gateway);
    std::thread::sleep(Duration::from_millis(100));
    let left =
        |d: &PathBuf| std::fs::read_dir(d).map(|r| r.filter_map(Result::ok).map(|e| e.file_name()).collect::<Vec<_>>());
    assert!(!looking, "made again while it looked");
    assert!(!dir.exists(), "made again when it stopped: {:?}", left(&dir));
}

#[test]
fn a_daemon_stopped_right_after_its_domain_was_removed_does_not_make_it_again() {
    for round in 0..20 {
        let dir = PathBuf::from(format!("/dev/shm/cromd-removed-now-{}-{round}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let gateway = (0..10)
            .find_map(|_| {
                let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
                let mut config = GatewayConfig::new(
                    Domain::with_dir(66, &dir).unwrap(),
                    Config::listening_peer(&format!("tcp/127.0.0.1:{port}")),
                );
                config.scan_period = Duration::from_millis(10);
                Gateway::start(config).ok()
            })
            .expect("a gateway");
        // Sometimes before its first look ends, sometimes after. Its ports may still be making
        // their files meanwhile (the discoverer connects them on its own thread, D-170): the
        // removal is tried again until the directory is gone, as whoever removes it would.
        std::thread::sleep(Duration::from_millis(round * 3));
        let mut tries = 0;
        while let Err(e) = std::fs::remove_dir_all(&dir) {
            tries += 1;
            assert!(tries < 100 && e.raw_os_error() == Some(ENOTEMPTY), "round {round}: {e}");
            std::thread::sleep(Duration::from_millis(2));
        }
        drop(gateway);
        std::thread::sleep(Duration::from_millis(50));
        let left = std::fs::read_dir(&dir).map(|r| r.filter_map(Result::ok).map(|e| e.file_name()).collect::<Vec<_>>());
        let _ = std::fs::remove_dir_all(&dir);
        assert!(left.is_err(), "round {round}: made again: {left:?}");
    }
}
