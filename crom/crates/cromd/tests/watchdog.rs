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

//! Under systemd (Aud-9): cromd says it is ready once it serves, that it is alive while its
//! threads answer, and that it stops when it is asked to.

use std::os::unix::net::UnixDatagram;
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

const CROMD: &str = env!("CARGO_BIN_EXE_cromd");

// What systemd is told, in order, until `last` comes or the time is up.
fn told_until(socket: &UnixDatagram, last: &str, limit: Duration) -> Vec<String> {
    let deadline = Instant::now() + limit;
    let mut told = Vec::new();
    let mut buffer = [0u8; 256];
    while Instant::now() < deadline {
        socket
            .set_read_timeout(Some(deadline.saturating_duration_since(Instant::now()).max(Duration::from_millis(1))))
            .unwrap();
        match socket.recv(&mut buffer) {
            Ok(n) => {
                let said = String::from_utf8_lossy(&buffer[..n]).into_owned();
                let done = said == last;
                told.push(said);
                if done {
                    break;
                }
            }
            Err(_) => break,
        }
    }
    told
}

#[test]
fn systemd_is_told_it_is_ready_alive_and_stopping() {
    let dir = PathBuf::from(format!("/dev/shm/cromd-watchdog-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("notify");
    let socket = UnixDatagram::bind(&path).unwrap();
    let mut child = Command::new(CROMD)
        .env("ROS_DOMAIN_ID", "94")
        .env("CROM_SHM_DIR", dir.join("shm"))
        .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
        .env("CROM_SECURITY_DIR", dir.join("no-security"))
        .env("NOTIFY_SOCKET", &path)
        // A watchdog of 6 s: rounds every 2 s, twice what its threads take to look.
        .env("WATCHDOG_USEC", "6000000")
        .env_remove("WATCHDOG_PID")
        .env_remove("ZENOH_SESSION_CONFIG_URI")
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let told = told_until(&socket, "WATCHDOG=1", Duration::from_secs(20));
    assert_eq!(told.first().map(String::as_str), Some("READY=1"), "{told:?}");
    assert_eq!(told.last().map(String::as_str), Some("WATCHDOG=1"), "alive while its threads answer: {told:?}");
    // And again, round after round.
    let again = told_until(&socket, "WATCHDOG=1", Duration::from_secs(8));
    assert_eq!(again, ["WATCHDOG=1"]);
    assert!(Command::new("kill").args(["-TERM", &child.id().to_string()]).status().unwrap().success());
    let told = told_until(&socket, "STOPPING=1", Duration::from_secs(10));
    assert_eq!(told.last().map(String::as_str), Some("STOPPING=1"), "{told:?}");
    let deadline = Instant::now() + Duration::from_secs(10);
    while child.try_wait().unwrap().is_none() {
        assert!(Instant::now() < deadline, "cromd did not leave when asked");
        std::thread::sleep(Duration::from_millis(20));
    }
    let _ = std::fs::remove_dir_all(&dir);
}
