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

//! D-193: cromd's way in and out of ROS 2 under real-time scheduling. Each case runs in a
//! process of its own: Zenoh makes its threads once per process, with the scheduling of the
//! thread that opened the first session.

#![allow(dead_code, unused_imports)]

include!("support/gateway_fixture.rs");

use std::process::{Command, Stdio};

const CASE: &str = "CROMD_TEST_REALTIME_CASE";

// Name, policy and real-time priority of every thread of this process (fields 40 and 41 of
// its stat, counted after the name, which may hold spaces).
fn threads() -> Vec<(String, i64, i64)> {
    let mut out = Vec::new();
    for task in std::fs::read_dir("/proc/self/task").unwrap().flatten() {
        let Ok(stat) = std::fs::read_to_string(task.path().join("stat")) else { continue };
        let name = std::fs::read_to_string(task.path().join("comm")).unwrap_or_default().trim().to_string();
        let Some((_, rest)) = stat.rsplit_once(") ") else { continue };
        let fields: Vec<&str> = rest.split_whitespace().collect();
        // `rest` starts at field 3.
        let (priority, policy) = (fields[40 - 3].parse().unwrap(), fields[41 - 3].parse().unwrap());
        out.push((name, policy, priority));
    }
    out
}

// The threads that carry messages between the domain and ROS 2: Zenoh's and the forwarders.
fn carries_messages(name: &str) -> bool {
    ["rx-", "tx-", "net-", "acc-", "app-"].iter().any(|p| name.starts_with(p)) || name == "cromd-forward"
}

// The daemon's own threads, which must stay ordinary whatever happens.
fn of_the_daemon(name: &str) -> bool {
    (name.starts_with("cromd-") || name.starts_with("crom-")) && name != "cromd-forward"
}

// Whether this process may take a real-time priority, tried on a thread of its own.
fn allowed() -> bool {
    std::thread::spawn(|| crom_shm::rt::Prioritized::enter(1).is_ok()).join().unwrap()
}

// A local writer read outside, so that the gateway has a forwarder; the threads while it runs.
fn with_a_forwarder(f: &Fixture) -> Vec<(String, i64, i64)> {
    let mut c = f.component("/", "rt_writer");
    let mut out = c.connect_out::<Text>("/rt_out").unwrap();
    let (_token, _sub, rx) = f.external_subscriber("/rt_out", TEXT);
    eventually("data from the local writer outside", || {
        out.set(&Text("relayed".into())).unwrap();
        rx.recv_timeout(Duration::from_millis(50)).ok()
    });
    threads()
}

fn all_ordinary(threads: &[(String, i64, i64)]) {
    for (name, policy, priority) in threads {
        assert_eq!((*policy, *priority), (0, 0), "{name} is not ordinary: {threads:?}");
    }
}

// Entry point of the helper processes of the tests below. Does nothing in a normal run.
#[test]
fn case_entry() {
    let Ok(case) = std::env::var(CASE) else { return };
    match case.as_str() {
        "on" => {
            let permitted = allowed();
            let threads = with_a_forwarder(&Fixture::new());
            if !permitted {
                all_ordinary(&threads);
                println!("case on: not allowed here");
                return;
            }
            let relay: Vec<_> = threads.iter().filter(|(n, ..)| carries_messages(n)).collect();
            assert!(relay.iter().any(|(n, ..)| n.starts_with("rx-")), "no receiving thread of Zenoh: {threads:?}");
            assert!(relay.iter().any(|(n, ..)| n == "cromd-forward"), "no forwarder: {threads:?}");
            for (name, policy, priority) in &relay {
                assert_eq!(
                    (*policy, *priority),
                    (i64::from(libc::SCHED_FIFO), i64::from(cromd::RELAY_PRIORITY)),
                    "{name} carries messages and is not at the relay priority: {threads:?}"
                );
            }
            let own: Vec<_> = threads.iter().filter(|(n, ..)| of_the_daemon(n)).cloned().collect();
            assert!(!own.is_empty(), "no thread of the daemon: {threads:?}");
            all_ordinary(&own);
            println!("case on: ok");
        }
        "off" => {
            all_ordinary(&with_a_forwarder(&Fixture::ordinary()));
            println!("case off: ok");
        }
        "refused" => {
            // From here on this process may not ask for real time.
            let none = libc::rlimit { rlim_cur: 0, rlim_max: 0 };
            // SAFETY: a system call on a plain structure.
            assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_RTPRIO, &none) }, 0);
            if allowed() {
                println!("case refused: allowed whatever the limit says");
                return;
            }
            // It still works, with ordinary scheduling.
            all_ordinary(&with_a_forwarder(&Fixture::new()));
            println!("case refused: ok");
        }
        other => panic!("no case {other}"),
    }
}

// Runs one case in a process of its own; its output, and whether it passed.
fn run_case(case: &str) -> (bool, String) {
    let output = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "case_entry", "--nocapture", "--test-threads=1"])
        .env(CASE, case)
        .stderr(Stdio::piped())
        .output()
        .unwrap();
    let text = String::from_utf8_lossy(&output.stdout).to_string() + &String::from_utf8_lossy(&output.stderr);
    (output.status.success(), text)
}

#[test]
fn the_way_in_and_out_of_ros2_runs_at_the_relay_priority() {
    let (passed, text) = run_case("on");
    assert!(passed, "{text}");
    if text.contains("case on: not allowed here") {
        assert!(std::env::var_os("CROM_REQUIRE_RT").is_none(), "CROM_REQUIRE_RT: {text}");
        println!("skipped: this machine does not allow real-time scheduling");
        return;
    }
    assert!(text.contains("case on: ok"), "{text}");
}

#[test]
fn without_real_time_every_thread_is_ordinary() {
    let (passed, text) = run_case("off");
    assert!(passed && text.contains("case off: ok"), "{text}");
}

#[test]
fn refused_real_time_it_says_so_and_carries_messages_anyway() {
    let (passed, text) = run_case("refused");
    assert!(passed, "{text}");
    if text.contains("allowed whatever the limit says") {
        println!("skipped: this user is allowed real time whatever the limit says");
        return;
    }
    assert!(text.contains("case refused: ok"), "{text}");
    assert!(text.contains("runs with ordinary scheduling"), "it did not say so: {text}");
}
