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

//! Every scenario of the stress bench at the quick level (D-164), one at a time. The seed
//! is 1 unless `CROM_STRESS_SEED` says; a failure names the report with its seed and logs.

use std::path::PathBuf;
use std::process::Command;
use std::sync::Mutex;

// Scenarios measure and kill processes: never two at once.
static ONE_AT_A_TIME: Mutex<()> = Mutex::new(());

fn exe() -> PathBuf {
    PathBuf::from(env!("CARGO_BIN_EXE_crom_stress"))
}

// The daemon next to the bench, built if it is not there yet.
fn cromd() -> PathBuf {
    let path = exe().with_file_name("cromd");
    if !path.is_file() {
        let mut c = Command::new(env!("CARGO"));
        c.args(["build", "-q", "-p", "cromd"]);
        if exe().components().any(|c| c.as_os_str() == "release") {
            c.arg("--release");
        }
        let built = c.status().map(|s| s.success()).unwrap_or(false);
        assert!(built && path.is_file(), "cannot build cromd for the bench");
    }
    path
}

fn run(scenario: &str) {
    let _one = ONE_AT_A_TIME.lock().unwrap_or_else(|e| e.into_inner());
    let seed = std::env::var("CROM_STRESS_SEED").unwrap_or_else(|_| "1".to_string());
    let out = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("crom_stress");
    let result = Command::new(exe())
        .args(["run", scenario, "--level", "quick", "--seed", &seed, "--cromd"])
        .arg(cromd())
        .arg("--out")
        .arg(&out)
        .output()
        .expect("the bench runs");
    print!("{}", String::from_utf8_lossy(&result.stdout));
    eprint!("{}", String::from_utf8_lossy(&result.stderr));
    assert!(
        result.status.success(),
        "{scenario} failed with seed {seed}: see {}",
        out.join(scenario).join("report.txt").display()
    );
}

#[test]
fn many_topics() {
    run("many_topics");
}

#[test]
fn max_readers() {
    run("max_readers");
}

#[test]
fn big_messages() {
    run("big_messages");
}

#[test]
fn many_services() {
    run("many_services");
}

#[test]
fn high_rate() {
    run("high_rate");
}

#[test]
fn kill_writers() {
    run("kill_writers");
}

#[test]
fn kill_readers() {
    run("kill_readers");
}

#[test]
fn kill_daemon() {
    run("kill_daemon");
}

#[test]
fn exhaustion() {
    run("exhaustion");
}

// In a mount namespace of its own with a small tmpfs (untested, and passing, where the user
// cannot make one). Fails until a component of a domain first used while shared memory is
// full is refused instead of killed by SIGBUS, and a refused output leaves no file (tests/found.rs).
#[ignore = "pending: crom-shm map.rs reserve and registry.rs Registry::create when shared memory is full (tests/found.rs)"]
#[test]
fn shm_full() {
    run("shm_full");
}

#[test]
fn remap_storm() {
    run("remap_storm");
}

#[test]
fn churn() {
    run("churn");
}

#[test]
fn lifecycle_100hz() {
    run("lifecycle_100hz");
}

#[test]
fn reconfigure() {
    run("reconfigure");
}

#[test]
fn mode_storm() {
    run("mode_storm");
}

// Fails now and then until a writer killed but not yet collected is gone, not corrupt memory
// (crom-shm sealed.rs, a_writer_that_ended_but_is_not_collected_yet_is_gone_not_corrupt).
#[test]
fn soak() {
    run("soak");
}

#[test]
fn rt_under_load() {
    run("rt_under_load");
}

#[test]
fn nonrt_under_load() {
    run("nonrt_under_load");
}

// Two network namespaces (untested, and passing, where the user cannot make them or there is no
// rmw_zenohd). Fails until results of actions that end in another order than they were asked
// for reach their client, and the gateway sends the first message of a slot (tests/found.rs).
#[ignore = "pending: crom/src/service.rs BytesClient::take and cromd/src/gateway.rs Forwarder::run (tests/found.rs)"]
#[test]
fn two_machines() {
    run("two_machines");
}

// Untested, and passing, where the user cannot make network namespaces or there is no ROS 2
// with rclpy and rmw_zenoh.
#[test]
fn ros2_bridge_load() {
    run("ros2_bridge_load");
}

// Fails now and then until finding a new writer between real-time cycles fits the wait
// (tests/rt_discovery.rs).
#[ignore = "pending: writer discovery runs on the real-time thread between cycles (design D-170)"]
#[test]
fn rt_churn() {
    run("rt_churn");
}
