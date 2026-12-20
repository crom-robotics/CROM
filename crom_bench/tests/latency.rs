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

//! The latency gate of the CI (Aud-25): the publisher and the subscriber of the bench, CROM
//! to CROM through shared memory, under the loads and limits of `limits/latency_ci.csv`: in
//! order, nearly all of them, and in time.

use std::path::PathBuf;
use std::process::{Command, Stdio};

struct Limit {
    workload: String,
    rate_hz: u32,
    seconds: u32,
    p99_us: f64,
}

fn limits() -> Vec<Limit> {
    include_str!("../limits/latency_ci.csv")
        .lines()
        .filter(|l| !l.starts_with('#') && !l.starts_with("workload,") && !l.trim().is_empty())
        .map(|l| {
            let f: Vec<&str> = l.split(',').collect();
            assert_eq!(f.len(), 4, "a line of latency_ci.csv: {l}");
            Limit {
                workload: f[0].to_string(),
                rate_hz: f[1].parse().unwrap(),
                seconds: f[2].parse().unwrap(),
                p99_us: f[3].parse().unwrap(),
            }
        })
        .collect()
}

// A number the bench says in its line of JSON.
fn field(json: &str, name: &str) -> f64 {
    let at = json.find(&format!("\"{name}\":")).unwrap_or_else(|| panic!("no {name} in {json}")) + name.len() + 3;
    let end = json[at..].find([',', '}']).map_or(json.len(), |e| at + e);
    json[at..end].parse().unwrap_or_else(|_| panic!("{name} is not a number in {json}"))
}

fn last_json(bytes: &[u8]) -> String {
    let text = String::from_utf8_lossy(bytes);
    text.lines().rev().find(|l| l.starts_with('{')).unwrap_or_else(|| panic!("no report: {text}")).to_string()
}

#[test]
fn the_limits_of_the_ci_are_read() {
    let all = limits();
    assert!(all.len() >= 2);
    assert!(all.iter().all(|l| l.rate_hz > 0 && l.seconds > 0 && l.p99_us > 0.0));
}

#[test]
fn every_message_arrives_in_order_and_in_time() {
    let dir = PathBuf::from(format!("/dev/shm/crom-bench-latency-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let mut over = Vec::new();
    for (i, l) in limits().iter().enumerate() {
        let topic = format!("/latency_{i}");
        let env = |c: &mut Command| {
            c.env("CROM_SHM_DIR", &dir)
                .env("ROS_DOMAIN_ID", "91")
                .env("CROM_AUTOSTART", "0")
                .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
                .env_remove("ZENOH_SESSION_CONFIG_URI")
                .stdin(Stdio::null())
                .stdout(Stdio::piped())
                .stderr(Stdio::piped());
        };
        let mut sub = Command::new(env!("CARGO_BIN_EXE_crom_bench_sub"));
        sub.args(["--workload", &l.workload, "--topic", &topic, "--warmup", "0.5", "--idle", "1"]);
        sub.args(["--timeout", &(l.seconds + 20).to_string(), "--node", &format!("latency_sub_{i}")]);
        env(&mut sub);
        let sub = sub.spawn().unwrap();
        // The subscriber is there before the first message.
        std::thread::sleep(std::time::Duration::from_millis(500));
        let mut publisher = Command::new(env!("CARGO_BIN_EXE_crom_bench_pub"));
        publisher.args(["--workload", &l.workload, "--rate", &l.rate_hz.to_string()]);
        publisher.args(["--duration", &(f64::from(l.seconds) + 0.5).to_string(), "--topic", &topic]);
        publisher.args(["--readers", "3", "--node", &format!("latency_pub_{i}")]);
        env(&mut publisher);
        let published = publisher.output().unwrap();
        assert!(published.status.success(), "{}", String::from_utf8_lossy(&published.stderr));
        let received = sub.wait_with_output().unwrap();
        assert!(received.status.success(), "{}", String::from_utf8_lossy(&received.stderr));
        let report = last_json(&received.stdout);
        let (count, lost, disorder) =
            (field(&report, "received"), field(&report, "lost"), field(&report, "out_of_order"));
        let p99 = field(&report, "p99_us");
        eprintln!("{} at {} Hz: {count} messages, p99 {p99:.0} us (limit {:.0})", l.workload, l.rate_hz, l.p99_us);
        assert!(count >= f64::from(l.rate_hz * l.seconds) * 0.5, "{}: too few: {report}", l.workload);
        // A plain topic keeps its latest value: a reader that wakes up late (a busy machine)
        // gets the newest one and not the one before. Never one that goes back, and never
        // more than a few gone (a lost wake-up would lose them all).
        assert_eq!(disorder, 0.0, "{}: in order: {report}", l.workload);
        assert!(lost <= (count + lost) * 0.01, "{}: more than 1 % gone: {report}", l.workload);
        if p99 > l.p99_us {
            over.push(format!("{} at {} Hz: p99 {p99:.0} us, over {:.0}", l.workload, l.rate_hz, l.p99_us));
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
    assert!(over.is_empty(), "over the limits of the CI: {over:?}");
}
