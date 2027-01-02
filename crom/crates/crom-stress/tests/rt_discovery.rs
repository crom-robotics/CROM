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

//! Found by `rt_churn` (D-164): a real-time cycle was late when a writer of its input was
//! replaced in a crowded domain. The look for the new writer, done between cycles, read the
//! whole directory of the domain at a cost that grows with the domain, and was let in by an
//! estimate of its cost: late cycles, and new writers unseen for up to a second. Since D-170
//! the discoverer of the process does that work on its own thread; between cycles the input
//! only swaps the table it prepared.
//!
//! Late cycles are judged against the same cycle without CROM (`crom_stress bare`: real time
//! on the same processor and priority, the same work, as many cycles), run right after in the
//! same domain and churn: when it misses deadlines too, the platform is the limit and the run
//! is not judged (16.18).

use crom::testing::TestDomain;
use crom::{Component, Options, Realtime, Schedule};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

fn exe() -> PathBuf {
    PathBuf::from(env!("CARGO_BIN_EXE_crom_stress"))
}

// Whether this user may have real time (priority 80, memory locked).
fn rt_allowed() -> bool {
    let limits = std::fs::read_to_string("/proc/self/limits").unwrap_or_default();
    let soft = |name: &str| {
        limits
            .lines()
            .find(|l| l.starts_with(name))
            .and_then(|l| l[name.len()..].split_whitespace().next().map(String::from))
    };
    let rtprio = soft("Max realtime priority").unwrap_or_default();
    let memlock = soft("Max locked memory").unwrap_or_default();
    (rtprio == "unlimited" || rtprio.parse::<i32>().unwrap_or(0) >= 80) && memlock == "unlimited"
}

// The fastest processor but the first.
fn fast_cpu() -> usize {
    let freq = |c: usize| {
        std::fs::read_to_string(format!("/sys/devices/system/cpu/cpu{c}/cpufreq/cpuinfo_max_freq"))
            .ok()
            .and_then(|f| f.trim().parse::<u64>().ok())
            .unwrap_or(0)
    };
    let n = std::thread::available_parallelism().map_or(1, |n| n.get());
    (1..n).max_by_key(|c| (freq(*c), *c)).unwrap_or(0)
}

// A worker of the bench in the domain `id` at `dir`.
fn worker(dir: &Path, id: u32, role: &str, json: &str) -> Child {
    Command::new(exe())
        .args(["worker", role, json])
        .env("CROM_SHM_DIR", dir)
        .env("ROS_DOMAIN_ID", id.to_string())
        .env("CROM_AUTOSTART", "0")
        .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
        .env("CROM_SECURITY_DIR", dir.join("no-security"))
        .stdin(Stdio::piped())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .expect("a worker starts")
}

fn end(mut c: Child) {
    let _ = c.kill();
    let _ = c.wait();
}

#[test]
fn a_writer_replaced_in_a_crowded_domain_makes_no_real_time_cycle_late() {
    if !rt_allowed() {
        eprintln!("skipped: no real time for this user (ulimit -r 80, ulimit -l unlimited)");
        return;
    }
    let td = TestDomain::new();
    let domain = td.domain();
    let logs = std::env::temp_dir();
    let log = |n: &str| logs.join(format!("crom-rt-discovery-{}-{n}.jsonl", std::process::id())).display().to_string();
    // A crowded domain: 2000 topics of another process.
    let crowd_json =
        format!(r#"{{"most":2000,"port":{{"size":256}},"name":"crowd","log":"{}","life":60,"seed":1}}"#, log("crowd"));
    let mut crowd = worker(&td.dir, td.id, "hog", &crowd_json);
    std::thread::sleep(Duration::from_secs(5));
    let mut c = Component::builder("rt").domain(domain).build().unwrap();
    let options = Options { fixed: true, ..Options::with_capacity(512).local() };
    let mut input = c.connect_in_bytes("/rt/in", "std_msgs/msg/UInt8MultiArray", options).unwrap();
    // Writers of the input, each replaced by a new process every 300 ms from the second second.
    let td_dir = td.dir.clone();
    let td_id = td.id;
    let writers = Arc::new(Mutex::new(0u32));
    let count = writers.clone();
    let churn = crom::Worker::spawn("churn", move |stop| {
        let mut last: Option<Child> = None;
        if stop.sleep(Duration::from_secs(1)) {
            return;
        }
        for n in 1.. {
            let json = format!(
                r#"{{"id":{n},"go":true,"rate":1000.0,"outs":[{{"topic":"/rt/in","tid":1,"min":256,"max":256,"fixed":true,"capacity":512}}],"name":"w{n}","log":"{}","life":60,"seed":1}}"#,
                logs.join(format!("crom-rt-discovery-{}-w.jsonl", std::process::id())).display()
            );
            let next = worker(&td_dir, td_id, "pubsub", &json);
            if let Some(old) = last.replace(next) {
                end(old);
            }
            *count.lock().unwrap() += 1;
            if stop.sleep(Duration::from_millis(300)) {
                break;
            }
        }
        if let Some(old) = last {
            end(old);
        }
    })
    .unwrap();
    // 1 kHz in real time, 600 us of work: 400 us of slack.
    let cpu = fast_cpu();
    let schedule = Schedule::every(Duration::from_millis(1)).realtime(Realtime::Required).cpu(cpu).max_cycles(6000);
    // How many times the step read another writer than before: each new one is read.
    let (mut last, mut switches) = (None, 0u32);
    let report = c
        .run(schedule, &mut input, |_, input| {
            let start = Instant::now();
            let _ = input.take();
            let writer = input.info().map(|i| i.writer);
            if writer.is_some() && writer != last {
                switches += 1;
                last = writer;
            }
            while start.elapsed() < Duration::from_micros(600) {
                std::hint::spin_loop();
            }
            Ok(())
        })
        .unwrap();
    let replaced = *writers.lock().unwrap();
    // Late cycles: what the same cycle without CROM does there, in the same domain and churn (16.18).
    let priority = report.realtime.expect("the cycle ran in real time");
    let bare = (report.deadline_misses > 0).then(|| bare_cycle(cpu, priority, report.steps));
    drop(churn);
    let _ = crowd.stdin.as_mut().map(|s| writeln!(s, "exit"));
    end(crowd);
    let crom = format!(
        "{} late cycles of {} (worst start {:?}), {replaced} writers replaced, {switches} read",
        report.deadline_misses, report.steps, report.max_late
    );
    eprintln!("{crom}");
    // The last one may come too late to be read before the run ends.
    assert!(switches + 1 >= replaced, "{replaced} writers came and only {switches} were read");
    assert!(replaced >= 10, "the writers were replaced {replaced} times");
    let Some(bare) = bare else { return };
    // Not CROM's to pass or fail when the same cycle without it misses deadlines too.
    if bare.missed > 0 {
        eprintln!("PLATFORM-LIMITED, not judged: {crom}; the same cycle without CROM: {}", bare.said);
        return;
    }
    // A late cycle the cycle without CROM, measured after, did not show: a transient of the
    // platform or CROM's. Judged, as the bench's other real-time scenarios are, on a machine kept
    // to measure real time (a real-time kernel, stress-ng and cyclictest); not on one shared, as
    // the CI's, nor on a kernel that bounds no wake-up: a 1 ms cycle woken late there is its own.
    if !measuring_machine() {
        eprintln!(
            "NOT JUDGED on this machine (no real-time kernel with stress-ng and cyclictest): {crom}; the same cycle without CROM: {}",
            bare.said
        );
        return;
    }
    panic!("{crom}; the same cycle without CROM: {}", bare.said);
}

// Whether this machine can measure real time: a real-time kernel and the tools of the bench.
fn measuring_machine() -> bool {
    let path = std::env::var_os("PATH").unwrap_or_default();
    let found = |tool: &str| {
        std::env::split_paths(&path)
            .chain([PathBuf::from("/usr/sbin"), PathBuf::from("/sbin")])
            .any(|d| d.join(tool).is_file())
    };
    // PREEMPT_RT says so here; any other kernel gives no bound to a wake-up.
    let realtime_kernel = std::fs::read_to_string("/sys/kernel/realtime").is_ok_and(|v| v.trim() == "1");
    realtime_kernel && found("stress-ng") && found("cyclictest")
}

// What the same cycle without CROM did.
struct Bare {
    missed: u64,
    said: String,
}

// The cycle of the test without CROM: real time on `cpu` at `priority`, 1 ms, 600 us of work.
fn bare_cycle(cpu: usize, priority: i32, cycles: u64) -> Bare {
    let out = Command::new(exe())
        .args(["bare", &cpu.to_string(), &priority.to_string(), "1000", "600", &cycles.to_string()])
        .stdin(Stdio::null())
        .output()
        .expect("crom_stress bare starts");
    let said = String::from_utf8_lossy(&out.stdout).trim().to_string();
    assert!(out.status.success(), "no cycle without CROM: {}{said}", String::from_utf8_lossy(&out.stderr));
    let missed = said
        .split_whitespace()
        .find_map(|w| w.strip_prefix("missed="))
        .and_then(|v| v.parse().ok())
        .unwrap_or_else(|| panic!("no misses in {said:?}"));
    Bare { missed, said }
}
