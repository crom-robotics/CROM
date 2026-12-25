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

//! A thread let go of real time gets back the processors the process was given (systemd's
//! CPUAffinity=, taskset), not every processor of the machine, whichever thread remembered
//! them.

use crom_shm::rt::{current_cpu, ordinary, remember_process_affinity, Pinned};
use std::process::Command;

// The processors the calling thread may run on, as the kernel says.
fn allowed() -> String {
    let status = std::fs::read_to_string("/proc/thread-self/status").unwrap();
    status.lines().find(|l| l.starts_with("Cpus_allowed_list")).unwrap().to_string()
}

#[test]
fn a_thread_let_go_gets_back_the_processors_of_its_process() {
    if std::env::var_os("CROM_AFFINITY_INNER").is_some() {
        let given = allowed();
        std::thread::spawn(move || {
            let pinned = Pinned::enter(current_cpu().unwrap_or(0)).unwrap();
            // Remembered from a pinned thread: the main thread's processors still count.
            remember_process_affinity();
            assert_ne!(allowed(), given, "tied to one processor");
            std::mem::forget(pinned);
            ordinary().unwrap();
            assert_eq!(allowed(), given, "the processors of the process, not all of them");
        })
        .join()
        .unwrap();
        return;
    }
    // Two processors this machine has, given to a child run of this test.
    let cpus = std::thread::available_parallelism().map_or(1, usize::from);
    if cpus < 4 || Command::new("taskset").arg("--version").output().is_err() {
        eprintln!("needs four processors and taskset: not tried");
        return;
    }
    let me = std::env::current_exe().unwrap();
    let out = Command::new("taskset")
        .args(["-c", "2,3"])
        .arg(me)
        .args(["--exact", "a_thread_let_go_gets_back_the_processors_of_its_process", "--nocapture"])
        .env("CROM_AFFINITY_INNER", "1")
        .output()
        .unwrap();
    assert!(out.status.success(), "{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr));
}
