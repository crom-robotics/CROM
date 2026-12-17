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

//! What waiting for an answer costs (D-118 C, measured as D-96): the times the waiting thread
//! is woken while a component takes 300 ms to answer a request of its status page. Looking
//! every 200 us woke it about 1500 times; a bell wakes it a few times (a look every 20 ms at
//! most, to see that the component lives).

use crom_shm::StatusWriter;
use std::time::{Duration, Instant};

// How many times this thread gave up the processor by itself: each, a wake-up after.
fn wakeups() -> u64 {
    let status = std::fs::read_to_string("/proc/thread-self/status").unwrap();
    let line = status.lines().find(|l| l.starts_with("voluntary_ctxt_switches:")).unwrap();
    line.split_whitespace().nth(1).unwrap().parse().unwrap()
}

#[test]
fn waiting_for_an_answer_wakes_the_waiter_a_few_times_not_thousands() {
    let dir = std::env::temp_dir().join(format!("crom-bell-cost-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let page = StatusWriter::create(&dir, "slow").unwrap();
    let path = page.path().to_path_buf();
    let answerer = std::thread::spawn(move || {
        let taken = loop {
            if let Some(asked) = page.take() {
                break asked;
            }
            std::thread::sleep(Duration::from_millis(1));
        };
        std::thread::sleep(Duration::from_millis(300));
        page.complete(taken.0, 42);
        page
    });
    let (before, start) = (wakeups(), Instant::now());
    let answer = crom_shm::request(&path, 7, Duration::from_secs(10)).unwrap();
    let (woken, took) = (wakeups() - before, start.elapsed());
    drop(answerer.join().unwrap());
    let _ = std::fs::remove_dir_all(&dir);
    eprintln!("bell cost: {woken} wake-ups in {took:?}");
    assert_eq!(answer, 42);
    assert!(took < Duration::from_millis(400), "answered when it was: {took:?}");
    assert!(woken <= 40, "{woken} wake-ups to wait 300 ms");
}
