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

//! Stopping a run in order. Alone in its file: the request to stop belongs to the process.

use crom::{shutdown, Component, Domain, Schedule, Stop};
use crom_idl::MemorySource;
use std::time::{Duration, Instant};

fn component(dir: &str) -> Component<MemorySource> {
    let domain = Domain::with_dir(7, std::path::Path::new(dir)).unwrap();
    Component::builder("node").domain(domain).interfaces(MemorySource::new()).build().unwrap()
}

#[test]
fn signals_and_requests_stop_a_run_in_order() {
    let dir = format!("/dev/shm/crom-shutdown-test-{}", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut c = component(&dir);
    let slow = Schedule::every(Duration::from_secs(5)).unwrap();

    // A request from the program: seen while sleeping between two cycles of a slow rate.
    let asker = std::thread::spawn(|| {
        std::thread::sleep(Duration::from_millis(100));
        shutdown::request();
    });
    let start = Instant::now();
    let report = c.run(slow, (), |_, _| Ok(())).unwrap();
    asker.join().unwrap();
    assert_eq!((report.stop, report.steps), (Stop::Shutdown, 1));
    assert!(start.elapsed() < Duration::from_secs(2), "the request waited for the next cycle");

    // While it stands, nothing runs.
    assert!(shutdown::requested());
    let report = c.run(slow, (), |_, _| Ok(())).unwrap();
    assert_eq!((report.stop, report.steps), (Stop::Shutdown, 0));
    shutdown::clear();
    assert!(!shutdown::requested());

    // SIGTERM and SIGINT, as the system and the terminal send them. The cycle in
    // progress finishes first.
    for signal in ["-TERM", "-INT"] {
        let pid = std::process::id().to_string();
        let mut finished = 0;
        let start = Instant::now();
        let report = c
            .run(slow, (), |ctx, _| {
                if ctx.cycle() == 1 {
                    let status = std::process::Command::new("kill").args([signal, &pid]).status().unwrap();
                    assert!(status.success());
                    // The signal is here by now; the step goes on to its end.
                    let deadline = Instant::now() + Duration::from_secs(5);
                    while !shutdown::requested() && Instant::now() < deadline {
                        std::thread::sleep(Duration::from_millis(1));
                    }
                    std::thread::sleep(Duration::from_millis(20));
                }
                finished += 1;
                Ok(())
            })
            .unwrap();
        assert_eq!((report.stop, report.steps, finished), (Stop::Shutdown, 1, 1), "{signal}");
        assert!(start.elapsed() < Duration::from_secs(2));
        shutdown::clear();
    }

    // A run told to leave signals alone does not touch them, but still obeys a request.
    let quiet = Schedule::every(Duration::from_millis(1)).unwrap().handle_signals(false);
    let report = c.run(quiet.max_cycles(3), (), |_, _| Ok(())).unwrap();
    assert_eq!((report.stop, report.steps), (Stop::MaxCycles, 3));
    shutdown::request();
    let report = c.run(quiet, (), |_, _| Ok(())).unwrap();
    assert_eq!(report.stop, Stop::Shutdown);
    shutdown::clear();
    drop(c);
    let _ = std::fs::remove_dir_all(&dir);
}
