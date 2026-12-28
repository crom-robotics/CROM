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

use crom::{Component, Domain, Schedule, Stop};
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
    let slow = Schedule::every(Duration::from_secs(5));

    // A request from the program: seen while sleeping between two cycles of a slow rate.
    let asker = std::thread::spawn(|| {
        std::thread::sleep(Duration::from_millis(100));
        crom::shutdown("test");
    });
    let start = Instant::now();
    let report = c.run(slow, (), |_, _| Ok(())).unwrap();
    asker.join().unwrap();
    assert_eq!((report.stop, report.steps), (Stop::Shutdown, 1));
    assert!(start.elapsed() < Duration::from_secs(2), "the request waited for the next cycle");

    // While it stands, nothing runs.
    assert!(!crom::ok());
    let report = c.run(slow, (), |_, _| Ok(())).unwrap();
    assert_eq!((report.stop, report.steps), (Stop::Shutdown, 0));
    crom::clear_shutdown();
    assert!(crom::ok());

    // SIGTERM and SIGINT, as the system and the terminal send them. The cycle in
    // progress finishes first.
    for signal in ["-TERM", "-INT"] {
        let pid = std::process::id().to_string();
        let mut finished = 0;
        let start = Instant::now();
        let report = c
            .run(slow, (), |ctx, _| {
                if ctx.number() == 1 {
                    let status = std::process::Command::new("kill").args([signal, &pid]).status().unwrap();
                    assert!(status.success());
                    // The signal is here by now; the step goes on to its end.
                    let deadline = Instant::now() + Duration::from_secs(5);
                    while crom::ok() && Instant::now() < deadline {
                        std::thread::sleep(Duration::from_millis(1));
                    }
                    std::thread::sleep(Duration::from_millis(20));
                }
                finished += 1;
                Ok(())
            })
            .unwrap();
        assert_eq!((report.stop, report.steps, finished), (Stop::Shutdown, 1, 1), "{signal}");
        let number = if signal == "-TERM" { 15 } else { 2 };
        assert_eq!(crom::why(), Some(crom::Why::Signal(number)), "what stopped it");
        assert!(start.elapsed() < Duration::from_secs(2));
        crom::clear_shutdown();
    }

    // A run told to leave signals alone does not touch them, but still obeys a request.
    let quiet = Schedule::every(Duration::from_millis(1)).handle_signals(false);
    let report = c.run(quiet.max_cycles(3), (), |_, _| Ok(())).unwrap();
    assert_eq!((report.stop, report.steps), (Stop::MaxCycles, 3));
    crom::shutdown("test");
    let report = c.run(quiet, (), |_, _| Ok(())).unwrap();
    assert_eq!(report.stop, Stop::Shutdown);
    crom::clear_shutdown();
    drop(c);
    let _ = std::fs::remove_dir_all(&dir);
}

// Only as a child of the test below: a declared schedule at 1 Hz in a process of its own
// (D-174), which takes the signals as any run.
#[test]
fn child_declared_until_a_signal() {
    let Ok(dir) = std::env::var("CROM_TEST_DECLARED_DIR") else { return };
    crom::init();
    let c = component(&dir);
    let mut own = c.schedule(Schedule::hz(1.0)).unwrap();
    own.step((), |_, _| {
        println!("STEP");
        // The signal comes while the step works: the cycle in progress finishes first.
        std::thread::sleep(Duration::from_millis(100));
        Ok(())
    })
    .unwrap();
    let reports = crom::run(&[&c], vec![own], vec![]).unwrap();
    assert_eq!((reports.activities[0].stop, reports.activities[0].steps), (Stop::Shutdown, 1), "{reports:?}");
}

// The signal comes in the middle of a step: the step ends, the run ends, the process ends.
#[test]
fn a_process_with_a_declared_schedule_ends_soon_after_a_signal() {
    let dir = format!("/dev/shm/crom-shutdown-declared-child-{}", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut child = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "child_declared_until_a_signal", "--test-threads=1", "--nocapture", "-q"])
        .env("CROM_TEST_DECLARED_DIR", &dir)
        .stdout(std::process::Stdio::piped())
        .stderr(std::process::Stdio::inherit())
        .spawn()
        .unwrap();
    let mut out = std::io::BufReader::new(child.stdout.take().unwrap());
    let mut line = String::new();
    while !line.contains("STEP") {
        line.clear();
        assert!(std::io::BufRead::read_line(&mut out, &mut line).unwrap() > 0, "no step");
    }
    let start = Instant::now();
    let pid = child.id().to_string();
    assert!(std::process::Command::new("kill").args(["-INT", &pid]).status().unwrap().success());
    let status = child.wait().unwrap();
    assert!(status.success());
    assert!(start.elapsed() < Duration::from_millis(500), "it took {:?} to end", start.elapsed());
    let _ = std::fs::remove_dir_all(&dir);
}
