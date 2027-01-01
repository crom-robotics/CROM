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

//! Starting and stopping a program (D-129): one test, because the stop is of the process.

use crom::{Component, Domain, Rate, Why};
use crom_idl::MemorySource;
use std::time::{Duration, Instant};

#[test]
fn a_program_goes_on_until_asked_and_says_why() {
    // Nothing asked: go on, nothing to say.
    assert!(crom::ok());
    assert_eq!(crom::why(), None);

    // The program asks: the first cause stays, what it said with it.
    crom::shutdown("battery low");
    assert!(!crom::ok());
    crom::shutdown("another");
    assert_eq!(crom::why(), Some(Why::Requested("battery low".into())));
    assert_eq!(crom::why().unwrap().to_string(), "asked by the program: battery low");
    crom::clear_shutdown();
    assert!(crom::ok() && crom::why().is_none(), "cleared");
    crom::shutdown("");
    assert_eq!(crom::why().unwrap().to_string(), "asked by the program");
    crom::clear_shutdown();

    // A signal: the first one asks for the stop; what it was is said.
    crom::init();
    let pid = std::process::id().to_string();
    assert!(std::process::Command::new("kill").args(["-INT", &pid]).status().unwrap().success());
    let deadline = Instant::now() + Duration::from_secs(5);
    while crom::ok() && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(1));
    }
    assert_eq!(crom::why(), Some(Why::Signal(2)));
    assert_eq!(crom::why().unwrap().to_string(), "SIGINT (Ctrl-C)");
    // The same signal again at once (a terminal and `ros2 run` both give it): one request.
    assert!(std::process::Command::new("kill").args(["-INT", &pid]).status().unwrap().success());
    assert!(std::process::Command::new("kill").args(["-INT", &pid]).status().unwrap().success());
    std::thread::sleep(Duration::from_millis(50));
    assert_eq!(crom::why(), Some(Why::Signal(2)));
    // A request after the signal does not hide it.
    crom::shutdown("later");
    assert_eq!(crom::why(), Some(Why::Signal(2)));
    crom::clear_shutdown();
    crom::init();

    // A rate wakes when a stop is asked, instead of finishing its period.
    let mut slow = Rate::new(0.2);
    slow.sleep();
    let asker = std::thread::spawn(|| {
        std::thread::sleep(Duration::from_millis(100));
        crom::shutdown("enough");
    });
    let start = Instant::now();
    slow.sleep();
    asker.join().unwrap();
    assert!(start.elapsed() < Duration::from_secs(2), "the rate slept on: {:?}", start.elapsed());
    crom::clear_shutdown();

    // The arguments given to init are those of the components made without their own.
    crom::init_with(["prog", "--ros-args", "-r", "__node:=renamed"]);
    let dir = format!("/dev/shm/crom-lifetime-test-{}", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let c = Component::builder("named")
        .domain(Domain::with_dir(9, &dir).unwrap())
        .autostart(false)
        .interfaces(MemorySource::new())
        .build()
        .unwrap();
    assert_eq!(c.name(), "renamed");
    drop(c);
    let _ = std::fs::remove_dir_all(&dir);
}

/// A signal given again later is not an echo: the program that did not stop ends as usual.
#[test]
fn a_signal_given_again_later_ends_the_program() {
    use std::io::BufRead;
    use std::os::unix::process::ExitStatusExt;
    const CHILD: &str = "CROM_TEST_IGNORES_THE_STOP";
    if std::env::var_os(CHILD).is_some() {
        // The program: takes the signals and never looks at them.
        crom::init();
        println!("ready");
        loop {
            std::thread::sleep(Duration::from_secs(1));
        }
    }
    let mut child = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "a_signal_given_again_later_ends_the_program", "--nocapture"])
        .env(CHILD, "1")
        .stdout(std::process::Stdio::piped())
        .spawn()
        .unwrap();
    let mut lines = std::io::BufReader::new(child.stdout.take().unwrap()).lines();
    assert!(lines.any(|line| line.unwrap().contains("ready")));
    let pid = child.id().to_string();
    let signal = || assert!(std::process::Command::new("kill").args(["-INT", &pid]).status().unwrap().success());
    // The request and its echo: it goes on (it is its own business to stop).
    signal();
    signal();
    std::thread::sleep(Duration::from_millis(700));
    assert!(child.try_wait().unwrap().is_none(), "ended by the echo of the first signal");
    // Given again: ended by the signal, as any program.
    signal();
    assert_eq!(child.wait().unwrap().signal(), Some(2));
}
