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

//! `crom daemon`: status, stop and restart of the cromd of a domain of the test, with the
//! cromd built next to `crom` (the tests say so and pass when it is not there).

use crom::{Component, Domain};
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::time::{Duration, Instant};

struct Test {
    dir: PathBuf,
    cromd: PathBuf,
    id: u32,
}

impl Test {
    fn new(id: u32) -> Option<Self> {
        let cromd = Path::new(env!("CARGO_BIN_EXE_crom")).with_file_name("cromd");
        if !cromd.is_file() {
            eprintln!("no cromd next to crom ({}): build it (cargo build -p cromd); not tried", cromd.display());
            return None;
        }
        let dir = PathBuf::from(format!("/dev/shm/crom-cli-daemon-{}-{id}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        Some(Test { dir, cromd, id })
    }

    fn crom(&self, args: &[&str]) -> (bool, String) {
        let out: Output = Command::new(env!("CARGO_BIN_EXE_crom"))
            .arg("daemon")
            .args(args)
            .env("ROS_DOMAIN_ID", self.id.to_string())
            .env("CROM_SHM_DIR", &self.dir)
            .env("CROM_CROMD", &self.cromd)
            .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
            .env("CROM_SECURITY_DIR", self.dir.join("no-security"))
            .env_remove("ZENOH_SESSION_CONFIG_URI")
            .output()
            .unwrap();
        let text = format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr));
        (out.status.success(), text)
    }

    fn pid(text: &str) -> u32 {
        let at = text.find("pid ").expect("a pid") + 4;
        text[at..].split(|c: char| !c.is_ascii_digit()).next().unwrap().parse().unwrap()
    }
}

impl Drop for Test {
    fn drop(&mut self) {
        // A failure tells what the daemon said before its directory goes.
        if std::thread::panicking() {
            let log = std::fs::read_to_string(self.dir.join(".cromd.log")).unwrap_or_else(|e| format!("({e})"));
            eprintln!("--- .cromd.log of domain {} ---\n{log}--- end ---", self.id);
        }
        // Whatever happened, no daemon of the test is left behind.
        let (_, text) = self.crom(&["stop", "--timeout", "2"]);
        let _ = text;
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn alive(pid: u32) -> bool {
    Path::new(&format!("/proc/{pid}")).exists()
        && !std::fs::read_to_string(format!("/proc/{pid}/stat")).unwrap_or_default().contains(") Z ")
}

#[test]
fn status_restart_and_stop() {
    let Some(t) = Test::new(94) else { return };
    let (ok, none) = t.crom(&[]);
    assert!(ok && none.starts_with("no cromd serves domain 94"), "{none}");
    let (ok, nothing) = t.crom(&["stop"]);
    assert!(ok && nothing.contains("nothing to stop"), "{nothing}");

    // Started, though no component asked: as a component would start it.
    let (ok, started) = t.crom(&["restart"]);
    assert!(ok, "{started}");
    assert!(started.starts_with("cromd of domain 94 started: pid "), "{started}");
    assert!(started.contains("started on demand"), "{started}");
    let first = Test::pid(&started);
    let (ok, status) = t.crom(&[]);
    assert!(ok && status.contains(&format!("pid {first}, started on demand")), "{status}");
    assert!(status.contains("does not reach the router (tcp/127.0.0.1:9), security off"), "{status}");

    // Again: the one before stops, another starts, and the components keep their data.
    let domain = Domain::with_dir(94, &t.dir).unwrap();
    let mut talker = Component::builder("talker").domain(domain.clone()).autostart(false).build().unwrap();
    let mut listener = Component::builder("listener").domain(domain).autostart(false).build().unwrap();
    let mut out = talker.connect_out::<crom::msg::ExampleString>("/chatter").unwrap();
    let mut input = listener.connect::<crom::msg::ExampleString>("/chatter").unwrap();
    let (ok, again) = t.crom(&["restart"]);
    assert!(ok, "{again}");
    assert!(
        again.starts_with(&format!("cromd (pid {first}) stopped\ncromd of domain 94 started again: pid ")),
        "{again}"
    );
    let second = Test::pid(again["cromd (pid".len()..].split_once('\n').unwrap().1);
    assert_ne!(first, second);
    assert!(!alive(first));
    out.set(&crom::msg::ExampleString::new("still here")).unwrap();
    assert_eq!(input.get().unwrap().map(|m| m.data.clone()), Some("still here".to_string()));

    // Stopped while components live: it says what they miss.
    let (ok, stopped) = t.crom(&["stop"]);
    assert!(ok, "{stopped}");
    assert!(stopped.starts_with(&format!("cromd (pid {second}) stopped\n")), "{stopped}");
    assert!(stopped.contains("1 process(es) with components go on without ROS 2 nodes"), "{stopped}");
    assert!(!alive(second));
    assert!(t.crom(&[]).1.starts_with("no cromd serves domain 94"));
}

#[test]
fn a_cromd_that_does_not_answer_is_killed() {
    let Some(t) = Test::new(95) else { return };
    let (ok, started) = t.crom(&["restart"]);
    assert!(ok, "{started}");
    let pid = Test::pid(&started);
    // Stopped: the signal waits, unanswered.
    assert!(Command::new("kill").args(["-STOP", &pid.to_string()]).status().unwrap().success());
    let start = Instant::now();
    let (ok, stopped) = t.crom(&["stop", "--timeout", "1"]);
    assert!(ok, "{stopped}");
    assert!(stopped.starts_with(&format!("cromd (pid {pid}) did not stop in 1 s: killed")), "{stopped}");
    assert!(start.elapsed() < Duration::from_secs(8));
    assert!(!alive(pid));
    assert!(t.crom(&[]).1.starts_with("no cromd serves domain 95"));
}

#[test]
fn bad_arguments_are_refused() {
    let Some(t) = Test::new(96) else { return };
    let (ok, text) = t.crom(&["halt"]);
    assert!(!ok && text.contains("expected stop, restart or status, not 'halt'"), "{text}");
    let (ok, text) = t.crom(&["stop", "--timeout", "x"]);
    assert!(!ok && text.contains("--timeout needs seconds"), "{text}");
}

#[test]
fn the_tools_start_the_daemon_and_keep_it_while_they_are_used() {
    // D-95: watching from a computer with no component of its own needs nothing but the
    // commands. Its daemon leaves 2 s after it was last used.
    let Some(t) = Test::new(93) else { return };
    let ps = || {
        let out = Command::new(env!("CARGO_BIN_EXE_crom"))
            .arg("ps")
            .env("ROS_DOMAIN_ID", t.id.to_string())
            .env("CROM_SHM_DIR", &t.dir)
            .env("CROM_CROMD", &t.cromd)
            .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
            .env("CROM_SECURITY_DIR", t.dir.join("no-security"))
            .env("CROM_IDLE_EXIT", "2")
            .env_remove("ZENOH_SESSION_CONFIG_URI")
            .env_remove("CROM_AUTOSTART")
            .output()
            .unwrap();
        assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    };
    let (_, none) = t.crom(&[]);
    assert!(none.starts_with("no cromd serves domain 93"), "{none}");
    ps();
    let (ok, status) = t.crom(&[]);
    assert!(ok && status.contains("started on demand"), "the command started it: {status}");
    let pid = Test::pid(&status);
    // Used more often than it would wait: it stays, for longer than it would wait.
    let until = Instant::now() + Duration::from_secs(5);
    while Instant::now() < until {
        ps();
        assert!(alive(pid), "it left while it was used");
        std::thread::sleep(Duration::from_millis(400));
    }
    let (_, again) = t.crom(&[]);
    assert_eq!(Test::pid(&again), pid, "the same one, not another");
    // Not used any more: it leaves by itself.
    let left = Instant::now() + Duration::from_secs(10);
    while alive(pid) && Instant::now() < left {
        std::thread::sleep(Duration::from_millis(100));
    }
    assert!(!alive(pid), "it is still there when nobody uses it");
}

impl Test {
    // A cromd started on purpose (a service), with the environment of the test.
    fn on_purpose(&self) -> std::process::Child {
        Command::new(&self.cromd)
            .env("ROS_DOMAIN_ID", self.id.to_string())
            .env("CROM_SHM_DIR", &self.dir)
            .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
            .env("CROM_SECURITY_DIR", self.dir.join("no-security"))
            .env_remove("ZENOH_SESSION_CONFIG_URI")
            .stdout(std::process::Stdio::null())
            .stderr(std::process::Stdio::piped())
            .spawn()
            .unwrap()
    }
}

#[test]
fn a_cromd_started_on_purpose_takes_the_domain_from_one_started_on_demand() {
    let Some(t) = Test::new(97) else { return };
    // A component, or a tool, came first: one started on demand serves the domain.
    let (ok, started) = t.crom(&["restart"]);
    assert!(ok && started.contains("started on demand"), "{started}");
    let on_demand = Test::pid(&started);
    let domain = Domain::with_dir(97, &t.dir).unwrap();
    let mut talker = Component::builder("talker").domain(domain.clone()).autostart(false).build().unwrap();
    let mut listener = Component::builder("listener").domain(domain).autostart(false).build().unwrap();
    let mut out = talker.connect_out::<crom::msg::ExampleString>("/chatter").unwrap();
    let mut input = listener.connect::<crom::msg::ExampleString>("/chatter").unwrap();

    // The service starts: the other leaves, it stays and serves.
    let mut service = t.on_purpose();
    let deadline = Instant::now() + Duration::from_secs(20);
    let mut status = String::new();
    while Instant::now() < deadline {
        status = t.crom(&[]).1;
        if status.contains(&format!("pid {}, started by hand", service.id())) {
            break;
        }
        std::thread::sleep(Duration::from_millis(100));
    }
    assert!(status.contains(&format!("pid {}, started by hand", service.id())), "{status}");
    assert!(!alive(on_demand), "the one started on demand left");
    assert!(service.try_wait().unwrap().is_none(), "the service runs");
    // The components never noticed.
    out.set(&crom::msg::ExampleString::new("through")).unwrap();
    assert_eq!(input.get().unwrap().map(|m| m.data.clone()), Some("through".to_string()));

    // A second one started on purpose does not take it: two services are a mistake, said.
    let second = t.on_purpose().wait_with_output().unwrap();
    assert!(!second.status.success());
    let said = String::from_utf8_lossy(&second.stderr);
    assert!(said.contains(&format!("another cromd (pid {}), started on purpose", service.id())), "{said}");
    assert!(service.try_wait().unwrap().is_none(), "the first is untouched");
    // And one started on demand gives way to it, quietly.
    let (ok, again) = t.crom(&[]);
    assert!(ok && again.contains(&format!("pid {}, started by hand", service.id())), "{again}");
    let _ = Command::new("kill").arg(service.id().to_string()).status();
    let _ = service.wait();
}
