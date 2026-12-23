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

//! `crom remap`: the command line, what it says, and the command run against components
//! of another process.

use crom::system::json::{parse as json, Value};
use crom::{Component, Domain, Options};
use crom_cli::{parse, remap_check, remap_json, remap_list, remap_list_json, remap_run, Command};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::Duration;

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-remap-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(9, &self.dir).unwrap()
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        let mut s = MemorySource::new();
        s.insert("t/msg/Text", "string data");
        Component::builder(name).domain(self.domain()).interfaces(s).build().unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn args(text: &str) -> Vec<String> {
    text.split_whitespace().map(str::to_string).collect()
}

fn remap(text: &str) -> Result<Command, String> {
    parse(&args(text))
}

#[test]
fn the_command_line_of_remap() {
    let five = Duration::from_secs(5);
    assert_eq!(
        remap("remap").unwrap(),
        Command::Remap {
            machine: None,
            node: None,
            rules: vec![],
            when_ready: None,
            timeout: five,
            reset: false,
            check: false
        }
    );
    assert_eq!(
        remap("remap /fusion").unwrap(),
        Command::Remap {
            machine: None,
            node: Some("/fusion".into()),
            rules: vec![],
            when_ready: None,
            timeout: five,
            reset: false,
            check: false
        }
    );
    assert_eq!(
        remap("remap fusion /scan:=/back odom:=/odom2 --when-ready 1.5 --timeout 2").unwrap(),
        Command::Remap {
            machine: None,
            node: Some("fusion".into()),
            rules: vec![("/scan".into(), "/back".into()), ("odom".into(), "/odom2".into())],
            when_ready: Some(Duration::from_millis(1500)),
            timeout: Duration::from_secs(2),
            reset: false,
            check: false,
        }
    );
    assert_eq!(
        remap("remap /fusion --reset").unwrap(),
        Command::Remap {
            machine: None,
            node: Some("/fusion".into()),
            rules: vec![],
            when_ready: None,
            timeout: five,
            reset: true,
            check: false
        }
    );
    match remap("remap /fusion /scan:=/b --check --json").unwrap() {
        Command::Remap { check, rules, .. } => assert!(check && rules.len() == 1),
        other => panic!("{other:?}"),
    }
    match remap("remap /fusion --machine robot-b --reset").unwrap() {
        Command::Remap { machine, .. } => assert_eq!(machine.as_deref(), Some("robot-b")),
        other => panic!("{other:?}"),
    }
    assert_eq!(crom_cli::on_machine("/fusion", Some("robot-b")).unwrap(), "robot-b:/fusion");
    assert_eq!(crom_cli::on_machine("robot-b:/fusion", None).unwrap(), "robot-b:/fusion");
    assert!(crom_cli::on_machine("robot-b:/fusion", Some("robot-c")).unwrap_err().contains("the machine twice"));
    for (bad, part) in [
        ("remap /fusion --machine", "remap: --machine needs a value"),
        ("remap /scan:=/back", "say the component first"),
        ("remap /fusion /scan", "'/scan' is not port:=topic"),
        ("remap /fusion /scan:=", "is not port:=topic"),
        ("remap /fusion :=/x", "is not port:=topic"),
        ("remap /fusion /scan:=/b --reset", "--reset puts every port back"),
        ("remap --reset", "say which component"),
        ("remap --when-ready 1", "say which component"),
        ("remap /fusion --when-ready", "--when-ready needs a time"),
        ("remap /fusion --when-ready -1", "--when-ready: '-1' is not a duration"),
        ("remap /fusion --timeout x", "--timeout: 'x' is not a duration"),
        ("remap /fusion --timeout 2d", "--timeout: '2d' is not a duration"),
        ("remap /fusion --bogus", "unexpected argument '--bogus'"),
        ("remap /fusion --check", "--check says what rules would do: give them"),
        ("remap --check", "--check says what rules would do"),
    ] {
        let e = remap(bad).unwrap_err();
        assert!(e.contains(part), "{bad}: {e}");
    }
}

// A component that uses its ports all the time, in another thread.
struct Busy {
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Busy {
    fn new(t: &TestDomain, name: &str, input: &str, output: &str) -> Busy {
        let mut c = t.component(name);
        let mut i = c.connect_in_bytes(input, "t/msg/Text", Options::default()).unwrap();
        let mut o = c.connect_out_bytes(output, "t/msg/Text", Options::default()).unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let s = stop.clone();
        let thread = std::thread::spawn(move || {
            let _keep = c;
            while !s.load(Ordering::SeqCst) {
                let _ = i.take();
                let _ = o.set(&[0, 1, 0, 0, 1, 0, 0, 0, 0]);
                std::thread::sleep(Duration::from_millis(1));
            }
        });
        Busy { stop, thread: Some(thread) }
    }
}

impl Drop for Busy {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

#[test]
fn what_remap_says_of_ports_and_of_what_it_changed() {
    let t = TestDomain::new();
    let d = t.domain();
    assert_eq!(remap_list(&d, None, None).unwrap(), "no component runs here\n");
    let here = crom::remote::machine_label(None);
    let busy = Busy::new(&t, "fusion", "/scan", "/fused");
    let _empty = t.component("empty");
    let pid = std::process::id();
    assert_eq!(
        remap_list(&d, None, None).unwrap(),
        format!(
            "/empty on {here} (pid {pid})\n  (no ports)\n/fusion on {here} (pid {pid})\n  in  {:<40} t/msg/Text\n  out {:<40} t/msg/Text\n",
            "/scan", "/fused"
        )
    );
    let five = Duration::from_secs(5);
    let rules = vec![("scan".to_string(), "/back".to_string())];
    assert_eq!(remap_run(&d, "fusion", &rules, None, five, false).unwrap(), "/fusion: in  /scan → /back (was /scan)\n");
    assert_eq!(
        remap_list(&d, Some("/fusion"), None).unwrap(),
        format!(
            "/fusion on {here} (pid {pid})\n  in  {:<40} t/msg/Text\n  out {:<40} t/msg/Text\n",
            "/scan → /back", "/fused"
        )
    );
    assert_eq!(remap_run(&d, "/fusion", &[], None, five, true).unwrap(), "/fusion: in  /scan → /scan (was /back)\n");
    assert_eq!(remap_run(&d, "/fusion", &[], None, five, true).unwrap(), "/fusion: nothing to change\n");
    let e = remap_list(&d, Some("/nobody"), None).unwrap_err();
    assert_eq!(e, "no component called /nobody runs");
    // By machine: this one by its name, and another that is not there.
    assert!(remap_list(&d, Some(&format!("{here}:/fusion")), None).unwrap().starts_with("/fusion on "));
    assert!(remap_list(&d, None, Some(&here)).unwrap().contains("/empty on "));
    assert_eq!(remap_list(&d, None, Some("robot-z")).unwrap_err(), "no component runs on robot-z");
    assert_eq!(
        remap_list(&d, Some("/fusion"), Some("robot-z")).unwrap_err(),
        "no component called /fusion runs on robot-z"
    );
    // Named with its machine, it says so; without a daemon, another machine cannot be reached.
    let five = Duration::from_secs(5);
    let named = format!("{here}:/fusion");
    assert_eq!(
        remap_run(&d, &named, &[("/scan".into(), "/b2".into())], None, five, false).unwrap(),
        format!("{named}: in  /scan → /b2 (was /scan)\n")
    );
    let e = remap_run(&d, "robot-z:/fusion", &[("/scan".into(), "/b3".into())], None, five, false).unwrap_err();
    assert!(e.contains("no cromd here to reach robot-z"), "{e}");
    let e = remap_run(&d, "/fusion", &[("/none".into(), "/x".into())], None, five, false).unwrap_err();
    assert!(e.contains("/fusion has no port /none (it has: /scan, /fused)"), "{e}");
    remap_run(&d, "/fusion", &[], None, five, true).unwrap();

    // --check (D-149): what would be done, and nothing done.
    let rules = vec![("/scan".to_string(), "/back".to_string())];
    assert_eq!(
        remap_check(&d, "fusion", &rules, None, five).unwrap(),
        "/fusion: it would be done, and nothing was changed\n/fusion: in  /scan would point to /back (now /scan)\n"
    );
    assert!(remap_list(&d, Some("/fusion"), None).unwrap().contains("in  /scan "), "nothing moved");
    let e = remap_check(&d, "/fusion", &[("/none".into(), "/x".into())], None, five).unwrap_err();
    assert!(e.contains("it would not be done: /none:=/x: /fusion has no port /none"), "{e}");

    // --json: the answers of the core, with their shapes.
    let ports = json(&remap_list_json(&d, Some("/fusion"), None).unwrap()).unwrap();
    assert_eq!(ports.get("version"), Some(&Value::Int(1)));
    let fusion = &ports.get("components").unwrap().as_list().unwrap()[0];
    assert_eq!(fusion.get("node").unwrap().as_str(), Some("/fusion"));
    assert_eq!(fusion.get("machine").unwrap().as_str(), Some(here.as_str()));
    let first = &fusion.get("ports").unwrap().as_list().unwrap()[0];
    assert_eq!(
        ["kind", "declared", "current", "type"].map(|k| first.get(k).unwrap().as_str().unwrap().to_string()),
        ["in", "/scan", "/scan", "t/msg/Text"].map(str::to_string)
    );
    let all = json(&remap_list_json(&d, None, None).unwrap()).unwrap();
    assert_eq!(all.get("components").unwrap().as_list().unwrap().len(), 2);
    let check = json(&remap_json(&d, "/fusion", &rules, None, five, false, true).unwrap()).unwrap();
    assert_eq!(check.get("done"), Some(&Value::Bool(false)));
    let rule = &check.get("rules").unwrap().as_list().unwrap()[0];
    assert_eq!(rule.get("now").unwrap().as_str(), Some("/back"));
    let done = json(&remap_json(&d, "/fusion", &rules, None, five, false, false).unwrap()).unwrap();
    assert_eq!((done.get("done"), done.get("node").unwrap().as_str()), (Some(&Value::Bool(true)), Some("/fusion")));
    let reset = json(&remap_json(&d, "/fusion", &[], None, five, true, false).unwrap()).unwrap();
    assert_eq!(reset.get("rules").unwrap().as_list().unwrap()[0].get("now").unwrap().as_str(), Some("/scan"));
    assert!(remap_json(&d, "/fusion", &[("/none".into(), "/x".into())], None, five, false, true).is_err());
    assert_eq!(remap_list_json(&d, Some("/nobody"), None).unwrap_err(), "no component called /nobody runs");
    drop(busy);
    drop(_empty);
    let none = json(&remap_list_json(&d, None, None).unwrap()).unwrap();
    assert_eq!(none.get("components").unwrap().as_list().unwrap().len(), 0, "an empty list, not an error");
}

#[test]
fn crom_remap_rewires_a_component_of_another_process() {
    let t = TestDomain::new();
    let _busy = Busy::new(&t, "listener", "/chatter", "/heard");
    let crom = env!("CARGO_BIN_EXE_crom");
    let run = |words: &str| {
        std::process::Command::new(crom)
            .args(args(words))
            .env("CROM_SHM_DIR", &t.dir)
            .env("ROS_DOMAIN_ID", "9")
            .env("CROM_AUTOSTART", "0")
            .output()
            .unwrap()
    };
    let out = run("remap /listener /chatter:=/other");
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    assert_eq!(String::from_utf8_lossy(&out.stdout), "/listener: in  /chatter → /other (was /chatter)\n");
    let out = run("remap");
    assert!(String::from_utf8_lossy(&out.stdout).contains("/chatter → /other"));
    // What cannot be done fails, says why, and changes nothing.
    let out = run("remap /listener /heard:=/x /nothing:=/y");
    assert_eq!(out.status.code(), Some(1));
    let err = String::from_utf8_lossy(&out.stderr);
    assert!(err.starts_with("crom: remapping: nothing changed: /nothing:=/y: /listener has no port /nothing"), "{err}");
    let out = run("remap /listener --reset");
    assert!(out.status.success());
    let out = run("remap /ghost /a:=/b");
    assert_eq!(out.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&out.stderr).contains("no component called /ghost runs here"));
}
