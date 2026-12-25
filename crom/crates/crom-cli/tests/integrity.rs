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

//! Checked topics in the system (D-110): `integrity:` in the system file, what `crom check`
//! says of how they are written, the seal, the release and the daemon that gives them to the
//! domain.

#[path = "support/cromd.rs"]
mod support;

use crom::Domain;
use crom_cli::check::{check, seal_of, Component, Finding, Level, Port, Setup};
use crom_cli::deploy::system::System;
use std::time::Duration;

const BASE: &str = "system: s\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n";

#[test]
fn the_system_file_names_its_signed_topics() {
    assert!(System::parse(BASE).unwrap().integrity.is_empty());
    let s = System::parse(&format!("{BASE}integrity: [/cmd_vel, /scan]\n")).unwrap();
    assert_eq!(s.integrity, vec!["/cmd_vel".to_string(), "/scan".to_string()]);
    for (bad, said) in [
        ("integrity: [cmd_vel]\n", "integrity: 'cmd_vel' is not the full name of a topic"),
        ("integrity: [/scan/*]\n", "integrity: '/scan/*' is not the full name of a topic"),
    ] {
        let e = System::parse(&format!("{BASE}{bad}")).unwrap_err().join("\n");
        assert!(e.contains(said), "{bad}: {e}");
    }
    // Sealed: carried under the fingerprint.
    let setup = Setup { integrity: s.integrity.clone(), ..Setup::default() };
    let sealed = seal_of(&setup);
    assert!(sealed.body().contains("  integrity: [/cmd_vel, /scan]\n"));
    assert_ne!(sealed.fingerprint(), seal_of(&Setup::default()).fingerprint());
    assert_eq!(crom::sealed::Sealed::parse(&sealed.text()).unwrap().integrity.len(), 2);
}

fn component(fqn: &str, ports: &[(&str, &str, bool)], ros2: bool) -> Component {
    let mut c = Component { fqn: fqn.into(), from: "test".into(), ros2, ..Component::default() };
    for (kind, name, integrity) in ports {
        let port = Port { ros_type: "geometry_msgs/msg/Twist".into(), integrity: *integrity, ..Port::default() };
        c.ports.entry((*kind).to_string()).or_default().insert((*name).to_string(), port);
    }
    c
}

fn said(findings: &[Finding], level: Level) -> Vec<String> {
    findings.iter().filter(|f| f.level == level).map(|f| f.text.clone()).collect()
}

// Verifies CK-7, CK-8, CK-9, CK-25.
#[test]
fn crom_check_says_who_would_not_sign_a_signed_topic() {
    let reader = component("/base", &[("inputs", "/cmd_vel", true)], false);
    let signer = component("/planner", &[("outputs", "/cmd_vel", true)], false);
    let plain = component("/teleop", &[("outputs", "/cmd_vel", false)], false);
    let setup = |cs: Vec<Component>, declared: &[&str]| Setup {
        components: cs,
        multi: vec!["/cmd_vel".into()],
        integrity: declared.iter().map(|t| (*t).to_string()).collect(),
        ..Setup::default()
    };
    // Every writer adds its check: nothing to say.
    let ok = check(&setup(vec![reader.clone(), signer.clone()], &[]));
    assert!(said(&ok, Level::Error).is_empty(), "{ok:?}");
    // A writer whose code does not ask for it, and the system does not declare it.
    let e = said(&check(&setup(vec![reader.clone(), signer.clone(), plain.clone()], &[])), Level::Error);
    assert_eq!(e.len(), 1, "{e:?}");
    assert!(e[0].starts_with("/base read /cmd_vel with integrity, and /teleop writes it without"), "{e:?}");
    // Declared in the system: every writer adds its check, whatever its code says.
    let declared = check(&setup(vec![reader.clone(), plain.clone()], &["/cmd_vel"]));
    assert!(said(&declared, Level::Error).is_empty(), "{declared:?}");
    // A ROS 2 node cannot add a check.
    let ros = component("/joy_teleop", &[("outputs", "/cmd_vel", false)], true);
    let e = said(&check(&setup(vec![reader.clone(), signer.clone(), ros], &["/cmd_vel"])), Level::Error);
    assert_eq!(e.len(), 1, "{e:?}");
    assert!(e[0].contains("/joy_teleop writes it: a ROS 2 node cannot add a check"), "{e:?}");
    // Coming from outside too: said.
    let mut outside = setup(vec![reader.clone()], &["/cmd_vel"]);
    outside.external = vec!["/cmd_vel".into()];
    let w = said(&check(&outside), Level::Warning);
    assert!(w.iter().any(|t| t.contains("/cmd_vel is checked (integrity) and comes from outside")), "{w:?}");
    // Declared and used by nobody: a mistake in the file.
    let w = said(&check(&setup(vec![reader, signer], &["/cmd_vel", "/nowhere"])), Level::Warning);
    assert!(w.iter().any(|t| t == "integrity: nothing here writes or reads /nowhere"), "{w:?}");
}

#[test]
fn a_description_says_which_ports_are_signed() {
    let text = "crom__describe:\n  version: 1\n  program: x\n/base:\n  crom:\n    inputs:\n      /cmd_vel:\n        \
                type: geometry_msgs/msg/Twist\n        integrity: true\n      /odom:\n        type: nav_msgs/msg/Odometry\n";
    let cs = crom_cli::check::read(text, "d.yaml").unwrap();
    let ports = &cs[0].ports["inputs"];
    assert!(ports["/cmd_vel"].integrity && !ports["/odom"].integrity);
}

#[test]
fn a_release_carries_the_signed_topics_and_its_daemon_gives_them_to_the_domain_first() {
    let s = System::parse(&format!("{BASE}integrity: [/cmd_vel]\n")).unwrap();
    let dir = std::env::temp_dir().join(format!("crom-release-integrity-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let written = crom_cli::deploy::write_release_files(&s, "m", &dir).unwrap();
    let file = written.iter().find(|p| p.ends_with("crom.integrity")).expect("the topics in the release");
    assert_eq!(std::fs::read_to_string(file).unwrap(), "crom-integrity\t1\n/cmd_vel\n");
    let script = crom_cli::deploy::units::cromd_script(&s, &s.machines[0]);
    assert!(script.contains(" --integrity \"$release/crom.integrity\""), "{script}");
    let plain = System::parse(BASE).unwrap();
    assert!(!crom_cli::deploy::units::cromd_script(&plain, &plain.machines[0]).contains("--integrity"));
    assert!(!crom_cli::deploy::write_release_files(&plain, "m", &dir.join("plain"))
        .unwrap()
        .iter()
        .any(|p| p.ends_with("crom.integrity")));
    let Some(cromd) = support::cromd() else { return };
    let shm = dir.join("shm");
    let mut child = std::process::Command::new(&cromd)
        .args(["--integrity", file.to_str().unwrap()])
        .env("CROM_SHM_DIR", &shm)
        .env("ROS_DOMAIN_ID", "4")
        .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
        .env("CROM_SECURITY_DIR", dir.join("no-security"))
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .spawn()
        .unwrap();
    let domain = Domain::with_dir(4, &shm).unwrap();
    let given = domain.integrity_table();
    let start = std::time::Instant::now();
    while !given.exists() {
        assert!(start.elapsed() < Duration::from_secs(10), "the daemon never gave the topics to the domain");
        std::thread::sleep(Duration::from_millis(20));
    }
    let _ = child.kill();
    let _ = child.wait();
    assert_eq!(
        crom::integrity::declared(&domain).unwrap().iter().cloned().collect::<Vec<_>>(),
        vec!["/cmd_vel".to_string()]
    );
    // What cannot be read stops it, said.
    std::fs::write(file, "cmd_vel\n").unwrap();
    for args in [vec!["--integrity", file.to_str().unwrap()], vec!["--integrity", "/nowhere"], vec!["--integrity"]] {
        let out = std::process::Command::new(&cromd)
            .args(&args)
            .env("CROM_SHM_DIR", dir.join("shm2"))
            .env("ROS_DOMAIN_ID", "4")
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(2), "{args:?}");
        assert!(String::from_utf8_lossy(&out.stderr).starts_with("cromd: "), "{args:?}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn the_tools_say_what_is_signed_and_what_each_reader_refused() {
    let dir = std::path::PathBuf::from(format!("/dev/shm/crom-integrity-cli-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let domain = Domain::with_dir(6, &dir).unwrap();
    let mut source = crom_idl::MemorySource::new();
    source.insert("test_msgs/msg/Num", "uint32 n");
    let mut c = crom::Component::builder("base").domain(domain.clone()).interfaces(source).build().unwrap();
    let checked = crom::Options::default().integrity();
    let mut input = c.connect_in_bytes("/cmd_vel", "test_msgs/msg/Num", checked).unwrap();
    let mut rogue = c.connect_out_bytes("/cmd_vel", "test_msgs/msg/Num", crom::Options::default()).unwrap();
    for n in 0..3u32 {
        let mut bytes = vec![0, 1, 0, 0];
        bytes.extend_from_slice(&n.to_le_bytes());
        rogue.set(&bytes).unwrap();
        assert!(input.take().unwrap().is_none());
    }
    assert_eq!(input.refused(), 3);
    let text = crom_cli::topic_info(&domain, "/cmd_vel").unwrap();
    assert!(text.contains(", checked, refused 3 in its process)"), "{text}");
    let json = {
        use crom_cli::views::Answer as _;
        crom_cli::views::TopicInfo::take(&domain, "/cmd_vel").unwrap().json()
    };
    let subs = json.get("subscribers").and_then(|s| s.as_list()).unwrap();
    assert_eq!(subs[0].get("integrity"), Some(&crom_cli::json::Value::Bool(true)));
    assert_eq!(subs[0].get("refused"), Some(&crom_cli::json::Value::Int(3)));
    let pubs = json.get("publishers").and_then(|s| s.as_list()).unwrap();
    assert_eq!(pubs[0].get("integrity"), Some(&crom_cli::json::Value::Bool(false)));
    let why = crom_cli::monitor::why(&crom_cli::monitor::View::take(&domain).unwrap(), "/cmd_vel");
    assert!(why.contains("refused 3 message(s) of writer") && why.contains("(integrity)"), "{why}");
    drop((input, rogue, c));
    let _ = std::fs::remove_dir_all(&dir);
}
