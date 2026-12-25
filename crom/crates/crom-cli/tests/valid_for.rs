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

//! How long messages are good for, declared by the system (Aud-8): `valid_for:` in the
//! system file, what `crom check` and the seal make of it, and how a release gives it to its
//! domain.

#[path = "support/cromd.rs"]
mod support;

use crom::Domain;
use crom_cli::check::{check, seal_of, Component, Finding, Level, Port, Setup};
use crom_cli::deploy::system::System;
use std::time::Duration;

const BASE: &str = "system: s\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n";

#[test]
fn the_system_file_says_how_long_messages_are_good_for() {
    assert!(System::parse(BASE).unwrap().valid_for.is_empty());
    let s = System::parse(&format!("{BASE}valid_for:\n  /cmd_vel: 300ms\n  /goal: 2s\n")).unwrap();
    let ms = Duration::from_millis;
    assert_eq!(s.valid_for.get("/cmd_vel"), Some(&ms(300)));
    assert_eq!(s.valid_for.get("/goal"), Some(&ms(2000)));
    for (bad, says) in [
        ("valid_for:\n  cmd_vel: 300ms\n", "valid_for: 'cmd_vel' is not the full name of a topic"),
        ("valid_for:\n  /cmd_vel: 300\n", "valid_for./cmd_vel: '300' is not a duration"),
        ("valid_for:\n  /cmd_vel: 0ms\n", "valid_for./cmd_vel: '0ms' is not a duration"),
        ("valid_for:\n  /cmd_vel: [1s]\n", "valid_for./cmd_vel: expected a duration"),
        ("valid_for: [/cmd_vel]\n", "valid_for: expected topics and durations"),
    ] {
        let errors = System::parse(&format!("{BASE}{bad}")).unwrap_err();
        assert!(errors.iter().any(|e| e.contains(says)), "{bad:?}: {errors:?}");
    }
    // The seal carries it.
    let setup = Setup { valid_for: s.valid_for.clone(), ..Setup::default() };
    let sealed = seal_of(&setup);
    assert!(sealed.body().contains("  valid_for:\n    /cmd_vel: 300ms\n    /goal: 2s\n"), "{}", sealed.body());
    assert_eq!(crom::sealed::Sealed::parse(&sealed.text()).unwrap().valid_for, s.valid_for);
}

fn said(findings: &[Finding], level: Level) -> Vec<String> {
    findings.iter().filter(|f| f.level == level).map(|f| f.text.clone()).collect()
}

// Verifies CK-26.
#[test]
fn crom_check_says_what_nothing_writes() {
    let mut writer = Component { fqn: "/teleop".into(), from: "test".into(), ..Component::default() };
    writer
        .ports
        .entry("outputs".into())
        .or_default()
        .insert("/cmd_vel".into(), Port { ros_type: "geometry_msgs/msg/Twist".into(), ..Port::default() });
    let declared = [("/cmd_vel", 300), ("/nowhere", 1)];
    let setup = Setup {
        components: vec![writer],
        valid_for: declared.iter().map(|(t, ms)| ((*t).to_string(), Duration::from_millis(*ms))).collect(),
        ..Setup::default()
    };
    let w = said(&check(&setup), Level::Warning);
    assert!(w.iter().any(|t| t == "valid_for: nothing here writes /nowhere"), "{w:?}");
    assert!(!w.iter().any(|t| t.contains("/cmd_vel")), "{w:?}");
}

#[test]
fn a_release_carries_it_and_its_daemon_gives_it_to_the_domain_first() {
    let s = System::parse(&format!("{BASE}valid_for:\n  /cmd_vel: 300ms\n")).unwrap();
    let dir = std::env::temp_dir().join(format!("crom-release-valid-for-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let written = crom_cli::deploy::write_release_files(&s, "m", &dir).unwrap();
    let file = written.iter().find(|p| p.ends_with("crom.valid_for")).expect("the topics in the release");
    assert_eq!(std::fs::read_to_string(file).unwrap(), "crom-valid_for\t1\n/cmd_vel\t300000000\n");
    let script = crom_cli::deploy::units::cromd_script(&s, &s.machines[0]);
    assert!(script.contains(" --valid-for \"$release/crom.valid_for\""), "{script}");
    let plain = System::parse(BASE).unwrap();
    assert!(!crom_cli::deploy::units::cromd_script(&plain, &plain.machines[0]).contains("--valid-for"));
    assert!(!crom_cli::deploy::write_release_files(&plain, "m", &dir.join("plain"))
        .unwrap()
        .iter()
        .any(|p| p.ends_with("crom.valid_for")));
    let Some(cromd) = support::cromd() else { return };
    let shm = dir.join("shm");
    let mut child = std::process::Command::new(&cromd)
        .args(["--valid-for", file.to_str().unwrap()])
        .env("CROM_SHM_DIR", &shm)
        .env("ROS_DOMAIN_ID", "4")
        .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
        .env("CROM_SECURITY_DIR", dir.join("no-security"))
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .spawn()
        .unwrap();
    let domain = Domain::with_dir(4, &shm).unwrap();
    let given = domain.valid_for_table();
    let start = std::time::Instant::now();
    while !given.exists() {
        assert!(start.elapsed() < Duration::from_secs(10), "the daemon never gave the topics to the domain");
        std::thread::sleep(Duration::from_millis(20));
    }
    let _ = child.kill();
    let _ = child.wait();
    assert_eq!(crom::validity::declared(&domain).unwrap().get("/cmd_vel"), Some(&Duration::from_millis(300)));
    // What cannot be read stops it, said.
    std::fs::write(file, "crom-valid_for\t1\n/cmd_vel\tsoon\n").unwrap();
    for args in [vec!["--valid-for", file.to_str().unwrap()], vec!["--valid-for", "/nowhere"], vec!["--valid-for"]] {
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
