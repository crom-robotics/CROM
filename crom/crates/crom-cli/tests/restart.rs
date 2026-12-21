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

//! Supervised restart in the system (D-112): `restart:` in the system file, what `crom check`
//! says of it, the units of a release, the daemon that gives it to the domain, and `crom
//! restart`.

#[path = "support/cromd.rs"]
mod support;

use crom::supervise::{Policy, Said, Table};
use crom::Domain;
use crom::DomainTable as _;
use crom_cli::check::{check, Component, Level, Setup};
use crom_cli::deploy::system::System;
use std::time::Duration;

const BASE: &str = "system: s\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n";

fn policy(max: u32, within: u64, grace: u64) -> Policy {
    Policy { max, within: Duration::from_secs(within), grace: Duration::from_secs(grace) }
}

#[test]
fn the_system_file_says_what_is_restarted_and_how_often() {
    assert!(System::parse(BASE).unwrap().restart.components.is_empty());
    let s = System::parse(&format!(
        "{BASE}restart:\n  /pilot:\n    max: 3\n    within: 60s\n  /camera:\n    max: 5\n    within: 300s\n    grace: 10s\n"
    ))
    .unwrap();
    assert_eq!(s.restart.components["/pilot"], policy(3, 60, 5), "grace: 5 s if not said");
    assert_eq!(s.restart.components["/camera"], policy(5, 300, 10));
    for (bad, said) in [
        ("restart: [/pilot]\n", "restart: expected components by name"),
        ("restart:\n  pilot: {max: 3, within: 60s}\n", "restart.pilot: not the full name of a component"),
        ("restart:\n  /pilot:\n    max: 3\n", "restart./pilot: it needs max and within"),
        ("restart:\n  /pilot:\n    max: x\n    within: 60s\n", "restart./pilot.max: 'x' is not a number"),
        ("restart:\n  /pilot:\n    max: 0\n    within: 60s\n", "restart./pilot: max 0 is not from 1 to 100"),
        ("restart:\n  /pilot:\n    max: 3\n    within: soon\n", "restart./pilot.within: 'soon' is not a duration"),
        ("restart:\n  /pilot:\n    max: 3\n    within: 7200s\n", "within 7200000 ms is not from 1 s to 1 h"),
        ("restart:\n  /pilot:\n    max: 3\n    within: 60s\n    every: 1s\n", "unknown key 'every'"),
        ("restart:\n  /pilot: 3\n", "restart./pilot: expected names and values below it"),
    ] {
        let e = System::parse(&format!("{BASE}{bad}")).unwrap_err().join("\n");
        assert!(e.contains(said), "{bad}: {e}");
    }
}

fn component(fqn: &str, from: &str, ros2: bool) -> Component {
    Component { fqn: fqn.into(), from: from.into(), ros2, machine: Some("m".into()), ..Component::default() }
}

// Verifies CK-3, CK-4, CK-5, CK-6, CK-70.
#[test]
fn crom_check_says_what_cannot_be_restarted() {
    let mut restart = Table::default();
    for c in ["/pilot", "/ghost", "/joy", "/described"] {
        restart.components.insert(c.into(), policy(3, 60, 5));
    }
    let setup = Setup {
        components: vec![
            component("/pilot", "process p", false),
            component("/joy", "ROS 2", true),
            component("/described", "file d.yaml", false),
        ],
        restart,
        ..Setup::default()
    };
    let found = check(&setup);
    let said = |level: Level| found.iter().filter(|f| f.level == level).map(|f| f.text.clone()).collect::<Vec<_>>();
    let errors = said(Level::Error);
    assert!(errors.iter().any(|e| e == "restart: /ghost is named, and no process declares it"), "{errors:?}");
    assert!(errors.iter().any(|e| e.starts_with("restart: /joy is a ROS 2 node")), "{errors:?}");
    assert_eq!(errors.len(), 2, "{errors:?}");
    let warnings = said(Level::Warning);
    assert!(warnings.iter().any(|w| w.starts_with("restart: /described comes from file d.yaml")), "{warnings:?}");
    // A process whose ports are unknown may be the one: only a warning.
    let unknown = Setup { unknown: vec!["camera".into()], ..setup };
    assert!(check(&unknown).iter().any(|f| f.level == Level::Warning && f.text.contains("/ghost is named")));
}

#[test]
fn a_release_limits_how_often_systemd_starts_a_process_and_carries_the_restarts() {
    let text = "restart:\n  /pilot:\n    max: 3\n    within: 60s\n  /eye:\n    max: 5\n    within: 120s\n";
    let mut s = System::parse(&format!("{BASE}{text}")).unwrap();
    // What crom check learnt: both run in process p of machine m.
    let components = vec![component("/pilot", "process p", false), component("/eye", "process p", false)];
    s.restart_units = crom_cli::deploy::restart_units(&s.restart, &components);
    // The strictest of the two: the fewest restarts, in the longest window.
    assert_eq!(s.restart_units[&("m".to_string(), "p".to_string())], policy(3, 120, 5));
    let unit = crom_cli::deploy::units::process_unit(&s, &s.machines[0], &s.machines[0].processes[0]);
    assert!(unit.contains("StartLimitBurst=4\nStartLimitIntervalSec=120\n\n[Service]"), "{unit}");
    assert!(unit.contains("Restart=on-failure"), "{unit}");
    let script = crom_cli::deploy::units::cromd_script(&s, &s.machines[0]);
    assert!(script.contains(" --restart \"$release/crom.restart\""), "{script}");
    let plain = System::parse(BASE).unwrap();
    let unit = crom_cli::deploy::units::process_unit(&plain, &plain.machines[0], &plain.machines[0].processes[0]);
    assert!(!unit.contains("StartLimit"), "{unit}");
    assert!(!crom_cli::deploy::units::cromd_script(&plain, &plain.machines[0]).contains("--restart"));
    let dir = std::env::temp_dir().join(format!("crom-release-restart-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let written = crom_cli::deploy::write_release_files(&s, "m", &dir).unwrap();
    let file = written.iter().find(|p| p.ends_with("crom.restart")).expect("the restarts in the release");
    assert_eq!(Table::decode(&std::fs::read_to_string(file).unwrap()).unwrap(), s.restart);
    let Some(cromd) = support::cromd() else { return };
    // cromd gives them to the domain first; what cannot be read stops it, said.
    let shm = dir.join("shm");
    let mut child = std::process::Command::new(&cromd)
        .args(["--restart", file.to_str().unwrap()])
        .env("CROM_SHM_DIR", &shm)
        .env("ROS_DOMAIN_ID", "4")
        .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
        .env("CROM_SECURITY_DIR", dir.join("no-security"))
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .spawn()
        .unwrap();
    let domain = Domain::with_dir(4, &shm).unwrap();
    let start = std::time::Instant::now();
    // Given, and looked after: what the daemon says appears.
    while Said::read(&domain).len() != 2 {
        assert!(start.elapsed() < Duration::from_secs(10), "the daemon never looked after the restarts");
        std::thread::sleep(Duration::from_millis(20));
    }
    assert_eq!(Table::read(&domain).unwrap().unwrap(), s.restart);
    let shown = crom_cli::restart::run(&crom_cli::restart::Request::Show, &domain).unwrap();
    assert!(
        shown.contains("/pilot: up to 3 restart(s) in 60 s, 5 s to come back: 0 restart(s) in the window"),
        "{shown}"
    );
    assert_eq!(crom_cli::restart::ps_line(&domain).unwrap(), "restart: /eye 0 of 5 in 120 s, /pilot 0 of 3 in 60 s\n");
    let cleared = crom_cli::restart::run(&crom_cli::restart::Request::Clear, &domain).unwrap();
    assert!(cleared.contains("what falls stays down"));
    let start = std::time::Instant::now();
    while !Said::read(&domain).is_empty() {
        assert!(start.elapsed() < Duration::from_secs(10), "the daemon never stopped looking after them");
        std::thread::sleep(Duration::from_millis(20));
    }
    assert!(crom_cli::restart::ps_line(&domain).is_none());
    let _ = child.kill();
    let _ = child.wait();
    std::fs::write(file, "/pilot\t0\t1\t1\n").unwrap();
    for args in [vec!["--restart", file.to_str().unwrap()], vec!["--restart", "/nowhere"], vec!["--restart"]] {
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
fn crom_restart_reads_its_words() {
    use crom_cli::restart::{parse, Request};
    assert_eq!(parse(&[]), Ok(Request::Show));
    assert_eq!(parse(&["clear"]), Ok(Request::Clear));
    assert_eq!(
        parse(&["load", "s.yaml", "--timeout", "3"]),
        Ok(Request::Load { file: Some("s.yaml".into()), timeout: Duration::from_secs(3) })
    );
    assert!(parse(&["load", "--timeout", "0"]).is_err());
    assert!(parse(&["now"]).unwrap_err().contains("restart: expected load, clear, not 'now'"));
    let nothing =
        Domain::with_dir(4, std::env::temp_dir().join(format!("crom-restart-none-{}", std::process::id()))).unwrap();
    assert!(crom_cli::restart::run(&Request::Show, &nothing).unwrap_err().contains("crom restart load"));
}
