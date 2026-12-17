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

//! `crom blackbox` (D-109): turning it on and off, what it shows, marks and incidents.

#[path = "support/cromd.rs"]
mod support;

use crom::blackbox::{disk, Entry, Kind, Settings};
use crom::{Component, Domain};
use crom_cli::blackbox::{json, run, Request};
use crom_cli::deploy::system::System;
use crom_shm::boxring::Record;
use std::path::PathBuf;
use std::time::Duration;

struct Dir(PathBuf, PathBuf);

impl Dir {
    fn new(tag: &str) -> Self {
        let d = PathBuf::from(format!("/dev/shm/crom-box-cli-{}-{tag}", std::process::id()));
        let k = std::env::temp_dir().join(format!("crom-box-cli-kept-{}-{tag}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        let _ = std::fs::remove_dir_all(&k);
        Dir(d, k)
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(5, &self.0).unwrap()
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
        let _ = std::fs::remove_dir_all(&self.1);
    }
}

fn show() -> Request {
    Request::Show { since: Duration::from_secs(30), follow: false }
}

#[test]
fn on_it_keeps_and_shows_what_happens_and_off_it_stops() {
    let d = Dir::new("onoff");
    let domain = d.domain();
    // Off: said so, and nothing to mark.
    assert!(run(&show(), &domain).unwrap().contains("the black box is off"));
    assert!(run(&Request::Mark("x".into()), &domain).unwrap_err().contains("off"));
    let said = run(&Request::On { size: Some(32 << 20), dir: Some(d.1.clone()) }, &domain).unwrap();
    assert!(said.contains(&d.1.display().to_string()), "{said}");
    let config = std::fs::read_to_string(crom::Domain::file_in(&d.0, crom::Domain::blackbox_settings)).unwrap();
    assert!(config.contains(&format!("size\t{}", 32 << 20)) && config.contains("dir\t"), "{config}");
    assert_eq!(disk::size(&domain), 32 << 20);
    assert_eq!(disk::dir(&domain), d.1);
    // A component started now keeps; what is in the ring shows before the daemon has it.
    let mut c = Component::builder("talker").domain(domain.clone()).build().unwrap();
    let mut log = c.logger();
    log.set_console(false);
    log.warn("the map is old");
    log.info("not kept");
    let out = run(&show(), &domain).unwrap();
    assert!(out.contains("[WARN] [talker] log: the map is old"), "{out}");
    assert!(!out.contains("not kept"), "{out}");
    // A mark, from whoever marks.
    assert!(run(&Request::Mark("hit the door".into()), &domain).unwrap().contains("marked"));
    let out = run(&show(), &domain).unwrap();
    assert!(out.contains("mark: hit the door") && out.contains("[crom blackbox mark ("), "{out}");
    // As JSON: on, where, and the events in order.
    let j = json(&show(), &domain).unwrap().line();
    assert!(j.contains("\"on\":true") && j.contains("\"kind\":\"mark\"") && j.contains("\"version\":1"), "{j}");
    // Off: its ring and configuration gone.
    assert!(run(&Request::Off, &domain).unwrap().contains("off"));
    assert!(!crom::Domain::file_in(&d.0, crom::Domain::blackbox_settings).exists() && !d.0.join("blackbox").exists());
    assert!(run(&show(), &domain).unwrap().contains("the black box is off"));
    drop((log, c));
}

#[test]
fn incidents_are_listed_and_shown() {
    let d = Dir::new("incidents");
    let domain = d.domain();
    run(&Request::On { size: None, dir: Some(d.1.clone()) }, &domain).unwrap();
    assert_eq!(run(&Request::Incidents, &domain).unwrap(), "no incidents kept\n");
    let incidents = d.1.join("incidents");
    std::fs::create_dir_all(&incidents).unwrap();
    let record = |kind: Kind, level: crom::Level, text: &str| Record {
        kind: kind as u16,
        level: level as u8,
        pid: 7,
        mono_ns: 1,
        wall_ns: 1_797_000_000_000_000_000,
        domain_ns: 1,
        bytes: format!("/pilot\t{text}").into_bytes(),
    };
    let mut bytes = disk::encode(&record(Kind::Late, crom::Level::Warn, "3 cycle(s) over their deadline"));
    bytes.extend(disk::encode(&record(Kind::Reaction, crom::Level::Error, "deadline: stopped")));
    let name = disk::incident_name(1_797_000_000_000_000_000, "reaction");
    std::fs::write(incidents.join(&name), &bytes).unwrap();
    let list = run(&Request::Incidents, &domain).unwrap();
    assert!(
        list.starts_with(&name) && list.contains("2 events") && list.contains("[ERROR] /pilot: deadline: stopped"),
        "{list}"
    );
    // By its name, the start of it, or its file.
    for asked in [name.clone(), name[..15].to_string(), incidents.join(&name).display().to_string()] {
        let shown = run(&Request::Incident(asked.clone()), &domain).unwrap();
        assert_eq!(shown.lines().count(), 2, "{asked}: {shown}");
        assert!(shown.contains("[ERROR] [/pilot] reaction: deadline: stopped"), "{shown}");
    }
    assert!(run(&Request::Incident("nope".into()), &domain).unwrap_err().contains("no incident 'nope'"));
    let j = json(&Request::Incidents, &domain).unwrap().line();
    assert!(j.contains(&format!("\"name\":\"{name}\"")) && j.contains("\"events\":2"), "{j}");
    // A damaged incident: what is whole still shows.
    bytes.truncate(bytes.len() - 3);
    std::fs::write(incidents.join(&name), &bytes).unwrap();
    let shown = run(&Request::Incident(name.clone()), &domain).unwrap();
    assert_eq!(shown.lines().count(), 1, "{shown}");
    let first: Vec<Entry> = disk::decode(&bytes).iter().map(Entry::of).collect();
    assert_eq!(first[0].source, "/pilot");
}

#[test]
fn a_sealed_box_is_not_turned_off() {
    let d = Dir::new("sealed");
    let domain = d.domain();
    std::fs::create_dir_all(&d.0).unwrap();
    let seal = crom::sealed::Sealed { blackbox: true, ..Default::default() };
    crom::sealed::seal(&domain, &seal, "here").unwrap();
    assert!(run(&Request::Off, &domain).unwrap_err().contains("sealed"));
}

const BASE: &str = "system: s\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n";

#[test]
fn the_system_file_declares_its_black_box() {
    assert_eq!(System::parse(BASE).unwrap().blackbox, None);
    assert_eq!(System::parse(&format!("{BASE}blackbox: on\n")).unwrap().blackbox, Some(Settings::default()));
    assert_eq!(System::parse(&format!("{BASE}blackbox: off\n")).unwrap().blackbox, None);
    let s = System::parse(&format!("{BASE}blackbox:\n  size: 64M\n  incidents: 50\n  dir: /var/lib/box\n")).unwrap();
    assert_eq!(
        s.blackbox,
        Some(Settings { ring: None, size: Some(64 << 20), incidents: Some(50), dir: Some("/var/lib/box".into()) })
    );
    // In braces, as the documentation writes it, and yes/no in any of its words.
    let braces =
        System::parse(&format!("{BASE}blackbox: {{ size: 64M, incidents: 50, dir: /var/lib/box }}\n")).unwrap();
    assert_eq!(braces.blackbox, s.blackbox);
    assert_eq!(System::parse(&format!("{BASE}blackbox: yes\n")).unwrap().blackbox, Some(Settings::default()));
    assert_eq!(System::parse(&format!("{BASE}blackbox: 0\n")).unwrap().blackbox, None);
    for (bad, said) in [
        ("blackbox: maybe\n", "blackbox: 'maybe' is not on or off"),
        ("blackbox: { size: 64M, size: 1G }\n", "'size' is there twice"),
        ("blackbox:\n  size: 10K\n", "blackbox.size: '10K' is not a size from 1M to 64G"),
        ("blackbox:\n  incidents: 0\n", "blackbox.incidents: '0' is not a number from 1 to 10000"),
        ("blackbox:\n  dir: box\n", "blackbox.dir: 'box' is not an absolute path"),
        ("blackbox:\n  topics: [/scan]\n", "blackbox: unknown key 'topics'"),
    ] {
        let e = System::parse(&format!("{BASE}{bad}")).unwrap_err().join("\n");
        assert!(e.contains(said), "{bad}: {e}");
    }
    // Sealed: kept on, under the fingerprint.
    let setup = crom_cli::check::Setup { blackbox: true, ..crom_cli::check::Setup::default() };
    let sealed = crom_cli::check::seal_of(&setup);
    assert!(sealed.blackbox && sealed.body().contains("  blackbox: on\n"));
    assert_ne!(sealed.fingerprint(), crom_cli::check::seal_of(&crom_cli::check::Setup::default()).fingerprint());
    assert!(crom::sealed::Sealed::parse(&sealed.text()).unwrap().blackbox);
}

#[test]
fn a_release_carries_the_black_box_and_its_daemon_turns_it_on_first() {
    let s = System::parse(&format!("{BASE}blackbox:\n  incidents: 7\n")).unwrap();
    let dir = std::env::temp_dir().join(format!("crom-release-box-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let written = crom_cli::deploy::write_release_files(&s, "m", &dir).unwrap();
    let file = written.iter().find(|p| p.ends_with("crom.blackbox")).expect("the black box in the release");
    assert_eq!(Settings::decode(&std::fs::read_to_string(file).unwrap()).unwrap().incidents, Some(7));
    assert!(
        crom_cli::deploy::units::cromd_script(&s, &s.machines[0]).contains(" --blackbox \"$release/crom.blackbox\"")
    );
    let plain = System::parse(BASE).unwrap();
    assert!(!crom_cli::deploy::units::cromd_script(&plain, &plain.machines[0]).contains("--blackbox"));
    let Some(cromd) = support::cromd() else { return };
    // cromd gives it to the domain before anything; what cannot be read stops it, said.
    let shm = dir.join("shm");
    let mut child = std::process::Command::new(&cromd)
        .args(["--blackbox", file.to_str().unwrap()])
        .env("CROM_SHM_DIR", &shm)
        .env("ROS_DOMAIN_ID", "4")
        .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
        .env("CROM_SECURITY_DIR", dir.join("no-security"))
        .env("CROM_BLACKBOX_DIR", dir.join("kept"))
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .spawn()
        .unwrap();
    let domain = Domain::with_dir(4, &shm).unwrap();
    let start = std::time::Instant::now();
    while !dir.join("kept").join("incidents").is_dir() {
        assert!(start.elapsed() < Duration::from_secs(10), "the archiver never started");
        std::thread::sleep(Duration::from_millis(20));
    }
    let _ = child.kill();
    let _ = child.wait();
    assert_eq!(Settings::of(&domain).unwrap().incidents, Some(7));
    assert_eq!(disk::dir(&domain), dir.join("kept"));
    std::fs::write(file, "colour\tred\n").unwrap();
    for args in [vec!["--blackbox", file.to_str().unwrap()], vec!["--blackbox", "/nowhere"], vec!["--blackbox"]] {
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
