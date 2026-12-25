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

//! A sealed system from the command line: `crom check --seal`, `crom seal`, what `crom ps`
//! says, `cromd --sealed`, and `closed: true` in `crom deploy`.

#[path = "support/cromd.rs"]
mod support;

use crom::sealed::{self, Sealed, ANY_MACHINE};
use crom::{Component as CromComponent, Domain, Options};
use crom_cli::check::{self, Component, Port, Setup};
use crom_cli::deploy::start::{self, Came};
use crom_cli::deploy::system::System;
use crom_cli::deploy::{self, units, Request};
use crom_cli::seal;
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

struct Dir(PathBuf);

impl Dir {
    fn new(what: &str) -> Dir {
        static N: AtomicU32 = AtomicU32::new(0);
        let d = PathBuf::from(format!(
            "/dev/shm/crom-seal-test-{what}-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        Dir(d)
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn component(fqn: &str, machine: Option<&str>, kind: &str, name: &str) -> Component {
    let mut c =
        Component { fqn: fqn.into(), from: "test".into(), machine: machine.map(str::to_string), ..Default::default() };
    c.ports
        .entry(kind.into())
        .or_default()
        .insert(name.into(), Port { ros_type: "t/msg/Text".into(), ..Port::default() });
    c
}

#[test]
fn what_was_checked_is_sealed_each_component_on_its_machine() {
    let mut ros2 = component("/rviz", None, "inputs", "/map");
    ros2.ros2 = true;
    let setup = Setup {
        components: vec![
            component("/talker", Some("robot"), "outputs", "/chatter"),
            component("/listener", None, "inputs", "/chatter"),
            ros2,
        ],
        external: vec!["/scan".into()],
        multi: vec!["/diag".into()],
        unknown: vec!["driver".into()],
        ..Setup::default()
    };
    let s = check::seal_of(&setup);
    assert_eq!(s.components.keys().collect::<Vec<_>>(), ["/listener", "/talker"], "ROS 2 nodes are not sealed");
    assert_eq!(s.components["/talker"].machine, "robot");
    assert_eq!(s.components["/listener"].machine, ANY_MACHINE);
    assert_eq!(s.components["/talker"].ports["outputs"]["/chatter"].ros_type, "t/msg/Text");
    assert_eq!((s.external.clone(), s.multi.clone()), (vec!["/scan".to_string()], vec!["/diag".to_string()]));
    let d = Dir::new("write");
    let file = d.0.join("crom.sealed.yaml");
    let said = check::write_seal(&setup, &file).unwrap();
    assert!(
        said.starts_with(&format!(
            "sealed into {} (fingerprint {}): 2 component(s)",
            file.display(),
            sealed::short(&s.fingerprint())
        )),
        "{said}"
    );
    assert!(
        said.contains("not described: driver: if they make CROM components, a sealed system refuses them"),
        "{said}"
    );
    assert_eq!(Sealed::parse(&std::fs::read_to_string(&file).unwrap()).unwrap(), s);
}

// Verifies CK-71.
#[test]
fn check_seals_only_what_fits_together() {
    let d = Dir::new("check");
    let good = d.0.join("good.yaml");
    std::fs::write(&good, "/talker:\n  crom:\n    outputs:\n      /chatter:\n        type: t/msg/Text\n/listener:\n  crom:\n    inputs:\n      /chatter:\n        type: t/msg/Text\n").unwrap();
    let bad = d.0.join("bad.yaml");
    std::fs::write(&bad, "/lonely:\n  crom:\n    inputs:\n      /nobody:\n        type: t/msg/Text\n").unwrap();
    let file = d.0.join("sealed.yaml");
    let request = |descriptions: Vec<PathBuf>| check::Request {
        descriptions,
        seal: Some(file.clone()),
        ..check::Request::default()
    };
    let (text, errors) = check::run(&request(vec![bad.clone()]), None).unwrap();
    assert_eq!(errors, 1);
    assert!(text.ends_with(&format!("not sealed into {}: it does not fit together\n", file.display())), "{text}");
    assert!(!file.exists());
    let (text, errors) = check::run(&request(vec![good]), None).unwrap();
    assert_eq!(errors, 0, "{text}");
    assert!(text.contains("sealed into"), "{text}");
    let s = Sealed::parse(&std::fs::read_to_string(&file).unwrap()).unwrap();
    assert_eq!(s.components.len(), 2);
    // The command line.
    let r = check::parse_args(&["--seal", "x.yaml", "a.yaml"]).unwrap();
    assert_eq!(r.seal, Some(PathBuf::from("x.yaml")));
    assert!(check::parse_args(&["--seal"]).is_err());
    assert!(check::parse_args(&["--live", "--seal", "x.yaml"]).unwrap_err().contains("--seal checks the processes"));
}

fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    s.insert("t/msg/Text", "string data");
    s
}

fn sealed_file(d: &Dir, machines: &[(&str, &str)]) -> PathBuf {
    let mut s = Sealed::default();
    for (node, machine) in machines {
        s.components
            .insert(node.to_string(), sealed::SealedComponent { machine: machine.to_string(), ..Default::default() });
    }
    let file = d.0.join("seal.yaml");
    std::fs::write(&file, s.text()).unwrap();
    file
}

#[test]
fn crom_seal_seals_says_how_it_is_and_lifts_it() {
    let d = Dir::new("seal");
    let domain = Domain::with_dir(3, d.0.join("shm")).unwrap();
    assert_eq!(seal::parse(&[]).unwrap(), seal::Request::Status);
    assert_eq!(seal::parse(&["--off"]).unwrap(), seal::Request::Off);
    assert_eq!(
        seal::parse(&["s.yaml", "--machine", "robot"]).unwrap(),
        seal::Request::Seal { file: "s.yaml".into(), machine: Some("robot".into()) }
    );
    for bad in [
        &["s.yaml", "--off"][..],
        &["--machine", "r"],
        &["--off", "--machine", "r"],
        &["a", "b"],
        &["--bogus"],
        &["--machine"],
    ] {
        assert!(seal::parse(bad).is_err(), "{bad:?}");
    }
    assert_eq!(seal::run(&seal::Request::Status, &domain).unwrap(), "domain 3 is not sealed\n");
    assert_eq!(seal::ps_line(&domain), None);

    // The robot runs /talker and /planner; the listener runs anywhere.
    let file = sealed_file(&d, &[("/talker", "robot"), ("/planner", "robot"), ("/listener", ANY_MACHINE)]);
    let said = seal::run(&seal::Request::Seal { file: file.clone(), machine: None }, &domain).unwrap();
    assert!(said.starts_with("domain 3 sealed as robot\nsealed "), "{said}");
    assert!(said.contains("as robot: incomplete: /planner, /talker not running"), "{said}");
    let talker = CromComponent::builder("talker").domain(domain.clone()).interfaces(interfaces()).build().unwrap();
    let line = seal::ps_line(&domain).unwrap();
    assert!(line.ends_with("as robot: incomplete: /planner not running\n"), "{line}");
    let planner = CromComponent::builder("planner").domain(domain.clone()).interfaces(interfaces()).build().unwrap();
    assert!(seal::ps_line(&domain).unwrap().ends_with("as robot: complete\n"));
    // What is refused is counted and shown.
    assert!(CromComponent::builder("intruder").domain(domain.clone()).interfaces(interfaces()).build().is_err());
    let line = seal::ps_line(&domain).unwrap();
    assert!(line.ends_with("as robot: complete; 1 refused (crom seal)\n"), "{line}");
    let status = seal::run(&seal::Request::Status, &domain).unwrap();
    assert!(
        status.contains("  fingerprint ") && status.contains("refused (pid ") && status.contains("/intruder"),
        "{status}"
    );
    drop((talker, planner));

    // Lifted: anything again.
    assert_eq!(
        seal::run(&seal::Request::Off, &domain).unwrap(),
        "domain 3: the seal is lifted: anything may run again\n"
    );
    assert_eq!(seal::run(&seal::Request::Off, &domain).unwrap(), "domain 3 was not sealed\n");
    assert!(CromComponent::builder("intruder").domain(domain.clone()).interfaces(interfaces()).build().is_ok());

    // Several machines: say which; one it has nothing on: refused; a file edited: refused.
    let two = sealed_file(&d, &[("/a", "robot"), ("/b", "laptop")]);
    let e = seal::run(&seal::Request::Seal { file: two.clone(), machine: None }, &domain).unwrap_err();
    assert!(e.contains("several machines (laptop, robot): say which this is with --machine"), "{e}");
    let said = seal::run(&seal::Request::Seal { file: two.clone(), machine: Some("tv".into()) }, &domain).unwrap();
    assert!(said.contains("~ no component of the seal runs on tv (they run on: laptop, robot)"), "{said}");
    assert!(seal::run(&seal::Request::Seal { file: two.clone(), machine: Some("laptop".into()) }, &domain).is_ok());
    std::fs::write(&two, std::fs::read_to_string(&two).unwrap().replace("laptop", "tablet")).unwrap();
    let e = seal::run(&seal::Request::Seal { file: two, machine: Some("tablet".into()) }, &domain).unwrap_err();
    assert!(e.contains("edited after it was sealed"), "{e}");
    // A seal broken in the domain: said by ps, and everything refused.
    std::fs::write(d.0.join("shm/sealed.yaml"), "garbage: [").unwrap();
    assert!(seal::ps_line(&domain).unwrap().contains("the seal of the domain cannot be used"));
}

#[test]
fn cromd_seals_the_domain_before_anything_or_does_not_run() {
    let d = Dir::new("cromd");
    let Some(cromd) = support::cromd() else { return };
    let file = sealed_file(&d, &[("/talker", "robot")]);
    let shm = d.0.join("shm");
    let mut child = std::process::Command::new(&cromd)
        .args(["--sealed", file.to_str().unwrap(), "--machine", "robot"])
        .env("CROM_SHM_DIR", &shm)
        .env("ROS_DOMAIN_ID", "3")
        .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::piped())
        .spawn()
        .unwrap();
    let start = Instant::now();
    while !shm.join("sealed.yaml").exists() {
        assert!(start.elapsed() < Duration::from_secs(10), "not sealed");
        std::thread::sleep(Duration::from_millis(20));
    }
    let _ = child.kill();
    let _ = child.wait();
    let s = sealed::of_domain(&Domain::with_dir(3, &shm).unwrap()).unwrap().unwrap();
    assert_eq!(s.machine.as_deref(), Some("robot"));
    // What cannot be sealed stops it, said.
    std::fs::write(&file, std::fs::read_to_string(&file).unwrap().replace("robot", "other")).unwrap();
    for args in
        [vec!["--sealed", file.to_str().unwrap()], vec!["--sealed", "/nowhere.yaml"], vec!["--machine", "robot"]]
    {
        let out = std::process::Command::new(&cromd)
            .args(&args)
            .env("CROM_SHM_DIR", d.0.join("shm2"))
            .env("ROS_DOMAIN_ID", "3")
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(2), "{args:?}");
        assert!(String::from_utf8_lossy(&out.stderr).starts_with("cromd: "), "{args:?}");
    }
}

const BASE: &str = "system: s\nmachines:\n  robot:\n    ssh: h\n    processes:\n      p:\n        run: x\n";

#[test]
fn a_closed_system_is_checked_sealed_and_kept_by_deploy() {
    let s = System::parse(&format!("{BASE}closed: true\n")).unwrap();
    assert!(s.closed);
    assert!(!System::parse(BASE).unwrap().closed);
    assert!(System::parse(&format!("{BASE}closed: maybe\n"))
        .unwrap_err()
        .join("\n")
        .contains("closed: 'maybe' is not on or off"));
    assert!(System::parse(&format!("{BASE}closed: yes\n")).unwrap().closed);
    // cromd seals at start, as this machine.
    let script = units::cromd_script(&s, &s.machines[0]);
    assert!(script.contains("--sealed \"$release/crom.sealed.yaml\" --machine 'robot'"), "{script}");
    assert!(!units::cromd_script(&System::parse(BASE).unwrap(), &s.machines[0]).contains("--sealed"));
    // A release is good only once everything sealed for the machine runs.
    assert!(crom_cli::deploy::units::start_file(&s).contains("closed=yes\n"));
    let program = crom_cli::deploy::switch::program();
    assert!(program.contains("crom seal") && program.contains("\": complete\""), "{program}");
    assert_eq!(
        start::parse_wait(
            "timeout=yes\nleader_state=\nsealed=sealed 1234 as robot: incomplete: /p not running\nstopped=\n"
        ),
        Came::Incomplete("sealed 1234 as robot: incomplete: /p not running".into())
    );
    // Not without its check; with it, the seal goes into the release.
    let d = Dir::new("deploy");
    let file = d.0.join("crom.system.yaml");
    std::fs::write(&file, format!("{BASE}closed: true\n").replace("run: x", "run: 'true'")).unwrap();
    let mut out = Vec::new();
    let e = deploy::run(&Request::Check { file: file.clone(), check: false, json: false }, &mut out).unwrap_err();
    assert!(e.contains("--no-check cannot go with it"), "{e}");
    let mut out = Vec::new();
    deploy::run(
        &Request::Deploy { file: file.clone(), target: None, dry_run: true, check: true, json: false },
        &mut out,
    )
    .unwrap();
    let said = String::from_utf8(out).unwrap();
    assert!(said.contains("closed: sealed (fingerprint "), "{said}");
    let written = d.0.join("build/crom_deploy/robot/crom.sealed.yaml");
    assert!(Sealed::parse(&std::fs::read_to_string(&written).unwrap()).is_ok());
    let _ = Options::default();
}

// Verifies CK-15, CK-71.
#[test]
fn what_check_finds_stops_a_deploy_only_in_a_system_that_declares_rigor() {
    let d = Dir::new("rigor");
    // A process whose component reads what nobody writes: an error for crom check.
    let run = r#"printf '/lonely:\n  crom:\n    inputs:\n      /nobody:\n        type: t/msg/Text\n' > "${CROM_DESCRIBE}1.yaml""#;
    let base = format!("system: s\nmachines:\n  robot:\n    ssh: h\n    processes:\n      p:\n        run: {run}\n");
    let deploy_check = |extra: &str| {
        let file = d.0.join("crom.system.yaml");
        std::fs::write(&file, format!("{base}{extra}")).unwrap();
        let mut out = Vec::new();
        let r = deploy::run(&Request::Check { file, check: true, json: false }, &mut out);
        (r, String::from_utf8(out).unwrap())
    };
    // As a beginner writes it: said, and it goes on.
    let (r, said) = deploy_check("");
    assert!(r.is_ok(), "{r:?}");
    assert!(said.contains("! /lonely reads /nobody") && said.contains("going on all the same"), "{said}");
    assert!(!deploy::declares_rigor(&System::parse(BASE).unwrap()));
    // Declared rigor: it stops.
    let (r, _) = deploy_check("closed: true\n");
    assert!(r.unwrap_err().contains("which declares rigor"));
    let (r, _) = deploy_check("chains:\n  c:\n    path: [/a, /lonely, /b]\n    max_latency: 10ms\n");
    assert!(r.unwrap_err().contains("which declares rigor"));
    // And no deploy of modes without the check.
    let file = d.0.join("crom.system.yaml");
    std::fs::write(&file, format!("{base}modes:\n  a:\n    active: [/lonely]\n")).unwrap();
    let e = deploy::run(&Request::Check { file, check: false, json: false }, &mut Vec::new()).unwrap_err();
    assert!(e.contains("--no-check cannot go with them"), "{e}");
    // Modes too: a mode that does not fit is no safe mode.
    let (r, _) = deploy_check("modes:\n  a:\n    active: [/lonely]\n");
    assert!(r.unwrap_err().contains("which declares rigor"));
}
