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

//! The modes of a system (D-105): how the file declares them, how they are checked, and
//! how they are loaded into a domain.

#[path = "support/cromd.rs"]
mod support;

use crom::modes::{Condition, Rule};
use crom::DomainTable as _;
use crom_cli::deploy::system::System;
use std::time::{Duration, Instant};

const BASE: &str = "system: s\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n";

const MODES: &str = "modes:
  nominal:
    active: [/camera, /lidar, /pilot]
    parameters:
      /pilot:
        max_speed: 1.0
        name: 'fast one'
  degraded:
    active: [/lidar, /pilot]
    parameters:
      /pilot:
        max_speed: 0.3
  safe_stop:
    active: [/lidar, /stopper]
  within: 800ms
  when:
    lost /camera: degraded
    stale /scan 300ms: safe_stop
";

fn errors(modes: &str) -> String {
    System::parse(&format!("{BASE}{modes}")).unwrap_err().join("\n")
}

#[test]
fn the_file_declares_modes_from_the_most_capable_to_the_safest() {
    let s = System::parse(&format!("{BASE}{MODES}")).unwrap();
    let t = s.modes.unwrap();
    let names: Vec<_> = t.modes.iter().map(|m| m.name.as_str()).collect();
    assert_eq!(names, ["nominal", "degraded", "safe_stop"]);
    assert_eq!((t.initial.as_str(), t.safe.as_str()), ("nominal", "safe_stop"));
    assert_eq!(t.within, Duration::from_millis(800));
    assert_eq!(t.modes[0].active, ["/camera", "/lidar", "/pilot"]);
    assert_eq!(
        t.modes[0].parameters,
        [
            ("/pilot".to_string(), "max_speed".to_string(), "1.0".to_string()),
            ("/pilot".to_string(), "name".to_string(), "'fast one'".to_string())
        ]
    );
    assert!(t.modes[2].parameters.is_empty());
    assert_eq!(
        t.rules,
        [
            Rule { when: Condition::Lost("/camera".into()), go: "degraded".into() },
            Rule { when: Condition::Stale("/scan".into(), Duration::from_millis(300)), go: "safe_stop".into() },
        ]
    );
    // What a domain is given reads back the same.
    assert_eq!(crom::modes::Table::decode(&t.encode()).unwrap(), t);
    // Without modes, none.
    assert!(System::parse(BASE).unwrap().modes.is_none());
}

#[test]
fn initial_safe_and_within_may_be_said() {
    let s =
        System::parse(&format!("{BASE}modes:\n  a:\n    active: /x\n  b:\n    active: []\n  initial: b\n  safe: b\n"))
            .unwrap();
    let t = s.modes.unwrap();
    assert_eq!((t.initial.as_str(), t.safe.as_str(), t.within), ("b", "b", crom::modes::WITHIN));
    assert_eq!(t.modes[0].active, ["/x"]);
}

// Where a failed change goes and how long the rules wait after a change (D-121).
#[test]
fn fallbacks_and_settling_may_be_said() {
    let s = System::parse(&format!(
        "{BASE}modes:\n  nominal:\n    active: [/camera, /pilot]\n    fallback: blind\n  blind:\n    active: /pilot\n  \
         safe_stop:\n    active: []\n  settle: 300ms\n"
    ))
    .unwrap();
    let t = s.modes.unwrap();
    assert_eq!(t.modes[0].fallback.as_deref(), Some("blind"));
    assert_eq!((t.fallback_of("nominal"), t.fallback_of("blind")), ("blind", "safe_stop"));
    assert_eq!(t.settle, Duration::from_millis(300));
    assert_eq!(crom::modes::Table::decode(&t.encode()).unwrap(), t);
}

// Verifies SR-36, CK-69.
#[test]
fn every_mistake_in_the_modes_is_said_where_it_is() {
    let says = |modes: &str, what: &[&str]| {
        let e = errors(modes);
        for w in what {
            assert!(e.contains(w), "{modes}\nsays:\n{e}\nnot: {w}");
        }
    };
    says("modes: [a, b]\n", &["modes: expected modes by name"]);
    says("modes:\n  initial: a\n", &["modes: no mode"]);
    says("modes:\n  a:\n    active: [pilot]\n", &["modes.a.active: 'pilot' is not the full name"]);
    says("modes:\n  a:\n    run: [/x]\n", &["modes.a: unknown key 'run'"]);
    says("modes:\n  a b:\n    active: [/x]\n", &["a mode name may only have"]);
    says("modes:\n  a:\n    parameters: [/x]\n", &["modes.a.parameters: expected components"]);
    says("modes:\n  a:\n    parameters:\n      /x: 1\n", &["modes.a.parameters./x: expected parameters"]);
    says("modes:\n  a:\n    parameters:\n      x:\n        p: 1\n", &["'x' is not the full name of a component"]);
    says(
        "modes:\n  a:\n    parameters:\n      /x:\n        p:\n          q: 1\n",
        &["modes.a.parameters./x.p: expected a value"],
    );
    says("modes:\n  a:\n    active: /x\n  within: soon\n", &["modes.within: not a duration"]);
    says("modes:\n  a:\n    active: /x\n  within: 0ms\n", &["modes.within: not a duration"]);
    says("modes:\n  a:\n    active: /x\n  when: [x]\n", &["modes.when: expected conditions"]);
    says(
        "modes:\n  a:\n    active: /x\n  when:\n    lost x: a\n",
        &["expected 'lost /component' or 'stale /topic 300ms'"],
    );
    says(
        "modes:\n  a:\n    active: /x\n  when:\n    stale /s soon: a\n",
        &["modes.when.stale /s soon: 'soon' is not a duration"],
    );
    says("modes:\n  a:\n    active: /x\n  when:\n    broken /x: a\n", &["expected 'lost /component'"]);
    // What does not hold together: the safe mode, the modes rules go to.
    says("modes:\n  a:\n    active: /x\n  b:\n    active: /y\n  safe: a\n", &["must be the last mode"]);
    says("modes:\n  a:\n    active: /x\n  b:\n    active: /y\n  initial: c\n", &["initial: no mode 'c'"]);
    says(
        "modes:\n  a:\n    active: /x\n  b:\n    active: /y\n  when:\n    lost /x: a\n",
        &["only goes to a safer one"],
    );
    says("modes:\n  a:\n    active: /x\n  b:\n    active: /y\n  when:\n    lost /x: c\n", &["no mode 'c'"]);
    says("modes:\n  a:\n    active: [/x, /x]\n", &["/x is active twice"]);
    says(
        "modes:\n  a:\n    active: /x\n  b:\n    active: /y\n    fallback: a\n",
        &["mode 'b': its fallback 'a' is not a safer mode"],
    );
    says("modes:\n  a:\n    active: /x\n    fallback: c\n  b:\n    active: /y\n", &["fallback: no mode 'c'"]);
    says("modes:\n  a:\n    active: /x\n    fallback: [b]\n  b:\n    active: /y\n", &["modes.a.fallback: expected"]);
    says("modes:\n  a:\n    active: /x\n  settle: soon\n", &["modes.settle: not a duration"]);
    // Several at once, all said.
    says("modes:\n  a:\n    active: [x]\n  within: soon\n", &["'x' is not the full name", "modes.within"]);
}

mod against_the_components {
    use crom::ParamValue;
    use crom_cli::check::{check, Component, Declared, Finding, Level, Port, Setup};
    use crom_cli::deploy::system::System;
    use std::time::Duration;

    fn component(fqn: &str, inputs: &[(&str, bool)], outputs: &[&str]) -> Component {
        let mut c = Component { fqn: fqn.into(), from: "process p".into(), ..Component::default() };
        let port = |fresh: bool| Port { max_age: fresh.then(|| Duration::from_millis(100)), ..Port::default() };
        c.ports.insert("inputs".into(), inputs.iter().map(|(t, f)| (t.to_string(), port(*f))).collect());
        c.ports.insert("outputs".into(), outputs.iter().map(|t| (t.to_string(), Port::default())).collect());
        c
    }

    // A robot: camera and lidar feed the pilot, which drives the base; a stopper too.
    fn robot() -> Vec<Component> {
        let mut pilot = component("/pilot", &[("/scan", true), ("/image", false)], &["/cmd"]);
        let speed = |v: f64, read_only: bool| Declared {
            value: Some(ParamValue::Double(v)),
            range: Some((0.0, 2.0)),
            read_only,
            required: false,
        };
        pilot.params.insert("max_speed".into(), speed(1.0, false));
        pilot.params.insert("wheel_base".into(), speed(0.3, true));
        let name = Declared {
            value: Some(ParamValue::String("pilot".into())),
            range: None,
            read_only: false,
            required: false,
        };
        pilot.params.insert("name".into(), name);
        vec![
            component("/camera", &[], &["/image"]),
            component("/lidar", &[], &["/scan"]),
            pilot,
            component("/stopper", &[], &["/cmd"]),
            component("/base", &[("/cmd", true)], &[]),
        ]
    }

    fn findings(modes: &str, cs: Vec<Component>) -> Vec<Finding> {
        let system = System::parse(&format!("{}{modes}", super::BASE)).unwrap();
        let setup = Setup { components: cs, modes: system.modes, multi: vec!["/cmd".into()], ..Setup::default() };
        check(&setup).into_iter().filter(|f| f.text.starts_with("modes:")).collect()
    }

    fn errors(modes: &str, cs: Vec<Component>) -> Vec<String> {
        findings(modes, cs).into_iter().filter(|f| f.level == Level::Error).map(|f| f.text).collect()
    }

    #[test]
    fn modes_that_fit_their_components_say_nothing() {
        let found = findings(super::MODES, robot());
        assert!(found.is_empty(), "{found:?}");
    }

    // Verifies SR-34, CK-62.
    #[test]
    fn a_mode_without_a_writer_for_what_it_needs_is_an_error() {
        // In degraded the lidar is off: the pilot, with a contract on /scan, has nobody.
        let modes = "modes:\n  nominal:\n    active: [/lidar, /pilot]\n  degraded:\n    active: [/pilot]\n";
        let e = errors(modes, robot());
        assert_eq!(
            e,
            ["modes: in degraded, /pilot reads /scan and nobody writes it (it is written by /lidar, not active in it)"]
        );
        // /image has no contract: the camera off is no error.
        assert!(errors("modes:\n  a:\n    active: [/lidar, /pilot]\n", robot()).is_empty());
        // What no mode names keeps running, and what is outside counts.
        assert!(errors("modes:\n  a:\n    active: [/pilot]\n", robot()).is_empty());
        let mut cs = robot();
        cs.retain(|c| c.fqn != "/lidar");
        assert_eq!(errors("modes:\n  a:\n    active: [/pilot]\n", cs.clone()).len(), 1);
        let system =
            System::parse(&format!("{}external: [/scan]\nmodes:\n  a:\n    active: [/pilot]\n", super::BASE)).unwrap();
        let setup = Setup { components: cs, modes: system.modes, external: system.external, ..Setup::default() };
        assert!(!check(&setup).iter().any(|f| f.text.starts_with("modes:")));
    }

    // Verifies CK-62.
    #[test]
    fn an_input_in_a_chain_needs_a_writer_too() {
        let mut cs = robot();
        // Its contract gone, /image is in a chain.
        cs[2].ports.get_mut("inputs").unwrap().get_mut("/scan").unwrap().max_age = None;
        let system = System::parse(&format!(
            "{}chains:\n  see:\n    path: [/image, /pilot, /cmd]\n    max_latency: 50ms\nmodes:\n  a:\n    active: [/camera, /pilot]\n  b:\n    active: [/pilot]\n",
            super::BASE
        ))
        .unwrap();
        let setup = Setup { components: cs, modes: system.modes, chains: system.chains, ..Setup::default() };
        let e: Vec<String> =
            check(&setup).into_iter().filter(|f| f.text.starts_with("modes:")).map(|f| f.text).collect();
        assert_eq!(
            e,
            ["modes: in b, /pilot reads /image and nobody writes it (it is written by /camera, not active in it)"]
        );
    }

    // Verifies CK-63, CK-64, CK-65.
    #[test]
    fn the_parameters_of_a_mode_are_checked_as_the_component_would() {
        let p = |v: &str| {
            format!("modes:\n  a:\n    active: [/lidar, /pilot]\n    parameters:\n      /pilot:\n        {v}\n")
        };
        assert!(errors(&p("max_speed: 0.5"), robot()).is_empty());
        let e = errors(&p("max_speed: 3.0"), robot());
        assert!(e.len() == 1 && e[0].starts_with("modes: a gives /pilot 3.0: ") && e[0].contains("between"), "{e:?}");
        let e = errors(&p("max_speed: fast"), robot());
        assert!(e.len() == 1 && e[0].contains("type"), "{e:?}");
        assert_eq!(errors(&p("wheel_base: 0.4"), robot()), ["modes: a gives /pilot wheel_base, which is read only"]);
        assert_eq!(errors(&p("max_sped: 0.4"), robot()), ["modes: a gives /pilot max_sped, which it does not declare"]);
    }

    #[test]
    fn what_the_modes_name_must_exist() {
        let e = errors(
            "modes:\n  a:\n    active: [/lidar, /radar]\n  b:\n    active: [/lidar]\n  when:\n    lost /sonar: b\n    stale /odom 1s: b\n",
            robot(),
        );
        assert_eq!(
            e,
            [
                "modes: /radar is named, and no process declares it",
                "modes: rule lost /sonar names /sonar, and no process declares it",
                "modes: rule stale /odom 1000ms watches /odom, and nothing here reads or writes it",
            ]
        );
    }

    // Verifies CK-66.
    #[test]
    fn a_safe_mode_that_activates_nothing_is_warned() {
        let found = findings("modes:\n  a:\n    active: [/lidar]\n  off:\n    active: []\n", robot());
        assert_eq!(found.len(), 1, "{found:?}");
        assert_eq!(found[0].level, Level::Warning);
        assert!(found[0].text.contains("the safe mode off activates nothing"));
    }
}

#[test]
fn a_release_carries_the_modes_and_its_daemon_keeps_them_from_the_start() {
    let mut s = System::parse(&format!("{BASE}{MODES}")).unwrap();
    let dir = std::env::temp_dir().join(format!("crom-release-modes-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    // Not known to be kept here (crom check says which machine keeps them): not carried.
    let written = crom_cli::deploy::write_release_files(&s, "m", &dir).unwrap();
    assert!(!written.iter().any(|p| p.ends_with("crom.modes")));
    assert!(!crom_cli::deploy::units::cromd_script(&s, &s.machines[0]).contains("--modes"));
    s.modes_machine = Some("m".into());
    let written = crom_cli::deploy::write_release_files(&s, "m", &dir).unwrap();
    let file = written.iter().find(|p| p.ends_with("crom.modes")).expect("the modes in the release");
    let table = crom::modes::Table::decode(&std::fs::read_to_string(file).unwrap()).unwrap();
    assert_eq!(Some(table), s.modes);
    let script = crom_cli::deploy::units::cromd_script(&s, &s.machines[0]);
    assert!(script.contains(" --modes \"$release/crom.modes\""), "{script}");
    // Without modes, neither.
    s.modes = None;
    let _ = std::fs::remove_dir_all(&dir);
    let written = crom_cli::deploy::write_release_files(&s, "m", &dir).unwrap();
    assert!(!written.iter().any(|p| p.ends_with("crom.modes")));
    assert!(!crom_cli::deploy::units::cromd_script(&s, &s.machines[0]).contains("--modes"));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn cromd_gives_the_domain_its_modes_before_anything_or_does_not_run() {
    let Some(cromd) = support::cromd() else { return };
    let dir = std::env::temp_dir().join(format!("crom-cromd-modes-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("crom.modes");
    let table = System::parse(&format!("{BASE}{MODES}")).unwrap().modes.unwrap();
    std::fs::write(&file, table.encode()).unwrap();
    let shm = dir.join("shm");
    let mut child = std::process::Command::new(&cromd)
        .args(["--modes", file.to_str().unwrap()])
        .env("CROM_SHM_DIR", &shm)
        .env("ROS_DOMAIN_ID", "4")
        .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
        .env("CROM_SECURITY_DIR", dir.join("no-security"))
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .spawn()
        .unwrap();
    let domain = crom::Domain::with_dir(4, &shm).unwrap();
    let start = Instant::now();
    // In the domain, and kept: it tries its initial mode at once (nobody runs: it fails,
    // and says so).
    let status = loop {
        if let Some(s) = crom::modes::ModeStatus::read(&domain).filter(|s| s.phase != crom::modes::Phase::Changing) {
            break s;
        }
        assert!(start.elapsed() < Duration::from_secs(10), "the modes were not kept");
        std::thread::sleep(Duration::from_millis(20));
    };
    let _ = child.kill();
    let _ = child.wait();
    assert_eq!(crom::modes::Table::read(&domain).unwrap(), Some(table));
    assert!(status.missing.iter().any(|m| m.contains("not running")), "{status:?}");
    // The daemon is gone (Aud-9): a change asked now fails at once, saying why, instead of
    // waiting for an answer that never comes; from a program and as crom mode set does.
    let asked = Instant::now();
    let e = crom::modes::set_and_wait(&domain, None, "degraded", "test", None).unwrap_err();
    assert!(e.contains("no daemon to take it"), "{e}");
    let asker = crom::Component::builder("asker").domain(domain.clone()).build().unwrap();
    let request = asker.modes().unwrap().set("degraded");
    let failed = loop {
        match request.outcome() {
            Err(e) => break e.to_string(),
            Ok(Some(done)) => panic!("an answer from nobody: {done:?}"),
            Ok(None) => {}
        }
        assert!(asked.elapsed() < Duration::from_secs(2), "no answer, and no failure either");
        std::thread::sleep(Duration::from_millis(10));
    };
    assert!(failed.contains("no daemon to take it"), "{failed}");
    // What cannot be read stops it, said.
    std::fs::write(&file, "mode\ta\nlost\t/x\ta\n").unwrap();
    for args in [vec!["--modes", file.to_str().unwrap()], vec!["--modes", "/nowhere"], vec!["--modes"]] {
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
fn who_may_change_the_mode_of_a_machine_is_in_access() {
    let text = |modes: &str| {
        format!("{BASE}security: on\naccess:\n  laptop:\n    subscribe: [/crom/mode]\n    modes: {modes}\n")
    };
    let s = System::parse(&text("[robot, lab*]")).unwrap();
    assert_eq!(s.access["laptop"].modes, ["robot", "lab*"]);
    assert_eq!(System::parse(&text("'*'")).unwrap().access["laptop"].modes, ["*"]);
    let e = System::parse(&text("[robot/arm]")).unwrap_err().join("\n");
    assert!(e.contains("access.laptop.modes: 'robot/arm' is not the name of a machine (or *)"), "{e}");
}

#[test]
fn the_mode_of_another_machine_is_asked_with_its_name() {
    use crom_cli::mode::{parse, Request};
    let m = Some("robot".to_string());
    assert_eq!(parse(&[]).unwrap(), Request::Show { machine: None });
    assert_eq!(parse(&["--machine", "robot"]).unwrap(), Request::Show { machine: m.clone() });
    assert_eq!(
        parse(&["set", "degraded", "--machine", "robot"]).unwrap(),
        Request::Set { machine: m.clone(), mode: "degraded".into(), timeout: None, because: None }
    );
    // With a reason, for the log (D-121).
    assert_eq!(
        parse(&["set", "degraded", "--because", "camera lost: blind estimate"]).unwrap(),
        Request::Set {
            machine: None,
            mode: "degraded".into(),
            timeout: None,
            because: Some("camera lost: blind estimate".into())
        }
    );
    assert_eq!(
        parse(&["--machine", "robot", "log", "--all"]).unwrap(),
        Request::Log { machine: m, all: true, follow: false }
    );
    // Load and clear are for this machine: they take no --machine.
    let e = parse(&["load", "--machine", "robot"]).unwrap_err();
    assert!(e.contains("mode load: unexpected argument '--machine'"), "{e}");
    assert!(parse(&["--machine"]).unwrap_err().contains("mode: --machine needs a value"));
    assert!(parse(&["set"]).unwrap_err().contains("mode set: needs <mode>"));
    assert!(parse(&["fly"]).unwrap_err().contains("mode: expected load, set, log, clear, not 'fly'"));
}

// Verifies CK-34.
#[test]
fn the_modes_are_kept_by_the_daemon_of_one_machine() {
    use crom_cli::check::{check, Component, Setup};
    let on = |fqn: &str, machine: &str| Component {
        fqn: fqn.into(),
        from: "process p".into(),
        machine: Some(machine.into()),
        ..Component::default()
    };
    let system =
        System::parse(&format!("{BASE}modes:\n  a:\n    active: [/lidar, /planner]\n  b:\n    active: [/lidar]\n"))
            .unwrap();
    let table = system.modes.clone().unwrap();
    let one = vec![on("/lidar", "robot"), on("/planner", "robot")];
    assert_eq!(crom_cli::check::modes::machine_of(&table, &one).as_deref(), Some("robot"));
    let two = vec![on("/lidar", "robot"), on("/planner", "laptop")];
    assert_eq!(crom_cli::check::modes::machine_of(&table, &two), None);
    let setup = Setup { components: two, modes: system.modes, ..Setup::default() };
    let e: Vec<String> = check(&setup).into_iter().map(|f| f.text).filter(|t| t.starts_with("modes:")).collect();
    assert_eq!(
        e,
        ["modes: they name components of several machines (laptop: /planner; robot: /lidar): the modes are kept by \
          the daemon of one machine for now"]
    );
}

// ---------- crom mode, the command (D-105, D-121) ----------

// nominal needs /pilot, which never runs here; safe_stop needs nobody.
const SMALL: &str = "mode\tnominal\nactive\tnominal\t/pilot\nmode\tsafe_stop\n";

fn domain_in(dir: &std::path::Path) -> crom::Domain {
    std::fs::create_dir_all(dir).unwrap();
    crom::Domain::with_dir(4, dir).unwrap()
}

#[test]
fn crom_mode_says_what_it_is_asked_and_what_it_cannot_do_without_a_daemon() {
    use crom_cli::mode::{parse, run, Request};
    // What each form of the command asks.
    assert_eq!(parse(&[]).unwrap(), Request::Show { machine: None });
    assert_eq!(parse(&["--machine", "robot"]).unwrap(), Request::Show { machine: Some("robot".into()) });
    assert_eq!(parse(&["clear"]).unwrap(), Request::Clear);
    assert_eq!(
        parse(&["set", "safe_stop", "--because", "brakes", "--timeout", "3s"]).unwrap(),
        Request::Set {
            machine: None,
            mode: "safe_stop".into(),
            timeout: Some(Duration::from_secs(3)),
            because: Some("brakes".into())
        }
    );
    assert_eq!(parse(&["log", "--all"]).unwrap(), Request::Log { machine: None, all: true, follow: false });
    assert_eq!(parse(&["load"]).unwrap(), Request::Load { file: None, timeout: Duration::from_secs(10) });
    let dir = std::env::temp_dir().join(format!("crom-mode-cmd-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let domain = domain_in(&dir);
    // No modes: said, with what to do.
    let e = run(&Request::Show { machine: None }, &domain).unwrap_err();
    assert!(e.contains("no modes in this domain") && e.contains("crom mode load"), "{e}");
    assert!(crom_cli::mode::ps_line(&domain).is_none());
    // The table of the domain, nothing kept yet.
    std::fs::write(domain.modes_table(), SMALL).unwrap();
    let shown = run(&Request::Show { machine: None }, &domain).unwrap();
    assert!(
        shown.contains("  1. nominal (initial): /pilot\n") && shown.contains("  2. safe_stop (safe): \n"),
        "{shown}"
    );
    assert_eq!(crom_cli::mode::ps_line(&domain).unwrap(), "mode: none yet (no cromd keeps the modes)\n");
    // A change: the command says at once what is wrong, and why.
    let set = |mode: &str, because: Option<&str>| {
        run(
            &Request::Set { machine: None, mode: mode.into(), timeout: None, because: because.map(str::to_string) },
            &domain,
        )
    };
    let e = set("safe_stop", None).unwrap_err();
    assert!(e.contains("no cromd serves domain 4"), "{e}");
    let e = set("flying", None).unwrap_err();
    assert!(e.contains("no mode 'flying' (there are: nominal, safe_stop)"), "{e}");
    let e = set("safe_stop", Some(&"x".repeat(300))).unwrap_err();
    assert!(e.contains("--because: 300 bytes, longer than 256"), "{e}");
    // The log: nothing yet; followed, only this machine's.
    assert_eq!(
        run(&Request::Log { machine: None, all: false, follow: false }, &domain).unwrap(),
        "no changes of mode yet\n"
    );
    let e = run(&Request::Log { machine: Some("robot".into()), all: false, follow: true }, &domain).unwrap_err();
    assert!(e.contains("follows the modes of this machine"), "{e}");
    // Load: a file that is not there, or without modes, is said.
    let missing = Request::Load { file: Some(dir.join("nowhere.yaml")), timeout: Duration::from_secs(1) };
    assert!(run(&missing, &domain).is_err());
    let plain = dir.join("plain.yaml");
    std::fs::write(&plain, BASE).unwrap();
    let e = run(&Request::Load { file: Some(plain.clone()), timeout: Duration::from_secs(1) }, &domain).unwrap_err();
    assert!(e.contains("declares no modes"), "{e}");
    // Clear: no modes any more.
    assert_eq!(run(&Request::Clear, &domain).unwrap(), "no modes: the components are left as they are\n");
    assert!(!domain.modes_table().exists());
    assert!(run(&Request::Show { machine: None }, &domain).is_err());
    let _ = std::fs::remove_dir_all(&dir);
}

// Verifies SR-34.
#[test]
fn crom_mode_with_its_daemon_changes_shows_and_logs() {
    use crom_cli::mode::{run, Request};
    let Some(cromd) = support::cromd() else { return };
    let dir = std::env::temp_dir().join(format!("crom-mode-daemon-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let domain = domain_in(&dir.join("shm"));
    let file = dir.join("small.modes");
    std::fs::write(&file, SMALL).unwrap();
    let mut child = std::process::Command::new(&cromd)
        .args(["--modes", file.to_str().unwrap()])
        .env("CROM_SHM_DIR", dir.join("shm"))
        .env("ROS_DOMAIN_ID", "4")
        .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
        .env("CROM_SECURITY_DIR", dir.join("no-security"))
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .spawn()
        .unwrap();
    // It fails its first mode (nobody runs) and falls to the safe one.
    let start = Instant::now();
    while crom_cli::mode::ps_line(&domain).map_or(true, |l| !l.starts_with("mode: safe_stop (")) {
        assert!(start.elapsed() < Duration::from_secs(20), "{:?}", crom_cli::mode::ps_line(&domain));
        std::thread::sleep(Duration::from_millis(20));
    }
    let shown = run(&Request::Show { machine: None }, &domain).unwrap();
    assert!(shown.starts_with("mode: safe_stop (failed going to nominal"), "{shown}");
    assert!(shown.contains("* 2. safe_stop (safe): \n"), "the mode it is in, marked: {shown}");
    let set = |mode: &str| {
        run(
            &Request::Set {
                machine: None,
                mode: mode.into(),
                timeout: Some(Duration::from_secs(10)),
                because: Some("a test".into()),
            },
            &domain,
        )
    };
    assert_eq!(set("safe_stop").unwrap(), "safe_stop: reached\n");
    let e = set("nominal").unwrap_err();
    assert!(e.starts_with("nominal: not reached") && e.contains("/pilot"), "{e}");
    // The log: every change, its way and its cause; the last ones and all of them.
    let log = run(&Request::Log { machine: None, all: false, follow: false }, &domain).unwrap();
    let all = run(&Request::Log { machine: None, all: true, follow: false }, &domain).unwrap();
    assert_eq!(log, all, "fewer than 20: the same");
    assert!(log.contains("(none) -> nominal") && log.contains("safe_stop -> nominal"), "{log}");
    assert!(log.contains("crom mode set (") && log.contains("): a test"), "who asked, and why: {log}");
    assert!(log.contains("    /pilot is not running\n"), "what failed: {log}");
    let _ = child.kill();
    let _ = child.wait();
    let _ = std::fs::remove_dir_all(&dir);
}
