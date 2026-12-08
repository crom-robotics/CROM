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

//! `crom deploy`: the description of a system, and what a release of it holds.

use crom_cli::deploy::system::System;
use crom_cli::deploy::{self, units, Request};
use std::path::PathBuf;

const KOBUKI: &str = "\
system: kobuki_nav
domain: 7
leader: /system_node
start_timeout: 90
environment: robot
build: [easynav_system, kobuki_driver]
machines:
  kobuki:
    ssh: crom@192.168.1.10
    platform: linux-aarch64
    root: ~/crom
    clock: system
    processes:
      easynav:
        run: system_main --ros-args --params-file config/easynav.yaml
        after: [driver, lidar]
        realtime: 50
        cpus: [2, 3]
        memory: 1G
        env:
          RMW_IMPLEMENTATION: rmw_zenoh_cpp
          GREETING: \"it's here\"
      driver:
        run: kobuki_ros_node
        nice: -5
      lidar:
        run: rplidar_node --ros-args -p serial_port:=/dev/ttyUSB0
        after: driver
";

fn errors(text: &str) -> Vec<String> {
    System::parse(text).expect_err("it has mistakes")
}

fn has(errors: &[String], what: &str) -> bool {
    errors.iter().any(|e| e.contains(what))
}

#[test]
fn a_full_description() {
    let s = System::parse(KOBUKI).unwrap();
    assert_eq!((s.name.as_str(), s.domain, s.start_timeout), ("kobuki_nav", 7, 90));
    assert_eq!(s.leader.as_deref(), Some("/system_node"));
    assert_eq!(s.environment, "robot");
    assert_eq!(s.build, ["easynav_system", "kobuki_driver"]);
    let m = s.machine(None).unwrap();
    assert_eq!(
        (m.ssh.as_str(), m.platform.as_str(), m.root.as_str(), m.clock.as_str()),
        ("crom@192.168.1.10", "linux-aarch64", "~/crom", "system")
    );
    // Each process after those it waits for, the order of the file otherwise.
    let order: Vec<&str> = m.processes.iter().map(|p| p.name.as_str()).collect();
    assert_eq!(order, ["driver", "lidar", "easynav"]);
    let easynav = &m.processes[2];
    assert_eq!((easynav.realtime, easynav.nice, easynav.memory.as_deref()), (Some(50), None, Some("1G")));
    assert_eq!(easynav.cpus, [2, 3]);
    assert_eq!(
        easynav.env,
        [
            ("RMW_IMPLEMENTATION".to_string(), "rmw_zenoh_cpp".to_string()),
            ("GREETING".to_string(), "it's here".to_string()),
        ]
    );
    assert_eq!(m.processes[0].nice, Some(-5));
    assert_eq!(m.processes[1].after, ["driver"], "one value is a list of one");
    assert_eq!(m.processes[1].run, "rplidar_node --ros-args -p serial_port:=/dev/ttyUSB0");
}

#[test]
fn what_is_not_written_takes_its_default() {
    let s = System::parse(
        "system: tiny\nmachines:\n  pi:\n    ssh: pi\n    processes:\n      talker:\n        run: talker\n",
    )
    .unwrap();
    assert_eq!((s.domain, s.leader.clone(), s.start_timeout, s.environment.as_str()), (0, None, 60, "default"));
    assert!(s.build.is_empty());
    let m = &s.machines[0];
    assert_eq!((m.platform.as_str(), m.root.as_str(), m.clock.as_str()), ("linux-64", "~/crom", "system"));
    let p = &m.processes[0];
    assert!(p.after.is_empty() && p.cpus.is_empty() && p.env.is_empty());
    assert_eq!((p.realtime, p.nice, p.memory.clone()), (None, None, None));
}

#[test]
fn every_mistake_at_once_each_with_where_it_is() {
    let e = errors(
        "\
system: my robot
domain: 300
start_timeout: 0
colour: blue
machines:
  kobuki:
    ssh: -oProxyCommand=evil
    platform: windows
    root: relative/path
    clock: martian
    processes:
      cromd:
        run: something
      easynav:
        run: x
        realtime: 120
        nice: 30
        cpus: [1, one, 1]
        memory: lots
        after: [ghost]
        speed: 3
        env:
          9LIVES: x
",
    );
    for what in [
        "system: 'my robot'",
        "domain: '300' is not a number from 0 to 232",
        "start_timeout: '0'",
        "unknown key 'colour'",
        "machines.kobuki.ssh",
        "machines.kobuki.platform: 'windows'",
        "machines.kobuki.root: 'relative/path'",
        "machines.kobuki.clock: 'martian'",
        "'cromd' is the daemon",
        "realtime: '120'",
        "nice: '30'",
        "cpus: 'one'",
        "cpus: '1' is not a CPU number, or is there twice",
        "memory: 'lots'",
        "waits for 'ghost'",
        "unknown key 'speed'",
        "env: '9LIVES' is not a variable name",
    ] {
        assert!(has(&e, what), "'{what}' not in {e:#?}");
    }
}

#[test]
fn what_is_missing_is_said() {
    assert!(has(&errors("domain: 1\n"), "'system' is missing"));
    assert!(has(&errors("system: a\n"), "'machines' is missing"));
    assert!(has(&errors("system: a\nmachines:\n"), "expected one machine or more"));
    let no_ssh = errors("system: a\nmachines:\n  m:\n    processes:\n      p:\n        run: x\n");
    assert!(has(&no_ssh, "machines.m: 'ssh' is missing"), "{no_ssh:?}");
    assert!(has(&errors("system: a\nmachines:\n  m:\n    ssh: h\n"), "'processes' is missing"));
    assert!(has(
        &errors("system: a\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        nice: 1\n"),
        "'run' is missing"
    ));
    assert!(has(
        &errors("system: a\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run:\n"),
        "run: empty"
    ));
}

#[test]
fn processes_that_wait_in_a_circle_or_for_themselves() {
    let circle = errors(
        "system: a\nmachines:\n  m:\n    ssh: h\n    processes:\n      a:\n        run: x\n        after: c\n      b:\n        run: x\n        after: a\n      c:\n        run: x\n        after: b\n      d:\n        run: x\n",
    );
    assert!(has(&circle, "a, b, c wait for each other in a circle"), "{circle:?}");
    let itself =
        errors("system: a\nmachines:\n  m:\n    ssh: h\n    processes:\n      a:\n        run: x\n        after: a\n");
    assert!(has(&itself, "cannot wait for itself"), "{itself:?}");
}

#[test]
fn realtime_or_nice_not_both() {
    let e = errors("system: a\nmachines:\n  m:\n    ssh: h\n    processes:\n      a:\n        run: x\n        realtime: 10\n        nice: -1\n");
    assert!(has(&e, "realtime or nice, not both"), "{e:?}");
}

#[test]
fn not_yaml_at_all_says_the_line() {
    let e = errors("system: a\n  machines: [\n");
    assert!(e[0].starts_with("line "), "{e:?}");
    let tabs = errors("system: a\nmachines:\n\tm: x\n");
    assert!(has(&tabs, "tab"), "{tabs:?}");
}

#[test]
fn which_machine() {
    let two = "system: a\nmachines:\n  front:\n    ssh: f\n    processes:\n      p:\n        run: x\n  back:\n    ssh: b\n    processes:\n      p:\n        run: x\n";
    let s = System::parse(two).unwrap();
    assert!(s.machine(None).unwrap_err().contains("front, back"));
    assert_eq!(s.machine(Some("back")).unwrap().ssh, "b");
    assert!(s.machine(Some("side")).unwrap_err().contains("no machine 'side'"));
}

#[test]
fn the_scripts_run_in_the_environment_of_their_release() {
    let s = System::parse(KOBUKI).unwrap();
    let m = s.machine(None).unwrap();
    let easynav = units::script(&s, &m.processes[2]);
    let at = |what: &str| easynav.find(what).unwrap_or_else(|| panic!("no '{what}' in\n{easynav}"));
    // The release is found from the script itself: any release, wherever `current` points.
    assert!(at("release=\"$(cd \"$(dirname \"$0\")/..\" && pwd -P)\"") < at("source \"$release/env/activate.sh\""));
    assert!(at("activate.sh") < at("install/setup.bash"));
    assert!(easynav.contains("export ROS_DOMAIN_ID=7\n"));
    assert!(easynav.contains("export RMW_IMPLEMENTATION='rmw_zenoh_cpp'\n"));
    assert!(easynav.contains("export GREETING='it'\\''s here'\n"), "a quote in a value: {easynav}");
    assert!(at("cd \"$release/src\"") < at("exec system_main --ros-args --params-file config/easynav.yaml"));
    assert!(easynav.ends_with("exec system_main --ros-args --params-file config/easynav.yaml\n"));
    let cromd = units::cromd_script(&s, m);
    assert!(cromd.ends_with("exec cromd --clock system\n"), "{cromd}");
}

#[test]
fn the_units_say_order_priority_cpus_and_memory() {
    let s = System::parse(KOBUKI).unwrap();
    let m = s.machine(None).unwrap();
    let unit = units::process_unit(&s, m, &m.processes[2]);
    for line in [
        "ExecStart=%h/crom/current/bin/easynav",
        "PartOf=crom-kobuki_nav.target",
        "Requires=crom-kobuki_nav-cromd.service",
        "After=crom-kobuki_nav-cromd.service crom-kobuki_nav-driver.service crom-kobuki_nav-lidar.service",
        "CPUSchedulingPolicy=fifo",
        "CPUSchedulingPriority=50",
        "CPUAffinity=2 3",
        "MemoryMax=1G",
        "Restart=on-failure",
        "KillSignal=SIGINT",
    ] {
        assert!(unit.lines().any(|l| l == line), "no '{line}' in\n{unit}");
    }
    assert!(!unit.contains("Nice="));
    let driver = units::process_unit(&s, m, &m.processes[0]);
    assert!(driver.lines().any(|l| l == "Nice=-5") && !driver.contains("CPUScheduling"), "{driver}");
    assert!(driver.lines().any(|l| l == "After=crom-kobuki_nav-cromd.service"));
    let target = units::target_unit(&s, m);
    assert!(target.contains("Wants=crom-kobuki_nav-cromd.service crom-kobuki_nav-driver.service crom-kobuki_nav-lidar.service crom-kobuki_nav-easynav.service"), "{target}");
    assert!(target.contains("WantedBy=default.target"));
    // An absolute root is written as it is.
    let mut abs = s.clone();
    abs.machines[0].root = "/opt/crom".into();
    assert!(units::cromd_unit(&abs, &abs.machines[0]).contains("ExecStart=/opt/crom/current/bin/cromd"));
}

#[test]
fn check_and_dry_run_from_the_command_line() {
    let dir = std::env::temp_dir().join(format!("crom-deploy-test-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("crom.system.yaml");
    std::fs::write(&file, KOBUKI).unwrap();
    let f = file.to_str().unwrap();

    assert_eq!(deploy::parse(&["check", "--file", f]).unwrap(), Request::Check { file: file.clone() });
    assert_eq!(
        deploy::parse(&["--target", "kobuki", "--dry-run", "--file", f]).unwrap(),
        Request::Deploy { file: file.clone(), target: Some("kobuki".into()), dry_run: true }
    );
    assert_eq!(
        deploy::parse(&[]).unwrap(),
        Request::Deploy { file: PathBuf::from("crom.system.yaml"), target: None, dry_run: false }
    );
    assert!(deploy::parse(&["check", "--dry-run"]).is_err());
    assert!(deploy::parse(&["--target"]).is_err());
    assert!(deploy::parse(&["--bogus"]).is_err());

    let said = deploy::run(&Request::Check { file: file.clone() }).unwrap();
    assert!(said.contains("system kobuki_nav (domain 7), good when /system_node is Active within 90 s"), "{said}");
    assert!(
        said.contains("easynav: system_main") && said.contains("after driver, lidar; realtime 50; cpus 2,3; memory 1G"),
        "{said}"
    );

    let said = deploy::run(&Request::Deploy { file: file.clone(), target: None, dry_run: true }).unwrap();
    let release = dir.join("build/crom_deploy/kobuki");
    for path in [
        "bin/cromd",
        "bin/driver",
        "bin/lidar",
        "bin/easynav",
        "units/crom-kobuki_nav.target",
        "units/crom-kobuki_nav-cromd.service",
        "units/crom-kobuki_nav-easynav.service",
    ] {
        assert!(release.join(path).is_file(), "{path} not written; said:\n{said}");
        assert!(said.contains(path), "{path} not said:\n{said}");
    }
    use std::os::unix::fs::PermissionsExt;
    let mode = std::fs::metadata(release.join("bin/easynav")).unwrap().permissions().mode();
    assert_eq!(mode & 0o111, 0o111, "scripts are executable");
    // The script is valid shell.
    let ok = std::process::Command::new("bash").arg("-n").arg(release.join("bin/easynav")).status().unwrap();
    assert!(ok.success());

    // A file with mistakes says them all; no file says how to start one.
    std::fs::write(&file, "system: a b\ndomain: x\n").unwrap();
    let e = deploy::run(&Request::Check { file: file.clone() }).unwrap_err();
    assert!(e.contains("3 problem(s)") && e.contains("  ! "), "{e}");
    let e = deploy::run(&Request::Check { file: dir.join("nothing.yaml") }).unwrap_err();
    assert!(e.contains("crom deploy init"), "{e}");
    let _ = std::fs::remove_dir_all(&dir);
}
