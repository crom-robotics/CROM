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

#[path = "support/executable.rs"]
mod executable;
use crom_cli::deploy::doctor::{self, Level};
use crom_cli::deploy::release;
use crom_cli::deploy::remote::{self, Target};
use crom_cli::deploy::start::{self, Came};
use crom_cli::deploy::system::System;
use crom_cli::deploy::{self, units, Request};
use std::path::PathBuf;
use std::time::Duration;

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
    assert_eq!((easynav.realtime, easynav.nice, easynav.memory), (Some(50), None, Some(1 << 30)));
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
    assert_eq!((p.realtime, p.nice, p.memory), (None, None, None));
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
    assert!(
        cromd.contains("if [ -x \"$prefix/lib/crom/cromd\" ]; then exec \"$prefix/lib/crom/cromd\" --clock system; fi"),
        "{cromd}"
    );
    assert!(cromd.ends_with("exit 1\n"), "not found is a failure: {cromd}");
    let mut reference = s.clone();
    reference.machines[0].time_reference = true;
    assert!(units::cromd_script(&reference, &reference.machines[0]).contains("--clock system --time-reference; fi"));
    let parsed =
        System::parse(&KOBUKI.replace("    clock: system\n", "    clock: system\n    time_reference: true\n")).unwrap();
    assert!(parsed.machines[0].time_reference);
    let bad = errors(&KOBUKI.replace("    clock: system\n", "    clock: system\n    time_reference: maybe\n"));
    assert!(has(&bad, "time_reference: 'maybe' is not true or false"), "{bad:?}");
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

    assert_eq!(
        deploy::parse(&["check", "--file", f]).unwrap(),
        Request::Check { file: file.clone(), check: true, json: false }
    );
    assert_eq!(
        deploy::parse(&["check", "--no-check", "--file", f]).unwrap(),
        Request::Check { file: file.clone(), check: false, json: false }
    );
    assert_eq!(
        deploy::parse(&["--target", "kobuki", "--dry-run", "--file", f]).unwrap(),
        Request::Deploy { file: file.clone(), target: Some("kobuki".into()), dry_run: true, check: true, json: false }
    );
    assert_eq!(
        deploy::parse(&[]).unwrap(),
        Request::Deploy {
            file: PathBuf::from("crom.system.yaml"),
            target: None,
            dry_run: false,
            check: true,
            json: false
        }
    );
    assert_eq!(
        deploy::parse(&["--no-check"]).unwrap(),
        Request::Deploy {
            file: PathBuf::from("crom.system.yaml"),
            target: None,
            dry_run: false,
            check: false,
            json: false
        }
    );
    // The system now, at boot, and gone.
    for verb in ["stop", "start", "enable", "disable"] {
        assert_eq!(
            deploy::parse(&[verb, "--target", "kobuki"]).unwrap(),
            Request::Control {
                file: PathBuf::from("crom.system.yaml"),
                target: Some("kobuki".into()),
                verb: verb.to_string()
            }
        );
        assert!(deploy::parse(&[verb, "--yes"]).is_err(), "{verb} --yes");
    }
    assert_eq!(
        deploy::parse(&["remove", "--yes"]).unwrap(),
        Request::Remove { file: PathBuf::from("crom.system.yaml"), target: None, yes: true }
    );
    assert_eq!(
        deploy::parse(&["remove"]).unwrap(),
        Request::Remove { file: PathBuf::from("crom.system.yaml"), target: None, yes: false }
    );
    assert!(deploy::parse(&["remove", "--dry-run"]).is_err());
    // Without a terminal to ask on, remove does not remove without --yes.
    let refused = run_to_string(&Request::Remove { file: file.clone(), target: None, yes: false }).unwrap_err();
    assert!(refused.contains("nothing removed (--yes"), "{refused}");
    assert!(deploy::parse(&["status", "--no-check"]).is_err());
    assert!(deploy::parse(&["check", "--dry-run"]).is_err());
    assert!(deploy::parse(&["--target"]).is_err());
    assert!(deploy::parse(&["--bogus"]).is_err());

    let said = run_to_string(&Request::Check { file: file.clone(), check: true, json: false }).unwrap();
    assert!(said.contains("system kobuki_nav (domain 7), good when /system_node is Active within 90 s"), "{said}");
    // crom check ran its processes: none is a program here, and that is said, not hidden.
    assert!(said.contains("crom check: 0 components in 3 processes (not described: "), "{said}");
    assert!(said.contains("~ process driver: ended with code 127 before saying what it declares"), "{said}");
    assert!(said.contains("fine: 0 errors, 3 warnings"), "{said}");
    let quiet = run_to_string(&Request::Check { file: file.clone(), check: false, json: false }).unwrap();
    assert!(!quiet.contains("crom check"), "{quiet}");
    assert!(
        said.contains("easynav: system_main") && said.contains("after driver, lidar; realtime 50; cpus 2,3; memory 1G"),
        "{said}"
    );

    let said =
        run_to_string(&Request::Deploy { file: file.clone(), target: None, dry_run: true, check: true, json: false })
            .unwrap();
    assert!(said.contains("crom check: 0 components in 3 processes"), "{said}");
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
    let e = run_to_string(&Request::Check { file: file.clone(), check: true, json: false }).unwrap_err();
    assert!(e.contains("3 problem(s)") && e.contains("  ! "), "{e}");
    let e = run_to_string(&Request::Check { file: dir.join("nothing.yaml"), check: true, json: false }).unwrap_err();
    assert!(e.contains("crom deploy init"), "{e}");
    let _ = std::fs::remove_dir_all(&dir);
}

fn run_to_string(request: &Request) -> Result<String, String> {
    let mut out = Vec::new();
    deploy::run(request, &mut out).map(|()| String::from_utf8(out).unwrap())
}

#[test]
fn where_a_machine_is() {
    let t = |s: &str| Target::parse(s).map(|t| (t.destination, t.port));
    assert_eq!(t("crom@192.168.1.10"), Ok(("crom@192.168.1.10".into(), None)));
    assert_eq!(t("crom@localhost:2222"), Ok(("crom@localhost".into(), Some(2222))));
    assert_eq!(t("robot"), Ok(("robot".into(), None)));
    assert_eq!(t("robot:22"), Ok(("robot".into(), Some(22))));
    assert_eq!(t("crom@[fe80::1]:2200"), Ok(("crom@fe80::1".into(), Some(2200))));
    assert_eq!(t("crom@fe80::1"), Ok(("crom@fe80::1".into(), None)), "IPv6 without a port");
    for bad in
        ["", "-oProxyCommand=x", "a b", "@host", "crom@", "crom@host:0", "crom@host:99999", "crom@host:x", "crom@[::1"]
    {
        assert!(Target::parse(bad).is_err(), "'{bad}' accepted");
    }
    let opts = Target::parse("crom@h:2222").unwrap().ssh_options();
    let joined = opts.join(" ");
    for o in ["BatchMode=yes", "ConnectTimeout=10", "StrictHostKeyChecking=accept-new", "-p 2222"] {
        assert!(joined.contains(o), "{o} not in {joined}");
    }
    assert!(Target::parse("crom@h").unwrap().rsync_shell().starts_with("ssh -o BatchMode=yes"));
}

#[test]
fn a_command_gets_its_input_and_never_waits_forever() {
    let mut cat = std::process::Command::new("bash");
    cat.arg("-c").arg("tr a-z A-Z; echo err >&2; exit 3");
    let out = remote::run(cat, "hello\n", Duration::from_secs(10)).unwrap();
    assert_eq!(
        (out.code, out.stdout.as_str(), out.stderr.as_str(), out.timed_out),
        (Some(3), "HELLO\n", "err\n", false)
    );
    let mut slow = std::process::Command::new("sleep");
    slow.arg("30");
    let started = std::time::Instant::now();
    let out = remote::run(slow, "", Duration::from_millis(300)).unwrap();
    assert!(out.timed_out && out.code.is_none() && !out.ok());
    assert!(started.elapsed() < Duration::from_secs(5), "killed in time: {:?}", started.elapsed());
    // Much output does not block it.
    let mut big = std::process::Command::new("bash");
    big.arg("-c").arg("head -c 2000000 /dev/zero | tr '\\0' x");
    let out = remote::run(big, "", Duration::from_secs(20)).unwrap();
    assert_eq!(out.stdout.len(), 2_000_000);
    assert!(remote::run(std::process::Command::new("/nonexistent/program"), "", Duration::from_secs(1)).is_err());
}

#[test]
fn a_command_is_followed_while_it_runs() {
    let mut talks = std::process::Command::new("bash");
    talks.arg("-c").arg("echo one; printf 'half '; sleep 1.2; echo line; echo oops >&2; sleep 1.2; printf last");
    let mut heard: Vec<(String, bool)> = Vec::new();
    let out = remote::run_followed(talks, "", Duration::from_secs(20), &mut |h| heard.push((h.lines.into(), h.any)));
    let out = out.unwrap();
    // Told whole lines, once each, and also that nothing came.
    let lines: String = heard.iter().map(|(l, _)| l.as_str()).collect();
    assert_eq!(lines, "one\nhalf line\n", "{heard:?}");
    assert_eq!(heard[0], ("one\n".to_string(), true));
    assert!(heard.iter().any(|(l, any)| l.is_empty() && !any), "it still runs, quiet: {heard:?}");
    // And everything at the end.
    assert_eq!((out.stdout.as_str(), out.stderr.as_str()), ("one\nhalf line\nlast", "oops\n"));
}

#[test]
fn how_far_a_long_step_of_the_machine_is_is_read_from_what_it_leaves() {
    let root = std::env::temp_dir().join(format!("crom-deploy-far-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    let on = |script: &str| {
        let mut bash = std::process::Command::new("bash");
        bash.arg("-s");
        remote::run(bash, &format!("root={}\n{script}\n", root.display()), Duration::from_secs(10)).unwrap().stdout
    };
    // Nothing yet: no package, and nothing that reads as a build.
    assert_eq!(on(&crom_cli::deploy::environment::installed_script("e1")).trim(), "0");
    assert_eq!(on(&release::built_script(3)).trim(), "");
    let meta = root.join("envs/e1/.pixi/envs/default/conda-meta");
    std::fs::create_dir_all(&meta).unwrap();
    for f in ["a-1-0.json", "b-2-0.json", "history"] {
        std::fs::write(meta.join(f), "").unwrap();
    }
    assert_eq!(on(&crom_cli::deploy::environment::installed_script("e1")).trim(), "2");
    std::fs::create_dir_all(root.join("releases/3")).unwrap();
    let log = "Starting >>> crom\nFinished <<< crom [1min 2s]\nStarting >>> crom_cpp\n[Processing: crom_cpp]\n";
    std::fs::write(root.join("releases/3/build.log"), log).unwrap();
    assert_eq!(on(&release::built_script(3)), "1\ncrom_cpp\n");
    let _ = std::fs::remove_dir_all(&root);
    // What the wait says on the way.
    let up = |line: &str, leader| start::parse_up(line, leader, 3);
    assert_eq!(up("up=2 state=- steady=0", Some("/s")), Some((2, String::new())));
    assert_eq!(up("up=3 state=- steady=0", Some("/s")), Some((3, "waiting for /s (not running cycles)".into())));
    assert_eq!(up("up=3 state=inactive steady=0", Some("/s")), Some((3, "waiting for /s (inactive)".into())));
    assert_eq!(up("up=3 state=active steady=2", Some("/s")), Some((3, "steady for 2 of 5 s".into())));
    assert_eq!(up("up=3 state=- steady=0", None), Some((3, String::new())));
    for bad in ["good=yes", "up=", "up=x state=- steady=0", "up=1 state=-", "up=1 state=- steady=x", ""] {
        assert_eq!(up(bad, None), None, "{bad}");
    }
    // And how it ended is read past it.
    assert_eq!(start::parse_wait("up=1 state=- steady=0\nup=3 state=active steady=4\ngood=yes\n"), start::Came::Up);
}

#[test]
fn the_probe_answers_on_this_machine() {
    // The probe, run by bash here as ssh would run it there: every answer is there.
    let s = System::parse(KOBUKI).unwrap();
    let mut m = s.machines[0].clone();
    let dir = std::env::temp_dir().join(format!("crom-doctor-root-{}", std::process::id()));
    m.root = dir.to_str().unwrap().to_string();
    let mut bash = std::process::Command::new("bash");
    bash.arg("-s");
    let out = remote::run(bash, &doctor::probe(&m), Duration::from_secs(20)).unwrap();
    for key in [
        "user=",
        "uid=",
        "machine=",
        "kernel=",
        "ptrace_scope=",
        "systemd=",
        "linger=",
        "free_kb=",
        "writable=yes",
        "ntp=",
        "shm_kb=",
        "cpus=",
        "has_bash=yes",
        "done=yes",
    ] {
        assert!(out.stdout.lines().any(|l| l.starts_with(key)), "no {key} in\n{}\n{}", out.stdout, out.stderr);
    }
    let _ = std::fs::remove_dir_all(&dir);
    // A root under the home is written for the shell there.
    assert_eq!(doctor::shell_root(&s.machines[0]), "\"$HOME\"/'crom'");
}

const GOOD: &str = "user=crom\nuid=1001\nmachine=aarch64\nkernel=6.8.0-1012-raspi\nptrace_scope=1\nsystemd=running\nlinger=yes\nfree_kb=90000000\nwritable=yes\nntp=yes\nshm_kb=2000000\nrtprio=99\nnice=40\ncpus=4\ncontrollers=cpuset cpu io memory pids\nhas_rsync=yes\nhas_tar=yes\nhas_bash=yes\nhas_openssl=yes\nhas_sha256sum=yes\ndone=yes\n";

fn checks(answers: &str) -> Vec<doctor::Check> {
    let s = System::parse(KOBUKI).unwrap();
    doctor::evaluate(&s, &s.machines[0], answers)
}

fn with(key: &str, value: &str) -> String {
    GOOD.lines()
        .map(|l| if l.starts_with(&format!("{key}=")) { format!("{key}={value}") } else { l.to_string() })
        .collect::<Vec<_>>()
        .join("\n")
}

fn level_of(checks: &[doctor::Check], what: &str) -> Level {
    checks
        .iter()
        .find(|c| c.text.contains(what))
        .unwrap_or_else(|| panic!("nothing about '{what}' in {checks:#?}"))
        .level
}

#[test]
fn a_machine_ready_for_the_system() {
    let c = checks(GOOD);
    assert!(c.iter().all(|c| c.level == Level::Ok), "{c:#?}");
    let s = System::parse(KOBUKI).unwrap();
    let (text, ready) = doctor::report(&s.machines[0], &c);
    assert!(ready && text.ends_with("ready\n"), "{text}");
    assert!(text.contains("linux-aarch64, as described") && text.contains("realtime priorities up to 99"), "{text}");
}

#[test]
fn the_doctor_says_whether_the_memory_of_the_components_is_sealed() {
    // D-113: Linux 5.1 seals; before it, a warning (a failure for a closed system).
    assert_eq!(level_of(&checks(GOOD), "it seals the memory of its components"), Level::Ok);
    assert_eq!(level_of(&checks(&with("kernel", "5.1.0")), "it seals the memory"), Level::Ok);
    assert_eq!(level_of(&checks(&with("kernel", "5.0.21")), "it cannot seal memory"), Level::Warn);
    assert_eq!(level_of(&checks(&with("kernel", "4.19.0-rt")), "it cannot seal memory"), Level::Warn);
    assert_eq!(level_of(&checks(&with("kernel", "")), "does not say its version"), Level::Warn);
    let mut closed = System::parse(KOBUKI).unwrap();
    closed.closed = true;
    let c = doctor::evaluate(&closed, &closed.machines[0], &with("kernel", "4.19.0"));
    assert_eq!(level_of(&c, "a closed system needs it"), Level::Fail);
    // What checks the releases (D-114): a warning, a failure with rigor.
    assert_eq!(level_of(&checks(&with("has_openssl", "no")), "openssl is not installed"), Level::Warn);
    let c = doctor::evaluate(&closed, &closed.machines[0], &with("has_sha256sum", "no"));
    assert_eq!(level_of(&c, "sha256sum is not installed"), Level::Fail);
    // Who may debug a process, and so write its memory.
    assert_eq!(level_of(&checks(GOOD), "ptrace_scope 1"), Level::Ok);
    assert_eq!(level_of(&checks(&with("ptrace_scope", "0")), "ptrace_scope is 0"), Level::Warn);
    assert_eq!(level_of(&checks(&with("ptrace_scope", "")), "no Yama"), Level::Warn);
}

#[test]
fn the_daemon_is_scheduled_as_the_file_says_and_the_doctor_checks_it_too() {
    let text = format!(
        "{}    cromd:\n      realtime: 40\n      cpus: [0, 5]\n      memory: 256M\n",
        "system: a\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n"
    );
    let s = System::parse(&text).unwrap();
    let c = &s.machines[0].cromd;
    assert_eq!((c.realtime, c.nice, c.cpus.clone(), c.memory), (Some(40), None, vec![0, 5], Some(256 << 20)));
    let unit = units::cromd_unit(&s, &s.machines[0]);
    for line in [
        "CPUSchedulingPolicy=fifo",
        "CPUSchedulingPriority=40",
        "LimitRTPRIO=40",
        "CPUAffinity=0 5",
        "MemoryMax=256M",
        // It says when it is up, and systemd starts it again if it stops answering (Aud-9).
        "Type=notify",
        "NotifyAccess=main",
        "WatchdogSec=15",
    ] {
        assert!(unit.lines().any(|l| l == line), "no '{line}' in\n{unit}");
    }
    assert!(deploy::summary(&s).contains("  cromd: realtime 40; cpus 0,5; memory 256M\n"), "{}", deploy::summary(&s));
    // The doctor counts it: its priority, its CPUs.
    let c = doctor::evaluate(&s, &s.machines[0], &with("rtprio", "30"));
    assert_eq!(level_of(&c, "cromd asks for realtime 40"), Level::Fail);
    let c = doctor::evaluate(&s, &s.machines[0], &with("cpus", "4"));
    assert_eq!(level_of(&c, "cromd is given CPU 5"), Level::Fail);
    let nice = text.replace("realtime: 40", "nice: -10");
    let s = System::parse(&nice).unwrap();
    assert!(units::cromd_unit(&s, &s.machines[0]).lines().any(|l| l == "Nice=-10"));
    assert_eq!(
        level_of(&doctor::evaluate(&s, &s.machines[0], &with("nice", "0")), "cromd asks for nice -10"),
        Level::Fail
    );
    // As by default: nothing of it in its unit or in the summary.
    let plain =
        System::parse("system: a\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n").unwrap();
    let unit = units::cromd_unit(&plain, &plain.machines[0]);
    assert!(!unit.contains("CPUScheduling") && !unit.contains("Nice=") && !unit.contains("CPUAffinity"), "{unit}");
    assert!(!deploy::summary(&plain).contains("cromd:"));
    // Its mistakes, each with where it is.
    let bad = text
        .replace("realtime: 40", "realtime: 100\n      nice: -3\n      colour: red")
        .replace("cpus: [0, 5]", "cpus: [0, 0]");
    let e = System::parse(&bad).unwrap_err().join("\n");
    for part in [
        "machines.m.cromd.realtime: '100' is not a number from 1 to 99",
        "machines.m.cromd: unknown key 'colour'",
        "machines.m.cromd.cpus: '0' is not a CPU number, or is there twice",
    ] {
        assert!(e.contains(part), "{part:?} not in:\n{e}");
    }
    let both = text.replace("realtime: 40", "realtime: 40\n      nice: -3");
    assert!(System::parse(&both).unwrap_err().join("\n").contains("machines.m.cromd: realtime or nice, not both"));
}

#[test]
fn what_the_doctor_finds_and_what_it_says_to_do() {
    let fail = |key: &str, value: &str, what: &str| {
        let c = checks(&with(key, value));
        assert_eq!(level_of(&c, what), Level::Fail, "{key}={value}: {c:#?}");
    };
    let warn = |key: &str, value: &str, what: &str| {
        let c = checks(&with(key, value));
        assert_eq!(level_of(&c, what), Level::Warn, "{key}={value}: {c:#?}");
    };
    fail("machine", "x86_64", "write `platform: linux-64`");
    fail("machine", "riscv64", "only linux-64, linux-aarch64 are supported");
    fail("systemd", "offline", "state: offline");
    fail("systemd", "", "state: none");
    warn("systemd", "degraded", "systemctl --user --failed");
    fail("linger", "no", "sudo loginctl enable-linger crom");
    fail("writable", "no", "cannot be created or written");
    fail("free_kb", "500000", "needs more than 1 GiB");
    warn("free_kb", "3000000", "a few releases fit");
    warn("ntp", "no", "install chrony");
    warn("shm_kb", "65536", "a navigation stack");
    warn("shm_kb", "524288", "a navigation stack");
    fail("shm_kb", "", "there is no /dev/shm");
    fail("rtprio", "0", "add `crom - rtprio 99`");
    fail("rtprio", "49", "sudo systemctl restart user@1001");
    fail("cpus", "2", "easynav is given CPU 3, and the machine has 2 (0 to 1)");
    // The driver asks for nice -5: a limit of 0 allows none below 20, of 25 down to -5.
    fail("nice", "0", "driver asks for nice -5, crom may go down to 20: add `crom - nice -20`");
    fail("nice", "24", "may go down to -4");
    assert_eq!(level_of(&checks(&with("nice", "25")), "niceness down to -5"), Level::Ok);
    warn("nice", "", "the niceness limit of the services is unknown");
    warn("controllers", "cpu pids", "memory limits would be ignored");
    fail("has_rsync", "no", "sudo apt install rsync");
    // A probe cut short says so, and nothing else.
    let cut = checks("user=crom\nmachine=aarch64\n");
    assert_eq!(cut.len(), 1);
    assert!(cut[0].text.contains("did not finish"), "{cut:?}");
    // Without realtime, CPUs or memory asked for, their limits are not checked.
    let plain =
        System::parse("system: a\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n").unwrap();
    let c = doctor::evaluate(
        &plain,
        &plain.machines[0],
        &with("rtprio", "0").replace("controllers=cpuset cpu io memory pids", "controllers="),
    );
    assert!(
        c.iter().all(|c| !c.text.contains("realtime") && !c.text.contains("memory limits") && !c.text.contains("nice")),
        "{c:#?}"
    );
    let (text, ready) = doctor::report(&plain.machines[0], &checks(&with("ntp", "no")));
    assert!(ready && text.ends_with("ready, with 1 warning(s)\n"), "{text}");
    let (text, ready) = doctor::report(&plain.machines[0], &checks(&with("linger", "no")));
    assert!(!ready && text.contains("FAIL") && text.ends_with("not ready: 1 problem(s) to fix first\n"), "{text}");
}

#[test]
fn doctor_from_the_command_line() {
    assert_eq!(
        deploy::parse(&["doctor", "--target", "kobuki"]).unwrap(),
        Request::Doctor { file: PathBuf::from("crom.system.yaml"), target: Some("kobuki".into()), json: false }
    );
    assert!(deploy::parse(&["doctor", "--dry-run"]).is_err());
    assert_eq!(
        crom_cli::parse(&["doctor".to_string()]).unwrap(),
        crom_cli::Command::Deploy(Request::Doctor {
            file: PathBuf::from("crom.system.yaml"),
            target: None,
            json: false
        })
    );
    // A machine nobody answers at: one failed check that says how to let us in.
    let dir = std::env::temp_dir().join(format!("crom-doctor-test-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("crom.system.yaml");
    std::fs::write(
        &file,
        "system: a\nmachines:\n  m:\n    ssh: nobody@127.0.0.1:9\n    processes:\n      p:\n        run: x\n",
    )
    .unwrap();
    let mut out = Vec::new();
    let e = deploy::run(&Request::Doctor { file, target: None, json: false }, &mut out).unwrap_err();
    let said = String::from_utf8(out).unwrap();
    assert!(e.contains("m is not ready for a"), "{e}");
    let has_ssh = std::process::Command::new("ssh").arg("-V").output().is_ok();
    if has_ssh {
        assert!(said.contains("FAIL cannot reach nobody@127.0.0.1:9 by ssh"), "{said}");
        assert!(said.contains("ssh-copy-id -p 9 nobody@127.0.0.1"), "{said}");
    } else {
        assert!(said.contains("install openssh-client here"), "{said}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn an_environment_is_named_by_its_lock_file() {
    let a = release::environment_id(b"lock one", "robot", "linux-64");
    assert_eq!(a, release::environment_id(b"lock one", "robot", "linux-64"), "the same lock, the same name");
    assert!(a.starts_with("robot-linux-64-") && a.len() == "robot-linux-64-".len() + 16, "{a}");
    for other in [
        release::environment_id(b"lock two", "robot", "linux-64"),
        release::environment_id(b"lock one", "default", "linux-64"),
        release::environment_id(b"lock one", "robot", "linux-aarch64"),
        // Where the lock ends and the name starts counts.
        release::environment_id(b"lock oner", "obot", "linux-64"),
    ] {
        assert_ne!(a, other);
    }
}

#[test]
fn where_rsync_writes() {
    let s = System::parse(KOBUKI).unwrap();
    assert_eq!(release::rsync_root(&s.machines[0]), "crom", "relative to the home");
    let mut abs = s.machines[0].clone();
    abs.root = "/opt/crom".into();
    assert_eq!(release::rsync_root(&abs), "/opt/crom");
    let t = |ssh: &str| release::rsync_destination(&Target::parse(ssh).unwrap(), "crom/work/src/");
    assert_eq!(t("crom@robot"), "crom@robot:crom/work/src/");
    assert_eq!(t("crom@robot:2222"), "crom@robot:crom/work/src/", "the port goes to ssh, not here");
    assert_eq!(t("crom@[fe80::1]:22"), "crom@[fe80::1]:crom/work/src/");
    assert_eq!(t("robot"), "robot:crom/work/src/");
    let options = release::source_options().join(" ");
    for excluded in ["/build/", "/install/", "/log/", ".pixi/", ".git/", "target/"] {
        assert!(options.contains(&format!("--exclude={excluded}")), "{excluded} sent: {options}");
    }
    assert!(options.contains("--delete") && options.contains("--copy-unsafe-links"));
    assert!(options.contains("--filter=:- .cromignore"), "{options}");
}

#[test]
fn what_the_machine_says_before_a_release() {
    let b = release::parse_before("release=4\ncurrent=3\nenv=yes\n").unwrap();
    assert_eq!((b.release, b.current, b.has_environment), (4, Some(3), true));
    let first = release::parse_before("release=1\ncurrent=\nenv=no\n").unwrap();
    assert_eq!((first.release, first.current, first.has_environment), (1, None, false));
    assert!(release::parse_before("busy=yes\n").unwrap_err().contains("another deploy"));
    assert!(release::parse_before("garbage").is_err());
}

#[test]
fn the_scripts_for_the_machine_are_valid_shell() {
    let s = System::parse(KOBUKI).unwrap();
    let m = &s.machines[0];
    let id = release::environment_id(b"x", "robot", "linux-aarch64");
    for (name, script) in [
        ("probe", doctor::probe(m)),
        ("prepare", release::prepare_script(m, &id, "laptop 42")),
        ("room", release::make_room_script(m, &id, 1 << 30)),
        ("install", crom_cli::deploy::environment::install_script(m, &id, "aa", "bb", true)),
        ("build", release::build_script(&s, m, 7, &id)),
    ] {
        let mut bash = std::process::Command::new("bash");
        bash.arg("-n");
        let out = remote::run(bash, &script, Duration::from_secs(10)).unwrap();
        assert!(out.ok(), "{name}: {}\n{script}", out.stderr);
    }
    let build = release::build_script(&s, m, 7, &id);
    for part in [
        "--packages-up-to easynav_system kobuki_driver",
        "-DBUILD_TESTING=OFF",
        "--install-base install",
        "cp -a install \"$release/install\"",
        &format!("ln -sfn \"../../envs/{id}\" \"$release/env\""),
        &format!("!= \"{id} install-in-work\" ]; then"),
        "cp -al src \"$release/src\"",
        "sed -i \"s|$work_install|$release_install|g\"",
        "[ -f install/setup.bash ]",
    ] {
        assert!(build.contains(part), "no '{part}' in\n{build}");
    }
}

#[test]
fn preparing_a_release_on_a_machine_and_its_lock() {
    // The prepare script, run here on a root of its own: numbers, current, the lock.
    let dir = std::env::temp_dir().join(format!("crom-prepare-test-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let s = System::parse(KOBUKI).unwrap();
    let mut m = s.machines[0].clone();
    m.root = dir.to_str().unwrap().to_string();
    let prepare = |m: &crom_cli::deploy::system::Machine| {
        let mut bash = std::process::Command::new("bash");
        bash.arg("-s");
        let out = remote::run(bash, &release::prepare_script(m, "e1", "laptop 4242"), Duration::from_secs(10)).unwrap();
        assert!(out.ok(), "{}", out.stderr);
        release::parse_before(&out.stdout)
    };
    let first = prepare(&m).unwrap();
    assert_eq!((first.release, first.current, first.has_environment), (1, None, false));
    // Another deploy while the lock is held: who holds it is said.
    let busy = prepare(&m).unwrap_err();
    assert!(busy.contains("another deploy") && busy.contains("by laptop (pid 4242)"), "{busy}");
    assert_eq!(std::fs::read_to_string(dir.join("deploying/owner")).unwrap().trim(), "laptop 4242");
    std::fs::remove_dir_all(dir.join("deploying")).unwrap();
    for n in ["1", "2", "9", "10", "3-failed-17"] {
        std::fs::create_dir_all(dir.join("releases").join(n)).unwrap();
    }
    std::os::unix::fs::symlink("releases/9", dir.join("current")).unwrap();
    std::fs::create_dir_all(dir.join("envs/e1")).unwrap();
    std::fs::write(dir.join("envs/e1/.complete"), "").unwrap();
    let next = prepare(&m).unwrap();
    assert_eq!((next.release, next.current, next.has_environment), (11, Some(9), true), "numbers, not names");
    let _ = std::fs::remove_dir_all(&dir);
}

fn bash_in(script: &str) -> remote::Output {
    let mut bash = std::process::Command::new("bash");
    bash.arg("-s");
    remote::run(bash, script, Duration::from_secs(20)).unwrap()
}

#[test]
fn a_good_release_is_kept_with_the_last_good_ones_and_the_rest_goes() {
    let dir = std::env::temp_dir().join(format!("crom-prune-test-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let s = System::parse(KOBUKI).unwrap();
    let mut m = s.machines[0].clone();
    m.root = dir.to_str().unwrap().to_string();
    let release = |n: &str, mark: Option<&str>, env: &str| {
        let r = dir.join("releases").join(n);
        std::fs::create_dir_all(&r).unwrap();
        if let Some(mark) = mark {
            std::fs::write(r.join(mark), "").unwrap();
        }
        std::os::unix::fs::symlink(format!("../../envs/{env}"), r.join("env")).unwrap();
    };
    for e in ["old", "mid", "new", "unused"] {
        std::fs::create_dir_all(dir.join("envs").join(e)).unwrap();
        std::fs::write(dir.join("envs").join(e).join(".complete"), "").unwrap();
    }
    // Good ones 1..=7 (old and mid environments), a bad one, a failed build, and the new one.
    for n in 1..=7 {
        release(&n.to_string(), Some(".good"), if n < 3 { "old" } else { "mid" });
    }
    release("8", Some(".bad"), "mid");
    release("9-failed-1700000000", None, "mid");
    release("10", None, "new");
    std::os::unix::fs::symlink("releases/10", dir.join("current")).unwrap();
    let out = bash_in(&start::good_script(&m, 10, 5));
    assert!(out.ok(), "{}", out.stderr);
    let mut left: Vec<String> = std::fs::read_dir(dir.join("releases"))
        .unwrap()
        .map(|e| e.unwrap().file_name().into_string().unwrap())
        .collect();
    left.sort_by_key(|n| n.parse::<u32>().unwrap_or(u32::MAX));
    // The last five good ones (4..=7 and 10, which is good now), nothing else.
    let expected: Vec<String> = ["4", "5", "6", "7", "10"].iter().map(|s| s.to_string()).collect();
    assert_eq!(left, expected);
    assert!(dir.join("releases/10/.good").exists());
    let mut envs: Vec<String> =
        std::fs::read_dir(dir.join("envs")).unwrap().map(|e| e.unwrap().file_name().into_string().unwrap()).collect();
    envs.sort();
    assert_eq!(envs, ["mid", "new"], "environments no release uses go");

    // The previous good one is the one before the current.
    let said = bash_in(&start::previous_script(&m)).stdout;
    assert!(said.contains("current=10") && said.contains("previous=7"), "{said}");
    std::fs::remove_file(dir.join("current")).unwrap();
    std::os::unix::fs::symlink("releases/4", dir.join("current")).unwrap();
    let said = bash_in(&start::previous_script(&m)).stdout;
    assert!(said.contains("current=4") && !said.contains("previous="), "nothing before the oldest: {said}");
    // A good release whose environment is gone is not gone back to.
    std::fs::remove_file(dir.join("current")).unwrap();
    std::os::unix::fs::symlink("releases/10", dir.join("current")).unwrap();
    std::fs::remove_file(dir.join("envs/mid/.complete")).unwrap();
    let said = bash_in(&start::previous_script(&m)).stdout;
    assert!(!said.contains("previous="), "{said}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn how_a_start_came_out() {
    assert_eq!(start::parse_wait("good=yes\n"), Came::Up);
    assert_eq!(start::parse_wait("failed=crom-a-x.service\n"), Came::Failed("crom-a-x.service".into()));
    assert_eq!(start::parse_wait("timeout=yes\nleader_state=inactive\nstopped=\n"), Came::Late("inactive".into()));
    assert_eq!(
        start::parse_wait("timeout=yes\nleader_state=active\nstopped=crom-a-x.service\n"),
        Came::Stopped("crom-a-x.service".into())
    );
    assert_eq!(start::parse_wait("timeout=yes\nleader_state=\n"), Came::Late("not running cycles".into()));
    assert_eq!(start::parse_wait(""), Came::Late("not running cycles".into()));
}

#[test]
fn the_start_scripts_say_what_they_do() {
    let s = System::parse(KOBUKI).unwrap();
    let m = &s.machines[0];
    for (name, script) in [
        ("switch", start::switch_script(&s, m, 3)),
        ("wait", start::wait_script(&s, m)),
        ("bad", start::bad_script(&s, m, 3, "crom-kobuki_nav-easynav.service")),
        ("good", start::good_script(m, 3, 5)),
        ("previous", start::previous_script(m)),
        ("status", start::status_script(&s, m)),
        ("stop", start::stop_script(&s)),
    ] {
        let mut bash = std::process::Command::new("bash");
        bash.arg("-n");
        let out = remote::run(bash, &script, Duration::from_secs(10)).unwrap();
        assert!(out.ok(), "{name}: {}\n{script}", out.stderr);
    }
    let switch = start::switch_script(&s, m, 3);
    let at = |what: &str| switch.find(what).unwrap_or_else(|| panic!("no '{what}' in\n{switch}"));
    // Stop, units of the old release out, the new ones in, current switched at once, start.
    assert!(at("systemctl --user stop crom-kobuki_nav.target") < at("cp \"$root/releases/3/units/"));
    assert!(at("cp \"$root/releases/3/units/") < at("mv -T \"$root/current.new\" \"$root/current\""));
    assert!(at("mv -T") < at("systemctl --user daemon-reload"));
    assert!(at("daemon-reload") < at("systemctl --user start crom-kobuki_nav.target"));
    assert!(switch.contains("systemctl --user enable crom-kobuki_nav.target"), "it starts at boot");
    let wait = start::wait_script(&s, m);
    assert!(wait.contains("crom lifecycle get '/system_node'") && wait.contains("end=$((SECONDS + 95))"), "{wait}");
    // With a leader too, every process must keep running for a while.
    assert!(wait.contains("[ \"${state,,}\" = active ] || ready=no") && wait.contains("-ge 5 ]"), "{wait}");
    assert!(wait.contains("NRestarts"), "a process started again is a failure");
    let mut no_leader = s.clone();
    no_leader.leader = None;
    let steady = start::wait_script(&no_leader, m);
    assert!(!steady.contains("lifecycle") && steady.contains("-ge 5 ]"), "{steady}");
    assert_eq!(
        start::logs_command(&s, Some("easynav"), true, 50),
        "journalctl --user --no-pager -o short-iso -n 50 -u 'crom-kobuki_nav-easynav.service' -f"
    );
    assert!(start::logs_command(&s, None, false, 100).contains("-u 'crom-kobuki_nav-*'"));
}

#[test]
fn status_rollback_and_logs_from_the_command_line() {
    let f = || PathBuf::from("crom.system.yaml");
    assert_eq!(deploy::parse(&["status"]).unwrap(), Request::Status { file: f(), target: None, json: false });
    assert_eq!(
        deploy::parse(&["rollback", "--target", "a"]).unwrap(),
        Request::Rollback { file: f(), target: Some("a".into()), json: false }
    );
    assert_eq!(
        deploy::parse(&["logs", "easynav", "-f", "-n", "20"]).unwrap(),
        Request::Logs { file: f(), target: None, process: Some("easynav".into()), follow: true, lines: 20 }
    );
    assert_eq!(
        deploy::parse(&["logs"]).unwrap(),
        Request::Logs { file: f(), target: None, process: None, follow: false, lines: 100 }
    );
    for bad in [&["logs", "-n", "0"][..], &["logs", "a", "b"], &["status", "-f"], &["rollback", "x"], &["logs", "-n"]] {
        assert!(deploy::parse(bad).is_err(), "{bad:?} accepted");
    }
}

#[test]
fn every_profile_is_a_description_that_reads() {
    use crom_cli::deploy::init;
    for profile in init::PROFILES {
        let text = init::description(profile, "my_robot", "ir@192.168.1.56", None, 3);
        let s = System::parse(&text).unwrap_or_else(|e| panic!("{}: {e:?}\n{text}", profile.name));
        assert_eq!((s.name.as_str(), s.domain), ("my_robot", 3));
        let m = &s.machines[0];
        assert_eq!((m.ssh.as_str(), m.platform.as_str()), ("ir@192.168.1.56", profile.platform));
        // The router comes first: the ROS 2 nodes and cromd meet there.
        assert_eq!(m.processes[0].name, "router", "{}", profile.name);
        assert!(!text.contains('{'), "{}: something left to fill:\n{text}", profile.name);
        for line in text.lines().filter(|l| l.trim_start().starts_with('#')) {
            let indent = line.len() - line.trim_start().len();
            assert!(indent == 0 || indent % 2 == 0, "{}: a comment out of place: '{line}'", profile.name);
        }
        let platform = init::description(profile, "x", "a@b", Some("linux-64"), 0);
        assert_eq!(System::parse(&platform).unwrap().machines[0].platform, "linux-64");
    }
    let names: Vec<&str> = init::PROFILES.iter().map(|p| p.name).collect();
    assert_eq!(names, ["kobuki", "icreate3", "turtlebot4", "custom"]);
    let create3 = init::description(&init::PROFILES[1], "x", "a@b", None, 0);
    assert!(
        create3.contains("crom_dds_bridge --to-crom /odom") && create3.contains("sllidar_s2_launch.py"),
        "{create3}"
    );
    // The base speaks DDS: its bridge runs on a DDS RMW and is built with the rest.
    let parsed = System::parse(&create3).unwrap();
    let base = parsed.machines[0].processes.iter().find(|p| p.name == "base").unwrap();
    assert!(base.env.iter().any(|(k, v)| k == "RMW_IMPLEMENTATION" && v == "rmw_fastrtps_cpp"), "{create3}");
    assert!(parsed.build.iter().any(|b| b == "crom_dds_bridge"), "{create3}");
    assert!(!create3.contains("zenoh-bridge-ros2dds"), "its format is not the one of rmw_zenoh:\n{create3}");
    let tb4 = init::description(&init::PROFILES[2], "x", "a@b", None, 0);
    assert!(tb4.contains("crom_dds_bridge") && tb4.contains("rplidar.launch.py"), "{tb4}");
    let kobuki = System::parse(&init::description(&init::PROFILES[0], "x", "a@b", None, 0)).unwrap();
    let easynav = kobuki.machines[0].processes.iter().find(|p| p.name == "easynav").unwrap();
    assert_eq!(easynav.after, ["base", "lidar"]);
    assert_eq!(kobuki.leader.as_deref(), Some("/system_node"));
    // The messages of the Create 3 base are in the environment of its profiles only.
    assert!(init::pixi_manifest("n", "kilted", "icreate3").contains("ros-kilted-irobot-create-msgs = \"*\""));
    assert!(init::pixi_manifest("n", "jazzy", "turtlebot4").contains("ros-jazzy-irobot-create-msgs"));
    assert!(!init::pixi_manifest("n", "kilted", "kobuki").contains("irobot"));
}

#[test]
fn init_writes_the_description_and_the_environment_once() {
    use crom_cli::deploy::init;
    let dir = std::env::temp_dir().join(format!("crom-init-test-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let said = init::init(&dir, "kobuki", "ir@robot", Some("home_nav"), None, "jazzy", false).unwrap();
    assert!(said.contains("wrote") && said.contains("ROS 2 jazzy") && said.contains("pixi lock"), "{said}");
    let s = deploy::load(&dir.join("crom.system.yaml")).unwrap();
    assert_eq!(s.name, "home_nav");
    let manifest = std::fs::read_to_string(dir.join("pixi.toml")).unwrap();
    for part in [
        "robostack-jazzy",
        "ros-jazzy-ros-base",
        "ros-jazzy-rmw-zenoh-cpp",
        "colcon-common-extensions",
        "robot = [\"build\"]",
    ] {
        assert!(manifest.contains(part), "no {part} in\n{manifest}");
    }
    // A description that is there is kept, unless told; a pixi.toml that is there, always.
    assert!(init::init(&dir, "custom", "ir@robot", None, None, "jazzy", false).unwrap_err().contains("--force"));
    std::fs::write(dir.join("pixi.toml"), "mine").unwrap();
    let said = init::init(&dir, "custom", "ir@robot", None, None, "rolling", true).unwrap();
    assert!(said.contains("is there: its environment 'robot' needs"), "{said}");
    assert_eq!(std::fs::read_to_string(dir.join("pixi.toml")).unwrap(), "mine");
    assert_eq!(deploy::load(&dir.join("crom.system.yaml")).unwrap().name, "custom_system");
    // What cannot be.
    assert!(init::init(&dir, "nao", "a@b", None, None, "jazzy", true).unwrap_err().contains("no profile 'nao'"));
    assert!(init::init(&dir, "custom", "a@b", None, None, "iron", true).unwrap_err().contains("--distro"));
    assert!(init::init(&dir, "custom", "a b", None, None, "jazzy", true).unwrap_err().contains("would not be valid"));
    assert!(init::init(&dir, "custom", "a@b", Some("bad name"), None, "jazzy", true).is_err());
    assert!(init::init(&dir, "custom", "a@b", None, Some("win-64"), "jazzy", true).is_err());
    let _ = std::fs::remove_dir_all(&dir);

    assert_eq!(deploy::parse(&["init", "--list"]).unwrap(), Request::Profiles);
    assert_eq!(
        deploy::parse(&["init", "--robot", "icreate3", "--ssh", "ir@pi", "--distro", "kilted", "--force"]).unwrap(),
        Request::Init {
            dir: PathBuf::from("."),
            robot: "icreate3".into(),
            ssh: "ir@pi".into(),
            name: None,
            platform: None,
            distro: "kilted".into(),
            force: true
        }
    );
    assert!(deploy::parse(&["init", "--robot", "kobuki"]).unwrap_err().contains("--ssh"));
    assert!(deploy::parse(&["init", "--ssh"]).is_err());
    assert!(deploy::parse(&["init", "--what"]).is_err());
}

#[test]
fn a_cromignore_keeps_what_it_says_here() {
    // rsync, on this machine, with the options deploy sends the sources with.
    let dir = std::env::temp_dir().join(format!("crom-cromignore-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let (from, to) = (dir.join("ws"), dir.join("robot"));
    for d in ["src/pkg/deploy/example/src", "src/pkg/code", "build"] {
        std::fs::create_dir_all(from.join(d)).unwrap();
    }
    std::fs::write(from.join("src/pkg/code/a.cpp"), "x").unwrap();
    std::fs::write(from.join("src/pkg/deploy/.cromignore"), "*\n").unwrap();
    std::fs::write(from.join("src/pkg/deploy/example/crom.system.yaml"), "x").unwrap();
    std::fs::write(from.join("build/out"), "x").unwrap();
    let mut rsync = std::process::Command::new("rsync");
    rsync.arg("-a").args(release::source_options()).arg(format!("{}/", from.display())).arg(&to);
    let Ok(out) = remote::run(rsync, "", Duration::from_secs(30)) else {
        eprintln!("no rsync here: not tried");
        return;
    };
    assert!(out.ok(), "{}", out.stderr);
    assert!(to.join("src/pkg/code/a.cpp").is_file());
    assert!(!to.join("src/pkg/deploy/example").exists(), "what the .cromignore says stays here");
    assert!(!to.join("build").exists());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn security_on_gives_every_process_and_cromd_the_files_of_the_machine() {
    let off = System::parse(KOBUKI).unwrap();
    assert!(!off.security, "off unless asked");
    let m = &off.machines[0];
    assert!(!units::script(&off, &m.processes[0]).contains("ZENOH_SESSION_CONFIG_URI"));
    assert!(!units::script(&off, &m.processes[0]).contains("RUST_LOG"), "off: Zenoh's log as rmw_zenoh sets it");
    assert!(!units::cromd_script(&off, m).contains("CROM_SECURITY_DIR"));
    assert!(!deploy::summary(&off).contains("security"));

    for word in ["on", "true"] {
        let on = System::parse(&KOBUKI.replace("machines:\n", &format!("security: {word}\nmachines:\n"))).unwrap();
        assert!(on.security, "{word}");
        let m = &on.machines[0];
        for script in [units::script(&on, &m.processes[0]), units::cromd_script(&on, m), units::run_script(&on)] {
            assert!(script.contains("export CROM_SECURITY_DIR=\"$release/security\"\n"), "{script}");
            assert!(
                script.contains("export ZENOH_SESSION_CONFIG_URI=\"$release/security/session.json5\"\n"),
                "{script}"
            );
            assert!(script.contains("export ZENOH_ROUTER_CONFIG_URI=\"$release/security/router.json5\"\n"));
            assert!(script.contains("export RUST_LOG=\"${RUST_LOG:-warn,zenoh_link_tls::utils=error}\"\n"), "{script}");
            // Before the process sets its own: what it says goes over it.
            let at = |what: &str| script.find(what).unwrap_or(usize::MAX);
            assert!(at("ZENOH_SESSION_CONFIG_URI") < at("exec "), "{script}");
        }
        assert!(deploy::summary(&on).contains("security on: each machine gets a certificate"));
        let s = release::security_script(m, 4);
        assert!(s.contains("release=\"$HOME\"/'crom'/releases/4\n"), "{s}");
        assert!(s.contains("chmod 600 \"$release/security/machine.key\""));
        assert!(s.contains("\"$release/bin/run\" crom security enable"));
    }
    for word in ["off", "false"] {
        let s = System::parse(&KOBUKI.replace("machines:\n", &format!("security: {word}\nmachines:\n"))).unwrap();
        assert!(!s.security, "{word}");
    }

    // Run by bash: the filter when RUST_LOG is unset or empty, the user's own otherwise.
    let on = System::parse(&KOBUKI.replace("machines:\n", "security: on\nmachines:\n")).unwrap();
    let script = units::run_script(&on);
    let line = script.lines().find(|l| l.contains("RUST_LOG")).unwrap();
    for (given, expected) in [
        (None, "warn,zenoh_link_tls::utils=error"),
        (Some(""), "warn,zenoh_link_tls::utils=error"),
        (Some("debug"), "debug"),
        (Some("warn,zenoh=info"), "warn,zenoh=info"),
    ] {
        let mut c = std::process::Command::new("bash");
        c.arg("-c").arg(format!("set -eu; {line}; printf %s \"$RUST_LOG\"")).env_remove("RUST_LOG");
        if let Some(v) = given {
            c.env("RUST_LOG", v);
        }
        let out = c.output().unwrap();
        assert!(out.status.success(), "{given:?}: {}", String::from_utf8_lossy(&out.stderr));
        assert_eq!(String::from_utf8_lossy(&out.stdout), expected, "{given:?}");
    }
    let bad = errors(&KOBUKI.replace("machines:\n", "security: tls\nmachines:\n"));
    assert!(has(&bad, "security: 'tls' is not on or off"), "{bad:?}");
    let bad = errors(&KOBUKI.replace("machines:\n", "security: [on]\nmachines:\n"));
    assert!(has(&bad, "security: expected a single value"), "{bad:?}");
}

#[test]
fn network_says_what_leaves_and_enters_the_machine_and_cromd_is_told() {
    let open = System::parse(KOBUKI).unwrap();
    let m = &open.machines[0];
    assert_eq!((m.export.clone(), m.import.clone()), (None, None), "everything crosses unless said");
    assert!(!units::cromd_script(&open, m).contains("--export"));
    assert!(!deploy::summary(&open).contains("network:"));

    let text = KOBUKI.replace(
        "    clock: system\n",
        "    clock: system\n    network:\n      export: [/odom, /scan, /map*]\n      import: [/goal_pose]\n",
    );
    let s = System::parse(&text).unwrap();
    let m = &s.machines[0];
    assert_eq!(m.export.as_deref(), Some(&["/odom".to_string(), "/scan".into(), "/map*".into()][..]));
    assert_eq!(m.import.as_deref(), Some(&["/goal_pose".to_string()][..]));
    let script = units::cromd_script(&s, m);
    assert!(script.contains("--clock system --export '/odom,/scan,/map*' --import '/goal_pose';"), "{script}");
    assert!(deploy::summary(&s).contains("  network: exports /odom, /scan, /map*; imports /goal_pose\n"));

    // Only one of them: the other lets everything through. An empty list, nothing.
    let s =
        System::parse(&KOBUKI.replace("    clock: system\n", "    clock: system\n    network:\n      export: []\n"))
            .unwrap();
    let script = units::cromd_script(&s, &s.machines[0]);
    assert!(script.contains("--export ''") && !script.contains("--import"), "{script}");
    assert!(deploy::summary(&s).contains("exports nothing; imports everything"));

    // Mistakes, each with where it is.
    let bad = errors(&KOBUKI.replace("    clock: system\n", "    clock: system\n    network:\n      export: [odom]\n"));
    assert!(has(&bad, "machines.kobuki.network.export: 'odom' is not a name from the root"), "{bad:?}");
    let bad =
        errors(&KOBUKI.replace("    clock: system\n", "    clock: system\n    network:\n      exports: [/odom]\n"));
    assert!(has(&bad, "machines.kobuki.network: unknown key 'exports'"), "{bad:?}");
    let bad = errors(&KOBUKI.replace("    clock: system\n", "    clock: system\n    network: open\n"));
    assert!(has(&bad, "machines.kobuki.network: expected names and values below it"), "{bad:?}");
    let bad =
        errors(&KOBUKI.replace("    clock: system\n", "    clock: system\n    network:\n      import: [\"/a'b\"]\n"));
    assert!(has(&bad, "is not a name from the root"), "{bad:?}");
}

#[test]
fn access_says_what_each_named_machine_may_do_and_needs_security() {
    let text = KOBUKI.replace(
        "machines:\n",
        "security: on\naccess:\n  laptop:\n    publish: [/goal_pose]\n    subscribe: [/odom, /map*]\n    call: [/navigate]\n    rewire: [/nav/*]\nmachines:\n",
    );
    let s = System::parse(&text).unwrap();
    let laptop = &s.access["laptop"];
    assert_eq!(laptop.rewire, ["/nav/*"]);
    assert_eq!(laptop.publish, ["/goal_pose"]);
    assert_eq!(laptop.subscribe, ["/odom", "/map*"]);
    assert_eq!(laptop.call, ["/navigate"]);
    assert!(laptop.serve.is_empty());
    assert!(System::parse(KOBUKI).unwrap().access.is_empty(), "no access: nobody restricted");

    let bad = errors(&KOBUKI.replace("machines:\n", "access:\n  laptop:\n    publish: [/goal_pose]\nmachines:\n"));
    assert!(has(&bad, "access: it needs security: on"), "{bad:?}");
    let bad = errors(&text.replace("call: [/navigate]", "drive: [/cmd_vel]"));
    assert!(has(&bad, "access.laptop: unknown key 'drive'"), "{bad:?}");
    let bad = errors(&text.replace("rewire: [/nav/*]", "rewire: [nav]"));
    assert!(has(&bad, "access.laptop.rewire: 'nav' is not a name from the root"), "{bad:?}");
    let bad = errors(&text.replace("publish: [/goal_pose]", "publish: [goal_pose]"));
    assert!(has(&bad, "access.laptop.publish: 'goal_pose' is not a name from the root"), "{bad:?}");
    let bad = errors(&text.replace("  laptop:\n", "  \"lap top\":\n"));
    assert!(has(&bad, "is not the name of a machine"), "{bad:?}");
    let bad = errors(&KOBUKI.replace("machines:\n", "security: on\naccess: everybody\nmachines:\n"));
    assert!(has(&bad, "access: expected machines by name"), "{bad:?}");
}

// Verifies SR-47.
#[test]
fn a_role_says_what_a_machine_may_do_and_a_list_wins_over_it() {
    let with = |access: &str| KOBUKI.replace("machines:\n", &format!("security: on\naccess:\n{access}machines:\n"));
    // A viewer: every topic to read, the services that only look, and nothing else.
    let s = System::parse(&with("  screen:\n    role: viewer\n")).unwrap();
    let screen = &s.access["screen"];
    assert_eq!((screen.subscribe.clone(), screen.look), (vec!["/*".to_string()], true));
    assert!(screen.publish.is_empty() && screen.call.is_empty() && screen.rewire.is_empty() && screen.modes.is_empty());
    let words = crom_cli::access::describe(&s.access);
    assert!(words.contains("screen call the services that only look, of every node"), "{words}");
    // What is listed wins: a viewer of some topics only, that also calls one service.
    let s =
        System::parse(&with("  screen:\n    role: viewer\n    subscribe: [/odom]\n    call: [/map_server/load_map]\n"))
            .unwrap();
    let screen = &s.access["screen"];
    assert_eq!(
        (screen.subscribe.clone(), screen.call.clone(), screen.look),
        (vec!["/odom".to_string()], vec!["/map_server/load_map".to_string()], false)
    );
    // An operator with nothing listed may do everything: as a machine not named.
    assert!(System::parse(&with("  laptop:\n    role: operator\n")).unwrap().access.is_empty());
    // An operator with lists is held to them.
    let s = System::parse(&with("  laptop:\n    role: operator\n    publish: [/goal_pose]\n")).unwrap();
    assert_eq!(s.access["laptop"].publish, ["/goal_pose"]);
    assert!(!s.access["laptop"].look);
    // A role that does not exist.
    let bad = errors(&with("  laptop:\n    role: admin\n"));
    assert!(has(&bad, "access.laptop.role: 'admin' is not a role (viewer or operator)"), "{bad:?}");
}

#[test]
fn every_remote_command_finds_the_systemd_of_its_user() {
    use crom_cli::deploy::remote::USER_SYSTEMD;
    let uid = String::from_utf8(std::process::Command::new("id").arg("-u").output().unwrap().stdout).unwrap();
    let said = |xdg: Option<&str>, dbus: Option<&str>| {
        let mut c = std::process::Command::new("bash");
        c.env_clear().env("PATH", "/usr/bin:/bin");
        if let Some(x) = xdg {
            c.env("XDG_RUNTIME_DIR", x);
        }
        if let Some(d) = dbus {
            c.env("DBUS_SESSION_BUS_ADDRESS", d);
        }
        let out = c
            .arg("-c")
            .arg(format!("{USER_SYSTEMD}echo \"$XDG_RUNTIME_DIR|$DBUS_SESSION_BUS_ADDRESS\""))
            .output()
            .unwrap();
        assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
        String::from_utf8(out.stdout).unwrap().trim().to_string()
    };
    // ssh without a login session: neither is given, both are found.
    let dir = format!("/run/user/{}", uid.trim());
    assert_eq!(said(None, None), format!("{dir}|unix:path={dir}/bus"));
    // Given by the session: kept as they are.
    assert_eq!(said(Some("/elsewhere"), Some("unix:path=/x")), "/elsewhere|unix:path=/x");
    assert_eq!(said(Some("/elsewhere"), None), "/elsewhere|unix:path=/elsewhere/bus");
}

#[test]
fn a_lock_left_by_a_deploy_of_this_computer_that_died_is_taken() {
    let alive = |pid: u32| pid == 7;
    // Of this computer, and its process is gone: stale.
    assert!(release::stale_lock("laptop 99", "laptop", alive));
    // Its process runs, or it is of another computer (its processes are not seen from here):
    // not ours to take.
    assert!(!release::stale_lock("laptop 7", "laptop", alive));
    assert!(!release::stale_lock("desktop 99", "laptop", alive));
    for bad in ["", "laptop", "laptop x", "laptop 99 extra"] {
        assert!(!release::stale_lock(bad, "laptop", alive), "{bad:?}");
    }
    // Who holds it, from what the machine said.
    assert_eq!(release::busy_owner("busy=yes\nowner=laptop 99\n").as_deref(), Some("laptop 99"));
    assert_eq!(release::busy_owner("busy=yes\nowner=\n"), None, "a lock of before (no owner)");
    assert_eq!(release::busy_owner("release=3\n"), None);
    // This process, as it writes itself in the lock.
    let me = release::deployer();
    assert!(me.ends_with(&format!(" {}", std::process::id())), "{me}");
    // What goes in the script is only letters, digits and a few signs.
    let m = System::parse(KOBUKI).unwrap().machines[0].clone();
    assert!(release::prepare_script(&m, "e1", "a'b; rm -rf / 1").contains("echo 'a_b_ rm -rf _ 1' >"));
}

// A home of its own, with a systemctl that writes down what it is asked and answers as the
// systemd of a user would, to run the scripts of the machine here.
struct FakeMachine {
    home: PathBuf,
}

impl FakeMachine {
    fn new(name: &str) -> Self {
        let home = std::env::temp_dir().join(format!("crom-fake-machine-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&home);
        std::fs::create_dir_all(home.join("bin")).unwrap();
        std::fs::create_dir_all(home.join(".config/systemd/user")).unwrap();
        let systemctl = home.join("bin/systemctl");
        executable::write_executable(
            &systemctl,
            "#!/bin/bash\necho \"$*\" >> \"$HOME/systemctl.log\"\n\
             case \"$2\" in is-active) echo inactive;; is-enabled) echo disabled;; esac\n",
        );
        FakeMachine { home }
    }

    fn run(&self, script: &str) -> String {
        let mut bash = std::process::Command::new("bash");
        bash.arg("-s")
            .env_clear()
            .env("HOME", &self.home)
            .env("PATH", format!("{}:/usr/bin:/bin", self.home.join("bin").display()));
        let out = remote::run(bash, script, Duration::from_secs(20)).unwrap();
        assert!(out.ok(), "{}", out.stderr);
        out.stdout
    }

    fn asked(&self) -> String {
        std::fs::read_to_string(self.home.join("systemctl.log")).unwrap_or_default()
    }

    // A deployed system: releases of `system`, its environment, current, and its units.
    fn deployed(&self, system: &str) {
        let root = self.home.join("crom");
        for n in ["1", "2"] {
            std::fs::create_dir_all(root.join("releases").join(n)).unwrap();
            std::fs::write(
                root.join("releases").join(n).join("release.txt"),
                format!("release={n}\nsystem={system}\n"),
            )
            .unwrap();
        }
        std::fs::create_dir_all(root.join("envs/e1/bin")).unwrap();
        std::fs::write(root.join("envs/e1/bin/python"), vec![0u8; 4096]).unwrap();
        std::fs::create_dir_all(root.join("work/src")).unwrap();
        std::os::unix::fs::symlink("releases/2", root.join("current")).unwrap();
        for unit in [format!("crom-{system}.target"), format!("crom-{system}-easynav.service")] {
            std::fs::write(self.home.join(".config/systemd/user").join(unit), "").unwrap();
        }
    }
}

impl Drop for FakeMachine {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.home);
    }
}

#[test]
fn a_deployed_system_is_stopped_started_and_kept_from_boot_by_name() {
    let s = System::parse(KOBUKI).unwrap();
    let m = &s.machines[0];
    let machine = FakeMachine::new("control");
    // Nothing deployed: said, and systemd is not asked.
    assert_eq!(machine.run(&start::control_script(&s, m, "stop")).trim(), "deployed=no");
    assert_eq!(machine.asked(), "");
    machine.deployed("kobuki_nav");
    for verb in ["stop", "start", "enable", "disable"] {
        let said = machine.run(&start::control_script(&s, m, verb));
        assert!(said.contains("active=inactive") && said.contains("boot=disabled"), "{verb}: {said}");
        assert!(machine.asked().contains(&format!("--user {verb} crom-kobuki_nav.target")), "{}", machine.asked());
    }
    // Only these four: anything else only asks how it is.
    let _ = machine.run(&start::control_script(&s, m, "kill"));
    assert!(machine.asked().contains("--user status crom-kobuki_nav.target"), "{}", machine.asked());
}

#[test]
fn removing_a_system_takes_away_all_deploy_put_there_and_only_that() {
    let s = System::parse(KOBUKI).unwrap();
    let m = &s.machines[0];
    // Nothing there: nothing to do.
    let empty = FakeMachine::new("remove-empty");
    assert_eq!(empty.run(&start::remove_script(&s, m)).trim(), "removed=nothing");

    let machine = FakeMachine::new("remove");
    machine.deployed("kobuki_nav");
    let other_unit = machine.home.join(".config/systemd/user/other.service");
    std::fs::write(&other_unit, "").unwrap();
    let said = machine.run(&start::remove_script(&s, m));
    assert!(said.lines().any(|l| l.starts_with("removed=") && l != "removed=nothing"), "{said}");
    assert!(!machine.home.join("crom").exists(), "the root is gone");
    assert!(!machine.home.join(".config/systemd/user/crom-kobuki_nav.target").exists());
    assert!(!machine.home.join(".config/systemd/user/crom-kobuki_nav-easynav.service").exists());
    assert!(other_unit.exists(), "the units of others stay");
    let asked = machine.asked();
    for call in ["--user stop crom-kobuki_nav.target", "--user disable crom-kobuki_nav.target", "--user daemon-reload"]
    {
        assert!(asked.contains(call), "{call}: {asked}");
    }

    // Refused, and nothing touched: a file deploy did not make, a release of another system.
    let foreign = FakeMachine::new("remove-foreign");
    foreign.deployed("kobuki_nav");
    std::fs::write(foreign.home.join("crom/notes.txt"), "mine").unwrap();
    let said = foreign.run(&start::remove_script(&s, m));
    assert!(said.contains("refused=") && said.contains("notes.txt is not of crom deploy"), "{said}");
    assert!(foreign.home.join("crom/releases/2").exists() && foreign.asked().is_empty());

    let shared = FakeMachine::new("remove-shared");
    shared.deployed("kobuki_nav");
    std::fs::write(shared.home.join("crom/releases/1/release.txt"), "release=1\nsystem=another\n").unwrap();
    let said = shared.run(&start::remove_script(&s, m));
    assert!(said.contains("is of system another"), "{said}");
    assert!(shared.home.join("crom/releases/2").exists() && shared.asked().is_empty());

    // A root that is the home itself is never removed.
    let mut at_home = m.clone();
    at_home.root = "~/".to_string();
    let home = FakeMachine::new("remove-home");
    let said = home.run(&start::remove_script(&s, &at_home));
    assert!(said.contains("refused=the root is"), "{said}");
    assert!(home.home.join("bin/systemctl").exists());
}

#[test]
fn the_router_of_a_machine_deployed_to_is_where_ssh_reaches_it() {
    assert_eq!(remote::router_endpoint("192.168.1.56", false), "tcp/192.168.1.56:7447");
    assert_eq!(remote::router_endpoint("robot.local", true), "tls/robot.local:7447");
    assert_eq!(remote::router_endpoint("fd9c::1", false), "tcp/[fd9c::1]:7447");
    assert_eq!(remote::router_endpoint("[fd9c::1]", true), "tls/[fd9c::1]:7447");
    // ssh says the host of a destination (here, of a plain one: itself).
    let t = Target::parse("ir@192.168.1.56").unwrap();
    assert_eq!(remote::host_of(&t), "192.168.1.56");
}
