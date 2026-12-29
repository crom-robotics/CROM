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

//! `crom shell`, `crom env`, `crom run` (D-97): a terminal that sees a robot deployed to
//! from here, with the routers and the security of the test, never the user's.

use crom_cli::shell::{env_text, parse_run};
use std::path::PathBuf;
use std::process::{Command, Output};

struct Home(PathBuf);

impl Home {
    fn new(tag: &str, routers: &str, secured: bool) -> Home {
        let dir = std::env::temp_dir().join(format!("crom-shell-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("security")).unwrap();
        std::fs::write(dir.join("routers"), routers).unwrap();
        if secured {
            // What crom security enable leaves: the mark and the session configuration.
            std::fs::write(dir.join("security/enabled"), "").unwrap();
            std::fs::write(dir.join("security/session.json5"), "{}").unwrap();
        }
        Home(dir)
    }

    fn crom(&self, args: &[&str]) -> Output {
        Command::new(env!("CARGO_BIN_EXE_crom"))
            .args(args)
            .env("CROM_ROUTERS_FILE", self.0.join("routers"))
            .env("CROM_SECURITY_DIR", self.0.join("security"))
            .env("ROS_DOMAIN_ID", "210")
            .env_remove("ZENOH_SESSION_CONFIG_URI")
            .env_remove("RUST_LOG")
            .env_remove("CROM_SHELL")
            .output()
            .unwrap()
    }
}

impl Drop for Home {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn text(o: &Output) -> String {
    format!("{}{}", String::from_utf8_lossy(&o.stdout), String::from_utf8_lossy(&o.stderr))
}

// Domains no ROS 2 daemon of the machine has: the tests end those that see otherwise.
const ROUTERS: &str = "210 tcp/10.0.0.1:7447 kobuki\n215 tls/10.0.0.9:7447 icreate3\n";

#[test]
fn env_says_the_variables_of_the_robot_asked_for() {
    let home = Home::new("env", ROUTERS, true);
    let out = home.crom(&["env", "icreate3"]);
    let said = text(&out);
    assert!(out.status.success(), "{said}");
    assert!(said.contains("export ROS_DOMAIN_ID='215'\n"), "its own domain: {said}");
    assert!(said.contains("export RMW_IMPLEMENTATION='rmw_zenoh_cpp'\n"), "{said}");
    assert!(
        said.contains("export ZENOH_CONFIG_OVERRIDE='connect/endpoints=[\"tls/10.0.0.9:7447\"];mode=\"client\"'\n"),
        "{said}"
    );
    let session = home.0.join("security/session.json5");
    assert!(said.contains(&format!("export ZENOH_SESSION_CONFIG_URI='{}'\n", session.display())), "{said}");
    assert!(said.contains("export RUST_LOG='warn,zenoh_link_tls::utils=error'\n"), "{said}");
    assert!(said.contains("export CROM_SHELL='icreate3'\n"), "{said}");
    // A plain robot: no certificate, and one the terminal had is taken away.
    let said = text(&home.crom(&["env", "kobuki"]));
    assert!(
        said.contains("connect/endpoints=[\"tcp/10.0.0.1:7447\"]") && said.contains("unset ZENOH_SESSION_CONFIG_URI\n"),
        "{said}"
    );
    // Without a machine: the latest of the domain (no router listens here in the test... or
    // this computer if one does).
    let said = text(&home.crom(&["env"]));
    assert!(said.contains("CROM_SHELL='kobuki'") || said.contains("CROM_SHELL='local'"), "{said}");
}

#[test]
fn what_cannot_be_reached_is_said_with_what_to_do() {
    let home = Home::new("errors", ROUTERS, false);
    let out = home.crom(&["env", "tiago"]);
    assert!(!out.status.success());
    assert!(text(&out).contains("no machine called tiago (deployed to from here: icreate3, kobuki)"), "{}", text(&out));
    // A secured robot and no certificate here.
    let out = home.crom(&["env", "icreate3"]);
    assert!(!out.status.success());
    assert!(text(&out).contains("crom security enable"), "{}", text(&out));
    let nobody = Home::new("nobody", "", false);
    assert!(text(&nobody.crom(&["shell", "x"])).contains("none was deployed to from here"));
    // A shell inside a shell is refused, saying which.
    let out = Command::new(env!("CARGO_BIN_EXE_crom"))
        .args(["shell", "kobuki"])
        .env("CROM_SHELL", "kobuki")
        .output()
        .unwrap();
    assert!(!out.status.success() && text(&out).contains("a crom shell of kobuki already"), "{}", text(&out));
}

#[test]
fn run_runs_one_command_seeing_the_robot_and_gives_its_code() {
    let home = Home::new("run", ROUTERS, true);
    let out = home.crom(&["run", "icreate3", "--", "sh", "-c", "echo $ROS_DOMAIN_ID $CROM_SHELL; exit 3"]);
    assert_eq!(out.status.code(), Some(3));
    assert_eq!(String::from_utf8_lossy(&out.stdout), "215 icreate3\n");
    let out = home.crom(&["run", "--", "true"]);
    assert!(out.status.success(), "{}", text(&out));
    let out = home.crom(&["run", "icreate3", "--", "no-such-program-here"]);
    assert!(!out.status.success() && text(&out).contains("cannot run no-such-program-here"), "{}", text(&out));
}

#[test]
fn the_arguments_of_run_and_the_lines_of_env_read_right() {
    assert_eq!(
        parse_run(&["m", "--", "rviz2", "-d", "x"]).unwrap(),
        (Some("m".into()), vec!["rviz2".into(), "-d".into(), "x".into()])
    );
    assert_eq!(parse_run(&["--", "ls"]).unwrap(), (None, vec!["ls".into()]));
    // What comes after -- is the command's, even if it looks like ours.
    assert_eq!(parse_run(&["--", "crom", "--", "x"]).unwrap().1, ["crom", "--", "x"]);
    assert!(parse_run(&["m"]).unwrap_err().contains("usage"));
    assert!(parse_run(&["m", "--"]).unwrap_err().contains("after --"));
    assert!(parse_run(&["a", "b", "--", "x"]).unwrap_err().contains("run: unexpected argument 'b'"));
    // A value with a quote stays one word for the shell.
    let lines = env_text(&[("A".into(), Some("it's".into())), ("B".into(), None)]);
    assert_eq!(lines, "export A='it'\\''s'\nunset B\n");
    let out = Command::new("bash").arg("-c").arg(format!("{lines}printf %s \"$A\"")).output().unwrap();
    assert_eq!(String::from_utf8_lossy(&out.stdout), "it's");
}

// A process with the command line of a ROS 2 daemon of `domain` and `env`, once it runs.
fn ros2_daemon(domain: &str, env: &[(&str, &str)]) -> std::process::Child {
    let mut child = Command::new("/bin/sh")
        .args(["-c", "echo ready; read x; exit 0", "ros2cli.daemon.daemonize", "--ros-domain-id", domain])
        .env_clear()
        .envs(env.iter().copied())
        .stdin(std::process::Stdio::piped())
        .stdout(std::process::Stdio::piped())
        .spawn()
        .unwrap();
    let mut line = String::new();
    std::io::BufRead::read_line(&mut std::io::BufReader::new(child.stdout.take().unwrap()), &mut line).unwrap();
    assert_eq!(line, "ready\n");
    child
}

#[test]
fn a_ros2_daemon_that_sees_another_router_is_ended_before_and_after() {
    let home = Home::new("daemon", "216 tcp/10.0.0.2:7447 tb\n", false);
    let robot = "connect/endpoints=[\"tcp/10.0.0.2:7447\"];mode=\"client\"";
    let sees_robot =
        [("ROS_DOMAIN_ID", "216"), ("RMW_IMPLEMENTATION", "rmw_zenoh_cpp"), ("ZENOH_CONFIG_OVERRIDE", robot)];
    // Started from another terminal: it would answer ros2 topic list for no robot.
    let mut stale = ros2_daemon("216", &[("ROS_DOMAIN_ID", "216"), ("RMW_IMPLEMENTATION", "rmw_zenoh_cpp")]);
    let out = home.crom(&["run", "tb", "--", "true"]);
    assert!(out.status.success(), "{}", text(&out));
    assert!(text(&out).contains("stopped the ROS 2 daemon that saw another router"), "{}", text(&out));
    assert_eq!(std::os::unix::process::ExitStatusExt::signal(&stale.wait().unwrap()), Some(15));
    // One that sees the robot is kept while the command runs, and ended after it: this
    // terminal (domain 210, no robot) would ask it next.
    let mut seeing = ros2_daemon("216", &sees_robot);
    let out = home.crom(&["run", "tb", "--", "sh", "-c", "kill -0 $0 && echo kept", &seeing.id().to_string()]);
    assert!(out.status.success() && String::from_utf8_lossy(&out.stdout) == "kept\n", "{}", text(&out));
    assert!(!text(&out).contains("stopped"), "{}", text(&out));
    assert_eq!(std::os::unix::process::ExitStatusExt::signal(&seeing.wait().unwrap()), Some(15));
}
