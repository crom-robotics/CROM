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

//! The ROS 2 daemons that see another router are ended, and only those (D-97).

use crom_core::routers::retire_ros2_daemons;
use std::process::{Child, Command, Stdio};

// A process with the command line of a ROS 2 daemon of `domain` and `env`: a shell that
// waits on its input, so that it runs nothing else and leaves nothing when ended.
fn daemon(domain: u32, env: &[(&str, &str)], name: &str) -> Child {
    let domain = domain.to_string();
    Command::new("/bin/sh")
        .args(["-c", "echo ready; read x; exit 0", name, "--ros-domain-id", &domain])
        .env_clear()
        .envs(env.iter().copied())
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap()
}

// Once it said ready, its command line and environment are those given.
fn ready(child: &mut Child) {
    let mut line = String::new();
    std::io::BufRead::read_line(&mut std::io::BufReader::new(child.stdout.take().unwrap()), &mut line).unwrap();
    assert_eq!(line, "ready\n");
}

#[test]
fn only_the_daemons_of_the_domain_that_see_otherwise_are_ended() {
    // A domain no ROS 2 daemon of the user has: never one of the machine's.
    let domain = 150 + std::process::id() % 50;
    let robot = "connect/endpoints=[\"tls/192.168.1.56:7447\"];mode=\"client\"";
    let wanted = vec![
        ("ROS_DOMAIN_ID".to_string(), Some(domain.to_string())),
        ("ZENOH_CONFIG_OVERRIDE".to_string(), Some(robot.to_string())),
    ];
    let d = domain.to_string();
    let daemon_word = "ros2cli.daemon.daemonize";
    let mut stale = daemon(domain, &[("ROS_DOMAIN_ID", &d)], daemon_word);
    let mut seeing = daemon(domain, &[("ROS_DOMAIN_ID", &d), ("ZENOH_CONFIG_OVERRIDE", robot)], daemon_word);
    let mut elsewhere = daemon(domain + 1, &[], daemon_word);
    let mut not_one = daemon(domain, &[], "a-shell");
    for child in [&mut stale, &mut seeing, &mut elsewhere, &mut not_one] {
        ready(child);
    }
    assert_eq!(retire_ros2_daemons(domain, &wanted), 1);
    let status = stale.wait().unwrap();
    assert_eq!(std::os::unix::process::ExitStatusExt::signal(&status), Some(15));
    // The others run on; a second time there is nothing to end.
    for child in [&mut seeing, &mut elsewhere, &mut not_one] {
        assert!(child.try_wait().unwrap().is_none());
    }
    assert_eq!(retire_ros2_daemons(domain, &wanted), 0);
    for mut child in [seeing, elsewhere, not_one] {
        drop(child.stdin.take());
        assert!(child.wait().unwrap().success());
    }
}
