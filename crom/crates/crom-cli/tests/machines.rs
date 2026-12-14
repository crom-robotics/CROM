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

//! Another machine, as the tools show it from what its daemon told (D-95).

use crom::picture::Picture;
use crom::{Component, Domain, Options};
use crom_cli::monitor::{self, View};
use crom_idl::MemorySource;
use crom_shm::{CycleStatus, StatusInfo};
use std::path::PathBuf;

struct Dir(PathBuf);

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn dir(name: &str) -> Dir {
    // Each its own: the tests run at once, and one must not remove what another uses.
    static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let d = PathBuf::from(format!("/dev/shm/crom-cli-machines-{}-{name}-{n}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    Dir(d)
}

fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    s.insert("test_msgs/msg/Text", "string data");
    s
}

fn text(data: &str) -> Vec<u8> {
    let mut out = crom::cdr::HEADER_LE.to_vec();
    out.extend_from_slice(&(data.len() as u32 + 1).to_le_bytes());
    out.extend_from_slice(data.as_bytes());
    out.push(0);
    out
}

// What a robot told: a talker that runs cycles and a listener, on /chatter.
fn robot() -> Picture {
    let d = dir("robot");
    let domain = Domain::with_dir(13, &d.0).unwrap();
    let mut talker = Component::builder("talker").domain(domain.clone()).interfaces(interfaces()).build().unwrap();
    let mut listener = Component::builder("listener").domain(domain.clone()).interfaces(interfaces()).build().unwrap();
    let mut out = talker.connect_out_bytes("/chatter", "test_msgs/msg/Text", Options::default()).unwrap();
    let mut input = listener.connect_bytes("/chatter", "test_msgs/msg/Text", Options::default()).unwrap();
    out.set(&text("hi")).unwrap();
    assert!(input.updated().unwrap());
    let mut p = Picture::take(&domain, "robot-b").unwrap();
    p.cycles.push(StatusInfo {
        name: "/talker".into(),
        pid: std::process::id(),
        alive: true,
        status: CycleStatus { period_ns: 100_000_000, steps: 42, ..CycleStatus::default() },
        cause: String::new(),
        role: "drives the life cycle".into(),
    });
    // It travels as text.
    Picture::decode(&p.encode()).unwrap()
}

#[test]
fn another_machine_is_shown_as_this_one_is_with_its_machine() {
    let here = dir("here");
    let mut view = View::take(&Domain::with_dir(13, &here.0).unwrap()).unwrap();
    view.machines.push(View::of_picture(robot()));

    let ps = monitor::ps(&view);
    let talker = ps.lines().find(|l| l.starts_with("/talker")).unwrap_or_else(|| panic!("{ps}"));
    assert!(talker.contains("crom@robot-b") && talker.contains("10 Hz, 42 steps"), "{talker}");
    assert!(talker.contains("[drives the life cycle]"), "{talker}");
    let listener = ps.lines().find(|l| l.starts_with("/listener")).unwrap_or_else(|| panic!("{ps}"));
    assert!(listener.contains("crom@robot-b") && listener.contains("alive"), "{listener}");

    // The graph: who reads whom there, named by its machine.
    let graph = monitor::graph(&view, false);
    assert!(graph.contains("robot-b:/talker") && graph.contains("robot-b:/listener"), "{graph}");
    assert!(graph.lines().any(|l| l.contains("/chatter") && l.contains("shm")), "{graph}");

    // Why: what the robot says of its own topic.
    let why = monitor::why(&view, "/chatter");
    assert!(why.contains("on crom@robot-b:"), "{why}");
}

#[test]
fn a_process_is_alive_where_it_runs_not_here() {
    let mut p = robot();
    let pid = std::process::id();
    // Dead there, though a process with that number lives here.
    p.alive.remove(&pid);
    let view = View::of_picture(p);
    assert!(!view.is_alive(pid));
    let rows = monitor::nodes(&view);
    assert!(rows.iter().filter(|r| r.node == "/listener").all(|r| !r.alive), "{rows:?}");
}

#[test]
fn the_topics_of_another_machine_have_their_own_table() {
    let here = dir("top");
    let mut view = View::take(&Domain::with_dir(13, &here.0).unwrap()).unwrap();
    view.machines.push(View::of_picture(robot()));
    let top = monitor::top(None, &view);
    let (_, theirs) = top.split_once("on crom@robot-b:").unwrap_or_else(|| panic!("{top}"));
    let chatter = theirs.lines().find(|l| l.starts_with("/chatter")).unwrap_or_else(|| panic!("{top}"));
    assert!(chatter.contains("test_msgs/msg/Text"), "{chatter}");
}
