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
use std::time::Duration;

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
    let mut input = listener.connect_in_bytes("/chatter", "test_msgs/msg/Text", Options::default()).unwrap();
    out.set(&text("hi")).unwrap();
    assert!(input.updated().unwrap());
    let mut p = Picture::take(&domain, "robot-b").unwrap();
    p.cycles.push(StatusInfo {
        stuck: None,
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

// What the daemon here sees of the robot on the network: its two components, grey boxes.
fn seen_from_here(view: &mut View) {
    use crom_core::graph::{GraphEntry, GraphKind, GraphSnapshot};
    let entry = |node: &str, kind: GraphKind| GraphEntry {
        kind,
        host: "robot-b".into(),
        session: "robot-session".into(),
        node: node.into(),
        name: "/chatter".into(),
        ros_type: "test_msgs/msg/Text".into(),
    };
    view.outside = Some(GraphSnapshot {
        daemon_pid: std::process::id(),
        host: "here".into(),
        entries: vec![entry("/talker", GraphKind::Publisher), entry("/listener", GraphKind::Subscription)],
    });
}

#[test]
fn the_live_map_shows_the_components_of_another_machine_with_their_health_and_links() {
    use crom_cli::livegraph::model::{model, BoxKind, Health};
    let here = dir("live");
    let mut view = View::take(&Domain::with_dir(13, &here.0).unwrap()).unwrap();
    seen_from_here(&mut view);
    // Without what the robot told: nothing of it, since nothing here is joined to it.
    let unseen = model(None, &view, false);
    assert!(unseen.boxes.iter().all(|b| !b.id.contains("robot-b")), "{unseen:?}");

    view.machines.push(View::of_picture(robot()));
    let map = model(None, &view, false);
    // One box per component, the same the daemon names, now with its own figures.
    for name in ["/talker", "/listener"] {
        let boxes: Vec<_> = map.boxes.iter().filter(|b| b.id.starts_with(name)).collect();
        assert_eq!(boxes.len(), 1, "{name}: {boxes:?}");
        let b = boxes[0];
        assert_eq!(b.id, format!("{name} [crom@robot-b]"));
        assert_eq!(b.kind, BoxKind::OtherCrom);
        assert_ne!(b.health, Health::Outside, "{b:?}");
        assert!(b.lines[1].ends_with("@robot-b"), "{b:?}");
        assert!(b.detail[0].contains("(on robot-b)"), "{b:?}");
    }
    // The connection the robot has inside, by its shared memory.
    assert!(
        map.links
            .iter()
            .any(|l| l.name == "/chatter" && l.from == "/talker [crom@robot-b]" && l.to == "/listener [crom@robot-b]"),
        "{:?}",
        map.links
    );
    // Nothing of the robot is said twice, and no "nobody" comes from its side.
    assert!(map.boxes.iter().all(|b| b.kind != BoxKind::Nobody), "{:?}", map.boxes);
}

#[test]
fn in_the_live_map_a_component_dead_on_its_machine_is_dead_though_its_pid_lives_here() {
    use crom_cli::livegraph::model::{model, Health};
    let here = dir("live-dead");
    let mut view = View::take(&Domain::with_dir(13, &here.0).unwrap()).unwrap();
    seen_from_here(&mut view);
    let mut p = robot();
    p.alive.remove(&std::process::id());
    view.machines.push(View::of_picture(p));
    let map = model(None, &view, false);
    let listener = map.boxes.iter().find(|b| b.id == "/listener [crom@robot-b]").unwrap_or_else(|| panic!("{map:?}"));
    assert_eq!(listener.health, Health::Bad, "{listener:?}");
    assert!(listener.lines[1].starts_with("dead"), "{listener:?}");
}

fn silent(host: &str, gone_for: Option<Duration>) -> crom::remote::Silent {
    crom::remote::Silent { host: host.into(), gone_for }
}

#[test]
fn a_machine_that_tells_nothing_is_said_in_every_command_with_why() {
    let here = dir("silent");
    let mut view = View::take(&Domain::with_dir(13, &here.0).unwrap()).unwrap();
    view.machines.push(View::of_picture(robot()));
    view.silent = vec![silent("robot-c", None), silent("robot-d", Some(Duration::from_secs(150)))];
    let c = "crom@robot-c: no answer (it did not answer within 1 s)";
    let d = "crom@robot-d: no answer (its daemon left the network 2.5 min ago)";
    for (what, text) in [
        ("ps", monitor::ps(&view)),
        ("top", monitor::top(None, &view)),
        ("graph", monitor::graph(&view, false)),
        ("why", monitor::why(&view, "/chatter")),
    ] {
        assert!(text.contains(c) && text.contains(d), "{what}: {text}");
    }
    // The ones that answered are shown as before.
    assert!(monitor::ps(&view).lines().any(|l| l.starts_with("/talker") && l.contains("crom@robot-b")));
    // Graphviz has no room for words: only the graph.
    assert!(!monitor::graph(&view, true).contains("no answer"));
    // JSON: a field, with how long ago it left in seconds.
    let ps = monitor::ps_json(&view);
    assert!(ps.contains(r#""silent":[{"host":"robot-c","gone_for":null"#), "{ps}");
    assert!(ps.contains(r#"{"host":"robot-d","gone_for":150,"#), "{ps}");
    assert!(monitor::top_json(None, &view).contains(r#""host":"robot-c""#));
    // Nothing silent, nothing said.
    view.silent.clear();
    assert!(!monitor::ps(&view).contains("no answer"));
    assert!(monitor::ps_json(&view).contains(r#""silent":[]"#));
}

#[test]
fn the_live_map_keeps_what_a_silent_machine_said_last_grey_and_forgets_it_when_it_answers() {
    use crom_cli::livegraph::model::{model, Health};
    use crom_cli::livegraph::Machines;
    let mut known = Machines::default();
    // Silent before it ever answered: nothing to draw, only said.
    known.update(crom::remote::Machines { pictures: Vec::new(), silent: vec![silent("robot-b", None)] });
    assert!(known.views.is_empty());
    assert_eq!(known.silent.len(), 1);
    // It answers: its view, unmarked.
    known.update(crom::remote::Machines { pictures: vec![robot()], silent: Vec::new() });
    assert_eq!(known.views.len(), 1);
    assert!(known.views[0].no_answer.is_none());
    assert!(known.silent.is_empty());
    // It stops: the last view stays, marked with why.
    known.update(crom::remote::Machines {
        pictures: Vec::new(),
        silent: vec![silent("robot-b", Some(Duration::from_secs(3)))],
    });
    assert_eq!(known.views.len(), 1);
    assert_eq!(known.views[0].no_answer.as_deref(), Some("its daemon left the network 3 s ago"));

    let here = dir("live-silent");
    let mut view = View::take(&Domain::with_dir(13, &here.0).unwrap()).unwrap();
    seen_from_here(&mut view);
    view.machines = known.views.clone();
    view.silent = known.silent.clone();
    let map = model(None, &view, false);
    for name in ["/talker [crom@robot-b]", "/listener [crom@robot-b]"] {
        let b = map.boxes.iter().find(|b| b.id == name).unwrap_or_else(|| panic!("{name}: {map:?}"));
        assert_eq!(b.health, Health::Outside, "{b:?}");
        assert_eq!(b.lines[1], "no answer @robot-b", "{b:?}");
        assert!(b.detail.iter().any(|l| l.contains("what it said last")), "{b:?}");
    }
    let inside = map.links.iter().find(|l| l.from == "/talker [crom@robot-b]").unwrap_or_else(|| panic!("{map:?}"));
    assert_eq!(inside.health, Health::Outside);
    assert_eq!(map.silent.len(), 1);
    // A silent machine never seen before does not get boxes, and the mark goes when it
    // answers again.
    known.update(crom::remote::Machines { pictures: vec![robot()], silent: vec![silent("robot-z", None)] });
    assert_eq!(known.views.len(), 1);
    assert!(known.views[0].no_answer.is_none());
    assert_eq!(known.silent[0].host, "robot-z");
}

#[test]
fn the_life_cycle_of_a_component_of_another_machine_is_seen_as_one_of_this_one() {
    let here = dir("lifecycle");
    let mut view = View::take(&Domain::with_dir(13, &here.0).unwrap()).unwrap();
    view.machines.push(View::of_picture(robot()));
    // Found by its name alone, or with its machine; said with where it runs.
    let state = |view: &View, asked: &str| monitor::lifecycle_where(view, asked);
    assert_eq!(state(&view, "/talker").unwrap().1, "crom@robot-b");
    assert_eq!(state(&view, "talker").unwrap(), state(&view, "robot-b:/talker").unwrap());
    assert_eq!(state(&view, "crom@robot-b:/talker").unwrap().1, "crom@robot-b");
    // On a machine it is not on, or a name nobody has: said.
    assert!(state(&view, "robot-c:/talker").unwrap_err().contains("on robot-c"));
    assert!(state(&view, "/ghost").unwrap_err().contains("no component called '/ghost'"));
    assert!(state(&view, "robot-b:bad name").is_err());
    // Two machines with the same name: which one must be said.
    view.machines.push(View::of_picture({
        let mut p = robot();
        p.host = "robot-c".into();
        p
    }));
    let e = state(&view, "/talker").unwrap_err();
    assert!(e.contains("2 components called '/talker'") && e.contains("machine:/talker"), "{e}");
    assert_eq!(state(&view, "robot-c:/talker").unwrap().1, "crom@robot-c");
    // The list says them all, each with its machine.
    let list = monitor::lifecycle_list(&view);
    assert!(list.starts_with("COMPONENT") && list.contains("WHERE"), "{list}");
    assert_eq!(list.lines().filter(|l| l.starts_with("/talker")).count(), 2, "{list}");
}
