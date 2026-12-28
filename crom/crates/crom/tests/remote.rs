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

//! Rewiring components while they run, from outside (`crom::remote`): every kind of port,
//! with and without cycles, all or nothing, waiting for data, and every way it can fail.

use crom::remote::{self, Remapped};
use crom::{Component, Domain, Error, Message, MessageError, Options, Schedule};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

const WAIT: Duration = Duration::from_secs(5);

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-remote-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(7, &self.dir).unwrap()
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        Component::builder(name).domain(self.domain()).interfaces(interfaces()).build().unwrap()
    }

    fn with_args(&self, name: &str, args: &[&str]) -> Component<MemorySource> {
        Component::builder(name)
            .domain(self.domain())
            .interfaces(interfaces())
            .arguments(args.iter().copied())
            .build()
            .unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    s.insert("test_msgs/msg/Text", "string data").insert("test_msgs/msg/Number", "int64 n");
    s
}

#[derive(Debug, Clone, PartialEq)]
struct Text(String);

impl Message for Text {
    const TYPE: &'static str = "test_msgs/msg/Text";

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        out.extend_from_slice(&crom::cdr::HEADER_LE);
        out.extend_from_slice(&(self.0.len() as u32 + 1).to_le_bytes());
        out.extend_from_slice(self.0.as_bytes());
        out.push(0);
        Ok(())
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        let len = bytes.get(4..8).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize);
        match len.and_then(|l| bytes.get(8..8 + l.checked_sub(1)?)) {
            Some(text) => Ok(Text(String::from_utf8(text.to_vec()).map_err(|e| MessageError(e.to_string()))?)),
            None => Err(MessageError("truncated string".into())),
        }
    }
}

fn text(s: &str) -> Text {
    Text(s.to_string())
}

// What `remote::ports` says of `node`: (output, declared, current).
fn ports_of(t: &TestDomain, node: &str) -> Vec<(bool, String, String)> {
    remote::ports(&t.domain())
        .into_iter()
        .filter(|c| c.node == node)
        .flat_map(|c| c.ports)
        .map(|p| (p.kind == remote::PortKind::Output, p.declared, p.current))
        .collect()
}

fn port(output: bool, declared: &str, current: &str) -> (bool, String, String) {
    (output, declared.to_string(), current.to_string())
}

// Keeps calling `f` (the program using its ports) in another thread until told to stop.
struct Busy {
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Busy {
    fn run(mut f: impl FnMut() + Send + 'static) -> Busy {
        let stop = Arc::new(AtomicBool::new(false));
        let s = stop.clone();
        let thread = std::thread::spawn(move || {
            while !s.load(Ordering::SeqCst) {
                f();
                std::thread::sleep(Duration::from_millis(1));
            }
        });
        Busy { stop, thread: Some(thread) }
    }
}

impl Drop for Busy {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

fn wait_for(what: &str, mut f: impl FnMut() -> bool) {
    let start = Instant::now();
    while !f() {
        assert!(start.elapsed() < WAIT, "{what}");
        std::thread::sleep(Duration::from_millis(2));
    }
}

#[test]
fn the_ports_of_every_component_are_seen_as_declared_and_as_they_point_now() {
    let t = TestDomain::new();
    let mut c = t.with_args("fusion", &["p", "--ros-args", "-r", "scan:=/front/scan"]);
    let mut scan = c.connect_in::<Text>("scan").unwrap();
    let _odom = c.connect_out::<Text>("/odom").unwrap();
    let mut other = t.component("other");
    let _x = other.connect_out_bytes("/x", "test_msgs/msg/Text", Options::default()).unwrap();
    // Declared with the name its command line gave it.
    assert_eq!(ports_of(&t, "/fusion"), [port(false, "/front/scan", "/front/scan"), port(true, "/odom", "/odom")]);
    // Moved by its own code: seen.
    scan.remap("/back/scan").unwrap();
    assert_eq!(ports_of(&t, "/fusion")[0], port(false, "/front/scan", "/back/scan"));
    let all = remote::ports(&t.domain());
    assert_eq!(all.iter().map(|c| c.node.as_str()).collect::<Vec<_>>(), ["/fusion", "/other"]);
    assert!(all.iter().all(|c| c.pid == std::process::id()));
    let types: Vec<&str> = all[0].ports.iter().map(|p| p.ros_type.as_str()).collect();
    assert_eq!(types, ["test_msgs/msg/Text", "test_msgs/msg/Text"]);
    // What ROS 2 gives every node is not a port of it: parameters, /rosout.
    assert!(all.iter().flat_map(|c| &c.ports).all(|p| !p.declared.contains("parameter") && p.declared != "/rosout"));
    // A port that goes is no longer there; a component that goes, neither.
    drop(scan);
    assert_eq!(ports_of(&t, "/fusion"), [port(true, "/odom", "/odom")]);
    drop(_odom);
    drop(c);
    assert!(ports_of(&t, "/fusion").is_empty());
}

#[test]
fn an_input_of_a_program_with_its_own_loop_is_pointed_elsewhere_and_hears_the_new_topic() {
    let t = TestDomain::new();
    let mut talkers = t.component("talkers");
    let mut a = talkers.connect_out::<Text>("/a").unwrap();
    let mut b = talkers.connect_out::<Text>("/b").unwrap();
    a.set(&text("from a")).unwrap();
    b.set(&text("from b")).unwrap();
    let mut listener = t.component("listener");
    let heard = Arc::new(std::sync::Mutex::new(String::new()));
    let h = heard.clone();
    let mut input = listener.connect_in::<Text>("/a").unwrap();
    let busy = Busy::run(move || {
        if let Ok(Some(v)) = input.get() {
            *h.lock().unwrap() = v.0.clone();
        }
    });
    wait_for("hears /a", || *heard.lock().unwrap() == "from a");
    let done = remote::remap(&t.domain(), "/listener", &[("/a", "/b")], None, WAIT).unwrap();
    assert_eq!(
        done,
        [Remapped { port: "/a".into(), kind: remote::PortKind::Input, before: "/a".into(), now: "/b".into() }]
    );
    // What the old topic gave is forgotten; the new one is heard.
    b.set(&text("from b again")).unwrap();
    wait_for("hears /b", || heard.lock().unwrap().starts_with("from b"));
    a.set(&text("from a, unheard")).unwrap();
    std::thread::sleep(Duration::from_millis(50));
    assert!(heard.lock().unwrap().starts_with("from b"));
    assert_eq!(ports_of(&t, "/listener"), [port(false, "/a", "/b")]);
    // By the name it points at now, too; and back where it was declared.
    remote::remap(&t.domain(), "listener", &[("/b", "/c")], None, WAIT).unwrap();
    assert_eq!(ports_of(&t, "/listener"), [port(false, "/a", "/c")]);
    let done = remote::reset(&t.domain(), "/listener", WAIT).unwrap();
    assert_eq!(done[0].now, "/a");
    assert_eq!(ports_of(&t, "/listener"), [port(false, "/a", "/a")]);
    // Nothing to put back: nothing asked.
    assert!(remote::reset(&t.domain(), "/listener", WAIT).unwrap().is_empty());
    drop(busy);
}

#[test]
fn an_output_moves_and_its_readers_follow_the_names() {
    let t = TestDomain::new();
    let mut writer = t.component("writer");
    let mut out = writer.connect_out_bytes("/old", "test_msgs/msg/Text", Options::default()).unwrap();
    let mut reader = t.component("reader");
    let mut on_new = reader.connect_in::<Text>("/new").unwrap();
    let busy = Busy::run(move || {
        let _ = out.set(&{
            let mut v = Vec::new();
            text("moved").encode(&mut v).unwrap();
            v
        });
    });
    remote::remap(&t.domain(), "/writer", &[("/old", "/new")], None, WAIT).unwrap();
    wait_for("the reader of /new hears it", || on_new.get().unwrap().is_some_and(|v| v.0 == "moved"));
    assert_eq!(ports_of(&t, "/writer"), [port(true, "/old", "/new")]);
    drop(busy);
}

#[test]
fn a_component_with_cycles_switches_between_two_cycles_never_inside_a_step() {
    let t = TestDomain::new();
    let mut talkers = t.component("talkers");
    let mut a = talkers.connect_out::<Text>("/a").unwrap();
    let mut b = talkers.connect_out::<Text>("/b").unwrap();
    a.set(&text("a")).unwrap();
    b.set(&text("b")).unwrap();
    let domain = t.domain();
    let switched = Arc::new(AtomicBool::new(false));
    let s = switched.clone();
    let runner = std::thread::spawn(move || {
        let mut c = Component::builder("cycler").domain(domain).interfaces(interfaces()).build().unwrap();
        let mut input = c.connect_in::<Text>("/a").unwrap();
        let mut out = c.connect_out::<Text>("/echo").unwrap();
        let schedule = Schedule::hz(200.0).handle_signals(false);
        c.run(schedule, (&mut input, &mut out), |ctx, (input, out)| {
            // The topic and the value it gave stay the same through a whole step.
            let before = input.topic().to_string();
            let value = input.get()?.cloned();
            std::thread::sleep(Duration::from_millis(3));
            assert_eq!(input.topic(), before, "switched inside a step");
            assert_eq!(input.get()?.cloned(), value);
            if let Some(v) = value {
                out.set(&v)?;
                if v.0 == "b" && out.topic() == "/echo2" {
                    s.store(true, Ordering::SeqCst);
                    ctx.stop();
                }
            }
            Ok(())
        })
        .unwrap();
    });
    wait_for("the component runs", || ports_of(&t, "/cycler").len() == 2);
    // Two ports at once: its input and its output.
    let done = remote::remap(&t.domain(), "/cycler", &[("/a", "/b"), ("/echo", "/echo2")], None, WAIT).unwrap();
    assert_eq!(done.len(), 2);
    runner.join().unwrap();
    assert!(switched.load(Ordering::SeqCst));
}

#[test]
fn the_ports_of_an_activity_are_pointed_elsewhere_while_it_runs_never_inside_a_step() {
    // The same for an activity (D-87) run with crom::run: its ports are its own, and a remap
    // from outside lands between two of its steps.
    let t = TestDomain::new();
    let mut talkers = t.component("talkers");
    let mut a = talkers.connect_out::<Text>("/a").unwrap();
    let mut b = talkers.connect_out::<Text>("/b").unwrap();
    a.set(&text("a")).unwrap();
    b.set(&text("b")).unwrap();
    let domain = t.domain();
    let switched = Arc::new(AtomicBool::new(false));
    let s = switched.clone();
    let runner = std::thread::spawn(move || {
        let mut c = Component::builder("doer").domain(domain).interfaces(interfaces()).build().unwrap();
        let input = c.connect_in::<Text>("/a").unwrap();
        let out = c.connect_out::<Text>("/echo").unwrap();
        let mut work = c.activity("work", Schedule::hz(200.0).handle_signals(false)).unwrap();
        work.step((input, out), move |ctx, (input, out)| {
            let before = input.topic().to_string();
            let value = input.get()?.cloned();
            std::thread::sleep(Duration::from_millis(3));
            assert_eq!(input.topic(), before, "switched inside a step");
            if let Some(v) = value {
                out.set(&v)?;
                if v.0 == "b" && out.topic() == "/echo2" {
                    s.store(true, Ordering::SeqCst);
                    ctx.stop();
                }
            }
            Ok(())
        })
        .unwrap();
        crom::run(&[&c], vec![work], vec![]).map(|r| r.activities).unwrap();
    });
    wait_for("the activity runs", || ports_of(&t, "/doer").len() == 2);
    let done = remote::remap(&t.domain(), "/doer", &[("/a", "/b"), ("/echo", "/echo2")], None, WAIT).unwrap();
    assert_eq!(done.len(), 2);
    runner.join().unwrap();
    assert!(switched.load(Ordering::SeqCst));
}

#[test]
fn all_or_nothing_a_rule_that_cannot_be_done_undoes_the_others() {
    let t = TestDomain::new();
    let mut other = t.component("other");
    let _number = other.connect_out_bytes("/number", "test_msgs/msg/Number", Options::default()).unwrap();
    let mut c = t.component("two");
    let mut used = c.connect_in::<Text>("/used").unwrap();
    let _idle = c.connect_in::<Text>("/idle").unwrap();
    let busy = Busy::run(move || {
        let _ = used.get();
    });
    // Refused before anything is asked: another type, a port it does not have, a name
    // that is none, the same port twice.
    for (rules, part) in [
        (
            vec![("/used", "/fine"), ("/idle", "/number")],
            "/number carries test_msgs/msg/Number, and /idle is test_msgs/msg/Text",
        ),
        (vec![("/nothing", "/x")], "/two has no port /nothing (it has: /used, /idle)"),
        (vec![("/used", "bad name")], "'bad name' is not a name"),
        (vec![("/used", "/x"), ("used", "/y")], "/used is in two rules"),
    ] {
        let e = remote::remap(&t.domain(), "/two", &rules, None, WAIT).unwrap_err().to_string();
        assert!(e.starts_with("remapping: nothing changed: ") && e.contains(part), "{e}");
    }
    assert_eq!(ports_of(&t, "/two"), [port(false, "/used", "/used"), port(false, "/idle", "/idle")]);
    // A port nobody uses does not take it in time: the one that did goes back.
    let started = Instant::now();
    let e = remote::remap(
        &t.domain(),
        "/two",
        &[("/used", "/fine"), ("/idle", "/other")],
        None,
        Duration::from_millis(300),
    )
    .unwrap_err()
    .to_string();
    assert!(started.elapsed() < Duration::from_secs(3), "{:?}", started.elapsed());
    assert!(e.contains("/idle: /two did not take it in") && e.contains("the others were put back"), "{e}");
    assert_eq!(ports_of(&t, "/two"), [port(false, "/used", "/used"), port(false, "/idle", "/idle")]);
    drop(busy);
    // Asked and given up on: when the port is used at last, it does not switch.
    let _ = remote::remap(&t.domain(), "/two", &[("/idle", "/late")], None, Duration::from_millis(50));
    let mut idle = _idle;
    let _ = idle.get();
    assert_eq!(idle.topic(), "/idle");
    assert_eq!(ports_of(&t, "/two"), [port(false, "/idle", "/idle")]);
}

#[test]
fn a_check_says_what_a_remap_would_do_and_changes_nothing() {
    let t = TestDomain::new();
    let mut other = t.component("other");
    let _number = other.connect_out_bytes("/number", "test_msgs/msg/Number", Options::default()).unwrap();
    let mut c = t.component("two");
    let _used = c.connect_in::<Text>("/used").unwrap();
    let _idle = c.connect_in::<Text>("/idle").unwrap();
    // What would be done, port by port, as remap would say it once done.
    let would = remote::check(&t.domain(), "/two", &[("/used", "/fine"), ("idle", "/other")], None, WAIT).unwrap();
    assert_eq!(
        would,
        [
            Remapped {
                port: "/used".into(),
                kind: remote::PortKind::Input,
                before: "/used".into(),
                now: "/fine".into()
            },
            Remapped {
                port: "/idle".into(),
                kind: remote::PortKind::Input,
                before: "/idle".into(),
                now: "/other".into()
            },
        ]
    );
    // Nothing asked of the component: nothing moved, though nothing reads its ports.
    assert_eq!(ports_of(&t, "/two"), [port(false, "/used", "/used"), port(false, "/idle", "/idle")]);
    // The same refusals as remap, before anything: said as what would not be done.
    for (rules, part) in [
        (vec![("/idle", "/number")], "/number carries test_msgs/msg/Number, and /idle is test_msgs/msg/Text"),
        (vec![("/nothing", "/x")], "/two has no port /nothing (it has: /used, /idle)"),
        (vec![("/used", "bad name")], "'bad name' is not a name"),
        (vec![("/used", "/x"), ("used", "/y")], "/used is in two rules"),
    ] {
        let e = remote::check(&t.domain(), "/two", &rules, None, WAIT).unwrap_err().to_string();
        assert!(e.starts_with("remapping: it would not be done: ") && e.contains(part), "{e}");
    }
    // No rules: nothing would be done. Nobody of that name: said as remap says it.
    assert!(remote::check(&t.domain(), "/two", &[], None, WAIT).unwrap().is_empty());
    let e = remote::check(&t.domain(), "/nobody", &[("/a", "/b")], None, WAIT).unwrap_err().to_string();
    assert_eq!(e, "remapping: no component called /nobody runs here, and no cromd here looks on other machines");
    // A check is not in the record of who did what: it changed nothing.
    assert!(
        crom::audit::entries(&t.domain()).iter().all(|e| e.op != "remap"),
        "{:?}",
        crom::audit::entries(&t.domain())
    );
}

#[test]
fn an_input_can_wait_for_data_on_its_new_topic_before_it_switches() {
    let t = TestDomain::new();
    let mut talkers = t.component("talkers");
    let mut a = talkers.connect_out::<Text>("/a").unwrap();
    a.set(&text("a")).unwrap();
    let mut listener = t.component("listener");
    let mut input = listener.connect_in::<Text>("/a").unwrap();
    let last = Arc::new(std::sync::Mutex::new(String::new()));
    let l = last.clone();
    let busy = Busy::run(move || {
        if let Ok(Some(v)) = input.get() {
            *l.lock().unwrap() = v.0.clone();
        }
    });
    wait_for("hears /a", || *last.lock().unwrap() == "a");
    // No data on /backup in time: nothing changes, and it says so.
    let e = remote::remap(&t.domain(), "/listener", &[("/a", "/backup")], Some(Duration::from_millis(200)), WAIT)
        .unwrap_err()
        .to_string();
    assert!(e.contains("no data on /backup in time: it still reads /a"), "{e}");
    assert_eq!(ports_of(&t, "/listener"), [port(false, "/a", "/a")]);
    // Data comes while it waits: it switches then, never left without a value.
    let mut backup_writer = t.component("backup");
    let mut backup = backup_writer.connect_out::<Text>("/backup").unwrap();
    let feeder = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(300));
        backup.set(&text("backup")).unwrap();
        backup
    });
    let started = Instant::now();
    remote::remap(&t.domain(), "/listener", &[("/a", "/backup")], Some(Duration::from_secs(3)), WAIT).unwrap();
    assert!(started.elapsed() >= Duration::from_millis(250), "{:?}", started.elapsed());
    wait_for("hears /backup", || *last.lock().unwrap() == "backup");
    let _backup = feeder.join().unwrap();
    drop(busy);
}

#[test]
fn what_cannot_be_rewired_is_said() {
    let t = TestDomain::new();
    let e = remote::remap(&t.domain(), "/nobody", &[("/a", "/b")], None, WAIT).unwrap_err().to_string();
    assert_eq!(e, "remapping: no component called /nobody runs here, and no cromd here looks on other machines");
    assert!(matches!(remote::remap(&t.domain(), "bad name", &[], None, WAIT), Err(Error::Name(_))));
    assert!(remote::reset(&t.domain(), "/nobody", WAIT).is_err());
    let c = t.component("alone");
    // Nothing asked: nothing to do.
    assert!(remote::remap(&t.domain(), "/alone", &[], None, WAIT).unwrap().is_empty());
    drop(c);
    // Pages of processes that are gone are not components.
    assert!(remote::ports(&t.domain()).is_empty());
}

#[test]
fn rules_for_several_ports_of_a_cycle_land_in_the_same_cycle_however_they_arrive() {
    let t = TestDomain::new();
    let domain = t.domain();
    let mixed = Arc::new(AtomicU32::new(0));
    let steps = Arc::new(AtomicU32::new(0));
    // Steps that saw both ports on a, and both on b.
    let (on_a, on_b) = (Arc::new(AtomicU32::new(0)), Arc::new(AtomicU32::new(0)));
    let stop = Arc::new(AtomicBool::new(false));
    let (m, n, s, sa, sb) = (mixed.clone(), steps.clone(), stop.clone(), on_a.clone(), on_b.clone());
    let runner = std::thread::spawn(move || {
        let mut c = Component::builder("pair").domain(domain).interfaces(interfaces()).build().unwrap();
        let mut one = c.connect_in::<Text>("/a1").unwrap();
        let mut two = c.connect_in::<Text>("/a2").unwrap();
        let schedule = Schedule::hz(1000.0).handle_signals(false);
        c.run(schedule, (&mut one, &mut two), |ctx, (one, two)| {
            // Both on a, or both on b: never one of each.
            let pair = (one.topic().chars().nth(1), two.topic().chars().nth(1));
            match pair {
                (Some('a'), Some('a')) => sa.fetch_add(1, Ordering::SeqCst),
                (Some('b'), Some('b')) => sb.fetch_add(1, Ordering::SeqCst),
                _ => m.fetch_add(1, Ordering::SeqCst),
            };
            n.fetch_add(1, Ordering::SeqCst);
            if s.load(Ordering::SeqCst) {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    });
    wait_for("the component runs", || ports_of(&t, "/pair").len() == 2);
    for round in 0..100 {
        let (x, y) = if round % 2 == 0 { ("/b1", "/b2") } else { ("/a1", "/a2") };
        remote::remap(&t.domain(), "/pair", &[("/a1", x), ("/a2", y)], None, WAIT).unwrap();
    }
    stop.store(true, Ordering::SeqCst);
    runner.join().unwrap();
    // Steps ran on both sides of the remaps (how many is the machine's: a remap is taken between
    // cycles, and a loaded machine runs fewer of them).
    let (a, b) = (on_a.load(Ordering::SeqCst), on_b.load(Ordering::SeqCst));
    assert!(a > 0 && b > 0, "{a} steps on a, {b} on b of {}", steps.load(Ordering::SeqCst));
    assert_eq!(mixed.load(Ordering::SeqCst), 0, "steps that saw one port moved and the other not");
}

// A component of another machine that, for a moment, looks like a ROS 2 node here (its
// machine is leaving, or its daemon was not known yet): the daemon is asked all the same.
#[test]
fn a_component_that_looks_like_a_ros_2_node_here_is_still_looked_for_on_other_machines() {
    use crom_core::graph::{GraphEntry, GraphKind, GraphSnapshot};
    use crom_shm::mailbox::Mailbox;
    let t = TestDomain::new();
    let _here = t.component("here");
    // What exists outside: /camera, announced by a session nobody knows as a daemon.
    let entry = GraphEntry {
        kind: GraphKind::Node,
        host: String::new(),
        session: "s1".into(),
        node: "/camera".into(),
        name: String::new(),
        ros_type: String::new(),
    };
    GraphSnapshot { daemon_pid: std::process::id(), host: "me".into(), entries: vec![entry] }
        .write(t.domain().shm_dir())
        .unwrap();
    // No daemon: it is what the graph says.
    let e = remote::remap(&t.domain(), "/camera", &[("/raw", "/y")], None, WAIT).unwrap_err().to_string();
    assert!(e.contains("/camera is a ROS 2 node"), "{e}");
    // A daemon that knows a CROM /camera on another machine: it is rewired there.
    let mailbox = Arc::new(Mailbox::create(&t.domain().daemon_mailbox()).unwrap());
    let answers = Arc::new(std::sync::Mutex::new(vec![
        Ok("in\t/raw\t/raw\t/y\n".to_string()),
        Err("no component called /camera runs on any machine of the domain".to_string()),
    ]));
    let (m, a) = (mailbox.clone(), answers.clone());
    let owner = std::thread::spawn(move || {
        let start = Instant::now();
        while start.elapsed() < Duration::from_secs(10) && !a.lock().unwrap().is_empty() {
            if let Some((seq, _)) = m.take() {
                match a.lock().unwrap().remove(0) {
                    Ok(text) => m.answer(seq, true, &text),
                    Err(why) => m.answer(seq, false, &why),
                }
            }
            std::thread::sleep(Duration::from_millis(1));
        }
    });
    let done = remote::remap(&t.domain(), "/camera", &[("/raw", "/y")], None, WAIT).unwrap();
    assert_eq!(done[0].now, "/y");
    // Nobody has a component of that name: then it is the ROS 2 node it looked like.
    let e = remote::remap(&t.domain(), "/camera", &[("/raw", "/y")], None, WAIT).unwrap_err().to_string();
    assert!(e.contains("/camera is a ROS 2 node"), "{e}");
    owner.join().unwrap();
}

// An input of values read outside any cycle takes a remap asked from outside when it is
// used next, and forgets what the old topic gave.
// Verifies SR-29.
#[test]
fn an_input_of_values_out_of_cycles_takes_a_remap_from_outside() {
    let t = TestDomain::new();
    let mut c = t.component("dyn");
    let mut writer = t.component("writer");
    let mut a = writer.connect_out_dyn("/a", "test_msgs/msg/Text", Options::default()).unwrap();
    a.set(&crom::Value::Struct(vec![crom::Value::String("old".into())])).unwrap();
    let mut input = c.connect_in_dyn("/a", "test_msgs/msg/Text", Options::default()).unwrap();
    assert!(input.get().unwrap().is_some());
    let seen = Arc::new(std::sync::Mutex::new(String::new()));
    let s = seen.clone();
    let busy = Busy::run(move || {
        let had = input.get().ok().flatten().is_some();
        *s.lock().unwrap() = format!("{} {had}", input.topic());
    });
    let done = remote::remap(&t.domain(), "/dyn", &[("/a", "/b")], None, WAIT).unwrap();
    assert_eq!(done[0].now, "/b");
    let start = Instant::now();
    while seen.lock().unwrap().as_str() != "/b false" {
        assert!(start.elapsed() < WAIT, "{}", seen.lock().unwrap());
        std::thread::sleep(Duration::from_millis(5));
    }
    drop(busy);
}

#[test]
fn an_activity_that_sleeps_until_data_comes_takes_a_remap_and_hears_its_new_topic() {
    // D-161: its thread sleeps on the data of /quiet, where nobody writes; remapped to
    // /busy, it takes it between cycles and wakes for the data there.
    let t = TestDomain::new();
    let mut listener = t.component("sleeper");
    let quiet = listener.connect_in::<Text>("/quiet").unwrap();
    let heard = Arc::new(std::sync::Mutex::new(Vec::new()));
    let mut listen = listener.activity("listen", Schedule::on_data().handle_signals(false)).unwrap();
    let h = heard.clone();
    listen
        .step(quiet, move |ctx, quiet| {
            quiet.drain(|message, _| h.lock().unwrap().push(message.0.clone()))?;
            if h.lock().unwrap().len() >= 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    let mut writer = t.component("writer");
    let mut busy = writer.connect_out::<Text>("/busy").unwrap();
    std::thread::scope(|s| {
        // On a failed assertion its run is shut down, and the scope returns.
        let domain = t.domain();
        let _end = crom::testing::shutdown_on_panic(&domain, &["/sleeper"]);
        let listener = &listener;
        let run = s.spawn(move || crom::run(&[listener], vec![listen], vec![]));
        // Remapped while it sleeps: it answers without any data on /quiet.
        let deadline = Instant::now() + WAIT;
        loop {
            match remote::remap(&t.domain(), "/sleeper", &[("/quiet", "/busy")], None, Duration::from_secs(2)) {
                Ok(_) => break,
                Err(e) => assert!(Instant::now() < deadline, "never took the remap: {e}"),
            }
        }
        for n in 0..50 {
            busy.set(&text(&format!("on busy {n}"))).unwrap();
            std::thread::sleep(Duration::from_millis(10));
            if run.is_finished() {
                break;
            }
        }
        // It ends by itself once it heard: else a failure, not a scope that waits for ever.
        crom::testing::wait_until(|| run.is_finished(), "the run to end by itself", Duration::from_secs(10));
        run.join().unwrap().unwrap();
    });
    let heard = heard.lock().unwrap();
    assert!(heard.len() >= 3 && heard.iter().all(|m| m.starts_with("on busy")), "{heard:?}");
}

#[test]
fn a_chain_follows_the_topics_of_the_step_whose_input_moved_and_keeps_the_others() {
    // Two steps of a chain that run on the data of their inputs: /first is remapped to
    // /moved while the chain sleeps, /second stays; the first hears /moved from then on.
    let t = TestDomain::new();
    let mut pair = t.component("pair");
    let first = pair.connect_in::<Text>("/first").unwrap();
    let second = pair.connect_in::<Text>("/second").unwrap();
    let heard = Arc::new(std::sync::Mutex::new(Vec::new()));
    let mut chain = crom::Chain::new("pair", Schedule::every(Duration::from_millis(50)).handle_signals(false));
    let h = heard.clone();
    chain
        .add(&pair, first, move |ctx, first| {
            first.drain(|message, _| h.lock().unwrap().push(message.0.clone()))?;
            if h.lock().unwrap().len() >= 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap()
        .cycle("first")
        .on_new_data();
    chain.add(&pair, second, |_, second| second.drain(|_, _| {}).map(|_| ())).unwrap().cycle("second").on_new_data();
    let mut writer = t.component("writer");
    let mut moved = writer.connect_out::<Text>("/moved").unwrap();
    std::thread::scope(|s| {
        // On a failed assertion its run is shut down, and the scope returns.
        let domain = t.domain();
        let _end = crom::testing::shutdown_on_panic(&domain, &["/pair"]);
        let pair = &pair;
        let run = s.spawn(move || crom::run(&[pair], vec![], vec![chain]));
        let deadline = Instant::now() + WAIT;
        loop {
            match remote::remap(&t.domain(), "/pair", &[("/first", "/moved")], None, Duration::from_secs(2)) {
                Ok(_) => break,
                Err(e) => assert!(Instant::now() < deadline, "never took the remap: {e}"),
            }
        }
        for n in 0..100 {
            moved.set(&text(&format!("moved {n}"))).unwrap();
            std::thread::sleep(Duration::from_millis(10));
            if run.is_finished() {
                break;
            }
        }
        // It ends by itself once it heard: else a failure, not a scope that waits for ever.
        crom::testing::wait_until(|| run.is_finished(), "the run to end by itself", Duration::from_secs(10));
        run.join().unwrap().unwrap();
    });
    let heard = heard.lock().unwrap();
    assert!(heard.len() >= 3 && heard.iter().all(|m| m.starts_with("moved")), "{heard:?}");
}

#[test]
fn a_trigger_on_ports_follows_an_input_the_program_moves_and_never_owns_it() {
    // D-162: the step reads its input where it keeps it, not as a port of the stage. The
    // first message on /first wakes it and it moves the input to /moved; from then on data on
    // /moved wakes it, long before the clock of 5 s would (which bounds the test if not).
    let t = TestDomain::new();
    let mut reader = t.component("reader");
    let mut input = reader.connect_in::<Text>("/first").unwrap();
    let mut chain = crom::Chain::new("reader", Schedule::every(Duration::from_secs(5)).handle_signals(false));
    let data = chain.trigger_on_ports("data", &[&input]).unwrap();
    assert_eq!(data.topics(), ["/first"]);
    let (heard, follows) = (Arc::new(std::sync::Mutex::new(Vec::new())), data.clone());
    let h = heard.clone();
    chain
        .add(&reader, (), move |ctx, _| {
            let mut got = Vec::new();
            input.drain(|message, _| got.push(message.0.clone()))?;
            if got.iter().any(|m| m == "first") && input.topic() == "/first" {
                input.remap("/moved")?;
            }
            let mut h = h.lock().unwrap();
            h.extend(got.into_iter().filter(|m| m.starts_with("moved")));
            if h.len() >= 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap()
        .cycle("read")
        .on(&data)
        .at_most(200.0);
    let mut writer = t.component("writer");
    let mut first = writer.connect_out::<Text>("/first").unwrap();
    let mut moved = writer.connect_out::<Text>("/moved").unwrap();
    let started = Instant::now();
    std::thread::scope(|s| {
        // On a failed assertion its run is shut down, and the scope returns.
        let domain = t.domain();
        let _end = crom::testing::shutdown_on_panic(&domain, &["/reader"]);
        let reader = &reader;
        let run = s.spawn(move || crom::run(&[reader], vec![], vec![chain]));
        for n in 0..1000 {
            if run.is_finished() {
                break;
            }
            // The first message until it is heard and the input moved; then on /moved.
            if heard.lock().unwrap().is_empty() && follows.topics() == ["/first"] {
                first.set(&text("first")).unwrap();
            }
            moved.set(&text(&format!("moved {n}"))).unwrap();
            std::thread::sleep(Duration::from_millis(10));
        }
        // It ends by itself once it heard: else a failure, not a scope that waits for ever.
        crom::testing::wait_until(|| run.is_finished(), "the run to end by itself", Duration::from_secs(10));
        run.join().unwrap().unwrap();
    });
    assert!(started.elapsed() < Duration::from_secs(4), "woken by the clock, not by data: {:?}", started.elapsed());
    assert_eq!(follows.topics(), ["/moved"], "the trigger says the topic its input reads now");
    assert!(heard.lock().unwrap().len() >= 3);
}

#[test]
fn a_trigger_on_ports_follows_a_remap_from_outside_and_says_which_input_has_news() {
    // Two inputs read by the step where it keeps them; /a is remapped to /moved from outside
    // (`crom remap`): the trigger watches /moved, and says it of the first input.
    let t = TestDomain::new();
    let mut reader = t.component("pair");
    let mut a = reader.connect_in::<Text>("/a").unwrap();
    let mut b = reader.connect_in::<Text>("/b").unwrap();
    let mut chain = crom::Chain::new("pair", Schedule::every(Duration::from_millis(50)).handle_signals(false));
    let data = chain.trigger_on_ports("data", &[&a, &b]).unwrap();
    let news = Arc::new(AtomicU32::new(0));
    let (n, d) = (news.clone(), data.clone());
    chain
        .add(&reader, (), move |ctx, _| {
            let mut moved = 0;
            a.drain(|message, _| moved += u32::from(message.0.starts_with("moved")))?;
            b.drain(|_, _| {})?;
            let told_well = moved > 0 && d.has_new(0) && !d.has_new(1) && !d.has_new("/a");
            if told_well && n.fetch_add(1, Ordering::SeqCst) + 1 >= 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap()
        .cycle("read")
        .on(&data)
        .at_most(200.0);
    let mut writer = t.component("writer");
    let mut moved = writer.connect_out::<Text>("/moved").unwrap();
    std::thread::scope(|s| {
        // On a failed assertion its run is shut down, and the scope returns.
        let domain = t.domain();
        let _end = crom::testing::shutdown_on_panic(&domain, &["/pair"]);
        let reader = &reader;
        let run = s.spawn(move || crom::run(&[reader], vec![], vec![chain]));
        let deadline = Instant::now() + WAIT;
        loop {
            match remote::remap(&t.domain(), "/pair", &[("/a", "/moved")], None, Duration::from_secs(2)) {
                Ok(_) => break,
                Err(e) => assert!(Instant::now() < deadline, "never took the remap: {e}"),
            }
        }
        for n in 0..1000 {
            if run.is_finished() {
                break;
            }
            moved.set(&text(&format!("moved {n}"))).unwrap();
            std::thread::sleep(Duration::from_millis(10));
        }
        // It ends by itself once it heard: else a failure, not a scope that waits for ever.
        crom::testing::wait_until(|| run.is_finished(), "the run to end by itself", Duration::from_secs(10));
        run.join().unwrap().unwrap();
    });
    assert!(news.load(Ordering::SeqCst) >= 3);
    assert_eq!(data.topics(), ["/moved", "/b"]);
    assert!(!data.has_new("/moved"), "outside a step nothing is new");
}

#[test]
fn a_trigger_on_ports_takes_none_yet_and_refuses_one_given_twice_or_too_many() {
    let t = TestDomain::new();
    let mut c = t.component("c");
    let a = c.connect_in::<Text>("/a").unwrap();
    let mut chain = crom::Chain::new("c", Schedule::hz(10.0).handle_signals(false));
    assert!(chain.trigger_on_ports("none yet", &[]).is_ok(), "given later with watch");
    let twice = chain.trigger_on_ports("twice", &[&a, &a]).unwrap_err().to_string();
    assert!(twice.contains("given twice"), "{twice}");
    let many: Vec<crom::In<Text>> = (0..65).map(|i| c.connect_in::<Text>(&format!("/many{i}")).unwrap()).collect();
    let refs: Vec<&dyn crom::InputPort> = many.iter().map(|i| i as &dyn crom::InputPort).collect();
    let more = chain.trigger_on_ports("more", &refs).unwrap_err().to_string();
    assert!(more.contains("at most 64"), "{more}");
}

#[test]
fn a_trigger_on_ports_made_empty_watches_what_it_is_given_later_and_then_nothing() {
    // D-162: as a component that makes its inputs when it configures. The trigger is made
    // with none; given the input from another thread, data wakes the chain; given none
    // again, the clock alone (5 s) would: the test ends first.
    let t = TestDomain::new();
    let mut reader = t.component("late");
    let mut input = reader.connect_in::<Text>("/late").unwrap();
    let mut chain = crom::Chain::new("late", Schedule::every(Duration::from_secs(5)).handle_signals(false));
    let data = chain.trigger_on_ports("data", &[]).unwrap();
    assert!(data.topics().is_empty());
    let heard = Arc::new(AtomicU32::new(0));
    let h = heard.clone();
    let given = data.clone();
    // The input lives where the program keeps it: here, behind a lock the step also takes.
    let watched = Arc::new(std::sync::Mutex::new(None::<crom::In<Text>>));
    let w = watched.clone();
    chain
        .add(&reader, (), move |ctx, _| {
            if let Some(input) = w.lock().unwrap().as_mut() {
                let mut got = 0;
                input.drain(|_, _| got += 1)?;
                if got > 0 && h.fetch_add(1, Ordering::SeqCst) + 1 >= 3 {
                    ctx.stop();
                }
            }
            Ok(())
        })
        .unwrap()
        .cycle("read")
        .on(&data)
        .at_most(200.0);
    let mut writer = t.component("writer");
    let mut out = writer.connect_out::<Text>("/late").unwrap();
    let started = Instant::now();
    std::thread::scope(|s| {
        // On a failed assertion its run is shut down, and the scope returns.
        let domain = t.domain();
        let _end = crom::testing::shutdown_on_panic(&domain, &["/late"]);
        let reader = &reader;
        let run = s.spawn(move || crom::run(&[reader], vec![], vec![chain]));
        std::thread::sleep(Duration::from_millis(100));
        given.watch(&[&input]).unwrap();
        input.drain(|_, _| {}).unwrap();
        *watched.lock().unwrap() = Some(input);
        for n in 0..300 {
            if run.is_finished() {
                break;
            }
            out.set(&text(&format!("late {n}"))).unwrap();
            std::thread::sleep(Duration::from_millis(10));
        }
        // It ends by itself once it heard: else a failure, not a scope that waits for ever.
        crom::testing::wait_until(|| run.is_finished(), "the run to end by itself", Duration::from_secs(10));
        run.join().unwrap().unwrap();
    });
    assert!(started.elapsed() < Duration::from_secs(4), "woken by the clock, not by data: {:?}", started.elapsed());
    assert_eq!(data.topics(), ["/late"]);
    given.watch(&[]).unwrap();
    let mut by_names = crom::Chain::new("names", Schedule::hz(10.0).handle_signals(false));
    let names = by_names.trigger_on("names", &["/x"]).unwrap();
    let watch_names = names.watch(&[]).unwrap_err().to_string();
    assert!(watch_names.contains("only a trigger on ports"), "{watch_names}");
}

#[test]
fn an_activity_wakes_on_the_data_of_ports_it_does_not_own_and_follows_them() {
    // D-162 "an activity too": no clock; data on /first wakes it, it moves the input to
    // /moved, and from then on data on /moved does. The input is read where the step keeps it.
    let t = TestDomain::new();
    let mut reader = t.component("watcher");
    let mut input = reader.connect_in::<Text>("/first").unwrap();
    let mut sense = reader.activity("sense", Schedule::on_triggers().handle_signals(false)).unwrap();
    sense.on_new_data_of(&[&input]).unwrap();
    let heard = Arc::new(std::sync::Mutex::new(Vec::new()));
    let moved_now = Arc::new(AtomicBool::new(false));
    let (h, m) = (heard.clone(), moved_now.clone());
    sense
        .step((), move |ctx, ()| {
            let mut got = Vec::new();
            input.drain(|message, _| got.push(message.0.clone()))?;
            if got.iter().any(|g| g == "first") && input.topic() == "/first" {
                input.remap("/moved")?;
                m.store(true, Ordering::SeqCst);
            }
            let mut h = h.lock().unwrap();
            h.extend(got.into_iter().filter(|g| g.starts_with("moved")));
            if h.len() >= 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    let mut other = reader.connect_in::<Text>("/other").unwrap();
    assert!(sense.on_new_data_of(&[&other]).is_err(), "said before its step only");
    reader.keep(sense).unwrap();
    let mut writer = t.component("writer");
    let mut first = writer.connect_out::<Text>("/first").unwrap();
    let mut moved = writer.connect_out::<Text>("/moved").unwrap();
    let started = Instant::now();
    std::thread::scope(|s| {
        // On a failed assertion its run is shut down, and the scope returns.
        let domain = t.domain();
        let _end = crom::testing::shutdown_on_panic(&domain, &["/watcher"]);
        let reader = &reader;
        let run = s.spawn(move || crom::run(&[reader], vec![], vec![]));
        for n in 0..1000 {
            if run.is_finished() {
                break;
            }
            if !moved_now.load(Ordering::SeqCst) {
                first.set(&text("first")).unwrap();
            }
            moved.set(&text(&format!("moved {n}"))).unwrap();
            std::thread::sleep(Duration::from_millis(10));
        }
        // It ends by itself once it heard: else a failure, not a scope that waits for ever.
        crom::testing::wait_until(|| run.is_finished(), "the run to end by itself", Duration::from_secs(10));
        run.join().unwrap().unwrap();
    });
    assert!(started.elapsed() < Duration::from_secs(5), "woken by data: {:?}", started.elapsed());
    assert!(heard.lock().unwrap().len() >= 3, "it follows the input it does not own");
    let _ = other.drain(|_, _| {});
}
