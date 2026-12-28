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

//! Tests of the monitoring commands: `crom ps`, `top`, `graph`, `why` and the listings of what is outside.

use crom::{Component, Domain, Options, Value};
use crom_cli::monitor::{self, Edge};
use crom_cli::{node_list, parse, topic_list, Command, GraphMode, View};
use crom_core::graph::{GraphEntry, GraphKind, GraphSnapshot};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::process::{Command as Process, Stdio};
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

const TEXT: &str = "t/msg/Text";
const NO_DAEMON: &str = "cromd is not running";

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-monitor-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(5, &self.dir).unwrap()
    }

    fn component(&self, namespace: &str, name: &str) -> Component<MemorySource> {
        Component::builder(name).namespace(namespace).domain(self.domain()).interfaces(interfaces()).build().unwrap()
    }

    fn view(&self) -> View {
        View::take(&self.domain()).unwrap()
    }

    // Pretends a daemon (this process) sees `entries` outside the machine.
    fn outside(&self, entries: Vec<GraphEntry>) {
        let mut entries = entries;
        entries.sort();
        GraphSnapshot { daemon_pid: std::process::id(), host: "here".into(), entries }.write(&self.dir).unwrap();
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    s.insert(TEXT, "string data").insert("t/msg/Count", "uint64 value");
    s
}

fn text(s: &str) -> Value {
    Value::Struct(vec![Value::String(s.to_string())])
}

fn entry(kind: GraphKind, host: &str, node: &str, name: &str, ros_type: &str) -> GraphEntry {
    GraphEntry {
        kind,
        host: host.into(),
        session: format!("session-of-{node}"),
        node: node.into(),
        name: name.into(),
        ros_type: ros_type.into(),
    }
}

fn row<'a, T>(rows: &'a [T], name: &str, key: impl Fn(&T) -> &str) -> &'a T {
    rows.iter().find(|r| key(r) == name).unwrap_or_else(|| panic!("no row for {name}"))
}

fn edge(from: &str, topic: &str, to: &str, via: &'static str) -> Edge {
    Edge { from: from.into(), topic: topic.into(), to: to.into(), via }
}

#[test]
fn command_line() {
    let args = |words: &[&str]| words.iter().map(|w| w.to_string()).collect::<Vec<_>>();
    assert_eq!(parse(&args(&["ps"])), Ok(Command::Ps { json: false }));
    assert_eq!(parse(&args(&["ps", "--json"])), Ok(Command::Ps { json: true }));
    assert_eq!(parse(&args(&["top"])), Ok(Command::Top { once: false, period: Duration::from_secs(1), json: false }));
    assert_eq!(
        parse(&args(&["top", "--json", "--period", "0.25", "--once"])),
        Ok(Command::Top { once: true, period: Duration::from_millis(250), json: true })
    );
    assert_eq!(
        parse(&args(&["usage"])),
        Ok(Command::Usage { once: false, period: Duration::from_secs(1), machine: None, json: false })
    );
    assert_eq!(
        parse(&args(&["usage", "--json", "--period", "0.5", "--once", "--machine", "robot"])),
        Ok(Command::Usage {
            once: true,
            period: Duration::from_millis(500),
            machine: Some("robot".into()),
            json: true
        })
    );
    assert!(parse(&args(&["usage", "--period", "0.01"])).is_err());
    assert_eq!(parse(&args(&["graph"])), Ok(Command::Graph { mode: GraphMode::Live, all: false, period: None }));
    assert_eq!(
        parse(&args(&["graph", "--dot"])),
        Ok(Command::Graph { mode: GraphMode::Dot, all: false, period: None })
    );
    assert_eq!(
        parse(&args(&["graph", "--once", "--all"])),
        Ok(Command::Graph { mode: GraphMode::Once, all: true, period: None })
    );
    assert_eq!(
        parse(&args(&["graph", "--table"])),
        Ok(Command::Graph { mode: GraphMode::Table, all: false, period: None })
    );
    assert_eq!(
        parse(&args(&["graph", "--json", "--period", "500ms", "--all"])),
        Ok(Command::Graph { mode: GraphMode::Live, all: true, period: Some(Duration::from_millis(500)) })
    );
    assert_eq!(
        parse(&args(&["graph", "--period", "1"])),
        Err("graph: --period goes with --json (the live map refreshes by itself)".to_string())
    );
    assert!(parse(&args(&["graph", "--once", "--dot"])).is_err(), "one way at a time");
    assert!(parse(&args(&["graph", "--colour"])).is_err());
    assert_eq!(parse(&args(&["why", "/scan"])), Ok(Command::Why { topic: "/scan".into() }));
    assert_eq!(parse(&args(&["service", "list"])), Ok(Command::ServiceList { with_types: false }));
    assert_eq!(parse(&args(&["service", "list", "-t"])), Ok(Command::ServiceList { with_types: true }));
    assert_eq!(parse(&args(&["action", "list"])), Ok(Command::ActionList { with_types: false }));
    assert_eq!(parse(&args(&["action", "list", "-t"])), Ok(Command::ActionList { with_types: true }));
    for bad in [
        &["ps", "-x"][..],
        &["ps", "--json", "more"],
        &["top", "--period"],
        &["top", "--period", "0"],
        &["top", "--period", "x"],
        &["top", "--fast"],
        &["graph", "--svg"],
        &["why"],
        &["why", "--all"],
        &["why", "/a", "/b"],
        &["service"],
        &["service", "call", "/x"],
        &["action", "list", "-x"],
    ] {
        assert!(parse(&args(bad)).is_err(), "{bad:?} should be rejected");
    }
    for word in ["ps", "top", "graph", "why", "service list", "action list"] {
        assert!(crom_cli::usage().contains(word), "usage lacks {word}");
    }
}

#[test]
fn an_empty_domain() {
    let t = TestDomain::new();
    let view = t.view();
    assert!(view.outside.is_none());
    assert!(monitor::nodes(&view).is_empty() && monitor::topics(None, &view).is_empty());
    assert!(monitor::edges(&view).is_empty());
    let ps = monitor::ps(&view);
    assert!(
        ps.starts_with("COMPONENT  WHERE  PID  STATE  IN  OUT  SRV  RETRY  LOST  BUSY  CYCLE\n")
            && ps.contains(NO_DAEMON),
        "{ps}"
    );
    assert!(monitor::top(None, &view).starts_with("TOPIC  TYPE  WR  RD  HZ  AGE  SIZE  MEM  LAG\n"));
    assert!(monitor::graph(&view, false).starts_with("FROM  TOPIC  TO  VIA\n"));
    assert_eq!(monitor::graph(&view, true), "digraph crom {\n  rankdir=LR;\n  node [shape=box];\n}\n");
    let why = monitor::why(&view, "/nothing");
    assert!(why.starts_with("/nothing: nobody declares this topic") && why.contains(NO_DAEMON), "{why}");
    assert_eq!(monitor::ps_json(&view), "{\"version\":1,\"daemon\":false,\"nodes\":[],\"silent\":[]}\n");
    assert_eq!(
        monitor::top_json(None, &view),
        "{\"version\":1,\"daemon\":false,\"topics\":[],\"machines\":[],\"silent\":[]}\n"
    );
    assert_eq!((monitor::service_list(&view, true), monitor::action_list(&view, true)), (String::new(), String::new()));
    // A domain directory that does not exist yet is an empty domain, not an error.
    let missing = Domain::with_dir(5, t.dir.join("missing")).unwrap();
    assert!(View::take(&missing).unwrap().records.is_empty());
}

#[test]
fn components_of_this_machine() {
    let t = TestDomain::new();
    let mut talker = t.component("/", "talker");
    let mut listener = t.component("/robot", "listener");
    let _out = talker.connect_out_dyn("/chatter", TEXT, Options::default()).unwrap();
    let _status = talker.connect_out_dyn("/status", TEXT, Options::default()).unwrap();
    let _in = listener.connect_in_dyn("/chatter", TEXT, Options::default()).unwrap();

    let view = t.view();
    let nodes = monitor::nodes(&view);
    assert_eq!(nodes.len(), 2);
    let talker_row = row(&nodes, "/talker", |n| &n.node);
    assert_eq!(
        (talker_row.place.as_str(), talker_row.pid, talker_row.alive, talker_row.inputs, talker_row.outputs),
        ("local", Some(std::process::id()), true, 0, 2)
    );
    let listener_row = row(&nodes, "/robot/listener", |n| &n.node);
    assert_eq!((listener_row.inputs, listener_row.outputs), (1, 0));

    let ps = monitor::ps(&view);
    let pid = std::process::id();
    assert!(ps.contains(&format!("/talker          local  {pid}")), "{ps}");
    assert!(
        ps.lines().any(
            |l| l.starts_with("/robot/listener  local") && l.ends_with("alive  1   0    0    0      0     -     -")
        ),
        "{ps}"
    );
    let json = monitor::ps_json(&view);
    assert!(
        json.starts_with(
            "{\"version\":1,\"daemon\":false,\"nodes\":[{\"node\":\"/robot/listener\",\"where\":\"local\""
        ),
        "{json}"
    );
    assert!(
        json.contains(&format!(
            "\"pid\":{pid},\"alive\":true,\"inputs\":1,\"outputs\":0,\"services\":0,\"retries\":0,\"lost\":0,\"cycle\":null}}"
        )),
        "{json}"
    );
    // The node listing is the same set of names.
    assert_eq!(node_list(&t.domain()).unwrap(), "/robot/listener\n/talker\n");
}

#[test]
fn topics_with_their_figures() {
    let t = TestDomain::new();
    let mut talker = t.component("/", "talker");
    let mut listener = t.component("/", "listener");
    let options = Options::with_capacity(1000);
    let mut out = talker.connect_out_dyn("/chatter", TEXT, options).unwrap();
    let mut input = listener.connect_in_dyn("/chatter", TEXT, options).unwrap();
    let _idle = listener.connect_in_dyn("/silent", TEXT, options).unwrap();
    let _quiet = talker.connect_out_dyn("/quiet", TEXT, options).unwrap();

    // Before anything is published.
    let rows = monitor::topics(None, &t.view());
    assert_eq!(rows.iter().map(|r| r.topic.as_str()).collect::<Vec<_>>(), ["/chatter", "/quiet", "/silent"]);
    let chatter = row(&rows, "/chatter", |r| &r.topic);
    assert_eq!((chatter.writers, chatter.readers, chatter.outside_writers, chatter.outside_readers), (1, 1, 0, 0));
    assert_eq!((chatter.hz, chatter.age_s, chatter.size), (None, None, None));
    assert_eq!(chatter.ros_type, TEXT);
    assert!(chatter.memory > 1000, "{chatter:?}");
    let silent = row(&rows, "/silent", |r| &r.topic);
    assert_eq!((silent.writers, silent.readers, silent.memory, silent.lag), (0, 1, 0, None));
    let quiet = row(&rows, "/quiet", |r| &r.topic);
    assert_eq!((quiet.writers, quiet.readers, quiet.lag), (1, 0, None));

    // Published and read: fresh, with its size, and the reader up to date.
    out.set(&text("hello")).unwrap();
    assert!(input.get().unwrap().is_some());
    let before = t.view();
    let rows = monitor::topics(None, &before);
    let chatter = row(&rows, "/chatter", |r| &r.topic);
    assert_eq!((chatter.size, chatter.lag, chatter.hz), (Some(14), Some(0), None));
    assert!(chatter.age_s.unwrap() < 5.0);

    // The rate is the publications between two views over the time between them, exactly.
    for i in 0..25 {
        out.set(&text(&format!("message {i}"))).unwrap();
    }
    std::thread::sleep(Duration::from_millis(50));
    let now = t.view();
    let rows = monitor::topics(Some(&before), &now);
    let chatter = row(&rows, "/chatter", |r| &r.topic);
    let seconds = (now.mono_ns - before.mono_ns) as f64 / 1e9;
    assert!((chatter.hz.unwrap() * seconds - 25.0).abs() < 1e-6, "{chatter:?} over {seconds} s");
    // Nobody read those: the reader is 25 behind. And it did not take watching to know.
    assert_eq!(chatter.lag, Some(25));
    assert_eq!(row(&rows, "/quiet", |r| &r.topic).hz, Some(0.0));
    assert_eq!(row(&rows, "/silent", |r| &r.topic).hz, None, "no local data to count");
    assert!(input.get().unwrap().is_some());
    assert_eq!(row(&monitor::topics(None, &t.view()), "/chatter", |r| &r.topic).lag, Some(0));

    let top = monitor::top(Some(&before), &now);
    let line = top.lines().find(|l| l.starts_with("/chatter")).unwrap();
    let cells: Vec<&str> = line.split_whitespace().collect();
    assert_eq!((cells[1], cells[2], cells[3]), (TEXT, "1", "1"), "{line}");
    assert_eq!(cells.last(), Some(&"25"), "{line}");
    assert!(top.contains("KiB") && top.contains(NO_DAEMON), "{top}");
    let json = monitor::top_json(Some(&before), &now);
    assert!(json.contains("{\"topic\":\"/silent\",\"type\":\"t/msg/Text\",\"writers\":0,\"outside_writers\":0,\"readers\":1,\"outside_readers\":0,\"hz\":null,\"age_s\":null,\"size\":null,\"memory\":0,\"lag\":null}"), "{json}");
    assert!(json.contains("\"topic\":\"/chatter\"") && json.contains("\"lag\":25"), "{json}");
}

#[test]
fn watching_does_not_take_part() {
    let t = TestDomain::new();
    let mut talker = t.component("/", "talker");
    // A single reader place: an observer that subscribed would take it.
    let mut out = talker.connect_out_dyn("/narrow", TEXT, Options { max_readers: 1, ..Options::default() }).unwrap();
    out.set(&text("x")).unwrap();
    let files = || {
        let mut names: Vec<String> =
            std::fs::read_dir(&t.dir).unwrap().map(|e| e.unwrap().file_name().to_string_lossy().into_owned()).collect();
        names.sort();
        names
    };
    let before = files();
    for _ in 0..20 {
        let view = t.view();
        let _ = (
            monitor::ps(&view),
            monitor::top(None, &view),
            monitor::graph(&view, false),
            monitor::why(&view, "/narrow"),
        );
    }
    assert_eq!(files(), before, "the tools left nothing behind");
    let view = t.view();
    assert_eq!(view.slots.len(), 1);
    assert!(view.slots[0].info.readers.is_empty(), "nobody registered as a reader");
    assert_eq!(view.records.len(), 1, "nor announced an endpoint");
    let mut listener = t.component("/", "listener");
    assert!(listener.connect_in_dyn("/narrow", TEXT, Options::default()).is_ok(), "the only place is still free");
}

#[test]
fn the_graph_shows_real_connections() {
    let t = TestDomain::new();
    let mut talker = t.component("/", "talker");
    let mut other = t.component("/", "other_talker");
    let mut listener = t.component("/", "listener");
    let mut second = t.component("/", "second_listener");
    let mut out = talker.connect_out_dyn("/chatter", TEXT, Options::default()).unwrap();
    let _out2 = other.connect_out_dyn("/chatter", TEXT, Options::default()).unwrap();
    let _lonely = talker.connect_out_dyn("/unread", TEXT, Options::default()).unwrap();
    let mut a = listener.connect_in_dyn("/chatter", TEXT, Options::default()).unwrap();
    let _b = second.connect_in_dyn("/chatter", TEXT, Options::default()).unwrap();
    let _waiting = second.connect_in_dyn("/unwritten", TEXT, Options::default()).unwrap();
    out.set(&text("x")).unwrap();
    assert!(a.get().unwrap().is_some());

    let edges = monitor::edges(&t.view());
    let mut expected = vec![
        edge("/talker", "/chatter", "/listener", "shm"),
        edge("/talker", "/chatter", "/second_listener", "shm"),
        edge("/other_talker", "/chatter", "/listener", "shm"),
        edge("/other_talker", "/chatter", "/second_listener", "shm"),
        edge("/talker", "/unread", "(nobody)", "-"),
        edge("(nobody)", "/unwritten", "/second_listener", "-"),
    ];
    expected.sort();
    assert_eq!(edges, expected);

    let text_form = monitor::graph(&t.view(), false);
    assert!(
        text_form
            .lines()
            .any(|l| l.split_whitespace().collect::<Vec<_>>() == ["/talker", "/chatter", "/listener", "shm"]),
        "{text_form}"
    );
    let dot = monitor::graph(&t.view(), true);
    assert!(dot.contains("  \"/talker\" -> \"/listener\" [label=\"/chatter (shm)\"];\n"), "{dot}");
    assert!(
        dot.contains("  \"(nobody)\" -> \"/second_listener\" [label=\"/unwritten (-)\", style=dashed];\n"),
        "{dot}"
    );
    assert!(dot.starts_with("digraph crom {") && dot.ends_with("}\n"));
}

#[test]
fn why_explains_a_healthy_topic_and_its_problems() {
    let t = TestDomain::new();
    t.outside(vec![]);
    let mut talker = t.component("/", "talker");
    let mut listener = t.component("/", "listener");
    let mut out = talker.connect_out_dyn("/chatter", TEXT, Options { max_readers: 2, ..Options::default() }).unwrap();
    let mut input = listener.connect_in_dyn("/chatter", TEXT, Options::default()).unwrap();
    out.set(&text("hello")).unwrap();
    assert!(input.get().unwrap().is_some());

    let healthy = monitor::why(&t.view(), "/chatter");
    assert!(healthy.starts_with("/chatter: nothing wrong found\n"), "{healthy}");
    assert!(!healthy.contains("  ! "), "{healthy}");
    assert!(healthy.contains("  - type t/msg/Text\n"), "{healthy}");
    assert!(
        healthy.contains("  - writer /talker: 1 publications, the last one ") && healthy.contains("14 B"),
        "{healthy}"
    );
    assert!(healthy.contains("  - read by /listener\n"), "{healthy}");

    // The reader stops reading.
    for _ in 0..7 {
        out.set(&text("more")).unwrap();
    }
    let lagging = monitor::why(&t.view(), "/chatter");
    assert!(lagging.starts_with("/chatter: problems found\n"), "{lagging}");
    assert!(lagging.contains("  ! reader /listener is 7 samples behind writer /talker\n"), "{lagging}");

    // Every reader place is taken.
    let _second = listener.connect_in_dyn("/chatter", TEXT, Options::default()).unwrap();
    let full = monitor::why(&t.view(), "/chatter");
    assert!(
        full.contains("  ! writer /talker has no reader places left (2 of 2): another reader cannot connect\n"),
        "{full}"
    );

    // A writer that says nothing, and nobody listening.
    let _quiet = talker.connect_out_dyn("/quiet", TEXT, Options::default()).unwrap();
    let quiet = monitor::why(&t.view(), "/quiet");
    assert!(quiet.contains("  ! writer /talker is alive but has not published anything\n"), "{quiet}");
    assert!(quiet.contains("  - nobody reads it\n"), "{quiet}");

    // Readers without a writer.
    let _orphan = listener.connect_in_dyn("/orphan", TEXT, Options::default()).unwrap();
    let orphan = monitor::why(&t.view(), "/orphan");
    assert!(orphan.contains("  ! nobody is writing it; 1 reader(s) wait\n"), "{orphan}");

    // Endpoints that disagree on the type.
    let _one = listener.connect_in_dyn("/clash", TEXT, Options::default()).unwrap();
    let _two = talker.connect_in_dyn("/clash", "t/msg/Count", Options::default()).unwrap();
    let clash = monitor::why(&t.view(), "/clash");
    assert!(clash.contains("  ! its endpoints do not agree on the type: t/msg/Count, t/msg/Text\n"), "{clash}");

    // Without a daemon, that is a problem of every topic.
    GraphSnapshot::remove(&t.dir);
    let alone = monitor::why(&t.view(), "/quiet");
    assert!(
        alone
            .contains("  ! cromd is not running: ROS 2 nodes and other machines neither see this topic nor reach it\n"),
        "{alone}"
    );
}

// Entry point of the helper process of the next test. Does nothing in a normal run.
#[test]
fn doomed_writer_entry() {
    let Ok(dir) = std::env::var("CROM_MONITOR_TEST_CHILD_DIR") else { return };
    let t = TestDomain { dir: PathBuf::from(dir) };
    let mut c = t.component("/", "doomed");
    let mut out = c.connect_out_dyn("/doomed_topic", TEXT, Options::default()).unwrap();
    for n in 0..30_000 {
        out.set(&text(&format!("alive {n}"))).unwrap();
        std::thread::sleep(Duration::from_millis(2));
    }
    // The parent forgot about us: do not remove its directory.
    std::mem::forget(t);
    std::process::exit(3);
}

#[test]
fn a_dead_component_is_shown_as_dead() {
    let t = TestDomain::new();
    let mut listener = t.component("/", "listener");
    let mut input = listener.connect_in_dyn("/doomed_topic", TEXT, Options::default()).unwrap();
    let mut child = Process::new(std::env::current_exe().unwrap())
        .args(["--exact", "doomed_writer_entry", "--nocapture", "--test-threads=1"])
        .env("CROM_MONITOR_TEST_CHILD_DIR", &t.dir)
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(20);
    while input.get().unwrap().is_none() {
        assert!(Instant::now() < deadline, "no data from the child");
        std::thread::sleep(Duration::from_millis(5));
    }
    let nodes = monitor::nodes(&t.view());
    let doomed = row(&nodes, "/doomed", |n| &n.node);
    assert_eq!((doomed.pid, doomed.alive), (Some(child.id()), true));
    assert_eq!(row(&monitor::topics(None, &t.view()), "/doomed_topic", |r| &r.topic).writers, 1);

    child.kill().unwrap();
    child.wait().unwrap();
    // No daemon cleans up here: the tools show exactly what is left.
    let view = t.view();
    let nodes = monitor::nodes(&view);
    assert!(!row(&nodes, "/doomed", |n| &n.node).alive);
    assert!(monitor::ps(&view).lines().any(|l| l.starts_with("/doomed ") && l.contains(" dead ")));
    let topics = monitor::topics(None, &view);
    let topic = row(&topics, "/doomed_topic", |r| &r.topic);
    assert_eq!((topic.writers, topic.readers), (0, 1));
    let why = monitor::why(&view, "/doomed_topic");
    // Of files, its last value is still there; of sealed memory (D-113), it went with it.
    let gone = if crom_shm::sealed::on() { "what it wrote went with it" } else { "its last value is " };
    assert!(why.contains(&format!("  ! writer /doomed (pid {}) is gone; {gone}", child.id())), "{why}");
    assert!(why.contains("  ! nobody is writing it; 1 reader(s) wait\n"), "{why}");
    // A dead writer feeds nobody.
    assert_eq!(monitor::edges(&view), [edge("(nobody)", "/doomed_topic", "/listener", "-")]);
}

fn outside_world() -> Vec<GraphEntry> {
    let add = "example_interfaces/srv/AddTwoInts";
    let fib = "example_interfaces/srv/Fibonacci_SendGoal";
    vec![
        entry(GraphKind::Node, "", "/ros_talker", "", ""),
        entry(GraphKind::Publisher, "", "/ros_talker", "/from_ros", TEXT),
        entry(GraphKind::Publisher, "", "/ros_talker", "/rosout", "rcl_interfaces/msg/Log"),
        entry(GraphKind::ServiceServer, "", "/ros_talker", "/add_two_ints", add),
        entry(GraphKind::ServiceServer, "", "/ros_talker", "/ros_talker/_hidden/describe", add),
        entry(GraphKind::ServiceServer, "", "/ros_talker", "/fibonacci/_action/send_goal", fib),
        entry(
            GraphKind::ServiceServer,
            "",
            "/ros_talker",
            "/fibonacci/_action/get_result",
            "example_interfaces/srv/Fibonacci_GetResult",
        ),
        entry(GraphKind::ServiceClient, "", "/ros_talker", "/elsewhere", add),
        entry(GraphKind::Node, "", "/ros_listener", "", ""),
        entry(GraphKind::Subscription, "", "/ros_listener", "/to_ros", TEXT),
        entry(GraphKind::Node, "robot-b", "/base/driver", "", ""),
        entry(GraphKind::Publisher, "robot-b", "/base/driver", "/odom", TEXT),
        entry(GraphKind::Subscription, "robot-b", "/base/driver", "/to_ros", TEXT),
    ]
}

#[test]
fn what_is_outside_the_machine_is_listed_with_less_detail() {
    let t = TestDomain::new();
    t.outside(outside_world());
    let mut local = t.component("/", "local");
    let _out = local.connect_out_dyn("/to_ros", TEXT, Options::default()).unwrap();
    let _in = local.connect_in_dyn("/from_ros", TEXT, Options::default()).unwrap();
    let view = t.view();
    assert!(view.outside.is_some());

    // Nodes: local first, then the ones outside with where they are.
    let nodes = monitor::nodes(&view);
    assert_eq!(
        nodes.iter().map(|n| (n.node.as_str(), n.place.as_str())).collect::<Vec<_>>(),
        [("/local", "local"), ("/base/driver", "crom@robot-b"), ("/ros_listener", "ros2"), ("/ros_talker", "ros2")]
    );
    let ros_talker = row(&nodes, "/ros_talker", |n| &n.node);
    assert_eq!(
        (ros_talker.pid, ros_talker.alive, ros_talker.inputs, ros_talker.outputs, ros_talker.services),
        (None, true, 0, 2, 4)
    );
    let driver = row(&nodes, "/base/driver", |n| &n.node);
    assert_eq!((driver.inputs, driver.outputs, driver.services), (1, 1, 0));
    let ps = monitor::ps(&view);
    assert!(!ps.contains(NO_DAEMON), "{ps}");
    assert!(
        ps.lines().any(|l| l.split_whitespace().collect::<Vec<_>>()
            == ["/base/driver", "crom@robot-b", "-", "alive", "1", "1", "0", "0", "0", "-", "-"]),
        "{ps}"
    );
    assert!(monitor::ps_json(&view).starts_with("{\"version\":1,\"daemon\":true,"));

    // Topics: all of them, with who is outside counted apart and no figures for what is not here.
    let rows = monitor::topics(None, &view);
    assert_eq!(rows.iter().map(|r| r.topic.as_str()).collect::<Vec<_>>(), ["/from_ros", "/odom", "/rosout", "/to_ros"]);
    let to_ros = row(&rows, "/to_ros", |r| &r.topic);
    assert_eq!((to_ros.writers, to_ros.outside_writers, to_ros.readers, to_ros.outside_readers), (1, 0, 0, 2));
    let odom = row(&rows, "/odom", |r| &r.topic);
    assert_eq!((odom.writers, odom.outside_writers, odom.readers, odom.outside_readers), (0, 1, 0, 0));
    assert_eq!((odom.hz, odom.age_s, odom.size, odom.memory, odom.lag), (None, None, None, 0, None));
    assert_eq!(odom.ros_type, TEXT);
    let top = monitor::top(None, &view);
    assert!(
        top.lines().any(|l| l.split_whitespace().take(4).collect::<Vec<_>>() == ["/to_ros", TEXT, "1", "0+2"]),
        "{top}"
    );
    assert!(
        top.lines().any(|l| l.split_whitespace().take(4).collect::<Vec<_>>() == ["/from_ros", TEXT, "0+1", "1"]),
        "{top}"
    );

    // Listings include what is outside.
    assert_eq!(node_list(&t.domain()).unwrap(), "/base/driver\n/local\n/ros_listener\n/ros_talker\n");
    assert_eq!(topic_list(&t.domain(), false).unwrap(), "/from_ros\n/odom\n/rosout\n/to_ros\n");
    assert!(topic_list(&t.domain(), true).unwrap().contains("/rosout [rcl_interfaces/msg/Log]\n"));

    // The type of a topic that only exists outside is known too: echo and hz need not be told.
    let limits = crom_cli::Limits { count: Some(1), timeout: Some(Duration::from_millis(50)) };
    let mut cli = t.component("/", "cli");
    assert_eq!(crom_cli::topic_hz(&mut cli, "/odom", None, limits).unwrap().messages, 0);
    assert!(crom_cli::topic_hz(&mut cli, "/nowhere", None, limits).unwrap_err().contains("give its type"));
    assert!(t.view().records.iter().all(|r| r.node != "cli"), "the command left the domain");

    // Services, without the ones that make up actions or are hidden; and the actions.
    assert_eq!(monitor::service_list(&view, false), "/add_two_ints\n");
    assert_eq!(monitor::service_list(&view, true), "/add_two_ints [example_interfaces/srv/AddTwoInts]\n");
    assert_eq!(monitor::action_list(&view, false), "/fibonacci\n");
    assert_eq!(monitor::action_list(&view, true), "/fibonacci [example_interfaces/action/Fibonacci]\n");

    // Why: a topic that only exists outside, and one whose outside data has not arrived.
    let odom_why = monitor::why(&view, "/odom");
    assert!(odom_why.contains("  - written outside this machine by /base/driver [crom@robot-b]\n"), "{odom_why}");
    assert!(odom_why.starts_with("/odom: nothing wrong found\n"), "{odom_why}");
    let from_ros = monitor::why(&view, "/from_ros");
    assert!(
        from_ros.contains("  ! it has publishers outside, but none of their data has arrived here yet\n"),
        "{from_ros}"
    );
    assert!(monitor::why(&view, "/to_ros").contains("read by /ros_listener [ros2], /base/driver [crom@robot-b]"));
}

#[test]
fn connections_with_the_outside_go_through_the_daemon() {
    let t = TestDomain::new();
    t.outside(outside_world());
    let mut local = t.component("/", "local");
    let mut out = local.connect_out_dyn("/to_ros", TEXT, Options::default()).unwrap();
    let mut input = local.connect_in_dyn("/from_ros", TEXT, Options::default()).unwrap();
    out.set(&text("out")).unwrap();
    // What the daemon does: it writes the slot `gw` of a topic that comes from outside,
    // and reads the slot of a local writer to send it out.
    let hash = interfaces_hash(TEXT);
    let mut gw = crom_shm::Writer::create(
        &t.dir,
        &crom_shm::slot_name("/from_ros", "gw").unwrap(),
        &hash,
        crom_shm::WriterConfig::new(100, 4),
    )
    .unwrap();
    gw.set(&[0, 1, 0, 0, 2, 0, 0, 0, b'x', 0], 0).unwrap();
    assert!(input.get().unwrap().is_some());
    let record = t.view().records.into_iter().find(|r| r.topic == "/to_ros").unwrap();
    let _forwarder =
        crom_shm::Reader::connect(&t.dir, &crom_shm::slot_name("/to_ros", &record.slot).unwrap(), &hash).unwrap();

    let view = t.view();
    let mut expected = vec![
        edge("/ros_talker [ros2]", "/from_ros", "/local", "cromd"),
        edge("/local", "/to_ros", "/ros_listener [ros2]", "cromd"),
        edge("/local", "/to_ros", "/base/driver [crom@robot-b]", "cromd"),
    ];
    expected.sort();
    assert_eq!(monitor::edges(&view), expected);
    // The gateway's slot is not a local writer, and brings no problem to report.
    let rows = monitor::topics(None, &view);
    let from_ros = row(&rows, "/from_ros", |r| &r.topic);
    assert_eq!((from_ros.writers, from_ros.outside_writers, from_ros.size), (0, 1, Some(10)));
    assert!(monitor::why(&view, "/from_ros").starts_with("/from_ros: nothing wrong found\n"));

    // Its publisher outside is no longer seen and what it sent is old: it stopped, and says so.
    let mut lost = t.view();
    if let Some(graph) = lost.outside.as_mut() {
        graph.entries.retain(|e| !(e.kind == GraphKind::Publisher && e.name == "/from_ros"));
    }
    let fresh = monitor::why(&lost, "/from_ros");
    assert!(fresh.starts_with("/from_ros: nothing wrong found\n"), "a moment without it is not a problem: {fresh}");
    lost.mono_ns += 6_000_000_000;
    let stopped = monitor::why(&lost, "/from_ros");
    assert!(stopped.starts_with("/from_ros: problems found\n"), "{stopped}");
    assert!(
        stopped.contains("what comes from outside stopped 6 s ago, and no publisher of it is seen outside now"),
        "{stopped}"
    );
    // With its publisher still seen, a quiet topic is only quiet.
    let mut quiet = t.view();
    quiet.mono_ns += 6_000_000_000;
    assert!(monitor::why(&quiet, "/from_ros").starts_with("/from_ros: nothing wrong found\n"));
}

fn interfaces_hash(ros_type: &str) -> [u8; 32] {
    crom_idl::Registry::new(interfaces()).description(ros_type).unwrap().hash().0
}

#[test]
fn a_snapshot_left_by_a_dead_daemon_is_ignored() {
    let t = TestDomain::new();
    let mut entries = outside_world();
    entries.sort();
    // Above the kernel's maximum pid: no such process.
    GraphSnapshot { daemon_pid: 4_194_305, host: "gone".into(), entries }.write(&t.dir).unwrap();
    let view = t.view();
    assert!(view.outside.is_none());
    assert!(monitor::nodes(&view).is_empty());
    assert!(monitor::ps(&view).contains(NO_DAEMON));
    assert_eq!(node_list(&t.domain()).unwrap(), "");
    // Garbage in its place is no snapshot either.
    std::fs::write(GraphSnapshot::path(&t.dir), "not a snapshot").unwrap();
    assert!(t.view().outside.is_none());
}

#[test]
fn the_cycles_of_a_component_are_seen_while_they_run() {
    use std::sync::mpsc;
    let t = TestDomain::new();
    // Told what to do in each phase: run steps, hold for lack of data, or get stuck.
    let (phase_tx, phase_rx) = mpsc::channel::<&'static str>();
    let (done_tx, done_rx) = mpsc::channel::<crom::RunReport>();
    let mut worker = t.component("/robot", "worker");
    let mut feeder = t.component("/", "feeder");
    let mut feed = feeder.connect_out_dyn("/feed", TEXT, Options::default()).unwrap();
    let message = Value::Struct(vec![Value::String("x".into())]);
    feed.set(&message).unwrap();
    let thread = std::thread::spawn(move || {
        let mut input = worker.connect_in_dyn("/feed", TEXT, Options::default()).unwrap();
        let schedule = crom::Schedule::hz(200.0).deadline(Duration::from_millis(2)).handle_signals(false);
        let mut phase = "run";
        let report = worker
            .run(schedule, &mut input, |ctx, input| {
                if let Ok(next) = phase_rx.try_recv() {
                    phase = next;
                }
                match phase {
                    "contract" => input.set_max_age(Some(Duration::from_millis(20))),
                    "slow" => std::thread::sleep(Duration::from_millis(12)),
                    "stuck" => {
                        phase = "run";
                        std::thread::sleep(Duration::from_millis(1600));
                    }
                    "stop" => ctx.stop(),
                    _ => {}
                }
                Ok(())
            })
            .unwrap();
        done_tx.send(report).unwrap();
    });
    let cycle_of =
        |view: &View| monitor::nodes(view).into_iter().find(|n| n.node == "/robot/worker").and_then(|n| n.cycle);
    // Waits for what the cycle shows; `fed` keeps its input fresh meanwhile, as a sensor does
    // (one message is fresh for 20 ms only, and a loaded machine may start no cycle by then).
    let mut wait_for = |what: &str, wanted: &dyn Fn(&monitor::CycleRow) -> bool, fed: bool| {
        let deadline = Instant::now() + Duration::from_secs(20);
        loop {
            if fed {
                feed.set(&message).unwrap();
            }
            let view = t.view();
            if let Some(cycle) = cycle_of(&view).filter(|c| wanted(c)) {
                return (view, cycle);
            }
            assert!(Instant::now() < deadline, "timed out waiting for {what}: {}", monitor::ps(&view));
            std::thread::sleep(Duration::from_millis(5));
        }
    };

    // Running: the figures grow, and the listing shows them.
    let (view, cycle) = wait_for("some steps", &|c| c.status.steps >= 5, false);
    assert_eq!((cycle.state(), cycle.status.period_ns, cycle.status.deadline_ns), ("running", 5_000_000, 2_000_000));
    assert_eq!((cycle.status.held, cycle.stalled), (0, false));
    let ps = monitor::ps(&view);
    let line = ps.lines().find(|l| l.starts_with("/robot/worker ")).unwrap_or_else(|| panic!("{ps}"));
    assert!(line.contains("running: 200 Hz, ") && line.contains(" steps, 0 held, 0 withheld, "), "{ps}");
    let json = monitor::ps_json(&view);
    assert!(
        json.contains(
            "\"cycle\":{\"state\":\"running\",\"lifecycle\":\"active\",\"rt_priority\":null,\"period\":0.005,"
        ),
        "{json}"
    );
    // The component that runs no cycles says nothing about them.
    assert!(ps.lines().any(|l| l.starts_with("/feeder ") && l.ends_with("  -")), "{ps}");

    // Late: steps of 12 ms on a period of 5 are counted as they happen.
    phase_tx.send("slow").unwrap();
    let (_, cycle) = wait_for("late cycles", &|c| c.status.deadline_misses >= 3 && c.status.skipped >= 3, false);
    assert!(cycle.status.max_step_ns >= 12_000_000 && cycle.status.last_step_ns >= 12_000_000, "{cycle:?}");
    assert_eq!(cycle.state(), "running");

    // Held: the input now asks for data at most 20 ms old, and nobody feeds it.
    phase_tx.send("contract").unwrap();
    let (view, cycle) = wait_for("held cycles", &|c| c.state() == "held" && c.status.held >= 5, false);
    let steps = cycle.status.steps;
    assert!(monitor::ps(&view).contains("held: 200 Hz, "), "{}", monitor::ps(&view));
    // A broken contract is never a cycle given to the life cycle (D-182).
    assert_eq!(cycle.status.withheld, 0, "{cycle:?}");
    // Fresh data brings the steps back.
    wait_for("steps again", &|c| c.status.steps > steps, true);

    // Stuck: a step that does not return is told apart from one that runs.
    phase_tx.send("stuck").unwrap();
    let (view, cycle) = wait_for("a stalled step", &|c| c.stalled, true);
    assert_eq!(cycle.state(), "stalled");
    // Seen at once, or after a second of it (a loaded machine looks later): it says how long.
    let ps = monitor::ps(&view);
    let line = ps.lines().find(|l| l.starts_with("/robot/worker ")).unwrap_or_default();
    let after = line.split_once("stalled").map(|(_, rest)| rest).unwrap_or_default();
    let after =
        after.strip_prefix(" (stuck in its step for ").and_then(|r| r.split_once("s)")).map_or(after, |(_, r)| r);
    assert!(after.starts_with(": 200 Hz, "), "{ps}");
    assert!(monitor::ps_json(&view).contains("\"state\":\"stalled\""));

    // Stopped: once the run is over, nothing is left behind.
    phase_tx.send("stop").unwrap();
    let report = loop {
        feed.set(&message).unwrap();
        if let Ok(report) = done_rx.recv_timeout(Duration::from_millis(10)) {
            break report;
        }
    };
    thread.join().unwrap();
    assert!(report.steps >= 5 && report.held >= 5 && report.deadline_misses >= 3, "{report:?}");
    assert!(cycle_of(&t.view()).is_none());
    assert!(crom_shm::scan_status(&t.domain().status_dir()).unwrap().is_empty());
}

// D-182: `crom ps` shows the cycles given to the life cycle (here, to work in quiet) apart from
// those held by a broken contract: their own state and count, in the text and in --json.
#[test]
fn crom_ps_shows_withheld_cycles_apart_from_held_ones() {
    use std::sync::atomic::AtomicBool;
    let t = TestDomain::new();
    let pilot = t.component("/robot", "pilot");
    // Two activities: whichever does not drive the life cycle has cycles due during the work.
    let mut activities = Vec::new();
    for name in ["a", "b"] {
        let mut activity = pilot.activity(name, crom::Schedule::hz(200.0).handle_signals(false)).unwrap();
        activity.step((), |_, ()| Ok(())).unwrap();
        activities.push(activity);
    }
    let (working, domain) = (AtomicBool::new(true), t.domain());
    let withheld = |c: &monitor::CycleRow| c.state() == "withheld" && c.status.withheld >= 3;
    let (view, cycle) = std::thread::scope(|s| {
        // On any way out the work stops, and the thread that does it shuts the run down.
        let _stop_on_exit = crom_shm::guard::defer(|| working.store(false, Ordering::SeqCst));
        let (pilot, working) = (&pilot, &working);
        let run = s.spawn(move || crom::run(&[pilot], activities, vec![]));
        // Work in quiet, one after another, while the listing is looked at.
        s.spawn(move || {
            while working.load(Ordering::SeqCst) {
                let work = || {
                    std::thread::sleep(Duration::from_millis(30));
                    Ok(())
                };
                let _ = pilot.in_quiet(work, Duration::from_secs(20));
            }
            let _ =
                crom::manage::transition(&domain, "/robot/pilot", crom::Transition::Shutdown, Duration::from_secs(20));
        });
        let deadline = Instant::now() + Duration::from_secs(20);
        let found = loop {
            let view = t.view();
            let cycles = monitor::nodes(&view).into_iter().filter_map(|n| n.cycle);
            if let Some(cycle) = cycles.into_iter().find(|c| withheld(c)) {
                break Some((view, cycle));
            }
            if Instant::now() > deadline {
                break None;
            }
            std::thread::sleep(Duration::from_millis(2));
        };
        working.store(false, Ordering::SeqCst);
        run.join().unwrap().unwrap();
        found.unwrap_or_else(|| panic!("no withheld cycles: {}", monitor::ps(&t.view())))
    });
    assert_eq!(cycle.status.held, 0, "{cycle:?}");
    let ps = monitor::ps(&view);
    let text = format!("withheld: 200 Hz, {} steps, 0 held, {} withheld, ", cycle.status.steps, cycle.status.withheld);
    assert!(ps.lines().any(|l| l.contains(&text)), "{ps}");
    let json = monitor::ps_json(&view);
    assert!(json.contains("\"state\":\"withheld\""), "{json}");
    assert!(json.contains(&format!("\"held\":0,\"withheld\":{},", cycle.status.withheld)), "{json}");
}

#[test]
fn a_component_that_only_runs_cycles_is_listed() {
    let t = TestDomain::new();
    let mut lonely = t.component("/", "lonely");
    let (go_tx, go_rx) = std::sync::mpsc::channel::<()>();
    let thread = std::thread::spawn(move || {
        let schedule = crom::Schedule::hz(2.0).handle_signals(false);
        lonely
            .run(schedule, (), |ctx, _| {
                if go_rx.try_recv().is_ok() {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap()
    });
    let deadline = Instant::now() + Duration::from_secs(20);
    let row = loop {
        if let Some(row) = monitor::nodes(&t.view()).into_iter().find(|n| n.node == "/lonely") {
            break row;
        }
        assert!(Instant::now() < deadline, "the component never appeared");
        std::thread::sleep(Duration::from_millis(5));
    };
    assert_eq!(
        (row.place.as_str(), row.pid, row.alive, row.inputs, row.outputs),
        ("local", Some(std::process::id()), true, 0, 0)
    );
    // Listed once it exists; running once its cycles begin, a moment later.
    loop {
        let shown = monitor::ps(&t.view());
        if shown.contains("running: 2.0 Hz, ") {
            break;
        }
        assert!(Instant::now() < deadline, "{shown}");
        std::thread::sleep(Duration::from_millis(5));
    }
    go_tx.send(()).unwrap();
    assert_eq!(thread.join().unwrap().stop, crom::Stop::Step);
}

// Verifies SR-38.
#[test]
fn the_life_cycle_of_a_component_is_seen_and_changed_from_outside() {
    use crom::{Error, Schedule, State, Transition};
    let t = TestDomain::new();
    let words = |text: &str| parse(&text.split_whitespace().map(String::from).collect::<Vec<_>>());
    assert_eq!(words("lifecycle list"), Ok(Command::LifecycleList));
    assert_eq!(words("lifecycle get /pump"), Ok(Command::LifecycleGet { node: "/pump".into() }));
    assert_eq!(
        words("lifecycle set /pump activate --timeout 2"),
        Ok(Command::LifecycleSet {
            node: "/pump".into(),
            transition: Transition::Activate,
            timeout: Duration::from_secs(2)
        })
    );
    for bad in [
        "lifecycle",
        "lifecycle get",
        "lifecycle set /pump",
        "lifecycle set /pump explode",
        "lifecycle set /pump activate now",
        "lifecycle set /pump activate --timeout",
        "lifecycle set /pump activate --timeout -3",
        "lifecycle list extra",
    ] {
        assert!(words(bad).is_err(), "`{bad}` was accepted");
    }

    let set = |node: &str, transition| crom_cli::lifecycle_set(&t.domain(), node, transition, Duration::from_secs(20));
    // Nobody there yet.
    assert_eq!(monitor::lifecycle_list(&t.view()), "COMPONENT  WHERE  PID  STATE\n");
    assert!(set("/pump", Transition::Configure).unwrap_err().contains("no local component called '/pump'"));
    assert!(monitor::lifecycle_get(&t.view(), "/pump").is_err());

    let mut pump = t.component("/", "pump");
    let thread = std::thread::spawn(move || {
        pump.start_in(State::Unconfigured);
        pump.on_transition(|transition| match transition {
            // It says no to a cleanup: it stays where it is.
            Transition::Cleanup => Err(crom::refuse("stuck")),
            _ => Ok(()),
        });
        pump.run(Schedule::hz(500.0).handle_signals(false), (), |_, _| Ok(())).unwrap()
    });
    let deadline = Instant::now() + Duration::from_secs(20);
    while monitor::lifecycle_get(&t.view(), "/pump").is_err() {
        assert!(Instant::now() < deadline, "the pump never appeared");
        std::thread::sleep(Duration::from_millis(2));
    }
    let pid = std::process::id();
    assert_eq!(monitor::lifecycle_get(&t.view(), "/pump").unwrap(), "unconfigured");
    assert_eq!(
        monitor::lifecycle_list(&t.view()),
        format!(
            "COMPONENT  WHERE  PID{0}STATE\n/pump      local  {pid}  unconfigured\n",
            " ".repeat(pid.to_string().len() - 1)
        )
    );
    assert!(monitor::ps(&t.view()).contains("unconfigured: 500 Hz, 0 steps"), "{}", monitor::ps(&t.view()));

    assert_eq!(set("/pump", Transition::Configure).unwrap(), "/pump: unconfigured -> inactive\n");
    // A name without its slash is the same component.
    assert_eq!(set("pump", Transition::Activate).unwrap(), "/pump: inactive -> active\n");
    assert_eq!(monitor::lifecycle_get(&t.view(), "/pump").unwrap(), "active");
    // As JSON, with its shape (crom_cli::shape).
    let said = crom_cli::views::lifecycle_get(&t.view(), "/pump").unwrap();
    assert_eq!(crom_cli::shape::check(&said, &crom_cli::shape::LIFECYCLE_GET), Ok(()));
    assert_eq!(said.get("state").unwrap().as_str(), Some("active"));
    assert_eq!(set("/pump", Transition::Configure).unwrap_err(), "/pump is active: it cannot configure from there");
    assert_eq!(set("/pump", Transition::Deactivate).unwrap(), "/pump: active -> inactive\n");
    assert!(monitor::ps(&t.view()).contains("inactive: 500 Hz, "), "{}", monitor::ps(&t.view()));
    assert!(monitor::ps_json(&t.view()).contains("\"state\":\"inactive\",\"lifecycle\":\"inactive\""));
    assert_eq!(set("/pump", Transition::Cleanup).unwrap_err(), "/pump refused to cleanup: it stays inactive");
    assert!(set("bad name!", Transition::Activate).is_err());
    assert_eq!(set("/pump", Transition::Shutdown).unwrap(), "/pump: inactive -> finalized\n");
    assert_eq!(thread.join().unwrap().stop, crom::Stop::Finalized);
    assert!(set("/pump", Transition::Activate).unwrap_err().contains("no local component"));

    // Code that fails (not a refusal) ends the run, and whoever asked is told so.
    let mut valve = t.component("/", "valve");
    let thread = std::thread::spawn(move || {
        valve.start_in(State::Unconfigured);
        valve.on_transition(|transition| match transition {
            Transition::Configure => Err(Error::Io(std::io::Error::other("rusted"))),
            _ => Ok(()),
        });
        valve.run(Schedule::hz(500.0).handle_signals(false), (), |_, _| Ok(()))
    });
    let deadline = Instant::now() + Duration::from_secs(20);
    while monitor::lifecycle_get(&t.view(), "/valve").is_err() {
        assert!(Instant::now() < deadline, "the valve never appeared");
        std::thread::sleep(Duration::from_millis(2));
    }
    assert_eq!(
        set("/valve", Transition::Configure).unwrap_err(),
        "/valve failed to configure: its code failed and its run ends"
    );
    let ended = thread.join().unwrap().unwrap_err().to_string();
    assert!(ended.contains("its code for configure failed") && ended.contains("rusted"), "{ended}");
}

#[test]
fn services_are_listed_as_services_and_their_topics_stay_hidden() {
    let t = TestDomain::new();
    let mut source = interfaces();
    source.insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec").insert(
        "service_msgs/msg/ServiceEventInfo",
        "uint8 event_type\nbuiltin_interfaces/Time stamp\nchar[16] client_gid\nint64 sequence_number",
    );
    source.insert("t/srv/Ask", "string question\n---\nstring answer");
    let mut oracle = Component::builder("oracle").domain(t.domain()).interfaces(source).build().unwrap();
    let _server = oracle.serve_bytes("/ask", "t/srv/Ask", Options::default()).unwrap();
    let _client = oracle.client_bytes("/ask", "t/srv/Ask", Options::default()).unwrap();
    let view = t.view();
    assert_eq!(monitor::service_list(&view, true), "/ask [t/srv/Ask]\n");
    assert_eq!(monitor::service_list(&view, false), "/ask\n");
    // A component that only has services is still a component.
    assert_eq!(node_list(&t.domain()).unwrap(), "/oracle\n");
    let row = monitor::nodes(&view).into_iter().find(|n| n.node == "/oracle").unwrap();
    assert_eq!((row.inputs, row.outputs, row.services), (0, 0, 1));
    // Neither the service nor the topics it is made of are topics.
    assert_eq!(topic_list(&t.domain(), true).unwrap(), "");
    assert!(monitor::topics(None, &view).is_empty());
    assert!(!monitor::ps(&view).contains("_crom_"));
}

// What a daemon that holds the domain says of the network: written as cromd writes it, with
// the lock of the domain held, as by a daemon that runs (lines `key value`, as people read
// them, for short).
fn daemon_says(domain: &crom::Domain, lines: &str) -> Option<crom_shm::FileLock> {
    let mut n = crom::daemon_state::NetworkStatus::default();
    for line in lines.lines() {
        let (key, value) = line.split_once(' ').unwrap_or((line, ""));
        let list = |v: &str| match v {
            "all" => None,
            "nothing" => Some(vec![]),
            v => Some(v.split(',').map(str::to_string).collect()),
        };
        match key {
            "router" => n.reached = value == "reached",
            "at" => n.at = value.into(),
            "security" => n.security = value.into(),
            "restart" => n.restart = Some(value.into()),
            "export" => n.policy.export = list(value),
            "import" => n.policy.import = list(value),
            other => panic!("{other}"),
        }
    }
    n.write(domain).unwrap();
    crom_shm::FileLock::try_acquire(&domain.daemon_lock()).unwrap()
}

#[test]
fn why_and_the_map_say_when_cromd_does_not_reach_the_router_and_what_security_hides() {
    let t = TestDomain::new();
    t.outside(vec![]);
    let mut talker = t.component("/", "talker");
    let mut out = talker.connect_out_dyn("/chatter", TEXT, Options::default()).unwrap();
    out.set(&text("hello")).unwrap();

    // Reached, without security: nothing to say.
    let _held = daemon_says(&t.domain(), "router reached\nat tcp/localhost:7447\nsecurity off\n");
    let fine = monitor::why(&t.view(), "/chatter");
    assert!(!fine.contains("router"), "{fine}");
    assert!(monitor::why(&t.view(), "/none").ends_with("nobody declares this topic\n"));

    // Not reached, without security: maybe the router is secured.
    let _held = daemon_says(&t.domain(), "router not reached\nat tcp/localhost:7447\nsecurity off\n");
    let why = monitor::why(&t.view(), "/chatter");
    assert!(
        why.contains("  ! cromd does not reach the router (tcp/localhost:7447): ROS 2 nodes and other machines are out of reach; is it running? if it was started secured, cromd needs crom security enable\n"),
        "{why}"
    );
    let none = monitor::why(&t.view(), "/none");
    assert!(none.contains("nobody declares this topic (cromd does not reach the router"), "{none}");
    let map = crom_cli::livegraph::picture(None, &t.view(), false, false);
    assert!(
        map.contains("(cromd does not reach the router (tcp/localhost:7447): nothing outside this machine is seen)"),
        "{map}"
    );

    // Not reached, with security: the router has to be secured too.
    let _held = daemon_says(
        &t.domain(),
        "router not reached\nat as /s/session.json5 says\nsecurity on (crom security): /s/session.json5\n",
    );
    let why = monitor::why(&t.view(), "/chatter");
    assert!(
        why.contains("security is on (crom security): /s/session.json5: the router has to be started with it too"),
        "{why}"
    );
    let map = crom_cli::livegraph::picture(None, &t.view(), false, false);
    assert!(map.contains("security on: crom security says how"), "{map}");

    // Reached, with security: who has no certificate is not seen.
    let _held = daemon_says(
        &t.domain(),
        "router reached\nat tls/localhost:7447\nsecurity on (crom security): /s/session.json5\n",
    );
    assert!(!monitor::why(&t.view(), "/chatter").contains("  ! "));
    let none = monitor::why(&t.view(), "/none");
    assert!(
        none.contains("security is on: ROS 2 nodes without its certificates cannot join, and are not seen"),
        "{none}"
    );

    // A file left by a daemon that is gone says nothing.
    GraphSnapshot::remove(&t.dir);
    assert!(t.view().network.is_none());
}

#[test]
fn why_says_what_stays_on_this_machine_and_who_outside_waits_for_it() {
    let t = TestDomain::new();
    let mut controller = t.component("/", "controller");
    let mut base = t.component("/", "base");
    let mut cmd = controller.connect_out_dyn("/cmd_vel", TEXT, Options::default().local()).unwrap();
    let _reader = base.connect_in_dyn("/cmd_vel", TEXT, Options::default().local()).unwrap();
    cmd.set(&text("stop")).unwrap();

    // Nobody outside: a fact, not a problem.
    t.outside(vec![]);
    let quiet = monitor::why(&t.view(), "/cmd_vel");
    assert!(quiet.starts_with("/cmd_vel: nothing wrong found\n"), "{quiet}");
    assert!(quiet.contains("  - writer /controller: not sent outside, declared local by its component\n"), "{quiet}");
    assert!(quiet.contains("  - reader /base: not fed from outside, declared local by its component\n"), "{quiet}");

    // Somebody outside reads it, and somebody outside writes it: both are told.
    t.outside(vec![
        entry(GraphKind::Subscription, "", "/teleop_monitor", "/cmd_vel", TEXT),
        entry(GraphKind::Publisher, "", "/joystick", "/cmd_vel", TEXT),
    ]);
    let waiting = monitor::why(&t.view(), "/cmd_vel");
    assert!(
        waiting.contains("  ! read outside by /teleop_monitor [ros2], but nothing written here leaves this machine\n"),
        "{waiting}"
    );
    assert!(
        waiting.contains("  ! written outside by /joystick [ros2], but no reader here takes it from outside\n"),
        "{waiting}"
    );

    // The policy of the machine, as cromd says it.
    let mut odom = controller.connect_out_dyn("/odom", TEXT, Options::default()).unwrap();
    odom.set(&text("here")).unwrap();
    let _scan = base.connect_in_dyn("/scan", TEXT, Options::default()).unwrap();
    let _held = daemon_says(
        &t.domain(),
        "router reached\nat tcp/localhost:7447\nsecurity off\nexport /map*,/tf\nimport /goal_pose\n",
    );
    let odom_why = monitor::why(&t.view(), "/odom");
    assert!(
        odom_why.contains("  - writer /controller: not sent outside, this machine exports only /map*, /tf\n"),
        "{odom_why}"
    );
    let scan_why = monitor::why(&t.view(), "/scan");
    assert!(
        scan_why.contains("  - reader /base: not fed from outside, this machine imports only /goal_pose\n"),
        "{scan_why}"
    );
    // Everything allowed: nothing said.
    let _held = daemon_says(&t.domain(), "router reached\nat x\nsecurity off\nexport all\nimport all\n");
    assert!(!monitor::why(&t.view(), "/odom").contains("not sent outside"));
}

#[test]
fn the_graph_shows_what_stays_here_while_somebody_outside_waits_for_it() {
    let t = TestDomain::new();
    let mut controller = t.component("/", "controller");
    let mut cmd = controller.connect_out_dyn("/cmd_vel", TEXT, Options::default().local()).unwrap();
    let mut odom = controller.connect_out_dyn("/odom", TEXT, Options::default()).unwrap();
    cmd.set(&text("stop")).unwrap();
    odom.set(&text("here")).unwrap();

    // Nobody outside wants it: nothing to show.
    t.outside(vec![]);
    assert!(!monitor::graph(&t.view(), false).contains("kept"));

    // Somebody outside reads both: the open one would flow through cromd, the kept one is
    // an edge that carries nothing, and says why.
    t.outside(vec![
        entry(GraphKind::Subscription, "", "/teleop_monitor", "/cmd_vel", TEXT),
        entry(GraphKind::Publisher, "", "/joystick", "/scan", TEXT),
    ]);
    let mut base = t.component("/", "base");
    let _scan = base.connect_in_dyn("/scan", TEXT, Options::default().local()).unwrap();
    let table = monitor::graph(&t.view(), false);
    let kept: Vec<&str> = table.lines().filter(|l| l.ends_with("kept")).collect();
    assert_eq!(kept.len(), 2, "{table}");
    assert!(
        kept.iter()
            .any(|l| l.starts_with("/controller") && l.contains("/cmd_vel") && l.contains("/teleop_monitor [ros2]")),
        "{table}"
    );
    assert!(
        kept.iter().any(|l| l.starts_with("/joystick [ros2]") && l.contains("/scan") && l.contains("/base")),
        "{table}"
    );
    let dot = monitor::graph(&t.view(), true);
    assert!(dot.contains("[label=\"/cmd_vel (kept)\", style=dotted, color=orange]"), "{dot}");

    // On the live map: a link to look at, with nothing on it, and the reason in its detail.
    let model = crom_cli::livegraph::model::model(None, &t.view(), false);
    let link = model.links.iter().find(|l| l.name == "/cmd_vel (kept here)").expect("the kept link");
    assert_eq!((link.from.as_str(), link.to.as_str()), ("/controller", "/teleop_monitor [ros2]"));
    assert_eq!((link.health, link.rate), (crom_cli::livegraph::model::Health::Warn, 0.0));
    assert!(
        link.detail.iter().any(|d| d.contains("not sent outside, declared local by its component")),
        "{:?}",
        link.detail
    );
    assert!(
        link.detail
            .iter()
            .any(|d| d.contains("read outside by /teleop_monitor [ros2], but nothing written here leaves")),
        "{:?}",
        link.detail
    );
    let picture = crom_cli::livegraph::picture(None, &t.view(), false, false);
    assert!(picture.contains("kept here"), "{picture}");
}

#[test]
fn the_graph_tells_programs_the_type_of_every_end() {
    let t = TestDomain::new();
    let mut base = t.component("/", "base");
    let _scan = base.connect_in_dyn("/scan", TEXT, Options::default()).unwrap();
    let _cmd = base.connect_out_dyn("/cmd_vel", TEXT, Options::default().local()).unwrap();
    // The same topic with another type, and with the same one on another machine.
    t.outside(vec![
        entry(GraphKind::Publisher, "", "/lidar", "/scan", "t/msg/Count"),
        entry(GraphKind::Subscription, "robot-b", "/logger", "/scan", TEXT),
        entry(GraphKind::ServiceServer, "", "/lidar", "/reset", "t/srv/Reset"),
    ]);
    let ends = |view: &View, all: bool| -> Vec<String> {
        let said = crom::system::answers::graph(None, view, all);
        let mut lines: Vec<String> = said
            .get("ends")
            .unwrap()
            .as_list()
            .unwrap()
            .iter()
            .map(|e| {
                let word = |k: &str| match e.get(k).unwrap() {
                    crom::system::json::Value::Bool(b) => b.to_string(),
                    crom::system::json::Value::Null => "-".to_string(),
                    v => v.as_str().unwrap().to_string(),
                };
                ["topic", "node", "writes", "type", "origin", "machine", "alive", "kept"].map(word).join(" ")
            })
            .collect();
        lines.sort();
        lines
    };
    let mut view = t.view();
    assert_eq!(
        ends(&view, false),
        [
            "/cmd_vel /base true t/msg/Text here - true true",
            "/scan /base false t/msg/Text here - true false",
            "/scan /lidar true t/msg/Count ros2 - true false",
            "/scan /logger false t/msg/Text crom robot-b true false",
        ]
    );
    assert!(ends(&view, true).len() >= 4);
    // What a process that is gone left is said to be so.
    view.alive_pids = Some(Default::default());
    assert_eq!(ends(&view, false).iter().filter(|l| l.contains(" here - false ")).count(), 2);
    // Without a daemon, only what is here.
    view.outside = None;
    assert_eq!(ends(&view, false).len(), 2);
}

#[test]
fn why_says_when_the_access_rules_keep_out_what_a_machine_publishes() {
    let t = TestDomain::new();
    let mut base = t.component("/", "base");
    let _cmd = base.connect_in_dyn("/cmd_vel", TEXT, Options::default()).unwrap();
    t.outside(vec![entry(GraphKind::Publisher, "", "/teleop", "/cmd_vel", TEXT)]);
    let mut view = t.view();
    let plain = monitor::why(&view, "/cmd_vel");
    assert!(plain.contains("none of their data has arrived here yet") && !plain.contains("access rules"), "{plain}");
    view.access = vec![
        "laptop publish /goal_pose, /initialpose".into(),
        "laptop subscribe /odom".into(),
        "tablet publish /cmd_*".into(),
        "kiosk publish nothing".into(),
    ];
    let why = monitor::why(&view, "/cmd_vel");
    assert!(
        why.contains("  ! the access rules of this system do not let it in from laptop (it may publish only /goal_pose, /initialpose), kiosk (it may publish only nothing): a node there is seen, its data is not\n"),
        "{why}"
    );
    assert!(!why.contains("tablet"), "the tablet may publish /cmd_*: {why}");
}

// Verifies SR-26.
#[test]
fn a_component_taken_out_by_its_misses_says_why() {
    let t = TestDomain::new();
    let mut worker = t.component("/robot", "worker");
    let slow = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(true));
    let s = slow.clone();
    let thread = std::thread::spawn(move || {
        let schedule = crom::Schedule::hz(200.0)
            .deadline(Duration::from_millis(2))
            .on_miss(crom::Miss::Deactivate, 1, 1)
            .handle_signals(false);
        worker
            .run(schedule, (), |_, ()| {
                if s.load(Ordering::SeqCst) {
                    std::thread::sleep(Duration::from_millis(6));
                }
                Ok(())
            })
            .unwrap()
    });
    let deadline = Instant::now() + Duration::from_secs(20);
    let line = loop {
        let ps = monitor::ps(&t.view());
        if let Some(line) = ps.lines().find(|l| l.starts_with("/robot/worker ") && l.contains("(deactivated")) {
            break line.to_string();
        }
        assert!(Instant::now() < deadline, "never deactivated: {ps}");
        std::thread::sleep(Duration::from_millis(5));
    };
    assert!(line.contains("(deactivated: deadline: 1 of the last 1 cycles over 2ms): 200 Hz, "), "{line}");
    let json = monitor::ps_json(&t.view());
    assert!(json.contains("\"cause\":\"deactivated: deadline: 1 of the last 1 cycles over 2ms\""), "{json}");
    // Shut down from outside: the run ends.
    slow.store(false, Ordering::SeqCst);
    let path = crom_shm::scan_status(&t.domain().status_dir())
        .unwrap()
        .into_iter()
        .find(|(_, i)| i.name == "/robot/worker")
        .unwrap()
        .0;
    crom_shm::request(&path, crom::Transition::Shutdown as u64, Duration::from_secs(5)).unwrap();
    assert_eq!(thread.join().unwrap().stop, crom::Stop::Finalized);
}

#[test]
fn programs_are_told_every_node_service_action_and_topic_and_where_it_comes_from() {
    // D-125: what `crom node list`, `service list`, `action list` and `topic list` say with
    // --json, for a tool: a component here, a ROS 2 node, and a component of another machine.
    let t = TestDomain::new();
    let mut here = t.component("/", "planner");
    let _plan = here.connect_out_dyn("/plan", "t/msg/Count", Options::default()).unwrap();
    t.outside(vec![
        entry(GraphKind::Node, "", "/ros_driver", "", ""),
        entry(GraphKind::Publisher, "", "/ros_driver", "/plan", "t/msg/Count"),
        entry(GraphKind::Publisher, "", "/ros_driver", "/odom", "nav_msgs/msg/Odometry"),
        entry(GraphKind::ServiceServer, "", "/ros_driver", "/reset", "std_srvs/srv/Empty"),
        entry(GraphKind::Node, "robot2", "/far", "", ""),
        entry(GraphKind::ServiceServer, "robot2", "/far", "/reset", "std_srvs/srv/Empty"),
        entry(GraphKind::ServiceServer, "", "/ros_driver", "/dock/_action/send_goal", "nav2_msgs/srv/Dock_SendGoal"),
    ]);
    let ask = |what: &str| crom::system::json::parse(&crom::system::answer(&t.domain(), what, None).unwrap()).unwrap();
    let field = |v: &crom::system::json::Value, k: &str| v.get(k).and_then(|x| x.as_str()).map(str::to_string);
    let strs = |v: &crom::system::json::Value, k: &str| -> Vec<String> {
        v.get(k)
            .and_then(|x| x.as_list())
            .unwrap_or_default()
            .iter()
            .filter_map(|s| s.as_str().map(str::to_string))
            .collect()
    };

    let nodes = ask("node list");
    let nodes: Vec<(String, String, Option<String>)> = nodes
        .get("nodes")
        .and_then(|n| n.as_list())
        .unwrap()
        .iter()
        .map(|n| (field(n, "name").unwrap(), field(n, "origin").unwrap(), field(n, "machine")))
        .collect();
    assert_eq!(
        nodes,
        [
            ("/far".to_string(), "crom".to_string(), Some("robot2".to_string())),
            ("/planner".to_string(), "crom".to_string(), Some("local".to_string())),
            ("/ros_driver".to_string(), "ros2".to_string(), None),
        ]
    );

    let services = ask("service list");
    let reset = &services.get("services").and_then(|s| s.as_list()).unwrap()[0];
    assert_eq!(field(reset, "name").as_deref(), Some("/reset"));
    assert_eq!(strs(reset, "types"), ["std_srvs/srv/Empty"]);
    assert_eq!(strs(reset, "origins"), ["crom", "ros2"], "served by both");
    assert_eq!(
        services.get("services").and_then(|s| s.as_list()).unwrap().len(),
        1,
        "parts of actions are no services"
    );

    let actions = ask("action list");
    let dock = &actions.get("actions").and_then(|s| s.as_list()).unwrap()[0];
    assert_eq!(
        (field(dock, "name").as_deref(), strs(dock, "types")),
        (Some("/dock"), vec!["nav2_msgs/action/Dock".to_string()])
    );
    assert_eq!(strs(dock, "origins"), ["ros2"]);

    let topics = ask("topic list");
    let topics = topics.get("topics").and_then(|s| s.as_list()).unwrap();
    let origins_of =
        |name: &str| strs(topics.iter().find(|t| field(t, "name").as_deref() == Some(name)).unwrap(), "origins");
    assert_eq!(origins_of("/plan"), ["crom", "ros2"]);
    assert_eq!(origins_of("/odom"), ["ros2"]);

    // The text of the commands comes from the same answers.
    assert_eq!(node_list(&t.domain()).unwrap(), "/far\n/planner\n/ros_driver\n");
}
