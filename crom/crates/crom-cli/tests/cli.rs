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

//! Tests of the `crom` command, subcommand by subcommand.

use crom::{Component, Domain, Options, Value};
use crom_cli::{format_message, node_list, parse, topic_echo, topic_hz, topic_info, topic_list, Command, Limits};
use crom_idl::{MemorySource, Registry};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::Duration;

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-cli-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(5, &self.dir).unwrap()
    }

    fn component(&self, namespace: &str, name: &str) -> Component<MemorySource> {
        Component::builder(name).namespace(namespace).domain(self.domain()).interfaces(interfaces()).build().unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    s.insert("t/msg/Text", "string data")
        .insert("t/msg/Stamp", "int32 sec\nuint32 nanosec")
        .insert("t/msg/Point", "float64 x\nfloat64 y")
        .insert("t/msg/Scan", "Stamp stamp\nstring frame_id\nfloat32[] ranges\nuint8[] raw\nPoint[] points\nPoint[] none\nbool ok\nint8 level");
    s
}

fn text(s: &str) -> Value {
    Value::Struct(vec![Value::String(s.into())])
}

fn args(words: &[&str]) -> Vec<String> {
    words.iter().map(|s| s.to_string()).collect()
}

const NO_LIMIT: Limits = Limits { count: None, timeout: None };

#[test]
fn command_line_parsing() {
    assert_eq!(parse(&args(&[])), Ok(Command::Help));
    for help in ["help", "--help", "-h"] {
        assert_eq!(parse(&args(&[help])), Ok(Command::Help));
    }
    assert_eq!(parse(&args(&["node", "list"])), Ok(Command::NodeList));
    assert_eq!(parse(&args(&["topic", "list"])), Ok(Command::TopicList { with_types: false }));
    assert_eq!(parse(&args(&["topic", "list", "-t"])), Ok(Command::TopicList { with_types: true }));
    assert_eq!(parse(&args(&["topic", "info", "/scan"])), Ok(Command::TopicInfo { topic: "/scan".into() }));
    assert_eq!(
        parse(&args(&["topic", "echo", "/scan"])),
        Ok(Command::TopicEcho { topic: "/scan".into(), ros_type: None, limits: NO_LIMIT })
    );
    assert_eq!(
        parse(&args(&["topic", "echo", "/scan", "t/msg/Scan", "--once", "--timeout", "2.5"])),
        Ok(Command::TopicEcho {
            topic: "/scan".into(),
            ros_type: Some("t/msg/Scan".into()),
            limits: Limits { count: Some(1), timeout: Some(Duration::from_millis(2500)) },
        })
    );
    assert_eq!(
        parse(&args(&["topic", "echo", "/scan", "--count", "7"])),
        Ok(Command::TopicEcho {
            topic: "/scan".into(),
            ros_type: None,
            limits: Limits { count: Some(7), timeout: None }
        })
    );
    assert_eq!(
        parse(&args(&["topic", "hz", "/scan", "--window", "50"])),
        Ok(Command::TopicHz {
            topic: "/scan".into(),
            ros_type: None,
            limits: Limits { count: Some(50), timeout: None }
        })
    );
    for bad in [
        &["topic"][..],
        &["topic", "info"],
        &["topic", "info", "--x"],
        &["topic", "list", "-x"],
        &["topic", "echo"],
        &["topic", "echo", "/a", "--count"],
        &["topic", "echo", "/a", "--count", "x"],
        &["topic", "echo", "/a", "--count", "-1"],
        &["topic", "echo", "/a", "--window", "3"],
        &["topic", "hz", "/a", "--once"],
        &["topic", "echo", "/a", "t/msg/A", "t/msg/B"],
        &["topic", "echo", "/a", "--timeout"],
        &["topic", "echo", "/a", "--bogus"],
        &["node"],
        &["nodes", "list"],
        &["topic", "delete", "/a"],
    ] {
        assert!(parse(&args(bad)).is_err(), "{bad:?} should be rejected");
    }
    assert!(crom_cli::usage().contains("topic echo") && crom_cli::usage().contains("ROS_DOMAIN_ID"));
}

#[test]
fn listing_nodes_and_topics() {
    let t = TestDomain::new();
    assert_eq!(node_list(&t.domain()).unwrap(), "", "an empty domain lists nothing");
    assert_eq!(topic_list(&t.domain(), true).unwrap(), "");

    let mut driver = t.component("/robot", "driver");
    let mut planner = t.component("/", "planner");
    let _scan = driver.connect_out_dyn("scan", "t/msg/Scan", Options::default()).unwrap();
    let _status = driver.connect_out_dyn("/status", "t/msg/Text", Options::default()).unwrap();
    let _in = planner.connect_in_dyn("/robot/scan", "t/msg/Scan", Options::default()).unwrap();

    assert_eq!(node_list(&t.domain()).unwrap(), "/planner\n/robot/driver\n");
    assert_eq!(topic_list(&t.domain(), false).unwrap(), "/robot/scan\n/status\n");
    assert_eq!(topic_list(&t.domain(), true).unwrap(), "/robot/scan [t/msg/Scan]\n/status [t/msg/Text]\n");
}

#[test]
fn topic_information() {
    let t = TestDomain::new();
    let mut driver = t.component("/robot", "driver");
    let mut planner = t.component("/", "planner");
    let options = Options { capacity: 4096, depth: 5, reliable: false, transient_local: true, ..Options::default() };
    let mut out = driver.connect_out_bytes("/scan", "t/msg/Scan", options).unwrap();
    let _a = planner.connect_in_dyn("/scan", "t/msg/Scan", Options::default()).unwrap();
    let _b = planner.connect_in_dyn("/scan", "t/msg/Scan", Options::default()).unwrap();

    let info = topic_info(&t.domain(), "/scan").unwrap();
    let pid = std::process::id();
    assert!(info.starts_with("Type: t/msg/Scan\nType hash: RIHS01_"), "{info}");
    assert!(info.contains("Publishers: 1\n"), "{info}");
    assert!(
        info.contains(&format!(
            "  /robot/driver (pid {pid}, capacity 4096 B, grows, best effort, transient local, depth 5)\n"
        )),
        "{info}"
    );
    assert!(info.contains("Subscribers: 2\n"), "{info}");
    assert_eq!(
        info.matches(&format!("  /planner (pid {pid}, capacity 4096 B, reliable, volatile, depth 10)\n")).count(),
        2
    );

    // A message larger than its memory: made again, larger, and it says so.
    let mut big = vec![0u8; 10_000];
    big[1] = 1;
    out.set(&big).unwrap();
    let info = topic_info(&t.domain(), "/scan").unwrap();
    assert!(info.contains("capacity 16384 B, grows, made again once, best effort"), "{info}");
    big.resize(20_000, 0);
    out.set(&big).unwrap();
    let info = topic_info(&t.domain(), "/scan").unwrap();
    assert!(info.contains("capacity 32768 B, grows, made again 2 times, best effort"), "{info}");
    // A fixed one says that.
    let fixed = Options { fixed: true, ..options };
    let _kept = driver.connect_out_bytes("/scan", "t/msg/Scan", fixed).unwrap();
    let info = topic_info(&t.domain(), "/scan").unwrap();
    assert!(info.contains("capacity 4096 B, fixed, best effort"), "{info}");

    let err = topic_info(&t.domain(), "/nothing").unwrap_err();
    assert!(err.contains("/nothing"), "{err}");
}

#[test]
fn message_formatting() {
    let mut registry = Registry::new(interfaces());
    let point = |x: f64, y: f64| Value::Struct(vec![Value::F64(x), Value::F64(y)]);
    let scan = Value::Struct(vec![
        Value::Struct(vec![Value::I32(12), Value::U32(500)]),
        Value::String("base \"laser\"".into()),
        Value::List(vec![Value::F32(0.5), Value::F32(1.0)]),
        Value::Bytes((0..40).collect()),
        Value::List(vec![point(1.0, -2.5), point(3.0, 4.0)]),
        Value::List(vec![]),
        Value::Bool(true),
        Value::I8(-3),
    ]);
    let expected = "\
stamp:
  sec: 12
  nanosec: 500
frame_id: \"base \\\"laser\\\"\"
ranges: [0.5, 1.0]
raw: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, ... (40 in total)]
points:
- x: 1.0
  y: -2.5
- x: 3.0
  y: 4.0
none: []
ok: true
level: -3
";
    assert_eq!(format_message(&mut registry, "t/msg/Scan", &scan).unwrap(), expected);

    // Long lists of structures are cut too, saying how many there were.
    let many = Value::Struct(vec![
        Value::Struct(vec![Value::I32(0), Value::U32(0)]),
        Value::String(String::new()),
        Value::List(vec![]),
        Value::Bytes(vec![]),
        Value::List((0..20).map(|i| point(i as f64, 0.0)).collect()),
        Value::List(vec![]),
        Value::Bool(false),
        Value::I8(0),
    ]);
    let out = format_message(&mut registry, "t/msg/Scan", &many).unwrap();
    assert_eq!(out.matches("- x: ").count(), 16);
    assert!(out.contains("# ... 20 elements in total\n"), "{out}");
    assert!(out.contains("raw: []\n"));

    assert!(format_message(&mut registry, "t/msg/Missing", &scan).is_err());
    assert!(format_message(&mut registry, "t/msg/Scan", &Value::U8(1)).is_err());
}

// A writer publishing texts at a fixed rate until told to stop.
fn talker(t: &TestDomain, topic: &'static str, period: Duration) -> (Arc<AtomicBool>, std::thread::JoinHandle<()>) {
    named_talker(t, "talker", "message", topic, period)
}

// The same, with the node name and the text of its messages given.
fn named_talker(
    t: &TestDomain,
    name: &str,
    word: &'static str,
    topic: &'static str,
    period: Duration,
) -> (Arc<AtomicBool>, std::thread::JoinHandle<()>) {
    let stop = Arc::new(AtomicBool::new(false));
    let stop2 = stop.clone();
    let mut c = t.component("/", name);
    // With a history: a command that is kept off the processor for a while misses nothing.
    let mut out = c.connect_out_dyn(topic, "t/msg/Text", Options { history: 32, ..Options::default() }).unwrap();
    let handle = std::thread::spawn(move || {
        let mut rate = crom::Rate::from_period(period);
        let mut n = 0u64;
        while !stop2.load(Ordering::SeqCst) {
            n += 1;
            out.set(&text(&format!("{word} {n}"))).unwrap();
            rate.sleep();
        }
    });
    (stop, handle)
}

#[test]
fn echo_prints_messages_until_its_limit() {
    let t = TestDomain::new();
    let (stop, handle) = talker(&t, "/chatter", Duration::from_millis(5));
    let mut cli = t.component("/", "cli");
    let mut registry = Registry::new(interfaces());

    let mut printed = Vec::new();
    let limits = Limits { count: Some(3), timeout: Some(Duration::from_secs(10)) };
    let n = topic_echo(&mut cli, &mut registry, "/chatter", None, limits, |s| printed.push(s.to_string())).unwrap();
    assert_eq!(n, 3);
    assert_eq!(printed.len(), 3);
    for block in &printed {
        assert!(block.starts_with("data: \"message "), "{block}");
        assert!(block.ends_with("\"\n---\n"), "{block}");
    }
    // The command left the domain: its subscription is gone.
    assert!(topic_info(&t.domain(), "/chatter").unwrap().contains("Subscribers: 0\n"));
    stop.store(true, Ordering::SeqCst);
    handle.join().unwrap();
}

#[test]
fn echo_prints_every_writer_of_a_topic() {
    let t = TestDomain::new();
    // Two writers with the same period: their messages come in pairs, almost at once.
    let (stop_a, handle_a) = named_talker(&t, "left", "left", "/shared", Duration::from_millis(10));
    let (stop_b, handle_b) = named_talker(&t, "right", "right", "/shared", Duration::from_millis(10));
    let mut cli = t.component("/", "cli");
    let mut registry = Registry::new(interfaces());
    let mut printed = Vec::new();
    let limits = Limits { count: Some(80), timeout: Some(Duration::from_secs(20)) };
    let n = topic_echo(&mut cli, &mut registry, "/shared", None, limits, |s| printed.push(s.to_string())).unwrap();
    for stop in [stop_a, stop_b] {
        stop.store(true, Ordering::SeqCst);
    }
    handle_a.join().unwrap();
    handle_b.join().unwrap();
    assert_eq!((n, printed.len()), (80, 80), "the limit holds even when messages come in pairs");

    // Each writer is printed without gaps: neither hides the other.
    for word in ["left", "right"] {
        let prefix = format!("data: \"{word} ");
        let numbers: Vec<u64> =
            printed.iter().filter_map(|block| block.strip_prefix(&prefix)?.split('"').next()?.parse().ok()).collect();
        assert!(numbers.len() >= 20, "{word}: {numbers:?}");
        assert!(numbers.windows(2).all(|w| w[1] == w[0] + 1), "{word} skipped messages: {numbers:?}");
    }
    // Writers and command are gone: nothing declares the topic any more.
    assert!(topic_info(&t.domain(), "/shared").is_err());
}

#[test]
fn hz_adds_up_the_writers_of_a_topic() {
    let t = TestDomain::new();
    let (stop_a, handle_a) = named_talker(&t, "left", "left", "/both", Duration::from_millis(20));
    let (stop_b, handle_b) = named_talker(&t, "right", "right", "/both", Duration::from_millis(20));
    let info = topic_info(&t.domain(), "/both").unwrap();
    assert!(info.contains("Publishers: 2\n") && info.contains("/left (") && info.contains("/right ("), "{info}");
    let mut cli = t.component("/", "cli");
    let rate =
        topic_hz(&mut cli, "/both", None, Limits { count: Some(100), timeout: Some(Duration::from_secs(20)) }).unwrap();
    for stop in [stop_a, stop_b] {
        stop.store(true, Ordering::SeqCst);
    }
    handle_a.join().unwrap();
    handle_b.join().unwrap();
    // Two writers at 50 Hz are a topic at 100 Hz, and their independent sequences are not gaps.
    assert_eq!(rate.messages, 100);
    assert_eq!(rate.skipped, 0, "{rate:?}");
    assert!((80.0..=120.0).contains(&rate.hz), "expected about 100 Hz, measured {}", rate.hz);
    assert!(rate.max_period < 0.2, "{rate:?}");
}

#[test]
fn echo_without_data_ends_at_the_timeout() {
    let t = TestDomain::new();
    let mut cli = t.component("/", "cli");
    let mut registry = Registry::new(interfaces());
    let limits = Limits { count: Some(1), timeout: Some(Duration::from_millis(150)) };
    let start = std::time::Instant::now();
    // Nobody declares the topic: the type must be given.
    let n = topic_echo(&mut cli, &mut registry, "/silent", Some("t/msg/Text"), limits, |_| panic!("nothing to print"))
        .unwrap();
    assert_eq!(n, 0);
    assert!(start.elapsed() >= Duration::from_millis(150) && start.elapsed() < Duration::from_secs(3));

    let err = topic_echo(&mut cli, &mut registry, "/silent", None, limits, |_| {}).unwrap_err();
    assert!(err.contains("give its type"), "{err}");
    let err = topic_echo(&mut cli, &mut registry, "/silent", Some("t/msg/Nope"), limits, |_| {}).unwrap_err();
    assert!(err.contains("t/msg/Nope"), "{err}");
    let err = topic_echo(&mut cli, &mut registry, "bad name!", Some("t/msg/Text"), limits, |_| {}).unwrap_err();
    assert!(err.contains("bad name!"), "{err}");
}

#[test]
fn hz_measures_the_publishing_rate() {
    let t = TestDomain::new();
    let (stop, handle) = talker(&t, "/fast", Duration::from_millis(10));
    let mut cli = t.component("/", "cli");
    let rate =
        topic_hz(&mut cli, "/fast", None, Limits { count: Some(60), timeout: Some(Duration::from_secs(20)) }).unwrap();
    stop.store(true, Ordering::SeqCst);
    handle.join().unwrap();

    assert_eq!(rate.messages, 60);
    assert!((80.0..=120.0).contains(&rate.hz), "expected about 100 Hz, measured {}", rate.hz);
    assert!(rate.min_period > 0.0 && rate.min_period <= rate.max_period, "{rate:?}");
    assert!(rate.max_period < 0.2, "{rate:?}");
    let report = rate.report();
    assert!(report.starts_with("average rate: ") && report.contains("messages: 60"), "{report}");
}

#[test]
fn hz_without_enough_messages_says_so() {
    let t = TestDomain::new();
    let mut c = t.component("/", "once");
    let mut out = c.connect_out_dyn("/once", "t/msg/Text", Options::default()).unwrap();
    out.set(&text("only one")).unwrap();
    let mut cli = t.component("/", "cli");
    let limits = Limits { count: None, timeout: Some(Duration::from_millis(150)) };
    // What was published before the command started is not a message of the measurement.
    let rate = topic_hz(&mut cli, "/once", None, limits).unwrap();
    assert_eq!((rate.messages, rate.skipped, rate.hz), (0, 0, 0.0));
    // One message during it is not enough for a rate.
    let rate = std::thread::scope(|scope| {
        scope.spawn(|| {
            std::thread::sleep(Duration::from_millis(50));
            out.set(&text("one more")).unwrap();
        });
        topic_hz(&mut cli, "/once", None, limits).unwrap()
    });
    assert_eq!((rate.messages, rate.skipped, rate.hz), (1, 0, 0.0));
    assert_eq!(rate.report(), "no rate: 1 message(s) received\n");
    let none = topic_hz(&mut cli, "/empty", Some("t/msg/Text"), limits).unwrap();
    assert_eq!(none.report(), "no rate: 0 message(s) received\n");
    assert!(topic_hz(&mut cli, "/undeclared", None, limits).is_err());
}

#[test]
fn generating_cpp_headers() {
    use crom_cli::generate_cpp;
    assert_eq!(
        parse(&args(&["generate", "cpp", "--out", "/tmp/x", "t/msg/Scan", "t/msg/Text"])),
        Ok(Command::GenerateCpp {
            out: "/tmp/x".into(),
            types: vec!["t/msg/Scan".into(), "t/msg/Text".into()],
            all: false
        })
    );
    assert_eq!(
        parse(&args(&["generate", "cpp", "--all", "--out", "d"])),
        Ok(Command::GenerateCpp { out: "d".into(), types: vec![], all: true })
    );
    assert_eq!(
        parse(&args(&["generate", "ada", "--out", "d", "t/msg/Text"])),
        Ok(Command::GenerateAda { out: "d".into(), types: vec!["t/msg/Text".into()], all: false })
    );
    for bad in [
        &["generate"][..],
        &["generate", "rust", "--out", "d", "t/msg/Text"],
        &["generate", "cpp"],
        &["generate", "cpp", "t/msg/Text"],
        &["generate", "cpp", "--out"],
        &["generate", "cpp", "--out", "--all"],
        &["generate", "cpp", "--out", "d"],
        &["generate", "cpp", "--out", "d", "--all", "t/msg/Text"],
        &["generate", "cpp", "--out", "d", "--fast", "t/msg/Text"],
    ] {
        assert!(parse(&args(bad)).is_err(), "{bad:?} should be rejected");
    }

    let dir = PathBuf::from(format!("/dev/shm/crom-cli-gen-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let none = |why: &str| panic!("nothing should be skipped: {why}");
    // By name: the types asked for, with the ones they contain.
    let done = generate_cpp(interfaces(), &[], &dir, &["t/msg/Scan".to_string()], false, none).unwrap();
    assert_eq!(done, "t/msg/Scan\n");
    let mut files: Vec<String> = std::fs::read_dir(dir.join("crom/t/msg"))
        .unwrap()
        .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
        .collect();
    files.sort();
    assert_eq!(files, ["point.hpp", "scan.hpp", "stamp.hpp"]);
    assert!(std::fs::read_to_string(dir.join("crom/t/msg/scan.hpp")).unwrap().contains("struct Scan"));
    // By name, a type that cannot be generated is an error.
    let err = generate_cpp(interfaces(), &[], &dir, &["t/msg/Missing".to_string()], false, none).unwrap_err();
    assert!(err.contains("t/msg/Missing"), "{err}");

    // All: what cannot be generated is reported and the rest is done.
    let mut source = interfaces();
    source.insert("t/msg/Broken", "int32 count abc");
    let installed: Vec<String> = ["t/msg/Text", "t/msg/Broken", "t/msg/Point"].iter().map(|s| s.to_string()).collect();
    let mut skipped = Vec::new();
    let done = generate_cpp(source, &installed, &dir, &[], true, |why| skipped.push(why.to_string())).unwrap();
    assert_eq!(done, "t/msg/Text\nt/msg/Point\n");
    assert_eq!(skipped.len(), 1);
    assert!(skipped[0].starts_with("t/msg/Broken: ") && skipped[0].contains("default value"), "{skipped:?}");
    assert!(dir.join("crom/t/msg/text.hpp").exists() && !dir.join("crom/t/msg/broken.hpp").exists());

    // A whole package, and only it: what it contains of other packages is told, not written.
    let mut two = MemorySource::new();
    two.insert("base/msg/Stamp", "int32 sec")
        .insert("base/msg/Broken", "int32 count abc")
        .insert("robot/msg/Pose", "base/Stamp stamp\nfloat64 x")
        .insert("robot/msg/Path", "Pose[] poses")
        .insert("robot/srv/Go", "Pose target\n---\nbool ok")
        // What every service contains, as ROS 2 defines it.
        .insert("service_msgs/msg/ServiceEventInfo", "uint8 event_type\nint64 sequence_number");
    let in_two: Vec<String> = ["base/msg/Stamp", "base/msg/Broken", "robot/msg/Pose", "robot/msg/Path", "robot/srv/Go"]
        .iter()
        .map(|s| s.to_string())
        .collect();
    let package_dir = dir.join("package");
    let depends = crom_cli::generate_cpp_package(two.clone(), &in_two, &package_dir, "robot", none).unwrap();
    assert_eq!(depends, ["base", "service_msgs"]);
    assert!(
        package_dir.join("crom/robot/msg/pose.hpp").exists() && package_dir.join("crom/robot/msg/path.hpp").exists()
    );
    assert!(
        package_dir.join("crom/robot/srv/go.hpp").exists()
            && package_dir.join("crom/robot/srv/go__request.hpp").exists()
    );
    assert!(!package_dir.join("crom/base").exists(), "the types of another package are its own business");
    // With the conversions to and from the types of ROS 2 (D-93).
    assert!(package_dir.join("crom/ros/robot/msg/pose.hpp").exists() && !package_dir.join("crom/ros/base").exists());
    assert!(std::fs::read_to_string(package_dir.join("crom/robot/msg/pose.hpp"))
        .unwrap()
        .contains("#include \"crom/base/msg/stamp.hpp\""));
    // One that needs nobody; what cannot be generated is said and the rest is done.
    let mut skipped = Vec::new();
    let depends =
        crom_cli::generate_cpp_package(two.clone(), &in_two, &package_dir, "base", |why| skipped.push(why.to_string()));
    assert_eq!(depends.unwrap(), Vec::<String>::new());
    assert!(skipped.len() == 1 && skipped[0].starts_with("base/msg/Broken: "), "{skipped:?}");
    assert!(
        package_dir.join("crom/base/msg/stamp.hpp").exists() && !package_dir.join("crom/base/msg/broken.hpp").exists()
    );
    // A package that is not there, or of which nothing can be made, is an error.
    let err = crom_cli::generate_cpp_package(two.clone(), &in_two, &package_dir, "nowhere", none).unwrap_err();
    assert!(err.contains("no interfaces of 'nowhere' are installed"), "{err}");
    let only_broken: Vec<String> = vec!["base/msg/Broken".to_string()];
    let err = crom_cli::generate_cpp_package(two.clone(), &only_broken, &package_dir, "base", |_| {}).unwrap_err();
    assert!(err.contains("none of the interfaces of 'base' can be generated"), "{err}");
    assert_eq!(
        parse(&args(&["generate", "cpp", "--out", "d", "--package", "sensor_msgs"])),
        Ok(Command::GeneratePackage { out: "d".into(), package: "sensor_msgs".into(), rust: false, quiet: false })
    );
    assert!(parse(&args(&["generate", "cpp", "--out", "d", "--package"])).is_err());

    // The crate of a package, for Rust (D-136): its own types, the others from their crates.
    let crate_dir = dir.join("crate");
    let depends = crom_cli::generate_rust_package(two.clone(), &in_two, &crate_dir, "robot", none).unwrap();
    assert_eq!(depends, ["base"], "a service needs no event type in Rust");
    let manifest = std::fs::read_to_string(crate_dir.join("Cargo.toml")).unwrap();
    assert!(manifest.contains("name = \"crom_robot\"") && manifest.contains("crom_base = \"0.0.1\""), "{manifest}");
    let lib = std::fs::read_to_string(crate_dir.join("src/lib.rs")).unwrap();
    assert!(
        lib.contains("pub stamp: ::crom_base::msg::Stamp,") && lib.contains("impl ::crom::Service for Go {"),
        "{lib}"
    );
    let mut skipped = Vec::new();
    let base = crate_dir.join("base");
    assert!(crom_cli::generate_rust_package(two.clone(), &in_two, &base, "base", |why| skipped.push(why.to_string()))
        .unwrap()
        .is_empty());
    assert!(skipped.len() == 1 && skipped[0].starts_with("base/msg/Broken: "), "{skipped:?}");
    assert!(crom_cli::generate_rust_package(two.clone(), &in_two, &base, "nowhere", none).is_err());
    assert_eq!(
        parse(&args(&["generate", "rust", "--out", "d", "--package", "std_msgs"])),
        Ok(Command::GeneratePackage { out: "d".into(), package: "std_msgs".into(), rust: true, quiet: false })
    );
    assert!(parse(&args(&["generate", "rust", "--out", "d", "std_msgs/msg/String"])).is_err());

    // Ada: the same, with the package of each type next to its name.
    let ada = dir.join("ada");
    let mut skipped = Vec::new();
    let done = crom_cli::generate_ada(
        {
            let mut s = interfaces();
            s.insert("t/msg/Broken", "int32 count abc");
            s
        },
        &installed,
        &ada,
        &[],
        true,
        |why| skipped.push(why.to_string()),
    )
    .unwrap();
    assert_eq!(done, "t/msg/Text T.Text\nt/msg/Point T.Point\n");
    assert_eq!(skipped.len(), 1);
    assert!(ada.join("t-text.ads").exists() && ada.join("t-text.adb").exists() && ada.join("t.ads").exists());
    let none = |why: &str| panic!("nothing should be skipped: {why}");
    assert!(crom_cli::generate_ada(interfaces(), &[], &ada, &["t/msg/Missing".to_string()], false, none).is_err());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn the_trace_commands() {
    use crom_cli::trace::{self, Rec};
    use crom_cli::TraceAction;
    let words = |text: &str| parse(&text.split_whitespace().map(String::from).collect::<Vec<_>>());
    assert_eq!(words("clock"), Ok(Command::Clock));
    assert_eq!(words("clock pin sim"), Ok(Command::ClockPin(Some("sim".into()))));
    assert_eq!(words("clock pin system"), Ok(Command::ClockPin(Some("system".into()))));
    assert_eq!(words("clock unpin"), Ok(Command::ClockPin(None)));
    assert!(words("clock pin").is_err() && words("clock pin replay").is_err());
    // A world of Gazebo, driven in lockstep: 'default' unless named, with a name of ROS 2.
    assert_eq!(words("clock pin gazebo"), Ok(Command::ClockPin(Some("gazebo default".into()))));
    assert_eq!(words("clock pin gazebo small_house"), Ok(Command::ClockPin(Some("gazebo small_house".into()))));
    let wrong = words("clock pin gazebo 2house").unwrap_err();
    assert!(wrong.contains("not the name of a world"), "{wrong}");
    assert!(words("clock pin gazebo a/b").is_err() && words("clock pin gazebo a b").is_err());
    assert_eq!(
        words("trace stats"),
        Ok(Command::Trace { action: TraceAction::Stats { json: false }, seconds: None, file: None, machine: None })
    );
    assert_eq!(
        words("trace record --out t.json --format perfetto --seconds 3 --machine robot"),
        Ok(Command::Trace {
            action: TraceAction::Record { out: "t.json".into(), perfetto: true },
            seconds: Some(3.0),
            file: None,
            machine: Some("robot".into())
        })
    );
    assert!(words("trace stats --machine").is_err());
    assert!(words("trace stats --machine robot --file t.txt").is_err());
    assert_eq!(
        words("trace stats"),
        Ok(Command::Trace { action: TraceAction::Stats { json: false }, seconds: None, file: None, machine: None })
    );
    assert_eq!(
        words("trace stats --json --seconds 2"),
        Ok(Command::Trace { action: TraceAction::Stats { json: true }, seconds: Some(2.0), file: None, machine: None })
    );
    assert!(words("trace gantt --json").is_err(), "only stats speaks JSON");
    assert_eq!(
        words("trace gantt --seconds 2.5 --width 60 --file t.txt"),
        Ok(Command::Trace {
            action: TraceAction::Gantt { width: 60 },
            seconds: Some(2.5),
            file: Some("t.txt".into()),
            machine: None
        })
    );
    assert_eq!(
        words("trace hist /relay:work --elapsed"),
        Ok(Command::Trace {
            action: TraceAction::Hist { name: "/relay:work".into(), elapsed: true },
            seconds: None,
            file: None,
            machine: None
        })
    );
    assert_eq!(
        words("trace record --out t.json --format perfetto --seconds 3"),
        Ok(Command::Trace {
            action: TraceAction::Record { out: "t.json".into(), perfetto: true },
            seconds: Some(3.0),
            file: None,
            machine: None
        })
    );
    for bad in [
        "trace",
        "trace what",
        "trace stats extra",
        "trace stats --seconds",
        "trace stats --seconds -1",
        "trace stats --width 80",
        "trace gantt --width 5",
        "trace gantt --width 1000",
        "trace hist",
        "trace hist a b",
        "trace record",
        "trace record --out",
        "trace record --out f --format xml",
        "trace record --out f --file g",
        "trace stats --file",
    ] {
        assert!(words(bad).is_err(), "`{bad}` was accepted");
    }

    // A controller at 100 Hz that takes 2 ms, the last time 6, with a stretch inside, and
    // a camera at 25 Hz that takes 10.
    let ms = 1_000_000u64;
    let mut recs = Vec::new();
    for n in 0..20u64 {
        let start = 1_000 * ms + n * 10 * ms + if n == 7 { ms / 2 } else { 0 };
        let length = if n == 19 { 6 * ms } else { 2 * ms };
        recs.push(Rec {
            row: "/controller".into(),
            start,
            end: start + length,
            scheduled: Some(1_000 * ms + n * 10 * ms),
            pid: 1,
        });
        recs.push(Rec {
            row: "/controller:plan".into(),
            start: start + ms / 2,
            end: start + ms,
            scheduled: None,
            pid: 1,
        });
    }
    for n in 0..5u64 {
        let start = 1_000 * ms + n * 40 * ms;
        recs.push(Rec { row: "/camera".into(), start, end: start + 10 * ms, scheduled: Some(start), pid: 2 });
    }
    recs.sort_by(|a, b| (a.start, &a.row).cmp(&(b.start, &b.row)));

    let stats = trace::stats(&recs);
    let lines: Vec<Vec<&str>> =
        stats.lines().map(|l| l.split("  ").filter(|c| !c.is_empty()).map(str::trim).collect()).collect();
    assert_eq!(lines[0], ["SPAN", "COUNT", "HZ", "TIME avg", "max", "p99", "PERIOD avg", "min", "max", "LATE max"]);
    assert_eq!(
        lines[1],
        ["/camera", "5", "25.0", "10.00 ms", "10.00 ms", "10.00 ms", "40.00 ms", "40.00 ms", "40.00 ms", "0.0 us"]
    );
    assert_eq!(
        lines[2],
        ["/controller", "20", "100.0", "2.20 ms", "6.00 ms", "6.00 ms", "10.00 ms", "9.50 ms", "10.50 ms", "500.0 us"]
    );
    assert_eq!(lines[3][..6], ["/controller:plan", "20", "100.0", "500.0 us", "500.0 us", "500.0 us"]);
    assert_eq!(lines[3][9], "-", "only steps know when they had to start");
    assert_eq!(trace::stats(&[]), "no spans: nothing traced in that time\n");

    // The same figures for programs, in nanoseconds; null where there is none.
    // An answer as every other (D-107): its version, and the spans.
    let json = crom_cli::json::parse(&trace::stats_json(&recs)).unwrap();
    let spans = json.get("spans").unwrap().as_list().unwrap();
    assert_eq!(spans.len(), 3, "{json:?}");
    assert_eq!(
        crom_cli::json::Value::List(vec![spans[0].clone()]).line(),
        "[{\"span\":\"/camera\",\"count\":5,\"hz\":25,\"time_avg_ns\":10000000,\"time_max_ns\":10000000,\
         \"time_p99_ns\":10000000,\"period_avg_ns\":40000000,\"period_min_ns\":40000000,\"period_max_ns\":40000000,\
         \"late_max_ns\":0}]\n"
    );
    assert_eq!(spans[2].get("span").and_then(|v| v.as_str()), Some("/controller:plan"));
    assert_eq!(spans[2].get("late_max_ns"), Some(&crom_cli::json::Value::Null));
    assert_eq!(trace::stats_json(&[]), "{\"version\":1,\"spans\":[]}\n");

    let gantt = trace::gantt(&recs, 98);
    let rows: Vec<&str> = gantt.lines().collect();
    assert!(rows[0].starts_with("/camera           |") && rows[1].starts_with("/controller       |"), "{gantt}");
    // 196 ms in 98 columns: the camera fills 5 of every 20, the controller 1 of every 5.
    let filled = |row: &str| row.chars().filter(|c| *c == '█').count();
    assert!((23..=27).contains(&filled(rows[0])), "{gantt}");
    assert!((18..=24).contains(&filled(rows[1])), "{gantt}");
    // A stretch too short to fill a column still leaves a mark.
    assert_eq!(rows[2].chars().filter(|c| "▏▎▌█".contains(*c)).count(), 20, "{gantt}");
    assert!(rows[3].trim_start().starts_with('0') && rows[3].ends_with("196.00 ms"), "{gantt}");
    assert_eq!(rows[4], "each column is 2.00 ms");
    assert!(rows[..3].iter().all(|r| r.chars().count() == rows[0].chars().count()));

    let hist = trace::hist(&recs, "/controller", false).unwrap();
    assert!(
        hist.starts_with("/controller: execution time, 20 values, average 2.20 ms, from 2.00 ms to 6.00 ms\n"),
        "{hist}"
    );
    let counts: Vec<usize> = hist
        .lines()
        .skip(1)
        .map(|l| l.split("  ").filter(|c| !c.is_empty()).nth(2).unwrap().trim().parse().unwrap())
        .collect();
    assert_eq!((counts.len(), counts[0], counts[11], counts.iter().sum::<usize>()), (12, 19, 1, 20), "{hist}");
    let elapsed = trace::hist(&recs, "/controller", true).unwrap();
    assert!(
        elapsed
            .starts_with("/controller: time between two starts, 19 values, average 10.00 ms, from 9.50 ms to 10.50 ms"),
        "{elapsed}"
    );
    let missing = trace::hist(&recs, "/nothing", false).unwrap_err();
    assert!(missing.contains("/camera, /controller, /controller:plan"), "{missing}");
    let once = [Rec { row: "/once".into(), start: 5, end: 9, scheduled: None, pid: 0 }];
    assert!(trace::hist(&once, "/once", true).is_err());
    assert!(trace::hist(&once, "/once", false).unwrap().contains("1 values"));

    // The format of YAETS, and back.
    let text = trace::to_yaets(&recs);
    assert!(text.starts_with("/camera 0 10000000\n/controller 0 2000000\n/controller:plan 500000 1000000\n"), "{text}");
    let back = trace::from_yaets(&text).unwrap();
    assert_eq!(back.len(), recs.len());
    assert_eq!(trace::stats(&back).lines().nth(2).unwrap().split("  ").filter(|c| !c.is_empty()).count(), 10);
    // What YAETS itself writes: names with spaces, blank lines.
    let theirs = trace::from_yaets("void Foo::bar(int) 100 250\n\nmain 0 300\n").unwrap();
    assert_eq!((theirs[0].row.as_str(), theirs[1].row.as_str(), theirs[1].end), ("main", "void Foo::bar(int)", 250));
    for bad in ["name", "name 1", "name x 2", "name 5 2", " 1 2", "name 1 2 3x"] {
        let error = trace::from_yaets(&format!("good 1 2\n{bad}\n"));
        assert!(error.as_ref().is_err_and(|e| e.starts_with("line 2:")) || bad == "name 1 2 3x", "{bad}: {error:?}");
    }
    assert_eq!(
        trace::to_yaets(&[Rec { row: "a b\tc".into(), start: 7, end: 9, scheduled: None, pid: 0 }]),
        "a_b_c 0 2\n"
    );

    // Perfetto: valid JSON for whatever the names hold.
    let odd = [Rec { row: "say \"hi\"\\\n".into(), start: 1_000, end: 3_500, scheduled: None, pid: 0 }];
    let json = trace::to_perfetto(&odd);
    assert!(json.contains("\"name\":\"say \\\"hi\\\"\\\\\\n\""), "{json}");
    assert!(json.contains("\"ph\":\"X\",\"ts\":0.000,\"dur\":2.500,"), "{json}");
    assert!(trace::to_perfetto(&recs).matches("\"ph\":\"X\"").count() == recs.len());

    // Only the end of a trace.
    let mut last = recs.clone();
    trace::keep_last(&mut last, 0.05);
    assert!(last.len() < recs.len() && last.iter().all(|r| r.end >= 1_196 * ms - 50 * ms), "{}", last.len());
    trace::keep_last(&mut last, 0.0);
    assert_eq!(last.len(), 1);
    trace::keep_last(&mut Vec::new(), 1.0);
}

#[test]
fn a_pin_needs_a_daemon_that_keeps_it() {
    let dir = std::path::PathBuf::from(format!("/dev/shm/crom-cli-pin-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let domain = crom::Domain::with_dir(3, &dir).unwrap();
    domain.ensure_private().unwrap();
    let refused = crom_cli::clock_pin(&domain, Some("sim")).unwrap_err();
    assert!(refused.contains("no cromd serves domain 3"), "{refused}");
    assert!(!domain.daemon_clock_pin().exists());
    // With the daemon there (its lock held), pinned and unpinned.
    let lock = crom_shm::FileLock::try_acquire(&domain.daemon_lock()).unwrap().unwrap();
    assert!(crom_cli::clock_pin(&domain, Some("system")).unwrap().contains("pinned to system"));
    assert_eq!(std::fs::read_to_string(domain.daemon_clock_pin()).unwrap(), "system\n");
    assert!(crom_cli::clock_report(&domain).unwrap().contains("Daemon: "));
    // What the daemon says of the clocks of the publishers outside, listed under it.
    crom::daemon_state::ClockReport {
        said: "auto: the system's".into(),
        common: None,
        outside: vec!["/scan: a publisher 1440 ms behind, the stamps of its headers are moved".into()],
    }
    .write(&domain)
    .unwrap();
    let report = crom_cli::clock_report(&domain).unwrap();
    assert!(
        report.contains("Daemon: auto: the system's\nClocks outside:\n  /scan: a publisher 1440 ms behind"),
        "{report}"
    );
    std::fs::write(domain.daemon_clock(), "auto: the system's\n").unwrap();
    assert!(!crom_cli::clock_report(&domain).unwrap().contains("Clocks outside"));
    let said = crom_cli::clock_pin(&domain, Some("gazebo small_house")).unwrap();
    assert!(said.contains("pinned to gazebo world 'small_house', driven in lockstep"), "{said}");
    assert_eq!(std::fs::read_to_string(domain.daemon_clock_pin()).unwrap(), "gazebo small_house\n");
    assert!(crom_cli::clock_pin(&domain, Some("gazebo")).unwrap().contains("gazebo world 'default'"));
    assert!(crom_cli::clock_pin(&domain, None).unwrap().contains("follows /clock"));
    assert!(!domain.daemon_clock_pin().exists());
    assert!(crom_cli::clock_pin(&domain, None).is_ok(), "unpinned twice is no error");
    drop(lock);
    assert!(crom_cli::clock_report(&domain).unwrap().contains("Daemon: none"));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn an_echo_that_gets_nothing_says_why() {
    let dir = std::path::PathBuf::from(format!("/dev/shm/crom-cli-nothing-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let domain = crom::Domain::with_dir(4, &dir).unwrap();
    domain.ensure_private().unwrap();
    let said = crom_cli::nothing_arrived(&domain, "/scan", Some(std::time::Duration::from_secs(8)));
    assert_eq!(
        said,
        "nothing arrived on /scan in 8.0 s; no cromd serves domain 4: what ROS 2 nodes and other machines publish is not seen"
    );
    let lock = crom_shm::FileLock::try_acquire(&domain.daemon_lock()).unwrap().unwrap();
    assert_eq!(crom_cli::nothing_arrived(&domain, "/scan", None), "nothing arrived on /scan");
    drop(lock);
    let _ = std::fs::remove_dir_all(&dir);
}
