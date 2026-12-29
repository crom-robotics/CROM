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

//! CROM components and real ROS 2 nodes talking to each other through `cromd`.
//!
//! Ignored by default: they need a ROS 2 installation with `rmw_zenoh_cpp`,
//! `demo_nodes_cpp` and `ros2cli`. Run with
//! `cargo test -p cromd --test ros_interop -- --ignored`.
//!
//! Each test has its own router on a private port, its own shared memory
//! directory and multicast disabled, so it is isolated from any other ROS system.

use crom::testing::msg::ExampleString;
use crom::{Component, Domain};
use crom_zenoh::session::Config;
use cromd::{Gateway, GatewayConfig};
use std::io::{BufRead, BufReader, Read};
use std::net::TcpListener;
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::mpsc::{channel, Receiver};
use std::time::{Duration, Instant};

const TIMEOUT: Duration = Duration::from_secs(20);
const DOMAIN: u32 = 43;

// Kills the process when dropped, whatever happens in the test.
struct Proc(Child);

impl Drop for Proc {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn prefixes() -> Vec<PathBuf> {
    let mut v: Vec<PathBuf> = Vec::new();
    for var in ["AMENT_PREFIX_PATH", "CONDA_PREFIX"] {
        if let Some(value) = std::env::var_os(var) {
            v.extend(std::env::split_paths(&value));
        }
    }
    v
}

// An executable installed by a ROS package, run directly so that killing it leaves nothing behind.
fn ros_executable(package: &str, name: &str) -> PathBuf {
    prefixes()
        .into_iter()
        .map(|p| p.join("lib").join(package).join(name))
        .find(|p| p.is_file())
        .unwrap_or_else(|| panic!("{package}/{name} not found: these tests need a ROS 2 environment"))
}

// A router, a gateway and a shared memory directory private to one test.
struct World {
    endpoint: String,
    dir: PathBuf,
    gateway: Option<Gateway>,
    _router: Proc,
}

impl World {
    fn start() -> Self {
        let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
        let endpoint = format!("tcp/127.0.0.1:{port}");
        let dir = PathBuf::from(format!("/dev/shm/cromd-interop-{}-{port}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let router = Proc(
            ros_command(&endpoint, &dir, ros_executable("rmw_zenoh_cpp", "rmw_zenohd"))
                .env(
                    "ZENOH_CONFIG_OVERRIDE",
                    format!("listen/endpoints=[\"{endpoint}\"];scouting/multicast/enabled=false"),
                )
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .spawn()
                .expect("router"),
        );
        let deadline = Instant::now() + TIMEOUT;
        while std::net::TcpStream::connect(("127.0.0.1", port)).is_err() {
            assert!(Instant::now() < deadline, "router did not start");
            std::thread::sleep(Duration::from_millis(50));
        }
        let mut config = GatewayConfig::new(Domain::with_dir(DOMAIN, &dir).unwrap(), Config::ros_peer(&endpoint));
        config.scan_period = Duration::from_millis(20);
        let gateway = Gateway::start(config).expect("gateway connected to the test router");
        World { endpoint, dir, gateway: Some(gateway), _router: router }
    }

    fn gateway(&self) -> &Gateway {
        self.gateway.as_ref().expect("running")
    }

    // A CROM component of this world, using the message definitions ROS installed.
    fn component(&self, name: &str) -> Component {
        Component::builder(name).domain(Domain::with_dir(DOMAIN, &self.dir).unwrap()).build().unwrap()
    }

    fn command(&self, program: PathBuf) -> Command {
        ros_command(&self.endpoint, &self.dir, program)
    }

    fn node(&self, package: &str, name: &str) -> (Proc, Receiver<String>) {
        self.node_with(package, name, &[])
    }

    fn node_with(&self, package: &str, name: &str, args: &[&str]) -> (Proc, Receiver<String>) {
        let mut child = self
            .command(ros_executable(package, name))
            .args(args)
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap_or_else(|e| panic!("{package}/{name}: {e}"));
        let lines = output_lines(&mut child);
        (Proc(child), lines)
    }

    // Runs a `ros2` CLI command to completion, with a hard time limit. Returns its stdout; if the
    // command fails, the test fails with its status and stderr, so a broken ROS install says why.
    fn cli(&self, args: &[&str]) -> String {
        let ros2 = prefixes().into_iter().map(|p| p.join("bin").join("ros2")).find(|p| p.is_file()).expect("ros2 CLI");
        let mut child =
            Proc(self.command(ros2).args(args).stdout(Stdio::piped()).stderr(Stdio::piped()).spawn().expect("ros2"));
        let read_all = |stream: Box<dyn std::io::Read + Send>| {
            let (tx, rx) = channel();
            std::thread::spawn(move || {
                let mut text = String::new();
                let _ = std::io::Read::read_to_string(&mut BufReader::new(stream), &mut text);
                let _ = tx.send(text);
            });
            rx
        };
        let stdout = read_all(Box::new(child.0.stdout.take().unwrap()));
        let stderr = read_all(Box::new(child.0.stderr.take().unwrap()));
        let deadline = Instant::now() + TIMEOUT;
        let status = loop {
            if let Some(status) = child.0.try_wait().expect("ros2 status") {
                break status;
            }
            assert!(Instant::now() < deadline, "ros2 {args:?} did not finish");
            std::thread::sleep(Duration::from_millis(20));
        };
        let stderr = stderr.recv_timeout(TIMEOUT).unwrap_or_default();
        assert!(status.success(), "ros2 {args:?} failed ({status}):\n{stderr}");
        stdout.recv_timeout(TIMEOUT).unwrap_or_else(|_| panic!("ros2 {args:?} kept its output open"))
    }
}

impl Drop for World {
    fn drop(&mut self) {
        // The daemon stops first, then its domain goes.
        self.gateway.take();
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

// The environment of a ROS node attached to the test router.
fn ros_command(endpoint: &str, dir: &std::path::Path, program: PathBuf) -> Command {
    let mut c = Command::new(program);
    c.env("ROS_DOMAIN_ID", DOMAIN.to_string())
        .env("RMW_IMPLEMENTATION", "rmw_zenoh_cpp")
        .env("ROS_LOG_DIR", dir.join("ros_log"))
        .env("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
        .env("ZENOH_CONFIG_OVERRIDE", format!("connect/endpoints=[\"{endpoint}\"];scouting/multicast/enabled=false"))
        .stdin(Stdio::null());
    c
}

// Lines of a child's stdout and stderr, as a channel.
fn output_lines(child: &mut Child) -> Receiver<String> {
    let (tx, rx) = channel();
    let streams: [Option<Box<dyn Read + Send>>; 2] = [
        child.stdout.take().map(|s| Box::new(s) as Box<dyn Read + Send>),
        child.stderr.take().map(|s| Box::new(s) as Box<dyn Read + Send>),
    ];
    for stream in streams.into_iter().flatten() {
        let tx = tx.clone();
        std::thread::spawn(move || {
            for line in BufReader::new(stream).lines().map_while(Result::ok) {
                if tx.send(line).is_err() {
                    break;
                }
            }
        });
    }
    rx
}

fn counter_after(line: &str, prefix: &str) -> Option<u64> {
    let p = line.find(prefix)?;
    line[p + prefix.len()..].trim_end_matches(|c: char| !c.is_ascii_digit()).parse().ok()
}

#[test]
#[ignore = "needs a ROS 2 environment"]
fn a_crom_talker_is_heard_by_a_ros_listener() {
    let world = World::start();
    let mut talker = world.component("crom_talker");
    let mut chatter = talker.connect_out::<ExampleString>("/chatter").unwrap();

    // Nobody outside listens yet: nothing is serialized towards Zenoh.
    for n in 1..=20 {
        chatter.set(&ExampleString::new(format!("unheard {n}"))).unwrap();
        std::thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(world.gateway().stats().forwarded_out, 0, "forwarding must be lazy");

    let (_listener, heard) = world.node("demo_nodes_cpp", "listener");
    let deadline = Instant::now() + TIMEOUT;
    let (mut count, mut seen) = (0u64, Vec::new());
    while seen.len() < 5 {
        assert!(Instant::now() < deadline, "the ROS listener heard only {seen:?}");
        count += 1;
        chatter.set(&ExampleString::new(format!("Hello from CROM: {count}"))).unwrap();
        while let Ok(line) = heard.recv_timeout(Duration::from_millis(50)) {
            if let Some(n) = counter_after(&line, "I heard: [Hello from CROM: ") {
                seen.push(n);
            }
        }
    }
    assert!(seen.windows(2).all(|w| w[1] == w[0] + 1), "messages lost or reordered: {seen:?}");

    // The component is an ordinary node for the ROS tools.
    let nodes = world.cli(&["node", "list", "--no-daemon"]);
    assert!(nodes.lines().any(|l| l.trim() == "/crom_talker"), "ros2 node list:\n{nodes}");
    let topics = world.cli(&["topic", "list", "-t", "--no-daemon"]);
    assert!(
        topics.lines().any(|l| l.trim() == "/chatter [example_interfaces/msg/String]"),
        "ros2 topic list:\n{topics}"
    );
    let info = world.cli(&["topic", "info", "/chatter", "-v", "--no-daemon"]);
    assert!(info.contains("Node name: crom_talker") && info.contains("Publisher count: 1"), "{info}");
    assert_eq!(world.gateway().stats().errors, 0);
}

#[test]
#[ignore = "needs a ROS 2 environment"]
fn ros2_topic_echo_shows_a_crom_topic() {
    let world = World::start();
    let mut talker = world.component("crom_talker");
    let mut chatter = talker.connect_out::<ExampleString>("/chatter").unwrap();
    let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let stop2 = stop.clone();
    let publisher = std::thread::spawn(move || {
        let mut n = 0u64;
        while !stop2.load(std::sync::atomic::Ordering::SeqCst) {
            n += 1;
            chatter.set(&ExampleString::new(format!("echo me {n}"))).unwrap();
            std::thread::sleep(Duration::from_millis(50));
        }
    });
    let echoed = world.cli(&["topic", "echo", "/chatter", "example_interfaces/msg/String", "--once", "--no-daemon"]);
    stop.store(true, std::sync::atomic::Ordering::SeqCst);
    publisher.join().unwrap();
    assert!(echoed.contains("data: echo me "), "ros2 topic echo printed:\n{echoed}");
}

#[test]
#[ignore = "needs a ROS 2 environment"]
fn a_ros_talker_is_read_by_a_crom_listener() {
    let world = World::start();
    let mut listener = world.component("crom_listener");
    let mut chatter = listener.connect_in::<ExampleString>("/chatter").unwrap();
    assert_eq!(chatter.get().unwrap(), None);
    let (_talker, _lines) = world.node("demo_nodes_cpp", "talker");

    let deadline = Instant::now() + TIMEOUT;
    let mut seen: Vec<u64> = Vec::new();
    while seen.len() < 3 {
        assert!(Instant::now() < deadline, "the CROM listener read only {seen:?}");
        if chatter.updated().unwrap() {
            let text = chatter.get().unwrap().expect("updated implies a value").data.clone();
            seen.push(counter_after(&text, "Hello World: ").unwrap_or_else(|| panic!("unexpected text {text:?}")));
            assert!(chatter.age().unwrap() < Duration::from_secs(10), "the stamp comes from the ROS publisher");
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    // The talker publishes once per second and we poll every 10 ms: nothing is skipped.
    assert!(seen.windows(2).all(|w| w[1] == w[0] + 1), "messages lost or reordered: {seen:?}");

    // ROS sees the CROM reader as a subscription of an ordinary node.
    let info = world.cli(&["topic", "info", "/chatter", "-v", "--no-daemon"]);
    assert!(info.contains("Node name: crom_listener") && info.contains("Subscription count: 1"), "{info}");
    let stats = world.gateway().stats();
    assert!(stats.forwarded_in >= 3 && stats.errors == 0, "{stats:?}");
}

#[test]
#[ignore = "needs a ROS 2 environment"]
fn both_directions_at_once() {
    let world = World::start();
    let mut c = world.component("crom_bridge_user");
    let mut input = c.connect_in::<ExampleString>("/chatter").unwrap();
    let mut out = c.connect_out::<ExampleString>("/crom_out").unwrap();
    let (_talker, _lines) = world.node("demo_nodes_cpp", "talker");

    // Repeat what the ROS talker says on another topic, read back with the ROS CLI.
    let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let stop2 = stop.clone();
    let relay = std::thread::spawn(move || {
        let mut relayed = 0u64;
        while !stop2.load(std::sync::atomic::Ordering::SeqCst) {
            if let Some(m) = input.get().unwrap() {
                out.set(&ExampleString::new(format!("relayed: {}", m.data))).unwrap();
                relayed += 1;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        relayed
    });
    let echoed = world.cli(&["topic", "echo", "/crom_out", "example_interfaces/msg/String", "--once", "--no-daemon"]);
    // Asked while the component is still alive: its endpoints leave the graph with it.
    let nodes = world.cli(&["node", "list", "--no-daemon"]);
    stop.store(true, std::sync::atomic::Ordering::SeqCst);
    assert!(relay.join().unwrap() > 0);
    assert!(echoed.contains("data: 'relayed: Hello World: "), "ros2 topic echo printed:\n{echoed}");
    assert_eq!(nodes.lines().filter(|l| l.trim() == "/crom_bridge_user").count(), 1, "one node, once:\n{nodes}");

    // And once it is gone, ROS no longer lists it: as a ROS 2 node it keeps `/rosout` while it lives (D-179).
    drop(c);
    let deadline = Instant::now() + TIMEOUT;
    loop {
        let nodes = world.cli(&["node", "list", "--no-daemon"]);
        if !nodes.lines().any(|l| l.trim() == "/crom_bridge_user") {
            break;
        }
        assert!(Instant::now() < deadline, "the node is still listed:\n{nodes}");
    }
}

#[test]
#[ignore = "needs a ROS 2 environment"]
fn crom_and_ros_writers_share_a_topic() {
    let world = World::start();
    let mut a = world.component("crom_talker_a");
    let mut b = world.component("crom_talker_b");
    let mut l = world.component("crom_listener");
    let mut out_a = a.connect_out::<ExampleString>("/chatter").unwrap();
    let mut out_b = b.connect_out::<ExampleString>("/chatter").unwrap();
    let mut input = l.connect_in::<ExampleString>("/chatter").unwrap();
    let (_talker, _talker_lines) = world.node("demo_nodes_cpp", "talker");
    let (_listener, heard) = world.node("demo_nodes_cpp", "listener");

    // Three writers of /chatter: two CROM components and a ROS node. Both listeners hear the three.
    const SOURCES: [&str; 3] = ["from A: ", "from B: ", "Hello World: "];
    let source = |text: &str| SOURCES.iter().position(|p| text.contains(p));
    let (mut in_crom, mut in_ros) = ([0u32; 3], [0u32; 3]);
    let mut crom_texts: Vec<String> = Vec::new();
    let deadline = Instant::now() + TIMEOUT;
    let mut n = 0u64;
    while in_crom.iter().chain(&in_ros).any(|count| *count < 3) {
        assert!(Instant::now() < deadline, "heard in CROM {in_crom:?}, in ROS {in_ros:?}");
        n += 1;
        out_a.set(&ExampleString::new(format!("from A: {n}"))).unwrap();
        out_b.set(&ExampleString::new(format!("from B: {n}"))).unwrap();
        input
            .drain(|m, _| {
                in_crom[source(&m.data).unwrap_or_else(|| panic!("unexpected text {:?}", m.data))] += 1;
                crom_texts.push(m.data.clone());
            })
            .unwrap();
        while let Ok(line) = heard.recv_timeout(Duration::from_millis(20)) {
            if let Some(i) = line.find("I heard: [").and_then(|_| source(&line)) {
                in_ros[i] += 1;
            }
        }
    }
    // What the gateway sends out for the CROM talkers does not come back as external data.
    let mut unique = crom_texts.clone();
    unique.sort();
    unique.dedup();
    assert_eq!(unique.len(), crom_texts.len(), "a message arrived twice: {crom_texts:?}");
    assert_eq!(input.writers(), 3, "two local writers and the gateway for the ROS one");

    let info = world.cli(&["topic", "info", "/chatter", "-v", "--no-daemon"]);
    assert!(info.contains("Publisher count: 3") && info.contains("Subscription count: 2"), "{info}");
    for node in ["crom_talker_a", "crom_talker_b", "crom_listener"] {
        assert!(info.contains(&format!("Node name: {node}")), "{info}");
    }
    assert_eq!(world.gateway().stats().errors, 0);
}

#[test]
#[ignore = "needs a ROS 2 environment"]
fn ros2_sees_what_a_crom_writer_is_good_for_as_its_lifespan() {
    // As rmw_zenoh announces a lifespan, and with the same words in `ros2 topic info` (D-132).
    let world = World::start();
    let mut c = world.component("crom_commander");
    let options = crom::Options::default().valid_for(Duration::from_millis(250));
    let _out = c.connect_out_with::<ExampleString>("/cmd", options).unwrap();
    let deadline = Instant::now() + TIMEOUT;
    let info = loop {
        let info = world.cli(&["topic", "info", "/cmd", "-v", "--no-daemon"]);
        if info.contains("Node name: crom_commander") {
            break info;
        }
        assert!(Instant::now() < deadline, "ROS 2 never saw the writer: {info}");
        std::thread::sleep(Duration::from_millis(200));
    };
    assert!(info.contains("Lifespan: 250000000 nanoseconds"), "{info}");
    assert!(info.contains("Deadline: Infinite"), "{info}");
}

#[test]
#[ignore = "needs a ROS 2 environment"]
fn a_signed_crom_topic_is_heard_by_a_ros_listener() {
    // The check travels after the attachment of rmw_zenoh (D-110): a ROS 2 node reads its own
    // fields and leaves the rest.
    let world = World::start();
    let mut talker = world.component("crom_checked_talker");
    let mut chatter =
        talker.connect_out_with::<ExampleString>("/chatter", crom::Options::default().integrity()).unwrap();
    let (_listener, heard) = world.node("demo_nodes_cpp", "listener");
    let deadline = Instant::now() + TIMEOUT;
    let (mut count, mut seen) = (0u64, Vec::new());
    while seen.len() < 5 {
        assert!(Instant::now() < deadline, "the ROS listener heard only {seen:?}");
        count += 1;
        chatter.set(&ExampleString::new(format!("Checked by CROM: {count}"))).unwrap();
        while let Ok(line) = heard.recv_timeout(Duration::from_millis(50)) {
            if let Some(n) = counter_after(&line, "I heard: [Checked by CROM: ") {
                seen.push(n);
            }
        }
    }
    assert!(seen.windows(2).all(|w| w[1] == w[0] + 1), "messages lost or reordered: {seen:?}");
    let stats = world.gateway().stats();
    assert!(stats.forwarded_out >= 5 && stats.refused_out == 0 && stats.errors == 0, "{stats:?}");
}

#[test]
#[ignore = "needs a ROS 2 environment"]
fn ros2_asks_a_crom_node_for_the_description_of_its_types() {
    let world = World::start();
    let mut talker = world.component("crom_talker");
    let _chatter = talker.connect_out::<ExampleString>("/chatter").unwrap();
    let ask = |type_name: &str| {
        let request = format!("{{type_name: '{type_name}', type_hash: '', include_type_sources: true}}");
        world.cli(&[
            "service",
            "call",
            "/crom_talker/get_type_description",
            "type_description_interfaces/srv/GetTypeDescription",
            &request,
        ])
    };
    // A type it uses: described by the daemon, as a ROS 2 node describes its own.
    let said = ask("example_interfaces/msg/String");
    assert!(said.contains("successful=True"), "{said}");
    assert!(said.contains("type_name='example_interfaces/msg/String'") && said.contains("name='data'"), "{said}");
    assert!(said.contains("raw_file_contents="), "its source: {said}");
    // One it does not: refused, saying why.
    let said = ask("geometry_msgs/msg/Twist");
    assert!(said.contains("successful=False") && said.contains("does not use type geometry_msgs/msg/Twist"), "{said}");
}

// A CROM server answers a ROS 2 client, and a CROM client is answered by a ROS 2 server: the
// gateway asks the CROM server as one more client with its own reply topic, and answers each
// CROM client on its own (D-171).
#[test]
#[ignore = "needs a ROS 2 environment"]
fn services_cross_the_gateway_both_ways() {
    use crom::testing::msg::{AddTwoInts, AddTwoIntsRequest, AddTwoIntsResponse};
    let world = World::start();
    let mut side = world.component("crom_adder");
    let mut server = side.serve::<AddTwoInts>("/crom_add").unwrap();
    let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let serving = {
        let stop = stop.clone();
        std::thread::spawn(move || {
            while !stop.load(std::sync::atomic::Ordering::SeqCst) {
                if server.wait(Duration::from_millis(20)).unwrap() {
                    server.serve(|r: &AddTwoIntsRequest| AddTwoIntsResponse { sum: r.a + r.b }).unwrap();
                }
            }
        })
    };
    for (a, b) in [(2, 3), (40, 2)] {
        let said = world.cli(&[
            "service",
            "call",
            "/crom_add",
            "example_interfaces/srv/AddTwoInts",
            &format!("{{a: {a}, b: {b}}}"),
        ]);
        assert!(said.contains(&format!("sum={}", a + b)), "{said}");
    }
    let _ros_server =
        world.node_with("demo_nodes_cpp", "add_two_ints_server", &["--ros-args", "-r", "add_two_ints:=/ros_add"]);
    let mut asking = world.component("crom_asker");
    let mut clients: Vec<_> = (0..3).map(|_| asking.client::<AddTwoInts>("/ros_add").unwrap()).collect();
    for (n, client) in clients.iter_mut().enumerate() {
        let request = AddTwoIntsRequest { a: n as i64, b: 100 };
        let answer = client.ask_within(&request, TIMEOUT).unwrap();
        assert_eq!(answer.sum, n as i64 + 100);
    }
    stop.store(true, std::sync::atomic::Ordering::SeqCst);
    serving.join().unwrap();
    assert_eq!(world.gateway().stats().errors, 0);
}

// The same for an action: `ros2 action send_goal` to a CROM server, and a CROM client to a
// ROS 2 server; goal acceptance and result come on the client's own reply topics.
#[test]
#[ignore = "needs a ROS 2 environment"]
fn actions_cross_the_gateway_both_ways() {
    use crom::testing::msg::{Fibonacci, FibonacciGoal, FibonacciResult, FibonacciSequence};
    let world = World::start();
    let mut side = world.component("crom_fib");
    let mut server = side.serve_action::<Fibonacci>("/crom_fibonacci").unwrap();
    let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let serving = {
        let stop = stop.clone();
        std::thread::spawn(move || {
            while !stop.load(std::sync::atomic::Ordering::SeqCst) {
                if let Some(goal) = server.goal().unwrap() {
                    let order = goal.order.max(0) as usize;
                    let mut sequence = vec![0, 1];
                    while sequence.len() < order + 2 {
                        let next = sequence[sequence.len() - 1] + sequence[sequence.len() - 2];
                        sequence.push(next);
                    }
                    server.succeed(&FibonacciResult(FibonacciSequence { sequence })).unwrap();
                }
                std::thread::sleep(Duration::from_millis(5));
            }
        })
    };
    let said =
        world.cli(&["action", "send_goal", "/crom_fibonacci", "example_interfaces/action/Fibonacci", "{order: 5}"]);
    let numbers: Vec<&str> = said.lines().filter_map(|l| l.trim().strip_prefix("- ")).collect();
    assert!(said.contains("SUCCEEDED") && numbers == ["0", "1", "1", "2", "3", "5", "8"], "{said}");

    let script = r#"
import rclpy
from rclpy.action import ActionServer
from example_interfaces.action import Fibonacci
def run(handle):
    s = [0, 1]
    while len(s) < handle.request.order + 2:
        s.append(s[-1] + s[-2])
    handle.succeed()
    r = Fibonacci.Result(); r.sequence = s
    return r
rclpy.init()
node = rclpy.create_node('ros_fib')
ActionServer(node, Fibonacci, '/ros_fibonacci', run)
print('serving', flush=True)
rclpy.spin(node)
"#;
    let python = std::path::PathBuf::from("/usr/bin/python3");
    let mut child =
        world.command(python).args(["-c", script]).stdout(Stdio::piped()).stderr(Stdio::piped()).spawn().unwrap();
    let lines = output_lines(&mut child);
    let _ros_server = Proc(child);
    assert!(lines.recv_timeout(TIMEOUT).is_ok_and(|l| l.contains("serving")), "the ROS 2 action server");
    let mut asking = world.component("crom_fib_asker");
    let mut clients: Vec<_> = (0..2).map(|_| asking.action_client::<Fibonacci>("/ros_fibonacci").unwrap()).collect();
    for (n, client) in clients.iter_mut().enumerate() {
        let outcome = client.ask_within(&FibonacciGoal { order: 3 + n as i32 }, TIMEOUT, |_| {}).unwrap();
        assert_eq!(outcome.status, crom::GoalStatus::Succeeded);
        assert_eq!(outcome.result.0.sequence.len(), 5 + n);
    }
    stop.store(true, std::sync::atomic::Ordering::SeqCst);
    serving.join().unwrap();
}
