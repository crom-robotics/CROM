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

//! Interoperability with real ROS 2 nodes over `rmw_zenoh`.
//!
//! Ignored by default because they need a ROS 2 installation with
//! `rmw_zenoh_cpp`, `demo_nodes_cpp` and `ros2cli`. Run them with
//! `cargo test -p crom-zenoh --test ros_interop -- --ignored`.
//!
//! Each test starts its own router on a private port with multicast disabled,
//! so it neither sees nor disturbs any other ROS system on the machine.

#![cfg(feature = "zenohc")]

use crom_idl::cdr::{Codec, Value};
use crom_idl::{Registry, ShareDirs};
use crom_zenoh::protocol::{topic_key, Attachment, Endpoint, Entity, EntityKind, Qos};
use crom_zenoh::session::{Config, SampleKind, Session};
use std::io::{BufRead, BufReader};
use std::net::TcpListener;
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::mpsc::{channel, Receiver};
use std::sync::Mutex;
use std::time::{Duration, Instant};

const TIMEOUT: Duration = Duration::from_secs(20);
const DOMAIN: u32 = 42;
const STRING: &str = "example_interfaces/msg/String";

// Kills the process when dropped, whatever happens in the test.
struct Proc(Child);

impl Drop for Proc {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

struct Ros {
    endpoint: String,
    log_dir: PathBuf,
    _router: Proc,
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

impl Ros {
    fn start() -> Self {
        let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
        let endpoint = format!("tcp/127.0.0.1:{port}");
        let log_dir = std::env::temp_dir().join(format!("crom-interop-{}-{port}", std::process::id()));
        std::fs::create_dir_all(&log_dir).unwrap();
        let mut ros = Ros { endpoint: endpoint.clone(), log_dir, _router: Proc(Command::new("true").spawn().unwrap()) };
        let router = ros
            .command(ros_executable("rmw_zenoh_cpp", "rmw_zenohd"))
            .env("ZENOH_CONFIG_OVERRIDE", format!("listen/endpoints=[\"{endpoint}\"];scouting/multicast/enabled=false"))
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .expect("router");
        ros._router = Proc(router);
        // Wait until the router accepts connections.
        let deadline = Instant::now() + TIMEOUT;
        while std::net::TcpStream::connect(("127.0.0.1", port)).is_err() {
            assert!(Instant::now() < deadline, "router did not start");
            std::thread::sleep(Duration::from_millis(50));
        }
        ros
    }

    // A command with the environment of a ROS node attached to this router.
    fn command(&self, program: PathBuf) -> Command {
        let mut c = Command::new(program);
        c.env("ROS_DOMAIN_ID", DOMAIN.to_string())
            .env("RMW_IMPLEMENTATION", "rmw_zenoh_cpp")
            .env("ROS_LOG_DIR", &self.log_dir)
            .env("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
            .env(
                "ZENOH_CONFIG_OVERRIDE",
                format!("connect/endpoints=[\"{}\"];scouting/multicast/enabled=false", self.endpoint),
            )
            .stdin(Stdio::null());
        c
    }

    fn node(&self, package: &str, name: &str) -> Proc {
        Proc(
            self.command(ros_executable(package, name))
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .spawn()
                .unwrap_or_else(|e| panic!("{package}/{name}: {e}")),
        )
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

    fn session(&self) -> Session {
        Session::open(&Config::client(&self.endpoint)).expect("session to the test router")
    }
}

impl Drop for Ros {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.log_dir);
    }
}

fn registry() -> Registry<ShareDirs> {
    let dirs = ShareDirs::from_env();
    assert!(!dirs.dirs().is_empty(), "no ROS share directory found");
    Registry::new(dirs)
}

// Lines of a child's stderr+stdout, as a channel.
fn output_lines(child: &mut Child) -> Receiver<String> {
    let (tx, rx) = channel();
    for stream in [
        child.stdout.take().map(|s| Box::new(s) as Box<dyn std::io::Read + Send>),
        child.stderr.take().map(|s| Box::new(s) as Box<dyn std::io::Read + Send>),
    ]
    .into_iter()
    .flatten()
    {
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

#[test]
#[ignore = "needs a ROS 2 environment"]
fn ros_talker_is_received_and_decoded() {
    let ros = Ros::start();
    let mut reg = registry();
    let key = topic_key(DOMAIN, "/chatter", STRING, &reg.hash(STRING).unwrap(), None).unwrap();
    let codec = Codec::new(&mut reg, STRING).unwrap();

    let session = ros.session();
    let (tx, rx) = channel();
    let tx = Mutex::new(tx);
    let _sub = session
        .declare_subscriber(&key, move |s| {
            let _ = tx.lock().unwrap().send((s.payload.to_vec(), s.attachment.map(<[u8]>::to_vec), s.kind));
        })
        .unwrap();
    let _talker = ros.node("demo_nodes_cpp", "talker");

    let mut previous: Option<(i64, i64, [u8; 16])> = None;
    for _ in 0..4 {
        let (payload, attachment, kind) = rx.recv_timeout(TIMEOUT).expect("sample from the ROS talker");
        assert_eq!(kind, SampleKind::Put);
        let Value::Struct(fields) = codec.decode(&payload).expect("valid CDR") else { panic!("not a struct") };
        let Value::String(text) = &fields[0] else { panic!("not a string") };
        assert!(text.starts_with("Hello World: "), "{text}");
        let number: i64 = text["Hello World: ".len()..].parse().expect("counter");

        let a = Attachment::decode(&attachment.expect("rmw_zenoh always attaches metadata")).unwrap();
        if let Some((seq, num, gid)) = previous {
            assert_eq!(a.sequence, seq + 1, "sequence numbers are consecutive");
            assert_eq!(number, num + 1, "no message lost");
            assert_eq!(a.gid, gid, "same publisher");
        }
        previous = Some((a.sequence, number, a.gid));
    }
}

#[test]
#[ignore = "needs a ROS 2 environment"]
fn ros_graph_is_readable_from_liveliness() {
    let ros = Ros::start();
    let _talker = ros.node("demo_nodes_cpp", "talker");
    let session = ros.session();
    let (tx, rx) = channel();
    let tx = Mutex::new(tx);
    let _sub = session
        .declare_liveliness_subscriber("@ros2_lv/**", true, move |s| {
            let _ = tx.lock().unwrap().send((s.key.to_string(), s.kind));
        })
        .unwrap();

    let mut reg = registry();
    let deadline = Instant::now() + TIMEOUT;
    let (mut node, mut publisher) = (None, None);
    while node.is_none() || publisher.is_none() {
        let left = deadline.saturating_duration_since(Instant::now());
        let (token, kind) = rx.recv_timeout(left).expect("talker tokens");
        assert_eq!(kind, SampleKind::Put);
        let e = Entity::parse(&token).unwrap_or_else(|err| panic!("{token}: {err}"));
        assert_eq!(e.domain_id, DOMAIN);
        assert_eq!(e.token().as_deref(), Ok(token.as_str()), "tokens round-trip");
        if e.node_name != "talker" {
            continue;
        }
        match (&e.kind, e.endpoint.as_ref().map(|ep| ep.name.as_str())) {
            (EntityKind::Node, _) => node = Some(e),
            (EntityKind::Publisher, Some("/chatter")) => publisher = Some(e),
            _ => {}
        }
    }
    let ep = publisher.unwrap().endpoint.unwrap();
    assert_eq!(ep.ros_type, STRING);
    assert_eq!(ep.type_hash, reg.hash(STRING).unwrap());
    assert_eq!(node.unwrap().node_fqn(), "/talker");
}

#[test]
#[ignore = "needs a ROS 2 environment"]
fn crom_publisher_is_a_ros_node_and_is_heard() {
    let ros = Ros::start();
    let mut reg = registry();
    let hash = reg.hash(STRING).unwrap();
    let codec = Codec::new(&mut reg, STRING).unwrap();
    let session = ros.session();

    let node = Entity {
        domain_id: DOMAIN,
        zid: session.zid(),
        node_id: 0,
        entity_id: 0,
        kind: EntityKind::Node,
        enclave: "/".into(),
        namespace: "/crom".into(),
        node_name: "talker_rs".into(),
        endpoint: None,
    };
    let publisher_entity = Entity {
        entity_id: 1,
        kind: EntityKind::Publisher,
        endpoint: Some(Endpoint {
            name: "/chatter".into(),
            ros_type: STRING.into(),
            type_hash: hash,
            qos: Qos::default(),
            backends: vec![],
        }),
        ..node.clone()
    };
    let _node_token = session.declare_token(&node.token().unwrap()).unwrap();
    let _pub_token = session.declare_token(&publisher_entity.token().unwrap()).unwrap();
    let publisher = session.declare_publisher(&topic_key(DOMAIN, "/chatter", STRING, &hash, None).unwrap()).unwrap();

    let mut listener = Proc(
        ros.command(ros_executable("demo_nodes_cpp", "listener"))
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .expect("listener"),
    );
    let heard = output_lines(&mut listener.0);

    // Keep publishing until the listener has printed three consecutive messages.
    let deadline = Instant::now() + TIMEOUT;
    let mut sequence = 0i64;
    let mut seen: Vec<i64> = Vec::new();
    while seen.len() < 3 {
        assert!(Instant::now() < deadline, "the ROS listener heard only {seen:?}");
        sequence += 1;
        let payload =
            codec.encode(&Value::Struct(vec![Value::String(format!("Hello from CROM: {sequence}"))])).unwrap();
        let attachment =
            Attachment { sequence, timestamp_ns: 1_800_000_000_000_000_000 + sequence, gid: [0xc0; 16], check: None };
        publisher.put(&payload, Some(&attachment.encode())).unwrap();
        while let Ok(line) = heard.recv_timeout(Duration::from_millis(100)) {
            if let Some(p) = line.find("I heard: [Hello from CROM: ") {
                let n: i64 = line[p + 27..].trim_end_matches(']').parse().expect("counter");
                seen.push(n);
            }
        }
    }
    assert!(seen.windows(2).all(|w| w[1] == w[0] + 1), "messages lost or reordered: {seen:?}");

    // The ROS tools see the CROM entity as an ordinary node.
    let nodes = ros.cli(&["node", "list", "--no-daemon"]);
    assert!(nodes.lines().any(|l| l.trim() == "/crom/talker_rs"), "ros2 node list:\n{nodes}");
    assert!(nodes.lines().any(|l| l.trim() == "/listener"), "ros2 node list:\n{nodes}");
    let topics = ros.cli(&["topic", "list", "-t", "--no-daemon"]);
    assert!(
        topics.lines().any(|l| l.trim() == "/chatter [example_interfaces/msg/String]"),
        "ros2 topic list:\n{topics}"
    );
    let info = ros.cli(&["topic", "info", "/chatter", "-v", "--no-daemon"]);
    assert!(info.contains("Node name: talker_rs"), "{info}");
    assert!(info.contains("Node namespace: /crom"), "{info}");
    assert!(info.contains(&hash.to_string()), "{info}");
    assert!(info.contains("Publisher count: 1") && info.contains("Subscription count: 1"), "{info}");
}
