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

// What the tests of the gateway share: an "external" Zenoh peer in this process and a
// gateway on a private loopback port. Included by each test file.

use crom::DomainTable as _;
use crom::{Component, Domain, Message, MessageError, Options};
use crom_core::graph::{GraphEntry, GraphKind, GraphSnapshot};
use crom_idl::{MemorySource, Registry, TypeHash};
use crom_zenoh::protocol::{
    topic_key, Attachment, Durability, Endpoint, Entity, EntityKind, Qos, QosDuration, Reliability, LIVELINESS_PREFIX,
};
use crom_zenoh::session::{Config, SampleKind, Session, Subscriber, Token};
use cromd::{ClockPolicy, Gateway, GatewayConfig, Stats};
use std::collections::BTreeMap;
use std::net::TcpListener;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::mpsc::{channel, Receiver, RecvTimeoutError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const TIMEOUT: Duration = Duration::from_secs(10);
const QUIET: Duration = Duration::from_millis(300);
const DOMAIN: u32 = 9;
const TEXT: &str = "test_msgs/msg/Text";

const STAMPED: &str = "test_msgs/msg/Stamped";
// The types with a header, as files: what the gateway reads to find the stamps.
const HEADER_TYPES: &[(&str, &str)] = &[
    ("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec"),
    ("std_msgs/msg/Header", "builtin_interfaces/Time stamp\nstring frame_id"),
    (STAMPED, "std_msgs/Header header\nstring data"),
];

fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    s.insert(TEXT, "string data").insert("test_msgs/msg/Other", "uint8 x");
    for (name, text) in HEADER_TYPES {
        s.insert(name, text);
    }
    s
}

// A share directory with the types with a header, made once.
// Written once for every test of the process: a gateway reading a definition while
// another test rewrites it would find it empty. One for each content, shared by every run:
// a directory for each process stayed behind (no test can remove what all of them use).
fn share_dir() -> PathBuf {
    static DIR: std::sync::OnceLock<PathBuf> = std::sync::OnceLock::new();
    DIR.get_or_init(|| {
        let content = HEADER_TYPES
            .iter()
            .flat_map(|(n, t)| n.bytes().chain(t.bytes()))
            .fold(0xcbf2_9ce4_8422_2325u64, |h, b| (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3));
        let dir = std::env::temp_dir().join(format!("cromd-test-share-{}-{content:016x}", crom_core::domain::own_uid()));
        for (name, text) in HEADER_TYPES {
            let mut parts = name.split('/');
            let (package, kind, file) = (parts.next().unwrap(), parts.next().unwrap(), parts.next().unwrap());
            let at = dir.join(package).join(kind);
            std::fs::create_dir_all(&at).unwrap();
            // Another run may write the same file now: each with its own temporary.
            let tmp = at.join(format!("{file}.{kind}.{}.tmp", std::process::id()));
            std::fs::write(&tmp, text).unwrap();
            std::fs::rename(&tmp, at.join(format!("{file}.{kind}"))).unwrap();
        }
        dir
    })
    .clone()
}

fn hash_of(ros_type: &str) -> TypeHash {
    Registry::new(interfaces()).hash(ros_type).unwrap()
}

#[derive(Debug, Clone, PartialEq)]
struct Text(String);

impl Message for Text {
    const TYPE: &'static str = TEXT;

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        out.extend_from_slice(&encode_text(&self.0));
        Ok(())
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        let len = bytes.get(4..8).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize);
        match len.and_then(|l| bytes.get(8..8 + l.checked_sub(1)?)) {
            Some(text) => Ok(Text(String::from_utf8_lossy(text).into_owned())),
            None => Err(MessageError("truncated".into())),
        }
    }
}

fn encode_text(s: &str) -> Vec<u8> {
    let mut out = crom::cdr::HEADER_LE.to_vec();
    out.extend_from_slice(&(s.len() as u32 + 1).to_le_bytes());
    out.extend_from_slice(s.as_bytes());
    out.push(0);
    out
}

// Whether the daemon answers `get_type_description` for its nodes here (Aud-31): where
// type_description_interfaces is installed, each node announces that service too.
fn described() -> bool {
    crom::types::Registry::new(crom::types::ShareDirs::from_env())
        .description("type_description_interfaces/srv/GetTypeDescription")
        .is_ok()
}

fn eventually<R>(what: &str, mut f: impl FnMut() -> Option<R>) -> R {
    let deadline = Instant::now() + TIMEOUT;
    loop {
        if let Some(r) = f() {
            return r;
        }
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(5));
    }
}

type Graph = Arc<Mutex<BTreeMap<String, Entity>>>;
// Payload and attachment of each sample an external subscriber received.
type Samples = Receiver<(Vec<u8>, Option<Vec<u8>>)>;

// A domain directory, a gateway on it and an external Zenoh peer.
struct Fixture {
    dir: PathBuf,
    gateway: Option<Gateway>,
    ext: Session,
    graph: Graph,
    _graph_sub: Subscriber,
    // Where the gateway listens, for other peers to join.
    endpoint: String,
}

// Whether the next gateways carry messages under real-time scheduling (D-193); they do unless told.
static FIXTURE_REALTIME: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(true);

impl Fixture {
    fn new() -> Self {
        Self::with_clock(false)
    }

    // A gateway whose way in and out of ROS 2 keeps ordinary scheduling (`cromd --no-realtime`).
    // Only tests/realtime.rs asks for it.
    #[allow(dead_code)]
    fn ordinary() -> Self {
        FIXTURE_REALTIME.store(false, Ordering::SeqCst);
        Self::new()
    }

    // With `sim`, a gateway whose clock follows `/clock` whoever publishes it (pinned).
    fn with_clock(sim: bool) -> Self {
        Self::start(sim, share_dir())
    }

    // A gateway that reads the definitions of the types in `share`.
    fn start(sim: bool, share: PathBuf) -> Self {
        Self::with_policy(sim, share, cromd::policy::Policy::default())
    }

    // A gateway that lets cross what `policy` says.
    fn with_policy(sim: bool, share: PathBuf, policy: cromd::policy::Policy) -> Self {
        let clock = if sim { ClockPolicy::Sim } else { ClockPolicy::Auto };
        Self::build(clock, share, policy, Duration::from_millis(10))
    }

    // A gateway that drives world `default` of Gazebo, giving it up after `patience`.
    fn driving_gazebo(patience: Duration) -> Self {
        Self::configured(
            ClockPolicy::Gazebo("default".into()),
            share_dir(),
            Default::default(),
            Duration::from_millis(10),
            patience,
        )
    }

    // A gateway that looks only every `scan`, unless told (D-96).
    fn build(clock: ClockPolicy, share: PathBuf, policy: cromd::policy::Policy, scan: Duration) -> Self {
        Self::configured(clock, share, policy, scan, Duration::from_secs(10))
    }

    fn configured(
        clock: ClockPolicy,
        share: PathBuf,
        policy: cromd::policy::Policy,
        scan: Duration,
        patience: Duration,
    ) -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir =
            PathBuf::from(format!("/dev/shm/cromd-test-{}-{}", std::process::id(), N.fetch_add(1, Ordering::Relaxed)));
        let _ = std::fs::remove_dir_all(&dir);
        // The port is free when we ask, but another test may take it before the gateway
        // listens on it: try again with another one.
        let (gateway, endpoint) = (0..10)
            .find_map(|_| {
                let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
                let endpoint = format!("tcp/127.0.0.1:{port}");
                let domain = Domain::with_dir(DOMAIN, &dir).unwrap();
                let mut config = GatewayConfig::new(domain, Config::listening_peer(&endpoint));
                config.scan_period = scan;
                // What the gateway does, on the console, to see why a test failed.
                config.verbose = std::env::var_os("CROMD_TEST_VERBOSE").is_some();
                config.host = Some("machine a".into());
                config.clock = clock.clone();
                config.conduct_patience = patience;
                config.interfaces = crom_idl::ShareDirs::new([share.clone()]);
                config.policy = policy.clone();
                config.realtime = FIXTURE_REALTIME.load(Ordering::SeqCst);
                Gateway::start(config).ok().map(|g| (g, endpoint))
            })
            .expect("gateway");
        let ext = Session::open(&Config::connecting_peer(&endpoint)).expect("external peer");

        let graph: Graph = Arc::new(Mutex::new(BTreeMap::new()));
        let g = graph.clone();
        let graph_sub = ext
            .declare_liveliness_subscriber(&format!("{LIVELINESS_PREFIX}/**"), true, move |s| {
                let mut map = g.lock().unwrap();
                match s.kind {
                    SampleKind::Put => {
                        map.insert(s.key.to_string(), Entity::parse(s.key).expect("the gateway emits valid tokens"));
                    }
                    SampleKind::Delete => {
                        map.remove(s.key);
                    }
                }
            })
            .unwrap();
        Fixture { dir, gateway: Some(gateway), ext, graph, _graph_sub: graph_sub, endpoint }
    }

    fn component(&self, namespace: &str, name: &str) -> Component<MemorySource> {
        Component::builder(name)
            .namespace(namespace)
            .domain(Domain::with_dir(DOMAIN, &self.dir).unwrap())
            .interfaces(interfaces())
            .build()
            .unwrap()
    }

    fn stats(&self) -> Stats {
        self.gateway.as_ref().unwrap().stats()
    }

    // Entities announced by the gateway, as the external peer sees them.
    fn gateway_entities(&self) -> Vec<Entity> {
        let zid = self.gateway.as_ref().unwrap().zid().to_string();
        self.graph.lock().unwrap().values().filter(|e| e.zid == zid).cloned().collect()
    }

    fn wait_stats(&self, what: &str, f: impl Fn(&Stats) -> bool) -> Stats {
        eventually(what, || Some(self.stats()).filter(|s| f(s)))
    }

    // Lets the gateway read the records at least twice more.
    fn settle(&self) {
        let now = self.stats().scans;
        self.wait_stats("two more scans", |s| s.scans >= now + 2);
    }

    // What a ROS 2 subscriber would do: announce itself and subscribe to the data key.
    fn external_subscriber(&self, topic: &str, ros_type: &str) -> (Token, Subscriber, Samples) {
        let hash = hash_of(ros_type);
        let entity = Entity {
            domain_id: DOMAIN,
            zid: self.ext.zid(),
            node_id: 0,
            entity_id: 1,
            kind: EntityKind::Subscription,
            enclave: "/".into(),
            namespace: "/".into(),
            node_name: "external".into(),
            endpoint: Some(Endpoint {
                name: topic.into(),
                ros_type: ros_type.into(),
                type_hash: hash,
                qos: Qos::default(),
                backends: vec![],
            }),
        };
        let (tx, rx) = channel();
        let tx = Mutex::new(tx);
        let sub = self
            .ext
            .declare_subscriber(&topic_key(DOMAIN, topic, ros_type, &hash, None).unwrap(), move |s| {
                let _ = tx.lock().unwrap().send((s.payload.to_vec(), s.attachment.map(<[u8]>::to_vec)));
            })
            .unwrap();
        let token = self.ext.declare_token(&entity.token().unwrap()).unwrap();
        (token, sub, rx)
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        self.gateway = None;
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}
