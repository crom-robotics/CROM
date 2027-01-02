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

//! Services across the gateway, against an "external" Zenoh peer in this process that
//! does what `rmw_zenoh` does: a queryable to serve, a query to ask.
//! No router, no ROS, no multicast: the gateway listens on a private loopback port.

use crom::{Client, Component, Domain, Message, MessageError, Options, Server, Service};
use crom_idl::{MemorySource, Registry, TypeHash};
use crom_zenoh::protocol::{topic_key, Attachment, Endpoint, Entity, EntityKind, Qos, LIVELINESS_PREFIX};
use crom_zenoh::session::{Config, PendingQuery, Queryable, SampleKind, Session, Subscriber, Token};
use cromd::{Gateway, GatewayConfig, Stats};
use std::collections::BTreeMap;
use std::net::TcpListener;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::mpsc::{channel, Receiver, RecvTimeoutError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const TIMEOUT: Duration = Duration::from_secs(10);
const QUIET: Duration = Duration::from_millis(300);
const DOMAIN: u32 = 9;
const ADD: &str = "test_srvs/srv/Add";

fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    // What every service type is built on, as ROS 2 has it.
    s.insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec").insert(
        "service_msgs/msg/ServiceEventInfo",
        "uint8 REQUEST_SENT=0\nuint8 REQUEST_RECEIVED=1\nuint8 RESPONSE_SENT=2\nuint8 RESPONSE_RECEIVED=3\n\
         uint8 event_type\nbuiltin_interfaces/Time stamp\nchar[16] client_gid\nint64 sequence_number",
    );
    s.insert(ADD, "int64 a\nint64 b\n---\nint64 sum").insert("test_srvs/srv/Other", "int64 a\n---\nint64 sum");
    s
}

fn hash_of(ros_type: &str) -> TypeHash {
    Registry::new(interfaces()).hash(ros_type).unwrap()
}

fn key_of(name: &str, ros_type: &str) -> String {
    topic_key(DOMAIN, name, ros_type, &hash_of(ros_type), None).unwrap()
}

fn encode(values: &[i64]) -> Vec<u8> {
    let mut out = crom::cdr::HEADER_LE.to_vec();
    for value in values {
        out.extend_from_slice(&value.to_le_bytes());
    }
    out
}

fn numbers(bytes: &[u8]) -> Vec<i64> {
    bytes.get(4..).unwrap_or(&[]).chunks_exact(8).map(|b| i64::from_le_bytes(b.try_into().unwrap())).collect()
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct AddRequest {
    a: i64,
    b: i64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct AddResponse {
    sum: i64,
}

impl Message for AddRequest {
    const TYPE: &'static str = "test_srvs/srv/Add_Request";
    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        out.extend_from_slice(&encode(&[self.a, self.b]));
        Ok(())
    }
    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        match numbers(bytes).as_slice() {
            [a, b] => Ok(AddRequest { a: *a, b: *b }),
            _ => Err(MessageError("not two numbers".into())),
        }
    }
}

impl Message for AddResponse {
    const TYPE: &'static str = "test_srvs/srv/Add_Response";
    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        out.extend_from_slice(&encode(&[self.sum]));
        Ok(())
    }
    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        match numbers(bytes).as_slice() {
            [sum] => Ok(AddResponse { sum: *sum }),
            _ => Err(MessageError("not one number".into())),
        }
    }
}

struct Add;

impl Service for Add {
    const TYPE: &'static str = ADD;
    type Request = AddRequest;
    type Response = AddResponse;
}

fn add(request: &AddRequest) -> AddResponse {
    AddResponse { sum: request.a + request.b }
}

// The writers of the reply topics of `service`, one for each client (D-171), and of its
// requests: by the slots in shared memory, whoever wrote them (the gateway has no records).
fn service_slots(dir: &std::path::Path, service: &str) -> (usize, usize) {
    let replies = crom_shm::topic_key(&format!("{service}/_crom_reply/")).unwrap();
    let requests = crom_shm::topic_key(&format!("{service}/_crom_request")).unwrap();
    let slots = crom_shm::slots(dir).unwrap();
    let count = |wanted: &dyn Fn(&str) -> bool| slots.iter().filter(|(k, _)| wanted(k)).map(|(_, w)| w.len()).sum();
    (count(&|k: &str| k.starts_with(&replies)), count(&|k: &str| k == requests))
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

fn gid(n: u8) -> [u8; 16] {
    [n; 16]
}

type Graph = Arc<Mutex<BTreeMap<String, Entity>>>;

// What a query of the external peer got.
#[derive(Debug, Clone, PartialEq)]
enum Answer {
    Got { ok: bool, payload: Vec<u8>, attachment: Option<Vec<u8>> },
    Done,
}

struct TellDone(Mutex<std::sync::mpsc::Sender<Answer>>);

impl Drop for TellDone {
    fn drop(&mut self) {
        let _ = self.0.lock().unwrap().send(Answer::Done);
    }
}

// A request the external server received: what was asked, who asked, and the query to answer.
struct Asked {
    numbers: Vec<i64>,
    attachment: Option<Attachment>,
    query: PendingQuery,
}

// A domain directory, a gateway on it and an external Zenoh peer.
struct Fixture {
    dir: PathBuf,
    gateway: Option<Gateway>,
    ext: Session,
    graph: Graph,
    _graph_sub: Subscriber,
    endpoint: String,
}

impl Fixture {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/cromd-services-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        // The port is free when we ask, but another test may take it first: try again.
        let (gateway, endpoint) = (0..10)
            .find_map(|_| {
                let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
                let endpoint = format!("tcp/127.0.0.1:{port}");
                let domain = Domain::with_dir(DOMAIN, &dir).unwrap();
                let mut config = GatewayConfig::new(domain, Config::listening_peer(&endpoint));
                config.scan_period = Duration::from_millis(10);
                config.host = Some("machine a".into());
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

    fn component(&self, name: &str) -> Component<MemorySource> {
        component_in(&self.dir, name)
    }

    fn stats(&self) -> Stats {
        self.gateway.as_ref().unwrap().stats()
    }

    fn wait_stats(&self, what: &str, f: impl Fn(&Stats) -> bool) -> Stats {
        eventually(what, || Some(self.stats()).filter(|s| f(s)))
    }

    // Lets the gateway read the records at least twice more.
    fn settle(&self) {
        let now = self.stats().scans;
        self.wait_stats("two more scans", |s| s.scans >= now + 2);
    }

    // The entity the gateway announces for a service of this machine, if it does.
    fn announced(&self, kind: EntityKind, name: &str) -> Option<Entity> {
        let zid = self.gateway.as_ref().unwrap().zid().to_string();
        let graph = self.graph.lock().unwrap();
        let found = graph
            .values()
            .find(|e| e.zid == zid && e.kind == kind && e.endpoint.as_ref().is_some_and(|ep| ep.name == name));
        found.cloned()
    }

    // What a ROS 2 client does: a query on the key of the service, with who asks.
    fn ask(&self, name: &str, ros_type: &str, payload: &[u8], attachment: Option<&[u8]>) -> Receiver<Answer> {
        let (tx, rx) = channel();
        let done = TellDone(Mutex::new(tx.clone()));
        let tx = Mutex::new(tx);
        self.ext
            .get(&key_of(name, ros_type), payload, attachment, Some(TIMEOUT), move |r| {
                let _keep = &done;
                let _ = tx.lock().unwrap().send(Answer::Got {
                    ok: r.ok,
                    payload: r.payload.to_vec(),
                    attachment: r.attachment.map(<[u8]>::to_vec),
                });
            })
            .unwrap();
        rx
    }

    // Asks for a sum as client `who` with request number `sequence`.
    fn ask_sum(&self, a: i64, b: i64, sequence: i64, who: u8) -> Receiver<Answer> {
        let attachment = Attachment { sequence, timestamp_ns: 1, gid: gid(who), check: None }.encode();
        self.ask("/add", ADD, &encode(&[a, b]), Some(&attachment))
    }

    // What a ROS 2 server does: a queryable on the key of the service, and its token.
    fn external_server(&self, name: &str, ros_type: &str) -> (Token, Queryable, Receiver<Asked>) {
        external_server(&self.ext, name, ros_type)
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        self.gateway = None;
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn component_in(dir: &std::path::Path, name: &str) -> Component<MemorySource> {
    Component::builder(name).domain(Domain::with_dir(DOMAIN, dir).unwrap()).interfaces(interfaces()).build().unwrap()
}

fn external_server(session: &Session, name: &str, ros_type: &str) -> (Token, Queryable, Receiver<Asked>) {
    let entity = Entity {
        domain_id: DOMAIN,
        zid: session.zid(),
        node_id: 0,
        entity_id: 1,
        kind: EntityKind::ServiceServer,
        enclave: "/".into(),
        namespace: "/".into(),
        node_name: "external".into(),
        endpoint: Some(Endpoint {
            name: name.into(),
            ros_type: ros_type.into(),
            type_hash: hash_of(ros_type),
            qos: Qos::default(),
            backends: vec![],
        }),
    };
    let (tx, rx) = channel();
    let tx = Mutex::new(tx);
    let queryable = session
        .declare_queryable(&key_of(name, ros_type), move |q| {
            if let Some(query) = q.keep() {
                let attachment = q.attachment.and_then(|a| Attachment::decode(a).ok());
                let _ = tx.lock().unwrap().send(Asked { numbers: numbers(q.payload), attachment, query });
            }
        })
        .unwrap();
    let token = session.declare_token(&entity.token().unwrap()).unwrap();
    (token, queryable, rx)
}

// Answers a request as a ROS 2 server does: the sum, with the number of the request and who asked.
fn answer_sum(asked: &Asked) {
    let from = asked.attachment.expect("a request says who asks");
    let attachment = Attachment { sequence: from.sequence, timestamp_ns: 2, gid: from.gid, check: None };
    let sum: i64 = asked.numbers.iter().sum();
    asked.query.reply(&key_of("/add", ADD), &encode(&[sum]), Some(&attachment.encode())).unwrap();
}

// Everything a query got until it was done.
fn answers(rx: &Receiver<Answer>) -> Vec<Answer> {
    let mut all = Vec::new();
    loop {
        match rx.recv_timeout(TIMEOUT * 3).expect("the query never finished") {
            Answer::Done => return all,
            got => all.push(got),
        }
    }
}

// The sum a query got, with the number and the asker its answer carries.
fn sum_of(rx: &Receiver<Answer>) -> Option<(i64, i64, [u8; 16])> {
    let all = answers(rx);
    let good: Vec<&Answer> = all.iter().filter(|a| matches!(a, Answer::Got { ok: true, .. })).collect();
    assert!(good.len() <= 1, "more than one answer to one request: {all:?}");
    match good.first() {
        Some(Answer::Got { payload, attachment, .. }) => {
            let attachment = Attachment::decode(attachment.as_ref().expect("an answer says what it answers")).unwrap();
            Some((numbers(payload)[0], attachment.sequence, attachment.gid))
        }
        _ => None,
    }
}

// A server that serves in its own thread until told to stop.
struct Serving {
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<usize>>,
}

impl Serving {
    fn start(mut server: Server<Add>) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let flag = stop.clone();
        let thread = std::thread::spawn(move || {
            let mut served = 0;
            while !flag.load(Ordering::SeqCst) {
                served += server.serve(add).unwrap();
                std::thread::sleep(Duration::from_millis(1));
            }
            served
        });
        Serving { stop, thread: Some(thread) }
    }

    fn stop(mut self) -> usize {
        self.stop.store(true, Ordering::SeqCst);
        self.thread.take().unwrap().join().unwrap()
    }
}

impl Drop for Serving {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

// Asks until the gateway answers: the queryable needs a moment to be known to the peer.
fn wait_offered(f: &Fixture) {
    eventually("the service to be offered outside", || {
        f.announced(EntityKind::ServiceServer, "/add")?;
        sum_of(&f.ask_sum(0, 0, 1_000_000, 200)).map(|_| ())
    });
}

fn call_wait(client: &mut Client<Add>, a: i64, b: i64) -> Option<AddResponse> {
    client.call_wait(&AddRequest { a, b }, TIMEOUT).unwrap()
}

#[test]
fn a_service_served_here_is_announced_and_answers_whoever_asks_outside() {
    let f = Fixture::new();
    let mut component = f.component("adder");
    let serving = Serving::start(component.serve::<Add>("/add").unwrap());

    // Announced as a service of its node, with the type and the hash ROS 2 gives it.
    let entity = eventually("the service on the graph", || f.announced(EntityKind::ServiceServer, "/add"));
    let endpoint = entity.endpoint.as_ref().unwrap();
    assert_eq!((endpoint.ros_type.as_str(), endpoint.type_hash), (ADD, hash_of(ADD)));
    assert_eq!(entity.node_name, "adder");
    // The topics it is made of are not announced.
    assert!(f
        .graph
        .lock()
        .unwrap()
        .values()
        .all(|e| e.endpoint.as_ref().map_or(true, |ep| !ep.name.contains("_crom_"))));
    wait_offered(&f);
    // Counters are published at the end of a scan, after the bridge opens.
    f.wait_stats("the bridge counted", |s| s.services_served == 1);

    // The answer carries the number of the request and who asked, as the client gave them.
    assert_eq!(sum_of(&f.ask_sum(2, 3, 7, 1)), Some((5, 7, gid(1))));
    assert_eq!(sum_of(&f.ask_sum(-10, 4, i64::MAX, 2)), Some((-6, i64::MAX, gid(2))));
    // Many at once, from two clients that use the same numbers: each gets its own.
    let pending: Vec<(i64, u8, Receiver<Answer>)> =
        (0..40).map(|n| (n, (n % 2) as u8 + 1, f.ask_sum(n, 100, n / 2 + 1, (n % 2) as u8 + 1))).collect();
    for (n, who, rx) in &pending {
        assert_eq!(sum_of(rx), Some((n + 100, n / 2 + 1, gid(*who))), "request {n}");
    }
    let before = f.stats();
    assert!(before.calls_in >= 42 && before.replies_out >= 42, "{before:?}");
    assert_eq!(before.errors, 0);

    // What is not a request of ROS 2 gets no answer, and harms nobody.
    let no_attachment = f.ask("/add", ADD, &encode(&[1, 1]), None);
    assert_eq!(sum_of(&no_attachment), None);
    let bad_attachment = f.ask("/add", ADD, &encode(&[1, 1]), Some(b"who?"));
    assert_eq!(sum_of(&bad_attachment), None);
    // Too large for the service: dropped, and the query ends.
    let attachment = Attachment { sequence: 1, timestamp_ns: 1, gid: gid(3), check: None }.encode();
    let huge = f.ask("/add", ADD, &vec![0u8; 200_000], Some(&attachment));
    assert_eq!(sum_of(&huge), None);
    let after = f.wait_stats("the refused queries to be counted", |s| s.errors == 2 && s.dropped_in == 1);
    assert_eq!(after.calls_in, before.calls_in);
    assert_eq!(sum_of(&f.ask_sum(20, 22, 9, 4)), Some((42, 9, gid(4))));

    // The server leaves: the service leaves the graph and nobody answers.
    assert!(serving.stop() >= 43);
    eventually("the service to leave the graph", || {
        f.announced(EntityKind::ServiceServer, "/add").is_none().then_some(())
    });
    f.wait_stats("the bridge to go", |s| s.services_served == 0);
    // What is asked now waits a while for a server to come back, and ends without an answer.
    let asked = Instant::now();
    assert_eq!(sum_of(&f.ask_sum(1, 1, 10, 4)), None);
    assert!(asked.elapsed() > Duration::from_secs(5), "given up after {:?}", asked.elapsed());
    eventually("the gateway to leave its slot", || {
        crom_shm::writers(&f.dir, "/add/_crom_request").unwrap().is_empty().then_some(())
    });
}

// The voluntary switches of each thread of this process called `name`, by thread: how often
// each woke. Tests run in parallel: threads of other tests come and go.
fn wakeups_of(name: &str) -> BTreeMap<String, u64> {
    let mut out = BTreeMap::new();
    for task in std::fs::read_dir("/proc/self/task").unwrap().flatten() {
        let comm = std::fs::read_to_string(task.path().join("comm")).unwrap_or_default();
        if comm.trim() == name {
            let status = std::fs::read_to_string(task.path().join("status")).unwrap_or_default();
            let n = status.lines().find_map(|l| l.strip_prefix("voluntary_ctxt_switches:"));
            out.insert(task.file_name().to_string_lossy().into_owned(), n.map_or(0, |n| n.trim().parse().unwrap_or(0)));
        }
    }
    out
}

#[test]
fn a_service_nobody_has_called_yet_costs_its_reader_no_wakeups() {
    // Its server has never replied, so its slot of replies does not exist yet: the reader
    // waits for the slots to change, it does not look again every few milliseconds.
    let f = Fixture::new();
    let mut component = f.component("idle");
    let _server = component.serve::<Add>("/add").unwrap();
    eventually("the service to be offered outside", || f.announced(EntityKind::ServiceServer, "/add"));
    f.wait_stats("the bridge to open", |s| s.services_served == 1);
    std::thread::sleep(Duration::from_millis(500));
    let before = wakeups_of("cromd-replies");
    std::thread::sleep(Duration::from_secs(3));
    let after = wakeups_of("cromd-replies");
    // Each reader that lived through the 3 s: its wait ends at most once a second (and when
    // something changes); polling was 150.
    let woke: Vec<u64> = before.iter().filter_map(|(tid, b)| after.get(tid).map(|a| a.saturating_sub(*b))).collect();
    assert!(!woke.is_empty(), "no reader of replies lived through the 3 s");
    assert!(woke.iter().all(|w| *w <= 8), "readers of replies woke {woke:?} times in 3 s");
}

#[test]
fn what_is_asked_while_no_server_is_alive_waits_for_the_next_one() {
    // A client outside saw the service a moment ago and asks just when its server is
    // gone: nobody took the request, so the server that comes next gets it.
    let f = Fixture::new();
    let mut component = f.component("adder");
    let serving = Serving::start(component.serve::<Add>("/add").unwrap());
    wait_offered(&f);
    let before = f.stats();
    serving.stop();
    // Whatever the gateway believes, the slot of the server knows that it is gone.
    let waiting: Vec<Receiver<Answer>> = (0..5).map(|n| f.ask_sum(n, 10, n + 1, 8)).collect();
    std::thread::sleep(QUIET);
    for rx in &waiting {
        assert_eq!(rx.try_recv().err(), Some(std::sync::mpsc::TryRecvError::Empty), "answered by nobody?");
    }
    let again = Serving::start(component.serve::<Add>("/add").unwrap());
    for (n, rx) in waiting.iter().enumerate() {
        assert_eq!(sum_of(rx), Some((n as i64 + 10, n as i64 + 1, gid(8))), "request {n}");
    }
    // Each of them was served once.
    assert_eq!(again.stop(), 5);
    assert_eq!(f.stats().calls_in, before.calls_in + 5);

    // More than the gateway keeps: the ones that do not fit are let go, the rest wait.
    let many: Vec<Receiver<Answer>> = (0..80).map(|n| f.ask_sum(n, 0, n + 1, 9)).collect();
    f.wait_stats("the ones that do not fit to be let go", |s| s.dropped_in == before.dropped_in + 16);
    let last = Serving::start(component.serve::<Add>("/add").unwrap());
    let answered = many.iter().filter(|rx| sum_of(rx).is_some()).count();
    assert_eq!(answered, 64);
    assert_eq!(last.stop(), 64);
    assert_eq!(f.stats().errors, 0);
}

#[test]
fn a_query_waits_for_a_slow_server_and_ends_if_the_server_leaves() {
    let f = Fixture::new();
    let mut component = f.component("adder");
    let mut server = component.serve::<Add>("/add").unwrap();
    eventually("the service on the graph", || f.announced(EntityKind::ServiceServer, "/add"));
    f.wait_stats("the bridge", |s| s.services_served == 1);
    // Asked until the request reaches the server: the peers need a moment.
    let (request, ticket, first) = eventually("a request at the server", || {
        let rx = f.ask_sum(1, 2, 5, 1);
        let deadline = Instant::now() + QUIET;
        while Instant::now() < deadline {
            if let Some((request, ticket)) = server.take().unwrap() {
                return Some((request, ticket, rx));
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        None
    });
    // What was asked while the peers met is not our business.
    while server.take().unwrap().is_some() {}
    // The server takes its time: the query waits.
    assert_eq!(first.recv_timeout(QUIET), Err(RecvTimeoutError::Timeout));
    let second = f.ask_sum(3, 4, 6, 1);
    let (later, later_ticket) = eventually("the second request", || server.take().unwrap());
    // Answered in another order: each query gets its own answer.
    server.reply(later_ticket, &add(&later)).unwrap();
    assert_eq!(sum_of(&second), Some((7, 6, gid(1))));
    server.reply(ticket, &add(&request)).unwrap();
    assert_eq!(sum_of(&first), Some((3, 5, gid(1))));
    // A second reply to one request answers nothing.
    server.reply(ticket, &AddResponse { sum: -1 }).unwrap();

    // A request the server never answers ends when the server leaves: nobody waits for ever.
    let orphan = f.ask_sum(5, 5, 7, 1);
    eventually("the request at the server", || server.take().unwrap());
    assert_eq!(orphan.recv_timeout(QUIET), Err(RecvTimeoutError::Timeout));
    drop(server);
    // Not at once: the gateway stays a little after the last server, for whoever is asking.
    assert_eq!(sum_of(&orphan), None);
    assert_eq!(f.stats().errors, 0);
}

#[test]
fn a_server_that_starts_again_is_offered_again() {
    let f = Fixture::new();
    for round in 0..3 {
        let mut component = f.component("adder");
        let serving = Serving::start(component.serve::<Add>("/add").unwrap());
        wait_offered(&f);
        for n in 0..5 {
            assert_eq!(sum_of(&f.ask_sum(round, n, n + 1, 9)), Some((round + n, n + 1, gid(9))), "round {round}");
        }
        serving.stop();
        drop(component);
        eventually("the service to leave the graph", || {
            f.announced(EntityKind::ServiceServer, "/add").is_none().then_some(())
        });
        f.wait_stats("the bridge to go", |s| s.services_served == 0);
    }
    assert_eq!(f.stats().errors, 0);
}

#[test]
fn a_server_that_takes_over_at_once_answers_what_is_asked_meanwhile() {
    // One server leaves and another one arrives before the gateway looks again: what is
    // asked in between is answered by the new one, and the gateway must not let it go.
    let f = Fixture::new();
    let mut component = f.component("adder");
    let mut serving = Serving::start(component.serve::<Add>("/add").unwrap());
    wait_offered(&f);
    for round in 0..40 {
        serving.stop();
        let next = component.serve::<Add>("/add").unwrap();
        let asked = f.ask_sum(round, 1, round + 1, 6);
        serving = Serving::start(next);
        assert_eq!(sum_of(&asked), Some((round + 1, round + 1, gid(6))), "round {round}");
    }
    serving.stop();
    assert_eq!(f.stats().errors, 0);
}

#[test]
fn two_local_servers_of_a_service_give_one_answer_outside() {
    let f = Fixture::new();
    let (mut one, mut other) = (f.component("one"), f.component("other"));
    let first = Serving::start(one.serve::<Add>("/add").unwrap());
    wait_offered(&f);
    let second = Serving::start(other.serve::<Add>("/add").unwrap());
    f.settle();
    for n in 0..10 {
        assert_eq!(sum_of(&f.ask_sum(n, 1, n + 1, 5)), Some((n + 1, n + 1, gid(5))));
    }
    // The first one leaves: the other still answers, through the same bridge.
    first.stop();
    drop(one);
    f.settle();
    for n in 0..10 {
        assert_eq!(sum_of(&f.ask_sum(n, 2, n + 100, 5)), Some((n + 2, n + 100, gid(5))));
    }
    assert_eq!(f.stats().services_served, 1);
    second.stop();
}

#[test]
fn a_service_served_outside_is_asked_by_local_clients() {
    let f = Fixture::new();
    let mut component = f.component("asker");
    let mut client = component.client::<Add>("/add").unwrap();
    // The client is announced, but nobody serves: not ready, and nothing is bridged.
    let entity = eventually("the client on the graph", || f.announced(EntityKind::ServiceClient, "/add"));
    assert_eq!(entity.endpoint.as_ref().unwrap().type_hash, hash_of(ADD));
    f.settle();
    assert!(!client.server_ready());
    assert_eq!(f.stats().services_called, 0);
    // Asked to nobody: it must not arrive later, when a server shows up.
    client.call(&AddRequest { a: 666, b: 0 }).unwrap();

    let (token, queryable, asked) = f.external_server("/add", ADD);
    eventually("the server to be seen", || client.server_ready().then_some(()));
    f.wait_stats("the bridge counted", |s| s.services_called == 1);
    // The request arrives as one of ROS 2: who asks (the gateway) and a number.
    let number = client.call(&AddRequest { a: 2, b: 3 }).unwrap();
    let got = asked.recv_timeout(TIMEOUT).expect("the request outside");
    assert_eq!(got.numbers, [2, 3]);
    let attachment = got.attachment.expect("an attachment");
    assert!(attachment.sequence >= 1 && attachment.timestamp_ns > 0);
    // Nothing comes while the server thinks.
    assert_eq!(client.take().unwrap(), None);
    answer_sum(&got);
    eventually("the answer", || client.take().unwrap()).eq(&(number, AddResponse { sum: 5 })).then_some(()).unwrap();
    assert_eq!(asked.recv_timeout(QUIET).err(), Some(RecvTimeoutError::Timeout), "what was asked to nobody arrived");

    // Two clients, of two components, asking at once: each gets its own answers.
    let mut other_component = f.component("other");
    let mut other = other_component.client::<Add>("/add").unwrap();
    eventually("the server to be seen by the other", || other.server_ready().then_some(()));
    let stop = Arc::new(AtomicBool::new(false));
    let flag = stop.clone();
    let server = std::thread::spawn(move || {
        let mut sequences = Vec::new();
        while !flag.load(Ordering::SeqCst) {
            if let Ok(got) = asked.recv_timeout(Duration::from_millis(20)) {
                sequences.push(got.attachment.unwrap().sequence);
                answer_sum(&got);
            }
        }
        sequences
    });
    let ask = |client: &mut Client<Add>, base: i64| {
        for n in 0..25 {
            assert_eq!(call_wait(client, base, n), Some(AddResponse { sum: base + n }), "{base} + {n}");
        }
    };
    std::thread::scope(|scope| {
        scope.spawn(|| ask(&mut client, 1000));
        scope.spawn(|| ask(&mut other, 2000));
    });
    // A reply is counted just after the client has it: the count may come a moment later.
    let stats = f.wait_stats("every call and reply counted", |s| s.calls_out >= 51 && s.replies_in >= 51);
    assert_eq!(stats.errors, 0);

    // The server leaves: the clients see it, and a request gets no answer.
    drop((token, queryable));
    eventually("the server to be gone", || (!client.server_ready()).then_some(()));
    f.wait_stats("the bridge to go", |s| s.services_called == 0);
    assert_eq!(client.call_wait(&AddRequest { a: 1, b: 1 }, QUIET).unwrap(), None);
    stop.store(true, Ordering::SeqCst);
    // The numbers the gateway gave its requests never repeat.
    let mut sequences = server.join().unwrap();
    let all = sequences.len();
    sequences.sort_unstable();
    sequences.dedup();
    assert_eq!(sequences.len(), all);
    assert_eq!(service_slots(&f.dir, "/add").0, 0, "the gateway left a reply topic");
}

// A request asked outside that gets no answer (lost on the way, or by a server that never
// answers) is counted by the gateway and told to its client as an answer lost, before its
// next answer (D-175): the client's core counts it, and `crom ps` with it.
#[test]
fn a_request_asked_outside_that_gets_no_answer_is_told_lost_to_its_client() {
    let f = Fixture::new();
    let mut component = f.component("asker");
    let mut client = component.client::<Add>("/add").unwrap();
    let (_token, _queryable, asked) = f.external_server("/add", ADD);
    eventually("the server to be seen", || client.server_ready().then_some(()));
    // Let go with no answer: whoever asked is told no answer comes.
    client.call(&AddRequest { a: 1, b: 1 }).unwrap();
    drop(asked.recv_timeout(TIMEOUT).expect("the request outside"));
    f.wait_stats("the lost request to be counted", |s| s.queries_lost == 1);
    assert_eq!(client.take().unwrap(), None, "told with the next answer");
    let number = client.call(&AddRequest { a: 2, b: 3 }).unwrap();
    answer_sum(&asked.recv_timeout(TIMEOUT).expect("the next request outside"));
    let told = eventually("the loss to be told", || match client.take() {
        Ok(None) => None,
        other => Some(other),
    });
    assert!(matches!(told, Err(crom::Error::Lost { count: 1, cause: crom::Loss::OnLink, .. })), "{told:?}");
    // Said by its cause, in every language (the text crosses the C interface as it is).
    let text = told.unwrap_err().to_string();
    assert!(text.contains("lost on the link between machines"), "{text}");
    assert_eq!(client.take().unwrap(), Some((number, AddResponse { sum: 5 })));
    assert_eq!(client.lost(), 1);
    // Where the tools look: the place of the client's reader in its reply topic.
    let asker = crom_shm::writers(&f.dir, "/add/_crom_request").unwrap().remove(0);
    let topic = crom_core::endpoint::reply_topic("/add", crom_core::endpoint::lineage(&asker));
    let lost: u64 = crom_shm::writers(&f.dir, &topic)
        .unwrap()
        .iter()
        .filter_map(|writer| crom_shm::inspect(&f.dir, &crom_shm::slot_name(&topic, writer).ok()?).ok())
        .flat_map(|info| info.readers)
        .map(|r| r.lost)
        .sum();
    assert_eq!(lost, 1);
    let stats = f.stats();
    assert_eq!((stats.queries_lost, stats.replies_in), (1, 1));
}

// Requests of a local client that its history overwrote before the gateway read them to ask
// outside are told to the client as requests lost (D-171), as a local server tells them:
// every request is answered or told lost, none in silence.
#[test]
fn requests_the_gateway_missed_are_told_lost_to_their_client() {
    let f = Fixture::new();
    let mut component = f.component("asker");
    let options = Options { history: 1, ..Options::default() };
    let mut client = component.client_with::<Add>("/add", options).unwrap();
    let (_token, _queryable, asked) = f.external_server("/add", ADD);
    eventually("the server to be seen", || client.server_ready().then_some(()));
    let stop = Arc::new(AtomicBool::new(false));
    let serving = {
        let stop = stop.clone();
        std::thread::spawn(move || {
            while !stop.load(Ordering::SeqCst) {
                if let Ok(a) = asked.recv_timeout(Duration::from_millis(20)) {
                    answer_sum(&a);
                }
            }
        })
    };
    // Bursts faster than the gateway asks outside, until it missed some. A burst is no longer
    // than the history of the client's answers (16) and is taken whole before the next one:
    // what the client is told is never overwritten, every loss is the gateway's.
    let (mut sent, mut answered, mut requests_lost) = (0u64, 0u64, 0u64);
    for _ in 0..200 {
        for n in 0..16 {
            client.call(&AddRequest { a: n, b: 1 }).unwrap();
            sent += 1;
        }
        eventually("every request answered or told lost", || {
            loop {
                match client.take() {
                    Ok(Some((_, r))) => {
                        assert!(r.sum >= 1);
                        answered += 1;
                    }
                    Ok(None) => break,
                    Err(crom::Error::Lost { count, cause: crom::Loss::ByServer, .. }) => requests_lost += count,
                    Err(e) => panic!("{e}"),
                }
            }
            (answered + requests_lost == sent).then_some(())
        });
        if requests_lost > 0 {
            break;
        }
    }
    stop.store(true, Ordering::SeqCst);
    serving.join().unwrap();
    assert!(requests_lost > 0, "the gateway never missed a request in {sent}");
    let stats = f.stats();
    assert_eq!(stats.requests_lost, requests_lost);
    assert_eq!(client.lost(), requests_lost);
    assert_eq!(stats.errors, 0);
}

// What crosses machines is checked end to end (D-185): queries and replies carry the check of
// what was sent; a query changed on its way is not asked, a reply changed on its way is no
// answer, and its client is told it was lost on the link.
#[test]
fn queries_and_replies_changed_on_their_way_are_refused() {
    use crom_shm::integrity::{topic_id, Check};
    let id = |way: &str| topic_id(&key_of("/add", ADD), way.as_bytes());
    let f = Fixture::new();
    // Served here: a query whose check does not match is never handed to the server.
    let mut component = f.component("adder");
    let serving = Serving::start(component.serve::<Add>("/add").unwrap());
    wait_offered(&f);
    f.wait_stats("the bridge counted", |s| s.services_served == 1);
    let ask = |sequence: i64, changed: bool| {
        let body = encode(&[2, 3]);
        let check = Check::of(id("request"), sequence as u64, 1, &body).value();
        let a = Attachment { sequence, timestamp_ns: 1, gid: gid(1), check };
        let sent = if changed { encode(&[2, 4]) } else { body };
        f.ask("/add", ADD, &sent, Some(&a.encode()))
    };
    let refused = f.stats().refused_in;
    assert_eq!(sum_of(&ask(8, true)), None, "changed: not asked");
    assert_eq!(f.stats().refused_in, refused + 1);
    let answers = answers(&ask(9, false));
    let Some(Answer::Got { ok: true, payload, attachment: Some(attachment) }) = answers.first() else {
        panic!("{answers:?}")
    };
    // The reply carries the check of what it answers.
    let a = Attachment::decode(attachment).unwrap();
    assert_eq!(numbers(payload), [5]);
    assert_eq!(a.check, Check::of(id("reply"), a.sequence as u64, a.timestamp_ns, payload).value());
    serving.stop();

    // Asked outside: the request carries its check; a reply changed on its way is no answer.
    let mut asker = f.component("asker");
    let mut client = asker.client::<Add>("/sum2").unwrap();
    let (_token, _queryable, asked) = f.external_server("/sum2", ADD);
    eventually("the server to be seen", || client.server_ready().then_some(()));
    client.call(&AddRequest { a: 1, b: 1 }).unwrap();
    let request = asked.recv_timeout(TIMEOUT).expect("the request outside");
    let r = request.attachment.expect("an attachment");
    let sid = |way: &str| topic_id(&key_of("/sum2", ADD), way.as_bytes());
    assert_eq!(r.check, Check::of(sid("request"), r.sequence as u64, r.timestamp_ns, &encode(&[1, 1])).value());
    let body = encode(&[2]);
    let bad = Check::of(sid("reply"), r.sequence as u64, 2, &encode(&[3])).value();
    let reply = Attachment { sequence: r.sequence, timestamp_ns: 2, gid: r.gid, check: bad };
    request.query.reply(&key_of("/sum2", ADD), &body, Some(&reply.encode())).unwrap();
    drop(request);
    f.wait_stats("the reply refused and the query lost", |s| s.refused_in > refused + 1 && s.queries_lost == 1);
    // Told with the next answer, as every gap is.
    let number = client.call(&AddRequest { a: 2, b: 3 }).unwrap();
    let next = asked.recv_timeout(TIMEOUT).expect("the next request outside");
    let from = next.attachment.expect("an attachment");
    let good = Attachment { sequence: from.sequence, timestamp_ns: 3, gid: from.gid, check: None };
    next.query.reply(&key_of("/sum2", ADD), &encode(&[5]), Some(&good.encode())).unwrap();
    drop(next);
    // The loss is told once and the answer given once; which comes first is not promised (the
    // answer may be read before the history that shows the gap has it).
    let mut next = || {
        eventually("the loss and the answer", || match client.take() {
            Ok(None) => None,
            other => Some(other),
        })
    };
    let (first, second) = (next(), next());
    let lost = |got: &Result<Option<(u64, AddResponse)>, crom::Error>| {
        matches!(got, Err(crom::Error::Lost { count: 1, cause: crom::Loss::OnLink, .. }))
    };
    let answer = |got: &Result<Option<(u64, AddResponse)>, crom::Error>| matches!(got, Ok(Some((n, AddResponse { sum: 5 }))) if *n == number);
    assert!((lost(&first) && answer(&second)) || (answer(&first) && lost(&second)), "{first:?}, then {second:?}");
    assert_eq!(client.take().unwrap(), None);
    assert_eq!(client.lost(), 1);
}

#[test]
fn a_service_of_another_type_outside_is_not_the_service() {
    let f = Fixture::new();
    let mut component = f.component("asker");
    let mut client = component.client::<Add>("/add").unwrap();
    let _other_type = f.external_server("/add", "test_srvs/srv/Other");
    let _other_name = f.external_server("/sum", ADD);
    eventually("the client on the graph", || f.announced(EntityKind::ServiceClient, "/add"));
    std::thread::sleep(QUIET);
    f.settle();
    assert!(!client.server_ready());
    assert_eq!(f.stats().services_called, 0);
    // The right one appears next to them: bridged.
    let (_token, _queryable, asked) = f.external_server("/add", ADD);
    eventually("the server to be seen", || client.server_ready().then_some(()));
    client.call(&AddRequest { a: 4, b: 4 }).unwrap();
    answer_sum(&asked.recv_timeout(TIMEOUT).unwrap());
    assert_eq!(eventually("the answer", || client.take().unwrap()).1, AddResponse { sum: 8 });
}

#[test]
fn a_local_server_is_preferred_to_one_outside() {
    let f = Fixture::new();
    let (mut serving_component, mut asking_component) = (f.component("adder"), f.component("asker"));
    let (_token, _queryable, asked) = f.external_server("/add", ADD);
    let serving = Serving::start(serving_component.serve::<Add>("/add").unwrap());
    let mut client = asking_component.client::<Add>("/add").unwrap();
    wait_offered(&f);
    // The questions of this test to see the service offered reached the server outside too.
    while asked.recv_timeout(QUIET).is_ok() {}
    for n in 0..10 {
        assert_eq!(call_wait(&mut client, n, n), Some(AddResponse { sum: 2 * n }));
    }
    // Nothing went out: the local server answered, in shared memory.
    assert_eq!(asked.recv_timeout(QUIET).err(), Some(RecvTimeoutError::Timeout));
    let stats = f.stats();
    assert_eq!((stats.calls_out, stats.services_called), (0, 0));

    // The local server leaves: the one outside takes over.
    serving.stop();
    drop(serving_component);
    f.wait_stats("the service outside to be bridged", |s| s.services_called == 1);
    eventually("the server outside to be seen", || client.server_ready().then_some(()));
    let number = client.call(&AddRequest { a: 30, b: 12 }).unwrap();
    answer_sum(&asked.recv_timeout(TIMEOUT).expect("the request outside"));
    assert_eq!(eventually("the answer", || client.take().unwrap()), (number, AddResponse { sum: 42 }));
}

#[test]
fn a_client_on_one_machine_asks_a_server_on_another() {
    let a = Fixture::new();
    // A second CROM system, as on another machine: its own shared memory and its own gateway.
    let dir_b = PathBuf::from(format!("{}-b", a.dir.display()));
    let _ = std::fs::remove_dir_all(&dir_b);
    let mut config =
        GatewayConfig::new(Domain::with_dir(DOMAIN, &dir_b).unwrap(), Config::connecting_peer(&a.endpoint));
    config.scan_period = Duration::from_millis(10);
    config.host = Some("robot-b".into());
    let gateway_b = Gateway::start(config).unwrap();

    let mut on_a = a.component("adder");
    let serving = Serving::start(on_a.serve::<Add>("/add").unwrap());
    let mut on_b = component_in(&dir_b, "asker");
    let mut client = on_b.client::<Add>("/add").unwrap();
    eventually("the server of the other machine to be seen", || client.server_ready().then_some(()));
    for n in 0..20 {
        // The gateways need a moment to know each other: the first answers may take a retry.
        let sum = eventually("an answer from the other machine", || call_wait_short(&mut client, n, 1000));
        assert_eq!(sum, AddResponse { sum: n + 1000 });
    }
    // A reply is counted just after it is handed over: the counts may come a moment later.
    let (stats_a, stats_b) = eventually("every call and reply counted on both machines", || {
        let (sa, sb) = (a.stats(), gateway_b.stats());
        (sa.calls_in >= 20 && sa.replies_out >= 20 && sb.calls_out >= 20 && sb.replies_in >= 20).then_some((sa, sb))
    });
    assert_eq!((stats_a.errors, stats_b.errors), (0, 0));

    // The server stops: the client of the other machine sees it.
    assert!(serving.stop() >= 20);
    drop(on_a);
    eventually("the server to be gone on the other machine", || (!client.server_ready()).then_some(()));
    drop((client, on_b, gateway_b));
    let _ = std::fs::remove_dir_all(&dir_b);
}

fn call_wait_short(client: &mut Client<Add>, a: i64, b: i64) -> Option<AddResponse> {
    client.call_wait(&AddRequest { a, b }, Duration::from_secs(1)).unwrap()
}

#[test]
fn stopping_the_gateway_takes_its_bridges_with_it() {
    let mut f = Fixture::new();
    let (mut serving_component, mut asking_component) = (f.component("adder"), f.component("asker"));
    let serving = Serving::start(serving_component.serve::<Add>("/add").unwrap());
    let mut client = asking_component.client_with::<Add>("/far", Options::default()).unwrap();
    let (_token, _queryable, _asked) = f.external_server("/far", ADD);
    wait_offered(&f);
    eventually("the server outside to be seen", || client.server_ready().then_some(()));
    let waiting = f.ask_sum(1, 1, 1, 1);
    assert_eq!(sum_of(&waiting), Some((2, 1, gid(1))));

    f.gateway = None;
    // No slot of the gateway is left, the client sees nobody, and the local service still works.
    assert!(crom_shm::writers(&f.dir, "/add/_crom_request").unwrap().is_empty());
    assert_eq!(service_slots(&f.dir, "/far").0, 0);
    assert!(!client.server_ready());
    let mut local = asking_component.client::<Add>("/add").unwrap();
    assert_eq!(call_wait(&mut local, 5, 6), Some(AddResponse { sum: 11 }));
    serving.stop();
}

// Answers whatever comes, until told to stop: a server outside that is always there.
fn always_answering(asked: Receiver<Asked>, stop: Arc<AtomicBool>) -> std::thread::JoinHandle<usize> {
    std::thread::spawn(move || {
        let mut answered = 0;
        while !stop.load(Ordering::SeqCst) {
            if let Ok(got) = asked.recv_timeout(Duration::from_millis(20)) {
                answer_sum(&got);
                answered += 1;
            }
        }
        answered
    })
}

#[test]
fn a_service_asked_outside_stays_a_moment_after_its_last_client() {
    let f = Fixture::new();
    let (token, queryable, asked) = f.external_server("/add", ADD);
    let stop = Arc::new(AtomicBool::new(false));
    let server = always_answering(asked, stop.clone());
    // One client after another, each gone before the next comes, a hundred times: the
    // server outside never left, and nobody is left without an answer (D-100).
    for n in 0..100 {
        let mut component = f.component(&format!("asker{n}"));
        let mut client = component.client::<Add>("/add").unwrap();
        eventually("the server to be seen", || client.server_ready().then_some(()));
        assert_eq!(call_wait(&mut client, n, 1), Some(AddResponse { sum: n + 1 }), "client {n}");
    }
    // The last one gone, its reply topic goes with it, and the bridge is still there for a
    // moment: a client that comes now finds the service at once.
    std::thread::sleep(Duration::from_millis(500));
    assert_eq!(service_slots(&f.dir, "/add").0, 0, "the reply topic of a client gone");
    {
        let mut component = f.component("late");
        let mut client = component.client::<Add>("/add").unwrap();
        let started = Instant::now();
        eventually("the server to be seen", || client.server_ready().then_some(()));
        assert!(started.elapsed() < Duration::from_secs(1), "it stays a moment: {:?}", started.elapsed());
        assert_eq!(call_wait(&mut client, 7, 1), Some(AddResponse { sum: 8 }), "while it stays");
    }
    // Then it goes.
    f.wait_stats("the bridge to go", |s| s.services_called == 0);
    assert_eq!(service_slots(&f.dir, "/add"), (0, 0));
    stop.store(true, Ordering::SeqCst);
    assert_eq!(server.join().unwrap(), 101);
    drop((token, queryable));
}

#[test]
fn what_a_client_asked_as_the_bridge_went_is_answered_and_what_nobody_served_is_not() {
    let f = Fixture::new();
    let (token, queryable, asked) = f.external_server("/add", ADD);
    {
        let mut component = f.component("first");
        let mut client = component.client::<Add>("/add").unwrap();
        eventually("the server to be seen", || client.server_ready().then_some(()));
        let number = client.call(&AddRequest { a: 1, b: 1 }).unwrap();
        answer_sum(&asked.recv_timeout(TIMEOUT).expect("the request outside"));
        eventually("the answer", || client.take().unwrap())
            .eq(&(number, AddResponse { sum: 2 }))
            .then_some(())
            .unwrap();
    }
    // Its last client gone, the bridge goes after a while.
    f.wait_stats("the bridge to go", |s| s.services_called == 0);
    // A client that asks right then (it saw the service a moment ago): the bridge made
    // again reads what it asked.
    let mut component = f.component("second");
    let mut client = component.client::<Add>("/add").unwrap();
    let number = client.call(&AddRequest { a: 20, b: 22 }).unwrap();
    let got = asked.recv_timeout(TIMEOUT).expect("the request outside");
    assert_eq!(got.numbers, [20, 22]);
    answer_sum(&got);
    eventually("the answer", || client.take().unwrap()).eq(&(number, AddResponse { sum: 42 })).then_some(()).unwrap();
    drop((token, queryable));
}
