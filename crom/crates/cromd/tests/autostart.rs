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

//! One daemon per domain, started on demand by the first component and gone when the
//! domain is empty. The real `cromd` binary and real component processes.

use crom::{Component, Message, MessageError};
use crom_core::domain::Domain;
use crom_idl::MemorySource;
use crom_shm::FileLock;
use crom_zenoh::protocol::{Entity, EntityKind, LIVELINESS_PREFIX};
use crom_zenoh::session::{Config, SampleKind, Session, Subscriber};
use std::collections::BTreeMap;
use std::net::TcpListener;
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const CROMD: &str = env!("CARGO_BIN_EXE_cromd");
const TIMEOUT: Duration = Duration::from_secs(30);
const DOMAIN: u32 = 11;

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
    fn decode(_: &[u8]) -> Result<Self, MessageError> {
        Ok(Text(String::new()))
    }
}

fn eventually<R>(what: &str, mut f: impl FnMut() -> Option<R>) -> R {
    let deadline = Instant::now() + TIMEOUT;
    loop {
        if let Some(r) = f() {
            return r;
        }
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(20));
    }
}

type Graph = Arc<Mutex<BTreeMap<String, Entity>>>;

// A private domain: its own directory and its own "router" (a listening peer of the test).
struct World {
    dir: PathBuf,
    endpoint: String,
    children: Vec<Child>,
}

impl World {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/cromd-auto-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
        World { dir, endpoint: format!("tcp/127.0.0.1:{port}"), children: Vec::new() }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(DOMAIN, &self.dir).unwrap()
    }

    // The "router": what the daemons connect to, and from where the graph is watched.
    fn router(&self) -> (Session, Subscriber, Graph) {
        let session = eventually("the router port", || Session::open(&Config::listening_peer(&self.endpoint)).ok());
        let graph: Graph = Arc::new(Mutex::new(BTreeMap::new()));
        let g = graph.clone();
        let sub = session
            .declare_liveliness_subscriber(&format!("{LIVELINESS_PREFIX}/**"), true, move |s| {
                let mut map = g.lock().unwrap();
                match (s.kind, Entity::parse(s.key)) {
                    (SampleKind::Put, Ok(entity)) => {
                        map.insert(s.key.to_string(), entity);
                    }
                    _ => {
                        map.remove(s.key);
                    }
                }
            })
            .unwrap();
        (session, sub, graph)
    }

    fn environment(&self, command: &mut Command) {
        command
            .env("ROS_DOMAIN_ID", DOMAIN.to_string())
            .env("CROM_SHM_DIR", &self.dir)
            .env("CROM_ZENOH_ROUTER", &self.endpoint)
            .env("CROM_CROMD", CROMD)
            .env("CROM_IDLE_EXIT", "1")
            .env_remove("CROM_AUTOSTART");
    }

    // A component process named `name` that lives for `seconds`, with the domain taken
    // from its environment: the case in which the daemon is started on demand.
    fn component(&mut self, name: &str, seconds: f64, extra: &[(&str, &str)]) {
        let mut command = Command::new(std::env::current_exe().unwrap());
        command.args(["--exact", "component_entry", "--nocapture", "--test-threads=1"]);
        self.environment(&mut command);
        command.env("CROMD_AUTO_TEST_NAME", name).env("CROMD_AUTO_TEST_SECONDS", seconds.to_string());
        for (key, value) in extra {
            command.env(key, value);
        }
        self.children.push(command.stdout(Stdio::null()).stderr(Stdio::null()).spawn().unwrap());
    }

    // A tool process that looks outside the domain (D-191), as `crom graph` or Crom Manager
    // do: it holds a lease, and the daemon it starts stays while it lives. It looks until its
    // input is closed ([`World::release`]).
    fn observer(&mut self) {
        let mut command = Command::new(std::env::current_exe().unwrap());
        command.args(["--exact", "observer_entry", "--nocapture", "--test-threads=1"]);
        self.environment(&mut command);
        command.env("CROMD_AUTO_TEST_OBSERVE", "1");
        self.children.push(command.stdin(Stdio::piped()).stdout(Stdio::null()).stderr(Stdio::null()).spawn().unwrap());
    }

    // The tool process stops looking, and ends.
    fn release(&mut self, index: usize) {
        drop(self.children[index].stdin.take());
        assert!(self.children[index].wait().unwrap().success());
    }

    // What the daemon says of the network, while one holds the domain.
    fn network(&self) -> Option<crom::daemon_state::NetworkStatus> {
        crom::daemon_state::NetworkStatus::read(&self.domain())
    }

    // Waits until the autostarted daemon has left, at most `within`; whether it did.
    fn daemon_left_within(&self, within: Duration) -> bool {
        let deadline = Instant::now() + within;
        while self.daemon_running() && Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(50));
        }
        !self.daemon_running()
    }

    fn daemon_running(&self) -> bool {
        FileLock::is_held(&self.domain().daemon_lock()).unwrap()
    }

    fn log(&self) -> String {
        std::fs::read_to_string(self.domain().daemon_log()).unwrap_or_default()
    }
}

impl Drop for World {
    fn drop(&mut self) {
        for child in &mut self.children {
            let _ = child.kill();
            let _ = child.wait();
        }
        // An autostarted daemon leaves by itself once its components are gone.
        let deadline = Instant::now() + Duration::from_secs(20);
        while self.daemon_running() && Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(50));
        }
        let left = self.daemon_running();
        let _ = std::fs::remove_dir_all(&self.dir);
        if left && !std::thread::panicking() {
            panic!("a daemon was left running");
        }
    }
}

fn nodes(graph: &Graph) -> Vec<String> {
    let map = graph.lock().unwrap();
    let mut names: Vec<String> = map.values().filter(|e| e.kind == EntityKind::Node).map(Entity::node_fqn).collect();
    names.sort();
    names
}

// Entry point of the component processes. Does nothing in a normal run.
#[test]
fn component_entry() {
    let Ok(name) = std::env::var("CROMD_AUTO_TEST_NAME") else { return };
    let seconds: f64 = std::env::var("CROMD_AUTO_TEST_SECONDS").unwrap().parse().unwrap();
    let mut source = MemorySource::new();
    source.insert("test_msgs/msg/Text", "string data");
    let builder = Component::builder(&name).interfaces(source);
    let mut component = match std::env::var("CROMD_AUTO_TEST_MODE").as_deref() {
        Ok("explicit") => builder.domain(Domain::from_env().unwrap()),
        Ok("explicit_autostart") => builder.domain(Domain::from_env().unwrap()).autostart(true),
        // No domain given: it comes from the environment, like in a user's program.
        _ => builder,
    }
    .build()
    .unwrap();
    let mut out = component.connect_out::<Text>(&format!("/{name}_out")).unwrap();
    let end = Instant::now() + Duration::from_secs_f64(seconds);
    while Instant::now() < end {
        out.set(&Text("alive".into())).unwrap();
        std::thread::sleep(Duration::from_millis(20));
    }
}

// Entry point of the tool processes. Does nothing in a normal run.
#[test]
fn observer_entry() {
    if std::env::var("CROMD_AUTO_TEST_OBSERVE").is_err() {
        return;
    }
    let domain = Domain::from_env().unwrap();
    let _observing = crom::daemon::Observing::start(&domain);
    // Until the test closes its input.
    let mut nothing = String::new();
    let _ = std::io::stdin().read_line(&mut nothing);
}

#[test]
fn a_tool_that_looks_outside_keeps_the_daemon_while_it_looks() {
    // D-191: a daemon that would leave after 1 s without components stays while a tool
    // looks, as long as it looks, and leaves after it.
    let mut world = World::new();
    let (_router, _sub, _graph) = world.router();
    world.observer();
    eventually("the daemon the tool started", || world.daemon_running().then_some(()));
    // Longer than it would wait without the tool: a bound that only says it stayed.
    assert!(!world.daemon_left_within(Duration::from_secs(3)), "it left while a tool looked: {}", world.log());
    world.release(0);
    assert!(world.daemon_left_within(Duration::from_secs(15)), "it stayed after the tool: {}", world.log());
    assert!(world.log().contains("leaving"), "{}", world.log());
}

#[test]
fn a_tool_that_is_killed_keeps_nothing() {
    let mut world = World::new();
    let (_router, _sub, _graph) = world.router();
    world.observer();
    eventually("the daemon the tool started", || world.daemon_running().then_some(()));
    // Killed: its lease stays on disk, and its process is gone.
    world.children[0].kill().unwrap();
    world.children[0].wait().unwrap();
    assert!(world.daemon_left_within(Duration::from_secs(10)), "a dead tool kept it: {}", world.log());
}

#[test]
fn the_daemon_of_another_machine_of_the_domain_keeps_it() {
    let mut world = World::new();
    // The other machine: its daemon listens where this one reaches the domain.
    let other_dir = world.dir.with_extension("other");
    let _ = std::fs::remove_dir_all(&other_dir);
    let other = eventually("the other daemon", || {
        let mut config = cromd::GatewayConfig::new(
            Domain::with_dir(DOMAIN, &other_dir).unwrap(),
            Config::listening_peer(&world.endpoint),
        );
        config.host = Some("other-machine".into());
        cromd::Gateway::start(config).ok()
    });
    world.observer();
    // The tool lets go once the daemon says it hears the other machine: then only that keeps it.
    eventually("the other machine heard", || {
        world.network().is_some_and(|n| n.machines == ["other-machine"]).then_some(())
    });
    world.release(0);
    assert!(!world.daemon_left_within(Duration::from_secs(3)), "it left with another daemon there: {}", world.log());
    drop(other);
    let _ = std::fs::remove_dir_all(&other_dir);
    assert!(world.daemon_left_within(Duration::from_secs(15)), "it stayed after the other left: {}", world.log());
}

#[test]
fn the_first_component_starts_the_daemon_and_it_leaves_when_the_domain_is_empty() {
    let mut world = World::new();
    let (_router, _sub, graph) = world.router();
    assert!(!world.daemon_running());
    world.component("first", 3.0, &[]);
    // The component is on the ROS graph: a daemon is serving the domain.
    eventually("the component on the graph", || nodes(&graph).contains(&"/first".to_string()).then_some(()));
    assert!(world.daemon_running());
    assert!(world.log().contains("cromd: domain 11"), "{}", world.log());

    // A second component finds it running: still one daemon, both components served.
    world.component("second", 2.0, &[]);
    eventually("both components on the graph", || (nodes(&graph) == ["/first", "/second"]).then_some(()));
    let sessions: std::collections::BTreeSet<String> = graph.lock().unwrap().values().map(|e| e.zid.clone()).collect();
    assert_eq!(sessions.len(), 1, "one daemon announces both");

    // The components end; after the grace period the daemon leaves by itself.
    eventually("the graph to empty", || nodes(&graph).is_empty().then_some(()));
    eventually("the daemon to leave", || (!world.daemon_running()).then_some(()));
    assert!(world.log().contains("leaving"), "{}", world.log());
    assert!(!crom_core::graph::GraphSnapshot::path(&world.dir).exists(), "it took its snapshot with it");
}

#[test]
fn components_that_start_at_once_get_a_single_daemon() {
    let mut world = World::new();
    let (_router, _sub, graph) = world.router();
    for i in 0..6 {
        world.component(&format!("c{i}"), 3.0, &[]);
    }
    eventually("the six components on the graph", || (nodes(&graph).len() == 6).then_some(()));
    let sessions: std::collections::BTreeSet<String> = graph.lock().unwrap().values().map(|e| e.zid.clone()).collect();
    assert_eq!(sessions.len(), 1, "several daemons are announcing: {sessions:?}");
    // Nothing is announced twice.
    let names = nodes(&graph);
    let mut unique = names.clone();
    unique.dedup();
    assert_eq!(names, unique);
}

#[test]
fn autostart_can_be_turned_off() {
    let mut world = World::new();
    let (_router, _sub, graph) = world.router();
    world.component("quiet", 1.5, &[("CROM_AUTOSTART", "0")]);
    std::thread::sleep(Duration::from_millis(1200));
    assert!(!world.daemon_running());
    assert!(nodes(&graph).is_empty());
    assert!(!world.domain().daemon_log().exists());
    // A daemon that cannot be found is not an error for the component either.
    world.component("lost", 1.0, &[("CROM_CROMD", "/no/such/cromd")]);
    std::thread::sleep(Duration::from_millis(800));
    assert!(!world.daemon_running());
}

#[test]
fn a_component_with_an_explicit_domain_does_not_start_a_daemon() {
    let mut world = World::new();
    // The domain is given in the code, as tests and tools do: no daemon is launched.
    world.component("explicit", 1.0, &[("CROMD_AUTO_TEST_MODE", "explicit")]);
    std::thread::sleep(Duration::from_millis(800));
    assert!(!world.daemon_running(), "tests and tools must not launch daemons");
    // Asked for explicitly, it is.
    world.component("asked", 1.0, &[("CROMD_AUTO_TEST_MODE", "explicit_autostart")]);
    eventually("the daemon asked for", || world.daemon_running().then_some(()));
    // No router is reachable here: with no components left, it gives up after its grace period.
    eventually("the daemon to give up", || (!world.daemon_running()).then_some(()));
    assert!(world.log().contains("leaving"), "{}", world.log());
}

#[test]
fn the_daemon_waits_for_a_router_that_comes_later() {
    let mut world = World::new();
    // It lives as long as the test may wait (the router may be reached seconds after it
    // appears, Zenoh tries again ever more slowly); the world ends it.
    world.component("early", TIMEOUT.as_secs_f64(), &[]);
    eventually("the daemon", || world.daemon_running().then_some(()));
    std::thread::sleep(Duration::from_millis(1500));
    // The router appears now: the component reaches the graph without anybody restarting anything.
    let (_router, _sub, graph) = world.router();
    eventually("the component on the graph", || nodes(&graph).contains(&"/early".to_string()).then_some(()));
}

#[test]
fn a_second_daemon_is_refused_and_a_killed_one_is_replaced() {
    let mut world = World::new();
    let (_router, _sub, graph) = world.router();
    // Started by hand: it does not leave by itself.
    let mut manual = Command::new(CROMD);
    world.environment(&mut manual);
    let mut manual = manual.stdout(Stdio::null()).stderr(Stdio::null()).spawn().unwrap();
    eventually("the manual daemon", || world.daemon_running().then_some(()));

    // A second one, by hand, says why it will not run and fails.
    let mut second = Command::new(CROMD);
    world.environment(&mut second);
    let output = second.output().unwrap();
    assert!(!output.status.success());
    let said = String::from_utf8_lossy(&output.stderr);
    assert!(
        said.contains(&format!("another cromd (pid {}), started on purpose, serves this domain", manual.id())),
        "{said}"
    );
    // Started on demand, it just leaves: there is nothing to report.
    let mut third = Command::new(CROMD);
    world.environment(&mut third);
    assert!(third.arg("--autostarted").output().unwrap().status.success());
    // Unknown arguments are refused.
    let mut bad = Command::new(CROMD);
    world.environment(&mut bad);
    assert_eq!(bad.arg("--bogus").output().unwrap().status.code(), Some(2));

    // With no components for well over the grace period, the manual one is still there.
    std::thread::sleep(Duration::from_millis(2500));
    assert!(world.daemon_running() && manual.try_wait().unwrap().is_none());

    // It is killed. The next component starts a new one and is served.
    manual.kill().unwrap();
    manual.wait().unwrap();
    assert!(!world.daemon_running(), "the lock went with the process");
    world.component("after", 3.0, &[]);
    eventually("the component served by a new daemon", || nodes(&graph).contains(&"/after".to_string()).then_some(()));
    assert!(world.daemon_running());
}
