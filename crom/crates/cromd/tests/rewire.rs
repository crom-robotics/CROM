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

//! Rewiring a component of another machine: a program of machine A asks its daemon, which
//! has the daemon of machine B do it there. Two machines as two shared memory directories,
//! each with its gateway, joined by Zenoh.

use crom::remote::{self, Remapped};
use crom::DomainTable as _;
use crom::{Component, Domain, Message, MessageError};
use crom_idl::MemorySource;
use crom_zenoh::session::Config;
use cromd::{Gateway, GatewayConfig};
use std::net::TcpListener;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

const DOMAIN: u32 = 11;
const WAIT: Duration = Duration::from_secs(5);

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
            Some(text) => Ok(Text(String::from_utf8_lossy(text).into_owned())),
            None => Err(MessageError("truncated".into())),
        }
    }
}

fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    s.insert("test_msgs/msg/Text", "string data");
    s
}

struct Machine {
    dir: PathBuf,
    domain: Domain,
    _gateway: Gateway,
}

impl Drop for Machine {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn dir(name: &str) -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let d = PathBuf::from(format!(
        "/dev/shm/cromd-rewire-{}-{name}-{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    let _ = std::fs::remove_dir_all(&d);
    d
}

// Machine A listens; B joins it.
fn two_machines() -> (Machine, Machine) {
    let (a, b, _) = machines_and_endpoint();
    (a, b)
}

// Another machine that joins A at `endpoint`.
fn joining(endpoint: &str, host: &str) -> Machine {
    let d = dir(host);
    let mut config = GatewayConfig::new(Domain::with_dir(DOMAIN, &d).unwrap(), Config::connecting_peer(endpoint));
    config.scan_period = Duration::from_millis(10);
    config.host = Some(host.into());
    let gateway = Gateway::start(config).expect("gateway");
    Machine { domain: Domain::with_dir(DOMAIN, &d).unwrap(), dir: d, _gateway: gateway }
}

fn machines_and_endpoint() -> (Machine, Machine, String) {
    let (dir_a, endpoint, gateway_a) = (0..10)
        .find_map(|_| {
            let d = dir("a");
            let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
            let endpoint = format!("tcp/127.0.0.1:{port}");
            let mut config =
                GatewayConfig::new(Domain::with_dir(DOMAIN, &d).unwrap(), Config::listening_peer(&endpoint));
            config.scan_period = Duration::from_millis(10);
            config.host = Some("robot-a".into());
            Gateway::start(config).ok().map(|g| (d, endpoint, g))
        })
        .expect("gateway a");
    let dir_b = dir("b");
    let mut config = GatewayConfig::new(Domain::with_dir(DOMAIN, &dir_b).unwrap(), Config::connecting_peer(&endpoint));
    config.scan_period = Duration::from_millis(10);
    config.host = Some("robot-b".into());
    let gateway_b = Gateway::start(config).expect("gateway b");
    let a = Machine { domain: Domain::with_dir(DOMAIN, &dir_a).unwrap(), dir: dir_a, _gateway: gateway_a };
    let b = Machine { domain: Domain::with_dir(DOMAIN, &dir_b).unwrap(), dir: dir_b, _gateway: gateway_b };
    (a, b, endpoint)
}

// A component that reads its input all the time, in another thread.
struct Listener {
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Listener {
    fn on(m: &Machine, namespace: &str, name: &str, topic: &str) -> Listener {
        let mut c = Component::builder(name)
            .namespace(namespace)
            .domain(m.domain.clone())
            .interfaces(interfaces())
            .autostart(false)
            .build()
            .unwrap();
        let mut input = c.connect_in::<Text>(topic).unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let s = stop.clone();
        let thread = std::thread::spawn(move || {
            let _keep = c;
            while !s.load(Ordering::SeqCst) {
                let _ = input.get();
                std::thread::sleep(Duration::from_millis(1));
            }
        });
        Listener { stop, thread: Some(thread) }
    }
}

impl Drop for Listener {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

fn eventually<R>(what: &str, mut f: impl FnMut() -> Option<R>) -> R {
    let start = Instant::now();
    loop {
        if let Some(r) = f() {
            return r;
        }
        assert!(start.elapsed() < Duration::from_secs(15), "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(20));
    }
}

fn current(m: &Machine, machine: &str, node: &str) -> Option<String> {
    remote::ports(&m.domain)
        .into_iter()
        .find(|c| c.machine == machine && c.node == node)
        .and_then(|c| c.ports.first().map(|p| p.current.clone()))
}

#[test]
fn a_component_of_another_machine_is_rewired_through_the_daemons() {
    let (a, b) = two_machines();
    let _driver = Listener::on(&b, "/base", "driver", "/cmd");
    let _here = Listener::on(&a, "/", "planner", "/plan");
    // A sees both machines, each component with its machine.
    let seen = eventually("A to see B's component", || {
        let all = remote::ports(&a.domain);
        (all.len() == 2).then_some(all)
    });
    let names: Vec<(String, String)> = seen.iter().map(|c| (c.machine.clone(), c.node.clone())).collect();
    assert_eq!(
        names,
        [("robot-a".to_string(), "/planner".to_string()), ("robot-b".to_string(), "/base/driver".to_string())]
    );

    // Checked from A, on B, without doing it (D-149); then not noted in B's audit.
    let would = remote::check(&a.domain, "robot-b:/base/driver", &[("/cmd", "/cmd2")], None, WAIT).unwrap();
    assert_eq!((would[0].port.as_str(), would[0].before.as_str(), would[0].now.as_str()), ("/cmd", "/cmd", "/cmd2"));
    assert_eq!(current(&b, "robot-b", "/base/driver").as_deref(), Some("/cmd"), "a check changes nothing");
    let e = remote::check(&a.domain, "/base/driver", &[("/nothing", "/x")], None, WAIT).unwrap_err().to_string();
    assert!(e.contains("on robot-b: it would not be done: /nothing:=/x: /base/driver has no port"), "{e}");
    let e = remote::check(&a.domain, "robot-z:/base/driver", &[("/cmd", "/b")], None, WAIT).unwrap_err().to_string();
    assert!(e.contains("no machine called robot-z"), "{e}");

    // Asked from A, done on B: all or nothing, as at home.
    let done = remote::remap(&a.domain, "/base/driver", &[("/cmd", "/cmd2")], None, WAIT).unwrap();
    assert_eq!(
        done,
        [Remapped {
            kind: crom::remote::PortKind::Input,
            port: "/cmd".into(),
            before: "/cmd".into(),
            now: "/cmd2".into()
        }]
    );
    assert_eq!(current(&b, "robot-b", "/base/driver").as_deref(), Some("/cmd2"));
    // Named with its machine, the same.
    let done = remote::remap(&a.domain, "robot-b:/base/driver", &[("/cmd", "/cmd3")], None, WAIT).unwrap();
    assert_eq!(done[0].now, "/cmd3");
    // What cannot be done there is said, with where.
    let e = remote::remap(&a.domain, "/base/driver", &[("/nothing", "/x")], None, WAIT).unwrap_err().to_string();
    assert!(e.contains("on robot-b: nothing changed: /nothing:=/x: /base/driver has no port /nothing"), "{e}");
    let done = remote::reset(&a.domain, "robot-b:/base/driver", WAIT).unwrap();
    assert_eq!(done[0].now, "/cmd");
    // A's own component is done at home, named or not.
    assert_eq!(remote::remap(&a.domain, "/planner", &[("/plan", "/p2")], None, WAIT).unwrap()[0].now, "/p2");
    assert_eq!(remote::remap(&a.domain, "robot-a:/planner", &[("/plan", "/p3")], None, WAIT).unwrap()[0].now, "/p3");

    // Nowhere, a machine that is not there, and a component that is not on it.
    let e = remote::remap(&a.domain, "/ghost", &[("/a", "/b")], None, WAIT).unwrap_err().to_string();
    assert_eq!(e, "remapping: no component called /ghost runs on any machine of the domain");
    let e = remote::remap(&a.domain, "robot-z:/base/driver", &[("/a", "/b")], None, WAIT).unwrap_err().to_string();
    assert_eq!(e, "remapping: no machine called robot-z in the domain (there are: robot-a, robot-b)");
    let e = remote::remap(&a.domain, "robot-a:/base/driver", &[("/a", "/b")], None, WAIT).unwrap_err().to_string();
    assert_eq!(e, "remapping: no component called /base/driver runs on robot-a");
    let e = remote::remap(&a.domain, "bad name:/x", &[], None, WAIT).unwrap_err().to_string();
    assert!(e.contains("'bad name' is not the name of a machine"), "{e}");

    // The same name on two other machines than this one... here: B's and A's; asked from B
    // with no machine, B's own is done at home.
    let _twin = Listener::on(&a, "/base", "driver", "/cmd");
    eventually("B to see A's twin", || (remote::ports(&b.domain).len() == 3).then_some(()));
    assert_eq!(remote::remap(&b.domain, "/base/driver", &[("/cmd", "/mine")], None, WAIT).unwrap()[0].now, "/mine");
    assert_eq!(current(&b, "robot-b", "/base/driver").as_deref(), Some("/mine"));
}

#[test]
fn a_component_on_several_other_machines_must_be_named_with_its_machine() {
    let (a, b, endpoint) = machines_and_endpoint();
    let c = joining(&endpoint, "robot-c");
    let _on_b = Listener::on(&b, "/", "camera", "/raw");
    let _on_c = Listener::on(&c, "/", "camera", "/raw");
    eventually("A to see both cameras", || (remote::ports(&a.domain).len() == 2).then_some(()));
    let e = remote::remap(&a.domain, "/camera", &[("/raw", "/x")], None, WAIT).unwrap_err().to_string();
    assert_eq!(e, "remapping: /camera runs on several machines (robot-b, robot-c): say which, as robot-b:/camera");
    assert_eq!(current(&a, "robot-b", "/camera").as_deref(), Some("/raw"));
    // Named: that one, and only that one.
    assert_eq!(remote::remap(&a.domain, "robot-c:/camera", &[("/raw", "/y")], None, WAIT).unwrap()[0].now, "/y");
    assert_eq!(current(&a, "robot-c", "/camera").as_deref(), Some("/y"));
    assert_eq!(current(&a, "robot-b", "/camera").as_deref(), Some("/raw"));
    // A machine that goes: it is no longer asked, nor waited for.
    drop(_on_c);
    drop(c);
    eventually("A to forget C", || (remote::ports(&a.domain).len() == 1).then_some(()));
    let started = Instant::now();
    assert_eq!(remote::remap(&a.domain, "/camera", &[("/raw", "/z")], None, WAIT).unwrap()[0].now, "/z");
    assert!(started.elapsed() < Duration::from_secs(3), "{:?}", started.elapsed());
}

#[test]
fn without_a_daemon_only_this_machine_is_seen_and_it_is_said() {
    let d = dir("alone");
    let domain = Domain::with_dir(DOMAIN, &d).unwrap();
    let c =
        Component::builder("alone").domain(domain.clone()).interfaces(interfaces()).autostart(false).build().unwrap();
    let all = remote::ports(&domain);
    assert_eq!(all.len(), 1);
    assert_eq!(all[0].machine, remote::machine_label(None));
    let e = remote::remap(&domain, "/ghost", &[("/a", "/b")], None, WAIT).unwrap_err().to_string();
    assert_eq!(e, "remapping: no component called /ghost runs here, and no cromd here looks on other machines");
    let e = remote::remap(&domain, "robot-z:/alone", &[("/a", "/b")], None, WAIT).unwrap_err().to_string();
    assert_eq!(e, "remapping: no cromd here to reach robot-z: start one (a component starts it)");
    drop(c);
    let _ = std::fs::remove_dir_all(&d);
}

#[test]
fn the_modes_of_another_machine_are_seen_and_changed_through_the_daemons() {
    use crom::modes::{Phase, Table};
    let (a, b) = two_machines();
    let table = Table::decode("mode\ton\nmode\toff\n").unwrap();
    table.write(&b.domain).unwrap();
    crom_shm::Epoch::open(b.domain.shm_dir()).unwrap().ring_daemon();
    // Seen from A: B's modes, the one it is in, and nothing of A (it has none).
    let look = eventually("A to see B's modes", || {
        remote::modes(&a.domain, None, false)
            .ok()
            .and_then(|l| l.into_iter().next())
            .filter(|l| l.status.as_ref().is_some_and(|s| s.phase == Phase::Reached))
    });
    assert_eq!((look.host.as_str(), &look.table), ("robot-b", &table));
    assert_eq!(look.status.unwrap().asked, "on");
    assert!(look.log.is_empty(), "not asked for");

    // Changed from A, without naming B: the only machine with modes.
    let (host, number) = remote::mode_set(&a.domain, None, "off", "test on robot-a").unwrap();
    assert_eq!(host, "robot-b");
    let status = eventually("B to reach off", || {
        remote::modes(&a.domain, Some("robot-b"), false)
            .ok()
            .and_then(|l| l.into_iter().next())
            .and_then(|l| l.status)
            .filter(|s| s.number >= number && s.phase == Phase::Reached)
    });
    assert_eq!((status.asked.as_str(), status.cause.as_str()), ("off", "test on robot-a"));
    // Its history, from A.
    let log = remote::modes(&a.domain, Some("robot-b"), true).unwrap().remove(0).log;
    let changes: Vec<(Option<String>, String)> = log.into_iter().map(|e| (e.from, e.to)).collect();
    assert_eq!(changes, [(None, "on".to_string()), (Some("on".to_string()), "off".to_string())]);

    // What cannot be: a mode B does not have, a machine that is not there.
    let e = remote::mode_set(&a.domain, None, "flying", "test").unwrap_err();
    assert_eq!(e, "no mode 'flying' on robot-b (there are: on, off)");
    let e = remote::modes(&a.domain, Some("ghost"), false).unwrap_err();
    assert!(e.starts_with("no machine called ghost in the domain (there are: robot-a, robot-b)"), "{e}");
    // With modes on both, which one must be said; named, each its own.
    table.write(&a.domain).unwrap();
    crom_shm::Epoch::open(a.domain.shm_dir()).unwrap().ring_daemon();
    eventually("A to keep its own modes", || {
        crom::modes::ModeStatus::read(&a.domain).filter(|s| s.phase == Phase::Reached)
    });
    let e = remote::mode_set(&b.domain, None, "off", "test").unwrap_err();
    assert_eq!(e, "several machines have modes (robot-a, robot-b): say which with --machine");
    let (host, _) = remote::mode_set(&b.domain, Some("robot-a"), "off", "test on robot-b").unwrap();
    assert_eq!(host, "robot-a");
    eventually("A to reach off", || {
        crom::modes::ModeStatus::read(&a.domain).filter(|s| s.asked == "off" && s.phase == Phase::Reached)
    });
}
