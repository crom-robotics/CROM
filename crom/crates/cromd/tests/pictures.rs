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

use crom::remote;
use crom::{Component, Domain, Message, MessageError};
use crom_idl::MemorySource;
use crom_zenoh::session::Config;
use cromd::{Gateway, GatewayConfig};
use std::net::TcpListener;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

const DOMAIN: u32 = 12;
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
    gateway: Option<Gateway>,
}

impl Drop for Machine {
    fn drop(&mut self) {
        // The daemon stops first, then its domain goes.
        self.gateway.take();
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn dir(name: &str) -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let d = PathBuf::from(format!(
        "/dev/shm/cromd-pictures-{}-{name}-{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    let _ = std::fs::remove_dir_all(&d);
    d
}

// Machine A listens; B joins it.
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
    let a = Machine { domain: Domain::with_dir(DOMAIN, &dir_a).unwrap(), dir: dir_a, gateway: Some(gateway_a) };
    let b = Machine { domain: Domain::with_dir(DOMAIN, &dir_b).unwrap(), dir: dir_b, gateway: Some(gateway_b) };
    (a, b, endpoint)
}

#[test]
fn a_machine_sees_what_another_has_with_its_figures() {
    let (a, b, _) = machines_and_endpoint();
    // On robot-b: a talker and a listener.
    let mut talker = Component::builder("talker").domain(b.domain.clone()).interfaces(interfaces()).build().unwrap();
    let mut listener =
        Component::builder("listener").domain(b.domain.clone()).interfaces(interfaces()).build().unwrap();
    let mut out = talker.connect_out::<Text>("/chatter").unwrap();
    let mut input = listener.connect_in::<Text>("/chatter").unwrap();
    out.set(&Text("hi".into())).unwrap();
    assert!(input.get().unwrap().is_some());
    // From robot-a, its daemon asks robot-b's, only now.
    let deadline = Instant::now() + WAIT;
    let mut seen = Vec::new();
    while Instant::now() < deadline {
        seen = remote::pictures(&a.domain).pictures;
        if seen.iter().any(|p| p.host == "robot-b" && p.slots.iter().any(|s| s.topic == "/chatter")) {
            break;
        }
        std::thread::sleep(Duration::from_millis(100));
    }
    let b_picture = seen.iter().find(|p| p.host == "robot-b").expect("robot-b told what it has");
    let chatter = b_picture.slots.iter().find(|s| s.topic == "/chatter").expect("its topic");
    assert_eq!(chatter.info.seq, 1);
    assert!(b_picture.is_alive(std::process::id()), "its processes are said alive there");
    assert!(b_picture.records.iter().any(|r| r.topic == "/chatter"));
    // Only the others: robot-a does not tell itself.
    assert!(seen.iter().all(|p| p.host != "robot-a"), "{:?}", seen.iter().map(|p| &p.host).collect::<Vec<_>>());
    // Without a daemon nothing comes, and nothing waits.
    let lonely = Domain::with_dir(DOMAIN, dir("lonely")).unwrap();
    let started = Instant::now();
    let told = remote::pictures(&lonely);
    assert!(told.pictures.is_empty() && told.silent.is_empty());
    assert!(started.elapsed() < Duration::from_secs(1));
}

// What robot-a's daemon tells of the others, once `ok` says it is what was waited for.
fn told_until(a: &Machine, ok: impl Fn(&remote::Machines) -> bool) -> remote::Machines {
    let deadline = Instant::now() + WAIT;
    loop {
        let told = remote::pictures(&a.domain);
        if ok(&told) || Instant::now() >= deadline {
            return told;
        }
        std::thread::sleep(Duration::from_millis(100));
    }
}

#[test]
fn a_machine_that_leaves_is_told_silent_and_not_when_it_comes_back() {
    let (a, b, endpoint) = machines_and_endpoint();
    let told = told_until(&a, |t| t.pictures.iter().any(|p| p.host == "robot-b"));
    assert!(told.pictures.iter().any(|p| p.host == "robot-b"), "robot-b answers first");
    assert!(told.silent.is_empty(), "{:?}", told.silent);
    // Its daemon goes: robot-b does not vanish, it is silent, with how long ago it left.
    drop(b);
    let told = told_until(&a, |t| !t.silent.is_empty());
    assert!(told.pictures.iter().all(|p| p.host != "robot-b"));
    assert_eq!(told.silent.len(), 1, "{:?}", told.silent);
    let silent = &told.silent[0];
    assert_eq!(silent.host, "robot-b");
    let ago = silent.gone_for.expect("it left, it did not just fail to answer");
    assert!(ago < WAIT + Duration::from_secs(1), "{ago:?}");
    assert!(silent.why().starts_with("its daemon left the network"), "{}", silent.why());
    // It comes back, with another daemon: answering again, not silent.
    let dir_b = dir("b2");
    let mut config = GatewayConfig::new(Domain::with_dir(DOMAIN, &dir_b).unwrap(), Config::connecting_peer(&endpoint));
    config.scan_period = Duration::from_millis(10);
    config.host = Some("robot-b".into());
    let gateway = Gateway::start(config).expect("gateway b again");
    let _b = Machine { domain: Domain::with_dir(DOMAIN, &dir_b).unwrap(), dir: dir_b, gateway: Some(gateway) };
    let told = told_until(&a, |t| t.silent.is_empty() && t.pictures.iter().any(|p| p.host == "robot-b"));
    assert!(told.silent.is_empty(), "{:?}", told.silent);
    assert!(told.pictures.iter().any(|p| p.host == "robot-b"));
}

#[test]
fn the_trace_of_another_machine_is_read_there_and_brought_here() {
    let (a, b, _) = machines_and_endpoint();
    // On robot-b, a component that runs cycles for a while, and leaves a trace of each.
    let b_domain = b.domain.clone();
    let runner = std::thread::spawn(move || {
        let mut ticker = Component::builder("ticker").domain(b_domain).interfaces(interfaces()).build().unwrap();
        let schedule = crom::Schedule::every(Duration::from_millis(10)).max_cycles(150);
        ticker.run(schedule, (), |_, ()| Ok(())).unwrap();
    });
    std::thread::sleep(Duration::from_millis(300));
    // Until robot-a's daemon knows robot-b's.
    let deadline = Instant::now() + WAIT;
    let traced = loop {
        match remote::trace(&a.domain, "robot-b", Duration::from_millis(400)) {
            Ok((recs, _)) if recs.iter().any(|r| r.row == "/ticker") => break recs,
            other if Instant::now() > deadline => panic!("no trace of robot-b: {other:?}"),
            _ => std::thread::sleep(Duration::from_millis(100)),
        }
    };
    let steps: Vec<_> = traced.iter().filter(|r| r.row == "/ticker").collect();
    assert!(steps.len() >= 10, "{} steps", steps.len());
    assert!(steps.iter().all(|r| r.end >= r.start && r.scheduled.is_some()));
    // A machine that is not there is said, with those that are.
    let e = remote::trace(&a.domain, "robot-z", Duration::from_millis(10)).unwrap_err();
    assert!(e.contains("no machine called robot-z") && e.contains("robot-b"), "{e}");
    // This machine itself, by its name, as the others call it.
    assert!(remote::trace(&a.domain, "robot-a", Duration::from_millis(10)).is_ok());
    // No answer file is left behind.
    runner.join().unwrap();
    let left: Vec<_> = std::fs::read_dir(&a.dir)
        .unwrap()
        .filter_map(|e| e.ok())
        .filter(|e| e.file_name().to_string_lossy().starts_with(".cromd.trace"))
        .collect();
    assert!(left.is_empty(), "{left:?}");
}

// Verifies SR-47.
#[test]
fn the_record_of_who_did_what_of_another_machine_is_read_there_and_brought_here() {
    let (a, b, _) = machines_and_endpoint();
    crom::audit::note_for(&b.domain, "mode", "robot-b", "safe", "made", "crom (pid 7) on laptop", Some("crom-web:ana"));
    let deadline = Instant::now() + WAIT;
    let brought = loop {
        match remote::audit(&a.domain, "robot-b") {
            Ok(entries) if entries.iter().any(|e| e.op == "mode") => break entries,
            other if Instant::now() > deadline => panic!("no record of robot-b: {other:?}"),
            _ => std::thread::sleep(Duration::from_millis(100)),
        }
    };
    let e = brought.iter().find(|e| e.op == "mode").unwrap();
    assert_eq!((e.target.as_str(), e.detail.as_str(), e.by.as_str()), ("robot-b", "safe", "crom (pid 7) on laptop"));
    assert_eq!(e.actor.as_deref(), Some("crom-web:ana"));
    // Not robot-a's: what was done there stays there.
    assert!(remote::audit(&a.domain, "robot-a").unwrap().iter().all(|e| e.op != "mode"));
    let missing = remote::audit(&a.domain, "robot-z").unwrap_err();
    assert!(missing.contains("no machine called robot-z"), "{missing}");
    // No answer file is left behind.
    let left: Vec<_> = std::fs::read_dir(&a.dir)
        .unwrap()
        .filter_map(|e| e.ok())
        .filter(|e| e.file_name().to_string_lossy().starts_with(".cromd.audit"))
        .collect();
    assert!(left.is_empty(), "{left:?}");
}

#[test]
fn entries_cross_between_machines_as_text_whatever_they_hold() {
    let e = crom::audit::Entry {
        wall_ns: 1,
        domain_ns: -2,
        pid: 3,
        op: "parameter".into(),
        target: "/a".into(),
        detail: "x:=a\tb\nc\\d".into(),
        result: "refused: why".into(),
        by: "me".into(),
        actor: None,
    };
    let with_actor = crom::audit::Entry { actor: Some("crom-web:alice".into()), ..e.clone() };
    let text = crom::audit::to_text(&[e.clone(), with_actor.clone()]);
    assert_eq!(crom::audit::from_text(&text), vec![e, with_actor]);
    assert!(crom::audit::from_text("not\tan entry\n").is_empty());
}
