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

//! What another machine costs (D-154): its daemon reads it there, only when asked, and the
//! daemon of this machine brings it. Two machines as two shared memory directories, each with
//! its gateway, joined by Zenoh.

use crom::system::json::{parse, Value};
use crom::system::{usage, Watch};
use crom::{Component, Domain};
use crom_zenoh::session::Config;
use cromd::{Gateway, GatewayConfig};
use std::net::TcpListener;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

const DOMAIN: u32 = 14;
const WAIT: Duration = Duration::from_secs(5);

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
        "/dev/shm/cromd-usage-{}-{name}-{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    let _ = std::fs::remove_dir_all(&d);
    d
}

fn machines() -> (Machine, Machine) {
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
    (a, b)
}

fn machine<'a>(answer: &'a Value, name: &str) -> Option<&'a Value> {
    answer.get("machines")?.as_list()?.iter().find(|m| m.get("machine").and_then(Value::as_str) == Some(name))
}

#[test]
fn another_machine_says_what_it_costs_and_is_silent_when_it_leaves() {
    let (a, b) = machines();
    // On robot-b, a component that runs cycles.
    let stop = Arc::new(AtomicBool::new(false));
    let (b_domain, stopping) = (b.domain.clone(), stop.clone());
    let runner = std::thread::spawn(move || {
        let mut ticker = Component::builder("ticker").domain(b_domain).build().unwrap();
        let schedule = crom::Schedule::every(Duration::from_millis(10)).handle_signals(false);
        let _ = ticker.run(schedule, (), |ctx, ()| {
            if stopping.load(Ordering::SeqCst) {
                ctx.stop();
            }
            Ok(())
        });
    });
    // From robot-a: robot-b's reading, read there by its daemon.
    let deadline = Instant::now() + WAIT;
    let theirs = loop {
        let (readings, _) = crom::remote::usages(&a.domain);
        if let Some(r) = readings.into_iter().find(|r| r.machine == "robot-b" && !r.cycles.is_empty()) {
            break r;
        }
        assert!(Instant::now() < deadline, "robot-b never told what it costs");
        std::thread::sleep(Duration::from_millis(100));
    };
    assert!(!theirs.local && !theirs.cores.is_empty() && theirs.memory_total.is_some());
    assert!(theirs.cycles.iter().any(|c| c.name == "/ticker"));
    assert!(
        // This test is that process: its gateway is robot-b's daemon too. Its CPU may still
        // be under one tick of the kernel's clock.
        theirs.processes.iter().any(|p| p.pid == std::process::id() && p.daemon && p.nodes == ["/ticker"]),
        "{:?}",
        theirs.processes
    );
    // The whole answer, look after look: this machine by the name its daemon gives it, and
    // robot-b with rates from the second look.
    let mut watch = Watch::new(&a.domain).unwrap();
    let first = parse(&watch.usage().unwrap()).unwrap();
    let here = machine(&first, "robot-a").expect("this machine, as its daemon names it");
    assert_eq!(here.get("local"), Some(&Value::Bool(true)));
    assert_eq!(machine(&first, "robot-b").and_then(|m| m.get("interval")), Some(&Value::Null));
    std::thread::sleep(Duration::from_millis(500));
    let second = parse(&watch.usage().unwrap()).unwrap();
    let there = machine(&second, "robot-b").expect("robot-b again");
    assert_eq!(there.get("local"), Some(&Value::Bool(false)));
    assert!(there.get("interval").and_then(Value::as_f64).is_some_and(|i| i > 0.3), "{}", there.line());
    let ticker = there
        .get("cycles")
        .and_then(Value::as_list)
        .and_then(|l| l.iter().find(|c| c.get("node").and_then(Value::as_str) == Some("/ticker")))
        .expect("its cycle");
    assert!(
        ticker.get("steps").and_then(Value::as_f64).is_some_and(|n| (20.0..400.0).contains(&n)),
        "{}",
        ticker.line()
    );
    // Only robot-b, as crom usage --machine says it; a machine that is not there is refused.
    let only = usage::only(second.clone(), "robot-b").unwrap();
    assert_eq!(only.get("machines").and_then(Value::as_list).map(<[Value]>::len), Some(1));
    let refused = usage::only(second, "robot-z").unwrap_err();
    assert!(refused.contains("robot-a") && refused.contains("robot-b"), "{refused}");
    // Its daemon goes: robot-b is silent, not measured, never a reading made up.
    stop.store(true, Ordering::SeqCst);
    runner.join().unwrap();
    drop(b);
    let deadline = Instant::now() + WAIT * 2;
    let gone = loop {
        let said = parse(&watch.usage().unwrap()).unwrap();
        let silent = said
            .get("silent")
            .and_then(Value::as_list)
            .is_some_and(|s| s.iter().any(|x| x.get("host").and_then(Value::as_str) == Some("robot-b")));
        if silent {
            break said;
        }
        assert!(Instant::now() < deadline, "robot-b never said silent: {}", said.line());
        std::thread::sleep(Duration::from_millis(200));
    };
    assert!(machine(&gone, "robot-b").is_none());
    assert!(usage::only(gone, "robot-b").is_ok(), "a silent machine is still named");
}
