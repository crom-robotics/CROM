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

//! The common time of two machines (D-27), on one computer: the reference says its clock
//! is off (it pretends), and the other one follows it.

use crom::Domain;
use crom_shm::{system_now_ns, ClockReader, ClockSource};
use crom_zenoh::session::Config;
use cromd::{Gateway, GatewayConfig};
use std::net::TcpListener;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

const DOMAIN: u32 = 11;
const MS: i64 = 1_000_000;

fn eventually<R>(what: &str, limit: Duration, mut f: impl FnMut() -> Option<R>) -> R {
    let deadline = Instant::now() + limit;
    loop {
        if let Some(r) = f() {
            return r;
        }
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(20));
    }
}

struct Machine {
    dir: PathBuf,
    gateway: Option<Gateway>,
    // Where a peer joins it.
    endpoint: String,
}

impl Drop for Machine {
    fn drop(&mut self) {
        self.gateway.take();
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

impl Machine {
    fn clock(&self) -> ClockReader {
        ClockReader::open(&self.dir).unwrap()
    }

    // What its daemon says of the clock, read as the tools read it, in lines.
    fn said(&self) -> String {
        let text =
            std::fs::read_to_string(Domain::with_dir(DOMAIN, &self.dir).unwrap().daemon_clock()).unwrap_or_default();
        crom::daemon_state::ClockReport::decode(&text).map_or_else(String::new, |r| {
            let common = r.common.map(|c| format!("common {c}\n")).unwrap_or_default();
            let outside: String = r.outside.iter().map(|o| format!("outside {o}\n")).collect();
            format!("{}\n{common}{outside}", r.said)
        })
    }
}

// Two machines: `a` listens, `b` joins it.
fn two(a_reference: bool, a_pretends: i64, b_pretends: i64) -> (Machine, Machine) {
    static N: AtomicU32 = AtomicU32::new(0);
    let n = N.fetch_add(1, Ordering::Relaxed);
    let dir = |side: &str| PathBuf::from(format!("/dev/shm/cromd-common-{}-{n}-{side}", std::process::id()));
    let (dir_a, dir_b) = (dir("a"), dir("b"));
    let _ = (std::fs::remove_dir_all(&dir_a), std::fs::remove_dir_all(&dir_b));
    let (a, endpoint) = (0..10)
        .find_map(|_| {
            let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
            let endpoint = format!("tcp/127.0.0.1:{port}");
            let mut config =
                GatewayConfig::new(Domain::with_dir(DOMAIN, &dir_a).unwrap(), Config::listening_peer(&endpoint));
            config.scan_period = Duration::from_millis(10);
            config.host = Some("machine-a".into());
            config.time_reference = a_reference;
            config.pretend_clock_offset_ns = a_pretends;
            Gateway::start(config).ok().map(|g| (g, endpoint))
        })
        .expect("gateway a");
    let mut config = GatewayConfig::new(Domain::with_dir(DOMAIN, &dir_b).unwrap(), Config::connecting_peer(&endpoint));
    config.scan_period = Duration::from_millis(10);
    config.host = Some("machine-b".into());
    config.pretend_clock_offset_ns = b_pretends;
    let b = Gateway::start(config).unwrap();
    let b_end = endpoint.clone();
    (Machine { dir: dir_a, gateway: Some(a), endpoint }, Machine { dir: dir_b, gateway: Some(b), endpoint: b_end })
}

#[test]
fn a_machine_far_from_the_reference_is_set_to_it() {
    // The reference says its clock is 3 s ahead: too far to be followed little by little.
    let (a, b) = two(true, 3_000 * MS, 0);
    let clock = b.clock();
    eventually("b to take the common time", Duration::from_secs(10), || {
        (clock.state().source == ClockSource::Common).then_some(())
    });
    let apart = clock.now_ns() - (system_now_ns() + 3_000 * MS);
    assert!(apart.abs() < 5 * MS, "{} ms from the reference", apart as f64 / 1e6);
    // Set at once: the components are told time was reset.
    assert!(clock.state().epoch >= 1);
    // And it keeps agreeing.
    std::thread::sleep(Duration::from_secs(3));
    let apart = clock.now_ns() - (system_now_ns() + 3_000 * MS);
    assert!(apart.abs() < 5 * MS, "{} ms from the reference later", apart as f64 / 1e6);
    // What each says, for crom clock.
    let said_b = eventually("b to say it follows", Duration::from_secs(5), || {
        let s = b.said();
        s.contains("common follows machine-a").then_some(s)
    });
    assert!(said_b.contains(" ms apart, ±"), "{said_b}");
    let said_a = eventually("a to say it is the reference", Duration::from_secs(5), || {
        let s = a.said();
        s.contains("common this machine is the reference").then_some(s)
    });
    assert!(a.clock().state().source == ClockSource::System, "the reference keeps its own clock: {said_a}");
}

#[test]
fn a_machine_close_to_the_reference_is_brought_to_it_without_a_jump() {
    // 40 ms ahead: followed by going faster, never by jumping or going back.
    let (_a, b) = two(true, 40 * MS, 0);
    let clock = b.clock();
    eventually("b to take the common time", Duration::from_secs(10), || {
        (clock.state().source == ClockSource::Common).then_some(())
    });
    let epoch = clock.state().epoch;
    let start = clock.now_ns() - system_now_ns();
    assert!(start.abs() < 10 * MS, "it starts where it was: {} ms", start as f64 / 1e6);
    let mut last = clock.now_ns();
    let deadline = Instant::now() + Duration::from_secs(4);
    while Instant::now() < deadline {
        let now = clock.now_ns();
        assert!(now >= last, "never back");
        last = now;
        std::thread::sleep(Duration::from_millis(5));
    }
    let gained = clock.now_ns() - system_now_ns();
    assert!(gained > start + 10 * MS && gained < 41 * MS, "closer to 40 ms: {} ms", gained as f64 / 1e6);
    assert!(clock.state().pace > 1.0, "faster than the system: {}", clock.state().pace);
    assert_eq!(clock.state().epoch, epoch, "no reset");
}

#[test]
fn the_reference_is_who_says_so_and_the_other_follows_whatever_it_says() {
    // b pretends too, and a is the reference: b follows a, a follows nobody.
    let (a, b) = two(true, 2_000 * MS, 5_000 * MS);
    eventually("b to follow a", Duration::from_secs(10), || {
        (b.clock().state().source == ClockSource::Common).then_some(())
    });
    let apart = b.clock().now_ns() - (system_now_ns() + 2_000 * MS);
    assert!(apart.abs() < 5 * MS, "{} ms", apart as f64 / 1e6);
    assert_eq!(a.clock().state().source, ClockSource::System);
}

#[test]
fn the_reference_gone_the_clock_goes_on_and_then_back_to_the_system() {
    let (mut a, b) = two(true, 3_000 * MS, 0);
    let clock = b.clock();
    eventually("b to follow a", Duration::from_secs(10), || {
        (clock.state().source == ClockSource::Common).then_some(())
    });
    // The reference leaves: b is the only machine, and its clock is its own again, without a
    // jump: 3 s are made up slowly... a jump of more than a second is said as a reset.
    a.gateway.take();
    let said = eventually("b to say it is alone", Duration::from_secs(15), || {
        let s = b.said();
        s.contains("no other machine").then_some(s)
    });
    assert!(said.contains("common the clock of this machine"), "{said}");
    let state = clock.state();
    assert!(
        state.source == ClockSource::System
            || (state.source == ClockSource::Common && clock.now_ns() > system_now_ns()),
        "{state:?}"
    );
}

#[test]
fn a_simulator_takes_over_the_common_time_and_gives_it_back() {
    use crom_idl::TypeHash;
    use crom_zenoh::protocol::{Endpoint, Entity, EntityKind, Qos};
    use crom_zenoh::session::Session;
    let (_a, b) = two(true, 3_000 * MS, 0);
    let clock = b.clock();
    eventually("b to follow a", Duration::from_secs(10), || {
        (clock.state().source == ClockSource::Common).then_some(())
    });
    // A simulator appears: its /clock is the time, and the common time gives way.
    let simulator = Session::open(&Config::connecting_peer(&b.endpoint)).unwrap();
    let entity = Entity {
        domain_id: DOMAIN,
        zid: simulator.zid(),
        node_id: 0,
        entity_id: 1,
        kind: EntityKind::Publisher,
        enclave: "/".into(),
        namespace: "/".into(),
        node_name: "gazebo".into(),
        endpoint: Some(Endpoint {
            name: "/clock".into(),
            ros_type: "rosgraph_msgs/msg/Clock".into(),
            type_hash: TypeHash([3; 32]),
            qos: Qos::default(),
            backends: vec![],
        }),
    };
    let token = simulator.declare_token(&entity.token().unwrap()).unwrap();
    eventually("the simulator to drive the clock", Duration::from_secs(10), || {
        (clock.state().source == ClockSource::Simulation).then_some(())
    });
    let ticks =
        simulator.declare_publisher(&format!("{DOMAIN}/clock/rosgraph_msgs::msg::dds_::Clock_/RIHS01_00")).unwrap();
    eventually("its time", Duration::from_secs(10), || {
        ticks.put(&[0, 1, 0, 0, 42, 0, 0, 0, 0, 0, 0, 0], None).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        (clock.now_ns() == 42_000_000_000).then_some(())
    });
    eventually("b to say the common time is not used", Duration::from_secs(5), || {
        b.said().contains("common not used: a simulator").then_some(())
    });
    // The simulator goes: the common time again.
    drop(token);
    eventually("the common time again", Duration::from_secs(15), || {
        (clock.state().source == ClockSource::Common).then_some(())
    });
    let apart = clock.now_ns() - (system_now_ns() + 3_000 * MS);
    assert!(apart.abs() < 5 * MS, "{} ms", apart as f64 / 1e6);
}
