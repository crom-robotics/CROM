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

//! A sealed system (D-48): only what was sealed runs; everything else is refused with the
//! reason, and remembered.

use crom::sealed::{self, Sealed, SealedComponent, SealedPort, ANY_MACHINE};
use crom::{Component, Domain, Error, Options};
use crom_core::endpoint::scan;
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Duration;

const TEXT: &str = "t/msg/Text";

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-sealed-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(7, &self.dir).unwrap()
    }

    fn component(&self, name: &str) -> Result<Component<MemorySource>, Error> {
        Component::builder(name).domain(self.domain()).interfaces(interfaces()).build()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    s.insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec")
        .insert(
            "service_msgs/msg/ServiceEventInfo",
            "uint8 event_type\nbuiltin_interfaces/Time stamp\nchar[16] client_gid\nint64 sequence_number",
        )
        .insert(TEXT, "string data")
        .insert("t/msg/Other", "int32 n")
        .insert("t/msg/Text2", "string data\nint32 extra")
        .insert("t/srv/Add", "int64 a\nint64 b\n---\nint64 sum");
    s
}

// The hash of the text type, as a component records it.
fn hash_of_text() -> String {
    let t = TestDomain::new();
    let mut c = t.component("probe").unwrap();
    let _in = c.connect_in_dyn("/probe", TEXT, Options::default()).unwrap();
    let records = scan(&t.domain().endpoints_dir()).unwrap();
    records.into_iter().filter_map(|(_, r)| r.ok()).find(|r| r.topic == "/probe").unwrap().type_hash.to_string()
}

fn port(ros_type: &str, hash: &str) -> SealedPort {
    SealedPort { ros_type: ros_type.into(), hash: hash.into(), max_age: None }
}

// A talker on the robot and a listener anywhere, as `crom check --seal` writes them.
fn system() -> Sealed {
    let hash = hash_of_text();
    let mut talker = SealedComponent { machine: "robot".into(), ..Default::default() };
    talker.ports.entry("outputs".into()).or_default().insert("/chatter".into(), port(TEXT, &hash));
    talker.ports.entry("services".into()).or_default().insert("/add".into(), port("t/srv/Add", ""));
    let mut listener = SealedComponent { machine: ANY_MACHINE.into(), ..Default::default() };
    listener.ports.entry("inputs".into()).or_default().insert("/chatter".into(), port(TEXT, ""));
    let mut s = Sealed::default();
    s.components.insert("/talker".into(), talker);
    s.components.insert("/listener".into(), listener);
    s
}

fn closed(r: Result<impl Sized, Error>) -> String {
    match r {
        Err(e @ Error::Closed { .. }) => e.to_string(),
        Err(other) => panic!("not refused by the seal: {other}"),
        Ok(_) => panic!("not refused"),
    }
}

#[test]
fn only_what_was_sealed_runs_and_the_rest_is_refused_with_why() {
    let t = TestDomain::new();
    let s = system();
    sealed::seal(&t.domain(), &s, "robot").unwrap();
    let print = sealed::short(&s.fingerprint()).to_string();

    // What was sealed: its components and their ports, services too; parameters and
    // what ROS 2 gives every node come with them.
    let mut talker = t.component("talker").unwrap();
    let _out = talker.connect_out_dyn("/chatter", TEXT, Options::default()).unwrap();
    let _add = talker.serve_bytes("/add", "t/srv/Add", Options::default()).unwrap();
    let _speed = talker.param("speed", 1.0).unwrap();
    let mut listener = t.component("listener").unwrap();
    let mut heard = listener.connect_in_dyn("/chatter", TEXT, Options::default()).unwrap();

    // Nothing else: a component, a topic, a type, a definition, a service.
    let e = closed(t.component("intruder"));
    assert_eq!(e, format!("sealed system: /intruder is not in the sealed system (fingerprint {print})"));
    let e = closed(listener.connect_in_dyn("/chater", TEXT, Options::default()));
    assert_eq!(
        e,
        format!("sealed system: /listener: input /chater ({TEXT}) is not in the sealed system (fingerprint {print})")
    );
    let e = closed(talker.connect_out_dyn("/chatter2", TEXT, Options::default()));
    assert!(e.contains("output /chatter2"), "{e}");
    let e = closed(listener.connect_out_dyn("/chatter", TEXT, Options::default()));
    assert!(e.contains("/listener: output /chatter"), "{e}");
    let mut other = t.component("listener").unwrap();
    let e = closed(other.connect_in_dyn("/chatter", "t/msg/Other", Options::default()));
    assert_eq!(e, "sealed system: /listener: input /chatter is t/msg/Text in the sealed system, not t/msg/Other");
    let e = closed(talker.client_bytes("/add", "t/srv/Add", Options::default()));
    assert!(e.contains("/talker: client /add"), "{e}");
    let e = closed(talker.serve_bytes("/sub", "t/srv/Add", Options::default()));
    assert!(e.contains("/talker: service /sub"), "{e}");

    // Not rewired, from its code nor from outside.
    let e = closed(heard.remap("/elsewhere"));
    assert!(e.contains("/listener: not pointed at /elsewhere: a sealed system keeps the connections"), "{e}");
    assert_eq!(heard.topic(), "/chatter");
    let e = crom::remote::remap(&t.domain(), "/listener", &[("/chatter", "/x")], None, Duration::from_millis(300))
        .unwrap_err()
        .to_string();
    assert!(e.contains("sealed system"), "{e}");

    // Each refusal is remembered, with who and why.
    let refused = sealed::refusals(&t.domain());
    assert!(refused.iter().any(|(pid, node, why)| *pid == std::process::id()
        && node == "/intruder"
        && why.contains("not in the sealed system")));
    assert!(refused.len() >= 8, "{refused:#?}");
}

#[test]
fn a_definition_other_than_the_sealed_one_is_refused() {
    let t = TestDomain::new();
    let mut s = system();
    // The talker's /chatter sealed with another hash: as if built from other sources.
    s.components.get_mut("/talker").unwrap().ports.get_mut("outputs").unwrap().get_mut("/chatter").unwrap().hash =
        "RIHS01_0000000000000000000000000000000000000000000000000000000000000000".into();
    sealed::seal(&t.domain(), &s, "robot").unwrap();
    let mut talker = t.component("talker").unwrap();
    let e = closed(talker.connect_out_dyn("/chatter", TEXT, Options::default()));
    assert!(e.contains("has another definition of t/msg/Text than the sealed one"), "{e}");
}

#[test]
fn a_component_of_the_seal_may_start_again_and_only_on_its_machine() {
    let t = TestDomain::new();
    let s = system();
    sealed::seal(&t.domain(), &s, "robot").unwrap();
    for _ in 0..3 {
        let mut talker = t.component("talker").unwrap();
        let _out = talker.connect_out_dyn("/chatter", TEXT, Options::default()).unwrap();
    }
    // Sealed as another machine: the talker runs on the robot, not here; the listener anywhere.
    let laptop = TestDomain::new();
    sealed::seal(&laptop.domain(), &s, "laptop").unwrap();
    assert_eq!(
        closed(laptop.component("talker")),
        "sealed system: /talker runs on robot in the sealed system, not on laptop"
    );
    assert!(laptop.component("listener").is_ok());
    // A machine with nothing of the system refuses every component.
    assert!(sealed::runs_on(&s, "drivers"), "the listener runs anywhere");
    let mut only_robot = s.clone();
    only_robot.components.remove("/listener");
    assert!(!sealed::runs_on(&only_robot, "drivers"));
    let drivers = TestDomain::new();
    sealed::seal(&drivers.domain(), &only_robot, "drivers").unwrap();
    assert!(closed(drivers.component("talker")).contains("runs on robot in the sealed system, not on drivers"));
}

#[test]
fn a_seal_that_cannot_be_used_refuses_everything_and_lifting_it_opens_again() {
    let t = TestDomain::new();
    let s = system();
    sealed::seal(&t.domain(), &s, "robot").unwrap();
    let file = t.dir.join("sealed.yaml");
    let edited = std::fs::read_to_string(&file).unwrap().replace("t/msg/Text", "t/msg/Other");
    std::fs::write(&file, edited).unwrap();
    let e = closed(t.component("talker"));
    assert!(e.contains("the seal of the domain cannot be used") && e.contains("edited after it was sealed"), "{e}");
    assert!(sealed::of_domain(&t.domain()).is_err());
    // Lifted: anything again, as in a domain never sealed.
    assert!(sealed::unseal(&t.domain()).unwrap());
    assert!(!sealed::unseal(&t.domain()).unwrap());
    assert!(t.component("anybody").is_ok());
    assert_eq!(sealed::of_domain(&t.domain()), Ok(None));
}

#[test]
fn a_running_system_sealed_afterwards_takes_nothing_new() {
    let t = TestDomain::new();
    let mut listener = t.component("listener").unwrap();
    let _in = listener.connect_in_dyn("/chatter", TEXT, Options::default()).unwrap();
    sealed::seal(&t.domain(), &system(), "robot").unwrap();
    // What it had goes on; something new is refused.
    let e = closed(listener.connect_in_dyn("/new", TEXT, Options::default()));
    assert!(e.contains("input /new"), "{e}");
}

// The seal covers the contract (D-167, SAFE-01): a cycle whose period, policy, deadline or
// reactions changed, or an input whose freshness changed, does not run as it was checked.
#[test]
fn a_cycle_runs_only_with_the_contract_and_the_freshness_that_were_sealed() {
    use crom::contract::{Direction, ExecutionContract, Own};
    use crom::{Miss, Schedule};
    let t = TestDomain::new();
    let checked = Schedule::every(Duration::from_millis(10)).deadline(Duration::from_millis(5)).handle_signals(false);
    let mut s = system();
    let listener = s.components.get_mut("/listener").unwrap();
    // As its description says it: its single activity owns its topics (8.25 rule 1).
    let mut contract = ExecutionContract::of(&checked).unwrap();
    contract.own(Own { direction: Direction::Input, name: "/chatter".into() });
    listener.contracts.insert(String::new(), contract);
    listener.ports.get_mut("inputs").unwrap().get_mut("/chatter").unwrap().max_age = Some(Duration::from_millis(50));
    sealed::seal(&t.domain(), &s, "robot").unwrap();
    let run = |schedule: Schedule, age: Option<u64>| {
        let mut listener = t.component("listener").unwrap();
        let mut heard = listener.connect_in_dyn("/chatter", TEXT, Options::default()).unwrap();
        heard.set_max_age(age.map(Duration::from_millis));
        listener.run(schedule.max_cycles(1), &mut heard, |_, _| Ok(()))
    };
    // As checked: it runs.
    if let Err(e) = run(checked, Some(50)) {
        panic!("refused as checked: {e}");
    }
    // Another period, another reaction, another freshness: refused, saying what differs.
    let e = closed(run(checked.on_miss(Miss::Stop, 1, 1), Some(50)));
    assert!(e.contains("it does not run as it was checked: it runs with [on_miss: stop 1/1]"), "{e}");
    let e = closed(run(
        Schedule::every(Duration::from_millis(100)).deadline(Duration::from_millis(5)).handle_signals(false),
        Some(50),
    ));
    assert!(e.contains("period: 100ms") && e.contains("period: 10ms"), "{e}");
    let e = closed(run(checked, Some(500)));
    assert!(e.contains("input /chatter has max_age 500ms (sealed: 50ms)"), "{e}");
    // A seal of before the contracts says nothing of them.
    let old = system();
    sealed::seal(&t.domain(), &old, "robot").unwrap();
    if let Err(e) = run(checked.on_miss(Miss::Stop, 1, 1), None) {
        panic!("refused under an old seal: {e}");
    }
}
