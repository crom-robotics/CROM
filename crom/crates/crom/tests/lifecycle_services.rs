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

//! The life cycle of a component as ROS 2 asks about it: the services and the topic of
//! `lifecycle_msgs`, asked here by clients that speak the bytes ROS 2 speaks.

use crom::msg::cdr::{Reader, Writer};
use crom::{BytesClient, BytesIn, Component, Domain, Options, Schedule, State, Stop, Transition};
use crom_core::endpoint::{scan, Direction};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const LONG: Duration = Duration::from_secs(20);

// The interfaces of lifecycle_msgs, as ROS 2 defines them.
fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    s.insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec").insert(
        "service_msgs/msg/ServiceEventInfo",
        "uint8 event_type\nbuiltin_interfaces/Time stamp\nchar[16] client_gid\nint64 sequence_number",
    );
    s.insert("lifecycle_msgs/msg/State", "uint8 id\nstring label")
        .insert("lifecycle_msgs/msg/Transition", "uint8 id\nstring label")
        .insert(
            "lifecycle_msgs/msg/TransitionDescription",
            "Transition transition\nState start_state\nState goal_state",
        )
        .insert(
            "lifecycle_msgs/msg/TransitionEvent",
            "uint64 timestamp\nTransition transition\nState start_state\nState goal_state",
        )
        .insert("lifecycle_msgs/srv/ChangeState", "Transition transition\n---\nbool success")
        .insert("lifecycle_msgs/srv/GetState", "---\nState current_state")
        .insert("lifecycle_msgs/srv/GetAvailableStates", "---\nState[] available_states")
        .insert("lifecycle_msgs/srv/GetAvailableTransitions", "---\nTransitionDescription[] available_transitions");
    s
}

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-life-srv-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(7, &self.dir).unwrap()
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        Component::builder(name).domain(self.domain()).interfaces(interfaces()).build().unwrap()
    }

    // The services and the topics a node has on record, sorted.
    fn offered(&self, node: &str) -> Vec<String> {
        let mut names: Vec<String> = scan(&self.domain().endpoints_dir())
            .unwrap()
            .into_iter()
            .filter_map(|(_, record)| record.ok())
            .filter(|r| r.node == node && !crom_core::endpoint::is_internal(&r.topic))
            .filter(|r| matches!(r.direction, Direction::ServiceServer | Direction::Publisher))
            .map(|r| r.topic)
            .collect();
        names.sort();
        names
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn every(ms: u64) -> Schedule {
    Schedule::every(Duration::from_millis(ms)).handle_signals(false)
}

// What a tool of ROS 2 does: clients of the services of a node.
struct Tool {
    change_state: BytesClient,
    get_state: BytesClient,
    states: BytesClient,
    transitions: BytesClient,
    graph: BytesClient,
    events: BytesIn,
}

impl Tool {
    fn new(component: &mut Component<MemorySource>, node: &str) -> Self {
        let small = Options { capacity: 2048, ..Options::default() };
        let mut client = |name: &str, service: &str| {
            component.client_bytes(&format!("{node}/{name}"), &format!("lifecycle_msgs/srv/{service}"), small).unwrap()
        };
        let change_state = client("change_state", "ChangeState");
        let get_state = client("get_state", "GetState");
        let states = client("get_available_states", "GetAvailableStates");
        let transitions = client("get_available_transitions", "GetAvailableTransitions");
        let graph = client("get_transition_graph", "GetAvailableTransitions");
        let events = component
            .connect_in_bytes(
                &format!("{node}/transition_event"),
                "lifecycle_msgs/msg/TransitionEvent",
                Options { transient_local: true, ..small },
            )
            .unwrap();
        Tool { change_state, get_state, states, transitions, graph, events }
    }

    fn ready(&mut self) -> bool {
        self.get_state.server_ready() && self.change_state.server_ready()
    }

    // Sends a request and waits for its answer.
    fn ask(client: &mut BytesClient, request: &[u8]) -> Vec<u8> {
        let number = client.call(request).unwrap();
        let deadline = Instant::now() + LONG;
        loop {
            while let Some((answered, bytes)) = client.take().unwrap() {
                if answered == number {
                    return bytes.to_vec();
                }
            }
            assert!(Instant::now() < deadline, "no answer from {}", client.name());
            client.wait(Duration::from_millis(50)).unwrap();
        }
    }

    // A request with nothing in it, as ROS 2 encodes it.
    fn empty() -> Vec<u8> {
        let mut out = Vec::new();
        Writer::new(&mut out).u8(0);
        out
    }

    fn state(&mut self) -> (u8, String) {
        let answer = Self::ask(&mut self.get_state, &Self::empty());
        let mut r = Reader::new(&answer).unwrap();
        (r.u8().unwrap(), r.string().unwrap())
    }

    fn states(&mut self) -> Vec<(u8, String)> {
        let answer = Self::ask(&mut self.states, &Self::empty());
        let mut r = Reader::new(&answer).unwrap();
        (0..r.u32().unwrap()).map(|_| (r.u8().unwrap(), r.string().unwrap())).collect()
    }

    // (number, name, state it starts in, state it goes through) of each transition.
    fn described(client: &mut BytesClient) -> Vec<(u8, String, u8, u8)> {
        let answer = Self::ask(client, &Self::empty());
        let mut r = Reader::new(&answer).unwrap();
        (0..r.u32().unwrap())
            .map(|_| {
                let (id, label) = (r.u8().unwrap(), r.string().unwrap());
                let (start, _) = (r.u8().unwrap(), r.string().unwrap());
                let (goal, _) = (r.u8().unwrap(), r.string().unwrap());
                (id, label, start, goal)
            })
            .collect()
    }

    fn transitions(&mut self) -> Vec<(u8, String)> {
        Self::described(&mut self.transitions).into_iter().map(|(id, label, _, _)| (id, label)).collect()
    }

    // Asks for a change of state as `ros2 lifecycle set` does; whether it was made.
    fn change(&mut self, id: u8, label: &str) -> bool {
        let mut request = Vec::new();
        let mut w = Writer::new(&mut request);
        w.u8(id);
        w.string(label).unwrap();
        let answer = Self::ask(&mut self.change_state, &request);
        Reader::new(&answer).unwrap().bool().unwrap()
    }

    // The transitions told on `transition_event` since the last look: (name, from, to).
    fn events(&mut self) -> Vec<(String, u8, u8)> {
        let mut seen = Vec::new();
        self.events
            .drain(|bytes, _| {
                let mut r = Reader::new(bytes).unwrap();
                assert!(r.u64().unwrap() > 1_600_000_000_000_000, "a time in microseconds");
                let (_, label) = (r.u8().unwrap(), r.string().unwrap());
                let (from, _) = (r.u8().unwrap(), r.string().unwrap());
                let (to, _) = (r.u8().unwrap(), r.string().unwrap());
                seen.push((label, from, to));
            })
            .unwrap();
        seen
    }
}

fn wait_for(what: &str, mut done: impl FnMut() -> bool) {
    let deadline = Instant::now() + LONG;
    while !done() {
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn a_managed_component_is_driven_through_the_services_of_ros_2() {
    let t = TestDomain::new();
    let log = Arc::new(Mutex::new(Vec::<String>::new()));
    let refuse = Arc::new(Mutex::new(None::<Transition>));
    let runner = {
        let (mut c, log, refuse) = (t.component("managed"), log.clone(), refuse.clone());
        std::thread::spawn(move || {
            c.start_in(State::Unconfigured);
            c.on_transition(move |transition| {
                log.lock().unwrap().push(transition.name().to_string());
                if *refuse.lock().unwrap() == Some(transition) {
                    return Err(crom::refuse("not now"));
                }
                Ok(())
            });
            c.run(every(1), (), |_, _| Ok(())).unwrap()
        })
    };
    let mut asker = t.component("tool");
    let mut tool = Tool::new(&mut asker, "/managed");
    wait_for("the services of the component", || tool.ready() && t.offered("managed").len() == 6);
    assert_eq!(
        t.offered("managed"),
        [
            "/managed/change_state",
            "/managed/get_available_states",
            "/managed/get_available_transitions",
            "/managed/get_state",
            "/managed/get_transition_graph",
            "/managed/transition_event",
        ]
    );

    // Where it is, what it can be, and what it can do from here.
    assert_eq!(tool.state(), (1, "unconfigured".to_string()));
    let states: Vec<(u8, &str)> = vec![(1, "unconfigured"), (2, "inactive"), (3, "active"), (4, "finalized")];
    assert_eq!(tool.states().iter().map(|(id, l)| (*id, l.as_str())).collect::<Vec<_>>(), states);
    assert_eq!(tool.transitions(), [(1, "configure".to_string()), (5, "shutdown".to_string())]);
    let graph = Tool::described(&mut tool.graph);
    assert_eq!(graph.len(), 7);
    assert!(graph.contains(&(3, "activate".to_string(), 2, 13)) && graph.contains(&(7, "shutdown".to_string(), 3, 12)));

    // A transition that does not start here is refused without reaching the component.
    assert!(!tool.change(3, "activate"));
    assert!(!tool.change(99, "fly"));
    assert!(log.lock().unwrap().is_empty());
    assert_eq!(tool.events(), []);

    assert!(tool.change(1, "configure"));
    assert_eq!(tool.state(), (2, "inactive".to_string()));
    assert_eq!(
        tool.transitions(),
        [(2, "cleanup".to_string()), (3, "activate".to_string()), (6, "shutdown".to_string())]
    );
    // The component refuses: it stays where it was, and whoever asked is told.
    *refuse.lock().unwrap() = Some(Transition::Activate);
    assert!(!tool.change(3, "activate"));
    assert_eq!(tool.state(), (2, "inactive".to_string()));
    *refuse.lock().unwrap() = None;
    // By its name alone, as a tool that does not know the numbers would ask.
    assert!(tool.change(0, "activate"));
    assert_eq!(tool.state(), (3, "active".to_string()));
    assert_eq!(tool.transitions(), [(4, "deactivate".to_string()), (7, "shutdown".to_string())]);
    // While it works, it still answers; many questions at once are all answered.
    for _ in 0..50 {
        assert_eq!(tool.state().0, 3);
    }
    assert!(tool.change(4, "deactivate"));
    assert!(tool.change(2, "cleanup"));
    assert!(tool.change(1, "configure"));
    // The number of shutting down from another state is still shutting down.
    assert!(tool.change(5, "shutdown"));
    assert_eq!(runner.join().unwrap().stop, Stop::Finalized);
    assert_eq!(
        *log.lock().unwrap(),
        ["configure", "activate", "activate", "deactivate", "cleanup", "configure", "shutdown"]
    );
    // Every transition that was made was told, in order; the refused ones were not.
    let told: Vec<(String, u8, u8)> = tool.events();
    let expected = [
        ("configure", 1, 2),
        ("activate", 2, 3),
        ("deactivate", 3, 2),
        ("cleanup", 2, 1),
        ("configure", 1, 2),
        ("shutdown", 2, 4),
    ];
    assert_eq!(told.iter().map(|(l, a, b)| (l.as_str(), *a, *b)).collect::<Vec<_>>(), expected);
    // Gone with the component.
    wait_for("the services to leave", || !tool.ready());
    assert_eq!(t.offered("managed"), Vec::<String>::new());
}

#[test]
fn only_components_written_to_be_driven_offer_them_unless_told_otherwise() {
    let t = TestDomain::new();
    let run = |name: &'static str, start: State, schedule: Schedule| {
        let mut c = t.component(name);
        c.start_in(start);
        std::thread::spawn(move || c.run(schedule.max_cycles(300), (), |_, _| Ok(())).unwrap())
    };
    let runners = [
        run("plain", State::Active, every(1)),
        run("waits", State::Inactive, every(1)),
        run("asked", State::Active, every(1).lifecycle_services(true)),
        run("quiet", State::Inactive, every(1).lifecycle_services(false)),
    ];
    let mut asker = t.component("tool");
    let mut waits = Tool::new(&mut asker, "/waits");
    let mut asked = Tool::new(&mut asker, "/asked");
    wait_for("the services", || {
        waits.ready() && asked.ready() && t.offered("waits").len() == 6 && t.offered("asked").len() == 6
    });
    assert_eq!(t.offered("plain"), Vec::<String>::new());
    assert_eq!(t.offered("quiet"), Vec::<String>::new());
    assert_eq!(t.offered("waits").len(), 6);
    assert_eq!(t.offered("asked").len(), 6);
    // The transitions to the starting state are told too, for whoever looks later.
    assert_eq!(asked.state(), (3, "active".to_string()));
    let told = asked.events();
    assert_eq!(
        told.iter().map(|(l, a, b)| (l.as_str(), *a, *b)).collect::<Vec<_>>(),
        [("configure", 1, 2), ("activate", 2, 3)]
    );
    // One that is not managed makes its transitions without asking anybody.
    assert_eq!(waits.state(), (2, "inactive".to_string()));
    assert!(waits.change(3, "activate"));
    assert_eq!(waits.state(), (3, "active".to_string()));
    // The ones that wait are told to end; the others end after their cycles.
    assert!(waits.change(7, "shutdown"));
    let quiet_status = crom_shm::scan_status(&t.domain().status_dir()).unwrap();
    let (path, _) = quiet_status.into_iter().find(|(_, info)| info.name == "/quiet").expect("the status of /quiet");
    assert_eq!(crom_shm::request(&path, Transition::Shutdown as u64, LONG).unwrap(), crom::TRANSITION_OK);
    for runner in runners {
        runner.join().unwrap();
    }
}

#[test]
fn a_hidden_component_offers_only_its_rosout_to_ros_2_and_is_driven_all_the_same() {
    // The component of a process (D-124): no services, even asked for them and with a
    // parameter, but its /rosout (D-189); next to it, the same not hidden offers them.
    let t = TestDomain::new();
    let made = |name: &str, hidden: bool| {
        let mut source = interfaces();
        source.insert(
            "rcl_interfaces/msg/Log",
            "builtin_interfaces/Time stamp\nuint8 level\nstring name\nstring msg\nstring file\nstring function\nuint32 line",
        );
        let builder = Component::builder(name).domain(t.domain()).interfaces(source);
        let mut c = if hidden { builder.hidden() } else { builder }.build().unwrap();
        let _ = c.param("speed", 1.0);
        c.start_in(State::Inactive);
        c
    };
    let schedule = || every(1).lifecycle_services(true);
    let mut seen = made("seen", false);
    let mut hidden = made("hidden", true);
    let runners = [
        std::thread::spawn(move || seen.run(schedule(), (), |_, _| Ok(())).unwrap()),
        std::thread::spawn(move || hidden.run(schedule(), (), |_, _| Ok(())).unwrap()),
    ];
    let mut asker = t.component("tool");
    let mut seen_tool = Tool::new(&mut asker, "/seen");
    wait_for("the services of the one seen", || seen_tool.ready() && t.offered("seen").len() >= 7);
    assert!(t.offered("seen").contains(&"/rosout".to_string()));
    assert_eq!(t.offered("hidden"), ["/rosout"]);
    // CROM drives it as any other: its state, and a transition asked from outside.
    let status = crom_shm::scan_status(&t.domain().status_dir()).unwrap();
    let (_, info) = status.into_iter().find(|(_, info)| info.name == "/hidden").expect("the status of /hidden");
    assert_eq!(info.status.lifecycle, State::Inactive as u64);
    for (name, transition) in [("hidden", Transition::Shutdown), ("seen", Transition::Shutdown)] {
        // A status being rewritten in the moment of a look is left out of it: looked for again.
        let mut path = None;
        wait_for(&format!("the status of /{name}"), || {
            let status = crom_shm::scan_status(&t.domain().status_dir()).unwrap();
            path = status.into_iter().find(|(_, i)| i.name == format!("/{name}")).map(|(p, _)| p);
            path.is_some()
        });
        let path = path.unwrap();
        assert_eq!(crom_shm::request(&path, transition as u64, LONG).unwrap(), crom::TRANSITION_OK, "{name}");
    }
    for runner in runners {
        assert_eq!(runner.join().unwrap().stop, Stop::Finalized);
    }
}

#[test]
fn without_the_interfaces_there_are_no_services_and_nothing_else_changes() {
    let t = TestDomain::new();
    let mut c = Component::builder("bare").domain(t.domain()).interfaces(MemorySource::new()).build().unwrap();
    c.start_in(State::Inactive);
    let schedule = every(1).max_cycles(5);
    let transitions = Arc::new(Mutex::new(Vec::new()));
    let report = {
        let status_dir = t.domain().status_dir();
        let asker = std::thread::spawn(move || {
            let deadline = Instant::now() + LONG;
            loop {
                let found = crom_shm::scan_status(&status_dir).unwrap();
                if let Some((path, _)) = found.into_iter().find(|(_, info)| info.name == "/bare") {
                    return crom_shm::request(&path, Transition::Activate as u64, LONG).unwrap();
                }
                assert!(Instant::now() < deadline);
                std::thread::sleep(Duration::from_millis(1));
            }
        });
        let told = transitions.clone();
        c.on_transition(move |transition| {
            told.lock().unwrap().push(transition);
            Ok(())
        });
        let report = c.run(schedule, (), |_, _| Ok(())).unwrap();
        assert_eq!(asker.join().unwrap(), crom::TRANSITION_OK);
        report
    };
    assert_eq!((report.steps, report.stop), (5, Stop::MaxCycles));
    assert_eq!(*transitions.lock().unwrap(), [Transition::Configure, Transition::Activate]);
    assert_eq!(t.offered("bare"), Vec::<String>::new());
}

// D-174: the schedule a component declares says whether it offers the services, as its run did.
#[test]
fn a_declared_schedule_says_whether_its_component_offers_them() {
    let t = TestDomain::new();
    let run = |name: &'static str, schedule: Schedule| {
        let c = t.component(name);
        std::thread::spawn(move || {
            let mut own = c.schedule(schedule.max_cycles(300)).unwrap();
            own.step((), |_, _| Ok(())).unwrap();
            crom::run(&[&c], vec![own], vec![]).unwrap();
        })
    };
    let runners = [run("plain", every(1)), run("asked", every(1).lifecycle_services(true))];
    let mut asker = t.component("tool");
    let mut asked = Tool::new(&mut asker, "/asked");
    wait_for("the services", || asked.ready() && t.offered("asked").len() == 6);
    assert_eq!(t.offered("plain"), Vec::<String>::new());
    assert_eq!(asked.state(), (3, "active".to_string()));
    for runner in runners {
        runner.join().unwrap();
    }
}
