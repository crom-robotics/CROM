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

//! `crom check`: descriptions read, every check with its limits, processes asked (ending,
//! failing, hanging, leaving children), real CROM programs, and a running domain.

#[path = "support/executable.rs"]
mod executable;
use crom::contract::{Arrival, Direction, ExecutionContract, Own, Policy, Source};
use crom::{Component as CromComponent, Domain, Options, Schedule};
use crom_cli::check::collect::collect;
use crom_cli::check::{
    check, check_live, check_system, duration, parse_args, read, report, AroundLive, Component, Cycle, Finding, Level,
    Port, Request, Setup,
};
use crom_cli::deploy::system::{Chain, Describe, System};
use crom_idl::MemorySource;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

const PROGRAM: &str = "CROM_TEST_PROGRAM";
const MS: fn(u64) -> Duration = Duration::from_millis;

// ---------------------------------------------------------------- helpers

struct Dir(PathBuf);

impl Dir {
    fn new(what: &str) -> Dir {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = std::env::temp_dir().join(format!(
            "crom-check-test-{what}-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        Dir(dir)
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn comp(fqn: &str) -> Component {
    Component { fqn: fqn.into(), from: "test".into(), ..Component::default() }
}

fn cycle(mut c: Component, period_ms: u64, deadline_ms: u64) -> Component {
    let mut contract = ExecutionContract::periodic(MS(period_ms));
    contract.deadline = Some(MS(deadline_ms));
    contract.identity.component.clone_from(&c.fqn);
    c.cycles.push(Cycle::of(contract));
    c
}

// The same cycle under real time.
fn realtime(c: &mut Cycle) {
    c.contract = c.contract.clone().with_policy(Policy::Try);
}

fn with(mut c: Component, kind: &str, name: &str, ros_type: &str) -> Component {
    c.ports.entry(kind.into()).or_default().insert(name.into(), Port { ros_type: ros_type.into(), ..Port::default() });
    c
}

fn port<'a>(c: &'a mut Component, kind: &str, name: &str) -> &'a mut Port {
    c.ports.get_mut(kind).unwrap().get_mut(name).unwrap()
}

fn input(c: Component, topic: &str) -> Component {
    with(c, "inputs", topic, "t/msg/Text")
}

fn output(c: Component, topic: &str) -> Component {
    with(c, "outputs", topic, "t/msg/Text")
}

fn aged(mut c: Component, topic: &str, ms: u64) -> Component {
    port(&mut c, "inputs", topic).max_age = Some(MS(ms));
    c
}

fn setup(components: Vec<Component>) -> Setup {
    Setup { components, ages_known: true, ..Setup::default() }
}

fn chain(name: &str, path: &[&str], ms: u64) -> Chain {
    Chain { name: name.into(), path: path.iter().map(|s| s.to_string()).collect(), max_latency: MS(ms), network: None }
}

fn texts(findings: &[Finding], level: Level) -> Vec<String> {
    findings.iter().filter(|f| f.level == level).map(|f| f.text.clone()).collect()
}

fn errors(s: &Setup) -> Vec<String> {
    texts(&check(s), Level::Error)
}

fn warnings(s: &Setup) -> Vec<String> {
    texts(&check(s), Level::Warning)
}

fn one(list: &[String], part: &str) {
    assert_eq!(list.iter().filter(|t| t.contains(part)).count(), 1, "'{part}' not once in {list:#?}");
}

// ---------------------------------------------------------------- durations and reading

#[test]
fn durations_are_read_in_every_unit_and_nonsense_is_refused() {
    assert_eq!(duration("30ms"), Ok(MS(30)));
    assert_eq!(duration("1500us"), Ok(Duration::from_micros(1500)));
    assert_eq!(duration("2s"), Ok(Duration::from_secs(2)));
    assert_eq!(duration("0.5s"), Ok(MS(500)));
    assert_eq!(duration("100ns"), Ok(Duration::from_nanos(100)));
    assert_eq!(duration(" 7ms "), Ok(MS(7)));
    assert_eq!(duration("0ms"), Ok(Duration::ZERO));
    // One grammar everywhere: minutes and hours too, and a number alone is not one here.
    assert_eq!(duration("30min"), Ok(Duration::from_secs(1800)));
    assert_eq!(duration("30 m"), Ok(Duration::from_secs(1800)));
    assert_eq!(duration("3h"), Ok(Duration::from_secs(10_800)));
    for bad in ["", "30", "ms", "30 x", "30sec", "-1ms", "abcms", "nanms", "infs", "1e300s", "3d"] {
        assert!(duration(bad).is_err(), "{bad:?}");
    }
}

const DESCRIBED: &str = "\
# What this program declares (crom --crom-describe).
crom__describe:
  version: 1
  crom: 0.0.1
  program: \"python3.12\"
/controller:
  crom:
    cycle:
      rate: 100.0
      deadline: 5ms
      realtime: true
      cpu: 2
      budget: 1500us
      raises: [news]
    cycles:
      slow:
        rate: 0.5
        start: inactive
        chain: background
        on: [news, more]
        at_most: 2.0
        owns: [output /status, shared writer plan]
    inputs:
      /scan:
        type: sensor_msgs/msg/LaserScan
        hash: RIHS01_aa
        max_age: 150ms
        local: true
    outputs:
      /cmd_vel:
        type: geometry_msgs/msg/Twist
    services:
      /reset:
        type: std_srvs/srv/Empty
    clients:
      /map:
        type: nav_msgs/srv/GetMap
    actions:
      /go:
        type: nav2_msgs/action/NavigateToPose
    action_clients:
      /dock:
        type: t/action/Dock
    parameters:
      gain:
        range: [0.0, 10.0]
  ros__parameters:
    gain: 2.0
/robot/second:
  crom:
    outputs:
      /second:
        type: t/msg/Text
";

#[test]
fn a_description_is_read_whole() {
    let found = read(DESCRIBED, "d.yaml").unwrap();
    assert_eq!(found.len(), 2);
    let c = &found[0];
    assert_eq!(c.fqn, "/controller");
    assert_eq!(c.from, "d.yaml");
    assert_eq!(c.program.as_deref(), Some("python3.12"));
    assert!(c.is_python());
    // Version 1: its rate in hertz, real time without telling Try from Required (Try, the
    // weaker), the triggers it runs on as names.
    let main = &c.cycles[0].contract;
    assert_eq!(main.identity.name(), "/controller");
    assert_eq!((main.arrival.clone(), main.deadline), (Arrival::Periodic { period: MS(10) }, Some(MS(5))));
    assert_eq!((main.executor.policy, main.executor.cpus.clone()), (Policy::Try, vec![2]));
    assert_eq!(main.executor.priority, Some(crom::rt::priority_for(5_000_000)));
    assert_eq!((main.budget, main.raises.clone()), (Some(Duration::from_micros(1500)), vec!["news".to_string()]));
    // Without a deadline, its period.
    let slow = &c.cycles[1].contract;
    assert_eq!(slow.identity.name(), "/controller:slow");
    assert_eq!(
        slow.arrival,
        Arrival::Mixed {
            period: MS(2000),
            min_gap: Some(MS(500)),
            sources: vec![Source::Trigger("more".into()), Source::Trigger("news".into())]
        }
    );
    assert_eq!(
        (slow.deadline, slow.start, slow.chains.clone()),
        (Some(MS(2000)), crom::State::Inactive, vec!["background".to_string()])
    );
    assert_eq!(
        slow.owns,
        [
            Own { direction: Direction::Output, name: "/status".into() },
            Own { direction: Direction::SharedWriter, name: "plan".into() }
        ]
    );
    let scan = &c.ports["inputs"]["/scan"];
    assert_eq!(
        (scan.ros_type.as_str(), scan.hash.as_str(), scan.max_age),
        ("sensor_msgs/msg/LaserScan", "RIHS01_aa", Some(MS(150)))
    );
    for (kind, name) in [
        ("outputs", "/cmd_vel"),
        ("services", "/reset"),
        ("clients", "/map"),
        ("actions", "/go"),
        ("action_clients", "/dock"),
    ] {
        assert!(c.ports[kind].contains_key(name), "{kind} {name}");
    }
    assert_eq!(found[1].fqn, "/robot/second");
    assert!(found[1].cycles.is_empty());
    // Every component of a file comes from the same program.
    assert_eq!(found[1].program.as_deref(), Some("python3.12"));
}

#[test]
fn a_parameter_file_with_crom_blocks_is_a_description_and_its_other_nodes_are_only_parameters() {
    let text = "\
controller:
  crom:
    cycle:
      rate: 10.0
    inputs:
      /scan:
        type: t/msg/Text
  ros__parameters:
    a: 1
/only/parameters:
  ros__parameters:
    b: 2
crom__system:
  anything: here
";
    let found = read(text, "p.yaml").unwrap();
    assert_eq!(found.len(), 1);
    assert_eq!(found[0].fqn, "/controller");
    assert_eq!(found[0].program, None);
    assert!(!found[0].is_python());
    assert!(read("", "empty.yaml").unwrap().is_empty());
}

#[test]
fn every_mistake_of_a_description_is_said_at_once_with_where_it_is() {
    let text = "\
crom__describe:
  version: 7
/a:
  crom:
    cycle:
      rate: fast
      deadline: soon
    cycles:
      other:
        deadline: 5ms
    inputs:
      scan:
        hash: RIHS01_x
      /odom:
        type: t/msg/Text
        max_age: never
        colour: red
    outputs:
      /out:
        type: t/msg/Text
        max_age: 5ms
    wheels: 4
/b c:
  crom:
    outputs:
      /x:
        type: t/msg/Text
";
    let e = read(text, "bad.yaml").unwrap_err();
    for part in [
        "bad.yaml: crom__describe.version: 7 is not 1 to 3",
        "bad.yaml: /a.crom.cycle.rate: 'fast' is not a rate in hertz",
        "bad.yaml: /a.crom.cycle.deadline: 'soon' is not a duration",
        "bad.yaml: /a.crom.cycle: 'rate' is missing",
        "bad.yaml: /a.crom.cycles.other: 'rate' is missing",
        "bad.yaml: /a.crom.inputs: 'scan' is not a full name",
        "bad.yaml: /a.crom.inputs.scan: 'type' is missing",
        "bad.yaml: /a.crom.inputs./odom.max_age: 'never' is not a duration",
        "bad.yaml: /a.crom.inputs./odom: unexpected 'colour'",
        // Ages are of what is read.
        "bad.yaml: /a.crom.outputs./out: unexpected 'max_age'",
        "bad.yaml: /a.crom.wheels: unexpected 'wheels'",
        "bad.yaml: /b c: not the name of a node",
    ] {
        assert!(e.contains(part), "{part:?} not in:\n{e}");
    }
    // Rates that are no rate.
    for rate in ["0", "-1", "nan", "inf", "1e10"] {
        let e = read(&format!("/a:\n  crom:\n    cycle:\n      rate: {rate}\n"), "r").unwrap_err();
        assert!(e.contains("is not a rate in hertz"), "{rate}: {e}");
    }
    assert!(read("/a:\n  crom:\n    cycle:\n      rate: 1.0\n      deadline: 0ms\n", "r").is_err());
    // Not YAML at all.
    assert!(read("a:\n    b: 1\n  c: 2\n", "y").unwrap_err().starts_with("y: "));
}

// ---------------------------------------------------------------- the checks

fn talker_relay_listener() -> Vec<Component> {
    vec![
        output(comp("/talker"), "/chatter"),
        output(aged(input(cycle(comp("/relay"), 500, 500), "/chatter"), "/chatter", 2500), "/relay"),
        input(comp("/listener"), "/chatter"),
    ]
}

// Verifies TL-2.
#[test]
fn a_system_that_fits_together_has_nothing_to_say() {
    let found = check(&setup(talker_relay_listener()));
    assert!(found.is_empty(), "{found:#?}");
    let (text, n) = report("crom check: 3 components", &found);
    assert_eq!(n, 0);
    assert_eq!(text, "crom check: 3 components\nfine: 0 errors, 0 warnings\n");
    assert!(check(&Setup::default()).is_empty());
}

// Verifies CK-15, CK-16.
#[test]
fn what_is_read_or_called_needs_someone_at_the_other_side() {
    let mut cs = vec![
        input(comp("/a"), "/scna"),
        input(comp("/b"), "/scna"),
        with(comp("/c"), "clients", "/reset", "std_srvs/srv/Empty"),
        with(comp("/d"), "action_clients", "/go", "t/action/Go"),
    ];
    let e = errors(&setup(cs.clone()));
    assert_eq!(e.len(), 3, "{e:#?}");
    one(&e, "/a, /b read /scna (t/msg/Text): nobody writes it, and it is not external");
    one(&e, "/c calls /reset (std_srvs/srv/Empty): nobody serves it, and it is not external");
    one(&e, "/d calls the action /go (t/action/Go): nobody serves it");

    // Said to come from outside: by name or by pattern.
    let mut s = setup(cs.clone());
    s.external = vec!["/scna".into(), "/res*".into(), "/go".into()];
    assert!(check(&s).is_empty(), "{:#?}", check(&s));

    // With processes that were not described, perhaps they do: a warning that names them.
    let mut s = setup(cs.clone());
    s.unknown = vec!["lidar".into(), "base".into()];
    assert!(errors(&s).is_empty());
    let w = warnings(&s);
    assert_eq!(w.len(), 3, "{w:#?}");
    one(
        &w,
        "/a, /b read /scna (t/msg/Text): nobody writes it of what was described; perhaps lidar or base (not described)",
    );

    // Someone there: fine. A ROS 2 node seen running that reads nothing written is not ours.
    cs.push(output(comp("/scanner"), "/scna"));
    cs.push(with(comp("/srv"), "services", "/reset", "std_srvs/srv/Empty"));
    cs.push(with(comp("/act"), "actions", "/go", "t/action/Go"));
    let mut rviz = input(comp("/rviz"), "/map");
    rviz.ros2 = true;
    cs.push(rviz);
    assert!(check(&setup(cs)).is_empty());
}

// Verifies CK-13, CK-14.
#[test]
fn one_name_one_type_and_one_definition() {
    let cs = vec![
        with(comp("/a"), "outputs", "/cmd", "geometry_msgs/msg/Twist"),
        with(comp("/b"), "inputs", "/cmd", "geometry_msgs/msg/TwistStamped"),
        with(comp("/c"), "inputs", "/cmd", "geometry_msgs/msg/Twist"),
        with(comp("/s"), "services", "/add", "t/srv/Add"),
        with(comp("/k"), "clients", "/add", "t/srv/AddTwo"),
    ];
    let e = errors(&setup(cs));
    assert_eq!(e.len(), 2, "{e:#?}");
    one(&e, "/cmd has 2 types: geometry_msgs/msg/Twist (/a, /c), geometry_msgs/msg/TwistStamped (/b)");
    one(&e, "/add has 2 types: t/srv/Add (/s), t/srv/AddTwo (/k)");

    // The same type built from two definitions; an unknown hash says nothing.
    let mut a = output(comp("/a"), "/x");
    port(&mut a, "outputs", "/x").hash = "RIHS01_one".into();
    let mut b = input(comp("/b"), "/x");
    port(&mut b, "inputs", "/x").hash = "RIHS01_two".into();
    let c = input(comp("/c"), "/x");
    let e = errors(&setup(vec![a.clone(), b, c.clone()]));
    assert_eq!(e, ["/x: t/msg/Text is not the same message for /a and /b: built from different definitions"]);
    let mut b = input(comp("/b"), "/x");
    port(&mut b, "inputs", "/x").hash = "RIHS01_one".into();
    assert!(errors(&setup(vec![a, b, c])).is_empty());
}

// Verifies CK-17, CK-18.
#[test]
fn several_writers_only_when_meant_and_one_server_always() {
    let cs = vec![
        output(comp("/controller"), "/cmd_vel"),
        output(comp("/teleop"), "/cmd_vel"),
        output(comp("/joy"), "/cmd_vel"),
        output(comp("/a"), "/tf"),
        output(comp("/b"), "/tf"),
        output(comp("/a2"), "/tf_static"),
        output(comp("/b2"), "/tf_static"),
        with(comp("/s1"), "services", "/add", "t/srv/Add"),
        with(comp("/s2"), "services", "/add", "t/srv/Add"),
        with(comp("/g1"), "actions", "/go", "t/action/Go"),
        with(comp("/g2"), "actions", "/go", "t/action/Go"),
    ];
    let e = errors(&setup(cs.clone()));
    assert_eq!(e.len(), 3, "{e:#?}");
    one(&e, "/cmd_vel has 3 writers (/controller, /joy, /teleop): add it to multi: if that is meant");
    one(&e, "/add is served by 2 (/s1, /s2): a call would go to any of them");
    one(&e, "/go is served by 2 (/g1, /g2)");
    let mut s = setup(cs);
    s.multi = vec!["/cmd_*".into()];
    let e = errors(&s);
    assert_eq!(e.len(), 2, "{e:#?}");
    assert!(!e.iter().any(|t| t.contains("/cmd_vel")));
}

// Verifies CK-20, CK-21.
#[test]
fn what_a_message_is_good_for_is_checked_against_the_rate_of_its_writer() {
    // The writer: every 100 ms, done within 20 ms. Good for 120 ms or more is enough.
    let good_for = |code: Option<u64>, system: Option<u64>| {
        let mut writer = output(cycle(comp("/teleop"), 100, 20), "/cmd_vel");
        port(&mut writer, "outputs", "/cmd_vel").valid_for = code.map(MS);
        let mut s = setup(vec![writer, input(cycle(comp("/base"), 10, 5), "/cmd_vel")]);
        if let Some(ms) = system {
            s.valid_for.insert("/cmd_vel".into(), MS(ms));
        }
        s
    };
    let e = errors(&good_for(Some(50), None));
    assert_eq!(e.len(), 1, "{e:#?}");
    assert!(e[0].contains("/teleop writes /cmd_vel every 100ms, each message good for 50ms"), "{e:?}");
    let w = warnings(&good_for(Some(110), None));
    assert!(w.iter().any(|t| t.contains("up to 120ms apart when it runs late")), "{w:?}");
    assert!(check(&good_for(Some(300), None)).is_empty());
    assert!(check(&good_for(None, None)).is_empty());
    // The system's holds too, and the shorter of the two.
    assert_eq!(errors(&good_for(None, Some(50))).len(), 1);
    assert_eq!(errors(&good_for(Some(300), Some(50))).len(), 1);
    assert!(errors(&good_for(Some(50), Some(300))).len() == 1, "the code's 50 ms still");
}

// Verifies CK-22, CK-23.
#[test]
fn freshness_is_checked_against_the_rate_and_the_deadline_of_the_writer() {
    // The writer: every 100 ms, done within 20 ms. Fresh enough from 120 ms on.
    let fresh = |age: u64| {
        let writer = output(cycle(comp("/lidar"), 100, 20), "/scan");
        let reader = aged(input(cycle(comp("/ctrl"), 10, 5), "/scan"), "/scan", age);
        setup(vec![writer, reader])
    };
    for age in [0, 50, 99] {
        let e = errors(&fresh(age));
        assert_eq!(e.len(), 1, "{age}: {e:#?}");
        assert!(
            e[0].contains("/ctrl reads /scan with max_age")
                && e[0].contains("/lidar writes it every 100ms, so it is often older"),
            "{e:?}"
        );
    }
    for age in [100, 119] {
        assert!(errors(&fresh(age)).is_empty());
        let w = warnings(&fresh(age));
        assert_eq!(w.len(), 1, "{age}: {w:#?}");
        assert!(w[0].contains("/lidar writes it every 100ms, up to 120ms old when it runs late"), "{w:?}");
    }
    for age in [120, 121, 10_000] {
        assert!(check(&fresh(age)).is_empty(), "{age}");
    }
    // Several cycles: often older only below the fastest; late up to the slowest.
    let writer = cycle(cycle(output(comp("/w"), "/x"), 100, 10), 20, 5);
    let reader = |age| aged(input(comp("/r"), "/x"), "/x", age);
    assert_eq!(errors(&setup(vec![writer.clone(), reader(19)])).len(), 1);
    assert_eq!(warnings(&setup(vec![writer.clone(), reader(50)])).len(), 1);
    assert!(check(&setup(vec![writer, reader(110)])).is_empty());
    // A writer without cycles, or from outside: nothing to check against.
    assert!(check(&setup(vec![output(comp("/w"), "/x"), reader(1)])).is_empty());
    let mut s = setup(vec![reader(1)]);
    s.external = vec!["/x".into()];
    assert!(check(&s).is_empty());
    // Where ages are not known (a running system), not checked.
    let mut s = fresh(1);
    s.ages_known = false;
    assert!(check(&s).is_empty());
    // Every writer of a multi topic is checked.
    let mut s = setup(vec![
        output(cycle(comp("/a"), 10, 10), "/x"),
        output(cycle(comp("/b"), 1000, 10), "/x"),
        aged(input(comp("/r"), "/x"), "/x", 50),
    ]);
    s.multi = vec!["/x".into()];
    let e = errors(&s);
    assert_eq!(e.len(), 1, "{e:#?}");
    assert!(e[0].contains("/b writes it every 1s"));
}

// Verifies CK-22.
#[test]
fn freshness_is_judged_by_the_activity_that_writes_the_output() {
    // A component with a fast activity and a slow one; the slow one owns /plan (D-87). A
    // reader of /plan that wants it at most 50 ms old is wrong, whatever the fast one does.
    let mut writer = cycle(cycle(output(comp("/robot"), "/plan"), 10, 10), 500, 100);
    let plan = Own { direction: Direction::Output, name: "/plan".into() };
    writer.cycles[1].contract.identity.activity = Some("plan".into());
    writer.cycles[1].contract.own(plan.clone());
    let reader = aged(input(comp("/ctrl"), "/plan"), "/plan", 50);
    let e = errors(&setup(vec![writer.clone(), reader.clone()]));
    assert_eq!(e.len(), 1, "{e:#?}");
    assert!(e[0].contains("/robot writes it every 500ms, so it is often older"), "{e:?}");
    // Owned by the fast one instead: fresh enough.
    writer.cycles[1].contract.owns.clear();
    writer.cycles[0].contract.own(plan);
    assert!(check(&setup(vec![writer, reader])).is_empty());
}

// Verifies CK-30.
#[test]
fn loops_without_a_cycle_are_said_and_those_with_one_are_not() {
    // Two components that answer each other at once.
    let ping = input(output(comp("/ping"), "/a"), "/b");
    let pong = input(output(comp("/pong"), "/b"), "/a");
    let w = warnings(&setup(vec![pong.clone(), ping.clone()]));
    assert_eq!(w, ["/ping, /pong feed each other without a cycle: each value may set off the next without end"]);
    // One that reads what it writes.
    let echo = input(output(comp("/echo"), "/e"), "/e");
    assert_eq!(warnings(&setup(vec![echo])).len(), 1);
    // A cycle on the way: a period between two turns.
    let pong_cycled = cycle(pong, 10, 10);
    assert!(check(&setup(vec![ping.clone(), pong_cycled])).is_empty());
    // Three in a row and one more aside.
    let cs = vec![
        input(output(comp("/x"), "/1"), "/3"),
        input(output(comp("/y"), "/2"), "/1"),
        input(output(comp("/z"), "/3"), "/2"),
        input(comp("/aside"), "/1"),
    ];
    assert_eq!(
        warnings(&setup(cs)),
        ["/x, /y, /z feed each other without a cycle: each value may set off the next without end"]
    );
    // A long line is no loop.
    let line: Vec<Component> =
        (0..200).map(|i| input(output(comp(&format!("/n{i}")), &format!("/t{}", i + 1)), &format!("/t{i}"))).collect();
    let mut s = setup(line);
    s.external = vec!["/t0".into()];
    assert!(check(&s).is_empty());
}

// A cycle in real time on processor `cpu`, its step at most `budget` long: its response is
// proven.
fn proven(mut c: Component, budget_ms: u64, cpu: usize) -> Component {
    let y = c.cycles.last_mut().unwrap();
    realtime(y);
    y.contract.budget = Some(MS(budget_ms));
    y.contract.executor.cpus = vec![cpu];
    c
}

// Verifies CK-31, CK-33.
#[test]
fn chains_are_bounded_by_the_period_and_proven_response_of_each_component() {
    let cs = vec![
        output(cycle(comp("/lidar"), 100, 20), "/scan"),
        output(input(proven(cycle(comp("/filter"), 50, 10), 2, 0), "/scan"), "/clean"),
        output(input(proven(cycle(comp("/ctrl"), 10, 5), 1, 1), "/clean"), "/cmd_vel"),
        output(input(comp("/events"), "/clean"), "/ev"),
    ];
    let with_chains = |chains: Vec<Chain>| Setup { chains, ..setup(cs.clone()) };
    // 50+2 and 10+1: 63 ms at most.
    let ok = check(&with_chains(vec![chain("main", &["/scan", "/filter", "/clean", "/ctrl", "/cmd_vel"], 63)]));
    assert!(
        texts(&ok, Level::Note).contains(
            &"chain main (/scan → /filter → /clean → /ctrl → /cmd_vel): at most 63ms (limit 63ms)".to_string()
        ),
        "{ok:#?}"
    );
    assert!(texts(&ok, Level::Error).is_empty());
    let e = errors(&with_chains(vec![chain("main", &["/scan", "/filter", "/clean", "/ctrl", "/cmd_vel"], 62)]));
    assert_eq!(
        e,
        ["chain main (/scan → /filter → /clean → /ctrl → /cmd_vel): at most 63ms (limit 62ms): \
          /filter 50ms period + 2ms response, /ctrl 10ms period + 1ms response"]
    );
    // Without real time a response is not proven: the deadline is a hypothesis, never a bound.
    let plain = vec![
        output(cycle(comp("/lidar"), 100, 20), "/scan"),
        output(input(cycle(comp("/filter"), 50, 10), "/scan"), "/clean"),
    ];
    let e = errors(&Setup { chains: vec![chain("p", &["/scan", "/filter", "/clean"], 1000)], ..setup(plain) });
    assert_eq!(
        e,
        ["chain p (/scan → /filter → /clean): not proven: if /filter ends within its deadline 10ms (not real time: its \
          response is not analysed), it is at most 60ms (limit 1s)"]
    );
    // Every problem of a chain at once, in one line.
    let e = errors(&with_chains(vec![chain("bad", &["/scan", "/ctrl", "/x", "/ghost", "/y", "/events", "/ev"], 1000)]));
    assert_eq!(e.len(), 1, "{e:#?}");
    for part in [
        "/ctrl does not read /scan",
        "/ctrl does not write /x",
        "/ghost is not a component here",
        "/events does not read /y",
        "/events has no cycle: its time cannot be bounded",
    ] {
        assert!(e[0].contains(part), "{part}: {}", e[0]);
    }
    // Python in a chain.
    let mut py = cs.clone();
    py[1].program = Some("python3.12".into());
    let s = Setup { chains: vec![chain("p", &["/scan", "/filter", "/clean"], 1000)], ..setup(py) };
    let e = errors(&s);
    assert_eq!(e.len(), 1);
    assert!(e[0].contains("/filter runs in Python (python3.12): its time is not bounded"), "{}", e[0]);
    // And TypeScript, in Node: its program is node.
    for (program, said) in [("node", true), ("node22", true), ("nodejs_bridge", false), ("noded", false)] {
        let mut ts = cs.clone();
        ts[1].program = Some(program.into());
        let e = errors(&Setup { chains: vec![chain("p", &["/scan", "/filter", "/clean"], 1000)], ..setup(ts) });
        assert_eq!(e.iter().any(|e| e.contains("/filter runs in Node")), said, "{program}: {e:?}");
    }
    // The cycle that owns the output is the one in the chain (I13); among several that own
    // nothing, which one writes it is not said.
    let mut two = cycle(cycle(output(input(comp("/c"), "/a"), "/b"), 10, 1), 100, 50);
    two.cycles[1].contract.identity.activity = Some("slow".into());
    let s = Setup { chains: vec![chain("t", &["/a", "/c", "/b"], 150)], ..setup(vec![two.clone()]) };
    let said = "chain t (/a → /c → /b): which cycle of /c writes /b is not said (outputs() of its activity)";
    assert!(errors(&s).contains(&said.to_string()), "{:#?}", errors(&s));
    two.cycles[1].contract.own(Own { direction: Direction::Output, name: "/b".into() });
    two = proven(two, 5, 0);
    let s = Setup { chains: vec![chain("t", &["/a", "/c", "/b"], 150)], ..setup(vec![two]) };
    let n = texts(&check(&s), Level::Note);
    assert!(n.contains(&"chain t (/a → /c → /b): at most 105ms (limit 150ms)".to_string()), "{n:#?}");
}

// Verifies CK-12, CK-24, CK-27.
#[test]
fn the_same_component_twice_and_names_of_the_file_that_nothing_uses() {
    let mut twice = comp("/a");
    twice.from = "process two".into();
    let e = errors(&setup(vec![comp("/a"), twice]));
    assert_eq!(e, ["/a is there 2 times (test, process two): node names must be unique"]);
    let mut s = setup(talker_relay_listener());
    s.external = vec!["/scna".into(), "/chat*".into()];
    s.multi = vec!["/nothing".into(), "/relay".into()];
    let w = warnings(&s);
    assert_eq!(w, ["external: nothing here reads or calls /scna", "multi: nothing here writes /nothing"]);
}

// Verifies CK-15, CK-27.
#[test]
fn the_report_says_errors_first_and_counts_them() {
    let s = Setup {
        chains: vec![chain("c", &["/chatter", "/relay", "/relay"], 2000)],
        multi: vec!["/none".into()],
        ..setup(vec![
            input(comp("/l"), "/scna"),
            output(
                aged(input(proven(cycle(comp("/relay"), 500, 500), 500, 0), "/chatter"), "/chatter", 2500),
                "/relay",
            ),
            output(comp("/t"), "/chatter"),
        ])
    };
    // Written fixed: no advice for the real-time reader.
    let mut s = s;
    port(&mut s.components[2], "outputs", "/chatter").fixed = true;
    let found = check(&s);
    let levels: Vec<Level> = found.iter().map(|f| f.level).collect();
    assert_eq!(levels, [Level::Error, Level::Warning, Level::Note, Level::Note, Level::Note]);
    let (text, n) = report("crom check: 3 components in 3 processes", &found);
    assert_eq!(n, 1);
    assert_eq!(
        text,
        "crom check: 3 components in 3 processes\n\
         \x20 ! /l reads /scna (t/msg/Text): nobody writes it, and it is not external\n\
         \x20 ~ multi: nothing here writes /none\n\
         \x20   this computer: the jitter of activations and the cost of a switch are not declared: the response \
         times leave them out (timing: in the file)\n\
         \x20   processor 0 of this computer: 1 real-time activity, utilization 1.00\n\
         \x20     /relay  C 500ms (budget), T 500ms, D 500ms: R 500ms\n\
         \x20   chain c (/chatter → /relay → /relay): at most 1s (limit 2s)\n\
         1 error, 1 warning\n"
    );
    let two = [
        Finding { level: Level::Error, text: "a".into(), demanded: false },
        Finding { level: Level::Error, text: "b".into(), demanded: false },
    ];
    assert!(report("h", &two).0.ends_with("\n2 errors, 0 warnings\n"));
}

// Verifies CK-28, CK-29.
#[test]
fn a_daemon_in_real_time_above_the_network_or_a_component_is_said() {
    let rt = |mut c: Component, machine: &str| {
        realtime(&mut c.cycles[0]);
        c.machine = Some(machine.into());
        c
    };
    // 1 ms is priority 80, 10 ms is 70, 100 ms is 60.
    let cs = vec![
        rt(cycle(comp("/fast"), 1, 1), "robot"),
        rt(cycle(comp("/mid"), 10, 10), "robot"),
        rt(cycle(comp("/slow"), 100, 100), "robot"),
        rt(cycle(comp("/elsewhere"), 100, 100), "laptop"),
        Component { machine: Some("robot".into()), ..cycle(comp("/plain"), 100, 100) },
    ];
    let with = |machine: &str, p: u32| Setup { cromd_realtime: vec![(machine.into(), p)], ..setup(cs.clone()) };
    // What is said of the daemon (that of the budgets is tested in timing.rs).
    let warnings = |s: &Setup| -> Vec<String> { warnings(s).into_iter().filter(|w| w.starts_with("cromd")).collect() };
    let w = warnings(&with("robot", 70));
    assert_eq!(w.len(), 2, "{w:#?}");
    one(
        &w,
        "cromd of robot runs at realtime 70, at or above the threads of the network interrupts (50 under PREEMPT_RT)",
    );
    one(&w, "cromd of robot runs at realtime 70, at or above /mid (70, by its 10ms deadline), /slow (60, by its 100ms deadline)");
    // Below everything and below the interrupts: nothing to say.
    assert!(warnings(&with("robot", 40)).is_empty());
    // Only the components of its machine count; those without real time, none.
    let w = warnings(&with("laptop", 45));
    assert!(w.is_empty(), "{w:#?}");
    let w = warnings(&with("laptop", 60));
    one(&w, "/elsewhere (60, by its 100ms deadline)");
    assert!(!w.iter().any(|t| t.contains("/plain") || t.contains("/slow")));
}

// ---------------------------------------------------------------- the system file

const BASE: &str = "system: s\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n";

#[test]
fn the_system_file_says_what_is_outside_what_is_multi_and_its_chains() {
    let text = format!(
        "{BASE}        describe: no\n      q:\n        run: y\n        describe: config/q.yaml\n      r:\n        run: z\n        describe: run\n\
         external: [/scan, /camera/*]\nmulti: /diagnostics\nchains:\n  scan_to_cmd:\n    path: [/scan, /controller, /cmd_vel]\n    max_latency: 30ms\n  long:\n    path: [/a, /b, /c, /d, /e]\n    max_latency: 1.5s\n"
    );
    let s = System::parse(&text).unwrap();
    assert_eq!(s.external, ["/scan", "/camera/*"]);
    assert_eq!(s.multi, ["/diagnostics"]);
    assert_eq!(
        s.chains,
        [
            chain("scan_to_cmd", &["/scan", "/controller", "/cmd_vel"], 30),
            chain("long", &["/a", "/b", "/c", "/d", "/e"], 1500)
        ]
    );
    let ps = &s.machines[0].processes;
    assert_eq!(ps[0].describe, Describe::No);
    assert_eq!(ps[1].describe, Describe::File("config/q.yaml".into()));
    assert_eq!(ps[2].describe, Describe::Run);
    // Nothing said: nothing outside, no chains, every process run.
    let s = System::parse(BASE).unwrap();
    assert!(s.external.is_empty() && s.multi.is_empty() && s.chains.is_empty());
    assert_eq!(s.machines[0].processes[0].describe, Describe::Run);
}

#[test]
fn every_mistake_in_the_new_keys_is_said() {
    let text = format!(
        "{BASE}external: [scan, /ok]\nmulti: [/a b]\nchains:\n  even:\n    path: [/a, /b]\n    max_latency: 1ms\n  \
         names:\n    path: [/a, b, /c]\n    max_latency: soon\n  missing:\n    max_latency: 1ms\n  \
         zero:\n    path: [/a, /b, /c]\n    max_latency: 0ms\n    colour: red\n  flat:\n    path: /a\n    max_latency: 1ms\n"
    );
    let e = System::parse(&text).unwrap_err().join("\n");
    for part in [
        "external: 'scan' is not a name from the root",
        "multi: '/a b' is not a name from the root",
        "chains.even.path: expected [topic, component, topic, ...]: it starts and ends with a topic",
        "chains.names.path: 'b' is not the full name of a component",
        "chains.names.max_latency: 'soon' is not a duration",
        "chains.missing: 'path' is missing",
        "chains.zero.max_latency: '0ms' is not a duration",
        "chains.zero: unknown key 'colour'",
        "chains.flat.path: expected [topic, component, topic, ...]",
    ] {
        assert!(e.contains(part), "{part:?} not in:\n{e}");
    }
    let e = System::parse(&format!("{BASE}chains: [/a, /b]\n")).unwrap_err().join("\n");
    assert!(e.contains("chains: expected chains by name"), "{e}");
}

// ---------------------------------------------------------------- asking processes

fn system(processes: &str) -> System {
    System::parse(&system_text(processes)).unwrap()
}

// A process whose command is a script of the workspace (a run line is one command, as
// deploy runs it).
fn script(ws: &Path, name: &str, body: &str) -> String {
    let path = ws.join(format!("{name}.sh"));
    executable::write_executable(&path, &format!("#!/bin/bash\n{body}\n"));
    format!("      {name}:\n        run: ./{name}.sh\n")
}

// What a CROM program does when asked: its description, in the directory it is given.
fn answer(fqn: &str, topic: &str) -> String {
    format!(
        "printf 'crom__describe:\\n  version: 1\\n{fqn}:\\n  crom:\\n    outputs:\\n      {topic}:\\n        type: t/msg/Text\\n' > \"${{CROM_DESCRIBE}}$$.yaml\""
    )
}

fn alive(pid: u32) -> bool {
    // A zombie is gone for our purposes.
    std::fs::read_to_string(format!("/proc/{pid}/stat")).is_ok_and(|s| !s.contains(") Z "))
}

#[test]
fn processes_are_asked_at_once_and_each_says_what_it_declares() {
    let ws = Dir::new("ws");
    std::fs::write(ws.0.join("here.yaml"), "/from_file:\n  crom:\n    inputs:\n      /a:\n        type: t/msg/Text\n")
        .unwrap();
    let text = [
        script(&ws.0, "one", &answer("/one", "/one")),
        script(&ws.0, "two", &format!("{}\nsleep 1", answer("/two", "/two"))),
        // From the workspace.
        script(&ws.0, "slow", "sleep 1\ncat here.yaml > \"${CROM_DESCRIBE}1.yaml\""),
        // Several programs of one command, as a launch file starts them.
        script(
            &ws.0,
            "launch",
            "(sleep 1; printf '/l1:\\n  crom:\\n    cycle:\\n      rate: 1.0\\n' > \"${CROM_DESCRIBE}10.yaml\") &\n\
             (sleep 1; printf '/l2:\\n  crom:\\n    cycle:\\n      rate: 2.0\\n' > \"${CROM_DESCRIBE}11.yaml\") &\nwait",
        ),
    ]
    .concat();
    let started = Instant::now();
    let got = collect(&system(&text), &ws.0, Duration::from_secs(10)).unwrap();
    // All at once: about a second, not four.
    assert!(started.elapsed() < Duration::from_millis(2500), "{:?}", started.elapsed());
    assert!(got.findings.is_empty(), "{:#?}", got.findings);
    assert!(got.unknown.is_empty());
    assert_eq!(got.processes, 4);
    let mut names: Vec<(String, String)> = got.components.iter().map(|c| (c.fqn.clone(), c.from.clone())).collect();
    names.sort();
    assert_eq!(
        names,
        [
            ("/from_file", "process slow"),
            ("/l1", "process launch"),
            ("/l2", "process launch"),
            ("/one", "process one"),
            ("/two", "process two"),
        ]
        .map(|(a, b)| (a.to_string(), b.to_string()))
    );
}

// Verifies CK-2.
#[test]
fn a_process_that_says_nothing_or_fails_is_said_and_whatever_it_started_ends() {
    let ws = Dir::new("ws");
    let text = [
        "      quiet:\n        run: true\n".to_string(),
        script(&ws.0, "failing", "echo first >&2\necho 'cannot open /dev/ttyUSB0' >&2\nexit 3"),
        script(&ws.0, "hanging", "sleep 1000 &\necho $! >> pids\nsleep 1000"),
        "      missing:\n        run: no_such_program_here\n".to_string(),
        // A launch file: one program answers, another keeps running.
        script(&ws.0, "half", &format!("{}\nsleep 1000 &\necho $! >> pids\nwait", answer("/half", "/half"))),
        "      driver:\n        run: touch ran\n        describe: no\n".to_string(),
    ]
    .concat();
    let started = Instant::now();
    let got = collect(&system(&text), &ws.0, Duration::from_secs(2)).unwrap();
    let took = started.elapsed();
    assert!(took >= Duration::from_secs(2) && took < Duration::from_secs(4), "{took:?}");
    let said: Vec<String> = got.findings.iter().map(|f| format!("{:?} {}", f.level, f.text)).collect();
    assert_eq!(said.len(), 5, "{said:#?}");
    one(&said, "Warning process quiet: ended without saying what it declares: not a CROM program");
    one(
        &said,
        "Warning process failing: ended with code 3 before saying what it declares: first / cannot open /dev/ttyUSB0",
    );
    one(
        &said,
        "Warning process hanging: said nothing in 2 s: not a CROM program, or one that takes longer (--timeout)",
    );
    one(&said, "Warning process missing: ended with code 127");
    one(&said, "Warning process half: 1 program(s) described themselves; the rest said nothing in 2 s");
    let mut unknown = got.unknown.clone();
    unknown.sort();
    assert_eq!(unknown, ["driver", "failing", "half", "hanging", "missing", "quiet"]);
    assert_eq!(got.components.len(), 1);
    // describe: no is never run.
    assert!(!ws.0.join("ran").exists());
    // Nothing they started is left running.
    let pids: Vec<u32> =
        std::fs::read_to_string(ws.0.join("pids")).unwrap().lines().map(|l| l.parse().unwrap()).collect();
    assert_eq!(pids.len(), 2);
    for pid in pids {
        assert!(!alive(pid), "{pid} still runs");
    }
}

#[test]
fn a_process_describes_itself_with_its_variables_alone_on_the_network() {
    let ws = Dir::new("ws");
    let ws_path = std::fs::canonicalize(&ws.0).unwrap();
    let body = format!(
        "[ \"$GREETING\" = hello ] || exit 11\n[ \"$ROS_AUTOMATIC_DISCOVERY_RANGE\" = OFF ] || exit 12\n\
         [[ \"$ZENOH_CONFIG_OVERRIDE\" == *multicast/enabled=false* ]] || exit 13\n[ \"$(pwd)\" = \"{}\" ] || exit 14\n{}",
        ws_path.display(),
        answer("/ok", "/ok")
    );
    let text = format!("{}        env:\n          GREETING: hello\n", script(&ws_path, "env", &body));
    let got = collect(&system(&text), &ws_path, Duration::from_secs(5)).unwrap();
    assert!(got.findings.is_empty(), "{:#?}", got.findings);
    assert_eq!(got.components.len(), 1);
}

// Verifies CK-1.
#[test]
fn descriptions_from_files_and_bad_descriptions_are_errors_said_with_where() {
    let ws = Dir::new("ws");
    std::fs::create_dir_all(ws.0.join("config")).unwrap();
    std::fs::write(ws.0.join("config/good.yaml"), DESCRIBED).unwrap();
    std::fs::write(ws.0.join("config/bad.yaml"), "/x:\n  crom:\n    cycle:\n      rate: nope\n").unwrap();
    let text = [
        "      a:\n        run: x\n        describe: config/good.yaml\n".to_string(),
        "      b:\n        run: x\n        describe: config/bad.yaml\n".to_string(),
        "      c:\n        run: x\n        describe: config/none.yaml\n".to_string(),
        script(&ws.0, "d", "printf '/y:\\n  crom:\\n    colour: red\\n' > \"${CROM_DESCRIBE}1.yaml\""),
    ]
    .concat();
    let got = collect(&system(&text), &ws.0, Duration::from_secs(5)).unwrap();
    let said: Vec<String> = got.findings.iter().map(|f| format!("{:?} {}", f.level, f.text)).collect();
    assert_eq!(said.len(), 3, "{said:#?}");
    one(&said, "Error config/bad.yaml (process b): /x.crom.cycle.rate: 'nope' is not a rate");
    one(&said, "Error process c: cannot read ");
    one(&said, "Error process d: /y.crom.colour: unexpected 'colour'");
    assert_eq!(got.components.len(), 2);
    assert!(got.components.iter().all(|c| c.from == "config/good.yaml (process a)"));
    assert_eq!(got.unknown, ["c"]);
}

#[test]
fn a_process_that_said_it_already_is_not_asked() {
    let ws = Dir::new("given");
    let run = |system: &System, given: &[&str]| {
        let given: Vec<PathBuf> = given.iter().map(PathBuf::from).collect();
        crom_cli::check::check_system(Some(system), &ws.0.join("crom.system.yaml"), &given, Duration::from_secs(10))
    };
    let said = ws.0.join("said.yaml");
    std::fs::write(&said, "/me:\n  crom:\n    outputs:\n      /a:\n        type: t/msg/Text\n").unwrap();
    let said = said.display().to_string();
    let two = [script(&ws.0, "me", "touch asked; exit 3"), script(&ws.0, "other", &answer("/other", "/b"))].concat();
    let two = system(&two);

    let (text, errors) = run(&two, &[&format!("me={said}")]).unwrap();
    assert_eq!(errors, 0, "{text}");
    assert!(text.starts_with("crom check: 2 components in 2 processes\n"), "{text}");
    assert!(!ws.0.join("asked").exists(), "it was asked");
    // Not given, it is asked, and fails.
    let (text, _) = run(&two, &[]).unwrap();
    assert!(text.contains("process me"), "{text}");
    assert!(ws.0.join("asked").exists());
    // What cannot be: no such process, no system, a file that is not there.
    let e = run(&two, &[&format!("nobody={said}")]).unwrap_err();
    assert!(e.contains("no process of the system is called nobody"), "{e}");
    let alone = [PathBuf::from(format!("me={said}"))];
    let e = crom_cli::check::check_system(None, Path::new("x"), &alone, Duration::from_secs(1)).unwrap_err();
    assert!(e.contains("no system file"), "{e}");
    let (text, errors) = run(&two, &["me=/nowhere.yaml"]).unwrap();
    assert!(errors > 0 && text.contains("/nowhere.yaml"), "{text}");
    // A file whose name has an = is a file.
    let odd = ws.0.join("a=b.yaml");
    std::fs::copy(&said, &odd).unwrap();
    let (text, _) = run(&system(&script(&ws.0, "o", &answer("/o", "/b"))), &[&odd.display().to_string()]).unwrap();
    assert!(text.starts_with("crom check: 2 components in 1 process and 1 file"), "{text}");
}

#[test]
fn a_process_of_two_machines_is_given_with_its_machine() {
    let ws = Dir::new("given-two");
    let said = ws.0.join("said.yaml");
    std::fs::write(&said, "/me:\n  crom:\n    outputs:\n      /a:\n        type: t/msg/Text\n").unwrap();
    let machine = |m: &str| {
        format!("  {m}:\n    ssh: {m}\n    processes:\n      me:\n        run: ./no\n        describe: false\n")
    };
    let two = System::parse(&format!("system: s\nmachines:\n{}{}", machine("a"), machine("b"))).unwrap();
    let run = |given: String| {
        crom_cli::check::check_system(Some(&two), &ws.0.join("s.yaml"), &[given.into()], Duration::from_secs(1))
    };
    let e = run(format!("me={}", said.display())).unwrap_err();
    assert!(e.contains("say <machine>/me"), "{e}");
    let (text, errors) = run(format!("b/me={}", said.display())).unwrap();
    assert_eq!(errors, 0, "{text}");
    assert!(text.contains("not described: a/me"), "{text}");
}

#[test]
fn processes_of_several_machines_are_named_with_their_machine() {
    let text = "system: s\nmachines:\n  front:\n    ssh: f\n    processes:\n      p:\n        run: exit 1\n  back:\n    ssh: b\n    processes:\n      p:\n        run: exit 2\n";
    let ws = Dir::new("ws");
    let got = collect(&System::parse(text).unwrap(), &ws.0, Duration::from_secs(5)).unwrap();
    let mut unknown = got.unknown.clone();
    unknown.sort();
    assert_eq!(unknown, ["back/p", "front/p"]);
}

#[test]
fn ending_a_group_refuses_what_is_not_one_and_a_group_gone_is_fine() {
    assert!(crom_shm::shutdown::kill_group(0).is_err());
    assert!(crom_shm::shutdown::kill_group(1).is_err());
    assert!(crom_shm::shutdown::kill_group(u32::MAX).is_err());
    // A group nobody has: pid_max is below this.
    assert!(crom_shm::shutdown::kill_group(4_000_000).is_ok());
    assert!(crom_shm::shutdown::group_gone(4_000_000));
    assert!(!crom_shm::shutdown::group_gone(0) && !crom_shm::shutdown::group_gone(1));
    // A group of its own, alive, then killed and gone.
    use std::os::unix::process::CommandExt;
    let mut child = std::process::Command::new("sleep").arg("1000").process_group(0).spawn().unwrap();
    let pgid = child.id();
    assert!(!crom_shm::shutdown::group_gone(pgid));
    crom_shm::shutdown::kill_group(pgid).unwrap();
    let _ = child.wait();
    assert!(crom_shm::shutdown::group_gone(pgid));
}

// ---------------------------------------------------------------- real CROM programs

fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    s.insert("t/msg/Text", "string data").insert("t/msg/Other", "int32 n");
    s
}

fn component(name: &str) -> CromComponent<MemorySource> {
    let domain = Domain::with_dir(9, std::env::var("CROM_TEST_DOMAIN").unwrap()).unwrap();
    CromComponent::builder(name).domain(domain).interfaces(interfaces()).build().unwrap()
}

fn never<P>(_: &crom::Ctx<'_>, _: &mut P) -> Result<(), crom::Error> {
    panic!("a step ran")
}

// The programs, run by this same test binary: a lidar, and a controller whose contract
// on the age of the scan comes from a variable.
#[test]
fn program() {
    let Ok(which) = std::env::var(PROGRAM) else { return };
    match which.as_str() {
        "lidar" => {
            let mut c = component("lidar");
            let mut scan = c.connect_out_dyn("/scan", "t/msg/Text", Options::default()).unwrap();
            c.run(Schedule::hz(10.0).deadline(MS(20)), &mut scan, never).unwrap();
        }
        "controller" => {
            let mut c = component("controller");
            let mut scan = c.connect_in_dyn("/scan", "t/msg/Text", Options::default()).unwrap();
            let age: u64 = std::env::var("CROM_TEST_MAX_AGE").unwrap().parse().unwrap();
            scan.set_max_age(Some(MS(age)));
            let ty = std::env::var("CROM_TEST_CMD_TYPE").unwrap_or_else(|_| "t/msg/Text".into());
            // Written in real time: its largest size declared.
            let mut cmd = c.connect_out_dyn("/cmd_vel", &ty, Options { capacity: 256, ..Options::default() }).unwrap();
            // In real time on processor 0 with its budget: its response, in the chain, is proven.
            let schedule =
                Schedule::hz(100.0).deadline(MS(5)).budget(MS(5)).cpu(0).realtime(crom::Realtime::IfPermitted);
            c.run(schedule, (&mut scan, &mut cmd), never).unwrap();
        }
        "base" => {
            let mut c = component("base");
            let mut cmd = c.connect_in_dyn("/cmd_vel", "t/msg/Text", Options::default()).unwrap();
            c.run(Schedule::hz(50.0), &mut cmd, never).unwrap();
        }
        other => panic!("no program {other}"),
    }
}

fn crom_system(dir: &Path, max_age: u64, cmd_type: &str, limit: &str) -> PathBuf {
    let exe = std::env::current_exe().unwrap();
    let run = format!("{} --exact program --nocapture --test-threads 1 --quiet", exe.display());
    let domain = dir.join("domain");
    let process = |name: &str, extra: &str| {
        format!(
            "      {name}:\n        run: {run}\n        env:\n          {PROGRAM}: {name}\n          CROM_TEST_DOMAIN: {}\n{extra}",
            domain.display()
        )
    };
    let text = format!(
        "system: robot\nmachines:\n  robot:\n    ssh: localhost\n    processes:\n{}{}{}\
         chains:\n  scan_to_cmd:\n    path: [/scan, /controller, /cmd_vel]\n    max_latency: {limit}\n",
        process("lidar", ""),
        process(
            "controller",
            &format!("          CROM_TEST_MAX_AGE: \"{max_age}\"\n          CROM_TEST_CMD_TYPE: {cmd_type}\n")
        ),
        process("base", ""),
    );
    let file = dir.join("crom.system.yaml");
    std::fs::write(&file, text).unwrap();
    file
}

// Verifies CK-13, CK-22, CK-33.
#[test]
fn a_system_of_crom_programs_is_checked_from_what_they_declare() {
    let ws = Dir::new("real");
    let file = crom_system(&ws.0, 150, "t/msg/Text", "15ms");
    let system = crom_cli::deploy::load(&file).unwrap();
    let started = Instant::now();
    let (text, errors) = check_system(Some(&system), &file, &[], Duration::from_secs(20)).unwrap();
    assert!(started.elapsed() < Duration::from_secs(10), "{:?}", started.elapsed());
    assert_eq!(errors, 0, "{text}");
    assert_eq!(
        text,
        "crom check: 3 components in 3 processes\n\
         \x20 ~ /controller has a real-time cycle and reads /scan, which /lidar writes with memory that grows, \
         without help: a real-time read of it tries at most 16 times, and is busy (counted) when the writer \
         overtakes every try; declare the output fixed, or write it from a real-time cycle\n\
         \x20   robot: the jitter of activations and the cost of a switch are not declared: the response times leave \
         them out (timing: in the file)\n\
         \x20   processor 0 of robot: 1 real-time activity, utilization 0.50\n\
         \x20     /controller  C 5ms (budget), T 10ms, D 5ms: R 5ms\n\
         \x20   memory of robot: 18.2 KiB+ in the store (its /dev/shm is not known: shm: in the file); largest: \
         /scan 16.6 KiB and grows, /cmd_vel 1.6 KiB and grows\n\
         \x20   chain scan_to_cmd (/scan → /controller → /cmd_vel): at most 15ms (limit 15ms)\n\
         fine: 0 errors, 1 warning\n"
    );
    // Nothing of the real domain was touched.
    assert!(!ws.0.join("domain").exists() || std::fs::read_dir(ws.0.join("domain")).unwrap().next().is_none());

    // Too strict an age, another type, too short a chain: all said.
    let file = crom_system(&ws.0, 50, "t/msg/Other", "14ms");
    let system = crom_cli::deploy::load(&file).unwrap();
    let (text, errors) = check_system(Some(&system), &file, &[], Duration::from_secs(20)).unwrap();
    assert_eq!(errors, 3, "{text}");
    assert!(
        text.contains(
            "! /controller reads /scan with max_age 50ms: /lidar writes it every 100ms, so it is often older"
        ),
        "{text}"
    );
    assert!(text.contains("! /cmd_vel has 2 types: t/msg/Other (/controller), t/msg/Text (/base)"), "{text}");
    assert!(text.contains("! chain scan_to_cmd (/scan → /controller → /cmd_vel): at most 15ms (limit 14ms)"), "{text}");
    assert!(text.ends_with("3 errors, 1 warning\n"), "{text}");

    // The same from descriptions written before, without the system.
    let described = ws.0.join("lidar.yaml");
    std::fs::write(
        &described,
        "/lidar:\n  crom:\n    cycle:\n      rate: 10.0\n    outputs:\n      /scan:\n        type: t/msg/Text\n",
    )
    .unwrap();
    let reader = ws.0.join("reader.yaml");
    std::fs::write(
        &reader,
        "/r:\n  crom:\n    inputs:\n      /scan:\n        type: t/msg/Text\n        max_age: 10ms\n",
    )
    .unwrap();
    let (text, errors) = check_system(None, Path::new("x"), &[described, reader], Duration::from_secs(1)).unwrap();
    assert_eq!(errors, 1, "{text}");
    assert!(text.starts_with("crom check: 2 components in 2 files\n"), "{text}");
}

// ---------------------------------------------------------------- the command

#[test]
fn the_command_line_of_check() {
    assert_eq!(parse_args(&[]).unwrap(), Request::default());
    let r = parse_args(&["--file", "s.yaml", "--timeout", "2.5", "a.yaml", "b.yaml"]).unwrap();
    assert_eq!(r.file, Some(PathBuf::from("s.yaml")));
    assert_eq!(r.timeout, MS(2500));
    assert_eq!(r.descriptions, [PathBuf::from("a.yaml"), PathBuf::from("b.yaml")]);
    assert!(parse_args(&["--live"]).unwrap().live);
    for bad in [
        &["--file"][..],
        &["--timeout"],
        &["--timeout", "0"],
        &["--timeout", "-1"],
        &["--timeout", "x"],
        &["--timeout", "nan"],
        &["--timeout", "4000"],
        &["--bogus"],
        &["--live", "a.yaml"],
    ] {
        assert!(parse_args(bad).is_err(), "{bad:?}");
    }
    assert!(matches!(crom_cli::parse(&["check".to_string()]), Ok(crom_cli::Command::Check(_))));
}

// Verifies TL-2, CK-15.
#[test]
fn the_command_says_the_report_and_fails_on_errors() {
    let ws = Dir::new("cmd");
    let crom = env!("CARGO_BIN_EXE_crom");
    let run = |args: &[&str]| {
        std::process::Command::new(crom)
            .args(args)
            .current_dir(&ws.0)
            .env("CROM_SHM_DIR", ws.0.join("shm"))
            .output()
            .unwrap()
    };
    // Nothing to check.
    let out = run(&["check"]);
    assert_eq!(out.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&out.stderr).contains("no crom.system.yaml here, and no descriptions"));
    // A file that is not there, when named.
    let out = run(&["check", "--file", "none.yaml"]);
    assert_eq!(out.status.code(), Some(1));
    // A system that fits, and one that does not.
    std::fs::write(ws.0.join("crom.system.yaml"), system_text(&script(&ws.0, "one", &answer("/one", "/one")))).unwrap();
    let child = std::process::Command::new(crom)
        .arg("check")
        .current_dir(&ws.0)
        .stdout(std::process::Stdio::piped())
        .spawn()
        .unwrap();
    let pid = child.id();
    let out = child.wait_with_output().unwrap();
    assert!(out.status.success());
    assert_eq!(
        String::from_utf8_lossy(&out.stdout),
        "crom check: 1 component in 1 process\nfine: 0 errors, 0 warnings\n"
    );
    // Where the answers were written is gone with it.
    let left: Vec<_> = std::fs::read_dir(std::env::temp_dir())
        .unwrap()
        .flatten()
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .filter(|n| n.starts_with(&format!("crom-check-{pid}-")))
        .collect();
    assert!(left.is_empty(), "{left:?}");
    std::fs::write(ws.0.join("r.yaml"), "/r:\n  crom:\n    inputs:\n      /none:\n        type: t/msg/Text\n").unwrap();
    let out = run(&["check", "r.yaml"]);
    assert_eq!(out.status.code(), Some(1));
    let said = String::from_utf8_lossy(&out.stdout);
    assert!(said.starts_with("crom check: 2 components in 1 process and 1 file\n"), "{said}");
    assert!(said.contains("! /r reads /none (t/msg/Text): nobody writes it"), "{said}");
    assert!(String::from_utf8_lossy(&out.stderr).contains("crom: check: the system does not fit together"));
    // --live on a domain where nothing runs.
    let out = run(&["check", "--live"]);
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    assert!(String::from_utf8_lossy(&out.stdout).starts_with("crom check --live: 0 components running"));
}

fn system_text(processes: &str) -> String {
    format!("system: s\nmachines:\n  m:\n    ssh: h\n    processes:\n{processes}")
}

// ---------------------------------------------------------------- a running domain

// Verifies CK-15, CK-17.
#[test]
fn a_running_domain_is_checked_as_it_is() {
    let dir = Dir::new("live");
    let domain = Domain::with_dir(9, dir.0.join("shm")).unwrap();
    let make =
        |name: &str| CromComponent::builder(name).domain(domain.clone()).interfaces(interfaces()).build().unwrap();
    let mut a = make("teleop");
    let _a = a.connect_out_dyn("/cmd_vel", "t/msg/Text", Options::default()).unwrap();
    let mut b = make("controller");
    let _b = b.connect_out_dyn("/cmd_vel", "t/msg/Text", Options::default()).unwrap();
    let _b_in = b.connect_in_dyn("/scna", "t/msg/Text", Options::default()).unwrap();
    let mut c = make("base");
    let _c = c.connect_in_dyn("/cmd_vel", "t/msg/Text", Options::default()).unwrap();
    // crom itself, looking: not part of the system.
    let mut tool = make(&format!("crom_cli_{}", std::process::id()));
    let _t = tool.connect_in_dyn("/whatever", "t/msg/Text", Options::default()).unwrap();
    let view = crom_cli::View::take(&domain).unwrap();
    // A system file that declares neither.
    let bare = System::parse(BASE).unwrap();
    let (text, errors) = check_live(AroundLive::File(&bare), &view);
    assert_eq!(errors, 2, "{text}");
    assert!(text.starts_with("crom check --live: 3 components running (0 of them ROS 2 nodes)"), "{text}");
    assert!(text.contains("! /cmd_vel has 2 writers (/controller, /teleop)"), "{text}");
    assert!(text.contains("! /controller reads /scna (t/msg/Text): nobody writes it"), "{text}");
    assert!(!text.contains("/whatever"), "{text}");
    // What the system file says around it counts.
    let system = System::parse(&format!("{BASE}external: [/scna]\nmulti: [/cmd_vel]\n")).unwrap();
    let (text, errors) = check_live(AroundLive::File(&system), &view);
    assert_eq!(errors, 0, "{text}");
}

// Without a system file, a running system is checked without what external: and multi: would
// say: the report says so, and what depends on them is a warning, not an error. The seal of
// the domain, where there is one, says them.
// Verifies CK-79, CK-80.
#[test]
fn a_running_domain_without_its_system_file_is_checked_saying_so() {
    let dir = Dir::new("live-undeclared");
    let domain = Domain::with_dir(9, dir.0.join("shm")).unwrap();
    let make =
        |name: &str| CromComponent::builder(name).domain(domain.clone()).interfaces(interfaces()).build().unwrap();
    let (mut a, mut b) = (make("diagnoser"), make("maps"));
    let _a = a.connect_out_dyn("/diagnostics_of_nav", "t/msg/Text", Options::default()).unwrap();
    let _b = b.connect_out_dyn("/diagnostics_of_nav", "t/msg/Text", Options::default()).unwrap();
    let _b_in = b.connect_in_dyn("/incoming_map", "t/msg/Text", Options::default()).unwrap();
    let view = crom_cli::View::take(&domain).unwrap();
    let (text, errors) = check_live(AroundLive::Nothing, &view);
    assert_eq!(errors, 0, "{text}");
    assert!(
        text.contains("no system file here nor seal of the domain: what is external and multi is not known"),
        "{text}"
    );
    assert!(
        text.contains(
            "/diagnostics_of_nav has 2 writers (/diagnoser, /maps): no system file says whether that is meant"
        ),
        "{text}"
    );
    assert!(
        text.contains(
            "/maps reads /incoming_map (t/msg/Text): nobody writes it; no system file says whether it is external"
        ),
        "{text}"
    );
    // The seal says what the system file said.
    let seal = crom::sealed::Sealed {
        external: vec!["/incoming_map".into()],
        multi: vec!["/diagnostics_of_nav".into()],
        ..Default::default()
    };
    let (text, errors) = check_live(AroundLive::Seal(&seal), &view);
    assert_eq!(errors, 0, "{text}");
    assert!(text.contains("from the seal of the domain") && !text.contains("nobody writes"), "{text}");
    assert!(!text.contains("has 2 writers"), "{text}");
    // A seal that does not say them: errors, as a system file that does not.
    let (text, errors) = check_live(AroundLive::Seal(&crom::sealed::Sealed::default()), &view);
    assert_eq!(errors, 2, "{text}");
}

// Verifies CK-19.
// Verifies CK-78.
#[test]
fn a_real_time_reader_of_a_writer_whose_memory_grows_is_warned() {
    let realtime = |mut c: Component| {
        c = cycle(c, 10, 5);
        realtime(&mut c.cycles[0]);
        c
    };
    let said = "has a real-time cycle and reads /scan, which /driver writes with memory that grows";
    // An ordinary writer, an ordinary output: the real-time reader is told the bound of its
    // read, and what to do (D-177).
    let reader = realtime(input(comp("/control"), "/scan"));
    let writer = output(cycle(comp("/driver"), 100, 100), "/scan");
    let w = warnings(&setup(vec![reader.clone(), writer.clone()]));
    one(&w, said);
    one(
        &w,
        "a real-time read of it tries at most 16 times, and is busy (counted) when the writer overtakes every \
         try; declare the output fixed, or write it from a real-time cycle",
    );
    // Declared fixed, or written from a real-time cycle (fixed when it runs): nothing to say.
    let mut fixed = writer.clone();
    port(&mut fixed, "outputs", "/scan").fixed = true;
    assert!(!warnings(&setup(vec![reader.clone(), fixed.clone()])).iter().any(|t| t.contains("memory that grows")));
    let rt_writer = realtime(output(comp("/driver"), "/scan"));
    assert!(!warnings(&setup(vec![reader.clone(), rt_writer])).iter().any(|t| t.contains("memory that grows")));
    // An ordinary reader: nothing to say either.
    let ordinary = input(cycle(comp("/control"), 10, 10), "/scan");
    assert!(!warnings(&setup(vec![ordinary, writer.clone()])).iter().any(|t| t.contains("memory that grows")));
    // A cycle that requires real time is told the same: a warning, not an error (D-177).
    let mut required = reader.clone();
    required.cycles[0].contract = required.cycles[0].contract.clone().with_policy(Policy::Required);
    one(&warnings(&setup(vec![required.clone(), writer.clone()])), said);
    assert!(!errors(&setup(vec![required, writer.clone()])).iter().any(|t| t.contains("memory that grows")));
    // An input that asks for wait-free reads refuses it when its cycle starts: an error.
    let mut strict = reader.clone();
    port(&mut strict, "inputs", "/scan").wait_free = true;
    let e = errors(&setup(vec![strict.clone(), writer.clone()]));
    one(&e, "the input asks for wait-free reads (wait_free), so it refuses it when its cycle starts");
    // And a fixed writer helps it: nothing.
    assert!(!errors(&setup(vec![strict.clone(), fixed])).iter().any(|t| t.contains("memory that grows")));
    // A node of ROS 2 writes through the gateway, whose writers grow: told too.
    let mut ros2 = output(comp("/driver"), "/scan");
    ros2.ros2 = true;
    one(&warnings(&setup(vec![reader.clone(), ros2.clone()])), said);
    one(&errors(&setup(vec![strict, ros2])), "asks for wait-free reads");
    // Read from a description: `fixed: true` is the output's, `wait_free: true` the input's.
    let text = "/driver:\n  crom:\n    outputs:\n      /scan:\n        type: t/msg/Text\n        fixed: true\n";
    let read_back = read(text, "d.yaml").unwrap();
    assert!(read_back[0].ports["outputs"]["/scan"].fixed);
    assert!(read("/r:\n  crom:\n    inputs:\n      /scan:\n        type: t/msg/Text\n        fixed: true\n", "d.yaml")
        .is_err());
    let text = "/r:\n  crom:\n    inputs:\n      /scan:\n        type: t/msg/Text\n        wait_free: true\n";
    assert!(read(text, "d.yaml").unwrap()[0].ports["inputs"]["/scan"].wait_free);
    assert!(read(
        "/w:\n  crom:\n    outputs:\n      /scan:\n        type: t/msg/Text\n        wait_free: true\n",
        "d.yaml"
    )
    .is_err());
}

// ---------------------------------------------------------------- guarded states (D-98)

fn sharing(control_rt: bool, map_rt: bool, map_deadline: &str) -> String {
    format!(
        "\
crom__describe:
  version: 1
  crom: 0.0.1
  program: \"base\"
/base:
  crom:
    cycles:
      control:
        rate: 100.0
        deadline: 10ms
        realtime: {control_rt}
        shares: [costmap]
      map:
        rate: 5.0
        deadline: {map_deadline}
        realtime: {map_rt}
        shares: [costmap, other]
"
    )
}

fn guarded_warnings(text: &str) -> Vec<String> {
    let setup = Setup { components: read(text, "d.yaml").unwrap(), ..Setup::default() };
    // What is shared, not how long it is held (D-139, in timing.rs).
    check(&setup)
        .into_iter()
        .filter(|f| f.text.contains("guarded state") && !f.text.contains("declared most"))
        .map(|f| f.text)
        .collect()
}

// Verifies CK-10, CK-11.
#[test]
fn a_guarded_state_shared_by_real_time_and_not_is_warned_of() {
    let said = guarded_warnings(&sharing(true, false, "200ms"));
    assert_eq!(said.len(), 1, "{said:?}");
    assert!(
        said[0]
            .starts_with("guarded state 'costmap' is shared by /base:control in real time and by /base:map without it"),
        "{}",
        said[0]
    );
    // Both in real time, deadlines alike: nothing; one alone (other): nothing.
    assert!(guarded_warnings(&sharing(true, true, "50ms")).is_empty());
    assert!(guarded_warnings(&sharing(false, false, "200ms")).is_empty());
    // Both in real time, one deadline ten times the other: the short one waits for the long.
    let said = guarded_warnings(&sharing(true, true, "100ms"));
    assert_eq!(said.len(), 1, "{said:?}");
    assert!(said[0].contains("/base:control (deadline 10ms) and /base:map (deadline 100ms)"), "{}", said[0]);
    // A family is read back as it is said, quoted (D-150).
    let family = sharing(true, false, "200ms").replace("costmap", "\"state*\"");
    assert!(guarded_warnings(&family)[0].starts_with("guarded state 'state*' is shared by"), "{family}");
    // What is not a list is said.
    let bad = sharing(true, false, "200ms").replace("shares: [costmap]", "shares: costmap");
    let e = read(&bad, "d.yaml").unwrap_err();
    assert!(e.contains("shares: expected a list"), "{e}");
}

// Version 3 says what the transitions of a component hold in the thread that only drives its
// life cycle (8.9); version 2 knew no such key; a hold of zero is one that never holds it.
#[test]
fn a_description_says_what_the_transitions_of_a_component_hold() {
    let text = |version: u32| {
        format!(
            "crom__describe:\n  version: {version}\n/system_node:\n  crom:\n    cycles:\n      goals:\n        \
             period: 100ms\n        locks:\n          nav_state*: 0ns\n    transitions:\n      locks:\n        \
             nav_state*: 200us\n        board: unknown open\n"
        )
    };
    let found = read(&text(3), "d.yaml").unwrap();
    let c = &found[0];
    let locks: Vec<(&str, Option<Duration>, bool)> =
        c.transitions.iter().map(|l| (l.name.as_str(), l.max_hold, l.open)).collect();
    assert_eq!(locks, [("nav_state*", Some(Duration::from_micros(200)), false), ("board", None, true)]);
    assert_eq!(c.cycles[0].contract.locks[0].max_hold, Some(Duration::ZERO));
    let old = read(&text(2), "d.yaml").unwrap_err();
    assert!(old.contains("unexpected 'transitions'"), "{old}");
    for bad in ["      held:\n        g: 1ms\n", "      locks:\n        g: soon\n", "      locks: 3\n"] {
        let t = format!("crom__describe:\n  version: 3\n/a:\n  crom:\n    transitions:\n{bad}");
        assert!(read(&t, "d.yaml").is_err(), "{bad}");
    }
}
