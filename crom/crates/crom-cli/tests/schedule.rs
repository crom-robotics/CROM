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

//! `schedule:` of crom.system.yaml (D-49 (2)): read, checked against what the processes
//! declare, made into the table of each machine, and used to bound chains.

use crom::schedule::{Entry, Table};
use crom_cli::check::schedule::{parse, pick, show, Request};
use crom_cli::check::{check, Component, Cycle, Finding, Level, Port, Setup};
use crom_cli::deploy::system::{Activation, Chain, Order, ScheduleDecl, System};
use std::time::Duration;

fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

// A component with its activities: (name, period, deadline, the topics it writes).
fn comp(fqn: &str, machine: &str, activities: &[(Option<&str>, u64, u64, &[&str])]) -> Component {
    let mut c =
        Component { fqn: fqn.into(), from: "test".into(), machine: Some(machine.into()), ..Component::default() };
    for (name, period, deadline, owns) in activities {
        let mut contract = crom::contract::ExecutionContract::periodic(ms(*period));
        contract.deadline = Some(ms(*deadline));
        contract.identity.component = fqn.into();
        contract.identity.activity = name.map(str::to_string);
        for t in *owns {
            contract.own(crom::contract::Own { direction: crom::contract::Direction::Output, name: t.to_string() });
        }
        c.cycles.push(Cycle::of(contract));
        for t in *owns {
            c.ports
                .entry("outputs".into())
                .or_default()
                .insert(t.to_string(), Port { ros_type: "t/msg/T".into(), ..Port::default() });
        }
    }
    c
}

fn reads(mut c: Component, topic: &str) -> Component {
    c.ports
        .entry("inputs".into())
        .or_default()
        .insert(topic.into(), Port { ros_type: "t/msg/T".into(), ..Port::default() });
    c
}

fn order(name: &str, activities: &[&str], period: Option<u64>) -> Order {
    Order { name: name.into(), activities: activities.iter().map(|s| s.to_string()).collect(), period: period.map(ms) }
}

fn texts(findings: &[Finding], level: Level) -> Vec<String> {
    findings.iter().filter(|f| f.level == level).map(|f| f.text.clone()).collect()
}

// sensor → localizer:rt → controller:rt, all at 10 ms, on robot.
fn pipeline() -> Vec<Component> {
    vec![
        comp("/sensor", "robot", &[(None, 10, 2, &["/scan"])]),
        reads(
            comp("/localizer", "robot", &[(Some("rt"), 10, 3, &["/pose"]), (Some("slow"), 200, 50, &["/map_pose"])]),
            "/scan",
        ),
        reads(comp("/controller", "robot", &[(Some("rt"), 10, 4, &["/cmd_vel"])]), "/pose"),
    ]
}

fn with(decl: ScheduleDecl, chains: Vec<Chain>) -> Setup {
    Setup { components: pipeline(), ages_known: true, schedule: decl, chains, ..Setup::default() }
}

// The same, each activity of the chain in real time on a processor of its own with its deadline
// as its budget: their responses are proven (the deadlines, alone there).
fn with_rt(decl: ScheduleDecl, chains: Vec<Chain>) -> Setup {
    let mut s = with(decl, chains);
    for (cpu, c) in s.components.iter_mut().enumerate() {
        let y = &mut c.cycles[0];
        y.contract.budget = y.contract.deadline;
        y.contract.executor.cpus = vec![cpu];
        y.contract = y.contract.clone().with_policy(crom::contract::Policy::Try);
    }
    s
}

// An activation of the system file.
fn act(activity: &str, topic: &str, at_most: Option<Duration>) -> Activation {
    Activation { activity: activity.into(), topic: topic.into(), at_most }
}

#[test]
fn the_file_says_orders_and_activations_and_its_mistakes() {
    let base = "system: a\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n";
    let ok = format!(
        "{base}schedule:\n  control:\n    order: [/sensor, /localizer:rt, /controller:rt]\n    period: 10ms\n  \
         activation:\n    /planner: on /goals\n    /mapper:\n      on: /scan\n      at_most: 20\n"
    );
    let s = System::parse(&ok).unwrap();
    assert_eq!(s.schedule.orders, [order("control", &["/sensor", "/localizer:rt", "/controller:rt"], Some(10))]);
    assert_eq!(
        s.schedule.activation,
        [act("/planner", "/goals", None), act("/mapper", "/scan", Some(ms(50)))],
        "at_most: 20 times a second is a least gap of 50 ms"
    );
    assert_eq!(System::parse(base).unwrap().schedule, ScheduleDecl::default(), "nothing said, nothing scheduled");
    for (bad, says) in [
        ("schedule:\n  c:\n    order: [/a]\n", "one activity is no order"),
        ("schedule:\n  c:\n    order: [/a, b]\n", "'b' is not an activity"),
        ("schedule:\n  c:\n    order: [/a, /b:x-y]\n", "'/b:x-y' is not an activity"),
        ("schedule:\n  c:\n    order: [/a, /b]\n    period: soon\n", "'soon' is not a duration"),
        ("schedule:\n  c:\n    order: [/a, /b]\n  d:\n    order: [/b, /c]\n", "/b is scheduled twice"),
        ("schedule:\n  c:\n    order: [/a, /b]\n  activation:\n    /a: on /x\n", "/a is scheduled twice"),
        ("schedule:\n  activation:\n    /a: when /x\n", "expected on <topic>"),
        ("schedule:\n  activation:\n    /a: on x\n", "'x' is not the full name of a topic"),
        ("schedule:\n  activation:\n    /a:\n      on: /x\n      at_most: often\n", "'often' is not a rate in hertz"),
        ("schedule:\n  activation:\n    /a:\n      on: /x\n      at_most: 0\n", "'0' is not a rate in hertz"),
        ("schedule:\n  activation:\n    /a:\n      at_most: 20\n", "'on' is missing"),
        ("schedule:\n  activation:\n    /a:\n      on: /x\n      every: 20\n", "unknown key 'every'"),
        ("schedule:\n  c:\n    orders: [/a, /b]\n", "orders"),
        ("schedule: [a]\n", "expected orders by name"),
    ] {
        let e = System::parse(&format!("{base}{bad}")).unwrap_err();
        assert!(e.iter().any(|x| x.contains(says)), "{bad}: {e:#?}");
    }
}

#[test]
fn an_order_that_fits_becomes_a_table_with_offsets_from_the_deadlines() {
    let decl = ScheduleDecl {
        orders: vec![order("control", &["/sensor", "/localizer:rt", "/controller:rt"], None)],
        activation: vec![],
    };
    let s = with(decl.clone(), vec![]);
    let findings = check(&s);
    assert!(texts(&findings, Level::Error).is_empty(), "{findings:#?}");
    assert!(
        texts(&findings, Level::Note)
            .iter()
            .any(|n| n == "order control: every 10ms, /sensor 2ms → /localizer:rt 3ms → /controller:rt 4ms"),
        "{findings:#?}"
    );
    let (_, tables) = crom_cli::check::schedule::check(&decl, &s.components);
    let t = &tables["robot"];
    let offsets: Vec<(String, Duration)> = t
        .entries
        .iter()
        .map(|e| match e {
            Entry::Order { activity, offset, period, .. } => {
                assert_eq!(*period, ms(10));
                (activity.clone(), *offset)
            }
            other => panic!("{other:?}"),
        })
        .collect();
    assert_eq!(offsets, [("/sensor".into(), ms(0)), ("/localizer:rt".into(), ms(2)), ("/controller:rt".into(), ms(5))]);
    assert_eq!(pick(&tables, None).unwrap(), *t);
    assert_eq!(pick(&tables, Some("robot")).unwrap(), *t);
    assert!(pick(&tables, Some("laptop")).unwrap_err().contains("scheduled on: robot"));
    assert!(show(t).contains("/localizer:rt  order control #2, +2 ms"), "{}", show(t));
    assert!(show(&Table::default()).starts_with("no schedule"));
}

// Verifies CK-47, CK-48, CK-49, CK-50, CK-51.
#[test]
fn an_order_that_does_not_fit_is_said_with_its_figures() {
    let e = |decl: ScheduleDecl| texts(&check(&with(decl, vec![])), Level::Error);
    let one = |o: Order| ScheduleDecl { orders: vec![o], activation: vec![] };
    // Deadlines over the period.
    let x = e(one(order("c", &["/sensor", "/localizer:rt", "/controller:rt"], Some(8))));
    assert!(x.iter().any(|t| t.contains("the deadlines add up to 9ms and the period is 8ms")), "{x:#?}");
    // Two periods, none said.
    let x = e(one(order("c", &["/localizer:slow", "/controller:rt"], None)));
    assert!(x.iter().any(|t| t.contains("/localizer:slow runs every 200ms and /controller:rt every 10ms")), "{x:#?}");
    // An activity that is not there, saying which there are.
    let x = e(one(order("c", &["/localizer:fast", "/controller:rt"], None)));
    assert!(
        x.iter()
            .any(|t| t
                .contains("/localizer:fast is not an activity of /localizer (it has: /localizer:rt, /localizer:slow)")),
        "{x:#?}"
    );
    // One name for each cycle (D-174): `/c` is the component's own (its declared schedule),
    // never the only activity it has; the table is of the names the cycles run with.
    let x = e(one(order("c", &["/sensor", "/controller"], None)));
    assert!(
        x.iter().any(|t| t.contains("/controller is not an activity of /controller (it has: /controller:rt)")),
        "{x:#?}"
    );
    let x = e(one(order("c", &["/ghost", "/controller:rt"], None)));
    assert!(x.iter().any(|t| t.contains("/ghost is not a component here")), "{x:#?}");
    // Between machines: not an order.
    let mut s = with(one(order("c", &["/sensor", "/controller:rt"], None)), vec![]);
    s.components[0].machine = Some("lidar_box".into());
    let x = texts(&check(&s), Level::Error);
    assert!(x.iter().any(|t| t.contains("an order is of one machine") && t.contains("/sensor on lidar_box")), "{x:#?}");
    // A period said for all is imposed, and noted for those that declare another.
    let f = check(&with(one(order("c", &["/sensor", "/controller:rt"], Some(20))), vec![]));
    assert!(
        texts(&f, Level::Note).iter().any(|t| t.contains("/sensor declares 10ms, runs every 20ms in the order")),
        "{f:#?}"
    );
    // Against the flow: a warning, not an error.
    let w = texts(&check(&with(one(order("c", &["/controller:rt", "/localizer:rt"], None)), vec![])), Level::Warning);
    assert!(w.iter().any(|t| t.contains("/controller:rt reads /pose, written by /localizer:rt after it")), "{w:#?}");
}

// Verifies CK-52, CK-53.
// Verifies CK-67.
#[test]
fn activation_by_data_needs_the_topic_read_and_someone_who_writes_it() {
    let act = |a: &str, t: &str| ScheduleDecl { orders: vec![], activation: vec![act(a, t, None)] };
    let s = with(act("/controller:rt", "/pose"), vec![]);
    let f = check(&s);
    assert!(texts(&f, Level::Error).is_empty() && texts(&f, Level::Warning).is_empty(), "{f:#?}");
    let (_, tables) = crom_cli::check::schedule::check(&s.schedule, &s.components);
    assert_eq!(
        tables["robot"].of("/controller:rt"),
        Some(&Entry::On { activity: "/controller:rt".into(), topic: "/pose".into(), at_most: None })
    );
    let x = texts(&check(&with(act("/controller:rt", "/scan"), vec![])), Level::Error);
    assert!(x.iter().any(|t| t.contains("/controller does not read /scan: it would never run")), "{x:#?}");
    let mut s = with(act("/controller:rt", "/pose"), vec![]);
    s.components[1].ports.get_mut("outputs").unwrap().remove("/pose");
    let w = texts(&check(&s), Level::Warning);
    assert!(w.iter().any(|t| t.contains("nobody here writes /pose")), "{w:#?}");
    // An activity that is not there: said, with where.
    let e = texts(&check(&with(act("/nobody", "/pose"), vec![])), Level::Error);
    assert!(e.iter().any(|t| t.starts_with("activation of /nobody: ")), "{e:#?}");
}

// Verifies CK-33.
#[test]
fn a_chain_in_an_order_or_on_data_is_bounded_much_tighter() {
    let chain = Chain {
        name: "nav".into(),
        path: ["/scan", "/localizer", "/pose", "/controller", "/cmd_vel"].iter().map(|s| s.to_string()).collect(),
        max_latency: ms(20),
        network: None,
    };
    let notes = |decl: ScheduleDecl| texts(&check(&with_rt(decl, vec![chain.clone()])), Level::Note).join("\n");
    let errs = |decl: ScheduleDecl| texts(&check(&with_rt(decl, vec![chain.clone()])), Level::Error);
    // Unscheduled: (10 + 3) + (10 + 4) = 27 ms, over 20.
    assert!(
        errs(ScheduleDecl::default()).iter().any(|t| t.contains("at most 27ms (limit 20ms)")),
        "{:#?}",
        errs(ScheduleDecl::default())
    );
    // In order: the localizer at the end of the window of the sensor, which wrote /scan in
    // it (2 + 3), and the controller right after the localizer (4): 9 ms.
    let ordered = ScheduleDecl {
        orders: vec![order("c", &["/sensor", "/localizer:rt", "/controller:rt"], None)],
        activation: vec![],
    };
    assert!(notes(ordered.clone()).contains("at most 9ms (limit 20ms)"), "{}", notes(ordered.clone()));
    assert!(errs(ordered).is_empty());
    // A writer whose cycle owns nothing (a plain run): its component writes /scan, enough.
    let mut plain = with_rt(
        ScheduleDecl {
            orders: vec![order("c", &["/sensor", "/localizer:rt", "/controller:rt"], None)],
            activation: vec![],
        },
        vec![chain.clone()],
    );
    plain.components[0].cycles[0].contract.owns.clear();
    assert!(texts(&check(&plain), Level::Note).join("\n").contains("at most 9ms (limit 20ms)"), "{:#?}", check(&plain));
    // Without the sensor in the order the localizer waits for its own period: 13 + 4.
    let without_writer =
        ScheduleDecl { orders: vec![order("c", &["/localizer:rt", "/controller:rt"], None)], activation: vec![] };
    assert!(notes(without_writer).contains("at most 17ms (limit 20ms)"));
    // What the error says of each stage.
    let tight = Chain { max_latency: ms(5), ..chain.clone() };
    let said = texts(
        &check(&with_rt(
            ScheduleDecl {
                orders: vec![order("c", &["/sensor", "/localizer:rt", "/controller:rt"], None)],
                activation: vec![],
            },
            vec![tight],
        )),
        Level::Error,
    );
    assert!(
        said.iter().any(|t| t.contains("/localizer 3ms response after the writer of its input (2ms)")
            && t.contains("/controller 4ms response (scheduled after the stage before)")),
        "{said:#?}"
    );
    // On the data of the localizer: data may come at any time, so the response of the
    // controller is not proven (no least gap), and neither is the chain.
    let on = ScheduleDecl { orders: vec![], activation: vec![act("/controller:rt", "/pose", None)] };
    assert!(
        errs(on.clone())
            .iter()
            .any(|t| t
                .contains("not proven: if /controller ends within its deadline 4ms (activated on the data of /pose")),
        "{:#?}",
        errs(on)
    );
    // Out of order (the controller first): no help.
    let backwards =
        ScheduleDecl { orders: vec![order("c", &["/controller:rt", "/localizer:rt"], None)], activation: vec![] };
    assert!(errs(backwards).iter().any(|t| t.contains("at most 27ms")));
}

#[test]
fn the_arguments_of_schedule_read_right() {
    assert_eq!(parse(&[]).unwrap(), Request::Show);
    assert_eq!(parse(&["clear"]).unwrap(), Request::Clear);
    assert_eq!(
        parse(&["set", "sys.yaml", "--machine", "robot", "--timeout", "3"]).unwrap(),
        Request::Set { file: Some("sys.yaml".into()), machine: Some("robot".into()), timeout: ms(3000) }
    );
    assert_eq!(parse(&["set"]).unwrap(), Request::Set { file: None, machine: None, timeout: ms(10_000) });
    assert!(parse(&["set", "--machine"]).unwrap_err().contains("needs a value"));
    assert!(parse(&["set", "--timeout", "0"]).unwrap_err().contains("is not a duration from 1ns to 10min"));
    assert_eq!(
        parse(&["set", "--timeout", "1500ms"]).unwrap(),
        Request::Set { file: None, machine: None, timeout: ms(1500) }
    );
    assert!(parse(&["set", "a", "b"]).unwrap_err().contains("unexpected argument 'b'"));
    assert!(parse(&["now"]).unwrap_err().contains("schedule: expected set, clear, not 'now'"));
}

#[test]
fn a_release_carries_the_table_of_its_machine_and_its_processes_take_it() {
    let text = "system: a\nmachines:\n  robot:\n    ssh: h\n    processes:\n      p:\n        run: x\n";
    let mut system = System::parse(text).unwrap();
    let dir = std::env::temp_dir().join(format!("crom-release-schedule-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    // Nothing scheduled: no table in the release.
    let written = crom_cli::deploy::write_release_files(&system, "robot", &dir).unwrap();
    assert!(!written.iter().any(|p| p.ends_with("crom.schedule")));
    // Scheduled on this machine: its table, read back whole.
    let table = Table { entries: vec![Entry::On { activity: "/c".into(), topic: "/x".into(), at_most: None }] };
    system.tables.insert("robot".into(), table.clone());
    system.tables.insert(
        "other".into(),
        Table { entries: vec![Entry::On { activity: "/d".into(), topic: "/y".into(), at_most: None }] },
    );
    let written = crom_cli::deploy::write_release_files(&system, "robot", &dir).unwrap();
    let file = written.iter().find(|p| p.ends_with("crom.schedule")).expect("the table in the release");
    assert_eq!(Table::decode(&std::fs::read_to_string(file).unwrap()), Ok(table));
    // Every process of the release takes it, when it is there.
    let launcher = std::fs::read_to_string(dir.join("bin/p")).unwrap();
    assert!(
        launcher
            .contains("if [ -f \"$release/crom.schedule\" ]; then export CROM_SCHEDULE=\"$release/crom.schedule\"; fi"),
        "{launcher}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}
