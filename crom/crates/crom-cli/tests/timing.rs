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

//! Whether the real-time activities of a machine fit in its processors (D-99), with a verdict
//! per property by the model of design 11.6 (D-167).

use crom::contract::{ExecutionContract, Lock, Policy};
use crom_cli::check::timing::{analyse, response, tasks, OnData, Outcome, Rigor, Source, Task, Timing, Verdict};
use crom_cli::check::{check, Component, Cycle, Finding, Level, Port, Setup};
use crom_cli::deploy::system::{Activation, System};
use std::collections::{BTreeMap, VecDeque};
use std::time::Duration;

fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

fn us(n: u64) -> Duration {
    Duration::from_micros(n)
}

// A real-time activity (Try, no rigor): (activity, period, deadline, budget, processor).
struct A<'a>(&'a str, u64, u64, Option<u64>, Option<usize>);

// The contract of an activity of a component, as its description would say it.
fn contract(fqn: &str, activity: Option<&str>, period: u64, deadline: u64, policy: Policy) -> ExecutionContract {
    let mut k = ExecutionContract::periodic(ms(period));
    k.deadline = Some(ms(deadline));
    k = k.with_policy(policy);
    k.identity.component = fqn.into();
    k.identity.activity = activity.map(str::to_string);
    k
}

// One component per activity name before ':' (the main cycle without one), on `machine`,
// in process `p`.
fn components(activities: &[A<'_>], machine: &str) -> Vec<Component> {
    let mut out: Vec<Component> = Vec::new();
    for A(name, period, deadline, budget, cpu) in activities {
        let (fqn, cycle) = name.split_once(':').map_or((*name, None), |(f, c)| (f, Some(c)));
        let i = match out.iter().position(|c| c.fqn == fqn) {
            Some(i) => i,
            None => {
                out.push(Component { fqn: fqn.into(), from: "process p".into(), ..Component::default() });
                out.len() - 1
            }
        };
        let mut k = contract(fqn, cycle, *period, *deadline, Policy::Try);
        k.budget = budget.map(ms);
        k.executor.cpus = cpu.iter().copied().collect();
        out[i].cycles.push(Cycle::of(k));
    }
    out.into_iter().map(|c| c.placed(Some(machine), Some("p"))).collect()
}

fn setup(activities: &[A<'_>], cores: Option<u32>) -> Setup {
    let mut s = Setup { components: components(activities, "robot"), ages_known: true, ..Setup::default() };
    if let Some(n) = cores {
        s.machines.cores.insert("robot".into(), n);
    }
    s
}

fn cycle_of<'a>(s: &'a mut Setup, activity: &str) -> &'a mut Cycle {
    let (fqn, name) = activity.split_once(':').map_or((activity, None), |(f, n)| (f, Some(n)));
    let c = s.components.iter_mut().find(|c| c.fqn == fqn).unwrap();
    c.cycles.iter_mut().find(|y| y.name() == name).unwrap()
}

// Real time required: its properties are demanded.
fn required(s: &mut Setup, activity: &str) {
    cycle_of(s, activity).contract.executor.policy = Policy::Required;
}

fn texts(f: &[Finding], level: Level) -> Vec<String> {
    f.iter().filter(|f| f.level == level).map(|f| f.text.clone()).collect()
}

fn notes(s: &Setup) -> String {
    texts(&check(s), Level::Note).join("\n")
}

fn verdict(s: &Setup, subject: &str) -> (Verdict, String) {
    let p = analyse(&s.components, &s.machines, &BTreeMap::new(), &Rigor::default());
    let found = p.iter().find(|p| p.subject == subject && p.property == "response").unwrap_or_else(|| panic!("{p:#?}"));
    (found.verdict, found.text.clone())
}

// Verifies CK-57.
#[test]
fn the_classic_set_fits_with_the_response_times_of_the_books() {
    // C, T (= D): (3, 7), (3, 12), (5, 20): R = 3, 6, 20 (rate monotonic: the priorities
    // CROM derives from the deadlines order them the same way).
    let s = setup(
        &[A("/a", 7, 7, Some(3), Some(1)), A("/b", 12, 12, Some(3), Some(1)), A("/c", 20, 20, Some(5), Some(1))],
        Some(4),
    );
    let f = check(&s);
    assert!(texts(&f, Level::Error).is_empty() && texts(&f, Level::Warning).is_empty(), "{f:#?}");
    let n = notes(&s);
    assert!(n.contains("processor 1 of robot: 3 real-time activities, utilization 0.93"), "{n}");
    assert!(n.contains("/a  C 3ms (budget), T 7ms, D 7ms: R 3ms"), "{n}");
    assert!(n.contains("/b  C 3ms (budget), T 12ms, D 12ms: R 6ms"), "{n}");
    assert!(n.contains("/c  C 5ms (budget), T 20ms, D 20ms: R 20ms"), "{n}");
    assert_eq!(verdict(&s, "/c").0, Verdict::Pass);
    // The same set with a step of the last 1 ms longer: still under 1 of utilization, but it
    // can miss its deadline: FAIL. Advice when no rigor is declared, an error when it is.
    let mut s = setup(
        &[A("/a", 7, 7, Some(3), Some(1)), A("/b", 12, 12, Some(3), Some(1)), A("/c", 20, 20, Some(6), Some(1))],
        Some(4),
    );
    assert_eq!(verdict(&s, "/c").0, Verdict::Fail);
    let said = "/c on processor 1 of robot can miss its deadline of 20ms";
    assert!(texts(&check(&s), Level::Warning).iter().any(|t| t.starts_with(said)), "{:#?}", check(&s));
    required(&mut s, "/c");
    let f = check(&s);
    assert!(f.iter().any(|f| f.level == Level::Error && f.demanded && f.text.starts_with(said)), "{f:#?}");
}

#[test]
fn the_response_time_iterates_until_it_settles_or_passes_the_deadline() {
    let a = task("a", 1, 4, 80);
    let b = task("b", 2, 6, 70);
    assert_eq!(response(&a, &[&a, &b]), Outcome::Pass(ms(1)));
    assert_eq!(response(&b, &[&a, &b]), Outcome::Pass(ms(3)));
    // Equal priorities count each other (FIFO does not preempt, but the one first ends first).
    let c = task("c", 2, 6, 80);
    assert_eq!(response(&a, &[&a, &c]), Outcome::Pass(ms(3)));
    // A cost unknown above it: nothing can be said.
    let unknown = Task { cost: None, ..task("u", 1, 5, 90) };
    assert!(matches!(response(&b, &[&b, &unknown]), Outcome::Unknown(why) if why.contains("the cost of u")));
    // Too much: past the deadline.
    let heavy = task("h", 5, 6, 60);
    assert!(matches!(response(&heavy, &[&a, &b, &heavy]), Outcome::Fail(_)));
}

// Verifies CK-56.
#[test]
fn more_than_a_processor_can_do_is_said_with_the_numbers() {
    let mut s = setup(&[A("/a", 10, 10, Some(6), Some(2)), A("/b", 5, 5, Some(3), Some(2))], Some(4));
    let said = "processor 2 of robot: utilization 1.20 (more than 1): /a 6ms/10ms, /b 3ms/5ms";
    assert!(texts(&check(&s), Level::Warning).iter().any(|t| t == said), "{:#?}", check(&s));
    required(&mut s, "/a");
    assert!(texts(&check(&s), Level::Error).iter().any(|t| t == said), "{:#?}", check(&s));
}

// Verifies CK-54.
#[test]
fn a_processor_the_machine_does_not_have_is_an_error() {
    let s = setup(&[A("/a", 10, 10, Some(1), Some(4))], Some(4));
    let e = texts(&check(&s), Level::Error);
    assert!(e.iter().any(|t| t == "/a is tied to processor 4 of robot, which has 4 (0 to 3)"), "{e:#?}");
    // Not knowing how many it has, nothing is said of it.
    assert!(texts(&check(&setup(&[A("/a", 10, 10, Some(1), Some(4))], None)), Level::Error).is_empty());
}

// Verifies CK-55, CK-58, CK-59.
#[test]
fn without_budgets_or_processors_it_says_what_is_not_proven() {
    let w = texts(
        &check(&setup(&[A("/a", 10, 10, None, Some(0)), A("/b", 20, 20, None, Some(0))], Some(4))),
        Level::Warning,
    );
    for name in ["/a", "/b"] {
        let said =
            format!("{name} of robot: not proven: its cost is not known (Schedule::budget, budgets: in the file)");
        assert!(w.contains(&said), "{w:#?}");
    }
    // Costs known, nothing tied: not proven, whatever the utilization.
    let w = texts(&check(&setup(&[A("/a", 10, 10, Some(2), None)], Some(4))), Level::Warning);
    assert!(w.iter().any(|t| t.starts_with("/a of robot: not proven: not tied to one processor")), "{w:#?}");
    // Some tied, some not: the free one is not proven.
    let s = setup(&[A("/a", 10, 10, Some(2), Some(0)), A("/b", 10, 10, Some(2), None)], Some(4));
    assert_eq!(verdict(&s, "/b").0, Verdict::Unknown);
    // Not tied and more than the machine has.
    let w = texts(
        &check(&setup(&[A("/a", 10, 10, Some(9), None), A("/b", 10, 10, Some(9), None)], Some(1))),
        Level::Warning,
    );
    assert!(w.iter().any(|t| t == "robot: real-time utilization 1.80 with 1 processors: it does not fit"), "{w:#?}");
    // Nothing of real time, nothing said: not analysed.
    let mut s = setup(&[A("/a", 10, 10, None, None)], Some(4));
    cycle_of(&mut s, "/a").contract = contract("/a", None, 10, 10, Policy::Off);
    assert!(check(&s).is_empty(), "{:#?}", check(&s));
}

#[test]
fn equal_priorities_on_a_processor_are_noted() {
    let n = notes(&setup(&[A("/a", 10, 10, Some(1), Some(0)), A("/b", 10, 10, Some(1), Some(0))], Some(2)));
    assert!(n.contains("processor 0 of robot: /a, /b share priority 70"), "{n}");
}

#[test]
fn the_cost_comes_from_the_file_then_the_code_then_what_was_measured() {
    let mut s = setup(&[A("/a", 10, 10, Some(2), Some(0))], Some(2));
    cycle_of(&mut s, "/a").measured = Some(ms(1));
    assert!(notes(&s).contains("/a  C 2ms (budget)"), "{}", notes(&s));
    s.machines.budgets.insert("/a".into(), ms(3));
    assert!(notes(&s).contains("/a  C 3ms (file)"), "{}", notes(&s));
    s.machines.budgets.clear();
    cycle_of(&mut s, "/a").contract.budget = None;
    // What was measured is never a proof: its response is said, not proven.
    let n = notes(&s);
    assert!(n.contains("/a  C 1ms (measured), T 10ms, D 10ms: R 1ms (measured, not a guarantee)"), "{n}");
    assert_eq!(verdict(&s, "/a").0, Verdict::Unknown);
}

#[test]
fn a_chain_is_one_task_with_the_cost_of_all_its_steps_whatever_their_order() {
    let mut s = setup(&[A("/sensor", 10, 10, Some(1), Some(3)), A("/ctrl:rt", 20, 10, Some(2), Some(3))], Some(4));
    for c in &mut s.components {
        c.cycles[0].contract.chains = vec!["rt".into()];
    }
    let n = notes(&s);
    assert!(n.contains("processor 3 of robot: 1 real-time activity, utilization 0.30"), "{n}");
    assert!(n.contains("chain rt of p  C 3ms (budget), T 10ms, D 10ms: R 3ms"), "{n}");
    s.components.reverse();
    assert!(notes(&s).contains("chain rt of p  C 3ms (budget), T 10ms, D 10ms: R 3ms"), "{}", notes(&s));
}

// The schedule of the system activates it on a topic: data may come at any time, so its
// arrival has no least gap and its response is not proven (N02).
// Verifies CK-60.
#[test]
fn an_activity_activated_by_data_without_a_least_gap_is_not_proven() {
    let mut s = setup(&[A("/fast", 5, 5, Some(1), Some(0)), A("/planner", 1000, 50, Some(2), Some(0))], Some(2));
    s.components[0].ports.entry("outputs".into()).or_default().insert("/goal".into(), Port::default());
    s.schedule.activation.push(Activation { activity: "/planner".into(), topic: "/goal".into(), at_most: None });
    let w = texts(&check(&s), Level::Warning);
    assert!(w.iter().any(|t| t.starts_with("/planner of robot: not proven: activated on the data of /goal")), "{w:#?}");
    assert!(w.iter().any(|t| t.contains("with no at_most")), "{w:#?}");
}

// With at_most in the system file its activations have a least gap: analysed with its clock,
// both demands added, and its deadline, if its code gives none, is that gap.
#[test]
fn an_activity_activated_by_data_with_at_most_in_the_file_is_analysed() {
    // What the analysis is given of the file: its activations.
    let with_file = |s: &Setup| {
        let on: BTreeMap<String, OnData> = s
            .schedule
            .activation
            .iter()
            .map(|a| (a.activity.clone(), OnData { topic: a.topic.clone(), at_most: a.at_most }))
            .collect();
        let p = analyse(&s.components, &s.machines, &on, &Rigor::default());
        let found = p.into_iter().find(|p| p.subject == "/planner" && p.property == "response").unwrap();
        (found.verdict, found.text)
    };
    let mut s = setup(&[A("/fast", 5, 5, Some(1), Some(0)), A("/planner", 1000, 50, Some(2), Some(0))], Some(2));
    s.components[0].ports.entry("outputs".into()).or_default().insert("/goal".into(), Port::default());
    s.schedule.activation.push(Activation {
        activity: "/planner".into(),
        topic: "/goal".into(),
        at_most: Some(ms(50)),
    });
    let (said, text) = with_file(&s);
    assert_eq!(said, Verdict::Pass, "{text}");
    // Its code gives no deadline: the gap of the file is its deadline, and too often for what it
    // costs among the others it fails, a number and not a guess.
    s.schedule.activation[0].at_most = Some(ms(2));
    cycle_of(&mut s, "/planner").contract.deadline = None;
    let (said, text) = with_file(&s);
    assert_eq!(said, Verdict::Fail, "{text}");
    // Without at_most: unknown, and it says so.
    s.schedule.activation[0].at_most = None;
    let (said, text) = with_file(&s);
    assert_eq!(said, Verdict::Unknown);
    assert!(text.contains("neither at_most nor a deadline") || text.contains("no at_most"), "{text}");
}

// A sporadic real-time step with neither at_most nor a deadline: its deadline is not the look
// of its cycles (100 ms) but unknown, and the property says what is missing (D-167).
#[test]
fn a_sporadic_step_with_neither_at_most_nor_a_deadline_is_unknown_and_says_why() {
    let mut s = setup(&[A("/fast", 5, 5, Some(1), Some(0)), A("/planner", 1000, 50, Some(2), Some(0))], Some(2));
    let k = &mut cycle_of(&mut s, "/planner").contract;
    k.arrival = crom::contract::Arrival::Sporadic { min_gap: None, sources: vec![crom::contract::Source::Data] };
    k.deadline = None;
    let (said, text) = verdict(&s, "/planner");
    assert_eq!(said, Verdict::Unknown);
    assert!(text.contains("neither at_most nor a deadline"), "{text}");
    assert!(!text.contains("100ms"), "{text}");
}

// A mixed arrival adds both demands: a step of its clock and one for data may wait together.
#[test]
fn a_mixed_arrival_adds_the_demand_of_its_clock_and_of_what_wakes_it() {
    let mut s = setup(&[A("/a", 10, 10, Some(3), Some(0))], Some(1));
    let k = &mut cycle_of(&mut s, "/a").contract;
    k.wake_on(crom::contract::Source::Data);
    k.set_min_gap(Some(ms(10)));
    assert_eq!(verdict(&s, "/a"), (Verdict::Pass, "/a of robot: R 6ms".into()));
    assert!(notes(&s).contains("utilization 0.60"), "{}", notes(&s));
    // Without its least gap for data: unknown.
    cycle_of(&mut s, "/a").contract.set_min_gap(None);
    assert_eq!(verdict(&s, "/a").0, Verdict::Unknown);
}

// Verifies CK-61.
#[test]
fn a_process_above_its_activities_is_said() {
    let mut s = setup(&[A("/a", 10, 10, Some(1), Some(0))], Some(2));
    s.machines.processes.insert(("robot".into(), "p".into()), (vec![], Some(95)));
    let w = texts(&check(&s), Level::Warning);
    assert!(
        w.iter().any(|t| t.starts_with("process p of robot runs at realtime 95, above what its activities get")),
        "{w:#?}"
    );
    // The only processor its process may use is its own.
    let mut s = setup(&[A("/a", 10, 10, Some(1), None)], Some(2));
    s.machines.processes.insert(("robot".into(), "p".into()), (vec![1], None));
    assert!(notes(&s).contains("processor 1 of robot"), "{}", notes(&s));
}

// Its process is a field, never parsed from where it was learnt (I12): the same processor
// whatever `from` says.
#[test]
fn the_process_of_a_component_comes_from_its_identity_not_from_text() {
    for from in ["process p", "process robot/p", "p.yaml (process p)", "anything"] {
        let mut s = setup(&[A("/a", 10, 10, Some(1), None)], Some(4));
        s.components[0].from = from.into();
        s.machines.processes.insert(("robot".into(), "p".into()), (vec![3], None));
        let t = tasks(&s.components, &s.machines, &BTreeMap::new());
        assert_eq!(t[0].cpus, Some(vec![3]), "{from}");
    }
}

#[test]
fn the_file_says_budgets_cores_and_the_network_of_a_chain() {
    let base = "system: a\nmachines:\n  robot:\n    ssh: h\n    cores: 4\n    processes:\n      p:\n        run: x\n";
    let ok = format!(
        "{base}budgets:\n  /controller_node:rt: 2ms\n  /sensors: 500us\nchains:\n  c:\n    path: [/a, /b, /c]\n    \
         max_latency: 30ms\n    network: 2ms\n"
    );
    let s = System::parse(&ok).unwrap();
    assert_eq!(s.machines[0].cores, Some(4));
    assert_eq!(s.budgets.get("/controller_node:rt"), Some(&ms(2)));
    assert_eq!(s.budgets.get("/sensors"), Some(&us(500)));
    assert_eq!(s.chains[0].network, Some(ms(2)));
    for (bad, says) in [
        ("budgets:\n  controller: 2ms\n", "'controller' is not an activity"),
        ("budgets:\n  /a: soon\n", "'soon' is not a duration"),
        ("budgets:\n  /a: 0ms\n", "'0ms' is not a duration"),
        ("budgets: 2ms\n", "expected activities and durations"),
    ] {
        let e = System::parse(&format!("{base}{bad}")).unwrap_err();
        assert!(e.iter().any(|t| t.contains(says)), "{bad}: {e:?}");
    }
    let e = System::parse(&base.replace("cores: 4", "cores: 0")).unwrap_err();
    assert!(e.iter().any(|t| t.contains("cores")), "{e:?}");
}

// /sensor writes /scan, /localizer reads it and writes /pose: on `machines` (one each).
fn chain_setup(machines: [&str; 2], network: Option<u64>) -> Setup {
    let mut cs = components(&[A("/sensor", 10, 2, Some(1), Some(0))], machines[0]);
    cs.extend(components(&[A("/localizer", 10, 8, Some(3), Some(1))], machines[1]));
    let port = || Port { ros_type: "t/msg/T".into(), ..Port::default() };
    cs[0].ports.entry("outputs".into()).or_default().insert("/scan".into(), port());
    cs[1].ports.entry("inputs".into()).or_default().insert("/scan".into(), port());
    cs[1].ports.entry("outputs".into()).or_default().insert("/pose".into(), port());
    let chain = crom_cli::deploy::system::Chain {
        name: "nav".into(),
        path: ["/scan", "/localizer", "/pose"].iter().map(|s| s.to_string()).collect(),
        max_latency: ms(50),
        network: network.map(ms),
    };
    let mut s = Setup { components: cs, ages_known: true, chains: vec![chain], ..Setup::default() };
    for m in machines {
        s.machines.cores.insert(m.into(), 4);
    }
    s
}

// A chain is bounded by proven responses only; a deadline is a hypothesis, never a bound,
// and a chain declares rigor (RT-04).
// Verifies CK-33, CK-77.
#[test]
fn a_chain_is_bounded_by_proven_responses_and_says_its_hypotheses() {
    // The localizer alone on its processor: R = its 3 ms: 10 + 3.
    let n = notes(&chain_setup(["robot", "robot"], None));
    assert!(n.contains("chain nav (/scan → /localizer → /pose): at most 13ms (limit 50ms)"), "{n}");
    // Without a budget its response is not proven: its deadline is a hypothesis, and that is
    // an error (a chain declares rigor), never a bound.
    let mut s = chain_setup(["robot", "robot"], None);
    cycle_of(&mut s, "/localizer").contract.budget = None;
    let e = texts(&check(&s), Level::Error);
    let start = "chain nav (/scan → /localizer → /pose): not proven: if /localizer ends within its deadline 8ms (its \
                 cost is not known";
    assert!(e.iter().any(|t| t.starts_with(start) && t.ends_with("it is at most 18ms (limit 50ms)")), "{e:#?}");
    assert!(!notes(&s).contains("at most 18ms"), "{}", notes(&s));
    // Not in real time: its response is not analysed.
    let mut s = chain_setup(["robot", "robot"], None);
    cycle_of(&mut s, "/localizer").contract = contract("/localizer", None, 10, 8, Policy::Off);
    let e = texts(&check(&s), Level::Error);
    assert!(e.iter().any(|t| t.contains("not real time: its response is not analysed")), "{e:#?}");
}

// Verifies CK-32, CK-33.
#[test]
fn a_chain_from_one_machine_to_another_adds_its_network_or_is_not_proven() {
    let s = chain_setup(["robot", "laptop"], Some(4));
    assert!(notes(&s).contains("at most 17ms (limit 50ms)"), "{}", notes(&s));
    let e = texts(&check(&chain_setup(["robot", "laptop"], None)), Level::Error);
    let said = "not proven: if the network from robot to laptop adds nothing (network: in the chain)";
    assert!(e.iter().any(|t| t.contains(said)), "{e:#?}");
    // Too slow a network: the error says each part.
    let s = chain_setup(["robot", "laptop"], Some(45));
    let e = texts(&check(&s), Level::Error);
    assert!(
        e.iter().any(|t| t.contains(
            "at most 58ms (limit 50ms): network 45ms (robot → laptop), /localizer 10ms period + 3ms response"
        )),
        "{e:#?}"
    );
}

// /sensor → /scan → /localizer → /pose → /controller → /cmd, all at 20 ms on robot (their deadlines, 15 ms, fit), in an
// order; in processes of their own or all in one.
fn ordered_chain(one_process: bool) -> Setup {
    let mut cs = components(
        &[
            A("/sensor", 20, 2, Some(1), Some(0)),
            A("/localizer", 20, 8, Some(3), Some(1)),
            A("/controller", 20, 5, Some(2), Some(2)),
        ],
        "robot",
    );
    let port = || Port { ros_type: "t/msg/T".into(), ..Port::default() };
    for (i, (reads, writes)) in
        [(None, "/scan"), (Some("/scan"), "/pose"), (Some("/pose"), "/cmd")].into_iter().enumerate()
    {
        if let Some(r) = reads {
            cs[i].ports.entry("inputs".into()).or_default().insert(r.into(), port());
        }
        cs[i].ports.entry("outputs".into()).or_default().insert(writes.into(), port());
    }
    if !one_process {
        cs = cs.into_iter().enumerate().map(|(i, c)| c.placed(Some("robot"), Some(&format!("p{i}")))).collect();
    }
    let chain = crom_cli::deploy::system::Chain {
        name: "nav".into(),
        path: ["/scan", "/localizer", "/pose", "/controller", "/cmd"].iter().map(|s| s.to_string()).collect(),
        max_latency: ms(50),
        network: None,
    };
    let order = crom_cli::deploy::system::Order {
        name: "c".into(),
        activities: ["/sensor", "/localizer", "/controller"].iter().map(|s| s.to_string()).collect(),
        period: None,
    };
    let mut s = Setup { components: cs, ages_known: true, chains: vec![chain], ..Setup::default() };
    s.schedule.orders.push(order);
    s.machines.cores.insert("robot".into(), 4);
    s
}

#[test]
fn in_a_time_table_only_the_last_stage_counts_its_response_in_one_process_all_do() {
    // Processes apart: the localizer starts at its offset (the sensor's 2 ms deadline after
    // the sensor) and the controller at the localizer's 8 ms deadline, whatever they take:
    // proven, since every response is; only the controller's 2 ms response shortens it.
    let s = ordered_chain(false);
    assert!(
        notes(&s).contains("chain nav (/scan → /localizer → /pose → /controller → /cmd): at most 12ms"),
        "{}",
        notes(&s)
    );
    // One process: each starts as the one before ends: 1 + 3 + 2.
    let s = ordered_chain(true);
    assert!(
        notes(&s).contains("chain nav (/scan → /localizer → /pose → /controller → /cmd): at most 6ms"),
        "{}",
        notes(&s)
    );
    // Not ordered: a period and a response each: (20 + 3) + (20 + 2).
    let mut s = ordered_chain(false);
    s.schedule.orders.clear();
    assert!(notes(&s).contains("at most 45ms"), "{}", notes(&s));
}

// The guarded states an activity may hold, and the most each is held where its code says.
fn sharing(s: &mut Setup, activity: &str, locks: &[(&str, Option<u64>)]) {
    let y = cycle_of(s, activity);
    for (g, hold) in locks {
        y.contract.locks.push(Lock { name: (*g).into(), max_hold: hold.map(ms), per_step: None, open: false });
    }
}

// Blocking of a guarded state (D-139): the high one waits for the section of the low one,
// the low one waits for nothing below it.
// Verifies CK-72.
#[test]
fn a_guarded_state_shared_with_less_priority_blocks_for_its_longest_section() {
    let mut s = setup(&[A("/h", 10, 10, Some(2), Some(1)), A("/l", 50, 50, Some(10), Some(1))], Some(2));
    sharing(&mut s, "/h", &[("g", Some(3))]);
    sharing(&mut s, "/l", &[("g", Some(3))]);
    let n = notes(&s);
    assert!(n.contains("/h  C 2ms (budget), T 10ms, D 10ms, B 3ms: R 5ms"), "{n}");
    assert!(n.contains("/l  C 10ms (budget), T 50ms, D 50ms: R 14ms"), "{n}");
    // A section longer than what is left of the deadline: it can miss it.
    let mut s = setup(&[A("/h", 10, 10, Some(2), Some(1)), A("/l", 50, 50, Some(10), Some(1))], Some(2));
    sharing(&mut s, "/h", &[("g", Some(9))]);
    sharing(&mut s, "/l", &[("g", Some(9))]);
    assert_eq!(verdict(&s, "/h").0, Verdict::Fail);
    assert!(notes(&s).contains("/h  C 2ms (budget), T 10ms, D 10ms, B 9ms: can miss its deadline"), "{}", notes(&s));
    // In another process, it is another state: no blocking.
    let mut s = setup(&[A("/h", 10, 10, Some(2), Some(1)), A("/l", 50, 50, Some(10), Some(1))], Some(2));
    s.components[1] = s.components[1].clone().placed(Some("robot"), Some("q"));
    sharing(&mut s, "/h", &[("g", Some(3))]);
    sharing(&mut s, "/l", &[("g", Some(3))]);
    assert!(notes(&s).contains("/h  C 2ms (budget), T 10ms, D 10ms: R 2ms"), "{}", notes(&s));
}

// One that does not use the state is blocked too when a holder of less priority is raised
// above it (push-through); at most once per state, and once per task below: the smaller.
// Verifies CK-72.
#[test]
fn a_holder_raised_above_blocks_who_is_in_between_and_the_smaller_sum_counts() {
    let mut s = setup(
        &[A("/h", 10, 10, Some(1), Some(0)), A("/m", 20, 20, Some(1), Some(0)), A("/l", 100, 100, Some(5), Some(0))],
        Some(1),
    );
    sharing(&mut s, "/h", &[("g", Some(2))]);
    sharing(&mut s, "/l", &[("g", Some(2))]);
    let n = notes(&s);
    assert!(n.contains("/m  C 1ms (budget), T 20ms, D 20ms, B 2ms"), "{n}");
    // Two states held by one task below: once for it, its longest (4), not 3 + 4.
    let mut s = setup(&[A("/h", 10, 10, Some(1), Some(0)), A("/l", 100, 100, Some(5), Some(0))], Some(1));
    sharing(&mut s, "/h", &[("a", Some(3)), ("b", Some(4))]);
    sharing(&mut s, "/l", &[("a", Some(3)), ("b", Some(4))]);
    assert!(notes(&s).contains("/h  C 1ms (budget), T 10ms, D 10ms, B 4ms: R 5ms"), "{}", notes(&s));
    // Two tasks below, one state: once for the state, its longest section (3), not 2 + 3.
    let mut s = setup(
        &[
            A("/h", 10, 10, Some(1), Some(0)),
            A("/l1", 100, 100, Some(5), Some(0)),
            A("/l2", 200, 200, Some(5), Some(0)),
        ],
        Some(1),
    );
    sharing(&mut s, "/h", &[("g", Some(2))]);
    sharing(&mut s, "/l1", &[("g", Some(2))]);
    sharing(&mut s, "/l2", &[("g", Some(3))]);
    assert!(notes(&s).contains("/h  C 1ms (budget), T 10ms, D 10ms, B 3ms: R 4ms"), "{}", notes(&s));
}

// A family is any number of states (D-150): once per task below, each its longest section,
// and never once for all of them.
// Verifies CK-72.
#[test]
fn a_family_of_guarded_states_blocks_once_per_task_below() {
    let three = |g: &str| {
        let mut s = setup(
            &[
                A("/h", 10, 10, Some(1), Some(0)),
                A("/l1", 100, 100, Some(5), Some(0)),
                A("/l2", 200, 200, Some(5), Some(0)),
            ],
            Some(1),
        );
        for who in ["/h", "/l1", "/l2"] {
            sharing(&mut s, who, &[(g, Some(2))]);
        }
        notes(&s)
    };
    let (one, many) = (three("state"), three("state*"));
    assert!(one.contains("/h  C 1ms (budget), T 10ms, D 10ms, B 2ms: R 3ms"), "{one}");
    assert!(many.contains("/h  C 1ms (budget), T 10ms, D 10ms, B 4ms: R 5ms"), "{many}");
}

// A section without a declared most: what waits for it is not proven; the file declares it.
// Verifies CK-73.
#[test]
fn a_section_without_a_declared_most_is_not_proven_and_the_file_declares_it() {
    let mut s = setup(&[A("/h", 10, 10, Some(2), Some(1)), A("/l", 50, 50, Some(10), Some(1))], Some(2));
    sharing(&mut s, "/h", &[("costmap", None)]);
    sharing(&mut s, "/l", &[("costmap", None)]);
    let w = texts(&check(&s), Level::Warning);
    let said = "/h of robot: not proven: how long /l holds 'costmap' is not declared (max_hold in its code, or \
                sections: in the file)";
    assert!(w.iter().any(|t| t == said), "{w:#?}");
    assert!(notes(&s).contains("/h  C 2ms (budget), T 10ms, D 10ms: not proven"), "{}", notes(&s));
    // Demanded, an error.
    required(&mut s, "/h");
    assert!(texts(&check(&s), Level::Error).iter().any(|t| t == said));
    // The file declares it, and wins over the code.
    s.machines.sections.insert("costmap".into(), us(500));
    let n = notes(&s);
    assert!(n.contains("/h  C 2ms (budget), T 10ms, D 10ms, B 500us: R 2500us"), "{n}");
    assert!(check(&s).iter().all(|f| !f.text.contains("is not declared (max_hold")), "{:#?}", check(&s));
}

// Every holder counts, with real time or not (I11, RT-01): a planner without real time that
// holds `g` 3 ms blocks a control of 1 ms deadline; across processors, or with no declared
// users, it is outside the model.
// Verifies CK-76.
#[test]
fn a_holder_without_real_time_blocks_and_an_unknown_holder_is_not_proven() {
    let build = |planner_cpu: Option<usize>, hold: Option<u64>, open: bool| {
        let mut s = setup(&[A("/a:control", 1, 1, None, Some(0))], Some(2));
        cycle_of(&mut s, "/a:control").contract.budget = Some(us(100));
        let mut planner = contract("/a", Some("planner"), 100, 100, Policy::Off);
        planner.executor.cpus = planner_cpu.into_iter().collect();
        planner.locks.push(Lock { name: "g".into(), max_hold: hold.map(ms), per_step: None, open });
        planner.identity.machine = Some("robot".into());
        planner.identity.process = Some("p".into());
        s.components[0].cycles.push(Cycle::of(planner));
        let y = cycle_of(&mut s, "/a:control");
        y.contract.locks.push(Lock { name: "g".into(), max_hold: Some(us(50)), per_step: None, open });
        s
    };
    // On its processor, 3 ms held: past the deadline of 1 ms.
    let (v, text) = verdict(&build(Some(0), Some(3), false), "/a:control");
    assert_eq!(v, Verdict::Fail, "{text}");
    // On any processor: outside the model.
    let (v, text) = verdict(&build(None, Some(3), false), "/a:control");
    assert!(v == Verdict::Unknown && text.contains("not all on its one processor"), "{text}");
    // Its section not declared.
    let (v, text) = verdict(&build(Some(0), None, false), "/a:control");
    assert!(v == Verdict::Unknown && text.contains("how long /a:planner holds 'g'"), "{text}");
    // Nobody declared for it: any thread may hold it.
    let (v, text) = verdict(&build(Some(0), Some(3), true), "/a:control");
    assert!(v == Verdict::Unknown && text.contains("no declared users"), "{text}");
}

// Merging the steps of a chain is a union (I02): every order of the holds gives one verdict,
// the longest hold counts and unknown dominates.
#[test]
fn the_order_of_the_steps_of_a_chain_never_changes_a_verdict() {
    let of = |holds: [Option<u64>; 2]| {
        let mut s = setup(
            &[
                A("/h", 5, 5, Some(2), Some(0)),
                A("/s1:rt", 50, 50, Some(10), Some(0)),
                A("/s2:rt", 50, 50, Some(10), Some(0)),
            ],
            Some(1),
        );
        sharing(&mut s, "/h", &[("g", Some(1))]);
        for (who, hold) in ["/s1:rt", "/s2:rt"].into_iter().zip(holds) {
            sharing(&mut s, who, &[("g", hold)]);
            cycle_of(&mut s, who).contract.chains = vec!["l".into()];
        }
        verdict(&s, "/h")
    };
    assert_eq!(of([Some(1), Some(8)]).0, Verdict::Fail);
    assert_eq!(of([Some(1), Some(8)]), of([Some(8), Some(1)]));
    assert_eq!(of([Some(1), None]).0, Verdict::Unknown);
    assert_eq!(of([Some(1), None]), of([None, Some(1)]));
}

// A task not tied to a processor interferes with every processor it may run on (I40).
#[test]
fn a_task_free_to_move_interferes_with_the_processors_it_may_run_on() {
    let s = setup(&[A("/pinned", 10, 10, Some(6), Some(0)), A("/free", 5, 5, Some(4), None)], Some(2));
    assert_eq!(verdict(&s, "/pinned").0, Verdict::Fail);
    assert_eq!(verdict(&s, "/free").0, Verdict::Unknown);
    // Tied to another processor, it is not in the way.
    let s = setup(&[A("/pinned", 10, 10, Some(6), Some(0)), A("/free", 5, 5, Some(4), Some(1))], Some(2));
    assert_eq!(verdict(&s, "/pinned"), (Verdict::Pass, "/pinned of robot: R 6ms".into()));
}

// Jitter and switches (D-139): of the machine, the file for all, and nothing said: a note.
// Verifies CK-74.
#[test]
fn the_jitter_of_activations_and_the_cost_of_switches_are_counted_where_declared() {
    let s = setup(&[A("/a", 10, 10, Some(2), Some(0)), A("/b", 20, 20, Some(4), Some(0))], Some(1));
    assert!(
        notes(&s).contains("robot: the jitter of activations and the cost of a switch are not declared"),
        "{}",
        notes(&s)
    );
    let mut s = setup(&[A("/a", 10, 10, Some(2), Some(0)), A("/b", 20, 20, Some(4), Some(0))], Some(1));
    s.machines.timing.insert("robot".into(), Timing { jitter: ms(1), switch: us(250) });
    let n = notes(&s);
    assert!(!n.contains("are not declared"), "{n}");
    // /a: J 1 + C 2 + two switches 0.5 = 3.5. /b: J 1 + w, w = 4.5 + ceil((w + 1)/10) 2.5 = 7: 8.
    assert!(n.contains("/a  C 2ms (budget), T 10ms, D 10ms, J 1ms: R 3500us"), "{n}");
    assert!(n.contains("/b  C 4ms (budget), T 20ms, D 20ms, J 1ms: R 8ms"), "{n}");
    // The file for all, when the machine says nothing.
    let mut s = setup(&[A("/a", 10, 10, Some(2), Some(0))], Some(1));
    s.machines.timing.insert(String::new(), Timing { jitter: us(100), switch: Duration::ZERO });
    assert!(notes(&s).contains("/a  C 2ms (budget), T 10ms, D 10ms, J 100us: R 2100us"), "{}", notes(&s));
    // Too much jitter for its deadline: it can miss it.
    let mut s = setup(&[A("/a", 10, 3, Some(2), Some(0))], Some(1));
    s.machines.timing.insert("robot".into(), Timing { jitter: ms(2), switch: Duration::ZERO });
    assert_eq!(verdict(&s, "/a").0, Verdict::Fail);
}

fn task(name: &str, c: u64, p: u64, prio: i32) -> Task {
    Task {
        name: name.into(),
        machine: String::new(),
        process: String::new(),
        realtime: true,
        streams: Ok(vec![ms(p)]),
        deadline: Some(ms(p)),
        priority: prio,
        cpus: Some(vec![0]),
        cost: Some((ms(c), Source::Budget)),
        locks: Vec::new(),
        jitter: Duration::ZERO,
        switch: Duration::ZERO,
        blocking: Ok(Duration::ZERO),
        rigor: false,
    }
}

#[test]
fn the_response_time_counts_blocking_and_jitter_with_the_equation_of_the_books() {
    // The jitter of one above makes it come once more inside the window: w = 2 + 1 + 2 (twice).
    let a = Task { jitter: ms(3), ..task("a", 1, 4, 80) };
    let b = Task { blocking: Ok(ms(1)), ..task("b", 2, 10, 70) };
    assert_eq!(response(&a, &[&a, &b]), Outcome::Pass(ms(4)));
    assert_eq!(response(&b, &[&a, &b]), Outcome::Pass(ms(5)));
    // A blocking not known: nothing can be said of it, but the others are.
    let unknown = Task { blocking: Err("g".into()), ..task("u", 1, 20, 60) };
    assert_eq!(response(&unknown, &[&a, &unknown]), Outcome::Unknown("g".into()));
    assert_eq!(response(&a, &[&a, &unknown]), Outcome::Pass(ms(4)));
}

#[test]
fn the_file_says_the_sections_and_the_timing_of_each_machine() {
    let base = "system: a\nmachines:\n  robot:\n    ssh: h\n    processes:\n      p:\n        run: x\n";
    let ok = format!(
        "{}    timing:\n      jitter: 50us\n      switch: 5us\nsections:\n  costmap: 300us\ntiming:\n  jitter: 1ms\n",
        base
    );
    let s = System::parse(&ok).unwrap();
    assert_eq!(s.machines[0].timing, Some(Timing { jitter: us(50), switch: us(5) }));
    assert_eq!(s.timing, Some(Timing { jitter: ms(1), switch: Duration::ZERO }));
    assert_eq!(s.sections.get("costmap"), Some(&us(300)));
    for (bad, says) in [
        ("sections:\n  cost-map: 1ms\n", "'cost-map' is not the name of a guarded state"),
        ("sections:\n  g: 0ms\n", "'0ms' is not a duration"),
        ("sections:\n  g: soon\n", "'soon' is not a duration"),
        ("sections: 2ms\n", "expected guarded states and durations"),
        ("timing:\n  jitter: lots\n", "timing.jitter: 'lots' is not a duration"),
        ("timing:\n  latency: 1ms\n", "latency"),
    ] {
        let e = System::parse(&format!("{base}{bad}")).unwrap_err();
        assert!(e.iter().any(|t| t.contains(says)), "{bad}: {e:?}");
    }
    let e = System::parse(&format!("{base}    timing:\n      switch: x\n")).unwrap_err();
    assert!(e.iter().any(|t| t.contains("machines.robot.timing.switch: 'x'")), "{e:?}");
}

// What is declared is watched (D-139): a real-time cycle seen starting later than the jitter
// of its machine is said, the latest first; within it, or not in real time, nothing.
// Verifies CK-75.
#[test]
fn a_cycle_seen_later_than_the_declared_jitter_is_said() {
    let mut s = setup(&[A("/a", 10, 10, Some(1), Some(0)), A("/b", 20, 20, Some(1), Some(0))], Some(1));
    s.machines.timing.insert("robot".into(), Timing { jitter: us(100), switch: Duration::ZERO });
    cycle_of(&mut s, "/a").measured_late = Some(us(80));
    cycle_of(&mut s, "/b").measured_late = Some(us(80));
    let late = |s: &Setup| {
        texts(&check(s), Level::Warning).into_iter().filter(|t| t.contains("declared jitter")).collect::<Vec<_>>()
    };
    assert!(late(&s).is_empty());
    cycle_of(&mut s, "/a").measured_late = Some(us(300));
    cycle_of(&mut s, "/b").measured_late = Some(us(900));
    assert_eq!(
        late(&s),
        ["real-time cycles of robot started later than its declared jitter of 100us: /b 900us, /a 300us (the response \
          times are optimistic: measure it again, timing: jitter)"]
    );
    // Not in real time: its lateness is not the jitter of the machine.
    let k = &mut cycle_of(&mut s, "/b").contract;
    k.executor.policy = Policy::Off;
    k.executor.priority = None;
    assert_eq!(late(&s).len(), 1);
    assert!(late(&s)[0].ends_with("/a 300us (the response times are optimistic: measure it again, timing: jitter)"));
    // Nothing declared: nothing to compare with (the note says it is not declared).
    s.machines.timing.clear();
    assert!(late(&s).is_empty());
}

// ---------------------------------------------------------------- properties of the analyser

// A small generator of numbers, the same every run.
struct Lcg(u64);

impl Lcg {
    fn next(&mut self, below: u64) -> u64 {
        self.0 = self.0.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 33) % below.max(1)
    }
}

// A random set of activities on one or two processors, some sharing a guarded state.
fn random_setup(rng: &mut Lcg) -> Setup {
    let n = 2 + rng.next(4) as usize;
    let names: Vec<String> = (0..n).map(|i| format!("/t{i}")).collect();
    let acts: Vec<A<'_>> = names
        .iter()
        .map(|name| {
            let period = 5 + rng.next(60);
            let deadline = 1 + rng.next(period);
            let cost = 1 + rng.next(deadline.min(6));
            A(name, period, deadline, Some(cost), Some(rng.next(2) as usize))
        })
        .collect();
    let mut s = setup(&acts, Some(2));
    for name in &names {
        if rng.next(3) == 0 {
            let hold = (rng.next(4) > 0).then(|| 1 + rng.next(3));
            sharing(&mut s, name, &[("g", hold)]);
        }
    }
    s
}

type Verdicts = BTreeMap<(String, &'static str), (Verdict, String)>;

fn verdicts(s: &Setup) -> Verdicts {
    analyse(&s.components, &s.machines, &BTreeMap::new(), &Rigor::default())
        .into_iter()
        .map(|p| ((p.subject, p.property), (p.verdict, p.text)))
        .collect()
}

fn rank(v: Verdict) -> u8 {
    match v {
        Verdict::Pass | Verdict::Na => 0,
        Verdict::Unknown => 1,
        Verdict::Fail => 2,
    }
}

// The figure a passing response says, to compare two of them.
fn figure(text: &str) -> Option<Duration> {
    crom_cli::check::duration(text.rsplit("R ").next()?).ok()
}

#[test]
fn permuting_the_declarations_never_changes_a_verdict() {
    let mut rng = Lcg(7);
    for _ in 0..200 {
        let s = random_setup(&mut rng);
        let before = verdicts(&s);
        let mut p = s.clone();
        p.components.reverse();
        for c in &mut p.components {
            c.cycles.reverse();
            for y in &mut c.cycles {
                y.contract.locks.reverse();
            }
        }
        assert_eq!(verdicts(&p), before);
    }
}

#[test]
fn raising_a_cost_or_a_hold_never_improves_a_verdict() {
    let mut rng = Lcg(11);
    for _ in 0..200 {
        let s = random_setup(&mut rng);
        let before = verdicts(&s);
        for raise_hold in [false, true] {
            let mut worse = s.clone();
            let i = rng.next(worse.components.len() as u64) as usize;
            let k = &mut worse.components[i].cycles[0].contract;
            if raise_hold {
                for lock in &mut k.locks {
                    lock.max_hold = lock.max_hold.map(|h| h + ms(2));
                }
            } else {
                k.budget = k.budget.map(|b| (b + ms(1)).min(k.deadline.unwrap_or(b)));
            }
            for (key, (after, text)) in verdicts(&worse) {
                // A property that appears (a processor over its capacity) is never a pass.
                let Some((was, said)) = before.get(&key) else {
                    assert_ne!(after, Verdict::Pass, "{key:?}: {text}");
                    continue;
                };
                assert!(rank(after) >= rank(*was), "{key:?}: {was:?} -> {after:?} ({text})");
                if let (Verdict::Pass, Verdict::Pass) = (was, after) {
                    assert!(figure(&text) >= figure(said), "{key:?}: {said} -> {text}");
                }
            }
        }
    }
}

#[test]
fn adding_an_unknown_holder_never_makes_a_verdict_better() {
    let mut rng = Lcg(13);
    for _ in 0..200 {
        let s = random_setup(&mut rng);
        let before = verdicts(&s);
        let mut worse = s.clone();
        let mut holder = contract("/t0", Some("unknown"), 100, 100, Policy::Off);
        holder.identity.machine = Some("robot".into());
        holder.identity.process = Some("p".into());
        holder.locks.push(Lock { name: "g".into(), max_hold: None, per_step: None, open: false });
        worse.components[0].cycles.push(Cycle::of(holder));
        // Never a pass that was not one: what was proven may become unknown.
        for (key, (after, text)) in verdicts(&worse) {
            let Some((was, said)) = before.get(&key) else { continue };
            if after == Verdict::Pass {
                assert!(*was == Verdict::Pass && figure(&text) >= figure(said), "{key:?}: {was:?} -> {text}");
            }
        }
    }
}

// A discrete-time simulator of fixed priorities on one processor, preemptive, every task
// released at 0 and then every period: the longest response of each, in milliseconds. Jobs
// of one task run in order; among equal priorities, the one released first runs first.
fn simulate(set: &[(u64, u64, i32)], horizon: u64) -> Vec<u64> {
    let mut queues: Vec<VecDeque<(u64, u64)>> = vec![VecDeque::new(); set.len()];
    let mut worst = vec![0u64; set.len()];
    for t in 0..horizon {
        for (i, (c, p, _)) in set.iter().enumerate() {
            if t % p == 0 {
                queues[i].push_back((t, *c));
            }
        }
        let run = (0..set.len())
            .filter(|i| !queues[*i].is_empty())
            .max_by_key(|i| (set[*i].2, std::cmp::Reverse(queues[*i].front().map_or(0, |j| j.0))));
        if let Some(i) = run {
            let job = queues[i].front_mut().unwrap();
            job.1 -= 1;
            if job.1 == 0 {
                let (released, _) = queues[i].pop_front().unwrap();
                worst[i] = worst[i].max(t + 1 - released);
            }
        }
    }
    worst
}

// The response time is checked against the simulator on small task sets.
#[test]
fn the_response_time_is_never_below_what_a_simulator_sees() {
    let mut rng = Lcg(17);
    let mut checked = 0;
    for _ in 0..300 {
        let n = 2 + rng.next(2) as usize;
        let set: Vec<(u64, u64, i32)> =
            (0..n).map(|_| (1 + rng.next(3), 4 + rng.next(12), 78 + i32::try_from(rng.next(3)).unwrap_or(0))).collect();
        let tasks: Vec<Task> =
            set.iter().enumerate().map(|(i, (c, p, prio))| task(&format!("t{i}"), *c, *p, *prio)).collect();
        let refs: Vec<&Task> = tasks.iter().collect();
        let horizon = set.iter().map(|(_, p, _)| *p).product::<u64>().min(20_000);
        let seen = simulate(&set, horizon);
        for (i, t) in tasks.iter().enumerate() {
            if let Outcome::Pass(r) = response(t, &refs) {
                checked += 1;
                assert!(r >= ms(seen[i]), "{set:?}: task {i} R {r:?} below what was seen ({} ms)", seen[i]);
                assert!(seen[i] <= set[i].1, "{set:?}: proven, but missed in the simulator");
            }
        }
    }
    assert!(checked > 100, "{checked}");
}

// Lehoczky (1990): T1 = 70, C1 = 26, D1 = 70; T2 = 100, C2 = 62, D2 = 120. The worst response
// of the second is not its first job's (114) but its fifth's (118): the recurrence for D <= T
// would say 114, a bound that is wrong. Outside the model: UNKNOWN, never a number.
// Verifies CK-60.
#[test]
fn a_deadline_beyond_the_period_is_outside_the_model_lehoczky() {
    let t1 = task("t1", 26, 70, 80);
    let t2 = Task { deadline: Some(ms(120)), ..task("t2", 62, 100, 70) };
    let seen = simulate(&[(26, 70, 80), (62, 100, 70)], 700);
    assert_eq!(seen[1], 118, "the simulator sees the fifth job");
    assert!(matches!(response(&t2, &[&t1, &t2]), Outcome::Unknown(why) if why.contains("D > T")));
}
