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

//! Whether the real-time activities of a machine fit in its processors (D-99).

use crom_cli::check::timing::{response, tasks, Machines, Source, Task, Timing};
use crom_cli::check::{check, Component, Cycle, Finding, Level, Port, Setup};
use crom_cli::deploy::system::System;
use std::collections::BTreeMap;
use std::time::Duration;

fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

// A real-time activity: (activity, period, deadline, budget, processor).
struct A<'a>(&'a str, u64, u64, Option<u64>, Option<usize>);

// One component per activity name before ':' (the main cycle without one), on `machine`,
// in process `p`.
fn components(activities: &[A<'_>], machine: &str) -> Vec<Component> {
    let mut out: Vec<Component> = Vec::new();
    for A(name, period, deadline, budget, cpu) in activities {
        let (fqn, cycle) = name.split_once(':').map_or((*name, None), |(f, c)| (f, Some(c.to_string())));
        let i = match out.iter().position(|c| c.fqn == fqn) {
            Some(i) => i,
            None => {
                out.push(Component {
                    fqn: fqn.into(),
                    from: "process p".into(),
                    machine: Some(machine.into()),
                    ..Component::default()
                });
                out.len() - 1
            }
        };
        out[i].cycles.push(Cycle {
            name: cycle,
            period: ms(*period),
            deadline: ms(*deadline),
            realtime: true,
            budget: budget.map(ms),
            cpu: *cpu,
            ..Cycle::default()
        });
    }
    out
}

fn setup(activities: &[A<'_>], cores: Option<u32>) -> Setup {
    let mut s = Setup { components: components(activities, "robot"), ages_known: true, ..Setup::default() };
    if let Some(n) = cores {
        s.machines.cores.insert("robot".into(), n);
    }
    s
}

fn texts(f: &[Finding], level: Level) -> Vec<String> {
    f.iter().filter(|f| f.level == level).map(|f| f.text.clone()).collect()
}

fn notes(s: &Setup) -> String {
    texts(&check(s), Level::Note).join("\n")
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
    // The same set with a step of the last 1 ms longer: still under 1 of utilization, but
    // it can miss its deadline.
    let s = setup(
        &[A("/a", 7, 7, Some(3), Some(1)), A("/b", 12, 12, Some(3), Some(1)), A("/c", 20, 20, Some(6), Some(1))],
        Some(4),
    );
    let e = texts(&check(&s), Level::Error);
    assert!(e.iter().any(|t| t.starts_with("/c on processor 1 of robot can miss its deadline of 20ms")), "{e:#?}");
}

#[test]
fn the_response_time_iterates_until_it_settles_or_passes_the_deadline() {
    let t = |name: &str, c: u64, p: u64, prio: i32| Task {
        name: name.into(),
        machine: String::new(),
        period: ms(p),
        deadline: ms(p),
        priority: prio,
        cpu: Some(0),
        cost: Some((ms(c), Source::Budget)),
        ..Task::default()
    };
    let (a, b) = (t("a", 1, 4, 80), t("b", 2, 6, 70));
    assert_eq!(response(&a, &[&a, &b]), Some(ms(1)));
    assert_eq!(response(&b, &[&a, &b]), Some(ms(3)));
    // Equal priorities count each other (FIFO does not preempt, but the one first ends first).
    let c = t("c", 2, 6, 80);
    assert_eq!(response(&a, &[&a, &c]), Some(ms(3)));
    // A cost unknown above it: nothing can be said.
    let unknown = Task { cost: None, ..t("u", 1, 5, 90) };
    assert_eq!(response(&b, &[&b, &unknown]), None);
    // Too much: past the deadline.
    let heavy = t("h", 5, 6, 60);
    assert_eq!(response(&heavy, &[&a, &b, &heavy]), None);
}

// Verifies CK-56.
#[test]
fn more_than_a_processor_can_do_is_said_with_the_numbers() {
    let s = setup(&[A("/a", 10, 10, Some(6), Some(2)), A("/b", 5, 5, Some(3), Some(2))], Some(4));
    let e = texts(&check(&s), Level::Error);
    assert!(
        e.iter().any(|t| t == "processor 2 of robot: utilization 1.20 (more than 1): /a 6ms/10ms, /b 3ms/5ms"),
        "{e:#?}"
    );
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

// Verifies CK-55, CK-58, CK-59, CK-60.
#[test]
fn without_budgets_or_processors_it_says_what_is_not_guaranteed() {
    let w = texts(
        &check(&setup(&[A("/a", 10, 10, None, Some(0)), A("/b", 20, 20, None, Some(0))], Some(4))),
        Level::Warning,
    );
    assert!(
        w.iter().any(|t| t.starts_with("2 real-time activities of robot without a budget, not guaranteed: /a, /b")),
        "{w:#?}"
    );
    // Costs known, nothing tied: the utilization, and why it is not a proof.
    let w = texts(&check(&setup(&[A("/a", 10, 10, Some(2), None)], Some(4))), Level::Warning);
    assert!(
        w.iter().any(|t| t.starts_with("robot: real-time utilization 0.20, but /a not tied to processors")),
        "{w:#?}"
    );
    // Some tied, some not.
    let w = texts(
        &check(&setup(&[A("/a", 10, 10, Some(2), Some(0)), A("/b", 10, 10, Some(2), None)], Some(4))),
        Level::Warning,
    );
    assert!(w.iter().any(|t| t.starts_with("/b of robot not tied to a processor while others are")), "{w:#?}");
    // Not tied and more than the machine has.
    let e =
        texts(&check(&setup(&[A("/a", 10, 10, Some(9), None), A("/b", 10, 10, Some(9), None)], Some(1))), Level::Error);
    assert!(e.iter().any(|t| t == "robot: real-time utilization 1.80 with 1 processors: it does not fit"), "{e:#?}");
    // Nothing of real time, nothing said.
    let mut s = setup(&[A("/a", 10, 10, None, None)], Some(4));
    s.components[0].cycles[0].realtime = false;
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
    s.components[0].cycles[0].measured = Some(ms(1));
    assert!(notes(&s).contains("/a  C 2ms (budget)"), "{}", notes(&s));
    s.machines.budgets.insert("/a".into(), ms(3));
    assert!(notes(&s).contains("/a  C 3ms (file)"), "{}", notes(&s));
    s.machines.budgets.clear();
    s.components[0].cycles[0].budget = None;
    assert!(notes(&s).contains("/a  C 1ms (measured)"), "{}", notes(&s));
}

#[test]
fn a_chain_is_one_task_with_the_cost_of_all_its_steps() {
    let mut s = setup(&[A("/sensor", 10, 10, Some(1), Some(3)), A("/ctrl:rt", 20, 10, Some(2), Some(3))], Some(4));
    for c in &mut s.components {
        c.cycles[0].in_chain = Some("rt".into());
    }
    let n = notes(&s);
    assert!(n.contains("processor 3 of robot: 1 real-time activity, utilization 0.30"), "{n}");
    assert!(n.contains("chain rt of p  C 3ms (budget), T 10ms, D 10ms: R 3ms"), "{n}");
}

#[test]
fn an_activity_woken_by_data_comes_as_often_as_its_data_is_written() {
    let mut s = setup(&[A("/fast", 5, 5, Some(1), Some(0)), A("/planner", 1000, 50, Some(2), Some(0))], Some(2));
    s.components[0].ports.entry("outputs".into()).or_default().insert("/goal".into(), Port::default());
    s.schedule.activation.push(("/planner".into(), "/goal".into()));
    // Every 5 ms, not 1 s: 0.2 + 0.4.
    assert!(notes(&s).contains("utilization 0.60"), "{}", notes(&s));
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
    assert_eq!(s.budgets.get("/sensors"), Some(&Duration::from_micros(500)));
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

#[test]
fn a_chain_counts_the_response_time_where_it_is_known() {
    // The localizer alone on its processor: R = its 3 ms, not its 8 ms deadline: 10 + 3.
    let n = notes(&chain_setup(["robot", "robot"], None));
    assert!(n.contains("chain nav (/scan → /localizer → /pose): at most 13ms (limit 50ms)"), "{n}");
    // Without a budget, its deadline: 10 + 8.
    let mut s = chain_setup(["robot", "robot"], None);
    s.components[1].cycles[0].budget = None;
    assert!(notes(&s).contains("at most 18ms (limit 50ms)"), "{}", notes(&s));
}

// Verifies CK-32, CK-33.
#[test]
fn a_chain_from_one_machine_to_another_adds_its_network_or_says_it_is_missing() {
    let s = chain_setup(["robot", "laptop"], Some(4));
    assert!(notes(&s).contains("at most 17ms (limit 50ms)"), "{}", notes(&s));
    let w = texts(&check(&chain_setup(["robot", "laptop"], None)), Level::Warning);
    assert!(
        w.iter()
            .any(|t| t.contains("goes robot → laptop and what the network adds is not counted: network: in the chain")),
        "{w:#?}"
    );
    // Too slow a network: the error says each part.
    let mut s = chain_setup(["robot", "laptop"], Some(45));
    s.chains[0].max_latency = ms(50);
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
        if !one_process {
            cs[i].from = format!("process p{i}");
        }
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
    // the sensor) and the controller at the localizer's 8 ms deadline, whatever they take;
    // only the controller's 2 ms response shortens it: 2 + 8 + 2.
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

fn us(n: u64) -> Duration {
    Duration::from_micros(n)
}

// The guarded states each activity shares, and the most each is held where its code says.
fn sharing(s: &mut Setup, activity: &str, locks: &[(&str, Option<u64>)]) {
    let (fqn, name) = activity.split_once(':').map_or((activity, None), |(f, n)| (f, Some(n)));
    let c = s.components.iter_mut().find(|c| c.fqn == fqn).unwrap();
    let y = c.cycles.iter_mut().find(|y| y.name.as_deref() == name).unwrap();
    for (g, hold) in locks {
        y.shares.push((*g).into());
        if let Some(h) = hold {
            y.holds.insert((*g).into(), ms(*h));
        }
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
    let e = texts(&check(&s), Level::Error);
    assert!(
        e.iter()
            .any(|t| t.starts_with("/h on processor 1 of robot can miss its deadline of 10ms") && t.contains("B 9ms")),
        "{e:#?}"
    );
    // In another process, it is another state: no blocking.
    let mut s = setup(&[A("/h", 10, 10, Some(2), Some(1)), A("/l", 50, 50, Some(10), Some(1))], Some(2));
    s.components[1].from = "process q".into();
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
    // Without its most, it is not known, as any other.
    let mut s = setup(&[A("/h", 10, 10, Some(2), Some(1)), A("/l", 50, 50, Some(10), Some(1))], Some(2));
    sharing(&mut s, "/h", &[("state*", None)]);
    sharing(&mut s, "/l", &[("state*", None)]);
    let w = texts(&check(&s), Level::Warning);
    assert!(w.iter().any(|t| t.contains("'state*'") && t.contains("without a declared most held")), "{w:#?}");
}

// The most a state is held: the file above the code, and without either it is said.
// Verifies CK-73.
#[test]
fn a_section_without_a_declared_most_is_not_guaranteed_and_the_file_declares_it() {
    let mut s = setup(&[A("/h", 10, 10, Some(2), Some(1)), A("/l", 50, 50, Some(10), Some(1))], Some(2));
    sharing(&mut s, "/h", &[("costmap", None)]);
    sharing(&mut s, "/l", &[("costmap", None)]);
    let f = check(&s);
    let w = texts(&f, Level::Warning);
    assert!(
        w.iter()
            .any(|t| t.starts_with("guarded state 'costmap' of robot without a declared most held, not guaranteed")),
        "{w:#?}"
    );
    assert!(
        notes(&s).contains("/h  C 2ms (budget): not known (the most 'costmap' is held is not declared)"),
        "{}",
        notes(&s)
    );
    assert!(texts(&f, Level::Error).is_empty(), "{f:#?}");
    // The file declares it, and wins over the code.
    s.machines.sections.insert("costmap".into(), us(500));
    sharing(&mut s, "/l", &[]);
    s.components[1].cycles[0].holds.insert("costmap".into(), ms(7));
    let n = notes(&s);
    assert!(n.contains("/h  C 2ms (budget), T 10ms, D 10ms, B 500us: R 2500us"), "{n}");
    assert!(texts(&check(&s), Level::Warning).iter().all(|t| !t.contains("declared most")));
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
    // Woken by data: as late as its writer may end, its deadline, too.
    let mut s = setup(&[A("/fast", 5, 4, Some(1), Some(0)), A("/planner", 1000, 50, Some(2), Some(0))], Some(2));
    s.components[0].ports.entry("outputs".into()).or_default().insert("/goal".into(), Port::default());
    let on: BTreeMap<String, String> = [("/planner".to_string(), "/goal".to_string())].into();
    let ts = tasks(&s.components, &Machines::default(), &on);
    let planner = ts.iter().find(|t| t.name == "/planner").unwrap();
    assert_eq!((planner.period, planner.jitter), (ms(5), ms(4)));
    // Too much jitter for its deadline: it can miss it.
    let mut s = setup(&[A("/a", 10, 3, Some(2), Some(0))], Some(1));
    s.machines.timing.insert("robot".into(), Timing { jitter: ms(2), switch: Duration::ZERO });
    let e = texts(&check(&s), Level::Error);
    assert!(e.iter().any(|t| t.starts_with("/a on processor 0 of robot can miss its deadline of 3ms")), "{e:#?}");
}

#[test]
fn the_response_time_counts_blocking_and_jitter_with_the_equation_of_the_books() {
    let t = |name: &str, c: u64, p: u64, prio: i32| Task {
        name: name.into(),
        period: ms(p),
        deadline: ms(p),
        priority: prio,
        cpu: Some(0),
        cost: Some((ms(c), Source::Budget)),
        ..Task::default()
    };
    // The jitter of one above makes it come once more inside the window: w = 2 + 1 + 2 (twice).
    let a = Task { jitter: ms(3), ..t("a", 1, 4, 80) };
    let b = Task { blocking: ms(1), ..t("b", 2, 10, 70) };
    assert_eq!(response(&a, &[&a, &b]), Some(ms(4)));
    assert_eq!(response(&b, &[&a, &b]), Some(ms(5)));
    // A blocking not known: nothing can be said of it, but the others are.
    let unknown = Task { blocking_unknown: vec!["g".into()], ..t("u", 1, 20, 60) };
    assert_eq!(response(&unknown, &[&a, &unknown]), None);
    assert_eq!(response(&a, &[&a, &unknown]), Some(ms(4)));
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
    s.components[0].cycles[0].measured_late = Some(us(80));
    s.components[1].cycles[0].measured_late = Some(us(80));
    let late = |s: &Setup| {
        texts(&check(s), Level::Warning).into_iter().filter(|t| t.contains("declared jitter")).collect::<Vec<_>>()
    };
    assert!(late(&s).is_empty());
    s.components[0].cycles[0].measured_late = Some(us(300));
    s.components[1].cycles[0].measured_late = Some(us(900));
    assert_eq!(
        late(&s),
        ["real-time cycles of robot started later than its declared jitter of 100us: /b 900us, /a 300us (the response \
          times are optimistic: measure it again, timing: jitter)"]
    );
    // Not in real time: its lateness is not the jitter of the machine.
    s.components[1].cycles[0].realtime = false;
    assert_eq!(late(&s).len(), 1);
    assert!(late(&s)[0].ends_with("/a 300us (the response times are optimistic: measure it again, timing: jitter)"));
    // Nothing declared: nothing to compare with (the note says it is not declared).
    s.machines.timing.clear();
    assert!(late(&s).is_empty());
}
