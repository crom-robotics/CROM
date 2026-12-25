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

//! One execution contract, from the code to the verdict (D-167): the twelve ways of the
//! audit (`Component::run` and an activity, each periodic, on data, mixed, limited, on
//! requests, both), each described by the program that runs it (this test binary, run as
//! the program with `CROM_TEST_PROGRAM`) and read by `crom check` into the same contract:
//! the exact identities, policies and arrivals, and the verdict of each.

use crom::contract::{Arrival, Policy, Source};
use crom::{Component, Options, Realtime, Schedule};
use crom_cli::check::timing::{analyse, tasks, Machines, Rigor, Verdict};
use crom_cli::check::{check, read, Component as Described, Level, Setup};
use crom_idl::MemorySource;
use std::collections::BTreeMap;
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

const PROGRAM: &str = "CROM_TEST_PROGRAM";

fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

// The schedule of a variant: real time required on processor 0, deadline 5 ms, budget 2 ms.
fn schedule(variant: &str) -> Schedule {
    let base = match variant.trim_start_matches("act_") {
        "periodic" => Schedule::every(ms(100)),
        "mixed" => Schedule::every(ms(100)).on_new_data(),
        "limited" => Schedule::on_data().at_most(40.0),
        "request" => Schedule::on_requests(),
        "both" => Schedule::every(ms(100)).on_request(),
        "try" => return Schedule::every(ms(100)).deadline(ms(5)).realtime(Realtime::IfPermitted),
        _ => Schedule::on_data(),
    };
    base.budget(ms(2)).deadline(ms(5)).cpu(0).realtime(Realtime::Required).handle_signals(false)
}

fn never<P>(_: &crom::Ctx<'_>, _: &mut P) -> Result<(), crom::Error> {
    panic!("a step ran")
}

// The program of a variant: it describes itself and ends; its step never runs.
fn run_program(variant: &str) {
    let mut source = MemorySource::new();
    source
        .insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec")
        .insert(
            "service_msgs/msg/ServiceEventInfo",
            "uint8 event_type\nbuiltin_interfaces/Time stamp\nchar[16] client_gid\nint64 sequence_number",
        )
        .insert("t/srv/Add", "int64 a\nint64 b\n---\nint64 sum")
        .insert("t/msg/Text", "string data");
    let domain = crom::Domain::with_dir(7, std::env::var("CROM_TEST_DOMAIN").unwrap()).unwrap();
    if variant == "idle_neighbour" {
        // A component of the run that declares nothing but its life cycle, next to another.
        let c = Component::builder("audit").domain(domain.clone()).interfaces(source.clone()).build().unwrap();
        let idle = Component::builder("idle").domain(domain).interfaces(source).build().unwrap();
        let mut a = c.activity("work", Schedule::every(ms(100)).handle_signals(false)).unwrap();
        a.step((), never).unwrap();
        crom::run(&[&c, &idle], vec![a], vec![]).unwrap();
        return;
    }
    let mut c = Component::builder("audit").domain(domain).interfaces(source).build().unwrap();
    let schedule = schedule(variant);
    let requests = variant.ends_with("request") || variant.ends_with("both");
    let activity = variant.starts_with("act_");
    if requests {
        let server = c.serve_bytes("/add", "t/srv/Add", Options::default()).unwrap();
        if activity {
            let mut a = c.activity("work", schedule).unwrap();
            a.step(server, never).unwrap();
            crom::run(&[&c], vec![a], vec![]).unwrap();
        } else {
            c.run(schedule, server, never).unwrap();
        }
    } else {
        let input = c.connect_in_dyn("/data", "t/msg/Text", Options::default()).unwrap();
        if activity {
            let mut a = c.activity("work", schedule).unwrap();
            a.step(input, never).unwrap();
            crom::run(&[&c], vec![a], vec![]).unwrap();
        } else {
            c.run(schedule, input, never).unwrap();
        }
    }
}

#[test]
fn program() {
    if let Ok(which) = std::env::var(PROGRAM) {
        run_program(&which);
    }
}

// What the program of `variant` declares, as `crom check` reads it, placed on machine robot
// in process p.
fn described(variant: &str) -> Vec<Described> {
    let domain = std::env::temp_dir().join(format!("crom-contracts-{}-{variant}", std::process::id()));
    let started = Instant::now();
    let mut child = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "program", "--nocapture", "--test-threads", "1", "--quiet"])
        .env(PROGRAM, variant)
        .env("CROM_TEST_DOMAIN", &domain)
        .env("CROM_DESCRIBE", "1")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    // Read while it runs: it must never wait for us to read.
    let mut out = child.stdout.take().unwrap();
    let reader = std::thread::spawn(move || {
        let mut text = String::new();
        let _ = std::io::Read::read_to_string(&mut out, &mut text);
        text
    });
    loop {
        if child.try_wait().unwrap().is_some() {
            break;
        }
        if started.elapsed() > Duration::from_secs(20) {
            let _ = child.kill();
            panic!("{variant} did not describe itself in 20 s");
        }
        std::thread::sleep(ms(20));
    }
    let text = reader.join().unwrap();
    let _ = std::fs::remove_dir_all(&domain);
    let start = text.find("# What this program declares").unwrap_or_else(|| panic!("{variant}: {text}"));
    read(&text[start..], "process p").unwrap().into_iter().map(|c| c.placed(Some("robot"), Some("p"))).collect()
}

// The twelve, from description to tasks: the exact identities, policies and arrivals.
#[test]
fn every_way_of_running_says_its_contract_and_is_one_task_of_it() {
    let gap = |g: Option<u64>, s: Source| (g.map(ms), vec![s]);
    let expected: [(&str, Arrival); 6] = [
        ("periodic", Arrival::Periodic { period: ms(100) }),
        ("mixed", Arrival::Mixed { period: ms(100), min_gap: Some(ms(100)), sources: vec![Source::Data] }),
        ("limited", {
            let (min_gap, sources) = gap(Some(25), Source::Data);
            Arrival::Sporadic { min_gap, sources }
        }),
        ("request", {
            let (min_gap, sources) = gap(None, Source::Requests);
            Arrival::Sporadic { min_gap, sources }
        }),
        ("both", Arrival::Mixed { period: ms(100), min_gap: Some(ms(100)), sources: vec![Source::Requests] }),
        ("data", {
            let (min_gap, sources) = gap(None, Source::Data);
            Arrival::Sporadic { min_gap, sources }
        }),
    ];
    let threads: Vec<_> = expected
        .iter()
        .flat_map(|(v, _)| [v.to_string(), format!("act_{v}")])
        .map(|v| std::thread::spawn(move || (v.clone(), described(&v))))
        .collect();
    for handle in threads {
        let (variant, cs) = handle.join().unwrap();
        let arrival = &expected.iter().find(|(v, _)| *v == variant.trim_start_matches("act_")).unwrap().1;
        let identity = if variant.starts_with("act_") { "/audit:work" } else { "/audit" };
        // One cycle: the step's; the thread that only drives the life cycle is not said.
        let cycles: Vec<_> = cs.iter().flat_map(|c| c.cycles.iter()).collect();
        assert_eq!(cycles.len(), 1, "{variant}: {cycles:#?}");
        let k = &cycles[0].contract;
        assert_eq!(k.identity.name(), identity, "{variant}");
        assert_eq!((k.identity.machine.as_deref(), k.identity.process.as_deref()), (Some("robot"), Some("p")));
        assert_eq!(&k.arrival, arrival, "{variant}");
        assert_eq!((k.executor.policy, k.executor.cpus.clone()), (Policy::Required, vec![0]), "{variant}");
        assert_eq!(k.executor.priority, Some(crom::rt::priority_for(5_000_000)), "{variant}");
        assert_eq!((k.deadline, k.budget), (Some(ms(5)), Some(ms(2))), "{variant}");
        // One task, with its identity and its policy.
        let ts = tasks(&cs, &Machines::default(), &BTreeMap::new());
        let rt: Vec<&str> = ts.iter().filter(|t| t.realtime).map(|t| t.name.as_str()).collect();
        assert_eq!(rt, [identity], "{variant}");
        // Its verdict: a sporadic arrival without a least gap is not proven; a mixed one pays
        // a step of each source.
        let verdicts = analyse(&cs, &Machines::default(), &BTreeMap::new(), &Rigor::default());
        let response = verdicts.iter().find(|p| p.property == "response").unwrap();
        let (verdict, r) = match variant.trim_start_matches("act_") {
            "request" | "data" => (Verdict::Unknown, None),
            "mixed" | "both" => (Verdict::Pass, Some("R 4ms")),
            _ => (Verdict::Pass, Some("R 2ms")),
        };
        assert_eq!(response.verdict, verdict, "{variant}: {}", response.text);
        if let Some(r) = r {
            assert!(response.text.ends_with(r), "{variant}: {}", response.text);
        }
        // Real time required declares rigor: what is not proven is an error.
        let s = Setup { components: cs.clone(), ages_known: true, external: vec!["/data".into()], ..Setup::default() };
        let errors: Vec<_> = check(&s).into_iter().filter(|f| f.level == Level::Error).collect();
        assert!(errors.iter().all(|f| f.demanded), "{variant}: {errors:#?}");
        assert_eq!(errors.is_empty(), verdict == Verdict::Pass, "{variant}: {errors:#?}");
    }
}

// A deliberately unfeasible one must FAIL: its step costs more than its deadline allows.
#[test]
fn a_task_that_cannot_fit_fails_and_its_declared_rigor_makes_it_an_error() {
    let cs = described("periodic");
    let mut s = Setup { components: cs, ages_known: true, external: vec!["/data".into()], ..Setup::default() };
    s.machines.budgets.insert("/audit".into(), ms(6));
    let verdicts = analyse(&s.components, &s.machines, &BTreeMap::new(), &Rigor::default());
    let response = verdicts.iter().find(|p| p.property == "response").unwrap();
    assert_eq!(response.verdict, Verdict::Fail, "{}", response.text);
    let found = check(&s);
    assert!(
        found.iter().any(|f| f.level == Level::Error
            && f.demanded
            && f.text.starts_with("/audit on processor 0 of robot can miss its deadline of 5ms")),
        "{found:#?}"
    );
}

// Try and Required are told apart, from the program to the verdict (RT-03): Try declares no
// rigor, so what is not proven is advice.
#[test]
fn try_and_required_are_told_apart_from_the_description() {
    let cs = described("try");
    let k = &cs[0].cycles[0].contract;
    assert_eq!(k.executor.policy, Policy::Try);
    assert!(!k.declares_rigor());
    let s = Setup { components: cs, ages_known: true, external: vec!["/data".into()], ..Setup::default() };
    let found = check(&s);
    assert!(found.iter().all(|f| f.level != Level::Error), "{found:#?}");
    assert!(found.iter().any(|f| f.level == Level::Warning && f.text.contains("not proven")), "{found:#?}");
}

// A component that declares nothing but its life cycle is described so that `crom check` reads
// it (D-173: the matrix found `crom:` with nothing below it, which the reader refused).
#[test]
fn a_component_that_declares_nothing_is_read_back() {
    let found = described("idle_neighbour");
    let names: Vec<&str> = found.iter().map(|c| c.fqn.as_str()).collect();
    assert!(names.contains(&"/idle") && names.contains(&"/audit"), "{names:?}");
}
