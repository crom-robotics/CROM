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

//! Whether the real-time activities of a machine fit in its processors, before anything
//! runs (D-99, D-167): a verdict per property, `PASS`, `FAIL`, `UNKNOWN` (with what is
//! missing) or `NA`, by the model of design 11.6 and nothing beyond it:
//! - the tasks are the contracts with real time (`Try` or `Required`), a chain one task with
//!   its steps merged; a sporadic arrival without a least gap is unknown, a mixed one adds
//!   the demand of both;
//! - the holders of a guarded state are all the contracts that declare it, with real time or
//!   not, and one nobody was declared for has an unknown holder;
//! - merging the steps of a chain is a union (the longest hold per state, unknown
//!   dominates): nothing depends on an order;
//! - a task not tied to one processor interferes with every processor it may run on, and its
//!   own response is unknown;
//! - a guarded state shared across processors, or a deadline beyond the least separation of
//!   the arrivals (`D > T`), is outside the model: unknown, not a number.
//!
//! What a verdict does depends on rigor (11.9): of a contract that declares it, a `FAIL` or an
//! `UNKNOWN` is an error; of one that does not, advice.

use super::{demanded, duration_text, warning, Component, Finding};
use crom::contract::{ExecutionContract, Lock, Policy};
use std::collections::{BTreeMap, BTreeSet};
use std::time::Duration;

/// Where the cost of a step comes from, from the most to the least reliable.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Source {
    /// `budgets:` of the system file: measured where it runs, by whoever integrates.
    File,
    /// `Schedule::budget` of its code.
    Budget,
    /// The longest step seen while it runs (`--live`): not a guarantee.
    Measured,
}

impl Source {
    fn word(self) -> &'static str {
        match self {
            Source::File => "file",
            Source::Budget => "budget",
            Source::Measured => "measured",
        }
    }
}

/// The verdict on one property.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Verdict {
    /// Proven.
    Pass,
    /// Proven not to hold, or the bound passes the limit.
    Fail,
    /// Not proven either way: something is missing, or it is outside the model.
    Unknown,
    /// Does not apply.
    Na,
}

/// What the analysis says of one property of one subject (a task, a processor, a chain).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Property {
    /// What it is about: the activity, the chain, the processor.
    pub subject: String,
    /// Which property: `response`, `utilization`, `processor`, `latency`.
    pub property: &'static str,
    /// The verdict.
    pub verdict: Verdict,
    /// Whether its subject declares rigor: a `FAIL` or `UNKNOWN` of it is an error.
    pub rigor: bool,
    /// What was found, with the figures and what is missing.
    pub text: String,
}

impl Property {
    /// As a finding: what the declaration demands and is not proven is an error, what is not
    /// demanded is advice, what is proven is a note; nothing for what does not apply.
    pub fn finding(&self) -> Option<Finding> {
        match (self.verdict, self.rigor) {
            (Verdict::Fail | Verdict::Unknown, true) => Some(demanded(self.text.clone())),
            (Verdict::Fail | Verdict::Unknown, false) => Some(warning(self.text.clone())),
            (Verdict::Pass, _) => Some(Finding::note(self.text.clone())),
            (Verdict::Na, _) => None,
        }
    }
}

/// The response of a task, or why there is none.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Outcome {
    /// Proven: at most this long from its release.
    Pass(Duration),
    /// The bound passes its deadline.
    Fail(String),
    /// Not proven: what is missing.
    Unknown(String),
}

/// One thread of a machine: an activity, or a chain (its steps merged); a task when it has
/// real time, a holder of guarded states either way.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Task {
    /// The activity (`/component`, `/component:name`) or `chain <name> of <process>`.
    pub name: String,
    /// Its machine (empty: this computer).
    pub machine: String,
    /// Its process (empty: not known).
    pub process: String,
    /// Whether it runs under real time (`Try` or `Required`).
    pub realtime: bool,
    /// The least separation of each stream of its steps, whose demands add; or what is missing.
    pub streams: Result<Vec<Duration>, String>,
    /// How long a step may take; `None` when nothing gives it (D-167).
    pub deadline: Option<Duration>,
    /// Its `SCHED_FIFO` priority (0 without real time: below every real-time thread).
    pub priority: i32,
    /// The processors it may run on; `None`: any.
    pub cpus: Option<Vec<usize>>,
    /// What its step costs, and how that is known.
    pub cost: Option<(Duration, Source)>,
    /// The guarded states it may hold.
    pub locks: Vec<Lock>,
    /// How late it may be woken after its time (of its machine).
    pub jitter: Duration,
    /// What switching to it and away from it costs, once each way.
    pub switch: Duration,
    /// The longest it waits for sections of less priority (filled by [`tasks`]), or why it
    /// is not known.
    pub blocking: Result<Duration, String>,
    /// Whether it declares rigor.
    pub rigor: bool,
}

impl Task {
    /// The processor it is tied to, if exactly one.
    pub fn cpu(&self) -> Option<usize> {
        match self.cpus.as_deref() {
            Some([only]) => Some(*only),
            _ => None,
        }
    }

    // Whether it may run on processor `c`.
    fn may_run_on(&self, c: usize) -> bool {
        self.cpus.as_ref().map_or(true, |cpus| cpus.contains(&c))
    }

    /// The shortest of its separations, if known.
    pub fn period(&self) -> Option<Duration> {
        self.streams.as_ref().ok().and_then(|s| s.iter().min().copied())
    }
}

/// The jitter of the activations and the cost of a switch of a machine (`timing:`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Timing {
    /// How late a real-time thread may be woken.
    pub jitter: Duration,
    /// What one switch of context costs.
    pub switch: Duration,
}

/// What the analysis is given besides the components.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Machines {
    /// How many processors each machine has (empty name: this computer).
    pub cores: BTreeMap<String, u32>,
    /// The processes of the file: (machine, process) → its CPUs and its `realtime:`.
    pub processes: BTreeMap<(String, String), (Vec<u32>, Option<u32>)>,
    /// `budgets:` of the file.
    pub budgets: BTreeMap<String, Duration>,
    /// `sections:` of the file: the most each guarded state is held, by its name.
    pub sections: BTreeMap<String, Duration>,
    /// `sections:` of the file per holder: the most each holder holds a state, by the state and
    /// the holder (an activity, a component, a chain by its name).
    pub sections_by: BTreeMap<String, BTreeMap<String, Duration>>,
    /// `timing:` of each machine; the empty name, of the file for all (and this computer).
    pub timing: BTreeMap<String, Timing>,
}

impl Machines {
    fn timing_of(&self, machine: &str) -> Option<Timing> {
        self.timing.get(machine).or_else(|| self.timing.get("")).copied()
    }

    /// The guarded states `locks` with what the file says `holder` holds each: the file wins
    /// over the code, per holder before for every holder; a section of the state or of a family
    /// it is of (D-150), the longest when several say it.
    pub fn sections_of(&self, locks: &[Lock], holder: &str) -> Vec<Lock> {
        let mut out = locks.to_vec();
        for lock in &mut out {
            let names = |name: &String| *name == lock.name || crom::describe::in_family(&lock.name, name);
            let own = self.sections_by.iter().filter(|(n, _)| names(n)).filter_map(|(_, by)| by.get(holder)).max();
            let all = self.sections.iter().filter(|(n, _)| names(n)).map(|(_, d)| d).max();
            if let Some(said) = own.or(all) {
                lock.max_hold = Some(*said);
            }
        }
        out
    }
}

/// What the system declares of rigor besides each contract (11.9): `closed: true`, and the
/// components on the paths of its `chains:`.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Rigor {
    /// The system is closed: every property is demanded.
    pub closed: bool,
    /// The components on a declared chain.
    pub chained: BTreeSet<String>,
}

impl Rigor {
    fn of(&self, c: &Component, contract: &ExecutionContract) -> bool {
        self.closed || contract.declares_rigor() || self.chained.contains(&c.fqn)
    }
}

// Merges the guarded states of a step into those of its chain: a union, the longest hold per
// state, unknown dominates (I02).
fn merge(into: &mut Vec<Lock>, from: &[Lock]) {
    for lock in from {
        match into.iter_mut().find(|l| l.name == lock.name) {
            Some(l) => {
                l.max_hold = l.max_hold.zip(lock.max_hold).map(|(a, b)| a.max(b));
                l.per_step = l.per_step.zip(lock.per_step).map(|(a, b)| a.max(b));
                l.open |= lock.open;
            }
            None => into.push(lock.clone()),
        }
    }
    into.sort();
}

/// An activity the system file activates on the data of a topic (`schedule: activation`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OnData {
    /// The topic.
    pub topic: String,
    /// The least time between two activations, if the file says it (`at_most`).
    pub at_most: Option<Duration>,
}

/// The threads of the components, each a task if it has real time: one per contract, one per
/// chain (its steps merged). `on` gives the activities the schedule of the system activates on
/// the data of a topic: their arrival is the least gap the file gives (`at_most`), or unknown.
pub fn tasks(cs: &[Component], machines: &Machines, on: &BTreeMap<String, OnData>) -> Vec<Task> {
    tasks_with(cs, machines, on, &Rigor::default())
}

fn tasks_with(cs: &[Component], machines: &Machines, on: &BTreeMap<String, OnData>, rigor: &Rigor) -> Vec<Task> {
    let mut out: Vec<Task> = Vec::new();
    let mut chains: BTreeMap<(String, String, String), Task> = BTreeMap::new();
    // The clock and the gaps of the steps of each chain, by its name.
    type Arrivals = (Option<Duration>, Vec<Result<Duration, String>>);
    let mut streams_of: BTreeMap<String, Arrivals> = BTreeMap::new();
    for c in cs {
        for y in &c.cycles {
            let k = &y.contract;
            let machine = k.identity.machine.clone().unwrap_or_default();
            let process = k.identity.process.clone().unwrap_or_default();
            let name = k.identity.name();
            let cost = machines
                .budgets
                .get(&name)
                .map(|d| (*d, Source::File))
                .or(k.budget.map(|d| (d, Source::Budget)))
                .or(y.measured.map(|d| (d, Source::Measured)));
            // Its processors: its own, or those its process may use (I12: by fields).
            let cpus = if k.executor.cpus.is_empty() {
                machines
                    .processes
                    .get(&(machine.clone(), process.clone()))
                    .map(|(cpus, _)| cpus.iter().filter_map(|n| usize::try_from(*n).ok()).collect::<Vec<_>>())
                    .filter(|cpus| !cpus.is_empty())
            } else {
                Some(k.executor.cpus.clone())
            };
            // Activated by the system file on the data of a topic: its gap is the file's, its
            // clock its own; its deadline, if its code gives none, that gap.
            let (streams, deadline) = match on.get(&name) {
                Some(OnData { at_most: Some(gap), .. }) => {
                    let mut all: Vec<Duration> = k.arrival.period().into_iter().chain([*gap]).collect();
                    all.sort();
                    (Ok(all), k.deadline.or(Some(*gap)))
                }
                Some(OnData { topic, at_most: None }) => (
                    Err(format!(
                        "activated on the data of {topic} (schedule:) with no at_most: no least gap between its \
                         activations"
                    )),
                    k.deadline,
                ),
                None => (k.arrival.streams(), k.deadline),
            };
            let timing = machines.timing_of(&machine).unwrap_or_default();
            let locks = machines.sections_of(&k.locks, &name);
            let task = Task {
                name,
                machine: machine.clone(),
                process: process.clone(),
                realtime: k.executor.policy != Policy::Off,
                streams,
                deadline,
                priority: k.executor.priority.unwrap_or(0),
                cpus,
                cost,
                locks,
                jitter: timing.jitter,
                switch: timing.switch,
                blocking: Ok(Duration::ZERO),
                rigor: rigor.of(c, k),
            };
            if k.chains.is_empty() {
                out.push(task);
                continue;
            }
            for l in &k.chains {
                let label = if process.is_empty() { c.from.clone() } else { process.clone() };
                let whole = chains.entry((machine.clone(), process.clone(), l.clone())).or_insert_with(|| Task {
                    name: format!("chain {l} of {label}"),
                    cost: Some((Duration::ZERO, Source::File)),
                    locks: Vec::new(),
                    ..task.clone()
                });
                // A chain is one holder: what the file says of it by its name.
                let of_chain = machines.sections_of(&k.locks, l);
                // Its steps one after the other in each of its cycles, at the pace of the most
                // frequent clock, by the deadline of the strictest, at the priority of its thread,
                // with the gaps of every step woken besides: a bound, whatever their order.
                let arrivals = streams_of.entry(whole.name.clone()).or_insert((None, Vec::new()));
                if let Some(p) = k.arrival.period() {
                    arrivals.0 = Some(arrivals.0.map_or(p, |q: Duration| q.min(p)));
                }
                // A trigger of the chain, raised by a step before it in the same cycle, is no
                // arrival: only what wakes the thread from outside is (its clock, data,
                // requests, a trigger of a component).
                match (on.get(&task.name), k.arrival.min_gap()) {
                    (Some(OnData { at_most: Some(gap), .. }), _) => arrivals.1.push(Ok(*gap)),
                    (Some(_), _) => arrivals.1.push(task.streams.clone().map(|_| Duration::ZERO)),
                    (None, Some(gap)) if k.arrival.arrives_besides_clock() => arrivals.1.push(
                        gap.ok_or_else(|| format!("{}: no least gap between its activations (at_most)", task.name)),
                    ),
                    (None, _) => {}
                }
                // The strictest of its steps that has one.
                whole.deadline = match (whole.deadline, task.deadline) {
                    (Some(a), Some(b)) => Some(a.min(b)),
                    (a, b) => a.or(b),
                };
                whole.priority = whole.priority.max(task.priority);
                whole.realtime |= task.realtime;
                whole.cpus = match (&whole.cpus, &task.cpus) {
                    (Some(a), Some(b)) => {
                        let mut all: Vec<usize> = a.iter().chain(b).copied().collect();
                        all.sort_unstable();
                        all.dedup();
                        Some(all)
                    }
                    _ => None,
                };
                whole.cost = match (whole.cost, task.cost) {
                    (Some((a, s)), Some((b, t))) => Some((a + b, s.max(t))),
                    _ => None,
                };
                whole.jitter = whole.jitter.max(task.jitter);
                whole.rigor |= task.rigor;
                merge(&mut whole.locks, &of_chain);
            }
        }
    }
    // The thread that only drives the life cycle of a component: a holder of no real time,
    // named as the component, of what its transitions use (8.9); the same thread as its cycle,
    // if it has one.
    for c in cs.iter().filter(|c| !c.transitions.is_empty()) {
        let (machine, process) = (c.machine.clone().unwrap_or_default(), c.process.clone().unwrap_or_default());
        let locks = machines.sections_of(&c.transitions, &c.fqn);
        if let Some(own) = out.iter_mut().find(|t| t.name == c.fqn && t.machine == machine && t.process == process) {
            merge(&mut own.locks, &locks);
            continue;
        }
        let cpus = machines
            .processes
            .get(&(machine.clone(), process.clone()))
            .map(|(cpus, _)| cpus.iter().filter_map(|n| usize::try_from(*n).ok()).collect::<Vec<_>>())
            .filter(|cpus| !cpus.is_empty());
        out.push(Task {
            name: c.fqn.clone(),
            machine,
            process,
            realtime: false,
            streams: Err("it makes transitions, when they are asked".into()),
            deadline: None,
            priority: 0,
            cpus,
            cost: None,
            locks,
            jitter: Duration::ZERO,
            switch: Duration::ZERO,
            blocking: Ok(Duration::ZERO),
            rigor: false,
        });
    }
    for mut whole in chains.into_values() {
        if let Some((clock, gaps)) = streams_of.remove(&whole.name) {
            whole.streams = gaps.into_iter().collect::<Result<Vec<Duration>, String>>().map(|mut all| {
                all.extend(clock);
                all.sort();
                all
            });
        }
        out.push(whole);
    }
    out.sort_by(|a, b| a.name.cmp(&b.name).then(a.machine.cmp(&b.machine)));
    blocking(&mut out);
    out
}

/// The blocking of each task (D-139), by priority inheritance without nesting: once per
/// guarded state that a holder of less priority holds and that it, or one at least as high,
/// uses; at most once per holder of less priority. The smaller of the two sums; a family
/// (`nav_state*`, D-150) is any number of states: only the second bounds it. Unknown when a
/// holder's section is not declared, when a state has no declared users (any thread may hold
/// it), or when its users are not all on the one processor of the task (blocking across
/// processors is outside the model).
fn blocking(tasks: &mut [Task]) {
    let snapshot: Vec<Task> = tasks.to_vec();
    for t in tasks.iter_mut().filter(|t| t.realtime) {
        let same = |o: &&Task| o.machine == t.machine && o.process == t.process && o.name != t.name;
        // The states that can block it: its own, and those of one at or above it.
        let mut reach: BTreeSet<&str> = t.locks.iter().map(|l| l.name.as_str()).collect();
        for o in snapshot.iter().filter(same).filter(|o| o.realtime && o.priority >= t.priority) {
            reach.extend(o.locks.iter().map(|l| l.name.as_str()));
        }
        let lower: Vec<&Task> =
            snapshot.iter().filter(same).filter(|o| !o.realtime || o.priority < t.priority).collect();
        let mut by_lock: BTreeMap<&str, Duration> = BTreeMap::new();
        let mut by_task = Duration::ZERO;
        let mut families = false;
        let mut unknown: Vec<String> = Vec::new();
        let here = t.cpu();
        // Only states some holder below it holds can block it.
        let held_below: BTreeSet<&str> =
            lower.iter().flat_map(|j| j.locks.iter().map(|l| l.name.as_str())).filter(|g| reach.contains(g)).collect();
        for g in &held_below {
            let users: Vec<&Task> = snapshot
                .iter()
                .filter(|o| o.machine == t.machine && o.process == t.process)
                .filter(|o| o.locks.iter().any(|l| l.name == *g))
                .collect();
            let alone_here = |o: &&Task| here.is_some() && o.cpu() == here;
            if users.iter().any(|o| o.locks.iter().any(|l| l.name == *g && l.open)) {
                unknown.push(format!("'{g}' has no declared users: any thread of its process may hold it"));
            } else if !users.iter().all(alone_here) {
                unknown.push(format!("'{g}' is used by threads not all on its one processor: outside the model"));
            }
        }
        for j in &lower {
            let mut longest = Duration::ZERO;
            for lock in j.locks.iter().filter(|l| reach.contains(l.name.as_str())) {
                match lock.max_hold {
                    Some(h) => {
                        families |= lock.name.ends_with('*');
                        longest = longest.max(h);
                        let e = by_lock.entry(lock.name.as_str()).or_default();
                        *e = (*e).max(h);
                    }
                    None => unknown.push(format!(
                        "how long {} holds '{}' is not declared (max_hold in its code, or sections: in the file)",
                        j.name, lock.name
                    )),
                }
            }
            by_task += longest;
        }
        unknown.sort();
        unknown.dedup();
        t.blocking = if !unknown.is_empty() {
            Err(unknown.join("; "))
        } else if families {
            Ok(by_task)
        } else {
            Ok(by_task.min(by_lock.values().sum()))
        };
    }
}

// The most iterations of the recurrence: past them the bound is unknown, never a number.
const MOST_ITERATIONS: u32 = 100_000;

/// The response of `task` among `others` on its processor, by fixed priorities: its cost
/// once per stream of its own (at most one step of each waits within its deadline), its
/// blocking, and the cost of every task at or above its priority that may run there each time
/// it comes (equal priorities do not preempt each other under FIFO: counted as interference,
/// a bound that holds). In integer nanoseconds, with a bounded number of iterations.
pub fn response(task: &Task, others: &[&Task]) -> Outcome {
    let unknown = |why: String| Outcome::Unknown(why);
    let Some(cpu) = task.cpu() else {
        return unknown("not tied to one processor (cpu() for it, or cpus: of its process)".into());
    };
    // Woken by data or requests with nothing that bounds it: said, never the look of its cycles.
    let Some(deadline) = task.deadline else {
        return unknown(
            "woken by data or requests with neither at_most nor a deadline: how often it comes and when it must \
             end are not known"
                .into(),
        );
    };
    let streams = match &task.streams {
        Ok(s) => s.clone(),
        Err(e) => return unknown(e.clone()),
    };
    let Some(shortest) = streams.iter().min().copied() else { return unknown("no arrival".into()) };
    if deadline > shortest {
        return unknown(format!(
            "its deadline {} is longer than the least time between its activations {} (D > T): outside the model",
            duration_text(deadline),
            duration_text(shortest)
        ));
    }
    let blocking = match &task.blocking {
        Ok(b) => *b,
        Err(e) => return unknown(e.clone()),
    };
    let ns = |d: Duration| d.as_nanos();
    let paid = |t: &Task| t.cost.map(|(c, _)| ns(c) + 2 * ns(t.switch));
    let Some(cost) = paid(task) else {
        return unknown("its cost is not known (Schedule::budget, budgets: in the file)".into());
    };
    let mut above: Vec<(u128, Vec<u128>, u128)> = Vec::new();
    for o in others.iter().filter(|o| o.realtime && o.name != task.name && o.priority >= task.priority) {
        if !o.may_run_on(cpu) {
            continue;
        }
        let Some(c) = paid(o) else {
            return unknown(format!("the cost of {}, which may run before it, is not known", o.name));
        };
        match &o.streams {
            Ok(s) => above.push((c, s.iter().map(|d| ns(*d).max(1)).collect(), ns(o.jitter))),
            Err(e) => return unknown(format!("{}, which may run before it: {e}", o.name)),
        }
    }
    // w = n C + B + sum of ceil((w + Jj) / Tjk) Cj; R = J + w.
    let own = cost * streams.len() as u128 + ns(blocking);
    let (deadline, jitter) = (ns(deadline), ns(task.jitter));
    let as_duration = |n: u128| Duration::from_nanos(u64::try_from(n).unwrap_or(u64::MAX));
    let mut w = own;
    for _ in 0..MOST_ITERATIONS {
        let interference: u128 =
            above.iter().map(|(c, ts, j)| ts.iter().map(|t| (w + j).div_ceil(*t) * c).sum::<u128>()).sum();
        let next = own + interference;
        if jitter + next > deadline {
            return Outcome::Fail(format!(
                "with what may run before it there, it may take {} or longer",
                duration_text(as_duration(jitter + next))
            ));
        }
        if next == w {
            return Outcome::Pass(as_duration(jitter + w));
        }
        w = next;
    }
    unknown("the response did not settle".into())
}

// Utilization of tasks whose cost and arrival are known.
fn utilization<'a>(tasks: impl Iterator<Item = &'a Task>) -> f64 {
    tasks
        .filter_map(|t| {
            let (c, _) = t.cost?;
            let streams = t.streams.as_ref().ok()?;
            Some(streams.iter().map(|p| c.as_secs_f64() / p.as_secs_f64()).sum::<f64>())
        })
        .sum()
}

fn where_(machine: &str) -> String {
    if machine.is_empty() {
        "this computer".to_string()
    } else {
        machine.to_string()
    }
}

/// The verdict on every property of every machine: each processor that is there, the
/// utilization of each processor and of each machine, and the response of each task.
pub fn analyse(cs: &[Component], machines: &Machines, on: &BTreeMap<String, OnData>, rigor: &Rigor) -> Vec<Property> {
    let tasks = tasks_with(cs, machines, on, rigor);
    let mut out = Vec::new();
    let mut by_machine: BTreeMap<&str, Vec<&Task>> = BTreeMap::new();
    for t in tasks.iter().filter(|t| t.realtime) {
        by_machine.entry(t.machine.as_str()).or_default().push(t);
    }
    for (machine, ts) in &by_machine {
        let at = where_(machine);
        let cores = machines.cores.get(*machine).copied();
        if let Some(n) = cores {
            for t in ts {
                if let Some(c) = t.cpus.iter().flatten().copied().find(|c| *c >= n as usize) {
                    out.push(Property {
                        subject: t.name.clone(),
                        property: "processor",
                        verdict: Verdict::Fail,
                        rigor: true,
                        text: format!("{} is tied to processor {c} of {at}, which has {n} (0 to {})", t.name, n - 1),
                    });
                }
            }
        }
        let mut pinned: BTreeMap<usize, Vec<&Task>> = BTreeMap::new();
        for t in ts {
            if let Some(c) = t.cpu() {
                pinned.entry(c).or_default().push(t);
            }
        }
        for (core, on_core) in &pinned {
            let u = utilization(on_core.iter().copied());
            if u > 1.0 {
                let parts: Vec<String> = on_core
                    .iter()
                    .filter_map(|t| {
                        let (c, _) = t.cost?;
                        Some(format!("{} {}/{}", t.name, duration_text(c), duration_text(t.period()?)))
                    })
                    .collect();
                out.push(Property {
                    subject: format!("processor {core} of {at}"),
                    property: "utilization",
                    verdict: Verdict::Fail,
                    rigor: on_core.iter().any(|t| t.rigor),
                    text: format!("processor {core} of {at}: utilization {u:.2} (more than 1): {}", parts.join(", ")),
                });
            }
        }
        if ts.iter().any(|t| t.cpu().is_none()) {
            let u = utilization(ts.iter().copied());
            if let Some(n) = cores.filter(|n| u > f64::from(*n)) {
                out.push(Property {
                    subject: at.clone(),
                    property: "utilization",
                    verdict: Verdict::Fail,
                    rigor: ts.iter().any(|t| t.rigor),
                    text: format!("{at}: real-time utilization {u:.2} with {n} processors: it does not fit"),
                });
            }
        }
        for t in ts {
            let (verdict, text) = match response(t, ts) {
                Outcome::Pass(r) if t.cost.is_some_and(|(_, s)| s == Source::Measured) => (
                    Verdict::Unknown,
                    format!(
                        "{} of {at}: not proven: its cost is the longest step seen, not a guarantee (R {} with it)",
                        t.name,
                        duration_text(r)
                    ),
                ),
                Outcome::Pass(r) => (Verdict::Pass, format!("{} of {at}: R {}", t.name, duration_text(r))),
                Outcome::Fail(why) => (
                    Verdict::Fail,
                    format!(
                        "{} on processor {} of {at} can miss its deadline of {}: {why}",
                        t.name,
                        t.cpu().unwrap_or_default(),
                        t.deadline.map_or_else(|| "none".to_string(), duration_text)
                    ),
                ),
                Outcome::Unknown(why) => (Verdict::Unknown, format!("{} of {at}: not proven: {why}", t.name)),
            };
            out.push(Property { subject: t.name.clone(), property: "response", verdict, rigor: t.rigor, text });
        }
    }
    out
}

/// What the analysis finds, as findings: each property that fails or is not proven (an error
/// if demanded, advice if not), and, for each processor, its table.
pub fn check(cs: &[Component], machines: &Machines, on: &BTreeMap<String, OnData>, rigor: &Rigor) -> Vec<Finding> {
    let tasks = tasks_with(cs, machines, on, rigor);
    let mut out: Vec<Finding> = analyse(cs, machines, on, rigor)
        .iter()
        .filter(|p| p.verdict != Verdict::Pass)
        .filter_map(Property::finding)
        .collect();
    // A section per holder of a holder the system does not have: a name mistaken.
    if !cs.is_empty() {
        let mut known: BTreeSet<String> = BTreeSet::new();
        for c in cs {
            if !c.transitions.is_empty() {
                known.insert(c.fqn.clone());
            }
            for y in &c.cycles {
                known.insert(y.contract.identity.name());
                known.extend(y.contract.chains.iter().cloned());
            }
        }
        for (state, by) in &machines.sections_by {
            for holder in by.keys().filter(|h| !known.contains(*h)) {
                out.push(warning(format!(
                    "sections.{state}.{holder}: no activity, chain or thread of a component of the system is called \
                     {holder} (named as crom ps names them)"
                )));
            }
        }
    }
    let rt: Vec<&Task> = tasks.iter().filter(|t| t.realtime).collect();
    let mut by_machine: BTreeMap<&str, Vec<&Task>> = BTreeMap::new();
    for t in &rt {
        by_machine.entry(t.machine.as_str()).or_default().push(t);
    }
    for (machine, ts) in by_machine {
        let at = where_(machine);
        // Declared and watched: a real-time cycle seen starting later than the jitter of its
        // machine says the response times are optimistic (--live).
        if let Some(declared) = machines.timing_of(machine) {
            let mut late: Vec<(Duration, String)> = cs
                .iter()
                .flat_map(|c| c.cycles.iter())
                .filter(|y| y.contract.identity.machine.as_deref().unwrap_or_default() == machine && y.realtime())
                .filter_map(|y| y.measured_late.map(|l| (l, y.contract.identity.name())))
                .filter(|(l, _)| *l > declared.jitter)
                .collect();
            late.sort_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
            if !late.is_empty() {
                let seen: Vec<String> = late.iter().map(|(l, n)| format!("{n} {}", duration_text(*l))).collect();
                out.push(warning(format!(
                    "real-time cycles of {at} started later than its declared jitter of {}: {} (the response times \
                     are optimistic: measure it again, timing: jitter)",
                    duration_text(declared.jitter),
                    seen.join(", ")
                )));
            }
        }
        // Not declared, they count as nothing: said once, where processors are analysed.
        if machines.timing_of(machine).is_none() && ts.iter().any(|t| t.cpu().is_some()) {
            out.push(Finding::note(format!(
                "{at}: the jitter of activations and the cost of a switch are not declared: the response times leave \
                 them out (timing: in the file)"
            )));
        }
        let mut pinned: BTreeMap<usize, Vec<&Task>> = BTreeMap::new();
        for t in &ts {
            if let Some(c) = t.cpu() {
                pinned.entry(c).or_default().push(t);
            }
        }
        for (core, on_core) in &pinned {
            let u = utilization(on_core.iter().copied());
            let mut lines = vec![format!(
                "processor {core} of {at}: {} real-time activit{}, utilization {u:.2}",
                on_core.len(),
                if on_core.len() == 1 { "y" } else { "ies" }
            )];
            let mut sorted = on_core.clone();
            sorted.sort_by(|a, b| b.priority.cmp(&a.priority).then(a.name.cmp(&b.name)));
            for t in &sorted {
                let cost = t.cost.map_or("C ?".to_string(), |(c, s)| format!("C {} ({})", duration_text(c), s.word()));
                let mut extra = String::new();
                for (word, d) in [("B", t.blocking.clone().unwrap_or_default()), ("J", t.jitter)] {
                    if !d.is_zero() {
                        extra.push_str(&format!(", {word} {}", duration_text(d)));
                    }
                }
                let period = t.period().map_or("?".to_string(), duration_text);
                let said = match response(t, &ts) {
                    Outcome::Pass(r) if t.cost.is_some_and(|(_, s)| s == Source::Measured) => {
                        format!("R {} (measured, not a guarantee)", duration_text(r))
                    }
                    Outcome::Pass(r) => format!("R {}", duration_text(r)),
                    Outcome::Fail(_) => "can miss its deadline".to_string(),
                    Outcome::Unknown(_) => "not proven".to_string(),
                };
                let deadline = t.deadline.map_or_else(|| "?".to_string(), duration_text);
                lines.push(format!("  {}  {cost}, T {period}, D {deadline}{extra}: {said}", t.name));
            }
            out.push(Finding::note(lines.join("\n    ")));
            // Equal priorities on one processor do not preempt each other.
            let mut by_priority: BTreeMap<i32, Vec<&str>> = BTreeMap::new();
            for t in on_core {
                by_priority.entry(t.priority).or_default().push(&t.name);
            }
            for (p, names) in by_priority.into_iter().filter(|(_, n)| n.len() > 1) {
                out.push(Finding::note(format!(
                    "processor {core} of {at}: {} share priority {p}: they do not preempt each other, the one that \
                     comes first ends first",
                    names.join(", ")
                )));
            }
        }
        // A process asked to run above what CROM gives its activities.
        for ((m, process), (_, realtime)) in &machines.processes {
            let Some(asked) = realtime.filter(|_| m == machine) else { continue };
            let below: Vec<String> = ts
                .iter()
                .filter(|t| t.process == *process && i64::from(asked) > i64::from(t.priority))
                .map(|t| format!("{} ({})", t.name, t.priority))
                .collect();
            if !below.is_empty() {
                out.push(warning(format!(
                    "process {process} of {at} runs at realtime {asked}, above what its activities get from their \
                     deadlines: {}",
                    below.join(", ")
                )));
            }
        }
    }
    out
}

/// The response of each thread, proven or not, with why: what the chains are built from.
pub fn responses(
    cs: &[Component],
    machines: &Machines,
    on: &BTreeMap<String, OnData>,
    rigor: &Rigor,
) -> BTreeMap<String, Outcome> {
    let tasks = tasks_with(cs, machines, on, rigor);
    let rt: Vec<&Task> = tasks.iter().filter(|t| t.realtime).collect();
    let mut out = BTreeMap::new();
    for t in &tasks {
        let outcome = match (t.realtime, t.cost) {
            (false, _) => Outcome::Unknown("not real time: its response is not analysed".into()),
            (true, Some((_, Source::Measured))) => {
                Outcome::Unknown("its cost is the longest step seen, not a guarantee".into())
            }
            _ => {
                let same: Vec<&Task> = rt.iter().copied().filter(|o| o.machine == t.machine).collect();
                response(t, &same)
            }
        };
        out.insert(t.name.clone(), outcome);
    }
    out
}
