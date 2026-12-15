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
//! runs (D-99): response-time analysis of fixed priorities, core by core, with the
//! priorities CROM gives (from the deadlines) and the cost of each step (a budget, or what
//! was measured).

use super::{duration_text, error, warning, Component, Finding, Level};
use std::collections::BTreeMap;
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

/// One real-time task: an activity, or a loop (its stages one after the other).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Task {
    /// The activity (`/component`, `/component:name`) or `loop <name> of <process>`.
    pub name: String,
    /// Its machine (empty: this computer).
    pub machine: String,
    /// Time between two of its cycles (for one woken by data, the period of the writer).
    pub period: Duration,
    /// How long a cycle may take.
    pub deadline: Duration,
    /// Its `SCHED_FIFO` priority, from the deadline.
    pub priority: i32,
    /// The processor it is tied to.
    pub cpu: Option<usize>,
    /// What its step costs, and how that is known.
    pub cost: Option<(Duration, Source)>,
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
}

// The activity a cycle is, as the schedule and the budgets name it.
fn activity(c: &Component, name: Option<&str>) -> String {
    name.map_or_else(|| c.fqn.clone(), |n| format!("{}:{n}", c.fqn))
}

fn priority(deadline: Duration) -> i32 {
    crom_shm::rt::priority_for(u64::try_from(deadline.as_nanos()).unwrap_or(u64::MAX))
}

/// The real-time tasks of the components: one per activity, one per loop. `on` gives, for
/// an activity woken by data, the topic that wakes it.
pub fn tasks(cs: &[Component], machines: &Machines, on: &BTreeMap<String, String>) -> Vec<Task> {
    let process_of = |c: &Component| {
        let process = c.from.strip_prefix("process ").unwrap_or_default().to_string();
        machines.processes.get(&(c.machine.clone().unwrap_or_default(), process))
    };
    let mut out: Vec<Task> = Vec::new();
    // Loops, by machine, process and name: one task whose cost is that of all its stages.
    let mut loops: BTreeMap<(String, String, String), Task> = BTreeMap::new();
    for c in cs {
        let machine = c.machine.clone().unwrap_or_default();
        let declared = process_of(c);
        for y in c.cycles.iter().filter(|y| y.realtime) {
            let name = activity(c, y.name.as_deref());
            let cost = machines
                .budgets
                .get(&name)
                .map(|d| (*d, Source::File))
                .or(y.budget.map(|d| (d, Source::Budget)))
                .or(y.measured.map(|d| (d, Source::Measured)));
            // Its processor: its own, or the only one its process may use.
            let cpu = y.cpu.or_else(|| match declared.map(|d| d.0.as_slice()) {
                Some([only]) => usize::try_from(*only).ok(),
                _ => None,
            });
            // Woken by data: as often as the data comes, at most as often as it is written.
            let period = on
                .get(&name)
                .and_then(|topic| {
                    cs.iter().filter(|w| w.has("outputs", topic)).flat_map(|w| w.cycles.iter().map(|y| y.period)).min()
                })
                .map_or(y.period, |p| p.min(y.period));
            let task = Task {
                name,
                machine: machine.clone(),
                period,
                deadline: y.deadline,
                priority: priority(y.deadline),
                cpu,
                cost,
            };
            match &y.in_loop {
                None => out.push(task),
                Some(l) => {
                    let key = (machine.clone(), c.from.clone(), l.clone());
                    let process = c.from.strip_prefix("process ").unwrap_or(&c.from).to_string();
                    let whole = loops.entry(key).or_insert_with(|| Task {
                        name: format!("loop {l} of {process}"),
                        cost: Some((Duration::ZERO, Source::File)),
                        ..task.clone()
                    });
                    // The loop runs at its fastest stage, by the deadline of its strictest;
                    // every stage counted in every cycle: a bound that holds.
                    whole.period = whole.period.min(task.period);
                    whole.deadline = whole.deadline.min(task.deadline);
                    whole.priority = priority(whole.deadline);
                    whole.cpu = whole.cpu.or(task.cpu);
                    whole.cost = match (whole.cost, task.cost) {
                        (Some((a, s)), Some((b, t))) => Some((a + b, s.max(t))),
                        _ => None,
                    };
                }
            }
        }
    }
    out.extend(loops.into_values());
    out
}

/// The response time of `task` among `others` on its processor, by fixed priorities: its
/// cost and that of every task at or above its priority each time it comes (equal
/// priorities do not preempt each other under FIFO: counted as interference, a bound that
/// holds). `None` if it goes past the deadline, or a cost is not known.
pub fn response(task: &Task, others: &[&Task]) -> Option<Duration> {
    let (cost, _) = task.cost?;
    let above: Vec<(Duration, Duration)> = others
        .iter()
        .filter(|o| o.priority >= task.priority && o.name != task.name)
        .map(|o| o.cost.map(|(c, _)| (c, o.period)))
        .collect::<Option<_>>()?;
    let mut r = cost;
    loop {
        let interference: Duration = above
            .iter()
            .map(|(c, t)| {
                let n = r.as_nanos().div_ceil(t.as_nanos().max(1));
                c.saturating_mul(u32::try_from(n).unwrap_or(u32::MAX))
            })
            .sum();
        let next = cost + interference;
        if next > task.deadline {
            return None;
        }
        if next == r {
            return Some(r);
        }
        r = next;
    }
}

fn utilization<'a>(tasks: impl Iterator<Item = &'a Task>) -> f64 {
    tasks.filter_map(|t| t.cost.map(|(c, _)| c.as_secs_f64() / t.period.as_secs_f64())).sum()
}

fn where_(machine: &str) -> String {
    if machine.is_empty() {
        "this computer".to_string()
    } else {
        machine.to_string()
    }
}

/// What the analysis finds: for each machine, its processors one by one.
pub fn check(cs: &[Component], machines: &Machines, on: &BTreeMap<String, String>) -> Vec<Finding> {
    let tasks = tasks(cs, machines, on);
    let mut out = Vec::new();
    let mut by_machine: BTreeMap<&str, Vec<&Task>> = BTreeMap::new();
    for t in &tasks {
        by_machine.entry(t.machine.as_str()).or_default().push(t);
    }
    for (machine, ts) in by_machine {
        let at = where_(machine);
        let cores = machines.cores.get(machine).copied();
        // Processors that are not there.
        if let Some(n) = cores {
            for t in ts.iter().filter(|t| t.cpu.is_some_and(|c| c >= n as usize)) {
                out.push(error(format!(
                    "{} is tied to processor {} of {at}, which has {n} (0 to {})",
                    t.name,
                    t.cpu.unwrap_or_default(),
                    n - 1
                )));
            }
        }
        let costless: Vec<&str> = ts.iter().filter(|t| t.cost.is_none()).map(|t| t.name.as_str()).collect();
        if !costless.is_empty() {
            out.push(warning(format!(
                "{} real-time activit{} of {at} without a budget, not guaranteed: {} (Schedule::budget, budgets: \
                 in the file, or crom check --live)",
                costless.len(),
                if costless.len() == 1 { "y" } else { "ies" },
                costless.join(", ")
            )));
        }
        let pinned: BTreeMap<usize, Vec<&Task>> =
            ts.iter().filter_map(|t| t.cpu.map(|c| (c, *t))).fold(BTreeMap::new(), |mut m, (c, t)| {
                m.entry(c).or_insert_with(Vec::new).push(t);
                m
            });
        let free: Vec<&Task> = ts.iter().filter(|t| t.cpu.is_none()).copied().collect();
        // Each processor: utilization, and the response of each task against its deadline.
        for (core, on_core) in &pinned {
            let u = utilization(on_core.iter().copied());
            if u > 1.0 {
                let parts: Vec<String> = on_core
                    .iter()
                    .filter_map(|t| {
                        t.cost.map(|(c, _)| format!("{} {}/{}", t.name, duration_text(c), duration_text(t.period)))
                    })
                    .collect();
                out.push(error(format!(
                    "processor {core} of {at}: utilization {u:.2} (more than 1): {}",
                    parts.join(", ")
                )));
                continue;
            }
            let mut lines = vec![format!(
                "processor {core} of {at}: {} real-time activit{}, utilization {u:.2}",
                on_core.len(),
                if on_core.len() == 1 { "y" } else { "ies" }
            )];
            let mut sorted = on_core.clone();
            sorted.sort_by(|a, b| b.priority.cmp(&a.priority).then(a.name.cmp(&b.name)));
            for t in &sorted {
                let cost = t.cost.map_or("C ?".to_string(), |(c, s)| format!("C {} ({})", duration_text(c), s.word()));
                match (t.cost, response(t, on_core)) {
                    (Some(_), Some(r)) => lines.push(format!(
                        "  {}  {cost}, T {}, D {}: R {}",
                        t.name,
                        duration_text(t.period),
                        duration_text(t.deadline),
                        duration_text(r)
                    )),
                    (Some(_), None) if on_core.iter().all(|o| o.cost.is_some()) => out.push(error(format!(
                        "{} on processor {core} of {at} can miss its deadline of {}: with what runs before it there \
                         ({cost}, T {}), it may take longer",
                        t.name,
                        duration_text(t.deadline),
                        duration_text(t.period)
                    ))),
                    _ => lines.push(format!("  {}  {cost}: not known (a cost before it is not known)", t.name)),
                }
            }
            out.push(Finding { level: Level::Note, text: lines.join("\n    ") });
            // Equal priorities on one processor do not preempt each other.
            let mut by_priority: BTreeMap<i32, Vec<&str>> = BTreeMap::new();
            for t in on_core {
                by_priority.entry(t.priority).or_default().push(&t.name);
            }
            for (p, names) in by_priority.into_iter().filter(|(_, n)| n.len() > 1) {
                out.push(Finding {
                    level: Level::Note,
                    text: format!(
                        "processor {core} of {at}: {} share priority {p}: they do not preempt each other, the one \
                         that comes first ends first",
                        names.join(", ")
                    ),
                });
            }
        }
        // Not tied: Linux puts them where it can; no exact bound for that.
        if !free.is_empty() {
            let u = utilization(free.iter().copied().chain(pinned.values().flatten().copied()));
            if let Some(n) = cores.filter(|n| u > f64::from(*n)) {
                out.push(error(format!("{at}: real-time utilization {u:.2} with {n} processors: it does not fit")));
            }
            let names: Vec<&str> = free.iter().map(|t| t.name.as_str()).collect();
            if !pinned.is_empty() {
                out.push(warning(format!(
                    "{} of {at} not tied to a processor while others are: it may land where one of more priority \
                     runs (cpu() for each)",
                    names.join(", ")
                )));
            } else if free.iter().all(|t| t.cost.is_some()) {
                out.push(warning(format!(
                    "{at}: real-time utilization {u:.2}, but {} not tied to processors: not guaranteed (cpu() for each \
                     and crom check proves it)",
                    names.join(", ")
                )));
            }
        }
        // A process asked to run above what CROM gives its activities.
        for ((m, process), (_, realtime)) in &machines.processes {
            let Some(asked) = realtime.filter(|_| m == machine) else { continue };
            let below: Vec<String> = ts
                .iter()
                .filter(|t| {
                    cs.iter().any(|c| {
                        c.from == format!("process {process}")
                            && (t.name == c.fqn || t.name.starts_with(&format!("{}:", c.fqn)))
                    }) && i64::from(asked) > i64::from(t.priority)
                })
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

/// The response time of each analysed activity (for the chains), where it is known.
pub fn responses(cs: &[Component], machines: &Machines, on: &BTreeMap<String, String>) -> BTreeMap<String, Duration> {
    let tasks = tasks(cs, machines, on);
    let mut out = BTreeMap::new();
    for t in tasks.iter().filter(|t| t.cpu.is_some()) {
        let same: Vec<&Task> = tasks.iter().filter(|o| o.machine == t.machine && o.cpu == t.cpu).collect();
        if let Some(r) = response(t, &same) {
            out.insert(t.name.clone(), r);
        }
    }
    out
}
