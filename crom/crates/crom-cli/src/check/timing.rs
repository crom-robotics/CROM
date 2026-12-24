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
//! was measured). What CROM itself adds is counted too (D-139): the blocking of the guarded
//! states shared with activities of less priority, the jitter of each activation and the
//! cost of switching to and from each step, all declared and all watched as they run.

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

/// One real-time task: an activity, or a chain (its stages one after the other).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Task {
    /// The activity (`/component`, `/component:name`) or `chain <name> of <process>`.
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
    /// Its process (`process p`): a guarded state is of one process.
    pub process: String,
    /// The guarded states it uses, and the most each is held where declared.
    pub locks: Vec<(String, Option<Duration>)>,
    /// How late it may be woken after its time: of the machine, and, woken by data, the
    /// deadline of who writes it.
    pub jitter: Duration,
    /// What switching to it and away from it costs, once each way.
    pub switch: Duration,
    /// The longest it waits for sections of less priority (filled by [`tasks`]).
    pub blocking: Duration,
    /// The guarded states whose most is not declared: its blocking is not known.
    pub blocking_unknown: Vec<String>,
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
    /// `timing:` of each machine; the empty name, of the file for all (and this computer).
    pub timing: BTreeMap<String, Timing>,
}

impl Machines {
    fn timing_of(&self, machine: &str) -> Option<Timing> {
        self.timing.get(machine).or_else(|| self.timing.get("")).copied()
    }
}

// The activity a cycle is, as the schedule and the budgets name it.
fn activity(c: &Component, name: Option<&str>) -> String {
    name.map_or_else(|| c.fqn.clone(), |n| format!("{}:{n}", c.fqn))
}

fn priority(deadline: Duration) -> i32 {
    crom::rt::priority_for(crom_shm::ns_of(deadline))
}

/// The real-time tasks of the components: one per activity, one per chain. `on` gives, for
/// an activity woken by data, the topic that wakes it.
pub fn tasks(cs: &[Component], machines: &Machines, on: &BTreeMap<String, String>) -> Vec<Task> {
    let process_of = |c: &Component| {
        let process = c.from.strip_prefix("process ").unwrap_or_default().to_string();
        machines.processes.get(&(c.machine.clone().unwrap_or_default(), process))
    };
    let mut out: Vec<Task> = Vec::new();
    // Chains, by machine, process and name: one task whose cost is that of all its stages.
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
            // Woken by data: as often as the data comes, at most as often as it is written, and
            // as late as its writer may end (its deadline bounds its response).
            let writers: Vec<&super::Cycle> = on
                .get(&name)
                .map(|topic| cs.iter().filter(|w| w.has("outputs", topic)).flat_map(|w| w.cycles.iter()).collect())
                .unwrap_or_default();
            let period = writers.iter().map(|w| w.period).min().map_or(y.period, |p| p.min(y.period));
            let data_jitter = writers.iter().min_by_key(|w| w.period).map_or(Duration::ZERO, |w| w.deadline);
            let timing = machines.timing_of(&machine).unwrap_or_default();
            let locks = y
                .shares
                .iter()
                .map(|g| (g.clone(), machines.sections.get(g).or_else(|| y.holds.get(g)).copied()))
                .collect();
            let task = Task {
                name,
                machine: machine.clone(),
                period,
                deadline: y.deadline,
                priority: priority(y.deadline),
                cpu,
                cost,
                process: c.from.clone(),
                locks,
                jitter: timing.jitter + data_jitter,
                switch: timing.switch,
                blocking: Duration::ZERO,
                blocking_unknown: Vec::new(),
            };
            match &y.in_chain {
                None => out.push(task),
                Some(l) => {
                    let key = (machine.clone(), c.from.clone(), l.clone());
                    let process = c.from.strip_prefix("process ").unwrap_or(&c.from).to_string();
                    let whole = loops.entry(key).or_insert_with(|| Task {
                        name: format!("chain {l} of {process}"),
                        cost: Some((Duration::ZERO, Source::File)),
                        ..task.clone()
                    });
                    // The chain runs at its fastest stage, by the deadline of its strictest;
                    // every stage counted in every cycle: a bound that holds.
                    whole.period = whole.period.min(task.period);
                    whole.deadline = whole.deadline.min(task.deadline);
                    whole.priority = priority(whole.deadline);
                    whole.cpu = whole.cpu.or(task.cpu);
                    whole.cost = match (whole.cost, task.cost) {
                        (Some((a, s)), Some((b, t))) => Some((a + b, s.max(t))),
                        _ => None,
                    };
                    whole.jitter = whole.jitter.max(task.jitter);
                    for lock in task.locks {
                        if !whole.locks.iter().any(|(n, _)| *n == lock.0) {
                            whole.locks.push(lock);
                        }
                    }
                }
            }
        }
    }
    out.extend(loops.into_values());
    blocking(&mut out);
    out
}

/// The blocking of each task (D-139), by the protocol of priority inheritance without
/// nesting: once per guarded state that one of less priority uses and that it, or one of at
/// least its priority, uses too (a holder raised above it blocks it as well), at most the
/// longest section of each; and at most once per task of less priority. The smaller of the
/// two sums, in its process (a guarded state is of one). A family (`nav_state*`, D-150) is any
/// number of states: only the second sum bounds it.
fn blocking(tasks: &mut [Task]) {
    let snapshot: Vec<Task> = tasks.to_vec();
    for t in tasks.iter_mut() {
        let same = |o: &&Task| o.machine == t.machine && o.process == t.process && o.name != t.name;
        let lower: Vec<&Task> = snapshot.iter().filter(same).filter(|o| o.priority < t.priority).collect();
        // The guarded states that can block it: used by one below it, and by it or one at or
        // above it (the ceiling of the state reaches it).
        let reaches = |g: &str| {
            t.locks.iter().any(|(n, _)| n == g)
                || snapshot.iter().filter(same).any(|o| o.priority >= t.priority && o.locks.iter().any(|(n, _)| n == g))
        };
        let mut by_lock: BTreeMap<&str, Duration> = BTreeMap::new();
        let mut by_task = Duration::ZERO;
        let mut families = false;
        let mut unknown: Vec<String> = Vec::new();
        for j in &lower {
            let mut longest = Duration::ZERO;
            for (g, hold) in j.locks.iter().filter(|(g, _)| reaches(g)) {
                match hold {
                    Some(h) => {
                        families |= g.ends_with('*');
                        longest = longest.max(*h);
                        let e = by_lock.entry(g.as_str()).or_default();
                        *e = (*e).max(*h);
                    }
                    None if !unknown.contains(g) => unknown.push(g.clone()),
                    None => {}
                }
            }
            by_task += longest;
        }
        t.blocking = if families { by_task } else { by_task.min(by_lock.values().sum()) };
        t.blocking_unknown = unknown;
    }
}

/// The response time of `task` among `others` on its processor, by fixed priorities: its
/// cost and that of every task at or above its priority each time it comes (equal
/// priorities do not preempt each other under FIFO: counted as interference, a bound that
/// holds). `None` if it goes past the deadline, or a cost is not known.
pub fn response(task: &Task, others: &[&Task]) -> Option<Duration> {
    if !task.blocking_unknown.is_empty() {
        return None;
    }
    // Each step pays a switch to it and one away from it.
    let paid = |t: &Task| t.cost.map(|(c, _)| c + t.switch * 2);
    let cost = paid(task)?;
    let above: Vec<(Duration, Duration, Duration)> = others
        .iter()
        .filter(|o| o.priority >= task.priority && o.name != task.name)
        .map(|o| paid(o).map(|c| (c, o.period, o.jitter)))
        .collect::<Option<_>>()?;
    // w = C + B + sum of ceil((w + Jj) / Tj) Cj; R = J + w.
    let mut w = cost + task.blocking;
    loop {
        let interference: Duration = above
            .iter()
            .map(|(c, t, j)| {
                let n = (w + *j).as_nanos().div_ceil(t.as_nanos().max(1));
                c.saturating_mul(u32::try_from(n).unwrap_or(u32::MAX))
            })
            .sum();
        let next = cost + task.blocking + interference;
        if task.jitter + next > task.deadline {
            return None;
        }
        if next == w {
            return Some(task.jitter + w);
        }
        w = next;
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
        // Sections whose most is not declared: the blocking they cause is not known.
        let mut undeclared: Vec<String> = Vec::new();
        for t in &ts {
            for g in &t.blocking_unknown {
                if !undeclared.contains(g) {
                    undeclared.push(g.clone());
                }
            }
        }
        if !undeclared.is_empty() {
            out.push(warning(format!(
                "guarded state{} {} of {at} without a declared most held, not guaranteed: what waits for {} is not \
                 known (max_hold in its code, or sections: in the file)",
                if undeclared.len() == 1 { "" } else { "s" },
                undeclared.iter().map(|g| format!("'{g}'")).collect::<Vec<_>>().join(", "),
                if undeclared.len() == 1 { "it" } else { "them" }
            )));
        }
        // Declared and watched: a real-time cycle seen starting later than the jitter of its
        // machine says the response times are optimistic (--live).
        if let Some(declared) = machines.timing_of(machine) {
            let mut late: Vec<(Duration, String)> = cs
                .iter()
                .filter(|c| c.machine.as_deref().unwrap_or_default() == machine)
                .flat_map(|c| {
                    c.cycles
                        .iter()
                        .filter(|y| y.realtime)
                        .filter_map(move |y| y.measured_late.map(|l| (l, activity(c, y.name.as_deref()))))
                })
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
        if machines.timing_of(machine).is_none() && ts.iter().any(|t| t.cpu.is_some()) {
            out.push(Finding {
                level: Level::Note,
                text: format!(
                    "{at}: the jitter of activations and the cost of a switch are not declared: the response times \
                     leave them out (timing: in the file)"
                ),
            });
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
                // What CROM adds, where it adds anything.
                let mut extra = String::new();
                for (word, d) in [("B", t.blocking), ("J", t.jitter)] {
                    if !d.is_zero() {
                        extra.push_str(&format!(", {word} {}", duration_text(d)));
                    }
                }
                match (t.cost, response(t, on_core)) {
                    _ if !t.blocking_unknown.is_empty() => lines.push(format!(
                        "  {}  {cost}: not known (the most {} is held is not declared)",
                        t.name,
                        t.blocking_unknown.iter().map(|g| format!("'{g}'")).collect::<Vec<_>>().join(", ")
                    )),
                    (Some(_), Some(r)) => lines.push(format!(
                        "  {}  {cost}, T {}, D {}{extra}: R {}",
                        t.name,
                        duration_text(t.period),
                        duration_text(t.deadline),
                        duration_text(r)
                    )),
                    (Some(_), None) if on_core.iter().all(|o| o.cost.is_some()) => out.push(error(format!(
                        "{} on processor {core} of {at} can miss its deadline of {}: with what runs before it there \
                         ({cost}, T {}{extra}), it may take longer",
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
