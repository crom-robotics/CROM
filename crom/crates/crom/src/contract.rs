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

//! What a cycle asks of its execution (D-167): who it is, how its thread runs, when its steps
//! come, its deadline and budget, the guarded states it holds, the ports it owns and the
//! chains it is part of. Built once when the cycle is made, from its [`Schedule`] and its
//! ports, with one set of conversions; the runtime runs by it, `--crom-describe` writes it
//! ([`ExecutionContract::write`]), `crom check` reads it back into this same type
//! ([`ExecutionContract::read`]) and the seal of a closed system covers it.

use crate::run::{period_of, period_of_hz, Miss, Realtime, Schedule, State, DAEMON_LOST_AFTER, MAX_MISS_WINDOW};
use crate::yaml::{quoted, unquoted, Yaml};
use crate::Stuck;
use crom_core::units::{duration, duration_text, Bare};
use std::fmt::Write as _;
use std::time::Duration;

/// Who a contract is of, as fields: never parsed back from text.
#[derive(Debug, Clone, PartialEq, Eq, Default, PartialOrd, Ord)]
pub struct Identity {
    /// The machine of `crom.system.yaml` it runs on, when known (`crom check` says it).
    pub machine: Option<String>,
    /// Its process in `crom.system.yaml`, when known (`crom check` says it).
    pub process: Option<String>,
    /// Its component, by its full name; empty for a cycle that only keeps time.
    pub component: String,
    /// Its name among the cycles of the component; `None` for the main one.
    pub activity: Option<String>,
}

impl Identity {
    /// How it is written: `/c` or `/c:activity`.
    pub fn name(&self) -> String {
        crom_core::names::Activity::name(&self.component, self.activity.as_deref())
    }
}

/// The real-time policy of the thread that runs it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, PartialOrd, Ord)]
pub enum Policy {
    /// Ordinary scheduling.
    #[default]
    Off,
    /// Real time if the system allows it, ordinary otherwise ([`Realtime::IfPermitted`]).
    Try,
    /// Real time, or it does not start ([`Realtime::Required`]).
    Required,
}

impl From<Realtime> for Policy {
    fn from(r: Realtime) -> Self {
        match r {
            Realtime::Off => Policy::Off,
            Realtime::IfPermitted => Policy::Try,
            Realtime::Required => Policy::Required,
        }
    }
}

impl From<Policy> for Realtime {
    fn from(p: Policy) -> Self {
        match p {
            Policy::Off => Realtime::Off,
            Policy::Try => Realtime::IfPermitted,
            Policy::Required => Realtime::Required,
        }
    }
}

impl Policy {
    /// How a description says it.
    pub fn word(self) -> &'static str {
        match self {
            Policy::Off => "off",
            Policy::Try => "try",
            Policy::Required => "required",
        }
    }

    fn from_word(word: &str) -> Option<Self> {
        [Policy::Off, Policy::Try, Policy::Required].into_iter().find(|p| p.word() == word)
    }
}

/// How the thread that runs it is scheduled.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Executor {
    /// Its real-time policy.
    pub policy: Policy,
    /// The processors it may run on; empty: any.
    pub cpus: Vec<usize>,
    /// Its `SCHED_FIFO` priority under real time; `None` with [`Policy::Off`].
    pub priority: Option<i32>,
}

/// What wakes a step besides a clock.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub enum Source {
    /// New data on its inputs (or on the topics of a trigger by data).
    Data,
    /// A request to a server it owns.
    Requests,
    /// A trigger raised by another step, by its name: one of a component, between threads
    /// (D-161), which wakes it wherever it waits.
    Trigger(String),
    /// A trigger of its chain or sequence, by its name (D-144): raised by a stage before it
    /// in the same cycle, it never wakes the thread, so it is never an arrival of its own.
    ChainTrigger(String),
}

impl Source {
    fn text(&self) -> String {
        match self {
            Source::Data => "data".into(),
            Source::Requests => "requests".into(),
            Source::Trigger(name) => format!("trigger {name}"),
            Source::ChainTrigger(name) => format!("chain trigger {name}"),
        }
    }

    fn from_text(text: &str) -> Option<Self> {
        let named = |prefix: &str| text.strip_prefix(prefix).filter(|n| !n.is_empty()).map(str::to_string);
        match text {
            "data" => Some(Source::Data),
            "requests" => Some(Source::Requests),
            _ => named("chain trigger ").map(Source::ChainTrigger).or_else(|| named("trigger ").map(Source::Trigger)),
        }
    }

    /// Whether it wakes the thread from outside its cycle: data, requests, a trigger of a
    /// component; not a trigger of its chain, raised inside the cycle the thread already runs.
    pub fn arrives(&self) -> bool {
        !matches!(self, Source::ChainTrigger(_))
    }
}

/// When its steps come.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Arrival {
    /// By its clock, every `period`.
    Periodic {
        /// Time between two steps.
        period: Duration,
    },
    /// Only for what wakes it, at least `min_gap` apart (`at_most`), or as often as it comes.
    Sporadic {
        /// The least time between two steps; `None`: not known.
        min_gap: Option<Duration>,
        /// What wakes it.
        sources: Vec<Source>,
    },
    /// By its clock and for what wakes it: the demand of both.
    Mixed {
        /// Time between two steps of the clock.
        period: Duration,
        /// The least time between two steps for what wakes it; `None`: not known.
        min_gap: Option<Duration>,
        /// What wakes it.
        sources: Vec<Source>,
    },
}

impl Arrival {
    /// The period of its clock, if it has one.
    pub fn period(&self) -> Option<Duration> {
        match self {
            Arrival::Periodic { period } | Arrival::Mixed { period, .. } => Some(*period),
            Arrival::Sporadic { .. } => None,
        }
    }

    /// The least time between steps for what wakes it besides the clock: `Some(None)` when it
    /// has sources and no known gap, `None` without sources.
    pub fn min_gap(&self) -> Option<Option<Duration>> {
        match self {
            Arrival::Periodic { .. } => None,
            Arrival::Sporadic { min_gap, .. } | Arrival::Mixed { min_gap, .. } => Some(*min_gap),
        }
    }

    /// What wakes it besides its clock.
    pub fn sources(&self) -> &[Source] {
        match self {
            Arrival::Periodic { .. } => &[],
            Arrival::Sporadic { sources, .. } | Arrival::Mixed { sources, .. } => sources,
        }
    }

    /// Whether something besides its clock wakes its thread: a source that [`Source::arrives`].
    /// A step of a chain woken only by triggers of its chain brings no arrival of its own.
    pub fn arrives_besides_clock(&self) -> bool {
        self.sources().iter().any(Source::arrives)
    }

    /// The least separation of each stream of its steps (the clock, the rest): their demands
    /// add. An error says what is missing: a sporadic source without a known gap.
    pub fn streams(&self) -> Result<Vec<Duration>, String> {
        let gap = |g: &Option<Duration>| g.ok_or_else(|| "no least gap between its activations (at_most)".to_string());
        Ok(match self {
            Arrival::Periodic { period } => vec![*period],
            Arrival::Sporadic { min_gap, .. } => vec![gap(min_gap)?],
            Arrival::Mixed { period, min_gap, .. } => vec![*period, gap(min_gap)?],
        })
    }

    /// The same, with another period of its clock.
    pub fn with_period(&self, period: Duration) -> Arrival {
        match self.clone() {
            Arrival::Periodic { .. } => Arrival::Periodic { period },
            Arrival::Mixed { min_gap, sources, .. } => Arrival::Mixed { period, min_gap, sources },
            sporadic => sporadic,
        }
    }

    fn of(clock: Option<Duration>, min_gap: Option<Duration>, mut sources: Vec<Source>) -> Arrival {
        sources.sort();
        sources.dedup();
        match clock {
            Some(period) if sources.is_empty() => Arrival::Periodic { period },
            Some(period) => Arrival::Mixed { period, min_gap, sources },
            None => Arrival::Sporadic { min_gap, sources },
        }
    }
}

/// A guarded state it may hold (D-98, D-139).
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct Lock {
    /// Its name (`nav_state*` for a family, D-150).
    pub name: String,
    /// The longest it holds it, declared; `None`: not known; zero: it never holds it (a user
    /// declared for it that never takes it, D-139).
    pub max_hold: Option<Duration>,
    /// How many times a step takes it at most; `None`: not known.
    pub per_step: Option<u32>,
    /// Nobody was declared for it: any thread of its process may hold it.
    pub open: bool,
}

/// The direction of a port a contract owns.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Direction {
    /// A topic it reads.
    Input,
    /// A topic it writes.
    Output,
    /// A shared value it reads ([`crate::Shared`]).
    SharedReader,
    /// A shared value it writes.
    SharedWriter,
    /// A mailbox it sends to ([`crate::Mailbox`]).
    MailboxSender,
    /// A mailbox it takes from.
    MailboxReceiver,
}

const DIRECTIONS: [(Direction, &str); 6] = [
    (Direction::Input, "input"),
    (Direction::Output, "output"),
    (Direction::SharedReader, "shared reader"),
    (Direction::SharedWriter, "shared writer"),
    (Direction::MailboxSender, "mailbox sender"),
    (Direction::MailboxReceiver, "mailbox receiver"),
];

impl Direction {
    /// How a port says it (`crate::Port::port_kind`).
    pub fn word(self) -> &'static str {
        DIRECTIONS.iter().find(|(d, _)| *d == self).map_or("", |(_, w)| w)
    }

    /// The direction a port says; `None` for what is not owned (servers, clients).
    pub fn from_word(word: &str) -> Option<Self> {
        DIRECTIONS.iter().find(|(_, w)| *w == word).map(|(d, _)| *d)
    }
}

/// A port it owns.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct Own {
    /// Which way it goes.
    pub direction: Direction,
    /// Its topic or name.
    pub name: String,
}

impl Own {
    fn text(&self) -> String {
        format!("{} {}", self.direction.word(), self.name)
    }

    fn from_text(text: &str) -> Option<Self> {
        DIRECTIONS.iter().find_map(|(d, w)| {
            let name = text.strip_prefix(w)?.strip_prefix(' ')?;
            (!name.is_empty()).then(|| Own { direction: *d, name: name.to_string() })
        })
    }
}

/// What it does when things go wrong (D-82, D-104, Aud-4, Aud-9).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reactions {
    /// Deadline missed `after` times in `within` cycles.
    pub miss: (Miss, u32, u32),
    /// Inputs stale `after` cycles in a row.
    pub stale: Option<(Miss, u32)>,
    /// A step stuck for this long.
    pub stuck: Option<(Duration, Stuck)>,
    /// A real-time step that allocates.
    pub alloc: Miss,
    /// The daemon gone for this long.
    pub daemon_lost: (Miss, Duration),
}

impl Default for Reactions {
    fn default() -> Self {
        Reactions {
            miss: (Miss::Warn, 1, 1),
            stale: None,
            stuck: None,
            alloc: Miss::Warn,
            daemon_lost: (Miss::Warn, DAEMON_LOST_AFTER),
        }
    }
}

fn miss_word(m: Miss) -> &'static str {
    match m {
        Miss::Warn => "warn",
        Miss::Deactivate => "deactivate",
        Miss::Fault => "fault",
        Miss::Stop => "stop",
    }
}

fn miss_of(word: &str) -> Option<Miss> {
    [Miss::Warn, Miss::Deactivate, Miss::Fault, Miss::Stop].into_iter().find(|m| miss_word(*m) == word)
}

fn stuck_word(s: Stuck) -> &'static str {
    match s {
        Stuck::Warn => "warn",
        Stuck::Exit => "exit",
    }
}

/// What a cycle asks of its execution (D-167).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ExecutionContract {
    /// Who it is.
    pub identity: Identity,
    /// How its thread runs.
    pub executor: Executor,
    /// When its steps come.
    pub arrival: Arrival,
    /// How long a step may take from its release (`D ≤ T` for a periodic real-time one): the
    /// one declared, its period, or its least gap; `None` when nothing gives it (woken by data
    /// or requests with neither `at_most` nor a deadline), never how often it looks.
    pub deadline: Option<Duration>,
    /// How long its step takes at most, as its code says (D-99).
    pub budget: Option<Duration>,
    /// The state its component starts in, when it drives it.
    pub start: State,
    /// The guarded states it may hold.
    pub locks: Vec<Lock>,
    /// The ports it owns.
    pub owns: Vec<Own>,
    /// The chains it is a step of.
    pub chains: Vec<String>,
    /// The triggers its step may raise.
    pub raises: Vec<String>,
    /// What it does when things go wrong.
    pub reactions: Reactions,
}

impl ExecutionContract {
    /// The contract of `schedule`, validated: its arrival from its clock and what wakes it,
    /// its executor from its real time and processor, its priority as given or from its
    /// deadline.
    pub fn of(schedule: &Schedule) -> Result<Self, crate::Error> {
        // Its own checks, then those of the contract it gives (`Schedule::validate`).
        schedule.validate()?;
        Ok(Self::unchecked(schedule))
    }

    // The same, without the checks: for the time keeper of a chain, which runs by the contract
    // of its steps.
    pub(crate) fn unchecked(schedule: &Schedule) -> Self {
        let wake = schedule.data_wake();
        let mut sources = Vec::new();
        if wake.is_some_and(|w| w.inputs) {
            sources.push(Source::Data);
        }
        if wake.is_some_and(|w| w.requests) {
            sources.push(Source::Requests);
        }
        let clock = schedule.has_clock().then(|| schedule.period());
        let deadline = schedule.deadline_declared();
        let policy = Policy::from(schedule.realtime_policy());
        // The priority needs a time: without a deadline, how often it looks (only its priority).
        let paced = schedule.deadline_or_period();
        ExecutionContract {
            identity: Identity::default(),
            executor: Executor {
                policy,
                cpus: schedule.cpu_asked().into_iter().collect(),
                // The one given, or the one its deadline gives (D-179): the one used.
                priority: schedule
                    .priority_asked()
                    .or_else(|| (policy != Policy::Off).then(|| crate::rt::priority_for(crom_shm::ns_of(paced)))),
            },
            arrival: Arrival::of(clock, wake.and_then(|w| w.at_most), sources),
            deadline,
            budget: schedule.budget_asked(),
            start: schedule.start_state(),
            locks: Vec::new(),
            owns: Vec::new(),
            chains: Vec::new(),
            raises: Vec::new(),
            reactions: schedule.reactions(),
        }
    }

    /// A periodic contract of nobody yet, without real time: what a tool builds of what it sees
    /// running (`crom check --live`) before it says more.
    pub fn periodic(period: Duration) -> Self {
        ExecutionContract {
            identity: Identity::default(),
            executor: Executor::default(),
            arrival: Arrival::Periodic { period },
            deadline: Some(period),
            budget: None,
            start: State::Active,
            locks: Vec::new(),
            owns: Vec::new(),
            chains: Vec::new(),
            raises: Vec::new(),
            reactions: Reactions::default(),
        }
    }

    /// The same under real time `policy`, with the priority its deadline gives.
    pub fn with_policy(mut self, policy: Policy) -> Self {
        self.executor.policy = policy;
        let paced = self.deadline.or(self.arrival.period()).unwrap_or(Duration::from_secs(1));
        self.executor.priority = (policy != Policy::Off).then(|| crate::rt::priority_for(crom_shm::ns_of(paced)));
        self
    }

    /// Whether it writes `topic` as its own.
    pub fn owns_output(&self, topic: &str) -> bool {
        self.owns.iter().any(|o| o.direction == Direction::Output && o.name == topic)
    }

    /// Whether it is consistent: every duration in range, the budget within the deadline,
    /// `D ≤ T` for a periodic real-time contract, a priority exactly under real time.
    pub fn validate(&self) -> Result<(), String> {
        if let Some(period) = self.arrival.period() {
            period_of(period)?;
        }
        if let Some(Some(gap)) = self.arrival.min_gap() {
            period_of(gap).map_err(|_| format!("at_most: a least gap of {} makes no sense", duration_text(gap)))?;
        }
        if let Some(deadline) = self.deadline {
            if deadline.is_zero() || deadline > Duration::from_secs(86_400) {
                return Err(format!(
                    "deadline: {} makes no sense: more than zero and at most a day",
                    duration_text(deadline)
                ));
            }
            if let (Policy::Try | Policy::Required, Arrival::Periodic { period }) =
                (self.executor.policy, &self.arrival)
            {
                if deadline > *period {
                    return Err(format!(
                        "deadline: {} is longer than its period ({}): a periodic real-time cycle must end before the \
                         next one starts (D <= T)",
                        duration_text(deadline),
                        duration_text(*period)
                    ));
                }
            }
        }
        if let Some(budget) = self.budget {
            if budget.is_zero() || self.deadline.is_some_and(|d| budget > d) {
                return Err(format!(
                    "budget: {} makes no sense: more than zero, and at most the deadline ({})",
                    duration_text(budget),
                    self.deadline.map_or_else(|| "none".to_string(), duration_text)
                ));
            }
        }
        match (self.executor.policy, self.executor.priority) {
            (Policy::Off, None) => {}
            (Policy::Off, Some(p)) => return Err(format!("priority: {p} without real time")),
            (_, Some(p)) if (1..=crom_shm::rt::MAX_PRIORITY).contains(&p) => {}
            (_, p) => return Err(format!("priority: {p:?} is not a real-time priority")),
        }
        let mut cpus = self.executor.cpus.clone();
        cpus.sort_unstable();
        cpus.dedup();
        if cpus.len() != self.executor.cpus.len() {
            return Err("cpus: a processor said twice".into());
        }
        let (_, after, within) = self.reactions.miss;
        if !(1..=MAX_MISS_WINDOW).contains(&within) || !(1..=within).contains(&after) {
            return Err(format!("on_miss: {after} misses in {within} cycles makes no sense"));
        }
        if self.reactions.stale.is_some_and(|(_, after)| after == 0) {
            return Err("on_stale: after 0 cycles makes no sense".into());
        }
        if self.reactions.stuck.is_some_and(|(after, _)| after.is_zero()) {
            return Err("on_stuck: after zero makes no sense".into());
        }
        for lock in &self.locks {
            if lock.per_step == Some(0) {
                return Err(format!("locks: {} taken 0 times a step makes no sense", lock.name));
            }
        }
        Ok(())
    }

    /// Whether it declares rigor (11.9): real time required, or a reaction to a missed
    /// deadline. Its properties that fail, or cannot be proven, are then errors.
    pub fn declares_rigor(&self) -> bool {
        self.executor.policy == Policy::Required || self.reactions.miss.0 != Miss::Warn
    }

    /// Adds a port it owns, once.
    pub fn own(&mut self, own: Own) {
        if !self.owns.contains(&own) {
            self.owns.push(own);
            self.owns.sort();
        }
    }

    /// Adds a source that wakes it: a clock alone becomes mixed.
    pub fn wake_on(&mut self, source: Source) {
        let (clock, gap, mut sources) = (self.arrival.period(), self.arrival.min_gap().flatten(), self.sources());
        sources.push(source);
        self.arrival = Arrival::of(clock, gap, sources);
    }

    /// Its least gap for what wakes it.
    pub fn set_min_gap(&mut self, min_gap: Option<Duration>) {
        self.arrival = Arrival::of(self.arrival.period(), min_gap, self.sources());
    }

    fn sources(&self) -> Vec<Source> {
        self.arrival.sources().to_vec()
    }

    /// How a description writes it, each line with `indent` (version [`crate::describe::VERSION`]).
    /// Canonical: every list sorted, every value in one form, so the seal covers it as it is.
    pub fn write(&self, out: &mut String, indent: &str) {
        let list = |items: &[String]| items.iter().map(|i| quoted(i)).collect::<Vec<_>>().join(", ");
        if let Some(period) = self.arrival.period() {
            let _ = writeln!(out, "{indent}period: {}", duration_text(period));
        }
        if let Some(gap) = self.arrival.min_gap().flatten() {
            let _ = writeln!(out, "{indent}min_gap: {}", duration_text(gap));
        }
        if !self.arrival.sources().is_empty() {
            let sources: Vec<String> = self.arrival.sources().iter().map(Source::text).collect();
            let _ = writeln!(out, "{indent}sources: [{}]", list(&sources));
        }
        if let Some(deadline) = self.deadline {
            let _ = writeln!(out, "{indent}deadline: {}", duration_text(deadline));
        }
        if self.executor.policy != Policy::Off {
            let _ = writeln!(out, "{indent}realtime: {}", self.executor.policy.word());
        }
        if let Some(p) = self.executor.priority {
            let _ = writeln!(out, "{indent}priority: {p}");
        }
        if !self.executor.cpus.is_empty() {
            let mut cpus = self.executor.cpus.clone();
            cpus.sort_unstable();
            let cpus: Vec<String> = cpus.iter().map(usize::to_string).collect();
            let _ = writeln!(out, "{indent}cpus: [{}]", cpus.join(", "));
        }
        if let Some(budget) = self.budget {
            let _ = writeln!(out, "{indent}budget: {}", duration_text(budget));
        }
        if self.start != State::Active {
            let _ = writeln!(out, "{indent}start: {}", self.start.name().to_lowercase());
        }
        let sorted = |v: &[String]| {
            let mut v = v.to_vec();
            v.sort();
            v.dedup();
            v
        };
        for (key, names) in [("chains", sorted(&self.chains)), ("raises", sorted(&self.raises))] {
            if !names.is_empty() {
                let _ = writeln!(out, "{indent}{key}: [{}]", list(&names));
            }
        }
        if !self.owns.is_empty() {
            let mut owns = self.owns.clone();
            owns.sort();
            let owns: Vec<String> = owns.iter().map(Own::text).collect();
            let _ = writeln!(out, "{indent}owns: [{}]", list(&owns));
        }
        write_locks(out, &self.locks, indent);
        let r = &self.reactions;
        let d = Reactions::default();
        if r.miss != d.miss {
            let _ = writeln!(out, "{indent}on_miss: {} {}/{}", miss_word(r.miss.0), r.miss.1, r.miss.2);
        }
        if let Some((m, after)) = r.stale {
            let _ = writeln!(out, "{indent}on_stale: {} {after}", miss_word(m));
        }
        if let Some((after, s)) = r.stuck {
            let _ = writeln!(out, "{indent}on_stuck: {} {}", stuck_word(s), duration_text(after));
        }
        if r.alloc != d.alloc {
            let _ = writeln!(out, "{indent}on_alloc: {}", miss_word(r.alloc));
        }
        if r.daemon_lost != d.daemon_lost {
            let _ = writeln!(
                out,
                "{indent}on_daemon_lost: {} {}",
                miss_word(r.daemon_lost.0),
                duration_text(r.daemon_lost.1)
            );
        }
    }

    /// Its canonical text alone: what the seal of a closed system covers.
    pub fn canonical(&self) -> String {
        let mut out = String::new();
        self.write(&mut out, "");
        out
    }

    /// The contract a description says at `at` (a node with the keys [`ExecutionContract::write`]
    /// writes), of `identity`, in the format of `version`; or every mistake in it. Version 1
    /// said `rate` in hertz, `realtime: true` without telling `Try` from `Required` (read as
    /// `Try`, the weaker), and the triggers it ran on as names: its arrival is mixed then.
    pub fn read(node: &Yaml, at: &str, version: u32, identity: Identity) -> Result<Self, Vec<String>> {
        let mut errors = Vec::new();
        let Yaml::Map(entries) = node else {
            return Err(vec![format!("{at}: expected names and values below it")]);
        };
        let scalar = |v: &Yaml| match v {
            Yaml::Scalar(s) if !unquoted(s).is_empty() => Some(unquoted(s).into_owned()),
            _ => None,
        };
        let items = |v: &Yaml| match v {
            Yaml::List(items) => Some(items.iter().map(|i| unquoted(i).into_owned()).collect::<Vec<_>>()),
            _ => None,
        };
        let dur =
            |key: &str, v: &Yaml, errors: &mut Vec<String>| match scalar(v).map(|t| (duration(&t, Bare::Refused), t)) {
                Some((Ok(d), _)) => Some(d),
                Some((Err(_), t)) => {
                    errors.push(format!("{at}.{key}: '{t}' is not a duration, as 5ms"));
                    None
                }
                None => {
                    errors.push(format!("{at}.{key}: expected a duration, as 5ms"));
                    None
                }
            };
        let rate = |key: &str, v: &Yaml, errors: &mut Vec<String>| match scalar(v) {
            Some(t) => match gap_of_hz(&t) {
                Ok(p) => Some(p),
                Err(_) => {
                    errors.push(format!("{at}.{key}: '{t}' is not a rate in hertz (one a day to 1e9)"));
                    None
                }
            },
            None => {
                errors.push(format!("{at}.{key}: expected a rate in hertz"));
                None
            }
        };
        let (mut period, mut gap, mut sources, mut deadline) = (None, None, Vec::new(), None);
        let (mut policy, mut priority, mut cpus, mut budget, mut start) =
            (Policy::Off, None, Vec::new(), None, State::Active);
        let (mut locks, mut owns, mut chains, mut raises) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        let mut reactions = Reactions::default();
        // Version 1: shares and their holds come apart.
        let (mut shares, mut holds) = (Vec::<String>::new(), Vec::<(String, Duration)>::new());
        for (key, value) in entries {
            let list_of = |errors: &mut Vec<String>| {
                items(value).unwrap_or_else(|| {
                    errors.push(format!("{at}.{key}: expected a list, as [a, b]"));
                    Vec::new()
                })
            };
            match (version, key.as_str()) {
                (1, "rate") => period = rate(key, value, &mut errors),
                (1, "at_most") => gap = rate(key, value, &mut errors),
                (1, "realtime") => match scalar(value).as_deref() {
                    Some("true") => policy = Policy::Try,
                    Some("false") => policy = Policy::Off,
                    other => {
                        errors.push(format!("{at}.realtime: '{}' is not true or false", other.unwrap_or_default()))
                    }
                },
                (1, "cpu") => match scalar(value).map(|t| t.parse::<usize>()) {
                    Some(Ok(n)) => cpus = vec![n],
                    _ => errors.push(format!("{at}.cpu: not the number of a processor")),
                },
                (1, "chain") => chains.extend(scalar(value)),
                (1, "on") => sources.extend(list_of(&mut errors).into_iter().map(|t| {
                    if t.ends_with(":inputs") {
                        Source::Data
                    } else {
                        Source::Trigger(t)
                    }
                })),
                (1, "shares") => shares = list_of(&mut errors),
                (1, "holds") => match value {
                    Yaml::Map(m) => {
                        for (name, v) in m {
                            if let Some(d) = dur(&format!("holds.{name}"), v, &mut errors) {
                                holds.push((name.clone(), d));
                            }
                        }
                    }
                    _ => errors.push(format!("{at}.holds: expected names and durations")),
                },
                (_, "period") if version > 1 => period = dur(key, value, &mut errors),
                (_, "min_gap") if version > 1 => gap = dur(key, value, &mut errors),
                (_, "sources") if version > 1 => {
                    for t in list_of(&mut errors) {
                        match Source::from_text(&t) {
                            Some(s) => sources.push(s),
                            None => errors.push(format!(
                                "{at}.sources: '{t}' is not data, requests, trigger <name> or chain trigger <name>"
                            )),
                        }
                    }
                }
                (_, "realtime") if version > 1 => match scalar(value).as_deref().and_then(Policy::from_word) {
                    Some(p) => policy = p,
                    None => errors.push(format!(
                        "{at}.realtime: '{}' is not off, try or required",
                        scalar(value).unwrap_or_default()
                    )),
                },
                (_, "priority") if version > 1 => match scalar(value).map(|t| t.parse::<i32>()) {
                    Some(Ok(p)) => priority = Some(p),
                    _ => errors.push(format!("{at}.priority: not a number")),
                },
                (_, "cpus") if version > 1 => {
                    for t in list_of(&mut errors) {
                        match t.parse::<usize>() {
                            Ok(n) => cpus.push(n),
                            Err(_) => errors.push(format!("{at}.cpus: '{t}' is not the number of a processor")),
                        }
                    }
                }
                (_, "chains") if version > 1 => chains = list_of(&mut errors),
                (_, "locks") if version > 1 => match read_locks(value, &format!("{at}.locks")) {
                    Ok(found) => locks.extend(found),
                    Err(e) => errors.extend(e),
                },
                (_, "deadline") => deadline = dur(key, value, &mut errors),
                (_, "budget") => budget = dur(key, value, &mut errors),
                (_, "start") => match scalar(value).as_deref() {
                    Some("unconfigured") => start = State::Unconfigured,
                    Some("inactive") => start = State::Inactive,
                    Some("active") => start = State::Active,
                    Some("finalized") => start = State::Finalized,
                    other => errors.push(format!("{at}.start: '{}' is not a state", other.unwrap_or_default())),
                },
                (_, "raises") => raises = list_of(&mut errors),
                (_, "owns") => {
                    for t in list_of(&mut errors) {
                        match Own::from_text(&t) {
                            Some(o) => owns.push(o),
                            None => errors.push(format!("{at}.owns: '{t}' is not a port, as output /cmd")),
                        }
                    }
                }
                (_, "on_miss") => match scalar(value).as_deref().and_then(reaction_window) {
                    Some(r) => reactions.miss = r,
                    None => errors.push(format!("{at}.on_miss: expected a reaction and a window, as deactivate 3/10")),
                },
                (_, "on_stale") => match scalar(value).as_deref().and_then(|t| t.split_once(' ')) {
                    Some((m, n)) if miss_of(m).is_some() && n.parse::<u32>().is_ok() => {
                        reactions.stale = miss_of(m).zip(n.parse().ok())
                    }
                    _ => errors.push(format!("{at}.on_stale: expected a reaction and cycles, as hold 3")),
                },
                (_, "on_stuck") => match scalar(value).as_deref().and_then(|t| t.split_once(' ')) {
                    Some((s, d)) if matches!(s, "warn" | "exit") && duration(d, Bare::Refused).is_ok() => {
                        let s = if s == "warn" { Stuck::Warn } else { Stuck::Exit };
                        reactions.stuck = duration(d, Bare::Refused).ok().map(|d| (d, s));
                    }
                    _ => errors.push(format!("{at}.on_stuck: expected warn or exit and a duration, as exit 50ms")),
                },
                (_, "on_alloc") => match scalar(value).as_deref().and_then(miss_of) {
                    Some(m) => reactions.alloc = m,
                    None => errors.push(format!("{at}.on_alloc: expected a reaction, as fault")),
                },
                (_, "on_daemon_lost") => match scalar(value).as_deref().and_then(|t| t.split_once(' ')) {
                    Some((m, d)) if miss_of(m).is_some() && duration(d, Bare::Refused).is_ok() => {
                        reactions.daemon_lost =
                            (miss_of(m).unwrap_or(Miss::Warn), duration(d, Bare::Refused).unwrap_or_default())
                    }
                    _ => errors.push(format!("{at}.on_daemon_lost: expected a reaction and a duration, as stop 3s")),
                },
                (_, other) => errors.push(format!("{at}: unexpected '{other}'")),
            }
        }
        for name in shares {
            let max_hold = holds.iter().find(|(n, _)| *n == name).map(|(_, d)| *d);
            locks.push(Lock { name, max_hold, per_step: None, open: false });
        }
        if version == 1 && period.is_none() {
            errors.push(format!("{at}: 'rate' is missing"));
        }
        if period.is_none() && sources.is_empty() {
            errors.push(format!("{at}: neither a period nor sources: it would never run"));
        }
        // Its deadline is the one written, or its period, or its least gap: never made up.
        let deadline = deadline.or(period).or(gap);
        // Version 1 had no priority: it is the one its deadline gives (a second without one).
        if version == 1 && policy != Policy::Off {
            let paced = deadline.unwrap_or(Duration::from_secs(1));
            priority = Some(crate::rt::priority_for(crom_shm::ns_of(paced)));
        }
        if !errors.is_empty() {
            return Err(errors);
        }
        let contract = ExecutionContract {
            identity,
            executor: Executor { policy, cpus, priority },
            arrival: Arrival::of(period, gap, sources),
            deadline,
            budget,
            start,
            locks,
            owns,
            chains,
            raises,
            reactions,
        };
        contract.validate().map_err(|e| vec![format!("{at}: {e}")])?;
        Ok(contract)
    }
}

/// The least time between two activations of `text` times per second at most (`at_most`, in
/// the code and in the files alike), or why it is not a rate: one a day to 1e9.
pub fn gap_of_hz(text: &str) -> Result<Duration, String> {
    text.trim().parse::<f64>().map_err(|e| e.to_string()).and_then(period_of_hz)
}

/// Writes `locks:` and the guarded states below it, sorted, as a description says them (also
/// those of the transitions of a component); nothing if there are none.
pub fn write_locks(out: &mut String, locks: &[Lock], indent: &str) {
    if locks.is_empty() {
        return;
    }
    let _ = writeln!(out, "{indent}locks:");
    let mut locks = locks.to_vec();
    locks.sort();
    for lock in locks {
        let mut value = lock.max_hold.map_or("unknown".to_string(), duration_text);
        if let Some(n) = lock.per_step {
            let _ = write!(value, " x {n}");
        }
        if lock.open {
            value.push_str(" open");
        }
        let _ = writeln!(out, "{indent}  {}: {value}", quoted(&lock.name));
    }
}

/// The guarded states `locks:` says at `at` (a map of names and holds, as [`write_locks`]
/// writes them), or every mistake in it.
pub fn read_locks(value: &Yaml, at: &str) -> Result<Vec<Lock>, Vec<String>> {
    let Yaml::Map(m) = value else {
        return Err(vec![format!("{at}: expected names and holds")]);
    };
    let mut locks = Vec::new();
    let mut errors = Vec::new();
    for (name, v) in m {
        let text = match v {
            Yaml::Scalar(s) => Some(unquoted(s).into_owned()),
            _ => None,
        };
        match text.as_deref().map(lock_of) {
            Some(Some((max_hold, per_step, open))) => locks.push(Lock { name: name.clone(), max_hold, per_step, open }),
            _ => errors.push(format!("{at}.{name}: expected a duration or unknown, as 300us")),
        }
    }
    if errors.is_empty() {
        Ok(locks)
    } else {
        Err(errors)
    }
}

// `300us`, `0ns` (never held), `unknown`, `300us x 2`, `unknown open`.
fn lock_of(text: &str) -> Option<(Option<Duration>, Option<u32>, bool)> {
    let mut words = text.split_whitespace().peekable();
    let hold = match words.next()? {
        "unknown" => None,
        d => Some(duration(d, Bare::Refused).ok()?),
    };
    let mut per_step = None;
    if words.peek() == Some(&"x") {
        words.next();
        per_step = Some(words.next()?.parse::<u32>().ok().filter(|n| *n > 0)?);
    }
    let open = match words.next() {
        None => false,
        Some("open") => true,
        Some(_) => return None,
    };
    words.next().is_none().then_some((hold, per_step, open))
}

// `deactivate 3/10`.
fn reaction_window(text: &str) -> Option<(Miss, u32, u32)> {
    let (m, window) = text.split_once(' ')?;
    let (after, within) = window.split_once('/')?;
    Some((miss_of(m)?, after.parse().ok()?, within.parse().ok()?))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::run::Schedule;

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    fn read_back(c: &ExecutionContract) -> ExecutionContract {
        let text = format!("x:\n{}", {
            let mut out = String::new();
            c.write(&mut out, "  ");
            out
        });
        let root = crate::yaml::parse(&text).unwrap();
        let Yaml::Map(entries) = root else { panic!() };
        ExecutionContract::read(&entries[0].1, "x", crate::describe::VERSION, c.identity.clone()).unwrap()
    }

    #[test]
    fn every_variant_of_a_schedule_reads_back_as_it_was_written() {
        let rt = |s: Schedule| s.deadline(ms(5)).budget(ms(2)).cpu(1).realtime(Realtime::Required);
        let variants = [
            rt(Schedule::every(ms(10))),
            rt(Schedule::every(ms(10)).on_new_data()),
            rt(Schedule::on_data().at_most(40.0)),
            rt(Schedule::on_requests()),
            Schedule::every(ms(100)).on_request().on_new_data().at_most(20.0),
            Schedule::every(ms(10)).realtime(Realtime::IfPermitted).on_miss(Miss::Deactivate, 3, 10),
            Schedule::every(ms(10)).on_stale(Miss::Fault, 2).on_stuck(ms(50), Stuck::Exit).on_alloc(Miss::Stop),
            Schedule::every(ms(10)).on_daemon_lost(Miss::Stop, Duration::from_secs(4)).start_in(State::Inactive),
        ];
        for s in variants {
            let mut c = ExecutionContract::of(&s).unwrap();
            c.own(Own { direction: Direction::Output, name: "/cmd".into() });
            c.locks.push(Lock { name: "map".into(), max_hold: Some(ms(1)), per_step: Some(2), open: false });
            c.locks.push(Lock { name: "board*".into(), max_hold: None, per_step: None, open: true });
            c.chains.push("rt".into());
            c.raises.push("news".into());
            c.wake_on(Source::Trigger("plan".into()));
            c.wake_on(Source::ChainTrigger("news".into()));
            let mut back = read_back(&c);
            back.locks.sort();
            c.locks.sort();
            assert_eq!(back, c, "{s:?}");
            assert_eq!(back.canonical(), c.canonical());
        }
    }

    // A trigger of its chain never wakes the thread; data, requests and a trigger of a
    // component do (D-167).
    #[test]
    fn only_what_wakes_the_thread_from_outside_is_an_arrival() {
        let mut c = ExecutionContract::periodic(ms(10));
        assert!(!c.arrival.arrives_besides_clock());
        c.wake_on(Source::ChainTrigger("pose".into()));
        assert!(!c.arrival.arrives_besides_clock(), "{:?}", c.arrival);
        assert_eq!(Source::from_text("chain trigger pose"), Some(Source::ChainTrigger("pose".into())));
        assert_eq!(Source::from_text("trigger pose"), Some(Source::Trigger("pose".into())));
        assert_eq!(Source::from_text("chain trigger "), None);
        for other in [Source::Data, Source::Requests, Source::Trigger("goals".into())] {
            assert!(other.arrives());
            let mut k = c.clone();
            k.wake_on(other);
            assert!(k.arrival.arrives_besides_clock());
        }
    }

    #[test]
    fn try_and_required_are_told_apart() {
        let of = |r| ExecutionContract::of(&Schedule::every(ms(10)).realtime(r)).unwrap();
        let (t, q) = (of(Realtime::IfPermitted), of(Realtime::Required));
        assert_eq!((t.executor.policy, q.executor.policy), (Policy::Try, Policy::Required));
        assert!(t.canonical().contains("realtime: try") && q.canonical().contains("realtime: required"));
        assert!(!t.declares_rigor() && q.declares_rigor());
        assert_eq!(read_back(&t).executor.policy, Policy::Try);
    }

    #[test]
    fn arrivals_follow_the_clock_and_what_wakes() {
        let arrival = |s: Schedule| ExecutionContract::of(&s).unwrap().arrival;
        assert_eq!(arrival(Schedule::every(ms(10))), Arrival::Periodic { period: ms(10) });
        // The look of a step without a clock is not a period (N02).
        assert_eq!(arrival(Schedule::on_data()), Arrival::Sporadic { min_gap: None, sources: vec![Source::Data] });
        assert_eq!(
            arrival(Schedule::on_data().at_most(40.0)),
            Arrival::Sporadic { min_gap: Some(ms(25)), sources: vec![Source::Data] }
        );
        assert_eq!(
            arrival(Schedule::every(ms(100)).on_request()),
            Arrival::Mixed { period: ms(100), min_gap: None, sources: vec![Source::Requests] }
        );
        assert_eq!(
            arrival(Schedule::every(ms(10)).on_new_data()).streams(),
            Err("no least gap between its activations (at_most)".into())
        );
    }

    #[test]
    fn what_cannot_be_is_refused_once_with_the_field() {
        let refused = |s: Schedule| ExecutionContract::of(&s).unwrap_err().to_string();
        assert!(refused(Schedule::every(ms(5)).deadline(ms(50)).realtime(Realtime::Required)).contains("D <= T"));
        assert!(refused(Schedule::every(ms(5)).deadline(Duration::ZERO)).contains("deadline"));
        // D > T without real time is not analysed, and allowed.
        assert!(ExecutionContract::of(&Schedule::every(ms(5)).deadline(ms(50))).is_ok());
        let node = |text: &str| {
            let root = crate::yaml::parse(&format!("x:\n{text}")).unwrap();
            let Yaml::Map(e) = root else { panic!() };
            e[0].1.clone()
        };
        let errors = |text: &str, version| {
            ExecutionContract::read(&node(text), "x", version, Identity::default()).unwrap_err().join("\n")
        };
        // The vectors of the audit (I14): an error per field, never a panic.
        assert!(errors("  rate: 1e-30\n", 1).contains("x.rate"));
        assert!(errors("  rate: 10\n  at_most: 1e-30\n", 1).contains("x.at_most"));
        assert!(errors("  rate: 10\n  realtime: tru\n", 1).contains("x.realtime"));
        assert!(errors("  rate: 10\n  start: xxx\n", 1).contains("x.start"));
        assert!(errors("  rate: 10\n  deadline: 0s\n", 1).contains("deadline"));
        assert!(errors("  period: 10ms\n  realtime: tru\n", 2).contains("x.realtime"));
        assert!(errors("  period: 10ms\n  realtime: required\n  priority: 0\n", 2).contains("priority"));
        assert!(errors("  period: 10ms\n  deadline: 20ms\n  realtime: try\n  priority: 70\n", 2).contains("D <= T"));
        assert!(errors("  deadline: 5ms\n", 2).contains("never run"));
        assert!(errors("  period: NaN\n", 2).contains("x.period"));
        assert!(errors("  period: 10ms\n  locks:\n    g: soon\n", 2).contains("x.locks.g"));
        assert!(errors("  period: 10ms\n  owns: [sideways /x]\n", 2).contains("x.owns"));
    }
}
