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

//! `crom check`: whether the components of a system fit together, before it runs.
//!
//! What each component declares comes from `--crom-describe` (or from a file with the
//! same form); the system adds what is outside it (`external`), the topics with several
//! writers on purpose (`multi`) and the paths that must be quick (`chains`). Every
//! problem is found at once, each said with the components it is about.

pub mod collect;
pub mod live;
pub mod modes;
pub mod resources;
pub mod schedule;
pub mod timing;

use crate::deploy::system::Chain;
use crom::contract::{ExecutionContract, Identity, Lock, Policy};
use crom::yaml::{parse, unquoted, Yaml};
use std::collections::{BTreeMap, BTreeSet};
use std::time::Duration;

/// The kinds of port a component has, as a description names them.
pub const KINDS: [&str; 6] = ["inputs", "outputs", "services", "clients", "actions", "action_clients"];

/// Topics every ROS 2 system writes from many places.
const ALWAYS_MULTI: [&str; 2] = ["/tf", "/tf_static"];

/// A duration as descriptions and systems write it: `30ms`, `1500us`, `2s`, `0.5s`, `100ns`.
pub fn duration(text: &str) -> Result<Duration, String> {
    crom_core::units::duration(text, crom_core::units::Bare::Refused)
}

/// A duration as `crom check` says it.
pub fn duration_text(d: Duration) -> String {
    crom::describe::duration_text(d)
}

/// A port: what flows through it.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Port {
    /// `pkg/msg/Name`, `pkg/srv/Name` or `pkg/action/Name`.
    pub ros_type: String,
    /// `RIHS01_...`; empty when unknown.
    pub hash: String,
    /// How old a value it reads may be (inputs).
    pub max_age: Option<Duration>,
    /// For an output: how long each message is good for after it is published (Aud-8).
    pub valid_for: Option<Duration>,
    /// Its memory is reserved whole and never grows (outputs, D-85).
    pub fixed: bool,
    /// Its code asks for its messages to be checked (D-110).
    pub integrity: bool,
    /// In a real-time cycle it reads only writers that help it (inputs, D-177).
    pub wait_free: bool,
    /// Bytes it takes in the store now, at most, and once a real-time cycle fixes it
    /// (outputs, D-102); `None` when not said or unbounded.
    pub bytes: Option<u64>,
    /// See `bytes`.
    pub bytes_most: Option<u64>,
    /// See `bytes`.
    pub bytes_realtime: Option<u64>,
}

/// A parameter as a component declares it (D-102).
#[derive(Debug, Clone, PartialEq)]
pub struct Declared {
    /// Its value now, which says its type (`None` when the description does not say it).
    pub value: Option<crom::ParamValue>,
    /// The limits of a number.
    pub range: Option<(f64, f64)>,
    /// Nobody changes it after it is declared.
    pub read_only: bool,
    /// It has no value of its own: one must be given from outside.
    pub required: bool,
}

/// A cycle of a component: its execution contract (D-167), read from its description into
/// the type the runtime runs by, and what was seen of it running (`crom check --live`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Cycle {
    /// What it asks of its execution.
    pub contract: ExecutionContract,
    /// The longest step seen while it runs (`crom check --live`).
    pub measured: Option<Duration>,
    /// The latest a cycle started after its time, seen while it runs (`--live`).
    pub measured_late: Option<Duration>,
}

impl Cycle {
    /// A cycle of `contract`, not seen running.
    pub fn of(contract: ExecutionContract) -> Self {
        Cycle { contract, measured: None, measured_late: None }
    }

    /// Its name among the cycles of its component; `None` for the main one.
    pub fn name(&self) -> Option<&str> {
        self.contract.identity.activity.as_deref()
    }

    /// The period of its clock, if it has one.
    pub fn period(&self) -> Option<Duration> {
        self.contract.arrival.period()
    }

    /// Its deadline; `None` when nothing gives one (D-167).
    pub fn deadline(&self) -> Option<Duration> {
        self.contract.deadline
    }

    /// Whether its thread asks for real time (`Try` or `Required`).
    pub fn realtime(&self) -> bool {
        self.contract.executor.policy != Policy::Off
    }
}

/// What a component declares.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Component {
    /// Its full name.
    pub fqn: String,
    /// Where it was learnt from: `process talker`, `file d.yaml`, `ROS 2`...
    pub from: String,
    /// What runs it (`python3.12`), when known.
    pub program: Option<String>,
    /// A ROS 2 node seen in a running system: what it reads is not checked.
    pub ros2: bool,
    /// The machine of `crom.system.yaml` it runs on, when known.
    pub machine: Option<String>,
    /// Its process in `crom.system.yaml`, when known: a field, never parsed from `from` (I12).
    pub process: Option<String>,
    /// Its cycles.
    pub cycles: Vec<Cycle>,
    /// What the code of its transitions may hold in the thread that only drives its life
    /// cycle (8.9): a holder of no real time, named as the component.
    pub transitions: Vec<Lock>,
    /// Its ports by kind (one of [`KINDS`]) and name.
    pub ports: BTreeMap<String, BTreeMap<String, Port>>,
    /// Its parameters, by name (D-102).
    pub params: BTreeMap<String, Declared>,
    /// What all its slots take in the store: now, and at most (`None`: unbounded).
    pub memory: Option<(u64, Option<u64>)>,
}

impl Component {
    /// The same, running on `machine` in `process`, which its contracts say too.
    pub fn placed(mut self, machine: Option<&str>, process: Option<&str>) -> Self {
        self.machine = machine.map(str::to_string);
        self.process = process.map(str::to_string);
        for y in &mut self.cycles {
            y.contract.identity.machine.clone_from(&self.machine);
            y.contract.identity.process.clone_from(&self.process);
        }
        self
    }

    /// The cycles that write `topic`: those that own it, or, when none does, all of them.
    pub fn producers(&self, topic: &str) -> Vec<&Cycle> {
        let owning: Vec<&Cycle> = self.cycles.iter().filter(|y| y.contract.owns_output(topic)).collect();
        if owning.is_empty() {
            self.cycles.iter().collect()
        } else {
            owning
        }
    }

    fn has(&self, kind: &str, name: &str) -> bool {
        self.ports.get(kind).is_some_and(|p| p.contains_key(name))
    }

    /// Whether Python runs it.
    pub fn is_python(&self) -> bool {
        self.program.as_deref().is_some_and(|p| p.starts_with("python"))
    }

    /// The language whose time is not bounded that runs it: Python, or TypeScript in Node.
    pub fn unbounded_language(&self) -> Option<&'static str> {
        match self.program.as_deref() {
            Some(p) if p.starts_with("python") => Some("Python"),
            Some(p) if p == "node" || p.starts_with("node2") || p.starts_with("node-") => Some("Node"),
            _ => None,
        }
    }
}

// The node name of a key of a file: `controller` is `/controller`.
fn node_name(key: &str) -> Option<String> {
    let name = if key.starts_with('/') { key.to_string() } else { format!("/{key}") };
    crom::names::split_fqn(&name).is_some().then_some(name)
}

fn scalar(node: &Yaml) -> Option<String> {
    match node {
        Yaml::Scalar(s) if !unquoted(s).is_empty() => Some(unquoted(s).into_owned()),
        _ => None,
    }
}

fn map<'a>(node: &'a Yaml, at: &str, errors: &mut Vec<String>) -> &'a [(String, Yaml)] {
    match node {
        Yaml::Map(entries) => entries,
        _ => {
            errors.push(format!("{at}: expected names and values below it"));
            &[]
        }
    }
}

// A cycle of the component `fqn`, as its description says it in the format of `version`: read
// by the core into its execution contract, with the core's conversions (D-167).
fn cycle(
    fqn: &str,
    name: Option<&str>,
    node: &Yaml,
    at: &str,
    version: u32,
    errors: &mut Vec<String>,
) -> Option<Cycle> {
    let identity = Identity { component: fqn.to_string(), activity: name.map(str::to_string), ..Identity::default() };
    match ExecutionContract::read(node, at, version, identity) {
        Ok(contract) => Some(Cycle::of(contract)),
        Err(e) => {
            errors.extend(e);
            None
        }
    }
}

fn port(node: &Yaml, at: &str, kind: &str, errors: &mut Vec<String>) -> Port {
    let mut port = Port::default();
    for (key, value) in map(node, at, errors) {
        match (key.as_str(), scalar(value)) {
            ("type", Some(t)) => port.ros_type = t,
            ("hash", Some(h)) if h.starts_with("RIHS01_") => port.hash = h,
            ("max_age", Some(t)) if kind == "inputs" => match duration(&t) {
                Ok(d) => port.max_age = Some(d),
                Err(e) => errors.push(format!("{at}.max_age: {e}")),
            },
            ("valid_for", Some(t)) if kind == "outputs" => match duration(&t) {
                Ok(d) if !d.is_zero() => port.valid_for = Some(d),
                Ok(_) => errors.push(format!("{at}.valid_for: zero is none: leave it out")),
                Err(e) => errors.push(format!("{at}.valid_for: {e}")),
            },
            ("local", Some(_)) => {}
            ("fixed", Some(f)) if kind == "outputs" => port.fixed = f == "true",
            ("wait_free", Some(f)) if kind == "inputs" => port.wait_free = f == "true",
            ("integrity", Some(i)) if kind == "inputs" || kind == "outputs" => port.integrity = i == "true",
            ("bytes", Some(b)) if kind == "outputs" => port.bytes = b.parse().ok(),
            ("bytes_most", Some(b)) if kind == "outputs" => port.bytes_most = b.parse().ok(),
            ("bytes_realtime", Some(b)) if kind == "outputs" => port.bytes_realtime = b.parse().ok(),
            (key, _) => errors.push(format!("{at}: unexpected '{key}'")),
        }
    }
    if port.ros_type.is_empty() {
        errors.push(format!("{at}: 'type' is missing"));
    }
    port
}

/// The components a description declares, learnt `from` somewhere; or every mistake in it.
/// The form `--crom-describe` writes; a parameter file with `crom:` blocks is one too, and
/// its nodes without a `crom:` block are only parameters.
pub fn read(text: &str, from: &str) -> Result<Vec<Component>, String> {
    let root = parse(text).map_err(|e| format!("{from}: {e}"))?;
    let mut errors = Vec::new();
    let mut program = None;
    let mut found = Vec::new();
    // Every version up to this one is read (D-114); without a head, a file in the form of
    // version 1, which files written by hand had before the head said it.
    let mut version = 1;
    for (key, node) in map(&root, from, &mut errors) {
        let at = format!("{from}: {key}");
        if key == "crom__describe" {
            for (k, v) in map(node, &at, &mut errors) {
                match (k.as_str(), scalar(v).map(|v| v.parse::<u32>())) {
                    ("version", Some(Ok(v))) if (1..=crom::describe::VERSION).contains(&v) => version = v,
                    ("version", _) => errors.push(format!(
                        "{at}.version: {} is not 1 to {} (a crom of another version wrote it)",
                        scalar(v).unwrap_or_default(),
                        crom::describe::VERSION
                    )),
                    ("program", _) => program = scalar(v),
                    _ => {}
                }
            }
            continue;
        }
        let Some(crom) = map(node, &at, &mut errors).iter().find(|(k, _)| k == "crom").map(|(_, v)| v) else {
            continue;
        };
        let Some(fqn) = node_name(key) else {
            errors.push(format!("{at}: not the name of a node"));
            continue;
        };
        let mut c = Component { fqn: fqn.clone(), from: from.to_string(), ..Component::default() };
        // Its parameters: their values, which say their types, and their limits below.
        if let Some((_, values)) = map(node, &at, &mut errors).iter().find(|(k, _)| k == "ros__parameters") {
            for (name, value) in map(values, &format!("{at}.ros__parameters"), &mut errors) {
                let text = match value {
                    Yaml::List(items) => {
                        format!("[{}]", items.iter().map(|i| unquoted(i).into_owned()).collect::<Vec<_>>().join(", "))
                    }
                    other => scalar(other).unwrap_or_default(),
                };
                let declared = Declared {
                    value: Some(crom::ParamValue::from_text(&text)),
                    range: None,
                    read_only: false,
                    required: false,
                };
                c.params.insert(name.clone(), declared);
            }
        }
        for (k, v) in map(crom, &format!("{at}.crom"), &mut errors) {
            let at = format!("{at}.crom.{k}");
            match k.as_str() {
                "cycle" => c.cycles.extend(cycle(&fqn, None, v, &at, version, &mut errors)),
                "transitions" if version > 2 => {
                    for (what, node) in map(v, &at, &mut errors) {
                        match what.as_str() {
                            "locks" => match crom::contract::read_locks(node, &format!("{at}.locks")) {
                                Ok(locks) => c.transitions = locks,
                                Err(e) => errors.extend(e),
                            },
                            other => errors.push(format!("{at}: unexpected '{other}'")),
                        }
                    }
                }
                "cycles" => {
                    for (name, node) in map(v, &at, &mut errors) {
                        let at = format!("{at}.{name}");
                        c.cycles.extend(cycle(&fqn, Some(name), node, &at, version, &mut errors));
                    }
                }
                kind if KINDS.contains(&kind) => {
                    let ports = c.ports.entry(kind.to_string()).or_default();
                    for (name, node) in map(v, &at, &mut errors) {
                        if crom::names::resolve("/", "crom", name).ok().as_deref() != Some(name.as_str()) {
                            errors.push(format!("{at}: '{name}' is not a full name, as /scan"));
                        }
                        ports.insert(name.clone(), port(node, &format!("{at}.{name}"), kind, &mut errors));
                    }
                }
                "parameters" => {
                    for (name, limits) in map(v, &at, &mut errors) {
                        let at = format!("{at}.{name}");
                        let mut declared = c.params.remove(name).unwrap_or(Declared {
                            value: None,
                            range: None,
                            read_only: false,
                            required: false,
                        });
                        for (what, value) in map(limits, &at, &mut errors) {
                            match (what.as_str(), value) {
                                ("range", Yaml::List(items)) if items.len() == 2 => {
                                    match (unquoted(&items[0]).parse::<f64>(), unquoted(&items[1]).parse::<f64>()) {
                                        (Ok(low), Ok(high)) => declared.range = Some((low, high)),
                                        _ => errors.push(format!("{at}.range: expected [min, max]")),
                                    }
                                }
                                ("read_only", v) => declared.read_only = scalar(v).as_deref() == Some("true"),
                                ("required", v) => declared.required = scalar(v).as_deref() == Some("true"),
                                (other, _) => errors.push(format!("{at}: unexpected '{other}'")),
                            }
                        }
                        c.params.insert(name.clone(), declared);
                    }
                }
                "memory" => {
                    let mut now = None;
                    let mut most = None;
                    for (what, value) in map(v, &at, &mut errors) {
                        match (what.as_str(), scalar(value).and_then(|t| t.parse::<u64>().ok())) {
                            ("bytes", n) => now = n,
                            ("bytes_most", n) => most = n,
                            (other, _) => errors.push(format!("{at}: unexpected '{other}'")),
                        }
                    }
                    c.memory = now.map(|n| (n, most));
                }
                other => errors.push(format!("{at}: unexpected '{other}'")),
            }
        }
        found.push(c);
    }
    for c in &mut found {
        c.program.clone_from(&program);
    }
    if errors.is_empty() {
        Ok(found)
    } else {
        Err(errors.join("\n"))
    }
}

/// How bad a finding is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    /// The system does not fit together: `crom check` fails.
    Error,
    /// It may not: said, and it does not fail.
    Warning,
    /// What was found, for the record (the bound of a chain).
    Note,
}

/// One thing `crom check` says.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Finding {
    /// How bad.
    pub level: Level,
    /// What, with the names it is about.
    pub text: String,
    /// An error that a contract's declaration of rigor demands (D-167, 11.9): it stops a
    /// deploy even of a system that declares no rigor itself.
    pub demanded: bool,
}

impl Finding {
    /// A note: what was found, for the record.
    pub fn note(text: String) -> Finding {
        Finding { level: Level::Note, text, demanded: false }
    }
}

fn error(text: String) -> Finding {
    Finding { level: Level::Error, text, demanded: false }
}

fn warning(text: String) -> Finding {
    Finding { level: Level::Warning, text, demanded: false }
}

// An error of a property whose contract declares rigor.
fn demanded(text: String) -> Finding {
    Finding { level: Level::Error, text, demanded: true }
}

/// What is checked: the components and what the system says around them.
#[derive(Debug, Clone, Default)]
pub struct Setup {
    /// Every component known.
    pub components: Vec<Component>,
    /// Names written or served outside (patterns with `*`).
    pub external: Vec<String>,
    /// Topics with several writers on purpose.
    pub multi: Vec<String>,
    /// Paths that must be quick.
    pub chains: Vec<Chain>,
    /// The order and activation of activities (D-49 (2)).
    pub schedule: crate::deploy::system::ScheduleDecl,
    /// Processes whose ports are unknown: they may write what nobody else does.
    pub unknown: Vec<String>,
    /// A running system checked with no system file nor seal: what `external:` and `multi:`
    /// would say is not known, and what depends on it is a warning (`crom check --live`).
    pub undeclared: bool,
    /// The ages of what is read are known (not in a running system).
    pub ages_known: bool,
    /// The machines whose daemon runs under real-time scheduling, with its priority.
    pub cromd_realtime: Vec<(String, u32)>,
    /// What the timing analysis needs of the machines (D-99).
    pub machines: timing::Machines,
    /// What the check of parameters and memory needs (D-102).
    pub resources: resources::Resources,
    /// The modes of the system (D-105).
    pub modes: Option<crom::modes::Table>,
    /// Its components take faults on purpose (D-106): the seal says so.
    pub faults: bool,
    /// Its black box is declared (D-109): the seal keeps it on.
    pub blackbox: bool,
    /// Topics whose messages are checked (D-110): the seal carries them.
    pub integrity: Vec<String>,
    /// How long the messages of some topics are good for (Aud-8): the seal carries them.
    pub valid_for: std::collections::BTreeMap<String, Duration>,
    /// The components put back to work when they fall (D-112).
    pub restart: crom::supervise::Table,
    /// `closed: true`: every property of every contract is demanded (11.9, D-167).
    pub closed: bool,
    /// How many errors of the last check a contract's rigor demands: they stop a deploy even
    /// of a system that declares no rigor itself.
    pub demanded: usize,
}

// What is wrong with the restarts (D-112): a component that is not there (only a warning when
// a process whose ports are unknown may be it); one whose process is not known, whose own
// restarts systemd cannot limit.
fn restarts(setup: &Setup) -> Vec<Finding> {
    let mut out = Vec::new();
    for component in setup.restart.components.keys() {
        match setup.components.iter().find(|c| &c.fqn == component) {
            None if setup.unknown.is_empty() => {
                out.push(error(format!("restart: {component} is named, and no process declares it")))
            }
            None => out.push(warning(format!("restart: {component} is named, and no process described declares it"))),
            Some(c) if c.ros2 => out
                .push(error(format!("restart: {component} is a ROS 2 node: CROM does not look after its life cycle"))),
            Some(c) if !c.from.starts_with("process ") => out.push(warning(format!(
                "restart: {component} comes from {}, not from a process of the system: its process is \
                 not known, and how often it is started again cannot be limited",
                c.from
            ))),
            Some(_) => {}
        }
    }
    out
}

// What is wrong with how topic `name` is checked (D-110): a writer that cannot add a check (a ROS 2
// node) or does not (its code does not ask, and the system does not declare it).
fn integrity(setup: &Setup, name: &str, owners: &[&Component], users: &[&Component]) -> Vec<Finding> {
    let mut out = Vec::new();
    let declared = setup.integrity.iter().any(|t| t == name);
    let asked = |c: &&Component, kind: &str| c.ports.get(kind).and_then(|p| p.get(name)).is_some_and(|p| p.integrity);
    let mut readers: Vec<&str> = users.iter().filter(|c| asked(c, "inputs")).map(|c| c.fqn.as_str()).collect();
    let signers = owners.iter().any(|c| asked(c, "outputs"));
    if !declared && readers.is_empty() && !signers {
        return out;
    }
    readers.sort_unstable();
    let mut ros: Vec<&str> = owners.iter().filter(|c| c.ros2).map(|c| c.fqn.as_str()).collect();
    ros.sort_unstable();
    if !ros.is_empty() {
        out.push(error(format!(
            "{name} is checked (integrity), and {} writes it: a ROS 2 node cannot add a check, its readers that check              refuse what it writes",
            list(&ros)
        )));
    }
    if !declared {
        let mut unchecked: Vec<&str> =
            owners.iter().filter(|c| !c.ros2 && !asked(c, "outputs")).map(|c| c.fqn.as_str()).collect();
        unchecked.sort_unstable();
        if !readers.is_empty() && !unchecked.is_empty() {
            out.push(error(format!(
                "{} read {name} with integrity, and {} writes it without: what it writes is refused; declare                  {name} in integrity: of the system, or ask for it in the code of every writer",
                list(&readers),
                list(&unchecked)
            )));
        }
    }
    if matches_any(&setup.external, name) {
        out.push(warning(format!(
            "{name} is checked (integrity) and comes from outside too: only what CROM writers check is read"
        )));
    }
    out
}

fn matches_any(patterns: &[String], name: &str) -> bool {
    patterns.iter().any(|p| crom_core::policy::matches(p, name))
}

fn list(names: &[&str]) -> String {
    names.join(", ")
}

// Who has a port of `kind` called `name`.
fn having<'a>(components: &'a [Component], kind: &str, name: &str) -> Vec<&'a Component> {
    components.iter().filter(|c| c.has(kind, name)).collect()
}

// Guarded states (D-98): a real-time activity that shares one with an activity that is not
// waits as long as the other holds it, and the other can be preempted by anything meanwhile;
// two real-time ones with very different deadlines, the short one waits for the long one.
fn guarded(cs: &[Component]) -> Vec<Finding> {
    let mut out = Vec::new();
    // Per program (a guarded state is of one process) and name: who shares it.
    let mut by_name: BTreeMap<(&str, &str), Vec<(String, &Cycle)>> = BTreeMap::new();
    for c in cs {
        for cycle in &c.cycles {
            let label = cycle.contract.identity.name();
            for lock in &cycle.contract.locks {
                by_name.entry((c.from.as_str(), lock.name.as_str())).or_default().push((label.clone(), cycle));
            }
        }
    }
    for ((_, name), users) in &by_name {
        let (fast, slow): (Vec<_>, Vec<_>) = users.iter().partition(|(_, c)| c.realtime());
        let names = |who: &[&(String, &Cycle)]| list(&who.iter().map(|(l, _)| l.as_str()).collect::<Vec<_>>());
        if !fast.is_empty() && !slow.is_empty() {
            out.push(warning(format!(
                "guarded state '{name}' is shared by {} in real time and by {} without it: the real-time \
                 one waits as long as the other holds it, and that one can be preempted by anything; keep \
                 its section short, or make it real time too (crom ps shows the longest hold)",
                names(&fast),
                names(&slow)
            )));
        }
        let timed: Vec<(&String, Duration)> = fast.iter().filter_map(|(l, c)| Some((l, c.deadline()?))).collect();
        let shortest = timed.iter().min_by_key(|(_, d)| *d);
        let longest = timed.iter().max_by_key(|(_, d)| *d);
        if let (Some((short, s)), Some((long, l))) = (shortest, longest) {
            if *l >= *s * 10 {
                out.push(warning(format!(
                    "guarded state '{name}' is shared by {short} (deadline {}) and {long} (deadline {}): {short} \
                     waits for each section of {long}; keep them well under {}",
                    crom::describe::duration_text(*s),
                    crom::describe::duration_text(*l),
                    crom::describe::duration_text(*s)
                )));
            }
        }
    }
    out
}

/// Everything wrong in `setup`, errors first; the bounds of its chains at the end.
pub fn check(setup: &Setup) -> Vec<Finding> {
    let mut out = Vec::new();
    let cs = &setup.components;

    // The same component twice.
    let mut seen: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
    for c in cs {
        seen.entry(&c.fqn).or_default().push(&c.from);
    }
    for (fqn, froms) in &seen {
        if froms.len() > 1 {
            out.push(error(format!(
                "{fqn} is there {} times ({}): node names must be unique",
                froms.len(),
                list(froms)
            )));
        }
    }

    out.extend(guarded(cs));

    // Every name, with every port on it.
    let families =
        [("topic", "outputs", "inputs"), ("service", "services", "clients"), ("action", "actions", "action_clients")];
    for (family, own, use_) in families {
        let mut names: BTreeSet<&str> = BTreeSet::new();
        for c in cs {
            for kind in [own, use_] {
                names.extend(c.ports.get(kind).into_iter().flat_map(|p| p.keys().map(String::as_str)));
            }
        }
        for name in names {
            let owners = having(cs, own, name);
            let users = having(cs, use_, name);
            // One type, one definition.
            let mut types: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
            let mut hashes: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
            for (c, kind) in owners.iter().map(|c| (c, own)).chain(users.iter().map(|c| (c, use_))) {
                let p = &c.ports[kind][name];
                types.entry(&p.ros_type).or_default().push(&c.fqn);
                if !p.hash.is_empty() {
                    hashes.entry(&p.hash).or_default().push(&c.fqn);
                }
            }
            for who in types.values_mut().chain(hashes.values_mut()) {
                who.sort_unstable();
            }
            let said = |m: &BTreeMap<&str, Vec<&str>>| {
                m.iter().map(|(t, who)| format!("{t} ({})", list(who))).collect::<Vec<_>>().join(", ")
            };
            if types.len() > 1 {
                out.push(error(format!("{name} has {} types: {}", types.len(), said(&types))));
            } else if hashes.len() > 1 {
                let ty = types.keys().next().copied().unwrap_or_default();
                let who: Vec<String> = hashes.values().map(|w| list(w)).collect();
                out.push(error(format!(
                    "{name}: {ty} is not the same message for {}: built from different definitions",
                    who.join(" and ")
                )));
            }
            // Someone at the other side.
            let external = matches_any(&setup.external, name);
            if owners.is_empty() && !external {
                let mut readers: Vec<&str> = users.iter().filter(|c| !c.ros2).map(|c| c.fqn.as_str()).collect();
                readers.sort_unstable();
                if !readers.is_empty() {
                    let ty = users[0].ports[use_][name].ros_type.as_str();
                    let one = readers.len() == 1;
                    let (verb, nobody) = match family {
                        "topic" => (if one { "reads" } else { "read" }, "nobody writes it"),
                        "service" => (if one { "calls" } else { "call" }, "nobody serves it"),
                        _ => (if one { "calls the action" } else { "call the action" }, "nobody serves it"),
                    };
                    let whom = format!("{} {verb} {name} ({ty})", list(&readers));
                    if setup.undeclared {
                        out.push(warning(format!("{whom}: {nobody}; no system file says whether it is external")));
                    } else if setup.unknown.is_empty() {
                        out.push(error(format!("{whom}: {nobody}, and it is not external")));
                    } else {
                        out.push(warning(format!(
                            "{whom}: {nobody} of what was described; perhaps {} (not described); \
                             add it to external: if it comes from outside",
                            setup.unknown.join(" or ")
                        )));
                    }
                }
            }
            // One writer, one server.
            let mut fqns: Vec<&str> = owners.iter().map(|c| c.fqn.as_str()).collect();
            fqns.sort_unstable();
            if owners.len() > 1 {
                match family {
                    "topic" if setup.undeclared && !ALWAYS_MULTI.contains(&name) => out.push(warning(format!(
                        "{name} has {} writers ({}): no system file says whether that is meant (multi:)",
                        owners.len(),
                        list(&fqns)
                    ))),
                    "topic" if !matches_any(&setup.multi, name) && !ALWAYS_MULTI.contains(&name) => {
                        out.push(error(format!(
                            "{name} has {} writers ({}): add it to multi: if that is meant",
                            owners.len(),
                            list(&fqns)
                        )))
                    }
                    "topic" => {}
                    _ => out.push(error(format!(
                        "{name} is served by {} ({}): a call would go to any of them",
                        owners.len(),
                        list(&fqns)
                    ))),
                }
            }
            // A real-time reader of a writer without help (D-85, D-177, MEM-01): an elastic
            // writer gives none (the gateway's, which bring ROS 2 and other machines, neither),
            // so a real-time read of it is bounded, not wait-free: a warning with the bound; an
            // error where the input asks for wait-free reads, which refuses it when it starts.
            if family == "topic" {
                let elastic: Vec<&str> = owners
                    .iter()
                    .filter(|w| w.ros2 || (!w.ports[own][name].fixed && !w.cycles.iter().any(Cycle::realtime)))
                    .map(|w| w.fqn.as_str())
                    .collect();
                for reader in users.iter().filter(|r| !r.ros2 && r.cycles.iter().any(Cycle::realtime)) {
                    let writers: Vec<&str> = elastic.iter().copied().filter(|w| *w != reader.fqn).collect();
                    if writers.is_empty() {
                        continue;
                    }
                    let wait_free = reader.ports[use_][name].wait_free;
                    let fate = if wait_free {
                        "the input asks for wait-free reads (wait_free), so it refuses it when its cycle starts"
                            .to_string()
                    } else {
                        format!(
                            "a real-time read of it tries at most {} times, and is busy (counted) when the writer \
                             overtakes every try",
                            crom::BOUNDED_READ_ATTEMPTS
                        )
                    };
                    let text = format!(
                        "{} has a real-time cycle and reads {name}, which {} writes with memory that grows, \
                         without help: {fate}; declare the output fixed, or write it from a real-time cycle",
                        reader.fqn,
                        list(&writers)
                    );
                    out.push(if wait_free { error(text) } else { warning(text) });
                }
            }
            // Checked (D-110): every writer must add it, or its readers refuse what it writes.
            if family == "topic" {
                out.extend(integrity(setup, name, &owners, &users));
            }
            // Good for long enough (Aud-8): a message that expires before the next one
            // comes leaves the readers with none between them.
            if family == "topic" && setup.ages_known {
                for writer in &owners {
                    let said = writer.ports.get("outputs").and_then(|p| p.get(name)).and_then(|p| p.valid_for);
                    let Some(good_for) = crom::validity::of(said, setup.valid_for.get(name).copied()) else {
                        continue;
                    };
                    // The cycles that own the output write it (I13: by direction and name).
                    let writing = writer.producers(name);
                    let Some(fastest) = writing.iter().filter_map(|c| c.period()).min() else { continue };
                    let worst =
                        writing.iter().filter_map(|c| Some(c.period()? + c.deadline()?)).max().unwrap_or(fastest);
                    if good_for < fastest {
                        out.push(error(format!(
                            "{} writes {name} every {}, each message good for {}: its readers are left with none \
                             between them",
                            writer.fqn,
                            duration_text(fastest),
                            duration_text(good_for)
                        )));
                    } else if good_for < worst {
                        out.push(warning(format!(
                            "{} writes {name} every {}, each message good for {}: up to {} apart when it runs late, \
                             its readers are left with none",
                            writer.fqn,
                            duration_text(fastest),
                            duration_text(good_for),
                            duration_text(worst)
                        )));
                    }
                }
            }
            // Fresh enough.
            if family == "topic" && setup.ages_known {
                for reader in &users {
                    let Some(age) = reader.ports[use_][name].max_age else { continue };
                    for writer in &owners {
                        // The cycle that owns the output (an activity, a stage of a chain) is the
                        // one that writes it; otherwise, any of the component's.
                        let writing = writer.producers(name);
                        let Some(fastest) = writing.iter().filter_map(|c| c.period()).min() else { continue };
                        let worst =
                            writing.iter().filter_map(|c| Some(c.period()? + c.deadline()?)).max().unwrap_or(fastest);
                        if age < fastest {
                            out.push(error(format!(
                                "{} reads {name} with max_age {}: {} writes it every {}, so it is often older",
                                reader.fqn,
                                duration_text(age),
                                writer.fqn,
                                duration_text(fastest)
                            )));
                        } else if age < worst {
                            out.push(warning(format!(
                                "{} reads {name} with max_age {}: {} writes it every {}, up to {} old when it runs late",
                                reader.fqn,
                                duration_text(age),
                                writer.fqn,
                                duration_text(fastest),
                                duration_text(worst)
                            )));
                        }
                    }
                }
            }
        }
    }

    // Names said to be outside or multi that nothing here uses: a mistake in the file.
    for pattern in &setup.external {
        let used =
            cs.iter().any(|c| c.ports.values().flat_map(|p| p.keys()).any(|n| crom_core::policy::matches(pattern, n)));
        if !used {
            out.push(warning(format!("external: nothing here reads or calls {pattern}")));
        }
    }
    for topic in &setup.integrity {
        if !cs.iter().any(|c| c.has("outputs", topic) || c.has("inputs", topic)) {
            out.push(warning(format!("integrity: nothing here writes or reads {topic}")));
        }
    }
    for topic in setup.valid_for.keys() {
        if !cs.iter().any(|c| c.has("outputs", topic)) {
            out.push(warning(format!("valid_for: nothing here writes {topic}")));
        }
    }
    for pattern in &setup.multi {
        let used = cs
            .iter()
            .any(|c| c.ports.get("outputs").is_some_and(|p| p.keys().any(|n| crom_core::policy::matches(pattern, n))));
        if !used {
            out.push(warning(format!("multi: nothing here writes {pattern}")));
        }
    }

    out.extend(loops(cs));
    out.extend(daemon_priorities(setup));
    let (scheduled, tables) = schedule::check(&setup.schedule, cs);
    out.extend(scheduled);
    let on: BTreeMap<String, timing::OnData> = setup
        .schedule
        .activation
        .iter()
        .map(|a| (a.activity.clone(), timing::OnData { topic: a.topic.clone(), at_most: a.at_most }))
        .collect();
    let rigor = timing::Rigor {
        closed: setup.closed,
        chained: setup.chains.iter().flat_map(|l| l.path.iter().skip(1).step_by(2).cloned()).collect(),
    };
    out.extend(timing::check(cs, &setup.machines, &on, &rigor));
    out.extend(resources::parameters(cs, &setup.resources));
    out.extend(resources::memory(cs, &setup.resources));
    if let Some(table) = &setup.modes {
        out.extend(modes::check(table, setup));
    }
    out.extend(restarts(setup));
    let responses = timing::responses(cs, &setup.machines, &on, &rigor);
    for chain in &setup.chains {
        out.extend(chain_finding(chain, cs, &tables, &responses));
    }
    out.sort_by_key(|f| f.level);
    out
}

/// The priority of the interrupts of the network under PREEMPT_RT.
const NETWORK_INTERRUPTS: u32 = 50;

// A daemon under real-time scheduling: above the interrupts of the network it delays what
// it waits for; at or above a component, a burst of network delays the component.
fn daemon_priorities(setup: &Setup) -> Vec<Finding> {
    let mut out = Vec::new();
    for (machine, priority) in &setup.cromd_realtime {
        if *priority >= NETWORK_INTERRUPTS {
            out.push(warning(format!(
                "cromd of {machine} runs at realtime {priority}, at or above the threads of the network \
                 interrupts ({NETWORK_INTERRUPTS} under PREEMPT_RT): it can delay the packets it waits for"
            )));
        }
        let mut below: Vec<String> = Vec::new();
        for c in setup.components.iter().filter(|c| c.machine.as_deref() == Some(machine.as_str())) {
            for cycle in c.cycles.iter().filter(|c| c.realtime()) {
                let theirs = u32::try_from(cycle.contract.executor.priority.unwrap_or(0)).unwrap_or(0);
                if *priority >= theirs {
                    let by = cycle
                        .deadline()
                        .map_or("how often it looks".to_string(), |d| format!("its {} deadline", duration_text(d)));
                    below.push(format!("{} ({theirs}, by {by})", c.fqn));
                }
            }
        }
        if !below.is_empty() {
            out.push(warning(format!(
                "cromd of {machine} runs at realtime {priority}, at or above {}: a burst from the network can \
                 delay them",
                below.join(", ")
            )));
        }
    }
    out
}

// Loops of data among components that have no cycle: each value may set off the next
// without end. With a cycle on the way there is always a period between two turns.
fn loops(cs: &[Component]) -> Vec<Finding> {
    let index: BTreeMap<&str, usize> = cs.iter().enumerate().map(|(i, c)| (c.fqn.as_str(), i)).collect();
    let mut next: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); cs.len()];
    for (i, writer) in cs.iter().enumerate() {
        for topic in writer.ports.get("outputs").into_iter().flat_map(|p| p.keys()) {
            for reader in having(cs, "inputs", topic) {
                next[i].insert(index[reader.fqn.as_str()]);
            }
        }
    }
    let mut out = Vec::new();
    for group in strongly_connected(&next) {
        let cyclic = group.len() > 1 || next[group[0]].contains(&group[0]);
        if cyclic && group.iter().all(|&i| cs[i].cycles.is_empty()) {
            let mut names: Vec<&str> = group.iter().map(|&i| cs[i].fqn.as_str()).collect();
            names.sort_unstable();
            out.push(warning(format!(
                "{} feed each other without a cycle: each value may set off the next without end",
                list(&names)
            )));
        }
    }
    out
}

// Tarjan's components of a graph, each a list of its nodes.
fn strongly_connected(next: &[BTreeSet<usize>]) -> Vec<Vec<usize>> {
    struct State<'a> {
        next: &'a [BTreeSet<usize>],
        index: Vec<Option<usize>>,
        low: Vec<usize>,
        on_stack: Vec<bool>,
        stack: Vec<usize>,
        count: usize,
        groups: Vec<Vec<usize>>,
    }
    fn visit(s: &mut State, v: usize) {
        s.index[v] = Some(s.count);
        s.low[v] = s.count;
        s.count += 1;
        s.stack.push(v);
        s.on_stack[v] = true;
        for &w in s.next[v].iter() {
            match s.index[w] {
                None => {
                    visit(s, w);
                    s.low[v] = s.low[v].min(s.low[w]);
                }
                Some(i) if s.on_stack[w] => s.low[v] = s.low[v].min(i),
                Some(_) => {}
            }
        }
        if Some(s.low[v]) == s.index[v] {
            let mut group = Vec::new();
            while let Some(w) = s.stack.pop() {
                s.on_stack[w] = false;
                group.push(w);
                if w == v {
                    break;
                }
            }
            s.groups.push(group);
        }
    }
    let n = next.len();
    let mut s = State {
        next,
        index: vec![None; n],
        low: vec![0; n],
        on_stack: vec![false; n],
        stack: Vec::new(),
        count: 0,
        groups: Vec::new(),
    };
    for v in 0..n {
        if s.index[v].is_none() {
            visit(&mut s, v);
        }
    }
    s.groups
}

// The one cycle of `c` that writes `topic` (I13): the one that owns it as an output, or the
// only cycle it has; several, or none that owns it among several, is not said.
fn producer<'a>(c: &'a Component, topic: &str) -> Result<&'a Cycle, String> {
    let owning: Vec<&Cycle> = c.cycles.iter().filter(|y| y.contract.owns_output(topic)).collect();
    match (owning.as_slice(), c.cycles.as_slice()) {
        ([one], _) => Ok(one),
        ([], [only]) => Ok(only),
        ([], []) => Err(format!("{} has no cycle: its time cannot be bounded", c.fqn)),
        _ => Err(format!("which cycle of {} writes {topic} is not said (outputs() of its activity)", c.fqn)),
    }
}

// The component and cycle that write `topic`, where there is one.
fn writer_of<'a>(cs: &'a [Component], topic: &str) -> Option<(&'a Component, &'a Cycle)> {
    cs.iter().filter(|c| c.has("outputs", topic)).find_map(|c| producer(c, topic).ok().map(|y| (c, y)))
}

// A stage of a chain, as the bound of the chain needs it.
struct Stage {
    name: String,
    period: Option<Duration>,
    deadline: Option<Duration>,
    response: timing::Outcome,
    link: schedule::Link,
}

// A part of the bound of a chain: what it adds, how it is said, and, when it is not proven,
// why: a hypothesis, never a bound (RT-04).
struct Part {
    adds: Duration,
    said: String,
    hypothesis: Option<String>,
}

// A chain: whether it is there, and how long it may take at most, from when its first topic
// is written to when its last is. Each stage waits for its turn and then takes its bound:
// - not ordered, a period (the data just missed its picture);
// - in a time table, until its offset (for the first, the deadline of the writer: it may
//   have written at the start of its window); the stages before were counted to their
//   deadline, which is where its offset is;
// - relayed in one process, until the one before ends (for the first, the response of the
//   writer);
// - woken by the data, nothing.
// Its bound is its proven response time (D-99, D-167); its deadline if the next one goes by
// the time table (that one starts at its offset whatever), proven only if its response is.
// From one machine to another, the network of the chain is added. A bound built on anything
// not proven (a deadline, a crossing without `network:`) is UNKNOWN, with its hypotheses
// said: a chain declares rigor, so that is an error.
fn chain_finding(
    chain: &Chain,
    cs: &[Component],
    tables: &BTreeMap<String, crom::schedule::Table>,
    responses: &BTreeMap<String, timing::Outcome>,
) -> Vec<Finding> {
    use timing::Outcome;
    let at = format!("chain {} ({})", chain.name, chain.path.join(" → "));
    let mut problems = Vec::new();
    let mut stages: Vec<Stage> = Vec::new();
    // The one before: its activity, its process and its machine.
    let mut before_stage: Option<(String, Option<String>, Option<String>)> = None;
    let mut first_wait: Option<Part> = None;
    let mut parts: Vec<Part> = Vec::new();
    // What the bound needs and nothing gives: not even a hypothesis can stand for it (D-167).
    let mut missing: Vec<String> = Vec::new();
    let no_deadline =
        |who: &str| format!("{who} has no deadline (neither at_most nor a deadline: when it must end is not known)");
    let unproven = |why: &str| match responses.get(why) {
        Some(Outcome::Unknown(r) | Outcome::Fail(r)) => r.clone(),
        _ => "its response is not analysed".to_string(),
    };
    for (i, name) in chain.path.iter().enumerate().filter(|(i, _)| i % 2 == 1) {
        let (before, after) = (&chain.path[i - 1], &chain.path[i + 1]);
        let Some(c) = cs.iter().find(|c| &c.fqn == name) else {
            problems.push(format!("{name} is not a component here"));
            continue;
        };
        if !c.has("inputs", before) {
            problems.push(format!("{name} does not read {before}"));
        }
        if !c.has("outputs", after) {
            problems.push(format!("{name} does not write {after}"));
        }
        if let Some(language) = c.unbounded_language() {
            problems.push(format!(
                "{name} runs in {language} ({}): its time is not bounded (garbage collector, interpreter)",
                c.program.as_deref().unwrap_or_default()
            ));
        }
        let y = match producer(c, after) {
            Ok(y) => y,
            Err(why) => {
                problems.push(why);
                continue;
            }
        };
        let activity = y.contract.identity.name();
        // The first stage follows whoever writes its input.
        let first = before_stage.is_none();
        if first {
            before_stage = writer_of(cs, before)
                .map(|(w, wy)| (wy.contract.identity.name(), w.process.clone(), w.machine.clone()));
        }
        let link = match &before_stage {
            Some((a, process, m)) => {
                schedule::link(tables, Some(a), *process == c.process && *m == c.machine, before, &activity)
            }
            None => schedule::Link::Unchained,
        };
        if first {
            if let Some((w, wy)) = writer_of(cs, before) {
                let writer = wy.contract.identity.name();
                let timed = matches!(link, schedule::Link::TimeTable)
                    || (link == schedule::Link::Relay && !matches!(responses.get(&writer), Some(Outcome::Pass(_))));
                if timed && wy.deadline().is_none() {
                    missing.push(no_deadline(&w.fqn));
                }
                let d = wy.deadline().unwrap_or_default();
                first_wait = match (link, responses.get(&writer)) {
                    (schedule::Link::TimeTable | schedule::Link::Relay, Some(Outcome::Pass(r))) => {
                        let adds = if link == schedule::Link::TimeTable { d } else { *r };
                        Some(Part { adds, said: format!("the writer of {before}"), hypothesis: None })
                    }
                    (schedule::Link::TimeTable | schedule::Link::Relay, _) => Some(Part {
                        adds: d,
                        said: format!("the writer of {before}"),
                        hypothesis: Some(format!(
                            "{} ends within its deadline {} ({})",
                            w.fqn,
                            duration_text(d),
                            unproven(&writer)
                        )),
                    }),
                    _ => None,
                };
            }
        }
        // From one machine to another: what the network adds.
        if let Some((_, _, Some(from))) = &before_stage {
            if let Some(to) = c.machine.as_ref().filter(|to| *to != from) {
                match chain.network {
                    Some(n) => parts.push(Part {
                        adds: n,
                        said: format!("network {} ({from} → {to})", duration_text(n)),
                        hypothesis: None,
                    }),
                    None => parts.push(Part {
                        adds: Duration::ZERO,
                        said: format!("network ({from} → {to})"),
                        hypothesis: Some(format!(
                            "the network from {from} to {to} adds nothing (network: in the chain)"
                        )),
                    }),
                }
            }
        }
        stages.push(Stage {
            name: name.clone(),
            period: y.period(),
            deadline: y.deadline(),
            response: responses.get(&activity).cloned().unwrap_or(Outcome::Unknown(unproven(&activity))),
            link,
        });
        before_stage = Some((activity, c.process.clone(), c.machine.clone()));
    }
    if !problems.is_empty() {
        return vec![error(format!("{at}: {}", problems.join("; ")))];
    }
    for (k, s) in stages.iter().enumerate() {
        let next_by_table = stages.get(k + 1).is_some_and(|n| n.link == schedule::Link::TimeTable);
        let wait = match (s.link, s.period) {
            (schedule::Link::Unchained, Some(p)) => Some(p),
            (schedule::Link::Unchained, None) => None,
            _ => Some(Duration::ZERO),
        };
        let needs_deadline = !matches!((&s.response, next_by_table), (Outcome::Pass(_), false));
        if needs_deadline && s.deadline.is_none() {
            missing.push(no_deadline(&s.name));
        }
        let deadline = s.deadline.unwrap_or_default();
        let (bound, word, hypothesis) = match (&s.response, next_by_table) {
            (Outcome::Pass(_), true) => (deadline, "deadline", None),
            (Outcome::Pass(r), false) => (*r, "response", None),
            (Outcome::Fail(why) | Outcome::Unknown(why), _) => (
                deadline,
                "deadline",
                Some(format!("{} ends within its deadline {} ({why})", s.name, duration_text(deadline))),
            ),
        };
        let b = duration_text(bound);
        // The first one, scheduled after the writer of its input, waits for it.
        let writer = if k == 0 { first_wait.take() } else { None };
        let said = match (s.link, wait, &writer) {
            (schedule::Link::Unchained, Some(p), _) => format!("{} {} period + {b} {word}", s.name, duration_text(p)),
            (_, _, Some(w)) => {
                format!("{} {b} {word} after the writer of its input ({})", s.name, duration_text(w.adds))
            }
            (schedule::Link::OnData, _, _) => format!("{} {b} {word} (woken by its data)", s.name),
            _ => format!("{} {b} {word} (scheduled after the stage before)", s.name),
        };
        let hypothesis = match wait {
            Some(_) => hypothesis,
            None => Some(format!("{} is woken by something else than this data and has no period", s.name)),
        };
        if let Some(w) = writer {
            parts.push(Part { adds: w.adds, said: String::new(), hypothesis: w.hypothesis });
        }
        parts.push(Part { adds: wait.unwrap_or_default() + bound, said, hypothesis });
    }
    let total: Duration = parts.iter().map(|p| p.adds).sum();
    let bound = format!("at most {} (limit {})", duration_text(total), duration_text(chain.max_latency));
    let hypotheses: Vec<&str> = parts.iter().filter_map(|p| p.hypothesis.as_deref()).collect();
    let said: Vec<&str> = parts.iter().map(|p| p.said.as_str()).filter(|s| !s.is_empty()).collect();
    let property =
        |verdict, text| timing::Property { subject: at.clone(), property: "latency", verdict, rigor: true, text };
    let p = if !missing.is_empty() {
        missing.dedup();
        property(timing::Verdict::Unknown, format!("{at}: not known: {}", missing.join("; ")))
    } else if !hypotheses.is_empty() {
        property(
            timing::Verdict::Unknown,
            format!("{at}: not proven: if {}, it is {bound}", hypotheses.join(", and if ")),
        )
    } else if total > chain.max_latency {
        property(timing::Verdict::Fail, format!("{at}: {bound}: {}", said.join(", ")))
    } else {
        property(timing::Verdict::Pass, format!("{at}: {bound}"))
    };
    p.finding().into_iter().collect()
}

/// The findings as `crom check` prints them, after `header`, and how many errors there are.
pub fn report(header: &str, findings: &[Finding]) -> (String, usize) {
    let mut out = format!("{header}\n");
    for f in findings {
        let mark = match f.level {
            Level::Error => "!",
            Level::Warning => "~",
            Level::Note => " ",
        };
        out.push_str(&format!("  {mark} {}\n", f.text));
    }
    let errors = findings.iter().filter(|f| f.level == Level::Error).count();
    let warnings = findings.iter().filter(|f| f.level == Level::Warning).count();
    let plural = |n: usize, word: &str| format!("{n} {word}{}", if n == 1 { "" } else { "s" });
    let fine = if errors == 0 { "fine: " } else { "" };
    out.push_str(&format!("{fine}{}, {}\n", plural(errors, "error"), plural(warnings, "warning")));
    (out, errors)
}

/// What `crom check` was asked for.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Request {
    /// The system; `crom.system.yaml` here if there is one.
    pub file: Option<std::path::PathBuf>,
    /// Descriptions written before (by `--crom-describe` or by hand); `<process>=<file>`: that
    /// of a process of the system, which is then not asked.
    pub descriptions: Vec<std::path::PathBuf>,
    /// Look at the running domain instead of asking the processes.
    pub live: bool,
    /// How long each process has to describe itself.
    pub timeout: Duration,
    /// Seal what was checked into this file, if it fits together (D-48).
    pub seal: Option<std::path::PathBuf>,
}

impl Default for Request {
    fn default() -> Self {
        Request { file: None, descriptions: Vec::new(), live: false, timeout: collect::TIMEOUT, seal: None }
    }
}

/// Reads the arguments after `check`.
pub fn parse_args(args: &[&str]) -> Result<Request, String> {
    from(&crate::grammar::read(&[&["check"], args].concat())?)
}

/// What `crom check` asks for, from what the grammar read.
pub fn from(p: &crate::grammar::Parsed<'_>) -> Result<Request, String> {
    let r = Request {
        file: p.text("--file").map(Into::into),
        descriptions: p.args.iter().map(Into::into).collect(),
        live: p.has("--live"),
        timeout: p.time("--timeout").unwrap_or(collect::TIMEOUT),
        seal: p.text("--seal").map(Into::into),
    };
    if r.live && r.seal.is_some() {
        return Err("check: a running domain is not sealed from what it shows: --seal checks the processes".into());
    }
    if r.live && !r.descriptions.is_empty() {
        return Err("check: --live looks at the running domain; descriptions are for a check before it runs".into());
    }
    Ok(r)
}

fn setup_of(system: Option<&crate::deploy::system::System>) -> Setup {
    let mut setup = Setup { ages_known: true, ..Setup::default() };
    if let Some(s) = system {
        setup.cromd_realtime =
            s.machines.iter().filter_map(|m| m.cromd.realtime.map(|r| (m.name.clone(), r))).collect();
        setup.external.clone_from(&s.external);
        setup.multi.clone_from(&s.multi);
        setup.chains.clone_from(&s.chains);
        setup.schedule.clone_from(&s.schedule);
        setup.machines.budgets.clone_from(&s.budgets);
        setup.machines.sections.clone_from(&s.sections);
        setup.machines.sections_by.clone_from(&s.sections_by);
        if let Some(t) = s.timing {
            setup.machines.timing.insert(String::new(), t);
        }
        setup.modes.clone_from(&s.modes);
        setup.faults = s.faults;
        setup.blackbox = s.blackbox.is_some();
        setup.integrity.clone_from(&s.integrity);
        setup.valid_for.clone_from(&s.valid_for);
        setup.restart.clone_from(&s.restart);
        setup.closed = s.closed;
        for m in &s.machines {
            if let Some(n) = m.cores {
                setup.machines.cores.insert(m.name.clone(), n);
            }
            if let Some(t) = m.timing {
                setup.machines.timing.insert(m.name.clone(), t);
            }
            for p in &m.processes {
                setup.machines.processes.insert((m.name.clone(), p.name.clone()), (p.cpus.clone(), p.realtime));
                let memory = p.memory;
                setup
                    .resources
                    .processes
                    .insert((m.name.clone(), p.name.clone()), resources::ProcessFacts { run: p.run.clone(), memory });
            }
            if let Some(shm) = m.shm {
                setup.resources.shm.insert(m.name.clone(), shm);
            }
        }
    }
    // This computer, for what is checked here without a machine.
    if let Some(shm) = resources::local_shm() {
        setup.resources.shm.entry(String::new()).or_insert(shm);
    }
    setup.resources.sealed.insert(String::new(), crom_shm::sealed::on());
    if let Ok(n) = std::thread::available_parallelism() {
        setup.machines.cores.entry(String::new()).or_insert(u32::try_from(n.get()).unwrap_or(u32::MAX));
    }
    setup
}

fn header(start: String, setup: &Setup) -> String {
    let mut h = start;
    if !setup.unknown.is_empty() {
        h.push_str(&format!(" (not described: {})", setup.unknown.join(", ")));
    }
    if !setup.external.is_empty() {
        h.push_str(&format!("; external: {}", setup.external.join(", ")));
    }
    h
}

/// `crom check` of the processes of `system` (its file is `file`) and of `descriptions`:
/// the report, and how many errors it found.
pub fn check_system(
    system: Option<&crate::deploy::system::System>,
    file: &std::path::Path,
    descriptions: &[std::path::PathBuf],
    timeout: Duration,
) -> Result<(String, usize), String> {
    checked(system, file, descriptions, timeout).map(|(text, errors, _)| (text, errors))
}

/// What a sealed system allows: the components checked, each on its machine (any, if not
/// known), with their ports, and what is outside and multi.
pub fn seal_of(setup: &Setup) -> crom::sealed::Sealed {
    use crom::sealed::{SealedComponent, SealedPort, ANY_MACHINE};
    let mut sealed = crom::sealed::Sealed {
        external: setup.external.clone(),
        multi: setup.multi.clone(),
        faults: setup.faults,
        blackbox: setup.blackbox,
        integrity: setup.integrity.clone(),
        valid_for: setup.valid_for.clone(),
        ..crom::sealed::Sealed::default()
    };
    for c in setup.components.iter().filter(|c| !c.ros2) {
        let mut sc =
            SealedComponent { machine: c.machine.clone().unwrap_or_else(|| ANY_MACHINE.into()), ..Default::default() };
        for (kind, ports) in &c.ports {
            let into = sc.ports.entry(kind.clone()).or_default();
            for (name, p) in ports {
                let max_age = if kind == "inputs" { p.max_age } else { None };
                into.insert(name.clone(), SealedPort { ros_type: p.ros_type.clone(), hash: p.hash.clone(), max_age });
            }
        }
        // The contract of each cycle, as it was checked (D-167, SAFE-01).
        for y in &c.cycles {
            let mut contract = y.contract.clone();
            contract.identity = crom::contract::Identity::default();
            sc.contracts.insert(y.name().unwrap_or_default().to_string(), contract);
        }
        sealed.components.insert(c.fqn.clone(), sc);
    }
    sealed
}

/// [`check_system`], and what it checked.
pub fn checked(
    system: Option<&crate::deploy::system::System>,
    file: &std::path::Path,
    descriptions: &[std::path::PathBuf],
    timeout: Duration,
) -> Result<(String, usize, Setup), String> {
    let (header, findings, setup) = gathered(system, file, descriptions, timeout)?;
    let (text, errors) = report(&header, &findings);
    Ok((text, errors, setup))
}

// The system with the descriptions given for its processes (`<process>=<file>`, or
// `<machine>/<process>=<file>` where the name is of several), and the others.
fn given(
    system: Option<&crate::deploy::system::System>,
    descriptions: &[std::path::PathBuf],
) -> Result<(Option<crate::deploy::system::System>, Vec<std::path::PathBuf>), String> {
    let mut system = system.cloned();
    let mut others = Vec::new();
    for d in descriptions {
        let text = d.to_string_lossy();
        let Some((name, file)) = text.split_once('=').filter(|_| !d.exists()) else {
            others.push(d.clone());
            continue;
        };
        let Some(system) = system.as_mut() else {
            return Err(format!("check: {text}: there is no system file with a process called {name} (--file F)"));
        };
        let mut found: Vec<_> = system
            .machines
            .iter_mut()
            .flat_map(|m| {
                let machine = m.name.clone();
                m.processes.iter_mut().filter(move |p| p.name == name || format!("{machine}/{}", p.name) == name)
            })
            .collect();
        match found.as_mut_slice() {
            [] => return Err(format!("check: {text}: no process of the system is called {name}")),
            [process] => {
                // Relative to where it is given, not to the system file.
                let path = std::env::current_dir().map_err(|e| format!("check: {text}: {e}"))?.join(file);
                process.describe = crate::deploy::system::Describe::File(path.display().to_string());
            }
            _ => return Err(format!("check: {text}: several machines have a process {name}: say <machine>/{name}")),
        }
    }
    Ok((system, others))
}

// What a check found: its header, its findings in order, and what it looked at.
fn gathered(
    system: Option<&crate::deploy::system::System>,
    file: &std::path::Path,
    descriptions: &[std::path::PathBuf],
    timeout: Duration,
) -> Result<(String, Vec<Finding>, Setup), String> {
    let (system, descriptions) = given(system, descriptions)?;
    let (system, descriptions) = (system.as_ref(), descriptions.as_slice());
    let mut setup = setup_of(system);
    let mut findings = Vec::new();
    let mut said = Vec::new();
    if let Some(system) = system {
        let workspace = file.parent().filter(|p| !p.as_os_str().is_empty()).unwrap_or(std::path::Path::new("."));
        setup.resources.root = workspace.to_path_buf();
        let collected = collect::collect(system, workspace, timeout)?;
        said.push(format!("{} process{}", collected.processes, if collected.processes == 1 { "" } else { "es" }));
        setup.components = collected.components;
        setup.unknown = collected.unknown;
        findings = collected.findings;
    }
    for d in descriptions {
        let text = std::fs::read_to_string(d).map_err(|e| format!("cannot read {}: {e}", d.display()))?;
        match read(&text, &d.display().to_string()) {
            Ok(found) => setup.components.extend(found),
            Err(e) => findings.push(error(e)),
        }
    }
    if !descriptions.is_empty() {
        said.push(format!("{} file{}", descriptions.len(), if descriptions.len() == 1 { "" } else { "s" }));
    }
    let n = setup.components.len();
    let start = format!("crom check: {n} component{} in {}", if n == 1 { "" } else { "s" }, said.join(" and "));
    findings.extend(check(&setup));
    findings.sort_by_key(|f| f.level);
    setup.demanded = findings.iter().filter(|f| f.demanded).count();
    Ok((header(start, &setup), findings, setup))
}

/// Writes the seal of `setup` (checked with no errors) into `file`: what it says.
pub fn write_seal(setup: &Setup, file: &std::path::Path) -> Result<String, String> {
    let sealed = seal_of(setup);
    std::fs::write(file, sealed.text()).map_err(|e| format!("cannot write {}: {e}", file.display()))?;
    let mut said = format!(
        "sealed into {} (fingerprint {}): {} component(s)\n",
        file.display(),
        crom::sealed::short(&sealed.fingerprint()),
        sealed.components.len()
    );
    if !setup.unknown.is_empty() {
        said.push_str(&format!(
            "  ~ not described: {}: if they make CROM components, a sealed system refuses them\n",
            setup.unknown.join(", ")
        ));
    }
    Ok(said)
}

/// What says what a running system declares around its components (`crom check --live`).
pub enum AroundLive<'a> {
    /// Its system file (`--file F`, or `crom.system.yaml` here).
    File(&'a crate::deploy::system::System),
    /// The seal of its domain (`crom check --seal`, a deploy of a closed system).
    Seal(&'a crom::sealed::Sealed),
    /// Nothing: `external:` and `multi:` are not known.
    Nothing,
}

/// `crom check --live`: the running domain, with what `declared` says around it.
pub fn check_live(declared: AroundLive<'_>, view: &crate::View) -> (String, usize) {
    let (header, findings, _) = gathered_live(declared, view);
    report(&header, &findings)
}

fn gathered_live(declared: AroundLive<'_>, view: &crate::View) -> (String, Vec<Finding>, Setup) {
    let mut setup = setup_of(match declared {
        AroundLive::File(system) => Some(system),
        _ => None,
    });
    let said = match declared {
        AroundLive::File(_) => "",
        AroundLive::Seal(seal) => {
            setup.external.clone_from(&seal.external);
            setup.multi.clone_from(&seal.multi);
            setup.integrity.clone_from(&seal.integrity);
            setup.valid_for.clone_from(&seal.valid_for);
            (setup.faults, setup.blackbox) = (seal.faults, seal.blackbox);
            "; what is external and multi: from the seal of the domain"
        }
        AroundLive::Nothing => {
            setup.undeclared = true;
            "; no system file here nor seal of the domain: what is external and multi is not known \
             (--file F says it)"
        }
    };
    setup.ages_known = false;
    setup.components = live::components(view);
    let n = setup.components.len();
    let ros2 = setup.components.iter().filter(|c| c.ros2).count();
    let start = format!(
        "crom check --live: {n} component{} running ({ros2} of them ROS 2 nodes); max_age is only in \
         descriptions: freshness not checked{said}",
        if n == 1 { "" } else { "s" }
    );
    let findings = check(&setup);
    (header(start, &setup), findings, setup)
}

/// What `crom check` found, gathered once: as text and as JSON (D-118 I).
pub struct CheckAnswer {
    /// What was checked.
    pub header: String,
    /// What was found, errors first.
    pub findings: Vec<Finding>,
    /// The components looked at.
    pub components: Vec<String>,
    /// What sealing said, when asked to seal.
    pub sealed: Option<String>,
}

impl CheckAnswer {
    /// How many errors.
    pub fn errors(&self) -> usize {
        self.findings.iter().filter(|f| f.level == Level::Error).count()
    }
}

impl crate::views::Answer for CheckAnswer {
    fn shape(&self) -> &'static crate::shape::Shape {
        &crate::shape::CHECK
    }

    fn text(&self) -> String {
        let (mut text, _) = report(&self.header, &self.findings);
        text.push_str(self.sealed.as_deref().unwrap_or(""));
        text
    }

    fn json(&self) -> crate::json::Value {
        use crate::json::Value;
        let findings = self
            .findings
            .iter()
            .map(|f| {
                let level = match f.level {
                    Level::Error => "error",
                    Level::Warning => "warning",
                    Level::Note => "note",
                };
                Value::obj(vec![("level", Value::Str(level.into())), ("text", Value::Str(f.text.clone()))])
            })
            .collect();
        Value::answer(vec![
            ("fits", Value::Bool(self.errors() == 0)),
            ("errors", Value::Int(i64::try_from(self.errors()).unwrap_or(i64::MAX))),
            ("components", Value::List(self.components.iter().cloned().map(Value::Str).collect())),
            ("findings", Value::List(findings)),
            ("sealed", Value::maybe(self.sealed.as_deref().map(str::trim_end))),
        ])
    }
}

/// What a request finds, gathered once (and the seal written, if asked and it fits).
pub fn answer(request: &Request, domain: Option<&crom::Domain>) -> Result<CheckAnswer, String> {
    let default = std::path::PathBuf::from(crate::deploy::system::FILE);
    let file = request.file.clone().unwrap_or_else(|| default.clone());
    let system = if request.file.is_some() || default.exists() { Some(crate::deploy::load(&file)?) } else { None };
    let (header, findings, setup) = if request.live {
        let domain = domain.ok_or("check --live: no domain to look at")?;
        let seal = if system.is_none() { crom::sealed::of_domain(domain)? } else { None };
        let declared = match (&system, &seal) {
            (Some(system), _) => AroundLive::File(system),
            (None, Some(seal)) => AroundLive::Seal(seal),
            (None, None) => AroundLive::Nothing,
        };
        gathered_live(declared, &crate::View::take(domain)?)
    } else {
        if system.is_none() && request.descriptions.is_empty() {
            return Err(format!(
                "check: no {} here, and no descriptions: say what to check (--file F, or files written \
                 with CROM_DESCRIBE)",
                crate::deploy::system::FILE
            ));
        }
        gathered(system.as_ref(), &file, &request.descriptions, request.timeout)?
    };
    let components = setup.components.iter().map(|c| c.fqn.clone()).collect();
    let mut answer = CheckAnswer { header, findings, components, sealed: None };
    if let Some(seal) = &request.seal {
        answer.sealed = Some(if answer.errors() == 0 {
            write_seal(&setup, seal)?
        } else {
            format!("not sealed into {}: it does not fit together\n", seal.display())
        });
    }
    Ok(answer)
}

/// Runs a request: the report, and how many errors it found.
pub fn run(request: &Request, domain: Option<&crom::Domain>) -> Result<(String, usize), String> {
    use crate::views::Answer as _;
    let answer = answer(request, domain)?;
    Ok((answer.text(), answer.errors()))
}
