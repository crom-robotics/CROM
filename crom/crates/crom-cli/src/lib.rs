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

//! The `crom` command as a library, so that every subcommand can be tested.
//!
//! It looks at the local domain: the endpoint records components leave and the
//! topics in shared memory. `echo` and `hz` join the domain as a component, so
//! they also work on topics published by ROS 2 nodes while `cromd` is running.

#![forbid(unsafe_code)]

use crom::{Component, Domain, Options, SampleInfo, Value};
use crom_core::endpoint::{scan, Direction, EndpointRecord};
use crom_core::names::node_fqn;
use crom_idl::{Arity, BaseType, Registry, Source};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::time::{Duration, Instant};

pub mod access;
pub mod bag;
pub mod blackbox;
pub mod check;
pub mod complete;
pub mod daemon;
pub mod deploy;
pub mod extension;
pub mod fault;
pub mod grammar;
pub mod json;
pub mod livegraph;
pub mod mode;
pub mod monitor;
pub mod observe;
pub mod param;
pub mod restart;
pub mod sbom;
pub mod seal;
pub mod security;
pub mod shape;
pub mod shell;
pub mod trace;
pub mod views;
pub use monitor::View;
pub use param::ParamAction;
use views::Answer as _;

/// What `crom help` says, made from the grammar ([`grammar::usage`]).
pub fn usage() -> String {
    grammar::usage()
}

/// Largest sequence printed in full by `topic echo`.
const MAX_ITEMS: usize = 16;

// Valid records of the domain; unreadable ones are ignored here (cromd reports them).
fn records(domain: &Domain) -> Result<Vec<EndpointRecord>, String> {
    let found =
        scan(&domain.endpoints_dir()).map_err(|e| format!("cannot read {}: {e}", domain.endpoints_dir().display()))?;
    Ok(found.into_iter().filter_map(|(_, r)| r.ok()).collect())
}

// Only what is a topic: neither services nor the hidden topics they are made of.
fn topic_records(domain: &Domain) -> Result<Vec<EndpointRecord>, String> {
    let mut all = records(domain)?;
    all.retain(|r| {
        matches!(r.direction, Direction::Publisher | Direction::Subscription)
            && !crom_core::endpoint::is_internal(&r.topic)
    });
    Ok(all)
}

/// `crom node list`: the components of this machine and, with cromd running, the nodes outside it.
pub fn node_list(domain: &Domain) -> Result<String, String> {
    let mut nodes: BTreeSet<String> =
        records(domain)?.iter().filter_map(|r| node_fqn(&r.namespace, &r.node).ok()).collect();
    nodes.extend(monitor::outside_nodes(&View::take(domain)?));
    Ok(nodes.into_iter().map(|n| n + "\n").collect())
}

/// `crom topic list`: the topics of this machine and, with cromd running, those outside it.
pub fn topic_list(domain: &Domain, with_types: bool) -> Result<String, String> {
    Ok(views::TopicList::take(domain, with_types)?.text())
}

/// `crom topic info <topic>`
pub fn topic_info(domain: &Domain, topic: &str) -> Result<String, String> {
    Ok(views::TopicInfo::take(domain, topic)?.text())
}

/// How many messages of `topic` each reading process refused because their check did not
/// match (D-110), by pid: what the readers count in their places in the slots.
pub fn refused_by(domain: &Domain, topic: &str) -> BTreeMap<u32, u64> {
    let mut by = BTreeMap::new();
    let base = domain.shm_dir();
    for writer in crom_shm::writers(base, topic).unwrap_or_default() {
        let Ok(slot) = crom_shm::slot_name(topic, &writer) else { continue };
        let Ok(info) = crom_shm::inspect(base, &slot) else { continue };
        for r in info.readers.iter().filter(|r| r.rejected > 0) {
            *by.entry(r.pid).or_insert(0) += r.rejected;
        }
    }
    by
}

// The type and message size of a topic, from the records of the domain.
fn declared(domain: &Domain, topic: &str) -> Result<Option<(String, u64)>, String> {
    let all: Vec<EndpointRecord> = topic_records(domain)?.into_iter().filter(|r| r.topic == topic).collect();
    // A publisher knows best; otherwise any subscriber.
    let pick = all.iter().find(|r| r.direction == Direction::Publisher).or(all.first());
    Ok(pick.map(|r| (r.ros_type.clone(), all.iter().map(|r| r.capacity).max().unwrap_or(r.capacity))))
}

/// Where a subcommand finds the type of a topic and the size of its messages.
fn resolve_type(domain: &Domain, topic: &str, given: Option<&str>) -> Result<(String, usize), String> {
    // The components of this machine know best; otherwise, whoever declares it outside.
    let found = match declared(domain, topic)? {
        Some(found) => Some(found),
        None => monitor::outside_topics(&View::take(domain)?)
            .remove(topic)
            .and_then(|types| types.into_iter().next())
            .map(|ros_type| (ros_type, Options::default().capacity as u64)),
    };
    let capacity =
        found.as_ref().map_or(Options::default().capacity, |(_, c)| usize::try_from(*c).unwrap_or(usize::MAX));
    match (given, found) {
        (Some(t), _) => Ok((t.to_string(), capacity)),
        (None, Some((t, _))) => Ok((t, capacity)),
        (None, None) => Err(format!("nobody in this domain declares '{topic}': give its type")),
    }
}

/// Prints a message in the style of `ros2 topic echo`.
pub fn format_message<S: Source>(registry: &mut Registry<S>, ros_type: &str, value: &Value) -> Result<String, String> {
    let mut out = String::new();
    write_struct(registry, ros_type, value, 0, &mut out)?;
    Ok(out)
}

fn write_struct<S: Source>(
    registry: &mut Registry<S>,
    ros_type: &str,
    value: &Value,
    depth: usize,
    out: &mut String,
) -> Result<(), String> {
    let spec = registry.spec(ros_type).map_err(|e| e.to_string())?.clone();
    let Value::Struct(values) = value else { return Err(format!("{ros_type}: not a structure")) };
    let pad = "  ".repeat(depth);
    for (field, v) in spec.fields.iter().zip(values) {
        match (&field.ty.base, &field.ty.arity, v) {
            (BaseType::Nested(nested), Arity::Single, v) => {
                let _ = writeln!(out, "{pad}{}:", field.name);
                write_struct(registry, nested, v, depth + 1, out)?;
            }
            (BaseType::Nested(nested), _, Value::List(items)) => {
                if items.is_empty() {
                    let _ = writeln!(out, "{pad}{}: []", field.name);
                    continue;
                }
                let _ = writeln!(out, "{pad}{}:", field.name);
                for item in items.iter().take(MAX_ITEMS) {
                    // First line of each element starts with "- ".
                    let mut block = String::new();
                    write_struct(registry, nested, item, depth + 1, &mut block)?;
                    let marker = format!("{pad}- ");
                    out.push_str(&block.replacen(&"  ".repeat(depth + 1), &marker, 1));
                }
                if items.len() > MAX_ITEMS {
                    let _ = writeln!(out, "{pad}# ... {} elements in total", items.len());
                }
            }
            (_, _, v) => {
                let _ = writeln!(out, "{pad}{}: {}", field.name, scalar(v));
            }
        }
    }
    Ok(())
}

fn scalar(v: &Value) -> String {
    let list = |items: Vec<String>, total: usize| {
        let more = if total > MAX_ITEMS { format!(", ... ({total} in total)") } else { String::new() };
        format!("[{}{more}]", items.join(", "))
    };
    match v {
        Value::Bool(x) => x.to_string(),
        Value::I8(x) => x.to_string(),
        Value::U8(x) => x.to_string(),
        Value::I16(x) => x.to_string(),
        Value::U16(x) => x.to_string(),
        Value::I32(x) => x.to_string(),
        Value::U32(x) => x.to_string(),
        Value::I64(x) => x.to_string(),
        Value::U64(x) => x.to_string(),
        Value::F32(x) => format!("{x:?}"),
        Value::F64(x) => format!("{x:?}"),
        Value::String(s) => format!("{s:?}"),
        Value::Bytes(b) => list(b.iter().take(MAX_ITEMS).map(u8::to_string).collect(), b.len()),
        Value::List(l) => list(l.iter().take(MAX_ITEMS).map(scalar).collect(), l.len()),
        Value::Struct(_) => "{...}".to_string(),
    }
}

/// What `echo` and `hz` stop on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limits {
    /// Stop after this many messages; `None` means run until the timeout.
    pub count: Option<u64>,
    /// Stop after this long; `None` means run until the count.
    pub timeout: Option<Duration>,
}

/// `crom topic echo`: prints each new message to `sink`. Returns how many it printed.
pub fn topic_echo<S: Source>(
    component: &mut Component<S>,
    registry: &mut Registry<S>,
    topic: &str,
    given_type: Option<&str>,
    limits: Limits,
    mut sink: impl FnMut(&str),
) -> Result<u64, String> {
    let (ros_type, capacity) = resolve_type(component.domain(), topic, given_type)?;
    let mut input =
        component.connect_dyn(topic, &ros_type, Options::with_capacity(capacity)).map_err(|e| e.to_string())?;
    let start = Instant::now();
    let mut printed = 0u64;
    loop {
        if limits.count.is_some_and(|n| printed >= n) {
            break;
        }
        let left = match limits.timeout {
            Some(t) if start.elapsed() >= t => break,
            Some(t) => t - start.elapsed(),
            None => Duration::from_secs(3600),
        };
        if !input.wait(left.min(Duration::from_millis(200))).map_err(|e| e.to_string())? {
            continue;
        }
        // One message per writer that published: none is skipped when several write at once.
        let mut failure = None;
        input
            .drain(|value, _| {
                if failure.is_some() || limits.count.is_some_and(|n| printed >= n) {
                    return;
                }
                match format_message(registry, &ros_type, value) {
                    Ok(mut text) => {
                        text.push_str("---\n");
                        sink(&text);
                        printed += 1;
                    }
                    Err(e) => failure = Some(e),
                }
            })
            .map_err(|e| e.to_string())?;
        if let Some(e) = failure {
            return Err(e);
        }
    }
    Ok(printed)
}

/// What `crom topic echo` says when nothing arrived: and why that may be.
pub fn nothing_arrived(domain: &Domain, topic: &str, waited: Option<Duration>) -> String {
    let mut out = match waited {
        Some(t) => format!("nothing arrived on {topic} in {:.1} s", t.as_secs_f64()),
        None => format!("nothing arrived on {topic}"),
    };
    if !crom_shm::FileLock::is_held(&domain.daemon_lock()).unwrap_or(false) {
        out.push_str(&format!(
            "; no cromd serves domain {}: what ROS 2 nodes and other machines publish is not seen",
            domain.id()
        ));
    }
    out
}

/// Result of `crom topic hz`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rate {
    /// Messages seen.
    pub messages: u64,
    /// Messages the writer published in between that were never seen (only the latest value is kept).
    pub skipped: u64,
    /// Average rate in hertz, by the writer's own timestamps.
    pub hz: f64,
    /// Shortest gap between consecutive publications, in seconds.
    pub min_period: f64,
    /// Longest gap between consecutive publications, in seconds.
    pub max_period: f64,
}

impl Rate {
    /// One line, like `ros2 topic hz`.
    pub fn report(&self) -> String {
        if self.messages < 2 {
            return format!("no rate: {} message(s) received\n", self.messages);
        }
        format!(
            "average rate: {:.3} Hz\n\tmin: {:.6}s max: {:.6}s messages: {} skipped: {}\n",
            self.hz, self.min_period, self.max_period, self.messages, self.skipped
        )
    }
}

/// `crom topic hz`: measures the rate from the stamps and sequence numbers of the writers.
pub fn topic_hz<S: Source>(
    component: &mut Component<S>,
    topic: &str,
    given_type: Option<&str>,
    limits: Limits,
) -> Result<Rate, String> {
    let (ros_type, capacity) = resolve_type(component.domain(), topic, given_type)?;
    let mut input =
        component.connect_dyn(topic, &ros_type, Options::with_capacity(capacity)).map_err(|e| e.to_string())?;
    let start = Instant::now();
    // Stamps of the first and of the latest message seen, and the publications in between.
    let mut first: Option<i64> = None;
    let mut last: Option<i64> = None;
    let mut published = 0u64;
    // Latest sequence number of each writer: every writer counts on its own.
    let mut sequences: BTreeMap<u64, u64> = BTreeMap::new();
    let mut rate = Rate { messages: 0, skipped: 0, hz: 0.0, min_period: f64::INFINITY, max_period: 0.0 };
    let mut batch: Vec<SampleInfo> = Vec::new();
    // What the topic already held says nothing about its rate: only where each writer was.
    input
        .drain(|_, info| {
            sequences.insert(info.writer, info.seq);
        })
        .map_err(|e| e.to_string())?;
    loop {
        if limits.count.is_some_and(|n| rate.messages >= n) {
            break;
        }
        let left = match limits.timeout {
            Some(t) if start.elapsed() >= t => break,
            Some(t) => t - start.elapsed(),
            None => Duration::from_secs(3600),
        };
        if !input.wait(left.min(Duration::from_millis(200))).map_err(|e| e.to_string())? {
            continue;
        }
        // The values themselves are not needed, only that they were taken.
        batch.clear();
        input.drain(|_, info| batch.push(info)).map_err(|e| e.to_string())?;
        for info in &batch {
            if limits.count.is_some_and(|n| rate.messages >= n) {
                break;
            }
            rate.messages += 1;
            // A gap in the sequence of a writer is that many publications we did not see.
            let steps = match sequences.insert(info.writer, info.seq) {
                Some(seq) => info.seq.saturating_sub(seq).max(1),
                None => 1,
            };
            if let Some(stamp) = last {
                rate.skipped += steps - 1;
                published += steps;
                let period = ((info.stamp.nanos() - stamp) as f64 / 1e9 / steps as f64).max(0.0);
                rate.min_period = rate.min_period.min(period);
                rate.max_period = rate.max_period.max(period);
            }
            first.get_or_insert(info.stamp.nanos());
            last = Some(info.stamp.nanos());
        }
    }
    if let (Some(t0), Some(t1)) = (first, last) {
        if published > 0 && t1 > t0 {
            rate.hz = published as f64 / ((t1 - t0) as f64 / 1e9);
        }
    }
    if rate.messages < 2 {
        rate.min_period = 0.0;
    }
    Ok(rate)
}

/// Parsed command line.
#[derive(Debug, Clone, PartialEq)]
pub enum Command {
    /// `deploy ...`
    Deploy(deploy::Request),
    /// `security [enable | disable | status]`
    Security(security::Request),
    /// `daemon [stop | restart | status]`
    Daemon(daemon::Request),
    /// `node list`
    NodeList,
    /// `topic list [-t]`
    TopicList {
        /// Show types.
        with_types: bool,
    },
    /// `topic info <topic>`
    TopicInfo {
        /// Topic name.
        topic: String,
    },
    /// `topic echo ...`
    TopicEcho {
        /// Topic name.
        topic: String,
        /// Type, if given.
        ros_type: Option<String>,
        /// When to stop.
        limits: Limits,
    },
    /// `topic hz ...`
    TopicHz {
        /// Topic name.
        topic: String,
        /// Type, if given.
        ros_type: Option<String>,
        /// When to stop.
        limits: Limits,
    },
    /// `ps [--json]`
    Ps {
        /// Machine-readable output.
        json: bool,
    },
    /// `top [--once] [--period S] [--json]`
    Top {
        /// Print one table and stop.
        once: bool,
        /// Time between two looks at the system.
        period: Duration,
        /// Machine-readable output.
        json: bool,
    },
    /// `graph [--once | --table | --dot] [--all]`
    Graph {
        /// How it is shown.
        mode: GraphMode,
        /// With the topics every component has (`/rosout`, `/parameter_events`...).
        all: bool,
    },
    /// `check [--file F] [--live] [--timeout S] [<description>...]`
    Check(check::Request),
    /// `remap [<component> [<port>:=<topic>...] [--when-ready S] [--timeout S] | --reset] [--machine M]`
    Remap {
        /// The component; every one when not given.
        node: Option<String>,
        /// The machine it runs on, when not this one or there are several.
        machine: Option<String>,
        /// Each port (by the name it was declared with) and where to point it.
        rules: Vec<(String, String)>,
        /// Inputs switch only once their new topic has data, within this.
        when_ready: Option<Duration>,
        /// How long to wait for the component to do it.
        timeout: Duration,
        /// Back to where every port was declared.
        reset: bool,
    },
    /// `seal [<file> [--machine M] | --off]`
    Seal(seal::Request),
    /// `why <topic>`
    Why {
        /// Topic name.
        topic: String,
    },
    /// `service list [-t]`
    ServiceList {
        /// Show types.
        with_types: bool,
    },
    /// `action list [-t]`
    ActionList {
        /// Show types.
        with_types: bool,
    },
    /// `generate cpp --out <dir> (<type>... | --all)`
    GenerateCpp {
        /// Directory the headers are written to.
        out: String,
        /// Types asked for; empty with `all`.
        types: Vec<String>,
        /// Every installed interface that can be generated.
        all: bool,
    },
    /// `generate cpp --out <dir> --package <package>`
    GeneratePackage {
        /// Directory the headers are written to.
        out: String,
        /// The interface package.
        package: String,
        /// Do not report the interfaces that cannot be generated.
        quiet: bool,
    },
    /// `generate ada --out <dir> (<type>... | --all)`
    GenerateAda {
        /// Directory the sources are written to.
        out: String,
        /// Types asked for; empty with `all`.
        types: Vec<String>,
        /// Every installed interface that can be generated.
        all: bool,
    },
    /// `generate ts --out <dir> --answers`
    GenerateTsAnswers {
        /// Directory `answers.ts` is written to.
        out: String,
    },
    /// `generate ts --out <dir> (<type>... | --all)`
    GenerateTs {
        /// Directory `crom-types.d.ts` is written to.
        out: String,
        /// Types asked for (messages, or whole services and actions); empty with `all`.
        types: Vec<String>,
        /// Every installed interface that can be generated.
        all: bool,
    },
    /// `trace stats|gantt|hist|record ...`
    Trace {
        /// What to do with the trace.
        action: TraceAction,
        /// Only the last seconds of the trace (for `record`, how long to follow).
        seconds: Option<f64>,
        /// A trace recorded before, instead of the running system.
        file: Option<String>,
        /// Another machine of the domain, whose daemon reads its trace (D-95).
        machine: Option<String>,
    },
    /// `param list|get|set|describe ... [--timeout S]`
    Param {
        /// What to do.
        action: ParamAction,
        /// How long to wait for the node.
        timeout: Duration,
    },
    /// `lifecycle list`
    LifecycleList,
    /// `lifecycle get <component>`
    LifecycleGet {
        /// The component.
        node: String,
    },
    /// `lifecycle set <component> <transition> [--timeout S]`
    LifecycleSet {
        /// The component.
        node: String,
        /// The transition asked for.
        transition: crom::Transition,
        /// How long to wait for the answer.
        timeout: Duration,
    },
    /// `bag record ...`
    BagRecord {
        /// The file, if one was given.
        out: Option<String>,
        /// The topics; empty with `all`.
        topics: Vec<String>,
        /// Every topic that is not hidden.
        all: bool,
        /// Stop after this long.
        duration: Option<Duration>,
    },
    /// `bag play ...`
    BagPlay(bag::PlayOptions),
    /// `bag info <file>`
    BagInfo {
        /// The recording.
        file: String,
    },
    /// `schedule [set [file] [--machine M] | clear]`: the order and activation (D-49 (2)).
    Schedule(check::schedule::Request),
    /// `shell [machine]`: a shell that sees a robot (D-97).
    Shell(Option<String>),
    /// `env [machine]`: the variables of `shell`, as lines of the shell.
    Env(Option<String>),
    /// `run [machine] -- <command>`: one command that sees a robot.
    Run(Option<String>, Vec<String>),
    /// `clock`
    Clock,
    /// `clock pin system|sim` (`Some`) or `clock unpin` (`None`)
    ClockPin(Option<String>),
    /// `crom mode ...` (D-105).
    Mode(mode::Request),
    /// `crom restart ...` (D-112).
    Restart(restart::Request),
    /// `crom sbom ...` (D-114).
    Sbom(sbom::Request),
    /// `crom fault ...` (D-106).
    Fault(fault::Request),
    /// `crom blackbox ...` (D-109).
    Blackbox(blackbox::Request),
    /// `help`, `--help` or no arguments.
    Help,
}

/// How `crom graph` shows the system.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GraphMode {
    /// The live map in the terminal (a table when the output is not a terminal).
    Live,
    /// One picture of the map.
    Once,
    /// The connections, one per line.
    Table,
    /// Graphviz.
    Dot,
}

/// What `crom trace` does.
#[derive(Debug, Clone, PartialEq)]
pub enum TraceAction {
    /// A table of figures per span.
    Stats {
        /// For programs: JSON instead of a table.
        json: bool,
    },
    /// A picture along time, this many columns wide.
    Gantt {
        /// Columns of the picture.
        width: usize,
    },
    /// The spread of the times of one span.
    Hist {
        /// The span.
        name: String,
        /// Times between two starts instead of execution times.
        elapsed: bool,
    },
    /// Save the trace to a file.
    Record {
        /// The file.
        out: String,
        /// `true` for Perfetto JSON, `false` for the format of YAETS.
        perfetto: bool,
    },
}

/// Parses the arguments after the program name, by the grammar of `crom` ([`grammar`]).
pub fn parse(args: &[String]) -> Result<Command, String> {
    let words: Vec<&str> = args.iter().map(String::as_str).collect();
    if matches!(words.as_slice(), [] | ["help"] | ["--help"] | ["-h"]) {
        return Ok(Command::Help);
    }
    command_of(&grammar::read(&words)?)
}

// What a command read by the grammar is: only what is particular to each is checked here.
fn command_of(p: &grammar::Parsed<'_>) -> Result<Command, String> {
    let arg = |i: usize| p.arg(i).map(str::to_string);
    let first = || arg(0).unwrap_or_default();
    let words = |from: usize| p.args[from.min(p.args.len())..].iter().map(|w| w.to_string()).collect::<Vec<_>>();
    let timeout = |default: u64| p.time("--timeout").unwrap_or(Duration::from_secs(default));
    Ok(match p.path.as_slice() {
        ["ps"] => Command::Ps { json: p.has("--json") },
        ["top"] => Command::Top {
            once: p.has("--once"),
            period: p.time("--period").unwrap_or(Duration::from_secs(1)),
            json: p.has("--json"),
        },
        ["graph"] => {
            let chosen: Vec<GraphMode> =
                [("--once", GraphMode::Once), ("--table", GraphMode::Table), ("--dot", GraphMode::Dot)]
                    .into_iter()
                    .filter(|(f, _)| p.has(f))
                    .map(|(_, m)| m)
                    .collect();
            if chosen.len() > 1 {
                return Err("graph: --once, --table and --dot go one at a time".to_string());
            }
            Command::Graph { mode: chosen.first().copied().unwrap_or(GraphMode::Live), all: p.has("--all") }
        }
        ["why"] => Command::Why { topic: first() },
        ["seal"] => Command::Seal(seal::from(p)?),
        ["check"] => Command::Check(check::from(p)?),
        ["node", "list"] => Command::NodeList,
        ["topic", "list"] => Command::TopicList { with_types: p.has("-t") },
        ["topic", "info"] => Command::TopicInfo { topic: first() },
        ["topic", verb @ ("echo" | "hz")] => {
            let count = if p.has("--once") { Some(1) } else { p.count("--count").or(p.count("--window")) };
            if p.has("--once") && p.has("--count") {
                return Err("topic echo: --once or --count, not both".to_string());
            }
            let limits = Limits { count, timeout: p.time("--timeout") };
            let (topic, ros_type) = (first(), arg(1));
            if *verb == "echo" {
                Command::TopicEcho { topic, ros_type, limits }
            } else {
                Command::TopicHz { topic, ros_type, limits }
            }
        }
        ["service", "list"] => Command::ServiceList { with_types: p.has("-t") },
        ["action", "list"] => Command::ActionList { with_types: p.has("-t") },
        ["param", verb] => {
            let action = match *verb {
                "list" => ParamAction::List { node: arg(0) },
                "get" => ParamAction::Get { node: first(), name: arg(1).unwrap_or_default() },
                "set" => ParamAction::Set {
                    node: first(),
                    name: arg(1).unwrap_or_default(),
                    value: arg(2).unwrap_or_default(),
                },
                _ => ParamAction::Describe { node: first(), names: words(1) },
            };
            Command::Param { action, timeout: timeout(5) }
        }
        ["lifecycle", "list"] => Command::LifecycleList,
        ["lifecycle", "get"] => Command::LifecycleGet { node: first() },
        ["lifecycle", "set"] => {
            let name = arg(1).unwrap_or_default();
            let transition = crom::Transition::from_name(&name).ok_or_else(|| {
                format!("'{name}' is not a transition: configure, activate, deactivate, cleanup or shutdown")
            })?;
            Command::LifecycleSet { node: first(), transition, timeout: timeout(5) }
        }
        ["remap"] => {
            let (node, rules_words) = match p.arg(0) {
                Some(w) if !w.contains(":=") => (Some(w.to_string()), words(1)),
                _ => (None, words(0)),
            };
            let mut rules = Vec::new();
            for w in &rules_words {
                match w.split_once(":=") {
                    _ if node.is_none() => return Err("remap: say the component first, then port:=topic".into()),
                    Some((from, to)) if !from.is_empty() && !to.is_empty() => {
                        rules.push((from.to_string(), to.to_string()))
                    }
                    _ => return Err(format!("remap: '{w}' is not port:=topic")),
                }
            }
            let (reset, when_ready) = (p.has("--reset"), p.time("--when-ready"));
            if reset && !rules.is_empty() {
                return Err("remap: --reset puts every port back; rules go without it".into());
            }
            if (reset || when_ready.is_some()) && node.is_none() {
                return Err("remap: say which component".into());
            }
            Command::Remap {
                node,
                machine: p.text("--machine").map(str::to_string),
                rules,
                when_ready,
                timeout: timeout(5),
                reset,
            }
        }
        ["trace", verb] => {
            let (file, machine) = (p.text("--file").map(str::to_string), p.text("--machine").map(str::to_string));
            if machine.is_some() && file.is_some() {
                return Err("trace: --machine or --file, not both".to_string());
            }
            let action = match *verb {
                "stats" => TraceAction::Stats { json: p.has("--json") },
                "gantt" => TraceAction::Gantt { width: p.count("--width").map_or(100, |w| w as usize) },
                "hist" => TraceAction::Hist { name: first(), elapsed: p.has("--elapsed") },
                _ => TraceAction::Record {
                    out: p.text("--out").ok_or("trace record needs --out <file>")?.to_string(),
                    perfetto: p.text("--format") == Some("perfetto"),
                },
            };
            Command::Trace { action, seconds: p.time("--seconds").map(|d| d.as_secs_f64()), file, machine }
        }
        ["generate", language] => {
            let out = p.text("--out").ok_or("generate needs --out <dir>")?.to_string();
            let (types, all) = (words(0), p.has("--all"));
            match p.text("--package") {
                Some(package) if *language == "cpp" && types.is_empty() && !all => {
                    Command::GeneratePackage { out, package: package.to_string(), quiet: p.has("--quiet") }
                }
                Some(_) => return Err("generate: --package goes alone, without types or --all".to_string()),
                None if p.has("--answers") => match (*language, all || !types.is_empty()) {
                    ("ts", false) => Command::GenerateTsAnswers { out },
                    ("ts", true) => return Err("generate ts: --answers goes alone, without types or --all".to_string()),
                    _ => return Err("generate: --answers goes with ts".to_string()),
                },
                None if all != types.is_empty() => return Err("generate needs either type names or --all".to_string()),
                None if p.has("--quiet") => return Err("generate: --quiet goes with --package".to_string()),
                None if *language == "cpp" => Command::GenerateCpp { out, types, all },
                None if *language == "ada" => Command::GenerateAda { out, types, all },
                None if *language == "ts" => Command::GenerateTs { out, types, all },
                None => return Err(format!("generate: unknown language '{language}' (cpp, ada or ts)")),
            }
        }
        ["bag", "info"] => Command::BagInfo { file: first() },
        ["bag", "record"] => {
            let (topics, all) = (words(0), p.has("-a"));
            if all != topics.is_empty() {
                return Err("bag record needs either topic names or -a".to_string());
            }
            Command::BagRecord { out: p.text("-o").map(str::to_string), topics, all, duration: p.time("--duration") }
        }
        ["bag", "play"] => Command::BagPlay(bag::PlayOptions {
            file: first(),
            rate: p.real("--rate").unwrap_or(1.0),
            looping: p.has("--loop"),
            delay: p.time("--delay").unwrap_or(Duration::from_millis(500)),
            topics: p.texts("--topics").into_iter().map(str::to_string).collect(),
            clock: p.has("--clock") || p.has("--lockstep"),
            lockstep: p.has("--lockstep"),
        }),
        ["daemon", ..] => Command::Daemon(daemon::from(p)?),
        ["security", ..] => Command::Security(security::from(p)?),
        ["deploy", ..] | ["doctor"] => Command::Deploy(deploy::from(p)?),
        ["schedule", ..] => Command::Schedule(check::schedule::from(p)?),
        ["mode", ..] => Command::Mode(mode::from(p)?),
        ["restart", ..] => Command::Restart(restart::from(p)?),
        ["sbom"] => Command::Sbom(sbom::from(p)?),
        ["fault", ..] => Command::Fault(fault::from(p)?),
        ["blackbox", ..] => Command::Blackbox(blackbox::from(p)?),
        ["shell"] => Command::Shell(arg(0)),
        ["env"] => Command::Env(arg(0)),
        ["run"] => {
            let (machine, command) = shell::run_of(p)?;
            Command::Run(machine, command)
        }
        ["clock"] => Command::Clock,
        ["clock", "pin"] => match (first().as_str(), p.arg(1)) {
            ("gazebo", Some(world)) if world_name(world) => Command::ClockPin(Some(format!("gazebo {world}"))),
            ("gazebo", Some(world)) => {
                return Err(format!(
                    "'{world}' is not the name of a world (letters, digits and '_', not starting with a digit)"
                ))
            }
            (which, None) => Command::ClockPin(Some(which.to_string())),
            (_, Some(_)) => return Err("clock pin: a world only for gazebo".to_string()),
        },
        ["clock", "unpin"] => Command::ClockPin(None),
        _ => Command::Help,
    })
}

/// `crom clock`: what time it is in the domain, and who says so.
pub fn clock_report(domain: &Domain) -> Result<String, String> {
    Ok(views::ClockAnswer::take(domain)?.text())
}

// Whether `world` can name a world of Gazebo in a name of ROS 2.
fn world_name(world: &str) -> bool {
    let mut chars = world.chars();
    chars.next().is_some_and(|c| c.is_ascii_alphabetic() || c == '_')
        && chars.all(|c| c.is_ascii_alphanumeric() || c == '_')
}

/// `crom clock pin system|sim|gazebo [<world>]` and `crom clock unpin`: what the daemon of
/// `domain` keeps the clock with, for as long as it lives.
pub fn clock_pin(domain: &Domain, pin: Option<&str>) -> Result<String, String> {
    if !crom_shm::FileLock::is_held(&domain.daemon_lock()).unwrap_or(false) {
        return Err(format!(
            "no cromd serves domain {}: a pin lasts as long as the daemon, start a component first",
            domain.id()
        ));
    }
    let path = domain.daemon_clock_pin();
    // The daemon sleeps until something changes (D-96): told now, not at its next look.
    let tell = || crom::daemon::tell(domain);
    let said = match pin {
        Some(which) => {
            crom_shm::files::write_atomic(&path, format!("{which}\n").as_bytes(), crom_shm::files::Durable::No)
                .map_err(|e| format!("cannot pin the clock: {e}"))?;
            let what = match which.strip_prefix("gazebo").map(str::trim) {
                Some("") => "gazebo world 'default', driven in lockstep".to_string(),
                Some(world) => format!("gazebo world '{world}', driven in lockstep"),
                None => which.to_string(),
            };
            Ok(format!("the clock of domain {} is pinned to {what} while its cromd lives\n", domain.id()))
        }
        None => {
            match std::fs::remove_file(&path) {
                Ok(()) => {}
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
                Err(e) => return Err(format!("cannot unpin the clock: {e}")),
            }
            Ok(format!("the clock of domain {} follows /clock while a node publishes it\n", domain.id()))
        }
    };
    tell();
    said
}

/// `crom generate cpp`: writes the C++ headers of `types` (or, with `all`, of every installed
/// interface that can be generated) into `out`. Returns the names of the types generated,
/// one per line; with `all`, the ones that cannot be generated are reported to `skipped`.
pub fn generate_cpp<S: Source>(
    source: S,
    installed: &[String],
    out: &std::path::Path,
    types: &[String],
    all: bool,
    mut skipped: impl FnMut(&str),
) -> Result<String, String> {
    let mut registry = Registry::new(source);
    let wanted: Vec<String> = if all { installed.to_vec() } else { types.to_vec() };
    let mut done = String::new();
    for name in &wanted {
        match crom_idl::cpp::generate_to_dir(&mut registry, &[name.as_str()], out) {
            Ok(_) => {
                let _ = writeln!(done, "{name}");
            }
            // Asked for by name, a type that cannot be generated is an error; among all, it is skipped.
            Err(e) if all => skipped(&format!("{name}: {e}")),
            Err(e) => return Err(e.to_string()),
        }
    }
    Ok(done)
}

/// `crom generate cpp --package`: writes into `out` the C++ headers of every interface of
/// one package (`installed` names them whole: `pkg/srv/SetBool`, not its parts), and only
/// of that package: the types of a package are generated once, by
/// whoever builds its bindings, and installed. Returns the other packages its types
/// contain, whose bindings these headers include; the interfaces that cannot be
/// generated are reported to `skipped`.
pub fn generate_cpp_package<S: Source>(
    source: S,
    installed: &[String],
    out: &std::path::Path,
    package: &str,
    mut skipped: impl FnMut(&str),
) -> Result<Vec<String>, String> {
    let mut registry = Registry::new(source);
    let prefix = format!("{package}/");
    let wanted: Vec<&String> = installed.iter().filter(|name| name.starts_with(&prefix)).collect();
    if wanted.is_empty() {
        return Err(format!("no interfaces of '{package}' are installed: is the package found?"));
    }
    let mut depends = BTreeSet::new();
    let mut written = 0;
    for name in wanted {
        let headers = match crom_idl::cpp::generate(&mut registry, &[name.as_str()]) {
            Ok(headers) => headers,
            Err(e) => {
                skipped(&format!("{name}: {e}"));
                continue;
            }
        };
        for (relative, text) in headers {
            // `crom/<package>/...`, or `crom/ros/<package>/...` for the conversions (D-93).
            let rest =
                relative.strip_prefix("crom/ros/").or_else(|| relative.strip_prefix("crom/")).unwrap_or(&relative);
            if !rest.starts_with(&prefix) {
                // A type of another package: its own bindings have it.
                depends.extend(rest.split('/').next().map(str::to_string));
                continue;
            }
            let path = out.join(&relative);
            let made = path.parent().map_or(Ok(()), std::fs::create_dir_all);
            made.map_err(|e| format!("cannot write {}: {e}", path.display()))?;
            // Left alone if it is the same: nothing is compiled again for it.
            if std::fs::read_to_string(&path).ok().as_deref() != Some(text.as_str()) {
                std::fs::write(&path, text).map_err(|e| format!("cannot write {}: {e}", path.display()))?;
            }
            written += 1;
        }
    }
    if written == 0 {
        return Err(format!("none of the interfaces of '{package}' can be generated"));
    }
    Ok(depends.into_iter().collect())
}

/// `crom generate ada`: writes the Ada packages of `types` (or, with `all`, of every installed
/// interface that can be generated) into `out`. Returns one line per type generated, with its
/// name and its Ada package; with `all`, what cannot be generated is reported to `skipped`.
pub fn generate_ada<S: Source>(
    source: S,
    installed: &[String],
    out: &std::path::Path,
    types: &[String],
    all: bool,
    mut skipped: impl FnMut(&str),
) -> Result<String, String> {
    let mut registry = Registry::new(source);
    let wanted: Vec<String> = if all { installed.to_vec() } else { types.to_vec() };
    let mut done = String::new();
    for name in &wanted {
        let generated = crom_idl::ada::generate_to_dir(&mut registry, &[name.as_str()], out)
            .map_err(|e| e.to_string())
            .and_then(|_| crom_idl::ada::unit_name(name).map_err(|e| e.to_string()));
        match generated {
            Ok(unit) => {
                let _ = writeln!(done, "{name} {unit}");
            }
            Err(e) if all => skipped(&format!("{name}: {e}")),
            Err(e) => return Err(e),
        }
    }
    Ok(done)
}

/// `crom generate ts`: writes `crom-types.d.ts` with the TypeScript types of `types` (or,
/// with `all`, of every installed interface that can be generated) into `out`. Returns its
/// path; with `all`, what cannot be generated is reported to `skipped`.
pub fn generate_ts<S: Source>(
    source: S,
    installed: &[String],
    out: &std::path::Path,
    types: &[String],
    all: bool,
    mut skipped: impl FnMut(&str),
) -> Result<String, String> {
    let mut registry = Registry::new(source);
    let text = if all {
        let names: Vec<&str> = installed.iter().map(String::as_str).collect();
        crom_idl::ts::generate_all(&mut registry, &names, |_, e| skipped(&e.to_string()))
    } else {
        let names: Vec<&str> = types.iter().map(String::as_str).collect();
        crom_idl::ts::generate(&mut registry, &names)
    }
    .map_err(|e| e.to_string())?;
    let path = crom_idl::ts::write_to_dir(out, crom_idl::ts::FILE, &text)
        .map_err(|e| format!("cannot write into {}: {e}", out.display()))?;
    Ok(format!("{}\n", path.display()))
}

/// Every installed interface by its own name: messages, services and actions, whole.
pub fn installed_interfaces(dirs: &crom_idl::ShareDirs) -> Vec<String> {
    dirs.list().iter().map(ToString::to_string).collect()
}

/// Every message-like type installed: messages, and the parts of services and actions.
pub fn installed_types(dirs: &crom_idl::ShareDirs) -> Vec<String> {
    let mut out = Vec::new();
    for t in dirs.list() {
        match t.kind {
            crom_idl::InterfaceKind::Msg => out.push(t.to_string()),
            crom_idl::InterfaceKind::Srv => {
                out.push(format!("{t}_Request"));
                out.push(format!("{t}_Response"));
            }
            crom_idl::InterfaceKind::Action => {
                for part in ["Goal", "Result", "Feedback"] {
                    out.push(format!("{t}_{part}"));
                }
            }
        }
    }
    out
}

/// `crom lifecycle set`: asks component `node` of `domain` for `transition`, waits for
/// its answer and says what happened.
pub fn lifecycle_set(
    domain: &Domain,
    node: &str,
    transition: crom::Transition,
    timeout: Duration,
) -> Result<String, String> {
    let node = crom_core::names::resolve("/", "crom", node).map_err(|e| e.to_string())?;
    let (before, after) = crom::manage::transition(domain, &node, transition, timeout).map_err(|e| e.to_string())?;
    let name = |s: Option<crom::State>| s.map_or("unknown", crom::State::name);
    Ok(format!("{node}: {} -> {}\n", name(before), name(after)))
}

fn port_line(out: &mut String, kind: crom::remote::PortKind, declared: &str, now: &str, ros_type: &str) {
    let way = format!("{:<3}", kind.name());
    let place = if declared == now { declared.to_string() } else { format!("{declared} \u{2192} {now}") };
    let _ = writeln!(out, "  {way} {place:<40} {ros_type}");
}

/// `machine:/node`, or the node and the machine apart (`--machine`): the one name.
pub fn on_machine(node: &str, machine: Option<&str>) -> Result<String, String> {
    match machine {
        Some(_) if node.contains(':') => Err("remap: the machine twice: --machine, or machine:/component".into()),
        Some(m) => Ok(format!("{m}:{node}")),
        None => Ok(node.to_string()),
    }
}

/// `crom remap [<component>] [--machine M]`: the ports of every component, or of one.
pub fn remap_list(domain: &Domain, node: Option<&str>, machine: Option<&str>) -> Result<String, String> {
    let (machine, node) = match node.and_then(|n| n.split_once(':')) {
        Some((m, n)) if machine.is_none() => (Some(m), Some(n)),
        _ => (machine, node),
    };
    let node = node.map(|n| crom_core::names::resolve("/", "crom", n)).transpose().map_err(|e| e.to_string())?;
    let all = crom::remote::ports(domain);
    let shown: Vec<_> = all
        .iter()
        .filter(|c| node.as_ref().map_or(true, |n| &c.node == n) && machine.map_or(true, |m| c.machine == m))
        .collect();
    if shown.is_empty() {
        return match (&node, machine) {
            (Some(n), _) => {
                Err(format!("no component called {n} runs{}", machine.map_or(String::new(), |m| format!(" on {m}"))))
            }
            (None, Some(m)) => Err(format!("no component runs on {m}")),
            (None, None) => Ok("no component runs here\n".to_string()),
        };
    }
    let mut out = String::new();
    for c in shown {
        let _ = writeln!(out, "{} on {} (pid {})", c.node, c.machine, c.pid);
        if c.ports.is_empty() {
            out.push_str("  (no ports)\n");
        }
        for p in &c.ports {
            port_line(&mut out, p.kind, &p.declared, &p.current, &p.ros_type);
        }
    }
    Ok(out)
}

/// `crom remap <component> <port>:=<topic>...` and `--reset`: what changed.
pub fn remap_run(
    domain: &Domain,
    node: &str,
    rules: &[(String, String)],
    when_ready: Option<Duration>,
    timeout: Duration,
    reset: bool,
) -> Result<String, String> {
    let rules: Vec<(&str, &str)> = rules.iter().map(|(a, b)| (a.as_str(), b.as_str())).collect();
    let done = if reset {
        crom::remote::reset(domain, node, timeout)
    } else {
        crom::remote::remap(domain, node, &rules, when_ready, timeout)
    }
    .map_err(|e| e.to_string())?;
    // As it was named: with its machine, if it was.
    let node = match node.split_once(':') {
        Some((m, n)) => format!("{m}:{}", crom_core::names::resolve("/", "crom", n).map_err(|e| e.to_string())?),
        None => crom_core::names::resolve("/", "crom", node).map_err(|e| e.to_string())?,
    };
    let mut out = String::new();
    if done.is_empty() {
        let _ = writeln!(out, "{node}: nothing to change");
    }
    for d in &done {
        let way = format!("{:<3}", d.kind.name());
        let _ = writeln!(out, "{node}: {way} {} \u{2192} {} (was {})", d.port, d.now, d.before);
    }
    Ok(out)
}
