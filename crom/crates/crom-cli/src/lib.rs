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
pub mod shell;
pub mod trace;
pub mod views;
pub use monitor::View;
pub use param::ParamAction;

/// Usage text.
pub const USAGE: &str = "\
usage: crom <command>

  ps [--json]                       components and nodes: where they run, state, inputs and outputs
  top [--once] [--period S] [--json]
                                    topics: writers, readers, rate, age, size, memory, reader lag
  graph [--once | --table | --dot] [--all]
                                    the system as a live map: boxes coloured by health,
                                    ─ topics, ═ services, ≡ actions, and what flows on them
  why <topic>                       what is going on with a topic
  remap [<component>] [--machine M]
                                    what each port reads or writes, on every machine of
                                    the domain: declared → now
  remap <component> <port>:=<topic>... [--when-ready S] [--timeout S] [--machine M]
                                    point ports elsewhere while it runs, all together or
                                    none; --when-ready: inputs switch once it has data;
                                    --machine: of another machine (or `machine:/component`)
  remap <component> --reset [--machine M]
                                    every port back where it was declared
  check [--file F] [--timeout S] [<description>...]
                                    whether the components of crom.system.yaml fit together,
                                    from what each process declares (CROM_DESCRIBE): writers,
                                    types, freshness, loops, chains; before anything runs
  check --live                      the same, of the running domain
  check --seal F ...                and seal what fits together into F: only that may run
  seal [<file> [--machine M]]       seal the domain (or say how it is): what is not in the
                                    seal is refused, with why; crom ps says if it is complete
  seal --off                        lift the seal
  node list                         nodes of the domain
  topic list [-t]                   topics; -t adds their types
  service list [-t]                 services: of this machine, of ROS 2 nodes and of other machines
  action list [-t]                  actions: of this machine, of ROS 2 nodes and of other machines
  lifecycle list                    the state of every component that runs cycles
  lifecycle get <component>         the state of one
  lifecycle set <component> configure|activate|deactivate|cleanup|shutdown [--timeout S]
                                    ask a component for a transition and wait for its answer
  param list [<node>]               the parameters of every node that has some, or of one
  param get <node> <name>           the value of a parameter
  param set <node> <name> <value>   change it: refused if it breaks what the node declared
  param describe <node> <name>...   type, limits and what it is for
                                    (all of them take --timeout S: how long to wait, 5 by default)
  trace stats [--seconds S] [--file F] [--json]
                                    what the components executed: how often, how long, how regular
  trace gantt [--seconds S] [--file F] [--width N]
                                    the same along time, one line per component and span
  trace hist <span> [--elapsed] [--seconds S] [--file F]
                                    how the execution times of a span are spread
  trace record --out F [--seconds S] [--format yaets|perfetto]
                                    follow the system for S seconds (5 by default) and save its trace
  generate cpp|ada --out <dir> (<type>... | --all)
                                    C++ headers, or Ada packages, for message types and the
                                    types they contain
  generate cpp --out <dir> --package <package> [--quiet]
                                    the C++ headers of every interface of one package, and
                                    only of it; prints the packages its types contain
  bag record [-o <file>] (-a | <topic>...) [--duration S]
                                    write what the topics carry to an MCAP file, until Ctrl-C
  bag play <file> [--rate R] [--loop] [--delay S] [--clock | --lockstep] [--topics <topic>...]
                                    publish a recording with the pace it was recorded at;
                                    --clock makes its time the time of the whole domain;
                                    --lockstep also waits for every component at each
                                    instant: the same results every time, bit by bit
  deploy init --ssh user@robot [--robot kobuki|icreate3|turtlebot4|custom] [--distro D]
                                    a first crom.system.yaml (and pixi.toml) for a robot;
                                    --list says the robots there are profiles for
  deploy check [--file F] [--no-check]
                                    read and check crom.system.yaml: what runs where, and
                                    (crom check) whether its components fit together
  doctor [--target M]               whether the machine can take the system, and what to change
  deploy [--target M] [--dry-run] [--no-check]
                                    install the system on its machine and start it, after
                                    crom check; --dry-run writes what would be installed, and
                                    sends nothing
  deploy status | rollback          what runs there, releases kept; back to the previous good one
  deploy stop | start               the system now (start waits for it to come up)
  deploy enable | disable           whether it starts when the machine does
  deploy remove [--yes]             stop it and take away all deploy put on the machine
  deploy logs [<process>] [-f] [-n N]
                                    what the processes said, from the journal of the machine
  schedule                          the order and activation of the activities of this machine
  schedule set [<file>] [--machine M] [--timeout S]
                                    check the system (crom check) and make the schedule: of
                                    its file (schedule:) into the domain, for each process to
                                    take when it starts
  schedule clear                    no schedule: each activity runs as its code says
  mode                              the modes of the system and the one it is in
  mode load [<file>] [--timeout S]  check the system (crom check) and give its modes
                                    (modes:) to the domain: cromd goes to the initial one
  mode set <mode> [--timeout S]     change to a mode, and wait to say how it went (a
                                    failure goes to the safe mode, and says why)
  mode log [--all] [-f]             the changes of mode: when, from and to, why, how they
                                    ended (the last 20; -f follows)
  mode clear                        no modes: the components are left as they are
  restart                           the components cromd puts back to work when they fall,
                                    how often it did, and which are lost
  restart load [<file>] [--timeout S]  check the system (crom check) and give its restarts
                                    (restart:) to the domain
  restart clear                     nothing restarted: what falls stays down
  sbom [<system file>] [--machine M] [-o FILE]
                                    what CROM (and the environment of a machine of a system)
                                    is made of, as an SPDX 2.3 document
  fault <topic> drop <n>%|every <n> | stop <time> | corrupt | stamp <+-time> | delay <time>
  fault <component> slow <time> | stall | refuse <transition> | kill
                                    a fault on purpose, for the components that accept
                                    them (CROM_FAULTS=1, or a seal with faults: allowed);
                                    [--for <time>] how long, [--seed N] which messages
  fault list | clear [<target>]     the faults made, and how long each has left; none any more
  fault clock reset                 the time of the domain starts again
  blackbox [--since 30s] [-f]       what the black box kept: lifecycle, reactions, late
                                    cycles, faults, modes, processes, warnings of loggers
  blackbox on [--size 16M] [--dir D] | off
                                    turn it on (the processes that start from now on) or off
  blackbox incidents | show <name>  the incidents kept (a copy around each grave event)
  blackbox mark <why>               leave a mark: an incident is kept around it
  shell [<machine>]                 a shell that sees a robot deployed to from here (its
                                    domain, its router, its security): rviz2, ros2 ... just
                                    work there; without a machine, the router of this computer
                                    if one listens, else the last robot deployed to
  run [<machine>] -- <command>      one command that sees it (crom run icreate3 -- rviz2)
  env [<machine>]                   the same variables, for eval \"$(crom env icreate3)\"
  daemon [stop | restart]           which cromd serves the domain; stop it in order, or stop
                                    it and start another (it takes a change of security)
  completion bash|zsh|fish          the completion script of a shell (the setup of the
                                    workspace loads it for bash and zsh)
  security [enable | disable]       whether the network is secured (mutual TLS), and what is
                                    missing for every node to be seen; enable makes the
                                    certificates and configurations, disable turns it off
  clock                             what time it is in the domain, and who says so
  clock pin system|sim              keep the clock of the domain the system's, or /clock's,
                                    while its cromd lives (by default it follows /clock
                                    while a node publishes it)
  clock pin gazebo [<world>]        drive the world of Gazebo (default: 'default') in lockstep
                                    with the cycles: it runs to the next instant a cycle is
                                    due and waits for them (its control service bridged)
  clock unpin                       back to following /clock while a node publishes it
  bag info <file>                   what a recording holds
  topic info <topic>                type, publishers and subscribers of a topic
  topic echo <topic> [<type>] [--once | --count N] [--timeout S]
                                    print the messages of a topic
  topic hz <topic> [<type>] [--window N] [--timeout S]
                                    measure the publishing rate of a topic

Monitoring reads the shared memory of this machine: it subscribes to nothing.
What runs elsewhere (ROS 2 nodes, other machines) is listed while cromd is running.
The domain is taken from ROS_DOMAIN_ID and CROM_SHM_DIR.
<type> is only needed when no component of the domain declares the topic.
";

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
    let mut topics: BTreeMap<String, BTreeSet<String>> = monitor::outside_topics(&View::take(domain)?);
    for r in topic_records(domain)? {
        topics.entry(r.topic).or_default().insert(r.ros_type);
    }
    // What an action is made of is not shown as topics: `action list` shows the action.
    topics.retain(|topic, _| !monitor::hidden(topic));
    let mut out = String::new();
    for (topic, types) in topics {
        if with_types {
            let _ = writeln!(out, "{topic} [{}]", types.into_iter().collect::<Vec<_>>().join(", "));
        } else {
            let _ = writeln!(out, "{topic}");
        }
    }
    Ok(out)
}

/// `crom topic info <topic>`
pub fn topic_info(domain: &Domain, topic: &str) -> Result<String, String> {
    let all: Vec<EndpointRecord> = topic_records(domain)?.into_iter().filter(|r| r.topic == topic).collect();
    if all.is_empty() {
        return Err(format!("no component of this domain declares '{topic}'"));
    }
    let mut out = String::new();
    let types: BTreeSet<&str> = all.iter().map(|r| r.ros_type.as_str()).collect();
    let _ = writeln!(out, "Type: {}", types.into_iter().collect::<Vec<_>>().join(", "));
    let _ = writeln!(out, "Type hash: {}", all[0].type_hash);
    let refused = refused_by(domain, topic);
    for (title, direction) in [("Publishers", Direction::Publisher), ("Subscribers", Direction::Subscription)] {
        let side: Vec<&EndpointRecord> = all.iter().filter(|r| r.direction == direction).collect();
        let _ = writeln!(out, "{title}: {}", side.len());
        for r in side {
            let node = node_fqn(&r.namespace, &r.node).unwrap_or_else(|_| r.node.clone());
            let qos = format!(
                "{}, {}, depth {}",
                if r.reliable { "reliable" } else { "best effort" },
                if r.transient_local { "transient local" } else { "volatile" },
                r.depth
            );
            // A writer says how its memory is: fixed, or growing, and how often it grew.
            let memory = match (r.direction, r.fixed, r.grown) {
                (Direction::Publisher, true, _) => ", fixed".to_string(),
                (Direction::Publisher, false, 0) => ", grows".to_string(),
                (Direction::Publisher, false, 1) => ", grows, made again once".to_string(),
                (Direction::Publisher, false, n) => format!(", grows, made again {n} times"),
                _ => String::new(),
            };
            // Signed (D-110): and what a reader refused, counted in its process.
            let signed = if r.integrity { ", signed" } else { "" };
            let refusals = match refused.get(&r.pid) {
                Some(n) if r.direction == Direction::Subscription => format!(", refused {n} in its process"),
                _ => String::new(),
            };
            let _ =
                writeln!(out, "  {node} (pid {}, capacity {} B{memory}, {qos}{signed}{refusals})", r.pid, r.capacity);
        }
    }
    Ok(out)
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

/// Parses the arguments after the program name.
pub fn parse(args: &[String]) -> Result<Command, String> {
    let words: Vec<&str> = args.iter().map(String::as_str).collect();
    let number = |flag: &str, value: Option<&&str>| -> Result<f64, String> {
        value
            .and_then(|v| v.parse::<f64>().ok())
            .filter(|v| v.is_finite() && *v >= 0.0)
            .ok_or_else(|| format!("{flag} needs a non-negative number"))
    };
    match words.as_slice() {
        [] | ["help"] | ["--help"] | ["-h"] => Ok(Command::Help),
        ["ps"] => Ok(Command::Ps { json: false }),
        ["ps", "--json"] => Ok(Command::Ps { json: true }),
        ["top", rest @ ..] => {
            let (mut once, mut json, mut period) = (false, false, Duration::from_secs(1));
            let mut it = rest.iter();
            while let Some(word) = it.next() {
                match *word {
                    "--once" => once = true,
                    "--json" => json = true,
                    "--period" => {
                        let seconds = number("--period", it.next())?;
                        if seconds < 0.01 {
                            return Err("--period needs at least 0.01 seconds".to_string());
                        }
                        period = Duration::from_secs_f64(seconds);
                    }
                    w => return Err(format!("unexpected argument '{w}'")),
                }
            }
            Ok(Command::Top { once, period, json })
        }
        ["graph", rest @ ..] => {
            let (mut mode, mut all) = (GraphMode::Live, false);
            for word in rest {
                let chosen = match *word {
                    "--all" => {
                        all = true;
                        continue;
                    }
                    "--once" => GraphMode::Once,
                    "--table" => GraphMode::Table,
                    "--dot" => GraphMode::Dot,
                    other => return Err(format!("graph: unexpected argument '{other}'")),
                };
                if mode != GraphMode::Live {
                    return Err("graph: --once, --table and --dot go one at a time".to_string());
                }
                mode = chosen;
            }
            Ok(Command::Graph { mode, all })
        }
        ["seal", rest @ ..] => Ok(Command::Seal(seal::parse(rest)?)),
        ["check", rest @ ..] => Ok(Command::Check(check::parse_args(rest)?)),
        ["why", topic] if !topic.starts_with('-') => Ok(Command::Why { topic: topic.to_string() }),
        ["service", "list"] => Ok(Command::ServiceList { with_types: false }),
        ["service", "list", "-t"] => Ok(Command::ServiceList { with_types: true }),
        ["action", "list"] => Ok(Command::ActionList { with_types: false }),
        ["action", "list", "-t"] => Ok(Command::ActionList { with_types: true }),
        ["param", rest @ ..] => {
            // The time to wait may close any of them.
            let (rest, timeout) = match rest {
                [rest @ .., "--timeout", value] => (rest, number("--timeout", Some(value))?),
                rest => (rest, 5.0),
            };
            let word = |text: &&str| !text.starts_with("--");
            let action = match rest {
                ["list"] => ParamAction::List { node: None },
                ["list", node] if word(node) => ParamAction::List { node: Some(node.to_string()) },
                ["get", node, name] if word(node) && word(name) => {
                    ParamAction::Get { node: node.to_string(), name: name.to_string() }
                }
                ["set", node, name, value] if word(node) && word(name) => {
                    ParamAction::Set { node: node.to_string(), name: name.to_string(), value: value.to_string() }
                }
                ["describe", node, names @ ..] if word(node) && !names.is_empty() && names.iter().all(word) => {
                    ParamAction::Describe {
                        node: node.to_string(),
                        names: names.iter().map(|n| n.to_string()).collect(),
                    }
                }
                _ => {
                    return Err("param: list [<node>], get <node> <name>, set <node> <name> <value> or \
                                 describe <node> <name>..."
                        .to_string())
                }
            };
            Ok(Command::Param { action, timeout: Duration::from_secs_f64(timeout.min(86_400.0)) })
        }
        ["lifecycle", "list"] => Ok(Command::LifecycleList),
        ["lifecycle", "get", node] if !node.starts_with('-') => Ok(Command::LifecycleGet { node: node.to_string() }),
        ["remap", rest @ ..] => {
            let (mut node, mut rules, mut when_ready, mut timeout, mut reset) =
                (None, Vec::new(), None, Duration::from_secs(5), false);
            let mut machine = None;
            let mut it = rest.iter();
            while let Some(word) = it.next() {
                match *word {
                    "--when-ready" => {
                        when_ready = Some(Duration::from_secs_f64(number("--when-ready", it.next())?.min(86_400.0)))
                    }
                    "--timeout" => timeout = Duration::from_secs_f64(number("--timeout", it.next())?.min(86_400.0)),
                    "--reset" => reset = true,
                    "--machine" => {
                        machine = Some(it.next().ok_or("remap: --machine needs the name of a machine")?.to_string())
                    }
                    w if w.starts_with('-') => return Err(format!("remap: unexpected argument '{w}'")),
                    w if node.is_none() && !w.contains(":=") => node = Some(w.to_string()),
                    w => match w.split_once(":=") {
                        Some((from, to)) if !from.is_empty() && !to.is_empty() && node.is_some() => {
                            rules.push((from.to_string(), to.to_string()))
                        }
                        _ if node.is_none() => return Err("remap: say the component first, then port:=topic".into()),
                        _ => return Err(format!("remap: '{w}' is not port:=topic")),
                    },
                }
            }
            if reset && !rules.is_empty() {
                return Err("remap: --reset puts every port back; rules go without it".into());
            }
            if (reset || when_ready.is_some()) && node.is_none() {
                return Err("remap: say which component".into());
            }
            Ok(Command::Remap { node, machine, rules, when_ready, timeout, reset })
        }
        ["lifecycle", "set", node, transition, rest @ ..] if !node.starts_with('-') => {
            let transition = crom::Transition::from_name(transition).ok_or_else(|| {
                format!("'{transition}' is not a transition: configure, activate, deactivate, cleanup or shutdown")
            })?;
            let timeout = match rest {
                [] => 5.0,
                ["--timeout", value] => number("--timeout", Some(value))?,
                _ => return Err("lifecycle set: unexpected arguments".to_string()),
            };
            Ok(Command::LifecycleSet {
                node: node.to_string(),
                transition,
                timeout: Duration::from_secs_f64(timeout.min(86_400.0)),
            })
        }
        ["trace", verb @ ("stats" | "gantt" | "hist" | "record"), rest @ ..] => {
            let (mut seconds, mut file, mut out, mut width, mut elapsed) = (None, None, None, 100usize, false);
            let (mut perfetto, mut name, mut json, mut machine) = (false, None, false, None);
            let mut it = rest.iter();
            while let Some(word) = it.next() {
                match *word {
                    "--seconds" => seconds = Some(number("--seconds", it.next())?),
                    "--machine" => machine = Some(it.next().ok_or("--machine needs a machine")?.to_string()),
                    "--file" if *verb != "record" => {
                        file = Some(it.next().ok_or("--file needs a file")?.to_string());
                    }
                    "--out" if *verb == "record" => out = Some(it.next().ok_or("--out needs a file")?.to_string()),
                    "--format" if *verb == "record" => {
                        perfetto = match it.next() {
                            Some(&"yaets") => false,
                            Some(&"perfetto") => true,
                            _ => return Err("--format is yaets or perfetto".to_string()),
                        };
                    }
                    "--width" if *verb == "gantt" => {
                        let columns = number("--width", it.next())?;
                        if !(10.0..=400.0).contains(&columns) {
                            return Err("--width is between 10 and 400".to_string());
                        }
                        width = columns as usize;
                    }
                    "--elapsed" if *verb == "hist" => elapsed = true,
                    "--json" if *verb == "stats" => json = true,
                    word if *verb == "hist" && name.is_none() && !word.starts_with("--") => {
                        name = Some(word.to_string());
                    }
                    other => return Err(format!("trace {verb}: unexpected argument '{other}'")),
                }
            }
            let action = match *verb {
                "stats" => TraceAction::Stats { json },
                "gantt" => TraceAction::Gantt { width },
                "hist" => TraceAction::Hist { name: name.ok_or("trace hist needs the name of a span")?, elapsed },
                _ => TraceAction::Record { out: out.ok_or("trace record needs --out <file>")?, perfetto },
            };
            if machine.is_some() && file.is_some() {
                return Err("trace: --machine or --file, not both".to_string());
            }
            Ok(Command::Trace { action, seconds, file, machine })
        }
        ["generate", "cpp", "--out", out, "--package", package, rest @ ..]
            if !out.starts_with('-') && !package.starts_with('-') && matches!(rest, [] | ["--quiet"]) =>
        {
            Ok(Command::GeneratePackage { out: out.to_string(), package: package.to_string(), quiet: !rest.is_empty() })
        }
        ["generate", language @ ("cpp" | "ada"), rest @ ..] => {
            let (mut out, mut types, mut all) = (None, Vec::new(), false);
            let mut it = rest.iter();
            while let Some(word) = it.next() {
                match *word {
                    "--out" => {
                        out = Some(
                            it.next().filter(|d| !d.starts_with('-')).ok_or("--out needs a directory")?.to_string(),
                        )
                    }
                    "--all" => all = true,
                    w if w.starts_with('-') => return Err(format!("unexpected argument '{w}'")),
                    w => types.push(w.to_string()),
                }
            }
            let out = out.ok_or("generate needs --out <dir>")?;
            if all != types.is_empty() {
                return Err("generate needs either type names or --all".to_string());
            }
            Ok(if *language == "cpp" {
                Command::GenerateCpp { out, types, all }
            } else {
                Command::GenerateAda { out, types, all }
            })
        }
        ["bag", "info", file] if !file.starts_with('-') => Ok(Command::BagInfo { file: file.to_string() }),
        ["bag", "record", rest @ ..] => {
            let (mut out, mut topics, mut all, mut duration) = (None, Vec::new(), false, None);
            let mut it = rest.iter();
            while let Some(word) = it.next() {
                match *word {
                    "-o" | "--output" => {
                        out = Some(it.next().filter(|f| !f.starts_with('-')).ok_or("-o needs a file")?.to_string());
                    }
                    "-a" | "--all" => all = true,
                    "--duration" => {
                        let seconds = number("--duration", it.next())?;
                        duration = Some(Duration::from_secs_f64(seconds.min(86_400.0 * 365.0)));
                    }
                    w if w.starts_with('-') => return Err(format!("bag record: unexpected argument '{w}'")),
                    w => topics.push(w.to_string()),
                }
            }
            if all != topics.is_empty() {
                return Err("bag record needs either topic names or -a".to_string());
            }
            Ok(Command::BagRecord { out, topics, all, duration })
        }
        ["bag", "play", file, rest @ ..] if !file.starts_with('-') => {
            let mut options = bag::PlayOptions {
                file: file.to_string(),
                rate: 1.0,
                looping: false,
                delay: Duration::from_millis(500),
                topics: Vec::new(),
                clock: false,
                lockstep: false,
            };
            let mut it = rest.iter().peekable();
            while let Some(word) = it.next() {
                match *word {
                    "--rate" => {
                        options.rate = number("--rate", it.next())?;
                        if !(0.001..=1000.0).contains(&options.rate) {
                            return Err("--rate is between 0.001 and 1000".to_string());
                        }
                    }
                    "--loop" => options.looping = true,
                    "--clock" => options.clock = true,
                    "--lockstep" => (options.clock, options.lockstep) = (true, true),
                    "--delay" => options.delay = Duration::from_secs_f64(number("--delay", it.next())?.min(3600.0)),
                    "--topics" => {
                        while let Some(topic) = it.next_if(|w| !w.starts_with('-')) {
                            options.topics.push(topic.to_string());
                        }
                        if options.topics.is_empty() {
                            return Err("--topics needs topic names".to_string());
                        }
                    }
                    w => return Err(format!("bag play: unexpected argument '{w}'")),
                }
            }
            Ok(Command::BagPlay(options))
        }
        ["daemon", rest @ ..] => Ok(Command::Daemon(daemon::parse(rest)?)),
        ["security", rest @ ..] => Ok(Command::Security(security::parse(rest)?)),
        ["deploy", rest @ ..] => Ok(Command::Deploy(deploy::parse(rest)?)),
        ["doctor", rest @ ..] => Ok(Command::Deploy(deploy::parse(&[&["doctor"], rest].concat())?)),
        ["schedule", rest @ ..] => Ok(Command::Schedule(check::schedule::parse(rest)?)),
        ["mode", rest @ ..] => Ok(Command::Mode(mode::parse(rest)?)),
        ["restart", rest @ ..] => Ok(Command::Restart(restart::parse(rest)?)),
        ["sbom", rest @ ..] => Ok(Command::Sbom(sbom::parse(rest)?)),
        ["fault", rest @ ..] => Ok(Command::Fault(fault::parse(rest)?)),
        ["blackbox", rest @ ..] => Ok(Command::Blackbox(blackbox::parse(rest)?)),
        ["shell"] => Ok(Command::Shell(None)),
        ["shell", m] if !m.starts_with('-') => Ok(Command::Shell(Some((*m).to_string()))),
        ["shell", ..] => Err("shell: usage: crom shell [machine]".to_string()),
        ["env"] => Ok(Command::Env(None)),
        ["env", m] if !m.starts_with('-') => Ok(Command::Env(Some((*m).to_string()))),
        ["env", ..] => Err("env: usage: crom env [machine]".to_string()),
        ["run", rest @ ..] => {
            let (machine, args) = shell::parse_run(rest)?;
            Ok(Command::Run(machine, args))
        }
        ["clock"] => Ok(Command::Clock),
        ["clock", "pin", which @ ("system" | "sim" | "gazebo")] => Ok(Command::ClockPin(Some((*which).to_string()))),
        ["clock", "pin", "gazebo", world] if world_name(world) => {
            Ok(Command::ClockPin(Some(format!("gazebo {world}"))))
        }
        ["clock", "pin", "gazebo", world] => {
            Err(format!("'{world}' is not the name of a world (letters, digits and '_', not starting with a digit)"))
        }
        ["clock", "pin", ..] => Err("clock pin takes system, sim or gazebo [<world>]".to_string()),
        ["clock", "unpin"] => Ok(Command::ClockPin(None)),
        ["node", "list"] => Ok(Command::NodeList),
        ["topic", "list"] => Ok(Command::TopicList { with_types: false }),
        ["topic", "list", "-t"] => Ok(Command::TopicList { with_types: true }),
        ["topic", "info", topic] if !topic.starts_with('-') => Ok(Command::TopicInfo { topic: topic.to_string() }),
        ["topic", verb @ ("echo" | "hz"), topic, rest @ ..] if !topic.starts_with('-') => {
            let mut ros_type = None;
            let mut limits = Limits { count: None, timeout: None };
            let mut it = rest.iter();
            while let Some(word) = it.next() {
                match *word {
                    "--once" if *verb == "echo" => limits.count = Some(1),
                    "--count" if *verb == "echo" => limits.count = Some(number("--count", it.next())? as u64),
                    "--window" if *verb == "hz" => limits.count = Some(number("--window", it.next())? as u64),
                    "--timeout" => limits.timeout = Some(Duration::from_secs_f64(number("--timeout", it.next())?)),
                    w if !w.starts_with('-') && ros_type.is_none() => ros_type = Some(w.to_string()),
                    w => return Err(format!("unexpected argument '{w}'")),
                }
            }
            let topic = topic.to_string();
            Ok(if *verb == "echo" {
                Command::TopicEcho { topic, ros_type, limits }
            } else {
                Command::TopicHz { topic, ros_type, limits }
            })
        }
        other => Err(format!("unknown command '{}'", other.join(" "))),
    }
}

/// `crom clock`: what time it is in the domain, and who says so.
pub fn clock_report(domain: &Domain) -> Result<String, String> {
    let clock = crom::Clock::of(domain).map_err(|e| e.to_string())?;
    let (state, now) = (clock.state(), clock.now().nanos());
    let mut out = String::new();
    let _ = writeln!(out, "Source: {}", state.source.name());
    let _ = writeln!(out, "Now:    {}.{:09}", now.div_euclid(1_000_000_000), now.rem_euclid(1_000_000_000));
    if state.source != crom::ClockSource::System {
        let pace = if state.pace == 0.0 {
            "advances when its source says".to_string()
        } else {
            format!("{} times the clock on the wall", state.pace)
        };
        let _ = writeln!(out, "Pace:   {pace}");
        let _ = writeln!(out, "Resets: {}", state.epoch);
    }
    // What the daemon does with it: follow /clock by itself, or what it was pinned to.
    let said = match crom_shm::FileLock::is_held(&domain.daemon_lock()) {
        Ok(true) => std::fs::read_to_string(domain.daemon_clock()).unwrap_or_else(|_| "running".to_string()),
        _ => "none: the clock is the system's until a cromd follows /clock".to_string(),
    };
    let mut lines = said.lines();
    let _ = writeln!(out, "Daemon: {}", lines.next().unwrap_or("running").trim());
    // The time common to the machines of the domain.
    let rest: Vec<&str> = lines.collect();
    if let Some(common) = rest.iter().find_map(|l| l.strip_prefix("common ")) {
        let _ = writeln!(out, "Common: {common}");
    }
    let lines = rest.into_iter();
    // How far the clocks of the publishers outside are, and what is done with their stamps.
    let outside: Vec<&str> = lines.filter_map(|l| l.strip_prefix("outside ")).collect();
    if !outside.is_empty() {
        let _ = writeln!(out, "Clocks outside:");
        for line in outside {
            let _ = writeln!(out, "  {line}");
        }
    }
    Ok(out)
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
    let tell = || {
        if let Ok(bell) = crom_shm::Epoch::open(domain.shm_dir()) {
            bell.ring_daemon();
        }
    };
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
