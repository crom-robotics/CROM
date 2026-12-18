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

//! What the commands that look at the system say (D-107, D-118 I): each gathers what it says
//! once, into an [`Answer`], and says it as text for people or as JSON for programs. Every
//! JSON answer has `"version"` ([`crate::system::json::VERSION`]).

use crate::system::json::Value;
use crate::system::monitor::View;
use crate::Domain;
use crom_core::endpoint::Direction;
use crom_core::endpoint::EndpointRecord;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

/// What a command says, gathered once: as text, and as JSON.
pub trait Answer {
    /// For people.
    fn text(&self) -> String;
    /// For programs.
    fn json(&self) -> Value;
    /// The shape of `json` (crate::system::shape).
    fn shape(&self) -> &'static crate::system::shape::Shape;
    /// The line of `json`, checked against its shape.
    fn said(&self) -> String {
        crate::system::shape::say(self.shape(), &self.json())
    }
}

/// `crom topic list`: every topic and its types.
pub struct TopicList {
    /// Each topic and the types it is declared with.
    pub topics: BTreeMap<String, BTreeSet<String>>,
    /// Whether the text says the types.
    pub with_types: bool,
}

impl TopicList {
    /// The topics of `domain`: of this machine and those seen outside; parts of services and
    /// actions are not shown as topics (`action list` shows the action).
    pub fn take(domain: &Domain, with_types: bool) -> Result<Self, String> {
        let mut topics: BTreeMap<String, BTreeSet<String>> =
            crate::system::monitor::outside_topics(&View::take(domain)?);
        for r in crate::system::topic_records(domain)? {
            topics.entry(r.topic).or_default().insert(r.ros_type);
        }
        topics.retain(|topic, _| !crate::system::monitor::hidden(topic));
        Ok(TopicList { topics, with_types })
    }
}

impl Answer for TopicList {
    fn shape(&self) -> &'static crate::system::shape::Shape {
        &crate::system::shape::TOPIC_LIST
    }

    fn text(&self) -> String {
        let mut out = String::new();
        for (topic, types) in &self.topics {
            if self.with_types {
                let _ = writeln!(out, "{topic} [{}]", types.iter().cloned().collect::<Vec<_>>().join(", "));
            } else {
                let _ = writeln!(out, "{topic}");
            }
        }
        out
    }

    fn json(&self) -> Value {
        let list = self
            .topics
            .iter()
            .map(|(name, types)| Value::obj(vec![("name", Value::Str(name.clone())), ("types", texts(types.clone()))]))
            .collect();
        Value::answer(vec![("topics", Value::List(list))])
    }
}

/// `crom topic info <topic>`: its type, and who writes and reads it here.
pub struct TopicInfo {
    /// The topic.
    pub topic: String,
    /// Who declares it.
    pub records: Vec<EndpointRecord>,
    /// What each reading process refused (D-110), by pid.
    pub refused: BTreeMap<u32, u64>,
}

impl TopicInfo {
    /// Of `topic` in `domain`; an error if no component declares it.
    pub fn take(domain: &Domain, topic: &str) -> Result<Self, String> {
        let records: Vec<_> = crate::system::topic_records(domain)?.into_iter().filter(|r| r.topic == topic).collect();
        if records.is_empty() {
            return Err(format!("no component of this domain declares '{topic}'"));
        }
        Ok(TopicInfo { topic: topic.to_string(), records, refused: crate::system::refused_by(domain, topic) })
    }

    fn types(&self) -> BTreeSet<String> {
        self.records.iter().map(|r| r.ros_type.clone()).collect()
    }
}

fn node_of(r: &EndpointRecord) -> String {
    crate::names::node_fqn(&r.namespace, &r.node).unwrap_or_else(|_| r.node.clone())
}

impl Answer for TopicInfo {
    fn shape(&self) -> &'static crate::system::shape::Shape {
        &crate::system::shape::TOPIC_INFO
    }

    fn text(&self) -> String {
        let mut out = String::new();
        let _ = writeln!(out, "Type: {}", self.types().into_iter().collect::<Vec<_>>().join(", "));
        let _ = writeln!(out, "Type hash: {}", self.records[0].type_hash);
        for (title, direction) in [("Publishers", Direction::Publisher), ("Subscribers", Direction::Subscription)] {
            let side: Vec<&EndpointRecord> = self.records.iter().filter(|r| r.direction == direction).collect();
            let _ = writeln!(out, "{title}: {}", side.len());
            for r in side {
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
                let refusals = match self.refused.get(&r.pid) {
                    Some(n) if r.direction == Direction::Subscription => format!(", refused {n} in its process"),
                    _ => String::new(),
                };
                let _ = writeln!(
                    out,
                    "  {} (pid {}, capacity {} B{memory}, {qos}{signed}{refusals})",
                    node_of(r),
                    r.pid,
                    r.capacity
                );
            }
        }
        out
    }

    fn json(&self) -> Value {
        let side = |direction: Direction| {
            Value::List(
                self.records
                    .iter()
                    .filter(|r| r.direction == direction)
                    .map(|r| {
                        Value::obj(vec![
                            ("node", Value::Str(node_of(r))),
                            ("pid", Value::Int(i64::from(r.pid))),
                            ("capacity", Value::Int(i64::try_from(r.capacity).unwrap_or(i64::MAX))),
                            ("fixed", Value::Bool(r.fixed)),
                            ("grown", Value::Int(i64::from(r.grown))),
                            ("reliable", Value::Bool(r.reliable)),
                            ("transient_local", Value::Bool(r.transient_local)),
                            ("depth", Value::Int(i64::from(r.depth))),
                            ("integrity", Value::Bool(r.integrity)),
                            (
                                "refused",
                                Value::Int(i64::try_from(*self.refused.get(&r.pid).unwrap_or(&0)).unwrap_or(i64::MAX)),
                            ),
                        ])
                    })
                    .collect(),
            )
        };
        Value::answer(vec![
            ("topic", Value::Str(self.topic.clone())),
            ("types", texts(self.types())),
            ("type_hash", Value::Str(self.records[0].type_hash.to_string())),
            ("publishers", side(Direction::Publisher)),
            ("subscribers", side(Direction::Subscription)),
        ])
    }
}

/// `crom clock`: what time it is in the domain, and who says so.
pub struct ClockAnswer {
    /// Its source and how it goes.
    pub state: crate::ClockState,
    /// Now, in ns.
    pub now: i64,
    /// What the daemon says it keeps; `None` without a daemon.
    pub daemon: Option<String>,
    /// The time common to the machines of the domain.
    pub common: Option<String>,
    /// How far the clocks outside are, and what is done with their stamps.
    pub outside: Vec<String>,
}

impl ClockAnswer {
    /// Of `domain`, now.
    pub fn take(domain: &Domain) -> Result<Self, String> {
        let clock = crate::Clock::of(domain).map_err(|e| e.to_string())?;
        let (state, now) = (clock.state(), clock.now().nanos());
        // A daemon that holds the domain says what it keeps ("running" until it says more).
        let report = crate::daemon::held(domain).then(|| crate::daemon_state::ClockReport::read(domain));
        let daemon =
            report.as_ref().map(|r| r.as_ref().map_or_else(|| "running".to_string(), |r| r.said.trim().to_string()));
        let report = report.flatten();
        Ok(ClockAnswer {
            state,
            now,
            daemon,
            common: report.as_ref().and_then(|r| r.common.clone()),
            outside: report.map(|r| r.outside).unwrap_or_default(),
        })
    }
}

impl Answer for ClockAnswer {
    fn shape(&self) -> &'static crate::system::shape::Shape {
        &crate::system::shape::CLOCK
    }

    fn text(&self) -> String {
        let (state, now) = (&self.state, self.now);
        let mut out = String::new();
        let _ = writeln!(out, "Source: {}", state.source.name());
        let _ = writeln!(out, "Now:    {}.{:09}", now.div_euclid(1_000_000_000), now.rem_euclid(1_000_000_000));
        if state.source != crate::ClockSource::System {
            let pace = if state.pace == 0.0 {
                "advances when its source says".to_string()
            } else {
                format!("{} times the clock on the wall", state.pace)
            };
            let _ = writeln!(out, "Pace:   {pace}");
            let _ = writeln!(out, "Resets: {}", state.epoch);
        }
        let daemon = self.daemon.as_deref().unwrap_or("none: the clock is the system's until a cromd follows /clock");
        let _ = writeln!(out, "Daemon: {daemon}");
        if let Some(common) = &self.common {
            let _ = writeln!(out, "Common: {common}");
        }
        if !self.outside.is_empty() {
            let _ = writeln!(out, "Clocks outside:");
            for line in &self.outside {
                let _ = writeln!(out, "  {line}");
            }
        }
        out
    }

    fn json(&self) -> Value {
        Value::answer(vec![
            ("source", Value::Str(self.state.source.name().to_string())),
            ("now_ns", Value::Int(self.now)),
            ("pace", Value::Num(self.state.pace)),
            ("resets", Value::Int(i64::from(self.state.epoch))),
            ("daemon", Value::maybe(self.daemon.as_deref())),
            ("common", Value::maybe(self.common.as_deref())),
            ("outside", texts(self.outside.clone())),
        ])
    }
}

/// `crom lifecycle list`: every component of this machine that runs cycles, and its state.
pub struct LifecycleList {
    /// Component, where it runs, pid and state, in order.
    pub rows: Vec<(String, String, u32, String)>,
}

impl LifecycleList {
    /// Of what `view` saw.
    pub fn of(view: &View) -> Self {
        let mut rows: Vec<(String, String, u32, String)> = crate::system::monitor::cycles_everywhere(view)
            .into_iter()
            .map(|(place, i)| {
                let state = crate::State::from_code(i.status.lifecycle).map_or("unknown", crate::State::name);
                (i.name.clone(), place, i.pid, state.to_string())
            })
            .collect();
        rows.sort();
        LifecycleList { rows }
    }
}

impl Answer for LifecycleList {
    fn shape(&self) -> &'static crate::system::shape::Shape {
        &crate::system::shape::LIFECYCLE_LIST
    }

    fn text(&self) -> String {
        let mut rows = vec![["COMPONENT", "WHERE", "PID", "STATE"].map(String::from).to_vec()];
        rows.extend(self.rows.iter().map(|(n, w, p, s)| vec![n.clone(), w.clone(), p.to_string(), s.clone()]));
        crate::system::monitor::table(&rows)
    }

    fn json(&self) -> Value {
        let list = self
            .rows
            .iter()
            .map(|(n, w, p, s)| {
                Value::obj(vec![
                    ("node", Value::Str(n.clone())),
                    ("where", Value::Str(w.clone())),
                    ("pid", Value::Int(i64::from(*p))),
                    ("state", Value::Str(s.clone())),
                ])
            })
            .collect();
        Value::answer(vec![("components", Value::List(list))])
    }
}

fn texts(items: impl IntoIterator<Item = String>) -> Value {
    Value::List(items.into_iter().map(Value::Str).collect())
}

/// `crom graph --json`: the connections, as the table says them.
pub fn graph(view: &View) -> Value {
    let list = crate::system::monitor::connections(view)
        .into_iter()
        .map(|(from, topic, to, via)| {
            Value::obj(vec![
                ("from", Value::Str(from)),
                ("topic", Value::Str(topic)),
                ("to", Value::Str(to)),
                ("via", Value::Str(via)),
            ])
        })
        .collect();
    Value::answer(vec![("daemon", Value::Bool(view.outside.is_some())), ("connections", Value::List(list))])
}

/// `crom lifecycle get <component> --json`.
pub fn lifecycle_get(view: &View, node: &str) -> Result<Value, String> {
    let (state, place) = crate::system::monitor::lifecycle_where(view, node)?;
    Ok(Value::answer(vec![
        ("node", Value::Str(node.to_string())),
        ("where", Value::Str(place)),
        ("state", Value::Str(state)),
    ]))
}

fn status(s: &crate::modes::Status) -> Value {
    Value::obj(vec![
        ("number", Value::Int(i64::try_from(s.number).unwrap_or(i64::MAX))),
        ("asked", Value::Str(s.asked.clone())),
        ("reached", Value::maybe(s.reached.as_deref())),
        ("phase", Value::Str(s.phase.word().to_string())),
        ("cause", Value::Str(s.cause.clone())),
        ("missing", texts(s.missing.clone())),
    ])
}

fn table(t: &crate::modes::Table) -> Value {
    let modes = t
        .modes
        .iter()
        .map(|m| {
            Value::obj(vec![
                ("name", Value::Str(m.name.clone())),
                ("active", texts(m.active.clone())),
                (
                    "parameters",
                    Value::List(
                        m.parameters
                            .iter()
                            .map(|(c, p, v)| {
                                Value::obj(vec![
                                    ("component", Value::Str(c.clone())),
                                    ("name", Value::Str(p.clone())),
                                    ("value", Value::Str(v.clone())),
                                ])
                            })
                            .collect(),
                    ),
                ),
                ("fallback", Value::Str(t.fallback_of(&m.name).to_string())),
            ])
        })
        .collect();
    let rules = t
        .rules
        .iter()
        .map(|r| Value::obj(vec![("when", Value::Str(r.describe())), ("go", Value::Str(r.go.clone()))]))
        .collect();
    Value::obj(vec![
        ("modes", Value::List(modes)),
        ("initial", Value::Str(t.initial.clone())),
        ("safe", Value::Str(t.safe.clone())),
        ("within_ms", Value::Int(i64::try_from(t.within.as_millis()).unwrap_or(i64::MAX))),
        ("settle_ms", Value::Int(i64::try_from(t.settle.as_millis()).unwrap_or(i64::MAX))),
        ("rules", Value::List(rules)),
    ])
}

fn event(e: &crate::modes::Event) -> Value {
    Value::obj(vec![
        ("wall_ns", Value::Int(e.wall_ns)),
        ("domain_ns", Value::Int(e.domain_ns)),
        ("from", Value::maybe(e.from.as_deref())),
        ("to", Value::Str(e.to.clone())),
        ("cause", Value::Str(e.cause.clone())),
        ("phase", Value::Str(e.phase.word().to_string())),
        ("took_ms", Value::Num(e.took.as_secs_f64() * 1e3)),
        ("detail", texts(e.detail.clone())),
    ])
}

/// `crom mode --json` and `crom mode log --json`: each machine, its modes, what its daemon
/// says, and its changes if `log`.
pub fn modes_json(looks: &[crate::modes::Look], log: bool) -> Value {
    let list = looks
        .iter()
        .map(|l| {
            let mut fields = vec![
                ("machine", Value::Str(l.host.clone())),
                ("table", table(&l.table)),
                ("status", l.status.as_ref().map_or(Value::Null, status)),
            ];
            if log {
                fields.push(("log", Value::List(l.log.iter().map(event).collect())));
            }
            Value::obj(fields)
        })
        .collect();
    Value::answer(vec![("machines", Value::List(list))])
}
