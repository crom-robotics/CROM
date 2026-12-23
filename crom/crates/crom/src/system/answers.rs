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
use crate::system::monitor::{self, View};
use crate::Domain;
use crom_core::endpoint::Direction;
use crom_core::endpoint::EndpointRecord;
use crom_core::graph::GraphKind;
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

/// Where a node, a topic, a service or an action comes from: `crom` (a component, here or on
/// another machine) or `ros2` (a node of ROS 2, seen through the daemon).
pub fn origin_of(entry: &crom_core::graph::GraphEntry) -> &'static str {
    if entry.is_crom() {
        "crom"
    } else {
        "ros2"
    }
}

/// `crom topic list`: every topic and its types.
pub struct TopicList {
    /// Each topic and the types it is declared with.
    pub topics: BTreeMap<String, BTreeSet<String>>,
    /// Who declares each topic: `crom`, `ros2`, or both.
    pub origins: BTreeMap<String, BTreeSet<&'static str>>,
    /// Whether the text says the types.
    pub with_types: bool,
}

impl TopicList {
    /// The topics of `domain`: of this machine and those seen outside; parts of services and
    /// actions are not shown as topics (`action list` shows the action).
    pub fn take(domain: &Domain, with_types: bool) -> Result<Self, String> {
        let view = View::take(domain)?;
        let mut topics: BTreeMap<String, BTreeSet<String>> = crate::system::monitor::outside_topics(&view);
        let mut origins: BTreeMap<String, BTreeSet<&'static str>> = BTreeMap::new();
        for e in view.outside_entries() {
            if matches!(e.kind, crom_core::graph::GraphKind::Publisher | crom_core::graph::GraphKind::Subscription) {
                origins.entry(e.name.clone()).or_default().insert(origin_of(e));
            }
        }
        for r in crate::system::topic_records(domain)? {
            origins.entry(r.topic.clone()).or_default().insert("crom");
            topics.entry(r.topic).or_default().insert(r.ros_type);
        }
        topics.retain(|topic, _| !crate::system::monitor::hidden(topic));
        origins.retain(|topic, _| topics.contains_key(topic));
        Ok(TopicList { topics, origins, with_types })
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
            .map(|(name, types)| {
                let origins: Vec<String> =
                    self.origins.get(name).map(|o| o.iter().map(|s| s.to_string()).collect()).unwrap_or_default();
                Value::obj(vec![
                    ("name", Value::Str(name.clone())),
                    ("types", texts(types.clone())),
                    ("origins", texts(origins)),
                ])
            })
            .collect();
        Value::answer(vec![("topics", Value::List(list))])
    }
}

/// `crom node list`: every node of the domain: the components of this machine, those of the
/// other machines of CROM, and the nodes of ROS 2 the daemon sees.
pub struct NodeList {
    /// Each node, where it comes from (`crom`, `ros2`), and its machine when it is known
    /// (`local`, or the machine of another daemon; a node of ROS 2 does not say where it runs).
    pub nodes: BTreeMap<String, (&'static str, Option<String>)>,
}

impl NodeList {
    /// The nodes of `domain`.
    pub fn take(domain: &Domain) -> Result<Self, String> {
        let view = View::take(domain)?;
        let mut nodes = BTreeMap::new();
        for e in view.outside_entries() {
            let machine = (!e.host.is_empty()).then(|| e.host.clone());
            nodes.entry(e.node.clone()).or_insert((origin_of(e), machine));
        }
        for r in crate::system::records(domain)? {
            if let Ok(name) = crate::names::node_fqn(&r.namespace, &r.node) {
                nodes.insert(name, ("crom", Some("local".to_string())));
            }
        }
        Ok(NodeList { nodes })
    }
}

impl Answer for NodeList {
    fn shape(&self) -> &'static crate::system::shape::Shape {
        &crate::system::shape::NODE_LIST
    }

    fn text(&self) -> String {
        self.nodes.keys().map(|n| format!("{n}\n")).collect()
    }

    fn json(&self) -> Value {
        let list = self
            .nodes
            .iter()
            .map(|(name, (origin, machine))| {
                Value::obj(vec![
                    ("name", Value::Str(name.clone())),
                    ("origin", Value::Str((*origin).to_string())),
                    ("machine", Value::maybe(machine.as_deref())),
                ])
            })
            .collect();
        Value::answer(vec![("nodes", Value::List(list))])
    }
}

/// `crom service list` and `crom action list`: each name, its types, and who serves it.
pub struct ServedList {
    /// `services` or `actions`.
    pub what: &'static str,
    /// Each name, its types and where its servers come from (`crom`, `ros2`).
    pub found: BTreeMap<String, (BTreeSet<String>, BTreeSet<&'static str>)>,
    /// Whether the text says the types.
    pub with_types: bool,
}

impl ServedList {
    /// The services served in `domain`: by the components of this machine, by other machines
    /// and by ROS 2 nodes. Parts of actions and hidden names are left out.
    pub fn services(domain: &Domain, with_types: bool) -> Result<Self, String> {
        Ok(Self::services_of(&View::take(domain)?, with_types))
    }

    /// The same, of a view already taken.
    pub fn services_of(view: &View, with_types: bool) -> Self {
        let mut found: BTreeMap<String, (BTreeSet<String>, BTreeSet<&'static str>)> = BTreeMap::new();
        for (name, ros_type, origin) in servers(view) {
            if !crate::system::monitor::hidden(&name) {
                let entry = found.entry(name).or_default();
                entry.0.insert(ros_type);
                entry.1.insert(origin);
            }
        }
        ServedList { what: "services", found, with_types }
    }

    /// The actions served in `domain`: an action server serves `<action>/_action/send_goal`
    /// of type `<pkg>/action/<Name>_SendGoal`.
    pub fn actions(domain: &Domain, with_types: bool) -> Result<Self, String> {
        Ok(Self::actions_of(&View::take(domain)?, with_types))
    }

    /// The same, of a view already taken.
    pub fn actions_of(view: &View, with_types: bool) -> Self {
        let mut found: BTreeMap<String, (BTreeSet<String>, BTreeSet<&'static str>)> = BTreeMap::new();
        for (name, ros_type, origin) in servers(view) {
            let Some(action) = name.strip_suffix("/_action/send_goal") else { continue };
            let ros_type = ros_type.strip_suffix("_SendGoal").unwrap_or(&ros_type).replacen("/srv/", "/action/", 1);
            let entry = found.entry(action.to_string()).or_default();
            entry.0.insert(ros_type);
            entry.1.insert(origin);
        }
        ServedList { what: "actions", found, with_types }
    }
}

// Every service server of the domain: name, type and origin.
fn servers(view: &View) -> Vec<(String, String, &'static str)> {
    let local = view.services.iter().filter(|r| r.direction == Direction::ServiceServer && view.is_alive(r.pid));
    let mut out: Vec<_> = local.map(|r| (r.topic.clone(), r.ros_type.clone(), "crom")).collect();
    for e in view.outside_entries().iter().filter(|e| e.kind == crom_core::graph::GraphKind::ServiceServer) {
        out.push((e.name.clone(), e.ros_type.clone(), origin_of(e)));
    }
    out
}

impl Answer for ServedList {
    fn shape(&self) -> &'static crate::system::shape::Shape {
        if self.what == "services" {
            &crate::system::shape::SERVICE_LIST
        } else {
            &crate::system::shape::ACTION_LIST
        }
    }

    fn text(&self) -> String {
        let mut out = String::new();
        for (name, (types, _)) in &self.found {
            if self.with_types {
                let _ = writeln!(out, "{name} [{}]", types.iter().cloned().collect::<Vec<_>>().join(", "));
            } else {
                let _ = writeln!(out, "{name}");
            }
        }
        out
    }

    fn json(&self) -> Value {
        let list = self
            .found
            .iter()
            .map(|(name, (types, origins))| {
                Value::obj(vec![
                    ("name", Value::Str(name.clone())),
                    ("types", texts(types.clone())),
                    ("origins", texts(origins.iter().map(|s| s.to_string()))),
                ])
            })
            .collect();
        Value::answer(vec![(self.what, Value::List(list))])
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
                // Checked (D-110): and what a reader refused, counted in its process.
                let checked = if r.integrity { ", checked" } else { "" };
                let refusals = match self.refused.get(&r.pid) {
                    Some(n) if r.direction == Direction::Subscription => format!(", refused {n} in its process"),
                    _ => String::new(),
                };
                let _ = writeln!(
                    out,
                    "  {} (pid {}, capacity {} B{memory}, {qos}{checked}{refusals})",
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
        let (state, now) = (clock.state(), clock.now().nanoseconds());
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

// Every end of a topic that this machine sees, each with its own type: its components' and
// what the daemon sees outside. For programs: the map is for people.
fn ends(view: &View, all: bool) -> Vec<Value> {
    let shown = |topic: &str| all || !crate::system::map::is_infrastructure(topic);
    let end = |topic: &str, node: String, writes: bool, ros_type: &str| {
        vec![
            ("topic", Value::Str(topic.to_string())),
            ("node", Value::Str(node)),
            ("writes", Value::Bool(writes)),
            ("type", Value::Str(ros_type.to_string())),
        ]
    };
    let policy = view.network.as_ref().map(|n| n.policy.clone()).unwrap_or_default();
    let mut out = Vec::new();
    for r in view.records.iter().filter(|r| shown(&r.topic)) {
        let mut e = end(&r.topic, monitor::fqn(r), r.direction == Direction::Publisher, &r.ros_type);
        e.push(("origin", Value::Str("here".to_string())));
        e.push(("machine", Value::Null));
        e.push(("alive", Value::Bool(view.is_alive(r.pid))));
        e.push(("kept", Value::Bool(policy.kept(r).is_some())));
        out.push(Value::obj(e));
    }
    for o in view.outside.iter().flat_map(|g| &g.entries) {
        let writes = match o.kind {
            GraphKind::Publisher => true,
            GraphKind::Subscription => false,
            _ => continue,
        };
        if !shown(&o.name) {
            continue;
        }
        let mut e = end(&o.name, o.node.clone(), writes, &o.ros_type);
        e.push(("origin", Value::Str(origin_of(o).to_string())));
        e.push(("machine", Value::maybe(o.is_crom().then_some(o.host.as_str()))));
        e.push(("alive", Value::Bool(true)));
        e.push(("kept", Value::Bool(false)));
        out.push(Value::obj(e));
    }
    out
}

/// `crom graph --json`: the connections, as the table says them, and the map, as `crom
/// graph` draws it (D-149): its boxes and links, each with how it is doing. Rates need two
/// looks: without `before` they are `null` (not known), never zero.
pub fn graph(before: Option<&View>, view: &View, all: bool) -> Value {
    use crate::system::map::{BoxKind, Health, LinkKind};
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
    let map = crate::system::map::model(before, view, all);
    let health = |h: Health| {
        Value::Str(
            match h {
                Health::Ok => "ok",
                Health::Idle => "idle",
                Health::Outside => "outside",
                Health::Warn => "warn",
                Health::Bad => "bad",
            }
            .to_string(),
        )
    };
    let rate = |r: f64| if before.is_some() { Value::Num(r) } else { Value::Null };
    let boxes = map
        .boxes
        .iter()
        .map(|b| {
            let kind = match b.kind {
                BoxKind::Component => "component",
                BoxKind::Ros2 => "ros2",
                BoxKind::OtherCrom => "crom",
                BoxKind::Nobody => "nobody",
            };
            Value::obj(vec![
                ("id", Value::Str(b.id.clone())),
                ("kind", Value::Str(kind.to_string())),
                ("lines", texts(b.lines.iter().cloned())),
                ("health", health(b.health)),
                ("detail", texts(b.detail.iter().cloned())),
            ])
        })
        .collect();
    let links = map
        .links
        .iter()
        .map(|l| {
            let kind = match l.kind {
                LinkKind::Topic => "topic",
                LinkKind::Service => "service",
                LinkKind::Action => "action",
            };
            Value::obj(vec![
                ("kind", Value::Str(kind.to_string())),
                ("name", Value::Str(l.name.clone())),
                ("from", Value::Str(l.from.clone())),
                ("to", Value::Str(l.to.clone())),
                ("health", health(l.health)),
                ("rate", rate(l.rate)),
                ("back_rate", rate(l.back_rate)),
                ("detail", texts(l.detail.iter().cloned())),
            ])
        })
        .collect();
    Value::answer(vec![
        ("daemon", Value::Bool(view.outside.is_some())),
        ("connections", Value::List(list)),
        ("ends", Value::List(ends(view, all))),
        ("boxes", Value::List(boxes)),
        ("links", Value::List(links)),
        ("unreached", Value::maybe(map.unreached.as_deref())),
        ("silent", view.silent_json()),
    ])
}

/// `crom remap --json`: the components that can be rewired and their ports, declared → now.
pub fn remap_ports(components: &[crate::remote::ComponentPorts]) -> Value {
    let list = components
        .iter()
        .map(|c| {
            let ports = c
                .ports
                .iter()
                .map(|p| {
                    Value::obj(vec![
                        ("kind", Value::Str(p.kind.name().to_string())),
                        ("declared", Value::Str(p.declared.clone())),
                        ("current", Value::Str(p.current.clone())),
                        ("type", Value::Str(p.ros_type.clone())),
                    ])
                })
                .collect();
            Value::obj(vec![
                ("machine", Value::Str(c.machine.clone())),
                ("node", Value::Str(c.node.clone())),
                ("pid", Value::Int(i64::from(c.pid))),
                ("ports", Value::List(ports)),
            ])
        })
        .collect();
    Value::answer(vec![("components", Value::List(list))])
}

/// `crom remap <component> <port>:=<topic>... --json` (and `--reset`, `--check`): what was
/// done, or, `done` false, what would be done (D-149).
pub fn remapped(node: &str, done: bool, rules: &[crate::remote::Remapped]) -> Value {
    let list = rules
        .iter()
        .map(|r| {
            Value::obj(vec![
                ("port", Value::Str(r.port.clone())),
                ("kind", Value::Str(r.kind.name().to_string())),
                ("before", Value::Str(r.before.clone())),
                ("now", Value::Str(r.now.clone())),
            ])
        })
        .collect();
    Value::answer(vec![
        ("node", Value::Str(node.to_string())),
        ("done", Value::Bool(done)),
        ("rules", Value::List(list)),
    ])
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

fn status(s: &crate::modes::ModeStatus) -> Value {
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

fn event(e: &crate::modes::ModeEvent) -> Value {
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

/// `crom param describe <node> --json`: each parameter in `names` with what `node` says of it
/// (`described`) and its value (`values`, in the same order; a missing one is `null`).
pub fn param_describe(
    node: &str,
    names: &[String],
    described: &[crate::param::wire::Described],
    values: &[Option<crate::ParamValue>],
) -> Value {
    let list = names
        .iter()
        .enumerate()
        .map(|(i, name)| {
            let d = described.iter().find(|d| &d.name == name);
            let value = values.get(i).cloned().flatten();
            let kind = match (&value, d) {
                (Some(v), _) => v.type_name(),
                (None, Some(d)) => crate::param::type_name(d.type_code),
                (None, None) => crate::param::type_name(0),
            };
            Value::obj(vec![
                ("name", Value::Str(name.clone())),
                ("type", Value::Str(kind.into())),
                ("value", value.map_or(Value::Null, |v| Value::Str(v.to_text()))),
                ("description", Value::Str(d.map(|d| d.description.clone()).unwrap_or_default())),
                ("read_only", Value::Bool(d.is_some_and(|d| d.read_only))),
                (
                    "range",
                    d.and_then(|d| d.range)
                        .map_or(Value::Null, |(lo, hi)| Value::List(vec![Value::Num(lo), Value::Num(hi)])),
                ),
            ])
        })
        .collect();
    Value::answer(vec![("node", Value::Str(node.to_string())), ("parameters", Value::List(list))])
}
