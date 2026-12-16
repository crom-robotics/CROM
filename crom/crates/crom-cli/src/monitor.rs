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

//! Monitoring: what the system is doing, read straight from the store.
//!
//! Everything about this machine comes from the domain directory: the endpoint
//! records and the shared memory slots. Nothing is subscribed to and no data is
//! copied, so looking does not change what is looked at. What exists outside
//! the machine (ROS 2 nodes, CROM components elsewhere) comes from the snapshot
//! the daemon keeps there, with less detail: names and types, not figures.

use crom::Domain;
use crom_core::endpoint::{Direction, EndpointRecord};
use crom_core::graph::{GraphEntry, GraphKind, GraphSnapshot};
use crom_core::names::node_fqn;
use crom_shm::{CycleStatus, SlotInfo, StatusInfo, CYCLE_HELD, CYCLE_STOPPED};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::path::Path;

/// Writer id of the daemon in the topics it brings in from outside.
pub(crate) use crom_core::endpoint::is_gateway;

/// One shared memory slot: what one writer of a topic holds.
#[derive(Debug, Clone)]
pub struct LocalSlot {
    /// Topic it belongs to.
    pub topic: String,
    /// Id of its writer among those of the topic.
    pub writer: String,
    /// Its state.
    pub info: SlotInfo,
}

/// The system at one instant.
#[derive(Debug, Clone)]
pub struct View {
    /// When it was taken, on the clock of the slots (monotonic nanoseconds).
    pub mono_ns: u64,
    /// Endpoints of the components of this machine on topics.
    pub records: Vec<EndpointRecord>,
    /// Their servers and clients of services.
    pub services: Vec<EndpointRecord>,
    /// Their shared memory.
    pub slots: Vec<LocalSlot>,
    /// The shared memory of the hidden topics their services travel on: how much they are used.
    pub service_slots: Vec<LocalSlot>,
    /// What the daemon sees outside; `None` if no daemon is serving the domain.
    pub outside: Option<GraphSnapshot>,
    /// What the cycles of the components of this machine are doing.
    pub cycles: Vec<StatusInfo>,
    /// Whether the daemon reaches the router, and with which security.
    pub network: Option<crate::security::DaemonNetwork>,
    /// Who may do what on the secured network, in words (`<machine> publish /a, /b`), when
    /// this machine has access rules.
    pub access: Vec<String>,
    /// The machine, when it is another one (from its picture, D-95).
    pub host: Option<String>,
    /// The processes alive there, when it is another machine (its `/proc` is not here).
    pub alive_pids: Option<BTreeSet<u32>>,
    /// The other machines of the domain, as their daemons tell: only with [`View::take_all`].
    pub machines: Vec<View>,
    /// The machines of the domain that told nothing: did not answer or left.
    pub silent: Vec<crom::remote::Silent>,
    /// When it is another machine that stopped answering: why (what it shows is what it
    /// said last).
    pub no_answer: Option<String>,
}

pub(crate) fn alive(pid: u32) -> bool {
    Path::new("/proc").join(pid.to_string()).exists()
}

pub(crate) fn fqn(r: &EndpointRecord) -> String {
    node_fqn(&r.namespace, &r.node).unwrap_or_else(|_| r.node.clone())
}

// How an outside entity is told apart from the local ones.
pub(crate) fn origin(e: &GraphEntry) -> String {
    if e.is_crom() {
        format!("crom@{}", e.host)
    } else {
        "ros2".to_string()
    }
}

impl View {
    /// Reads the state of the domain.
    pub fn take(domain: &Domain) -> Result<Self, String> {
        let p = crom::picture::Picture::take(domain, "local")?;
        let base = domain.shm_dir();
        // A snapshot whose daemon is gone describes the past.
        let outside = GraphSnapshot::read(base).ok().flatten().filter(|g| alive(g.daemon_pid));
        let slot = |s: crom::picture::PictureSlot| LocalSlot { topic: s.topic, writer: s.writer, info: s.info };
        let (records, services, cycles) = (p.records, p.services, p.cycles);
        let slots: Vec<LocalSlot> = p.slots.into_iter().map(slot).collect();
        let service_slots: Vec<LocalSlot> = p.service_slots.into_iter().map(slot).collect();
        let network = outside.as_ref().and_then(|_| crate::security::DaemonNetwork::read(domain));
        let access = match crom_core::security::session_source() {
            crom_core::security::SessionSource::Plain => Vec::new(),
            _ => crom_core::security::dir()
                .and_then(|d| std::fs::read_to_string(d.join("access.txt")).ok())
                .map(|t| t.lines().map(str::to_string).collect())
                .unwrap_or_default(),
        };
        Ok(View {
            mono_ns: p.mono_ns,
            records,
            services,
            slots,
            service_slots,
            outside,
            cycles,
            network,
            access,
            host: None,
            alive_pids: None,
            machines: Vec::new(),
            silent: Vec::new(),
            no_answer: None,
        })
    }

    /// This machine and, if a daemon serves the domain, every other machine of it as its
    /// daemon tells (D-95): asked now, only for the commands that show them.
    pub fn take_all(domain: &Domain) -> Result<Self, String> {
        let mut view = View::take(domain)?;
        if view.outside.is_some() {
            view.set_machines(crom::remote::pictures(domain));
        }
        Ok(view)
    }

    /// Puts in what the other machines told.
    pub fn set_machines(&mut self, told: crom::remote::Machines) {
        self.machines = told.pictures.into_iter().map(View::of_picture).collect();
        self.machines.sort_by(|a, b| a.host.cmp(&b.host));
        self.silent = told.silent;
    }

    /// One line per machine that told nothing, and why.
    pub(crate) fn silent_lines(&self) -> String {
        self.silent.iter().map(|s| format!("crom@{}: no answer ({})\n", s.host, s.why())).collect()
    }

    pub(crate) fn silent_json(&self) -> String {
        let items: Vec<String> = self
            .silent
            .iter()
            .map(|s| {
                format!(
                    "{{\"host\":{},\"gone_for\":{},\"why\":{}}}",
                    json_string(&s.host),
                    s.gone_for.map_or("null".into(), |d| format!("{}", d.as_secs_f64())),
                    json_string(&s.why())
                )
            })
            .collect();
        format!("[{}]", items.join(","))
    }

    /// Another machine, from what its daemon told.
    pub fn of_picture(p: crom::picture::Picture) -> View {
        let slot = |s: crom::picture::PictureSlot| LocalSlot { topic: s.topic, writer: s.writer, info: s.info };
        View {
            mono_ns: p.mono_ns,
            records: p.records,
            services: p.services,
            slots: p.slots.into_iter().map(slot).collect(),
            service_slots: p.service_slots.into_iter().map(slot).collect(),
            outside: None,
            cycles: p.cycles,
            network: None,
            access: Vec::new(),
            host: Some(p.host),
            alive_pids: Some(p.alive),
            machines: Vec::new(),
            silent: Vec::new(),
            no_answer: None,
        }
    }

    /// Whether a process named in it is alive on its machine.
    pub fn is_alive(&self, pid: u32) -> bool {
        match &self.alive_pids {
            Some(alive) => alive.contains(&pid),
            None => alive(pid),
        }
    }

    /// How it names its machine in a table: `local`, or `crom@<host>`.
    pub fn place(&self) -> String {
        self.host.as_ref().map_or("local".to_string(), |h| format!("crom@{h}"))
    }

    pub(crate) fn outside_entries(&self) -> &[GraphEntry] {
        self.outside.as_ref().map_or(&[], |g| g.entries.as_slice())
    }

    pub(crate) fn daemon_pid(&self) -> Option<u32> {
        self.outside.as_ref().map(|g| g.daemon_pid)
    }

    // Node that writes a slot.
    pub(crate) fn writer_node(&self, slot: &LocalSlot) -> String {
        if is_gateway(&slot.writer) {
            return "(outside)".to_string();
        }
        self.records
            .iter()
            .find(|r| r.direction == Direction::Publisher && r.topic == slot.topic && r.slot == slot.writer)
            .map_or_else(|| format!("(pid {})", slot.info.writer_pid), fqn)
    }

    // Nodes of a process that read a topic.
    fn reader_nodes(&self, pid: u32, topic: &str) -> Vec<String> {
        let nodes: BTreeSet<String> = self
            .records
            .iter()
            .filter(|r| r.direction == Direction::Subscription && r.pid == pid && r.topic == topic)
            .map(fqn)
            .collect();
        nodes.into_iter().collect()
    }

    pub(crate) fn outside_of(&self, kind: GraphKind, topic: &str) -> Vec<&GraphEntry> {
        self.outside_entries().iter().filter(|e| e.kind == kind && e.name == topic).collect()
    }
}

fn json_string(text: &str) -> String {
    let mut out = String::with_capacity(text.len() + 2);
    out.push('"');
    for c in text.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\t' => out.push_str("\\t"),
            c if c.is_control() => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

fn json_number(value: Option<f64>) -> String {
    match value {
        Some(v) if v.is_finite() => format!("{v}"),
        _ => "null".to_string(),
    }
}

// Rows as a table with aligned columns; the first row is the header.
fn table(rows: &[Vec<String>]) -> String {
    let columns = rows.iter().map(Vec::len).max().unwrap_or(0);
    let widths: Vec<usize> = (0..columns)
        .map(|c| rows.iter().filter_map(|r| r.get(c)).map(|s| s.chars().count()).max().unwrap_or(0))
        .collect();
    let mut out = String::new();
    for row in rows {
        let mut line = String::new();
        for (c, cell) in row.iter().enumerate() {
            let pad = widths[c].saturating_sub(cell.chars().count());
            line.push_str(cell);
            if c + 1 < row.len() {
                line.push_str(&" ".repeat(pad + 2));
            }
        }
        out.push_str(line.trim_end());
        out.push('\n');
    }
    out
}

/// A component or node, as `crom ps` shows it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NodeRow {
    /// Fully qualified name.
    pub node: String,
    /// `local`, `ros2` or `crom@<host>`.
    pub place: String,
    /// Its process, when it is local.
    pub pid: Option<u32>,
    /// Whether that process is running; always true for what is outside.
    pub alive: bool,
    /// Topics it reads.
    pub inputs: usize,
    /// Topics it writes.
    pub outputs: usize,
    /// Services it serves (only known for what is outside).
    pub services: usize,
    /// What its cycles are doing, if it runs some.
    pub cycle: Option<CycleRow>,
}

/// The cycles of a component, as `crom ps` shows them.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CycleRow {
    /// The figures the component published.
    pub status: CycleStatus,
    /// The component says it is running, but has not finished a cycle for far longer
    /// than its period: a step that does not return.
    pub stalled: bool,
    /// Why a reaction took it out of work (deadlines missed, an input stale); empty if none.
    pub cause: String,
    /// What the cycles are in their process (`loop rt`, `drives the life cycle`); empty if
    /// nothing particular.
    pub role: String,
}

impl CycleRow {
    pub(crate) fn new(status: CycleStatus, now_mono_ns: u64) -> Self {
        // Three periods and at least a second without news.
        let patience = status.period_ns.saturating_mul(3).max(1_000_000_000);
        let quiet = now_mono_ns.saturating_sub(status.updated_mono_ns);
        // Only a component that is working can be stuck in a step.
        let working = matches!(crom::State::from_code(status.lifecycle), Some(crom::State::Active) | None);
        CycleRow {
            status,
            stalled: working && status.state != CYCLE_STOPPED && quiet > patience,
            cause: String::new(),
            role: String::new(),
        }
    }

    pub(crate) fn with_cause(mut self, cause: &str) -> Self {
        self.cause = cause.to_string();
        self
    }

    pub(crate) fn with_role(mut self, role: &str) -> Self {
        self.role = role.to_string();
        self
    }

    /// The state of its life cycle, if it is one of the known ones.
    pub fn lifecycle(&self) -> Option<crom::State> {
        crom::State::from_code(self.status.lifecycle)
    }

    /// `running`, `held` (waiting for fresh data), `stopped` or `stalled`; or, for a
    /// component that is not active, the state of its life cycle.
    pub fn state(&self) -> &'static str {
        match self.lifecycle() {
            Some(crom::State::Active) | None => {}
            Some(other) => return other.name(),
        }
        match self.status.state {
            _ if self.stalled => "stalled",
            CYCLE_HELD => "held",
            CYCLE_STOPPED => "stopped",
            _ => "running",
        }
    }

    pub(crate) fn text(&self) -> String {
        let s = &self.status;
        let hz = if s.period_ns == 0 { 0.0 } else { 1e9 / s.period_ns as f64 };
        let rate = if hz >= 10.0 { format!("{hz:.0} Hz") } else { format!("{hz:.1} Hz") };
        // Under real-time scheduling, with its priority.
        let rt = if s.rt_priority > 0 { format!(" rt{}", s.rt_priority) } else { String::new() };
        // Taken out of work by a reaction: why, first.
        let cause = if self.cause.is_empty() { String::new() } else { format!(" ({})", self.cause) };
        format!(
            "{}{cause}{rt}: {rate}, {} steps, {} held, {} late, {} skipped, step {} (max {})",
            self.state(),
            s.steps,
            s.held,
            s.deadline_misses,
            s.skipped,
            human_short(s.last_step_ns),
            human_short(s.max_step_ns)
        ) + &if self.role.is_empty() { String::new() } else { format!(" [{}]", self.role) }
    }
}

// A short time, from nanoseconds.
fn human_short(ns: u64) -> String {
    let seconds = ns as f64 / 1e9;
    if seconds >= 1.0 {
        format!("{seconds:.1} s")
    } else if seconds >= 1e-3 {
        format!("{:.1} ms", seconds * 1e3)
    } else {
        format!("{:.0} us", seconds * 1e6)
    }
}

/// `crom ps`: every component and node, local first, then those of the other machines
/// that told what they have (with their figures), then what is only seen on the network.
pub fn nodes(view: &View) -> Vec<NodeRow> {
    let mut rows = rows_of(view);
    let told: BTreeSet<String> = view.machines.iter().map(View::place).collect();
    for machine in &view.machines {
        rows.extend(rows_of(machine));
    }
    rows.extend(outside_rows(view).into_iter().filter(|r| !told.contains(&r.place)));
    // Hidden ones (a name part starting with '_', as in ROS 2): the daemon's own, for one.
    rows.retain(|r| !hidden(&r.node));
    rows
}

// The components of the machine of a view, with their cycles.
fn rows_of(view: &View) -> Vec<NodeRow> {
    let place = view.place();
    let mut local: BTreeMap<(String, u32), NodeRow> = BTreeMap::new();
    for r in view.records.iter().chain(&view.services) {
        let row = local.entry((fqn(r), r.pid)).or_insert_with(|| NodeRow {
            node: fqn(r),
            place: place.clone(),
            pid: Some(r.pid),
            alive: view.is_alive(r.pid),
            inputs: 0,
            outputs: 0,
            services: 0,
            cycle: None,
        });
        match r.direction {
            Direction::Publisher => row.outputs += 1,
            Direction::Subscription => row.inputs += 1,
            Direction::ServiceServer => row.services += 1,
            Direction::ServiceClient => {}
        }
    }
    // A component that runs cycles is listed even if it reads and writes nothing.
    for info in &view.cycles {
        let row = local.entry((info.name.clone(), info.pid)).or_insert_with(|| NodeRow {
            node: info.name.clone(),
            place: place.clone(),
            pid: Some(info.pid),
            alive: true,
            inputs: 0,
            outputs: 0,
            services: 0,
            cycle: None,
        });
        row.cycle = Some(CycleRow::new(info.status, view.mono_ns).with_cause(&info.cause).with_role(&info.role));
    }
    local.into_values().collect()
}

// What the daemon sees on the network: ROS 2 nodes, and components of other machines.
fn outside_rows(view: &View) -> Vec<NodeRow> {
    let mut outside: BTreeMap<(String, String, String), NodeRow> = BTreeMap::new();
    for e in view.outside_entries() {
        let row = outside.entry((origin(e), e.node.clone(), e.session.clone())).or_insert_with(|| NodeRow {
            node: e.node.clone(),
            place: origin(e),
            pid: None,
            alive: true,
            inputs: 0,
            outputs: 0,
            services: 0,
            cycle: None,
        });
        match e.kind {
            GraphKind::Publisher => row.outputs += 1,
            GraphKind::Subscription => row.inputs += 1,
            GraphKind::ServiceServer => row.services += 1,
            GraphKind::Node | GraphKind::ServiceClient => {}
        }
    }
    outside.into_values().collect()
}

/// `crom ps`, as text.
pub fn ps(view: &View) -> String {
    let mut rows = vec![vec!["COMPONENT", "WHERE", "PID", "STATE", "IN", "OUT", "SRV", "CYCLE"]
        .into_iter()
        .map(String::from)
        .collect::<Vec<_>>()];
    for n in nodes(view) {
        rows.push(vec![
            n.node,
            n.place,
            n.pid.map_or("-".into(), |p| p.to_string()),
            if n.alive { "alive" } else { "dead" }.to_string(),
            n.inputs.to_string(),
            n.outputs.to_string(),
            n.services.to_string(),
            n.cycle.as_ref().map_or("-".into(), CycleRow::text),
        ]);
    }
    let mut out = table(&rows);
    out.push_str(&view.silent_lines());
    if view.outside.is_none() {
        out.push_str("(cromd is not running: only this machine is shown, and ROS 2 does not see it)\n");
    }
    out
}

/// `crom ps --json`.
pub fn ps_json(view: &View) -> String {
    let items: Vec<String> = nodes(view)
        .iter()
        .map(|n| {
            format!(
                "{{\"node\":{},\"where\":{},\"pid\":{},\"alive\":{},\"inputs\":{},\"outputs\":{},\"services\":{},\"cycle\":{}}}",
                json_string(&n.node),
                json_string(&n.place),
                n.pid.map_or("null".into(), |p| p.to_string()),
                n.alive,
                n.inputs,
                n.outputs,
                n.services,
                n.cycle.as_ref().map_or("null".into(), cycle_json)
            )
        })
        .collect();
    format!(
        "{{\"version\":{},\"daemon\":{},\"nodes\":[{}],\"silent\":{}}}\n",
        crate::json::VERSION,
        view.outside.is_some(),
        items.join(","),
        view.silent_json()
    )
}

fn cycle_json(c: &CycleRow) -> String {
    let s = &c.status;
    let seconds = |ns: u64| ns as f64 / 1e9;
    format!(
        "{{\"state\":{},\"lifecycle\":{},\"rt_priority\":{},\"period\":{},\"deadline\":{},\"cycle\":{},\"steps\":{},\"held\":{},\"deadline_misses\":{},\
         \"skipped\":{},\"last_step\":{},\"max_step\":{},\"last_late\":{},\"max_late\":{},\"cause\":{},\"role\":{}}}",
        json_string(c.state()),
        c.lifecycle().map_or("null".into(), |l| json_string(l.name())),
        if s.rt_priority > 0 { s.rt_priority.to_string() } else { "null".into() },
        seconds(s.period_ns),
        seconds(s.deadline_ns),
        s.cycle,
        s.steps,
        s.held,
        s.deadline_misses,
        s.skipped,
        seconds(s.last_step_ns),
        seconds(s.max_step_ns),
        seconds(s.last_late_ns),
        seconds(s.max_late_ns),
        if c.cause.is_empty() { "null".into() } else { json_string(&c.cause) },
        if c.role.is_empty() { "null".into() } else { json_string(&c.role) }
    )
}

/// A topic, as `crom top` shows it.
#[derive(Debug, Clone, PartialEq)]
pub struct TopicRow {
    /// Topic name.
    pub topic: String,
    /// Its type; several, separated by commas, if its endpoints disagree.
    pub ros_type: String,
    /// Live writers on this machine.
    pub writers: usize,
    /// Writers outside (ROS 2 nodes and other machines).
    pub outside_writers: usize,
    /// Readers on this machine.
    pub readers: usize,
    /// Readers outside.
    pub outside_readers: usize,
    /// Publications per second between two views; `None` with one view or no local data.
    pub hz: Option<f64>,
    /// Seconds since the last publication seen on this machine.
    pub age_s: Option<f64>,
    /// Size in bytes of the newest sample.
    pub size: Option<usize>,
    /// Shared memory the topic takes on this machine, in bytes.
    pub memory: usize,
    /// How many samples the slowest live local reader is behind.
    pub lag: Option<u64>,
}

/// `crom top`: every topic. With `before`, also the rate between the two views.
pub fn topics(before: Option<&View>, now: &View) -> Vec<TopicRow> {
    let mut names: BTreeSet<&str> = now.records.iter().map(|r| r.topic.as_str()).collect();
    for e in now.outside_entries() {
        if matches!(e.kind, GraphKind::Publisher | GraphKind::Subscription) {
            names.insert(&e.name);
        }
    }
    let mut rows = Vec::new();
    for topic in names {
        let records: Vec<&EndpointRecord> = now.records.iter().filter(|r| r.topic == topic).collect();
        let slots: Vec<&LocalSlot> = now.slots.iter().filter(|s| s.topic == topic).collect();
        let outside_pubs = now.outside_of(GraphKind::Publisher, topic);
        let outside_subs = now.outside_of(GraphKind::Subscription, topic);
        let mut types: BTreeSet<&str> = records.iter().map(|r| r.ros_type.as_str()).collect();
        types.extend(outside_pubs.iter().chain(&outside_subs).map(|e| e.ros_type.as_str()));

        // A sample whose figures could not be read (a writer in a tight loop) has no time or size to show.
        let newest =
            slots.iter().filter(|s| s.info.seq > 0 && s.info.write_time != 0).max_by_key(|s| s.info.write_time);
        let hz = before.and_then(|b| {
            let seconds = now.mono_ns.saturating_sub(b.mono_ns) as f64 / 1e9;
            if seconds <= 0.0 || slots.is_empty() {
                return None;
            }
            let mut published = 0u64;
            for s in &slots {
                let earlier = b.slots.iter().find(|x| x.topic == s.topic && x.writer == s.writer);
                // A slot that was not there starts from zero; one that restarted is counted from now.
                let from = earlier.map_or(0, |x| x.info.seq);
                published += s.info.seq.saturating_sub(from);
            }
            Some(published as f64 / seconds)
        });
        let lag = slots
            .iter()
            .flat_map(|s| s.info.readers.iter().filter(|r| r.alive).map(move |r| s.info.seq.saturating_sub(r.read_seq)))
            .max();
        rows.push(TopicRow {
            topic: topic.to_string(),
            ros_type: types.into_iter().collect::<Vec<_>>().join(", "),
            writers: slots.iter().filter(|s| !is_gateway(&s.writer) && s.info.writer_alive).count(),
            outside_writers: outside_pubs.len(),
            readers: records.iter().filter(|r| r.direction == Direction::Subscription).count(),
            outside_readers: outside_subs.len(),
            hz,
            age_s: newest.map(|s| now.mono_ns.saturating_sub(s.info.write_time) as f64 / 1e9),
            size: newest.map(|s| s.info.len),
            memory: slots.iter().map(|s| s.info.segment_bytes).sum(),
            lag,
        });
    }
    rows
}

fn human_bytes(bytes: usize) -> String {
    let b = bytes as f64;
    if b >= 1024.0 * 1024.0 {
        format!("{:.1} MiB", b / 1024.0 / 1024.0)
    } else if b >= 1024.0 {
        format!("{:.1} KiB", b / 1024.0)
    } else {
        format!("{bytes} B")
    }
}

fn human_seconds(seconds: f64) -> String {
    if seconds >= 3600.0 {
        format!("{:.1} h", seconds / 3600.0)
    } else if seconds >= 60.0 {
        format!("{:.1} min", seconds / 60.0)
    } else if seconds >= 1.0 {
        format!("{seconds:.1} s")
    } else {
        format!("{:.0} ms", seconds * 1e3)
    }
}

// "2" local only, "2+1" with one outside.
fn local_plus_outside(local: usize, outside: usize) -> String {
    if outside == 0 {
        local.to_string()
    } else {
        format!("{local}+{outside}")
    }
}

/// `crom top`, as text.
pub fn top(before: Option<&View>, now: &View) -> String {
    let mut out = top_here(before, now);
    // The other machines that told what they have: each with its own figures.
    for machine in &now.machines {
        let was = before.and_then(|b| b.machines.iter().find(|m| m.host == machine.host));
        out.push_str(&format!("\non {}:\n", machine.place()));
        out.push_str(&top_here(was, machine));
    }
    if !now.silent.is_empty() {
        out.push('\n');
        out.push_str(&now.silent_lines());
    }
    out
}

// The topics of the machine of a view.
fn top_here(before: Option<&View>, now: &View) -> String {
    let dash = || "-".to_string();
    let mut rows = vec![vec!["TOPIC", "TYPE", "WR", "RD", "HZ", "AGE", "SIZE", "MEM", "LAG"]
        .into_iter()
        .map(String::from)
        .collect::<Vec<_>>()];
    for t in topics(before, now) {
        rows.push(vec![
            t.topic,
            t.ros_type,
            local_plus_outside(t.writers, t.outside_writers),
            local_plus_outside(t.readers, t.outside_readers),
            t.hz.map_or_else(dash, |hz| format!("{hz:.1}")),
            t.age_s.map_or_else(dash, human_seconds),
            t.size.map_or_else(dash, human_bytes),
            if t.memory == 0 { dash() } else { human_bytes(t.memory) },
            t.lag.map_or_else(dash, |l| l.to_string()),
        ]);
    }
    let mut out = table(&rows);
    if now.host.is_some() {
        return out;
    }
    out.push_str("WR, RD: writers and readers, on this machine + outside it. Figures are of this machine.\n");
    if now.outside.is_none() {
        out.push_str("(cromd is not running: only this machine is shown, and ROS 2 does not see it)\n");
    }
    out
}

/// `crom top --json`.
pub fn top_json(before: Option<&View>, now: &View) -> String {
    let items: Vec<String> = topics(before, now)
        .iter()
        .map(|t| {
            format!(
                "{{\"topic\":{},\"type\":{},\"writers\":{},\"outside_writers\":{},\"readers\":{},\
                 \"outside_readers\":{},\"hz\":{},\"age_s\":{},\"size\":{},\"memory\":{},\"lag\":{}}}",
                json_string(&t.topic),
                json_string(&t.ros_type),
                t.writers,
                t.outside_writers,
                t.readers,
                t.outside_readers,
                json_number(t.hz),
                json_number(t.age_s),
                t.size.map_or("null".into(), |s| s.to_string()),
                t.memory,
                t.lag.map_or("null".into(), |l| l.to_string()),
            )
        })
        .collect();
    format!(
        "{{\"version\":{},\"daemon\":{},\"topics\":[{}],\"silent\":{}}}\n",
        crate::json::VERSION,
        now.outside.is_some(),
        items.join(","),
        now.silent_json()
    )
}

/// A connection: data that really flows from one node to another.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct Edge {
    /// Who writes; `(nobody)` if the topic is only read.
    pub from: String,
    /// The topic.
    pub topic: String,
    /// Who reads; `(nobody)` if the topic is only written.
    pub to: String,
    /// `shm` inside the machine, `cromd` through the gateway, `-` when nothing flows, `kept`
    /// when it stays on this machine while somebody outside waits for it.
    pub via: &'static str,
}

pub(crate) const NOBODY: &str = "(nobody)";

pub(crate) fn outside_label(e: &GraphEntry) -> String {
    format!("{} [{}]", e.node, origin(e))
}

/// `crom graph`: who is really connected to whom, where this machine takes part.
///
/// Local connections are the ones the store holds: a reader registered in the
/// memory of a writer. Connections with the outside go through the daemon.
pub fn edges(view: &View) -> Vec<Edge> {
    let mut out: BTreeSet<Edge> = BTreeSet::new();
    let mut fed: BTreeSet<(String, String)> = BTreeSet::new();
    for slot in &view.slots {
        let outside_pubs = view.outside_of(GraphKind::Publisher, &slot.topic);
        let sources: Vec<String> = if is_gateway(&slot.writer) {
            outside_pubs.iter().map(|e| outside_label(e)).collect()
        } else if slot.info.writer_alive {
            vec![view.writer_node(slot)]
        } else {
            Vec::new()
        };
        let mut read = false;
        for reader in slot.info.readers.iter().filter(|r| r.alive) {
            let (targets, via): (Vec<String>, &'static str) = if Some(reader.pid) == view.daemon_pid()
                && view.reader_nodes(reader.pid, &slot.topic).is_empty()
            {
                // The daemon reads a local writer to send it out.
                (
                    view.outside_of(GraphKind::Subscription, &slot.topic).iter().map(|e| outside_label(e)).collect(),
                    "cromd",
                )
            } else {
                let via = if is_gateway(&slot.writer) { "cromd" } else { "shm" };
                (view.reader_nodes(reader.pid, &slot.topic), via)
            };
            for to in &targets {
                for from in &sources {
                    // Only a live source feeds a reader: a dead writer's slot does not.
                    fed.insert((slot.topic.clone(), to.clone()));
                    read = true;
                    out.insert(Edge { from: from.clone(), topic: slot.topic.clone(), to: to.clone(), via });
                }
            }
        }
        if !read {
            for from in &sources {
                out.insert(Edge { from: from.clone(), topic: slot.topic.clone(), to: NOBODY.into(), via: "-" });
            }
        }
    }
    // What stays on this machine while somebody outside waits for it: an edge that carries
    // nothing, so that it is seen (`via` "kept").
    let policy = view.network.as_ref().map(|n| n.policy.clone()).unwrap_or_default();
    for r in &view.records {
        if policy.kept(r).is_none() || !view.is_alive(r.pid) {
            continue;
        }
        let (kind, writer) = match r.direction {
            Direction::Publisher => (GraphKind::Subscription, true),
            _ => (GraphKind::Publisher, false),
        };
        for e in view.outside_of(kind, &r.topic) {
            let (from, to) = if writer { (fqn(r), outside_label(e)) } else { (outside_label(e), fqn(r)) };
            out.insert(Edge { from, topic: r.topic.clone(), to, via: "kept" });
        }
    }
    // Local readers that nothing feeds.
    for r in view.records.iter().filter(|r| r.direction == Direction::Subscription) {
        if !fed.contains(&(r.topic.clone(), fqn(r))) {
            out.insert(Edge { from: NOBODY.into(), topic: r.topic.clone(), to: fqn(r), via: "-" });
        }
    }
    out.into_iter().collect()
}

/// The connections of the map of `view`, of this machine and of the others that told:
/// from, topic, to, and through what.
pub fn connections(view: &View) -> Vec<(String, String, String, String)> {
    all_edges(view).into_iter().map(|e| (e.from, e.topic, e.to, e.via.to_string())).collect()
}

fn all_edges(view: &View) -> Vec<Edge> {
    let mut all = edges(view);
    for machine in &view.machines {
        let host = machine.host.clone().unwrap_or_default();
        let named = |n: &str| if n == NOBODY { n.to_string() } else { format!("{host}:{n}") };
        all.extend(edges(machine).into_iter().map(|e| Edge { from: named(&e.from), to: named(&e.to), ..e }));
    }
    all
}

/// `crom graph`, as text or as Graphviz: this machine and those that told what they have,
/// their components named `<machine>:/<node>`.
pub fn graph(view: &View, dot: bool) -> String {
    let all = all_edges(view);
    let mut out = String::new();
    if dot {
        out.push_str("digraph crom {\n  rankdir=LR;\n  node [shape=box];\n");
        for e in &all {
            let style = match e.via {
                "-" => ", style=dashed",
                "kept" => ", style=dotted, color=orange",
                _ => "",
            };
            let _ = writeln!(
                out,
                "  {} -> {} [label={}{style}];",
                json_string(&e.from),
                json_string(&e.to),
                json_string(&format!("{} ({})", e.topic, e.via))
            );
        }
        out.push_str("}\n");
        return out;
    }
    let mut rows = vec![vec!["FROM", "TOPIC", "TO", "VIA"].into_iter().map(String::from).collect::<Vec<_>>()];
    for e in all {
        rows.push(vec![e.from, e.topic, e.to, e.via.to_string()]);
    }
    out.push_str(&table(&rows));
    out.push_str(&view.silent_lines());
    if view.outside.is_none() {
        out.push_str("(cromd is not running: connections with ROS 2 and other machines are not possible)\n");
    }
    out
}

/// `crom why <topic>`: what is going on with a topic, in plain sentences.
pub fn why(view: &View, topic: &str) -> String {
    let mut out = why_here(view, topic);
    // What the other machines that told what they have say of it, from their own side.
    for machine in &view.machines {
        let uses = machine.records.iter().any(|r| r.topic == topic);
        if uses {
            let there = why_here(machine, topic);
            out.push_str(&format!("on {}:\n  {}\n", machine.place(), there.trim_end().replace('\n', "\n  ")));
        }
    }
    out.push_str(&view.silent_lines());
    out
}

// What is going on with a topic, as the machine of a view sees it.
fn why_here(view: &View, topic: &str) -> String {
    let records: Vec<&EndpointRecord> = view.records.iter().filter(|r| r.topic == topic).collect();
    let slots: Vec<&LocalSlot> = view.slots.iter().filter(|s| s.topic == topic).collect();
    let outside_pubs = view.outside_of(GraphKind::Publisher, topic);
    let outside_subs = view.outside_of(GraphKind::Subscription, topic);
    let mut problems: Vec<String> = Vec::new();
    let mut facts: Vec<String> = Vec::new();

    if records.is_empty() && outside_pubs.is_empty() && outside_subs.is_empty() {
        let hint = match (&view.outside, &view.network) {
            (None, _) => " (cromd is not running, so nothing outside this machine is visible)".to_string(),
            (Some(_), Some(n)) if !n.reached => format!(" ({})", unreached(n)),
            (Some(_), Some(n)) if !n.security.starts_with("off") => {
                " (security is on: ROS 2 nodes without its certificates cannot join, and are not seen; \
                 crom security says how they join)"
                    .to_string()
            }
            _ => String::new(),
        };
        return format!("{topic}: nobody declares this topic{hint}\n");
    }
    let mut types: BTreeSet<&str> = records.iter().map(|r| r.ros_type.as_str()).collect();
    types.extend(outside_pubs.iter().chain(&outside_subs).map(|e| e.ros_type.as_str()));
    if types.len() > 1 {
        problems.push(format!(
            "its endpoints do not agree on the type: {}",
            types.iter().copied().collect::<Vec<_>>().join(", ")
        ));
    } else if let Some(t) = types.iter().next() {
        facts.push(format!("type {t}"));
    }

    let readers: Vec<&&EndpointRecord> = records.iter().filter(|r| r.direction == Direction::Subscription).collect();
    let live: Vec<&&LocalSlot> = slots.iter().filter(|s| s.info.writer_alive).collect();
    for slot in &slots {
        let who = view.writer_node(slot);
        let age = if slot.info.write_time == 0 {
            "0 ms".to_string()
        } else {
            human_seconds(view.mono_ns.saturating_sub(slot.info.write_time) as f64 / 1e9)
        };
        if !slot.info.writer_alive {
            let last = if slot.info.gone() {
                "what it wrote went with it (sealed memory)".to_string()
            } else if slot.info.seq == 0 {
                "it never published".to_string()
            } else {
                format!("its last value is {age} old")
            };
            problems.push(format!("writer {who} (pid {}) is gone; {last}", slot.info.writer_pid));
            continue;
        }
        if slot.info.seq == 0 {
            problems.push(format!("writer {who} is alive but has not published anything"));
        } else {
            facts.push(format!(
                "writer {who}: {} publications, the last one {age} ago, {}",
                slot.info.seq,
                human_bytes(slot.info.len)
            ));
        }
        let taken = slot.info.readers.len();
        if slot.info.max_readers > 0 && taken as u32 >= slot.info.max_readers {
            problems.push(format!(
                "writer {who} has no reader places left ({taken} of {}): another reader cannot connect",
                slot.info.max_readers
            ));
        }
        for reader in &slot.info.readers {
            let names = view.reader_nodes(reader.pid, topic);
            let name = if names.is_empty() { format!("pid {}", reader.pid) } else { names.join(", ") };
            if !reader.alive {
                problems.push(format!("a dead reader ({name}) still holds a place of writer {who}"));
                continue;
            }
            let behind = slot.info.seq.saturating_sub(reader.read_seq);
            if behind > 1 {
                problems.push(format!("reader {name} is {behind} samples behind writer {who}"));
            }
            if reader.rejected > 0 {
                problems.push(format!(
                    "reader {name} refused {} message(s) of writer {who}: their check did not match (integrity)",
                    reader.rejected
                ));
            }
        }
    }
    if live.is_empty() && outside_pubs.is_empty() {
        let waiting = if readers.is_empty() { String::new() } else { format!("; {} reader(s) wait", readers.len()) };
        problems.push(format!("nobody is writing it{waiting}"));
    }
    if !outside_pubs.is_empty() {
        let names: Vec<String> = outside_pubs.iter().map(|e| outside_label(e)).collect();
        facts.push(format!("written outside this machine by {}", names.join(", ")));
        if !readers.is_empty() && !slots.iter().any(|s| is_gateway(&s.writer)) {
            problems.push("it has publishers outside, but none of their data has arrived here yet".to_string());
            // Machines that may not publish it: what they write does not enter.
            let barred: Vec<String> = view
                .access
                .iter()
                .filter_map(|l| {
                    let (machine, list) = l.split_once(" publish ")?;
                    let names: Vec<&str> = list.split(", ").filter(|n| *n != "nothing").collect();
                    let allowed =
                        names.iter().any(|p| crom_core::policy::matches(p, crom_core::policy::policy_name(topic)));
                    (!allowed).then(|| format!("{machine} (it may publish only {list})"))
                })
                .collect();
            if !barred.is_empty() {
                problems.push(format!(
                    "the access rules of this system do not let it in from {}: a node there is seen, its data is not",
                    barred.join(", ")
                ));
            }
        }
    }
    if readers.is_empty() && outside_subs.is_empty() {
        facts.push("nobody reads it".to_string());
    } else {
        let mut names: Vec<String> = readers.iter().map(|r| fqn(r)).collect();
        names.extend(outside_subs.iter().map(|e| outside_label(e)));
        facts.push(format!("read by {}", names.join(", ")));
    }
    if view.outside.is_none() {
        problems.push(
            "cromd is not running: ROS 2 nodes and other machines neither see this topic nor reach it".to_string(),
        );
    } else if let Some(n) = view.network.as_ref().filter(|n| !n.reached) {
        problems.push(unreached(n));
    }

    kept_here(view, &records, &outside_pubs, &outside_subs, &mut problems, &mut facts);

    let mut out = format!("{topic}: {}\n", if problems.is_empty() { "nothing wrong found" } else { "problems found" });
    for p in &problems {
        let _ = writeln!(out, "  ! {p}");
    }
    for f in &facts {
        let _ = writeln!(out, "  - {f}");
    }
    out
}

// What of the topic stays on this machine, and why: declared local, or the network policy.
// A problem when somebody outside is waiting for it.
fn kept_here(
    view: &View,
    records: &[&EndpointRecord],
    outside_pubs: &[&GraphEntry],
    outside_subs: &[&GraphEntry],
    problems: &mut Vec<String>,
    facts: &mut Vec<String>,
) {
    use crom_core::policy::Kept;
    let policy = view.network.as_ref().map(|n| n.policy.clone()).unwrap_or_default();
    let list = |l: &Option<Vec<String>>| l.as_ref().map_or(String::new(), |l| l.join(", "));
    let why = |kept: Kept| match kept {
        Kept::Local => "declared local by its component".to_string(),
        Kept::NotExported => format!("this machine exports only {}", list(&policy.export)),
        Kept::NotImported => format!("this machine imports only {}", list(&policy.import)),
    };
    let (mut writers_kept, mut readers_kept) = (0, 0);
    for r in records {
        let Some(kept) = policy.kept(r) else { continue };
        if r.direction == Direction::Publisher {
            writers_kept += 1;
            facts.push(format!("writer {}: not sent outside, {}", fqn(r), why(kept)));
        } else {
            readers_kept += 1;
            facts.push(format!("reader {}: not fed from outside, {}", fqn(r), why(kept)));
        }
    }
    let writers_here = records.iter().filter(|r| r.direction == Direction::Publisher).count();
    let readers_here = records.iter().filter(|r| r.direction == Direction::Subscription).count();
    if !outside_subs.is_empty() && writers_here > 0 && writers_kept == writers_here {
        let names: Vec<String> = outside_subs.iter().map(|e| outside_label(e)).collect();
        problems.push(format!("read outside by {}, but nothing written here leaves this machine", names.join(", ")));
    }
    if !outside_pubs.is_empty() && readers_here > 0 && readers_kept == readers_here {
        let names: Vec<String> = outside_pubs.iter().map(|e| outside_label(e)).collect();
        problems.push(format!("written outside by {}, but no reader here takes it from outside", names.join(", ")));
    }
}

// What it means that cromd does not reach the router, and what to look at.
fn unreached(n: &crate::security::DaemonNetwork) -> String {
    let why = if n.security.starts_with("off") {
        "is it running? if it was started secured, cromd needs crom security enable".to_string()
    } else {
        format!("security is {}: the router has to be started with it too (crom security says how)", n.security)
    };
    format!("cromd does not reach the router ({}): ROS 2 nodes and other machines are out of reach; {why}", n.at)
}

fn names_with_types(found: BTreeMap<String, BTreeSet<String>>, with_types: bool) -> String {
    let mut out = String::new();
    for (name, types) in found {
        if with_types {
            let _ = writeln!(out, "{name} [{}]", types.into_iter().collect::<Vec<_>>().join(", "));
        } else {
            let _ = writeln!(out, "{name}");
        }
    }
    out
}

// Services that make up an action, and other hidden ones, have a name part starting with '_'.
pub(crate) fn hidden(name: &str) -> bool {
    name.split('/').any(|part| part.starts_with('_'))
}

/// `crom service list`: services served by the components of this machine, by ROS 2
/// nodes and by other machines.
pub fn service_list(view: &View, with_types: bool) -> String {
    let mut found: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    let local = view.services.iter().filter(|r| r.direction == Direction::ServiceServer && view.is_alive(r.pid));
    for r in local.filter(|r| !hidden(&r.topic)) {
        found.entry(r.topic.clone()).or_default().insert(r.ros_type.clone());
    }
    for e in view.outside_entries().iter().filter(|e| e.kind == GraphKind::ServiceServer && !hidden(&e.name)) {
        found.entry(e.name.clone()).or_default().insert(e.ros_type.clone());
    }
    names_with_types(found, with_types)
}

/// `crom action list`: actions served by the components of this machine, by ROS 2 nodes
/// and by other machines.
pub fn action_list(view: &View, with_types: bool) -> String {
    let mut found: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    // An action server serves `<action>/_action/send_goal` with type `<pkg>/action/<Name>_SendGoal`.
    let local = view.services.iter().filter(|r| r.direction == Direction::ServiceServer && view.is_alive(r.pid));
    let outside = view.outside_entries().iter().filter(|e| e.kind == GraphKind::ServiceServer);
    let servers = local.map(|r| (&r.topic, &r.ros_type)).chain(outside.map(|e| (&e.name, &e.ros_type)));
    for (name, ros_type) in servers {
        let Some(action) = name.strip_suffix("/_action/send_goal") else { continue };
        let ros_type = ros_type.strip_suffix("_SendGoal").unwrap_or(ros_type).replacen("/srv/", "/action/", 1);
        found.entry(action.to_string()).or_default().insert(ros_type);
    }
    names_with_types(found, with_types)
}

/// Nodes outside this machine, for `crom node list`.
pub fn outside_nodes(view: &View) -> BTreeSet<String> {
    view.outside_entries().iter().map(|e| e.node.clone()).collect()
}

/// Topics outside this machine with their types, for `crom topic list`.
pub fn outside_topics(view: &View) -> BTreeMap<String, BTreeSet<String>> {
    let mut found: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    for e in view.outside_entries() {
        if matches!(e.kind, GraphKind::Publisher | GraphKind::Subscription) {
            found.entry(e.name.clone()).or_default().insert(e.ros_type.clone());
        }
    }
    found
}

/// `crom lifecycle list`: every local component that runs cycles, and its state.
pub fn lifecycle_list(view: &View) -> String {
    let mut rows = vec![vec!["COMPONENT".to_string(), "PID".to_string(), "STATE".to_string()]];
    for info in &view.cycles {
        let state = crom::State::from_code(info.status.lifecycle).map_or("unknown", crom::State::name);
        rows.push(vec![info.name.clone(), info.pid.to_string(), state.to_string()]);
    }
    rows[1..].sort();
    table(&rows)
}

/// The state of the life cycle of component `node`, as text; an error if it does not
/// run cycles or several processes have that name.
pub fn lifecycle_get(view: &View, node: &str) -> Result<String, String> {
    let found: Vec<&StatusInfo> = view.cycles.iter().filter(|info| info.name == node).collect();
    match found.as_slice() {
        [] => Err(format!("no local component called '{node}' is running cycles")),
        [one] => Ok(crom::State::from_code(one.status.lifecycle).map_or("unknown", crom::State::name).to_string()),
        many => Err(format!(
            "{} processes have a component called '{node}': {}",
            many.len(),
            many.iter().map(|i| i.pid.to_string()).collect::<Vec<_>>().join(", ")
        )),
    }
}
