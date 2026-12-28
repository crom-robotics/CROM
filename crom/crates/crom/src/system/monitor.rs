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

use crate::names::node_fqn;
use crate::picture::{CycleStatus, SlotInfo, StatusInfo, CYCLE_HELD, CYCLE_SERVING, CYCLE_STOPPED, CYCLE_WITHHELD};
use crate::system::json::Value;
use crate::Domain;
use crom_core::endpoint::{Direction, EndpointRecord};
use crom_core::graph::{GraphEntry, GraphKind, GraphSnapshot};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

/// Writer id of the daemon in the topics it brings in from outside.
pub use crom_core::endpoint::is_gateway;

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
    pub network: Option<crate::daemon_state::NetworkStatus>,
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
    pub silent: Vec<crate::remote::Silent>,
    /// When it is another machine that stopped answering: why (what it shows is what it
    /// said last).
    pub no_answer: Option<String>,
}

/// Machines that told nothing, as JSON.
pub fn silent_json(silent: &[crate::remote::Silent]) -> Value {
    Value::List(
        silent
            .iter()
            .map(|s| {
                Value::obj(vec![
                    ("host", Value::Str(s.host.clone())),
                    ("gone_for", s.gone_for.map_or(Value::Null, |d| Value::Num(d.as_secs_f64()))),
                    ("why", Value::Str(s.why())),
                ])
            })
            .collect(),
    )
}

/// The full name of the component of a record.
pub fn fqn(r: &EndpointRecord) -> String {
    node_fqn(&r.namespace, &r.node).unwrap_or_else(|_| r.node.clone())
}

/// How an outside entity is told apart from the local ones.
pub fn origin(e: &GraphEntry) -> String {
    if e.is_crom() {
        format!("crom@{}", e.host)
    } else {
        "ros2".to_string()
    }
}

impl View {
    /// Reads the state of the domain.
    pub fn take(domain: &Domain) -> Result<Self, String> {
        View::read(domain, &mut crate::picture::Reader::new(domain))
    }

    /// The same, with the reader of a watch that looks again and again (D-158).
    pub fn read(domain: &Domain, reader: &mut crate::picture::Reader) -> Result<Self, String> {
        let p = reader.take("local")?;
        let base = domain.shm_dir();
        // A snapshot whose daemon is gone describes the past.
        let outside = GraphSnapshot::read(base).ok().flatten().filter(|g| crom_shm::pid_runs(g.daemon_pid));
        let slot = |s: crate::picture::PictureSlot| LocalSlot { topic: s.topic, writer: s.writer, info: s.info };
        let (records, services, cycles) = (p.records, p.services, p.cycles);
        let slots: Vec<LocalSlot> = p.slots.into_iter().map(slot).collect();
        let service_slots: Vec<LocalSlot> = p.service_slots.into_iter().map(slot).collect();
        let network = outside.as_ref().and_then(|_| crate::daemon_state::NetworkStatus::read(domain));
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
        View::read_all(domain, &mut crate::picture::Reader::new(domain))
    }

    /// The same, with the reader of a watch (D-158).
    pub fn read_all(domain: &Domain, reader: &mut crate::picture::Reader) -> Result<Self, String> {
        let mut view = View::read(domain, reader)?;
        if view.outside.is_some() {
            view.set_machines(crate::remote::pictures(domain));
        }
        Ok(view)
    }

    /// Puts in what the other machines told.
    pub fn set_machines(&mut self, told: crate::remote::Machines) {
        self.machines = told.pictures.into_iter().map(View::of_picture).collect();
        self.machines.sort_by(|a, b| a.host.cmp(&b.host));
        self.silent = told.silent;
    }

    /// One line per machine that told nothing, and why.
    pub fn silent_lines(&self) -> String {
        self.silent.iter().map(|s| format!("crom@{}: no answer ({})\n", s.host, s.why())).collect()
    }

    /// The machines that told nothing, as JSON.
    pub fn silent_json(&self) -> Value {
        silent_json(&self.silent)
    }

    /// Another machine, from what its daemon told.
    pub fn of_picture(p: crate::picture::Picture) -> View {
        let slot = |s: crate::picture::PictureSlot| LocalSlot { topic: s.topic, writer: s.writer, info: s.info };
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
            None => crom_shm::pid_runs(pid),
        }
    }

    /// How it names its machine in a table: `local`, or `crom@<host>`.
    pub fn place(&self) -> String {
        self.host.as_ref().map_or("local".to_string(), |h| format!("crom@{h}"))
    }

    /// What the daemon sees outside this machine.
    pub fn outside_entries(&self) -> &[GraphEntry] {
        self.outside.as_ref().map_or(&[], |g| g.entries.as_slice())
    }

    /// The process of the daemon that saw outside, if one did.
    pub fn daemon_pid(&self) -> Option<u32> {
        self.outside.as_ref().map(|g| g.daemon_pid)
    }

    /// The component that writes a slot.
    pub fn writer_node(&self, slot: &LocalSlot) -> String {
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

    // Who of process `pid` reads the hidden topic `topic` of a service: its servers read the
    // requests, its clients their replies.
    fn service_readers(&self, pid: u32, topic: &str) -> Vec<String> {
        let Some((service, part)) = crom_core::endpoint::service_part(topic) else { return Vec::new() };
        let reads = match part {
            crom_core::endpoint::ServicePart::Requests => Direction::ServiceServer,
            crom_core::endpoint::ServicePart::Replies => Direction::ServiceClient,
        };
        let nodes: BTreeSet<String> = self
            .services
            .iter()
            .filter(|r| r.direction == reads && r.pid == pid && r.topic == service)
            .map(fqn)
            .collect();
        nodes.into_iter().collect()
    }

    /// What is outside of one kind on `topic`.
    pub fn outside_of(&self, kind: GraphKind, topic: &str) -> Vec<&GraphEntry> {
        self.outside_entries().iter().filter(|e| e.kind == kind && e.name == topic).collect()
    }
}

fn json_string(text: &str) -> String {
    crate::system::json::quoted(text)
}

/// Rows as a table with aligned columns; the first row is the header.
pub fn table(rows: &[Vec<String>]) -> String {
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
    /// Times its reads had to look again because a publication came in between (Aud-1);
    /// counted by process and topic, so components of one process reading one topic share it.
    pub retries: u64,
    /// Messages it lost: overwritten in their writers' histories before it read them (D-171,
    /// rule 2), its requests as a server and its answers as a client too; counted by process
    /// and topic, as the retries.
    pub lost: u64,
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
    /// What the cycles are in their process (`chain rt`, `drives the life cycle`); empty if
    /// nothing particular.
    pub role: String,
}

impl CycleRow {
    /// The row of a cycle in `status`, seen at `now_mono_ns`.
    pub fn new(status: CycleStatus, now_mono_ns: u64) -> Self {
        // Three periods and at least a second without news.
        let patience = status.period_ns.saturating_mul(3).max(1_000_000_000);
        let quiet = now_mono_ns.saturating_sub(status.updated_mono_ns);
        // Only a component that is working can be stuck in a step.
        let working = matches!(crate::State::from_code(status.lifecycle), Some(crate::State::Active) | None);
        CycleRow {
            status,
            // A thread that serves events from outside CROM has no cycles to be late in.
            stalled: working && !matches!(status.state, CYCLE_STOPPED | CYCLE_SERVING) && quiet > patience,
            cause: String::new(),
            role: String::new(),
        }
    }

    /// With why it stopped or was held.
    pub fn with_cause(mut self, cause: &str) -> Self {
        self.cause = cause.to_string();
        self
    }

    /// With its role in its process (a chain, an activity).
    pub fn with_role(mut self, role: &str) -> Self {
        self.role = role.to_string();
        self
    }

    /// The state of its life cycle, if it is one of the known ones.
    pub fn lifecycle(&self) -> Option<crate::State> {
        crate::State::from_code(self.status.lifecycle)
    }

    /// `running`, `held` (a contract broke: waiting for fresh data), `withheld` (given to the
    /// life cycle, D-182), `stopped`, `serving` (events from outside CROM, D-178) or
    /// `stalled`; or, for a
    /// component that is not active, the state of its life cycle.
    pub fn state(&self) -> &'static str {
        match self.lifecycle() {
            Some(crate::State::Active) | None => {}
            Some(other) => return other.name(),
        }
        match self.status.state {
            _ if self.stalled => "stalled",
            CYCLE_HELD => "held",
            CYCLE_WITHHELD => "withheld",
            CYCLE_STOPPED => "stopped",
            CYCLE_SERVING => "serving",
            _ => "running",
        }
    }

    /// The row, as `crom ps` says it.
    pub fn text(&self) -> String {
        let s = &self.status;
        let hz = if s.period_ns == 0 { 0.0 } else { 1e9 / s.period_ns as f64 };
        let rate = if hz >= 10.0 { format!("{hz:.0} Hz") } else { format!("{hz:.1} Hz") };
        // Under real-time scheduling, with its priority.
        let rt = if s.rt_priority > 0 { format!(" rt{}", s.rt_priority) } else { String::new() };
        // Taken out of work by a reaction: why, first.
        let cause = if self.cause.is_empty() { String::new() } else { format!(" ({})", self.cause) };
        // No cycles to count: what it is says enough.
        if s.state == CYCLE_SERVING && self.lifecycle().is_none() {
            return format!("serving: events, no schedule [{}]", self.role);
        }
        format!(
            "{}{cause}{rt}: {rate}, {} steps, {} held, {} withheld, {} late, {} skipped, step {} (max {})",
            self.state(),
            s.steps,
            s.held,
            s.withheld,
            s.deadline_misses,
            s.skipped,
            human_short(s.last_step_ns),
            human_short(s.max_step_ns)
        ) + &locks_text(s)
            + &allocations_text(s)
            + &console_text(s)
            + &if self.role.is_empty() { String::new() } else { format!(" [{}]", self.role) }
    }
}

// What guarded states (D-98) did to the steps; nothing for cycles that use none.
fn locks_text(s: &CycleStatus) -> String {
    if s.lock_waits == 0 && s.lock_max_hold_ns == 0 {
        return String::new();
    }
    format!(
        ", guarded: {} waits (max {}), held max {}",
        s.lock_waits,
        human_short(s.lock_max_wait_ns),
        human_short(s.lock_max_hold_ns)
    )
}

// What real-time steps allocated (Aud-4), where the process watches it.
fn allocations_text(s: &CycleStatus) -> String {
    if s.watched == 1 {
        format!(", allocated in steps: {}", s.allocations)
    } else {
        String::new()
    }
}

// Console lines its process lost, the queue full (D-186); nothing when none.
fn console_text(s: &CycleStatus) -> String {
    if s.console_lost == 0 {
        String::new()
    } else {
        format!(", console lines lost: {}", s.console_lost)
    }
}

// A short time, from nanoseconds.
fn human_short(ns: u64) -> String {
    crom_core::units::human_duration(std::time::Duration::from_nanos(ns))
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
            retries: 0,
            lost: 0,
            cycle: None,
        });
        match r.direction {
            Direction::Publisher => row.outputs += 1,
            Direction::Subscription => row.inputs += 1,
            Direction::ServiceServer => row.services += 1,
            Direction::ServiceClient => {}
        }
    }
    for slot in &view.slots {
        for reader in slot.info.readers.iter().filter(|r| r.retries > 0 || r.lost > 0) {
            for node in view.reader_nodes(reader.pid, &slot.topic) {
                if let Some(row) = local.get_mut(&(node, reader.pid)) {
                    row.retries += reader.retries;
                    row.lost += reader.lost;
                }
            }
        }
    }
    // What servers and clients lost of their requests and answers (D-171).
    for slot in &view.service_slots {
        for reader in slot.info.readers.iter().filter(|r| r.lost > 0) {
            for node in view.service_readers(reader.pid, &slot.topic) {
                if let Some(row) = local.get_mut(&(node, reader.pid)) {
                    row.lost += reader.lost;
                }
            }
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
            retries: 0,
            lost: 0,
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
            retries: 0,
            lost: 0,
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
    let mut rows =
        vec![vec!["COMPONENT", "WHERE", "PID", "STATE", "IN", "OUT", "SRV", "RETRY", "LOST", "BUSY", "CYCLE"]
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
            n.retries.to_string(),
            n.lost.to_string(),
            // Real-time reads overtaken at every try (D-177): only cycles read in real time.
            n.cycle.as_ref().map_or("-".into(), |c| c.status.busy.to_string()),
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
    let maybe = |v: Option<u32>| v.map_or(Value::Null, |n| Value::Int(i64::from(n)));
    let count = |n: usize| Value::Int(i64::try_from(n).unwrap_or(i64::MAX));
    let items = nodes(view)
        .iter()
        .map(|n| {
            Value::obj(vec![
                ("node", Value::Str(n.node.clone())),
                ("where", Value::Str(n.place.clone())),
                ("pid", maybe(n.pid)),
                ("alive", Value::Bool(n.alive)),
                ("inputs", count(n.inputs)),
                ("outputs", count(n.outputs)),
                ("services", count(n.services)),
                ("retries", Value::Int(i64::try_from(n.retries).unwrap_or(i64::MAX))),
                ("lost", Value::Int(i64::try_from(n.lost).unwrap_or(i64::MAX))),
                ("cycle", n.cycle.as_ref().map_or(Value::Null, cycle_json)),
            ])
        })
        .collect();
    let answer = Value::answer(vec![
        ("daemon", Value::Bool(view.outside.is_some())),
        ("nodes", Value::List(items)),
        ("silent", view.silent_json()),
    ]);
    crate::system::shape::say(&crate::system::shape::PS, &answer)
}

// The cause of the worst late real-time cycle last said (D-184), as `--json` names it.
fn late_cause_name(cause: u64) -> &'static str {
    match cause {
        crom_shm::LATE_PREEMPTED => "preempted",
        crom_shm::LATE_OWN_WORK => "own work",
        crom_shm::LATE_WOKEN_LATE => "woken late",
        _ => "",
    }
}

fn cycle_json(c: &CycleRow) -> Value {
    let s = &c.status;
    let seconds = |ns: u64| Value::Num(ns as f64 / 1e9);
    let int = |n: u64| Value::Int(i64::try_from(n).unwrap_or(i64::MAX));
    let text = |t: &str| if t.is_empty() { Value::Null } else { Value::Str(t.to_string()) };
    Value::obj(vec![
        ("state", Value::Str(c.state().to_string())),
        ("lifecycle", c.lifecycle().map_or(Value::Null, |l| Value::Str(l.name().to_string()))),
        ("rt_priority", if s.rt_priority > 0 { int(s.rt_priority) } else { Value::Null }),
        ("period", seconds(s.period_ns)),
        ("deadline", seconds(s.deadline_ns)),
        ("cycle", int(s.cycle)),
        ("steps", int(s.steps)),
        ("held", int(s.held)),
        ("withheld", int(s.withheld)),
        ("late_cause", text(late_cause_name(s.late_cause))),
        ("late_cause_s", seconds(s.late_cause_ns)),
        ("deadline_misses", int(s.deadline_misses)),
        ("skipped", int(s.skipped)),
        ("last_step", seconds(s.last_step_ns)),
        ("max_step", seconds(s.max_step_ns)),
        ("last_late", seconds(s.last_late_ns)),
        ("max_late", seconds(s.max_late_ns)),
        ("lock_waits", int(s.lock_waits)),
        ("lock_max_wait", seconds(s.lock_max_wait_ns)),
        ("lock_max_hold", seconds(s.lock_max_hold_ns)),
        // Only where the process watches them (Aud-4): otherwise not known, not 0.
        ("allocations", if s.watched == 1 { int(s.allocations) } else { Value::Null }),
        ("lost", int(s.lost)),
        ("busy", int(s.busy)),
        ("console_lost", int(s.console_lost)),
        ("cause", text(&c.cause)),
        ("role", text(&c.role)),
    ])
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

        // The one measure of a topic (D-123), with the rate between the two views.
        let now_pairs: Vec<(&str, &SlotInfo)> = slots.iter().map(|s| (s.writer.as_str(), &s.info)).collect();
        let before_pairs: Option<Vec<(&str, &SlotInfo)>> =
            before.map(|b| b.slots.iter().filter(|x| x.topic == topic).map(|x| (x.writer.as_str(), &x.info)).collect());
        let m = crate::observe::measure(
            &now_pairs,
            now.mono_ns,
            before.and_then(|b| before_pairs.as_deref().map(|p| (p, b.mono_ns))),
        );
        rows.push(TopicRow {
            topic: topic.to_string(),
            ros_type: types.into_iter().collect::<Vec<_>>().join(", "),
            writers: m.writers,
            outside_writers: outside_pubs.len(),
            readers: records.iter().filter(|r| r.direction == Direction::Subscription).count(),
            outside_readers: outside_subs.len(),
            hz: m.hz,
            age_s: m.age.map(|a| a.as_secs_f64()),
            size: m.size,
            memory: m.memory,
            lag: m.lag,
        });
    }
    rows
}

fn human_bytes(bytes: usize) -> String {
    crom_core::units::human_bytes(bytes as u64)
}

fn human_seconds(seconds: f64) -> String {
    crom_core::units::human_duration(
        std::time::Duration::try_from_secs_f64(seconds.max(0.0)).unwrap_or(std::time::Duration::MAX),
    )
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

// The topics of the machine of a view, as `crom top --json` says them.
fn topics_json(before: Option<&View>, now: &View) -> Value {
    let count = |n: usize| Value::Int(i64::try_from(n).unwrap_or(i64::MAX));
    let number = |v: Option<f64>| v.map_or(Value::Null, Value::Num);
    Value::List(
        topics(before, now)
            .iter()
            .map(|t| {
                Value::obj(vec![
                    ("topic", Value::Str(t.topic.clone())),
                    ("type", Value::Str(t.ros_type.clone())),
                    ("writers", count(t.writers)),
                    ("outside_writers", count(t.outside_writers)),
                    ("readers", count(t.readers)),
                    ("outside_readers", count(t.outside_readers)),
                    ("hz", number(t.hz)),
                    ("age_s", number(t.age_s)),
                    ("size", t.size.map_or(Value::Null, count)),
                    ("memory", count(t.memory)),
                    ("lag", t.lag.map_or(Value::Null, |l| Value::Int(i64::try_from(l).unwrap_or(i64::MAX)))),
                ])
            })
            .collect(),
    )
}

/// `crom top --json`: what the text says, the other machines that told theirs too.
pub fn top_json(before: Option<&View>, now: &View) -> String {
    let machines = now
        .machines
        .iter()
        .map(|machine| {
            let was = before.and_then(|b| b.machines.iter().find(|m| m.host == machine.host));
            Value::obj(vec![("machine", Value::Str(machine.place())), ("topics", topics_json(was, machine))])
        })
        .collect();
    let answer = Value::answer(vec![
        ("daemon", Value::Bool(now.outside.is_some())),
        ("topics", topics_json(before, now)),
        ("machines", Value::List(machines)),
        ("silent", now.silent_json()),
    ]);
    crate::system::shape::say(&crate::system::shape::TOP, &answer)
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

/// What an edge without a component at one end says there.
pub const NOBODY: &str = "(nobody)";

/// How an entity outside is named in the graph.
pub fn outside_label(e: &GraphEntry) -> String {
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

// How long what comes from outside may be silent, with nobody outside publishing it, before
// `why` says it stopped.
const SILENT_OUTSIDE_NS: u64 = 5_000_000_000;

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
            // What came from outside, read here, whose publisher is no longer seen: it stopped,
            // and nothing will come until the link to it is back.
            let silent_ns = view.mono_ns.saturating_sub(slot.info.write_time);
            if is_gateway(&slot.writer)
                && outside_pubs.is_empty()
                && !readers.is_empty()
                && silent_ns > SILENT_OUTSIDE_NS
            {
                problems.push(format!(
                    "what comes from outside stopped {age} ago, and no publisher of it is seen outside now: \
                     its node left, or the link to it was lost"
                ));
            }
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
            if reader.lost > 0 {
                problems.push(format!(
                    "reader {name} lost {} message(s) of writer {who}: overwritten in its history before they were read",
                    reader.lost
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
fn unreached(n: &crate::daemon_state::NetworkStatus) -> String {
    let why = if n.security.starts_with("off") {
        "is it running? if it was started secured, cromd needs crom security enable".to_string()
    } else {
        format!("security is {}: the router has to be started with it too (crom security says how)", n.security)
    };
    format!("cromd does not reach the router ({}): ROS 2 nodes and other machines are out of reach; {why}", n.at)
}

/// Parts of services and actions, and hidden names: lists leave them out (`names::kind_of`).
pub fn hidden(name: &str) -> bool {
    !crate::names::kind_of(name).listed()
}

/// `crom service list`: services served by the components of this machine, by ROS 2
/// nodes and by other machines (the text of [`crate::system::answers::ServedList`]).
pub fn service_list(view: &View, with_types: bool) -> String {
    use crate::system::answers::Answer as _;
    crate::system::answers::ServedList::services_of(view, with_types).text()
}

/// `crom action list`: actions served by the components of this machine, by ROS 2 nodes
/// and by other machines (the text of [`crate::system::answers::ServedList`]).
pub fn action_list(view: &View, with_types: bool) -> String {
    use crate::system::answers::Answer as _;
    crate::system::answers::ServedList::actions_of(view, with_types).text()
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
    use crate::system::answers::Answer as _;
    crate::system::answers::LifecycleList::of(view).text()
}

/// Where a component that runs cycles is (`local`, or `crom@<host>`), and its status:
/// those of this machine and those of every machine that told what it has (D-95).
pub fn cycles_everywhere(view: &View) -> Vec<(String, &StatusInfo)> {
    let here = view.cycles.iter().map(|info| (view.place(), info));
    let there = view.machines.iter().flat_map(|m| m.cycles.iter().map(move |info| (m.place(), info)));
    here.chain(there).collect()
}

/// The state of the life cycle of component `asked` (`/node`, or `machine:/node` for one of
/// another machine), as text, and where it runs; an error if no component of that name runs
/// cycles, or several do and the machine was not said.
pub fn lifecycle_where(view: &View, asked: &str) -> Result<(String, String), String> {
    let (machine, node) = match asked.split_once(':') {
        Some((m, n)) => (Some(m), n),
        None => (None, asked),
    };
    let node = crate::names::resolve("/", "crom", node).map_err(|e| e.to_string())?;
    let on = |place: &str| machine.map_or(true, |m| place == m || place == format!("crom@{m}"));
    let found: Vec<(String, &StatusInfo)> =
        cycles_everywhere(view).into_iter().filter(|(place, info)| info.name == node && on(place)).collect();
    let state = |info: &StatusInfo| {
        crate::State::from_code(info.status.lifecycle).map_or("unknown", crate::State::name).to_string()
    };
    match found.as_slice() {
        [] => Err(match machine {
            Some(m) => format!("no component called '{node}' runs cycles on {m}"),
            None if view.outside.is_none() => {
                format!("no component called '{node}' runs cycles here (and no cromd looks at other machines)")
            }
            None => format!("no component called '{node}' runs cycles here or on the machines that answered"),
        }),
        [(place, info)] => Ok((state(info), place.clone())),
        many => Err(format!(
            "{} components called '{node}' run cycles ({}): say which, as machine:{node}",
            many.len(),
            many.iter().map(|(place, i)| format!("{place} pid {}", i.pid)).collect::<Vec<_>>().join(", ")
        )),
    }
}

/// The state of the life cycle of component `asked` (see [`lifecycle_where`]), as text.
pub fn lifecycle_get(view: &View, asked: &str) -> Result<String, String> {
    lifecycle_where(view, asked).map(|(state, _)| state)
}
