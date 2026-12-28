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

//! `--crom-describe` (D-12): a program says what it declares, as YAML, without running.
//!
//! With `CROM_DESCRIBE` set (to `1`, or to a file to write) or `--crom-describe` on its
//! command line, a program runs as far as its cycles: its components join a domain of
//! their own (nothing of the real one is touched, no daemon starts) and say what they
//! connect. When its cycles start, none of them runs: once every cycle created has
//! started and nothing was declared for half a second, the declarations of the process
//! are written and it ends at once, without running its exit code. In every language:
//! they all start their cycles here.

use crate::contract::{ExecutionContract, Lock};
use crate::param::ParamShared;
use crate::{Domain, Error, ParamValue};
use crom_core::endpoint::{is_internal, scan, Direction, EndpointRecord};
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::PathBuf;
use std::sync::{Mutex, OnceLock, Weak};
use std::time::{Duration, Instant};

/// The variable that asks for the description: `1` writes it on stdout, a path writes it
/// to that file, a path ending in `/` to `<pid>.yaml` in that directory (several
/// processes of one command, as a launch file starts them).
pub const VARIABLE: &str = "CROM_DESCRIBE";
/// The same, on the command line.
pub const FLAG: &str = "--crom-describe";
/// Version of what is written, under `crom__describe`. Version 2 writes each cycle as its
/// execution contract (D-167); version 3 adds what the transitions of a component hold in
/// the thread that drives its life cycle (`transitions:`, 8.9); versions 1 and 2 are still
/// read.
pub const VERSION: u32 = 3;
/// How long nothing has to be declared, once a cycle started, before writing.
const QUIET: Duration = Duration::from_millis(500);
/// The same while no cycle started: a program that makes its cycles after a long start,
/// or that has a loop of its own.
const QUIET_WITHOUT_CYCLES: Duration = Duration::from_secs(3);

// Where the description goes, if it was asked for.
#[derive(Debug, Clone, PartialEq, Eq)]
enum Target {
    Stdout,
    File(PathBuf),
    Dir(PathBuf),
}

fn target_of(variable: Option<&str>, arguments: &[String]) -> Option<Target> {
    match variable.map(str::trim) {
        Some("" | "0") | None => arguments.iter().any(|a| a == FLAG).then_some(Target::Stdout),
        Some("1") => Some(Target::Stdout),
        Some(path) if path.ends_with('/') => Some(Target::Dir(PathBuf::from(path))),
        Some(path) => Some(Target::File(PathBuf::from(path))),
    }
}

fn target() -> Option<&'static Target> {
    static TARGET: OnceLock<Option<Target>> = OnceLock::new();
    TARGET
        .get_or_init(|| {
            let variable = std::env::var(VARIABLE).ok();
            let arguments: Vec<String> = std::env::args_os().map(|a| a.to_string_lossy().into_owned()).collect();
            target_of(variable.as_deref(), &arguments)
        })
        .as_ref()
}

/// Whether this process only describes itself.
pub fn requested() -> bool {
    target().is_some()
}

struct Component {
    fqn: String,
    params: Weak<ParamShared>,
}

struct CycleEntry {
    // What it asks of its execution (D-167), as the cycle has it now.
    contract: ExecutionContract,
    // It started; or it starts when another cycle does (a stage of a sequence).
    started: bool,
    led: bool,
    // It only drives the life cycle of its component: not said.
    driver: bool,
}

// What an output takes in the store: now, at most, once fixed for real time.
type Bytes = (u64, Option<u64>, Option<u64>);

#[derive(Default)]
struct Registry {
    domain: Option<Domain>,
    components: Vec<Component>,
    cycles: Vec<CycleEntry>,
    // The freshness contracts of the inputs, by component and topic.
    max_ages: BTreeMap<(String, String), Duration>,
    // The inputs that ask for wait-free reads in real time (D-177), by component and topic.
    wait_frees: std::collections::BTreeSet<(String, String)>,
    // What each output takes in the store, by component and topic: now, at most, and once
    // a real-time cycle fixes it (D-102).
    memory: BTreeMap<(String, String), Bytes>,
    // How long the messages of each output are good for (Aud-8), by component and topic.
    valid_fors: BTreeMap<(String, String), Duration>,
    // The guarded states of the process and who shares each (D-98).
    guarded: BTreeMap<String, Vec<crate::activity::Described>>,
    // The most each guarded state is held, where declared (D-139).
    holds: BTreeMap<String, Duration>,
    // The most each holder holds a state, where declared for it: by state and holder.
    holds_of: BTreeMap<(String, String), Duration>,
    changed: Option<Instant>,
    // A cycle started; the thread that writes the description is there.
    started: bool,
    watching: bool,
    writing: bool,
}

fn registry() -> std::sync::MutexGuard<'static, Registry> {
    static REGISTRY: OnceLock<Mutex<Registry>> = OnceLock::new();
    REGISTRY.get_or_init(Mutex::default).lock().unwrap_or_else(|e| e.into_inner())
}

fn touch(r: &mut Registry) {
    r.changed = Some(Instant::now());
}

/// The domain every component of a describing process joins: its own, empty, removed when
/// it exits. With the number of the domain it would have joined.
pub(crate) fn domain(id: u32) -> Result<Domain, Error> {
    let mut r = registry();
    if let Some(d) = &r.domain {
        return Ok(d.clone());
    }
    // What describing processes that were killed left.
    if let Ok(entries) = std::fs::read_dir("/dev/shm") {
        for entry in entries.flatten() {
            let name = entry.file_name().to_string_lossy().into_owned();
            let pid = name.strip_prefix("crom-describe-").and_then(|rest| rest.split('-').next());
            if let Some(pid) = pid.filter(|p| !p.is_empty() && p.bytes().all(|b| b.is_ascii_digit())) {
                if !pid.parse().is_ok_and(crom_shm::pid_runs) {
                    let _ = std::fs::remove_dir_all(entry.path());
                }
            }
        }
    }
    let dir = PathBuf::from(format!("/dev/shm/crom-describe-{}-{}", std::process::id(), crate::monotonic_now_ns()));
    let d = Domain::with_dir(id, dir)?;
    r.domain = Some(d.clone());
    touch(&mut r);
    Ok(d)
}

/// A component was made.
pub(crate) fn component(fqn: &str, params: &std::sync::Arc<ParamShared>) {
    let mut r = registry();
    r.components.push(Component { fqn: fqn.to_string(), params: std::sync::Arc::downgrade(params) });
    touch(&mut r);
    if !std::mem::replace(&mut r.watching, true) {
        std::thread::spawn(write_when_done);
    }
}

/// A component went away: when the last one goes without the description being written
/// (a program that never started a cycle), its domain goes with it.
pub(crate) fn component_gone(fqn: &str) {
    let mut r = registry();
    if r.writing {
        return;
    }
    if let Some(at) = r.components.iter().position(|c| c.fqn == fqn) {
        r.components.remove(at);
    }
    if r.components.is_empty() {
        if let Some(d) = r.domain.take() {
            let _ = std::fs::remove_dir_all(d.shm_dir());
        }
    }
}

/// Something was declared: a port, a parameter.
pub(crate) fn declared() {
    if requested() {
        touch(&mut registry());
    }
}

/// A cycle was made with `contract`; its number, to say later what it is and that it started.
pub(crate) fn cycle(contract: &ExecutionContract) -> usize {
    let mut r = registry();
    r.cycles.push(CycleEntry { contract: contract.clone(), started: false, led: false, driver: false });
    touch(&mut r);
    r.cycles.len() - 1
}

/// The cycle `index` only drives the life cycle of its component: it runs no step and is not
/// said (D-167).
pub(crate) fn driver(index: usize) {
    if let Some(c) = registry().cycles.get_mut(index) {
        c.driver = true;
    }
}

/// The contract of the cycle `index` as it is now: its identity, its ports, its chain, its
/// triggers, a rate asked (D-147).
pub(crate) fn contract(index: usize, contract: &ExecutionContract) {
    let mut r = registry();
    if let Some(c) = r.cycles.get_mut(index) {
        c.contract = contract.clone();
    }
    touch(&mut r);
}

/// The freshness contract of the input of `node` on `topic`.
pub(crate) fn max_age(node: &str, topic: &str, max_age: Option<Duration>) {
    let mut r = registry();
    let key = (node.to_string(), topic.to_string());
    match max_age {
        Some(age) => r.max_ages.insert(key, age),
        None => r.max_ages.remove(&key),
    };
    touch(&mut r);
}

/// The input of `node` on `topic` asks for wait-free reads in real time (D-177).
pub(crate) fn wait_free(node: &str, topic: &str) {
    let mut r = registry();
    r.wait_frees.insert((node.to_string(), topic.to_string()));
    touch(&mut r);
}

/// What an output takes in the store (D-102), for the description.
pub(crate) fn memory(record: &EndpointRecord, shape: &crate::shape::Shape) {
    let Ok(node) = crom_core::names::node_fqn(&record.namespace, &record.node) else { return };
    let mut r = registry();
    let key = (node, record.topic.clone());
    match shape.valid_for {
        Some(d) => r.valid_fors.insert(key.clone(), d),
        None => r.valid_fors.remove(&key),
    };
    r.memory.insert(key, (shape.bytes(), shape.most_bytes(), shape.realtime_bytes()));
    touch(&mut r);
}

/// A guarded state and who shares it: said again when it is shared again.
pub(crate) fn guarded(name: &str, users: Vec<crate::activity::Described>) {
    let mut r = registry();
    r.guarded.insert(name.to_string(), users);
    touch(&mut r);
}

/// Whether the guarded state `name` is one of `family` (a name that ends with `*`).
pub fn in_family(name: &str, family: &str) -> bool {
    family.strip_suffix('*').is_some_and(|start| name.starts_with(start))
}

/// Whether `name` names a guarded state: letters, digits and `_`, with a last `*` for a
/// family (D-150). The one rule for the code and for the system file (`sections:`).
pub fn guarded_name(name: &str) -> Result<(), String> {
    crom_core::names::validate_token(name.strip_suffix('*').unwrap_or(name))
        .map_err(|_| format!("'{name}' is not a name for a guarded state (letters, digits, _; a last * for a family)"))
}

/// The most a guarded state is held, declared.
pub(crate) fn guarded_hold(name: &str, most: Duration) {
    let mut r = registry();
    r.holds.insert(name.to_string(), most);
    touch(&mut r);
}

/// The most `holder` holds the guarded state `name`, declared for it.
pub(crate) fn guarded_hold_of(name: &str, holder: &str, most: Duration) {
    let mut r = registry();
    r.holds_of.insert((name.to_string(), holder.to_string()), most);
    touch(&mut r);
}

/// The cycle `index` starts: it will never run.
pub(crate) fn started(index: usize) {
    let mut r = registry();
    if let Some(c) = r.cycles.get_mut(index) {
        c.started = true;
    }
    r.started = true;
    touch(&mut r);
}

/// The cycle `index` starts when the one that leads it does.
pub(crate) fn led(index: usize) {
    let mut r = registry();
    if let Some(c) = r.cycles.get_mut(index) {
        c.led = true;
    }
    touch(&mut r);
}

/// Where a cycle that started waits: the description is written when the process is done
/// declaring, and the process ends.
pub(crate) fn wait() -> ! {
    loop {
        std::thread::sleep(Duration::from_secs(3600));
    }
}

// Writes the description once every cycle made started and nothing was declared for a
// while (longer while no cycle started), and ends the process.
fn write_when_done() {
    let (text, dir) = loop {
        std::thread::sleep(Duration::from_millis(50));
        let mut r = registry();
        // The program ended its components without starting a cycle: nothing to say.
        if r.components.is_empty() {
            r.watching = false;
            return;
        }
        let all_started = r.cycles.iter().all(|c| c.started || (c.led && r.started));
        let quiet = if r.started { QUIET } else { QUIET_WITHOUT_CYCLES };
        if all_started && r.changed.is_some_and(|at| at.elapsed() >= quiet) {
            r.writing = true;
            break (text(&r), r.domain.as_ref().map(|d| d.shm_dir().to_path_buf()));
        }
    };
    // From here until the process ends, nothing else the program prints reaches stdout:
    // not inside the description, nor after it, where it would break it. Held to the end.
    let held = std::io::stdout().lock();
    let written = match target() {
        Some(Target::File(path)) => {
            std::fs::write(path, &text).map_err(|e| format!("cannot write {}: {e}", path.display()))
        }
        Some(Target::Dir(dir)) => {
            // Whole or not at all: whoever reads the directory never sees half a file.
            let path = dir.join(format!("{}.yaml", std::process::id()));
            crom_shm::files::write_atomic(&path, text.as_bytes(), crom_shm::files::Durable::No)
                .map_err(|e| format!("cannot write {}: {e}", path.display()))
        }
        _ => {
            use std::io::Write as _;
            let mut out = held;
            let done = out.write_all(text.as_bytes()).and_then(|()| out.flush());
            // Still held: the exit below comes before anybody else writes.
            std::mem::forget(out);
            done.map_err(|e| format!("cannot write: {e}"))
        }
    };
    if let Some(dir) = dir {
        let _ = std::fs::remove_dir_all(dir);
    }
    // At once: the other threads of the program are waiting inside it, and its exit code
    // (destructors, handlers of its language) must not run under them.
    match written {
        Ok(()) => crom_shm::shutdown::exit_now(0),
        Err(e) => {
            eprintln!("crom: {FLAG}: {e}");
            crom_shm::shutdown::exit_now(1);
        }
    }
}

// Every interface ROS 2 gives a node by itself: not part of what it declares.
fn standard(record: &EndpointRecord, node: &str) -> bool {
    let own = record.topic.strip_prefix(node).is_some_and(|rest| rest.starts_with('/'));
    let standard_type = ["rcl_interfaces/", "lifecycle_msgs/"].iter().any(|p| record.ros_type.starts_with(p));
    (own && standard_type) || matches!(record.topic.as_str(), "/rosout" | "/parameter_events")
}

/// What an endpoint of the component `fqn` is in its description: the kind (`inputs`,
/// `outputs`, `services`, `clients`, `actions`, `action_clients`), the name and the type.
/// `None` for what is not part of it: what ROS 2 gives every node, what CROM uses inside,
/// and the parts of an action other than the one that names it.
pub fn port(record: &EndpointRecord, fqn: &str) -> Option<(&'static str, String, String)> {
    if is_internal(&record.topic) || standard(record, fqn) {
        return None;
    }
    let goal = record.topic.ends_with("/_action/send_goal");
    Some(match (record.direction, record.topic.find("/_action/")) {
        (Direction::ServiceServer, Some(at)) if goal => {
            ("actions", record.topic[..at].to_string(), record.ros_type.trim_end_matches("_SendGoal").to_string())
        }
        (Direction::ServiceClient, Some(at)) if goal => (
            "action_clients",
            record.topic[..at].to_string(),
            record.ros_type.trim_end_matches("_SendGoal").to_string(),
        ),
        (_, Some(_)) => return None,
        (Direction::Publisher, None) => ("outputs", record.topic.clone(), record.ros_type.clone()),
        (Direction::Subscription, None) => ("inputs", record.topic.clone(), record.ros_type.clone()),
        (Direction::ServiceServer, None) => ("services", record.topic.clone(), record.ros_type.clone()),
        (Direction::ServiceClient, None) => ("clients", record.topic.clone(), record.ros_type.clone()),
    })
}

// The topics `fqn` reads and writes, as a contract owns them.
fn topics_of(records: &[EndpointRecord], fqn: &str) -> Vec<crate::contract::Own> {
    use crate::contract::{Direction as Way, Own};
    records
        .iter()
        .filter(|rec| crom_core::names::node_fqn(&rec.namespace, &rec.node).is_ok_and(|n| n == fqn))
        .filter_map(|rec| match port(rec, fqn)? {
            ("inputs", name, _) => Some(Own { direction: Way::Input, name }),
            ("outputs", name, _) => Some(Own { direction: Way::Output, name }),
            _ => None,
        })
        .collect()
}

/// A duration as the description writes it (`5ms`, `1500us`, `2s`): read back by
/// `crom_core::units`, the one grammar.
pub use crom_core::units::{duration_text, DurationText};

/// A rate in hertz as the description writes it: always with a decimal point.
pub fn rate_text(period: Duration) -> String {
    let hz = 1e9 / period.as_nanos() as f64;
    let mut text = format!("{hz:.6}");
    while text.ends_with('0') && !text.ends_with(".0") {
        text.pop();
    }
    text
}

/// What runs this process: the name of its executable (`python3.12` for Python).
fn program() -> String {
    std::fs::read_link("/proc/self/exe")
        .ok()
        .and_then(|p| p.file_name().map(|n| n.to_string_lossy().into_owned()))
        .unwrap_or_else(|| "unknown".to_string())
}

fn value_text(value: &ParamValue) -> String {
    match value {
        ParamValue::String(s) => crate::param_file::quoted(s),
        other => other.to_text(),
    }
}

// The guarded states the cycle `index` may hold (D-98, D-139): those shared with it as an
// activity or as a step of a chain, and those nobody was declared for, which any thread of
// the process may hold (open). One of a family is said with it (D-150).
fn locks(r: &Registry, index: usize, contract: &ExecutionContract) -> Vec<Lock> {
    use crate::activity::Described;
    r.guarded
        .iter()
        .filter(|(name, _)| !r.guarded.keys().any(|family| family != *name && in_family(name, family)))
        .filter(|(_, users)| {
            users.is_empty()
                || users.iter().any(|u| match u {
                    Described::Cycle(i) => *i == Some(index),
                    Described::Chain(name) => contract.chains.iter().any(|c| c == name),
                })
        })
        .map(|(name, users)| Lock {
            name: name.clone(),
            max_hold: hold_of(r, name, &holders_of(contract)),
            per_step: None,
            open: users.is_empty(),
        })
        .collect()
}

// How the holders of guarded states name the thread of a contract: its chains, or itself.
fn holders_of(contract: &ExecutionContract) -> Vec<String> {
    if contract.chains.is_empty() {
        vec![contract.identity.name()]
    } else {
        contract.chains.clone()
    }
}

// The most one of `holders` holds `name`: what was declared for it (the longest, if for
// several), or for the state.
fn hold_of(r: &Registry, name: &str, holders: &[String]) -> Option<Duration> {
    let own = holders.iter().filter_map(|h| r.holds_of.get(&(name.to_string(), h.clone()))).max().copied();
    own.or_else(|| r.holds.get(name).copied())
}

// What the code of the transitions of `fqn` may hold, in the thread that only drives its life
// cycle (8.9, 9): every state its cycles may hold, with what was declared for `fqn`.
fn transition_locks(r: &Registry, fqn: &str, cycles: &[(usize, &CycleEntry)]) -> Vec<Lock> {
    let mut all: Vec<Lock> = Vec::new();
    for (index, c) in cycles {
        for lock in locks(r, *index, &c.contract) {
            if !all.iter().any(|l| l.name == lock.name) {
                let max_hold = hold_of(r, &lock.name, &[fqn.to_string()]);
                all.push(Lock { max_hold, ..lock });
            }
        }
    }
    all.sort();
    all
}

struct Port {
    ros_type: String,
    hash: String,
    max_age: Option<Duration>,
    valid_for: Option<Duration>,
    local: bool,
    fixed: bool,
    integrity: bool,
    wait_free: bool,
}

fn text(r: &Registry) -> String {
    let records: Vec<EndpointRecord> = r
        .domain
        .as_ref()
        .and_then(|d| scan(&d.endpoints_dir()).ok())
        .unwrap_or_default()
        .into_iter()
        .filter_map(|(_, record)| record.ok())
        .collect();
    let mut out = format!(
        "# What this program declares (crom {FLAG}).\ncrom__describe:\n  version: {VERSION}\n  crom: {}\n  program: {}\n",
        env!("CARGO_PKG_VERSION"),
        crate::param_file::quoted(&program())
    );
    let mut fqns: Vec<&str> = r.components.iter().map(|c| c.fqn.as_str()).collect();
    fqns.sort_unstable();
    fqns.dedup();
    for fqn in fqns {
        let _ = writeln!(out, "{fqn}:\n  crom:");
        let declared_from = out.len();
        // Its cycles, the main one and those with a name, each as its contract with the
        // guarded states it may hold.
        let cycles: Vec<(usize, &CycleEntry)> =
            r.cycles.iter().enumerate().filter(|(_, c)| !c.driver && c.contract.identity.component == fqn).collect();
        // Its only cycle owns every topic of the component (8.25 rule 1): said here, once, for
        // every language, whatever its step was given.
        let all_its: Vec<crate::contract::Own> = if cycles.len() == 1 { topics_of(&records, fqn) } else { Vec::new() };
        let contract_text = |out: &mut String, (index, c): (usize, &CycleEntry), indent: &str| {
            let mut contract = c.contract.clone();
            for own in &all_its {
                contract.own(own.clone());
            }
            contract.locks = locks(r, index, &contract);
            contract.write(out, indent);
        };
        if let Some(&main) = cycles.iter().find(|(_, c)| c.contract.identity.activity.is_none()) {
            out.push_str("    cycle:\n");
            contract_text(&mut out, main, "      ");
        }
        let named: Vec<(usize, &CycleEntry)> =
            cycles.iter().copied().filter(|(_, c)| c.contract.identity.activity.is_some()).collect();
        if !named.is_empty() {
            out.push_str("    cycles:\n");
            for (index, c) in named {
                let _ = writeln!(out, "      {}:", c.contract.identity.activity.as_deref().unwrap_or_default());
                contract_text(&mut out, (index, c), "        ");
            }
        }
        // A thread that only drives its life cycle holds what its transitions use.
        let drives = r.cycles.iter().any(|c| c.driver && c.contract.identity.component == fqn);
        let held = if drives { transition_locks(r, fqn, &cycles) } else { Vec::new() };
        if !held.is_empty() {
            out.push_str("    transitions:\n");
            crate::contract::write_locks(&mut out, &held, "      ");
        }
        // What it connects, by kind.
        let mut kinds: BTreeMap<&str, BTreeMap<String, Port>> = BTreeMap::new();
        let mine =
            records.iter().filter(|rec| crom_core::names::node_fqn(&rec.namespace, &rec.node).is_ok_and(|n| n == fqn));
        for rec in mine {
            let Some((kind, name, ros_type)) = port(rec, fqn) else { continue };
            let hash = if kind.starts_with("action") { String::new() } else { rec.type_hash.to_string() };
            let key = (fqn.to_string(), rec.topic.clone());
            let age = match kind {
                "inputs" => r.max_ages.get(&key).copied(),
                _ => None,
            };
            let valid_for = match kind {
                "outputs" => r.valid_fors.get(&key).copied(),
                _ => None,
            };
            kinds.entry(kind).or_default().insert(
                name,
                Port {
                    ros_type,
                    hash,
                    max_age: age,
                    valid_for,
                    local: rec.local,
                    fixed: rec.fixed,
                    integrity: rec.integrity,
                    wait_free: kind == "inputs" && r.wait_frees.contains(&key),
                },
            );
        }
        for kind in ["inputs", "outputs", "services", "clients", "actions", "action_clients"] {
            let Some(ports) = kinds.get(kind) else { continue };
            let _ = writeln!(out, "    {kind}:");
            for (name, p) in ports {
                let _ = writeln!(out, "      {name}:\n        type: {}", p.ros_type);
                if !p.hash.is_empty() {
                    let _ = writeln!(out, "        hash: {}", p.hash);
                }
                if let Some(age) = p.max_age {
                    let _ = writeln!(out, "        max_age: {}", duration_text(age));
                }
                if let Some(d) = p.valid_for {
                    let _ = writeln!(out, "        valid_for: {}", duration_text(d));
                }
                if p.local {
                    out.push_str("        local: true\n");
                }
                if p.fixed {
                    out.push_str("        fixed: true\n");
                }
                if p.integrity {
                    out.push_str("        integrity: true\n");
                }
                if p.wait_free {
                    out.push_str("        wait_free: true\n");
                }
                // What it takes in the store (D-102): now, at most, once fixed for real time.
                if let (true, Some((now, most, realtime))) =
                    (kind == "outputs", r.memory.get(&(fqn.to_string(), name.clone())))
                {
                    let _ = writeln!(out, "        bytes: {now}");
                    if let Some(most) = most {
                        let _ = writeln!(out, "        bytes_most: {most}");
                    }
                    if let Some(realtime) = realtime {
                        let _ = writeln!(out, "        bytes_realtime: {realtime}");
                    }
                }
            }
        }
        // Everything its slots take, those of its services and logs too (D-102). Unbounded
        // when one of them grows with nothing that bounds it.
        let all: Vec<&Bytes> = r.memory.iter().filter(|((node, _), _)| node == fqn).map(|(_, m)| m).collect();
        if !all.is_empty() {
            let now: u64 = all.iter().map(|m| m.0).sum();
            let most: Option<u64> = all.iter().map(|m| m.1).sum();
            let _ = writeln!(out, "    memory:\n      bytes: {now}");
            if let Some(most) = most {
                let _ = writeln!(out, "      bytes_most: {most}");
            }
        }
        // Its parameters: their limits under `crom`, their values as a parameter file has them.
        let params: Vec<_> = r
            .components
            .iter()
            .filter(|c| c.fqn == fqn)
            .filter_map(|c| c.params.upgrade())
            .flat_map(|p| p.declared())
            .collect();
        let limited: Vec<_> = params.iter().filter(|p| p.range.is_some() || p.read_only || p.required).collect();
        if !limited.is_empty() {
            out.push_str("    parameters:\n");
            for p in limited {
                let _ = writeln!(out, "      {}:", p.name);
                if let Some((low, high)) = p.range {
                    let _ = writeln!(out, "        range: [{low:?}, {high:?}]");
                }
                if p.read_only {
                    out.push_str("        read_only: true\n");
                }
                if p.required {
                    out.push_str("        required: true\n");
                }
            }
        }
        // A component that declares nothing (only its life cycle) is said as such: a block
        // with nothing below it is not what `crom check` reads (D-173, found by the matrix).
        if out.len() == declared_from {
            out.truncate(declared_from - "\n".len());
            out.push_str(" {}\n");
        }
        if !params.is_empty() {
            out.push_str("  ros__parameters:\n");
            for p in &params {
                let _ = writeln!(out, "    {}: {}", p.name, value_text(&p.value));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(text: &str) -> Vec<String> {
        text.split_whitespace().map(str::to_string).collect()
    }

    #[test]
    fn asked_by_the_variable_or_the_flag() {
        assert_eq!(target_of(None, &args("prog")), None);
        assert_eq!(target_of(Some(""), &args("prog")), None);
        assert_eq!(target_of(Some("0"), &args("prog")), None);
        assert_eq!(target_of(Some("1"), &args("prog")), Some(Target::Stdout));
        assert_eq!(target_of(Some(" 1 "), &args("prog")), Some(Target::Stdout));
        assert_eq!(target_of(Some("/tmp/d.yaml"), &args("prog")), Some(Target::File("/tmp/d.yaml".into())));
        assert_eq!(target_of(Some("/tmp/d/"), &args("prog")), Some(Target::Dir("/tmp/d/".into())));
        assert_eq!(target_of(Some("d/"), &args("prog --crom-describe")), Some(Target::Dir("d/".into())));
        assert_eq!(target_of(None, &args("prog --crom-describe")), Some(Target::Stdout));
        assert_eq!(target_of(None, &args("prog --ros-args -p a:=1 --crom-describe")), Some(Target::Stdout));
        assert_eq!(target_of(Some("0"), &args("prog --crom-describe")), Some(Target::Stdout));
        assert_eq!(target_of(None, &args("prog --crom-describe=1 -crom-describe")), None);
    }

    #[test]
    fn durations_and_rates_are_written_exactly() {
        assert_eq!(duration_text(Duration::from_millis(5)), "5ms");
        assert_eq!(duration_text(Duration::from_micros(1500)), "1500us");
        assert_eq!(duration_text(Duration::from_secs(2)), "2s");
        assert_eq!(duration_text(Duration::from_nanos(1)), "1ns");
        assert_eq!(duration_text(Duration::from_nanos(1_000_001)), "1000001ns");
        assert_eq!(duration_text(Duration::ZERO), "0ns");
        assert_eq!(rate_text(Duration::from_millis(10)), "100.0");
        assert_eq!(rate_text(Duration::from_millis(3)), "333.333333");
        assert_eq!(rate_text(Duration::from_secs(4)), "0.25");
        assert_eq!(rate_text(Duration::from_micros(1)), "1000000.0");
    }
}
