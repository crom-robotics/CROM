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

//! What the system costs (D-154): each machine, each CROM process and each cycle.
//!
//! A [`Reading`] is what one machine says at one instant: raw counters, read from `/proc`,
//! `/sys` and the status pages, nothing derived. Rates need two readings ([`answer`]); the
//! first gives `null`, not zero. Nothing here runs unless someone looks.

use crate::picture::StatusInfo;
use crate::system::json::Value;
use crate::system::monitor::{fqn, View};
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

/// Clock ticks per second of `/proc` (`USER_HZ`: 100 on every architecture CROM runs on).
const TICKS_PER_S: f64 = 100.0;

/// Busy and total time of one core, in clock ticks since boot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ticks {
    /// Not idle and not waiting for input or output.
    pub busy: u64,
    /// Everything.
    pub total: u64,
}

/// One CROM process (or `cromd`) at one instant.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProcessReading {
    /// Its process id.
    pub pid: u32,
    /// When it started, in clock ticks since boot: another value means another process.
    pub start: u64,
    /// The components it holds.
    pub nodes: Vec<String>,
    /// Whether it is the daemon of the domain.
    pub daemon: bool,
    /// User and system time, in clock ticks.
    pub cpu_ticks: u64,
    /// Resident memory, in bytes.
    pub memory: Option<u64>,
    /// Its threads.
    pub threads: Option<u64>,
    /// Times it was taken off a processor against its will.
    pub switches: Option<u64>,
    /// Faults that had to read from disk.
    pub faults: u64,
}

/// One machine at one instant: what [`read`] finds.
#[derive(Debug, Clone)]
pub struct Reading {
    /// Its name, as CROM says it.
    pub machine: String,
    /// Whether it is the machine that reads.
    pub local: bool,
    /// When, on the monotonic clock (nanoseconds).
    pub mono_ns: u64,
    /// Each core, in order; empty if `/proc/stat` could not be read.
    pub cores: Vec<Ticks>,
    /// All cores together.
    pub all: Option<Ticks>,
    /// The cores kept out of the scheduler's way (`isolcpus`).
    pub isolated: BTreeSet<u32>,
    /// Memory of the machine, in bytes.
    pub memory_total: Option<u64>,
    /// Memory still available, in bytes.
    pub memory_available: Option<u64>,
    /// What the shared memory of the domain takes, in bytes.
    pub shm: Option<u64>,
    /// Bytes received and sent by every interface but `lo`.
    pub network: Option<(u64, u64)>,
    /// The hottest temperature the machine says, in degrees Celsius.
    pub temperature: Option<f64>,
    /// Its CROM processes.
    pub processes: Vec<ProcessReading>,
    /// Its cycles, as their status pages say.
    pub cycles: Vec<StatusInfo>,
}

/// The CROM processes of a machine and its cycles: what [`read`] measures.
#[derive(Debug, Clone, Default)]
pub struct Seen {
    /// Each process, with its components and whether it is the daemon of the domain.
    pub processes: BTreeMap<u32, (Vec<String>, bool)>,
    /// The cycles, from their status pages.
    pub cycles: Vec<StatusInfo>,
}

impl Seen {
    /// The processes and cycles of `view` (a full picture, as `crom ps` takes it).
    pub fn of_view(view: &View) -> Seen {
        let mut found: BTreeMap<u32, (BTreeSet<String>, bool)> = BTreeMap::new();
        for r in view.records.iter().chain(view.services.iter()) {
            found.entry(r.pid).or_default().0.insert(fqn(r));
        }
        for c in &view.cycles {
            found.entry(c.pid).or_default().0.insert(c.name.clone());
        }
        if let Some(g) = &view.outside {
            found.entry(g.daemon_pid).or_default().1 = true;
        }
        Seen::from_sets(found, view.cycles.clone())
    }

    fn from_sets(found: BTreeMap<u32, (BTreeSet<String>, bool)>, cycles: Vec<StatusInfo>) -> Seen {
        let processes = found
            .into_iter()
            .filter(|(pid, _)| *pid != 0)
            .map(|(pid, (n, d))| (pid, (n.into_iter().collect(), d)))
            .collect();
        Seen { processes, cycles }
    }
}

/// Follows what one machine costs, look after look (D-154): the status pages stay mapped,
/// the control files and the domain directory are read again only when they changed, and
/// the shared memory is counted at most every [`SHM_EVERY`]. A watch and each daemon keep one.
#[derive(Debug)]
pub struct Reader {
    domain: crate::Domain,
    root: PathBuf,
    pages: crom_shm::StatusPages,
    // The components of each process, from the control files, with when they were listed.
    controls: (Option<std::time::SystemTime>, Vec<(u32, String)>),
    // The shared memory of the domain, with when it was counted.
    shm: Option<(u64, Option<u64>)>,
    // The name of this machine, read once.
    machine: String,
}

impl Reader {
    /// Follows this machine in `domain`.
    pub fn new(domain: &crate::Domain) -> Reader {
        Reader::at(domain, Path::new("/"))
    }

    /// The same, with `/proc` and `/sys` under `root`: for tests.
    pub fn at(domain: &crate::Domain, root: &Path) -> Reader {
        Reader {
            domain: domain.clone(),
            root: root.to_path_buf(),
            pages: crom_shm::StatusPages::new(&domain.status_dir()),
            controls: (None, Vec::new()),
            shm: None,
            machine: crate::remote::machine_label(None),
        }
    }

    /// This machine now; named as its daemon names it to the others, if one serves the
    /// domain, and the daemon's snapshot with it.
    pub fn read(&mut self) -> (Reading, Option<crom_core::graph::GraphSnapshot>) {
        let control_dir = self.domain.control_dir();
        let changed = std::fs::metadata(&control_dir).and_then(|m| m.modified()).ok();
        // As for the status pages: a directory changed within a second is listed again.
        let recent = changed.is_some_and(|t| t.elapsed().map_or(true, |ago| ago < std::time::Duration::from_secs(1)));
        if changed.is_none() || changed != self.controls.0 || recent {
            let found = crom_shm::control::controls(&control_dir).into_iter().map(|c| (c.pid, c.node)).collect();
            self.controls = (changed, found);
        }
        let mut processes: BTreeMap<u32, (BTreeSet<String>, bool)> = BTreeMap::new();
        for (pid, node) in &self.controls.1 {
            processes.entry(*pid).or_default().0.insert(node.clone());
        }
        let cycles: Vec<StatusInfo> = self.pages.look().into_iter().filter(|c| c.alive).collect();
        for c in &cycles {
            processes.entry(c.pid).or_default().0.insert(c.name.clone());
        }
        let daemon = crom_core::graph::GraphSnapshot::read(self.domain.shm_dir())
            .ok()
            .flatten()
            .filter(|g| crom_shm::pid_runs(g.daemon_pid));
        if let Some(g) = &daemon {
            processes.entry(g.daemon_pid).or_default().1 = true;
        }
        let now = crom_shm::monotonic_now_ns();
        let every = u64::try_from(SHM_EVERY.as_nanos()).unwrap_or(u64::MAX);
        let shm = match self.shm {
            Some((at, bytes)) if now.saturating_sub(at) < every => bytes,
            _ => {
                let bytes = shm_taken(self.domain.shm_dir());
                self.shm = Some((now, bytes));
                bytes
            }
        };
        let mut reading = read(&self.machine, &Seen::from_sets(processes, cycles), shm, &self.root);
        if let Some(g) = daemon.as_ref().filter(|g| !g.host.is_empty()) {
            reading.machine = g.host.clone();
        }
        (reading, daemon)
    }
}

/// Reads this machine, named `machine`, whose CROM processes and cycles are `seen` and whose
/// shared memory takes `shm` bytes; `root` is `/` but for tests.
pub fn read(machine: &str, seen: &Seen, shm: Option<u64>, root: &Path) -> Reading {
    let text = |path: &str| std::fs::read_to_string(root.join(path)).ok();
    let (all, cores) = text("proc/stat").map(|t| stat(&t)).unwrap_or((None, Vec::new()));
    let meminfo = text("proc/meminfo").map(|t| meminfo(&t)).unwrap_or_default();
    Reading {
        machine: machine.to_string(),
        local: true,
        mono_ns: crom_shm::monotonic_now_ns(),
        cores,
        all,
        isolated: text("sys/devices/system/cpu/isolated").map(|t| cpu_list(&t)).unwrap_or_default(),
        memory_total: meminfo.get("MemTotal").map(|kb| kb * 1024),
        memory_available: meminfo.get("MemAvailable").map(|kb| kb * 1024),
        shm,
        network: text("proc/net/dev").and_then(|t| net(&t)),
        temperature: hottest(&root.join("sys/class/thermal")),
        processes: seen
            .processes
            .iter()
            .filter_map(|(pid, (nodes, daemon))| process(root, *pid, nodes.clone(), *daemon))
            .collect(),
        cycles: seen.cycles.clone(),
    }
}

/// The overall line and the lines of each core of `/proc/stat`.
pub fn stat(text: &str) -> (Option<Ticks>, Vec<Ticks>) {
    let mut all = None;
    let mut cores = BTreeMap::new();
    for line in text.lines() {
        let mut words = line.split_whitespace();
        let Some(name) = words.next().and_then(|w| w.strip_prefix("cpu")) else { continue };
        // user nice system idle iowait irq softirq steal (guest time is inside user).
        let n: Vec<u64> = words.take(8).map_while(|w| w.parse().ok()).collect();
        if n.len() < 4 {
            continue;
        }
        let total: u64 = n.iter().sum();
        let idle = n[3] + n.get(4).copied().unwrap_or(0);
        let ticks = Ticks { busy: total.saturating_sub(idle), total };
        match name {
            "" => all = Some(ticks),
            core => {
                if let Ok(i) = core.parse::<u32>() {
                    cores.insert(i, ticks);
                }
            }
        }
    }
    (all, cores.into_values().collect())
}

/// A list of processors as the kernel writes it (`0-2,5`).
pub fn cpu_list(text: &str) -> BTreeSet<u32> {
    let mut cpus = BTreeSet::new();
    for part in text.trim().split(',').filter(|p| !p.is_empty()) {
        match part.split_once('-') {
            Some((a, b)) => {
                if let (Ok(a), Ok(b)) = (a.trim().parse::<u32>(), b.trim().parse::<u32>()) {
                    // A list no machine has is not believed.
                    if b >= a && b - a < 4096 {
                        cpus.extend(a..=b);
                    }
                }
            }
            None => {
                if let Ok(a) = part.trim().parse() {
                    cpus.insert(a);
                }
            }
        }
    }
    cpus
}

/// The figures of `/proc/meminfo`, in kibibytes.
pub fn meminfo(text: &str) -> BTreeMap<String, u64> {
    text.lines()
        .filter_map(|l| {
            let (name, rest) = l.split_once(':')?;
            Some((name.trim().to_string(), rest.split_whitespace().next()?.parse().ok()?))
        })
        .collect()
}

/// Bytes received and sent by every interface of `/proc/net/dev` but `lo`.
pub fn net(text: &str) -> Option<(u64, u64)> {
    let mut found = None;
    for line in text.lines().skip(2) {
        let Some((name, rest)) = line.split_once(':') else { continue };
        if name.trim() == "lo" {
            continue;
        }
        let n: Vec<u64> = rest.split_whitespace().map_while(|w| w.parse().ok()).collect();
        if n.len() >= 9 {
            let (rx, tx) = found.unwrap_or((0u64, 0u64));
            found = Some((rx.saturating_add(n[0]), tx.saturating_add(n[8])));
        }
    }
    found
}

/// The hottest of the thermal zones under `dir`, in degrees Celsius.
fn hottest(dir: &Path) -> Option<f64> {
    std::fs::read_dir(dir)
        .ok()?
        .flatten()
        .filter(|e| e.file_name().to_string_lossy().starts_with("thermal_zone"))
        .filter_map(|e| std::fs::read_to_string(e.path().join("temp")).ok())
        .filter_map(|t| t.trim().parse::<i64>().ok())
        // Millidegrees; a zone that says nothing sensible is left out.
        .map(|m| m as f64 / 1000.0)
        .filter(|c| (-50.0..200.0).contains(c))
        .reduce(f64::max)
}

/// How often the shared memory of a domain is counted again: a walk stats every file (25 ms
/// of a Raspberry Pi 4 with a navigation stack), and what it takes changes slowly.
pub const SHM_EVERY: std::time::Duration = std::time::Duration::from_secs(10);

/// What the files under `dir` take in memory (their blocks, not their length: slots are
/// sparse), in bytes: a stat of each.
pub fn shm_taken(dir: &Path) -> Option<u64> {
    use std::os::unix::fs::MetadataExt;
    fn walk(dir: &Path, depth: u32) -> u64 {
        let Ok(entries) = std::fs::read_dir(dir) else { return 0 };
        entries
            .flatten()
            .filter_map(|e| Some((e.path(), std::fs::symlink_metadata(e.path()).ok()?)))
            .map(|(p, m)| match m {
                m if m.is_dir() && depth < 4 => walk(&p, depth + 1),
                m if m.is_file() => m.blocks() * 512,
                _ => 0,
            })
            .sum()
    }
    dir.is_dir().then(|| walk(dir, 0))
}

/// One process, from `/proc/<pid>/stat` and `status`; `None` if it is gone.
fn process(root: &Path, pid: u32, nodes: Vec<String>, daemon: bool) -> Option<ProcessReading> {
    let dir: PathBuf = root.join(format!("proc/{pid}"));
    let stat = std::fs::read_to_string(dir.join("stat")).ok()?;
    let (cpu_ticks, faults, threads, start) = pid_stat(&stat)?;
    let status = std::fs::read_to_string(dir.join("status")).map(|t| meminfo(&t)).unwrap_or_default();
    Some(ProcessReading {
        pid,
        start,
        nodes,
        daemon,
        cpu_ticks,
        memory: status.get("VmRSS").map(|kb| kb * 1024),
        threads: status.get("Threads").copied().or(Some(threads)),
        switches: status.get("nonvoluntary_ctxt_switches").copied(),
        faults,
    })
}

/// CPU ticks (user and system), major faults, threads and start of `/proc/<pid>/stat`.
pub fn pid_stat(text: &str) -> Option<(u64, u64, u64, u64)> {
    // The name is between parentheses and may hold anything, parentheses too.
    let after = &text[text.rfind(')')? + 1..];
    let f: Vec<&str> = after.split_whitespace().collect();
    // Field 3 of the manual (the state) is f[0]: field n is f[n - 3].
    let n = |field: usize| f.get(field - 3).and_then(|w| w.parse::<u64>().ok());
    Some((n(14)?.saturating_add(n(15)?), n(12)?, n(20)?, n(22)?))
}

/// A rate per second between two counters, `None` if the counter went back.
fn rate(before: u64, now: u64, seconds: f64) -> Option<f64> {
    (now >= before && seconds > 0.0).then(|| (now - before) as f64 / seconds)
}

fn busy(before: Option<Ticks>, now: Option<Ticks>) -> Value {
    match (before, now) {
        (Some(b), Some(n)) if n.total > b.total && n.busy >= b.busy => {
            Value::Num(((n.busy - b.busy) as f64 / (n.total - b.total) as f64).clamp(0.0, 1.0))
        }
        _ => Value::Null,
    }
}

fn num(n: Option<f64>) -> Value {
    n.map_or(Value::Null, Value::Num)
}

fn int(n: Option<u64>) -> Value {
    n.map_or(Value::Null, |n| Value::Int(i64::try_from(n).unwrap_or(i64::MAX)))
}

/// One machine, as `crom usage --json` says it: rates since `before` (the reading of the
/// same machine a look earlier), or `null` without one.
pub fn machine(before: Option<&Reading>, now: &Reading) -> Value {
    let seconds = before.map(|b| now.mono_ns.saturating_sub(b.mono_ns) as f64 / 1e9).filter(|s| *s > 0.0);
    let before = before.filter(|_| seconds.is_some());
    let s = seconds.unwrap_or(0.0);
    // Cores held by tied real-time cycles.
    let rt: BTreeSet<u64> = now
        .cycles
        .iter()
        .filter(|c| c.alive && c.status.cpu > 0 && c.status.rt_priority > 0)
        .map(|c| c.status.cpu - 1)
        .collect();
    let cores = now
        .cores
        .iter()
        .enumerate()
        .map(|(i, t)| {
            Value::obj(vec![
                ("core", Value::Int(i as i64)),
                ("busy", busy(before.and_then(|b| b.cores.get(i).copied()), Some(*t))),
                ("isolated", Value::Bool(now.isolated.contains(&(i as u32)))),
                ("rt", Value::Bool(rt.contains(&(i as u64)))),
            ])
        })
        .collect();
    let network = |pick: fn((u64, u64)) -> u64| match (before.and_then(|b| b.network), now.network) {
        (Some(b), Some(n)) => num(rate(pick(b), pick(n), s)),
        _ => Value::Null,
    };
    let processes = now
        .processes
        .iter()
        .map(|p| {
            // The same process a look earlier: another start is another process.
            let was = before.and_then(|b| b.processes.iter().find(|q| q.pid == p.pid && q.start == p.start));
            let per_s = |f: fn(&ProcessReading) -> Option<u64>| match (was.and_then(f), f(p)) {
                (Some(b), Some(n)) => num(rate(b, n, s)),
                _ => Value::Null,
            };
            Value::obj(vec![
                ("pid", Value::Int(i64::from(p.pid))),
                ("start", int(Some(p.start))),
                ("nodes", Value::List(p.nodes.iter().map(|n| Value::Str(n.clone())).collect())),
                ("daemon", Value::Bool(p.daemon)),
                // In cores: 1 is one core busy the whole time.
                (
                    "cpu",
                    match was {
                        Some(b) => num(rate(b.cpu_ticks, p.cpu_ticks, s).map(|t| t / TICKS_PER_S)),
                        None => Value::Null,
                    },
                ),
                ("memory", int(p.memory)),
                ("threads", int(p.threads)),
                ("switches", per_s(|q| q.switches)),
                ("faults", per_s(|q| Some(q.faults))),
            ])
        })
        .collect();
    let crom: u64 = now.processes.iter().filter_map(|p| p.memory).sum();
    let cycles = now.cycles.iter().map(|c| cycle(before, c, now.mono_ns, s)).collect();
    Value::obj(vec![
        ("machine", Value::Str(now.machine.clone())),
        ("local", Value::Bool(now.local)),
        ("interval", num(seconds)),
        ("cpu", busy(before.and_then(|b| b.all), now.all)),
        ("cores", Value::List(cores)),
        (
            "memory",
            Value::obj(vec![
                ("total", int(now.memory_total)),
                ("available", int(now.memory_available)),
                ("shm", int(now.shm)),
                ("crom", Value::Int(i64::try_from(crom).unwrap_or(i64::MAX))),
            ]),
        ),
        ("network", Value::obj(vec![("in", network(|n| n.0)), ("out", network(|n| n.1))])),
        ("temperature", num(now.temperature)),
        ("processes", Value::List(processes)),
        ("cycles", Value::List(cycles)),
    ])
}

fn cycle(before: Option<&Reading>, c: &StatusInfo, now_ns: u64, s: f64) -> Value {
    let st = &c.status;
    // The same cycles a look earlier: same name, role and process.
    let was = before
        .and_then(|b| b.cycles.iter().find(|d| d.name == c.name && d.role == c.role && d.pid == c.pid))
        .map(|d| d.status);
    let per_s = |f: fn(&crate::picture::CycleStatus) -> u64| match was {
        Some(b) => num(rate(f(&b), f(st), s)),
        None => Value::Null,
    };
    let seconds = |ns: u64| Value::Num(ns as f64 / 1e9);
    let row = crate::system::monitor::CycleRow::new(*st, now_ns).with_role(&c.role);
    let watched = st.watched == 1;
    Value::obj(vec![
        ("node", Value::Str(c.name.clone())),
        ("role", if c.role.is_empty() { Value::Null } else { Value::Str(c.role.clone()) }),
        ("pid", Value::Int(i64::from(c.pid))),
        ("state", Value::Str(if c.alive { row.state() } else { "dead" }.to_string())),
        ("period", seconds(st.period_ns)),
        ("deadline", seconds(st.deadline_ns)),
        ("core", if st.cpu > 0 { int(Some(st.cpu - 1)) } else { Value::Null }),
        ("rt_priority", if st.rt_priority > 0 { int(Some(st.rt_priority)) } else { Value::Null }),
        ("steps", per_s(|x| x.steps)),
        ("held", per_s(|x| x.held)),
        ("deadline_misses", per_s(|x| x.deadline_misses)),
        ("skipped", per_s(|x| x.skipped)),
        ("lock_waits", per_s(|x| x.lock_waits)),
        // Only where the process watches them (Aud-4): otherwise not known.
        ("allocations", if watched { per_s(|x| x.allocations) } else { Value::Null }),
        ("last_step", seconds(st.last_step_ns)),
        ("last_late", seconds(st.last_late_ns)),
        ("max_step", seconds(st.max_step_ns)),
        ("max_late", seconds(st.max_late_ns)),
    ])
}

/// `crom usage --json`: every machine, with the rates since `before` (the readings of a
/// look earlier, matched by machine).
pub fn answer(before: &[Reading], now: &[Reading], silent: Value) -> Value {
    let machines =
        now.iter().map(|n| machine(before.iter().find(|b| b.machine == n.machine && b.local == n.local), n)).collect();
    Value::answer(vec![("machines", Value::List(machines)), ("silent", silent)])
}

/// A bar of `width` characters, full at `fraction` 1.
fn bar(fraction: Option<f64>, width: usize) -> String {
    match fraction {
        Some(f) => {
            let full = ((f.clamp(0.0, 1.0) * width as f64).round() as usize).min(width);
            format!("{}{}", "█".repeat(full), "░".repeat(width - full))
        }
        None => "·".repeat(width),
    }
}

fn percent(fraction: Option<f64>) -> String {
    fraction.map_or("  ?".to_string(), |f| format!("{:3.0}", f * 100.0))
}

fn bytes(n: Option<f64>) -> String {
    match n {
        None => "?".to_string(),
        Some(b) if b >= 1e9 => format!("{:.1} GB", b / 1e9),
        Some(b) if b >= 1e6 => format!("{:.1} MB", b / 1e6),
        Some(b) if b >= 1e3 => format!("{:.0} kB", b / 1e3),
        Some(b) => format!("{b:.0} B"),
    }
}

fn duration(s: Option<f64>) -> String {
    match s {
        None => "?".to_string(),
        Some(s) if s >= 1.0 => format!("{s:.2} s"),
        Some(s) if s >= 1e-3 => format!("{:.2} ms", s * 1e3),
        Some(s) => format!("{:.0} µs", s * 1e6),
    }
}

/// `crom usage` in a terminal: bars, from the answer of [`answer`].
pub fn text(answer: &Value) -> String {
    use std::fmt::Write as _;
    let mut out = String::new();
    let f = |v: &Value, k: &str| v.get(k).and_then(Value::as_f64);
    for m in answer.get("machines").and_then(Value::as_list).unwrap_or_default() {
        let name = m.get("machine").and_then(Value::as_str).unwrap_or("?");
        let here = if m.get("local") == Some(&Value::Bool(true)) { " (this machine)" } else { "" };
        let mem = m.get("memory").cloned().unwrap_or(Value::Null);
        let (total, available) = (f(&mem, "total"), f(&mem, "available"));
        let used = total.zip(available).map(|(t, a)| t - a);
        let net = m.get("network").cloned().unwrap_or(Value::Null);
        let _ = writeln!(out, "{name}{here}");
        let _ = writeln!(out, "  cpu     {} {} %", bar(f(m, "cpu"), 20), percent(f(m, "cpu")));
        let _ = writeln!(
            out,
            "  memory  {} {} of {}, CROM {}, shared memory {}",
            bar(used.zip(total).map(|(u, t)| if t > 0.0 { u / t } else { 0.0 }), 20),
            bytes(used),
            bytes(total),
            bytes(f(&mem, "crom")),
            bytes(f(&mem, "shm")),
        );
        let _ = writeln!(out, "  network in {}/s, out {}/s", bytes(f(&net, "in")), bytes(f(&net, "out")));
        if let Some(t) = f(m, "temperature") {
            let _ = writeln!(out, "  temperature {t:.0} °C");
        }
        let cores = m.get("cores").and_then(Value::as_list).unwrap_or_default();
        for c in cores {
            let mark = match (c.get("isolated") == Some(&Value::Bool(true)), c.get("rt") == Some(&Value::Bool(true))) {
                (true, true) => " isolated, real time",
                (true, false) => " isolated",
                (false, true) => " real time",
                _ => "",
            };
            let _ = writeln!(
                out,
                "  core {:<3}{} {} %{mark}",
                f(c, "core").unwrap_or(0.0),
                bar(f(c, "busy"), 10),
                percent(f(c, "busy"))
            );
        }
        let processes = m.get("processes").and_then(Value::as_list).unwrap_or_default();
        if !processes.is_empty() {
            let _ = writeln!(out, "  processes");
        }
        for p in processes {
            let nodes: Vec<&str> =
                p.get("nodes").and_then(Value::as_list).unwrap_or_default().iter().filter_map(Value::as_str).collect();
            let who = if p.get("daemon") == Some(&Value::Bool(true)) { "cromd".to_string() } else { nodes.join(" ") };
            let per_s = |k: &str| f(p, k).map_or("?".to_string(), |n| format!("{n:.0}/s"));
            let _ = writeln!(
                out,
                "    {:>7} {} {} % {:>8}  switches {}  faults {}  {who}",
                f(p, "pid").unwrap_or(0.0),
                bar(f(p, "cpu"), 10),
                percent(f(p, "cpu")),
                bytes(f(p, "memory")),
                per_s("switches"),
                per_s("faults"),
            );
        }
        let cycles = m.get("cycles").and_then(Value::as_list).unwrap_or_default();
        if !cycles.is_empty() {
            let _ = writeln!(out, "  cycles");
        }
        for c in cycles {
            let node = c.get("node").and_then(Value::as_str).unwrap_or("?");
            let role = c.get("role").and_then(Value::as_str).map_or(String::new(), |r| format!(" ({r})"));
            let per_s = |k: &str| f(c, k).map_or("?".to_string(), |n| format!("{n:.0}/s"));
            let _ = writeln!(
                out,
                "    {node}{role} {}: steps {}, late {}, skipped {}, step {} (max {}), late by {} (max {})",
                c.get("state").and_then(Value::as_str).unwrap_or("?"),
                per_s("steps"),
                per_s("deadline_misses"),
                per_s("skipped"),
                duration(f(c, "last_step")),
                duration(f(c, "max_step")),
                duration(f(c, "last_late")),
                duration(f(c, "max_late")),
            );
        }
    }
    for s in answer.get("silent").and_then(Value::as_list).unwrap_or_default() {
        let host = s.get("host").and_then(Value::as_str).unwrap_or("?");
        let why = s.get("why").and_then(Value::as_str).unwrap_or("");
        let _ = writeln!(out, "crom@{host}: no answer ({why})");
    }
    out
}

fn esc(text: &str) -> String {
    crom_core::record::escape(text)
}

fn maybe(n: Option<u64>) -> String {
    n.map_or("-".to_string(), |n| n.to_string())
}

/// A reading as it travels between daemons (D-154): one line per thing, fields by tabs, a
/// line `usage\t<machine>\t<mono_ns>` first; `-` for what is not known.
pub fn encode(r: &Reading) -> String {
    let mut out = format!("usage\t{}\t{}\n", esc(&r.machine), r.mono_ns);
    if let Some(a) = r.all {
        out.push_str(&format!("all\t{}\t{}\n", a.busy, a.total));
    }
    for c in &r.cores {
        out.push_str(&format!("core\t{}\t{}\n", c.busy, c.total));
    }
    let isolated: Vec<String> = r.isolated.iter().map(u32::to_string).collect();
    out.push_str(&format!("isolated\t{}\n", isolated.join(",")));
    out.push_str(&format!("memory\t{}\t{}\t{}\n", maybe(r.memory_total), maybe(r.memory_available), maybe(r.shm)));
    if let Some((rx, tx)) = r.network {
        out.push_str(&format!("network\t{rx}\t{tx}\n"));
    }
    if let Some(t) = r.temperature {
        out.push_str(&format!("temperature\t{t}\n"));
    }
    for p in &r.processes {
        let nodes: Vec<String> = p.nodes.iter().map(|n| esc(n)).collect();
        out.push_str(&format!(
            "process\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}{}\n",
            p.pid,
            p.start,
            u8::from(p.daemon),
            p.cpu_ticks,
            maybe(p.memory),
            maybe(p.threads),
            maybe(p.switches),
            p.faults,
            nodes.iter().map(|n| format!("\t{n}")).collect::<String>()
        ));
    }
    for c in &r.cycles {
        out.push_str(&crate::picture::cycle_line(c));
    }
    out
}

/// A reading of another machine, from [`encode`]; a line it does not read refuses the whole
/// reading, a kind of line it does not know (from a newer machine) is left.
pub fn decode(text: &str) -> Result<Reading, String> {
    let n = |t: &str| t.parse::<u64>().map_err(|_| format!("'{t}' is not a number"));
    let maybe = |t: &str| if t == "-" { Ok(None) } else { n(t).map(Some) };
    let unesc = |t: &str| crom_core::record::unescape(t).unwrap_or_else(|_| t.to_string());
    let mut lines = text.lines();
    let (machine, mono_ns) = match lines.next().map(|l| l.split('\t').collect::<Vec<_>>()).as_deref() {
        Some(["usage", machine, mono]) => (unesc(machine), n(mono)?),
        _ => return Err("not a reading of usage".into()),
    };
    let mut r = Reading {
        machine,
        local: false,
        mono_ns,
        cores: Vec::new(),
        all: None,
        isolated: BTreeSet::new(),
        memory_total: None,
        memory_available: None,
        shm: None,
        network: None,
        temperature: None,
        processes: Vec::new(),
        cycles: Vec::new(),
    };
    for (i, line) in lines.enumerate() {
        let bad = |why: String| format!("line {}: {why}", i + 2);
        match line.split('\t').collect::<Vec<_>>().as_slice() {
            ["all", busy, total] => r.all = Some(Ticks { busy: n(busy).map_err(bad)?, total: n(total).map_err(bad)? }),
            ["core", busy, total] => r.cores.push(Ticks { busy: n(busy).map_err(bad)?, total: n(total).map_err(bad)? }),
            ["isolated", list] => r.isolated = cpu_list(list),
            ["memory", total, available, shm] => {
                r.memory_total = maybe(total).map_err(bad)?;
                r.memory_available = maybe(available).map_err(bad)?;
                r.shm = maybe(shm).map_err(bad)?;
            }
            ["network", rx, tx] => r.network = Some((n(rx).map_err(bad)?, n(tx).map_err(bad)?)),
            ["temperature", t] => {
                r.temperature = Some(t.parse::<f64>().map_err(|_| bad(format!("'{t}' is not a temperature")))?)
            }
            ["process", pid, start, daemon, ticks, memory, threads, switches, faults, nodes @ ..] => {
                r.processes.push(ProcessReading {
                    pid: u32::try_from(n(pid).map_err(bad)?).map_err(|_| bad(format!("'{pid}' is not a process")))?,
                    start: n(start).map_err(bad)?,
                    nodes: nodes.iter().map(|n| unesc(n)).collect(),
                    daemon: *daemon == "1",
                    cpu_ticks: n(ticks).map_err(bad)?,
                    memory: maybe(memory).map_err(bad)?,
                    threads: maybe(threads).map_err(bad)?,
                    switches: maybe(switches).map_err(bad)?,
                    faults: n(faults).map_err(bad)?,
                })
            }
            ["cycle", name, pid, alive, role, cause, numbers] => {
                r.cycles.push(crate::picture::parse_cycle([name, pid, alive, role, cause, numbers]).map_err(bad)?)
            }
            ["all" | "core" | "isolated" | "memory" | "network" | "temperature" | "process" | "cycle", ..] => {
                return Err(bad(format!("a line of the wrong length: {line:?}")))
            }
            _ => {}
        }
    }
    Ok(r)
}

/// The readings of several machines, one after another; one that does not read is left out
/// (a machine that answers wrong does not hide the others), and so are the `silent` lines.
pub fn decode_all(text: &str) -> Vec<Reading> {
    let mut out = Vec::new();
    let mut current = String::new();
    for line in text.lines().filter(|l| !l.starts_with("silent\t")) {
        if line.starts_with("usage\t") && !current.is_empty() {
            out.extend(decode(&current).ok());
            current.clear();
        }
        current.push_str(line);
        current.push('\n');
    }
    if !current.is_empty() {
        out.extend(decode(&current).ok());
    }
    out
}

/// Only `machine` of an answer of [`answer`] (`crom usage --machine`), or why not.
pub fn only(mut answer: Value, machine: &str) -> Result<Value, String> {
    let named = |v: &Value| v.get("machine").and_then(Value::as_str) == Some(machine);
    let Value::Obj(fields) = &mut answer else { return Err("not an answer of usage".into()) };
    let mut known = Vec::new();
    let mut found = false;
    for (name, value) in fields.iter_mut() {
        if let ("machines" | "silent", Value::List(list)) = (name.as_str(), &mut *value) {
            for v in list.iter() {
                let label = if name == "machines" { "machine" } else { "host" };
                known.extend(v.get(label).and_then(Value::as_str).map(str::to_string));
                found |= named(v) || v.get("host").and_then(Value::as_str) == Some(machine);
            }
            list.retain(|v| named(v) || v.get("host").and_then(Value::as_str) == Some(machine));
        }
    }
    if found {
        Ok(answer)
    } else {
        known.sort();
        Err(format!("no machine called {machine} in the domain (there are: {})", known.join(", ")))
    }
}
