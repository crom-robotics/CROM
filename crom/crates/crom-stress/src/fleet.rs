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

//! The orchestrator's side of a scenario: a private domain, the processes it starts, what
//! they say, the watchdogs, the samples of their resources, cromd, the leftovers in the
//! domain and the report.

use crate::jsonl::{self, int, text, Value};
use crate::wire::Rng;
use std::collections::HashMap;
use std::io::{BufRead, BufReader, Write};
use std::os::unix::process::{CommandExt, ExitStatusExt};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, ExitStatus, Stdio};
use std::sync::mpsc::{channel, Receiver};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// How hard a scenario pushes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Level {
    /// Seconds, no sudo.
    Quick,
    /// At its limit.
    Full,
}

/// What every scenario of a run shares.
#[derive(Debug, Clone)]
pub struct Bench {
    /// This program, to start workers.
    pub exe: PathBuf,
    /// Where logs and reports go.
    pub out: PathBuf,
    /// The level.
    pub level: Level,
    /// The seed of the run.
    pub seed: u64,
    /// The daemon, for the scenarios that run it.
    pub cromd: Option<PathBuf>,
    /// A small dedicated tmpfs, for `/dev/shm` full (full level only).
    pub shm_mount: Option<PathBuf>,
}

/// An invariant checked, and how it went.
#[derive(Debug, Clone)]
pub struct Check {
    /// What must hold.
    pub name: String,
    /// Whether it held.
    pub ok: bool,
    /// What was seen.
    pub detail: String,
}

/// One process of a scenario.
#[derive(Debug)]
pub struct Proc {
    /// Its name in the scenario.
    pub name: String,
    child: Child,
    stdin: Option<ChildStdin>,
    lines: Receiver<String>,
    seen: Vec<String>,
    /// Its JSON lines.
    pub log: PathBuf,
    /// Its process id.
    pub pid: u32,
    /// Killed on purpose.
    pub killed: bool,
    /// Did not end when told, and was killed.
    pub hung: bool,
    /// How it ended.
    pub status: Option<ExitStatus>,
    // A program of another kind (a router, a ROS 2 node): told to stop by SIGTERM, not stdin.
    by_signal: bool,
}

impl Proc {
    // Exit 0; a program told with SIGTERM may also end by it.
    fn ended_cleanly(&self) -> bool {
        self.status.is_some_and(|s| s.success() || (self.by_signal && s.signal() == Some(15)))
    }
}

/// A machine of a scenario: a domain directory of its own, how its processes are started
/// (inside its namespaces) and its daemon. Machine 0 is the scenario's own domain.
struct Machine {
    name: String,
    dir: PathBuf,
    domain: crom::Domain,
    // What starts a program there (`nsenter ...`), and what its environment says more.
    wrapper: Vec<String>,
    env: Vec<(String, String)>,
    cromd: Option<Child>,
}

#[derive(Debug, Clone)]
struct Sample {
    t: f64,
    rss_kb: u64,
    fds: u64,
    threads: u64,
    // Its threads by name: which ones grew, if they do.
    names: std::collections::BTreeMap<String, u32>,
}

#[derive(Debug, Default)]
struct Watched {
    pids: Vec<(String, u32)>,
    samples: HashMap<String, Vec<Sample>>,
    done: bool,
}

fn proc_sample(pid: u32, t: f64) -> Option<Sample> {
    let status = std::fs::read_to_string(format!("/proc/{pid}/status")).ok()?;
    let field = |name: &str| {
        status
            .lines()
            .find(|l| l.starts_with(name))
            .and_then(|l| l.split_whitespace().nth(1))
            .and_then(|v| v.parse::<u64>().ok())
            .unwrap_or(0)
    };
    // A zombie has no memory: not a sample.
    if status.lines().any(|l| l.starts_with("State:") && l.contains('Z')) {
        return None;
    }
    let mut names = std::collections::BTreeMap::new();
    let mut fds = 0u64;
    for fd in std::fs::read_dir(format!("/proc/{pid}/fd")).ok()?.flatten() {
        fds += 1;
        // What it is, without its number: `socket`, `anon_inode:[eventfd]`, a file's directory.
        let target = std::fs::read_link(fd.path()).map(|t| t.to_string_lossy().into_owned()).unwrap_or_default();
        let kind = match target.split_once(':') {
            Some((kind, rest)) if !target.starts_with('/') => {
                if kind == "anon_inode" {
                    format!("fd {kind}:{rest}")
                } else {
                    format!("fd {kind}")
                }
            }
            _ => format!(
                "fd {}",
                std::path::Path::new(&target).parent().map_or(String::new(), |p| p.display().to_string())
            ),
        };
        *names.entry(kind).or_insert(0) += 1;
    }
    for task in std::fs::read_dir(format!("/proc/{pid}/task")).into_iter().flatten().flatten() {
        let comm = std::fs::read_to_string(task.path().join("comm")).unwrap_or_default();
        // A pool numbers its threads (rx-0, rx-1): counted by the name of the pool.
        let name = comm.trim().trim_end_matches(|c: char| c.is_ascii_digit()).trim_end_matches('-').to_string();
        *names.entry(name).or_insert(0) += 1;
    }
    Some(Sample { t, rss_kb: field("VmRSS:"), fds, threads: field("Threads:"), names })
}

// What grew, by name (threads by pool, descriptors by kind), between the quietest sample of the
// first half of `window` and that of the second: what stayed, not a passing peak.
fn grew_by_name(window: &[&Sample], keep: impl Fn(&str) -> bool) -> String {
    let (a, b) = window.split_at(window.len() / 2);
    let quietest =
        |w: &[&Sample]| w.iter().min_by_key(|x| x.threads + x.fds).map(|x| x.names.clone()).unwrap_or_default();
    let (before, after) = (quietest(a), quietest(b));
    after
        .iter()
        .filter(|(n, c)| keep(n) && **c > before.get(*n).copied().unwrap_or(0))
        .map(|(n, c)| format!("{n} {}->{c}", before.get(n).copied().unwrap_or(0)))
        .collect::<Vec<_>>()
        .join(", ")
}

fn describe(status: Option<ExitStatus>) -> String {
    match status {
        None => "running".into(),
        Some(s) => match (s.code(), s.signal()) {
            (Some(c), _) => format!("exit {c}"),
            (_, Some(sig)) => format!("signal {sig}"),
            _ => "unknown".into(),
        },
    }
}

/// A scenario being run.
pub struct Scn {
    /// Its name.
    pub name: String,
    /// Its directory of logs.
    pub dir: PathBuf,
    /// The level.
    pub level: Level,
    /// Its seed.
    pub seed: u64,
    /// Its random numbers.
    pub rng: Rng,
    /// The directory of its domain.
    pub domain_dir: PathBuf,
    /// The number of its domain (the same on every machine).
    pub domain_id: u32,
    machines: Vec<Machine>,
    /// The processes it started.
    pub procs: Vec<Proc>,
    /// What it found.
    pub checks: Vec<Check>,
    /// What it measured.
    pub metrics: Vec<(String, Value)>,
    /// What it could not try.
    pub untested: Vec<String>,
    bench: Bench,
    start: Instant,
    deadline: Instant,
    watched: Arc<Mutex<Watched>>,
    steady: (Option<f64>, Option<f64>),
    // Within the steady window, spans where what a process holds may rightly dip (a cut link
    // takes the bridges of the other side away until it is back), left out of the judgement.
    unsettled: Vec<(f64, f64)>,
    cromd_runs: u32,
    // Descriptors a process may hold more after warm-up, by name: one per live process
    // where it watches them (the daemon holds a pidfd per process).
    fd_slack: HashMap<String, u64>,
}

impl Scn {
    /// A scenario with a domain of its own and `budget` in all; the domain lives in `base`.
    pub fn new(bench: &Bench, name: &str, budget: Duration, base: &Path) -> Result<Scn, String> {
        let dir = bench.out.join(name);
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        let pid = std::process::id();
        let domain_dir = base.join(format!("crom-stress-{pid}-{name}"));
        let _ = std::fs::remove_dir_all(&domain_dir);
        let domain_id = 150 + pid % 50;
        let domain = crom::Domain::with_dir(domain_id, &domain_dir).map_err(|e| e.to_string())?;
        domain.ensure_private().map_err(|e| e.to_string())?;
        let seed =
            bench.seed ^ crate::wire::splitmix(name.bytes().fold(0u64, |h, b| h.wrapping_mul(31) ^ u64::from(b)));
        let seed = seed >> 1;
        let start = Instant::now();
        let deadline = start + budget;
        let watched = Arc::new(Mutex::new(Watched::default()));
        // The sampler, and the last watchdog: past the budget and a grace, every process
        // started is killed and the bench ends.
        let (w, hard, log) = (watched.clone(), deadline + Duration::from_secs(60), dir.join("watchdog.txt"));
        let sampler = crom::Worker::spawn("sampler", move |_| loop {
            std::thread::sleep(Duration::from_millis(200));
            let mut g = w.lock().unwrap_or_else(|e| e.into_inner());
            if g.done {
                return;
            }
            let t = start.elapsed().as_secs_f64();
            let pids = g.pids.clone();
            for (name, pid) in pids {
                if let Some(s) = proc_sample(pid, t) {
                    g.samples.entry(name).or_default().push(s);
                }
            }
            if Instant::now() > hard {
                for (_, pid) in &g.pids {
                    let _ = crom::signals::ask(*pid, true);
                }
                let _ = std::fs::write(&log, "the scenario outlived its budget: every process killed\n");
                eprintln!("crom_stress: watchdog: scenario past its budget; see {}", log.display());
                std::process::exit(4);
            }
        })
        .map_err(|e| format!("cannot start the sampler: {e}"))?;
        // It leaves by itself once the scenario is done: never joined.
        std::mem::forget(sampler);
        Ok(Scn {
            name: name.to_string(),
            dir,
            level: bench.level,
            seed,
            rng: Rng::new(seed),
            domain_dir: domain_dir.clone(),
            domain_id,
            machines: vec![Machine {
                name: String::new(),
                dir: domain_dir,
                domain,
                wrapper: Vec::new(),
                env: Vec::new(),
                cromd: None,
            }],
            procs: Vec::new(),
            checks: Vec::new(),
            metrics: Vec::new(),
            untested: Vec::new(),
            bench: bench.clone(),
            start,
            deadline,
            watched,
            steady: (None, None),
            unsettled: Vec::new(),
            cromd_runs: 0,
            fd_slack: HashMap::new(),
        })
    }

    /// Whether it runs at the full level.
    pub fn full(&self) -> bool {
        self.level == Level::Full
    }

    /// Its domain.
    pub fn domain(&self) -> crom::Domain {
        self.machines[0].domain.clone()
    }

    /// Adds machine `name`: a domain of the same number in a directory of its own, beside
    /// the scenario's; its index.
    pub fn add_machine(&mut self, name: &str) -> Result<usize, String> {
        let base = self.domain_dir.parent().map(Path::to_path_buf).unwrap_or_default();
        let dir = base.join(format!("crom-stress-{}-{}-{name}", std::process::id(), self.name));
        let _ = std::fs::remove_dir_all(&dir);
        let domain = crom::Domain::with_dir(self.domain_id, &dir).map_err(|e| e.to_string())?;
        domain.ensure_private().map_err(|e| e.to_string())?;
        self.machines.push(Machine {
            name: name.to_string(),
            dir,
            domain,
            wrapper: Vec::new(),
            env: Vec::new(),
            cromd: None,
        });
        Ok(self.machines.len() - 1)
    }

    /// Machine `m` starts its programs through `wrapper` (as `nsenter ... --`), with `env`
    /// over the scenario's environment; `name` names it in the report.
    pub fn place(&mut self, m: usize, name: &str, wrapper: Vec<String>, env: &[(&str, String)]) {
        let mach = &mut self.machines[m];
        mach.name = name.to_string();
        mach.wrapper = wrapper;
        mach.env = env.iter().map(|(k, v)| (k.to_string(), v.clone())).collect();
    }

    /// The domain of machine `m`.
    pub fn domain_of(&self, m: usize) -> crom::Domain {
        self.machines[m].domain.clone()
    }

    /// The time left of its budget.
    pub fn left(&self) -> Duration {
        self.deadline.saturating_duration_since(Instant::now())
    }

    // `program` started on machine `m`, through its wrapper and then `more`, with the
    // environment of the scenario and of the machine.
    fn command(&self, m: usize, more: &[String], program: &Path) -> Command {
        let mach = &self.machines[m];
        let wrapper: Vec<&String> = mach.wrapper.iter().chain(more).collect();
        let mut c = match wrapper.split_first() {
            Some((first, rest)) => {
                let mut c = Command::new(first);
                c.args(rest).arg(program);
                c
            }
            None => Command::new(program),
        };
        c.env("CROM_SHM_DIR", &mach.dir)
            .env("ROS_DOMAIN_ID", self.domain_id.to_string())
            .env("CROM_AUTOSTART", "0")
            .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
            .env("CROM_SECURITY_DIR", self.dir.join("no-security"))
            .env_remove("ZENOH_SESSION_CONFIG_URI")
            .env_remove("ZENOH_CONFIG_OVERRIDE");
        for (k, v) in &mach.env {
            c.env(k, v);
        }
        c
    }

    /// Starts a worker `role` with `args`; its index.
    pub fn spawn(&mut self, name: &str, role: &str, args: Value) -> Result<usize, String> {
        self.spawn_with(name, role, args, &[], &[])
    }

    /// Like `spawn`, run through `wrapper` (as `prlimit ... --`) and with more environment.
    pub fn spawn_with(
        &mut self,
        name: &str,
        role: &str,
        args: Value,
        wrapper: &[String],
        env: &[(&str, &str)],
    ) -> Result<usize, String> {
        self.spawn_full(0, name, role, args, wrapper, env)
    }

    /// Starts a worker `role` with `args` on machine `m`; its index.
    pub fn spawn_on(&mut self, m: usize, name: &str, role: &str, args: Value) -> Result<usize, String> {
        self.spawn_full(m, name, role, args, &[], &[])
    }

    fn spawn_full(
        &mut self,
        m: usize,
        name: &str,
        role: &str,
        args: Value,
        wrapper: &[String],
        env: &[(&str, &str)],
    ) -> Result<usize, String> {
        let log = self.dir.join(format!("{name}.jsonl"));
        let mut fields = match args {
            Value::Obj(f) => f,
            _ => Vec::new(),
        };
        fields.push(("name".into(), text(name)));
        fields.push(("log".into(), text(log.to_string_lossy())));
        fields.push(("life".into(), int(self.left().as_secs() + 30)));
        if !fields.iter().any(|(k, _)| k == "seed") {
            fields.push(("seed".into(), int(self.rng.next_u64() >> 1)));
        }
        let json = Value::Obj(fields).line();
        let mut c = self.command(m, wrapper, &self.bench.exe.clone());
        c.args(["worker", role, json.trim_end()]);
        for (k, v) in env {
            c.env(k, v);
        }
        self.start(name, c, log, false)
    }

    /// Starts a program of another kind on machine `m` (a router, a ROS 2 node): `argv` with
    /// more environment; what it prints is read as a worker's lines, and it is told to stop
    /// with SIGTERM. Its index.
    pub fn program_on(
        &mut self,
        m: usize,
        name: &str,
        argv: &[String],
        env: &[(&str, String)],
    ) -> Result<usize, String> {
        let (program, args) = argv.split_first().ok_or("no program")?;
        let mut c = self.command(m, &[], Path::new(program));
        c.args(args);
        for (k, v) in env {
            c.env(k, v);
        }
        let log = self.dir.join(format!("{name}.jsonl"));
        self.start(name, c, log, true)
    }

    fn start(&mut self, name: &str, mut c: Command, log: PathBuf, by_signal: bool) -> Result<usize, String> {
        let err = self.dir.join(format!("{name}.err"));
        let stderr = std::fs::File::create(&err).map_err(|e| e.to_string())?;
        c.stdin(Stdio::piped()).stdout(Stdio::piped()).stderr(stderr).process_group(0);
        let mut child = c.spawn().map_err(|e| format!("cannot start {name}: {e}"))?;
        let pid = child.id();
        let stdin = child.stdin.take();
        let (tx, rx) = channel();
        if let Some(out) = child.stdout.take() {
            let reader = crom::Worker::spawn("worker-out", move |_| {
                for line in BufReader::new(out).lines() {
                    let Ok(l) = line else { break };
                    if tx.send(l).is_err() {
                        break;
                    }
                }
            })
            .map_err(|e| format!("cannot read {name}: {e}"))?;
            // Blocked on the pipe until the worker ends: never joined.
            std::mem::forget(reader);
        }
        self.watch(name, pid);
        self.procs.push(Proc {
            name: name.to_string(),
            child,
            stdin,
            lines: rx,
            seen: Vec::new(),
            log,
            pid,
            killed: false,
            hung: false,
            status: None,
            by_signal,
        });
        Ok(self.procs.len() - 1)
    }

    fn watch(&self, name: &str, pid: u32) {
        let mut g = self.watched.lock().unwrap_or_else(|e| e.into_inner());
        g.pids.push((name.to_string(), pid));
    }

    fn unwatch(&self, pid: u32) {
        let mut g = self.watched.lock().unwrap_or_else(|e| e.into_inner());
        g.pids.retain(|(_, p)| *p != pid);
    }

    /// Sends a command to worker `i`.
    pub fn send(&mut self, i: usize, cmd: &str) {
        if let Some(stdin) = self.procs[i].stdin.as_mut() {
            let _ = writeln!(stdin, "{cmd}");
            let _ = stdin.flush();
        }
    }

    /// Sends a command to several workers.
    pub fn send_all(&mut self, which: &[usize], cmd: &str) {
        for &i in which {
            self.send(i, cmd);
        }
    }

    /// Waits for a line of worker `i` that starts with `prefix`, at most `timeout`.
    pub fn expect(&mut self, i: usize, prefix: &str, timeout: Duration) -> Result<String, String> {
        let deadline = (Instant::now() + timeout).min(self.deadline);
        loop {
            let p = &mut self.procs[i];
            if let Some(at) = p.seen.iter().position(|l| l.starts_with(prefix)) {
                return Ok(p.seen.remove(at));
            }
            match p.lines.recv_timeout(Duration::from_millis(20)) {
                Ok(line) => {
                    if line.starts_with("fatal") {
                        return Err(format!("{}: {line}", p.name));
                    }
                    p.seen.push(line);
                    continue;
                }
                Err(_) => {
                    if let Ok(Some(s)) = p.child.try_wait() {
                        // What it said before it ended still counts.
                        while let Ok(line) = p.lines.try_recv() {
                            p.seen.push(line);
                        }
                        if let Some(at) = p.seen.iter().position(|l| l.starts_with(prefix)) {
                            return Ok(p.seen.remove(at));
                        }
                        p.status = Some(s);
                        return Err(format!("{} ended ({}) before saying '{prefix}'", p.name, describe(Some(s))));
                    }
                }
            }
            if Instant::now() >= deadline {
                let why = if deadline >= self.deadline { "the scenario budget ran out" } else { "timed out" };
                return Err(format!("{}: {why} waiting for '{prefix}' ({:?})", self.procs[i].name, timeout));
            }
        }
    }

    /// Waits for `prefix` from every worker of `which`.
    pub fn expect_all(&mut self, which: &[usize], prefix: &str, timeout: Duration) -> Result<(), String> {
        let deadline = Instant::now() + timeout;
        for &i in which {
            self.expect(i, prefix, deadline.saturating_duration_since(Instant::now()))?;
        }
        Ok(())
    }

    /// Tells worker `i` to exit and waits at most `timeout`; whether it ended cleanly.
    /// One that does not end is killed and counted as hung.
    pub fn stop(&mut self, i: usize, timeout: Duration) -> bool {
        self.tell_to_end(i);
        let deadline = Instant::now() + timeout;
        while self.alive(i) && Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(5));
        }
        if self.alive(i) {
            let p = &mut self.procs[i];
            let _ = p.child.kill();
            p.status = p.child.wait().ok();
            p.hung = true;
        }
        let pid = self.procs[i].pid;
        self.unwatch(pid);
        self.procs[i].ended_cleanly()
    }

    // A worker is told on its stdin; a program of another kind with SIGTERM.
    fn tell_to_end(&mut self, i: usize) {
        if self.procs[i].by_signal {
            if self.procs[i].status.is_none() {
                let _ = crom::signals::ask(self.procs[i].pid, false);
            }
        } else {
            self.send(i, "exit");
        }
        self.procs[i].stdin = None;
    }

    /// What worker `i` says of itself now (`status`).
    pub fn status(&mut self, i: usize) -> Result<Value, String> {
        self.send(i, "status");
        let line = self.expect(i, "status ", Duration::from_secs(10))?;
        jsonl::parse(&line["status ".len()..])
    }

    /// Fails if any of `which` is no longer running.
    pub fn all_alive(&mut self, which: &[usize]) -> Result<(), String> {
        for &i in which {
            if !self.alive(i) {
                let p = &self.procs[i];
                return Err(format!("{} ended unasked ({})", p.name, describe(p.status)));
            }
        }
        Ok(())
    }

    /// Sleeps `d`, failing as soon as any of `which` ends unasked.
    pub fn run_for(&mut self, d: Duration, which: &[usize]) -> Result<(), String> {
        let deadline = Instant::now() + d;
        while Instant::now() < deadline {
            self.all_alive(which)?;
            if Instant::now() >= self.deadline {
                return Err("the scenario budget ran out".into());
            }
            std::thread::sleep(Duration::from_millis(50).min(deadline.saturating_duration_since(Instant::now())));
        }
        self.all_alive(which)
    }

    /// Whether worker `i` still runs.
    pub fn alive(&mut self, i: usize) -> bool {
        let p = &mut self.procs[i];
        if p.status.is_some() {
            return false;
        }
        match p.child.try_wait() {
            Ok(Some(s)) => {
                p.status = Some(s);
                false
            }
            _ => true,
        }
    }

    /// Kills worker `i` at once (SIGKILL), on purpose.
    pub fn kill(&mut self, i: usize) {
        let p = &mut self.procs[i];
        if p.status.is_none() {
            let _ = p.child.kill();
            p.status = p.child.wait().ok();
            p.killed = true;
        }
        p.stdin = None;
        let pid = p.pid;
        self.unwatch(pid);
    }

    /// Tells every worker still running to exit and waits; one that does not end in
    /// `timeout` is killed and counted as hung.
    pub fn stop_all(&mut self, timeout: Duration) {
        for i in 0..self.procs.len() {
            if self.procs[i].status.is_none() {
                self.tell_to_end(i);
            }
        }
        let deadline = Instant::now() + timeout;
        for i in 0..self.procs.len() {
            while self.alive(i) && Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(10));
            }
            if self.alive(i) {
                let p = &mut self.procs[i];
                let _ = p.child.kill();
                p.status = p.child.wait().ok();
                p.hung = true;
            }
            let pid = self.procs[i].pid;
            self.unwatch(pid);
        }
    }

    /// The summary event (`summary` or `final`) of worker `i`.
    pub fn event(&self, i: usize, ev: &str) -> Option<Value> {
        jsonl::last(&self.procs[i].log, ev)
    }

    /// Records an invariant.
    pub fn check(&mut self, name: &str, ok: bool, detail: impl Into<String>) {
        self.checks.push(Check { name: name.to_string(), ok, detail: detail.into() });
    }

    /// Records a measure.
    pub fn metric(&mut self, name: &str, v: Value) {
        self.metrics.push((name.to_string(), v));
    }

    /// Process `name` holds descriptors per live process it watches or serves (a server, the
    /// reply topic of each client, D-171): while they come and go, its descriptors may differ
    /// by `n`.
    pub fn fds_follow_processes(&mut self, name: &str, n: u64) {
        self.fd_slack.insert(name.to_string(), n);
    }

    /// Process `name` checks its own descriptors where they must not grow (between the
    /// lives of what it makes and drops): sampled at any moment, they say nothing.
    pub fn fds_checked_inside(&mut self, name: &str) {
        self.fd_slack.insert(name.to_string(), u64::MAX / 2);
    }

    /// From now on resources must not grow.
    pub fn steady_from_now(&mut self) {
        self.steady.0 = Some(self.start.elapsed().as_secs_f64());
    }

    /// Until now resources had to stay.
    pub fn steady_until_now(&mut self) {
        self.steady.1 = Some(self.start.elapsed().as_secs_f64());
    }

    /// From `from` to `to` ago (durations before now), what processes hold may rightly come
    /// and go: left out of the resource check.
    pub fn unsettled(&mut self, from_ago: Duration, to_ago: Duration) {
        let now = self.start.elapsed().as_secs_f64();
        self.unsettled.push((now - from_ago.as_secs_f64(), now - to_ago.as_secs_f64()));
    }

    /// Starts cromd for its domain, and waits until it holds it.
    pub fn start_cromd(&mut self) -> Result<(), String> {
        self.start_cromd_on(0)
    }

    // The name of machine `m`'s daemon among the processes sampled.
    fn cromd_name(&self, m: usize) -> String {
        if m == 0 {
            "cromd".to_string()
        } else {
            format!("cromd@{}", self.machines[m].name)
        }
    }

    /// Starts cromd for the domain of machine `m`, and waits until it holds it.
    pub fn start_cromd_on(&mut self, m: usize) -> Result<(), String> {
        let path = self.bench.cromd.clone().ok_or("no cromd found (cargo build -p cromd, or --cromd PATH)")?;
        self.cromd_runs += 1;
        let log = self.dir.join(format!("cromd-{}.log", self.cromd_runs));
        let out = std::fs::File::create(&log).map_err(|e| e.to_string())?;
        let err = out.try_clone().map_err(|e| e.to_string())?;
        let mut c = self.command(m, &[], &path);
        c.stdin(Stdio::null()).stdout(out).stderr(err).process_group(0);
        let mut child = c.spawn().map_err(|e| format!("cannot start cromd: {e}"))?;
        let domain = self.domain_of(m);
        let deadline = Instant::now() + Duration::from_secs(15);
        loop {
            if let Ok(Some(s)) = child.try_wait() {
                return Err(format!("cromd ended at once ({}); see {}", describe(Some(s)), log.display()));
            }
            if crom::daemon::held(&domain) && crom::daemon::running(&domain, Duration::ZERO).ok().flatten().is_some() {
                break;
            }
            if Instant::now() > deadline {
                let _ = child.kill();
                let _ = child.wait();
                return Err("cromd did not take its domain in 15 s".into());
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        self.watch(&self.cromd_name(m), child.id());
        self.machines[m].cromd = Some(child);
        Ok(())
    }

    /// Kills cromd at once (SIGKILL).
    pub fn kill_cromd(&mut self) {
        self.kill_cromd_on(0);
    }

    /// Kills the cromd of machine `m` at once (SIGKILL).
    pub fn kill_cromd_on(&mut self, m: usize) {
        if let Some(mut c) = self.machines[m].cromd.take() {
            let _ = c.kill();
            let _ = c.wait();
            self.unwatch(c.id());
        }
    }

    /// Asks cromd to stop (SIGTERM); whether it did in time.
    pub fn stop_cromd(&mut self) -> bool {
        self.stop_cromd_on(0)
    }

    /// Asks the cromd of machine `m` to stop (SIGTERM); whether it did in time.
    pub fn stop_cromd_on(&mut self, m: usize) -> bool {
        let Some(mut c) = self.machines[m].cromd.take() else { return true };
        self.unwatch(c.id());
        let _ = crom::signals::ask(c.id(), false);
        let deadline = Instant::now() + Duration::from_secs(10);
        while Instant::now() < deadline {
            if let Ok(Some(_)) = c.try_wait() {
                return true;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        let _ = c.kill();
        let _ = c.wait();
        false
    }

    /// Whether the cromd of machine `m` runs.
    pub fn cromd_running_on(&mut self, m: usize) -> bool {
        match self.machines[m].cromd.as_mut() {
            Some(c) => matches!(c.try_wait(), Ok(None)),
            None => false,
        }
    }

    /// What is left in the domain of machine `m` that is not a file of the domain itself.
    fn leftovers_of(&self, m: usize) -> Vec<String> {
        let mut out = Vec::new();
        let dir = &self.machines[m].dir;
        walk(dir, dir, &mut out);
        out
    }

    /// Waits up to `timeout` for the domain to hold nothing left; what is still there.
    pub fn wait_clean(&mut self, timeout: Duration) -> Vec<String> {
        self.wait_clean_but(0, timeout, None)
    }

    // The same on machine `m`, leaving out what the live process `pid` (the daemon) has of
    // its own.
    fn wait_clean_but(&mut self, m: usize, timeout: Duration, pid: Option<u32>) -> Vec<String> {
        let own = |path: &String| {
            let base = path.rsplit('/').next().unwrap_or(path);
            pid.is_some_and(|p| base.starts_with(&format!("{p}-")) || base.contains(&format!("%23{p}-")))
        };
        let deadline = Instant::now() + timeout;
        loop {
            let mut left = self.leftovers_of(m);
            left.retain(|l| !own(l));
            if left.is_empty() || Instant::now() >= deadline {
                return left;
            }
            std::thread::sleep(Duration::from_millis(100));
        }
    }

    // An invariant of machine `m`: named as it is with one machine, with the machine's name
    // when there are more.
    fn on_machine(&self, m: usize, name: &str) -> String {
        if self.machines.len() == 1 {
            name.to_string()
        } else {
            format!("{name} ({})", self.machines[m].name)
        }
    }

    /// Ends the scenario: stops what runs, checks what every scenario checks and writes
    /// the report; whether every invariant held.
    pub fn finish(mut self, ran: Result<(), String>) -> bool {
        if let Err(e) = &ran {
            self.check("the scenario ran to its end", false, e.clone());
        }
        self.stop_all(Duration::from_secs(10));
        // Every process ended when told, and none crashed.
        let mut bad = Vec::new();
        for p in &self.procs {
            if p.killed {
                continue;
            }
            let clean = p.ended_cleanly();
            if p.hung {
                bad.push(format!("{} hung (killed)", p.name));
            } else if !clean {
                bad.push(format!("{} {}", p.name, describe(p.status)));
            }
        }
        let n = self.procs.iter().filter(|p| !p.killed).count();
        self.check(
            "every process ended cleanly when told",
            bad.is_empty(),
            if bad.is_empty() { format!("{n} processes") } else { bad.join("; ") },
        );
        self.resources();
        let mut all_left = Vec::new();
        for m in 0..self.machines.len() {
            // The daemon cleans after the killed ones; then it leaves, and nothing is left.
            if self.cromd_running_on(m) {
                // What the daemon has of its own while it runs (its outputs, its pages) is not left.
                let daemon = self.machines[m].cromd.as_ref().map(Child::id);
                let left = self.wait_clean_but(m, Duration::from_secs(15), daemon);
                let name = self.on_machine(m, "the daemon cleaned the domain after the processes");
                self.check(
                    &name,
                    left.is_empty(),
                    if left.is_empty() { "nothing left".to_string() } else { summarize(&left) },
                );
                let stopped = self.stop_cromd_on(m);
                let name = self.on_machine(m, "cromd stopped when asked");
                self.check(&name, stopped, if stopped { "" } else { "killed after 10 s" });
            }
            let left = self.wait_clean_but(m, Duration::from_secs(2), None);
            let name = self.on_machine(m, "nothing left in the domain directory");
            self.check(
                &name,
                left.is_empty(),
                if left.is_empty() { "nothing left".to_string() } else { summarize(&left) },
            );
            all_left.extend(left);
        }
        {
            let mut g = self.watched.lock().unwrap_or_else(|e| e.into_inner());
            g.done = true;
        }
        let ok = self.checks.iter().all(|c| c.ok);
        self.write_report(ok, &all_left);
        for m in &self.machines {
            let _ = std::fs::remove_dir_all(&m.dir);
        }
        ok
    }

    // RSS, descriptors and threads stop growing after warm-up, by the growth rule of the
    // resource watcher (`watch.rs`): the floor of each half of the steady part. A sample taken
    // at any moment also counts what is held a moment (a file being written, a round of the
    // discoverer, a request served): the highest samples said those, not a leak.
    fn resources(&mut self) {
        let (Some(from), Some(until)) = self.steady else { return };
        let samples = self.watched.lock().unwrap_or_else(|e| e.into_inner()).samples.clone();
        let mut bad = Vec::new();
        let (mut most_rss, mut most_fds, mut tried) = (0u64, 0u64, 0usize);
        for (name, s) in &samples {
            // Its own warm-up too, as the resource watcher does: a process started late (the
            // daemon, started with the storm) warms as long.
            let Some(first) = s.first() else { continue };
            let from = from.max(first.t + from);
            let settled = |t: f64| !self.unsettled.iter().any(|(a, b)| t >= *a && t <= *b);
            let window: Vec<&Sample> = s.iter().filter(|x| x.t >= from && x.t <= until && settled(x.t)).collect();
            if window.len() < 6 {
                continue;
            }
            tried += 1;
            let halves =
                |f: fn(&Sample) -> u64| crate::watch::floors(&window.iter().map(|x| f(x)).collect::<Vec<_>>(), 2);
            most_rss = most_rss.max(window.iter().map(|x| x.rss_kb).max().unwrap_or(0));
            most_fds = most_fds.max(window.iter().map(|x| x.fds).max().unwrap_or(0));
            let none = None::<fn(u64) -> u64>;
            if let Some(why) = crate::watch::grows(&halves(|x| x.rss_kb), |f| (f / 5).max(16 * 1024), none) {
                bad.push(format!("{name}: RSS KiB {why}"));
            }
            let slack = 2 + self.fd_slack.get(name).copied().unwrap_or(0);
            if let Some(why) = crate::watch::grows(&halves(|x| x.fds), |_| slack, none) {
                bad.push(format!("{name}: descriptors {why} ({})", grew_by_name(&window, |n| n.starts_with("fd "))));
            }
            if let Some(why) = crate::watch::grows(&halves(|x| x.threads), |_| 1, none) {
                bad.push(format!("{name}: threads {why} ({})", grew_by_name(&window, |n| !n.starts_with("fd "))));
            }
        }
        self.metric("max_rss_kib", int(most_rss));
        self.metric("max_fds", int(most_fds));
        bad.sort();
        self.check(
            "RSS, descriptors and threads stop growing after warm-up",
            bad.is_empty(),
            if bad.is_empty() { format!("{tried} processes sampled") } else { bad.join("; ") },
        );
    }

    fn write_report(&self, ok: bool, left: &[String]) {
        let level = if self.full() { "full" } else { "quick" };
        let mut t = String::new();
        t.push_str(&format!(
            "scenario {} level {level} --seed {} : {}\n",
            self.name,
            self.bench.seed,
            if ok { "PASS" } else { "FAIL" }
        ));
        t.push_str(&format!("time {:.1} s\n", self.start.elapsed().as_secs_f64()));
        for c in &self.checks {
            t.push_str(&format!("  [{}] {}: {}\n", if c.ok { "ok" } else { "FAIL" }, c.name, c.detail));
        }
        for (k, v) in &self.metrics {
            t.push_str(&format!("  {k} = {}\n", v.line().trim_end()));
        }
        for u in &self.untested {
            t.push_str(&format!("  untested: {u}\n"));
        }
        if !left.is_empty() {
            t.push_str("  left in the domain:\n");
            for l in left {
                t.push_str(&format!("    {l}\n"));
            }
        }
        if !ok {
            t.push_str(&format!("  logs kept in {}\n", self.dir.display()));
        }
        let _ = std::fs::write(self.dir.join("report.txt"), &t);
        let json = Value::obj(vec![
            ("scenario", text(self.name.clone())),
            ("level", text(level)),
            ("seed", int(self.bench.seed)),
            ("scenario_seed", int(self.seed)),
            ("pass", Value::Bool(ok)),
            ("secs", Value::Num(self.start.elapsed().as_secs_f64())),
            (
                "checks",
                Value::List(
                    self.checks
                        .iter()
                        .map(|c| {
                            Value::obj(vec![
                                ("name", text(c.name.clone())),
                                ("ok", Value::Bool(c.ok)),
                                ("detail", text(c.detail.clone())),
                            ])
                        })
                        .collect(),
                ),
            ),
            ("metrics", Value::Obj(self.metrics.clone())),
            ("untested", Value::List(self.untested.iter().cloned().map(text).collect())),
            ("left", Value::List(left.iter().cloned().map(text).collect())),
        ]);
        let _ = std::fs::write(self.dir.join("report.json"), json.line());
        print!("{t}");
    }
}

impl Drop for Scn {
    fn drop(&mut self) {
        // Whatever happened, nothing of ours stays running.
        for p in &mut self.procs {
            if p.status.is_none() {
                let _ = p.child.kill();
                let _ = p.child.wait();
            }
        }
        for m in 0..self.machines.len() {
            self.kill_cromd_on(m);
        }
        let mut g = self.watched.lock().unwrap_or_else(|e| e.into_inner());
        g.done = true;
    }
}

fn summarize(left: &[String]) -> String {
    let shown: Vec<&str> = left.iter().take(8).map(String::as_str).collect();
    format!("{} left: {}{}", left.len(), shown.join(", "), if left.len() > 8 { ", ..." } else { "" })
}

// A file of the domain, or the lock kept beside one changed in place (`crom_shm::files`):
// a lock file is never taken away, by design (removing it would race whoever takes it).
// As `crom_shm::files::WRITING` names it.
const WRITING: &str = ".writing";

fn is_domain_file(file: &str, name: &str) -> bool {
    name == file || name.strip_suffix(WRITING).is_some_and(|f| f == file)
}

fn walk(root: &Path, dir: &Path, out: &mut Vec<String>) {
    let Ok(entries) = std::fs::read_dir(dir) else { return };
    for e in entries.flatten() {
        let path = e.path();
        let name = e.file_name().to_string_lossy().into_owned();
        let top = dir == root;
        let is_dir = e.file_type().map(|t| t.is_dir()).unwrap_or(false);
        if is_dir {
            // What the daemon keeps on purpose.
            if top && name == "audit.kept" {
                continue;
            }
            walk(root, &path, out);
        } else if !(top && crom::Domain::FILES.iter().any(|f| is_domain_file(f.name, &name))) {
            out.push(path.strip_prefix(root).unwrap_or(&path).to_string_lossy().into_owned());
        }
    }
}
