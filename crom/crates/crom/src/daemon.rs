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

//! Starting the daemon of a domain when a component finds none.
//!
//! Components talk to each other without `cromd`; it is what makes them visible to
//! ROS 2 and cleans up after the ones that die. So that nobody has to remember to
//! run it, the first component of a domain starts it, and it leaves by itself when
//! the domain has been empty for a while. `CROM_AUTOSTART=0` turns this off: a
//! deployed system starts its daemon explicitly.
//!
//! Nothing here can fail a component: if the daemon cannot be started, the component
//! works exactly as it does without one.

use crom_core::domain::Domain;
use crom_core::graph::GraphSnapshot;
use crom_shm::FileLock;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

/// Environment variable that turns autostart off (`0`).
pub const AUTOSTART: &str = "CROM_AUTOSTART";
/// Environment variable with the path of the daemon, for when it is not installed
/// where it is looked for.
pub const PROGRAM: &str = "CROM_CROMD";

fn is_program(path: &Path) -> bool {
    use std::os::unix::fs::PermissionsExt;
    std::fs::metadata(path).is_ok_and(|m| m.is_file() && m.permissions().mode() & 0o111 != 0)
}

/// Where the daemon is: `CROM_CROMD`, the `crom` package of the ROS environment, next
/// to this program, or the `PATH`.
pub fn find_program() -> Option<PathBuf> {
    if let Some(path) = std::env::var_os(PROGRAM) {
        let path = PathBuf::from(path);
        return is_program(&path).then_some(path);
    }
    let mut candidates: Vec<PathBuf> = Vec::new();
    for variable in ["AMENT_PREFIX_PATH", "CONDA_PREFIX"] {
        if let Some(value) = std::env::var_os(variable) {
            candidates.extend(std::env::split_paths(&value).map(|p| p.join("lib/crom/cromd")));
        }
    }
    if let Some(dir) = std::env::current_exe().ok().and_then(|exe| exe.parent().map(Path::to_path_buf)) {
        // Installed as lib/<package>/<program>, or built next to it.
        candidates.push(dir.join("../crom/cromd"));
        candidates.push(dir.join("cromd"));
    }
    if let Some(value) = std::env::var_os("PATH") {
        candidates.extend(std::env::split_paths(&value).map(|p| p.join("cromd")));
    }
    candidates.into_iter().find(|p| p.is_absolute() && is_program(p))
}

/// Tells the daemon of `domain` that something it looks at changed (D-96): it sleeps until
/// told. The one way every tool and component rings it (D-118).
pub fn tell(domain: &Domain) {
    // A domain that is gone is not made again to be told.
    if let Ok(bell) = crom_shm::Epoch::open(domain.shm_dir()) {
        bell.ring_daemon();
    }
}

/// Starts the daemon of `domain` unless one is running. Returns whether it started one.
pub fn ensure_running(domain: &Domain) -> bool {
    if !crom_shm::env::var_flag(AUTOSTART, true) {
        return false;
    }
    // Held by the daemon while it lives. If two components look at once, both start
    // one and the second leaves at once: the lock admits a single daemon.
    if FileLock::is_held(&domain.daemon_lock()).unwrap_or(true) {
        return false;
    }
    start(domain).is_ok()
}

/// A tool that looks outside this machine, while it looks (D-191): `crom ps`, `crom graph`,
/// Crom Manager, through [`crate::system::answer`] and [`crate::system::Watch`]. It keeps
/// the daemon of the domain: a daemon started on demand stays while a lease lives, and leaves
/// a while after the last (`CROM_IDLE_EXIT`, 30 s). [`Observing::start`] also starts one. The lease is a file named after this process and its start
/// (`<pid>-<start>-<n>`): one whose process is gone, even killed, keeps nothing, and the
/// sweep takes it away. Nothing is renewed while it lives: no timer, no polling.
#[derive(Debug)]
pub struct Observing {
    domain: Domain,
    lease: Option<PathBuf>,
    started: bool,
}

impl Observing {
    /// Looks outside `domain`, keeping the daemon that serves it, if one does. If the lease
    /// cannot be written, the domain is looked at all the same: the daemon then counts from
    /// when it was last used.
    pub fn keep(domain: &Domain) -> Observing {
        static MADE: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let _ = domain.ensure_private();
        let me = crom_shm::Identity::me();
        let n = MADE.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let path = domain.observers_dir().join(format!("{}-{}-{n}", me.pid, me.start));
        let lease = std::fs::write(&path, b"").ok().map(|()| path);
        Observing { domain: domain.clone(), lease, started: false }
    }

    /// [`Observing::keep`], and starts the daemon if none serves the domain, as a component
    /// does (`CROM_AUTOSTART=0` says no): what the `crom` commands that look outside do.
    pub fn start(domain: &Domain) -> Observing {
        let mut observing = Observing::keep(domain);
        observing.started = ensure_running(domain);
        observing
    }

    /// As a component does: [`Observing::start`] for the domain the environment names (a
    /// tool watching the system of the user, Crom Manager), [`Observing::keep`] for one
    /// given explicitly (a domain of its own, a test).
    pub fn looking(domain: &Domain) -> Observing {
        if named_by_environment(domain) {
            Observing::start(domain)
        } else {
            Observing::keep(domain)
        }
    }

    /// Whether it started the daemon.
    #[must_use]
    pub fn started(&self) -> bool {
        self.started
    }

    /// A daemon it started is ready once it says whether it reaches the router and, if it
    /// does, a moment later (what is outside arrives right after): waited for at most
    /// `within`. One that was there already is not waited for.
    pub fn wait_ready(&self, within: Duration) {
        if !self.started {
            return;
        }
        let end = Instant::now() + within;
        while Instant::now() < end {
            if crate::daemon_state::NetworkStatus::read(&self.domain).is_some_and(|n| n.reached) {
                std::thread::sleep(Duration::from_millis(700).min(end.saturating_duration_since(Instant::now())));
                return;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
    }
}

impl Drop for Observing {
    fn drop(&mut self) {
        if let Some(lease) = &self.lease {
            let _ = std::fs::remove_file(lease);
        }
    }
}

/// Whether `domain` is the one the environment names (`ROS_DOMAIN_ID`, `CROM_SHM_DIR`): the
/// user's, for which a daemon is started on demand.
#[must_use]
pub fn named_by_environment(domain: &Domain) -> bool {
    Domain::from_env().is_ok_and(|named| named == *domain)
}

/// Whether a tool looks outside `domain` now, or began or ended looking less than `within`
/// ago: a command shorter than the daemon's look is still seen, and the daemon stays a while
/// after the last (D-191). Making or taking away a lease changes the time of the directory.
pub fn looked_within(domain: &Domain, within: Duration) -> bool {
    !observers(domain).is_empty()
        || std::fs::metadata(domain.observers_dir())
            .and_then(|m| m.modified())
            .ok()
            .and_then(|at| at.elapsed().ok())
            .is_some_and(|ago| ago < within)
}

/// The processes of the tools that look outside `domain` now, by their live leases.
pub fn observers(domain: &Domain) -> std::collections::BTreeSet<u32> {
    let Ok(entries) = std::fs::read_dir(domain.observers_dir()) else { return std::collections::BTreeSet::new() };
    entries
        .flatten()
        .filter_map(|e| lease_of(&e.file_name().to_string_lossy()))
        .filter(|p| p.alive())
        .map(|p| p.pid)
        .collect()
}

/// Takes away the leases of processes that are gone (the sweep of the domain); how many.
pub fn sweep_observers(domain: &Domain) -> usize {
    let Ok(entries) = std::fs::read_dir(domain.observers_dir()) else { return 0 };
    entries
        .flatten()
        // A name that is not a lease is nobody's either.
        .filter(|e| !lease_of(&e.file_name().to_string_lossy()).is_some_and(|p| p.alive()))
        .filter(|e| std::fs::remove_file(e.path()).is_ok())
        .count()
}

// The process of a lease, from its name `<pid>-<start>-<n>`.
fn lease_of(name: &str) -> Option<crom_shm::Identity> {
    let mut parts = name.split('-');
    let pid = parts.next()?.parse().ok()?;
    let start = parts.next()?.parse().ok()?;
    parts.next()?.parse::<u64>().ok()?;
    parts.next().is_none().then_some(crom_shm::Identity { pid, start })
}

/// Starts the daemon of `domain` as a component would, whatever `CROM_AUTOSTART` says: it
/// leaves by itself once the domain has had no component for a while. It does not look
/// whether one runs: a second one leaves at once.
pub fn start(domain: &Domain) -> Result<PathBuf, String> {
    let program = find_program()
        .ok_or("cromd not found: neither CROM_CROMD, nor the crom package of the environment, nor the PATH have it")?;
    // Added to, never cut short under a daemon that runs; emptied only when none holds the
    // domain (the last one is gone, and so is whatever it had to say).
    if !crom_shm::FileLock::is_held(&domain.daemon_lock()).unwrap_or(true) {
        let _ = std::fs::OpenOptions::new().write(true).open(domain.daemon_log()).and_then(|f| f.set_len(0));
    }
    let log = crom_shm::files::open_log(&domain.daemon_log()).map_or_else(|_| Stdio::null(), Stdio::from);
    // Through a shell that leaves at once: the daemon is then nobody's child (no zombie
    // is left in this process when it ends), and being in its own process group it does
    // not get the Ctrl-C meant for the component.
    use std::os::unix::process::CommandExt;
    let started = Command::new("/bin/sh")
        .arg("-c")
        .arg("\"$0\" --autostarted &")
        .arg(&program)
        .env("ROS_DOMAIN_ID", domain.id().to_string())
        .env("CROM_SHM_DIR", domain.shm_dir())
        // Zenoh takes the stamps of machines with any clock (D-197)
        .env(crom_core::routers::CLOCK_DELTA_VARIABLE, crom_core::routers::clock_delta())
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(log)
        .process_group(0)
        .status();
    match started {
        Ok(s) if s.success() => Ok(program),
        Ok(s) => Err(format!("cannot start {}: {s}", program.display())),
        Err(e) => Err(format!("cannot start {}: {e}", program.display())),
    }
}

/// The daemon that serves a domain.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Running {
    /// Its process.
    pub pid: u32,
    /// Started on demand (by a component or a tool): it leaves once nobody has used it for a while.
    pub autostarted: bool,
    /// The systemd unit that runs it, which starts it again if it ends (`crom deploy`).
    pub unit: Option<String>,
}

/// The systemd service a process belongs to, from the text of `/proc/<pid>/cgroup`.
pub fn service_of(cgroup: &str) -> Option<String> {
    cgroup
        .lines()
        .filter_map(|l| l.rsplit('/').next())
        .find(|last| last.ends_with(".service") && !last.starts_with("user@"))
        .map(str::to_string)
}

/// The daemon that serves `domain`, if any. One that has just started may take a moment to
/// say who it is; `wait` is how long to give it.
pub fn running(domain: &Domain, wait: Duration) -> Result<Option<Running>, String> {
    let deadline = Instant::now() + wait;
    loop {
        if !held(domain) {
            return Ok(None);
        }
        let pid = GraphSnapshot::read(domain.shm_dir())
            .ok()
            .flatten()
            .map(|g| g.daemon_pid)
            .filter(|p| crom_shm::pid_runs(*p));
        if let Some(pid) = pid {
            let proc_file = |name: &str| std::fs::read_to_string(format!("/proc/{pid}/{name}")).unwrap_or_default();
            let autostarted = proc_file("cmdline").split('\0').any(|a| a == "--autostarted");
            let unit = service_of(&proc_file("cgroup")).filter(|u| u.starts_with("crom-"));
            return Ok(Some(Running { pid, autostarted, unit }));
        }
        if Instant::now() >= deadline {
            return Err(format!(
                "a cromd holds domain {} but has not said which process it is (it writes it when it starts): \
                 try again in a moment",
                domain.id()
            ));
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}

/// Whether a daemon holds `domain` on this machine.
pub fn held(domain: &Domain) -> bool {
    FileLock::is_held(&domain.daemon_lock()).unwrap_or(false)
}

fn wait_until(limit: Duration, mut done: impl FnMut() -> bool) -> bool {
    let deadline = Instant::now() + limit;
    loop {
        if done() {
            return true;
        }
        if Instant::now() >= deadline {
            return false;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}

/// Asks the daemon to leave and waits; kills it if it does not. What happened, in words.
pub fn stop(d: &Running, timeout: Duration) -> Result<String, String> {
    crom_shm::shutdown::ask(d.pid, false).map_err(|e| format!("cannot ask cromd (pid {}) to stop: {e}", d.pid))?;
    // Gone is gone: a daemon that let go of its lock may still be ending, and "stopped"
    // is only said once its process is not there.
    let gone = |d: &Running| !crom_shm::pid_runs(d.pid);
    if wait_until(timeout, || gone(d)) {
        return Ok(format!("cromd (pid {}) stopped", d.pid));
    }
    crom_shm::shutdown::ask(d.pid, true).map_err(|e| format!("cannot kill cromd (pid {}): {e}", d.pid))?;
    if wait_until(Duration::from_secs(5), || gone(d)) {
        Ok(format!("cromd (pid {}) did not stop in {:.0} s: killed", d.pid, timeout.as_secs_f64()))
    } else {
        Err(format!("cromd (pid {}) is still there after being killed", d.pid))
    }
}
