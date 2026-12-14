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

//! `crom daemon`: which `cromd` serves the domain, and stopping or starting it again.
//!
//! Stopping asks it to leave in order (SIGTERM): it withdraws what it announced and removes
//! what it wrote in the domain. One that does not leave in time is killed. `restart` then
//! starts one as a component would, so that the components that live keep reaching ROS 2
//! and the other machines; it also takes a change of `crom security`.

use crate::monitor::alive;
use crate::security::DaemonNetwork;
use crom_core::domain::Domain;
use crom_core::graph::GraphSnapshot;
use crom_shm::FileLock;
use std::fmt::Write as _;
use std::time::{Duration, Instant};

/// What `crom daemon` was asked.
#[derive(Debug, Clone, PartialEq)]
pub enum Request {
    /// Which daemon serves the domain.
    Status,
    /// Stop it, waiting this long before killing it.
    Stop(Duration),
    /// Stop it and start another.
    Restart(Duration),
}

/// Reads the arguments after `daemon`.
pub fn parse(args: &[&str]) -> Result<Request, String> {
    let (verb, rest) = match args.split_first() {
        None => return Ok(Request::Status),
        Some((v, rest)) => (*v, rest),
    };
    let mut timeout = Duration::from_secs(10);
    let mut it = rest.iter();
    while let Some(word) = it.next() {
        match *word {
            "--timeout" if verb != "status" => {
                timeout = it
                    .next()
                    .and_then(|v| v.parse::<f64>().ok())
                    .filter(|s| s.is_finite() && *s > 0.0 && *s <= 3600.0)
                    .map(Duration::from_secs_f64)
                    .ok_or("daemon: --timeout needs seconds, more than 0 and up to 3600")?
            }
            w => return Err(format!("daemon {verb}: unexpected argument '{w}'")),
        }
    }
    match verb {
        "status" => Ok(Request::Status),
        "stop" => Ok(Request::Stop(timeout)),
        "restart" => Ok(Request::Restart(timeout)),
        w => Err(format!("daemon: expected stop, restart or status, not '{w}'")),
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

fn held(domain: &Domain) -> bool {
    FileLock::is_held(&domain.daemon_lock()).unwrap_or(false)
}

/// The daemon that serves `domain`, if any. One that has just started may take a moment to
/// say who it is; `wait` is how long to give it.
pub fn running(domain: &Domain, wait: Duration) -> Result<Option<Running>, String> {
    let deadline = Instant::now() + wait;
    loop {
        if !held(domain) {
            return Ok(None);
        }
        let pid = GraphSnapshot::read(domain.shm_dir()).ok().flatten().map(|g| g.daemon_pid).filter(|p| alive(*p));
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

// Components of the domain whose process lives.
fn live_components(domain: &Domain) -> usize {
    let Ok(found) = crom_core::endpoint::scan(&domain.endpoints_dir()) else { return 0 };
    let pids: std::collections::BTreeSet<u32> =
        found.into_iter().filter_map(|(_, r)| r.ok()).map(|r| r.pid).filter(|p| alive(*p)).collect();
    pids.len()
}

// Whether `pid` is a process that still runs: one that ended and was not collected yet
// (a zombie) does not.
fn running_process(pid: u32) -> bool {
    std::fs::read_to_string(format!("/proc/{pid}/stat"))
        .ok()
        .and_then(|stat| stat.rsplit_once(") ").map(|(_, rest)| !rest.starts_with('Z')))
        .unwrap_or(false)
}

// Asks the daemon to leave and waits; kills it if it does not. What happened, in words.
fn stop(d: &Running, timeout: Duration) -> Result<String, String> {
    crom_shm::shutdown::ask(d.pid, false).map_err(|e| format!("cannot ask cromd (pid {}) to stop: {e}", d.pid))?;
    // Gone is gone: a daemon that let go of its lock may still be ending, and "stopped"
    // is only said once its process is not there.
    let gone = |d: &Running| !running_process(d.pid);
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

fn describe(d: &Running) -> String {
    match (&d.unit, d.autostarted) {
        (Some(unit), _) => format!("run by systemd ({unit}), which starts it again if it ends"),
        (None, true) => {
            "started on demand: it leaves once the domain has had no component, and the crom tools have not \
             looked through it, for a while"
                .into()
        }
        (None, false) => "started by hand: it runs until it is stopped".into(),
    }
}

/// Runs a request on `domain`.
pub fn run(request: &Request, domain: &Domain) -> Result<String, String> {
    let id = domain.id();
    let current = running(domain, Duration::from_secs(2))?;
    let mut out = String::new();
    match (request, current) {
        (Request::Status, None) => {
            let _ = writeln!(out, "no cromd serves domain {id}: ROS 2 nodes and other machines are not reached");
            let _ = writeln!(out, "  the next component that starts starts one; or crom daemon restart");
        }
        (Request::Status, Some(d)) => {
            let _ = writeln!(out, "cromd of domain {id}: pid {}, {}", d.pid, describe(&d));
            if let Some(n) = DaemonNetwork::read(domain) {
                let reach = if n.reached { "reaches" } else { "does not reach" };
                let _ = writeln!(out, "  {reach} the router ({}), security {}", n.at, n.security);
                if let Some(r) = n.restart {
                    let _ = writeln!(out, "  ! security is now {r}: crom daemon restart takes it");
                }
            }
        }
        (Request::Stop(_), None) => {
            let _ = writeln!(out, "no cromd serves domain {id}: nothing to stop");
        }
        (Request::Stop(timeout), Some(d)) => {
            if let Some(unit) = &d.unit {
                return Err(format!(
                    "cromd of domain {id} is run by systemd ({unit}), which would start it again: \
                     systemctl --user stop {unit}, or crom daemon restart"
                ));
            }
            let _ = writeln!(out, "{}", stop(&d, *timeout)?);
            let left = live_components(domain);
            if left > 0 {
                let _ = writeln!(
                    out,
                    "  ! {left} process(es) with components go on without ROS 2 nodes and other machines until a \
                     cromd starts again: crom daemon restart, or the next component that starts"
                );
            }
        }
        (Request::Restart(timeout), current) => {
            let old = current.as_ref().map(|d| d.pid);
            let by_systemd = current.as_ref().and_then(|d| d.unit.clone());
            if let Some(d) = &current {
                let _ = writeln!(out, "{}", stop(d, *timeout)?);
            }
            // systemd starts its own again; otherwise one is started as a component would.
            if by_systemd.is_none() {
                crom::daemon::start(domain)?;
            }
            let wait =
                Duration::from_secs(10) + if by_systemd.is_some() { Duration::from_secs(5) } else { Duration::ZERO };
            let new = wait_until(wait, || held(domain)).then(|| running(domain, Duration::from_secs(5)));
            match new {
                Some(Ok(Some(d))) if Some(d.pid) != old => {
                    let again = if old.is_some() { " again" } else { "" };
                    let _ = writeln!(out, "cromd of domain {id} started{again}: pid {}, {}", d.pid, describe(&d));
                    // What it says of the network, once it has looked.
                    if wait_until(Duration::from_secs(3), || DaemonNetwork::read(domain).is_some()) {
                        if let Some(n) = DaemonNetwork::read(domain) {
                            let _ = writeln!(out, "  security {}", n.security);
                        }
                    }
                }
                Some(Err(e)) => return Err(e),
                _ => {
                    return Err(format!(
                        "no cromd serves domain {id} after starting one: look at {}",
                        domain.daemon_log().display()
                    ))
                }
            }
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn arguments() {
        let ten = Duration::from_secs(10);
        assert_eq!(parse(&[]), Ok(Request::Status));
        assert_eq!(parse(&["status"]), Ok(Request::Status));
        assert_eq!(parse(&["stop"]), Ok(Request::Stop(ten)));
        assert_eq!(parse(&["restart"]), Ok(Request::Restart(ten)));
        assert_eq!(parse(&["stop", "--timeout", "2.5"]), Ok(Request::Stop(Duration::from_millis(2500))));
        for bad in [
            &["stop", "--timeout"][..],
            &["stop", "--timeout", "0"],
            &["stop", "--timeout", "nan"],
            &["restart", "--timeout", "-1"],
        ] {
            assert!(parse(bad).unwrap_err().contains("--timeout needs seconds"), "{bad:?}");
        }
        assert!(parse(&["status", "--timeout", "1"]).is_err());
        assert!(parse(&["kill"]).unwrap_err().contains("'kill'"));
        assert!(parse(&["stop", "now"]).unwrap_err().contains("'now'"));
    }

    #[test]
    fn the_unit_of_a_process() {
        let deployed = "0::/user.slice/user-1000.slice/user@1000.service/app.slice/crom-kobuki-cromd.service\n";
        assert_eq!(service_of(deployed).as_deref(), Some("crom-kobuki-cromd.service"));
        let terminal = "0::/user.slice/user-1000.slice/user@1000.service/app.slice/vte-spawn-1.scope\n";
        assert_eq!(service_of(terminal), None);
        assert_eq!(service_of("0::/user.slice/user-1000.slice/user@1000.service\n"), None);
        assert_eq!(service_of(""), None);
    }
}
