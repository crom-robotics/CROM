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

//! Rewiring the components of a domain while they run, from outside: what each port of
//! each component reads or writes, and pointing ports elsewhere (`crom remap`, a GUI).
//!
//! A request is done by each port the next time it is used (between cycles, in a
//! component that runs them) and answered. All its rules are done or none: if one
//! cannot be, those that were are undone.
//!
//! A component of another machine is reached through the daemons: this program asks its
//! `cromd` (a mailbox in shared memory), which asks the `cromd` of that machine, which
//! does it there. A component is looked for on this machine first; `machine:/node` names
//! one of another machine (the name `crom remap` shows for it).

use crate::Error;
use crom_core::domain::Domain;
use crom_core::endpoint::scan;
use crom_core::names;
pub use crom_shm::control::PortKind;
use crom_shm::control::{self, ControlInfo, ControlRule};
use std::time::Duration;

/// A port of a component, as seen from outside.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PortView {
    /// What it is: a topic it reads or writes, or a service or an action it serves or asks.
    pub kind: PortKind,
    /// The name it was declared with (after the remapping of its command line): what
    /// names it in a rule, wherever it points.
    pub declared: String,
    /// Where it points now.
    pub current: String,
    /// Its type.
    pub ros_type: String,
}

/// A component of the domain and its ports.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ComponentPorts {
    /// The machine it runs on, as its daemon names it (its host name by default).
    pub machine: String,
    /// Its full name.
    pub node: String,
    /// Its process.
    pub pid: u32,
    /// Its ports that can be pointed elsewhere.
    pub ports: Vec<PortView>,
}

/// What a rule did.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Remapped {
    /// The port, by the name it was declared with.
    pub port: String,
    /// What it is.
    pub kind: PortKind,
    /// Where it pointed.
    pub before: String,
    /// Where it points now.
    pub now: String,
}

fn view(info: ControlInfo, machine: &str) -> ComponentPorts {
    let ports = info
        .ports
        .into_iter()
        .map(|p| PortView { kind: p.kind, declared: p.declared, current: p.current, ros_type: p.ros_type })
        .collect();
    ComponentPorts { machine: machine.to_string(), node: info.node, pid: info.pid, ports }
}

/// The name of a machine as CROM says it (see [`crom_core::host::machine_label`]).
pub use crom_core::host::machine_label;

/// How long a daemon gathers what the others say of their components.
pub const GATHER: Duration = Duration::from_secs(1);

/// The components that can be rewired, and their ports: of every machine of the domain if
/// this one has a daemon, of this one otherwise.
pub fn ports(domain: &Domain) -> Vec<ComponentPorts> {
    match crom_shm::mailbox::ask(&domain.daemon_mailbox(), &wire::Request::Ports.text(), GATHER * 3) {
        Ok(Ok(text)) => wire::parse_ports(&text),
        _ => ports_here(domain, &machine_label(None)),
    }
}

/// A machine of the domain that told nothing (D-95).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Silent {
    /// The machine.
    pub host: String,
    /// How long ago its daemon left the network; `None` if it is there but did not answer.
    pub gone_for: Option<Duration>,
}

impl Silent {
    /// Why it told nothing, in words.
    pub fn why(&self) -> String {
        match self.gone_for {
            None => format!("it did not answer within {} s", GATHER.as_secs()),
            Some(ago) => format!("its daemon left the network {} ago", ago_words(ago)),
        }
    }
}

fn ago_words(ago: Duration) -> String {
    crom_core::units::human_duration(ago)
}

/// The `silent` lines that come before the pictures in the answer of a daemon.
pub fn silent_text(silent: &[Silent]) -> String {
    silent
        .iter()
        .map(|s| {
            let ago = s.gone_for.map_or("-".to_string(), |d| d.as_millis().to_string());
            format!("silent\t{}\t{ago}\n", crom_core::record::escape(&s.host))
        })
        .collect()
}

// The `silent` lines of an answer; the others are left to the pictures.
fn parse_silent(text: &str) -> Vec<Silent> {
    text.lines()
        .take_while(|l| !l.starts_with("picture\t") && !l.starts_with("usage\t"))
        .filter_map(|l| match l.split('\t').collect::<Vec<_>>().as_slice() {
            ["silent", host, "-"] if !host.is_empty() => {
                Some(Silent { host: crom_core::record::unescape(host).ok()?, gone_for: None })
            }
            ["silent", host, ms] if !host.is_empty() => ms.parse().ok().and_then(|ms| {
                Some(Silent {
                    host: crom_core::record::unescape(host).ok()?,
                    gone_for: Some(Duration::from_millis(ms)),
                })
            }),
            _ => None,
        })
        .collect()
}

/// What the other machines of the domain told: their pictures, and those that told nothing.
#[derive(Debug, Clone, Default)]
pub struct Machines {
    /// What each machine that answered has.
    pub pictures: Vec<crate::picture::Picture>,
    /// The machines that did not answer or left, by name.
    pub silent: Vec<Silent>,
}

impl Machines {
    /// Reads the answer of a daemon to `pictures`.
    pub fn parse(text: &str) -> Machines {
        let pictures = crate::picture::Picture::decode_all(text);
        let mut silent = parse_silent(text);
        // One that answered after all is not silent.
        silent.retain(|s| !pictures.iter().any(|p| p.host == s.host));
        silent.sort_by(|a, b| a.host.cmp(&b.host));
        silent.dedup_by(|a, b| a.host == b.host);
        Machines { pictures, silent }
    }
}

/// What the other machines of the domain have, as their daemons tell (D-95): nothing
/// without a daemon here. Only asked when a command looks.
pub fn pictures(domain: &Domain) -> Machines {
    match crom_shm::mailbox::ask(&domain.daemon_mailbox(), &wire::Request::Pictures.text(), GATHER * 3) {
        Ok(Ok(text)) => Machines::parse(&text),
        _ => Machines::default(),
    }
}

/// What every other machine of the domain costs (D-154), each read by its own daemon, and
/// the machines that told nothing: nothing without a daemon here. Only asked when someone
/// looks.
pub fn usages(domain: &Domain) -> (Vec<crate::system::usage::Reading>, Vec<Silent>) {
    match crom_shm::mailbox::ask(&domain.daemon_mailbox(), &wire::Request::Usage.text(), GATHER * 3) {
        Ok(Ok(text)) => {
            let readings = crate::system::usage::decode_all(&text);
            let mut silent = parse_silent(&text);
            silent.retain(|s| !readings.iter().any(|r| r.machine == s.host));
            (readings, silent)
        }
        _ => (Vec::new(), Vec::new()),
    }
}

/// The modes of the machines of the domain that have them (D-105), or of `machine`, as their
/// daemons say them; with their history if `log`. Through the daemon of this machine.
pub fn modes(domain: &Domain, machine: Option<&str>, log: bool) -> Result<Vec<crate::modes::Look>, String> {
    let request = wire::Request::Modes { machine: machine.map(str::to_string), log }.text();
    match crom_shm::mailbox::ask(&domain.daemon_mailbox(), &request, GATHER * 3) {
        Ok(Ok(text)) => Ok(crate::modes::Look::decode_all(&text)),
        Ok(Err(why)) => Err(why),
        Err(_) => Err("no cromd serves this domain here: the other machines are not reached".into()),
    }
}

/// Asks for mode `mode` on `machine` (the only machine with modes if `None`), on behalf of
/// `by`: the machine and the number of the request, to follow with [`modes`].
pub fn mode_set(domain: &Domain, machine: Option<&str>, mode: &str, by: &str) -> Result<(String, u64), String> {
    let done = mode_set_asked(domain, machine, mode, by);
    let target = machine.unwrap_or("this system");
    crate::audit::note(domain, "mode", target, mode, &crate::audit::result_of(&done), &crate::audit::this_process());
    done
}

fn mode_set_asked(domain: &Domain, machine: Option<&str>, mode: &str, by: &str) -> Result<(String, u64), String> {
    let request =
        wire::Request::ModeSet { machine: machine.map(str::to_string), mode: mode.to_string(), by: by.to_string() };
    let answer = match crom_shm::mailbox::ask(&domain.daemon_mailbox(), &request.text(), GATHER * 3) {
        Ok(Ok(text)) => text,
        Ok(Err(why)) => return Err(why),
        Err(_) => return Err("no cromd serves this domain here: the other machines are not reached".into()),
    };
    let (host, number) = answer.split_once('\t').ok_or_else(|| format!("cromd said: {answer}"))?;
    Ok((host.to_string(), number.parse().map_err(|_| format!("cromd said: {answer}"))?))
}

/// The longest a trace of another machine follows its rings.
pub const TRACE_LIMIT: Duration = Duration::from_secs(120);

/// What the components of another machine execute during `follow` (D-95), as its daemon
/// reads it there: the spans and how many were overwritten before they could be read.
pub fn trace(domain: &Domain, machine: &str, follow: Duration) -> Result<(Vec<crate::traces::Rec>, u64), String> {
    let follow = follow.min(TRACE_LIMIT);
    let request = wire::Request::Trace { machine: machine.to_string(), follow }.text();
    let answer = match crom_shm::mailbox::ask(&domain.daemon_mailbox(), &request, follow + GATHER * 6) {
        Ok(Ok(text)) => text,
        Ok(Err(why)) => return Err(why),
        Err(_) => return Err("no cromd serves this domain here: the other machines are not reached".into()),
    };
    // Large: written to a file of the domain by the daemon, which says where.
    let path = answer.strip_prefix("file:").ok_or_else(|| format!("cromd said: {answer}"))?;
    let text = std::fs::read_to_string(path).map_err(|e| format!("cannot read the trace cromd brought ({path}): {e}"));
    let _ = std::fs::remove_file(path);
    crate::traces::from_text(&text?)
}

/// The record of who did what of another machine (D-140), as its daemon reads it there:
/// through the daemon of this machine.
pub fn audit(domain: &Domain, machine: &str) -> Result<Vec<crate::audit::Entry>, String> {
    let request = wire::Request::Audit { machine: machine.to_string() }.text();
    let answer = match crom_shm::mailbox::ask(&domain.daemon_mailbox(), &request, GATHER * 6) {
        Ok(Ok(text)) => text,
        Ok(Err(why)) => return Err(why),
        Err(_) => return Err("no cromd serves this domain here: the other machines are not reached".into()),
    };
    // Large: written to a file of the domain by the daemon, which says where.
    let path = answer.strip_prefix("file:").ok_or_else(|| format!("cromd said: {answer}"))?;
    let text = std::fs::read_to_string(path).map_err(|e| format!("cannot read the record cromd brought ({path}): {e}"));
    let _ = std::fs::remove_file(path);
    Ok(crate::audit::from_text(&text?))
}

/// The components of this machine (named `machine`) only.
#[doc(hidden)]
pub fn ports_here(domain: &Domain, machine: &str) -> Vec<ComponentPorts> {
    control::controls(&domain.control_dir()).into_iter().map(|c| view(c, machine)).collect()
}

fn fail(reason: String) -> Error {
    Error::Remap { rule: String::new(), reason }
}

// The one live component called `node`.
fn find(domain: &Domain, node: &str) -> Result<(ControlInfo, String), Error> {
    let fqn = names::resolve("/", "crom", node)?;
    let mut found: Vec<ControlInfo> =
        control::controls(&domain.control_dir()).into_iter().filter(|c| c.node == fqn).collect();
    match found.len() {
        1 => Ok((found.remove(0), fqn)),
        0 => {
            let ros2 = crom_core::graph::GraphSnapshot::read(domain.shm_dir())
                .ok()
                .flatten()
                .is_some_and(|g| g.entries.iter().any(|e| e.node == fqn && !e.is_crom()));
            Err(fail(if ros2 {
                format!(
                    "{fqn} is a ROS 2 node: it cannot be pointed elsewhere while it runs (start it with \
                     --ros-args -r from:=to)"
                )
            } else {
                format!("no component called {fqn} runs here")
            }))
        }
        n => Err(fail(format!("{n} processes have a component called {fqn}: its name must be unique"))),
    }
}

// The full name `name` means for component `fqn`, as it resolves its own names.
fn resolve_for(fqn: &str, name: &str) -> Result<String, Error> {
    let (namespace, node) = names::split_fqn(fqn).ok_or_else(|| Error::Name(names::NameError(fqn.to_string())))?;
    Ok(names::resolve(namespace, node, name)?)
}

/// What [`remap`] would do with these rules, without doing it (D-149): every rule checked as
/// `remap` checks it (the port, the name, the type where it goes, a sealed system), where the
/// component runs (through the daemons for another machine), and nothing asked of the
/// component. What it says may change before a remap: `remap` checks again. Changes nothing,
/// so the audit does not note it. Waits for `timeout` at most.
pub fn check(
    domain: &Domain,
    node: &str,
    rules: &[(&str, &str)],
    when_ready: Option<Duration>,
    timeout: Duration,
) -> Result<Vec<Remapped>, Error> {
    let (machine, node) = split_machine(node)?;
    let request = |fqn: String| wire::Request::Check {
        machine: machine.clone(),
        node: fqn,
        rules: rules.iter().map(|(a, b)| (a.to_string(), b.to_string())).collect(),
        when_ready,
        timeout,
    };
    route(domain, machine.as_deref(), node, request, |fqn| check_here(domain, fqn, rules, when_ready), timeout)
}

/// Points ports of component `node` elsewhere: each rule is `(port, target)`, the port by
/// the name it was declared with (or the one it points at now). Inputs switch only once
/// the target has data if `when_ready` says within how long. Waits for `timeout` at most.
/// All or nothing: on any failure, what was done is undone, and the error says why for
/// each rule.
pub fn remap(
    domain: &Domain,
    node: &str,
    rules: &[(&str, &str)],
    when_ready: Option<Duration>,
    timeout: Duration,
) -> Result<Vec<Remapped>, Error> {
    let asked = node;
    let done = (|| {
        let (machine, node) = split_machine(node)?;
        let request = |fqn: String| wire::Request::Remap {
            machine: machine.clone(),
            node: fqn,
            rules: rules.iter().map(|(a, b)| (a.to_string(), b.to_string())).collect(),
            when_ready,
            timeout,
        };
        route(
            domain,
            machine.as_deref(),
            node,
            request,
            |fqn| remap_here(domain, fqn, rules, when_ready, timeout),
            timeout,
        )
    })();
    let detail: Vec<String> = rules.iter().map(|(a, b)| format!("{a}:={b}")).collect();
    let result = crate::audit::result_of(&done);
    crate::audit::note(domain, "remap", asked, &detail.join(" "), &result, &crate::audit::this_process());
    done
}

// `machine:/node`, or a node of this machine.
fn split_machine(node: &str) -> Result<(Option<String>, &str), Error> {
    match node.split_once(':') {
        Some((machine, rest)) => {
            let fine = !machine.is_empty()
                && machine.chars().all(|c| c.is_ascii_alphanumeric() || c == '-' || c == '_' || c == '.');
            if !fine {
                return Err(fail(format!("'{machine}' is not the name of a machine")));
            }
            Ok((Some(machine.to_string()), rest))
        }
        None => Ok((None, node)),
    }
}

// Here if it is here (and no machine is named); through the daemon otherwise.
fn route(
    domain: &Domain,
    machine: Option<&str>,
    node: &str,
    request: impl FnOnce(String) -> wire::Request,
    here: impl FnOnce(&str) -> Result<Vec<Remapped>, Error>,
    timeout: Duration,
) -> Result<Vec<Remapped>, Error> {
    let fqn = names::resolve("/", "crom", node)?;
    let local = find(domain, &fqn);
    if machine.is_none() {
        match &local {
            Ok(_) => return here(&fqn),
            // Two components of one name here: said as it is.
            Err(e) if e.to_string().contains("processes have a component called") => return local.map(|_| Vec::new()),
            // Not here (or seen as a ROS 2 node, which a component of a machine that is
            // leaving can look like for a moment): the daemon knows the other machines.
            Err(_) => {}
        }
    }
    let ros2 = matches!(&local, Err(e) if e.to_string().contains("is a ROS 2 node"));
    match crom_shm::mailbox::ask(&domain.daemon_mailbox(), &request(fqn.clone()).text(), timeout + GATHER * 3) {
        Ok(Ok(text)) => Ok(wire::parse_remapped(&text)),
        // No CROM component anywhere, and a ROS 2 node of that name: that is what it is.
        Ok(Err(reason)) if ros2 && reason.starts_with("no component called") => {
            Err(local.err().unwrap_or_else(|| fail(reason)))
        }
        Ok(Err(reason)) => Err(fail(reason)),
        Err(crom_shm::mailbox::MailboxError::Nobody | crom_shm::mailbox::MailboxError::Dead) => match machine {
            Some(m) if m != machine_label(None) => {
                Err(fail(format!("no cromd here to reach {m}: start one (a component starts it)")))
            }
            Some(_) => local.and_then(|_| here(&fqn)),
            None if ros2 => Err(local.err().unwrap_or_else(|| fail(String::new()))),
            None => {
                Err(fail(format!("no component called {fqn} runs here, and no cromd here looks on other machines")))
            }
        },
        Err(e) => Err(fail(format!("cromd here: {e}"))),
    }
}

/// [`remap`] of a component of this machine only.
#[doc(hidden)]
pub fn remap_here(
    domain: &Domain,
    node: &str,
    rules: &[(&str, &str)],
    when_ready: Option<Duration>,
    timeout: Duration,
) -> Result<Vec<Remapped>, Error> {
    let (info, fqn) = find(domain, node)?;
    if rules.is_empty() {
        return Ok(Vec::new());
    }
    let asked = plan(domain, &info, &fqn, rules, when_ready, "nothing changed")?;
    let request: Vec<ControlRule> = asked.iter().map(|(r, _)| r.clone()).collect();
    let answers = control::ask(&info.path, &request, timeout).map_err(|e| fail(format!("{fqn}: {e}")))?;
    let mut done = Vec::new();
    let mut failed = Vec::new();
    for ((rule, port), answer) in asked.iter().zip(answers) {
        match answer {
            Some((control::REMAP_OK, _)) => done.push(Remapped {
                port: port.declared.clone(),
                kind: port.kind,
                before: port.current.clone(),
                now: rule.target.clone(),
            }),
            Some((_, message)) => failed.push(format!("{}: {message}", port.declared)),
            None => failed.push(format!(
                "{}: {fqn} did not take it in {:?} (a port takes it when it is read or written, between cycles)",
                port.declared, timeout
            )),
        }
    }
    if failed.is_empty() {
        return Ok(done);
    }
    // All or nothing: those that were done go back.
    let back: Vec<ControlRule> = done
        .iter()
        .filter(|d| d.before != d.now)
        .filter_map(|d| asked.iter().find(|(_, p)| p.declared == d.port))
        .map(|(_, p)| ControlRule { port: p.index, target: p.current.clone(), wait: None })
        .collect();
    let undone = if back.is_empty() {
        String::new()
    } else {
        match control::ask(&info.path, &back, timeout) {
            Ok(answers) if answers.iter().all(|a| matches!(a, Some((control::REMAP_OK, _)))) => {
                "; the others were put back".to_string()
            }
            _ => "; the others could not all be put back: look with crom remap".to_string(),
        }
    };
    Err(fail(format!("{}{undone}", failed.join("; "))))
}

// Every rule checked before anything is asked (D-149: the same checks for check and
// remap): the port, the name, a port in two rules, the type where it goes, a sealed system.
fn plan<'a>(
    domain: &Domain,
    info: &'a ControlInfo,
    fqn: &str,
    rules: &[(&str, &str)],
    when_ready: Option<Duration>,
    refused: &str,
) -> Result<Vec<(ControlRule, &'a control::PortEntry)>, Error> {
    // A sealed system is not rewired: said at once, not when its ports are used.
    if let Some((_, to)) = rules.first() {
        crate::sealed::check_remap(domain.shm_dir(), fqn, to)?;
    }
    let records: Vec<_> =
        scan(&domain.endpoints_dir()).unwrap_or_default().into_iter().filter_map(|(_, r)| r.ok()).collect();
    let mut asked: Vec<(ControlRule, &control::PortEntry)> = Vec::new();
    let mut problems = Vec::new();
    for (from, to) in rules {
        let said = format!("{from}:={to}");
        let port = resolve_for(fqn, from).ok().and_then(|from| {
            info.ports.iter().find(|p| p.declared == from).or_else(|| info.ports.iter().find(|p| p.current == from))
        });
        let Some(port) = port else {
            let names: Vec<&str> = info.ports.iter().map(|p| p.declared.as_str()).collect();
            problems.push(format!("{said}: {fqn} has no port {from} (it has: {})", names.join(", ")));
            continue;
        };
        let target = match resolve_for(fqn, to) {
            Ok(target) => target,
            Err(_) => {
                problems.push(format!("{said}: '{to}' is not a name"));
                continue;
            }
        };
        if asked.iter().any(|(_, p)| p.index == port.index) {
            problems.push(format!("{said}: {} is in two rules", port.declared));
            continue;
        }
        if let Some(other) = records.iter().find(|r| r.topic == target && r.ros_type != port.ros_type) {
            problems.push(format!(
                "{said}: {target} carries {}, and {} is {}",
                other.ros_type, port.declared, port.ros_type
            ));
            continue;
        }
        // An action is seen by its parts: the service that takes its goals says its type.
        if matches!(port.kind, PortKind::ActionServer | PortKind::ActionClient) {
            let (part, expected) = (format!("{target}/_action/send_goal"), format!("{}_SendGoal", port.ros_type));
            if let Some(other) = records.iter().find(|r| r.topic == part && r.ros_type != expected) {
                let action = other.ros_type.strip_suffix("_SendGoal").unwrap_or(&other.ros_type);
                problems.push(format!("{said}: {target} is {action}, and {} is {}", port.declared, port.ros_type));
                continue;
            }
        }
        // Only an input waits for data where it goes.
        let wait = if port.kind == PortKind::Input { when_ready } else { None };
        asked.push((ControlRule { port: port.index, target, wait }, port));
    }
    if !problems.is_empty() {
        return Err(fail(format!("{refused}: {}", problems.join("; "))));
    }
    Ok(asked)
}

/// [`check`] of a component of this machine only.
#[doc(hidden)]
pub fn check_here(
    domain: &Domain,
    node: &str,
    rules: &[(&str, &str)],
    when_ready: Option<Duration>,
) -> Result<Vec<Remapped>, Error> {
    let (info, fqn) = find(domain, node)?;
    let asked = plan(domain, &info, &fqn, rules, when_ready, "it would not be done")?;
    Ok(asked
        .iter()
        .map(|(rule, port)| Remapped {
            port: port.declared.clone(),
            kind: port.kind,
            before: port.current.clone(),
            now: rule.target.clone(),
        })
        .collect())
}

/// Points every port of component `node` back where it was declared.
pub fn reset(domain: &Domain, node: &str, timeout: Duration) -> Result<Vec<Remapped>, Error> {
    let asked = node;
    let done = (|| {
        let (machine, node) = split_machine(node)?;
        let request = |fqn: String| wire::Request::Reset { machine: machine.clone(), node: fqn, timeout };
        route(domain, machine.as_deref(), node, request, |fqn| reset_here(domain, fqn, timeout), timeout)
    })();
    let result = crate::audit::result_of(&done);
    crate::audit::note(domain, "remap", asked, "back where declared", &result, &crate::audit::this_process());
    done
}

/// [`reset`] of a component of this machine only.
#[doc(hidden)]
pub fn reset_here(domain: &Domain, node: &str, timeout: Duration) -> Result<Vec<Remapped>, Error> {
    let (info, fqn) = find(domain, node)?;
    let rules: Vec<(&str, &str)> = info
        .ports
        .iter()
        .filter(|p| p.current != p.declared)
        .map(|p| (p.declared.as_str(), p.declared.as_str()))
        .collect();
    remap_here(domain, &fqn, &rules, None, timeout)
}

/// The texts that travel between a program and its daemon, and between daemons.
#[doc(hidden)]
pub mod wire {
    use super::{ComponentPorts, PortKind, PortView, Remapped};
    use std::time::Duration;

    /// The version of the requests to a daemon (D-125 (7)): internal to one installation,
    /// written first in each request (`v1\t...`), so that a `crom` and a `cromd` that do not
    /// match say why instead of misreading each other.
    pub const VERSION: u32 = 1;

    /// The version a request text says it is, if it says one.
    pub fn version_of(text: &str) -> Option<u32> {
        text.strip_prefix('v')?.split('\t').next()?.parse().ok()
    }

    /// Why a daemon cannot read `text`, for whoever sent it.
    pub fn refusal(text: &str) -> String {
        match version_of(text) {
            Some(v) if v != VERSION => format!(
                "the request is of version {v} of the mailbox and this cromd speaks version {VERSION}: crom and \
                 cromd come from different installations"
            ),
            None => format!(
                "a request without a version (this cromd speaks version {VERSION}): crom and cromd come from \
                 different installations"
            ),
            Some(_) => format!("not a request: {text:?}"),
        }
    }

    /// What is asked.
    #[derive(Debug, Clone, PartialEq, Eq)]
    pub enum Request {
        /// The components of every machine.
        Ports,
        /// What every other machine has (D-95): their pictures.
        Pictures,
        /// What every other machine costs (D-154): their readings of usage.
        Usage,
        /// What the components of a machine execute during `follow` (D-95): its trace.
        Trace {
            /// The machine, as `crom ps` names it.
            machine: String,
            /// How long to follow its rings.
            follow: Duration,
        },
        /// Rules for a component, of a machine if named.
        Remap {
            /// The machine, if named.
            machine: Option<String>,
            /// Its full name.
            node: String,
            /// Port and target.
            rules: Vec<(String, String)>,
            /// Inputs wait for data this long.
            when_ready: Option<Duration>,
            /// How long it may take.
            timeout: Duration,
        },
        /// What rules for a component would do, of a machine if named, without doing it
        /// (D-149).
        Check {
            /// The machine, if named.
            machine: Option<String>,
            /// Its full name.
            node: String,
            /// Port and target.
            rules: Vec<(String, String)>,
            /// Inputs would wait for data this long.
            when_ready: Option<Duration>,
            /// How long it may take.
            timeout: Duration,
        },
        /// The modes of the machines that have them (D-105), or of one; with their history.
        Modes {
            /// The machine, if named.
            machine: Option<String>,
            /// With the history of each.
            log: bool,
        },
        /// A change of mode asked of the daemon of a machine (the only one with modes if
        /// none is named).
        ModeSet {
            /// The machine, if named.
            machine: Option<String>,
            /// The mode.
            mode: String,
            /// Who asks.
            by: String,
        },
        /// Every port of a component back where it was declared.
        Reset {
            /// The machine, if named.
            machine: Option<String>,
            /// Its full name.
            node: String,
            /// How long it may take.
            timeout: Duration,
        },
        /// The record of who did what of a machine (D-140), as its daemon reads it.
        Audit {
            /// The machine, as `crom ps` names it.
            machine: String,
        },
    }

    fn ns(d: Duration) -> u64 {
        crom_shm::ns_of(d)
    }

    impl Request {
        /// As it travels: one line, fields by tabs.
        pub fn text(&self) -> String {
            format!("v{VERSION}\t{}", self.body())
        }

        fn body(&self) -> String {
            match self {
                Request::Ports => "ports".to_string(),
                Request::Pictures => "pictures".to_string(),
                Request::Usage => "usage".to_string(),
                Request::Trace { machine, follow } => format!("trace\t{machine}\t{}", ns(*follow)),
                Request::Audit { machine } => format!("audit\t{machine}"),
                Request::Remap { machine, node, rules, when_ready, timeout } => {
                    let rules: Vec<String> = rules.iter().map(|(a, b)| format!("{a}:={b}")).collect();
                    format!(
                        "remap\t{}\t{node}\t{}\t{}\t{}",
                        machine.as_deref().unwrap_or(""),
                        when_ready.map_or(0, ns),
                        ns(*timeout),
                        rules.join(" ")
                    )
                }
                Request::Reset { machine, node, timeout } => {
                    format!("reset\t{}\t{node}\t{}", machine.as_deref().unwrap_or(""), ns(*timeout))
                }
                Request::Check { machine, node, rules, when_ready, timeout } => {
                    let rules: Vec<String> = rules.iter().map(|(a, b)| format!("{a}:={b}")).collect();
                    format!(
                        "check\t{}\t{node}\t{}\t{}\t{}",
                        machine.as_deref().unwrap_or(""),
                        when_ready.map_or(0, ns),
                        ns(*timeout),
                        rules.join(" ")
                    )
                }
                Request::Modes { machine, log } => {
                    format!("modes\t{}\t{}", machine.as_deref().unwrap_or(""), u8::from(*log))
                }
                Request::ModeSet { machine, mode, by } => {
                    let by = crom_core::record::escape(by);
                    format!("mode\t{}\t{mode}\t{by}", machine.as_deref().unwrap_or(""))
                }
            }
        }

        /// What `text` asks; `None` if it is not a request.
        pub fn parse(text: &str) -> Option<Request> {
            let text = text.strip_prefix(&format!("v{VERSION}\t"))?;
            let f: Vec<&str> = text.split('\t').collect();
            let machine = |m: &str| (!m.is_empty()).then(|| m.to_string());
            let duration = |n: &str| n.parse::<u64>().ok().map(Duration::from_nanos);
            match f.as_slice() {
                ["ports"] => Some(Request::Ports),
                ["pictures"] => Some(Request::Pictures),
                ["usage"] => Some(Request::Usage),
                ["audit", machine] if !machine.is_empty() => Some(Request::Audit { machine: machine.to_string() }),
                ["trace", machine, follow] if !machine.is_empty() => {
                    Some(Request::Trace { machine: machine.to_string(), follow: duration(follow)? })
                }
                ["remap", m, node, wait, timeout, rules] => {
                    let mut pairs = Vec::new();
                    for rule in rules.split_whitespace() {
                        let (a, b) = rule.split_once(":=")?;
                        pairs.push((a.to_string(), b.to_string()));
                    }
                    let wait = duration(wait)?;
                    Some(Request::Remap {
                        machine: machine(m),
                        node: node.to_string(),
                        rules: pairs,
                        when_ready: (!wait.is_zero()).then_some(wait),
                        timeout: duration(timeout)?,
                    })
                }
                ["check", m, node, wait, timeout, rules] => {
                    let mut pairs = Vec::new();
                    for rule in rules.split_whitespace() {
                        let (a, b) = rule.split_once(":=")?;
                        pairs.push((a.to_string(), b.to_string()));
                    }
                    let wait = duration(wait)?;
                    Some(Request::Check {
                        machine: machine(m),
                        node: node.to_string(),
                        rules: pairs,
                        when_ready: (!wait.is_zero()).then_some(wait),
                        timeout: duration(timeout)?,
                    })
                }
                ["modes", m, log] => Some(Request::Modes { machine: machine(m), log: *log == "1" }),
                ["mode", m, mode, by] if !mode.is_empty() => Some(Request::ModeSet {
                    machine: machine(m),
                    mode: mode.to_string(),
                    by: crom_core::record::unescape(by).ok()?,
                }),
                ["reset", m, node, timeout] => {
                    Some(Request::Reset { machine: machine(m), node: node.to_string(), timeout: duration(timeout)? })
                }
                _ => None,
            }
        }
    }

    /// Components and their ports: a line `node\tpid\tmachine`, then
    /// `\tkind\tdeclared\tcurrent\ttype` per port, the kind as [`PortKind::name`] writes it.
    pub fn ports_text(components: &[ComponentPorts]) -> String {
        let mut out = String::new();
        for c in components {
            out.push_str(&format!("{}\t{}\t{}\n", c.node, c.pid, c.machine));
            for p in &c.ports {
                out.push_str(&format!("\t{}\t{}\t{}\t{}\n", p.kind.name(), p.declared, p.current, p.ros_type));
            }
        }
        out
    }

    /// What [`ports_text`] wrote.
    pub fn parse_ports(text: &str) -> Vec<ComponentPorts> {
        let mut out: Vec<ComponentPorts> = Vec::new();
        for line in text.lines() {
            let f: Vec<&str> = line.split('\t').collect();
            match f.as_slice() {
                [node, pid, machine] => out.push(ComponentPorts {
                    machine: machine.to_string(),
                    node: node.to_string(),
                    pid: pid.parse().unwrap_or(0),
                    ports: Vec::new(),
                }),
                ["", way, declared, current, ros_type] => {
                    // A kind this program does not know (a newer daemon said it) is left out.
                    if let (Some(c), Some(kind)) = (out.last_mut(), PortKind::from_name(way)) {
                        c.ports.push(PortView {
                            kind,
                            declared: declared.to_string(),
                            current: current.to_string(),
                            ros_type: ros_type.to_string(),
                        });
                    }
                }
                _ => {}
            }
        }
        out
    }

    /// What changed: a line `kind\tport\tbefore\tnow` per port.
    pub fn remapped_text(done: &[Remapped]) -> String {
        done.iter().map(|d| format!("{}\t{}\t{}\t{}\n", d.kind.name(), d.port, d.before, d.now)).collect()
    }

    /// What [`remapped_text`] wrote.
    pub fn parse_remapped(text: &str) -> Vec<Remapped> {
        text.lines()
            .filter_map(|line| match line.split('\t').collect::<Vec<_>>().as_slice() {
                [way, port, before, now] => Some(Remapped {
                    kind: PortKind::from_name(way)?,
                    port: port.to_string(),
                    before: before.to_string(),
                    now: now.to_string(),
                }),
                _ => None,
            })
            .collect()
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn requests_and_answers_travel_whole() {
            let requests = [
                Request::Ports,
                Request::Remap {
                    machine: Some("robot-b".into()),
                    node: "/nav/planner".into(),
                    rules: vec![("/scan".into(), "/back".into()), ("odom".into(), "/o2".into())],
                    when_ready: Some(Duration::from_millis(1500)),
                    timeout: Duration::from_secs(5),
                },
                Request::Remap {
                    machine: None,
                    node: "/l".into(),
                    rules: vec![],
                    when_ready: None,
                    timeout: Duration::from_nanos(1),
                },
                Request::Reset { machine: None, node: "/l".into(), timeout: Duration::from_secs(2) },
                Request::Check {
                    machine: Some("robot-b".into()),
                    node: "/nav/planner".into(),
                    rules: vec![("/scan".into(), "/back".into())],
                    when_ready: Some(Duration::from_millis(1500)),
                    timeout: Duration::from_secs(5),
                },
                Request::Check {
                    machine: None,
                    node: "/l".into(),
                    rules: vec![],
                    when_ready: None,
                    timeout: Duration::from_nanos(1),
                },
            ];
            for r in requests {
                assert_eq!(Request::parse(&r.text()), Some(r.clone()), "{}", r.text());
            }
            for bad in [
                "",
                "ports\tx",
                "remap\t\t/l\tx\t1\t",
                "remap\t\t/l\t0\t1\ta=b",
                "reset\t\t/l",
                "check\t\t/l\t0\t1\ta=b",
                "check\t\t/l\t0\tx\t",
                "check\t\t/l\t0",
                "fly",
            ] {
                assert_eq!(Request::parse(&format!("v1\t{bad}")), None, "{bad:?}");
            }
            // Of another version, or of none: not read, and the daemon says why.
            assert!(Request::Ports.text().starts_with("v1\t"));
            assert_eq!(Request::parse("ports"), None, "no version");
            assert_eq!(Request::parse("v2\tports"), None, "another version");
            assert_eq!(
                (version_of("v2\tports"), version_of("ports"), version_of("v1\tports")),
                (Some(2), None, Some(1))
            );
            assert!(refusal("v2\tports").contains("version 2 of the mailbox and this cromd speaks version 1"));
            assert!(refusal("ports").contains("without a version"));
            assert!(refusal("v1\tfly").starts_with("not a request"));
            let ports = vec![
                ComponentPorts {
                    machine: "a".into(),
                    node: "/x".into(),
                    pid: 7,
                    ports: vec![PortView {
                        kind: PortKind::Output,
                        declared: "/o".into(),
                        current: "/o2".into(),
                        ros_type: "t/msg/T".into(),
                    }],
                },
                ComponentPorts { machine: "b".into(), node: "/y".into(), pid: 8, ports: vec![] },
            ];
            assert_eq!(parse_ports(&ports_text(&ports)), ports);
            let done =
                vec![Remapped { kind: PortKind::Input, port: "/a".into(), before: "/a".into(), now: "/b".into() }];
            assert_eq!(parse_remapped(&remapped_text(&done)), done);
            // Every kind travels; one that is not known is left out.
            for kind in PortKind::ALL {
                let one = vec![Remapped { kind, port: "/s".into(), before: "/s".into(), now: "/t".into() }];
                assert_eq!(parse_remapped(&remapped_text(&one)), one);
            }
            assert_eq!(parse_remapped("sideways\t/a\t/a\t/b\n"), vec![]);
            assert_eq!(parse_ports("/x\t7\ta\n\tsideways\t/o\t/o\tt/msg/T\n")[0].ports, vec![]);
        }
    }
}
