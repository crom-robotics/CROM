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

use crate::Error;
use crom_core::domain::Domain;
use crom_core::endpoint::scan;
use crom_core::names;
use crom_shm::control::{self, ControlInfo, ControlRule};
use std::time::Duration;

/// A port of a component, as seen from outside.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PortView {
    /// It writes (otherwise it reads).
    pub output: bool,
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
    /// It writes (otherwise it reads).
    pub output: bool,
    /// Where it pointed.
    pub before: String,
    /// Where it points now.
    pub now: String,
}

fn view(info: ControlInfo) -> ComponentPorts {
    let ports = info
        .ports
        .into_iter()
        .map(|p| PortView { output: p.output, declared: p.declared, current: p.current, ros_type: p.ros_type })
        .collect();
    ComponentPorts { node: info.node, pid: info.pid, ports }
}

/// The components of `domain` that can be rewired, and their ports.
pub fn ports(domain: &Domain) -> Vec<ComponentPorts> {
    control::controls(&domain.control_dir()).into_iter().map(view).collect()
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
    let (namespace, node) = fqn.rsplit_once('/').unwrap_or(("", fqn));
    let namespace = if namespace.is_empty() { "/" } else { namespace };
    Ok(names::resolve(namespace, node, name)?)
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
    let (info, fqn) = find(domain, node)?;
    if rules.is_empty() {
        return Ok(Vec::new());
    }
    // Every rule checked before anything is asked.
    let records: Vec<_> =
        scan(&domain.endpoints_dir()).unwrap_or_default().into_iter().filter_map(|(_, r)| r.ok()).collect();
    let mut asked: Vec<(ControlRule, &control::PortEntry)> = Vec::new();
    let mut problems = Vec::new();
    for (from, to) in rules {
        let said = format!("{from}:={to}");
        let port = resolve_for(&fqn, from).ok().and_then(|from| {
            info.ports.iter().find(|p| p.declared == from).or_else(|| info.ports.iter().find(|p| p.current == from))
        });
        let Some(port) = port else {
            let names: Vec<&str> = info.ports.iter().map(|p| p.declared.as_str()).collect();
            problems.push(format!("{said}: {fqn} has no port {from} (it has: {})", names.join(", ")));
            continue;
        };
        let target = match resolve_for(&fqn, to) {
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
        let wait = if port.output { None } else { when_ready };
        asked.push((ControlRule { port: port.index, target, wait }, port));
    }
    if !problems.is_empty() {
        return Err(fail(format!("nothing changed: {}", problems.join("; "))));
    }
    let request: Vec<ControlRule> = asked.iter().map(|(r, _)| r.clone()).collect();
    let answers = control::ask(&info.path, &request, timeout).map_err(|e| fail(format!("{fqn}: {e}")))?;
    let mut done = Vec::new();
    let mut failed = Vec::new();
    for ((rule, port), answer) in asked.iter().zip(answers) {
        match answer {
            Some((control::REMAP_OK, _)) => done.push(Remapped {
                port: port.declared.clone(),
                output: port.output,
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

/// Points every port of component `node` back where it was declared.
pub fn reset(domain: &Domain, node: &str, timeout: Duration) -> Result<Vec<Remapped>, Error> {
    let (info, fqn) = find(domain, node)?;
    let rules: Vec<(&str, &str)> = info
        .ports
        .iter()
        .filter(|p| p.current != p.declared)
        .map(|p| (p.declared.as_str(), p.declared.as_str()))
        .collect();
    remap(domain, &fqn, &rules, None, timeout)
}
