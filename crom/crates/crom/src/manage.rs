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

//! Managing a component from outside: taking it through its life cycle and giving it
//! parameters. What `crom lifecycle set` and `crom param set` do, and the daemon when it
//! changes the mode of the system (D-105).

use crate::component::{Component, Options};
use crate::msg::cdr::{Reader, Writer};
use crate::param::{wire, ParamValue};
use crate::run::{State, Transition};
use crom_core::domain::Domain;
use crom_idl::Source;
use std::time::{Duration, Instant};

/// Why a transition was not made.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Refused {
    /// No live component of this machine with that name runs cycles.
    NotRunning(String),
    /// Several processes have a component with that name.
    Several(String, usize),
    /// It cannot make that transition from where it is.
    Invalid(String, Option<State>, Transition),
    /// It tried, and its code said no: it stays where it was.
    Failed(String, Option<State>, Transition),
    /// It answered something that is not an answer.
    Unknown(String, u64),
    /// It did not answer, or its page could not be used.
    NoAnswer(String, String),
}

impl std::fmt::Display for Refused {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let name = |s: &Option<State>| s.map_or("unknown", State::name);
        match self {
            Refused::NotRunning(node) => write!(f, "no local component called '{node}' is running cycles"),
            Refused::Several(node, n) => write!(f, "{n} processes have a component called '{node}'"),
            Refused::Invalid(node, s, t) => write!(f, "{node} is {}: it cannot {} from there", name(s), t.name()),
            Refused::Failed(node, s, t) => write!(f, "{node} refused to {}: it stays {}", t.name(), name(s)),
            Refused::Unknown(node, code) => write!(f, "{node} did not understand the request (answer {code})"),
            Refused::NoAnswer(node, why) => write!(f, "{node}: {why}"),
        }
    }
}

// The status page of the live component `node` of `domain`.
fn page(domain: &Domain, node: &str) -> Result<(std::path::PathBuf, crom_shm::StatusInfo), Refused> {
    let found =
        crom_shm::scan_status(&domain.status_dir()).map_err(|e| Refused::NoAnswer(node.to_string(), e.to_string()))?;
    let mut found: Vec<_> = found.into_iter().filter(|(_, info)| info.alive && info.name == node).collect();
    match found.len() {
        0 => Err(Refused::NotRunning(node.to_string())),
        1 => Ok(found.remove(0)),
        n => Err(Refused::Several(node.to_string(), n)),
    }
}

/// Where the live component `node` (its full name) of `domain` is in its life cycle, and
/// what its page says of the last thing that happened to it (a reaction, a stuck step).
pub fn state(domain: &Domain, node: &str) -> Result<(Option<State>, String), Refused> {
    let (_, info) = page(domain, node)?;
    Ok((State::from_code(info.status.lifecycle), info.cause))
}

/// [`state`], and the process it runs in: another one means it was started again.
pub fn state_in(domain: &Domain, node: &str) -> Result<(Option<State>, String, u32), Refused> {
    let (_, info) = page(domain, node)?;
    Ok((State::from_code(info.status.lifecycle), info.cause, info.pid))
}

/// Takes the live component `node` (its full name) of `domain` through `transition`,
/// waiting at most `timeout` for it to answer: where it was and where it is now.
pub fn transition(
    domain: &Domain,
    node: &str,
    transition: Transition,
    timeout: Duration,
) -> Result<(Option<State>, Option<State>), Refused> {
    let (path, info) = page(domain, node)?;
    let before = State::from_code(info.status.lifecycle);
    match crom_shm::request(&path, transition as u64, timeout) {
        // Where an accepted transition leads is known; the component may already be gone
        // (after a shutdown) when we look.
        Ok(crate::run::TRANSITION_OK) => Ok((before, before.and_then(|s| transition.from(s)))),
        Ok(crate::run::TRANSITION_INVALID) => Err(Refused::Invalid(node.to_string(), before, transition)),
        Ok(crate::run::TRANSITION_FAILED) => Err(Refused::Failed(node.to_string(), before, transition)),
        Ok(other) => Err(Refused::Unknown(node.to_string(), other)),
        Err(e) => Err(Refused::NoAnswer(node.to_string(), e.to_string())),
    }
}

/// Asks service `name` of the parameters of `node` (`set_parameters`, type
/// `SetParameters`...) with `request`, as `component`, and waits at most `timeout` for
/// its answer.
pub fn parameter_service<S: Source>(
    component: &mut Component<S>,
    node: &str,
    name: &str,
    service: &str,
    request: &[u8],
    timeout: Duration,
) -> Result<Vec<u8>, String> {
    let service = format!("rcl_interfaces/srv/{service}");
    let mut client =
        component.client_bytes(&format!("{node}/{name}"), &service, Options::default()).map_err(|e| e.to_string())?;
    let deadline = Instant::now() + timeout;
    while !client.server_ready() {
        if Instant::now() >= deadline {
            return Err(format!("{node} has no parameters: nobody serves {node}/{name}"));
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    let number = client.call(request).map_err(|e| e.to_string())?;
    loop {
        while let Some((answered, bytes)) = client.take().map_err(|e| e.to_string())? {
            if answered == number {
                return Ok(bytes.to_vec());
            }
        }
        let left = deadline.saturating_duration_since(Instant::now());
        if left.is_zero() {
            return Err(format!("{node} did not answer in {} s", timeout.as_secs_f64()));
        }
        client.wait(left.min(Duration::from_millis(50))).map_err(|e| e.to_string())?;
    }
}

/// Gives `node` the parameters `values`, as `component`, in one request; waits at most
/// `timeout`. Every value is judged by the component as when given any other way; the
/// first it refuses is the error, with its reason.
pub fn set_parameters<S: Source>(
    component: &mut Component<S>,
    node: &str,
    values: &[(&str, ParamValue)],
    timeout: Duration,
) -> Result<(), String> {
    let unreadable = |e: crate::MessageError| format!("{node}: an answer that cannot be read: {}", e.0);
    let mut request = Vec::new();
    let pairs: Vec<(&str, &ParamValue)> = values.iter().map(|(n, v)| (*n, v)).collect();
    wire::put_parameters(&mut Writer::new(&mut request), &pairs).map_err(unreadable)?;
    let answer = parameter_service(component, node, "set_parameters", "SetParameters", &request, timeout)?;
    let mut r = Reader::new(&answer).map_err(unreadable)?;
    let results = r.count(1).map_err(unreadable)?;
    if results < values.len() {
        return Err(format!("{node} did not say whether it changed all of them"));
    }
    for _ in values {
        wire::read_result(&mut r).map_err(unreadable)?.map_err(|reason| format!("{node}: {reason}"))?;
    }
    Ok(())
}
