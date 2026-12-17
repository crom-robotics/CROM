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
    /// It did not take the transition in time, and it was withdrawn: it will never be made
    /// (D-108).
    Withdrawn(String, Transition),
    /// It took the transition and did not finish in time: it is being made.
    InProgress(String, Transition),
    /// It did not answer, or its page could not be used.
    NoAnswer(String, String),
    /// It cannot be put at work: it is finalized, not running, says nothing of its life
    /// cycle, or was not at work in time (`bring_up`).
    NotUp(String, String),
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
            Refused::Withdrawn(node, t) => {
                write!(f, "{node} did not take {} in time: withdrawn, it will not be made", t.name())
            }
            Refused::InProgress(node, t) => write!(f, "{node} is still making {}: it did not finish in time", t.name()),
            Refused::NoAnswer(node, why) => write!(f, "{node}: {why}"),
            Refused::NotUp(node, why) => write!(f, "{node} {why}"),
        }
    }
}

// The status page of the live component `node` of `domain`.
fn page(domain: &Domain, node: &str) -> Result<(std::path::PathBuf, crom_shm::StatusInfo), Refused> {
    Board::take(domain).map_err(|e| Refused::NoAnswer(node.to_string(), e))?.page(node)
}

/// Where the live component `node` (its full name) of `domain` is in its life cycle, and
/// what its page says of the last thing that happened to it (a reaction, a stuck step).
pub fn look(domain: &Domain, node: &str) -> Result<Look, Refused> {
    page(domain, node).map(|(_, info)| Look::of(info))
}

/// The pages of the live components of a domain, read once (D-118): whoever looks at
/// several components in one go (the restarts, the modes) sees them all as they were at
/// one moment, for the price of one reading.
#[derive(Debug, Default)]
pub struct Board {
    pages: Vec<(std::path::PathBuf, crom_shm::StatusInfo)>,
}

impl Board {
    /// The pages of `domain` now.
    pub fn take(domain: &Domain) -> Result<Board, String> {
        let pages = crom_shm::scan_status(&domain.status_dir()).map_err(|e| e.to_string())?;
        Ok(Board { pages: pages.into_iter().filter(|(_, info)| info.alive).collect() })
    }

    /// [`look`], on this board.
    pub fn look(&self, node: &str) -> Result<Look, Refused> {
        self.page(node).map(|(_, info)| Look::of(info))
    }

    fn page(&self, node: &str) -> Result<(std::path::PathBuf, crom_shm::StatusInfo), Refused> {
        let mut found: Vec<_> = self.pages.iter().filter(|(_, info)| info.name == node).cloned().collect();
        match found.len() {
            0 => Err(Refused::NotRunning(node.to_string())),
            1 => Ok(found.remove(0)),
            n => Err(Refused::Several(node.to_string(), n)),
        }
    }
}

/// What a component that says nothing of its life cycle (not managed) means to
/// [`bring_up`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unmanaged {
    /// It works as it runs: up already.
    IsUp,
    /// It cannot be brought up: an error.
    IsError,
}

/// Takes the live component `node` of `domain` to Active, a step at a time, before
/// `deadline`: the one way the daemon puts a component to work (a restart, a mode). Why
/// not, as a [`Refused`]: withdrawn or in progress when a transition ran out of time.
pub fn bring_up(domain: &Domain, node: &str, deadline: Instant, unmanaged: Unmanaged) -> Result<(), Refused> {
    let not_up = |why: &str| Refused::NotUp(node.to_string(), why.to_string());
    loop {
        let left = deadline.saturating_duration_since(Instant::now());
        if left.is_zero() {
            return Err(not_up("was not at work in time"));
        }
        let state = look(domain, node).map_err(|e| match e {
            Refused::NotRunning(_) => not_up("is not running"),
            e => e,
        })?;
        let step = match state.state {
            Some(State::Active) => return Ok(()),
            None if unmanaged == Unmanaged::IsUp => return Ok(()),
            None => return Err(not_up("does not say where it is in its life cycle")),
            Some(State::Inactive) => Transition::Activate,
            Some(State::Unconfigured) => Transition::Configure,
            Some(State::Finalized) => return Err(not_up("is finalized")),
        };
        transition(domain, node, step, left)?;
    }
}

impl Look {
    fn of(info: crom_shm::StatusInfo) -> Look {
        Look { state: State::from_code(info.status.lifecycle), cause: info.cause, stuck: info.stuck, pid: info.pid }
    }
}

/// How a live component is, as its page says.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Look {
    /// Where it is in its life cycle; `None` if it says nothing (not managed).
    pub state: Option<State>,
    /// Why a reaction took it out of work, or that its step is stuck: for people.
    pub cause: String,
    /// Its step is stuck, and had run this long when it was said (D-118).
    pub stuck: Option<Duration>,
    /// The process it runs in: another one means it was started again.
    pub pid: u32,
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
        Err(crom_shm::RequestError::Timeout) => Err(Refused::Withdrawn(node.to_string(), transition)),
        Err(crom_shm::RequestError::InProgress) => Err(Refused::InProgress(node.to_string(), transition)),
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
    if !client.wait_for_server(deadline).map_err(|e| e.to_string())? {
        return Err(format!("{node} has no parameters: nobody serves {node}/{name}"));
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

fn names_request(names: &[&str]) -> Result<Vec<u8>, crate::MessageError> {
    let mut out = Vec::new();
    let mut w = Writer::new(&mut out);
    w.len(names.len())?;
    names.iter().try_for_each(|name| w.string(name))?;
    Ok(out)
}

/// The names of the parameters of `node`, all of them, as `component`; waits at most `timeout`.
pub fn list_parameters<S: Source>(
    component: &mut Component<S>,
    node: &str,
    timeout: Duration,
) -> Result<Vec<String>, String> {
    let unreadable = |e: crate::MessageError| format!("{node}: an answer that cannot be read: {}", e.0);
    let mut request = Vec::new();
    {
        // No prefixes, and all the way down.
        let mut w = Writer::new(&mut request);
        w.u32(0);
        w.u64(0);
    }
    let answer = parameter_service(component, node, "list_parameters", "ListParameters", &request, timeout)?;
    let mut r = Reader::new(&answer).map_err(unreadable)?;
    let count = r.count(4).map_err(unreadable)?;
    (0..count).map(|_| r.string().map_err(unreadable)).collect()
}

/// The value of parameter `name` of `node`, as `component`; waits at most `timeout`.
pub fn get_parameter<S: Source>(
    component: &mut Component<S>,
    node: &str,
    name: &str,
    timeout: Duration,
) -> Result<ParamValue, String> {
    let unreadable = |e: crate::MessageError| format!("{node}: an answer that cannot be read: {}", e.0);
    let request = names_request(&[name]).map_err(unreadable)?;
    let answer = parameter_service(component, node, "get_parameters", "GetParameters", &request, timeout)?;
    let mut r = Reader::new(&answer).map_err(unreadable)?;
    let value = match r.count(1).map_err(unreadable)? {
        0 => None,
        _ => wire::read_value(&mut r).map_err(unreadable)?,
    };
    value.ok_or_else(|| format!("{node} has no parameter called '{name}'"))
}

/// What `node` says of its parameters `names` (type, limits, read only, what it is for), as
/// `component`; waits at most `timeout`. One it does not have comes with type 0.
pub fn describe_parameters<S: Source>(
    component: &mut Component<S>,
    node: &str,
    names: &[&str],
    timeout: Duration,
) -> Result<Vec<wire::Described>, String> {
    let unreadable = |e: crate::MessageError| format!("{node}: an answer that cannot be read: {}", e.0);
    let request = names_request(names).map_err(unreadable)?;
    let answer = parameter_service(component, node, "describe_parameters", "DescribeParameters", &request, timeout)?;
    let mut r = Reader::new(&answer).map_err(unreadable)?;
    (0..r.count(1).map_err(unreadable)?).map(|_| wire::read_descriptor(&mut r).map_err(unreadable)).collect()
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
