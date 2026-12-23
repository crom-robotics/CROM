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
    /// Its code for the transition failed: its run ends (D-136, B-6).
    Errored(String, Transition),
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
            Refused::Errored(node, t) => write!(f, "{node} failed to {}: its code failed and its run ends", t.name()),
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

    /// The pages of the live cycles on it.
    pub fn pages(&self) -> impl Iterator<Item = &crom_shm::StatusInfo> {
        self.pages.iter().map(|(_, info)| info)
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
        match transition(domain, node, step, left) {
            // It moved by itself since it was looked at (its own start, D-129): look again.
            Ok(_) | Err(Refused::Invalid(..)) => {}
            Err(e) => return Err(e),
        }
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
    let done = transition_asked(domain, node, transition, timeout);
    let result = crate::audit::result_of(&done);
    crate::audit::note(domain, "transition", node, transition.name(), &result, &crate::audit::this_process());
    done
}

fn transition_asked(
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
        Ok(crate::run::TRANSITION_ERROR) => Err(Refused::Errored(node.to_string(), transition)),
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
    let value = get_parameters(component, node, &[name], timeout)?.into_iter().next().flatten();
    value.ok_or_else(|| format!("{node} has no parameter called '{name}'"))
}

/// The values of parameters `names` of `node` in one request, in their order (`None` for one
/// it has not), as `component`; waits at most `timeout`.
pub fn get_parameters<S: Source>(
    component: &mut Component<S>,
    node: &str,
    names: &[&str],
    timeout: Duration,
) -> Result<Vec<Option<ParamValue>>, String> {
    let unreadable = |e: crate::MessageError| format!("{node}: an answer that cannot be read: {}", e.0);
    let request = names_request(names).map_err(unreadable)?;
    let answer = parameter_service(component, node, "get_parameters", "GetParameters", &request, timeout)?;
    let mut r = Reader::new(&answer).map_err(unreadable)?;
    (0..r.count(1).map_err(unreadable)?).map(|_| wire::read_value(&mut r).map_err(unreadable)).collect()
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
    let done = set_parameters_asked(component, node, values, timeout);
    let detail: Vec<String> = values.iter().map(|(n, v)| format!("{n}:={}", v.to_text())).collect();
    let result = crate::audit::result_of(&done);
    let domain = component.domain().clone();
    crate::audit::note(&domain, "parameter", node, &detail.join(" "), &result, &crate::audit::this_process());
    done
}

fn set_parameters_asked<S: Source>(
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

/// How a request to another component ended (D-123).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AskedOutcome {
    /// Done: the transition made, the parameters taken.
    Done,
    /// What was asked to be told: a view of the system, as JSON ([`Manager::system_view`]).
    Told(String),
    /// Not done: what kind of reason (refused or failed; withdrawn, it will never be made;
    /// or still in progress when time ran out, D-108) and why.
    NotDone {
        /// The kind of reason.
        how: crate::modes::ModeHow,
        /// Why, in words.
        why: String,
    },
}

enum Job {
    Transition(String, Transition),
    Parameters(String, Vec<(String, ParamValue)>),
    View(String, Option<String>),
}

#[derive(Default)]
struct Desk {
    jobs: std::collections::VecDeque<(u64, Job)>,
    done: std::collections::BTreeMap<u64, AskedOutcome>,
    // Requests nobody follows any more: their answers are not kept.
    dropped: std::collections::BTreeSet<u64>,
    next: u64,
}

struct Office {
    domain: Domain,
    timeout: Duration,
    desk: std::sync::Mutex<Desk>,
    woken: std::sync::Condvar,
}

impl Office {
    fn desk(&self) -> std::sync::MutexGuard<'_, Desk> {
        self.desk.lock().unwrap_or_else(|e| e.into_inner())
    }

    // Does the requests, one after another, until stopped.
    fn work(&self, stop: &crom_shm::Stop) {
        // Parameters are asked of a component through services: one of its own, made the
        // first time it is needed, a tool as those of `crom` (never seen as part of a system).
        let mut asker: Option<Component> = None;
        while !stop.stopped() {
            let job = {
                let mut desk = self.desk();
                match desk.jobs.pop_front() {
                    Some(job) => job,
                    None => {
                        let _ = self.woken.wait_timeout(desk, Duration::from_millis(100));
                        continue;
                    }
                }
            };
            let (key, job) = job;
            let answer = match job {
                Job::View(what, argument) => {
                    let told = match crate::system::asks_component(&what) {
                        false => crate::system::answer(&self.domain, &what, argument.as_deref()),
                        true => match self.asker(&mut asker) {
                            Some(c) => crate::system::answer_asking(c, &what, argument.as_deref(), self.timeout),
                            None => Err("no component to ask with".into()),
                        },
                    };
                    match told {
                        Ok(json) => AskedOutcome::Told(json),
                        Err(why) => AskedOutcome::NotDone { how: crate::modes::ModeHow::Failed, why },
                    }
                }
                Job::Transition(node, t) => match transition(&self.domain, &node, t, self.timeout) {
                    Ok(_) => AskedOutcome::Done,
                    Err(e) => AskedOutcome::NotDone { how: how_of(&e), why: e.to_string() },
                },
                Job::Parameters(node, values) => match self.asker(&mut asker) {
                    None => AskedOutcome::NotDone {
                        how: crate::modes::ModeHow::Failed,
                        why: "no component to ask parameters with".into(),
                    },
                    Some(c) => {
                        let values: Vec<(&str, ParamValue)> =
                            values.iter().map(|(n, v)| (n.as_str(), v.clone())).collect();
                        match set_parameters(c, &node, &values, self.timeout) {
                            Ok(()) => AskedOutcome::Done,
                            Err(why) => AskedOutcome::NotDone { how: crate::modes::ModeHow::Failed, why },
                        }
                    }
                },
            };
            let mut desk = self.desk();
            if !desk.dropped.remove(&key) {
                desk.done.insert(key, answer);
            }
            drop(desk);
            self.woken.notify_all();
        }
    }
}

impl Office {
    // The component that asks, made the first time it is needed.
    fn asker<'a>(&self, asker: &'a mut Option<Component>) -> Option<&'a mut Component> {
        if asker.is_none() {
            *asker = Component::builder(&format!("crom_cli_manage_{}", std::process::id()))
                .domain(self.domain.clone())
                .autostart(false)
                .build()
                .ok();
        }
        asker.as_mut()
    }
}

fn how_of(e: &Refused) -> crate::modes::ModeHow {
    match e {
        Refused::Withdrawn(..) => crate::modes::ModeHow::Withdrawn,
        Refused::InProgress(..) => crate::modes::ModeHow::InProgress,
        _ => crate::modes::ModeHow::Failed,
    }
}

/// Asks things of other components without waiting (D-123): a transition, parameters; or
/// what the system looks like (D-151). A
/// thread of its own makes each request, one after another; whoever asked looks at how it
/// went with [`Asked::outcome`], also inside a step. Made outside a step.
pub struct Manager {
    office: std::sync::Arc<Office>,
    _worker: std::sync::Arc<crom_shm::Worker>,
}

impl Manager {
    /// For the components of `domain`, waiting at most `timeout` for each to answer.
    pub fn new(domain: &Domain, timeout: Duration) -> Result<Manager, crate::Error> {
        if timeout.is_zero() {
            return Err(crate::Error::Argument("a manager needs some time for each answer".into()));
        }
        let office = std::sync::Arc::new(Office {
            domain: domain.clone(),
            timeout,
            desk: std::sync::Mutex::new(Desk::default()),
            woken: std::sync::Condvar::new(),
        });
        let working = office.clone();
        let worker =
            crom_shm::Worker::spawn("crom-manage", move |stop| working.work(stop)).map_err(crate::Error::Io)?;
        Ok(Manager { office, _worker: std::sync::Arc::new(worker) })
    }

    fn ask(&self, job: Job) -> Asked {
        let mut desk = self.office.desk();
        desk.next += 1;
        let key = desk.next;
        desk.jobs.push_back((key, job));
        drop(desk);
        self.office.woken.notify_all();
        Asked { office: self.office.clone(), _worker: self._worker.clone(), key }
    }

    /// Takes `node` (its full name) through `transition`, without waiting.
    pub fn transition(&self, node: &str, transition: Transition) -> Asked {
        self.ask(Job::Transition(node.to_string(), transition))
    }

    /// Gives `node` the parameters `values` in one request, without waiting: judged by it
    /// as when given any other way.
    pub fn set_parameters(&self, node: &str, values: &[(&str, ParamValue)]) -> Asked {
        self.ask(Job::Parameters(node.to_string(), values.iter().map(|(n, v)| (n.to_string(), v.clone())).collect()))
    }

    /// Asks what `crom <what> --json` says of the domain ([`crate::system::answer`]), without
    /// waiting: its outcome is [`AskedOutcome::Told`] with that text, a moment later. So a
    /// step that watches the system (which nodes are there, who writes what) asks in one
    /// cycle and looks in another (D-151). A question that is not one is refused at once.
    pub fn system_view(&self, what: &str, argument: Option<&str>) -> Result<Asked, crate::Error> {
        crate::system::asks_well(what, argument).map_err(crate::Error::Argument)?;
        Ok(self.ask(Job::View(what.to_string(), argument.map(str::to_string))))
    }
}

/// A request to another component, to follow.
pub struct Asked {
    office: std::sync::Arc<Office>,
    _worker: std::sync::Arc<crom_shm::Worker>,
    key: u64,
}

impl Asked {
    /// How it went; `None` while it is being made. Never waits: also inside a step.
    pub fn outcome(&self) -> Option<AskedOutcome> {
        self.office.desk().done.get(&self.key).cloned()
    }

    /// Waits at most `timeout` for how it went (outside a step).
    pub fn wait(&self, timeout: Duration) -> Result<AskedOutcome, crate::Error> {
        crate::run::may_wait("a request to another component", "wait", "outcome() in a later cycle")?;
        let deadline = Instant::now() + timeout;
        let mut desk = self.office.desk();
        loop {
            if let Some(answer) = desk.done.get(&self.key) {
                return Ok(answer.clone());
            }
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Err(crate::Error::Unanswered {
                    name: "a request to another component".into(),
                    reason: format!("no answer in {} ms", timeout.as_millis()),
                });
            }
            desk = self.office.woken.wait_timeout(desk, left).unwrap_or_else(|e| e.into_inner()).0;
        }
    }
}

impl Drop for Asked {
    fn drop(&mut self) {
        let mut desk = self.office.desk();
        if desk.done.remove(&self.key).is_none() {
            desk.dropped.insert(self.key);
        }
    }
}
