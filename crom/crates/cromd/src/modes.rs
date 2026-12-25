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

//! The modes of the system (D-105): the daemon takes the components of its machine from one
//! mode to another, when asked (`crom mode set`) or when a rule says so, and says where it
//! is. In a thread of its own: a change may take its time, and the loop of the daemon goes
//! on meanwhile. It sleeps until asked, until the daemon has news (a process died, a page
//! changed), or until a watched topic would turn stale.

use crom::modes::{Condition, ModeEvent, ModeHow, ModeStatus, Phase, Request, Table};
use crom::supervise::Seen;
use crom::{Domain, State, Transition};
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

// The mode, as `std_msgs/msg/String` carries it on the topic of the mode (written here: the
// types of ROS 2 interfaces are in the crates `crom_<package>`, which cromd does not use).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
struct ModeText(String);

impl ModeText {
    fn new(text: String) -> Self {
        ModeText(text)
    }
}

impl crom::Message for ModeText {
    const TYPE: &'static str = "std_msgs/msg/String";

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), crom::MessageError> {
        crom::msg::cdr::text(self.0.as_bytes())?;
        crom::msg::cdr::Writer::new(out).string(&self.0)
    }

    fn decode(bytes: &[u8]) -> Result<Self, crom::MessageError> {
        Ok(ModeText(crom::msg::cdr::Reader::new(bytes)?.string()?))
    }
}

/// The topic the mode is said on, latched: a component or a node of ROS 2 reads it.
pub(crate) const TOPIC: &str = "/crom/mode";

/// How long the thread of the modes may take to be ready: its component made (D-168).
const READY_WITHIN: Duration = Duration::from_secs(10);

/// What a stale rule waits before it looks again at an input it could not read (D-168).
const UNKNOWN_AGAIN: Duration = Duration::from_secs(1);

// What wakes a thread of the daemon that sleeps until there is news (the modes, the restarts).
#[derive(Default)]
pub(crate) struct Wake {
    poked: Mutex<bool>,
    moved: Condvar,
    pub(crate) stop: AtomicBool,
}

impl Wake {
    pub(crate) fn poke(&self) {
        *self.poked.lock().unwrap_or_else(|e| e.into_inner()) = true;
        self.moved.notify_all();
    }

    // Until poked or stopped, or for at most `limit` if any.
    pub(crate) fn wait(&self, limit: Option<Duration>) {
        let mut poked = self.poked.lock().unwrap_or_else(|e| e.into_inner());
        if !*poked && !self.stop.load(Ordering::SeqCst) {
            poked = match limit {
                Some(limit) => self.moved.wait_timeout(poked, limit).unwrap_or_else(|e| e.into_inner()).0,
                None => self.moved.wait(poked).unwrap_or_else(|e| e.into_inner()),
            };
        }
        *poked = false;
    }
}

/// The modes of the machine, kept by a thread of the daemon.
pub(crate) struct Manager {
    /// The table it keeps.
    pub(crate) table: Table,
    wake: Arc<Wake>,
    worker: Option<crom_shm::Worker>,
    supervision: Arc<crate::supervise::Shared>,
}

impl Manager {
    /// Starts keeping `table` for `domain`: it goes to its initial mode now.
    pub(crate) fn start(
        domain: Domain,
        table: Table,
        host: &str,
        voice: crate::blackbox::Voice,
        supervision: Arc<crate::supervise::Shared>,
    ) -> Result<Self, String> {
        let wake = Arc::new(Wake::default());
        // Told when a supervised component is lost (D-112): its rule is looked at at once.
        supervision.tell(Some(wake.clone()));
        let name = format!(
            "_crom_{}",
            host.chars().map(|c| if c.is_ascii_alphanumeric() { c } else { '_' }).collect::<String>()
        );
        let (kept, woken, shared) = (table.clone(), wake.clone(), supervision.clone());
        // Ready once its component is made: a failure is the error of the start (D-168).
        let ready = move |_: &crom_shm::Stop| Keeper::new(domain, kept, &name, woken, voice, shared);
        let worker = crom_shm::Worker::start("cromd-modes", READY_WITHIN, ready, |_, mut keeper: Keeper| {
            // An essential thread: it answers the watchdog in its loop (Aud-9).
            let poked = keeper.wake.clone();
            let pulse = crate::health::register("modes", move || poked.poke());
            keeper.run(&pulse);
        })
        .map_err(|e| format!("cannot start the thread of the modes: {e}"))?;
        Ok(Manager { table, wake, worker: Some(worker), supervision })
    }

    /// There is news (a request, a process gone, a page changed): it looks.
    pub(crate) fn poke(&self) {
        self.wake.poke();
    }

    /// Why its thread ended without being asked (a panic, or its loop that returned): the
    /// modes are kept no more, and the daemon starts it again.
    pub(crate) fn died(&self) -> Option<String> {
        self.worker.as_ref().and_then(crom_shm::Worker::died)
    }
}

impl Drop for Manager {
    fn drop(&mut self) {
        self.wake.stop.store(true, Ordering::SeqCst);
        self.wake.poke();
        drop(self.worker.take());
        // No modes any more: the restarts put back whatever falls, and tell nobody.
        self.supervision.tell(None);
        self.supervision.want(None);
    }
}

// A topic a rule watches: what reads it, once its type is known, and since when.
struct Watched {
    reader: Option<crom::BytesIn>,
    armed: Instant,
}

// Why a step of a change failed, and what kind of reason that is (D-121).
fn refused(e: crom::manage::Refused) -> (ModeHow, String) {
    let how = match e {
        crom::manage::Refused::Withdrawn(..) => ModeHow::Withdrawn,
        crom::manage::Refused::InProgress(..) => ModeHow::InProgress,
        _ => ModeHow::Failed,
    };
    (how, e.to_string())
}

struct Keeper {
    domain: Domain,
    table: Table,
    wake: Arc<Wake>,
    component: crom::Component,
    said: crom::Out<ModeText>,
    // Each change as a span of `crom trace` (row `/crom/modes:<to> <how>`), beside the cycles.
    trace: Option<crom_shm::TraceWriter>,
    current: Option<String>,
    // Until when the rules wait after the last mode reached (`settle`, D-121).
    settled: Instant,
    status: ModeStatus,
    watched: BTreeMap<String, Watched>,
    // What it answers the watchdog with (Aud-9): busy while a change waits for its components.
    pulse: Option<Arc<crate::health::Pulse>>,
    voice: crate::blackbox::Voice,
    // What it shares with the restarts of the machine (D-112).
    supervision: Arc<crate::supervise::Shared>,
    // Where the cycles see that another mode was reached (D-121), and the last one told.
    epoch: Option<crom_shm::Epoch>,
    told: Option<String>,
}

// What a rule says when it is looked at (D-168).
enum Verdict {
    // Its condition holds: how.
    Holds(String),
    // It does not.
    No,
    // Its input cannot be read: why.
    Unknown(String),
}

impl Keeper {
    fn new(
        domain: Domain,
        table: Table,
        name: &str,
        wake: Arc<Wake>,
        voice: crate::blackbox::Voice,
        supervision: Arc<crate::supervise::Shared>,
    ) -> Result<Self, String> {
        let mut component = crom::Component::builder(name)
            .domain(domain.clone())
            .autostart(false)
            .build()
            .map_err(|e| e.to_string())?;
        let latched = crom::Options { transient_local: true, ..crom::Options::default() };
        let said = component.connect_out_with::<ModeText>(TOPIC, latched).map_err(|e| e.to_string())?;
        // Where an earlier daemon left the requests: only newer ones count.
        let number = std::fs::read_to_string(domain.daemon_mode_request())
            .ok()
            .and_then(|t| Request::decode(&t))
            .map_or(0, |r| r.number);
        let status = ModeStatus {
            number,
            asked: table.initial.clone(),
            reached: None,
            phase: Phase::Changing,
            cause: "start".into(),
            missing: Vec::new(),
            how: None,
            unknown: Vec::new(),
        };
        let trace = crom_shm::TraceWriter::create(&domain.trace_dir(), "/crom/modes", 256)
            .map_err(|e| {
                voice.say(crom::blackbox::Kind::Mode, crom::Level::Warn, &format!("no trace of the changes: {e}"))
            })
            .ok();
        let epoch = crom_shm::Epoch::open(domain.shm_dir()).ok();
        Ok(Keeper {
            pulse: None,
            domain,
            table,
            wake,
            component,
            said,
            trace,
            current: None,
            settled: Instant::now(),
            status,
            watched: BTreeMap::new(),
            epoch,
            told: None,
            voice,
            supervision,
        })
    }

    fn stopped(&self) -> bool {
        self.wake.stop.load(Ordering::SeqCst)
    }

    fn run(&mut self, pulse: &crate::health::Registered) {
        self.pulse = Some(pulse.pulse());
        let initial = self.table.initial.clone();
        self.go(&initial, "start".into());
        while !self.stopped() {
            pulse.answer();
            if let Some(request) = self.asked() {
                self.status.number = request.number;
                self.status.how = None;
                self.go(&request.mode, request.by);
                continue;
            }
            if let Some((go, why)) = self.rule() {
                self.status.how = None;
                self.go(&go, why);
                continue;
            }
            // Woken when the rules start acting again, or when a watched topic turns stale.
            let settling = self.settled.checked_duration_since(Instant::now());
            let limit = match (self.next_stale(), settling) {
                (Some(a), Some(b)) => Some(a.min(b)),
                (a, b) => a.or(b),
            };
            self.wake.wait(limit);
        }
    }

    // A request not taken yet, of a mode there is.
    fn asked(&mut self) -> Option<Request> {
        let request = Request::decode(&std::fs::read_to_string(self.domain.daemon_mode_request()).ok()?)?;
        if request.number <= self.status.number {
            return None;
        }
        if self.table.mode(&request.mode).is_none() {
            self.status.number = request.number;
            self.status.phase = Phase::Failed;
            self.status.asked = request.mode.clone();
            self.status.missing = vec![format!("no mode '{}'", request.mode)];
            self.write_status();
            return None;
        }
        Some(request)
    }

    // Whether `rule` can change anything now: the rules wait while the system settles,
    // and a rule only goes to a mode safer than this one. The same for acting and for
    // waking (D-168): a rule that cannot change anything never wakes the thread.
    fn eligible(&self, rule: &crom::modes::Rule) -> bool {
        if Instant::now() < self.settled {
            return false;
        }
        let Some(rank) = self.current.as_deref().and_then(|c| self.table.rank(c)) else { return false };
        self.table.rank(&rule.go).is_some_and(|go| go > rank)
    }

    // The first rule that can change something and whose condition holds (or is unknown,
    // where the table says unknown acts). A rule whose input cannot be read is unknown for
    // that rule only: the others are still looked at (D-168), and the status says it.
    fn rule(&mut self) -> Option<(String, String)> {
        let rules: Vec<_> = self.table.rules.iter().filter(|r| self.eligible(r)).cloned().collect();
        // Every component as it is at one moment, read once for every rule (D-118).
        let board = match rules.iter().any(|r| matches!(r.when, Condition::Lost(_))) {
            true => Some(crom::manage::Board::take(&self.domain).map_err(|e| e.to_string())),
            false => None,
        };
        let mut unknown = Vec::new();
        let mut acts = None;
        for rule in rules {
            let verdict = match &rule.when {
                Condition::Lost(component) => match board.as_ref() {
                    Some(Ok(board)) => self.lost(board, component).map_or(Verdict::No, Verdict::Holds),
                    Some(Err(why)) => Verdict::Unknown(format!("the board of the components cannot be read: {why}")),
                    None => Verdict::No,
                },
                Condition::Stale(topic, after) => self.stale(topic, *after),
            };
            match verdict {
                Verdict::Holds(how) => {
                    acts = Some((rule.go.clone(), format!("rule {}: {how}", rule.describe())));
                    break;
                }
                Verdict::Unknown(why) if self.table.on_unknown == crom::modes::OnUnknown::Act => {
                    acts = Some((rule.go.clone(), format!("rule {}: unknown ({why})", rule.describe())));
                    break;
                }
                Verdict::Unknown(why) => unknown.push(format!("rule {}: {why}", rule.describe())),
                Verdict::No => {}
            }
        }
        self.say_unknown(unknown);
        acts
    }

    // The rules that are unknown now, said when they change (never every look), and in the
    // status: the mode is kept (D-168).
    fn say_unknown(&mut self, unknown: Vec<String>) {
        if unknown == self.status.unknown {
            return;
        }
        for line in unknown.iter().filter(|u| !self.status.unknown.contains(u)) {
            let text = format!("{line}: unknown, the mode is kept");
            self.voice.say(crom::blackbox::Kind::Mode, crom::Level::Warn, &text);
        }
        if unknown.is_empty() {
            self.voice.say(crom::blackbox::Kind::Mode, crom::Level::Info, "every rule can be read again");
        }
        self.status.unknown = unknown;
        self.write_status();
    }

    // Whether a component this mode has active is lost, and how. One whose restarts are
    // supervised (D-112) is lost once they give up; while they put it back, it is not, but
    // stuck in a step it is at once (no transition gets it out).
    fn lost(&self, board: &crom::manage::Board, component: &str) -> Option<String> {
        let (seen, how) = self.found_lost(board, component)?;
        match (seen, self.supervision.lost(component)) {
            (_, Some(Some(why))) => Some(format!("its restarts gave up: {why}")),
            // Stuck in a step: no transition gets it out, restarts or not.
            (Seen::Stuck(_), _) => Some(how),
            // Put aside (no fall): the restarts leave it as it is, so the modes say it.
            (Seen::Aside, _) => Some(how),
            // A fall or a death: the restarts put it back.
            (_, Some(None)) => None,
            _ => Some(how),
        }
    }

    // Whether a component this mode has active is out of work: how its page reads (the one
    // reading the restarts make too, D-118), and in words.
    fn found_lost(&self, board: &crom::manage::Board, component: &str) -> Option<(Seen, String)> {
        let mode = self.table.mode(self.current.as_deref()?)?;
        if !mode.active.iter().any(|c| c == component) {
            return None;
        }
        let look = match board.look(component) {
            Err(crom::manage::Refused::NotRunning(_)) => return Some((Seen::Down, "its process is gone".into())),
            Err(_) => return None,
            Ok(look) => look,
        };
        let how = match (Seen::of(Some(&look)), look.state) {
            (Seen::Working, _) => return None,
            (Seen::Stuck(why), _) => return Some((Seen::Stuck(why.clone()), why)),
            (seen, Some(state)) if look.cause.is_empty() => (seen, format!("it is {}", state.name())),
            (seen, Some(state)) => (seen, format!("it is {} ({})", state.name(), look.cause)),
            (seen, None) => (seen, look.cause.clone()),
        };
        Some(how)
    }

    // Whether `topic` had nothing new for `after`, and for how long.
    fn stale(&mut self, topic: &str, after: Duration) -> Verdict {
        match self.age(topic) {
            Ok(age) if age >= after => Verdict::Holds(format!("nothing new for {} ms", age.as_millis())),
            Ok(_) => Verdict::No,
            Err(why) => Verdict::Unknown(why),
        }
    }

    // How long `topic` had nothing new: the age of its last value, or since it is watched
    // (nothing came). An age that cannot be measured is an error, never zero (D-168).
    fn age(&mut self, topic: &str) -> Result<Duration, String> {
        if !self.watched.contains_key(topic) {
            // Watched from now, or from when the system is settled.
            let armed = self.settled.max(Instant::now());
            self.watched.insert(topic.to_string(), Watched { reader: None, armed });
        }
        if self.watched[topic].reader.is_none() {
            // Its type, from whoever has it in this domain.
            let endpoints = crom_core::endpoint::scan(&self.domain.endpoints_dir())
                .map_err(|e| format!("the endpoints of the domain cannot be read: {e}"))?;
            let ros_type =
                endpoints.into_iter().filter_map(|(_, r)| r.ok()).find(|r| r.topic == topic).map(|r| r.ros_type);
            if let Some(ros_type) = ros_type {
                let reader = self
                    .component
                    .connect_in_bytes(topic, &ros_type, crom::Options::default())
                    .map_err(|e| format!("{topic} cannot be read: {e}"))?;
                if let Some(w) = self.watched.get_mut(topic) {
                    w.reader = Some(reader);
                }
            }
        }
        let watched = self.watched.get_mut(topic).ok_or("not watched")?;
        // Zero while the system settles (armed in the future).
        let since = Instant::now().saturating_duration_since(watched.armed);
        let Some(reader) = watched.reader.as_mut() else {
            // Nobody has it in the domain: nothing came since it is watched.
            return Ok(since);
        };
        match reader.latest() {
            Ok(Some(_)) => {
                let age = reader.age().ok_or_else(|| format!("the age of the last value of {topic} is not known"))?;
                Ok(age.min(since))
            }
            Ok(None) => Ok(since),
            Err(e) => Err(format!("{topic} cannot be read: {e}")),
        }
    }

    // When the first rule that can change something would turn stale (the eligibility of
    // the rules, D-168); one whose input cannot be read is looked at again a while later.
    fn next_stale(&mut self) -> Option<Duration> {
        let rules: Vec<_> = self.table.rules.iter().filter(|r| self.eligible(r)).cloned().collect();
        let mut next: Option<Duration> = None;
        for rule in &rules {
            if let Condition::Stale(topic, after) = &rule.when {
                let left = match self.age(topic) {
                    Ok(age) => after.saturating_sub(age) + Duration::from_millis(1),
                    Err(_) => UNKNOWN_AGAIN,
                };
                next = Some(next.map_or(left, |n| n.min(left)));
            }
        }
        next
    }

    // Goes to mode `to`; failing, to its fallback (D-121), and so on down to the safe mode
    // (each fallback is a safer mode); failing that, says so loudly.
    fn go(&mut self, to: &str, cause: String) {
        let from = self.current.clone();
        let started = Instant::now();
        let started_ns = crom_shm::monotonic_now_ns();
        self.status = ModeStatus {
            number: self.status.number,
            asked: to.to_string(),
            reached: self.current.clone(),
            phase: Phase::Changing,
            cause: cause.clone(),
            missing: Vec::new(),
            how: self.status.how,
            unknown: std::mem::take(&mut self.status.unknown),
        };
        self.write_status();
        // While it changes, nothing wanted at work, and the restarts wait (one at a time).
        self.supervision.want(Some(Vec::new()));
        let result = {
            let supervision = self.supervision.clone();
            // Bounded by its own deadline: not stuck while it waits for its components.
            let _one_at_a_time = supervision.act(self.table.within, self.pulse.as_deref());
            let changed = self.change(to, started + self.table.within);
            if let Some(pulse) = &self.pulse {
                pulse.done();
            }
            changed
        };
        let took = started.elapsed();
        if let Some(trace) = &self.trace {
            let how = if result.is_ok() { "reached" } else { "failed" };
            trace.record(trace.name_id(&format!("{to} {how}")), started_ns, crom_shm::monotonic_now_ns(), 0);
        }
        match result {
            Ok(()) => {
                self.current = Some(to.to_string());
                self.supervision.want(self.table.mode(to).map(|m| m.active.clone()));
                self.status.reached = Some(to.to_string());
                self.status.phase = Phase::Reached;
                self.ended(from.as_deref(), to, &cause, took, &[]);
                // The cycles see it at their next step: what they computed is of another mode.
                // Never for the same mode again (asked again, or a failure that fell back to it).
                if self.told.as_deref() != Some(to) {
                    if let Some(epoch) = &self.epoch {
                        epoch.bump_mode();
                    }
                    self.told = Some(to.to_string());
                }
                // The rules wait while it settles; a topic watched again is watched from then.
                self.settled = Instant::now() + self.table.settle;
                let settled = self.settled;
                self.watched.values_mut().for_each(|w| w.armed = settled);
            }
            Err((how, why)) => {
                // The first reason down the fallbacks is the one the request is told.
                self.status.how.get_or_insert(how);
                let mut detail = vec![why.clone()];
                detail.extend(self.where_each_is());
                // Whatever it was in, it is not any more.
                self.current = None;
                self.status.reached = None;
                self.status.phase = Phase::Failed;
                self.status.missing.clone_from(&detail);
                self.ended(from.as_deref(), to, &cause, took, &detail);
                if to != self.table.safe {
                    let fallback = self.table.fallback_of(to).to_string();
                    self.go(&fallback, format!("failed going to {to}: {why}"));
                } else {
                    let text = format!("cannot reach the safe mode {to}: {why}");
                    self.voice.say(crom::blackbox::Kind::Mode, crom::Level::Fatal, &text);
                }
            }
        }
    }

    // The steps of the change, each with what is left of `deadline`.
    fn change(&mut self, to: &str, deadline: Instant) -> Result<(), (ModeHow, String)> {
        let failed = |why: String| (ModeHow::Failed, why);
        let plan = self.table.change(self.current.as_deref(), to).ok_or_else(|| failed(format!("no mode '{to}'")))?;
        let within = self.table.within;
        let left = || {
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                Err(failed(format!("it took longer than {} ms (within)", within.as_millis())))
            } else {
                Ok(left)
            }
        };
        for component in &plan.leaving {
            let time = left()?;
            match crom::manage::look(&self.domain, component).map(|l| l.state) {
                Ok(Some(State::Active)) => {
                    crom::manage::transition(&self.domain, component, Transition::Deactivate, time).map_err(refused)?;
                }
                // Not active, or not there: nothing to stop.
                Ok(_) | Err(crom::manage::Refused::NotRunning(_)) => {}
                Err(e) => return Err(refused(e)),
            }
        }
        // The parameters of each component in one request, in the order of the file.
        let mut grouped: Vec<(String, Vec<(String, String)>)> = Vec::new();
        for (component, name, value) in &plan.parameters {
            match grouped.iter_mut().find(|(c, _)| c == component) {
                Some((_, values)) => values.push((name.clone(), value.clone())),
                None => grouped.push((component.clone(), vec![(name.clone(), value.clone())])),
            }
        }
        for (component, values) in &grouped {
            let time = left()?;
            let values: Vec<(&str, crom::ParamValue)> =
                values.iter().map(|(n, v)| (n.as_str(), crom::ParamValue::from_text(v))).collect();
            crom::manage::set_parameters(&mut self.component, component, &values, time).map_err(failed)?;
        }
        let active = self.table.mode(to).map(|m| m.active.clone()).unwrap_or_default();
        for component in &active {
            left()?;
            crom::manage::bring_up(&self.domain, component, deadline, crom::manage::Unmanaged::IsError)
                .map_err(refused)?;
        }
        Ok(())
    }

    // Where each component the modes name stayed.
    fn where_each_is(&self) -> Vec<String> {
        self.table
            .components()
            .iter()
            .map(|c| match crom::manage::look(&self.domain, c) {
                Ok(look) => format!("{c}: {}", look.state.map_or("unknown", State::name)),
                Err(crom::manage::Refused::NotRunning(_)) => format!("{c}: not running"),
                Err(e) => format!("{c}: {e}"),
            })
            .collect()
    }

    // A change that ended, as `self.status` says: into the history first, then the status, so
    // that whoever sees the status finds its entry in the history.
    fn ended(&mut self, from: Option<&str>, to: &str, cause: &str, took: Duration, detail: &[String]) {
        self.say(from, to, cause, self.status.phase, took, detail);
        self.write_status();
    }

    fn write_status(&self) {
        let path = self.domain.daemon_mode();
        if let Err(e) =
            crom_shm::files::write_atomic(&path, self.status.encode().as_bytes(), crom_shm::files::Durable::No)
        {
            self.voice.say(crom::blackbox::Kind::Mode, crom::Level::Error, &format!("cannot say the mode: {e}"));
        }
    }

    // Into the history, the log of the daemon, and the topic.
    fn say(&mut self, from: Option<&str>, to: &str, cause: &str, phase: Phase, took: Duration, detail: &[String]) {
        let wall_ns = crom_shm::system_now_ns();
        let domain_ns = crom_shm::ClockReader::open(self.domain.shm_dir()).map_or(wall_ns, |c| c.now_ns());
        let event = ModeEvent {
            wall_ns,
            domain_ns,
            from: from.map(str::to_string),
            to: to.to_string(),
            cause: cause.to_string(),
            phase,
            took,
            detail: detail.to_vec(),
        };
        if let Err(e) = crom::modes::log(&self.domain, &event) {
            self.voice.say(crom::blackbox::Kind::Mode, crom::Level::Error, &format!("cannot keep the history: {e}"));
        }
        let mut line =
            format!("{} -> {to} ({cause}): {} in {} ms", from.unwrap_or("(none)"), phase.word(), took.as_millis());
        for d in detail {
            line.push_str(&format!("; {d}"));
        }
        // Failing, or going to the safe mode once started, is grave: an incident.
        let grave = phase == Phase::Failed || (to == self.table.safe && from.is_some());
        let level = if grave { crom::Level::Error } else { crom::Level::Info };
        self.voice.say(crom::blackbox::Kind::Mode, level, &line);
        if let Some(mode) = &self.current {
            if let Err(e) = self.said.set(&ModeText::new(mode.clone())) {
                let text = format!("cannot say the mode on {TOPIC}: {e}");
                self.voice.say(crom::blackbox::Kind::Mode, crom::Level::Error, &text);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crom::modes::{Mode, OnUnknown, Rule};
    use crom::testing::TestDomain;
    use std::os::unix::fs::PermissionsExt;

    fn table(rules: Vec<Rule>, on_unknown: OnUnknown) -> Table {
        let mode = |name: &str| Mode { name: name.into(), ..Mode::default() };
        Table {
            modes: vec![mode("nominal"), mode("safe")],
            initial: "nominal".into(),
            safe: "safe".into(),
            within: Duration::from_millis(500),
            settle: Duration::ZERO,
            rules,
            on_unknown,
        }
    }

    fn lost() -> Rule {
        Rule { when: Condition::Lost("/camera".into()), go: "safe".into() }
    }

    fn stale(ms: u64) -> Rule {
        Rule { when: Condition::Stale("/scan".into(), Duration::from_millis(ms)), go: "safe".into() }
    }

    // A keeper of `table` already in `mode`, its rules acting from now.
    fn keeper(t: &TestDomain, table: Table, mode: &str) -> Keeper {
        let (voice, shared) = (crate::blackbox::Voice::default(), Arc::default());
        let mut k = Keeper::new(t.domain(), table, "_crom_test", Arc::default(), voice, shared).unwrap();
        k.current = Some(mode.into());
        k.settled = Instant::now();
        k
    }

    // The board cannot be read (D-168, I05): the lost rule is unknown, for itself only; the
    // stale rule is still looked at, whichever comes first, and the status says the unknown.
    #[test]
    fn an_unreadable_board_leaves_the_other_rules_looked_at_in_both_orders() {
        for rules in [vec![lost(), stale(10)], vec![stale(10), lost()]] {
            let t = TestDomain::new();
            let mut k = keeper(&t, table(rules, OnUnknown::Keep), "nominal");
            let status = t.domain().status_dir();
            std::fs::create_dir_all(&status).unwrap();
            std::fs::set_permissions(&status, std::fs::Permissions::from_mode(0o000)).unwrap();
            if std::fs::read_dir(&status).is_ok() {
                // Root reads it anyway: nothing to prove here.
                return;
            }
            // Not stale yet: nothing acts, the lost rule is unknown and the mode kept.
            assert_eq!(k.rule(), None);
            assert_eq!(k.status.unknown.len(), 1);
            assert!(k.status.unknown[0].starts_with("rule lost /camera: the board"), "{:?}", k.status.unknown);
            // Stale now: it acts, the unknown rule before it or not.
            std::thread::sleep(Duration::from_millis(30));
            let (go, why) = k.rule().expect("the stale rule acts");
            assert_eq!(go, "safe");
            assert!(why.starts_with("rule stale /scan 10ms: nothing new"), "{why}");
            std::fs::set_permissions(&status, std::fs::Permissions::from_mode(0o700)).unwrap();
            // Readable again: the unknown is cleared from the status.
            let _ = k.rule();
            assert!(k.status.unknown.is_empty());
        }
    }

    // Where the table says so, an unknown input acts as if its condition held.
    #[test]
    fn an_unknown_input_acts_where_the_table_says_so() {
        let t = TestDomain::new();
        let mut k = keeper(&t, table(vec![lost()], OnUnknown::Act), "nominal");
        let status = t.domain().status_dir();
        std::fs::create_dir_all(&status).unwrap();
        std::fs::set_permissions(&status, std::fs::Permissions::from_mode(0o000)).unwrap();
        if std::fs::read_dir(&status).is_err() {
            let (go, why) = k.rule().expect("it acts");
            assert_eq!(go, "safe");
            assert!(why.contains("unknown"), "{why}");
        }
        std::fs::set_permissions(&status, std::fs::Permissions::from_mode(0o700)).unwrap();
    }

    // Already in the mode a stale rule goes to, with its topic unplugged (D-168, I39): the rule
    // cannot change anything, so it never wakes the thread; in a mode it can leave, it does,
    // when the topic turns stale.
    #[test]
    fn a_rule_that_cannot_change_anything_never_wakes_the_modes() {
        let t = TestDomain::new();
        let mut k = keeper(&t, table(vec![stale(10)], OnUnknown::Keep), "safe");
        std::thread::sleep(Duration::from_millis(30));
        assert_eq!(k.next_stale(), None, "in safe: no wake for a stale topic");
        assert_eq!(k.rule(), None);
        k.current = Some("nominal".into());
        // Watched from when it can act: due after its time, then at once.
        let first = k.next_stale().expect("in nominal it wakes");
        assert!(first <= Duration::from_millis(11), "{first:?}");
        std::thread::sleep(Duration::from_millis(15));
        assert_eq!(k.next_stale(), Some(Duration::from_millis(1)), "stale: due now");
        // While the system settles, no rule wakes it either.
        k.settled = Instant::now() + Duration::from_secs(60);
        assert_eq!(k.next_stale(), None);
        // No mode reached (a change that failed): nothing to leave.
        k.settled = Instant::now();
        k.current = None;
        assert_eq!(k.next_stale(), None);
    }

    // A keeper that cannot be made fails the start of the modes, with why, and the next start
    // works once the cause is gone (D-168, I04: the daemon tries again).
    #[test]
    fn a_keeper_that_cannot_be_made_fails_the_start_and_is_tried_again() {
        let t = TestDomain::new();
        let domain = t.domain();
        let dir = domain.shm_dir().to_path_buf();
        std::fs::remove_dir_all(&dir).unwrap();
        std::fs::write(&dir, b"not a directory").unwrap();
        let start = || {
            let (voice, shared) = (crate::blackbox::Voice::default(), Arc::default());
            Manager::start(domain.clone(), table(vec![], OnUnknown::Keep), "test-host", voice, shared)
        };
        let failed = start().err().expect("a domain that is a file cannot keep modes");
        assert!(failed.starts_with("cannot start the thread of the modes"), "{failed}");
        std::fs::remove_file(&dir).unwrap();
        let manager = start().expect("started once the cause is gone");
        assert_eq!(manager.died(), None);
    }
}
