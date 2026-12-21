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
        let worker = crom_shm::Worker::spawn("cromd-modes", move |_| {
            // An essential thread: it answers the watchdog in its loop (Aud-9).
            let poked = woken.clone();
            let pulse = crate::health::register("modes", move || poked.poke());
            match Keeper::new(domain, kept, &name, woken, voice.clone(), shared) {
                Ok(mut keeper) => keeper.run(&pulse),
                Err(e) => voice.say(crom::blackbox::Kind::Mode, crom::Level::Error, &format!("cannot keep them: {e}")),
            }
        })
        .map_err(|e| format!("cannot start the thread of the modes: {e}"))?;
        Ok(Manager { table, wake, worker: Some(worker), supervision })
    }

    /// There is news (a request, a process gone, a page changed): it looks.
    pub(crate) fn poke(&self) {
        self.wake.poke();
    }

    /// Why its thread ended, if a panic ended it: the modes are kept no more.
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

    // The first rule whose condition holds and that goes to a safer mode than this one.
    fn rule(&mut self) -> Option<(String, String)> {
        // Right after a change the system settles: its rules wait (`settle`, D-121).
        if Instant::now() < self.settled {
            return None;
        }
        let rank = self.current.as_deref().and_then(|c| self.table.rank(c))?;
        let rules = self.table.rules.clone();
        // Every component as it is at one moment, read once for every rule (D-118).
        let board = crom::manage::Board::take(&self.domain).ok();
        for rule in rules {
            if self.table.rank(&rule.go).map_or(true, |go| go <= rank) {
                continue;
            }
            let holds = match &rule.when {
                Condition::Lost(component) => self.lost(board.as_ref()?, component),
                Condition::Stale(topic, after) => self.stale(topic, *after),
            };
            if let Some(how) = holds {
                return Some((rule.go.clone(), format!("rule {}: {how}", rule.describe())));
            }
        }
        None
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
    fn stale(&mut self, topic: &str, after: Duration) -> Option<String> {
        let age = self.age(topic)?;
        (age >= after).then(|| format!("nothing new for {} ms", age.as_millis()))
    }

    // How long `topic` had nothing new: the age of its last value, or since it is watched.
    fn age(&mut self, topic: &str) -> Option<Duration> {
        if !self.watched.contains_key(topic) {
            // Watched from now, or from when the system is settled.
            let armed = self.settled.max(Instant::now());
            self.watched.insert(topic.to_string(), Watched { reader: None, armed });
        }
        if self.watched[topic].reader.is_none() {
            // Its type, from whoever has it in this domain.
            let ros_type = crom_core::endpoint::scan(&self.domain.endpoints_dir())
                .ok()?
                .into_iter()
                .filter_map(|(_, r)| r.ok())
                .find(|r| r.topic == topic)
                .map(|r| r.ros_type);
            if let Some(ros_type) = ros_type {
                let reader = self.component.connect_in_bytes(topic, &ros_type, crom::Options::default()).ok();
                if let Some(w) = self.watched.get_mut(topic) {
                    w.reader = reader;
                }
            }
        }
        let watched = self.watched.get_mut(topic)?;
        // Zero while the system settles (armed in the future).
        let since = Instant::now().saturating_duration_since(watched.armed);
        match watched.reader.as_mut() {
            Some(reader) => match reader.latest() {
                Ok(Some(_)) => Some(reader.age().unwrap_or(since).min(since)),
                _ => Some(since),
            },
            None => Some(since),
        }
    }

    // When the first watched topic would turn stale, if any is watched.
    fn next_stale(&mut self) -> Option<Duration> {
        let rules = self.table.rules.clone();
        let mut next: Option<Duration> = None;
        for rule in &rules {
            if let Condition::Stale(topic, after) = &rule.when {
                let left = after.saturating_sub(self.age(topic).unwrap_or_default()) + Duration::from_millis(1);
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
