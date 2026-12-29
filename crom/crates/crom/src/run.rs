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

//! The cycle of a component: a step that runs at a fixed rate on a picture of its inputs.

use crate::blackbox::Kind;
use crate::clock::{Clock, ClockSource};
use crate::component::Component;
use crate::describe::DurationText;
use crate::error::Error;
use crate::group::Entry;
use crate::guarded::WaitText;
use crate::io::now_ns;
use crate::lifecycle::LifecycleServices;
use crate::param::ParamShared;
use crate::report::{line, Line, Teller};
use crate::service::Ticket;
use crate::time::Time;
use crom_idl::Source;
use crom_shm::rt::{self, RealTime};
use crom_shm::{
    shutdown, CycleStatus, StatusWriter, TraceWriter, CYCLE_HELD, CYCLE_RUNNING, CYCLE_STOPPED, CYCLE_WITHHELD,
};
use std::cell::Cell;
use std::collections::BTreeSet;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

thread_local! {
    // How many steps this thread is inside of (a stage of a sequence is inside two).
    static STEPS: Cell<u32> = const { Cell::new(0) };
    // How many of them are real-time ones.
    static REALTIME_STEPS: Cell<u32> = const { Cell::new(0) };
}

/// Whether this thread is in the step of a real-time cycle, or of a stage of one.
pub(crate) fn in_realtime_step() -> bool {
    REALTIME_STEPS.with(|steps| steps.get() > 0)
}

/// Whether this thread is running the step of a component right now.
///
/// A step has a pace to keep: the calls that wait for somebody else (asking a service
/// and waiting for its answer, waiting for a goal to end) are refused inside one, with
/// [`Error::WouldBlock`]. A step asks in one cycle and looks at the answer in a later one.
pub fn in_step() -> bool {
    STEPS.with(|steps| steps.get() > 0)
}

thread_local! {
    // Cycles this thread runs now (it began them and they are not gone): between their steps
    // it is as much theirs as in them.
    static CYCLES: Cell<u32> = const { Cell::new(0) };
}

/// Whether the calling thread runs cycles now.
pub(crate) fn runs_cycles() -> bool {
    CYCLES.with(Cell::get) > 0
}

// Refuses a call that waits when it is made inside a step. `instead` is what to use there.
pub(crate) fn may_wait(name: &str, call: &str, instead: &str) -> Result<(), Error> {
    if in_step() {
        return Err(Error::WouldBlock {
            name: name.to_string(),
            what: format!("{call} waits; in a step use {instead}"),
        });
    }
    Ok(())
}

/// How often what is asked from outside is looked at while cycles run: a fast cycle does
/// not pay for it every time.
const SERVE_PERIOD: Duration = Duration::from_millis(10);
/// Longest uninterrupted sleep between cycles, so that a request to stop is seen soon.
const SLEEP_SLICE: Duration = Duration::from_millis(50);

/// Whether a port lets the cycle run.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum PortState {
    /// Nothing is asked of it, or what is asked holds.
    Ready,
    /// Its freshness contract asks for a value and the topic never had one.
    Missing,
    /// Its value is older than its freshness contract allows.
    Stale,
    /// Its value is stamped ahead of the clock by more than its uncertainty (D-166): its age
    /// cannot be told, so it is not fresh.
    InvalidTime,
}

/// An input or an output, as the cycle of a component sees it. Implemented by the
/// inputs and outputs of this crate.
pub trait Port {
    /// Fixes what the port shows until [`Port::end_cycle`], and tells whether its
    /// freshness contract holds at `now`.
    fn begin_cycle(&mut self, now: Time) -> Result<PortState, Error>;

    /// Lets the port follow its topic again.
    fn end_cycle(&mut self);

    /// Fully qualified topic name.
    fn port_topic(&self) -> &str;

    /// What it is, for the description of the program (`--crom-describe`): `input`,
    /// `output`, `shared writer`... Empty for what is not told (a buffer of transforms).
    fn port_kind(&self) -> &'static str {
        ""
    }

    /// The freshness contract of an input (D-167: the seal covers it).
    fn port_max_age(&self) -> Option<Duration> {
        None
    }

    /// How many messages of what the port reads were lost: overwritten in their writer's
    /// history before it read them (D-171, rule 2). The status page sums them. 0 by default.
    fn port_lost(&self) -> u64 {
        0
    }

    /// How many of its real-time reads found nothing because a writer without help overtook
    /// every try (D-177). The status page sums them. 0 by default.
    fn port_busy(&self) -> u64 {
        0
    }

    /// What wakes a step on the data of this port when it is not a topic: the bell of a
    /// mailbox its receiver reads (D-179). `None` by default.
    fn wakes_by(&self) -> Option<crate::Trigger> {
        None
    }

    /// Bookkeeping done while the cycle waits for the next one, once per wait, never inside a
    /// step (D-47): taking what the discoverer prepared (D-170); without the daemon, a look at
    /// `/proc` for whether writers live. Nothing by default.
    fn between_cycles(&mut self) {}

    /// Waits, at most `timeout`, until the port has new data, without taking it: what a
    /// cycle run on the data of an input waits on (D-49 (2)). `None` for a port that has
    /// no data to wait for (the default); `Some(true)` when there is new data.
    fn wait_data(&mut self, _timeout: Duration) -> Option<bool> {
        None
    }

    /// Readies the port for cycles that run in real time, before the first one (D-85):
    /// what it writes gets all its memory now and never grows again, and what it reads
    /// looks for new writers only between cycles. Fails, saying what to declare, when
    /// what it writes has no known largest size. Nothing by default.
    fn prepare_realtime(&mut self) -> Result<(), Error> {
        Ok(())
    }

    /// The topics on which what this port is asked arrives: the requests of a server (of a
    /// service, its request topic; of an action, its goals, cancels and requests of a
    /// result). What a run on requests watches (D-161). None by default.
    fn request_topics(&self, _topics: &mut Vec<String>) {}

    /// Makes the port belong to an activity (D-87): an output is then written only by the
    /// thread of that activity while it runs, or it is [`Error::Activity`]. Nothing by
    /// default: inputs are read by whoever holds them.
    fn adopt(&mut self, _owner: &Arc<crate::Owner>) -> Result<(), Error> {
        Ok(())
    }
}

/// The inputs and outputs handed to [`Component::run`]: one, a tuple of up to twelve,
/// or a slice, of `&mut` ports.
pub trait Ports {
    /// Calls `f` with every port.
    fn each(&mut self, f: &mut dyn FnMut(&mut dyn Port));
}

impl Ports for () {
    fn each(&mut self, _f: &mut dyn FnMut(&mut dyn Port)) {}
}

// A port lent is a port: ports go to a cycle by value (an activity keeps them) or lent.
impl<P: Port + ?Sized> Port for &mut P {
    fn begin_cycle(&mut self, now: Time) -> Result<PortState, Error> {
        (**self).begin_cycle(now)
    }

    fn end_cycle(&mut self) {
        (**self).end_cycle();
    }

    fn port_topic(&self) -> &str {
        (**self).port_topic()
    }

    fn port_kind(&self) -> &'static str {
        (**self).port_kind()
    }

    fn port_max_age(&self) -> Option<Duration> {
        (**self).port_max_age()
    }

    fn port_lost(&self) -> u64 {
        (**self).port_lost()
    }

    fn port_busy(&self) -> u64 {
        (**self).port_busy()
    }

    fn request_topics(&self, topics: &mut Vec<String>) {
        (**self).request_topics(topics);
    }

    fn between_cycles(&mut self) {
        (**self).between_cycles();
    }

    fn wait_data(&mut self, timeout: Duration) -> Option<bool> {
        (**self).wait_data(timeout)
    }

    fn prepare_realtime(&mut self) -> Result<(), Error> {
        (**self).prepare_realtime()
    }

    fn adopt(&mut self, owner: &Arc<crate::Owner>) -> Result<(), Error> {
        (**self).adopt(owner)
    }

    fn wakes_by(&self) -> Option<crate::Trigger> {
        (**self).wakes_by()
    }
}

impl<P: Port> Ports for P {
    fn each(&mut self, f: &mut dyn FnMut(&mut dyn Port)) {
        f(self);
    }
}

impl Ports for &mut [&mut dyn Port] {
    fn each(&mut self, f: &mut dyn FnMut(&mut dyn Port)) {
        for port in self.iter_mut() {
            f(&mut **port);
        }
    }
}

impl Ports for Vec<&mut dyn Port> {
    fn each(&mut self, f: &mut dyn FnMut(&mut dyn Port)) {
        for port in self.iter_mut() {
            f(&mut **port);
        }
    }
}

macro_rules! ports_for_tuple {
    ($($name:ident $index:tt),+) => {
        impl<$($name: Port),+> Ports for ($($name,)+) {
            fn each(&mut self, f: &mut dyn FnMut(&mut dyn Port)) {
                $(f(&mut self.$index);)+
            }
        }
    };
}

ports_for_tuple!(A 0);
ports_for_tuple!(A 0, B 1);
ports_for_tuple!(A 0, B 1, C 2);
ports_for_tuple!(A 0, B 1, C 2, D 3);
ports_for_tuple!(A 0, B 1, C 2, D 3, E 4);
ports_for_tuple!(A 0, B 1, C 2, D 3, E 4, F 5);
ports_for_tuple!(A 0, B 1, C 2, D 3, E 4, F 5, G 6);
ports_for_tuple!(A 0, B 1, C 2, D 3, E 4, F 5, G 6, H 7);
ports_for_tuple!(A 0, B 1, C 2, D 3, E 4, F 5, G 6, H 7, I 8);
ports_for_tuple!(A 0, B 1, C 2, D 3, E 4, F 5, G 6, H 7, I 8, J 9);
ports_for_tuple!(A 0, B 1, C 2, D 3, E 4, F 5, G 6, H 7, I 8, J 9, K 10);
ports_for_tuple!(A 0, B 1, C 2, D 3, E 4, F 5, G 6, H 7, I 8, J 9, K 10, L 11);

/// Where a component is in its life: the states of a ROS 2 managed node, with the
/// numbers `lifecycle_msgs` gives them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Just created: nothing set up yet.
    Unconfigured = 1,
    /// Set up, and not working: its step does not run.
    Inactive = 2,
    /// Working: its step runs every cycle.
    Active = 3,
    /// Over: its cycles end.
    Finalized = 4,
}

impl State {
    /// The state a number stands for, as the monitoring tools get it.
    pub fn from_code(code: u64) -> Option<Self> {
        [State::Unconfigured, State::Inactive, State::Active, State::Finalized].into_iter().find(|s| *s as u64 == code)
    }

    /// `unconfigured`, `inactive`, `active` or `finalized`.
    pub fn name(self) -> &'static str {
        match self {
            State::Unconfigured => "unconfigured",
            State::Inactive => "inactive",
            State::Active => "active",
            State::Finalized => "finalized",
        }
    }
}

/// A change of state of a component, with the numbers `lifecycle_msgs` gives them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Transition {
    /// From unconfigured to inactive.
    Configure = 1,
    /// From inactive to active.
    Activate = 3,
    /// From active to inactive.
    Deactivate = 4,
    /// From inactive to unconfigured.
    Cleanup = 2,
    /// From any state to finalized.
    Shutdown = 5,
    /// Only made by the cycles, when a reaction asks for it ([`Miss::Fault`]): the error
    /// processing of ROS 2. Its code accepts it (the component recovered: unconfigured) or
    /// refuses it (finalized). Never asked from outside.
    Error = 60,
}

/// A request for a transition was done.
pub const TRANSITION_OK: u64 = 0;
/// The transition does not start from the state the component is in.
pub const TRANSITION_INVALID: u64 = 1;
/// The component refused it: its code for the transition failed.
pub const TRANSITION_FAILED: u64 = 2;
/// The request is not a transition.
pub const TRANSITION_UNKNOWN: u64 = 3;
/// Its code for the transition failed (not refused): it stays where it was and its run
/// ends with the error (D-136, B-6).
pub const TRANSITION_ERROR: u64 = 4;

impl Transition {
    /// Every transition.
    pub const ALL: [Transition; 5] = [
        Transition::Configure,
        Transition::Activate,
        Transition::Deactivate,
        Transition::Cleanup,
        Transition::Shutdown,
    ];

    /// The transition a request code stands for.
    pub fn from_code(code: u64) -> Option<Self> {
        Self::ALL.into_iter().find(|t| *t as u64 == code)
    }

    /// The transition a number stands for, the error processing included (`from_code` takes
    /// only those that can be asked).
    pub fn of_number(code: u64) -> Option<Self> {
        if code == Transition::Error as u64 {
            Some(Transition::Error)
        } else {
            Self::from_code(code)
        }
    }

    /// `configure`, `activate`, `deactivate`, `cleanup`, `shutdown` or `error`.
    pub fn name(self) -> &'static str {
        match self {
            Transition::Configure => "configure",
            Transition::Activate => "activate",
            Transition::Deactivate => "deactivate",
            Transition::Cleanup => "cleanup",
            Transition::Shutdown => "shutdown",
            Transition::Error => "error",
        }
    }

    /// The transition with that name.
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|t| t.name() == name)
    }

    /// Where it leads from `state`; `None` if it does not start there.
    pub fn from(self, state: State) -> Option<State> {
        match (self, state) {
            (Transition::Configure, State::Unconfigured) => Some(State::Inactive),
            (Transition::Activate, State::Inactive) => Some(State::Active),
            (Transition::Deactivate, State::Active) => Some(State::Inactive),
            (Transition::Cleanup, State::Inactive) => Some(State::Unconfigured),
            (Transition::Shutdown, s) if s != State::Finalized => Some(State::Finalized),
            // Where it goes if its code recovers; refused, it is finalized.
            (Transition::Error, s) if s != State::Finalized => Some(State::Unconfigured),
            _ => None,
        }
    }
}

/// Whether the cycles of a component run under real-time scheduling.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Realtime {
    /// Ordinary scheduling: the step shares the processor with everything else.
    #[default]
    Off,
    /// Real time if the system allows it, ordinary scheduling otherwise;
    /// [`RunReport::realtime`] tells which.
    IfPermitted,
    /// Real time, or the run does not start.
    Required,
}

/// When the step of a component runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Schedule {
    period: Duration,
    deadline: Option<Duration>,
    max_cycles: Option<u64>,
    signals: bool,
    realtime: Realtime,
    cpu: Option<usize>,
    // How long the step takes at most, as its programmer says (D-99).
    budget: Option<Duration>,
    // How long a step may go on before it is said stuck, and what then (D-104).
    stuck_after: Option<Duration>,
    stuck: crate::Stuck,
    start: State,
    managed: bool,
    lifecycle_services: Option<bool>,
    // Offered by its start state alone, whatever `managed` says (D-163: a component written
    // as a class, managed because it may have code for its transitions).
    services_by_start: bool,
    // What to do when the deadline is missed `after` times in the last `within` cycles,
    // and when inputs are stale `after` cycles in a row.
    miss: (Miss, u32, u32),
    stale: Option<(Miss, u32)>,
    // What to do when the daemon of the domain is gone for this long (Aud-9).
    daemon_lost: (Miss, Duration),
    // What to do when a real-time step allocates (Aud-4, D-139).
    alloc: Miss,
    // A rate that cannot be: said when the cycles are made (D-136).
    wrong_rate: Option<WrongRate>,
    // The step also runs as soon as one of its own inputs has new data, at most this often
    // for data (D-156, D-161): an activity, or a run of a component.
    on_new_data: bool,
    at_most: Option<Duration>,
    // Whether it also runs by its clock: not when it runs only on data (Schedule::on_data).
    clock: bool,
    // The step also runs as soon as a server among its ports is asked (D-161).
    on_request: bool,
    // It runs in the thread that calls the run, which makes the transitions between its
    // steps (D-161).
    in_calling_thread: bool,
    // The real-time priority given; none: the one its deadline gives (D-179).
    priority: Option<i32>,
    // How far after the origin of the run its cycles fall in their period (D-179).
    offset: Duration,
}

/// What wakes a step besides its clock (D-161): data on its inputs, requests to its servers,
/// and at most how often for them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Wake {
    pub(crate) inputs: bool,
    pub(crate) requests: bool,
    pub(crate) at_most: Option<Duration>,
}

/// How often a run that has no clock looks at what is asked of it (its life cycle, its
/// parameters, the end of the run) while no data comes: nothing of it reaches the step.
const DATA_ONLY_LOOK: Duration = Duration::from_millis(100);

// A rate given that cannot be, kept to be said by [`Schedule::validate`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum WrongRate {
    // The bits of the hertz given (an `f64` is not `Eq`).
    Hz(u64),
    Every(Duration),
}

impl WrongRate {
    fn text(self) -> String {
        match self {
            WrongRate::Hz(bits) => format!(
                "hz: {} makes no sense: a positive number of cycles per second, from one a day to 1e9",
                f64::from_bits(bits)
            ),
            WrongRate::Every(period) => {
                format!("every: {} makes no sense: more than zero and at most a day", DurationText(period))
            }
        }
    }
}

/// The period of `hz` cycles per second, or why there is none (at least a nanosecond, at
/// most a day).
pub(crate) fn period_of_hz(hz: f64) -> Result<Duration, String> {
    let period = 1.0 / hz;
    if hz.is_finite() && hz > 0.0 && (1e-9..=86_400.0).contains(&period) {
        Ok(Duration::from_secs_f64(period))
    } else {
        Err(WrongRate::Hz(hz.to_bits()).text())
    }
}

/// `period` if cycles can run every `period`, or why not.
pub(crate) fn period_of(period: Duration) -> Result<Duration, String> {
    if period.is_zero() || period > Duration::from_secs(86_400) {
        Err(WrongRate::Every(period).text())
    } else {
        Ok(period)
    }
}

/// How long the daemon may be silent before the cycles say it is gone, unless the schedule
/// says otherwise ([`Schedule::on_daemon_lost`]).
pub const DAEMON_LOST_AFTER: Duration = Duration::from_secs(3);

/// The shortest time [`Schedule::on_daemon_lost`] accepts. The daemon beats every 400 ms and a
/// beat is believed for a second: it is said gone that second after its last beat, and
/// this long after that.
pub const DAEMON_LOST_AT_LEAST: Duration = Duration::from_millis(500);

// How often a cycle tries to find the page of a daemon that was not there yet.
const DAEMON_LOOK_EVERY: Duration = Duration::from_secs(2);

// What a cycle knows of the daemon of its domain (Aud-9).
#[derive(Debug, Default)]
struct DaemonWatch {
    // The directory of the domain and where its beat is (computed once: looking again
    // reserves nothing).
    beat: Option<(std::path::PathBuf, std::path::PathBuf)>,
    view: Option<Arc<crom_shm::lifeline::WatchView>>,
    // Of a real-time cycle: the discoverer looks for the beat for it (D-187), and the domain
    // it joined to do so.
    looker: Option<(Arc<BeatLooker>, Arc<crom_shm::discoverer::Domain>)>,
    tried: Option<Instant>,
    seen: bool,
    silent_since: Option<Instant>,
    said_lost: bool,
}

// Looks for the beat of the daemon for a real-time cycle, in the discoverer of its process
// (D-187): a real-time thread opens no file, since an open waits for the directory of the
// domain, which any process that makes or removes a file there holds (a cycle was 18 ms late
// so, in `open`, while a crowd of writers came and went). Found, it is handed over: reading it
// is a load, never a call.
struct BeatLooker {
    path: std::path::PathBuf,
    view: crom_shm::exchange::Published<Option<Arc<crom_shm::lifeline::WatchView>>>,
    // When it last tried: at most every `DAEMON_LOOK_EVERY`, however many rounds the
    // discoverer makes for other reasons (only the discoverer touches it).
    tried: std::sync::Mutex<Option<Instant>>,
}

impl std::fmt::Debug for BeatLooker {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("BeatLooker").field("path", &self.path).finish()
    }
}

impl crom_shm::discoverer::Job for BeatLooker {
    fn run(&self, _: &crom_shm::discoverer::Change<'_>) -> Option<Duration> {
        if self.view.read(Option::is_some) {
            return None;
        }
        {
            let mut tried = self.tried.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            if let Some(left) = tried.map(|at| DAEMON_LOOK_EVERY.saturating_sub(at.elapsed())).filter(|l| !l.is_zero())
            {
                return Some(left);
            }
            *tried = Some(Instant::now());
        }
        match crom_shm::lifeline::WatchView::open_at(&self.path) {
            Some(view) => {
                let view = Arc::new(view);
                self.view.replace(|slot| *slot = Some(view));
                None
            }
            // Looked for again a while later, as a cycle that opens it itself does.
            None => Some(DAEMON_LOOK_EVERY),
        }
    }
}

/// How often, at most, the cycles say they missed their deadline.
const WARN_EVERY: Duration = Duration::from_secs(10);

/// Longest window of cycles [`Schedule::on_miss`] counts in.
pub const MAX_MISS_WINDOW: u32 = 64;

impl Schedule {
    /// `hz` cycles per second. A number that cannot be (not positive, or a period shorter
    /// than a nanosecond or longer than a day) is said when the cycles are made.
    pub fn hz(hz: f64) -> Self {
        match period_of_hz(hz) {
            Ok(period) => Self::every(period),
            Err(_) => Schedule { wrong_rate: Some(WrongRate::Hz(hz.to_bits())), ..Self::every(Duration::from_secs(1)) },
        }
    }

    /// Whether the cycles can run like this: the checks of [`Cycle::new`], for whoever
    /// builds a schedule and wants to know before (the bindings of other languages).
    pub fn validate(&self) -> Result<(), Error> {
        self.validate_own()?;
        // What its contract says of it (D-167): the budget within the deadline, D <= T for a
        // periodic real-time cycle, every duration in range.
        crate::contract::ExecutionContract::unchecked(self)
            .validate()
            .map_err(|reason| Error::Cycle { name: "the cycles".into(), reason })
    }

    // The checks of the schedule itself, without those of its contract: for the cycle that
    // keeps time for a chain, which runs by the contract of its steps.
    fn validate_own(&self) -> Result<(), Error> {
        let (_, after, within) = self.miss;
        let wrong = |reason: String| Error::Cycle { name: "the cycles".into(), reason };
        if let Some(rate) = self.wrong_rate {
            return Err(wrong(rate.text()));
        }
        if !(1..=MAX_MISS_WINDOW).contains(&within) || !(1..=within).contains(&after) {
            return Err(wrong(format!(
                "on_miss: {after} misses in {within} cycles makes no sense: from 1 to {MAX_MISS_WINDOW} cycles, and at \
                 most as many misses"
            )));
        }
        if let Some((_, 0)) = self.stale {
            return Err(wrong("on_stale: after 0 cycles makes no sense: at least 1".into()));
        }
        if self.daemon_lost.1 < DAEMON_LOST_AT_LEAST {
            return Err(wrong(format!(
                "on_daemon_lost: after {:?} is shorter than the daemon beats: at least {:?}",
                self.daemon_lost.1, DAEMON_LOST_AT_LEAST
            )));
        }
        if self.max_cycles == Some(0) {
            return Err(wrong("max_cycles: zero cycles makes no sense: at least 1".into()));
        }
        if self.stuck_after.is_some_and(|after| after.is_zero()) {
            return Err(wrong("on_stuck: after zero makes no sense: more than zero".into()));
        }
        if let Some(gap) = self.at_most {
            period_of(gap).map_err(|_| wrong(format!("at_most: every {} makes no sense", DurationText(gap))))?;
        }
        if self.deadline.is_some_and(|d| d.is_zero()) {
            return Err(wrong("deadline: zero makes no sense: more than zero".into()));
        }
        if !self.offset.is_zero() && !self.clock {
            return Err(wrong("offset: it places the cycles of a clock, and it has none".into()));
        }
        // A wrong rate was refused above: the period is the one asked for.
        if self.clock && self.offset >= self.period {
            return Err(wrong(format!(
                "offset: {} is not within its period ({}): from zero to less than the period",
                DurationText(self.offset),
                DurationText(self.period)
            )));
        }
        Ok(())
    }

    /// One cycle every `period`. A period of zero or longer than a day is said when the
    /// cycles are made.
    pub fn every(period: Duration) -> Self {
        let wrong_rate = period_of(period).err().map(|_| WrongRate::Every(period));
        Schedule {
            period,
            deadline: None,
            max_cycles: None,
            signals: true,
            realtime: Realtime::Off,
            cpu: None,
            budget: None,
            stuck_after: None,
            stuck: crate::Stuck::Warn,
            start: State::Active,
            managed: false,
            lifecycle_services: None,
            services_by_start: false,
            miss: (Miss::Warn, 1, 1),
            stale: None,
            daemon_lost: (Miss::Warn, DAEMON_LOST_AFTER),
            alloc: Miss::Warn,
            wrong_rate,
            on_new_data: false,
            at_most: None,
            clock: true,
            on_request: false,
            in_calling_thread: false,
            priority: None,
            offset: Duration::ZERO,
        }
    }

    /// Runs only when new data comes on its own inputs, with no clock (D-161): each time
    /// it comes, or at most [`Schedule::at_most`] times per second. For an activity and for
    /// a run of a component. The thread sleeps until data comes: no CPU while waiting.
    pub fn on_data() -> Self {
        Schedule { on_new_data: true, clock: false, ..Self::every(DATA_ONLY_LOOK) }
    }

    /// Runs only when a trigger it runs on is raised, with no clock (D-161): each time, or
    /// at most [`Schedule::at_most`] times per second. For an activity that runs on triggers
    /// of its component ([`crate::Activity::on`]).
    pub fn on_triggers() -> Self {
        Schedule { clock: false, ..Self::every(DATA_ONLY_LOOK) }
    }

    /// Runs only when a server among its own ports is asked, with no clock (D-161): each
    /// request, or at most [`Schedule::at_most`] times per second. With
    /// [`Schedule::on_new_data`] it also runs on the data of its inputs.
    pub fn on_requests() -> Self {
        Schedule { on_request: true, clock: false, ..Self::every(DATA_ONLY_LOOK) }
    }

    /// The step also runs as soon as one of its own inputs has new data, between the cycles
    /// of its clock, which keeps its instants (D-156, D-161). For an activity and for a run
    /// of a component; a step of a chain says it on its own ([`StageSetup::on_new_data`]).
    /// The thread sleeps until data comes or its clock is due: no CPU while waiting.
    pub fn on_new_data(mut self) -> Self {
        self.on_new_data = true;
        self
    }

    /// The step also runs as soon as a server among its own ports (a service or an action)
    /// is asked, between the cycles of its clock (D-161): requests wake it as data does,
    /// with [`Schedule::at_most`] for both. [`Schedule::on_requests`] has no clock.
    pub fn on_request(mut self) -> Self {
        self.on_request = true;
        self
    }

    /// It runs in the thread that calls the run, not in one of CROM's (D-161): for a step
    /// that must run in the main thread (a graphics toolkit, some drivers). That thread also
    /// makes the transitions of the run, between its steps; at most one activity or chain of
    /// a run asks for it. It may be real time, as a run of a component is.
    pub fn in_calling_thread(mut self) -> Self {
        self.in_calling_thread = true;
        self
    }

    /// No clock: it runs only for what wakes it (data, requests, triggers). For the C
    /// interface, which says it with a flag: see [`Schedule::on_data`].
    #[doc(hidden)]
    pub fn without_clock(mut self) -> Self {
        self.clock = false;
        self
    }

    /// [`Schedule::at_most`] by the time between two runs, for the C interface.
    #[doc(hidden)]
    pub fn at_most_every(mut self, gap: Duration) -> Self {
        self.at_most = Some(gap);
        self
    }

    // Whether it also runs by its clock.
    pub(crate) fn has_clock(&self) -> bool {
        self.clock
    }

    // Whether it runs in the calling thread.
    pub(crate) fn calls_in_thread(&self) -> bool {
        self.in_calling_thread
    }

    /// With [`Schedule::on_new_data`], the most runs for data per second, besides those of
    /// the clock: data that comes sooner waits, and several that wait are one run. Without
    /// it, as many runs for data as the clock has cycles.
    pub fn at_most(mut self, hz: f64) -> Self {
        match period_of_hz(hz) {
            Ok(gap) => self.at_most = Some(gap),
            Err(_) => self.wrong_rate = Some(WrongRate::Hz(hz.to_bits())),
        }
        self
    }

    // At most how often it runs for what wakes it besides its clock.
    pub(crate) fn at_most_gap(&self) -> Option<Duration> {
        self.at_most
    }

    /// Whether something besides its clock wakes it, or it asks for the calling thread: what
    /// only an activity does, never cycles the program drives (the C interface refuses it,
    /// D-173).
    #[doc(hidden)]
    pub fn is_of_an_activity(&self) -> bool {
        self.data_wake().is_some() || self.in_calling_thread
    }

    // What wakes the step besides its clock, if anything does (D-161).
    pub(crate) fn data_wake(&self) -> Option<Wake> {
        (self.on_new_data || self.on_request).then_some(Wake {
            inputs: self.on_new_data,
            requests: self.on_request,
            at_most: self.at_most,
        })
    }

    /// How long a cycle may take, counted from the moment it had to start, before it
    /// is counted as late. By default, the period.
    pub fn deadline(mut self, deadline: Duration) -> Self {
        self.deadline = Some(deadline);
        self
    }

    /// What to do when the deadline is missed `after` times in the last `within` cycles
    /// (`within` at most [`MAX_MISS_WINDOW`]): a single slow cycle need not be a fault. By
    /// default [`Miss::Warn`]. Only on the clock of the system: a clock driven by a
    /// simulator or a recording says nothing of how late a cycle is.
    pub fn on_miss(mut self, miss: Miss, after: u32, within: u32) -> Self {
        self.miss = (miss, after, within);
        self
    }

    /// What to do when an input breaks its freshness contract (the cycle is held) `after`
    /// cycles in a row. By default nothing more than holding the cycles; [`Miss::Warn`]
    /// says it, at most every ten seconds.
    pub fn on_stale(mut self, miss: Miss, after: u32) -> Self {
        self.stale = Some((miss, after));
        self
    }

    /// What to do when the daemon of the domain (`cromd`) is gone for `after` (Aud-9): the
    /// modes, the restarts, the network and what cleans up after a process that died go with
    /// it. By default [`Miss::Warn`] after [`DAEMON_LOST_AFTER`]: said once when it goes, and
    /// once when it comes back. Only once it was seen: a program that runs without a daemon
    /// from the start (while developing) says nothing. Looked at between cycles, without a
    /// system call.
    pub fn on_daemon_lost(mut self, miss: Miss, after: Duration) -> Self {
        self.daemon_lost = (miss, after);
        self
    }

    /// What to do when a real-time step allocates memory (Aud-4, D-139): seen when the
    /// process watches its allocations (`crom::rt::Watching` in Rust, `libcrom_watch` for
    /// C, C++ and Ada). By default [`Miss::Warn`]: counted
    /// ([`RunReport::allocations`]) and said at most every ten seconds; [`Miss::Stop`] ends
    /// the run with [`Stop::Allocated`], for tests that must not allocate.
    pub fn on_alloc(mut self, miss: Miss) -> Self {
        self.alloc = miss;
        self
    }

    /// How long the step takes at most (its budget, D-99): what `crom check` uses to say,
    /// before anything runs, whether the cycles of a machine fit in its processors. While
    /// it runs, a step that takes longer is counted ([`RunReport::budget_overruns`]) and
    /// said, as a missed deadline is. More than zero, and at most the deadline.
    pub fn budget(mut self, budget: Duration) -> Self {
        self.budget = Some(budget);
        self
    }

    /// What to do when a step goes on for longer than `after` (D-104): a step that does
    /// not end is otherwise said by nobody, since its deadline is looked at when it ends.
    /// [`crate::Stuck::Warn`] says it once, with the cause in `crom ps`;
    /// [`crate::Stuck::Exit`] ends the process ([`crate::STUCK_EXIT`]), the only thing that
    /// brings a stuck thread back (deployed, systemd starts it again). Without it, a step is
    /// said stuck after ten times its deadline (at least a second).
    pub fn on_stuck(mut self, after: Duration, stuck: crate::Stuck) -> Self {
        self.stuck_after = Some(after);
        self.stuck = stuck;
        self
    }

    /// Stops after this many cycles, counting the ones that were held.
    pub fn max_cycles(mut self, cycles: u64) -> Self {
        self.max_cycles = Some(cycles);
        self
    }

    /// Whether SIGINT and SIGTERM stop the run in order (the default) or are left as
    /// the program has them.
    pub fn handle_signals(mut self, handle: bool) -> Self {
        self.signals = handle;
        self
    }

    /// Runs the cycles under real-time scheduling: the step is not delayed by the
    /// ordinary programs of the machine, and the memory of the process stays in RAM.
    ///
    /// The priority follows from the deadline, the shorter the higher (see
    /// `crom_shm::rt::priority_for`), so that components are ordered the same way in every
    /// process, unless [`Schedule::priority`] gives one. The system has to allow it (`ulimit -r`, or the
    /// `CAP_SYS_NICE` capability). A real-time step must not block or run without end:
    /// it would keep its processor from everything below it.
    pub fn realtime(mut self, realtime: Realtime) -> Self {
        self.realtime = realtime;
        self
    }

    /// The real-time priority of its thread, as given (D-179): from 1 to
    /// [`crom_shm::rt::MAX_PRIORITY`] (`SCHED_FIFO`), with [`Schedule::realtime`]. Without it,
    /// the one its deadline gives. Its contract carries the one used, and `crom check`
    /// analyses with it.
    pub fn priority(mut self, priority: i32) -> Self {
        self.priority = Some(priority);
        self
    }

    /// The real-time priority given ([`Schedule::priority`]), if any.
    pub fn priority_asked(&self) -> Option<i32> {
        self.priority
    }

    /// Where its cycles fall in their period (D-179): `offset` after the instants every
    /// periodic activity of the run shares (the origin of the run, `k` periods after it), less
    /// than its period. Activities of the same rate without an offset run together; with
    /// offsets, staggered. Where the system file orders the activity (its `order` table), the
    /// table says its offset on the clock of the machine.
    pub fn offset(mut self, offset: Duration) -> Self {
        self.offset = offset;
        self
    }

    /// Its offset ([`Schedule::offset`]).
    pub fn offset_asked(&self) -> Duration {
        self.offset
    }

    /// Ties the cycles to one processor, by its number, with or without
    /// [`Schedule::realtime`]: they do not move to other processors (no migrations, a warm
    /// cache, a processor kept apart for them). A processor that cannot be had ends the
    /// run with an error before its first cycle.
    pub fn cpu(mut self, cpu: usize) -> Self {
        self.cpu = Some(cpu);
        self
    }

    /// The state the component starts in, for the C interface (`crom_schedule_t`): a
    /// program says it of the component, [`Component::start_in`] (D-161).
    #[doc(hidden)]
    pub fn start_in(mut self, state: State) -> Self {
        self.start = state;
        self
    }

    /// Whether whoever drives the cycles wants to be told of every transition, to run
    /// code of its own and accept or refuse it ([`Begin::Transition`]), for the C
    /// interface and the program's own loop; otherwise the transitions are simply made.
    #[doc(hidden)]
    pub fn managed(mut self, managed: bool) -> Self {
        self.managed = managed;
        self
    }

    /// Whether the component offers the services of a managed node of ROS 2
    /// (`change_state`, `get_state`... of `lifecycle_msgs`, and `transition_event`), so
    /// that `ros2 lifecycle` and the lifecycle managers of ROS 2 drive it. By default,
    /// a component that takes part in its transitions or that
    /// does not start active offers them, and the others do not: they are the ones
    /// written to be driven. `crom lifecycle` works on every component either way.
    pub fn lifecycle_services(mut self, offered: bool) -> Self {
        self.lifecycle_services = Some(offered);
        self
    }

    /// The lifecycle services are offered unless it starts active, whatever
    /// [`Schedule::managed`] says: for a component written as a class, which takes part in
    /// its transitions because it may have code for them (D-163, the bindings).
    #[doc(hidden)]
    pub fn lifecycle_services_by_start(mut self) -> Self {
        self.services_by_start = true;
        self
    }

    fn offers_lifecycle_services(&self) -> bool {
        let by_rule = if self.services_by_start { false } else { self.managed };
        self.lifecycle_services.unwrap_or(by_rule || self.start != State::Active)
    }

    // Its deadline: the one it says, or its period; without a clock, its least gap if it has
    // one (a step for data must end before the next may come); else none (D-167).
    pub(crate) fn deadline_declared(&self) -> Option<Duration> {
        let natural = if self.clock { Some(self.period) } else { self.at_most };
        self.deadline.or(natural)
    }

    // The same, or how often it looks when nothing gives one: what its cycles watch against.
    pub(crate) fn deadline_or_period(&self) -> Duration {
        self.deadline_declared().unwrap_or(self.period)
    }

    pub(crate) fn realtime_policy(&self) -> Realtime {
        self.realtime
    }

    // What it does when things go wrong, as its contract says it.
    pub(crate) fn reactions(&self) -> crate::contract::Reactions {
        crate::contract::Reactions {
            miss: self.miss,
            stale: self.stale,
            stuck: self.stuck_after.map(|after| (after, self.stuck)),
            alloc: self.alloc,
            daemon_lost: self.daemon_lost,
        }
    }

    pub(crate) fn cpu_asked(&self) -> Option<usize> {
        self.cpu
    }

    pub(crate) fn budget_asked(&self) -> Option<Duration> {
        self.budget
    }

    pub(crate) fn start_state(&self) -> State {
        self.start
    }

    /// Time between two cycles.
    pub fn period(&self) -> Duration {
        self.period
    }

    /// The schedule of a step of a chain that runs on this one: its own period (no shorter
    /// than this one's), deadline (this one's by default) and starting state, with the
    /// reactions of this one. How its thread runs (real time, processor) is not in it: the
    /// step takes the executor of its chain in its contract (D-167). A step follows its chain:
    /// it neither waits, nor ends, nor asks for real time. What makes no sense is said.
    #[doc(hidden)]
    pub fn of_step(
        &self,
        period: Option<Duration>,
        deadline: Option<Duration>,
        start: Option<State>,
        managed: bool,
    ) -> Result<Schedule, String> {
        let period = period.unwrap_or(self.period);
        if period < self.period {
            return Err(format!(
                "a stage cannot run more often than its sequence ({period:?} against {:?})",
                self.period
            ));
        }
        if deadline.is_some_and(|deadline| deadline.is_zero()) {
            return Err("the deadline of a stage must be more than zero".to_string());
        }
        // Its reactions and its life cycle are those its chain declares for its steps; its
        // budget is its own (the chain's is of the whole).
        Ok(Schedule {
            period,
            deadline: Some(deadline.unwrap_or(self.deadline_or_period())),
            max_cycles: None,
            signals: false,
            realtime: Realtime::Off,
            cpu: None,
            budget: None,
            start: start.unwrap_or(self.start),
            managed,
            on_new_data: false,
            on_request: false,
            at_most: None,
            // The thread and the instants are of the chain.
            priority: None,
            offset: Duration::ZERO,
            ..*self
        })
    }
}

/// A stretch of a step with a name, in the execution trace of the component: it starts
/// when it is made and ends when it is dropped. See [`Ctx::span`].
#[derive(Debug)]
#[must_use = "a span ends when it is dropped: keep it for as long as what it measures lasts"]
pub struct SpanGuard<'a> {
    trace: Option<&'a TraceWriter>,
    name: u32,
    start_ns: u64,
}

impl Drop for SpanGuard<'_> {
    fn drop(&mut self) {
        if let Some(trace) = self.trace {
            trace.record(self.name, self.start_ns, crom_shm::monotonic_now_ns(), 0);
        }
    }
}

fn span_of<'a>(trace: Option<&'a TraceWriter>, name: &str) -> SpanGuard<'a> {
    SpanGuard { trace, name: trace.map_or(0, |t| t.name_id(name)), start_ns: crom_shm::monotonic_now_ns() }
}

/// What a step knows about its cycle.
#[derive(Debug)]
pub struct Ctx<'a> {
    tick: Tick,
    period: Duration,
    stop: Cell<bool>,
    trace: Option<&'a TraceWriter>,
}

impl Ctx<'_> {
    /// Marks a stretch of the step in the execution trace of the component, from now
    /// until the value returned is dropped:
    ///
    /// ```ignore
    /// let planning = ctx.span("plan");
    /// let path = plan(goal);
    /// drop(planning);
    /// ```
    ///
    /// `crom trace` shows these stretches next to the steps themselves, which are
    /// traced without asking. It costs two readings of the clock and a few words of
    /// shared memory. The first use of a name registers it; a trace holds 256 names.
    pub fn span(&self, name: &str) -> SpanGuard<'_> {
        span_of(self.trace, name)
    }

    /// Records in the execution trace a stretch that already happened, between two
    /// readings of `crom_shm::monotonic_now_ns`: for the bindings to other languages.
    #[doc(hidden)]
    pub fn trace_span(&self, name: &str, start_ns: u64, end_ns: u64) {
        if let Some(trace) = self.trace {
            trace.record(trace.name_id(name), start_ns, end_ns.max(start_ns), 0);
        }
    }

    /// Number of this cycle, starting at 1. Cycles that were held count.
    pub fn number(&self) -> u64 {
        self.tick.cycle
    }

    /// The time of this cycle, on the clock of the domain: the same for the whole step.
    pub fn now(&self) -> Time {
        self.tick.now
    }

    /// Time between two cycles.
    pub fn period(&self) -> Duration {
        self.period
    }

    /// How long after its scheduled time this cycle started.
    pub fn late(&self) -> Duration {
        self.tick.late
    }

    /// How many cycles ended after their deadline since the run started, before this one:
    /// of the chain or sequence, for the step of one of its stages (D-147).
    pub fn deadline_misses(&self) -> u64 {
        self.tick.deadline_misses
    }

    /// How many cycles never started because the ones before took too long, since the run
    /// started: of the chain or sequence, for the step of one of its stages.
    pub fn skipped(&self) -> u64 {
        self.tick.skipped
    }

    /// Whether the time of the domain started again since the step before (D-101): see
    /// [`Tick::time_reset`]. What the step keeps with stamps of the time before is
    /// forgotten here.
    pub fn time_reset(&self) -> bool {
        self.tick.time_reset
    }

    /// Whether the system reached another mode since the step before (D-121): see
    /// [`Tick::mode_changed`].
    pub fn mode_changed(&self) -> bool {
        self.tick.mode_changed
    }

    /// Makes this cycle the last one.
    pub fn stop(&self) {
        self.stop.set(true);
    }
}

/// Why a run ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stop {
    /// The step asked for it with [`Ctx::stop`] (or [`Cycle::stop`]).
    Step,
    /// SIGINT, SIGTERM or [`crate::shutdown`].
    Shutdown,
    /// The cycles given to [`Schedule::max_cycles`] were done.
    MaxCycles,
    /// The component was shut down: its life cycle reached the final state.
    Finalized,
    /// Its cycles kept missing their deadline, and [`Schedule::on_miss`] said to stop.
    DeadlineMissed,
    /// An input kept breaking its freshness contract, and [`Schedule::on_stale`] said to stop.
    Stale,
    /// Another activity of the same [`crate::run`] ended, and the run ends with it (D-87).
    Together,
    /// The daemon of the domain was gone, and [`Schedule::on_daemon_lost`] said to stop.
    DaemonLost,
    /// A real-time step allocated memory, and [`Schedule::on_alloc`] said to stop.
    Allocated,
}

/// What the cycles of a component do when they keep missing their deadline, or when an
/// input keeps breaking its freshness contract ([`Schedule::on_miss`], [`Schedule::on_stale`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Miss {
    /// Say it, at most once every ten seconds, and go on: what every cycle does by default.
    Warn,
    /// Go to `Inactive`: the step does not run and nothing is published until something
    /// activates it again.
    Deactivate,
    /// The error processing of ROS 2 ([`Transition::Error`]): its code recovers
    /// (`Unconfigured`) or not (`Finalized`).
    Fault,
    /// End the run ([`Stop::DeadlineMissed`] or [`Stop::Stale`]): for a program, or
    /// systemd, that starts it again.
    Stop,
}

/// What happened during a run. Of an activity woken by data, requests or triggers, which a
/// thread runs as a chain of one step, the fields are of its step but `stop`, `skipped` and
/// `realtime`, which are of the thread that runs it (D-167).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RunReport {
    /// What ran (D-179): the activity, `/namespace/component:activity`; the schedule of a
    /// component, its one cycle, named as the component (`/talker`, 8.31); a chain, `/component:chain.name`.
    pub name: String,
    /// Why it ended (the thread).
    pub stop: Stop,
    /// Cycles in which the step ran.
    pub steps: u64,
    /// Cycles in which it did not because a contract broke: an input's freshness, a mandatory
    /// input missing (D-182). A fault, never a cycle given to the life cycle.
    pub held: u64,
    /// Cycles that finished after their deadline.
    pub deadline_misses: u64,
    /// Scheduled cycles that never started because the previous ones took too long (the
    /// thread).
    pub skipped: u64,
    /// Longest step.
    pub max_step: Duration,
    /// Longest delay between the scheduled start of a cycle and its real start.
    pub max_late: Duration,
    /// The real-time priority the cycles ran with; `None` under ordinary scheduling (the
    /// thread).
    pub realtime: Option<i32>,
    /// Steps that took longer than the budget of the schedule ([`Schedule::budget`]).
    pub budget_overruns: u64,
    /// Allocations made inside real-time steps, when the process watches them
    /// ([`Schedule::on_alloc`]).
    pub allocations: u64,
    /// Cycles in which it did not because they were given to the life cycle: a transition, a
    /// change of parameters or work in quiet under way (D-182). Normal operation, not `held`.
    pub withheld: u64,
}

impl RunReport {
    // The report of an activity run as a chain of one step (D-167): the measures of its step,
    // and those of the thread that ran it (why it ended, unless its step ended it; its real
    // time; what it skipped). Never a sum of the two: they count the same cycles.
    pub(crate) fn of_step(step: &RunReport, whole: &RunReport) -> RunReport {
        RunReport {
            stop: if whole.stop == Stop::Step { step.stop } else { whole.stop },
            skipped: whole.skipped,
            realtime: whole.realtime,
            ..step.clone()
        }
    }
}

/// One cycle that is about to run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tick {
    /// Number of the cycle, starting at 1.
    pub cycle: u64,
    /// The time of the cycle, on the clock of the domain.
    pub now: Time,
    /// How long after its scheduled time it started.
    pub late: Duration,
    /// The time of the domain started again since the step before (D-101): another source
    /// (the simulator's after the system's), or a jump back (a simulator that starts again,
    /// a recording played from its start). What the step keeps with stamps of the time
    /// before (the last stamp, a filter, a history) is of another time: forget it here.
    pub time_reset: bool,
    /// The system reached another mode since the step before (D-121): what the step
    /// computed for the mode before (a plan, a window of measures) is of another mode.
    /// Never after a change that failed back to the same mode.
    pub mode_changed: bool,
    /// Cycles that ended after their deadline since the run started, before this one; of the
    /// whole sequence, in a stage.
    pub deadline_misses: u64,
    /// Cycles that never started because the ones before took too long, counted the same way.
    pub skipped: u64,
}

/// What [`Cycle::begin`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Begin {
    /// The step has to run now, and then [`Cycle::end`] has to be called.
    Step(Tick),
    /// The step did not run and the cycle is over: a contract broke (counted in
    /// [`RunReport::held`]) or the cycle was given to the life cycle (counted in
    /// [`RunReport::withheld`], D-182).
    Held(Tick),
    /// The run is over.
    Stop(Stop),
    /// Only from [`Cycle::begin_within`]: this stage has nothing to do in this cycle of
    /// its sequence. Its component is not active, or it goes at a rate of its own and
    /// this is not one of its cycles.
    Rest,
    /// When transition handling is enabled, the component is asked to make this transition.
    /// Whoever drives the cycles runs its code for it and calls
    /// [`Cycle::transition_done`] to accept or refuse it.
    Transition(Transition),
}

/// The cycles of a component, one at a time: what [`Component::run`] is made of, for
/// code that has to drive the loop itself (the bindings to other languages do).
///
/// ```no_run
/// # use crom::{Begin, Cycle, Schedule, DynIn};
/// # fn main() -> Result<(), crom::Error> {
/// # let mut scan: DynIn = todo!();
/// let mut cycle = Cycle::new(Schedule::hz(100.0))?;
/// loop {
///     match cycle.begin(&mut &mut scan)? {
///         Begin::Step(_tick) => {
///             // ... the step ...
///             cycle.end(&mut &mut scan);
///         }
///         // (Transitions only come to whoever asks for them: `Schedule::managed`.)
///         // (Rest is only for the stages of a sequence.)
///         Begin::Held(_) | Begin::Transition(_) | Begin::Rest => {}
///         Begin::Stop(_) => break,
///     }
/// }
/// # Ok(()) }
/// ```
#[derive(Debug)]
pub struct Cycle {
    schedule: Schedule,
    // What it asks of its execution (D-167): built once, the one the runtime, the description
    // and the seal go by.
    contract: crate::contract::ExecutionContract,
    report: RunReport,
    number: u64,
    // When the cycle in progress, or the next one, has to start.
    scheduled: Instant,
    // The same instant on the monotonic clock: one `Instant` and its reading, taken together,
    // so that a wait sleeps until an absolute time (Aud-2, D-46).
    clock_base: (Instant, Duration),
    // When the step in progress started.
    step: Option<Instant>,
    over: Option<Stop>,
    // Where the monitoring tools read what these cycles are doing.
    status: Option<Arc<StatusWriter>>,
    // The cycles this one keeps time for: the stages of a sequence. It speaks for them
    // to a source of time in lockstep.
    led: Vec<Arc<StatusWriter>>,
    // The page of the activity whose place in an order this cycle keeps (`take_place`).
    place_page: Option<Arc<StatusWriter>>,
    // When a stage of this sequence that data or a trigger asked for, sooner than its
    // `at_most`, may run (monotonic ns): this cycle wakes then for it, not at its next instant.
    wake_for_waited: Option<i64>,
    // Of a stage: when the run it was asked for and that waits for its `at_most` may come.
    waited_until: Option<i64>,
    last_step: Duration,
    last_late: Duration,
    // Real-time scheduling of the thread that runs the cycles, once it was asked for, and a
    // processor without real time: kept by that thread, given back there when the run ends.
    rt: Option<rt::Kept>,
    pinned: Option<rt::Kept>,
    // The execution trace of the component, and the clock of its spans seen from `Instant`.
    trace: Option<TraceWriter>,
    // The faults of its domain, if this process accepts them (D-106).
    faults: Option<Arc<crate::faults::DomainFaults>>,
    // How it tells what happens to it: the console, and the black box if it is on (D-109).
    teller: Teller,
    // The domain of its component: where who asked it for what is written (D-140), and the
    // transition asked from outside that is being answered.
    audit: Option<crom_core::domain::Domain>,
    asked: Option<Transition>,
    // The instant every periodic activity of its run counts its periods from (D-179).
    run_origin: Option<Instant>,
    // Its cycles start when another cycle says: see `begin_within`.
    driven: bool,
    // The life cycle: where it is, the transitions still to make to reach the starting
    // state, and the one handed to the caller and not answered yet (with its request).
    state: State,
    startup: [Option<Transition>; 2],
    awaiting: Option<(Asker, Transition, State)>,
    // The life cycle as ROS 2 asks about it, where its interfaces are installed.
    lifecycle: Option<LifecycleServices>,
    // The parameters of the component, served between cycles, and when they last were.
    params: Option<Arc<ParamShared>>,
    params_served: Option<Instant>,
    // The clock of the domain, for the cycles of a component. While something other
    // than the system drives it, the cycles start at instants of that clock: when the
    // next one does, and the epoch of the clock that instant belongs to.
    clock: Option<Clock>,
    logical: Option<(i64, u32)>,
    // The life cycle of the component, which every cycle of it sees: the main one says
    // where it is, the others follow.
    life: Option<Arc<crate::group::Life>>,
    // Of the whole of a chain of a run (D-183): the life cycles of its components and the state
    // each starts in; its cycles begin when the first of them reached it, emptied then.
    begins_with: Vec<(Arc<crate::group::Life>, State)>,
    follows: bool,
    // A step of the group counted in, from the moment it is let start to its end.
    entered: bool,
    // The step of a group this thread ran before this one entered (D-180).
    outer_step: usize,
    // This cycle holds the steps of the group out while a transition is made (D-87).
    holding: bool,
    // The thread that began these cycles, counted in its `CYCLES` until they go.
    runner: Option<std::thread::ThreadId>,
    // Ends these cycles when another activity of the same run ends (D-87).
    together: Option<Arc<std::sync::atomic::AtomicBool>>,
    // The leader's own transition up to undo, because a follower refused it.
    rollback: Option<Transition>,
    // Code for a transition that failed (not just refused): the next `begin` gives it, and
    // the run ends with it.
    failed: Option<Error>,
    // The name these cycles hold among those of their component, given back at the end.
    held_name: Option<(Arc<Mutex<BTreeSet<String>>>, String)>,
    // A stage with a rate of its own: when its next cycle is due, on the time the cycles
    // of its sequence are counted in (and which time that is).
    pace: Option<(i64, u64)>,
    within: Option<(i64, u64)>,
    // A stage and the triggers of its sequence (D-144): those it may raise in its step, those
    // that make it run besides its own rate (the least time between two of its cycles is the
    // `at_most` of its schedule), a trigger that came too soon and waits, and when it last ran
    // (as `pace`).
    raises: Vec<crate::Trigger>,
    on: Vec<crate::Trigger>,
    pending: bool,
    last_turn: Option<i64>,
    // Whether the cycle that begins runs for a trigger, and the names of its marks in the
    // trace, once found.
    triggered: bool,
    trigger_marks: Option<(u32, u32)>,
    // Triggers by data (D-156). A stage: it also runs on the data of its inputs, or on the
    // requests to its servers, as its schedule says. The cycle of a sequence: what its
    // triggers by data watch, which wakes it between its cycles; whether the cycle in progress
    // was woken by data (it runs only the stages that listen, and its next instant stays where
    // it was), when it began, and how many there were.
    // The shared triggers it listens to (D-161), and how often each had been raised when
    // it last ran.
    rang: Vec<(crate::Trigger, u32)>,
    last_data_turn: Option<i64>,
    data: Option<std::sync::Arc<std::sync::Mutex<crate::data_watch::DataWatch>>>,
    // How many ports had moved when it last looked: a port that moves changes what it waits on.
    moves_seen: u64,
    by_data: bool,
    data_started: Instant,
    data_cycles: u64,
    // The rates this stage asks for each time its group becomes active, if it does (D-147).
    rates: Option<Rates>,
    // The period of the sequence it is a stage of, and its cycle in progress.
    sequence: Option<(Duration, (i64, u64))>,
    // What was decided for a cycle of the sequence (which, whether it runs, for a trigger):
    // beginning a cycle may look twice, and the answer is one.
    decided: Option<((i64, u64), bool, bool)>,
    // What these cycles are called in what is said about them.
    label: String,
    // What the schedule of the system says of them (D-49 (2)): their place in an order, or
    // the topic whose data starts each cycle.
    planned: Option<crate::schedule::Entry>,
    // In an order, its place and the one before in this process (relay), and whether the
    // role says it is relayed.
    relays: Option<crate::schedule::Relays>,
    relayed: bool,
    // Its number among the cycles of a program that only describes itself.
    described: Option<usize>,
    // It only drives the life cycle of its component (`crate::activity::driver`): it runs no
    // step, has no contract of its own to say or to seal. And whether its contract was
    // checked against the seal of its domain (D-167).
    driver: bool,
    sealed_checked: bool,
    // The last cycles, a bit each, 1 for a deadline missed; held cycles in a row; what was
    // missed since the last warning and when that was; when stale inputs were last said;
    // a transition a reaction asks for.
    misses: u64,
    stale_run: u32,
    stale_warned: Option<Instant>,
    // Whether the ports did their bookkeeping in this wait.
    idled: bool,
    // The schedule started afresh: it starts again once the ports did their bookkeeping.
    restarted: bool,
    warned: (Option<Instant>, u64, Duration),
    // Of the worst late cycle since the last warning: how long its step took (D-184).
    warned_step: Duration,
    // A real-time cycle's thread figures (run, waited for a processor), as of its start or its
    // last warning; and the cause the last warning gave (`crom_shm::LATE_*`, ns).
    sched: Option<(crom_shm::rt::ThreadSched, (u64, u64))>,
    late_cause: (u64, u64),
    // The longest wait for a guarded state of the last step, and of the worst late cycle
    // since the last warning (D-98).
    step_wait: Option<crate::guarded::Wait>,
    warned_wait: Option<crate::guarded::Wait>,
    // What the guarded states did to the thread of the steps: times it waited, its longest
    // wait and hold (ns), as of the last step.
    locks: (u64, u64, u64),
    // Messages its ports lost (D-171) and real-time reads they found busy (D-177), as of
    // the last wait.
    lost: u64,
    busy: u64,
    // The same for steps over their budget.
    over_budget: (Option<Instant>, u64, Duration),
    // Holds of guarded states past their declared most: when last said, and those since.
    over_hold: (Option<Instant>, Option<crate::guarded::Over>),
    // Allocations of the thread when the real-time step in progress began (Aud-4), and
    // those of its steps not said yet: when last said, and how many since.
    alloc_mark: Option<u64>,
    over_alloc: (Option<Instant>, u64),
    // The epoch of the time of the domain at the last step (D-101).
    step_epoch: Option<u32>,
    // The mode epoch of the domain at the last step, and at the last look of the stale run
    // (D-121).
    step_mode: Option<u32>,
    stale_mode: Option<u32>,
    // What the thread that looks for stuck steps sees of these (D-104).
    watched: Option<std::sync::Arc<crate::watch::Watched>>,
    reaction: Option<Transition>,
    // Code for a transition failed, and its error processing is under way: the run ends with
    // this once it is over (D-91).
    erring: Option<String>,
    // It drives the life cycle of its component (counted in its `Life`).
    drives: bool,
    // When the last step woken by the data of its planned topic started, or is to start: the
    // least gap of the system file counts from it (D-167).
    on_data_start: Option<Instant>,
    // That start is still to come: until then the data that comes does not move it.
    on_data_pending: bool,
    // The bell of the daemon of its domain, and whether what its page says of its health (life
    // cycle, cause) changed in a step and is still to be told (D-118): told once the step ends.
    daemon_bell: Option<Arc<crate::directory::Directory>>,
    health_untold: bool,
    // Whether the daemon of the domain is there (Aud-9): its beat, once it was seen.
    daemon: DaemonWatch,
    // What its cycles were doing when its page was last written (CYCLE_RUNNING...).
    published: std::cell::Cell<u64>,
}

// The work of the core in the thread of a cycle (beginning and ending one): not counted as
// allocations of a real-time step that may enclose it, the step of the whole of a sequence.
struct CoreWork(u32);

impl CoreWork {
    fn start() -> Self {
        CoreWork(crom_shm::watch::suspend())
    }
}

impl Drop for CoreWork {
    fn drop(&mut self) {
        crom_shm::watch::resume(self.0);
    }
}

impl Drop for Cycle {
    fn drop(&mut self) {
        // A cycle that goes away in the middle of a step leaves the thread out of it.
        let _ = self.leave_alloc_mark();
        if self.step.take().is_some() {
            STEPS.with(|steps| steps.set(steps.get().saturating_sub(1)));
        }
        if !in_step() {
            self.teller.after_step();
            // What its run said reaches the console before it goes (D-186).
            crate::console::flush();
        }
        self.leave_step();
        self.release();
        if self.runner.take() == Some(std::thread::current().id()) {
            CYCLES.with(|cycles| cycles.set(cycles.get().saturating_sub(1)));
        }
        if let Some(life) = &self.life {
            if self.drives {
                life.set_starting(false);
                life.driver_ended();
            }
            if !self.follows {
                life.drop_work(&self.label);
            }
        }
        if let Some((names, name)) = self.held_name.take() {
            names.lock().unwrap_or_else(|e| e.into_inner()).remove(&name);
        }
    }
}

// Says, once per process, when the time of the domain changes hands: a simulator that
// starts publishing /clock, or stops, or a recording played with its clock.
fn announce_time_source(source: ClockSource, who: &str, teller: &Teller) {
    static LAST: AtomicU64 = AtomicU64::new(u64::MAX);
    let code = match source {
        ClockSource::System => 0,
        ClockSource::Simulation => 1,
        ClockSource::Replay => 2,
        ClockSource::Common => 3,
    };
    let before = LAST.swap(code, Ordering::SeqCst);
    // The time it starts with is no news.
    if before == u64::MAX || before == code {
        return;
    }
    let text = match source {
        ClockSource::System => "time is the system's again",
        ClockSource::Simulation => "time is now the one /clock says (a simulator): crom clock",
        ClockSource::Replay => "time is now the one of a recording played with its clock: crom clock",
        ClockSource::Common => "time is now the one common to the machines of the domain: crom clock",
    };
    teller.tell(Kind::Clock, crate::Level::Info, who, crate::io::now_ns(), text);
}

// The transitions from `now` to `start`, the state the cycles start in.
fn path(now: State, start: State) -> [Option<Transition>; 2] {
    use Transition::{Activate, Cleanup, Configure, Deactivate, Shutdown};
    match (now, start) {
        (_, State::Finalized) => [Some(Shutdown), None],
        (State::Unconfigured, State::Active) => [Some(Configure), Some(Activate)],
        (State::Unconfigured, State::Inactive) | (State::Inactive, State::Active) => {
            [Some(if now == State::Inactive { Activate } else { Configure }), None]
        }
        (State::Active, State::Inactive) => [Some(Deactivate), None],
        (State::Inactive, State::Unconfigured) => [Some(Cleanup), None],
        (State::Active, State::Unconfigured) => [Some(Deactivate), Some(Cleanup)],
        _ => [None, None],
    }
}

// Who asked for a transition, to tell it how it went.
#[derive(Debug, Clone, Copy)]
enum Asker {
    // Nobody: one of the transitions to the starting state.
    Startup,
    // A request left in the status of the component (`crom lifecycle set`).
    Mailbox(u64),
    // A request to the `change_state` service (`ros2 lifecycle set`).
    Service(Ticket),
    // The cycles themselves: the leader undoes what a follower refused.
    Rollback,
    // The cycles themselves: a reaction to deadlines missed or inputs stale.
    Reaction,
}

impl Cycle {
    /// Prepares the cycles of `schedule`; the first one starts at the first [`Cycle::begin`].
    pub fn new(schedule: Schedule) -> Result<Self, Error> {
        let contract = crate::contract::ExecutionContract::of(&schedule)?;
        Self::with_contract(schedule, contract)
    }

    // The cycle that keeps time for the steps of a chain: it runs by their contract, not by
    // one of its own, which is not checked (D-167).
    fn keeping_time(schedule: Schedule) -> Result<Self, Error> {
        schedule.validate_own()?;
        Self::with_contract(schedule, crate::contract::ExecutionContract::unchecked(&schedule))
    }

    fn with_contract(schedule: Schedule, contract: crate::contract::ExecutionContract) -> Result<Self, Error> {
        if schedule.signals {
            shutdown::install()?;
        }
        Ok(Cycle {
            schedule,
            described: crate::describe::requested().then(|| crate::describe::cycle(&contract)),
            contract,
            report: RunReport {
                name: String::new(),
                stop: Stop::Step,
                steps: 0,
                held: 0,
                deadline_misses: 0,
                skipped: 0,
                max_step: Duration::ZERO,
                max_late: Duration::ZERO,
                realtime: None,
                budget_overruns: 0,
                allocations: 0,
                withheld: 0,
            },
            number: 0,
            scheduled: Instant::now(),
            clock_base: (Instant::now(), crom_shm::rt::monotonic_now()),
            step: None,
            over: None,
            status: None,
            last_step: Duration::ZERO,
            last_late: Duration::ZERO,
            rt: None,
            pinned: None,
            trace: None,
            run_origin: None,
            driven: false,
            state: State::Unconfigured,
            startup: match schedule.start {
                State::Active => [Some(Transition::Configure), Some(Transition::Activate)],
                State::Inactive => [Some(Transition::Configure), None],
                State::Finalized => [Some(Transition::Shutdown), None],
                State::Unconfigured => [None, None],
            },
            awaiting: None,
            lifecycle: None,
            params: None,
            params_served: None,
            clock: None,
            logical: None,
            led: Vec::new(),
            place_page: None,
            wake_for_waited: None,
            waited_until: None,
            life: None,
            begins_with: Vec::new(),
            follows: false,
            entered: false,
            outer_step: 0,
            holding: false,
            runner: None,
            together: None,
            rollback: None,
            failed: None,
            held_name: None,
            pace: None,
            within: None,
            raises: Vec::new(),
            on: Vec::new(),
            rates: None,
            sequence: None,
            pending: false,
            last_turn: None,
            triggered: false,
            rang: Vec::new(),
            last_data_turn: None,
            data: None,
            moves_seen: crate::control::moved(),
            by_data: false,
            data_started: Instant::now(),
            data_cycles: 0,
            trigger_marks: None,
            decided: None,
            label: String::new(),
            faults: None,
            teller: Teller::default(),
            audit: None,
            asked: None,
            planned: None,
            relays: None,
            relayed: false,
            driver: false,
            sealed_checked: false,
            misses: 0,
            stale_run: 0,
            stale_warned: None,
            idled: false,
            restarted: false,
            warned: (None, 0, Duration::ZERO),
            warned_step: Duration::ZERO,
            sched: None,
            late_cause: (crom_shm::LATE_UNKNOWN, 0),
            step_wait: None,
            warned_wait: None,
            locks: (0, 0, 0),
            lost: 0,
            busy: 0,
            over_budget: (None, 0, Duration::ZERO),
            over_hold: (None, None),
            alloc_mark: None,
            over_alloc: (None, 0),
            step_epoch: None,
            step_mode: None,
            stale_mode: None,
            watched: None,
            reaction: None,
            erring: None,
            drives: false,
            on_data_start: None,
            on_data_pending: false,
            daemon_bell: None,
            daemon: DaemonWatch::default(),
            health_untold: false,
            published: std::cell::Cell::new(CYCLE_RUNNING),
        })
    }

    /// Like [`Cycle::new`], for the main cycles of `component`: what they do can be seen
    /// from outside while they run (`crom ps`), and they are the ones that take the
    /// component through its life cycle. A component has one main cycle at a time.
    pub fn for_component<S: Source>(component: &Component<S>, schedule: Schedule) -> Result<Self, Error> {
        Self::of(component, None, schedule, true)
    }

    // The main cycle of `component` for the schedule it declares (D-174): it takes the life
    // cycle when a run gives it to it (`Cycle::take_life`); until then it only follows.
    pub(crate) fn declared_for<S: Source>(component: &Component<S>, schedule: Schedule) -> Result<Self, Error> {
        Self::of(component, None, schedule, false)
    }

    /// Like [`Cycle::for_component`], for cycles of `component` besides its main ones,
    /// with a name of their own (letters, digits and `_`): a fast chain next to a slow
    /// one, each with its rate, its thread and its line in `crom ps`
    /// (`/component:name`).
    ///
    /// They follow the life cycle of the component, which its main cycle drives: their
    /// step runs while the component is active. The parameters are served by the main
    /// cycle, between its own steps.
    pub fn for_component_as<S: Source>(
        component: &Component<S>,
        name: &str,
        schedule: Schedule,
    ) -> Result<Self, Error> {
        Self::of(component, Some(name), schedule, true)
    }

    // `leads`: a main cycle of a component that follows nobody drives its life cycle now.
    fn of<S: Source>(
        component: &Component<S>,
        cycle_name: Option<&str>,
        schedule: Schedule,
        leads: bool,
    ) -> Result<Self, Error> {
        let mut name = crom_core::names::node_fqn(component.namespace(), component.name())?;
        let wrong = |reason: String| Error::Cycle { name: name.clone(), reason };
        if let Some(cycle_name) = cycle_name {
            let valid = !cycle_name.is_empty() && cycle_name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_');
            if !valid {
                return Err(wrong(format!("'{cycle_name}' is not a name for a cycle (letters, digits and '_')")));
            }
        }
        // One cycle with each name at a time: two would tell two stories as one.
        let key = cycle_name.unwrap_or("").to_string();
        if !component.cycles().lock().unwrap_or_else(|e| e.into_inner()).insert(key.clone()) {
            return Err(wrong(match cycle_name {
                Some(cycle_name) => format!("it already has a cycle '{cycle_name}'"),
                None => "it already has a main cycle; give the others a name".to_string(),
            }));
        }
        // What the schedule of the system says of it (D-49 (2)): in an order, the period of
        // the order; whoever integrates decides, without touching this code.
        let full = crom_core::names::Activity::name(&name, cycle_name);
        // A schedule that does not read is said; the cycle then runs as its code says.
        let table = crate::schedule::Table::effective(component.domain()).unwrap_or_else(|e| {
            let text = format!("{e}: this cycle runs as its code says");
            crate::report::Teller::of(component.domain()).tell(
                Kind::Process,
                crate::Level::Error,
                &full,
                crate::io::now_ns(),
                &text,
            );
            crate::schedule::Table::default()
        });
        let planned = table.of(&full).cloned();
        let mut schedule = schedule;
        if let Some(crate::schedule::Entry::Order { period, .. }) = &planned {
            schedule.period = *period;
        }
        // A schedule that cannot run gives the name back: the component may try again.
        let mut cycle = match Self::new(schedule) {
            Ok(cycle) => cycle,
            Err(e) => {
                component.cycles().lock().unwrap_or_else(|e| e.into_inner()).remove(&key);
                return Err(e);
            }
        };
        if let Some(crate::schedule::Entry::Order { name, place, .. }) = &planned {
            cycle.relays = Some(crate::schedule::Relays::join(component.domain(), name, *place));
        }
        cycle.planned = planned;
        // From here on the name is given back when the cycle goes away, also on error.
        cycle.held_name = Some((component.cycles().clone(), key));
        cycle.contract.identity.component.clone_from(&name);
        cycle.contract.identity.activity = cycle_name.map(str::to_string);
        cycle.tell_contract();
        name = crom_core::names::Activity::name(&name, cycle_name);
        cycle.label.clone_from(&name);
        cycle.faults = crate::faults::of(component.domain());
        cycle.teller = Teller::of(component.domain());
        cycle.audit = Some(component.domain().clone());
        let trace = TraceWriter::create(&component.domain().trace_dir(), &name, crom_shm::DEFAULT_TRACE_CAPACITY);
        cycle.trace = Some(trace.map_err(Error::Shm)?);
        cycle.clock = Some(component.clock().clone());
        cycle.life = Some(component.life().clone());
        if cycle_name.is_none() {
            // The parameters are served by the main cycle, whoever leads the life cycle.
            cycle.params = Some(component.params().clone());
            component.params().served_by_main_cycle();
        }
        // Finalized by an error processing that did not recover it: it is made anew (ROS 2).
        if let Some(why) = component.life().broken() {
            return Err(Error::Cycle { name, reason: format!("finalized, {why}: make the component anew") });
        }
        cycle.follows = true;
        cycle.startup = [None, None];
        cycle.state = component.state();
        if leads && cycle_name.is_none() && !component.follows() {
            cycle.lead_life(component);
        }
        // Seen from outside only once it says where the component is: made here, and the
        // state written at once.
        let initial = cycle.status_now(CYCLE_RUNNING);
        let writer =
            StatusWriter::create_with(&component.domain().status_dir(), &name, Some(&initial)).map_err(Error::Shm)?;
        cycle.status = Some(Arc::new(writer));
        cycle.daemon_bell = crate::directory::Directory::of(component.domain().shm_dir()).ok();
        let beat = crom_shm::lifeline::WatchView::path(component.domain().shm_dir());
        // Opened now, as the inputs do: a daemon already there costs no call between cycles.
        cycle.daemon.view = crom_shm::lifeline::WatchView::open_at(&beat).map(Arc::new);
        if cycle.daemon.view.is_none() {
            cycle.daemon.tried = Some(Instant::now());
        }
        cycle.daemon.beat = Some((component.domain().shm_dir().to_path_buf(), beat));
        // What the schedule of the system makes of it, said where crom ps shows the role.
        if let Some(planned) = &cycle.planned {
            cycle.set_role(&planned.describe());
        }
        Ok(cycle)
    }

    // It drives the life cycle of `component`, as its schedule says: from where the component
    // is (a finalized one starts over); moved by hand before the run, up to the state it says
    // to start in, never down (9.11).
    fn lead_life<S: Source>(&mut self, component: &Component<S>) {
        if self.schedule.offers_lifecycle_services() {
            // Where `lifecycle_msgs` is not installed there are none, and nothing else changes.
            self.lifecycle = LifecycleServices::create(component);
        }
        component.life().driver_started();
        self.follows = false;
        self.drives = true;
        let moved = component.life().take_moved();
        let mut now = component.state();
        let finalized = now == State::Finalized;
        if finalized {
            now = State::Unconfigured;
            component.life().store(now);
        }
        self.state = now;
        let past = (now as u64) >= (self.schedule.start as u64);
        self.startup = if moved && !finalized && past { [None, None] } else { path(now, self.schedule.start) };
        // Until it is there, the state an earlier run left (active, say) lets no step in.
        component.life().set_starting(self.startup.iter().any(Option::is_some));
    }

    // The main cycle of a declared schedule (`declared_for`) takes the life cycle of
    // `component`, which follows nobody, for a run (D-174): from `start`, telling its code of
    // the transitions when `managed`, with the services of a managed node as its schedule
    // says, and the signals, as any run takes them.
    pub(crate) fn take_life<S: Source>(
        &mut self,
        component: &Component<S>,
        start: State,
        managed: bool,
    ) -> Result<(), Error> {
        shutdown::install()?;
        self.schedule = self.schedule.start_in(start).managed(managed);
        self.lead_life(component);
        self.publish(CYCLE_RUNNING);
        Ok(())
    }

    // The whole of a chain of a run begins its cycles when the first of its components reaches
    // its starting state (D-183): before, it waits as an inactive cycle waits. Only for life
    // cycles another thread drives: a stage that makes the transitions of its component takes
    // it there in these very cycles, which then begin at once.
    pub(crate) fn begin_with_components(&mut self, stages: &[&Cycle]) {
        if stages.iter().any(|stage| !stage.follows) {
            self.begins_with.clear();
            return;
        }
        self.begins_with = stages
            .iter()
            .filter_map(|stage| stage.life.clone())
            .map(|life| {
                let start = life.start();
                (life, start)
            })
            .collect();
    }

    /// Makes this cycle keep time for `stage`, a cycle that starts with
    /// [`Cycle::begin_within`] this one: a sequence of components. This cycle then goes
    /// by the clock of the domain of the stage, and answers for it to a source of time
    /// that runs the cycles in lockstep. Call it before the first [`Cycle::begin`].
    pub fn lead(&mut self, stage: &Cycle) {
        if let Some(index) = stage.described {
            // Describing the program: it starts when this one does.
            crate::describe::led(index);
        }
        if self.clock.is_none() {
            self.clock.clone_from(&stage.clock);
        }
        if let Some(status) = &stage.status {
            self.led.push(status.clone());
        }
    }

    // Tells a source of time in lockstep that what the clock said was seen and when the
    // next cycle is due. Returns the number these cycles wait for their turn with. A
    // cycle that keeps time for others speaks for them: the first is due when it is,
    // and the others never on their own.
    fn acknowledge(&self, sequence: u32, next_ns: i64) -> Option<u64> {
        if let Some(status) = &self.status {
            status.acknowledge(sequence, next_ns);
            return Some(status.id());
        }
        let (first, others) = self.led.split_first()?;
        for other in others {
            other.acknowledge(sequence, i64::MAX);
        }
        first.acknowledge(sequence, next_ns);
        Some(first.id())
    }

    // The clock and what it says, if its source runs the cycles of the domain in lockstep.
    fn lockstep_clock(&self) -> Option<(Clock, crate::ClockState)> {
        let clock = self.clock.as_ref().filter(|_| !self.driven)?;
        let state = clock.state();
        (state.source != ClockSource::System && state.lockstep).then(|| (clock.clone(), state))
    }

    /// Marks a stretch in the execution trace of the component. See [`Ctx::span`].
    pub fn span(&self, name: &str) -> SpanGuard<'_> {
        span_of(self.trace.as_ref(), name)
    }

    /// Records in the execution trace of the component a stretch that already happened,
    /// between two readings of `crom_shm::monotonic_now_ns`. For code that cannot hold a
    /// [`SpanGuard`]: the bindings to other languages.
    pub fn trace_span(&self, name: &str, start_ns: u64, end_ns: u64) {
        if let Some(trace) = &self.trace {
            trace.record(trace.name_id(name), start_ns, end_ns.max(start_ns), 0);
        }
    }

    // An instant on the clock the traces use.
    fn mono_ns(&self, instant: Instant) -> u64 {
        mono_ns_of(instant)
    }

    // What its page says of its health changed: the daemon (restarts, modes) is told now, or,
    // in a step, once it ends (no system call in a step).
    fn health_changed(&mut self) {
        if in_step() {
            self.health_untold = true;
        } else {
            self.tell_daemon();
        }
    }

    fn tell_daemon(&self) {
        // The page first, as it is (its life cycle may have just changed): the daemon reads
        // what it is woken for.
        self.publish(self.published.get());
        if let Some(bell) = &self.daemon_bell {
            bell.epoch().ring_daemon();
        }
    }

    // Tells the monitoring tools. Words in shared memory: no system call but the clock.
    fn publish(&self, state: u64) {
        self.published.set(state);
        if let Some(status) = &self.status {
            status.write(&self.status_now(state));
        }
    }

    // What the status page says of these cycles now.
    fn status_now(&self, state: u64) -> CycleStatus {
        let ns = |d: Duration| crom_shm::ns_of(d);
        CycleStatus {
            period_ns: ns(self.schedule.period),
            deadline_ns: ns(self.watched_deadline()),
            cycle: self.number,
            steps: self.report.steps,
            held: self.report.held,
            deadline_misses: self.report.deadline_misses,
            skipped: self.report.skipped,
            last_step_ns: ns(self.last_step),
            max_step_ns: ns(self.report.max_step),
            last_late_ns: ns(self.last_late),
            max_late_ns: ns(self.report.max_late),
            updated_mono_ns: crom_shm::monotonic_now_ns(),
            state,
            rt_priority: self.report.realtime.and_then(|p| u64::try_from(p).ok()).unwrap_or(0),
            lifecycle: self.state as u64,
            lock_waits: self.locks.0,
            lock_max_wait_ns: self.locks.1,
            lock_max_hold_ns: self.locks.2,
            allocations: self.report.allocations,
            watched: u64::from(crom_shm::watch::watched()),
            lost: self.lost,
            busy: self.busy,
            withheld: self.report.withheld,
            late_cause: self.late_cause.0,
            late_cause_ns: self.late_cause.1,
            console_lost: crate::console::lost(),
            // The processor the cycles are tied to, plus one (D-134).
            cpu: self
                .rt
                .as_ref()
                .and_then(|rt| rt.cpu())
                .or_else(|| self.pinned.as_ref().and_then(rt::Kept::cpu))
                .map_or(0, |cpu| cpu as u64 + 1),
        }
    }

    // What the ports do between cycles, once per wait, whatever clock the cycles go by: take
    // what the discoverer prepared for them (a swap: no system call, nothing allocated,
    // D-170), say what their steps refused, and look at what a step does not. Nothing in it
    // grows with the domain. Whether it was done now.
    fn between_cycles<P: Ports + ?Sized>(&mut self, ports: &mut P) -> bool {
        if self.idled {
            return false;
        }
        self.idled = true;
        self.watch_daemon();
        let (mut lost, mut busy) = (0u64, 0u64);
        ports.each(&mut |port| {
            port.between_cycles();
            lost = lost.saturating_add(port.port_lost());
            busy = busy.saturating_add(port.port_busy());
        });
        (self.lost, self.busy) = (lost, busy);
        true
    }

    // A real-time cycle whose daemon was not there yet leaves looking for it to the discoverer
    // of its process (D-187). If the discoverer cannot be joined it looks itself, as before.
    fn look_for_beat_elsewhere(&mut self) {
        let (Some((base, beat)), None, None) = (&self.daemon.beat, &self.daemon.view, &self.daemon.looker) else {
            return;
        };
        let looker = Arc::new(BeatLooker {
            path: beat.clone(),
            view: crom_shm::exchange::Published::new(None, None),
            tried: std::sync::Mutex::new(None),
        });
        let job: Arc<dyn crom_shm::discoverer::Job> = looker.clone();
        if let Ok(domain) = crom_shm::discoverer::join(base, &job) {
            self.daemon.looker = Some((looker, domain));
        }
    }

    // Whether the daemon of the domain is still there (Aud-9): its beat in shared memory,
    // read without a system call. Said when it goes (after the schedule's time) and when it
    // comes back; a reaction other than a warning acts as on a stale input.
    fn watch_daemon(&mut self) {
        let Some((_, beat)) = &self.daemon.beat else { return };
        if self.daemon.view.is_none() {
            if let Some((looker, _)) = &self.daemon.looker {
                // Of a real-time cycle: what the discoverer found, if it found it (a load).
                self.daemon.view = looker.view.read(Clone::clone);
                if self.daemon.view.is_none() {
                    return;
                }
            } else {
                // Opening is a system call: tried at most every few seconds, until it is there.
                if self.daemon.tried.is_some_and(|at| at.elapsed() < DAEMON_LOOK_EVERY) {
                    return;
                }
                self.daemon.tried = Some(Instant::now());
                self.daemon.view = crom_shm::lifeline::WatchView::open_at(beat).map(Arc::new);
            }
        }
        let Some(view) = &self.daemon.view else { return };
        let (miss, after) = self.schedule.daemon_lost;
        if view.fresh() {
            if self.daemon.said_lost {
                self.say(Kind::Reaction, crate::log::Level::Info, "the daemon of the domain is back");
            }
            self.daemon.seen = true;
            self.daemon.silent_since = None;
            self.daemon.said_lost = false;
            return;
        }
        if !self.daemon.seen {
            return;
        }
        let since = *self.daemon.silent_since.get_or_insert_with(Instant::now);
        if self.daemon.said_lost || since.elapsed() < after {
            return;
        }
        self.daemon.said_lost = true;
        let cause = line(format_args!(
            "the daemon of the domain is gone for {}: no modes, restarts or network until it is back",
            crom_core::units::DurationText(after)
        ));
        if miss == Miss::Warn {
            self.say(Kind::Reaction, crate::log::Level::Warn, cause.as_str());
        } else if self.state == State::Active && self.reaction.is_none() {
            self.react(miss, cause.as_str(), Stop::DaemonLost);
        }
    }

    // When a schedule starts afresh: at the next instant of its grid (D-179), that of the run
    // with its offset, or in an order its place in the period of the machine (its monotonic
    // clock, shared by its processes: D-49 (2)). Before its first cycle, an instant of its
    // grid reached less than half a period ago is taken: the thread of an activity comes a
    // little after the origin of its run; one later starts at the next instant.
    // Never for a stage: it begins with the cycle that drives it, which keeps the grid.
    fn grid_start(&self) -> Instant {
        let (origin, offset) = match (&self.planned, self.run_origin) {
            (Some(crate::schedule::Entry::Order { offset, .. }), _) => (0, *offset),
            (_, Some(origin)) => (self.mono_ns(origin), self.schedule.offset),
            (_, None) => return Instant::now() + self.schedule.offset,
        };
        let period = match &self.planned {
            Some(crate::schedule::Entry::Order { period, .. }) => *period,
            _ => self.schedule.period,
        };
        let now = Instant::now();
        let (next, since) = crate::schedule::on_grid(self.mono_ns(now), origin, period, offset);
        // The first cycle of a run at the origin of that run counts from it, even if it came a
        // little late; in an order the grid is the machine's, and a process that comes after
        // its place waits for its place in the next period instead of running late (16.18).
        let ordered = matches!(&self.planned, Some(crate::schedule::Entry::Order { .. }));
        let first = self.number == 0 && self.run_origin.is_some() && !ordered;
        match since.filter(|since| first && *since < crom_shm::ns_of(period) / 2) {
            Some(since) => now.checked_sub(Duration::from_nanos(since)).unwrap_or(now),
            None => now + Duration::from_nanos(next),
        }
    }

    fn fresh_start(&self) -> Instant {
        self.grid_start()
    }

    /// The instant the periodic activities of its run count their periods from (D-179):
    /// set by the run before its first cycle.
    pub(crate) fn share_origin(&mut self, origin: Instant) {
        self.run_origin = Some(origin);
    }

    // The number of the period of the cycle in progress or next, in an order.
    fn period_number(&self) -> Option<u64> {
        match &self.planned {
            Some(crate::schedule::Entry::Order { period, offset, .. }) if !self.driven => {
                Some(crate::schedule::period_number(self.mono_ns(self.scheduled), *period, *offset))
            }
            _ => None,
        }
    }

    // Waits at most `left` (one slice) for the place before in the order, when this process
    // runs it, to finish this period: then this cycle starts at once (relay, D-49 (2)).
    // `None` when there is no such place: no wait was made.
    fn relay_arrived(&mut self, left: Duration) -> Option<bool> {
        let period = self.period_number()?;
        let before = self.relays.as_ref().and_then(crate::schedule::Relays::before_here).is_some();
        if before != self.relayed {
            // Said when it changes, before the step: the one before came or went.
            self.relayed = before;
            if let Some(planned) = &self.planned {
                let role = planned.describe();
                self.set_role(&if before { format!("{role}, relayed") } else { role });
            }
        }
        let before = self.relays.as_ref().and_then(crate::schedule::Relays::before_here)?;
        Some(before.relay.wait(period, left.min(SLEEP_SLICE)))
    }

    /// What the schedule of the system says of these cycles, if anything (D-49 (2)).
    pub fn planned(&self) -> Option<&crate::schedule::Entry> {
        self.planned.as_ref()
    }

    /// Waits until the next cycle has to start and takes the picture of the inputs.
    ///
    /// On [`Begin::Step`] the ports show that picture until [`Cycle::end`]. On an error
    /// (from looking at an input) the cycle did not start and the run is not over: the
    /// caller decides.
    pub fn begin<P: Ports + ?Sized>(&mut self, ports: &mut P) -> Result<Begin, Error> {
        // Its own work is the core's, also inside the real-time step of a whole (a stage).
        let _core = CoreWork::start();
        self.counted_in_thread();
        if let Some(failed) = self.failed.take() {
            return Err(failed);
        }
        if let Some(index) = self.described {
            // Describing the program: no cycle runs (see `crom::describe`).
            crate::describe::started(index);
            crate::describe::wait();
        }
        if self.step.is_some() {
            // A step that was never closed is closed here, so that its cycle counts.
            self.end(ports);
        }
        if let Some(stop) = self.over {
            return Ok(Begin::Stop(stop));
        }
        // A closed system runs only what was checked: its contract too (D-167, SAFE-01).
        if !self.sealed_checked && !self.driver {
            self.sealed_checked = true;
            if let Some(domain) = self.audit.clone() {
                let mut ages = Vec::new();
                ports.each(&mut |port| {
                    if port.port_kind() == "input" {
                        ages.push((port.port_topic().to_string(), port.port_max_age()));
                    }
                });
                crate::sealed::check_contract(&domain, &self.contract, self.rates.is_some(), &ages)?;
            }
        }
        if let Some(clock) = self.clock.as_ref().filter(|_| !self.driven) {
            announce_time_source(clock.state().source, &self.label, &self.teller);
        }
        // Watched from its first cycle on, with its name and its page of status (D-104).
        if self.watched.is_none() && !self.driven {
            let deadline = self.watched_deadline();
            let after = crate::watch::threshold(self.schedule.stuck_after, deadline);
            self.watched = Some(crate::watch::watch(
                &self.label,
                after,
                deadline,
                self.schedule.stuck,
                self.status.clone(),
                self.teller.clone(),
            )?);
        }
        if self.number == 0 && !self.driven {
            // Real time belongs to the thread that runs the cycles: this one, as its contract
            // says (D-167).
            let executor = self.contract.executor.clone();
            if let (None, Some(priority)) = (&self.rt, executor.priority) {
                // Declaring real time declares rigor, whether the system grants it or not:
                // the ports take all their memory now, before the regime starts.
                let mut failure = None;
                ports.each(&mut |port| {
                    if let Err(e) = port.prepare_realtime() {
                        failure.get_or_insert(e);
                    }
                });
                if let Some(e) = failure {
                    return Err(e);
                }
                // From now on it opens no file: the discoverer looks for the beat (D-187).
                self.look_for_beat_elsewhere();
                match RealTime::enter(priority, executor.cpus.first().copied()) {
                    Ok(entered) => {
                        self.report.realtime = Some(entered.priority());
                        self.rt = Some(rt::Kept::realtime(entered));
                        // What a late cycle says of its cause is measured from here (D-184).
                        self.sched = crom_shm::rt::ThreadSched::open().and_then(|s| s.read().map(|base| (s, base)));
                    }
                    Err(e) if executor.policy == crate::contract::Policy::Required => return Err(Error::Io(e)),
                    // Allowed to go on without it: the report says so.
                    Err(_) => {}
                }
            }
            // A processor asked for is kept with or without real time; one that cannot be
            // had is an error, as anything else asked for that cannot be done.
            if let (None, None, Some(cpu)) = (&self.rt, &self.pinned, executor.cpus.first().copied()) {
                self.pinned = Some(rt::Kept::pinned(rt::Pinned::enter(cpu).map_err(Error::Io)?));
            }
            // The first cycle starts when it is asked for, not when the object was made: on
            // the grid of its run, or in an order at its place in the period of the machine.
            self.scheduled = self.fresh_start();
        }
        // A transition that was handed out and never answered counts as refused.
        if self.awaiting.is_some() {
            self.transition_done(false);
        }
        loop {
            if shutdown::requested() && !self.driven {
                return Ok(self.finish(Stop::Shutdown));
            }
            if self.together.as_ref().is_some_and(|t| t.load(Ordering::SeqCst)) {
                // The component shut down ends them all for that reason, not for each other.
                let finalized = self.life.as_ref().is_some_and(|life| life.state() == State::Finalized);
                return Ok(self.finish(if finalized { Stop::Finalized } else { Stop::Together }));
            }
            // The life cycle first: what is still to do to reach the starting state, then
            // what was asked from outside. Cycles besides the main one only look at where
            // the main one took the component.
            if self.follows {
                let now = self.life.as_ref().map(|life| life.state());
                if let Some(now) = now.filter(|now| *now != self.state) {
                    self.state = now;
                    // Starting to work: the schedule starts now, with nothing owed.
                    self.scheduled = if self.driven { self.scheduled } else { self.fresh_start() };
                    self.restarted = !self.driven;
                    self.idled = false;
                    self.publish(CYCLE_RUNNING);
                }
                // Its reaction is made by the cycle that drives the life cycle (D-174).
                if let (Some(reaction), Some(life)) = (self.reaction.take(), self.life.as_ref()) {
                    life.post_reaction(reaction);
                }
                // Whoever asks these cycles for a transition is told at once that it is
                // not theirs to make: the life cycle is asked of the component.
                if let Some((seq, _)) = self.status.as_ref().and_then(|status| status.take()) {
                    self.answer(Asker::Mailbox(seq), TRANSITION_INVALID);
                }
            } else if let Some(transition) = {
                // This thread makes its transitions and does its quiet work (D-180).
                self.works_here();
                self.next_transition()
            } {
                return Ok(Begin::Transition(transition));
            } else {
                self.quiet_work();
                if let Some(failed) = self.failed.take() {
                    return Err(failed);
                }
            }
            self.serve_parameters();
            if self.state == State::Finalized {
                return Ok(if self.driven { Begin::Stop(Stop::Finalized) } else { self.finish(Stop::Finalized) });
            }
            // The whole of a chain of a run begins when one of its components is at work (D-183).
            if !self.begins_with.is_empty() && self.begins_with.iter().any(|(life, start)| reached(life, *start)) {
                self.begins_with.clear();
                self.scheduled = self.fresh_start();
            }
            if self.state != State::Active || !self.begins_with.is_empty() {
                if self.driven {
                    // A stage that is not active sits this cycle out, and owes nothing
                    // when it comes back: no cycle of its own, no trigger that waited.
                    self.pace = None;
                    self.pending = false;
                    self.last_turn = None;
                    self.last_data_turn = None;
                    return Ok(Begin::Rest);
                }
                // Nothing runs; requests are looked at often, and the schedule starts
                // afresh when the component is activated.
                // In lockstep, the source of time is told that no cycle of ours is due.
                if self.between_cycles(ports) {
                    continue;
                }
                match self.lockstep_clock() {
                    Some((clock, state)) => {
                        self.acknowledge(state.sequence(), i64::MAX);
                        clock.wait_change(&state, self.schedule.period.min(SLEEP_SLICE))?;
                    }
                    None => std::thread::sleep(self.schedule.period.min(SLEEP_SLICE)),
                }
                self.scheduled = self.fresh_start();
                self.logical = None;
                // The ports are attended in every wait while inactive: what piles up (a
                // backlog of transforms, writers that came) is not left for the first step.
                self.idled = false;
                continue;
            }
            // A stage with a rate of its own only runs in the cycles of its sequence
            // that are its own.
            self.ask_rates()?;
            if self.driven && !self.turn() {
                return Ok(Begin::Rest);
            }
            // A simulator or a recording drives the clock: the cycles are its instants,
            // as many per second of that time as the schedule says, none while it stands
            // still. A stage of another cycle starts when that one says.
            let driven = self.clock.as_ref().filter(|_| !self.driven).map(Clock::state);
            if let (Some(state), Some(clock)) = (driven.filter(|s| s.source != ClockSource::System), self.clock.clone())
            {
                let mono = crom_shm::monotonic_now_ns();
                let now = state.at(mono);
                // The first cycle, or the first after time was reset, starts at once.
                let next = match self.logical {
                    Some((next, epoch)) if epoch == state.epoch => next,
                    _ => now,
                };
                self.logical = Some((next, state.epoch));
                if self.between_cycles(ports) {
                    continue;
                }
                if state.lockstep {
                    // The source of time is told when our next cycle is due, and the
                    // cycle that is due waits for its turn: one at a time, in an order
                    // that is always the same.
                    let turn = self.acknowledge(state.sequence(), next);
                    if now >= next && turn == Some(state.turn) {
                        self.scheduled = Instant::now();
                        match self.enter_step() {
                            Entry::Entered => break,
                            Entry::Barrier => return Ok(self.withheld()),
                            Entry::Inactive => continue,
                        }
                    }
                    clock.wait_change(&state, SLEEP_SLICE)?;
                    continue;
                }
                if now >= next {
                    // Its deadline counts from here: computing is measured on the wall.
                    self.scheduled = Instant::now();
                    match self.enter_step() {
                        Entry::Entered => break,
                        Entry::Barrier => return Ok(self.withheld()),
                        Entry::Inactive => continue,
                    }
                }
                clock.sleep_until(Time::from_nanoseconds(next), SLEEP_SLICE)?;
                continue;
            }
            if self.logical.take().is_some() {
                // The clock is the system's again: the schedule starts afresh.
                self.scheduled = self.fresh_start();
            }
            if self.between_cycles(ports) {
                continue;
            }
            // Started afresh (activated): from now, the ports attended, so that what they did
            // does not make the first cycle late.
            if std::mem::take(&mut self.restarted) {
                self.scheduled = self.fresh_start();
            }
            let left = self.scheduled.saturating_duration_since(Instant::now());
            // Run on the data of an input (D-49 (2)): as soon as it has some; with none in a
            // period, at the period anyway, and the input is stale as always.
            // With a least gap (`at_most`), data that comes sooner waits for it: a start already
            // set for the data that came is waited for by the clock.
            // A stage leaves it to the cycle that keeps its place (`take_place`).
            let gap_kept = self.on_data_pending || self.driven;
            if let Some(crate::schedule::Entry::On { topic, at_most, .. }) = self.planned.as_ref().filter(|_| !gap_kept)
            {
                let mut came = None;
                let wait = left.min(SLEEP_SLICE);
                ports.each(&mut |port| {
                    if came.is_none() && port.port_topic() == topic {
                        came = port.wait_data(wait);
                    }
                });
                match came {
                    Some(true) => {
                        let now = Instant::now();
                        let start = match (self.on_data_start, at_most) {
                            (Some(last), Some(gap)) => (last + *gap).max(now),
                            _ => now,
                        };
                        self.on_data_start = Some(start);
                        self.on_data_pending = start > now;
                        self.scheduled = start;
                    }
                    Some(false) if !left.is_zero() => continue,
                    // Not a port of these cycles: by the clock, as without it.
                    _ => {}
                }
            }
            let left = self.scheduled.saturating_duration_since(Instant::now());
            let relay = if left.is_zero() { None } else { self.relay_arrived(left) };
            if left.is_zero() || relay == Some(true) {
                match self.enter_step() {
                    Entry::Entered => break,
                    Entry::Barrier => return Ok(self.withheld()),
                    Entry::Inactive => continue,
                }
            }
            // The wait for the relay was the sleep. Until the instant it is due, an absolute
            // time: being preempted before sleeping adds nothing to the wake-up (Aud-2).
            if relay.is_none() {
                // Data on a topic of a trigger by data wakes it: a cycle for the stages that
                // listen, its next instant where it was (D-156).
                if let Some(data) = self.data.clone() {
                    // A port moved to another topic (`crom remap`): back to the sequence, which
                    // tells the watch the topics of its stages now.
                    let moves = crate::control::moved();
                    if moves != self.moves_seen {
                        self.moves_seen = moves;
                        return Ok(Begin::Rest);
                    }
                    let mut until = Instant::now() + left.min(SLEEP_SLICE);
                    // A stage that waits for its `at_most` is due before: woken for it then.
                    let waited = self.wake_for_waited.map(|at| {
                        let ahead = at.saturating_sub(i64::try_from(crom_shm::monotonic_now_ns()).unwrap_or(i64::MAX));
                        Instant::now() + Duration::from_nanos(u64::try_from(ahead).unwrap_or(0))
                    });
                    if let Some(at) = waited {
                        until = until.min(at);
                    }
                    let came = data.lock().unwrap_or_else(|e| e.into_inner()).wait(until);
                    if came || waited.is_some_and(|at| Instant::now() >= at) {
                        self.wake_for_waited = None;
                        self.by_data = true;
                        self.data_started = Instant::now();
                        match self.enter_step() {
                            Entry::Entered => break,
                            Entry::Barrier => {
                                self.by_data = false;
                                return Ok(self.withheld());
                            }
                            Entry::Inactive => {
                                self.by_data = false;
                                continue;
                            }
                        }
                    }
                    // A writer came (a new client of a server): back to the sequence, which
                    // attends the ports of its stages between cycles (D-173).
                    if data.lock().unwrap_or_else(|e| e.into_inner()).writers_came() {
                        return Ok(Begin::Rest);
                    }
                    continue;
                }
                let (base, base_mono) = self.clock_base;
                let due = base_mono + self.scheduled.saturating_duration_since(base);
                let slice = crom_shm::rt::monotonic_now() + SLEEP_SLICE;
                crom_shm::rt::sleep_until(due.min(slice));
            }
        }
        self.idled = false;
        self.on_data_pending = false;
        self.number += 1;
        let started = Instant::now();
        // Watched from the start of the cycle, before its inputs are taken: a wait while
        // taking them is watched too (RT-08).
        if let Some(watched) = &self.watched {
            watched.enter();
        }
        let late = started.saturating_duration_since(self.scheduled);
        self.last_late = late;
        self.report.max_late = self.report.max_late.max(late);
        // Whether the time started again since the last step: its epoch moved (D-101).
        let epoch = self.clock.as_ref().map(|c| c.state().epoch);
        let time_reset = self.step_epoch.is_some_and(|before| Some(before) != epoch);
        self.step_epoch = epoch;
        if time_reset {
            self.teller.keep(
                Kind::TimeReset,
                crate::log::Level::Warn,
                &self.label,
                "the time of the domain started again",
            );
        }
        // Whether the system reached another mode since the last step (D-121): one load. Data
        // that went stale during the change does not count against the new mode.
        let mode = self.daemon_bell.as_ref().map(|b| b.epoch().mode());
        let mode_changed = self.step_mode.is_some_and(|before| Some(before) != mode);
        if self.stale_mode != mode {
            self.stale_run = 0;
            self.stale_mode = mode;
        }
        let tick = Tick {
            cycle: self.number,
            now: self.clock.as_ref().map_or_else(|| Time::from_nanoseconds(now_ns()), Clock::now),
            late,
            time_reset,
            mode_changed,
            deadline_misses: self.report.deadline_misses,
            skipped: self.report.skipped,
        };

        // The picture of the inputs, and whether their contracts hold.
        let mut state = PortState::Ready;
        let mut failure = None;
        // Which input is stale, only when a reaction is about to say it.
        let mut stale: Option<Line> = None;
        let name_stale = self.schedule.stale.is_some_and(|(_, after)| self.stale_run.saturating_add(1) >= after);
        {
            // Every port sees the same request from outside, if one comes meanwhile.
            let _frozen = crate::control::Frozen::begin();
            ports.each(&mut |port| match port.begin_cycle(tick.now) {
                Ok(s) => {
                    // Too old, or never written: either way, the input that holds the cycle.
                    if name_stale && s != PortState::Ready && stale.is_none() {
                        stale = Some(line(format_args!("{}", port.port_topic())));
                    }
                    state = state.max(s)
                }
                Err(e) => {
                    failure.get_or_insert(e);
                }
            });
        }
        if let Some(e) = failure {
            ports.each(&mut |port| port.end_cycle());
            self.unwatch();
            self.leave_step();
            self.advance(CYCLE_HELD);
            return Err(e);
        }
        if state == PortState::Ready {
            self.stale_run = 0;
            // Seen by a step only once it runs: a held cycle leaves it for the next step.
            self.step_mode = mode;
            // A wait of before this step is not of it.
            drop(crate::guarded::take_wait());
            self.step = Some(Instant::now());
            STEPS.with(|steps| steps.set(steps.get() + 1));
            self.suffer_faults();
            // What the step allocates from here on is counted (Aud-4): real-time steps only.
            if self.contract.executor.policy != crate::contract::Policy::Off {
                REALTIME_STEPS.with(|steps| steps.set(steps.get() + 1));
                crom_shm::watch::enter();
                self.alloc_mark = Some(crom_shm::watch::seen());
            }
            return Ok(Begin::Step(tick));
        }
        ports.each(&mut |port| port.end_cycle());
        self.unwatch();
        self.leave_step();
        self.report.held += 1;
        self.stale_run = self.stale_run.saturating_add(1);
        if let Some((miss, after)) = self.schedule.stale {
            let what = stale.as_ref().map_or("an input", Line::as_str);
            if miss == Miss::Warn {
                // Said once a run gets that long, and at most every WARN_EVERY.
                let now = Instant::now();
                let due = self.stale_warned.map_or(true, |last| now.saturating_duration_since(last) >= WARN_EVERY);
                if self.stale_run == after && due {
                    self.stale_warned = Some(now);
                    let text = line(format_args!(
                        "stale {what}: {after} cycle(s) in a row without fresh data (said at most every {} s)",
                        WARN_EVERY.as_secs()
                    ));
                    self.say(Kind::Late, crate::log::Level::Warn, text.as_str());
                }
            } else if self.stale_run >= after && self.state == State::Active && self.reaction.is_none() {
                let cause = line(format_args!("stale {what}: {} cycle(s) in a row without fresh data", self.stale_run));
                self.react(miss, cause.as_str(), Stop::Stale);
            }
        }
        if let Some(trace) = &self.trace {
            let now = self.mono_ns(started);
            trace.record(crom_shm::SPAN_HELD, now, now, self.mono_ns(self.scheduled));
        }
        self.advance(CYCLE_HELD);
        Ok(Begin::Held(tick))
    }

    /// The thread that calls this one makes the transitions of its group and does its quiet
    /// work (D-180), if these cycles lead its life cycle.
    pub(crate) fn works_here(&self) {
        if let Some(life) = self.life.as_ref().filter(|_| !self.follows) {
            life.works_here();
        }
    }

    // Does what was left for a moment with no step of the group in progress (D-147), and
    // tells the transitions it made as if they had been asked of these cycles.
    fn quiet_work(&mut self) {
        let Some(life) = self.life.clone() else { return };
        // Shut down meanwhile: nothing is done over it. What is left goes with these cycles.
        if self.state == State::Finalized {
            return;
        }
        while let Some(work) = life.take_work() {
            self.hold();
            let (result, made) = life.do_work(work);
            for (transition, before, after) in made {
                self.made(transition, before, after);
            }
            if let Err(reason) = result {
                let reason = format!("its work between cycles failed: {reason}");
                self.say(Kind::Lifecycle, crate::log::Level::Error, &reason);
                self.fail(reason);
            }
            self.publish(CYCLE_RUNNING);
            self.release();
            if self.failed.is_some() || self.state == State::Finalized {
                return;
            }
        }
    }

    // The component went from `before` to `after`: told, and the cycles go on from there.
    fn made(&mut self, transition: Transition, before: State, after: State) {
        if let Some(lifecycle) = &mut self.lifecycle {
            let now = self.clock.as_ref().map_or_else(now_ns, |c| c.now().nanoseconds());
            lifecycle.event(transition, before, after, now);
        }
        let made = line(format_args!("{}: {} -> {}", transition.name(), before.name(), after.name()));
        self.teller.keep(Kind::Lifecycle, crate::log::Level::Info, &self.label, made.as_str());
        self.state = after;
        self.health_changed();
        // Working again: what took it out is over, and the misses before do not count.
        if after == State::Active {
            self.misses = 0;
            self.stale_run = 0;
            if let Some(status) = &self.status {
                status.set_cause("");
            }
        }
        // Starting to work: the schedule starts now, with nothing owed. A stage keeps the
        // instant of its sequence: what the transition took is late in this cycle.
        if !self.driven {
            self.scheduled = self.fresh_start();
            self.restarted = true;
        }
        self.idled = false;
        self.pace = None;
    }

    // A reaction a cycle that follows this one's component asked for (D-174).
    fn posted_reaction(&self) -> Option<Transition> {
        self.life.as_ref().and_then(|life| life.take_reaction())
    }

    // The next transition to make, if any. One the caller has to answer is returned;
    // the others are made here.
    fn next_transition(&mut self) -> Option<Transition> {
        if let Some(back) = self.rollback.take() {
            self.awaiting = Some((Asker::Rollback, back, self.state));
            let _ = crate::group::take_failed();
            if self.schedule.managed {
                self.hold();
                return Some(back);
            }
            self.awaiting = None;
        }
        loop {
            let (request, transition) = if let Some(first) = self.startup.iter_mut().find_map(Option::take) {
                (Asker::Startup, first)
            } else if let Some(reaction) = self.reaction.take().or_else(|| self.posted_reaction()) {
                (Asker::Reaction, reaction)
            } else if let Some((seq, code)) = self.status.as_ref().and_then(|status| status.take()) {
                let Some(transition) = Transition::from_code(code) else {
                    self.answer(Asker::Mailbox(seq), TRANSITION_UNKNOWN);
                    continue;
                };
                self.asked = Some(transition);
                (Asker::Mailbox(seq), transition)
            } else {
                // While it works, a look now and then is enough; at rest, every time.
                let (state, often) = (self.state, self.state != State::Active);
                let (ticket, transition) = self.lifecycle.as_mut()?.poll(state, often)?;
                let Some(transition) = transition else {
                    self.answer(Asker::Service(ticket), TRANSITION_UNKNOWN);
                    continue;
                };
                self.asked = Some(transition);
                (Asker::Service(ticket), transition)
            };
            let Some(target) = transition.from(self.state) else {
                self.answer(request, TRANSITION_INVALID);
                continue;
            };
            // A fault declared to refuse it, when asked from outside (D-106): refused before
            // any code of the component runs for it.
            let outside = matches!(request, Asker::Mailbox(_) | Asker::Service(_));
            if outside && self.faults.as_ref().is_some_and(|f| f.refuses(self.component(), transition)) {
                self.answer(request, TRANSITION_FAILED);
                continue;
            }
            self.awaiting = Some((request, transition, target));
            // A failure said before its code is asked is not this transition's.
            let _ = crate::group::take_failed();
            // No step of the group runs while a transition is made (D-87).
            self.hold();
            // Going down, the followers first: once no step of the group is in progress.
            if crate::group::goes_down(transition) {
                if let Some(life) = self.life.as_ref().filter(|life| life.has_members()) {
                    life.down(transition, &self.label);
                }
            }
            if self.schedule.managed {
                return Some(transition);
            }
            self.transition_done(true);
        }
    }

    // Answers what was asked about the parameters of the component and applies the
    // changes asked for: between cycles, so that a step sees one value from start to end.
    fn serve_parameters(&mut self) {
        // Only the main cycle of a component has them: its own and, if it leads a life cycle,
        // those of its followers that have no main cycle.
        let Some(params) = self.params.as_ref() else { return };
        let now = Instant::now();
        if self.state == State::Active && self.params_served.is_some_and(|last| now.duration_since(last) < SERVE_PERIOD)
        {
            return;
        }
        self.params_served = Some(now);
        // A change waits for no step of the group to be in progress: a step sees one value
        // from start to end, whichever cycle of the component it belongs to (D-87).
        match &self.life {
            Some(life) => {
                params.poll_quiet(&mut |apply| life.quiet(&self.label, apply));
                // Whoever leads a life cycle serves those of its followers that have no main
                // cycle to do it: a component whose cycles are all stages of chains.
                if !self.follows {
                    life.each_follower_without_main_cycle(&mut |theirs| {
                        theirs.poll_quiet(&mut |apply| life.quiet(&self.label, apply));
                    });
                }
            }
            None => params.poll(),
        }
    }

    fn answer(&mut self, request: Asker, result: u64) {
        self.audit_answer(&request, result);
        match request {
            Asker::Startup | Asker::Rollback | Asker::Reaction => {}
            Asker::Mailbox(seq) => {
                if let Some(status) = &self.status {
                    status.complete(seq, result);
                }
            }
            Asker::Service(ticket) => {
                if let Some(lifecycle) = &mut self.lifecycle {
                    lifecycle.changed(ticket, result == TRANSITION_OK);
                }
            }
        }
    }

    // Writes who asked from outside for a transition, and how it went (D-140): the process
    // that holds the mailbox of the page, or the client of the service of ROS 2.
    fn audit_answer(&mut self, request: &Asker, result: u64) {
        let asked = self.asked.take();
        let Some(domain) = &self.audit else { return };
        let pid = match request {
            Asker::Mailbox(_) => self.status.as_ref().map_or(0, |s| s.requester()),
            Asker::Service(ticket) => (ticket.parts().0 >> 32) as u32,
            Asker::Startup | Asker::Rollback | Asker::Reaction => return,
        };
        let asked = asked.map_or("an unknown transition", Transition::name);
        let outcome = match result {
            TRANSITION_OK => "made".to_string(),
            TRANSITION_INVALID => format!("refused: not from {}", self.state.name()),
            TRANSITION_UNKNOWN => "refused: not a transition".to_string(),
            TRANSITION_ERROR => "refused: its code failed".to_string(),
            _ => "refused: its code said no".to_string(),
        };
        crate::audit::note_for(domain, "transition", &self.label, asked, &outcome, &crate::audit::process(pid), None);
    }

    // Its number in the description of the program, when it is asked for.
    pub(crate) fn described(&self) -> Option<usize> {
        self.described
    }

    /// Says what these cycles are in their process, for `crom ps`: `chain rt`, `drives the
    /// life cycle`.
    pub(crate) fn set_role(&self, role: &str) {
        if let Some(status) = self.status.as_ref().or(self.place_page.as_ref()) {
            status.set_role(role);
        }
    }

    // It keeps the place of `stage`, the activity it runs alone, in an order of the schedule of
    // the system (D-49 (2)): its cycles start there and relay, and the stage follows them.
    fn take_place(&mut self, stage: &mut Cycle) {
        self.planned.clone_from(&stage.planned);
        self.relays = stage.relays.take();
        self.place_page.clone_from(&stage.status);
    }

    // Keeps the first failure of code for a transition: the next `begin` gives it.
    fn fail(&mut self, reason: String) {
        if self.failed.is_none() {
            self.failed = Some(Error::Cycle { name: self.label.clone(), reason });
        }
    }

    /// Accepts or refuses the transition [`Cycle::begin`] handed out. Accepted, the
    /// component is in its new state; refused, it stays where it was, and whoever asked
    /// for the transition is told. If its code failed instead (an error, a panic,
    /// [`fail_transition`]), it is not made: the next `begin` hands out
    /// [`Transition::Error`], the error processing of ROS 2, and the one after gives the
    /// failure: the run ends with it.
    ///
    /// [`fail_transition`]: crate::fail_transition
    pub fn transition_done(&mut self, accepted: bool) {
        self.finish_transition(accepted);
        // Made or refused, the steps of the group go on.
        self.release();
    }

    // The component of these cycles: its full name, without the name of an activity.
    fn component(&self) -> &str {
        crom_core::names::Activity::component_of(&self.label)
    }

    // What the faults declared for the component do to the step about to run (D-106): it
    // takes longer, it never ends, or the process dies. Inside the step, as if its code did.
    fn suffer_faults(&mut self) {
        let Some(faults) = self.faults.clone() else { return };
        match faults.step(self.component()) {
            Some(crate::faults::Kind::Slow(more)) => {
                let start = crom_shm::monotonic_now_ns();
                std::thread::sleep(more);
                if let Some(trace) = &self.trace {
                    trace.record(trace.name_id("fault:slow"), start, crom_shm::monotonic_now_ns(), 0);
                }
            }
            Some(crate::faults::Kind::Stall) => {
                if let Some(trace) = &self.trace {
                    let now = crom_shm::monotonic_now_ns();
                    trace.record(trace.name_id("fault:stall"), now, now, 0);
                }
                // Never ends: what watches the steps sees it stuck (D-104).
                loop {
                    std::thread::sleep(Duration::from_secs(3600));
                }
            }
            Some(crate::faults::Kind::Kill) => {
                let _ = crom_shm::shutdown::ask(std::process::id(), true);
                // SIGKILL is not instant: nothing more of this step runs meanwhile.
                loop {
                    std::thread::sleep(Duration::from_secs(1));
                }
            }
            _ => {}
        }
    }

    fn finish_transition(&mut self, mut accepted: bool) {
        let Some((request, transition, mut target)) = self.awaiting.take() else { return };
        // Its code failed, said in this thread (an error, a panic, `crom_transition_fail`).
        let mut failure = crate::group::take_failed().map(|reason| {
            accepted = false;
            format!("its code for {} failed: {reason}", transition.name())
        });
        if matches!(request, Asker::Rollback) {
            // Undoing what the group refused: code that fails then ends the run.
            if let Some(reason) = failure {
                self.say(Kind::Lifecycle, crate::log::Level::Error, &reason);
                self.fail(reason);
            }
            return;
        }
        let group = self.life.as_ref().filter(|life| !self.follows && life.has_members()).cloned();
        if let Some(life) = group {
            if crate::group::goes_down(transition) {
                // The followers already went down: the group does not stay half way.
                if !accepted && failure.is_none() {
                    self.say(
                        Kind::Lifecycle,
                        crate::log::Level::Error,
                        &format!("refused to {}; the group made it all the same", transition.name()),
                    );
                }
                accepted |= failure.is_none();
            } else if accepted {
                if let Err(refused) = life.up(transition) {
                    accepted = false;
                    if !life.has_failure() {
                        self.say(
                            Kind::Lifecycle,
                            crate::log::Level::Error,
                            &format!("{refused} refused to {}: nobody made it", transition.name()),
                        );
                        self.rollback = crate::group::undo(transition);
                    }
                }
            }
        }
        // A follower's code that failed is the group's failure, as the leader's own.
        if let Some(reason) = self.life.as_ref().filter(|_| !self.follows).and_then(|life| life.take_failure()) {
            failure.get_or_insert(reason);
        }
        // The error processing of ROS 2: recovered, unconfigured; not, finalized for good.
        if transition == Transition::Error {
            if !accepted || failure.is_some() {
                accepted = true;
                target = State::Finalized;
                if let Some(life) = &self.life {
                    life.break_for(&format!("its error processing did not recover it from {}", self.state.name()));
                }
            }
            if let Some(reason) = failure.take() {
                self.say(Kind::Lifecycle, crate::log::Level::Error, &reason);
            }
            // The failure that started it ends the run, recovered or not (D-91).
            if let Some(reason) = self.erring.take() {
                self.fail(reason);
            }
        }
        let errored = failure.is_some();
        if let Some(reason) = failure {
            // Code that failed: not a refusal but a fault, and the error processing follows.
            self.say(Kind::Lifecycle, crate::log::Level::Error, &reason);
            if let Some(status) = &self.status {
                status.set_cause(line(format_args!("error: {reason}")).as_str());
            }
            self.health_changed();
            self.erring.get_or_insert(reason);
            self.reaction = Some(Transition::Error);
            self.startup = [None, None];
            accepted = false;
        }
        if accepted {
            // Going active, the barrier is lifted first: no cycle is withheld by its activation.
            if target == State::Active {
                self.release();
            }
            if let Some(life) = self.life.as_ref().filter(|_| !self.follows) {
                life.store(target);
            }
            self.made(transition, self.state, target);
        } else if !errored {
            let refused = line(format_args!("{} refused: stays {}", transition.name(), self.state.name()));
            self.teller.keep(Kind::Lifecycle, crate::log::Level::Warn, &self.label, refused.as_str());
            // What was left to reach the starting state makes no sense any more.
            self.startup = [None, None];
        }
        // At its starting state, or given up on it: the steps go by the state from now on (only
        // the cycle that drives the life cycle makes transitions).
        if let Some(life) = self.life.as_ref().filter(|_| self.startup.iter().all(Option::is_none)) {
            life.set_starting(false);
        }
        // The state first: whoever asked reads it as soon as it has the answer.
        self.publish(if self.over.is_some() { CYCLE_STOPPED } else { CYCLE_RUNNING });
        let answer = match (accepted, errored) {
            (_, true) => TRANSITION_ERROR,
            (true, false) => TRANSITION_OK,
            (false, false) => TRANSITION_FAILED,
        };
        self.answer(request, answer);
    }

    // Lets a step of the group start, if the group is active and not held out: counted in
    // until its end. Not entered because inactive: what the group is now is taken at the
    // top of the loop, which also says it in the status page.
    fn enter_step(&mut self) -> Entry {
        let Some(life) = &self.life else { return Entry::Entered };
        if self.entered {
            return Entry::Entered;
        }
        let entry = life.enter_step();
        self.entered = entry == Entry::Entered;
        if self.entered {
            self.outer_step = crate::group::step_began(life);
        }
        entry
    }

    // Counts these cycles in the thread that begins them, once.
    fn counted_in_thread(&mut self) {
        if self.runner.is_none() {
            self.runner = Some(std::thread::current().id());
            CYCLES.with(|cycles| cycles.set(cycles.get().saturating_add(1)));
        }
    }

    // A cycle given to the life cycle (a transition, a change of parameters, work in quiet):
    // counted as withheld, never as held (D-182); the schedule goes on, nothing waits.
    fn withheld(&mut self) -> Begin {
        self.idled = false;
        self.number += 1;
        let started = Instant::now();
        let late = started.saturating_duration_since(self.scheduled);
        self.last_late = late;
        // Held: no step runs, so the next one is told of a reset meanwhile.
        let tick = Tick {
            cycle: self.number,
            now: self.clock.as_ref().map_or_else(|| Time::from_nanoseconds(now_ns()), Clock::now),
            late,
            time_reset: false,
            mode_changed: false,
            deadline_misses: self.report.deadline_misses,
            skipped: self.report.skipped,
        };
        self.report.withheld += 1;
        if let Some(trace) = &self.trace {
            let now = self.mono_ns(started);
            trace.record(crom_shm::SPAN_WITHHELD, now, now, self.mono_ns(self.scheduled));
        }
        self.advance(CYCLE_WITHHELD);
        Begin::Held(tick)
    }

    // Holds the steps of the group out for a transition, if other cycles may be in one.
    fn hold(&mut self) {
        if self.holding {
            return;
        }
        if let Some(life) = &self.life {
            life.hold(&self.label);
            self.holding = true;
        }
    }

    fn release(&mut self) {
        if std::mem::take(&mut self.holding) {
            if let Some(life) = &self.life {
                life.release();
            }
        }
    }

    // The cycle ends without a step: the watch of its start lets it go.
    fn unwatch(&mut self) {
        if let Some(watched) = &self.watched {
            self.health_untold |= watched.leave();
        }
    }

    fn leave_step(&mut self) {
        if std::mem::take(&mut self.entered) {
            if let Some(life) = &self.life {
                life.leave_step();
                crate::group::step_ended(self.outer_step);
            }
        }
    }

    /// The state of the life cycle of the component.
    pub fn state(&self) -> State {
        self.state
    }

    /// Like [`Cycle::begin`], for a cycle that is one stage of the cycle in progress of
    /// `whole`: it starts now, with nothing to wait for, and its deadline counts from the
    /// moment the cycle of `whole` had to start. The picture of its inputs is taken now:
    /// it shows what the stages before it published in this same cycle.
    ///
    /// The rate, the real-time scheduling and the end of the run are those of `whole`.
    pub fn begin_within<P: Ports + ?Sized>(&mut self, whole: &Cycle, ports: &mut P) -> Result<Begin, Error> {
        self.counted_in_thread();
        if self.step.is_some() {
            self.end(ports);
        }
        if let Some(failed) = self.failed.take() {
            return Err(failed);
        }
        if self.schedule.period < whole.schedule.period {
            return Err(Error::Cycle {
                name: self.label.clone(),
                reason: format!(
                    "a stage cannot run more often than its sequence ({:?} against {:?})",
                    self.schedule.period, whole.schedule.period
                ),
            });
        }
        self.driven = true;
        // A cycle woken by data begins when it woke, not at the next instant of the clock.
        self.by_data = whole.by_data;
        // A whole relayed in an order begins before its instant (D-49 (2)): its stages with it.
        self.scheduled = if whole.by_data { whole.data_started } else { whole.scheduled.min(Instant::now()) };
        // Its lateness, in a cycle woken by data, counts from when the whole woke: not from
        // an instant of its own that nothing moves.
        if whole.by_data {
            self.data_started = whole.data_started;
        }
        // A rate of its own is kept on the time the cycles of the sequence are counted in.
        self.sequence = Some((whole.schedule.period, whole.nominal()));
        self.within = (self.schedule.period != whole.schedule.period).then(|| whole.nominal());
        // What its step is told of the cycles so far is of the whole sequence.
        let told = |tick| Tick { deadline_misses: whole.report.deadline_misses, skipped: whole.report.skipped, ..tick };
        Ok(match self.begin(ports)? {
            Begin::Step(tick) => Begin::Step(told(tick)),
            Begin::Held(tick) => Begin::Held(told(tick)),
            other => other,
        })
    }

    // The instant the cycle in progress was scheduled for, and which time it is counted
    // in: the one of the system (0) or the one a source of time drives (its epoch).
    fn nominal(&self) -> (i64, u64) {
        if self.by_data {
            // Woken by data: the instant it woke, on the time of the system (D-156).
            return (i64::try_from(self.mono_ns(self.data_started)).unwrap_or(i64::MAX), 0);
        }
        match self.logical {
            Some((instant, epoch)) => (instant, u64::from(epoch) + 1),
            None => (i64::try_from(self.mono_ns(self.scheduled)).unwrap_or(i64::MAX), 0),
        }
    }

    // Whether this stage runs in this cycle of its sequence: because its rate says so, or
    // because a trigger it listens to was raised by a stage before it (D-144). A trigger that
    // comes sooner than `least_gap` after its last cycle waits for the first cycle that is
    // not; a cycle run for a trigger moves its next one by the clock a whole period away.
    fn turn(&mut self) -> bool {
        // Decided once for each cycle of the sequence: work between cycles makes the
        // beginning of a cycle look again, and a second look must not take another turn.
        // Active again since its rates were asked: they are asked in the next cycle.
        if self.rates_owed() {
            return false;
        }
        // A cycle woken by data runs only the stages that listen to a trigger raised (D-156).
        if self.by_data && self.on.is_empty() {
            return false;
        }
        // One that runs only on data decides in every cycle too: none of its runs is by the clock.
        let decides = self.by_data || !self.schedule.clock;
        let Some(at) = self.within.or_else(|| decides.then_some(self.sequence.map_or((0, 0), |(_, n)| n))) else {
            // In every cycle of the clock: a notice that waited is taken by this run.
            self.pending = false;
            return true;
        };
        if let Some((_, runs, triggered)) = self.decided.filter(|(decided_at, ..)| *decided_at == at) {
            self.triggered = triggered;
            return runs;
        }
        let runs = self.decide(at);
        self.decided = Some((at, runs, self.triggered));
        runs
    }

    // Whether it runs in the cycle of its sequence at `nominal`, of `time`. Of a stage with
    // a rate of its own: one without runs in every cycle, and a trigger adds nothing.
    fn decide(&mut self, (nominal, time): (i64, u64)) -> bool {
        self.triggered = false;
        if self.on.is_empty() {
            return self.due((nominal, time));
        }
        let waited = std::mem::take(&mut self.pending);
        // A shared trigger (D-161) by how often it was raised since its last run; the others
        // by what was raised in this cycle.
        let rung = self.rang.iter().any(|(trigger, seen)| trigger.rung() != *seen);
        let asked = waited || rung || self.on.iter().any(|t| !t.is_shared() && t.raised());
        // By the clock first: its instants are where they were. Not in a cycle woken by data,
        // nor for one that runs only on data.
        if self.schedule.clock && !self.by_data && self.due((nominal, time)) {
            self.last_turn = Some(nominal);
            self.took_rings();
            return true;
        }
        if !asked {
            return false;
        }
        // Its last turn was in this same time: when time is reset, the clock comes first. In a
        // cycle woken by data, at_most counts the turns for data only: they come besides
        // those of the clock (D-156).
        // Without a clock every run is one for data or a trigger, in whatever cycle it comes.
        let for_data = self.by_data || !self.schedule.clock;
        let last = if for_data { self.last_data_turn } else { self.last_turn };
        if let (Some(gap), Some(last)) = (self.schedule.at_most, last) {
            if nominal.saturating_sub(last) < crom_shm::signed_ns_of(gap) {
                self.pending = true;
                self.waited_until = Some(last.saturating_add(crom_shm::signed_ns_of(gap)));
                if !waited {
                    self.mark_trigger(false);
                }
                return false;
            }
        }
        let period = crom_shm::signed_ns_of(self.schedule.period).max(1);
        self.pace = Some((nominal.saturating_add(period), time));
        self.last_turn = Some(nominal);
        if for_data {
            self.last_data_turn = Some(nominal);
        }
        self.triggered = true;
        self.mark_trigger(true);
        self.took_rings();
        true
    }

    // It runs now: what its shared triggers said until now is taken by this run.
    fn took_rings(&mut self) {
        for (trigger, seen) in &mut self.rang {
            *seen = trigger.rung();
        }
    }

    /// The triggers it raises and those it runs on, for what a run checks before it starts.
    pub(crate) fn triggers(&self) -> (&[crate::Trigger], &[crate::Trigger]) {
        (&self.raises, &self.on)
    }

    // In the trace of the stage: a cycle that runs for a trigger (`triggered`), or a trigger
    // that has to wait (`deferred`). `crom trace stats` counts them.
    fn mark_trigger(&mut self, ran: bool) {
        let Some(trace) = &self.trace else { return };
        let (triggered, deferred) =
            *self.trigger_marks.get_or_insert_with(|| (trace.name_id("triggered"), trace.name_id("deferred")));
        let now = crom_shm::monotonic_now_ns();
        trace.record(if ran { triggered } else { deferred }, now, now, 0);
    }

    /// The triggers this stage may raise in its step. For the bindings to other languages,
    /// which make the cycle of a stage themselves: see [`StageSetup::raises`].
    #[doc(hidden)]
    pub fn raises(&mut self, trigger: &crate::Trigger) {
        if !self.raises.iter().any(|t| t.same(trigger)) {
            self.raises.push(trigger.clone());
            self.contract.raises.push(trigger.name().to_string());
            self.tell_contract();
        }
    }

    /// It also runs on the data of its own inputs. See [`StageSetup::on_new_data`].
    #[doc(hidden)]
    pub fn on_new_data(&mut self) {
        self.schedule.on_new_data = true;
        self.wake_on(crate::contract::Source::Data);
    }

    /// It also runs as soon as a server among its ports is asked. See [`StageSetup::on_request`].
    #[doc(hidden)]
    pub fn on_request(&mut self) {
        self.schedule.on_request = true;
        self.wake_on(crate::contract::Source::Requests);
    }

    /// A trigger that makes this stage run. See [`StageSetup::on`].
    #[doc(hidden)]
    pub fn on(&mut self, trigger: &crate::Trigger) {
        if self.listen(trigger) {
            // Data and a trigger of a component wake its thread; one of its chain does not.
            let source = if trigger.is_data() {
                crate::contract::Source::Data
            } else if trigger.is_shared() {
                crate::contract::Source::Trigger(trigger.name().to_string())
            } else {
                crate::contract::Source::ChainTrigger(trigger.name().to_string())
            };
            self.wake_on(source);
        }
    }

    // Something more wakes it: its contract says it, with the least gap it was given, also when
    // that was given first (a contract by its clock alone has no gap to keep).
    fn wake_on(&mut self, source: crate::contract::Source) {
        self.contract.wake_on(source);
        self.contract.set_min_gap(self.schedule.at_most);
        self.tell_contract();
    }

    // Listens to `trigger`; whether it was new. The trigger of its own inputs and requests
    // is what its contract already says (on_new_data, on_request).
    fn listen(&mut self, trigger: &crate::Trigger) -> bool {
        let new = !self.on.iter().any(|t| t.same(trigger));
        if new {
            self.on.push(trigger.clone());
        }
        new
    }

    // It only drives the life cycle of its component: no step, no contract to say or seal.
    pub(crate) fn drives_only(&mut self) {
        self.driver = true;
        if let Some(index) = self.described {
            crate::describe::driver(index);
        }
    }

    /// What it asks of its execution (D-167).
    pub fn contract(&self) -> &crate::contract::ExecutionContract {
        &self.contract
    }

    // Its contract changed: the description of the program says it as it is now.
    fn tell_contract(&self) {
        if let Some(index) = self.described {
            crate::describe::contract(index, &self.contract);
        }
    }

    // The only cycle of `component` that runs a step: every topic of it is its own (8.25 rule 1),
    // in its contract, so its description and its seal say so in every language.
    pub(crate) fn own_all_of<S: Source>(&mut self, component: &Component<S>) {
        for own in crate::describe::topics_of(component.domain(), component.fqn()) {
            self.contract.own(own);
        }
        self.tell_contract();
    }

    // The ports given to it as its own: an activity, a step of a chain (D-87).
    pub(crate) fn own<P: Ports + ?Sized>(&mut self, ports: &mut P) {
        let mut owned = Vec::new();
        ports.each(&mut |port| {
            if let Some(direction) = crate::contract::Direction::from_word(port.port_kind()) {
                owned.push(crate::contract::Own { direction, name: port.port_topic().to_string() });
            }
        });
        for own in owned {
            self.contract.own(own);
        }
        self.tell_contract();
    }

    // It is a step of the chain `name`, run by the thread of `whole` (D-167).
    fn step_of(&mut self, whole: &Cycle, chain: Option<&str>) {
        self.contract.executor = whole.contract.executor.clone();
        self.contract.chains.extend(chain.map(str::to_string));
        self.tell_contract();
    }

    // The schedule of the cycle that keeps time for this one alone (an activity woken by
    // data, requests or triggers, D-161), derived from its contract (D-167): its thread, real
    // time, processor, deadline and reactions are this one's; its pace is its period, or how
    // often it looks while nothing wakes it; its steps, budget and data stay with this one.
    pub(crate) fn pace_alone(&self, signals: bool) -> Schedule {
        let c = &self.contract;
        let look = match c.arrival {
            crate::contract::Arrival::Sporadic { min_gap, .. } => {
                min_gap.map_or(DATA_ONLY_LOOK, |g| g.min(DATA_ONLY_LOOK))
            }
            _ => c.arrival.period().unwrap_or(DATA_ONLY_LOOK),
        };
        Schedule {
            period: look,
            deadline: Some(c.deadline.unwrap_or(look).min(Duration::from_secs(86_400))),
            realtime: c.executor.policy.into(),
            cpu: c.executor.cpus.first().copied(),
            budget: None,
            signals,
            max_cycles: None,
            on_new_data: false,
            on_request: false,
            at_most: None,
            clock: true,
            in_calling_thread: false,
            wrong_rate: None,
            ..self.schedule
        }
    }

    /// Its rate and the most often it runs, asked each time its group becomes active. See
    /// [`StageSetup::hz_from`] and [`StageSetup::at_most_from`].
    #[doc(hidden)]
    pub fn rates_from(&mut self, own: Option<RateFn>, most: Option<RateFn>) {
        if own.is_none() && most.is_none() {
            return;
        }
        let mut rates = Rates { own, most, asked_in: 0 };
        // Describing itself, a program says the rates it would have now, if it has them.
        if crate::describe::requested() {
            if let Some(Ok(period)) = rates.own.as_mut().map(|f| period_of_hz((f.0)())) {
                self.set_period(period);
            }
            if let Some(gap) = rates.most.as_mut().and_then(|f| period_of_hz((f.0)()).ok()) {
                self.at_most_every(gap);
            }
        }
        self.rates = Some(rates);
    }

    // Whether it asks for its rates (`rates_from`).
    pub(crate) fn asks_rates(&self) -> bool {
        self.rates.is_some()
    }

    // Whether the group became active and the rates were not asked since.
    fn rates_owed(&self) -> bool {
        let activations = self.life.as_ref().map_or(0, |life| life.activations());
        self.rates.as_ref().is_some_and(|rates| rates.asked_in != activations)
    }

    // Asks for its rates again if the group became active since the last time: what they
    // depend on only changes with the group down (D-147). Counted in as a step meanwhile, so
    // that nothing of the configuration changes under the functions; if no step may start
    // now, it is asked in a later cycle, and the stage does not run until then.
    fn ask_rates(&mut self) -> Result<(), Error> {
        let Some((sequence, nominal)) = self.sequence else { return Ok(()) };
        if !self.rates_owed() || self.enter_step() != Entry::Entered {
            return Ok(());
        }
        let label = self.label.clone();
        let asked = |f: &mut RateFn, what: &str| {
            let hz = (f.0)();
            let reason = format!("{hz} is not a rate for {what}");
            period_of_hz(hz).map_err(|_| Error::Cycle { name: label.clone(), reason })
        };
        // Counted in as a step: activated again, it would wait for this to end.
        let activations = self.life.as_ref().map_or(0, |life| life.activations());
        let own = self.rates.as_mut().and_then(|rates| {
            rates.asked_in = activations;
            rates.own.as_mut().map(|f| asked(f, "a stage"))
        });
        let most = self.rates.as_mut().and_then(|rates| rates.most.as_mut().map(|f| asked(f, "at_most")));
        self.leave_step();
        if let Some(period) = own.transpose()? {
            self.set_period(period);
        }
        if let Some(gap) = most.transpose()? {
            self.at_most_every(gap);
        }
        if self.schedule.period < sequence {
            let period = self.schedule.period;
            let reason = format!("a stage cannot run more often than its sequence ({period:?} against {sequence:?})");
            return Err(Error::Cycle { name: self.label.clone(), reason });
        }
        // Of a stage on data, at_most counts the runs for data, besides those of the clock.
        if let Some(gap) = self.schedule.at_most.filter(|_| !self.on.iter().any(crate::Trigger::is_data)) {
            check_gap(gap, self.schedule.period, sequence)
                .map_err(|reason| Error::Cycle { name: self.label.clone(), reason })?;
        }
        // Its instants start again with the new rate, with nothing owed.
        self.within = (self.schedule.period != sequence).then_some(nominal);
        self.decided = None;
        self.pace = None;
        self.pending = false;
        self.last_turn = None;
        self.publish(self.published.get());
        Ok(())
    }

    /// The least time between two cycles of this stage. See [`StageSetup::at_most`].
    #[doc(hidden)]
    pub fn at_most_every(&mut self, gap: Duration) {
        self.schedule.at_most = Some(gap);
        self.contract.set_min_gap(Some(gap));
        self.tell_contract();
    }

    // Its period, asked (D-147) or of an order (D-49): its contract says it.
    fn set_period(&mut self, period: Duration) {
        self.schedule.period = period;
        self.contract.arrival = self.contract.arrival.with_period(period);
        self.tell_contract();
    }

    // Its step begins (`true`) or ends: the triggers it declared can be raised meanwhile.
    fn open_triggers(&self, open: bool) {
        for trigger in &self.raises {
            trigger.open(open);
        }
    }

    // Whether this cycle of the sequence is one of this stage. Its cycles are fixed
    // instants one period of its own apart, each run in the first cycle of the sequence
    // at or after it: no drift, whatever the two rates are.
    fn due(&mut self, (nominal, time): (i64, u64)) -> bool {
        let period = crom_shm::signed_ns_of(self.schedule.period).max(1);
        // The first one, or the first after time was reset, is due at once.
        let due = match self.pace {
            Some((due, counted_in)) if counted_in == time => due,
            _ => nominal,
        };
        if nominal < due {
            self.pace = Some((due, time));
            return false;
        }
        let mut next = due.saturating_add(period);
        if next <= nominal {
            // More than a period behind: the cycles that went by are not replayed.
            let passed = (nominal - next) / period + 1;
            self.report.skipped = self.report.skipped.saturating_add(passed.unsigned_abs());
            next = next.saturating_add(passed.saturating_mul(period));
        }
        self.pace = Some((next, time));
        true
    }

    /// Closes the cycle whose step just ran: the ports follow their topics again.
    /// Does nothing if no step is in progress.
    pub fn end<P: Ports + ?Sized>(&mut self, ports: &mut P) {
        let allocated = self.leave_alloc_mark();
        let _core = CoreWork::start();
        ports.each(&mut |port| port.end_cycle());
        let Some(started) = self.step.take() else { return };
        if let Some(watched) = &self.watched {
            // A step said stuck that ended after all: its page changed.
            self.health_untold |= watched.leave();
        }
        STEPS.with(|steps| steps.set(steps.get().saturating_sub(1)));
        self.leave_step();
        if !in_step() {
            self.teller.after_step();
            if std::mem::take(&mut self.health_untold) {
                self.tell_daemon();
            }
        }
        self.last_step = started.elapsed();
        // On the thread of the step: what the guarded states did to it.
        self.step_wait = crate::guarded::take_wait();
        self.locks = crate::guarded::measures();
        if let Some(trace) = &self.trace {
            let start = self.mono_ns(started);
            let end = start.saturating_add(crom_shm::ns_of(self.last_step));
            trace.record(crom_shm::SPAN_STEP, start, end, self.mono_ns(self.scheduled));
            if let Some(wait) = &self.step_wait {
                trace.record(trace.name_id(&wait.span), wait.start_ns, wait.end_ns, 0);
            }
        }
        self.report.max_step = self.report.max_step.max(self.last_step);
        self.report.steps += 1;
        if let Some(budget) = self.schedule.budget.filter(|b| self.last_step > *b) {
            self.over_budget(budget);
        }
        if let Some(over) = crate::guarded::take_over() {
            self.over_hold(over);
        }
        if allocated > 0 {
            self.allocated(allocated);
        }
        // In an order, the next place of this process may start now.
        if let (Some(relays), Some(period)) = (&self.relays, self.period_number()) {
            relays.own.relay.pass(period);
        }
        self.advance(CYCLE_RUNNING);
    }

    /// Makes the cycle in progress the last one: the next [`Cycle::begin`] says so.
    pub fn stop(&mut self) {
        if self.over.is_none() {
            self.finish(Stop::Step);
        }
    }

    /// What happened so far, under its name.
    pub fn report(&self) -> RunReport {
        RunReport { name: self.label.clone(), ..self.report.clone() }
    }

    /// Time between two cycles.
    pub fn period(&self) -> Duration {
        self.schedule.period
    }

    fn finish(&mut self, stop: Stop) -> Begin {
        // The run ends on the thread that took its real time and processor: given back here.
        self.rt = None;
        self.pinned = None;
        self.over = Some(stop);
        self.report.stop = stop;
        self.publish(CYCLE_STOPPED);
        Begin::Stop(stop)
    }

    // Says how the deadline goes (at most once every ten seconds) and, when the misses reach
    // what the schedule says, reacts. Nothing is allocated, not even to say it: a cycle that
    // is already late must not be made later.
    fn watch_deadline(&mut self, missed: bool, took: Duration, now: Instant) {
        let (miss, after, within) = self.schedule.miss;
        self.misses = miss_window(self.misses, missed, within);
        if missed {
            self.warned.1 += 1;
            if took >= self.warned.2 {
                self.warned.2 = took;
                self.warned_step = self.last_step;
                self.warned_wait = self.step_wait.clone();
            }
        }
        // The first at once; then at most one every WARN_EVERY, with what came meanwhile.
        let due = self.warned.0.map_or(true, |last| now.saturating_duration_since(last) >= WARN_EVERY);
        if self.warned.1 > 0 && due {
            let (n, worst) = (self.warned.1, self.warned.2);
            // A real-time cycle says why, when its thread's figures can say it (D-184).
            if let Some(cause) = self.late_cause_of(worst) {
                self.late_cause = cause;
            }
            let cause = self.sched.as_ref().map(|_| self.late_cause);
            let text = line(format_args!(
                "{n} cycle(s) over their deadline of {} (the worst took {}{}{}; said at most every {} s)",
                DurationText(self.watched_deadline()),
                DurationText(Duration::from_micros(u64::try_from(worst.as_micros()).unwrap_or(0))),
                WaitText(self.warned_wait.as_ref()),
                LateCauseText(cause),
                WARN_EVERY.as_secs()
            ));
            self.say(Kind::Late, crate::log::Level::Warn, text.as_str());
            self.warned = (Some(now), 0, Duration::ZERO);
            self.warned_step = Duration::ZERO;
            self.warned_wait = None;
        }
        if missed && miss != Miss::Warn && self.misses.count_ones() >= after && self.state == State::Active {
            let cause = line(format_args!(
                "deadline: {} of the last {within} cycles over {}",
                self.misses.count_ones(),
                DurationText(self.watched_deadline())
            ));
            self.react(miss, cause.as_str(), Stop::DeadlineMissed);
        }
    }

    // Why the worst late cycle since the last warning was late, from its thread's figures:
    // its own work (its step took its deadline), a processor it waited for (a thread of more
    // priority, or real-time throttling), or a wake-up that came late (the kernel). One read,
    // only when it already warns; `None` without the figures (D-184).
    fn late_cause_of(&mut self, worst: Duration) -> Option<(u64, u64)> {
        let (sched, base) = self.sched.as_mut()?;
        let now = sched.read()?;
        let waited = now.1.saturating_sub(base.1);
        *base = now;
        let ns = crom_shm::ns_of;
        let (step, deadline) = (ns(self.warned_step), ns(self.watched_deadline()));
        let away = ns(worst).saturating_sub(step);
        Some(if step >= deadline {
            (crom_shm::LATE_OWN_WORK, step)
        } else if waited > 0 && waited >= away / 2 {
            (crom_shm::LATE_PREEMPTED, waited)
        } else {
            (crom_shm::LATE_WOKEN_LATE, away)
        })
    }

    // What its steps are watched against: its deadline, or how often it looks when it has none.
    fn watched_deadline(&self) -> Duration {
        self.contract.deadline.unwrap_or(self.schedule.period)
    }

    // Leaves the mark of a real-time step, if one was put: what it allocated meanwhile.
    fn leave_alloc_mark(&mut self) -> u64 {
        match self.alloc_mark.take() {
            Some(at) => {
                REALTIME_STEPS.with(|steps| steps.set(steps.get().saturating_sub(1)));
                crom_shm::watch::leave();
                crom_shm::watch::seen().wrapping_sub(at)
            }
            None => 0,
        }
    }

    // Counts what a real-time step allocated, says it (at most every WARN_EVERY, with what
    // came meanwhile) and reacts as the schedule says (Aud-4).
    fn allocated(&mut self, n: u64) {
        self.report.allocations = self.report.allocations.saturating_add(n);
        self.over_alloc.1 = self.over_alloc.1.saturating_add(n);
        let now = Instant::now();
        if self.over_alloc.0.map_or(true, |last| now.saturating_duration_since(last) >= WARN_EVERY) {
            let text = line(format_args!(
                "{} allocation(s) in real-time steps (said at most every {} s): a real-time step must not allocate",
                self.over_alloc.1,
                WARN_EVERY.as_secs()
            ));
            self.say(Kind::Late, crate::log::Level::Warn, text.as_str());
            self.over_alloc = (Some(now), 0);
        }
        if self.schedule.alloc != Miss::Warn {
            let cause = line(format_args!("{n} allocation(s) in a real-time step"));
            self.react(self.schedule.alloc, cause.as_str(), Stop::Allocated);
        }
    }

    // Says the holds of guarded states past their declared most (at most every WARN_EVERY,
    // with what came meanwhile): crom check counts on that most for the blocking of others.
    fn over_hold(&mut self, over: crate::guarded::Over) {
        let merged = match self.over_hold.1.take() {
            None => over,
            Some(before) => before.merged(over),
        };
        let now = Instant::now();
        if self.over_hold.0.map_or(true, |last| now.saturating_duration_since(last) >= WARN_EVERY) {
            let text = line(format_args!(
                "{} hold(s) of guarded states over their declared most (the worst: '{}' held {} of {}; said at most \
                 every {} s): crom check counts on it",
                merged.count,
                merged.name,
                DurationText(merged.held),
                DurationText(merged.limit),
                WARN_EVERY.as_secs()
            ));
            self.say(Kind::Late, crate::log::Level::Warn, text.as_str());
            self.over_hold = (Some(now), None);
        } else {
            self.over_hold.1 = Some(merged);
        }
    }

    // Counts a step over its budget and says it (at most every WARN_EVERY, with what came
    // meanwhile), without allocating: the step is already late.
    fn over_budget(&mut self, budget: Duration) {
        self.report.budget_overruns += 1;
        self.over_budget.1 += 1;
        self.over_budget.2 = self.over_budget.2.max(self.last_step);
        let now = Instant::now();
        let due = self.over_budget.0.map_or(true, |last| now.saturating_duration_since(last) >= WARN_EVERY);
        if due {
            let (n, worst) = (self.over_budget.1, self.over_budget.2);
            let text = line(format_args!(
                "{n} step(s) over their budget of {} (the longest took {}; said at most every {} s): crom check \
                 counts on it",
                DurationText(budget),
                DurationText(Duration::from_micros(u64::try_from(worst.as_micros()).unwrap_or(0))),
                WARN_EVERY.as_secs()
            ));
            self.say(Kind::Late, crate::log::Level::Warn, text.as_str());
            self.over_budget = (Some(now), 0, Duration::ZERO);
        }
    }

    // Takes the component out of work as `miss` says, with why.
    fn react(&mut self, miss: Miss, cause: &str, stop: Stop) {
        let done = match miss {
            Miss::Warn => return,
            Miss::Deactivate => {
                self.reaction = Some(Transition::Deactivate);
                "deactivated"
            }
            Miss::Fault => {
                self.reaction = Some(Transition::Error);
                "fault"
            }
            Miss::Stop => {
                if self.over.is_none() {
                    self.finish(stop);
                }
                "stopped"
            }
        };
        if let Some(status) = &self.status {
            status.set_cause(line(format_args!("{done}: {cause}")).as_str());
        }
        self.health_changed();
        self.say(Kind::Reaction, crate::log::Level::Error, line(format_args!("{cause}: {done}")).as_str());
    }

    // What happens to these cycles, told as the core tells it (crate::report): written whole,
    // at once, and without allocating.
    fn say(&self, kind: Kind, level: crate::log::Level, text: &str) {
        let stamp = self.clock.as_ref().map_or_else(now_ns, |c| c.now().nanoseconds());
        self.teller.tell(kind, level, &self.label, stamp, text);
    }

    // Accounts for the cycle that just finished and schedules the next one.
    fn advance(&mut self, state: u64) {
        let finished = Instant::now();
        let by_data = std::mem::take(&mut self.by_data);
        let took = finished.saturating_duration_since(if by_data { self.data_started } else { self.scheduled });
        let missed = took > self.watched_deadline();
        if missed {
            self.report.deadline_misses += 1;
        }
        // Late is only late on the clock of the system: a simulator or a recording that
        // drives the time says nothing of it.
        if !self.driven && self.logical.is_none() && state == CYCLE_RUNNING {
            self.watch_deadline(missed, took, finished);
        }
        if self.over.is_none()
            && self.schedule.max_cycles.is_some_and(|max| self.number.saturating_sub(self.data_cycles) >= max)
        {
            self.finish(Stop::MaxCycles);
        }
        if self.driven {
            // Whoever drives these cycles says when the next one starts.
            self.publish(if self.over.is_some() { CYCLE_STOPPED } else { state });
            return;
        }
        let period = self.schedule.period;
        if let (Some((next, epoch)), Some(clock)) = (self.logical, &self.clock) {
            // The same on the clock that is driven: the next instant of that time, and
            // the ones it already went past are not replayed.
            let step = crom_shm::signed_ns_of(period).max(1);
            let mut next = next.saturating_add(step);
            let clock = clock.state();
            let behind = clock.at(crom_shm::monotonic_now_ns()).saturating_sub(next);
            if behind >= 0 {
                // Time that stands still does not bring the instant it is at twice.
                let passed = behind / step + i64::from(clock.pace == 0.0);
                if self.over.is_none() {
                    self.report.skipped = self.report.skipped.saturating_add(passed.unsigned_abs());
                }
                next = next.saturating_add(passed.saturating_mul(step));
            }
            self.logical = Some((next, epoch));
            self.publish(if self.over.is_some() { CYCLE_STOPPED } else { state });
            return;
        }
        if by_data {
            // Its next instant by the clock stays where it was (D-156).
            self.data_cycles += 1;
            self.publish(if self.over.is_some() { CYCLE_STOPPED } else { state });
            return;
        }
        // The next cycle at its fixed instant; the ones that already passed are not replayed.
        self.scheduled += period;
        if finished >= self.scheduled {
            // Whole periods that went by are dropped; the phase of the schedule is kept.
            let behind = finished - self.scheduled;
            let passed = u64::try_from(behind.as_nanos() / period.as_nanos()).unwrap_or(u64::MAX);
            if self.over.is_none() {
                self.report.skipped = self.report.skipped.saturating_add(passed);
            }
            let jump = u64::try_from(period.as_nanos()).ok().and_then(|p| p.checked_mul(passed));
            self.scheduled = match jump {
                Some(nanos) => self.scheduled + Duration::from_nanos(nanos),
                None => finished,
            };
        }
        self.publish(if self.over.is_some() { CYCLE_STOPPED } else { state });
    }
}

/// What the step of a chain with code for its transitions is called with: each step and
/// each transition (`Chain::add_managed`).
#[derive(Debug)]
pub enum Event<'a, 'b> {
    /// A cycle: the step has to run.
    Step(&'a Ctx<'b>),
    /// A change of state is asked for: `Ok` accepts it, an error refuses it.
    Transition(Transition),
}

// One component of a sequence: its cycles, its ports and its step.
pub(crate) trait Stage {
    // Runs its part of the cycle in progress of `whole`; tells whether it asked to stop.
    fn run_once(&mut self, whole: &Cycle) -> Result<bool, Error>;
    fn report(&self) -> RunReport;
    fn cycle(&self) -> &Cycle;
    fn cycle_mut(&mut self) -> &mut Cycle;
    // Its ports, for what the sequence does for them while it waits.
    fn each_port(&mut self, f: &mut dyn FnMut(&mut dyn Port));
    // Whether it only drives the life cycle of its component: it runs no step of the chain.
    fn is_driver(&self) -> bool {
        false
    }
}

// The ports of the stages, as the cycle of the sequence sees them: it does not take their
// picture (each stage takes its own, when it runs), but what is done for a port before
// real time starts and between cycles is done for them in its wait, never inside a step.
struct StagePorts<'a, 'b>(&'a mut [(String, Box<dyn Stage + 'b>)]);

struct OutsideTheStep<'a>(&'a mut dyn Port);

impl Port for OutsideTheStep<'_> {
    fn begin_cycle(&mut self, _now: Time) -> Result<PortState, Error> {
        Ok(PortState::Ready)
    }

    fn end_cycle(&mut self) {}

    fn port_topic(&self) -> &str {
        self.0.port_topic()
    }

    fn port_kind(&self) -> &'static str {
        self.0.port_kind()
    }

    fn port_lost(&self) -> u64 {
        self.0.port_lost()
    }

    fn port_busy(&self) -> u64 {
        self.0.port_busy()
    }

    fn request_topics(&self, topics: &mut Vec<String>) {
        self.0.request_topics(topics);
    }

    fn between_cycles(&mut self) {
        self.0.between_cycles();
    }

    fn prepare_realtime(&mut self) -> Result<(), Error> {
        self.0.prepare_realtime()
    }

    fn wakes_by(&self) -> Option<crate::Trigger> {
        self.0.wakes_by()
    }
}

impl Ports for StagePorts<'_, '_> {
    fn each(&mut self, f: &mut dyn FnMut(&mut dyn Port)) {
        for (_, stage) in self.0.iter_mut() {
            stage.each_port(&mut |port| f(&mut OutsideTheStep(port)));
        }
    }
}

pub(crate) struct StageOf<P, F> {
    cycle: Cycle,
    ports: P,
    on_event: F,
}

impl<P, F> StageOf<P, F> {
    pub(crate) fn new(cycle: Cycle, ports: P, on_event: F) -> Self {
        StageOf { cycle, ports, on_event }
    }
}

impl<P: Ports, F: FnMut(Event<'_, '_>, &mut P) -> Result<(), Error>> Stage for StageOf<P, F> {
    fn run_once(&mut self, whole: &Cycle) -> Result<bool, Error> {
        loop {
            match self.cycle.begin_within(whole, &mut self.ports)? {
                Begin::Step(tick) => {
                    let ctx = Ctx {
                        tick,
                        period: self.cycle.period(),
                        stop: Cell::new(false),
                        trace: self.cycle.trace.as_ref(),
                    };
                    self.cycle.open_triggers(true);
                    let result = (self.on_event)(Event::Step(&ctx), &mut self.ports);
                    self.cycle.open_triggers(false);
                    let stop = ctx.stop.get();
                    self.cycle.end(&mut self.ports);
                    // Its step asked, or its cycles are over (the cycles it asked for were done, a
                    // reaction ended them): the run ends, and its report says why.
                    return result.map(|()| stop || self.cycle.over.is_some());
                }
                Begin::Transition(transition) => {
                    // `crom::refuse` refuses it; any other error is a failure, which ends the run.
                    // What follows it (another transition, the step) is in this same cycle.
                    let accepted =
                        crate::group::run_code(|| (self.on_event)(Event::Transition(transition), &mut self.ports));
                    self.cycle.transition_done(accepted);
                }
                // The end of the run is the business of the sequence, which sees the same request.
                Begin::Held(_) | Begin::Stop(_) | Begin::Rest => return Ok(false),
            }
        }
    }

    fn report(&self) -> RunReport {
        self.cycle.report()
    }

    fn cycle(&self) -> &Cycle {
        &self.cycle
    }

    fn cycle_mut(&mut self) -> &mut Cycle {
        &mut self.cycle
    }

    fn each_port(&mut self, f: &mut dyn FnMut(&mut dyn Port)) {
        self.ports.each(f);
    }
}

/// What is particular to one component of a [`Sequence`]: returned by [`Sequence::add`],
/// to say more about it.
///
/// ```ignore
/// sequence.add(&controller, &mut scan, |_, scan| { ... })?.cycle("rt").hz(30.0);
/// ```
#[derive(Debug, Default)]
pub struct StageSetup {
    pub(crate) cycle: Option<String>,
    period: Option<Result<Duration, f64>>,
    deadline: Option<Duration>,
    start: Option<State>,
    raises: Vec<crate::Trigger>,
    on: Vec<crate::Trigger>,
    // It also runs on the data of its own inputs (D-156), and when a server among its ports
    // is asked (D-161).
    on_new_data: bool,
    on_request: bool,
    at_most: Option<Result<Duration, f64>>,
    own_from: Option<RateFn>,
    most_from: Option<RateFn>,
}

/// A rate asked with a function, in cycles per second (D-147).
#[doc(hidden)]
pub struct RateFn(Box<dyn FnMut() -> f64 + Send>);

impl RateFn {
    #[doc(hidden)]
    pub fn new(rate: impl FnMut() -> f64 + Send + 'static) -> Self {
        RateFn(Box::new(rate))
    }
}

impl std::fmt::Debug for RateFn {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("RateFn")
    }
}

// The rates a stage asks for, and in which activation of its group it last did.
#[derive(Debug)]
struct Rates {
    own: Option<RateFn>,
    most: Option<RateFn>,
    asked_in: u64,
}

impl StageSetup {
    /// These are not the main cycles of the component but others, with this name: see
    /// [`Cycle::for_component_as`].
    pub fn cycle(&mut self, name: &str) -> &mut Self {
        self.cycle = Some(name.to_string());
        self
    }

    /// The component runs `hz` times per second instead of in every cycle of the
    /// sequence: in the first cycle at or after each of its own instants, without drift.
    /// It cannot be more often than the sequence; [`Sequence::run`] says so.
    pub fn hz(&mut self, hz: f64) -> &mut Self {
        self.period = Some(period_of_hz(hz).map_err(|_| hz));
        self.own_from = None;
        self
    }

    /// Like [`StageSetup::hz`], with a rate that is asked each time the component becomes
    /// active: one that is part of its configuration, and changes when it is configured
    /// again without ending the run (D-147). `rate` is called with no transition in progress
    /// and before the first step of that activation; what it gives has to be a rate the
    /// sequence can follow, or the run ends with an error. In between it costs nothing.
    pub fn hz_from(&mut self, rate: impl FnMut() -> f64 + Send + 'static) -> &mut Self {
        self.own_from = Some(RateFn::new(rate));
        self.period = None;
        self
    }

    /// Like [`StageSetup::hz`], by the time between two of its cycles.
    pub fn every(&mut self, period: Duration) -> &mut Self {
        self.period = Some(period_of(period).map_err(|_| period.as_secs_f64()));
        self.own_from = None;
        self
    }

    /// How long after the start of the cycle of the sequence this component may end.
    /// By default, the deadline of the sequence.
    pub fn deadline(&mut self, deadline: Duration) -> &mut Self {
        self.deadline = Some(deadline);
        self
    }

    /// The state this component starts in. By default, the one of the sequence.
    pub fn start_in(&mut self, state: State) -> &mut Self {
        self.start = Some(state);
        self
    }

    /// The step of this component may raise `trigger` ([`crate::Trigger::raise`]), for the
    /// stages after it that listen to it.
    pub fn raises(&mut self, trigger: &crate::Trigger) -> &mut Self {
        self.raises.push(trigger.clone());
        self
    }

    // The triggers it raises and those it runs on, for what a run checks before it starts.
    pub(crate) fn triggers(&self) -> (&[crate::Trigger], &[crate::Trigger]) {
        (&self.raises, &self.on)
    }

    /// The component also runs in the cycles of the sequence in which a stage before it
    /// raised `trigger`, besides those of its own rate ([`StageSetup::hz`]). A cycle run
    /// for a trigger puts the next one by the clock a whole period away. Several triggers
    /// can be given.
    pub fn on(&mut self, trigger: impl AsRef<crate::Trigger>) -> &mut Self {
        self.on.push(trigger.as_ref().clone());
        self
    }

    /// The component also runs as soon as one of its own inputs has new data, also between
    /// the cycles of its sequence: a trigger by data on the topics of its inputs, called
    /// `<stage>:inputs` (D-156). As with [`StageSetup::on`], at most at [`StageSetup::at_most`];
    /// without one, at most at the rate of its sequence.
    pub fn on_new_data(&mut self) -> &mut Self {
        self.on_new_data = true;
        self
    }

    /// The component also runs as soon as a server among its own ports (a service or an
    /// action) is asked, also between the cycles of its sequence (D-161): as
    /// [`StageSetup::on_new_data`], on the topics its requests arrive on. Without
    /// [`StageSetup::at_most`], on each request as it comes, not at the rate of its sequence
    /// (D-181): `crom check` cannot bound it until it says one.
    pub fn on_request(&mut self) -> &mut Self {
        self.on_request = true;
        self
    }

    /// With triggers, the component runs at most `hz` times per second: a trigger that
    /// comes sooner than that after its last cycle waits for the first cycle of the
    /// sequence that is not, and several that wait are one. Not less often than its own
    /// rate nor more often than the sequence; [`Sequence::run`] says so.
    pub fn at_most(&mut self, hz: f64) -> &mut Self {
        self.at_most = Some(period_of_hz(hz).map_err(|_| hz));
        self.most_from = None;
        self
    }

    /// Like [`StageSetup::at_most`], asked as [`StageSetup::hz_from`] is.
    pub fn at_most_from(&mut self, rate: impl FnMut() -> f64 + Send + 'static) -> &mut Self {
        self.most_from = Some(RateFn::new(rate));
        self.at_most = None;
        self
    }
}

pub(crate) type MakeStage<'a> = Box<dyn FnOnce(Schedule, &mut StageSetup) -> Result<Box<dyn Stage + 'a>, Error> + 'a>;
// The same for a chain, which goes to a thread of its own.
pub(crate) type MakeSendStage<'a> =
    Box<dyn FnOnce(Schedule, &mut StageSetup) -> Result<Box<dyn Stage + Send + 'a>, Error> + Send + 'a>;

/// Several components of one process that run one after the other, in a fixed order,
/// in every cycle.
///
/// ```ignore
/// let mut sequence = Sequence::new();
/// sequence.add(&sensor, &mut reading_out, |_, out| out.set(&read()).map(|_| ()))?;
/// sequence.add(&filter, (&mut reading_in, &mut filtered_out), |_, (input, out)| { ... })?;
/// sequence.add(&control, (&mut filtered_in, &mut command), |_, (input, out)| { ... })?;
/// let report = sequence.run(Schedule::hz(100.0))?;
/// ```
///
/// Each cycle runs the step of every component in the order they were added, in one
/// thread. A component takes the picture of its inputs right before its own step, so
/// it works on what the components before it published in this very cycle: data
/// crosses the whole sequence in one cycle, with nothing left to chance.
///
/// Each component keeps its own freshness contracts (its step is held if they do not
/// hold; the others still run), its own counters, and its own line in `crom ps` and in
/// `crom trace`. The real-time scheduling and the end of the run are those of the
/// sequence, and so are the rate and the deadline unless a component says otherwise
/// ([`StageSetup`]).
#[derive(Default)]
#[doc(hidden)]
pub struct Sequence<'a> {
    stages: Vec<(String, StageSetup, MakeStage<'a>)>,
    triggers: Vec<crate::Trigger>,
    // The origin of the run it is a chain of (D-179).
    origin: Option<Instant>,
}

impl std::fmt::Debug for Sequence<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_list().entries(self.stages.iter().map(|(name, _, _)| name)).finish()
    }
}

/// What happened during the run of a [`Sequence`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ChainReport {
    /// The sequence as a whole: why it ended, its cycles, its deadline and its lateness.
    pub whole: RunReport,
    /// Each component, by its name, in the order it ran.
    pub stages: Vec<(String, RunReport)>,
}

// What makes the stage of `component` once the schedule of its sequence is known: for a
// `Sequence` and for a `crate::Chain` alike.
pub(crate) fn stage_maker<'a, S, P, F>(
    component: &'a Component<S>,
    label: String,
    ports: P,
    managed: bool,
    on_event: F,
) -> impl FnOnce(Schedule, &mut StageSetup) -> Result<Box<StageOf<P, F>>, Error> + 'a
where
    S: Source,
    P: Ports + 'a,
    F: FnMut(Event<'_, '_>, &mut P) -> Result<(), Error> + 'a,
{
    move |schedule, setup| {
        let period = match setup.period {
            None => None,
            Some(Ok(period)) => Some(period),
            Some(Err(asked)) => {
                return Err(Error::Cycle { name: label.clone(), reason: format!("{asked} is not a rate for a stage") })
            }
        };
        let schedule = schedule
            .of_step(period, setup.deadline, setup.start, managed)
            .map_err(|reason| Error::Cycle { name: label.clone(), reason })?;
        let mut cycle = match &setup.cycle {
            Some(cycle) => Cycle::for_component_as(component, cycle, schedule)?,
            None => Cycle::for_component(component, schedule)?,
        };
        for trigger in &setup.raises {
            cycle.raises(trigger);
        }
        for trigger in &setup.on {
            cycle.on(trigger);
        }
        match setup.at_most {
            None => {}
            Some(Ok(gap)) => cycle.at_most_every(gap),
            Some(Err(asked)) => {
                return Err(Error::Cycle { name: label.clone(), reason: format!("{asked} is not a rate for at_most") })
            }
        }
        cycle.rates_from(setup.own_from.take(), setup.most_from.take());
        if setup.on_new_data {
            cycle.on_new_data();
        }
        if setup.on_request {
            cycle.on_request();
        }
        Ok(Box::new(StageOf { cycle, ports, on_event }))
    }
}

impl<'a> Sequence<'a> {
    /// A sequence with nothing in it yet.
    pub fn new() -> Self {
        Sequence { stages: Vec::new(), triggers: Vec::new(), origin: None }
    }

    /// A trigger of this sequence, called `name` in what is said about it: a stage raises
    /// it in its step ([`StageSetup::raises`]) and the stages after it that listen to it
    /// ([`StageSetup::on`]) run in that same cycle, whatever their rate. See
    /// [`crate::Trigger`].
    pub fn trigger(&mut self, name: &str) -> crate::Trigger {
        let trigger = crate::Trigger::new(name);
        self.triggers.push(trigger.clone());
        trigger
    }

    /// A trigger of this sequence that the core raises when new data comes on `topics` (at
    /// most 64; a relative name as the component of the first stage that listens resolves it): the stages that listen to it ([`StageSetup::on`]) run as soon as
    /// there is some, also between the cycles of the sequence (D-156). See
    /// [`crate::DataTrigger`].
    pub fn trigger_on(&mut self, name: &str, topics: &[&str]) -> Result<crate::DataTrigger, Error> {
        let trigger = crate::trigger::on_topics(name, topics)?;
        self.triggers.push(trigger.clone());
        Ok(crate::DataTrigger::new(trigger))
    }

    /// A trigger of this sequence that the core raises when new data comes on what `ports`
    /// read (at most 64), as [`Sequence::trigger_on`] but by ports, not names (D-162): it
    /// follows them when they move to another topic, and it does not own them, so they go on
    /// being read wherever they are.
    pub fn trigger_on_ports(
        &mut self,
        name: &str,
        ports: &[&dyn crate::InputPort],
    ) -> Result<crate::DataTrigger, Error> {
        let trigger = crate::trigger::on_ports(name, ports)?;
        self.triggers.push(trigger.clone());
        Ok(crate::DataTrigger::new(trigger))
    }

    /// Adds a component at the end of the sequence, with its ports and its step, as in
    /// [`Component::run`]. What it returns says more about it: [`StageSetup`].
    pub fn add<S, P, F>(&mut self, component: &'a Component<S>, ports: P, mut step: F) -> Result<&mut StageSetup, Error>
    where
        S: Source,
        P: Ports + 'a,
        F: FnMut(&Ctx<'_>, &mut P) -> Result<(), Error> + 'a,
    {
        self.push(component, ports, false, move |event, ports: &mut P| match event {
            Event::Step(ctx) => step(ctx, ports),
            Event::Transition(_) => Ok(()),
        })
    }

    /// Like [`Sequence::add`], for a component that has code of its own for the
    /// transitions of its life cycle. In a cycle of the
    /// sequence a component is first taken through the transitions asked of it, and then
    /// its step runs, if it is active.
    pub fn add_managed<S, P, F>(
        &mut self,
        component: &'a Component<S>,
        ports: P,
        on_event: F,
    ) -> Result<&mut StageSetup, Error>
    where
        S: Source,
        P: Ports + 'a,
        F: FnMut(Event<'_, '_>, &mut P) -> Result<(), Error> + 'a,
    {
        self.push(component, ports, true, on_event)
    }

    fn push<S, P, F>(
        &mut self,
        component: &'a Component<S>,
        ports: P,
        managed: bool,
        on_event: F,
    ) -> Result<&mut StageSetup, Error>
    where
        S: Source,
        P: Ports + 'a,
        F: FnMut(Event<'_, '_>, &mut P) -> Result<(), Error> + 'a,
    {
        let name = crom_core::names::node_fqn(component.namespace(), component.name())?;
        let make = stage_maker(component, name.clone(), ports, managed, on_event);
        let make: MakeStage<'a> = Box::new(move |schedule, setup| Ok(make(schedule, setup)? as Box<dyn Stage + 'a>));
        self.stages.push((name, StageSetup::default(), make));
        let last = self.stages.len() - 1;
        Ok(&mut self.stages[last].1)
    }

    /// Adds a stage made of `cycle`, which the caller made for its component (the
    /// bindings to other languages, which hold their components behind a lock): its
    /// schedule already says its rate, its deadline and whether it is managed. `name` is
    /// what reports call it.
    #[doc(hidden)]
    pub fn add_cycle<P, F>(&mut self, name: &str, cycle: Cycle, ports: P, on_event: F)
    where
        P: Ports + 'a,
        F: FnMut(Event<'_, '_>, &mut P) -> Result<(), Error> + 'a,
    {
        let make: MakeStage<'a> =
            Box::new(move |_, _| Ok(Box::new(StageOf { cycle, ports, on_event }) as Box<dyn Stage + 'a>));
        self.stages.push((name.to_string(), StageSetup::default(), make));
    }

    // A sequence of what a chain made in the thread that owns it.
    // A sequence of the stages given, as they are (the chain of the calling thread, D-161).
    pub(crate) fn of_stages(stages: Vec<(String, StageSetup, MakeStage<'a>)>, triggers: Vec<crate::Trigger>) -> Self {
        Sequence { stages, triggers, origin: None }
    }

    // Its periods counted from the origin of its run (D-179).
    pub(crate) fn counted_from(mut self, origin: Instant) -> Self {
        self.origin = Some(origin);
        self
    }

    pub(crate) fn from_chain(
        stages: Vec<(String, StageSetup, MakeSendStage<'a>)>,
        triggers: Vec<crate::Trigger>,
    ) -> Self {
        let stages = stages
            .into_iter()
            .map(|(name, setup, make)| {
                let make: MakeStage<'a> =
                    Box::new(move |schedule, setup| Ok(make(schedule, setup)? as Box<dyn Stage + 'a>));
                (name, setup, make)
            })
            .collect();
        Sequence { stages, triggers, origin: None }
    }

    /// How many components it has.
    pub fn len(&self) -> usize {
        self.stages.len()
    }

    /// Whether it has no components.
    pub fn is_empty(&self) -> bool {
        self.stages.is_empty()
    }

    /// Runs the sequence at the rate of `schedule` until it is told to stop: by a step
    /// calling [`Ctx::stop`], by SIGINT or SIGTERM, after [`Schedule::max_cycles`], or by
    /// the first error, which ends the cycle where it happens.
    ///
    /// The state `schedule` starts in is the one its components start in; the sequence
    /// itself always runs.
    pub fn run(self, schedule: Schedule) -> Result<ChainReport, Error> {
        self.run_until(schedule, None, None)
    }

    // Runs it, also until `together` is set: the other activities and chains of a run.
    pub(crate) fn run_until(
        self,
        schedule: Schedule,
        together: Option<&Arc<std::sync::atomic::AtomicBool>>,
        chained: Option<&InChain<'_>>,
    ) -> Result<ChainReport, Error> {
        self.run_whole(schedule, together, chained, None)
    }

    // The same; `alone`, the name of an activity run as a chain of one step, whose whole is
    // made from its contract (`Cycle::pace_alone`) and says what it says under that name.
    pub(crate) fn run_whole(
        self,
        schedule: Schedule,
        together: Option<&Arc<std::sync::atomic::AtomicBool>>,
        chained: Option<&InChain<'_>>,
        alone: Option<&str>,
    ) -> Result<ChainReport, Error> {
        if schedule.on_new_data || schedule.on_request {
            return Err(Error::Cycle {
                name: chained.map_or("sequence", |l| l.name).to_string(),
                reason: "on_new_data and on_request are said on the steps of a chain (StageSetup::on_new_data): it wakes for those that listen"
                    .to_string(),
            });
        }
        let mut stages = Vec::with_capacity(self.stages.len());
        for (name, mut setup, make) in self.stages {
            let name = crom_core::names::Activity::name(&name, setup.cycle.as_deref());
            stages.push((name, make(schedule, &mut setup)?));
        }
        let mut triggers = self.triggers;
        // The triggers by data of an activity, on inputs it does not own or on topics (D-162):
        // watched as those of a chain.
        for (_, stage) in &stages {
            for trigger in stage.cycle().on.iter().filter(|t| t.is_data()) {
                if !triggers.iter().any(|t| t.same(trigger)) {
                    triggers.push(trigger.clone());
                }
            }
        }
        // A stage on the data of its own inputs, or on the requests to its servers: a trigger
        // by data on their topics (D-156, D-161).
        // Which stage each of these triggers is of, to follow its ports when they move.
        let mut own: Vec<(usize, crate::Trigger, Vec<String>)> = Vec::new();
        for (index, (name, stage)) in stages.iter_mut().enumerate() {
            let (inputs, requests) = (stage.cycle().schedule.on_new_data, stage.cycle().schedule.on_request);
            if !inputs && !requests {
                continue;
            }
            let (topics, servers) = own_topics(stage.as_mut(), inputs, requests);
            if requests && servers == 0 {
                return Err(Error::Cycle {
                    name: name.clone(),
                    reason: "on_request, but the stage was given no server".to_string(),
                });
            }
            // Its mailboxes wake it as its topics do: by their bells (D-179).
            let mut bells = Vec::new();
            if inputs {
                stage.each_port(&mut |port| bells.extend(port.wakes_by()));
            }
            for bell in &bells {
                stage.cycle_mut().listen(bell);
            }
            if topics.is_empty() && !bells.is_empty() {
                continue;
            }
            if topics.is_empty() {
                return Err(Error::Cycle {
                    name: name.clone(),
                    reason: "on_new_data, but the stage was given no input or mailbox receiver".to_string(),
                });
            }
            let named: Vec<&str> = topics.iter().map(String::as_str).collect();
            let trigger = crate::trigger::on_topics(&format!("{name}:inputs"), &named)?;
            stage.cycle_mut().listen(&trigger);
            own.push((index, trigger.clone(), topics));
            triggers.push(trigger);
        }
        check_triggers(&triggers, &stages, schedule.period)?;
        // On data without at_most: at most as many runs for data as the sequence has cycles.
        // Woken by requests without at_most: each request as it comes (D-181), and `crom
        // check` cannot bound it until a least gap is declared.
        for (_, stage) in &mut stages {
            let cycle = stage.cycle_mut();
            let most_asked = cycle.rates.as_ref().is_some_and(|rates| rates.most.is_some());
            // One that runs only on data runs each time it comes, unless it says at_most.
            if cycle.on.iter().any(crate::Trigger::is_data)
                && cycle.schedule.at_most.is_none()
                && !most_asked
                && cycle.schedule.clock
                && !cycle.schedule.on_request
            {
                cycle.at_most_every(schedule.period);
            }
        }
        // The shared triggers its stages listen to (D-161): each stage counts their raises, and
        // the sequence sleeps on them too.
        let mut bells: Vec<crate::Trigger> = Vec::new();
        for (_, stage) in &mut stages {
            let shared: Vec<crate::Trigger> = stage.cycle().on.iter().filter(|t| t.is_shared()).cloned().collect();
            for trigger in shared {
                if !bells.iter().any(|b| b.same(&trigger)) {
                    bells.push(trigger.clone());
                }
                let rung = trigger.rung();
                stage.cycle_mut().rang.push((trigger, rung));
            }
        }
        let data = if triggers.iter().any(crate::Trigger::is_data) || !bells.is_empty() {
            let domain = stages.iter().find_map(|(_, stage)| stage.cycle().domain().cloned());
            let Some(domain) = domain else {
                return Err(Error::Cycle {
                    name: "sequence".to_string(),
                    reason: "a trigger by data needs a stage of a component, which says the domain".to_string(),
                });
            };
            let listeners: Vec<(usize, Vec<crate::Trigger>)> =
                stages.iter().enumerate().map(|(i, (_, stage))| (i, stage.cycle().on.clone())).collect();
            // A relative name, as the component of the first stage that listens resolves it.
            let mut resolved = Vec::new();
            for trigger in triggers.iter().filter(|t| t.is_data()) {
                // A trigger on ports watches what they read when the sequence starts (D-162).
                let _ = trigger.ports_moved();
                let first = stages.iter().find(|(_, s)| s.cycle().on.iter().any(|t| t.same(trigger)));
                let component = first.map_or("/", |(name, _)| crom_core::names::Activity::component_of(name));
                let (namespace, node) = crom_core::names::split_fqn(component).unwrap_or(("/", "crom"));
                let topics: Result<Vec<String>, _> =
                    trigger.topics().iter().map(|t| crom_core::names::resolve(namespace, node, t)).collect();
                resolved.push(
                    topics.map_err(|e| Error::Cycle { name: trigger.name().to_string(), reason: e.to_string() })?,
                );
            }
            crate::data_watch::DataWatch::new(&domain, &triggers, &resolved, listeners, bells)?
                .map(|watch| std::sync::Arc::new(std::sync::Mutex::new(watch)))
        } else {
            None
        };
        let mut whole = Cycle::keeping_time(Schedule { start: State::Active, managed: false, ..schedule })?;
        if let Some(origin) = self.origin {
            whole.share_origin(origin);
        }
        if let Some(together) = together {
            whole.end_with(together);
        }
        whole.data = data.clone();
        // What it says is of the chain, or of a sequence known by its first stage.
        let first = stages.first().map_or("", |(name, _)| crom_core::names::Activity::component_of(name));
        whole.label = match chained {
            Some(InChain { name, of }) => chain_trace_name(of.as_ref().map_or(first, |(_, component)| component), name),
            None => chain_trace_name(first, "sequence"),
        };
        // The chain as a whole in `crom trace`, next to its stages: each of its cycles, from
        // the first stage to the last, with its lateness (D-143).
        if let Some(InChain { name, of: Some((domain, component)) }) = chained {
            let trace = TraceWriter::create(
                &domain.trace_dir(),
                &chain_trace_name(component, name),
                crom_shm::DEFAULT_TRACE_CAPACITY,
            );
            whole.trace = Some(trace.map_err(Error::Shm)?);
        }
        // An activity alone keeps its name: what the thread says is said of it (D-167); and
        // its place in the schedule of the system, which its whole keeps.
        if let Some(label) = alone {
            whole.label = label.to_string();
            // The step it runs alone is the last, after the drivers of the run.
            if let Some((_, stage)) = stages.last_mut() {
                whole.take_place(stage.cycle_mut());
            }
        }
        // Of a run: its cycles begin when its components are at work (D-183), as the driver of
        // the run takes them there in another thread.
        if together.is_some() {
            let cycles: Vec<&Cycle> = stages.iter().map(|(_, stage)| stage.cycle()).collect();
            whole.begin_with_components(&cycles);
        }
        // The time of the sequence is the time of its components.
        for (_, stage) in &mut stages {
            whole.lead(stage.cycle());
            // A step of a chain runs by the thread of the chain: its contract says so (D-167).
            // One alone has the contract it was made with, which the whole was made from.
            if alone.is_none() && !stage.is_driver() {
                let chain = chained.map(|l| l.name);
                stage.cycle_mut().step_of(&whole, chain);
            }
            // A chain of a run (D-87): what `crom ps` and the description say of each stage.
            if let Some(InChain { name, .. }) = chained {
                stage.cycle().set_role(&format!("chain {name}"));
                let mut owned: Vec<(&'static str, String)> = Vec::new();
                stage.each_port(&mut |port| owned.push((port.port_kind(), port.port_topic().to_string())));
                let cycle = stage.cycle_mut();
                for (kind, topic) in owned {
                    if let Some(direction) = crate::contract::Direction::from_word(kind) {
                        cycle.contract.own(crate::contract::Own { direction, name: topic });
                    }
                }
                cycle.tell_contract();
            }
        }
        loop {
            match whole.begin(&mut StagePorts(&mut stages))? {
                Begin::Step(_) => {
                    // What was raised in the cycle before is not raised in this one.
                    for trigger in &triggers {
                        trigger.lower();
                    }
                    let mut watch = data.as_ref().map(|d| d.lock().unwrap_or_else(|e| e.into_inner()));
                    if let Some(watch) = watch.as_mut() {
                        watch.begin_cycle();
                    }
                    let mut stop = false;
                    for (index, (_, stage)) in stages.iter_mut().enumerate() {
                        // What is new for it on its triggers by data, as it decides (D-156).
                        if let Some(watch) = watch.as_ref() {
                            watch.arm(index);
                        }
                        let before = stage.cycle().number;
                        stop |= stage.run_once(&whole)?;
                        if let Some(watch) = watch.as_mut() {
                            watch.ran(index, stage.cycle().number != before);
                        }
                    }
                    drop(watch);
                    // Asked in this cycle: it is the last, no period after it is skipped.
                    if stop {
                        whole.stop();
                    }
                    whole.end(&mut ());
                    // What a stage was asked for and waits for its `at_most` wakes the sequence.
                    whole.wake_for_waited = stages
                        .iter()
                        .filter_map(|(_, stage)| stage.cycle().pending.then_some(stage.cycle().waited_until).flatten())
                        .min();
                    // An activity alone that drives the life of its component (a declared
                    // schedule, D-174) ends with it, as a cycle alone does.
                    let finalized = alone.is_some()
                        && stages.iter().any(|(_, s)| s.cycle().drives && s.cycle().state == State::Finalized);
                    if finalized {
                        whole.finish(Stop::Finalized);
                    }
                }
                Begin::Rest => {
                    // Only a sequence with a watch rests: a writer came, and the stages woken
                    // by requests attend their servers now, so that a new client is answered
                    // (its reply topic opened) before their next cycle (D-173).
                    for (_, stage) in &mut stages {
                        if stage.cycle().schedule.on_request {
                            stage.each_port(&mut |port| port.between_cycles());
                        }
                    }
                    // Or a port moved (`crom remap`, or the program), and the watch follows the
                    // topics of its stages and of its triggers on ports now (D-162).
                    for data in data.iter() {
                        let mut watch = data.lock().unwrap_or_else(|e| e.into_inner());
                        for (index, trigger, topics) in &mut own {
                            let cycle = stages[*index].1.cycle();
                            let (inputs, requests) = (cycle.schedule.on_new_data, cycle.schedule.on_request);
                            let (now, _) = own_topics(stages[*index].1.as_mut(), inputs, requests);
                            if now != *topics {
                                watch.retopic(trigger, now.clone());
                                *topics = now;
                            }
                        }
                        for trigger in &triggers {
                            if let Some(now) = trigger.ports_moved() {
                                watch.retopic(trigger, now);
                            }
                        }
                    }
                }
                Begin::Held(_) | Begin::Transition(_) => {}
                Begin::Stop(_) => break,
            }
        }
        let stages = stages.into_iter().map(|(name, stage)| (name, stage.report())).collect();
        Ok(ChainReport { whole: whole.report(), stages })
    }
}

impl<S: Source> Component<S> {
    /// Runs `step` at the rate of `schedule` until it is told to stop.
    ///
    /// Each cycle works on a picture of its inputs: what every input in `ports` held
    /// when the cycle began is what `get` gives during the whole step, however long it
    /// takes and whatever is published meanwhile. The first cycle starts at once and
    /// the following ones at fixed instants, without drift.
    ///
    /// An input with a freshness contract ([`crate::In::set_max_age`]) must have a
    /// value that is recent enough, or the step does not run in that cycle: the
    /// cycle is *held*, and counted. A step therefore never sees stale data on such
    /// an input, and needs no check of its own.
    ///
    /// The run ends when the step calls [`Ctx::stop`], when the process receives
    /// SIGINT or SIGTERM (the cycle in progress finishes first), after
    /// [`Schedule::max_cycles`], or with the first error: from the step, or from
    /// looking at an input.
    ///
    /// ```no_run
    /// # use crom::{Component, Schedule, DynIn, DynOut};
    /// # fn main() -> Result<(), crom::Error> {
    /// # let mut component = Component::new("controller")?;
    /// # let mut scan: DynIn = todo!();
    /// # let mut cmd: DynOut = todo!();
    /// scan.set_max_age(Some(std::time::Duration::from_millis(150)));
    /// let schedule = Schedule::hz(100.0);
    /// component.run(schedule, (&mut scan, &mut cmd), |_ctx, (scan, cmd)| {
    ///     if let Some(reading) = scan.get()? {
    ///         cmd.set(reading)?;
    ///     }
    ///     Ok(())
    /// })?;
    /// # Ok(()) }
    /// ```
    pub fn run<P: Ports>(
        &mut self,
        schedule: Schedule,
        ports: P,
        mut step: impl FnMut(&Ctx<'_>, &mut P) -> Result<(), Error>,
    ) -> Result<RunReport, Error> {
        // Its state to start in and its code for the transitions are the component's
        // (D-161): `start_in` and `on_transition`, as in a run of its activities.
        let (start, code) = self.run_life();
        let managed = code.some();
        self.run_events(schedule.start_in(start).managed(managed), ports, |event, ports| match event {
            Event::Step(ctx) => step(ctx, ports),
            Event::Transition(transition) => code.call(transition).unwrap_or(Ok(())),
        })
    }

    // The cycles of `schedule`, each step and each transition given to `on_event`.
    fn run_events<P: Ports>(
        &mut self,
        schedule: Schedule,
        mut ports: P,
        mut on_event: impl FnMut(Event<'_, '_>, &mut P) -> Result<(), Error>,
    ) -> Result<RunReport, Error> {
        let mut cycle = Cycle::for_component(self, schedule)?;
        // Its one cycle: every topic of it is its own.
        cycle.own_all_of(self);
        // Woken by data or requests too (D-161): an activity of one step in this thread, on the
        // machinery of D-156, with the contract it was made with (D-167).
        if schedule.data_wake().is_some() {
            let label = cycle.label().to_string();
            let whole = cycle.pace_alone(schedule.signals);
            let stage = StageOf::new(cycle, ports, on_event);
            let make: MakeStage<'_> = Box::new(move |_, _| Ok(Box::new(stage) as Box<dyn Stage + '_>));
            let done = Sequence::of_stages(vec![(label.clone(), StageSetup::default(), make)], Vec::new()).run_whole(
                whole,
                None,
                None,
                Some(&label),
            )?;
            return Ok(match done.stages.first() {
                Some((_, step)) => RunReport::of_step(step, &done.whole),
                None => done.whole,
            });
        }
        loop {
            match cycle.begin(&mut ports)? {
                Begin::Step(tick) => {
                    let ctx =
                        Ctx { tick, period: schedule.period, stop: Cell::new(false), trace: cycle.trace.as_ref() };
                    let result = on_event(Event::Step(&ctx), &mut ports);
                    // Asked in this cycle: it is the last, no period after it is skipped.
                    if ctx.stop.get() && result.is_ok() {
                        cycle.stop();
                    }
                    cycle.end(&mut ports);
                    result?;
                }
                Begin::Transition(transition) => {
                    // `crom::refuse` refuses it; any other error is a failure, which ends the run.
                    let accepted = crate::group::run_code(|| on_event(Event::Transition(transition), &mut ports));
                    cycle.transition_done(accepted);
                }
                Begin::Held(_) | Begin::Rest => {}
                Begin::Stop(_) => return Ok(cycle.report()),
            }
        }
    }
}

impl Cycle {
    // The cycles of a step until they end: what an activity does. It follows the life cycle of
    // its component, or drives it with `on_transition` (a declared schedule, D-174).
    pub(crate) fn run_steps<P: Ports + ?Sized>(
        &mut self,
        ports: &mut P,
        step: &mut dyn FnMut(&Ctx<'_>, &mut P) -> Result<(), Error>,
        mut on_transition: Option<&mut crate::activity::OnTransition>,
    ) -> Result<RunReport, Error> {
        let period = self.schedule.period;
        loop {
            match self.begin(ports)? {
                Begin::Step(tick) => {
                    let ctx = Ctx { tick, period, stop: Cell::new(false), trace: self.trace.as_ref() };
                    // Its triggers can be raised in its step, and only there (D-161).
                    self.open_triggers(true);
                    let result = step(&ctx, ports);
                    self.open_triggers(false);
                    // Asked in this cycle: it is the last, no period after it is skipped.
                    if ctx.stop.get() && result.is_ok() {
                        self.stop();
                    }
                    self.end(ports);
                    result?;
                }
                Begin::Transition(transition) => {
                    // `crom::refuse` refuses it; any other error is a failure (9.6).
                    let accepted = crate::group::run_code(|| match on_transition.as_mut() {
                        Some(code) => code(transition),
                        None => Ok(()),
                    });
                    self.transition_done(accepted);
                }
                Begin::Held(_) | Begin::Rest => {}
                Begin::Stop(_) => return Ok(self.report()),
            }
        }
    }

    // Ends these cycles when `together` is set: the other activities of a run (D-87).
    pub(crate) fn end_with(&mut self, together: &Arc<std::sync::atomic::AtomicBool>) {
        self.together = Some(together.clone());
    }

    // What these cycles are called in what is said about them.
    pub(crate) fn label(&self) -> &str {
        &self.label
    }

    // The domain of its component; none for a cycle that only keeps time.
    pub(crate) fn domain(&self) -> Option<&crom_core::domain::Domain> {
        self.audit.as_ref()
    }
}

// Whether a stage of `period` in a sequence of `sequence` can run at most every `gap`.
fn check_gap(gap: Duration, period: Duration, sequence: Duration) -> Result<(), String> {
    if gap > period {
        return Err(format!("at_most is less often than its own rate ({gap:?} against {period:?})"));
    }
    if gap < sequence {
        return Err(format!("at_most is more often than its sequence ({gap:?} against {sequence:?})"));
    }
    Ok(())
}

// What cannot work with the triggers of a sequence is said before anything runs (D-144).
fn check_triggers(
    triggers: &[crate::Trigger],
    stages: &[(String, Box<dyn Stage + '_>)],
    period: Duration,
) -> Result<(), Error> {
    let wrong = |name: &str, reason: String| Err(Error::Cycle { name: name.to_string(), reason });
    // A shared trigger is of a component, between threads (D-161): raised and listened to
    // by whoever says so, as a run checks.
    let own = |trigger: &crate::Trigger| trigger.is_shared() || triggers.iter().any(|t| t.same(trigger));
    let mut raised_so_far: Vec<&crate::Trigger> = Vec::new();
    let mut listened: Vec<&crate::Trigger> = Vec::new();
    for (name, stage) in stages {
        let cycle = stage.cycle();
        for trigger in cycle.raises.iter().chain(&cycle.on) {
            if !own(trigger) {
                return wrong(name, format!("the trigger '{}' is not of this sequence", trigger.name()));
            }
        }
        if let Some(data) = cycle.raises.iter().find(|t| t.is_data()) {
            return wrong(
                name,
                format!(
                    "the trigger '{}' is raised by the core when its topics have new data, not by a step",
                    data.name()
                ),
            );
        }
        // At most counts the runs for data or for a shared trigger, besides those of the clock.
        let on_data = cycle.on.iter().any(|t| t.is_data() || t.is_shared());
        for trigger in &cycle.on {
            if !trigger.is_data() && !trigger.is_shared() && !raised_so_far.iter().any(|t| t.same(trigger)) {
                return wrong(
                    name,
                    format!("it runs on the trigger '{}', which no stage before it raises", trigger.name()),
                );
            }
            listened.push(trigger);
        }
        // A stage that already runs in every cycle may listen too: a trigger changes nothing
        // for it, and a program need not know which of its stages are slower than their chain.
        if let Some(gap) = cycle.schedule.at_most {
            if cycle.on.is_empty() {
                return wrong(name, "at_most without a trigger to run on".to_string());
            }
            // One of the two asked with a function: judged when they are, once both are known.
            // On data, at_most counts the runs for data, besides those of the clock (D-156).
            if cycle.rates.is_none() && !on_data {
                if let Err(reason) = check_gap(gap, cycle.schedule.period, period) {
                    return wrong(name, reason);
                }
            }
        } else if cycle.on.is_empty() && cycle.rates.as_ref().is_some_and(|rates| rates.most.is_some()) {
            return wrong(name, "at_most without a trigger to run on".to_string());
        }
        raised_so_far.extend(cycle.raises.iter());
    }
    for trigger in triggers {
        if !trigger.is_data() && !raised_so_far.iter().any(|t| t.same(trigger)) {
            return wrong(trigger.name(), "a trigger no stage raises".to_string());
        }
        if !listened.iter().any(|t| t.same(trigger)) {
            return wrong(trigger.name(), "a trigger no stage runs on".to_string());
        }
    }
    Ok(())
}

/// A sequence that is a chain of a run: its name and, to trace it as a whole, the domain
/// and the component that runs it.
pub(crate) struct InChain<'a> {
    pub name: &'a str,
    pub of: Option<(&'a crom_core::domain::Domain, &'a str)>,
}

// The topics a stage that runs on its own data or requests watches: of its inputs, of the
// requests to its servers, as its ports say them now; and how many servers it has.
fn own_topics(stage: &mut (dyn Stage + '_), inputs: bool, requests: bool) -> (Vec<String>, usize) {
    let mut topics: Vec<String> = Vec::new();
    let mut servers = 0;
    stage.each_port(&mut |port| {
        let mut found = Vec::new();
        if inputs && port.port_kind() == "input" {
            found.push(port.port_topic().to_string());
        }
        if requests {
            let before = found.len();
            port.request_topics(&mut found);
            servers += usize::from(found.len() > before);
        }
        for topic in found {
            if !topics.contains(&topic) {
                topics.push(topic);
            }
        }
    });
    (topics, servers)
}

/// The name a chain has in `crom trace`, as a whole: `/system:chain.rt` for the chain `rt` of
/// a run of `/system`. No cycle can have it: the name of a cycle has no dot.
pub(crate) fn chain_trace_name(component: &str, name: &str) -> String {
    format!("{component}:chain.{name}")
}

// What a late real-time cycle says of its cause (D-184), written without allocating: "; it
// waited 12 ms for its processor (a thread of more priority, or real-time throttling)", or
// nothing.
struct LateCauseText(Option<(u64, u64)>);

impl std::fmt::Display for LateCauseText {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let Some((cause, ns)) = self.0 else { return Ok(()) };
        let d = DurationText(Duration::from_micros(ns / 1000));
        match cause {
            crom_shm::LATE_PREEMPTED => {
                write!(f, "; it waited {d} for its processor (a thread of more priority, or real-time throttling)")
            }
            crom_shm::LATE_OWN_WORK => write!(f, "; its own work took {d}"),
            crom_shm::LATE_WOKEN_LATE => write!(f, "; it was woken {d} late (the kernel)"),
            _ => Ok(()),
        }
    }
}

// Whether a life cycle reached `start` once: activated once for one that starts active;
// inactive or beyond for one that starts inactive; any other state is reached at once.
fn reached(life: &crate::group::Life, start: State) -> bool {
    // Not while its driver takes it there: an earlier run may have left it further.
    if life.starting() {
        return false;
    }
    match start {
        State::Active => life.activations() > 0,
        State::Inactive => life.state() != State::Unconfigured,
        _ => true,
    }
}

// An instant on the monotonic clock of the store (nanoseconds), as the traces say it. One
// origin for the whole process: every cycle converts with the same pair, so what the traces of
// two cycles say is in the order it happened. An origin per cycle, read as two clocks one after
// the other, put a cycle's spans as far off as its thread was preempted between the two reads
// (a chain's cycle traced as starting after the step it holds, on a loaded machine).
fn mono_ns_of(instant: Instant) -> u64 {
    static ORIGIN: std::sync::OnceLock<(Instant, u64)> = std::sync::OnceLock::new();
    let (at, ns) = *ORIGIN.get_or_init(|| {
        // Both are the monotonic clock: of a few readings, the one read in the shortest window.
        let read = || {
            let before = crom_shm::monotonic_now_ns();
            let at = Instant::now();
            let window = crom_shm::monotonic_now_ns().saturating_sub(before);
            (window, at, before.saturating_add(window / 2))
        };
        let best = (0..4).map(|_| read()).fold(read(), |best, next| if next.0 < best.0 { next } else { best });
        (best.1, best.2)
    });
    match instant.checked_duration_since(at) {
        Some(after) => ns.saturating_add(crom_shm::ns_of(after)),
        None => ns.saturating_sub(crom_shm::ns_of(at.saturating_duration_since(instant))),
    }
}

// The last `within` cycles as bits, the newest lowest, after one that `missed` or not: what a
// reaction to missed deadlines counts (D-82), whatever the clock says.
fn miss_window(window: u64, missed: bool, within: u32) -> u64 {
    let mask = if within >= 64 { u64::MAX } else { (1u64 << within) - 1 };
    ((window << 1) | u64::from(missed)) & mask
}

#[cfg(test)]
mod origin_tests {
    use super::{Cycle, Schedule};
    use std::time::{Duration, Instant};

    // Two cycles made apart say an instant at the same nanosecond, and as far apart as it is
    // (each read its own pair of clocks before: their spans and grids were off by the time its
    // thread was preempted between the two reads).
    #[test]
    fn every_cycle_says_an_instant_at_the_same_nanosecond() {
        let a = Cycle::new(Schedule::every(Duration::from_millis(10))).unwrap();
        std::thread::sleep(Duration::from_millis(2));
        let b = Cycle::new(Schedule::every(Duration::from_millis(10))).unwrap();
        let now = Instant::now();
        for k in 0..100u64 {
            let t = now + Duration::from_micros(k * 37);
            assert_eq!(a.mono_ns(t), b.mono_ns(t));
            assert_eq!(a.mono_ns(t) - a.mono_ns(now), k * 37_000);
        }
        // An instant from before the origin of the process too, after the clock began (a
        // machine of the CI may have started less than an hour ago).
        let back = Duration::from_nanos(b.mono_ns(now) / 2).min(Duration::from_secs(3600));
        if let Some(long_ago) = now.checked_sub(back) {
            assert_eq!(b.mono_ns(now) - b.mono_ns(long_ago), back.as_nanos() as u64);
        }
    }
}

#[cfg(test)]
mod miss_window_tests {
    use super::miss_window;

    // A miss every fifth cycle never makes two in the last three, and a reaction to 2 in 3
    // never comes; two in a row do (D-173: the test of reactions asserted this through the
    // time a machine under load takes, and failed there).
    #[test]
    fn misses_out_of_the_window_do_not_count() {
        let mut window = 0;
        for cycle in 0..60 {
            window = miss_window(window, cycle % 5 == 0, 3);
            assert!(window.count_ones() < 2, "cycle {cycle}: {window:b}");
        }
        window = miss_window(window, true, 3);
        window = miss_window(window, true, 3);
        assert_eq!(window.count_ones(), 2);
        // At most 64 cycles are kept.
        let all = (0..100).fold(0, |w, _| miss_window(w, true, 64));
        assert_eq!(all.count_ones(), 64);
    }
}

#[cfg(test)]
mod activation_tests {
    use super::{Begin, Cycle, Schedule, State, Transition};
    use crate::group::Entry;
    use std::time::Duration;

    // Going active, the steps are let in before the component is seen active: a cycle of
    // another activity that looked in between was held by the activation, and that held
    // cycle took one of its `max_cycles` (a run of 4 that made 3 steps).
    #[test]
    fn a_component_is_seen_active_only_once_its_activation_lets_the_steps_in() {
        let dir = std::path::PathBuf::from(format!("/dev/shm/crom-run-activation-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let domain = crate::Domain::with_dir(7, &dir).unwrap();
        let interfaces = crom_idl::MemorySource::new();
        let component = crate::Component::builder("robot").domain(domain).interfaces(interfaces).build().unwrap();
        let schedule = Schedule::every(Duration::from_millis(1)).managed(true).handle_signals(false);
        let mut cycle = Cycle::for_component(&component, schedule).unwrap();
        let mut seen = Vec::new();
        while seen.len() < 2 {
            if let Begin::Transition(transition) = cycle.begin(&mut ()).unwrap() {
                cycle.finish_transition(true);
                // What a step of another activity finds as soon as the transition is made.
                let life = component.life();
                let entry = life.enter_step();
                if entry == Entry::Entered {
                    life.leave_step();
                }
                seen.push((transition, life.state(), entry));
                // What transition_done does after finishing it.
                cycle.release();
            }
        }
        assert_eq!(
            seen,
            [
                (Transition::Configure, State::Inactive, Entry::Inactive),
                (Transition::Activate, State::Active, Entry::Entered)
            ]
        );
        drop(cycle);
        drop(component);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
