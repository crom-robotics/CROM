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

use crate::component::Component;
use crate::error::Error;
use crate::io::now_ns;
use crom_idl::Source;
use crom_shm::rt::{self, RealTime};
use crom_shm::{shutdown, CycleStatus, StatusWriter, TraceWriter, CYCLE_HELD, CYCLE_RUNNING, CYCLE_STOPPED};
use std::cell::Cell;
use std::time::{Duration, Instant};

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
}

/// An input or an output, as the cycle of a component sees it. Implemented by the
/// inputs and outputs of this crate.
pub trait Port {
    /// Fixes what the port shows until [`Port::end_cycle`], and tells whether its
    /// freshness contract holds at `now_ns` (nanoseconds since the Unix epoch).
    fn begin_cycle(&mut self, now_ns: i64) -> Result<PortState, Error>;

    /// Lets the port follow its topic again.
    fn end_cycle(&mut self);

    /// Fully qualified topic name.
    fn port_topic(&self) -> &str;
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

impl<P: Port> Ports for &mut P {
    fn each(&mut self, f: &mut dyn FnMut(&mut dyn Port)) {
        f(&mut **self);
    }
}

impl Ports for &mut dyn Port {
    fn each(&mut self, f: &mut dyn FnMut(&mut dyn Port)) {
        f(&mut **self);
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
        impl<$($name: Port),+> Ports for ($(&mut $name,)+) {
            fn each(&mut self, f: &mut dyn FnMut(&mut dyn Port)) {
                $(f(&mut *self.$index);)+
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
}

impl Schedule {
    /// `hz` cycles per second. `None` unless `hz` is a positive number whose period can
    /// be represented (at least one nanosecond, at most a day).
    pub fn hz(hz: f64) -> Option<Self> {
        if !(hz.is_finite() && hz > 0.0) {
            return None;
        }
        let period = 1.0 / hz;
        if !(1e-9..=86_400.0).contains(&period) {
            return None;
        }
        Self::every(Duration::from_secs_f64(period))
    }

    /// One cycle every `period`. `None` for a period of zero or longer than a day.
    pub fn every(period: Duration) -> Option<Self> {
        if period.is_zero() || period > Duration::from_secs(86_400) {
            return None;
        }
        Some(Schedule { period, deadline: None, max_cycles: None, signals: true, realtime: Realtime::Off, cpu: None })
    }

    /// How long a cycle may take, counted from the moment it had to start, before it
    /// is counted as late. By default, the period.
    pub fn deadline(mut self, deadline: Duration) -> Self {
        self.deadline = Some(deadline);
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
    /// The priority is not chosen by hand: it follows from the deadline, the shorter
    /// the higher (see `crom_shm::rt::priority_for`), so that components are ordered
    /// the same way in every process. The system has to allow it (`ulimit -r`, or the
    /// `CAP_SYS_NICE` capability). A real-time step must not block or run without end:
    /// it would keep its processor from everything below it.
    pub fn realtime(mut self, realtime: Realtime) -> Self {
        self.realtime = realtime;
        self
    }

    /// Ties the cycles to one processor, by its number. Only with [`Schedule::realtime`].
    pub fn cpu(mut self, cpu: usize) -> Self {
        self.cpu = Some(cpu);
        self
    }

    /// Time between two cycles.
    pub fn period(&self) -> Duration {
        self.period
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

    /// Number of this cycle, starting at 1. Cycles that were held count.
    pub fn cycle(&self) -> u64 {
        self.tick.cycle
    }

    /// The time of this cycle, nanoseconds since the Unix epoch: the same for the whole step.
    pub fn now_ns(&self) -> i64 {
        self.tick.now_ns
    }

    /// Time between two cycles.
    pub fn period(&self) -> Duration {
        self.period
    }

    /// How long after its scheduled time this cycle started.
    pub fn late(&self) -> Duration {
        self.tick.late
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
    /// SIGINT, SIGTERM or `crom_shm::shutdown::request`.
    Shutdown,
    /// The cycles given to [`Schedule::max_cycles`] were done.
    MaxCycles,
}

/// What happened during a run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RunReport {
    /// Why it ended.
    pub stop: Stop,
    /// Cycles in which the step ran.
    pub steps: u64,
    /// Cycles in which it did not, because an input broke its freshness contract.
    pub held: u64,
    /// Cycles that finished after their deadline.
    pub deadline_misses: u64,
    /// Scheduled cycles that never started because the previous ones took too long.
    pub skipped: u64,
    /// Longest step.
    pub max_step: Duration,
    /// Longest delay between the scheduled start of a cycle and its real start.
    pub max_late: Duration,
    /// The real-time priority the cycles ran with; `None` under ordinary scheduling.
    pub realtime: Option<i32>,
}

/// One cycle that is about to run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tick {
    /// Number of the cycle, starting at 1.
    pub cycle: u64,
    /// The time of the cycle, nanoseconds since the Unix epoch.
    pub now_ns: i64,
    /// How long after its scheduled time it started.
    pub late: Duration,
}

/// What [`Cycle::begin`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Begin {
    /// The step has to run now, and then [`Cycle::end`] has to be called.
    Step(Tick),
    /// An input broke its freshness contract: the cycle was held, and is over.
    Held(Tick),
    /// The run is over.
    Stop(Stop),
}

/// The cycles of a component, one at a time: what [`Component::run`] is made of, for
/// code that has to drive the loop itself (the bindings to other languages do).
///
/// ```no_run
/// # use crom::{Begin, Cycle, Schedule, DynIn};
/// # fn main() -> Result<(), crom::Error> {
/// # let mut scan: DynIn = todo!();
/// let mut cycle = Cycle::new(Schedule::hz(100.0).expect("a valid rate"))?;
/// loop {
///     match cycle.begin(&mut &mut scan)? {
///         Begin::Step(_tick) => {
///             // ... the step ...
///             cycle.end(&mut &mut scan);
///         }
///         Begin::Held(_) => {}
///         Begin::Stop(_) => break,
///     }
/// }
/// # Ok(()) }
/// ```
#[derive(Debug)]
pub struct Cycle {
    schedule: Schedule,
    deadline: Duration,
    report: RunReport,
    number: u64,
    // When the cycle in progress, or the next one, has to start.
    scheduled: Instant,
    // When the step in progress started.
    step: Option<Instant>,
    over: Option<Stop>,
    // Where the monitoring tools read what these cycles are doing.
    status: Option<StatusWriter>,
    last_step: Duration,
    last_late: Duration,
    // Real-time scheduling of the thread that runs the cycles, once it was asked for.
    rt: Option<RealTime>,
    // The execution trace of the component, and the clock of its spans seen from `Instant`.
    trace: Option<TraceWriter>,
    origin: (Instant, u64),
    // Its cycles start when another cycle says: see `begin_within`.
    driven: bool,
}

impl Cycle {
    /// Prepares the cycles of `schedule`; the first one starts at the first [`Cycle::begin`].
    pub fn new(schedule: Schedule) -> Result<Self, Error> {
        if schedule.signals {
            shutdown::install()?;
        }
        Ok(Cycle {
            schedule,
            deadline: schedule.deadline.unwrap_or(schedule.period),
            report: RunReport {
                stop: Stop::Step,
                steps: 0,
                held: 0,
                deadline_misses: 0,
                skipped: 0,
                max_step: Duration::ZERO,
                max_late: Duration::ZERO,
                realtime: None,
            },
            number: 0,
            scheduled: Instant::now(),
            step: None,
            over: None,
            status: None,
            last_step: Duration::ZERO,
            last_late: Duration::ZERO,
            rt: None,
            trace: None,
            origin: (Instant::now(), crom_shm::monotonic_now_ns()),
            driven: false,
        })
    }

    /// Like [`Cycle::new`], for the cycles of `component`: what they do can be seen
    /// from outside while they run (`crom ps`).
    pub fn for_component<S: Source>(component: &Component<S>, schedule: Schedule) -> Result<Self, Error> {
        let mut cycle = Self::new(schedule)?;
        let name = crom_core::names::node_fqn(component.namespace(), component.name())?;
        let writer = StatusWriter::create(&component.domain().status_dir(), &name).map_err(Error::Shm)?;
        cycle.status = Some(writer);
        let trace = TraceWriter::create(&component.domain().trace_dir(), &name, crom_shm::DEFAULT_TRACE_CAPACITY);
        cycle.trace = Some(trace.map_err(Error::Shm)?);
        cycle.publish(CYCLE_RUNNING);
        Ok(cycle)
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
        let since = u64::try_from(instant.saturating_duration_since(self.origin.0).as_nanos()).unwrap_or(u64::MAX);
        self.origin.1.saturating_add(since)
    }

    // Tells the monitoring tools. Words in shared memory: no system call but the clock.
    fn publish(&self, state: u64) {
        let Some(status) = &self.status else { return };
        let ns = |d: Duration| u64::try_from(d.as_nanos()).unwrap_or(u64::MAX);
        status.write(&CycleStatus {
            period_ns: ns(self.schedule.period),
            deadline_ns: ns(self.deadline),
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
        });
    }

    /// Waits until the next cycle has to start and takes the picture of the inputs.
    ///
    /// On [`Begin::Step`] the ports show that picture until [`Cycle::end`]. On an error
    /// (from looking at an input) the cycle did not start and the run is not over: the
    /// caller decides.
    pub fn begin<P: Ports + ?Sized>(&mut self, ports: &mut P) -> Result<Begin, Error> {
        if self.step.is_some() {
            // A step that was never closed is closed here, so that its cycle counts.
            self.end(ports);
        }
        if let Some(stop) = self.over {
            return Ok(Begin::Stop(stop));
        }
        if self.number == 0 && !self.driven {
            // Real time belongs to the thread that runs the cycles: this one.
            if self.rt.is_none() && self.schedule.realtime != Realtime::Off {
                let ns = u64::try_from(self.deadline.as_nanos()).unwrap_or(u64::MAX);
                match RealTime::enter(rt::priority_for(ns), self.schedule.cpu) {
                    Ok(entered) => {
                        self.report.realtime = Some(entered.priority());
                        self.rt = Some(entered);
                    }
                    Err(e) if self.schedule.realtime == Realtime::Required => return Err(Error::Io(e)),
                    // Allowed to go on without it: the report says so.
                    Err(_) => {}
                }
            }
            // The first cycle starts when it is asked for, not when the object was made.
            self.scheduled = Instant::now();
        }
        loop {
            if shutdown::requested() {
                return Ok(self.finish(Stop::Shutdown));
            }
            let left = self.scheduled.saturating_duration_since(Instant::now());
            if left.is_zero() {
                break;
            }
            std::thread::sleep(left.min(SLEEP_SLICE));
        }
        self.number += 1;
        let started = Instant::now();
        let late = started.saturating_duration_since(self.scheduled);
        self.last_late = late;
        self.report.max_late = self.report.max_late.max(late);
        let tick = Tick { cycle: self.number, now_ns: now_ns(), late };

        // The picture of the inputs, and whether their contracts hold.
        let mut state = PortState::Ready;
        let mut failure = None;
        ports.each(&mut |port| match port.begin_cycle(tick.now_ns) {
            Ok(s) => state = state.max(s),
            Err(e) => {
                failure.get_or_insert(e);
            }
        });
        if let Some(e) = failure {
            ports.each(&mut |port| port.end_cycle());
            self.advance(CYCLE_HELD);
            return Err(e);
        }
        if state == PortState::Ready {
            self.step = Some(Instant::now());
            return Ok(Begin::Step(tick));
        }
        ports.each(&mut |port| port.end_cycle());
        self.report.held += 1;
        if let Some(trace) = &self.trace {
            let now = self.mono_ns(started);
            trace.record(crom_shm::SPAN_HELD, now, now, self.mono_ns(self.scheduled));
        }
        self.advance(CYCLE_HELD);
        Ok(Begin::Held(tick))
    }

    /// Like [`Cycle::begin`], for a cycle that is one stage of the cycle in progress of
    /// `whole`: it starts now, with nothing to wait for, and its deadline counts from the
    /// moment the cycle of `whole` had to start. The picture of its inputs is taken now:
    /// it shows what the stages before it published in this same cycle.
    ///
    /// The rate, the real-time scheduling and the end of the run are those of `whole`.
    pub fn begin_within<P: Ports + ?Sized>(&mut self, whole: &Cycle, ports: &mut P) -> Result<Begin, Error> {
        if self.step.is_some() {
            self.end(ports);
        }
        self.driven = true;
        self.scheduled = whole.scheduled;
        self.begin(ports)
    }

    /// Closes the cycle whose step just ran: the ports follow their topics again.
    /// Does nothing if no step is in progress.
    pub fn end<P: Ports + ?Sized>(&mut self, ports: &mut P) {
        ports.each(&mut |port| port.end_cycle());
        let Some(started) = self.step.take() else { return };
        self.last_step = started.elapsed();
        if let Some(trace) = &self.trace {
            let start = self.mono_ns(started);
            let end = start.saturating_add(u64::try_from(self.last_step.as_nanos()).unwrap_or(u64::MAX));
            trace.record(crom_shm::SPAN_STEP, start, end, self.mono_ns(self.scheduled));
        }
        self.report.max_step = self.report.max_step.max(self.last_step);
        self.report.steps += 1;
        self.advance(CYCLE_RUNNING);
    }

    /// Makes the cycle in progress the last one: the next [`Cycle::begin`] says so.
    pub fn stop(&mut self) {
        if self.over.is_none() {
            self.finish(Stop::Step);
        }
    }

    /// What happened so far.
    pub fn report(&self) -> RunReport {
        self.report
    }

    /// Time between two cycles.
    pub fn period(&self) -> Duration {
        self.schedule.period
    }

    fn finish(&mut self, stop: Stop) -> Begin {
        self.over = Some(stop);
        self.report.stop = stop;
        self.publish(CYCLE_STOPPED);
        Begin::Stop(stop)
    }

    // Accounts for the cycle that just finished and schedules the next one.
    fn advance(&mut self, state: u64) {
        let finished = Instant::now();
        if finished.saturating_duration_since(self.scheduled) > self.deadline {
            self.report.deadline_misses += 1;
        }
        if self.over.is_none() && self.schedule.max_cycles.is_some_and(|max| self.number >= max) {
            self.finish(Stop::MaxCycles);
        }
        if self.driven {
            // Whoever drives these cycles says when the next one starts.
            self.publish(if self.over.is_some() { CYCLE_STOPPED } else { state });
            return;
        }
        // The next cycle at its fixed instant; the ones that already passed are not replayed.
        let period = self.schedule.period;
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

// One component of a sequence: its cycles, its ports and its step.
trait Stage {
    // Runs its part of the cycle in progress of `whole`; tells whether it asked to stop.
    fn run_once(&mut self, whole: &Cycle) -> Result<bool, Error>;
    fn report(&self) -> RunReport;
}

struct StageOf<P, F> {
    cycle: Cycle,
    ports: P,
    step: F,
}

impl<P: Ports, F: FnMut(&Ctx<'_>, &mut P) -> Result<(), Error>> Stage for StageOf<P, F> {
    fn run_once(&mut self, whole: &Cycle) -> Result<bool, Error> {
        match self.cycle.begin_within(whole, &mut self.ports)? {
            Begin::Step(tick) => {
                let ctx =
                    Ctx { tick, period: self.cycle.period(), stop: Cell::new(false), trace: self.cycle.trace.as_ref() };
                let result = (self.step)(&ctx, &mut self.ports);
                let stop = ctx.stop.get();
                self.cycle.end(&mut self.ports);
                result.map(|()| stop)
            }
            // The end of the run is the business of the sequence, which sees the same request.
            Begin::Held(_) | Begin::Stop(_) => Ok(false),
        }
    }

    fn report(&self) -> RunReport {
        self.cycle.report()
    }
}

type MakeStage<'a> = Box<dyn FnOnce(Schedule) -> Result<Box<dyn Stage + 'a>, Error> + 'a>;

/// Several components of one process that run one after the other, in a fixed order,
/// in every cycle.
///
/// ```ignore
/// let mut sequence = Sequence::new();
/// sequence.add(&sensor, &mut reading_out, |_, out| out.set(&read()).map(|_| ()))?;
/// sequence.add(&filter, (&mut reading_in, &mut filtered_out), |_, (input, out)| { ... })?;
/// sequence.add(&control, (&mut filtered_in, &mut command), |_, (input, out)| { ... })?;
/// let report = sequence.run(Schedule::hz(100.0).unwrap())?;
/// ```
///
/// Each cycle runs the step of every component in the order they were added, in one
/// thread. A component takes the picture of its inputs right before its own step, so
/// it works on what the components before it published in this very cycle: data
/// crosses the whole sequence in one cycle, with nothing left to chance.
///
/// Each component keeps its own freshness contracts (its step is held if they do not
/// hold; the others still run), its own counters, and its own line in `crom ps` and in
/// `crom trace`. The rate, the deadline, the real-time scheduling and the end of the run
/// are those of the sequence.
#[derive(Default)]
pub struct Sequence<'a> {
    stages: Vec<(String, MakeStage<'a>)>,
}

impl std::fmt::Debug for Sequence<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_list().entries(self.stages.iter().map(|(name, _)| name)).finish()
    }
}

/// What happened during the run of a [`Sequence`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SequenceReport {
    /// The sequence as a whole: why it ended, its cycles, its deadline and its lateness.
    pub whole: RunReport,
    /// Each component, by its name, in the order it ran.
    pub stages: Vec<(String, RunReport)>,
}

impl<'a> Sequence<'a> {
    /// A sequence with nothing in it yet.
    pub fn new() -> Self {
        Sequence { stages: Vec::new() }
    }

    /// Adds a component at the end of the sequence, with its ports and its step, as in
    /// [`Component::run`].
    pub fn add<S, P, F>(&mut self, component: &'a Component<S>, ports: P, step: F) -> Result<(), Error>
    where
        S: Source,
        P: Ports + 'a,
        F: FnMut(&Ctx<'_>, &mut P) -> Result<(), Error> + 'a,
    {
        let name = crom_core::names::node_fqn(component.namespace(), component.name())?;
        let make: MakeStage<'a> = Box::new(move |schedule| {
            let cycle = Cycle::for_component(component, schedule)?;
            Ok(Box::new(StageOf { cycle, ports, step }) as Box<dyn Stage + 'a>)
        });
        self.stages.push((name, make));
        Ok(())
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
    pub fn run(self, schedule: Schedule) -> Result<SequenceReport, Error> {
        // The stages follow the sequence: they neither wait, nor end, nor ask for real time.
        let stage_schedule =
            Schedule { max_cycles: None, signals: false, realtime: Realtime::Off, cpu: None, ..schedule };
        let mut stages = Vec::with_capacity(self.stages.len());
        for (name, make) in self.stages {
            stages.push((name, make(stage_schedule)?));
        }
        let mut whole = Cycle::new(schedule)?;
        loop {
            match whole.begin(&mut ())? {
                Begin::Step(_) => {
                    let mut stop = false;
                    for (_, stage) in &mut stages {
                        stop |= stage.run_once(&whole)?;
                    }
                    whole.end(&mut ());
                    if stop {
                        whole.stop();
                    }
                }
                Begin::Held(_) => {}
                Begin::Stop(_) => break,
            }
        }
        let stages = stages.into_iter().map(|(name, stage)| (name, stage.report())).collect();
        Ok(SequenceReport { whole: whole.report(), stages })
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
    /// let schedule = Schedule::hz(100.0).expect("a valid rate");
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
        mut ports: P,
        mut step: impl FnMut(&Ctx<'_>, &mut P) -> Result<(), Error>,
    ) -> Result<RunReport, Error> {
        let mut cycle = Cycle::for_component(self, schedule)?;
        loop {
            match cycle.begin(&mut ports)? {
                Begin::Step(tick) => {
                    let ctx =
                        Ctx { tick, period: schedule.period, stop: Cell::new(false), trace: cycle.trace.as_ref() };
                    let result = step(&ctx, &mut ports);
                    let stop = ctx.stop.get();
                    cycle.end(&mut ports);
                    result?;
                    if stop {
                        cycle.stop();
                    }
                }
                Begin::Held(_) => {}
                Begin::Stop(_) => return Ok(cycle.report()),
            }
        }
    }
}
