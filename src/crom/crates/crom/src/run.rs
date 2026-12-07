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
use crom_shm::shutdown;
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

/// When the step of a component runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Schedule {
    period: Duration,
    deadline: Option<Duration>,
    max_cycles: Option<u64>,
    signals: bool,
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
        Some(Schedule { period, deadline: None, max_cycles: None, signals: true })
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

    /// Time between two cycles.
    pub fn period(&self) -> Duration {
        self.period
    }
}

/// What a step knows about its cycle.
#[derive(Debug)]
pub struct Ctx {
    cycle: u64,
    now_ns: i64,
    period: Duration,
    late: Duration,
    stop: Cell<bool>,
}

impl Ctx {
    /// Number of this cycle, starting at 1. Cycles that were held count.
    pub fn cycle(&self) -> u64 {
        self.cycle
    }

    /// The time of this cycle, nanoseconds since the Unix epoch: the same for the whole step.
    pub fn now_ns(&self) -> i64 {
        self.now_ns
    }

    /// Time between two cycles.
    pub fn period(&self) -> Duration {
        self.period
    }

    /// How long after its scheduled time this cycle started.
    pub fn late(&self) -> Duration {
        self.late
    }

    /// Makes this cycle the last one.
    pub fn stop(&self) {
        self.stop.set(true);
    }
}

/// Why a run ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stop {
    /// The step asked for it with [`Ctx::stop`].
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
        mut step: impl FnMut(&Ctx, &mut P) -> Result<(), Error>,
    ) -> Result<RunReport, Error> {
        if schedule.signals {
            shutdown::install()?;
        }
        let deadline = schedule.deadline.unwrap_or(schedule.period);
        let mut report = RunReport {
            stop: Stop::Step,
            steps: 0,
            held: 0,
            deadline_misses: 0,
            skipped: 0,
            max_step: Duration::ZERO,
            max_late: Duration::ZERO,
        };
        let mut scheduled = Instant::now();
        let mut cycle = 0u64;
        loop {
            if shutdown::requested() {
                report.stop = Stop::Shutdown;
                return Ok(report);
            }
            cycle += 1;
            let started = Instant::now();
            let late = started.saturating_duration_since(scheduled);
            report.max_late = report.max_late.max(late);
            let ctx = Ctx { cycle, now_ns: now_ns(), period: schedule.period, late, stop: Cell::new(false) };

            // The picture of the inputs, and whether their contracts hold.
            let mut state = PortState::Ready;
            let mut failure = None;
            ports.each(&mut |port| match port.begin_cycle(ctx.now_ns) {
                Ok(s) => state = state.max(s),
                Err(e) => {
                    failure.get_or_insert(e);
                }
            });
            let outcome = match failure {
                Some(e) => Err(e),
                None if state == PortState::Ready => {
                    let before = Instant::now();
                    let result = step(&ctx, &mut ports);
                    report.max_step = report.max_step.max(before.elapsed());
                    report.steps += 1;
                    result
                }
                None => {
                    report.held += 1;
                    Ok(())
                }
            };
            ports.each(&mut |port| port.end_cycle());
            outcome?;

            let finished = Instant::now();
            if finished.saturating_duration_since(scheduled) > deadline {
                report.deadline_misses += 1;
            }
            if ctx.stop.get() {
                report.stop = Stop::Step;
                return Ok(report);
            }
            if schedule.max_cycles.is_some_and(|max| cycle >= max) {
                report.stop = Stop::MaxCycles;
                return Ok(report);
            }

            // The next cycle at its fixed instant; the ones that already passed are not replayed.
            scheduled += schedule.period;
            if finished >= scheduled {
                // Whole periods that went by are dropped; the phase of the schedule is kept.
                let behind = finished - scheduled;
                let passed = u64::try_from(behind.as_nanos() / schedule.period.as_nanos()).unwrap_or(u64::MAX);
                report.skipped = report.skipped.saturating_add(passed);
                let jump = u64::try_from(schedule.period.as_nanos()).ok().and_then(|p| p.checked_mul(passed));
                scheduled = match jump {
                    Some(nanos) => scheduled + Duration::from_nanos(nanos),
                    None => finished,
                };
                continue;
            }
            loop {
                let left = scheduled.saturating_duration_since(Instant::now());
                if left.is_zero() || shutdown::requested() {
                    break;
                }
                std::thread::sleep(left.min(SLEEP_SLICE));
            }
        }
    }
}
