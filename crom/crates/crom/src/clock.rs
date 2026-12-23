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

//! The time of the application: the clock of a domain.
//!
//! Usually it is the clock of the system. In simulation, or while a recording is played
//! back, it is whatever the simulator or the recording say, for every component of the
//! domain at once: the stamps of the messages, the instants of the cycles, the freshness
//! of the inputs and the transforms all go by it, with nothing to set in each component.
//! How long a step takes, and whether it met its deadline, is still measured with the
//! monotonic clock of the machine: computing takes what it takes.

use crate::error::Error;
use crate::time::Time;
use crom_core::domain::Domain;
use crom_shm::{ClockReader, ClockWriter, StatusWatch};
pub use crom_shm::{ClockSource, ClockState};
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::{Arc, Mutex, PoisonError, Weak};
use std::time::{Duration, Instant};

/// The clock of a domain. Cheap to copy around; every copy says the same.
#[derive(Debug, Clone)]
pub struct Clock(Arc<ClockReader>);

// One mapping of the page per domain and process, shared by whatever asks the time.
static OPEN: Mutex<Vec<(PathBuf, Weak<ClockReader>)>> = Mutex::new(Vec::new());

impl Clock {
    /// The clock of `domain`.
    pub fn of(domain: &Domain) -> Result<Self, Error> {
        let base = domain.shm_dir();
        let mut open = OPEN.lock().unwrap_or_else(PoisonError::into_inner);
        open.retain(|(_, reader)| reader.strong_count() > 0);
        if let Some(reader) = open.iter().find(|(path, _)| path == base).and_then(|(_, r)| r.upgrade()) {
            return Ok(Clock(reader));
        }
        let reader = Arc::new(ClockReader::open(base).map_err(Error::Shm)?);
        open.push((base.to_path_buf(), Arc::downgrade(&reader)));
        Ok(Clock(reader))
    }

    /// The time, by the clock of the domain.
    pub fn now(&self) -> Time {
        Time::from_nanoseconds(self.0.now_ns())
    }

    /// Who drives the clock, and what it last said.
    pub fn state(&self) -> ClockState {
        self.0.state()
    }

    /// Who drives the clock.
    pub fn source(&self) -> ClockSource {
        self.0.state().source
    }

    /// How old something stamped at `stamp` is by this clock; zero if the stamp is ahead.
    pub fn age_of(&self, stamp: Time) -> Duration {
        (self.now() - stamp).to_std().unwrap_or_default()
    }

    /// Blocks while the clock says what it said in `seen`, for at most `longest`.
    pub fn wait_change(&self, seen: &ClockState, longest: Duration) -> Result<ClockState, Error> {
        self.0.wait_change(seen, longest).map_err(Error::Shm)
    }

    /// Blocks until the clock says `instant`, its source says something new, or
    /// `longest` goes by; returns what the clock says then. With time that stands still
    /// (a simulator that is paused) it returns after `longest`: the caller looks again.
    pub fn sleep_until(&self, instant: Time, longest: Duration) -> Result<ClockState, Error> {
        self.0.sleep_until(instant.nanoseconds(), longest).map_err(Error::Shm)
    }
}

/// What the daemon of a domain keeps the clock with, whoever publishes `/clock`
/// (`crom clock pin`): without a pin, it follows `/clock` while a node publishes it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Pin {
    /// The clock of the system.
    System,
    /// The one of `/clock`: it stands still at zero until somebody says what time it is.
    Sim,
    /// A world of Gazebo, driven by the daemon in lockstep with the cycles.
    Gazebo(String),
}

impl Pin {
    /// `system`, `sim`, `gazebo` (world `default`), `gazebo <world>` or `gazebo:<world>`;
    /// a world is letters, digits and `_`, not starting with a digit.
    pub fn parse(text: &str) -> Result<Self, Error> {
        let bad = |why: String| Error::Argument(format!("clock pin '{}': {why}", text.trim()));
        match text.trim() {
            "system" => Ok(Pin::System),
            "sim" => Ok(Pin::Sim),
            "gazebo" => Ok(Pin::Gazebo("default".into())),
            other => {
                let Some(world) = other.strip_prefix("gazebo").and_then(|w| w.strip_prefix([':', ' '])) else {
                    return Err(bad("system, sim or gazebo [<world>]".into()));
                };
                let world = world.trim();
                if !Pin::valid_world(world) {
                    return Err(bad(format!(
                        "'{world}' is not the name of a world (letters, digits and '_', not starting with a digit)"
                    )));
                }
                Ok(Pin::Gazebo(world.into()))
            }
        }
    }

    /// Whether `world` can name a world of Gazebo.
    pub fn valid_world(world: &str) -> bool {
        let mut chars = world.chars();
        chars.next().is_some_and(|c| c.is_ascii_alphabetic() || c == '_')
            && chars.all(|c| c.is_ascii_alphanumeric() || c == '_')
    }
}

impl std::fmt::Display for Pin {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Pin::System => f.write_str("system"),
            Pin::Sim => f.write_str("sim"),
            Pin::Gazebo(world) => write!(f, "gazebo {world}"),
        }
    }
}

/// Pins the clock of `domain` for as long as its daemon lives. The daemon is told at once.
/// An error if no daemon serves the domain.
pub fn pin(domain: &Domain, pin: &Pin) -> Result<(), Error> {
    set_pin(domain, Some(pin))
}

/// Takes the pin of the clock of `domain` away: it follows its source again.
pub fn unpin(domain: &Domain) -> Result<(), Error> {
    set_pin(domain, None)
}

fn set_pin(domain: &Domain, pin: Option<&Pin>) -> Result<(), Error> {
    let done = set_pin_asked(domain, pin);
    let detail = pin.map_or_else(|| "unpin".to_string(), |p| format!("pin {p}"));
    let result = crate::audit::result_of(&done);
    crate::audit::note(domain, "clock", "this domain", &detail, &result, &crate::audit::this_process());
    done
}

fn set_pin_asked(domain: &Domain, pin: Option<&Pin>) -> Result<(), Error> {
    if !crate::daemon::held(domain) {
        return Err(Error::Unanswered {
            name: "cromd".into(),
            reason: format!("no cromd serves domain {}: a pin lasts as long as the daemon", domain.id()),
        });
    }
    let path = domain.daemon_clock_pin();
    match pin {
        Some(pin) => crom_shm::files::write_atomic(&path, format!("{pin}\n").as_bytes(), crom_shm::files::Durable::No)?,
        None => match std::fs::remove_file(&path) {
            Err(e) if e.kind() != std::io::ErrorKind::NotFound => return Err(e.into()),
            _ => {}
        },
    }
    // The daemon sleeps until something changes (D-96): told now, not at its next look.
    crate::daemon::tell(domain);
    Ok(())
}

/// The pin of the clock of `domain`, if there is one that can be read.
pub fn pinned(domain: &Domain) -> Option<Pin> {
    Pin::parse(&std::fs::read_to_string(domain.daemon_clock_pin()).ok()?).ok()
}

/// What [`restart`] did: the epoch of the clock before and after.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Restarted {
    /// Before.
    pub before: u32,
    /// After: cycles and buffers start afresh.
    pub after: u32,
}

/// Starts the time of `domain` again, as the system's (`crom fault clock-reset`): for a
/// clock left behind. Refused while a source holds it, and in a domain sealed without
/// `faults: allowed`.
pub fn restart(domain: &Domain) -> Result<Restarted, Error> {
    let done = restart_asked(domain);
    let result = crate::audit::result_of(&done);
    crate::audit::note(domain, "clock", "this domain", "start again", &result, &crate::audit::this_process());
    done
}

fn restart_asked(domain: &Domain) -> Result<Restarted, Error> {
    if let Ok(Some(seal)) = crate::sealed::of_domain(domain) {
        if !seal.faults {
            return Err(Error::Closed {
                reason: "sealed without faults: allowed: its clock cannot be started again".into(),
            });
        }
    }
    // Whoever starts the clock again takes part in the domain: it is made if missing (D-142).
    domain.ensure_private()?;
    let base = domain.shm_dir();
    let before = ClockReader::open(base).map_err(Error::Shm)?.state();
    match ClockWriter::claim(base, ClockSource::System, crom_shm::system_now_ns(), 1.0).map_err(Error::Shm)? {
        // Taken and let go: the time starts again, and is the system's.
        Some(writer) => drop(writer),
        None => {
            return Err(Error::Parameter {
                name: "clock".into(),
                reason: format!(
                    "it is held by its source ({:?}): its time starts again when that source says so",
                    before.source
                ),
            })
        }
    }
    let after = ClockReader::open(base).map(|c| c.state().epoch).unwrap_or(before.epoch);
    Ok(Restarted { before: before.epoch, after })
}

/// The source of time of a domain: a simulator, or whatever plays a recording. While it
/// exists it is the only one; when it is dropped, the clock is the one of the system
/// again.
#[derive(Debug)]
pub struct ClockDriver(ClockWriter);

impl ClockDriver {
    /// Becomes the source of time of `domain`, starting at `now` and going on at
    /// `pace` (1 is real time, 0 is time that only advances when [`ClockDriver::set`]
    /// says so). `Ok(None)` if the clock already has a source.
    pub fn claim(domain: &Domain, source: ClockSource, now: Time, pace: f64) -> Result<Option<Self>, Error> {
        if source == ClockSource::System {
            return Err(Error::Parameter {
                name: "clock".to_string(),
                reason: "the clock of the system needs nobody to drive it".to_string(),
            });
        }
        // The source of time takes part in the domain: it is made if missing (D-142).
        domain.ensure_private()?;
        Ok(ClockWriter::claim(domain.shm_dir(), source, now.nanoseconds(), pace).map_err(Error::Shm)?.map(ClockDriver))
    }

    /// "It is `now`, and time goes on at `pace`." An instant before the one the clock
    /// says is a reset.
    pub fn set(&self, now: Time, pace: f64) {
        self.0.set(now.nanoseconds(), pace);
    }

    /// The same, for a jump that is not the passing of time (a simulator that starts
    /// again, a recording played from its start): cycles and buffers start afresh.
    pub fn reset(&self, now: Time, pace: f64) {
        self.0.reset(now.nanoseconds(), pace);
    }

    /// "It is `now` or later, and time goes on at `pace`": never a reset; if the clock
    /// already says a later instant, it goes on from there.
    pub fn advance(&self, now: Time, pace: f64) {
        self.0.advance(now.nanoseconds(), pace);
    }

    /// Time goes on from what the clock says at this very instant, at another pace: it
    /// neither jumps nor is reset.
    pub fn set_pace(&self, pace: f64) {
        self.0.set_pace(pace);
    }

    /// What the clock it drives says now, and the pace it goes on at.
    pub fn shown(&self) -> (Time, f64) {
        let state = self.0.state();
        (Time::from_nanoseconds(state.at(crom_shm::monotonic_now_ns())), state.pace)
    }
}

/// A source of time that advances step by step, **in lockstep** with the components of
/// the domain: the cycles due at an instant run one at a time, always in the same order
/// (by the name of their component), and time only goes on when all of them have ended.
///
/// What a component computes then depends on what it is given and on nothing else: not
/// on how fast the machine is, nor on which process woke up first. Playing a recording
/// twice gives the same results, bit by bit; and it takes as long as the components need,
/// which may be less than the time that was recorded, or more.
///
/// Who takes part: the components that hand their loop to CROM (`run`, or a [`crate::Cycle`]
/// of theirs). A program with a loop of its own reads and writes when it pleases.
#[derive(Debug)]
pub struct Lockstep {
    // Held from the claim until it is given back (`into_driver`).
    driver: Option<ClockWriter>,
    status_dir: PathBuf,
    watched: BTreeMap<PathBuf, StatusWatch>,
    now_ns: i64,
    patience: Duration,
}

// What the cycles of a component tell a source of time in lockstep: the name of the
// component, the number of its cycles, and when the next one is due.
type Answer = (String, u64, i64);

/// How long a cycle may take to answer the clock, or to end its step, before a source of
/// time in lockstep gives up on it.
pub const DEFAULT_LOCKSTEP_PATIENCE: Duration = Duration::from_secs(10);

impl Lockstep {
    /// Becomes the source of time of `domain`, standing at `now`. `Ok(None)` if the
    /// clock already has a source.
    pub fn claim(domain: &Domain, source: ClockSource, now: Time) -> Result<Option<Self>, Error> {
        if source == ClockSource::System {
            return Err(Error::Parameter {
                name: "clock".to_string(),
                reason: "the clock of the system needs nobody to drive it".to_string(),
            });
        }
        domain.ensure_private()?;
        let Some(driver) =
            ClockWriter::claim_in_lockstep(domain.shm_dir(), source, now.nanoseconds()).map_err(Error::Shm)?
        else {
            return Ok(None);
        };
        Ok(Some(Lockstep::with(driver, domain, now)))
    }

    /// Takes the clock that `driver` drives into lockstep, standing at `now`, without
    /// letting it go: nobody else can take it in between, and no reader sees the clock of
    /// the system for a moment. What follows a simulator does this once it can drive it.
    pub fn take_over(driver: ClockDriver, domain: &Domain, now: Time) -> Self {
        let ClockDriver(writer) = driver;
        // Never back: a clock that went on between two messages of its source (D-148) may
        // be a little ahead of `now`, and taking it over is not a reset.
        writer.advance(now.nanoseconds(), 0.0);
        let now = Time::from_nanoseconds(writer.state().at(crom_shm::monotonic_now_ns()));
        writer.set_lockstep(true);
        Lockstep::with(writer, domain, now)
    }

    /// Lets the cycles run on their own again, and gives back the clock, standing where it
    /// is: the way back of [`Lockstep::take_over`].
    pub fn into_driver(mut self) -> Option<ClockDriver> {
        let writer = self.driver.take()?;
        writer.set_lockstep(false);
        Some(ClockDriver(writer))
    }

    fn with(driver: ClockWriter, domain: &Domain, now: Time) -> Self {
        Lockstep {
            driver: Some(driver),
            status_dir: domain.status_dir(),
            watched: BTreeMap::new(),
            now_ns: now.nanoseconds(),
            patience: DEFAULT_LOCKSTEP_PATIENCE,
        }
    }

    /// How long a cycle may take to answer or to end its step: see
    /// [`DEFAULT_LOCKSTEP_PATIENCE`]. A step that computes for longer needs more.
    pub fn set_patience(&mut self, patience: Duration) {
        self.patience = patience;
    }

    /// The instant the clock stands at.
    pub fn now(&self) -> Time {
        Time::from_nanoseconds(self.now_ns)
    }

    /// Moves the clock to `now`. No cycle runs yet: what belongs to that instant can
    /// be published first, and then [`Lockstep::run_due`] lets the cycles see it. An
    /// instant before the current one is a reset of time.
    pub fn advance(&mut self, now: Time) {
        if let Some(driver) = &self.driver {
            driver.set(now.nanoseconds(), 0.0);
        }
        self.now_ns = now.nanoseconds();
    }

    /// Starts time again at `now`: cycles and buffers start afresh.
    pub fn reset(&mut self, now: Time) {
        if let Some(driver) = &self.driver {
            driver.reset(now.nanoseconds(), 0.0);
        }
        self.now_ns = now.nanoseconds();
    }

    // The cycles of the domain that are running, the new ones included.
    fn look(&mut self) {
        self.watched.retain(|path, watch| path.exists() && watch.alive());
        let Ok(entries) = std::fs::read_dir(&self.status_dir) else { return };
        for path in entries.flatten().map(|e| e.path()) {
            if let std::collections::btree_map::Entry::Vacant(place) = self.watched.entry(path) {
                if let Ok(Some(watch)) = StatusWatch::open(place.key()) {
                    if watch.alive() {
                        place.insert(watch);
                    }
                }
            }
        }
    }

    // Waits until every cycle has told what it makes of what the clock says now.
    // Returns, for each, its number, its name and when its next cycle is due.
    fn answers(&mut self, stop: &dyn Fn() -> bool) -> Result<Option<Vec<Answer>>, Error> {
        let begun = Instant::now();
        loop {
            let Some(driver) = &self.driver else { return Ok(None) };
            let sequence = driver.state().sequence();
            // The bells before looking: an answer that comes while looking is not slept over.
            let bells: Vec<(&crom_shm::StatusWatch, u32)> =
                self.watched.values().filter(|w| w.alive() && !w.stopped()).map(|w| (w, w.bell())).collect();
            let mut found = Vec::with_capacity(self.watched.len());
            let mut missing = None;
            for watch in self.watched.values().filter(|w| w.alive() && !w.stopped()) {
                match watch.acknowledged() {
                    Some((seen, next)) if seen == sequence => found.push((watch.name().to_string(), watch.id(), next)),
                    _ => missing = Some(watch.name().to_string()),
                }
            }
            let Some(missing) = missing else {
                // By name, then by number: the same order every time.
                found.sort();
                return Ok(Some(found));
            };
            if stop() {
                return Ok(None);
            }
            if begun.elapsed() > self.patience {
                return Err(Error::Unanswered {
                    name: missing,
                    reason: format!(
                        "its cycles did not answer the clock in {:?}: lockstep cannot go on",
                        self.patience
                    ),
                });
            }
            // Asleep until one of them answers (D-118 C); a look every 20 ms at most, for a
            // stop, a cycle that died, or a process of before that does not ring.
            crom_shm::wait_rung(&bells, Duration::from_millis(20));
        }
    }

    /// Lets every cycle that is due at the instant the clock stands at run, one at a
    /// time, in the order of the names of their components, and waits for each to end.
    /// Returns the earliest instant at which a cycle is due next (`None` if no component
    /// runs cycles), or `Ok(None)` at once if `stop` says so.
    ///
    /// An error if a cycle does not answer, or does not end its step, within the
    /// patience of this source: time cannot go on without it.
    pub fn run_due(&mut self, stop: &dyn Fn() -> bool) -> Result<Option<Time>, Error> {
        self.look();
        loop {
            let Some(answers) = self.answers(stop)? else { return Ok(None) };
            let Some((_, turn, _)) = answers.iter().find(|(_, _, next)| *next <= self.now_ns) else {
                // Nobody is due now: time can go on, up to whoever is due first.
                return Ok(answers
                    .iter()
                    .map(|(_, _, next)| *next)
                    .filter(|next| *next != i64::MAX)
                    .min()
                    .map(Time::from_nanoseconds));
            };
            // Its turn: when it has run, it tells that its next cycle is later.
            if let Some(driver) = &self.driver {
                driver.grant(*turn);
            }
            self.look();
        }
    }
}

impl Drop for Lockstep {
    fn drop(&mut self) {
        if let Some(driver) = &self.driver {
            driver.set_lockstep(false);
        }
    }
}
