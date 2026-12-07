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
use crom_core::domain::Domain;
use crom_shm::{ClockReader, ClockWriter};
pub use crom_shm::{ClockSource, ClockState};
use std::path::PathBuf;
use std::sync::{Arc, Mutex, PoisonError, Weak};
use std::time::Duration;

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

    /// The time, nanoseconds since the Unix epoch.
    pub fn now_ns(&self) -> i64 {
        self.0.now_ns()
    }

    /// Who drives the clock, and what it last said.
    pub fn state(&self) -> ClockState {
        self.0.state()
    }

    /// Who drives the clock.
    pub fn source(&self) -> ClockSource {
        self.0.state().source
    }

    /// How old something stamped at `stamp_ns` is by this clock; zero if the stamp is ahead.
    pub fn age_of(&self, stamp_ns: i64) -> Duration {
        Duration::from_nanos(u64::try_from(self.now_ns().saturating_sub(stamp_ns)).unwrap_or(0))
    }

    /// Blocks until the clock says `logical_ns`, its source says something new, or
    /// `longest` goes by; returns what the clock says then. With time that stands still
    /// (a simulator that is paused) it returns after `longest`: the caller looks again.
    pub fn sleep_until(&self, logical_ns: i64, longest: Duration) -> Result<ClockState, Error> {
        self.0.sleep_until(logical_ns, longest).map_err(Error::Shm)
    }
}

/// The source of time of a domain: a simulator, or whatever plays a recording. While it
/// exists it is the only one; when it is dropped, the clock is the one of the system
/// again.
#[derive(Debug)]
pub struct ClockDriver(ClockWriter);

impl ClockDriver {
    /// Becomes the source of time of `domain`, starting at `now_ns` and going on at
    /// `pace` (1 is real time, 0 is time that only advances when [`ClockDriver::set`]
    /// says so). `Ok(None)` if the clock already has a source.
    pub fn claim(domain: &Domain, source: ClockSource, now_ns: i64, pace: f64) -> Result<Option<Self>, Error> {
        if source == ClockSource::System {
            return Err(Error::Parameter {
                name: "clock".to_string(),
                reason: "the clock of the system needs nobody to drive it".to_string(),
            });
        }
        Ok(ClockWriter::claim(domain.shm_dir(), source, now_ns, pace).map_err(Error::Shm)?.map(ClockDriver))
    }

    /// "It is `now_ns`, and time goes on at `pace`." An instant before the one the clock
    /// says is a reset.
    pub fn set(&self, now_ns: i64, pace: f64) {
        self.0.set(now_ns, pace);
    }

    /// The same, for a jump that is not the passing of time (a simulator that starts
    /// again, a recording played from its start): cycles and buffers start afresh.
    pub fn reset(&self, now_ns: i64, pace: f64) {
        self.0.reset(now_ns, pace);
    }
}
