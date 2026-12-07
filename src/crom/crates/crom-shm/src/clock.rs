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

//! The clock of a base directory: the time of the application, the same for every
//! process that uses the directory.
//!
//! It is one page of shared memory. While nobody drives it, it is the clock of the
//! system. Whoever is the source of time (a simulator, a recording that is played)
//! claims the page and says, now and then, "it is this instant, and time goes on at this
//! pace": `now = base + (monotonic now - monotonic then) * pace`. Reading the time is a
//! few loads and one reading of the monotonic clock: no topic, no thread, no callback.

use crate::error::{Error, Result};
use crate::lock::FileLock;
use crate::map::Map;
use crate::{futex, proc};
use std::fs::OpenOptions;
use std::os::unix::fs::{OpenOptionsExt, PermissionsExt};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering::SeqCst};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

const CLOCK_FILE: &str = ".clock";
const CLOCK_LOCK: &str = ".clock.lock";
const CLOCK_SIZE: usize = 64;

// Layout of the page. The first word is both the sequence of a seqlock (odd while the
// source writes) and what readers sleep on.
const SEQ: usize = 0;
const SOURCE: usize = 4;
const EPOCH: usize = 8;
const BASE_LOGICAL: usize = 16;
const BASE_MONO: usize = 24;
const PACE: usize = 32;

/// How many times a reader looks again at a page that is being written before it takes
/// the source for dead and goes by the clock of the system.
const READ_RETRIES: u32 = 10_000;

/// Who says what time it is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClockSource {
    /// The clock of the system.
    System,
    /// A simulator: time advances when the simulator says so.
    Simulation,
    /// A recording that is played back.
    Replay,
}

impl ClockSource {
    fn code(self) -> u32 {
        match self {
            ClockSource::System => 0,
            ClockSource::Simulation => 1,
            ClockSource::Replay => 2,
        }
    }

    fn from_code(code: u32) -> Self {
        match code {
            1 => ClockSource::Simulation,
            2 => ClockSource::Replay,
            _ => ClockSource::System,
        }
    }

    /// Its name: `system`, `sim` or `replay`.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            ClockSource::System => "system",
            ClockSource::Simulation => "sim",
            ClockSource::Replay => "replay",
        }
    }
}

/// What the clock says at one moment.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClockState {
    /// Who drives it.
    pub source: ClockSource,
    /// Changes every time the time is reset: another source, or a jump that is not the
    /// passing of time (a simulator that starts again, a recording played from its start).
    pub epoch: u32,
    /// The instant the source last gave, nanoseconds since the Unix epoch.
    pub base_ns: i64,
    /// The reading of the monotonic clock when it gave it.
    pub base_mono_ns: u64,
    /// How fast time goes on from there: 1 is real time, 0 is time that stands still
    /// until the source speaks again.
    pub pace: f64,
    // The sequence of the page when this was read.
    seq: u32,
}

impl ClockState {
    /// The time at a reading of the monotonic clock.
    #[must_use]
    pub fn at(&self, mono_ns: u64) -> i64 {
        if self.source == ClockSource::System {
            return system_now_ns();
        }
        let elapsed = mono_ns.saturating_sub(self.base_mono_ns) as f64 * self.pace;
        // A pace or an elapsed time that make no sense add nothing.
        let elapsed = if elapsed.is_finite() && elapsed > 0.0 { elapsed.min(i64::MAX as f64) as i64 } else { 0 };
        self.base_ns.saturating_add(elapsed)
    }

    /// How long, by the monotonic clock, until the clock says `logical_ns`; `None` if it
    /// never will unless the source speaks again (time stands still). Zero if it is past.
    #[must_use]
    pub fn until(&self, logical_ns: i64, mono_ns: u64) -> Option<Duration> {
        let left = logical_ns.saturating_sub(self.at(mono_ns));
        if left <= 0 {
            return Some(Duration::ZERO);
        }
        let pace = if self.source == ClockSource::System { 1.0 } else { self.pace };
        if !(pace.is_finite() && pace > 0.0) {
            return None;
        }
        let nanos = left as f64 / pace;
        Some(if nanos >= u64::MAX as f64 { Duration::MAX } else { Duration::from_nanos(nanos.ceil() as u64) })
    }
}

/// The clock of the system, nanoseconds since the Unix epoch.
#[must_use]
pub fn system_now_ns() -> i64 {
    let since = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default();
    i64::try_from(since.as_nanos()).unwrap_or(i64::MAX)
}

fn open(base: &Path, writable: bool) -> Result<Map> {
    std::fs::create_dir_all(base).map_err(Error::Io)?;
    let path = base.join(CLOCK_FILE);
    // Never truncated: the page belongs to everyone already using the directory. A page
    // of zeroes is a clock that nobody drives.
    let file = OpenOptions::new()
        .read(true)
        .write(true)
        .create(true)
        .truncate(false)
        .mode(0o600)
        .open(&path)
        .map_err(Error::Io)?;
    let _ = file.set_permissions(std::fs::Permissions::from_mode(0o600));
    if file.metadata().map_err(Error::Io)?.len() < CLOCK_SIZE as u64 {
        file.set_len(CLOCK_SIZE as u64).map_err(Error::Io)?;
    }
    Ok(Map::new(&file, CLOCK_SIZE, writable)?)
}

fn word(map: &Map, offset: usize) -> &AtomicU32 {
    // SAFETY: the mapping holds CLOCK_SIZE bytes, page aligned; `offset` is one of the
    // constants above, aligned and inside it; the word is only used atomically.
    unsafe { map.at::<AtomicU32>(offset) }
}

fn long(map: &Map, offset: usize) -> &AtomicU64 {
    // SAFETY: as in `word`.
    unsafe { map.at::<AtomicU64>(offset) }
}

// What the page says: a consistent picture of it.
fn state_of(map: &Map) -> ClockState {
    for _ in 0..READ_RETRIES {
        let before = word(map, SEQ).load(SeqCst);
        if before & 1 == 1 {
            std::hint::spin_loop();
            continue;
        }
        let state = ClockState {
            source: ClockSource::from_code(word(map, SOURCE).load(SeqCst)),
            epoch: word(map, EPOCH).load(SeqCst),
            base_ns: long(map, BASE_LOGICAL).load(SeqCst) as i64,
            base_mono_ns: long(map, BASE_MONO).load(SeqCst),
            pace: f64::from_bits(long(map, PACE).load(SeqCst)),
            seq: before,
        };
        if word(map, SEQ).load(SeqCst) == before {
            return state;
        }
    }
    // A source that died in the middle of a word: the clock of the system, until
    // somebody claims the page again.
    ClockState {
        source: ClockSource::System,
        epoch: word(map, EPOCH).load(SeqCst),
        base_ns: 0,
        base_mono_ns: 0,
        pace: 1.0,
        seq: word(map, SEQ).load(SeqCst),
    }
}

fn now_of(map: &Map) -> i64 {
    // Nobody drives it, the usual case: one load and the clock of the system.
    if word(map, SOURCE).load(SeqCst) == 0 {
        return system_now_ns();
    }
    state_of(map).at(proc::monotonic_ns())
}

/// The clock of a base directory, for whoever asks what time it is.
pub struct ClockReader {
    map: Map,
}

impl std::fmt::Debug for ClockReader {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ClockReader").field("state", &self.state()).finish()
    }
}

// SAFETY: the page is only read through atomics.
unsafe impl Sync for ClockReader {}

impl ClockReader {
    /// Opens the clock of `base`, creating it (and the directory) if missing.
    pub fn open(base: &Path) -> Result<Self> {
        Ok(ClockReader { map: open(base, false)? })
    }

    /// What the clock says: a consistent picture of the page.
    #[must_use]
    pub fn state(&self) -> ClockState {
        state_of(&self.map)
    }

    /// The time, nanoseconds since the Unix epoch.
    #[must_use]
    pub fn now_ns(&self) -> i64 {
        now_of(&self.map)
    }

    /// Blocks until the clock says `logical_ns`, the source says something new, or
    /// `longest` goes by. Returns the state of the clock when it woke.
    pub fn sleep_until(&self, logical_ns: i64, longest: Duration) -> Result<ClockState> {
        let state = self.state();
        let Some(left) = state.until(logical_ns, proc::monotonic_ns()) else {
            // Time stands still: only the source can make it reach that instant.
            futex::wait(word(&self.map, SEQ), state.seq, longest).map_err(Error::Io)?;
            return Ok(self.state());
        };
        if !left.is_zero() {
            futex::wait(word(&self.map, SEQ), state.seq, left.min(longest)).map_err(Error::Io)?;
        }
        Ok(self.state())
    }
}

/// The clock of a base directory, for the one source of time that drives it. While it
/// exists nobody else can claim the clock; when it is dropped the clock is the one of the
/// system again.
pub struct ClockWriter {
    map: Map,
    _lock: FileLock,
}

impl std::fmt::Debug for ClockWriter {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ClockWriter").finish_non_exhaustive()
    }
}

fn lock_path(base: &Path) -> PathBuf {
    base.join(CLOCK_LOCK)
}

// Writes the page under the seqlock and wakes whoever sleeps on it.
fn write(map: &Map, source: ClockSource, logical_ns: i64, pace: f64, reset: bool) {
    let seq = word(map, SEQ);
    // Even before, odd while writing, even after: also when the last source died midway.
    let start = seq.load(SeqCst) | 1;
    seq.store(start, SeqCst);
    word(map, SOURCE).store(source.code(), SeqCst);
    if reset {
        word(map, EPOCH).fetch_add(1, SeqCst);
    }
    long(map, BASE_LOGICAL).store(logical_ns as u64, SeqCst);
    long(map, BASE_MONO).store(proc::monotonic_ns(), SeqCst);
    let pace = if pace.is_finite() && pace >= 0.0 { pace } else { 0.0 };
    long(map, PACE).store(pace.to_bits(), SeqCst);
    seq.store(start.wrapping_add(1), SeqCst);
    futex::wake_all(seq);
}

impl ClockWriter {
    /// Becomes the source of time of `base`, starting at `logical_ns` with `pace`.
    /// `Ok(None)` if another source already drives the clock.
    pub fn claim(base: &Path, source: ClockSource, logical_ns: i64, pace: f64) -> Result<Option<Self>> {
        let map = open(base, true)?;
        let Some(lock) = FileLock::try_acquire(&lock_path(base)).map_err(Error::Io)? else {
            return Ok(None);
        };
        write(&map, source, logical_ns, pace, true);
        Ok(Some(ClockWriter { map, _lock: lock }))
    }

    /// "It is `logical_ns`, and time goes on at `pace`": the passing of time. An instant
    /// before the one the clock already says is a reset: see [`ClockWriter::reset`].
    pub fn set(&self, logical_ns: i64, pace: f64) {
        self.put(logical_ns, pace, logical_ns < now_of(&self.map));
    }

    /// The same, for a jump that is not the passing of time: whoever keeps things by
    /// their instant (a buffer of transforms, the next cycle) starts afresh.
    pub fn reset(&self, logical_ns: i64, pace: f64) {
        self.put(logical_ns, pace, true);
    }

    fn put(&self, logical_ns: i64, pace: f64, reset: bool) {
        let source = ClockSource::from_code(word(&self.map, SOURCE).load(SeqCst));
        write(&self.map, source, logical_ns, pace, reset);
    }
}

impl Drop for ClockWriter {
    fn drop(&mut self) {
        // The clock of the system again; the lock goes with the field.
        write(&self.map, ClockSource::System, 0, 1.0, true);
    }
}

/// Gives the clock of `base` back to the system if a source left it claimed and is gone
/// (it was killed). Returns whether that was the case.
pub fn release_abandoned_clock(base: &Path) -> Result<bool> {
    let map = open(base, true)?;
    let claimed = word(&map, SOURCE).load(SeqCst) != 0 || word(&map, SEQ).load(SeqCst) & 1 == 1;
    if !claimed {
        return Ok(false);
    }
    // Whoever holds the lock is alive, or is claiming it right now.
    let Some(_lock) = FileLock::try_acquire(&lock_path(base)).map_err(Error::Io)? else {
        return Ok(false);
    };
    write(&map, ClockSource::System, 0, 1.0, true);
    Ok(true)
}
