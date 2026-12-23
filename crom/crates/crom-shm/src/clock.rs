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

const CLOCK_FILE: &str = crate::names::CLOCK;
const CLOCK_LOCK: &str = crate::names::CLOCK_LOCK;
const CLOCK_SIZE: usize = 64;

// Layout of the page. The first word is both the sequence of a seqlock (odd while the
// source writes) and what readers sleep on.
const SEQ: usize = 0;
const SOURCE: usize = 4;
const EPOCH: usize = 8;
const LOCKSTEP: usize = 12;
const BASE_LOGICAL: usize = 16;
const BASE_MONO: usize = 24;
const PACE: usize = 32;
const TURN: usize = 40;

/// How many times in a row a reader looks at a page that is being written before it
/// asks whether its source is still there.
const READ_SPINS: u32 = 2_000;

/// Who says what time it is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClockSource {
    /// The clock of the system.
    System,
    /// A simulator: time advances when the simulator says so.
    Simulation,
    /// A recording that is played back.
    Replay,
    /// The time common to the machines of the domain: the clock of one of them, which
    /// the daemon of this one follows when their clocks are not synchronized.
    Common,
}

impl ClockSource {
    fn code(self) -> u32 {
        match self {
            ClockSource::System => 0,
            ClockSource::Simulation => 1,
            ClockSource::Replay => 2,
            ClockSource::Common => 3,
        }
    }

    fn from_code(code: u32) -> Self {
        match code {
            1 => ClockSource::Simulation,
            2 => ClockSource::Replay,
            3 => ClockSource::Common,
            _ => ClockSource::System,
        }
    }

    /// Its name: `system`, `sim`, `replay` or `common`.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            ClockSource::System => "system",
            ClockSource::Simulation => "sim",
            ClockSource::Replay => "replay",
            ClockSource::Common => "common",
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
    /// Whether the source advances time step by step, waiting for every cycle to end
    /// before the next instant, and letting the cycles of one instant run one at a time.
    pub lockstep: bool,
    /// In lockstep, whose turn it is to run its cycle: the number its status page gives
    /// it. Zero is nobody.
    pub turn: u64,
    // The sequence of the page when this was read.
    seq: u32,
}

impl ClockState {
    /// A number that changes every time the source says something: what the clock said
    /// at two moments is the same if this is.
    #[must_use]
    pub fn sequence(&self) -> u32 {
        self.seq
    }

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

/// Whether the kernel says the clock of the system is synchronized (by NTP, PTP or
/// chrony); `None` where it cannot be asked.
#[must_use]
pub fn system_clock_synchronized() -> Option<bool> {
    crate::sys::clock_synced()
}

/// The clock of the system, nanoseconds since the Unix epoch.
#[must_use]
pub fn system_now_ns() -> i64 {
    signed_ns_of(SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default())
}

/// A span in nanoseconds; beyond what 64 bits hold (584 years), the most they do.
#[must_use]
pub fn ns_of(d: std::time::Duration) -> u64 {
    u64::try_from(d.as_nanos()).unwrap_or(u64::MAX)
}

/// A span in checked nanoseconds; beyond what they hold (292 years), the most they do.
#[must_use]
pub fn signed_ns_of(d: std::time::Duration) -> i64 {
    i64::try_from(d.as_nanos()).unwrap_or(i64::MAX)
}

// Never makes the directory of the domain (D-142).
fn open(base: &Path, writable: bool) -> Result<Map> {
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
        crate::map::reserve(&file, CLOCK_SIZE as u64).map_err(Error::Io)?;
    }
    Ok(Map::new(&file, CLOCK_SIZE, writable)?)
}

fn word(map: &Map, offset: usize) -> &AtomicU32 {
    map.word32(offset)
}

fn long(map: &Map, offset: usize) -> &AtomicU64 {
    map.word64(offset)
}

// What the page says: a consistent picture of it.
// One look at the page: what it says, or `None` while its source is writing it.
fn look(map: &Map) -> Option<ClockState> {
    let before = word(map, SEQ).load(SeqCst);
    if before & 1 == 1 {
        return None;
    }
    let state = ClockState {
        source: ClockSource::from_code(word(map, SOURCE).load(SeqCst)),
        epoch: word(map, EPOCH).load(SeqCst),
        base_ns: long(map, BASE_LOGICAL).load(SeqCst) as i64,
        base_mono_ns: long(map, BASE_MONO).load(SeqCst),
        pace: f64::from_bits(long(map, PACE).load(SeqCst)),
        lockstep: word(map, LOCKSTEP).load(SeqCst) == 1,
        turn: long(map, TURN).load(SeqCst),
        seq: before,
    };
    (word(map, SEQ).load(SeqCst) == before).then_some(state)
}

// What the page says: a consistent picture of it. A source that is writing is waited
// for, however long it is kept off the processor; only one that died in the middle of a
// word (nobody holds the clock any more) is given up on, and then the clock is the one
// of the system until somebody claims the page again.
fn state_of(map: &Map, lock: &Path) -> ClockState {
    loop {
        for _ in 0..READ_SPINS {
            if let Some(state) = look(map) {
                return state;
            }
            std::hint::spin_loop();
        }
        // Still being written after all that: its source lost the processor, or died.
        if !FileLock::is_held(lock).unwrap_or(false) {
            // Dead, unless it finished and left between the two looks.
            return look(map).unwrap_or(ClockState {
                source: ClockSource::System,
                epoch: word(map, EPOCH).load(SeqCst),
                base_ns: 0,
                base_mono_ns: 0,
                pace: 1.0,
                lockstep: false,
                turn: 0,
                seq: word(map, SEQ).load(SeqCst),
            });
        }
        std::thread::yield_now();
    }
}

fn now_of(map: &Map, lock: &Path) -> i64 {
    // Nobody drives it, the usual case: one load and the clock of the system.
    if word(map, SOURCE).load(SeqCst) == 0 {
        return system_now_ns();
    }
    state_of(map, lock).at(proc::monotonic_ns())
}

/// The clock of a base directory, for whoever asks what time it is.
pub struct ClockReader {
    map: Map,
    lock: PathBuf,
}

impl std::fmt::Debug for ClockReader {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ClockReader").field("state", &self.state()).finish()
    }
}

impl ClockReader {
    /// Opens the clock of `base`, creating it if missing (never the directory: D-142).
    pub fn open(base: &Path) -> Result<Self> {
        Ok(ClockReader { map: open(base, false)?, lock: lock_path(base) })
    }

    /// What the clock says: a consistent picture of the page.
    #[must_use]
    pub fn state(&self) -> ClockState {
        state_of(&self.map, &self.lock)
    }

    /// The time, nanoseconds since the Unix epoch.
    #[must_use]
    pub fn now_ns(&self) -> i64 {
        now_of(&self.map, &self.lock)
    }

    /// Blocks while the clock says what it said in `seen`, for at most `longest`.
    pub fn wait_change(&self, seen: &ClockState, longest: Duration) -> Result<ClockState> {
        futex::wait(word(&self.map, SEQ), seen.seq, longest).map_err(Error::Io)?;
        Ok(self.state())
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

// Changes the page under the seqlock and wakes whoever sleeps on it.
fn change(map: &Map, fields: impl FnOnce()) {
    let seq = word(map, SEQ);
    // Even before, odd while writing, even after: also when the last source died midway.
    let start = seq.load(SeqCst) | 1;
    seq.store(start, SeqCst);
    fields();
    seq.store(start.wrapping_add(1), SeqCst);
    futex::wake_all(seq);
}

// Writes what time it is, who says so and how fast it goes on.
fn write(map: &Map, source: ClockSource, logical_ns: i64, pace: f64, reset: bool) {
    change(map, || {
        word(map, SOURCE).store(source.code(), SeqCst);
        if reset {
            word(map, EPOCH).fetch_add(1, SeqCst);
        }
        if source == ClockSource::System {
            // Nobody drives it: nobody waits for anybody.
            word(map, LOCKSTEP).store(0, SeqCst);
        }
        long(map, TURN).store(0, SeqCst);
        long(map, BASE_LOGICAL).store(logical_ns as u64, SeqCst);
        long(map, BASE_MONO).store(proc::monotonic_ns(), SeqCst);
        let pace = if pace.is_finite() && pace >= 0.0 { pace } else { 0.0 };
        long(map, PACE).store(pace.to_bits(), SeqCst);
    });
}

impl ClockWriter {
    /// Becomes the source of time of `base`, starting at `logical_ns` with `pace`.
    /// `Ok(None)` if another source already drives the clock.
    pub fn claim(base: &Path, source: ClockSource, logical_ns: i64, pace: f64) -> Result<Option<Self>> {
        Self::claim_with(base, source, logical_ns, pace, false)
    }

    /// Like [`ClockWriter::claim`], in lockstep from the first moment: no cycle of the
    /// domain runs on its own between the claim and the first turn that is granted.
    pub fn claim_in_lockstep(base: &Path, source: ClockSource, logical_ns: i64) -> Result<Option<Self>> {
        Self::claim_with(base, source, logical_ns, 0.0, true)
    }

    fn claim_with(
        base: &Path,
        source: ClockSource,
        logical_ns: i64,
        pace: f64,
        lockstep: bool,
    ) -> Result<Option<Self>> {
        let map = open(base, true)?;
        let Some(lock) = FileLock::try_acquire(&lock_path(base)).map_err(Error::Io)? else {
            return Ok(None);
        };
        // Before the source is: whoever sees the new source sees how it runs the cycles.
        word(&map, LOCKSTEP).store(u32::from(lockstep), SeqCst);
        write(&map, source, logical_ns, pace, true);
        Ok(Some(ClockWriter { map, _lock: lock }))
    }

    /// "It is `logical_ns`, and time goes on at `pace`": the passing of time. An instant
    /// before the one the clock already says is a reset: see [`ClockWriter::reset`].
    pub fn set(&self, logical_ns: i64, pace: f64) {
        let now = look(&self.map).map_or(i64::MIN, |state| state.at(proc::monotonic_ns()));
        self.put(logical_ns, pace, logical_ns < now);
    }

    /// "It is `logical_ns` or later, and time goes on at `pace`": never a reset. If the
    /// clock already says a later instant it goes on from there. For a source that lets
    /// the clock run between what it is told (D-148).
    pub fn advance(&self, logical_ns: i64, pace: f64) {
        let now = look(&self.map).map_or(i64::MIN, |state| state.at(proc::monotonic_ns()));
        self.put(logical_ns.max(now), pace, false);
    }

    /// Goes on from what it says at this very instant, at another pace: time neither
    /// jumps nor is reset. What follows a reference makes up a difference this way.
    pub fn set_pace(&self, pace: f64) {
        let map = &self.map;
        change(map, || {
            let mono = proc::monotonic_ns();
            let base = long(map, BASE_LOGICAL).load(SeqCst) as i64;
            let base_mono = long(map, BASE_MONO).load(SeqCst);
            let old = f64::from_bits(long(map, PACE).load(SeqCst));
            let elapsed = mono.saturating_sub(base_mono) as f64 * old;
            let elapsed = if elapsed.is_finite() && elapsed > 0.0 { elapsed.min(i64::MAX as f64) as i64 } else { 0 };
            long(map, BASE_LOGICAL).store(base.saturating_add(elapsed) as u64, SeqCst);
            long(map, BASE_MONO).store(mono, SeqCst);
            let pace = if pace.is_finite() && pace >= 0.0 { pace } else { 0.0 };
            long(map, PACE).store(pace.to_bits(), SeqCst);
        });
    }

    /// The same, for a jump that is not the passing of time: whoever keeps things by
    /// their instant (a buffer of transforms, the next cycle) starts afresh.
    pub fn reset(&self, logical_ns: i64, pace: f64) {
        self.put(logical_ns, pace, true);
    }

    /// Turns lockstep on or off: with it, the cycles of the domain wait for their turn
    /// ([`ClockWriter::grant`]) and tell when they are done, so that the source advances
    /// time only when every cycle of an instant has ended.
    pub fn set_lockstep(&self, on: bool) {
        change(&self.map, || {
            word(&self.map, LOCKSTEP).store(u32::from(on), SeqCst);
            long(&self.map, TURN).store(0, SeqCst);
        });
    }

    /// In lockstep, lets the cycle whose status page has this number run; zero is nobody.
    pub fn grant(&self, turn: u64) {
        change(&self.map, || long(&self.map, TURN).store(turn, SeqCst));
    }

    /// What the clock says, as its readers see it.
    #[must_use]
    pub fn state(&self) -> ClockState {
        // Its only writer is not writing while it asks: the first look gives it.
        loop {
            if let Some(state) = look(&self.map) {
                return state;
            }
            std::hint::spin_loop();
        }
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

#[cfg(test)]
mod tests {
    use super::*;

    // A pace that makes no sense adds no time and never makes a sleep wrong.
    // Verifies SR-20.
    #[test]
    fn a_pace_that_makes_no_sense_adds_no_time_and_no_wrong_sleep() {
        const T0: i64 = 1_000_000_000_000;
        let base = ClockState {
            source: ClockSource::Simulation,
            epoch: 1,
            base_ns: T0,
            base_mono_ns: 1_000,
            pace: 1.0,
            lockstep: false,
            turn: 0,
            seq: 0,
        };
        for pace in [f64::NAN, f64::INFINITY, -1.0, 0.0] {
            let state = ClockState { pace, ..base };
            assert_eq!(state.at(1_000 + 1_000_000), T0, "{pace}");
            assert_eq!(state.until(T0 + 1, 1_000), None, "{pace}");
        }
        // So slow that the instant is beyond any wait: the longest wait, not a wrong one.
        let crawling = ClockState { pace: 1e-300, ..base };
        assert_eq!(crawling.until(T0 + 1_000_000_000, 1_000), Some(Duration::MAX));
    }
}
