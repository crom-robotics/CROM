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

//! What the cycles of a component are doing, written by the component into a small
//! shared file and read by the monitoring tools without disturbing it.
//!
//! The writer updates plain words in mapped memory: no system call and no allocation
//! per cycle. A reader takes a consistent copy (the words are guarded by a counter that
//! is odd while they change) or gives up; it never blocks the writer.

use crate::error::{Error, Result};
use crate::map::Map;
use crate::proc;
use std::fs::OpenOptions;
use std::os::unix::fs::{DirBuilderExt, OpenOptionsExt};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering::SeqCst};

const MAGIC: u32 = 0x5453_5243; // "CRST"
const VERSION: u32 = 2;
const SIZE: usize = 4096;
const EXTENSION: &str = "status";
/// Longest component name a status file holds.
pub const MAX_STATUS_NAME: usize = 255;

const OFF_MAGIC: usize = 0;
const OFF_VERSION: usize = 4;
const OFF_SEQ: usize = 8;
const OFF_PID: usize = 16;
const OFF_START: usize = 24;
const OFF_NAME_LEN: usize = 32;
const OFF_NAME: usize = 40;
const OFF_WORDS: usize = 304;
const WORDS: usize = 14;

/// How a reader tries to get a copy that no update touched, before giving up.
const READ_ATTEMPTS: usize = 64;

/// The cycle in progress, or the last one, ran its step.
pub const CYCLE_RUNNING: u64 = 0;
/// The last cycle was held: an input broke its freshness contract.
pub const CYCLE_HELD: u64 = 1;
/// The cycles are over.
pub const CYCLE_STOPPED: u64 = 2;

/// The cycles of a component at one instant. Times in nanoseconds.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CycleStatus {
    /// Time between two cycles.
    pub period_ns: u64,
    /// How long a cycle may take from its scheduled start.
    pub deadline_ns: u64,
    /// Number of the last cycle.
    pub cycle: u64,
    /// Cycles in which the step ran.
    pub steps: u64,
    /// Cycles held because an input broke its freshness contract.
    pub held: u64,
    /// Cycles that finished after their deadline.
    pub deadline_misses: u64,
    /// Scheduled cycles that never started.
    pub skipped: u64,
    /// Length of the last step.
    pub last_step_ns: u64,
    /// Longest step.
    pub max_step_ns: u64,
    /// How late the last cycle started.
    pub last_late_ns: u64,
    /// Latest start of a cycle after its scheduled time.
    pub max_late_ns: u64,
    /// When this was written, on the monotonic clock (see `monotonic_now_ns`).
    pub updated_mono_ns: u64,
    /// One of `CYCLE_RUNNING`, `CYCLE_HELD`, `CYCLE_STOPPED`.
    pub state: u64,
    /// Real-time priority the cycles run with; zero under ordinary scheduling.
    pub rt_priority: u64,
}

impl CycleStatus {
    fn words(&self) -> [u64; WORDS] {
        [
            self.period_ns,
            self.deadline_ns,
            self.cycle,
            self.steps,
            self.held,
            self.deadline_misses,
            self.skipped,
            self.last_step_ns,
            self.max_step_ns,
            self.last_late_ns,
            self.max_late_ns,
            self.updated_mono_ns,
            self.state,
            self.rt_priority,
        ]
    }

    fn from_words(w: [u64; WORDS]) -> Self {
        CycleStatus {
            period_ns: w[0],
            deadline_ns: w[1],
            cycle: w[2],
            steps: w[3],
            held: w[4],
            deadline_misses: w[5],
            skipped: w[6],
            last_step_ns: w[7],
            max_step_ns: w[8],
            last_late_ns: w[9],
            max_late_ns: w[10],
            updated_mono_ns: w[11],
            state: w[12],
            rt_priority: w[13],
        }
    }
}

/// The status file of one run of cycles. The file goes away with it.
pub struct StatusWriter {
    map: Map,
    path: PathBuf,
}

impl std::fmt::Debug for StatusWriter {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("StatusWriter").field("path", &self.path).finish()
    }
}

static NEXT: AtomicU64 = AtomicU64::new(0);

impl StatusWriter {
    /// Creates the status file of component `name` in `dir` (created if missing).
    pub fn create(dir: &Path, name: &str) -> Result<Self> {
        if name.is_empty() || name.len() > MAX_STATUS_NAME {
            return Err(Error::InvalidName);
        }
        std::fs::DirBuilder::new().recursive(true).mode(0o700).create(dir).map_err(Error::Io)?;
        let pid = proc::own_pid();
        let path = dir.join(format!("{pid}-{}.{EXTENSION}", NEXT.fetch_add(1, SeqCst)));
        // What a process with our pid left behind long ago is not ours.
        let _ = std::fs::remove_file(&path);
        let file =
            OpenOptions::new().read(true).write(true).create_new(true).mode(0o600).open(&path).map_err(Error::Io)?;
        let made = (|| {
            file.set_len(SIZE as u64).map_err(Error::Io)?;
            let map = Map::new(&file, SIZE, true)?;
            Ok::<Map, Error>(map)
        })();
        let map = match made {
            Ok(map) => map,
            Err(e) => {
                let _ = std::fs::remove_file(&path);
                return Err(e);
            }
        };
        let writer = StatusWriter { map, path };
        writer.word64(OFF_PID).store(u64::from(pid), SeqCst);
        writer.word64(OFF_START).store(proc::start_time(pid).unwrap_or(0), SeqCst);
        writer.word64(OFF_NAME_LEN).store(name.len() as u64, SeqCst);
        // SAFETY: the name fits between OFF_NAME and OFF_WORDS (checked above), nobody reads
        // it before the magic number is there, and it is never written again.
        unsafe {
            std::ptr::copy_nonoverlapping(name.as_ptr(), writer.map.ptr().add(OFF_NAME), name.len());
        }
        writer.word32(OFF_VERSION).store(VERSION, SeqCst);
        // Last: a reader takes the file as complete from here on.
        writer.word32(OFF_MAGIC).store(MAGIC, SeqCst);
        Ok(writer)
    }

    fn word32(&self, offset: usize) -> &AtomicU32 {
        // SAFETY: inside the mapping, aligned, and only used atomically.
        unsafe { self.map.at::<AtomicU32>(offset) }
    }

    fn word64(&self, offset: usize) -> &AtomicU64 {
        // SAFETY: inside the mapping, aligned, and only used atomically.
        unsafe { self.map.at::<AtomicU64>(offset) }
    }

    /// Publishes `status`. No system call, no allocation.
    pub fn write(&self, status: &CycleStatus) {
        let seq = self.word32(OFF_SEQ);
        // Odd while the words change.
        seq.fetch_add(1, SeqCst);
        for (index, value) in status.words().into_iter().enumerate() {
            self.word64(OFF_WORDS + index * 8).store(value, SeqCst);
        }
        seq.fetch_add(1, SeqCst);
    }

    /// Where the file is.
    pub fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for StatusWriter {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
    }
}

/// A status file, as a reader finds it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StatusInfo {
    /// Name the component gave.
    pub name: String,
    /// Its process.
    pub pid: u32,
    /// Whether that process is still running.
    pub alive: bool,
    /// What its cycles were doing.
    pub status: CycleStatus,
}

/// Reads one status file. `None` if it is not a complete status file, or if no
/// consistent copy could be taken (its writer kept updating it).
pub fn read_status(path: &Path) -> Result<Option<StatusInfo>> {
    let file = match OpenOptions::new().read(true).open(path) {
        Ok(file) => file,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Err(Error::NotFound),
        Err(e) => return Err(Error::Io(e)),
    };
    // A file that is too short cannot be mapped whole: reading past its end would fault.
    if file.metadata().map_err(Error::Io)?.len() < SIZE as u64 {
        return Ok(None);
    }
    let map = Map::new(&file, SIZE, false)?;
    // SAFETY (all `at` below): inside the mapping, aligned, only read atomically.
    let word32 = |offset: usize| unsafe { map.at::<AtomicU32>(offset) }.load(SeqCst);
    let word64 = |offset: usize| unsafe { map.at::<AtomicU64>(offset) }.load(SeqCst);
    if word32(OFF_MAGIC) != MAGIC || word32(OFF_VERSION) != VERSION {
        return Ok(None);
    }
    let name_len = usize::try_from(word64(OFF_NAME_LEN)).unwrap_or(usize::MAX);
    let (Ok(pid), true) = (u32::try_from(word64(OFF_PID)), (1..=MAX_STATUS_NAME).contains(&name_len)) else {
        return Ok(None);
    };
    let mut name = vec![0u8; name_len];
    // SAFETY: the name lies inside the mapping and is never written once the magic is set.
    unsafe {
        std::ptr::copy_nonoverlapping(map.ptr().add(OFF_NAME), name.as_mut_ptr(), name_len);
    }
    let Ok(name) = String::from_utf8(name) else { return Ok(None) };
    for _ in 0..READ_ATTEMPTS {
        let before = word32(OFF_SEQ);
        if before % 2 == 1 {
            std::hint::spin_loop();
            continue;
        }
        let mut words = [0u64; WORDS];
        for (index, word) in words.iter_mut().enumerate() {
            *word = word64(OFF_WORDS + index * 8);
        }
        if word32(OFF_SEQ) == before {
            let alive = proc::is_alive(pid, word64(OFF_START));
            return Ok(Some(StatusInfo { name, pid, alive, status: CycleStatus::from_words(words) }));
        }
    }
    Ok(None)
}

/// Every status file of `dir` that could be read, with its path. A directory that
/// does not exist has none.
pub fn scan_status(dir: &Path) -> Result<Vec<(PathBuf, StatusInfo)>> {
    let entries = match std::fs::read_dir(dir) {
        Ok(entries) => entries,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(Vec::new()),
        Err(e) => return Err(Error::Io(e)),
    };
    let mut found = Vec::new();
    for entry in entries.flatten() {
        let path = entry.path();
        if path.extension().and_then(|e| e.to_str()) != Some(EXTENSION) {
            continue;
        }
        // Gone or changing while we look: not there this time.
        if let Ok(Some(info)) = read_status(&path) {
            found.push((path, info));
        }
    }
    found.sort_by(|a, b| a.0.cmp(&b.0));
    Ok(found)
}
