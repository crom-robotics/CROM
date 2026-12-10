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

//! Execution traces of a component: spans with a name, a start and an end, kept in a
//! ring of shared memory that tools read without disturbing whoever writes.
//!
//! The writer never waits and never fails: a new span overwrites the oldest one. No
//! system call and no allocation per span. A reader keeps its own position, so any
//! number of them can follow the same ring; what was overwritten before it was read is
//! counted as lost. Times are on the monotonic clock of the machine (see
//! `monotonic_now_ns`), so the spans of different processes line up.

use crate::error::{Error, Result};
use crate::map::Map;
use crate::proc;
use std::cell::{Cell, RefCell};
use std::fs::OpenOptions;
use std::os::unix::fs::{DirBuilderExt, OpenOptionsExt};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering::SeqCst};

const MAGIC: u32 = 0x5254_5243; // "CRTR"
const VERSION: u32 = 1;
const EXTENSION: &str = "trace";

const OFF_MAGIC: usize = 0;
const OFF_VERSION: usize = 4;
const OFF_PID: usize = 16;
const OFF_START: usize = 24;
const OFF_OWNER_LEN: usize = 32;
const OFF_OWNER: usize = 40;
const OFF_CAPACITY: usize = 304;
const OFF_HEAD: usize = 312;
const OFF_NAMES: usize = 320;
const OFF_NAME_TABLE: usize = 4096;
const NAME_SLOT: usize = 64;
const OFF_RECORDS: usize = OFF_NAME_TABLE + MAX_SPAN_NAMES * NAME_SLOT;
const RECORD_WORDS: usize = 4;
const RECORD_SIZE: usize = RECORD_WORDS * 8;

/// Longest name of the owner of a trace.
pub const MAX_TRACE_OWNER: usize = 255;
/// How many different span names one trace holds.
pub const MAX_SPAN_NAMES: usize = 256;
/// Longest span name, in bytes; longer ones are cut.
pub const MAX_SPAN_NAME: usize = NAME_SLOT - 1;
/// Spans a trace keeps by default: sixteen seconds of a 1 kHz cycle, in half a megabyte.
pub const DEFAULT_TRACE_CAPACITY: usize = 16_384;
const MAX_CAPACITY: usize = 1 << 24;

/// The step of a cycle. Its extra value is when the cycle had to start.
pub const SPAN_STEP: u32 = 0;
/// A cycle that was held: an instant, not a stretch.
pub const SPAN_HELD: u32 = 1;
/// What did not get a name of its own because the table of names was full.
pub const SPAN_OTHER: u32 = 2;
const RESERVED: [&str; 3] = ["step", "held", "(other)"];

fn file_size(capacity: usize) -> usize {
    OFF_RECORDS + capacity * RECORD_SIZE
}

// The longest prefix of `name` that fits, cut at a character boundary.
fn fitted(name: &str) -> &str {
    let mut end = name.len().min(MAX_SPAN_NAME);
    while !name.is_char_boundary(end) {
        end -= 1;
    }
    &name[..end]
}

/// The trace of one component, written by it. The file goes away with it.
pub struct TraceWriter {
    map: Map,
    path: PathBuf,
    capacity: u64,
    // Spans written so far. Only this thread writes; readers see the shared copy.
    head: Cell<u64>,
    names: RefCell<Vec<String>>,
}

impl std::fmt::Debug for TraceWriter {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("TraceWriter").field("path", &self.path).field("spans", &self.head.get()).finish()
    }
}

static NEXT: AtomicU64 = AtomicU64::new(0);

impl TraceWriter {
    /// Creates the trace of `owner` in `dir` (created if missing), keeping the last
    /// `capacity` spans less one (at least two).
    pub fn create(dir: &Path, owner: &str, capacity: usize) -> Result<Self> {
        if owner.is_empty() || owner.len() > MAX_TRACE_OWNER || !(2..=MAX_CAPACITY).contains(&capacity) {
            return Err(Error::InvalidName);
        }
        std::fs::DirBuilder::new().recursive(true).mode(0o700).create(dir).map_err(Error::Io)?;
        let pid = proc::own_pid();
        let path = dir.join(format!("{pid}-{}.{EXTENSION}", NEXT.fetch_add(1, SeqCst)));
        // What a process with our pid left behind long ago is not ours.
        let _ = std::fs::remove_file(&path);
        let file =
            OpenOptions::new().read(true).write(true).create_new(true).mode(0o600).open(&path).map_err(Error::Io)?;
        let size = file_size(capacity);
        let made =
            crate::map::reserve(&file, size as u64).map_err(Error::Io).and_then(|()| Ok(Map::new(&file, size, true)?));
        let map = match made {
            Ok(map) => map,
            Err(e) => {
                let _ = std::fs::remove_file(&path);
                return Err(e);
            }
        };
        let writer =
            TraceWriter { map, path, capacity: capacity as u64, head: Cell::new(0), names: RefCell::new(Vec::new()) };
        writer.word64(OFF_PID).store(u64::from(pid), SeqCst);
        writer.word64(OFF_START).store(proc::start_time(pid).unwrap_or(0), SeqCst);
        writer.word64(OFF_OWNER_LEN).store(owner.len() as u64, SeqCst);
        writer.word64(OFF_CAPACITY).store(capacity as u64, SeqCst);
        // SAFETY: the owner fits before OFF_CAPACITY (checked above), nobody reads it
        // before the magic number is there, and it is never written again.
        unsafe {
            std::ptr::copy_nonoverlapping(owner.as_ptr(), writer.map.ptr().add(OFF_OWNER), owner.len());
        }
        for name in RESERVED {
            writer.add_name(name);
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

    // Appends a name to the table; the caller checked that there is room.
    fn add_name(&self, name: &str) -> u32 {
        let name = fitted(name);
        let mut names = self.names.borrow_mut();
        let index = names.len();
        let slot = OFF_NAME_TABLE + index * NAME_SLOT;
        // SAFETY: the slot lies inside the table (index < MAX_SPAN_NAMES) and the name
        // fits in it; readers only look at slots below the published count.
        unsafe {
            let base = self.map.ptr().add(slot);
            base.write(name.len() as u8);
            std::ptr::copy_nonoverlapping(name.as_ptr(), base.add(1), name.len());
        }
        names.push(name.to_string());
        self.word64(OFF_NAMES).store(names.len() as u64, SeqCst);
        index as u32
    }

    /// The number that stands for `name` in this trace. The first use of a name
    /// registers it (and allocates); afterwards it is a search among the names in use.
    /// When the table is full, everything new is [`SPAN_OTHER`].
    pub fn name_id(&self, name: &str) -> u32 {
        let name = fitted(name);
        if let Some(index) = self.names.borrow().iter().position(|n| n == name) {
            return index as u32;
        }
        if self.names.borrow().len() >= MAX_SPAN_NAMES {
            return SPAN_OTHER;
        }
        self.add_name(name)
    }

    /// Records a span. `extra` is a value of the caller's (for [`SPAN_STEP`], when the
    /// cycle had to start). No system call, no allocation, never waits.
    pub fn record(&self, name_id: u32, start_ns: u64, end_ns: u64, extra: u64) {
        let head = self.head.get();
        let base = OFF_RECORDS + (head % self.capacity) as usize * RECORD_SIZE;
        for (index, value) in [u64::from(name_id), start_ns, end_ns, extra].into_iter().enumerate() {
            self.word64(base + index * 8).store(value, SeqCst);
        }
        // Published only once it is whole.
        self.head.set(head + 1);
        self.word64(OFF_HEAD).store(head + 1, SeqCst);
    }

    /// Where the file is.
    pub fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for TraceWriter {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
    }
}

/// One span, as a reader gets it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Span<'a> {
    /// Its name.
    pub name: &'a str,
    /// The number of that name in its trace ([`SPAN_STEP`], [`SPAN_HELD`], ...).
    pub name_id: u32,
    /// When it started, monotonic nanoseconds.
    pub start_ns: u64,
    /// When it ended.
    pub end_ns: u64,
    /// The extra value its writer gave.
    pub extra: u64,
}

/// A trace followed from outside.
pub struct TraceReader {
    map: Map,
    capacity: u64,
    cursor: u64,
    names: Vec<String>,
    owner: String,
    pid: u32,
    start: u64,
}

impl std::fmt::Debug for TraceReader {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("TraceReader").field("owner", &self.owner).field("pid", &self.pid).finish()
    }
}

impl TraceReader {
    /// Opens a trace file. `None` if it is not a complete trace. Reading starts at the
    /// oldest span the ring still holds.
    pub fn open(path: &Path) -> Result<Option<Self>> {
        let file = match OpenOptions::new().read(true).open(path) {
            Ok(file) => file,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Err(Error::NotFound),
            Err(e) => return Err(Error::Io(e)),
        };
        // Only what the file really holds is mapped: reading past its end would fault.
        let len = usize::try_from(file.metadata().map_err(Error::Io)?.len()).unwrap_or(usize::MAX);
        if len < file_size(1) || len > file_size(MAX_CAPACITY) {
            return Ok(None);
        }
        let map = Map::new(&file, len, false)?;
        // SAFETY: every offset used below is inside the mapping (its length was checked) and
        // aligned, and the word is only read atomically.
        let word32 = |offset: usize| unsafe { map.at::<AtomicU32>(offset) }.load(SeqCst);
        // SAFETY: as above.
        let word64 = |offset: usize| unsafe { map.at::<AtomicU64>(offset) }.load(SeqCst);
        if word32(OFF_MAGIC) != MAGIC || word32(OFF_VERSION) != VERSION {
            return Ok(None);
        }
        let capacity = word64(OFF_CAPACITY);
        let owner_len = usize::try_from(word64(OFF_OWNER_LEN)).unwrap_or(usize::MAX);
        let fits = capacity >= 2 && capacity <= MAX_CAPACITY as u64 && file_size(capacity as usize) <= len;
        let (Ok(pid), true, true) = (u32::try_from(word64(OFF_PID)), fits, (1..=MAX_TRACE_OWNER).contains(&owner_len))
        else {
            return Ok(None);
        };
        let mut owner = vec![0u8; owner_len];
        // SAFETY: the owner lies inside the mapping and is never written once the magic is set.
        unsafe {
            std::ptr::copy_nonoverlapping(map.ptr().add(OFF_OWNER), owner.as_mut_ptr(), owner_len);
        }
        let Ok(owner) = String::from_utf8(owner) else { return Ok(None) };
        let head = word64(OFF_HEAD);
        let start = word64(OFF_START);
        Ok(Some(TraceReader {
            map,
            capacity,
            // The place of the oldest span is the one the writer fills next: it is not counted on.
            cursor: head.saturating_sub(capacity - 1),
            names: Vec::new(),
            owner,
            pid,
            start,
        }))
    }

    /// Name its writer gave: the component.
    pub fn owner(&self) -> &str {
        &self.owner
    }

    /// Process that writes it.
    pub fn pid(&self) -> u32 {
        self.pid
    }

    /// Whether that process is still running.
    pub fn alive(&self) -> bool {
        proc::is_alive(self.pid, self.start)
    }

    fn word64(&self, offset: usize) -> u64 {
        // SAFETY: inside the mapping (the caller keeps offsets within what `open` checked),
        // aligned, only read atomically.
        unsafe { self.map.at::<AtomicU64>(offset) }.load(SeqCst)
    }

    // Brings the names this reader knows in line with the ones published.
    fn refresh_names(&mut self) {
        let published = usize::try_from(self.word64(OFF_NAMES)).unwrap_or(usize::MAX).min(MAX_SPAN_NAMES);
        while self.names.len() < published {
            let slot = OFF_NAME_TABLE + self.names.len() * NAME_SLOT;
            let mut bytes = [0u8; NAME_SLOT];
            // SAFETY: the slot lies inside the mapping and is not written again once published.
            unsafe {
                std::ptr::copy_nonoverlapping(self.map.ptr().add(slot), bytes.as_mut_ptr(), NAME_SLOT);
            }
            let len = usize::from(bytes[0]).min(MAX_SPAN_NAME);
            self.names.push(String::from_utf8_lossy(&bytes[1..=len]).into_owned());
        }
    }

    /// Calls `f` with every span written since the last call, oldest first, and returns
    /// how many were lost: overwritten before this reader got to them.
    pub fn read(&mut self, mut f: impl FnMut(Span<'_>)) -> u64 {
        let mut lost = 0;
        loop {
            let head = self.word64(OFF_HEAD);
            if self.cursor >= head {
                return lost;
            }
            // Of the `capacity` places, the oldest is the one the writer fills next.
            let kept = self.capacity - 1;
            if head - self.cursor > kept {
                lost += head - kept - self.cursor;
                self.cursor = head - kept;
            }
            let base = OFF_RECORDS + (self.cursor % self.capacity) as usize * RECORD_SIZE;
            let words = [self.word64(base), self.word64(base + 8), self.word64(base + 16), self.word64(base + 24)];
            // The writer reuses this place while it writes span `cursor + capacity`:
            // if it got that far meanwhile, what was just read may be a mixture.
            if self.word64(OFF_HEAD) >= self.cursor.saturating_add(self.capacity) {
                lost += 1;
                self.cursor += 1;
                continue;
            }
            self.cursor += 1;
            let name_id = u32::try_from(words[0]).unwrap_or(u32::MAX);
            if name_id as usize >= self.names.len() {
                self.refresh_names();
            }
            // A number without a name can only come from a file that is not a real trace.
            let name = self.names.get(name_id as usize).map_or("(unknown)", String::as_str);
            f(Span { name, name_id, start_ns: words[1], end_ns: words[2], extra: words[3] });
        }
    }
}

/// Every trace of `dir` that could be opened, with its path. A directory that does
/// not exist has none.
pub fn scan_traces(dir: &Path) -> Result<Vec<(PathBuf, TraceReader)>> {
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
        // Gone while we look: not there this time.
        if let Ok(Some(reader)) = TraceReader::open(&path) {
            found.push((path, reader));
        }
    }
    found.sort_by(|a, b| a.0.cmp(&b.0));
    Ok(found)
}
