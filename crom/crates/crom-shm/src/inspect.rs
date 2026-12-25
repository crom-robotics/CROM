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

//! Looking at a slot from outside, for monitoring tools.
//!
//! Nothing here takes part in the slot: no reader is registered, no buffer is
//! pinned and no payload is read. Observing a topic does not change it.

use std::collections::BTreeMap;
use std::fs::File;
use std::path::{Path, PathBuf};
use std::sync::atomic::Ordering::{Relaxed, SeqCst};

use crate::error::{Error, Result};
use crate::layout::{
    entry_id, entry_pid, entry_state, BufHeader, DataHeader, Geometry, HazHeader, DATA_MAGIC, ENTRY_ACTIVE,
    ENTRY_WATCHING, HEADER_SIZE, TYPE_HASH_LEN, VERSION,
};
use crate::map::Map;
use crate::proc::{self, Paths};
use crate::protocol::{idx_of, seq_of, NO_HAZARD};
use crate::registry::Registry;
use crate::writer::open_hazard;

/// One registered reader of a slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReaderInfo {
    /// Process of the reader.
    pub pid: u32,
    /// Whether that process is running.
    pub alive: bool,
    /// Buffer it holds pinned, if any.
    pub pinned: Option<u32>,
    /// Whether it is blocked waiting for a publication.
    pub waiting: bool,
    /// Sequence number of the last sample it took (0 if none yet).
    pub read_seq: u64,
    /// Samples it refused because their check did not match (D-110).
    pub rejected: u64,
    /// Pins that had to look again because a publication came in between (Aud-1).
    pub retries: u64,
    /// Messages of the writer's history overwritten before it got to them (D-171, rule 2).
    pub lost: u64,
}

/// The state of a slot at one instant.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SlotInfo {
    /// Type hash the slot was created with.
    pub type_hash: [u8; TYPE_HASH_LEN],
    /// Largest payload in bytes. Zero for a slot whose memory went with its dead writer
    /// (sealed memory, D-113): see [`SlotInfo::gone`].
    pub capacity: usize,
    /// Buffers of the slot.
    pub n_buffers: u32,
    /// Readers it admits at once.
    pub max_readers: u32,
    /// Process of the writer.
    pub writer_pid: u32,
    /// Whether the writer is running and has not closed the slot.
    pub writer_alive: bool,
    /// Sequence number of the newest sample (0 if nothing was published).
    pub seq: u64,
    /// Logical time of the newest sample, as given by the writer.
    pub stamp: i64,
    /// Monotonic time of its publication, in nanoseconds (see [`monotonic_now_ns`]).
    /// Zero, like `stamp` and `len`, when the writer publishes too fast for them to be
    /// read without taking part in the slot; `seq` is exact even then.
    pub write_time: u64,
    /// Size of the newest sample in bytes.
    pub len: usize,
    /// Shared memory the slot takes, in bytes (data segment).
    pub segment_bytes: usize,
    /// Its registered readers.
    pub readers: Vec<ReaderInfo>,
    /// Watchers of the slot (D-156): woken by its publications, they read nothing.
    pub watchers: usize,
}

/// The clock `SlotInfo::write_time` is measured with.
#[must_use]
pub fn monotonic_now_ns() -> u64 {
    proc::monotonic_ns()
}

impl SlotInfo {
    /// Whether its memory went with its writer, which died (sealed memory, D-113): only its
    /// process is known, and nothing of what it wrote.
    #[must_use]
    pub fn gone(&self) -> bool {
        self.capacity == 0
    }
}

/// Reads the state of slot `name` under `base` without taking part in it.
pub fn inspect(base: &Path, name: &str) -> Result<SlotInfo> {
    match open(base, name)? {
        Looked::Gone(info) => Ok(info),
        Looked::Open(mut slot) => Ok(slot.info(&mut proc::is_alive)),
    }
}

/// Follows slots from one look to the next (D-158): each stays mapped while its writer runs
/// and keeps it open, and so does the hazard segment of each of its readers; a look reads
/// them and asks after each process once. What it says is what [`inspect`] says.
pub struct Slots {
    base: PathBuf,
    kept: BTreeMap<String, Opened>,
}

impl std::fmt::Debug for Slots {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Slots").field("base", &self.base).field("kept", &self.kept.len()).finish()
    }
}

impl Slots {
    /// Follows slots under `base`; nothing is opened until the first look.
    #[must_use]
    pub fn new(base: &Path) -> Self {
        Slots { base: base.to_path_buf(), kept: BTreeMap::new() }
    }

    /// The state of each slot of `names`, in order, as [`inspect`] gives it. A slot not
    /// asked for is let go.
    pub fn look(&mut self, names: &[String]) -> Vec<Result<SlotInfo>> {
        let mut known: BTreeMap<(u32, u64), bool> = BTreeMap::new();
        let mut alive = |pid: u32, start: u64| *known.entry((pid, start)).or_insert_with(|| proc::is_alive(pid, start));
        let mut kept = BTreeMap::new();
        let mut out = Vec::with_capacity(names.len());
        for name in names {
            // A slot closed or left by its writer is opened again: another may have its name.
            let held = self.kept.remove(name).filter(|s| s.open_by_writer(&mut alive));
            let mut slot = match held {
                Some(slot) => slot,
                None => match open(&self.base, name) {
                    Ok(Looked::Open(slot)) => slot,
                    Ok(Looked::Gone(info)) => {
                        out.push(Ok(info));
                        continue;
                    }
                    Err(e) => {
                        out.push(Err(e));
                        continue;
                    }
                },
            };
            let info = slot.info(&mut alive);
            if info.writer_alive {
                kept.insert(name.clone(), slot);
            }
            out.push(Ok(info));
        }
        self.kept = kept;
        out
    }
}

// What opening a slot finds: its memory, or only the process of a writer that died with it.
enum Looked {
    Gone(SlotInfo),
    Open(Opened),
}

// A slot opened to be looked at: its data segment, its registry once there is one, and the
// hazard segment of each reader by its entry, with the word the entry had.
struct Opened {
    paths: Paths,
    data: Map,
    geometry: Geometry,
    capacity: usize,
    registry: Option<Registry>,
    hazards: BTreeMap<u32, (u64, Map)>,
}

fn open(base: &Path, name: &str) -> Result<Looked> {
    let paths = Paths::new(base, name)?;
    // The sealed memory of a writer that died: only the process it was is left to say.
    if crate::sealed::dangling(&paths.data()) {
        let writer_pid = crate::sealed::linked_pid(&paths.data()).ok_or(Error::NotFound)?;
        return Ok(Looked::Gone(SlotInfo {
            type_hash: [0; TYPE_HASH_LEN],
            capacity: 0,
            n_buffers: 0,
            max_readers: 0,
            writer_pid,
            writer_alive: false,
            seq: 0,
            stamp: 0,
            write_time: 0,
            len: 0,
            segment_bytes: 0,
            readers: Vec::new(),
            watchers: 0,
        }));
    }
    let file = File::open(paths.data())?;
    let len = usize::try_from(file.metadata()?.len()).map_err(|_| Error::Truncated)?;
    if len < HEADER_SIZE {
        return Err(Error::Truncated);
    }
    let data = Map::new(&file, len, false)?;
    let header = data.view::<DataHeader>(0);
    if header.magic != DATA_MAGIC {
        return Err(Error::BadMagic);
    }
    if header.version != VERSION {
        return Err(Error::BadVersion { found: header.version });
    }
    let capacity = usize::try_from(header.capacity).map_err(|_| Error::Corrupt("capacity out of range"))?;
    let geometry = match header.help_entries {
        0 => Geometry::new(capacity, header.n_buffers),
        readers => Geometry::helped(capacity, header.n_buffers, readers),
    }
    .map_err(Error::Corrupt)?;
    if geometry.total > len {
        return Err(Error::Truncated);
    }
    Ok(Looked::Open(Opened { paths, data, geometry, capacity, registry: None, hazards: BTreeMap::new() }))
}

impl Opened {
    // Whether its writer still runs and keeps it open.
    fn open_by_writer(&self, alive: &mut dyn FnMut(u32, u64) -> bool) -> bool {
        let header = self.data.view::<DataHeader>(0);
        header.closed.load(SeqCst) == 0 && alive(header.writer_pid, header.writer_start)
    }

    fn info(&mut self, alive: &mut dyn FnMut(u32, u64) -> bool) -> SlotInfo {
        let header = self.data.view::<DataHeader>(0);
        let geometry = &self.geometry;
        // The newest buffer is not pinned (that would be taking part): its header is only
        // trusted if `latest` did not move while it was read. With a writer so fast that this
        // never happens in a few tries, the sequence number is still exact and the figures of
        // the sample are reported as unknown (zero) rather than mixed from two samples.
        let mut newest = BufHeader { seq: 0, stamp: 0, write_mono: 0, len: 0, check: 0, meta: 0 };
        for _attempt in 0..64 {
            let word = header.latest.load(SeqCst);
            let (seq, idx) = (seq_of(word), idx_of(word));
            newest = BufHeader { seq, stamp: 0, write_mono: 0, len: 0, check: 0, meta: 0 };
            if seq == 0 || idx >= geometry.n_buffers {
                break;
            }
            // A torn copy is discarded below.
            let read = self.data.read::<BufHeader>(geometry.buf_offset(idx));
            if header.latest.load(SeqCst) == word && read.seq == seq {
                newest = read;
                break;
            }
            std::hint::spin_loop();
        }

        let mut readers = Vec::new();
        let mut watchers = 0;
        // The registry goes away with an orderly close: a closed slot has no readers to show.
        if self.registry.is_none() {
            self.registry = Registry::open(&self.paths.registry(header.nonce), header.nonce).ok();
        }
        let mut max_readers = 0;
        let mut hazards = BTreeMap::new();
        if let Some(registry) = &self.registry {
            max_readers = registry.max_readers();
            for index in 0..max_readers {
                let entry = registry.entry(index);
                let word = entry.word.load(SeqCst);
                // Watchers take no sample (D-156): counted, not listed as readers.
                if entry_state(word) == ENTRY_WATCHING {
                    watchers += 1;
                    continue;
                }
                if entry_state(word) != ENTRY_ACTIVE {
                    continue;
                }
                let pid = entry_pid(word);
                // The segment of the reader the entry still has; another's is opened. A reader
                // may leave between the registry and its segment: it is simply not listed.
                let map = match self.hazards.remove(&index).filter(|(had, _)| *had == word) {
                    Some((_, map)) => map,
                    None => match open_hazard(&self.paths, header.nonce, entry_id(word)) {
                        Ok(map) => map,
                        Err(_) => continue,
                    },
                };
                let hazard = map.view::<HazHeader>(0);
                readers.push(ReaderInfo {
                    pid,
                    alive: alive(pid, entry.start.load(SeqCst)),
                    pinned: match hazard.hazard.load(SeqCst) {
                        NO_HAZARD => None,
                        idx => u32::try_from(idx).ok(),
                    },
                    waiting: hazard.waiting.load(SeqCst) != 0,
                    read_seq: hazard.read_seq.load(Relaxed),
                    rejected: hazard.rejected.load(Relaxed),
                    retries: hazard.retries.load(Relaxed),
                    lost: hazard.lost.load(Relaxed),
                });
                hazards.insert(index, (word, map));
            }
        }
        self.hazards = hazards;
        SlotInfo {
            type_hash: header.type_hash,
            capacity: self.capacity,
            n_buffers: geometry.n_buffers,
            max_readers,
            writer_pid: header.writer_pid,
            writer_alive: self.open_by_writer(alive),
            seq: newest.seq,
            stamp: newest.stamp,
            write_time: newest.write_mono,
            len: usize::try_from(newest.len).unwrap_or(usize::MAX).min(self.capacity),
            segment_bytes: geometry.total,
            readers,
            watchers,
        }
    }
}
