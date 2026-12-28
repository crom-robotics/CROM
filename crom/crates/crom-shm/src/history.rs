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

//! The last messages of one writer, kept in a ring of shared memory for readers that
//! must not miss any: events, requests, messages for people.
//!
//! A topic holds its latest value; this holds the ones before it too, for as long as
//! they fit. The writer never waits and never fails: a new message overwrites the
//! oldest ones. A reader keeps its own position, copies each message out and checks
//! afterwards that the writer did not get to it meanwhile; what was overwritten before
//! it was read is counted as lost, by the gap in the sequence numbers.

use crate::error::{Error, Result};
use crate::integrity::Check;
use crate::map::Map;
use crate::proc;
use std::cell::Cell;
use std::fs::OpenOptions;
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering::Relaxed, Ordering::SeqCst};

const MAGIC: u32 = 0x4948_5243; // "CRHI"
pub(crate) const VERSION: u32 = 4;
const OFF_MAGIC: usize = 0;
const OFF_VERSION: usize = 4;
const OFF_PID: usize = 16;
const OFF_START: usize = 24;
const OFF_RING: usize = 32;
const OFF_MAX_PAYLOAD: usize = 40;
const OFF_HEAD: usize = 48;
const OFF_TAIL: usize = 56;
const OFF_DATA: usize = 4096;
// A record: its length (or the mark that the rest of the lap is unused), the sequence
// number, the timestamp, its check (D-110), the monotonic time of its publication and the
// header check of that time (D-166), how many numbers its writer had left unused by then
// (D-175), and the payload padded to whole words.
const RECORD_HEADER: u64 = 56;
const SKIP: u64 = u64::MAX;
/// Largest message a history holds.
pub const MAX_HISTORY_PAYLOAD: usize = 1 << 24;
/// Most messages a history is sized for.
pub const MAX_HISTORY_DEPTH: usize = 1 << 16;

fn padded(len: u64) -> u64 {
    (len + 7) & !7
}

/// Where the history of slot `name` of `base` is kept.
pub fn history_path(base: &Path, name: &str) -> Result<PathBuf> {
    Ok(base.join(format!("{}hist", proc::Paths::new(base, name)?.prefix())))
}

fn word(map: &Map, offset: usize) -> &AtomicU64 {
    map.word64(offset)
}

/// The history of one writer, written by it. The file goes away with it.
pub struct HistoryWriter {
    // Its sealed memory (D-113), kept open: readers find it through this descriptor.
    _memory: Option<std::fs::File>,
    map: Map,
    path: PathBuf,
    ring: u64,
    max_payload: u64,
    // Total bytes written so far, and where the oldest message still whole starts.
    head: Cell<u64>,
    tail: Cell<u64>,
}

impl std::fmt::Debug for HistoryWriter {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("HistoryWriter").field("path", &self.path).finish()
    }
}

/// Bytes the history of a slot takes with room for about `depth` messages of `max_payload`
/// bytes: what it adds in the store (D-102). `None` when it cannot be made.
#[must_use]
pub fn history_bytes(max_payload: usize, depth: usize) -> Option<usize> {
    if max_payload == 0 || max_payload > MAX_HISTORY_PAYLOAD || depth == 0 || depth > MAX_HISTORY_DEPTH {
        return None;
    }
    let record = RECORD_HEADER + padded(max_payload as u64);
    // Never less than four of the largest: a reader needs the writer to stay away from what
    // it is copying for two of them.
    let ring = record * (depth as u64 + 1).max(4);
    usize::try_from(OFF_DATA as u64 + ring).ok()
}

impl HistoryWriter {
    /// Creates the history at `path`, with room for about `depth` messages of
    /// `max_payload` bytes (and for more of them when they are smaller).
    pub fn create(path: &Path, max_payload: usize, depth: usize) -> Result<Self> {
        if max_payload == 0 || max_payload > MAX_HISTORY_PAYLOAD || depth == 0 || depth > MAX_HISTORY_DEPTH {
            return Err(Error::InvalidName);
        }
        let size = history_bytes(max_payload, depth).ok_or(Error::InvalidName)?;
        let ring = size as u64 - OFF_DATA as u64;
        let _ = std::fs::remove_file(path);
        // Sealed memory where the system can (D-113), published once whole; a file otherwise.
        let sealed = crate::sealed::on();
        let file = if sealed {
            let name = path.file_name().map_or(String::new(), |n| n.to_string_lossy().into_owned());
            crate::sealed::create(&name, size as u64)?
        } else {
            OpenOptions::new().read(true).write(true).create_new(true).mode(0o600).open(path).map_err(Error::Io)?
        };
        let made = if sealed {
            Map::new(&file, size, true).map_err(Error::from)
        } else {
            crate::map::reserve(&file, size as u64).map_err(Error::Io).and_then(|()| Ok(Map::new(&file, size, true)?))
        };
        let map = match made {
            Ok(map) => map,
            Err(e) => {
                if !sealed {
                    let _ = std::fs::remove_file(path);
                }
                return Err(e);
            }
        };
        let pid = proc::own_pid();
        word(&map, OFF_PID).store(u64::from(pid), SeqCst);
        word(&map, OFF_START).store(proc::start_time(pid).unwrap_or(0), SeqCst);
        word(&map, OFF_RING).store(ring, SeqCst);
        word(&map, OFF_MAX_PAYLOAD).store(max_payload as u64, SeqCst);
        map.word32(OFF_VERSION).store(VERSION, SeqCst);
        // Last: a reader takes the file as complete from here on.
        map.word32(OFF_MAGIC).store(MAGIC, SeqCst);
        let memory = if sealed {
            crate::sealed::seal(&file)?;
            crate::sealed::publish(&file, path)?;
            Some(file)
        } else {
            None
        };
        Ok(HistoryWriter {
            _memory: memory,
            map,
            path: path.to_path_buf(),
            ring,
            max_payload: max_payload as u64,
            head: Cell::new(0),
            tail: Cell::new(0),
        })
    }

    fn at(&self, position: u64) -> &AtomicU64 {
        word(&self.map, OFF_DATA + (position % self.ring) as usize)
    }

    /// Largest message it takes.
    pub fn max_payload(&self) -> usize {
        self.max_payload as usize
    }

    /// Adds a message, with the sequence number and the timestamp its topic gave it.
    /// No system call, no allocation, never waits. A message that is too large is
    /// refused and nothing changes.
    pub fn push(&self, bytes: &[u8], seq: u64, stamp: i64) -> Result<()> {
        self.push_checked(bytes, seq, stamp, Check::NONE, Written::default())
    }

    /// [`HistoryWriter::push`] with the check of the message (D-110) and when its topic
    /// published it, with the header check of its writer (D-166).
    pub fn push_checked(&self, bytes: &[u8], seq: u64, stamp: i64, check: Check, written: Written) -> Result<()> {
        let len = bytes.len() as u64;
        if len > self.max_payload {
            return Err(Error::PayloadTooLarge { len: bytes.len(), capacity: self.max_payload as usize });
        }
        let record = RECORD_HEADER + padded(len);
        let mut start = self.head.get();
        // A record never wraps: what is left of the lap is skipped.
        let left = self.ring - start % self.ring;
        let skip = left < record;
        if skip {
            start += left;
        }
        let end = start + record;
        // The messages this one is going to overwrite stop being the oldest ones first.
        let mut tail = self.tail.get();
        while tail + self.ring < end {
            let length = self.at(tail).load(Relaxed);
            tail += if length == SKIP { self.ring - tail % self.ring } else { RECORD_HEADER + padded(length) };
        }
        if tail != self.tail.get() {
            self.tail.set(tail);
            word(&self.map, OFF_TAIL).store(tail, SeqCst);
        }
        if skip {
            self.at(self.head.get()).store(SKIP, Relaxed);
        }
        self.at(start).store(len, Relaxed);
        self.at(start + 8).store(seq, Relaxed);
        self.at(start + 16).store(stamp as u64, Relaxed);
        self.at(start + 24).store(check.word(), Relaxed);
        self.at(start + 32).store(written.mono, Relaxed);
        self.at(start + 40).store(written.meta, Relaxed);
        self.at(start + 48).store(written.skipped, Relaxed);
        let mut chunks = bytes.chunks_exact(8);
        let mut position = start + RECORD_HEADER;
        for chunk in &mut chunks {
            let mut value = [0u8; 8];
            value.copy_from_slice(chunk);
            self.at(position).store(u64::from_le_bytes(value), Relaxed);
            position += 8;
        }
        let rest = chunks.remainder();
        if !rest.is_empty() {
            let mut value = [0u8; 8];
            value[..rest.len()].copy_from_slice(rest);
            self.at(position).store(u64::from_le_bytes(value), Relaxed);
        }
        // Published only once it is whole.
        self.head.set(end);
        word(&self.map, OFF_HEAD).store(end, SeqCst);
        Ok(())
    }

    /// Where the file is.
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Takes in what the history `old` of writer `before` kept, for writer `after` that takes
    /// over from it (it grew to a new slot): a reader that never saw the old slot (it lived
    /// between two of its looks) still gets all of it. Only what `old` kept intact goes, sealed
    /// again by `after` (D-166).
    pub fn carry(&self, old: &HistoryWriter, before: &crate::Writer, after: &crate::Writer) {
        let Ok(Some(mut past)) = HistoryReader::open(&old.path, true) else { return };
        past.read(|p| {
            if before.header_check(p.seq, p.written.mono) == p.written.meta {
                let written = Written { meta: after.header_check(p.seq, p.written.mono), ..p.written };
                drop(self.push_checked(p.bytes, p.seq, p.stamp, p.check, written));
            }
        });
    }
}

impl Drop for HistoryWriter {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
    }
}

/// When a message of a history was published, by the monotonic clock of the machine, the
/// header check its writer made of it (D-166, see [`crate::integrity::header_check`]), and
/// how many numbers its writer had left unused by then (see [`crate::Writer::skipped`]).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Written {
    /// Monotonic time of the publication.
    pub mono: u64,
    /// Its header check.
    pub meta: u64,
    /// Numbers its writer left unused up to this message: lost before they reached it (D-175).
    pub skipped: u64,
}

/// One message of a history, as a reader gets it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Past<'a> {
    /// The message.
    pub bytes: &'a [u8],
    /// The sequence number its writer gave it.
    pub seq: u64,
    /// Its timestamp.
    pub stamp: i64,
    /// Its check, as its writer left it (D-110).
    pub check: Check,
    /// When it was published, and its header check (D-166).
    pub written: Written,
    /// How many messages of its writer were lost just before it (D-171, rule 2): overwritten
    /// before this reader got to them, or never written by it (`lost_upstream`).
    pub lost: u64,
    /// Of `lost`, how many its writer never had: numbers it left unused because those messages
    /// were lost before they reached it, on the link between machines (D-175).
    pub lost_upstream: u64,
}

/// A history followed from outside.
pub struct HistoryReader {
    map: Map,
    ring: u64,
    max_payload: u64,
    cursor: u64,
    // Sequence number of the last message handed out, and the numbers its writer had skipped then.
    last_seq: Option<u64>,
    last_skipped: Option<u64>,
    scratch: Vec<u8>,
    // How much of `scratch` the last message given fills.
    held: usize,
    pid: u32,
    start: u64,
}

impl std::fmt::Debug for HistoryReader {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("HistoryReader").field("pid", &self.pid).field("cursor", &self.cursor).finish()
    }
}

impl HistoryReader {
    /// Opens the history at `path`. `None` if it is not a complete history. With
    /// `from_oldest` reading starts at the oldest message still there; otherwise, at
    /// the next one to be written.
    pub fn open(path: &Path, from_oldest: bool) -> Result<Option<Self>> {
        // Sealed memory, where the system seals (D-113); what is not is not a history.
        let name = path.file_name().map_or(String::new(), |n| n.to_string_lossy().into_owned());
        let (file, sealed_by) = match crate::sealed::open(path, &name) {
            Ok(opened) => opened,
            Err(Error::Corrupt(_)) => return Ok(None),
            Err(e) => return Err(e),
        };
        // Only what the file really holds is mapped: reading past its end would fault.
        let len = file.metadata().map_err(Error::Io)?.len();
        if len < OFF_DATA as u64 + 4 * RECORD_HEADER || len > (1 << 40) {
            return Ok(None);
        }
        let map = Map::new(&file, len as usize, false)?;
        let (magic, version) = (map.word32(OFF_MAGIC).load(SeqCst), map.word32(OFF_VERSION).load(SeqCst));
        if magic != MAGIC || version != VERSION {
            return Ok(None);
        }
        let (ring, max_payload) = (word(&map, OFF_RING).load(SeqCst), word(&map, OFF_MAX_PAYLOAD).load(SeqCst));
        let record = RECORD_HEADER + padded(max_payload.min(MAX_HISTORY_PAYLOAD as u64));
        let sane = max_payload >= 1
            && max_payload <= MAX_HISTORY_PAYLOAD as u64
            && ring % 8 == 0
            && ring >= 4 * record
            && OFF_DATA as u64 + ring <= len;
        let (Ok(pid), true) = (u32::try_from(word(&map, OFF_PID).load(SeqCst)), sane) else { return Ok(None) };
        // The memory of the process the history says wrote it, not of another.
        if sealed_by.is_some_and(|by| by != pid) {
            return Ok(None);
        }
        let start = word(&map, OFF_START).load(SeqCst);
        let cursor = word(&map, if from_oldest { OFF_TAIL } else { OFF_HEAD }).load(SeqCst);
        let mut reader = HistoryReader {
            map,
            ring,
            max_payload,
            cursor,
            last_seq: None,
            last_skipped: None,
            scratch: vec![0; padded(max_payload) as usize],
            held: 0,
            pid,
            start,
        };
        // What comes before the first message it can read is not its loss; what is
        // overwritten from it on is.
        reader.last_seq = reader.peek_seq().map(|seq| seq.saturating_sub(1));
        Ok(Some(reader))
    }

    // The number of the message at the cursor, if one is there whole.
    fn peek_seq(&self) -> Option<u64> {
        let mut position = self.cursor;
        // A lap mark at most once: the message is at the start of the next lap.
        for _ in 0..2 {
            if position >= word(&self.map, OFF_HEAD).load(SeqCst) || position % 8 != 0 || !self.intact(position) {
                return None;
            }
            let length = self.at(position);
            if length == SKIP {
                position += self.ring - position % self.ring;
                continue;
            }
            let seq = self.at(position + 8);
            return (length <= self.max_payload && self.intact(position)).then_some(seq);
        }
        None
    }

    /// Says that the messages up to `seq` were written before this reader came: from the
    /// next one on, what is overwritten before it is read is lost. Nothing if it already
    /// knows where it starts (it found a message when it opened, or it read one).
    pub fn expect_after(&mut self, seq: u64) {
        self.last_seq.get_or_insert(seq);
    }

    /// Its writer took over from one this reader read up to message `seq` (a writer that grew
    /// to a new slot): the numbers up to it are not lost, wherever the reader started here.
    pub fn continue_after(&mut self, seq: u64) {
        self.last_seq = Some(seq);
        self.last_skipped = None;
    }

    /// Process that writes it.
    pub fn pid(&self) -> u32 {
        self.pid
    }

    /// How many of its largest messages it keeps: about the depth it was made with.
    pub fn depth(&self) -> u64 {
        (self.ring / (RECORD_HEADER + padded(self.max_payload))).saturating_sub(1)
    }

    /// Whether that process is still running.
    pub fn alive(&self) -> bool {
        proc::is_alive(self.pid, self.start)
    }

    fn at(&self, position: u64) -> u64 {
        word(&self.map, OFF_DATA + (position % self.ring) as usize).load(Relaxed)
    }

    // Whether what was read at `position` can be trusted. The writer moves the tail past
    // a message before it writes over it: what is not behind the tail after it was read
    // was whole while it was read.
    fn intact(&self, position: u64) -> bool {
        position >= word(&self.map, OFF_TAIL).load(SeqCst)
    }

    /// Whether there is something written that this reader has not got yet.
    pub fn pending(&self) -> bool {
        self.cursor < word(&self.map, OFF_HEAD).load(SeqCst)
    }

    /// Calls `f` with every message written since the last call, oldest first, and
    /// returns how many were lost: overwritten before this reader got to them. No
    /// allocation.
    pub fn read(&mut self, mut f: impl FnMut(Past<'_>)) -> u64 {
        let mut lost = 0;
        while let Some(past) = self.next() {
            lost += past.lost;
            f(past);
        }
        lost
    }

    /// Where the writer is now: [`HistoryReader::next_before`] it, a reader that drains does
    /// not chase a writer faster than itself.
    pub fn end(&self) -> u64 {
        word(&self.map, OFF_HEAD).load(SeqCst)
    }

    /// The next message written since the last one this reader got, if any; what was lost
    /// before it is in [`Past::lost`]. No allocation: the bytes are this reader's until the
    /// next call.
    #[allow(clippy::should_implement_trait)]
    pub fn next(&mut self) -> Option<Past<'_>> {
        self.next_before(u64::MAX)
    }

    /// The same, of what was written before `end` (from [`HistoryReader::end`]) only.
    pub fn next_before(&mut self, end: u64) -> Option<Past<'_>> {
        // A file that lies cannot keep us here for ever: this many tries without getting
        // a message, and we leave.
        let mut patience = 10_000u32;
        // Whether what was here was overwritten before it was read.
        let mut overrun = false;
        loop {
            let head = word(&self.map, OFF_HEAD).load(SeqCst);
            if self.cursor >= head.min(end) || patience == 0 || head % 8 != 0 {
                return None;
            }
            patience -= 1;
            let tail = word(&self.map, OFF_TAIL).load(SeqCst);
            // A writer never holds more than its ring between tail and head (head loaded
            // first: a writer that moves meanwhile only narrows it). More is a file that
            // lies, which could hand out the same records for ever.
            if head.saturating_sub(tail) > self.ring {
                return None;
            }
            if self.cursor < tail {
                // What was here is gone; how many it was shows in the next sequence number.
                self.cursor = tail;
                overrun = true;
                continue;
            }
            if self.cursor % 8 != 0 {
                return None;
            }
            let position = self.cursor;
            let length = self.at(position);
            if !self.intact(position) {
                continue;
            }
            if length == SKIP {
                self.cursor = position + (self.ring - position % self.ring);
                continue;
            }
            if length > self.max_payload {
                // Not a history.
                return None;
            }
            let (seq, stamp) = (self.at(position + 8), self.at(position + 16) as i64);
            let check = Check::from_word(self.at(position + 24));
            let written =
                Written { mono: self.at(position + 32), meta: self.at(position + 40), skipped: self.at(position + 48) };
            let words = (padded(length) / 8) as usize;
            for (index, chunk) in self.scratch.chunks_exact_mut(8).take(words).enumerate() {
                chunk.copy_from_slice(&self_at(&self.map, self.ring, position + RECORD_HEADER + 8 * index as u64));
            }
            if !self.intact(position) {
                continue;
            }
            self.cursor = position + RECORD_HEADER + padded(length);
            let gap = self.last_seq.map_or(0, |last| seq.saturating_sub(last).saturating_sub(1));
            // Of the gap, what its writer skipped since the last one read; before any was
            // read, all of it unless this reader was overrun (then which is not known).
            let upstream = match self.last_skipped {
                Some(before) => written.skipped.saturating_sub(before).min(gap),
                None if overrun => 0,
                None => gap,
            };
            self.last_seq = Some(seq);
            self.last_skipped = Some(written.skipped);
            self.held = length as usize;
            let bytes = &self.scratch[..length as usize];
            return Some(Past { bytes, seq, stamp, check, written, lost: gap, lost_upstream: upstream });
        }
    }

    /// The bytes of the message [`HistoryReader::next`] gave last (empty before any).
    pub fn held(&self) -> &[u8] {
        &self.scratch[..self.held]
    }
}

// One word of the ring, as bytes.
fn self_at(map: &Map, ring: u64, position: u64) -> [u8; 8] {
    word(map, OFF_DATA + (position % ring) as usize).load(Relaxed).to_le_bytes()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Seek, SeekFrom, Write};

    fn dir(tag: &str) -> std::path::PathBuf {
        let d = std::path::PathBuf::from(format!("/dev/shm/crom-history-unit-{}-{tag}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    // A way to damage a history, by its name.
    type Damage = (&'static str, Box<dyn Fn(&Path)>);
    type DamageAt = (&'static str, Box<dyn Fn(&Path, u64)>);

    fn patch(path: &Path, offset: usize, bytes: &[u8]) {
        let mut file = OpenOptions::new().write(true).open(path).unwrap();
        file.seek(SeekFrom::Start(offset as u64)).unwrap();
        file.write_all(bytes).unwrap();
    }

    #[test]
    #[cfg_attr(miri, ignore = "calls memfd_create, which Miri does not emulate")]
    fn a_reader_knows_the_depth_its_history_was_made_with() {
        let d = dir("depth");
        for (depth, said) in [(16, 16), (64, 64), (1, 3)] {
            let path = d.join(format!("h{depth}"));
            let _writer = HistoryWriter::create(&path, 4096, depth).unwrap();
            assert_eq!(HistoryReader::open(&path, true).unwrap().unwrap().depth(), said, "{depth}");
        }
        std::fs::remove_dir_all(&d).unwrap();
    }

    // Sizes out of their limits make no history.
    // Verifies SR-13.
    #[test]
    fn a_history_out_of_its_limits_is_not_made() {
        for (payload, depth) in [(0, 4), (MAX_HISTORY_PAYLOAD + 1, 4), (8, 0), (8, MAX_HISTORY_DEPTH + 1)] {
            assert_eq!(history_bytes(payload, depth), None, "{payload} {depth}");
            assert!(matches!(HistoryWriter::create(Path::new("/nowhere"), payload, depth), Err(Error::InvalidName)));
        }
        // The largest fits in what a 64-bit machine addresses; on a 32-bit one it is refused
        // as too big, not wrapped (armv7).
        let largest = history_bytes(MAX_HISTORY_PAYLOAD, MAX_HISTORY_DEPTH);
        assert_eq!(largest.is_some(), usize::BITS == 64, "{largest:?}");
        assert!(history_bytes(1024, 64).is_some());
    }

    // A file that is not a history, in any of its words, is not read as one (files, as where
    // memory cannot be sealed).
    // Verifies SR-11, SR-13.
    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn a_file_that_is_not_a_history_is_not_read_as_one() {
        crate::sealed::files_in_this_thread();
        let d = dir("lies");
        let path = d.join("h.hist");
        let fresh = || {
            let writer = HistoryWriter::create(&path, 64, 4).unwrap();
            writer.push(b"one", 1, 1).unwrap();
            assert!(HistoryReader::open(&path, true).unwrap().is_some());
            std::mem::forget(writer);
        };
        let ring = |p: &Path| u64::from_le_bytes(std::fs::read(p).unwrap()[OFF_RING..OFF_RING + 8].try_into().unwrap());
        let cases: Vec<Damage> = vec![
            ("short", Box::new(|p| std::fs::OpenOptions::new().write(true).open(p).unwrap().set_len(64).unwrap())),
            (
                "huge",
                Box::new(|p| std::fs::OpenOptions::new().write(true).open(p).unwrap().set_len((1 << 40) + 8).unwrap()),
            ),
            ("magic", Box::new(|p| patch(p, OFF_MAGIC, b"XXXX"))),
            ("version", Box::new(|p| patch(p, OFF_VERSION, &99u32.to_le_bytes()))),
            ("no payload", Box::new(|p| patch(p, OFF_MAX_PAYLOAD, &0u64.to_le_bytes()))),
            (
                "payload too big",
                Box::new(|p| patch(p, OFF_MAX_PAYLOAD, &(MAX_HISTORY_PAYLOAD as u64 + 1).to_le_bytes())),
            ),
            ("ring not in words", Box::new(move |p| patch(p, OFF_RING, &(ring(p) - 4).to_le_bytes()))),
            ("ring too small", Box::new(|p| patch(p, OFF_RING, &8u64.to_le_bytes()))),
            ("ring past the file", Box::new(move |p| patch(p, OFF_RING, &(ring(p) + 8).to_le_bytes()))),
            ("pid that is not one", Box::new(|p| patch(p, OFF_PID, &u64::MAX.to_le_bytes()))),
        ];
        for (what, damage) in cases {
            fresh();
            damage(&path);
            assert!(HistoryReader::open(&path, true).unwrap().is_none(), "{what}");
            std::fs::remove_file(&path).unwrap();
        }
        let _ = std::fs::remove_dir_all(&d);
    }

    // What a reader is handed by a file that lies after it was opened ends the read, never
    // keeps it there or reads outside.
    // Verifies SR-13.
    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn a_history_that_lies_while_it_is_read_ends_the_read() {
        crate::sealed::files_in_this_thread();
        let d = dir("reading");
        let path = d.join("h.hist");
        let cases: Vec<DamageAt> = vec![
            ("head not in words", Box::new(|p, head| patch(p, OFF_HEAD, &(head + 4).to_le_bytes()))),
            ("more than the ring", Box::new(|p, _| patch(p, OFF_HEAD, &(1u64 << 40).to_le_bytes()))),
            ("tail not in words", Box::new(|p, _| patch(p, OFF_TAIL, &4u64.to_le_bytes()))),
            ("a length past what it takes", Box::new(|p, _| patch(p, OFF_DATA, &1000u64.to_le_bytes()))),
        ];
        for (what, damage) in cases {
            let writer = HistoryWriter::create(&path, 64, 4).unwrap();
            writer.push(b"one", 1, 1).unwrap();
            let mut reader = HistoryReader::open(&path, true).unwrap().unwrap();
            let head = word(&reader.map, OFF_HEAD).load(SeqCst);
            damage(&path, head);
            let mut got = 0;
            reader.read(|_| got += 1);
            assert_eq!(got, 0, "{what}");
            drop((writer, reader));
            let _ = std::fs::remove_file(&path);
        }
        let _ = std::fs::remove_dir_all(&d);
    }

    // Each message says how many of its writer were overwritten just before it, from the
    // first one the reader could have read: when it opened at an empty history, from what
    // the writer had published then; when it opened at a full one, from its oldest message.
    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn each_message_says_how_many_were_lost_just_before_it() {
        crate::sealed::files_in_this_thread();
        let d = dir("lost");
        let path = d.join("h.hist");
        let writer = HistoryWriter::create(&path, 8, 4).unwrap();
        let mut empty = HistoryReader::open(&path, true).unwrap().unwrap();
        // Two published before this reader came, without a history of them.
        empty.expect_after(2);
        empty.expect_after(7);
        for seq in 3..=40u64 {
            writer.push(&seq.to_le_bytes(), seq, 0).unwrap();
        }
        let mut late = HistoryReader::open(&path, true).unwrap().unwrap();
        let mut got = Vec::new();
        let total = empty.read(|p| got.push((p.seq, p.lost)));
        let first = got[0].0;
        assert_eq!(got[0].1, first - 3, "what went before the first it read: {got:?}");
        assert!(got[1..].iter().all(|&(_, lost)| lost == 0), "{got:?}");
        assert_eq!(total, first - 3);
        assert_eq!(total + got.len() as u64, 38, "every message read or counted");
        // One that opened when the history was full lost nothing yet.
        let mut seen = Vec::new();
        assert_eq!(late.read(|p| seen.push(p.lost)), 0);
        assert!(!seen.is_empty() && seen.iter().all(|&l| l == 0));
        // A gap later is the loss of the message after it.
        for seq in 41..=60u64 {
            writer.push(&seq.to_le_bytes(), seq, 0).unwrap();
        }
        let mut again = Vec::new();
        let lost = late.read(|p| again.push((p.seq, p.lost)));
        assert_eq!(lost, again[0].0 - 41);
        assert_eq!(again[0].1, lost);
        assert_eq!(lost + again.len() as u64, 20);
        drop((writer, empty, late));
        let _ = std::fs::remove_dir_all(&d);
    }

    // A relay (the gateway, D-175) skips the numbers of what never reached it: its readers
    // tell those from what its history overwrote, however both mix.
    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn what_a_writer_skipped_is_told_apart_from_what_was_overwritten() {
        crate::sealed::files_in_this_thread();
        let d = dir("upstream");
        let path = d.join("h.hist");
        let writer = HistoryWriter::create(&path, 8, 4).unwrap();
        let mut reader = HistoryReader::open(&path, true).unwrap().unwrap();
        reader.expect_after(0);
        let push = |seq: u64, skipped: u64| {
            let written = Written { mono: seq, meta: 0, skipped };
            writer.push_checked(&seq.to_le_bytes(), seq, 0, Check::NONE, written).unwrap();
        };
        let mut got = Vec::new();
        let read = |reader: &mut HistoryReader, got: &mut Vec<(u64, u64, u64)>| {
            got.clear();
            reader.read(|p| got.push((p.seq, p.lost, p.lost_upstream)))
        };
        // Skipped before the first message it reads: all of it never reached the writer.
        push(3, 2);
        assert_eq!(read(&mut reader, &mut got), 2);
        assert_eq!(got, [(3, 2, 2)]);
        // Read in time, a skip of 5: lost upstream, nothing overwritten.
        push(4, 2);
        push(10, 7);
        assert_eq!(read(&mut reader, &mut got), 5);
        assert_eq!(got, [(4, 0, 0), (10, 5, 5)]);
        // Overrun and skips at once: every tenth number skipped, more written than it keeps.
        let mut skipped = 7;
        for seq in 11..=59u64 {
            if seq % 10 == 0 {
                skipped += 1;
            } else {
                push(seq, skipped);
            }
        }
        let lost = read(&mut reader, &mut got);
        let tenths = |from: u64, to: u64| (from + 1..to).filter(|n| n % 10 == 0).count() as u64;
        let mut before = 10;
        for &(seq, l, u) in &got {
            assert_eq!((l, u), (seq - before - 1, tenths(before, seq)), "after {before}: {got:?}");
            before = seq;
        }
        assert_eq!(before, 59);
        assert!(got[0].2 > 0 && got[0].2 < got[0].1, "both causes in one gap: {got:?}");
        assert_eq!(lost + got.len() as u64, 49, "every number read or counted");
        let last = 59;
        // A writer that says it skipped more than the gap is not believed past the gap.
        push(last + 1, skipped + 100);
        assert_eq!(read(&mut reader, &mut got), 0);
        assert_eq!(got, [(last + 1, 0, 0)]);
        drop((writer, reader));
        let _ = std::fs::remove_dir_all(&d);
    }

    // Where a reader starts is read from the file; one that lies gives no start, and the
    // first gap is not counted rather than counted wrong.
    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn a_history_that_lies_gives_its_reader_no_start() {
        crate::sealed::files_in_this_thread();
        let d = dir("lying-start");
        let path = d.join("h.hist");
        // A damage done to a history file, named.
        type Damage<'a> = (&'a str, Box<dyn Fn(&Path)>);
        let cases: Vec<Damage> = vec![
            ("tail not in words", Box::new(|p| patch(p, OFF_TAIL, &4u64.to_le_bytes()))),
            ("a length past what it takes", Box::new(|p| patch(p, OFF_DATA, &1000u64.to_le_bytes()))),
        ];
        for (what, damage) in cases {
            let writer = HistoryWriter::create(&path, 64, 4).unwrap();
            writer.push(b"one", 7, 1).unwrap();
            assert_eq!(HistoryReader::open(&path, true).unwrap().unwrap().last_seq, Some(6), "whole");
            damage(&path);
            let mut reader = HistoryReader::open(&path, true).unwrap().unwrap();
            assert_eq!(reader.last_seq, None, "{what}");
            reader.expect_after(3);
            assert_eq!(reader.last_seq, Some(3), "{what}: what the slot says, then");
            drop((writer, reader));
            let _ = std::fs::remove_file(&path);
        }
        let _ = std::fs::remove_dir_all(&d);
    }
}
