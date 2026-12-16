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

//! The protocol of the black box (D-109): a ring of 64-bit words that many processes write
//! records into at once and that whoever reads checks, record by record.
//!
//! This module only uses `core` and `alloc`, and only touches words, every one of them
//! atomic: the bytes of a record are packed eight to a word. Like [`crate::protocol`] it is
//! compiled a second time with loom's atomics to check every interleaving
//! (`verify/tests/loom_box.rs`).
//!
//! A record takes [`HEAD`] words and then its bytes: word 0, its *commit*, is its position
//! plus one, written last; then its kind, level and length; its pid and CRC; its instants
//! (monotonic, wall, domain). A writer reserves its words with one `fetch_add` on the
//! cursor (positions only grow; a position `p` is word `p % capacity`), writes them, and
//! commits. It never waits: when the ring comes round, the oldest records are written over.
//!
//! A reader reads at a position it knows to start a record: the record is good only if its
//! commit says that position, its CRC is the one of what it holds, and no writer came round
//! onto it meanwhile: after reading, the reader looks at the cursor again (a writer reserves
//! before it writes, with a fence between, so a reader that saw any of its words sees its
//! reservation). Not committed yet is said apart, so that a reader waits for it; a reader
//! that lost the thread (its position written over, a writer that died midway) finds the
//! next good record with [`resync`].

extern crate alloc;

use alloc::vec::Vec;
#[cfg(not(loom))]
use core::sync::atomic::fence;
#[cfg(not(loom))]
pub use core::sync::atomic::AtomicU64;
#[cfg(loom)]
use loom::sync::atomic::fence;
#[cfg(loom)]
pub use loom::sync::atomic::AtomicU64;

use core::sync::atomic::Ordering::{Acquire, Relaxed, Release};

/// Words before the bytes of a record.
pub const HEAD: u64 = 6;

/// The largest record, in bytes: what does not fit is cut (and says so in its length).
pub const MAX_BYTES: usize = 64 * 1024;

/// What a record says, as written and as read.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Record {
    /// What it is (the caller's numbering).
    pub kind: u16,
    /// How grave (the caller's numbering).
    pub level: u8,
    /// Who wrote it.
    pub pid: u32,
    /// When, on the monotonic clock of the machine.
    pub mono_ns: u64,
    /// When, on the wall.
    pub wall_ns: i64,
    /// When, on the clock of the domain.
    pub domain_ns: i64,
    /// What it holds.
    pub bytes: Vec<u8>,
}

/// What a record says besides its bytes, to write one.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Head {
    /// What it is.
    pub kind: u16,
    /// How grave.
    pub level: u8,
    /// Who writes it.
    pub pid: u32,
    /// When, on the monotonic clock of the machine.
    pub mono_ns: u64,
    /// When, on the wall.
    pub wall_ns: i64,
    /// When, on the clock of the domain.
    pub domain_ns: i64,
}

/// The words a record of `len` bytes takes.
#[must_use]
pub const fn words_for(len: usize) -> u64 {
    HEAD + len.div_ceil(8) as u64
}

/// CRC-32C (Castagnoli) of `data`, continuing from `crc` (0 to start).
#[must_use]
pub fn crc32c(crc: u32, data: &[u8]) -> u32 {
    let mut c = !crc;
    for &b in data {
        c ^= u32::from(b);
        for _ in 0..8 {
            c = if c & 1 == 1 { (c >> 1) ^ 0x82F6_3B78 } else { c >> 1 };
        }
    }
    !c
}

fn checksum(meta: u64, pid: u32, mono: u64, wall: i64, domain: i64, bytes: &[u8]) -> u32 {
    let mut c = crc32c(0, &meta.to_le_bytes());
    c = crc32c(c, &pid.to_le_bytes());
    c = crc32c(c, &mono.to_le_bytes());
    c = crc32c(c, &wall.to_le_bytes());
    c = crc32c(c, &domain.to_le_bytes());
    crc32c(c, bytes)
}

/// The words of a ring: as many as `count`, word `i` from 0.
pub trait Words {
    /// How many words.
    fn count(&self) -> u64;
    /// Word `i` (less than `count`).
    fn word(&self, i: u64) -> &AtomicU64;
}

impl Words for [AtomicU64] {
    fn count(&self) -> u64 {
        self.len() as u64
    }
    fn word(&self, i: u64) -> &AtomicU64 {
        &self[i as usize]
    }
}

impl Words for alloc::vec::Vec<AtomicU64> {
    fn count(&self) -> u64 {
        self.len() as u64
    }
    fn word(&self, i: u64) -> &AtomicU64 {
        &self[i as usize]
    }
}

fn at<W: Words + ?Sized>(ring: &W, position: u64) -> &AtomicU64 {
    ring.word(position % ring.count())
}

/// Writes a record of `head` and `bytes` into `ring`, reserving its words on `cursor`: its
/// position. Bytes beyond [`MAX_BYTES`], or a quarter of the ring, are cut. No allocation.
pub fn append<W: Words + ?Sized>(cursor: &AtomicU64, ring: &W, head: &Head, bytes: &[u8]) -> u64 {
    let record = head;
    let most = MAX_BYTES.min(((ring.count() / 4) as usize).saturating_sub(HEAD as usize) * 8);
    let bytes = &bytes[..bytes.len().min(most)];
    let words = words_for(bytes.len());
    let position = cursor.fetch_add(words, Relaxed);
    // Whoever reads any word written below also sees this reservation (see `read`).
    fence(Release);
    let meta = (bytes.len() as u64) << 32 | u64::from(record.kind) << 8 | u64::from(record.level);
    let crc = checksum(meta, record.pid, record.mono_ns, record.wall_ns, record.domain_ns, bytes);
    // Not committed while it is written: whoever reads at this position waits.
    at(ring, position).store(0, Release);
    at(ring, position + 1).store(meta, Relaxed);
    at(ring, position + 2).store(u64::from(record.pid) << 32 | u64::from(crc), Relaxed);
    at(ring, position + 3).store(record.mono_ns, Relaxed);
    at(ring, position + 4).store(record.wall_ns as u64, Relaxed);
    at(ring, position + 5).store(record.domain_ns as u64, Relaxed);
    for (i, chunk) in bytes.chunks(8).enumerate() {
        let mut word = [0u8; 8];
        word[..chunk.len()].copy_from_slice(chunk);
        at(ring, position + HEAD + i as u64).store(u64::from_le_bytes(word), Relaxed);
    }
    // Last: everything above is there for whoever sees it committed.
    at(ring, position).store(position + 1, Release);
    position
}

/// What a reader finds at a position.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Read {
    /// A good record, and the position of the next one.
    Good(Record, u64),
    /// Nothing good here yet: being written, or reserved by a writer that did not start (or
    /// died); also what a position that starts no record gives. Wait, or [`resync`].
    NotYet,
    /// Written over, or damaged.
    Bad,
}

// Whether the words from `position` on may have been written over, by the cursor `now`.
fn over(ring_words: u64, position: u64, now: u64) -> bool {
    now.saturating_sub(position) > ring_words
}

/// Reads the record at `position` of `ring`, written on `cursor`.
pub fn read<W: Words + ?Sized>(cursor: &AtomicU64, ring: &W, position: u64) -> Read {
    let now = cursor.load(Relaxed);
    if position >= now {
        return Read::NotYet;
    }
    if over(ring.count(), position, now) {
        return Read::Bad;
    }
    let commit = at(ring, position).load(Acquire);
    if commit != position + 1 {
        // Not committed, or still the word of a lap before: its writer has not got there.
        return Read::NotYet;
    }
    let meta = at(ring, position + 1).load(Relaxed);
    let len = (meta >> 32) as usize;
    if len > MAX_BYTES || words_for(len) > ring.count() / 4 {
        // No writer makes one so long: written over meanwhile, or damaged.
        return Read::Bad;
    }
    let pid_crc = at(ring, position + 2).load(Relaxed);
    let mono = at(ring, position + 3).load(Relaxed);
    let wall = at(ring, position + 4).load(Relaxed) as i64;
    let domain = at(ring, position + 5).load(Relaxed) as i64;
    let mut bytes = Vec::with_capacity(len);
    for i in 0..len.div_ceil(8) {
        let word = at(ring, position + HEAD + i as u64).load(Relaxed).to_le_bytes();
        let take = (len - i * 8).min(8);
        bytes.extend_from_slice(&word[..take]);
    }
    // A writer that came round onto what was read has reserved it before writing: seen now.
    fence(Acquire);
    if over(ring.count(), position, cursor.load(Relaxed)) {
        return Read::Bad;
    }
    let (pid, crc) = ((pid_crc >> 32) as u32, pid_crc as u32);
    if checksum(meta, pid, mono, wall, domain, &bytes) != crc {
        return Read::Bad;
    }
    let record = Record {
        kind: (meta >> 8) as u16,
        level: meta as u8,
        pid,
        mono_ns: mono,
        wall_ns: wall,
        domain_ns: domain,
        bytes,
    };
    Read::Good(record, position + words_for(len))
}

/// The first position from `from` on where a good record starts, if any written on `cursor`
/// yet: where a reader that lost the thread goes on. Positions written over are skipped.
pub fn resync<W: Words + ?Sized>(cursor: &AtomicU64, ring: &W, from: u64) -> Option<u64> {
    let now = cursor.load(Relaxed);
    let mut position = from.max(now.saturating_sub(ring.count()));
    while position < now {
        // Only a word that says its own position can start a record.
        if at(ring, position).load(Acquire) == position + 1 {
            if let Read::Good(..) = read(cursor, ring, position) {
                return Some(position);
            }
        }
        position += 1;
    }
    None
}

#[cfg(all(test, not(loom)))]
mod tests {
    use super::*;

    fn ring(words: usize) -> Vec<AtomicU64> {
        (0..words).map(|_| AtomicU64::new(0)).collect()
    }

    fn head_of(r: &Record) -> Head {
        Head {
            kind: r.kind,
            level: r.level,
            pid: r.pid,
            mono_ns: r.mono_ns,
            wall_ns: r.wall_ns,
            domain_ns: r.domain_ns,
        }
    }

    fn record(n: u8, len: usize) -> Record {
        Record {
            kind: u16::from(n),
            level: n % 4,
            pid: 1000 + u32::from(n),
            mono_ns: u64::from(n) * 10,
            wall_ns: -i64::from(n),
            domain_ns: i64::from(n) * 7,
            bytes: (0..len).map(|i| (i as u8).wrapping_add(n)).collect(),
        }
    }

    #[test]
    fn the_crc_is_castagnolis() {
        // The check value of CRC-32C.
        assert_eq!(crc32c(0, b"123456789"), 0xE306_9283);
        assert_eq!(crc32c(crc32c(0, b"1234"), b"56789"), 0xE306_9283);
    }

    #[test]
    fn records_read_back_in_order_and_whole() {
        let (cursor, ring) = (AtomicU64::new(0), ring(256));
        let written: Vec<Record> = (0..5).map(|n| record(n, usize::from(n) * 5)).collect();
        for r in &written {
            append(&cursor, &ring, &head_of(r), &r.bytes);
        }
        let end = cursor.load(Relaxed);
        let mut position = 0;
        for r in &written {
            match read(&cursor, &ring, position) {
                Read::Good(got, next) => {
                    assert_eq!(&got, r);
                    position = next;
                }
                other => panic!("{other:?} at {position}"),
            }
        }
        assert_eq!(position, end);
        assert_eq!(read(&cursor, &ring, position), Read::NotYet);
    }

    #[test]
    fn coming_round_writes_over_the_oldest_and_a_reader_finds_its_way() {
        let (cursor, ring) = (AtomicU64::new(0), ring(64));
        let mut positions = Vec::new();
        for n in 0..40 {
            {
                let r = record(n, 9);
                positions.push(append(&cursor, &ring, &head_of(&r), &r.bytes));
            }
        }
        let end = cursor.load(Relaxed);
        // The first ones are gone, and said so.
        assert_eq!(read(&cursor, &ring, positions[0]), Read::Bad);
        // From where it lost the thread, the next good one, and from it every newer one.
        let mut position = resync(&cursor, &ring, positions[0]).unwrap();
        let mut seen = 0;
        while let Read::Good(got, next) = read(&cursor, &ring, position) {
            assert_eq!(got, record(got.kind as u8, 9));
            position = next;
            seen += 1;
        }
        assert_eq!(position, end);
        assert!(seen >= 3, "{seen}");
        // A word in the middle of a record starts nothing good.
        assert_eq!(read(&cursor, &ring, positions[39] + 1), Read::NotYet);
    }

    #[test]
    fn a_record_not_committed_is_waited_for_and_a_damaged_one_is_refused() {
        let (cursor, ring) = (AtomicU64::new(0), ring(64));
        let r = record(1, 16);
        let p = append(&cursor, &ring, &head_of(&r), &r.bytes);
        // Its commit not there yet: wait.
        let commit = ring[p as usize].swap(0, Relaxed);
        assert_eq!(read(&cursor, &ring, p), Read::NotYet);
        ring[p as usize].store(commit, Relaxed);
        // A byte changed: refused.
        ring[(p + HEAD) as usize].fetch_xor(1, Relaxed);
        assert_eq!(read(&cursor, &ring, p), Read::Bad);
        assert_eq!(resync(&cursor, &ring, p), None);
    }

    #[test]
    fn a_record_reserved_a_lap_later_and_not_written_yet_is_waited_for() {
        // Ten records of HEAD words fill a ring of 60: the next one falls on the first.
        let (cursor, ring) = (AtomicU64::new(0), ring(60));
        let r = record(1, 0);
        for _ in 0..10 {
            append(&cursor, &ring, &head_of(&r), &r.bytes);
        }
        // A writer reserves it and has not written a word: its commit is the first one's.
        let reserved = cursor.fetch_add(HEAD, Relaxed);
        assert_eq!(reserved, 60);
        assert_eq!(read(&cursor, &ring, reserved), Read::NotYet, "an old word is not a bad record");
        // The first one is being written over.
        assert_eq!(read(&cursor, &ring, 0), Read::Bad);
        assert!(matches!(read(&cursor, &ring, 6), Read::Good(..)));
    }

    #[test]
    fn a_record_too_long_is_cut() {
        let (cursor, ring) = (AtomicU64::new(0), ring(64));
        let r = record(1, 1000);
        append(&cursor, &ring, &head_of(&r), &r.bytes);
        match read(&cursor, &ring, 0) {
            Read::Good(got, _) => assert!(got.bytes.len() <= 64 / 4 * 8 - HEAD as usize * 8),
            other => panic!("{other:?}"),
        }
    }
}
