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

//! Binary layout of the segments. Only uses `core` (reusable without `std`).
//!
//! Data segment: [`DataHeader`] padded to [`HEADER_SIZE`], then `n_buffers`
//! buffers of `stride` bytes, each a [`BufHeader`] padded to
//! [`BUF_HEADER_SIZE`] followed by the payload (aligned to [`PAYLOAD_ALIGN`]), then, in a
//! slot with help (Aud-1), `help_entries` pairs of words (token, `latest` word), one per
//! registry entry: what the writer gives a reader that two publications overtook.

use core::sync::atomic::{AtomicU32, AtomicU64};

/// Alignment of every payload, in bytes.
pub const PAYLOAD_ALIGN: usize = 64;
/// Longest slot name, in bytes.
pub const MAX_NAME_LEN: usize = 256;
/// Length of a type hash, in bytes.
pub const TYPE_HASH_LEN: usize = 32;
/// Most buffers a slot can have (the index takes 16 bits of `latest`).
pub const MAX_BUFFERS: u32 = 65_535;
/// Most readers a slot can register.
pub const MAX_READERS: u32 = MAX_BUFFERS - 2;
/// Readers a written topic admits at once unless its options say otherwise.
pub const DEFAULT_MAX_READERS: u32 = 64;

pub(crate) const DATA_MAGIC: u64 = u64::from_le_bytes(*b"CROMDATA");
pub(crate) const REG_MAGIC: u64 = u64::from_le_bytes(*b"CROMREGS");
pub(crate) const HAZ_MAGIC: u64 = u64::from_le_bytes(*b"CROMHAZD");
pub(crate) const VERSION: u32 = 10;

/// Bytes reserved for the data header.
pub(crate) const HEADER_SIZE: usize = 384;
/// Bytes reserved for each buffer header.
pub(crate) const BUF_HEADER_SIZE: usize = 64;
/// Bytes reserved for the registry header.
pub(crate) const REG_HEADER_SIZE: usize = 64;
/// Bytes of a registry entry.
pub(crate) const REG_ENTRY_SIZE: usize = 16;
/// Per entry, after the entries: the id of the reader its writer has in its table (D-170).
pub(crate) const REG_ACK_SIZE: usize = 8;
/// Bytes of the help of one reader: its token and the `latest` word given for it.
pub(crate) const HELP_ENTRY_SIZE: usize = 16;
/// Bytes of a hazard segment.
pub(crate) const HAZ_SIZE: usize = 72;
/// Largest payload capacity accepted: 1 TiB on 64-bit machines, 1 GiB on 32-bit ones (whose
/// whole address space is 4 GiB). It keeps the arithmetic of a buffer far from overflow; the
/// size of a whole slot is checked on its own.
#[cfg(target_pointer_width = "64")]
pub const MAX_CAPACITY: usize = 1 << 40;
/// Largest payload capacity accepted: 1 TiB on 64-bit machines, 1 GiB on 32-bit ones (whose
/// whole address space is 4 GiB). It keeps the arithmetic of a buffer far from overflow; the
/// size of a whole slot is checked on its own.
#[cfg(not(target_pointer_width = "64"))]
pub const MAX_CAPACITY: usize = 1 << 30;

/// Header of a data segment. Plain fields are immutable once published.
#[repr(C)]
pub(crate) struct DataHeader {
    pub magic: u64,
    pub version: u32,
    pub header_size: u32,
    pub type_hash: [u8; TYPE_HASH_LEN],
    pub name_len: u32,
    pub n_buffers: u32,
    pub capacity: u64,
    pub stride: u64,
    pub total_size: u64,
    pub writer_pid: u32,
    /// Set to 1 when the writer closes the slot in an orderly way.
    pub closed: AtomicU32,
    pub writer_start: u64,
    pub nonce: u64,
    /// Sequence number and index of the newest buffer.
    pub latest: AtomicU64,
    pub name: [u8; MAX_NAME_LEN],
    /// Bumped on every publication and on close; the futex word readers sleep on.
    pub notify: AtomicU32,
    /// Readers the writer helps (wait-free readers, Aud-1); 0 when it does not.
    pub help_entries: u32,
    /// How long each message is good for after its publication, in nanoseconds (Aud-8);
    /// 0: for ever.
    pub valid_for_ns: u64,
}

/// Header of one buffer; written by the writer before publishing it.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct BufHeader {
    pub seq: u64,
    pub stamp: i64,
    pub write_mono: u64,
    pub len: u64,
    /// Its check, if its writer adds one (see [`crate::integrity::Check`]; D-110).
    pub check: u64,
    /// The local check of what decides its expiry (D-166): see [`crate::integrity::header_check`].
    pub meta: u64,
}

/// Header of the registry segment.
#[repr(C)]
pub(crate) struct RegHeader {
    pub magic: u64,
    pub version: u32,
    pub max_readers: u32,
    pub nonce: u64,
    /// Bumped on every registration change.
    pub generation: AtomicU64,
    /// Source of unique reader ids.
    pub next_id: AtomicU64,
    /// Rung when the writer took new readers into its table (D-170): who waits for its turn sleeps on it.
    pub acked: AtomicU32,
}

/// One reader entry of the registry.
#[repr(C)]
pub(crate) struct RegEntry {
    /// State, pid and id of the reader; 0 when free.
    pub word: AtomicU64,
    /// Start time of the reader process (clock ticks since boot).
    pub start: AtomicU64,
}

/// Contents of a hazard segment.
#[repr(C)]
pub(crate) struct HazHeader {
    pub magic: u64,
    pub version: u32,
    /// Non-zero while the reader is (about to be) blocked in `wait`.
    pub waiting: AtomicU32,
    pub id: u64,
    /// Buffer index pinned by the reader, or `NO_HAZARD`.
    pub hazard: AtomicU64,
    /// Sequence number of the last sample the reader took; only read by tools.
    pub read_seq: AtomicU64,
    /// Samples the reader refused because their check did not match (D-110); only read by tools.
    pub rejected: AtomicU64,
    /// Its token while it pins in a slot with help (Aud-1), else 0.
    pub ann: AtomicU64,
    /// Pins that had to look again because a publication came in between; only read by tools.
    pub retries: AtomicU64,
    /// Messages of the writer's history overwritten before the reader got to them (D-171,
    /// rule 2); only read by tools.
    pub lost: AtomicU64,
}

// SAFETY: (this and the next four) `#[repr(C)]`, made of integers, byte arrays and atomics, so
// every bit pattern is valid; the plain fields are written once, before the file is seen
// by anybody else, and only the atomic ones change afterwards (BufHeader is only copied).
unsafe impl crate::map::Shared for DataHeader {}
// SAFETY: as above.
unsafe impl crate::map::Shared for BufHeader {}
// SAFETY: as above.
unsafe impl crate::map::Shared for RegHeader {}
// SAFETY: as above.
unsafe impl crate::map::Shared for RegEntry {}
// SAFETY: as above.
unsafe impl crate::map::Shared for HazHeader {}

const _: () = assert!(core::mem::size_of::<DataHeader>() <= HEADER_SIZE);
const _: () = assert!(core::mem::size_of::<BufHeader>() <= BUF_HEADER_SIZE);
const _: () = assert!(core::mem::size_of::<RegHeader>() <= REG_HEADER_SIZE);
const _: () = assert!(core::mem::size_of::<RegEntry>() == REG_ENTRY_SIZE);
const _: () = assert!(core::mem::size_of::<HazHeader>() <= HAZ_SIZE);
const _: () = assert!(HEADER_SIZE % PAYLOAD_ALIGN == 0 && BUF_HEADER_SIZE % PAYLOAD_ALIGN == 0);

/// Bytes the data segment of a slot takes with room for `n_buffers` messages of `capacity`
/// bytes: what a slot writes in the store (D-102). `None` when it cannot be made.
#[must_use]
pub fn slot_bytes(capacity: usize, n_buffers: u32) -> Option<usize> {
    Geometry::new(capacity, n_buffers).ok().map(|g| g.total)
}

/// [`slot_bytes`] of a slot whose writer helps `readers` readers (wait-free readers, Aud-1).
#[must_use]
pub fn helped_slot_bytes(capacity: usize, n_buffers: u32, readers: u32) -> Option<usize> {
    Geometry::helped(capacity, n_buffers, readers).ok().map(|g| g.total)
}

/// Sizes and offsets of a data segment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Geometry {
    pub capacity: usize,
    pub n_buffers: u32,
    pub stride: usize,
    /// Readers the writer helps (0: none).
    pub help_entries: u32,
    pub total: usize,
}

impl Geometry {
    /// Computes the geometry, rejecting out-of-range values.
    pub fn new(capacity: usize, n_buffers: u32) -> Result<Self, &'static str> {
        if capacity > MAX_CAPACITY {
            return Err("capacity too large");
        }
        if n_buffers < 2 {
            return Err("a slot needs at least 2 buffers");
        }
        if n_buffers > MAX_BUFFERS {
            return Err("too many buffers");
        }
        let payload =
            capacity.checked_add(PAYLOAD_ALIGN - 1).ok_or("capacity too large")? / PAYLOAD_ALIGN * PAYLOAD_ALIGN;
        let stride = BUF_HEADER_SIZE + payload;
        let total = stride
            .checked_mul(n_buffers as usize)
            .and_then(|body| body.checked_add(HEADER_SIZE))
            .ok_or("segment too large")?;
        Ok(Self { capacity, n_buffers, stride, help_entries: 0, total })
    }

    /// The geometry of a slot whose writer helps `readers` readers.
    pub fn helped(capacity: usize, n_buffers: u32, readers: u32) -> Result<Self, &'static str> {
        let plain = Self::new(capacity, n_buffers)?;
        if readers > MAX_READERS {
            return Err("too many readers");
        }
        let total = plain.total.checked_add(readers as usize * HELP_ENTRY_SIZE).ok_or("segment too large")?;
        Ok(Self { help_entries: readers, total, ..plain })
    }

    /// Offset of the help of registry entry `index` (its token; the word follows).
    pub fn help_offset(&self, index: u32) -> usize {
        HEADER_SIZE + self.n_buffers as usize * self.stride + index as usize * HELP_ENTRY_SIZE
    }

    /// Offset of the header of buffer `idx`.
    pub fn buf_offset(&self, idx: u32) -> usize {
        HEADER_SIZE + idx as usize * self.stride
    }

    /// Offset of the payload of buffer `idx`.
    pub fn payload_offset(&self, idx: u32) -> usize {
        self.buf_offset(idx) + BUF_HEADER_SIZE
    }
}

/// Bytes of a registry with `max_readers` entries.
pub(crate) fn registry_size(max_readers: u32) -> usize {
    REG_HEADER_SIZE + max_readers as usize * (REG_ENTRY_SIZE + REG_ACK_SIZE)
}

/// Offset in the registry of the ack word of entry `index` (D-170).
pub(crate) fn ack_offset(max_readers: u32, index: u32) -> usize {
    REG_HEADER_SIZE + max_readers as usize * REG_ENTRY_SIZE + index as usize * REG_ACK_SIZE
}

/// Registry entry is free.
pub(crate) const ENTRY_FREE: u64 = 0;
/// Reader took the entry but is not pinning yet.
pub(crate) const ENTRY_CLAIMING: u64 = 1;
/// Reader is registered; its hazard segment exists.
pub(crate) const ENTRY_ACTIVE: u64 = 2;
/// A watcher is registered (D-156): woken as a reader is, it never takes a sample and is not
/// counted as a reader.
pub(crate) const ENTRY_WATCHING: u64 = 3;

const STATE_BITS: u32 = 2;
const PID_BITS: u32 = 22;
/// Largest pid that fits in an entry word (Linux `pid_max` limit).
pub(crate) const MAX_PID: u32 = (1 << PID_BITS) - 1;
/// Largest reader id that fits in an entry word.
pub(crate) const MAX_ID: u64 = (1 << (64 - STATE_BITS - PID_BITS)) - 1;

/// Packs state, pid and id of a reader in one word (claimed atomically).
pub(crate) const fn entry_word(id: u64, pid: u32, state: u64) -> u64 {
    (id << (STATE_BITS + PID_BITS)) | ((pid as u64) << STATE_BITS) | state
}

/// State of an entry word.
pub(crate) const fn entry_state(word: u64) -> u64 {
    word & ((1 << STATE_BITS) - 1)
}

/// Pid of an entry word.
pub(crate) const fn entry_pid(word: u64) -> u32 {
    ((word >> STATE_BITS) & ((1 << PID_BITS) - 1)) as u32
}

/// Reader id of an entry word.
pub(crate) const fn entry_id(word: u64) -> u64 {
    word >> (STATE_BITS + PID_BITS)
}
