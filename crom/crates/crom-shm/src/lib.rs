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

//! CROM shared-memory store (F0): single-writer slots with cross-process pinning.
//!
//! A *slot* holds the latest value of one resource. It is made of three kinds
//! of files under a base directory (normally below `/dev/shm`):
//!
//! | File | Owner | Others |
//! |---|---|---|
//! | `<slot>.data` | writer, mapped read-write; sealed memory where the system seals, this name a link to it ([`sealed`]) | readers map it `PROT_READ` |
//! | `<slot>.<nonce>.h<id>` | one per reader, read-write | writer maps it read-only |
//! | `<slot>.<nonce>.reg` | control registry, read-write for the participants | |
//! | `.epoch` | one per directory: change counter, read-write for the participants | |
//!
//! Every file is created with mode 600: other users of the machine can open none of them.
//!
//! Readers can never write into the data segment: the kernel enforces it.
//! A reader pins the buffer it is reading by writing the buffer index in its
//! own hazard file; the writer checks every hazard before reusing a buffer.
//! See [`protocol`] for the algorithm and its correctness argument.
//!
//! The registry is the only memory writable by every participant. In the final
//! design `cromd` mediates registration instead (this is the F0 stand-in).
//!
//! # Layers
//!
//! [`protocol`] and the segment layout only use `core` (no `std`, no
//! allocation) so a `no_std` profile can reuse them over static memory. The
//! mapping, registry and process code is `std` + `libc` and lives apart.
//!
//! # Real-time behaviour
//!
//! `loan`, `commit`, `set`, `get`, `updated` and `release` never allocate and
//! make no system call, except `clock_gettime` in `commit` (vDSO) and, on the
//! first publication after a reader registers or leaves, the mapping of its
//! hazard segment. The writer is wait-free. Readers are lock-free, and wait-free in a slot
//! whose writer helps them ([`WriterConfig::with_help`], Aud-1): a pin takes at most two
//! tries, then what the writer set aside for it.
//! `writer_alive`, `connect`, `create` and the cleanup functions are not for
//! the real-time path.
//!
//! [`Reader::wait`] blocks until the next publication (a futex, no polling).
//! It costs the writer one atomic increment and one atomic load per registered
//! reader on every publication, and a wake-up system call only when a reader
//! is actually blocked (or registered since the previous publication).
//!
//! # Memory overhead
//!
//! | Item | Bytes |
//! |---|---|
//! | Slot: data header | 384 (256 of them the name; all used) |
//! | Slot: registry header | 64 |
//! | Buffer: header | 64, plus the payload rounded up to 64 |
//! | Reader: registry entry + hazard segment | 16 + 72 |
//! | Reader, in a slot with help: its help in the data segment | 16 |
//!
//! A slot has `max_readers + 2` buffers, `2 * max_readers + 2` with help. Each file takes whole pages of
//! tmpfs, so on Linux a hazard segment really costs one page per reader.
//!
//! # Limits of this version
//!
//! - One writer per slot, latest value only (no history). A topic with several
//!   writers is a set of slots, one per writer: see [`slot_name`], [`writers`],
//!   [`Epoch`] and [`Reader::wait_any`].
//! - A blocked reader whose writer is killed wakes at its timeout, not before.
//! - A reader must connect after the writer created the slot; readers of a
//!   dead or closed writer keep its last sample and must reconnect to follow
//!   a new one.
//! - Read-only mapping stops stray writes. Where the system seals memory (Linux 5.1),
//!   the data of a slot and its history are sealed by their writer ([`sealed`], D-113):
//!   no other process of the user can write them or change their size. Elsewhere, or with
//!   `CROM_SEAL=0`, they are files, which a process of the same user could open for
//!   writing on purpose, and truncating one kills its users with `SIGBUS`. The segments
//!   several processes write (registry, hazards) are files always.
//! - Cleanup after `SIGKILL` is explicit: [`reclaim_dead_readers`] and
//!   [`remove_stale`]. Two processes replacing the same stale slot at once
//!   are not serialised (the job of `cromd`).
//!
//! # Example
//!
//! ```no_run
//! use crom_shm::{Reader, Writer, WriterConfig};
//! let dir = std::path::Path::new("/dev/shm/crom-demo");
//! let hash = [0u8; 32];
//! let mut writer = Writer::create(dir, "/scan", &hash, WriterConfig::new(1024, 4))?;
//! writer.set(b"hello", 42)?;
//! let mut reader = Reader::connect(dir, "/scan", &hash)?;
//! let sample = reader.get().unwrap();
//! assert_eq!(sample.bytes(), b"hello");
//! # Ok::<(), crom_shm::Error>(())
//! ```

// Unsafe code only where it is allowed below, module by module, each block with its
// SAFETY comment (D-89): the list is what remains to be made safe or kept on purpose.
// No panic outside tests (Aud-13): what would be an invariant is written so that it cannot
// fail, or is an error; the few allowed say why (docs/api-rust.md, Panics).
#![cfg_attr(
    not(test),
    deny(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::unreachable,
        clippy::todo,
        clippy::unimplemented
    )
)]
#![deny(unsafe_code)]
#![deny(clippy::undocumented_unsafe_blocks)]

mod bell;
pub mod blackbox;
pub mod boxring;
pub mod env;
pub mod faults;
pub mod files;
pub mod guard;
pub mod integrity;
pub mod names;
mod pilock;
pub mod protocol;
pub mod request;
pub mod ring;
pub mod sealed;

#[cfg(not(loom))]
mod clock;
#[cfg(not(loom))]
pub mod control;
/// The discoverer of a process: who joins is prepared off the threads that use it (D-170).
#[cfg(not(loom))]
pub mod discoverer;
mod error;
/// How what the discoverer prepared is handed over without waiting (D-170).
#[cfg(not(loom))]
pub mod exchange;
#[cfg(not(loom))]
mod futex;
#[cfg(not(loom))]
mod history;
#[cfg(not(loom))]
mod inspect;
#[cfg(not(loom))]
#[allow(unsafe_code)]
mod layout;
/// Whether a process that writes topics is alive, without a system call (D-47).
#[cfg(not(loom))]
pub mod lifeline;
#[cfg(not(loom))]
mod lock;
#[cfg(not(loom))]
pub mod mailbox;
#[cfg(not(loom))]
#[allow(unsafe_code)]
mod map;
#[cfg(not(loom))]
mod proc;
#[cfg(not(loom))]
mod reader;
#[cfg(not(loom))]
mod registry;
#[cfg(not(loom))]
pub mod rt;
#[cfg(not(loom))]
pub mod shutdown;
#[cfg(not(loom))]
mod status;
#[cfg(not(loom))]
#[allow(unsafe_code)]
mod sys;
#[cfg(not(loom))]
pub mod terminal;
#[cfg(not(loom))]
mod topic;
#[cfg(not(loom))]
mod trace;
#[cfg(not(loom))]
#[allow(unsafe_code)]
pub mod watch;
#[cfg(not(loom))]
mod worker;
#[cfg(not(loom))]
mod writer;

#[cfg(not(loom))]
/// The format of the store as a whole (D-114): a domain is of one format, and a process of
/// another does not join it (`crom` says so, once, instead of failing segment by segment). It
/// goes up with the format of any of its segments ([`formats`]); a test keeps the two in step,
/// and `docs/formats.md` says what changed.
pub const STORE_FORMAT: u32 = 13;

/// Each kind of segment of the store and the version of its format. Those without a version
/// of their own in the segment (the clock, the lifelines, the faults, the ring of the black
/// box) are 1 here: a change of their layout raises it, and [`STORE_FORMAT`]. The messages of
/// services, laid on slots by `crom`, are listed too: a process that speaks them otherwise
/// must not join.
#[cfg(not(loom))]
#[must_use]
pub fn formats() -> [(&'static str, u32); 12] {
    [
        ("slot", layout::VERSION),
        ("history", history::VERSION),
        ("status", status::VERSION),
        ("control", control::VERSION),
        ("mailbox", mailbox::VERSION),
        ("trace", trace::VERSION),
        ("blackbox", blackbox::VERSION as u32),
        ("clock", 1),
        ("lifeline", 1),
        ("faults", 1),
        ("boxring", 1),
        // 2: a reply topic per client and the request number alone before each message (D-171);
        // 3: the requests a server lost, told to their client (D-171, rule 2).
        ("service", 3),
    ]
}

pub use clock::{
    ns_of, release_abandoned_clock, signed_ns_of, system_clock_synchronized, system_now_ns, ClockReader, ClockSource,
    ClockState, ClockWriter,
};
pub use error::{Error, Result};
#[cfg(not(loom))]
pub use history::{
    history_bytes, history_path, HistoryReader, HistoryWriter, Past, Written, MAX_HISTORY_DEPTH, MAX_HISTORY_PAYLOAD,
};
#[cfg(not(loom))]
pub use inspect::{inspect, monotonic_now_ns, ReaderInfo, SlotInfo, Slots};
#[cfg(not(loom))]
pub use layout::{
    helped_slot_bytes, slot_bytes, DEFAULT_MAX_READERS, MAX_BUFFERS, MAX_CAPACITY, MAX_NAME_LEN, MAX_READERS,
    PAYLOAD_ALIGN, TYPE_HASH_LEN,
};
#[cfg(not(loom))]
pub use lock::FileLock;
pub use pilock::PiLock;
pub use proc::{pid_runs, random_bytes, Identity};
#[cfg(not(loom))]
pub use reader::{Held, Reader, Sample, Watcher};
#[cfg(not(loom))]
pub use registry::{reclaim_dead_readers, remove_orphan_hazards};
#[cfg(not(loom))]
pub use status::{
    read_status, request, request_within, scan_status, wait_rung, CycleStatus, RequestError, StatusInfo, StatusPages,
    StatusWatch, StatusWriter, CYCLE_HELD, CYCLE_RUNNING, CYCLE_SERVING, CYCLE_STOPPED, CYCLE_WITHHELD, LATE_OWN_WORK,
    LATE_PREEMPTED, LATE_UNKNOWN, LATE_WOKEN_LATE, MAX_ROLE, MAX_STATUS_NAME,
};
#[cfg(not(loom))]
pub use topic::{
    slot_name, slots, topic_key, valid_writer_id, writers, writers_of, Bell, Epoch, Relay, Stop, MAX_WRITER_ID_LEN,
    WRITER_SEPARATOR,
};
#[cfg(not(loom))]
pub use trace::{
    scan_traces, Span, TraceReader, TraceWriter, DEFAULT_TRACE_CAPACITY, MAX_SPAN_NAME, MAX_SPAN_NAMES,
    MAX_TRACE_OWNER, SPAN_HELD, SPAN_OTHER, SPAN_STEP, SPAN_WITHHELD,
};
#[cfg(not(loom))]
pub use worker::{of_crom, run_under_priority, Worker};
#[cfg(not(loom))]
pub use writer::{remove_stale, Loan, Writer, WriterConfig};

#[cfg(all(test, not(loom)))]
#[allow(unsafe_code)]
mod tests;
