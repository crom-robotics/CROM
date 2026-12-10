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

//! Bounded ring with many producers and one consumer: the protocol of a mailbox between
//! the threads of a process (D-87).
//!
//! This module only uses `core`, and only touches words: where the messages live is the
//! caller's. Like [`crate::protocol`] it is compiled a second time with loom's atomics
//! to check every interleaving (`verify/tests/loom.rs`).
//!
//! State: `tail`, the next position a producer claims, and one `stamp` per cell. Cell
//! `pos % cap` is free for position `pos` when its stamp is `2 pos`, holds the message of
//! `pos` when it is `2 pos + 1`, and is free again for `pos + cap` once the consumer
//! stamps it `2 (pos + cap)`. Free stamps are even and written ones odd, so the two never
//! look alike, whatever the capacity (with `pos + 1` and `pos + cap`, a ring of one cell
//! would take a written cell for a free one: found by the property test). A new ring has
//! the stamp of cell `i` at `2 i` ([`initial`]). The consumer keeps `head` to itself.
//!
//! **Producer**: [`claim`] a position (a compare-and-swap of `tail`, retried only when
//! another producer claimed it first), write the cell, [`commit`] it.
//! **Consumer**: [`ready`] tells whether the cell of `head` holds its message; read it,
//! [`release`] it, move `head` on.
//!
//! A cell is written by the one producer that claimed its position, and read only once
//! its stamp says it was committed; it is written again only after the consumer
//! released it, `cap` positions later. All accesses are `SeqCst`. Full is said, never
//! waited for: [`claim`] returns `None`.

#[cfg(not(loom))]
pub use core::sync::atomic::AtomicU64;
#[cfg(loom)]
pub use loom::sync::atomic::AtomicU64;

use core::sync::atomic::Ordering::SeqCst;

/// The stamp cell `i` starts with.
#[must_use]
pub const fn initial(i: u64) -> u64 {
    2 * i
}

/// Claims the next position for a message, or `None` if the ring is full.
/// `stamp(pos)` is the stamp of the cell of `pos` (cell `pos % cap`).
pub fn claim<'a>(tail: &AtomicU64, stamp: impl Fn(u64) -> &'a AtomicU64) -> Option<u64> {
    let mut pos = tail.load(SeqCst);
    loop {
        let seen = stamp(pos).load(SeqCst);
        if seen == 2 * pos {
            // Free for this position: whoever moves `tail` past it owns it.
            match tail.compare_exchange(pos, pos + 1, SeqCst, SeqCst) {
                Ok(_) => return Some(pos),
                Err(now) => pos = now,
            }
        } else if seen < 2 * pos {
            // The cell is still the one of `pos - cap` (written, or being written): full.
            return None;
        } else {
            // Another producer moved on meanwhile: look again.
            pos = tail.load(SeqCst);
        }
    }
}

/// Makes the message of `pos` visible to the consumer.
pub fn commit(stamp: &AtomicU64, pos: u64) {
    stamp.store(2 * pos + 1, SeqCst);
}

/// Whether the cell of `head` holds the message of `head`.
pub fn ready(stamp: &AtomicU64, head: u64) -> bool {
    stamp.load(SeqCst) == 2 * head + 1
}

/// Frees the cell of `head` for the position `cap` later.
pub fn release(stamp: &AtomicU64, head: u64, cap: u64) {
    stamp.store(2 * (head + cap), SeqCst);
}
