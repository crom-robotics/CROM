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

//! Model checking of the mailbox ring (`crom_shm::ring`) with loom: two producers and one
//! consumer, every interleaving. What went in comes out, once, each producer's in its
//! order; a ring with room for everything refuses nothing; and a cell is never written
//! while the consumer reads it (loom's `UnsafeCell` reports it). Nobody spins: a producer
//! tries once, the consumer a fixed number of times (loom cannot explore spin loops).
//! That full is said exactly when the ring is full is checked by `ring_model.rs`.
//!
//! Run with: RUSTFLAGS="--cfg loom" cargo test --manifest-path verify/Cargo.toml --release --test loom_ring
#![cfg(loom)]

use crom_shm_verify::ring::{claim, commit, initial, ready, release, AtomicU64};
use loom::cell::UnsafeCell;
use loom::sync::Arc;
use loom::thread;

struct Ring {
    tail: AtomicU64,
    stamps: Vec<AtomicU64>,
    cells: Vec<UnsafeCell<u64>>,
}

impl Ring {
    fn new(cap: u64) -> Arc<Self> {
        Arc::new(Ring {
            tail: AtomicU64::new(0),
            stamps: (0..cap).map(|i| AtomicU64::new(initial(i))).collect(),
            cells: (0..cap).map(|_| UnsafeCell::new(0)).collect(),
        })
    }

    fn cap(&self) -> u64 {
        self.stamps.len() as u64
    }

    fn cell(&self, pos: u64) -> usize {
        (pos % self.cap()) as usize
    }

    // Sends `value` the real way; `false` if full.
    fn send(&self, value: u64) -> bool {
        let Some(pos) = claim(&self.tail, |p| &self.stamps[self.cell(p)]) else { return false };
        let cell = self.cell(pos);
        self.cells[cell].with_mut(|p| unsafe { *p = value });
        commit(&self.stamps[cell], pos);
        true
    }

    // A broken send: writes a cell without claiming it first.
    fn send_unclaimed(&self, value: u64) -> bool {
        let pos = self.tail.load(std::sync::atomic::Ordering::SeqCst);
        let cell = self.cell(pos);
        self.cells[cell].with_mut(|p| unsafe { *p = value });
        self.tail.store(pos + 1, std::sync::atomic::Ordering::SeqCst);
        commit(&self.stamps[cell], pos);
        true
    }

    fn take(&self, head: &mut u64) -> Option<u64> {
        let cell = self.cell(*head);
        if !ready(&self.stamps[cell], *head) {
            return None;
        }
        let value = self.cells[cell].with(|p| unsafe { *p });
        release(&self.stamps[cell], *head, self.cap());
        *head += 1;
        Some(value)
    }
}

// Producer `id` tries to send `count` messages (id * 100 + n) once each, and says which
// went in: full is said, never waited for.
fn producer(ring: &Ring, id: u64, count: u64, broken: bool) -> Vec<u64> {
    (0..count)
        .map(|n| id * 100 + n)
        .filter(|value| if broken { ring.send_unclaimed(*value) } else { ring.send(*value) })
        .collect()
}

// Takes what there is, `attempts` times while the producers run, then the rest once they
// are done: exactly what went in, each producer's in its order, nothing twice.
fn model(cap: u64, each: u64, attempts: usize, broken: bool) {
    let mut builder = loom::model::Builder::new();
    builder.preemption_bound = Some(3);
    builder.check(move || {
        let ring = Ring::new(cap);
        let producers: Vec<_> = (1..=2)
            .map(|id| {
                let ring = ring.clone();
                thread::spawn(move || producer(&ring, id, each, broken))
            })
            .collect();
        let mut head = 0;
        let mut got = Vec::new();
        for _ in 0..attempts {
            if let Some(value) = ring.take(&mut head) {
                got.push(value);
            }
        }
        let sent: Vec<Vec<u64>> = producers.into_iter().map(|p| p.join().unwrap()).collect();
        while let Some(value) = ring.take(&mut head) {
            got.push(value);
        }
        for (i, mine) in sent.iter().enumerate() {
            let id = i as u64 + 1;
            let received: Vec<u64> = got.iter().copied().filter(|v| v / 100 == id).collect();
            assert_eq!(&received, mine, "producer {id}: what went in is what came out, in order");
        }
        assert_eq!(got.len(), sent.iter().map(Vec::len).sum::<usize>(), "a message nobody sent");
        // With room for everything, nothing was refused.
        if cap >= 2 * each {
            assert!(sent.iter().all(|mine| mine.len() as u64 == each), "refused with room left");
        }
    });
}

#[test]
fn two_producers_one_consumer_in_a_ring_of_one() {
    model(1, 2, 2, false);
}

#[test]
fn two_producers_one_consumer_in_a_ring_of_two() {
    model(2, 2, 2, false);
}

#[test]
fn a_ring_with_room_for_all_refuses_nothing() {
    model(4, 2, 1, false);
}

#[test]
#[should_panic]
fn broken_send_without_a_claim_is_caught() {
    model(2, 1, 1, true);
}
