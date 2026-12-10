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

//! Property test of the mailbox ring: random sends, takes and capacities against a
//! queue of the same capacity (one thread: what can be checked exactly).
//!
//! Run with: cargo test --manifest-path verify/Cargo.toml --test ring_model
#![cfg(not(loom))]

use crom_shm::ring::{claim, commit, initial, ready, release, AtomicU64};
use proptest::prelude::*;
use std::collections::VecDeque;

// The ring as `crom::Mailbox` uses it: the protocol here, the cells plain vectors.
struct Ring {
    tail: AtomicU64,
    stamps: Vec<AtomicU64>,
    cells: Vec<Vec<u8>>,
    head: u64,
}

impl Ring {
    fn new(cap: usize) -> Self {
        Ring {
            tail: AtomicU64::new(0),
            stamps: (0..cap as u64).map(|i| AtomicU64::new(initial(i))).collect(),
            cells: vec![Vec::new(); cap],
            head: 0,
        }
    }

    fn cell(&self, pos: u64) -> usize {
        (pos % self.cells.len() as u64) as usize
    }

    fn send(&mut self, bytes: &[u8]) -> bool {
        let Some(pos) = claim(&self.tail, |p| &self.stamps[(p % self.stamps.len() as u64) as usize]) else {
            return false;
        };
        let cell = self.cell(pos);
        self.cells[cell] = bytes.to_vec();
        commit(&self.stamps[cell], pos);
        true
    }

    fn take(&mut self) -> Option<Vec<u8>> {
        let cell = self.cell(self.head);
        if !ready(&self.stamps[cell], self.head) {
            return None;
        }
        let bytes = std::mem::take(&mut self.cells[cell]);
        release(&self.stamps[cell], self.head, self.cells.len() as u64);
        self.head += 1;
        Some(bytes)
    }
}

#[derive(Clone, Debug)]
enum Op {
    Send(Vec<u8>),
    Take,
}

fn op() -> impl Strategy<Value = Op> {
    prop_oneof![
        5 => proptest::collection::vec(any::<u8>(), 0..40).prop_map(Op::Send),
        4 => Just(Op::Take),
    ]
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(1024))]

    #[test]
    fn the_ring_behaves_as_a_bounded_queue(capacity in 1..6usize, ops in proptest::collection::vec(op(), 1..300)) {
        let mut ring = Ring::new(capacity);
        let mut model: VecDeque<Vec<u8>> = VecDeque::new();
        for op in ops {
            match op {
                Op::Send(bytes) => {
                    let sent = ring.send(&bytes);
                    prop_assert_eq!(sent, model.len() < capacity, "full exactly when the queue is");
                    if sent {
                        model.push_back(bytes);
                    }
                }
                Op::Take => prop_assert_eq!(ring.take(), model.pop_front()),
            }
        }
        // What is left comes out in order, and then nothing.
        while let Some(expected) = model.pop_front() {
            prop_assert_eq!(ring.take(), Some(expected));
        }
        prop_assert_eq!(ring.take(), None);
    }
}
