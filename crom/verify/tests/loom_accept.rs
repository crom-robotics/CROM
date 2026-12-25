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

//! Every interleaving of the two-phase acceptance of an input (D-166, `crom/src/io.rs`:
//! `RawIn::candidate`, `accept`, `refuse`) against a writer that publishes while the input
//! reads. Taking a sample gives a candidate (its bytes, its sequence and its expiry, all read
//! under one pin of the store) and consumes it; a decode that succeeds accepts the three
//! together, one that fails leaves the port as it was. Whatever the order: the value, the
//! information and the expiry the port holds always belong to one sample, a malformed sample
//! never changes them, and no sample is offered twice.
//!
//! The pin is the real one (`protocol.rs`, as in `loom.rs`); the port's words are those of
//! `io.rs`, copied (that file is not built here).

#![cfg(loom)]

use std::sync::atomic::Ordering::SeqCst;

use crom_shm_verify::protocol::{barrier, idx_of, pick_free, pin, publish, seq_of, unpin, AtomicU64, NO_HAZARD};
use loom::cell::UnsafeCell;
use loom::sync::atomic::AtomicBool;
use loom::sync::Arc;
use loom::thread;

// What a sample that does not decode carries.
const MALFORMED: u64 = u64::MAX;

#[derive(Clone, Copy, PartialEq, Debug)]
enum Kind {
    Correct,
    // Sets the expiry when the sample is taken, before it is decoded (I01).
    ExpiryAtTake,
    // Reads the information of the accepted sample from the store again when accepting.
    InfoAtAccept,
    // Counts a sample as taken only when it is accepted: a refused one comes back.
    TakenOnAccept,
}

// One writer, one reader, three buffers: [sequence, value, expiry] in each.
struct Slot {
    latest: AtomicU64,
    active: AtomicBool,
    hazard: AtomicU64,
    buffers: Vec<UnsafeCell<[u64; 3]>>,
}

// Sample n: value n * 100 and expiry n * 10; the even ones do not decode.
fn sample(n: u64) -> [u64; 3] {
    [n, if n & 1 == 0 { MALFORMED } else { n * 100 }, n * 10]
}

fn writer(slot: &Slot, publications: u64) {
    let mut busy = [0u64; 1];
    let mut latest_idx = 0;
    for seq in 1..=publications {
        let known = slot.active.load(SeqCst);
        let hazards = std::iter::once(&slot.hazard).filter(|_| known);
        let idx = pick_free(3, latest_idx, hazards, &mut busy).expect("a free buffer");
        slot.buffers[idx as usize].with_mut(|p| unsafe { *p = sample(seq) });
        publish(&slot.latest, seq, idx);
        latest_idx = idx;
    }
}

#[derive(Default)]
struct Port {
    // The accepted sample: value, sequence, expiry (0 for none).
    value: u64,
    seq: u64,
    expiry: u64,
    taken: u64,
    offered: Vec<u64>,
}

// Reads the latest sample under a pin, if it is newer than `after`.
fn read_pinned(slot: &Slot, after: u64) -> Option<[u64; 3]> {
    let word = pin(&slot.latest, &slot.hazard)?;
    let got = (seq_of(word) > after).then(|| slot.buffers[idx_of(word) as usize].with(|p| unsafe { *p }));
    unpin(&slot.hazard);
    if let Some(s) = got {
        assert_eq!(s[0], seq_of(word), "a pinned buffer was rewritten");
    }
    got
}

impl Port {
    fn get(&mut self, slot: &Slot, kind: Kind) {
        let Some([seq, value, expiry]) = read_pinned(slot, self.taken) else { return };
        assert!(!self.offered.contains(&seq), "sample {seq} offered twice");
        self.offered.push(seq);
        if kind != Kind::TakenOnAccept {
            self.taken = seq;
        }
        if kind == Kind::ExpiryAtTake {
            self.expiry = expiry;
        }
        if value == MALFORMED {
            // Refused: the port keeps what it held.
            return;
        }
        let (seq, expiry) = match kind {
            Kind::InfoAtAccept => read_pinned(slot, 0).map_or((seq, expiry), |s| (s[0], s[2])),
            _ => (seq, expiry),
        };
        (self.value, self.seq, self.expiry, self.taken) = (value, seq, expiry, seq);
    }

    // Nothing accepted yet is sample 0: no value, no expiry.
    fn whole(&self) {
        assert_eq!(
            (self.value, self.expiry),
            (self.seq * 100, self.seq * 10),
            "value, information and expiry of different samples"
        );
    }
}

fn model(publications: u64, gets: usize, kind: Kind) {
    loom::model(move || {
        let slot = Arc::new(Slot {
            latest: AtomicU64::new(0),
            active: AtomicBool::new(false),
            hazard: AtomicU64::new(NO_HAZARD),
            buffers: (0..3).map(|_| UnsafeCell::new([0; 3])).collect(),
        });
        // Registered before the writer starts.
        slot.active.store(true, SeqCst);
        barrier();
        let w = {
            let slot = slot.clone();
            thread::spawn(move || writer(&slot, publications))
        };
        let mut port = Port::default();
        for _ in 0..gets {
            port.get(&slot, kind);
            port.whole();
        }
        w.join().unwrap();
        port.get(&slot, kind);
        port.whole();
    });
}

#[test]
fn value_information_and_expiry_are_accepted_together() {
    model(3, 2, Kind::Correct);
}

#[test]
#[should_panic(expected = "different samples")]
fn broken_expiry_set_before_decoding_is_caught() {
    model(2, 1, Kind::ExpiryAtTake);
}

#[test]
#[should_panic(expected = "different samples")]
fn broken_information_read_again_when_accepting_is_caught() {
    model(2, 1, Kind::InfoAtAccept);
}

#[test]
#[should_panic(expected = "offered twice")]
fn broken_refused_sample_not_consumed_is_caught() {
    model(2, 1, Kind::TakenOnAccept);
}
