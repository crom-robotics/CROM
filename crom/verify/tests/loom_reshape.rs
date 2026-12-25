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

//! Every interleaving of a writer that moves (D-165, `crom/src/io.rs`: `RawOut::reshape`,
//! `Sources::take_prepared`; the listing is the discoverer's, D-170) while a reader with
//! history looks at the directory. The writer makes a new slot of its lineage, copies the
//! old slot's history into it with the same sequence numbers, then closes the old slot,
//! and writes on in the new one; it moves twice, so a slot can live between two looks of
//! the reader. The reader lists the directory after loading its epoch (the discoverer's
//! round, `crom-shm/src/discoverer.rs`); a new slot of a lineage it reads inherits what
//! the old source had taken (the old one gives nothing more); a slot gone is forgotten
//! once nothing unread is left in it. Whatever the order: every sequence is delivered
//! once, in order, and none is lost.
//!
//! The words are those of the directory (epoch, the slots present) and of the history
//! rings (entries, then their count); `io.rs` is not built here, its steps are copied.

#![cfg(loom)]

use loom::sync::atomic::{AtomicU64, AtomicUsize};
use loom::sync::Arc;
use loom::thread;
use std::sync::atomic::Ordering::{AcqRel, Acquire, Release};

const SLOTS: usize = 3;
const DEPTH: usize = 2;

#[derive(Clone, Copy, PartialEq, Debug)]
enum Kind {
    Correct,
    // The writer does not carry its history into the new slot.
    NoCopy,
    // The writer closes the old slot before the new one is in the directory.
    ClosesFirst,
    // The reader starts a new slot of a lineage it reads from zero.
    NoInherit,
}

struct History {
    entries: [AtomicU64; DEPTH],
    len: AtomicUsize,
}

impl History {
    fn push(&self, seq: u64) {
        let n = self.len.load(Acquire);
        self.entries[n].store(seq, Release);
        self.len.store(n + 1, Release);
    }
}

struct Domain {
    epoch: AtomicU64,
    // One bit per slot of the writer's lineage.
    present: AtomicU64,
    slots: [History; SLOTS],
}

impl Domain {
    fn new() -> Arc<Self> {
        let history = || History { entries: std::array::from_fn(|_| AtomicU64::new(0)), len: AtomicUsize::new(0) };
        Arc::new(Domain {
            epoch: AtomicU64::new(0),
            present: AtomicU64::new(0),
            slots: std::array::from_fn(|_| history()),
        })
    }

    fn open(&self, slot: usize) {
        self.present.fetch_or(1 << slot, AcqRel);
        self.epoch.fetch_add(1, AcqRel);
    }

    fn close(&self, slot: usize) {
        self.present.fetch_and(!(1 << slot), AcqRel);
        self.epoch.fetch_add(1, AcqRel);
    }
}

// The writer moves from `from` to `from + 1`.
fn reshape(d: &Domain, from: usize, kind: Kind) {
    let to = from + 1;
    if kind == Kind::ClosesFirst {
        d.close(from);
    }
    d.open(to);
    if kind != Kind::NoCopy {
        let old = &d.slots[from];
        for entry in old.entries.iter().take(old.len.load(Acquire)) {
            d.slots[to].push(entry.load(Acquire));
        }
    }
    if kind != Kind::ClosesFirst {
        d.close(from);
    }
}

struct Source {
    slot: usize,
    taken: u64,
    // Whether its history is still read (false once a newer slot of its lineage took over).
    history: bool,
}

#[derive(Default)]
struct Reader {
    seen: Option<u64>,
    list: Vec<Source>,
    delivered: Vec<u64>,
}

impl Reader {
    fn unread(d: &Domain, s: &Source) -> bool {
        let h = &d.slots[s.slot];
        s.history && (0..h.len.load(Acquire)).any(|i| h.entries[i].load(Acquire) > s.taken)
    }

    fn look(&mut self, d: &Domain, kind: Kind) {
        // Loaded before listing (a round of the discoverer): a change during it is seen next time.
        let epoch = d.epoch.load(Acquire);
        if self.seen != Some(epoch) {
            let present = d.present.load(Acquire);
            for slot in (0..SLOTS).filter(|s| present & (1 << s) != 0) {
                if self.list.iter().any(|s| s.slot == slot) {
                    continue;
                }
                let before = self.list.iter().position(|s| s.history).filter(|_| kind != Kind::NoInherit);
                let taken = match before {
                    Some(i) => {
                        self.list[i].history = false;
                        self.list[i].taken
                    }
                    None => 0,
                };
                self.list.push(Source { slot, taken, history: true });
            }
            let mut i = 0;
            while i < self.list.len() {
                if present & (1 << self.list[i].slot) == 0 && !Self::unread(d, &self.list[i]) {
                    self.list.remove(i);
                } else {
                    i += 1;
                }
            }
            self.seen = Some(epoch);
        }
        for s in self.list.iter_mut().filter(|s| s.history) {
            let h = &d.slots[s.slot];
            for entry in h.entries.iter().take(h.len.load(Acquire)) {
                let seq = entry.load(Acquire);
                if seq > s.taken {
                    let last = self.delivered.last().copied().unwrap_or(0);
                    assert!(seq > last, "sequence {seq} delivered after {last}: twice or out of order");
                    self.delivered.push(seq);
                    s.taken = seq;
                }
            }
        }
    }
}

fn model(kind: Kind) {
    loom::model(move || {
        let d = Domain::new();
        d.open(0);
        d.slots[0].push(1);
        let mut reader = Reader::default();
        reader.look(&d, kind);
        let writer = {
            let d = d.clone();
            thread::spawn(move || {
                reshape(&d, 0, kind);
                d.slots[1].push(2);
                reshape(&d, 1, kind);
            })
        };
        reader.look(&d, kind);
        writer.join().unwrap();
        reader.look(&d, kind);
        assert_eq!(reader.delivered, [1, 2], "what the writer kept was lost");
    });
}

#[test]
fn a_writer_that_moves_twice_loses_nothing_and_repeats_nothing() {
    model(Kind::Correct);
}

#[test]
#[should_panic(expected = "lost")]
fn broken_writer_not_carrying_its_history_is_caught() {
    model(Kind::NoCopy);
}

#[test]
#[should_panic(expected = "twice")]
fn broken_writer_closing_before_opening_is_caught() {
    model(Kind::ClosesFirst);
}

#[test]
#[should_panic(expected = "twice")]
fn broken_reader_not_inheriting_by_lineage_is_caught() {
    model(Kind::NoInherit);
}
