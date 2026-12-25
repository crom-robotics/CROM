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

//! Every interleaving of the page of the domain clock (D-26, D-168, `crom-shm/src/clock.rs`):
//! a seqlock whose sequence word is also the futex readers sleep on. The source makes the
//! word odd, writes the fields, makes it even and wakes the sleepers (`change`); a reader
//! reads the fields between two equal even loads (`look`) and, finding the page in the middle
//! of a write, sleeps on the word with the odd value it saw instead of spinning (`state_of`).
//! Whatever the order, a reader never returns fields of two writes, and never sleeps through
//! the end of the write it waits for (loom reports a deadlock otherwise).
//!
//! The futex is a lock and a condition: waiting compares the word and sleeps under the lock,
//! as the kernel compares it under the lock of its hash bucket; waking takes the same lock.
//! The bound of the real wait (`READ_BOUND`) is left out: it is the last guard, not what
//! wakes a reader. The words are those of `clock.rs`, copied: that file maps a file and asks
//! the lock of the source, which are not built here.

#![cfg(loom)]

use loom::sync::atomic::{AtomicU32, AtomicU64};
// std's Arc: a lost wake-up ends the model with a deadlock, and loom's Arc cannot be dropped then.
use loom::sync::{Condvar, Mutex};
use loom::thread;
use std::sync::atomic::Ordering::SeqCst;
use std::sync::Arc;

#[derive(Clone, Copy, PartialEq, Debug)]
enum Kind {
    Correct,
    // The reader does not load the sequence again after reading the fields.
    NoRecheck,
    // The source wakes the sleepers before it makes the word even.
    WakesFirst,
}

struct Futex {
    bucket: Mutex<()>,
    woken: Condvar,
}

impl Futex {
    fn wait(&self, word: &AtomicU32, expected: u32) {
        let bucket = self.bucket.lock().unwrap();
        if word.load(SeqCst) == expected {
            drop(self.woken.wait(bucket).unwrap());
        }
    }

    fn wake_all(&self) {
        let _bucket = self.bucket.lock().unwrap();
        self.woken.notify_all();
    }
}

// Two fields that every write sets to the same value: a reading where they differ is torn.
struct Page {
    seq: AtomicU32,
    base: AtomicU64,
    pace: AtomicU64,
    futex: Futex,
}

fn change(p: &Page, value: u64, kind: Kind) {
    let start = p.seq.load(SeqCst) | 1;
    p.seq.store(start, SeqCst);
    p.base.store(value, SeqCst);
    p.pace.store(value, SeqCst);
    if kind == Kind::WakesFirst {
        p.futex.wake_all();
        p.seq.store(start.wrapping_add(1), SeqCst);
        return;
    }
    p.seq.store(start.wrapping_add(1), SeqCst);
    p.futex.wake_all();
}

fn look(p: &Page, kind: Kind) -> Option<(u64, u64)> {
    let before = p.seq.load(SeqCst);
    if before & 1 == 1 {
        return None;
    }
    let state = (p.base.load(SeqCst), p.pace.load(SeqCst));
    if kind == Kind::NoRecheck {
        return Some(state);
    }
    (p.seq.load(SeqCst) == before).then_some(state)
}

// `state_of` with a live source (its lock is held) and one look before each sleep.
fn state_of(p: &Page, kind: Kind) -> (u64, u64) {
    loop {
        if let Some(state) = look(p, kind) {
            return state;
        }
        let seq = p.seq.load(SeqCst);
        if seq & 1 == 0 {
            continue;
        }
        p.futex.wait(&p.seq, seq);
    }
}

fn model(writes: u64, kind: Kind) {
    loom::model(move || {
        let p = Arc::new(Page {
            seq: AtomicU32::new(0),
            base: AtomicU64::new(0),
            pace: AtomicU64::new(0),
            futex: Futex { bucket: Mutex::new(()), woken: Condvar::new() },
        });
        let reader = {
            let p = p.clone();
            thread::spawn(move || {
                let mut last = 0;
                for _ in 0..2 {
                    let (base, pace) = state_of(&p, kind);
                    assert_eq!(base, pace, "a torn reading of the clock");
                    assert!(base >= last, "the clock went back");
                    last = base;
                }
            })
        };
        for value in 1..=writes {
            change(&p, value, kind);
        }
        reader.join().unwrap();
        assert_eq!(p.seq.load(SeqCst), 2 * writes as u32);
    });
}

#[test]
fn a_reader_never_tears_and_never_sleeps_through_a_write() {
    model(2, Kind::Correct);
}

#[test]
#[should_panic(expected = "torn")]
fn broken_reader_without_the_second_load_is_caught() {
    model(1, Kind::NoRecheck);
}

#[test]
#[should_panic(expected = "deadlock")]
fn broken_source_waking_before_the_even_store_is_caught() {
    model(1, Kind::WakesFirst);
}
