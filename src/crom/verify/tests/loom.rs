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

//! Model checking of the pin/publish protocol with loom.
//!
//! Run with: RUSTFLAGS="--cfg loom" cargo test -p crom-shm --test loom --release
//!
//! loom models `SeqCst` accesses as `AcqRel`, which alone would make any hazard
//! pointer scheme look broken; `protocol::barrier` (a `SeqCst` fence under
//! loom, nothing otherwise) restores the store-load ordering the real code
//! gets from `SeqCst`. So this checks the algorithm, not the choice of orderings.
//!
//! Buffers are `loom::cell::UnsafeCell`: loom reports any write that is not
//! ordered after every read, i.e. a pinned buffer being rewritten.
#![cfg(loom)]

use std::sync::atomic::Ordering::SeqCst;

use crom_shm_verify::protocol::{
    barrier, busy_words, finish_wait, idx_of, notify_publish, pick_free, pin, prepare_wait, publish, seq_of, unpin,
    AtomicU32, AtomicU64, NO_HAZARD,
};
use loom::cell::UnsafeCell;
use loom::sync::atomic::AtomicBool;
use loom::sync::Arc;
use loom::thread;

/// Shared state of one slot with `R` reader entries and `R + 2` buffers.
struct Slot<const R: usize> {
    latest: AtomicU64,
    generation: AtomicU64,
    active: [AtomicBool; R],
    hazards: [AtomicU64; R],
    buffers: Vec<UnsafeCell<u64>>,
}

impl<const R: usize> Slot<R> {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            latest: AtomicU64::new(0),
            generation: AtomicU64::new(0),
            active: std::array::from_fn(|_| AtomicBool::new(false)),
            hazards: std::array::from_fn(|_| AtomicU64::new(NO_HAZARD)),
            buffers: (0..R + 2).map(|_| UnsafeCell::new(0)).collect(),
        })
    }

    /// Reader registration: entry active, then generation bump, before any pin.
    fn register(&self, r: usize) {
        self.active[r].store(true, SeqCst);
        self.generation.fetch_add(1, SeqCst);
        // loom treats SeqCst as AcqRel: spell out the store-load barrier.
        barrier();
    }

    /// Reads the pinned buffer and checks it holds the pinned sequence number.
    fn read(&self, word: u64) {
        let value = self.buffers[idx_of(word) as usize].with(|p| unsafe { *p });
        assert_eq!(value, seq_of(word), "pinned buffer was rewritten");
    }
}

/// How the writer picks its buffer (the real way and two broken ones).
#[derive(Clone, Copy, PartialEq)]
enum WriterKind {
    Correct,
    /// Never looks at the generation: misses readers registered later.
    IgnoresGeneration,
    /// Re-reads every hazard for each candidate (the pre-fix algorithm).
    RescansHazards,
}

/// The writer of the model: `publications` samples, as `Writer::loan` + `commit` do.
fn writer<const R: usize>(slot: &Slot<R>, publications: u64, kind: WriterKind) {
    let n = (R + 2) as u32;
    let mut known = [false; R];
    let mut seen_generation = None;
    let mut busy = vec![0u64; busy_words(n)];
    let mut latest_idx = 0;
    for seq in 1..=publications {
        let generation = slot.generation.load(SeqCst);
        if kind != WriterKind::IgnoresGeneration && seen_generation != Some(generation) {
            for r in 0..R {
                known[r] = slot.active[r].load(SeqCst);
            }
            seen_generation = Some(generation);
        }
        let hazards = slot.hazards.iter().zip(known).filter(|(_, k)| *k).map(|(h, _)| h);
        let picked = if kind == WriterKind::RescansHazards {
            (0..n).find(|&c| c != latest_idx && !hazards.clone().any(|h| h.load(SeqCst) == u64::from(c)))
        } else {
            pick_free(n, latest_idx, hazards, &mut busy)
        };
        let idx = picked.expect("wait-freedom: a buffer must always be free");
        slot.buffers[idx as usize].with_mut(|p| unsafe { *p = seq });
        publish(&slot.latest, seq, idx);
        latest_idx = idx;
    }
}

/// A reader that registers and then pins and reads `gets` times.
fn reader<const R: usize>(slot: &Slot<R>, r: usize, gets: usize, validate: bool) {
    slot.register(r);
    let mut last = 0;
    for _ in 0..gets {
        let pinned = if validate { pin(&slot.latest, &slot.hazards[r]) } else { pin_unvalidated(slot, r) };
        if let Some(word) = pinned {
            assert!(seq_of(word) >= last, "sequence went back");
            last = seq_of(word);
            slot.read(word);
        }
    }
    unpin(&slot.hazards[r]);
}

/// Broken pin: publishes the hazard but does not re-check `latest`.
fn pin_unvalidated<const R: usize>(slot: &Slot<R>, r: usize) -> Option<u64> {
    let word = slot.latest.load(SeqCst);
    if seq_of(word) == 0 {
        return None;
    }
    slot.hazards[r].store(u64::from(idx_of(word)), SeqCst);
    barrier();
    Some(word)
}

fn model<const R: usize>(publications: u64, gets: usize, kind: WriterKind, validate: bool) {
    model_with::<R>(None, publications, gets, kind, validate);
}

/// As `model`, optionally overriding the preemption bound (else LOOM_MAX_PREEMPTIONS).
fn model_with<const R: usize>(bound: Option<usize>, publications: u64, gets: usize, kind: WriterKind, validate: bool) {
    let mut builder = loom::model::Builder::new();
    if bound.is_some() {
        builder.preemption_bound = bound;
    }
    builder.check(move || {
        let slot = Slot::<R>::new();
        let readers: Vec<_> = (0..R)
            .map(|r| {
                let slot = Arc::clone(&slot);
                thread::spawn(move || reader(&slot, r, gets, validate))
            })
            .collect();
        writer(&slot, publications, kind);
        for handle in readers {
            handle.join().unwrap();
        }
    });
}

#[test]
fn one_reader_never_sees_a_rewritten_buffer() {
    // 4 publications over 3 buffers: every buffer is reused at least once.
    model::<1>(4, 2, WriterKind::Correct, true);
}

#[test]
fn one_reader_holding_across_many_publications() {
    model::<1>(5, 1, WriterKind::Correct, true);
}

#[test]
fn two_readers_never_see_a_rewritten_buffer() {
    model::<2>(3, 2, WriterKind::Correct, true);
}

#[test]
fn correct_writer_keeps_wait_freedom_where_the_rescanning_one_loses_it() {
    // Same scenario and bound as the negative test below.
    model_with::<1>(Some(6), 5, 2, WriterKind::Correct, true);
}

#[test]
fn reader_registering_while_the_writer_publishes_is_honoured() {
    // The reader thread starts late relative to the writer in many interleavings.
    model::<1>(4, 3, WriterKind::Correct, true);
}

// ---------- the model has teeth: broken variants are caught ----------

#[test]
#[should_panic]
fn broken_pin_without_validation_is_caught() {
    model::<1>(4, 2, WriterKind::Correct, false);
}

#[test]
#[should_panic]
fn broken_writer_ignoring_registrations_is_caught() {
    model::<1>(4, 2, WriterKind::IgnoresGeneration, true);
}

#[test]
#[should_panic(expected = "wait-freedom")]
fn broken_writer_rescanning_hazards_loses_wait_freedom() {
    // Needs a stale tentative hazard stored in the middle of the scan:
    // 5 publications and 6 preemptions to reach it.
    model_with::<1>(Some(6), 5, 2, WriterKind::RescansHazards, true);
}

// ---------- blocking wait: no lost wake-up ----------

/// A futex: "sleep unless the word differs", atomic with respect to wakes.
///
/// The kernel compares and enqueues under one lock, and a wake takes the same
/// lock; a mutex and a condition variable model exactly that. A sleeper that
/// is never woken shows up in loom as a deadlock.
struct Futex {
    lock: loom::sync::Mutex<()>,
    queue: loom::sync::Condvar,
}

impl Futex {
    fn new() -> Self {
        Self { lock: loom::sync::Mutex::new(()), queue: loom::sync::Condvar::new() }
    }

    /// FUTEX_WAIT without timeout: returns at once if `*word != expected`.
    fn wait(&self, word: &AtomicU32, expected: u32) {
        let guard = self.lock.lock().unwrap();
        if word.load(SeqCst) != expected {
            return;
        }
        drop(self.queue.wait(guard).unwrap());
    }

    /// FUTEX_WAKE of every sleeper.
    fn wake_all(&self) {
        let _guard = self.lock.lock().unwrap();
        self.queue.notify_all();
    }
}

struct WaitSlot {
    latest: AtomicU64,
    notify: AtomicU32,
    waiting: [AtomicU32; 2],
    futex: Futex,
}

impl WaitSlot {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            latest: AtomicU64::new(0),
            notify: AtomicU32::new(0),
            waiting: [AtomicU32::new(0), AtomicU32::new(0)],
            futex: Futex::new(),
        })
    }
}

#[derive(Clone, Copy, PartialEq)]
enum WaiterKind {
    Correct,
    /// Looks for a sample only before announcing itself, never after.
    ChecksOnlyBeforeAnnouncing,
}

#[derive(Clone, Copy, PartialEq)]
enum NotifierKind {
    Correct,
    /// Looks for sleepers before publishing instead of after.
    ChecksWaitersBeforePublishing,
}

/// `Reader::wait` without timeout, until a sample newer than `last_seq` exists.
fn wait_for_sample(slot: &WaitSlot, r: usize, last_seq: u64, kind: WaiterKind) -> u64 {
    loop {
        let seq = seq_of(slot.latest.load(SeqCst));
        if seq != last_seq {
            return seq;
        }
        let pending = || seq_of(slot.latest.load(SeqCst)) != last_seq;
        let expected = match kind {
            WaiterKind::Correct => prepare_wait(&slot.waiting[r], &slot.notify, pending),
            WaiterKind::ChecksOnlyBeforeAnnouncing => {
                // The check above is all it does; the sample may arrive right here.
                slot.waiting[r].store(1, SeqCst);
                barrier();
                Some(slot.notify.load(SeqCst))
            }
        };
        if let Some(expected) = expected {
            slot.futex.wait(&slot.notify, expected);
            finish_wait(&slot.waiting[r]);
        }
    }
}

/// `Loan::commit`: publish, then notify.
fn publish_and_notify(slot: &WaitSlot, seq: u64, readers: usize, kind: NotifierKind) {
    let wake = match kind {
        NotifierKind::Correct => {
            publish(&slot.latest, seq, 0);
            notify_publish(&slot.notify, slot.waiting[..readers].iter())
        }
        NotifierKind::ChecksWaitersBeforePublishing => {
            let any = slot.waiting[..readers].iter().any(|w| w.load(SeqCst) != 0);
            publish(&slot.latest, seq, 0);
            slot.notify.fetch_add(1, SeqCst);
            any
        }
    };
    if wake {
        slot.futex.wake_all();
    }
}

fn wait_model(readers: usize, publications: u64, waiter: WaiterKind, notifier: NotifierKind) {
    loom::model(move || {
        let slot = WaitSlot::new();
        let handles: Vec<_> = (0..readers)
            .map(|r| {
                let slot = Arc::clone(&slot);
                thread::spawn(move || {
                    // Follows the writer to the last sample; sleeps whenever it is ahead.
                    let mut last = 0;
                    while last < publications {
                        let seq = wait_for_sample(&slot, r, last, waiter);
                        assert!(seq > last, "woke up without a newer sample");
                        last = seq;
                    }
                    assert_eq!(slot.waiting[r].load(SeqCst), 0, "left its announcement behind");
                })
            })
            .collect();
        for seq in 1..=publications {
            publish_and_notify(&slot, seq, readers, notifier);
        }
        for handle in handles {
            handle.join().unwrap();
        }
    });
}

#[test]
fn one_waiter_never_misses_a_wake_up() {
    wait_model(1, 2, WaiterKind::Correct, NotifierKind::Correct);
}

#[test]
fn two_waiters_never_miss_a_wake_up() {
    wait_model(2, 1, WaiterKind::Correct, NotifierKind::Correct);
}

// A lost wake-up is a thread asleep for ever: loom reports it as a deadlock and
// the panic cannot be caught cleanly (it fires again while unwinding). So each
// broken variant runs in a child process, which must die saying "deadlock".

#[test]
#[ignore = "broken on purpose; run by broken_waiter_not_rechecking_after_announcing_is_caught"]
fn model_broken_waiter() {
    wait_model(1, 1, WaiterKind::ChecksOnlyBeforeAnnouncing, NotifierKind::Correct);
}

#[test]
#[ignore = "broken on purpose; run by broken_writer_checking_waiters_before_publishing_is_caught"]
fn model_broken_notifier() {
    wait_model(1, 1, WaiterKind::Correct, NotifierKind::ChecksWaitersBeforePublishing);
}

/// Runs one ignored test of this binary in a child and requires a loom deadlock.
fn must_deadlock(test: &str) {
    use std::io::Read;
    use std::process::{Command, Stdio};
    use std::time::{Duration, Instant};

    let mut child = Command::new(std::env::current_exe().unwrap())
        .args([test, "--exact", "--ignored", "--test-threads=1"])
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let mut pipes = (child.stdout.take().unwrap(), child.stderr.take().unwrap());
    let reader = std::thread::spawn(move || {
        let mut text = String::new();
        let _ = pipes.0.read_to_string(&mut text);
        let _ = pipes.1.read_to_string(&mut text);
        text
    });
    let deadline = Instant::now() + Duration::from_secs(120);
    let status = loop {
        if let Some(status) = child.try_wait().unwrap() {
            break status;
        }
        if Instant::now() > deadline {
            let _ = child.kill();
            let _ = child.wait();
            panic!("{test}: the model did not finish in time");
        }
        std::thread::sleep(Duration::from_millis(5));
    };
    let text = reader.join().unwrap();
    assert!(!status.success(), "{test}: loom found nothing wrong in a broken handshake\n{text}");
    assert!(text.to_lowercase().contains("deadlock"), "{test}: failed for another reason\n{text}");
}

#[test]
fn broken_waiter_not_rechecking_after_announcing_is_caught() {
    must_deadlock("model_broken_waiter");
}

#[test]
fn broken_writer_checking_waiters_before_publishing_is_caught() {
    must_deadlock("model_broken_notifier");
}

// The child harness itself: a correct model run the same way must succeed.
#[test]
fn child_harness_does_not_cry_wolf() {
    let out = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["one_waiter_never_misses_a_wake_up", "--exact", "--test-threads=1"])
        .output()
        .unwrap();
    assert!(out.status.success());
}
