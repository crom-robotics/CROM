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
    barrier, busy_words, finish_wait, idx_of, notify_publish, pick_free, pick_free_helping, pin, pin_helped,
    prepare_wait, publish, seq_of, unpin, AtomicU32, AtomicU64, Helped, NO_HAZARD, NO_TOKEN,
};
use loom::cell::UnsafeCell;
use loom::sync::atomic::AtomicBool;
use loom::sync::Arc;
use loom::thread;

/// Shared state of one slot with `R` reader entries and `R + 2` buffers. Since D-170 the
/// discoverer of the writer's process takes a reader into the table its publications scan
/// (`table`), and only then lets it pin (`acked`).
struct Slot<const R: usize> {
    latest: AtomicU64,
    active: [AtomicBool; R],
    table: [AtomicBool; R],
    acked: [AtomicBool; R],
    hazards: [AtomicU64; R],
    buffers: Vec<UnsafeCell<u64>>,
}

impl<const R: usize> Slot<R> {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            latest: AtomicU64::new(0),
            active: std::array::from_fn(|_| AtomicBool::new(false)),
            table: std::array::from_fn(|_| AtomicBool::new(false)),
            acked: std::array::from_fn(|_| AtomicBool::new(false)),
            hazards: std::array::from_fn(|_| AtomicU64::new(NO_HAZARD)),
            buffers: (0..R + 2).map(|_| UnsafeCell::new(0)).collect(),
        })
    }

    /// Reader registration: entry active, then it waits until its writer took it
    /// (`Reader::taken`) before any pin. Whether it was taken: with two readers it looks only
    /// twice (waiting longer has more interleavings than loom explores), and reads nothing if
    /// it was not.
    fn register(&self, r: usize) -> bool {
        self.active[r].store(true, SeqCst);
        // loom treats SeqCst as AcqRel: spell out the store-load barrier.
        barrier();
        let mut looks = 0;
        while !self.acked[r].load(SeqCst) {
            looks += 1;
            if R > 1 && looks > 2 {
                return false;
            }
            thread::yield_now();
        }
        barrier();
        true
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
    /// Takes the table once, never the ones published later: misses readers taken later.
    IgnoresTable,
    /// Re-reads every hazard for each candidate (the pre-fix algorithm).
    RescansHazards,
}

/// The writer of the model: `publications` samples, as `Writer::loan` + `commit` do.
fn writer<const R: usize>(slot: &Slot<R>, publications: u64, kind: WriterKind) {
    let n = (R + 2) as u32;
    let mut known = [false; R];
    let mut busy = vec![0u64; busy_words(n)];
    let mut latest_idx = 0;
    for seq in 1..=publications {
        // The table current when the publication begins (`Published::read` in `loan`).
        if kind != WriterKind::IgnoresTable || seq == 1 {
            for r in 0..R {
                known[r] = slot.table[r].load(SeqCst);
            }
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
    if !slot.register(r) {
        return;
    }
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

/// How the discoverer takes a reader (the real way and a broken one).
#[derive(Clone, Copy, PartialEq)]
enum DiscovererKind {
    Correct,
    /// Lets the reader pin before the table with it is current.
    AcksFirst,
}

/// The discoverer of the writer's process: maps each reader that registered, makes the table
/// with it current, and only then acks it (`ReadersJob::run`).
fn discoverer<const R: usize>(slot: &Slot<R>, kind: DiscovererKind) {
    for r in 0..R {
        // A reader that never comes is not waited for for ever (see `register`).
        let mut looks = 0;
        while !slot.active[r].load(SeqCst) && (R == 1 || looks < 4) {
            looks += 1;
            thread::yield_now();
        }
        if !slot.active[r].load(SeqCst) {
            continue;
        }
        if kind == DiscovererKind::AcksFirst {
            slot.acked[r].store(true, SeqCst);
            barrier();
            slot.table[r].store(true, SeqCst);
        } else {
            slot.table[r].store(true, SeqCst);
            barrier();
            slot.acked[r].store(true, SeqCst);
        }
    }
}

fn model<const R: usize>(publications: u64, gets: usize, kind: WriterKind, validate: bool) {
    model_with::<R>(None, publications, gets, kind, validate);
}

/// As `model`, optionally overriding the preemption bound (else LOOM_MAX_PREEMPTIONS).
fn model_with<const R: usize>(bound: Option<usize>, publications: u64, gets: usize, kind: WriterKind, validate: bool) {
    model_full::<R>(bound, publications, gets, kind, validate, DiscovererKind::Correct);
}

fn model_full<const R: usize>(
    bound: Option<usize>,
    publications: u64,
    gets: usize,
    kind: WriterKind,
    validate: bool,
    taking: DiscovererKind,
) {
    let mut builder = loom::model::Builder::new();
    if bound.is_some() {
        builder.preemption_bound = bound;
    }
    // The discoverer and the readers wait for each other: more branches than the default.
    builder.max_branches = 100_000;
    builder.check(move || {
        let slot = Slot::<R>::new();
        let taker = {
            let slot = Arc::clone(&slot);
            thread::spawn(move || discoverer(&slot, taking))
        };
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
        taker.join().unwrap();
    });
}

// Verifies SR-1.
#[test]
fn one_reader_never_sees_a_rewritten_buffer() {
    // 4 publications over 3 buffers: every buffer is reused at least once.
    model::<1>(4, 2, WriterKind::Correct, true);
}

#[test]
fn one_reader_holding_across_many_publications() {
    model::<1>(5, 1, WriterKind::Correct, true);
}

// Verifies SR-1.
#[test]
fn two_readers_never_see_a_rewritten_buffer() {
    model::<2>(3, 2, WriterKind::Correct, true);
}

// Verifies SR-3.
#[test]
fn correct_writer_keeps_wait_freedom_where_the_rescanning_one_loses_it() {
    // Same scenario and bound as the negative test below.
    model_with::<1>(Some(6), 5, 2, WriterKind::Correct, true);
}

// Verifies SR-1.
#[test]
fn reader_registering_while_the_writer_publishes_is_honoured() {
    // The reader thread starts late relative to the writer in many interleavings.
    model::<1>(4, 3, WriterKind::Correct, true);
}

// ---------- the model has teeth: broken variants are caught ----------

// Verifies SR-1.
#[test]
#[should_panic]
fn broken_pin_without_validation_is_caught() {
    model::<1>(4, 2, WriterKind::Correct, false);
}

// Verifies SR-1.
#[test]
#[should_panic]
fn broken_writer_ignoring_registrations_is_caught() {
    model::<1>(4, 2, WriterKind::IgnoresTable, true);
}

// Verifies SR-1.
#[test]
#[should_panic]
fn broken_discoverer_letting_a_reader_pin_before_its_table_is_caught() {
    model_full::<1>(None, 4, 2, WriterKind::Correct, true, DiscovererKind::AcksFirst);
}

// Verifies SR-3.
#[test]
#[should_panic(expected = "wait-freedom")]
fn broken_writer_rescanning_hazards_loses_wait_freedom() {
    // Needs a stale tentative hazard stored in the middle of the scan:
    // 5 publications and 6 preemptions to reach it.
    model_with::<1>(Some(6), 5, 2, WriterKind::RescansHazards, true);
}

// ---------- wait-free readers: the writer helps (Aud-1) ----------

/// A slot with help: `R` readers, `n` buffers; `ann`/`hazards` are the readers'
/// memory, `help_token`/`help_word` the writer's.
struct HelpSlot<const R: usize> {
    latest: AtomicU64,
    hazards: [AtomicU64; R],
    anns: [AtomicU64; R],
    help_token: [AtomicU64; R],
    help_word: [AtomicU64; R],
    buffers: Vec<UnsafeCell<u64>>,
}

impl<const R: usize> HelpSlot<R> {
    fn new(n: usize) -> Arc<Self> {
        Arc::new(Self {
            latest: AtomicU64::new(0),
            hazards: std::array::from_fn(|_| AtomicU64::new(NO_HAZARD)),
            anns: std::array::from_fn(|_| AtomicU64::new(NO_TOKEN)),
            help_token: std::array::from_fn(|_| AtomicU64::new(NO_TOKEN)),
            help_word: std::array::from_fn(|_| AtomicU64::new(0)),
            buffers: (0..n).map(|_| UnsafeCell::new(0)).collect(),
        })
    }
}

/// How the writer of a slot with help behaves (the real way and two broken ones).
#[derive(Clone, Copy, PartialEq)]
enum HelperKind {
    Correct,
    /// Never helps: the plain `pick_free`.
    DoesNotHelp,
    /// Gives a new word at every scan, even for a token already helped.
    HelpsAgain,
    /// Loads `hazard` before `ann`: misses a reader moving its help to its hazard.
    HazardBeforeAnn,
    /// Helps before its first publication: gives a buffer never published.
    HelpsEmpty,
}

fn helping_writer<const R: usize>(slot: &HelpSlot<R>, n: usize, publications: u64, kind: HelperKind) {
    let n = n as u32;
    let mut busy = vec![0u64; busy_words(n)];
    let mut latest = 0u64;
    for seq in 1..=publications {
        let picked = match kind {
            HelperKind::Correct => pick_free_helping(
                n,
                latest,
                (0..R).map(|r| Helped {
                    hazard: &slot.hazards[r],
                    ann: &slot.anns[r],
                    help_token: &slot.help_token[r],
                    help_word: &slot.help_word[r],
                }),
                &mut busy,
            ),
            HelperKind::DoesNotHelp => pick_free(n, idx_of(latest), slot.hazards.iter(), &mut busy),
            HelperKind::HelpsAgain | HelperKind::HazardBeforeAnn | HelperKind::HelpsEmpty => {
                for word in busy.iter_mut() {
                    *word = 0;
                }
                let mut mark = |i: u64| {
                    if i < u64::from(n) {
                        busy[(i / 64) as usize] |= 1 << (i % 64);
                    }
                };
                mark(u64::from(idx_of(latest)));
                for r in 0..R {
                    let (token, hazard) = if kind == HelperKind::HazardBeforeAnn {
                        let hazard = slot.hazards[r].load(SeqCst);
                        (slot.anns[r].load(SeqCst), hazard)
                    } else {
                        (slot.anns[r].load(SeqCst), slot.hazards[r].load(SeqCst))
                    };
                    mark(hazard);
                    if token != NO_TOKEN && (kind == HelperKind::HelpsEmpty || seq_of(latest) != 0) {
                        if kind == HelperKind::HelpsAgain || slot.help_token[r].load(SeqCst) != token {
                            slot.help_word[r].store(latest, SeqCst);
                            slot.help_token[r].store(token, SeqCst);
                        }
                        mark(u64::from(idx_of(slot.help_word[r].load(SeqCst))));
                    }
                }
                (0..n).find(|&i| busy[(i / 64) as usize] & (1 << (i % 64)) == 0)
            }
        };
        let idx = picked.expect("wait-freedom: a buffer must always be free");
        slot.buffers[idx as usize].with_mut(|p| unsafe { *p = seq });
        publish(&slot.latest, seq, idx);
        latest = slot.latest.load(SeqCst);
    }
}

/// A reader that pins and reads `gets` times, each pin with a new token.
fn helped_reader<const R: usize>(slot: &HelpSlot<R>, r: usize, gets: u64) {
    let mut last = 0;
    for get in 1..=gets {
        let token = get;
        let (pinned, retries) =
            pin_helped(&slot.latest, &slot.hazards[r], &slot.anns[r], &slot.help_token[r], &slot.help_word[r], token)
                .expect("the writer did not help");
        assert!(retries <= 2, "a helped pin is bounded");
        let Some(word) = pinned else { continue };
        assert_ne!(seq_of(word), 0, "pinned a buffer never published");
        assert!(seq_of(word) >= last, "sequence went back");
        last = seq_of(word);
        let value = slot.buffers[idx_of(word) as usize].with(|p| unsafe { *p });
        assert_eq!(value, seq_of(word), "pinned buffer was rewritten");
        unpin(&slot.hazards[r]);
    }
}

fn help_model<const R: usize>(n: usize, publications: u64, gets: u64, kind: HelperKind) {
    help_model_with::<R>(None, n, publications, gets, kind);
}

fn help_model_with<const R: usize>(bound: Option<usize>, n: usize, publications: u64, gets: u64, kind: HelperKind) {
    let mut builder = loom::model::Builder::new();
    if bound.is_some() {
        builder.preemption_bound = bound;
    }
    builder.check(move || {
        let slot = HelpSlot::<R>::new(n);
        let readers: Vec<_> = (0..R)
            .map(|r| {
                let slot = Arc::clone(&slot);
                thread::spawn(move || helped_reader(&slot, r, gets))
            })
            .collect();
        helping_writer(&slot, n, publications, kind);
        for handle in readers {
            handle.join().unwrap();
        }
    });
}

// Verifies SR-4.
#[test]
fn a_helped_reader_never_sees_a_rewritten_buffer() {
    // 2R+2 = 4 buffers, 5 publications: every buffer is reused.
    help_model::<1>(4, 5, 2, HelperKind::Correct);
}

// Verifies SR-4.
#[test]
fn a_helped_reader_pinning_once_across_a_fast_writer() {
    help_model::<1>(4, 6, 1, HelperKind::Correct);
}

#[test]
fn two_helped_readers_never_see_a_rewritten_buffer() {
    help_model::<2>(6, 4, 1, HelperKind::Correct);
}

// Verifies SR-4.
#[test]
fn two_helped_readers_pinning_twice() {
    help_model_with::<2>(Some(3), 6, 4, 2, HelperKind::Correct);
}

// Verifies SR-4.
#[test]
#[should_panic(expected = "did not help")]
fn broken_writer_that_does_not_help_is_caught() {
    // Two failed validations in a row: more preemptions than the CI bound.
    help_model_with::<1>(Some(6), 4, 4, 1, HelperKind::DoesNotHelp);
}

#[test]
#[should_panic]
fn broken_writer_helping_a_token_again_is_caught() {
    // The given buffer is let go while read: a deeper bound than the CI's.
    help_model_with::<1>(Some(6), 4, 6, 1, HelperKind::HelpsAgain);
}

#[test]
#[should_panic]
fn broken_writer_loading_the_hazard_before_the_announcement_is_caught() {
    help_model_with::<1>(Some(6), 4, 6, 2, HelperKind::HazardBeforeAnn);
}

#[test]
#[should_panic(expected = "never published")]
fn broken_writer_helping_before_it_publishes_is_caught() {
    help_model_with::<1>(Some(6), 4, 4, 1, HelperKind::HelpsEmpty);
}

#[test]
#[should_panic(expected = "wait-freedom")]
fn helping_with_only_readers_plus_two_buffers_loses_wait_freedom() {
    help_model::<1>(3, 5, 2, HelperKind::Correct);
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

// Verifies SR-16.
#[test]
fn one_waiter_never_misses_a_wake_up() {
    wait_model(1, 2, WaiterKind::Correct, NotifierKind::Correct);
}

// Verifies SR-16.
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

// Verifies SR-16.
#[test]
fn broken_waiter_not_rechecking_after_announcing_is_caught() {
    must_deadlock("model_broken_waiter");
}

// Verifies SR-16.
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
