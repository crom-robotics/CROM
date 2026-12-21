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

//! Blocking wait: `Reader::wait`, in one process.
#![cfg(not(loom))]

mod common;

use std::sync::mpsc;
use std::sync::{Arc, Barrier};
use std::time::{Duration, Instant};

use common::{blocked_readers, wait_until_blocked, TestDir, HASH};
use crom_shm::{Reader, Writer, WriterConfig};

const SLOT: &str = "/wait";
/// Far longer than any test needs; a wait that lasts this long is a lost wake-up.
const LONG: Duration = Duration::from_secs(120);
/// Generous bound for "returned promptly" on a loaded machine.
const PROMPT: Duration = Duration::from_secs(5);
/// Hard limit of any blocking step of a test.
const HARD: Duration = Duration::from_secs(60);

fn slot(dir: &TestDir, max_readers: u32) -> Writer {
    Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(256, max_readers)).unwrap()
}

/// Runs `body` on a thread and fails the test if it does not finish in time.
fn within<T: Send + 'static>(limit: Duration, body: impl FnOnce() -> T + Send + 'static) -> T {
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        let _ = tx.send(body());
    });
    rx.recv_timeout(limit).expect("blocked past the hard limit")
}

#[test]
fn returns_at_once_when_a_sample_is_pending() {
    let dir = TestDir::new("pending");
    let mut writer = slot(&dir, 1);
    let mut reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    writer.set(b"a", 1).unwrap();
    let start = Instant::now();
    assert!(reader.wait(LONG).unwrap());
    assert!(start.elapsed() < PROMPT);
    // Even a zero timeout reports what is already there.
    assert!(reader.wait(Duration::ZERO).unwrap());
    assert_eq!(writer.wake_count(), 0, "nobody slept");
}

#[test]
fn without_a_get_it_keeps_returning_true() {
    let dir = TestDir::new("noget");
    let mut writer = slot(&dir, 1);
    let mut reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    writer.set(b"a", 1).unwrap();
    let start = Instant::now();
    for _ in 0..1000 {
        assert!(reader.wait(LONG).unwrap());
    }
    assert!(start.elapsed() < PROMPT);
    assert_eq!(reader.seq(), 0, "wait does not read");
    assert_eq!(reader.get().unwrap().seq(), 1);
    assert!(!reader.wait(Duration::ZERO).unwrap());
}

// Verifies SR-16.
#[test]
fn times_out_when_nothing_is_published() {
    let dir = TestDir::new("timeout");
    let _writer = slot(&dir, 1);
    let mut reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    for millis in [0u64, 1, 20, 150] {
        let timeout = Duration::from_millis(millis);
        let start = Instant::now();
        assert!(!reader.wait(timeout).unwrap(), "{millis} ms");
        let elapsed = start.elapsed();
        assert!(elapsed >= timeout, "{millis} ms: returned after {elapsed:?}");
        assert!(elapsed < timeout + PROMPT, "{millis} ms: took {elapsed:?}");
    }
    // The announcement is withdrawn on every return path.
    assert_eq!(blocked_readers(&dir), 0);
}

#[test]
fn timeout_is_counted_from_the_last_sample_read_not_from_any_sample() {
    let dir = TestDir::new("again");
    let mut writer = slot(&dir, 1);
    let mut reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    writer.set(b"a", 1).unwrap();
    assert!(reader.wait(LONG).unwrap());
    assert_eq!(reader.get().unwrap().seq(), 1);
    // Read: the next wait blocks again, although the slot is not empty.
    let start = Instant::now();
    assert!(!reader.wait(Duration::from_millis(60)).unwrap());
    assert!(start.elapsed() >= Duration::from_millis(60));
    writer.set(b"b", 2).unwrap();
    assert!(reader.wait(LONG).unwrap());
    assert_eq!(reader.get().unwrap().bytes(), b"b");
}

#[test]
fn first_publication_ever_wakes_a_blocked_reader() {
    let dir = TestDir::new("first");
    let mut writer = slot(&dir, 1);
    let mut reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    let waiter = std::thread::spawn(move || {
        let start = Instant::now();
        let woke = reader.wait(LONG).unwrap();
        (woke, start.elapsed(), reader.get().map(|s| s.seq()), reader)
    });
    wait_until_blocked(&dir, 1);
    let published = Instant::now();
    writer.set(b"first", 7).unwrap();
    let (woke, _, seq, reader) = within(HARD, move || waiter.join().unwrap());
    let latency = published.elapsed();
    assert!(woke);
    assert_eq!(seq, Some(1));
    assert!(latency < PROMPT, "woke {latency:?} after the publication, timeout was {LONG:?}");
    assert_eq!(writer.wake_count(), 1);
    drop(reader);
}

#[test]
fn unbounded_timeout_does_not_overflow() {
    let dir = TestDir::new("max");
    let mut writer = slot(&dir, 1);
    let mut reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    let waiter = std::thread::spawn(move || (reader.wait(Duration::MAX).unwrap(), reader));
    wait_until_blocked(&dir, 1);
    writer.set(b"x", 0).unwrap();
    let (woke, reader) = within(HARD, move || waiter.join().unwrap());
    assert!(woke);
    drop(reader);
}

#[test]
fn one_publication_wakes_every_blocked_reader() {
    const N: u32 = 8;
    let dir = TestDir::new("many");
    let mut writer = slot(&dir, N);
    let barrier = Arc::new(Barrier::new(N as usize));
    let waiters: Vec<_> = (0..N)
        .map(|_| {
            let mut reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
            let barrier = Arc::clone(&barrier);
            std::thread::spawn(move || {
                barrier.wait();
                let woke = reader.wait(LONG).unwrap();
                (woke, reader.get().map(|s| s.seq()))
            })
        })
        .collect();
    wait_until_blocked(&dir, N as usize);
    let start = Instant::now();
    writer.set(b"all", 0).unwrap();
    let results = within(HARD, move || waiters.into_iter().map(|w| w.join().unwrap()).collect::<Vec<_>>());
    assert!(start.elapsed() < PROMPT);
    assert_eq!(results, vec![(true, Some(1)); N as usize]);
    assert_eq!(writer.wake_count(), 1, "one system call wakes them all");
}

#[test]
fn writer_pays_a_wake_up_only_while_someone_is_blocked() {
    let dir = TestDir::new("cost");
    let mut writer = slot(&dir, 3);
    let mut idle = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    let mut reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    for i in 0..1000 {
        writer.set(b"x", i).unwrap();
        assert!(idle.get().is_some());
    }
    assert_eq!(writer.wake_count(), 0, "registered readers that do not block cost no system call");

    // A reader that timed out is no longer announced.
    assert_eq!(reader.get().unwrap().seq(), 1000);
    assert!(!reader.wait(Duration::from_millis(10)).unwrap());
    writer.set(b"x", 0).unwrap();
    assert_eq!(writer.wake_count(), 0);

    // A blocked one costs exactly one wake-up per publication it sleeps through.
    assert_eq!(reader.get().unwrap().seq(), 1001);
    let waiter = std::thread::spawn(move || (reader.wait(LONG).unwrap(), reader));
    wait_until_blocked(&dir, 1);
    writer.set(b"x", 0).unwrap();
    let (woke, reader) = within(HARD, move || waiter.join().unwrap());
    assert!(woke);
    assert_eq!(writer.wake_count(), 1);
    for i in 0..100 {
        writer.set(b"x", i).unwrap();
    }
    assert_eq!(writer.wake_count(), 1, "awake again: no more wake-ups");
    drop(reader);
}

// Verifies SR-16.
#[test]
fn reader_registered_between_two_publications_is_not_missed() {
    // The writer learns about new readers when it publishes. A reader that
    // registers and blocks right after a publication must still be woken by
    // the next one, whether or not the writer had mapped its segment.
    let dir = TestDir::new("late");
    let mut writer = slot(&dir, 2);
    for round in 0..200 {
        writer.set(b"old", round).unwrap();
        let mut reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
        assert_eq!(reader.get().unwrap().bytes(), b"old");
        let waiter = std::thread::spawn(move || reader.wait(LONG).unwrap());
        // No synchronisation on purpose: every interleaving must work.
        if round % 2 == 0 {
            wait_until_blocked(&dir, 1);
        }
        writer.set(b"new", round).unwrap();
        assert!(within(HARD, move || waiter.join().unwrap()), "round {round}");
    }
}

// A writer that closed while nobody waited: whoever waits after has nothing to wait for.
// Verifies SR-16.
#[test]
fn waiting_on_a_writer_that_already_closed_returns_at_once() {
    let dir = TestDir::new("waitclosed");
    let mut w = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(64, 2)).unwrap();
    w.set(b"last", 1).unwrap();
    let mut r = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    assert!(r.get().is_some());
    drop(w);
    let start = Instant::now();
    let _ = r.wait(Duration::from_secs(5));
    assert!(start.elapsed() < Duration::from_secs(1), "{:?}", start.elapsed());
}

// Verifies SR-16.
#[test]
fn closing_the_writer_wakes_blocked_readers() {
    let dir = TestDir::new("close");
    let mut writer = slot(&dir, 2);
    writer.set(b"last", 3).unwrap();
    let mut blocked = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    let mut unread = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    assert_eq!(blocked.get().unwrap().seq(), 1);
    let waiter = std::thread::spawn(move || {
        let start = Instant::now();
        (blocked.wait(LONG).unwrap(), start.elapsed(), blocked)
    });
    wait_until_blocked(&dir, 1);
    let closed = Instant::now();
    drop(writer);
    let (woke, _, mut blocked) = within(HARD, move || waiter.join().unwrap());
    assert!(!woke, "nothing new was published");
    assert!(closed.elapsed() < PROMPT, "close must wake, not the timeout");
    assert!(!blocked.writer_alive());
    // Closed for good: later waits return at once instead of sleeping.
    let start = Instant::now();
    assert!(!blocked.wait(LONG).unwrap());
    assert!(start.elapsed() < PROMPT);
    // A sample not read yet is still reported, and readable, after the close.
    assert!(unread.wait(LONG).unwrap());
    assert_eq!(unread.get().unwrap().bytes(), b"last");
    assert!(!unread.wait(LONG).unwrap());
}

#[test]
fn waiting_keeps_the_pinned_sample() {
    let dir = TestDir::new("pin");
    let mut writer = slot(&dir, 1);
    writer.set(b"keep", 0).unwrap();
    let mut reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    let pinned = reader.get().unwrap().bytes().as_ptr();
    let buffer = reader.pinned_buffer();
    assert!(!reader.wait(Duration::from_millis(5)).unwrap());
    assert_eq!(reader.pinned_buffer(), buffer);
    for i in 0..50 {
        writer.set(b"more", i).unwrap();
    }
    assert!(reader.wait(LONG).unwrap());
    assert_eq!(reader.pinned_buffer(), buffer);
    // SAFETY: still pinned, so the writer never reused that buffer.
    assert_eq!(unsafe { std::slice::from_raw_parts(pinned, 4) }, b"keep");
}

#[test]
fn hundred_thousand_publications_with_a_waiting_reader() {
    const TOTAL: u64 = 100_000;
    let dir = TestDir::new("flood");
    let mut writer = slot(&dir, 1);
    let mut reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    let consumer = std::thread::spawn(move || {
        let (mut last, mut distinct) = (0u64, 0u64);
        while last < TOTAL {
            assert!(reader.wait(HARD).unwrap(), "no publication for {HARD:?} after seq {last}");
            let sample = reader.get().expect("wait said there is a sample");
            let seq = sample.seq();
            assert!(seq > last, "wait returned true without a newer sample: {last} -> {seq}");
            assert_eq!(sample.bytes(), seq.to_le_bytes());
            assert_eq!(sample.stamp(), seq as i64);
            last = seq;
            distinct += 1;
        }
        distinct
    });
    let start = Instant::now();
    for seq in 1..=TOTAL {
        writer.set(&seq.to_le_bytes(), seq as i64).unwrap();
        // Let the reader go to sleep now and then, to exercise the wake-up.
        if seq % 1000 == 0 {
            std::thread::yield_now();
        }
    }
    let distinct = within(HARD, move || consumer.join().unwrap());
    assert!((1..=TOTAL).contains(&distinct));
    assert!(start.elapsed() < HARD);
    assert!(writer.wake_count() <= TOTAL);
}

// Verifies SR-16.
#[test]
fn slow_publisher_never_loses_the_waiter() {
    // Each publication finds the reader asleep: every one must wake it.
    const TOTAL: u64 = 300;
    let dir = TestDir::new("slow");
    let mut writer = slot(&dir, 1);
    let mut reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    let (ack, acked) = mpsc::channel();
    let consumer = std::thread::spawn(move || {
        for expected in 1..=TOTAL {
            assert!(reader.wait(HARD).unwrap());
            assert_eq!(reader.get().unwrap().seq(), expected, "a sample was skipped although the reader keeps up");
            ack.send(expected).unwrap();
        }
    });
    for seq in 1..=TOTAL {
        // The flag of the previous round is still up until the reader wakes:
        // wait for its acknowledgement first, then for it to block again.
        if seq > 1 {
            assert_eq!(acked.recv_timeout(HARD).unwrap(), seq - 1);
        }
        wait_until_blocked(&dir, 1);
        writer.set(&seq.to_le_bytes(), 0).unwrap();
    }
    within(HARD, move || consumer.join().unwrap());
    assert_eq!(writer.wake_count(), TOTAL);
}
