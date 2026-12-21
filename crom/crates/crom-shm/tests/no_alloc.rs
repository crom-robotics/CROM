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

//! The hot path (loan, commit, set, get, updated) must not allocate.
#![cfg(not(loom))]

mod common;

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::sync::atomic::Ordering;

use common::{TestDir, HASH};
use crom_shm::{Reader, Writer, WriterConfig};

thread_local! {
    /// Counting is on only for the thread under test.
    static TRACKING: Cell<bool> = const { Cell::new(false) };
    /// Allocations of this thread while counting. Per thread: tests run in
    /// parallel, and one must not see the allocations of another.
    static ALLOCATIONS: Cell<usize> = const { Cell::new(0) };
}

struct Counting;

fn note() {
    if TRACKING.try_with(Cell::get).unwrap_or(false) {
        let _ = ALLOCATIONS.try_with(|n| n.set(n.get() + 1));
    }
}

// SAFETY: forwards every call to the system allocator unchanged.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        note();
        unsafe { System.alloc(layout) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        note();
        unsafe { System.alloc_zeroed(layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        note();
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static GLOBAL: Counting = Counting;

/// Runs `body` counting the allocations of this thread.
fn allocations_in(body: impl FnOnce()) -> usize {
    let before = ALLOCATIONS.with(Cell::get);
    TRACKING.with(|t| t.set(true));
    body();
    TRACKING.with(|t| t.set(false));
    ALLOCATIONS.with(Cell::get) - before
}

// Verifies SR-21.
#[test]
fn hot_path_does_not_allocate() {
    // The counter itself works.
    assert!(allocations_in(|| drop(std::hint::black_box(vec![1u8; 100]))) >= 1);

    let dir = TestDir::new("noalloc");
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(4096, 3)).unwrap();
    let mut r1 = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    let mut r2 = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    // First publication after a registration change maps the readers (not hot path).
    writer.set(b"warm-up", 0).unwrap();
    let payload = [0xABu8; 4096];
    let mut checksum = 0u64;
    let count = allocations_in(|| {
        for i in 0..10_000i64 {
            let mut loan = writer.loan(4096).unwrap();
            loan[0] = i as u8;
            loan.commit(i);
            writer.set(&payload[..(i as usize % 4097)], i).unwrap();
            if r1.updated() {
                let sample = r1.get().unwrap();
                checksum += sample.seq() + sample.bytes().len() as u64;
            }
            checksum += r2.try_get().unwrap().unwrap().stamp() as u64 + r2.seq();
            if i % 3 == 0 {
                r2.release();
            }
            // Error paths of the hot calls do not allocate either.
            assert!(writer.loan(4097).is_err());
            assert!(writer.set(&payload, 0).is_ok());
        }
    });
    assert!(checksum > 0);
    assert_eq!(count, 0, "hot path allocated {count} times");
    // Nobody blocked in `wait`: publishing never made the wake-up system call.
    assert_eq!(writer.wake_count(), 0);
}

// Verifies SR-21.
#[test]
fn waiting_and_waking_do_not_allocate() {
    use std::time::Duration;
    let dir = TestDir::new("noalloc-wait");
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(64, 2)).unwrap();
    let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    writer.set(b"warm-up", 0).unwrap();
    assert!(reader.get().is_some());

    // Reader side: pending sample, zero timeout and a real (short) sleep.
    let count = allocations_in(|| {
        for i in 0..200i64 {
            assert!(!reader.wait(Duration::ZERO).unwrap());
            assert!(!reader.wait(Duration::from_micros(50)).unwrap());
            writer.set(b"x", i).unwrap();
            assert!(reader.wait(Duration::from_secs(60)).unwrap());
            assert!(reader.get().is_some());
        }
    });
    assert_eq!(count, 0, "wait allocated {count} times");
    assert_eq!(writer.wake_count(), 0, "the reader was never asleep when the writer published");

    // Writer side while a reader really sleeps: the wake-up path does not allocate.
    const ROUNDS: u64 = 50;
    let rounds_done = std::sync::Arc::new(std::sync::atomic::AtomicU64::new(0));
    let waiter = {
        let rounds_done = std::sync::Arc::clone(&rounds_done);
        std::thread::spawn(move || {
            for _ in 0..ROUNDS {
                assert!(reader.wait(Duration::from_secs(60)).unwrap());
                assert!(reader.get().is_some());
                rounds_done.fetch_add(1, Ordering::SeqCst);
            }
            reader
        })
    };
    let mut count = 0;
    for round in 0..ROUNDS {
        // Outside the measurement: wait for the reader to finish the previous
        // round and block again (the helper itself allocates).
        let deadline = std::time::Instant::now() + Duration::from_secs(30);
        while rounds_done.load(Ordering::SeqCst) != round {
            assert!(std::time::Instant::now() < deadline, "reader stuck in round {round}");
            std::thread::yield_now();
        }
        common::wait_until_blocked(&dir, 1);
        count += allocations_in(|| {
            writer.set(b"y", round as i64).unwrap();
        });
    }
    drop(waiter.join().unwrap());
    assert_eq!(count, 0, "publishing with a blocked reader allocated {count} times");
    assert_eq!(writer.wake_count(), ROUNDS, "every publication found the reader asleep and woke it");
}
