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

//! Bounded reads of a slot without help (D-177): a writer publishing flat out from another
//! thread, a reader that tries a counted number of times.
#![cfg(not(loom))]

mod common;

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use common::{check, fill, len_for, TestDir, HASH};
use crom_shm::protocol::{self, Overtaken, BOUNDED_ATTEMPTS, NO_HAZARD};
use crom_shm::{Error, Reader, Writer, WriterConfig};

// A writer that publishes as fast as it can until `done`; how many it published.
fn flat_out(mut writer: Writer, capacity: usize, done: Arc<AtomicBool>) -> std::thread::JoinHandle<u64> {
    std::thread::spawn(move || {
        let mut seq = 0u64;
        while !done.load(Ordering::Relaxed) {
            seq += 1;
            let mut loan = writer.loan(len_for(seq, capacity)).expect("a buffer");
            fill(&mut loan, seq);
            loan.commit(seq as i64);
        }
        seq
    })
}

// Every try overtaken: nothing pinned, not even what was pinned before. Each load says what
// a writer publishing between every two of them would leave: no race to lose.
#[test]
fn a_bounded_pin_overtaken_every_time_pins_nothing() {
    let hazard = AtomicU64::new(3);
    for attempts in [1, 2, BOUNDED_ATTEMPTS] {
        let mut seq = 1u64;
        let moving = || {
            seq += 1;
            protocol::pack(seq, (seq % 4) as u32)
        };
        assert_eq!(protocol::pin_within_by(moving, &hazard, attempts), Err(Overtaken));
        assert_eq!(hazard.load(Ordering::SeqCst), NO_HAZARD);
        // Two loads a try: the first and its validation.
        assert_eq!(seq, 1 + 2 * attempts);
        hazard.store(3, Ordering::SeqCst);
    }
    // Overtaken twice, then still: pinned at the third try, two retries said.
    let mut loads = 0u64;
    let settling = || {
        loads += 1;
        protocol::pack(loads.min(5), 2)
    };
    assert_eq!(protocol::pin_within_by(settling, &hazard, 3), Ok((Some(protocol::pack(5, 2)), 2)));
    assert_eq!(hazard.load(Ordering::SeqCst), 2);
    // The same with one try less: busy, nothing pinned.
    let mut loads = 0u64;
    let settling = || {
        loads += 1;
        protocol::pack(loads.min(5), 2)
    };
    assert_eq!(protocol::pin_within_by(settling, &hazard, 2), Err(Overtaken));
    assert_eq!(hazard.load(Ordering::SeqCst), NO_HAZARD);
    // Nothing published: nothing pinned, at the first load.
    assert_eq!(protocol::pin_within_by(|| 0, &hazard, 1), Ok((None, 0)));
    // At least one try, whatever is asked.
    let quiet = AtomicU64::new(protocol::pack(5, 2));
    assert_eq!(protocol::pin_within(&quiet, &hazard, 0), Ok((Some(protocol::pack(5, 2)), 0)));
}

// A reader told that its next reads are overtaken: each of them busy after every try, nothing
// pinned, the retries counted; then it reads what is there. A read without bound ignores it.
#[test]
fn a_reader_overtaken_on_purpose_is_busy_for_as_many_reads() {
    let dir = TestDir::new("overtaken");
    let mut writer = Writer::create(dir.path(), "/o", &HASH, WriterConfig::new(64, 2)).unwrap();
    let mut reader = Reader::connect(dir.path(), "/o", &HASH).unwrap();
    assert!(!reader.helped());
    writer.set(b"first", 1).unwrap();
    let seq = writer.set(b"second", 2).unwrap();
    assert_eq!(reader.try_get_bounded().unwrap().unwrap().seq(), seq);
    reader.release();
    reader.overtake_reads_for_tests(2);
    for _ in 0..2 {
        let before = reader.retries();
        assert!(matches!(reader.try_get_bounded(), Err(Error::Busy)));
        assert!(reader.current().is_none(), "a busy read pins nothing");
        assert_eq!(reader.retries() - before, BOUNDED_ATTEMPTS);
    }
    assert_eq!(reader.try_get_bounded().unwrap().unwrap().bytes(), b"second");
    reader.release();
    reader.overtake_reads_for_tests(1);
    assert_eq!(reader.try_get().unwrap().unwrap().bytes(), b"second");
    reader.release();
    assert!(matches!(reader.try_get_bounded(), Err(Error::Busy)));
}

// A bounded reader of a writer publishing flat out: every read takes at most
// BOUNDED_ATTEMPTS tries, a busy one pins nothing, and the samples it reads are whole.
#[test]
fn a_bounded_reader_of_a_writer_publishing_flat_out() {
    let capacity = 64;
    let dir = TestDir::new("bounded");
    let writer = Writer::create(dir.path(), "/b", &HASH, WriterConfig::new(capacity, 2)).unwrap();
    let mut reader = Reader::connect(dir.path(), "/b", &HASH).unwrap();
    assert!(!reader.helped());
    let done = Arc::new(AtomicBool::new(false));
    let publisher = flat_out(writer, capacity, Arc::clone(&done));
    let (mut reads, mut busy, mut last) = (0u64, 0u64, 0u64);
    let start = Instant::now();
    while start.elapsed() < Duration::from_millis(500) {
        let before = reader.retries();
        match reader.try_get_bounded() {
            Ok(Some(sample)) => {
                let seq = sample.seq();
                assert!(seq >= last);
                check(sample.bytes(), seq).unwrap();
                last = seq;
                reads += 1;
                assert!(reader.retries() - before < BOUNDED_ATTEMPTS);
            }
            Ok(None) => {}
            Err(Error::Busy) => {
                busy += 1;
                assert!(reader.current().is_none(), "a busy read pins nothing");
                assert_eq!(reader.retries() - before, BOUNDED_ATTEMPTS);
            }
            Err(e) => panic!("{e}"),
        }
    }
    done.store(true, Ordering::SeqCst);
    let published = publisher.join().unwrap();
    // What it missed is still the latest: the next read takes it.
    assert_eq!(reader.try_get_bounded().unwrap().unwrap().seq(), published);
    println!("{published} published, {reads} reads, {busy} busy, {} retries", reader.retries());
}

/// The measure behind [`BOUNDED_ATTEMPTS`]: how many tries unbounded reads of a writer
/// publishing flat out from another core need (64-byte and 4 KiB messages). Run with
/// `cargo test --release -p crom-shm --test bounded -- --ignored --nocapture`.
#[test]
#[ignore = "a measure: prints how many tries reads take under contention"]
fn tries_a_read_takes_under_contention() {
    for capacity in [64usize, 4096] {
        let dir = TestDir::new("tries");
        let writer = Writer::create(dir.path(), "/t", &HASH, WriterConfig::new(capacity, 2)).unwrap();
        let mut reader = Reader::connect(dir.path(), "/t", &HASH).unwrap();
        let done = Arc::new(AtomicBool::new(false));
        let publisher = flat_out(writer, capacity, Arc::clone(&done));
        let mut tries = [0u64; 17];
        let (mut reads, mut worst) = (0u64, Duration::ZERO);
        let start = Instant::now();
        while start.elapsed() < Duration::from_secs(10) {
            let before = reader.retries();
            let at = Instant::now();
            let got = reader.try_get().unwrap().is_some();
            worst = worst.max(at.elapsed());
            if got {
                reads += 1;
                tries[usize::try_from(reader.retries() - before).unwrap_or(16).min(16)] += 1;
            }
        }
        done.store(true, Ordering::SeqCst);
        let published = publisher.join().unwrap();
        println!("{capacity} B: {published} published, {reads} reads, worst read {worst:?}");
        for (retries, n) in tries.iter().enumerate().filter(|(_, n)| **n > 0) {
            println!("  {} tries: {n}", retries + 1);
        }
    }
}
