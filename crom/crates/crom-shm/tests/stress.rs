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

//! Concurrency stress in one process: 1 writer thread, N reader threads.
#![cfg(not(loom))]

mod common;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use common::{check, fill, len_for, TestDir, HASH};
use crom_shm::{Reader, Writer, WriterConfig};

/// Publishes `total` samples while `readers_n` threads read; returns samples seen per reader.
fn run(tag: &str, capacity: usize, readers_n: u32, total: u64, hold_every: u64) -> Vec<u64> {
    let dir = TestDir::new(tag);
    let mut writer = Writer::create(dir.path(), "/stress", &HASH, WriterConfig::new(capacity, readers_n)).unwrap();
    let done = Arc::new(AtomicBool::new(false));
    let mut handles = Vec::new();
    for r in 0..readers_n {
        let mut reader = Reader::connect(dir.path(), "/stress", &HASH).unwrap();
        let done = Arc::clone(&done);
        handles.push(std::thread::spawn(move || {
            let mut last_seq = 0;
            let mut last_time = 0;
            let mut distinct = 0u64;
            let mut gets = 0u64;
            loop {
                let finished = done.load(Ordering::SeqCst);
                if let Some(sample) = reader.get() {
                    gets += 1;
                    let seq = sample.seq();
                    assert!(seq >= last_seq, "reader {r}: seq went back {last_seq} -> {seq}");
                    assert!(sample.write_time() >= last_time, "reader {r}: write time went back");
                    assert_eq!(sample.stamp(), seq as i64);
                    assert_eq!(sample.bytes().len(), len_for(seq, capacity));
                    check(sample.bytes(), seq).unwrap_or_else(|e| panic!("reader {r}: {e}"));
                    // Some readers hold the sample for a while and check it again.
                    if hold_every != 0 && gets % hold_every == u64::from(r) % hold_every {
                        std::thread::yield_now();
                        check(sample.bytes(), seq).unwrap_or_else(|e| panic!("reader {r} (held): {e}"));
                    }
                    if seq != last_seq {
                        distinct += 1;
                    }
                    last_seq = seq;
                    last_time = sample.write_time();
                }
                if finished {
                    // The final sample must be observable once the writer stopped.
                    assert_eq!(reader.get().unwrap().seq(), total);
                    assert!(!reader.updated());
                    return distinct;
                }
            }
        }));
    }
    for seq in 1..=total {
        let mut loan = writer.loan(len_for(seq, capacity)).expect("writer must always find a buffer");
        fill(&mut loan, seq);
        assert_eq!(loan.commit(seq as i64), seq);
    }
    done.store(true, Ordering::SeqCst);
    let seen: Vec<u64> = handles.into_iter().map(|h| h.join().expect("reader thread panicked")).collect();
    assert!(seen.iter().all(|&n| n >= 1));
    println!("{tag}: {total} published, distinct samples seen per reader: {seen:?}");
    seen
}

#[test]
fn one_writer_one_reader_small_payload() {
    run("s1", 64, 1, 3_000_000, 0);
}

#[test]
fn one_writer_four_readers_page_sized_payload() {
    run("s4", 4096, 4, 1_000_000, 7);
}

#[test]
fn one_writer_many_readers_large_payload() {
    // Large payloads make a torn read (if one were possible) very likely.
    run("s12", 64 * 1024, 12, 150_000, 3);
}

#[test]
fn readers_come_and_go_while_the_writer_publishes() {
    let dir = TestDir::new("comego");
    let capacity = 1024;
    let total = 1_000_000u64;
    let mut writer = Writer::create(dir.path(), "/stress", &HASH, WriterConfig::new(capacity, 4)).unwrap();
    let done = Arc::new(AtomicBool::new(false));
    let path = dir.path().to_path_buf();
    let handles: Vec<_> = (0..4)
        .map(|r| {
            let done = Arc::clone(&done);
            let path = path.clone();
            std::thread::spawn(move || {
                let mut connections = 0u64;
                while !done.load(Ordering::SeqCst) {
                    // Each connection takes a new id and a new hazard segment.
                    let mut reader = Reader::connect(&path, "/stress", &HASH).unwrap();
                    connections += 1;
                    let mut last = 0;
                    for _ in 0..(20 + r * 13) {
                        if let Some(sample) = reader.get() {
                            assert!(sample.seq() >= last);
                            last = sample.seq();
                            check(sample.bytes(), sample.seq()).unwrap_or_else(|e| panic!("reader {r}: {e}"));
                        }
                    }
                }
                connections
            })
        })
        .collect();
    for seq in 1..=total {
        let mut loan = writer.loan(len_for(seq, capacity)).expect("writer must always find a buffer");
        fill(&mut loan, seq);
        loan.commit(0);
    }
    done.store(true, Ordering::SeqCst);
    let connections: u64 = handles.into_iter().map(|h| h.join().unwrap()).sum();
    assert!(connections >= 4);
    assert_eq!(dir.files().len(), 2, "every reader cleaned up: {:?}", dir.files());
}
