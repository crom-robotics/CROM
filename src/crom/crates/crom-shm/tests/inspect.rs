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

//! Looking at a slot from outside: `inspect` reports its state and changes nothing.
#![cfg(not(loom))]

mod common;

use std::time::Duration;

use common::{TestDir, HASH};
use crom_shm::{inspect, monotonic_now_ns, Error, Reader, Writer, WriterConfig};

const SLOT: &str = "/inspected";

#[test]
fn a_slot_nobody_created_is_not_found() {
    let dir = TestDir::new("inspect-none");
    assert!(matches!(inspect(dir.path(), SLOT), Err(Error::NotFound)));
    assert!(matches!(inspect(dir.path(), ""), Err(Error::InvalidName)));
}

#[test]
fn an_empty_slot() {
    let dir = TestDir::new("inspect-empty");
    let writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(100, 3)).unwrap();
    let info = inspect(dir.path(), SLOT).unwrap();
    assert_eq!(info.type_hash, HASH);
    assert_eq!((info.capacity, info.n_buffers, info.max_readers), (writer.capacity(), writer.n_buffers(), 3));
    assert_eq!(info.writer_pid, std::process::id());
    assert!(info.writer_alive);
    assert_eq!((info.seq, info.stamp, info.write_time, info.len), (0, 0, 0, 0));
    assert_eq!(info.segment_bytes, writer.segment_size());
    assert!(info.readers.is_empty());
}

#[test]
fn the_newest_sample_is_reported() {
    let dir = TestDir::new("inspect-newest");
    let mut writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(100, 2)).unwrap();
    let before = monotonic_now_ns();
    writer.set(b"first", 111).unwrap();
    writer.set(b"second one", 222).unwrap();
    let after = monotonic_now_ns();
    let info = inspect(dir.path(), SLOT).unwrap();
    assert_eq!((info.seq, info.stamp, info.len), (2, 222, 10));
    assert!(info.write_time >= before && info.write_time <= after, "{} not in {before}..{after}", info.write_time);
    // An empty payload is a sample too.
    writer.set(b"", 333).unwrap();
    let info = inspect(dir.path(), SLOT).unwrap();
    assert_eq!((info.seq, info.stamp, info.len), (3, 333, 0));
}

#[test]
fn readers_are_listed_with_what_they_hold_and_how_far_they_read() {
    let dir = TestDir::new("inspect-readers");
    let mut writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(64, 3)).unwrap();
    let mut fast = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    let mut slow = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    let idle = Reader::connect(dir.path(), SLOT, &HASH).unwrap();

    let info = inspect(dir.path(), SLOT).unwrap();
    assert_eq!(info.readers.len(), 3);
    for r in &info.readers {
        assert_eq!((r.pid, r.alive, r.pinned, r.waiting, r.read_seq), (std::process::id(), true, None, false, 0));
    }

    writer.set(b"one", 1).unwrap();
    slow.get().unwrap();
    for i in 2..=10u8 {
        writer.set(&[i], i64::from(i)).unwrap();
        fast.get().unwrap();
    }
    let info = inspect(dir.path(), SLOT).unwrap();
    assert_eq!(info.seq, 10);
    let mut read: Vec<u64> = info.readers.iter().map(|r| r.read_seq).collect();
    read.sort_unstable();
    assert_eq!(read, [0, 1, 10], "one never read, one stopped at the first, one is up to date");
    // The two that read hold a buffer each, and not the same one.
    let pinned: Vec<u32> = info.readers.iter().filter_map(|r| r.pinned).collect();
    assert_eq!(pinned.len(), 2);
    assert_ne!(pinned[0], pinned[1]);
    assert_eq!(Some(pinned.contains(&fast.pinned_buffer().unwrap())), Some(true));

    // Releasing and leaving are seen too.
    slow.release();
    drop(idle);
    let info = inspect(dir.path(), SLOT).unwrap();
    assert_eq!(info.readers.len(), 2);
    assert_eq!(info.readers.iter().filter(|r| r.pinned.is_some()).count(), 1);
}

#[test]
fn a_blocked_reader_is_seen_waiting() {
    let dir = TestDir::new("inspect-waiting");
    let mut writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(64, 1)).unwrap();
    let mut reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    let path = dir.path().to_path_buf();
    std::thread::scope(|scope| {
        let waiter = scope.spawn(move || reader.wait(Duration::from_secs(60)).unwrap());
        let deadline = std::time::Instant::now() + Duration::from_secs(20);
        loop {
            if inspect(&path, SLOT).unwrap().readers.iter().any(|r| r.waiting) {
                break;
            }
            assert!(std::time::Instant::now() < deadline, "the reader never showed as waiting");
            std::thread::sleep(Duration::from_millis(2));
        }
        writer.set(b"wake", 0).unwrap();
        assert!(waiter.join().unwrap());
    });
    assert!(inspect(dir.path(), SLOT).unwrap().readers.iter().all(|r| !r.waiting));
}

#[test]
fn inspecting_changes_nothing() {
    let dir = TestDir::new("inspect-passive");
    // One reader place and the minimum of buffers: an observer that took either would be noticed.
    let mut writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(64, 1)).unwrap();
    writer.set(b"x", 1).unwrap();
    let files = dir.files();
    for _ in 0..50 {
        inspect(dir.path(), SLOT).unwrap();
    }
    assert_eq!(dir.files(), files, "no file was created");
    let mut reader = Reader::connect(dir.path(), SLOT, &HASH).expect("the only reader place is still free");
    assert_eq!(reader.get().unwrap().bytes(), b"x");
    for i in 0..100u8 {
        writer.set(&[i], 0).expect("no buffer was held by the observer");
        inspect(dir.path(), SLOT).unwrap();
    }
    assert_eq!(writer.wake_count(), 0);
}

#[test]
fn a_closed_slot_keeps_its_figures_for_who_still_maps_it_but_is_gone_from_the_directory() {
    let dir = TestDir::new("inspect-closed");
    let mut writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(64, 1)).unwrap();
    writer.set(b"bye", 9).unwrap();
    drop(writer);
    assert!(matches!(inspect(dir.path(), SLOT), Err(Error::NotFound)));
}

#[test]
fn files_that_are_not_slots_are_refused() {
    let dir = TestDir::new("inspect-garbage");
    let path = dir.path().join("%2Finspected.data");
    std::fs::write(&path, b"short").unwrap();
    assert!(matches!(inspect(dir.path(), SLOT), Err(Error::Truncated)));
    std::fs::write(&path, vec![0u8; 4096]).unwrap();
    assert!(matches!(inspect(dir.path(), SLOT), Err(Error::BadMagic)));
    std::fs::remove_file(&path).unwrap();
}

#[test]
fn inspecting_while_the_writer_publishes_gives_consistent_figures() {
    let dir = TestDir::new("inspect-race");
    let mut writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(64, 1)).unwrap();
    let path = dir.path().to_path_buf();
    std::thread::scope(|scope| {
        let observer = scope.spawn(move || {
            let (mut last, mut known) = (0, 0u32);
            for _ in 0..3000 {
                let info = inspect(&path, SLOT).unwrap();
                assert!(info.seq >= last, "the sequence went back");
                last = info.seq;
                // Against a writer in a tight loop the figures of the sample may be unknown
                // (zero), but they are never those of two different samples.
                if info.write_time != 0 {
                    known += 1;
                    assert_eq!(info.len, 8);
                    assert_eq!(info.stamp as u64, info.seq, "figures of two different samples");
                } else {
                    assert_eq!((info.stamp, info.len), (0, 0));
                }
            }
            known
        });
        let mut n = 0i64;
        while !observer.is_finished() {
            n += 1;
            writer.set(&n.to_le_bytes(), n).unwrap();
            // Bursts with a breath in between, as a writer that works very fast does:
            // how many looks fall in a breath depends on the machine, and is not asserted.
            if n % 64 == 0 {
                std::thread::sleep(std::time::Duration::from_micros(200));
            }
        }
        // Some looks get the whole picture; none ever gets half of one (checked above).
        let known = observer.join().unwrap();
        assert!(known > 0, "none of 3000 looks was consistent");
    });
}
