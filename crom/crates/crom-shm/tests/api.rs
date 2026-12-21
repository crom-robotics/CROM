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

//! Behaviour of the public API in one process: values, sequences and edges.
#![cfg(not(loom))]

mod common;

use common::{check, fill, TestDir, HASH};
use crom_shm::{Error, Reader, Writer, WriterConfig, PAYLOAD_ALIGN};

#[test]
fn empty_slot_has_no_sample() {
    let dir = TestDir::new("empty");
    let writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(16, 1)).unwrap();
    let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    assert!(reader.get().is_none());
    assert!(matches!(reader.try_get(), Ok(None)));
    assert!(!reader.updated());
    assert_eq!(reader.seq(), 0);
    assert_eq!(reader.pinned_buffer(), None);
    assert_eq!(writer.seq(), 0);
    assert!(reader.writer_alive());
}

#[test]
fn set_then_get_returns_value_and_metadata() {
    let dir = TestDir::new("setget");
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(16, 1)).unwrap();
    let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    assert_eq!(writer.set(b"hello", -5).unwrap(), 1);
    assert!(reader.updated());
    let sample = reader.get().unwrap();
    assert_eq!(sample.bytes(), b"hello");
    assert_eq!(sample.seq(), 1);
    assert_eq!(sample.stamp(), -5);
    assert!(sample.write_time() > 0);
    assert_eq!(reader.seq(), 1);
    assert!(!reader.updated());
    assert!(reader.pinned_buffer().is_some());
}

#[test]
fn boundary_lengths() {
    let dir = TestDir::new("bounds");
    let capacity = 100;
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(capacity, 1)).unwrap();
    let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    for len in [0, 1, 63, 64, 65, capacity - 1, capacity] {
        let mut data = vec![0u8; len];
        fill(&mut data, len as u64 + 1);
        writer.set(&data, 0).unwrap();
        assert_eq!(reader.get().unwrap().bytes(), &data[..], "len {len}");
    }
    let before = writer.seq();
    let err = writer.set(&vec![0u8; capacity + 1], 0).unwrap_err();
    assert!(matches!(err, Error::PayloadTooLarge { len, capacity: c } if len == capacity + 1 && c == capacity));
    assert!(matches!(writer.loan(capacity + 1), Err(Error::PayloadTooLarge { .. })));
    assert!(matches!(writer.loan(usize::MAX), Err(Error::PayloadTooLarge { .. })));
    // A rejected payload publishes nothing.
    assert_eq!(writer.seq(), before);
    assert!(!reader.updated());
}

#[test]
fn zero_capacity_slot_carries_empty_samples() {
    let dir = TestDir::new("zerocap");
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(0, 1)).unwrap();
    let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    assert_eq!(writer.capacity(), 0);
    writer.set(b"", 9).unwrap();
    let sample = reader.get().unwrap();
    assert!(sample.bytes().is_empty());
    assert_eq!(sample.stamp(), 9);
    assert!(matches!(writer.set(b"x", 0), Err(Error::PayloadTooLarge { .. })));
}

#[test]
fn extreme_stamps_round_trip() {
    let dir = TestDir::new("stamps");
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(8, 1)).unwrap();
    let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    for stamp in [i64::MIN, -1, 0, 1, i64::MAX] {
        writer.set(b"x", stamp).unwrap();
        assert_eq!(reader.get().unwrap().stamp(), stamp);
    }
}

// Verifies SR-15.
#[test]
fn write_time_never_goes_back() {
    let dir = TestDir::new("mono");
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(8, 1)).unwrap();
    let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    let mut last = 0;
    for _ in 0..1000 {
        writer.set(b"x", 0).unwrap();
        let t = reader.get().unwrap().write_time();
        assert!(t >= last);
        last = t;
    }
}

#[test]
fn payload_is_aligned_to_64_bytes() {
    let dir = TestDir::new("align");
    // Odd capacity on purpose: alignment must not depend on it.
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(33, 5)).unwrap();
    let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    for _ in 0..20 {
        let loan = writer.loan(33).unwrap();
        assert_eq!(loan.as_ptr() as usize % PAYLOAD_ALIGN, 0);
        loan.commit(0);
        assert_eq!(reader.get().unwrap().bytes().as_ptr() as usize % PAYLOAD_ALIGN, 0);
    }
}

// Verifies SR-2.
#[test]
fn loan_writes_in_place_and_commit_publishes() {
    let dir = TestDir::new("loan");
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(64, 1)).unwrap();
    let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    let mut loan = writer.loan(10).unwrap();
    assert_eq!(loan.len(), 10);
    loan.copy_from_slice(b"0123456789");
    loan[0] = b'X';
    assert_eq!(&loan[..3], b"X12");
    assert_eq!(loan.commit(77), 1);
    let sample = reader.get().unwrap();
    assert_eq!(sample.bytes(), b"X123456789");
    assert_eq!(sample.stamp(), 77);
}

// Verifies SR-2.
#[test]
fn dropped_loan_publishes_nothing() {
    let dir = TestDir::new("cancel");
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(8, 1)).unwrap();
    let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    writer.set(b"keep", 1).unwrap();
    {
        let mut loan = writer.loan(4).unwrap();
        loan.copy_from_slice(b"lost");
    }
    assert_eq!(writer.seq(), 1);
    assert!(reader.updated());
    assert_eq!(reader.get().unwrap().bytes(), b"keep");
    // The cancelled buffer is reused by the next publication.
    assert_eq!(writer.set(b"next", 2).unwrap(), 2);
    assert_eq!(reader.get().unwrap().bytes(), b"next");
}

#[test]
fn updated_and_seq_follow_the_reader_not_the_writer() {
    let dir = TestDir::new("updated");
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(8, 2)).unwrap();
    let mut r1 = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    let mut r2 = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    writer.set(b"1", 0).unwrap();
    writer.set(b"2", 0).unwrap();
    writer.set(b"3", 0).unwrap();
    // Skipped samples are visible as a jump of seq.
    assert_eq!(r1.get().unwrap().seq(), 3);
    assert!(!r1.updated());
    assert!(r2.updated());
    writer.set(b"4", 0).unwrap();
    assert!(r1.updated() && r2.updated());
    assert_eq!(r2.get().unwrap().seq(), 4);
    assert_eq!(r1.seq(), 3);
    // Reading twice without a new sample returns the same one.
    assert_eq!(r2.get().unwrap().seq(), 4);
    assert!(!r2.updated());
}

#[test]
fn late_reader_gets_the_last_value() {
    let dir = TestDir::new("late");
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(8, 2)).unwrap();
    for i in 1..=10u8 {
        writer.set(&[i], i64::from(i)).unwrap();
    }
    let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    assert!(reader.updated());
    let sample = reader.get().unwrap();
    assert_eq!((sample.bytes(), sample.seq(), sample.stamp()), (&[10u8][..], 10, 10));
}

// Verifies SR-1.
#[test]
fn pinned_sample_survives_any_number_of_publications() {
    let dir = TestDir::new("pinned");
    let capacity = 256;
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(capacity, 2)).unwrap();
    let mut slow = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    let mut fast = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    let mut data = vec![0u8; capacity];
    fill(&mut data, 1);
    writer.set(&data, 0).unwrap();
    let held = slow.get().unwrap();
    for seq in 2..=2000u64 {
        fill(&mut data, seq);
        writer.set(&data, 0).unwrap();
        let sample = fast.get().unwrap();
        check(sample.bytes(), seq).unwrap();
        // The slow reader still sees its sample intact.
        check(held.bytes(), 1).unwrap();
    }
    assert_eq!(held.seq(), 1);
}

// Verifies SR-3.
#[test]
fn writer_is_wait_free_with_all_readers_pinning_different_buffers() {
    let dir = TestDir::new("waitfree");
    let readers_n = 6;
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(8, readers_n)).unwrap();
    assert_eq!(writer.n_buffers(), readers_n + 2);
    let mut readers: Vec<Reader> = (0..readers_n).map(|_| Reader::connect(dir.path(), "/a", &HASH).unwrap()).collect();
    // Each reader pins a different sample.
    for (i, reader) in readers.iter_mut().enumerate() {
        writer.set(&[i as u8], 0).unwrap();
        assert_eq!(reader.get().unwrap().bytes(), &[i as u8]);
    }
    let pinned: std::collections::BTreeSet<_> = readers.iter().map(|r| r.pinned_buffer().unwrap()).collect();
    assert_eq!(pinned.len(), readers_n as usize);
    // Worst case reached: the writer still always finds a buffer.
    for i in 0..500u32 {
        writer.set(&i.to_le_bytes(), 0).unwrap();
    }
    for (i, reader) in readers.iter_mut().enumerate() {
        assert_eq!(reader.pinned_buffer().map(|_| ()), Some(()));
        let _ = i;
    }
}

// Verifies SR-3.
#[test]
fn too_few_buffers_fail_without_blocking_or_overwriting() {
    let dir = TestDir::new("nofree");
    let config = WriterConfig::new(8, 2).with_buffers(2);
    let mut writer = Writer::create(dir.path(), "/a", &HASH, config).unwrap();
    let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    writer.set(b"one", 0).unwrap();
    let held = reader.get().unwrap();
    // Second buffer is free; afterwards one is latest and the other pinned.
    writer.set(b"two", 0).unwrap();
    assert!(matches!(writer.set(b"three", 0), Err(Error::NoFreeBuffer)));
    assert!(matches!(writer.loan(0), Err(Error::NoFreeBuffer)));
    assert_eq!(writer.seq(), 2);
    assert_eq!(held.bytes(), b"one");
    // Releasing the pin unblocks the writer.
    reader.release();
    assert_eq!(reader.pinned_buffer(), None);
    assert_eq!(writer.set(b"three", 0).unwrap(), 3);
    assert_eq!(reader.get().unwrap().bytes(), b"three");
}

#[test]
fn reader_table_full_and_slot_reuse() {
    let dir = TestDir::new("full");
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(8, 2)).unwrap();
    let r1 = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    let mut r2 = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    assert!(matches!(Reader::connect(dir.path(), "/a", &HASH), Err(Error::TooManyReaders)));
    // A failed connection leaves no file behind.
    assert_eq!(dir.files().len(), 4);
    drop(r1);
    assert_eq!(dir.files().len(), 3);
    let mut r3 = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    writer.set(b"v", 0).unwrap();
    assert_eq!(r2.get().unwrap().bytes(), b"v");
    assert_eq!(r3.get().unwrap().bytes(), b"v");
}

#[test]
fn slot_without_readers_allowed() {
    let dir = TestDir::new("noreaders");
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(8, 0)).unwrap();
    assert_eq!(writer.n_buffers(), 2);
    for i in 0..10u8 {
        writer.set(&[i], 0).unwrap();
    }
    assert!(matches!(Reader::connect(dir.path(), "/a", &HASH), Err(Error::TooManyReaders)));
}

#[test]
fn reader_connect_and_drop_churn_while_publishing() {
    let dir = TestDir::new("churn");
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(64, 2)).unwrap();
    let mut data = [0u8; 64];
    for seq in 1..=300u64 {
        fill(&mut data, seq);
        writer.set(&data, 0).unwrap();
        // A new reader each round, sometimes kept pinned over a publication.
        let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
        let sample = reader.get().unwrap();
        check(sample.bytes(), seq).unwrap();
        if seq % 3 == 0 {
            let mut other = Reader::connect(dir.path(), "/a", &HASH).unwrap();
            check(other.get().unwrap().bytes(), seq).unwrap();
        }
    }
    assert_eq!(dir.files().len(), 2);
}

#[test]
fn closing_the_writer_is_visible_and_keeps_the_last_sample() {
    let dir = TestDir::new("close");
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(8, 1)).unwrap();
    let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    writer.set(b"last", 3).unwrap();
    assert!(reader.writer_alive());
    drop(writer);
    assert!(!reader.writer_alive());
    assert_eq!(reader.get().unwrap().bytes(), b"last");
    // The slot is gone for newcomers, and can be created again.
    assert!(matches!(Reader::connect(dir.path(), "/a", &HASH), Err(Error::NotFound)));
    let mut again = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(8, 1)).unwrap();
    again.set(b"new", 0).unwrap();
    // The old reader stays on the old incarnation.
    assert_eq!(reader.get().unwrap().bytes(), b"last");
    assert!(!reader.writer_alive());
    let mut fresh = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    assert_eq!(fresh.get().unwrap().bytes(), b"new");
}

#[test]
fn second_live_writer_is_rejected() {
    let dir = TestDir::new("twowriters");
    let mut first = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(8, 1)).unwrap();
    first.set(b"mine", 0).unwrap();
    assert!(matches!(Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(8, 1)), Err(Error::AlreadyExists)));
    assert!(!crom_shm::remove_stale(dir.path(), "/a").unwrap());
    // The loser left nothing behind and the winner is intact.
    assert_eq!(dir.files().len(), 2);
    let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    assert_eq!(reader.get().unwrap().bytes(), b"mine");
}

#[test]
fn slots_with_similar_names_do_not_mix() {
    let dir = TestDir::new("names");
    let names = ["/a", "/a/b", "/a.b", "/a_b", "a", "/a%2Fb", "/ñ/tópico", "~/x"];
    let mut writers: Vec<Writer> =
        names.iter().map(|n| Writer::create(dir.path(), n, &HASH, WriterConfig::new(32, 1)).unwrap()).collect();
    for (writer, name) in writers.iter_mut().zip(names) {
        writer.set(name.as_bytes(), 0).unwrap();
    }
    for name in names {
        let mut reader = Reader::connect(dir.path(), name, &HASH).unwrap();
        assert_eq!(reader.get().unwrap().bytes(), name.as_bytes());
    }
    // Removing one stale-free slot does not touch its neighbours.
    drop(writers.remove(0));
    assert!(!crom_shm::remove_stale(dir.path(), "/a").unwrap());
    let mut reader = Reader::connect(dir.path(), "/a.b", &HASH).unwrap();
    assert_eq!(reader.get().unwrap().bytes(), b"/a.b");
}

#[test]
fn invalid_names_and_configs_are_errors() {
    let dir = TestDir::new("invalid");
    let cfg = WriterConfig::new(8, 1);
    let long = "x".repeat(257);
    let long_encoded = "/".repeat(100);
    for name in ["", "a\0b", long.as_str(), long_encoded.as_str()] {
        assert!(matches!(Writer::create(dir.path(), name, &HASH, cfg), Err(Error::InvalidName)));
        assert!(matches!(Reader::connect(dir.path(), name, &HASH), Err(Error::InvalidName)));
        assert!(matches!(crom_shm::remove_stale(dir.path(), name), Err(Error::InvalidName)));
        assert!(matches!(crom_shm::reclaim_dead_readers(dir.path(), name), Err(Error::InvalidName)));
    }
    for config in [
        WriterConfig::new(8, 1).with_buffers(0),
        WriterConfig::new(8, 1).with_buffers(1),
        WriterConfig::new(8, 1).with_buffers(crom_shm::MAX_BUFFERS + 1),
        WriterConfig::new(8, crom_shm::MAX_READERS + 1),
        WriterConfig::new(usize::MAX, 1),
        WriterConfig::new((1 << 40) + 1, 1),
    ] {
        let err = Writer::create(dir.path(), "/a", &HASH, config).unwrap_err();
        assert!(matches!(err, Error::InvalidConfig(_)), "{config:?}: {err}");
    }
    assert!(dir.files().is_empty());
}

#[test]
fn missing_slot_is_not_found() {
    let dir = TestDir::new("missing");
    assert!(matches!(Reader::connect(dir.path(), "/a", &HASH), Err(Error::NotFound)));
    assert!(matches!(crom_shm::reclaim_dead_readers(dir.path(), "/a"), Err(Error::NotFound)));
    assert!(!crom_shm::remove_stale(dir.path(), "/a").unwrap());
    let absent = dir.path().join("nope");
    assert!(matches!(Reader::connect(&absent, "/a", &HASH), Err(Error::NotFound)));
}

// Verifies SR-11.
#[test]
fn type_hash_is_checked() {
    let dir = TestDir::new("hash");
    let _writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(8, 1)).unwrap();
    let mut other = HASH;
    other[31] ^= 1;
    assert!(matches!(Reader::connect(dir.path(), "/a", &other), Err(Error::TypeMismatch)));
    assert_eq!(dir.files().len(), 2);
    assert!(Reader::connect(dir.path(), "/a", &HASH).is_ok());
}

#[test]
fn largest_reader_count_layout_works() {
    let dir = TestDir::new("many");
    let n = 200;
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(8, n)).unwrap();
    let mut readers: Vec<Reader> = (0..n).map(|_| Reader::connect(dir.path(), "/a", &HASH).unwrap()).collect();
    for round in 0..3u8 {
        writer.set(&[round], 0).unwrap();
        for reader in &mut readers {
            assert_eq!(reader.get().unwrap().bytes(), &[round]);
        }
    }
}

#[test]
fn errors_display_and_source() {
    use std::error::Error as _;
    let all = [
        Error::InvalidName,
        Error::InvalidConfig("x"),
        Error::NotFound,
        Error::AlreadyExists,
        Error::BadMagic,
        Error::BadVersion { found: 9 },
        Error::Truncated,
        Error::Corrupt("x"),
        Error::NameMismatch,
        Error::TypeMismatch,
        Error::PayloadTooLarge { len: 2, capacity: 1 },
        Error::TooManyReaders,
        Error::NoFreeBuffer,
        Error::SeqExhausted,
        Error::Io(std::io::Error::other("boom")),
    ];
    let texts: std::collections::BTreeSet<String> = all.iter().map(ToString::to_string).collect();
    assert_eq!(texts.len(), all.len(), "every variant has its own message");
    assert!(all.iter().all(|e| !format!("{e:?}").is_empty()));
    assert!(all[14].source().is_some());
    assert!(all[0].source().is_none());
    let not_found: Error = std::io::Error::from(std::io::ErrorKind::NotFound).into();
    assert!(matches!(not_found, Error::NotFound));
    let denied: Error = std::io::Error::from(std::io::ErrorKind::PermissionDenied).into();
    assert!(matches!(denied, Error::Io(_)));
}

#[test]
fn a_loan_can_be_shortened_before_publishing() {
    let dir = TestDir::new("truncate");
    let mut writer = Writer::create(dir.path(), "/t", &HASH, WriterConfig::new(64, 2)).unwrap();
    let mut reader = Reader::connect(dir.path(), "/t", &HASH).unwrap();

    let mut loan = writer.loan(64).unwrap();
    loan.copy_from_slice(&[7u8; 64]);
    loan.truncate(10);
    assert_eq!(loan.len(), 10);
    // Growing back is not possible: the tail was given up.
    loan.truncate(64);
    assert_eq!(loan.len(), 10);
    loan.commit(1);
    assert_eq!(reader.get().unwrap().bytes(), &[7u8; 10]);

    // Down to nothing, and an untouched loan keeps its length.
    let mut loan = writer.loan(64).unwrap();
    loan.truncate(0);
    loan.commit(2);
    assert_eq!(reader.get().unwrap().bytes(), &[] as &[u8]);
    let loan = writer.loan(5).unwrap();
    assert_eq!(loan.len(), 5);
    loan.commit(3);
    assert_eq!(reader.get().unwrap().bytes().len(), 5);
}

// A lent sample keeps its bytes while the writer goes on: the buffer stays pinned (D-115).
// Verifies SR-1.
#[test]
fn a_held_sample_stays_as_it_is_while_the_writer_goes_on() {
    let dir = TestDir::new("held");
    let capacity = 4096;
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(capacity, 2)).unwrap();
    let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    assert!(reader.hold().is_none(), "nothing pinned, nothing to lend");
    let mut buf = vec![0; capacity];
    fill(&mut buf, 1);
    writer.set(&buf, 1).unwrap();
    assert!(reader.get().is_some());
    let held = reader.hold().unwrap();
    assert!(reader.is_holding());
    // Far more writes than buffers: none lands on the lent one.
    for seq in 2..200 {
        fill(&mut buf, seq);
        writer.set(&buf, 0).unwrap();
    }
    check(held.as_ref(), 1).unwrap();
    assert_eq!(held.as_ref().len(), capacity);
    // While lent, the reader takes nothing else and keeps its pin.
    assert!(matches!(reader.try_get(), Err(Error::Held)));
    assert!(reader.get().is_none());
    reader.release();
    check(held.as_ref(), 1).unwrap();
    assert!(!reader.wait_given_back(std::time::Duration::from_millis(20)));
    drop(held);
    assert!(!reader.is_holding());
    assert!(reader.wait_given_back(std::time::Duration::ZERO));
    let sample = reader.get().unwrap();
    assert_eq!(sample.seq(), 199);
    check(sample.bytes(), 199).unwrap();
}

// Several lent at once, given back from other threads: the reader waits for the last one.
#[test]
fn lent_samples_given_back_from_other_threads_wake_the_reader() {
    let dir = TestDir::new("held_threads");
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(64, 1)).unwrap();
    let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    writer.set(b"lent", 0).unwrap();
    assert!(reader.get().is_some());
    let lent: Vec<_> = (0..3).map(|_| reader.hold().unwrap()).collect();
    let start = std::time::Instant::now();
    std::thread::scope(|s| {
        for (i, h) in lent.into_iter().enumerate() {
            s.spawn(move || {
                std::thread::sleep(std::time::Duration::from_millis(30 * (i as u64 + 1)));
                assert_eq!(h.as_ref(), b"lent");
            });
        }
        assert!(reader.wait_given_back(std::time::Duration::from_secs(5)));
    });
    assert!(start.elapsed() >= std::time::Duration::from_millis(90));
    assert!(!reader.is_holding());
    writer.set(b"next", 0).unwrap();
    assert_eq!(reader.get().unwrap().bytes(), b"next");
}

// A lent sample outlives its reader and its writer: the mapping goes with the last of them.
#[test]
fn a_held_sample_outlives_its_reader_and_writer() {
    let dir = TestDir::new("held_outlives");
    let mut writer = Writer::create(dir.path(), "/a", &HASH, WriterConfig::new(64, 1)).unwrap();
    let mut reader = Reader::connect(dir.path(), "/a", &HASH).unwrap();
    writer.set(b"kept", 0).unwrap();
    assert!(reader.get().is_some());
    let held = reader.hold().unwrap();
    let start = std::time::Instant::now();
    // Not given back: the reader waits a while for it, then goes.
    drop(reader);
    assert!(start.elapsed() >= std::time::Duration::from_millis(900));
    drop(writer);
    assert_eq!(held.as_ref(), b"kept");
    drop(held);
}
