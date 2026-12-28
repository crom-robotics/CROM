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

//! The history of a writer: messages of any size kept in order, a writer that never
//! waits, readers that never see half a message and know what they missed.
#![cfg(not(loom))]

mod common;

use common::TestDir;
use crom_shm::{history_path, HistoryReader, HistoryWriter, MAX_HISTORY_DEPTH, MAX_HISTORY_PAYLOAD};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

// A message that carries its number in every byte and in its length.
fn message(n: u64) -> Vec<u8> {
    vec![(n % 251) as u8; (n % 97) as usize]
}

fn drain(reader: &mut HistoryReader) -> (Vec<(Vec<u8>, u64, i64)>, u64) {
    let mut got = Vec::new();
    let lost = reader.read(|m| got.push((m.bytes.to_vec(), m.seq, m.stamp)));
    (got, lost)
}

// Verifies SR-13.
#[test]
fn messages_come_out_in_order_whole_and_once() {
    let dir = TestDir::new("history");
    let path = history_path(dir.path(), "/chatter#7-0").unwrap();
    assert!(path.starts_with(dir.path()) && path.to_str().unwrap().ends_with(".hist"));
    let writer = HistoryWriter::create(&path, 96, 8).unwrap();
    assert_eq!(writer.max_payload(), 96);
    let mut reader = HistoryReader::open(&path, false).unwrap().unwrap();
    assert_eq!((reader.pid(), reader.alive(), reader.pending()), (std::process::id(), true, false));
    assert_eq!(drain(&mut reader), (vec![], 0));

    writer.push(b"first", 1, -5).unwrap();
    writer.push(b"", 2, 0).unwrap();
    writer.push(&[7u8; 96], 3, i64::MAX).unwrap();
    assert!(reader.pending());
    let (got, lost) = drain(&mut reader);
    assert_eq!(lost, 0);
    assert_eq!(got, vec![(b"first".to_vec(), 1, -5), (vec![], 2, 0), (vec![7u8; 96], 3, i64::MAX)]);
    assert_eq!((drain(&mut reader), reader.pending()), ((vec![], 0), false));
    // One byte too many is refused, and nothing changes.
    assert!(matches!(writer.push(&[0u8; 97], 4, 0), Err(crom_shm::Error::PayloadTooLarge { len: 97, capacity: 96 })));
    assert!(!reader.pending());

    // A reader that arrives later: from now on, or from the oldest message still there.
    let mut from_now = HistoryReader::open(&path, false).unwrap().unwrap();
    let mut from_oldest = HistoryReader::open(&path, true).unwrap().unwrap();
    writer.push(b"later", 4, 9).unwrap();
    assert_eq!(drain(&mut from_now).0, vec![(b"later".to_vec(), 4, 9)]);
    assert_eq!(drain(&mut from_oldest).0.len(), 4);

    // The file goes away with its writer; who has it open keeps what it mapped.
    drop(writer);
    assert!(!path.exists());
    assert!(matches!(HistoryReader::open(&path, false), Err(crom_shm::Error::NotFound)));
    assert_eq!(drain(&mut reader).0, vec![(b"later".to_vec(), 4, 9)]);
}

// Verifies SR-13.
#[test]
fn the_newest_are_kept_and_what_was_dropped_is_counted() {
    let dir = TestDir::new("history-ring");
    let path = dir.path().join("ring.hist");
    let writer = HistoryWriter::create(&path, 96, 4).unwrap();
    let mut reader = HistoryReader::open(&path, false).unwrap().unwrap();
    // Thousands of messages of every size, read now and then: around the ring many times.
    let (mut next, mut seen, mut lost_total) = (1u64, 0u64, 0u64);
    for burst in [1u64, 2, 3, 5, 40, 1, 200, 7, 1000, 2] {
        for _ in 0..burst {
            writer.push(&message(next), next, next as i64).unwrap();
            next += 1;
        }
        let (got, lost) = drain(&mut reader);
        lost_total += lost;
        seen += got.len() as u64;
        assert!(!got.is_empty(), "nothing of a burst of {burst}");
        // The last one written is always there; they are consecutive and whole.
        assert_eq!(got.last().unwrap().1, next - 1);
        for (bytes, seq, stamp) in &got {
            assert_eq!((bytes, *stamp), (&message(*seq), *seq as i64), "message {seq} is not itself");
        }
        assert!(got.windows(2).all(|w| w[1].1 == w[0].1 + 1), "a hole inside what was read");
        assert_eq!(seen + lost_total, next - 1, "after a burst of {burst}");
    }
    assert!(lost_total > 900, "the ring kept more than it has room for: lost {lost_total}");
    // Small bursts lose nothing, whatever their sizes.
    for _ in 0..500 {
        writer.push(&message(next), next, 0).unwrap();
        writer.push(&message(next + 1), next + 1, 0).unwrap();
        next += 2;
        let (got, lost) = drain(&mut reader);
        assert_eq!((got.len(), lost), (2, 0));
    }
    // A reader that arrives now and asks for the past gets what is still there, in order.
    let mut late = HistoryReader::open(&path, true).unwrap().unwrap();
    let (got, lost) = drain(&mut late);
    assert!(got.len() >= 3 && lost == 0 && got.last().unwrap().1 == next - 1, "{} messages", got.len());
    assert!(got.windows(2).all(|w| w[1].1 == w[0].1 + 1));
}

// Verifies SR-11.
#[test]
fn sizes_have_limits_and_bad_files_are_not_trusted() {
    let dir = TestDir::new("history-limits");
    let path = dir.path().join("x.hist");
    for (payload, depth) in [(0, 4), (MAX_HISTORY_PAYLOAD + 1, 4), (64, 0), (64, MAX_HISTORY_DEPTH + 1)] {
        assert!(matches!(HistoryWriter::create(&path, payload, depth), Err(crom_shm::Error::InvalidName)));
    }
    assert!(dir.files().is_empty(), "a refused history left a file");
    assert!(history_path(dir.path(), "").is_err());

    let writer = HistoryWriter::create(&path, 64, 4).unwrap();
    for n in 1..=3 {
        writer.push(&message(n + 60), n, 0).unwrap();
    }
    let good = std::fs::read(&path).unwrap();
    let patch = |offset: usize, bytes: &[u8]| {
        let mut copy = good.clone();
        copy[offset..offset + bytes.len()].copy_from_slice(bytes);
        copy
    };
    let other = dir.path().join("y.hist");
    for (what, bytes) in [
        ("empty", Vec::new()),
        ("short", good[..4096].to_vec()),
        ("cut", good[..good.len() - 8].to_vec()),
        ("zeroes", vec![0; good.len()]),
        ("another version", patch(4, &9u32.to_le_bytes())),
        ("a ring larger than the file", patch(32, &(1u64 << 30).to_le_bytes())),
        ("a ring that is not whole words", patch(32, &353u64.to_le_bytes())),
        ("a ring too small for its messages", patch(32, &64u64.to_le_bytes())),
        ("messages of no size", patch(40, &0u64.to_le_bytes())),
        ("messages larger than any", patch(40, &u64::MAX.to_le_bytes())),
        ("a pid that is not one", patch(16, &u64::MAX.to_le_bytes())),
    ] {
        std::fs::write(&other, bytes).unwrap();
        assert!(HistoryReader::open(&other, true).unwrap().is_none(), "{what}");
    }
    // Lies that only show while reading end the reading; they never crash or hang.
    for (what, bytes) in [
        ("a head far ahead", patch(48, &(u64::MAX - 7).to_le_bytes())),
        // More than a ring ahead of the tail, but a whole number of rings: the records would
        // come round again and again.
        ("a head some rings ahead", patch(48, &(good.len() as u64 - 4096).saturating_mul(1000).to_le_bytes())),
        ("a head that is not a position", patch(48, &13u64.to_le_bytes())),
        ("a tail beyond the head", patch(56, &(1u64 << 40).to_le_bytes())),
        ("a message longer than any", patch(4096, &1_000_000u64.to_le_bytes())),
        ("noise where the messages are", {
            let mut copy = good.clone();
            for (i, b) in copy[4096..].iter_mut().enumerate() {
                *b = (i as u32).wrapping_mul(2_654_435_761).to_le_bytes()[3];
            }
            copy
        }),
    ] {
        std::fs::write(&other, bytes).unwrap();
        let opened = HistoryReader::open(&other, true).unwrap();
        // Where memory is sealed (D-113), a file is not a history at all.
        if crom_shm::sealed::on() {
            assert!(opened.is_none(), "{what}: a file where sealed memory should be");
            continue;
        }
        let mut reader = opened.unwrap_or_else(|| panic!("{what}"));
        let (got, _) = drain(&mut reader);
        assert!(got.len() <= 64 && got.iter().all(|m| m.0.len() <= 64), "{what}: {} messages", got.len());
    }
    std::fs::remove_file(&other).unwrap();
}

// Verifies SR-13.
#[test]
fn readers_follow_a_fast_writer_without_ever_seeing_half_a_message() {
    let dir = TestDir::new("history-race");
    let path = dir.path().join("fast.hist");
    let writer = HistoryWriter::create(&path, 96, 16).unwrap();
    let (done, written) = (AtomicBool::new(false), AtomicU64::new(0));
    let (done, written, path) = (&done, &written, &path);
    std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| done.store(true, Ordering::Relaxed));
        let readers: Vec<_> = (0..3)
            .map(|_| {
                scope.spawn(move || {
                    let mut reader = HistoryReader::open(path, false).unwrap().unwrap();
                    let (mut seen, mut lost, mut last, mut wrong) = (0u64, 0u64, 0u64, None);
                    let mut look = |reader: &mut HistoryReader| {
                        lost += reader.read(|m| {
                            seen += 1;
                            if m.bytes != message(m.seq).as_slice() || m.stamp != m.seq as i64 || m.seq <= last {
                                wrong.get_or_insert((m.seq, m.bytes.len(), last));
                            }
                            last = m.seq;
                        });
                    };
                    while !done.load(Ordering::Relaxed) {
                        look(&mut reader);
                    }
                    // Once the writer is quiet, everything it wrote is accounted for.
                    look(&mut reader);
                    (seen, lost, last, wrong)
                })
            })
            .collect();
        let deadline = std::time::Instant::now() + std::time::Duration::from_millis(400);
        let mut n = 0u64;
        while std::time::Instant::now() < deadline {
            n += 1;
            writer.push(&message(n), n, n as i64).unwrap();
            if n % 16 == 0 {
                std::thread::yield_now();
            }
        }
        written.store(n, Ordering::SeqCst);
        // The readers are stopped before anything is asserted.
        done.store(true, Ordering::Relaxed);
        let results: Vec<_> = readers.into_iter().map(|h| h.join().unwrap()).collect();
        assert!(n > 500, "the writer hardly ran: {n}");
        for (seen, lost, last, wrong) in results {
            assert_eq!(wrong, None, "a reader saw a message that is not itself, or out of order");
            assert!(seen > 50, "a reader hardly read: {seen}");
            assert_eq!(last, n, "a reader did not reach the last message");
            // What was written before it opened the file is not its loss.
            assert!(seen + lost <= n, "{seen} + {lost} of {n}");
        }
    });
}

// Verifies SR-13.
#[test]
fn a_reader_that_finds_a_slot_finds_its_history() {
    use crom_shm::{Reader, Writer, WriterConfig};
    // A writer makes slots with a history, one after the other; a reader that does
    // nothing but look for them attaches the instant each one appears. It must find the
    // history every time: one that comes a moment later would never be read.
    let dir = TestDir::new("history-first");
    let (base, hash) = (dir.path().to_path_buf(), [3u8; 32]);
    let (next, stop) = (AtomicU64::new(0), AtomicBool::new(false));
    const ROUNDS: u64 = 400;
    std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::SeqCst));
        let looker = scope.spawn(|| {
            let mut found = 0;
            while !stop.load(Ordering::SeqCst) {
                let name = format!("/burst#{}", next.load(Ordering::SeqCst));
                if Reader::connect(&base, &name, &hash).is_ok() {
                    let path = history_path(&base, &name).unwrap();
                    let history = HistoryReader::open(&path, true);
                    assert!(matches!(history, Ok(Some(_))), "slot {name} was found without its history");
                    found += 1;
                    // Seen: the writer may go on to the next one.
                    next.fetch_add(1, Ordering::SeqCst);
                }
            }
            found
        });
        for round in 0..ROUNDS {
            let name = format!("/burst#{round}");
            let made = Writer::create_with_history(&base, &name, &hash, WriterConfig::new(64, 2), 4);
            let (mut writer, history) = made.unwrap();
            assert_eq!(history.max_payload(), writer.capacity());
            let seq = writer.set(b"x", 0).unwrap();
            history.push(b"x", seq, 0).unwrap();
            let deadline = std::time::Instant::now() + std::time::Duration::from_secs(20);
            while next.load(Ordering::SeqCst) == round {
                assert!(std::time::Instant::now() < deadline, "the reader never found slot {round}");
                std::hint::spin_loop();
            }
        }
        stop.store(true, Ordering::SeqCst);
        assert_eq!(looker.join().unwrap(), ROUNDS);
    });

    // A slot of a live writer is not taken, and its history stays.
    let (mut writer, history) =
        Writer::create_with_history(&base, "/kept#1", &hash, WriterConfig::new(64, 2), 4).unwrap();
    history.push(b"kept", writer.set(b"kept", 0).unwrap(), 0).unwrap();
    let again = Writer::create_with_history(&base, "/kept#1", &hash, WriterConfig::new(64, 2), 4);
    assert!(matches!(again, Err(crom_shm::Error::AlreadyExists)));
    let mut reader = HistoryReader::open(&history_path(&base, "/kept#1").unwrap(), true).unwrap().unwrap();
    assert_eq!(drain(&mut reader).0.len(), 1);
    // Sizes and depths that cannot be are refused, and leave nothing behind.
    assert!(Writer::create_with_history(&base, "/bad#1", &hash, WriterConfig::new(64, 2), 0).is_err());
    assert!(Reader::connect(&base, "/bad#1", &hash).is_err());
    assert!(!history_path(&base, "/bad#1").unwrap().exists());
    // Gone with their writer.
    drop((writer, history));
    assert!(!history_path(&base, "/kept#1").unwrap().exists());
}

// Verifies SR-9.
#[test]
fn a_sealed_history_is_read_by_all_and_written_by_nobody_else() {
    if !crom_shm::sealed::on() {
        eprintln!("this system cannot seal memory: not tried");
        return;
    }
    let dir = TestDir::new("history-sealed");
    let path = dir.path().join("x.hist");
    let writer = HistoryWriter::create(&path, 64, 4).unwrap();
    for n in 1..=3 {
        writer.push(&message(n), n, 0).unwrap();
    }
    assert!(std::fs::symlink_metadata(&path).unwrap().file_type().is_symlink());
    let mut rw = std::fs::OpenOptions::new().read(true).write(true).open(&path).unwrap();
    assert!(std::io::Write::write_all(&mut rw, b"lies").is_err(), "written from outside");
    assert!(rw.set_len(16).is_err(), "truncated from outside");
    drop(rw);
    let mut reader = HistoryReader::open(&path, true).unwrap().unwrap();
    let (got, lost) = drain(&mut reader);
    assert_eq!((got.iter().map(|m| m.1).collect::<Vec<_>>(), lost), (vec![1, 2, 3], 0));
    drop(writer);
    assert!(matches!(HistoryReader::open(&path, true), Err(crom_shm::Error::NotFound)), "gone with its writer");
}
