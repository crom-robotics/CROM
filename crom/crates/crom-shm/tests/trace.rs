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

//! The trace ring of a component: the writer never waits, readers never see half a span,
//! and whatever a file holds is never a crash.
#![cfg(not(loom))]

mod common;

use common::TestDir;
use crom_shm::{
    scan_traces, TraceReader, TraceWriter, MAX_SPAN_NAME, MAX_SPAN_NAMES, MAX_TRACE_OWNER, SPAN_HELD, SPAN_OTHER,
    SPAN_STEP, SPAN_WITHHELD,
};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

// Everything a reader has not seen yet, as (name, start, end, extra), and how many were lost.
fn drain(reader: &mut TraceReader) -> (Vec<(String, u64, u64, u64)>, u64) {
    let mut spans = Vec::new();
    let lost = reader.read(|s| spans.push((s.name.to_string(), s.start_ns, s.end_ns, s.extra)));
    (spans, lost)
}

#[test]
fn what_is_written_is_what_is_read() {
    let dir = TestDir::new("trace");
    let sub = dir.path().join("trace");
    assert!(scan_traces(&sub).unwrap().is_empty(), "a directory that does not exist has none");
    let writer = TraceWriter::create(&sub, "/robot/planner", 8).unwrap();
    let mut reader = TraceReader::open(writer.path()).unwrap().unwrap();
    assert_eq!((reader.owner(), reader.pid(), reader.alive()), ("/robot/planner", std::process::id(), true));
    assert_eq!(drain(&mut reader), (vec![], 0));

    let plan = writer.name_id("plan");
    assert!(plan > SPAN_OTHER);
    assert_eq!(writer.name_id("plan"), plan, "a name has one number");
    assert_eq!((writer.name_id("step"), writer.name_id("held")), (SPAN_STEP, SPAN_HELD));
    // A cycle given to the life cycle has a name of its own (D-182).
    assert_eq!(writer.name_id("withheld"), SPAN_WITHHELD);
    writer.record(SPAN_STEP, 100, 250, 90);
    writer.record(plan, 120, 200, 0);
    writer.record(SPAN_HELD, 300, 300, 0);
    let (spans, lost) = drain(&mut reader);
    assert_eq!(lost, 0);
    assert_eq!(spans, vec![("step".into(), 100, 250, 90), ("plan".into(), 120, 200, 0), ("held".into(), 300, 300, 0)]);
    assert_eq!(drain(&mut reader), (vec![], 0), "read once");
    // A name used for the first time later reaches a reader that was already there.
    writer.record(writer.name_id("ñandú"), 400, 401, 7);
    assert_eq!(drain(&mut reader).0, vec![("ñandú".into(), 400, 401, 7)]);

    // A reader that arrives later starts at the oldest span still there.
    let mut late = TraceReader::open(writer.path()).unwrap().unwrap();
    assert_eq!(drain(&mut late).0.len(), 4);
    let found = scan_traces(&sub).unwrap();
    assert_eq!(found.len(), 1);
    assert_eq!(found[0].1.owner(), "/robot/planner");

    // The file goes away with its writer; a reader that has it open keeps what it mapped.
    let path = writer.path().to_path_buf();
    drop(writer);
    assert!(!path.exists());
    assert!(matches!(TraceReader::open(&path), Err(crom_shm::Error::NotFound)));
    assert_eq!(drain(&mut reader), (vec![], 0));
    std::fs::remove_dir(&sub).unwrap();
}

#[test]
fn the_ring_keeps_the_newest_and_counts_what_it_dropped() {
    let dir = TestDir::new("trace-ring");
    let writer = TraceWriter::create(dir.path(), "/node", 4).unwrap();
    let mut reader = TraceReader::open(writer.path()).unwrap().unwrap();
    for n in 0..3u64 {
        writer.record(SPAN_STEP, n, n + 1, n * 7);
    }
    // Three of four places: nothing lost. (The fourth is the one being written next.)
    let (spans, lost) = drain(&mut reader);
    assert_eq!((spans.len(), lost), (3, 0));
    // Ten more without reading: only the last ones are still there.
    for n in 3..13u64 {
        writer.record(SPAN_STEP, n, n + 1, n * 7);
    }
    let (spans, lost) = drain(&mut reader);
    assert_eq!(spans.len() as u64 + lost, 10, "{spans:?}");
    assert_eq!((spans.len(), lost), (3, 7), "{spans:?}");
    assert_eq!(spans.last().unwrap(), &("step".to_string(), 12, 13, 84));
    assert!(spans.windows(2).all(|w| w[1].1 == w[0].1 + 1), "out of order: {spans:?}");
    // A reader that arrives now gets what the ring holds, and nothing is lost for it.
    let mut late = TraceReader::open(writer.path()).unwrap().unwrap();
    let (spans, lost) = drain(&mut late);
    assert_eq!(lost, 0);
    assert!(spans.len() == 3 && spans[0].1 == 10 && spans[2].1 == 12, "{spans:?}");
}

#[test]
fn names_and_sizes_have_limits() {
    let dir = TestDir::new("trace-names");
    for (owner, capacity) in [("", 8), ("/n", 0), ("/n", 1), ("/n", (1 << 24) + 1)] {
        assert!(matches!(TraceWriter::create(dir.path(), owner, capacity), Err(crom_shm::Error::InvalidName)));
    }
    let long = "n".repeat(MAX_TRACE_OWNER + 1);
    assert!(matches!(TraceWriter::create(dir.path(), &long, 8), Err(crom_shm::Error::InvalidName)));
    assert!(dir.files().is_empty(), "a refused trace left a file");

    let writer = TraceWriter::create(dir.path(), &"ñ".repeat(MAX_TRACE_OWNER / 2), 8).unwrap();
    let mut reader = TraceReader::open(writer.path()).unwrap().unwrap();
    assert_eq!(reader.owner(), "ñ".repeat(MAX_TRACE_OWNER / 2));
    // A name that is too long is cut where a character ends, and is still one name.
    let long = "€".repeat(40);
    let id = writer.name_id(&long);
    assert_eq!(writer.name_id(&long), id);
    writer.record(id, 1, 2, 0);
    let name = drain(&mut reader).0[0].0.clone();
    assert!(name.len() <= MAX_SPAN_NAME && long.starts_with(&name) && name.chars().count() == 21, "{name}");
    // When the table is full, what is new goes under one common name; what was there stays.
    let mut ids = std::collections::BTreeSet::new();
    for n in 0..MAX_SPAN_NAMES + 20 {
        ids.insert(writer.name_id(&format!("span {n}")));
    }
    // Four reserved names and the long one are there already.
    assert_eq!(ids.len(), MAX_SPAN_NAMES - 5 + 1, "the rest share one number");
    assert!(ids.contains(&SPAN_OTHER));
    assert_eq!(writer.name_id(&long), id);
    writer.record(writer.name_id("one too many"), 5, 6, 0);
    assert_eq!(drain(&mut reader).0[0].0, "(other)");
}

#[test]
fn files_that_are_not_a_trace_are_ignored_not_trusted() {
    let dir = TestDir::new("trace-garbage");
    let writer = TraceWriter::create(dir.path(), "/node", 4).unwrap();
    writer.record(SPAN_STEP, 1, 2, 3);
    let good = std::fs::read(writer.path()).unwrap();
    let patch = |offset: usize, bytes: &[u8]| {
        let mut copy = good.clone();
        copy[offset..offset + bytes.len()].copy_from_slice(bytes);
        copy
    };
    let cases: Vec<(&str, Vec<u8>)> = vec![
        ("empty", Vec::new()),
        ("short", good[..4096].to_vec()),
        ("without its last span", good[..good.len() - 32].to_vec()),
        ("zeroes", vec![0; good.len()]),
        ("noise", (0..good.len() as u32).map(|i| (i.wrapping_mul(2_654_435_761) >> 13) as u8).collect()),
        ("another version", patch(4, &99u32.to_le_bytes())),
        ("more spans than the file holds", patch(304, &1_000_000u64.to_le_bytes())),
        ("no room for spans", patch(304, &0u64.to_le_bytes())),
        ("room for one span only", patch(304, &1u64.to_le_bytes())),
        ("an owner longer than its place", patch(32, &100_000u64.to_le_bytes())),
        ("an owner that is not text", patch(40, &[0xff, 0xfe])),
        ("a pid that is not one", patch(16, &u64::MAX.to_le_bytes())),
    ];
    let path = dir.path().join("0-0.trace");
    for (what, bytes) in &cases {
        std::fs::write(&path, bytes).unwrap();
        assert!(TraceReader::open(&path).unwrap().is_none(), "{what}");
    }
    // Lies that cannot be told from the outside do no harm: a span with a name that
    // does not exist, a count of names beyond the table, a writer far ahead.
    for (what, bytes) in [
        ("an unknown name", patch(4096 + 256 * 64, &77_777u64.to_le_bytes())),
        ("too many names", patch(320, &u64::MAX.to_le_bytes())),
        ("a head far ahead", patch(312, &u64::MAX.to_le_bytes())),
    ] {
        std::fs::write(&path, bytes).unwrap();
        let mut reader = TraceReader::open(&path).unwrap().unwrap_or_else(|| panic!("{what}"));
        let (spans, _) = drain(&mut reader);
        assert!(spans.len() <= 4, "{what}: {spans:?}");
        assert!(spans.iter().all(|s| !s.0.is_empty()), "{what}: {spans:?}");
    }
    std::fs::write(&path, &good).unwrap();
    std::fs::write(dir.path().join("notes.txt"), b"hello").unwrap();
    let found = scan_traces(dir.path()).unwrap();
    assert_eq!(found.len(), 2);
    assert!(found.iter().all(|(_, r)| r.alive() && r.owner() == "/node"));
    std::fs::remove_file(&path).unwrap();
    std::fs::remove_file(dir.path().join("notes.txt")).unwrap();
}

#[test]
fn readers_follow_a_fast_writer_without_ever_seeing_half_a_span() {
    let dir = TestDir::new("trace-race");
    let writer = TraceWriter::create(dir.path(), "/fast", 64).unwrap();
    let path = writer.path().to_path_buf();
    let (done, written) = (AtomicBool::new(false), AtomicU64::new(0));
    let (done, written, path) = (&done, &written, &path);
    std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| done.store(true, Ordering::Relaxed));
        let readers: Vec<_> = (0..3)
            .map(|_| {
                scope.spawn(move || {
                    let mut reader = TraceReader::open(path).unwrap().unwrap();
                    let (mut seen, mut lost, mut last, mut wrong) = (0u64, 0u64, None, None);
                    let mut look = |reader: &mut TraceReader| {
                        lost += reader.read(|s| {
                            seen += 1;
                            // Each span carries its own number three times over.
                            let whole = s.end_ns == s.start_ns + 1 && s.extra == s.start_ns * 7 && s.name == "step";
                            let in_order = last.map_or(true, |l| s.start_ns > l);
                            if !(whole && in_order) {
                                wrong.get_or_insert((s.start_ns, s.end_ns, s.extra, last));
                            }
                            last = Some(s.start_ns);
                        });
                    };
                    while !done.load(Ordering::Relaxed) {
                        look(&mut reader);
                    }
                    // Once the writer is quiet, everything it wrote is accounted for.
                    look(&mut reader);
                    (seen, lost, wrong)
                })
            })
            .collect();
        let deadline = std::time::Instant::now() + std::time::Duration::from_millis(400);
        let mut n = 0u64;
        while std::time::Instant::now() < deadline {
            writer.record(SPAN_STEP, n, n + 1, n * 7);
            n += 1;
            if n % 16 == 0 {
                std::thread::yield_now();
            }
        }
        written.store(n, Ordering::SeqCst);
        // The readers are stopped before anything is asserted.
        done.store(true, Ordering::Relaxed);
        let results: Vec<_> = readers.into_iter().map(|h| h.join().unwrap()).collect();
        // On two processors three busy readers leave the writer little time: still plenty.
        assert!(n > 500, "the writer hardly ran: {n}");
        for (seen, lost, wrong) in results {
            assert_eq!(wrong, None, "a reader saw a mixed or misplaced span");
            assert!(seen > 50, "a reader hardly read: {seen}");
            // What it did not see before it opened the file is not its loss.
            assert!(seen + lost <= n, "{seen} + {lost} of {n}");
        }
    });
}
