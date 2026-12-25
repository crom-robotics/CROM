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

//! Shared states and mailboxes whose values the program keeps, of any type (D-145): the
//! core says which buffer or cell, and never two at once for the same one.

use crom::{Error, MailboxBytes, SharedBytes, MAX_READERS};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::SeqCst};
use std::sync::{Arc, Mutex};

// What a program keeps: one value per buffer. A lock that is never contended if the core
// keeps its word: try_lock failing is a reader and the writer at the same buffer.
struct Kept<T> {
    buffers: Vec<Mutex<T>>,
    clashes: AtomicU64,
}

impl<T: Clone> Kept<T> {
    fn new(count: usize, value: T) -> Arc<Self> {
        Arc::new(Kept { buffers: (0..count).map(|_| Mutex::new(value.clone())).collect(), clashes: AtomicU64::new(0) })
    }
    fn write(&self, idx: u32, value: T) {
        match self.buffers[idx as usize].try_lock() {
            Ok(mut buffer) => *buffer = value,
            Err(_) => drop(self.clashes.fetch_add(1, SeqCst)),
        }
    }
    fn read(&self, idx: u32) -> T {
        self.buffers[idx as usize].lock().unwrap().clone()
    }
}

fn argument(what: Result<impl std::fmt::Debug, Error>, why: &str) {
    match what {
        Err(Error::Argument(text)) => assert!(text.contains(why), "{text}"),
        other => panic!("{other:?}"),
    }
}

#[test]
fn a_reader_is_told_the_buffer_of_the_latest_value_and_keeps_it() {
    let shared = SharedBytes::kept("/map");
    let (mut writer, mut reader) = (shared.writer().unwrap(), shared.reader().unwrap());
    assert_eq!(reader.pin().unwrap(), None, "nothing before the first");
    let first = writer.begin().unwrap();
    assert_eq!(writer.begin().unwrap(), first, "the same until it is committed");
    assert_eq!(reader.pin().unwrap(), None, "a buffer begun is not seen");
    assert_eq!(writer.commit().unwrap(), 1);
    assert_eq!(reader.pin().unwrap(), Some((first, 1)));
    // While the reader keeps it, the writer is given others, and never the latest.
    let mut given = Vec::new();
    for seq in 2..=50 {
        let idx = writer.begin().unwrap();
        assert_ne!(idx, first, "the buffer a reader keeps");
        assert_ne!(Some(&idx), given.last(), "the latest");
        given.push(idx);
        assert_eq!(writer.commit().unwrap(), seq);
    }
    // One reader: three buffers are all it ever takes.
    given.sort_unstable();
    given.dedup();
    assert!(given.len() <= 2, "{given:?}");
    // Asked again, the reader moves to the latest and its old buffer is free again.
    let (latest, seq) = reader.pin().unwrap().unwrap();
    assert_eq!(seq, 50);
    assert_ne!(latest, first);
    assert_eq!(reader.pin().unwrap(), Some((latest, 50)), "nothing new: the same");
    let next = writer.begin().unwrap();
    assert_ne!(next, latest);
}

#[test]
fn every_reader_keeps_its_own_and_the_writer_always_has_one_free() {
    let shared = SharedBytes::kept("/pose");
    let mut writer = shared.writer().unwrap();
    let mut readers: Vec<_> = (0..MAX_READERS).map(|_| shared.reader().unwrap()).collect();
    argument(shared.reader(), "at a time");
    // Each reader stops at a different value and keeps it.
    let mut kept = Vec::new();
    for (i, reader) in readers.iter_mut().enumerate() {
        writer.begin().unwrap();
        writer.commit().unwrap();
        let (idx, seq) = reader.pin().unwrap().unwrap();
        assert_eq!(seq, i as u64 + 1);
        assert!((idx as usize) < MAX_READERS + 2);
        kept.push(idx);
    }
    let mut different = kept.clone();
    different.sort_unstable();
    different.dedup();
    assert_eq!(different.len(), MAX_READERS, "{kept:?}");
    // And the writer goes on for ever between the two that are left.
    for _ in 0..100 {
        let idx = writer.begin().unwrap();
        assert!(!kept[..MAX_READERS - 1].contains(&idx), "{idx} of {kept:?}");
        writer.commit().unwrap();
    }
}

#[test]
fn a_reader_that_goes_gives_its_buffer_back() {
    let shared = SharedBytes::kept("/pose");
    let mut writer = shared.writer().unwrap();
    let mut reader = shared.reader().unwrap();
    writer.begin().unwrap();
    writer.commit().unwrap();
    let (kept, _) = reader.pin().unwrap().unwrap();
    writer.begin().unwrap();
    writer.commit().unwrap();
    let mut seen = Vec::new();
    for _ in 0..6 {
        seen.push(writer.begin().unwrap());
        writer.commit().unwrap();
    }
    assert!(!seen.contains(&kept), "{kept} in {seen:?}");
    drop(reader);
    seen.clear();
    for _ in 0..6 {
        seen.push(writer.begin().unwrap());
        writer.commit().unwrap();
    }
    assert!(seen.contains(&kept), "{kept} not in {seen:?}");
}

#[test]
fn the_place_of_a_reader_that_goes_is_for_the_next_one() {
    // As many readers as it can have at a time, not in its whole life.
    for shared in [SharedBytes::kept("/kept"), SharedBytes::new("/bytes", 8).unwrap()] {
        let mut writer = shared.writer().unwrap();
        let kept = shared.capacity() == 0;
        let publish = |writer: &mut crom::SharedBytesWriter, n: u64| {
            if kept {
                writer.begin().unwrap();
                writer.commit().unwrap();
            } else {
                writer.publish(&n.to_le_bytes()).unwrap();
            }
        };
        let mut staying: Vec<_> = (0..MAX_READERS - 1).map(|_| shared.reader().unwrap()).collect();
        for n in 1..=200u64 {
            // One comes, reads the latest and goes, two hundred times, next to fifteen that stay.
            publish(&mut writer, n);
            let mut passing = shared.reader().unwrap();
            if kept {
                assert_eq!(passing.pin().unwrap().map(|(_, seq)| seq), Some(n));
            } else {
                assert_eq!(passing.get(), Some(&n.to_le_bytes()[..]));
            }
            argument(shared.reader(), "at a time");
        }
        // Those that stayed read on, and all of them going leaves room for as many again.
        for reader in &mut staying {
            if kept {
                assert_eq!(reader.pin().unwrap().map(|(_, seq)| seq), Some(200));
            } else {
                assert_eq!(reader.get(), Some(&200u64.to_le_bytes()[..]));
            }
        }
        staying.clear();
        let again: Vec<_> = (0..MAX_READERS).map(|_| shared.reader().unwrap()).collect();
        assert_eq!(again.len(), MAX_READERS);
        publish(&mut writer, 201);
    }
}

#[test]
fn what_is_for_one_kind_of_state_is_refused_by_the_other() {
    // A state of bytes has no buffers of the program.
    let bytes = SharedBytes::new("/bytes", 8).unwrap();
    let (mut writer, mut reader) = (bytes.writer().unwrap(), bytes.reader().unwrap());
    argument(writer.begin(), "keeps the bytes of its messages");
    argument(reader.pin(), "keeps the bytes of its messages");
    argument(writer.commit(), "no buffer was begun");
    // Nothing begun, nothing to commit; twice neither.
    let kept = SharedBytes::kept("/kept");
    let mut writer = kept.writer().unwrap();
    argument(writer.commit(), "no buffer was begun");
    writer.begin().unwrap();
    writer.commit().unwrap();
    argument(writer.commit(), "no buffer was begun");
    argument(kept.writer(), "already has its writer");
    let mailbox = MailboxBytes::new("/bytes", 2, 8).unwrap();
    let (sender, mut receiver) = (mailbox.sender(), mailbox.receiver().unwrap());
    argument(sender.claim(), "keeps the bytes of its messages");
    argument(receiver.peek(), "keeps the bytes of its messages");
    argument(MailboxBytes::kept("/none", 0), "room for one message");
}

#[test]
fn readers_see_whole_values_in_order_while_the_writer_never_stops() {
    let shared = SharedBytes::kept("/pair");
    let kept = Kept::new(MAX_READERS + 2, vec![0u64; 64]);
    let mut writer = shared.writer().unwrap();
    let stop = Arc::new(AtomicBool::new(false));
    let (torn, backwards) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)));
    let readers: Vec<_> = (0..4)
        .map(|_| {
            let (mut reader, kept, stop) = (shared.reader().unwrap(), kept.clone(), stop.clone());
            let (torn, backwards) = (torn.clone(), backwards.clone());
            std::thread::spawn(move || {
                let (mut last, mut reads) = (0, 0u64);
                while !stop.load(SeqCst) {
                    let Some((idx, seq)) = reader.pin().unwrap() else { continue };
                    // Held: read twice, a while apart, it is the same whole value.
                    let value = kept.read(idx);
                    std::thread::yield_now();
                    if value.iter().any(|n| *n != seq) || kept.read(idx) != value {
                        torn.fetch_add(1, SeqCst);
                    }
                    if seq < last {
                        backwards.fetch_add(1, SeqCst);
                    }
                    last = seq;
                    reads += 1;
                }
                reads
            })
        })
        .collect();
    for seq in 1..=200_000u64 {
        let idx = writer.begin().unwrap();
        kept.write(idx, vec![seq; 64]);
        assert_eq!(writer.commit().unwrap(), seq);
    }
    stop.store(true, SeqCst);
    let reads: u64 = readers.into_iter().map(|r| r.join().unwrap()).sum();
    assert!(reads > 0);
    assert_eq!(torn.load(SeqCst), 0);
    assert_eq!(backwards.load(SeqCst), 0);
    assert_eq!(kept.clashes.load(SeqCst), 0, "the writer was given a buffer a reader held");
}

#[test]
fn a_mailbox_says_the_cell_of_each_message_in_order_and_when_it_is_full() {
    let mailbox = MailboxBytes::kept("/orders", 3).unwrap();
    let (sender, mut receiver) = (mailbox.sender(), mailbox.receiver().unwrap());
    assert_eq!(receiver.peek().unwrap(), None);
    assert!(!receiver.release().unwrap(), "nothing to take");
    let claimed: Vec<_> = (0..3).map(|_| sender.claim().unwrap().unwrap()).collect();
    assert_eq!(claimed.iter().map(|(pos, _)| *pos).collect::<Vec<_>>(), [0, 1, 2]);
    assert_eq!(sender.claim().unwrap(), None, "full");
    // Committed out of order: the receiver waits for the first.
    sender.commit(claimed[1].0);
    assert_eq!(receiver.peek().unwrap(), None, "the first is claimed and not sent yet");
    sender.commit(claimed[0].0);
    sender.commit(claimed[2].0);
    for (_, cell) in &claimed {
        assert_eq!(receiver.peek().unwrap(), Some(*cell));
        assert_eq!(receiver.peek().unwrap(), Some(*cell), "the same until it is taken");
        assert!(receiver.release().unwrap());
    }
    assert_eq!(receiver.peek().unwrap(), None);
    // Room again, in the same cells.
    let (pos, cell) = sender.claim().unwrap().unwrap();
    assert_eq!((pos, cell), (3, claimed[0].1));
}

#[test]
fn many_senders_lose_nothing_and_each_keeps_its_order() {
    const SENDERS: u64 = 4;
    const EACH: u64 = 20_000;
    let mailbox = MailboxBytes::kept("/notices", 16).unwrap();
    let kept = Kept::new(16, (0u64, 0u64));
    let mut receiver = mailbox.receiver().unwrap();
    let senders: Vec<_> = (0..SENDERS)
        .map(|who| {
            let (sender, kept) = (mailbox.sender(), kept.clone());
            std::thread::spawn(move || {
                let mut number = 0;
                while number < EACH {
                    let Some((pos, cell)) = sender.claim().unwrap() else {
                        std::thread::yield_now();
                        continue;
                    };
                    kept.write(cell as u32, (who, number));
                    sender.commit(pos);
                    number += 1;
                }
            })
        })
        .collect();
    let mut next = [0u64; SENDERS as usize];
    let mut taken = 0;
    while taken < SENDERS * EACH {
        let Some(cell) = receiver.peek().unwrap() else {
            std::thread::yield_now();
            continue;
        };
        let (who, number) = kept.read(cell as u32);
        assert_eq!(number, next[who as usize], "of sender {who}");
        next[who as usize] += 1;
        assert!(receiver.release().unwrap());
        taken += 1;
    }
    for sender in senders {
        sender.join().unwrap();
    }
    assert_eq!(receiver.peek().unwrap(), None);
    assert_eq!(kept.clashes.load(SeqCst), 0, "two senders were given the same cell");
}
