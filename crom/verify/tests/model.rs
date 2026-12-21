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

//! Property test: random operation sequences against a reference model.
//!
//! Run with: cargo test -p crom-shm --features proptest-tests --test model
#![cfg(not(loom))]

#[path = "../../crates/crom-shm/tests/common/mod.rs"]
mod common;

use common::{TestDir, HASH};
use crom_shm::{Error, Reader, Writer, WriterConfig};
use proptest::prelude::*;

const CAPACITY: usize = 48;
const MAX_READERS: usize = 3;

#[derive(Clone, Debug)]
enum Op {
    Set(Vec<u8>, i64),
    LoanAndCommit(Vec<u8>, i64),
    LoanAndDrop(usize),
    Connect,
    Disconnect(usize),
    Get(usize),
    Updated(usize),
    Release(usize),
    RestartWriter,
}

fn payload() -> impl Strategy<Value = Vec<u8>> {
    prop_oneof![
        Just(Vec::new()),
        Just(vec![0xEE; CAPACITY]),
        Just(vec![0xEE; CAPACITY + 1]),
        proptest::collection::vec(any::<u8>(), 0..=CAPACITY + 8),
    ]
}

fn op() -> impl Strategy<Value = Op> {
    prop_oneof![
        4 => (payload(), any::<i64>()).prop_map(|(p, s)| Op::Set(p, s)),
        2 => (payload(), any::<i64>()).prop_map(|(p, s)| Op::LoanAndCommit(p, s)),
        1 => (0..=CAPACITY + 2).prop_map(Op::LoanAndDrop),
        2 => Just(Op::Connect),
        1 => (0..MAX_READERS + 1).prop_map(Op::Disconnect),
        5 => (0..MAX_READERS + 1).prop_map(Op::Get),
        3 => (0..MAX_READERS + 1).prop_map(Op::Updated),
        1 => (0..MAX_READERS + 1).prop_map(Op::Release),
        1 => Just(Op::RestartWriter),
    ]
}

/// What a reader should know, kept apart from the store.
struct ModelReader {
    reader: Reader,
    /// Incarnation of the slot it connected to.
    incarnation: usize,
    last_seq: u64,
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 300, max_shrink_iters: 2000, ..ProptestConfig::default() })]

    // Verifies SR-1.
    #[test]
    fn store_matches_the_reference_model(ops in proptest::collection::vec(op(), 1..80)) {
        let dir = TestDir::new("model");
        let config = WriterConfig::new(CAPACITY, MAX_READERS as u32);
        let mut writer = Some(Writer::create(dir.path(), "/m", &HASH, config).unwrap());
        // Per incarnation: last published (seq, stamp, bytes).
        let mut published: Vec<Option<(u64, i64, Vec<u8>)>> = vec![None];
        let mut readers: Vec<ModelReader> = Vec::new();

        for op in ops {
            let incarnation = published.len() - 1;
            match op {
                Op::Set(ref bytes, stamp) | Op::LoanAndCommit(ref bytes, stamp) => {
                    let w = writer.as_mut().unwrap();
                    let before = w.seq();
                    let result = if matches!(op, Op::Set(..)) {
                        w.set(bytes, stamp)
                    } else {
                        w.loan(bytes.len()).map(|mut loan| {
                            loan.copy_from_slice(bytes);
                            loan.commit(stamp)
                        })
                    };
                    if bytes.len() > CAPACITY {
                        let rejected = matches!(result, Err(Error::PayloadTooLarge { .. }));
                        prop_assert!(rejected);
                        prop_assert_eq!(w.seq(), before);
                    } else {
                        // With readers + 2 buffers publishing can never fail.
                        prop_assert_eq!(result.unwrap(), before + 1);
                        published[incarnation] = Some((before + 1, stamp, bytes.clone()));
                    }
                }
                Op::LoanAndDrop(len) => {
                    let w = writer.as_mut().unwrap();
                    let before = w.seq();
                    match w.loan(len) {
                        Ok(mut loan) => {
                            prop_assert!(len <= CAPACITY);
                            loan.fill(0x5A);
                        }
                        Err(Error::PayloadTooLarge { .. }) => prop_assert!(len > CAPACITY),
                        Err(other) => prop_assert!(false, "unexpected {other}"),
                    }
                    prop_assert_eq!(w.seq(), before);
                }
                Op::Connect => {
                    let live = readers.iter().filter(|r| r.incarnation == incarnation).count();
                    match Reader::connect(dir.path(), "/m", &HASH) {
                        Ok(reader) => {
                            prop_assert!(live < MAX_READERS);
                            prop_assert!(reader.writer_alive());
                            readers.push(ModelReader { reader, incarnation, last_seq: 0 });
                        }
                        Err(Error::TooManyReaders) => prop_assert_eq!(live, MAX_READERS),
                        Err(other) => prop_assert!(false, "unexpected {other}"),
                    }
                }
                Op::Disconnect(i) => {
                    if i < readers.len() {
                        readers.remove(i);
                    }
                }
                Op::Get(i) => {
                    if let Some(r) = readers.get_mut(i) {
                        let expected = published[r.incarnation].clone();
                        let got = r.reader.get().map(|s| (s.seq(), s.stamp(), s.bytes().to_vec()));
                        prop_assert_eq!(&got, &expected);
                        if let Some((seq, ..)) = &got {
                            r.last_seq = *seq;
                        }
                        prop_assert_eq!(r.reader.seq(), r.last_seq);
                        prop_assert_eq!(r.reader.pinned_buffer().is_some(), got.is_some());
                    }
                }
                Op::Updated(i) => {
                    if let Some(r) = readers.get(i) {
                        let newest = published[r.incarnation].as_ref().map_or(0, |p| p.0);
                        prop_assert_eq!(r.reader.updated(), newest != r.last_seq);
                        prop_assert_eq!(r.reader.writer_alive(), r.incarnation == incarnation);
                    }
                }
                Op::Release(i) => {
                    if let Some(r) = readers.get_mut(i) {
                        r.reader.release();
                        prop_assert_eq!(r.reader.pinned_buffer(), None);
                    }
                }
                Op::RestartWriter => {
                    drop(writer.take());
                    writer = Some(Writer::create(dir.path(), "/m", &HASH, config).unwrap());
                    published.push(None);
                }
            }
        }
        // Whatever happened, every reader can still read what its slot last held.
        for r in &mut readers {
            let expected = published[r.incarnation].clone();
            let got = r.reader.get().map(|s| (s.seq(), s.stamp(), s.bytes().to_vec()));
            prop_assert_eq!(got, expected);
        }
        drop(readers);
        drop(writer);
    }
}
