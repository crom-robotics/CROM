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

//! Every interleaving of the ring of the black box (D-109): writers that come round onto
//! the oldest records while a reader reads. A record being written is waited for, never
//! taken for a bad one; what is read good is a record as it was written, whole.
//!
//! The fences between a reservation and its words (and between reading and looking at the
//! cursor again) are not told apart here: a record read while written over also fails its
//! CRC, which is the second guard. Taking them out does not fail this model.

#![cfg(loom)]

use crom_shm_verify::boxring::{append, read, resync, AtomicU64, Head, Read, HEAD};
use loom::sync::Arc;
use loom::thread;

// Four records of HEAD words fill it.
const WORDS: usize = 24;

struct Ring {
    cursor: AtomicU64,
    words: Vec<AtomicU64>,
}

fn head(n: u16) -> Head {
    Head { kind: n, level: 30, pid: 100 + u32::from(n), mono_ns: u64::from(n), wall_ns: 7, domain_ns: -1 }
}

// Good only as one of the records written, whole.
fn whole(got: &Read) {
    if let Read::Good(r, _) = got {
        let h = head(r.kind);
        assert!(r.kind <= 6 && r.bytes.is_empty(), "{r:?}");
        assert_eq!(
            (r.level, r.pid, r.mono_ns, r.wall_ns, r.domain_ns),
            (h.level, h.pid, h.mono_ns, h.wall_ns, h.domain_ns)
        );
    }
}

#[test]
fn writers_that_come_round_and_a_reader() {
    loom::model(|| {
        let ring = Arc::new(Ring { cursor: AtomicU64::new(0), words: (0..WORDS).map(|_| AtomicU64::new(0)).collect() });
        for n in 1..=4 {
            append(&ring.cursor, &ring.words, &head(n), &[]);
        }
        let writers: Vec<_> = [5u16, 6]
            .into_iter()
            .map(|n| {
                let ring = ring.clone();
                thread::spawn(move || append(&ring.cursor, &ring.words, &head(n), &[]))
            })
            .collect();
        // Where the first of them goes: the word of the first record.
        let new = read(&ring.cursor, &ring.words, 4 * HEAD);
        assert!(matches!(new, Read::NotYet | Read::Good(..)), "{new:?}");
        whole(&new);
        whole(&read(&ring.cursor, &ring.words, 0));
        let positions: Vec<u64> = writers.into_iter().map(|w| w.join().unwrap()).collect();
        assert_eq!(positions.iter().sum::<u64>(), 4 * HEAD + 5 * HEAD);
        // Both written: the first two records are gone, the rest read on, in order.
        assert_eq!(read(&ring.cursor, &ring.words, 0), Read::Bad);
        let mut at = resync(&ring.cursor, &ring.words, 0).expect("a good record");
        assert_eq!(at, 2 * HEAD);
        let mut kinds = Vec::new();
        while let Read::Good(r, next) = read(&ring.cursor, &ring.words, at) {
            kinds.push(r.kind);
            at = next;
        }
        assert_eq!(kinds.len(), 4);
        assert_eq!(&kinds[..2], &[3, 4]);
    });
}
