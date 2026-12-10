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

//! Encoded messages in atomic words, for what the threads of a process exchange without
//! locks (D-87): `Shared` and `Mailbox`. No `unsafe` anywhere: the protocols that keep a
//! writer and a reader apart (`crom_shm::protocol`, `crom_shm::ring`) are model checked,
//! and even if one of them were wrong, a reader would get wrong bytes, never undefined
//! behaviour. Room is fixed when made: a message that does not fit is refused, not grown.

use std::sync::atomic::{AtomicU64, Ordering::Relaxed};

/// A buffer of `capacity` bytes (rounded up to whole words) and the length of what it holds.
pub(crate) struct Words {
    len: AtomicU64,
    words: Box<[AtomicU64]>,
}

impl Words {
    pub(crate) fn new(capacity: usize) -> Self {
        Words { len: AtomicU64::new(0), words: (0..capacity.div_ceil(8)).map(|_| AtomicU64::new(0)).collect() }
    }

    /// Bytes it can hold.
    pub(crate) fn capacity(&self) -> usize {
        self.words.len() * 8
    }

    /// Writes `bytes`, or returns `false` if they do not fit. The caller owns the buffer
    /// now (its protocol says so); what makes the bytes seen is its publication after.
    pub(crate) fn write(&self, bytes: &[u8]) -> bool {
        if bytes.len() > self.capacity() {
            return false;
        }
        for (word, chunk) in self.words.iter().zip(bytes.chunks(8)) {
            let mut eight = [0u8; 8];
            eight[..chunk.len()].copy_from_slice(chunk);
            word.store(u64::from_le_bytes(eight), Relaxed);
        }
        self.len.store(bytes.len() as u64, Relaxed);
        true
    }

    /// Copies what it holds into `out` (cleared first; no allocation once `out` has the
    /// room). The caller's protocol says nobody writes it meanwhile.
    pub(crate) fn read_into(&self, out: &mut Vec<u8>) {
        let len = usize::try_from(self.len.load(Relaxed)).unwrap_or(usize::MAX).min(self.capacity());
        out.clear();
        for word in &self.words[..len.div_ceil(8)] {
            out.extend_from_slice(&word.load(Relaxed).to_le_bytes());
        }
        out.truncate(len);
    }
}
