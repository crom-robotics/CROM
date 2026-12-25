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

use crate::error::Error;
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};

/// The most memory one shared state or mailbox of bytes takes, all its buffers or cells
/// together: 1 GiB. Unlike a slot, whose pages are mapped as they are used (5.8), it is taken
/// and written when made; what is larger is kept by the program (`kept`, D-145), not in bytes.
pub const MAX_EXCHANGE_BYTES: usize = 1 << 30;

/// The memory `count` buffers of `size` bytes (whole words) and `extra` bytes more each take,
/// or an argument refused saying why: more than [`MAX_EXCHANGE_BYTES`] (or than any machine
/// holds) for the `what` called `name`.
pub(crate) fn room(what: &str, name: &str, count: usize, size: usize, extra: usize) -> Result<usize, Error> {
    let each = size.div_ceil(8).checked_mul(8).and_then(|words| words.checked_add(extra));
    let total = each.and_then(|each| each.checked_mul(count)).filter(|&total| total <= MAX_EXCHANGE_BYTES);
    total.ok_or_else(|| {
        Error::Argument(format!(
            "{what} '{name}' would take more than the {MAX_EXCHANGE_BYTES} bytes one can take ({count} of {size} \
             bytes); a larger value is kept by the program (kept)"
        ))
    })
}

/// `count` items made by `make`, each of which may fail, or `None` if the memory is refused.
pub(crate) fn try_boxed<T>(count: usize, mut make: impl FnMut(usize) -> Option<T>) -> Option<Box<[T]>> {
    let mut items = Vec::new();
    items.try_reserve_exact(count).ok()?;
    for i in 0..count {
        items.push(make(i)?);
    }
    Some(items.into_boxed_slice())
}

/// What the system refused to give the `what` called `name`.
pub(crate) fn refused(what: &str, name: &str) -> Error {
    Error::Argument(format!("{what} '{name}': the system refused the memory it takes"))
}

/// A buffer of `capacity` bytes (rounded up to whole words) and the length of what it holds.
pub(crate) struct Words {
    len: AtomicU64,
    words: Box<[AtomicU64]>,
}

impl Words {
    /// Its memory, or `None` if the system refuses it. The caller checked its [`room`].
    pub(crate) fn new(capacity: usize) -> Option<Self> {
        Some(Words { len: AtomicU64::new(0), words: try_boxed(capacity.div_ceil(8), |_| Some(AtomicU64::new(0)))? })
    }

    /// One that holds no bytes (of what the program keeps, D-145): no memory to refuse.
    pub(crate) fn empty() -> Self {
        Words { len: AtomicU64::new(0), words: Box::new([]) }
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

#[cfg(test)]
mod tests {
    use super::*;

    fn refused_text(r: Result<usize, Error>) -> String {
        match r {
            Err(Error::Argument(why)) => why,
            other => panic!("not refused: {other:?}"),
        }
    }

    #[test]
    fn the_room_of_an_exchange_is_counted_in_whole_words_up_to_its_bound() {
        assert_eq!(room("mailbox", "m", 3, 5, 0).unwrap(), 24);
        assert_eq!(room("mailbox", "m", 3, 0, 40).unwrap(), 120);
        assert_eq!(room("shared state", "s", 18, 0, 0).unwrap(), 0);
        assert_eq!(room("shared state", "s", 1, MAX_EXCHANGE_BYTES, 0).unwrap(), MAX_EXCHANGE_BYTES);
        assert_eq!(room("shared state", "s", 8, MAX_EXCHANGE_BYTES / 8, 0).unwrap(), MAX_EXCHANGE_BYTES);
    }

    #[test]
    fn more_than_the_bound_or_an_overflow_is_an_argument_refused_saying_why() {
        let why = refused_text(room("shared state", "s", 1, MAX_EXCHANGE_BYTES + 1, 0));
        assert!(why.contains("shared state 's'") && why.contains("1073741824 bytes") && why.contains("kept"), "{why}");
        // The extra bytes of each count.
        refused_text(room("mailbox", "m", 1, MAX_EXCHANGE_BYTES, 1));
        // Whatever overflows: the size rounded up, the extra added, the product.
        for (count, size, extra) in
            [(1, usize::MAX, 0), (1, usize::MAX - 7, 1), (3, usize::MAX / 2, 0), (usize::MAX, 8, 0)]
        {
            let why = refused_text(room("mailbox", "m", count, size, extra));
            assert!(why.contains(&format!("({count} of {size} bytes)")), "{why}");
        }
    }

    #[test]
    fn memory_the_system_refuses_is_none_not_an_abort() {
        // 2^61 words: no allocator gives it, and asking does not abort.
        assert!(Words::new(usize::MAX).is_none());
        assert!(try_boxed(usize::MAX, |_| Some(0u8)).is_none());
        // An item that cannot be made ends it.
        assert!(try_boxed(4, |i| (i < 2).then_some(i)).is_none());
        assert_eq!(&*try_boxed(3, Some).unwrap(), &[0, 1, 2]);
        assert_eq!(Words::new(9).unwrap().capacity(), 16);
        assert_eq!(Words::empty().capacity(), 0);
    }
}
