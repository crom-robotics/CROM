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

//! The shape of the memory of a written topic (D-85), decided here and nowhere else: how
//! large a message can be, how many buffers and readers it has room for, and how much of
//! its past it keeps.
//!
//! By default a slot is **elastic**: it starts as small as it can and its writer makes it
//! again, larger, when a message does not fit or no buffer is free (a new writer of the
//! same topic, which its readers find as any writer that comes). Declared **fixed**, it is
//! reserved whole from the start and never made again: what does not fit is an error. That
//! is what real time needs, since making a slot again reserves memory and makes system
//! calls.

use crate::component::Options;
use crate::Error;
use crom_shm::{HistoryWriter, Writer, WriterConfig};
use std::path::Path;

/// Bytes a message has room for when neither the program nor its type says how large it
/// can be. It grows when one does not fit.
pub const START_CAPACITY: usize = 4096;
/// Readers at once the writer never waits for, in an elastic slot to start with.
const START_WAIT_FREE: u32 = 2;
/// The same in a fixed slot, unless the program says.
const FIXED_WAIT_FREE: u32 = 8;

/// What a written topic is for: it says how much of its past it keeps unless the program
/// says otherwise.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Class {
    /// A topic: its latest value.
    Topic,
    /// The requests of a client: kept while the server is busy or not there yet.
    Requests,
    /// The answers of a server to one client, on a topic of its own (D-171): kept until it
    /// looks; as many as its own calls between two looks, whatever the others ask.
    Replies,
    /// What changed, told to whoever watches: parameter events, transitions of the life
    /// cycle. Nobody may miss one.
    Events,
    /// The news of a goal while it is pursued (action feedback).
    Feedback,
    /// Messages for people (`/rosout`): several in a row must all get through.
    Log,
    /// Where frames are (`/tf`): many broadcasters, each reader takes them all.
    Transforms,
}

impl Class {
    fn history(self) -> u32 {
        match self {
            Class::Topic => 0,
            Class::Requests => 16,
            Class::Replies => 16,
            Class::Events => 64,
            Class::Feedback => 32,
            Class::Log => 64,
            Class::Transforms => 100,
        }
    }
}

/// How large a message of a topic can be: declared, said by its type, or a start that
/// grows. `header` bytes go before every message (who asked, in a service).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capacity {
    /// Bytes to start with.
    pub bytes: usize,
    /// Whether it is known (declared or bounded by the type), not a start.
    pub known: bool,
    /// The largest any message can be, if something says: its type, when bounded. A
    /// larger one is not a message of the type, and never makes the slot grow.
    pub limit: Option<usize>,
}

/// The capacity of messages that the program declares `declared` bytes (0 if not), and
/// whose type has `largest` bytes at most (`None` if not bounded).
pub fn capacity(declared: usize, largest: Option<usize>, header: usize) -> Capacity {
    let limit = largest.map(|largest| largest.saturating_add(header));
    match (declared, limit) {
        (0, Some(limit)) => Capacity { bytes: limit, known: true, limit: Some(limit) },
        (0, None) => Capacity { bytes: START_CAPACITY + header, known: false, limit: None },
        (declared, limit) => Capacity { bytes: declared.saturating_add(header), known: true, limit },
    }
}

/// Buffers for `wait_free` readers that never make the writer wait. A fixed topic is of real
/// time: its writer helps its readers so that they never wait either (Aud-1), and each can
/// then hold two buffers.
fn buffers_for(wait_free: u32, fixed: bool) -> u32 {
    if fixed {
        wait_free.saturating_mul(2).saturating_add(2)
    } else {
        wait_free + 2
    }
}

/// The memory of a written topic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Shape {
    /// Largest message, in bytes.
    pub capacity: usize,
    /// Buffers: the readers at once the writer never waits for, and two.
    pub buffers: u32,
    /// Readers it admits.
    pub readers: u32,
    /// Messages before the latest one it keeps, for readers that drain.
    pub history: u32,
    /// Reserved whole and never made again.
    pub fixed: bool,
    /// The largest a message can be, if bounded: it never grows past it.
    pub limit: Option<usize>,
    /// Whether its capacity was declared or said by its type, not a start.
    pub known: bool,
    /// How long each message is good for after it is published (Aud-8).
    pub valid_for: Option<std::time::Duration>,
}

impl Shape {
    /// The shape of a topic of class `class` whose messages take up to `capacity`.
    pub fn new(class: Class, capacity: Capacity, options: &Options, topic: &str) -> Result<Shape, Error> {
        if options.fixed && !capacity.known {
            return Err(Error::Options {
                topic: topic.to_string(),
                reason: "fixed, and its type has no largest size: its capacity must be declared".to_string(),
            });
        }
        // Zero is legal: a topic nobody can read.
        let readers = options.max_readers;
        let wait_free = match options.wait_free_readers {
            0 if options.fixed => FIXED_WAIT_FREE,
            0 => START_WAIT_FREE,
            n => n,
        }
        .min(readers);
        let history = if options.history > 0 { options.history } else { class.history() };
        Ok(Shape {
            capacity: capacity.bytes,
            buffers: buffers_for(wait_free, options.fixed),
            readers,
            history,
            fixed: options.fixed,
            limit: capacity.limit,
            known: capacity.known,
            valid_for: options.valid_for,
        })
    }

    /// The shape of the reply topic of a client whose requests keep `kept` messages (D-171):
    /// as many answers as it can have requests waiting, and the notice of the requests its
    /// server lost before them (rule 2), if more than this one keeps.
    pub fn answering(self, kept: u64) -> Shape {
        let kept = u32::try_from(kept.saturating_add(1).min(crom_shm::MAX_HISTORY_DEPTH as u64)).unwrap_or(u32::MAX);
        Shape { history: self.history.max(kept), ..self }
    }

    /// Bytes it takes in the store: its slot and its history, with the formulas of the
    /// store itself (D-102).
    pub fn bytes(&self) -> u64 {
        let slot = if self.fixed {
            crom_shm::helped_slot_bytes(self.capacity, self.buffers, self.readers)
        } else {
            crom_shm::slot_bytes(self.capacity, self.buffers)
        }
        .unwrap_or(usize::MAX);
        let history = match self.history {
            0 => 0,
            n => crom_shm::history_bytes(self.capacity.max(1), n as usize).unwrap_or(usize::MAX),
        };
        (slot as u64).saturating_add(history as u64)
    }

    /// The most it can come to take: as it is if fixed; growing, at its largest message
    /// with a buffer for every reader. `None` when nothing bounds its messages.
    pub fn most_bytes(&self) -> Option<u64> {
        if self.fixed {
            return Some(self.bytes());
        }
        let largest = self.limit?.max(self.capacity).min(crom_shm::MAX_CAPACITY);
        // The history keeps its bytes, not its count (see `for_message`).
        let history = match self.history {
            0 => 0,
            n => (u128::from(n) * self.capacity as u128 / largest.max(1) as u128).max(1) as u32,
        };
        Some(Shape { capacity: largest, buffers: self.readers + 2, history, ..*self }.bytes())
    }

    /// What it takes once a real-time cycle fixes it (D-85); `None` when it cannot be
    /// fixed (its type has no largest size and no capacity was declared).
    pub fn realtime_bytes(&self) -> Option<u64> {
        self.fixed_for_realtime("").ok().map(|s| s.bytes())
    }

    /// The shape after a message of `len` bytes did not fit; `None` if fixed, or larger
    /// than any message can be.
    pub fn for_message(self, len: usize) -> Option<Shape> {
        // Nothing larger than the store takes, whatever the type says.
        let limit = self.limit.unwrap_or(usize::MAX).min(crom_shm::MAX_CAPACITY);
        if self.fixed || len > limit {
            return None;
        }
        let capacity = len.checked_next_power_of_two().unwrap_or(len).max(self.capacity.saturating_mul(2));
        let capacity = capacity.min(limit).max(len);
        // The history keeps its bytes, not its count: fewer of the larger messages fit.
        // The store keeps room for a few of the largest whatever this says.
        let history = match self.history {
            0 => 0,
            n => (u128::from(n) * self.capacity as u128 / capacity.max(1) as u128).max(1) as u32,
        };
        Some(Shape { capacity, history, ..self })
    }

    /// The shape after no buffer was free, every one being read; `None` if fixed or
    /// already with a buffer for every reader.
    pub fn for_readers(self) -> Option<Shape> {
        let most = self.readers + 2;
        (!self.fixed && self.buffers < most).then(|| Shape { buffers: (self.buffers * 2).min(most), ..self })
    }

    /// The fixed shape a real-time cycle needs (D-85, point 7): the largest message its
    /// type allows, or the capacity declared (or reached, if larger), and a buffer for
    /// each reader that may hold one at once. An error, saying what to declare, when
    /// nothing says how large a message can be.
    pub fn fixed_for_realtime(self, topic: &str) -> Result<Shape, Error> {
        if self.fixed {
            return Ok(self);
        }
        let capacity = match (self.limit, self.known) {
            (Some(limit), _) => limit.max(self.capacity),
            (None, true) => self.capacity,
            (None, false) => {
                return Err(Error::Options {
                    topic: topic.to_string(),
                    reason: "a real-time cycle uses it, and its type has no largest size: declare its \
                             capacity (Options::capacity), or make it fixed"
                        .to_string(),
                })
            }
        };
        // The readers it kept from waiting, at least as many as a fixed topic, now helped.
        let wait_free = self.buffers.saturating_sub(2).max(FIXED_WAIT_FREE.min(self.readers));
        let buffers = buffers_for(wait_free, true);
        // The history keeps its bytes (see `for_message`).
        let history = match self.history {
            0 => 0,
            n => (u128::from(n) * self.capacity as u128 / capacity.max(1) as u128).max(1) as u32,
        };
        Ok(Shape { capacity, buffers, history, fixed: true, ..self })
    }

    /// The shape that would take what failed in the store: a message that did not fit,
    /// or no free buffer. `None` when fixed, or the failure is not about room.
    pub fn grow_for(self, e: &crom_shm::Error) -> Option<Shape> {
        match e {
            crom_shm::Error::PayloadTooLarge { len, .. } => self.for_message(*len),
            crom_shm::Error::NoFreeBuffer => self.for_readers(),
            _ => None,
        }
    }

    /// How the store makes it.
    pub fn config(&self) -> WriterConfig {
        let config =
            WriterConfig::new(self.capacity, self.readers).with_buffers(self.buffers).valid_for(self.valid_for);
        if self.fixed {
            config.with_help()
        } else {
            config
        }
    }

    /// Makes the slot `slot` of this shape under `base`, with its history if it keeps one:
    /// the history is there before the slot is, so a reader that finds the slot finds it.
    pub fn create(
        &self,
        base: &Path,
        slot: &str,
        type_hash: &[u8; 32],
    ) -> Result<(Writer, Option<HistoryWriter>), crom_shm::Error> {
        match self.history {
            0 => Ok((Writer::create(base, slot, type_hash, self.config())?, None)),
            depth => {
                let (writer, history) =
                    Writer::create_with_history(base, slot, type_hash, self.config(), depth as usize)?;
                Ok((writer, Some(history)))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn options() -> Options {
        Options::default()
    }

    #[test]
    fn the_capacity_comes_from_what_is_declared_then_from_the_type_then_a_start() {
        assert_eq!(capacity(0, Some(52), 0), Capacity { bytes: 52, known: true, limit: Some(52) });
        assert_eq!(capacity(0, None, 16), Capacity { bytes: START_CAPACITY + 16, known: false, limit: None });
        assert_eq!(capacity(1000, Some(52), 16), Capacity { bytes: 1016, known: true, limit: Some(68) });
        assert_eq!(capacity(1000, None, 16), Capacity { bytes: 1016, known: true, limit: None });
    }

    #[test]
    fn an_elastic_slot_starts_small_and_grows_a_fixed_one_never() {
        let start = capacity(0, None, 0);
        let s = Shape::new(Class::Topic, start, &options(), "/t").unwrap();
        assert_eq!((s.capacity, s.buffers, s.readers, s.history, s.fixed), (START_CAPACITY, 4, 64, 0, false));
        assert_eq!(s.for_message(5000).unwrap().capacity, 8192);
        assert_eq!(s.for_message(100_000).unwrap().capacity, 131_072);
        assert_eq!(s.for_readers().unwrap().buffers, 8);
        // Growing keeps the bytes of the history, not the count.
        let kept = Shape::new(Class::Events, start, &options(), "/t").unwrap();
        assert_eq!((kept.capacity, kept.history), (START_CAPACITY, 64));
        assert_eq!(kept.for_message(5000).unwrap().history, 32);
        assert_eq!(kept.for_message(1 << 20).unwrap().history, 1);
        assert_eq!(s.for_message(5000).unwrap().history, 0, "none stays none");
        // Never past what any message of a bounded type can be, nor for a larger one.
        let small = capacity(16, Some(100), 0);
        let b = Shape::new(Class::Topic, small, &options(), "/t").unwrap();
        assert_eq!(b.for_message(40).unwrap().capacity, 64);
        assert_eq!(b.for_message(90).unwrap().capacity, 100);
        assert_eq!(b.for_message(101), None);
        // Up to what the store takes, and not past it.
        let most = crom_shm::MAX_CAPACITY;
        assert_eq!(s.for_message(most - 1).unwrap().capacity, most);
        assert_eq!(s.for_message(most + 1), None);
        assert_eq!(s.for_message(usize::MAX), None);
        // Never past a buffer for every reader.
        let few = Shape::new(Class::Topic, start, &Options { max_readers: 3, ..options() }, "/t").unwrap();
        assert_eq!(few.buffers, 4);
        assert_eq!(few.for_readers().unwrap().buffers, 5);
        assert_eq!(few.for_readers().unwrap().for_readers(), None);
        // Nobody may read it: the writer's two buffers, and never more.
        let none = Shape::new(Class::Topic, start, &Options { max_readers: 0, ..options() }, "/t").unwrap();
        assert_eq!((none.readers, none.buffers, none.for_readers()), (0, 2, None));

        let fixed = Options { fixed: true, ..options() };
        let f = Shape::new(Class::Topic, capacity(0, Some(52), 0), &fixed, "/t").unwrap();
        // Eight readers that never wait, and whose writer helps them: two buffers each.
        assert_eq!((f.capacity, f.buffers, f.fixed), (52, 18, true));
        assert!(f.config().help);
        assert!(!s.config().help);
        let one =
            Shape::new(Class::Topic, capacity(0, Some(52), 0), &Options { max_readers: 1, ..fixed }, "/t").unwrap();
        assert_eq!(one.buffers, 4);
        // Its bytes are what the store makes, help included.
        assert_eq!(f.bytes(), crom_shm::helped_slot_bytes(52, 18, 64).unwrap() as u64);
        assert_eq!((f.for_message(1000), f.for_readers()), (None, None));
        // Fixed and nothing says how large: refused, saying what to declare.
        let e = Shape::new(Class::Topic, start, &fixed, "/scan").unwrap_err().to_string();
        assert!(e.contains("/scan") && e.contains("capacity must be declared"), "{e}");
        let declared = Shape::new(Class::Topic, capacity(2048, None, 0), &fixed, "/scan").unwrap();
        assert_eq!(declared.capacity, 2048);
    }

    #[test]
    fn a_real_time_cycle_makes_a_shape_fixed_or_says_what_to_declare() {
        // Bounded: the largest message of the type, whatever it started with.
        let bounded = Shape::new(Class::Topic, capacity(16, Some(100), 0), &options(), "/t").unwrap();
        let f = bounded.fixed_for_realtime("/t").unwrap();
        assert_eq!((f.capacity, f.buffers, f.fixed), (100, 18, true));
        assert_eq!((f.for_message(101), f.for_readers()), (None, None));
        // Declared: what was declared, or what it grew to.
        let declared = Shape::new(Class::Topic, capacity(2048, None, 0), &options(), "/t").unwrap();
        assert_eq!(declared.fixed_for_realtime("/t").unwrap().capacity, 2048);
        let grown = declared.for_message(5000).unwrap();
        assert_eq!(grown.fixed_for_realtime("/t").unwrap().capacity, 8192);
        // Neither: refused, saying what to declare.
        let start = Shape::new(Class::Topic, capacity(0, None, 0), &options(), "/scan").unwrap();
        let e = start.fixed_for_realtime("/scan").unwrap_err().to_string();
        assert!(e.contains("/scan") && e.contains("declare its capacity"), "{e}");
        // Already fixed: as it is.
        let fixed =
            Shape::new(Class::Topic, capacity(64, None, 0), &Options { fixed: true, ..options() }, "/t").unwrap();
        assert_eq!(fixed.fixed_for_realtime("/t").unwrap(), fixed);
        // Few readers: no more buffers than they can hold; the history keeps its bytes.
        let few = Options { max_readers: 2, history: 8, ..options() };
        let small = Shape::new(Class::Topic, capacity(1024, None, 0), &few, "/t").unwrap();
        let f = small.for_message(1500).unwrap().fixed_for_realtime("/t").unwrap();
        assert_eq!((f.capacity, f.buffers, f.history), (2048, 6, 4));
    }

    #[test]
    fn what_a_topic_keeps_of_its_past_comes_from_its_class_unless_declared() {
        let c = capacity(0, None, 16);
        assert_eq!(Shape::new(Class::Topic, c, &options(), "/t").unwrap().history, 0);
        assert_eq!(Shape::new(Class::Requests, c, &options(), "/t").unwrap().history, 16);
        let replies = Shape::new(Class::Replies, c, &options(), "/t").unwrap();
        assert_eq!(replies.history, 16);
        // A client's reply topic keeps what its requests keep, when more; never past the store.
        assert_eq!((replies.answering(4).history, replies.answering(64).history), (16, 65), "room for a notice too");
        assert_eq!(replies.answering(u64::MAX).history as usize, crom_shm::MAX_HISTORY_DEPTH);
        let kept = |class| Shape::new(class, c, &options(), "/t").unwrap().history;
        assert_eq!(
            (kept(Class::Events), kept(Class::Feedback), kept(Class::Log), kept(Class::Transforms)),
            (64, 32, 64, 100)
        );
        let declared = Options { history: 3, ..options() };
        assert_eq!(Shape::new(Class::Replies, c, &declared, "/t").unwrap().history, 3);
        let waits = Options { wait_free_readers: 5, ..options() };
        assert_eq!(Shape::new(Class::Topic, c, &waits, "/t").unwrap().buffers, 7);
    }
}
