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

//! The slots the gateway writes, shaped as `crom` shapes every written topic (D-85): they
//! start small and are made again, larger, when a message does not fit or no buffer is
//! free. Made again is a new writer of the topic, with a new name, which readers find as
//! any writer that comes; the old one goes.

use crate::gateway::GATEWAY_WRITER;
use crom::shape::{Capacity, Class, Shape};
use crom::Options;
use crom_shm::integrity::Check;
use crom_shm::{HistoryWriter, Writer};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

/// The most a message from outside may take when its type does not say less: what makes
/// a slot grow comes from the network, and must not take the memory of the machine.
pub(crate) const MAX_INBOUND_MESSAGE: usize = 64 << 20;

static NEXT: AtomicU64 = AtomicU64::new(0);

/// The largest a message can be, from the `limit` of the record of the endpoint of this
/// machine (0 when its type is not bounded): that, or [`MAX_INBOUND_MESSAGE`].
pub(crate) fn limit(record_limit: u64) -> usize {
    match usize::try_from(record_limit) {
        Ok(0) | Err(_) => MAX_INBOUND_MESSAGE,
        Ok(limit) => limit.min(MAX_INBOUND_MESSAGE),
    }
}

// A name no gateway used before: readers know a writer by it.
fn writer_name() -> String {
    format!("{GATEWAY_WRITER}-{}-{}", std::process::id(), NEXT.fetch_add(1, Ordering::Relaxed))
}

/// A topic the gateway writes into.
pub(crate) struct GatewaySlot {
    base: PathBuf,
    topic: String,
    type_hash: [u8; 32],
    shape: Shape,
    // The most its history may take, in bytes: a topic of large messages keeps fewer.
    history_bytes: u64,
    // How many messages its readers asked it to keep: what it keeps again when it grows, while
    // they fit in `history_bytes` (a component's writer keeps its bytes instead, D-85).
    depth: u32,
    // Who it is among the writers of its topic; the slots it moves to keep it (`<id>_<n>`).
    id: String,
    grown: u32,
    writer: Writer,
    history: Option<HistoryWriter>,
    // Messages lost before the next one: a gap in its numbers, which readers count (D-175).
    lost: u64,
}

impl GatewaySlot {
    /// A slot of class `class` for messages of `capacity` bytes to start with and `limit`
    /// at most (see [`limit`]), keeping the last `history` (the class decides if 0)
    /// while they fit in `history_bytes`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn create(
        base: &Path,
        topic: &str,
        type_hash: &[u8; 32],
        class: Class,
        capacity: u64,
        limit: usize,
        history: u32,
        history_bytes: u64,
    ) -> Result<Self, crom_shm::Error> {
        let limit = limit.max(1);
        let bytes = usize::try_from(capacity).unwrap_or(usize::MAX).clamp(1, limit);
        let capacity = Capacity { bytes, known: false, limit: Some(limit) };
        let options = Options { history, ..Options::default() };
        // Never fixed: the gateway is not on a real-time path.
        let shape = Shape::new(class, capacity, &options, topic)
            .map_err(|_| crom_shm::Error::InvalidConfig("the shape of a gateway slot"))?;
        let depth = shape.history;
        let shape = bounded(shape, history_bytes);
        let id = writer_name();
        let (writer, history) = open(base, topic, &id, type_hash, &shape)?;
        Ok(GatewaySlot {
            base: base.to_path_buf(),
            topic: topic.to_string(),
            type_hash: *type_hash,
            shape,
            history_bytes,
            depth,
            id,
            grown: 0,
            writer,
            history,
            lost: 0,
        })
    }

    /// Who it is among the writers of its topic, whatever slot it moved to: what names the
    /// reply topic of the gateway as a client of a service (D-171).
    pub(crate) fn writer_id(&self) -> &str {
        &self.id
    }

    /// Tells its readers that `n` messages were lost before the next one it publishes: its
    /// numbers skip them, and every reader of its history counts them as it counts what was
    /// overwritten (D-171 rule 2, D-175).
    pub(crate) fn lose(&mut self, n: u64) {
        self.lost = self.lost.saturating_add(n);
    }

    /// Publishes what `fill` writes into a buffer of `len` bytes, if it says it did.
    /// `Ok(None)` when it did not: nothing is published. With `check_topic` (what the topic is
    /// in the checks), the message is checked as it is published (D-110).
    pub(crate) fn publish(
        &mut self,
        len: usize,
        stamp: i64,
        check_topic: Option<u32>,
        fill: impl FnOnce(&mut [u8]) -> bool,
    ) -> Result<Option<u64>, crom_shm::Error> {
        let mut fill = Some(fill);
        // What was lost is a gap before this message, published or not.
        self.writer.skip(std::mem::take(&mut self.lost));
        loop {
            let number = self.writer.seq() + 1;
            let grown = match self.writer.loan(len) {
                Ok(mut loan) => {
                    let Some(fill) = fill.take() else { return Ok(None) };
                    if !fill(&mut loan) {
                        return Ok(None);
                    }
                    let check = check_topic.map_or(Check::NONE, |topic| Check::of(topic, number, stamp, &loan));
                    let seq = loan.commit_checked(stamp, check);
                    if let Some(history) = &self.history {
                        // After the topic took it: when it did, and its header check (D-166).
                        let mono = self.writer.written_at();
                        let (meta, skipped) = (self.writer.header_check(seq, mono), self.writer.skipped());
                        let written = crom_shm::Written { mono, meta, skipped };
                        let _ = history.push_checked(self.writer.published(), seq, stamp, check, written);
                    }
                    return Ok(Some(seq));
                }
                Err(e) => self.shape.grow_for(&e).ok_or(e)?,
            };
            self.reshape(grown)?;
        }
    }

    #[cfg(test)]
    pub(crate) fn set(&mut self, bytes: &[u8], stamp: i64) -> Result<u64, crom_shm::Error> {
        let published = self.publish(bytes.len(), stamp, None, |buffer| {
            buffer.copy_from_slice(bytes);
            true
        })?;
        published.ok_or(crom_shm::Error::NotFound)
    }

    // A new writer of the topic, of the shape `shape`, numbering after this one.
    fn reshape(&mut self, shape: Shape) -> Result<(), crom_shm::Error> {
        // As many as its readers asked for, not the bytes it kept: grown for a larger message it
        // would keep fewer, none past two, and a drain would lose in silence what came (D-175).
        let shape = bounded(Shape { history: self.depth, ..shape }, self.history_bytes);
        // The same writer to its readers, as a component's writer that grows is.
        let slot = format!("{}_{}", self.id, self.grown + 1);
        let (mut writer, history) = open(&self.base, &self.topic, &slot, &self.type_hash, &shape)?;
        self.grown += 1;
        writer.take_over(&self.writer);
        // What the old slot kept goes on in the new one, as a component's writer that grows
        // carries it: its readers never lose what they had not read of the old one.
        if let (Some(old), Some(new)) = (&self.history, &history) {
            new.carry(old, &self.writer, &writer);
        }
        // The old one closes as it is dropped: its readers see it go.
        self.writer = writer;
        self.history = history;
        self.shape = shape;
        Ok(())
    }

    #[cfg(test)]
    pub(crate) fn capacity(&self) -> usize {
        self.writer.capacity()
    }
}

// No more history than fits in `bytes`, and none below two messages (the latest is the slot).
fn bounded(shape: Shape, bytes: u64) -> Shape {
    let fit = bytes / (shape.capacity.max(1) as u64);
    let history = u64::from(shape.history).min(fit);
    Shape { history: if history >= 2 { history as u32 } else { 0 }, ..shape }
}

fn open(
    base: &Path,
    topic: &str,
    id: &str,
    type_hash: &[u8; 32],
    shape: &Shape,
) -> Result<(Writer, Option<HistoryWriter>), crom_shm::Error> {
    // What a gateway that died left in the topic goes, as a component does with its own.
    for other in crom_shm::writers(base, topic)? {
        if crom_core::endpoint::is_gateway(&other) {
            if let Ok(slot) = crom_shm::slot_name(topic, &other) {
                let _ = crom_shm::remove_stale(base, &slot);
            }
        }
    }
    let slot = crom_shm::slot_name(topic, id)?;
    let (writer, history) = shape.create(base, &slot, type_hash)?;
    writer.announce();
    Ok((writer, history))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crom_shm::Reader;

    const HASH: [u8; 32] = [7; 32];

    fn dir(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("cromd-slot-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn a_message_that_does_not_fit_goes_in_a_larger_slot_numbered_after() {
        let base = dir("grow");
        let mut slot = GatewaySlot::create(&base, "/t", &HASH, Class::Topic, 16, 1000, 0, 1 << 20).unwrap();
        assert_eq!(slot.set(b"small", 1).unwrap(), 1);
        let first = crom_shm::writers(&base, "/t").unwrap();
        let big = vec![9u8; 100];
        assert_eq!(slot.set(&big, 2).unwrap(), 2);
        assert!(slot.capacity() >= 100);
        let now = crom_shm::writers(&base, "/t").unwrap();
        assert_eq!(now.len(), 1);
        assert_ne!(now, first);
        assert!(now.iter().all(|w| crom_core::endpoint::is_gateway(w)));
        // Still the same writer to whoever reads it.
        assert_eq!(crom_core::endpoint::lineage(&now[0]), crom_core::endpoint::lineage(&first[0]));
        assert_eq!(crom_core::endpoint::lineage(&now[0]), slot.writer_id());
        let mut reader = Reader::connect(&base, &crom_shm::slot_name("/t", &now[0]).unwrap(), &HASH).unwrap();
        let sample = reader.get().unwrap();
        assert_eq!((sample.seq(), sample.bytes()), (2, &big[..]));
        std::fs::remove_dir_all(&base).unwrap();
    }

    #[test]
    fn a_message_larger_than_the_limit_is_refused_and_changes_nothing() {
        let base = dir("limit");
        let mut slot = GatewaySlot::create(&base, "/t", &HASH, Class::Topic, 16, 1000, 0, 1 << 20).unwrap();
        let first = crom_shm::writers(&base, "/t").unwrap();
        assert!(matches!(slot.set(&[1; 1001], 1), Err(crom_shm::Error::PayloadTooLarge { .. })));
        assert_eq!(crom_shm::writers(&base, "/t").unwrap(), first);
        assert_eq!(slot.set(&[2; 1000], 2).unwrap(), 1);
        assert_eq!(slot.capacity(), 1000, "up to the limit, not past it");
        std::fs::remove_dir_all(&base).unwrap();
    }

    #[test]
    fn a_fill_that_fails_publishes_nothing() {
        let base = dir("fail");
        let mut slot = GatewaySlot::create(&base, "/t", &HASH, Class::Topic, 16, 1000, 0, 1 << 20).unwrap();
        assert_eq!(slot.publish(4, 1, None, |_| false).unwrap(), None);
        assert_eq!(slot.set(b"ok", 2).unwrap(), 1, "no gap");
        std::fs::remove_dir_all(&base).unwrap();
    }

    #[test]
    fn what_is_lost_before_a_message_is_counted_by_the_readers_of_its_history() {
        let base = dir("lose");
        let mut slot = GatewaySlot::create(&base, "/t", &HASH, Class::Topic, 16, 1000, 8, 1 << 20).unwrap();
        assert_eq!(slot.set(b"one", 1).unwrap(), 1);
        let writer = crom_shm::writers(&base, "/t").unwrap().remove(0);
        let name = crom_shm::slot_name("/t", &writer).unwrap();
        let path = crom_shm::history_path(&base, &name).unwrap();
        let mut history = crom_shm::HistoryReader::open(&path, true).unwrap().unwrap();
        slot.lose(2);
        slot.lose(1);
        assert_eq!(slot.set(b"two", 2).unwrap(), 5);
        // A fill that fails publishes nothing, and the loss is still before the next one.
        slot.lose(1);
        assert_eq!(slot.publish(3, 3, None, |_| false).unwrap(), None);
        assert_eq!(slot.set(b"three", 4).unwrap(), 7);
        let mut got = Vec::new();
        let lost = history.read(|p| got.push((p.seq, p.lost)));
        assert_eq!(got, [(1, 0), (5, 3), (7, 1)]);
        assert_eq!(lost, 4);
        // Grown to a new slot, the gap goes with the numbering.
        slot.lose(2);
        assert_eq!(slot.set(&[7; 100], 5).unwrap(), 10);
        std::fs::remove_dir_all(&base).unwrap();
    }

    #[test]
    fn a_slot_that_grows_keeps_as_many_messages_as_its_readers_asked_for() {
        let base = dir("depth");
        let mut slot = GatewaySlot::create(&base, "/t", &HASH, Class::Topic, 4096, 1 << 20, 10, 8 << 20).unwrap();
        assert_eq!(slot.shape.history, 10);
        // Sixteen times larger: still ten, they fit in the bytes it may take.
        slot.set(&vec![1u8; 40 << 10], 1).unwrap();
        assert_eq!((slot.shape.history, slot.capacity()), (10, 64 << 10));
        assert!(slot.history.is_some());
        // Past what fits, fewer; below two, none.
        slot.set(&vec![2u8; 1 << 20], 2).unwrap();
        assert_eq!(slot.shape.history, 8);
        let mut tight = GatewaySlot::create(&base, "/u", &HASH, Class::Topic, 16, 1 << 20, 10, 1 << 16).unwrap();
        tight.set(&vec![3u8; 40 << 10], 1).unwrap();
        assert!(tight.history.is_none());
        std::fs::remove_dir_all(&base).unwrap();
    }

    #[test]
    fn the_history_takes_no_more_than_its_bytes() {
        let shape = |capacity, history| Shape {
            capacity,
            buffers: 4,
            readers: 64,
            history,
            fixed: false,
            limit: None,
            known: false,
            valid_for: None,
        };
        assert_eq!(bounded(shape(1024, 100), 64 * 1024).history, 64);
        assert_eq!(bounded(shape(1024, 10), 64 * 1024).history, 10);
        // Fewer than two is none: the latest is the slot itself.
        assert_eq!(bounded(shape(40 * 1024, 10), 64 * 1024).history, 0);
        assert_eq!(bounded(shape(1, 0), 1 << 20).history, 0);
    }

    #[test]
    fn the_limit_is_what_the_record_says_or_what_may_come_from_outside() {
        assert_eq!(limit(52), 52);
        assert_eq!(limit(0), MAX_INBOUND_MESSAGE);
        assert_eq!(limit(u64::MAX), MAX_INBOUND_MESSAGE);
    }

    #[test]
    fn two_gateways_never_share_a_name() {
        let (a, b) = (writer_name(), writer_name());
        assert_ne!(a, b);
        assert!(crom_core::endpoint::is_gateway(&a) && crom_core::endpoint::is_gateway(&b));
    }
}
