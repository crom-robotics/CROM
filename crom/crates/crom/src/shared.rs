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

//! The latest state of something, between the activities of a component (D-87): one
//! writer, up to [`MAX_READERS`] readers, and nobody ever waits.
//!
//! The protocol of the topics ([`crom_shm::protocol`], model checked): `readers + 2`
//! buffers; the writer fills one that is neither the latest nor pinned by a reader and
//! makes it the latest; a reader pins the latest, takes its copy and lets it go. The
//! buffers are atomic words ([`crate::words`]): no `unsafe`. A reader in the cycles of an
//! activity takes its copy when the cycle begins, and it holds still for the whole step.

use crate::error::Error;
use crate::io::Message;
use crate::run::{Port, PortState};
use crate::words::Words;
use crate::Owner;
use crom_shm::protocol::{self, AtomicU64};
use std::sync::atomic::{AtomicBool, Ordering::SeqCst};
use std::sync::{Arc, Mutex, OnceLock};

/// Readers one shared state can have.
pub const MAX_READERS: usize = 16;
const BUFFERS: usize = MAX_READERS + 2;

struct Inner {
    name: Arc<str>,
    capacity: usize,
    latest: AtomicU64,
    hazards: [AtomicU64; MAX_READERS],
    // Readers registered: the writer looks at their hazards and at `readers + 2` buffers,
    // each made before it counts.
    readers: AtomicU64,
    registering: Mutex<()>,
    buffers: Box<[OnceLock<Words>]>,
    writer: AtomicBool,
}

impl Inner {
    fn new(name: &str, capacity: usize) -> Arc<Self> {
        let buffers: Box<[OnceLock<Words>]> = (0..BUFFERS).map(|_| OnceLock::new()).collect();
        // The two the writer needs from the start; one more per reader as it comes.
        for buffer in &buffers[..2] {
            let _ = buffer.set(Words::new(capacity));
        }
        Arc::new(Inner {
            name: name.into(),
            capacity,
            latest: AtomicU64::new(0),
            hazards: std::array::from_fn(|_| AtomicU64::new(protocol::NO_HAZARD)),
            readers: AtomicU64::new(0),
            registering: Mutex::new(()),
            buffers,
            writer: AtomicBool::new(false),
        })
    }

    // A buffer is made before the writer or a reader can use it: `None` would be a bug, and
    // is an error, not a panic (Aud-13).
    fn buffer(&self, idx: u32) -> Option<&Words> {
        self.buffers.get(idx as usize)?.get()
    }

    fn seq(&self) -> u64 {
        protocol::seq_of(self.latest.load(SeqCst))
    }

    fn take_writer(&self) -> Result<(), Error> {
        if self.writer.swap(true, SeqCst) {
            return Err(Error::Argument(format!("shared state '{}' already has its writer", self.name)));
        }
        Ok(())
    }

    // A reader slot, with its buffer made, registered before its first hazard (what the
    // protocol asks).
    fn register(&self) -> Result<usize, Error> {
        let _one_at_a_time = self.registering.lock().unwrap_or_else(|e| e.into_inner());
        let slot = usize::try_from(self.readers.load(SeqCst)).unwrap_or(MAX_READERS);
        if slot >= MAX_READERS {
            return Err(Error::Argument(format!(
                "shared state '{}' has {MAX_READERS} readers already, as many as it can",
                self.name
            )));
        }
        let _ = self.buffers[slot + 2].set(Words::new(self.capacity));
        self.readers.store(slot as u64 + 1, SeqCst);
        Ok(slot)
    }

    // Makes `bytes` the latest, as number `seq`. Never waits.
    fn publish(&self, seq: u64, bytes: &[u8]) -> Result<(), Error> {
        if bytes.len() > self.capacity {
            return Err(Error::TooLarge { topic: self.name.to_string(), len: bytes.len(), capacity: self.capacity });
        }
        let readers = usize::try_from(self.readers.load(SeqCst)).unwrap_or(MAX_READERS).min(MAX_READERS);
        let latest = protocol::idx_of(self.latest.load(SeqCst));
        let mut busy = [0u64; protocol::busy_words(BUFFERS as u32)];
        // readers + 2 buffers always leave one free (wait-free); if not, an error says it.
        let idx = protocol::pick_free(readers as u32 + 2, latest, self.hazards[..readers].iter(), &mut busy)
            .ok_or(Error::Shm(crom_shm::Error::NoFreeBuffer))?;
        // Neither the latest nor pinned: nobody reads it until it is published.
        self.buffer(idx).ok_or(Error::Shm(crom_shm::Error::NoFreeBuffer))?.write(bytes);
        protocol::publish(&self.latest, seq, idx);
        Ok(())
    }

    // Copies the latest into `out`; its number, or `None` before the first.
    fn read(&self, slot: usize, out: &mut Vec<u8>) -> Option<u64> {
        let hazard = &self.hazards[slot];
        let word = protocol::pin(&self.latest, hazard)?;
        // Pinned: the writer does not touch it until it is let go.
        let read = self.buffer(protocol::idx_of(word)).map(|buffer| buffer.read_into(out));
        protocol::unpin(hazard);
        read.map(|()| protocol::seq_of(word))
    }
}

fn message_error(name: &str, e: crate::MessageError) -> Error {
    Error::Message { topic: name.to_string(), reason: e.0 }
}

pub(crate) fn adopt(had: &mut Option<Arc<Owner>>, owner: &Arc<Owner>, name: &str, what: &str) -> Result<(), Error> {
    match had {
        Some(had) if !Arc::ptr_eq(had, owner) => Err(Error::Activity {
            port: name.to_string(),
            what: format!("its {what} belongs to activity '{}', not to '{}'", had.name(), owner.name()),
        }),
        _ => {
            *had = Some(owner.clone());
            Ok(())
        }
    }
}

pub(crate) fn check(owner: &Option<Arc<Owner>>, name: &str) -> Result<(), Error> {
    owner.as_ref().map_or(Ok(()), |owner| owner.check(name))
}

/// A shared state of encoded messages: the bytes behind [`Shared`], for other languages.
#[derive(Clone)]
pub struct SharedBytes {
    inner: Arc<Inner>,
}

impl std::fmt::Debug for SharedBytes {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SharedBytes").field("name", &self.inner.name).field("seq", &self.inner.seq()).finish()
    }
}

impl SharedBytes {
    /// A shared state called `name` (what errors say) for messages of `capacity` bytes at
    /// most: its memory, `capacity` per buffer, is taken now and never grows.
    pub fn new(name: &str, capacity: usize) -> Self {
        SharedBytes { inner: Inner::new(name, capacity) }
    }

    /// Its name.
    pub fn name(&self) -> &str {
        &self.inner.name
    }

    /// Largest message, in bytes.
    pub fn capacity(&self) -> usize {
        self.inner.capacity
    }

    /// Its writer: there is one.
    pub fn writer(&self) -> Result<SharedBytesWriter, Error> {
        self.inner.take_writer()?;
        Ok(SharedBytesWriter { inner: self.inner.clone(), seq: 0, owner: None })
    }

    /// One more reader (at most [`MAX_READERS`]).
    pub fn reader(&self) -> Result<SharedBytesReader, Error> {
        let slot = self.inner.register()?;
        let copy = Vec::with_capacity(self.inner.capacity.div_ceil(8) * 8);
        Ok(SharedBytesReader { inner: self.inner.clone(), slot, copy, seq: 0, frozen: false })
    }
}

/// The writer of a [`SharedBytes`].
pub struct SharedBytesWriter {
    inner: Arc<Inner>,
    seq: u64,
    owner: Option<Arc<Owner>>,
}

impl std::fmt::Debug for SharedBytesWriter {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SharedBytesWriter").field("name", &self.inner.name).field("seq", &self.seq).finish()
    }
}

impl SharedBytesWriter {
    /// Makes `bytes` the latest. Returns its number. Never waits; one larger than the
    /// capacity is [`Error::TooLarge`], and nothing changes.
    pub fn publish(&mut self, bytes: &[u8]) -> Result<u64, Error> {
        check(&self.owner, &self.inner.name)?;
        self.inner.publish(self.seq + 1, bytes)?;
        self.seq += 1;
        Ok(self.seq)
    }
}

/// A reader of a [`SharedBytes`].
pub struct SharedBytesReader {
    inner: Arc<Inner>,
    slot: usize,
    copy: Vec<u8>,
    seq: u64,
    frozen: bool,
}

impl std::fmt::Debug for SharedBytesReader {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SharedBytesReader").field("name", &self.inner.name).field("seq", &self.seq).finish()
    }
}

impl SharedBytesReader {
    /// The latest message, `None` before the first. Inside a cycle of an activity it is
    /// the one there was when the cycle began. Valid until the next call.
    pub fn get(&mut self) -> Option<&[u8]> {
        if !self.frozen {
            self.refresh();
        }
        (self.seq > 0).then_some(self.copy.as_slice())
    }

    /// The number of the message [`SharedBytesReader::get`] gives (0: none yet).
    pub fn seq(&self) -> u64 {
        self.seq
    }

    fn refresh(&mut self) {
        if self.inner.seq() != self.seq {
            if let Some(seq) = self.inner.read(self.slot, &mut self.copy) {
                self.seq = seq;
            }
        }
    }
}

/// The latest value of something, between the activities of a component: one writer,
/// up to [`MAX_READERS`] readers, and nobody ever waits (D-87).
///
/// ```ignore
/// let target = crom::Shared::new("target", Twist::default())?;
/// plan.step((cmd_vel, target.writer()?), |_, (cmd_vel, target)| { *target.write() = ...; target.publish().map(|_| ()) })?;
/// control.step((motors, target.reader()?), |_, (motors, target)| { if let Some(t) = target.get()? { ... } Ok(()) })?;
/// ```
///
/// The writer has its own copy to change ([`SharedWriter::write`], which keeps what it
/// last published) and makes it seen with [`SharedWriter::publish`]. A reader in a step
/// sees the value there was when its cycle began, unchanged until the step ends. Its memory
/// is taken when it is made and never grows: every value of its type fits, or values of
/// the size given with [`Shared::with_capacity`]. Given to a step, the writer belongs to that
/// activity: publishing from anywhere else while it runs is [`Error::Activity`].
#[derive(Debug)]
pub struct Shared<T> {
    bytes: SharedBytes,
    prototype: T,
}

fn encoded<T: Message>(name: &str, value: &T) -> Result<Vec<u8>, Error> {
    let mut bytes = Vec::new();
    value.encode(&mut bytes).map_err(|e| message_error(name, e))?;
    Ok(bytes)
}

impl<T: Message + Clone> Shared<T> {
    /// A shared state called `name`, starting from `prototype`, for any value of its type:
    /// as large as the largest message of the type. A type without one (a string or a
    /// sequence without a bound) needs [`Shared::with_capacity`]; the error says so.
    pub fn new(name: &str, prototype: T) -> Result<Self, Error> {
        let capacity = crate::types::room(name, T::TYPE, None)?;
        Self::with_capacity(name, prototype, capacity)
    }

    /// Like [`Shared::new`], for values that encode to `capacity` bytes at most.
    pub fn with_capacity(name: &str, prototype: T, capacity: usize) -> Result<Self, Error> {
        let size = encoded(name, &prototype)?.len();
        if size > capacity {
            return Err(Error::TooLarge { topic: name.to_string(), len: size, capacity });
        }
        Ok(Shared { bytes: SharedBytes::new(name, capacity), prototype })
    }

    /// Its name.
    pub fn name(&self) -> &str {
        self.bytes.name()
    }

    /// Its writer: there is one.
    pub fn writer(&self) -> Result<SharedWriter<T>, Error> {
        let raw = self.bytes.writer()?;
        let scratch = Vec::with_capacity(self.bytes.capacity());
        Ok(SharedWriter { raw, value: self.prototype.clone(), scratch })
    }

    /// One more reader (at most [`MAX_READERS`]).
    pub fn reader(&self) -> Result<SharedReader<T>, Error> {
        Ok(SharedReader { raw: self.bytes.reader()?, value: self.prototype.clone(), decoded: 0 })
    }
}

/// The writer of a [`Shared`].
#[derive(Debug)]
pub struct SharedWriter<T> {
    raw: SharedBytesWriter,
    value: T,
    scratch: Vec<u8>,
}

impl<T: Message> SharedWriter<T> {
    /// The writer's own copy, to change: what it last published (the prototype before).
    /// Nobody sees the changes until [`SharedWriter::publish`].
    pub fn write(&mut self) -> &mut T {
        &mut self.value
    }

    /// Makes the copy of [`SharedWriter::write`] the latest value. Returns its number.
    /// Never waits, allocates nothing; a value larger than the capacity is
    /// [`Error::TooLarge`], and nothing changes.
    pub fn publish(&mut self) -> Result<u64, Error> {
        check(&self.raw.owner, &self.raw.inner.name)?;
        self.scratch.clear();
        self.value.encode(&mut self.scratch).map_err(|e| message_error(&self.raw.inner.name, e))?;
        self.raw.publish(&self.scratch)
    }
}

/// A reader of a [`Shared`].
#[derive(Debug)]
pub struct SharedReader<T> {
    raw: SharedBytesReader,
    value: T,
    // The number of the message `value` holds.
    decoded: u64,
}

impl<T: Message> SharedReader<T> {
    /// The latest value, `None` before the first. Inside a cycle of an activity it is the
    /// one there was when the cycle began, the same for the whole step.
    pub fn get(&mut self) -> Result<Option<&T>, Error> {
        if self.raw.get().is_none() {
            return Ok(None);
        }
        if self.raw.seq != self.decoded {
            let raw = &self.raw;
            self.value.decode_into(&raw.copy).map_err(|e| message_error(&raw.inner.name, e))?;
            self.decoded = raw.seq;
        }
        Ok(Some(&self.value))
    }

    /// The number of the value [`SharedReader::get`] gives (0: none yet).
    pub fn seq(&self) -> u64 {
        self.raw.seq
    }
}

// Shared states take part in the cycles of an activity, like inputs and outputs: a reader
// takes its copy as the cycle begins.
impl<T: Message> Port for SharedReader<T> {
    fn port_kind(&self) -> &'static str {
        "shared reader"
    }

    fn begin_cycle(&mut self, now: crate::Time) -> Result<PortState, Error> {
        self.raw.begin_cycle(now)
    }

    fn end_cycle(&mut self) {
        self.raw.end_cycle();
    }

    fn port_topic(&self) -> &str {
        &self.raw.inner.name
    }
}

impl Port for SharedBytesReader {
    fn port_kind(&self) -> &'static str {
        "shared reader"
    }

    fn begin_cycle(&mut self, _now: crate::Time) -> Result<PortState, Error> {
        self.frozen = false;
        self.refresh();
        self.frozen = true;
        Ok(PortState::Ready)
    }

    fn end_cycle(&mut self) {
        self.frozen = false;
    }

    fn port_topic(&self) -> &str {
        &self.inner.name
    }
}

impl<T: Message> Port for SharedWriter<T> {
    fn port_kind(&self) -> &'static str {
        "shared writer"
    }

    fn begin_cycle(&mut self, _now: crate::Time) -> Result<PortState, Error> {
        Ok(PortState::Ready)
    }

    fn end_cycle(&mut self) {}

    fn port_topic(&self) -> &str {
        &self.raw.inner.name
    }

    fn adopt(&mut self, owner: &Arc<Owner>) -> Result<(), Error> {
        self.raw.adopt(owner)
    }
}

impl Port for SharedBytesWriter {
    fn port_kind(&self) -> &'static str {
        "shared writer"
    }

    fn begin_cycle(&mut self, _now: crate::Time) -> Result<PortState, Error> {
        Ok(PortState::Ready)
    }

    fn end_cycle(&mut self) {}

    fn port_topic(&self) -> &str {
        &self.inner.name
    }

    fn adopt(&mut self, owner: &Arc<Owner>) -> Result<(), Error> {
        adopt(&mut self.owner, owner, &self.inner.name, "writer")
    }
}
