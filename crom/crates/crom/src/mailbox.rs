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

//! Notices between the activities of a component (D-87): any activity sends, the one
//! that holds the receiver takes them, in the order they were sent, each once. Sending
//! never waits: a full mailbox says so, and nothing is lost in silence.
//!
//! A bounded ring ([`crom_shm::ring`], model checked) of cells of atomic words
//! ([`crate::words`]): no `unsafe`. Its memory is taken when it is made and never grows.
//!
//! A mailbox made with [`MailboxBytes::kept`] keeps no bytes: the program keeps the
//! messages, of any type, one per cell, and this says which cell (D-145). A sender claims
//! a cell ([`MailboxBytesSender::claim`]), puts its message there and commits it
//! ([`MailboxBytesSender::commit`]); the receiver asks for the cell of the next message
//! ([`MailboxBytesReceiver::peek`]), takes it out and releases the cell
//! ([`MailboxBytesReceiver::release`]).

use crate::error::Error;
use crate::io::Message;
use crate::run::{Port, PortState};
use crate::shared::{adopt, check};
use crate::words::{refused, room, try_boxed, Words};
use crate::Owner;
use crom_shm::ring::{self, AtomicU64};

/// Messages a mailbox holds at most at a time: as many as the buffers of a topic of the store.
pub const MAX_MESSAGES: usize = crom_shm::MAX_BUFFERS as usize;
use std::sync::atomic::{AtomicBool, Ordering::SeqCst};
use std::sync::Arc;

struct Inner {
    name: Arc<str>,
    size: usize,
    tail: AtomicU64,
    stamps: Box<[AtomicU64]>,
    cells: Box<[Words]>,
    receiver: AtomicBool,
    // Rung by every message sent: what wakes a step on the data of its receiver (D-179).
    bell: crate::Trigger,
}

impl Inner {
    fn cap(&self) -> u64 {
        self.cells.len() as u64
    }

    fn cell(&self, pos: u64) -> usize {
        (pos % self.cap()) as usize
    }

    // Whether the program keeps the messages (D-145).
    fn kept(&self) -> Result<(), Error> {
        if self.size == 0 {
            return Ok(());
        }
        Err(Error::Argument(format!(
            "mailbox '{}' keeps the bytes of its messages: its cells are not the program's",
            self.name
        )))
    }

    // Puts `bytes` in: `Ok(false)` if full. Never waits.
    fn send(&self, bytes: &[u8]) -> Result<bool, Error> {
        if bytes.len() > self.size {
            return Err(Error::TooLarge { topic: self.name.to_string(), len: bytes.len(), capacity: self.size });
        }
        let Some(pos) = ring::claim(&self.tail, |p| &self.stamps[self.cell(p)]) else { return Ok(false) };
        let cell = self.cell(pos);
        // Claimed: no other sender has it, and the receiver waits for the commit.
        self.cells[cell].write(bytes);
        ring::commit(&self.stamps[cell], pos);
        self.bell.ring();
        Ok(true)
    }

    // Copies the message at `head` into `out`, if it arrived, and lets its cell go.
    fn take(&self, head: u64, out: &mut Vec<u8>) -> bool {
        let cell = self.cell(head);
        if !ring::ready(&self.stamps[cell], head) {
            return false;
        }
        // Committed and not released: no sender touches it.
        self.cells[cell].read_into(out);
        ring::release(&self.stamps[cell], head, self.cap());
        true
    }
}

/// A mailbox of encoded messages: the bytes behind [`Mailbox`], for other languages.
#[derive(Clone)]
pub struct MailboxBytes {
    inner: Arc<Inner>,
}

impl std::fmt::Debug for MailboxBytes {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MailboxBytes").field("name", &self.inner.name).field("capacity", &self.inner.cap()).finish()
    }
}

impl MailboxBytes {
    /// A mailbox called `name` (what errors say) for `capacity` messages at a time, each
    /// of `size` bytes at most: its memory is taken now and never grows.
    /// [`Error::Argument`] for more than [`MAX_MESSAGES`] at a time, if its cells would take
    /// more than [`MAX_EXCHANGE_BYTES`](crate::MAX_EXCHANGE_BYTES), or the system refuses them.
    pub fn new(name: &str, capacity: usize, size: usize) -> Result<Self, Error> {
        if capacity == 0 {
            return Err(Error::Argument(format!("mailbox '{name}' needs room for one message at least")));
        }
        // Each cell: its words, its stamp and the cell itself.
        let extra = std::mem::size_of::<AtomicU64>() + std::mem::size_of::<Words>();
        room("mailbox", name, capacity, size, extra)?;
        // Made cell by cell: a bound on their number bounds how long making it takes.
        if capacity > MAX_MESSAGES {
            return Err(Error::Argument(format!(
                "mailbox '{name}' holds at most {MAX_MESSAGES} messages at a time ({capacity} asked)"
            )));
        }
        let stamps = try_boxed(capacity, |i| Some(AtomicU64::new(ring::initial(i as u64))));
        let cells = try_boxed(capacity, |_| Words::new(size));
        let (Some(stamps), Some(cells)) = (stamps, cells) else { return Err(refused("mailbox", name)) };
        let inner = Inner {
            name: name.into(),
            size,
            tail: AtomicU64::new(0),
            stamps,
            cells,
            receiver: AtomicBool::new(false),
            bell: crate::Trigger::shared(&format!("mailbox_{name}")),
        };
        Ok(MailboxBytes { inner: Arc::new(inner) })
    }

    /// A mailbox called `name` for `capacity` messages at a time that the program keeps, of
    /// any type: one per cell, numbered by [`MailboxBytesSender::claim`] and
    /// [`MailboxBytesReceiver::peek`] (D-145).
    pub fn kept(name: &str, capacity: usize) -> Result<Self, Error> {
        Self::new(name, capacity, 0)
    }

    /// Its name.
    pub fn name(&self) -> &str {
        &self.inner.name
    }

    /// Messages it holds at most.
    pub fn capacity(&self) -> usize {
        self.inner.cells.len()
    }

    /// Largest message, in bytes.
    pub fn size(&self) -> usize {
        self.inner.size
    }

    /// A sender: as many as wanted, from any thread.
    pub fn sender(&self) -> MailboxBytesSender {
        MailboxBytesSender { inner: self.inner.clone() }
    }

    /// Its receiver: there is one.
    pub fn receiver(&self) -> Result<MailboxBytesReceiver, Error> {
        if self.inner.receiver.swap(true, SeqCst) {
            return Err(Error::Argument(format!(
                "mailbox '{}' already has its receiver, and has only one: take it once (receiver()) where the \
                 component is made and keep it; its step uses the receiver it kept",
                self.inner.name
            )));
        }
        let copy = Vec::with_capacity(self.inner.size.div_ceil(8) * 8);
        Ok(MailboxBytesReceiver { inner: self.inner.clone(), head: 0, copy, owner: None })
    }
}

/// A sender of a [`MailboxBytes`].
#[derive(Clone)]
pub struct MailboxBytesSender {
    inner: Arc<Inner>,
}

impl std::fmt::Debug for MailboxBytesSender {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MailboxBytesSender").field("name", &self.inner.name).finish()
    }
}

impl MailboxBytesSender {
    /// Puts `bytes` in the mailbox: `Ok(false)` if it is full (nothing was sent). Never
    /// waits; a message larger than its size is [`Error::TooLarge`].
    pub fn send(&self, bytes: &[u8]) -> Result<bool, Error> {
        self.inner.send(bytes)
    }

    /// A cell for the next message, of a mailbox whose messages the program keeps
    /// ([`MailboxBytes::kept`]): its position and its cell, `None` if the mailbox is full.
    /// The cell is this sender's until it commits that position, which it must: the
    /// receiver waits for it. Never waits.
    pub fn claim(&self) -> Result<Option<(u64, usize)>, Error> {
        self.inner.kept()?;
        Ok(ring::claim(&self.inner.tail, |p| &self.inner.stamps[self.inner.cell(p)])
            .map(|pos| (pos, self.inner.cell(pos))))
    }

    /// Sends the message put in the cell claimed for `pos`.
    pub fn commit(&self, pos: u64) {
        ring::commit(&self.inner.stamps[self.inner.cell(pos)], pos);
        self.inner.bell.ring();
    }
}

/// The receiver of a [`MailboxBytes`].
pub struct MailboxBytesReceiver {
    inner: Arc<Inner>,
    head: u64,
    copy: Vec<u8>,
    owner: Option<Arc<Owner>>,
}

impl std::fmt::Debug for MailboxBytesReceiver {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MailboxBytesReceiver").field("name", &self.inner.name).field("head", &self.head).finish()
    }
}

impl MailboxBytesReceiver {
    /// The next message, in the order they were sent; `None` when there is none. Valid
    /// until the next call.
    pub fn take(&mut self) -> Result<Option<&[u8]>, Error> {
        check(&self.owner, &self.inner.name)?;
        if !self.inner.take(self.head, &mut self.copy) {
            return Ok(None);
        }
        self.head += 1;
        Ok(Some(&self.copy))
    }

    /// The cell of the next message, of a mailbox whose messages the program keeps
    /// ([`MailboxBytes::kept`]); `None` when there is none. It is the same until
    /// [`MailboxBytesReceiver::release`], which takes it.
    pub fn peek(&mut self) -> Result<Option<usize>, Error> {
        self.inner.kept()?;
        check(&self.owner, &self.inner.name)?;
        let cell = self.inner.cell(self.head);
        Ok(ring::ready(&self.inner.stamps[cell], self.head).then_some(cell))
    }

    /// Takes the message of [`MailboxBytesReceiver::peek`]: its cell is free for a sender
    /// again. `false`, and nothing changes, if there was no message.
    pub fn release(&mut self) -> Result<bool, Error> {
        check(&self.owner, &self.inner.name)?;
        let cell = self.inner.cell(self.head);
        if !ring::ready(&self.inner.stamps[cell], self.head) {
            return Ok(false);
        }
        ring::release(&self.inner.stamps[cell], self.head, self.inner.cap());
        self.head += 1;
        Ok(true)
    }
}

/// Notices between the activities of a component: any of them sends, the one that holds
/// the receiver takes them in order, each once, and sending never waits (D-87).
///
/// ```ignore
/// let events = crom::Mailbox::new("events", 8, Text::new("brake"))?;
/// plan.step(events.sender(), |_, events| { if !events.send(&Text::new("brake"))? { /* full */ } Ok(()) })?;
/// control.step(events.receiver()?, |_, events| events.drain(|event| brake(event)).map(|_| ()))?;
/// ```
///
/// Its memory is taken when it is made and never grows: every message of its type fits,
/// or messages of the size given with [`Mailbox::with_size`]. Given to a step, the receiver belongs
/// to that activity: taking from anywhere else while it runs is [`Error::Activity`].
#[derive(Debug)]
pub struct Mailbox<T> {
    bytes: MailboxBytes,
    prototype: T,
}

impl<T: Message + Clone> Mailbox<T> {
    /// A mailbox called `name` for `capacity` messages at a time, any of its type: each as
    /// large as the largest message of the type. A type without one (a string or a sequence
    /// without a bound) needs [`Mailbox::with_size`]; the error says so.
    pub fn new(name: &str, capacity: usize, prototype: T) -> Result<Self, Error> {
        let size = crate::types::room(name, T::TYPE, None)?;
        Self::with_size(name, capacity, prototype, size)
    }

    /// Like [`Mailbox::new`], for messages of `size` bytes at most.
    pub fn with_size(name: &str, capacity: usize, prototype: T, size: usize) -> Result<Self, Error> {
        let mut encoded = Vec::new();
        prototype.encode(&mut encoded).map_err(|e| Error::Message { topic: name.to_string(), reason: e.0 })?;
        if encoded.len() > size {
            return Err(Error::TooLarge { topic: name.to_string(), len: encoded.len(), capacity: size });
        }
        Ok(Mailbox { bytes: MailboxBytes::new(name, capacity, size)?, prototype })
    }

    /// Its name.
    pub fn name(&self) -> &str {
        self.bytes.name()
    }

    /// A sender: as many as wanted.
    pub fn sender(&self) -> MailboxSender<T> {
        MailboxSender {
            raw: self.bytes.sender(),
            scratch: Vec::with_capacity(self.bytes.size()),
            _type: std::marker::PhantomData,
        }
    }

    /// Its receiver: there is one.
    pub fn receiver(&self) -> Result<MailboxReceiver<T>, Error> {
        Ok(MailboxReceiver { raw: self.bytes.receiver()?, value: self.prototype.clone() })
    }
}

/// A sender of a [`Mailbox`].
#[derive(Debug)]
pub struct MailboxSender<T> {
    raw: MailboxBytesSender,
    scratch: Vec<u8>,
    _type: std::marker::PhantomData<fn(&T)>,
}

impl<T> Clone for MailboxSender<T> {
    fn clone(&self) -> Self {
        let scratch = Vec::with_capacity(self.scratch.capacity());
        MailboxSender { raw: self.raw.clone(), scratch, _type: std::marker::PhantomData }
    }
}

impl<T: Message> MailboxSender<T> {
    /// Sends `message`: `Ok(false)` if the mailbox is full (nothing was sent). Never waits,
    /// allocates nothing; one larger than its size is [`Error::TooLarge`].
    pub fn send(&mut self, message: &T) -> Result<bool, Error> {
        self.scratch.clear();
        message
            .encode(&mut self.scratch)
            .map_err(|e| Error::Message { topic: self.raw.inner.name.to_string(), reason: e.0 })?;
        self.raw.send(&self.scratch)
    }
}

/// The receiver of a [`Mailbox`].
#[derive(Debug)]
pub struct MailboxReceiver<T> {
    raw: MailboxBytesReceiver,
    value: T,
}

impl<T: Message> MailboxReceiver<T> {
    /// Hands every message that arrived to `each`, in the order they were sent, each once.
    /// Returns how many there were.
    pub fn drain(&mut self, mut each: impl FnMut(&T)) -> Result<usize, Error> {
        let mut taken = 0;
        while let Some(bytes) = self.raw.take()? {
            self.value
                .decode_into(bytes)
                .map_err(|e| Error::Message { topic: self.raw.inner.name.to_string(), reason: e.0 })?;
            taken += 1;
            each(&self.value);
        }
        Ok(taken)
    }
}

impl<T: Message> Port for MailboxReceiver<T> {
    fn port_kind(&self) -> &'static str {
        "mailbox receiver"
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

    fn wakes_by(&self) -> Option<crate::Trigger> {
        Some(self.raw.inner.bell.clone())
    }
}

impl Port for MailboxBytesReceiver {
    fn port_kind(&self) -> &'static str {
        "mailbox receiver"
    }

    fn begin_cycle(&mut self, _now: crate::Time) -> Result<PortState, Error> {
        Ok(PortState::Ready)
    }

    fn end_cycle(&mut self) {}

    fn port_topic(&self) -> &str {
        &self.inner.name
    }

    fn adopt(&mut self, owner: &Arc<Owner>) -> Result<(), Error> {
        adopt(&mut self.owner, owner, &self.inner.name, "receiver")
    }

    fn wakes_by(&self) -> Option<crate::Trigger> {
        Some(self.inner.bell.clone())
    }
}

// A sender goes with any step: it belongs to nobody.
impl<T: Message> Port for MailboxSender<T> {
    fn port_kind(&self) -> &'static str {
        "mailbox sender"
    }

    fn begin_cycle(&mut self, _now: crate::Time) -> Result<PortState, Error> {
        Ok(PortState::Ready)
    }

    fn end_cycle(&mut self) {}

    fn port_topic(&self) -> &str {
        &self.raw.inner.name
    }
}

impl Port for MailboxBytesSender {
    fn port_kind(&self) -> &'static str {
        "mailbox sender"
    }

    fn begin_cycle(&mut self, _now: crate::Time) -> Result<PortState, Error> {
        Ok(PortState::Ready)
    }

    fn end_cycle(&mut self) {}

    fn port_topic(&self) -> &str {
        &self.inner.name
    }
}
