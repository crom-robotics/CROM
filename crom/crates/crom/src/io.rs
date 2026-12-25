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

//! Reading and writing topics.

use crate::clock::Clock;
use crate::control::{ControlPort, Taken};
use crate::directory::{Directory, Look, Present};
use crate::error::{Error, MessageError};
use crate::integrity::{Check, Refusal, Verdict};
use crate::report::Teller;
use crate::run::{Port, PortState};
use crate::shape::Shape;
use crate::time::Time;
use crom_core::domain::Domain;
use crom_core::endpoint::EndpointRecord;
use crom_idl::cdr::{Codec, Value};
use crom_idl::TypeHash;
use crom_shm::{HistoryReader, HistoryWriter, Reader, Writer};
use std::marker::PhantomData;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// How often a reader that found a writer of another type looks again.
const ATTACH_PERIOD: Duration = Duration::from_millis(20);
/// How long a reader trusts what it last found out about its writers being alive.
/// Finding out reads the process table: not something to do on every call.
const LIVENESS_PERIOD: Duration = Duration::from_millis(100);
/// Longest uninterrupted sleep of a waiting reader before checking that its writers are alive.
const ORPHAN_CHECK: Duration = Duration::from_millis(200);
// The longest a wait sleeps without looking whether the process is asked to stop.
const STOP_LOOK: Duration = Duration::from_millis(50);

/// A message type that can travel on a topic.
///
/// For now the wire form is CDR and implementations are written by hand;
/// generated code will provide them.
pub trait Message: Sized {
    /// ROS type name, `pkg/msg/Name`.
    const TYPE: &'static str;

    /// Appends the encoded message to `out` (which arrives empty).
    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError>;

    /// Decodes a message.
    fn decode(bytes: &[u8]) -> Result<Self, MessageError>;

    /// Decodes a message into this value. Generated types reuse the strings and sequences
    /// it holds, so that reading a topic allocates nothing once they are large enough
    /// (D-47); the default decodes a new one. After an error the value is unspecified.
    fn decode_into(&mut self, bytes: &[u8]) -> Result<(), MessageError> {
        *self = Self::decode(bytes)?;
        Ok(())
    }

    /// True when [`Message::encode_into`] writes straight into the destination.
    /// [`Out::set`] then encodes into shared memory, saving one copy of the message.
    const IN_PLACE: bool = false;

    /// Encodes into `buf` and returns the size of the encoded message. If the
    /// size is larger than `buf`, the message did not fit and `buf` holds garbage.
    ///
    /// The default goes through [`Message::encode`] and copies.
    fn encode_into(&self, buf: &mut [u8]) -> Result<usize, MessageError> {
        let mut bytes = Vec::new();
        self.encode(&mut bytes)?;
        if let Some(dst) = buf.get_mut(..bytes.len()) {
            dst.copy_from_slice(&bytes);
        }
        Ok(bytes.len())
    }
}

/// A message type that can be read in place, without copying its contents.
pub trait Viewable: Message {
    /// A view of the message that borrows the bytes it was decoded from.
    type View<'a>;

    /// Reads the fixed fields and borrows the variable ones.
    fn view(bytes: &[u8]) -> Result<Self::View<'_>, MessageError>;
}

/// Metadata of the sample a reader currently holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SampleInfo {
    /// Sequence number given by its writer, starting at 1. Each writer of a topic counts on its own.
    pub seq: u64,
    /// Source timestamp, by the clock of the domain.
    pub stamp: Time,
    /// Which writer of the topic it comes from: a number that tells the writers
    /// this reader has seen apart. It means nothing to other readers.
    pub writer: u64,
}

pub(crate) fn now_ns() -> i64 {
    crom_shm::system_now_ns()
}

fn shm_error(topic: &str, ros_type: &str, e: crom_shm::Error) -> Error {
    match e {
        crom_shm::Error::TypeMismatch => {
            Error::TypeMismatch { topic: topic.to_string(), requested: ros_type.to_string() }
        }
        crom_shm::Error::PayloadTooLarge { len, capacity } => {
            Error::TooLarge { topic: topic.to_string(), len, capacity }
        }
        other => Error::Shm(other),
    }
}

// A source is waited on as the reader it holds.
impl AsRef<Reader> for Source {
    fn as_ref(&self) -> &Reader {
        &self.reader
    }
}

/// One writer of a topic, as a reader sees it.
#[derive(Debug)]
struct Source {
    writer: String,
    // Number given to this writer in `SampleInfo`.
    key: u64,
    reader: Reader,
    // The messages before the latest one, if the writer keeps them.
    history: Option<HistoryReader>,
    // Sequence number of the last message of this writer a drain handed out. Reading the
    // latest value (`get`, the picture of a cycle) is another reading and does not move
    // it: a drain still brings every message once.
    taken: u64,
    // With integrity (D-110): the number of the last message of this writer that passed its
    // check (one that goes back is refused), and the highest one refused (each counted once,
    // whether the latest value or the history brought it).
    good: u64,
    refused: u64,
    // Its slot is gone and it stays only for what it still holds: counted once as a change.
    left: bool,
}

// One message of a drain: where it comes from and where its bytes are.
#[derive(Debug, Clone, Copy)]
struct Event {
    stamp: i64,
    source: usize,
    seq: u64,
    // In the arena of the drain; `None` for the latest value of a writer without history.
    range: Option<(usize, usize)>,
}

/// The writers of one topic, merged: every writer has its own slot (see `crom_shm::slot_name`).
#[derive(Debug)]
struct Sources {
    base: PathBuf,
    topic: String,
    ros_type: String,
    type_hash: TypeHash,
    // The slots of the domain, and what this topic is called there.
    directory: Arc<Directory>,
    key: String,
    // Epoch the list corresponds to; `None` until a scan succeeds.
    seen: Option<u32>,
    list: Vec<Source>,
    next_key: u64,
    // Counts the changes of `list`: a writer that came or went (D-171: a server follows its clients).
    changes: u64,
    // Writer whose sample was handed out last (it stays pinned).
    current: Option<usize>,
    // (publication time, index) of the sources with something new; reused between calls.
    fresh: Vec<(u64, usize)>,
    next_attempt: Instant,
    // How many writers were alive, and when that was found out; `None` after a change.
    alive: std::cell::Cell<Option<(Instant, usize)>>,
    // The beat of the daemon that watches the writers (D-47): while it is fresh, the
    // lifelines say who died, without looking at /proc.
    watch: std::cell::RefCell<Option<crom_shm::lifeline::WatchView>>,
    // Where the daemon's beat is: looked for again without reserving anything.
    watch_path: PathBuf,
    // What a drain is delivering, and the bytes of what came from histories; reused.
    events: Vec<Event>,
    arena: Vec<u8>,
    // Whether this reader wants what the writers that were there before it still keep
    // of their past (a transient-local reader), and whether it is past its first look.
    backlog: bool,
    started: bool,
    // A local input: what cromd brings from outside is not for it.
    local: bool,
    // Read by a real-time cycle: new writers are looked for between cycles, never inside
    // one (D-85, point 7).
    deferred: bool,
    // The faults of its domain, if this process accepts them (D-106): a delay holds each
    // message back until it is that old, and the one held back is remembered.
    delay: Option<(Arc<crate::faults::DomainFaults>, Clock)>,
    withheld: Option<usize>,
    // With integrity (D-110): what the topic is in the checks, and what was refused.
    check: Option<u32>,
    refused: crate::integrity::Refused,
}

impl Sources {
    // The writers of `topic`, read as `record` says (its type, durability, locality and
    // integrity); what is refused is told by `teller`.
    fn open(base: &Path, topic: &str, record: &EndpointRecord, teller: (Teller, Option<Clock>)) -> Result<Self, Error> {
        let type_hash = record.type_hash;
        let who = crom_core::names::node_fqn(&record.namespace, &record.node).unwrap_or_else(|_| record.node.clone());
        let mut sources = Sources {
            base: base.to_path_buf(),
            topic: topic.to_string(),
            ros_type: record.ros_type.clone(),
            type_hash,
            directory: Directory::of(base).map_err(Error::Shm)?,
            key: crom_shm::topic_key(topic).map_err(Error::Shm)?,
            seen: None,
            list: Vec::new(),
            next_key: 0,
            changes: 0,
            current: None,
            fresh: Vec::new(),
            next_attempt: Instant::now(),
            alive: std::cell::Cell::new(None),
            // Found when connecting, not in a cycle; looked for again off the data path.
            watch: std::cell::RefCell::new(crom_shm::lifeline::WatchView::open(base)),
            watch_path: crom_shm::lifeline::WatchView::path(base),
            events: Vec::new(),
            arena: Vec::new(),
            backlog: record.transient_local,
            started: false,
            local: record.local,
            deferred: false,
            delay: None,
            withheld: None,
            check: record.integrity.then(|| crate::integrity::topic_id(topic, &type_hash.0)),
            refused: crate::integrity::Refused::new(teller.0, teller.1, who, topic),
        };
        // A type clash is a programming error worth reporting at connect time.
        sources.refresh()?;
        sources.started = true;
        Ok(sources)
    }

    // Brings the list in line with the directory. Costs one atomic load unless a writer came or went.
    fn refresh(&mut self) -> Result<(), Error> {
        // Inside a real-time cycle what is there is read; the rest waits for the end.
        if self.deferred && crate::run::in_cycle() {
            return Ok(());
        }
        if self.seen == Some(self.directory.epoch().value()) {
            return Ok(());
        }
        // A scan that keeps failing (a writer of another type) is not repeated on every call.
        let now = Instant::now();
        if now < self.next_attempt {
            return Err(Error::TypeMismatch { topic: self.topic.clone(), requested: self.ros_type.clone() });
        }
        let look = match (self.started, crate::run::in_realtime_step(), self.deferred) {
            (true, true, _) => Look::Known,
            (true, false, true) => Look::Idle,
            _ => Look::Now,
        };
        let Some(Present { epoch, writers }) = self.directory.writers(&self.key, look).map_err(Error::Shm)? else {
            return Ok(());
        };
        let present = writers.as_deref().unwrap_or_default();
        for writer in present {
            if self.list.iter().any(|s| s.writer == *writer) {
                continue;
            }
            if self.local && crom_core::endpoint::is_gateway(writer) {
                continue;
            }
            let slot = crom_shm::slot_name(&self.topic, writer).map_err(Error::Shm)?;
            match Reader::connect(&self.base, &slot, &self.type_hash.0) {
                // What a writer that died left behind is not shown to a reader that arrives
                // later, as if the writer had left in order. Whoever was reading it keeps it.
                Ok(reader) if !reader.writer_alive() => {}
                Ok(reader) => {
                    // What the writer still keeps of its past is ours to read, oldest first.
                    let mut history = crom_shm::history_path(&self.base, &slot)
                        .ok()
                        .and_then(|path| HistoryReader::open(&path, true).ok().flatten());
                    // A writer that appears while we are here: all it writes is for us. One
                    // that was there before us: only its latest value, like any topic,
                    // unless this reader asked for the past too.
                    if !self.started && !self.backlog {
                        if let Some(history) = &mut history {
                            history.read(|_| {});
                        }
                    }
                    // The slot a known writer moved to (reshape): its history carries what the
                    // one before kept, read from where that one was left; the one before gives
                    // nothing more.
                    let before = history.as_ref().and_then(|_| {
                        self.list.iter().position(|s| s.history.is_some() && lineage(&s.writer) == lineage(writer))
                    });
                    let (key, taken, good, refused) = match before.map(|i| &mut self.list[i]) {
                        Some(s) => {
                            s.history = None;
                            (s.key, std::mem::replace(&mut s.taken, u64::MAX), s.good, s.refused)
                        }
                        None => {
                            self.next_key += 1;
                            (self.next_key - 1, 0, 0, 0)
                        }
                    };
                    self.list.push(Source {
                        writer: writer.clone(),
                        key,
                        reader,
                        history,
                        taken,
                        good,
                        refused,
                        left: false,
                    });
                    self.changes += 1;
                }
                // Gone between the listing and now; or the sealed memory of a writer that died
                // (D-113), whose link is all that is left: removed, as any leftover.
                Err(crom_shm::Error::NotFound) => {
                    let _ = crom_shm::remove_stale(&self.base, &slot);
                }
                Err(crom_shm::Error::TypeMismatch) => {
                    // What a dead writer of another type left behind is not a clash.
                    if !matches!(crom_shm::remove_stale(&self.base, &slot), Ok(true)) {
                        self.next_attempt = now + ATTACH_PERIOD;
                        return Err(shm_error(&self.topic, &self.ros_type, crom_shm::Error::TypeMismatch));
                    }
                }
                Err(e) => return Err(shm_error(&self.topic, &self.ros_type, e)),
            }
        }
        // Slots that are gone are forgotten, unless they still hold what the caller has or has not read yet.
        let mut index = 0;
        while index < self.list.len() {
            let source = &mut self.list[index];
            let there = present.contains(&source.writer);
            if there || source.reader.updated() || self.current == Some(index) {
                if !there && !source.left {
                    source.left = true;
                    self.changes += 1;
                }
                index += 1;
                continue;
            }
            self.list.remove(index);
            self.changes += 1;
            self.current = match self.current {
                Some(c) if c > index => Some(c - 1),
                other => other,
            };
        }
        self.seen = Some(epoch);
        // The writers may have changed: what was known about them is forgotten.
        self.alive.set(None);
        Ok(())
    }

    fn updated(&mut self) -> Result<bool, Error> {
        self.refresh()?;
        Ok(self.list.iter().any(|s| s.reader.updated()))
    }

    // Takes the new sample of every source that has one, into `fresh`, oldest first.
    fn collect(&mut self, only_updated: bool) -> Result<(), Error> {
        self.refresh()?;
        self.fresh.clear();
        for (index, source) in self.list.iter_mut().enumerate() {
            if only_updated && !source.reader.updated() {
                continue;
            }
            let (written, seq, verdict) = match source.reader.try_get() {
                Ok(Some(sample)) => {
                    let verdict = self
                        .check
                        .map(|topic| sample.check().verify(topic, sample.seq(), sample.stamp(), sample.bytes()));
                    (sample.write_time(), sample.seq(), verdict)
                }
                Ok(None) => continue,
                Err(e) => return Err(Error::Shm(e)),
            };
            if let Some(verdict) = verdict {
                let why = match verdict {
                    Verdict::Good if seq < source.good => Some(Refusal::Back),
                    Verdict::Good => None,
                    Verdict::Unchecked => Some(Refusal::Unchecked),
                    Verdict::Wrong => Some(Refusal::Wrong),
                };
                if let Some(why) = why {
                    // As if it had not come: not pinned, not handed out, counted once.
                    source.reader.release();
                    if seq > source.refused || (why == Refusal::Back && seq != source.refused) {
                        source.refused = source.refused.max(seq);
                        source.reader.note_rejected();
                        self.refused.note(why);
                    }
                    continue;
                }
                source.good = seq;
            }
            self.fresh.push((written, index));
        }
        self.fresh.sort_unstable();
        Ok(())
    }

    // When the sample `index` holds stops being good, if its writer said (Aud-8).
    fn expiry(&self, index: usize) -> Option<u64> {
        let source = self.list.get(index)?;
        let valid_for = source.reader.valid_for()?;
        let written = source.reader.current()?.write_time();
        Some(written.saturating_add(u64::try_from(valid_for.as_nanos()).unwrap_or(u64::MAX)))
    }

    fn sample(&self, index: usize) -> Option<(&[u8], SampleInfo)> {
        let source = self.list.get(index)?;
        let sample = source.reader.current()?;
        Some((
            sample.bytes(),
            SampleInfo { seq: sample.seq(), stamp: Time::from_nanoseconds(sample.stamp()), writer: source.key },
        ))
    }

    /// The newest sample not taken yet, whoever wrote it. Older ones waiting
    /// from other writers are skipped: a topic holds its latest value.
    fn take(&mut self) -> Result<Option<(&[u8], SampleInfo)>, Error> {
        self.collect(true)?;
        // Nothing newer: the one held back by a delay, if any.
        let Some(index) = self.fresh.last().map(|&(_, index)| index).or(self.withheld) else { return Ok(None) };
        if self.held_back(index) {
            self.withheld = Some(index);
            return Ok(None);
        }
        self.withheld = None;
        self.current = Some(index);
        Ok(self.sample(index))
    }

    // Whether a delay declared on this topic holds the sample of `index` back (D-106).
    fn held_back(&self, index: usize) -> bool {
        let Some((faults, clock)) = &self.delay else { return false };
        let Some(delay) = faults.delay(&self.topic) else { return false };
        let Some((_, info)) = self.sample(index) else { return false };
        let age = clock.now().nanoseconds().saturating_sub(info.stamp.nanoseconds());
        age < crom_shm::signed_ns_of(delay)
    }

    /// Calls `f` with what no drain handed out yet, oldest first, and returns how many
    /// there were: every message of the writers that keep a history, and the latest value
    /// of the others; what `get` read too.
    fn take_each(&mut self, mut f: impl FnMut(&[u8], SampleInfo) -> Result<(), Error>) -> Result<usize, Error> {
        // The latest values are taken too, so that they do not count as news afterwards.
        self.collect(true)?;
        let (mut events, mut arena) = (std::mem::take(&mut self.events), std::mem::take(&mut self.arena));
        events.clear();
        arena.clear();
        let check = self.check;
        let mut refused: Option<(u64, Refusal)> = None;
        for (index, source) in self.list.iter_mut().enumerate() {
            if let Some(history) = &mut source.history {
                let (taken, before) = (source.taken, events.len());
                let (mut bad, mut highest) = (0u64, source.refused);
                history.read(|past| {
                    if past.seq <= taken {
                        return;
                    }
                    // What does not match its check is not handed out (D-110).
                    let why = match check.map(|t| past.check.verify(t, past.seq, past.stamp, past.bytes)) {
                        None | Some(Verdict::Good) => None,
                        Some(Verdict::Unchecked) => Some(Refusal::Unchecked),
                        Some(Verdict::Wrong) => Some(Refusal::Wrong),
                    };
                    if let Some(why) = why {
                        if past.seq > highest {
                            highest = past.seq;
                            bad += 1;
                            refused = Some((refused.map_or(0, |(n, _)| n) + 1, why));
                        }
                        return;
                    }
                    let start = arena.len();
                    arena.extend_from_slice(past.bytes);
                    events.push(Event {
                        stamp: past.stamp,
                        source: index,
                        seq: past.seq,
                        range: Some((start, arena.len())),
                    });
                });
                // What the history brought counts as taken, so that the latest value is
                // not delivered once more below.
                if let Some(last) = events[before..].last() {
                    source.taken = source.taken.max(last.seq);
                }
                source.refused = highest;
                for _ in 0..bad {
                    source.reader.note_rejected();
                }
            }
        }
        if let Some((n, why)) = refused {
            for _ in 0..n {
                self.refused.note(why);
            }
        }
        // The latest value of the writers that keep no history, and of the ones whose
        // history brought nothing newer (a writer that was there before this reader): the
        // one read now, or the one `get` read before, if no drain handed it out yet.
        for index in 0..self.list.len() {
            if let Some((_, info)) = self.sample(index) {
                if info.seq > self.list[index].taken {
                    events.push(Event { stamp: info.stamp.nanoseconds(), source: index, seq: info.seq, range: None });
                }
            }
        }
        // Oldest first; messages of one writer keep their order.
        events.sort_by_key(|e| (e.stamp, e.source, e.seq));
        let mut first_error = None;
        for event in &events {
            self.current = Some(event.source);
            self.list[event.source].taken = self.list[event.source].taken.max(event.seq);
            let key = self.list[event.source].key;
            let found = match event.range {
                Some((start, end)) => Some((
                    &arena[start..end],
                    SampleInfo { seq: event.seq, stamp: Time::from_nanoseconds(event.stamp), writer: key },
                )),
                None => self.sample(event.source),
            };
            if let Some((bytes, info)) = found {
                // A bad sample does not hide the others; it counts as taken.
                if let Err(e) = f(bytes, info) {
                    first_error.get_or_insert(e);
                }
            }
        }
        let count = events.len();
        (self.events, self.arena) = (events, arena);
        match first_error {
            Some(e) => Err(e),
            None => Ok(count),
        }
    }

    /// The newest sample the topic holds, taken before or not.
    fn latest(&mut self) -> Result<Option<(&[u8], SampleInfo)>, Error> {
        self.collect(false)?;
        let Some(&(_, index)) = self.fresh.last() else { return Ok(None) };
        self.current = Some(index);
        Ok(self.sample(index))
    }

    /// Blocks until a newer sample is available, for at most `timeout`; with `writers`, also
    /// until a writer comes or goes.
    fn wait(&mut self, timeout: Duration, writers: bool) -> Result<bool, Error> {
        let deadline = Instant::now() + timeout;
        let changes = self.changes;
        loop {
            if self.updated()? || (writers && self.changes != changes) {
                return Ok(true);
            }
            let left = deadline.saturating_duration_since(Instant::now());
            // Asked to stop (SIGINT, SIGTERM, crom::shutdown): every wait of CROM wakes, with
            // nothing new (D-163: the bindings waited in slices to see it).
            if left.is_zero() || crom_shm::shutdown::requested() {
                return Ok(false);
            }
            // Whether its writers live: at most every LIVENESS_PERIOD, and not at all while the
            // daemon watches them; never per message (the data path, D-131).
            self.check_writers();
            // Sleeps in the kernel until any writer publishes or a writer appears; in slices.
            // The slot of a writer that was killed never rings: waiting on it changes nothing.
            let epoch = self.seen.map(|seen| (self.directory.epoch(), seen));
            Reader::wait_any(&self.list, epoch, left.min(ORPHAN_CHECK).min(STOP_LOOK)).map_err(Error::Shm)?;
        }
    }

    fn has_writer(&self) -> bool {
        self.writers() > 0
    }

    // No system call while the daemon watches the writers, or inside a step: what is known
    // is enough, and is kept up to date between cycles. Otherwise, a look at /proc when
    // what is known is older than `LIVENESS_PERIOD`.
    fn writers(&self) -> usize {
        if self.watched() || crate::run::in_step() {
            return self.list.iter().filter(|s| !s.reader.writer_known_gone()).count();
        }
        self.look()
    }

    // Between cycles: the look at /proc a step does not make, unless the daemon makes it.
    fn check_writers(&self) {
        if !self.watched() {
            self.look();
        }
    }

    // Whether the daemon watches every writer of the topic right now, each one already in
    // its hands. No system call.
    fn watched(&self) -> bool {
        let watching = self.watch.borrow().as_ref().map_or(0, crom_shm::lifeline::WatchView::watching);
        watching != 0 && self.list.iter().all(|s| s.reader.writer_watched_by(watching))
    }

    // Looks at /proc for the writers, at most every `LIVENESS_PERIOD`; who is found dead
    // is marked for everybody. Also finds the daemon, if it came meanwhile.
    fn look(&self) -> usize {
        let at = Instant::now();
        if let Some((last, count)) = self.alive.get() {
            if at.saturating_duration_since(last) < LIVENESS_PERIOD {
                return count;
            }
        }
        if self.watch.borrow().is_none() {
            *self.watch.borrow_mut() = crom_shm::lifeline::WatchView::open_at(&self.watch_path);
        }
        let count = self.list.iter().filter(|s| s.reader.writer_alive()).count();
        self.alive.set(Some((at, count)));
        count
    }
}

/// What an input is to the cycle of a component: see [`crate::Component::run`].
#[derive(Debug, Default, Clone, Copy)]
struct Snapshot {
    // The freshness contract: the value must exist and be at most this old.
    max_age: Option<Duration>,
    // Inside a cycle the input shows what it held when the cycle began.
    frozen: bool,
    // Whether the cycle began with a sample not seen before.
    fresh: bool,
    // A sample taken at the start of a cycle and not decoded yet.
    pending: Option<SampleInfo>,
    // Whether, when the cycle began, its value was past what its writer said it is good
    // for (Aud-8): none for the whole step.
    expired: bool,
}

impl Snapshot {
    fn begin(&mut self, taken: Option<SampleInfo>) {
        self.frozen = true;
        self.fresh = taken.is_some();
        if taken.is_some() {
            self.pending = taken;
        }
    }

    // Whether the contract holds at `now` for a value with this information.
    fn state(&self, now: Time, decoded: Option<SampleInfo>) -> PortState {
        // Its writer's word holds whether this input asked for freshness or not.
        if self.expired {
            return PortState::Stale;
        }
        let Some(max_age) = self.max_age else { return PortState::Ready };
        match self.pending.or(decoded) {
            None => PortState::Missing,
            Some(info) => {
                let age = u64::try_from(now.nanoseconds().saturating_sub(info.stamp.nanoseconds())).unwrap_or(0);
                if Duration::from_nanos(age) > max_age {
                    PortState::Stale
                } else {
                    PortState::Ready
                }
            }
        }
    }
}

/// Byte-level reader: follows every writer of its topic, as they come and go.
#[derive(Debug)]
pub(crate) struct RawIn {
    // The topic once more, to name it in an error without copying it on every call.
    topic: std::sync::Arc<str>,
    endpoints: PathBuf,
    base: PathBuf,
    record: EndpointRecord,
    sources: Sources,
    // The clock of the domain: how old a value is, is told by it.
    clock: Clock,
    _file: crate::record::Announced,
    // Its place in the control page of its component, where it is asked from outside to
    // point elsewhere; and a switch asked to wait for data on its target, while it waits.
    control: Option<ControlPort>,
    waiting: Option<(Taken, Sources, Instant)>,
    // Who says what this input refuses (D-110).
    teller: Teller,
    // When what it handed out last stops being good, as its writer said (Aud-8): the
    // monotonic time of this machine. Kept here, not asked of the slot: a writer that
    // stops or dies may take its slot with it, and its last message must still expire.
    expires_at: Option<u64>,
    // The topic it reads now, for a trigger on its data in another thread (D-162).
    now: Arc<crate::trigger::TopicNow>,
}

impl RawIn {
    // The freshness contract of this input, for the description of the program.
    fn described_max_age(&self, max_age: Option<Duration>) {
        if crate::describe::requested() {
            if let Ok(node) = crom_core::names::node_fqn(&self.record.namespace, &self.record.node) {
                crate::describe::max_age(&node, &self.record.topic, max_age);
            }
        }
    }

    pub(crate) fn open(domain: &Domain, record: EndpointRecord) -> Result<Self, Error> {
        let teller = Teller::of(domain);
        let clock = Clock::of(domain)?;
        let mut sources =
            Sources::open(domain.shm_dir(), &record.topic, &record, (teller.clone(), Some(clock.clone())))?;
        // A topic of its own, in a process that accepts faults: a delay may hold it back.
        if record.direction == crom_core::endpoint::Direction::Subscription
            && !record.topic.split('/').any(|part| part.starts_with('_'))
        {
            if let Some(faults) = crate::faults::of(domain) {
                sources.delay = Some((faults, Clock::of(domain)?));
            }
        }
        let file = crate::record::Announced::publish(&domain.endpoints_dir(), &record)?;
        let control = ControlPort::attach(domain, &record, crom_shm::control::PortKind::Input);
        let record_topic: Arc<str> = record.topic.as_str().into();
        Ok(RawIn {
            topic: record.topic.as_str().into(),
            endpoints: domain.endpoints_dir(),
            base: domain.shm_dir().to_path_buf(),
            record,
            sources,
            clock,
            _file: file,
            control,
            waiting: None,
            teller,
            expires_at: None,
            now: Arc::new(crate::trigger::TopicNow::new(record_topic)),
        })
    }

    /// The clock of the domain of this input.
    pub(crate) fn clock(&self) -> &Clock {
        &self.clock
    }

    pub(crate) fn topic(&self) -> &str {
        &self.record.topic
    }

    /// The topic name, shared: taking it costs no allocation.
    pub(crate) fn topic_shared(&self) -> std::sync::Arc<str> {
        self.topic.clone()
    }

    /// The topic it reads now, as another thread sees it (D-162).
    pub(crate) fn topic_now(&self) -> Arc<crate::trigger::TopicNow> {
        self.now.clone()
    }

    /// Points this reader at another topic of the same type. On error nothing changes.
    /// With `wait_for_data`, the switch only happens once the new topic has a
    /// sample, within `timeout`; returns whether it happened.
    pub(crate) fn remap(&mut self, name: &str, wait_for_data: Option<Duration>) -> Result<bool, Error> {
        let topic = crom_core::names::resolve(&self.record.namespace, &self.record.node, name)?;
        if topic == self.record.topic {
            return Ok(true);
        }
        self.sealed_against(&topic)?;
        let mut candidate = self.candidate(&topic)?;
        if let Some(timeout) = wait_for_data {
            if !candidate.wait(timeout, false)? {
                // Nothing arrived in time: the candidate is dropped, the old topic stays.
                return Ok(false);
            }
        }
        self.switch(topic, candidate)?;
        Ok(true)
    }

    // Whether a sealed domain refuses pointing this input at `topic`.
    fn sealed_against(&self, topic: &str) -> Result<(), Error> {
        let node = crom_core::names::node_fqn(&self.record.namespace, &self.record.node)?;
        crate::sealed::check_remap(&self.base, &node, topic)
    }

    // The writers of `topic`, to read them instead. A topic of another type is refused
    // here, before anything is touched.
    fn candidate(&self, topic: &str) -> Result<Sources, Error> {
        Sources::open(&self.base, topic, &self.record, (self.teller.clone(), Some(self.clock.clone())))
    }

    fn switch(&mut self, topic: String, mut candidate: Sources) -> Result<(), Error> {
        candidate.deferred = self.sources.deferred;
        let record = EndpointRecord { topic, ..self.record.clone() };
        // The new record appears before the old one goes: the daemon never sees neither.
        let file = crate::record::Announced::publish(&self.endpoints, &record)?;
        self.topic = record.topic.as_str().into();
        self.record = record;
        self.sources = candidate;
        self._file = file;
        if let Some(control) = &self.control {
            control.moved(&self.record.topic);
        }
        // Whoever watches its data looks at its topic again (D-162).
        self.now.set(self.topic.clone());
        crate::control::note_moved();
        Ok(())
    }

    /// Does what was asked of it from outside (`crom remap`), if anything: whether it
    /// points elsewhere now. One load when nothing was asked.
    pub(crate) fn outside(&mut self) -> bool {
        // Nothing asked: one load, nothing allocated (the data path does not allocate).
        if self.waiting.is_none() && !self.control.as_ref().is_some_and(ControlPort::news) {
            return false;
        }
        let previous = self.record.topic.clone();
        let (taken, result) = if let Some((taken, mut candidate, deadline)) = self.waiting.take() {
            // A switch that waits for data on its target.
            match candidate.updated() {
                Ok(true) => {
                    let result = self.switch(taken.target.clone(), candidate);
                    (taken, result)
                }
                Ok(false) if Instant::now() < deadline => {
                    self.waiting = Some((taken, candidate, deadline));
                    return false;
                }
                Ok(false) => {
                    if let Some(control) = &self.control {
                        let said = format!("no data on {} in time: it still reads {previous}", taken.target);
                        control.answer(&taken, crom_shm::control::REMAP_NO_DATA, &said);
                    }
                    return false;
                }
                Err(e) => (taken, Err(e)),
            }
        } else {
            let Some(mut taken) = self.control.as_mut().and_then(ControlPort::asked) else { return false };
            let topic = crom_core::names::resolve(&self.record.namespace, &self.record.node, &taken.target)
                .map_err(Error::from)
                // A sealed system is not rewired.
                .and_then(|t| if t == previous { Ok(t) } else { self.sealed_against(&t).map(|()| t) });
            match (topic, taken.wait) {
                (Err(e), _) => (taken, Err(e)),
                (Ok(topic), _) if topic == previous => (taken, Ok(())),
                (Ok(topic), None) => {
                    let result = self.candidate(&topic).and_then(|c| self.switch(topic, c));
                    (taken, result)
                }
                (Ok(topic), Some(wait)) => match self.candidate(&topic) {
                    Ok(candidate) => {
                        taken.target = topic;
                        self.waiting = Some((taken, candidate, Instant::now() + wait));
                        // Data may be there already.
                        return self.outside();
                    }
                    Err(e) => (taken, Err(e)),
                },
            }
        };
        let (code, message) = crate::control::code_of(&result);
        let kept = self.control.as_ref().is_some_and(|c| c.answer(&taken, code, &message));
        if result.is_ok() && !kept && self.record.topic != previous {
            // Whoever asked gave up meanwhile: as it was.
            let _ = self.remap(&previous, None);
        }
        self.record.topic != previous
    }

    /// True when a sample newer than the last one taken is available.
    pub(crate) fn updated(&mut self) -> Result<bool, Error> {
        self.sources.updated()
    }

    /// Calls `f` with the newest sample if it has not been taken yet.
    pub(crate) fn take<R>(
        &mut self,
        f: impl FnOnce(&[u8]) -> Result<R, Error>,
    ) -> Result<Option<(R, SampleInfo)>, Error> {
        // The sample counts as taken even if `f` fails: a bad one must not be retried forever.
        let taken = self.sources.take()?.map(|(bytes, info)| (f(bytes), info));
        if taken.is_some() {
            self.note_expiry();
        }
        match taken {
            Some((value, info)) => Ok(Some((value?, info))),
            None => Ok(None),
        }
    }

    /// The newest sample if it has not been taken yet, borrowed from shared memory.
    pub(crate) fn take_borrowed(&mut self) -> Result<Option<(&[u8], SampleInfo)>, Error> {
        if self.sources.take()?.is_none() {
            return Ok(None);
        }
        self.note_expiry();
        Ok(self.held())
    }

    // What it handed out now stops being good when its writer said (Aud-8).
    fn note_expiry(&mut self) {
        self.expires_at = self.sources.current.and_then(|index| self.sources.expiry(index));
    }

    /// Whether what it handed out last is past what its writer said it is good for
    /// (Aud-8). No system call.
    pub(crate) fn expired(&self) -> bool {
        self.expires_at.is_some_and(|at| crom_shm::monotonic_now_ns() > at)
    }

    /// Calls `f` with the sample of each writer that has not been taken yet, oldest first.
    pub(crate) fn take_each(&mut self, f: impl FnMut(&[u8], SampleInfo) -> Result<(), Error>) -> Result<usize, Error> {
        let drained = self.sources.take_each(f);
        // What came last is what `get` gives from now on, for as long as its writer said.
        if !matches!(drained, Ok(0)) {
            self.note_expiry();
        }
        drained
    }

    /// Blocks until a newer sample is available, for at most `timeout`.
    pub(crate) fn wait(&mut self, timeout: Duration) -> Result<bool, Error> {
        self.sources.wait(timeout, false)
    }

    /// Blocks until a newer sample is available or a writer comes or goes, for at most
    /// `timeout`: a server sleeps so and still opens the reply topic of a client that comes.
    pub(crate) fn wait_or_writers(&mut self, timeout: Duration) -> Result<bool, Error> {
        self.sources.wait(timeout, true)
    }

    /// A number that changes whenever a writer of the topic comes or goes.
    pub(crate) fn writer_changes(&mut self) -> Result<u64, Error> {
        self.sources.refresh()?;
        Ok(self.sources.changes)
    }

    /// The writers of the topic that are not known to be gone, as (the number
    /// [`SampleInfo::writer`] gives each, the id of its slot, how many messages its history
    /// keeps); a writer that grew may show twice for a moment, with one number.
    pub(crate) fn writer_ids(&self) -> impl Iterator<Item = (u64, &str, u64)> {
        self.sources
            .list
            .iter()
            .filter(|s| !s.left && !s.reader.writer_known_gone())
            .map(|s| (s.key, s.writer.as_str(), s.history.as_ref().map_or(0, HistoryReader::depth)))
    }

    /// The newest sample, borrowed from shared memory. It stays pinned (and so
    /// unchanged) until the next call on this reader.
    pub(crate) fn latest(&mut self) -> Result<Option<(&[u8], SampleInfo)>, Error> {
        if self.sources.latest()?.is_some() {
            self.note_expiry();
            return Ok(self.held());
        }
        Ok(None)
    }

    /// The sample handed out last, still pinned; nothing is looked at.
    pub(crate) fn held(&self) -> Option<(&[u8], SampleInfo)> {
        self.sources.current.and_then(|index| self.sources.sample(index))
    }

    /// Whether some writer of the topic is attached and its process is alive.
    pub(crate) fn has_writer(&self) -> bool {
        self.sources.has_writer()
    }

    /// The directory of the store of its domain.
    pub(crate) fn base(&self) -> &std::path::Path {
        &self.base
    }

    /// How many live writers the topic has, as of the last look.
    pub(crate) fn writers(&self) -> usize {
        self.sources.writers()
    }

    /// How many messages of its topic it refused because their check did not match (D-110).
    pub(crate) fn refused(&self) -> u64 {
        self.sources.refused.total()
    }

    /// See [`crate::run::Port::between_cycles`]: the look at /proc a step does not make,
    /// and, for a real-time cycle, the writers that came or went.
    pub(crate) fn between_cycles(&mut self) {
        // What was refused inside a step is said now.
        self.sources.refused.say();
        self.sources.check_writers();
        if self.sources.deferred {
            // A failure (a writer of another type) is told when the input is read.
            let _ = self.sources.refresh();
        }
    }

    /// See [`crate::run::Port::prepare_realtime`].
    pub(crate) fn prepare_realtime(&mut self) {
        self.sources.deferred = true;
    }
}

static NEXT_WRITER: AtomicU64 = AtomicU64::new(0);

// An id no other writer of the machine has: the process and a counter within it.
fn writer_id() -> String {
    format!("{}-{}", std::process::id(), NEXT_WRITER.fetch_add(1, Ordering::Relaxed))
}

// The writer a slot belongs to: the slots it moves to when it reshapes are `<id>_<n>`.
fn lineage(writer: &str) -> &str {
    crom_core::endpoint::lineage(writer)
}

/// Byte-level writer: owns one slot of its topic.
#[derive(Debug)]
pub(crate) struct RawOut {
    domain: Domain,
    // Its memory, as it is now (see `shape`).
    shape: Shape,
    record: EndpointRecord,
    // Dropped before the writer: the record is gone when closing the slot announces it.
    _file: crate::record::Announced,
    writer: Writer,
    // The messages before the latest one, if the options ask for them.
    history: Option<HistoryWriter>,
    // The clock of the domain: what is published is stamped with it.
    clock: Clock,
    // Its place in the control page of its component, and whether a cycle is on (what
    // is asked from outside waits for its end).
    control: Option<ControlPort>,
    cycling: bool,
    // The activity it belongs to, if any: only its thread writes it while it runs (D-87).
    owner: Option<Arc<crate::Owner>>,
    // The faults of its domain, if this process accepts them and it is a topic (D-106),
    // and how many messages it was asked to publish (what a fault counts by).
    faults: Option<Arc<crate::faults::DomainFaults>>,
    asked: u64,
}

// What a topic is in the checks of its messages, if they are checked (D-110).
fn signer(record: &EndpointRecord) -> Option<u32> {
    record.integrity.then(|| crate::integrity::topic_id(&record.topic, &record.type_hash.0))
}

// The bytes of a message changed (D-106): all but the header of its encoding, so that the
// header still says what it is and the rest is wrong.
fn corrupt(bytes: &[u8]) -> Vec<u8> {
    bytes.iter().enumerate().map(|(i, b)| if i < 4 { *b } else { b ^ 0x5A }).collect()
}

impl RawOut {
    pub(crate) fn create(domain: &Domain, record: EndpointRecord, shape: Shape) -> Result<Self, Error> {
        let (record, writer, history, file) = Self::open(domain, record, &shape, writer_id())?;
        let clock = Clock::of(domain)?;
        let control = ControlPort::attach(domain, &record, crom_shm::control::PortKind::Output);
        crate::describe::memory(&record, &shape);
        // A topic of its own: not the hidden ones services and actions travel on.
        let topic = record.direction == crom_core::endpoint::Direction::Publisher
            && !record.topic.split('/').any(|part| part.starts_with('_'));
        let faults = if topic { crate::faults::of(domain) } else { None };
        Ok(RawOut {
            faults,
            asked: 0,
            domain: domain.clone(),
            shape,
            record,
            writer,
            history,
            clock,
            _file: file,
            control,
            cycling: false,
            owner: None,
        })
    }

    // Makes the output belong to an activity: one owner, for good.
    pub(crate) fn adopt(&mut self, owner: &Arc<crate::Owner>) -> Result<(), Error> {
        match &self.owner {
            Some(had) if !Arc::ptr_eq(had, owner) => Err(Error::Activity {
                port: self.record.topic.clone(),
                what: format!("it belongs to activity '{}', not to '{}'", had.name(), owner.name()),
            }),
            _ => {
                self.owner = Some(owner.clone());
                Ok(())
            }
        }
    }

    // Whether this thread may write it now: one check of a thread-local word.
    fn may_write(&self) -> Result<(), Error> {
        match &self.owner {
            Some(owner) => owner.check(&self.record.topic),
            None => crate::activity::may_write_unowned(&self.record.namespace, &self.record.node, &self.record.topic),
        }
    }

    fn open(
        domain: &Domain,
        record: EndpointRecord,
        shape: &Shape,
        slot: String,
    ) -> Result<(EndpointRecord, Writer, Option<HistoryWriter>, crate::record::Announced), Error> {
        let record = EndpointRecord { slot, capacity: shape.capacity as u64, fixed: shape.fixed, ..record };
        let base = domain.shm_dir();
        let wrap = |e| shm_error(&record.topic, &record.ros_type, e);
        // What writers that died left in the topic goes away when a new one arrives.
        for other in crom_shm::writers(base, &record.topic).map_err(wrap)? {
            if let Ok(slot) = crom_shm::slot_name(&record.topic, &other) {
                let _ = crom_shm::remove_stale(base, &slot);
            }
        }
        let slot = crom_shm::slot_name(&record.topic, &record.slot).map_err(wrap)?;
        let (writer, history) = shape.create(base, &slot, &record.type_hash.0).map_err(wrap)?;
        // Announced only once the slot really exists, and the change told again: who looked
        // when the slot appeared did not find the record yet.
        let file = crate::record::Announced::publish(&domain.endpoints_dir(), &record)?;
        writer.announce();
        Ok((record, writer, history, file))
    }

    /// Moves this writer to another topic name. The new slot is created first; the
    /// old one is closed, and its readers see that it lost this writer. On error
    /// nothing changes.
    pub(crate) fn remap(&mut self, name: &str) -> Result<(), Error> {
        let topic = crom_core::names::resolve(&self.record.namespace, &self.record.node, name)?;
        if topic == self.record.topic {
            return Ok(());
        }
        let node = crom_core::names::node_fqn(&self.record.namespace, &self.record.node)?;
        crate::sealed::check_remap(self.domain.shm_dir(), &node, &topic)?;
        let record = EndpointRecord { topic, ..self.record.clone() };
        let (record, writer, history, file) = Self::open(&self.domain, record, &self.shape, writer_id())?;
        self.record = record;
        // The old record goes before the old slot, whose closing announces it.
        self._file = file;
        self.writer = writer;
        self.history = history;
        if let Some(control) = &self.control {
            control.moved(&self.record.topic);
        }
        Ok(())
    }

    /// See [`crate::run::Port::prepare_realtime`]: an elastic output takes the memory it
    /// will have for good, once, before the cycles start.
    pub(crate) fn prepare_realtime(&mut self) -> Result<(), Error> {
        if self.shape.fixed {
            return Ok(());
        }
        let shape = self.shape.fixed_for_realtime(&self.record.topic)?;
        self.reshape(shape)
    }

    /// Writes with memory of shape `shape` from now on: a new writer of the same topic,
    /// which its readers find as any writer that arrives; the old one goes. On error
    /// nothing changes.
    fn reshape(&mut self, shape: Shape) -> Result<(), Error> {
        let record = EndpointRecord { grown: self.record.grown.saturating_add(1), ..self.record.clone() };
        // Its readers tell the new slot by its name: the same writer, moved.
        let slot = format!("{}_{}", lineage(&self.record.slot), record.grown);
        let (record, mut writer, history, file) = Self::open(&self.domain, record, &shape, slot)?;
        writer.continue_from(self.writer.seq());
        // What the old slot kept goes on in the new one: a reader that never saw the old one
        // (it lived between two of its looks) still gets all of it.
        if let (Some(old), Some(new)) = (&self.history, &history) {
            if let Ok(Some(mut past)) = HistoryReader::open(old.path(), true) {
                past.read(|p| drop(new.push_checked(p.bytes, p.seq, p.stamp, p.check)));
            }
        }
        crate::describe::memory(&record, &shape);
        self.record = record;
        self.shape = shape;
        // The old record goes before the old slot, whose closing announces it.
        self._file = file;
        self.writer = writer;
        self.history = history;
        Ok(())
    }

    /// Does what was asked of it from outside (`crom remap`), if anything: whether it
    /// writes elsewhere now. One load when nothing was asked. An output does not wait
    /// for data: it is the one that brings it.
    pub(crate) fn outside(&mut self) -> bool {
        if self.cycling || !self.control.as_ref().is_some_and(ControlPort::news) {
            return false;
        }
        let Some(taken) = self.control.as_mut().and_then(ControlPort::asked) else { return false };
        let previous = self.record.topic.clone();
        let result = self.remap(&taken.target);
        let (code, message) = crate::control::code_of(&result);
        let kept = self.control.as_ref().is_some_and(|c| c.answer(&taken, code, &message));
        if result.is_ok() && !kept && self.record.topic != previous {
            let _ = self.remap(&previous);
        }
        self.record.topic != previous
    }

    pub(crate) fn topic(&self) -> &str {
        &self.record.topic
    }

    /// The id of its slot: who it is among the writers of its topic.
    pub(crate) fn writer_id(&self) -> &str {
        &self.record.slot
    }

    // What the faults declared do to the next message (D-106): one load while there are none.
    fn fault(&mut self) -> crate::faults::Write {
        self.asked += 1;
        match &self.faults {
            Some(f) => f.write(&self.record.topic, self.asked),
            None => crate::faults::Write::default(),
        }
    }

    pub(crate) fn set(&mut self, bytes: &[u8]) -> Result<u64, Error> {
        self.may_write()?;
        self.outside();
        let fault = self.fault();
        if fault.skip {
            // Not published: the number of the last one that was.
            return Ok(self.writer.seq());
        }
        let corrupted: Vec<u8>;
        let good = bytes;
        let bytes = if fault.corrupt {
            corrupted = corrupt(bytes);
            &corrupted
        } else {
            bytes
        };
        let stamp = self.clock.now().nanoseconds().saturating_add(fault.stamp_ns);
        // Checked as it was given: a fault that changed its bytes is a damage the check shows.
        let (signer, given) = (signer(&self.record), good);
        let mut check = Check::NONE;
        let seq = loop {
            let check_of = |seq| {
                check = signer.map_or(Check::NONE, |topic| Check::of(topic, seq, stamp, given));
                check
            };
            match self.writer.set_checked(bytes, stamp, check_of) {
                Ok(seq) => break seq,
                // Not room enough: an elastic slot is made larger, and it goes there.
                Err(e) => match self.shape.grow_for(&e) {
                    Some(shape) => self.reshape(shape)?,
                    None => return Err(shm_error(&self.record.topic, &self.record.ros_type, e)),
                },
            }
        };
        if let Some(history) = &self.history {
            // It fits: the topic just took it.
            let _ = history.push_checked(bytes, seq, stamp, check);
        }
        Ok(seq)
    }

    /// Lends a buffer of the full capacity to `encode`, which returns how many
    /// bytes the message takes; publishes exactly those. Nothing is published
    /// if `encode` fails or the message does not fit. In an elastic slot, a message that
    /// does not fit makes it larger, and `encode` is called again.
    pub(crate) fn set_in_place(
        &mut self,
        mut encode: impl FnMut(&mut [u8]) -> Result<usize, MessageError>,
    ) -> Result<u64, Error> {
        self.may_write()?;
        self.outside();
        let fault = self.fault();
        if fault.skip {
            return Ok(self.writer.seq());
        }
        let (mut loan, len, loan_seq) = loop {
            let capacity = self.writer.capacity();
            let loan_seq = self.writer.seq() + 1;
            let room = match self.writer.loan(capacity) {
                Ok(mut loan) => {
                    let topic = &self.record.topic;
                    let len = encode(&mut loan).map_err(|e| Error::Message { topic: topic.clone(), reason: e.0 })?;
                    if len <= capacity {
                        break (loan, len, loan_seq);
                    }
                    // Nothing published: the loan, unused from here on, is given back.
                    self.shape.for_message(len).ok_or_else(|| Error::TooLarge {
                        topic: topic.clone(),
                        len,
                        capacity,
                    })?
                }
                Err(e) => match self.shape.grow_for(&e) {
                    Some(shape) => shape,
                    None => return Err(shm_error(&self.record.topic, &self.record.ros_type, e)),
                },
            };
            self.reshape(room)?;
        };
        loan.truncate(len);
        let stamp = self.clock.now().nanoseconds().saturating_add(fault.stamp_ns);
        // Checked as it was encoded, before a fault changes it (D-110).
        let check = signer(&self.record).map_or(Check::NONE, |topic| Check::of(topic, loan_seq, stamp, &loan));
        if fault.corrupt {
            let changed = corrupt(&loan);
            loan.copy_from_slice(&changed);
        }
        if let Some(history) = &self.history {
            // This writer is the only one of its slot: the number the commit gives is known.
            let _ = history.push_checked(&loan, loan_seq, stamp, check);
        }
        Ok(loan.commit_checked(stamp, check))
    }

    // A cycle begins: what was asked from outside is done now, and not again until it ends.
    pub(crate) fn begin_cycle(&mut self) {
        self.cycling = false;
        self.outside();
        self.cycling = true;
    }

    pub(crate) fn end_cycle(&mut self) {
        self.cycling = false;
    }

    pub(crate) fn capacity(&self) -> usize {
        self.writer.capacity()
    }

    pub(crate) fn readers(&self) -> usize {
        self.writer.readers()
    }
}

/// A topic open for reading.
#[derive(Debug)]
pub struct In<T> {
    raw: RawIn,
    value: Option<T>,
    // The value before, decoded into next time: what it holds is reused.
    spare: Option<T>,
    info: Option<SampleInfo>,
    cycle: Snapshot,
}

// Decodes `bytes` into `spare` and makes it the value, the old value becoming the next
// spare: in steady state strings and sequences reuse what they hold (D-47). A message that
// cannot be decoded leaves the value as it was.
fn keep<T: Message>(value: &mut Option<T>, spare: &mut Option<T>, bytes: &[u8], topic: &str) -> Result<(), Error> {
    let failed = |e: MessageError| Error::Message { topic: topic.to_string(), reason: e.0 };
    match spare {
        Some(old) => old.decode_into(bytes).map_err(failed)?,
        None => *spare = Some(T::decode(bytes).map_err(failed)?),
    }
    std::mem::swap(value, spare);
    Ok(())
}

impl<T: Message> In<T> {
    pub(crate) fn new(raw: RawIn) -> Self {
        In { raw, value: None, spare: None, info: None, cycle: Snapshot::default() }
    }

    /// Fully qualified topic name.
    pub fn topic(&self) -> &str {
        self.raw.topic()
    }

    /// The latest value, or `None` if nothing was ever written.
    ///
    /// The reference is valid until the next call. The value stays available
    /// after its writer is gone. If the topic has several writers, this is the
    /// value published last, whoever wrote it; see [`In::drain`] to get one from each.
    ///
    /// Inside a cycle of [`crate::Component::run`] it is the value the topic held when
    /// the cycle began, however many times it is asked.
    pub fn get(&mut self) -> Result<Option<&T>, Error> {
        self.outside();
        self.settle()?;
        if !self.cycle.frozen {
            let topic = self.raw.topic_shared();
            let (value, spare) = (&mut self.value, &mut self.spare);
            if let Some(((), info)) = self.raw.take(|bytes| keep(value, spare, bytes, &topic))? {
                self.info = Some(info);
            }
        }
        // Past what its writer said it is good for (Options::valid_for): none.
        if self.expired() {
            return Ok(None);
        }
        Ok(self.value.as_ref())
    }

    // Whether its value is past what its writer said it is good for (Aud-8): as of the
    // start of the cycle inside one, now otherwise.
    fn expired(&self) -> bool {
        if self.cycle.frozen {
            self.cycle.expired
        } else {
            self.raw.expired()
        }
    }

    // Decodes the sample taken when the cycle began, if that is still to be done.
    fn settle(&mut self) -> Result<(), Error> {
        let Some(info) = self.cycle.pending.take() else { return Ok(()) };
        let Some((bytes, _)) = self.raw.held() else { return Ok(()) };
        keep(&mut self.value, &mut self.spare, bytes, self.raw.topic())?;
        self.info = Some(info);
        Ok(())
    }

    /// The freshness contract of this input for [`crate::Component::run`]: a cycle only
    /// runs if the input has a value at most `max_age` old by its source timestamp.
    /// `None` (the default) asks for nothing.
    pub fn set_max_age(&mut self, max_age: Option<Duration>) {
        self.raw.described_max_age(max_age);
        self.cycle.max_age = max_age;
    }

    /// The freshness contract set with [`In::set_max_age`].
    pub fn max_age(&self) -> Option<Duration> {
        self.cycle.max_age
    }

    /// Like [`In::get`], but only if the value is at most `max_age` old by its
    /// source timestamp. A value that outlived its writer, or a writer that
    /// stalled, gives `None` instead of stale data.
    ///
    /// The age compares the writer's clock with this machine's: across machines
    /// it is only as good as their clock synchronization.
    pub fn get_fresh(&mut self, max_age: Duration) -> Result<Option<&T>, Error> {
        self.get()?;
        Ok(if fresh(self.age(), max_age) && !self.expired() { self.value.as_ref() } else { None })
    }

    /// True when a value newer than the one last returned by [`In::get`] is available.
    /// Inside a cycle: whether the cycle began with a new value.
    pub fn updated(&mut self) -> Result<bool, Error> {
        self.outside();
        if self.cycle.frozen {
            return Ok(self.cycle.fresh);
        }
        self.raw.updated()
    }

    /// Blocks until [`In::updated`] would be true, for at most `timeout`.
    ///
    /// Returns `false` on timeout. Sleeps in the kernel without polling while the
    /// topic has a writer. Not for a real-time thread that must not block.
    pub fn wait(&mut self, timeout: Duration) -> Result<bool, Error> {
        self.outside();
        // A step has a pace to keep: it looks (`updated`), it does not wait.
        if !timeout.is_zero() {
            crate::run::may_wait(self.topic(), "wait()", "updated() and get()")?;
        }
        self.raw.wait(timeout)
    }

    /// Sequence and timestamp of the value last returned by [`In::get`].
    pub fn info(&self) -> Option<SampleInfo> {
        self.info
    }

    /// How old the value last returned by [`In::get`] is, by its source timestamp and the
    /// clock of the domain (a simulator's or a recording's when they drive it); zero if it
    /// is stamped ahead. `None` before any value.
    pub fn age(&self) -> Option<Duration> {
        self.info.map(|info| self.raw.clock().age_of(info.stamp))
    }

    /// Points this input at another topic of the same type, while running.
    ///
    /// The name is resolved like in `connect_in`. The value read from the old topic
    /// is forgotten: [`In::get`] returns `None` until the new topic has data. If
    /// the new topic exists with another type, an error is returned and nothing changes.
    pub fn remap(&mut self, name: &str) -> Result<(), Error> {
        let before = self.raw.topic().to_string();
        self.raw.remap(name, None)?;
        if self.raw.topic() != before {
            self.value = None;
            self.info = None;
            self.cycle.pending = None;
            self.cycle.fresh = false;
        }
        Ok(())
    }

    /// Like [`In::remap`], but switches only once the new topic has data, so the
    /// input is never left without a value. Returns `false`, changing nothing,
    /// if no data arrives within `timeout`.
    pub fn remap_when_ready(&mut self, name: &str, timeout: Duration) -> Result<bool, Error> {
        let before = self.raw.topic().to_string();
        let switched = self.raw.remap(name, Some(timeout))?;
        if switched && self.raw.topic() != before {
            self.value = None;
            self.info = None;
            self.cycle.pending = None;
            self.cycle.fresh = false;
        }
        Ok(switched)
    }

    /// Whether the topic currently has a live writer.
    pub fn has_writer(&self) -> bool {
        self.raw.has_writer()
    }

    /// How many live writers the topic has, as of the last read.
    pub fn writers(&self) -> usize {
        self.raw.writers()
    }

    /// How many messages of its topic it refused because their check did not match, with
    /// integrity on (see [`crate::Options::integrity`]): they were as if they had not come.
    pub fn refused(&self) -> u64 {
        self.raw.refused()
    }

    /// Calls `f` with the new value of every writer of the topic, oldest first,
    /// and returns how many there were. Afterwards [`In::get`] returns the last one.
    ///
    /// Where [`In::get`] keeps only the value published last, this gives the
    /// latest of each writer: what a topic like `/tf`, fed by several
    /// components with different data, needs. A writer that publishes twice
    /// between two calls still contributes only its newest value.
    ///
    /// Inside a cycle it still looks at the topic when called: it is not part of the
    /// picture taken when the cycle began.
    pub fn drain(&mut self, mut f: impl FnMut(&T, SampleInfo)) -> Result<usize, Error> {
        self.outside();
        self.settle()?;
        let topic = self.raw.topic_shared();
        let (value, spare, last) = (&mut self.value, &mut self.spare, &mut self.info);
        self.raw.take_each(|bytes, info| {
            keep(value, spare, bytes, &topic)?;
            if let Some(decoded) = value.as_ref() {
                f(decoded, info);
            }
            *last = Some(info);
            Ok(())
        })
    }

    // What was asked from outside (`crom remap`), done between cycles: what the old topic
    // gave is forgotten.
    fn outside(&mut self) {
        if !self.cycle.frozen && self.raw.outside() {
            self.value = None;
            self.info = None;
            self.cycle.pending = None;
            self.cycle.fresh = false;
        }
    }
}

impl<T: Viewable> In<T> {
    /// The latest value read in place, or `None` if nothing was ever written.
    ///
    /// Unlike [`In::get`], nothing is copied: the view borrows shared memory,
    /// which stays untouched until the next call on this reader. For images and
    /// point clouds this avoids copying the data.
    ///
    /// Inside a cycle it is the value the topic held when the cycle began.
    pub fn view(&mut self) -> Result<Option<T::View<'_>>, Error> {
        self.outside();
        let topic = self.raw.topic_shared();
        let sample = if self.cycle.frozen {
            self.raw.held()
        } else {
            // What a cycle left to decode is not lost for a later `get`.
            self.settle()?;
            self.raw.latest()?
        };
        let Some((bytes, info)) = sample else { return Ok(None) };
        self.info = Some(info);
        T::view(bytes).map(Some).map_err(|e| Error::Message { topic: topic.to_string(), reason: e.0 })
    }
}

impl<T> crate::trigger::sealed::Sealed for In<T> {}
impl<T> crate::trigger::InputPort for In<T> {
    fn topic_now(&self) -> Arc<crate::trigger::TopicNow> {
        self.raw.topic_now()
    }
}

impl<T: Message> Port for In<T> {
    fn port_kind(&self) -> &'static str {
        "input"
    }

    fn prepare_realtime(&mut self) -> Result<(), Error> {
        self.raw.prepare_realtime();
        Ok(())
    }

    fn begin_cycle(&mut self, now: Time) -> Result<PortState, Error> {
        self.outside();
        let taken = self.raw.take_borrowed()?.map(|(_, info)| info);
        self.cycle.begin(taken);
        self.cycle.expired = self.raw.expired();
        Ok(self.cycle.state(now, self.info))
    }

    fn end_cycle(&mut self) {
        self.cycle.frozen = false;
    }

    fn port_topic(&self) -> &str {
        self.raw.topic()
    }

    fn between_cycles(&mut self) {
        self.raw.between_cycles();
        // What is asked from outside (`crom remap`) is taken between cycles too: an activity
        // that sleeps until data comes would otherwise never take it.
        self.outside();
    }

    fn wait_data(&mut self, timeout: Duration) -> Option<bool> {
        Some(self.raw.wait(timeout).unwrap_or(false))
    }
}

// Whether `bytes` is a little-endian CDR message: its header, at least.
fn is_cdr(bytes: &[u8]) -> bool {
    matches!(bytes, [0x00, 0x01, _, _, ..])
}

fn not_cdr(topic: &str) -> Error {
    Error::Argument(format!("not a little-endian CDR message: {topic}"))
}

/// A topic open for writing.
#[derive(Debug)]
pub struct Out<T> {
    raw: RawOut,
    buffer: Vec<u8>,
    _type: PhantomData<fn(&T)>,
}

impl<T: Message> Out<T> {
    pub(crate) fn new(raw: RawOut) -> Self {
        Out { raw, buffer: Vec::new(), _type: PhantomData }
    }

    /// Fully qualified topic name.
    pub fn topic(&self) -> &str {
        self.raw.topic()
    }

    /// Largest encoded message this topic accepts.
    pub fn capacity(&self) -> usize {
        self.raw.capacity()
    }

    /// How many inputs read this output right now: those of this machine, and one for
    /// the gateway while somebody outside (a ROS 2 node, another machine) asks for the
    /// topic. For work that is only worth doing when somebody looks. It costs no system
    /// call; an input whose process died counts until its place is reclaimed.
    pub fn readers(&self) -> usize {
        self.raw.readers()
    }

    /// Moves this output to another topic name, while running.
    ///
    /// This output joins the writers of the new topic and leaves the old one,
    /// whose readers keep their last value. Sequence numbers start again at 1.
    /// On error nothing changes.
    pub fn remap(&mut self, name: &str) -> Result<(), Error> {
        self.raw.remap(name)
    }

    /// Publishes a value. Returns its sequence number.
    pub fn set(&mut self, value: &T) -> Result<u64, Error> {
        if T::IN_PLACE {
            return self.raw.set_in_place(|buf| value.encode_into(buf));
        }
        self.buffer.clear();
        let topic = self.raw.topic();
        value.encode(&mut self.buffer).map_err(|e| Error::Message { topic: topic.to_string(), reason: e.0 })?;
        self.raw.set(&self.buffer)
    }
}

/// A topic open for reading, with values decoded from the type definition at run time.
#[derive(Debug)]
pub struct DynIn {
    raw: RawIn,
    codec: Codec,
    value: Option<Value>,
    info: Option<SampleInfo>,
    cycle: Snapshot,
}

impl DynIn {
    pub(crate) fn new(raw: RawIn, codec: Codec) -> Self {
        DynIn { raw, codec, value: None, info: None, cycle: Snapshot::default() }
    }

    /// Fully qualified topic name.
    pub fn topic(&self) -> &str {
        self.raw.topic()
    }

    /// The latest value, or `None` if nothing was ever written.
    /// Inside a cycle, the value the topic held when the cycle began: see [`In::get`].
    pub fn get(&mut self) -> Result<Option<&Value>, Error> {
        self.outside();
        self.settle()?;
        if !self.cycle.frozen {
            let (codec, topic) = (&self.codec, self.raw.topic_shared());
            let taken = self.raw.take(|bytes| {
                codec.decode(bytes).map_err(|e| Error::Message { topic: topic.to_string(), reason: e.to_string() })
            })?;
            if let Some((value, info)) = taken {
                self.value = Some(value);
                self.info = Some(info);
            }
        }
        // Past what its writer said it is good for (Options::valid_for): none.
        let expired = if self.cycle.frozen { self.cycle.expired } else { self.raw.expired() };
        if expired {
            return Ok(None);
        }
        Ok(self.value.as_ref())
    }

    // Decodes the sample taken when the cycle began, if that is still to be done.
    fn settle(&mut self) -> Result<(), Error> {
        let Some(info) = self.cycle.pending.take() else { return Ok(()) };
        let Some((bytes, _)) = self.raw.held() else { return Ok(()) };
        let value = self
            .codec
            .decode(bytes)
            .map_err(|e| Error::Message { topic: self.raw.topic().to_string(), reason: e.to_string() })?;
        self.value = Some(value);
        self.info = Some(info);
        Ok(())
    }

    /// The freshness contract of this input. See [`In::set_max_age`].
    pub fn set_max_age(&mut self, max_age: Option<Duration>) {
        self.raw.described_max_age(max_age);
        self.cycle.max_age = max_age;
    }

    /// The freshness contract set with [`DynIn::set_max_age`].
    pub fn max_age(&self) -> Option<Duration> {
        self.cycle.max_age
    }

    /// True when a value newer than the one last returned by [`DynIn::get`] is available.
    /// Inside a cycle: whether the cycle began with a new value.
    pub fn updated(&mut self) -> Result<bool, Error> {
        self.outside();
        if self.cycle.frozen {
            return Ok(self.cycle.fresh);
        }
        self.raw.updated()
    }

    /// Blocks until [`DynIn::updated`] would be true, for at most `timeout`.
    ///
    /// Returns `false` on timeout. Sleeps in the kernel without polling while the
    /// topic has a writer. Not for a real-time thread that must not block.
    pub fn wait(&mut self, timeout: Duration) -> Result<bool, Error> {
        self.outside();
        // A step has a pace to keep: it looks (`updated`), it does not wait.
        if !timeout.is_zero() {
            crate::run::may_wait(self.topic(), "wait()", "updated() and get()")?;
        }
        self.raw.wait(timeout)
    }

    /// Sequence and timestamp of the value last returned by [`DynIn::get`].
    pub fn info(&self) -> Option<SampleInfo> {
        self.info
    }

    /// How old the value last returned by [`DynIn::get`] is. See [`In::age`].
    pub fn age(&self) -> Option<Duration> {
        self.info.map(|info| self.raw.clock().age_of(info.stamp))
    }

    /// Points this input at another topic of the same type, while running. See [`In::remap`].
    pub fn remap(&mut self, name: &str) -> Result<(), Error> {
        let before = self.raw.topic().to_string();
        self.raw.remap(name, None)?;
        if self.raw.topic() != before {
            self.value = None;
            self.info = None;
            self.cycle.pending = None;
            self.cycle.fresh = false;
        }
        Ok(())
    }

    /// Whether the topic currently has a live writer.
    pub fn has_writer(&self) -> bool {
        self.raw.has_writer()
    }

    /// How many live writers the topic has, as of the last read.
    pub fn writers(&self) -> usize {
        self.raw.writers()
    }

    /// How many messages of its topic it refused because their check did not match, with
    /// integrity on (see [`crate::Options::integrity`]): they were as if they had not come.
    pub fn refused(&self) -> u64 {
        self.raw.refused()
    }

    /// Calls `f` with the new value of every writer of the topic, oldest first. See [`In::drain`].
    pub fn drain(&mut self, mut f: impl FnMut(&Value, SampleInfo)) -> Result<usize, Error> {
        self.outside();
        self.settle()?;
        let (codec, topic) = (&self.codec, self.raw.topic_shared());
        let (value, last) = (&mut self.value, &mut self.info);
        self.raw.take_each(|bytes, info| {
            let decoded =
                codec.decode(bytes).map_err(|e| Error::Message { topic: topic.to_string(), reason: e.to_string() })?;
            f(&decoded, info);
            *value = Some(decoded);
            *last = Some(info);
            Ok(())
        })
    }

    // What was asked from outside (`crom remap`), done between cycles: what the old topic
    // gave is forgotten.
    fn outside(&mut self) {
        if !self.cycle.frozen && self.raw.outside() {
            self.value = None;
            self.info = None;
            self.cycle.pending = None;
            self.cycle.fresh = false;
        }
    }
}

impl crate::trigger::sealed::Sealed for DynIn {}
impl crate::trigger::InputPort for DynIn {
    fn topic_now(&self) -> Arc<crate::trigger::TopicNow> {
        self.raw.topic_now()
    }
}

impl Port for DynIn {
    fn port_kind(&self) -> &'static str {
        "input"
    }

    fn prepare_realtime(&mut self) -> Result<(), Error> {
        self.raw.prepare_realtime();
        Ok(())
    }

    fn begin_cycle(&mut self, now: Time) -> Result<PortState, Error> {
        self.outside();
        let taken = self.raw.take_borrowed()?.map(|(_, info)| info);
        self.cycle.begin(taken);
        self.cycle.expired = self.raw.expired();
        Ok(self.cycle.state(now, self.info))
    }

    fn end_cycle(&mut self) {
        self.cycle.frozen = false;
    }

    fn port_topic(&self) -> &str {
        self.raw.topic()
    }

    fn between_cycles(&mut self) {
        self.raw.between_cycles();
        // What is asked from outside (`crom remap`) is taken between cycles too: an activity
        // that sleeps until data comes would otherwise never take it.
        self.outside();
    }
}

/// A topic open for writing, with values encoded from the type definition at run time.
#[derive(Debug)]
pub struct DynOut {
    raw: RawOut,
    codec: Codec,
}

impl DynOut {
    pub(crate) fn new(raw: RawOut, codec: Codec) -> Self {
        DynOut { raw, codec }
    }

    /// Fully qualified topic name.
    pub fn topic(&self) -> &str {
        self.raw.topic()
    }

    /// How many inputs read this output right now. See [`Out::readers`].
    pub fn readers(&self) -> usize {
        self.raw.readers()
    }

    /// Moves this output to another topic name, while running. See [`Out::remap`].
    pub fn remap(&mut self, name: &str) -> Result<(), Error> {
        self.raw.remap(name)
    }

    /// Publishes a value. Returns its sequence number.
    pub fn set(&mut self, value: &Value) -> Result<u64, Error> {
        let bytes = self
            .codec
            .encode(value)
            .map_err(|e| Error::Message { topic: self.raw.topic().to_string(), reason: e.to_string() })?;
        self.raw.set(&bytes)
    }
}

/// A topic open for reading, as encoded bytes (CDR, with its 4-byte header).
///
/// For code that brings its own encoding: bindings to other languages, bridges, recorders.
#[derive(Debug)]
pub struct BytesIn {
    raw: RawIn,
    // Information of the sample handed out last.
    last: Option<SampleInfo>,
    // A cycle took a sample that `take` has not handed out yet.
    owed: bool,
    cycle: Snapshot,
}

// What fresh is, for every input and binding (D-118): there is a value, and it is at most
// `max_age` old by its source timestamp.
fn fresh(age: Option<Duration>, max_age: Duration) -> bool {
    age.is_some_and(|age| age <= max_age)
}

impl BytesIn {
    pub(crate) fn new(raw: RawIn) -> Self {
        BytesIn { raw, last: None, owed: false, cycle: Snapshot::default() }
    }

    /// How old the sample handed out last is. See [`In::age`].
    pub fn age(&self) -> Option<Duration> {
        self.last.map(|info| self.raw.clock().age_of(info.stamp))
    }

    /// Whether the sample handed out last is at most `max_age` old (see [`In::get_fresh`]),
    /// and still good by what its writer said (see [`crate::Options::valid_for`]).
    pub fn fresh(&self, max_age: Duration) -> bool {
        fresh(self.age(), max_age) && !self.expired()
    }

    /// Whether the sample handed out last is past what its writer said it is good for (see
    /// [`crate::Options::valid_for`]). Inside a cycle, as when it began: the same all
    /// through the step.
    pub fn expired(&self) -> bool {
        if self.cycle.frozen {
            self.cycle.expired
        } else {
            self.raw.expired()
        }
    }

    /// Fully qualified topic name.
    pub fn topic(&self) -> &str {
        self.raw.topic()
    }

    /// True when a sample newer than the last one taken is available.
    /// Inside a cycle: whether its picture holds a sample not taken yet.
    pub fn updated(&mut self) -> Result<bool, Error> {
        self.outside();
        if self.cycle.frozen || self.owed {
            return Ok(self.owed);
        }
        self.raw.updated()
    }

    /// The freshness contract of this input. See [`In::set_max_age`].
    pub fn set_max_age(&mut self, max_age: Option<Duration>) {
        self.raw.described_max_age(max_age);
        self.cycle.max_age = max_age;
    }

    /// The freshness contract set with [`BytesIn::set_max_age`].
    pub fn max_age(&self) -> Option<Duration> {
        self.cycle.max_age
    }

    /// Blocks until [`BytesIn::updated`] would be true, for at most `timeout`.
    pub fn wait(&mut self, timeout: Duration) -> Result<bool, Error> {
        self.outside();
        // A step has a pace to keep: it looks (`updated`), it does not wait.
        if !timeout.is_zero() {
            crate::run::may_wait(self.topic(), "wait()", "updated() and get()")?;
        }
        self.raw.wait(timeout)
    }

    /// The newest sample if it has not been taken yet, borrowed from shared memory.
    /// It stays untouched until the next call on this input.
    ///
    /// Inside a cycle of [`crate::Component::run`] it is the sample of its picture, if
    /// it was not taken yet; it is handed out once. A sample that a cycle took and
    /// nobody asked for is not lost: it is handed out later, unless a newer one came.
    pub fn take(&mut self) -> Result<Option<(&[u8], SampleInfo)>, Error> {
        self.outside();
        if self.cycle.frozen {
            if !self.owed || self.cycle.expired {
                return Ok(None);
            }
            self.owed = false;
            return Ok(self.raw.held());
        }
        if self.owed {
            self.owed = false;
            if !self.raw.updated()? {
                return Ok(if self.raw.expired() { None } else { self.raw.held() });
            }
        }
        let info = self.raw.take_borrowed()?.map(|(_, info)| info);
        if info.is_some() {
            self.last = info;
        }
        // Past what its writer said it is good for (Options::valid_for): none.
        if info.is_none() || self.raw.expired() {
            return Ok(None);
        }
        Ok(self.raw.held())
    }

    /// The newest sample the topic holds, taken before or not, borrowed from shared memory.
    /// Inside a cycle: the one the topic held when the cycle began.
    pub fn latest(&mut self) -> Result<Option<(&[u8], SampleInfo)>, Error> {
        self.outside();
        if self.cycle.frozen {
            return Ok(if self.cycle.expired { None } else { self.raw.held() });
        }
        let info = self.raw.latest()?.map(|(_, info)| info);
        if info.is_some() {
            self.last = info;
        }
        if info.is_none() || self.raw.expired() {
            return Ok(None);
        }
        Ok(self.raw.held())
    }

    /// Calls `f` with the new sample of every writer of the topic, oldest first. See [`In::drain`].
    pub fn drain(&mut self, mut f: impl FnMut(&[u8], SampleInfo)) -> Result<usize, Error> {
        self.outside();
        self.raw.take_each(|bytes, info| {
            f(bytes, info);
            Ok(())
        })
    }

    /// Points this input at another topic of the same type, while running. See [`In::remap`].
    pub fn remap(&mut self, name: &str) -> Result<(), Error> {
        self.remap_when(name, None).map(|_| ())
    }

    /// Like [`BytesIn::remap`], but only once the new topic has data. See [`In::remap_when_ready`].
    pub fn remap_when_ready(&mut self, name: &str, timeout: Duration) -> Result<bool, Error> {
        self.remap_when(name, Some(timeout))
    }

    fn remap_when(&mut self, name: &str, wait: Option<Duration>) -> Result<bool, Error> {
        let before = self.raw.topic().to_string();
        let switched = self.raw.remap(name, wait)?;
        if switched && self.raw.topic() != before {
            // What was read from the old topic says nothing about the new one.
            self.last = None;
            self.owed = false;
            self.cycle.fresh = false;
        }
        Ok(switched)
    }

    /// Whether the topic currently has a live writer.
    pub fn has_writer(&self) -> bool {
        self.raw.has_writer()
    }

    /// How many live writers the topic has, as of the last read.
    pub fn writers(&self) -> usize {
        self.raw.writers()
    }

    /// How many messages of its topic it refused because their check did not match, with
    /// integrity on (see [`crate::Options::integrity`]): they were as if they had not come.
    pub fn refused(&self) -> u64 {
        self.raw.refused()
    }

    // What was asked from outside (`crom remap`), done between cycles: what the old topic
    // gave is forgotten.
    fn outside(&mut self) {
        if !self.cycle.frozen && self.raw.outside() {
            self.last = None;
            self.owed = false;
            self.cycle.fresh = false;
        }
    }
}

impl crate::trigger::sealed::Sealed for BytesIn {}
impl crate::trigger::InputPort for BytesIn {
    fn topic_now(&self) -> Arc<crate::trigger::TopicNow> {
        self.raw.topic_now()
    }
}

impl Port for BytesIn {
    fn port_kind(&self) -> &'static str {
        "input"
    }

    fn prepare_realtime(&mut self) -> Result<(), Error> {
        self.raw.prepare_realtime();
        Ok(())
    }

    fn begin_cycle(&mut self, now: Time) -> Result<PortState, Error> {
        self.outside();
        let taken = self.raw.take_borrowed()?.map(|(_, info)| info);
        if taken.is_some() {
            self.last = taken;
            self.owed = true;
        }
        self.cycle.begin(taken);
        self.cycle.expired = self.raw.expired();
        // Nothing is left to decode here: the bytes are handed out as they are.
        self.cycle.pending = None;
        Ok(self.cycle.state(now, self.last))
    }

    fn end_cycle(&mut self) {
        self.cycle.frozen = false;
    }

    fn port_topic(&self) -> &str {
        self.raw.topic()
    }

    fn between_cycles(&mut self) {
        self.raw.between_cycles();
        // What is asked from outside (`crom remap`) is taken between cycles too: an activity
        // that sleeps until data comes would otherwise never take it.
        self.outside();
    }

    fn wait_data(&mut self, timeout: Duration) -> Option<bool> {
        Some(self.raw.wait(timeout).unwrap_or(false))
    }
}

// Outputs take part in a cycle so that they can be handed to it with the inputs.
impl<T: Message> Port for Out<T> {
    fn port_kind(&self) -> &'static str {
        "output"
    }

    fn prepare_realtime(&mut self) -> Result<(), Error> {
        self.raw.prepare_realtime()
    }

    fn adopt(&mut self, owner: &Arc<crate::Owner>) -> Result<(), Error> {
        self.raw.adopt(owner)
    }

    fn begin_cycle(&mut self, _now: Time) -> Result<PortState, Error> {
        self.raw.begin_cycle();
        Ok(PortState::Ready)
    }

    fn end_cycle(&mut self) {
        self.raw.end_cycle();
    }

    fn port_topic(&self) -> &str {
        self.raw.topic()
    }

    fn between_cycles(&mut self) {
        // What is asked from outside is taken between cycles too, not only when it writes.
        self.raw.outside();
    }
}

impl Port for DynOut {
    fn port_kind(&self) -> &'static str {
        "output"
    }

    fn prepare_realtime(&mut self) -> Result<(), Error> {
        self.raw.prepare_realtime()
    }

    fn adopt(&mut self, owner: &Arc<crate::Owner>) -> Result<(), Error> {
        self.raw.adopt(owner)
    }

    fn begin_cycle(&mut self, _now: Time) -> Result<PortState, Error> {
        self.raw.begin_cycle();
        Ok(PortState::Ready)
    }

    fn end_cycle(&mut self) {
        self.raw.end_cycle();
    }

    fn port_topic(&self) -> &str {
        self.raw.topic()
    }

    fn between_cycles(&mut self) {
        // What is asked from outside is taken between cycles too, not only when it writes.
        self.raw.outside();
    }
}

impl Port for BytesOut {
    fn port_kind(&self) -> &'static str {
        "output"
    }

    fn prepare_realtime(&mut self) -> Result<(), Error> {
        self.raw.prepare_realtime()
    }

    fn adopt(&mut self, owner: &Arc<crate::Owner>) -> Result<(), Error> {
        self.raw.adopt(owner)
    }

    fn begin_cycle(&mut self, _now: Time) -> Result<PortState, Error> {
        self.raw.begin_cycle();
        Ok(PortState::Ready)
    }

    fn end_cycle(&mut self) {
        self.raw.end_cycle();
    }

    fn port_topic(&self) -> &str {
        self.raw.topic()
    }

    fn between_cycles(&mut self) {
        // What is asked from outside is taken between cycles too, not only when it writes.
        self.raw.outside();
    }
}

/// A topic open for writing, as encoded bytes (CDR, with its 4-byte header).
#[derive(Debug)]
pub struct BytesOut {
    raw: RawOut,
}

impl BytesOut {
    pub(crate) fn new(raw: RawOut) -> Self {
        BytesOut { raw }
    }

    /// Fully qualified topic name.
    pub fn topic(&self) -> &str {
        self.raw.topic()
    }

    /// Largest message this topic accepts.
    pub fn capacity(&self) -> usize {
        self.raw.capacity()
    }

    /// How many inputs read this output right now. See [`Out::readers`].
    pub fn readers(&self) -> usize {
        self.raw.readers()
    }

    /// Publishes a copy of `bytes`, a CDR message of the type with its header. Returns its
    /// sequence number. Bytes that are not a little-endian CDR message are refused and
    /// nothing is published (D-163: every language refuses them, here).
    pub fn set(&mut self, bytes: &[u8]) -> Result<u64, Error> {
        if !is_cdr(bytes) {
            return Err(not_cdr(self.raw.topic()));
        }
        self.raw.set(bytes)
    }

    /// Lends a shared memory buffer of the full capacity to `fill`, which returns how
    /// many bytes it wrote; publishes exactly those, without copying them. Nothing is
    /// published if `fill` fails, reports more than the capacity, or wrote no little-endian
    /// CDR message. An elastic output that was too small grows to the size `fill` reported
    /// and calls it again.
    pub fn set_with(&mut self, mut fill: impl FnMut(&mut [u8]) -> Result<usize, MessageError>) -> Result<u64, Error> {
        let topic = self.raw.topic().to_string();
        self.raw.set_in_place(|buffer| {
            let written = fill(buffer)?;
            // More than fits is not judged here: the output grows, or says it is too large.
            match buffer.get(..written).map_or(true, is_cdr) {
                true => Ok(written),
                false => Err(MessageError(not_cdr(&topic).to_string())),
            }
        })
    }

    /// Moves this output to another topic name, while running. See [`Out::remap`].
    pub fn remap(&mut self, name: &str) -> Result<(), Error> {
        self.raw.remap(name)
    }
}
