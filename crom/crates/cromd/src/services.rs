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

//! Services across the gateway.
//!
//! A service of a local component is made of hidden topics: the requests of every client,
//! and the replies to each client on a topic of its own (D-171), each message behind 8
//! bytes that say which request it is. Outside, `rmw_zenoh` serves a service with a
//! queryable and asks it with a query. The gateway stands in between, in both directions:
//!
//! - a service **served locally** gets a queryable: each query becomes a request of the
//!   gateway, one more client of the service with a reply topic of its own, and the reply
//!   of the server answers the query;
//! - a service **asked locally and served outside** gets the gateway as its server: each
//!   request of a local client becomes a query, and its answer the reply, on the reply
//!   topic the gateway opens for that client as soon as it sees it.

use crate::gateway::{now_ns, Counters};
use crate::slot::GatewaySlot;
use crom::shape::Class;
use crom_core::endpoint::{reply_topic, service_part, Direction, EndpointRecord, ServicePart, REQUEST_SUFFIX};
use crom_shm::{Epoch, Stop};
use crom_shm::{HistoryReader, Reader};
use crom_zenoh::protocol::{topic_key, Attachment, Entity, EntityKind};
use crom_zenoh::session::{PendingQuery, Queryable, Session};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

/// Which request a message is, or answers: 8 bytes before every message.
const HEADER: usize = 8;
/// Queries of outside waiting for a local server at most; beyond it the oldest is let go.
const MAX_PENDING: usize = 1024;
/// Queries of outside that arrived while no local server was alive, kept at most.
const MAX_PARKED: usize = 64;
/// How long such a query is kept for a server to come: about what whoever asked waits.
const PARK_LIMIT: Duration = Duration::from_secs(10);
/// How long a service stays reachable after its last server left: whoever saw it
/// announced a moment ago and asks now still finds someone who listens.
const LINGER: Duration = Duration::from_secs(2);
/// How long a worker sleeps at most before checking whether it must stop.
const WAIT: Duration = Duration::from_secs(1);
/// Pause before looking again for a slot that is not there.
const RETRY: Duration = Duration::from_millis(20);
/// End of the name of the service that hands out the result of an action.
const GET_RESULT: &str = "/_action/get_result";

fn locked<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|e| e.into_inner())
}

fn split(bytes: &[u8]) -> Option<(u64, &[u8])> {
    let seq = u64::from_le_bytes(bytes.get(..HEADER)?.try_into().ok()?);
    Some((seq, &bytes[HEADER..]))
}

/// One message read from a slot.
pub(crate) struct Message<'a> {
    pub(crate) bytes: &'a [u8],
    pub(crate) stamp: i64,
    pub(crate) seq: u64,
    pub(crate) check: crom_shm::integrity::Check,
    // The reader whose pinned sample this is, which can lend it (D-115); `None` for a message
    // of the history, which the reader already copied.
    pub(crate) slot: Option<&'a Reader>,
    // Past what its writer said it is good for (Aud-8); only the pinned sample knows when it
    // was written, a message of the history never is.
    pub(crate) expired: bool,
    // Messages of a writer with a history gone just before it, before they were handed out.
    pub(crate) lost: u64,
}

/// One slot of a topic, read whole: every message its writer publishes, in order,
/// whether the writer keeps a history or not.
pub(crate) struct SlotReader {
    reader: Reader,
    history: Option<HistoryReader>,
    // Sequence number of the last message handed out, and whether what came after it is all
    // this reader's: from the first message, when it attached before any; after `taken`, once
    // it handed one out. What comes before the oldest one a history kept, when it attached to
    // read from there, is not.
    taken: u64,
    start_known: bool,
    // Messages of a writer with a history that were gone before they were handed out: it
    // kept its last ones and this reader fell further behind (never for a writer without
    // one, whose readers want its latest value).
    missed: u64,
}

impl SlotReader {
    /// Attaches to slot `slot` if its writer is alive. With `from_oldest`, what the
    /// writer already holds is read too; otherwise only what it writes from now on.
    pub(crate) fn connect(base: &Path, slot: &str, type_hash: &[u8; 32], from_oldest: bool) -> Option<Self> {
        let reader = Reader::connect(base, slot, type_hash).ok()?;
        if !reader.writer_alive() {
            return None;
        }
        let history = crom_shm::history_path(base, slot)
            .ok()
            .and_then(|path| HistoryReader::open(&path, from_oldest).ok().flatten());
        // Looked at without taking it: a reader from the oldest still hands it out.
        let latest = reader.latest_seq();
        let taken = if from_oldest { 0 } else { latest };
        let start_known = !from_oldest || latest == 0;
        Some(SlotReader { reader, history, taken, start_known, missed: 0 })
    }

    /// Hands out only what comes after message `seq`: where another reader of its writer stopped.
    pub(crate) fn after(mut self, seq: u64) -> Self {
        self.taken = seq;
        self.start_known = true;
        self
    }

    pub(crate) fn reader(&self) -> &Reader {
        &self.reader
    }

    pub(crate) fn writer_alive(&self) -> bool {
        self.reader.writer_alive()
    }

    /// Whether its writer closed the slot or was found dead, without looking (no system call).
    pub(crate) fn writer_known_gone(&self) -> bool {
        self.reader.writer_known_gone()
    }

    /// The number of the last message handed out.
    pub(crate) fn taken(&self) -> u64 {
        self.taken
    }

    /// Messages of a writer with a history that were gone before they were handed out.
    pub(crate) fn missed(&self) -> u64 {
        self.missed
    }

    /// Whether its writer keeps a history: every message of it is for its readers.
    pub(crate) fn keeps(&self) -> bool {
        self.history.is_some()
    }

    /// Calls `f(message, timestamp)` with every message not handed out yet, oldest
    /// first. `Err` when the slot is gone: nothing more will come from it.
    pub(crate) fn read(&mut self, mut f: impl FnMut(&[u8], i64)) -> Result<(), crom_shm::Error> {
        self.read_each(|m| f(m.bytes, m.stamp))
    }

    /// [`SlotReader::read`] that also gives the number of each message, its check (D-110),
    /// and whether it is the sample of the slot itself, which can be lent (D-115).
    pub(crate) fn read_each(&mut self, mut f: impl FnMut(Message<'_>)) -> Result<(), crom_shm::Error> {
        // The latest value first: once it is known, everything before it is in the
        // history already (a writer adds a message to its history before it publishes
        // the next one).
        let latest = match self.reader.try_get() {
            // A sample it lent is still out: nothing new until it is back.
            Err(crom_shm::Error::Held) => return Ok(()),
            got => got?.map(|s| s.seq()),
        };
        let (taken, missed, reader) = (&mut self.taken, &mut self.missed, &self.reader);
        let (kept, known) = (self.history.is_some(), &mut self.start_known);
        // A number jumped over, with a history: what it kept no longer had it.
        let mut gap = |seq: u64, taken: u64| {
            let lost = if kept && (taken > 0 || *known) && seq > taken + 1 { seq - taken - 1 } else { 0 };
            *known = true;
            *missed += lost;
            lost
        };
        if let Some(history) = &mut self.history {
            history.read(|past| {
                if past.seq > *taken {
                    let lost = gap(past.seq, *taken);
                    *taken = past.seq;
                    f(Message {
                        bytes: past.bytes,
                        stamp: past.stamp,
                        seq: past.seq,
                        check: past.check,
                        slot: None,
                        // Each message of a history expires by its own write time (D-166); a
                        // damaged header is not believed.
                        expired: reader.expired(past.written.mono)
                            || !reader.header_intact(past.seq, past.written.mono, past.written.meta),
                        lost,
                    });
                }
            });
        }
        // Not in the history yet, or a writer without one: the sample pinned in the slot.
        if let (Some(seq), Some(sample)) = (latest, reader.current()) {
            if seq > *taken {
                let lost = gap(seq, *taken);
                *taken = seq;
                let (bytes, stamp, check) = (sample.bytes(), sample.stamp(), sample.check());
                let expired = reader.expired(sample.write_time()) || !sample.intact();
                f(Message { bytes, stamp, seq, check, slot: Some(reader), expired, lost });
            }
        }
        Ok(())
    }
}

// A hidden topic of a service, written by the gateway: requests for a server of this
// machine, or the replies to one client of this machine.
struct Channel {
    slot: GatewaySlot,
}

impl Channel {
    fn create(context: &Context<'_>, topic: &str, shape: &Shape, class: Class) -> Option<Self> {
        // The gateway asks for many clients of outside at once: as many requests as it
        // holds for a server are kept. Answers keep what their class keeps (D-85).
        let history = if class == Class::Requests { MAX_PARKED as u32 } else { 0 };
        let (base, hash, limit) = (context.base, &shape.hidden_hash, crate::slot::limit(shape.limit));
        let slot = GatewaySlot::create(base, topic, hash, class, shape.capacity, limit, history, u64::MAX).ok()?;
        Some(Channel { slot })
    }

    fn send(&mut self, seq: u64, body: &[u8]) -> Result<(), crom_shm::Error> {
        let published = self.slot.publish(HEADER + body.len(), now_ns(), None, |buffer| {
            buffer[..HEADER].copy_from_slice(&seq.to_le_bytes());
            buffer[HEADER..].copy_from_slice(body);
            true
        })?;
        published.map(|_| ()).ok_or(crom_shm::Error::NotFound)
    }
}

// Until a slot of the domain comes or goes (its writers move the epoch), the thread is
// stopped, or a while passes: no looking every few milliseconds for a slot that is not there.
pub(crate) fn until_slots_change(base: &Path, stop: &Stop) {
    match Epoch::open(base) {
        Ok(epoch) => {
            let seen = epoch.value();
            let _ = Reader::wait_any_or::<&Reader>(&[], Some((&epoch, seen)), Some(stop), &[], WAIT);
        }
        Err(_) => std::thread::sleep(RETRY),
    }
}

// A slot to read: its name, the hash of the type of its messages, and its writer.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
struct Slot {
    name: String,
    type_hash: [u8; 32],
    writer: String,
}

// What the records say about one service of this machine.
#[derive(Debug, Default)]
struct Described {
    // The service type, hash and options, from a server or a client of it.
    server: Option<EndpointRecord>,
    client: Option<EndpointRecord>,
    // Hidden topics: what the servers read and write (replies to every client, each on its
    // own topic), and what the clients do (a reader of its own replies each).
    request_reader: Option<EndpointRecord>,
    reply_writers: Vec<EndpointRecord>,
    request_writers: Vec<EndpointRecord>,
    reply_reader: Option<EndpointRecord>,
}

fn describe(records: &BTreeMap<crate::gateway::RecordKey, EndpointRecord>) -> BTreeMap<String, Described> {
    let mut services: BTreeMap<String, Described> = BTreeMap::new();
    for record in records.values() {
        match (record.direction, service_part(&record.topic)) {
            (Direction::ServiceServer, _) => {
                services.entry(record.topic.clone()).or_default().server.get_or_insert_with(|| record.clone());
            }
            (Direction::ServiceClient, _) => {
                services.entry(record.topic.clone()).or_default().client.get_or_insert_with(|| record.clone());
            }
            (Direction::Publisher, Some((service, ServicePart::Requests))) => {
                services.entry(service.to_string()).or_default().request_writers.push(record.clone());
            }
            (Direction::Publisher, Some((service, ServicePart::Replies))) => {
                services.entry(service.to_string()).or_default().reply_writers.push(record.clone());
            }
            (Direction::Subscription, Some((service, ServicePart::Requests))) => {
                services.entry(service.to_string()).or_default().request_reader.get_or_insert_with(|| record.clone());
            }
            (Direction::Subscription, Some((service, ServicePart::Replies))) => {
                services.entry(service.to_string()).or_default().reply_reader.get_or_insert_with(|| record.clone());
            }
            _ => {}
        }
    }
    services
}

fn slots<'a>(records: impl IntoIterator<Item = &'a EndpointRecord>) -> BTreeSet<Slot> {
    records
        .into_iter()
        .filter_map(|r| {
            let name = crom_shm::slot_name(&r.topic, &r.slot).ok()?;
            Some(Slot { name, type_hash: r.type_hash.0, writer: r.slot.clone() })
        })
        .collect()
}

// What does not change while a service is bridged: when it does, the bridge is made again.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Shape {
    ros_type: String,
    key: String,
    hidden_hash: [u8; 32],
    capacity: u64,
    // The largest a message can be, as the endpoint of this machine says; 0 if not bounded.
    limit: u64,
}

/// What the gateway needs of its owner to bridge services.
pub(crate) struct Context<'a> {
    pub(crate) session: &'a Session,
    pub(crate) base: &'a Path,
    pub(crate) domain_id: u32,
    pub(crate) gid: [u8; 16],
    pub(crate) counters: &'a Arc<Counters>,
    // The CROM daemons heard of, whose queries and replies carry their check (D-185).
    pub(crate) origins: &'a crate::wire_check::Origins,
}

// What a service's requests and replies are in the checks that cross machines, and the CROM
// daemons heard of (D-185).
struct Checks {
    request: u32,
    reply: u32,
    origins: crate::wire_check::Origins,
}

impl Checks {
    fn of(key: &str, origins: &crate::wire_check::Origins) -> Self {
        let id = |way| crate::wire_check::service_id(key, way);
        Checks { request: id("request"), reply: id("reply"), origins: origins.clone() }
    }
}

// A query of outside that waits for the reply of a local server.
struct Waiting {
    query: PendingQuery,
    sequence: i64,
    gid: [u8; 16],
}

// A query that arrived while no local server was alive: nobody can have taken it, so
// it is kept for the server that comes next instead of being lost.
struct Parked {
    payload: Vec<u8>,
    waiting: Waiting,
    since: Instant,
}

struct ServedInner {
    // `None` once the bridge is going away.
    requests: Option<Channel>,
    next: u64,
    pending: BTreeMap<u64, Waiting>,
    parked: VecDeque<Parked>,
    // The slots of the replies of the local servers, as the records last said.
    servers: BTreeSet<Slot>,
}

struct ServedShared {
    key: String,
    // What its requests and replies are in the checks that cross machines, and who must send
    // one (D-185).
    checks: Checks,
    base: PathBuf,
    // The gateway as a client of the local servers: the topic they answer it on (D-171).
    reply_topic: String,
    inner: Mutex<ServedInner>,
    counters: Arc<Counters>,
}

impl ServedShared {
    // A query of outside: one more request to the local servers.
    fn ask(&self, payload: &[u8], attachment: Option<&[u8]>, query: Option<PendingQuery>) {
        // Without who asks and its number there is nobody to answer.
        let (Some(attachment), Some(query)) = (attachment.and_then(|a| Attachment::decode(a).ok()), query) else {
            self.counters.errors.fetch_add(1, Ordering::SeqCst);
            return;
        };
        // What changed on the way is not asked: the query ends with no answer, which its asker
        // is told as lost (D-185).
        let verdict = crate::wire_check::verify(self.checks.request, &attachment, payload, false, &self.checks.origins);
        if verdict != crom_shm::integrity::Verdict::Good {
            self.counters.refused_in.fetch_add(1, Ordering::SeqCst);
            return;
        }
        let waiting = Waiting { query, sequence: attachment.sequence, gid: attachment.gid };
        let mut inner = locked(&self.inner);
        if !self.server_alive(&inner) {
            // A server that starts does not do what was asked before it started: handed
            // over now, this request would be lost. It waits here for the next server.
            inner.parked.retain(|parked| parked.since.elapsed() < PARK_LIMIT);
            if inner.parked.len() < MAX_PARKED {
                inner.parked.push_back(Parked { payload: payload.to_vec(), waiting, since: Instant::now() });
            } else {
                self.counters.dropped_in.fetch_add(1, Ordering::SeqCst);
            }
            return;
        }
        self.hand_over(&mut inner, payload, waiting);
    }

    // Whether a local server is alive and there for the gateway right now (it opened the
    // gateway's reply topic): asked of the slots themselves, which know it before the
    // records do.
    fn server_alive(&self, inner: &ServedInner) -> bool {
        inner.servers.iter().any(|slot| crom_shm::inspect(&self.base, &slot.name).is_ok_and(|info| info.writer_alive))
    }

    // Hands the queries that were waiting for a server to the one that is there now.
    fn flush(&self) {
        let mut inner = locked(&self.inner);
        inner.parked.retain(|parked| parked.since.elapsed() < PARK_LIMIT);
        if inner.parked.is_empty() || !self.server_alive(&inner) {
            return;
        }
        while let Some(parked) = inner.parked.pop_front() {
            self.hand_over(&mut inner, &parked.payload, parked.waiting);
        }
    }

    // Whether queries wait here for a server to come.
    fn holds_queries(&self) -> bool {
        let mut inner = locked(&self.inner);
        inner.parked.retain(|parked| parked.since.elapsed() < PARK_LIMIT);
        !inner.parked.is_empty()
    }

    fn hand_over(&self, inner: &mut ServedInner, payload: &[u8], waiting: Waiting) {
        let number = inner.next;
        let Some(requests) = inner.requests.as_mut() else { return };
        match requests.send(number, payload) {
            Ok(()) => {
                inner.next += 1;
                inner.pending.insert(number, waiting);
                // A server that never answers must not keep every query for ever.
                while inner.pending.len() > MAX_PENDING {
                    inner.pending.pop_first();
                }
                self.counters.calls_in.fetch_add(1, Ordering::SeqCst);
            }
            // Too large for the service, or the slot failed: the query ends with no answer.
            Err(crom_shm::Error::PayloadTooLarge { .. }) => {
                self.counters.dropped_in.fetch_add(1, Ordering::SeqCst);
            }
            Err(_) => {
                self.counters.errors.fetch_add(1, Ordering::SeqCst);
            }
        }
    }

    // A reply of a local server: the answer to the query that waits for it.
    fn answer(&self, message: &[u8]) {
        let Some((number, body)) = split(message) else { return };
        // The first reply wins; a second server answers nobody.
        let Some(waiting) = locked(&self.inner).pending.remove(&number) else { return };
        let stamp = now_ns();
        let check = crate::wire_check::seal(self.checks.reply, waiting.sequence, stamp, body);
        let attachment = Attachment { sequence: waiting.sequence, timestamp_ns: stamp, gid: waiting.gid, check };
        if waiting.query.reply(&self.key, body, Some(&attachment.encode())).is_ok() {
            self.counters.replies_out.fetch_add(1, Ordering::SeqCst);
        } else {
            self.counters.errors.fetch_add(1, Ordering::SeqCst);
        }
    }
}

// A service served on this machine, offered outside.
struct Served {
    shape: Shape,
    reply_slots: BTreeSet<Slot>,
    // Since when no server of it is left, if none is.
    unwanted: Option<Instant>,
    shared: Arc<ServedShared>,
    // Dropped before the rest, so that no query arrives while the bridge goes away.
    _queryable: Queryable,
    _replies: Option<crom_shm::Worker>,
}

impl Drop for Served {
    fn drop(&mut self) {
        // The slot of the requests goes now, and whoever waits is told that no answer comes.
        let mut inner = locked(&self.shared.inner);
        inner.requests = None;
        inner.pending.clear();
        inner.parked.clear();
    }
}

// Reads the replies of the local servers of a service.
fn read_replies(base: PathBuf, wanted: Vec<Slot>, shared: Arc<ServedShared>, stop: &Stop) {
    let mut readers: Vec<Option<SlotReader>> = wanted.iter().map(|_| None).collect();
    // A missing slot is looked for again only when the slots of the domain change (their
    // epoch), never by polling: a reply slot that has not been made yet costs nothing.
    let epoch = Epoch::open(&base).ok();
    let mut looked: Option<u32> = None;
    while !stop.stopped() {
        let now = epoch.as_ref().map(Epoch::value);
        if looked.is_none() || now != looked {
            for (slot, reader) in wanted.iter().zip(readers.iter_mut()) {
                if reader.is_none() {
                    // From the oldest: a reply written before we got here answers a query too.
                    *reader = SlotReader::connect(&base, &slot.name, &slot.type_hash, true);
                }
            }
            looked = now;
        }
        let connected: Vec<&Reader> = readers.iter().flatten().map(SlotReader::reader).collect();
        // Until a reply, a change of the slots, or the stop.
        let waited = Reader::wait_any_or(&connected, epoch.as_ref().zip(now), Some(stop), &[], WAIT);
        drop(connected);
        let came = *waited.as_ref().unwrap_or(&false);
        for reader in readers.iter_mut() {
            // What is known without looking each pass; /proc only when the wait found nothing (D-131).
            let gone = match reader {
                Some(r) => {
                    r.read(|message, _| shared.answer(message)).is_err()
                        || r.writer_known_gone()
                        || (!came && !r.writer_alive())
                }
                None => false,
            };
            if gone {
                *reader = None;
                // Its writer may make it again: looked for at the next change of the slots.
            }
        }
        if waited.is_err() || epoch.is_none() {
            std::thread::sleep(RETRY);
        }
    }
}

struct CalledShared {
    key: String,
    // What its requests and replies are in the checks that cross machines (D-185).
    checks: Checks,
    gid: [u8; 16],
    // The reply topic of each local client, by the writer it asks with (D-171); `None` once
    // the bridge is going away: the answers still on their way are let go.
    replies: Mutex<Option<BTreeMap<String, Channel>>>,
    counters: Arc<Counters>,
}

impl CalledShared {
    // Tells `client` that `count` of its requests, from number `first` on, were lost here.
    fn tell_lost(&self, client: &str, first: u64, count: u64) {
        self.counters.requests_lost.fetch_add(count, Ordering::SeqCst);
        let (header, body) = crom_core::endpoint::lost_requests(first, count);
        // A client gone has nobody to tell.
        if let Some(channel) = locked(&self.replies).as_mut().and_then(|r| r.get_mut(client)) {
            // As many numbers as requests told, so that a client counts them all also if the
            // notice is overwritten (D-171).
            channel.slot.lose(count.saturating_sub(1));
            if channel.send(header, &body).is_err() {
                self.counters.errors.fetch_add(1, Ordering::SeqCst);
            }
        }
    }

    // A reply topic for each client of `requests` that has none, and none for those gone:
    // opened once the client's requests are read, so that what it asks once it sees
    // someone serve is never lost.
    fn follow(
        &self,
        context: &Context<'_>,
        name: &str,
        shape: &Shape,
        requests: &BTreeSet<Slot>,
    ) -> Vec<(String, String)> {
        let mut problems = Vec::new();
        let mut replies = locked(&self.replies);
        let Some(replies) = replies.as_mut() else { return problems };
        let clients: BTreeSet<&str> = requests.iter().map(|slot| crom_core::endpoint::lineage(&slot.writer)).collect();
        replies.retain(|client, _| clients.contains(client.as_str()));
        for client in clients {
            if replies.contains_key(client) {
                continue;
            }
            match Channel::create(context, &reply_topic(name, client), shape, Class::Replies) {
                Some(channel) => {
                    replies.insert(client.to_string(), channel);
                }
                None => problems.push((
                    format!("service {name}"),
                    format!("cannot answer the client {client} of service {name}: no slot for its replies"),
                )),
            }
        }
        problems
    }
}

// A service asked on this machine and served outside.
struct Called {
    shape: Shape,
    shared: Arc<CalledShared>,
    // The slots of the requests of the local clients, for the worker.
    wanted: Arc<Mutex<BTreeSet<Slot>>>,
    // Since when it has no client: it stays LINGER (D-100).
    unwanted: Option<Instant>,
    _requests: crom_shm::Worker,
}

impl Drop for Called {
    fn drop(&mut self) {
        // The slot of the replies goes now: the clients see that nobody serves.
        *locked(&self.shared.replies) = None;
    }
}

// A request of a local client asked outside, while its query lasts. Ended with no answer (lost
// by Zenoh, by a link cut, or by a server that never answered) it is counted and told to its
// client as an answer lost (D-175): a gap before the next answer on its reply topic, which its
// core counts (D-171) and `crom ps` shows.
struct Asked {
    shared: Arc<CalledShared>,
    client: String,
    answered: AtomicBool,
}

impl Drop for Asked {
    fn drop(&mut self) {
        if self.answered.load(Ordering::SeqCst) {
            return;
        }
        self.shared.counters.queries_lost.fetch_add(1, Ordering::SeqCst);
        if let Some(channel) = locked(&self.shared.replies).as_mut().and_then(|r| r.get_mut(&self.client)) {
            channel.slot.lose(1);
        }
    }
}

// Reads the requests of the local clients of a service and asks them outside.
fn read_requests(
    base: PathBuf,
    session: Session,
    wanted: Arc<Mutex<BTreeSet<Slot>>>,
    shared: Arc<CalledShared>,
    timeout: Option<Duration>,
    mut readers: BTreeMap<Slot, SlotReader>,
    stop: &Stop,
) {
    // What a client asked before the service could be seen was asked to nobody: the readers
    // of the clients there were then come connected from there (see `call`).
    let before: BTreeSet<Slot> = locked(&wanted).clone();
    let mut sequence = 0i64;
    while !stop.stopped() {
        let now = locked(&wanted).clone();
        readers.retain(|slot, reader| now.contains(slot) && reader.writer_alive());
        for slot in &now {
            if !readers.contains_key(slot) {
                let from_oldest = !before.contains(slot);
                if let Some(reader) = SlotReader::connect(&base, &slot.name, &slot.type_hash, from_oldest) {
                    readers.insert(slot.clone(), reader);
                }
            }
        }
        if readers.is_empty() {
            until_slots_change(&base, stop);
            continue;
        }
        let connected: Vec<&Reader> = readers.values().map(SlotReader::reader).collect();
        let waited = Reader::wait_any_or(&connected, None, Some(stop), &[], WAIT);
        drop(connected);
        let mut failed = Vec::new();
        for (slot, reader) in readers.iter_mut() {
            let client = crom_core::endpoint::lineage(&slot.writer);
            let read = reader.read_each(|m| {
                let Some((number, body)) = split(m.bytes) else { return };
                if m.lost > 0 {
                    // Requests its history overwrote before they were read: the numbers of a
                    // client's requests go one by one, so they are the ones just before this
                    // one. Told to the client as a server tells it (D-171).
                    shared.tell_lost(client, number.saturating_sub(m.lost), m.lost);
                }
                sequence += 1;
                let stamp = now_ns();
                let check = crate::wire_check::seal(shared.checks.request, sequence, stamp, body);
                let attachment = Attachment { sequence, timestamp_ns: stamp, gid: shared.gid, check };
                let asked =
                    Asked { shared: shared.clone(), client: client.to_string(), answered: AtomicBool::new(false) };
                let sent = session.get(&shared.key, body, Some(&attachment.encode()), timeout, move |reply| {
                    // An error answer (no server, a timeout) is no answer: told lost when it ends.
                    if !reply.ok {
                        return;
                    }
                    // What changed on the way is not an answer: told lost when the query ends (D-185).
                    let checks = &asked.shared.checks;
                    let good = reply
                        .attachment
                        .and_then(|a| Attachment::decode(a).ok())
                        .map_or(crom_shm::integrity::Verdict::Good, |a| {
                            crate::wire_check::verify(checks.reply, &a, reply.payload, false, &checks.origins)
                        });
                    if good != crom_shm::integrity::Verdict::Good {
                        asked.shared.counters.refused_in.fetch_add(1, Ordering::SeqCst);
                        return;
                    }
                    asked.answered.store(true, Ordering::SeqCst);
                    let (answered, client) = (&asked.shared, &asked.client);
                    let mut replies = locked(&answered.replies);
                    // A client gone, or a bridge going away: nobody to answer.
                    let Some(channel) = replies.as_mut().and_then(|r| r.get_mut(client)) else { return };
                    match channel.send(number, reply.payload) {
                        Ok(()) => answered.counters.replies_in.fetch_add(1, Ordering::SeqCst),
                        Err(crom_shm::Error::PayloadTooLarge { .. }) => {
                            answered.counters.dropped_in.fetch_add(1, Ordering::SeqCst)
                        }
                        Err(_) => answered.counters.errors.fetch_add(1, Ordering::SeqCst),
                    };
                });
                let counter = if sent.is_ok() { &shared.counters.calls_out } else { &shared.counters.errors };
                counter.fetch_add(1, Ordering::SeqCst);
            });
            if read.is_err() {
                failed.push(slot.clone());
            }
        }
        for slot in &failed {
            readers.remove(slot);
        }
        if waited.is_err() || !failed.is_empty() {
            std::thread::sleep(RETRY);
        }
    }
}

/// Which half of [`Services::sync`] to do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Step {
    /// Make the bridges that are missing.
    Open,
    /// Let go the ones nobody wants any more.
    Close,
}

/// The services the gateway bridges right now.
#[derive(Default)]
pub(crate) struct Services {
    served: BTreeMap<String, Served>,
    called: BTreeMap<String, Called>,
    // When the bridge of each service asked outside last went (D-100).
    called_ended: BTreeMap<String, Instant>,
}

impl Services {
    /// How many services are bridged: (served here and offered outside, asked here and
    /// served outside).
    pub(crate) fn counts(&self) -> (usize, usize) {
        (
            self.served.values().filter(|bridge| bridge.unwanted.is_none()).count(),
            self.called.values().filter(|bridge| bridge.unwanted.is_none()).count(),
        )
    }

    /// Brings the bridges in line with the records of this machine and with what exists
    /// outside, in two steps around the announcements of the graph: with `Step::Open`
    /// the bridges that are missing are made, so that a service can be asked by the time
    /// it is announced; with `Step::Close` the ones that are no longer wanted go, once
    /// their services are not announced any more. Returns the problems found, as (what
    /// it is about, text).
    pub(crate) fn sync(
        &mut self,
        step: Step,
        context: &Context<'_>,
        records: &BTreeMap<crate::gateway::RecordKey, EndpointRecord>,
        external: &BTreeMap<String, Entity>,
    ) -> Vec<(String, String)> {
        let mut problems = Vec::new();
        let described = describe(records);
        let mut served: BTreeMap<String, (Shape, &[EndpointRecord])> = BTreeMap::new();
        let mut called: BTreeMap<String, (Shape, BTreeSet<Slot>)> = BTreeMap::new();
        for (name, service) in &described {
            let key = |record: &EndpointRecord| {
                topic_key(context.domain_id, name, &record.ros_type, &record.type_hash, None).ok()
            };
            if let (Some(server), Some(requests)) = (&service.server, &service.request_reader) {
                // Served here: offered outside, whoever asks.
                if let Some(key) = key(server) {
                    let shape = Shape {
                        ros_type: server.ros_type.clone(),
                        key,
                        hidden_hash: requests.type_hash.0,
                        capacity: requests.capacity,
                        limit: requests.limit,
                    };
                    served.insert(name.clone(), (shape, &service.reply_writers));
                }
            } else if let (Some(client), Some(replies)) = (&service.client, &service.reply_reader) {
                // Asked here and served by nobody here: bridged while someone outside serves it.
                let outside = external.values().any(|e| {
                    e.kind == EntityKind::ServiceServer
                        && e.endpoint.as_ref().is_some_and(|ep| ep.name == *name && ep.ros_type == client.ros_type)
                });
                if let (true, Some(key)) = (outside, key(client)) {
                    let shape = Shape {
                        ros_type: client.ros_type.clone(),
                        key,
                        hidden_hash: replies.type_hash.0,
                        capacity: replies.capacity,
                        limit: replies.limit,
                    };
                    called.insert(name.clone(), (shape, slots(&service.request_writers)));
                }
            }
        }

        if step == Step::Close {
            for (name, bridge) in &mut self.served {
                match (served.contains_key(name), bridge.unwanted) {
                    (true, _) => bridge.unwanted = None,
                    (false, None) => {
                        // No server is left: nothing to read, and nobody alive to ask.
                        bridge.unwanted = Some(Instant::now());
                        bridge._replies = None;
                        bridge.reply_slots.clear();
                        locked(&bridge.shared.inner).servers.clear();
                    }
                    (false, Some(_)) => {}
                }
            }
            // It stays a little longer: whoever saw the service announced a moment ago
            // may be asking right now, and what it asks waits for the next server.
            self.served.retain(|_, bridge| {
                bridge.unwanted.map_or(true, |since| since.elapsed() < LINGER || bridge.shared.holds_queries())
            });
            // The same for a service asked outside: a client that saw it a moment ago may be
            // asking right now (D-100). Its slot is read while it stays.
            // Only while someone outside still serves it: with its server gone there is
            // nobody to ask, and the clients must see that at once.
            let served_outside = |name: &str, ros_type: &str| {
                external.values().any(|e| {
                    e.kind == EntityKind::ServiceServer
                        && e.endpoint.as_ref().is_some_and(|ep| ep.name == name && ep.ros_type == ros_type)
                })
            };
            let mut gone = Vec::new();
            for (name, bridge) in &mut self.called {
                match (called.contains_key(name), bridge.unwanted) {
                    (true, _) => bridge.unwanted = None,
                    (false, _) if !served_outside(name, &bridge.shape.ros_type) => gone.push(name.clone()),
                    (false, None) => {
                        bridge.unwanted = Some(Instant::now());
                        locked(&bridge.wanted).clear();
                        if let Some(replies) = locked(&bridge.shared.replies).as_mut() {
                            replies.clear();
                        }
                    }
                    (false, Some(_)) => {}
                }
            }
            for name in gone {
                self.called.remove(&name);
            }
            let ended = &mut self.called_ended;
            self.called.retain(|name, bridge| {
                let stays = bridge.unwanted.map_or(true, |since| since.elapsed() < LINGER);
                if !stays {
                    ended.insert(name.clone(), Instant::now());
                }
                stays
            });
            self.called_ended.retain(|_, at| at.elapsed() < LINGER);
            return problems;
        }
        // A service that changed (another type, another size) is bridged anew.
        self.served.retain(|name, bridge| served.get(name).map_or(true, |(shape, _)| *shape == bridge.shape));
        for (name, (shape, replies)) in served {
            if !self.served.contains_key(&name) {
                match serve(context, &name, shape) {
                    Ok(bridge) => {
                        self.served.insert(name.clone(), bridge);
                    }
                    Err(problem) => {
                        problems.push(problem);
                        continue;
                    }
                }
            }
            let Some(bridge) = self.served.get_mut(&name) else { continue };
            // The servers that are there for the gateway: the ones that opened its reply topic.
            let reply_slots = slots(replies.iter().filter(|r| r.topic == bridge.shared.reply_topic));
            if bridge.reply_slots != reply_slots {
                // The servers changed: their replies are read again, from their slots of now.
                // What waits for an answer keeps waiting: a server that just arrived
                // may be the one that gives it.
                bridge._replies = None;
                if !reply_slots.is_empty() {
                    bridge._replies =
                        start_replies(context.base, &reply_slots, &bridge.shared).map_err(|e| problems.push(e)).ok();
                }
                locked(&bridge.shared.inner).servers = reply_slots.clone();
                bridge.reply_slots = reply_slots;
            }
            bridge.unwanted = None;
            // What was asked while nobody served goes to the server that is there now.
            bridge.shared.flush();
        }

        self.called.retain(|name, bridge| called.get(name).map_or(true, |(shape, _)| *shape == bridge.shape));
        for (name, (shape, request_slots)) in called {
            if let Some(bridge) = self.called.get_mut(&name) {
                bridge.unwanted = None;
                let mut wanted = locked(&bridge.wanted);
                if *wanted != request_slots {
                    *wanted = request_slots.clone();
                    drop(wanted);
                    // Its worker reads a new client's requests from the oldest: its reply
                    // topic can be there before the worker connects.
                    problems.extend(bridge.shared.follow(context, &name, &bridge.shape, &request_slots));
                    // Its worker woke when the slot came, before this saw it: it looks again
                    // now, not at its next look (a client's first request waited up to 1 s).
                    if let Ok(epoch) = Epoch::open(context.base) {
                        epoch.bump();
                    }
                }
                continue;
            }
            // One that went a moment ago: a client may have asked it, believing it there
            // (its server was seen alive up to then); what is in the slots is read (D-100).
            let recent = self.called_ended.remove(&name).is_some_and(|at| at.elapsed() < LINGER);
            match call(context, &name, shape, request_slots, recent) {
                Ok(bridge) => {
                    self.called.insert(name, bridge);
                }
                Err(problem) => problems.push(problem),
            }
        }
        problems
    }
}

fn start_replies(
    base: &Path,
    reply_slots: &BTreeSet<Slot>,
    shared: &Arc<ServedShared>,
) -> Result<crom_shm::Worker, (String, String)> {
    let (base, wanted, shared) = (base.to_path_buf(), reply_slots.iter().cloned().collect(), shared.clone());
    let key = shared.key.clone();
    crom_shm::Worker::spawn("cromd-replies", move |stop| read_replies(base, wanted, shared, stop))
        .map_err(|e| (format!("thread {key}"), format!("cannot start a reader of replies: {e}")))
}

fn serve(context: &Context<'_>, name: &str, shape: Shape) -> Result<Served, (String, String)> {
    let problem = |text: &str| (format!("service {name}"), format!("cannot offer service {name} outside: {text}"));
    let topic = format!("{name}{REQUEST_SUFFIX}");
    let requests =
        Channel::create(context, &topic, &shape, Class::Requests).ok_or_else(|| problem("no slot for its requests"))?;
    let shared = Arc::new(ServedShared {
        key: shape.key.clone(),
        checks: Checks::of(&shape.key, context.origins),
        base: context.base.to_path_buf(),
        // The servers answer the gateway on a topic of its own, named by its writer (D-171):
        // a query waits for a server that opened it, and its replies are read from then.
        reply_topic: reply_topic(name, requests.slot.writer_id()),
        inner: Mutex::new(ServedInner {
            requests: Some(requests),
            next: 1,
            pending: BTreeMap::new(),
            parked: VecDeque::new(),
            servers: BTreeSet::new(),
        }),
        counters: context.counters.clone(),
    });
    let asked = shared.clone();
    let queryable = context
        .session
        .declare_queryable(&shape.key, move |query| asked.ask(query.payload, query.attachment, query.keep()))
        .map_err(|e| problem(&e.to_string()))?;
    Ok(Served { shape, reply_slots: BTreeSet::new(), unwanted: None, shared, _queryable: queryable, _replies: None })
}

fn call(
    context: &Context<'_>,
    name: &str,
    shape: Shape,
    request_slots: BTreeSet<Slot>,
    recent: bool,
) -> Result<Called, (String, String)> {
    let problem = |text: &str| (format!("service {name}"), format!("cannot ask service {name} outside: {text}"));
    let wanted = Arc::new(Mutex::new(request_slots));
    let shared = Arc::new(CalledShared {
        key: shape.key.clone(),
        checks: Checks::of(&shape.key, context.origins),
        gid: context.gid,
        replies: Mutex::new(None),
        counters: context.counters.clone(),
    });
    // The result of an action may take as long as the action: only that one waits without limit.
    let timeout = name.ends_with(GET_RESULT).then_some(Duration::MAX);
    let (base, session, slots, answered) =
        (context.base.to_path_buf(), context.session.clone(), wanted.clone(), shared.clone());
    // The requests of the clients there are now are read from now on, connected here, before
    // the clients can see that someone serves: what they ask after seeing it is never lost,
    // and what they asked before is not taken for a request to this server. Unless the
    // bridge before went a moment ago (`recent`): they may have asked it, and they did see
    // someone serve.
    let readers: BTreeMap<Slot, SlotReader> = locked(&wanted)
        .iter()
        .filter_map(|slot| Some((slot.clone(), SlotReader::connect(&base, &slot.name, &slot.type_hash, recent)?)))
        .collect();
    let requests = crom_shm::Worker::spawn("cromd-requests", move |stop| {
        read_requests(base, session, slots, answered, timeout, readers, stop)
    })
    .map_err(|e| problem(&e.to_string()))?;
    // Only then the reply topic of each client, which tells it that someone serves.
    *locked(&shared.replies) = Some(BTreeMap::new());
    let slots = locked(&wanted).clone();
    if let Some((_, text)) = shared.follow(context, name, &shape, &slots).into_iter().next() {
        return Err(problem(&text));
    }
    Ok(Called { shape, shared, wanted, unwanted: None, _requests: requests })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crom_idl::TypeHash;

    fn record(direction: Direction, topic: &str, ros_type: &str, slot: &str) -> EndpointRecord {
        EndpointRecord {
            start: 0,
            direction,
            pid: std::process::id(),
            namespace: "/".into(),
            node: "node".into(),
            topic: topic.into(),
            ros_type: ros_type.into(),
            type_hash: TypeHash([7; 32]),
            capacity: 1024,
            limit: 0,
            fixed: false,
            grown: 0,
            depth: 10,
            reliable: true,
            transient_local: false,
            byte_buffer: false,
            slot: slot.into(),
            local: false,
            integrity: false,
            valid_for_ns: 0,
        }
    }

    // A writer of `history` (0: none) on topic /t, and a reader of it from now on.
    fn kept(name: &str, history: u32) -> (PathBuf, crate::slot::GatewaySlot, SlotReader) {
        let base = std::env::temp_dir().join(format!("cromd-missed-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&base);
        std::fs::create_dir_all(&base).unwrap();
        let hash = [3u8; 32];
        let mut slot =
            crate::slot::GatewaySlot::create(&base, "/t", &hash, crom::shape::Class::Topic, 64, 1024, history, 1 << 20)
                .unwrap();
        slot.set(b"first", 1).unwrap();
        let writer = crom_shm::writers(&base, "/t").unwrap().remove(0);
        let name = crom_shm::slot_name("/t", &writer).unwrap();
        let reader = SlotReader::connect(&base, &name, &hash, false).unwrap();
        (base, slot, reader)
    }

    #[test]
    fn a_reader_that_falls_behind_a_history_counts_what_was_gone() {
        // Far more written than the history keeps before the reader looks: what it gets
        // is the last ones, in order, and what was gone is counted, never silent.
        let (base, mut slot, mut reader) = kept("history", 4);
        for n in 2..=201 {
            slot.set(format!("m{n}").as_bytes(), n).unwrap();
        }
        let mut seqs = Vec::new();
        reader.read_each(|m| seqs.push(m.seq)).unwrap();
        assert_eq!(seqs.last(), Some(&201));
        assert!(seqs.windows(2).all(|w| w[1] == w[0] + 1), "the last ones, in order: {seqs:?}");
        assert!(seqs.len() < 200, "a history keeps fewer than 200: {}", seqs.len());
        assert_eq!(reader.missed(), 200 - seqs.len() as u64, "{seqs:?}");
        // Keeping up, nothing more is missed.
        let missed = reader.missed();
        slot.set(b"m202", 202).unwrap();
        reader.read_each(|_| {}).unwrap();
        assert_eq!(reader.missed(), missed);
        std::fs::remove_dir_all(&base).unwrap();
    }

    #[test]
    fn a_reader_that_came_before_the_first_message_counts_what_it_missed_from_the_first() {
        // Attached before its writer wrote anything: all it writes is this reader's, so what
        // its history lost before the first look is counted too, and said with the message.
        for from_oldest in [false, true] {
            let base = std::env::temp_dir().join(format!("cromd-missed-first-{from_oldest}-{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&base);
            std::fs::create_dir_all(&base).unwrap();
            let hash = [3u8; 32];
            let mut slot =
                crate::slot::GatewaySlot::create(&base, "/t", &hash, crom::shape::Class::Topic, 64, 1024, 4, 1 << 20)
                    .unwrap();
            let writer = crom_shm::writers(&base, "/t").unwrap().remove(0);
            let name = crom_shm::slot_name("/t", &writer).unwrap();
            let mut reader = SlotReader::connect(&base, &name, &hash, from_oldest).unwrap();
            for n in 1..=100 {
                slot.set(format!("m{n}").as_bytes(), n).unwrap();
            }
            let mut got = Vec::new();
            reader.read_each(|m| got.push((m.seq, m.lost))).unwrap();
            let lost: u64 = got.iter().map(|g| g.1).sum();
            assert_eq!(lost + got.len() as u64, 100, "every one read or counted: {got:?}");
            assert!(lost > 0 && got[0].1 == lost, "{got:?}");
            assert_eq!(reader.missed(), lost);
            std::fs::remove_dir_all(&base).unwrap();
        }
    }

    #[test]
    fn a_reader_of_the_latest_value_misses_nothing_it_was_promised() {
        // Without a history the latest value is all a writer keeps: skipping is no loss.
        let (base, mut slot, mut reader) = kept("latest", 0);
        for n in 2..=201 {
            slot.set(format!("m{n}").as_bytes(), n).unwrap();
        }
        let mut seqs = Vec::new();
        reader.read_each(|m| seqs.push(m.seq)).unwrap();
        assert_eq!((seqs, reader.missed()), (vec![201], 0));
        std::fs::remove_dir_all(&base).unwrap();
    }

    #[test]
    fn headers_are_split_and_short_messages_are_not_messages() {
        let mut message = 9u64.to_le_bytes().to_vec();
        assert_eq!(split(&message), Some((9, &[][..])));
        message.extend_from_slice(b"body");
        assert_eq!(split(&message), Some((9, &b"body"[..])));
        assert_eq!(split(&message[..7]), None);
        assert_eq!(split(&[]), None);
    }

    #[test]
    fn records_are_sorted_into_the_services_they_belong_to() {
        let mut records = BTreeMap::new();
        let mut add = |r: EndpointRecord| {
            records.insert(std::ffi::OsString::from(format!("{}", records.len())), r);
        };
        add(record(Direction::ServiceServer, "/add", "p/srv/Add", ""));
        add(record(Direction::Subscription, "/add/_crom_request", "p/srv/Add_Request", ""));
        // A reply topic for each client, named by the writer it asks with.
        add(record(Direction::Publisher, "/add/_crom_reply/cc1", "p/srv/Add_Response", "s1"));
        add(record(Direction::Publisher, "/add/_crom_reply/cc2", "p/srv/Add_Response", "s1"));
        add(record(Direction::ServiceClient, "/add", "p/srv/Add", ""));
        add(record(Direction::Publisher, "/add/_crom_request", "p/srv/Add_Request", "c1"));
        add(record(Direction::Publisher, "/add/_crom_request", "p/srv/Add_Request", "c2"));
        add(record(Direction::Subscription, "/add/_crom_reply/cc1", "p/srv/Add_Response", ""));
        add(record(Direction::Subscription, "/add/_crom_reply/cc2", "p/srv/Add_Response", ""));
        add(record(Direction::ServiceClient, "/other", "p/srv/Other", ""));
        // Ordinary topics are not part of any service.
        add(record(Direction::Publisher, "/chatter", "p/msg/Text", "w"));
        add(record(Direction::Subscription, "/chatter", "p/msg/Text", ""));

        let described = describe(&records);
        assert_eq!(described.keys().collect::<Vec<_>>(), ["/add", "/other"]);
        let add = &described["/add"];
        assert!(add.server.is_some() && add.client.is_some());
        assert!(add.request_reader.is_some() && add.reply_reader.is_some());
        assert_eq!(add.reply_writers.len(), 2);
        let requests = slots(&add.request_writers);
        let names: Vec<&str> = requests.iter().map(|s| s.name.as_str()).collect();
        assert_eq!(names, ["/add/_crom_request#c1", "/add/_crom_request#c2"]);
        // Each client's reply topic is named by the writer of its requests.
        let topics: Vec<String> = requests.iter().map(|s| reply_topic("/add", &s.writer)).collect();
        let answered: Vec<&str> = add.reply_writers.iter().map(|r| r.topic.as_str()).collect();
        assert_eq!(topics, answered);
        let other = &described["/other"];
        assert!(other.server.is_none() && other.client.is_some() && other.reply_reader.is_none());
        // A record with a writer id that cannot be one names no slot.
        assert!(
            slots(&[record(Direction::Publisher, "/add/_crom_reply/c1", "p/srv/Add_Response", "no/such")]).is_empty()
        );
    }
}
