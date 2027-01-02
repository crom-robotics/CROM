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

//! Services: a request, and the answer to it.
//!
//! There are no callbacks here either. A server looks at the requests that arrived when
//! it wants to (in its step) and answers them; a client sends a request and looks later
//! for the answer, or waits for it where waiting is allowed.
//!
//! A service is made of hidden topics that keep their messages: one for the requests of
//! every client, and one for the replies to each client, opened by the server when it
//! first sees the client (D-171). A message carries the number of the request it is or
//! answers; nobody reads the answers of another client.

use crate::control::{ControlPort, Taken};
use crate::error::{Error, Loss, MessageError};
use crate::io::{Message, RawIn, RawOut, SampleInfo};
use crate::run::{Port, PortState};
use crate::shape::Shape;
use crom_core::domain::Domain;
use crom_core::endpoint::{EndpointRecord, REQUEST_SUFFIX};
use crom_shm::control::PortKind;
use std::collections::{BTreeMap, VecDeque};
use std::marker::PhantomData;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

/// Which request a message is, or answers: 8 bytes before it.
pub(crate) const HEADER: usize = 8;

pub(crate) use crom_core::endpoint::LOST_MARK;

/// How long a wait of a client sleeps at most before looking whether the process is being
/// shut down (Ctrl-C): a wait is never longer than this past it.
pub(crate) const WAIT_SLICE: Duration = Duration::from_millis(50);

/// How long `ask` waits when no time is given, in every language (D-136): for a server, and
/// for its answer.
pub const SERVICE_TIMEOUT: Duration = Duration::from_secs(5);

/// A wait of a client ends at once when the process is being shut down.
/// Waits until `ready` (a server came), `deadline`, or a shutdown (D-118 C): asleep on the
/// bell of the domain, which rings when a slot comes or goes, instead of looking every few
/// milliseconds; a look every [`LOOK`] at most, for a shutdown asked.
pub(crate) fn wait_for_server(
    base: &std::path::Path,
    name: &str,
    deadline: Instant,
    mut ready: impl FnMut() -> bool,
) -> Result<bool, Error> {
    let epoch = crom_shm::Epoch::open(base).map_err(Error::Shm)?;
    loop {
        let seen = epoch.value();
        if ready() {
            return Ok(true);
        }
        let left = deadline.saturating_duration_since(Instant::now());
        if left.is_zero() {
            return Ok(false);
        }
        interrupted(name)?;
        epoch.wait(seen, left.min(LOOK)).map_err(Error::Shm)?;
    }
}

// The longest a waiter sleeps without looking whether the process is asked to stop.
const LOOK: Duration = Duration::from_millis(50);

pub(crate) fn interrupted(name: &str) -> Result<(), Error> {
    if crom_shm::shutdown::requested() {
        return Err(Error::Unanswered { name: name.to_string(), reason: "the process is shutting down".to_string() });
    }
    Ok(())
}

/// A service type: what `pkg/srv/Name` describes.
pub trait Service {
    /// ROS type name, `pkg/srv/Name`.
    const TYPE: &'static str;
    /// What is asked.
    type Request: Message;
    /// What is answered.
    type Response: Message;
}

/// A request a server took and has not answered yet: give it back with the answer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ticket {
    // Who asked, as this server knows it: the process of the client in the high 32 bits
    // (who changed what, D-140), and a number this server never gives twice.
    client: u64,
    seq: u64,
}

impl Ticket {
    /// The two numbers a ticket is made of, for code that carries it across a boundary.
    pub fn parts(self) -> (u64, u64) {
        (self.client, self.seq)
    }

    /// The ticket made of the two numbers [`Ticket::parts`] gave.
    pub fn from_parts(client: u64, seq: u64) -> Self {
        Ticket { client, seq }
    }
}

fn split(bytes: &[u8]) -> Option<(u64, &[u8])> {
    let seq = u64::from_le_bytes(bytes.get(..HEADER)?.try_into().ok()?);
    Some((seq, &bytes[HEADER..]))
}

// What arrived and was not handed out yet: the messages, one after the other, each with the
// writer it came from (the number its input gives it) and the number of its request.
#[derive(Debug, Default)]
struct Inbox {
    bytes: Vec<u8>,
    items: VecDeque<(u64, u64, usize, usize)>,
    // The largest message taken so far.
    largest: usize,
}

impl Inbox {
    // Takes what arrived, once all before was handed out; `note` sees every message, with
    // the number its header gives and its body, if it has one.
    fn refill(
        &mut self,
        input: &mut RawIn,
        mut note: impl FnMut(SampleInfo, Option<(u64, &[u8])>),
    ) -> Result<(), Error> {
        if !self.items.is_empty() {
            return Ok(());
        }
        self.bytes.clear();
        let (bytes, items, largest) = (&mut self.bytes, &mut self.items, &mut self.largest);
        input.take_each(
            &mut (bytes, items, largest),
            |(bytes, items, largest), message, info: SampleInfo| {
                note(info, split(message));
                // What is too short to say which request it is, is not one: it is left out.
                if let Some((seq, body)) = split(message) {
                    **largest = (**largest).max(body.len());
                    let start = bytes.len();
                    bytes.extend_from_slice(body);
                    items.push_back((info.writer, seq, start, bytes.len()));
                }
                Ok(())
            },
            |_, _, _| {},
        )?;
        Ok(())
    }

    // Room, made between cycles, for what one refill of `input` can bring: so many messages
    // as large as the largest so far (§8.22: a step does not reserve).
    fn make_room(&mut self, input: &RawIn) {
        let most = input.most_per_drain();
        if self.items.capacity() < most {
            self.items.reserve(most - self.items.len());
        }
        let bytes = most.saturating_mul(self.largest);
        if self.bytes.capacity() < bytes {
            self.bytes.reserve(bytes - self.bytes.len());
        }
    }

    fn pop(&mut self) -> Option<(u64, u64, &[u8])> {
        let (writer, seq, start, end) = self.items.pop_front()?;
        Some((writer, seq, &self.bytes[start..end]))
    }
}

/// The server of a service, as encoded messages.
#[derive(Debug)]
pub struct BytesServer {
    requests: RawIn,
    answers: Answers,
    inbox: Inbox,
    buffer: Vec<u8>,
    // Requests lost in the history of a client, to tell it: (its writer, the number of the
    // first, how many); reused.
    lost: Vec<(u64, u64, u64)>,
    movable: Movable,
}

/// Where a server answers (D-171): a reply topic for each client, opened as soon as the
/// server sees the writer the client asks with, so that the client is attached before its
/// first answer is written and keeps it if the server leaves; closed when that writer is
/// gone. The topic is what tells the client that the server is there for it.
#[derive(Debug)]
struct Answers {
    domain: Domain,
    // What every reply topic is made with; the topic is the service's, as it is called now.
    record: EndpointRecord,
    shape: Shape,
    // The output to each client, by the number tickets carry; and that number, by the one
    // the request input gives the client's writer.
    outputs: BTreeMap<u64, RawOut>,
    numbers: BTreeMap<u64, u64>,
    // Counts the clients: a ticket of a client gone, or of before a move, answers nobody.
    next: u64,
    // The changes of the writers of the requests last followed.
    followed: Option<u64>,
    // The writers that are there, while they are followed; reused.
    present: Vec<u64>,
    // The activity the server belongs to: every reply topic, also those opened later, is its.
    owner: Option<Arc<crate::Owner>>,
}

impl Answers {
    fn new(domain: &Domain, record: EndpointRecord, shape: Shape) -> Self {
        Answers {
            domain: domain.clone(),
            record,
            shape,
            outputs: BTreeMap::new(),
            numbers: BTreeMap::new(),
            next: 1,
            followed: None,
            present: Vec::new(),
            owner: None,
        }
    }

    // Belongs to `owner` (D-87): the reply topics there are, and those opened later.
    fn adopt(&mut self, owner: &Arc<crate::Owner>) -> Result<(), Error> {
        for output in self.outputs.values_mut() {
            output.adopt(owner)?;
        }
        self.owner = Some(owner.clone());
        Ok(())
    }

    // Brings the reply topics in line with the writers of `requests`: one for each that
    // came, none for those gone. Only when they changed, unless `always` (between cycles:
    // a writer found dead does not change the list). What cannot be opened is told, and
    // that client is not served until the writers change again.
    fn follow(&mut self, requests: &mut RawIn, always: bool) {
        // Opening a topic makes system calls: never inside a real-time step, between cycles.
        if crate::run::in_realtime_step() {
            return;
        }
        let Ok(changes) = requests.writer_changes() else { return };
        if !always && self.followed == Some(changes) {
            return;
        }
        self.followed = Some(changes);
        let mut present = std::mem::take(&mut self.present);
        present.clear();
        for (key, writer, kept) in requests.writer_ids() {
            present.push(key);
            if self.numbers.contains_key(&key) {
                continue;
            }
            let topic = crom_core::endpoint::reply_topic(&self.record.topic, writer);
            let record = EndpointRecord { topic, ..self.record.clone() };
            let made = RawOut::create(&self.domain, record, self.shape.answering(kept));
            // A new output has no owner yet: adopting it cannot fail.
            let made = made.and_then(|mut output| match &self.owner {
                Some(owner) => output.adopt(owner).map(|_| output),
                None => Ok(output),
            });
            match made {
                Ok(output) => {
                    let pid = crom_core::endpoint::writer_pid(writer).unwrap_or(0);
                    let number = (u64::from(pid) << 32) | (self.next & 0xffff_ffff);
                    self.numbers.insert(key, number);
                    self.outputs.insert(number, output);
                    self.next += 1;
                }
                Err(e) => {
                    self.followed = None;
                    self.refused(writer, &e);
                }
            }
        }
        present.sort_unstable();
        let outputs = &mut self.outputs;
        self.numbers.retain(|key, number| {
            let stays = present.binary_search(key).is_ok();
            if !stays {
                outputs.remove(number);
            }
            stays
        });
        self.present = present;
    }

    // A client whose reply topic could not be opened: said, since nothing else would.
    fn refused(&self, writer: &str, e: &Error) {
        let who = crom_core::names::node_fqn(&self.record.namespace, &self.record.node)
            .unwrap_or_else(|_| self.record.node.clone());
        let text = format!("{}: cannot answer the client {writer}: {e}", self.record.topic);
        crate::report::Teller::of(&self.domain).tell(
            crate::blackbox::Kind::Log,
            crate::Level::Warn,
            &who,
            crate::io::now_ns(),
            &text,
        );
    }

    // The number tickets carry for the client whose writer the request input numbers `key`;
    // 0 (nobody) if it has no reply topic.
    fn number(&self, key: u64) -> u64 {
        self.numbers.get(&key).copied().unwrap_or(0)
    }

    // Tells `client`, if it is still there, that `count` of its requests were lost, with the
    // notice `bytes`: it takes `count` numbers of its reply topic, one per call, so that the
    // client counts them all also if the notice is overwritten (D-171).
    fn tell(&mut self, client: u64, count: u64, bytes: &[u8]) -> Result<(), Error> {
        if let Some(output) = self.outputs.get_mut(&client) {
            output.skip(count.saturating_sub(1));
        }
        self.send(client, bytes)
    }

    // Answers `client`, if it is still there.
    fn send(&mut self, client: u64, bytes: &[u8]) -> Result<(), Error> {
        match self.outputs.get_mut(&client) {
            Some(output) => output.set(bytes).map(|_| ()),
            // Gone, or asked before a move: at most once, as in ROS 2.
            None => Ok(()),
        }
    }

    // Answers under `service` from now on: the reply topics of before are closed, and the
    // ones of the clients there are opened as they are seen.
    fn moved(&mut self, service: &str) {
        self.record.topic = service.to_string();
        self.outputs.clear();
        self.numbers.clear();
        self.followed = None;
    }

    // A real-time cycle: every reply topic fixed now, and the ones to come made so.
    fn prepare_realtime(&mut self) -> Result<(), Error> {
        self.shape = self.shape.fixed_for_realtime(&self.record.topic)?;
        for output in self.outputs.values_mut() {
            output.prepare_realtime()?;
        }
        Ok(())
    }
}

/// What lets a service or an action be pointed elsewhere from outside (`crom remap`), as
/// one port of its component: its name, its record, and its place in the control page.
#[derive(Debug)]
pub(crate) struct Movable {
    record: EndpointRecord,
    endpoints: PathBuf,
    base: PathBuf,
    // The service as the graph sees it; an action is seen by its parts.
    file: Option<crate::record::Announced>,
    control: Option<ControlPort>,
    // A cycle is on: what is asked waits for the next one.
    cycling: bool,
}

impl Movable {
    /// `record` names it and gives its type; `kind` says what it is. `None` for kind:
    /// what the library serves on behalf of a component, which is not rewired.
    pub(crate) fn new(
        domain: &Domain,
        record: EndpointRecord,
        file: Option<crate::record::Announced>,
        kind: Option<PortKind>,
    ) -> Self {
        let control = kind.and_then(|kind| ControlPort::attach(domain, &record, kind));
        Movable {
            record,
            endpoints: domain.endpoints_dir(),
            base: domain.shm_dir().to_path_buf(),
            file,
            control,
            cycling: false,
        }
    }

    pub(crate) fn name(&self) -> &str {
        &self.record.topic
    }

    /// What it is announced with: its name, its type and its component.
    pub(crate) fn record(&self) -> &EndpointRecord {
        &self.record
    }

    // What was asked from outside and not done yet. One load when nothing was.
    fn asked(&mut self) -> Option<Taken> {
        if self.cycling || !self.control.as_ref().is_some_and(ControlPort::news) {
            return None;
        }
        self.control.as_mut().and_then(ControlPort::asked)
    }

    // The full name `name` means for it, if a sealed system lets it go there.
    pub(crate) fn target(&self, name: &str) -> Result<String, Error> {
        let topic = crom_core::names::resolve(&self.record.namespace, &self.record.node, name)?;
        if topic != self.record.topic {
            let node = crom_core::names::node_fqn(&self.record.namespace, &self.record.node)?;
            crate::sealed::check_remap(&self.base, &node, &topic)?;
        }
        Ok(topic)
    }

    // It is called `topic` now: so it is announced, and so the control page says.
    pub(crate) fn moved(&mut self, topic: &str) -> Result<(), Error> {
        let record = EndpointRecord { topic: topic.to_string(), ..self.record.clone() };
        if self.file.is_some() {
            // The new record appears before the old one goes.
            self.file = Some(crate::record::Announced::publish(&self.endpoints, &record)?);
        }
        self.record = record;
        if let Some(control) = &self.control {
            control.moved(topic);
        }
        Ok(())
    }

    // Says how it went; `false` if whoever asked gave up meanwhile (it is to be undone).
    fn answer(&self, taken: &Taken, result: &Result<(), Error>) -> bool {
        let (code, message) = crate::control::code_of(result);
        self.control.as_ref().is_some_and(|c| c.answer(taken, code, &message))
    }

    pub(crate) fn begin_cycle(&mut self) {
        self.cycling = false;
    }

    pub(crate) fn cycle_begun(&mut self) {
        self.cycling = true;
    }

    pub(crate) fn end_cycle(&mut self) {
        self.cycling = false;
    }
}

/// Does what was asked from outside of something that moves as one, through `move_to`:
/// answered, and undone if whoever asked gave up meanwhile.
pub(crate) fn follow<T>(
    this: &mut T,
    movable: fn(&mut T) -> &mut Movable,
    move_to: fn(&mut T, &str) -> Result<(), Error>,
) {
    let Some(taken) = movable(this).asked() else { return };
    let previous = movable(this).name().to_string();
    let result = movable(this).target(&taken.target).and_then(|topic| move_to(this, &topic));
    let moved = movable(this).name() != previous;
    if !movable(this).answer(&taken, &result) && moved {
        let _ = move_to(this, &previous);
    }
}

pub(crate) fn request_topic(service: &str) -> String {
    format!("{service}{REQUEST_SUFFIX}")
}

impl BytesServer {
    // `requests` has its pending requests discarded already; `reply` and `shape` make the
    // reply topic of each client. The clients there now are ready for once it returns.
    pub(crate) fn new(
        domain: &Domain,
        requests: RawIn,
        (reply, shape): (EndpointRecord, Shape),
        movable: Movable,
    ) -> Self {
        let answers = Answers::new(domain, reply, shape);
        let mut server =
            BytesServer { requests, answers, inbox: Inbox::default(), buffer: Vec::new(), lost: Vec::new(), movable };
        server.answers.follow(&mut server.requests, true);
        server
    }

    /// Fully qualified name of the service.
    pub fn name(&self) -> &str {
        self.movable.name()
    }

    fn movable(&mut self) -> &mut Movable {
        &mut self.movable
    }

    pub(crate) fn record(&self) -> &EndpointRecord {
        self.movable.record()
    }

    // What was asked from outside: served under another name. Requests taken and not
    // answered yet are answered nowhere: their clients asked under the old one.
    fn outside(&mut self) {
        follow(self, Self::movable, Self::move_to);
    }

    /// Serves under `topic` (a full name) from now on, all its parts at once. On error,
    /// nothing changed.
    pub(crate) fn move_to(&mut self, topic: &str) -> Result<(), Error> {
        let old = self.movable.name().to_string();
        if topic == old {
            return Ok(());
        }
        self.requests.remap(&request_topic(topic), None)?;
        if let Err(e) = self.movable.moved(topic) {
            let _ = self.requests.remap(&request_topic(&old), None);
            return Err(e);
        }
        // What was asked there before it came is not its business, as for a new server;
        // only then its clients there see it.
        self.inbox.items.clear();
        let _ = self.requests.take_each(&mut (), |_, _, _| Ok(()), |_, _, _| {});
        self.answers.moved(topic);
        self.answers.follow(&mut self.requests, true);
        Ok(())
    }

    /// Blocks until a request is there to be taken, for at most `timeout`: a server that
    /// serves without a rate of its own sleeps in the kernel until it is asked (D-136, B-3).
    /// Returns `false` on timeout. Not in a step, which keeps its pace: there it serves what
    /// is there.
    pub fn wait(&mut self, timeout: Duration) -> Result<bool, Error> {
        self.outside();
        if !self.inbox.items.is_empty() {
            return Ok(true);
        }
        if !timeout.is_zero() {
            crate::run::may_wait(self.name(), "wait()", "serve()")?;
        }
        let deadline = Instant::now() + timeout;
        loop {
            // A client that came while it slept is answered on a topic of its own from now.
            self.answers.follow(&mut self.requests, false);
            let left = deadline.saturating_duration_since(Instant::now());
            if !self.requests.wait_or_writers(left)? {
                return Ok(false);
            }
            if self.requests.updated()? {
                return Ok(true);
            }
            if deadline <= Instant::now() {
                self.answers.follow(&mut self.requests, false);
                return Ok(false);
            }
        }
    }

    // Takes what arrived, and follows the clients that came with it. A client whose requests
    // its history overwrote before they were taken is told which (D-171): the numbers of a
    // client's requests go one by one, as their sequence does, so the ones lost are the ones
    // just before the first that came after them.
    fn refill(&mut self) -> Result<(), Error> {
        let lost = &mut self.lost;
        let taken = self.inbox.refill(&mut self.requests, |info, message| {
            if let (true, Some((number, _))) = (info.lost > 0, message) {
                lost.push((info.writer, number.saturating_sub(info.lost), info.lost));
            }
        });
        self.answers.follow(&mut self.requests, false);
        for i in 0..self.lost.len() {
            let (writer, first, count) = self.lost[i];
            let (header, body) = crom_core::endpoint::lost_requests(first, count);
            self.buffer.clear();
            self.buffer.extend_from_slice(&header.to_le_bytes());
            self.buffer.extend_from_slice(&body);
            // A client gone has nobody to tell; one that cannot be told counts it anyway.
            let _ = self.answers.tell(self.answers.number(writer), count, &self.buffer);
        }
        self.lost.clear();
        taken
    }

    /// How many requests it lost: overwritten in the histories of their clients before it
    /// took them (D-171, rule 2). Each client is told which of its requests were lost.
    pub fn lost(&self) -> u64 {
        self.requests.lost()
    }

    /// The next request that was not taken yet, oldest first, with the ticket its answer
    /// has to carry. `None` when there is none.
    pub fn take(&mut self) -> Result<Option<(&[u8], Ticket)>, Error> {
        self.outside();
        self.refill()?;
        let answers = &self.answers;
        Ok(self.inbox.pop().map(|(writer, seq, body)| (body, Ticket { client: answers.number(writer), seq })))
    }

    /// Whether a request is waiting to be taken.
    pub(crate) fn waiting(&mut self) -> bool {
        self.refill().is_ok() && !self.inbox.items.is_empty()
    }

    /// Answers every request waiting, oldest first, with what `answer` writes into the
    /// response it is given (D-163, for the bindings): a request it cannot read
    /// ([`Answered::Unreadable`]) or code that failed ([`Answered::Failed`]) is not answered,
    /// the others still are, and the first of those is given back with how many were
    /// answered; an error of the library ends it at once.
    pub fn serve_with(&mut self, mut answer: impl FnMut(&[u8], &mut Vec<u8>) -> Answered) -> Result<Served, Error> {
        let mut served = Served::default();
        let mut response = Vec::new();
        while let Some((request, ticket)) = self.take()? {
            response.clear();
            match answer(request, &mut response) {
                Answered::Replied => {
                    self.reply(ticket, &response)?;
                    served.answered += 1;
                }
                failed => {
                    served.failed.get_or_insert(failed);
                }
            }
        }
        Ok(served)
    }

    /// Answers the request `ticket` came with.
    pub fn reply(&mut self, ticket: Ticket, response: &[u8]) -> Result<(), Error> {
        self.outside();
        self.buffer.clear();
        self.buffer.extend_from_slice(&ticket.seq.to_le_bytes());
        self.buffer.extend_from_slice(response);
        self.answers.send(ticket.client, &self.buffer)
    }

    /// Largest request and largest response, in bytes.
    pub fn capacity(&self) -> usize {
        self.answers.shape.capacity - HEADER
    }
}

/// A client of a service, as encoded messages.
#[derive(Debug)]
pub struct BytesClient {
    requests: RawOut,
    // Its own reply topic (D-171): only its answers come here.
    replies: RawIn,
    inbox: Inbox,
    buffer: Vec<u8>,
    next: u64,
    // Its requests still unanswered, among the last `Waiting::WINDOW` it asked.
    waiting: Waiting,
    // The answer `ask` and `answer` hand out.
    answer: Vec<u8>,
    // Answers of its own lost in its reply topic (the core counts them, D-171) not said yet
    // by `take`; every call it was told was lost; and the last request it was told its
    // server lost (a second server tells it again).
    unsaid: u64,
    // Numbers that notices it received took before themselves, not yet seen as lost.
    owed: u64,
    // Of `unsaid`, how many were lost on the link between machines.
    unsaid_on_link: u64,
    lost: u64,
    // Answers dropped: a second one to a request, or one to nothing it waits for.
    stray: u64,
    told: u64,
    movable: Movable,
}

/// Which of the last `WINDOW` requests of a client are still waiting for their answer: one
/// bit per request number, modulo the window. Fixed size, nothing allocated as it asks.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Waiting([u64; Waiting::WINDOW as usize / 64]);

impl Default for Waiting {
    fn default() -> Self {
        Waiting([0; Waiting::WINDOW as usize / 64])
    }
}

impl Waiting {
    // Requests a client can have unanswered: an answer to an older one is not waited for.
    const WINDOW: u64 = 4096;

    fn bit(seq: u64) -> (usize, u64) {
        let i = seq % Self::WINDOW;
        ((i / 64) as usize, 1 << (i % 64))
    }

    // Request `seq` was sent: its bit replaces the one of `seq - WINDOW`.
    fn asked(&mut self, seq: u64) {
        let (word, mask) = Self::bit(seq);
        self.0[word] |= mask;
    }

    // Whether `seq` was waiting, given `next` is the number of the next request; it waits
    // no more.
    fn answered(&mut self, seq: u64, next: u64) -> bool {
        if seq >= next || next - seq > Self::WINDOW {
            return false;
        }
        let (word, mask) = Self::bit(seq);
        let was = self.0[word] & mask != 0;
        self.0[word] &= !mask;
        was
    }
}

// The numbers a message of a reply topic took before itself: for a notice of `k` lost
// requests, `k - 1` (D-171); none for an answer.
fn notice_numbers(seq: u64, body: &[u8]) -> u64 {
    if seq & LOST_MARK == 0 {
        return 0;
    }
    body.try_into().map_or(0, u64::from_le_bytes).saturating_sub(1)
}

// What a client takes next: an answer (its number and where its bytes are in the inbox), or
// calls lost: requests its server lost, or answers of its own.
enum Got {
    Answer(u64, usize, usize),
    Lost { cause: Loss, count: u64 },
}

impl BytesClient {
    pub(crate) fn new(requests: RawOut, mut replies: RawIn, movable: Movable) -> Self {
        // What its reply topic loses it says itself: only it knows the numbers a notice takes.
        replies.owner_says_lost();
        BytesClient {
            requests,
            replies,
            inbox: Inbox::default(),
            buffer: Vec::new(),
            next: 1,
            waiting: Waiting::default(),
            answer: Vec::new(),
            unsaid: 0,
            owed: 0,
            unsaid_on_link: 0,
            lost: 0,
            stray: 0,
            told: 0,
            movable,
        }
    }

    /// Fully qualified name of the service.
    pub fn name(&self) -> &str {
        self.movable.name()
    }

    fn movable(&mut self) -> &mut Movable {
        &mut self.movable
    }

    pub(crate) fn record(&self) -> &EndpointRecord {
        self.movable.record()
    }

    // What was asked from outside: asks another service. An answer still due from the old
    // one does not come.
    fn outside(&mut self) {
        follow(self, Self::movable, Self::move_to);
    }

    /// Asks `topic` (a full name) from now on, all its parts at once. On error, nothing
    /// changed.
    pub(crate) fn move_to(&mut self, topic: &str) -> Result<(), Error> {
        let old = self.movable.name().to_string();
        if topic == old {
            return Ok(());
        }
        // A writer of its own there, and the reply topic named by it.
        self.requests.remap(&request_topic(topic))?;
        let mine = crom_core::endpoint::reply_topic(topic, self.requests.writer_id());
        if let Err(e) = self.replies.remap(&mine, None).and_then(|_| self.movable.moved(topic)) {
            let _ = self.requests.remap(&request_topic(&old));
            let back = crom_core::endpoint::reply_topic(&old, self.requests.writer_id());
            let _ = self.replies.remap(&back, None);
            return Err(e);
        }
        // What the old one still had to say does not come.
        self.inbox.items.clear();
        self.waiting = Waiting::default();
        self.unsaid = 0;
        self.owed = 0;
        self.unsaid_on_link = 0;
        Ok(())
    }

    /// Waits until a server of the service is there, or `deadline`: whether one is. Asleep
    /// until a slot of the domain comes or goes, not looking again and again. Not for a step.
    pub fn wait_for_server(&mut self, deadline: Instant) -> Result<bool, Error> {
        let base = self.replies.base().to_path_buf();
        let name = self.movable.name().to_string();
        wait_for_server(&base, &name, deadline, || self.server_ready())
    }

    // The directory of the store of its domain: where its bell is.
    pub(crate) fn base(&self) -> &std::path::Path {
        self.replies.base()
    }

    /// Whether a server of the service is there.
    pub fn server_ready(&mut self) -> bool {
        self.outside();
        // Looking is what finds a server that just arrived.
        let _ = self.replies.updated();
        self.replies.has_writer()
    }

    /// Sends a request and returns its number, which its answer will carry. It does not
    /// wait. A request sent while no server is there is not answered: see
    /// [`BytesClient::server_ready`].
    pub fn call(&mut self, request: &[u8]) -> Result<u64, Error> {
        self.outside();
        let seq = self.next;
        self.buffer.clear();
        self.buffer.extend_from_slice(&seq.to_le_bytes());
        self.buffer.extend_from_slice(request);
        self.requests.set(&self.buffer)?;
        self.waiting.asked(seq);
        self.next += 1;
        // Whoever can answer this request is there by now: looking attaches to it, so that
        // its answer is not lost if it leaves before the answer is looked for.
        let _ = self.replies.updated();
        Ok(seq)
    }

    /// The next answer that arrived, with the number of the request it answers. `None`
    /// when there is none yet. [`Error::Lost`] once for each loss: answers overwritten
    /// before they were taken (it asked more than its server keeps for it without looking),
    /// requests its server lost (it called faster than the server took them, D-171), or
    /// answers lost on the link between machines (D-175); its `cause` says which. An answer
    /// that came after a loss may be given before it is told.
    pub fn take(&mut self) -> Result<Option<(u64, &[u8])>, Error> {
        match self.next_got()? {
            None => Ok(None),
            Some(Got::Answer(seq, start, end)) => Ok(Some((seq, &self.inbox.bytes[start..end]))),
            Some(Got::Lost { cause, count }) => Err(self.lost_error(cause, count)),
        }
    }

    // What `take` gives next.
    fn next_got(&mut self) -> Result<Option<Got>, Error> {
        self.outside();
        loop {
            if self.inbox.items.is_empty() {
                // Every number of its topic is a call of its own (D-171): what its drains lost is
                // calls lost, but for the numbers a notice took before itself, which its writer
                // left unused. Those are lost in the drain of the notice, or in a later one when
                // the notice was handed out as the latest value before its history had it. Of
                // the rest, what its writer left unused was lost on the link (the gateway asked
                // for it outside and got no answer, D-175).
                let owed = &mut self.owed;
                self.inbox.refill(&mut self.replies, |_, message| {
                    *owed += message.map_or(0, |(seq, body)| notice_numbers(seq, body));
                })?;
                let (lost, unused) = self.replies.take_drained_lost();
                let paid = unused.min(self.owed);
                self.owed -= paid;
                let on_link = unused - paid;
                self.unsaid += lost - paid;
                self.unsaid_on_link = (self.unsaid_on_link + on_link).min(self.unsaid);
                // Said as the core says losses, by their cause.
                self.replies.say_lost(lost - paid, on_link);
            }
            if self.unsaid_on_link > 0 {
                let count = std::mem::take(&mut self.unsaid_on_link);
                self.unsaid -= count;
                self.lost += count;
                return Ok(Some(Got::Lost { cause: Loss::OnLink, count }));
            }
            if self.unsaid > 0 {
                let count = std::mem::take(&mut self.unsaid);
                self.lost += count;
                return Ok(Some(Got::Lost { cause: Loss::Overwritten, count }));
            }
            let Some((_, seq, start, end)) = self.inbox.items.pop_front() else { return Ok(None) };
            if seq & LOST_MARK != 0 {
                // Requests its server lost: of what it asked, and not answered yet.
                let said =
                    self.inbox.bytes.get(start..end).and_then(|b| b.try_into().ok()).map_or(0, u64::from_le_bytes);
                let end = (seq & !LOST_MARK).saturating_add(said).min(self.next);
                let first = (seq & !LOST_MARK).max(self.told + 1);
                if end > first {
                    self.told = end - 1;
                    self.lost += end - first;
                    return Ok(Some(Got::Lost { cause: Loss::ByServer, count: end - first }));
                }
                continue;
            }
            // Each request answered once, in whatever order: a second answer (two servers)
            // or one to nothing it is waiting for is dropped and counted.
            if self.waiting.answered(seq, self.next) {
                return Ok(Some(Got::Answer(seq, start, end)));
            }
            self.stray += 1;
        }
    }

    // Answers dropped as a second one or one to nothing it waited for; for the port
    // counters of D-166.
    #[cfg_attr(not(test), allow(dead_code))]
    pub(crate) fn stray(&self) -> u64 {
        self.stray
    }

    fn lost_error(&self, cause: Loss, count: u64) -> Error {
        Error::Lost { name: self.movable.name().to_string(), count, cause }
    }

    /// How many of its calls it was told were lost (D-171, rule 2): answers overwritten in its
    /// reply topic before it took them, and requests its server lost. Each loss is also an
    /// [`Error::Lost`] of [`BytesClient::take`].
    pub fn lost(&self) -> u64 {
        self.lost
    }

    /// Blocks until an answer may have arrived, for at most `timeout`. Not for a step
    /// that must not block.
    pub fn wait(&mut self, timeout: Duration) -> Result<bool, Error> {
        if !self.inbox.items.is_empty() {
            return Ok(true);
        }
        // Looking without waiting is always allowed.
        if !timeout.is_zero() {
            crate::run::may_wait(self.movable.name(), "wait()", "answer() in a later cycle")?;
        }
        self.replies.wait(timeout)
    }

    /// Asks and waits for the answer, all in one: waits for a server if there is none
    /// yet, sends the request and returns its answer. Within [`SERVICE_TIMEOUT`] in all, or
    /// it is an [`Error::Unanswered`] that says what was missing. Not for a step that must
    /// not block: there, [`BytesClient::call`] and [`BytesClient::answer`].
    pub fn ask(&mut self, request: &[u8]) -> Result<&[u8], Error> {
        self.ask_within(request, SERVICE_TIMEOUT)
    }

    /// [`BytesClient::ask`], within `timeout` instead of [`SERVICE_TIMEOUT`].
    pub fn ask_within(&mut self, request: &[u8], timeout: Duration) -> Result<&[u8], Error> {
        crate::run::may_wait(self.movable.name(), "ask()", "call() and, in a later cycle, answer()")?;
        let deadline = Instant::now() + timeout;
        let unanswered = |name: &str, reason: String| Error::Unanswered { name: name.to_string(), reason };
        if !self.wait_for_server(deadline)? {
            return Err(unanswered(self.movable.name(), format!("nobody serves it (waited {:?})", timeout)));
        }
        let number = self.call(request)?;
        loop {
            if self.keep_answer_to(number)? {
                return Ok(&self.answer);
            }
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Err(unanswered(self.movable.name(), format!("no answer in {:?}", timeout)));
            }
            interrupted(self.movable.name())?;
            self.wait(left.min(WAIT_SLICE))?;
        }
    }

    /// Sends a request and waits for its answer, for at most `timeout`. `None` if it did
    /// not arrive in time (it may still arrive: [`BytesClient::take`] hands it out then).
    /// Not for a step that must not block.
    pub fn call_wait(&mut self, request: &[u8], timeout: Duration) -> Result<Option<&[u8]>, Error> {
        crate::run::may_wait(self.movable.name(), "call_wait()", "call() and, in a later cycle, answer()")?;
        let number = self.call(request)?;
        let deadline = Instant::now() + timeout;
        loop {
            if self.keep_answer_to(number)? {
                return Ok(Some(&self.answer));
            }
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Ok(None);
            }
            interrupted(self.movable.name())?;
            self.wait(left.min(WAIT_SLICE))?;
        }
    }

    /// The answer to the last request sent with [`BytesClient::call`], once, when it
    /// has arrived: `None` until then, and afterwards. Answers to older requests are
    /// dropped: for a step that asks, goes on, and looks in a later cycle.
    pub fn answer(&mut self) -> Result<Option<&[u8]>, Error> {
        let found = self.keep_answer_to(self.next - 1)?;
        Ok(found.then_some(self.answer.as_slice()))
    }

    // Takes what arrived; whether the answer to request `number` was there. If it was,
    // it is kept to be handed out; the others are dropped, and so is a loss of them: the
    // answer to the last request is the newest, never the one overwritten, and the last
    // request is never the one its server lost (only a newer one overwrites it).
    fn keep_answer_to(&mut self, number: u64) -> Result<bool, Error> {
        let mut kept = std::mem::take(&mut self.answer);
        let mut found = false;
        let taken = loop {
            match self.next_got() {
                Ok(Some(Got::Answer(answered, start, end))) if answered == number => {
                    kept.clear();
                    kept.extend_from_slice(&self.inbox.bytes[start..end]);
                    found = true;
                }
                Ok(Some(_)) => {}
                Ok(None) => break Ok(found),
                Err(e) => break Err(e),
            }
        };
        self.answer = kept;
        taken
    }

    /// Largest request and largest response, in bytes.
    pub fn capacity(&self) -> usize {
        self.requests.capacity() - HEADER
    }
}

fn message_error(name: &str, e: MessageError) -> Error {
    Error::Message { topic: name.to_string(), reason: e.0 }
}

/// The server of a service.
///
/// ```ignore
/// let mut add = component.serve::<AddTwoInts>("/add_two_ints")?;
/// // In the step of the component:
/// add.serve(|request| AddTwoIntsResponse { sum: request.a + request.b })?;
/// ```
#[derive(Debug)]
pub struct Server<S: Service> {
    raw: BytesServer,
    buffer: Vec<u8>,
    _service: PhantomData<S>,
}

impl<S: Service> Server<S> {
    pub(crate) fn new(raw: BytesServer) -> Self {
        Server { raw, buffer: Vec::new(), _service: PhantomData }
    }

    /// Fully qualified name of the service.
    pub fn name(&self) -> &str {
        self.raw.name()
    }

    /// How many requests it lost. See [`BytesServer::lost`].
    pub fn lost(&self) -> u64 {
        self.raw.lost()
    }

    /// The next request that was not taken yet, oldest first, with the ticket its answer
    /// has to carry. A request that cannot be decoded is an error, and is not seen again.
    pub fn take(&mut self) -> Result<Option<(S::Request, Ticket)>, Error> {
        // Decoded first, named only if it fails: nothing copied per request.
        let Some((request, ticket)) = self.raw.take()?.map(|(bytes, ticket)| (S::Request::decode(bytes), ticket))
        else {
            return Ok(None);
        };
        request.map(|r| Some((r, ticket))).map_err(|e| message_error(self.raw.name(), e))
    }

    /// Answers the request `ticket` came with.
    pub fn reply(&mut self, ticket: Ticket, response: &S::Response) -> Result<(), Error> {
        self.buffer.clear();
        response.encode(&mut self.buffer).map_err(|e| message_error(self.raw.name(), e))?;
        self.raw.reply(ticket, &self.buffer)
    }

    /// Blocks until a request is there, for at most `timeout`; `false` on timeout. With it a
    /// server serves without a rate: `while crom::ok() { if s.wait(t)? { s.serve(f)?; } }`.
    pub fn wait(&mut self, timeout: Duration) -> Result<bool, Error> {
        self.raw.wait(timeout)
    }

    /// Answers every request that arrived, with `answer`, and returns how many there
    /// were. A request that cannot be decoded is skipped, and reported at the end.
    pub fn serve(&mut self, mut answer: impl FnMut(&S::Request) -> S::Response) -> Result<usize, Error> {
        let (mut count, mut first_error) = (0, None);
        loop {
            match self.take() {
                Ok(Some((request, ticket))) => {
                    self.reply(ticket, &answer(&request))?;
                    count += 1;
                }
                Ok(None) => break,
                Err(e @ Error::Message { .. }) => {
                    first_error.get_or_insert(e);
                }
                Err(e) => return Err(e),
            }
        }
        first_error.map_or(Ok(count), Err)
    }
}

/// What code answering a request said ([`BytesServer::serve_with`]).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Answered {
    /// The response is written: it is sent.
    Replied,
    /// The request could not be read as its type: why.
    Unreadable(String),
    /// The code that answers failed: why.
    Failed(String),
}

/// What [`BytesServer::serve_with`] did: how many requests it answered, and the first that
/// was not ([`Answered::Unreadable`] or [`Answered::Failed`]).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Served {
    /// Requests answered.
    pub answered: usize,
    /// The first request not answered, and why.
    pub failed: Option<Answered>,
}

/// A client of a service.
///
/// ```ignore
/// let mut add = component.client::<AddTwoInts>("/add_two_ints")?;
/// let number = add.call(&AddTwoIntsRequest { a: 2, b: 3 })?;
/// // Later, in a step:
/// if let Some((answered, response)) = add.take()? { /* ... */ }
/// ```
#[derive(Debug)]
pub struct Client<S: Service> {
    raw: BytesClient,
    buffer: Vec<u8>,
    _service: PhantomData<S>,
}

impl<S: Service> Client<S> {
    pub(crate) fn new(raw: BytesClient) -> Self {
        Client { raw, buffer: Vec::new(), _service: PhantomData }
    }

    /// Fully qualified name of the service.
    pub fn name(&self) -> &str {
        self.raw.name()
    }

    /// How many of its calls it was told were lost. See [`BytesClient::lost`].
    pub fn lost(&self) -> u64 {
        self.raw.lost()
    }

    /// Blocks until an answer may have arrived, for at most `timeout`. See [`BytesClient::wait`].
    pub fn wait(&mut self, timeout: Duration) -> Result<bool, Error> {
        self.raw.wait(timeout)
    }

    /// Whether a server of the service is there. A request sent while there is none is
    /// not answered.
    pub fn server_ready(&mut self) -> bool {
        self.raw.server_ready()
    }

    /// Sends a request and returns its number, which its answer will carry. It does not wait.
    pub fn call(&mut self, request: &S::Request) -> Result<u64, Error> {
        self.buffer.clear();
        request.encode(&mut self.buffer).map_err(|e| message_error(self.raw.name(), e))?;
        self.raw.call(&self.buffer)
    }

    /// The next answer that arrived, with the number of the request it answers.
    pub fn take(&mut self) -> Result<Option<(u64, S::Response)>, Error> {
        let Some((seq, response)) = self.raw.take()?.map(|(seq, bytes)| (seq, S::Response::decode(bytes))) else {
            return Ok(None);
        };
        response.map(|r| Some((seq, r))).map_err(|e| message_error(self.raw.name(), e))
    }

    /// Asks and waits for the answer, all in one: waits for a server if there is none
    /// yet, sends the request and returns its answer. Within [`SERVICE_TIMEOUT`] in all, or
    /// it is an [`Error::Unanswered`] that says what was missing.
    ///
    /// ```ignore
    /// let response = add.ask(&AddTwoIntsRequest { a: 2, b: 3 })?;
    /// ```
    ///
    /// Not for a step that must not block: there, [`Client::call`] and [`Client::answer`].
    pub fn ask(&mut self, request: &S::Request) -> Result<S::Response, Error> {
        self.ask_within(request, SERVICE_TIMEOUT)
    }

    /// [`Client::ask`], within `timeout` instead of [`SERVICE_TIMEOUT`].
    pub fn ask_within(&mut self, request: &S::Request, timeout: Duration) -> Result<S::Response, Error> {
        self.buffer.clear();
        request.encode(&mut self.buffer).map_err(|e| message_error(self.raw.name(), e))?;
        let response = S::Response::decode(self.raw.ask_within(&self.buffer, timeout)?);
        response.map_err(|e| message_error(self.raw.name(), e))
    }

    /// The answer to the last request sent with [`Client::call`], once, when it has
    /// arrived: `None` until then, and afterwards. For a step that asks, goes on, and
    /// looks in a later cycle:
    ///
    /// ```ignore
    /// add.call(&request)?;                              // in one cycle
    /// if let Some(response) = add.answer()? { /* ... */ }   // in the ones that follow
    /// ```
    pub fn answer(&mut self) -> Result<Option<S::Response>, Error> {
        let response = self.raw.answer()?.map(S::Response::decode).transpose();
        response.map_err(|e| message_error(self.raw.name(), e))
    }

    /// Sends a request and waits for its answer, for at most `timeout`. `None` if it did
    /// not arrive in time (it may still arrive: [`Client::take`] hands it out then). Not
    /// for a step that must not block.
    pub fn call_wait(&mut self, request: &S::Request, timeout: Duration) -> Result<Option<S::Response>, Error> {
        self.buffer.clear();
        request.encode(&mut self.buffer).map_err(|e| message_error(self.raw.name(), e))?;
        let response = self.raw.call_wait(&self.buffer, timeout)?.map(S::Response::decode).transpose();
        response.map_err(|e| message_error(self.raw.name(), e))
    }
}

macro_rules! service_port {
    ($type:ty) => {
        // Servers and clients take part in a cycle so that they can be handed to it; what
        // is asked from outside is done when it begins, and not again until it ends.
        impl Port for $type {
            fn begin_cycle(&mut self, _now: crate::Time) -> Result<PortState, Error> {
                self.movable.begin_cycle();
                self.outside();
                self.movable.cycle_begun();
                Ok(PortState::Ready)
            }

            fn end_cycle(&mut self) {
                self.movable.end_cycle();
            }

            fn port_topic(&self) -> &str {
                self.name()
            }

            fn port_lost(&self) -> u64 {
                self.lost()
            }

            fn request_topics(&self, topics: &mut Vec<String>) {
                self.asked_on(topics);
            }

            fn adopt(&mut self, owner: &Arc<crate::Owner>) -> Result<(), Error> {
                self.adopt_writers(owner)
            }

            fn between_cycles(&mut self) {
                self.attend();
                // What is asked from outside is done between cycles too: a server that sleeps
                // until it is asked would otherwise never take it (D-161).
                self.outside();
            }

            fn prepare_realtime(&mut self) -> Result<(), Error> {
                self.prepare()
            }
        }
    };
}

macro_rules! typed_service_port {
    ($type:ty, $($generics:tt)*) => {
        impl<$($generics)*> Port for $type {
            fn begin_cycle(&mut self, now: crate::Time) -> Result<PortState, Error> {
                self.raw.begin_cycle(now)
            }

            fn end_cycle(&mut self) {
                self.raw.end_cycle();
            }

            fn port_topic(&self) -> &str {
                self.name()
            }

            fn port_lost(&self) -> u64 {
                self.raw.port_lost()
            }

            fn port_busy(&self) -> u64 {
                self.raw.port_busy()
            }

            fn request_topics(&self, topics: &mut Vec<String>) {
                self.raw.request_topics(topics);
            }

            fn adopt(&mut self, owner: &Arc<crate::Owner>) -> Result<(), Error> {
                self.raw.adopt(owner)
            }

            fn between_cycles(&mut self) {
                self.raw.between_cycles();
            }

            fn prepare_realtime(&mut self) -> Result<(), Error> {
                self.raw.prepare_realtime()
            }
        }
    };
}

impl BytesServer {
    // Where it is asked: its request topic (D-161).
    fn asked_on(&self, topics: &mut Vec<String>) {
        topics.push(request_topic(self.name()));
    }

    // Between cycles: the writers that came or went, and a reply topic for each client.
    fn attend(&mut self) {
        self.requests.between_cycles();
        self.answers.follow(&mut self.requests, true);
        self.inbox.make_room(&self.requests);
    }

    fn prepare(&mut self) -> Result<(), Error> {
        self.requests.prepare_realtime();
        self.inbox.make_room(&self.requests);
        self.answers.prepare_realtime()
    }

    // What it writes, its answers, belongs to the activity that owns it.
    fn adopt_writers(&mut self, owner: &Arc<crate::Owner>) -> Result<(), Error> {
        self.answers.adopt(owner)
    }
}

impl BytesClient {
    // What it writes, its requests, belongs to the activity that owns it.
    fn adopt_writers(&mut self, owner: &Arc<crate::Owner>) -> Result<(), Error> {
        self.requests.adopt(owner)
    }

    fn attend(&mut self) {
        self.replies.between_cycles();
        self.inbox.make_room(&self.replies);
    }

    fn prepare(&mut self) -> Result<(), Error> {
        self.replies.prepare_realtime();
        self.inbox.make_room(&self.replies);
        self.requests.prepare_realtime()
    }
}

// A client is asked nothing: it asks.
impl BytesClient {
    fn asked_on(&self, _topics: &mut Vec<String>) {}
}

service_port!(BytesServer);
service_port!(BytesClient);
typed_service_port!(Server<S>, S: Service);
typed_service_port!(Client<S>, S: Service);

#[cfg(test)]
mod tests {
    use super::Waiting;
    use crate::testing::msg::{AddTwoInts, AddTwoIntsRequest, AddTwoIntsResponse};
    use crate::testing::TestDomain;
    use std::time::{Duration, Instant};

    // A ticket answered twice (as two servers would): the client hands out the first and
    // drops and counts the second; a request it never made is not answered either.
    #[test]
    fn a_second_answer_is_dropped_and_counted() {
        let t = TestDomain::new();
        let build = |name: &str| crate::Component::builder(name).domain(t.domain()).build().unwrap();
        let (mut s, mut c) = (build("server"), build("client"));
        let mut server = s.serve::<AddTwoInts>("/strays").unwrap();
        let mut client = c.client::<AddTwoInts>("/strays").unwrap();
        let deadline = Instant::now() + Duration::from_secs(5);
        while !client.server_ready() {
            let _ = server.take();
            assert!(Instant::now() < deadline, "the client never saw its server");
            std::thread::sleep(Duration::from_millis(5));
        }
        let asked = client.call(&AddTwoIntsRequest { a: 1, b: 2 }).unwrap();
        let deadline = Instant::now() + Duration::from_secs(5);
        let ticket = loop {
            if let Some((_, ticket)) = server.take().unwrap() {
                break ticket;
            }
            assert!(Instant::now() < deadline, "the server never got the request");
        };
        server.reply(ticket, &AddTwoIntsResponse { sum: 3 }).unwrap();
        server.reply(ticket, &AddTwoIntsResponse { sum: 4 }).unwrap();
        let unasked = super::Ticket { seq: asked + 1, ..ticket };
        server.reply(unasked, &AddTwoIntsResponse { sum: 5 }).unwrap();
        let mut got = Vec::new();
        let deadline = Instant::now() + Duration::from_secs(2);
        while client.raw.stray() < 2 && Instant::now() < deadline {
            match client.take().unwrap() {
                Some((number, answer)) => got.push((number, answer.sum)),
                None => std::thread::sleep(Duration::from_millis(5)),
            }
        }
        assert_eq!(got, vec![(asked, 3)]);
        assert_eq!(client.raw.stray(), 2);
        assert_eq!(client.take().unwrap(), None);
    }

    #[test]
    fn every_request_waiting_is_answered_once_in_any_order() {
        let mut w = Waiting::default();
        for seq in 1..=3 {
            w.asked(seq);
        }
        let next = 4;
        assert!(w.answered(3, next));
        assert!(w.answered(1, next));
        assert!(!w.answered(3, next), "a second answer is not waited for");
        assert!(w.answered(2, next));
        assert!(!w.answered(0, next), "0 is never asked");
        assert!(!w.answered(4, next), "not asked yet");
        assert!(!w.answered(u64::MAX, next));
    }

    #[test]
    fn a_request_older_than_the_window_is_not_waited_for() {
        let mut w = Waiting::default();
        let last = Waiting::WINDOW + 20;
        for seq in 1..=last {
            w.asked(seq);
        }
        let next = last + 1;
        let oldest = next - Waiting::WINDOW;
        // Its bit went to `seq + WINDOW`.
        assert!(!w.answered(oldest - 1, next));
        assert!(w.answered(oldest, next), "the oldest one inside the window still waits");
        assert!(w.answered(oldest - 1 + Waiting::WINDOW, next));
        assert!(!w.answered(oldest - 1 + Waiting::WINDOW, next));
        assert!(w.answered(last - 1, next));
    }
}
