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
//! A service is made of two hidden topics that keep their messages: one for the
//! requests of every client, one for the replies of the server. Every message carries
//! who asked and which of its requests it is, so each client finds its own answers.

use crate::control::{ControlPort, Taken};
use crate::error::{Error, MessageError};
use crate::io::{Message, RawIn, RawOut, SampleInfo};
use crate::run::{Port, PortState};
use crom_core::domain::Domain;
use crom_core::endpoint::{EndpointRecord, REPLY_SUFFIX, REQUEST_SUFFIX};
use crom_shm::control::PortKind;
use std::collections::VecDeque;
use std::marker::PhantomData;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

/// Who asked, and which of its requests it is: 16 bytes before the message.
pub(crate) const HEADER: usize = 16;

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

fn header(client: u64, seq: u64) -> [u8; HEADER] {
    let mut bytes = [0u8; HEADER];
    bytes[..8].copy_from_slice(&client.to_le_bytes());
    bytes[8..].copy_from_slice(&seq.to_le_bytes());
    bytes
}

fn split(bytes: &[u8]) -> Option<(u64, u64, &[u8])> {
    let client = u64::from_le_bytes(bytes.get(..8)?.try_into().ok()?);
    let seq = u64::from_le_bytes(bytes.get(8..HEADER)?.try_into().ok()?);
    Some((client, seq, &bytes[HEADER..]))
}

// What arrived and was not handed out yet: the messages, one after the other.
#[derive(Debug, Default)]
struct Inbox {
    bytes: Vec<u8>,
    items: VecDeque<(u64, u64, usize, usize)>,
}

impl Inbox {
    fn refill(&mut self, input: &mut RawIn, only_client: Option<u64>) -> Result<(), Error> {
        if !self.items.is_empty() {
            return Ok(());
        }
        self.bytes.clear();
        let (bytes, items) = (&mut self.bytes, &mut self.items);
        let mut state = (bytes, items);
        input.take_each(
            &mut state,
            |(bytes, items), message, _: SampleInfo| {
                // What is too short to say who asked is not a request: it is left out.
                if let Some((client, seq, body)) = split(message) {
                    if only_client.map_or(true, |me| me == client) {
                        let start = bytes.len();
                        bytes.extend_from_slice(body);
                        items.push_back((client, seq, start, bytes.len()));
                    }
                }
                Ok(())
            },
            |_, _, _| {},
        )?;
        Ok(())
    }

    fn pop(&mut self) -> Option<(u64, u64, &[u8])> {
        let (client, seq, start, end) = self.items.pop_front()?;
        Some((client, seq, &self.bytes[start..end]))
    }
}

/// The server of a service, as encoded messages.
#[derive(Debug)]
pub struct BytesServer {
    requests: RawIn,
    replies: RawOut,
    inbox: Inbox,
    buffer: Vec<u8>,
    movable: Movable,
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

/// What a client is told when the server of its service has a place for no more clients:
/// the server decides it, not the client.
pub(crate) fn crowded(name: &str, e: Error) -> Error {
    match e {
        Error::Shm(crom_shm::Error::TooManyReaders) => Error::Unanswered {
            name: name.to_string(),
            reason: "its server has a place for no more clients: it takes as many as max_readers in the \
                     options it is served with (8 by default)"
                .to_string(),
        },
        other => other,
    }
}

fn request_topic(service: &str) -> String {
    format!("{service}{REQUEST_SUFFIX}")
}

fn reply_topic(service: &str) -> String {
    format!("{service}{REPLY_SUFFIX}")
}

impl BytesServer {
    pub(crate) fn new(requests: RawIn, replies: RawOut, movable: Movable) -> Self {
        BytesServer { requests, replies, inbox: Inbox::default(), buffer: Vec::new(), movable }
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
    // answered yet are answered there, where their clients no longer look.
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
        if let Err(e) = self.replies.remap(&reply_topic(topic)) {
            let _ = self.requests.remap(&request_topic(&old), None);
            return Err(e);
        }
        if let Err(e) = self.movable.moved(topic) {
            let _ = self.requests.remap(&request_topic(&old), None);
            let _ = self.replies.remap(&reply_topic(&old));
            return Err(e);
        }
        // What was asked there before it came is not its business, as for a new server.
        let _ = self.requests.take_each(&mut (), |_, _, _| Ok(()), |_, _, _| {});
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
        self.requests.wait(timeout)
    }

    /// The next request that was not taken yet, oldest first, with the ticket its answer
    /// has to carry. `None` when there is none.
    pub fn take(&mut self) -> Result<Option<(&[u8], Ticket)>, Error> {
        self.outside();
        self.inbox.refill(&mut self.requests, None)?;
        Ok(self.inbox.pop().map(|(client, seq, body)| (body, Ticket { client, seq })))
    }

    /// Whether a request is waiting to be taken.
    pub(crate) fn waiting(&mut self) -> bool {
        self.inbox.refill(&mut self.requests, None).is_ok() && !self.inbox.items.is_empty()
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
        self.buffer.extend_from_slice(&header(ticket.client, ticket.seq));
        self.buffer.extend_from_slice(response);
        self.replies.set(&self.buffer).map(|_| ())
    }

    /// Largest request and largest response, in bytes.
    pub fn capacity(&self) -> usize {
        self.replies.capacity() - HEADER
    }
}

static NEXT_CLIENT: AtomicU64 = AtomicU64::new(1);

/// A client of a service, as encoded messages.
#[derive(Debug)]
pub struct BytesClient {
    requests: RawOut,
    replies: RawIn,
    inbox: Inbox,
    buffer: Vec<u8>,
    id: u64,
    next: u64,
    // The last request whose answer was handed out: a second answer to it (two servers)
    // is not handed out again.
    answered: u64,
    // The answer `ask` and `answer` hand out.
    answer: Vec<u8>,
    movable: Movable,
}

impl BytesClient {
    pub(crate) fn new(requests: RawOut, replies: RawIn, movable: Movable) -> Self {
        // No other client of the machine has this number: the process and a count within it.
        let id = (u64::from(std::process::id()) << 32) | (NEXT_CLIENT.fetch_add(1, Ordering::Relaxed) & 0xffff_ffff);
        BytesClient {
            requests,
            replies,
            inbox: Inbox::default(),
            buffer: Vec::new(),
            id,
            next: 1,
            answered: 0,
            answer: Vec::new(),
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
        self.requests.remap(&request_topic(topic))?;
        if let Err(e) = self.replies.remap(&reply_topic(topic), None) {
            let _ = self.requests.remap(&request_topic(&old));
            return Err(e);
        }
        if let Err(e) = self.movable.moved(topic) {
            let _ = self.requests.remap(&request_topic(&old));
            let _ = self.replies.remap(&reply_topic(&old), None);
            return Err(e);
        }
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
        self.buffer.extend_from_slice(&header(self.id, seq));
        self.buffer.extend_from_slice(request);
        self.requests.set(&self.buffer)?;
        self.next += 1;
        // Whoever can answer this request is there by now: looking attaches to it, so that
        // its answer is not lost if it leaves before the answer is looked for.
        let _ = self.replies.updated();
        Ok(seq)
    }

    /// The next answer that arrived, with the number of the request it answers. `None`
    /// when there is none yet.
    pub fn take(&mut self) -> Result<Option<(u64, &[u8])>, Error> {
        self.outside();
        loop {
            let name = self.movable.name();
            self.inbox.refill(&mut self.replies, Some(self.id)).map_err(|e| crowded(name, e))?;
            match self.inbox.items.front().copied() {
                None => return Ok(None),
                // Answered already (by another server), or an answer to nothing we asked.
                Some((_, seq, _, _)) if seq <= self.answered || seq >= self.next => {
                    self.inbox.items.pop_front();
                }
                Some((_, seq, start, end)) => {
                    self.inbox.items.pop_front();
                    self.answered = seq;
                    return Ok(Some((seq, &self.inbox.bytes[start..end])));
                }
            }
        }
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
        let name = self.movable.name();
        self.replies.wait(timeout).map_err(|e| crowded(name, e))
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
    // it is kept to be handed out; the others are dropped.
    fn keep_answer_to(&mut self, number: u64) -> Result<bool, Error> {
        let mut kept = std::mem::take(&mut self.answer);
        let mut found = false;
        let taken = loop {
            match self.take() {
                Ok(Some((answered, bytes))) if answered == number => {
                    kept.clear();
                    kept.extend_from_slice(bytes);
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

    /// The next request that was not taken yet, oldest first, with the ticket its answer
    /// has to carry. A request that cannot be decoded is an error, and is not seen again.
    pub fn take(&mut self) -> Result<Option<(S::Request, Ticket)>, Error> {
        let name = self.raw.name().to_string();
        match self.raw.take()? {
            Some((bytes, ticket)) => {
                Ok(Some((S::Request::decode(bytes).map_err(|e| message_error(&name, e))?, ticket)))
            }
            None => Ok(None),
        }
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
        let name = self.raw.name().to_string();
        match self.raw.take()? {
            Some((seq, bytes)) => Ok(Some((seq, S::Response::decode(bytes).map_err(|e| message_error(&name, e))?))),
            None => Ok(None),
        }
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
        let name = self.raw.name().to_string();
        let bytes = self.raw.ask_within(&self.buffer, timeout)?;
        S::Response::decode(bytes).map_err(|e| message_error(&name, e))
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
        let name = self.raw.name().to_string();
        match self.raw.answer()? {
            Some(bytes) => Ok(Some(S::Response::decode(bytes).map_err(|e| message_error(&name, e))?)),
            None => Ok(None),
        }
    }

    /// Sends a request and waits for its answer, for at most `timeout`. `None` if it did
    /// not arrive in time (it may still arrive: [`Client::take`] hands it out then). Not
    /// for a step that must not block.
    pub fn call_wait(&mut self, request: &S::Request, timeout: Duration) -> Result<Option<S::Response>, Error> {
        self.buffer.clear();
        request.encode(&mut self.buffer).map_err(|e| message_error(self.raw.name(), e))?;
        let name = self.raw.name().to_string();
        match self.raw.call_wait(&self.buffer, timeout)? {
            Some(bytes) => S::Response::decode(bytes).map(Some).map_err(|e| message_error(&name, e)),
            None => Ok(None),
        }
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

            fn request_topics(&self, topics: &mut Vec<String>) {
                self.asked_on(topics);
            }

            fn between_cycles(&mut self) {
                self.parts().0.between_cycles();
                // What is asked from outside is done between cycles too: a server that sleeps
                // until it is asked would otherwise never take it (D-161).
                self.outside();
            }

            fn prepare_realtime(&mut self) -> Result<(), Error> {
                let (input, output) = self.parts();
                input.prepare_realtime();
                output.prepare_realtime()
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

            fn request_topics(&self, topics: &mut Vec<String>) {
                self.raw.request_topics(topics);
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

    // The input and the output it is made of: what it is asked, and what it answers.
    fn parts(&mut self) -> (&mut RawIn, &mut RawOut) {
        (&mut self.requests, &mut self.replies)
    }
}

impl BytesClient {
    // The input and the output it is made of: the answers it gets, and what it asks.
    fn parts(&mut self) -> (&mut RawIn, &mut RawOut) {
        (&mut self.replies, &mut self.requests)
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
