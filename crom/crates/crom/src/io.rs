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
use crom_shm::{HistoryReader, HistoryWriter, Reader, Writer, Written};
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
    /// How many messages of the same writer were lost just before this one: overwritten in
    /// its history before this reader got to them (D-171, rule 2). Only a drain of a writer
    /// that keeps a history says it; a latest value skips what is older by its nature.
    pub lost: u64,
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
    // The number of the last message of this writer a decoder refused: never offered again (D-166).
    declined: u64,
    // Messages of its history lost and not said yet with the next one a drain delivers (D-171).
    lost: u64,
    // Its slot is gone and it stays only for what it still holds: counted once as a change.
    left: bool,
    // A slot it moved to (reshape) carries on its history: this one gives nothing more.
    superseded: bool,
    // When the discoverer connected it.
    joined: Instant,
    // In a drain: the next message of its history to hand out (its bytes held by the
    // history), and where its writer was when the drain began.
    head: Option<Event>,
    end: u64,
    // With a history: the messages a drain handed out as its latest value, the history not
    // there yet (its writer sets the slot first, then its history), until its history passes
    // them. Overwritten in the history, they are not counted lost (D-171).
    handed: Handed,
}

// The numbers handed out as the latest value that a history did not pass yet (0: none). More
// than one only when a history overwrote the earlier ones as it was read, drain after drain:
// past HANDED of them the oldest is forgotten, and counted lost if its history overwrote it.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
struct Handed([u64; HANDED]);

const HANDED: usize = 4;

impl Handed {
    fn add(&mut self, seq: u64) {
        // A free place, else that of the oldest.
        let oldest = (0..HANDED).fold(0, |a, b| if self.0[b] < self.0[a] { b } else { a });
        let at = self.0.iter().position(|&h| h == 0).unwrap_or(oldest);
        self.0[at] = seq;
    }

    // How many of the `lost` numbers just before `seq` were handed out; forgets what the
    // history passed with it.
    fn passed(&mut self, seq: u64, lost: u64) -> u64 {
        let first = seq.saturating_sub(lost);
        let among = self.0.iter().filter(|&&h| h != 0 && h >= first && h < seq).count() as u64;
        for h in &mut self.0 {
            if *h <= seq {
                *h = 0;
            }
        }
        among
    }
}

// One message of a drain: when it was published, and whether its bytes are held by the
// history or are the latest value.
#[derive(Debug, Clone, Copy)]
struct Event {
    // Monotonic time of its publication: what writers are merged by (D-166).
    written: u64,
    stamp: i64,
    seq: u64,
    // Messages of its writer lost just before it (D-171).
    lost: u64,
    from_history: bool,
}

// Refusals counted in a drain, said once it ends: how many, and why the last one.
type Refusals = Option<(u64, Refusal)>;

// Messages lost in a drain, and of them those that never reached their writer (D-175).
#[derive(Debug, Default, Clone, Copy)]
struct Lost {
    total: u64,
    upstream: u64,
}

impl Lost {
    fn add(&mut self, total: u64, upstream: u64) {
        self.total += total;
        self.upstream += upstream.min(total);
    }

    fn merge(&mut self, other: Lost) {
        self.add(other.total, other.upstream);
    }
}

#[cfg(test)]
mod handed {
    use super::*;

    // What a history passes is forgotten, what it has not got to is kept; a fifth takes the
    // place of the oldest, which is then counted lost.
    #[test]
    fn the_numbers_handed_out_are_kept_until_their_history_passes_them() {
        let mut handed = Handed::default();
        assert_eq!(handed.passed(5, 3), 0, "none handed out: all lost");
        handed.add(7);
        handed.add(9);
        // 8 comes: 7 was lost before it but handed out; 9 is still to come.
        assert_eq!(handed.passed(8, 1), 1);
        assert_eq!(handed.0.iter().filter(|&&h| h != 0).collect::<Vec<_>>(), [&9]);
        // 9 comes itself: nothing lost, and it is forgotten.
        assert_eq!(handed.passed(9, 0), 0);
        assert_eq!(handed, Handed::default());
        for seq in 11..=15 {
            handed.add(seq);
        }
        let mut kept = handed.0;
        kept.sort_unstable();
        assert_eq!(kept, [12, 13, 14, 15], "the oldest gave its place");
        // 16 comes after five lost: four of them were handed out, 11 is counted.
        assert_eq!(handed.passed(16, 5), 4);
        assert_eq!(handed, Handed::default());
    }
}

impl Source {
    // Moves the head of its history to the next message a drain hands out, past what was
    // handed out or refused, up to where its writer was when the drain began. Nothing is
    // copied: the history holds its bytes. Returns how many were lost meanwhile, and of
    // them how many never reached its writer (D-175).
    fn advance(&mut self, check: Option<u32>, refusals: &mut Refusals) -> Lost {
        self.head = None;
        let Source { history: Some(history), reader, taken, refused, declined, lost, end, head, handed, .. } = self
        else {
            return Lost::default();
        };
        let mut lost_here = Lost::default();
        while let Some(past) = history.next_before(*end) {
            // What it lost just before this one, but for those handed out as the latest value.
            let gap = past.lost - handed.passed(past.seq, past.lost);
            lost_here.add(gap, past.lost_upstream);
            if past.seq <= *taken || past.seq == *declined {
                // Said with the next message of its writer that comes out.
                *lost += gap;
                continue;
            }
            // A damaged header (D-166), or what does not match its check (D-110), is not handed out.
            let why = if reader.header_intact(past.seq, past.written.mono, past.written.meta) {
                match check.map(|t| past.check.verify(t, past.seq, past.stamp, past.bytes)) {
                    None | Some(Verdict::Good) => None,
                    Some(Verdict::Unchecked) => Some(Refusal::Unchecked),
                    Some(Verdict::Wrong) => Some(Refusal::Wrong),
                }
            } else {
                Some(Refusal::Header)
            };
            if let Some(why) = why {
                *lost += gap;
                if past.seq > *refused {
                    *refused = past.seq;
                    reader.note_rejected();
                    *refusals = Some((refusals.map_or(0, |(n, _)| n) + 1, why));
                }
                continue;
            }
            let (written, stamp, seq, lost) = (past.written.mono, past.stamp, past.seq, gap);
            *head = Some(Event { written, stamp, seq, lost, from_history: true });
            break;
        }
        // Counted where the tools see it (D-171).
        reader.note_lost(lost_here.total);
        lost_here
    }

    // What a drain hands out next from this writer: the head of its history, or once that
    // has nothing more, its latest value if no drain handed it out yet (a writer without
    // history, or one that was there before this reader).
    fn next_event(&self) -> Option<Event> {
        self.head.or_else(|| {
            let current = self.reader.current()?;
            let seq = current.seq();
            (seq > self.taken && seq != self.declined).then(|| Event {
                written: current.write_time(),
                stamp: current.stamp(),
                seq,
                lost: 0,
                from_history: false,
            })
        })
    }
}

/// A writer the discoverer connected for an input (D-170): handed over whole.
#[derive(Debug)]
struct Joined {
    writer: String,
    reader: Reader,
    history: Option<HistoryReader>,
    // When it was connected: an input that is not in a real-time cycle waits a moment for its
    // writer to take it.
    at: Instant,
    // Set by the input as it takes it: its number and what was read of it (carried from the
    // slot it moved from, in a reshape), and whether a later one moved on from it.
    carried: Option<(u64, u64, u64, u64, u64)>,
    superseded: bool,
    // Set by the input as it takes it: the writer left before the input ever attached to it.
    unseen: bool,
}

/// What the discoverer hands an input when the writers of its topic change (D-170): the new
/// ones, connected; who is there; and room for the next list of the input and for what it
/// drops, so that taking it allocates nothing. What the input leaves goes back with the place
/// it gives up, and the discoverer releases it.
#[derive(Debug, Default)]
struct Delta {
    joins: Vec<Joined>,
    present: Vec<String>,
    // A writer of another type is there; or connecting one failed.
    clash: bool,
    failure: Option<crom_shm::Error>,
    list: Vec<Source>,
    dropped: Vec<Source>,
}

// How an input in a real-time cycle takes a writer that gives it no help: read in a bounded
// number of tries, said once (D-177); refused where the input asks for wait-free reads.
const NOT_REALTIME: u8 = 0;
const REALTIME_BOUNDED: u8 = 1;
const REALTIME_WAIT_FREE: u8 = 2;

/// The discoverer's side of an input: the writers of its topic, as the directory says.
#[derive(Debug)]
struct InputJob {
    giving: std::sync::Mutex<Giving>,
    // How the input runs: NOT_REALTIME, REALTIME_BOUNDED or REALTIME_WAIT_FREE.
    realtime: std::sync::atomic::AtomicU8,
}

#[derive(Debug)]
struct Giving {
    giver: crom_shm::exchange::Giver<Delta>,
    base: PathBuf,
    topic: String,
    key: String,
    type_hash: TypeHash,
    who: String,
    backlog: bool,
    local: bool,
    started: bool,
    // The writers handed to the input and not released yet; those refused to a real-time
    // input; those it was warned of; and who was there at the last round.
    known: Vec<String>,
    refused: Vec<String>,
    warned: Vec<String>,
    present: Vec<String>,
    clash: bool,
    // Connecting a writer failed at the last round: it is tried again.
    failed: bool,
    // For a real-time input without the daemon: the daemon's beat and the lifelines of the
    // domain, kept open (looked at every LIVENESS_PERIOD without mapping anything again).
    beat: Option<crom_shm::lifeline::WatchView>,
    lines: Vec<((u32, u64), crom_shm::lifeline::Lifeline)>,
}

impl crom_shm::discoverer::Job for InputJob {
    fn run(&self, change: &crom_shm::discoverer::Change<'_>) -> Option<Duration> {
        let mut giving = self.giving.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        let realtime = self.realtime.load(Ordering::SeqCst);
        let mut again = None;
        // A writer of another type, or one that could not be connected, is looked at again.
        if change.slots() || (change.due() && (giving.clash || giving.failed)) {
            again = match change.listing() {
                Ok(listing) => giving.round(&listing, realtime),
                Err(_) => Some(ATTACH_PERIOD),
            };
        }
        // A real-time input never looks at /proc (it may block on a process being torn
        // down): without the daemon, the discoverer looks for it, and marks who died in its
        // lifeline, which the input reads without a system call (D-170).
        if realtime != NOT_REALTIME && !giving.known.is_empty() && !giving.daemon_watches() {
            giving.mark_the_dead();
            again = Some(again.map_or(LIVENESS_PERIOD, |a: Duration| a.min(LIVENESS_PERIOD)));
        }
        again
    }
}

impl Giving {
    // Whether the daemon of the domain beats: it marks who dies, at once.
    fn daemon_watches(&mut self) -> bool {
        if self.beat.is_none() {
            self.beat = crom_shm::lifeline::WatchView::open(&self.base);
        }
        self.beat.as_ref().is_some_and(crom_shm::lifeline::WatchView::fresh)
    }

    // Looks at /proc for every process with a lifeline in the domain: who is found dead is
    // marked for everybody (what the daemon does). Lifelines are opened once each.
    fn mark_the_dead(&mut self) {
        let listed = crom_shm::lifeline::listed(&self.base);
        // Marking a death takes its file away: a line no longer listed is dropped.
        self.lines.retain(|(id, _)| listed.contains(id));
        for id in listed {
            if !self.lines.iter().any(|(known, _)| *known == id) {
                if let Some(line) = crom_shm::lifeline::Lifeline::open(&self.base, id.0, id.1) {
                    self.lines.push((id, line));
                }
            }
        }
        for (_, line) in &self.lines {
            let _ = line.check();
        }
    }

    // Says something about the writers of the input on the console, as its component.
    fn say(&self, text: &str) {
        let stamp = now_ns();
        crate::report::say(crate::log::Level::Warn, stamp, &self.who, text);
    }

    // One round: releases what the input left, connects the writers that came, and hands
    // them over with who is there. Asks to be run again while a writer of another type stays.
    fn round(&mut self, listing: &crom_shm::discoverer::Listing, realtime: u8) -> Option<Duration> {
        let present = listing.get(&self.key).cloned().unwrap_or_default();
        let untaken = self.giver.take_back();
        // What the input dropped is released here, never on its thread.
        let released: Vec<String> = self.giver.with(|left| {
            if untaken {
                return Vec::new();
            }
            left.joins.clear();
            left.list = Vec::new();
            left.dropped.drain(..).map(|s| s.writer.clone()).collect()
        });
        self.known.retain(|w| !released.contains(w));
        self.refused.retain(|w| present.contains(w));
        self.warned.retain(|w| present.contains(w));
        let (mut joins, mut clash, mut failure) = (Vec::new(), false, None);
        for writer in &present {
            if self.known.contains(writer) || self.refused.contains(writer) {
                continue;
            }
            if self.local && crom_core::endpoint::is_gateway(writer) {
                continue;
            }
            let slot = match crom_shm::slot_name(&self.topic, writer) {
                Ok(slot) => slot,
                Err(e) => {
                    failure.get_or_insert(e);
                    continue;
                }
            };
            match Reader::register(&self.base, &slot, &self.type_hash.0) {
                // What a writer that died left behind is not shown to a reader that arrives
                // later, as if the writer had left in order. Whoever was reading it keeps it.
                Ok(reader) if !reader.writer_alive() => {}
                Ok(reader) => {
                    // Without help a real-time read is bounded, not wait-free (D-177, MEM-01).
                    if realtime != NOT_REALTIME && !reader.helped() {
                        let required = realtime == REALTIME_WAIT_FREE;
                        if required || !self.warned.contains(writer) {
                            self.say(&unhelped(&self.topic, writer, required));
                        }
                        if required {
                            self.refused.push(writer.clone());
                            continue;
                        }
                        self.warned.push(writer.clone());
                    }
                    // What the writer still keeps of its past is ours to read, oldest first;
                    // what it published before, and keeps no more, is not our loss (D-171).
                    let before = reader.latest_seq();
                    let mut history = crom_shm::history_path(&self.base, &slot)
                        .ok()
                        .and_then(|path| HistoryReader::open(&path, true).ok().flatten());
                    if let Some(history) = &mut history {
                        history.expect_after(before);
                    }
                    // A writer that appears while we are here: all it writes is for us. One
                    // that was there before us: only its latest value, like any topic,
                    // unless this reader asked for the past too.
                    if !self.started && !self.backlog {
                        if let Some(history) = &mut history {
                            history.read(|_| {});
                        }
                    }
                    self.known.push(writer.clone());
                    joins.push(Joined {
                        writer: writer.clone(),
                        reader,
                        history,
                        at: Instant::now(),
                        carried: None,
                        superseded: false,
                        unseen: false,
                    });
                }
                // Gone between the listing and now; or the sealed memory of a writer that died
                // (D-113), whose link is all that is left: removed, as any leftover.
                Err(crom_shm::Error::NotFound) => {
                    let _ = crom_shm::remove_stale(&self.base, &slot);
                }
                Err(crom_shm::Error::TypeMismatch) => {
                    // What a dead writer of another type left behind is not a clash.
                    if !matches!(crom_shm::remove_stale(&self.base, &slot), Ok(true)) {
                        clash = true;
                    }
                }
                Err(e) => {
                    failure.get_or_insert(e);
                }
            }
        }
        let changed = untaken
            || !self.started
            || !joins.is_empty()
            || present != self.present
            || clash != self.clash
            || failure.is_some();
        self.started = true;
        self.clash = clash;
        self.failed = failure.is_some();
        self.present.clone_from(&present);
        if changed {
            // Room for all it holds or will: what was handed and not released.
            let room = self.known.len();
            self.giver.with(|next| {
                next.joins.extend(joins);
                next.present = present;
                next.clash = clash;
                if failure.is_some() {
                    next.failure = failure;
                }
                next.list = Vec::with_capacity(room);
                next.dropped = Vec::with_capacity(room);
            });
            self.giver.give();
        }
        // A writer of another type, or a failure, is looked at again in a while.
        (clash || self.failed).then_some(ATTACH_PERIOD)
    }
}

// What is said of a writer that gives no help to a real-time input (D-170, MEM-01).
fn unhelped(topic: &str, writer: &str, wait_free: bool) -> String {
    let fate = if wait_free {
        "the input asks for wait-free reads, so it is not read".to_string()
    } else {
        format!(
            "a read tries at most {} times and is busy (counted) if overtaken every time",
            crate::BOUNDED_READ_ATTEMPTS
        )
    };
    format!(
        "the real-time input of {topic} reads writer {writer}, which gives it no help (not fixed, or more \
         readers than it helps): {fate}; declare the output fixed (Options::fixed)"
    )
}

// How long an input waits for its first writers when it connects (D-170).
const FIRST_LOOK: Duration = Duration::from_secs(2);
// How long an input outside real time waits for the discoverer to catch up with a change.
const CATCH_UP: Duration = Duration::from_secs(1);
// How long making an output, or dropping a component, waits for the discoverer to be done.
pub(crate) const SETTLE: Duration = Duration::from_secs(1);

/// The writers of one topic, merged: every writer has its own slot (see `crom_shm::slot_name`).
#[derive(Debug)]
struct Sources {
    topic: String,
    ros_type: String,
    // The discoverer prepares its writers (D-170): its job, the domain it is in, and what it
    // takes from it.
    job: Arc<InputJob>,
    domain: Arc<crom_shm::discoverer::Domain>,
    taker: crom_shm::exchange::Taker<Delta>,
    // Who was there at the last delta taken; whether a writer of another type is; a failure
    // of the discoverer not told yet; the counter of slots an input outside real time gave
    // up waiting on (a discoverer that does not answer is not waited for again).
    present: Vec<String>,
    clash: bool,
    failure: Option<crom_shm::Error>,
    gave_up: Option<u32>,
    // Writers connected that their writer may not have taken yet: looked at by the next read.
    joining: bool,
    list: Vec<Source>,
    next_key: u64,
    // Counts the changes of `list`: a writer that came or went (D-171: a server follows its clients).
    changes: u64,
    // Writer whose sample was handed out last (it stays pinned).
    current: Option<usize>,
    // (publication time, index) of the sources with something new; reused between calls.
    fresh: Vec<(u64, usize)>,
    // How many writers were alive, and when that was found out; `None` after a change.
    alive: std::cell::Cell<Option<(Instant, usize)>>,
    // The beat of the daemon that watches the writers (D-47): while it is fresh, the
    // lifelines say who died, without looking at /proc.
    watch: std::cell::RefCell<Option<crom_shm::lifeline::WatchView>>,
    // Where the daemon's beat is: looked for again without reserving anything.
    watch_path: PathBuf,
    // Read by a real-time cycle: what the discoverer prepared is taken between cycles, never
    // inside one (D-85, point 7).
    deferred: bool,
    // The faults of its domain, if this process accepts them (D-106): a delay holds each
    // message back until it is that old, and the one held back is remembered.
    delay: Option<(Arc<crate::faults::DomainFaults>, Clock)>,
    withheld: Option<usize>,
    // With integrity (D-110): what the topic is in the checks, and what was refused.
    check: Option<u32>,
    refused: crate::integrity::Refused,
    // Real-time reads overtaken at every try (D-177).
    busy: u64,
    // Whether what is lost is said by its owner, which knows what the numbers of its writers
    // stand for (the reply topic of a client, D-171), and what the drains lost since it last
    // asked.
    owner_says_lost: bool,
    drained_lost: Lost,
}

impl Sources {
    // The writers of `topic`, read as `record` says (its type, durability, locality and
    // integrity); what is refused is told by `teller`. Given to the discoverer of the
    // process, whose first look it waits for: a type clash is a programming error worth
    // reporting at connect time.
    fn open(base: &Path, topic: &str, record: &EndpointRecord, teller: (Teller, Option<Clock>)) -> Result<Self, Error> {
        let type_hash = record.type_hash;
        let who = crom_core::names::node_fqn(&record.namespace, &record.node).unwrap_or_else(|_| record.node.clone());
        let (giver, taker) = crom_shm::exchange::exchange(Delta::default);
        let job = Arc::new(InputJob {
            giving: std::sync::Mutex::new(Giving {
                giver,
                base: base.to_path_buf(),
                topic: topic.to_string(),
                key: crom_shm::topic_key(topic).map_err(Error::Shm)?,
                type_hash,
                who: who.clone(),
                backlog: record.transient_local,
                local: record.local,
                started: false,
                known: Vec::new(),
                refused: Vec::new(),
                warned: Vec::new(),
                present: Vec::new(),
                clash: false,
                failed: false,
                beat: None,
                lines: Vec::new(),
            }),
            realtime: std::sync::atomic::AtomicU8::new(NOT_REALTIME),
        });
        let given: Arc<dyn crom_shm::discoverer::Job> = job.clone();
        let domain = crom_shm::discoverer::join(base, &given).map_err(Error::Shm)?;
        let mut sources = Sources {
            topic: topic.to_string(),
            ros_type: record.ros_type.clone(),
            job,
            domain,
            taker,
            present: Vec::new(),
            clash: false,
            failure: None,
            gave_up: None,
            joining: false,
            list: Vec::new(),
            next_key: 0,
            changes: 0,
            current: None,
            fresh: Vec::new(),
            alive: std::cell::Cell::new(None),
            // Found when connecting, not in a cycle; looked for again off the data path.
            watch: std::cell::RefCell::new(crom_shm::lifeline::WatchView::open(base)),
            watch_path: crom_shm::lifeline::WatchView::path(base),
            deferred: false,
            delay: None,
            withheld: None,
            check: record.integrity.then(|| crate::integrity::topic_id(topic, &type_hash.0)),
            refused: crate::integrity::Refused::new(teller.0, teller.1, who, topic),
            busy: 0,
            owner_says_lost: false,
            drained_lost: Lost::default(),
        };
        let start = Instant::now();
        loop {
            let rounds = crom_shm::discoverer::rounds().rung();
            if sources.take_prepared() {
                break;
            }
            let left = FIRST_LOOK.saturating_sub(start.elapsed());
            if left.is_zero() {
                break;
            }
            sleep_on_rounds(rounds, left);
        }
        sources.wait_taken(start + FIRST_LOOK);
        sources.status()?;
        Ok(sources)
    }

    // A clash, or a failure of the discoverer not told yet, as the error of a reading.
    fn status(&mut self) -> Result<(), Error> {
        if let Some(e) = self.failure.take() {
            return Err(shm_error(&self.topic, &self.ros_type, e));
        }
        if self.clash {
            return Err(Error::TypeMismatch { topic: self.topic.clone(), requested: self.ros_type.clone() });
        }
        Ok(())
    }

    // Takes what the discoverer prepared, if it prepared something: a swap, no system call,
    // nothing allocated (D-170). Whether it took something.
    fn take_prepared(&mut self) -> bool {
        let Sources { taker, list, present, clash, failure, next_key, changes, current, withheld, joining, .. } = self;
        let taken = taker.take(|left, delta| {
            // The slot a known writer moved to (reshape): its history carries what the one
            // before kept, read from where that one was left; the one before gives nothing
            // more. Found among what it had, before what left is dropped.
            // Several moves in one delta chain from one to the next.
            for i in 0..delta.joins.len() {
                let (done, rest) = delta.joins.split_at_mut(i);
                let joined = &mut rest[0];
                let mut carried = None;
                if joined.history.is_some() {
                    let same = |w: &str| lineage(w) == lineage(&joined.writer);
                    // The last of its lineage before it: never one superseded already, since what
                    // superseded it comes after it, and is found first.
                    if let Some(j) = done.iter_mut().rev().find(|j| j.history.is_some() && same(&j.writer)) {
                        j.superseded = true;
                        carried = j.carried.map(|(key, taken, good, refused, declined)| {
                            j.carried = Some((key, u64::MAX, good, refused, declined));
                            (key, taken, good, refused, declined)
                        });
                    } else if let Some(s) =
                        list.iter_mut().find(|s| s.history.is_some() && !s.superseded && same(&s.writer))
                    {
                        s.superseded = true;
                        let taken = std::mem::replace(&mut s.taken, u64::MAX);
                        carried = Some((s.key, taken, s.good, s.refused, s.declined));
                    }
                }
                joined.carried = Some(carried.unwrap_or_else(|| {
                    *next_key += 1;
                    (*next_key - 1, 0, 0, 0, 0)
                }));
            }
            // A reader attaches to a writer when it looks (5.6): a writer that left before this
            // look, none of whose slots it took at a look before nor is alive, is never seen,
            // whether the discoverer connected it while it lived or came after it left.
            for i in 0..delta.joins.len() {
                let (writer, gone) = (&delta.joins[i].writer, delta.joins[i].reader.writer_known_gone());
                let same = |w: &str| lineage(w) == lineage(writer);
                let unseen = gone
                    && !list.iter().any(|s| same(&s.writer))
                    && !delta.joins.iter().any(|j| same(&j.writer) && !j.reader.writer_known_gone());
                delta.joins[i].unseen = unseen;
            }
            let (old_current, old_withheld) = (current.take(), withheld.take());
            let mut next = std::mem::take(&mut delta.list);
            // Who stays: a writer still there, or one that left but still holds what the
            // caller has, or has not read yet.
            for (index, mut source) in list.drain(..).enumerate() {
                let there = delta.present.contains(&source.writer);
                if there || source.reader.updated() || old_current == Some(index) {
                    if !there && !source.left {
                        source.left = true;
                        *changes += 1;
                    }
                    if old_current == Some(index) {
                        *current = Some(next.len());
                    }
                    if old_withheld == Some(index) {
                        *withheld = Some(next.len());
                    }
                    next.push(source);
                } else {
                    *changes += 1;
                    delta.dropped.push(source);
                }
            }
            *joining |= !delta.joins.is_empty();
            for joined in delta.joins.drain(..) {
                let Joined { writer, reader, mut history, at, carried, superseded, unseen } = joined;
                let (key, taken, good, refused, declined) = carried.unwrap_or((0, 0, 0, 0, 0));
                // The slot a known writer moved to: what this input read of the one before is
                // no loss here, whatever the new slot kept of it.
                if let (Some(history), true) = (&mut history, taken > 0 && taken != u64::MAX) {
                    history.continue_after(taken);
                }
                let source = Source {
                    writer,
                    key,
                    reader,
                    history,
                    taken,
                    good,
                    refused,
                    declined,
                    lost: 0,
                    left: false,
                    superseded,
                    joined: at,
                    head: None,
                    end: 0,
                    handed: Handed::default(),
                };
                if unseen {
                    delta.dropped.push(source);
                    continue;
                }
                next.push(source);
                *changes += 1;
            }
            // The old list goes back with the place left, with what was dropped.
            std::mem::swap(list, &mut next);
            std::mem::swap(&mut left.list, &mut next);
            std::mem::swap(&mut left.dropped, &mut delta.dropped);
            std::mem::swap(present, &mut delta.present);
            *clash = delta.clash;
            if let Some(e) = delta.failure.take() {
                *failure = Some(e);
            }
        });
        if taken.is_some() {
            // The writers may have changed: what was known about them is forgotten.
            self.alive.set(None);
            // Room for one sample of each, made here and not when they all have news at once.
            if self.fresh.capacity() < self.list.len() {
                self.fresh.reserve(self.list.len() - self.fresh.len());
            }
        }
        taken.is_some()
    }

    // Waits, until `deadline`, for the writers connected a moment ago to be taken by theirs.
    fn wait_taken(&self, deadline: Instant) {
        for source in &self.list {
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return;
            }
            if !source.reader.taken() {
                source.reader.wait_taken(left);
            }
        }
    }

    // Brings the list in line with what the discoverer prepared. Inside the step of a
    // real-time cycle what is there is read; what came is taken between cycles, the last time
    // as the next cycle takes its picture. Outside real time, a change of the domain is waited
    // for until the discoverer has seen it: one way for both (D-170).
    fn refresh(&mut self) -> Result<(), Error> {
        if self.deferred && crate::run::in_step() {
            return self.status();
        }
        self.take_prepared();
        if !self.deferred && !crate::run::in_realtime_step() {
            self.catch_up();
        }
        self.status()
    }

    // Outside real time: what the domain says now is what is read, once the discoverer has
    // seen it and the writers it connected took this reader, whether the discoverer caught up
    // before this read or during it. One load each when nothing changed.
    fn catch_up(&mut self) {
        let now = self.domain.epoch().value();
        let start = Instant::now();
        // Caught up, and what that round gave already taken: the discoverer gives before it
        // says it caught up, so a round that ended since the take above left it waiting.
        if !(self.domain.caught_up(now) && !self.taker.waiting()) && self.gave_up != Some(now) {
            // Caught up first, then taken: what the round gave is there by then.
            loop {
                let rounds = crom_shm::discoverer::rounds().rung();
                if self.domain.caught_up(now) {
                    break;
                }
                let left = CATCH_UP.saturating_sub(start.elapsed());
                if left.is_zero() {
                    self.gave_up = Some(now);
                    self.take_prepared();
                    return;
                }
                sleep_on_rounds(rounds, left);
            }
            self.take_prepared();
        }
        if !self.joining {
            return;
        }
        // What it connected a moment ago is read once its writer took it; one that does not
        // take it within `Reader::TAKEN_WITHIN` of joining is not waited for again.
        let fresh =
            |s: &Source| !s.reader.taken() && Instant::now().saturating_duration_since(s.joined) < Reader::TAKEN_WITHIN;
        if self.list.iter().any(fresh) {
            self.wait_taken(start + CATCH_UP);
        }
        self.joining = self.list.iter().any(fresh);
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
            // A real-time input reads in a bounded number of tries (D-177).
            let read = if self.deferred { source.reader.try_get_bounded() } else { source.reader.try_get() };
            let (written, seq, intact, verdict) = match read {
                Ok(Some(sample)) => {
                    let verdict = self
                        .check
                        .map(|topic| sample.check().verify(topic, sample.seq(), sample.stamp(), sample.bytes()));
                    (sample.write_time(), sample.seq(), sample.intact(), verdict)
                }
                Ok(None) => continue,
                // Overtaken at every try: as a sample that did not come, counted (D-177).
                Err(crom_shm::Error::Busy) => {
                    self.busy += 1;
                    continue;
                }
                Err(e) => return Err(Error::Shm(e)),
            };
            // A header that does not match its local check cannot say how long it lives (D-166).
            let verdict = if intact { verdict } else { Some(Verdict::Wrong) };
            if let Some(verdict) = verdict {
                let why = match verdict {
                    _ if !intact => Some(Refusal::Header),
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
        expiry_of(source.reader.valid_for(), source.reader.current()?.write_time())
    }

    fn sample(&self, index: usize) -> Option<(&[u8], SampleInfo)> {
        let source = self.list.get(index)?;
        let sample = source.reader.current()?;
        Some((
            sample.bytes(),
            SampleInfo {
                seq: sample.seq(),
                stamp: Time::from_nanoseconds(sample.stamp()),
                writer: source.key,
                lost: 0,
            },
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

    /// Calls `f` with what no drain handed out yet: every message of the writers that keep a
    /// history, and the latest value of the others (what `get` read too). The messages of one
    /// writer come in sequence order and writers are merged by the monotonic time of
    /// publication (D-166); what is past its writer's `valid_for` is not handed out. `f` gets
    /// the bytes, information and expiry of each and accepts it, or refuses it with an error
    /// (counted; the others still come). What a history lost is counted, and said by the
    /// information of the next message of its writer that is accepted (D-171). Returns how
    /// many were accepted, or the first error.
    fn take_each(
        &mut self,
        mut f: impl FnMut(&[u8], SampleInfo, Option<u64>) -> Result<(), Error>,
    ) -> Result<usize, Error> {
        // The latest values are taken too, so that they do not count as news afterwards.
        self.collect(true)?;
        let check = self.check;
        let (mut refusals, mut lost_now) = (None, Lost::default());
        for source in &mut self.list {
            source.end = source.history.as_ref().map_or(0, HistoryReader::end);
            lost_now.merge(source.advance(check, &mut refusals));
        }
        // Each writer in sequence order (its write times never go back), writers merged by
        // when they wrote: a total order, whatever the stamps say (D-166). A merge of the
        // heads: nothing copied, sorted or reserved, however much came.
        let now = crom_shm::monotonic_now_ns();
        let (mut first_error, mut accepted) = (None, 0);
        loop {
            let mut next: Option<(usize, Event)> = None;
            for (index, source) in self.list.iter().enumerate() {
                if let Some(e) = source.next_event() {
                    if next.map_or(true, |(i, n)| (e.written, index, e.seq) < (n.written, i, n.seq)) {
                        next = Some((index, e));
                    }
                }
            }
            let Some((index, event)) = next else { break };
            let source = &mut self.list[index];
            source.taken = source.taken.max(event.seq);
            // What was lost before it, and before the ones of its writer that did not come out.
            let lost = event.lost + std::mem::take(&mut source.lost);
            // Expired: not data any more (D-166); it counts as taken.
            let expires = expiry_of(source.reader.valid_for(), event.written);
            let bytes = match (&source.history, event.from_history) {
                _ if expires.is_some_and(|at| now > at) => None,
                (Some(history), true) => Some(history.held()),
                _ => source.reader.current().map(|sample| sample.bytes()),
            };
            let result = bytes.map(|bytes| {
                let info =
                    SampleInfo { seq: event.seq, stamp: Time::from_nanoseconds(event.stamp), writer: source.key, lost };
                f(bytes, info, expires)
            });
            if event.from_history {
                lost_now.merge(self.list[index].advance(check, &mut refusals));
            } else if self.list[index].history.is_some() {
                self.list[index].handed.add(event.seq);
            }
            match result {
                None => self.list[index].lost = lost,
                Some(Ok(())) => {
                    self.current = Some(index);
                    accepted += 1;
                }
                // A bad sample does not hide the others; it counts as taken. What was lost
                // before it is said by the next one of its writer.
                Some(Err(e)) => {
                    self.current = Some(index);
                    let source = &mut self.list[index];
                    source.lost = lost;
                    if matches!(e, Error::Message { .. }) {
                        source.declined = event.seq;
                        source.reader.note_rejected();
                        self.refused.note(Refusal::Malformed);
                    }
                    first_error.get_or_insert(e);
                }
            }
        }
        if let Some((n, why)) = refusals {
            for _ in 0..n {
                self.refused.note(why);
            }
        }
        if self.owner_says_lost {
            self.drained_lost.merge(lost_now);
        } else {
            self.refused.note_lost(lost_now.total, lost_now.upstream);
        }
        match first_error {
            Some(e) => Err(e),
            None => Ok(accepted),
        }
    }

    /// The newest sample the topic holds, taken before or not; never one refused (D-166).
    fn latest(&mut self) -> Result<Option<(&[u8], SampleInfo)>, Error> {
        self.collect(false)?;
        let not_refused = |index: usize| {
            let source = &self.list[index];
            source.reader.current().is_some_and(|s| s.seq() != source.declined)
        };
        let Some(index) = self.fresh.iter().rev().map(|&(_, index)| index).find(|&i| not_refused(i)) else {
            return Ok(None);
        };
        self.current = Some(index);
        Ok(self.sample(index))
    }

    /// Counts the sample of writer `key` numbered `seq` as refused by whoever decoded it, and
    /// never offers it again (D-166).
    fn refuse(&mut self, key: u64, seq: u64) {
        if let Some(index) = self.holding(key, seq) {
            let source = &mut self.list[index];
            source.declined = seq;
            source.reader.note_rejected();
        }
        self.refused.note(Refusal::Malformed);
    }

    /// The pinned bytes of the sample of writer `key` numbered `seq`, if it is still pinned.
    fn pinned(&self, key: u64, seq: u64) -> Option<&[u8]> {
        self.list[self.holding(key, seq)?].reader.current().map(|sample| sample.bytes())
    }

    // The source that has pinned the sample of writer `key` numbered `seq`. A writer that grew
    // is one key in two slots for a while (D-165): its numbers go on, so only one holds `seq`.
    fn holding(&self, key: u64, seq: u64) -> Option<usize> {
        self.list.iter().position(|s| s.key == key && s.reader.current().is_some_and(|c| c.seq() == seq))
    }

    /// Blocks until a newer sample is available, for at most `timeout`; with `writers`, also
    /// until a writer comes or goes.
    fn wait(&mut self, timeout: Duration, writers: bool) -> Result<bool, Error> {
        let deadline = Instant::now().checked_add(timeout);
        let changes = self.changes;
        loop {
            // Loaded before looking: a round of the discoverer after the look wakes it.
            let rounds = crom_shm::discoverer::rounds().rung();
            if self.updated()? || (writers && self.changes != changes) {
                return Ok(true);
            }
            let left = deadline.map_or(Duration::MAX, |d| d.saturating_duration_since(Instant::now()));
            // Asked to stop (SIGINT, SIGTERM, crom::shutdown): every wait of CROM wakes, with
            // nothing new (D-163: the bindings waited in slices to see it).
            if left.is_zero() || crom_shm::shutdown::requested() {
                return Ok(false);
            }
            // Whether its writers live: at most every LIVENESS_PERIOD, and not at all while the
            // daemon watches them; never per message (the data path, D-131).
            self.check_writers();
            // Sleeps in the kernel until any writer publishes or the discoverer prepared
            // something (a writer came or went, D-170); in slices. The slot of a writer that was
            // killed never rings: waiting on it changes nothing.
            let bells = [(crom_shm::discoverer::rounds(), rounds)];
            Reader::wait_any_or(&self.list, None, None, &bells, left.min(ORPHAN_CHECK).min(STOP_LOOK))
                .map_err(Error::Shm)?;
        }
    }

    fn has_writer(&self) -> bool {
        self.writers() > 0
    }

    // No system call while the daemon watches the writers, inside a step, or for a real-time
    // input (the discoverer looks for it, D-170): what is known is enough. Otherwise, a look
    // at /proc when what is known is older than `LIVENESS_PERIOD`.
    fn writers(&self) -> usize {
        if self.watched() || crate::run::in_step() || self.deferred {
            return self.list.iter().filter(|s| !s.reader.writer_known_gone()).count();
        }
        self.look()
    }

    // Between cycles: the look at /proc a step does not make, unless the daemon or the
    // discoverer (for a real-time input) makes it.
    fn check_writers(&self) {
        if !self.deferred && !self.watched() {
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

// Sleeps until the discoverer ends a round after the count `seen`, at most `timeout`.
fn sleep_on_rounds(seen: u32, timeout: Duration) {
    let bells = [(crom_shm::discoverer::rounds(), seen)];
    let none: [Reader; 0] = [];
    let _ = Reader::wait_any_or(&none, None, None, &bells, timeout.min(STOP_LOOK));
}

// When a message published at `written` stops being good, if its writer said (Aud-8).
fn expiry_of(valid_for: Option<Duration>, written: u64) -> Option<u64> {
    valid_for.map(|v| written.saturating_add(u64::try_from(v.as_nanos()).unwrap_or(u64::MAX)))
}

/// What an input is to the cycle of a component: see [`crate::Component::run`].
#[derive(Debug, Default, Clone, Copy)]
struct Snapshot {
    // The freshness contract: the value must exist and be at most this old.
    max_age: Option<Duration>,
    // Inside a cycle the input shows what it held when the cycle began.
    frozen: bool,
    // Whether the cycle began by accepting a sample not seen before.
    fresh: bool,
    // Whether, when the cycle began, its value was past what its writer said it is good
    // for (Aud-8): none for the whole step.
    expired: bool,
    // Whether what the cycle accepted was refused afterwards by whoever decodes it (a
    // binding, D-166): none for the rest of the step.
    refused: bool,
}

impl Snapshot {
    fn begin(&mut self, fresh: bool, expired: bool) {
        self.frozen = true;
        self.fresh = fresh;
        self.expired = expired;
        self.refused = false;
    }

    // Whether the value may be used now: as when the cycle began inside one.
    fn unusable(&self, raw: &RawIn) -> bool {
        if self.frozen {
            self.expired || self.refused
        } else {
            raw.expired()
        }
    }

    // A move of the port forgets what the cycle had.
    fn forget(&mut self) {
        self.fresh = false;
    }
}

/// What an input accepted last (D-166): the information of one sample, when it stops being
/// good and the epoch of the clock it was accepted in, replaced together or not at all.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Accepted {
    info: SampleInfo,
    // Monotonic time of this machine after which it is no longer good (Aud-8).
    expires_at: Option<u64>,
    epoch: u32,
}

/// A sample taken and neither accepted nor refused yet (D-166): nothing the port holds
/// changed, but the sample is consumed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use]
pub(crate) struct Candidate(Accepted);

/// Which sample a reading takes as its candidate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Which {
    // The newest one not taken yet.
    New,
    // The newest one the topic holds, taken or not (a view).
    Newest,
}

/// How far ahead of the clock a stamp may be and still have an age: the uncertainty of the
/// clock (D-27). Zero: every writer of this machine stamps with the clock of the domain, and
/// the gateway stamps what comes from outside at most at its arrival (D-28).
const CLOCK_UNCERTAINTY_NS: i64 = 0;

/// Whether an age, by the clock, can be told: none for a stamp ahead (D-166).
enum Age {
    // How old.
    Of(Duration),
    // Stamped ahead of the clock by more than its uncertainty: InvalidTime.
    Ahead,
    // Accepted before the clock of the domain started again: stale until a new sample.
    Before,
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
    // What it accepted last (D-166), with when it stops being good as its writer said (Aud-8).
    // Kept here, not asked of the slot: a writer that stops or dies may take its slot with
    // it, and its last message must still expire.
    accepted: Option<Accepted>,
    // Bumped whenever what it is bound to changes (its own remap, one from outside): who keeps
    // a decoded copy drops it when this moves (D-166).
    generation: u64,
    // The topic it reads now, for a trigger on its data in another thread (D-162).
    now: Arc<crate::trigger::TopicNow>,
    // In a real-time cycle, it reads only writers that help it (`Options::wait_free`, D-177).
    wait_free: bool,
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
            accepted: None,
            generation: 0,
            now: Arc::new(crate::trigger::TopicNow::new(record_topic)),
            wait_free: false,
        })
    }

    /// In a real-time cycle, read only writers that help it (`Options::wait_free`, D-177).
    pub(crate) fn ask_wait_free(&mut self, wait_free: bool) {
        self.wait_free = wait_free;
        if wait_free && crate::describe::requested() {
            if let Ok(node) = crom_core::names::node_fqn(&self.record.namespace, &self.record.node) {
                crate::describe::wait_free(&node, &self.record.topic);
            }
        }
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
        let mut candidate = self.sources_of(&topic)?;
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
    fn sources_of(&self, topic: &str) -> Result<Sources, Error> {
        Sources::open(&self.base, topic, &self.record, (self.teller.clone(), Some(self.clock.clone())))
    }

    fn switch(&mut self, topic: String, mut candidate: Sources) -> Result<(), Error> {
        // Read as the old topic was: in real time, bounded or wait-free; its count goes on.
        let realtime = self.sources.job.realtime.load(Ordering::SeqCst);
        if realtime != NOT_REALTIME {
            candidate.read_in_realtime(realtime)?;
        }
        candidate.deferred = self.sources.deferred;
        candidate.busy = self.sources.busy;
        candidate.owner_says_lost = self.sources.owner_says_lost;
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
        // What the old topic gave says nothing of the new one (D-166).
        self.accepted = None;
        self.generation += 1;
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
                    let result = self.sources_of(&topic).and_then(|c| self.switch(topic, c));
                    (taken, result)
                }
                (Ok(topic), Some(wait)) => match self.sources_of(&topic) {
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

    /// The candidate of a reading (D-166): its bytes, borrowed from shared memory, and what
    /// accepting it makes the value. `None` if there is nothing to take.
    fn candidate(&mut self, which: Which) -> Result<Option<(&[u8], Candidate)>, Error> {
        let found = match which {
            Which::New => self.sources.take()?,
            Which::Newest => self.sources.latest()?,
        };
        let Some(info) = found.map(|(_, info)| info) else { return Ok(None) };
        let Some(index) = self.sources.current else { return Ok(None) };
        let expires_at = self.sources.expiry(index);
        let epoch = self.clock.state().epoch;
        let Some((bytes, _)) = self.sources.sample(index) else { return Ok(None) };
        Ok(Some((bytes, Candidate(Accepted { info, expires_at, epoch }))))
    }

    /// Makes the candidate the value: information, expiry and epoch together.
    fn accept(&mut self, candidate: Candidate) {
        let accepted = candidate.0;
        // The one it holds, read again (a view): nothing changes, not even its epoch.
        if self.accepted.is_some_and(|had| had.info == accepted.info) {
            return;
        }
        // Stamped ahead of the clock: kept, but not fresh, and counted (D-166).
        if self.clock.now().nanoseconds().saturating_add(CLOCK_UNCERTAINTY_NS) < accepted.info.stamp.nanoseconds() {
            self.sources.refused.note_ahead();
        }
        self.accepted = Some(accepted);
    }

    /// Refuses the candidate: the port keeps what it held, the refusal is counted, and the
    /// sample is not offered again.
    fn refuse(&mut self, candidate: Candidate) {
        self.sources.refuse(candidate.0.info.writer, candidate.0.info.seq);
    }

    /// What it accepted last.
    pub(crate) fn accepted(&self) -> Option<Accepted> {
        self.accepted
    }

    /// Puts back what it had accepted before a candidate a binding refused (D-166).
    fn restore(&mut self, before: Option<Accepted>, refused: Accepted) {
        self.sources.refuse(refused.info.writer, refused.info.seq);
        self.accepted = before;
    }

    /// Information of what it accepted last.
    pub(crate) fn info(&self) -> Option<SampleInfo> {
        self.accepted.map(|a| a.info)
    }

    /// See the field: bumped when what it is bound to changes.
    pub(crate) fn generation(&self) -> u64 {
        self.generation
    }

    /// The bytes of what it accepted last, if they are still pinned in shared memory.
    pub(crate) fn held(&self) -> Option<(&[u8], SampleInfo)> {
        let info = self.accepted?.info;
        Some((self.sources.pinned(info.writer, info.seq)?, info))
    }

    /// Whether what it accepted last is past what its writer said it is good for
    /// (Aud-8). No system call.
    pub(crate) fn expired(&self) -> bool {
        self.accepted.and_then(|a| a.expires_at).is_some_and(|at| crom_shm::monotonic_now_ns() > at)
    }

    // How old what it accepted is at `now`, if that can be told (D-166).
    fn age_at(&self, now: Time) -> Option<Age> {
        let accepted = self.accepted?;
        if accepted.epoch != self.clock.state().epoch {
            return Some(Age::Before);
        }
        let ahead = accepted.info.stamp.nanoseconds().saturating_sub(now.nanoseconds());
        Some(match ahead {
            ahead if ahead > CLOCK_UNCERTAINTY_NS => Age::Ahead,
            ahead => Age::Of(Duration::from_nanos(u64::try_from(ahead.saturating_neg()).unwrap_or(0))),
        })
    }

    /// How old what it accepted is, by the clock of the domain; `None` before any value, for
    /// a stamp ahead of the clock (InvalidTime) and for a value of before the clock started
    /// again (D-166).
    pub(crate) fn age(&self) -> Option<Duration> {
        match self.age_at(self.clock.now())? {
            Age::Of(age) => Some(age),
            Age::Ahead | Age::Before => None,
        }
    }

    /// Whether what it accepted is at most `max_age` old and not expired.
    pub(crate) fn fresh(&self, max_age: Duration) -> bool {
        self.age().is_some_and(|age| age <= max_age) && !self.expired()
    }

    /// Whether the freshness contract `max_age` holds at `now`, the value having `expired`
    /// or not when the cycle began: judged on what it accepted (D-166).
    fn state(&self, max_age: Option<Duration>, now: Time, expired: bool) -> PortState {
        // Its writer's word holds whether this input asked for freshness or not.
        if expired {
            return PortState::Stale;
        }
        let Some(max_age) = max_age else { return PortState::Ready };
        match self.age_at(now) {
            None => PortState::Missing,
            Some(Age::Ahead) => PortState::InvalidTime,
            Some(Age::Before) => PortState::Stale,
            Some(Age::Of(age)) if age > max_age => PortState::Stale,
            Some(Age::Of(_)) => PortState::Ready,
        }
    }

    /// How many values it accepted stamped ahead of the clock (D-166).
    pub(crate) fn ahead(&self) -> u64 {
        self.sources.refused.ahead()
    }

    /// Calls `decode` with each message no drain handed out yet (see `Sources::take_each`);
    /// each it decodes is accepted, and then given to `deliver`. Returns how many.
    pub(crate) fn take_each<S>(
        &mut self,
        state: &mut S,
        mut decode: impl FnMut(&mut S, &[u8], SampleInfo) -> Result<(), Error>,
        mut deliver: impl FnMut(&mut S, &[u8], SampleInfo),
    ) -> Result<usize, Error> {
        let (sources, clock, accepted) = (&mut self.sources, &self.clock, &mut self.accepted);
        let mut ahead = 0u64;
        let drained = sources.take_each(|bytes, info, expires_at| {
            decode(state, bytes, info)?;
            // Accepted before the program sees it.
            *accepted = Some(Accepted { info, expires_at, epoch: clock.state().epoch });
            if clock.now().nanoseconds().saturating_add(CLOCK_UNCERTAINTY_NS) < info.stamp.nanoseconds() {
                ahead += 1;
            }
            deliver(state, bytes, info);
            Ok(())
        });
        for _ in 0..ahead {
            self.sources.refused.note_ahead();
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

    /// About the most messages one drain can bring now: what each writer's history keeps,
    /// and its latest value.
    pub(crate) fn most_per_drain(&self) -> usize {
        let each = |s: &Source| s.history.as_ref().map_or(0, HistoryReader::depth).saturating_add(1);
        self.sources.list.iter().map(each).fold(0u64, u64::saturating_add).try_into().unwrap_or(usize::MAX)
    }

    /// How many messages of its topic it refused because their check did not match (D-110).
    pub(crate) fn refused(&self) -> u64 {
        self.sources.refused.total()
    }

    /// How many messages of its topic were lost: overwritten in their writer's history
    /// before it read them (D-171, rule 2).
    pub(crate) fn lost(&self) -> u64 {
        self.sources.refused.lost()
    }

    // What it loses is said by its owner (`say_lost`), not by itself: the reply topic of a
    // client, where a notice takes numbers of its own (D-171).
    pub(crate) fn owner_says_lost(&mut self) {
        self.sources.owner_says_lost = true;
    }

    // What its drains lost since this was last asked: (how many, of them how many its writers
    // left unused), for an owner that says them.
    pub(crate) fn take_drained_lost(&mut self) -> (u64, u64) {
        let lost = std::mem::take(&mut self.sources.drained_lost);
        (lost.total, lost.upstream)
    }

    // Counts and says `n` messages lost, of which `upstream` never reached its writer (D-175).
    pub(crate) fn say_lost(&mut self, n: u64, upstream: u64) {
        self.sources.refused.note_lost(n, upstream);
    }

    /// How many of its real-time reads were overtaken by a writer at every try (D-177).
    pub(crate) fn busy(&self) -> u64 {
        self.sources.busy
    }

    // See `In::overtake_reads_for_tests`.
    pub(crate) fn overtake_reads_for_tests(&mut self, reads: u64) {
        for source in &mut self.sources.list {
            source.reader.overtake_reads_for_tests(reads);
        }
    }

    /// See [`crate::run::Port::between_cycles`]: the look at /proc a step does not make,
    /// and, for a real-time cycle, the writers the discoverer prepared (D-170).
    pub(crate) fn between_cycles(&mut self) {
        // What was refused inside a step is said now.
        self.sources.refused.say();
        self.sources.check_writers();
        if self.sources.deferred {
            self.sources.take_prepared();
        }
    }

    /// See [`crate::run::Port::prepare_realtime`]: what the discoverer prepares is taken
    /// between cycles only.
    pub(crate) fn prepare_realtime(&mut self) {
        self.sources.deferred = true;
    }

    /// A real-time input reads a writer that gives it no help (an elastic one) in a bounded
    /// number of tries (D-177), and says so once; one that asks for wait-free reads
    /// (`Options::wait_free`) refuses it: an error now, and not read if it comes later.
    pub(crate) fn require_help(&mut self) -> Result<(), Error> {
        let mode = if self.wait_free { REALTIME_WAIT_FREE } else { REALTIME_BOUNDED };
        self.sources.read_in_realtime(mode)
    }
}

impl Sources {
    // Reads its writers in real time as `mode` says: bounded (an unhelped writer is said
    // once) or wait-free (an unhelped writer is an error). Its job, from now on, too.
    fn read_in_realtime(&mut self, mode: u8) -> Result<(), Error> {
        self.job.realtime.store(mode, Ordering::SeqCst);
        // Its job now also looks for who died, for it (D-170).
        crom_shm::discoverer::poke();
        let required = mode == REALTIME_WAIT_FREE;
        let mut giving = self.job.giving.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        for source in self.list.iter().filter(|s| !s.left && !s.reader.helped()) {
            let text = unhelped(&self.topic, &source.writer, required);
            if required {
                return Err(Error::Options { topic: self.topic.clone(), reason: text });
            }
            if !giving.warned.contains(&source.writer) {
                giving.say(&text);
                giving.warned.push(source.writer.clone());
            }
        }
        Ok(())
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
        // What the discoverer has to do in the domain now is done first (D-170): it holds
        // nothing open while this output opens its files.
        crom_shm::discoverer::settle(domain.shm_dir(), SETTLE);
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
        writer.take_over(&self.writer);
        // What the old slot kept goes on in the new one.
        if let (Some(old), Some(new)) = (&self.history, &history) {
            new.carry(old, &self.writer, &writer);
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

    // Leaves `n` numbers unused before the next message: its readers count them lost, as what
    // never reached them (a notice of `n + 1` lost requests takes as many numbers, D-171).
    pub(crate) fn skip(&mut self, n: u64) {
        self.writer.skip(n);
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
            // It fits: the topic just took it; with when it did, and its header check (D-166).
            let mono = self.writer.written_at();
            let written = Written { mono, meta: self.writer.header_check(seq, mono), skipped: self.writer.skipped() };
            let _ = history.push_checked(bytes, seq, stamp, check, written);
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
        let seq = loan.commit_checked(stamp, check);
        if let Some(history) = &self.history {
            // After the topic took it: when it did, and its header check (D-166). A drain that
            // came in between found it as the latest value and does not take it twice.
            let mono = self.writer.written_at();
            let written = Written { mono, meta: self.writer.header_check(seq, mono), skipped: self.writer.skipped() };
            let _ = history.push_checked(self.writer.published(), seq, stamp, check, written);
        }
        debug_assert_eq!(seq, loan_seq);
        Ok(seq)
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

/// What a reading did (D-166).
enum Read {
    // Nothing new to take.
    Nothing,
    // A sample was decoded and accepted.
    Accepted,
    // A sample could not be decoded: refused, counted; the port keeps what it had.
    Refused(Error),
}

/// The value of an input that decodes, and the reading of it, for every kind of typed
/// input (D-166): one acceptance, judged and frozen the same way.
#[derive(Debug)]
struct Typed<V> {
    raw: RawIn,
    value: Option<V>,
    // The value before, decoded into next time: what it holds is reused (D-47).
    spare: Option<V>,
    // The generation of the binding of the port the value belongs to.
    generation: u64,
    cycle: Snapshot,
}

impl<V> Typed<V> {
    fn new(raw: RawIn) -> Self {
        let generation = raw.generation();
        Typed { raw, value: None, spare: None, generation, cycle: Snapshot::default() }
    }

    // What was asked from outside (`crom remap`), done between cycles; a value of what the
    // port is no longer bound to is forgotten.
    fn outside(&mut self) {
        if !self.cycle.frozen {
            self.raw.outside();
        }
        self.follow();
    }

    fn follow(&mut self) {
        if self.raw.generation() != self.generation {
            self.generation = self.raw.generation();
            self.value = None;
            self.cycle.forget();
        }
    }

    // Takes a candidate, decodes it into the spare and accepts it, or refuses it.
    fn read(
        &mut self,
        which: Which,
        decode: &mut impl FnMut(&mut Option<V>, &[u8]) -> Result<(), MessageError>,
    ) -> Result<Read, Error> {
        let topic = self.raw.topic_shared();
        let Some((bytes, candidate)) = self.raw.candidate(which)? else { return Ok(Read::Nothing) };
        match decode(&mut self.spare, bytes) {
            Ok(()) => {
                std::mem::swap(&mut self.value, &mut self.spare);
                self.raw.accept(candidate);
                Ok(Read::Accepted)
            }
            Err(e) => {
                self.raw.refuse(candidate);
                Ok(Read::Refused(Error::Message { topic: topic.to_string(), reason: e.0 }))
            }
        }
    }

    fn get(
        &mut self,
        mut decode: impl FnMut(&mut Option<V>, &[u8]) -> Result<(), MessageError>,
    ) -> Result<Option<&V>, Error> {
        self.outside();
        if !self.cycle.frozen {
            if let Read::Refused(e) = self.read(Which::New, &mut decode)? {
                return Err(e);
            }
        }
        // Past what its writer said it is good for (Options::valid_for): none.
        if self.cycle.unusable(&self.raw) {
            return Ok(None);
        }
        Ok(self.value.as_ref())
    }

    fn get_fresh(
        &mut self,
        max_age: Duration,
        decode: impl FnMut(&mut Option<V>, &[u8]) -> Result<(), MessageError>,
    ) -> Result<Option<&V>, Error> {
        let usable = self.get(decode)?.is_some();
        Ok(if usable && self.raw.fresh(max_age) { self.value.as_ref() } else { None })
    }

    fn set_max_age(&mut self, max_age: Option<Duration>) {
        self.raw.described_max_age(max_age);
        self.cycle.max_age = max_age;
    }

    fn updated(&mut self) -> Result<bool, Error> {
        self.outside();
        if self.cycle.frozen {
            return Ok(self.cycle.fresh);
        }
        self.raw.updated()
    }

    fn wait(&mut self, timeout: Duration) -> Result<bool, Error> {
        self.outside();
        // A step has a pace to keep: it looks (`updated`), it does not wait.
        if !timeout.is_zero() {
            crate::run::may_wait(self.raw.topic(), "wait()", "updated() and get()")?;
        }
        self.raw.wait(timeout)
    }

    fn remap(&mut self, name: &str, wait: Option<Duration>) -> Result<bool, Error> {
        let switched = self.raw.remap(name, wait)?;
        self.follow();
        Ok(switched)
    }

    fn drain<F: FnMut(&V, SampleInfo)>(
        &mut self,
        mut decode: impl FnMut(&mut Option<V>, &[u8]) -> Result<(), MessageError>,
        f: F,
    ) -> Result<usize, Error> {
        self.outside();
        let topic = self.raw.topic_shared();
        let mut state = (&mut self.value, &mut self.spare, f);
        self.raw.take_each(
            &mut state,
            |(value, spare, _), bytes, _| {
                decode(spare, bytes).map_err(|e| Error::Message { topic: topic.to_string(), reason: e.0 })?;
                std::mem::swap(&mut **value, &mut **spare);
                Ok(())
            },
            // After it is accepted, the program sees it (D-166).
            |(value, _, f), _, info| {
                if let Some(decoded) = value.as_ref() {
                    f(decoded, info);
                }
            },
        )
    }

    // The picture of a cycle: what it accepts now is what the step reads, and its freshness
    // is judged on that (D-166).
    fn begin_cycle(
        &mut self,
        now: Time,
        mut decode: impl FnMut(&mut Option<V>, &[u8]) -> Result<(), MessageError>,
    ) -> Result<PortState, Error> {
        self.outside();
        // A sample that cannot be decoded is refused, counted and said: the cycle goes on
        // with what the input had.
        let fresh = matches!(self.read(Which::New, &mut decode)?, Read::Accepted);
        self.cycle.begin(fresh, self.raw.expired());
        Ok(self.raw.state(self.cycle.max_age, now, self.cycle.expired))
    }

    fn between_cycles(&mut self) {
        self.raw.between_cycles();
        // What is asked from outside (`crom remap`) is taken between cycles too: an activity
        // that sleeps until data comes would otherwise never take it.
        self.outside();
    }
}

// Decodes `bytes` into `spare`: in steady state strings and sequences reuse what it holds
// (D-47). After an error the spare is unspecified; the value is untouched.
fn decode_into<T: Message>(spare: &mut Option<T>, bytes: &[u8]) -> Result<(), MessageError> {
    match spare {
        Some(old) => old.decode_into(bytes),
        None => {
            *spare = Some(T::decode(bytes)?);
            Ok(())
        }
    }
}

/// A topic open for reading.
#[derive(Debug)]
pub struct In<T> {
    inner: Typed<T>,
}

impl<T: Message> In<T> {
    pub(crate) fn new(raw: RawIn) -> Self {
        In { inner: Typed::new(raw) }
    }

    /// Fully qualified topic name.
    pub fn topic(&self) -> &str {
        self.inner.raw.topic()
    }

    /// The latest value, or `None` if nothing was ever written.
    ///
    /// The reference is valid until the next call. The value stays available
    /// after its writer is gone. If the topic has several writers, this is the
    /// value published last, whoever wrote it; see [`In::drain`] to get one from each.
    ///
    /// A value is accepted whole or not at all (D-166): a message that cannot be decoded is
    /// an error, counted in [`In::refused`], and the input keeps the value it had, with its
    /// own expiry and information.
    ///
    /// Inside a cycle of [`crate::Component::run`] it is the value the topic held when
    /// the cycle began, however many times it is asked.
    pub fn get(&mut self) -> Result<Option<&T>, Error> {
        self.inner.get(decode_into::<T>)
    }

    /// The freshness contract of this input for [`crate::Component::run`]: a cycle only
    /// runs if the input has a value at most `max_age` old by its source timestamp.
    /// `None` (the default) asks for nothing.
    pub fn set_max_age(&mut self, max_age: Option<Duration>) {
        self.inner.set_max_age(max_age);
    }

    /// The freshness contract set with [`In::set_max_age`].
    pub fn max_age(&self) -> Option<Duration> {
        self.inner.cycle.max_age
    }

    /// Like [`In::get`], but only if the value is at most `max_age` old by its
    /// source timestamp. A value that outlived its writer, or a writer that
    /// stalled, gives `None` instead of stale data.
    ///
    /// The age compares the writer's clock with this machine's: across machines
    /// it is only as good as their clock synchronization.
    pub fn get_fresh(&mut self, max_age: Duration) -> Result<Option<&T>, Error> {
        self.inner.get_fresh(max_age, decode_into::<T>)
    }

    /// True when a value newer than the one last returned by [`In::get`] is available.
    /// Inside a cycle: whether the cycle began with a new value.
    pub fn updated(&mut self) -> Result<bool, Error> {
        self.inner.updated()
    }

    /// Blocks until [`In::updated`] would be true, for at most `timeout`.
    ///
    /// Returns `false` on timeout. Sleeps in the kernel without polling while the
    /// topic has a writer. Not for a real-time thread that must not block.
    pub fn wait(&mut self, timeout: Duration) -> Result<bool, Error> {
        self.inner.wait(timeout)
    }

    /// Sequence and timestamp of the value the input holds (the one it accepted last).
    pub fn info(&self) -> Option<SampleInfo> {
        self.inner.raw.info()
    }

    /// How old the value the input holds is, by its source timestamp and the clock of the
    /// domain (a simulator's or a recording's when they drive it). `None` before any value,
    /// for a value stamped ahead of the clock (its time is invalid) and for one of before
    /// the clock started again (D-166).
    pub fn age(&self) -> Option<Duration> {
        self.inner.raw.age()
    }

    /// How many values it accepted stamped ahead of the clock of the domain (D-166): kept,
    /// never fresh, and holding a cycle whose input asks for freshness.
    pub fn invalid_times(&self) -> u64 {
        self.inner.raw.ahead()
    }

    /// Points this input at another topic of the same type, while running.
    ///
    /// The name is resolved like in `connect_in`. The value read from the old topic
    /// is forgotten: [`In::get`] returns `None` until the new topic has data. If
    /// the new topic exists with another type, an error is returned and nothing changes.
    pub fn remap(&mut self, name: &str) -> Result<(), Error> {
        self.inner.remap(name, None).map(|_| ())
    }

    /// Like [`In::remap`], but switches only once the new topic has data, so the
    /// input is never left without a value. Returns `false`, changing nothing,
    /// if no data arrives within `timeout`.
    pub fn remap_when_ready(&mut self, name: &str, timeout: Duration) -> Result<bool, Error> {
        self.inner.remap(name, Some(timeout))
    }

    /// Whether the topic currently has a live writer.
    pub fn has_writer(&self) -> bool {
        self.inner.raw.has_writer()
    }

    /// How many live writers the topic has, as of the last read.
    pub fn writers(&self) -> usize {
        self.inner.raw.writers()
    }

    /// How many messages of its topic it refused: their check did not match, with
    /// integrity on (see [`crate::Options::integrity`]), their header was damaged, or they
    /// could not be decoded (D-166). They were as if they had not come.
    pub fn refused(&self) -> u64 {
        self.inner.raw.refused()
    }

    /// How many messages of its topic were lost: overwritten in the history of their writer
    /// before a drain read them (D-171). A drain says them too, with the next message of the
    /// same writer ([`SampleInfo::lost`]); the latest value skips what is older by its nature.
    pub fn lost(&self) -> u64 {
        self.inner.raw.lost()
    }

    /// How many of its reads in a real-time cycle found nothing because a writer that gives
    /// it no help (an elastic one) overtook every try (D-177). Such a read tries a bounded
    /// number of times; when it is busy the input keeps what it held, and the cycle judges
    /// freshness as for a sample that did not come.
    pub fn busy(&self) -> u64 {
        self.inner.raw.busy()
    }

    /// For tests: a publication overtakes every try of the next `reads` real-time reads of
    /// each writer it reads now that gives it no help, so that a busy read is a fact of the
    /// test, not a race it may lose (D-177).
    #[doc(hidden)]
    pub fn overtake_reads_for_tests(&mut self, reads: u64) {
        self.inner.raw.overtake_reads_for_tests(reads);
    }

    /// Calls `f` with the new value of every writer of the topic and returns how many there
    /// were. Afterwards [`In::get`] returns the last one.
    ///
    /// The messages of one writer come in the order it wrote them, and writers are merged by
    /// when they wrote. Where [`In::get`] keeps only the value published last, this gives
    /// the latest of each writer: what a topic like `/tf`, fed by several components with
    /// different data, needs; a writer that keeps a history gives all of it. Each value is
    /// accepted before `f` sees it; one that cannot be decoded is refused (the others still
    /// come, and the first error is returned at the end), and one past what its writer said
    /// it is good for is not data any more and does not come (D-166).
    ///
    /// Inside a cycle it still looks at the topic when called: it is not part of the
    /// picture taken when the cycle began.
    pub fn drain(&mut self, f: impl FnMut(&T, SampleInfo)) -> Result<usize, Error> {
        self.inner.drain(decode_into::<T>, f)
    }
}

impl<T: Viewable> In<T> {
    /// The latest value read in place, or `None` if nothing was ever written.
    ///
    /// Unlike [`In::get`], nothing is copied: the view borrows shared memory,
    /// which stays untouched until the next call on this reader. For images and
    /// point clouds this avoids copying the data. A message whose view cannot be read is
    /// refused (D-166) and never offered again; the value it had may no longer be in shared
    /// memory, so a view after it gives the newest message accepted that still is, or none.
    ///
    /// Inside a cycle it is the value the topic held when the cycle began.
    pub fn view(&mut self) -> Result<Option<T::View<'_>>, Error> {
        let inner = &mut self.inner;
        inner.outside();
        let topic = inner.raw.topic_shared();
        let refused = |e: MessageError| Error::Message { topic: topic.to_string(), reason: e.0 };
        if !inner.cycle.frozen {
            if let Some((bytes, candidate)) = inner.raw.candidate(Which::Newest)? {
                // Read once to judge it, and again to lend it: a view costs little.
                let bad = T::view(bytes).err();
                if let Some(e) = bad {
                    inner.raw.refuse(candidate);
                    return Err(refused(e));
                }
                inner.raw.accept(candidate);
            }
        } else if inner.cycle.unusable(&inner.raw) {
            return Ok(None);
        }
        if !inner.cycle.frozen && inner.raw.expired() {
            return Ok(None);
        }
        let Some((bytes, _)) = inner.raw.held() else { return Ok(None) };
        T::view(bytes).map(Some).map_err(refused)
    }
}

impl<T> crate::trigger::sealed::Sealed for In<T> {}
impl<T> crate::trigger::InputPort for In<T> {
    fn topic_now(&self) -> Arc<crate::trigger::TopicNow> {
        self.inner.raw.topic_now()
    }
}

impl<T: Message> Port for In<T> {
    fn port_kind(&self) -> &'static str {
        "input"
    }

    fn port_max_age(&self) -> Option<Duration> {
        self.max_age()
    }

    fn port_lost(&self) -> u64 {
        self.lost()
    }

    fn port_busy(&self) -> u64 {
        self.busy()
    }

    fn prepare_realtime(&mut self) -> Result<(), Error> {
        self.inner.raw.prepare_realtime();
        self.inner.raw.require_help()
    }

    fn begin_cycle(&mut self, now: Time) -> Result<PortState, Error> {
        self.inner.begin_cycle(now, decode_into::<T>)
    }

    fn end_cycle(&mut self) {
        self.inner.cycle.frozen = false;
    }

    fn port_topic(&self) -> &str {
        self.inner.raw.topic()
    }

    fn between_cycles(&mut self) {
        self.inner.between_cycles();
    }

    fn wait_data(&mut self, timeout: Duration) -> Option<bool> {
        Some(self.inner.raw.wait(timeout).unwrap_or(false))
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
    inner: Typed<Value>,
    codec: Codec,
}

// The decoding of a dynamic input: a new value each time.
fn decode_value(codec: &Codec) -> impl FnMut(&mut Option<Value>, &[u8]) -> Result<(), MessageError> + '_ {
    move |spare, bytes| {
        *spare = Some(codec.decode(bytes).map_err(|e| MessageError(e.to_string()))?);
        Ok(())
    }
}

impl DynIn {
    pub(crate) fn new(raw: RawIn, codec: Codec) -> Self {
        DynIn { inner: Typed::new(raw), codec }
    }

    /// Fully qualified topic name.
    pub fn topic(&self) -> &str {
        self.inner.raw.topic()
    }

    /// The latest value, or `None` if nothing was ever written.
    /// Inside a cycle, the value the topic held when the cycle began: see [`In::get`].
    pub fn get(&mut self) -> Result<Option<&Value>, Error> {
        self.inner.get(decode_value(&self.codec))
    }

    /// The freshness contract of this input. See [`In::set_max_age`].
    pub fn set_max_age(&mut self, max_age: Option<Duration>) {
        self.inner.set_max_age(max_age);
    }

    /// The freshness contract set with [`DynIn::set_max_age`].
    pub fn max_age(&self) -> Option<Duration> {
        self.inner.cycle.max_age
    }

    /// True when a value newer than the one last returned by [`DynIn::get`] is available.
    /// Inside a cycle: whether the cycle began with a new value.
    pub fn updated(&mut self) -> Result<bool, Error> {
        self.inner.updated()
    }

    /// Blocks until [`DynIn::updated`] would be true, for at most `timeout`.
    ///
    /// Returns `false` on timeout. Sleeps in the kernel without polling while the
    /// topic has a writer. Not for a real-time thread that must not block.
    pub fn wait(&mut self, timeout: Duration) -> Result<bool, Error> {
        self.inner.wait(timeout)
    }

    /// Sequence and timestamp of the value the input holds. See [`In::info`].
    pub fn info(&self) -> Option<SampleInfo> {
        self.inner.raw.info()
    }

    /// How old the value the input holds is. See [`In::age`].
    pub fn age(&self) -> Option<Duration> {
        self.inner.raw.age()
    }

    /// How many values it accepted stamped ahead of the clock. See [`In::invalid_times`].
    pub fn invalid_times(&self) -> u64 {
        self.inner.raw.ahead()
    }

    /// Points this input at another topic of the same type, while running. See [`In::remap`].
    pub fn remap(&mut self, name: &str) -> Result<(), Error> {
        self.inner.remap(name, None).map(|_| ())
    }

    /// Whether the topic currently has a live writer.
    pub fn has_writer(&self) -> bool {
        self.inner.raw.has_writer()
    }

    /// How many live writers the topic has, as of the last read.
    pub fn writers(&self) -> usize {
        self.inner.raw.writers()
    }

    /// How many messages of its topic it refused. See [`In::refused`].
    pub fn refused(&self) -> u64 {
        self.inner.raw.refused()
    }

    /// How many messages of its topic were lost. See [`In::lost`].
    pub fn lost(&self) -> u64 {
        self.inner.raw.lost()
    }

    /// How many of its real-time reads were busy. See [`In::busy`].
    pub fn busy(&self) -> u64 {
        self.inner.raw.busy()
    }

    /// Calls `f` with the new value of every writer of the topic. See [`In::drain`].
    pub fn drain(&mut self, f: impl FnMut(&Value, SampleInfo)) -> Result<usize, Error> {
        self.inner.drain(decode_value(&self.codec), f)
    }
}

impl crate::trigger::sealed::Sealed for DynIn {}
impl crate::trigger::InputPort for DynIn {
    fn topic_now(&self) -> Arc<crate::trigger::TopicNow> {
        self.inner.raw.topic_now()
    }
}

impl Port for DynIn {
    fn port_kind(&self) -> &'static str {
        "input"
    }

    fn port_max_age(&self) -> Option<Duration> {
        self.max_age()
    }

    fn port_lost(&self) -> u64 {
        self.lost()
    }

    fn port_busy(&self) -> u64 {
        self.busy()
    }

    fn prepare_realtime(&mut self) -> Result<(), Error> {
        self.inner.raw.prepare_realtime();
        self.inner.raw.require_help()
    }

    fn begin_cycle(&mut self, now: Time) -> Result<PortState, Error> {
        self.inner.begin_cycle(now, decode_value(&self.codec))
    }

    fn end_cycle(&mut self) {
        self.inner.cycle.frozen = false;
    }

    fn port_topic(&self) -> &str {
        self.inner.raw.topic()
    }

    fn between_cycles(&mut self) {
        self.inner.between_cycles();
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
/// The bytes are the value: what `take` and `latest` hand out is accepted (D-166). Code that
/// decodes them and cannot ([`BytesIn::reject`]) puts back what the input had. An input with
/// a freshness contract ([`BytesIn::set_max_age`]) has what a cycle accepts checked by the
/// core against its type first: a malformed sample does not make the cycle run.
#[derive(Debug)]
pub struct BytesIn {
    raw: RawIn,
    // The type, to check the samples a cycle accepts while there is a freshness contract (D-166).
    codec: Codec,
    // A cycle accepted a sample that `take` has not handed out yet: what was accepted before
    // it, and it.
    owed: Option<(Option<Accepted>, Accepted)>,
    // The sample handed out last, and what was accepted before it, until the next call:
    // refusing it puts that back (D-166).
    open: Option<(Option<Accepted>, Accepted)>,
    generation: u64,
    cycle: Snapshot,
}

impl BytesIn {
    pub(crate) fn new(raw: RawIn, codec: Codec) -> Self {
        let generation = raw.generation();
        BytesIn { raw, codec, owed: None, open: None, generation, cycle: Snapshot::default() }
    }

    /// How old the value the input holds is. See [`In::age`].
    pub fn age(&self) -> Option<Duration> {
        self.raw.age()
    }

    /// Whether the value the input holds is at most `max_age` old (see [`In::get_fresh`]),
    /// and still good by what its writer said (see [`crate::Options::valid_for`]).
    pub fn fresh(&self, max_age: Duration) -> bool {
        self.raw.fresh(max_age) && !self.cycle.unusable(&self.raw)
    }

    /// Whether the value the input holds may not be used: past what its writer said it is
    /// good for (see [`crate::Options::valid_for`]). Inside a cycle, as when it began, and
    /// refused since by whoever decodes it: the same all through the step.
    pub fn expired(&self) -> bool {
        self.cycle.unusable(&self.raw)
    }

    /// Sequence, timestamp and writer of the value the input holds (the one it accepted
    /// last, D-166).
    pub fn info(&self) -> Option<SampleInfo> {
        self.raw.info()
    }

    /// A number that changes whenever what the input is bound to changes (a remap of its
    /// own, one from outside): a decoded copy of another one is not its value (D-166).
    pub fn generation(&self) -> u64 {
        self.raw.generation()
    }

    /// How many values it accepted stamped ahead of the clock. See [`In::invalid_times`].
    pub fn invalid_times(&self) -> u64 {
        self.raw.ahead()
    }

    /// Fully qualified topic name.
    pub fn topic(&self) -> &str {
        self.raw.topic()
    }

    /// True when a sample newer than the last one taken is available.
    /// Inside a cycle: whether its picture holds a sample not taken yet.
    pub fn updated(&mut self) -> Result<bool, Error> {
        self.outside();
        if self.cycle.frozen || self.owed.is_some() {
            return Ok(self.owed.is_some());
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
            let Some(owed) = self.owed.take() else { return Ok(None) };
            if self.cycle.unusable(&self.raw) {
                return Ok(None);
            }
            self.open = Some(owed);
            return Ok(self.raw.held());
        }
        if let Some(owed) = self.owed.take() {
            if !self.raw.updated()? {
                if self.raw.expired() {
                    return Ok(None);
                }
                self.open = Some(owed);
                return Ok(self.raw.held());
            }
        }
        if !self.hand_out(Which::New)? || self.raw.expired() {
            return Ok(None);
        }
        Ok(self.raw.held())
    }

    // Takes a candidate and accepts it, remembering what it replaces: whether there was one.
    fn hand_out(&mut self, which: Which) -> Result<bool, Error> {
        let before = self.raw.accepted();
        let Some((_, candidate)) = self.raw.candidate(which)? else { return Ok(false) };
        self.raw.accept(candidate);
        if self.raw.accepted() != before {
            self.open = self.raw.accepted().map(|now| (before, now));
        }
        Ok(true)
    }

    /// The newest sample the topic holds, taken before or not, borrowed from shared memory.
    /// Inside a cycle: the one the topic held when the cycle began.
    pub fn latest(&mut self) -> Result<Option<(&[u8], SampleInfo)>, Error> {
        self.outside();
        if self.cycle.frozen {
            return Ok(if self.cycle.unusable(&self.raw) { None } else { self.raw.held() });
        }
        self.hand_out(Which::Newest)?;
        if self.raw.expired() {
            return Ok(None);
        }
        Ok(self.raw.held())
    }

    /// Refuses the sample handed out last by [`BytesIn::take`] or [`BytesIn::latest`]: whoever
    /// decodes it could not (D-166). The input keeps what it had before, with its expiry and
    /// information; the refusal is counted in [`BytesIn::refused`] and the sample is not
    /// offered again. Inside a cycle the input has no value for the rest of the step. An
    /// error if nothing was handed out since the last call.
    pub fn reject(&mut self) -> Result<(), Error> {
        let Some((before, refused)) = self.open.take() else {
            return Err(Error::Argument(format!(
                "{}: nothing to refuse (refuse what take or latest handed out, before any other call)",
                self.topic()
            )));
        };
        self.raw.restore(before, refused);
        if self.cycle.frozen {
            self.cycle.refused = true;
        }
        Ok(())
    }

    /// Calls `f` with the new sample of every writer of the topic. See [`In::drain`]: every
    /// sample is accepted.
    pub fn drain(&mut self, mut f: impl FnMut(&[u8], SampleInfo)) -> Result<usize, Error> {
        self.outside();
        self.raw.take_each(&mut f, |_, _, _| Ok(()), |f, bytes, info| f(bytes, info))
    }

    /// Like [`BytesIn::drain`], for code that decodes: `decode` gets each sample and accepts it
    /// (`Ok`) or refuses it, saying why (D-166). Returns how many it accepted; the first
    /// refusal, after all the others came, as [`Error::Message`] of its topic. Nothing is
    /// allocated but what a refusal says.
    pub fn drain_decoding(
        &mut self,
        mut decode: impl FnMut(&[u8], SampleInfo) -> Result<(), MessageError>,
    ) -> Result<usize, Error> {
        self.outside();
        let topic = self.raw.topic_shared();
        self.raw.take_each(
            &mut decode,
            |decode, bytes, info| {
                decode(bytes, info).map_err(|e| Error::Message { topic: topic.to_string(), reason: e.0 })
            },
            |_, _, _| {},
        )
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
        self.open = None;
        let switched = self.raw.remap(name, wait)?;
        self.follow();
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

    // About the most messages one drain can bring now (TF makes room for them between cycles).
    pub(crate) fn most_per_drain(&self) -> usize {
        self.raw.most_per_drain()
    }

    /// How many messages of its topic it refused. See [`In::refused`].
    pub fn refused(&self) -> u64 {
        self.raw.refused()
    }

    /// How many messages of its topic were lost. See [`In::lost`].
    pub fn lost(&self) -> u64 {
        self.raw.lost()
    }

    /// How many of its real-time reads were busy. See [`In::busy`].
    pub fn busy(&self) -> u64 {
        self.raw.busy()
    }

    // What was asked from outside (`crom remap`), done between cycles; what the old topic
    // gave is forgotten. Every call ends what was handed out before: it is accepted.
    fn outside(&mut self) {
        self.open = None;
        if !self.cycle.frozen {
            self.raw.outside();
        }
        self.follow();
    }

    fn follow(&mut self) {
        if self.raw.generation() != self.generation {
            self.generation = self.raw.generation();
            self.owed = None;
            self.cycle.forget();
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

    fn port_max_age(&self) -> Option<Duration> {
        self.max_age()
    }

    fn port_lost(&self) -> u64 {
        self.lost()
    }

    fn port_busy(&self) -> u64 {
        self.busy()
    }

    fn prepare_realtime(&mut self) -> Result<(), Error> {
        self.raw.prepare_realtime();
        self.raw.require_help()
    }

    fn begin_cycle(&mut self, now: Time) -> Result<PortState, Error> {
        self.outside();
        // The bytes are the value: accepted now (D-166); whoever decodes them in the step
        // may refuse them, and then the input has none for the rest of it. With a freshness
        // contract the core checks them against the type first, so that a malformed sample
        // is refused, counted and said, and the contract is judged on what the input had
        // (as a typed input does); without one, nothing is looked at.
        let before = self.raw.accepted();
        let check = self.cycle.max_age.map(|_| &self.codec);
        let fresh = match self.raw.candidate(Which::New)? {
            Some((bytes, candidate)) => {
                if check.is_some_and(|codec| codec.validate(bytes).is_err()) {
                    self.raw.refuse(candidate);
                    false
                } else {
                    self.raw.accept(candidate);
                    self.owed = self.raw.accepted().map(|now| (before, now));
                    true
                }
            }
            None => false,
        };
        self.cycle.begin(fresh, self.raw.expired());
        Ok(self.raw.state(self.cycle.max_age, now, self.cycle.expired))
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
    // Where the headers of its type are, the first time something comes from outside.
    headers: Option<crom_core::headers::TypeHeaders>,
}

impl BytesOut {
    pub(crate) fn new(raw: RawOut) -> Self {
        BytesOut { raw, headers: None }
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
        // The topic is named by set_in_place when it refuses: nothing is copied per message.
        self.raw.set_in_place(|buffer| {
            let written = fill(buffer)?;
            // More than fits is not judged here: the output grows, or says it is too large.
            match buffer.get(..written).map_or(true, is_cdr) {
                true => Ok(written),
                false => Err(MessageError("not a little-endian CDR message".into())),
            }
        })
    }

    /// Publishes a copy of `bytes`, which a publisher outside CROM (`gid`) sent at `sent_ns`
    /// by the clock of its machine: when that clock is off, the stamps of its headers are
    /// moved to the clock of the domain in the copy itself (D-28, D-197), as the gateway of
    /// `cromd` does. Returns its sequence number and what was learnt of the clocks outside,
    /// to be said.
    pub fn set_from_outside(
        &mut self,
        bytes: &[u8],
        gid: [u8; 16],
        sent_ns: i64,
    ) -> Result<(u64, Vec<crom_core::timeline::Change>), Error> {
        if !is_cdr(bytes) {
            return Err(not_cdr(self.raw.topic()));
        }
        let clocks = crate::outside::clocks();
        let arrival = self.raw.clock.now().nanoseconds();
        let (_, mut said) =
            clocks.lock().unwrap_or_else(|e| e.into_inner()).observe(gid, self.raw.topic(), sent_ns, arrival);
        let ros_type = &self.raw.record.ros_type;
        let headers = self
            .headers
            .get_or_insert_with(|| crom_core::headers::TypeHeaders::new(ros_type, crom_idl::ShareDirs::from_env()));
        let mut moved = Vec::new();
        let seq = self.raw.set_in_place(|buffer| {
            let n = bytes.len();
            // Too small: it grows to that and is asked again.
            if let Some(into) = buffer.get_mut(..n) {
                into.copy_from_slice(bytes);
                moved = crom_core::headers::move_stamps(clocks, headers, into, gid, sent_ns, true);
            }
            Ok(n)
        })?;
        said.extend(moved);
        Ok((seq, said))
    }

    /// Moves this output to another topic name, while running. See [`Out::remap`].
    pub fn remap(&mut self, name: &str) -> Result<(), Error> {
        self.raw.remap(name)
    }
}

#[cfg(test)]
mod tests {
    use crate::run::Port;
    use crate::testing::TestDomain;
    use crate::{Component, Options};
    use std::time::{Duration, Instant};

    const TYPE: &str = "std_msgs/msg/UInt8MultiArray";

    // A std_msgs/msg/Header in CDR: its stamp, and a frame of one letter.
    fn header(ns: i64) -> Vec<u8> {
        let mut b = vec![0, 1, 0, 0];
        b.extend((ns.div_euclid(1_000_000_000) as i32).to_le_bytes());
        b.extend((ns.rem_euclid(1_000_000_000) as u32).to_le_bytes());
        b.extend(2u32.to_le_bytes());
        b.extend(b"f\0");
        b
    }

    fn stamp_of(b: &[u8]) -> i64 {
        let sec = i32::from_le_bytes(b[4..8].try_into().unwrap());
        let nsec = u32::from_le_bytes(b[8..12].try_into().unwrap());
        i64::from(sec) * 1_000_000_000 + i64::from(nsec)
    }

    // What a publisher outside CROM sends with the clock of a machine 1.5 s behind reaches its
    // readers with the stamps of the domain, once that clock is known (D-28, D-197); what has
    // no header passes as it came.
    #[test]
    fn what_comes_from_outside_with_a_clock_behind_is_moved_to_the_clock_of_the_domain() {
        if crom_idl::Registry::new(crom_idl::ShareDirs::from_env()).description("std_msgs/msg/Header").is_err() {
            eprintln!("the ROS 2 messages are not installed here: not tried");
            return;
        }
        let t = TestDomain::new();
        let mut c = Component::builder("outside").domain(t.domain()).build().unwrap();
        let ty = "std_msgs/msg/Header";
        let mut input = c.connect_in_bytes("/outside", ty, Options::default()).unwrap();
        let mut out = c.connect_out_bytes("/outside", ty, Options::with_capacity(64)).unwrap();
        let (behind, gid) = (1_500_000_000i64, [7u8; 16]);
        let mut said = Vec::new();
        let mut seen = Vec::new();
        for _ in 0..6 {
            let theirs = c.now().nanoseconds() - behind;
            let (_, changes) = out.set_from_outside(&header(theirs), gid, theirs).unwrap();
            said.extend(changes);
            let (bytes, _) = input.take().unwrap().unwrap();
            seen.push((theirs, stamp_of(bytes)));
            std::thread::sleep(Duration::from_millis(10));
        }
        // The first ones pass as sent, until the clock is known; then they are moved by it
        assert_eq!(seen[0].1, seen[0].0, "the first one, before its clock is known");
        let (theirs, moved) = *seen.last().unwrap();
        assert!((moved - theirs - behind).abs() < 20_000_000, "moved by {} ms", (moved - theirs) / 1_000_000);
        assert!(
            matches!(said.first(), Some(crom_core::timeline::Change::Started(by, topics))
                if (by - behind).abs() < 20_000_000 && topics == &["/outside".to_string()]),
            "{said:?}"
        );
        // Without a header: as it came
        let raw = c.connect_out_bytes("/outside_raw", TYPE, Options::with_capacity(64)).unwrap();
        let mut raw = raw;
        let mut raw_in = c.connect_in_bytes("/outside_raw", TYPE, Options::default()).unwrap();
        let message = [0u8, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 0, 0, 0, 9, 9];
        raw.set_from_outside(&message, gid, 0).unwrap();
        assert_eq!(raw_in.take().unwrap().unwrap().0, &message);
    }

    // A tf2_msgs/msg/TFMessage of `n` transforms in CDR, stamped at `ns`.
    fn tf_message(n: usize, ns: i64) -> Vec<u8> {
        let mut b = vec![0u8, 1, 0, 0];
        let align = |b: &mut Vec<u8>, to: usize| {
            while (b.len() - 4) % to != 0 {
                b.push(0);
            }
        };
        let string = |b: &mut Vec<u8>, text: &str| {
            align(b, 4);
            b.extend((text.len() as u32 + 1).to_le_bytes());
            b.extend(text.as_bytes());
            b.push(0);
        };
        b.extend((n as u32).to_le_bytes());
        for i in 0..n {
            align(&mut b, 4);
            b.extend((ns.div_euclid(1_000_000_000) as i32).to_le_bytes());
            b.extend((ns.rem_euclid(1_000_000_000) as u32).to_le_bytes());
            string(&mut b, "odom");
            string(&mut b, &format!("link_{i}"));
            align(&mut b, 8);
            for v in [1.0f64, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0] {
                b.extend(v.to_le_bytes());
            }
        }
        b
    }

    // What moving the stamps costs (D-197): `set` against `set_from_outside`, for a header, a
    // 1.7 MB cloud (one header, at its start) and /tf of 10 transforms (walked), with stamps
    // left as they are and moved. `cargo test -p crom --lib -- --ignored --nocapture cost_of`
    #[test]
    #[ignore]
    fn cost_of_moving_stamps() {
        let t = TestDomain::new();
        let mut c = Component::builder("cost").domain(t.domain()).build().unwrap();
        // A name, its type, and how a message of it is made at a stamp
        type Case = (&'static str, &'static str, Box<dyn Fn(i64) -> Vec<u8>>);
        let cases: [Case; 3] = [
            ("header", "std_msgs/msg/Header", Box::new(header)),
            (
                "cloud 1.7 MB",
                "std_msgs/msg/Header",
                Box::new(|ns| {
                    let mut b = header(ns);
                    b.resize(1_700_000, 0);
                    b
                }),
            ),
            ("/tf of 10", "tf2_msgs/msg/TFMessage", Box::new(|ns| tf_message(10, ns))),
        ];
        let rounds = 2000;
        for (name, ty, make) in cases {
            let topic = format!("/cost_{}", name.split(' ').next().unwrap().replace('/', ""));
            let mut out = c.connect_out_bytes(&topic, ty, Options::with_capacity(2_000_000)).unwrap();
            let _input = c.connect_in_bytes(&topic, ty, Options::default()).unwrap();
            for (how, behind) in [("as they are", 0i64), ("moved", 1_500_000_000)] {
                let gid = [behind as u8 ^ 3; 16];
                let bytes = make(c.now().nanoseconds() - behind);
                // Warm: its clock known, its type read
                for _ in 0..20 {
                    out.set_from_outside(&bytes, gid, c.now().nanoseconds() - behind).unwrap();
                }
                let start = Instant::now();
                for _ in 0..rounds {
                    out.set(&bytes).unwrap();
                }
                let plain = start.elapsed() / rounds;
                let start = Instant::now();
                for _ in 0..rounds {
                    out.set_from_outside(&bytes, gid, c.now().nanoseconds() - behind).unwrap();
                }
                let outside = start.elapsed() / rounds;
                println!("{name:14} {how:12} set {plain:>10.1?}  set_from_outside {outside:>10.1?}");
            }
        }
    }

    // A look outside real time reads a writer that joined before it (D-170): also when the
    // discoverer's round for it ends between the look's take and its check of the round.
    #[test]
    fn a_writer_given_by_a_round_that_ended_after_the_take_is_read_by_the_same_look() {
        let t = TestDomain::new();
        let mut c = Component::builder("late").domain(t.domain()).build().unwrap();
        let mut input = c.connect_in_bytes("/joined", TYPE, Options::default()).unwrap();
        assert_eq!(input.raw.sources.list.len(), 0);
        let mut out = c.connect_out_bytes("/joined", TYPE, Options::with_capacity(64)).unwrap();
        out.set(&[0, 1, 0, 0, 3, 0, 0, 0]).unwrap();
        // The round ends, it gave the writer and says it caught up: as if after the take.
        crom_shm::discoverer::settle(t.domain().shm_dir(), Duration::from_secs(2));
        input.raw.sources.catch_up();
        assert_eq!(input.raw.sources.list.len(), 1, "the writer that joined before the look");
        assert!(input.take().unwrap().is_some());
    }

    // A writer without help that comes after a real-time input that asks for wait-free reads
    // was readied is not read; one with help is (D-177, MEM-01).
    #[test]
    fn a_writer_without_help_that_comes_later_is_not_read_by_a_wait_free_real_time_input() {
        let t = TestDomain::new();
        let mut c = Component::builder("rt").domain(t.domain()).build().unwrap();
        let mut input = c.connect_in_bytes("/later", TYPE, Options::default().wait_free()).unwrap();
        input.prepare_realtime().unwrap();
        let mut w = Component::builder("writers").domain(t.domain()).build().unwrap();
        let mut elastic = w.connect_out_bytes("/later", TYPE, Options::with_capacity(64)).unwrap();
        let fixed = Options { fixed: true, ..Options::with_capacity(64) };
        let mut helped = w.connect_out_bytes("/later", TYPE, fixed).unwrap();
        elastic.set(&[0, 1, 0, 0, 9, 0, 0, 0]).unwrap();
        helped.set(&[0, 1, 0, 0, 7, 0, 0, 0]).unwrap();
        let start = Instant::now();
        while input.writers() < 1 {
            input.between_cycles();
            assert!(start.elapsed() < Duration::from_secs(5), "the helped writer was never taken");
            std::thread::sleep(Duration::from_millis(2));
        }
        // A few more rounds: the elastic one stays out.
        std::thread::sleep(Duration::from_millis(50));
        input.between_cycles();
        assert_eq!(input.writers(), 1);
        assert_eq!(input.latest().unwrap().map(|(b, _)| b.to_vec()), Some(vec![0, 1, 0, 0, 7, 0, 0, 0]));
    }
}
