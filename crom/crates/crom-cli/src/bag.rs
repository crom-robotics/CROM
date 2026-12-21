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

//! `crom bag`: recording what the topics of a domain carry, and playing it back.
//!
//! The files are MCAP with the profile of ROS 2, the format `ros2 bag` writes by default:
//! what one records the other plays. The recorder reads the shared memory of the machine,
//! one thread per topic that sleeps until something is published; nothing goes through
//! the network.

use crate::{monitor, topic_records, View};
use crom::picture::Direction;
pub use crom::types::definition;
use crom::types::{Registry, Source};
use crom::{BytesIn, Component, Options};
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs::File;
use std::io::BufWriter;
use std::ops::ControlFlow;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::mpsc;
use std::time::{Duration, Instant};

/// Messages read but not written yet may take this much memory; then the topics wait.
const MAX_HELD: usize = 256 << 20;
/// How long a message waits for older ones of other topics before it is written.
const REORDER: Duration = Duration::from_millis(100);
/// How often the recorder looks for new topics, besides when a writer comes or goes.
const LOOK: Duration = Duration::from_millis(500);
/// Memory the history of one played topic may take.
const MAX_HISTORY_BYTES: usize = 16 << 20;

pub use crom_formats::mcap::*;

/// `crom bag info` of `info`, the recording in `path`, as it prints it.
pub fn report(this: &BagInfo, path: &str) -> String {
    let mut out = String::new();
    let seconds = |ns: u64| format!("{}.{:09}", ns / 1_000_000_000, ns % 1_000_000_000);
    let _ = writeln!(out, "File:      {path}");
    let _ = writeln!(out, "Size:      {}", crom_core::units::human_bytes(this.bytes));
    let _ = writeln!(out, "Duration:  {} s", seconds(this.end_ns.saturating_sub(this.start_ns)));
    let _ = writeln!(
        out,
        "Start:     {} ({})",
        crom_core::time::date_text(i64::try_from(this.start_ns).unwrap_or(i64::MAX)),
        seconds(this.start_ns)
    );
    let _ = writeln!(
        out,
        "End:       {} ({})",
        crom_core::time::date_text(i64::try_from(this.end_ns).unwrap_or(i64::MAX)),
        seconds(this.end_ns)
    );
    let _ = writeln!(out, "Messages:  {}", this.messages);
    if !this.complete {
        let _ = writeln!(out, "Cut short: the recording was not closed; this is what could be read");
    }
    let width = |f: fn(&TopicInfo) -> usize| this.topics.iter().map(f).max().unwrap_or(0);
    let (names, types) = (width(|t| t.topic.len()), width(|t| t.ros_type.len()));
    for (i, t) in this.topics.iter().enumerate() {
        let label = if i == 0 { "Topics:   " } else { "          " };
        let _ = writeln!(out, "{label} {:names$}  {:types$}  {}", t.topic, t.ros_type, t.messages);
    }
    out
}

/// The name a recording gets when none is given: `crom_bag_<date>-<time>.mcap`, in UTC.
pub fn default_name(now_ns: i64) -> String {
    format!("crom_bag_{}.mcap", crom_core::time::file_stem(now_ns))
}

/// Whether a topic is one of those tools leave out unless they are named: hidden, or a part
/// of a service or an action (`names::kind_of`).
pub fn is_hidden(topic: &str) -> bool {
    !crom::names::kind_of(topic).listed()
}

/// What `crom bag record` is asked for.
#[derive(Debug, Clone, PartialEq)]
pub struct RecordOptions {
    /// The file to write. It must not exist.
    pub out: String,
    /// The topics to record; empty with `all`.
    pub topics: Vec<String>,
    /// Every topic that is not hidden, also the ones that appear later.
    pub all: bool,
    /// Stop after this long.
    pub duration: Option<Duration>,
}

/// What was recorded of one topic.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RecordedTopic {
    /// Topic name.
    pub topic: String,
    /// Message type.
    pub ros_type: String,
    /// Messages written.
    pub messages: u64,
    /// Messages its writers published in between that were gone before they were read: a
    /// topic keeps its latest value, and its last messages only if its writer says so.
    pub missed: u64,
}

/// What `crom bag record` did.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RecordReport {
    /// The file.
    pub file: String,
    /// Messages written.
    pub messages: u64,
    /// Topic by topic.
    pub topics: Vec<RecordedTopic>,
    /// Topics that were asked for and never appeared.
    pub absent: Vec<String>,
}

impl RecordReport {
    /// As `crom bag record` prints it when it ends.
    pub fn report(&self) -> String {
        let mut out = format!("{} messages of {} topics written to {}\n", self.messages, self.topics.len(), self.file);
        let width = self.topics.iter().map(|t| t.topic.len()).max().unwrap_or(0);
        for t in &self.topics {
            let _ = write!(out, "  {:width$}  {}", t.topic, t.messages);
            if t.missed > 0 {
                let _ = write!(out, "  ({} more were gone before they could be read)", t.missed);
            }
            out.push('\n');
        }
        for topic in &self.absent {
            let _ = writeln!(out, "  {topic}  never appeared");
        }
        out
    }
}

// What a topic thread hands to the one that writes.
enum Taken {
    Message { channel: u16, seq: u64, stamp_ns: i64, writer: u64, data: Vec<u8>, arrived: Instant },
    Failed { channel: u16, why: String },
}

// Follows one topic until `done`: sleeps until something is published, takes all of it.
// Of what its writers published before the recording started (`since_ns`) and still
// keep, only the latest of each is taken: what the topic held at that moment.
fn follow(
    mut input: BytesIn,
    channel: u16,
    since_ns: i64,
    tx: &mpsc::Sender<Taken>,
    done: &AtomicBool,
    held: &AtomicUsize,
) {
    let mut before: BTreeMap<u64, Taken> = BTreeMap::new();
    loop {
        let last = done.load(Ordering::Relaxed);
        // Too much is waiting to be written: the topic waits, instead of the memory growing.
        while !last && held.load(Ordering::Relaxed) > MAX_HELD && !done.load(Ordering::Relaxed) {
            std::thread::sleep(Duration::from_millis(1));
        }
        let woken = if last { Ok(true) } else { input.wait(Duration::from_millis(100)) };
        let taken = woken.and_then(|_| {
            input.drain(|bytes, info| {
                let taken = Taken::Message {
                    channel,
                    seq: info.seq,
                    stamp_ns: info.stamp.nanoseconds(),
                    writer: info.writer,
                    data: bytes.to_vec(),
                    arrived: Instant::now(),
                };
                if info.stamp.nanoseconds() < since_ns {
                    before.insert(info.writer, taken);
                } else {
                    held.fetch_add(bytes.len(), Ordering::Relaxed);
                    let _ = tx.send(taken);
                }
            })
        });
        for (_, taken) in std::mem::take(&mut before) {
            if let Taken::Message { data, .. } = &taken {
                held.fetch_add(data.len(), Ordering::Relaxed);
            }
            let _ = tx.send(taken);
        }
        if let Err(e) = taken {
            let _ = tx.send(Taken::Failed { channel, why: e.to_string() });
            return;
        }
        if last {
            return;
        }
    }
}

// A topic that can be recorded, as the domain declares it.
struct Declared {
    ros_type: String,
    capacity: usize,
    qos: Qos,
    type_hash: String,
}

// The topics somebody else declares, on this machine or outside.
fn declared_topics(domain: &crom::Domain, own: (&str, &str)) -> Result<BTreeMap<String, Declared>, String> {
    let mut found: BTreeMap<String, Declared> = BTreeMap::new();
    let pid = std::process::id();
    let mine = |r: &crom::picture::EndpointRecord| r.pid == pid && (r.namespace.as_str(), r.node.as_str()) == own;
    for r in topic_records(domain)?.into_iter().filter(|r| !mine(r)) {
        let capacity = usize::try_from(r.capacity).unwrap_or(usize::MAX);
        let writes = r.direction == Direction::Publisher;
        let entry = found.entry(r.topic.clone()).or_insert_with(|| Declared {
            ros_type: r.ros_type.clone(),
            capacity,
            qos: Qos { depth: r.depth, reliable: r.reliable, transient_local: false },
            type_hash: r.type_hash.to_string(),
        });
        entry.capacity = entry.capacity.max(capacity);
        // What a writer says about its topic is what is kept.
        if writes {
            entry.qos = Qos { depth: r.depth, reliable: r.reliable, transient_local: r.transient_local };
        }
    }
    if let Ok(view) = View::take(domain) {
        for (topic, types) in monitor::outside_topics(&view) {
            if let (false, Some(ros_type)) = (found.contains_key(&topic), types.into_iter().next()) {
                let capacity = Options::default().capacity;
                found.insert(topic, Declared { ros_type, capacity, qos: Qos::default(), type_hash: String::new() });
            }
        }
    }
    Ok(found)
}

/// `crom bag record`: writes what the topics carry to a file until `stop` says so, or for
/// as long as the options say. `say` gets a line for each thing worth telling meanwhile.
pub fn record<S: Source, R: Source>(
    component: &mut Component<S>,
    registry: &mut Registry<R>,
    options: &RecordOptions,
    stop: &dyn Fn() -> bool,
    mut say: impl FnMut(&str),
) -> Result<RecordReport, String> {
    if options.all != options.topics.is_empty() {
        return Err("record needs either topic names or -a".to_string());
    }
    let mut named = Vec::new();
    for topic in &options.topics {
        let resolved = crom::names::resolve("/", "crom", topic).map_err(|e| e.to_string())?;
        if !named.contains(&resolved) {
            named.push(resolved);
        }
    }
    let failed = |e: std::io::Error| format!("cannot write {}: {e}", options.out);
    // Never over a recording that exists.
    let file = File::options().write(true).create_new(true).open(&options.out).map_err(failed)?;
    let library = format!("crom {}", env!("CARGO_PKG_VERSION"));
    let mut bag = BagWriter::new(BufWriter::with_capacity(1 << 20, file), &library).map_err(failed)?;

    let (done, held) = (AtomicBool::new(false), AtomicUsize::new(0));
    let (tx, rx) = mpsc::channel::<Taken>();
    // By the clock of the domain: what is recorded while a recording is played with its
    // clock is in the time of that recording.
    let clock = component.clock().clone();
    let started = (Instant::now(), u64::try_from(clock.now().nanoseconds()).unwrap_or(0));
    // Topic, type, messages, missed, the last sequence number of each writer; by channel.
    let mut topics: Vec<(RecordedTopic, BTreeMap<u64, u64>)> = Vec::new();
    let mut waiting: Vec<Taken> = Vec::new();
    let mut last_log = started.1;
    let mut looked: Option<Instant> = None;
    // Changes when a writer of this machine comes or goes: a topic is found as it appears.
    let epoch = crom::inspect::Changes::open(component.domain()).ok();
    let mut seen_epoch = None;
    let mut refused: Vec<String> = Vec::new();

    let mut write_ready = |bag: &mut BagWriter<_>,
                           waiting: &mut Vec<Taken>,
                           topics: &mut Vec<(RecordedTopic, BTreeMap<u64, u64>)>,
                           all: bool|
     -> Result<(), String> {
        let now = Instant::now();
        let is_ready = |t: &Taken| match t {
            Taken::Message { arrived, .. } => all || now.duration_since(*arrived) >= REORDER,
            Taken::Failed { .. } => true,
        };
        let (mut ready, rest): (Vec<Taken>, Vec<Taken>) = std::mem::take(waiting).into_iter().partition(is_ready);
        *waiting = rest;
        // By instant; what has the same one, by topic and number: the same file whatever
        // order the topics were read in.
        ready.sort_by_key(|t| match t {
            Taken::Message { stamp_ns, channel, seq, .. } => (*stamp_ns, *channel, *seq),
            Taken::Failed { .. } => (i64::MIN, 0, 0),
        });
        for taken in ready {
            match taken {
                Taken::Failed { channel, why } => {
                    let name = topics.get(usize::from(channel) - 1).map_or("?", |t| t.0.topic.as_str());
                    return Err(format!("cannot read {name}: {why}"));
                }
                Taken::Message { channel, seq, stamp_ns, writer, data, .. } => {
                    held.fetch_sub(data.len(), Ordering::Relaxed);
                    let stamp = u64::try_from(stamp_ns).unwrap_or(0);
                    // Never before the recording started, never back in time.
                    last_log = last_log.max(stamp);
                    bag.write(channel, seq as u32, last_log, stamp, &data).map_err(failed)?;
                    if let Some((topic, writers)) = topics.get_mut(usize::from(channel) - 1) {
                        topic.messages += 1;
                        if let Some(before) = writers.insert(writer, seq) {
                            topic.missed += seq.saturating_sub(before + 1);
                        }
                    }
                }
            }
        }
        Ok(())
    };

    let outcome = std::thread::scope(|scope| -> Result<(), String> {
        let result = (|| -> Result<(), String> {
            loop {
                let changes = epoch.as_ref().map(crom::inspect::Changes::value);
                if looked.map_or(true, |at| at.elapsed() >= LOOK) || changes != seen_epoch {
                    looked = Some(Instant::now());
                    seen_epoch = changes;
                    let own = (component.namespace().to_string(), component.name().to_string());
                    for (topic, declared) in declared_topics(component.domain(), (&own.0, &own.1))? {
                        let wanted = if options.all { !is_hidden(&topic) } else { named.contains(&topic) };
                        if !wanted || topics.iter().any(|t| t.0.topic == topic) || refused.contains(&topic) {
                            continue;
                        }
                        let reading = Options {
                            capacity: declared.capacity,
                            depth: declared.qos.depth.max(10),
                            reliable: declared.qos.reliable,
                            // What its writers still keep of their past is wanted too: a topic
                            // may be found a moment after it started to be published.
                            transient_local: true,
                            ..Options::default()
                        };
                        let input = match component.connect_in_bytes(&topic, &declared.ros_type, reading) {
                            Ok(input) => input,
                            // One topic that cannot be read does not stop the others.
                            Err(e) => {
                                say(&format!("{topic} is not recorded: {e}"));
                                refused.push(topic);
                                continue;
                            }
                        };
                        let definition = definition(registry, &declared.ros_type);
                        let type_hash = match declared.type_hash.is_empty() {
                            true => registry.hash(&declared.ros_type).map(|h| h.to_string()).unwrap_or_default(),
                            false => declared.type_hash,
                        };
                        let channel = bag
                            .add_channel(Channel {
                                topic: topic.clone(),
                                ros_type: declared.ros_type.clone(),
                                definition,
                                qos: declared.qos,
                                type_hash,
                            })
                            .map_err(failed)?;
                        say(&format!("Recording {topic} [{}]", declared.ros_type));
                        let recorded = RecordedTopic { topic, ros_type: declared.ros_type, messages: 0, missed: 0 };
                        topics.push((recorded, BTreeMap::new()));
                        let (tx, done, held) = (tx.clone(), &done, &held);
                        let since = i64::try_from(started.1).unwrap_or(i64::MAX);
                        scope.spawn(move || follow(input, channel, since, &tx, done, held));
                    }
                }
                if let Ok(taken) = rx.recv_timeout(Duration::from_millis(20)) {
                    waiting.push(taken);
                    waiting.extend(rx.try_iter());
                }
                write_ready(&mut bag, &mut waiting, &mut topics, false)?;
                if stop() || options.duration.is_some_and(|d| started.0.elapsed() >= d) {
                    return Ok(());
                }
            }
        })();
        // The topics take what is left and leave.
        done.store(true, Ordering::Relaxed);
        result
    });
    drop(tx);
    waiting.extend(rx.try_iter());
    let written = outcome.and_then(|()| write_ready(&mut bag, &mut waiting, &mut topics, true));
    let messages = bag.messages();
    // Whatever happened, what was written is a recording that can be read.
    bag.finish().map_err(failed)?;
    written?;
    let absent = named.into_iter().filter(|n| !topics.iter().any(|t| t.0.topic == *n)).collect();
    Ok(RecordReport { file: options.out.clone(), messages, topics: topics.into_iter().map(|t| t.0).collect(), absent })
}

/// What `crom bag play` is asked for.
#[derive(Debug, Clone, PartialEq)]
pub struct PlayOptions {
    /// The recording.
    pub file: String,
    /// How fast: 1 is as it was recorded, 2 twice as fast.
    pub rate: f64,
    /// Start again when it ends, until told to stop.
    pub looping: bool,
    /// How long after its topics appear the first message is published, so that whoever
    /// wants them is connected.
    pub delay: Duration,
    /// Only these topics; empty for all of them.
    pub topics: Vec<String>,
    /// Drive the clock of the domain with the time of the recording: for every
    /// component, "now" is the instant that is being played.
    pub clock: bool,
    /// Drive the clock step by step, in lockstep with the components: the cycles due
    /// at an instant run one at a time, always in the same order, before time goes on.
    /// Playing the recording again gives them the same again, bit by bit.
    pub lockstep: bool,
}

/// What `crom bag play` did.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PlayReport {
    /// Messages published.
    pub messages: u64,
    /// Topics published.
    pub topics: usize,
    /// Times the recording was played to its end.
    pub passes: u64,
}

/// The topic simulated time is told on, for the nodes of ROS 2 that follow it.
const CLOCK_TOPIC: &str = "/clock";
const CLOCK_TYPE: &str = "rosgraph_msgs/msg/Clock";
/// How often, on the wall, the time of the recording is told on `/clock`.
const CLOCK_PERIOD: Duration = Duration::from_millis(10);

// A `rosgraph_msgs/msg/Clock` that says `now_ns`.
fn clock_message(now_ns: i64) -> [u8; 12] {
    let mut message = [0u8; 12];
    message[..4].copy_from_slice(&crom::cdr::HEADER_LE);
    let (seconds, nanoseconds) = crom::ns_to_msg(now_ns);
    message[4..8].copy_from_slice(&seconds.to_le_bytes());
    message[8..].copy_from_slice(&nanoseconds.to_le_bytes());
    message
}

// The time of a recording that is played: the clock of the domain, and `/clock`.
struct Replayed {
    driver: crom::ClockDriver,
    clock: crom::Clock,
    told: Option<crom::BytesOut>,
}

impl Replayed {
    // Sleeps until the clock says `until_ns`, telling the time meanwhile; false if told
    // to stop first.
    fn sleep_until(&mut self, until_ns: i64, stop: &dyn Fn() -> bool) -> Result<bool, String> {
        loop {
            if stop() {
                return Ok(false);
            }
            let now = self.clock.now().nanoseconds();
            if let Some(told) = &mut self.told {
                // Nobody listening is no reason to stop playing.
                let _ = told.set(&clock_message(now));
            }
            if now >= until_ns {
                return Ok(true);
            }
            self.clock.sleep_until(crom::Time::from_nanoseconds(until_ns), CLOCK_PERIOD).map_err(|e| e.to_string())?;
        }
    }
}

// Sleeps until `until`; false if told to stop first.
fn sleep_until(until: Instant, stop: &dyn Fn() -> bool) -> bool {
    loop {
        if stop() {
            return false;
        }
        let now = Instant::now();
        if now >= until {
            return true;
        }
        std::thread::sleep((until - now).min(Duration::from_millis(50)));
    }
}

/// `crom bag play`: publishes the messages of a recording with the pace they were
/// recorded at, until it ends or `stop` says so.
pub fn play<S: Source>(
    component: &mut Component<S>,
    options: &PlayOptions,
    stop: &dyn Fn() -> bool,
    mut say: impl FnMut(&str),
) -> Result<PlayReport, String> {
    if !(options.rate.is_finite() && options.rate > 0.0) {
        return Err("the rate must be more than zero".to_string());
    }
    let mut only = Vec::new();
    for topic in &options.topics {
        only.push(crom::names::resolve("/", "crom", topic).map_err(|e| e.to_string())?);
    }
    let found = info(&options.file)?;
    if let Some(missing) = only.iter().find(|name| !found.topics.iter().any(|t| t.topic == **name)) {
        return Err(format!("{} has no topic {missing}", options.file));
    }
    // One output per topic that is played; `None` for the ones that are not.
    let mut outputs = Vec::new();
    for t in &found.topics {
        let chosen = (only.is_empty() || only.contains(&t.topic)) && t.messages > 0;
        if chosen && options.clock && t.topic == CLOCK_TOPIC {
            say("/clock of the recording is not played: the time is told as it is played");
            outputs.push(None);
            continue;
        }
        if chosen && t.encoding != "cdr" {
            say(&format!("{} is not played: its messages are encoded as '{}'", t.topic, t.encoding));
        }
        if !chosen || t.encoding != "cdr" {
            outputs.push(None);
            continue;
        }
        let capacity = t.largest.max(64);
        // Not the depth it was announced with: messages recorded in a burst are played in one.
        let history = (MAX_HISTORY_BYTES / capacity).min(256) as u32;
        let writing = Options {
            capacity,
            depth: t.qos.depth,
            reliable: t.qos.reliable,
            transient_local: t.qos.transient_local,
            // What a reader of this machine drains is all of it, also when it comes in bursts.
            history: if t.qos.depth > 1 { history } else { 0 },
            ..Options::default()
        };
        let output = component
            .connect_out_bytes(&t.topic, &t.ros_type, writing)
            .map_err(|e| format!("cannot publish {}: {e}", t.topic))?;
        say(&format!("Playing {} [{}]: {} messages", t.topic, t.ros_type, t.messages));
        outputs.push(Some(output));
    }
    let topics = outputs.iter().filter(|o| o.is_some()).count();
    let mut report = PlayReport { messages: 0, topics, passes: 0 };
    if topics == 0 {
        return Ok(report);
    }
    let start_ns = i64::try_from(found.start_ns).unwrap_or(i64::MAX);
    let taken = "the clock of the domain already has a source: a simulator, or another recording";
    // Where the type of `/clock` is not installed, only the components follow.
    let tell_clock = |component: &mut Component<S>, say: &mut dyn FnMut(&str)| {
        let told = component.connect_out_bytes(CLOCK_TOPIC, CLOCK_TYPE, Options::with_capacity(64)).ok();
        if told.is_none() {
            say("/clock is not published: rosgraph_msgs is not installed");
        }
        told
    };
    // The time of the recording, standing still at its first instant until it starts.
    let mut replayed = match options.clock && !options.lockstep {
        false => None,
        true => {
            let domain = component.domain().clone();
            let driver = crom::ClockDriver::claim(
                &domain,
                crom::ClockSource::Replay,
                crom::Time::from_nanoseconds(start_ns),
                0.0,
            )
            .map_err(|e| e.to_string())?
            .ok_or(taken)?;
            let told = tell_clock(component, &mut say);
            say("The clock of the domain follows the recording");
            Some(Replayed { driver, clock: component.clock().clone(), told })
        }
    };
    // Or step by step, waiting for the cycles of every component at each instant.
    let mut locked = match options.lockstep {
        false => None,
        true => {
            let domain = component.domain().clone();
            let lockstep =
                crom::Lockstep::claim(&domain, crom::ClockSource::Replay, crom::Time::from_nanoseconds(start_ns))
                    .map_err(|e| e.to_string())?
                    .ok_or(taken)?;
            let told = tell_clock(component, &mut say);
            say("The clock of the domain follows the recording, in lockstep with the components");
            Some((lockstep, told))
        }
    };
    if !sleep_until(Instant::now() + options.delay, stop) {
        return Ok(report);
    }
    loop {
        let begun = Instant::now();
        let mut stopped = false;
        if let Some(replayed) = &replayed {
            // From its first instant, at its pace: again when it is played again.
            replayed.driver.reset(crom::Time::from_nanoseconds(start_ns), options.rate);
        }
        if let Some((lockstep, _)) = &mut locked {
            lockstep.reset(crom::Time::from_nanoseconds(start_ns));
        }
        // In lockstep: lets the cycles due at the instant the clock stands at run, and
        // then the ones due before `until`, each at its instant; then moves the clock
        // there. Never faster than the pace asked for. False if told to stop.
        let step_to = |locked: &mut (crom::Lockstep, Option<crom::BytesOut>), until: i64| -> Result<bool, String> {
            let (lockstep, told) = locked;
            loop {
                let due = lockstep.run_due(stop).map_err(|e| e.to_string())?;
                if stop() {
                    return Ok(false);
                }
                let next = due.map(crom::Time::nanoseconds).filter(|due| *due < until).unwrap_or(until);
                if next <= lockstep.now().nanoseconds() {
                    return Ok(true);
                }
                let after = next.saturating_sub(start_ns) as f64 / options.rate;
                if !sleep_until(begun + Duration::from_nanos(after as u64), stop) {
                    return Ok(false);
                }
                lockstep.advance(crom::Time::from_nanoseconds(next));
                if let Some(told) = told {
                    let _ = told.set(&clock_message(next));
                }
                if next == until {
                    return Ok(true);
                }
            }
        };
        read_file(&options.file, |record| {
            let Record::Message { channel, log_ns, data, .. } = record else {
                return Ok(ControlFlow::Continue(()));
            };
            let Some(output) = found.topic_of(channel).and_then(|place| outputs.get_mut(place)?.as_mut()) else {
                return Ok(ControlFlow::Continue(()));
            };
            let instant = i64::try_from(log_ns).unwrap_or(i64::MAX);
            let after = log_ns.saturating_sub(found.start_ns) as f64 / options.rate;
            let reached = match (&mut locked, &mut replayed) {
                // What belongs to an instant is published before its cycles run.
                (Some(locked), _) if instant > locked.0.now().nanoseconds() => step_to(locked, instant)?,
                (Some(_), _) => true,
                // Each message at its instant of the clock it drives.
                (None, Some(replayed)) => replayed.sleep_until(instant, stop)?,
                (None, None) => sleep_until(begun + Duration::from_nanos(after as u64), stop),
            };
            if !reached {
                stopped = true;
                return Ok(ControlFlow::Break(()));
            }
            output.set(data).map_err(|e| format!("cannot publish on {}: {e}", output.topic()))?;
            report.messages += 1;
            Ok(ControlFlow::Continue(()))
        })?;
        if let (Some(locked), false) = (&mut locked, stopped) {
            // The cycles of the last instant see its messages too.
            let last = locked.0.now().nanoseconds();
            stopped = !step_to(locked, last)?;
        }
        if stopped {
            return Ok(report);
        }
        report.passes += 1;
        if !options.looping {
            return Ok(report);
        }
    }
}
