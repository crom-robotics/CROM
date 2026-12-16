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
use crom::{BytesIn, Component, Options};
use crom_core::endpoint::Direction;
use crom_idl::{InterfaceKind, Registry, Source, TypeName};
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs::File;
use std::io::{BufReader, BufWriter, Read, Write};
use std::ops::ControlFlow;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::mpsc;
use std::time::{Duration, Instant};

/// How an MCAP file starts and ends.
pub const MAGIC: [u8; 8] = [0x89, b'M', b'C', b'A', b'P', b'0', b'\r', b'\n'];

const OP_HEADER: u8 = 1;
const OP_FOOTER: u8 = 2;
const OP_SCHEMA: u8 = 3;
const OP_CHANNEL: u8 = 4;
const OP_MESSAGE: u8 = 5;
const OP_CHUNK: u8 = 6;
const OP_STATISTICS: u8 = 11;
const OP_SUMMARY_OFFSET: u8 = 14;
const OP_DATA_END: u8 = 15;

/// Largest chunk read into memory.
const MAX_CHUNK: u64 = 1 << 31;
/// Messages read but not written yet may take this much memory; then the topics wait.
const MAX_HELD: usize = 256 << 20;
/// How long a message waits for older ones of other topics before it is written.
const REORDER: Duration = Duration::from_millis(100);
/// How often the recorder looks for new topics, besides when a writer comes or goes.
const LOOK: Duration = Duration::from_millis(500);
/// Memory the history of one played topic may take.
const MAX_HISTORY_BYTES: usize = 16 << 20;

/// How a topic is published, as far as a recording keeps it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Qos {
    /// History depth.
    pub depth: u32,
    /// Reliable, or best effort.
    pub reliable: bool,
    /// Whether late readers get what was published before.
    pub transient_local: bool,
}

impl Default for Qos {
    fn default() -> Self {
        Qos { depth: 10, reliable: true, transient_local: false }
    }
}

impl Qos {
    /// As `ros2 bag` writes the profiles a topic was offered with.
    pub fn to_yaml(&self) -> String {
        const FOREVER: &str = "sec: 9223372036\n    nsec: 854775807";
        format!(
            "- history: keep_last\n  depth: {}\n  reliability: {}\n  durability: {}\n  deadline:\n    {FOREVER}\n  \
             lifespan:\n    {FOREVER}\n  liveliness: automatic\n  liveliness_lease_duration:\n    {FOREVER}\n  \
             avoid_ros_namespace_conventions: false",
            self.depth,
            if self.reliable { "reliable" } else { "best_effort" },
            if self.transient_local { "transient_local" } else { "volatile" },
        )
    }

    /// From the profiles a recording keeps: the first one, by name or by the numbers older
    /// versions of ROS 2 wrote. What is not said is the default.
    pub fn from_yaml(text: &str) -> Self {
        let mut qos = Qos::default();
        let mut seen = [false; 3];
        for line in text.lines() {
            let line = line.trim().trim_start_matches("- ");
            let Some((key, value)) = line.split_once(':') else { continue };
            let value = value.trim();
            match key.trim() {
                "depth" if !seen[0] => {
                    seen[0] = true;
                    qos.depth = value.parse().unwrap_or(qos.depth);
                }
                "reliability" if !seen[1] => {
                    seen[1] = true;
                    qos.reliable = !matches!(value, "best_effort" | "2");
                }
                "durability" if !seen[2] => {
                    seen[2] = true;
                    qos.transient_local = matches!(value, "transient_local" | "1");
                }
                _ => {}
            }
        }
        qos
    }
}

/// A topic of a recording.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Channel {
    /// Topic name.
    pub topic: String,
    /// Message type, `pkg/msg/Name`.
    pub ros_type: String,
    /// The definition of the type and of the types it contains, as `ros2 bag` writes it;
    /// empty if it is not known.
    pub definition: String,
    /// How it was published.
    pub qos: Qos,
    /// Type hash (`RIHS01_...`); empty if it is not known.
    pub type_hash: String,
}

fn put_str(out: &mut Vec<u8>, text: &str) {
    out.extend_from_slice(&(text.len() as u32).to_le_bytes());
    out.extend_from_slice(text.as_bytes());
}

/// Writes an MCAP file: schemas, channels and messages, then the summary `ros2 bag info`
/// reads.
#[derive(Debug)]
pub struct BagWriter<W: Write> {
    out: W,
    at: u64,
    // Type name and definition of each schema; its id is its place plus one.
    schemas: Vec<(String, String)>,
    // Each channel, with how many messages it has; its id is its place plus one.
    channels: Vec<(Channel, u16, u64)>,
    messages: u64,
    first_ns: u64,
    last_ns: u64,
    scratch: Vec<u8>,
}

impl<W: Write> BagWriter<W> {
    /// Starts a file; `library` says who writes it.
    pub fn new(out: W, library: &str) -> std::io::Result<Self> {
        let mut writer = BagWriter {
            out,
            at: 0,
            schemas: Vec::new(),
            channels: Vec::new(),
            messages: 0,
            first_ns: u64::MAX,
            last_ns: 0,
            scratch: Vec::new(),
        };
        writer.raw(&MAGIC)?;
        let mut body = Vec::new();
        put_str(&mut body, "ros2");
        put_str(&mut body, library);
        writer.record(OP_HEADER, &body)?;
        Ok(writer)
    }

    fn raw(&mut self, bytes: &[u8]) -> std::io::Result<()> {
        self.out.write_all(bytes)?;
        self.at += bytes.len() as u64;
        Ok(())
    }

    fn record(&mut self, op: u8, body: &[u8]) -> std::io::Result<()> {
        self.raw(&[op])?;
        self.raw(&(body.len() as u64).to_le_bytes())?;
        self.raw(body)
    }

    fn schema_body(id: u16, name: &str, definition: &str) -> Vec<u8> {
        let mut body = id.to_le_bytes().to_vec();
        put_str(&mut body, name);
        put_str(&mut body, "ros2msg");
        put_str(&mut body, definition);
        body
    }

    fn channel_body(id: u16, schema: u16, channel: &Channel) -> Vec<u8> {
        let mut body = id.to_le_bytes().to_vec();
        body.extend_from_slice(&schema.to_le_bytes());
        put_str(&mut body, &channel.topic);
        put_str(&mut body, "cdr");
        let mut metadata = Vec::new();
        put_str(&mut metadata, "offered_qos_profiles");
        put_str(&mut metadata, &channel.qos.to_yaml());
        if !channel.type_hash.is_empty() {
            put_str(&mut metadata, "topic_type_hash");
            put_str(&mut metadata, &channel.type_hash);
        }
        body.extend_from_slice(&(metadata.len() as u32).to_le_bytes());
        body.extend_from_slice(&metadata);
        body
    }

    /// Adds a topic; returns the number its messages are written with.
    pub fn add_channel(&mut self, channel: Channel) -> std::io::Result<u16> {
        if self.channels.len() >= usize::from(u16::MAX) - 1 {
            return Err(std::io::Error::new(std::io::ErrorKind::InvalidInput, "too many topics for one file"));
        }
        let schema = match self.schemas.iter().position(|(name, _)| *name == channel.ros_type) {
            Some(found) => found as u16 + 1,
            None => {
                let id = self.schemas.len() as u16 + 1;
                self.record(OP_SCHEMA, &Self::schema_body(id, &channel.ros_type, &channel.definition))?;
                self.schemas.push((channel.ros_type.clone(), channel.definition.clone()));
                id
            }
        };
        let id = self.channels.len() as u16 + 1;
        self.record(OP_CHANNEL, &Self::channel_body(id, schema, &channel))?;
        self.channels.push((channel, schema, 0));
        Ok(id)
    }

    /// Writes a message of a channel given by [`BagWriter::add_channel`].
    pub fn write(&mut self, channel: u16, seq: u32, log_ns: u64, publish_ns: u64, data: &[u8]) -> std::io::Result<()> {
        let Some(entry) = usize::from(channel).checked_sub(1).and_then(|i| self.channels.get_mut(i)) else {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidInput,
                "a message of a topic that was not added",
            ));
        };
        entry.2 += 1;
        self.messages += 1;
        self.first_ns = self.first_ns.min(log_ns);
        self.last_ns = self.last_ns.max(log_ns);
        let mut head = std::mem::take(&mut self.scratch);
        head.clear();
        head.push(OP_MESSAGE);
        head.extend_from_slice(&(22 + data.len() as u64).to_le_bytes());
        head.extend_from_slice(&channel.to_le_bytes());
        head.extend_from_slice(&seq.to_le_bytes());
        head.extend_from_slice(&log_ns.to_le_bytes());
        head.extend_from_slice(&publish_ns.to_le_bytes());
        let done = self.raw(&head).and_then(|()| self.raw(data));
        self.scratch = head;
        done
    }

    /// Messages written so far.
    pub fn messages(&self) -> u64 {
        self.messages
    }

    /// Hands what was written to the system.
    pub fn flush(&mut self) -> std::io::Result<()> {
        self.out.flush()
    }

    /// Ends the file: the summary and the footer. Returns what was written into.
    pub fn finish(mut self) -> std::io::Result<W> {
        self.record(OP_DATA_END, &0u32.to_le_bytes())?;
        let summary_start = self.at;
        let mut groups = Vec::new();
        let schemas = std::mem::take(&mut self.schemas);
        if !schemas.is_empty() {
            let start = self.at;
            for (i, (name, definition)) in schemas.iter().enumerate() {
                self.record(OP_SCHEMA, &Self::schema_body(i as u16 + 1, name, definition))?;
            }
            groups.push((OP_SCHEMA, start, self.at - start));
        }
        let channels = std::mem::take(&mut self.channels);
        if !channels.is_empty() {
            let start = self.at;
            for (i, (channel, schema, _)) in channels.iter().enumerate() {
                self.record(OP_CHANNEL, &Self::channel_body(i as u16 + 1, *schema, channel))?;
            }
            groups.push((OP_CHANNEL, start, self.at - start));
        }
        let start = self.at;
        let mut body = self.messages.to_le_bytes().to_vec();
        body.extend_from_slice(&(schemas.len() as u16).to_le_bytes());
        body.extend_from_slice(&(channels.len() as u32).to_le_bytes());
        // No attachments, no metadata, no chunks.
        body.extend_from_slice(&[0u8; 12]);
        body.extend_from_slice(&(if self.messages == 0 { 0 } else { self.first_ns }).to_le_bytes());
        body.extend_from_slice(&self.last_ns.to_le_bytes());
        body.extend_from_slice(&(channels.len() as u32 * 10).to_le_bytes());
        for (i, (_, _, count)) in channels.iter().enumerate() {
            body.extend_from_slice(&(i as u16 + 1).to_le_bytes());
            body.extend_from_slice(&count.to_le_bytes());
        }
        self.record(OP_STATISTICS, &body)?;
        groups.push((OP_STATISTICS, start, self.at - start));
        let offsets_start = self.at;
        for (op, start, length) in groups {
            let mut body = vec![op];
            body.extend_from_slice(&start.to_le_bytes());
            body.extend_from_slice(&length.to_le_bytes());
            self.record(OP_SUMMARY_OFFSET, &body)?;
        }
        let mut footer = summary_start.to_le_bytes().to_vec();
        footer.extend_from_slice(&offsets_start.to_le_bytes());
        // No checksum of the summary.
        footer.extend_from_slice(&0u32.to_le_bytes());
        self.record(OP_FOOTER, &footer)?;
        self.raw(&MAGIC)?;
        self.out.flush()?;
        Ok(self.out)
    }
}

/// What a recording holds, as it is read.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Record<'a> {
    /// A message type.
    Schema {
        /// Its number in this file; 0 is "no schema".
        id: u16,
        /// Type name.
        name: &'a str,
        /// How `data` describes it (`ros2msg`).
        encoding: &'a str,
        /// The description.
        data: &'a [u8],
    },
    /// A topic.
    Channel {
        /// Its number in this file.
        id: u16,
        /// The number of its schema.
        schema: u16,
        /// Topic name.
        topic: &'a str,
        /// How its messages are encoded (`cdr`).
        encoding: &'a str,
        /// What else is said about it.
        metadata: Vec<(&'a str, &'a str)>,
    },
    /// A message.
    Message {
        /// The number of its channel.
        channel: u16,
        /// Sequence number given by whoever recorded it.
        seq: u32,
        /// When it was recorded, nanoseconds since the Unix epoch.
        log_ns: u64,
        /// When it was published.
        publish_ns: u64,
        /// The message.
        data: &'a [u8],
    },
}

// A place in the body of a record.
struct Cursor<'a>(&'a [u8]);

impl<'a> Cursor<'a> {
    fn bytes(&mut self, n: usize) -> Result<&'a [u8], String> {
        if n > self.0.len() {
            return Err("a record is shorter than what it says it holds".to_string());
        }
        let (head, rest) = self.0.split_at(n);
        self.0 = rest;
        Ok(head)
    }
    fn u8(&mut self) -> Result<u8, String> {
        Ok(self.bytes(1)?[0])
    }
    fn u16(&mut self) -> Result<u16, String> {
        Ok(u16::from_le_bytes(self.bytes(2)?.try_into().unwrap_or_default()))
    }
    fn u32(&mut self) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.bytes(4)?.try_into().unwrap_or_default()))
    }
    fn u64(&mut self) -> Result<u64, String> {
        Ok(u64::from_le_bytes(self.bytes(8)?.try_into().unwrap_or_default()))
    }
    fn str(&mut self) -> Result<&'a str, String> {
        let n = self.u32()? as usize;
        std::str::from_utf8(self.bytes(n)?).map_err(|_| "a text of a record is not UTF-8".to_string())
    }
}

type Sink<'s> = dyn FnMut(Record<'_>) -> Result<ControlFlow<()>, String> + 's;

// One record that is not a chunk; the ones that say nothing to a reader are skipped.
fn one(op: u8, body: &[u8], sink: &mut Sink<'_>) -> Result<ControlFlow<()>, String> {
    let mut c = Cursor(body);
    match op {
        OP_SCHEMA => {
            let (id, name, encoding) = (c.u16()?, c.str()?, c.str()?);
            let n = c.u32()? as usize;
            sink(Record::Schema { id, name, encoding, data: c.bytes(n)? })
        }
        OP_CHANNEL => {
            let (id, schema, topic, encoding) = (c.u16()?, c.u16()?, c.str()?, c.str()?);
            let n = c.u32()? as usize;
            let mut pairs = Cursor(c.bytes(n)?);
            let mut metadata = Vec::new();
            while !pairs.0.is_empty() {
                metadata.push((pairs.str()?, pairs.str()?));
            }
            sink(Record::Channel { id, schema, topic, encoding, metadata })
        }
        OP_MESSAGE => {
            let (channel, seq, log_ns, publish_ns) = (c.u16()?, c.u32()?, c.u64()?, c.u64()?);
            sink(Record::Message { channel, seq, log_ns, publish_ns, data: c.0 })
        }
        _ => Ok(ControlFlow::Continue(())),
    }
}

// The records a chunk holds.
fn chunk(body: &[u8], sink: &mut Sink<'_>) -> Result<ControlFlow<()>, String> {
    let mut c = Cursor(body);
    let (_start, _end, _size, _crc, compression) = (c.u64()?, c.u64()?, c.u64()?, c.u32()?, c.str()?);
    if !compression.is_empty() {
        return Err(format!(
            "this recording is compressed with {compression}, which is not read yet: \
             `ros2 bag convert` writes it without compression"
        ));
    }
    let n = usize::try_from(c.u64()?).map_err(|_| "a chunk is too large".to_string())?;
    let mut inside = Cursor(c.bytes(n)?);
    while !inside.0.is_empty() {
        let op = inside.u8()?;
        let n = usize::try_from(inside.u64()?).map_err(|_| "a record is too large".to_string())?;
        let body = inside.bytes(n)?;
        // A chunk does not hold chunks.
        if op != OP_CHUNK && one(op, body, sink)?.is_break() {
            return Ok(ControlFlow::Break(()));
        }
    }
    Ok(ControlFlow::Continue(()))
}

// Fills `buffer`; false if the input ends first.
fn fill(input: &mut impl Read, buffer: &mut [u8]) -> std::io::Result<bool> {
    let mut got = 0;
    while got < buffer.len() {
        match input.read(&mut buffer[got..]) {
            Ok(0) => return Ok(false),
            Ok(n) => got += n,
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {}
            Err(e) => return Err(e),
        }
    }
    Ok(true)
}

/// Reads a recording of `size` bytes from start to end, handing every schema, channel and
/// message to `sink`, which says whether to go on. Returns whether the file is whole: a
/// recording that was cut short (the recorder was killed) is read up to where it reaches.
pub fn read_records(
    mut input: impl Read,
    size: u64,
    mut sink: impl FnMut(Record<'_>) -> Result<ControlFlow<()>, String>,
) -> Result<bool, String> {
    let failed = |e: std::io::Error| format!("cannot read the recording: {e}");
    let mut magic = [0u8; 8];
    if !fill(&mut input, &mut magic).map_err(failed)? || magic != MAGIC {
        return Err("this is not an MCAP file".to_string());
    }
    let mut at = 8u64;
    let mut body = Vec::new();
    loop {
        let mut head = [0u8; 9];
        if !fill(&mut input, &mut head).map_err(failed)? {
            return Ok(false);
        }
        at += 9;
        let op = head[0];
        let length = u64::from_le_bytes(head[1..].try_into().unwrap_or_default());
        // What is left of the file cannot hold it: the recording was cut here.
        if length > size.saturating_sub(at) {
            return Ok(false);
        }
        if op == OP_CHUNK && length > MAX_CHUNK {
            return Err(format!("a chunk of {length} bytes is more than this reader takes"));
        }
        let wanted = matches!(op, OP_SCHEMA | OP_CHANNEL | OP_MESSAGE | OP_CHUNK);
        if wanted {
            body.resize(usize::try_from(length).map_err(|_| "a record is too large".to_string())?, 0);
            if !fill(&mut input, &mut body).map_err(failed)? {
                return Ok(false);
            }
        } else {
            let skipped = std::io::copy(&mut (&mut input).take(length), &mut std::io::sink()).map_err(failed)?;
            if skipped < length {
                return Ok(false);
            }
        }
        at += length;
        let flow = match op {
            OP_FOOTER => return Ok(true),
            // What follows is a summary of what was read.
            OP_DATA_END => return Ok(true),
            OP_CHUNK => chunk(&body, &mut sink)?,
            _ if wanted => one(op, &body, &mut sink)?,
            _ => ControlFlow::Continue(()),
        };
        if flow.is_break() {
            return Ok(true);
        }
    }
}

/// Reads the recording in `path`. See [`read_records`].
pub fn read_file(path: &str, sink: impl FnMut(Record<'_>) -> Result<ControlFlow<()>, String>) -> Result<bool, String> {
    let file = File::open(path).map_err(|e| format!("cannot open {path}: {e}"))?;
    let size = file.metadata().map_err(|e| format!("cannot read {path}: {e}"))?.len();
    read_records(BufReader::with_capacity(1 << 20, file), size, sink).map_err(|e| format!("{path}: {e}"))
}

/// A topic of a recording, and what it holds.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TopicInfo {
    /// Topic name.
    pub topic: String,
    /// Message type.
    pub ros_type: String,
    /// How its messages are encoded.
    pub encoding: String,
    /// How it was published.
    pub qos: Qos,
    /// How many messages.
    pub messages: u64,
    /// The largest one, in bytes.
    pub largest: usize,
}

/// What a recording holds.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct BagInfo {
    /// Size of the file.
    pub bytes: u64,
    /// False for a recording that was cut short.
    pub complete: bool,
    /// How many messages.
    pub messages: u64,
    /// When the first one was recorded; 0 without messages.
    pub start_ns: u64,
    /// When the last one was recorded.
    pub end_ns: u64,
    /// Its topics, in the order they appear.
    pub topics: Vec<TopicInfo>,
    // Which topic each channel of the file is.
    channels: BTreeMap<u16, usize>,
}

impl BagInfo {
    /// The topic a channel of the file belongs to.
    pub fn topic_of(&self, channel: u16) -> Option<usize> {
        self.channels.get(&channel).copied()
    }

    /// As `crom bag info` prints it.
    pub fn report(&self, path: &str) -> String {
        let mut out = String::new();
        let seconds = |ns: u64| format!("{}.{:09}", ns / 1_000_000_000, ns % 1_000_000_000);
        let _ = writeln!(out, "File:      {path}");
        let _ = writeln!(out, "Size:      {}", size_text(self.bytes));
        let _ = writeln!(out, "Duration:  {} s", seconds(self.end_ns.saturating_sub(self.start_ns)));
        let _ = writeln!(out, "Start:     {} ({})", date_text(self.start_ns), seconds(self.start_ns));
        let _ = writeln!(out, "End:       {} ({})", date_text(self.end_ns), seconds(self.end_ns));
        let _ = writeln!(out, "Messages:  {}", self.messages);
        if !self.complete {
            let _ = writeln!(out, "Cut short: the recording was not closed; this is what could be read");
        }
        let width = |f: fn(&TopicInfo) -> usize| self.topics.iter().map(f).max().unwrap_or(0);
        let (names, types) = (width(|t| t.topic.len()), width(|t| t.ros_type.len()));
        for (i, t) in self.topics.iter().enumerate() {
            let label = if i == 0 { "Topics:   " } else { "          " };
            let _ = writeln!(out, "{label} {:names$}  {:types$}  {}", t.topic, t.ros_type, t.messages);
        }
        out
    }
}

fn size_text(bytes: u64) -> String {
    match bytes {
        b if b < 1024 => format!("{b} B"),
        b if b < 1 << 20 => format!("{:.1} KiB", b as f64 / 1024.0),
        b if b < 1 << 30 => format!("{:.1} MiB", b as f64 / f64::from(1u32 << 20)),
        b => format!("{:.1} GiB", b as f64 / f64::from(1u32 << 30)),
    }
}

// Year, month, day, hour, minute and second of an instant, in UTC.
fn civil(ns: u64) -> (i64, i64, i64, u64, u64, u64) {
    let seconds = ns / 1_000_000_000;
    let (days, rest) = ((seconds / 86_400) as i64, seconds % 86_400);
    // Days since 1970 to a date of the Gregorian calendar.
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let (day, month) = (doy - (153 * mp + 2) / 5 + 1, if mp < 10 { mp + 3 } else { mp - 9 });
    let year = yoe + era * 400 + i64::from(month <= 2);
    (year, month, day, rest / 3600, rest % 3600 / 60, rest % 60)
}

pub(crate) fn date_text(ns: u64) -> String {
    let (y, mo, d, h, mi, s) = civil(ns);
    format!("{y:04}-{mo:02}-{d:02} {h:02}:{mi:02}:{s:02} UTC")
}

/// The name a recording gets when none is given: `crom_bag_<date>-<time>.mcap`, in UTC.
pub fn default_name(now_ns: u64) -> String {
    let (y, mo, d, h, mi, s) = civil(now_ns);
    format!("crom_bag_{y:04}_{mo:02}_{d:02}-{h:02}_{mi:02}_{s:02}.mcap")
}

/// `crom bag info`: what the recording in `path` holds, by reading all of it.
pub fn info(path: &str) -> Result<BagInfo, String> {
    let mut found = BagInfo { start_ns: u64::MAX, ..BagInfo::default() };
    let mut schemas: BTreeMap<u16, String> = BTreeMap::new();
    let complete = read_file(path, |record| {
        match record {
            Record::Schema { id, name, .. } => {
                schemas.insert(id, name.to_string());
            }
            Record::Channel { id, schema, topic, encoding, metadata } => {
                let ros_type = schemas.get(&schema).cloned().unwrap_or_default();
                let place = match found.topics.iter().position(|t| t.topic == topic && t.ros_type == ros_type) {
                    Some(place) => place,
                    None => {
                        let qos = metadata.iter().find(|(key, _)| *key == "offered_qos_profiles");
                        found.topics.push(TopicInfo {
                            topic: topic.to_string(),
                            ros_type,
                            encoding: encoding.to_string(),
                            qos: qos.map_or_else(Qos::default, |(_, text)| Qos::from_yaml(text)),
                            messages: 0,
                            largest: 0,
                        });
                        found.topics.len() - 1
                    }
                };
                found.channels.insert(id, place);
            }
            Record::Message { channel, log_ns, data, .. } => {
                // A message of a channel nobody described cannot be played: it is not counted.
                if let Some(topic) = found.channels.get(&channel).and_then(|place| found.topics.get_mut(*place)) {
                    topic.messages += 1;
                    topic.largest = topic.largest.max(data.len());
                    found.messages += 1;
                    found.start_ns = found.start_ns.min(log_ns);
                    found.end_ns = found.end_ns.max(log_ns);
                }
            }
        }
        Ok(ControlFlow::Continue(()))
    })?;
    found.complete = complete;
    found.bytes = std::fs::metadata(path).map_or(0, |m| m.len());
    if found.messages == 0 {
        found.start_ns = 0;
    }
    Ok(found)
}

/// The definition of a message type and of the types it contains, as `ros2 bag` keeps
/// it; empty if the type is not installed.
pub fn definition<S: Source>(registry: &mut Registry<S>, ros_type: &str) -> String {
    let text = |registry: &Registry<S>, full: &str| {
        let name = TypeName::parse(full).ok()?;
        registry.source().read(&name.package, InterfaceKind::Msg, &name.name)
    };
    let Some(mut out) = text(registry, ros_type) else { return String::new() };
    let Ok(description) = registry.description(ros_type) else { return out };
    for nested in &description.referenced_type_descriptions {
        let Some(body) = text(registry, &nested.type_name) else { continue };
        if !out.ends_with('\n') {
            out.push('\n');
        }
        let _ = write!(out, "{}\nMSG: {}\n{body}", "=".repeat(80), nested.type_name.replacen("/msg/", "/", 1));
    }
    out
}

/// Whether a topic is one of those tools leave out unless they are named: a part of its
/// name starts with an underscore.
pub fn is_hidden(topic: &str) -> bool {
    topic.split('/').any(|part| part.starts_with('_'))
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
                    stamp_ns: info.stamp.nanos(),
                    writer: info.writer,
                    data: bytes.to_vec(),
                    arrived: Instant::now(),
                };
                if info.stamp.nanos() < since_ns {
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
    let mine = |r: &crom_core::endpoint::EndpointRecord| r.pid == pid && (r.namespace.as_str(), r.node.as_str()) == own;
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
        let resolved = crom_core::names::resolve("/", "crom", topic).map_err(|e| e.to_string())?;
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
    let started = (Instant::now(), u64::try_from(clock.now().nanos()).unwrap_or(0));
    // Topic, type, messages, missed, the last sequence number of each writer; by channel.
    let mut topics: Vec<(RecordedTopic, BTreeMap<u64, u64>)> = Vec::new();
    let mut waiting: Vec<Taken> = Vec::new();
    let mut last_log = started.1;
    let mut looked: Option<Instant> = None;
    // Changes when a writer of this machine comes or goes: a topic is found as it appears.
    let epoch = crom_shm::Epoch::open(component.domain().shm_dir()).ok();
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
                let changes = epoch.as_ref().map(crom_shm::Epoch::value);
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
                        let input = match component.connect_bytes(&topic, &declared.ros_type, reading) {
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
    let seconds = i32::try_from(now_ns.div_euclid(1_000_000_000)).unwrap_or(i32::MAX);
    message[4..8].copy_from_slice(&seconds.to_le_bytes());
    message[8..].copy_from_slice(&(now_ns.rem_euclid(1_000_000_000) as u32).to_le_bytes());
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
            let now = self.clock.now().nanos();
            if let Some(told) = &mut self.told {
                // Nobody listening is no reason to stop playing.
                let _ = told.set(&clock_message(now));
            }
            if now >= until_ns {
                return Ok(true);
            }
            self.clock.sleep_until(crom::Time::from_nanos(until_ns), CLOCK_PERIOD).map_err(|e| e.to_string())?;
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
        only.push(crom_core::names::resolve("/", "crom", topic).map_err(|e| e.to_string())?);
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
            let driver =
                crom::ClockDriver::claim(&domain, crom::ClockSource::Replay, crom::Time::from_nanos(start_ns), 0.0)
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
            let lockstep = crom::Lockstep::claim(&domain, crom::ClockSource::Replay, crom::Time::from_nanos(start_ns))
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
            replayed.driver.reset(crom::Time::from_nanos(start_ns), options.rate);
        }
        if let Some((lockstep, _)) = &mut locked {
            lockstep.reset(crom::Time::from_nanos(start_ns));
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
                let next = due.map(crom::Time::nanos).filter(|due| *due < until).unwrap_or(until);
                if next <= lockstep.now().nanos() {
                    return Ok(true);
                }
                let after = next.saturating_sub(start_ns) as f64 / options.rate;
                if !sleep_until(begun + Duration::from_nanos(after as u64), stop) {
                    return Ok(false);
                }
                lockstep.advance(crom::Time::from_nanos(next));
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
                (Some(locked), _) if instant > locked.0.now().nanos() => step_to(locked, instant)?,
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
            let last = locked.0.now().nanos();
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
