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

//! MCAP with the profile of ROS 2, the format `ros2 bag` writes by default (D-125): write it
//! ([`BagWriter`]), read it record by record ([`read_records`], [`read_file`]), and say what
//! a file holds ([`info`]). What `crom bag` uses; nothing of it needs a domain.

use std::collections::BTreeMap;
use std::fs::File;
use std::io::{BufReader, Read, Write};
use std::ops::ControlFlow;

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
