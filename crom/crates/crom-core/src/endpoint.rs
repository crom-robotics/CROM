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

//! Endpoint records: how the daemon learns what components publish and read.
//!
//! A component writes one small text file per endpoint in the domain's
//! `endpoints` directory and removes it when the endpoint goes away. The daemon
//! reads the directory to announce the endpoints on the ROS graph and to bridge
//! them with Zenoh. Records of processes that died are cleaned by the daemon.
//!
//! This file-based control plane is the F1 mechanism; the final design gives
//! this role to a socket protocol with `cromd`.

use crate::names::{validate_fqn, validate_token};
use crom_idl::{TypeHash, TypeName};
use std::fmt;
use std::io;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

/// Extension of record files.
pub const EXTENSION: &str = "ep";

/// Which side of a topic an endpoint is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Direction {
    /// The component writes the topic.
    Publisher,
    /// The component reads the topic.
    Subscription,
    /// The component answers the requests of a service; `topic` is the service.
    ServiceServer,
    /// The component makes requests to a service; `topic` is the service.
    ServiceClient,
}

/// End of the name of the hidden topic the requests of a service travel on.
pub const REQUEST_SUFFIX: &str = "/_crom_request";
/// What follows the name of a service in the hidden topics of its replies: each client is
/// answered on a topic of its own, `<service>/_crom_reply/<client>` (D-171).
pub const REPLY_PART: &str = "/_crom_reply/";

/// In the header of an answer on a client's reply topic: not an answer, but the requests from
/// the number in the rest of the header on, as many as its 8 bytes of body say, which whoever
/// serves them lost (D-171): a server, or the gateway asking them outside.
pub const LOST_MARK: u64 = 1 << 63;

/// What tells a client that `count` of its requests, from number `first` on, were lost: the
/// header and the body of that answer (D-171).
#[must_use]
pub fn lost_requests(first: u64, count: u64) -> (u64, [u8; 8]) {
    (LOST_MARK | first, count.to_le_bytes())
}

/// The writer a slot belongs to: the slots a writer moves to when it grows are `<id>_<n>`.
pub fn lineage(writer: &str) -> &str {
    writer.split_once('_').map_or(writer, |(id, _)| id)
}

/// The process that owns the writer `writer` (`<pid>-<n>`, the gateway's `gw-<pid>-<n>`), if
/// its id says it.
pub fn writer_pid(writer: &str) -> Option<u32> {
    let id = lineage(writer);
    let id = id.strip_prefix(GATEWAY_WRITER).and_then(|rest| rest.strip_prefix('-')).unwrap_or(id);
    id.split_once('-')?.0.parse().ok()
}

/// The hidden topic on which the client whose request writer is `writer` is answered: named
/// by the writer it asks with, the same while that writer grows (D-171).
pub fn reply_topic(service: &str, writer: &str) -> String {
    format!("{service}{REPLY_PART}c{}", lineage(writer).replace('-', "_"))
}

/// Which hidden part of a service a topic is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ServicePart {
    /// The requests of every client.
    Requests,
    /// The replies to one client.
    Replies,
}

/// The service `topic` is a hidden part of, and which part; `None` for any other topic.
pub fn service_part(topic: &str) -> Option<(&str, ServicePart)> {
    if let Some(service) = topic.strip_suffix(REQUEST_SUFFIX) {
        return Some((service, ServicePart::Requests));
    }
    let at = topic.rfind(REPLY_PART)?;
    let client = &topic[at + REPLY_PART.len()..];
    (!client.is_empty() && !client.contains('/')).then(|| (&topic[..at], ServicePart::Replies))
}

/// Whether `topic` is one of the hidden topics a service is made of: they are not
/// shown as topics, nor announced outside.
pub fn is_internal(topic: &str) -> bool {
    service_part(topic).is_some()
}

/// One endpoint of a component.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EndpointRecord {
    /// Publisher or subscription.
    pub direction: Direction,
    /// Process that owns the endpoint.
    pub pid: u32,
    /// When that process started (clock ticks since boot): with the pid, who it is (D-118).
    /// 0 in a record of before it was written; then only the pid is known.
    pub start: u64,
    /// Node namespace.
    pub namespace: String,
    /// Node name.
    pub node: String,
    /// Fully qualified topic name.
    pub topic: String,
    /// ROS type, `pkg/msg/Name`.
    pub ros_type: String,
    /// Type hash.
    pub type_hash: TypeHash,
    /// Largest payload in bytes the endpoint handles now.
    pub capacity: u64,
    /// The largest any message of its type can be, when the type is bounded; 0 when not.
    /// Whoever writes for the endpoint (the gateway) grows its slot up to it, never past.
    pub limit: u64,
    /// History depth announced on the ROS graph.
    pub depth: u32,
    /// Reliable (true) or best effort.
    pub reliable: bool,
    /// Transient local (true) or volatile.
    pub transient_local: bool,
    /// The type carries a byte buffer (`TypeDescription::has_byte_buffer`), which
    /// changes how ROS 2 names its data channel.
    pub byte_buffer: bool,
    /// Id of the writer among those of the topic: with the topic, it names the
    /// shared memory slot the publisher writes. Empty for a subscription.
    pub slot: String,
    /// Never leaves this machine: not announced outside, not sent, not fed from outside.
    pub local: bool,
    /// A writer whose memory is reserved whole and never grows (D-85): what real time needs.
    pub fixed: bool,
    /// How many times a writer made its memory again (larger, or fixed for real time).
    pub grown: u32,
    /// Its messages are checked (D-110): a writer adds a check, a reader refuses what
    /// does not match.
    pub integrity: bool,
    /// For a writer: how long each message is good for after it is published (Aud-8), in
    /// ns; 0: for ever. Announced to ROS 2 as the lifespan (D-132).
    pub valid_for_ns: u64,
}

/// How the writer ids of what `cromd` brings from outside into a topic start:
/// `gw-<pid>-<n>`, a new one after a restart; a slot it makes larger is `gw-<pid>-<n>_<k>`,
/// the same writer to its readers, as for any writer that grows.
pub const GATEWAY_WRITER: &str = "gw";

/// Whether `writer` is what `cromd` brings from outside.
pub fn is_gateway(writer: &str) -> bool {
    writer == GATEWAY_WRITER || writer.strip_prefix(GATEWAY_WRITER).is_some_and(|rest| rest.starts_with('-'))
}

/// A record that cannot be read.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RecordError(pub String);

impl fmt::Display for RecordError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "invalid endpoint record: {}", self.0)
    }
}

impl std::error::Error for RecordError {}

impl EndpointRecord {
    /// Whether the process that owns it still runs: by who it is when the record says it,
    /// by its pid in one of before.
    #[must_use]
    pub fn alive(&self) -> bool {
        if self.start > 0 {
            crom_shm::Identity { pid: self.pid, start: self.start }.alive()
        } else {
            crom_shm::pid_runs(self.pid)
        }
    }

    /// Checks every field against the ROS naming rules.
    pub fn validate(&self) -> Result<(), RecordError> {
        let err = |what: &str, value: &str| RecordError(format!("{what} '{value}'"));
        validate_fqn(&self.namespace).map_err(|_| err("namespace", &self.namespace))?;
        validate_token(&self.node).map_err(|_| err("node", &self.node))?;
        validate_fqn(&self.topic).map_err(|_| err("topic", &self.topic))?;
        if self.topic == "/" {
            return Err(err("topic", &self.topic));
        }
        TypeName::parse(&self.ros_type).map_err(|_| err("type", &self.ros_type))?;
        if self.pid == 0 {
            return Err(err("pid", "0"));
        }
        let slot_ok = match self.direction {
            Direction::Publisher => {
                !self.slot.is_empty()
                    && self.slot.len() <= 64
                    && self.slot.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
            }
            Direction::Subscription | Direction::ServiceServer | Direction::ServiceClient => self.slot.is_empty(),
        };
        if !slot_ok {
            return Err(err("slot", &self.slot));
        }
        Ok(())
    }

    /// Text form: one `key=value` per line. `local` only when it is: the records of what
    /// is not local read the same as before it existed.
    pub fn to_text(&self) -> String {
        let local = if self.local { "local=true\n" } else { "" };
        let limit = if self.limit > 0 { format!("limit={}\n", self.limit) } else { String::new() };
        let fixed = if self.fixed { "fixed=true\n" } else { "" };
        let grown = if self.grown > 0 { format!("grown={}\n", self.grown) } else { String::new() };
        let integrity = if self.integrity { "integrity=true\n" } else { "" };
        let start = if self.start > 0 { format!("start={}\n", self.start) } else { String::new() };
        let valid_for =
            if self.valid_for_ns > 0 { format!("valid_for_ns={}\n", self.valid_for_ns) } else { String::new() };
        format!(
            "direction={}\npid={}\nnamespace={}\nnode={}\ntopic={}\ntype={}\nhash={}\ncapacity={}\ndepth={}\n\
             reliable={}\ntransient_local={}\nbyte_buffer={}\nslot={}\n{local}{limit}{fixed}{grown}{integrity}{start}{valid_for}",
            match self.direction {
                Direction::Publisher => "pub",
                Direction::Subscription => "sub",
                Direction::ServiceServer => "srv",
                Direction::ServiceClient => "cli",
            },
            self.pid,
            self.namespace,
            self.node,
            self.topic,
            self.ros_type,
            self.type_hash,
            self.capacity,
            self.depth,
            self.reliable,
            self.transient_local,
            self.byte_buffer,
            self.slot,
        )
    }

    /// Parses the text form. Every key must appear exactly once, but `local`, `limit`,
    /// `fixed`, `grown`, `integrity`, `start` and `valid_for_ns`, which may be missing; unknown
    /// keys are errors.
    pub fn parse(text: &str) -> Result<Self, RecordError> {
        const KEYS: [&str; 20] = [
            "direction",
            "pid",
            "namespace",
            "node",
            "topic",
            "type",
            "hash",
            "capacity",
            "depth",
            "reliable",
            "transient_local",
            "byte_buffer",
            "slot",
            "local",
            "limit",
            "fixed",
            "grown",
            "integrity",
            "start",
            "valid_for_ns",
        ];
        let mut values: [Option<&str>; 20] = [None; 20];
        for line in text.lines() {
            let (key, value) = line.split_once('=').ok_or_else(|| RecordError(format!("line '{line}'")))?;
            let i = KEYS.iter().position(|k| *k == key).ok_or_else(|| RecordError(format!("unknown key '{key}'")))?;
            if values[i].replace(value).is_some() {
                return Err(RecordError(format!("repeated key '{key}'")));
            }
        }
        let get = |key: &str| -> Result<&str, RecordError> {
            let at = KEYS.iter().position(|k| *k == key);
            at.and_then(|i| values[i]).ok_or_else(|| RecordError(format!("missing key '{key}'")))
        };
        let number = |key: &str| -> Result<u64, RecordError> {
            let v = get(key)?;
            let digits = !v.is_empty() && v.bytes().all(|b| b.is_ascii_digit());
            v.parse::<u64>().ok().filter(|_| digits).ok_or_else(|| RecordError(format!("{key} '{v}'")))
        };
        let flag = |key: &str| -> Result<bool, RecordError> {
            match get(key)? {
                "true" => Ok(true),
                "false" => Ok(false),
                v => Err(RecordError(format!("{key} '{v}'"))),
            }
        };
        let narrow = |key: &str| -> Result<u32, RecordError> {
            u32::try_from(number(key)?).map_err(|_| RecordError(format!("{key} out of range")))
        };
        let record = EndpointRecord {
            direction: match get("direction")? {
                "pub" => Direction::Publisher,
                "sub" => Direction::Subscription,
                "srv" => Direction::ServiceServer,
                "cli" => Direction::ServiceClient,
                v => return Err(RecordError(format!("direction '{v}'"))),
            },
            pid: narrow("pid")?,
            start: if values[18].is_some() { number("start")? } else { 0 },
            namespace: get("namespace")?.to_string(),
            node: get("node")?.to_string(),
            topic: get("topic")?.to_string(),
            ros_type: get("type")?.to_string(),
            type_hash: TypeHash::parse(get("hash")?).ok_or_else(|| RecordError("hash".to_string()))?,
            capacity: number("capacity")?,
            limit: if values[14].is_some() { number("limit")? } else { 0 },
            depth: narrow("depth")?,
            reliable: flag("reliable")?,
            transient_local: flag("transient_local")?,
            byte_buffer: flag("byte_buffer")?,
            slot: get("slot")?.to_string(),
            local: match values[13] {
                None | Some("false") => false,
                Some("true") => true,
                Some(v) => return Err(RecordError(format!("local '{v}'"))),
            },
            fixed: match values[15] {
                None | Some("false") => false,
                Some("true") => true,
                Some(v) => return Err(RecordError(format!("fixed '{v}'"))),
            },
            grown: if values[16].is_some() { narrow("grown")? } else { 0 },
            integrity: match values[17] {
                None | Some("false") => false,
                Some("true") => true,
                Some(v) => return Err(RecordError(format!("integrity '{v}'"))),
            },
            valid_for_ns: if values[19].is_some() { number("valid_for_ns")? } else { 0 },
        };
        record.validate()?;
        Ok(record)
    }
}

static NEXT_FILE: AtomicU64 = AtomicU64::new(0);

/// A record present on disk for as long as this value lives.
#[derive(Debug)]
pub struct EndpointFile {
    path: PathBuf,
}

impl EndpointFile {
    /// Writes the record into `dir` (created if missing, never its parents: D-142). The file
    /// appears complete or not at all.
    pub fn publish(dir: &Path, record: &EndpointRecord) -> io::Result<Self> {
        record.validate().map_err(|e| io::Error::new(io::ErrorKind::InvalidInput, e))?;
        crom_shm::files::subdir(dir)?;
        let n = NEXT_FILE.fetch_add(1, Ordering::Relaxed);
        let stem = format!("{}-{}", std::process::id(), n);
        let path = dir.join(format!("{stem}.{EXTENSION}"));
        // A record of this process says who it is.
        let mut record = record.clone();
        if record.start == 0 && record.pid == std::process::id() {
            record.start = crom_shm::Identity::me().start;
        }
        crom_shm::files::write_atomic(&path, record.to_text().as_bytes(), crom_shm::files::Durable::No)?;
        Ok(EndpointFile { path })
    }

    /// Where the record is.
    pub fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for EndpointFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
    }
}

/// Reads every record file in `dir`, sorted by path. A missing directory is empty.
/// Unreadable or malformed files come back as errors, so the caller can report them.
pub fn scan(dir: &Path) -> io::Result<Vec<(PathBuf, Result<EndpointRecord, RecordError>)>> {
    let entries = match std::fs::read_dir(dir) {
        Ok(e) => e,
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(Vec::new()),
        Err(e) => return Err(e),
    };
    let mut out = Vec::new();
    for entry in entries {
        let path = entry?.path();
        if path.extension().and_then(|e| e.to_str()) != Some(EXTENSION) {
            continue;
        }
        let record = match std::fs::read_to_string(&path) {
            Ok(text) => EndpointRecord::parse(&text),
            // Removed between listing and reading: it is simply gone.
            Err(e) if e.kind() == io::ErrorKind::NotFound => continue,
            Err(e) => Err(RecordError(format!("cannot read: {e}"))),
        };
        out.push((path, record));
    }
    out.sort_by(|a, b| a.0.cmp(&b.0));
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_client_has_a_reply_topic_of_its_own_named_by_its_writer() {
        assert_eq!(reply_topic("/add", "1234-5"), "/add/_crom_reply/c1234_5");
        // A writer that grew keeps its name; the gateway's writers are clients too.
        assert_eq!(reply_topic("/add", "1234-5_3"), "/add/_crom_reply/c1234_5");
        assert_eq!(reply_topic("/a/b", "gw-7-2_1"), "/a/b/_crom_reply/cgw_7_2");
        assert_eq!(lineage("9-1_4"), "9-1");
        assert_eq!(
            (writer_pid("9-1_4"), writer_pid("gw-77-3"), writer_pid("x"), writer_pid("a-1")),
            (Some(9), Some(77), None, None)
        );
        assert_eq!(service_part("/add/_crom_request"), Some(("/add", ServicePart::Requests)));
        assert_eq!(service_part("/add/_crom_reply/c1_2"), Some(("/add", ServicePart::Replies)));
        assert_eq!(
            service_part("/f/_action/get_result/_crom_reply/c1"),
            Some(("/f/_action/get_result", ServicePart::Replies))
        );
        for not in ["/add", "/add/_crom_reply", "/add/_crom_reply/", "/add/_crom_reply/c1/x", "/add/_crom_request/x"] {
            assert_eq!(service_part(not), None, "{not}");
            assert!(!is_internal(not), "{not}");
        }
        assert!(is_internal("/add/_crom_request") && is_internal("/add/_crom_reply/c1_2"));
    }

    const HASH: &str = "RIHS01_5509d866a579951f2fc6c19577c32605ba16f308cae7b498341d79536d4eb06b";

    fn record() -> EndpointRecord {
        EndpointRecord {
            start: 0,
            direction: Direction::Publisher,
            pid: 1234,
            namespace: "/robot1".into(),
            node: "talker".into(),
            topic: "/robot1/chatter".into(),
            ros_type: "example_interfaces/msg/String".into(),
            type_hash: TypeHash::parse(HASH).unwrap(),
            capacity: 65536,
            limit: 0,
            fixed: false,
            grown: 0,
            depth: 10,
            reliable: true,
            transient_local: false,
            byte_buffer: false,
            slot: "1234-0".into(),
            local: false,
            integrity: false,
            valid_for_ns: 0,
        }
    }

    fn subscription() -> EndpointRecord {
        EndpointRecord { direction: Direction::Subscription, slot: String::new(), ..record() }
    }

    // A record says who owns it: published by this process it carries its start, reads
    // back with it, and a record of a pid given to another process since is not alive.
    #[test]
    fn a_record_says_who_owns_it() {
        let dir = std::env::temp_dir().join(format!("crom-ep-who-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let me = crom_shm::Identity::me();
        let mine = EndpointRecord { pid: me.pid, slot: format!("{}-0", me.pid), ..record() };
        let file = EndpointFile::publish(&dir, &mine).unwrap();
        let back = EndpointRecord::parse(&std::fs::read_to_string(file.path()).unwrap()).unwrap();
        assert_eq!((back.pid, back.start), (me.pid, me.start));
        assert!(back.alive());
        // Its pid with another start: another process.
        assert!(!EndpointRecord { start: me.start + 1, ..back.clone() }.alive());
        // A record of before the start was written: only the pid is known.
        assert!(EndpointRecord { start: 0, ..back.clone() }.alive());
        assert!(!EndpointRecord { pid: 4_194_305, start: 0, ..back }.alive());
        // Without a start, the text reads as before.
        assert!(!record().to_text().contains("start="));
        assert_eq!(EndpointRecord::parse(&record().to_text()).unwrap(), record());
        assert!(EndpointRecord::parse(&format!("{}start=x\n", record().to_text())).is_err());
        drop(file);
        let _ = std::fs::remove_dir_all(&dir);
    }

    fn temp_dir(tag: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("crom-core-{}-{}", tag, std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d
    }

    #[test]
    fn text_round_trip() {
        let r = record();
        assert_eq!(EndpointRecord::parse(&r.to_text()), Ok(r.clone()));
        let other = EndpointRecord {
            direction: Direction::Subscription,
            pid: u32::MAX,
            namespace: "/".into(),
            capacity: u64::MAX,
            depth: u32::MAX,
            reliable: false,
            transient_local: true,
            byte_buffer: true,
            slot: String::new(),
            ..r
        };
        assert_eq!(EndpointRecord::parse(&other.to_text()), Ok(other));
        // The largest a message can be, only when there is one; a record without it reads.
        let bounded = EndpointRecord { limit: 52, ..record() };
        assert!(bounded.to_text().ends_with("limit=52\n"));
        assert_eq!(EndpointRecord::parse(&bounded.to_text()), Ok(bounded));
        assert!(!record().to_text().contains("limit"));
        let fixed = EndpointRecord { fixed: true, ..record() };
        assert!(fixed.to_text().ends_with("fixed=true\n"));
        assert_eq!(EndpointRecord::parse(&fixed.to_text()), Ok(fixed));
        assert!(!record().to_text().contains("fixed"));
        assert!(EndpointRecord::parse(&format!("{}fixed=yes\n", record().to_text())).is_err());
        let grown = EndpointRecord { grown: 3, ..record() };
        assert!(grown.to_text().ends_with("grown=3\n"));
        assert_eq!(EndpointRecord::parse(&grown.to_text()), Ok(grown));
        assert!(EndpointRecord::parse(&format!("{}grown=4294967296\n", record().to_text())).is_err());
        // Integrity only when it is: the records without it read the same as before it existed.
        let checked = EndpointRecord { integrity: true, ..record() };
        assert!(checked.to_text().ends_with("integrity=true\n"));
        assert_eq!(EndpointRecord::parse(&checked.to_text()), Ok(checked));
        assert!(!record().to_text().contains("integrity"));
        assert_eq!(EndpointRecord::parse(&format!("{}integrity=false\n", record().to_text())), Ok(record()));
        assert!(EndpointRecord::parse(&format!("{}integrity=1\n", record().to_text())).is_err());
        // What a writer is good for, only when it says (D-132); the largest a u64 holds.
        let lasting = EndpointRecord { valid_for_ns: 250_000_000, ..record() };
        assert!(lasting.to_text().ends_with("valid_for_ns=250000000\n"));
        assert_eq!(EndpointRecord::parse(&lasting.to_text()), Ok(lasting));
        assert!(!record().to_text().contains("valid_for"));
        let longest = EndpointRecord { valid_for_ns: u64::MAX, ..record() };
        assert_eq!(EndpointRecord::parse(&longest.to_text()), Ok(longest));
        assert_eq!(EndpointRecord::parse(&format!("{}valid_for_ns=0\n", record().to_text())), Ok(record()));
        for bad in ["valid_for_ns=-1\n", "valid_for_ns=1s\n", "valid_for_ns=\n", "valid_for_ns=18446744073709551616\n"]
        {
            assert!(EndpointRecord::parse(&format!("{}{bad}", record().to_text())).is_err(), "{bad}");
        }
        for bad in ["limit=-1\n", "limit=x\n", "limit=1\nlimit=1\n"] {
            assert!(EndpointRecord::parse(&format!("{}{bad}", record().to_text())).is_err(), "{bad}");
        }
    }

    #[test]
    fn text_is_stable() {
        assert_eq!(
            record().to_text(),
            format!(
                "direction=pub\npid=1234\nnamespace=/robot1\nnode=talker\ntopic=/robot1/chatter\n\
                 type=example_interfaces/msg/String\nhash={HASH}\ncapacity=65536\ndepth=10\nreliable=true\n\
                 transient_local=false\nbyte_buffer=false\nslot=1234-0\n"
            )
        );
        assert!(subscription().to_text().ends_with("byte_buffer=false\nslot=\n"));
    }

    #[test]
    fn key_order_does_not_matter() {
        let mut lines: Vec<String> = record().to_text().lines().map(str::to_string).collect();
        lines.reverse();
        assert_eq!(EndpointRecord::parse(&lines.join("\n")), Ok(record()));
    }

    #[test]
    fn parse_rejects_bad_structure() {
        let good = record().to_text();
        let without = |key: &str| good.lines().filter(|l| !l.starts_with(key)).collect::<Vec<_>>().join("\n");
        for key in [
            "direction",
            "pid",
            "namespace",
            "node",
            "topic",
            "type",
            "hash",
            "capacity",
            "depth",
            "reliable",
            "transient_local",
            "byte_buffer",
            "slot",
        ] {
            let e = EndpointRecord::parse(&without(&format!("{key}="))).unwrap_err();
            assert_eq!(e, RecordError(format!("missing key '{key}'")), "{key}");
        }
        assert_eq!(EndpointRecord::parse(""), Err(RecordError("missing key 'direction'".into())));
        assert_eq!(EndpointRecord::parse(&format!("{good}pid=1\n")), Err(RecordError("repeated key 'pid'".into())));
        assert_eq!(EndpointRecord::parse(&format!("{good}extra=1\n")), Err(RecordError("unknown key 'extra'".into())));
        assert_eq!(EndpointRecord::parse(&format!("{good}garbage\n")), Err(RecordError("line 'garbage'".into())));
        assert!(EndpointRecord::parse(&format!("{good}\n\n")).is_err(), "blank lines are not records");
    }

    #[test]
    fn parse_rejects_bad_values() {
        let good = record().to_text();
        let with = |key: &str, value: &str| {
            good.lines()
                .map(|l| if l.starts_with(&format!("{key}=")) { format!("{key}={value}") } else { l.to_string() })
                .collect::<Vec<_>>()
                .join("\n")
        };
        for (key, value) in [
            ("direction", "both"),
            ("direction", ""),
            ("pid", "0"),
            ("pid", "-1"),
            ("pid", "4294967296"),
            ("pid", "12a"),
            ("pid", ""),
            ("namespace", "robot1"),
            ("namespace", ""),
            ("node", "a/b"),
            ("node", ""),
            ("topic", "/"),
            ("topic", "chatter"),
            ("topic", "/a//b"),
            ("type", "String"),
            ("type", "example_interfaces::msg::dds_::String_"),
            ("hash", "RIHS01_00"),
            ("hash", ""),
            ("capacity", "-1"),
            ("capacity", "1e3"),
            ("capacity", "18446744073709551616"),
            ("depth", "4294967296"),
            ("depth", "+1"),
            ("reliable", "yes"),
            ("reliable", "True"),
            ("transient_local", "1"),
            ("byte_buffer", "cpu"),
            ("byte_buffer", ""),
            ("slot", ""),
            ("slot", "a b"),
            ("slot", "a.b"),
            ("slot", "a#b"),
            ("slot", "a/b"),
        ] {
            assert!(EndpointRecord::parse(&with(key, value)).is_err(), "{key}={value:?} should be rejected");
        }
        // Zero capacity and depth are legal values.
        assert!(EndpointRecord::parse(&with("capacity", "0")).is_ok());
        assert!(EndpointRecord::parse(&with("depth", "0")).is_ok());
        // Slot ids: 1 to 64 letters, digits, '_' or '-'.
        assert!(EndpointRecord::parse(&with("slot", &"a".repeat(64))).is_ok());
        assert!(EndpointRecord::parse(&with("slot", &"a".repeat(65))).is_err());
        assert!(EndpointRecord::parse(&with("slot", "gw_1-A")).is_ok());
    }

    #[test]
    fn validate_catches_what_parse_would() {
        assert_eq!(record().validate(), Ok(()));
        for bad in [
            EndpointRecord { namespace: "x".into(), ..record() },
            EndpointRecord { node: "a b".into(), ..record() },
            EndpointRecord { topic: "/".into(), ..record() },
            EndpointRecord { topic: "rel".into(), ..record() },
            EndpointRecord { ros_type: "bad".into(), ..record() },
            EndpointRecord { pid: 0, ..record() },
            EndpointRecord { slot: String::new(), ..record() },
            EndpointRecord { slot: "a b".into(), ..record() },
            // A subscription writes nothing, so it names no slot.
            EndpointRecord { slot: "1-0".into(), ..subscription() },
        ] {
            assert!(bad.validate().is_err(), "{bad:?}");
            assert!(EndpointRecord::parse(&bad.to_text()).is_err());
        }
    }

    #[test]
    fn file_lifecycle() {
        let root = temp_dir("lifecycle");
        let dir = root.join("nested/endpoints");
        assert!(scan(&dir).unwrap().is_empty(), "a missing directory is empty");
        // Made, but never its parents: a domain that is gone is not made again (D-142).
        assert!(EndpointFile::publish(&dir, &record()).is_err());
        assert!(!root.exists());
        std::fs::create_dir_all(root.join("nested")).unwrap();

        let a = EndpointFile::publish(&dir, &record()).unwrap();
        let b = EndpointFile::publish(&dir, &subscription()).unwrap();
        assert_ne!(a.path(), b.path());
        assert!(a.path().file_name().unwrap().to_str().unwrap().starts_with(&format!("{}-", std::process::id())));

        let found = scan(&dir).unwrap();
        assert_eq!(found.len(), 2);
        assert!(found.iter().all(|(_, r)| r.is_ok()));
        let directions: Vec<Direction> = found.iter().map(|(_, r)| r.as_ref().unwrap().direction).collect();
        assert!(directions.contains(&Direction::Publisher) && directions.contains(&Direction::Subscription));

        drop(a);
        let found = scan(&dir).unwrap();
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].0, b.path());
        drop(b);
        assert!(scan(&dir).unwrap().is_empty());
        // No temporary files left behind.
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 0);
        std::fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn scan_reports_malformed_files_and_ignores_others() {
        let dir = temp_dir("scan");
        std::fs::create_dir_all(&dir).unwrap();
        let _good = EndpointFile::publish(&dir, &record()).unwrap();
        std::fs::write(dir.join("0-broken.ep"), "direction=pub\n").unwrap();
        std::fs::write(dir.join("0-binary.ep"), [0xff, 0xfe, 0x00]).unwrap();
        std::fs::write(dir.join(".999-0.tmp"), record().to_text()).unwrap();
        std::fs::write(dir.join("notes.txt"), "hello").unwrap();
        std::fs::create_dir(dir.join("subdir.ep")).unwrap();

        let found = scan(&dir).unwrap();
        let name = |p: &PathBuf| p.file_name().unwrap().to_str().unwrap().to_string();
        let bad: Vec<String> = found.iter().filter(|(_, r)| r.is_err()).map(|(p, _)| name(p)).collect();
        assert_eq!(bad, ["0-binary.ep", "0-broken.ep", "subdir.ep"]);
        assert_eq!(found.iter().filter(|(_, r)| r.is_ok()).count(), 1);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn publish_refuses_invalid_records() {
        let dir = temp_dir("invalid");
        let e = EndpointFile::publish(&dir, &EndpointRecord { topic: "bad".into(), ..record() }).unwrap_err();
        assert_eq!(e.kind(), io::ErrorKind::InvalidInput);
        assert!(!dir.exists(), "nothing is created for an invalid record");
    }

    #[test]
    fn publish_into_a_path_that_is_a_file_fails_cleanly() {
        let root = temp_dir("notdir");
        std::fs::create_dir_all(&root).unwrap();
        let file = root.join("file");
        std::fs::write(&file, "x").unwrap();
        assert!(EndpointFile::publish(&file, &record()).is_err());
        assert!(scan(&file).is_err());
        std::fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn error_text() {
        assert_eq!(RecordError("x".into()).to_string(), "invalid endpoint record: x");
    }
}
