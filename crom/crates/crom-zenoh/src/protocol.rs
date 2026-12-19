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

//! The `rmw_zenoh` wire format.
//!
//! Everything here was checked against real ROS 2 Rolling nodes; the captures
//! live in `tests/data`. The format is not a stable specification, so the tests
//! pin it and must be re-run against every ROS distribution we support.

use crom_idl::{TypeHash, TypeName};
use std::fmt;

/// Prefix of every liveliness token.
pub const LIVELINESS_PREFIX: &str = "@ros2_lv";

/// Size of the attachment `rmw_zenoh` adds to every sample.
pub const ATTACHMENT_LEN: usize = 33;

/// What a CROM writer of a checked topic adds after it (D-110): a mark and the CRC of the
/// message. `rmw_zenoh` reads its own fields and leaves what follows.
pub const CHECK_LEN: usize = 5;

/// The mark of the check that follows an attachment.
const CHECK_MARK: u8 = 0xC5;

/// Errors of this module.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ProtocolError {
    /// A ROS name (topic, namespace or node) is not valid.
    InvalidName(String),
    /// A type name is not `pkg/kind/Name` nor its DDS form.
    InvalidTypeName(String),
    /// A liveliness token does not have the expected shape.
    InvalidToken(String),
    /// A QoS text does not have the expected shape.
    InvalidQos(String),
    /// An attachment is not 33 bytes with a 16-byte GID.
    InvalidAttachment,
}

impl fmt::Display for ProtocolError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ProtocolError::InvalidName(n) => write!(f, "invalid ROS name '{n}'"),
            ProtocolError::InvalidTypeName(n) => write!(f, "invalid type name '{n}'"),
            ProtocolError::InvalidToken(t) => write!(f, "invalid liveliness token '{t}'"),
            ProtocolError::InvalidQos(q) => write!(f, "invalid QoS '{q}'"),
            ProtocolError::InvalidAttachment => write!(f, "invalid sample attachment"),
        }
    }
}

impl std::error::Error for ProtocolError {}

/// Checks a fully qualified ROS name: `/` or `/tok(/tok)*`. Same rules as `crom_core::names`.
pub fn validate_fqn(name: &str) -> Result<(), ProtocolError> {
    crom_core::names::validate_fqn(name).map_err(|e| ProtocolError::InvalidName(e.0))
}

/// Checks one name token (a node name, or one segment of a topic).
pub fn validate_token(token: &str) -> Result<(), ProtocolError> {
    crom_core::names::validate_token(token).map_err(|e| ProtocolError::InvalidName(e.0))
}

// Names go into liveliness tokens with '/' written as '%'.
fn mangle(fqn: &str) -> String {
    fqn.replace('/', "%")
}

fn demangle(s: &str) -> Result<String, ProtocolError> {
    let name = s.replace('%', "/");
    if s.contains('/') {
        return Err(ProtocolError::InvalidName(s.to_string()));
    }
    validate_fqn(&name)?;
    Ok(name)
}

/// `pkg/msg/Name` → `pkg::msg::dds_::Name_`, the type name used on the wire.
pub fn dds_type_name(ros_type: &str) -> Result<String, ProtocolError> {
    let t = TypeName::parse(ros_type).map_err(|_| ProtocolError::InvalidTypeName(ros_type.to_string()))?;
    Ok(format!("{}::{}::dds_::{}_", t.package, t.kind.as_str(), t.name))
}

/// `pkg::msg::dds_::Name_` → `pkg/msg/Name`.
pub fn ros_type_name(dds_type: &str) -> Result<String, ProtocolError> {
    let bad = || ProtocolError::InvalidTypeName(dds_type.to_string());
    let parts: Vec<&str> = dds_type.split("::").collect();
    let [pkg, kind, "dds_", name] = parts.as_slice() else { return Err(bad()) };
    let name = name.strip_suffix('_').ok_or_else(bad)?;
    let ros = format!("{pkg}/{kind}/{name}");
    TypeName::parse(&ros).map_err(|_| bad())?;
    Ok(ros)
}

/// Backend ROS 2 uses for message buffers held in ordinary memory.
pub const CPU_BACKEND: &str = "cpu";

fn validate_backend(name: &str) -> Result<(), ProtocolError> {
    let ok = !name.is_empty() && name.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_');
    if ok {
        Ok(())
    } else {
        Err(ProtocolError::InvalidName(name.to_string()))
    }
}

/// Key expression samples of a topic are published on:
/// `<domain>/<topic without leading slash>/<dds type>/<type hash>[/_buf_<backend>]`.
///
/// Types that carry a byte buffer (see `TypeDescription::has_byte_buffer`) are
/// published on one key per buffer backend; pass `Some(CPU_BACKEND)` for them.
pub fn topic_key(
    domain_id: u32,
    topic: &str,
    ros_type: &str,
    hash: &TypeHash,
    backend: Option<&str>,
) -> Result<String, ProtocolError> {
    validate_fqn(topic)?;
    if topic == "/" {
        return Err(ProtocolError::InvalidName(topic.to_string()));
    }
    let mut key = format!("{}/{}/{}/{}", domain_id, &topic[1..], dds_type_name(ros_type)?, hash);
    if let Some(b) = backend {
        validate_backend(b)?;
        key.push_str("/_buf_");
        key.push_str(b);
    }
    Ok(key)
}

/// Reliability policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Reliability {
    /// Default.
    #[default]
    Reliable,
    /// Samples may be dropped.
    BestEffort,
}

/// Durability policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Durability {
    /// Default: late joiners get nothing.
    #[default]
    Volatile,
    /// Late joiners get the last samples.
    TransientLocal,
}

/// History policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum History {
    /// Default: keep the last `depth` samples.
    #[default]
    KeepLast,
    /// Keep every sample.
    KeepAll,
}

/// Liveliness policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Liveliness {
    /// Default.
    #[default]
    Automatic,
    /// The application asserts liveliness per topic.
    ManualByTopic,
}

/// A duration as seconds and nanoseconds, as ROS writes it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QosDuration {
    /// Seconds.
    pub sec: u64,
    /// Nanoseconds.
    pub nsec: u64,
}

/// QoS of an endpoint. `None` durations mean infinite.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Qos {
    /// Reliability.
    pub reliability: Reliability,
    /// Durability.
    pub durability: Durability,
    /// History.
    pub history: History,
    /// History depth.
    pub depth: u32,
    /// Deadline.
    pub deadline: Option<QosDuration>,
    /// Lifespan.
    pub lifespan: Option<QosDuration>,
    /// Liveliness.
    pub liveliness: Liveliness,
    /// Liveliness lease duration.
    pub liveliness_lease: Option<QosDuration>,
}

impl Default for Qos {
    /// ROS 2 default profile: reliable, volatile, keep last 10.
    fn default() -> Self {
        Qos {
            reliability: Reliability::Reliable,
            durability: Durability::Volatile,
            history: History::KeepLast,
            depth: 10,
            deadline: None,
            lifespan: None,
            liveliness: Liveliness::Automatic,
            liveliness_lease: None,
        }
    }
}

impl Qos {
    /// Text form used in liveliness tokens:
    /// `reliability:durability:history,depth:deadline:lifespan:liveliness`,
    /// where policies equal to the default and infinite durations are left empty.
    pub fn encode(&self) -> String {
        let dur = |d: &Option<QosDuration>| match d {
            Some(d) => format!("{},{}", d.sec, d.nsec),
            None => ",".to_string(),
        };
        format!(
            "{}:{}:{},{}:{}:{}:{},{}",
            match self.reliability {
                Reliability::Reliable => "",
                Reliability::BestEffort => "2",
            },
            match self.durability {
                Durability::Volatile => "",
                Durability::TransientLocal => "1",
            },
            match self.history {
                History::KeepLast => "",
                History::KeepAll => "2",
            },
            self.depth,
            dur(&self.deadline),
            dur(&self.lifespan),
            match self.liveliness {
                Liveliness::Automatic => "",
                Liveliness::ManualByTopic => "3",
            },
            dur(&self.liveliness_lease),
        )
    }

    /// Parses the text form.
    pub fn decode(s: &str) -> Result<Self, ProtocolError> {
        let bad = || ProtocolError::InvalidQos(s.to_string());
        let parts: Vec<&str> = s.split(':').collect();
        let [rel, dur, hist, deadline, lifespan, live] = parts.as_slice() else { return Err(bad()) };
        let num = |t: &str| -> Result<u64, ProtocolError> {
            if t.is_empty() || !t.bytes().all(|b| b.is_ascii_digit()) {
                return Err(bad());
            }
            t.parse().map_err(|_| bad())
        };
        let duration = |sec: &str, nsec: &str| -> Result<Option<QosDuration>, ProtocolError> {
            match (sec, nsec) {
                ("", "") => Ok(None),
                (s, n) => Ok(Some(QosDuration { sec: num(s)?, nsec: num(n)? })),
            }
        };
        let pair = |t: &str| -> Result<Option<QosDuration>, ProtocolError> {
            let (a, b) = t.split_once(',').ok_or_else(bad)?;
            duration(a, b)
        };

        let reliability = match *rel {
            "" | "1" => Reliability::Reliable,
            "2" => Reliability::BestEffort,
            _ => return Err(bad()),
        };
        let durability = match *dur {
            "" | "2" => Durability::Volatile,
            "1" => Durability::TransientLocal,
            _ => return Err(bad()),
        };
        let (h, depth) = hist.split_once(',').ok_or_else(bad)?;
        let history = match h {
            "" | "1" => History::KeepLast,
            "2" => History::KeepAll,
            _ => return Err(bad()),
        };
        // An absent depth means "system default"; ROS reports it as 0.
        let depth = if depth.is_empty() { 0 } else { u32::try_from(num(depth)?).map_err(|_| bad())? };
        let mut lv = live.splitn(3, ',');
        let (Some(policy), Some(sec), Some(nsec)) = (lv.next(), lv.next(), lv.next()) else { return Err(bad()) };
        let liveliness = match policy {
            "" | "1" => Liveliness::Automatic,
            "3" => Liveliness::ManualByTopic,
            _ => return Err(bad()),
        };
        Ok(Qos {
            reliability,
            durability,
            history,
            depth,
            deadline: pair(deadline)?,
            lifespan: pair(lifespan)?,
            liveliness,
            liveliness_lease: duration(sec, nsec)?,
        })
    }
}

/// Kind of graph entity a liveliness token announces.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EntityKind {
    /// `NN`
    Node,
    /// `MP`
    Publisher,
    /// `MS`
    Subscription,
    /// `SS`
    ServiceServer,
    /// `SC`
    ServiceClient,
}

impl EntityKind {
    /// Two-letter code used in tokens.
    pub fn code(self) -> &'static str {
        match self {
            EntityKind::Node => "NN",
            EntityKind::Publisher => "MP",
            EntityKind::Subscription => "MS",
            EntityKind::ServiceServer => "SS",
            EntityKind::ServiceClient => "SC",
        }
    }

    /// Kind for a two-letter code.
    pub fn from_code(code: &str) -> Option<Self> {
        [
            EntityKind::Node,
            EntityKind::Publisher,
            EntityKind::Subscription,
            EntityKind::ServiceServer,
            EntityKind::ServiceClient,
        ]
        .into_iter()
        .find(|k| k.code() == code)
    }
}

/// Topic or service side of an entity; absent for nodes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Endpoint {
    /// Fully qualified topic or service name.
    pub name: String,
    /// ROS type, `pkg/msg/Name` or `pkg/srv/Name`.
    pub ros_type: String,
    /// Type hash.
    pub type_hash: TypeHash,
    /// QoS.
    pub qos: Qos,
    /// Buffer backends the endpoint handles; empty for types without byte buffers.
    pub backends: Vec<String>,
}

/// A graph entity as announced by a liveliness token.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Entity {
    /// ROS domain.
    pub domain_id: u32,
    /// Zenoh session id, lowercase hex.
    pub zid: String,
    /// Node id, unique within the session.
    pub node_id: u32,
    /// Entity id, unique within the session; equals `node_id` for nodes.
    pub entity_id: u32,
    /// What the entity is.
    pub kind: EntityKind,
    /// Security enclave, `/` by default.
    pub enclave: String,
    /// Node namespace, `/` by default.
    pub namespace: String,
    /// Node name.
    pub node_name: String,
    /// Topic or service; `None` exactly when `kind` is [`EntityKind::Node`].
    pub endpoint: Option<Endpoint>,
}

impl Entity {
    /// Builds the liveliness token.
    pub fn token(&self) -> Result<String, ProtocolError> {
        let bad = |what: &str| ProtocolError::InvalidToken(what.to_string());
        if self.zid.is_empty() || !self.zid.bytes().all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b)) {
            return Err(bad("zid"));
        }
        validate_fqn(&self.enclave)?;
        validate_fqn(&self.namespace)?;
        validate_token(&self.node_name)?;
        let mut out = format!(
            "{}/{}/{}/{}/{}/{}/{}/{}/{}",
            LIVELINESS_PREFIX,
            self.domain_id,
            self.zid,
            self.node_id,
            self.entity_id,
            self.kind.code(),
            mangle(&self.enclave),
            mangle(&self.namespace),
            self.node_name
        );
        match (&self.endpoint, self.kind) {
            (None, EntityKind::Node) => {}
            (Some(e), kind) if kind != EntityKind::Node => {
                validate_fqn(&e.name)?;
                if e.name == "/" {
                    return Err(ProtocolError::InvalidName(e.name.clone()));
                }
                out.push_str(&format!(
                    "/{}/{}/{}/{}",
                    mangle(&e.name),
                    dds_type_name(&e.ros_type)?,
                    e.type_hash,
                    e.qos.encode()
                ));
                if !e.backends.is_empty() {
                    out.push_str("/backends:");
                    for b in &e.backends {
                        validate_backend(b)?;
                        out.push_str(b);
                        out.push(':');
                    }
                }
            }
            _ => return Err(bad("endpoint does not match the entity kind")),
        }
        Ok(out)
    }

    /// Parses a liveliness token.
    pub fn parse(token: &str) -> Result<Self, ProtocolError> {
        let bad = || ProtocolError::InvalidToken(token.to_string());
        let parts: Vec<&str> = token.split('/').collect();
        if parts.len() < 9 || parts[0] != LIVELINESS_PREFIX {
            return Err(bad());
        }
        let num = |s: &str| -> Result<u32, ProtocolError> {
            if s.is_empty() || !s.bytes().all(|b| b.is_ascii_digit()) {
                return Err(bad());
            }
            s.parse().map_err(|_| bad())
        };
        let zid = parts[2];
        if zid.is_empty() || !zid.bytes().all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b)) {
            return Err(bad());
        }
        let kind = EntityKind::from_code(parts[5]).ok_or_else(bad)?;
        validate_token(parts[8]).map_err(|_| bad())?;
        let endpoint = match (kind, parts.len()) {
            (EntityKind::Node, 9) => None,
            (k, 13 | 14) if k != EntityKind::Node => {
                let name = demangle(parts[9]).map_err(|_| bad())?;
                if name == "/" {
                    return Err(bad());
                }
                Some(Endpoint {
                    name,
                    ros_type: ros_type_name(parts[10]).map_err(|_| bad())?,
                    type_hash: TypeHash::parse(parts[11]).ok_or_else(bad)?,
                    qos: Qos::decode(parts[12]).map_err(|_| bad())?,
                    backends: match parts.get(13) {
                        None => Vec::new(),
                        Some(text) => parse_backends(text).ok_or_else(bad)?,
                    },
                })
            }
            _ => return Err(bad()),
        };
        Ok(Entity {
            domain_id: num(parts[1])?,
            zid: zid.to_string(),
            node_id: num(parts[3])?,
            entity_id: num(parts[4])?,
            kind,
            enclave: demangle(parts[6]).map_err(|_| bad())?,
            namespace: demangle(parts[7]).map_err(|_| bad())?,
            node_name: parts[8].to_string(),
            endpoint,
        })
    }

    /// Fully qualified node name, e.g. `/robot1/my_listener`.
    pub fn node_fqn(&self) -> String {
        if self.namespace == "/" {
            format!("/{}", self.node_name)
        } else {
            format!("{}/{}", self.namespace, self.node_name)
        }
    }
}

// `backends:<name>:<name>:...:` with at least one name.
fn parse_backends(text: &str) -> Option<Vec<String>> {
    let list = text.strip_prefix("backends:")?.strip_suffix(':')?;
    let names: Vec<String> = list.split(':').map(str::to_string).collect();
    names.iter().all(|n| validate_backend(n).is_ok()).then_some(names)
}

/// Metadata `rmw_zenoh` attaches to every sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Attachment {
    /// Publication sequence number, starting at 1.
    pub sequence: i64,
    /// Source timestamp, nanoseconds since the Unix epoch.
    pub timestamp_ns: i64,
    /// GID of the publisher.
    pub gid: [u8; 16],
    /// The CRC of the message, for a topic whose messages are checked (D-110); only
    /// between CROM machines.
    pub check: Option<u32>,
}

/// An attachment as it travels: its bytes, without allocating.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AttachmentBytes {
    bytes: [u8; ATTACHMENT_LEN + CHECK_LEN],
    len: usize,
}

impl std::ops::Deref for AttachmentBytes {
    type Target = [u8];
    fn deref(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}

impl Attachment {
    /// Wire form: two little-endian `int64`, then the GID prefixed by its length; then,
    /// for a checked message, its mark and its CRC (little-endian `uint32`).
    pub fn encode(&self) -> AttachmentBytes {
        let mut bytes = [0u8; ATTACHMENT_LEN + CHECK_LEN];
        bytes[..8].copy_from_slice(&self.sequence.to_le_bytes());
        bytes[8..16].copy_from_slice(&self.timestamp_ns.to_le_bytes());
        bytes[16] = 16;
        bytes[17..ATTACHMENT_LEN].copy_from_slice(&self.gid);
        let len = match self.check {
            Some(crc) => {
                bytes[ATTACHMENT_LEN] = CHECK_MARK;
                bytes[ATTACHMENT_LEN + 1..].copy_from_slice(&crc.to_le_bytes());
                ATTACHMENT_LEN + CHECK_LEN
            }
            None => ATTACHMENT_LEN,
        };
        AttachmentBytes { bytes, len }
    }

    /// Parses the wire form.
    pub fn decode(bytes: &[u8]) -> Result<Self, ProtocolError> {
        let check = match bytes.len() {
            ATTACHMENT_LEN => None,
            n if n == ATTACHMENT_LEN + CHECK_LEN && bytes[ATTACHMENT_LEN] == CHECK_MARK => {
                let mut crc = [0u8; 4];
                crc.copy_from_slice(&bytes[ATTACHMENT_LEN + 1..]);
                Some(u32::from_le_bytes(crc))
            }
            _ => return Err(ProtocolError::InvalidAttachment),
        };
        if bytes[16] != 16 {
            return Err(ProtocolError::InvalidAttachment);
        }
        let i64_at = |o: usize| {
            let mut a = [0u8; 8];
            a.copy_from_slice(&bytes[o..o + 8]);
            i64::from_le_bytes(a)
        };
        let mut gid = [0u8; 16];
        gid.copy_from_slice(&bytes[17..ATTACHMENT_LEN]);
        Ok(Attachment { sequence: i64_at(0), timestamp_ns: i64_at(8), gid, check })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const HASH: &str = "RIHS01_5509d866a579951f2fc6c19577c32605ba16f308cae7b498341d79536d4eb06b";

    fn hash() -> TypeHash {
        TypeHash::parse(HASH).unwrap()
    }

    #[test]
    fn fqn_validation() {
        for ok in ["/", "/a", "/chatter", "/robot1/chatter", "/_a/b_1/C", "/a/b/c/d"] {
            assert_eq!(validate_fqn(ok), Ok(()), "{ok}");
        }
        for bad in ["", "a", "a/b", "//", "/a/", "/a//b", "/1a", "/a/1b", "/a b", "/a-b", "/a%b", "/~", "/ñ", "/a/~/b"]
        {
            assert_eq!(validate_fqn(bad), Err(ProtocolError::InvalidName(bad.into())), "{bad:?}");
        }
        assert!(validate_token("a_1").is_ok());
        for bad in ["", "1", "a/b", "a%", " a"] {
            assert!(validate_token(bad).is_err(), "{bad:?}");
        }
    }

    #[test]
    fn type_name_mapping() {
        for (ros, dds) in [
            ("std_msgs/msg/String", "std_msgs::msg::dds_::String_"),
            ("example_interfaces/srv/AddTwoInts", "example_interfaces::srv::dds_::AddTwoInts_"),
            ("a/action/Fib_SendGoal", "a::action::dds_::Fib_SendGoal_"),
        ] {
            assert_eq!(dds_type_name(ros).unwrap(), dds);
            assert_eq!(ros_type_name(dds).unwrap(), ros);
        }
        for bad in ["", "std_msgs/String", "std_msgs/msg/string", "std_msgs::msg::dds_::String_"] {
            assert_eq!(dds_type_name(bad), Err(ProtocolError::InvalidTypeName(bad.into())), "{bad:?}");
        }
        for bad in [
            "",
            "std_msgs/msg/String",
            "std_msgs::msg::String_",
            "std_msgs::msg::dds_::String",
            "std_msgs::msg::dds::String_",
            "std_msgs::xyz::dds_::String_",
            "::msg::dds_::String_",
            "std_msgs::msg::dds_::_",
            "a::msg::dds_::B_::c",
        ] {
            assert_eq!(ros_type_name(bad), Err(ProtocolError::InvalidTypeName(bad.into())), "{bad:?}");
        }
    }

    #[test]
    fn topic_keys() {
        assert_eq!(
            topic_key(0, "/chatter", "example_interfaces/msg/String", &hash(), None).unwrap(),
            format!("0/chatter/example_interfaces::msg::dds_::String_/{HASH}")
        );
        assert_eq!(
            topic_key(42, "/qos/best_effort", "std_msgs/msg/Int32", &hash(), None).unwrap(),
            format!("42/qos/best_effort/std_msgs::msg::dds_::Int32_/{HASH}")
        );
        assert_eq!(topic_key(u32::MAX, "/a", "p/msg/T", &hash(), None).unwrap().split('/').next(), Some("4294967295"));
        assert!(matches!(topic_key(0, "/", "p/msg/T", &hash(), None), Err(ProtocolError::InvalidName(_))));
        assert!(matches!(topic_key(0, "chatter", "p/msg/T", &hash(), None), Err(ProtocolError::InvalidName(_))));
        assert!(matches!(topic_key(0, "/a", "p/T", &hash(), None), Err(ProtocolError::InvalidTypeName(_))));
    }

    // Every text below was produced by a real ROS 2 node.
    #[test]
    fn qos_texts_seen_in_ros() {
        let d = Qos::default();
        let cases = [
            ("::,10:,:,:,,", d),
            ("::,7:,:,:,,", Qos { depth: 7, ..d }),
            ("2::,3:,:,:,,", Qos { reliability: Reliability::BestEffort, depth: 3, ..d }),
            (":1:,1:,:,:,,", Qos { durability: Durability::TransientLocal, depth: 1, ..d }),
            ("::2,10:,:,:,,", Qos { history: History::KeepAll, ..d }),
            (
                ":1:,1000:,:10,0:,,",
                Qos {
                    durability: Durability::TransientLocal,
                    depth: 1000,
                    lifespan: Some(QosDuration { sec: 10, nsec: 0 }),
                    ..d
                },
            ),
        ];
        for (text, qos) in cases {
            assert_eq!(Qos::decode(text), Ok(qos), "{text}");
            assert_eq!(qos.encode(), text);
        }
    }

    #[test]
    fn qos_every_field_round_trips() {
        let q = Qos {
            reliability: Reliability::BestEffort,
            durability: Durability::TransientLocal,
            history: History::KeepAll,
            depth: u32::MAX,
            deadline: Some(QosDuration { sec: 1, nsec: 999_999_999 }),
            lifespan: Some(QosDuration { sec: 0, nsec: 1 }),
            liveliness: Liveliness::ManualByTopic,
            liveliness_lease: Some(QosDuration { sec: u64::MAX, nsec: 0 }),
        };
        assert_eq!(q.encode(), "2:1:2,4294967295:1,999999999:0,1:3,18446744073709551615,0");
        assert_eq!(Qos::decode(&q.encode()), Ok(q));
        let zero = Qos { depth: 0, ..Qos::default() };
        assert_eq!(Qos::decode(&zero.encode()), Ok(zero));
    }

    #[test]
    fn qos_explicit_defaults_and_missing_depth_are_accepted() {
        assert_eq!(Qos::decode("1:2:1,10:,:,:1,,"), Ok(Qos::default()));
        assert_eq!(Qos::decode("::,:,:,:,,"), Ok(Qos { depth: 0, ..Qos::default() }));
    }

    #[test]
    fn qos_decode_rejects() {
        for bad in [
            "",
            ":",
            "::,10:,:,:",
            "::,10:,:,:,,:",
            "3::,10:,:,:,,",
            "x::,10:,:,:,,",
            ":3:,10:,:,:,,",
            "::3,10:,:,:,,",
            "::10:,:,:,,",
            "::,-1:,:,:,,",
            "::,4294967296:,:,:,,",
            "::,1.5:,:,:,,",
            "::,10::,:,,",
            "::,10:1,:,:,,",
            "::,10:,1:,:,,",
            "::,10:a,b:,:,,",
            "::,10:,:,:,",
            "::,10:,:,:2,,",
            "::,10:,:,:,1,",
            "::,10:,:,:,,1",
            "::,+1:,:,:,,",
            "::, 1:,:,:,,",
        ] {
            assert_eq!(Qos::decode(bad), Err(ProtocolError::InvalidQos(bad.into())), "{bad:?}");
        }
    }

    #[test]
    fn entity_kind_codes() {
        for k in [
            EntityKind::Node,
            EntityKind::Publisher,
            EntityKind::Subscription,
            EntityKind::ServiceServer,
            EntityKind::ServiceClient,
        ] {
            assert_eq!(EntityKind::from_code(k.code()), Some(k));
        }
        for bad in ["", "nn", "N", "NNN", "XX"] {
            assert_eq!(EntityKind::from_code(bad), None);
        }
    }

    fn node() -> Entity {
        Entity {
            domain_id: 0,
            zid: "577aece89a97c5df31aa1b7e394f2168".into(),
            node_id: 0,
            entity_id: 0,
            kind: EntityKind::Node,
            enclave: "/".into(),
            namespace: "/".into(),
            node_name: "crom_talker".into(),
            endpoint: None,
        }
    }

    fn publisher() -> Entity {
        Entity {
            entity_id: 1,
            kind: EntityKind::Publisher,
            endpoint: Some(Endpoint {
                name: "/chatter".into(),
                ros_type: "example_interfaces/msg/String".into(),
                type_hash: hash(),
                qos: Qos { depth: 7, ..Qos::default() },
                backends: vec![],
            }),
            ..node()
        }
    }

    // The exact tokens the F0 probe used and `ros2 node list` / `topic info` accepted.
    #[test]
    fn tokens_accepted_by_ros() {
        assert_eq!(node().token().unwrap(), "@ros2_lv/0/577aece89a97c5df31aa1b7e394f2168/0/0/NN/%/%/crom_talker");
        assert_eq!(
            publisher().token().unwrap(),
            format!(
                "@ros2_lv/0/577aece89a97c5df31aa1b7e394f2168/0/1/MP/%/%/crom_talker/%chatter/\
                 example_interfaces::msg::dds_::String_/{HASH}/::,7:,:,:,,"
            )
        );
        assert_eq!(node().node_fqn(), "/crom_talker");
    }

    // Captured from an rclcpp subscriber of sensor_msgs/msg/Image on Rolling.
    #[test]
    fn buffer_backends_in_tokens_and_keys() {
        let token = format!(
            "@ros2_lv/45/c10dfa02de6d99102cc977968e3918e0/0/10/MS/%/%/bench_sub_1_0/%bench_1/\
             sensor_msgs::msg::dds_::Image_/{HASH}/::,10:,:,:,,/backends:cpu:"
        );
        let e = Entity::parse(&token).unwrap();
        let ep = e.endpoint.as_ref().unwrap();
        assert_eq!(ep.backends, ["cpu"]);
        assert_eq!(ep.qos, Qos::default());
        assert_eq!(e.token().unwrap(), token);
        // The matching data key, as captured.
        assert_eq!(
            topic_key(45, "/bench_1", "sensor_msgs/msg/Image", &hash(), Some(CPU_BACKEND)).unwrap(),
            format!("45/bench_1/sensor_msgs::msg::dds_::Image_/{HASH}/_buf_cpu")
        );
        // Several backends round-trip in order.
        let mut two = e.clone();
        two.endpoint.as_mut().unwrap().backends = vec!["cpu".into(), "cuda_0".into()];
        let text = two.token().unwrap();
        assert!(text.ends_with("/backends:cpu:cuda_0:"), "{text}");
        assert_eq!(Entity::parse(&text), Ok(two));

        for bad in
            ["backends:", "backends::", "backends:cpu", "backend:cpu:", "backends:CPU:", "backends:a b:", "cpu:", ""]
        {
            let t = token.replace("backends:cpu:", bad);
            assert_eq!(Entity::parse(&t), Err(ProtocolError::InvalidToken(t.clone())), "{bad:?}");
        }
        assert!(matches!(topic_key(0, "/a", "p/msg/T", &hash(), Some("")), Err(ProtocolError::InvalidName(_))));
        assert!(matches!(topic_key(0, "/a", "p/msg/T", &hash(), Some("a/b")), Err(ProtocolError::InvalidName(_))));
        let mut bad_backend = e;
        bad_backend.endpoint.as_mut().unwrap().backends = vec!["Bad Name".into()];
        assert!(matches!(bad_backend.token(), Err(ProtocolError::InvalidName(_))));
    }

    #[test]
    fn namespaces_are_mangled() {
        let mut e = publisher();
        e.namespace = "/robot1/arm".into();
        e.kind = EntityKind::Subscription;
        e.endpoint.as_mut().unwrap().name = "/robot1/arm/joint_states".into();
        let token = e.token().unwrap();
        assert!(token.contains("/MS/%/%robot1%arm/crom_talker/%robot1%arm%joint_states/"), "{token}");
        assert_eq!(Entity::parse(&token), Ok(e.clone()));
        assert_eq!(e.node_fqn(), "/robot1/arm/crom_talker");
    }

    #[test]
    fn token_build_errors() {
        let with = |f: fn(&mut Entity)| {
            let mut e = publisher();
            f(&mut e);
            e.token()
        };
        assert!(matches!(with(|e| e.zid = String::new()), Err(ProtocolError::InvalidToken(_))));
        assert!(matches!(with(|e| e.zid = "ABCDEF".into()), Err(ProtocolError::InvalidToken(_))));
        assert!(matches!(with(|e| e.zid = "12/34".into()), Err(ProtocolError::InvalidToken(_))));
        assert!(matches!(with(|e| e.node_name = "a/b".into()), Err(ProtocolError::InvalidName(_))));
        assert!(matches!(with(|e| e.node_name = String::new()), Err(ProtocolError::InvalidName(_))));
        assert!(matches!(with(|e| e.namespace = "robot".into()), Err(ProtocolError::InvalidName(_))));
        assert!(matches!(with(|e| e.enclave = String::new()), Err(ProtocolError::InvalidName(_))));
        assert!(matches!(with(|e| e.endpoint.as_mut().unwrap().name = "/".into()), Err(ProtocolError::InvalidName(_))));
        assert!(matches!(with(|e| e.endpoint.as_mut().unwrap().name = "x".into()), Err(ProtocolError::InvalidName(_))));
        assert!(matches!(
            with(|e| e.endpoint.as_mut().unwrap().ros_type = "bad".into()),
            Err(ProtocolError::InvalidTypeName(_))
        ));
        // Endpoint presence must agree with the kind.
        assert!(matches!(with(|e| e.endpoint = None), Err(ProtocolError::InvalidToken(_))));
        assert!(matches!(with(|e| e.kind = EntityKind::Node), Err(ProtocolError::InvalidToken(_))));
    }

    #[test]
    fn token_parse_rejects() {
        let good_node = node().token().unwrap();
        let good_pub = publisher().token().unwrap();
        let replace = |t: &str, i: usize, v: &str| {
            let mut p: Vec<&str> = t.split('/').collect();
            p[i] = v;
            p.join("/")
        };
        let mut bad = vec![
            String::new(),
            "@ros2_lv".to_string(),
            good_node.replace("@ros2_lv", "@ros2"),
            format!("{good_node}/extra"),
            format!("{good_pub}/extra"),
            good_pub.rsplit_once('/').unwrap().0.to_string(),
            replace(&good_node, 1, "x"),
            replace(&good_node, 1, "-1"),
            replace(&good_node, 1, "4294967296"),
            replace(&good_node, 2, ""),
            replace(&good_node, 2, "XYZ"),
            replace(&good_node, 3, ""),
            replace(&good_node, 4, "1a"),
            replace(&good_node, 5, "ZZ"),
            replace(&good_node, 5, "MP"),
            replace(&good_pub, 5, "NN"),
            replace(&good_node, 6, "enclave"),
            replace(&good_node, 7, "ns"),
            replace(&good_node, 8, ""),
            replace(&good_node, 8, "%a"),
            replace(&good_pub, 9, "chatter"),
            replace(&good_pub, 9, "%"),
            replace(&good_pub, 9, "%a%%b"),
            replace(&good_pub, 10, "example_interfaces/msg/String"),
            replace(&good_pub, 11, "RIHS01_00"),
            replace(&good_pub, 12, "nonsense"),
        ];
        bad.dedup();
        for t in bad {
            assert_eq!(Entity::parse(&t), Err(ProtocolError::InvalidToken(t.clone())), "{t:?}");
        }
        assert_eq!(Entity::parse(&good_node), Ok(node()));
        assert_eq!(Entity::parse(&good_pub), Ok(publisher()));
    }

    #[test]
    fn attachment_matches_ros_bytes() {
        // First /chatter sample of a real talker.
        let wire: [u8; 33] = [
            0x03, 0, 0, 0, 0, 0, 0, 0, 0xc8, 0x36, 0x76, 0xe6, 0x07, 0xc5, 0xee, 0x18, 0x10, 0x49, 0xe0, 0x60, 0xa4,
            0x20, 0x96, 0xee, 0x6e, 0xf6, 0x6e, 0x83, 0x2e, 0xe2, 0x25, 0xb3, 0x02,
        ];
        let a = Attachment::decode(&wire).unwrap();
        assert_eq!(a.sequence, 3);
        assert_eq!(a.timestamp_ns, i64::from_le_bytes([0xc8, 0x36, 0x76, 0xe6, 0x07, 0xc5, 0xee, 0x18]));
        assert_eq!(a.gid[0], 0x49);
        assert_eq!(a.gid[15], 0x02);
        assert_eq!(&*a.encode(), &wire[..]);
    }

    #[test]
    fn attachment_limits_and_errors() {
        for (seq, ts) in [(0, 0), (1, 1), (i64::MAX, i64::MAX), (i64::MIN, i64::MIN), (-1, -1)] {
            let a = Attachment { sequence: seq, timestamp_ns: ts, gid: [0xff; 16], check: None };
            assert_eq!(Attachment::decode(&a.encode()), Ok(a));
            // Checked: the same, and its CRC after, whatever it is.
            for crc in [0, 1, 0xDEAD_BEEF, u32::MAX] {
                let a = Attachment { check: Some(crc), ..a };
                assert_eq!(a.encode().len(), ATTACHMENT_LEN + CHECK_LEN);
                assert_eq!(
                    &a.encode()[..ATTACHMENT_LEN],
                    &*Attachment { check: None, ..a }.encode(),
                    "rmw_zenoh's part"
                );
                assert_eq!(Attachment::decode(&a.encode()), Ok(a));
            }
        }
        let good: [u8; ATTACHMENT_LEN] =
            (*Attachment { sequence: 1, timestamp_ns: 2, gid: [7; 16], check: None }.encode()).try_into().unwrap();
        // What follows without the mark is not a check.
        let mut unmarked = good.to_vec();
        unmarked.extend_from_slice(&[0, 1, 2, 3, 4]);
        assert_eq!(Attachment::decode(&unmarked), Err(ProtocolError::InvalidAttachment));
        let mut short = good.to_vec();
        short.extend_from_slice(&[CHECK_MARK, 1, 2, 3]);
        assert_eq!(Attachment::decode(&short), Err(ProtocolError::InvalidAttachment));
        assert_eq!(Attachment::decode(&[]), Err(ProtocolError::InvalidAttachment));
        assert_eq!(Attachment::decode(&good[..32]), Err(ProtocolError::InvalidAttachment));
        let mut long = good.to_vec();
        long.push(0);
        assert_eq!(Attachment::decode(&long), Err(ProtocolError::InvalidAttachment));
        for wrong_len in [0u8, 15, 17, 255] {
            let mut b = good;
            b[16] = wrong_len;
            assert_eq!(Attachment::decode(&b), Err(ProtocolError::InvalidAttachment));
        }
    }

    #[test]
    fn errors_have_distinct_text() {
        let texts = [
            ProtocolError::InvalidName("x".into()).to_string(),
            ProtocolError::InvalidTypeName("x".into()).to_string(),
            ProtocolError::InvalidToken("x".into()).to_string(),
            ProtocolError::InvalidQos("x".into()).to_string(),
            ProtocolError::InvalidAttachment.to_string(),
        ];
        let mut u = texts.to_vec();
        u.sort();
        u.dedup();
        assert_eq!(u.len(), 5);
        let _: &dyn std::error::Error = &ProtocolError::InvalidAttachment;
    }
}

#[cfg(test)]
mod key_patterns {
    use super::topic_key;
    use crom_core::keys::{action_pattern, covers, data_pattern};
    use crom_idl::TypeHash;

    // The patterns of the access rules cover the data keys rmw_zenoh uses, and only them.
    #[test]
    fn the_access_patterns_cover_the_data_keys() {
        let hash = TypeHash([7; 32]);
        let data = |t: &str| topic_key(3, t, "nav_msgs/msg/Odometry", &hash, None).unwrap();
        assert!(covers(&data_pattern("/odom"), &data("/odom")));
        assert!(!covers(&data_pattern("/odom"), &data("/odom/raw")));
        assert!(covers(&data_pattern("/map*"), &data("/map_updates")));
        assert!(covers(&data_pattern("/robot/*"), &data("/robot/a/b")));
        assert!(!covers(&data_pattern("/robot/*"), &data("/other/a")));
        assert!(covers(&data_pattern(&action_pattern("/nav")), &data("/nav/_action/feedback")));
        let buffered = topic_key(3, "/img", "sensor_msgs/msg/Image", &hash, Some("cpu")).unwrap();
        assert!(covers(&data_pattern("/img"), &buffered));
    }
}
