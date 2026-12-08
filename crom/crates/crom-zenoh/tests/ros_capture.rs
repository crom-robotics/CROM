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

//! Checks the protocol module against what real ROS 2 Rolling nodes put on Zenoh.

use crom_idl::{Registry, ShareDirs};
use crom_zenoh::protocol::{topic_key, Attachment, Entity, EntityKind, ProtocolError};

const TOKENS: &str = include_str!("data/liveliness_rolling.txt");
const SAMPLES: &str = include_str!("data/samples_rolling.txt");

fn lines(text: &'static str) -> impl Iterator<Item = &'static str> {
    text.lines().filter(|l| !l.starts_with('#') && !l.is_empty())
}

// Every captured token parses, and building it again gives the same text.
#[test]
fn every_ros_token_round_trips() {
    let mut kinds = std::collections::BTreeMap::new();
    for token in lines(TOKENS) {
        let e = Entity::parse(token).unwrap_or_else(|err| panic!("{token}: {err}"));
        assert_eq!(e.token().as_deref(), Ok(token));
        assert_eq!(e.endpoint.is_none(), e.kind == EntityKind::Node);
        *kinds.entry(e.kind.code()).or_insert(0usize) += 1;
    }
    println!("tokens by kind: {kinds:?}");
    // The capture must exercise every kind, or this test proves little.
    for code in ["NN", "MP", "MS", "SS", "SC"] {
        assert!(kinds.get(code).copied().unwrap_or(0) >= 1, "no {code} token in the capture");
    }
    assert!(kinds.values().sum::<usize>() >= 50);
}

#[test]
fn namespaced_node_is_understood() {
    let e = lines(TOKENS)
        .map(|t| Entity::parse(t).unwrap())
        .find(|e| e.kind == EntityKind::Subscription && e.node_name == "my_listener")
        .expect("captured subscriber");
    assert_eq!(e.namespace, "/robot1");
    assert_eq!(e.node_fqn(), "/robot1/my_listener");
    let ep = e.endpoint.unwrap();
    assert_eq!(ep.name, "/robot1/chatter");
    assert_eq!(ep.ros_type, "example_interfaces/msg/String");
    assert_eq!(ep.qos.depth, 10);
}

// The type hash inside each token is the one crom-idl computes for that type.
#[test]
fn token_hashes_match_our_type_hashes() {
    let dirs = ShareDirs::from_env();
    assert!(!dirs.dirs().is_empty(), "no ROS share directory found: run inside a ROS environment");
    let mut reg = Registry::new(dirs);
    let (mut checked, mut with_backends) = (0, 0);
    for token in lines(TOKENS) {
        let entity = Entity::parse(token).unwrap();
        let Some(ep) = entity.endpoint else { continue };
        assert_eq!(reg.hash(&ep.ros_type).unwrap(), ep.type_hash, "{}", ep.ros_type);
        // ROS announces buffer backends exactly for the topics whose type we classify as
        // carrying a byte buffer. Services never do, whatever their types hold.
        let is_topic = matches!(entity.kind, EntityKind::Publisher | EntityKind::Subscription);
        let buffered = is_topic && reg.description(&ep.ros_type).unwrap().has_byte_buffer();
        assert_eq!(!ep.backends.is_empty(), buffered, "{} ({})", ep.ros_type, entity.kind.code());
        if buffered {
            with_backends += 1;
        }
        checked += 1;
    }
    assert!(checked >= 30, "only {checked} endpoints checked");
    assert!(with_backends >= 5, "the capture must include buffer types, found {with_backends}");
}

// The key a ROS publisher uses is the one we derive from its liveliness token.
#[test]
fn sample_keys_and_attachments_match() {
    let dirs = ShareDirs::from_env();
    assert!(!dirs.dirs().is_empty(), "no ROS share directory found: run inside a ROS environment");
    let mut reg = Registry::new(dirs);
    let publishers: Vec<_> =
        lines(TOKENS).map(|t| Entity::parse(t).unwrap()).filter(|e| e.kind == EntityKind::Publisher).collect();
    let mut keys = std::collections::BTreeSet::new();
    for e in &publishers {
        let ep = e.endpoint.as_ref().unwrap();
        let backend = ep.backends.first().map(String::as_str);
        keys.insert(topic_key(e.domain_id, &ep.name, &ep.ros_type, &reg.hash(&ep.ros_type).unwrap(), backend).unwrap());
    }

    // Sequence numbers are per publisher (GID), not per key.
    let (mut samples, mut last) = (0, std::collections::BTreeMap::<(&str, [u8; 16]), i64>::new());
    for line in lines(SAMPLES) {
        let mut cols = line.split('\t');
        let (key, att) = (cols.next().unwrap(), cols.next().unwrap());
        assert!(keys.contains(key), "sample on a key no captured publisher announces: {key}");
        let bytes: Vec<u8> =
            (0..att.len()).step_by(2).map(|i| u8::from_str_radix(&att[i..i + 2], 16).unwrap()).collect();
        let a = Attachment::decode(&bytes).unwrap_or_else(|e| panic!("{key}: {e}"));
        assert_eq!(a.encode()[..], bytes[..]);
        assert!(a.sequence >= 1, "sequence numbers start at 1");
        // 2026 in nanoseconds since the epoch, to catch a wrong field order.
        assert!(a.timestamp_ns > 1_700_000_000_000_000_000, "{}", a.timestamp_ns);
        if let Some(prev) = last.insert((key, a.gid), a.sequence) {
            assert!(a.sequence > prev, "{key}: sequence must grow");
        }
        samples += 1;
    }
    assert!(samples >= 10, "only {samples} samples");
    assert_eq!(Attachment::decode(&[0; 5]), Err(ProtocolError::InvalidAttachment));
}
