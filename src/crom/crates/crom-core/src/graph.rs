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

//! What exists outside this machine's store: ROS 2 nodes and the CROM components
//! of other machines, with their topics and services.
//!
//! The daemon learns it from Zenoh and keeps a snapshot in a file of the domain
//! directory, so that tools read it like everything else: at once and without
//! joining the network. What is local is not in it; the endpoint records are.

use std::fmt::Write as _;
use std::io;
use std::path::{Path, PathBuf};

/// Name of the snapshot file inside the domain directory.
pub const FILE: &str = ".graph";

/// What an entry is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum GraphKind {
    /// A node (a ROS 2 node or a CROM component).
    Node,
    /// A publisher of a topic.
    Publisher,
    /// A subscription to a topic.
    Subscription,
    /// A service server.
    ServiceServer,
    /// A service client.
    ServiceClient,
}

impl GraphKind {
    const ALL: [(GraphKind, &'static str); 5] = [
        (GraphKind::Node, "node"),
        (GraphKind::Publisher, "pub"),
        (GraphKind::Subscription, "sub"),
        (GraphKind::ServiceServer, "srv"),
        (GraphKind::ServiceClient, "cli"),
    ];

    fn code(self) -> &'static str {
        Self::ALL.iter().find(|(k, _)| *k == self).map_or("node", |(_, c)| c)
    }

    fn parse(code: &str) -> Option<Self> {
        Self::ALL.iter().find(|(_, c)| *c == code).map(|(k, _)| *k)
    }
}

/// One entity outside this machine's store.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct GraphEntry {
    /// What it is.
    pub kind: GraphKind,
    /// Machine of the CROM daemon that announces it; empty for a ROS 2 node,
    /// which does not say where it runs.
    pub host: String,
    /// Network session that announces it: one per ROS 2 process, one per CROM daemon.
    pub session: String,
    /// Fully qualified node name.
    pub node: String,
    /// Topic or service name; empty for a node.
    pub name: String,
    /// ROS type, `pkg/msg/Name` or `pkg/srv/Name`; empty for a node.
    pub ros_type: String,
}

impl GraphEntry {
    /// Whether it is a component of a CROM system on another machine (otherwise, a ROS 2 node).
    pub fn is_crom(&self) -> bool {
        !self.host.is_empty()
    }
}

/// Everything the daemon sees outside, at one instant.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct GraphSnapshot {
    /// Process of the daemon that wrote it.
    pub daemon_pid: u32,
    /// Name of this machine, as the daemon announces it to the others.
    pub host: String,
    /// The entities, sorted.
    pub entries: Vec<GraphEntry>,
}

// Fields are separated by tabs: none may contain one, or a line break.
fn clean(field: &str) -> String {
    field.chars().map(|c| if c.is_control() { '_' } else { c }).collect()
}

impl GraphSnapshot {
    /// Text form: a header line, then one line per entry.
    pub fn to_text(&self) -> String {
        let mut out = format!("cromd\t{}\t{}\n", self.daemon_pid, clean(&self.host));
        for e in &self.entries {
            let _ = writeln!(
                out,
                "{}\t{}\t{}\t{}\t{}\t{}",
                e.kind.code(),
                clean(&e.host),
                clean(&e.session),
                clean(&e.node),
                clean(&e.name),
                clean(&e.ros_type)
            );
        }
        out
    }

    /// Parses the text form; `None` if it is not one.
    pub fn parse(text: &str) -> Option<Self> {
        let mut lines = text.lines();
        let mut header = lines.next()?.split('\t');
        if header.next()? != "cromd" {
            return None;
        }
        let daemon_pid = header.next()?.parse().ok()?;
        let host = header.next()?.to_string();
        if header.next().is_some() {
            return None;
        }
        let mut entries = Vec::new();
        for line in lines {
            let fields: Vec<&str> = line.split('\t').collect();
            let [kind, host, session, node, name, ros_type] = fields.as_slice() else { return None };
            entries.push(GraphEntry {
                kind: GraphKind::parse(kind)?,
                host: host.to_string(),
                session: session.to_string(),
                node: node.to_string(),
                name: name.to_string(),
                ros_type: ros_type.to_string(),
            });
        }
        Some(GraphSnapshot { daemon_pid, host, entries })
    }

    /// Where the snapshot of a domain directory is.
    pub fn path(domain_dir: &Path) -> PathBuf {
        domain_dir.join(FILE)
    }

    /// Writes the snapshot; readers see the old one or the new one, never a part.
    pub fn write(&self, domain_dir: &Path) -> io::Result<()> {
        let tmp = domain_dir.join(format!("{FILE}.{}.tmp", std::process::id()));
        crate::endpoint::write_private(&tmp, &self.to_text())?;
        std::fs::rename(&tmp, Self::path(domain_dir)).map_err(|e| {
            let _ = std::fs::remove_file(&tmp);
            e
        })
    }

    /// Reads the snapshot. `None` when there is none: no daemon serves the domain.
    pub fn read(domain_dir: &Path) -> io::Result<Option<Self>> {
        match std::fs::read_to_string(Self::path(domain_dir)) {
            Ok(text) => Ok(Self::parse(&text)),
            Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(None),
            Err(e) => Err(e),
        }
    }

    /// Removes the snapshot, when the daemon stops.
    pub fn remove(domain_dir: &Path) {
        let _ = std::fs::remove_file(Self::path(domain_dir));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(kind: GraphKind, host: &str, node: &str, name: &str, ros_type: &str) -> GraphEntry {
        GraphEntry {
            kind,
            host: host.into(),
            session: "abc123".into(),
            node: node.into(),
            name: name.into(),
            ros_type: ros_type.into(),
        }
    }

    fn sample() -> GraphSnapshot {
        GraphSnapshot {
            daemon_pid: 4242,
            host: "robot-a".into(),
            entries: vec![
                entry(GraphKind::Node, "", "/talker", "", ""),
                entry(GraphKind::Publisher, "", "/talker", "/chatter", "std_msgs/msg/String"),
                entry(GraphKind::Subscription, "robot-b", "/ns/listener", "/chatter", "std_msgs/msg/String"),
                entry(GraphKind::ServiceServer, "", "/server", "/add", "example_interfaces/srv/AddTwoInts"),
                entry(GraphKind::ServiceClient, "robot-b", "/client", "/add", "example_interfaces/srv/AddTwoInts"),
            ],
        }
    }

    fn temp_dir(tag: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("crom-graph-{}-{}", tag, std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn text_round_trip() {
        let s = sample();
        assert_eq!(GraphSnapshot::parse(&s.to_text()), Some(s.clone()));
        assert!(s.to_text().starts_with("cromd\t4242\trobot-a\nnode\t\tabc123\t/talker\t\t\n"));
        let empty = GraphSnapshot { daemon_pid: 1, host: String::new(), entries: vec![] };
        assert_eq!(empty.to_text(), "cromd\t1\t\n");
        assert_eq!(GraphSnapshot::parse(&empty.to_text()), Some(empty));
        assert!(!s.entries[0].is_crom() && s.entries[2].is_crom());
    }

    #[test]
    fn control_characters_cannot_break_the_format() {
        let mut s = sample();
        s.host = "bad\thost\nname".into();
        s.entries[1].name = "/a\tb".into();
        let parsed = GraphSnapshot::parse(&s.to_text()).unwrap();
        assert_eq!(parsed.host, "bad_host_name");
        assert_eq!(parsed.entries[1].name, "/a_b");
        assert_eq!(parsed.entries.len(), s.entries.len());
    }

    #[test]
    fn parse_rejects_what_is_not_a_snapshot() {
        let good = sample().to_text();
        for bad in [
            "",
            "hello\n",
            "cromd\n",
            "cromd\tx\thost\n",
            "cromd\t1\n",
            "cromd\t1\thost\textra\n",
            "cromd\t1\thost\nnode\t\tabc\t/n\t\n",
            "cromd\t1\thost\nnode\t\tabc\t/n\t\t\textra\n",
            "cromd\t1\thost\nthing\t\tabc\t/n\t\t\n",
            "cromd\t1\thost\n\n",
        ] {
            assert_eq!(GraphSnapshot::parse(bad), None, "{bad:?}");
        }
        assert!(GraphSnapshot::parse(&good).is_some());
    }

    #[test]
    fn file_lifecycle() {
        let dir = temp_dir("file");
        assert_eq!(GraphSnapshot::read(&dir).unwrap(), None, "no daemon, no snapshot");
        let s = sample();
        s.write(&dir).unwrap();
        assert_eq!(GraphSnapshot::read(&dir).unwrap(), Some(s.clone()));
        // Replaced as a whole, and no temporary file is left.
        let other = GraphSnapshot { entries: vec![], ..s };
        other.write(&dir).unwrap();
        assert_eq!(GraphSnapshot::read(&dir).unwrap(), Some(other));
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 1);
        // Garbage in the file reads as no snapshot.
        std::fs::write(GraphSnapshot::path(&dir), "garbage").unwrap();
        assert_eq!(GraphSnapshot::read(&dir).unwrap(), None);
        GraphSnapshot::remove(&dir);
        GraphSnapshot::remove(&dir);
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 0);
        // A directory that does not exist cannot be written to.
        assert!(sample().write(&dir.join("missing")).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
