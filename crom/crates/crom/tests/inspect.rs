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

//! The shared memory of a domain looked at from outside, with crom alone (D-125).

use crom::inspect::{slots, Changes};
use crom::{Component, Domain, Options};
use crom_idl::MemorySource;
use std::path::PathBuf;

struct TestDomain(PathBuf);

impl TestDomain {
    fn new() -> Self {
        static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let dir = PathBuf::from(format!("/dev/shm/crom-inspect-test-{}-{n}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain(dir)
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(9, &self.0).unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn text(data: &str) -> Vec<u8> {
    let mut out = crom::cdr::HEADER_LE.to_vec();
    out.extend_from_slice(&(data.len() as u32 + 1).to_le_bytes());
    out.extend_from_slice(data.as_bytes());
    out.push(0);
    out
}

#[test]
fn who_writes_and_reads_a_topic_and_when_writers_change_is_seen_from_outside() {
    let t = TestDomain::new();
    let mut interfaces = MemorySource::new();
    interfaces.insert("test_msgs/msg/Text", "string data");
    let mut c = Component::builder("seen").domain(t.domain()).interfaces(interfaces).build().unwrap();
    let changes = Changes::open(&t.domain()).unwrap();
    let before = changes.value();
    assert!(slots(&t.domain(), "/looked").is_empty(), "nobody writes it yet");
    let mut out = c.connect_out_bytes("/looked", "test_msgs/msg/Text", Options::default()).unwrap();
    assert_ne!(changes.value(), before, "a writer came");
    let mut input = c.connect_in_bytes("/looked", "test_msgs/msg/Text", Options::default()).unwrap();
    out.set(&text("hi")).unwrap();
    let _ = input.take().unwrap();
    let found = slots(&t.domain(), "/looked");
    assert_eq!(found.len(), 1, "{found:?}");
    let (writer, info) = &found[0];
    assert!(!writer.is_empty() && info.seq == 1 && info.writer_alive, "{found:?}");
    assert_eq!(info.readers.len(), 1, "the reader is in it");
    assert!(crom::inspect::refused_by(&t.domain(), "/looked").is_empty(), "nothing refused");
    assert!(slots(&t.domain(), "/elsewhere").is_empty());
}
