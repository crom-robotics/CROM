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

//! The memory a component costs (D-31, Aud-26): less than 1 MiB without its data. Measured as
//! the anonymous memory (heap, stacks) the process grows by for each component with an input
//! and an output, once what a process makes once is made. The data of its topics is shared
//! memory, and not counted here: it is what the component declares (see docs/memory.md).

use crom::{Component, Domain, Message, MessageError};
use crom_idl::MemorySource;
use std::path::PathBuf;

const TEXT: &str = "test_msgs/msg/Text";

#[derive(Debug, Clone, PartialEq)]
struct Text(String);

impl Message for Text {
    const TYPE: &'static str = TEXT;

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        out.extend_from_slice(&crom::cdr::HEADER_LE);
        out.extend_from_slice(&(self.0.len() as u32 + 1).to_le_bytes());
        out.extend_from_slice(self.0.as_bytes());
        out.push(0);
        Ok(())
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        let text = bytes.get(8..bytes.len().saturating_sub(1)).ok_or(MessageError("short".into()))?;
        Ok(Text(String::from_utf8_lossy(text).into_owned()))
    }
}

// A field of /proc/self/smaps_rollup, in KiB.
fn kib(field: &str) -> u64 {
    let text = std::fs::read_to_string("/proc/self/smaps_rollup").unwrap();
    text.lines()
        .find_map(|l| l.strip_prefix(field)?.strip_prefix(':')?.split_whitespace().next()?.parse().ok())
        .unwrap_or_else(|| panic!("no {field} in smaps_rollup"))
}

fn component(dir: &PathBuf, name: &str, n: usize) -> (Component<MemorySource>, crom::Out<Text>, crom::In<Text>) {
    let mut source = MemorySource::new();
    source.insert(TEXT, "string data");
    let domain = Domain::with_dir(7, dir).unwrap();
    let mut c = Component::builder(name).domain(domain).interfaces(source).build().unwrap();
    let mut out = c.connect_out::<Text>(&format!("/budget/t{n}")).unwrap();
    let mut input = c.connect_in::<Text>(&format!("/budget/t{n}")).unwrap();
    out.set(&Text("a reading".into())).unwrap();
    assert!(input.get().unwrap().is_some());
    (c, out, input)
}

#[test]
fn a_component_costs_less_than_a_mebibyte_without_its_data() {
    let dir = PathBuf::from(format!("/dev/shm/crom-budget-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    // What a process makes once: the first component, its threads, what it reads once.
    let first = component(&dir, "first", 0);
    let before = kib("Anonymous");
    const N: usize = 10;
    let many: Vec<_> = (1..=N).map(|n| component(&dir, &format!("c{n}"), n)).collect();
    let after = kib("Anonymous");
    let each = after.saturating_sub(before) / N as u64;
    println!("anonymous memory: {before} KiB with one component, {after} KiB with {} ({each} KiB each)", N + 1);
    assert!(each < 1024, "a component costs {each} KiB without its data: more than 1 MiB (D-31)");
    drop((many, first));
    let _ = std::fs::remove_dir_all(&dir);
}
