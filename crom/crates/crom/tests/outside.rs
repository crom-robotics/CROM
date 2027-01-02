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

//! What a publisher outside CROM sent, published here as it is (D-197): the stamps of its
//! headers moved to the clock of the domain when its clock is off, as the gateway does.

use crom::testing::TestDomain;
use crom::types::MemorySource;
use crom::{Component, Options};
use std::time::Duration;

const HEADER: &str = "std_msgs/msg/Header";

fn component(t: &TestDomain, name: &str) -> Component<MemorySource> {
    let mut s = MemorySource::new();
    s.insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec");
    s.insert(HEADER, "builtin_interfaces/Time stamp\nstring frame_id");
    Component::builder(name).domain(t.domain()).interfaces(s).build().unwrap()
}

// A std_msgs/msg/Header in CDR, stamped `stamp_ns`.
fn header(stamp_ns: i64, frame: &str) -> Vec<u8> {
    let mut out = vec![0, 1, 0, 0];
    out.extend_from_slice(&((stamp_ns / 1_000_000_000) as i32).to_le_bytes());
    out.extend_from_slice(&((stamp_ns % 1_000_000_000) as u32).to_le_bytes());
    out.extend_from_slice(&(frame.len() as u32 + 1).to_le_bytes());
    out.extend_from_slice(frame.as_bytes());
    out.push(0);
    out
}

fn stamp_of(bytes: &[u8]) -> i64 {
    let sec = i32::from_le_bytes(bytes[4..8].try_into().unwrap());
    let nanosec = u32::from_le_bytes(bytes[8..12].try_into().unwrap());
    i64::from(sec) * 1_000_000_000 + i64::from(nanosec)
}

fn wall() -> i64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_nanos() as i64
}

// Whether the definitions of ROS 2 are installed here: where the headers of a type are is
// read from them.
fn ros_is_installed() -> bool {
    let installed = crom_idl::Registry::new(crom_idl::ShareDirs::from_env()).description(HEADER).is_ok();
    if !installed {
        eprintln!("the ROS 2 messages are not installed here: the stamps are not tried");
    }
    installed
}

#[test]
fn what_is_not_a_cdr_message_is_refused_and_nothing_is_published() {
    let t = TestDomain::new();
    let mut c = component(&t, "bridge");
    let mut out = c.connect_out_bytes("/odom", HEADER, Options::default()).unwrap();
    let mut input = c.connect_in_bytes("/odom", HEADER, Options::default()).unwrap();
    let refused = out.set_from_outside(b"not cdr", [1; 16], wall());
    assert!(matches!(&refused, Err(crom::Error::Argument(why)) if why.contains("/odom")), "{refused:?}");
    assert!(input.take().unwrap().is_none());
    // One that is, as it is.
    let message = header(0, "base");
    let (seq, _) = out.set_from_outside(&message, [1; 16], wall()).unwrap();
    assert_eq!(seq, 1);
    assert_eq!(input.take().unwrap().unwrap().0, &message[..]);
}

#[test]
fn a_message_larger_than_the_output_makes_it_grow() {
    let t = TestDomain::new();
    let mut c = component(&t, "bridge");
    let mut out = c.connect_out_bytes("/odom", HEADER, Options::with_capacity(32)).unwrap();
    let mut input = c.connect_in_bytes("/odom", HEADER, Options::default()).unwrap();
    let message = header(0, &"f".repeat(4096));
    assert!(message.len() > out.capacity());
    out.set_from_outside(&message, [2; 16], wall()).unwrap();
    assert!(out.capacity() >= message.len());
    let mut got = None;
    crom::testing::wait_until(
        || {
            got = input.take().unwrap().map(|(bytes, _)| bytes.to_vec());
            got.is_some()
        },
        "the message of the grown output",
        Duration::from_secs(10),
    );
    assert_eq!(got.unwrap(), message);
}

#[test]
fn the_stamps_of_a_clock_that_is_off_are_moved_and_it_is_said_once() {
    if !ros_is_installed() {
        return;
    }
    let t = TestDomain::new();
    let mut c = component(&t, "bridge");
    let mut out = c.connect_out_bytes("/odom", HEADER, Options::default()).unwrap();
    let mut input = c.connect_in_bytes("/odom", HEADER, Options::default()).unwrap();
    // The base of a robot whose clock is 1.5 s behind, stamping 10 ms before sending.
    const BEHIND: i64 = 1_500_000_000;
    let (mut said, mut quiet, mut last) = (Vec::new(), 0, 0);
    for _ in 0..40 {
        let sent = wall() - BEHIND;
        last = sent - 10_000_000;
        let (_, changes) = out.set_from_outside(&header(last, "base"), [3; 16], sent).unwrap();
        quiet += usize::from(changes.is_empty());
        said.extend(changes.iter().map(|c| c.text()));
        std::thread::sleep(Duration::from_millis(40));
    }
    // Said when it is learnt, not with every message.
    assert_eq!(said.len(), 1, "{said:?}");
    assert!(said[0].contains("a clock outside is") && said[0].contains("/odom"), "{said:?}");
    assert!(quiet >= 30, "{quiet} messages said nothing");
    let mut newest = None;
    while let Some((bytes, _)) = input.take().unwrap() {
        newest = Some(stamp_of(bytes));
    }
    let newest = newest.expect("what was published");
    // Its header is of this clock now: moved by how far the other is.
    assert!((newest - (last + BEHIND)).abs() < 50_000_000, "{} ms", (newest - last - BEHIND) / 1_000_000);
    assert!((wall() - newest).abs() < 500_000_000);
}
