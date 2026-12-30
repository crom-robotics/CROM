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

//! A real-time input of a writer that grows (D-177): it reads an elastic writer in a bounded
//! number of tries, a read overtaken at every try is busy (counted, the value kept), and only
//! an input that asks for wait-free reads refuses such a writer.

use crom::{Component, Domain, Error, Message, MessageError, Options, Port, Realtime, Schedule, Transform};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

const TEXT: &str = "test_msgs/msg/Text";
const TF: &str = "tf2_msgs/msg/TFMessage";

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-bounded-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(7, &self.dir).unwrap()
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        component(&self.domain(), name)
    }
}

fn component(domain: &Domain, name: &str) -> Component<MemorySource> {
    let mut s = MemorySource::new();
    s.insert(TEXT, "string data")
        .insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec")
        .insert("std_msgs/msg/Header", "builtin_interfaces/Time stamp\nstring frame_id")
        .insert("geometry_msgs/msg/Vector3", "float64 x\nfloat64 y\nfloat64 z")
        .insert("geometry_msgs/msg/Quaternion", "float64 x 0\nfloat64 y 0\nfloat64 z 0\nfloat64 w 1")
        .insert("geometry_msgs/msg/Transform", "Vector3 translation\nQuaternion rotation")
        .insert(
            "geometry_msgs/msg/TransformStamped",
            "std_msgs/Header header\nstring child_frame_id\nTransform transform",
        )
        .insert(TF, "geometry_msgs/TransformStamped[] transforms");
    Component::builder(name).domain(domain.clone()).interfaces(s).build().unwrap()
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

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
        let len = bytes.get(4..8).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize);
        match len.and_then(|l| bytes.get(8..8 + l.checked_sub(1)?)) {
            Some(text) => Ok(Text(String::from_utf8(text.to_vec()).map_err(|e| MessageError(e.to_string()))?)),
            None => Err(MessageError("truncated string".into())),
        }
    }
}

// An elastic writer of `topic` that writes as fast as it can, from its own thread, until
// `done`; it says when it wrote its first message.
fn flat_out(
    domain: Domain,
    topic: &'static str,
    done: Arc<AtomicBool>,
    first: Arc<AtomicBool>,
) -> std::thread::JoinHandle<u64> {
    std::thread::spawn(move || {
        let mut c = component(&domain, "flat_out");
        let mut out = c.connect_out::<Text>(topic).unwrap();
        let mut n = 0u64;
        while !done.load(Ordering::Relaxed) {
            n += 1;
            out.set(&Text(format!("m{}", n % 10))).unwrap();
            first.store(true, Ordering::Relaxed);
        }
        n
    })
}

fn wait_for(flag: &AtomicBool) {
    let start = Instant::now();
    while !flag.load(Ordering::Relaxed) {
        assert!(start.elapsed() < Duration::from_secs(10), "the writer never wrote");
        std::thread::sleep(Duration::from_millis(1));
    }
}

// A real-time input under a writer that writes continuously from another core: every read
// ends after a bounded number of tries; one overtaken at every try is busy, counted, and the
// input keeps what it held (D-177). Three reads are overtaken on purpose: the busy reads are
// a fact of the test, not a race with the writer it may lose.
#[test]
fn a_real_time_input_under_a_writer_that_never_stops_counts_its_busy_reads_and_keeps_its_value() {
    let t = TestDomain::new();
    let done = Arc::new(AtomicBool::new(false));
    let first = Arc::new(AtomicBool::new(false));
    let writer = flat_out(t.domain(), "/fast", Arc::clone(&done), Arc::clone(&first));
    wait_for(&first);
    let mut c = t.component("reader");
    let mut input = c.connect_in::<Text>("/fast").unwrap();
    // As a real-time cycle readies it: reads in a bounded number of tries from now on.
    input.prepare_realtime().unwrap();
    // The first value, once its writer took the reader.
    let start = Instant::now();
    while input.get().unwrap().is_none() {
        assert!(start.elapsed() < Duration::from_secs(10), "the writer never took the reader");
        input.between_cycles();
    }
    input.overtake_reads_for_tests(3);
    let (mut reads, mut worst) = (0u64, Duration::ZERO);
    while reads < 10_000 {
        input.between_cycles();
        let at = Instant::now();
        let held = input.get().unwrap().is_some();
        worst = worst.max(at.elapsed());
        reads += 1;
        assert!(held, "the input lost its value at read {reads}");
    }
    done.store(true, Ordering::SeqCst);
    let written = writer.join().unwrap();
    let busy = input.busy();
    println!("{written} written, {reads} reads, {busy} busy, worst read {worst:?}");
    // The three, and any the writer overtook sixteen times in a row by itself.
    assert!(busy >= 3, "{reads} reads, three overtaken on purpose, and {busy} busy");
    assert!(busy < reads);
}

// The same in real-time cycles: the status page of the cycle says the busy reads of its inputs
// (`crom ps`), and a step stays bounded (its worst time is reported).
#[test]
fn the_status_page_of_a_real_time_cycle_says_its_busy_reads() {
    let t = TestDomain::new();
    let done = Arc::new(AtomicBool::new(false));
    let first = Arc::new(AtomicBool::new(false));
    let writer = flat_out(t.domain(), "/fast", Arc::clone(&done), Arc::clone(&first));
    wait_for(&first);
    let mut c = t.component("controller");
    let mut input = c.connect_in::<Text>("/fast").unwrap();
    input.overtake_reads_for_tests(3);
    let domain = t.domain();
    let (mut worst, mut pages, mut busy_seen) = (Duration::ZERO, Vec::new(), 0u64);
    let schedule = Schedule::every(Duration::from_micros(500))
        .handle_signals(false)
        .realtime(Realtime::IfPermitted)
        .max_cycles(120_000);
    c.run(schedule, &mut input, |cycle, input| {
        let at = Instant::now();
        input.get()?;
        worst = worst.max(at.elapsed());
        // Said between cycles: looked at a few cycles after the first busy read.
        if input.busy() > 0 && busy_seen == 0 {
            busy_seen = cycle.number();
        }
        if busy_seen > 0 && cycle.number() >= busy_seen + 3 {
            pages.push(crom::system::answer(&domain, "ps", None).map_err(Error::Argument)?);
            cycle.stop();
        }
        Ok(())
    })
    .unwrap();
    done.store(true, Ordering::SeqCst);
    writer.join().unwrap();
    println!("busy {} after {busy_seen} cycles, worst read in a step {worst:?}", input.busy());
    assert!(busy_seen > 0, "three reads overtaken on purpose, and none busy in 120000 cycles");
    let says = |p: &String| p.contains("\"busy\": ") || p.contains("\"busy\":");
    assert!(pages.iter().any(says), "{pages:?}");
    let zero = pages.iter().all(|p| p.contains("\"busy\": 0,") || p.contains("\"busy\":0,"));
    assert!(!zero, "the page says no busy read: {pages:?}");
}

// A writer that grows while a real-time reader holds a sample of its old slot (D-165): what
// it holds stays whole for the rest of the step, no read is busy, and a later cycle reads the
// new slot, once the discoverer prepared it: waited for as that fact, not as a count of cycles.
#[test]
fn a_writer_that_grows_while_a_real_time_reader_holds_its_old_slot() {
    let t = TestDomain::new();
    let mut w = t.component("writer");
    let mut out = w.connect_out_bytes("/grows", TEXT, Options::with_capacity(16)).unwrap();
    let short = Text("short".into());
    let mut bytes = Vec::new();
    short.encode(&mut bytes).unwrap();
    out.set(&bytes).unwrap();
    let mut c = t.component("reader");
    let mut input = c.connect_in_bytes("/grows", TEXT, Options::default()).unwrap();
    let long = Text("a message much longer than sixteen bytes".into());
    let mut long_bytes = Vec::new();
    long.encode(&mut long_bytes).unwrap();
    let mut seen = Vec::new();
    let schedule = Schedule::every(Duration::from_millis(10)).handle_signals(false).realtime(Realtime::IfPermitted);
    // A cycle every 10 ms: ten seconds to see the new slot, only if something is wrong.
    c.run(schedule.max_cycles(1000), &mut input, |cycle, input| {
        let held = input.latest()?.map(|(b, _)| b.to_vec());
        if cycle.number() == 1 {
            // It grows to a new slot and writes it again and again while the old one is held.
            for _ in 0..200 {
                out.set(&long_bytes)?;
            }
            let again = input.latest()?.map(|(b, _)| b.to_vec());
            assert_eq!(again, held, "what it held changed within the step");
        }
        if held.as_deref() == Some(long_bytes.as_slice()) {
            cycle.stop();
        }
        seen.push(held);
        Ok(())
    })
    .unwrap();
    assert_eq!(seen[0].as_deref(), Some(bytes.as_slice()));
    assert_eq!(seen.last().unwrap().as_deref(), Some(long_bytes.as_slice()), "the new slot never read");
    // Until then, the old value, whole: never nothing, never a mix.
    assert!(seen[..seen.len() - 1].iter().all(|h| h.as_deref() == Some(bytes.as_slice())), "{seen:?}");
    assert_eq!(input.busy(), 0);
}

// An input that asks for wait-free reads refuses a writer without help: the run does not
// start; one with help (a fixed writer) is read. Without it the same writer is read (D-177).
#[test]
fn an_input_that_asks_for_wait_free_reads_refuses_a_writer_without_help() {
    let t = TestDomain::new();
    let mut w = t.component("writer");
    let mut elastic = w.connect_out::<Text>("/elastic").unwrap();
    elastic.set(&Text("grows".into())).unwrap();
    let schedule = || Schedule::every(Duration::from_millis(5)).handle_signals(false).max_cycles(3);
    let mut c = t.component("strict");
    let mut input = c.connect_in_with::<Text>("/elastic", Options::default().wait_free()).unwrap();
    match c.run(schedule().realtime(Realtime::IfPermitted), &mut input, |_, _| Ok(())) {
        Err(Error::Options { topic, reason }) => {
            assert_eq!(topic, "/elastic");
            assert!(reason.contains("asks for wait-free reads"), "{reason}");
        }
        other => panic!("not refused: {other:?}"),
    }
    // Outside real time nothing is asked of it: it reads.
    let mut got = None;
    c.run(schedule(), &mut input, |_, input| {
        got = input.get()?.cloned();
        Ok(())
    })
    .unwrap();
    assert_eq!(got, Some(Text("grows".into())));
    // Without wait_free, a real-time cycle reads it, bounded.
    let mut c = t.component("bounded");
    let mut input = c.connect_in::<Text>("/elastic").unwrap();
    let mut got = None;
    c.run(schedule().realtime(Realtime::IfPermitted), &mut input, |_, input| {
        got = input.get()?.cloned();
        Ok(())
    })
    .unwrap();
    assert_eq!(got, Some(Text("grows".into())));
    // A fixed writer helps it: read wait-free.
    let mut fixed = w.connect_out_with::<Text>("/fixed", Options::with_capacity(64).fixed()).unwrap();
    fixed.set(&Text("kept".into())).unwrap();
    let mut c = t.component("strict_fixed");
    let mut input = c.connect_in_with::<Text>("/fixed", Options::default().wait_free()).unwrap();
    let mut got = None;
    c.run(schedule().realtime(Realtime::IfPermitted), &mut input, |_, input| {
        got = input.get()?.cloned();
        Ok(())
    })
    .unwrap();
    assert_eq!(got, Some(Text("kept".into())));
}

// A TF broadcaster made fixed is read wait-free by a real-time input of /tf; the default one
// grows, and such an input refuses it (D-177).
#[test]
fn a_fixed_tf_broadcaster_is_read_wait_free() {
    let t = TestDomain::new();
    let mut w = t.component("robot");
    let mut fixed = w.tf_broadcaster_with(Options::with_capacity(2048).fixed()).unwrap();
    fixed.send("odom", "base_link", crom::Time::from_nanoseconds(1), Transform::IDENTITY).unwrap();
    fixed.send_static("base_link", "laser", Transform::IDENTITY).unwrap();
    let mut c = t.component("controller");
    let mut tf = c.connect_in_bytes("/tf", TF, Options::default().wait_free()).unwrap();
    let mut fixed_static = c.connect_in_bytes("/tf_static", TF, Options::default().wait_free()).unwrap();
    tf.prepare_realtime().unwrap();
    fixed_static.prepare_realtime().unwrap();
    assert!(tf.latest().unwrap().is_some());
    assert!(fixed_static.latest().unwrap().is_some());
    // A message larger than the capacity of a fixed broadcaster is an error, not a new slot.
    let many: Vec<String> = (0..200).map(|i| format!("a_frame_with_a_long_name_{i}")).collect();
    let refused = many.iter().try_for_each(|f| fixed.send_static("base_link", f, Transform::IDENTITY));
    assert!(refused.is_err());
    // The default broadcaster grows: refused by the input that asks for wait-free reads.
    let mut elastic = w.tf_broadcaster().unwrap();
    elastic.send("map", "odom", crom::Time::from_nanoseconds(1), Transform::IDENTITY).unwrap();
    let mut c = t.component("strict");
    let mut tf = c.connect_in_bytes("/tf", TF, Options::default().wait_free()).unwrap();
    match tf.prepare_realtime() {
        Err(Error::Options { reason, .. }) => assert!(reason.contains("gives it no help"), "{reason}"),
        other => panic!("not refused: {other:?}"),
    }
}

// A remap keeps how a real-time input reads (D-177): bounded, its busy count going on; one that
// asks for wait-free reads does not move to a topic of an elastic writer, and stays where it was.
#[test]
fn a_remap_keeps_how_a_real_time_input_reads() {
    let t = TestDomain::new();
    let mut w = t.component("writer");
    let mut elastic = w.connect_out::<Text>("/elastic").unwrap();
    elastic.set(&Text("grows".into())).unwrap();
    let mut fixed = w.connect_out_with::<Text>("/fixed", Options::with_capacity(64).fixed()).unwrap();
    fixed.set(&Text("kept".into())).unwrap();
    let mut c = t.component("reader");
    let mut bounded = c.connect_in::<Text>("/fixed").unwrap();
    bounded.prepare_realtime().unwrap();
    bounded.remap("/elastic").unwrap();
    assert_eq!(bounded.get().unwrap(), Some(&Text("grows".into())));
    assert_eq!(bounded.busy(), 0);
    let mut strict = c.connect_in_with::<Text>("/fixed", Options::default().wait_free()).unwrap();
    strict.prepare_realtime().unwrap();
    match strict.remap("/elastic") {
        Err(Error::Options { reason, .. }) => assert!(reason.contains("asks for wait-free reads"), "{reason}"),
        other => panic!("moved to an elastic writer: {other:?}"),
    }
    assert_eq!(strict.topic(), "/fixed");
    assert_eq!(strict.get().unwrap(), Some(&Text("kept".into())));
}

// Readied twice, a real-time input says a writer without help once; a writer that left but
// whose value it still holds is not said at all; a lifeline it cannot read is left as it is.
#[test]
fn a_real_time_input_says_a_writer_without_help_once_and_never_one_that_left() {
    let t = TestDomain::new();
    let mut w = t.component("elastic");
    let mut out = w.connect_out::<Text>("/once").unwrap();
    out.set(&Text("a".into())).unwrap();
    let mut c = t.component("reader");
    let mut input = c.connect_in::<Text>("/once").unwrap();
    assert_eq!(input.get().unwrap(), Some(&Text("a".into())));
    // Not a lifeline: the name of one, too short for one.
    let junk = t.dir.join(crom_shm::names::LIFELINES).join("4000000-1");
    std::fs::write(&junk, [0u8; 4]).unwrap();
    input.prepare_realtime().unwrap();
    input.prepare_realtime().unwrap();
    // Looked for dead writers a few times meanwhile (every 100 ms, without the daemon).
    std::thread::sleep(Duration::from_millis(350));
    assert!(junk.exists());
    assert_eq!(input.get().unwrap(), Some(&Text("a".into())));

    let mut gone = t.component("gone");
    let mut left = gone.connect_out::<Text>("/left").unwrap();
    left.set(&Text("b".into())).unwrap();
    let mut held = c.connect_in::<Text>("/left").unwrap();
    assert_eq!(held.get().unwrap(), Some(&Text("b".into())));
    drop(left);
    drop(gone);
    let start = Instant::now();
    while held.has_writer() {
        assert!(start.elapsed() < Duration::from_secs(5), "never seen gone");
        assert_eq!(held.get().unwrap(), Some(&Text("b".into())), "what it read stays");
        std::thread::sleep(Duration::from_millis(5));
    }
    // Read once the discoverer saw it leave: it stays as left, for what it holds.
    assert!(crom_shm::discoverer::settle(&t.dir, Duration::from_secs(5)));
    assert_eq!(held.get().unwrap(), Some(&Text("b".into())));
    held.prepare_realtime().unwrap();
    assert_eq!(held.get().unwrap(), Some(&Text("b".into())));
}
