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

//! `crom bag`: the file format, recording and playing back.

use crom::{Component, Domain, Options, Value};
use crom_cli::bag::{self, BagWriter, Channel, PlayOptions, Qos, Record, RecordOptions, RecordReport, MAGIC};
use crom_cli::{parse, Command};
use crom_idl::{MemorySource, Registry};
use std::ops::ControlFlow;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-bag-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(5, self.dir.join("shm")).unwrap()
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        Component::builder(name).domain(self.domain()).interfaces(interfaces()).build().unwrap()
    }

    fn file(&self, name: &str) -> String {
        self.dir.join(name).to_str().unwrap().to_string()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    s.insert("t/msg/Text", "string data")
        .insert("t/msg/Stamp", "int32 sec\nuint32 nanosec")
        .insert("t/msg/Stamped", "Stamp stamp\nText[] texts")
        // What /clock is told with while a recording is played as the time.
        .insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec")
        .insert("rosgraph_msgs/msg/Clock", "builtin_interfaces/Time clock");
    s
}

fn text(s: &str) -> Value {
    Value::Struct(vec![Value::String(s.into())])
}

fn args(words: &[&str]) -> Vec<String> {
    words.iter().map(|s| s.to_string()).collect()
}

fn channel(topic: &str, ros_type: &str) -> Channel {
    Channel {
        topic: topic.into(),
        ros_type: ros_type.into(),
        definition: "string data\n".into(),
        qos: Qos { depth: 7, reliable: false, transient_local: true },
        type_hash: "RIHS01_00".into(),
    }
}

// A small recording in memory: two topics of one type, a third of another.
fn sample() -> Vec<u8> {
    let mut bag = BagWriter::new(Vec::new(), "test").unwrap();
    let a = bag.add_channel(channel("/a", "t/msg/Text")).unwrap();
    let b = bag.add_channel(channel("/b", "t/msg/Text")).unwrap();
    let c = bag.add_channel(Channel { type_hash: String::new(), ..channel("/c", "t/msg/Stamp") }).unwrap();
    assert_eq!((a, b, c), (1, 2, 3));
    for i in 0..10u32 {
        bag.write(a, i, 1000 + u64::from(i) * 10, 990 + u64::from(i) * 10, &[i as u8; 5]).unwrap();
        bag.write(b, i, 1005 + u64::from(i) * 10, 1005 + u64::from(i) * 10, &[]).unwrap();
    }
    bag.write(c, 1, 2000, 2000, &[9; 300]).unwrap();
    assert_eq!(bag.messages(), 21);
    assert!(bag.write(0, 0, 0, 0, &[]).is_err(), "no such channel");
    assert!(bag.write(4, 0, 0, 0, &[]).is_err(), "no such channel");
    bag.finish().unwrap()
}

// Everything a recording holds, as text.
fn all_of(bytes: &[u8]) -> Result<(Vec<String>, bool), String> {
    let mut seen = Vec::new();
    let whole = bag::read_records(bytes, bytes.len() as u64, |record| {
        seen.push(format!("{record:?}"));
        Ok(ControlFlow::Continue(()))
    })?;
    Ok((seen, whole))
}

#[test]
fn a_recording_is_read_back_as_it_was_written() {
    let bytes = sample();
    assert_eq!(bytes[..8], MAGIC);
    assert_eq!(bytes[bytes.len() - 8..], MAGIC);
    let (mut schemas, mut channels, mut messages) = (Vec::new(), Vec::new(), Vec::new());
    let whole = bag::read_records(&bytes[..], bytes.len() as u64, |record| {
        match record {
            Record::Schema { id, name, encoding, data } => {
                assert_eq!((encoding, data), ("ros2msg", &b"string data\n"[..]));
                schemas.push((id, name.to_string()));
            }
            Record::Channel { id, schema, topic, encoding, metadata } => {
                assert_eq!(encoding, "cdr");
                let qos = metadata.iter().find(|(k, _)| *k == "offered_qos_profiles").unwrap().1;
                assert_eq!(Qos::from_yaml(qos), Qos { depth: 7, reliable: false, transient_local: true });
                let hash = metadata.iter().find(|(k, _)| *k == "topic_type_hash").map(|(_, v)| *v);
                assert_eq!(hash, (topic != "/c").then_some("RIHS01_00"));
                channels.push((id, schema, topic.to_string()));
            }
            Record::Message { channel, seq, log_ns, publish_ns, data } => {
                messages.push((channel, seq, log_ns, publish_ns, data.to_vec()));
            }
        }
        Ok(ControlFlow::Continue(()))
    })
    .unwrap();
    assert!(whole);
    // Two topics of a type share its schema.
    assert_eq!(schemas, [(1, "t/msg/Text".to_string()), (2, "t/msg/Stamp".to_string())]);
    assert_eq!(channels, [(1, 1, "/a".to_string()), (2, 1, "/b".to_string()), (3, 2, "/c".to_string())]);
    assert_eq!(messages.len(), 21);
    assert_eq!(messages[0], (1, 0, 1000, 990, vec![0; 5]));
    assert_eq!(messages[1], (2, 0, 1005, 1005, vec![]));
    assert_eq!(messages[20], (3, 1, 2000, 2000, vec![9; 300]));

    // A reader that has enough says so, and reading ends there.
    let mut count = 0;
    let whole = bag::read_records(&bytes[..], bytes.len() as u64, |record| {
        count += 1;
        Ok(if matches!(record, Record::Message { .. }) { ControlFlow::Break(()) } else { ControlFlow::Continue(()) })
    });
    assert_eq!((whole, count), (Ok(true), 6));
    // And what it cannot take is the end of the reading.
    let refused = bag::read_records(&bytes[..], bytes.len() as u64, |_| Err("enough".to_string()));
    assert_eq!(refused, Err("enough".to_string()));

    // An empty recording is a recording.
    let empty = BagWriter::new(Vec::new(), "test").unwrap().finish().unwrap();
    assert_eq!(all_of(&empty), Ok((vec![], true)));
}

#[test]
fn a_recording_cut_anywhere_is_read_up_to_there() {
    let bytes = sample();
    let (everything, _) = all_of(&bytes).unwrap();
    assert_eq!(everything.len(), 2 + 3 + 21);
    let mut most = 0;
    for length in 0..bytes.len() {
        match all_of(&bytes[..length]) {
            // Less than the magic is not a recording at all.
            Err(why) => assert!(length < 8 && why.contains("not an MCAP file"), "{length}: {why}"),
            Ok((seen, whole)) => {
                // What is read is the start of what there was, and it only grows.
                assert_eq!(seen[..], everything[..seen.len()], "cut at {length}");
                assert!(seen.len() >= most, "cut at {length}");
                most = seen.len();
                // Whole once everything before the summary is there.
                assert_eq!(whole, seen.len() == everything.len() && whole, "cut at {length}");
            }
        }
    }
    assert_eq!(most, everything.len());
    assert_eq!(all_of(b"not a recording at all"), Err("this is not an MCAP file".to_string()));
    assert_eq!(all_of(b""), Err("this is not an MCAP file".to_string()));
}

#[test]
fn garbage_is_an_error_or_a_short_recording_never_a_crash() {
    let bytes = sample();
    // Every byte changed in turn, and stretches of noise: reading ends one way or another.
    let mut state = 0x2545_F491_4F6C_DD1Du64;
    let mut next = || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        state
    };
    for at in 8..bytes.len() {
        for value in [0u8, 0xff, bytes[at].wrapping_add(1)] {
            let mut broken = bytes.clone();
            broken[at] = value;
            let _ = all_of(&broken);
        }
    }
    for _ in 0..2000 {
        let mut broken = bytes.clone();
        let at = 8 + (next() as usize) % (bytes.len() - 8);
        let length = 1 + (next() as usize) % 24;
        for byte in broken.iter_mut().skip(at).take(length) {
            *byte = next() as u8;
        }
        let _ = all_of(&broken);
    }
    // A record that says it is larger than the file is where the file was cut.
    let mut huge = MAGIC.to_vec();
    huge.push(5);
    huge.extend_from_slice(&u64::MAX.to_le_bytes());
    huge.extend_from_slice(&[0; 64]);
    assert_eq!(all_of(&huge), Ok((vec![], false)));
    // A message shorter than its own header.
    let mut short = MAGIC.to_vec();
    short.push(5);
    short.extend_from_slice(&3u64.to_le_bytes());
    short.extend_from_slice(&[1, 2, 3]);
    assert!(all_of(&short).unwrap_err().contains("shorter than what it says"));
    // A text that is not one.
    let mut not_text = MAGIC.to_vec();
    not_text.push(3);
    not_text.extend_from_slice(&8u64.to_le_bytes());
    not_text.extend_from_slice(&[1, 0, 2, 0, 0, 0, 0xff, 0xfe]);
    assert!(all_of(&not_text).unwrap_err().contains("not UTF-8"));
}

// A chunk as `ros2 bag` writes them: records inside a record.
fn chunked(compression: &str, inside: &[u8]) -> Vec<u8> {
    let mut body = Vec::new();
    body.extend_from_slice(&[0; 8 + 8]);
    body.extend_from_slice(&(inside.len() as u64).to_le_bytes());
    body.extend_from_slice(&[0; 4]);
    body.extend_from_slice(&(compression.len() as u32).to_le_bytes());
    body.extend_from_slice(compression.as_bytes());
    body.extend_from_slice(&(inside.len() as u64).to_le_bytes());
    body.extend_from_slice(inside);
    let mut out = MAGIC.to_vec();
    out.push(6);
    out.extend_from_slice(&(body.len() as u64).to_le_bytes());
    out.extend_from_slice(&body);
    out
}

#[test]
fn chunks_are_read_and_compressed_ones_are_refused_with_a_way_out() {
    // The records of the sample, between its header and its end, put inside a chunk.
    let bytes = sample();
    let (everything, _) = all_of(&bytes).unwrap();
    let header = 8 + 9 + (4 + 4) + (4 + 4);
    let data_end = bytes.windows(9).position(|w| w == [15, 4, 0, 0, 0, 0, 0, 0, 0]).unwrap();
    let inside = &bytes[header..data_end];
    let mut file = chunked("", inside);
    // Then a second chunk, and the end.
    file.extend_from_slice(&chunked("", inside)[8..]);
    file.extend_from_slice(&bytes[data_end..]);
    let (seen, whole) = all_of(&file).unwrap();
    assert!(whole);
    assert_eq!(seen.len(), 2 * everything.len());
    assert_eq!(seen[..everything.len()], everything[..]);

    for compression in ["zstd", "lz4"] {
        let why = all_of(&chunked(compression, inside)).unwrap_err();
        assert!(why.contains(compression) && why.contains("ros2 bag convert"), "{why}");
    }
    // A chunk that says it holds more than it does.
    let mut lying = chunked("", inside);
    let at = lying.len() - inside.len() - 8;
    lying[at..at + 8].copy_from_slice(&(inside.len() as u64 + 1).to_le_bytes());
    assert!(all_of(&lying).unwrap_err().contains("shorter than what it says"));
}

#[test]
fn what_is_kept_about_a_topic() {
    for qos in [
        Qos::default(),
        Qos { depth: 1, reliable: true, transient_local: true },
        Qos { depth: 100, reliable: false, transient_local: false },
    ] {
        assert_eq!(Qos::from_yaml(&qos.to_yaml()), qos);
    }
    // As older versions of ROS 2 wrote it, with numbers; the first profile is the one.
    let old = "- history: 1\n  depth: 5\n  reliability: 2\n  durability: 1\n- history: 1\n  depth: 9\n  reliability: 1";
    assert_eq!(Qos::from_yaml(old), Qos { depth: 5, reliable: false, transient_local: true });
    assert_eq!(Qos::from_yaml(""), Qos::default());
    assert_eq!(Qos::from_yaml("depth: many\nnonsense\n: :"), Qos::default());

    assert!(bag::is_hidden("/fibonacci/_action/feedback"));
    assert!(bag::is_hidden("/_hidden"));
    assert!(!bag::is_hidden("/tf_static"));
    assert!(!bag::is_hidden("/a/b_c"));

    assert_eq!(bag::default_name(0), "crom_bag_1970_01_01-00_00_00.mcap");
    assert_eq!(bag::default_name(1_796_662_956_027_737_493), "crom_bag_2026_12_07-17_02_36.mcap");
    // The last day of a leap February, and the first of March.
    assert_eq!(bag::default_name(1_709_251_199_000_000_000), "crom_bag_2024_02_29-23_59_59.mcap");
    assert_eq!(bag::default_name(1_709_251_200_000_000_000), "crom_bag_2024_03_01-00_00_00.mcap");

    // The definition of a type comes with those of the types it contains.
    let mut registry = Registry::new(interfaces());
    assert_eq!(bag::definition(&mut registry, "t/msg/Text"), "string data");
    let nested = bag::definition(&mut registry, "t/msg/Stamped");
    let line = "=".repeat(80);
    assert_eq!(
        nested,
        format!("Stamp stamp\nText[] texts\n{line}\nMSG: t/Stamp\nint32 sec\nuint32 nanosec\n{line}\nMSG: t/Text\nstring data")
    );
    assert_eq!(bag::definition(&mut registry, "t/msg/Missing"), "");
    assert_eq!(bag::definition(&mut registry, "nonsense"), "");
}

// Publishes `count` texts on a topic, one every `period`, keeping the last ones.
// Publishes `count` texts. A topic the recorder takes (`recorded`) stays until the recorder
// reads it, however slow the machine: what a topic gone before that held is lost.
fn publish(t: &TestDomain, node: &str, topic: &str, word: &str, count: u32, period: Duration, recorded: bool) {
    publish_counted(t, (node, topic, word), count, period, recorded, &AtomicU32::new(0));
}

// As publish, counting in `published` once all is published.
fn publish_counted(
    t: &TestDomain,
    (node, topic, word): (&str, &str, &str),
    count: u32,
    period: Duration,
    recorded: bool,
    published: &AtomicU32,
) {
    let mut c = t.component(node);
    let mut out = c.connect_out_dyn(topic, "t/msg/Text", Options { history: 64, ..Options::default() }).unwrap();
    for n in 1..=count {
        out.set(&text(&format!("{word} {n}"))).unwrap();
        std::thread::sleep(period);
    }
    published.fetch_add(1, Ordering::SeqCst);
    let deadline = Instant::now() + Duration::from_secs(20);
    while recorded && out.readers() == 0 {
        assert!(Instant::now() < deadline, "the recorder never read {topic}");
        std::thread::sleep(Duration::from_millis(5));
    }
    // Still there for a while: what was published last is read.
    std::thread::sleep(Duration::from_millis(300));
}

// Records until `finished` and a little more.
fn record_until(
    t: &TestDomain,
    options: &RecordOptions,
    finished: &AtomicBool,
) -> (Result<RecordReport, String>, Vec<String>) {
    let mut cli = t.component("recorder");
    let mut registry = Registry::new(interfaces());
    let mut said = Vec::new();
    let done = bag::record(&mut cli, &mut registry, options, &|| finished.load(Ordering::SeqCst), |line| {
        said.push(line.to_string())
    });
    (done, said)
}

// The texts of each topic of a recording, in the order they were written.
fn texts_of(file: &str) -> std::collections::BTreeMap<String, Vec<String>> {
    let mut registry = Registry::new(interfaces());
    let mut topics = std::collections::BTreeMap::new();
    let mut found: std::collections::BTreeMap<String, Vec<String>> = Default::default();
    let mut last_log = 0;
    bag::read_file(file, |record| {
        match record {
            Record::Channel { id, topic, .. } => {
                topics.insert(id, topic.to_string());
            }
            Record::Message { channel, log_ns, publish_ns, data, .. } => {
                assert!(log_ns >= last_log, "the messages of a recording never go back in time");
                assert!(log_ns >= publish_ns);
                last_log = log_ns;
                let codec = crom::cdr::Codec::new(&mut registry, "t/msg/Text").unwrap();
                let Value::Struct(fields) = codec.decode(data).unwrap() else { panic!("not a message") };
                let Value::String(text) = &fields[0] else { panic!("not a text") };
                found.entry(topics[&channel].clone()).or_default().push(text.clone());
            }
            Record::Schema { .. } => {}
        }
        Ok(ControlFlow::Continue(()))
    })
    .unwrap();
    found
}

fn numbered(word: &str, count: u32) -> Vec<String> {
    (1..=count).map(|n| format!("{word} {n}")).collect()
}

#[test]
fn what_is_published_is_recorded_and_played_back() {
    let t = TestDomain::new();
    let file = t.file("run.mcap");
    let finished = Arc::new(AtomicBool::new(false));
    let options = RecordOptions { out: file.clone(), topics: vec![], all: true, duration: None };
    let (report, said) = std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| finished.store(true, Ordering::SeqCst));
        let recording = scope.spawn(|| record_until(&t, &options, &finished));
        // The recorder is there first; one topic appears later, and one is hidden.
        std::thread::sleep(Duration::from_millis(200));
        let early = [
            scope.spawn(|| publish(&t, "left", "/shared", "left", 60, Duration::from_millis(2), true)),
            scope.spawn(|| publish(&t, "right", "/shared", "right", 60, Duration::from_millis(2), true)),
            scope.spawn(|| publish(&t, "burst", "/burst", "burst", 50, Duration::ZERO, true)),
            scope.spawn(|| publish(&t, "shy", "/thing/_hidden", "hidden", 5, Duration::from_millis(2), false)),
        ];
        std::thread::sleep(Duration::from_millis(700));
        let late = scope.spawn(|| publish(&t, "late", "/late", "late", 20, Duration::from_millis(2), true));
        for thread in early {
            thread.join().unwrap();
        }
        late.join().unwrap();
        finished.store(true, Ordering::SeqCst);
        recording.join().unwrap()
    });
    let report = report.unwrap();
    assert_eq!(report.messages, 60 + 60 + 50 + 20, "{report:?}");
    assert!(report.absent.is_empty());
    let by_name =
        |name: &str| report.topics.iter().find(|r| r.topic == name).unwrap_or_else(|| panic!("{name}: {report:?}"));
    assert_eq!((by_name("/shared").messages, by_name("/shared").missed), (120, 0));
    assert_eq!((by_name("/burst").messages, by_name("/burst").missed), (50, 0));
    assert_eq!((by_name("/late").messages, by_name("/late").missed), (20, 0));
    assert!(!report.topics.iter().any(|r| r.topic.contains("_hidden")), "{report:?}");
    assert!(said.contains(&"Recording /late [t/msg/Text]".to_string()), "{said:?}");
    assert!(
        report.report().starts_with(&format!("190 messages of 3 topics written to {file}\n")),
        "{}",
        report.report()
    );

    // Every message of every writer is in the file, each writer in its order.
    let texts = texts_of(&file);
    assert_eq!(texts["/burst"], numbered("burst", 50));
    assert_eq!(texts["/late"], numbered("late", 20));
    for word in ["left", "right"] {
        let own: Vec<String> = texts["/shared"].iter().filter(|s| s.starts_with(word)).cloned().collect();
        assert_eq!(own, numbered(word, 60));
    }

    // What the file says about itself.
    let info = bag::info(&file).unwrap();
    assert!(info.complete);
    assert_eq!(info.messages, 190);
    assert!(info.start_ns > 0 && info.end_ns > info.start_ns);
    assert!(info.end_ns - info.start_ns > 700_000_000, "{info:?}");
    let shared = info.topics.iter().find(|x| x.topic == "/shared").unwrap();
    assert_eq!((shared.ros_type.as_str(), shared.encoding.as_str(), shared.messages), ("t/msg/Text", "cdr", 120));
    assert_eq!(shared.qos, Qos::default());
    let printed = bag::report(&info, &file);
    assert!(printed.contains("Messages:  190\n"), "{printed}");
    assert!(printed.contains("/shared  t/msg/Text  120\n"), "{printed}");
    assert!(!printed.contains("Cut short"), "{printed}");

    // Played somewhere else, twice as fast, to somebody who was already listening.
    let other = TestDomain::new();
    let mut listener = other.component("listener");
    let reading = Options { depth: 64, ..Options::default() };
    let mut shared_in = listener.connect_in_dyn("/shared", "t/msg/Text", reading).unwrap();
    let mut burst_in = listener.connect_in_dyn("/burst", "t/msg/Text", reading).unwrap();
    let mut late_in = listener.connect_in_dyn("/late", "t/msg/Text", reading).unwrap();
    let played = Arc::new(AtomicBool::new(false));
    let (heard, done, took) = std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| played.store(true, Ordering::SeqCst));
        let listening = scope.spawn(|| {
            let mut heard: [Vec<String>; 3] = Default::default();
            loop {
                let last = played.load(Ordering::SeqCst);
                for (input, into) in [&mut shared_in, &mut burst_in, &mut late_in].into_iter().zip(heard.iter_mut()) {
                    input
                        .drain(|value, _| {
                            let Value::Struct(fields) = value else { panic!("not a message") };
                            let Value::String(text) = &fields[0] else { panic!("not a text") };
                            into.push(text.clone());
                        })
                        .unwrap();
                }
                if last {
                    return heard;
                }
                std::thread::sleep(Duration::from_micros(200));
            }
        });
        let mut player = other.component("player");
        let options = PlayOptions {
            file: file.clone(),
            rate: 2.0,
            looping: false,
            delay: Duration::from_millis(50),
            topics: vec![],
            clock: false,
            lockstep: false,
        };
        let begun = Instant::now();
        let mut said = Vec::new();
        let done = bag::play(&mut player, &options, &|| false, |line| said.push(line.to_string())).unwrap();
        let took = begun.elapsed();
        assert!(said.contains(&"Playing /burst [t/msg/Text]: 50 messages".to_string()), "{said:?}");
        played.store(true, Ordering::SeqCst);
        (listening.join().unwrap(), done, took)
    });
    assert_eq!((done.messages, done.topics, done.passes), (190, 3, 1));
    // With its pace: half of what the recording lasts, and not much more.
    let lasted = Duration::from_nanos((info.end_ns - info.start_ns) / 2);
    assert!(took >= lasted && took < lasted + Duration::from_secs(2), "{took:?} for {lasted:?}");
    assert_eq!(heard[0], texts["/shared"]);
    assert_eq!(heard[1], texts["/burst"]);
    assert_eq!(heard[2], texts["/late"]);
}

#[test]
fn recording_named_topics_for_a_while() {
    let t = TestDomain::new();
    let file = t.file("named.mcap");
    let never = AtomicBool::new(false);
    let options = RecordOptions {
        out: file.clone(),
        topics: vec!["/wanted".into(), "wanted".into(), "/nobody".into()],
        all: false,
        duration: Some(Duration::from_millis(900)),
    };
    let (published, period) = (AtomicU32::new(0), Duration::from_millis(5));
    let mut begun = Instant::now();
    let (report, _) = std::thread::scope(|scope| {
        scope.spawn(|| publish_counted(&t, ("a", "/wanted", "wanted"), 10, period, true, &published));
        scope.spawn(|| publish_counted(&t, ("b", "/other", "other"), 10, period, false, &published));
        // Both are done before the recording starts.
        let deadline = Instant::now() + Duration::from_secs(20);
        while published.load(Ordering::SeqCst) < 2 {
            assert!(Instant::now() < deadline, "never published");
            std::thread::sleep(Duration::from_millis(5));
        }
        begun = Instant::now();
        record_until(&t, &options, &never)
    });
    let report = report.unwrap();
    assert!(begun.elapsed() >= Duration::from_millis(900));
    assert_eq!(report.absent, ["/nobody".to_string()]);
    assert_eq!(report.topics.len(), 1, "{report:?}");
    assert!(report.report().contains("/nobody  never appeared\n"), "{}", report.report());
    // Of what was published before, the value the topic held when the recording started
    // is part of it, at the instant it started; the rest is not.
    assert_eq!(texts_of(&file)["/wanted"], ["wanted 10".to_string()]);
    let info = bag::info(&file).unwrap();
    assert_eq!(info.topics.len(), 1);
    assert_eq!(info.start_ns, info.end_ns);

    // A recording is never written over, and nothing is asked without saying what.
    let (again, _) = record_until(&t, &options, &never);
    assert!(again.unwrap_err().contains("cannot write"), "a file that exists");
    assert_eq!(bag::info(&file).unwrap(), info, "it is as it was");
    let nothing = RecordOptions { out: t.file("x.mcap"), topics: vec![], all: false, duration: None };
    assert!(record_until(&t, &nothing, &never).0.unwrap_err().contains("either topic names or -a"));
    let both = RecordOptions { out: t.file("x.mcap"), topics: vec!["/a".into()], all: true, duration: None };
    assert!(record_until(&t, &both, &never).0.unwrap_err().contains("either topic names or -a"));
    assert!(!std::path::Path::new(&t.file("x.mcap")).exists());
    let bad = RecordOptions { out: t.file("y.mcap"), topics: vec!["/not a name".into()], all: false, duration: None };
    assert!(record_until(&t, &bad, &never).0.is_err());
    let nowhere =
        RecordOptions { out: "/nonexistent/dir/z.mcap".into(), topics: vec!["/a".into()], all: false, duration: None };
    assert!(record_until(&t, &nowhere, &never).0.unwrap_err().contains("cannot write"));
}

#[test]
fn playing_some_topics_again_and_again_until_told_to_stop() {
    let t = TestDomain::new();
    let file = t.file("small.mcap");
    let mut registry = Registry::new(interfaces());
    let codec = crom::cdr::Codec::new(&mut registry, "t/msg/Text").unwrap();
    let mut bag = BagWriter::new(std::fs::File::create(&file).unwrap(), "test").unwrap();
    let qos = Qos { depth: 1, reliable: true, transient_local: true };
    let kept = bag.add_channel(Channel { qos, ..channel("/kept", "t/msg/Text") }).unwrap();
    let left = bag.add_channel(Channel { qos: Qos::default(), ..channel("/left", "t/msg/Text") }).unwrap();
    let empty = bag.add_channel(channel("/empty", "t/msg/Text")).unwrap();
    assert_eq!(empty, 3);
    let start = 5_000_000_000u64;
    for i in 0..5u64 {
        let bytes = codec.encode(&text(&format!("kept {i}"))).unwrap();
        bag.write(kept, i as u32, start + i * 10_000_000, 0, &bytes).unwrap();
        bag.write(left, i as u32, start + i * 10_000_000, 0, &bytes).unwrap();
    }
    bag.finish().unwrap();

    let mut player = t.component("player");
    let mut listener = t.component("listener");
    let kept_in = std::cell::RefCell::new(listener.connect_in_dyn("/kept", "t/msg/Text", Options::default()).unwrap());
    let left_in = std::cell::RefCell::new(listener.connect_in_dyn("/left", "t/msg/Text", Options::default()).unwrap());
    let options = PlayOptions {
        file: file.clone(),
        rate: 1.0,
        looping: true,
        delay: Duration::ZERO,
        topics: vec!["kept".into()],
        clock: false,
        lockstep: false,
    };
    // Told to stop a while later, in the middle of a pass. Somebody listens meanwhile.
    let begun = Instant::now();
    let heard = std::cell::RefCell::new((Vec::new(), false));
    let stop = || {
        let mut heard = heard.borrow_mut();
        kept_in
            .borrow_mut()
            .drain(|value, _| {
                let Value::Struct(fields) = value else { panic!("not a message") };
                let Value::String(text) = &fields[0] else { panic!("not a text") };
                heard.0.push(text.clone());
            })
            .unwrap();
        heard.1 |= left_in.borrow().has_writer() || left_in.borrow_mut().get().unwrap().is_some();
        begun.elapsed() > Duration::from_millis(275)
    };
    let done = bag::play(&mut player, &options, &stop, |_| {}).unwrap();
    assert!(done.passes >= 5 && done.passes <= 7, "{done:?}");
    assert_eq!(done.topics, 1);
    assert!(done.messages >= done.passes * 5 && done.messages < (done.passes + 1) * 5, "{done:?}");
    assert!(begun.elapsed() < Duration::from_secs(2));
    // The topic that was not asked for was not published; the other one, again and again.
    let (heard, left_seen) = heard.into_inner();
    assert!(!left_seen);
    assert!(heard.len() >= 5, "{heard:?}");
    assert!(heard.iter().all(|text| text.starts_with("kept ")), "{heard:?}");

    // Told to stop before it starts: nothing is published.
    let waiting = PlayOptions { delay: Duration::from_secs(60), looping: false, ..options.clone() };
    let done = bag::play(&mut t.component("p2"), &waiting, &|| true, |_| {}).unwrap();
    assert_eq!((done.messages, done.passes), (0, 0));

    // What cannot be played says why.
    let mut p = t.component("p3");
    let mut wrong = |change: &dyn Fn(&mut PlayOptions)| {
        let mut o = PlayOptions { looping: false, ..options.clone() };
        change(&mut o);
        bag::play(&mut p, &o, &|| false, |_| {})
    };
    assert!(wrong(&|o| o.topics = vec!["/nowhere".into()]).unwrap_err().contains("has no topic /nowhere"));
    assert!(wrong(&|o| o.rate = 0.0).unwrap_err().contains("more than zero"));
    assert!(wrong(&|o| o.rate = f64::NAN).unwrap_err().contains("more than zero"));
    assert!(wrong(&|o| o.rate = -1.0).unwrap_err().contains("more than zero"));
    assert!(wrong(&|o| o.file = t.file("missing.mcap")).unwrap_err().contains("cannot open"));
    std::fs::write(t.file("text.mcap"), "hello").unwrap();
    assert!(wrong(&|o| o.file = t.file("text.mcap")).unwrap_err().contains("not an MCAP file"));
    // A topic without messages is not announced: nothing to play is not an error.
    let done = wrong(&|o| o.topics = vec!["/empty".into()]).unwrap();
    assert_eq!((done.messages, done.topics), (0, 0));
}

#[test]
fn a_recording_that_is_played_can_be_the_time_of_the_domain() {
    let t = TestDomain::new();
    let file = t.file("timed.mcap");
    let mut registry = Registry::new(interfaces());
    let codec = crom::cdr::Codec::new(&mut registry, "t/msg/Text").unwrap();
    let mut bag = BagWriter::new(std::fs::File::create(&file).unwrap(), "test").unwrap();
    let data = bag.add_channel(Channel { qos: Qos::default(), ..channel("/data", "t/msg/Text") }).unwrap();
    // Recorded long ago: twenty messages, one every 10 ms.
    let start = 1_500_000_000_000_000_000u64;
    for i in 0..20u64 {
        let bytes = codec.encode(&text(&format!("data {i}"))).unwrap();
        bag.write(data, i as u32, start + i * 10_000_000, 0, &bytes).unwrap();
    }
    bag.finish().unwrap();
    let (first, last) = (start as i64, (start + 190_000_000) as i64);

    let listener_component = t.component("listener");
    let clock = listener_component.clock().clone();
    assert_eq!(crom_cli::clock_report(&t.domain()).unwrap().lines().next(), Some("Source: system"));
    let mut listener = t.component("reader");
    let input = std::cell::RefCell::new(listener.connect_in_bytes("/data", "t/msg/Text", Options::default()).unwrap());
    let seen = std::cell::RefCell::new((Vec::new(), Vec::new(), String::new()));
    let begun = Instant::now();
    // What the listener sees while it is played: the stamps, and what "now" is.
    let watch = || {
        let mut seen = seen.borrow_mut();
        input.borrow_mut().drain(|_, info| seen.0.push(info.stamp.nanoseconds())).unwrap();
        if clock.source() == crom::ClockSource::Replay {
            seen.1.push(clock.now().nanoseconds());
            if seen.2.is_empty() {
                seen.2 = crom_cli::clock_report(&t.domain()).unwrap();
            }
        }
        false
    };
    let options = PlayOptions {
        file: file.clone(),
        rate: 0.5,
        looping: false,
        delay: Duration::from_millis(50),
        topics: vec![],
        clock: true,
        lockstep: false,
    };
    let mut said = Vec::new();
    let done = bag::play(&mut t.component("player"), &options, &watch, |line| said.push(line.to_string())).unwrap();
    assert_eq!((done.messages, done.passes), (20, 1));
    assert!(said.contains(&"The clock of the domain follows the recording".to_string()), "{said:?}");
    // Half the pace: 190 ms of the recording take 380 on the wall.
    assert!(begun.elapsed() >= Duration::from_millis(380 + 50), "{:?}", begun.elapsed());
    watch();
    let (stamps, nows, report) = seen.into_inner();
    // Each message is published at its instant of the recording, and is stamped with it.
    assert_eq!(stamps.len(), 20);
    // Not before it; how soon after is a latency, promised to real time only (16.18).
    for (i, stamp) in stamps.iter().enumerate() {
        let due = first + i as i64 * 10_000_000;
        assert!(*stamp >= due, "message {i}: {} ns before its instant", due - stamp);
    }
    assert!(stamps.windows(2).all(|w| w[1] > w[0]), "{stamps:?}");
    // "Now" was the time of the recording all along, and never went back.
    assert!(nows.len() > 5, "{nows:?}");
    assert!(nows.iter().all(|now| *now >= first && *now <= last + 10_000_000), "{nows:?}");
    assert!(nows.windows(2).all(|w| w[1] >= w[0]), "{nows:?}");
    assert!(report.starts_with("Source: replay\nNow:    1500000000."), "{report}");
    assert!(
        report.contains("Pace:   0.5 times the clock on the wall") || report.contains("advances when its source says"),
        "{report}"
    );
    // When it ends, the clock is the one of the system again.
    assert_eq!(clock.source(), crom::ClockSource::System);

    // The clock has one source: a second recording cannot be the time as well.
    let simulator =
        crom::ClockDriver::claim(&t.domain(), crom::ClockSource::Simulation, crom::Time::ZERO, 0.0).unwrap().unwrap();
    let refused = bag::play(&mut t.component("p2"), &options, &|| false, |_| {}).unwrap_err();
    assert!(refused.contains("already has a source"), "{refused}");
    drop(simulator);

    // Played again and again, time starts again each time: a reset, told to everybody.
    let before = clock.state().epoch;
    let begun = Instant::now();
    let looping = PlayOptions { rate: 4.0, looping: true, delay: Duration::ZERO, ..options.clone() };
    let done =
        bag::play(&mut t.component("p3"), &looping, &|| begun.elapsed() > Duration::from_millis(170), |_| {}).unwrap();
    assert!(done.passes >= 2, "{done:?}");
    assert!(clock.state().epoch > before + done.passes as u32, "{done:?}: {} -> {}", before, clock.state().epoch);
    assert_eq!(clock.source(), crom::ClockSource::System);
}

// Plays twenty messages, one every 10 ms of the recording, in lockstep with a component
// that looks at the topic every 4 ms and pretends to work for a while that `jitter`
// makes different. Returns what the component saw: the instant of each step, counted
// from the start of the recording, and the latest message there was.
fn played_in_lockstep(jitter: u64) -> Vec<(i64, String)> {
    let t = TestDomain::new();
    let file = t.file("steps.mcap");
    let mut registry = Registry::new(interfaces());
    let codec = crom::cdr::Codec::new(&mut registry, "t/msg/Text").unwrap();
    let mut bag = BagWriter::new(std::fs::File::create(&file).unwrap(), "test").unwrap();
    let data = bag.add_channel(Channel { qos: Qos::default(), ..channel("/data", "t/msg/Text") }).unwrap();
    let start = 1_500_000_000_000_000_000u64;
    for i in 0..20u64 {
        let bytes = codec.encode(&text(&format!("data {i}"))).unwrap();
        bag.write(data, i as u32, start + i * 10_000_000, 0, &bytes).unwrap();
    }
    bag.finish().unwrap();

    let mut watcher = t.component("watcher");
    let mut input = watcher.connect_in_dyn("/data", "t/msg/Text", Options::default()).unwrap();
    let playing = AtomicBool::new(true);
    let seen = std::sync::Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| playing.store(false, Ordering::SeqCst));
        let watching = scope.spawn(|| {
            let schedule = crom::Schedule::every(Duration::from_millis(4)).handle_signals(false);
            let mut cycle = crom::Cycle::for_component(&watcher, schedule).unwrap();
            let mut state = jitter;
            loop {
                match cycle.begin(&mut ()).unwrap() {
                    crom::Begin::Step(tick) => {
                        if !playing.load(Ordering::SeqCst) {
                            return;
                        }
                        let offset = tick.now.nanoseconds() - start as i64;
                        // Only the steps in the time of the recording: before it is
                        // played, the clock is the one of the system.
                        if (0..1_000_000_000).contains(&offset) {
                            let latest = input.get().unwrap().map(|value| {
                                let Value::Struct(fields) = value else { panic!("not a message") };
                                let Value::String(text) = &fields[0] else { panic!("not a text") };
                                text.clone()
                            });
                            seen.lock().unwrap().push((offset, latest.unwrap_or_default()));
                            state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                            std::thread::sleep(Duration::from_micros(state >> 55));
                        }
                        cycle.end(&mut ());
                    }
                    crom::Begin::Stop(_) => return,
                    _ => {}
                }
            }
        });
        // Whatever happens below, the component is let go: a failure is not a hang.
        struct LetGo<'a>(&'a AtomicBool);
        impl Drop for LetGo<'_> {
            fn drop(&mut self) {
                self.0.store(false, Ordering::SeqCst);
            }
        }
        let _let_go = LetGo(&playing);
        // The component is there, running by the clock of the system, when it starts.
        std::thread::sleep(Duration::from_millis(30));
        let options = PlayOptions {
            file: file.clone(),
            rate: 1000.0,
            looping: false,
            delay: Duration::ZERO,
            topics: vec![],
            clock: true,
            lockstep: true,
        };
        let mut said = Vec::new();
        let done =
            bag::play(&mut t.component("player"), &options, &|| false, |line| said.push(line.to_string())).unwrap();
        assert_eq!((done.messages, done.passes), (20, 1));
        assert!(said.iter().any(|line| line.contains("in lockstep with the components")), "{said:?}");
        playing.store(false, Ordering::SeqCst);
        watching.join().unwrap();
    });
    seen.into_inner().unwrap()
}

#[test]
fn a_recording_played_in_lockstep_gives_every_component_the_same_every_time() {
    let first = played_in_lockstep(1);
    // A step every 4 ms of the recording, from its first instant to its last message,
    // each seeing exactly the messages published up to its instant: none missed, none early.
    let expected: Vec<(i64, String)> =
        (0..=47).map(|step| (step * 4_000_000, format!("data {}", step * 4 / 10))).collect();
    assert_eq!(first[..expected.len()], expected[..]);
    assert!(first.len() <= expected.len() + 1, "{first:?}");
    // Again, with the steps taking other times, on a machine doing other things: the same.
    for jitter in [2u64, 0xfeed, 0x1234_5678_9abc] {
        assert_eq!(played_in_lockstep(jitter), first, "with jitter {jitter:#x}");
    }
}

#[test]
fn a_recording_that_was_cut_short_is_still_played() {
    let t = TestDomain::new();
    let bytes = sample();
    // Cut in the middle of its messages, as when the recorder is killed.
    let file = t.file("cut.mcap");
    std::fs::write(&file, &bytes[..bytes.len() / 2]).unwrap();
    let info = bag::info(&file).unwrap();
    assert!(!info.complete);
    assert!(info.messages > 0 && info.messages < 21, "{info:?}");
    assert!(bag::report(&info, &file).contains("Cut short"), "{}", bag::report(&info, &file));
    // An empty file with a name is not a recording.
    std::fs::write(t.file("empty.mcap"), "").unwrap();
    assert!(bag::info(&t.file("empty.mcap")).unwrap_err().contains("not an MCAP file"));
}

#[test]
fn the_command_line_of_bag() {
    assert_eq!(parse(&args(&["bag", "info", "a.mcap"])), Ok(Command::BagInfo { file: "a.mcap".into() }));
    assert_eq!(
        parse(&args(&["bag", "record", "-a"])),
        Ok(Command::BagRecord { out: None, topics: vec![], all: true, duration: None })
    );
    assert_eq!(
        parse(&args(&["bag", "record", "-o", "x.mcap", "/tf", "scan", "--duration", "2.5"])),
        Ok(Command::BagRecord {
            out: Some("x.mcap".into()),
            topics: vec!["/tf".into(), "scan".into()],
            all: false,
            duration: Some(Duration::from_millis(2500)),
        })
    );
    assert_eq!(
        parse(&args(&["bag", "play", "x.mcap"])),
        Ok(Command::BagPlay(PlayOptions {
            file: "x.mcap".into(),
            rate: 1.0,
            looping: false,
            delay: Duration::from_millis(500),
            topics: vec![],
            clock: false,
            lockstep: false,
        }))
    );
    assert_eq!(
        parse(&args(&["bag", "play", "x.mcap", "--topics", "/a", "/b", "--rate", "0.5", "--loop", "--delay", "0"])),
        Ok(Command::BagPlay(PlayOptions {
            file: "x.mcap".into(),
            rate: 0.5,
            looping: true,
            delay: Duration::ZERO,
            topics: vec!["/a".into(), "/b".into()],
            clock: false,
            lockstep: false,
        }))
    );
    assert_eq!(parse(&args(&["clock"])), Ok(Command::Clock));
    assert!(
        matches!(parse(&args(&["bag", "play", "x.mcap", "--lockstep"])), Ok(Command::BagPlay(o)) if o.clock && o.lockstep)
    );
    assert!(
        matches!(parse(&args(&["bag", "play", "x.mcap", "--clock"])), Ok(Command::BagPlay(o)) if o.clock && !o.looping)
    );
    for wrong in [
        &["bag"][..],
        &["clock", "now"],
        &["bag", "info"],
        &["bag", "info", "--x"],
        &["bag", "record"],
        &["bag", "record", "-a", "/tf"],
        &["bag", "record", "-o"],
        &["bag", "record", "-o", "-a"],
        &["bag", "record", "/tf", "--duration"],
        &["bag", "record", "/tf", "--duration", "-1"],
        &["bag", "record", "/tf", "--fast"],
        &["bag", "play"],
        &["bag", "play", "--loop"],
        &["bag", "play", "x.mcap", "--rate"],
        &["bag", "play", "x.mcap", "--rate", "0"],
        &["bag", "play", "x.mcap", "--rate", "fast"],
        &["bag", "play", "x.mcap", "--topics"],
        &["bag", "play", "x.mcap", "--topics", "--loop"],
        &["bag", "play", "x.mcap", "extra"],
        &["bag", "play", "x.mcap", "--delay", "-2"],
    ] {
        assert!(parse(&args(wrong)).is_err(), "{wrong:?}");
    }
    assert!(crom_cli::usage().contains("bag record") && crom_cli::usage().contains("bag play"));
}

#[test]
fn played_as_the_time_it_says_the_time_on_clock_not_the_clock_it_recorded() {
    let t = TestDomain::new();
    let file = t.file("with_clock.mcap");
    let mut registry = Registry::new(interfaces());
    let codec = crom::cdr::Codec::new(&mut registry, "t/msg/Text").unwrap();
    let mut bag = BagWriter::new(std::fs::File::create(&file).unwrap(), "test").unwrap();
    let data = bag.add_channel(Channel { qos: Qos::default(), ..channel("/data", "t/msg/Text") }).unwrap();
    let recorded =
        bag.add_channel(Channel { qos: Qos::default(), ..channel("/clock", "rosgraph_msgs/msg/Clock") }).unwrap();
    let start = 1_600_000_000_000_000_000u64;
    for i in 0..10u64 {
        bag.write(data, i as u32, start + i * 10_000_000, 0, &codec.encode(&text("x")).unwrap()).unwrap();
        // A /clock that says something else: it must not be what the domain is told.
        bag.write(recorded, i as u32, start + i * 10_000_000, 0, &[0, 1, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0]).unwrap();
    }
    bag.finish().unwrap();
    let mut reader = t.component("clock_reader");
    let clock = std::cell::RefCell::new(
        reader.connect_in_bytes("/clock", "rosgraph_msgs/msg/Clock", Options::default()).unwrap(),
    );
    let told = std::cell::RefCell::new(Vec::new());
    let watch = || {
        clock
            .borrow_mut()
            .drain(|bytes, _| {
                let seconds = i32::from_le_bytes(bytes[4..8].try_into().unwrap()) as i64;
                let nanos = u32::from_le_bytes(bytes[8..12].try_into().unwrap()) as i64;
                told.borrow_mut().push(seconds * 1_000_000_000 + nanos);
            })
            .unwrap();
        false
    };
    for lockstep in [false, true] {
        told.borrow_mut().clear();
        let options = PlayOptions {
            file: file.clone(),
            rate: 2.0,
            looping: false,
            delay: Duration::from_millis(30),
            topics: vec![],
            clock: true,
            lockstep,
        };
        let mut said = Vec::new();
        let done = bag::play(&mut t.component(if lockstep { "p2" } else { "p1" }), &options, &watch, |line| {
            said.push(line.to_string())
        })
        .unwrap();
        watch();
        assert_eq!(done.messages, 10, "only /data is played: {said:?}");
        assert!(said.iter().any(|l| l.contains("/clock of the recording is not played")), "{said:?}");
        let told = told.borrow();
        assert!(!told.is_empty(), "lockstep {lockstep}: /clock was not told");
        let (first, last) = (start as i64, (start + 90_000_000) as i64);
        assert!(told.iter().all(|now| *now >= first && *now <= last + 20_000_000), "lockstep {lockstep}: {told:?}");
        assert!(told.windows(2).all(|w| w[1] >= w[0]), "never back: {told:?}");
    }
}
