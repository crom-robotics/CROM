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

//! Integrity of what a topic carries (D-110): a reader with integrity takes what its writer
//! checked and refuses the rest (damaged, of another topic, without a check, a number that goes
//! back) as if it had not come, counting it. Every way of breaking a message is made here.

use crom::faults::{declare, Fault, Kind};
use crom::integrity::{topic_id, Check};
use crom::{BytesIn, BytesOut, Component, Domain, Options};
use crom_idl::MemorySource;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

const NUM: &str = "test_msgs/msg/Num";

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        // Every component of this file accepts faults: a corrupt one is one way of breaking a message.
        std::env::set_var(crom::faults::VARIABLE, "1");
        // And its memory is not sealed (D-113), as where the system cannot seal: some of these
        // tests damage a slot from outside, which sealed memory makes impossible.
        std::env::set_var(crom_shm::sealed::VARIABLE, "0");
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-integrity-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(9, &self.dir).unwrap()
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        let mut s = MemorySource::new();
        s.insert(NUM, "uint32 n");
        Component::builder(name).domain(self.domain()).interfaces(s).build().unwrap()
    }

    fn corrupt(&self, topic: &str) {
        let now = crom_shm::monotonic_now_ns();
        let fault = Fault { target: topic.into(), kind: Kind::Corrupt, seed: 0, declared_ns: now, until_ns: 0 };
        declare(&self.domain(), &[fault]).unwrap();
    }

    fn healed(&self) {
        declare(&self.domain(), &[]).unwrap();
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn num(n: u32) -> Vec<u8> {
    let mut out = vec![0, 1, 0, 0];
    out.extend_from_slice(&n.to_le_bytes());
    out
}

fn read_num(bytes: &[u8]) -> u32 {
    u32::from_le_bytes(bytes[4..8].try_into().unwrap())
}

fn checked() -> Options {
    Options::default().integrity()
}

fn pair(c: &mut Component<MemorySource>, topic: &str, writer: Options, reader: Options) -> (BytesOut, BytesIn) {
    let out = c.connect_out_bytes(topic, NUM, writer).unwrap();
    let input = c.connect_in_bytes(topic, NUM, reader).unwrap();
    (out, input)
}

fn take(input: &mut BytesIn) -> Option<u32> {
    input.take().unwrap().map(|(bytes, _)| read_num(bytes))
}

// Changes one byte everywhere `pattern` is in the files of `dir`, as a faulty process of
// the same user would in shared memory. Returns how many places it changed.
fn damage(dir: &Path, pattern: &[u8]) -> usize {
    let mut changed = 0;
    for entry in std::fs::read_dir(dir).unwrap() {
        let path = entry.unwrap().path();
        if !path.is_file() {
            continue;
        }
        let Ok(bytes) = std::fs::read(&path) else { continue };
        // In place, byte by byte: the files are mapped by the processes of the domain, and a
        // file written anew (truncated first) is a SIGBUS for whoever touches it meanwhile.
        let Ok(file) = std::fs::OpenOptions::new().write(true).open(&path) else { continue };
        let mut at = 0;
        while let Some(found) = bytes[at..].windows(pattern.len()).position(|w| w == pattern) {
            let i = at + found + pattern.len() - 1;
            std::os::unix::fs::FileExt::write_all_at(&file, &[bytes[i] ^ 0x01], i as u64).unwrap();
            changed += 1;
            at = i + 1;
        }
    }
    changed
}

#[test]
fn what_its_writer_signed_is_read_as_any_message() {
    let t = TestDomain::new();
    let mut c = t.component("both");
    let (mut out, mut input) = pair(&mut c, "/cmd_vel", checked(), checked());
    for n in 1..=50 {
        out.set(&num(n)).unwrap();
        assert_eq!(take(&mut input), Some(n));
    }
    // In place too.
    out.set_with(|buf| {
        buf[..8].copy_from_slice(&num(51));
        Ok(8)
    })
    .unwrap();
    assert_eq!(take(&mut input), Some(51));
    assert_eq!(input.refused(), 0);
    // A reader without integrity reads a checked topic as any other.
    let mut plain = c.connect_in_bytes("/cmd_vel", NUM, Options::default()).unwrap();
    assert_eq!(plain.latest().unwrap().map(|(b, _)| read_num(b)), Some(51));
}

// Verifies SR-12.
#[test]
fn a_writer_that_does_not_sign_is_not_read() {
    let t = TestDomain::new();
    let mut c = t.component("mixed");
    let (mut out, mut input) = pair(&mut c, "/cmd_vel", Options::default(), checked());
    out.set(&num(1)).unwrap();
    assert_eq!(take(&mut input), None, "without a check: as if it had not come");
    assert_eq!(input.refused(), 1);
    // Read again, it is not counted again.
    assert!(input.latest().unwrap().is_none());
    assert!(!input.updated().unwrap());
    assert_eq!(input.refused(), 1);
    out.set(&num(2)).unwrap();
    assert_eq!(take(&mut input), None);
    assert_eq!(input.refused(), 2);
    // A writer that adds a check, next to it, is read.
    let mut good = c.connect_out_bytes("/cmd_vel", NUM, checked()).unwrap();
    good.set(&num(3)).unwrap();
    assert_eq!(take(&mut input), Some(3));
    assert_eq!(input.refused(), 2);
}

// Verifies SR-12.
#[test]
fn a_message_corrupted_on_its_way_is_refused_never_decoded() {
    let t = TestDomain::new();
    let mut c = t.component("victim");
    let (mut out, mut input) = pair(&mut c, "/scan", checked(), checked());
    let mut plain = c.connect_in_bytes("/scan", NUM, Options::default()).unwrap();
    out.set(&num(1)).unwrap();
    assert_eq!(take(&mut input), Some(1));
    t.corrupt("/scan");
    out.set(&num(42)).unwrap();
    assert_eq!(take(&mut input), None, "damaged: not handed out");
    // What a reader without integrity takes is the damaged one: what the check is for.
    assert_ne!(plain.latest().unwrap().map(|(b, _)| read_num(b)), Some(42));
    // In place too.
    out.set_with(|buf| {
        buf[..8].copy_from_slice(&num(43));
        Ok(8)
    })
    .unwrap();
    assert_eq!(take(&mut input), None);
    assert_eq!(input.refused(), 2);
    // The last good value is still the one held, and it gets older.
    let age = input.age().unwrap();
    std::thread::sleep(Duration::from_millis(20));
    assert!(input.age().unwrap() >= age + Duration::from_millis(20), "the damaged one did not refresh it");
    // Once healed, the topic is read again.
    t.healed();
    out.set(&num(44)).unwrap();
    assert_eq!(take(&mut input), Some(44));
    assert_eq!(input.refused(), 2);
}

// Verifies SR-12, SR-25.
#[test]
fn a_byte_changed_in_shared_memory_is_refused() {
    let t = TestDomain::new();
    let mut c = t.component("victim");
    let (mut out, mut input) = pair(&mut c, "/odom", checked(), checked());
    // A value nothing else in the files has.
    let n = 0x5EED_F00D;
    out.set(&num(n)).unwrap();
    assert!(damage(&t.dir, &n.to_le_bytes()) > 0, "the message is in shared memory");
    assert_eq!(take(&mut input), None);
    assert_eq!(input.refused(), 1);
    // The count is there for the tools too, in the hazard segment of the reader.
    let slots = crom_shm::writers(&t.dir, "/odom").unwrap();
    let slot = crom_shm::slot_name("/odom", &slots[0]).unwrap();
    let info = crom_shm::inspect(&t.dir, &slot).unwrap();
    assert_eq!(info.readers.iter().map(|r| r.rejected).sum::<u64>(), 1);
}

// Verifies SR-12.
#[test]
fn a_message_of_another_topic_is_refused() {
    let t = TestDomain::new();
    let mut c = t.component("victim");
    let mut input = c.connect_in_bytes("/cmd_vel", NUM, checked()).unwrap();
    // A writer of the topic that adds a check as another topic of the same type: what is written
    // where it does not belong (a remap gone wrong, a process writing the wrong slot).
    let hash = crom_idl::Registry::new({
        let mut s = MemorySource::new();
        s.insert(NUM, "uint32 n");
        s
    })
    .description(NUM)
    .unwrap()
    .hash();
    let slot = crom_shm::slot_name("/cmd_vel", "99-0").unwrap();
    let mut w = crom_shm::Writer::create(&t.dir, &slot, &hash.0, crom_shm::WriterConfig::new(64, 4)).unwrap();
    let other = topic_id("/cmd_vel_safe", &hash.0);
    let bytes = num(7);
    w.set_checked(&bytes, 1, |seq| Check::of(other, seq, 1, &bytes)).unwrap();
    w.announce();
    assert_eq!(take(&mut input), None);
    assert_eq!(input.refused(), 1);
    // Checked as this topic, it is read.
    let this = topic_id("/cmd_vel", &hash.0);
    w.set_checked(&bytes, 2, |seq| Check::of(this, seq, 2, &bytes)).unwrap();
    assert_eq!(take(&mut input), Some(7));
}

// Verifies SR-12.
#[test]
fn a_number_that_goes_back_is_refused() {
    let t = TestDomain::new();
    let mut c = t.component("victim");
    let (mut out, mut input) = pair(&mut c, "/joint", checked(), checked());
    for n in 1..=3 {
        out.set(&num(n)).unwrap();
        assert_eq!(take(&mut input), Some(n));
    }
    // The newest-sample word of the slot made to point at an older buffer, still intact and
    // well checked: what was said before, said again.
    let slots = crom_shm::writers(&t.dir, "/joint").unwrap();
    let slot = crom_shm::slot_name("/joint", &slots[0]).unwrap();
    let encoded = slot.trim_start_matches('/').replace('/', "%2F");
    let file = std::fs::read_dir(&t.dir)
        .unwrap()
        .map(|e| e.unwrap().path())
        .find(|p| p.extension().is_some_and(|e| e == "data") && std::fs::read(p).is_ok_and(|b| b.len() > 384))
        .unwrap_or_else(|| panic!("the data file of {encoded}"));
    let bytes = std::fs::read(&file).unwrap();
    // The data header (crom-shm/src/layout.rs): buffers at 384, `stride` at 64, `latest` at 104.
    let word = |at: usize| u64::from_le_bytes(bytes[at..at + 8].try_into().unwrap());
    let (stride, n_buffers) = (word(64) as usize, u32::from_le_bytes(bytes[52..56].try_into().unwrap()));
    let latest = word(104);
    assert_eq!(crom_shm::protocol::seq_of(latest), 3);
    // Message 2 is still in its buffer, found by the number in its header.
    let older = (0..n_buffers).find(|i| word(384 + *i as usize * stride) == 2).expect("message 2 in its buffer");
    let mut patched = bytes.clone();
    patched[104..112].copy_from_slice(&crom_shm::protocol::pack(2, older).to_le_bytes());
    std::fs::write(&file, &patched).unwrap();
    assert_eq!(take(&mut input), None, "a message of before, again");
    assert_eq!(input.refused(), 1);
}

// Verifies SR-12.
#[test]
fn a_drain_skips_what_does_not_match_and_keeps_the_rest() {
    let t = TestDomain::new();
    let mut c = t.component("drainer");
    let history = Options { history: 16, ..checked() };
    let (mut out, mut input) = pair(&mut c, "/events", history, checked());
    for n in 1..=10 {
        // Every third message damaged on its way.
        if n % 3 == 0 {
            t.corrupt("/events");
        }
        out.set(&num(n)).unwrap();
        if n % 3 == 0 {
            t.healed();
        }
    }
    let mut seen = Vec::new();
    input.drain(|bytes, _| seen.push(read_num(bytes))).unwrap();
    assert_eq!(seen, vec![1, 2, 4, 5, 7, 8, 10]);
    assert_eq!(input.refused(), 3);
    // Nothing more to drain, and nothing counted twice.
    input.drain(|_, _| panic!("drained twice")).unwrap();
    assert_eq!(input.refused(), 3);
}

// Verifies SR-12.
#[test]
fn a_topic_declared_in_the_domain_is_signed_without_a_word_in_the_code() {
    let t = TestDomain::new();
    crom::DomainTable::write(&crom::integrity::Checked(vec!["/cmd_vel".to_string()]), &t.domain()).unwrap();
    let mut c = t.component("declared");
    // Neither port asks for it: the domain does.
    let (mut out, mut input) = pair(&mut c, "/cmd_vel", Options::default(), Options::default());
    let mut unchecked = c.connect_out_bytes("/cmd_vel", NUM, Options::default()).unwrap();
    drop(unchecked.set(&num(0)));
    out.set(&num(1)).unwrap();
    assert_eq!(take(&mut input), Some(1));
    // Another topic is not.
    let (mut o2, mut i2) = pair(&mut c, "/other", Options::default(), Options::default());
    o2.set(&num(2)).unwrap();
    assert_eq!(take(&mut i2), Some(2));
    // A writer of the declared topic made without the declaration (another program, by
    // hand on the store) is refused.
    let hash = crom_idl::Registry::new({
        let mut s = MemorySource::new();
        s.insert(NUM, "uint32 n");
        s
    })
    .description(NUM)
    .unwrap()
    .hash();
    let slot = crom_shm::slot_name("/cmd_vel", "98-0").unwrap();
    let mut raw = crom_shm::Writer::create(&t.dir, &slot, &hash.0, crom_shm::WriterConfig::new(64, 4)).unwrap();
    raw.set(&num(3), 3).unwrap();
    raw.announce();
    assert_eq!(take(&mut input), None);
    assert_eq!(input.refused(), 1);
    // And the endpoint says it, for cromd and the tools.
    let records = std::fs::read_dir(t.domain().endpoints_dir()).unwrap();
    let texts: Vec<String> = records.map(|e| std::fs::read_to_string(e.unwrap().path()).unwrap()).collect();
    let on_cmd_vel = texts.iter().filter(|t| t.contains("topic=/cmd_vel\n"));
    assert!(on_cmd_vel.clone().count() >= 2);
    assert!(on_cmd_vel.into_iter().all(|t| t.contains("integrity=true\n")), "{texts:?}");
    assert!(texts.iter().filter(|t| t.contains("topic=/other\n")).all(|t| !t.contains("integrity")));
}

#[test]
fn what_is_refused_goes_to_the_black_box() {
    let t = TestDomain::new();
    std::fs::write(crom::Domain::file_in(&t.dir, crom::Domain::blackbox_settings), "ring\t262144\n").unwrap();
    let mut c = t.component("boxed");
    let (mut out, mut input) = pair(&mut c, "/cmd_vel", Options::default(), checked());
    out.set(&num(1)).unwrap();
    assert_eq!(take(&mut input), None);
    let ring = crom_shm::blackbox::BoxRing::open(&t.dir, 0).unwrap();
    let mut found = Vec::new();
    let mut pos = 0;
    while let crom_shm::boxring::Read::Good(record, next) = ring.read(pos) {
        let e = crom::blackbox::Entry::of(&record);
        if e.kind == Some(crom::blackbox::Kind::Integrity) {
            found.push(e);
        }
        pos = next;
    }
    assert_eq!(found.len(), 1, "{found:?}");
    assert_eq!(found[0].level, crom::Level::Error);
    assert!(found[0].text.contains("refused 1 message(s) of /cmd_vel: it carries no check"), "{:?}", found[0]);
    assert_eq!(found[0].source, "/boxed");
}

// D-166 (MEM-04): what decides how long a message lives has a local check, always: a write
// time changed in the header of a buffer or of a history record is refused, never believed.
#[test]
fn a_damaged_write_time_does_not_make_a_message_live_longer() {
    let t = TestDomain::new();
    let mut c = t.component("timer");
    let writer = Options { history: 4, ..Options::default().valid_for(std::time::Duration::from_millis(500)) };
    let (mut out, mut input) = pair(&mut c, "/cmd", writer, Options::default());
    let word = |b: &[u8], at: usize| u64::from_le_bytes(b[at..at + 8].try_into().unwrap());
    let later = |path: &Path, at: &dyn Fn(&[u8]) -> usize| {
        let mut b = std::fs::read(path).unwrap();
        let at = at(&b);
        let moved = word(&b, at) + 1_000_000_000;
        b[at..at + 8].copy_from_slice(&moved.to_le_bytes());
        std::fs::write(path, &b).unwrap();
    };
    let files: Vec<_> = std::fs::read_dir(&t.dir).unwrap().map(|e| e.unwrap().path()).collect();
    let data = files.iter().find(|p| p.extension().is_some_and(|e| e == "data")).unwrap().clone();
    let hist = files.iter().find(|p| p.to_string_lossy().ends_with("hist")).unwrap().clone();
    // The record of message 1 in the history (crom-shm/src/history.rs: records at 4096, `mono`
    // at 32): a drain leaves it out and gives message 2.
    out.set(&num(1)).unwrap();
    out.set(&num(2)).unwrap();
    later(&hist, &|_| 4096 + 32);
    let mut drained = vec![];
    input.drain(|b, _| drained.push(read_num(b))).unwrap();
    assert_eq!((drained, input.refused()), (vec![2], 1));
    // The buffer of message 3 (crom-shm/src/layout.rs: buffers at 384, `stride` at 64; in a
    // buffer header `seq` at 0 and `write_mono` at 16).
    out.set(&num(3)).unwrap();
    later(&data, &|b| {
        let stride = word(b, 64) as usize;
        (0..8).map(|i| 384 + i * stride).find(|at| word(b, *at) == 3).unwrap() + 16
    });
    assert_eq!(take(&mut input), None, "a damaged header is refused");
    assert_eq!(input.refused(), 2);
    // A new one, whole, is read.
    out.set(&num(4)).unwrap();
    assert_eq!(take(&mut input), Some(4));
}

// A slot of the topic that cannot be read (cut short) is an error each time it is looked at:
// looked at again in a while, not only once (D-170).
#[test]
fn a_slot_that_cannot_be_read_is_an_error_each_time_it_is_looked_at_again() {
    let t = TestDomain::new();
    let mut c = t.component("reader");
    let mut input = c.connect_in_bytes("/cut", NUM, Options::default()).unwrap();
    // Where a writer of the topic would be, a file too short for a header, of a process that
    // runs (this one): a slot of a process that is gone is stale, not an error. Its name is
    // learnt in another domain: a look that saw the whole writer go here would clean what
    // took its name.
    let owner = format!("{}-97", std::process::id());
    let slot = crom_shm::slot_name("/cut", &owner).unwrap();
    let elsewhere = TestDomain::new();
    let raw = crom_shm::Writer::create(&elsewhere.dir, &slot, &[3; 32], crom_shm::WriterConfig::new(64, 4)).unwrap();
    let data = std::fs::read_dir(&elsewhere.dir)
        .unwrap()
        .filter_map(|e| e.ok().map(|e| e.path()))
        .find(|p| p.to_string_lossy().contains(&owner) && p.extension().is_some_and(|x| x == "data"))
        .unwrap();
    drop(raw);
    std::fs::write(t.dir.join(data.file_name().unwrap()), [0u8; 8]).unwrap();
    // A slot that comes and goes, for the discoverer to look.
    let bump = crom_shm::slot_name("/bump", "1-0").unwrap();
    drop(crom_shm::Writer::create(&t.dir, &bump, &[3; 32], crom_shm::WriterConfig::new(64, 4)).unwrap());
    let start = Instant::now();
    let mut errors = 0;
    while errors < 3 {
        assert!(start.elapsed() < Duration::from_secs(10), "{errors} errors");
        if input.take().is_err() {
            errors += 1;
        }
        std::thread::sleep(Duration::from_millis(5));
    }
}
