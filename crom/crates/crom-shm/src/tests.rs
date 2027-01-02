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

//! White-box tests: layout, packing, corruption and liveness.

use std::io::{Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering::SeqCst};

use crate::layout::*;
use crate::proc::{encode_name, group_of, parse_stat, Paths};
use crate::protocol::{idx_of, pack, pick_free, pin, publish, seq_of, unpin, AtomicU64, MAX_SEQ, NO_HAZARD};
use crate::registry::Registry;
use crate::{reclaim_dead_readers, remove_orphan_hazards, remove_stale, Error, Reader, Writer, WriterConfig};

const HASH: [u8; 32] = [7; 32];
static COUNTER: AtomicU32 = AtomicU32::new(0);

/// Unique directory under /dev/shm; must be empty when dropped.
struct TestDir(PathBuf);

impl TestDir {
    fn new(tag: &str) -> Self {
        let n = COUNTER.fetch_add(1, SeqCst);
        let path = PathBuf::from(format!("/dev/shm/crom-shm-unit-{}-{n}-{tag}", std::process::id()));
        std::fs::create_dir_all(&path).unwrap();
        Self(path)
    }
    fn path(&self) -> &Path {
        &self.0
    }
    fn files(&self) -> Vec<String> {
        let mut names: Vec<String> = std::fs::read_dir(&self.0)
            .unwrap()
            .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
            // The change counter of the directory stays for as long as the directory, and
            // the lifelines of the processes for as long as they have writers.
            .filter(|name| name != ".epoch" && name != "lifelines")
            .collect();
        names.sort();
        names
    }
    fn data(&self, name: &str) -> PathBuf {
        Paths::new(&self.0, name).unwrap().data()
    }
}

impl Drop for TestDir {
    fn drop(&mut self) {
        let left = self.files();
        let _ = std::fs::remove_dir_all(&self.0);
        if !std::thread::panicking() {
            assert!(left.is_empty(), "leftover files: {left:?}");
        }
    }
}

/// Offset of a field of a repr(C) struct (offset_of! needs Rust 1.77).
macro_rules! off {
    ($t:ty, $f:ident) => {{
        let uninit = std::mem::MaybeUninit::<$t>::uninit();
        let base = uninit.as_ptr();
        // SAFETY: only the address of the field is computed, nothing is read.
        unsafe { std::ptr::addr_of!((*base).$f) as usize - base as usize }
    }};
}

/// Overwrites bytes of a file, as a faulty or hostile process would.
// Waits for `what`, which the discoverer brings about soon.
fn until(what: impl Fn() -> bool) {
    let start = std::time::Instant::now();
    while !what() {
        assert!(start.elapsed() < std::time::Duration::from_secs(5), "never happened");
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
}

fn patch(path: &Path, offset: usize, bytes: &[u8]) {
    let mut file = std::fs::OpenOptions::new().write(true).open(path).unwrap();
    file.seek(SeekFrom::Start(offset as u64)).unwrap();
    file.write_all(bytes).unwrap();
}

/// Pid of a process that has already exited.
fn dead_pid() -> u32 {
    let mut child = std::process::Command::new("/bin/true").spawn().unwrap();
    let pid = child.id();
    child.wait().unwrap();
    assert!(crate::proc::start_time(pid).is_none());
    pid
}

fn slot(dir: &TestDir, max_readers: u32) -> Writer {
    Writer::create(dir.path(), "/s", &HASH, WriterConfig::new(64, max_readers)).unwrap()
}

// ---------- packing and layout ----------

// Verifies SR-15.
#[test]
fn latest_word_packing_round_trips_at_the_edges() {
    for seq in [0, 1, 2, 0xFFFF, 0x1_0000, MAX_SEQ - 1, MAX_SEQ] {
        for idx in [0, 1, 2, 255, 256, MAX_BUFFERS - 1, MAX_BUFFERS] {
            let word = pack(seq, idx);
            assert_eq!((seq_of(word), idx_of(word)), (seq, idx));
        }
    }
    // Distinct inputs give distinct words: no field bleeds into the other.
    assert_ne!(pack(1, 0), pack(0, 1));
    assert_eq!(seq_of(pack(MAX_SEQ, 0)), MAX_SEQ);
    assert_eq!(pack(0, 0), 0);
    assert_eq!(idx_of(pack(0, 0x1_0000)), 0, "index is masked to 16 bits");
}

#[test]
fn entry_word_packing_round_trips_at_the_edges() {
    for id in [1, 2, MAX_ID] {
        for pid in [1, 2, 4_194_303, MAX_PID] {
            for state in [ENTRY_CLAIMING, ENTRY_ACTIVE] {
                let word = entry_word(id, pid, state);
                assert_eq!((entry_id(word), entry_pid(word), entry_state(word)), (id, pid, state));
                assert_ne!(word, ENTRY_FREE);
            }
        }
    }
    assert_eq!(MAX_PID, (1 << 22) - 1, "covers the Linux pid_max limit");
}

#[test]
fn geometry_strides_and_offsets() {
    for (capacity, payload) in [(0, 0), (1, 64), (63, 64), (64, 64), (65, 128), (4096, 4096), (4097, 4160)] {
        let g = Geometry::new(capacity, 3).unwrap();
        assert_eq!(g.stride, BUF_HEADER_SIZE + payload, "capacity {capacity}");
        assert_eq!(g.total, HEADER_SIZE + 3 * g.stride);
        assert_eq!(g.buf_offset(0), HEADER_SIZE);
        assert_eq!(g.buf_offset(2), HEADER_SIZE + 2 * g.stride);
        for idx in 0..3 {
            assert_eq!(g.payload_offset(idx) % PAYLOAD_ALIGN, 0);
            assert!(g.payload_offset(idx) + capacity <= g.total);
        }
    }
}

// Verifies SR-11.
#[test]
fn geometry_rejects_out_of_range_values() {
    assert!(Geometry::new(8, 0).is_err());
    assert!(Geometry::new(8, 1).is_err());
    assert!(Geometry::new(8, 2).is_ok());
    assert!(Geometry::new(8, MAX_BUFFERS).is_ok());
    assert!(Geometry::new(8, MAX_BUFFERS + 1).is_err());
    assert!(Geometry::new(8, u32::MAX).is_err());
    assert!(Geometry::new(MAX_CAPACITY, 2).is_ok());
    assert!(Geometry::new(MAX_CAPACITY + 1, 2).is_err());
    assert!(Geometry::new(usize::MAX, 2).is_err());
    // The largest legal geometry does not overflow: on a 64-bit machine it is made, on a
    // 32-bit one (65535 buffers of 1 GiB) it is refused as too large, never wrapped around.
    match Geometry::new(MAX_CAPACITY, MAX_BUFFERS) {
        Ok(g) => assert!(cfg!(target_pointer_width = "64") && g.total > MAX_CAPACITY),
        Err(why) => assert!(cfg!(not(target_pointer_width = "64")) && why == "segment too large", "{why}"),
    }
}

#[test]
fn header_layout_is_stable_and_small() {
    // Fixed ABI between processes: changing any of these needs a version bump.
    assert_eq!(off!(DataHeader, magic), 0);
    assert_eq!(off!(DataHeader, version), 8);
    assert_eq!(off!(DataHeader, header_size), 12);
    assert_eq!(off!(DataHeader, type_hash), 16);
    assert_eq!(off!(DataHeader, name_len), 48);
    assert_eq!(off!(DataHeader, n_buffers), 52);
    assert_eq!(off!(DataHeader, capacity), 56);
    assert_eq!(off!(DataHeader, stride), 64);
    assert_eq!(off!(DataHeader, total_size), 72);
    assert_eq!(off!(DataHeader, writer_pid), 80);
    assert_eq!(off!(DataHeader, closed), 84);
    assert_eq!(off!(DataHeader, writer_start), 88);
    assert_eq!(off!(DataHeader, nonce), 96);
    assert_eq!(off!(DataHeader, latest), 104);
    assert_eq!(off!(DataHeader, name), 112);
    assert_eq!(off!(DataHeader, notify), 368);
    assert_eq!(off!(DataHeader, help_entries), 372);
    assert_eq!(off!(DataHeader, valid_for_ns), 376);
    assert_eq!(std::mem::size_of::<DataHeader>(), HEADER_SIZE);
    assert_eq!(std::mem::size_of::<BufHeader>(), 48);
    assert_eq!(off!(BufHeader, check), 32);
    assert_eq!(off!(BufHeader, meta), 40);
    assert_eq!(std::mem::size_of::<RegHeader>(), 48);
    assert_eq!(off!(RegHeader, generation), 24);
    assert_eq!(off!(RegHeader, acked), 40);
    assert_eq!(off!(HazHeader, waiting), 12);
    assert_eq!(off!(HazHeader, hazard), 24);
    assert_eq!(off!(HazHeader, read_seq), 32);
    assert_eq!(off!(HazHeader, rejected), 40);
    assert_eq!(off!(HazHeader, ann), 48);
    assert_eq!(off!(HazHeader, retries), 56);
    assert_eq!(off!(HazHeader, lost), 64);
    assert_eq!(std::mem::size_of::<HazHeader>(), HAZ_SIZE);
    assert_eq!(VERSION, 10);
    // Per-slot overhead, reported in the crate docs.
    assert_eq!((HEADER_SIZE, BUF_HEADER_SIZE, REG_HEADER_SIZE, REG_ENTRY_SIZE, HAZ_SIZE), (384, 64, 64, 16, 72));
    assert_eq!(registry_size(0), 64);
    // An entry and its ack (D-170) per reader.
    assert_eq!(registry_size(10), 304);
    assert_eq!(crate::layout::ack_offset(10, 3), 64 + 160 + 24);
}

// Verifies SR-5.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn a_message_is_good_for_what_its_writer_says_after_its_publication() {
    let dir = TestDir::new("validfor");
    let ms = std::time::Duration::from_millis;
    let config = WriterConfig::new(64, 2).valid_for(Some(ms(40)));
    let mut writer = Writer::create(dir.path(), "/s", &HASH, config).unwrap();
    let mut reader = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    assert_eq!(reader.valid_for(), Some(ms(40)));
    writer.set(b"go", 1).unwrap();
    let written = reader.get().unwrap().write_time();
    assert!(!reader.expired(written), "just published");
    std::thread::sleep(ms(60));
    assert!(reader.expired(written), "60 ms after, of 40");
    // A new one is good again.
    writer.set(b"go", 2).unwrap();
    let written = reader.get().unwrap().write_time();
    assert!(!reader.expired(written));
    // Without it, or with zero: for ever.
    for (valid_for, name) in [(None, "/t"), (Some(ms(0)), "/u")] {
        let config = WriterConfig::new(64, 2).valid_for(valid_for);
        let _w = Writer::create(dir.path(), name, &HASH, config).unwrap();
        let r = Reader::connect(dir.path(), name, &HASH).unwrap();
        assert_eq!(r.valid_for(), None);
        assert!(!r.expired(0), "{valid_for:?}");
    }
}

#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn a_slot_with_help_has_twice_the_buffers_and_a_help_per_reader_after_them() {
    let dir = TestDir::new("geomh");
    let writer = Writer::create(dir.path(), "/s", &HASH, WriterConfig::new(100, 3).with_help()).unwrap();
    let g = Geometry::helped(100, 8, 3).unwrap();
    assert_eq!((writer.n_buffers(), writer.segment_size()), (8, g.total));
    assert_eq!(g.total, Geometry::new(100, 8).unwrap().total + 3 * HELP_ENTRY_SIZE);
    assert_eq!(g.help_offset(0), Geometry::new(100, 8).unwrap().total);
    assert_eq!(g.help_offset(2) + HELP_ENTRY_SIZE, g.total);
    assert_eq!(std::fs::metadata(dir.data("/s")).unwrap().len(), g.total as u64);
    assert_eq!(crate::helped_slot_bytes(100, 8, 3), Some(g.total));
    // Buffers said are kept; out of range readers or buffers are refused.
    let said = WriterConfig::new(100, 3).with_help().with_buffers(5);
    assert_eq!(Writer::create(dir.path(), "/t", &HASH, said).unwrap().n_buffers(), 5);
    assert!(Geometry::helped(100, 8, MAX_READERS + 1).is_err());
    assert!(Geometry::helped(100, 1, 3).is_err());
    assert_eq!(crate::helped_slot_bytes(MAX_CAPACITY + 1, 8, 3), None);
}

// Verifies SR-4.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn a_reader_of_a_slot_with_help_reads_what_is_written() {
    let dir = TestDir::new("helped");
    let mut writer = Writer::create(dir.path(), "/s", &HASH, WriterConfig::new(64, 2).with_help()).unwrap();
    let mut reader = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    assert!(reader.get().is_none(), "nothing written yet");
    for n in 1..=20u8 {
        writer.set(&[n; 10], i64::from(n)).unwrap();
        let sample = reader.get().unwrap();
        assert_eq!((sample.seq(), sample.bytes()), (u64::from(n), &[n; 10][..]));
    }
    // Nobody published in between: no pin looked twice.
    assert_eq!(reader.retries(), 0);
    let info = crate::inspect(dir.path(), "/s").unwrap();
    assert_eq!(info.readers[0].retries, 0);
}

// Verifies SR-4.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn a_new_reader_in_the_place_of_another_is_not_given_its_help() {
    let dir = TestDir::new("helpreset");
    let mut writer = Writer::create(dir.path(), "/s", &HASH, WriterConfig::new(64, 1).with_help()).unwrap();
    let first = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    writer.set(b"a", 1).unwrap();
    // As if the writer had helped the first reader's first pin, and kept the help.
    let stale = crate::protocol::next_token(0, 1);
    writer.help_token(0).store(stale, SeqCst);
    drop(first);
    let mut second = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    // Its tokens carry its id (D-170): the help left in place 0 never matches them.
    assert_ne!(crate::protocol::next_token(0, 2), stale);
    writer.set(b"b", 2).unwrap();
    assert_eq!(second.get().unwrap().bytes(), b"b");
}

// Verifies SR-10.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn a_slot_that_says_more_helped_readers_than_it_has_room_for_is_refused() {
    crate::sealed::files_in_this_thread();
    let dir = TestDir::new("helpsaid");
    let _writer = Writer::create(dir.path(), "/s", &HASH, WriterConfig::new(64, 1).with_help()).unwrap();
    patch(&dir.data("/s"), off!(DataHeader, help_entries), &1000u32.to_le_bytes());
    // Its size no longer matches what the header says it is.
    let err = Reader::connect(dir.path(), "/s", &HASH).unwrap_err();
    assert!(matches!(err, Error::Corrupt(_)), "{err:?}");
    let err = crate::inspect(dir.path(), "/s").unwrap_err();
    assert!(matches!(err, Error::Truncated), "{err:?}");
    patch(&dir.data("/s"), off!(DataHeader, help_entries), &u32::MAX.to_le_bytes());
    assert!(matches!(Reader::connect(dir.path(), "/s", &HASH), Err(Error::Corrupt(_))));
}

#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn real_segment_matches_the_geometry() {
    let dir = TestDir::new("geom");
    let writer = Writer::create(dir.path(), "/s", &HASH, WriterConfig::new(100, 3)).unwrap();
    let g = Geometry::new(100, 5).unwrap();
    assert_eq!(writer.segment_size(), g.total);
    assert_eq!(std::fs::metadata(dir.data("/s")).unwrap().len(), g.total as u64);
    for idx in 0..5 {
        assert_eq!(writer.payload_addr(idx) % PAYLOAD_ALIGN, 0);
    }
    let reg = Paths::new(dir.path(), "/s").unwrap().registry(writer.nonce());
    assert_eq!(std::fs::metadata(reg).unwrap().len(), registry_size(3) as u64);
}

// Verifies SR-9.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn file_permissions_enforce_who_writes() {
    use std::os::unix::fs::PermissionsExt;
    let dir = TestDir::new("perms");
    let writer = slot(&dir, 1);
    let _reader = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    let paths = Paths::new(dir.path(), "/s").unwrap();
    let mode = |p: PathBuf| std::fs::metadata(p).unwrap().permissions().mode() & 0o777;
    // Only their owner can open them: other users of the machine read nothing.
    assert_eq!(mode(paths.data()), 0o600);
    assert_eq!(mode(paths.registry(writer.nonce())), 0o600);
    assert_eq!(mode(paths.hazard(writer.nonce(), 1)), 0o600);
}

#[test]
fn names_encode_without_dots_or_slashes() {
    assert_eq!(encode_name("/scan").unwrap(), "%2Fscan");
    assert_eq!(encode_name("a-b_c9").unwrap(), "a-b_c9");
    assert_eq!(encode_name("/a.b").unwrap(), "%2Fa%2Eb");
    assert_eq!(encode_name("%").unwrap(), "%25");
    let names = ["/a", "/a/b", "/a.b", "a", "/a%2Fb", "%2Fa", "/A", "/ñ"];
    let encoded: std::collections::BTreeSet<_> = names.iter().map(|n| encode_name(n).unwrap()).collect();
    assert_eq!(encoded.len(), names.len(), "encoding is injective");
    assert!(encoded.iter().all(|e| !e.contains('.') && !e.contains('/')));
    // Length limits: raw 256 bytes, encoded 200 bytes.
    assert!(encode_name(&"a".repeat(200)).is_ok());
    assert!(matches!(encode_name(&"a".repeat(201)), Err(Error::InvalidName)));
    assert!(encode_name(&"/".repeat(66)).is_ok());
    assert!(matches!(encode_name(&"/".repeat(67)), Err(Error::InvalidName)));
    assert!(matches!(encode_name(""), Err(Error::InvalidName)));
    assert!(matches!(encode_name("\0"), Err(Error::InvalidName)));
}

// Verifies SR-7.
#[test]
fn proc_stat_parsing() {
    let with = |comm: &str, state: &str, flags: u32| {
        format!("123 ({comm}) {state} 1 2 3 4 5 {flags} 7 8 9 10 11 12 13 14 15 16 17 18 4242 20 21")
    };
    let line = |comm: &str, state: &str| with(comm, state, 0x0040_4100);
    assert_eq!(parse_stat(&line("cat", "R")), Some(4242));
    assert_eq!(parse_stat(&line("a b) c (d", "S")), Some(4242), "command with spaces and parens");
    assert_eq!(parse_stat(&line("cat", "Z")), None, "zombie counts as dead");
    assert_eq!(parse_stat(&line("cat", "X")), None);
    // Exiting (PF_EXITING), not a zombie yet: gone, whatever its state says.
    assert_eq!(parse_stat(&with("cat", "R", 0x0040_4104)), None, "an exiting process counts as dead");
    assert_eq!(parse_stat(&with("cat", "D", 0x4)), None);
    assert_eq!(parse_stat(&with("cat", "R", 0x0040_4100 + 8)), Some(4242), "other flags say nothing");
    assert_eq!(parse_stat("123 (cat) R 1 2 3 4 5 x 7 8 9 10 11 12 13 14 15 16 17 18 4242"), None, "flags unreadable");
    assert_eq!(parse_stat("123 (cat) R 1 2"), None, "short line");
    // Its group, read the same way: only while it runs.
    assert_eq!(group_of(&line("a b) c (d", "S")), Some(2));
    assert_eq!(group_of(&line("cat", "Z")), None, "a zombie is no member");
    assert_eq!(group_of(&with("cat", "R", 0x4)), None, "nor one exiting");
    assert_eq!(group_of("123 (cat) R 1 y 3 4 5 0 7 8 9 10 11 12 13 14 15 16 17 18 4242"), None, "group unreadable");
    assert_eq!(parse_stat("garbage"), None);
    assert_eq!(parse_stat(""), None);
    let own = crate::proc::own_pid();
    let start = crate::proc::start_time(own).unwrap();
    assert!(crate::proc::is_alive(own, start));
    assert!(!crate::proc::is_alive(own, start + 1), "pid reuse is detected by the start time");
    assert!(crate::proc::monotonic_ns() > 0);
    assert_ne!(crate::proc::nonce(), crate::proc::nonce());
}

// ---------- protocol, single thread ----------

#[test]
fn pin_on_empty_slot_clears_the_hazard() {
    let latest = AtomicU64::new(0);
    let hazard = AtomicU64::new(3);
    assert_eq!(pin(&latest, &hazard), None);
    assert_eq!(hazard.load(SeqCst), NO_HAZARD);
    publish(&latest, 5, 2);
    assert_eq!(pin(&latest, &hazard), Some(pack(5, 2)));
    assert_eq!(hazard.load(SeqCst), 2);
    unpin(&hazard);
    assert_eq!(hazard.load(SeqCst), NO_HAZARD);
}

// Verifies SR-1.
#[test]
fn pick_free_skips_latest_and_hazards() {
    let mut busy = [u64::MAX; 4];
    let none: [AtomicU64; 0] = [];
    assert_eq!(pick_free(2, 0, none.iter(), &mut busy), Some(1));
    assert_eq!(pick_free(2, 1, none.iter(), &mut busy), Some(0));
    assert_eq!(pick_free(1, 0, none.iter(), &mut busy), None);
    assert_eq!(pick_free(0, 0, none.iter(), &mut busy), None);
    let hazards = [AtomicU64::new(0), AtomicU64::new(NO_HAZARD), AtomicU64::new(2)];
    assert_eq!(pick_free(4, 1, hazards.iter(), &mut busy), Some(3));
    assert_eq!(pick_free(3, 1, hazards.iter(), &mut busy), None);
    // Two readers on the same buffer use one buffer, not two.
    let same = [AtomicU64::new(0), AtomicU64::new(0)];
    assert_eq!(pick_free(3, 1, same.iter(), &mut busy), Some(2));
    // A hazard beyond the buffer count (garbage) blocks nothing.
    let garbage = [AtomicU64::new(99), AtomicU64::new(2), AtomicU64::new(u64::MAX - 1)];
    assert_eq!(pick_free(2, 0, garbage.iter(), &mut busy), Some(1));
}

// Verifies SR-3, SR-4.
#[test]
fn a_writer_with_help_gives_nothing_before_its_first_publication_nor_to_who_announces_nothing() {
    use crate::protocol::{pick_free_helping, Helped, NO_TOKEN};
    let words = |n: usize| (0..n).map(|_| AtomicU64::new(0)).collect::<Vec<_>>();
    let (hazard, ann, help_token, help_word) = (words(1), words(1), words(1), words(1));
    let reader = || Helped { hazard: &hazard[0], ann: &ann[0], help_token: &help_token[0], help_word: &help_word[0] };
    let mut busy = [0u64; 1];
    hazard[0].store(NO_HAZARD, SeqCst);
    // Announced, but nothing published yet: no help, and the latest buffer is still kept.
    ann[0].store(7, SeqCst);
    assert_eq!(pick_free_helping(4, pack(0, 0), std::iter::once(reader()), &mut busy), Some(1));
    assert_eq!(help_token[0].load(SeqCst), NO_TOKEN);
    // Published, but the reader announces nothing: no help either.
    ann[0].store(NO_TOKEN, SeqCst);
    assert_eq!(pick_free_helping(4, pack(3, 2), std::iter::once(reader()), &mut busy), Some(0));
    assert_eq!(help_token[0].load(SeqCst), NO_TOKEN);
    // Announced after a publication: the reader gets the latest buffer, which stays busy.
    ann[0].store(7, SeqCst);
    assert_eq!(pick_free_helping(4, pack(3, 0), std::iter::once(reader()), &mut busy), Some(1));
    assert_eq!((help_token[0].load(SeqCst), idx_of(help_word[0].load(SeqCst))), (7, 0));
}

// Verifies SR-3.
#[test]
fn a_writer_with_help_whose_buffers_are_all_busy_finds_none() {
    use crate::protocol::{pick_free_helping, Helped, NO_TOKEN};
    // 64 buffers, one word of the bitmap, all of it busy: the latest and 63 hazards.
    let hazards: Vec<AtomicU64> = (1..64).map(AtomicU64::new).collect();
    let quiet: Vec<[AtomicU64; 3]> =
        (1..64).map(|_| [AtomicU64::new(NO_TOKEN), AtomicU64::new(0), AtomicU64::new(0)]).collect();
    let readers = hazards.iter().zip(&quiet).map(|(hazard, [ann, help_token, help_word])| Helped {
        hazard,
        ann,
        help_token,
        help_word,
    });
    let mut busy = [0u64; 1];
    assert_eq!(pick_free_helping(64, pack(1, 0), readers, &mut busy), None);
    // A bitmap too short for the buffers is refused, not overrun.
    assert_eq!(pick_free_helping(65, pack(1, 0), std::iter::empty(), &mut busy), None);
}

#[test]
fn pick_free_across_bitmap_word_boundaries() {
    use crate::protocol::busy_words;
    assert_eq!(
        (busy_words(0), busy_words(1), busy_words(64), busy_words(65), busy_words(MAX_BUFFERS)),
        (0, 1, 1, 2, 1024)
    );
    for n in [63u32, 64, 65, 127, 128, 129, 200] {
        let mut busy = vec![0xDEAD_BEEFu64; busy_words(n)];
        // Everything pinned except the last buffer.
        let hazards: Vec<AtomicU64> = (1..n - 1).map(|i| AtomicU64::new(u64::from(i))).collect();
        assert_eq!(pick_free(n, 0, hazards.iter(), &mut busy), Some(n - 1), "n {n}");
        // Everything busy: no phantom buffer beyond n in the last word.
        let all: Vec<AtomicU64> = (1..n).map(|i| AtomicU64::new(u64::from(i))).collect();
        assert_eq!(pick_free(n, 0, all.iter(), &mut busy), None, "n {n}");
        // Scratch space too small is an error, not an out-of-bounds write.
        let mut short = vec![0u64; busy_words(n) - 1];
        assert_eq!(pick_free(n, 0, hazards.iter(), &mut short), None, "n {n}");
    }
}

// Verifies SR-3.
#[test]
fn stale_tentative_hazard_cannot_starve_the_writer() {
    // Regression: with one reader and 3 buffers the writer always finds one,
    // whatever single value the reader's hazard holds.
    let mut busy = [0u64; 1];
    for latest in 0..3 {
        for hazard in [0, 1, 2, NO_HAZARD] {
            let hazards = [AtomicU64::new(hazard)];
            let picked = pick_free(3, latest, hazards.iter(), &mut busy).unwrap();
            assert!(picked != latest && u64::from(picked) != hazard);
        }
    }
}

// ---------- sequence exhaustion ----------

// Verifies SR-15.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn a_writer_that_takes_over_continues_the_numbering() {
    let dir = TestDir::new("seqcont");
    let mut writer = slot(&dir, 1);
    writer.continue_from(41);
    let mut reader = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    assert_eq!(writer.set(b"a", 0).unwrap(), 42);
    assert_eq!(reader.get().unwrap().seq(), 42);
    // Once it has written, the numbering is its own: asking again changes nothing.
    writer.continue_from(7);
    assert_eq!(writer.set(b"b", 0).unwrap(), 43);
    // Nor does taking over from another writer then.
    let mut before = Writer::create(dir.path(), "/before", &HASH, WriterConfig::new(64, 1)).unwrap();
    before.continue_from(99);
    writer.take_over(&before);
    assert_eq!(writer.set(b"c", 0).unwrap(), 44);
    drop(writer);
    // Past the end it stops at the maximum, never wraps.
    let mut writer = slot(&dir, 1);
    writer.continue_from(u64::MAX);
    assert_eq!(writer.seq(), MAX_SEQ);
    assert!(matches!(writer.set(b"c", 0), Err(Error::SeqExhausted)));
}

#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn numbers_a_writer_skips_are_a_gap_before_its_next_message() {
    let dir = TestDir::new("seqskip");
    let mut writer = slot(&dir, 1);
    assert_eq!(writer.set(b"a", 0).unwrap(), 1);
    writer.skip(3);
    writer.skip(0);
    assert_eq!(writer.seq(), 4, "nothing published yet");
    assert_eq!(writer.set(b"b", 0).unwrap(), 5);
    // Never past the maximum, and never wrapped.
    writer.skip(u64::MAX);
    assert_eq!(writer.seq(), MAX_SEQ);
    assert!(matches!(writer.set(b"c", 0), Err(Error::SeqExhausted)));
}

// Verifies SR-15.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn sequence_counter_stops_at_its_maximum_instead_of_wrapping() {
    let dir = TestDir::new("seqmax");
    let mut writer = slot(&dir, 1);
    writer.force_seq(MAX_SEQ - 2);
    assert_eq!(writer.set(b"a", 0).unwrap(), MAX_SEQ - 1);
    let mut reader = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    assert_eq!(reader.get().unwrap().seq(), MAX_SEQ - 1);
    assert_eq!(writer.set(b"b", 0).unwrap(), MAX_SEQ);
    let sample = reader.get().unwrap();
    assert_eq!((sample.seq(), sample.bytes()), (MAX_SEQ, &b"b"[..]));
    assert!(matches!(writer.set(b"c", 0), Err(Error::SeqExhausted)));
    assert!(matches!(writer.loan(0), Err(Error::SeqExhausted)));
    // The last sample stays readable and nothing wrapped to "empty".
    assert_eq!(writer.seq(), MAX_SEQ);
    assert!(!reader.updated());
    assert_eq!(reader.get().unwrap().bytes(), b"b");
}

// ---------- corrupt data segments ----------

/// Creates a slot, lets `damage` alter its data file, and returns the connect error.
fn connect_after(tag: &str, damage: impl FnOnce(&Path)) -> Error {
    crate::sealed::files_in_this_thread();
    let dir = TestDir::new(tag);
    // Never dropped: its mapping may be truncated under it (SIGBUS on access).
    let mut writer = std::mem::ManuallyDrop::new(slot(&dir, 1));
    writer.set(b"x", 0).unwrap();
    damage(&dir.data("/s"));
    let err = Reader::connect(dir.path(), "/s", &HASH).unwrap_err();
    // A rejected connection registers nothing: only data + registry remain.
    assert_eq!(dir.files().len(), 2, "{:?}", dir.files());
    for file in dir.files() {
        std::fs::remove_file(dir.path().join(file)).unwrap();
    }
    err
}

// Verifies SR-11.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn corrupt_magic_is_rejected() {
    let err = connect_after("magic", |p| patch(p, off!(DataHeader, magic), b"NOTCROM!"));
    assert!(matches!(err, Error::BadMagic));
    let err = connect_after("magic1", |p| patch(p, 7, &[0]));
    assert!(matches!(err, Error::BadMagic), "single byte off");
}

// Verifies SR-11.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn other_versions_are_rejected() {
    for version in [0u32, VERSION - 1, VERSION + 1, u32::MAX] {
        let err = connect_after("version", |p| patch(p, off!(DataHeader, version), &version.to_le_bytes()));
        assert!(matches!(err, Error::BadVersion { found } if found == version));
    }
}

// Verifies SR-11.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn truncated_files_are_rejected() {
    let truncate =
        |len: u64| move |p: &Path| std::fs::OpenOptions::new().write(true).open(p).unwrap().set_len(len).unwrap();
    for len in [0, 1, HEADER_SIZE as u64 - 1] {
        assert!(matches!(connect_after("trunc-head", truncate(len)), Error::Truncated), "len {len}");
    }
    let full = Geometry::new(64, 3).unwrap().total as u64;
    for len in [HEADER_SIZE as u64, full - 1] {
        assert!(matches!(connect_after("trunc-body", truncate(len)), Error::Truncated), "len {len}");
    }
}

// Verifies SR-11.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn inconsistent_headers_are_rejected() {
    let cases: [(&str, usize, Vec<u8>); 8] = [
        ("header_size", off!(DataHeader, header_size), 0u32.to_le_bytes().to_vec()),
        ("name_len", off!(DataHeader, name_len), 257u32.to_le_bytes().to_vec()),
        ("n_buffers 0", off!(DataHeader, n_buffers), 0u32.to_le_bytes().to_vec()),
        ("n_buffers 1", off!(DataHeader, n_buffers), 1u32.to_le_bytes().to_vec()),
        ("n_buffers huge", off!(DataHeader, n_buffers), u32::MAX.to_le_bytes().to_vec()),
        ("capacity huge", off!(DataHeader, capacity), u64::MAX.to_le_bytes().to_vec()),
        ("stride", off!(DataHeader, stride), 65u64.to_le_bytes().to_vec()),
        ("total", off!(DataHeader, total_size), 1u64.to_le_bytes().to_vec()),
    ];
    for (what, offset, bytes) in cases {
        let err = connect_after("incons", |p| patch(p, offset, &bytes));
        assert!(matches!(err, Error::Corrupt(_)), "{what}: {err}");
    }
    // More buffers than the file holds, but otherwise consistent: truncated.
    let bigger = Geometry::new(64, 4).unwrap();
    let err = connect_after("grown", |p| {
        patch(p, off!(DataHeader, n_buffers), &4u32.to_le_bytes());
        patch(p, off!(DataHeader, total_size), &(bigger.total as u64).to_le_bytes());
    });
    assert!(matches!(err, Error::Truncated));
}

// Verifies SR-11.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn name_stored_in_the_segment_must_match() {
    // It damages the segment from outside: files, as where memory cannot be sealed (D-113).
    crate::sealed::files_in_this_thread();
    let err = connect_after("name", |p| patch(p, off!(DataHeader, name), b"/z"));
    assert!(matches!(err, Error::NameMismatch));
    // Same prefix, different length.
    let err = connect_after("namelen", |p| patch(p, off!(DataHeader, name_len), &1u32.to_le_bytes()));
    assert!(matches!(err, Error::NameMismatch));
    // A segment copied under another slot's file name is not accepted.
    let dir = TestDir::new("copy");
    let _writer = slot(&dir, 1);
    std::fs::copy(dir.data("/s"), dir.data("/other")).unwrap();
    assert!(matches!(Reader::connect(dir.path(), "/other", &HASH), Err(Error::NameMismatch)));
    std::fs::remove_file(dir.data("/other")).unwrap();
}

// Verifies SR-11.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn type_hash_differing_in_any_byte_is_rejected() {
    for byte in [0, 15, 31] {
        let err = connect_after("hash", |p| patch(p, off!(DataHeader, type_hash) + byte, &[0xAA]));
        assert!(matches!(err, Error::TypeMismatch), "byte {byte}");
    }
}

// Verifies SR-10.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn corrupt_latest_word_is_reported_not_followed() {
    // It damages the segment from outside: files, as where memory cannot be sealed (D-113).
    crate::sealed::files_in_this_thread();
    let dir = TestDir::new("latest");
    let mut writer = slot(&dir, 1);
    writer.set(b"good", 0).unwrap();
    let mut reader = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    assert_eq!(reader.get().unwrap().bytes(), b"good");
    // Index beyond the buffers: must not be dereferenced.
    patch(&dir.data("/s"), off!(DataHeader, latest), &pack(9, 60_000).to_le_bytes());
    assert!(matches!(reader.try_get(), Err(Error::Corrupt(_))));
    assert!(reader.get().is_none());
    assert_eq!(reader.pinned_buffer(), None, "nothing stays pinned after an error");
    // Valid index but a sequence the buffer does not carry.
    patch(&dir.data("/s"), off!(DataHeader, latest), &pack(9, 1).to_le_bytes());
    assert!(matches!(reader.try_get(), Err(Error::Corrupt(_))));
    assert_eq!(reader.seq(), 1, "last good sequence is kept");
}

// Verifies SR-10.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn buffer_length_beyond_capacity_is_reported() {
    // It damages the segment from outside: files, as where memory cannot be sealed (D-113).
    crate::sealed::files_in_this_thread();
    let dir = TestDir::new("buflen");
    let mut writer = slot(&dir, 1);
    writer.set(b"good", 0).unwrap();
    let mut reader = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    let idx = idx_of(writer_latest(&dir));
    let g = Geometry::new(64, 3).unwrap();
    for len in [65u64, u64::MAX] {
        patch(&dir.data("/s"), g.buf_offset(idx) + off!(BufHeader, len), &len.to_le_bytes());
        assert!(matches!(reader.try_get(), Err(Error::Corrupt(_))), "len {len}");
    }
    // Exactly the capacity is legal.
    patch(&dir.data("/s"), g.buf_offset(idx) + off!(BufHeader, len), &64u64.to_le_bytes());
    assert_eq!(reader.try_get().unwrap().unwrap().bytes().len(), 64);
}

// D-166 (MEM-04): what decides how long a message lives has a local check: a header whose
// write time, number or writer was changed is not intact, and a reader refuses it.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn a_damaged_header_is_not_intact() {
    crate::sealed::files_in_this_thread();
    let dir = TestDir::new("meta");
    let mut writer = slot(&dir, 1);
    assert!(writer.published().is_empty(), "nothing published yet");
    writer.set(b"good", 0).unwrap();
    let mut reader = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    let sample = reader.try_get().unwrap().unwrap();
    assert!(sample.intact());
    let (seq, written) = (sample.seq(), sample.write_time());
    assert_eq!(writer.written_at(), written);
    assert_eq!(writer.published(), b"good");
    assert!(reader.header_intact(seq, written, writer.header_check(seq, written)));
    assert!(!reader.header_intact(seq, written + 1, writer.header_check(seq, written)));
    let idx = idx_of(writer_latest(&dir));
    let g = Geometry::new(64, 3).unwrap();
    // A later write time would make it live longer: refused.
    patch(&dir.data("/s"), g.buf_offset(idx) + off!(BufHeader, write_mono), &(written + 1_000_000_000).to_le_bytes());
    assert!(!reader.try_get().unwrap().unwrap().intact());
    assert!(!reader.current().unwrap().intact());
    // Put back, it is whole again; a changed check is not.
    patch(&dir.data("/s"), g.buf_offset(idx) + off!(BufHeader, write_mono), &written.to_le_bytes());
    assert!(reader.try_get().unwrap().unwrap().intact());
    patch(&dir.data("/s"), g.buf_offset(idx) + off!(BufHeader, meta), &0u64.to_le_bytes());
    assert!(!reader.try_get().unwrap().unwrap().intact());
}

fn writer_latest(dir: &TestDir) -> u64 {
    let bytes = std::fs::read(dir.data("/s")).unwrap();
    let at = off!(DataHeader, latest);
    u64::from_le_bytes(bytes[at..at + 8].try_into().unwrap())
}

// ---------- corrupt registry and hazard segments ----------

// Verifies SR-10.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn corrupt_registry_is_rejected() {
    let reg_path = |dir: &TestDir, w: &Writer| Paths::new(dir.path(), "/s").unwrap().registry(w.nonce());
    let attempt = |damage: &dyn Fn(&Path)| {
        let dir = TestDir::new("reg");
        let writer = slot(&dir, 2);
        damage(&reg_path(&dir, &writer));
        let err = Reader::connect(dir.path(), "/s", &HASH).unwrap_err();
        let reclaim = reclaim_dead_readers(dir.path(), "/s").unwrap_err();
        assert_eq!(std::mem::discriminant(&err), std::mem::discriminant(&reclaim));
        // The writer does not create the registry file again on drop.
        drop(writer);
        let _ = std::fs::remove_dir_all(dir.path());
        std::fs::create_dir_all(dir.path()).unwrap();
        err
    };
    assert!(matches!(attempt(&|p| patch(p, 0, b"XXXXXXXX")), Error::BadMagic));
    assert!(matches!(
        attempt(&|p| patch(p, off!(RegHeader, version), &99u32.to_le_bytes())),
        Error::BadVersion { found: 99 }
    ));
    assert!(matches!(attempt(&|p| patch(p, off!(RegHeader, nonce), &[1; 8])), Error::Corrupt(_)));
    assert!(matches!(attempt(&|p| patch(p, off!(RegHeader, max_readers), &u32::MAX.to_le_bytes())), Error::Corrupt(_)));
    assert!(matches!(attempt(&|p| patch(p, off!(RegHeader, max_readers), &3u32.to_le_bytes())), Error::Truncated));
    let truncate =
        |len: u64| move |p: &Path| std::fs::OpenOptions::new().write(true).open(p).unwrap().set_len(len).unwrap();
    assert!(matches!(attempt(&truncate(0)), Error::Truncated));
    assert!(matches!(attempt(&truncate(REG_HEADER_SIZE as u64 + 8)), Error::Truncated));
    assert!(matches!(attempt(&|p| std::fs::remove_file(p).unwrap()), Error::NotFound));
}

// A reader whose hazard segment its writer cannot map is never taken (D-170): it pins
// nothing, and the writer goes on publishing, never blind.
// Verifies SR-10.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn a_reader_whose_hazard_segment_is_missing_or_bad_is_never_taken() {
    for case in ["missing", "magic", "version", "short", "id", "unreadable"] {
        let dir = TestDir::new("haz");
        let mut writer = slot(&dir, 2);
        writer.set(b"before", 0).unwrap();
        // A reader registered by hand, with its segment as the case says.
        let paths = Paths::new(dir.path(), "/s").unwrap();
        let registry = Registry::open(&paths.registry(writer.nonce()), writer.nonce()).unwrap();
        let (index, claiming) = registry.claim(std::process::id()).unwrap();
        let id = entry_id(claiming);
        let haz = paths.hazard(writer.nonce(), id);
        let mut header = [0u8; HAZ_SIZE];
        header[..8].copy_from_slice(&u64::from_le_bytes(*b"CROMHAZD").to_le_bytes());
        header[8..12].copy_from_slice(&VERSION.to_le_bytes());
        header[16..24].copy_from_slice(&id.to_le_bytes());
        match case {
            "missing" => {}
            "magic" => header[..8].copy_from_slice(b"BADMAGIC"),
            "version" => header[8..12].copy_from_slice(&99u32.to_le_bytes()),
            "short" => std::fs::write(&haz, &header[..8]).unwrap(),
            "id" => header[16..24].copy_from_slice(&9u64.to_le_bytes()),
            _ => {}
        }
        if !matches!(case, "missing" | "short") {
            std::fs::write(&haz, header).unwrap();
        }
        if case == "unreadable" {
            use std::os::unix::fs::PermissionsExt;
            std::fs::set_permissions(&haz, std::fs::Permissions::from_mode(0o000)).unwrap();
            if std::fs::File::open(&haz).is_ok() {
                // As root every file opens: nothing to show.
                continue;
            }
        }
        let word = entry_word(id, entry_pid(claiming), ENTRY_ACTIVE);
        registry.entry(index).word.store(word, SeqCst);
        registry.bump();
        // A good reader after it is taken: the discoverer looked at both.
        let mut good = Reader::connect(dir.path(), "/s", &HASH).unwrap();
        assert!(good.taken(), "{case}");
        assert_ne!(registry.ack(index).load(SeqCst), id, "{case}: never taken");
        assert_eq!(writer.set(b"after", 0).unwrap(), 2, "{case}: the writer goes on");
        assert_eq!(good.get().unwrap().bytes(), b"after");
        assert_eq!(writer.scanned_readers(), 1, "{case}");
        // Once the faulty reader leaves, nothing is left of it.
        assert!(registry.free(index, word));
        let _ = std::fs::remove_file(&haz);
        drop(good);
    }
}

// ---------- registration ----------

// A writer that closes writes nothing more: its last message is read by a reader it may not
// have taken yet (D-170).
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn the_last_message_of_a_writer_that_closed_is_read_taken_or_not() {
    let dir = TestDir::new("closedlast");
    let mut writer = slot(&dir, 2);
    writer.set(b"last", 0).unwrap();
    let mut reader = Reader::register(dir.path(), "/s", &HASH).unwrap();
    drop(writer);
    assert!(reader.taken());
    assert_eq!(reader.get().unwrap().bytes(), b"last");
}

// The discoverer maps the readers that come (D-170), and the writer's publications only scan
// the table it published: a reader pins only once it is in it.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn the_discoverer_maps_readers_that_come_and_drops_those_that_leave() {
    let dir = TestDir::new("gen");
    let mut writer = slot(&dir, 3);
    writer.set(b"1", 0).unwrap();
    assert_eq!(writer.scanned_readers(), 0);
    let r1 = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    let r2 = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    // Taken before any publication: connect waited for it.
    assert!(r1.taken() && r2.taken());
    assert_eq!(writer.scanned_readers(), 2);
    drop(r1);
    until(|| writer.scanned_readers() == 1);
    // The freed entry is reused by a reader with a new id: it is mapped again.
    let mut r3 = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    assert_eq!(writer.scanned_readers(), 2);
    writer.set(b"4", 0).unwrap();
    let held = r3.get().unwrap();
    for i in 0..50u8 {
        writer.set(&[i], 0).unwrap();
    }
    assert_eq!(held.bytes(), b"4", "the new occupant of the entry is honoured");
    drop(r2);
}

// Until its writer takes it, a reader reads nothing and is not woken by publications; then
// it reads the latest value at once, even of a writer that publishes no more.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn a_reader_reads_once_its_writer_took_it_even_a_writer_that_is_quiet() {
    let dir = TestDir::new("taken");
    let mut writer = slot(&dir, 2);
    writer.set(b"once", 0).unwrap();
    let mut reader = Reader::register(dir.path(), "/s", &HASH).unwrap();
    // Taken by the discoverer of this process, without another publication.
    assert!(reader.wait_taken(std::time::Duration::from_secs(5)));
    assert!(reader.updated());
    assert_eq!(reader.get().unwrap().bytes(), b"once");
}

#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn reader_ids_are_never_reused() {
    let dir = TestDir::new("ids");
    let writer = slot(&dir, 1);
    let paths = Paths::new(dir.path(), "/s").unwrap();
    for id in 1..=5u64 {
        let _reader = Reader::connect(dir.path(), "/s", &HASH).unwrap();
        assert!(paths.hazard(writer.nonce(), id).exists(), "id {id}");
        assert_eq!(dir.files().len(), 3);
    }
    // A failed claim also consumes an id but leaves no file.
    let _keep = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    assert!(matches!(Reader::connect(dir.path(), "/s", &HASH), Err(Error::TooManyReaders)));
    assert_eq!(dir.files().len(), 3);
}

// A reservation refused leaves the file as it was: never a length without memory behind it,
// a SIGBUS for whoever maps it.
#[test]
#[cfg_attr(miri, ignore = "reserves shared memory, which Miri does not emulate")]
fn a_reservation_refused_leaves_the_file_as_it_was() {
    let dir = TestDir::new("reserve");
    let path = dir.path().join("f");
    let file = std::fs::OpenOptions::new().read(true).write(true).create_new(true).open(&path).unwrap();
    std::fs::remove_file(&path).unwrap();
    // More than the file system holds (a tmpfs without a size has no limit to pass), or than a
    // file offset of a 32-bit system can say: refused at once, either way.
    let len = 1u64 << 50;
    let fits = libc::off_t::try_from(len).is_ok();
    if fits && !crate::sys::free_bytes(&file).is_some_and(|free| free > 0 && free < len) {
        return;
    }
    let refused = crate::map::reserve(&file, len).unwrap_err();
    let why = if fits { "no room in shared memory" } else { "segment too large" };
    assert!(refused.to_string().contains(why), "{refused}");
    assert_eq!(file.metadata().unwrap().len(), 0);
    crate::map::reserve(&file, 4096).unwrap();
    assert_eq!(file.metadata().unwrap().len(), 4096);
    assert!(crate::map::reserve(&file, len).is_err());
    assert_eq!(file.metadata().unwrap().len(), 4096, "what it had, kept");
}

#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn registry_claim_and_free_edges() {
    let dir = TestDir::new("claim");
    let path = dir.path().join("r.reg");
    let registry = Registry::create(&path, 2, 77).unwrap();
    assert!(matches!(Registry::create(&path, 2, 77), Err(Error::Io(_))), "never overwrites");
    assert!(matches!(registry.claim(MAX_PID + 1), Err(Error::Corrupt(_))));
    let g0 = registry.generation();
    let (i0, w0) = registry.claim(10).unwrap();
    let (i1, w1) = registry.claim(MAX_PID).unwrap();
    assert_eq!((i0, i1), (0, 1));
    assert_eq!((entry_pid(w0), entry_pid(w1)), (10, MAX_PID));
    assert_ne!(entry_id(w0), entry_id(w1));
    assert!(matches!(registry.claim(10), Err(Error::TooManyReaders)));
    assert_eq!(registry.generation(), g0, "claiming alone is not announced");
    // Freeing with a stale word (entry reclaimed and retaken) does nothing.
    assert!(!registry.free(i0, w1));
    assert!(registry.free(i0, w0));
    assert!(!registry.free(i0, w0), "double free is harmless");
    assert_eq!(registry.generation(), g0 + 1);
    assert_eq!(registry.claim(11).unwrap().0, 0);
    let other = Registry::open(&path, 77).unwrap();
    assert_eq!(other.max_readers(), 2);
    assert_eq!(other.generation(), g0 + 1);
    assert!(matches!(Registry::open(&path, 78), Err(Error::Corrupt(_))));
    std::fs::remove_file(&path).unwrap();
}

// Verifies SR-10.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn a_registry_whose_reader_ids_ran_out_admits_nobody_and_says_so() {
    let dir = TestDir::new("ids");
    let writer = slot(&dir, 2);
    let path = Paths::new(dir.path(), "/s").unwrap().registry(writer.nonce());
    patch(&path, off!(RegHeader, next_id), &MAX_ID.to_le_bytes());
    assert!(matches!(Reader::connect(dir.path(), "/s", &HASH), Err(Error::Corrupt("reader ids exhausted"))));
    // One id short of the end is still one more reader.
    patch(&path, off!(RegHeader, next_id), &(MAX_ID - 1).to_le_bytes());
    assert!(Reader::connect(dir.path(), "/s", &HASH).is_ok());
}

// What the system says no to is an error, not a value: a process that is gone has no pidfd,
// and what is not sealed memory has no seals.
// Verifies SR-6, SR-9.
#[test]
#[cfg_attr(miri, ignore = "calls the system")]
fn the_system_saying_no_is_an_error() {
    assert!(crate::sys::pidfd_open(dead_pid()).is_none());
    let plain = std::fs::File::open("/dev/null").unwrap();
    assert!(crate::sys::seals(&plain, libc::F_GET_SEALS, 0).is_err());
}

// ---------- liveness ----------

// Verifies SR-8.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn dead_reader_is_reclaimed_in_every_state() {
    let dir = TestDir::new("reclaim");
    let mut writer = Writer::create(dir.path(), "/s", &HASH, WriterConfig::new(64, 2).with_buffers(2)).unwrap();
    writer.set(b"one", 0).unwrap();
    let paths = Paths::new(dir.path(), "/s").unwrap();
    let registry = Registry::open(&paths.registry(writer.nonce()), writer.nonce()).unwrap();
    assert_eq!(reclaim_dead_readers(dir.path(), "/s").unwrap(), 0, "nothing to do on an empty table");

    // A live reader pinning the latest buffer.
    let mut live = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    assert_eq!(live.get().unwrap().bytes(), b"one");
    // A reader that died right after claiming (no hazard file, no start time).
    let pid = dead_pid();
    let (index, claiming) = registry.claim(pid).unwrap();
    assert!(matches!(Reader::connect(dir.path(), "/s", &HASH), Err(Error::TooManyReaders)));
    assert_eq!(reclaim_dead_readers(dir.path(), "/s").unwrap(), 1);
    assert_eq!(registry.entry(index).word.load(SeqCst), ENTRY_FREE);
    assert!(!registry.free(index, claiming));
    assert_eq!(reclaim_dead_readers(dir.path(), "/s").unwrap(), 0, "live reader is kept");

    // A reader that died while pinning: forge it from a real one.
    let doomed = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    let mut doomed = std::mem::ManuallyDrop::new(doomed);
    assert_eq!(doomed.get().unwrap().bytes(), b"one");
    let entry = registry.entry(index);
    let word = entry.word.load(SeqCst);
    let forged = entry_word(entry_id(word), pid, ENTRY_ACTIVE);
    entry.word.store(forged, SeqCst);
    // With 2 buffers: one latest after this, the other pinned by both readers.
    writer.set(b"two", 0).unwrap();
    live.release();
    assert!(matches!(writer.set(b"three", 0), Err(Error::NoFreeBuffer)), "the dead pin still blocks");
    assert_eq!(reclaim_dead_readers(dir.path(), "/s").unwrap(), 1);
    // Dropped from the writer's table by the discoverer, within one change (D-170).
    until(|| writer.scanned_readers() == 1);
    assert_eq!(writer.set(b"three", 0).unwrap(), 3);
    assert_eq!(dir.files().len(), 3, "its hazard file is gone: {:?}", dir.files());
    assert_eq!(live.get().unwrap().bytes(), b"three");
    // The entry is usable again.
    let mut again = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    assert_eq!(again.get().unwrap().bytes(), b"three");
}

// Verifies SR-8.
// Found by the stress bench (kill_readers under load): a writer that closes before the daemon
// has seen its readers die takes their places with it, or nobody does.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn a_writer_that_closes_takes_the_places_of_its_dead_readers_with_it() {
    let dir = TestDir::new("closedead");
    let writer = slot(&dir, 2);
    let paths = Paths::new(dir.path(), "/s").unwrap();
    let registry = Registry::open(&paths.registry(writer.nonce()), writer.nonce()).unwrap();
    // A reader killed before anyone took its place back.
    let doomed = std::mem::ManuallyDrop::new(Reader::connect(dir.path(), "/s", &HASH).unwrap());
    let entry = registry.entry(0);
    let word = entry.word.load(SeqCst);
    entry.word.store(entry_word(entry_id(word), dead_pid(), ENTRY_ACTIVE), SeqCst);
    // A live one keeps its file until it goes.
    let live = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    drop(registry);
    drop(writer);
    assert_eq!(dir.files().len(), 1, "only the live reader's file is left: {:?}", dir.files());
    drop(live);
    assert!(dir.files().is_empty(), "nothing is left: {:?}", dir.files());
    let _ = &doomed;
}

// Verifies SR-8.
// A reader that dies after its slot closed (a zombie still looks alive when the writer goes):
// its file is found by the topic, as no slot is left to find it by.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn a_reader_that_dies_after_its_slot_closed_leaves_nothing_behind() {
    let dir = TestDir::new("orphanhaz");
    let name = crate::topic::slot_name("/t", "1-1_1").unwrap();
    let writer = Writer::create(dir.path(), &name, &HASH, WriterConfig::new(64, 2)).unwrap();
    // Alive when the writer goes, then killed: it never drops.
    let late = std::mem::ManuallyDrop::new(Reader::connect(dir.path(), &name, &HASH).unwrap());
    // Another topic's reader of a live slot is not touched.
    let other_name = crate::topic::slot_name("/u", "1-1").unwrap();
    let other = Writer::create(dir.path(), &other_name, &HASH, WriterConfig::new(64, 2)).unwrap();
    let kept = Reader::connect(dir.path(), &other_name, &HASH).unwrap();
    drop(writer);
    assert_eq!(remove_orphan_hazards(dir.path(), "/u").unwrap(), 0, "a live slot keeps its readers");
    assert_eq!(remove_orphan_hazards(dir.path(), "/t").unwrap(), 1);
    assert_eq!(remove_orphan_hazards(dir.path(), "/t").unwrap(), 0, "said once");
    drop(kept);
    drop(other);
    assert!(dir.files().is_empty(), "nothing is left: {:?}", dir.files());
    assert_eq!(remove_orphan_hazards(&dir.path().join("none"), "/t").unwrap(), 0, "no directory, nothing");
    // Files of the topic that are not seats, and a seat of a slot still alive, stay.
    let enc = crate::proc::encode_name(&crate::topic::slot_name("/t", "9-9").unwrap()).unwrap();
    for odd in
        [enc.clone(), format!("{enc}.x"), format!("{enc}.0000000000000001.hx"), format!("{enc}.0000000000000001.h")]
    {
        std::fs::write(dir.path().join(&odd), b"").unwrap();
    }
    let alive = Writer::create(dir.path(), &name, &HASH, WriterConfig::new(64, 2)).unwrap();
    let seated = Reader::connect(dir.path(), &name, &HASH).unwrap();
    assert_eq!(remove_orphan_hazards(dir.path(), "/t").unwrap(), 0, "nothing of that is a lost seat");
    drop(seated);
    drop(alive);
    // A base that is not a directory is said.
    let file = dir.path().join("plain");
    std::fs::write(&file, b"").unwrap();
    assert!(remove_orphan_hazards(&file, "/t").is_err());
    for left in dir.files() {
        std::fs::remove_file(dir.path().join(left)).unwrap();
    }
    let _ = &late;
}

// Verifies SR-7.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn live_pid_with_another_start_time_is_a_dead_reader() {
    let dir = TestDir::new("pidreuse");
    let _writer = slot(&dir, 1);
    let reader = std::mem::ManuallyDrop::new(Reader::connect(dir.path(), "/s", &HASH).unwrap());
    let paths = Paths::new(dir.path(), "/s").unwrap();
    let registry = Registry::open(&paths.registry(_writer.nonce()), _writer.nonce()).unwrap();
    assert_eq!(reclaim_dead_readers(dir.path(), "/s").unwrap(), 0);
    // Same pid, but the process that registered started at another time.
    registry.entry(0).start.fetch_add(1, SeqCst);
    assert_eq!(reclaim_dead_readers(dir.path(), "/s").unwrap(), 1);
    assert!(Reader::connect(dir.path(), "/s", &HASH).is_ok());
    let _ = &reader;
}

// Verifies SR-8.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn reader_dropped_after_being_reclaimed_does_not_free_its_successor() {
    let dir = TestDir::new("succ");
    let mut writer = slot(&dir, 1);
    let old = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    let paths = Paths::new(dir.path(), "/s").unwrap();
    let registry = Registry::open(&paths.registry(writer.nonce()), writer.nonce()).unwrap();
    // Wrongly reclaimed (as if judged dead), then the entry is taken by another.
    registry.entry(0).start.fetch_add(1, SeqCst);
    assert_eq!(reclaim_dead_readers(dir.path(), "/s").unwrap(), 1);
    let mut successor = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    drop(old);
    assert_ne!(registry.entry(0).word.load(SeqCst), ENTRY_FREE, "successor keeps its entry");
    writer.set(b"v", 0).unwrap();
    assert_eq!(writer.scanned_readers(), 1);
    let held = successor.get().unwrap();
    for i in 0..10u8 {
        writer.set(&[i], 0).unwrap();
    }
    assert_eq!(held.bytes(), b"v");
}

// Verifies SR-17.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn stale_writer_is_replaced_and_its_drop_spares_the_new_slot() {
    // It damages the segment from outside: files, as where memory cannot be sealed (D-113).
    crate::sealed::files_in_this_thread();
    let dir = TestDir::new("stale");
    let mut old = slot(&dir, 1);
    old.set(b"old", 0).unwrap();
    let mut old_reader = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    assert!(!remove_stale(dir.path(), "/s").unwrap(), "live writer is not stale");
    assert!(matches!(Writer::create(dir.path(), "/s", &HASH, WriterConfig::new(64, 1)), Err(Error::AlreadyExists)));
    // Make the owner look dead: same pid, another start time.
    let start = crate::proc::start_time(crate::proc::own_pid()).unwrap();
    patch(&dir.data("/s"), off!(DataHeader, writer_start), &(start + 1).to_le_bytes());
    assert!(old_reader.writer_alive(), "identity read at connect is not affected");
    let mut new = Writer::create(dir.path(), "/s", &HASH, WriterConfig::new(64, 1)).unwrap();
    new.set(b"new", 0).unwrap();
    assert_eq!(dir.files().len(), 2, "old files were removed: {:?}", dir.files());
    // The old reader still reads its orphaned segment.
    assert_eq!(old_reader.get().unwrap().bytes(), b"old");
    drop(old);
    drop(old_reader);
    assert_eq!(dir.files().len(), 2, "dropping the old writer did not unlink the new slot");
    let mut reader = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    assert_eq!(reader.get().unwrap().bytes(), b"new");
    assert!(reader.writer_alive());
}

// D-195: a writer killed as it closed, after its data went and before its registry and its
// history did, leaves them: taken away once its history says its writer is gone, never while
// it runs (a writer being made has no data yet either).
// Verifies SR-17.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn what_a_writer_killed_as_it_closed_left_is_taken_away() {
    crate::sealed::files_in_this_thread();
    let dir = TestDir::new("killed-closing");
    let writer = slot(&dir, 1);
    let history_path = crate::history::history_path(dir.path(), "/s").unwrap();
    let history = crate::history::HistoryWriter::create(&history_path, 64, 4).unwrap();
    // Killed: nothing of its drops runs; its data was gone already.
    std::mem::forget(writer);
    std::mem::forget(history);
    std::fs::remove_file(dir.data("/s")).unwrap();
    let left = dir.files();
    assert_eq!(left.len(), 2, "its registry and its history: {left:?}");
    assert!(!remove_stale(dir.path(), "/s").unwrap(), "its writer runs: being made, perhaps");
    assert_eq!(dir.files(), left);
    // Its history names a process that no longer runs: same pid, another start (offset 24).
    let start = crate::proc::start_time(crate::proc::own_pid()).unwrap();
    patch(&history_path, 24, &(start + 1).to_le_bytes());
    assert!(remove_stale(dir.path(), "/s").unwrap());
    assert!(dir.files().is_empty(), "{:?}", dir.files());
    // Nothing at all: nothing to do.
    assert!(!remove_stale(dir.path(), "/s").unwrap());
}

// D-195: the data goes last, so a writer killed while it closes leaves a closed slot, which is
// stale whole: closed by hand, the registry already gone, everything goes.
// Verifies SR-17.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn a_slot_closed_but_left_is_taken_away_whole() {
    crate::sealed::files_in_this_thread();
    let dir = TestDir::new("closed-left");
    let writer = slot(&dir, 1);
    std::mem::forget(writer);
    patch(&dir.data("/s"), off!(DataHeader, closed), &1u32.to_le_bytes());
    for name in dir.files().iter().filter(|n| n.ends_with(".reg")) {
        std::fs::remove_file(dir.path().join(name)).unwrap();
    }
    assert!(remove_stale(dir.path(), "/s").unwrap());
    assert!(dir.files().is_empty(), "{:?}", dir.files());
}

// Verifies SR-17.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn garbage_data_file_counts_as_stale() {
    let dir = TestDir::new("garbage");
    for contents in [&b""[..], &b"short"[..], &[0u8; 1000][..]] {
        std::fs::write(dir.data("/s"), contents).unwrap();
        std::fs::write(dir.path().join("%2Fs.0000000000000001.h3"), b"x").unwrap();
        std::fs::write(dir.path().join("%2Fs%2Fother.data"), b"keep").unwrap();
        assert!(remove_stale(dir.path(), "/s").unwrap());
        assert_eq!(dir.files(), ["%2Fs%2Fother.data"], "only the slot's own files go");
        std::fs::write(dir.data("/s"), contents).unwrap();
        let mut writer = slot(&dir, 1);
        writer.set(b"ok", 0).unwrap();
        drop(writer);
        std::fs::remove_file(dir.path().join("%2Fs%2Fother.data")).unwrap();
    }
}

// What is not a slot of a dead writer is not removed, and an error is said, not taken for
// "nothing there"; leftovers that point nowhere go.
// Verifies SR-17.
#[test]
#[cfg_attr(miri, ignore = "opens files and links, which Miri does not emulate")]
fn leftovers_are_told_apart_from_what_cannot_be_looked_at() {
    use std::os::unix::fs::PermissionsExt;
    let dir = TestDir::new("leftovers");
    let data = dir.data("/s");
    // A file that cannot be opened: an error, and it stays.
    std::fs::write(&data, [0u8; 8]).unwrap();
    std::fs::set_permissions(&data, std::fs::Permissions::from_mode(0o000)).unwrap();
    let as_root = std::fs::File::open(&data).is_ok();
    if !as_root {
        assert!(matches!(remove_stale(dir.path(), "/s"), Err(Error::Io(_))));
        assert!(data.exists());
    }
    std::fs::remove_file(&data).unwrap();
    // A link to the memory of a process that runs but that this user cannot open (pid 1):
    // not a dead writer, an error.
    std::os::unix::fs::symlink("/proc/1/fd/0", &data).unwrap();
    if !as_root {
        assert!(matches!(remove_stale(dir.path(), "/s"), Err(Error::Io(_))));
    }
    std::fs::remove_file(&data).unwrap();
    // A link that leads nowhere and names no process: leftovers.
    std::os::unix::fs::symlink("/nonexistent/crom/memory", &data).unwrap();
    assert!(remove_stale(dir.path(), "/s").unwrap());
    // A link to a dead process whose lifeline is garbage: leftovers, the garbage left alone.
    let dead = dead_pid();
    std::os::unix::fs::symlink(format!("/proc/{dead}/fd/3"), &data).unwrap();
    std::fs::create_dir_all(dir.path().join("lifelines")).unwrap();
    let garbage = dir.path().join(format!("lifelines/{dead}-1"));
    std::fs::write(&garbage, b"not a lifeline").unwrap();
    assert!(remove_stale(dir.path(), "/s").unwrap());
    assert!(!data.exists());
    std::fs::remove_dir_all(dir.path().join("lifelines")).unwrap();
    // An epoch that cannot be opened does not stop the leftovers from going.
    let _ = std::fs::remove_file(dir.path().join(crate::names::EPOCH));
    std::fs::create_dir(dir.path().join(crate::names::EPOCH)).unwrap();
    std::fs::write(&data, b"short").unwrap();
    assert!(remove_stale(dir.path(), "/s").unwrap());
    std::fs::remove_dir(dir.path().join(crate::names::EPOCH)).unwrap();
}

// A writer that keeps a history takes the place of the leftovers of a dead one.
// Verifies SR-17.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn a_writer_with_history_replaces_what_a_dead_one_left() {
    let dir = TestDir::new("histleft");
    std::fs::write(dir.data("/s"), b"short").unwrap();
    let (mut writer, history) =
        Writer::create_with_history(dir.path(), "/s", &HASH, WriterConfig::new(64, 1), 4).unwrap();
    writer.set(b"ok", 0).unwrap();
    history.push(b"ok", 1, 0).unwrap();
    drop((writer, history));
}

#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn closed_flag_alone_marks_the_writer_dead() {
    // It damages the segment from outside: files, as where memory cannot be sealed (D-113).
    crate::sealed::files_in_this_thread();
    let dir = TestDir::new("closed");
    let writer = slot(&dir, 1);
    let reader = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    assert!(reader.writer_alive());
    patch(&dir.data("/s"), off!(DataHeader, closed), &1u32.to_le_bytes());
    assert!(!reader.writer_alive());
    assert!(remove_stale(dir.path(), "/s").unwrap());
    drop(writer);
    drop(reader);
}

// ---------- mappings and small accessors ----------

#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn mapping_rejects_what_the_kernel_would() {
    use crate::map::Map;
    let dir = TestDir::new("map");
    let path = dir.path().join("file");
    std::fs::write(&path, [1u8, 2, 3, 4]).unwrap();
    let file = std::fs::File::open(&path).unwrap();
    // An empty mapping is refused before reaching mmap.
    let err = Map::new(&file, 0, false).err().expect("empty mapping");
    assert_eq!(err.kind(), std::io::ErrorKind::InvalidInput);
    // A read-only descriptor cannot back a shared writable mapping.
    let err = Map::new(&file, 4, true).err().expect("writable mapping of a read-only file");
    assert_eq!(err.raw_os_error(), Some(libc::EACCES));
    // A write-only descriptor cannot be mapped at all.
    let write_only = std::fs::OpenOptions::new().write(true).open(&path).unwrap();
    assert!(Map::new(&write_only, 4, false).is_err());
    // The plain case works and sees the file contents.
    let map = Map::new(&file, 4, false).unwrap();
    assert_eq!(map.len(), 4);
    assert_eq!(map.bytes(0, 4), [1, 2, 3, 4]);
    let mut text = [0u8; 3];
    map.get_text(1, &mut text);
    assert_eq!(text, [2, 3, 4]);
    // Asking for what is outside the mapping, or misaligned, stops: it is never read.
    for outside in [
        std::panic::catch_unwind(|| map.bytes(1, 4).len()),
        std::panic::catch_unwind(|| map.bytes(usize::MAX, 2).len()),
        std::panic::catch_unwind(|| map.word32(4).load(std::sync::atomic::Ordering::SeqCst) as usize),
        std::panic::catch_unwind(|| map.word32(1).load(std::sync::atomic::Ordering::SeqCst) as usize),
    ] {
        assert!(outside.is_err());
    }
    drop(map);
    std::fs::remove_file(path).unwrap();
}

#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn debug_output_and_accessors() {
    let dir = TestDir::new("debug");
    let mut writer = slot(&dir, 1);
    let mut reader = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    assert_eq!(reader.capacity(), writer.capacity());
    let loan = writer.loan(3).unwrap();
    let idx = loan.buffer_index();
    assert!(idx < writer_buffers(&dir));
    loan.commit(0);
    assert_eq!(reader.get().unwrap().seq(), 1);
    assert_eq!(reader.pinned_buffer(), Some(idx));
    let text = format!("{writer:?} {reader:?}");
    for needle in ["Writer", "Reader", "%2Fs.data", "seq: 1", "last_seq: 1", "capacity"] {
        assert!(text.contains(needle), "{needle:?} missing in {text}");
    }
}

/// Number of buffers of slot "/s", read from its header.
fn writer_buffers(dir: &TestDir) -> u32 {
    let bytes = std::fs::read(dir.data("/s")).unwrap();
    u32::from_le_bytes(bytes[off!(DataHeader, n_buffers)..][..4].try_into().unwrap())
}

#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn failed_hazard_creation_gives_the_registry_entry_back() {
    let dir = TestDir::new("hazfail");
    let mut writer = slot(&dir, 1);
    let paths = Paths::new(dir.path(), "/s").unwrap();
    // Squat on the file name the first reader (id 1) is going to use.
    let squatted = paths.hazard(writer.nonce(), 1);
    std::fs::write(&squatted, b"in the way").unwrap();
    let err = Reader::connect(dir.path(), "/s", &HASH).unwrap_err();
    assert!(matches!(&err, Error::Io(e) if e.kind() == std::io::ErrorKind::AlreadyExists), "{err}");
    assert!(squatted.exists(), "a file it did not create is not its to remove");
    // The only entry is free again: the next reader (id 2) fits and works.
    writer.set(b"ok", 0).unwrap();
    assert_eq!(writer.scanned_readers(), 0);
    let mut reader = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    assert_eq!(reader.get().unwrap().bytes(), b"ok");
    drop(reader);
    std::fs::remove_file(squatted).unwrap();
}

// Verifies SR-10.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn reclaim_refuses_a_damaged_data_file() {
    let dir = TestDir::new("reclaimbad");
    std::fs::write(dir.data("/s"), b"short").unwrap();
    assert!(matches!(reclaim_dead_readers(dir.path(), "/s"), Err(Error::Truncated)));
    std::fs::write(dir.data("/s"), vec![0u8; HEADER_SIZE]).unwrap();
    assert!(matches!(reclaim_dead_readers(dir.path(), "/s"), Err(Error::BadMagic)));
    std::fs::remove_file(dir.data("/s")).unwrap();
    assert!(matches!(reclaim_dead_readers(dir.path(), "/s"), Err(Error::NotFound)));
}

// ---------- blocking wait: white-box ----------

#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn notify_counter_moves_once_per_publication_and_on_close() {
    // It damages the segment from outside: files, as where memory cannot be sealed (D-113).
    crate::sealed::files_in_this_thread();
    let dir = TestDir::new("notify");
    let mut writer = slot(&dir, 1);
    let notify = |dir: &TestDir| {
        let bytes = std::fs::read(dir.data("/s")).unwrap();
        u32::from_le_bytes(bytes[off!(DataHeader, notify)..][..4].try_into().unwrap())
    };
    assert_eq!(notify(&dir), 0);
    for expected in 1..=5u32 {
        writer.set(b"x", 0).unwrap();
        assert_eq!(notify(&dir), expected);
    }
    // A cancelled loan publishes nothing and notifies nobody.
    let _ = writer.loan(1).unwrap();
    assert_eq!(notify(&dir), 5);
    assert!(writer.loan(1 << 20).is_err());
    assert_eq!(notify(&dir), 5);
    // The close is announced through the same word; keep a copy of the file to see it.
    let copy = dir.path().join("copy");
    std::fs::hard_link(dir.data("/s"), &copy).unwrap();
    drop(writer);
    let bytes = std::fs::read(&copy).unwrap();
    assert_eq!(u32::from_le_bytes(bytes[off!(DataHeader, notify)..][..4].try_into().unwrap()), 6);
    assert_eq!(u32::from_le_bytes(bytes[off!(DataHeader, closed)..][..4].try_into().unwrap()), 1);
    std::fs::remove_file(copy).unwrap();
}

// Verifies SR-16.
#[test]
fn wait_handshake_steps() {
    use crate::protocol::{finish_wait, notify_publish, prepare_wait, AtomicU32 as Word};
    let (waiting, notify) = (Word::new(0), Word::new(41));
    // Something pending: no sleep, and the announcement is withdrawn.
    assert_eq!(prepare_wait(&waiting, &notify, || true), None);
    assert_eq!(waiting.load(SeqCst), 0);
    // Nothing pending: announced, and the value to sleep on is the current one.
    assert_eq!(prepare_wait(&waiting, &notify, || false), Some(41));
    assert_eq!(waiting.load(SeqCst), 1);
    // The check runs after the announcement is visible.
    let seen = std::cell::Cell::new(u32::MAX);
    finish_wait(&waiting);
    prepare_wait(&waiting, &notify, || {
        seen.set(waiting.load(SeqCst));
        true
    });
    assert_eq!(seen.get(), 1);
    // Writer side: always bumps; reports sleepers among the flags it is given.
    let others = [Word::new(0), Word::new(0)];
    assert!(!notify_publish(&notify, others.iter()));
    assert_eq!(notify.load(SeqCst), 42);
    others[1].store(1, SeqCst);
    assert!(notify_publish(&notify, others.iter()));
    assert!(!notify_publish(&notify, std::iter::empty()));
    assert_eq!(notify.load(SeqCst), 44);
    // The counter wraps instead of sticking.
    notify.store(u32::MAX, SeqCst);
    notify_publish(&notify, std::iter::empty());
    assert_eq!(notify.load(SeqCst), 0);
}

#[test]
fn futex_wait_returns_for_every_benign_reason() {
    use crate::futex;
    use std::time::{Duration, Instant};
    let word = AtomicU32::new(7);
    // Word already different: no sleep at all.
    let start = Instant::now();
    futex::wait(&word, 8, Duration::from_secs(60)).unwrap();
    assert!(start.elapsed() < Duration::from_secs(5));
    // Timeout, including one far beyond what a timespec holds everywhere.
    let start = Instant::now();
    futex::wait(&word, 7, Duration::from_millis(30)).unwrap();
    assert!(start.elapsed() >= Duration::from_millis(30));
    futex::wait(&word, 7, Duration::ZERO).unwrap();
    // Nobody asleep: a wake reaches no one.
    assert_eq!(futex::wake_all(&word), 0);
    // A sleeper is woken long before its (clamped, huge) timeout.
    let word = std::sync::Arc::new(AtomicU32::new(0));
    let sleeper = {
        let word = std::sync::Arc::clone(&word);
        std::thread::spawn(move || {
            while word.load(SeqCst) == 0 {
                futex::wait(&word, 0, Duration::MAX).unwrap();
            }
        })
    };
    let start = Instant::now();
    word.store(1, SeqCst);
    while !sleeper.is_finished() {
        futex::wake_all(&word);
        assert!(start.elapsed() < Duration::from_secs(30), "sleeper never woke");
        std::thread::yield_now();
    }
    sleeper.join().unwrap();
}

// Verifies SR-7.
#[test]
#[cfg_attr(miri, ignore = "starts a process, which Miri cannot")]
fn a_process_reads_its_own_start_as_the_others_do() {
    // Through the file of its main thread: the value the others read in /proc/<pid>/stat.
    // What the others read is asked to another process (cat, of the system): an emulator
    // answers that path itself when the process reads it about itself (qemu-user, seconds off).
    let own = crate::proc::own_pid();
    let theirs = std::process::Command::new("cat")
        .arg(format!("/proc/{own}/stat"))
        .output()
        .ok()
        .and_then(|out| crate::proc::parse_stat(&String::from_utf8_lossy(&out.stdout)));
    assert_eq!(crate::proc::start_time(own), theirs);
    assert!(theirs.is_some());
}

#[test]
fn the_writers_of_many_topics_come_from_one_reading_and_match_those_of_each() {
    let dir = TestDir::new("writers-of");
    // Slot files as writers leave them: odd names, two writers, a temporary, a stranger.
    let topics = ["/a", "/a/b", "/odd name%#x", "/ñ", "/none"];
    let made = [("/a", "w1"), ("/a", "w2"), ("/a/b", "w1"), ("/ñ", "z9")];
    for (topic, writer) in made {
        std::fs::write(dir.data(&crate::slot_name(topic, writer).unwrap()), b"").unwrap();
    }
    std::fs::write(dir.path().join("stranger.data"), b"").unwrap();
    std::fs::write(dir.path().join(format!("{}.0000000000000001.tmp", encode_name("/a#w3").unwrap())), b"").unwrap();
    let valid: Vec<&str> = topics.iter().copied().filter(|t| !t.contains('#')).collect();
    let all = crate::writers_of(dir.path(), valid.iter().copied()).unwrap();
    for topic in &valid {
        let one = crate::writers(dir.path(), topic).unwrap();
        assert_eq!(all.get(*topic).cloned().unwrap_or_default(), one, "{topic}");
    }
    assert_eq!(all["/a"], ["w1", "w2"]);
    assert!(!all.contains_key("/none"), "a topic without slots is absent");
    assert!(!all.contains_key("/a/b") || all["/a/b"] == ["w1"], "a topic that begins as another is its own");
    // A topic with the separator is refused, as by `writers`; no topics, nothing; no directory, nothing.
    assert!(crate::writers_of(dir.path(), ["/odd name%#x"]).is_err());
    assert!(crate::writers_of(dir.path(), std::iter::empty()).unwrap().is_empty());
    assert!(crate::writers_of(&dir.path().join("missing"), ["/a"]).unwrap().is_empty());
    for name in dir.files() {
        std::fs::remove_file(dir.path().join(name)).unwrap();
    }
}

#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn the_bell_of_the_daemon_and_a_stop_wake_at_once_and_only_then() {
    use std::time::{Duration, Instant};
    let dir = TestDir::new("bell");
    let bell = std::sync::Arc::new(crate::Epoch::open(dir.path()).unwrap());
    let stop = std::sync::Arc::new(crate::Stop::new());
    // Nothing rings: it sleeps its time, and says it did not ring.
    let seen = bell.daemon_bell();
    let started = Instant::now();
    assert!(!bell.wait_daemon(seen, Some(&stop), Duration::from_millis(80)));
    assert!(started.elapsed() >= Duration::from_millis(80));
    // A ring from another thread wakes it long before its time.
    let (b, s) = (bell.clone(), stop.clone());
    let waiter = std::thread::spawn(move || {
        let seen = b.daemon_bell();
        let started = Instant::now();
        let rang = b.wait_daemon(seen, Some(&s), Duration::from_secs(30));
        (rang, started.elapsed())
    });
    std::thread::sleep(Duration::from_millis(50));
    bell.ring_daemon();
    let (rang, took) = waiter.join().unwrap();
    assert!(rang && took < Duration::from_secs(5), "{took:?}");
    // The counter of the slots is another word: ringing the daemon does not move it.
    let before = bell.value();
    bell.ring_daemon();
    assert_eq!(bell.value(), before, "the readers are not woken by the daemon's bell");
    // A stop wakes it too, and it says no ring.
    let (b, s) = (bell.clone(), stop.clone());
    let waiter = std::thread::spawn(move || b.wait_daemon(b.daemon_bell(), Some(&s), Duration::from_secs(30)));
    std::thread::sleep(Duration::from_millis(50));
    let started = Instant::now();
    stop.stop();
    assert!(!waiter.join().unwrap());
    assert!(started.elapsed() < Duration::from_secs(5));
    assert!(stop.stopped());
    // Once stopped, it does not sleep at all.
    let started = Instant::now();
    assert!(!bell.wait_daemon(bell.daemon_bell(), Some(&stop), Duration::from_secs(30)));
    assert!(started.elapsed() < Duration::from_secs(1));
}

#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn a_stop_ends_a_wait_for_data_that_never_comes() {
    use std::time::{Duration, Instant};
    let dir = TestDir::new("stop-wait");
    let writer = slot(&dir, 4);
    let reader = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    let stop = std::sync::Arc::new(crate::Stop::new());
    let s = stop.clone();
    let path = dir.path().to_path_buf();
    let waiter = std::thread::spawn(move || {
        let reader = Reader::connect(&path, "/s", &HASH).unwrap();
        let started = Instant::now();
        let got = Reader::wait_any_or(&[&reader], None, Some(&s), &[], Duration::from_secs(60)).unwrap();
        (got, started.elapsed())
    });
    std::thread::sleep(Duration::from_millis(50));
    stop.stop();
    let (got, took) = waiter.join().unwrap();
    assert!(!got, "nothing new: stopped");
    assert!(took < Duration::from_secs(5), "{took:?}");
    // Stopped already: no wait at all; data is still said when there is some.
    assert!(!Reader::wait_any_or(&[&reader], None, Some(&stop), &[], Duration::from_secs(60)).unwrap());
    drop(reader);
    drop(writer);
}

#[test]
fn a_shutdown_request_wakes_whoever_waits_for_it() {
    use std::time::{Duration, Instant};
    crate::shutdown::clear();
    let started = Instant::now();
    assert!(!crate::shutdown::wait(Duration::from_millis(60)));
    assert!(started.elapsed() >= Duration::from_millis(60));
    let waiter = std::thread::spawn(|| {
        let started = Instant::now();
        (crate::shutdown::wait(Duration::from_secs(30)), started.elapsed())
    });
    std::thread::sleep(Duration::from_millis(50));
    crate::shutdown::request();
    let (asked, took) = waiter.join().unwrap();
    assert!(asked && took < Duration::from_secs(5), "{took:?}");
    crate::shutdown::clear();
}

#[test]
fn a_relay_says_the_period_passed_and_later_ones_too() {
    let relay = crate::Relay::new();
    assert!(!relay.passed(0));
    assert!(!relay.wait(5, std::time::Duration::from_millis(5)));
    relay.pass(5);
    assert!(relay.passed(5));
    assert!(relay.passed(4));
    assert!(!relay.passed(6));
    // Around the wrap of the word, and the period that maps to 0.
    relay.pass(u64::from(u32::MAX));
    assert!(relay.passed(u64::from(u32::MAX)));
    assert!(relay.passed(u64::from(u32::MAX) - 3));
    relay.pass(u64::from(u32::MAX) + 2);
    assert!(relay.passed(u64::from(u32::MAX)));
    assert!(!relay.passed(u64::from(u32::MAX) + 3));
}

#[test]
fn a_relay_wakes_who_waits_at_once() {
    let relay = std::sync::Arc::new(crate::Relay::new());
    let other = relay.clone();
    // When it woke, measured where it woke: a thread that starts late changes nothing.
    let waiter = std::thread::spawn(move || {
        let got = other.wait(7, std::time::Duration::from_secs(5));
        (got, std::time::Instant::now())
    });
    std::thread::sleep(std::time::Duration::from_millis(20));
    // An earlier period does not wake it for good.
    relay.pass(6);
    std::thread::sleep(std::time::Duration::from_millis(20));
    let passed = std::time::Instant::now();
    relay.pass(7);
    let (got, woke) = waiter.join().unwrap();
    assert!(got);
    assert!(woke >= passed, "it woke before its period passed");
    assert!(woke - passed < std::time::Duration::from_secs(1), "{:?}", woke - passed);
}

// ---------- integrity (D-110) ----------

// Verifies SR-12.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn a_signed_sample_carries_its_check_and_a_byte_changed_in_the_file_shows() {
    // It damages the segment from outside: files, as where memory cannot be sealed (D-113).
    crate::sealed::files_in_this_thread();
    use crate::integrity::{topic_id, Check, Verdict};
    let dir = TestDir::new("check");
    let mut w = slot(&dir, 2);
    let mut r = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    let topic = topic_id("/s", &HASH);
    let bytes: Vec<u8> = (0..48).collect();
    let seq = w.set_checked(&bytes, 77, |seq| Check::of(topic, seq, 77, &bytes)).unwrap();
    assert_eq!(seq, 1);
    let s = r.try_get().unwrap().unwrap();
    assert_eq!(s.check().verify(topic, s.seq(), s.stamp(), s.bytes()), Verdict::Good);
    // `current` gives the same check as `get`.
    let c = r.current().unwrap();
    assert_eq!(c.check(), Check::of(topic, 1, 77, &bytes));
    // One byte changed in shared memory by another process of the user, as a faulty one would.
    let at = Geometry::new(64, 4).unwrap().payload_offset(r.pinned_buffer().unwrap()) + 10;
    patch(&dir.data("/s"), at, &[0xFF]);
    let s = r.current().unwrap();
    assert_eq!(s.check().verify(topic, s.seq(), s.stamp(), s.bytes()), Verdict::Wrong);
    // What a writer that adds no check publishes has no check.
    w.set(&bytes, 78).unwrap();
    let s = r.try_get().unwrap().unwrap();
    assert_eq!(s.check().verify(topic, s.seq(), s.stamp(), s.bytes()), Verdict::Unchecked);
    // The loan gives the number its commit gives.
    let loan = w.loan(3).unwrap();
    assert_eq!(loan.seq(), 3);
    assert_eq!(loan.commit_checked(5, Check::with_crc(9)), 3);
    assert_eq!(r.try_get().unwrap().unwrap().check(), Check::with_crc(9));
    // The count of refused samples is there for the tools.
    r.note_rejected();
    r.note_rejected();
    let info = crate::inspect(dir.path(), "/s").unwrap();
    assert_eq!(info.readers.iter().map(|x| x.rejected).collect::<Vec<_>>(), vec![2]);
    drop(r);
    drop(w);
}

// Verifies SR-12.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn a_history_keeps_the_check_of_each_message() {
    use crate::integrity::{topic_id, Check, Verdict};
    let dir = TestDir::new("hcheck");
    let (mut w, history) = Writer::create_with_history(dir.path(), "/h", &HASH, WriterConfig::new(64, 2), 8).unwrap();
    let topic = topic_id("/h", &HASH);
    for n in 0..5u8 {
        let bytes = vec![n; usize::from(n) + 1];
        let stamp = i64::from(n) * 10;
        let check = Check::of(topic, u64::from(n) + 1, stamp, &bytes);
        let seq = w.set_checked(&bytes, stamp, |_| check).unwrap();
        // One message without a check, among the others.
        let kept = if n == 3 { Check::NONE } else { check };
        history.push_checked(&bytes, seq, stamp, kept, crate::history::Written::default()).unwrap();
    }
    let mut reader = crate::HistoryReader::open(history.path(), true).unwrap().unwrap();
    let mut verdicts = Vec::new();
    reader.read(|p| verdicts.push(p.check.verify(topic, p.seq, p.stamp, p.bytes)));
    use Verdict::{Good, Unchecked};
    assert_eq!(verdicts, vec![Good, Good, Good, Unchecked, Good]);
    drop(reader);
    drop(history);
    drop(w);
}

// ---------- sealed memory (D-113) ----------

// Verifies SR-9.
#[test]
#[cfg_attr(miri, ignore = "calls memfd_create, which Miri does not emulate")]
fn a_sealed_slot_cannot_be_written_from_outside_and_its_readers_keep_reading() {
    if !crate::sealed::on() {
        eprintln!("this system cannot seal memory: not tried");
        return;
    }
    let dir = TestDir::new("sealed");
    let mut w = slot(&dir, 2);
    let mut r = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    w.set(b"good", 1).unwrap();
    // Another process of the user, by the name: no write, no writable mapping, no truncation.
    let path = dir.data("/s");
    assert!(std::fs::symlink_metadata(&path).unwrap().file_type().is_symlink(), "a link to sealed memory");
    let mut rw = std::fs::OpenOptions::new().read(true).write(true).open(&path).unwrap();
    assert_eq!(rw.write_all(b"bad!").unwrap_err().raw_os_error(), Some(libc::EPERM));
    assert!(crate::map::Map::new(&rw, 4096, true).is_err(), "a writable mapping");
    assert!(rw.set_len(1).is_err(), "truncated");
    drop(rw);
    assert_eq!(r.try_get().unwrap().unwrap().bytes(), b"good");
    // A link put in its place, to a file anybody could write: refused, said as corruption.
    let fake = dir.path().join("fake");
    std::fs::write(&fake, std::fs::read(&path).unwrap()).unwrap();
    std::fs::remove_file(&path).unwrap();
    std::os::unix::fs::symlink(&fake, &path).unwrap();
    assert!(matches!(Reader::connect(dir.path(), "/s", &HASH), Err(Error::Corrupt(_))));
    std::fs::remove_file(&path).unwrap();
    std::fs::remove_file(&fake).unwrap();
    // Put back as it was, for the writer to remove on drop.
    crate::sealed::publish(w.memory().unwrap(), &path).unwrap();
    drop(r);
    drop(w);
}

// Verifies SR-17.
#[test]
fn a_link_that_cannot_be_opened_is_of_a_gone_writer_only_if_its_process_no_longer_runs() {
    use crate::writer::writer_gone;
    use std::io::ErrorKind::{NotFound, Other, PermissionDenied};
    let runs = |pid: u32| pid == 7;
    assert!(writer_gone(NotFound, None, runs));
    assert!(writer_gone(NotFound, Some(7), runs));
    // While a process is torn down the kernel says "permission denied" (seen under load).
    assert!(writer_gone(PermissionDenied, Some(8), runs));
    assert!(!writer_gone(PermissionDenied, Some(7), runs), "a process that runs is not gone");
    assert!(!writer_gone(PermissionDenied, None, runs), "a link that names no process says nothing");
    assert!(!writer_gone(Other, Some(8), runs), "any other error is an error");
}

// Verifies SR-17.
#[test]
#[cfg_attr(miri, ignore = "calls memfd_create, which Miri does not emulate")]
fn a_dead_sealed_writer_leaves_a_link_that_is_cleaned_and_replaced() {
    if !crate::sealed::on() {
        return;
    }
    let dir = TestDir::new("sealed-dead");
    // What a writer killed leaves: a link to the descriptor of a process that is gone.
    let path = dir.data("/s");
    std::os::unix::fs::symlink(format!("/proc/{}/fd/3", dead_pid()), &path).unwrap();
    assert!(crate::sealed::dangling(&path));
    assert!(matches!(Reader::connect(dir.path(), "/s", &HASH), Err(Error::NotFound)));
    assert!(remove_stale(dir.path(), "/s").unwrap(), "a dead writer is cleaned");
    assert!(std::fs::symlink_metadata(&path).is_err());
    // Killed as it closed: only the link of its history is left (D-195), of a dead process.
    let history = crate::history::history_path(dir.path(), "/s").unwrap();
    std::os::unix::fs::symlink(format!("/proc/{}/fd/4", dead_pid()), &history).unwrap();
    assert!(remove_stale(dir.path(), "/s").unwrap(), "a history left by the dead is cleaned");
    assert!(std::fs::symlink_metadata(&history).is_err());
    // And a new writer takes the name, with the link there or not.
    std::os::unix::fs::symlink(format!("/proc/{}/fd/3", dead_pid()), &path).unwrap();
    let mut w = slot(&dir, 1);
    w.set(b"new", 1).unwrap();
    let mut r = Reader::connect(dir.path(), "/s", &HASH).unwrap();
    assert_eq!(r.try_get().unwrap().unwrap().bytes(), b"new");
    drop(r);
    drop(w);
}

// ---------- formats (D-114) ----------

// Verifies SR-11.
#[test]
fn the_format_of_the_store_follows_the_formats_of_its_segments() {
    // A segment whose format changes changes this list: raise STORE_FORMAT, and say what
    // changed in docs/formats.md (a domain is of one format; another does not join it).
    let now = crate::formats();
    let at_format_13 = [
        ("slot", 10),
        ("history", 4),
        ("status", 8),
        ("control", 2),
        ("mailbox", 1),
        ("trace", 1),
        ("blackbox", 1),
        ("clock", 1),
        ("lifeline", 1),
        ("faults", 1),
        ("boxring", 1),
        ("service", 3),
    ];
    assert_eq!(
        (crate::STORE_FORMAT, now),
        (13, at_format_13),
        "a format of the store changed: raise STORE_FORMAT and write it in docs/formats.md"
    );
}

// D-142: whoever is still in a domain that was removed does not make it again.
#[test]
#[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
fn the_files_of_a_removed_domain_are_not_made_again() {
    let dir = TestDir::new("removed");
    let base = dir.path().join("gone");
    let not_found =
        |r: crate::Result<()>| matches!(r, Err(crate::Error::Io(e)) if e.kind() == std::io::ErrorKind::NotFound);
    assert!(not_found(crate::Epoch::open(&base).map(drop)));
    assert!(not_found(crate::blackbox::BoxRing::open(&base, 0).map(drop)));
    assert!(not_found(crate::ClockReader::open(&base).map(drop)));
    assert!(not_found(crate::faults::write(&base, "x")));
    assert!(not_found(crate::faults::read(&base).map(drop)));
    assert!(not_found(crate::control::Control::create(&base.join("control"), "n").map(drop)));
    assert!(not_found(crate::StatusWriter::create(&base.join("status"), "n").map(drop)));
    assert!(not_found(crate::TraceWriter::create(&base.join("trace"), "n", 8).map(drop)));
    assert!(!base.exists(), "nothing of it made again");
    // A domain that is there: its files, and the directories of its pages, are made.
    std::fs::create_dir_all(&base).unwrap();
    let made = crate::Epoch::open(&base).unwrap();
    let again = crate::Epoch::open(&base).unwrap();
    let before = made.value();
    again.bump();
    assert_eq!(made.value(), before.wrapping_add(1), "the same counter as everyone's");
    crate::files::subdir(&base.join("pages")).unwrap();
    crate::files::subdir(&base.join("pages")).unwrap();
    assert!(base.join("pages").is_dir());
    // A file where the directory goes is not taken for it.
    std::fs::write(base.join("plain"), "x").unwrap();
    assert!(crate::files::subdir(&base.join("plain")).is_ok(), "already there, of whatever kind");
    assert!(crate::files::subdir(&base.join("plain/inside")).is_err());
    drop((made, again));
    std::fs::remove_dir_all(&base).unwrap();
}

// A shell that waits on its input and runs nothing else: ended, it leaves no child behind.
fn waiting_shell(script: &str) -> (std::process::Child, crate::Identity) {
    let child =
        std::process::Command::new("/bin/sh").args(["-c", script]).stdin(std::process::Stdio::piped()).spawn().unwrap();
    let pid = child.id();
    // Started once its start time reads; it has not run its script necessarily.
    let identity = crate::Identity::of(pid).unwrap();
    (child, identity)
}

#[test]
fn end_asks_a_process_to_go_and_waits_until_it_is_gone() {
    let (mut child, identity) = waiting_shell("read x; exit 0");
    assert!(crate::shutdown::end(identity, std::time::Duration::from_secs(10)).unwrap());
    assert!(!identity.alive());
    let status = child.wait().unwrap();
    assert_eq!(std::os::unix::process::ExitStatusExt::signal(&status), Some(libc::SIGTERM));
}

#[test]
fn end_leaves_alone_a_process_that_is_not_the_one_asked_for() {
    let (mut child, identity) = waiting_shell("read x; exit 0");
    // Its pid, with another start: a process that got the pid of one that ended.
    let other = crate::Identity { pid: identity.pid, start: identity.start + 1 };
    assert!(crate::shutdown::end(other, std::time::Duration::from_secs(10)).unwrap());
    assert!(identity.alive());
    assert!(child.try_wait().unwrap().is_none());
    drop(child.stdin.take());
    assert!(child.wait().unwrap().success());
    // One that is gone is gone already.
    let gone = crate::Identity { pid: dead_pid(), start: 1 };
    assert!(crate::shutdown::end(gone, std::time::Duration::from_secs(10)).unwrap());
}

#[test]
fn end_says_when_a_process_did_not_go_in_time() {
    // It ignores SIGTERM once the trap is set: wait for the script to say so.
    let mut child = std::process::Command::new("/bin/sh")
        .args(["-c", "trap '' TERM; echo ready; read x; exit 0"])
        .stdin(std::process::Stdio::piped())
        .stdout(std::process::Stdio::piped())
        .spawn()
        .unwrap();
    let mut line = String::new();
    std::io::BufRead::read_line(&mut std::io::BufReader::new(child.stdout.take().unwrap()), &mut line).unwrap();
    assert_eq!(line, "ready\n");
    let identity = crate::Identity::of(child.id()).unwrap();
    assert!(!crate::shutdown::end(identity, std::time::Duration::from_millis(100)).unwrap());
    assert!(identity.alive());
    drop(child.stdin.take());
    assert!(child.wait().unwrap().success());
}
