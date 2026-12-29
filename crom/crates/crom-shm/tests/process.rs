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

//! Tests across real processes: isolation, crashes and cleanup.
//!
//! Children are this same test binary run with `CROM_SHM_CHILD=<role>`.
#![cfg(not(loom))]

mod common;

use std::io::{BufRead, BufReader};
use std::os::unix::process::ExitStatusExt;
use std::path::Path;
use std::process::{Child, Command, ExitStatus, Stdio};
use std::sync::mpsc;
use std::time::{Duration, Instant};

use common::{blocked_readers, check, fill, len_for, wait_until_blocked, TestDir, HASH};
use crom_shm::{reclaim_dead_readers, remove_stale, Error, Reader, Writer, WriterConfig};

const SLOT: &str = "/proc/test";
const CAPACITY: usize = 4096;
/// Hard limit for any wait on a child.
const TIMEOUT: Duration = Duration::from_secs(30);
/// A child that outlives this is stuck and kills itself.
const CHILD_LIFETIME: Duration = Duration::from_secs(60);

// ---------- child side ----------

/// Entry point of the children; a no-op in a normal test run.
#[test]
fn child_entry() {
    let Ok(role) = std::env::var("CROM_SHM_CHILD") else { return };
    std::thread::spawn(|| {
        std::thread::sleep(CHILD_LIFETIME);
        std::process::exit(98);
    });
    let dir = std::env::var("CROM_SHM_DIR").unwrap();
    let dir = Path::new(&dir);
    let code = match role.as_str() {
        "read_once" => child_read_once(dir),
        "write_readonly" => child_write_readonly(dir),
        "pin_and_hang" => child_pin_and_hang(dir),
        "writer_hang" => child_writer_hang(dir),
        "stress_reader" => child_stress_reader(dir),
        "second_writer" => child_second_writer(dir),
        "wait_once" => child_wait_once(dir),
        "wait_and_hang" => child_wait_and_hang(dir),
        "wait_consumer" => child_wait_consumer(dir),
        "relink" => child_relink(dir),
        "writer_hang_heavy" => child_writer_hang_heavy(dir),
        "writer_hang_undumpable" => child_writer_hang_undumpable(dir),
        "writer_hang_files" => {
            // Before anything of the store looks at it: memory as files (D-113).
            std::env::set_var("CROM_SEAL", "0");
            child_writer_hang(dir)
        }
        _ => 97,
    };
    std::process::exit(code);
}

fn say(text: &str) {
    use std::io::Write;
    println!("CROM {text}");
    std::io::stdout().flush().unwrap();
}

fn hang() -> ! {
    loop {
        std::thread::sleep(Duration::from_secs(1));
    }
}

fn child_read_once(dir: &Path) -> i32 {
    let mut reader = Reader::connect(dir, SLOT, &HASH).unwrap();
    match reader.get() {
        Some(sample) => {
            let ok = check(sample.bytes(), sample.seq()).is_ok();
            say(&format!("seq={} stamp={} len={} ok={ok}", sample.seq(), sample.stamp(), sample.bytes().len()));
        }
        None => say("none"),
    }
    0
}

fn child_write_readonly(dir: &Path) -> i32 {
    let mut reader = Reader::connect(dir, SLOT, &HASH).unwrap();
    let sample = reader.get().unwrap();
    let target = sample.bytes().as_ptr() as *mut u8;
    say("writing");
    // SAFETY: deliberately invalid: the kernel must stop this write (SIGSEGV).
    unsafe { target.write_volatile(0xFF) };
    say("write went through");
    3
}

fn child_pin_and_hang(dir: &Path) -> i32 {
    let mut reader = Reader::connect(dir, SLOT, &HASH).unwrap();
    let seq = reader.get().map_or(0, |s| s.seq());
    say(&format!("pinned seq={seq} buffer={:?}", reader.pinned_buffer()));
    hang()
}

fn child_writer_hang(dir: &Path) -> i32 {
    let mut writer = Writer::create(dir, SLOT, &HASH, WriterConfig::new(CAPACITY, 2)).unwrap();
    let mut data = vec![0u8; 1000];
    for seq in 1..=5 {
        fill(&mut data, seq);
        writer.set(&data, seq as i64 * 10).unwrap();
    }
    say("ready");
    hang()
}

// A writer alone in its process (the main thread tears it down, not a zombie yet) with 256 MB
// in use: killed, it takes milliseconds to go. Said: its pid, then ready.
fn child_writer_hang_heavy(dir: &Path) -> i32 {
    // SAFETY: fork; the new process only makes its writer, says so and sleeps.
    let pid = unsafe { libc::fork() };
    if pid != 0 {
        say(&format!("pid {pid}"));
        hang()
    }
    // SAFETY: prctl with integer arguments only: it dies with the child that made it.
    unsafe { libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGKILL) };
    let mut memory = vec![0u8; 256 << 20];
    for page in memory.chunks_mut(4096) {
        page[0] = 1;
    }
    std::hint::black_box(&memory);
    child_writer_hang(dir)
}

// A writer whose /proc/<pid>/fd other processes of the user may not open (not dumpable).
fn child_writer_hang_undumpable(dir: &Path) -> i32 {
    // SAFETY: prctl with integer arguments only; it touches no memory of this process.
    if unsafe { libc::prctl(libc::PR_SET_DUMPABLE, 0, 0, 0, 0) } != 0 {
        return 96;
    }
    child_writer_hang(dir)
}

// Opens the sealed memory of the writer of `dir` (its slot and its history) and links it, as
// if it were its own, in the directory beside it: memory of another process than it names.
fn child_relink(dir: &Path) -> i32 {
    let mut kept = Vec::new();
    for path in std::fs::read_dir(dir).unwrap().map(|e| e.unwrap().path()) {
        if path.extension().is_some_and(|e| e == "data" || e == "hist") {
            let memory = std::fs::File::open(&path).unwrap();
            let target = format!("/proc/{}/fd/{}", std::process::id(), std::os::fd::AsRawFd::as_raw_fd(&memory));
            std::os::unix::fs::symlink(target, other(dir).join(path.file_name().unwrap())).unwrap();
            kept.push(memory);
        }
    }
    say(&format!("ready {}", kept.len()));
    hang()
}

fn other(dir: &Path) -> std::path::PathBuf {
    std::path::PathBuf::from(format!("{}.other", dir.display()))
}

fn child_stress_reader(dir: &Path) -> i32 {
    let total: u64 = std::env::var("CROM_SHM_TOTAL").unwrap().parse().unwrap();
    let mut reader = Reader::connect(dir, SLOT, &HASH).unwrap();
    say("ready");
    let (mut last, mut distinct) = (0, 0u64);
    loop {
        let Some(sample) = reader.get() else { continue };
        let seq = sample.seq();
        if seq < last || sample.stamp() != seq as i64 || sample.bytes().len() != len_for(seq, CAPACITY) {
            say(&format!("bad metadata at seq={seq} last={last}"));
            return 4;
        }
        if let Err(why) = check(sample.bytes(), seq) {
            say(&why);
            return 4;
        }
        distinct += u64::from(seq != last);
        last = seq;
        if seq == total {
            say(&format!("done distinct={distinct}"));
            return 0;
        }
    }
}

fn child_second_writer(dir: &Path) -> i32 {
    match Writer::create(dir, SLOT, &HASH, WriterConfig::new(CAPACITY, 2)) {
        Err(Error::AlreadyExists) => {
            say("rejected");
            0
        }
        Ok(_) => {
            say("created");
            5
        }
        Err(other) => {
            say(&format!("error {other}"));
            6
        }
    }
}

/// Blocks in `wait` once and reports how it ended.
fn child_wait_once(dir: &Path) -> i32 {
    let millis: u64 = std::env::var("CROM_SHM_TOTAL").unwrap().parse().unwrap();
    let mut reader = Reader::connect(dir, SLOT, &HASH).unwrap();
    // Anything already there is read first, so that the wait really blocks.
    let before = reader.get().map_or(0, |s| s.seq());
    say(&format!("ready seq={before}"));
    let start = Instant::now();
    let woke = reader.wait(Duration::from_millis(millis)).unwrap();
    let elapsed = start.elapsed().as_millis();
    let seq = reader.get().map_or(0, |s| s.seq());
    say(&format!("woke={woke} seq={seq} alive={} elapsed_ms={elapsed}", reader.writer_alive()));
    0
}

/// Blocks in `wait` for longer than the test lasts; meant to be killed there.
fn child_wait_and_hang(dir: &Path) -> i32 {
    let mut reader = Reader::connect(dir, SLOT, &HASH).unwrap();
    say("ready");
    let woke = reader.wait(CHILD_LIFETIME * 2).unwrap();
    say(&format!("woke={woke}"));
    hang()
}

/// Follows the writer with wait + get until sample `total`.
fn child_wait_consumer(dir: &Path) -> i32 {
    let total: u64 = std::env::var("CROM_SHM_TOTAL").unwrap().parse().unwrap();
    let mut reader = Reader::connect(dir, SLOT, &HASH).unwrap();
    say("ready");
    let (mut last, mut distinct) = (0u64, 0u64);
    while last < total {
        if !reader.wait(TIMEOUT).unwrap() {
            say(&format!("starved after seq={last}"));
            return 4;
        }
        let Some(sample) = reader.get() else {
            say("wait said yes, get said no");
            return 4;
        };
        let seq = sample.seq();
        if seq <= last || check(sample.bytes(), seq).is_err() {
            say(&format!("bad sample seq={seq} last={last}"));
            return 4;
        }
        last = seq;
        distinct += 1;
    }
    say(&format!("done distinct={distinct}"));
    0
}

// ---------- parent side ----------

/// A child process that is killed if the test forgets it.
struct Kid {
    child: Child,
    lines: mpsc::Receiver<String>,
}

impl Kid {
    fn spawn(role: &str, dir: &Path, total: u64) -> Self {
        let mut child = Command::new(std::env::current_exe().unwrap())
            .args(["child_entry", "--exact", "--nocapture", "--test-threads=1"])
            .env("CROM_SHM_CHILD", role)
            .env("CROM_SHM_DIR", dir)
            .env("CROM_SHM_TOTAL", total.to_string())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .unwrap();
        let stdout = child.stdout.take().unwrap();
        let (tx, lines) = mpsc::channel();
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines().map_while(Result::ok) {
                // libtest may print "test child_entry ... " on the same line.
                if let Some(at) = line.find("CROM ") {
                    let _ = tx.send(line[at + 5..].to_string());
                }
            }
        });
        Self { child, lines }
    }

    /// Next line said by the child, within the hard timeout.
    fn line(&self) -> String {
        self.lines.recv_timeout(TIMEOUT).expect("child said nothing in time")
    }

    /// Waits for the child to end, within the hard timeout.
    fn wait(&mut self) -> ExitStatus {
        let deadline = Instant::now() + TIMEOUT;
        loop {
            if let Some(status) = self.child.try_wait().unwrap() {
                return status;
            }
            assert!(Instant::now() < deadline, "child did not exit in time");
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    /// SIGKILL, then reap.
    fn kill9(&mut self) -> ExitStatus {
        self.child.kill().unwrap();
        self.wait()
    }
}

impl Drop for Kid {
    fn drop(&mut self) {
        // No process may outlive its test.
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

fn pid_exists(pid: u32) -> bool {
    Path::new(&format!("/proc/{pid}")).exists()
}

#[test]
fn reader_in_another_process_sees_the_data() {
    let dir = TestDir::new("xread");
    let mut writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(CAPACITY, 2)).unwrap();
    // Before any publication the child sees an empty slot.
    let mut kid = Kid::spawn("read_once", dir.path(), 0);
    assert_eq!(kid.line(), "none");
    assert_eq!(kid.wait().code(), Some(0));
    // A late reader gets the last value, with its metadata.
    let mut data = vec![0u8; 3000];
    for seq in 1..=7 {
        fill(&mut data, seq);
        writer.set(&data, -(seq as i64)).unwrap();
    }
    let mut kid = Kid::spawn("read_once", dir.path(), 0);
    assert_eq!(kid.line(), "seq=7 stamp=-7 len=3000 ok=true");
    assert_eq!(kid.wait().code(), Some(0));
    let pid = kid.child.id();
    assert!(!pid_exists(pid));
    // The child unregistered on exit: only data + registry remain.
    assert_eq!(dir.files().len(), 2, "{:?}", dir.files());
}

// Verifies SR-9.
#[test]
fn reader_process_cannot_write_the_data_segment() {
    let dir = TestDir::new("xro");
    let mut writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(CAPACITY, 2)).unwrap();
    let mut data = vec![0u8; CAPACITY];
    fill(&mut data, 1);
    writer.set(&data, 0).unwrap();
    let mut kid = Kid::spawn("write_readonly", dir.path(), 0);
    assert_eq!(kid.line(), "writing");
    let status = kid.wait();
    assert_eq!(status.signal(), Some(libc::SIGSEGV), "the kernel must kill the offender: {status:?}");
    assert!(kid.lines.try_recv().is_err(), "the write must not go through");
    // The data is intact for everybody else.
    let mut reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    check(reader.get().unwrap().bytes(), 1).unwrap();
    drop(reader);
    // The crashed reader left its registration behind; reclaim cleans it.
    assert_eq!(dir.files().len(), 3);
    assert_eq!(reclaim_dead_readers(dir.path(), SLOT).unwrap(), 1);
    assert_eq!(dir.files().len(), 2);
}

// Verifies SR-8.
#[test]
fn killed_reader_keeps_its_pin_until_reclaimed() {
    let dir = TestDir::new("xkillr");
    // Only 2 buffers: a leaked pin is enough to stop the writer.
    let config = WriterConfig::new(CAPACITY, 1).with_buffers(2);
    let mut writer = Writer::create(dir.path(), SLOT, &HASH, config).unwrap();
    writer.set(b"one", 0).unwrap();
    let mut kid = Kid::spawn("pin_and_hang", dir.path(), 0);
    assert!(kid.line().starts_with("pinned seq=1"));
    // While the reader lives its pin is honoured and nothing is reclaimed.
    writer.set(b"two", 0).unwrap();
    assert!(matches!(writer.set(b"three", 0), Err(Error::NoFreeBuffer)));
    assert_eq!(reclaim_dead_readers(dir.path(), SLOT).unwrap(), 0);
    assert!(matches!(Reader::connect(dir.path(), SLOT, &HASH), Err(Error::TooManyReaders)));

    let status = kid.kill9();
    assert_eq!(status.signal(), Some(libc::SIGKILL));
    // Dead, but nobody told the store yet: still blocked, entry still taken.
    assert!(matches!(writer.set(b"three", 0), Err(Error::NoFreeBuffer)));
    assert!(matches!(Reader::connect(dir.path(), SLOT, &HASH), Err(Error::TooManyReaders)));
    assert_eq!(dir.files().len(), 3);

    assert_eq!(reclaim_dead_readers(dir.path(), SLOT).unwrap(), 1);
    assert_eq!(reclaim_dead_readers(dir.path(), SLOT).unwrap(), 0, "idempotent");
    assert_eq!(dir.files().len(), 2, "hazard file removed: {:?}", dir.files());
    // Out of the writer's table within one change of its discoverer (D-170).
    until(|| writer.scanned_readers() == 0);
    for i in 3..100u64 {
        assert_eq!(writer.set(&i.to_le_bytes(), 0).unwrap(), i);
    }
    let mut reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    assert_eq!(reader.get().unwrap().seq(), 99);
}

// Verifies SR-8.
#[test]
fn killed_reader_with_default_sizing_never_blocks_the_writer() {
    let dir = TestDir::new("xkillr2");
    let mut writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(CAPACITY, 2)).unwrap();
    writer.set(b"one", 0).unwrap();
    let mut kids: Vec<Kid> = (0..2).map(|_| Kid::spawn("pin_and_hang", dir.path(), 0)).collect();
    for kid in &kids {
        assert!(kid.line().starts_with("pinned seq=1"));
    }
    for kid in &mut kids {
        kid.kill9();
    }
    // readers + 2 buffers: dead pins cost memory, never availability.
    for i in 0..1000u32 {
        writer.set(&i.to_le_bytes(), 0).unwrap();
    }
    assert_eq!(reclaim_dead_readers(dir.path(), SLOT).unwrap(), 2);
    assert_eq!(dir.files().len(), 2);
}

// Verifies SR-2, SR-6.
#[test]
fn killed_writer_is_detected_and_last_sample_stays_readable() {
    let dir = TestDir::new("xkillw");
    let mut kid = Kid::spawn("writer_hang", dir.path(), 0);
    assert_eq!(kid.line(), "ready");
    let mut reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    assert!(reader.writer_alive());
    assert!(!remove_stale(dir.path(), SLOT).unwrap(), "a live writer is never removed");
    // A second writer, in yet another process, is rejected while this one lives.
    let mut rival = Kid::spawn("second_writer", dir.path(), 0);
    assert_eq!(rival.line(), "rejected");
    assert_eq!(rival.wait().code(), Some(0));

    let status = kid.kill9();
    assert_eq!(status.signal(), Some(libc::SIGKILL));
    assert!(!reader.writer_alive());
    assert!(!reader.updated() || reader.seq() == 0);
    let sample = reader.get().unwrap();
    assert_eq!((sample.seq(), sample.stamp(), sample.bytes().len()), (5, 50, 1000));
    check(sample.bytes(), 5).unwrap();
    // A new reader: of files, it attaches to the orphan and reads the last value; of sealed
    // memory (D-113), the memory went with its process for whoever had not mapped it.
    if crom_shm::sealed::on() {
        assert!(matches!(Reader::connect(dir.path(), SLOT, &HASH), Err(crom_shm::Error::NotFound)));
    } else {
        let mut late = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
        assert!(!late.writer_alive());
        assert_eq!(late.get().unwrap().seq(), 5);
        drop(late);
    }

    // A new writer takes over; the old reader keeps its orphaned sample.
    let mut writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(CAPACITY, 2)).unwrap();
    writer.set(b"reborn", 0).unwrap();
    assert_eq!(reader.get().unwrap().seq(), 5);
    assert!(!reader.writer_alive());
    drop(reader);
    let mut fresh = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    assert!(fresh.writer_alive());
    assert_eq!(fresh.get().unwrap().bytes(), b"reborn");
}

// A follower (D-158) of a writer that is killed lets its slot go, and says of it what inspect
// says: the memory went with it (sealed), or it is there without its writer (files).
#[test]
fn a_follower_lets_go_the_slot_of_a_killed_writer() {
    for role in ["writer_hang", "writer_hang_files"] {
        let dir = TestDir::new(&format!("xfollow-{role}"));
        let mut kid = Kid::spawn(role, dir.path(), 0);
        assert_eq!(kid.line(), "ready");
        let mut slots = crom_shm::Slots::new(dir.path());
        let names = [SLOT.to_string()];
        let alive = slots.look(&names).remove(0).unwrap();
        assert!(alive.writer_alive && alive.seq == 5, "{role}: {alive:?}");
        assert!(format!("{slots:?}").contains("kept: 1"), "{role}: {slots:?}");
        kid.kill9();
        let dead = slots.look(&names).remove(0).unwrap();
        assert_eq!(dead, crom_shm::inspect(dir.path(), SLOT).unwrap(), "{role}");
        assert!(!dead.writer_alive, "{role}: {dead:?}");
        assert!(format!("{slots:?}").contains("kept: 0"), "{role}: {slots:?}");
        // What a writer of files leaves is cleaned as for any other.
        let _ = remove_stale(dir.path(), SLOT);
    }
}

// A writer of files that is killed: its leftovers go, and its lifeline is marked for whoever
// still has it.
// Verifies SR-6, SR-17.
#[test]
fn a_killed_writer_of_files_leaves_its_lifeline_marked_and_its_files_removed() {
    let dir = TestDir::new("xkillfiles");
    let mut kid = Kid::spawn("writer_hang_files", dir.path(), 0);
    assert_eq!(kid.line(), "ready");
    let pid = kid.child.id();
    let lines = crom_shm::lifeline::listed(dir.path());
    let &(_, start) = lines.iter().find(|(p, _)| *p == pid).expect("the child has a lifeline");
    let line = crom_shm::lifeline::Lifeline::open(dir.path(), pid, start).unwrap();
    kid.kill9();
    assert!(remove_stale(dir.path(), SLOT).unwrap());
    assert!(line.dead(), "marked by whoever removed what it left");
}

// A reader that adopts a writer being torn down (killed, its memory going, not a zombie yet:
// its /proc/<pid>/fd says "permission denied") finds it gone, never fails (rt_discovery).
// Verifies SR-17.
#[test]
fn a_writer_being_torn_down_is_gone_for_a_reader_that_adopts_it() {
    if !crom_shm::sealed::on() {
        eprintln!("this system does not seal memory: not tried");
        return;
    }
    let state = |pid: u32| {
        let stat = std::fs::read_to_string(format!("/proc/{pid}/stat")).unwrap_or_default();
        stat.rfind(')').and_then(|at| stat[at + 1..].split_whitespace().next().map(String::from))
    };
    // Each kill is looked at until its process is a zombie; the window is milliseconds long.
    let mut seen = 0;
    for _ in 0..10 {
        let dir = TestDir::new("xexiting");
        let kid = Kid::spawn("writer_hang_heavy", dir.path(), 0);
        let pid: u32 = kid.line().strip_prefix("pid ").unwrap().parse().unwrap();
        assert_eq!(kid.line(), "ready");
        let data = std::fs::read_dir(dir.path())
            .unwrap()
            .map(|e| e.unwrap().path())
            .find(|p| p.extension().is_some_and(|e| e == "data"))
            .unwrap();
        let ended = || matches!(state(pid).as_deref(), None | Some("Z" | "X" | "x"));
        let torn = || std::fs::File::open(&data).err().and_then(|e| e.raw_os_error()) == Some(libc::EACCES) && !ended();
        // SAFETY: a signal to the writer this test started.
        assert_eq!(unsafe { libc::kill(pid as libc::pid_t, libc::SIGKILL) }, 0);
        let deadline = Instant::now() + TIMEOUT;
        while !ended() {
            assert!(Instant::now() < deadline, "the writer was not torn down in time");
            // A reader looks only inside the window: before it the writer is alive.
            if !torn() {
                continue;
            }
            match Reader::connect(dir.path(), SLOT, &HASH) {
                Err(Error::NotFound) => {}
                other => panic!("a reader adopting a writer being torn down got {other:?}"),
            }
            // Still torn down: the reader looked in the middle of it.
            if torn() {
                seen += 1;
            }
        }
        assert!(remove_stale(dir.path(), SLOT).unwrap());
        drop(kid);
        if seen > 0 {
            return;
        }
    }
    // Where the kernel never shows the window (its /proc/<pid>/fd stays open to the owner while
    // the memory goes), there is nothing for a reader to meet: proc_stat_parsing covers the rule.
    eprintln!("no writer was seen being torn down in 10 kills: not tried on this system");
}

// A live writer whose memory this process may not open is an error, not a writer gone.
// Verifies SR-17.
#[test]
fn a_live_writer_whose_memory_may_not_be_opened_is_an_error() {
    if !crom_shm::sealed::on() {
        eprintln!("this system does not seal memory: not tried");
        return;
    }
    let dir = TestDir::new("xundumpable");
    let mut kid = Kid::spawn("writer_hang_undumpable", dir.path(), 0);
    assert_eq!(kid.line(), "ready");
    let refused = Reader::connect(dir.path(), SLOT, &HASH);
    assert!(matches!(&refused, Err(Error::Io(e)) if e.kind() == std::io::ErrorKind::PermissionDenied), "{refused:?}");
    assert!(remove_stale(dir.path(), SLOT).is_err(), "what cannot be looked at is not removed");
    assert!(kid.child.try_wait().unwrap().is_none(), "the writer still runs");
    kid.kill9();
    assert!(remove_stale(dir.path(), SLOT).unwrap());
}

// Verifies SR-9.
#[test]
fn a_slot_whose_memory_is_of_another_process_than_its_writer_is_refused() {
    if !crom_shm::sealed::on() {
        eprintln!("this system does not seal memory: not tried");
        return;
    }
    let dir = TestDir::new("xrelink");
    let (mut writer, history) =
        Writer::create_with_history(dir.path(), SLOT, &HASH, WriterConfig::new(CAPACITY, 2), 4).unwrap();
    writer.set(&[1; 8], 1).unwrap();
    history.push(&[1; 8], 1, 1).unwrap();
    std::fs::create_dir_all(other(dir.path())).unwrap();
    let mut kid = Kid::spawn("relink", dir.path(), 0);
    assert_eq!(kid.line(), "ready 2");
    // The memory is the writer's, made for this slot and sealed; the link is of another process.
    let refused = Reader::connect(&other(dir.path()), SLOT, &HASH);
    assert!(
        matches!(refused, Err(Error::Corrupt("the slot is the memory of another process than its writer"))),
        "{refused:?}"
    );
    let hist = |d: &Path| {
        std::fs::read_dir(d)
            .unwrap()
            .map(|e| e.unwrap().path())
            .find(|p| p.extension().is_some_and(|e| e == "hist"))
            .unwrap()
    };
    assert!(
        crom_shm::HistoryReader::open(&hist(&other(dir.path())), true).unwrap().is_none(),
        "not a history of its writer"
    );
    // Through their own links they are read as always.
    assert!(Reader::connect(dir.path(), SLOT, &HASH).unwrap().get().is_some());
    assert!(crom_shm::HistoryReader::open(&hist(dir.path()), true).unwrap().is_some());
    kid.kill9();
    std::fs::remove_dir_all(other(dir.path())).unwrap();
}

// Verifies SR-17.
#[test]
fn killed_writer_leftovers_are_removed_by_remove_stale() {
    let dir = TestDir::new("xstale");
    let mut kid = Kid::spawn("writer_hang", dir.path(), 0);
    assert_eq!(kid.line(), "ready");
    let mut reader_kid = Kid::spawn("pin_and_hang", dir.path(), 0);
    assert!(reader_kid.line().starts_with("pinned seq=5"));
    // The writer has its lifeline; the reader, which writes nothing, has none.
    assert_eq!(crom_shm::lifeline::listed(dir.path()).len(), 1);
    kid.kill9();
    reader_kid.kill9();
    assert_eq!(dir.files().len(), 3, "data, registry and one hazard: {:?}", dir.files());
    assert!(remove_stale(dir.path(), SLOT).unwrap());
    assert!(dir.files().is_empty());
    // What the killed writer left of its lifeline goes with its slot.
    assert!(crom_shm::lifeline::listed(dir.path()).is_empty());
    assert!(!remove_stale(dir.path(), SLOT).unwrap());
}

// Verifies SR-1.
#[test]
fn cross_process_stress_has_no_torn_reads() {
    let dir = TestDir::new("xstress");
    let total = 400_000u64;
    let readers = 3;
    let mut writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(CAPACITY, readers)).unwrap();
    let mut kids: Vec<Kid> = (0..readers).map(|_| Kid::spawn("stress_reader", dir.path(), total)).collect();
    for kid in &kids {
        assert_eq!(kid.line(), "ready");
    }
    for seq in 1..=total {
        let mut loan = writer.loan(len_for(seq, CAPACITY)).expect("writer must always find a buffer");
        fill(&mut loan, seq);
        loan.commit(seq as i64);
    }
    for kid in &mut kids {
        let line = kid.line();
        assert!(line.starts_with("done distinct="), "reader reported: {line}");
        let distinct: u64 = line["done distinct=".len()..].parse().unwrap();
        assert!(distinct >= 1);
        println!("cross-process reader saw {distinct} distinct samples of {total}");
        assert_eq!(kid.wait().code(), Some(0));
    }
    assert_eq!(dir.files().len(), 2, "{:?}", dir.files());
}

// ---------- blocking wait across processes ----------

#[test]
fn publication_wakes_a_reader_blocked_in_another_process() {
    let dir = TestDir::new("xwake");
    let mut writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(CAPACITY, 2)).unwrap();
    let mut data = vec![0u8; 500];
    fill(&mut data, 1);
    writer.set(&data, 0).unwrap();
    // The child would wait 25 s on its own: only a wake-up explains a quick answer.
    let mut kid = Kid::spawn("wait_once", dir.path(), 25_000);
    assert_eq!(kid.line(), "ready seq=1");
    wait_until_blocked(&dir, 1);
    assert_eq!(writer.wake_count(), 0);
    fill(&mut data, 2);
    let published = Instant::now();
    writer.set(&data, 0).unwrap();
    let line = kid.line();
    let latency = published.elapsed();
    assert!(line.starts_with("woke=true seq=2 alive=true elapsed_ms="), "{line}");
    assert!(latency < Duration::from_secs(5), "woken {latency:?} after the publication");
    assert_eq!(writer.wake_count(), 1);
    assert_eq!(kid.wait().code(), Some(0));
    assert_eq!(blocked_readers(&dir), 0);
}

#[test]
fn reader_in_another_process_times_out_on_its_own() {
    let dir = TestDir::new("xtimeout");
    let writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(CAPACITY, 2)).unwrap();
    let mut kid = Kid::spawn("wait_once", dir.path(), 300);
    assert_eq!(kid.line(), "ready seq=0");
    let line = kid.line();
    assert!(line.starts_with("woke=false seq=0 alive=true elapsed_ms="), "{line}");
    let elapsed: u64 = line.rsplit('=').next().unwrap().parse().unwrap();
    assert!((300..5_000).contains(&elapsed), "timed out after {elapsed} ms");
    assert_eq!(kid.wait().code(), Some(0));
    assert_eq!(writer.wake_count(), 0);
}

// Verifies SR-16.
#[test]
fn closing_the_writer_wakes_a_reader_blocked_in_another_process() {
    let dir = TestDir::new("xclose");
    let writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(CAPACITY, 2)).unwrap();
    let mut kid = Kid::spawn("wait_once", dir.path(), 25_000);
    assert_eq!(kid.line(), "ready seq=0");
    wait_until_blocked(&dir, 1);
    let closed = Instant::now();
    drop(writer);
    let line = kid.line();
    assert!(line.starts_with("woke=false seq=0 alive=false elapsed_ms="), "{line}");
    assert!(closed.elapsed() < Duration::from_secs(5), "the close must wake it, not its timeout");
    assert_eq!(kid.wait().code(), Some(0));
}

// Waits for what the discoverer brings about soon.
fn until(what: impl Fn() -> bool) {
    let start = Instant::now();
    while !what() {
        assert!(start.elapsed() < Duration::from_secs(5), "never happened");
        std::thread::sleep(Duration::from_millis(1));
    }
}

// Verifies SR-16.
#[test]
fn killed_writer_leaves_blocked_readers_to_their_timeout() {
    let dir = TestDir::new("xkillwait");
    let mut kid = Kid::spawn("writer_hang", dir.path(), 0);
    assert_eq!(kid.line(), "ready");
    let mut reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    assert_eq!(reader.get().unwrap().seq(), 5);
    let timeout = Duration::from_millis(1500);
    let waiter = std::thread::spawn(move || {
        let start = Instant::now();
        let woke = reader.wait(timeout).unwrap();
        (woke, start.elapsed(), reader)
    });
    wait_until_blocked(&dir, 1);
    assert_eq!(kid.kill9().signal(), Some(libc::SIGKILL));
    let (woke, elapsed, mut reader) = waiter.join().unwrap();
    // Nobody is left to wake it: the timeout is the bound, and it is honoured.
    assert!(!woke);
    assert!(elapsed >= timeout && elapsed < timeout + Duration::from_secs(5), "returned after {elapsed:?}");
    assert!(!reader.writer_alive());
    assert_eq!(reader.get().unwrap().seq(), 5, "the last sample survives");
    drop(reader);
    assert!(remove_stale(dir.path(), SLOT).unwrap());
}

// Verifies SR-8.
#[test]
fn reader_killed_while_blocked_costs_wake_ups_only_until_reclaimed() {
    let dir = TestDir::new("xkillblocked");
    let mut writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(CAPACITY, 2)).unwrap();
    let mut kid = Kid::spawn("wait_and_hang", dir.path(), 0);
    assert_eq!(kid.line(), "ready");
    wait_until_blocked(&dir, 1);
    assert_eq!(kid.kill9().signal(), Some(libc::SIGKILL));
    // Its announcement outlives it: the writer keeps waking, but never blocks.
    assert_eq!(blocked_readers(&dir), 1);
    let start = Instant::now();
    for seq in 1..=50u64 {
        writer.set(&seq.to_le_bytes(), 0).expect("a dead waiter must not stop the writer");
    }
    assert!(start.elapsed() < Duration::from_secs(5));
    assert_eq!(writer.wake_count(), 50, "one wasted wake-up per publication until the reader is reclaimed");
    // Reclaiming it ends the cost for good.
    assert_eq!(reclaim_dead_readers(dir.path(), SLOT).unwrap(), 1);
    assert_eq!(blocked_readers(&dir), 0);
    until(|| writer.scanned_readers() == 0);
    for seq in 51..=150u64 {
        writer.set(&seq.to_le_bytes(), 0).unwrap();
    }
    assert_eq!(writer.wake_count(), 50, "no wake-up after the reclaim");
    // And a live waiter still works afterwards.
    let mut live = Kid::spawn("wait_once", dir.path(), 25_000);
    assert_eq!(live.line(), "ready seq=150");
    wait_until_blocked(&dir, 1);
    writer.set(&151u64.to_le_bytes(), 0).unwrap();
    assert!(live.line().starts_with("woke=true seq=151 alive=true"));
    assert_eq!(live.wait().code(), Some(0));
    assert_eq!(writer.wake_count(), 51);
}

#[test]
fn cross_process_wait_follows_every_burst() {
    let dir = TestDir::new("xfollow");
    let total = 20_000u64;
    let readers = 3;
    let mut writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(CAPACITY, readers)).unwrap();
    let mut kids: Vec<Kid> = (0..readers).map(|_| Kid::spawn("wait_consumer", dir.path(), total)).collect();
    for kid in &kids {
        assert_eq!(kid.line(), "ready");
    }
    let mut data = vec![0u8; 64];
    for seq in 1..=total {
        fill(&mut data, seq);
        writer.set(&data, 0).unwrap();
        // Bursts with pauses: readers alternate between sleeping and catching up.
        if seq % 500 == 0 {
            std::thread::sleep(Duration::from_millis(1));
        }
    }
    for kid in &mut kids {
        let line = kid.line();
        assert!(line.starts_with("done distinct="), "reader reported: {line}");
        assert_eq!(kid.wait().code(), Some(0));
    }
    assert!(writer.wake_count() >= 1 && writer.wake_count() <= total);
    assert_eq!(dir.files().len(), 2, "{:?}", dir.files());
}

#[test]
fn no_child_process_survives() {
    // Kids spawned here are killed by their guard even without an explicit wait.
    let dir = TestDir::new("xleft");
    let writer = Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(CAPACITY, 2)).unwrap();
    let pid = {
        let kid = Kid::spawn("pin_and_hang", dir.path(), 0);
        assert!(kid.line().starts_with("pinned seq=0"));
        let pid = kid.child.id();
        assert!(pid_exists(pid));
        pid
    };
    assert!(!pid_exists(pid), "child {pid} outlived its guard");
    assert_eq!(reclaim_dead_readers(dir.path(), SLOT).unwrap(), 1);
    drop(writer);
}
