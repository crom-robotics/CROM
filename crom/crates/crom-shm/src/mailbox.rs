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

//! A mailbox of text in shared memory: a program leaves a request, its owner (the daemon of
//! the domain) answers it. One request at a time; a requester that dies in the middle does
//! not block the others. Texts are read and written through atomics, a word at a time.
//! Nobody polls: a request rings one futex word, an answer another, and each side sleeps
//! on its own (a daemon at rest does not wake for nothing, diseño §18.0b).

use crate::error::{Error, Result};
use crate::futex;
use crate::map::Map;
use crate::proc;
use std::fs::OpenOptions;
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering::SeqCst};
use std::time::{Duration, Instant};

const MAGIC: u32 = 0x424d_5243; // "CRMB"
pub(crate) const VERSION: u32 = 1;

/// Longest request, and longest answer carried in the mailbox itself, in bytes. A longer
/// answer goes in a file next to it, which the requester reads and removes: whole, never cut.
pub const MAX_MAILBOX_TEXT: usize = 64 * 1024;

// What `OFF_OK` says: done or failed, with the text in the mailbox or in a file it names.
const DONE: u64 = 1;
const DONE_IN_FILE: u64 = 2;
const FAILED_IN_FILE: u64 = 3;

const OFF_MAGIC: usize = 0;
const OFF_VERSION: usize = 4;
const OFF_PID: usize = 8;
const OFF_START: usize = 16;
const OFF_CLAIM: usize = 24;
const OFF_ASKED: usize = 32;
const OFF_ANSWERED: usize = 40;
const OFF_OK: usize = 48;
const OFF_NEXT: usize = 56;
// Futex words rung when a request is left and when it is answered. Zero in a mailbox of
// an older daemon, which does not ring them: both sides then look again after a while.
const OFF_ASK_BELL: usize = 64;
const OFF_ANSWER_BELL: usize = 68;
// How often a requester looks again while it waits: the owner may die or not ring.
const ANSWER_LOOK: Duration = Duration::from_millis(50);
// The number of the request while its text is being written: nobody reads half of it.
const WRITING: u64 = u64::MAX;
const OFF_REQUEST: usize = 4096;
const OFF_ANSWER: usize = OFF_REQUEST + 8 + MAX_MAILBOX_TEXT;
const SIZE: usize = (OFF_ANSWER + 8 + MAX_MAILBOX_TEXT).div_ceil(4096) * 4096;

struct Page {
    map: Map,
}

impl Page {
    fn w32(&self, offset: usize) -> &AtomicU32 {
        self.map.word32(offset)
    }

    fn w64(&self, offset: usize) -> &AtomicU64 {
        self.map.word64(offset)
    }

    fn put(&self, offset: usize, text: &str) {
        let bytes = &text.as_bytes()[..text.len().min(MAX_MAILBOX_TEXT)];
        for (i, chunk) in bytes.chunks(8).enumerate() {
            let mut word = [0u8; 8];
            word[..chunk.len()].copy_from_slice(chunk);
            self.w64(offset + 8 + i * 8).store(u64::from_le_bytes(word), SeqCst);
        }
        self.w64(offset).store(bytes.len() as u64, SeqCst);
    }

    fn get(&self, offset: usize) -> String {
        let len = usize::try_from(self.w64(offset).load(SeqCst)).unwrap_or(usize::MAX).min(MAX_MAILBOX_TEXT);
        let mut bytes = Vec::with_capacity(len);
        for i in 0..len.div_ceil(8) {
            bytes.extend_from_slice(&self.w64(offset + 8 + i * 8).load(SeqCst).to_le_bytes());
        }
        bytes.truncate(len);
        String::from_utf8_lossy(&bytes).into_owned()
    }
}

/// The mailbox, kept by its owner. The file goes away with it.
pub struct Mailbox {
    page: Page,
    path: PathBuf,
    taken: AtomicU64,
    // The file of the last long answer: gone at the next answer (read by then, or never
    // to be: its requester gave up) and with the mailbox.
    long: std::sync::Mutex<Option<PathBuf>>,
}

impl std::fmt::Debug for Mailbox {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Mailbox").field("path", &self.path).finish()
    }
}

impl Mailbox {
    /// Makes the mailbox at `path`, in place of any left there before. Only its owner
    /// makes it (the daemon, under its lock).
    pub fn create(path: &Path) -> Result<Self> {
        let _ = std::fs::remove_file(path);
        let file =
            OpenOptions::new().read(true).write(true).create_new(true).mode(0o600).open(path).map_err(Error::Io)?;
        let made = (|| {
            crate::map::reserve(&file, SIZE as u64).map_err(Error::Io)?;
            Ok::<Map, Error>(Map::new(&file, SIZE, true)?)
        })();
        let map = match made {
            Ok(map) => map,
            Err(e) => {
                let _ = std::fs::remove_file(path);
                return Err(e);
            }
        };
        let mailbox = Mailbox {
            page: Page { map },
            path: path.to_path_buf(),
            taken: AtomicU64::new(0),
            long: std::sync::Mutex::new(None),
        };
        let pid = proc::own_pid();
        mailbox.page.w64(OFF_PID).store(u64::from(pid), SeqCst);
        mailbox.page.w64(OFF_START).store(proc::start_time(pid).unwrap_or(0), SeqCst);
        mailbox.page.w32(OFF_VERSION).store(VERSION, SeqCst);
        mailbox.page.w32(OFF_MAGIC).store(MAGIC, SeqCst);
        Ok(mailbox)
    }

    /// A request not taken yet: its number and its text. One load when there is none.
    pub fn take(&self) -> Option<(u64, String)> {
        let asked = self.page.w64(OFF_ASKED).load(SeqCst);
        if asked == self.taken.load(SeqCst) || asked == WRITING {
            return None;
        }
        let text = self.page.get(OFF_REQUEST);
        // Read whole, or again next time.
        if self.page.w64(OFF_ASKED).load(SeqCst) != asked {
            return None;
        }
        self.taken.store(asked, SeqCst);
        Some((asked, text))
    }

    /// A request not taken yet, waited for `timeout` at most, asleep until one is left.
    pub fn wait(&self, timeout: Duration) -> Option<(u64, String)> {
        let deadline = Instant::now() + timeout;
        let bell = self.page.w32(OFF_ASK_BELL);
        loop {
            // The bell is read before looking: a request left after the look changes it.
            let rung = bell.load(SeqCst);
            if let Some(found) = self.take() {
                return Some(found);
            }
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return None;
            }
            if futex::wait(bell, rung, left).is_err() {
                // The futex refused (never on Linux): do not spin.
                std::thread::sleep(left.min(Duration::from_millis(10)));
            }
            // Rung with nothing to take: woken on purpose (`wake`), the owner looks.
            if bell.load(SeqCst) != rung {
                return self.take();
            }
        }
    }

    /// Wakes the owner from [`Mailbox::wait`] with nothing to take: to stop its thread.
    pub fn wake(&self) {
        ring(self.page.w32(OFF_ASK_BELL));
    }

    /// Answers request `seq`: done, or failed with the reason in `text`, whatever its length.
    pub fn answer(&self, seq: u64, ok: bool, text: &str) {
        let mut long = self.long.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(left) = long.take() {
            let _ = std::fs::remove_file(left);
        }
        let (code, text) = if text.len() <= MAX_MAILBOX_TEXT {
            (u64::from(ok), text.to_string())
        } else {
            let file = answer_file(&self.path, seq);
            match write_private(&file, text) {
                Ok(()) => {
                    *long = Some(file.clone());
                    (if ok { DONE_IN_FILE } else { FAILED_IN_FILE }, file.to_string_lossy().into_owned())
                }
                Err(e) => (0, format!("the answer ({} bytes) does not fit and cannot be written: {e}", text.len())),
            }
        };
        self.page.put(OFF_ANSWER, &text);
        self.page.w64(OFF_OK).store(code, SeqCst);
        self.page.w64(OFF_ANSWERED).store(seq, SeqCst);
        ring(self.page.w32(OFF_ANSWER_BELL));
    }
}

// Where a long answer to request `seq` of the mailbox at `path` goes.
fn answer_file(path: &Path, seq: u64) -> PathBuf {
    let mut name = path.file_name().unwrap_or_default().to_os_string();
    name.push(format!(".answer.{seq}"));
    path.with_file_name(name)
}

fn write_private(file: &Path, text: &str) -> std::io::Result<()> {
    use std::io::Write as _;
    let _ = std::fs::remove_file(file);
    let mut f = OpenOptions::new().write(true).create_new(true).mode(0o600).open(file)?;
    f.write_all(text.as_bytes())
}

fn ring(bell: &AtomicU32) {
    bell.fetch_add(1, SeqCst);
    futex::wake_all(bell);
}

impl Drop for Mailbox {
    fn drop(&mut self) {
        if let Some(left) = self.long.lock().unwrap_or_else(|e| e.into_inner()).take() {
            let _ = std::fs::remove_file(left);
        }
        let _ = std::fs::remove_file(&self.path);
    }
}

/// Why a request could not be made or answered.
#[derive(Debug)]
pub enum MailboxError {
    /// Nobody keeps a mailbox there (no daemon).
    Nobody,
    /// Its owner is gone.
    Dead,
    /// Somebody else is asking, for longer than we could wait.
    Busy,
    /// No answer in time.
    Timeout,
    /// The request is longer than a mailbox holds.
    TooLong,
}

impl std::fmt::Display for MailboxError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Nobody => write!(f, "no daemon keeps a mailbox here"),
            Self::Dead => write!(f, "the daemon is gone"),
            Self::Busy => write!(f, "somebody else is asking the daemon something"),
            Self::Timeout => write!(f, "the daemon did not answer in time"),
            Self::TooLong => write!(f, "a request is at most {MAX_MAILBOX_TEXT} bytes"),
        }
    }
}

impl std::error::Error for MailboxError {}

/// Leaves `request` in the mailbox at `path` and waits for the answer, `timeout` at most:
/// `Ok(text)` if it was done, `Err(reason)` if not.
pub fn ask(
    path: &Path,
    request: &str,
    timeout: Duration,
) -> std::result::Result<std::result::Result<String, String>, MailboxError> {
    if request.len() > MAX_MAILBOX_TEXT {
        return Err(MailboxError::TooLong);
    }
    let file = OpenOptions::new().read(true).write(true).open(path).map_err(|_| MailboxError::Nobody)?;
    if file.metadata().map_err(|_| MailboxError::Nobody)?.len() < SIZE as u64 {
        return Err(MailboxError::Nobody);
    }
    let page = Page { map: Map::new(&file, SIZE, true).map_err(|_| MailboxError::Nobody)? };
    if page.w32(OFF_MAGIC).load(SeqCst) != MAGIC || page.w32(OFF_VERSION).load(SeqCst) != VERSION {
        return Err(MailboxError::Nobody);
    }
    let owner = u32::try_from(page.w64(OFF_PID).load(SeqCst)).unwrap_or(0);
    let start = page.w64(OFF_START).load(SeqCst);
    let alive = || proc::is_alive(owner, start);
    if !alive() {
        return Err(MailboxError::Dead);
    }
    let deadline = Instant::now() + timeout;
    let pause = Duration::from_micros(200);
    let me = proc::own_pid();
    let token = (u64::from(me) << 32) | (proc::start_time(me).unwrap_or(1) & 0xffff_ffff).max(1);
    let claim = page.w64(OFF_CLAIM);
    loop {
        match claim.compare_exchange(0, token, SeqCst, SeqCst) {
            Ok(_) => break,
            Err(holder) => {
                // A holder that died is not waited for.
                let pid = (holder >> 32) as u32;
                let gone =
                    proc::start_time(pid).map_or(true, |start| (start & 0xffff_ffff).max(1) != holder & 0xffff_ffff);
                if gone && claim.compare_exchange(holder, token, SeqCst, SeqCst).is_ok() {
                    break;
                }
            }
        }
        if !alive() {
            return Err(MailboxError::Dead);
        }
        if Instant::now() >= deadline {
            return Err(MailboxError::Busy);
        }
        std::thread::sleep(pause);
    }
    // Numbers only go up: what a requester that died left is not ours.
    let seq = page.w64(OFF_NEXT).fetch_add(1, SeqCst) + 1;
    page.w64(OFF_ASKED).store(WRITING, SeqCst);
    page.put(OFF_REQUEST, request);
    page.w64(OFF_ASKED).store(seq, SeqCst);
    ring(page.w32(OFF_ASK_BELL));
    let bell = page.w32(OFF_ANSWER_BELL);
    let outcome = loop {
        let rung = bell.load(SeqCst);
        if page.w64(OFF_ANSWERED).load(SeqCst) == seq {
            let text = page.get(OFF_ANSWER);
            break Ok(match page.w64(OFF_OK).load(SeqCst) {
                DONE => Ok(text),
                code @ (DONE_IN_FILE | FAILED_IN_FILE) => {
                    // Only the file of this answer, next to the mailbox: nothing else is read.
                    let file = answer_file(path, seq);
                    let read = if Path::new(&text) == file {
                        std::fs::read_to_string(&file).map_err(|e| format!("cannot read the answer: {e}"))
                    } else {
                        Err("the answer names a file that is not its own".to_string())
                    };
                    let _ = std::fs::remove_file(&file);
                    match read {
                        Ok(whole) if code == DONE_IN_FILE => Ok(whole),
                        Ok(whole) => Err(whole),
                        Err(e) => Err(e),
                    }
                }
                _ => Err(text),
            });
        }
        if !alive() {
            break Err(MailboxError::Dead);
        }
        let left = deadline.saturating_duration_since(Instant::now());
        if left.is_zero() {
            break Err(MailboxError::Timeout);
        }
        if futex::wait(bell, rung, left.min(ANSWER_LOOK)).is_err() {
            std::thread::sleep(pause);
        }
    };
    let _ = claim.compare_exchange(token, 0, SeqCst, SeqCst);
    outcome
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    fn path(what: &str) -> PathBuf {
        std::env::temp_dir().join(format!("crom-mailbox-{what}-{}", std::process::id()))
    }

    #[test]
    fn an_answer_longer_than_the_mailbox_comes_whole_and_leaves_nothing_behind() {
        let p = path("long");
        let mb = Arc::new(Mailbox::create(&p).unwrap());
        let owner = mb.clone();
        let stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let s = stop.clone();
        // The picture of a robot: hundreds of kilobytes.
        let big = |n: usize| (0..n).map(|i| char::from(b'a' + (i % 26) as u8)).collect::<String>();
        let worker = std::thread::spawn(move || {
            while !s.load(SeqCst) {
                if let Some((seq, text)) = owner.wait(Duration::from_millis(20)) {
                    let (ok, n) = match text.strip_prefix("fail ") {
                        Some(n) => (false, n.parse().unwrap()),
                        None => (true, text.parse().unwrap()),
                    };
                    owner.answer(seq, ok, &big(n));
                }
            }
        });
        for n in [MAX_MAILBOX_TEXT, MAX_MAILBOX_TEXT + 1, 3 * MAX_MAILBOX_TEXT + 5, 1 << 20] {
            assert_eq!(ask(&p, &n.to_string(), Duration::from_secs(5)).unwrap(), Ok(big(n)), "{n}");
        }
        let n = MAX_MAILBOX_TEXT * 2;
        assert_eq!(ask(&p, &format!("fail {n}"), Duration::from_secs(5)).unwrap(), Err(big(n)));
        let leftovers = || {
            std::fs::read_dir(p.parent().unwrap())
                .unwrap()
                .filter_map(|e| e.ok())
                .filter(|e| {
                    e.file_name()
                        .to_string_lossy()
                        .starts_with(&format!("{}.answer.", p.file_name().unwrap().to_string_lossy()))
                })
                .count()
        };
        assert_eq!(leftovers(), 0, "the requester removes what it read");
        stop.store(true, SeqCst);
        worker.join().unwrap();
        // A requester that gave up: its long answer is gone at the next one, or with the mailbox.
        assert!(matches!(ask(&p, "x", Duration::from_millis(50)), Err(MailboxError::Timeout)));
        let (seq, _) = mb.take().unwrap();
        mb.answer(seq, true, &big(MAX_MAILBOX_TEXT + 10));
        assert_eq!(leftovers(), 1);
        drop(mb);
        assert_eq!(leftovers(), 0, "nothing stays after the owner");
    }

    #[test]
    fn a_request_is_answered_by_the_owner_with_texts_of_every_length() {
        let p = path("answer");
        let mb = Arc::new(Mailbox::create(&p).unwrap());
        assert_eq!(mb.take(), None);
        let owner = mb.clone();
        let stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let s = stop.clone();
        let worker = std::thread::spawn(move || {
            while !s.load(SeqCst) {
                if let Some((seq, text)) = owner.take() {
                    match text.strip_prefix("fail ") {
                        Some(why) => owner.answer(seq, false, why),
                        None => owner.answer(seq, true, &text.to_uppercase()),
                    }
                }
                std::thread::sleep(Duration::from_millis(1));
            }
        });
        for n in [0, 1, 7, 8, 9, 1000, MAX_MAILBOX_TEXT] {
            let text = "a".repeat(n);
            assert_eq!(ask(&p, &text, Duration::from_secs(5)).unwrap(), Ok("A".repeat(n)), "{n}");
        }
        assert_eq!(ask(&p, "fail no such thing", Duration::from_secs(5)).unwrap(), Err("no such thing".into()));
        assert!(matches!(
            ask(&p, &"a".repeat(MAX_MAILBOX_TEXT + 1), Duration::from_secs(1)),
            Err(MailboxError::TooLong)
        ));
        // Several requesters at once: one at a time, each gets its own answer.
        let askers: Vec<_> = (0..8)
            .map(|i| {
                let p = p.clone();
                std::thread::spawn(move || ask(&p, &format!("r{i}"), Duration::from_secs(10)).unwrap())
            })
            .collect();
        for (i, a) in askers.into_iter().enumerate() {
            assert_eq!(a.join().unwrap(), Ok(format!("R{i}")));
        }
        stop.store(true, SeqCst);
        worker.join().unwrap();
        // Nobody answering: no answer in time.
        let started = Instant::now();
        assert!(matches!(ask(&p, "x", Duration::from_millis(100)), Err(MailboxError::Timeout)));
        assert!(started.elapsed() >= Duration::from_millis(100));
        // The next request is not mistaken for the one given up on.
        let (seq, text) = mb.take().unwrap();
        assert_eq!(text, "x");
        mb.answer(seq, true, "late");
        drop(mb);
        assert!(!p.exists(), "the file goes with its owner");
        assert!(matches!(ask(&p, "x", Duration::from_millis(10)), Err(MailboxError::Nobody)));
        std::fs::write(&p, b"not a mailbox").unwrap();
        assert!(matches!(ask(&p, "x", Duration::from_millis(10)), Err(MailboxError::Nobody)));
        let _ = std::fs::remove_file(&p);
    }

    #[test]
    fn a_request_being_written_is_not_read_and_one_left_half_written_does_not_stop_the_next() {
        let p = path("writing");
        let mb = Mailbox::create(&p).unwrap();
        // A requester that died while writing.
        mb.page.w64(OFF_NEXT).store(4, SeqCst);
        mb.page.w64(OFF_ASKED).store(WRITING, SeqCst);
        mb.page.put(OFF_REQUEST, "half");
        assert_eq!(mb.take(), None);
        let asker = {
            let p = p.clone();
            std::thread::spawn(move || ask(&p, "whole", Duration::from_secs(5)).unwrap())
        };
        let (seq, text) = loop {
            if let Some(found) = mb.take() {
                break found;
            }
            std::thread::sleep(Duration::from_millis(1));
        };
        assert_eq!((seq, text.as_str()), (5, "whole"));
        mb.answer(seq, true, "ok");
        assert_eq!(asker.join().unwrap(), Ok("ok".into()));
        drop(mb);
    }

    #[test]
    fn the_owner_sleeps_until_a_request_rings_and_each_side_rings_its_bell() {
        let p = path("bell");
        let mb = Arc::new(Mailbox::create(&p).unwrap());
        // Nothing asked: the whole wait, then nothing.
        let started = Instant::now();
        assert_eq!(mb.wait(Duration::from_millis(100)), None);
        assert!(started.elapsed() >= Duration::from_millis(100));
        assert_eq!(mb.wait(Duration::ZERO), None);
        // Asleep for a minute at most, woken by the request: answered long before.
        let owner = mb.clone();
        let worker = std::thread::spawn(move || {
            for _ in 0..3 {
                let (seq, text) = owner.wait(Duration::from_secs(60)).expect("woken by a request");
                owner.answer(seq, true, &text.to_uppercase());
            }
        });
        let started = Instant::now();
        for word in ["a", "b", "c"] {
            assert_eq!(ask(&p, word, Duration::from_secs(30)).unwrap(), Ok(word.to_uppercase()));
        }
        assert!(started.elapsed() < Duration::from_secs(20), "the bell woke the owner");
        worker.join().unwrap();
        assert_eq!(mb.page.w32(OFF_ASK_BELL).load(SeqCst), 3);
        assert_eq!(mb.page.w32(OFF_ANSWER_BELL).load(SeqCst), 3);
        drop(mb);
    }

    #[test]
    fn a_requester_or_an_owner_that_does_not_ring_is_still_heard() {
        let p = path("silent");
        let mb = Arc::new(Mailbox::create(&p).unwrap());
        // An older requester: the request is there, no bell. Seen by the end of the wait.
        mb.page.w64(OFF_NEXT).store(1, SeqCst);
        mb.page.put(OFF_REQUEST, "old");
        mb.page.w64(OFF_ASKED).store(1, SeqCst);
        assert_eq!(mb.wait(Duration::from_millis(200)), Some((1, "old".to_string())));
        assert_eq!(mb.page.w32(OFF_ASK_BELL).load(SeqCst), 0);
        // An older owner: it answers without ringing; the requester looks again by itself.
        let owner = mb.clone();
        let worker = std::thread::spawn(move || loop {
            if let Some((seq, text)) = owner.take() {
                owner.page.put(OFF_ANSWER, &format!("re {text}"));
                owner.page.w64(OFF_OK).store(1, SeqCst);
                owner.page.w64(OFF_ANSWERED).store(seq, SeqCst);
                break;
            }
            std::thread::sleep(Duration::from_millis(1));
        });
        assert_eq!(ask(&p, "new", Duration::from_secs(10)).unwrap(), Ok("re new".into()));
        worker.join().unwrap();
        assert_eq!(mb.page.w32(OFF_ANSWER_BELL).load(SeqCst), 0);
        drop(mb);
    }

    #[test]
    fn a_requester_that_died_holding_it_does_not_block_it_and_a_dead_owner_is_said() {
        let p = path("dead");
        let mb = Mailbox::create(&p).unwrap();
        mb.page.w64(OFF_CLAIM).store((0x7fff_ffffu64 << 32) | 1, SeqCst);
        // Taken over; no answer, but not busy.
        assert!(matches!(ask(&p, "x", Duration::from_millis(50)), Err(MailboxError::Timeout)));
        // An owner whose process is gone.
        mb.page.w64(OFF_PID).store(0x7fff_fffe, SeqCst);
        assert!(matches!(ask(&p, "x", Duration::from_millis(50)), Err(MailboxError::Dead)));
        drop(mb);
    }
}
