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

use crate::error::{Error, Result};
use crate::map::Map;
use crate::proc;
use std::fs::OpenOptions;
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering::SeqCst};
use std::time::{Duration, Instant};

const MAGIC: u32 = 0x424d_5243; // "CRMB"
const VERSION: u32 = 1;

/// Longest request, and longest answer, in bytes.
pub const MAX_MAILBOX_TEXT: usize = 64 * 1024;

const OFF_MAGIC: usize = 0;
const OFF_VERSION: usize = 4;
const OFF_PID: usize = 8;
const OFF_START: usize = 16;
const OFF_CLAIM: usize = 24;
const OFF_ASKED: usize = 32;
const OFF_ANSWERED: usize = 40;
const OFF_OK: usize = 48;
const OFF_NEXT: usize = 56;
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
        // SAFETY: inside the mapping, aligned, and only used atomically.
        unsafe { self.map.at::<AtomicU32>(offset) }
    }

    fn w64(&self, offset: usize) -> &AtomicU64 {
        // SAFETY: inside the mapping, aligned, and only used atomically.
        unsafe { self.map.at::<AtomicU64>(offset) }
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
}

impl std::fmt::Debug for Mailbox {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Mailbox").field("path", &self.path).finish()
    }
}

// SAFETY: once created, the page is only read and written through atomics.
unsafe impl Sync for Mailbox {}
// SAFETY: as above; the mapping is not tied to a thread.
unsafe impl Send for Mailbox {}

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
        let mailbox = Mailbox { page: Page { map }, path: path.to_path_buf(), taken: AtomicU64::new(0) };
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

    /// Answers request `seq`: done, or failed with the reason in `text`.
    pub fn answer(&self, seq: u64, ok: bool, text: &str) {
        self.page.put(OFF_ANSWER, text);
        self.page.w64(OFF_OK).store(u64::from(ok), SeqCst);
        self.page.w64(OFF_ANSWERED).store(seq, SeqCst);
    }
}

impl Drop for Mailbox {
    fn drop(&mut self) {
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
    let outcome = loop {
        if page.w64(OFF_ANSWERED).load(SeqCst) == seq {
            let text = page.get(OFF_ANSWER);
            break Ok(if page.w64(OFF_OK).load(SeqCst) == 1 { Ok(text) } else { Err(text) });
        }
        if !alive() {
            break Err(MailboxError::Dead);
        }
        if Instant::now() >= deadline {
            break Err(MailboxError::Timeout);
        }
        std::thread::sleep(pause);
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
