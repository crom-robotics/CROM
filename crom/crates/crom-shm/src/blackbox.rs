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

//! The ring of the black box of a domain (D-109), in its shared memory: the components and
//! the daemon write records into it without waiting and without system calls; only the
//! daemon reads it, to copy it to disk. A word of the header counts the important records,
//! for the daemon to sleep on until one comes ([`BoxRing::alarm`] wakes it, between cycles).

use crate::boxring::{self, Head, Read, Words};
use crate::error::{Error, Result};
use crate::map::Map;
use std::fs::OpenOptions;
use std::os::unix::fs::{OpenOptionsExt, PermissionsExt};
use std::path::Path;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering::SeqCst};
use std::time::Duration;

const FILE: &str = crate::names::BLACKBOX;
const MAGIC: u64 = 0x5842_4d4f_5243; // "CROMBX"
pub(crate) const VERSION: u64 = 1;
// The header: magic, version, capacity (words), cursor, important, archived up to.
const OFF_MAGIC: usize = 0;
const OFF_VERSION: usize = 8;
const OFF_CAPACITY: usize = 16;
const OFF_CURSOR: usize = 24;
const OFF_IMPORTANT: usize = 32;
const OFF_ARCHIVED: usize = 40;
const RING: usize = 64;
/// The ring when nothing says otherwise: 2 MiB, some seconds of everything.
pub const DEFAULT_RING_BYTES: usize = 2 << 20;

/// The ring of a domain, open.
pub struct BoxRing {
    map: Map,
    capacity: u64,
}

impl std::fmt::Debug for BoxRing {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("BoxRing").field("capacity", &self.capacity).finish_non_exhaustive()
    }
}

struct Ring<'a>(&'a BoxRing);

impl Words for Ring<'_> {
    fn count(&self) -> u64 {
        self.0.capacity
    }
    fn word(&self, i: u64) -> &AtomicU64 {
        self.0.map.word64(RING + 8 * i as usize)
    }
}

impl BoxRing {
    /// Opens the ring of the domain at `base`, made with `bytes` of room if it is not there
    /// (a ring already there keeps its size). Its pages are touched here, not when written.
    pub fn open(base: &Path, bytes: usize) -> Result<BoxRing> {
        Self::open_named(base, FILE, bytes)
    }

    /// A ring of the same kind in another file of the domain: the audit of who did what
    /// (D-140) is one.
    pub fn open_named(base: &Path, file: &str, bytes: usize) -> Result<BoxRing> {
        std::fs::create_dir_all(base).map_err(Error::Io)?;
        let path = base.join(file);
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .mode(0o600)
            .open(&path)
            .map_err(Error::Io)?;
        let _ = file.set_permissions(std::fs::Permissions::from_mode(0o600));
        let words = (bytes.max(64 * 1024) / 8) as u64;
        let size = file.metadata().map_err(Error::Io)?.len();
        let size = if size < RING as u64 + 8 {
            let size = RING as u64 + words * 8;
            crate::map::reserve(&file, size).map_err(Error::Io)?;
            size
        } else {
            size
        };
        let map =
            Map::new(&file, usize::try_from(size).map_err(|_| Error::Io(std::io::Error::other("too large")))?, true)?;
        let capacity = (size - RING as u64) / 8;
        // Made now, or by another at the same time: whoever finds no magic writes the header.
        if map.word64(OFF_MAGIC).load(SeqCst) != MAGIC {
            map.word64(OFF_CAPACITY).store(capacity, SeqCst);
            map.word64(OFF_VERSION).store(VERSION, SeqCst);
            map.word64(OFF_MAGIC).store(MAGIC, SeqCst);
        }
        if map.word64(OFF_VERSION).load(SeqCst) != VERSION || map.word64(OFF_CAPACITY).load(SeqCst) != capacity {
            return Err(Error::Io(std::io::Error::other(format!(
                "{} is not a ring of records of this version",
                path.display()
            ))));
        }
        let ring = BoxRing { map, capacity };
        // Touched now: writing a record later is never a first touch of a page.
        for i in (0..capacity).step_by(512) {
            ring.words().word(i).fetch_add(0, SeqCst);
        }
        Ok(ring)
    }

    fn words(&self) -> Ring<'_> {
        Ring(self)
    }

    fn cursor_word(&self) -> &AtomicU64 {
        self.map.word64(OFF_CURSOR)
    }

    fn important_word(&self) -> &AtomicU32 {
        self.map.word32(OFF_IMPORTANT)
    }

    /// Writes a record of `head` and `bytes`; if `important`, counts it for the daemon (who
    /// is woken only by [`BoxRing::alarm`]). Memory only: no system call, no allocation,
    /// never waits.
    pub fn append(&self, head: &Head, bytes: &[u8], important: bool) -> u64 {
        let position = boxring::append(self.cursor_word(), &self.words(), head, bytes);
        if important {
            self.important_word().fetch_add(1, SeqCst);
        }
        position
    }

    /// Wakes the daemon if it sleeps on the important records: a system call, for between
    /// cycles, never inside a step.
    pub fn alarm(&self) {
        crate::futex::wake_all(self.important_word());
    }

    /// How many important records were written so far.
    pub fn important(&self) -> u32 {
        self.important_word().load(SeqCst)
    }

    /// Sleeps until the count of important records is not `seen` any more, for at most
    /// `timeout`.
    pub fn wait_important(&self, seen: u32, timeout: Duration) {
        let _ = crate::futex::wait(self.important_word(), seen, timeout);
    }

    /// Up to where the daemon has it on disk: where it goes on after starting again.
    pub fn archived(&self) -> u64 {
        self.map.word64(OFF_ARCHIVED).load(SeqCst)
    }

    /// The daemon has everything before `position` on disk.
    pub fn set_archived(&self, position: u64) {
        self.map.word64(OFF_ARCHIVED).store(position, SeqCst);
    }

    /// Whether there is a ring in the domain at `base` (somebody turned it on).
    pub fn exists(base: &Path) -> bool {
        base.join(FILE).exists()
    }

    /// Whether the ring of another file of the domain is there.
    pub fn exists_named(base: &Path, file: &str) -> bool {
        base.join(file).exists()
    }

    /// Takes the ring of the domain at `base` away (it was turned off); open maps stay valid.
    pub fn remove(base: &Path) -> std::io::Result<()> {
        match std::fs::remove_file(base.join(FILE)) {
            Err(e) if e.kind() != std::io::ErrorKind::NotFound => Err(e),
            _ => Ok(()),
        }
    }

    /// The cursor: where the next record goes.
    pub fn cursor(&self) -> u64 {
        self.cursor_word().load(SeqCst)
    }

    /// How many words the ring has.
    pub fn capacity(&self) -> u64 {
        self.capacity
    }

    /// The record at `position`.
    pub fn read(&self, position: u64) -> Read {
        boxring::read(self.cursor_word(), &self.words(), position)
    }

    /// The first good record from `position` on.
    pub fn resync(&self, position: u64) -> Option<u64> {
        boxring::resync(self.cursor_word(), &self.words(), position)
    }
}
