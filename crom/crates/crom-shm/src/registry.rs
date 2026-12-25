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

//! Reader registry: the control segment where readers announce themselves.
//!
//! It is the only memory writable by every participant. In the final design
//! `cromd` mediates registration; this segment is the F0 stand-in.

use std::fs::{File, OpenOptions};
use std::os::unix::fs::{OpenOptionsExt, PermissionsExt};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, AtomicU64};
use std::sync::atomic::Ordering::SeqCst;

use crate::error::{Error, Result};
use crate::layout::{
    ack_offset, entry_id, entry_pid, entry_state, entry_word, registry_size, DataHeader, RegEntry, RegHeader, DATA_MAGIC,
    ENTRY_ACTIVE, ENTRY_CLAIMING, ENTRY_FREE, ENTRY_WATCHING, HEADER_SIZE, MAX_ID, MAX_PID, REG_HEADER_SIZE, REG_MAGIC,
    VERSION,
};
use crate::map::Map;
use crate::proc::{self, Paths};

/// A mapped registry segment.
pub(crate) struct Registry {
    map: Map,
    max_readers: u32,
    // The directory of its domain: a change of its readers is told there (D-170).
    base: PathBuf,
}

// The directory of the domain a registry file is in.
fn base_of(path: &Path) -> PathBuf {
    path.parent().map(Path::to_path_buf).unwrap_or_default()
}

impl Registry {
    /// Creates the registry file of a new slot incarnation.
    pub fn create(path: &Path, max_readers: u32, nonce: u64) -> Result<Self> {
        let size = registry_size(max_readers);
        let file = OpenOptions::new().read(true).write(true).create_new(true).mode(0o600).open(path)?;
        // Readers of this user register here; the mode does not depend on the umask.
        file.set_permissions(std::fs::Permissions::from_mode(0o600))?;
        crate::map::reserve(&file, size as u64)?;
        let mut map = Map::new(&file, size, true)?;
        // Still ours alone: nobody can find the file yet.
        let header = RegHeader {
            magic: REG_MAGIC,
            version: VERSION,
            max_readers,
            nonce,
            generation: AtomicU64::new(0),
            next_id: AtomicU64::new(0),
            acked: AtomicU32::new(0),
        };
        map.write(0, header);
        Ok(Self { map, max_readers, base: base_of(path) })
    }

    /// Opens the registry of the incarnation `nonce`, read-write.
    pub fn open(path: &Path, nonce: u64) -> Result<Self> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;
        let len = usize::try_from(file.metadata()?.len()).map_err(|_| Error::Truncated)?;
        if len < REG_HEADER_SIZE {
            return Err(Error::Truncated);
        }
        let map = Map::new(&file, len, true)?;
        let header = map.view::<RegHeader>(0);
        if header.magic != REG_MAGIC {
            return Err(Error::BadMagic);
        }
        if header.version != VERSION {
            return Err(Error::BadVersion { found: header.version });
        }
        if header.nonce != nonce {
            return Err(Error::Corrupt("registry belongs to another incarnation"));
        }
        let max_readers = header.max_readers;
        if max_readers > crate::layout::MAX_READERS {
            return Err(Error::Corrupt("registry reader count out of range"));
        }
        if registry_size(max_readers) > len {
            return Err(Error::Truncated);
        }
        Ok(Self { map, max_readers, base: base_of(path) })
    }

    fn header(&self) -> &RegHeader {
        self.map.view::<RegHeader>(0)
    }

    /// Entry `index`; must be below `max_readers`.
    pub fn entry(&self, index: u32) -> &RegEntry {
        assert!(index < self.max_readers);
        let offset = REG_HEADER_SIZE + index as usize * std::mem::size_of::<RegEntry>();
        self.map.view::<RegEntry>(offset)
    }

    /// Number of entries.
    pub fn max_readers(&self) -> u32 {
        self.max_readers
    }

    /// Current generation.
    pub fn generation(&self) -> u64 {
        self.header().generation.load(SeqCst)
    }

    /// Announces a registration change to the writer, and to the discoverer of its process,
    /// which takes the reader into the writer's table (D-170).
    pub fn bump(&self) {
        self.header().generation.fetch_add(1, SeqCst);
        if let Ok(epoch) = crate::topic::Epoch::open(&self.base) {
            epoch.bump_readers();
        }
    }

    /// The id of the reader the writer has at entry `index` in its table (D-170): until it
    /// is the reader's own, the reader pins nothing.
    pub fn ack(&self, index: u32) -> &AtomicU64 {
        assert!(index < self.max_readers);
        self.map.word64(ack_offset(self.max_readers, index))
    }

    /// What wakes a reader waiting for its writer to take it (D-170).
    pub fn acked(&self) -> &AtomicU32 {
        &self.header().acked
    }

    /// Says the writer took new readers into its table, waking who waits for it.
    pub fn ring_acked(&self) {
        self.acked().fetch_add(1, SeqCst);
        crate::futex::wake_all(self.acked());
    }

    /// Takes a free entry for this process. Returns (index, word in CLAIMING state).
    pub fn claim(&self, pid: u32) -> Result<(u32, u64)> {
        if pid > MAX_PID {
            return Err(Error::Corrupt("pid out of range"));
        }
        let id = self.header().next_id.fetch_add(1, SeqCst) + 1;
        if id > MAX_ID {
            return Err(Error::Corrupt("reader ids exhausted"));
        }
        let word = entry_word(id, pid, ENTRY_CLAIMING);
        for index in 0..self.max_readers {
            let entry = self.entry(index);
            if entry.word.compare_exchange(ENTRY_FREE, word, SeqCst, SeqCst).is_ok() {
                return Ok((index, word));
            }
        }
        Err(Error::TooManyReaders)
    }

    /// Frees entry `index` if it still holds `word`. Returns whether it did.
    pub fn free(&self, index: u32, word: u64) -> bool {
        let freed = self.entry(index).word.compare_exchange(word, ENTRY_FREE, SeqCst, SeqCst).is_ok();
        if freed {
            self.bump();
        }
        freed
    }
}

/// Opens the data file of a slot just to learn its registry nonce.
fn read_nonce(paths: &Paths) -> Result<u64> {
    let file = File::open(paths.data())?;
    let len = usize::try_from(file.metadata()?.len()).map_err(|_| Error::Truncated)?;
    if len < HEADER_SIZE {
        return Err(Error::Truncated);
    }
    let map = Map::new(&file, HEADER_SIZE, false)?;
    let header = map.view::<DataHeader>(0);
    if header.magic != DATA_MAGIC {
        return Err(Error::BadMagic);
    }
    Ok(header.nonce)
}

/// Frees the registry entries of readers whose process is gone.
///
/// A dead reader keeps its entry and may keep a buffer pinned forever; this
/// releases both. Returns how many entries were reclaimed. This is the job
/// `cromd` does when it sees a process die.
pub fn reclaim_dead_readers(base: &Path, name: &str) -> Result<usize> {
    let paths = Paths::new(base, name)?;
    let nonce = read_nonce(&paths)?;
    let registry = Registry::open(&paths.registry(nonce), nonce)?;
    Ok(free_dead(&registry, &paths, nonce))
}

/// Removes the hazard files of the slots of `topic` whose incarnation is gone (its registry is
/// gone with it): readers that died after their slot closed, which nobody else can find.
/// A live reader of a closed slot loses only the name of its file, which it removes anyway.
/// Returns how many were removed.
pub fn remove_orphan_hazards(base: &Path, topic: &str) -> Result<usize> {
    let prefix = format!("{}%{:02X}", crate::proc::encode_name(topic)?, crate::topic::WRITER_SEPARATOR as u8);
    let entries = match std::fs::read_dir(base) {
        Ok(entries) => entries,
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => return Ok(0),
        Err(err) => return Err(Error::Io(err)),
    };
    let mut removed = 0;
    for entry in entries {
        let name = entry.map_err(Error::Io)?.file_name();
        let Some(name) = name.to_str().filter(|n| n.starts_with(&prefix)) else { continue };
        // `<slot>.<nonce>.h<id>`: an encoded slot has no '.'.
        let mut parts = name.rsplitn(3, '.');
        let (Some(id), Some(nonce), Some(slot)) = (parts.next(), parts.next(), parts.next()) else { continue };
        let is_hazard = id.strip_prefix('h').is_some_and(|d| !d.is_empty() && d.bytes().all(|b| b.is_ascii_digit()));
        if is_hazard
            && !base.join(format!("{slot}.{nonce}.reg")).exists()
            && std::fs::remove_file(base.join(name)).is_ok()
        {
            removed += 1;
        }
    }
    Ok(removed)
}

// Frees the entries of dead readers in `registry` and removes their hazard files.
pub(crate) fn free_dead(registry: &Registry, paths: &Paths, nonce: u64) -> usize {
    let mut reclaimed = 0;
    for index in 0..registry.max_readers() {
        let entry = registry.entry(index);
        let word = entry.word.load(SeqCst);
        let alive = match entry_state(word) {
            ENTRY_FREE => continue,
            // The start time may not be written yet: the pid alone decides.
            ENTRY_CLAIMING => proc::start_time(entry_pid(word)).is_some(),
            ENTRY_ACTIVE | ENTRY_WATCHING => proc::is_alive(entry_pid(word), entry.start.load(SeqCst)),
            _ => false,
        };
        if !alive && registry.free(index, word) {
            // The hazard file may not exist if the reader died while claiming.
            let _ = std::fs::remove_file(paths.hazard(nonce, entry_id(word)));
            reclaimed += 1;
        }
    }
    reclaimed
}
