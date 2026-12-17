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

//! The faults declared in a domain (D-106): a page of text that `crom fault` writes and
//! the components that accept faults read. One writer at a time (a lock beside it); the
//! readers take a consistent copy under a seqlock, only when the faults epoch of the
//! domain (`Epoch::faults`) says it changed.

use crate::error::{Error, Result};
use crate::lock::FileLock;
use crate::map::Map;
use std::fs::OpenOptions;
use std::os::unix::fs::{OpenOptionsExt, PermissionsExt};
use std::path::Path;
use std::sync::atomic::Ordering::SeqCst;

const FAULTS_FILE: &str = crate::names::FAULTS;
const FAULTS_LOCK: &str = crate::names::FAULTS_LOCK;
const SIZE: usize = 8192;
// Even when stable, odd while written.
const SEQ: usize = 0;
const LEN: usize = 8;
const TEXT: usize = 64;
/// The most text the page holds.
pub const FAULTS_CAPACITY: usize = SIZE - TEXT;

fn open(base: &Path, writable: bool) -> Result<Map> {
    std::fs::create_dir_all(base).map_err(Error::Io)?;
    let path = base.join(FAULTS_FILE);
    // Never truncated: readers may have it open. A page of zeroes says no faults.
    let file = OpenOptions::new()
        .read(true)
        .write(true)
        .create(true)
        .truncate(false)
        .mode(0o600)
        .open(&path)
        .map_err(Error::Io)?;
    let _ = file.set_permissions(std::fs::Permissions::from_mode(0o600));
    if file.metadata().map_err(Error::Io)?.len() < SIZE as u64 {
        crate::map::reserve(&file, SIZE as u64).map_err(Error::Io)?;
    }
    Ok(Map::new(&file, SIZE, writable)?)
}

/// The page of a component that reads it.
pub struct FaultsReader {
    map: Map,
}

impl std::fmt::Debug for FaultsReader {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("FaultsReader").finish_non_exhaustive()
    }
}

impl FaultsReader {
    /// Opens the page of the domain at `base` (made if missing).
    pub fn open(base: &Path) -> Result<Self> {
        Ok(FaultsReader { map: open(base, true)? })
    }

    /// What the page says, whole: retried while it is being written (rare and short).
    pub fn read(&self) -> String {
        loop {
            let before = self.map.word64(SEQ).load(SeqCst);
            if before & 1 == 0 {
                let len = usize::try_from(self.map.word64(LEN).load(SeqCst)).unwrap_or(0).min(FAULTS_CAPACITY);
                let mut text = vec![0u8; len];
                self.map.get_text(TEXT, &mut text);
                if self.map.word64(SEQ).load(SeqCst) == before {
                    return String::from_utf8_lossy(&text).into_owned();
                }
            }
            std::hint::spin_loop();
        }
    }
}

/// Writes the faults of the domain at `base` (whole: what was there goes), and rings the
/// faults epoch so that the components look. Too much text is refused.
pub fn write(base: &Path, text: &str) -> Result<()> {
    if text.len() > FAULTS_CAPACITY {
        return Err(Error::Io(std::io::Error::other(format!(
            "the faults take {} bytes, more than the {FAULTS_CAPACITY} of their page",
            text.len()
        ))));
    }
    std::fs::create_dir_all(base).map_err(Error::Io)?;
    // One writer at a time; another `crom fault` writing now takes a moment.
    let lock = base.join(FAULTS_LOCK);
    let until = std::time::Instant::now() + std::time::Duration::from_secs(2);
    let _held = loop {
        if let Some(held) = FileLock::try_acquire(&lock).map_err(Error::Io)? {
            break held;
        }
        if std::time::Instant::now() >= until {
            return Err(Error::Io(std::io::Error::other("another crom fault is writing the faults")));
        }
        std::thread::sleep(std::time::Duration::from_millis(5));
    };
    let map = open(base, true)?;
    let seq = map.word64(SEQ);
    let start = seq.load(SeqCst) | 1;
    seq.store(start, SeqCst);
    map.word64(LEN).store(text.len() as u64, SeqCst);
    map.put_text(TEXT, text.as_bytes());
    seq.store(start.wrapping_add(1), SeqCst);
    crate::topic::Epoch::open(base)?.bump_faults();
    Ok(())
}

/// What the page of the domain at `base` says now (for `crom fault list`).
pub fn read(base: &Path) -> Result<String> {
    Ok(FaultsReader::open(base)?.read())
}
