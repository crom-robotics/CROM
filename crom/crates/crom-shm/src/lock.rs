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

//! An exclusive lock between processes, held for as long as its owner lives.
//!
//! The kernel releases it when the process ends, however it ends: there is no stale
//! lock to clean up after a crash, and no way for two processes to hold it at once.

// The lock is a write lock on the whole file that belongs to the open file (OFD): another
// open file of the same process does not get it, and it goes away when the last copy of the
// handle is closed.
use crate::sys::{is_locked, lock, try_lock};
use std::fs::{File, OpenOptions};
use std::io;
use std::os::unix::fs::OpenOptionsExt;
use std::path::Path;

/// A lock on a file, released when dropped or when the process ends.
#[derive(Debug)]
pub struct FileLock {
    _file: File,
}

fn open(path: &Path) -> io::Result<File> {
    // Never truncated: the file may be locked by somebody else right now.
    OpenOptions::new().read(true).write(true).create(true).truncate(false).mode(0o600).open(path)
}

impl FileLock {
    /// Takes the lock on `path` (created if missing). `None` if another process, or
    /// another handle of this one, holds it.
    pub fn try_acquire(path: &Path) -> io::Result<Option<Self>> {
        let file = open(path)?;
        Ok(try_lock(&file)?.then_some(FileLock { _file: file }))
    }

    /// Takes the lock on `path` (created if missing), waiting in the kernel while another
    /// process, or another handle of this one, holds it: woken when it is let go (D-188).
    pub fn acquire(path: &Path) -> io::Result<Self> {
        let file = open(path)?;
        lock(&file)?;
        Ok(FileLock { _file: file })
    }

    /// Whether somebody holds the lock on `path` right now. A file that does not
    /// exist is held by nobody; it is not created.
    pub fn is_held(path: &Path) -> io::Result<bool> {
        let file = match OpenOptions::new().read(true).write(true).open(path) {
            Ok(file) => file,
            Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(false),
            Err(e) => return Err(e),
        };
        is_locked(&file)
    }
}
