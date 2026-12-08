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

use std::fs::{File, OpenOptions};
use std::io;
use std::os::unix::fs::OpenOptionsExt;
use std::os::unix::io::AsRawFd;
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

// A write lock on the whole file, owned by the open file and not by the process
// (an "open file description" lock): two handles exclude each other also inside one
// process, and it goes away when the last copy of the handle is closed.
fn whole_file() -> libc::flock {
    // SAFETY: flock is plain data; all zeroes is a valid value (and l_pid must be zero).
    let mut lock: libc::flock = unsafe { std::mem::zeroed() };
    lock.l_type = libc::F_WRLCK as _;
    lock.l_whence = libc::SEEK_SET as _;
    lock
}

fn try_lock(file: &File) -> io::Result<bool> {
    let lock = whole_file();
    // SAFETY: fcntl on a descriptor this process owns, with a valid pointer to a lock.
    if unsafe { libc::fcntl(file.as_raw_fd(), libc::F_OFD_SETLK, &lock) } == 0 {
        return Ok(true);
    }
    let err = io::Error::last_os_error();
    match err.raw_os_error() {
        Some(libc::EAGAIN) | Some(libc::EACCES) => Ok(false),
        // Interrupted by a signal: not taken, and not an error either.
        Some(libc::EINTR) => Ok(false),
        _ => Err(err),
    }
}

// Whether somebody else holds it. Nothing is taken: asking never gets in the way of
// whoever is acquiring it at the same time.
fn is_locked(file: &File) -> io::Result<bool> {
    let mut lock = whole_file();
    // SAFETY: as above; the kernel writes the answer into `lock`.
    if unsafe { libc::fcntl(file.as_raw_fd(), libc::F_OFD_GETLK, &mut lock) } != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(i32::from(lock.l_type) != libc::F_UNLCK)
}

impl FileLock {
    /// Takes the lock on `path` (created if missing). `None` if another process, or
    /// another handle of this one, holds it.
    pub fn try_acquire(path: &Path) -> io::Result<Option<Self>> {
        let file = open(path)?;
        Ok(try_lock(&file)?.then_some(FileLock { _file: file }))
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
