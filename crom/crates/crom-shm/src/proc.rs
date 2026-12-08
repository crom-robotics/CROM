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

//! Process identity, clocks and file names.

use std::io::Read;
use std::path::{Path, PathBuf};

use crate::error::{Error, Result};
use crate::layout::MAX_NAME_LEN;

/// Start time of process `pid` (clock ticks since boot); `None` if it is gone.
pub(crate) fn start_time(pid: u32) -> Option<u64> {
    // A process reads its own through the file of its main thread: the same value, and one
    // that an emulator (qemu-user, running an arm64 robot here) does not make up. qemu
    // answers for `/proc/<own pid>/stat`, a clock tick off half of the times, and the
    // process would look dead to the others.
    let path = if pid == own_pid() { format!("/proc/{pid}/task/{pid}/stat") } else { format!("/proc/{pid}/stat") };
    let stat = std::fs::read_to_string(path).ok()?;
    parse_stat(&stat)
}

/// Extracts the start time from a `/proc/<pid>/stat` line; zombies count as gone.
pub(crate) fn parse_stat(stat: &str) -> Option<u64> {
    // The command name may contain spaces and parentheses: skip to the last ')'.
    let rest = &stat[stat.rfind(')')? + 1..];
    let mut fields = rest.split_ascii_whitespace();
    let state = fields.next()?;
    if state == "Z" || state == "X" || state == "x" {
        return None;
    }
    // starttime is field 22; `state` was field 3.
    fields.nth(18)?.parse().ok()
}

/// Pid of this process.
pub(crate) fn own_pid() -> u32 {
    std::process::id()
}

/// Whether the process identified by (`pid`, `start`) is still running.
pub(crate) fn is_alive(pid: u32, start: u64) -> bool {
    start_time(pid) == Some(start)
}

/// Monotonic clock in nanoseconds.
pub(crate) fn monotonic_ns() -> u64 {
    let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    // SAFETY: ts is a valid out pointer; CLOCK_MONOTONIC always exists.
    unsafe {
        libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts);
    }
    (ts.tv_sec as u64) * 1_000_000_000 + ts.tv_nsec as u64
}

/// Random value naming one incarnation of a slot.
pub(crate) fn nonce() -> u64 {
    let mut bytes = [0u8; 8];
    let random = std::fs::File::open("/dev/urandom").and_then(|mut f| f.read_exact(&mut bytes));
    if random.is_ok() {
        u64::from_le_bytes(bytes)
    } else {
        monotonic_ns() ^ (u64::from(own_pid()) << 32)
    }
}

/// File names of one slot inside a base directory.
#[derive(Clone, Debug)]
pub(crate) struct Paths {
    base: PathBuf,
    encoded: String,
}

impl Paths {
    /// Validates `name` and builds the paths of its slot.
    pub fn new(base: &Path, name: &str) -> Result<Self> {
        Ok(Self { base: base.to_path_buf(), encoded: encode_name(name)? })
    }

    /// Base directory.
    pub fn base(&self) -> &Path {
        &self.base
    }

    /// Prefix shared by every file of the slot (and by no other slot).
    pub fn prefix(&self) -> String {
        format!("{}.", self.encoded)
    }

    /// Data segment.
    pub fn data(&self) -> PathBuf {
        self.base.join(format!("{}.data", self.encoded))
    }

    /// Data segment while it is being initialised.
    pub fn tmp(&self, nonce: u64) -> PathBuf {
        self.base.join(format!("{}.{nonce:016x}.tmp", self.encoded))
    }

    /// Registry segment.
    pub fn registry(&self, nonce: u64) -> PathBuf {
        self.base.join(format!("{}.{nonce:016x}.reg", self.encoded))
    }

    /// Hazard segment of reader `id`.
    pub fn hazard(&self, nonce: u64, id: u64) -> PathBuf {
        self.base.join(format!("{}.{nonce:016x}.h{id}", self.encoded))
    }
}

/// Encodes a slot name as a file name stem without '.' or '/'.
pub(crate) fn encode_name(name: &str) -> Result<String> {
    if name.is_empty() || name.len() > MAX_NAME_LEN || name.bytes().any(|b| b == 0) {
        return Err(Error::InvalidName);
    }
    let mut out = String::with_capacity(name.len());
    for byte in name.bytes() {
        if byte.is_ascii_alphanumeric() || byte == b'_' || byte == b'-' {
            out.push(byte as char);
        } else {
            out.push_str(&format!("%{byte:02X}"));
        }
    }
    // Leave room for the suffixes within the 255-byte file name limit.
    if out.len() > 200 {
        return Err(Error::InvalidName);
    }
    Ok(out)
}
