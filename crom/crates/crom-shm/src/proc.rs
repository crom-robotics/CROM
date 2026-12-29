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
    // On the stack, path and text: looking reserves nothing (it is done between messages).
    use std::io::{Read, Write};
    let mut path = [0u8; 64];
    let len = {
        let mut cursor = std::io::Cursor::new(&mut path[..]);
        let written = if pid == own_pid() {
            write!(cursor, "/proc/{pid}/task/{pid}/stat")
        } else {
            write!(cursor, "/proc/{pid}/stat")
        };
        written.ok()?;
        usize::try_from(cursor.position()).ok()?
    };
    let path = std::str::from_utf8(path.get(..len)?).ok()?;
    let mut file = std::fs::File::open(path).ok()?;
    // The start time is the 22nd field: well inside the first few hundred bytes.
    let mut stat = [0u8; 4096];
    let mut filled = 0;
    while let Some(rest) = stat.get_mut(filled..).filter(|r| !r.is_empty()) {
        match file.read(rest) {
            Ok(0) => break,
            Ok(n) => filled += n,
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {}
            Err(_) => return None,
        }
    }
    parse_stat(std::str::from_utf8(stat.get(..filled)?).ok()?)
}

// The flag of a task that is exiting (`PF_EXITING`, include/linux/sched.h): it never runs again.
const PF_EXITING: u32 = 0x4;

/// Extracts the start time from a `/proc/<pid>/stat` line; a process that is exiting, or a
/// zombie, counts as gone.
pub(crate) fn parse_stat(stat: &str) -> Option<u64> {
    running(stat).map(|(_, start)| start)
}

/// The process group of a `/proc/<pid>/stat` line, while the process runs (as [`parse_stat`]).
pub(crate) fn group_of(stat: &str) -> Option<u32> {
    running(stat).map(|(group, _)| group)
}

// The group and the start time of a process that runs: `None` for a zombie or one exiting.
fn running(stat: &str) -> Option<(u32, u64)> {
    // The command name may contain spaces and parentheses: skip to the last ')'.
    let rest = &stat[stat.rfind(')')? + 1..];
    let mut fields = rest.split_ascii_whitespace();
    let state = fields.next()?;
    if state == "Z" || state == "X" || state == "x" {
        return None;
    }
    // pgrp is field 5, after ppid.
    let group: u32 = fields.nth(1)?.parse().ok()?;
    // flags is field 9: exiting, its memory and descriptors are being torn down (its
    // /proc/<pid>/fd says "permission denied" then) and it is not a zombie yet.
    let flags: u32 = fields.nth(3)?.parse().ok()?;
    if flags & PF_EXITING != 0 {
        return None;
    }
    // starttime is field 22.
    Some((group, fields.nth(12)?.parse().ok()?))
}

/// Pid of this process.
pub(crate) fn own_pid() -> u32 {
    std::process::id()
}

/// Whether the process identified by (`pid`, `start`) is still running.
pub(crate) fn is_alive(pid: u32, start: u64) -> bool {
    start_time(pid) == Some(start)
}

/// A process by its pid and the time it started (D-118): another process that is given the
/// same pid later is not it, and one that ended or is exiting (a zombie included) is not
/// running. The one way CROM tells whether a process runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Identity {
    /// Its pid.
    pub pid: u32,
    /// When it started (clock ticks since boot).
    pub start: u64,
}

impl Identity {
    /// The process `pid` as it is now; `None` if none runs with that pid.
    #[must_use]
    pub fn of(pid: u32) -> Option<Identity> {
        start_time(pid).map(|start| Identity { pid, start })
    }

    /// This process.
    #[must_use]
    pub fn me() -> Identity {
        let pid = own_pid();
        Identity { pid, start: start_time(pid).unwrap_or(0) }
    }

    /// Whether it still runs.
    #[must_use]
    pub fn alive(&self) -> bool {
        is_alive(self.pid, self.start)
    }
}

/// Whether a process with `pid` runs (an exiting one or a zombie does not), for what knows
/// only its pid: a pid given to another process since looks alive. Prefer [`Identity`].
#[must_use]
pub fn pid_runs(pid: u32) -> bool {
    start_time(pid).is_some()
}

/// Monotonic clock in nanoseconds.
pub(crate) fn monotonic_ns() -> u64 {
    crate::ns_of(crate::sys::monotonic())
}

/// Fills `out` with bytes from the system, or, if it has none to give, with what only this
/// process at this instant has (its pid, the monotonic clock, a count): never the same twice
/// in a process. The one source of names nobody else has (D-118).
pub fn random_bytes(out: &mut [u8]) {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNT: AtomicU64 = AtomicU64::new(0);
    if std::fs::File::open("/dev/urandom").and_then(|mut f| f.read_exact(out)).is_ok() {
        return;
    }
    let mixed = monotonic_ns() ^ (u64::from(own_pid()) << 32) ^ COUNT.fetch_add(1, Ordering::Relaxed).rotate_left(17);
    for (i, b) in out.iter_mut().enumerate() {
        *b = mixed.rotate_left((i as u32 % 8) * 8).to_le_bytes()[0] ^ (i as u8).wrapping_mul(0x9d);
    }
}

/// Random value naming one incarnation of a slot.
pub(crate) fn nonce() -> u64 {
    let mut bytes = [0u8; 8];
    random_bytes(&mut bytes);
    u64::from_le_bytes(bytes)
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

#[cfg(test)]
mod tests {
    use super::*;

    // Who a process is: itself, not one that took its pid, not one that ended.
    #[test]
    #[cfg_attr(miri, ignore = "starts a process, which Miri cannot")]
    fn a_process_is_its_pid_and_its_start() {
        let me = Identity::me();
        assert!(me.alive() && me.start > 0 && pid_runs(me.pid));
        assert_eq!(Identity::of(me.pid), Some(me));
        // Its pid with another start: another process that was given the same pid.
        assert!(!Identity { start: me.start + 1, ..me }.alive());
        // A pid above the kernel's limit: nobody.
        assert_eq!(Identity::of(4_194_305), None);
        assert!(!pid_runs(4_194_305));
        // A child that ended and was not collected yet (a zombie) does not run.
        let mut child = std::process::Command::new("true").spawn().unwrap();
        let pid = child.id();
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while pid_runs(pid) {
            assert!(std::time::Instant::now() < deadline, "the child never ended");
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        assert!(std::path::Path::new("/proc").join(pid.to_string()).exists(), "still there, as a zombie");
        assert_eq!(Identity::of(pid), None);
        child.wait().unwrap();
    }

    #[test]
    fn names_from_random_bytes_are_never_the_same_twice() {
        let mut seen = std::collections::BTreeSet::new();
        for _ in 0..1000 {
            let mut b = [0u8; 16];
            random_bytes(&mut b);
            assert!(seen.insert(b), "the same name twice");
        }
        let mut none: [u8; 0] = [];
        random_bytes(&mut none);
    }
}
