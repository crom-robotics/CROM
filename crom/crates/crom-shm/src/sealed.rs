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

//! Sealed memory (D-113): what has a single writer is anonymous memory (`memfd`) that its
//! writer seals once it is made. From then on the kernel lets nobody write it, not even
//! the writer, but through the mapping it already has: no other process of the user can
//! open it for writing, write it or change its size (which would kill whoever maps it).
//!
//! It is found where its file was: the name is a link to `/proc/<pid>/fd/<n>` of its
//! writer. Whoever reads it checks that it is sealed memory, and of which process. When the
//! writer dies, the link points nowhere: a reader that had it keeps it, one that comes later
//! does not find it, as with a file a dead writer left.
//!
//! On a system that cannot seal (Linux before 5.1), or with `CROM_SEAL=0` in the process,
//! files as before: `on` says which.

use crate::error::{Error, Result};
use std::fs::File;
use std::os::fd::AsRawFd;
use std::os::unix::fs::PermissionsExt;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;

/// `CROM_SEAL=0` in a process: it neither seals what it writes nor asks for seals in what it
/// reads (as on a system that cannot seal). For tests that damage memory on purpose.
pub const VARIABLE: &str = "CROM_SEAL";

/// The seals of what is published: no size change, no new writable mapping, no `write()`.
const SEALS: libc::c_int = libc::F_SEAL_SHRINK | libc::F_SEAL_GROW | libc::F_SEAL_FUTURE_WRITE;

/// Whether this process seals what it writes and asks for seals in what it reads: when the
/// system can, unless `CROM_SEAL=0`. Decided once.
pub fn on() -> bool {
    #[cfg(test)]
    if FILES.with(std::cell::Cell::get) {
        return false;
    }
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| crate::env::var_flag(VARIABLE, true) && supported())
}

#[cfg(test)]
thread_local! {
    static FILES: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Tests: files in this thread, as on a system that cannot seal, for those that damage a
/// segment from outside on purpose (which sealed memory makes impossible).
#[cfg(test)]
pub(crate) fn files_in_this_thread() {
    FILES.with(|f| f.set(true));
}

/// Whether the system can seal memory as CROM needs (`F_SEAL_FUTURE_WRITE`: Linux 5.1).
pub fn supported() -> bool {
    static SUPPORTED: OnceLock<bool> = OnceLock::new();
    *SUPPORTED.get_or_init(|| {
        crate::sys::memfd("crom:probe").is_ok_and(|f| crate::sys::seals(&f, libc::F_ADD_SEALS, SEALS).is_ok())
    })
}

/// Memory of `len` bytes for `name`, only for this user, to fill and then [`seal`] and
/// [`publish`].
pub(crate) fn create(name: &str, len: u64) -> Result<File> {
    let file = crate::sys::memfd(&shown(name))?;
    file.set_permissions(std::fs::Permissions::from_mode(0o600))?;
    crate::map::reserve(&file, len)?;
    Ok(file)
}

// What /proc shows of the memory of `name`: what a reader checks it opened. Cut where a
// character ends (the system keeps 249 bytes).
fn shown(name: &str) -> String {
    let mut shown = format!("crom:{name}");
    let mut end = shown.len().min(240);
    while !shown.is_char_boundary(end) {
        end -= 1;
    }
    shown.truncate(end);
    shown
}

/// Seals `file`: from now on only the mappings made already write it, and its size stays.
pub(crate) fn seal(file: &File) -> Result<()> {
    crate::sys::seals(file, libc::F_ADD_SEALS, SEALS)?;
    let now = crate::sys::seals(file, libc::F_GET_SEALS, 0)?;
    if now & SEALS != SEALS {
        return Err(Error::Corrupt("the memory did not take its seals"));
    }
    Ok(())
}

/// Makes `file` (sealed memory of this process) be found at `path`. Fails with
/// [`Error::AlreadyExists`] if something is there.
pub(crate) fn publish(file: &File, path: &Path) -> Result<()> {
    let target = format!("/proc/{}/fd/{}", crate::proc::own_pid(), file.as_raw_fd());
    std::os::unix::fs::symlink(target, path).map_err(|e| match e.kind() {
        std::io::ErrorKind::AlreadyExists => Error::AlreadyExists,
        _ => Error::from(e),
    })
}

/// Opens what is at `path` to read it. With sealing on, it must be the sealed memory that a
/// process made for `name` (what it was created for, checked: a link left by a process that
/// is gone may lead to the memory of another one that took its number): which process is
/// returned, for the caller to check against what the memory says.
pub(crate) fn open(path: &Path, name: &str) -> Result<(File, Option<u32>)> {
    // A writer being torn down says "permission denied": gone, as for a cleaner (D-113).
    let file = File::open(path).map_err(|err| {
        if crate::writer::writer_gone(err.kind(), linked_pid(path), crate::proc::pid_runs) {
            Error::NotFound
        } else {
            Error::from(err)
        }
    })?;
    if !on() {
        return Ok((file, None));
    }
    let (pid, made_for) = identify(path)?;
    let expected = format!("/memfd:{} (deleted)", shown(name));
    if made_for.as_os_str() != expected.as_str() {
        return Err(Error::Corrupt("the sealed memory of something else"));
    }
    let seals =
        crate::sys::seals(&file, libc::F_GET_SEALS, 0).map_err(|_| Error::Corrupt("memory that is not sealed"))?;
    if seals & SEALS != SEALS {
        return Err(Error::Corrupt("memory that is not sealed"));
    }
    Ok((file, Some(pid)))
}

// The process whose memory the link at `path` leads to, and what that memory was made for.
// Its writer may end between the opening and this: then it is gone, not corrupt.
fn identify(path: &Path) -> Result<(u32, PathBuf)> {
    const NOT_SEALED: Error = Error::Corrupt("not the sealed memory of a process");
    let target = match std::fs::read_link(path) {
        Ok(target) => target,
        Err(_) if std::fs::symlink_metadata(path).is_err() => return Err(Error::NotFound),
        Err(_) => return Err(NOT_SEALED),
    };
    let pid = writer_of(&target).ok_or(NOT_SEALED)?;
    match std::fs::read_link(&target) {
        Ok(made_for) => Ok((pid, made_for)),
        // Ended, even if not collected yet (a zombie has no descriptors).
        Err(_) if !crate::proc::pid_runs(pid) => Err(Error::NotFound),
        Err(_) => Err(NOT_SEALED),
    }
}

// The process of a link `/proc/<pid>/fd/<n>`.
fn writer_of(target: &Path) -> Option<u32> {
    let text = target.to_str()?;
    let rest = text.strip_prefix("/proc/")?;
    let (pid, fd) = rest.split_once("/fd/")?;
    let digits = |s: &str| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit());
    (digits(pid) && digits(fd)).then(|| pid.parse().ok()).flatten()
}

/// The process whose memory `path` links to, if it is such a link (alive or not).
pub(crate) fn linked_pid(path: &Path) -> Option<u32> {
    std::fs::read_link(path).ok().and_then(|target| writer_of(&target))
}

/// Whether `path` is a link to the memory of a process that is gone: what a dead writer
/// leaves behind.
pub(crate) fn dangling(path: &Path) -> bool {
    path.symlink_metadata().is_ok_and(|m| m.file_type().is_symlink()) && std::fs::metadata(path).is_err()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    // A long name is cut where a character ends, as the system shows it.
    // Verifies SR-9.
    #[test]
    fn a_long_name_is_shown_cut_where_a_character_ends() {
        for name in ["ñ".repeat(200), format!("a{}", "ñ".repeat(200))] {
            let shown = shown(&name);
            assert!(shown.len() <= 240 && shown.starts_with("crom:"), "{shown}");
            assert!(name.starts_with(&shown["crom:".len()..]));
        }
        assert_eq!(shown("/x#1-0"), "crom:/x#1-0");
    }

    // What cannot be opened and has no writer that ended is said as it is, not as gone.
    #[test]
    fn a_slot_that_cannot_be_opened_for_another_reason_is_not_gone() {
        let d = dir("noperm");
        let path = d.join("slot");
        std::fs::write(&path, b"x").unwrap();
        std::fs::set_permissions(&path, std::os::unix::fs::PermissionsExt::from_mode(0o000)).unwrap();
        let readable = File::open(&path).is_ok(); // as root, it is
        let got = open(&path, "/s");
        let _ = std::fs::remove_dir_all(&d);
        if !readable {
            assert!(matches!(got, Err(Error::Io(_))), "{got:?}");
        }
        assert!(matches!(open(&d.join("none"), "/s"), Err(Error::NotFound)));
    }

    fn dir(tag: &str) -> std::path::PathBuf {
        let d = std::path::PathBuf::from(format!("/dev/shm/crom-sealed-unit-{}-{tag}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    // Verifies SR-17.
    #[test]
    #[cfg_attr(miri, ignore = "reads links under /proc, which Miri does not emulate")]
    fn a_writer_that_ended_after_the_opening_is_gone_not_corrupt() {
        let d = dir("gone");
        // The memory of a process that has ended: its link leads nowhere any more.
        let mut child = std::process::Command::new("true").spawn().unwrap();
        let dead = child.id();
        child.wait().unwrap();
        let link = d.join("gone");
        std::os::unix::fs::symlink(format!("/proc/{dead}/fd/3"), &link).unwrap();
        assert!(matches!(identify(&link), Err(Error::NotFound)));
        // The link removed meanwhile: gone too.
        assert!(matches!(identify(&d.join("removed")), Err(Error::NotFound)));
        // A live process, but not one of its descriptors: that is not sealed memory.
        let own = d.join("own");
        std::os::unix::fs::symlink(format!("/proc/{}/fd/999999", std::process::id()), &own).unwrap();
        assert!(matches!(identify(&own), Err(Error::Corrupt(_))));
        // Not a link at all.
        let plain = d.join("plain");
        std::fs::write(&plain, b"x").unwrap();
        assert!(matches!(identify(&plain), Err(Error::Corrupt(_))));
        let _ = std::fs::remove_dir_all(&d);
    }

    // Found by the stress bench (D-164, soak): a writer killed after the opening has closed
    // its descriptors but is still in /proc until it is collected (a zombie): ended, so gone.
    #[test]
    #[cfg_attr(miri, ignore = "reads links under /proc, which Miri does not emulate")]
    fn a_writer_that_ended_but_is_not_collected_yet_is_gone_not_corrupt() {
        let d = dir("zombie");
        let mut child = std::process::Command::new("true").spawn().unwrap();
        let pid = child.id();
        let zombie = || {
            std::fs::read_to_string(format!("/proc/{pid}/stat"))
                .is_ok_and(|s| s.rsplit(')').next().is_some_and(|r| r.trim_start().starts_with('Z')))
        };
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while !zombie() {
            assert!(std::time::Instant::now() < deadline, "the child never ended");
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        let link = d.join("zombie");
        std::os::unix::fs::symlink(format!("/proc/{pid}/fd/3"), &link).unwrap();
        let got = identify(&link);
        child.wait().unwrap();
        let _ = std::fs::remove_dir_all(&d);
        assert!(matches!(got, Err(Error::NotFound)), "{got:?}");
    }

    // Verifies SR-7.
    #[test]
    fn a_link_names_its_process() {
        assert_eq!(writer_of(Path::new("/proc/123/fd/7")), Some(123));
        for bad in ["/proc/123/fd/", "/proc//fd/7", "/proc/12a/fd/7", "/tmp/x", "/proc/1/fd/7/x", "proc/1/fd/7"] {
            assert_eq!(writer_of(Path::new(bad)), None, "{bad}");
        }
    }

    // Verifies SR-9.
    #[test]
    #[cfg_attr(miri, ignore = "calls memfd_create, which Miri does not emulate")]
    fn sealed_memory_is_read_by_all_and_written_by_nobody_else() {
        if !supported() {
            eprintln!("this system cannot seal memory: not tried");
            return;
        }
        let d = dir("seal");
        let file = create("/x#1-0", 4096).unwrap();
        let mut map = crate::map::Map::new(&file, 4096, true).unwrap();
        map.bytes_mut(0, 4).copy_from_slice(b"crom");
        seal(&file).unwrap();
        let path = d.join("x.data");
        publish(&file, &path).unwrap();
        // Opened as what it was made for, and not as anything else.
        assert!(matches!(open(&path, "/y#1-0"), Err(Error::Corrupt("the sealed memory of something else"))));
        assert!(matches!(publish(&file, &path), Err(Error::AlreadyExists)));
        // Its writer still writes through the mapping it has.
        map.bytes_mut(4, 2).copy_from_slice(b"!!");
        // Read, and its process known.
        let (read, pid) = open(&path, "/x#1-0").unwrap();
        assert_eq!(pid, Some(std::process::id()));
        let view = crate::map::Map::new(&read, 4096, false).unwrap();
        assert_eq!(view.bytes(0, 6), b"crom!!");
        // Nobody writes it another way: not by write(), not by a writable mapping, not by
        // changing its size; opened for writing through its name, the same.
        let mut rw = std::fs::OpenOptions::new().read(true).write(true).open(&path).unwrap();
        assert!(rw.write_all(b"x").is_err(), "write()");
        assert!(crate::map::Map::new(&rw, 4096, true).is_err(), "a writable mapping");
        assert!(rw.set_len(1).is_err(), "shrinking it");
        assert!(rw.set_len(8192).is_err(), "growing it");
        assert_eq!(std::fs::metadata(&path).unwrap().len(), 4096);
        assert_eq!(std::fs::metadata(&path).unwrap().permissions().mode() & 0o777, 0o600);
        // Gone with its last user: what is left points nowhere, or at whatever took its
        // number since (another test of this process): never opened as it.
        drop((map, view, read, rw, file));
        assert!(open(&path, "/x#1-0").is_err());
        let _ = std::fs::remove_dir_all(&d);
    }

    // Verifies SR-9.
    #[test]
    #[cfg_attr(miri, ignore = "calls memfd_create, which Miri does not emulate")]
    fn what_is_not_sealed_memory_is_refused() {
        if !on() {
            return;
        }
        let d = dir("refused");
        // A plain file where the memory should be.
        let plain = d.join("plain.data");
        std::fs::write(&plain, [0u8; 64]).unwrap();
        assert!(matches!(open(&plain, "plain"), Err(Error::Corrupt(_))));
        // A link to memory of this process that was never sealed.
        let unsealed = crate::sys::memfd("crom:unsealed").unwrap();
        let link = d.join("unsealed.data");
        publish(&unsealed, &link).unwrap();
        assert!(matches!(open(&link, "unsealed"), Err(Error::Corrupt("memory that is not sealed"))));
        // A link to a plain file named like a process's descriptor would not be: it is not one.
        let fake = d.join("fake.data");
        std::os::unix::fs::symlink(&plain, &fake).unwrap();
        assert!(matches!(open(&fake, "plain"), Err(Error::Corrupt(_))));
        assert!(!dangling(&plain) && !dangling(&link));
        let _ = std::fs::remove_dir_all(&d);
    }
}
