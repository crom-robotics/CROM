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

//! Files written whole (D-116): a reader sees the old content or the new, never half, and
//! two writers at once, of the same file or of two, never take each other's.

use std::io::Write;
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

/// Whether a file must survive a power cut once written.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Durable {
    /// Enough for what lives in memory (`/dev/shm`) or is said again soon.
    No,
    /// Synced to the disk, the file and its directory (the black box).
    Yes,
}

const SUFFIX: &str = ".partial";

// Its own name for each write: `<name>.<pid>.<n>.partial`, next to the file.
fn temporary(path: &Path) -> std::io::Result<PathBuf> {
    static N: AtomicU64 = AtomicU64::new(0);
    let name = path.file_name().ok_or_else(|| std::io::Error::new(std::io::ErrorKind::InvalidInput, "no file name"))?;
    let mut tmp = name.to_os_string();
    tmp.push(format!(".{}.{}{SUFFIX}", std::process::id(), N.fetch_add(1, Ordering::Relaxed)));
    Ok(path.with_file_name(tmp))
}

/// Writes `bytes` to `path` whole, only for this user (0600), in place of what was there.
/// The temporary file never stays behind, whatever fails.
pub fn write_atomic(path: &Path, bytes: &[u8], durable: Durable) -> std::io::Result<()> {
    let tmp = temporary(path)?;
    let done = (|| {
        let mut file = std::fs::OpenOptions::new().write(true).create_new(true).mode(0o600).open(&tmp)?;
        file.write_all(bytes)?;
        if durable == Durable::Yes {
            file.sync_data()?;
        }
        drop(file);
        std::fs::rename(&tmp, path)?;
        if durable == Durable::Yes {
            if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
                std::fs::File::open(dir)?.sync_all()?;
            }
        }
        Ok(())
    })();
    if done.is_err() {
        let _ = std::fs::remove_file(&tmp);
    }
    done
}

/// Takes away from `dir` the temporary files of processes that died writing them: how many.
pub fn sweep_partials(dir: &Path) -> usize {
    let Ok(entries) = std::fs::read_dir(dir) else { return 0 };
    let mut gone = 0;
    for entry in entries.flatten() {
        let name = entry.file_name();
        let Some(pid) = name.to_str().and_then(writer_of) else { continue };
        if !Path::new("/proc").join(pid.to_string()).exists() && std::fs::remove_file(entry.path()).is_ok() {
            gone += 1;
        }
    }
    gone
}

// The pid in `<name>.<pid>.<n>.partial`.
fn writer_of(name: &str) -> Option<u32> {
    let mut parts = name.strip_suffix(SUFFIX)?.rsplitn(3, '.');
    parts.next()?.parse::<u64>().ok()?;
    let pid = parts.next()?.parse().ok()?;
    parts.next().filter(|n| !n.is_empty())?;
    Some(pid)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::PermissionsExt;

    fn dir(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("crom-files-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    fn leftovers(d: &Path) -> Vec<String> {
        std::fs::read_dir(d)
            .unwrap()
            .flatten()
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .filter(|n| n.ends_with(SUFFIX))
            .collect()
    }

    #[test]
    fn writes_whole_only_for_this_user_and_replaces() {
        let d = dir("whole");
        let path = d.join(".cromd.mode");
        for (content, durable) in [(&b"first"[..], Durable::No), (b"", Durable::Yes), (&[7u8; 100_000], Durable::No)] {
            write_atomic(&path, content, durable).unwrap();
            assert_eq!(std::fs::read(&path).unwrap(), content);
            assert_eq!(std::fs::metadata(&path).unwrap().permissions().mode() & 0o777, 0o600);
        }
        assert!(leftovers(&d).is_empty());
        std::fs::remove_dir_all(&d).unwrap();
    }

    // Siblings that once shared a temporary (`.cromd.mode`, `.cromd.restart`, `.modes` and
    // `.modes.log`), written from many threads at once: each keeps only its own content.
    #[test]
    fn many_writers_of_sibling_files_never_mix() {
        let d = dir("siblings");
        let names = [".cromd.mode", ".cromd.restart", ".cromd.mode_request", ".modes", ".modes.log", "plain"];
        std::thread::scope(|s| {
            for t in 0..12 {
                let (d, name) = (&d, names[t % names.len()]);
                s.spawn(move || {
                    for i in 0..300 {
                        let content = format!("{name} {t} {i}\n").repeat(1 + i % 7);
                        write_atomic(&d.join(name), content.as_bytes(), Durable::No).unwrap();
                        let read = std::fs::read_to_string(d.join(name)).unwrap();
                        let first = read.lines().next().unwrap();
                        assert!(first.starts_with(&format!("{name} ")), "{name} has {first}");
                        assert!(read.lines().all(|l| l == first), "half written: {read}");
                    }
                });
            }
        });
        assert!(leftovers(&d).is_empty(), "{:?}", leftovers(&d));
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn a_write_that_fails_leaves_nothing_behind() {
        let d = dir("fails");
        // In place of a directory: the rename fails after the temporary was written.
        std::fs::create_dir(d.join("taken")).unwrap();
        std::fs::write(d.join("taken").join("x"), b"x").unwrap();
        assert!(write_atomic(&d.join("taken"), b"data", Durable::Yes).is_err());
        assert!(leftovers(&d).is_empty());
        // Where nothing can be written.
        assert!(write_atomic(&d.join("missing").join("file"), b"data", Durable::No).is_err());
        assert!(write_atomic(Path::new("/"), b"data", Durable::No).is_err());
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn only_the_partials_of_dead_processes_are_swept() {
        let d = dir("sweep");
        // A pid that cannot be alive: above the kernel's limit.
        let dead = 4_194_305u32;
        let mine = std::process::id();
        for name in [
            format!(".cromd.mode.{dead}.3.partial"),
            format!("plain.{dead}.0.partial"),
            format!(".modes.{mine}.1.partial"),
            ".cromd.partial".to_string(),
            format!("x.{dead}.partial"),
            "data".to_string(),
        ] {
            std::fs::write(d.join(name), b"").unwrap();
        }
        assert_eq!(sweep_partials(&d), 2);
        let mut left: Vec<_> =
            std::fs::read_dir(&d).unwrap().flatten().map(|e| e.file_name().to_string_lossy().into_owned()).collect();
        left.sort();
        let (ours, odd) = (format!(".modes.{mine}.1.partial"), format!("x.{dead}.partial"));
        assert_eq!(left, [".cromd.partial", ours.as_str(), "data", odd.as_str()]);
        assert_eq!(sweep_partials(&d.join("none")), 0);
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn the_writer_is_read_from_the_name() {
        assert_eq!(writer_of("a.12.3.partial"), Some(12));
        assert_eq!(writer_of(".cromd.mode.99.0.partial"), Some(99));
        for name in ["a.partial", "a.12.partial", ".12.3.partial", "a.x.3.partial", "a.12.y.partial", "a.12.3"] {
            assert_eq!(writer_of(name), None, "{name}");
        }
    }
}
