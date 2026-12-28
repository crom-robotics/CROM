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

/// The suffix of the lock of a file changed in place by [`update_atomic`] or [`Journal`].
pub const WRITING: &str = ".writing";

/// How long a writer waits for another to finish changing the same file.
const WAIT_FOR_WRITER: std::time::Duration = std::time::Duration::from_secs(2);

// Holds `<path>.writing` until dropped: one writer at a time changes `path`. The critical
// sections are short (read, change, write): a busy file is tried again for a while.
fn lock_for_writing(path: &Path) -> std::io::Result<crate::FileLock> {
    let mut name = path.file_name().unwrap_or_default().to_os_string();
    name.push(WRITING);
    let lock = path.with_file_name(name);
    let deadline = std::time::Instant::now() + WAIT_FOR_WRITER;
    loop {
        if let Some(held) = crate::FileLock::try_acquire(&lock)? {
            return Ok(held);
        }
        if std::time::Instant::now() >= deadline {
            return Err(std::io::Error::new(std::io::ErrorKind::WouldBlock, format!("{} is busy", path.display())));
        }
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
}

/// Changes `path` with `change`, which gets what it holds (`None` if there is none) and
/// gives what it is to hold: read, changed and written whole while no other writer of
/// `path` runs (two at once never lose each other's change).
pub fn update_atomic(
    path: &Path,
    durable: Durable,
    change: impl FnOnce(Option<&[u8]>) -> Vec<u8>,
) -> std::io::Result<()> {
    let _held = lock_for_writing(path)?;
    let old = match std::fs::read(path) {
        Ok(bytes) => Some(bytes),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
        Err(e) => return Err(e),
    };
    write_atomic(path, &change(old.as_deref()), durable)
}

/// Lines added one after the other to a file, of which the last `keep` are kept: the
/// history of a domain (modes, refusals). Adding and cutting back happen under the same
/// lock, so no line added by another writer is lost.
#[derive(Debug, Clone)]
pub struct Journal {
    path: PathBuf,
    keep: usize,
}

impl Journal {
    /// The journal at `path`, keeping its last `keep` lines (at least one).
    pub fn new(path: impl Into<PathBuf>, keep: usize) -> Journal {
        Journal { path: path.into(), keep: keep.max(1) }
    }

    /// Adds `line` (a line break in it becomes a space). Now and then, when a tenth more
    /// than `keep` are there, it is cut back to the last `keep`.
    pub fn add(&self, line: &str) -> std::io::Result<()> {
        let _held = lock_for_writing(&self.path)?;
        let mut line = line.replace(['\n', '\r'], " ");
        line.push('\n');
        let text = match std::fs::read_to_string(&self.path) {
            Ok(text) => text,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => String::new(),
            Err(e) => return Err(e),
        };
        let count = text.lines().count();
        if count + 1 > self.keep + self.keep / 10 {
            let all: Vec<&str> = text.lines().collect();
            let mut kept = all[count + 1 - self.keep..].join("\n");
            if !kept.is_empty() {
                kept.push('\n');
            }
            kept.push_str(&line);
            return write_atomic(&self.path, kept.as_bytes(), Durable::No);
        }
        let mut file = std::fs::OpenOptions::new().create(true).append(true).mode(0o600).open(&self.path)?;
        file.write_all(line.as_bytes())
    }

    /// Its lines, oldest first.
    pub fn lines(&self) -> Vec<String> {
        std::fs::read_to_string(&self.path).map(|t| t.lines().map(str::to_string).collect()).unwrap_or_default()
    }
}

/// Opens the log at `path` to add to it: created only for this user, never cut short (a
/// second opener does not wipe what the first one writes).
pub fn open_log(path: &Path) -> std::io::Result<std::fs::File> {
    std::fs::OpenOptions::new().create(true).append(true).mode(0o600).open(path)
}

/// Makes directory `dir` of a domain, private, if it is not there; never its parents: a
/// domain that was removed is not made again by whoever was still in it (D-142).
pub fn subdir(dir: &Path) -> std::io::Result<()> {
    use std::os::unix::fs::DirBuilderExt;
    match std::fs::DirBuilder::new().mode(0o700).create(dir) {
        Err(e) if e.kind() != std::io::ErrorKind::AlreadyExists => Err(e),
        _ => Ok(()),
    }
}

/// Takes away from `dir` the temporary files of processes that died writing them: how many.
pub fn sweep_partials(dir: &Path) -> usize {
    let Ok(entries) = std::fs::read_dir(dir) else { return 0 };
    let mut gone = 0;
    for entry in entries.flatten() {
        let name = entry.file_name();
        let Some(pid) = name.to_str().and_then(writer_of) else { continue };
        if !crate::pid_runs(pid) && std::fs::remove_file(entry.path()).is_ok() {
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

/// Tells whether a directory changed since it was last asked (D-158): by its modification
/// time, whose grain is the kernel's clock tick, so two changes in one tick leave the time as
/// it was. A time less than a second before the look that read it (or after it) is not
/// trusted: a change after that look may have left it as it was, so the next look, however
/// late, says changed again. One that cannot be looked at has changed.
#[derive(Debug, Default, Clone)]
pub struct DirChanges {
    seen: Option<std::time::SystemTime>,
    asked: bool,
    // The time seen was a second or more older than the look that read it.
    settled: bool,
}

impl DirChanges {
    /// Nothing seen yet: the first question says it changed.
    #[must_use]
    pub fn new() -> Self {
        DirChanges::default()
    }

    /// Whether `dir` changed since the last question.
    pub fn changed(&mut self, dir: &Path) -> bool {
        // The time of the look, taken before the directory's: a change after it moves the
        // directory's time to this tick or a later one.
        let look = std::time::SystemTime::now();
        self.changed_at(std::fs::metadata(dir).and_then(|m| m.modified()).ok(), look)
    }

    // The question, given the time of the directory now and when it was looked at.
    fn changed_at(&mut self, now: Option<std::time::SystemTime>, look: std::time::SystemTime) -> bool {
        let changed = !self.asked || now.is_none() || now != self.seen || !self.settled;
        self.seen = now;
        self.asked = true;
        self.settled =
            now.is_some_and(|t| look.duration_since(t).is_ok_and(|ago| ago >= std::time::Duration::from_secs(1)));
        changed
    }
}

/// Whether `time` is less than a second ago (or in the future).
#[must_use]
pub fn changed_within_a_second(time: std::time::SystemTime) -> bool {
    time.elapsed().map_or(true, |ago| ago < std::time::Duration::from_secs(1))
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

    // A directory as if it last changed `ago` back.
    fn changed_ago(d: &Path, ago: std::time::Duration) {
        let then = std::time::SystemTime::now() - ago;
        std::fs::File::open(d).unwrap().set_modified(then).unwrap();
    }

    #[test]
    #[cfg_attr(miri, ignore = "sets file times with futimens, which Miri does not emulate")]
    fn a_directory_changed_is_told_once_and_one_changed_within_a_second_every_time() {
        let d = dir("dirchanges");
        let mut changes = DirChanges::new();
        changed_ago(&d, std::time::Duration::from_secs(10));
        assert!(changes.changed(&d), "the first question: changed");
        assert!(!changes.changed(&d), "nothing since");
        assert!(!changes.changed(&d));
        // A file comes: changed now, and said again while within the second.
        std::fs::write(d.join("a"), b"").unwrap();
        assert!(changes.changed(&d));
        assert!(changes.changed(&d), "within a second: maybe a second change in the same tick");
        changed_ago(&d, std::time::Duration::from_secs(5));
        assert!(changes.changed(&d), "another time");
        assert!(!changes.changed(&d));
        // One that cannot be looked at has always changed.
        std::fs::remove_dir_all(&d).unwrap();
        assert!(changes.changed(&d) && changes.changed(&d));
        assert!(changed_within_a_second(std::time::SystemTime::now() + std::time::Duration::from_secs(60)));
        assert!(!changed_within_a_second(std::time::SystemTime::now() - std::time::Duration::from_secs(2)));
    }

    // A change in the same tick as the time a look read leaves that time as it was: the next
    // look says changed however late it comes (it was missed when it came a second later, and
    // a component gone stayed in the picture of a reader: picture.rs under load).
    #[test]
    fn a_time_too_recent_for_its_look_is_not_trusted_however_late_the_next_look() {
        let t = std::time::SystemTime::UNIX_EPOCH + std::time::Duration::from_secs(1_000_000);
        let after = |ms: u64| t + std::time::Duration::from_millis(ms);
        let mut changes = DirChanges::new();
        assert!(changes.changed_at(Some(t), after(5_000)), "the first question");
        assert!(!changes.changed_at(Some(t), after(6_000)), "old when looked at: trusted");
        // Changed at `t2`, looked at 300 ms later; changed again in the same tick after it.
        let t2 = after(10_000);
        let later = |ms: u64| t2 + std::time::Duration::from_millis(ms);
        assert!(changes.changed_at(Some(t2), later(300)));
        assert!(changes.changed_at(Some(t2), later(5_000)), "five seconds later, still not trusted");
        assert!(!changes.changed_at(Some(t2), later(6_000)), "now it was old when looked at");
        // A time after the look (a clock set back): not trusted either.
        assert!(changes.changed_at(Some(later(9_000)), later(7_000)));
        assert!(changes.changed_at(Some(later(9_000)), later(20_000)));
        assert!(!changes.changed_at(Some(later(9_000)), later(21_000)));
        // Nothing to look at: changed, every time.
        assert!(changes.changed_at(None, later(22_000)) && changes.changed_at(None, later(23_000)));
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
    #[cfg_attr(miri, ignore = "calls fsync, which Miri does not emulate")]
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

    // Many writers adding one each to a counter: none is lost (read-change-write locked).
    #[test]
    #[cfg_attr(miri, ignore = "calls fcntl in a way Miri does not emulate")]
    fn changes_in_place_from_many_threads_are_never_lost() {
        let d = dir("update");
        let path = d.join(".counter");
        std::thread::scope(|s| {
            for _ in 0..8 {
                s.spawn(|| {
                    for _ in 0..50 {
                        update_atomic(&path, Durable::No, |old| {
                            let n: u64 = old.map_or(0, |b| String::from_utf8_lossy(b).trim().parse().unwrap());
                            format!("{}\n", n + 1).into_bytes()
                        })
                        .unwrap();
                    }
                });
            }
        });
        assert_eq!(std::fs::read_to_string(&path).unwrap(), "400\n");
        assert_eq!(std::fs::metadata(&path).unwrap().permissions().mode() & 0o777, 0o600);
        assert!(leftovers(&d).is_empty());
        std::fs::remove_dir_all(&d).unwrap();
    }

    // A journal from many threads: no line lost before it is cut back, the last ones kept
    // after, and a line never cut in two.
    #[test]
    #[cfg_attr(miri, ignore = "calls fcntl in a way Miri does not emulate")]
    fn a_journal_keeps_every_line_and_then_the_last_ones() {
        let d = dir("journal");
        let j = Journal::new(d.join(".modes.log"), 1000);
        std::thread::scope(|s| {
            for t in 0..6 {
                let j = &j;
                s.spawn(move || {
                    for i in 0..100 {
                        j.add(&format!("{t} {i}")).unwrap();
                    }
                });
            }
        });
        let lines = j.lines();
        assert_eq!(lines.len(), 600);
        for t in 0..6 {
            let mine: Vec<u32> =
                lines.iter().filter_map(|l| l.strip_prefix(&format!("{t} "))).map(|n| n.parse().unwrap()).collect();
            assert_eq!(mine, (0..100).collect::<Vec<_>>(), "thread {t} in order, none lost");
        }
        // Past a tenth over: cut back to the last ones, the newest last.
        let small = Journal::new(d.join("small"), 10);
        for i in 0..25 {
            small.add(&format!("line {i}\nwith a break")).unwrap();
        }
        let kept = small.lines();
        assert!(kept.len() >= 10 && kept.len() <= 11, "{kept:?}");
        assert_eq!(kept.last().unwrap(), "line 24 with a break");
        assert!(kept.windows(2).all(|w| w[0] < w[1] || w[0].len() < w[1].len()));
        assert!(Journal::new(d.join("none"), 5).lines().is_empty());
        assert!(leftovers(&d).is_empty());
        std::fs::remove_dir_all(&d).unwrap();
    }

    // A log opened twice is never cut short: the second opener adds after the first.
    #[test]
    fn a_log_is_never_cut_short_by_another_opener() {
        let d = dir("log");
        let path = d.join(".cromd.log");
        let mut first = open_log(&path).unwrap();
        first.write_all(b"first\n").unwrap();
        let mut second = open_log(&path).unwrap();
        second.write_all(b"second\n").unwrap();
        first.write_all(b"first again\n").unwrap();
        assert_eq!(std::fs::read_to_string(&path).unwrap(), "first\nsecond\nfirst again\n");
        assert_eq!(std::fs::metadata(&path).unwrap().permissions().mode() & 0o777, 0o600);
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
