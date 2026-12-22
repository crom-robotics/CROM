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

//! Whether a process that writes topics is alive, as a word in shared memory (D-47), so
//! that the data path knows it without a system call.
//!
//! A process makes its lifeline (`lifelines/<pid>-<start>`) before its first writer. Who
//! finds the process dead marks the word: the daemon, told by the kernel as soon as it
//! happens (a pidfd), or a reader that looks at `/proc` off the data path. The daemon also
//! keeps a beat (`.lifelines.watch`): while it is fresh, nobody else needs to look at
//! `/proc`, because what the daemon sees is already in the words.

use crate::error::{Error, Result};
use crate::map::Map;
use crate::proc;
use std::collections::HashSet;
use std::fs::OpenOptions;
use std::os::unix::fs::{DirBuilderExt, OpenOptionsExt};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering::SeqCst};
use std::sync::Mutex;

const DIR: &str = crate::names::LIFELINES;
const WATCH: &str = crate::names::LIFELINES_WATCH;
const SIZE: usize = 64;
const MAGIC: u64 = u64::from_le_bytes(*b"CROMLIFE");
const OFF_MAGIC: usize = 0;
const OFF_PID: usize = 8;
const OFF_DEAD: usize = 12;
const OFF_START: usize = 16;
// The watcher that has the process in hand (its generation), zero for none.
const OFF_WATCHED: usize = 24;
const OFF_BEAT: usize = 8;
// Which watcher beats: each one has a generation of its own.
const OFF_GENERATION: usize = 16;

/// How long a beat of the daemon is believed: it beats every [`BEAT_EVERY`].
pub const WATCH_FRESH_NS: u64 = 1_000_000_000;
/// How often the daemon beats: [`WATCH_FRESH_NS`] holds two and a half beats. A death is
/// marked at once (pidfd), not at the beat.
pub const BEAT_EVERY: std::time::Duration = std::time::Duration::from_millis(400);

/// Where the lifeline of process (`pid`, `start`) is.
#[must_use]
pub fn path(base: &Path, pid: u32, start: u64) -> PathBuf {
    base.join(DIR).join(format!("{pid}-{start}"))
}

// The lifelines this process has, by domain and process (a child made with fork has its
// own to make): their start time, and how many writers hold each.
type Made = std::collections::HashMap<(PathBuf, u32), (u64, usize)>;
static MADE: Mutex<Option<Made>> = Mutex::new(None);

/// The lifeline of this process under `base`, held by a writer: made with the first one,
/// and taken away with the last, so that a process that writes nothing leaves nothing.
/// What is left there of dead processes is cleared when it is made. `None` if it cannot
/// be made: without a lifeline, readers look at `/proc` as before.
pub fn own(base: &Path) -> Option<Own> {
    let mut made = MADE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    let made = made.get_or_insert_with(Made::new);
    let pid = proc::own_pid();
    let key = (base.to_path_buf(), pid);
    if let Some((_, holders)) = made.get_mut(&key) {
        *holders += 1;
        return Some(Own { key });
    }
    let start = proc::start_time(pid)?;
    create(base, pid, start).ok()?;
    made.insert(key.clone(), (start, 1));
    sweep(base);
    Some(Own { key })
}

/// A hold on the lifeline of this process; see [`own`].
#[derive(Debug)]
pub struct Own {
    key: (PathBuf, u32),
}

impl Drop for Own {
    fn drop(&mut self) {
        let mut made = MADE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        let Some(made) = made.as_mut() else { return };
        let Some((start, holders)) = made.get_mut(&self.key) else { return };
        *holders -= 1;
        if *holders == 0 {
            let start = *start;
            made.remove(&self.key);
            let (base, pid) = &self.key;
            let _ = std::fs::remove_file(path(base, *pid, start));
            // Only if nothing else is left in it.
            let _ = std::fs::remove_dir(base.join(DIR));
        }
    }
}

fn create(base: &Path, pid: u32, start: u64) -> Result<()> {
    let dir = base.join(DIR);
    match std::fs::DirBuilder::new().mode(0o700).create(&dir) {
        Ok(()) => {}
        Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
        Err(e) => return Err(Error::Io(e)),
    }
    let file_path = path(base, pid, start);
    let file = OpenOptions::new().read(true).write(true).create(true).truncate(false).mode(0o600).open(&file_path)?;
    crate::map::reserve(&file, SIZE as u64).map_err(Error::Io)?;
    let map = Map::new(&file, SIZE, true)?;
    let page = Page(map);
    page.w32(OFF_PID).store(pid, SeqCst);
    page.w32(OFF_DEAD).store(0, SeqCst);
    page.w64(OFF_START).store(start, SeqCst);
    // Valid from here on.
    page.w64(OFF_MAGIC).store(MAGIC, SeqCst);
    Ok(())
}

// Removes what dead processes left. Only when this process makes its own: rare, and off
// the data path.
fn sweep(base: &Path) {
    for (pid, start) in listed(base) {
        if !proc::is_alive(pid, start) {
            if let Some(line) = Lifeline::open(base, pid, start) {
                line.mark_dead();
            } else {
                let _ = std::fs::remove_file(path(base, pid, start));
            }
        }
    }
}

/// The processes with a lifeline under `base`, by their names.
#[must_use]
pub fn listed(base: &Path) -> Vec<(u32, u64)> {
    let Ok(entries) = std::fs::read_dir(base.join(DIR)) else { return Vec::new() };
    entries
        .filter_map(|e| {
            let name = e.ok()?.file_name();
            let (pid, start) = name.to_str()?.split_once('-')?;
            Some((pid.parse().ok()?, start.parse().ok()?))
        })
        .collect()
}

struct Page(Map);

impl Page {
    fn w32(&self, offset: usize) -> &AtomicU32 {
        self.0.word32(offset)
    }

    fn w64(&self, offset: usize) -> &AtomicU64 {
        self.0.word64(offset)
    }
}

/// The lifeline of a process, as somebody else sees it.
pub struct Lifeline {
    page: Page,
    path: PathBuf,
}

impl std::fmt::Debug for Lifeline {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Lifeline").field("path", &self.path).field("dead", &self.dead()).finish()
    }
}

impl Lifeline {
    /// The lifeline of process (`pid`, `start`), if it made one.
    #[must_use]
    pub fn open(base: &Path, pid: u32, start: u64) -> Option<Self> {
        let file_path = path(base, pid, start);
        let file = OpenOptions::new().read(true).write(true).open(&file_path).ok()?;
        if file.metadata().ok()?.len() < SIZE as u64 {
            return None;
        }
        let page = Page(Map::new(&file, SIZE, true).ok()?);
        let valid = page.w64(OFF_MAGIC).load(SeqCst) == MAGIC
            && page.w32(OFF_PID).load(SeqCst) == pid
            && page.w64(OFF_START).load(SeqCst) == start;
        valid.then_some(Lifeline { page, path: file_path })
    }

    /// Whether somebody found the process dead. One load.
    #[must_use]
    pub fn dead(&self) -> bool {
        self.page.w32(OFF_DEAD).load(SeqCst) != 0
    }

    /// Says that the process is dead, for everybody, and takes its file away: who has it
    /// mapped keeps seeing the word. Whoever marks it first rings the daemon (D-118: a death
    /// is told at once, however it was found).
    pub fn mark_dead(&self) {
        if self.page.w32(OFF_DEAD).swap(1, SeqCst) == 0 {
            let base = self.path.parent().and_then(Path::parent);
            if let Some(epoch) = base.and_then(|b| crate::Epoch::open(b).ok()) {
                epoch.ring_daemon();
            }
        }
        let _ = std::fs::remove_file(&self.path);
    }

    /// Whether the watcher of generation `generation` has the process in hand: it will
    /// mark its death as soon as it happens. One load.
    #[must_use]
    pub fn watched_by(&self, generation: u32) -> bool {
        generation != 0 && self.page.w32(OFF_WATCHED).load(SeqCst) == generation
    }

    /// Looks at `/proc`, and marks the process dead if it is. Not for the data path.
    pub fn check(&self) -> bool {
        if self.dead() {
            return false;
        }
        let pid = self.page.w32(OFF_PID).load(SeqCst);
        let start = self.page.w64(OFF_START).load(SeqCst);
        if proc::is_alive(pid, start) {
            return true;
        }
        self.mark_dead();
        false
    }
}

/// The beat of whoever watches the lifelines of a domain (the daemon).
pub struct Watch {
    page: Page,
}

impl Watch {
    /// Makes the beat under `base`, in place of any left before, with a generation that
    /// is not the one before it.
    pub fn create(base: &Path) -> Result<Self> {
        let file_path = base.join(WATCH);
        let file =
            OpenOptions::new().read(true).write(true).create(true).truncate(false).mode(0o600).open(&file_path)?;
        crate::map::reserve(&file, SIZE as u64).map_err(Error::Io)?;
        let page = Page(Map::new(&file, SIZE, true)?);
        page.w64(OFF_MAGIC).store(MAGIC, SeqCst);
        // What a watcher marked is not believed of the next one, until it marks it too.
        let before = page.w32(OFF_GENERATION).load(SeqCst);
        page.w32(OFF_GENERATION).store(before.wrapping_add(1).max(1), SeqCst);
        let watch = Watch { page };
        watch.beat();
        Ok(watch)
    }

    /// The generation of this watcher.
    #[must_use]
    pub fn generation(&self) -> u32 {
        self.page.w32(OFF_GENERATION).load(SeqCst)
    }

    /// Says that the lifelines are being watched now.
    pub fn beat(&self) {
        self.page.w64(OFF_BEAT).store(proc::monotonic_ns().max(1), SeqCst);
    }

    /// Says that nobody watches any more: the readers look at `/proc` again at once.
    pub fn stop(&self) {
        self.page.w64(OFF_BEAT).store(0, SeqCst);
    }
}

/// The beat of the daemon, as a reader sees it.
pub struct WatchView {
    page: Page,
}

impl std::fmt::Debug for WatchView {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("WatchView").field("fresh", &self.fresh()).finish()
    }
}

impl WatchView {
    /// The beat under `base`, if somebody ever watched there.
    #[must_use]
    pub fn open(base: &Path) -> Option<Self> {
        Self::open_at(&Self::path(base))
    }

    /// Where the beat under `base` is: kept by whoever looks for it again and again, so that
    /// looking reserves nothing ([`WatchView::open_at`]).
    #[must_use]
    pub fn path(base: &Path) -> PathBuf {
        base.join(WATCH)
    }

    /// The beat at `path` (see [`WatchView::path`]), if somebody ever watched there.
    #[must_use]
    pub fn open_at(path: &Path) -> Option<Self> {
        let file = OpenOptions::new().read(true).open(path).ok()?;
        if file.metadata().ok()?.len() < SIZE as u64 {
            return None;
        }
        let page = Page(Map::new(&file, SIZE, false).ok()?);
        (page.w64(OFF_MAGIC).load(SeqCst) == MAGIC).then_some(WatchView { page })
    }

    /// Whether somebody watches the lifelines right now. No system call: the monotonic
    /// clock is read from user space.
    #[must_use]
    pub fn fresh(&self) -> bool {
        let beat = self.page.w64(OFF_BEAT).load(SeqCst);
        beat != 0 && proc::monotonic_ns().saturating_sub(beat) < WATCH_FRESH_NS
    }

    /// The watcher that beats, if it beats: what a lifeline must say to be in its hands.
    /// Zero if nobody watches.
    #[must_use]
    pub fn watching(&self) -> u32 {
        if self.fresh() {
            self.page.w32(OFF_GENERATION).load(SeqCst)
        } else {
            0
        }
    }
}

/// Watches the lifelines of a domain from a thread of its own (the daemon runs one): the
/// kernel says when each process dies (a pidfd per process), and its word is marked at
/// once; meanwhile, a beat says that it is being watched. Stops when dropped.
pub struct Watcher {
    _worker: crate::Worker,
}

impl Watcher {
    /// Starts watching under `base`.
    pub fn start(base: &Path) -> Result<Self> {
        let watch = Watch::create(base)?;
        let base = base.to_path_buf();
        let worker =
            crate::Worker::spawn("crom-lifelines", move |stop| watch_loop(&base, &watch, stop)).map_err(Error::Io)?;
        Ok(Watcher { _worker: worker })
    }
}

// A process being watched: its lifeline, and what the kernel tells of it (`None` where
// pidfds do not exist: it is looked at in /proc instead).
struct Watched {
    line: Lifeline,
    pidfd: Option<std::os::fd::OwnedFd>,
}

fn watch_loop(base: &Path, watch: &Watch, stop: &crate::Stop) {
    // A death is news for the daemon of the domain (its records and slots are cleaned):
    // whoever marks it rings (Lifeline::mark_dead).
    let mut watched: std::collections::HashMap<(u32, u64), Watched> = std::collections::HashMap::new();
    while !stop.stopped() {
        watch.beat();
        // Who came: watched from now on. Who was marked by somebody else: forgotten.
        let present: HashSet<(u32, u64)> = listed(base).into_iter().collect();
        watched.retain(|key, w| present.contains(key) && !w.line.dead());
        for &(pid, start) in &present {
            if watched.contains_key(&(pid, start)) {
                continue;
            }
            let Some(line) = Lifeline::open(base, pid, start) else { continue };
            let pidfd = crate::sys::pidfd_open(pid);
            // After the pidfd: the process it names is the one of the lifeline, or that
            // one is already gone.
            if !proc::is_alive(pid, start) {
                line.mark_dead();
                continue;
            }
            // In hand: the readers may stop looking at /proc for it. Not without a pidfd,
            // which would only be looked at every beat.
            if pidfd.is_some() {
                line.page.w32(OFF_WATCHED).store(watch.generation(), SeqCst);
            }
            watched.insert((pid, start), Watched { line, pidfd });
        }
        // Until the next beat: as soon as one dies, it is marked.
        let keys: Vec<(u32, u64)> = watched.iter().filter(|(_, w)| w.pidfd.is_some()).map(|(k, _)| *k).collect();
        let mut polls: Vec<libc::pollfd> = keys
            .iter()
            .map(|k| {
                use std::os::fd::AsRawFd;
                let fd = watched[k].pidfd.as_ref().map_or(-1, AsRawFd::as_raw_fd);
                libc::pollfd { fd, events: libc::POLLIN, revents: 0 }
            })
            .collect();
        let timeout = i32::try_from(BEAT_EVERY.as_millis()).unwrap_or(100);
        if polls.is_empty() {
            stop.sleep(BEAT_EVERY);
        } else {
            let ready = crate::sys::poll(&mut polls, timeout).unwrap_or(0);
            if ready > 0 {
                for (poll, key) in polls.iter().zip(&keys) {
                    if poll.revents != 0 {
                        if let Some(w) = watched.remove(key) {
                            w.line.mark_dead();
                        }
                    }
                }
            }
        }
        // Without pidfds, /proc.
        watched.retain(|_, w| w.pidfd.is_some() || w.line.check());
    }
    watch.stop();
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, Instant};

    struct Dir(PathBuf);

    impl Dir {
        fn new(tag: &str) -> Self {
            static N: AtomicU32 = AtomicU32::new(0);
            let path = PathBuf::from(format!(
                "/dev/shm/crom-lifeline-{}-{}-{tag}",
                std::process::id(),
                N.fetch_add(1, SeqCst)
            ));
            let _ = std::fs::remove_dir_all(&path);
            std::fs::create_dir_all(&path).unwrap();
            Dir(path)
        }
    }

    impl Drop for Dir {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    fn until(what: &str, limit: Duration, mut f: impl FnMut() -> bool) {
        let start = Instant::now();
        while !f() {
            assert!(start.elapsed() < limit, "{what}");
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    // A child that lives until it is killed, with its start time.
    fn sleeper() -> (std::process::Child, u32, u64) {
        let child = std::process::Command::new("sleep").arg("30").spawn().unwrap();
        let pid = child.id();
        let mut start = None;
        until("the child appears", Duration::from_secs(5), || {
            start = proc::start_time(pid);
            start.is_some()
        });
        (child, pid, start.unwrap())
    }

    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn a_process_has_one_while_it_has_writers_and_it_reads_alive() {
        let dir = Dir::new("own");
        let (first, second) = (own(&dir.0).unwrap(), own(&dir.0).unwrap());
        let pid = proc::own_pid();
        let start = proc::start_time(pid).unwrap();
        assert_eq!(listed(&dir.0), vec![(pid, start)]);
        let line = Lifeline::open(&dir.0, pid, start).unwrap();
        assert!(!line.dead() && line.check() && !line.dead());
        // Another start time, or another pid, is somebody else.
        assert!(Lifeline::open(&dir.0, pid, start + 1).is_none());
        assert!(Lifeline::open(&dir.0, pid + 1, start).is_none());
        // Gone with the last writer, directory included; and made again with the next.
        drop(first);
        assert_eq!(listed(&dir.0), vec![(pid, start)]);
        drop(second);
        assert!(!dir.0.join(DIR).exists());
        let again = own(&dir.0).unwrap();
        assert_eq!(listed(&dir.0), vec![(pid, start)]);
        drop(again);
        // Who had it mapped still reads it, alive.
        assert!(!line.dead());
    }

    // Verifies SR-6.
    #[test]
    #[cfg_attr(miri, ignore = "starts a process, which Miri cannot")]
    fn whoever_finds_a_process_dead_marks_it_for_everybody() {
        let dir = Dir::new("check");
        let (mut child, pid, start) = sleeper();
        create(&dir.0, pid, start).unwrap();
        let (a, b) = (Lifeline::open(&dir.0, pid, start).unwrap(), Lifeline::open(&dir.0, pid, start).unwrap());
        assert!(a.check() && !b.dead());
        child.kill().unwrap();
        child.wait().unwrap();
        assert!(!a.check());
        // The other one knows without looking, and the file is gone.
        assert!(b.dead() && !b.check());
        assert!(listed(&dir.0).is_empty());
    }

    // Verifies SR-17.
    #[test]
    #[cfg_attr(miri, ignore = "starts a process, which Miri cannot")]
    fn what_dead_processes_left_is_swept_when_a_process_makes_its_own() {
        let dir = Dir::new("sweep");
        let (mut child, pid, start) = sleeper();
        create(&dir.0, pid, start).unwrap();
        child.kill().unwrap();
        child.wait().unwrap();
        // Garbage with a name that is not a process is left alone.
        std::fs::write(dir.0.join(DIR).join("not-a-process"), b"x").unwrap();
        let mine = own(&dir.0).unwrap();
        let me = (proc::own_pid(), proc::start_time(proc::own_pid()).unwrap());
        assert_eq!(listed(&dir.0), vec![me]);
        drop(mine);
    }

    // A lifeline is believed only of the process it names; garbage of a dead process is
    // swept; marking twice rings once; the watcher lets go of what is gone or marked, and
    // passes over what is not a lifeline.
    // Verifies SR-6, SR-7, SR-17.
    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn only_what_names_its_process_is_a_lifeline_and_the_watcher_lets_go() {
        let dir = Dir::new("names");
        let (mut child, pid, start) = sleeper();
        create(&dir.0, pid, start).unwrap();
        // The same page under the name of another start, or of another process: not it.
        std::fs::copy(path(&dir.0, pid, start), path(&dir.0, pid, start + 1)).unwrap();
        assert!(Lifeline::open(&dir.0, pid, start + 1).is_none());
        std::fs::copy(path(&dir.0, pid, start), path(&dir.0, pid + 1, start)).unwrap();
        assert!(Lifeline::open(&dir.0, pid + 1, start).is_none());
        std::fs::remove_file(path(&dir.0, pid, start + 1)).unwrap();
        std::fs::remove_file(path(&dir.0, pid + 1, start)).unwrap();
        // The watcher takes the child, passes over garbage, lets go of what another marks.
        std::fs::write(path(&dir.0, 1, 1), b"not a lifeline").unwrap();
        let watcher = Watcher::start(&dir.0).unwrap();
        let view = WatchView::open(&dir.0).unwrap();
        let line = Lifeline::open(&dir.0, pid, start).unwrap();
        until("in hand", Duration::from_secs(2), || line.watched_by(view.watching()));
        // Marked by somebody else (the kernel will tell the watcher too: one ring only),
        // with an epoch that cannot be opened: still marked.
        std::fs::create_dir(dir.0.join(crate::names::EPOCH)).unwrap();
        line.mark_dead();
        line.mark_dead();
        assert!(line.dead());
        std::fs::remove_dir(dir.0.join(crate::names::EPOCH)).unwrap();
        // A second child whose lifeline is taken away while it is watched.
        let (mut other, opid, ostart) = sleeper();
        create(&dir.0, opid, ostart).unwrap();
        let oline = Lifeline::open(&dir.0, opid, ostart).unwrap();
        until("in hand", Duration::from_secs(2), || oline.watched_by(view.watching()));
        std::fs::remove_file(path(&dir.0, opid, ostart)).unwrap();
        std::thread::sleep(BEAT_EVERY * 3);
        assert!(view.fresh(), "the watcher goes on");
        assert!(dir.0.join(DIR).join("1-1").exists(), "garbage is not the watcher's to remove");
        drop(watcher);
        for c in [&mut child, &mut other] {
            c.kill().unwrap();
            c.wait().unwrap();
        }
        // Garbage named as a process that is gone: swept when a process makes its own.
        let dead = (pid, start);
        std::fs::write(path(&dir.0, dead.0, dead.1), b"short").unwrap();
        let mine = own(&dir.0).unwrap();
        assert!(!path(&dir.0, dead.0, dead.1).exists());
        drop(mine);
        // A beat that is too short is nobody's.
        std::fs::write(WatchView::path(&dir.0), b"short").unwrap();
        assert!(WatchView::open(&dir.0).is_none());
    }

    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn a_truncated_or_foreign_file_is_no_lifeline() {
        let dir = Dir::new("bad");
        std::fs::create_dir_all(dir.0.join(DIR)).unwrap();
        std::fs::write(path(&dir.0, 1, 2), b"short").unwrap();
        assert!(Lifeline::open(&dir.0, 1, 2).is_none());
        std::fs::write(path(&dir.0, 1, 3), [0u8; SIZE]).unwrap();
        assert!(Lifeline::open(&dir.0, 1, 3).is_none());
        assert!(WatchView::open(&dir.0).is_none());
    }

    // Verifies SR-6.
    #[test]
    #[cfg_attr(miri, ignore = "starts a process, which Miri cannot")]
    fn the_watcher_marks_a_death_as_soon_as_it_happens_and_says_it_watches() {
        let dir = Dir::new("watch");
        let (mut child, pid, start) = sleeper();
        create(&dir.0, pid, start).unwrap();
        let line = Lifeline::open(&dir.0, pid, start).unwrap();
        let watcher = Watcher::start(&dir.0).unwrap();
        let view = WatchView::open(&dir.0).unwrap();
        assert!(view.fresh());
        // Taken by the watcher: in its hands, and alive.
        until("in hand", Duration::from_secs(2), || line.watched_by(view.watching()));
        assert!(!line.dead());
        child.kill().unwrap();
        let killed = Instant::now();
        // Marked by the watcher, without anybody looking: well before its next beat.
        until("marked dead", Duration::from_secs(2), || line.dead());
        assert!(killed.elapsed() < BEAT_EVERY * 3, "{:?}", killed.elapsed());
        child.wait().unwrap();
        // One that comes later, and dies before the watcher can look, is marked too.
        let (mut late, pid, start) = sleeper();
        create(&dir.0, pid, start).unwrap();
        let line = Lifeline::open(&dir.0, pid, start).unwrap();
        late.kill().unwrap();
        late.wait().unwrap();
        until("marked dead", Duration::from_secs(2), || line.dead());
        assert!(view.fresh());
        // Stopped: nobody watches, at once.
        drop(watcher);
        assert!(!view.fresh());
    }

    // Verifies SR-6.
    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn a_beat_that_stops_coming_is_not_believed() {
        let dir = Dir::new("stale");
        let watch = Watch::create(&dir.0).unwrap();
        let view = WatchView::open(&dir.0).unwrap();
        assert!(view.fresh());
        // A beat older than what is believed, as left by a daemon that died.
        watch.page.w64(OFF_BEAT).store(proc::monotonic_ns().saturating_sub(WATCH_FRESH_NS + 1).max(1), SeqCst);
        assert!(!view.fresh());
        watch.beat();
        assert!(view.fresh());
    }
}

#[cfg(test)]
mod generations {
    use super::*;
    use std::time::{Duration, Instant};

    // Verifies SR-6.
    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn what_a_watcher_had_in_hand_is_not_believed_of_the_next_one() {
        let dir = PathBuf::from(format!("/dev/shm/crom-lifeline-{}-generations", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let mine = own(&dir).unwrap();
        let me = proc::own_pid();
        let line = Lifeline::open(&dir, me, proc::start_time(me).unwrap()).unwrap();
        // Nobody watches: nothing is in anybody's hands.
        assert!(!line.watched_by(0));
        let first = Watcher::start(&dir).unwrap();
        let view = WatchView::open(&dir).unwrap();
        let start = Instant::now();
        while !line.watched_by(view.watching()) {
            assert!(start.elapsed() < Duration::from_secs(2));
            std::thread::sleep(Duration::from_millis(2));
        }
        let generation = view.watching();
        drop(first);
        // Gone: nobody watches, whatever the lifeline says.
        assert_eq!(view.watching(), 0);
        // The next one has another generation: until it takes the process, it is not in
        // its hands.
        let watch = Watch::create(&dir).unwrap();
        assert_ne!(watch.generation(), generation);
        assert!(view.fresh() && !line.watched_by(view.watching()));
        drop((watch, line, mine));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
