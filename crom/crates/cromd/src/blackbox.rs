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

//! The black box in the daemon (D-109): its voice, the one place where what happens in the
//! daemon is told (its log, and the box); and the archiver, the only one that writes the box
//! to disk: what is new once a second, an important event at once and synced, and a frozen
//! copy of the ring for each incident.

use crom::blackbox::{disk, makes_incident, Entry, Kind};
use crom::report::Teller;
use crom::{Domain, Level};
use crom_shm::blackbox::BoxRing;
use crom_shm::boxring::{Read, Record};
use std::fs::{File, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, RwLock};
use std::time::{Duration, Instant};

/// How the daemon tells what happens: `cromd: <text>` on its console, and an event in the
/// box while it is on. Clones share it: turned on once, every holder keeps.
#[derive(Clone, Default)]
pub(crate) struct Voice(Arc<RwLock<Teller>>);

impl Voice {
    /// Tells it: `cromd: <kind>: <text>` on the console.
    pub(crate) fn say(&self, kind: Kind, level: Level, text: &str) {
        eprintln!("cromd: {}: {text}", kind.word());
        self.0.read().unwrap_or_else(|e| e.into_inner()).keep(kind, level, "cromd", text);
    }

    /// Tells it on the console only when `verbose` (the quieter log of the daemon); kept
    /// in the box always.
    pub(crate) fn log(&self, verbose: bool, kind: Kind, level: Level, text: &str) {
        if verbose {
            eprintln!("cromd: {}: {text}", kind.word());
        }
        self.0.read().unwrap_or_else(|e| e.into_inner()).keep(kind, level, "cromd", text);
    }

    // Follows the box of `domain` as it is now: on or off.
    fn follow(&self, domain: &Domain) {
        *self.0.write().unwrap_or_else(|e| e.into_inner()) = Teller::fresh(domain);
    }
}

// The longest a record reserved and not written is waited for: its writer died midway.
const STUCK: Duration = Duration::from_millis(100);
// What is new goes to disk at least this often.
const EVERY: Duration = Duration::from_secs(1);
// Records written over before they were kept: said at most this often.
const LOST_EVERY: Duration = Duration::from_secs(10);

/// The archiver of a domain, running while it lives.
pub(crate) struct Archiver {
    stop: Arc<AtomicBool>,
    ring: Arc<BoxRing>,
    worker: Option<crom_shm::Worker>,
    // Its directory on disk is its own while it runs: two domains of one id (other
    // CROM_SHM_DIR) would cut each other's pieces.
    _dir: crom_shm::FileLock,
}

impl Archiver {
    /// Whether the black box of `domain` is on: declared, or a ring somebody opened.
    pub(crate) fn wanted(domain: &Domain) -> bool {
        domain.blackbox_settings().exists() || BoxRing::exists(domain.shm_dir())
    }

    /// Starts archiving the box of `domain`; `voice` tells it from now on.
    pub(crate) fn start(domain: &Domain, voice: &Voice) -> std::io::Result<Archiver> {
        let ring = BoxRing::open(domain.shm_dir(), crom_shm::blackbox::DEFAULT_RING_BYTES)
            .map_err(|e| std::io::Error::other(e.to_string()))?;
        let ring = Arc::new(ring);
        let dir = disk::dir_to_use(domain);
        {
            use std::os::unix::fs::DirBuilderExt;
            std::fs::DirBuilder::new().recursive(true).mode(0o700).create(&dir)?;
        }
        let held = crom_shm::FileLock::try_acquire(&dir.join(".lock"))?
            .ok_or_else(|| std::io::Error::other(format!("another daemon keeps its black box in {}", dir.display())))?;
        // Said in the domain, for whoever looks (`crom blackbox`), whatever their environment.
        crom_shm::files::write_atomic(
            &domain.blackbox_where(),
            format!("{}\n", dir.display()).as_bytes(),
            crom_shm::files::Durable::No,
        )?;
        let pieces = Pieces::open(&dir, (disk::size(domain) / disk::PIECES).max(64 * 1024))?;
        std::fs::create_dir_all(dir.join("incidents"))?;
        let stop = Arc::new(AtomicBool::new(false));
        let work = Work {
            ring: ring.clone(),
            pieces,
            dir,
            kept: disk::incidents_kept(domain),
            stop: stop.clone(),
            voice: voice.clone(),
        };
        let worker = crom_shm::Worker::spawn("crom-blackbox", move |_| {
            // An essential thread: it wakes every second anyway, and answers then (Aud-9).
            let pulse = crate::health::register("black box", || {});
            work.run(&pulse);
        })?;
        voice.follow(domain);
        Ok(Archiver { stop, ring, worker: Some(worker), _dir: held })
    }

    /// Stops it, with what is new on disk; `voice` no longer keeps.
    pub(crate) fn stop(mut self, domain: &Domain, voice: &Voice) {
        self.end();
        voice.follow(domain);
    }

    fn end(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        // It sleeps on the word of important events.
        self.ring.alarm();
        drop(self.worker.take());
    }

    /// Why its thread ended, if a panic ended it: the box is kept no more.
    pub(crate) fn died(&self) -> Option<String> {
        self.worker.as_ref().and_then(crom_shm::Worker::died)
    }
}

impl Drop for Archiver {
    fn drop(&mut self) {
        self.end();
    }
}

struct Work {
    ring: Arc<BoxRing>,
    pieces: Pieces,
    dir: PathBuf,
    kept: usize,
    stop: Arc<AtomicBool>,
    // What goes wrong here, in the log and in the box itself.
    voice: Voice,
}

impl Work {
    fn run(mut self, pulse: &crate::health::Registered) {
        let ring = self.ring.clone();
        // Where it was left, unless the ring is not the one it was left in.
        let mut at = ring.archived();
        if at > ring.cursor() {
            at = 0;
        }
        let mut seen = ring.important();
        let mut stuck: Option<Instant> = None;
        let mut incident: Option<(Instant, i64, &'static str)> = None;
        let mut lost = crom::report::Rarely::new(LOST_EVERY);
        // A disk that cannot be written is said as rarely: what it says goes to the box too.
        let mut unwritten = crom::report::Rarely::new(LOST_EVERY);
        loop {
            pulse.answer();
            let ending = self.stop.load(Ordering::SeqCst);
            let mut wait = EVERY;
            if stuck.is_some() {
                wait = Duration::from_millis(20);
            }
            if let Some((due, ..)) = incident {
                wait = wait.min(due.saturating_duration_since(Instant::now()));
            }
            if !ending {
                ring.wait_important(seen, wait);
            }
            let important = ring.important();
            let urgent = important != seen || ending;
            seen = important;
            loop {
                match ring.read(at) {
                    Read::Good(record, next) => {
                        stuck = None;
                        let entry = Entry::of(&record);
                        if incident.is_none() && makes_incident(entry.kind, entry.level) {
                            let cause = entry.kind.map_or("event", Kind::word);
                            incident = Some((Instant::now() + disk::INCIDENT_AFTER, record.wall_ns, cause));
                        }
                        self.pieces.push(&record);
                        at = next;
                    }
                    Read::NotYet if at < ring.cursor() => {
                        // Reserved and not written: waited for a while, then left behind.
                        if stuck.get_or_insert_with(Instant::now).elapsed() < STUCK {
                            break;
                        }
                        stuck = None;
                        lost.count();
                        at = ring.resync(at + 1).unwrap_or_else(|| ring.cursor());
                    }
                    Read::NotYet => break,
                    Read::Bad => {
                        lost.count();
                        at = ring.resync(at).unwrap_or_else(|| ring.cursor());
                    }
                }
            }
            match self.pieces.flush(urgent) {
                Ok(()) => ring.set_archived(at),
                Err(e) => {
                    if let Some(n) = unwritten.note() {
                        let text = format!("blackbox: cannot write {} ({n} time(s)): {e}", self.dir.display());
                        self.voice.say(Kind::Log, Level::Error, &text);
                    }
                }
            }
            if let Some(n) = lost.due() {
                let text = format!("blackbox: {n} record(s) written over or left half written before kept");
                self.voice.say(Kind::Log, Level::Error, &text);
            }
            if let Some((due, wall_ns, cause)) = incident {
                if Instant::now() >= due || ending {
                    incident = None;
                    if let Err(e) = self.freeze(wall_ns, cause) {
                        let text = format!("blackbox: cannot keep the incident: {e}");
                        self.voice.say(Kind::Log, Level::Error, &text);
                    }
                }
            }
            if ending {
                return;
            }
        }
    }

    // A copy of everything the ring holds, as an incident; only the last ones are kept.
    fn freeze(&self, wall_ns: i64, cause: &str) -> std::io::Result<()> {
        let ring = &self.ring;
        let mut bytes = Vec::new();
        let mut at = ring.resync(ring.cursor().saturating_sub(ring.capacity()));
        while let Some(p) = at {
            match ring.read(p) {
                Read::Good(record, next) => {
                    bytes.extend_from_slice(&disk::encode(&record));
                    at = Some(next);
                }
                Read::NotYet if p < ring.cursor() => at = ring.resync(p + 1),
                Read::NotYet => break,
                Read::Bad => at = ring.resync(p),
            }
        }
        let dir = self.dir.join("incidents");
        let path = dir.join(disk::incident_name(wall_ns, cause));
        crom_shm::files::write_atomic(&path, &bytes, crom_shm::files::Durable::Yes)?;
        let all = disk::incidents(&self.dir);
        for old in all.iter().take(all.len().saturating_sub(self.kept)) {
            let _ = std::fs::remove_file(old);
        }
        sync_dir(&dir)
    }
}

fn sync_dir(dir: &Path) -> std::io::Result<()> {
    File::open(dir)?.sync_all()
}

/// The box on disk: pieces of about `each` bytes, the oldest gone when there are too many.
pub(crate) struct Pieces {
    dir: PathBuf,
    each: u64,
    file: File,
    number: u64,
    len: u64,
    pending: Vec<u8>,
}

impl Pieces {
    // `dir` is made by whoever keeps the pieces, as it must be (D-142).
    pub(crate) fn open(dir: &Path, each: u64) -> std::io::Result<Pieces> {
        let last = disk::pieces(dir).last().and_then(|p| {
            let n = p.file_name()?.to_str()?.strip_prefix("box-")?.strip_suffix(".crombox")?.parse().ok()?;
            Some((n, std::fs::metadata(p).ok()?.len()))
        });
        // The newest goes on while it has room.
        let (number, fresh) = match last {
            Some((n, len)) if len < each => (n, false),
            Some((n, _)) => (n + 1, true),
            None => (0, true),
        };
        let file = OpenOptions::new().create(true).append(true).open(Self::path(dir, number))?;
        let len = file.metadata()?.len();
        let pieces = Pieces { dir: dir.to_path_buf(), each, file, number, len, pending: Vec::new() };
        if fresh {
            sync_dir(dir)?;
        }
        Ok(pieces)
    }

    fn path(dir: &Path, number: u64) -> PathBuf {
        dir.join(format!("box-{number}.crombox"))
    }

    pub(crate) fn push(&mut self, record: &Record) {
        self.pending.extend_from_slice(&disk::encode(record));
    }

    // What is pending, to disk; synced when `sync`. A piece full starts the next.
    pub(crate) fn flush(&mut self, sync: bool) -> std::io::Result<()> {
        if !self.pending.is_empty() {
            self.file.write_all(&self.pending)?;
            self.len += self.pending.len() as u64;
            self.pending.clear();
            if sync {
                self.file.sync_data()?;
            }
        }
        if self.len >= self.each {
            self.file.sync_data()?;
            self.number += 1;
            self.file = OpenOptions::new().create(true).append(true).open(Self::path(&self.dir, self.number))?;
            self.len = 0;
            let all = disk::pieces(&self.dir);
            for old in all.iter().take(all.len().saturating_sub(disk::PIECES as usize)) {
                std::fs::remove_file(old)?;
            }
            sync_dir(&self.dir)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record(n: u8) -> Record {
        Record { kind: 9, level: 30, pid: 1, mono_ns: 1, wall_ns: 1, domain_ns: 1, bytes: vec![n; 100] }
    }

    // Two domains whose boxes go to one directory: the second waits its turn, it does not
    // cut the pieces of the first.
    #[test]
    fn a_directory_of_a_box_is_one_daemon_s_at_a_time() {
        use crom::DomainTable as _;
        let base = std::path::PathBuf::from(format!("/dev/shm/crom-boxdir-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&base);
        let shared = base.join("box");
        let settings = crom::blackbox::Settings { dir: Some(shared.clone()), ..Default::default() };
        let (a, b) = (Domain::with_dir(5, base.join("a")).unwrap(), Domain::with_dir(5, base.join("b")).unwrap());
        settings.write(&a).unwrap();
        settings.write(&b).unwrap();
        let voice = Voice::default();
        let first = Archiver::start(&a, &voice).unwrap();
        let refused = Archiver::start(&b, &voice).err().expect("the second is refused");
        assert!(refused.to_string().contains("another daemon keeps its black box in"), "{refused}");
        use std::os::unix::fs::PermissionsExt;
        assert_eq!(std::fs::metadata(&shared).unwrap().permissions().mode() & 0o777, 0o700);
        first.stop(&a, &voice);
        let second = Archiver::start(&b, &voice).unwrap();
        second.stop(&b, &voice);
        std::fs::remove_dir_all(&base).unwrap();
    }

    #[test]
    fn pieces_rotate_and_the_oldest_go() {
        let dir = std::env::temp_dir().join(format!("crom-pieces-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        assert!(Pieces::open(&dir, 1000).is_err(), "its directory is not made here");
        std::fs::create_dir_all(&dir).unwrap();
        let mut p = Pieces::open(&dir, 1000).unwrap();
        for n in 0..100 {
            p.push(&record(n));
            p.flush(n % 7 == 0).unwrap();
        }
        let pieces = disk::pieces(&dir);
        assert_eq!(pieces.len() as u64, disk::PIECES);
        // Only whole records, the newest ones, in order.
        let back = disk::read_all(&dir);
        let numbers: Vec<u8> = back.iter().map(|r| r.bytes[0]).collect();
        assert!(numbers.windows(2).all(|w| w[1] == w[0] + 1), "{numbers:?}");
        assert_eq!(*numbers.last().unwrap(), 99);
        // Opened again, it goes on in the newest.
        drop(p);
        let mut p = Pieces::open(&dir, 1000).unwrap();
        p.push(&record(100));
        p.flush(true).unwrap();
        assert_eq!(disk::read_all(&dir).last().unwrap().bytes[0], 100);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
