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

//! The black box (D-109): what happened, written by the components and the daemon into a
//! ring in the shared memory of the domain, which the daemon copies to disk. Off unless the
//! system declares it (`blackbox:` in its file, which puts `.blackbox` in the domain) or a
//! process asks for it (`CROM_BLACKBOX=1`). Writing a record is memory only: no system call,
//! no allocation, never waits; an important one (a warning or worse) wakes the daemon
//! afterwards, between cycles when it was written inside a step. What goes in is told by
//! [`crate::report`], the only writer.

use crate::log::Level;
use crom_core::domain::Domain;
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

/// The variable that turns the black box on for a process: `1`.
pub const VARIABLE: &str = "CROM_BLACKBOX";

/// What a record is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum Kind {
    /// A transition of the life cycle, made or refused.
    Lifecycle = 1,
    /// A reaction: to deadlines missed, to stale inputs.
    Reaction = 2,
    /// Late: cycles over their deadline, steps over their budget, inputs stale; summed up.
    Late = 3,
    /// A step that never ended.
    Stuck = 4,
    /// A fault made on purpose (D-106).
    Fault = 5,
    /// The time of the domain started again.
    TimeReset = 6,
    /// What the seal refused.
    Sealed = 7,
    /// A parameter that changed.
    Parameter = 8,
    /// A message of a component's logger.
    Log = 9,
    /// A change of mode (D-105).
    Mode = 10,
    /// A process that started or died.
    Process = 11,
    /// The router, lost or reached.
    Router = 12,
    /// The source of the clock of the domain changed.
    Clock = 13,
    /// A mark somebody left (`crom blackbox mark`).
    Mark = 14,
    /// Messages a reader refused because their check did not match (D-110).
    Integrity = 15,
    /// A component put back to work, or lost after its restarts (D-112).
    Restart = 16,
}

impl Kind {
    /// Its word, as `crom blackbox` says it.
    pub fn word(self) -> &'static str {
        match self {
            Kind::Lifecycle => "lifecycle",
            Kind::Reaction => "reaction",
            Kind::Late => "late",
            Kind::Stuck => "stuck",
            Kind::Fault => "fault",
            Kind::TimeReset => "time",
            Kind::Sealed => "sealed",
            Kind::Parameter => "parameter",
            Kind::Log => "log",
            Kind::Mode => "mode",
            Kind::Process => "process",
            Kind::Router => "router",
            Kind::Clock => "clock",
            Kind::Mark => "mark",
            Kind::Integrity => "integrity",
            Kind::Restart => "restart",
        }
    }

    /// The kind of a number, if it is one.
    pub fn of(code: u16) -> Option<Kind> {
        use Kind::*;
        [
            Lifecycle, Reaction, Late, Stuck, Fault, TimeReset, Sealed, Parameter, Log, Mode, Process, Router, Clock,
            Mark, Integrity, Restart,
        ]
        .into_iter()
        .find(|k| *k as u16 == code)
    }
}

/// The black box of a domain, open in this process.
pub(crate) struct DomainBox {
    ring: crom_shm::blackbox::BoxRing,
    clock: crate::Clock,
    pid: u32,
    // An important record was written inside a step: the daemon is woken after it.
    pending: AtomicBool,
}

impl DomainBox {
    fn open(domain: &Domain, bytes: usize) -> Option<DomainBox> {
        let ring = crom_shm::blackbox::BoxRing::open(domain.shm_dir(), bytes).ok()?;
        let clock = crate::Clock::of(domain).ok()?;
        Some(DomainBox { ring, clock, pid: std::process::id(), pending: AtomicBool::new(false) })
    }

    /// Writes an event (`who\ttext`, composed by [`crate::report`]). Memory only; an
    /// important one wakes the daemon now, or after the step when `in_step`.
    pub(crate) fn note(&self, kind: Kind, level: Level, event: &[u8], in_step: bool) {
        let head = crom_shm::boxring::Head {
            kind: kind as u16,
            level: level as u8,
            pid: self.pid,
            mono_ns: crom_shm::monotonic_now_ns(),
            wall_ns: crom_shm::system_now_ns(),
            domain_ns: self.clock.now().nanoseconds(),
        };
        let important = level >= Level::Warn;
        self.ring.append(&head, event, important);
        if important {
            if in_step {
                self.pending.store(true, Ordering::Release);
            } else {
                self.ring.alarm();
            }
        }
    }

    /// After a step: wakes the daemon if an important record was written inside it.
    pub(crate) fn after_step(&self) {
        if self.pending.swap(false, Ordering::AcqRel) {
            self.ring.alarm();
        }
    }
}

/// What the black box of a domain is declared with (`blackbox:` in the system file, `crom
/// blackbox on`): the lines of its `.blackbox`, the one place they are written and read.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Settings {
    /// The ring in shared memory, in bytes (2 MiB if none).
    pub ring: Option<u64>,
    /// How much to keep on disk, in bytes (16 MiB if none).
    pub size: Option<u64>,
    /// How many incidents to keep (20 if none).
    pub incidents: Option<usize>,
    /// Where to keep it (`$XDG_STATE_HOME/crom/blackbox/<domain>` if none).
    pub dir: Option<PathBuf>,
}

impl Settings {
    /// As the lines of `.blackbox`.
    pub fn encode(&self) -> String {
        let ring = self.ring.unwrap_or(crom_shm::blackbox::DEFAULT_RING_BYTES as u64);
        let mut w = crom_core::record::Writer::new("blackbox", 1);
        w.line(&["ring".to_string(), ring.to_string()]);
        if let Some(size) = self.size {
            w.line(&["size".to_string(), size.to_string()]);
        }
        if let Some(n) = self.incidents {
            w.line(&["incidents".to_string(), n.to_string()]);
        }
        if let Some(dir) = &self.dir {
            w.line(&["dir".to_string(), dir.display().to_string()]);
        }
        w.finish()
    }

    /// From the lines of `.blackbox`; what is not understood is an error.
    pub fn decode(text: &str) -> Result<Settings, String> {
        let (_, lines) = crom_core::record::read(text, "blackbox", 1).map_err(|e| e.to_string())?;
        let mut s = Settings::default();
        for line in &lines {
            let [key, value] = line.fields.as_slice() else {
                return Err(format!("blackbox: line {}: '{}' is not a setting", line.number, line.fields.join(" ")));
            };
            let (key, value) = (key.as_str(), value.as_str());
            let number =
                || value.trim().parse::<u64>().map_err(|_| format!("blackbox: {key} '{value}' is not a number"));
            match key {
                "ring" => s.ring = Some(number()?),
                "size" => s.size = Some(number()?),
                "incidents" => s.incidents = Some(usize::try_from(number()?).map_err(|e| e.to_string())?),
                "dir" => s.dir = Some(PathBuf::from(value.trim())),
                _ => return Err(format!("blackbox: unknown setting '{key}'")),
            }
        }
        Ok(s)
    }

    /// Those of `domain`, if its black box is declared there. Ones that do not read were
    /// still asked for: the box is on, with the defaults (better kept than lost).
    pub fn of(domain: &Domain) -> Option<Settings> {
        use crom_core::table::DomainTable as _;
        Settings::read(domain).unwrap_or_else(|_| Some(Settings::default()))
    }
}

/// How big a ring the domain asks for (its `.blackbox`), or the default.
fn ring_bytes(domain: &Domain) -> Option<usize> {
    let asked = crom_shm::env::var_flag(VARIABLE, false);
    let settings = Settings::of(domain);
    let sealed = crate::sealed::of_domain(domain).ok().flatten().is_some_and(|s| s.blackbox);
    if settings.is_none() && !asked && !sealed {
        return None;
    }
    let ring = settings.and_then(|s| s.ring).and_then(|r| usize::try_from(r).ok());
    Some(ring.unwrap_or(crom_shm::blackbox::DEFAULT_RING_BYTES))
}

/// The black box of `domain`, if it is on now: decided anew (the daemon follows `crom
/// blackbox on` and `off`; a component decides once, with [`of`]).
pub(crate) fn open(domain: &Domain) -> Option<Arc<DomainBox>> {
    ring_bytes(domain).and_then(|bytes| DomainBox::open(domain, bytes)).map(Arc::new)
}

/// The black box of `domain` for this process, if it is on. Decided once per domain.
pub(crate) fn of(domain: &Domain) -> Option<Arc<DomainBox>> {
    type Opened = Mutex<HashMap<PathBuf, Option<Arc<DomainBox>>>>;
    static OPENED: OnceLock<Opened> = OnceLock::new();
    let opened = OPENED.get_or_init(Opened::default);
    let mut opened = opened.lock().unwrap_or_else(|e| e.into_inner());
    opened.entry(domain.shm_dir().to_path_buf()).or_insert_with(|| open(domain)).clone()
}

/// Whether an event makes an incident (a copy kept apart): anything of `ERROR` or worse
/// but what loggers say, which only does when `FATAL`; and a mark.
pub fn makes_incident(kind: Option<Kind>, level: Level) -> bool {
    match kind {
        Some(Kind::Mark) => true,
        Some(Kind::Log) => level >= Level::Fatal,
        _ => level >= Level::Error,
    }
}

/// One record as read back: when, who, what.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Entry {
    /// What it is (`None`: a kind this program does not know).
    pub kind: Option<Kind>,
    /// How grave: the levels of the log of ROS 2.
    pub level: Level,
    /// The process that wrote it.
    pub pid: u32,
    /// When, on the monotonic clock of the machine.
    pub mono_ns: u64,
    /// When, on the wall.
    pub wall_ns: i64,
    /// When, on the clock of the domain.
    pub domain_ns: i64,
    /// Who: the component or the daemon.
    pub source: String,
    /// What.
    pub text: String,
}

impl Entry {
    /// From a record of the ring.
    pub fn of(record: &crom_shm::boxring::Record) -> Entry {
        let all = String::from_utf8_lossy(&record.bytes);
        let (source, text) = all.split_once('\t').unwrap_or(("", &all));
        Entry {
            kind: Kind::of(record.kind),
            level: Level::from_code(record.level),
            pid: record.pid,
            mono_ns: record.mono_ns,
            wall_ns: record.wall_ns,
            domain_ns: record.domain_ns,
            source: source.to_string(),
            text: text.to_string(),
        }
    }
}

/// The black box on disk (written only by the daemon): files of records, each one framed
/// and with its CRC, so that one cut by a power loss is skipped and the rest is read.
pub mod disk {
    use crom_core::domain::Domain;
    use crom_shm::boxring::{crc32c, Record};
    use std::path::{Path, PathBuf};

    const MAGIC: u32 = 0x5842_5243; // "CRBX"
    const HEAD: usize = 4 + 4 + 2 + 1 + 1 + 4 + 8 + 8 + 8 + 4;
    /// How much the black box keeps on disk when nothing says otherwise: 16 MiB.
    pub const DEFAULT_SIZE: u64 = 16 << 20;
    /// How many pieces it is kept in: the oldest goes when a new one starts.
    pub const PIECES: u64 = 4;
    /// How many incidents are kept when nothing says otherwise.
    pub const DEFAULT_INCIDENTS: usize = 20;
    /// How long after what made an incident it is frozen: what came after is kept too.
    pub const INCIDENT_AFTER: std::time::Duration = std::time::Duration::from_secs(5);
    /// The variable that says where the black box is kept (otherwise the configuration of the
    /// domain, or `$XDG_STATE_HOME/crom/blackbox/<domain>`).
    pub const DIR_VARIABLE: &str = "CROM_BLACKBOX_DIR";

    /// One record, framed for disk.
    pub fn encode(r: &Record) -> Vec<u8> {
        let mut out = Vec::with_capacity(HEAD + r.bytes.len());
        out.extend_from_slice(&MAGIC.to_le_bytes());
        out.extend_from_slice(&(r.bytes.len() as u32).to_le_bytes());
        out.extend_from_slice(&r.kind.to_le_bytes());
        out.push(r.level);
        out.push(0);
        out.extend_from_slice(&r.pid.to_le_bytes());
        out.extend_from_slice(&r.mono_ns.to_le_bytes());
        out.extend_from_slice(&r.wall_ns.to_le_bytes());
        out.extend_from_slice(&r.domain_ns.to_le_bytes());
        let crc = crc32c(crc32c(0, &out[4..]), &r.bytes);
        out.extend_from_slice(&crc.to_le_bytes());
        out.extend_from_slice(&r.bytes);
        out
    }

    /// The records of `bytes`, in order; what is cut or damaged is skipped.
    pub fn decode(bytes: &[u8]) -> Vec<Record> {
        let word = |at: usize, n: usize| bytes.get(at..at + n);
        let mut out = Vec::new();
        let mut at = 0;
        while at + HEAD <= bytes.len() {
            let magic = word(at, 4).map(|w| u32::from_le_bytes(w.try_into().unwrap_or_default()));
            if magic != Some(MAGIC) {
                at += 1;
                continue;
            }
            let u32_at = |o: usize| u32::from_le_bytes(bytes[at + o..at + o + 4].try_into().unwrap_or_default());
            let u64_at = |o: usize| u64::from_le_bytes(bytes[at + o..at + o + 8].try_into().unwrap_or_default());
            let len = u32_at(4) as usize;
            let end = at + HEAD + len;
            if end > bytes.len() {
                at += 1;
                continue;
            }
            let crc = u32_at(HEAD - 4);
            let payload = &bytes[at + HEAD..end];
            if crc32c(crc32c(0, &bytes[at + 4..at + HEAD - 4]), payload) != crc {
                at += 1;
                continue;
            }
            out.push(Record {
                kind: u16::from_le_bytes([bytes[at + 8], bytes[at + 9]]),
                level: bytes[at + 10],
                pid: u32_at(12),
                mono_ns: u64_at(16),
                wall_ns: u64_at(24) as i64,
                domain_ns: u64_at(32) as i64,
                bytes: payload.to_vec(),
            });
            at = end;
        }
        out
    }

    /// Where the black box of `domain` is kept on disk: where its daemon says, if it runs it;
    /// otherwise from the environment, the configuration, or the default.
    pub fn dir(domain: &Domain) -> PathBuf {
        if let Ok(d) = std::fs::read_to_string(domain.blackbox_where()) {
            if !d.trim().is_empty() {
                return PathBuf::from(d.trim());
            }
        }
        dir_to_use(domain)
    }

    /// Where the daemon is to keep the black box of `domain`: `CROM_BLACKBOX_DIR`, the
    /// configuration of the domain, or `$XDG_STATE_HOME/crom/blackbox/<domain>`.
    pub fn dir_to_use(domain: &Domain) -> PathBuf {
        if let Some(d) = std::env::var_os(DIR_VARIABLE).filter(|d| !d.is_empty()) {
            return PathBuf::from(d);
        }
        if let Some(d) = super::Settings::of(domain).and_then(|s| s.dir) {
            return d;
        }
        let state = std::env::var_os("XDG_STATE_HOME")
            .map(PathBuf::from)
            .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".local/state")))
            .unwrap_or_else(|| PathBuf::from("/tmp"));
        state.join("crom/blackbox").join(domain.id().to_string())
    }

    /// How much the black box of `domain` keeps on disk.
    pub fn size(domain: &Domain) -> u64 {
        super::Settings::of(domain).and_then(|s| s.size).unwrap_or(DEFAULT_SIZE)
    }

    /// How many incidents the black box of `domain` keeps.
    pub fn incidents_kept(domain: &Domain) -> usize {
        super::Settings::of(domain).and_then(|s| s.incidents).unwrap_or(DEFAULT_INCIDENTS)
    }

    /// The file of an incident made at `wall_ns` by `cause` (a word):
    /// `<date>-<time>-<cause>.crombox`, in UTC, so that names sort by time.
    pub fn incident_name(wall_ns: i64, cause: &str) -> String {
        let ms = crom_core::time::civil(wall_ns).milli;
        format!("{}.{ms:03}-{cause}.crombox", crom_core::time::file_stem(wall_ns))
    }

    /// The pieces in `dir`, oldest first (`box-<n>.crombox`).
    pub fn pieces(dir: &Path) -> Vec<PathBuf> {
        let mut found: Vec<(u64, PathBuf)> = std::fs::read_dir(dir)
            .into_iter()
            .flatten()
            .filter_map(|e| e.ok())
            .filter_map(|e| {
                let name = e.file_name().to_string_lossy().into_owned();
                let n = name.strip_prefix("box-")?.strip_suffix(".crombox")?.parse().ok()?;
                Some((n, e.path()))
            })
            .collect();
        found.sort();
        found.into_iter().map(|(_, p)| p).collect()
    }

    /// Every record kept in `dir`, oldest first.
    pub fn read_all(dir: &Path) -> Vec<Record> {
        pieces(dir).iter().filter_map(|p| std::fs::read(p).ok()).flat_map(|b| decode(&b)).collect()
    }

    /// The incidents kept in `dir`, oldest first.
    pub fn incidents(dir: &Path) -> Vec<PathBuf> {
        let mut found: Vec<PathBuf> = std::fs::read_dir(dir.join("incidents"))
            .into_iter()
            .flatten()
            .filter_map(|e| e.ok())
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|x| x == "crombox"))
            .collect();
        found.sort();
        found
    }
}

/// A record as the black box keeps it: what it is, who wrote it, when, and its bytes.
pub use crom_shm::boxring::Record;

/// The ring of the black box of a domain, read (D-125): what a tool needs to show what
/// happened and to follow what comes, without writing to it.
pub struct Ring(crom_shm::blackbox::BoxRing);

impl Ring {
    /// Whether the domain has a ring now: its box is on in some process.
    pub fn exists(domain: &Domain) -> bool {
        crom_shm::blackbox::BoxRing::exists(domain.shm_dir())
    }

    /// The ring of `domain`, if there is one: reading never makes it (that would turn the
    /// box on). `None` when the box is off.
    pub fn open(domain: &Domain) -> Result<Option<Ring>, crate::Error> {
        if !Ring::exists(domain) {
            return Ok(None);
        }
        crom_shm::blackbox::BoxRing::open(domain.shm_dir(), 0).map(|r| Some(Ring(r))).map_err(crate::Error::Shm)
    }

    /// Removes the ring of `domain` (the box is turned off): what is on disk stays.
    pub fn remove(domain: &Domain) -> std::io::Result<()> {
        crom_shm::blackbox::BoxRing::remove(domain.shm_dir())
    }

    /// Where the next record will be written.
    pub fn end(&self) -> u64 {
        self.0.cursor()
    }

    /// Up to where the daemon has the ring on disk.
    pub fn archived(&self) -> u64 {
        self.0.archived()
    }

    /// The good records from `at` on, and where they end: what was overwritten or damaged
    /// is skipped.
    pub fn read_from(&self, mut at: u64) -> (Vec<Record>, u64) {
        use crom_shm::boxring::Read;
        let ring = &self.0;
        let mut out = Vec::new();
        loop {
            match ring.read(at) {
                Read::Good(r, next) => {
                    out.push(r);
                    at = next;
                }
                Read::NotYet if at < ring.cursor() => match ring.resync(at + 1) {
                    Some(next) => at = next,
                    None => return (out, at),
                },
                Read::NotYet => return (out, at),
                Read::Bad => match ring.resync(at) {
                    Some(next) => at = next,
                    None => return (out, ring.cursor()),
                },
            }
        }
    }

    /// How many important records (a warning or worse) were written: what to wait on.
    pub fn important(&self) -> u32 {
        self.0.important()
    }

    /// Sleeps until an important record comes after `seen`, at most `timeout`.
    pub fn wait_important(&self, seen: u32, timeout: std::time::Duration) {
        self.0.wait_important(seen, timeout);
    }
}

/// Everything the black box of `domain` holds: what is on disk, then what the ring has that
/// is not on disk yet.
pub fn records(domain: &Domain) -> Vec<Record> {
    let mut records = disk::read_all(&disk::dir(domain));
    if let Ok(Some(ring)) = Ring::open(domain) {
        records.extend(ring.read_from(ring.archived()).0);
    }
    records
}

impl crom_core::table::DomainTable for Settings {
    const KIND: &'static str = "blackbox";
    fn path(domain: &Domain) -> PathBuf {
        domain.blackbox_settings()
    }
    fn encode(&self) -> String {
        Settings::encode(self)
    }
    fn decode(text: &str) -> Result<Self, String> {
        Settings::decode(text)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn settings_read_back_as_written_and_the_unknown_is_refused() {
        let s = Settings { ring: None, size: Some(32 << 20), incidents: Some(5), dir: Some("/var/box".into()) };
        let back = Settings::decode(&s.encode()).unwrap();
        assert_eq!(back, Settings { ring: Some(crom_shm::blackbox::DEFAULT_RING_BYTES as u64), ..s });
        assert_eq!(Settings::decode("").unwrap(), Settings::default());
        for bad in ["size\tbig\n", "colour\tred\n", "size 3\n"] {
            assert!(Settings::decode(bad).is_err(), "{bad:?}");
        }
    }

    #[test]
    fn what_makes_an_incident() {
        assert!(makes_incident(Some(Kind::Mark), Level::Info));
        assert!(makes_incident(Some(Kind::Reaction), Level::Error));
        assert!(!makes_incident(Some(Kind::Late), Level::Warn));
        assert!(!makes_incident(Some(Kind::Log), Level::Error));
        assert!(makes_incident(Some(Kind::Log), Level::Fatal));
        assert!(makes_incident(None, Level::Fatal));
    }
}
