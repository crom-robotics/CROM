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

//! Topics with several writers: a topic is a set of single-writer slots.
//!
//! Each writer of a topic owns one slot, named `<topic>#<writer id>`, in its
//! own segment: the isolation between processes is the one of a single slot.
//! A reader of the topic connects to every slot and merges what it reads.
//!
//! Readers learn that the set of slots changed from the [`Epoch`] of the base
//! directory: one shared counter that every writer bumps when it creates or
//! closes a slot. Checking it is one atomic load, so a reader looks at the
//! directory only when something really changed, and it can sleep on the
//! counter to wake up when a writer appears.

use std::collections::HashMap;
use std::fs::OpenOptions;
use std::os::unix::fs::{MetadataExt, OpenOptionsExt, PermissionsExt};
use std::path::Path;
use std::sync::atomic::Ordering::SeqCst;
use std::time::Duration;

use crate::error::{Error, Result};
use crate::futex;
use crate::map::Map;
use crate::proc::encode_name;
use crate::protocol::AtomicU32;

/// Separates the topic from the writer id in a slot name.
pub const WRITER_SEPARATOR: char = '#';
/// Longest writer id.
pub const MAX_WRITER_ID_LEN: usize = 64;

const EPOCH_FILE: &str = crate::names::EPOCH;
const EPOCH_SIZE: usize = 64;

/// Whether `id` can name a writer: 1 to 64 ASCII letters, digits, `_` or `-`.
#[must_use]
pub fn valid_writer_id(id: &str) -> bool {
    !id.is_empty()
        && id.len() <= MAX_WRITER_ID_LEN
        && id.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
}

/// Name of the slot that writer `writer` owns in `topic`.
pub fn slot_name(topic: &str, writer: &str) -> Result<String> {
    if !valid_writer_id(writer) || topic.is_empty() || topic.contains(WRITER_SEPARATOR) {
        return Err(Error::InvalidName);
    }
    let name = format!("{topic}{WRITER_SEPARATOR}{writer}");
    encode_name(&name)?;
    Ok(name)
}

/// Ids of the writers that have a slot in `topic`, sorted. Dead writers that
/// were not cleaned up are included; a missing directory has none.
pub fn writers(base: &Path, topic: &str) -> Result<Vec<String>> {
    if topic.contains(WRITER_SEPARATOR) {
        return Err(Error::InvalidName);
    }
    let prefix = format!("{}%{:02X}", encode_name(topic)?, WRITER_SEPARATOR as u8);
    let entries = match std::fs::read_dir(base) {
        Ok(entries) => entries,
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => return Ok(Vec::new()),
        Err(err) => return Err(Error::Io(err)),
    };
    let mut ids = Vec::new();
    for entry in entries {
        let name = entry.map_err(Error::Io)?.file_name();
        let Some(name) = name.to_str() else { continue };
        let id = name.strip_prefix(&prefix).and_then(|rest| rest.strip_suffix(".data"));
        if let Some(id) = id.filter(|id| valid_writer_id(id)) {
            ids.push(id.to_string());
        }
    }
    ids.sort();
    Ok(ids)
}

/// What the slots of `topic` are kept under in [`slots`].
pub fn topic_key(topic: &str) -> Result<String> {
    if topic.contains(WRITER_SEPARATOR) {
        return Err(Error::InvalidName);
    }
    encode_name(topic)
}

/// The writers of every topic of a domain (as [`writers`] gives them), by [`topic_key`],
/// reading the directory once: on a small computer with hundreds of slots, a reading per
/// topic costs. A topic without slots is absent.
pub fn slots(base: &Path) -> Result<HashMap<String, Vec<String>>> {
    let entries = match std::fs::read_dir(base) {
        Ok(entries) => entries,
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => return Ok(HashMap::new()),
        Err(err) => return Err(Error::Io(err)),
    };
    // The separator is encoded, so the key of a topic is all of the name before it.
    let separator = format!("%{:02X}", WRITER_SEPARATOR as u8);
    let mut out: HashMap<String, Vec<String>> = HashMap::new();
    for entry in entries {
        let name = entry.map_err(Error::Io)?.file_name();
        let Some(name) = name.to_str().and_then(|n| n.strip_suffix(".data")) else { continue };
        let Some((key, id)) = name.split_once(&separator).filter(|(_, id)| valid_writer_id(id)) else { continue };
        match out.get_mut(key) {
            Some(ids) => ids.push(id.to_string()),
            None => drop(out.insert(key.to_string(), vec![id.to_string()])),
        }
    }
    for ids in out.values_mut() {
        ids.sort();
    }
    Ok(out)
}

/// The writers of each of `topics`, reading the directory once (see [`slots`]).
pub fn writers_of<'a>(
    base: &Path,
    topics: impl IntoIterator<Item = &'a str>,
) -> Result<std::collections::BTreeMap<String, Vec<String>>> {
    let slots = slots(base)?;
    let mut out = std::collections::BTreeMap::new();
    for topic in topics {
        if let Some(ids) = slots.get(&topic_key(topic)?) {
            out.insert(topic.to_string(), ids.clone());
        }
    }
    Ok(out)
}

/// The change counter of a base directory, shared by every process using it.
pub struct Epoch {
    map: Map,
    // The device and the inode of its file, which stays its own while it is mapped.
    id: (u64, u64),
}

impl std::fmt::Debug for Epoch {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Epoch").field("value", &self.value()).finish()
    }
}

impl Epoch {
    /// Opens the counter of `base`, creating it if missing; never the directory: a domain
    /// that was removed fails with `NotFound` and is not made again (D-142).
    pub fn open(base: &Path) -> Result<Self> {
        let path = base.join(EPOCH_FILE);
        // Never truncated: the counter belongs to everyone already using the directory.
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .mode(0o600)
            .open(&path)
            .map_err(Error::Io)?;
        // Every participant of this user bumps it; only the owner can fix the mode.
        let _ = file.set_permissions(std::fs::Permissions::from_mode(0o600));
        // Growing to the same size from several processes at once is harmless.
        let meta = file.metadata().map_err(Error::Io)?;
        if meta.len() < EPOCH_SIZE as u64 {
            crate::map::reserve(&file, EPOCH_SIZE as u64).map_err(Error::Io)?;
        }
        Ok(Self { map: Map::new(&file, EPOCH_SIZE, true)?, id: (meta.dev(), meta.ino()) })
    }

    /// Which counter it is: a domain removed and made again in the same place has another.
    #[must_use]
    pub fn id(&self) -> (u64, u64) {
        self.id
    }

    fn word(&self) -> &AtomicU32 {
        self.map.word32(0)
    }

    /// Current value. It only tells whether something changed since an earlier load.
    #[must_use]
    pub fn value(&self) -> u32 {
        self.word().load(SeqCst)
    }

    /// Announces that a slot appeared or went away, waking whoever sleeps on the counter.
    pub fn bump(&self) {
        self.word().fetch_add(1, SeqCst);
        futex::wake_all(self.word());
    }

    /// Blocks while the counter is `seen`, for at most `timeout`. Returns whether it changed.
    pub fn wait(&self, seen: u32, timeout: Duration) -> Result<bool> {
        if self.value() == seen && !timeout.is_zero() {
            futex::wait(self.word(), seen, timeout).map_err(Error::Io)?;
        }
        Ok(self.value() != seen)
    }

    pub(crate) fn futex_word(&self) -> &AtomicU32 {
        self.word()
    }

    // The bell of the daemon (D-96): the second word of the file, apart from the counter of
    // the slots (ringing that would wake every reader).
    fn bell(&self) -> &AtomicU32 {
        self.map.word32(4)
    }

    /// What the bell of the daemon says now: to compare after a [`Epoch::wait_daemon`].
    #[must_use]
    pub fn daemon_bell(&self) -> u32 {
        self.bell().load(SeqCst)
    }

    /// Tells the daemon of the domain that something it looks at changed (a record came or
    /// went, a process died, a pin was set), waking it.
    pub fn ring_daemon(&self) {
        self.bell().fetch_add(1, SeqCst);
        futex::wake_all(self.bell());
    }

    /// Blocks while the bell of the daemon says `seen` and `stop` is not given, for at most
    // The faults epoch (D-106): `crom fault` rings it when it writes the faults.
    fn faults_word(&self) -> &AtomicU32 {
        self.map.word32(8)
    }

    /// How many times the faults of the domain changed: one load, no system call.
    pub fn faults(&self) -> u32 {
        self.faults_word().load(SeqCst)
    }

    /// Says the faults of the domain changed.
    pub fn bump_faults(&self) {
        self.faults_word().fetch_add(1, SeqCst);
    }

    // The mode epoch (D-121): the daemon moves it each time it reaches a mode. Zero in a
    // file of before, which nobody moves.
    fn mode_word(&self) -> &AtomicU32 {
        self.map.word32(12)
    }

    /// How many times the domain reached a mode: one load, no system call.
    #[must_use]
    pub fn mode(&self) -> u32 {
        self.mode_word().load(SeqCst)
    }

    /// Says the domain reached a mode.
    pub fn bump_mode(&self) {
        self.mode_word().fetch_add(1, SeqCst);
    }

    // The readers epoch (D-170): moved when a reader joins or leaves a slot, apart from the
    // counter of the slots (whose readers read the directory).
    fn readers_word(&self) -> &AtomicU32 {
        self.map.word32(16)
    }

    /// How many times readers joined or left a slot of the domain: one load.
    #[must_use]
    pub fn readers(&self) -> u32 {
        self.readers_word().load(SeqCst)
    }

    /// Says a reader joined or left a slot, waking the discoverers that wait on it.
    pub fn bump_readers(&self) {
        self.readers_word().fetch_add(1, SeqCst);
        futex::wake_all(self.readers_word());
    }

    pub(crate) fn readers_futex(&self) -> &AtomicU32 {
        self.readers_word()
    }

    /// `timeout`. Returns whether it rang.
    pub fn wait_daemon(&self, seen: u32, stop: Option<&Stop>, timeout: Duration) -> bool {
        let deadline = std::time::Instant::now() + timeout;
        loop {
            if self.daemon_bell() != seen || stop.is_some_and(Stop::stopped) {
                return self.daemon_bell() != seen;
            }
            let left = deadline.saturating_duration_since(std::time::Instant::now());
            if left.is_zero() {
                return false;
            }
            let slept = match stop {
                Some(stop) => futex::wait_many(&[(self.bell(), seen), (&stop.word, 0)], left).unwrap_or(false),
                None => futex::wait(self.bell(), seen, left).is_ok(),
            };
            if !slept {
                // No futex for both (an old kernel): look again often, never spin.
                std::thread::sleep(left.min(Duration::from_millis(10)));
            }
        }
    }
}

/// A flag that wakes the threads that wait on it in the waits of CROM (the bell of the
/// daemon, slots, a mailbox): a thread is stopped at once, not at its next look.
#[derive(Debug, Default)]
pub struct Stop {
    word: AtomicU32,
}

impl Stop {
    /// Not stopped.
    #[must_use]
    pub fn new() -> Stop {
        Stop::default()
    }

    /// Stops, waking every thread that waits on it.
    pub fn stop(&self) {
        self.word.store(1, SeqCst);
        futex::wake_all(&self.word);
    }

    /// Whether it was stopped.
    #[must_use]
    pub fn stopped(&self) -> bool {
        self.word.load(SeqCst) != 0
    }

    pub(crate) fn futex_word(&self) -> &AtomicU32 {
        &self.word
    }
}

/// A word that wakes the threads of this process that wait on it in the waits of CROM, as
/// often as it is rung: a trigger raised in one thread for an activity that waits in
/// another (D-161). Ringing costs one atomic add, and a wake only while somebody sleeps.
#[derive(Debug, Default)]
pub struct Bell {
    rung: AtomicU32,
    sleepers: AtomicU32,
}

impl Bell {
    /// Not rung yet.
    #[must_use]
    pub const fn new() -> Bell {
        Bell { rung: AtomicU32::new(0), sleepers: AtomicU32::new(0) }
    }

    /// Rings it, waking every thread that sleeps on it.
    pub fn ring(&self) {
        self.rung.fetch_add(1, SeqCst);
        // A sleeper announces itself before it looks: it sees this ring, or is woken.
        if self.sleepers.load(SeqCst) != 0 {
            futex::wake_all(&self.rung);
        }
    }

    /// How many times it was rung (wrapping): what a waiter compares with what it saw.
    #[must_use]
    pub fn rung(&self) -> u32 {
        self.rung.load(SeqCst)
    }

    pub(crate) fn futex_word(&self) -> &AtomicU32 {
        &self.rung
    }

    // A thread is about to sleep on it (`true`), or woke.
    pub(crate) fn sleeping(&self, sleeping: bool) {
        if sleeping {
            self.sleepers.fetch_add(1, SeqCst);
        } else {
            self.sleepers.fetch_sub(1, SeqCst);
        }
    }
}

/// The last period a stage of an order finished, for the next stage of the same process
/// to start at once (D-49 (2), relay): one write and one wake per period.
#[derive(Debug, Default)]
pub struct Relay {
    // The low bits of the period plus one; 0 before the first.
    word: AtomicU32,
}

impl Relay {
    /// Nothing passed yet.
    #[must_use]
    pub fn new() -> Relay {
        Relay::default()
    }

    // The word that says `period`, never 0.
    fn mark(period: u64) -> u32 {
        #[allow(clippy::cast_possible_truncation)]
        let low = period as u32;
        match low.wrapping_add(1) {
            0 => 1,
            word => word,
        }
    }

    /// Says that `period` is finished, waking who waits for it.
    pub fn pass(&self, period: u64) {
        self.word.store(Relay::mark(period), SeqCst);
        futex::wake_all(&self.word);
    }

    /// Whether `period`, or a later one, was passed.
    #[must_use]
    pub fn passed(&self, period: u64) -> bool {
        let word = self.word.load(SeqCst);
        // A later period is less than half the range of the word ahead.
        word != 0 && word.wrapping_sub(Relay::mark(period)) < u32::MAX / 2
    }

    /// Waits at most `timeout` for `period` to be passed; tells whether it was.
    pub fn wait(&self, period: u64, timeout: Duration) -> bool {
        let deadline = std::time::Instant::now() + timeout;
        loop {
            let word = self.word.load(SeqCst);
            if self.passed(period) {
                return true;
            }
            let left = deadline.saturating_duration_since(std::time::Instant::now());
            if left.is_zero() {
                return false;
            }
            if futex::wait(&self.word, word, left).is_err() {
                // No futex: look again often, never spin.
                std::thread::sleep(left.min(Duration::from_millis(1)));
            }
        }
    }
}
