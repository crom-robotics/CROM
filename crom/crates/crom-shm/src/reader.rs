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

//! Reader side of a slot.

use std::fs::OpenOptions;
use std::os::unix::fs::{OpenOptionsExt, PermissionsExt};
use std::path::Path;
use std::sync::atomic::Ordering::{Relaxed, SeqCst};
use std::sync::Arc;
use std::time::{Duration, Instant};

use crate::error::{Error, Result};
use crate::futex;
use crate::integrity::Check;
use crate::layout::{
    entry_id, entry_pid, entry_word, BufHeader, DataHeader, Geometry, HazHeader, DATA_MAGIC, ENTRY_ACTIVE,
    ENTRY_WATCHING, HAZ_MAGIC, HAZ_SIZE, HEADER_SIZE, MAX_NAME_LEN, TYPE_HASH_LEN, VERSION,
};
use crate::map::Map;
use crate::proc::{self, Paths};
use crate::protocol::{self, idx_of, seq_of, AtomicU32, AtomicU64, NO_HAZARD};
use crate::registry::Registry;
use crate::topic::Epoch;

/// Pause between looks when the kernel cannot sleep on several slots at once.
const POLL_PERIOD: Duration = Duration::from_millis(1);

/// A sample pinned by a [`Reader`]; valid until its next `get` or drop.
#[derive(Clone, Copy, Debug)]
pub struct Sample<'a> {
    bytes: &'a [u8],
    seq: u64,
    stamp: i64,
    write_time: u64,
    check: Check,
    intact: bool,
}

impl<'a> Sample<'a> {
    /// Whether its header matches its local check (D-166): a damaged one is refused, so that
    /// it cannot make the message live longer.
    #[must_use]
    pub fn intact(&self) -> bool {
        self.intact
    }

    /// Payload, inside the writer segment (no copy).
    #[must_use]
    pub fn bytes(&self) -> &'a [u8] {
        self.bytes
    }

    /// Sequence number, starting at 1.
    #[must_use]
    pub fn seq(&self) -> u64 {
        self.seq
    }

    /// Logical time given by the writer, in nanoseconds.
    #[must_use]
    pub fn stamp(&self) -> i64 {
        self.stamp
    }

    /// Monotonic time of the publication, in nanoseconds.
    #[must_use]
    pub fn write_time(&self) -> u64 {
        self.write_time
    }

    /// Its check, as its writer left it (D-110).
    #[must_use]
    pub fn check(&self) -> Check {
        self.check
    }
}

/// A reader of a slot. Maps the data segment read-only.
pub struct Reader {
    paths: Paths,
    data: Arc<Map>,
    geometry: Geometry,
    registry: Registry,
    nonce: u64,
    index: u32,
    /// Registry word of this reader in ACTIVE state.
    word: u64,
    hazard: Map,
    writer_pid: u32,
    writer_start: u64,
    // Where the death of the writer is said without a system call; `None` if it made none.
    lifeline: Option<crate::lifeline::Lifeline>,
    last_seq: u64,
    // How many samples of this reader are lent out and not given back yet (D-115).
    held: Arc<Lending>,
    // Its token for the next pin, in a slot whose writer helps (Aud-1).
    token: u64,
    // How long a message of its writer is good for after its publication (Aud-8); 0: ever.
    valid_for_ns: u64,
    // For tests: how many of its next bounded reads a publication overtakes at every try.
    overtaken: u64,
}

// The samples a reader lent, and the bell that rings when one comes back.
#[derive(Default)]
struct Lending {
    out: std::sync::Mutex<u32>,
    back: std::sync::Condvar,
}

/// A sample lent by a reader, kept as it is until dropped (D-115): its memory stays mapped,
/// and the reader takes no other sample (its writer cannot write over this one) meanwhile. For
/// whoever reads it in another thread later (what sends it out, without copying it).
pub struct Held {
    data: Arc<Map>,
    offset: usize,
    len: usize,
    lending: Arc<Lending>,
}

impl AsRef<[u8]> for Held {
    fn as_ref(&self) -> &[u8] {
        // Pinned by the reader that lent it, which takes no other while this lives.
        self.data.bytes(self.offset, self.len)
    }
}

impl Drop for Held {
    fn drop(&mut self) {
        let mut out = self.lending.out.lock().unwrap_or_else(|e| e.into_inner());
        *out = out.saturating_sub(1);
        self.lending.back.notify_all();
    }
}

impl std::fmt::Debug for Held {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Held").field("len", &self.len).finish()
    }
}

impl std::fmt::Debug for Reader {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Reader")
            .field("data", &self.paths.data())
            .field("geometry", &self.geometry)
            .field("last_seq", &self.last_seq)
            .finish_non_exhaustive()
    }
}

/// Checks a mapped data segment and returns its geometry.
// `type_hash`: the type it must carry; `None` for a watcher, which reads none (D-156).
fn validate(map: &Map, name: &str, type_hash: Option<&[u8; TYPE_HASH_LEN]>) -> Result<Geometry> {
    let header = map.view::<DataHeader>(0);
    if header.magic != DATA_MAGIC {
        return Err(Error::BadMagic);
    }
    if header.version != VERSION {
        return Err(Error::BadVersion { found: header.version });
    }
    if header.header_size as usize != HEADER_SIZE {
        return Err(Error::Corrupt("unexpected header size"));
    }
    let name_len = header.name_len as usize;
    if name_len > MAX_NAME_LEN {
        return Err(Error::Corrupt("name length out of range"));
    }
    if &header.name[..name_len] != name.as_bytes() {
        return Err(Error::NameMismatch);
    }
    if type_hash.is_some_and(|hash| &header.type_hash != hash) {
        return Err(Error::TypeMismatch);
    }
    let capacity = usize::try_from(header.capacity).map_err(|_| Error::Corrupt("capacity out of range"))?;
    let geometry = match header.help_entries {
        0 => Geometry::new(capacity, header.n_buffers),
        readers => Geometry::helped(capacity, header.n_buffers, readers),
    }
    .map_err(Error::Corrupt)?;
    if header.stride != geometry.stride as u64 || header.total_size != geometry.total as u64 {
        return Err(Error::Corrupt("inconsistent geometry"));
    }
    if geometry.total > map.len() {
        return Err(Error::Truncated);
    }
    Ok(geometry)
}

// A reader is one: lists of readers, and of what holds one, are waited on alike.
impl AsRef<Reader> for Reader {
    fn as_ref(&self) -> &Reader {
        self
    }
}

impl Reader {
    /// How long [`Reader::connect`] waits for the writer to take the reader (D-170).
    pub const TAKEN_WITHIN: Duration = Duration::from_secs(1);

    /// Connects to the slot `name` under `base`, checking its type, and waits up to
    /// [`Reader::TAKEN_WITHIN`] for its writer to take it ([`Reader::taken`]): until then it
    /// reads nothing.
    pub fn connect(base: &Path, name: &str, type_hash: &[u8; TYPE_HASH_LEN]) -> Result<Self> {
        let reader = Self::register(base, name, type_hash)?;
        reader.wait_taken(Self::TAKEN_WITHIN);
        Ok(reader)
    }

    /// Connects to the slot `name` under `base`, checking its type, without waiting for its
    /// writer to take it: what the discoverer does, which may be the one to take it (D-170).
    pub fn register(base: &Path, name: &str, type_hash: &[u8; TYPE_HASH_LEN]) -> Result<Self> {
        Self::attach(base, name, Some(type_hash), ENTRY_ACTIVE)
    }

    /// Whether its writer has it in the table its publications scan (D-170): before, a pin
    /// could be overwritten, and it reads nothing. A writer that closed its slot or died
    /// writes nothing more: what it left is read whether it took the reader or not (its last
    /// message is not lost). No system call.
    #[must_use]
    pub fn taken(&self) -> bool {
        self.registry.ack(self.index).load(SeqCst) == entry_id(self.word) || self.writer_known_gone()
    }

    /// Waits until its writer takes it, at most `timeout`: whether it did. Sleeps in the kernel.
    pub fn wait_taken(&self, timeout: Duration) -> bool {
        let start = Instant::now();
        loop {
            // Loaded before looking: an ack after the look rings it.
            let rung = self.registry.acked().load(SeqCst);
            if self.taken() {
                return true;
            }
            let left = timeout.saturating_sub(start.elapsed());
            // A writer that closes rings it as well: taken() then says so.
            if left.is_zero() {
                return false;
            }
            if futex::wait(self.registry.acked(), rung, left).is_err() {
                std::thread::sleep(left.min(POLL_PERIOD));
            }
        }
    }

    /// Whether its writer helps it, so that it pins in a counted number of steps (Aud-1): a
    /// fixed writer, and a place among the readers it helps.
    #[must_use]
    pub fn helped(&self) -> bool {
        self.index < self.geometry.help_entries
    }

    // The word that wakes it and the value it is to sleep on: its writer's, once taken, and
    // its registry's until then (D-170).
    fn wake_word(&self) -> (&AtomicU32, u32) {
        let rung = self.registry.acked().load(SeqCst);
        if self.taken() {
            let notify = &self.header().notify;
            (notify, notify.load(SeqCst))
        } else {
            (self.registry.acked(), rung)
        }
    }

    // A reader (`ENTRY_ACTIVE`, of `type_hash`) or a watcher (`ENTRY_WATCHING`, of any type).
    fn attach(base: &Path, name: &str, type_hash: Option<&[u8; TYPE_HASH_LEN]>, state: u64) -> Result<Self> {
        let paths = Paths::new(base, name)?;
        // Sealed memory, where the system seals (D-113): nobody but its writer writes it.
        let (file, sealed_by) = crate::sealed::open(&paths.data(), name)?;
        let len = usize::try_from(file.metadata()?.len()).map_err(|_| Error::Truncated)?;
        if len < HEADER_SIZE {
            return Err(Error::Truncated);
        }
        // Read-only descriptor and mapping: this process cannot write the data.
        let data = Arc::new(Map::new(&file, len, false)?);
        let geometry = validate(&data, name, type_hash)?;
        let header = data.view::<DataHeader>(0);
        let (nonce, writer_pid, writer_start) = (header.nonce, header.writer_pid, header.writer_start);
        // Written once, before the slot could be found.
        let valid_for_ns = header.valid_for_ns;
        // The memory of the process the slot says wrote it, not of another.
        if sealed_by.is_some_and(|pid| pid != writer_pid) {
            return Err(Error::Corrupt("the slot is the memory of another process than its writer"));
        }
        let registry = Registry::open(&paths.registry(nonce), nonce)?;

        let pid = proc::own_pid();
        let (index, claiming) = registry.claim(pid)?;
        let id = entry_id(claiming);
        let hazard = match Self::create_hazard(&paths, nonce, id) {
            Ok(map) => map,
            Err(err) => {
                registry.free(index, claiming);
                return Err(err);
            }
        };
        let entry = registry.entry(index);
        entry.start.store(proc::start_time(pid).unwrap_or(0), SeqCst);
        // Registration is complete (and announced) before the first pin.
        let word = entry_word(id, entry_pid(claiming), state);
        entry.word.store(word, SeqCst);
        registry.bump();
        let lifeline = crate::lifeline::Lifeline::open(base, writer_pid, writer_start);
        Ok(Self {
            paths,
            data,
            geometry,
            registry,
            nonce,
            index,
            word,
            hazard,
            writer_pid,
            writer_start,
            lifeline,
            last_seq: 0,
            held: Arc::default(),
            token: protocol::NO_TOKEN,
            valid_for_ns,
            overtaken: 0,
        })
    }

    fn create_hazard(paths: &Paths, nonce: u64, id: u64) -> Result<Map> {
        let path = paths.hazard(nonce, id);
        let file = OpenOptions::new().read(true).write(true).create_new(true).mode(0o600).open(&path)?;
        let built = (|| -> Result<Map> {
            file.set_permissions(std::fs::Permissions::from_mode(0o600))?;
            crate::map::reserve(&file, HAZ_SIZE as u64)?;
            let mut map = Map::new(&file, HAZ_SIZE, true)?;
            // The writer does not open the file until the registry entry is ACTIVE.
            let header = HazHeader {
                magic: HAZ_MAGIC,
                version: VERSION,
                waiting: AtomicU32::new(0),
                id,
                hazard: AtomicU64::new(NO_HAZARD),
                read_seq: AtomicU64::new(0),
                rejected: AtomicU64::new(0),
                ann: AtomicU64::new(protocol::NO_TOKEN),
                retries: AtomicU64::new(0),
                lost: AtomicU64::new(0),
            };
            map.write(0, header);
            Ok(map)
        })();
        if built.is_err() {
            let _ = std::fs::remove_file(&path);
        }
        built
    }

    fn header(&self) -> &DataHeader {
        self.data.view::<DataHeader>(0)
    }

    fn hazard(&self) -> &AtomicU64 {
        &self.hazard.view::<HazHeader>(0).hazard
    }

    fn waiting(&self) -> &AtomicU32 {
        &self.hazard.view::<HazHeader>(0).waiting
    }

    // Pins the latest buffer: with the help of its writer if it gives it (bounded), else
    // trying again while publications come in between, at most `attempts` times (`Busy`
    // when every try was overtaken, D-177). The `latest` word and the retries.
    fn pin(&mut self, attempts: u64) -> Result<(Option<u64>, u64)> {
        let haz = self.hazard.view::<HazHeader>(0);
        let latest = &self.data.view::<DataHeader>(0).latest;
        if self.index >= self.geometry.help_entries {
            let pinned = if attempts != u64::MAX && self.overtaken > 0 {
                // As a writer that publishes between every two loads: each try sees a newer word.
                self.overtaken -= 1;
                let mut newer = 0;
                protocol::pin_within_by(
                    || {
                        let word = latest.load(SeqCst);
                        newer += 1;
                        protocol::pack(protocol::seq_of(word) + newer, protocol::idx_of(word))
                    },
                    &haz.hazard,
                    attempts,
                )
            } else {
                protocol::pin_within(latest, &haz.hazard, attempts)
            };
            return pinned.map_err(|protocol::Overtaken| {
                haz.retries.fetch_add(attempts, Relaxed);
                Error::Busy
            });
        }
        self.token = protocol::next_token(self.token, entry_id(self.word));
        let at = self.geometry.help_offset(self.index);
        let (help_token, help_word) = (self.data.word64(at), self.data.word64(at + 8));
        protocol::pin_helped(latest, &haz.hazard, &haz.ann, help_token, help_word, self.token)
            .map_err(|protocol::Unhelped| Error::Corrupt("the writer gave no help to a reader it overtook twice"))
    }

    /// Pins and returns the latest sample, or `None` if nothing was published.
    ///
    /// Reports a corrupt segment as an error instead of hiding it.
    pub fn try_get(&mut self) -> Result<Option<Sample<'_>>> {
        self.try_get_within(u64::MAX)
    }

    /// [`Reader::try_get`] in a bounded number of steps, for a real-time thread (D-177): a
    /// reader its writer helps pins in at most two tries and the help; one it does not
    /// help tries [`protocol::BOUNDED_ATTEMPTS`] times and gives [`Error::Busy`] when a
    /// publication overtook every try. Nothing is pinned then, the sample read before
    /// included.
    pub fn try_get_bounded(&mut self) -> Result<Option<Sample<'_>>> {
        self.try_get_within(protocol::BOUNDED_ATTEMPTS)
    }

    /// For tests: a publication overtakes every try of its next `reads` bounded reads of a
    /// writer that gives it no help, so that a busy read is a fact of the test, not a race
    /// it may lose. The read goes through every step of a real one.
    #[doc(hidden)]
    pub fn overtake_reads_for_tests(&mut self, reads: u64) {
        self.overtaken = reads;
    }

    fn try_get_within(&mut self, attempts: u64) -> Result<Option<Sample<'_>>> {
        // A sample lent out stays pinned until it comes back (D-115).
        if self.is_holding() {
            return Err(Error::Held);
        }
        // Not in its writer's table yet: a pin could be overwritten (D-170).
        if !self.taken() {
            return Ok(None);
        }
        let (pinned, retries) = self.pin(attempts)?;
        if retries > 0 {
            // For the tools (Aud-1): how often a publication came in between.
            self.hazard.view::<HazHeader>(0).retries.fetch_add(retries, Relaxed);
        }
        let Some(word) = pinned else {
            return Ok(None);
        };
        let (seq, idx) = (seq_of(word), idx_of(word));
        if idx >= self.geometry.n_buffers {
            protocol::unpin(self.hazard());
            return Err(Error::Corrupt("latest buffer index out of range"));
        }
        // The buffer is pinned: the writer does not touch it.
        let header = self.data.read::<BufHeader>(self.geometry.buf_offset(idx));
        let len = usize::try_from(header.len).unwrap_or(usize::MAX);
        if header.seq != seq || len > self.geometry.capacity {
            protocol::unpin(self.hazard());
            return Err(Error::Corrupt("buffer header does not match"));
        }
        // Pinned, hence not written, while `self` is borrowed.
        let bytes = self.data.bytes(self.geometry.payload_offset(idx), len);
        self.last_seq = seq;
        // For the tools that show how far behind each reader is; nothing depends on it.
        self.hazard.view::<HazHeader>(0).read_seq.store(seq, Relaxed);
        let check = Check::from_word(header.check);
        let intact = self.header_intact(seq, header.write_mono, header.meta);
        Ok(Some(Sample { bytes, seq, stamp: header.stamp, write_time: header.write_mono, check, intact }))
    }

    /// Pins and returns the latest sample; `None` if there is none (or the segment is corrupt).
    pub fn get(&mut self) -> Option<Sample<'_>> {
        self.try_get().ok().flatten()
    }

    /// Whether a sample newer than the last one returned by `get` exists.
    #[must_use]
    pub fn updated(&self) -> bool {
        self.taken() && seq_of(self.header().latest.load(SeqCst)) != self.last_seq
    }

    /// Blocks until [`Reader::updated`] is true, for at most `timeout`.
    ///
    /// Returns `Ok(true)` as soon as a sample newer than the last one returned
    /// by `get` exists (at once if it already does: without a `get` in between,
    /// every call returns `true` immediately). Returns `Ok(false)` on timeout,
    /// and promptly when the writer closes the slot. If the writer is killed,
    /// nothing wakes the reader: the timeout is the bound.
    ///
    /// Sleeps in the kernel (no polling). The pinned sample, if any, stays pinned.
    /// Not for a real-time thread that must not block.
    pub fn wait(&mut self, timeout: Duration) -> Result<bool> {
        let start = Instant::now();
        // Taken by its writer first: until then nothing wakes it but that (D-170).
        if !self.wait_taken(timeout) {
            return Ok(false);
        }
        loop {
            if self.updated() {
                return Ok(true);
            }
            let slot = self.header();
            if slot.closed.load(SeqCst) != 0 {
                return Ok(false);
            }
            // Remaining time from the monotonic clock, whatever woke us.
            let remaining = timeout.saturating_sub(start.elapsed());
            if remaining.is_zero() {
                return Ok(false);
            }
            let last_seq = self.last_seq;
            let pending = || seq_of(slot.latest.load(SeqCst)) != last_seq || slot.closed.load(SeqCst) != 0;
            if let Some(expected) = protocol::prepare_wait(self.waiting(), &slot.notify, pending) {
                let slept = futex::wait(&slot.notify, expected, remaining);
                protocol::finish_wait(self.waiting());
                slept?;
            }
        }
    }

    /// The sample pinned by the last `get`, without looking for a newer one.
    ///
    /// `None` after [`Reader::release`] or before the first `get`.
    #[must_use]
    pub fn current(&self) -> Option<Sample<'_>> {
        let idx = match self.hazard().load(SeqCst) {
            NO_HAZARD => return None,
            idx => u32::try_from(idx).ok().filter(|idx| *idx < self.geometry.n_buffers)?,
        };
        // Validated when it was pinned, and unmodified since.
        let header = self.data.read::<BufHeader>(self.geometry.buf_offset(idx));
        let len = usize::try_from(header.len).ok().filter(|len| *len <= self.geometry.capacity)?;
        let bytes = self.data.bytes(self.geometry.payload_offset(idx), len);
        let check = Check::from_word(header.check);
        let intact = self.header_intact(header.seq, header.write_mono, header.meta);
        Some(Sample { bytes, seq: header.seq, stamp: header.stamp, write_time: header.write_mono, check, intact })
    }

    /// Blocks until any of `readers` is [`Reader::updated`], for at most `timeout`.
    ///
    /// With `epoch` (the counter and the value the caller last saw), a change
    /// of the directory also ends the wait. Returns `Ok(true)` only when a
    /// reader has something new; `Ok(false)` on timeout, when the epoch moved
    /// or when a writer closed its slot, so that the caller can look again.
    /// Slots already closed are not waited on.
    ///
    /// Sleeps in the kernel on every slot at once (Linux 5.16 or newer);
    /// otherwise it polls every millisecond.
    pub fn wait_any<R: AsRef<Reader>>(readers: &[R], epoch: Option<(&Epoch, u32)>, timeout: Duration) -> Result<bool> {
        Self::wait_any_or(readers, epoch, None, &[], timeout)
    }

    /// [`Reader::wait_any`] that `stop` also ends (it returns `Ok(false)`): a thread that
    /// waits for data without end is stopped at once (D-96). A bell of `bells` rung since
    /// the count given with it wakes it as data does (`Ok(true)`, D-161).
    pub fn wait_any_or<R: AsRef<Reader>>(
        readers: &[R],
        epoch: Option<(&Epoch, u32)>,
        stop: Option<&crate::topic::Stop>,
        bells: &[(&crate::topic::Bell, u32)],
        timeout: Duration,
    ) -> Result<bool> {
        // Nothing reserved on the way (the data path, D-131): what the kernel is given lives on
        // the stack, as many words as it takes at once.
        const MAX: usize = futex::WAIT_MANY_MAX;
        static UNUSED: AtomicU32 = AtomicU32::new(0);
        let start = Instant::now();
        let updated =
            || readers.iter().any(|r| r.as_ref().updated()) || bells.iter().any(|(bell, seen)| bell.rung() != *seen);
        // Which were open when the wait began: one of them closing ends it. Beyond what the
        // kernel takes the wait is polled, and their closing is left to the caller.
        let mut was_open = [false; MAX];
        for (open, r) in was_open.iter_mut().zip(readers) {
            *open = r.as_ref().header().closed.load(SeqCst) == 0;
        }
        let open = |i: usize| was_open.get(i).copied().unwrap_or(false);
        let closed =
            || readers.iter().enumerate().any(|(i, r)| open(i) && r.as_ref().header().closed.load(SeqCst) != 0);
        // More words than the kernel waits on at once: polled, every slot looked at each time.
        let polled = readers.len() + usize::from(epoch.is_some()) + usize::from(stop.is_some()) + bells.len() > MAX;
        loop {
            if updated() {
                return Ok(true);
            }
            let moved = epoch.is_some_and(|(e, seen)| e.value() != seen) || stop.is_some_and(|s| s.stopped());
            let remaining = timeout.saturating_sub(start.elapsed());
            if moved || closed() || remaining.is_zero() {
                return Ok(false);
            }
            // Announce the sleep on every slot, then load what to sleep on, then look again.
            for (i, r) in readers.iter().enumerate() {
                if open(i) {
                    r.as_ref().waiting().store(1, SeqCst);
                }
            }
            for (bell, _) in bells {
                bell.sleeping(true);
            }
            protocol::barrier();
            // What to sleep on: each open slot as it is now, the epoch and the stop as the
            // caller last saw them.
            let mut words: [(&AtomicU32, u32); MAX] = [(&UNUSED, 0); MAX];
            let mut count = 0usize;
            {
                let mut add = |word, value| {
                    if let Some(slot) = words.get_mut(count) {
                        *slot = (word, value);
                    }
                    count += 1;
                };
                for (i, r) in readers.iter().enumerate() {
                    if open(i) {
                        let (word, value) = r.as_ref().wake_word();
                        add(word, value);
                    }
                }
                if let Some((e, seen)) = epoch {
                    add(e.futex_word(), seen);
                }
                if let Some(stop) = stop {
                    add(stop.futex_word(), 0);
                }
                for (bell, seen) in bells {
                    add(bell.futex_word(), *seen);
                }
            }
            let slept = if updated() || closed() {
                Ok(true)
            } else if count == 0 {
                std::thread::sleep(remaining);
                Ok(true)
            } else if polled {
                Ok(false)
            } else {
                futex::wait_many(&words[..count], remaining)
            };
            for (i, r) in readers.iter().enumerate() {
                if open(i) {
                    protocol::finish_wait(r.as_ref().waiting());
                }
            }
            for (bell, _) in bells {
                bell.sleeping(false);
            }
            if !slept? {
                std::thread::sleep(remaining.min(POLL_PERIOD));
            }
        }
    }

    /// Sequence number of the last sample returned by `get` (0 if none).
    #[must_use]
    pub fn seq(&self) -> u64 {
        self.last_seq
    }

    /// Sequence number of the newest sample its writer published (0 if none), without
    /// reading it: how far whoever reads it has to go.
    #[must_use]
    pub fn latest_seq(&self) -> u64 {
        seq_of(self.header().latest.load(SeqCst))
    }

    /// Pins so far that had to look again because a publication came in between (Aud-1):
    /// at most two per pin when its writer helps, unbounded otherwise.
    #[must_use]
    pub fn retries(&self) -> u64 {
        self.hazard.view::<HazHeader>(0).retries.load(Relaxed)
    }

    /// Counts a sample refused because its check did not match (D-110), for the tools.
    pub fn note_rejected(&self) {
        self.hazard.view::<HazHeader>(0).rejected.fetch_add(1, Relaxed);
    }

    /// Counts messages of the writer's history overwritten before this reader got to them
    /// (D-171, rule 2), for the tools.
    pub fn note_lost(&self, count: u64) {
        if count > 0 {
            self.hazard.view::<HazHeader>(0).lost.fetch_add(count, Relaxed);
        }
    }

    /// Releases the pinned buffer without reading a new one. Nothing while a sample is lent.
    pub fn release(&mut self) {
        if !self.is_holding() {
            protocol::unpin(self.hazard());
        }
    }

    /// Lends the sample pinned by the last `get` (D-115): it stays as it is, and this reader
    /// takes no other, until the [`Held`] is dropped. `None` when nothing is pinned.
    pub fn hold(&self) -> Option<Held> {
        let idx = match self.hazard().load(SeqCst) {
            NO_HAZARD => return None,
            idx => u32::try_from(idx).ok().filter(|idx| *idx < self.geometry.n_buffers)?,
        };
        // Validated when it was pinned, and unmodified since.
        let header = self.data.read::<BufHeader>(self.geometry.buf_offset(idx));
        let len = usize::try_from(header.len).ok().filter(|len| *len <= self.geometry.capacity)?;
        *self.held.out.lock().unwrap_or_else(|e| e.into_inner()) += 1;
        Some(Held {
            data: self.data.clone(),
            offset: self.geometry.payload_offset(idx),
            len,
            lending: self.held.clone(),
        })
    }

    /// Whether a sample it lent is still out.
    #[must_use]
    pub fn is_holding(&self) -> bool {
        *self.held.out.lock().unwrap_or_else(|e| e.into_inner()) > 0
    }

    /// Waits until every sample it lent is back, at most `timeout`: whether they are.
    pub fn wait_given_back(&self, timeout: Duration) -> bool {
        let out = self.held.out.lock().unwrap_or_else(|e| e.into_inner());
        let (out, _) = self.held.back.wait_timeout_while(out, timeout, |n| *n > 0).unwrap_or_else(|e| e.into_inner());
        *out == 0
    }

    /// Index of the pinned buffer, if any.
    #[must_use]
    pub fn pinned_buffer(&self) -> Option<u32> {
        match self.hazard().load(SeqCst) {
            NO_HAZARD => None,
            idx => Some(idx as u32),
        }
    }

    /// Whether the writer process is running and has not closed the slot.
    ///
    /// Reads `/proc`: not for the real-time path. A writer found dead is marked in its
    /// lifeline, for everybody.
    #[must_use]
    pub fn writer_alive(&self) -> bool {
        if self.writer_known_gone() {
            return false;
        }
        match &self.lifeline {
            Some(line) => line.check(),
            None => proc::is_alive(self.writer_pid, self.writer_start),
        }
    }

    /// Whether the writer closed the slot or was found dead, as far as anybody knows. No
    /// system call: what the daemon or other readers found out, without looking again.
    #[must_use]
    pub fn writer_known_gone(&self) -> bool {
        self.header().closed.load(SeqCst) != 0 || self.lifeline.as_ref().is_some_and(crate::lifeline::Lifeline::dead)
    }

    /// Whether the watcher of generation `generation` (see
    /// [`crate::lifeline::WatchView::watching`]) has the writer in hand: its death is then
    /// known without looking at `/proc`.
    #[must_use]
    pub fn writer_watched_by(&self, generation: u32) -> bool {
        self.lifeline.as_ref().is_some_and(|line| line.watched_by(generation))
    }

    /// How long a message of its writer is good for after its publication (Aud-8); `None`:
    /// for ever.
    #[must_use]
    pub fn valid_for(&self) -> Option<Duration> {
        (self.valid_for_ns != 0).then(|| Duration::from_nanos(self.valid_for_ns))
    }

    /// Whether message `seq`, published at `write_mono` with header check `meta`, is what this
    /// slot's writer wrote (D-166): its number, write time, `valid_for` and writer.
    #[must_use]
    pub fn header_intact(&self, seq: u64, write_mono: u64, meta: u64) -> bool {
        crate::integrity::header_check(seq, write_mono, self.valid_for_ns, self.nonce) == meta
    }

    /// Whether a message published at `write_time` (see [`Sample::write_time`]) is past
    /// what its writer said it is good for, now. No system call.
    #[must_use]
    pub fn expired(&self, write_time: u64) -> bool {
        self.valid_for_ns != 0 && proc::monotonic_ns().saturating_sub(write_time) > self.valid_for_ns
    }

    /// Largest payload of the slot.
    #[must_use]
    pub fn capacity(&self) -> usize {
        self.geometry.capacity
    }
}

impl Drop for Reader {
    fn drop(&mut self) {
        // What it lent is read from its buffer: kept pinned a while for it to come back (the
        // memory stays mapped anyway; this keeps its writer off it).
        let _ = self.wait_given_back(Duration::from_secs(1));
        protocol::unpin(self.hazard());
        // Fails only if the entry was reclaimed; nothing else to undo then.
        self.registry.free(self.index, self.word);
        let _ = std::fs::remove_file(self.paths.hazard(self.nonce, entry_id(self.word)));
    }
}

/// A watcher of a slot (D-156): registered with its writer as a reader is, so that the
/// writer wakes it when it publishes, but it takes no sample, pins no buffer, and is not
/// counted as a reader (`crom ps`, lag, [`crate::Writer::readers`]). What it knows of the
/// slot is the sequence number of its newest sample. It takes a place of the slot's readers.
pub struct Watcher(Reader);

impl std::fmt::Debug for Watcher {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Watcher").field("latest", &self.latest()).finish()
    }
}

impl AsRef<Reader> for Watcher {
    fn as_ref(&self) -> &Reader {
        &self.0
    }
}

impl Watcher {
    /// Watches the slot `name` under `base`, whatever its type. Its writer wakes it once it
    /// takes it (D-170); until then it sleeps on its registry.
    pub fn open(base: &Path, name: &str) -> Result<Self> {
        Reader::attach(base, name, None, ENTRY_WATCHING).map(Watcher)
    }

    /// The sequence number of the newest sample of the slot (0 if none).
    #[must_use]
    pub fn latest(&self) -> u64 {
        self.0.latest_seq()
    }

    /// Whether its writer closed the slot.
    #[must_use]
    pub fn closed(&self) -> bool {
        self.0.header().closed.load(SeqCst) != 0
    }

    /// Sleeps until one of `watchers` has a sample newer than its number in `seen` (the same
    /// order), `epoch` moves or `stop` is asked, for at most `timeout`: as
    /// [`Reader::wait_any_or`], in the kernel on every slot at once, with nothing reserved.
    /// Returns whether one has something new.
    pub fn wait_any(
        watchers: &mut [Watcher],
        seen: &[u64],
        epoch: Option<(&Epoch, u32)>,
        stop: Option<&crate::topic::Stop>,
        bells: &[(&crate::topic::Bell, u32)],
        timeout: Duration,
    ) -> Result<bool> {
        for (watcher, seq) in watchers.iter_mut().zip(seen) {
            watcher.0.last_seq = *seq;
        }
        Reader::wait_any_or(watchers, epoch, stop, bells, timeout)
    }
}
