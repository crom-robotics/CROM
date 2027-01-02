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

//! Writer side of a slot.

use crate::MAX_NAME_LEN;
use std::fs::{File, OpenOptions};
use std::io;
use std::os::unix::fs::{MetadataExt, OpenOptionsExt, PermissionsExt};
use std::path::Path;
use std::sync::atomic::Ordering::SeqCst;

use crate::discoverer::{Change, Job};
use crate::error::{Error, Result};
use crate::exchange::Published;
use crate::futex;
use crate::history::{history_path, HistoryWriter};
use crate::integrity::{header_check, Check};
use crate::layout::{
    entry_id, entry_state, BufHeader, DataHeader, Geometry, HazHeader, DATA_MAGIC, ENTRY_ACTIVE, ENTRY_WATCHING,
    HAZ_MAGIC, HAZ_SIZE, HEADER_SIZE, MAX_READERS, TYPE_HASH_LEN, VERSION,
};
use crate::map::Map;
use crate::proc::{self, Paths};
use crate::protocol::{self, AtomicU32, AtomicU64, MAX_SEQ};
use crate::registry::Registry;
use crate::topic::Epoch;
use std::sync::{Arc, Mutex};
use std::time::Duration;

// What making a slot gives: its registry, its data mapped, the file's identity and, sealed, its memory.
type Made = (Registry, Map, (u64, u64), Option<File>);

/// Sizing of a slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WriterConfig {
    /// Largest payload, in bytes.
    pub capacity: usize,
    /// Most readers that can be registered at once.
    pub max_readers: u32,
    /// Buffers of the slot; `None` means `max_readers + 2` (wait-free writer).
    pub n_buffers: Option<u32>,
    /// Whether the writer helps its readers, so that they too never wait (Aud-1): each
    /// reader can then hold two buffers, so the writer never waits with `2 * readers + 2`.
    pub help: bool,
    /// How long each message is good for after it is published (Aud-8): older, its readers
    /// treat it as none. `None`: for ever.
    pub valid_for: Option<std::time::Duration>,
}

impl WriterConfig {
    /// Slot of `capacity` bytes for up to `max_readers` readers.
    #[must_use]
    pub fn new(capacity: usize, max_readers: u32) -> Self {
        Self { capacity, max_readers, n_buffers: None, help: false, valid_for: None }
    }

    /// Each message is good for `valid_for` after it is published (Aud-8); a zero
    /// duration is the same as none.
    #[must_use]
    pub fn valid_for(mut self, valid_for: Option<std::time::Duration>) -> Self {
        self.valid_for = valid_for.filter(|d| !d.is_zero());
        self
    }

    /// Makes its readers wait-free too (Aud-1): a reader pins in at most two tries, and
    /// then takes what the writer left it. Without buffers said, `2 * max_readers + 2`.
    #[must_use]
    pub fn with_help(mut self) -> Self {
        self.help = true;
        self
    }

    /// Overrides the number of buffers (fewer than `max_readers + 2` can fail to publish).
    #[must_use]
    pub fn with_buffers(mut self, n_buffers: u32) -> Self {
        self.n_buffers = Some(n_buffers);
        self
    }

    fn geometry(&self) -> Result<Geometry> {
        if self.max_readers > MAX_READERS {
            return Err(Error::InvalidConfig("too many readers"));
        }
        if self.help {
            let n_buffers = self.n_buffers.unwrap_or(self.max_readers.saturating_mul(2).saturating_add(2));
            return Geometry::helped(self.capacity, n_buffers, self.max_readers).map_err(Error::InvalidConfig);
        }
        let n_buffers = self.n_buffers.unwrap_or(self.max_readers + 2);
        Geometry::new(self.capacity, n_buffers).map_err(Error::InvalidConfig)
    }
}

/// Hazard segment of one registered reader, as seen by the writer.
struct ReaderView {
    id: u64,
    map: Map,
}

impl ReaderView {
    fn hazard(&self) -> &AtomicU64 {
        &self.map.view::<HazHeader>(0).hazard
    }

    fn waiting(&self) -> &AtomicU32 {
        &self.map.view::<HazHeader>(0).waiting
    }

    fn ann(&self) -> &AtomicU64 {
        &self.map.view::<HazHeader>(0).ann
    }
}

/// The readers a writer scans, by registry index (D-170): prepared by the discoverer, read by
/// the writer's `loan` and `commit` without a system call.
type Views = Vec<Option<Arc<ReaderView>>>;

#[derive(Default)]
struct ReaderTable {
    views: Views,
}

/// What the discoverer does for a writer: maps the hazard segments of new readers, publishes
/// the table with them, and only then lets them pin (their ack); drops those that left.
struct ReadersJob {
    paths: Paths,
    nonce: u64,
    registry: Arc<Registry>,
    table: Published<ReaderTable>,
    // The discoverer's own: what the last table holds, and the registry generation it is of.
    known: Mutex<(Views, Option<u64>)>,
}

// How soon a reader whose segment could not be mapped is tried again.
const MAP_AGAIN: Duration = Duration::from_millis(20);

impl Job for ReadersJob {
    fn run(&self, change: &Change<'_>) -> Option<Duration> {
        if !change.readers() && !change.due() {
            return None;
        }
        // A registry cut short under the writer is not read past its end (it would fault): its
        // readers stay as they are, and are never taken.
        let size = crate::layout::registry_size(self.registry.max_readers()) as u64;
        if std::fs::metadata(self.paths.registry(self.nonce)).map_or(true, |m| m.len() < size) {
            return None;
        }
        let mut known = self.known.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        let (views, seen) = &mut *known;
        // Loaded before the scan: a later change is seen next time.
        let generation = self.registry.generation();
        if *seen == Some(generation) {
            return None;
        }
        let (mut changed, mut joined, mut again) = (false, Vec::new(), None);
        for index in 0..self.registry.max_readers() {
            let word = self.registry.entry(index).word.load(SeqCst);
            let view = &mut views[index as usize];
            // A watcher is woken as a reader is (D-156).
            if !matches!(entry_state(word), ENTRY_ACTIVE | ENTRY_WATCHING) {
                changed |= view.take().is_some();
                continue;
            }
            let id = entry_id(word);
            if view.as_ref().map(|v| v.id) == Some(id) {
                continue;
            }
            match open_hazard(&self.paths, self.nonce, id) {
                Ok(map) => {
                    *view = Some(Arc::new(ReaderView { id, map }));
                    joined.push((index, id));
                    changed = true;
                }
                Err(_) => {
                    changed |= view.take().is_some();
                    // Left meanwhile, or not readable yet: looked at again.
                    if self.registry.entry(index).word.load(SeqCst) == word {
                        again = Some(MAP_AGAIN);
                    }
                }
            }
        }
        if changed {
            let next: Views = views.clone();
            let mut old = Vec::new();
            self.table.replace(|table| old = std::mem::replace(&mut table.views, next));
            // The table two versions old: its segments of readers that left are unmapped here.
            drop(old);
        }
        // In the table the writer takes at its next loan: now they may pin.
        for (index, id) in &joined {
            self.registry.ack(*index).store(*id, SeqCst);
        }
        if !joined.is_empty() {
            self.registry.ring_acked();
        }
        if again.is_none() {
            *seen = Some(generation);
        }
        again
    }
}

/// The single writer of a slot. Owns the data segment.
pub struct Writer {
    paths: Paths,
    data: Map,
    /// (device, inode) of the data file, to recognise it on drop.
    identity: (u64, u64),
    geometry: Geometry,
    registry: Arc<Registry>,
    nonce: u64,
    /// Its readers, as the discoverer prepares them (D-170).
    readers: Arc<ReadersJob>,
    /// Scratch bitmap for the hazard scan (no allocation when publishing).
    busy: Vec<u64>,
    seq: u64,
    // Numbers left unused so far (`skip`).
    skipped: u64,
    latest_idx: u32,
    /// How long its messages are good for (Aud-8), as its header says; 0: for ever.
    valid_for_ns: u64,
    /// Monotonic time and length of its last publication.
    written_at: u64,
    written_len: usize,
    /// Publications that had to wake blocked readers (a system call each).
    wakes: u64,
    /// Change counter of the directory, bumped when the slot appears and goes.
    epoch: Epoch,
    /// The lifeline of this process, while it has writers (D-47).
    lifeline: Option<crate::lifeline::Own>,
    /// Its sealed memory (D-113), kept open: readers find it through this descriptor.
    _memory: Option<File>,
}

impl std::fmt::Debug for Writer {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Writer")
            .field("data", &self.paths.data())
            .field("geometry", &self.geometry)
            .field("seq", &self.seq)
            .finish_non_exhaustive()
    }
}

impl Writer {
    /// Creates the slot `name` under `base`, replacing one left by a dead writer.
    ///
    /// Fails with [`Error::AlreadyExists`] if a live writer owns it.
    pub fn create(base: &Path, name: &str, type_hash: &[u8; TYPE_HASH_LEN], config: WriterConfig) -> Result<Self> {
        let paths = Paths::new(base, name)?;
        let geometry = config.geometry()?;
        // Before the slot can be found: whoever reads it can tell at once if we die.
        let lifeline = crate::lifeline::own(base);
        for _attempt in 0..2 {
            let epoch = Epoch::open(base)?;
            match Self::try_create(&paths, name, type_hash, geometry, &config, epoch) {
                Err(Error::AlreadyExists) => {
                    if !remove_stale(base, name)? {
                        return Err(Error::AlreadyExists);
                    }
                }
                Ok(mut writer) => {
                    writer.lifeline = lifeline;
                    writer.join(base)?;
                    // Readers of the topic find the new slot without polling.
                    writer.epoch.bump();
                    return Ok(writer);
                }
                Err(err) => return Err(err),
            }
        }
        Err(Error::AlreadyExists)
    }

    /// Creates the slot `name` with a history of about its last `depth` messages (see
    /// [`HistoryWriter`]). The history is there before the slot can be found: a reader
    /// that finds the slot always finds its history.
    pub fn create_with_history(
        base: &Path,
        name: &str,
        type_hash: &[u8; TYPE_HASH_LEN],
        config: WriterConfig,
        depth: usize,
    ) -> Result<(Self, HistoryWriter)> {
        let paths = Paths::new(base, name)?;
        let geometry = config.geometry()?;
        // What a dead writer left goes first: removed later, it would take the new
        // history with it. A live writer keeps its slot, and its history.
        if !remove_stale(base, name)? && paths.data().exists() {
            return Err(Error::AlreadyExists);
        }
        let lifeline = crate::lifeline::own(base);
        // Dropped, and its file with it, if the slot cannot be made.
        let history = HistoryWriter::create(&history_path(base, name)?, geometry.capacity, depth)?;
        let epoch = Epoch::open(base)?;
        let mut writer = Self::try_create(&paths, name, type_hash, geometry, &config, epoch)?;
        writer.lifeline = lifeline;
        writer.join(base)?;
        // Readers of the topic find the new slot without polling.
        writer.epoch.bump();
        Ok((writer, history))
    }

    /// Tells every process of the base directory that something changed, as creating and
    /// closing a slot do. For what is announced after the slot exists (its endpoint record):
    /// who looks on the change then finds it.
    pub fn announce(&self) {
        self.epoch.bump();
    }

    fn try_create(
        paths: &Paths,
        name: &str,
        type_hash: &[u8; TYPE_HASH_LEN],
        geometry: Geometry,
        config: &WriterConfig,
        epoch: Epoch,
    ) -> Result<Self> {
        let max_readers = config.max_readers;
        let valid_for_ns = config.valid_for.map_or(0, |d| u64::try_from(d.as_nanos()).unwrap_or(u64::MAX));
        let nonce = proc::nonce();
        let pid = proc::own_pid();
        let start = proc::start_time(pid).ok_or(Error::Corrupt("cannot read own start time"))?;
        let reg_path = paths.registry(nonce);
        let tmp_path = paths.tmp(nonce);
        let sealed = crate::sealed::on();
        // Whatever fails, nothing of the slot is left: one way out below.
        let built = (|| -> Result<Made> {
            let registry = Registry::create(&reg_path, max_readers, nonce)?;
            // Sealed memory where the system can (D-113); a file only this user opens otherwise.
            let file = if sealed {
                crate::sealed::create(name, geometry.total as u64)?
            } else {
                let file = OpenOptions::new().read(true).write(true).create_new(true).mode(0o600).open(&tmp_path)?;
                // Only this user opens it; readers map it read-only, so stray writes fault.
                file.set_permissions(std::fs::Permissions::from_mode(0o600))?;
                crate::map::reserve(&file, geometry.total as u64)?;
                file
            };
            let mut map = Map::new(&file, geometry.total, true)?;
            // Nobody else can see the file before the link below.
            let mut name_bytes = [0u8; MAX_NAME_LEN];
            name_bytes[..name.len()].copy_from_slice(name.as_bytes());
            let header = DataHeader {
                magic: DATA_MAGIC,
                version: VERSION,
                header_size: HEADER_SIZE as u32,
                type_hash: *type_hash,
                name_len: name.len() as u32,
                n_buffers: geometry.n_buffers,
                capacity: geometry.capacity as u64,
                stride: geometry.stride as u64,
                total_size: geometry.total as u64,
                writer_pid: pid,
                closed: AtomicU32::new(0),
                writer_start: start,
                nonce,
                latest: AtomicU64::new(0),
                name: name_bytes,
                notify: AtomicU32::new(0),
                help_entries: geometry.help_entries,
                valid_for_ns,
            };
            map.write(0, header);
            let meta = file.metadata()?;
            if sealed {
                // Sealed once whole, then found: nobody writes it from here on but this mapping.
                crate::sealed::seal(&file)?;
                crate::sealed::publish(&file, &paths.data())?;
                return Ok((registry, map, (meta.dev(), meta.ino()), Some(file)));
            }
            // Atomic and exclusive publication of the fully initialised file.
            std::fs::hard_link(&tmp_path, paths.data()).map_err(|err| {
                if err.kind() == io::ErrorKind::AlreadyExists {
                    Error::AlreadyExists
                } else {
                    Error::from(err)
                }
            })?;
            Ok((registry, map, (meta.dev(), meta.ino()), None))
        })();
        let _ = std::fs::remove_file(&tmp_path);
        let (registry, data, identity, memory) = match built {
            Ok(built) => built,
            Err(err) => {
                let _ = std::fs::remove_file(&reg_path);
                return Err(err);
            }
        };
        let registry = Arc::new(registry);
        let empty = || ReaderTable { views: vec![None; max_readers as usize] };
        let readers = Arc::new(ReadersJob {
            paths: paths.clone(),
            nonce,
            registry: registry.clone(),
            table: Published::new(empty(), empty()),
            known: Mutex::new((vec![None; max_readers as usize], None)),
        });
        Ok(Self {
            paths: paths.clone(),
            data,
            identity,
            geometry,
            registry,
            nonce,
            readers,
            busy: vec![0; protocol::busy_words(geometry.n_buffers)],
            seq: 0,
            skipped: 0,
            latest_idx: 0,
            valid_for_ns,
            written_at: 0,
            written_len: 0,
            wakes: 0,
            epoch,
            lifeline: None,
            _memory: memory,
        })
    }

    fn header(&self) -> &DataHeader {
        self.data.view::<DataHeader>(0)
    }

    // Its readers are prepared by the discoverer of this process from now on (D-170).
    fn join(&self, base: &Path) -> Result<()> {
        let job: Arc<dyn Job> = self.readers.clone();
        crate::discoverer::join(base, &job).map(|_| ())
    }

    /// Largest payload of the slot.
    #[must_use]
    pub fn capacity(&self) -> usize {
        self.geometry.capacity
    }

    /// Number of buffers of the slot.
    #[must_use]
    pub fn n_buffers(&self) -> u32 {
        self.geometry.n_buffers
    }

    /// Sequence number of the last published sample (0 if none).
    #[must_use]
    pub fn seq(&self) -> u64 {
        self.seq
    }

    /// Publications so far that issued a wake-up system call for blocked readers.
    ///
    /// Stays at 0 while no reader blocks in [`crate::Reader::wait`]: a reader that registers
    /// or leaves costs it nothing (D-170).
    #[must_use]
    pub fn wake_count(&self) -> u64 {
        self.wakes
    }

    /// How many readers have this slot open right now (watchers are not readers, D-156).
    /// Words in shared memory: no system call. One whose process died counts until its
    /// place is reclaimed.
    #[must_use]
    pub fn readers(&self) -> usize {
        (0..self.registry.max_readers())
            .filter(|index| entry_state(self.registry.entry(*index).word.load(SeqCst)) == ENTRY_ACTIVE)
            .count()
    }

    /// How many readers and watchers its publications scan now: those the discoverer of its
    /// process took into its table (D-170). A reader that left counts until the discoverer
    /// sees it leave, one change later.
    #[must_use]
    pub fn scanned_readers(&self) -> usize {
        self.readers.table.read(|table| table.views.iter().flatten().count())
    }

    /// Total bytes of the data segment.
    #[must_use]
    pub fn segment_size(&self) -> usize {
        self.geometry.total
    }

    /// Borrows a free buffer of `len` bytes to be filled in place.
    ///
    /// The buffer holds leftover bytes of an older sample; write all of it.
    /// Nothing is published until [`Loan::commit`]; dropping the loan cancels.
    pub fn loan(&mut self, len: usize) -> Result<Loan<'_>> {
        if len > self.geometry.capacity {
            return Err(Error::PayloadTooLarge { len, capacity: self.geometry.capacity });
        }
        if self.seq >= MAX_SEQ {
            return Err(Error::SeqExhausted);
        }
        // The readers of the table the discoverer published last (D-170): a reader that
        // joined is let pin only once it is in it.
        let (data, geometry, latest_idx, busy) = (&self.data, self.geometry, self.latest_idx, &mut self.busy);
        let picked = self.readers.table.read(|table| {
            if geometry.help_entries > 0 {
                let latest = data.view::<DataHeader>(0).latest.load(SeqCst);
                let readers = table.views.iter().enumerate().filter_map(|(index, view)| {
                    let view = view.as_ref()?;
                    let at = geometry.help_offset(u32::try_from(index).ok()?);
                    Some(protocol::Helped {
                        hazard: view.hazard(),
                        ann: view.ann(),
                        help_token: data.word64(at),
                        help_word: data.word64(at + 8),
                    })
                });
                protocol::pick_free_helping(geometry.n_buffers, latest, readers, busy)
            } else {
                let hazards = table.views.iter().flatten().map(|view| view.hazard());
                protocol::pick_free(geometry.n_buffers, latest_idx, hazards, busy)
            }
        });
        let idx = picked.ok_or(Error::NoFreeBuffer)?;
        Ok(Loan { writer: self, idx, len })
    }

    /// Publishes a copy of `bytes` with logical time `stamp`. Returns its sequence number.
    pub fn set(&mut self, bytes: &[u8], stamp: i64) -> Result<u64> {
        self.set_checked(bytes, stamp, |_| Check::NONE)
    }

    /// [`Writer::set`] with the check `check_of` makes from the sequence number the message
    /// gets (D-110). The check is of what `check_of` saw: changed afterwards, it does not match.
    pub fn set_checked(&mut self, bytes: &[u8], stamp: i64, check_of: impl FnOnce(u64) -> Check) -> Result<u64> {
        let mut loan = self.loan(bytes.len())?;
        loan.copy_from_slice(bytes);
        let check = check_of(loan.seq());
        Ok(loan.commit_checked(stamp, check))
    }

    /// Monotonic time of its last publication (0 before any): what a history keeps with it.
    #[must_use]
    pub fn written_at(&self) -> u64 {
        self.written_at
    }

    /// The payload of its last publication, as it is in the slot (empty before any): the
    /// writer does not write that buffer again until its next publication.
    #[must_use]
    pub fn published(&self) -> &[u8] {
        if self.written_at == 0 {
            return &[];
        }
        self.data.bytes(self.geometry.payload_offset(self.latest_idx), self.written_len)
    }

    /// The header check (D-166) of message `seq` published at `write_mono` by this writer.
    #[must_use]
    pub fn header_check(&self, seq: u64, write_mono: u64) -> u64 {
        header_check(seq, write_mono, self.valid_for_ns, self.nonce)
    }

    /// Numbers the messages of this writer after `seq`, as the writer it takes over from
    /// did: its readers see no jump back. Only before the first message; ignored after.
    pub fn continue_from(&mut self, seq: u64) {
        if self.seq == 0 {
            self.seq = seq.min(MAX_SEQ);
        }
    }

    /// Takes over from `before`, the writer of the slot it grew from: numbers its messages
    /// after `before`'s and counts as its own the numbers `before` left unused, so that its
    /// readers see no jump back and tell what never reached it as before. Only before the
    /// first message; ignored after.
    pub fn take_over(&mut self, before: &Writer) {
        if self.seq == 0 {
            self.skipped = before.skipped;
            self.continue_from(before.seq);
        }
    }

    /// Leaves `n` numbers unused before its next message: its readers count them lost, as
    /// they count what its history overwrote. For a writer that relays another one and
    /// knows what never reached it (the gateway, D-175).
    pub fn skip(&mut self, n: u64) {
        let seq = self.seq.saturating_add(n).min(MAX_SEQ);
        self.skipped = self.skipped.saturating_add(seq - self.seq);
        self.seq = seq;
    }

    /// How many numbers it left unused so far (`skip`): its history says it with each message,
    /// so that a reader tells what never reached it from what it overwrote (D-175).
    #[must_use]
    pub fn skipped(&self) -> u64 {
        self.skipped
    }

    /// Test hook: jumps the sequence counter (only without readers).
    #[cfg(test)]
    pub(crate) fn force_seq(&mut self, seq: u64) {
        self.seq = seq;
    }
}

impl Drop for Writer {
    fn drop(&mut self) {
        // Orderly close: readers see it at once, without looking at /proc,
        // and the blocked ones are woken to find out.
        let slot = self.header();
        slot.closed.store(1, SeqCst);
        slot.notify.fetch_add(1, SeqCst);
        futex::wake_all(&slot.notify);
        // Readers that died before anyone took their places back: once the slot is gone,
        // nobody else could (the daemon finds them through the slot).
        // Opened again and checked: its header may have been damaged since (then nothing is done).
        if let Ok(registry) = Registry::open(&self.paths.registry(self.nonce), self.nonce) {
            crate::registry::free_dead(&registry, &self.paths, self.nonce);
            // Those still waiting to be taken are woken too: what it left is theirs (D-170).
            registry.ring_acked();
        }
        let _ = std::fs::remove_file(self.paths.registry(self.nonce));
        // The data last: killed before, it leaves a closed slot, which `remove_stale` takes away
        // whole (D-195). Another writer may have replaced it: only our own file goes.
        let ours =
            std::fs::metadata(self.paths.data()).map(|meta| (meta.dev(), meta.ino()) == self.identity).unwrap_or(false);
        if ours {
            let _ = std::fs::remove_file(self.paths.data());
        }
        self.epoch.bump();
    }
}

/// Maps the hazard segment of reader `id` read-only and validates it.
pub(crate) fn open_hazard(paths: &Paths, nonce: u64, id: u64) -> Result<Map> {
    let file = File::open(paths.hazard(nonce, id)).map_err(|err| {
        if err.kind() == io::ErrorKind::NotFound {
            Error::Corrupt("hazard segment of a registered reader is missing")
        } else {
            Error::Io(err)
        }
    })?;
    if file.metadata()?.len() < HAZ_SIZE as u64 {
        return Err(Error::Corrupt("hazard segment is truncated"));
    }
    let map = Map::new(&file, HAZ_SIZE, false)?;
    let header = map.view::<HazHeader>(0);
    if header.magic != HAZ_MAGIC || header.version != VERSION || header.id != id {
        return Err(Error::Corrupt("hazard segment header is invalid"));
    }
    Ok(map)
}

/// A buffer being filled; dereferences to its `len` payload bytes.
pub struct Loan<'a> {
    writer: &'a mut Writer,
    idx: u32,
    len: usize,
}

impl Loan<'_> {
    /// Publishes the buffer with logical time `stamp`. Returns its sequence number.
    pub fn commit(self, stamp: i64) -> u64 {
        self.commit_checked(stamp, Check::NONE)
    }

    /// The sequence number the commit gives it.
    #[must_use]
    pub fn seq(&self) -> u64 {
        self.writer.seq + 1
    }

    /// Publishes the buffer with logical time `stamp` and check `check` (D-110).
    pub fn commit_checked(self, stamp: i64, check: Check) -> u64 {
        let writer = self.writer;
        let seq = writer.seq + 1;
        let write_mono = proc::monotonic_ns();
        let meta = header_check(seq, write_mono, writer.valid_for_ns, writer.nonce);
        let header = BufHeader { seq, stamp, write_mono, len: self.len as u64, check: check.word(), meta };
        // The buffer is free (not latest, not pinned): no reader reads it until the publish.
        let at = writer.geometry.buf_offset(self.idx);
        writer.data.write(at, header);
        let slot = writer.header();
        protocol::publish(&slot.latest, seq, self.idx);
        // Only the readers of its table wait on it: one not in it yet is not let read, and
        // sleeps on its registry until it is (D-170).
        let wake = writer
            .readers
            .table
            .read(|table| protocol::notify_publish(&slot.notify, table.views.iter().flatten().map(|v| v.waiting())));
        if wake {
            futex::wake_all(&slot.notify);
            writer.wakes += 1;
        }
        writer.seq = seq;
        writer.latest_idx = self.idx;
        writer.written_at = write_mono;
        writer.written_len = self.len;
        seq
    }

    /// Shortens the payload to its first `len` bytes; a longer `len` changes nothing.
    ///
    /// Lets a writer borrow the full capacity, encode in place and publish
    /// exactly what it wrote.
    pub fn truncate(&mut self, len: usize) {
        self.len = self.len.min(len);
    }

    /// Index of the borrowed buffer.
    #[must_use]
    pub fn buffer_index(&self) -> u32 {
        self.idx
    }
}

impl std::ops::Deref for Loan<'_> {
    type Target = [u8];
    fn deref(&self) -> &[u8] {
        let offset = self.writer.geometry.payload_offset(self.idx);
        // The buffer is free: only this loan (which borrows the writer) touches it.
        self.writer.data.bytes(offset, self.len)
    }
}

impl std::ops::DerefMut for Loan<'_> {
    fn deref_mut(&mut self) -> &mut [u8] {
        let offset = self.writer.geometry.payload_offset(self.idx);
        self.writer.data.bytes_mut(offset, self.len)
    }
}

// Whether opening the link of a slot failed because its writer is gone (D-113): "not found",
// or "permission denied" while the kernel tears down a process that no longer runs.
pub(crate) fn writer_gone(err: io::ErrorKind, linked: Option<u32>, runs: impl Fn(u32) -> bool) -> bool {
    err == io::ErrorKind::NotFound || (err == io::ErrorKind::PermissionDenied && linked.is_some_and(|pid| !runs(pid)))
}

// Whether slot `name` has a history whose writer is gone: the link to the sealed memory of a
// process that is gone (D-113), or a history that names a process that no longer runs.
fn history_left_by_the_dead(base: &Path, name: &str) -> Result<bool> {
    let path = crate::history::history_path(base, name)?;
    if crate::sealed::dangling(&path) {
        return Ok(crate::sealed::linked_pid(&path).map_or(true, |pid| !proc::pid_runs(pid)));
    }
    match crate::history::HistoryReader::open(&path, false) {
        Ok(Some(history)) => Ok(!history.alive()),
        Ok(None) => Ok(false),
        // Gone meanwhile: opening says so, whatever the system said (`sealed::open`).
        Err(Error::NotFound) => Ok(false),
        Err(e) => Err(e),
    }
}

/// Removes the files of slot `name` if its writer is dead or closed.
///
/// Returns `Ok(true)` if a stale slot was removed, `Ok(false)` if there is
/// nothing to remove or the writer is alive.
pub fn remove_stale(base: &Path, name: &str) -> Result<bool> {
    let paths = Paths::new(base, name)?;
    let file = match File::open(paths.data()) {
        Ok(file) => Some(file),
        // A link to the sealed memory of a process that is gone (D-113): its writer died. While
        // it is being torn down the kernel says "permission denied" instead of "not found".
        Err(err)
            if crate::sealed::dangling(&paths.data())
                && writer_gone(err.kind(), crate::sealed::linked_pid(&paths.data()), proc::pid_runs) =>
        {
            None
        }
        // No data: a writer that is being made, or one killed as it closed, whose history is
        // all that is left (D-195). Its history says who wrote it.
        Err(err) if err.kind() == io::ErrorKind::NotFound => {
            if !history_left_by_the_dead(base, name)? {
                return Ok(false);
            }
            None
        }
        Err(err) => return Err(Error::Io(err)),
    };
    let len = match &file {
        Some(file) => file.metadata()?.len(),
        None => 0,
    };
    if let (Some(file), true) = (&file, len >= HEADER_SIZE as u64) {
        let map = Map::new(file, HEADER_SIZE, false)?;
        let header = map.view::<DataHeader>(0);
        let process_alive = proc::is_alive(header.writer_pid, header.writer_start);
        if header.magic == DATA_MAGIC && header.closed.load(SeqCst) == 0 && process_alive {
            return Ok(false);
        }
        // A dead process: its lifeline goes too, marked for whoever still has it. One that
        // only closed this slot keeps its own.
        if header.magic == DATA_MAGIC && !process_alive {
            if let Some(line) = crate::lifeline::Lifeline::open(base, header.writer_pid, header.writer_start) {
                line.mark_dead();
            }
        }
    }
    // Sealed memory of a process that is gone (D-113): its header went with it, the link says
    // which process it was, and its lifeline goes too.
    if file.is_none() {
        if let Some(pid) = crate::sealed::linked_pid(&paths.data()) {
            for (dead, start) in
                crate::lifeline::listed(base).into_iter().filter(|(p, s)| *p == pid && !proc::is_alive(*p, *s))
            {
                if let Some(line) = crate::lifeline::Lifeline::open(base, dead, start) {
                    line.mark_dead();
                }
            }
        }
    }
    // Garbage or orphaned: every file of the slot goes (prefix is unambiguous).
    let prefix = paths.prefix();
    for entry in std::fs::read_dir(paths.base())? {
        let entry = entry?;
        if entry.file_name().to_string_lossy().starts_with(&prefix) {
            let _ = std::fs::remove_file(entry.path());
        }
    }
    if let Ok(epoch) = Epoch::open(paths.base()) {
        epoch.bump();
    }
    Ok(true)
}

#[cfg(test)]
impl Writer {
    pub(crate) fn memory(&self) -> Option<&File> {
        self._memory.as_ref()
    }
    pub(crate) fn nonce(&self) -> u64 {
        self.nonce
    }
    pub(crate) fn payload_addr(&self, idx: u32) -> usize {
        self.data.address(self.geometry.payload_offset(idx))
    }
    pub(crate) fn help_token(&self, index: u32) -> &AtomicU64 {
        self.data.word64(self.geometry.help_offset(index))
    }
}
