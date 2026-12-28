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

//! What the cycles of a component are doing, written by the component into a small
//! shared file and read by the monitoring tools without disturbing it.
//!
//! The writer updates plain words in mapped memory: no system call and no allocation
//! per cycle. A reader takes a consistent copy (the words are guarded by a counter that
//! is odd while they change) or gives up; it never blocks the writer.

use crate::bell::{until, Claim, Waited};
use crate::error::{Error, Result};
use crate::map::Map;
use crate::proc;
use std::fs::OpenOptions;
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering::SeqCst};

const MAGIC: u32 = 0x5453_5243; // "CRST"
pub(crate) const VERSION: u32 = 8;
const SIZE: usize = 4096;
const EXTENSION: &str = "status";
/// Longest component name a status file holds.
pub const MAX_STATUS_NAME: usize = 255;

const OFF_MAGIC: usize = 0;
const OFF_VERSION: usize = 4;
const OFF_SEQ: usize = 8;
const OFF_PID: usize = 16;
const OFF_START: usize = 24;
const OFF_NAME_LEN: usize = 32;
const OFF_NAME: usize = 40;
const OFF_WORDS: usize = 304;
const WORDS: usize = 26;
// The mailbox for requests to the component: who holds it, the state of the request
// (`crate::request`: number and phase), its code, and the answer.
const OFF_CLAIM: usize = 512;
// The words end before what follows them.
const _: () = assert!(OFF_WORDS + WORDS * 8 <= OFF_CLAIM);
const OFF_REQUEST_STATE: usize = 520;
const OFF_REQUEST_CODE: usize = 528;
// How long its step had run when it was said stuck (ns); 0 when it is not (D-118). Room the
// earlier versions left at zero: an old page reads as not stuck.
const OFF_STUCK: usize = 536;
const OFF_RESULT: usize = 544;
// Lockstep: the number that names these cycles, the instant their next cycle is due, and
// what the clock said (its sequence) when that was written.
const OFF_ID: usize = 552;
const OFF_ACK_NEXT: usize = 560;
const OFF_ACK_SEQ: usize = 568;
// Why the component is not working, if a reaction took it out (a text, by words).
const OFF_CAUSE_SEQ: usize = 576;
const OFF_CAUSE_LEN: usize = 584;
const OFF_CAUSE: usize = 592;
/// Longest cause a status keeps.
pub const MAX_CAUSE: usize = 512;
// What the cycles are in their process (a stage of a chain, what drives the life cycle):
// in room the earlier versions left at zero, so an old page reads as no role.
const OFF_ROLE_SEQ: usize = 1104;
const OFF_ROLE_LEN: usize = 1112;
const OFF_ROLE: usize = 1120;
/// Longest role of a status page, in bytes.
pub const MAX_ROLE: usize = 128;
// Rung by the component when it answers and by a requester giving the page back (D-118), in
// room the earlier versions left at zero: an old component that does not ring is still seen.
const OFF_BELL: usize = 1280;
// Console lines the process lost (D-186), one store outside the words: the same for every page
// of the process. Room the earlier versions left at zero.
const OFF_CONSOLE_LOST: usize = 1288;

/// How a reader tries to get a copy that no update touched, spinning, before it yields.
const READ_ATTEMPTS: usize = 64;
/// How long a reader keeps trying, yielding, a page whose writer was taken off the processor
/// in the middle of an update: a page being written is there, not gone. Readers are never on
/// the data path (the daemon, `crom ps`, restarts, modes).
const READ_BUSY_FOR: std::time::Duration = std::time::Duration::from_millis(20);

/// The cycle in progress, or the last one, ran its step.
pub const CYCLE_RUNNING: u64 = 0;
/// The last cycle was held: a contract broke (an input's freshness, a mandatory input).
pub const CYCLE_HELD: u64 = 1;
/// The cycles are over.
pub const CYCLE_STOPPED: u64 = 2;
/// No cycles: a thread of the process that serves events from outside CROM (an executor of
/// ROS 2, D-178), with no schedule and no life cycle; never stalled.
pub const CYCLE_SERVING: u64 = 3;
/// The last cycle was given to the life cycle: a transition, a change of parameters or work
/// in quiet under way (D-182). A reader of before says it running.
pub const CYCLE_WITHHELD: u64 = 4;

/// The cycles of a component at one instant. Times in nanoseconds.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CycleStatus {
    /// Time between two cycles.
    pub period_ns: u64,
    /// How long a cycle may take from its scheduled start.
    pub deadline_ns: u64,
    /// Number of the last cycle.
    pub cycle: u64,
    /// Cycles in which the step ran.
    pub steps: u64,
    /// Cycles held because a contract broke: an input's freshness, a mandatory input (D-182).
    pub held: u64,
    /// Cycles that finished after their deadline.
    pub deadline_misses: u64,
    /// Scheduled cycles that never started.
    pub skipped: u64,
    /// Length of the last step.
    pub last_step_ns: u64,
    /// Longest step.
    pub max_step_ns: u64,
    /// How late the last cycle started.
    pub last_late_ns: u64,
    /// Latest start of a cycle after its scheduled time.
    pub max_late_ns: u64,
    /// When this was written, on the monotonic clock (see `monotonic_now_ns`).
    pub updated_mono_ns: u64,
    /// One of `CYCLE_RUNNING`, `CYCLE_HELD`, `CYCLE_STOPPED`, `CYCLE_SERVING`, `CYCLE_WITHHELD`.
    pub state: u64,
    /// Real-time priority the cycles run with; zero under ordinary scheduling.
    pub rt_priority: u64,
    /// State of the life cycle of the component; what the numbers mean is up to it.
    pub lifecycle: u64,
    /// Times a step waited for a guarded state another activity held.
    pub lock_waits: u64,
    /// Longest of those waits.
    pub lock_max_wait_ns: u64,
    /// Longest a step held a guarded state.
    pub lock_max_hold_ns: u64,
    /// The processor the cycles are tied to, plus one; zero when they are not tied to one
    /// (D-134: cromd sends what they write from that processor).
    pub cpu: u64,
    /// Allocations made inside real-time steps (Aud-4), if the process watches them.
    pub allocations: u64,
    /// 1 if the process watches its allocations; 0 if not (or a page of before: room the
    /// earlier versions left at zero).
    pub watched: u64,
    /// Messages its inputs lost, overwritten in their writers' histories before they were
    /// read (D-171, rule 2); 0 on a page of before (room the earlier versions left at zero).
    pub lost: u64,
    /// Real-time reads of its inputs that found nothing because a writer without help
    /// overtook every try (D-177); 0 on a page of before (room left at zero).
    pub busy: u64,
    /// Cycles given to the life cycle: a transition, a change of parameters or work in quiet
    /// (D-182); 0 on a page of before (room left at zero).
    pub withheld: u64,
    /// Why the worst late real-time cycle last said was late (D-184): one of `LATE_*`; 0 when
    /// none was said, or on a page of before (room left at zero).
    pub late_cause: u64,
    /// For how long that cause kept it (ns).
    pub late_cause_ns: u64,
    /// Console lines its process lost, its queue full (D-186): the same on every page of the
    /// process; 0 on a page of before (room left at zero).
    pub console_lost: u64,
}

/// No late real-time cycle was said, or its cause could not be known (D-184).
pub const LATE_UNKNOWN: u64 = 0;
/// It waited for its processor without running: a thread of more priority, or real-time
/// throttling.
pub const LATE_PREEMPTED: u64 = 1;
/// Its own work: its step took longer than its deadline.
pub const LATE_OWN_WORK: u64 = 2;
/// It was woken late: the kernel.
pub const LATE_WOKEN_LATE: u64 = 3;

impl CycleStatus {
    fn words(&self) -> [u64; WORDS] {
        [
            self.period_ns,
            self.deadline_ns,
            self.cycle,
            self.steps,
            self.held,
            self.deadline_misses,
            self.skipped,
            self.last_step_ns,
            self.max_step_ns,
            self.last_late_ns,
            self.max_late_ns,
            self.updated_mono_ns,
            self.state,
            self.rt_priority,
            self.lifecycle,
            self.lock_waits,
            self.lock_max_wait_ns,
            self.lock_max_hold_ns,
            self.cpu,
            self.allocations,
            self.watched,
            self.lost,
            self.busy,
            self.withheld,
            self.late_cause,
            self.late_cause_ns,
        ]
    }

    fn from_words(w: [u64; WORDS]) -> Self {
        CycleStatus {
            period_ns: w[0],
            deadline_ns: w[1],
            cycle: w[2],
            steps: w[3],
            held: w[4],
            deadline_misses: w[5],
            skipped: w[6],
            last_step_ns: w[7],
            max_step_ns: w[8],
            last_late_ns: w[9],
            max_late_ns: w[10],
            updated_mono_ns: w[11],
            state: w[12],
            rt_priority: w[13],
            lifecycle: w[14],
            lock_waits: w[15],
            lock_max_wait_ns: w[16],
            lock_max_hold_ns: w[17],
            cpu: w[18],
            allocations: w[19],
            watched: w[20],
            lost: w[21],
            busy: w[22],
            withheld: w[23],
            late_cause: w[24],
            late_cause_ns: w[25],
            console_lost: 0,
        }
    }
}

/// The status file of one run of cycles. The file goes away with it.
pub struct StatusWriter {
    map: Map,
    path: PathBuf,
}

impl std::fmt::Debug for StatusWriter {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("StatusWriter").field("path", &self.path).finish()
    }
}

static NEXT: AtomicU64 = AtomicU64::new(0);
static NEXT_ID: AtomicU64 = AtomicU64::new(0);

impl StatusWriter {
    /// Creates the status file of component `name` in `dir` (created if missing).
    pub fn create(dir: &Path, name: &str) -> Result<Self> {
        Self::create_with(dir, name, None)
    }

    /// Like [`StatusWriter::create`], with what the page says from the start: whoever finds
    /// the page finds it, never a page that says nothing yet.
    pub fn create_with(dir: &Path, name: &str, initial: Option<&CycleStatus>) -> Result<Self> {
        if name.is_empty() || name.len() > MAX_STATUS_NAME {
            return Err(Error::InvalidName);
        }
        crate::files::subdir(dir).map_err(Error::Io)?;
        let pid = proc::own_pid();
        let path = dir.join(format!("{pid}-{}.{EXTENSION}", NEXT.fetch_add(1, SeqCst)));
        // What a process with our pid left behind long ago is not ours.
        let _ = std::fs::remove_file(&path);
        let file =
            OpenOptions::new().read(true).write(true).create_new(true).mode(0o600).open(&path).map_err(Error::Io)?;
        let made = (|| {
            crate::map::reserve(&file, SIZE as u64).map_err(Error::Io)?;
            let map = Map::new(&file, SIZE, true)?;
            Ok::<Map, Error>(map)
        })();
        let map = match made {
            Ok(map) => map,
            Err(e) => {
                let _ = std::fs::remove_file(&path);
                return Err(e);
            }
        };
        let writer = StatusWriter { map, path };
        writer.word64(OFF_PID).store(u64::from(pid), SeqCst);
        writer.word64(OFF_START).store(proc::start_time(pid).unwrap_or(0), SeqCst);
        writer.word64(OFF_NAME_LEN).store(name.len() as u64, SeqCst);
        // It fits between OFF_NAME and OFF_WORDS (checked above), and nobody reads it before
        // the magic number is there.
        writer.map.put_text(OFF_NAME, name.as_bytes());
        // Never zero, and of nobody else on this machine while this process lives.
        let id = (u64::from(pid) << 32) | ((NEXT_ID.fetch_add(1, SeqCst) & 0x7fff_ffff) + 1);
        writer.word64(OFF_ID).store(id, SeqCst);
        writer.word64(OFF_ACK_SEQ).store(u64::MAX, SeqCst);
        writer.word32(OFF_VERSION).store(VERSION, SeqCst);
        if let Some(initial) = initial {
            writer.write(initial);
        }
        // Last: a reader takes the file as complete from here on.
        writer.word32(OFF_MAGIC).store(MAGIC, SeqCst);
        Ok(writer)
    }

    fn word32(&self, offset: usize) -> &AtomicU32 {
        self.map.word32(offset)
    }

    fn word64(&self, offset: usize) -> &AtomicU64 {
        self.map.word64(offset)
    }

    /// Publishes `status`. No system call, no allocation.
    pub fn write(&self, status: &CycleStatus) {
        let seq = self.word32(OFF_SEQ);
        // Odd while the words change.
        seq.fetch_add(1, SeqCst);
        for (index, value) in status.words().into_iter().enumerate() {
            self.word64(OFF_WORDS + index * 8).store(value, SeqCst);
        }
        seq.fetch_add(1, SeqCst);
        self.word64(OFF_CONSOLE_LOST).store(status.console_lost, SeqCst);
    }

    /// Says why a reaction took the component out of work; empty when it works again.
    pub fn set_cause(&self, cause: &str) {
        self.set_text(TextField::CAUSE, cause);
    }

    /// Says that its step is stuck, and how long it had run; `None` when it ended after all.
    /// One store, no system call.
    pub fn set_stuck(&self, took: Option<std::time::Duration>) {
        let ns = took.map_or(0, |d| crate::ns_of(d).max(1));
        self.word64(OFF_STUCK).store(ns, SeqCst);
    }

    /// Says what these cycles are in their process: `chain <name>` for a stage of a chain,
    /// `drives the life cycle` for the cycles of a run of activities that do. Empty: none.
    pub fn set_role(&self, role: &str) {
        self.set_text(TextField::ROLE, role);
    }

    // A text written a word at a time under its own number, cut at a character boundary.
    fn set_text(&self, field: TextField, text: &str) {
        let mut len = text.len().min(field.max);
        while !text.is_char_boundary(len) {
            len -= 1;
        }
        let bytes = &text.as_bytes()[..len];
        let seq = self.word64(field.seq);
        seq.fetch_add(1, SeqCst);
        for (i, chunk) in bytes.chunks(8).enumerate() {
            let mut word = [0u8; 8];
            word[..chunk.len()].copy_from_slice(chunk);
            self.word64(field.text + i * 8).store(u64::from_le_bytes(word), SeqCst);
        }
        self.word64(field.len).store(bytes.len() as u64, SeqCst);
        seq.fetch_add(1, SeqCst);
    }

    /// Takes the request somebody left for the component, if any: its number and its
    /// code. Taken, it is the component's to do and answer; its requester can no longer
    /// withdraw it (D-108). No system call.
    pub fn take(&self) -> Option<(u64, u64)> {
        crate::request::take(self.word64(OFF_REQUEST_STATE), self.word64(OFF_REQUEST_CODE))
    }

    /// The process that holds the mailbox of requests now (whoever asked the request being
    /// taken); 0 when nobody holds it.
    pub fn requester(&self) -> u32 {
        (self.word64(OFF_CLAIM).load(SeqCst) >> 32) as u32
    }

    /// Answers request `seq`, which it took, with `result`.
    pub fn complete(&self, seq: u64, result: u64) {
        crate::request::complete(self.word64(OFF_REQUEST_STATE), self.word64(OFF_RESULT), seq, result);
        crate::bell::ring(self.word32(OFF_BELL));
    }

    /// Where the file is.
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// The number that names these cycles to a source of time that runs them in lockstep.
    pub fn id(&self) -> u64 {
        self.word64(OFF_ID).load(SeqCst)
    }

    /// Tells a source of time in lockstep that these cycles have seen what the clock
    /// said (`clock_sequence`) and when their next cycle is due (`i64::MAX` for never).
    /// No system call.
    pub fn acknowledge(&self, clock_sequence: u32, next_ns: i64) {
        // Taken back first: whoever reads never pairs the new instant with the old sequence.
        self.word64(OFF_ACK_SEQ).store(u64::MAX, SeqCst);
        self.word64(OFF_ACK_NEXT).store(next_ns as u64, SeqCst);
        self.word64(OFF_ACK_SEQ).store(u64::from(clock_sequence), SeqCst);
        // Whoever drives the clock sleeps until the cycles answer (D-118 C).
        crate::bell::ring(self.word32(OFF_BELL));
    }
}

/// Why a request to a component got no answer.
#[derive(Debug)]
pub enum RequestError {
    /// The file is not the status of a component.
    NotAStatus,
    /// The component is gone.
    Dead,
    /// Somebody else is asking it something and did not finish in time.
    Busy,
    /// The component did not take it in time, and it was withdrawn: it will never be done.
    Timeout,
    /// The component took it and did not finish in time: it is being done, and its end
    /// is seen in the state of the component.
    InProgress,
    /// The file could not be opened or mapped.
    Io(std::io::Error),
}

impl std::fmt::Display for RequestError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NotAStatus => write!(f, "not the status of a component"),
            Self::Dead => write!(f, "the component is gone"),
            Self::Busy => write!(f, "somebody else is asking the component something"),
            Self::Timeout => write!(f, "the component did not take it in time: withdrawn, it will not be done"),
            Self::InProgress => write!(f, "the component is still doing it"),
            Self::Io(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for RequestError {}

/// Asks the component whose status is at `path` to do `code`, and waits for its answer
/// for at most `timeout`. The component looks at its requests between two cycles. Not
/// taken in time, the request is withdrawn ([`RequestError::Timeout`]: it will never be
/// done); taken and not finished, it is [`RequestError::InProgress`] (D-108).
///
/// Requests from several processes are served one at a time; a requester that dies
/// in the middle does not block the others.
pub fn request(path: &Path, code: u64, timeout: std::time::Duration) -> std::result::Result<u64, RequestError> {
    request_within(path, code, timeout, std::time::Duration::ZERO)
}

/// Like [`request`], and once the component took the request, waits up to `grace` more
/// for it to finish before saying it is in progress.
pub fn request_within(
    path: &Path,
    code: u64,
    timeout: std::time::Duration,
    grace: std::time::Duration,
) -> std::result::Result<u64, RequestError> {
    let file = OpenOptions::new().read(true).write(true).open(path).map_err(RequestError::Io)?;
    if file.metadata().map_err(RequestError::Io)?.len() < SIZE as u64 {
        return Err(RequestError::NotAStatus);
    }
    let map = Map::new(&file, SIZE, true).map_err(RequestError::Io)?;
    let word32 = |offset: usize| map.word32(offset);
    let word64 = |offset: usize| map.word64(offset);
    if word32(OFF_MAGIC).load(SeqCst) != MAGIC || word32(OFF_VERSION).load(SeqCst) != VERSION {
        return Err(RequestError::NotAStatus);
    }
    let owner = u32::try_from(word64(OFF_PID).load(SeqCst)).map_err(|_| RequestError::NotAStatus)?;
    let alive = || proc::is_alive(owner, word64(OFF_START).load(SeqCst));
    let deadline = std::time::Instant::now() + timeout;
    if !alive() {
        return Err(RequestError::Dead);
    }
    let bell = word32(OFF_BELL);
    // The page is asked through by one requester at a time.
    let claim = match Claim::take(word64(OFF_CLAIM), bell, deadline, alive) {
        Waited::Got(claim) => claim,
        Waited::Dead => return Err(RequestError::Dead),
        Waited::Late => return Err(RequestError::Busy),
    };
    let (state, result) = (word64(OFF_REQUEST_STATE), word64(OFF_RESULT));
    let outcome = (|| {
        // Never over a request being done (or left posted by a requester that died, which
        // the component will do): it is waited for, within the time of this one.
        let seq = match until(bell, deadline, alive, || crate::request::next(state)) {
            Waited::Got(seq) => seq,
            Waited::Dead => return Err(RequestError::Dead),
            Waited::Late => return Err(RequestError::Busy),
        };
        crate::request::post(state, word64(OFF_REQUEST_CODE), seq, code);
        match until(bell, deadline, alive, || crate::request::answer(state, result, seq)) {
            Waited::Got(answered) => return Ok(answered),
            Waited::Dead => return Err(RequestError::Dead),
            Waited::Late => {}
        }
        // Out of time: taken back, unless the component is doing it.
        match crate::request::withdraw(state, result, seq) {
            crate::request::Withdrawn::Yes => Err(RequestError::Timeout),
            crate::request::Withdrawn::Answered(answered) => Ok(answered),
            crate::request::Withdrawn::Taken => {
                let until_grace = std::time::Instant::now() + grace;
                match until(bell, until_grace, alive, || crate::request::answer(state, result, seq)) {
                    Waited::Got(answered) => Ok(answered),
                    Waited::Dead => Err(RequestError::Dead),
                    Waited::Late => Err(RequestError::InProgress),
                }
            }
        }
    })();
    drop(claim);
    outcome
}

impl Drop for StatusWriter {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
    }
}

/// The cycles of one component, followed by a source of time that runs them in lockstep:
/// the status file stays open, and asking costs a few loads.
pub struct StatusWatch {
    map: Map,
    name: String,
    pid: u32,
    start: u64,
}

impl std::fmt::Debug for StatusWatch {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("StatusWatch").field("name", &self.name).field("pid", &self.pid).finish()
    }
}

impl StatusWatch {
    /// Opens the status file at `path`. `None` if it is not (yet) a complete one. Only
    /// its header is read, written once: a writer busy with its figures never hides it.
    pub fn open(path: &Path) -> Result<Option<Self>> {
        let Some(map) = map_status(path)? else { return Ok(None) };
        let Some((name, pid)) = header(&map) else { return Ok(None) };
        let start = map.word64(OFF_START).load(SeqCst);
        Ok(Some(StatusWatch { map, name, pid, start }))
    }

    fn word64(&self, offset: usize) -> u64 {
        self.map.word64(offset).load(SeqCst)
    }

    /// The name the component gave.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The number that names these cycles: see [`StatusWriter::id`].
    pub fn id(&self) -> u64 {
        self.word64(OFF_ID)
    }

    /// Whether the cycles are over, though their process may go on.
    pub fn stopped(&self) -> bool {
        // One word, written whole: the state of the cycles.
        self.word64(OFF_WORDS + 12 * 8) == CYCLE_STOPPED
    }

    /// Whether the process of these cycles is still running.
    pub fn alive(&self) -> bool {
        proc::is_alive(self.pid, self.start)
    }

    /// What the bell of the page says now: to compare in [`wait_rung`].
    pub fn bell(&self) -> u32 {
        self.map.word32(OFF_BELL).load(SeqCst)
    }

    /// What the cycles last acknowledged: the sequence of the clock they saw, and when
    /// their next cycle is due. `None` while they are writing it, or before the first.
    pub fn acknowledged(&self) -> Option<(u32, i64)> {
        let seq = self.word64(OFF_ACK_SEQ);
        let next = self.word64(OFF_ACK_NEXT) as i64;
        let seq = u32::try_from(seq).ok()?;
        (self.word64(OFF_ACK_SEQ) == u64::from(seq)).then_some((seq, next))
    }
}

/// Sleeps until the bell of one of `pages` no longer says what it said (each with the value
/// [`StatusWatch::bell`] gave before looking), for at most `timeout`. Returns whether one rang;
/// a page of a process that does not ring is found by looking again after `timeout`.
pub fn wait_rung(pages: &[(&StatusWatch, u32)], timeout: std::time::Duration) -> bool {
    let words: Vec<(&AtomicU32, u32)> = pages.iter().map(|(w, seen)| (w.map.word32(OFF_BELL), *seen)).collect();
    if words.len() > crate::futex::WAIT_MANY_MAX {
        std::thread::sleep(timeout.min(std::time::Duration::from_millis(1)));
        return false;
    }
    crate::futex::wait_many(&words, timeout).unwrap_or(false)
}

/// A status file, as a reader finds it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StatusInfo {
    /// Name the component gave.
    pub name: String,
    /// Its process.
    pub pid: u32,
    /// Whether that process is still running.
    pub alive: bool,
    /// What its cycles were doing.
    pub status: CycleStatus,
    /// Why a reaction took it out of work (a deadline missed, an input stale); empty if none.
    pub cause: String,
    /// What the cycles are in their process (`chain <name>`, `drives the life cycle`);
    /// empty if nothing particular.
    pub role: String,
    /// Its step is stuck, and had run this long when it was said; `None` if it is not.
    pub stuck: Option<std::time::Duration>,
}

// Where a text of the page is: its number, its length and its words.
#[derive(Clone, Copy)]
struct TextField {
    seq: usize,
    len: usize,
    text: usize,
    max: usize,
}

impl TextField {
    const CAUSE: TextField = TextField { seq: OFF_CAUSE_SEQ, len: OFF_CAUSE_LEN, text: OFF_CAUSE, max: MAX_CAUSE };
    const ROLE: TextField = TextField { seq: OFF_ROLE_SEQ, len: OFF_ROLE_LEN, text: OFF_ROLE, max: MAX_ROLE };
}

// A text of the page, read whole (it is written a word at a time, under its own number).
fn read_text(word64: &dyn Fn(usize) -> u64, field: TextField) -> String {
    for _ in 0..READ_ATTEMPTS {
        let before = word64(field.seq);
        if before % 2 == 1 {
            std::hint::spin_loop();
            continue;
        }
        let len = usize::try_from(word64(field.len)).unwrap_or(0).min(field.max);
        let mut bytes = Vec::with_capacity(len);
        for i in 0..len.div_ceil(8) {
            bytes.extend_from_slice(&word64(field.text + i * 8).to_le_bytes());
        }
        bytes.truncate(len);
        if word64(field.seq) == before {
            return String::from_utf8_lossy(&bytes).into_owned();
        }
    }
    String::new()
}

// The status file at `path`, mapped to read. `None` if it is too short to be one.
fn map_status(path: &Path) -> Result<Option<Map>> {
    let file = match OpenOptions::new().read(true).open(path) {
        Ok(file) => file,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Err(Error::NotFound),
        Err(e) => return Err(Error::Io(e)),
    };
    // A file that is too short cannot be mapped whole: reading past its end would fault.
    if file.metadata().map_err(Error::Io)?.len() < SIZE as u64 {
        return Ok(None);
    }
    Ok(Some(Map::new(&file, SIZE, false)?))
}

// The name and the process of a complete status file: written once, before its magic.
fn header(map: &Map) -> Option<(String, u32)> {
    if map.word32(OFF_MAGIC).load(SeqCst) != MAGIC || map.word32(OFF_VERSION).load(SeqCst) != VERSION {
        return None;
    }
    let name_len = usize::try_from(map.word64(OFF_NAME_LEN).load(SeqCst)).unwrap_or(usize::MAX);
    let pid = u32::try_from(map.word64(OFF_PID).load(SeqCst)).ok()?;
    if !(1..=MAX_STATUS_NAME).contains(&name_len) {
        return None;
    }
    let mut name = vec![0u8; name_len];
    map.get_text(OFF_NAME, &mut name);
    Some((String::from_utf8(name).ok()?, pid))
}

/// Reads one status file. `None` if it is not a complete status file, or if no
/// consistent copy could be taken in [`READ_BUSY_FOR`] (its writer kept updating it).
pub fn read_status(path: &Path) -> Result<Option<StatusInfo>> {
    let Some(map) = map_status(path)? else { return Ok(None) };
    Ok(info_of(&map, &mut |pid, start| proc::is_alive(pid, start)))
}

// What a mapped status page says now; `None` if it is not a complete one, or busy for too
// long.
// `alive` says whether a process (pid and start) is still running.
fn info_of(map: &Map, alive: &mut dyn FnMut(u32, u64) -> bool) -> Option<StatusInfo> {
    let (name, pid) = header(map)?;
    let word32 = |offset: usize| map.word32(offset).load(SeqCst);
    let word64 = |offset: usize| map.word64(offset).load(SeqCst);
    // One consistent copy of the words, if no update touched it.
    let copy = || {
        let before = word32(OFF_SEQ);
        if before % 2 == 1 {
            return None;
        }
        let mut words = [0u64; WORDS];
        for (index, word) in words.iter_mut().enumerate() {
            *word = word64(OFF_WORDS + index * 8);
        }
        (word32(OFF_SEQ) == before).then_some(words)
    };
    let mut words = (0..READ_ATTEMPTS).find_map(|_| {
        copy().or_else(|| {
            std::hint::spin_loop();
            None
        })
    });
    let started = std::time::Instant::now();
    while words.is_none() && started.elapsed() < READ_BUSY_FOR {
        std::thread::sleep(std::time::Duration::from_micros(100));
        words = copy();
    }
    let words = words?;
    let alive = alive(pid, word64(OFF_START));
    let cause = read_text(&word64, TextField::CAUSE);
    let role = read_text(&word64, TextField::ROLE);
    let stuck = Some(word64(OFF_STUCK)).filter(|ns| *ns > 0).map(std::time::Duration::from_nanos);
    let status = CycleStatus { console_lost: word64(OFF_CONSOLE_LOST), ..CycleStatus::from_words(words) };
    Some(StatusInfo { name, pid, alive, status, cause, role, stuck })
}

// Whether a time of a file is less than a second ago (or in the future): the grain of the
// times of a file system is the tick of the kernel, coarser than two changes.
// Whether the file at `path` changed within a second; one that cannot be looked at did not.
fn recently_changed(path: &Path) -> bool {
    std::fs::metadata(path).and_then(|m| m.modified()).is_ok_and(crate::files::changed_within_a_second)
}

/// The status pages of a directory, followed look after look (D-154): each page stays
/// mapped, and the directory is listed again only when it changed (a page came or went), so
/// a look costs a few loads per page and no system call for those already known.
#[derive(Default)]
pub struct StatusPages {
    dir: PathBuf,
    // Whether the directory changed since it was last listed.
    listed: crate::files::DirChanges,
    pages: Vec<(PathBuf, Map)>,
    // A page was not complete when listed: the next look lists again.
    pending: bool,
}

impl std::fmt::Debug for StatusPages {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("StatusPages").field("dir", &self.dir).field("pages", &self.pages.len()).finish()
    }
}

impl StatusPages {
    /// Follows the status pages of `dir`; nothing is read until the first look.
    pub fn new(dir: &Path) -> Self {
        StatusPages {
            dir: dir.to_path_buf(),
            listed: crate::files::DirChanges::new(),
            pages: Vec::new(),
            pending: false,
        }
    }

    /// What every page says now, in the order they were made, as [`scan_status`] gives them.
    pub fn look(&mut self) -> Vec<StatusInfo> {
        // A page that was not complete when listed is looked for again.
        if self.listed.changed(&self.dir) || self.pending {
            self.list();
        }
        // Each process is looked for once per look, however many pages it has.
        let mut known: std::collections::BTreeMap<(u32, u64), bool> = std::collections::BTreeMap::new();
        let mut alive = |pid: u32, start: u64| *known.entry((pid, start)).or_insert_with(|| proc::is_alive(pid, start));
        self.pages.iter().filter_map(|(_, map)| info_of(map, &mut alive)).collect()
    }

    fn list(&mut self) {
        self.pending = false;
        let Ok(entries) = std::fs::read_dir(&self.dir) else {
            self.pages.clear();
            return;
        };
        let mut kept: Vec<(PathBuf, Map)> = Vec::new();
        let mut old: std::collections::BTreeMap<PathBuf, Map> = std::mem::take(&mut self.pages).into_iter().collect();
        for entry in entries.flatten() {
            let path = entry.path();
            if path.extension().and_then(|e| e.to_str()) != Some(EXTENSION) {
                continue;
            }
            match old.remove(&path) {
                Some(map) => kept.push((path, map)),
                None => {
                    match map_status(&path) {
                        Ok(Some(map)) if header(&map).is_some() => kept.push((path, map)),
                        // Being made (it changed within a second): looked for again next time.
                        // One that stays broken is left, not listed again at every look.
                        _ => self.pending |= recently_changed(&path),
                    }
                }
            }
        }
        kept.sort_by_key(|(path, _)| (made_order(path), path.clone()));
        self.pages = kept;
    }
}

/// Every status file of `dir` that could be read, with its path. A directory that
/// does not exist has none.
pub fn scan_status(dir: &Path) -> Result<Vec<(PathBuf, StatusInfo)>> {
    let entries = match std::fs::read_dir(dir) {
        Ok(entries) => entries,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(Vec::new()),
        Err(e) => return Err(Error::Io(e)),
    };
    let mut found = Vec::new();
    for entry in entries.flatten() {
        let path = entry.path();
        if path.extension().and_then(|e| e.to_str()) != Some(EXTENSION) {
            continue;
        }
        // Gone or changing while we look: not there this time.
        if let Ok(Some(info)) = read_status(&path) {
            found.push((path, info));
        }
    }
    // In the order they were made: by process, then by number (`<pid>-<n>`), as numbers.
    found.sort_by_key(|(path, _)| (made_order(path), path.clone()));
    Ok(found)
}

// The process and the number in the name of a status file; past the rest if it has none.
fn made_order(path: &Path) -> (u64, u64) {
    let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or("");
    stem.split_once('-').and_then(|(pid, n)| Some((pid.parse().ok()?, n.parse().ok()?))).unwrap_or((u64::MAX, u64::MAX))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::Cell;

    // A text whose number stays odd (its writer never finishes) is given up, empty; one
    // whose number moves while it is copied is copied again.
    // Verifies SR-18.
    #[test]
    fn a_text_is_read_whole_or_given_up() {
        let field = TextField::ROLE;
        let text = u64::from_le_bytes(*b"chain rt");
        let busy = |offset: usize| if offset == field.seq { 3 } else { 0 };
        assert_eq!(read_text(&busy, field), "");
        let looks = Cell::new(0u64);
        let moving = |offset: usize| match offset {
            o if o == field.seq => {
                looks.set(looks.get() + 1);
                // 2 on the first look, 4 on the second (changed while copied), then 4.
                if looks.get() == 1 {
                    2
                } else {
                    4
                }
            }
            o if o == field.len => 8,
            o if o == field.text => text,
            _ => 0,
        };
        assert_eq!(read_text(&moving, field), "chain rt");
        assert!(looks.get() >= 3, "copied again: {}", looks.get());
    }
}
