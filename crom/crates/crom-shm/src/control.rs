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

//! The control page of a component: its ports (the name each was declared with, where it
//! points now, its type) and a mailbox where somebody outside leaves remapping rules for
//! them. Each port looks at the mailbox when it is used (one load) and answers in it.
//!
//! Everything in the page is read and written through atomics, texts too (a word at a
//! time, under a sequence number that is odd while they change).

use crate::bell::{until, Claim, Waited};
use crate::error::{Error, Result};
use crate::map::Map;
use crate::proc;
use std::fs::OpenOptions;
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering::SeqCst};
use std::sync::Mutex;
use std::time::{Duration, Instant};

const MAGIC: u32 = 0x5443_5243; // "CRCT"
pub(crate) const VERSION: u32 = 2;
const EXTENSION: &str = "control";

/// Longest name of a node, a topic or a type the page keeps.
pub const MAX_CONTROL_TEXT: usize = 256;
/// Most ports of a component that can be remapped from outside.
pub const MAX_CONTROL_PORTS: usize = 256;
/// Most rules of one request.
pub const MAX_CONTROL_RULES: usize = 32;
const MAX_MESSAGE: usize = 512;

const OFF_MAGIC: usize = 0;
const OFF_VERSION: usize = 4;
const OFF_PID: usize = 8;
const OFF_START: usize = 16;
const OFF_CLAIM: usize = 24;
const OFF_SEQ: usize = 32;
const OFF_RULES_N: usize = 40;
const OFF_NODE: usize = 48; // a text: length, then words
const TEXT_SIZE: usize = 8 + MAX_CONTROL_TEXT;

// Rung by whoever answers and by a requester giving the page back (D-118), in room the
// earlier versions left at zero: an old process that does not ring is still seen.
const OFF_BELL: usize = 504;

const OFF_RULES: usize = 512;
const RULE_SIZE: usize = 1024;
const R_PORT: usize = 0;
const R_WAIT_MS: usize = 8;
// What became of the rule, decided once by whoever gets there first (D-127): the request
// it is of, and its state (see `fate`). Word 24 is not used since version 2.
const R_FATE: usize = 16;
const R_TARGET: usize = 32;
const R_MESSAGE: usize = R_TARGET + TEXT_SIZE;

const OFF_PORTS: usize = OFF_RULES + MAX_CONTROL_RULES * RULE_SIZE;
const PORT_SIZE: usize = 1024;
const P_STATE: usize = 0;
const P_GEN: usize = 8;
const P_DECLARED: usize = 16;
const P_CURRENT: usize = P_DECLARED + TEXT_SIZE;
const P_TYPE: usize = P_CURRENT + TEXT_SIZE;

const SIZE: usize = (OFF_PORTS + MAX_CONTROL_PORTS * PORT_SIZE).div_ceil(4096) * 4096;

const PORT_FREE: u64 = 0;

/// What a port is: a topic it reads or writes, or a service or an action it serves or
/// asks, moved as one (all its hidden topics together).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PortKind {
    /// Reads a topic.
    Input = 1,
    /// Writes a topic.
    Output = 2,
    /// Serves a service.
    Server = 3,
    /// Asks a service.
    Client = 4,
    /// Serves an action.
    ActionServer = 5,
    /// Asks an action.
    ActionClient = 6,
}

impl PortKind {
    /// Every kind.
    pub const ALL: [PortKind; 6] = [
        PortKind::Input,
        PortKind::Output,
        PortKind::Server,
        PortKind::Client,
        PortKind::ActionServer,
        PortKind::ActionClient,
    ];

    /// As it is written: `in`, `out`, `server`, `client`, `action_server`, `action_client`.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            PortKind::Input => "in",
            PortKind::Output => "out",
            PortKind::Server => "server",
            PortKind::Client => "client",
            PortKind::ActionServer => "action_server",
            PortKind::ActionClient => "action_client",
        }
    }

    /// The kind written `name`.
    #[must_use]
    pub fn from_name(name: &str) -> Option<PortKind> {
        PortKind::ALL.into_iter().find(|k| k.name() == name)
    }

    fn from_state(state: u64) -> Option<PortKind> {
        PortKind::ALL.into_iter().find(|k| *k as u64 == state)
    }
}

/// The rule was applied: the port points at its target.
pub const REMAP_OK: u64 = 1;
/// The target has another type: nothing changed.
pub const REMAP_TYPE: u64 = 2;
/// The target is not a name: nothing changed.
pub const REMAP_NAME: u64 = 3;
/// The target had no data within the time given: nothing changed.
pub const REMAP_NO_DATA: u64 = 4;
/// Something else failed (said in the message): nothing changed.
pub const REMAP_FAILED: u64 = 5;

// The state of a rule in `R_FATE`, below the number of its request: waiting, answered
// with a code (`REMAP_OK`...), or given up by whoever asked.
const FATE_WAITING: u64 = 0;
const FATE_GIVEN_UP: u64 = 0xff;

fn fate(seq: u64, state: u64) -> u64 {
    (seq << 8) | state
}

fn file_name(dir: &Path, pid: u32, n: u64) -> PathBuf {
    dir.join(format!("{pid}-{n}.{EXTENSION}"))
}

// A view of a page, mapped by its owner or by somebody outside.
struct Page {
    map: Map,
}

impl Page {
    fn w32(&self, offset: usize) -> &AtomicU32 {
        self.map.word32(offset)
    }

    fn w64(&self, offset: usize) -> &AtomicU64 {
        self.map.word64(offset)
    }

    // A text of at most `cap` bytes at `offset`: its length, then its bytes eight at a time.
    fn put(&self, offset: usize, cap: usize, text: &str) {
        let bytes = &text.as_bytes()[..text.len().min(cap)];
        for (i, chunk) in bytes.chunks(8).enumerate() {
            let mut word = [0u8; 8];
            word[..chunk.len()].copy_from_slice(chunk);
            self.w64(offset + 8 + i * 8).store(u64::from_le_bytes(word), SeqCst);
        }
        self.w64(offset).store(bytes.len() as u64, SeqCst);
    }

    fn get(&self, offset: usize, cap: usize) -> String {
        let len = usize::try_from(self.w64(offset).load(SeqCst)).unwrap_or(usize::MAX).min(cap);
        let mut bytes = Vec::with_capacity(len);
        for i in 0..len.div_ceil(8) {
            bytes.extend_from_slice(&self.w64(offset + 8 + i * 8).load(SeqCst).to_le_bytes());
        }
        bytes.truncate(len);
        String::from_utf8_lossy(&bytes).into_owned()
    }

    fn rule(index: usize) -> usize {
        OFF_RULES + index * RULE_SIZE
    }

    fn port(index: usize) -> usize {
        OFF_PORTS + index * PORT_SIZE
    }

    // A port as it is now; `None` if free or changing all the time.
    fn read_port(&self, index: usize) -> Option<PortEntry> {
        let at = Self::port(index);
        for _ in 0..64 {
            let gen = self.w64(at + P_GEN).load(SeqCst);
            if gen % 2 == 1 {
                std::thread::yield_now();
                continue;
            }
            let state = self.w64(at + P_STATE).load(SeqCst);
            if state == PORT_FREE {
                return None;
            }
            // A kind this program does not know (a newer one wrote it) is not shown.
            let kind = PortKind::from_state(state)?;
            let entry = PortEntry {
                index,
                kind,
                declared: self.get(at + P_DECLARED, MAX_CONTROL_TEXT),
                current: self.get(at + P_CURRENT, MAX_CONTROL_TEXT),
                ros_type: self.get(at + P_TYPE, MAX_CONTROL_TEXT),
            };
            if self.w64(at + P_GEN).load(SeqCst) == gen {
                return Some(entry);
            }
        }
        None
    }
}

/// A port as the control page says it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PortEntry {
    /// Its place in the page.
    pub index: usize,
    /// What it is.
    pub kind: PortKind,
    /// The name it was declared with (after the remapping of the command line).
    pub declared: String,
    /// Where it points now.
    pub current: String,
    /// Its type.
    pub ros_type: String,
}

/// What a port finds in the mailbox for it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Asked {
    /// The mailbox is being written: look again later.
    Later,
    /// Nothing for this port in the request numbered so.
    Nothing(u64),
    /// Rule `rule` of request `seq`: point at `target`, once it has data within `wait`
    /// if there is one.
    Remap {
        /// Number of the request.
        seq: u64,
        /// Place of the rule.
        rule: usize,
        /// Full name to point at.
        target: String,
        /// Switch only once the target has data, within this.
        wait: Option<Duration>,
    },
}

/// The control page of a component, kept by it. The file goes away with it.
pub struct Control {
    page: Page,
    path: PathBuf,
    // Ports are added and removed by the threads of the program one at a time.
    ports: Mutex<()>,
    // Whether a port that did not fit was said already.
    refused: AtomicBool,
}

impl std::fmt::Debug for Control {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Control").field("path", &self.path).finish()
    }
}

static NEXT: AtomicU64 = AtomicU64::new(0);

impl Control {
    /// Creates the control page of component `node` in `dir` (created if missing).
    pub fn create(dir: &Path, node: &str) -> Result<Self> {
        if node.is_empty() || node.len() > MAX_CONTROL_TEXT {
            return Err(Error::InvalidName);
        }
        crate::files::subdir(dir).map_err(Error::Io)?;
        let pid = proc::own_pid();
        let path = file_name(dir, pid, NEXT.fetch_add(1, SeqCst));
        // What a process with our pid left behind long ago is not ours.
        let _ = std::fs::remove_file(&path);
        let file =
            OpenOptions::new().read(true).write(true).create_new(true).mode(0o600).open(&path).map_err(Error::Io)?;
        let made = (|| {
            crate::map::reserve(&file, SIZE as u64).map_err(Error::Io)?;
            Ok::<Map, Error>(Map::new(&file, SIZE, true)?)
        })();
        let map = match made {
            Ok(map) => map,
            Err(e) => {
                let _ = std::fs::remove_file(&path);
                return Err(e);
            }
        };
        let control = Control { page: Page { map }, path, ports: Mutex::new(()), refused: AtomicBool::new(false) };
        let p = &control.page;
        p.w64(OFF_PID).store(u64::from(pid), SeqCst);
        p.w64(OFF_START).store(proc::start_time(pid).unwrap_or(0), SeqCst);
        p.put(OFF_NODE, MAX_CONTROL_TEXT, node);
        p.w32(OFF_VERSION).store(VERSION, SeqCst);
        // Last: whoever reads takes the page as complete from here on.
        p.w32(OFF_MAGIC).store(MAGIC, SeqCst);
        Ok(control)
    }

    /// Where it is.
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Adds a port; its place, or `None` if the page is full (it is then not remapped
    /// from outside) or a name is too long.
    pub fn add_port(&self, kind: PortKind, declared: &str, ros_type: &str) -> Option<usize> {
        if declared.len() > MAX_CONTROL_TEXT || ros_type.len() > MAX_CONTROL_TEXT {
            return None;
        }
        let _one = self.ports.lock().unwrap_or_else(|e| e.into_inner());
        let p = &self.page;
        let index = (0..MAX_CONTROL_PORTS).find(|&i| p.w64(Page::port(i) + P_STATE).load(SeqCst) == PORT_FREE)?;
        let at = Page::port(index);
        p.w64(at + P_GEN).fetch_add(1, SeqCst);
        p.put(at + P_DECLARED, MAX_CONTROL_TEXT, declared);
        p.put(at + P_CURRENT, MAX_CONTROL_TEXT, declared);
        p.put(at + P_TYPE, MAX_CONTROL_TEXT, ros_type);
        p.w64(at + P_STATE).store(kind as u64, SeqCst);
        p.w64(at + P_GEN).fetch_add(1, SeqCst);
        Some(index)
    }

    /// Whether this is the first port that does not fit: it is said once for each page.
    pub fn first_refusal(&self) -> bool {
        !self.refused.swap(true, SeqCst)
    }

    /// The port at `index` points at `current` now.
    pub fn set_current(&self, index: usize, current: &str) {
        if index >= MAX_CONTROL_PORTS {
            return;
        }
        let at = Page::port(index);
        let p = &self.page;
        p.w64(at + P_GEN).fetch_add(1, SeqCst);
        p.put(at + P_CURRENT, MAX_CONTROL_TEXT, current);
        p.w64(at + P_GEN).fetch_add(1, SeqCst);
    }

    /// The port at `index` is gone.
    pub fn remove_port(&self, index: usize) {
        if index >= MAX_CONTROL_PORTS {
            return;
        }
        let _one = self.ports.lock().unwrap_or_else(|e| e.into_inner());
        let at = Page::port(index);
        let p = &self.page;
        p.w64(at + P_GEN).fetch_add(1, SeqCst);
        p.w64(at + P_STATE).store(PORT_FREE, SeqCst);
        p.w64(at + P_GEN).fetch_add(1, SeqCst);
    }

    /// The number of the last request: a port that saw it already has nothing new. One load.
    pub fn seq(&self) -> u64 {
        self.page.w64(OFF_SEQ).load(SeqCst)
    }

    /// What the request in the mailbox asks of port `index`.
    pub fn asked(&self, index: usize) -> Asked {
        let p = &self.page;
        let seq = p.w64(OFF_SEQ).load(SeqCst);
        if seq % 2 == 1 {
            return Asked::Later;
        }
        let n = usize::try_from(p.w64(OFF_RULES_N).load(SeqCst)).unwrap_or(0).min(MAX_CONTROL_RULES);
        let mut found = None;
        for rule in 0..n {
            let at = Page::rule(rule);
            if p.w64(at + R_PORT).load(SeqCst) == index as u64 {
                let target = p.get(at + R_TARGET, MAX_CONTROL_TEXT);
                let wait = p.w64(at + R_WAIT_MS).load(SeqCst);
                found = Some((rule, target, (wait > 0).then(|| Duration::from_millis(wait))));
                break;
            }
        }
        // Read whole, or read again later.
        if p.w64(OFF_SEQ).load(SeqCst) != seq {
            return Asked::Later;
        }
        match found {
            Some((rule, target, wait)) => Asked::Remap { seq, rule, target, wait },
            None => Asked::Nothing(seq),
        }
    }

    /// Answers rule `rule` of request `seq`. `false` if that request is no longer there
    /// (whoever asked gave up): what was done for it should be undone.
    /// The answer and giving up race for the rule, and one of them wins (D-127): a new
    /// request that comes once all answered does not undo what was answered.
    pub fn answer(&self, seq: u64, rule: usize, code: u64, message: &str) -> bool {
        if rule >= MAX_CONTROL_RULES || self.seq() != seq {
            return false;
        }
        let at = Page::rule(rule);
        let p = &self.page;
        let word = p.w64(at + R_FATE);
        let waiting = fate(seq, FATE_WAITING);
        if word.load(SeqCst) != waiting {
            return false;
        }
        // A code that says nothing (0) or looks like giving up is a failure.
        let code = if (1..FATE_GIVEN_UP).contains(&code) { code } else { REMAP_FAILED };
        // Only the text can be overwritten by an answer that lost: the outcome cannot.
        p.put(at + R_MESSAGE, MAX_MESSAGE, message);
        let won = word.compare_exchange(waiting, fate(seq, code), SeqCst, SeqCst).is_ok();
        crate::bell::ring(p.w32(OFF_BELL));
        won
    }
}

impl Drop for Control {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
    }
}

/// The control page of a component, as somebody outside sees it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ControlInfo {
    /// The file.
    pub path: PathBuf,
    /// The process of the component.
    pub pid: u32,
    /// The full name of the component.
    pub node: String,
    /// Its ports, in their places.
    pub ports: Vec<PortEntry>,
}

fn open(path: &Path) -> std::io::Result<Option<(Page, u32, u64)>> {
    let file = OpenOptions::new().read(true).write(true).open(path)?;
    if file.metadata()?.len() < SIZE as u64 {
        return Ok(None);
    }
    let page = Page { map: Map::new(&file, SIZE, true)? };
    if page.w32(OFF_MAGIC).load(SeqCst) != MAGIC || page.w32(OFF_VERSION).load(SeqCst) != VERSION {
        return Ok(None);
    }
    let pid = u32::try_from(page.w64(OFF_PID).load(SeqCst)).unwrap_or(0);
    let start = page.w64(OFF_START).load(SeqCst);
    Ok(Some((page, pid, start)))
}

/// The control pages of the live components in `dir` (looking removes nothing: the pages
/// of processes that are gone are for [`remove_dead_controls`]).
pub fn controls(dir: &Path) -> Vec<ControlInfo> {
    let mut found = Vec::new();
    let Ok(entries) = std::fs::read_dir(dir) else { return found };
    for entry in entries.flatten() {
        let path = entry.path();
        if path.extension().map_or(true, |e| e != EXTENSION) {
            continue;
        }
        let Ok(Some((page, pid, start))) = open(&path) else { continue };
        if !proc::is_alive(pid, start) {
            continue;
        }
        let ports = (0..MAX_CONTROL_PORTS).filter_map(|i| page.read_port(i)).collect();
        found.push(ControlInfo { node: page.get(OFF_NODE, MAX_CONTROL_TEXT), path, pid, ports });
    }
    found.sort_by(|a, b| (&a.node, a.pid).cmp(&(&b.node, b.pid)));
    found
}

/// Removes from `dir` the control pages of processes that are gone: how many.
pub fn remove_dead_controls(dir: &Path) -> usize {
    let Ok(entries) = std::fs::read_dir(dir) else { return 0 };
    let mut gone = 0;
    for entry in entries.flatten() {
        let path = entry.path();
        if path.extension().map_or(true, |e| e != EXTENSION) {
            continue;
        }
        let Ok(Some((_, pid, start))) = open(&path) else { continue };
        if !proc::is_alive(pid, start) && std::fs::remove_file(&path).is_ok() {
            gone += 1;
        }
    }
    gone
}

/// A rule for one port, from outside.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ControlRule {
    /// The place of the port.
    pub port: usize,
    /// The full name to point it at.
    pub target: String,
    /// Switch only once the target has data, within this.
    pub wait: Option<Duration>,
}

/// Why a request could not be made.
#[derive(Debug)]
pub enum ControlError {
    /// Not a control page.
    NotAControl,
    /// The component is gone.
    Dead,
    /// Somebody else is asking it something, for longer than we could wait.
    Busy,
    /// Too many rules, or a name too long.
    TooMuch,
    /// The file could not be used.
    Io(std::io::Error),
}

impl std::fmt::Display for ControlError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NotAControl => write!(f, "not the control page of a component"),
            Self::Dead => write!(f, "the component is gone"),
            Self::Busy => write!(f, "somebody else is asking the component something"),
            Self::TooMuch => {
                write!(f, "at most {MAX_CONTROL_RULES} rules, with names of at most {MAX_CONTROL_TEXT} bytes")
            }
            Self::Io(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for ControlError {}

/// What became of a rule: its code (`REMAP_OK`...) and what the port said; `None` if
/// the port did not take it in time.
pub type ControlAnswer = Option<(u64, String)>;

/// Leaves `rules` in the mailbox of the page at `path` and waits for every port to
/// answer, for at most `timeout`. Those that did not answer by then are told to forget
/// it (a port that took it after all undoes it). Requests from several processes are
/// served one at a time; a requester that dies in the middle does not block the others.
pub fn ask(
    path: &Path,
    rules: &[ControlRule],
    timeout: Duration,
) -> std::result::Result<Vec<ControlAnswer>, ControlError> {
    if rules.len() > MAX_CONTROL_RULES
        || rules.iter().any(|r| r.target.len() > MAX_CONTROL_TEXT || r.port >= MAX_CONTROL_PORTS)
    {
        return Err(ControlError::TooMuch);
    }
    let (page, owner, start) = open(path).map_err(ControlError::Io)?.ok_or(ControlError::NotAControl)?;
    let alive = || proc::is_alive(owner, start);
    let deadline = Instant::now() + timeout;
    if !alive() {
        return Err(ControlError::Dead);
    }
    let bell = page.w32(OFF_BELL);
    let claim = match Claim::take(page.w64(OFF_CLAIM), bell, deadline, alive) {
        Waited::Got(claim) => claim,
        Waited::Dead => return Err(ControlError::Dead),
        Waited::Late => return Err(ControlError::Busy),
    };
    let seq_word = page.w64(OFF_SEQ);
    // Odd while written: no port reads half a request.
    let before = seq_word.load(SeqCst) & !1;
    seq_word.store(before + 1, SeqCst);
    for (i, r) in rules.iter().enumerate() {
        let at = Page::rule(i);
        // Waiting for the request about to be: an answer to an older one cannot land.
        page.w64(at + R_FATE).store(fate(before + 2, FATE_WAITING), SeqCst);
        page.w64(at + R_PORT).store(r.port as u64, SeqCst);
        let wait = r.wait.map_or(0, |w| u64::try_from(w.as_millis()).unwrap_or(u64::MAX).max(1));
        page.w64(at + R_WAIT_MS).store(wait, SeqCst);
        page.put(at + R_TARGET, MAX_CONTROL_TEXT, &r.target);
    }
    page.w64(OFF_RULES_N).store(rules.len() as u64, SeqCst);
    let seq = before + 2;
    seq_word.store(seq, SeqCst);
    // The answer of a rule whose fate is `word`, if it was answered.
    let answer_of = |page: &Page, i: usize, word: u64| -> ControlAnswer {
        let state = word & 0xff;
        (word >> 8 == seq && state != FATE_WAITING && state != FATE_GIVEN_UP)
            .then(|| (state, page.get(Page::rule(i) + R_MESSAGE, MAX_MESSAGE)))
    };
    let answers = |page: &Page| -> Vec<ControlAnswer> {
        (0..rules.len()).map(|i| answer_of(page, i, page.w64(Page::rule(i) + R_FATE).load(SeqCst))).collect()
    };
    let outcome = match until(bell, deadline, alive, || Some(answers(&page)).filter(|a| a.iter().all(Option::is_some)))
    {
        Waited::Got(all) => all,
        Waited::Dead | Waited::Late => answers(&page),
    };
    let outcome = if outcome.iter().all(Option::is_some) {
        outcome
    } else {
        // Given up, rule by rule against its answer: one that answered first counts, one
        // that comes later finds it given up and undoes what it did.
        let outcome: Vec<ControlAnswer> = (0..rules.len())
            .map(|i| {
                let word = page.w64(Page::rule(i) + R_FATE);
                match word.compare_exchange(fate(seq, FATE_WAITING), fate(seq, FATE_GIVEN_UP), SeqCst, SeqCst) {
                    Ok(_) => None,
                    Err(now) => answer_of(&page, i, now),
                }
            })
            .collect();
        // And an empty request in its place: a port that did not look yet takes nothing.
        seq_word.store(seq + 1, SeqCst);
        page.w64(OFF_RULES_N).store(0, SeqCst);
        seq_word.store(seq + 2, SeqCst);
        outcome
    };
    drop(claim);
    if !alive() && outcome.iter().any(Option::is_none) {
        return Err(ControlError::Dead);
    }
    Ok(outcome)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dir(what: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("crom-control-{what}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d
    }

    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn every_kind_of_port_is_seen_as_it_is_and_an_unknown_one_is_not_shown() {
        let d = dir("kinds");
        let c = Control::create(&d, "/robot/all").unwrap();
        for kind in PortKind::ALL {
            assert_eq!(PortKind::from_name(kind.name()), Some(kind));
            c.add_port(kind, &format!("/{}", kind.name()), "t/srv/T").unwrap();
        }
        assert_eq!(PortKind::from_name("sideways"), None);
        let seen: Vec<PortKind> = controls(&d)[0].ports.iter().map(|p| p.kind).collect();
        assert_eq!(seen, PortKind::ALL);
        // What a newer program could write: a kind this one does not know.
        let at = Page::port(0);
        c.page.w64(at + P_STATE).store(99, SeqCst);
        let seen: Vec<PortKind> = controls(&d)[0].ports.iter().map(|p| p.kind).collect();
        assert_eq!(seen, PortKind::ALL[1..]);
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn ports_are_seen_from_outside_as_they_are_and_go_with_the_page() {
        let d = dir("ports");
        let c = Control::create(&d, "/robot/fusion").unwrap();
        let a = c.add_port(PortKind::Input, "/scan", "sensor_msgs/msg/LaserScan").unwrap();
        let b = c.add_port(PortKind::Output, "/odom", "nav_msgs/msg/Odometry").unwrap();
        c.set_current(a, "/scan_back");
        let found = controls(&d);
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].node, "/robot/fusion");
        assert_eq!(found[0].pid, std::process::id());
        assert_eq!(
            found[0].ports,
            [
                PortEntry {
                    index: a,
                    kind: PortKind::Input,
                    declared: "/scan".into(),
                    current: "/scan_back".into(),
                    ros_type: "sensor_msgs/msg/LaserScan".into()
                },
                PortEntry {
                    index: b,
                    kind: PortKind::Output,
                    declared: "/odom".into(),
                    current: "/odom".into(),
                    ros_type: "nav_msgs/msg/Odometry".into()
                },
            ]
        );
        c.remove_port(a);
        assert_eq!(controls(&d)[0].ports.len(), 1);
        // A freed place is taken again; the page holds what fits and refuses the rest.
        assert_eq!(c.add_port(PortKind::Input, "/x", "t/msg/T"), Some(a));
        let long = format!("/{}", "a".repeat(MAX_CONTROL_TEXT));
        assert_eq!(c.add_port(PortKind::Input, &long, "t/msg/T"), None);
        let mut all = vec![];
        while let Some(i) = c.add_port(PortKind::Input, "/many", "t/msg/T") {
            all.push(i);
        }
        assert_eq!(all.len(), MAX_CONTROL_PORTS - 2);
        assert!(c.first_refusal() && !c.first_refusal());
        // Texts of every length come back whole.
        for n in [1, 7, 8, 9, 63, 64, 255] {
            let name = format!("/{}", "b".repeat(n));
            c.set_current(a, &name);
            assert_eq!(controls(&d)[0].ports.iter().find(|p| p.index == a).unwrap().current, name);
        }
        drop(c);
        assert!(controls(&d).is_empty());
        assert!(Control::create(&d, "").is_err());
        let _ = std::fs::remove_dir_all(&d);
    }

    // The page of a process that is gone is not listed, and only the sweep removes it.
    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn looking_removes_nothing_and_the_pages_of_the_dead_are_swept() {
        use std::os::unix::fs::FileExt;
        let d = dir("dead");
        let alive = Control::create(&d, "/alive").unwrap();
        let dead = Control::create(&d, "/dead").unwrap();
        let path = dead.path().to_path_buf();
        std::mem::forget(dead);
        // A pid above the kernel's limit: nobody's.
        let file = OpenOptions::new().write(true).open(&path).unwrap();
        file.write_all_at(&4_194_305u64.to_ne_bytes(), OFF_PID as u64).unwrap();
        let listed: Vec<String> = controls(&d).into_iter().map(|c| c.node).collect();
        assert_eq!(listed, ["/alive"]);
        assert!(path.exists(), "looking removed it");
        assert_eq!(remove_dead_controls(&d), 1);
        assert!(!path.exists() && alive.path().exists());
        assert_eq!(remove_dead_controls(&d), 0);
        assert_eq!(remove_dead_controls(&d.join("none")), 0);
        drop(alive);
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn a_request_is_answered_by_each_port_and_one_not_answered_in_time_is_withdrawn() {
        let d = dir("ask");
        let c = std::sync::Arc::new(Control::create(&d, "/n").unwrap());
        let a = c.add_port(PortKind::Input, "/a", "t/msg/T").unwrap();
        let b = c.add_port(PortKind::Output, "/b", "t/msg/T").unwrap();
        let path = c.path().to_path_buf();
        assert_eq!(c.asked(a), Asked::Nothing(0));
        // The ports answer from another thread, as a component using them would.
        let owner = c.clone();
        let worker = std::thread::spawn(move || {
            let mut seen = [0u64; 2];
            let start = Instant::now();
            while start.elapsed() < Duration::from_secs(5) {
                for (k, port) in [a, b].into_iter().enumerate() {
                    if owner.seq() == seen[k] {
                        continue;
                    }
                    match owner.asked(port) {
                        Asked::Later => {}
                        Asked::Nothing(seq) => seen[k] = seq,
                        Asked::Remap { seq, rule, target, wait } => {
                            seen[k] = seq;
                            assert_eq!(wait, if port == a { Some(Duration::from_millis(250)) } else { None });
                            owner.set_current(port, &target);
                            let code = if target == "/bad" { REMAP_TYPE } else { REMAP_OK };
                            assert!(owner.answer(seq, rule, code, &format!("now {target}")));
                        }
                    }
                }
                std::thread::sleep(Duration::from_millis(1));
            }
        });
        let rules = [
            ControlRule { port: a, target: "/a2".into(), wait: Some(Duration::from_millis(250)) },
            ControlRule { port: b, target: "/bad".into(), wait: None },
        ];
        let got = ask(&path, &rules, Duration::from_secs(3)).unwrap();
        assert_eq!(got, [Some((REMAP_OK, "now /a2".into())), Some((REMAP_TYPE, "now /bad".into()))]);
        worker.join().unwrap();
        // Nobody looking: no answer, and the request is withdrawn.
        let started = Instant::now();
        let got =
            ask(&path, &[ControlRule { port: a, target: "/late".into(), wait: None }], Duration::from_millis(200))
                .unwrap();
        assert!(started.elapsed() >= Duration::from_millis(200));
        assert_eq!(got, [None]);
        match c.asked(a) {
            Asked::Nothing(seq) => {
                // A late answer to the withdrawn request is refused: the port undoes it.
                assert!(!c.answer(seq - 2, 0, REMAP_OK, ""));
            }
            other => panic!("{other:?}"),
        }
        // Too much at once.
        let many: Vec<ControlRule> =
            (0..=MAX_CONTROL_RULES).map(|_| ControlRule { port: a, target: "/x".into(), wait: None }).collect();
        assert!(matches!(ask(&path, &many, Duration::from_millis(10)), Err(ControlError::TooMuch)));
        let long = ControlRule { port: a, target: format!("/{}", "x".repeat(MAX_CONTROL_TEXT)), wait: None };
        assert!(matches!(ask(&path, &[long], Duration::from_millis(10)), Err(ControlError::TooMuch)));
        // Not a page.
        std::fs::write(d.join("x.control"), b"nothing").unwrap();
        assert!(matches!(ask(&d.join("x.control"), &[], Duration::from_millis(10)), Err(ControlError::NotAControl)));
        assert!(matches!(ask(&d.join("none.control"), &[], Duration::from_millis(10)), Err(ControlError::Io(_))));
        drop(c);
        let _ = std::fs::remove_dir_all(&d);
    }

    // D-127: once every port answered, the next request comes at once; a port that was
    // still saying its answer must not take it for giving up (and undo what it did).
    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn an_answer_that_landed_is_kept_however_soon_the_next_request_comes() {
        let d = dir("soon");
        let c = std::sync::Arc::new(Control::create(&d, "/pair").unwrap());
        let ports = [
            c.add_port(PortKind::Input, "/a1", "t/msg/T").unwrap(),
            c.add_port(PortKind::Input, "/a2", "t/msg/T").unwrap(),
        ];
        let path = c.path().to_path_buf();
        let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let (owner, done) = (c.clone(), stop.clone());
        let worker = std::thread::spawn(move || {
            let (mut seen, mut lost) = ([0u64; 2], 0u32);
            while !done.load(SeqCst) {
                for (k, port) in ports.into_iter().enumerate() {
                    if owner.seq() == seen[k] {
                        continue;
                    }
                    if let Asked::Remap { seq, rule, .. } = owner.asked(port) {
                        seen[k] = seq;
                        lost += u32::from(!owner.answer(seq, rule, REMAP_OK, ""));
                    }
                }
                std::hint::spin_loop();
            }
            lost
        });
        // Threads that keep the processors busy: the port is taken off its processor at
        // any moment, as on a loaded machine (where the CI first saw it).
        let busy: Vec<_> = (0..2 * std::thread::available_parallelism().map_or(2, usize::from))
            .map(|_| {
                let done = stop.clone();
                std::thread::spawn(move || {
                    while !done.load(SeqCst) {
                        std::hint::spin_loop();
                    }
                })
            })
            .collect();
        for round in 0..2000 {
            let rules: Vec<ControlRule> =
                ports.iter().map(|&port| ControlRule { port, target: format!("/r{round}"), wait: None }).collect();
            let got = ask(&path, &rules, Duration::from_secs(5)).unwrap();
            assert!(got.iter().all(|a| matches!(a, Some((REMAP_OK, _)))), "{got:?}");
        }
        stop.store(true, SeqCst);
        busy.into_iter().for_each(|b| b.join().unwrap());
        assert_eq!(worker.join().unwrap(), 0, "answers that landed and were then told they were too late");
        drop(c);
        let _ = std::fs::remove_dir_all(&d);
    }

    // D-127: a rule answered and given up at the same moment has one fate, the same for both.
    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn an_answer_and_giving_up_agree_on_who_came_first() {
        let d = dir("fate");
        let c = std::sync::Arc::new(Control::create(&d, "/n").unwrap());
        let a = c.add_port(PortKind::Input, "/a", "t/msg/T").unwrap();
        let path = c.path().to_path_buf();
        for wait_us in [0u64, 50, 200, 1000, 3000] {
            let (owner, base) = (c.clone(), c.seq());
            let worker = std::thread::spawn(move || loop {
                match owner.asked(a) {
                    Asked::Remap { seq, rule, .. } => {
                        std::thread::sleep(Duration::from_micros(wait_us * 2));
                        return Some(owner.answer(seq, rule, REMAP_OK, "done"));
                    }
                    // Given up and replaced before it looked.
                    Asked::Nothing(seq) if seq >= base + 4 => return None,
                    _ => std::hint::spin_loop(),
                }
            });
            let got = ask(
                &path,
                &[ControlRule { port: a, target: "/x".into(), wait: None }],
                Duration::from_micros(wait_us + 1),
            )
            .unwrap();
            let kept = worker.join().unwrap();
            // The port keeps what it did exactly when whoever asked counts it.
            assert_eq!(kept.unwrap_or(false), got[0].is_some(), "{wait_us} us: {got:?} {kept:?}");
        }
        drop(c);
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn a_requester_that_died_holding_the_mailbox_does_not_block_it() {
        let d = dir("claim");
        let c = Control::create(&d, "/n").unwrap();
        // A holder whose process is gone (pid 0x7fffffff is never alive).
        c.page.w64(OFF_CLAIM).store((0x7fff_ffffu64 << 32) | 1, SeqCst);
        let got = ask(c.path(), &[], Duration::from_secs(1)).unwrap();
        assert!(got.is_empty());
        assert_eq!(c.page.w64(OFF_CLAIM).load(SeqCst), 0);
        drop(c);
        let _ = std::fs::remove_dir_all(&d);
    }
}
