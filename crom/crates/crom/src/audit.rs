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

//! Who did what (Aud-36, D-140): every request that changes a running system (rewiring,
//! transitions, parameters, modes, restarts, the clock, faults, the black box, the seal)
//! leaves an entry where it is asked and where it is made, accepted or refused, with who
//! asked: the process and its machine, and, if it says it, on behalf of whom (`CROM_ACTOR`
//! or [`set_actor`]: what CROM Web or an MCP put). Always on, in a ring of fixed size in the
//! memory of the domain (the kind of ring of the black box): it never grows, and writing is
//! never in the path of the data. `crom audit` reads it.

use crom_core::domain::Domain;
use std::sync::Mutex;

/// The room of the ring of a domain: some thousands of entries.
pub const RING_BYTES: usize = 256 * 1024;

/// The variable that says on behalf of whom a program acts (`crom-web:alice`).
pub const ACTOR: &str = "CROM_ACTOR";

// What the program said with set_actor, over the variable.
static ACTOR_SET: Mutex<Option<String>> = Mutex::new(None);

// The fields of a record, apart: a character no name or text of CROM has.
const SEPARATOR: char = '\u{1f}';

/// Says on behalf of whom this program acts from now on (`crom-web:alice`); empty: nobody
/// but itself. Over `CROM_ACTOR`.
pub fn set_actor(who: &str) {
    *ACTOR_SET.lock().unwrap_or_else(|e| e.into_inner()) = Some(who.trim().to_string());
}

/// On behalf of whom this program acts: what [`set_actor`] said, or `CROM_ACTOR`.
pub fn actor() -> Option<String> {
    let set = ACTOR_SET.lock().unwrap_or_else(|e| e.into_inner()).clone();
    set.or_else(|| std::env::var(ACTOR).ok()).map(|a| a.trim().to_string()).filter(|a| !a.is_empty())
}

/// Who a command line acts for: its actor (`crom-manager:alice`), or `user@machine`.
pub fn operator() -> String {
    actor().unwrap_or_else(crom_core::host::operator)
}

/// A process of this machine as the audit names it: `crom (pid 4211) on robot`.
pub fn process(pid: u32) -> String {
    let program = std::fs::read_to_string(format!("/proc/{pid}/comm")).map(|c| c.trim().to_string());
    let host = crom_core::host::machine_label(None);
    match program {
        Ok(p) if !p.is_empty() => format!("{p} (pid {pid}) on {host}"),
        _ => format!("pid {pid} on {host}"),
    }
}

/// This process, as [`process`] names it.
pub fn this_process() -> String {
    process(std::process::id())
}

/// One entry: when, what, on what, how it went, who and on behalf of whom.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Entry {
    /// When, on the wall, in nanoseconds since 1970.
    pub wall_ns: i64,
    /// When, on the clock of the domain.
    pub domain_ns: i64,
    /// The process that wrote it.
    pub pid: u32,
    /// The operation: `remap`, `transition`, `parameter`, `mode`, `restart`, `clock`,
    /// `fault`, `blackbox`, `seal`.
    pub op: String,
    /// What it acts on: a component, a machine, a parameter.
    pub target: String,
    /// What was asked, in short.
    pub detail: String,
    /// `asked`, `made`, or `refused: <why>`.
    pub result: String,
    /// Who asked: a process and its machine, or a machine.
    pub by: String,
    /// On behalf of whom, if it was said.
    pub actor: Option<String>,
}

fn clean(text: &str) -> String {
    text.replace([SEPARATOR, '\n'], " ")
}

/// Writes an entry in the ring of `domain`: `op` on `target` (`detail`), with its `result`,
/// asked by `by`, on behalf of this program's actor. Never fails what it audits: a ring
/// that cannot be written is said nowhere (the operation itself said what it did), and a
/// domain that is not there is not made for it (D-142).
pub fn note(domain: &Domain, op: &str, target: &str, detail: &str, result: &str, by: &str) {
    note_for(domain, op, target, detail, result, by, actor().as_deref());
}

/// [`note`] with the actor given: what a request from elsewhere carried.
pub fn note_for(domain: &Domain, op: &str, target: &str, detail: &str, result: &str, by: &str, actor: Option<&str>) {
    let Ok(ring) = crom_shm::blackbox::BoxRing::open_named(domain.shm_dir(), crom_shm::names::AUDIT, RING_BYTES) else {
        return;
    };
    let text = [op, target, detail, result, by, actor.unwrap_or("")].map(clean).join(&SEPARATOR.to_string());
    let head = crom_shm::boxring::Head {
        kind: 1,
        level: 0,
        pid: std::process::id(),
        mono_ns: crom_shm::monotonic_now_ns(),
        wall_ns: crom_shm::system_now_ns(),
        domain_ns: crate::Clock::of(domain).map_or_else(|_| crom_shm::system_now_ns(), |c| c.now().nanoseconds()),
    };
    // Counted as important: the daemon that keeps the record on disk sleeps on it.
    ring.append(&head, text.as_bytes(), true);
    ring.alarm();
}

/// Where the daemon keeps the record of `domain` on disk: `$XDG_STATE_HOME/crom/audit/<domain>`
/// for a domain in its default directory; one in a directory of its own (`CROM_SHM_DIR`, as
/// tests do) keeps it in that directory, and it goes with it.
pub fn dir(domain: &Domain) -> std::path::PathBuf {
    if !domain.in_default_dir() {
        return domain.audit_kept();
    }
    let state = std::env::var_os("XDG_STATE_HOME")
        .map(std::path::PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| std::path::PathBuf::from(h).join(".local/state")))
        .unwrap_or_else(|| std::path::PathBuf::from("/tmp"));
    state.join("crom/audit").join(domain.id().to_string())
}

/// Entries as text, one per line, to carry them between machines (D-140).
pub fn to_text(entries: &[Entry]) -> String {
    use crom_core::record::escape;
    let mut out = String::new();
    for e in entries {
        let fields = [
            e.wall_ns.to_string(),
            e.domain_ns.to_string(),
            e.pid.to_string(),
            escape(&e.op),
            escape(&e.target),
            escape(&e.detail),
            escape(&e.result),
            escape(&e.by),
            e.actor.as_deref().map_or_else(String::new, escape),
        ];
        out.push_str(&fields.join("\t"));
        out.push('\n');
    }
    out
}

/// What [`to_text`] wrote; a line that does not read is left out.
pub fn from_text(text: &str) -> Vec<Entry> {
    use crom_core::record::unescape;
    text.lines()
        .filter_map(|line| {
            let f: Vec<&str> = line.split('\t').collect();
            let [wall, domain, pid, op, target, detail, result, by, actor] = f.as_slice() else { return None };
            Some(Entry {
                wall_ns: wall.parse().ok()?,
                domain_ns: domain.parse().ok()?,
                pid: pid.parse().ok()?,
                op: unescape(op).ok()?,
                target: unescape(target).ok()?,
                detail: unescape(detail).ok()?,
                result: unescape(result).ok()?,
                by: unescape(by).ok()?,
                actor: Some(unescape(actor).ok()?).filter(|a| !a.is_empty()),
            })
        })
        .collect()
}

/// The result of an operation, as an entry says it.
pub fn result_of<T, E: std::fmt::Display>(result: &Result<T, E>) -> String {
    match result {
        Ok(_) => "made".to_string(),
        Err(e) => format!("refused: {e}"),
    }
}

// An entry from a record of the ring or of the disk; `None` for one that is not an entry.
fn entry_of(record: &crom_shm::boxring::Record) -> Option<Entry> {
    let text = String::from_utf8_lossy(&record.bytes).into_owned();
    let f: Vec<&str> = text.split(SEPARATOR).collect();
    let [op, target, detail, result, by, actor] = f.as_slice() else { return None };
    Some(Entry {
        wall_ns: record.wall_ns,
        domain_ns: record.domain_ns,
        pid: record.pid,
        op: op.to_string(),
        target: target.to_string(),
        detail: detail.to_string(),
        result: result.to_string(),
        by: by.to_string(),
        actor: Some(actor.to_string()).filter(|a| !a.is_empty()),
    })
}

/// Every entry of `domain`, oldest first: what its daemon kept on disk, then what the ring
/// holds that is not on disk yet. Reading never makes the ring.
pub fn entries(domain: &Domain) -> Vec<Entry> {
    use crom_shm::boxring::Read;
    let mut out: Vec<Entry> = crate::blackbox::disk::read_all(&dir(domain)).iter().filter_map(entry_of).collect();
    let base = domain.shm_dir();
    if !crom_shm::blackbox::BoxRing::exists_named(base, crom_shm::names::AUDIT) {
        return out;
    }
    let Ok(ring) = crom_shm::blackbox::BoxRing::open_named(base, crom_shm::names::AUDIT, RING_BYTES) else {
        return out;
    };
    // From what is not on disk yet, or the oldest a ring that came round still holds.
    let end = ring.cursor();
    let oldest = end.saturating_sub(ring.capacity());
    let mut at = ring.archived().min(end).max(oldest);
    if at > ring.archived() {
        at = ring.resync(at).unwrap_or(end);
    }
    while at < end {
        match ring.read(at) {
            Read::Good(record, next) => {
                out.extend(entry_of(&record));
                at = next;
            }
            Read::NotYet => break,
            Read::Bad => match ring.resync(at + 1) {
                Some(next) => at = next,
                None => break,
            },
        }
    }
    out
}
