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

//! What one machine has at one instant (D-95): its components and their endpoints, the
//! shared memory of their topics, what their cycles are doing, and which of their
//! processes are alive. The tools take the one of this machine from shared memory, and
//! ask the daemon of another for its own, as text, only when a command looks (§18.0b).

use crom_core::domain::Domain;
use crom_core::endpoint::scan;
use crom_shm::TYPE_HASH_LEN;
use std::collections::BTreeSet;

// What a picture is made of, with names of its own: whoever gets one can name every part of
// it (D-125: a tool outside CROM reads it as `crom ps` does).
pub use crom_core::endpoint::{Direction, EndpointRecord};
pub use crom_idl::TypeHash;
pub use crom_shm::{CycleStatus, ReaderInfo, SlotInfo, StatusInfo, CYCLE_HELD, CYCLE_RUNNING, CYCLE_STOPPED};

/// One shared memory slot: what one writer of a topic holds.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PictureSlot {
    /// Topic it belongs to.
    pub topic: String,
    /// Id of its writer among those of the topic.
    pub writer: String,
    /// Its state.
    pub info: SlotInfo,
}

/// One machine at one instant.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Picture {
    /// The machine.
    pub host: String,
    /// When it was taken, on the monotonic clock of that machine (the clock of its slots).
    pub mono_ns: u64,
    /// Endpoints of its components on topics.
    pub records: Vec<EndpointRecord>,
    /// Their servers and clients of services.
    pub services: Vec<EndpointRecord>,
    /// The hidden topics services travel on.
    pub internal: Vec<EndpointRecord>,
    /// The shared memory of its topics.
    pub slots: Vec<PictureSlot>,
    /// The shared memory of the hidden topics of its services.
    pub service_slots: Vec<PictureSlot>,
    /// What the cycles of its live components are doing.
    pub cycles: Vec<StatusInfo>,
    /// Which processes named in it are alive there.
    pub alive: BTreeSet<u32>,
}

impl Picture {
    /// The one of this machine, now.
    pub fn take(domain: &Domain, host: &str) -> Result<Picture, String> {
        let dir = domain.endpoints_dir();
        let found = scan(&dir).map_err(|e| format!("cannot read {}: {e}", dir.display()))?;
        // The hidden topics a service is made of are not shown as topics.
        let (internal, found): (Vec<EndpointRecord>, Vec<EndpointRecord>) =
            found.into_iter().filter_map(|(_, r)| r.ok()).partition(|r| crom_core::endpoint::is_internal(&r.topic));
        let (records, services): (Vec<EndpointRecord>, Vec<EndpointRecord>) =
            found.into_iter().partition(|r| matches!(r.direction, Direction::Publisher | Direction::Subscription));
        let base = domain.shm_dir();
        // The directory is read once for all the topics (a Pi has hundreds of slots).
        let slots_of = |topics: BTreeSet<&str>| {
            let mut slots = Vec::new();
            for (topic, writers) in crom_shm::writers_of(base, topics).unwrap_or_default() {
                let topic = topic.as_str();
                for writer in writers {
                    let Ok(name) = crom_shm::slot_name(topic, &writer) else { continue };
                    // A slot may go away while we look: it is simply not there any more.
                    if let Ok(info) = crom_shm::inspect(base, &name) {
                        slots.push(PictureSlot { topic: topic.to_string(), writer, info });
                    }
                }
            }
            slots
        };
        let slots = slots_of(records.iter().map(|r| r.topic.as_str()).collect());
        let service_slots = slots_of(internal.iter().map(|r| r.topic.as_str()).collect());
        // Of processes that are gone only the endpoints are shown, as dead; their cycles are not.
        let cycles: Vec<StatusInfo> = crom_shm::scan_status(&domain.status_dir())
            .unwrap_or_default()
            .into_iter()
            .map(|(_, info)| info)
            .filter(|info| info.alive)
            .collect();
        let mut pids: BTreeSet<u32> = records.iter().chain(&services).chain(&internal).map(|r| r.pid).collect();
        for s in slots.iter().chain(&service_slots) {
            pids.insert(s.info.writer_pid);
            pids.extend(s.info.readers.iter().map(|r| r.pid));
        }
        pids.extend(cycles.iter().map(|c| c.pid));
        let alive = pids.into_iter().filter(|p| crom_shm::pid_runs(*p)).collect();
        Ok(Picture {
            host: host.to_string(),
            mono_ns: crom_shm::monotonic_now_ns(),
            records,
            services,
            internal,
            slots,
            service_slots,
            cycles,
            alive,
        })
    }

    /// Whether a process named in it is alive on its machine.
    pub fn is_alive(&self, pid: u32) -> bool {
        self.alive.contains(&pid)
    }

    /// As text, one line per thing, fields apart by tabs.
    pub fn encode(&self) -> String {
        let mut out = format!("picture\t{}\t{}\n", esc(&self.host), self.mono_ns);
        let alive: Vec<String> = self.alive.iter().map(u32::to_string).collect();
        out.push_str(&format!("alive\t{}\n", alive.join(",")));
        for (kind, list) in [("record", &self.records), ("service", &self.services), ("internal", &self.internal)] {
            for r in list {
                out.push_str(&format!("{kind}\t{}\n", esc(&r.to_text())));
            }
        }
        for (kind, list) in [("slot", &self.slots), ("service_slot", &self.service_slots)] {
            for s in list {
                let i = &s.info;
                let readers: Vec<String> = i
                    .readers
                    .iter()
                    .map(|r| {
                        let pinned = r.pinned.map_or("-".to_string(), |p| p.to_string());
                        let (alive, waiting) = (u8::from(r.alive), u8::from(r.waiting));
                        format!("{}:{alive}:{pinned}:{waiting}:{}:{}:{}", r.pid, r.read_seq, r.rejected, r.retries)
                    })
                    .collect();
                out.push_str(&format!(
                    "{kind}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\n",
                    esc(&s.topic),
                    esc(&s.writer),
                    hex(&i.type_hash),
                    i.capacity,
                    i.n_buffers,
                    i.max_readers,
                    i.writer_pid,
                    u8::from(i.writer_alive),
                    i.seq,
                    i.stamp,
                    i.write_time,
                    i.len,
                    i.segment_bytes,
                    readers.join(",")
                ));
            }
        }
        for c in &self.cycles {
            let s = &c.status;
            out.push_str(&format!(
                "cycle\t{}\t{}\t{}\t{}\t{}\t{} {} {} {} {} {} {} {} {} {} {} {} {} {} {} {} {} {} {} {}\n",
                esc(&c.name),
                c.pid,
                u8::from(c.alive),
                esc(&c.role),
                esc(&c.cause),
                s.period_ns,
                s.deadline_ns,
                s.cycle,
                s.steps,
                s.held,
                s.deadline_misses,
                s.skipped,
                s.last_step_ns,
                s.max_step_ns,
                s.last_late_ns,
                s.max_late_ns,
                s.updated_mono_ns,
                s.state,
                s.rt_priority,
                s.lifecycle,
                s.lock_waits,
                s.lock_max_wait_ns,
                s.lock_max_hold_ns,
                s.allocations,
                s.watched
            ));
        }
        out
    }

    /// The pictures of several machines, one after another; one that does not read is left
    /// out (a machine that answers wrong does not hide the others).
    pub fn decode_all(text: &str) -> Vec<Picture> {
        let mut out = Vec::new();
        let mut current = String::new();
        for line in text.lines() {
            if line.starts_with("picture\t") && !current.is_empty() {
                out.extend(Picture::decode(&current).ok());
                current.clear();
            }
            current.push_str(line);
            current.push('\n');
        }
        if !current.is_empty() {
            out.extend(Picture::decode(&current).ok());
        }
        out
    }

    /// Reads what [`Picture::encode`] wrote; what does not read is an error, with its line.
    pub fn decode(text: &str) -> Result<Picture, String> {
        let mut lines = text.lines();
        let head = lines.next().ok_or("an empty picture")?;
        let head: Vec<&str> = head.split('\t').collect();
        let (host, mono_ns) = match head.as_slice() {
            ["picture", host, mono] => (unesc(host), num(mono)?),
            _ => return Err("not a picture".into()),
        };
        let mut p = Picture {
            host,
            mono_ns,
            records: Vec::new(),
            services: Vec::new(),
            internal: Vec::new(),
            slots: Vec::new(),
            service_slots: Vec::new(),
            cycles: Vec::new(),
            alive: BTreeSet::new(),
        };
        for (n, line) in lines.enumerate() {
            let bad = |why: String| format!("line {}: {why}", n + 2);
            let f: Vec<&str> = line.split('\t').collect();
            match f.as_slice() {
                ["alive", list] => {
                    for pid in list.split(',').filter(|s| !s.is_empty()) {
                        p.alive.insert(num(pid).map_err(bad)?);
                    }
                }
                [kind @ ("record" | "service" | "internal"), text] => {
                    let r = EndpointRecord::parse(&unesc(text)).map_err(|e| bad(format!("{e:?}")))?;
                    match *kind {
                        "record" => p.records.push(r),
                        "service" => p.services.push(r),
                        _ => p.internal.push(r),
                    }
                }
                [kind @ ("slot" | "service_slot"), topic, writer, hash, rest @ ..] if rest.len() == 11 => {
                    let mut readers = Vec::new();
                    for r in rest[10].split(',').filter(|s| !s.is_empty()) {
                        let g: Vec<&str> = r.split(':').collect();
                        // The count of refused samples came with D-110, the retries with Aud-1: a
                        // picture from before has none.
                        let (pid, alive, pinned, waiting, read_seq, rejected, retries) = match g.as_slice() {
                            [p, a, n, w, s] => (p, a, n, w, s, &"0", &"0"),
                            [p, a, n, w, s, x] => (p, a, n, w, s, x, &"0"),
                            // Fields of later versions are left for them.
                            [p, a, n, w, s, x, t, ..] => (p, a, n, w, s, x, t),
                            _ => return Err(bad(format!("a reader '{r}'"))),
                        };
                        readers.push(ReaderInfo {
                            pid: num(pid).map_err(bad)?,
                            alive: *alive == "1",
                            pinned: if *pinned == "-" { None } else { Some(num(pinned).map_err(bad)?) },
                            waiting: *waiting == "1",
                            read_seq: num(read_seq).map_err(bad)?,
                            rejected: num(rejected).map_err(bad)?,
                            retries: num(retries).map_err(bad)?,
                        });
                    }
                    let info = SlotInfo {
                        type_hash: unhex(hash).ok_or_else(|| bad(format!("a type hash '{hash}'")))?,
                        capacity: num(rest[0]).map_err(bad)?,
                        n_buffers: num(rest[1]).map_err(bad)?,
                        max_readers: num(rest[2]).map_err(bad)?,
                        writer_pid: num(rest[3]).map_err(bad)?,
                        writer_alive: rest[4] == "1",
                        seq: num(rest[5]).map_err(bad)?,
                        stamp: num(rest[6]).map_err(bad)?,
                        write_time: num(rest[7]).map_err(bad)?,
                        len: num(rest[8]).map_err(bad)?,
                        segment_bytes: num(rest[9]).map_err(bad)?,
                        readers,
                    };
                    let slot = PictureSlot { topic: unesc(topic), writer: unesc(writer), info };
                    if *kind == "slot" {
                        p.slots.push(slot)
                    } else {
                        p.service_slots.push(slot)
                    }
                }
                ["cycle", name, pid, alive, role, cause, numbers] => {
                    let v: Vec<u64> = numbers.split(' ').map(num).collect::<Result<_, _>>().map_err(bad)?;
                    // 15 from a machine of before the guarded states (D-98), without their
                    // words; 18 from one of before the watched allocations (Aud-4); more
                    // from a newer one, which only adds: the rest is left.
                    if v.len() < 15 {
                        return Err(bad(format!("{} numbers of a cycle, at least 15", v.len())));
                    }
                    let (words, locks) = (&v[..15], [0, 1, 2, 3, 4].map(|i| v.get(15 + i).copied().unwrap_or(0)));
                    let [period_ns, deadline_ns, cycle, steps, held, deadline_misses, skipped, last_step_ns, max_step_ns, last_late_ns, max_late_ns, updated_mono_ns, state, rt_priority, lifecycle] =
                        words
                    else {
                        return Err(bad("15 words of a cycle".to_string()));
                    };
                    p.cycles.push(StatusInfo {
                        // Said in its cause, for people: the word itself stays on its machine.
                        stuck: None,
                        name: unesc(name),
                        pid: num(pid).map_err(bad)?,
                        alive: *alive == "1",
                        status: CycleStatus {
                            period_ns: *period_ns,
                            deadline_ns: *deadline_ns,
                            cycle: *cycle,
                            steps: *steps,
                            held: *held,
                            deadline_misses: *deadline_misses,
                            skipped: *skipped,
                            last_step_ns: *last_step_ns,
                            max_step_ns: *max_step_ns,
                            last_late_ns: *last_late_ns,
                            max_late_ns: *max_late_ns,
                            updated_mono_ns: *updated_mono_ns,
                            state: *state,
                            rt_priority: *rt_priority,
                            lifecycle: *lifecycle,
                            lock_waits: locks[0],
                            lock_max_wait_ns: locks[1],
                            lock_max_hold_ns: locks[2],
                            allocations: locks[3],
                            watched: locks[4],
                            // Where they run on their machine is of no use here.
                            cpu: 0,
                        },
                        cause: unesc(cause),
                        role: unesc(role),
                    });
                }
                [""] => {}
                _ => return Err(bad(format!("what is '{}'?", f.first().unwrap_or(&"")))),
            }
        }
        Ok(p)
    }
}

fn num<T: std::str::FromStr>(text: &str) -> Result<T, String> {
    text.parse().map_err(|_| format!("'{text}' is not a number"))
}

// A field as every text of CROM writes it (D-118: one escape, crom_core::record).
fn esc(text: &str) -> String {
    crom_core::record::escape(text)
}

// What arrives from another machine is read whole; an escape it does not know is kept as it
// came rather than refusing the picture.
fn unesc(text: &str) -> String {
    crom_core::record::unescape(text).unwrap_or_else(|_| text.to_string())
}

fn hex(bytes: &[u8]) -> String {
    crom_idl::sha256::to_hex(bytes)
}

fn unhex(text: &str) -> Option<[u8; TYPE_HASH_LEN]> {
    if text.len() != TYPE_HASH_LEN * 2 {
        return None;
    }
    let mut out = [0u8; TYPE_HASH_LEN];
    for (i, byte) in out.iter_mut().enumerate() {
        *byte = u8::from_str_radix(text.get(i * 2..i * 2 + 2)?, 16).ok()?;
    }
    Some(out)
}
