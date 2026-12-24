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

//! What other components and topics are doing, seen from a program (D-123): what `crom ps`
//! and `crom top` read, given to every language through the C interface. Nothing new is
//! measured: the status pages of the cycles and the slots of the topics, read without
//! taking part in them. Outside a step (it reads files).

use crate::manage::{Board, Refused};
use crate::State;
use crom_core::domain::Domain;
use crom_shm::{CycleStatus, SlotInfo};
use std::time::Duration;

/// A component as its pages say it.
#[derive(Debug, Clone, PartialEq)]
pub struct ComponentView {
    /// Its full name.
    pub node: String,
    /// Where it is in its life cycle; `None` if it says nothing (not managed).
    pub state: Option<State>,
    /// Why a reaction took it out of work, or that its step is stuck.
    pub cause: String,
    /// Its step is stuck, and had run this long when it was said.
    pub stuck: Option<Duration>,
    /// The process it runs in.
    pub pid: u32,
    /// Its cycles: the main one and those of its activities (`/base:control`).
    pub cycles: Vec<CycleView>,
}

/// One of its cycles.
#[derive(Debug, Clone, PartialEq)]
pub struct CycleView {
    /// The name of its page: the component, or `component:activity`.
    pub name: String,
    /// What it is doing: rate, steps, held, late, the longest step, guarded waits (D-98).
    pub status: CycleStatus,
    /// Its role (`chain rt`, an activity), if it says one.
    pub role: String,
}

/// The live component `node` of this machine, now.
pub fn component(domain: &Domain, node: &str) -> Result<ComponentView, Refused> {
    let board = Board::take(domain).map_err(|e| Refused::NoAnswer(node.to_string(), e))?;
    let look = board.look(node)?;
    let own = |name: &str| name == node || name.strip_prefix(node).is_some_and(|rest| rest.starts_with(':'));
    let cycles = board
        .pages()
        .filter(|info| own(&info.name))
        .map(|info| CycleView { name: info.name.clone(), status: info.status, role: info.role.clone() })
        .collect();
    Ok(ComponentView {
        node: node.to_string(),
        state: look.state,
        cause: look.cause,
        stuck: look.stuck,
        pid: look.pid,
        cycles,
    })
}

/// A topic as its slots say it on this machine.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct TopicView {
    /// Its live writers on this machine (the daemon, for what comes from outside, apart).
    pub writers: usize,
    /// Publications per second since the look before; `None` at the first look.
    pub hz: Option<f64>,
    /// How long ago its newest message was published, if one was.
    pub age: Option<Duration>,
    /// The size of its newest message, in bytes.
    pub size: Option<usize>,
    /// Shared memory it takes, in bytes.
    pub memory: usize,
    /// How many messages its slowest live reader is behind.
    pub lag: Option<u64>,
}

/// What the slots of one topic say: now, at `now_ns`, and the look before, if any (its
/// slots and when). The one measure of a topic: `crom top` and [`TopicWatch`] both.
pub fn measure(now: &[(&str, &SlotInfo)], now_ns: u64, before: Option<(&[(&str, &SlotInfo)], u64)>) -> TopicView {
    // A sample whose figures could not be read (a writer in a tight loop) has no time or size.
    let newest = now.iter().filter(|(_, s)| s.seq > 0 && s.write_time != 0).max_by_key(|(_, s)| s.write_time);
    let hz = before.and_then(|(earlier, then)| {
        let seconds = now_ns.saturating_sub(then) as f64 / 1e9;
        if seconds <= 0.0 || now.is_empty() {
            return None;
        }
        // A slot that was not there starts from zero; one that restarted counts from now.
        let published: u64 = now
            .iter()
            .map(|(w, s)| s.seq.saturating_sub(earlier.iter().find(|(x, _)| x == w).map_or(0, |(_, e)| e.seq)))
            .sum();
        Some(published as f64 / seconds)
    });
    TopicView {
        writers: now.iter().filter(|(w, s)| !crom_core::endpoint::is_gateway(w) && s.writer_alive).count(),
        hz,
        age: newest.map(|(_, s)| Duration::from_nanos(now_ns.saturating_sub(s.write_time))),
        size: newest.map(|(_, s)| s.len),
        memory: now.iter().map(|(_, s)| s.segment_bytes).sum(),
        lag: now
            .iter()
            .flat_map(|(_, s)| s.readers.iter().filter(|r| r.alive).map(move |r| s.seq.saturating_sub(r.read_seq)))
            .max(),
    }
}

/// A topic looked at again and again without subscribing (D-123): its rate is what was
/// published between two looks.
#[derive(Debug)]
pub struct TopicWatch {
    domain: Domain,
    topic: String,
    before: Option<(Vec<(String, SlotInfo)>, u64)>,
}

impl TopicWatch {
    /// For `topic` (its full name) of `domain`.
    pub fn new(domain: &Domain, topic: &str) -> Result<TopicWatch, crate::Error> {
        crom_core::names::validate_fqn(topic)
            .map_err(|_| crate::Error::Argument(format!("'{topic}' is not the full name of a topic")))?;
        Ok(TopicWatch { domain: domain.clone(), topic: topic.to_string(), before: None })
    }

    /// The topic now; its rate since the look before.
    pub fn look(&mut self) -> TopicView {
        let base = self.domain.shm_dir();
        let mut slots = Vec::new();
        for writer in crom_shm::writers(base, &self.topic).unwrap_or_default() {
            let Ok(name) = crom_shm::slot_name(&self.topic, &writer) else { continue };
            // A slot may go away while we look: it is simply not there any more.
            if let Ok(info) = crom_shm::inspect(base, &name) {
                slots.push((writer, info));
            }
        }
        let now_ns = crom_shm::monotonic_now_ns();
        let view = {
            let now: Vec<(&str, &SlotInfo)> = slots.iter().map(|(w, s)| (w.as_str(), s)).collect();
            let earlier: Option<(Vec<(&str, &SlotInfo)>, u64)> =
                self.before.as_ref().map(|(b, t)| (b.iter().map(|(w, s)| (w.as_str(), s)).collect(), *t));
            measure(&now, now_ns, earlier.as_ref().map(|(b, t)| (b.as_slice(), *t)))
        };
        self.before = Some((slots, now_ns));
        view
    }
}
