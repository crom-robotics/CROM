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

//! What the triggers by data of a sequence watch (D-156): the slots of their topics, through
//! a watcher each (`crom_shm::Watcher`: woken by the writer, it reads nothing), followed as
//! writers come and go; what each listening stage had of each slot; and the wait of the
//! sequence between its cycles, which data ends.

use crate::directory::{Directory, Look};
use crate::Trigger;
use crom_shm::Watcher;
use std::sync::Arc;
use std::time::{Duration, Instant};

// One watched slot: of which trigger and topic, and its name.
/// The most shared triggers a sequence sleeps on: more are looked at each time it wakes.
const MOST_BELLS: usize = 16;

#[derive(Debug)]
struct Slot {
    trigger: usize,
    topic: usize,
    name: String,
}

/// The triggers by data of one sequence, and what each of its stages had of their slots.
#[derive(Debug)]
pub(crate) struct DataWatch {
    dir: Arc<Directory>,
    base: std::path::PathBuf,
    triggers: Vec<Trigger>,
    // The topics of each, resolved to full names.
    topics: Vec<Vec<String>>,
    // The stages that listen, by their place in the sequence, with the triggers they listen
    // to (places in `triggers`).
    listeners: Vec<(usize, Vec<usize>)>,
    // Aligned: what is watched, its watcher, and the newest sample of each when the cycle in
    // progress began.
    slots: Vec<Slot>,
    watchers: Vec<Watcher>,
    now: Vec<u64>,
    // What the sequence had seen when its last cycle began: new data since then wakes it.
    seen: Vec<u64>,
    // What each listening stage (as in `listeners`) had of each slot when it last ran.
    had: Vec<Vec<u64>>,
    // The counter of the domain when the slots were last followed; None: to follow again.
    followed: Option<u32>,
    // Slots that could not be watched (no place among their readers): said once each.
    refused: Vec<String>,
    // The shared triggers its stages listen to (D-161), and how often each had been rung
    // when it was last looked at.
    bells: Vec<(Trigger, u32)>,
}

impl DataWatch {
    /// For the triggers by data among `triggers`, their topics resolved in `topics` (in the
    /// same order), listened to by the stages of `listeners` (their place in the sequence,
    /// and the triggers they listen to); `None` if there are none.
    pub(crate) fn new(
        domain: &crom_core::domain::Domain,
        triggers: &[Trigger],
        topics: &[Vec<String>],
        listeners: Vec<(usize, Vec<Trigger>)>,
        bells: Vec<Trigger>,
    ) -> Result<Option<DataWatch>, crate::Error> {
        let data: Vec<Trigger> = triggers.iter().filter(|t| t.is_data()).cloned().collect();
        if data.is_empty() && bells.is_empty() {
            return Ok(None);
        }
        let listeners: Vec<(usize, Vec<usize>)> = listeners
            .into_iter()
            .map(|(stage, on)| {
                let places = on.iter().filter_map(|t| data.iter().position(|d| d.same(t))).collect::<Vec<_>>();
                (stage, places)
            })
            .filter(|(_, places)| !places.is_empty())
            .collect();
        let dir = Directory::of(domain.shm_dir()).map_err(crate::Error::Shm)?;
        let had = vec![Vec::new(); listeners.len()];
        Ok(Some(DataWatch {
            dir,
            base: domain.shm_dir().to_path_buf(),
            triggers: data,
            topics: topics.to_vec(),
            listeners,
            slots: Vec::new(),
            watchers: Vec::new(),
            now: Vec::new(),
            seen: Vec::new(),
            had,
            followed: None,
            refused: Vec::new(),
            bells: bells
                .into_iter()
                .map(|t| {
                    let rung = t.rung();
                    (t, rung)
                })
                .collect(),
        }))
    }

    /// Follows the writers of the topics again if the directory of the domain changed (or if
    /// what it said was not all known): only between cycles. A slot a stage had not seen yet
    /// has all its data new for it.
    pub(crate) fn follow(&mut self) {
        let epoch = self.dir.epoch().value();
        if self.followed == Some(epoch) {
            return;
        }
        let mut complete = true;
        let mut wanted: Vec<(usize, usize, String)> = Vec::new();
        for (t, topics) in self.topics.iter().enumerate() {
            for (i, topic) in topics.iter().enumerate() {
                let Ok(key) = crom_shm::topic_key(topic) else { continue };
                match self.dir.writers(&key, Look::Idle) {
                    Ok(Some(present)) => {
                        for writer in present.writers.iter().flat_map(|w| w.iter()) {
                            if let Ok(name) = crom_shm::slot_name(topic, writer) {
                                wanted.push((t, i, name));
                            }
                        }
                    }
                    Ok(None) | Err(_) => complete = false,
                }
            }
        }
        let mut slots = Vec::with_capacity(wanted.len());
        let mut watchers = Vec::with_capacity(wanted.len());
        let mut now = Vec::with_capacity(wanted.len());
        let mut seen = Vec::with_capacity(wanted.len());
        let mut had: Vec<Vec<u64>> = vec![Vec::with_capacity(wanted.len()); self.listeners.len()];
        let mut old: Vec<Option<Watcher>> = std::mem::take(&mut self.watchers).into_iter().map(Some).collect();
        for (trigger, topic, name) in wanted {
            // A slot already watched keeps its watcher and what each stage had of it.
            let kept = self.slots.iter().position(|s| s.name == name && s.trigger == trigger);
            let watcher = match kept.and_then(|k| old.get_mut(k).and_then(Option::take)) {
                Some(w) if !w.closed() => Some((w, kept)),
                _ => match Watcher::open(&self.base, &name) {
                    Ok(w) => Some((w, None)),
                    Err(e) => {
                        if !self.refused.contains(&name) {
                            let stamp = std::time::SystemTime::now()
                                .duration_since(std::time::UNIX_EPOCH)
                                .map_or(0, |d| i64::try_from(d.as_nanos()).unwrap_or(i64::MAX));
                            let text = format!("cannot watch {name}: {e}; its data is seen at the cycles of the chain");
                            let by = self.triggers[trigger].name();
                            eprintln!("{}", crate::log::console_line(crate::log::Level::Warn, stamp, by, &text));
                            self.refused.push(name.clone());
                        }
                        None
                    }
                },
            };
            let Some((watcher, kept)) = watcher else { continue };
            now.push(watcher.latest());
            seen.push(kept.and_then(|k| self.seen.get(k).copied()).unwrap_or(0));
            for (h, list) in had.iter_mut().enumerate() {
                list.push(kept.and_then(|k| self.had[h].get(k).copied()).unwrap_or(0));
            }
            slots.push(Slot { trigger, topic, name });
            watchers.push(watcher);
        }
        self.slots = slots;
        self.watchers = watchers;
        self.now = now;
        self.seen = seen;
        self.had = had;
        self.followed = complete.then_some(epoch);
    }

    /// The topics of `trigger` are these now (its stage's ports moved, D-161): it looks for
    /// their writers again.
    pub(crate) fn retopic(&mut self, trigger: &Trigger, topics: Vec<String>) {
        if let Some(at) = self.triggers.iter().position(|t| t.same(trigger)) {
            self.topics[at] = topics;
            self.followed = None;
        }
    }

    /// A cycle of the sequence begins: what each slot has now is what its stages are told of.
    pub(crate) fn begin_cycle(&mut self) {
        for (now, watcher) in self.now.iter_mut().zip(&self.watchers) {
            *now = watcher.latest();
        }
        self.seen.copy_from_slice(&self.now);
    }

    /// Before the stage at `stage` decides whether it runs: its triggers by data say which of
    /// their topics have data it has not had. Stages that do not listen change nothing.
    pub(crate) fn arm(&self, stage: usize) {
        let Some(h) = self.listeners.iter().position(|(s, _)| *s == stage) else { return };
        for &t in &self.listeners[h].1 {
            let mut bits = 0u64;
            for (k, slot) in self.slots.iter().enumerate() {
                if slot.trigger == t && self.now[k] != self.had[h][k] {
                    bits |= 1 << slot.topic;
                }
            }
            self.triggers[t].set_new(bits);
        }
    }

    /// The stage at `stage` ran: it had what there was when the cycle began. Its triggers
    /// say nothing new after it, for the stages that come later.
    pub(crate) fn ran(&mut self, stage: usize, ran: bool) {
        let Some(h) = self.listeners.iter().position(|(s, _)| *s == stage) else { return };
        if ran {
            let (mine, had) = (&self.listeners[h].1, &mut self.had[h]);
            for (k, slot) in self.slots.iter().enumerate() {
                if mine.contains(&slot.trigger) {
                    had[k] = self.now[k];
                }
            }
        }
        for &t in &self.listeners[h].1 {
            self.triggers[t].set_new(0);
        }
    }

    // Whether a shared trigger was raised since it was last looked at: it is looked at now.
    fn rang(&mut self) -> bool {
        let mut rang = false;
        for (trigger, seen) in &mut self.bells {
            let now = trigger.rung();
            rang |= now != *seen;
            *seen = now;
        }
        rang
    }

    /// Sleeps until new data comes on a watched slot (`true`), a shared trigger is raised,
    /// the writers of the topics change, or `until`. Between cycles: follows the slots first.
    pub(crate) fn wait(&mut self, until: Instant) -> bool {
        self.follow();
        if self.watchers.iter().zip(&self.seen).any(|(w, seen)| w.latest() != *seen) || self.rang() {
            return true;
        }
        let timeout = until.saturating_duration_since(Instant::now());
        if timeout.is_zero() {
            return false;
        }
        let epoch = self.followed.map(|e| (self.dir.epoch(), e));
        // Nothing reserved on the way (D-131): the bells go on the stack, beyond what it
        // holds they are looked at when the wait ends.
        static NONE: crom_shm::Bell = crom_shm::Bell::new();
        let mut bells = [(&NONE, 0u32); MOST_BELLS];
        let count = self.bells.len().min(MOST_BELLS);
        for (slot, (trigger, seen)) in bells.iter_mut().zip(&self.bells) {
            *slot = (trigger.bell(), *seen);
        }
        let woke = Watcher::wait_any(&mut self.watchers, &self.seen, epoch, None, &bells[..count], timeout);
        let rang = self.rang();
        match woke {
            Ok(woke) => woke || rang,
            // Not followed whole: looked at again in a moment, not waited for.
            Err(_) => {
                std::thread::sleep(timeout.min(Duration::from_millis(1)));
                false
            }
        }
    }
}
