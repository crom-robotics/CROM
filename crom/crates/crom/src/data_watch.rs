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
//!
//! The discoverer of the process follows the writers (D-170): it opens the watchers of new
//! slots and hands a table to the sequence, which takes it between its cycles by moving what
//! it had (nothing allocated, no system call) and gives back what it no longer watches.

use crate::Trigger;
use crom_shm::discoverer::{Change, Job, Listing};
use crom_shm::exchange::{exchange, Giver, Taker};
use crom_shm::Watcher;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// The most shared triggers a sequence sleeps on: more are looked at each time it wakes.
const MOST_BELLS: usize = 16;

// One watched slot: of which trigger and topic, and its name.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Slot {
    trigger: usize,
    topic: usize,
    name: String,
}

/// What the discoverer hands the sequence (D-170): the slots to watch, those it keeps first
/// (in its order) and the new ones after; room for every array of the sequence; and, once
/// taken, what the sequence no longer has, which the discoverer releases.
#[derive(Debug, Default)]
struct Table {
    slots: Vec<Slot>,
    // For each slot the sequence watches now: whether it keeps it.
    keep: Vec<bool>,
    fresh: Vec<Watcher>,
    watchers: Vec<Watcher>,
    now: Vec<u64>,
    seen: Vec<u64>,
    had: Vec<Vec<u64>>,
    // Left by the sequence: the watchers it dropped, and its old slots.
    dropped: Vec<Watcher>,
    old_slots: Vec<Slot>,
}

// The discoverer's side of a watch.
#[derive(Debug)]
struct WatchJob {
    giving: Mutex<Giving>,
}

#[derive(Debug)]
struct Giving {
    giver: Giver<Table>,
    base: std::path::PathBuf,
    // The topics of each trigger, resolved, and their names, for what is said.
    topics: Vec<Vec<String>>,
    names: Vec<String>,
    listeners: usize,
    // Topics changed since the last round (a port moved).
    moved: bool,
    // The slots of the table the sequence has, and of the last one given.
    taken: Vec<Slot>,
    given: Vec<Slot>,
    // Slots that could not be watched (no place among their readers): said once each.
    refused: Vec<String>,
}

impl Job for WatchJob {
    fn run(&self, change: &Change<'_>) -> Option<Duration> {
        let mut giving = self.giving.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if !change.slots() && !change.due() && !giving.moved {
            return None;
        }
        match change.listing() {
            Ok(listing) => giving.round(&listing, change.first()),
            Err(_) => Some(Duration::from_millis(20)),
        }
    }
}

impl Giving {
    // One round: the slots of its topics now, the new ones watched, handed to the sequence.
    fn round(&mut self, listing: &Listing, first: bool) -> Option<Duration> {
        self.moved = false;
        let untaken = self.giver.take_back();
        // Watchers of a table not taken serve again; what the sequence left is released.
        let mut spare: Vec<(String, Watcher)> = self.giver.with(|t| {
            let spare = if untaken {
                let names: Vec<String> = t.slots.iter().rev().map(|s| s.name.clone()).collect();
                names.into_iter().zip(t.fresh.drain(..).rev()).collect()
            } else {
                Vec::new()
            };
            *t = Table::default();
            spare
        });
        if !untaken {
            self.taken = std::mem::take(&mut self.given);
        }
        let mut wanted: Vec<Slot> = Vec::new();
        for (trigger, topics) in self.topics.iter().enumerate() {
            for (topic, name) in topics.iter().enumerate() {
                let Ok(key) = crom_shm::topic_key(name) else { continue };
                for writer in listing.get(&key).into_iter().flatten() {
                    if let Ok(slot) = crom_shm::slot_name(name, writer) {
                        wanted.push(Slot { trigger, topic, name: slot });
                    }
                }
            }
        }
        // Kept first, in the order the sequence has them; then the new ones.
        let keep: Vec<bool> = self.taken.iter().map(|s| wanted.contains(s)).collect();
        let mut slots: Vec<Slot> = self.taken.iter().filter(|s| wanted.contains(s)).cloned().collect();
        let mut fresh = Vec::new();
        for slot in wanted.into_iter().filter(|s| !self.taken.contains(s)) {
            let reused = spare.iter().position(|(n, w)| *n == slot.name && !w.closed()).map(|i| spare.swap_remove(i).1);
            let watcher = match reused {
                Some(w) => w,
                None => match Watcher::open(&self.base, &slot.name) {
                    Ok(w) => w,
                    Err(e) => {
                        if !self.refused.contains(&slot.name) {
                            let text =
                                format!("cannot watch {}: {e}; its data is seen at the cycles of the chain", slot.name);
                            let stamp = crate::io::now_ns();
                            let by = &self.names[slot.trigger];
                            eprintln!("{}", crate::log::console_line(crate::log::Level::Warn, stamp, by, &text));
                            self.refused.push(slot.name.clone());
                        }
                        continue;
                    }
                },
            };
            slots.push(slot);
            fresh.push(watcher);
        }
        drop(spare);
        if !(untaken || first || !fresh.is_empty() || keep.iter().any(|k| !k)) {
            // Nothing changed for the sequence.
            self.given.clone_from(&self.taken);
            return None;
        }
        let (n, listeners, dropping) = (slots.len(), self.listeners, self.taken.len());
        self.given.clone_from(&slots);
        self.giver.with(|t| {
            *t = Table {
                slots,
                keep,
                fresh,
                watchers: Vec::with_capacity(n),
                now: Vec::with_capacity(n),
                seen: Vec::with_capacity(n),
                had: (0..listeners).map(|_| Vec::with_capacity(n)).collect(),
                dropped: Vec::with_capacity(dropping),
                old_slots: Vec::new(),
            };
        });
        self.giver.give();
        None
    }
}

/// The triggers by data of one sequence, and what each of its stages had of their slots.
#[derive(Debug)]
pub(crate) struct DataWatch {
    triggers: Vec<Trigger>,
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
    // The discoverer follows the writers of its topics (D-170).
    job: Arc<WatchJob>,
    taker: Taker<Table>,
    // The shared triggers its stages listen to (D-161), and how often each had been rung
    // when it was last looked at.
    bells: Vec<(Trigger, u32)>,
    // Writers came to its topics since `writers_came` was last asked.
    came: bool,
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
        let (giver, taker) = exchange(Table::default);
        let job = Arc::new(WatchJob {
            giving: Mutex::new(Giving {
                giver,
                base: domain.shm_dir().to_path_buf(),
                topics: topics.to_vec(),
                names: data.iter().map(|t| t.name().to_string()).collect(),
                listeners: listeners.len(),
                moved: false,
                taken: Vec::new(),
                given: Vec::new(),
                refused: Vec::new(),
            }),
        });
        let given: Arc<dyn Job> = job.clone();
        crom_shm::discoverer::join(domain.shm_dir(), &given).map_err(crate::Error::Shm)?;
        let had = vec![Vec::new(); listeners.len()];
        Ok(Some(DataWatch {
            triggers: data,
            listeners,
            slots: Vec::new(),
            watchers: Vec::new(),
            now: Vec::new(),
            seen: Vec::new(),
            had,
            job,
            taker,
            bells: bells
                .into_iter()
                .map(|t| {
                    let rung = t.rung();
                    (t, rung)
                })
                .collect(),
            came: false,
        }))
    }

    /// Takes the table the discoverer prepared, if any (D-170): only between cycles. A slot a
    /// stage had not seen yet has all its data new for it. Moves what it had; allocates
    /// nothing and makes no system call.
    fn take_prepared(&mut self) {
        let DataWatch { slots, watchers, now, seen, had, taker, came, .. } = self;
        taker.take(|left, table| {
            *came |= !table.fresh.is_empty();
            let (mut w, mut n, mut s, mut h) = (
                std::mem::take(&mut table.watchers),
                std::mem::take(&mut table.now),
                std::mem::take(&mut table.seen),
                std::mem::take(&mut table.had),
            );
            for (k, watcher) in watchers.drain(..).enumerate() {
                if table.keep.get(k).copied().unwrap_or(false) {
                    w.push(watcher);
                    n.push(now[k]);
                    s.push(seen[k]);
                    for (list, old) in h.iter_mut().zip(had.iter()) {
                        list.push(old[k]);
                    }
                } else {
                    table.dropped.push(watcher);
                }
            }
            for watcher in table.fresh.drain(..) {
                n.push(watcher.latest());
                s.push(0);
                for list in &mut h {
                    list.push(0);
                }
                w.push(watcher);
            }
            std::mem::swap(watchers, &mut w);
            std::mem::swap(now, &mut n);
            std::mem::swap(seen, &mut s);
            std::mem::swap(had, &mut h);
            std::mem::swap(slots, &mut table.slots);
            // The old ones go back with the place left: the discoverer releases them.
            std::mem::swap(&mut left.watchers, &mut w);
            std::mem::swap(&mut left.now, &mut n);
            std::mem::swap(&mut left.seen, &mut s);
            std::mem::swap(&mut left.had, &mut h);
            std::mem::swap(&mut left.old_slots, &mut table.slots);
            std::mem::swap(&mut left.dropped, &mut table.dropped);
        });
    }

    /// Whether writers came to its topics since it was last asked, taking what the discoverer
    /// prepared: a new client of a server whose step sleeps until it is asked has to be
    /// attended (its reply topic opened) before it asks, between cycles (D-173).
    pub(crate) fn writers_came(&mut self) -> bool {
        self.take_prepared();
        std::mem::take(&mut self.came)
    }

    /// The topics of `trigger` are these now (its stage's ports moved, D-161): the
    /// discoverer looks for their writers again.
    pub(crate) fn retopic(&mut self, trigger: &Trigger, topics: Vec<String>) {
        if let Some(at) = self.triggers.iter().position(|t| t.same(trigger)) {
            let mut giving = self.job.giving.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            giving.topics[at] = topics;
            giving.moved = true;
            drop(giving);
            crom_shm::discoverer::poke();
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

    // Whether a watched slot has data newer than what the sequence had seen.
    fn news(&self) -> bool {
        self.watchers.iter().zip(&self.seen).any(|(w, seen)| w.latest() != *seen)
    }

    /// Sleeps until new data comes on a watched slot (`true`), a shared trigger is raised,
    /// the discoverer prepares a new table, or `until`. Between cycles: takes what the
    /// discoverer prepared first.
    pub(crate) fn wait(&mut self, until: Instant) -> bool {
        let rounds = crom_shm::discoverer::rounds();
        let round = rounds.rung();
        self.take_prepared();
        if self.news() || self.rang() {
            return true;
        }
        let timeout = until.saturating_duration_since(Instant::now());
        if timeout.is_zero() {
            return false;
        }
        // Nothing reserved on the way (D-131): the bells go on the stack, beyond what it
        // holds they are looked at when the wait ends. The rounds of the discoverer wake it
        // for a table it prepared.
        static NONE: crom_shm::Bell = crom_shm::Bell::new();
        let mut bells = [(&NONE, 0u32); MOST_BELLS + 1];
        bells[0] = (rounds, round);
        let count = self.bells.len().min(MOST_BELLS);
        for (slot, (trigger, seen)) in bells[1..].iter_mut().zip(&self.bells) {
            *slot = (trigger.bell(), *seen);
        }
        let woke = Watcher::wait_any(&mut self.watchers, &self.seen, None, None, &bells[..=count], timeout);
        let rang = self.rang();
        match woke {
            Ok(_) => self.news() || rang,
            Err(_) => {
                std::thread::sleep(timeout.min(Duration::from_millis(1)));
                false
            }
        }
    }
}
