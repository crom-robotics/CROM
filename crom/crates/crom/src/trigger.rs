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

//! A trigger of a sequence: what a stage raises in its step for the stages after it to run
//! in that same cycle, whatever their own rate says (D-144); or what the core raises when new
//! data comes on some topics, also between the cycles of the sequence (D-156).

use crate::error::Error;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;

/// The most topics a trigger by data watches: one bit each in what a step is told.
pub const MOST_TOPICS: usize = 64;

#[derive(Debug)]
struct State {
    name: String,
    // Raised in the cycle of the sequence in progress.
    raised: AtomicBool,
    // The step of a stage that declared it is running: only then it can be raised.
    open: AtomicBool,
    // Of a trigger by data (D-156): its topics, and which of them are new for the stage that
    // decides or runs now, a bit each.
    data: Option<(Vec<String>, AtomicU64)>,
    // Of a component, between its activities and chains, each in its thread (D-161): every
    // raise rings it, and a listener runs when it was rung since its last run.
    shared: bool,
    bell: crom_shm::Bell,
}

/// A trigger of a [`crate::Sequence`] or a [`crate::Chain`], made with their `trigger`.
///
/// A stage that declares it ([`crate::StageSetup::raises`]) raises it in its step, with
/// [`Trigger::raise`]; the stages after it that listen to it ([`crate::StageSetup::on`])
/// then run in that same cycle of the sequence, in their order, whether their own rate
/// says so or not. It lasts for that cycle. Copies are the same trigger.
///
/// Raising it costs one atomic write: no system call, nothing allocated, never waits.
#[derive(Debug, Clone)]
pub struct Trigger(Arc<State>);

impl Trigger {
    pub(crate) fn new(name: &str) -> Self {
        Trigger(Arc::new(State {
            name: name.to_string(),
            raised: AtomicBool::new(false),
            open: AtomicBool::new(false),
            data: None,
            shared: false,
            bell: crom_shm::Bell::new(),
        }))
    }

    // A trigger of a component, between its activities and the chains with a step of it,
    // each in its own thread (D-161).
    pub(crate) fn shared(name: &str) -> Self {
        Trigger(Arc::new(State {
            name: name.to_string(),
            raised: AtomicBool::new(false),
            open: AtomicBool::new(false),
            data: None,
            shared: true,
            bell: crom_shm::Bell::new(),
        }))
    }

    /// Whether it is a trigger of a component, between threads (D-161): one made with
    /// [`crate::Component::trigger`].
    pub fn is_shared(&self) -> bool {
        self.0.shared
    }

    // How many times a shared trigger was raised (wrapping), and the bell that says it.
    pub(crate) fn rung(&self) -> u32 {
        self.0.bell.rung()
    }

    pub(crate) fn bell(&self) -> &crom_shm::Bell {
        &self.0.bell
    }

    // A trigger the core raises when `topics` (full names, at most MOST_TOPICS) have new data.
    pub(crate) fn by_data(name: &str, topics: Vec<String>) -> Self {
        Trigger(Arc::new(State {
            name: name.to_string(),
            raised: AtomicBool::new(false),
            open: AtomicBool::new(false),
            data: Some((topics, AtomicU64::new(0))),
            shared: false,
            bell: crom_shm::Bell::new(),
        }))
    }

    /// Whether the core raises it, for new data (D-156): no step does.
    pub fn is_data(&self) -> bool {
        self.0.data.is_some()
    }

    /// The topics of a trigger by data, in the order given; none for another.
    pub fn topics(&self) -> &[String] {
        self.0.data.as_ref().map_or(&[], |(topics, _)| topics)
    }

    // Which of its topics are new for the stage that decides or runs now (a bit each).
    pub(crate) fn set_new(&self, bits: u64) {
        if let Some((_, new)) = &self.0.data {
            new.store(bits, Ordering::Release);
        }
    }

    /// Which of its topics have data the stage that runs now has not had, a bit each (0 for a
    /// trigger that is not by data): for the bindings, which keep the trigger itself.
    #[doc(hidden)]
    pub fn new_bits(&self) -> u64 {
        self.0.data.as_ref().map_or(0, |(_, new)| new.load(Ordering::Acquire))
    }

    /// Its name, for what is said about it.
    pub fn name(&self) -> &str {
        &self.0.name
    }

    /// Raises it for the cycle in progress. Only in the step of a stage that declared it
    /// with `raises`: anywhere else it is an error and nothing is raised.
    pub fn raise(&self) -> Result<(), Error> {
        if self.is_data() {
            return Err(Error::Cycle {
                name: self.0.name.clone(),
                reason: "a trigger by data is raised by the core when its topics have new data, not by a step".into(),
            });
        }
        if !self.0.open.load(Ordering::Acquire) {
            return Err(Error::Cycle {
                name: self.0.name.clone(),
                reason: "a trigger is raised only in the step of a stage that declared it (raises)".into(),
            });
        }
        self.0.raised.store(true, Ordering::Release);
        // Between threads: its listeners wake, wherever they wait.
        if self.0.shared {
            self.0.bell.ring();
        }
        Ok(())
    }

    /// Whether it was raised in the cycle in progress; of a trigger by data, whether one of
    /// its topics has data the stage that runs now has not had (D-156).
    pub fn raised(&self) -> bool {
        match &self.0.data {
            Some((_, new)) => new.load(Ordering::Acquire) != 0,
            None => self.0.raised.load(Ordering::Acquire),
        }
    }

    /// Whether `other` is this same trigger.
    pub fn same(&self, other: &Trigger) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }

    // A new cycle of its sequence begins: nothing is raised yet.
    pub(crate) fn lower(&self) {
        self.0.raised.store(false, Ordering::Release);
    }

    // The step of a stage that declared it begins (`true`) or ends.
    pub(crate) fn open(&self, open: bool) {
        self.0.open.store(open, Ordering::Release);
    }
}

/// A trigger by data called `name` on `topics`: one at least, at most [`MOST_TOPICS`], each
/// once. A relative name is resolved as the component of the first stage that listens
/// resolves the names of its ports.
pub(crate) fn on_topics(name: &str, topics: &[&str]) -> Result<Trigger, Error> {
    let wrong = |reason: String| Err(Error::Cycle { name: name.to_string(), reason });
    if topics.is_empty() {
        return wrong("a trigger by data needs one topic at least".into());
    }
    if topics.len() > MOST_TOPICS {
        return wrong(format!("a trigger by data watches at most {MOST_TOPICS} topics, not {}", topics.len()));
    }
    let mut named: Vec<String> = Vec::with_capacity(topics.len());
    for topic in topics {
        if crom_core::names::resolve("/", "crom", topic).is_err() {
            return wrong(format!("'{topic}' is not the name of a topic"));
        }
        if named.iter().any(|t| t == topic) {
            return wrong(format!("'{topic}' is given twice"));
        }
        named.push((*topic).to_string());
    }
    Ok(Trigger::by_data(name, named))
}

impl AsRef<Trigger> for Trigger {
    fn as_ref(&self) -> &Trigger {
        self
    }
}

/// A trigger raised by the core when new data comes on its topics (D-156): a stage that
/// listens to it ([`crate::StageSetup::on`]) runs as soon as there is some, also between the
/// cycles of its sequence, which wakes up for it. No step raises it. In the step of a stage
/// that listens, [`DataTrigger::fired`] and [`DataTrigger::has_new`] say whether, and on which
/// topics, there is data the stage has not had since its last run.
///
/// ```ignore
/// let scans = sequence.trigger_on("scans", &["/scan", "/imu"])?;
/// sequence.add(&perception, &mut scan, move |_, scan| {
///     if scans.has_new("/scan") { /* ... */ }
///     Ok(())
/// })?.on(&scans).at_most(50.0);
/// ```
#[derive(Debug, Clone)]
pub struct DataTrigger(Trigger);

/// A topic of a trigger by data: by its place in the list, or by its name.
pub trait Which {
    /// Its place in `topics`, if it is one of them.
    fn place(&self, topics: &[String]) -> Option<usize>;
}

impl Which for usize {
    fn place(&self, topics: &[String]) -> Option<usize> {
        (*self < topics.len()).then_some(*self)
    }
}

impl Which for &str {
    fn place(&self, topics: &[String]) -> Option<usize> {
        topics.iter().position(|t| t == self)
    }
}

impl DataTrigger {
    pub(crate) fn new(trigger: Trigger) -> Self {
        DataTrigger(trigger)
    }

    /// Its name.
    pub fn name(&self) -> &str {
        self.0.name()
    }

    /// Its topics, in the order given.
    pub fn topics(&self) -> &[String] {
        self.0.topics()
    }

    /// In the step of a stage that listens to it: whether one of its topics has data the
    /// stage has not had since its last run (the run is for data, or also for it).
    pub fn fired(&self) -> bool {
        self.0.new_bits() != 0
    }

    /// In the step of a stage that listens to it: whether `topic` (its place in the list, or
    /// its name) has data the stage has not had since its last run. A topic that is not one of
    /// its own has none.
    pub fn has_new(&self, topic: impl Which) -> bool {
        topic.place(self.topics()).is_some_and(|i| self.0.new_bits() & (1 << i) != 0)
    }

    /// The trigger itself, as stages listen to it.
    pub fn trigger(&self) -> &Trigger {
        &self.0
    }
}

impl AsRef<Trigger> for DataTrigger {
    fn as_ref(&self) -> &Trigger {
        &self.0
    }
}
