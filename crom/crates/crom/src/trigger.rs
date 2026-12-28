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
use crom_shm::exchange::Published;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

/// The most topics a trigger by data watches: one bit each in what a step is told.
pub const MOST_TOPICS: usize = 64;

#[derive(Debug)]
struct State {
    name: String,
    // Raised in the cycle of the sequence in progress.
    raised: AtomicBool,
    // The step of a stage that declared it is running: only then it can be raised.
    open: AtomicBool,
    // Of a trigger by data (D-156).
    data: Option<Data>,
    // Of a component, between its activities and chains, each in its thread (D-161): every
    // raise rings it, and a listener runs when it was rung since its last run.
    shared: bool,
    bell: crom_shm::Bell,
}

// What a trigger by data watches.
#[derive(Debug)]
struct Data {
    // Its topics: those given, or those its ports read now (D-162). Read without a lock by
    // whoever asks, a step or a tool (N07); replaced only between cycles, by the thread of
    // its chain, when its ports moved (D-170).
    topics: Published<Arc<[String]>>,
    // Which of them are new for the stage that decides or runs now, a bit each.
    new: AtomicU64,
    // Of a trigger on ports (D-162): the topic each reads now, in the order given; changed
    // by `watch`, from any thread.
    ports: Option<Mutex<Vec<Arc<TopicNow>>>>,
}

/// The topic an input reads now, as other threads see it (D-162): set when it moves.
#[doc(hidden)]
#[derive(Debug)]
pub struct TopicNow(Mutex<Arc<str>>);

impl TopicNow {
    pub(crate) fn new(topic: Arc<str>) -> Self {
        TopicNow(Mutex::new(topic))
    }

    pub(crate) fn set(&self, topic: Arc<str>) {
        *self.0.lock().unwrap_or_else(|e| e.into_inner()) = topic;
    }

    pub(crate) fn get(&self) -> Arc<str> {
        self.0.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }
}

/// An input whose data a trigger may watch without owning it (D-162): [`crate::In`],
/// [`crate::DynIn`] and [`crate::BytesIn`]. See [`crate::Chain::trigger_on_ports`].
pub trait InputPort: sealed::Sealed {
    /// The topic it reads now, followed when it moves.
    #[doc(hidden)]
    fn topic_now(&self) -> Arc<TopicNow>;
}

pub(crate) mod sealed {
    pub trait Sealed {}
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

    // Rings a shared trigger from the core, outside any step: a mailbox that got a message
    // (D-179). One atomic add, and a wake only while somebody sleeps.
    pub(crate) fn ring(&self) {
        self.0.bell.ring();
    }

    pub(crate) fn bell(&self) -> &crom_shm::Bell {
        &self.0.bell
    }

    // A trigger the core raises when `topics` (at most MOST_TOPICS) have new data; of
    // `ports`, if given, whose topics they are now.
    pub(crate) fn by_data(name: &str, topics: Vec<String>, ports: Option<Vec<Arc<TopicNow>>>) -> Self {
        Trigger(Arc::new(State {
            name: name.to_string(),
            raised: AtomicBool::new(false),
            open: AtomicBool::new(false),
            data: Some(Data {
                topics: Published::new(topics.into(), Arc::from(Vec::new())),
                new: AtomicU64::new(0),
                ports: ports.map(Mutex::new),
            }),
            shared: false,
            bell: crom_shm::Bell::new(),
        }))
    }

    /// Whether the core raises it, for new data (D-156): no step does.
    pub fn is_data(&self) -> bool {
        self.0.data.is_some()
    }

    /// The topics of a trigger by data, in the order given (of a trigger on ports, those they
    /// read now); none for another.
    pub fn topics(&self) -> Vec<String> {
        self.0.data.as_ref().map_or_else(Vec::new, |d| d.topics.read(|t| t.to_vec()))
    }

    // Where `topic` is among its topics: no lock, nothing allocated (N07).
    fn place(&self, topic: &impl Which) -> Option<usize> {
        self.0.data.as_ref().and_then(|d| d.topics.read(|t| topic.place(t)))
    }

    // Of a trigger on ports: the topics they read now, if they are not those it has (D-162).
    // By the thread of its chain, between its cycles.
    pub(crate) fn ports_moved(&self) -> Option<Vec<String>> {
        let data = self.0.data.as_ref()?;
        let ports = data.ports.as_ref()?.lock().unwrap_or_else(|e| e.into_inner()).clone();
        let now: Vec<String> = ports.iter().map(|p| p.get().to_string()).collect();
        if data.topics.read(|held| **held == *now) {
            return None;
        }
        let named: Arc<[String]> = now.clone().into();
        data.topics.replace(|spare| *spare = named);
        Some(now)
    }

    /// Of a trigger on ports: watches these from now on instead (D-162), from any thread; its
    /// chain takes their topics between its cycles. None: it wakes nothing. For the bindings;
    /// programs call [`DataTrigger::watch`].
    #[doc(hidden)]
    pub fn watch(&self, ports: &[&dyn InputPort]) -> Result<(), Error> {
        let wrong = |reason: String| Err(Error::Cycle { name: self.0.name.clone(), reason });
        let Some(held) = self.0.data.as_ref().and_then(|d| d.ports.as_ref()) else {
            return wrong("only a trigger on ports is given other ports to watch".into());
        };
        let cells = cells_of(&self.0.name, ports)?;
        *held.lock().unwrap_or_else(|e| e.into_inner()) = cells;
        crate::control::note_moved();
        Ok(())
    }

    // Which of its topics are new for the stage that decides or runs now (a bit each).
    pub(crate) fn set_new(&self, bits: u64) {
        if let Some(data) = &self.0.data {
            data.new.store(bits, Ordering::Release);
        }
    }

    /// Which of its topics have data the stage that runs now has not had, a bit each (0 for a
    /// trigger that is not by data): for the bindings, which keep the trigger itself.
    #[doc(hidden)]
    pub fn new_bits(&self) -> u64 {
        self.0.data.as_ref().map_or(0, |d| d.new.load(Ordering::Acquire))
    }

    /// Its name, for what is said about it.
    pub fn name(&self) -> &str {
        &self.0.name
    }

    /// Whether the topic called `topic` among its own has data the stage that runs now has
    /// not had: by its name on the core's list (D-163), for the bindings.
    #[doc(hidden)]
    pub fn has_new_topic(&self, topic: &str) -> bool {
        self.place(&topic).is_some_and(|i| self.new_bits() & (1 << i) != 0)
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
            Some(data) => data.new.load(Ordering::Acquire) != 0,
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
    Ok(Trigger::by_data(name, named, None))
}

/// A trigger by data called `name` on the topics `ports` read, now and after they move
/// (D-162): at most [`MOST_TOPICS`], each once; none yet is allowed, given later with
/// `watch`. It does not own them.
pub(crate) fn on_ports(name: &str, ports: &[&dyn InputPort]) -> Result<Trigger, Error> {
    let cells = cells_of(name, ports)?;
    let topics = cells.iter().map(|c| c.get().to_string()).collect();
    Ok(Trigger::by_data(name, topics, Some(cells)))
}

// The topic cells of `ports`, checked: at most MOST_TOPICS, each once.
fn cells_of(name: &str, ports: &[&dyn InputPort]) -> Result<Vec<Arc<TopicNow>>, Error> {
    let wrong = |reason: String| Err(Error::Cycle { name: name.to_string(), reason });
    if ports.len() > MOST_TOPICS {
        return wrong(format!("a trigger by data watches at most {MOST_TOPICS} ports, not {}", ports.len()));
    }
    let mut cells: Vec<Arc<TopicNow>> = Vec::with_capacity(ports.len());
    for port in ports {
        let cell = port.topic_now();
        if cells.iter().any(|c| Arc::ptr_eq(c, &cell)) {
            return wrong(format!("the input of {} is given twice", cell.get()));
        }
        cells.push(cell);
    }
    Ok(cells)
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

    /// Its topics, in the order given (of a trigger on ports, those they read now).
    pub fn topics(&self) -> Vec<String> {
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
        // No lock, nothing allocated: the topics are looked at where they are (N07).
        self.0.place(&topic).is_some_and(|i| self.0.new_bits() & (1 << i) != 0)
    }

    /// Of a trigger on ports ([`crate::Chain::trigger_on_ports`]): watches these from now on
    /// instead, from any thread (D-162). For inputs made later than the trigger, as a
    /// component that makes them when it configures: given them then, and other ones after a
    /// new configuration, or none when they go. Its chain takes their topics between its
    /// cycles; places of [`DataTrigger::has_new`] are those of the last list.
    ///
    /// ```ignore
    /// let sensor_data = rt.trigger_on_ports("sensor_data", &[])?; // nothing yet
    /// // when the inputs are made:
    /// sensor_data.watch(&[&scan, &imu])?;
    /// ```
    pub fn watch(&self, ports: &[&dyn InputPort]) -> Result<(), Error> {
        self.0.watch(ports)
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
