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

//! Activities (D-87): the ways a component runs, each with its own schedule, its ports
//! and a thread CROM makes, runs and stops. One component, one life cycle: transitions
//! and changes of parameters are made with no step of any activity in progress, and an
//! activity that would start a step meanwhile holds that cycle instead of waiting.

use crate::component::Component;
use crate::error::Error;
use crate::run::{
    stage_maker, Begin, ChainReport, Ctx, Cycle, Event, MakeSendStage, Ports, RunReport, Schedule, Sequence, Stage,
    StageSetup, State, Transition,
};
use crom_idl::Source;
use std::cell::Cell;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};

thread_local! {
    // The activity this thread runs, 0 for none.
    static CURRENT: Cell<u64> = const { Cell::new(0) };
    // While it runs an activity of a component that runs several (D-161): that component and
    // the activity, for an output of the component that no activity named.
    static AMONG_SEVERAL: std::cell::RefCell<Option<(String, String)>> = const { std::cell::RefCell::new(None) };
    // While it runs the code for the transitions of a component: that component (8.9, 9).
    static TRANSITIONS: std::cell::RefCell<Option<String>> = const { std::cell::RefCell::new(None) };
}

/// What `f` says of the component whose transitions this thread makes now; `None` when it
/// makes none.
pub(crate) fn in_transitions_of<R>(f: impl FnOnce(&str) -> Option<R>) -> Option<R> {
    TRANSITIONS.with(|t| t.borrow().as_deref().and_then(f))
}

// While it lives, this thread makes the transitions of `component`.
pub(crate) struct InTransitions(Option<String>);

impl InTransitions {
    pub(crate) fn enter(component: &str) -> Self {
        InTransitions(TRANSITIONS.with(|t| t.replace(Some(component.to_string()))))
    }
}

impl Drop for InTransitions {
    fn drop(&mut self) {
        let before = self.0.take();
        TRANSITIONS.with(|t| *t.borrow_mut() = before);
    }
}

/// Who a port belongs to: an activity, by its number, and whether it runs now. What
/// [`crate::Port::adopt`] is given; only CROM makes one.
#[derive(Debug)]
pub struct Owner {
    id: u64,
    name: String,
    running: AtomicBool,
    // The thread that runs it, as a lock it takes says (`PiLock::holder`): 0 while none.
    thread: AtomicU32,
    // Where the description of the program says it (D-98: what it shares).
    described: Described,
    // Its component runs several activities in the run in progress (D-161): that component,
    // and its line in `crom ps`, for an activity of one.
    several: AtomicBool,
    of: Option<(String, String)>,
    // The components of the steps of a chain (an activity is of `of`).
    components: Mutex<Vec<String>>,
    // Its step was handed over to code outside the threads of CROM (`crate::turns`), whose
    // thread writes its outputs while the one of the activity waits for the answer.
    lent: AtomicBool,
    // A run took it: from before its thread is let go until the run ends (D-179).
    taken: AtomicBool,
}

/// Where an activity is in the description of the program (`--crom-describe`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum Described {
    /// The cycle of an activity, by its number there.
    Cycle(Option<usize>),
    /// A chain: every stage of it.
    Chain(String),
}

impl Owner {
    fn new(name: &str, described: Described) -> Arc<Self> {
        static NEXT: AtomicU64 = AtomicU64::new(1);
        Arc::new(Owner {
            id: NEXT.fetch_add(1, Ordering::Relaxed),
            name: name.to_string(),
            running: AtomicBool::new(false),
            thread: AtomicU32::new(0),
            described,
            several: AtomicBool::new(false),
            of: None,
            components: Mutex::new(Vec::new()),
            lent: AtomicBool::new(false),
            taken: AtomicBool::new(false),
        })
    }

    /// How the holders of guarded states name it (`crom ps`, the system file): an activity by
    /// `/component:name`, a chain by its name.
    pub(crate) fn key(&self) -> &str {
        self.of.as_ref().map_or(self.name.as_str(), |(_, label)| label.as_str())
    }

    /// Whether it is of `component`: an activity made of it, a chain with a step of it.
    pub(crate) fn is_of(&self, component: &str) -> bool {
        match &self.of {
            Some((of, _)) => of == component,
            None => self.components.lock().unwrap_or_else(PoisonError::into_inner).iter().any(|c| c == component),
        }
    }

    // A step of `component` joins it (a chain).
    fn has_step_of(&self, component: &str) {
        let mut all = self.components.lock().unwrap_or_else(PoisonError::into_inner);
        if !all.iter().any(|c| c == component) {
            all.push(component.to_string());
        }
    }

    /// The thread that runs it now, as a lock it holds says; 0 while none does.
    pub(crate) fn thread(&self) -> u32 {
        self.thread.load(Ordering::Acquire)
    }

    // Where the description of the program says it.
    pub(crate) fn described(&self) -> &Described {
        &self.described
    }

    /// The name of the activity.
    pub fn name(&self) -> &str {
        &self.name
    }

    // Its number: what the thread that runs it says it runs.
    pub(crate) fn id(&self) -> u64 {
        self.id
    }

    // Whether it runs now.
    pub(crate) fn runs(&self) -> bool {
        self.running.load(Ordering::Acquire)
    }

    // Whether a run has it, its thread let go or about to be (D-179): what it shares is its
    // from then on, also during the first transitions of its components.
    pub(crate) fn taken(&self) -> bool {
        self.taken.load(Ordering::Acquire) || self.runs()
    }

    /// Whether this thread may write a port of this activity: its own thread, or anybody
    /// while it does not run (setting things up before, reading what is left after).
    pub fn check(&self, port: &str) -> Result<(), Error> {
        let here = CURRENT.with(Cell::get);
        if here == self.id || (here == 0 && !self.running.load(Ordering::Acquire)) {
            return Ok(());
        }
        // A step handed over: the thread of the activity waits, the one making it writes.
        if here == 0 && self.lent.load(Ordering::Acquire) {
            return Ok(());
        }
        Err(Error::Activity {
            port: port.to_string(),
            what: format!("it belongs to activity '{}' and is written only from its step while it runs", self.name),
        })
    }
}

/// While it lives, the step of `owner` is made outside the threads of CROM, which may
/// write its outputs (`crate::turns`): for the bindings that hand steps over.
#[doc(hidden)]
pub struct Lent<'a>(&'a Owner);

impl Owner {
    /// Hands its step over until the guard goes (see [`Lent`]).
    #[doc(hidden)]
    pub fn lend(&self) -> Lent<'_> {
        self.lent.store(true, Ordering::Release);
        Lent(self)
    }
}

impl Drop for Lent<'_> {
    fn drop(&mut self) {
        self.0.lent.store(false, Ordering::Release);
    }
}

/// The activity this thread runs, 0 for none.
pub(crate) fn current() -> u64 {
    CURRENT.with(Cell::get)
}

// Marks this thread as the one of an activity while it lives.
struct Running(Arc<Owner>);

impl Running {
    fn enter(owner: &Arc<Owner>) -> Self {
        CURRENT.with(|c| c.set(owner.id));
        if owner.several.load(Ordering::Acquire) {
            if let Some(of) = &owner.of {
                AMONG_SEVERAL.with(|a| *a.borrow_mut() = Some(of.clone()));
            }
        }
        owner.thread.store(crom_shm::PiLock::this_thread(), Ordering::Release);
        owner.running.store(true, Ordering::Release);
        Running(owner.clone())
    }
}

impl Drop for Running {
    fn drop(&mut self) {
        self.0.running.store(false, Ordering::Release);
        self.0.thread.store(0, Ordering::Release);
        CURRENT.with(|c| c.set(0));
        AMONG_SEVERAL.with(|a| *a.borrow_mut() = None);
    }
}

// While it lives, this thread drives a life cycle and runs no activity, even the one it runs
// steps of (in the calling thread): what the driver writes, such as the answers of the
// services of the component, is the component's, not that activity's (D-161).
struct Driving(u64, Option<(String, String)>);

impl Driving {
    fn enter() -> Self {
        let current = CURRENT.with(|c| c.replace(0));
        Driving(current, AMONG_SEVERAL.with(|a| a.borrow_mut().take()))
    }
}

impl Drop for Driving {
    fn drop(&mut self) {
        CURRENT.with(|c| c.set(self.0));
        let among = self.1.take();
        AMONG_SEVERAL.with(|a| *a.borrow_mut() = among);
    }
}

// Whether `fqn` is the full name of the node `node` of `namespace`, nothing reserved: on the
// way of every write of an output that no activity owns.
fn is_fqn_of(fqn: &str, namespace: &str, node: &str) -> bool {
    let Some(rest) = fqn.strip_prefix(namespace.trim_end_matches('/')) else { return false };
    rest.strip_prefix('/') == Some(node)
}

/// Whether this thread may write an output of `node` that no activity owns: not from an
/// activity of that component while it runs several (D-161), which must name it.
pub(crate) fn may_write_unowned(namespace: &str, node: &str, topic: &str) -> Result<(), Error> {
    AMONG_SEVERAL.with(|among| match &*among.borrow() {
        Some((component, activity)) if is_fqn_of(component, namespace, node) => Err(Error::Activity {
            port: topic.to_string(),
            what: format!(
                "written by activity '{activity}', and {component} runs several activities: the activity that writes it names it (Activity::owns)"
            ),
        }),
        _ => Ok(()),
    })
}

type Steps<'a> = Box<dyn FnMut(&mut Cycle) -> Result<RunReport, Error> + Send + 'a>;

/// One way a component runs: a schedule of its own (rate, deadline, real time, processor),
/// its ports, and a step. Made with [`Component::activity`], given a step with
/// [`Activity::step`], and run with the others of its component by [`run`].
pub struct Activity<'a> {
    owner: Arc<Owner>,
    // Its line in `crom ps`: `/component:name`.
    label: String,
    engine: Engine<'a>,
    // The component's own way of running, made by `Component::schedule` (D-174).
    declared: bool,
}

// How an activity runs (D-161): one step by its clock in a cycle of its own, or a chain of
// one step, which also wakes on data.
enum Engine<'a> {
    // Made, still without its step.
    Waiting(Box<Cycle>, Schedule),
    // Given its step: built when the run starts, as a cycle of its own or as a step of a
    // chain, as the run says where it runs.
    Ready(Ready<'a>),
    // Between two of the above, while its step is given.
    Moving,
}

// An activity with its step, waiting for the run to say how it runs.
struct Ready<'a> {
    cycle: Box<Cycle>,
    build: Build<'a>,
    schedule: Schedule,
    // On data, requests or triggers: it runs as a chain of one step, wherever it runs.
    woken: bool,
    // The triggers it raises and runs on, for what the run checks first.
    raises: Vec<crate::Trigger>,
    on: Vec<crate::Trigger>,
    // The code for the transitions of its component, when its cycle drives them (D-174).
    code: Option<OnTransition>,
}

// The code of a component for its transitions, as the cycle that drives them calls it.
pub(crate) type OnTransition = Box<dyn FnMut(Transition) -> Result<(), Error> + Send>;

// Builds an activity of its cycle as a cycle of its own (`false`) or as a step of a chain
// (`true`), with the code for the transitions it drives, if it drives them.
type Build<'a> = Box<dyn FnOnce(Box<Cycle>, bool, Option<OnTransition>) -> Built<'a> + Send + 'a>;

// What an activity is built as.
enum Built<'a> {
    Direct(Box<Cycle>, Steps<'a>),
    Stage(Box<dyn Stage + Send + 'a>),
}

impl std::fmt::Debug for Activity<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let step = !matches!(self.engine, Engine::Waiting(..) | Engine::Moving);
        f.debug_struct("Activity").field("name", &self.owner.name).field("step", &step).finish()
    }
}

impl<'a> Activity<'a> {
    /// Its name, as `crom ps` shows it after the component (`/component:name`).
    pub fn name(&self) -> &str {
        &self.owner.name
    }

    /// Its line in `crom ps`: `/component:name`, or `/component` for the schedule the
    /// component declares (D-174).
    pub fn label(&self) -> &str {
        &self.label
    }

    // Whether it is of the component called `fqn`.
    fn is_of(&self, fqn: &str) -> bool {
        crom_core::names::Activity::component_of(&self.label) == fqn
    }

    /// Who it is, for what it shares with other activities ([`crate::Guarded`]).
    pub fn owner(&self) -> &Arc<Owner> {
        &self.owner
    }

    /// The step of this activity and the ports it works with. The ports become the
    /// activity's: while it runs, its outputs are written from its step only
    /// ([`Error::Activity`] otherwise), and the inputs show, during each step, what their
    /// topics held when its cycle began.
    pub fn step<P, F>(&mut self, mut ports: P, mut step: F) -> Result<&mut Self, Error>
    where
        P: Ports + Send + 'a,
        F: FnMut(&Ctx<'_>, &mut P) -> Result<(), Error> + Send + 'a,
    {
        let (mut cycle, schedule) = match std::mem::replace(&mut self.engine, Engine::Moving) {
            Engine::Waiting(cycle, schedule) => (cycle, schedule),
            other => {
                self.engine = other;
                return Err(Error::Cycle { name: self.label.clone(), reason: "it already has a step".into() });
            }
        };
        // No clock and nothing that wakes it: it would never run. Said before its ports are
        // taken.
        if !schedule.has_clock() && schedule.data_wake().is_none() && cycle.triggers().1.is_empty() {
            self.engine = Engine::Waiting(cycle, schedule);
            return Err(Error::Cycle {
                name: self.label.clone(),
                reason: "it has no clock and nothing wakes it: say on_new_data, on_request or a trigger it runs on"
                    .into(),
            });
        }
        let mut failure = None;
        ports.each(&mut |port| {
            if let Err(e) = port.adopt(&self.owner) {
                failure.get_or_insert(e);
            }
        });
        if let Some(e) = failure {
            self.engine = Engine::Waiting(cycle, schedule);
            return Err(e);
        }
        cycle.own(&mut ports);
        // On data, requests or triggers too: a chain of one step; by its clock only: direct,
        // unless it runs in the calling thread, as a step of the chain of that thread.
        let (raises, on) = (cycle.triggers().0.to_vec(), cycle.triggers().1.to_vec());
        // With a rate it asks for, it runs as a chain of one step too: a chain asks rates.
        let wake = match schedule.data_wake() {
            None if !on.is_empty() || cycle.asks_rates() => {
                Some(crate::run::Wake { inputs: false, requests: false, at_most: schedule.at_most_gap() })
            }
            wake => wake,
        };
        let build: Build<'a> =
            Box::new(move |mut cycle: Box<Cycle>, as_stage: bool, mut code: Option<OnTransition>| {
                if !as_stage {
                    return Built::Direct(
                        cycle,
                        Box::new(move |cycle: &mut Cycle| cycle.run_steps(&mut ports, &mut step, code.as_mut())),
                    );
                }
                if let Some(wake) = wake {
                    if wake.inputs {
                        cycle.on_new_data();
                    }
                    if wake.requests {
                        cycle.on_request();
                    }
                    if let Some(gap) = wake.at_most {
                        cycle.at_most_every(gap);
                    }
                }
                // Its cycles are counted on it (max_cycles): its whole only keeps time
                // (`Cycle::pace_alone`).
                Built::Stage(Box::new(crate::run::StageOf::new(
                    *cycle,
                    ports,
                    move |event: Event<'_, '_>, ports: &mut P| match event {
                        Event::Step(ctx) => step(ctx, ports),
                        Event::Transition(transition) => code.as_mut().map_or(Ok(()), |code| code(transition)),
                    },
                )))
            });
        self.engine = Engine::Ready(Ready { cycle, build, schedule, woken: wake.is_some(), raises, on, code: None });
        Ok(self)
    }
}

impl Activity<'static> {
    // The same activity, for a run whose other activities borrow for less long: what a
    // component keeps runs with what the run is given.
    fn for_less_long<'b>(self) -> Activity<'b> {
        let engine = match self.engine {
            Engine::Waiting(cycle, schedule) => Engine::Waiting(cycle, schedule),
            Engine::Moving => Engine::Moving,
            Engine::Ready(Ready { cycle, build, schedule, woken, raises, on, code }) => Engine::Ready(Ready {
                cycle,
                build: Box::new(move |cycle, as_stage, code| match build(cycle, as_stage, code) {
                    Built::Direct(cycle, steps) => Built::Direct(cycle, steps),
                    Built::Stage(stage) => Built::Stage(stage),
                }),
                schedule,
                woken,
                raises,
                on,
                code,
            }),
        };
        Activity { owner: self.owner, label: self.label, engine, declared: self.declared }
    }
}

impl Activity<'_> {
    /// Makes `ports` this activity's own without handing them to its step (D-161): the
    /// outputs it writes and the inputs it reads that the step reaches otherwise (as members
    /// of a class). A component that runs several activities refuses a write of an output
    /// that none of them owns; a real-time one prepares all of its own.
    pub fn owns<P: Ports>(&mut self, ports: &mut P) -> Result<&mut Self, Error> {
        let mut failure = None;
        ports.each(&mut |port| {
            if let Err(e) = port.adopt(&self.owner) {
                failure.get_or_insert(e);
            }
        });
        if let Some(e) = failure {
            return Err(e);
        }
        if let Engine::Waiting(cycle, _) = &mut self.engine {
            cycle.own(ports);
        }
        Ok(self)
    }

    /// Its rate in hertz, asked each time its component becomes active (D-147, D-161): what
    /// its configuration says, never more often than its schedule, which is the most often
    /// it may run. Said before its step is given.
    pub fn hz_from(&mut self, rate: impl FnMut() -> f64 + Send + 'static) -> Result<&mut Self, Error> {
        self.rates_from(Some(crate::run::RateFn::new(rate)), None)
    }

    /// Its rate and the most often it runs for data or triggers, as functions asked when its
    /// component becomes active, for the C interface ([`Activity::hz_from`]).
    #[doc(hidden)]
    pub fn rates_from(
        &mut self,
        own: Option<crate::run::RateFn>,
        most: Option<crate::run::RateFn>,
    ) -> Result<&mut Self, Error> {
        match &mut self.engine {
            Engine::Waiting(cycle, _) => {
                cycle.rates_from(own, most);
                Ok(self)
            }
            _ => Err(Error::Cycle { name: self.label.clone(), reason: "its rate is said before its step".into() }),
        }
    }

    /// It also runs as soon as `trigger`, a trigger of its component
    /// ([`Component::trigger`]), is raised by another activity or step, in whatever thread
    /// (D-161): between the cycles of its clock, at most as often as its schedule's
    /// `at_most` says. Said before its step is given.
    pub fn on(&mut self, trigger: &crate::Trigger) -> Result<&mut Self, Error> {
        self.waiting_cycle(trigger)?.on(trigger);
        Ok(self)
    }

    /// Its step may raise `trigger`, a trigger of its component ([`Component::trigger`]):
    /// the activities and steps that run on it wake (D-161). Said before its step is given.
    pub fn raises(&mut self, trigger: &crate::Trigger) -> Result<&mut Self, Error> {
        self.waiting_cycle(trigger)?.raises(trigger);
        Ok(self)
    }

    /// It also runs as soon as one of `ports`, inputs it does not own, has new data (D-162):
    /// they go on being read wherever the program keeps them, and the activity follows them
    /// when they move to another topic. Said before its step is given.
    pub fn on_new_data_of(&mut self, ports: &[&dyn crate::InputPort]) -> Result<&mut Self, Error> {
        let trigger = crate::trigger::on_ports(&format!("{}:data_of", self.label), ports)?;
        self.on_data(&trigger)
    }

    /// It also runs as soon as one of `topics` has new data, by name, without reading them
    /// (D-161): a topic another part of the program reads, or nobody. Said before its step is
    /// given.
    pub fn on_topics(&mut self, topics: &[&str]) -> Result<&mut Self, Error> {
        let trigger = crate::trigger::on_topics(&format!("{}:topics", self.label), topics)?;
        self.on_data(&trigger)
    }

    // Listens to a trigger by data of its own, while it has no step yet.
    fn on_data(&mut self, trigger: &crate::Trigger) -> Result<&mut Self, Error> {
        match &mut self.engine {
            Engine::Waiting(cycle, _) => {
                cycle.on(trigger);
                Ok(self)
            }
            _ => Err(Error::Cycle { name: self.label.clone(), reason: "what wakes it is said before its step".into() }),
        }
    }

    // Its cycle, while it has no step yet, for a shared trigger.
    fn waiting_cycle(&mut self, trigger: &crate::Trigger) -> Result<&mut Cycle, Error> {
        if !trigger.is_shared() {
            return Err(Error::Cycle {
                name: self.label.clone(),
                reason: format!(
                    "the trigger '{}' is of a sequence: an activity uses triggers of its component (Component::trigger)",
                    trigger.name()
                ),
            });
        }
        match &mut self.engine {
            Engine::Waiting(cycle, _) => Ok(cycle),
            _ => Err(Error::Cycle {
                name: self.label.clone(),
                reason: "its triggers are said before its step is given".into(),
            }),
        }
    }

    // Made of its cycle, waiting for its step.
    fn waiting(name: &str, cycle: Cycle, schedule: Schedule) -> Self {
        let label = cycle.label().to_string();
        let component = label.split_once(':').map_or(label.as_str(), |(c, _)| c).to_string();
        let mut owner = Owner::new(name, Described::Cycle(cycle.described()));
        if let Some(only) = Arc::get_mut(&mut owner) {
            only.of = Some((component, label));
        }
        Activity {
            owner,
            label: cycle.label().to_string(),
            engine: Engine::Waiting(Box::new(cycle), schedule),
            declared: false,
        }
    }
}

impl<S: Source> Component<S> {
    /// A trigger of this component, between its activities and the steps of chains that
    /// are of it, each in its own thread (D-161): one raises it in its step
    /// ([`Activity::raises`], [`StageSetup::raises`]) and the others that run on it
    /// ([`Activity::on`], [`StageSetup::on`]) wake at once, wherever they wait. A run checks
    /// that each one is raised by someone and run on by someone. Raising it costs one atomic
    /// add, and a wake only while a listener sleeps.
    pub fn trigger(&self, name: &str) -> Result<crate::Trigger, Error> {
        if name.is_empty() || !name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_') {
            return Err(Error::Argument(format!("{name:?} is not a name for a trigger: letters, digits and '_'")));
        }
        Ok(crate::Trigger::shared(name))
    }

    /// A guarded state of this component (D-98, D-161): large state its activities and the
    /// steps of chains that are of it share, reached only inside [`crate::Guarded::with`],
    /// behind a lock with priority inheritance. A run of the component
    /// ([`run`]) shares it among them when it starts: the program lists no
    /// users. Before and after a run, any thread may use it.
    pub fn guarded<T: Send + std::fmt::Debug + 'static>(
        &self,
        name: &str,
        value: T,
    ) -> Result<crate::Guarded<T>, Error> {
        let guarded = crate::Guarded::new(name, value, &[])?;
        self.uses(&guarded);
        Ok(guarded)
    }

    /// This component uses `guarded` too, made by another component ([`Component::guarded`])
    /// or by nobody ([`crate::Guarded::new`] with no users): a run shares it among the
    /// activities and the chains with a step of every component of the run that uses it, so
    /// a state shared by several components is declared in full and `crom check` knows each
    /// of its holders. Said again, nothing changes. Before the run: from its start, while they
    /// run, only they may use it.
    pub fn uses<T: Send + std::fmt::Debug + 'static>(&self, guarded: &crate::Guarded<T>) {
        self.add_guarded(Box::new(guarded.clone()));
    }

    /// Keeps `activity`, made of this component and given its step, until a run of the
    /// component ([`run`]) takes it with every other activity it keeps, in the
    /// order they were kept (D-161): the run needs no list of them.
    pub fn keep(&self, activity: Activity<'static>) -> Result<(), Error> {
        self.keep_shared(activity).map(|_| ())
    }

    /// Keeps `activity`, made of this component, with or without its step yet, giving the
    /// place it is kept in: the C interface, which may give it its step later (through that
    /// place) and empties it when the activity is destroyed. A run refuses one without a step.
    #[doc(hidden)]
    pub fn keep_made(&self, activity: Activity<'static>) -> Result<crate::component::KeptActivity, Error> {
        let fqn = crom_core::names::node_fqn(self.namespace(), self.name())?;
        if !activity.is_of(&fqn) {
            return Err(Error::Argument(format!(
                "activity {} is not of {fqn}: a component keeps only its own activities",
                activity.label
            )));
        }
        Ok(self.keep_activity(activity))
    }

    /// Like [`Component::keep`], giving the place it is kept in, which its maker may empty
    /// before a run takes it (the C interface, when the activity is destroyed).
    #[doc(hidden)]
    pub fn keep_shared(&self, activity: Activity<'static>) -> Result<crate::component::KeptActivity, Error> {
        let fqn = crom_core::names::node_fqn(self.namespace(), self.name())?;
        if !activity.is_of(&fqn) {
            return Err(Error::Argument(format!(
                "activity {} is not of {fqn}: a component keeps only its own activities",
                activity.label
            )));
        }
        if matches!(activity.engine, Engine::Waiting(..)) {
            return Err(Error::Cycle {
                name: activity.label.clone(),
                reason: "it has no step: give it its step before the component keeps it".into(),
            });
        }
        Ok(self.keep_activity(activity))
    }

    /// An activity of this component, named with letters, digits and `_`: its line in
    /// `crom ps` is `/component:name`. It follows the life cycle of the component, which
    /// [`run`] drives: its step runs while the component is active.
    pub fn activity<'a>(&self, name: &str, schedule: Schedule) -> Result<Activity<'a>, Error> {
        let cycle = Cycle::for_component_as(self, name, schedule.managed(false).handle_signals(false))?;
        Ok(Activity::waiting(name, cycle, schedule))
    }

    /// How this component runs, when it runs in one way (D-174): an [`Activity`], given its
    /// step as any other, that is the component's one cycle (`/component`): in a run it drives
    /// the life cycle of the component itself, between its steps, with its code
    /// ([`Component::on_transition`]); `crom ps`, `crom check`, an order of the system file and
    /// the trace see one cycle. [`run`] runs it, in the calling thread when it is the only one.
    /// A component that declares its schedule and also has activities is refused by the run:
    /// its step is then one more activity. Its schedule's `lifecycle_services` says whether the
    /// component offers the services of a managed node; the run takes the signals, as any run.
    ///
    /// ```no_run
    /// # fn main() -> Result<(), crom::Error> {
    /// let talker = crom::Component::new("talker")?;
    /// let mut talk = talker.schedule(crom::hz(2.0))?;
    /// talk.step((), |ctx, ()| {
    ///     println!("cycle {}", ctx.number());
    ///     Ok(())
    /// })?;
    /// crom::run(&[&talker], vec![talk], vec![])?;
    /// # Ok(()) }
    /// ```
    pub fn schedule<'a>(&self, schedule: Schedule) -> Result<Activity<'a>, Error> {
        if self.cycles().lock().unwrap_or_else(PoisonError::into_inner).contains("") {
            return Err(Error::Cycle {
                name: crom_core::names::node_fqn(self.namespace(), self.name())?,
                reason: "it already has a schedule (or a main cycle): a component says once how it runs".into(),
            });
        }
        // Its main cycle, `/component`: it drives the life cycle of the component in a run.
        let cycle = Cycle::declared_for(self, schedule.handle_signals(false))?;
        let mut made = Activity::waiting(self.name(), cycle, schedule);
        made.declared = true;
        Ok(made)
    }
}

/// Several components that run one after the other, in a fixed order, in every cycle, in
/// a thread CROM makes: a [`Sequence`] that [`run`] runs next to the activities, with
/// the same life cycle, barrier and end. What a chain is given becomes its own, as for an
/// activity.
pub struct Chain<'a> {
    owner: Arc<Owner>,
    schedule: Schedule,
    stages: Vec<(String, StageSetup, MakeSendStage<'a>)>,
    triggers: Vec<crate::Trigger>,
}

impl std::fmt::Debug for Chain<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Chain").field("name", &self.owner.name).field("stages", &self.stages.len()).finish()
    }
}

impl<'a> Chain<'a> {
    /// A chain called `name` (what errors say) with the rate, deadline and real time of
    /// `schedule`.
    pub fn new(name: &str, schedule: Schedule) -> Self {
        Chain {
            owner: Owner::new(name, Described::Chain(name.to_string())),
            schedule,
            stages: Vec::new(),
            triggers: Vec::new(),
        }
    }

    /// A trigger of this chain, as [`Sequence::trigger`]: a stage raises it in its step and
    /// the stages after it that listen to it run in that same cycle.
    pub fn trigger(&mut self, name: &str) -> crate::Trigger {
        let trigger = crate::Trigger::new(name);
        self.triggers.push(trigger.clone());
        trigger
    }

    /// A trigger of this chain raised by the core when new data comes on `topics`, as
    /// [`Sequence::trigger_on`]: the chain wakes up for the stages that listen to it (D-156).
    pub fn trigger_on(&mut self, name: &str, topics: &[&str]) -> Result<crate::DataTrigger, crate::Error> {
        let trigger = crate::trigger::on_topics(name, topics)?;
        self.triggers.push(trigger.clone());
        Ok(crate::DataTrigger::new(trigger))
    }

    /// A trigger of this chain raised by the core when new data comes on what `ports` read,
    /// as [`crate::Sequence::trigger_on_ports`]: it follows them when they move, and does not
    /// own them (D-162).
    ///
    /// ```ignore
    /// let sensor_data = rt.trigger_on_ports("sensor_data", &[&scan, &imu])?;
    /// rt.add(&sensors, (), move |_, _| { /* reads scan and imu where they are */ Ok(()) })?.on(&sensor_data);
    /// ```
    pub fn trigger_on_ports(
        &mut self,
        name: &str,
        ports: &[&dyn crate::InputPort],
    ) -> Result<crate::DataTrigger, crate::Error> {
        let trigger = crate::trigger::on_ports(name, ports)?;
        self.triggers.push(trigger.clone());
        Ok(crate::DataTrigger::new(trigger))
    }

    /// Who it is, for what it shares with other activities ([`crate::Guarded`]).
    pub fn owner(&self) -> &Arc<Owner> {
        &self.owner
    }

    /// Its name.
    pub fn name(&self) -> &str {
        &self.owner.name
    }

    /// Its schedule.
    pub fn schedule(&self) -> Schedule {
        self.schedule
    }

    /// Runs it in this thread until it is told to stop, as [`Sequence::run`] does, with
    /// what it was given as its own.
    pub fn run_alone(self) -> Result<ChainReport, Error> {
        let Chain { owner, schedule, stages, triggers } = self;
        let _running = Running::enter(&owner);
        // Alone, a chain is a sequence: it belongs to no run.
        Sequence::from_chain(stages, triggers).run_until(schedule, None, None)
    }

    /// Adds a component at the end of the chain, as [`Sequence::add`] does.
    pub fn add<S, P, F>(&mut self, component: &'a Component<S>, ports: P, mut step: F) -> Result<&mut StageSetup, Error>
    where
        S: Source + Send + Sync,
        P: Ports + Send + 'a,
        F: FnMut(&Ctx<'_>, &mut P) -> Result<(), Error> + Send + 'a,
    {
        self.push(component, ports, false, move |event, ports: &mut P| match event {
            Event::Step(ctx) => step(ctx, ports),
            Event::Transition(_) => Ok(()),
        })
    }

    /// Like [`Chain::add`], with code for the transitions, as [`Sequence::add_managed`].
    pub fn add_managed<S, P, F>(
        &mut self,
        component: &'a Component<S>,
        ports: P,
        on_event: F,
    ) -> Result<&mut StageSetup, Error>
    where
        S: Source + Send + Sync,
        P: Ports + Send + 'a,
        F: FnMut(Event<'_, '_>, &mut P) -> Result<(), Error> + Send + 'a,
    {
        self.push(component, ports, true, on_event)
    }

    /// Adds a stage made of `cycle`, which the caller made (the bindings to other
    /// languages), as [`Sequence::add_cycle`].
    #[doc(hidden)]
    pub fn add_cycle<P, F>(&mut self, name: &str, cycle: Cycle, mut ports: P, on_event: F) -> Result<(), Error>
    where
        P: Ports + Send + 'a,
        F: FnMut(Event<'_, '_>, &mut P) -> Result<(), Error> + Send + 'a,
    {
        self.adopt(&mut ports)?;
        self.owner.has_step_of(crom_core::names::Activity::component_of(name));
        let stage = crate::run::StageOf::new(cycle, ports, on_event);
        let make: MakeSendStage<'a> =
            Box::new(move |_: Schedule, _: &mut StageSetup| Ok(Box::new(stage) as Box<dyn Stage + Send + 'a>));
        self.stages.push((name.to_string(), StageSetup::default(), make));
        Ok(())
    }

    fn adopt<P: Ports>(&self, ports: &mut P) -> Result<(), Error> {
        let mut failure = None;
        ports.each(&mut |port| {
            if let Err(e) = port.adopt(&self.owner) {
                failure.get_or_insert(e);
            }
        });
        failure.map_or(Ok(()), Err)
    }

    fn push<S, P, F>(
        &mut self,
        component: &'a Component<S>,
        mut ports: P,
        managed: bool,
        on_event: F,
    ) -> Result<&mut StageSetup, Error>
    where
        S: Source + Send + Sync,
        P: Ports + Send + 'a,
        F: FnMut(Event<'_, '_>, &mut P) -> Result<(), Error> + Send + 'a,
    {
        self.adopt(&mut ports)?;
        let name = crom_core::names::node_fqn(component.namespace(), component.name())?;
        self.owner.has_step_of(&name);
        let make = stage_maker(component, name.clone(), ports, managed, on_event);
        let make: MakeSendStage<'a> =
            Box::new(move |schedule, setup| Ok(make(schedule, setup)? as Box<dyn Stage + Send + 'a>));
        self.stages.push((name, StageSetup::default(), make));
        let last = self.stages.len() - 1;
        Ok(&mut self.stages[last].1)
    }
}

/// What a run of activities and chains did: one report per activity and one per chain, in
/// the order they were given.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Reports {
    /// Each activity.
    pub activities: Vec<RunReport>,
    /// Each chain.
    pub chains: Vec<ChainReport>,
}

/// How often the thread that drives the life cycle looks at what is asked from outside.
const DRIVE_PERIOD: Duration = Duration::from_millis(10);

/// The cycles that drive the life cycle of `component` in a run: what [`drive`] needs.
#[doc(hidden)]
pub fn driver<S: Source>(component: &Component<S>, start: State) -> Result<Cycle, Error> {
    driver_every(component, start, DRIVE_PERIOD, true)
}

// The same, at the pace of what runs in the calling thread (D-161); `managed` when the
// component has code for its transitions: only then is it told of them, and only then (or
// when it does not start active) it offers the services of a managed node of ROS 2 (D-136).
fn driver_every<S: Source>(
    component: &Component<S>,
    start: State,
    period: Duration,
    managed: bool,
) -> Result<Cycle, Error> {
    if component.cycles().lock().unwrap_or_else(PoisonError::into_inner).contains("") {
        return Err(Error::Cycle {
            name: crom_core::names::node_fqn(component.namespace(), component.name())?,
            reason: "it declares its schedule, which drives its life cycle: run it with the component (crom::run)"
                .into(),
        });
    }
    let schedule = Schedule::every(period).managed(managed).start_in(start);
    let mut cycle = Cycle::for_component(component, schedule)?;
    cycle.drives_only();
    Ok(cycle)
}

// An activity of a run, built, with its label and the triggers it raises and runs on.
type ReadyWork<'a, 'l> = (String, Work<'a, 'l>, (Vec<crate::Trigger>, Vec<crate::Trigger>));

// What one thread of a run does: an activity, or a chain (each with the lifetime of what it
// was given: a chain does not let its own change).
enum Work<'a, 'l> {
    // All move boxed: a cycle is large.
    Activity(Box<(Arc<Owner>, Cycle, Steps<'a>)>),
    Chain(Box<OneStep<'a>>),
    Steps(Box<Chain<'l>>),
}

// An activity run as a chain of one step (D-161).
struct OneStep<'a> {
    owner: Arc<Owner>,
    label: String,
    stage: Box<dyn Stage + Send + 'a>,
    // It runs in the calling thread (a run of one activity, or one that asks for it).
    here: bool,
}

// What it did.
enum Done {
    Activity(RunReport),
    Steps(ChainReport),
}

impl Work<'_, '_> {
    // The activity or chain it runs: its thread is called by its name.
    fn owner(&self) -> &Arc<Owner> {
        match self {
            Work::Activity(activity) => &activity.0,
            Work::Chain(one) => &one.owner,
            Work::Steps(chained) => &chained.owner,
        }
    }

    // Runs it in this thread until the run ends; `of` is the domain and the name of the
    // component that drives the run, under which a chain is traced as a whole.
    fn run(
        self,
        together: &Arc<AtomicBool>,
        origin: Instant,
        of: Option<(&crom_core::domain::Domain, &str)>,
    ) -> Result<Done, Error> {
        match self {
            Work::Activity(activity) => {
                let (owner, mut cycle, mut steps) = *activity;
                cycle.end_with(together);
                cycle.share_origin(origin);
                let _running = Running::enter(&owner);
                steps(&mut cycle).map(Done::Activity)
            }
            Work::Chain(one) => {
                let OneStep { owner, label, stage, .. } = *one;
                let _running = Running::enter(&owner);
                // The signals are for the thread that drives the run.
                let whole = stage.cycle().pace_alone(false);
                let make: MakeSendStage<'_> = Box::new(move |_: Schedule, _: &mut StageSetup| Ok(stage));
                let done = Sequence::from_chain(vec![(label.clone(), StageSetup::default(), make)], Vec::new())
                    .counted_from(origin)
                    .run_whole(whole, Some(together), None, Some(&label))?;
                Ok(Done::Activity(match done.stages.first() {
                    Some((_, step)) => RunReport::of_step(step, &done.whole),
                    None => done.whole,
                }))
            }
            Work::Steps(chained) => {
                let Chain { owner, schedule, stages, triggers } = *chained;
                let _running = Running::enter(&owner);
                // The signals are for the thread that drives the run.
                Sequence::from_chain(stages, triggers)
                    .counted_from(origin)
                    .run_until(
                        schedule.handle_signals(false),
                        Some(together),
                        Some(&crate::run::InChain { name: &owner.name, of }),
                    )
                    .map(Done::Steps)
            }
        }
    }
}

/// Runs activities and chains with `driver` looking after the life cycle in this thread:
/// what [`run_all`] does, for the bindings to other languages, which make the driver
/// themselves ([`driver`]).
#[doc(hidden)]
pub fn drive(
    driver: Cycle,
    on_transition: impl FnMut(Transition) -> Result<(), Error>,
    activities: Vec<Activity<'_>>,
    chains: Vec<Chain<'_>>,
    loops: Vec<crate::EventLoop>,
) -> Result<Reports, Error> {
    let asks = |a: &Activity<'_>| matches!(&a.engine, Engine::Ready(r) if r.schedule.calls_in_thread());
    if activities.iter().any(asks) || chains.iter().any(|l| l.schedule.calls_in_thread()) {
        return Err(Error::Argument(
            "in_calling_thread is for a run of components (crom::run of components), whose drivers keep its pace"
                .into(),
        ));
    }
    let names = vec![driver.label().to_string()];
    drive_all(
        vec![Driver { cycle: driver, on_transition: Box::new(on_transition), ended: None }],
        names,
        activities,
        chains,
        loops,
    )
}

/// The main cycle of a component whose life cycle a run drives, and its code for the
/// transitions.
struct Driver<'c> {
    cycle: Cycle,
    on_transition: Box<dyn FnMut(Transition) -> Result<(), Error> + 'c>,
    // Why its life cycle ended the run, when it did.
    ended: Option<crate::Stop>,
}

// What a driver does in one cycle of the thread that drives the run.
enum Drove {
    On,
    Stopped,
}

impl Driver<'_> {
    // Makes `transition` with the code of its component: a user of what its cycles use.
    fn transition(&mut self, transition: Transition) {
        let accepted = {
            let _in = InTransitions::enter(self.cycle.label());
            crate::group::run_code(|| (self.on_transition)(transition))
        };
        self.cycle.transition_done(accepted);
    }

    // One cycle of the life cycle of its component within `whole` (several components):
    // its transitions are made, and a component finalized ends the run.
    fn once_within(&mut self, whole: &Cycle) -> Result<Drove, Error> {
        loop {
            match self.cycle.begin_within(whole, &mut ())? {
                Begin::Step(_) => {
                    self.cycle.end(&mut ());
                    return Ok(Drove::On);
                }
                Begin::Transition(transition) => self.transition(transition),
                Begin::Held(_) | Begin::Rest => return Ok(Drove::On),
                Begin::Stop(stop) => {
                    self.ended = Some(stop);
                    return Ok(Drove::Stopped);
                }
            }
        }
    }
}

/// Runs the activities and chains of `components`, each in a thread of its own, until one of
/// them ends or until SIGINT or SIGTERM (D-161). The calling thread drives the life cycle of
/// each component, from the state it says ([`Component::start_in`]) and with its code for the
/// transitions ([`Component::on_transition`]); a follower is driven by its leader, which must
/// be in the run too. A component finalized ends the run. A run with no activity and no chain
/// keeps the components alive (in the graph, answering their services) until it is ended.
pub fn run<S: Source>(
    components: &[&Component<S>],
    activities: Vec<Activity<'_>>,
    chains: Vec<Chain<'_>>,
) -> Result<Reports, Error> {
    let planned = plan_run(components, activities, chains)?;
    let (result, codes) = planned.run();
    codes.give_back(components);
    result
}

/// A run of components made ready (D-161): what the components had to give (their kept
/// activities, their start states and code for the transitions, the sharing of their
/// guarded states) was taken, and the run no longer needs them until their code is given
/// back. For the bindings, which hold their components behind a lock: see
/// [`run`].
#[doc(hidden)]
pub struct Planned<'a, 'l> {
    drivers: Vec<Driver<'static>>,
    names: Vec<String>,
    activities: Vec<Activity<'a>>,
    chains: Vec<Chain<'l>>,
    loops: Vec<crate::EventLoop>,
    codes: CodesBack,
}

impl std::fmt::Debug for Planned<'_, '_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Planned").field("components", &self.names).field("activities", &self.activities.len()).finish()
    }
}

/// The code for the transitions a run took from its components, to give back to them, in
/// the order they were given to the run, when it ends.
#[doc(hidden)]
#[derive(Default)]
pub struct CodesBack(Vec<Option<(HeldCode, bool)>>);

impl std::fmt::Debug for CodesBack {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CodesBack").field("components", &self.0.len()).finish()
    }
}

impl CodesBack {
    /// Gives each component its code back: `components` as they were given to the run.
    pub fn give_back<S: Source>(self, components: &[&Component<S>]) {
        for (component, taken) in components.iter().zip(self.0) {
            if let Some((code, true)) = taken {
                let code = code.lock().unwrap_or_else(PoisonError::into_inner).take();
                component.give_back_transition_code(code);
            }
        }
    }
}

impl Planned<'_, '_> {
    /// Runs it: see [`run`]. What it ends with, and the code to give back.
    pub fn run(self) -> (Result<Reports, Error>, CodesBack) {
        let Planned { drivers, names, activities, chains, loops, codes } = self;
        (drive_all(drivers, names, activities, chains, loops), codes)
    }
}

/// Makes a run of `components` ready: see [`Planned`].
#[doc(hidden)]
pub fn plan_run<'a, 'l, S: Source>(
    components: &[&Component<S>],
    activities: Vec<Activity<'a>>,
    chains: Vec<Chain<'l>>,
) -> Result<Planned<'a, 'l>, Error> {
    if components.is_empty() {
        return Err(Error::Argument("a run of components needs one at least".into()));
    }
    let mut names = Vec::with_capacity(components.len());
    for component in components {
        let name = crom_core::names::node_fqn(component.namespace(), component.name())?;
        if names.contains(&name) {
            return Err(Error::Argument(format!("component {name} is given twice to one run")));
        }
        names.push(name);
    }
    // A follower is driven with its leader: their life cycle is one.
    for (component, name) in components.iter().zip(&names) {
        let led = components.iter().any(|l| !l.follows() && Arc::ptr_eq(l.life(), component.life()));
        if component.follows() && !led {
            return Err(Error::Argument(format!(
                "component {name} follows a component that is not in the run: run its leader with it"
            )));
        }
    }
    // The main cycle of a component given to the run is its driver: a step of a chain cannot
    // be it too.
    for component in components.iter().filter(|c| !c.follows()) {
        let fqn = crom_core::names::node_fqn(component.namespace(), component.name())?;
        let unnamed =
            chains.iter().find(|c| c.stages.iter().any(|(name, setup, _)| *name == fqn && setup.cycle.is_none()));
        if let Some(chain) = unnamed {
            return Err(Error::Cycle {
                name: fqn,
                reason: format!(
                    "it is a step of chain '{}' and is also given to the run, which drives its life cycle with a main \
                     cycle of its own: name its cycle in the chain (`.cycle(\"name\")`), or give the run the chain only, \
                     without the component",
                    chain.owner.name
                ),
            });
        }
    }
    // What the components keep runs first, in the order they were kept; then what was given.
    let mut all: Vec<Activity<'a>> =
        components.iter().flat_map(|c| c.take_kept_activities()).map(Activity::for_less_long).collect();
    all.extend(activities);
    // One way to say how a component runs (D-174): its schedule, or activities.
    let mut declared = Vec::with_capacity(components.len());
    for (component, name) in components.iter().zip(&names) {
        let mine: Vec<usize> = (0..all.len()).filter(|i| all[*i].is_of(name)).collect();
        // Declared twice cannot be: it is the main cycle of the component (Component::schedule).
        let own = mine.iter().copied().find(|i| all[*i].declared);
        if own.is_some() && mine.len() > 1 {
            return Err(Error::Argument(format!(
                "component {name} declares its schedule and also has activities: make its step one more \
                 activity (activity(\"{}\", schedule, step)), one way to say how a component runs",
                component.name()
            )));
        }
        declared.push(own);
    }
    // A run of one activity runs it in this thread, as a run of a component does (D-161).
    if all.len() == 1 && chains.is_empty() {
        if let Some(Activity { engine: Engine::Ready(ready), .. }) = all.first_mut() {
            ready.schedule = ready.schedule.in_calling_thread();
        }
    }
    // What runs in this thread sets the pace of its drivers: a step of a chain is never
    // more often than its chain.
    let here = all
        .iter()
        .filter_map(|a| match &a.engine {
            Engine::Ready(r) if r.schedule.calls_in_thread() => Some(r.schedule.period()),
            _ => None,
        })
        .chain(chains.iter().filter(|l| l.schedule.calls_in_thread()).map(|l| l.schedule.period()))
        .max();
    let pace = here.map_or(DRIVE_PERIOD, |period| period.max(DRIVE_PERIOD));
    let mut drivers = Vec::with_capacity(components.len());
    let mut codes = CodesBack(Vec::with_capacity(components.len()));
    for (component, own) in components.iter().zip(declared) {
        if component.follows() {
            codes.0.push(None);
            continue;
        }
        let (start, code) = component.take_run_life();
        // Where this run takes it first: what a chain of the run waits for (D-183).
        component.life().set_start(start);
        let had = code.is_some();
        let code: HeldCode = Arc::new(Mutex::new(code));
        codes.0.push(Some((code.clone(), had)));
        // Its declared schedule drives its life cycle itself: one cycle, `/component` (D-174).
        let led = match own.map(|i| &mut all[i].engine) {
            Some(Engine::Ready(ready)) => ready.cycle.take_life(component, start, had).map(|()| {
                ready.code = Some(transition_code(code.clone()));
            }),
            // Without its step: the run says so.
            Some(_) => Ok(()),
            None => driver_every(component, start, pace, had).map(|cycle| {
                drivers.push(Driver { cycle, on_transition: transition_code(code.clone()), ended: None });
            }),
        };
        if let Err(e) = led {
            codes.give_back(components);
            return Err(e);
        }
    }
    // A component with several activities: an output none of them owns is written by none.
    for name in &names {
        let mine: Vec<&Activity<'_>> = all.iter().filter(|a| a.is_of(name)).collect();
        for activity in &mine {
            activity.owner.several.store(mine.len() > 1, Ordering::Release);
        }
    }
    // Who shares each guarded state: the activities, and the chains with a step, of every
    // component of the run that uses it (D-161), each once.
    type Shared<'o> = (Box<dyn crate::guarded::Sharing>, Vec<&'o Arc<Owner>>);
    let mut states: Vec<Shared<'_>> = Vec::new();
    for (component, name) in components.iter().zip(&names) {
        let mut users: Vec<&Arc<Owner>> = all.iter().filter(|a| a.is_of(name)).map(|a| &a.owner).collect();
        // A stage is named by its component, or by its cycle (`/c:rt`, as the C interface adds it).
        let of_it = |stage: &String| crom_core::names::Activity::component_of(stage) == name.as_str();
        users.extend(chains.iter().filter(|l| l.stages.iter().any(|(stage, _, _)| of_it(stage))).map(|l| &l.owner));
        for state in component.guarded_states() {
            let at = match states.iter().position(|(s, _)| s.key() == state.key()) {
                Some(at) => at,
                None => {
                    states.push((state, Vec::new()));
                    states.len() - 1
                }
            };
            for user in &users {
                if !states[at].1.iter().any(|u| Arc::ptr_eq(u, user)) {
                    states[at].1.push(user);
                }
            }
        }
    }
    for (state, users) in &states {
        if let Err(e) = state.share_among(users) {
            codes.give_back(components);
            return Err(e);
        }
    }
    // Their event loops (D-178), in the order they were made.
    let loops = components.iter().flat_map(|c| c.take_event_loops()).collect();
    Ok(Planned { drivers, names, activities: all, chains, loops, codes })
}

// The code of a component for its transitions while a run holds it.
pub(crate) type HeldCode = Arc<Mutex<Option<crate::component::TransitionCode>>>;

// That code as the cycle that drives the life cycle calls it.
fn transition_code(code: HeldCode) -> OnTransition {
    Box::new(move |transition| {
        let mut held = code.lock().unwrap_or_else(PoisonError::into_inner);
        // A panic is caught while the code is held: the lock is never left poisoned, and the
        // life cycle takes the component to its error processing (9.6).
        let Some(code) = held.as_mut() else { return Ok(()) };
        match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| code(transition))) {
            Ok(said) => said,
            Err(panic) => Err(Error::Argument(crate::group::panic_text(panic.as_ref()))),
        }
    })
}

// Runs activities and chains while `drivers` look after the life cycles in this thread;
// `names` are the components of the run, whose activities may be in it.
fn drive_all(
    mut drivers: Vec<Driver<'_>>,
    names: Vec<String>,
    activities: Vec<Activity<'_>>,
    chains: Vec<Chain<'_>>,
    loops: Vec<crate::EventLoop>,
) -> Result<Reports, Error> {
    // Each chain is traced as a whole under the first component of the run.
    let run_domain = drivers.first().and_then(|d| d.cycle.domain().cloned()).or_else(|| {
        activities.iter().find_map(|a| match &a.engine {
            Engine::Ready(r) => r.cycle.domain().cloned(),
            _ => None,
        })
    });
    // Each with its step: one without is an error, and the rest go on with theirs.
    let mut ready = Vec::with_capacity(activities.len());
    for Activity { owner, label, engine, .. } in activities {
        match engine {
            Engine::Ready(Ready { cycle, build, schedule, woken, raises, on, code }) => {
                let here = schedule.calls_in_thread();
                let work = match build(cycle, woken || here, code) {
                    Built::Direct(cycle, steps) => Work::Activity(Box::new((owner, *cycle, steps))),
                    Built::Stage(stage) => Work::Chain(Box::new(OneStep { owner, label: label.clone(), stage, here })),
                };
                ready.push((label, work, (raises, on)));
            }
            Engine::Waiting(..) | Engine::Moving => {
                return Err(Error::Cycle { name: label, reason: "it has no step".into() })
            }
        }
    }
    if let Some(empty) = chains.iter().find(|l| l.stages.is_empty()) {
        return Err(Error::Cycle { name: empty.owner.name.clone(), reason: "a chain with no steps".into() });
    }
    // An activity runs with the component it was made of: another one would drive a life
    // cycle that is not its own (the component of the process included, D-124).
    let owner = names.first().cloned().unwrap_or_default();
    let of_the_run =
        |label: &str| names.iter().any(|name| crom_core::names::Activity::component_of(label) == name.as_str());
    if let Some((stranger, ..)) = ready.iter().find(|(label, ..)| !of_the_run(label)) {
        let whose =
            if names.len() == 1 { owner.clone() } else { format!("the components of the run ({})", names.join(", ")) };
        return Err(Error::Argument(format!(
            "activity {stranger} is not of {whose}: it runs with the component it was made of"
        )));
    }
    check_shared_triggers(&ready, &chains)?;
    // What runs in this thread, if one activity or chain says so (D-161): at most one.
    let asking = ready.iter().filter(|(_, work, _)| matches!(work, Work::Chain(one) if one.here)).count()
        + chains.iter().filter(|l| l.schedule.calls_in_thread()).count();
    if asking > 1 {
        return Err(Error::Argument(format!(
            "{asking} activities or chains ask for the calling thread (in_calling_thread): at most one of a run"
        )));
    }
    let here_at = ready.iter().position(|(_, work, _)| matches!(work, Work::Chain(one) if one.here));
    let chain_here_at = chains.iter().position(|l| l.schedule.calls_in_thread());
    // Ends the run of everybody when dropped: when an activity ends, however it ends.
    struct Together(Arc<AtomicBool>);
    impl Drop for Together {
        fn drop(&mut self) {
            self.0.store(true, Ordering::SeqCst);
        }
    }
    let together = Arc::new(AtomicBool::new(false));
    for driver in &mut drivers {
        driver.cycle.end_with(&together);
        driver.cycle.set_role("drives the life cycle");
        // This thread drives them all: known before the first transition of any (D-180).
        driver.cycle.works_here();
    }
    // Several components: one cycle of this thread drives each of them in turn.
    let mut whole = if drivers.len() > 1 {
        let mut whole = Cycle::new(Schedule::every(DRIVE_PERIOD))?;
        whole.end_with(&together);
        for driver in &drivers {
            whole.lead(&driver.cycle);
        }
        Some(whole)
    } else {
        None
    };
    let run_domain = run_domain.as_ref();
    let run_owner = owner.as_str();
    let activity_count = ready.len();
    let chain_count = chains.len();
    let mut ready: Vec<Option<Work<'_, '_>>> = ready.into_iter().map(|(_, work, _)| Some(work)).collect();
    let mut chains: Vec<Option<Chain<'_>>> = chains.into_iter().map(Some).collect();
    let here = match (here_at, chain_here_at) {
        (Some(i), _) => ready[i].take().map(Here::Work),
        (None, Some(i)) => chains[i].take().map(|l| Here::Steps(Box::new(l))),
        _ => None,
    };
    // Every activity and chain of the run is taken by it from now (D-179): its guarded states
    // are its own also in the first transitions, before its thread runs.
    struct Taken(Vec<Arc<Owner>>);
    impl Drop for Taken {
        fn drop(&mut self) {
            for owner in &self.0 {
                owner.taken.store(false, Ordering::Release);
            }
        }
    }
    let mut owners: Vec<Arc<Owner>> = ready.iter().flatten().map(|w| w.owner().clone()).collect();
    owners.extend(chains.iter().flatten().map(|c| c.owner.clone()));
    match &here {
        Some(Here::Work(w)) => owners.push(w.owner().clone()),
        Some(Here::Steps(c)) => owners.push(c.owner.clone()),
        None => {}
    }
    for owner in &owners {
        owner.taken.store(true, Ordering::Release);
    }
    let _taken = Taken(owners);
    let gate = Gate::default();
    std::thread::scope(|threads| {
        // One thread per piece of work, activities first and then chains, in the order given;
        // what runs here keeps its place in the reports.
        let work = ready.into_iter().enumerate().filter_map(|(i, w)| w.map(|w| (Some(i), None, w))).chain(
            chains.into_iter().enumerate().filter_map(|(i, l)| l.map(|l| (None, Some(i), Work::Steps(Box::new(l))))),
        );
        // Every thread is made, and says it is there, before any of them is let go (D-168):
        // a thread that cannot be made ends the run with an error, and those already made end
        // without running anything.
        let mut handles = Vec::new();
        let mut unmade = None;
        for (made, (a, l, work)) in work.enumerate() {
            let name = work.owner().name().to_string();
            let (together, gate) = (together.clone(), &gate);
            let body = move || {
                // However it ends, a panic included, the others are told (D-118).
                let _together = Together(together.clone());
                let Some(origin) = gate.arrive() else {
                    return Ok(None);
                };
                work.run(&together, origin, run_domain.map(|domain| (domain, run_owner))).map(Some)
            };
            match make_thread(threads, made, &name, body) {
                Ok(handle) => handles.push((a, l, handle)),
                Err(e) => {
                    unmade = Some(Error::Io(std::io::Error::new(
                        e.kind(),
                        format!("cannot make the thread of activity or chain {}: {e}", made + 1),
                    )));
                    break;
                }
            }
        }
        if unmade.is_none() && !gate.all_arrived(handles.len(), THREADS_READY_WITHIN) {
            unmade = Some(Error::Io(std::io::Error::other(format!(
                "the threads of the run were not all running within {} s",
                THREADS_READY_WITHIN.as_secs()
            ))));
        }
        gate.release(unmade.is_none());
        if let Some(e) = unmade {
            together.store(true, Ordering::SeqCst);
            for (_, _, handle) in handles {
                if let Err(panic) = handle.join() {
                    std::panic::resume_unwind(panic);
                }
            }
            return Err(e);
        }
        // The event loops (D-178), once every activity goes: they follow no life cycle.
        let (loops, unmade) = crate::event_loop::start(threads, loops, &together);
        if let Some(e) = unmade {
            together.store(true, Ordering::SeqCst);
            crate::event_loop::stop(loops);
            for (_, _, handle) in handles {
                if let Err(panic) = handle.join() {
                    std::panic::resume_unwind(panic);
                }
            }
            return Err(e);
        }
        // This thread drives the life cycles: nothing else, so a transition never waits for
        // a step of its own; or, with the activity or chain that runs here, between its steps.
        let mut here_done = None;
        let here_ran = here.is_some();
        let driven = match (here, whole.as_mut()) {
            (Some(here), _) => {
                let origin = gate.origin().unwrap_or_else(Instant::now);
                match drive_here(here, &mut drivers, &together, origin, run_domain.map(|domain| (domain, run_owner))) {
                    Ok(done) => {
                        here_done = Some(done);
                        Ok(())
                    }
                    Err(e) => Err(e),
                }
            }
            // One component: its main cycle drives it.
            (None, None) => drivers.first_mut().map_or(Ok(()), drive_one),
            (None, Some(whole)) => drive_several(whole, &mut drivers),
        };
        // With nothing in this thread, each declared schedule drives its own component in its
        // thread (D-174): the run ends when one of them ends, as each thread says as it ends.
        if !drivers.is_empty() || here_ran {
            together.store(true, Ordering::SeqCst);
        }
        let mut first = driven.err();
        let mut activities: Vec<Option<RunReport>> = vec![None; activity_count];
        let mut chained: Vec<Option<ChainReport>> = vec![None; chain_count];
        match here_done {
            Some(Done::Activity(report)) => activities[here_at.unwrap_or(0)] = Some(report),
            Some(Done::Steps(report)) => chained[chain_here_at.unwrap_or(0)] = Some(report),
            None => {}
        }
        let mut panicked = None;
        for (a, l, handle) in handles {
            match handle.join() {
                Ok(Ok(Some(Done::Activity(report)))) => activities[a.unwrap_or(0)] = Some(report),
                Ok(Ok(Some(Done::Steps(report)))) => chained[l.unwrap_or(0)] = Some(report),
                Ok(Ok(None)) => {}
                Ok(Err(e)) => {
                    first.get_or_insert(e);
                }
                Err(panic) => {
                    panicked.get_or_insert(panic);
                }
            }
        }
        // The activities stopped: then the event loops, asked to stop and waited for.
        if let Some(e) = crate::event_loop::stop(loops) {
            first.get_or_insert(e);
        }
        if let Some(panic) = panicked {
            std::panic::resume_unwind(panic);
        }
        match first {
            Some(e) => Err(e),
            None => Ok(Reports {
                activities: activities.into_iter().flatten().collect(),
                chains: chained.into_iter().flatten().collect(),
            }),
        }
    })
}

/// How long the threads of a run may take to be all running before it gives up (D-168).
const THREADS_READY_WITHIN: Duration = Duration::from_secs(5);

// Where the threads of a run wait until all of them were made: how many are there, and
// whether they go (`Some(true)`) or end without running anything (`Some(false)`). Counters
// only: nothing can be seen half done after a panic.
#[derive(Default)]
struct Gate {
    state: Mutex<(usize, Option<bool>, Option<Instant>)>,
    moved: std::sync::Condvar,
}

impl Gate {
    // A thread is there: it waits until it is let go, and says whether it is to go, with
    // the origin of the run (D-179).
    fn arrive(&self) -> Option<Instant> {
        let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
        state.0 += 1;
        self.moved.notify_all();
        let state = self.moved.wait_while(state, |s| s.1.is_none()).unwrap_or_else(PoisonError::into_inner);
        state.2.filter(|_| state.1 == Some(true))
    }

    // Whether `count` threads are there within `within`.
    fn all_arrived(&self, count: usize, within: Duration) -> bool {
        let state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
        let (state, _) =
            self.moved.wait_timeout_while(state, within, |s| s.0 < count).unwrap_or_else(PoisonError::into_inner);
        state.0 >= count
    }

    // The origin of the run, once they were let go.
    fn origin(&self) -> Option<Instant> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner).2
    }

    // Lets them go, or not; those that go share this instant as the origin of their periods.
    fn release(&self, go: bool) {
        let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
        state.1 = Some(go);
        state.2 = Some(Instant::now());
        drop(state);
        self.moved.notify_all();
    }
}

#[cfg(test)]
thread_local! {
    // A test makes the thread at this place of a run fail to be made.
    static FAIL_THREAD: std::cell::Cell<Option<usize>> = const { std::cell::Cell::new(None) };
}

// Makes the thread at place `made` of a run, called `name`: an error, not a panic, if it
// cannot be.
fn make_thread<'scope, 'env, T: Send + 'scope>(
    threads: &'scope std::thread::Scope<'scope, 'env>,
    made: usize,
    name: &str,
    body: impl FnOnce() -> T + Send + 'scope,
) -> std::io::Result<std::thread::ScopedJoinHandle<'scope, T>> {
    #[cfg(test)]
    if FAIL_THREAD.with(std::cell::Cell::get) == Some(made) {
        return Err(std::io::Error::new(std::io::ErrorKind::WouldBlock, "no more threads (a test)"));
    }
    let _ = made;
    crom_shm::Worker::scoped(threads, name, body)
}

// What runs in the calling thread (D-161): an activity as a chain of one step, or a chain.
enum Here<'a, 'l> {
    Work(Work<'a, 'l>),
    Steps(Box<Chain<'l>>),
}

// The main cycle of a component as a step of the chain of the calling thread: it makes
// the transitions of its component between the steps that run there.
struct DriverStage<'d, 'c>(&'d mut Driver<'c>);

impl Stage for DriverStage<'_, '_> {
    fn run_once(&mut self, whole: &Cycle) -> Result<bool, Error> {
        let _driving = Driving::enter();
        Ok(matches!(self.0.once_within(whole)?, Drove::Stopped))
    }

    fn report(&self) -> RunReport {
        self.0.cycle.report()
    }

    fn cycle(&self) -> &Cycle {
        &self.0.cycle
    }

    fn cycle_mut(&mut self) -> &mut Cycle {
        &mut self.0.cycle
    }

    fn each_port(&mut self, _f: &mut dyn FnMut(&mut dyn crate::run::Port)) {}

    fn is_driver(&self) -> bool {
        true
    }
}

// Runs `here` in this thread, with the life cycles of the run made between its steps: the
// drivers first, each a step of the same chain, then what runs here.
fn drive_here(
    here: Here<'_, '_>,
    drivers: &mut [Driver<'_>],
    together: &Arc<AtomicBool>,
    origin: Instant,
    of: Option<(&crom_core::domain::Domain, &str)>,
) -> Result<Done, Error> {
    let first = drivers.len();
    let mut stages: Vec<(String, StageSetup, crate::run::MakeStage<'_>)> = drivers
        .iter_mut()
        .map(|driver| {
            let name = driver.cycle.label().to_string();
            let make: crate::run::MakeStage<'_> =
                Box::new(move |_: Schedule, _: &mut StageSetup| Ok(Box::new(DriverStage(driver)) as Box<dyn Stage>));
            (name, StageSetup::default(), make)
        })
        .collect();
    let (whole, triggers, chain_name, owner, alone) = match here {
        Here::Work(Work::Chain(one)) => {
            let OneStep { owner, label, stage, .. } = *one;
            // The signals are installed by the drivers of the run.
            let whole = stage.cycle().pace_alone(false);
            let make: crate::run::MakeStage<'_> =
                Box::new(move |_: Schedule, _: &mut StageSetup| Ok(stage as Box<dyn Stage>));
            stages.push((label.clone(), StageSetup::default(), make));
            (whole, Vec::new(), None, owner, Some(label))
        }
        Here::Work(_) => return Err(Error::Argument("only a chain runs in the calling thread".into())),
        Here::Steps(chained) => {
            let Chain { owner, schedule, stages: steps, triggers } = *chained;
            for (name, setup, make) in steps {
                let make: crate::run::MakeStage<'_> =
                    Box::new(move |schedule, setup| Ok(make(schedule, setup)? as Box<dyn Stage>));
                stages.push((name, setup, make));
            }
            let name = owner.name.clone();
            (schedule, triggers, Some(name), owner, None)
        }
    };
    let _running = Running::enter(&owner);
    let chained = chain_name.as_deref().map(|name| crate::run::InChain { name, of });
    let done = Sequence::of_stages(stages, triggers).counted_from(origin).run_whole(
        whole,
        Some(together),
        chained.as_ref(),
        alone.as_deref(),
    )?;
    // Ended by a component shut down: said so, as a run of one cycle says it (D-174).
    let mut whole = done.whole;
    if whole.stop == crate::Stop::Step && drivers.iter().any(|d| d.ended == Some(crate::Stop::Finalized)) {
        whole.stop = crate::Stop::Finalized;
    }
    let mut steps = done.stages.into_iter().skip(first);
    Ok(match chain_name {
        Some(_) => Done::Steps(ChainReport { whole, stages: steps.collect() }),
        None => Done::Activity(match steps.next() {
            Some((_, step)) => RunReport::of_step(&step, &whole),
            None => whole,
        }),
    })
}

// The life cycle of one component, by its main cycle, until the run ends.
fn drive_one(driver: &mut Driver<'_>) -> Result<(), Error> {
    loop {
        match driver.cycle.begin(&mut ())? {
            Begin::Step(_) => driver.cycle.end(&mut ()),
            Begin::Transition(transition) => driver.transition(transition),
            Begin::Held(_) | Begin::Rest => {}
            Begin::Stop(_) => return Ok(()),
        }
    }
}

// The life cycles of several components, each one in turn in every cycle of `whole`,
// until the run ends or one of them is finalized.
fn drive_several(whole: &mut Cycle, drivers: &mut [Driver<'_>]) -> Result<(), Error> {
    loop {
        match whole.begin(&mut ())? {
            Begin::Step(_) => {
                let mut stopped = false;
                for driver in drivers.iter_mut() {
                    if let Drove::Stopped = driver.once_within(whole)? {
                        stopped = true;
                    }
                }
                whole.end(&mut ());
                if stopped {
                    return Ok(());
                }
            }
            Begin::Transition(_) | Begin::Held(_) | Begin::Rest => {}
            Begin::Stop(_) => return Ok(()),
        }
    }
}

// The shared triggers of a run (D-161): each one run on is raised by an activity or a step
// of the run, and each one raised is run on by one; said before anything runs.
fn check_shared_triggers(ready: &[ReadyWork<'_, '_>], chains: &[Chain<'_>]) -> Result<(), Error> {
    let mut raised: Vec<crate::Trigger> = Vec::new();
    let mut listened: Vec<crate::Trigger> = Vec::new();
    let mut take = |(raises, on): (&[crate::Trigger], &[crate::Trigger])| {
        raised.extend(raises.iter().filter(|t| t.is_shared()).cloned());
        listened.extend(on.iter().filter(|t| t.is_shared()).cloned());
    };
    for (_, _, (raises, on)) in ready {
        take((raises, on));
    }
    for each in chains {
        for (_, setup, _) in &each.stages {
            take(setup.triggers());
        }
    }
    if let Some(alone) = listened.iter().find(|t| !raised.iter().any(|r| r.same(t))) {
        return Err(Error::Cycle {
            name: alone.name().to_string(),
            reason: "a trigger run on, which no activity or step of the run raises".into(),
        });
    }
    if let Some(unheard) = raised.iter().find(|t| !listened.iter().any(|l| l.same(t))) {
        return Err(Error::Cycle {
            name: unheard.name().to_string(),
            reason: "a trigger raised, which no activity or step of the run runs on".into(),
        });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::FAIL_THREAD;
    use crate::testing::TestDomain;
    use crate::{Component, Error, Schedule};
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::sync::Arc;
    use std::time::Duration;

    // A thread that cannot be made, at any place of the run (D-168): the run ends with an
    // error at once, no step runs, and every thread already made ends (the run returns).
    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn a_thread_that_cannot_be_made_ends_the_run_with_an_error() {
        for k in 0..3 {
            let t = TestDomain::new();
            let c = Component::builder("threads").domain(t.domain()).build().unwrap();
            let ran = Arc::new(AtomicU64::new(0));
            let mut all = Vec::new();
            for name in ["a", "b", "c"] {
                let mut activity =
                    c.activity(name, Schedule::every(Duration::from_millis(1)).handle_signals(false)).unwrap();
                let ran = ran.clone();
                activity
                    .step((), move |_, _| {
                        ran.fetch_add(1, Ordering::SeqCst);
                        Ok(())
                    })
                    .unwrap();
                all.push(activity);
            }
            FAIL_THREAD.with(|f| f.set(Some(k)));
            let started = std::time::Instant::now();
            let ended = crate::run(&[&c], all, vec![]);
            FAIL_THREAD.with(|f| f.set(None));
            match ended {
                Err(Error::Io(e)) => assert!(e.to_string().contains(&format!("activity or chain {}", k + 1)), "{e}"),
                other => panic!("thread {k}: {other:?}"),
            }
            assert!(started.elapsed() < Duration::from_secs(5), "never waits for a start that does not come");
            assert_eq!(ran.load(Ordering::SeqCst), 0, "thread {k}: nothing ran");
        }
    }
}
