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

//! A component: a named participant that connects to topics.

use crate::clock::Clock;
use crate::group::{self, Life};
use crate::io::{BytesIn, BytesOut, DynIn, DynOut, In, Message, Out, RawIn, RawOut};
use crate::param::ParamShared;
use crate::service::{BytesClient, BytesServer, Client, Movable, Server, Service};
use crate::shape::{Capacity, Class, Shape};
use crate::Error;
use crom_core::domain::Domain;
use crom_core::endpoint::{Direction, EndpointRecord};
use crom_core::names;
use crom_idl::cdr::Codec;
use crom_idl::{Registry, ShareDirs, Source, TypeHash};
use crom_shm::control::PortKind;
use std::collections::BTreeSet;
use std::sync::{Arc, Mutex, PoisonError};

// The records of a service: itself, and its requests and replies with their capacities.
type ServiceRecords = (EndpointRecord, (EndpointRecord, Capacity), (EndpointRecord, Capacity));

/// Per-connection settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Options {
    /// Largest message in bytes. Zero (the default): what its type says if it has a
    /// largest size, and otherwise a small start that grows when a message does not fit.
    /// Declared, it is where an elastic topic starts (it grows, never past what its type
    /// allows), and all there is in a fixed one.
    pub capacity: usize,
    /// Maximum simultaneous readers per writer. Defaults to 64.
    pub max_readers: u32,
    /// How many of them reading at once the writer never waits for. Zero (the default): a
    /// few to start with, more if they are needed; in a fixed topic, eight.
    pub wait_free_readers: u32,
    /// The memory of a written topic is reserved whole from the start and never made
    /// again: what does not fit is an error. Defaults to false, allowing growth (D-85).
    pub fixed: bool,
    /// History depth announced on the ROS graph. Defaults to 10.
    pub depth: u32,
    /// Reliable (default) or best effort, as announced on the ROS graph.
    pub reliable: bool,
    /// Transient local or volatile (default), as announced on the ROS graph.
    pub transient_local: bool,
    /// For an output: how many of its last messages are kept besides the latest one, so
    /// that a reader that drains the topic misses none of them. Zero (the default) keeps
    /// only the latest value, which is all a topic of state needs; events, requests and
    /// messages for people need more. It costs the writer one copy per message and
    /// `history` times `capacity` of memory.
    pub history: u32,
    /// Never leaves this machine: an output is not sent outside, an input is not fed from
    /// outside, even when a node outside publishes the topic. For what must stay here
    /// whatever the network does, such as the speed command of a controller.
    /// Defaults to false.
    pub local: bool,
    /// Its messages are checked (D-110): an output adds a check to each one with a CRC of
    /// what it is and says; an input refuses what does not match (damaged, of another
    /// topic, without a check) as if it had not come. Every writer of the topic must add it: declare
    /// it where it is written too, or in the system (`integrity:`). It costs a CRC of each
    /// message, written and read: nothing in small ones, about 0.1 ms in an image of 230 KB.
    /// Defaults to false.
    pub integrity: bool,
    /// For an output: how long each message is good for after it is published (Aud-8).
    /// Older, the readers of CROM take it as none: `get` gives nothing, and a cycle that
    /// reads it is held as with a stale input, whether they declared a `max_age` or not.
    /// For what must not be acted on when its writer stops, such as a speed command.
    /// `None` (the default): for ever. Readers outside this machine do not apply it: ROS 2
    /// sees it as the lifespan of the topic, and what expired is not sent outside (D-132).
    pub valid_for: Option<std::time::Duration>,
    /// For an input of a real-time cycle: it reads only writers that help it, so that every
    /// read ends in a counted number of steps whatever the writer does (wait-free). A writer
    /// that gives no help (an elastic one) is then refused: an error when the cycle starts,
    /// not read if it comes later, and an error of `crom check`. Without it (the default) such
    /// a writer is read in a bounded number of tries, and a read overtaken at every try is
    /// busy (counted, see [`crate::In::busy`]): what most programs want (D-177).
    pub wait_free: bool,
}

impl Default for Options {
    /// Messages as large as their type needs, 64 readers, memory that grows when needed,
    /// ROS default QoS, seen outside.
    fn default() -> Self {
        Options {
            capacity: 0,
            max_readers: crom_shm::DEFAULT_MAX_READERS,
            wait_free_readers: 0,
            fixed: false,
            depth: 10,
            reliable: true,
            transient_local: false,
            history: 0,
            local: false,
            integrity: false,
            valid_for: None,
            wait_free: false,
        }
    }
}

impl Options {
    /// Builds default options with `capacity` as the message size in bytes.
    /// See [`Options::capacity`] for the meaning of zero and the growth rules.
    pub fn with_capacity(capacity: usize) -> Self {
        Options { capacity, ..Self::default() }
    }

    /// These options, for a topic that never leaves this machine (see [`Options::local`]).
    pub fn local(self) -> Self {
        Options { local: true, ..self }
    }

    /// These options, for a topic whose memory is reserved whole and never made again
    /// (see [`Options::fixed`]).
    pub fn fixed(self) -> Self {
        Options { fixed: true, ..self }
    }

    /// These options, for a topic whose messages are checked (see
    /// [`Options::integrity`]).
    pub fn integrity(self) -> Self {
        Options { integrity: true, ..self }
    }

    /// These options, for an input of a real-time cycle that reads only writers that help it
    /// (see [`Options::wait_free`]).
    pub fn wait_free(self) -> Self {
        Options { wait_free: true, ..self }
    }

    /// These options, for an output whose messages are good for `valid_for` after they are
    /// published (see [`Options::valid_for`]).
    pub fn valid_for(self, valid_for: std::time::Duration) -> Self {
        Options { valid_for: Some(valid_for), ..self }
    }
}

/// Configures a [`Component`].
#[derive(Debug)]
pub struct ComponentBuilder<S> {
    name: String,
    namespace: String,
    domain: Option<Domain>,
    autostart: Option<bool>,
    arguments: Option<Vec<String>>,
    hidden: bool,
    source: S,
}

impl ComponentBuilder<ShareDirs> {
    fn new(name: &str) -> Self {
        ComponentBuilder {
            name: name.to_string(),
            namespace: "/".to_string(),
            domain: None,
            autostart: None,
            arguments: None,
            hidden: false,
            source: ShareDirs::from_env(),
        }
    }
}

impl<S: Source> ComponentBuilder<S> {
    /// Node namespace; `/` by default.
    pub fn namespace(mut self, namespace: &str) -> Self {
        self.namespace = namespace.to_string();
        self
    }

    /// Domain to join; by default the one in the environment.
    pub fn domain(mut self, domain: Domain) -> Self {
        self.domain = Some(domain);
        self
    }

    /// Whether to start the daemon of the domain (`cromd`) if none is running. By default
    /// it is started when the domain comes from the environment, and not when it was
    /// given with [`ComponentBuilder::domain`]. `CROM_AUTOSTART=0` turns it off for good.
    pub fn autostart(mut self, autostart: bool) -> Self {
        self.autostart = Some(autostart);
        self
    }

    /// The command line the component takes its settings from (the values of its
    /// parameters: `--ros-args -p name:=value`); by default, that of the process.
    pub fn arguments<A: Into<String>>(mut self, arguments: impl IntoIterator<Item = A>) -> Self {
        self.arguments = Some(arguments.into_iter().map(Into::into).collect());
        self
    }

    /// Out of the graph of ROS 2: it offers no services of parameters or of a managed node,
    /// so ROS 2 does not see it; CROM does (`crom ps`, `crom lifecycle`, traces). The
    /// component of a process is so (D-124, [`crate::process`]): the program has its own
    /// nodes of ROS 2.
    pub fn hidden(mut self) -> Self {
        self.hidden = true;
        self
    }

    /// Where message definitions come from; by default the installed ROS packages.
    pub fn interfaces<T: Source>(self, source: T) -> ComponentBuilder<T> {
        ComponentBuilder {
            name: self.name,
            namespace: self.namespace,
            domain: self.domain,
            autostart: self.autostart,
            arguments: self.arguments,
            hidden: self.hidden,
            source,
        }
    }

    /// Creates the component. Its command line may move it, as in ROS 2: `--ros-args -r
    /// __ns:=/robot1` (its namespace) and `-r __node:=name` (its name).
    pub fn build(mut self) -> Result<Component<S>, Error> {
        crom_shm::rt::remember_process_affinity();
        let arguments = self.arguments.take().unwrap_or_else(crate::lifetime::arguments);
        // What ROS 2 says to keep a node off `/rosout`.
        let no_rosout = arguments.iter().any(|a| a == "--disable-rosout-logs");
        let given = self.name.clone();
        // Read once: the node, its names and its parameters all take the same rules.
        let arguments = crom_core::ros_args::parse(&arguments)?;
        let (namespace, name) = crate::param::node_remaps(&arguments, &self.name);
        if let Some(namespace) = namespace {
            self.namespace = namespace;
        }
        if let Some(name) = name {
            self.name = name;
        }
        names::node_fqn(&self.namespace, &self.name)?;
        let remaps = crate::remap::rules(&arguments, &given, &self.namespace, &self.name)?;
        let mut autostart = self.autostart.unwrap_or(self.domain.is_none());
        let mut domain = match self.domain {
            Some(d) => d,
            None => Domain::from_env()?,
        };
        if crate::describe::requested() {
            // Only saying what it declares: a domain of its own, and no daemon.
            domain = crate::describe::domain(domain.id())?;
            autostart = false;
        }
        domain.ensure_private()?;
        // One format of the store per domain (D-114): another does not join, and says why.
        crate::formats::join(&domain)?;
        // A source of time that was killed left the clock claimed: it is the system's again.
        // A clock that cannot be made (shared memory full) refuses the component.
        crom_shm::release_abandoned_clock(domain.shm_dir()).map_err(Error::Shm)?;
        if autostart {
            // It cannot fail the component: without a daemon, components still talk to each other.
            crate::daemon::ensure_running(&domain);
        }
        let node = names::node_fqn(&self.namespace, &self.name)?;
        // In a sealed system, only a component it has.
        crate::sealed::check(&domain, &node, None)?;
        let params = Arc::new(ParamShared::new(node.clone(), &[given.as_str(), self.name.as_str()], &arguments)?);
        if crate::describe::requested() {
            crate::describe::component(&node, &params);
        }
        let control = crate::control::page(&domain.control_dir(), &node);
        // The watch of steps that do not end (D-104), made here and not by a cycle's thread;
        // a component that would be unwatched is not made (D-168).
        crate::watch::start()?;
        let teller = crate::report::Teller::of(&domain);
        // As a node of ROS 2, it has its `/rosout` from the start (D-179): what it says goes
        // there, and the graph of ROS 2 sees it through the gateway even without topics. Not
        // for a hidden one, one that only describes itself, or when the arguments say so.
        let rosout = !self.hidden && !crate::describe::requested() && !no_rosout;
        let mut made = Component {
            name: self.name,
            namespace: self.namespace,
            clock: Clock::of(&domain)?,
            domain,
            registry: Mutex::new(Registry::new(self.source)),
            params,
            remaps,
            _control: control,
            life: Arc::new(Life::new(teller)),
            cycles: Arc::new(Mutex::new(BTreeSet::new())),
            follows: false,
            member: None,
            hidden: self.hidden,
            log: Mutex::new(None),
            run_life: Arc::new(Mutex::new(RunLife { start: crate::State::Active, code: None })),
            kept: Mutex::new(Vec::new()),
            loops: Mutex::new(Vec::new()),
            guarded: Mutex::new(Vec::new()),
        };
        if rosout {
            made.own_logger();
        }
        Ok(made)
    }
}

/// The life cycle of a component, to make its transitions by hand: see
/// [`Component::transition_with`].
#[doc(hidden)]
#[derive(Debug, Clone)]
pub struct Transitions {
    life: Arc<Life>,
    name: String,
    follows: bool,
    // The code of the component for its transitions.
    own: Arc<Mutex<RunLife>>,
}

impl Transitions {
    /// See [`Component::transition_with`].
    pub fn make<F>(&self, transition: crate::Transition, mut on_transition: F) -> Result<bool, Error>
    where
        F: FnMut(crate::Transition) -> bool,
    {
        let wrong = |reason: &str| Error::Cycle { name: self.name.clone(), reason: reason.to_string() };
        if group::in_hook() {
            return Err(wrong("inside code for a transition: a transition waits for the one in progress"));
        }
        if self.follows {
            return Err(wrong("it follows another component: its life cycle is the leader's to change"));
        }
        if let Some(why) = self.life.broken() {
            return Err(wrong(&format!("finalized, {why}: make the component anew")));
        }
        let quiet = self.life.in_quiet_work();
        if self.life.has_drivers() && !quiet {
            return Err(wrong("a run drives its group: the transitions are asked of it (or made in when_quiet)"));
        }
        let made = group::transition(&self.life, &self.name, transition, &mut on_transition);
        // Before a run: the run goes on from where this left it, not from its start_in.
        if !quiet {
            self.life.moved_by_hand();
        }
        // Code that failed (it did not just refuse): an error, not a refusal.
        match self.life.take_failure() {
            Some(reason) => Err(Error::Cycle { name: self.name.clone(), reason }),
            None => Ok(made),
        }
    }

    /// See [`Component::in_quiet`]: for bindings that wait without holding the component,
    /// whose work may use it.
    pub fn in_quiet<R: Send + 'static>(
        &self,
        work: impl FnOnce() -> Result<R, Error> + Send + 'static,
        timeout: std::time::Duration,
    ) -> Result<R, Error> {
        self.life.in_quiet(&self.name, work, timeout)
    }

    /// See [`Component::transition`]: with the code the component has now, during a run too
    /// (the component is not held meanwhile, so the code may use it).
    pub fn make_own(&self, transition: crate::Transition) -> Result<bool, Error> {
        let code = OwnCode(self.own.clone());
        self.make(transition, |t| code.call(t).map_or(true, group::answer))
    }
}

/// A component. It appears on the ROS graph as a node with this name.
#[derive(Debug)]
pub struct Component<S = ShareDirs> {
    name: String,
    namespace: String,
    domain: Domain,
    clock: Clock,
    // Behind a lock so that what the library itself connects for a component (the
    // services of its life cycle) does not need the component to be handed over whole.
    registry: Mutex<Registry<S>>,
    params: Arc<ParamShared>,
    // The remapping rules of its command line (`-r from:=to`).
    remaps: Vec<crate::remap::Rule>,
    // Its control page, seen from outside even before it has ports (`crom remap`).
    _control: Option<Arc<crom_shm::control::Control>>,
    // Its one life cycle, which its main cycle drives and its other cycles follow, and
    // the names of the cycles it has right now ("" is the main one).
    life: Arc<Life>,
    cycles: Arc<Mutex<BTreeSet<String>>>,
    // Its life cycle is the one of another component: see `follow`.
    follows: bool,
    // Its code for the transitions of the group it follows, while it exists.
    member: Option<u64>,
    // Out of the graph of ROS 2 (D-124): no services of parameters or of a managed node.
    hidden: bool,
    // Its own logger, for `info` and the rest, made the first time it is used (D-136).
    // Behind a lock only to be `Sync`: it is used through `&mut self`, never locked.
    pub(crate) log: Mutex<Option<crate::log::Logger>>,
    // What a run that drives its life cycle starts it in, and its code for the transitions
    // (D-161): see `start_in` and `on_transition`.
    run_life: Arc<Mutex<RunLife>>,
    // The activities it keeps until a run takes them (D-161), in the order they were kept.
    kept: Mutex<Vec<KeptActivity>>,
    // The event loops it keeps until a run takes them (D-178).
    loops: Mutex<Vec<crate::event_loop::KeptEventLoop>>,
    // Its guarded states (D-161): a run shares them among its activities and chains.
    guarded: Mutex<Vec<Box<dyn crate::guarded::Sharing>>>,
}

/// An activity a component keeps until a run takes it: emptied when it is taken, or when
/// whoever made it (the C interface) destroys it first.
#[doc(hidden)]
pub type KeptActivity = Arc<Mutex<Option<crate::Activity<'static>>>>;

/// Code of a component for the transitions of its life cycle: an error refuses one.
pub(crate) type TransitionCode = Box<dyn FnMut(crate::Transition) -> Result<(), Error> + Send>;

// The state a run that drives the life cycle of a component starts it in, and its code for
// the transitions: the component keeps it, whoever makes a transition calls it from there.
struct RunLife {
    start: crate::State,
    code: Option<Arc<Mutex<TransitionCode>>>,
}

/// The code of a component for its transitions, as a run and a transition by hand call it:
/// the one it has when each transition is made, never taken from it.
#[derive(Clone)]
pub(crate) struct OwnCode(Arc<Mutex<RunLife>>);

impl OwnCode {
    // Whether it has code now.
    pub(crate) fn some(&self) -> bool {
        self.0.lock().unwrap_or_else(PoisonError::into_inner).code.is_some()
    }

    // What its code says of `transition`; none without code. The component is not held while
    // it runs: it may be given other code meanwhile, for the next transition.
    pub(crate) fn call(&self, transition: crate::Transition) -> Option<Result<(), Error>> {
        let code = self.0.lock().unwrap_or_else(PoisonError::into_inner).code.clone()?;
        let mut code = code.lock().unwrap_or_else(PoisonError::into_inner);
        Some(code(transition))
    }
}

impl std::fmt::Debug for RunLife {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RunLife").field("start", &self.start).field("code", &self.code.is_some()).finish()
    }
}

impl<S> Drop for Component<S> {
    fn drop(&mut self) {
        if let Some(id) = self.member.take() {
            self.life.remove(id);
        }
        // What its ports leave behind is released by the discoverer (D-170): done before it goes.
        crom_shm::discoverer::settle(self.domain.shm_dir(), crate::io::SETTLE);
        // What it said reaches the console before it goes (D-186).
        crate::console::flush();
        if crate::describe::requested() {
            if let Ok(fqn) = names::node_fqn(&self.namespace, &self.name) {
                crate::describe::component_gone(&fqn);
            }
        }
    }
}

impl Component<ShareDirs> {
    /// A component in the root namespace, in the domain given by the environment.
    pub fn new(name: &str) -> Result<Self, Error> {
        Self::builder(name).build()
    }

    /// Starts configuring a component.
    pub fn builder(name: &str) -> ComponentBuilder<ShareDirs> {
        ComponentBuilder::new(name)
    }
}

// A client of a service served with another type is refused, as an input of a topic written
// with another type is: before it asks, so that what it would ask never reaches a server
// that cannot read it. Its reply topic is its own (D-171), so the store cannot tell.
fn served_as(domain: &Domain, service: &EndpointRecord) -> Result<(), Error> {
    let records = crom_core::endpoint::scan(&domain.endpoints_dir()).unwrap_or_default();
    let other = records.into_iter().filter_map(|(_, r)| r.ok()).any(|r| {
        r.direction == Direction::ServiceServer
            && r.topic == service.topic
            && r.type_hash != service.type_hash
            && r.alive()
    });
    if other {
        return Err(Error::TypeMismatch { topic: service.topic.clone(), requested: service.ros_type.clone() });
    }
    Ok(())
}

impl<S: Source> Component<S> {
    /// Node name.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Node namespace.
    pub fn namespace(&self) -> &str {
        &self.namespace
    }

    /// Domain the component belongs to.
    pub fn domain(&self) -> &Domain {
        &self.domain
    }

    /// How many times the system reached another mode (D-121): to see, outside a cycle,
    /// whether it moved since an earlier look. A step asks [`crate::Ctx::mode_changed`].
    pub fn mode_epoch(&self) -> u32 {
        crate::directory::Directory::of(self.domain.shm_dir()).map_or(0, |domain| domain.epoch().mode())
    }

    /// The modes of the system, to see, follow and change them (D-105). Made before the
    /// component runs: it has a thread of its own, which sends what is asked inside a step.
    pub fn modes(&self) -> Result<crate::modes::Modes, Error> {
        let fqn =
            if self.namespace == "/" { format!("/{}", self.name) } else { format!("{}/{}", self.namespace, self.name) };
        crate::modes::Modes::new(self.domain.clone(), fqn)
    }

    /// Asks things of other components of its domain without waiting (D-123): a
    /// transition, parameters; 5 s for each to answer. Made outside a step.
    pub fn manager(&self) -> Result<crate::manage::Manager, Error> {
        crate::manage::Manager::new(&self.domain, std::time::Duration::from_secs(5))
    }

    /// The clock of the domain: the time of the application, which a simulator or a
    /// recording that is played back may drive. See [`Clock`].
    pub fn clock(&self) -> &Clock {
        &self.clock
    }

    /// What time it is, by the clock of the domain. Inside a step, the instant of the
    /// cycle (`ctx.now()`) is the one to use: it is the same for the whole step.
    pub fn now(&self) -> crate::Time {
        self.clock.now()
    }

    /// A number that changes every time the time of the domain starts again (another
    /// source, or a jump back: D-101): two instants are of the same time only if this was
    /// the same when each was taken. In a cycle, [`crate::Ctx::time_reset`] says it.
    pub fn time_epoch(&self) -> u32 {
        self.clock.state().epoch
    }

    /// Resolves a topic, service or action name against this component's namespace and
    /// name, and remaps it as its command line says (`--ros-args -r from:=to`).
    pub fn resolve(&self, name: &str) -> Result<String, Error> {
        Ok(crate::remap::apply(&self.remaps, names::resolve(&self.namespace, &self.name, name)?))
    }

    pub(crate) fn params(&self) -> &Arc<ParamShared> {
        &self.params
    }

    // Keeps `activity` until a run takes it, and gives the place it is kept in.
    pub(crate) fn keep_activity(&self, activity: crate::Activity<'static>) -> KeptActivity {
        let kept: KeptActivity = Arc::new(Mutex::new(Some(activity)));
        let mut list = self.kept.lock().unwrap_or_else(PoisonError::into_inner);
        // What was taken or destroyed is no longer kept.
        list.retain(|k| k.lock().unwrap_or_else(PoisonError::into_inner).is_some());
        list.push(kept.clone());
        kept
    }

    // Keeps `event_loop` until a run takes it, and gives the place it is kept in (D-178).
    pub(crate) fn keep_event_loop(&self, event_loop: crate::EventLoop) -> crate::event_loop::KeptEventLoop {
        let kept = Arc::new(Mutex::new(Some(event_loop)));
        let mut list = self.loops.lock().unwrap_or_else(PoisonError::into_inner);
        list.retain(|k| k.lock().unwrap_or_else(PoisonError::into_inner).is_some());
        list.push(kept.clone());
        kept
    }

    /// Every event loop it keeps, taken out, in the order they were kept: for a run made by
    /// the bindings ([`crate::drive`]).
    #[doc(hidden)]
    pub fn take_event_loops(&self) -> Vec<crate::EventLoop> {
        let mut list = self.loops.lock().unwrap_or_else(PoisonError::into_inner);
        let taken = list.iter().filter_map(|k| k.lock().unwrap_or_else(PoisonError::into_inner).take()).collect();
        list.clear();
        taken
    }

    // Registers a guarded state it uses, once, for runs to share.
    pub(crate) fn add_guarded(&self, guarded: Box<dyn crate::guarded::Sharing>) {
        let mut list = self.guarded.lock().unwrap_or_else(PoisonError::into_inner);
        if !list.iter().any(|g| g.key() == guarded.key()) {
            list.push(guarded);
        }
    }

    // The guarded states it uses, for a run to share among its users and those of every
    // other component of the run that uses them too.
    pub(crate) fn guarded_states(&self) -> Vec<Box<dyn crate::guarded::Sharing>> {
        self.guarded.lock().unwrap_or_else(PoisonError::into_inner).iter().map(|g| g.boxed()).collect()
    }

    // Every activity it keeps, taken out, in the order they were kept.
    pub(crate) fn take_kept_activities(&self) -> Vec<crate::Activity<'static>> {
        let mut list = self.kept.lock().unwrap_or_else(PoisonError::into_inner);
        let taken = list.iter().filter_map(|k| k.lock().unwrap_or_else(PoisonError::into_inner).take()).collect();
        list.clear();
        taken
    }

    pub(crate) fn life(&self) -> &Arc<Life> {
        &self.life
    }

    pub(crate) fn cycles(&self) -> &Arc<Mutex<BTreeSet<String>>> {
        &self.cycles
    }

    /// The state a run that drives its life cycle ([`crate::run`]) starts it in:
    /// active if never said. One that starts unconfigured or inactive waits to be taken
    /// further (`crom lifecycle set`).
    pub fn start_in(&self, state: crate::State) {
        self.run_life.lock().unwrap_or_else(PoisonError::into_inner).start = state;
    }

    /// Its code for the transitions of its life cycle, called by a run that drives it
    /// ([`crate::run`]) with no step of any of its activities in progress: an
    /// error refuses the transition. Given again, it replaces the one before.
    pub fn on_transition(&self, code: impl FnMut(crate::Transition) -> Result<(), Error> + Send + 'static) {
        let code: TransitionCode = Box::new(code);
        self.run_life.lock().unwrap_or_else(PoisonError::into_inner).code = Some(Arc::new(Mutex::new(code)));
    }

    /// No code of its own for the transitions any more: they are simply made, for the C
    /// interface (`crom_component_on_transition` with NULL).
    #[doc(hidden)]
    pub fn no_transition_code(&self) {
        self.run_life.lock().unwrap_or_else(PoisonError::into_inner).code = None;
    }

    // The state a run starts it in, and its code for the transitions, which stays its own.
    pub(crate) fn run_life(&self) -> (crate::State, OwnCode) {
        let start = self.run_life.lock().unwrap_or_else(PoisonError::into_inner).start;
        (start, OwnCode(self.run_life.clone()))
    }

    pub(crate) fn follows(&self) -> bool {
        self.follows
    }

    pub(crate) fn hidden(&self) -> bool {
        self.hidden
    }

    /// Makes the life cycle of `leader` the life cycle of this component too: several
    /// components of one process that are configured, activated and shut down as one.
    ///
    /// From then on every cycle of this component follows where the main cycle of the
    /// leader takes it: their steps run while the leader is active, and they end when
    /// it is shut down. Whoever asks this component for a transition is told that it is
    /// not its to make. Call it before the component has any cycle.
    pub fn follow<T: Source>(&mut self, leader: &Component<T>) -> Result<(), Error> {
        self.join(leader, None)
    }

    /// Like [`Component::follow`], with code of this component for the transitions of
    /// the group: `on_transition` says whether it accepts each one (a panic refuses).
    ///
    /// Going up (configure, activate) the leader makes it first and then its followers,
    /// in the order they followed; if one refuses, the ones that made it are taken back
    /// (cleanup, deactivate) in reverse order and nobody changes state. Going down
    /// (deactivate, cleanup, shutdown) the group first stops starting steps and waits
    /// for the ones in progress, in every thread; then the followers make it in reverse
    /// order and the leader last, and the group goes down whoever refuses: a refusal is
    /// said, it does not leave part of the group behind.
    ///
    /// The code runs in the thread that makes the transition, never while a step of the
    /// group is in progress. It must not follow, nor drop, components of the group.
    ///
    /// `Ok` makes the transition, `Err(crom::refuse(..))` refuses it, and any other error is
    /// a failure: refused, and the run that drives the group ends with it (D-136).
    pub fn follow_with<T: Source, F>(&mut self, leader: &Component<T>, mut on_transition: F) -> Result<(), Error>
    where
        F: FnMut(crate::Transition) -> Result<(), Error> + Send + 'static,
    {
        self.follow_with_verdict(leader, move |t| group::answer(on_transition(t)))
    }

    /// [`Component::follow_with`] with code that says whether it accepts: for the bindings,
    /// whose code says a failure itself (`fail_transition`).
    #[doc(hidden)]
    pub fn follow_with_verdict<T: Source, F>(&mut self, leader: &Component<T>, on_transition: F) -> Result<(), Error>
    where
        F: FnMut(crate::Transition) -> bool + Send + 'static,
    {
        self.join(leader, Some(Box::new(on_transition)))
    }

    fn join<T: Source>(&mut self, leader: &Component<T>, hook: Option<group::Hook>) -> Result<(), Error> {
        let name = names::node_fqn(&self.namespace, &self.name)?;
        let wrong = |reason: &str| Error::Cycle { name: name.clone(), reason: reason.to_string() };
        if group::in_hook() {
            return Err(wrong("inside code for a transition: groups are made before their transitions"));
        }
        if Arc::ptr_eq(&self.life, leader.life()) {
            return Err(wrong("it cannot follow itself, nor a component it already follows"));
        }
        if self.follows {
            return Err(wrong("it already follows another component"));
        }
        if !self.cycles.lock().unwrap_or_else(|e| e.into_inner()).is_empty() {
            return Err(wrong("it already has cycles: whose life cycle it follows is said before"));
        }
        if self.life.has_members() || Arc::strong_count(&self.life) > 1 {
            return Err(wrong("others follow it: a leader follows nobody"));
        }
        if self.state() != crate::State::Unconfigured {
            return Err(wrong("it is past unconfigured: it joins a group before its own transitions"));
        }
        if hook.is_some() && leader.state() != crate::State::Unconfigured {
            return Err(wrong("its leader is past unconfigured: code for the transitions joins before them"));
        }
        self.life = leader.life().clone();
        self.follows = true;
        self.life.followed_by(&self.params);
        if let Some(hook) = hook {
            self.member = Some(self.life.add(&name, hook));
        }
        Ok(())
    }

    /// Where the component is in its life: what its main cycle last made of it (or the
    /// main cycle of the component it follows). A component whose main cycle never
    /// started is unconfigured.
    pub fn state(&self) -> crate::State {
        self.life.state()
    }

    /// Makes a transition of the life cycle by hand, with the code of this component
    /// (`on_transition`) and that of its followers, as its main cycle would (see
    /// [`Component::follow_with`]): for programs without cycles, and for tests. Whether
    /// it was made: not if it does not start from the state the group is in, nor if it
    /// is refused going up.
    ///
    /// An error if this component follows another (the life cycle is the leader's), or
    /// while cycles of the group exist: then the transitions are asked of them.
    ///
    /// `Ok` makes it, `Err(crom::refuse(..))` refuses it, and any other error is a failure,
    /// given back as an error (D-136).
    pub fn transition_with<F>(&self, transition: crate::Transition, mut on_transition: F) -> Result<bool, Error>
    where
        F: FnMut(crate::Transition) -> Result<(), Error>,
    {
        self.transitions()?.make(transition, |t| group::answer(on_transition(t)))
    }

    /// Leaves `work` to be done between cycles, with no step in progress in any cycle of the
    /// component or of its group (D-147). Never waits: it can be asked in a step. The thread
    /// that drives the life cycle does it a moment later, in the order it was asked.
    ///
    /// Inside, the transitions of the group can be made ([`Component::transition_with`]) and
    /// parameters set, so a program can configure itself again without ending its run. What
    /// is asked from outside meanwhile waits for it, as it waits for a transition. An error
    /// or a panic of `work` ends the run. Work still waiting when the run ends is dropped,
    /// and said once in the log.
    ///
    /// `work` is code of the transitions of this component (D-180): it uses every guarded
    /// state its cycles use, whatever state the component is in.
    pub fn when_quiet(&self, work: impl FnOnce() -> Result<(), Error> + Send + 'static) {
        self.life.when_quiet(crate::group::QuietWork::new(self.who(), Box::new(work)));
    }

    /// Does `work` as [`Component::when_quiet`] does and waits for it (D-180): what it
    /// returns, its error, or its panic. An error of `work` is the caller's: the run goes on.
    ///
    /// While no run drives the group it runs at once in this thread, and so it does in code
    /// for the transitions of the group, which holds it. `Error::Closed` if the run ends
    /// before it ran; `Error::Unanswered` if it did not start within `timeout`, and then it
    /// never runs (begun, it is waited for to its end). From a step of the group it is
    /// `Error::Activity` (it would wait for itself); `Error::WouldBlock` from another step, and
    /// from the thread that does the work of the group while it is busy elsewhere (code of
    /// another group it drives): that could never start. There use `when_quiet`.
    ///
    /// ```ignore
    /// let pose = node.in_quiet({ let state = state.clone(); move || state.with(|s| s.pose) }, Duration::from_secs(1))?;
    /// ```
    pub fn in_quiet<R: Send + 'static>(
        &self,
        work: impl FnOnce() -> Result<R, Error> + Send + 'static,
        timeout: std::time::Duration,
    ) -> Result<R, Error> {
        self.life.in_quiet(&self.who(), work, timeout)
    }

    // Its full name, as its transitions and its cycles are of it (8.9).
    fn who(&self) -> String {
        names::node_fqn(&self.namespace, &self.name).unwrap_or_else(|_| self.name.clone())
    }

    /// What [`Component::transition_with`] needs, apart from the component: for bindings
    /// that make the transition without holding the component.
    #[doc(hidden)]
    pub fn transitions(&self) -> Result<Transitions, Error> {
        Ok(Transitions {
            life: self.life.clone(),
            name: names::node_fqn(&self.namespace, &self.name)?,
            follows: self.follows,
            own: self.run_life.clone(),
        })
    }

    /// [`Component::transition_with`] with the code of the component for its transitions
    /// ([`Component::on_transition`]; a class's own `on_transition` in the other languages,
    /// which give it to the core): without any, the transition is simply made.
    pub fn transition(&self, transition: crate::Transition) -> Result<bool, Error> {
        self.transitions()?.make_own(transition)
    }

    fn registry(&self) -> std::sync::MutexGuard<'_, Registry<S>> {
        self.registry.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn record(
        &self,
        direction: Direction,
        name: &str,
        ros_type: &str,
        options: &Options,
    ) -> Result<EndpointRecord, Error> {
        self.endpoint(direction, name, ros_type, options, 0).map(|(record, _)| record)
    }

    // The record of an endpoint and how large its messages can be, the seal asked.
    fn endpoint(
        &self,
        direction: Direction,
        name: &str,
        ros_type: &str,
        options: &Options,
        header: usize,
    ) -> Result<(EndpointRecord, Capacity), Error> {
        let (record, capacity) = self.unchecked_endpoint(direction, name, ros_type, options, header)?;
        // In a sealed system, only a port it has.
        crate::sealed::check(&self.domain, &names::node_fqn(&self.namespace, &self.name)?, Some(&record))?;
        Ok((record, capacity))
    }

    // The record of a topic this component writes, and the memory it takes (see `shape`).
    fn written(
        &self,
        name: &str,
        ros_type: &str,
        options: &Options,
        class: Class,
    ) -> Result<(EndpointRecord, Shape), Error> {
        let (mut record, capacity) = self.endpoint(Direction::Publisher, name, ros_type, options, 0)?;
        let mut shape = Shape::new(class, capacity, options, &record.topic)?;
        // What the system declares holds too: the shorter (Aud-8).
        let table = crate::validity::declared(&self.domain)
            .map_err(|reason| Error::Options { topic: record.topic.clone(), reason })?;
        let declared = table.get(&record.topic).copied();
        shape.valid_for = crate::validity::of(options.valid_for, declared);
        // Announced to ROS 2 as the lifespan (D-132).
        record.valid_for_ns = shape.valid_for.map_or(0, crom_shm::ns_of);
        Ok((record, shape))
    }

    // The record of an endpoint, without asking the seal (the hidden parts of a service,
    // which come with the service, checked), and how large its messages can be, with
    // `header` bytes before each (see `shape::capacity`).
    fn unchecked_endpoint(
        &self,
        direction: Direction,
        name: &str,
        ros_type: &str,
        options: &Options,
        header: usize,
    ) -> Result<(EndpointRecord, Capacity), Error> {
        let topic = self.resolve(name)?;
        let checked = crate::integrity::declared(&self.domain)
            .map_err(|reason| Error::Options { topic: topic.clone(), reason })?;
        let integrity = options.integrity || checked.contains(&topic);
        crate::describe::declared();
        let description = self.registry().description(ros_type)?;
        let type_hash: TypeHash = description.hash();
        let capacity = self.capacity_of(ros_type, options, header);
        let record = EndpointRecord {
            start: 0,
            direction,
            pid: std::process::id(),
            namespace: self.namespace.clone(),
            node: self.name.clone(),
            topic,
            ros_type: ros_type.to_string(),
            type_hash,
            capacity: capacity.bytes as u64,
            limit: capacity.limit.map_or(0, |limit| limit as u64),
            fixed: false,
            grown: 0,
            depth: options.depth,
            reliable: options.reliable,
            transient_local: options.transient_local,
            byte_buffer: description.has_byte_buffer(),
            // Given when the slot is created.
            slot: String::new(),
            local: options.local,
            integrity,
            valid_for_ns: 0,
        };
        Ok((record, capacity))
    }

    // The reader of a topic, as `options` say.
    fn input(&self, name: &str, ros_type: &str, options: &Options) -> Result<RawIn, Error> {
        let record = self.record(Direction::Subscription, name, ros_type, options)?;
        let mut raw = RawIn::open(&self.domain, record)?;
        raw.ask_wait_free(options.wait_free);
        Ok(raw)
    }

    /// Connects to a topic for reading, with default options.
    ///
    /// The name is resolved in the component's namespace and may be remapped.
    /// The topic can be opened before any writer exists. Use
    /// [`Self::connect_in_with`] to override the defaults.
    ///
    /// # Errors
    ///
    /// Returns an error if the topic name is invalid, an existing topic has
    /// a different type, or the input cannot be opened.
    pub fn connect_in<T: Message>(&mut self, name: &str) -> Result<In<T>, Error> {
        self.connect_in_with(name, Options::default())
    }

    /// Connects to a topic for reading.
    ///
    /// The topic does not need to exist yet: [`In::get`] returns `None` until someone writes it.
    pub fn connect_in_with<T: Message>(&mut self, name: &str, options: Options) -> Result<In<T>, Error> {
        Ok(In::new(self.input(name, T::TYPE, &options)?))
    }

    /// Connects to a topic for writing, with default options.
    ///
    /// Each writer has its own output storage. Use [`Self::connect_out_with`]
    /// to set options such as fixed capacity or retained history.
    ///
    /// # Errors
    ///
    /// Returns an error if the topic name is invalid, an existing topic has
    /// a different type, or the output cannot be created.
    pub fn connect_out<T: Message>(&mut self, name: &str) -> Result<Out<T>, Error> {
        self.connect_out_with(name, Options::default())
    }

    /// Connects to a topic for writing.
    ///
    /// A topic admits several writers, of this or other components; each one
    /// writes its own memory. Readers get the value published last, or one per writer.
    pub fn connect_out_with<T: Message>(&mut self, name: &str, options: Options) -> Result<Out<T>, Error> {
        self.connect_out_as(name, options, Class::Topic)
    }

    // Like `connect_out_with`, for what the library writes: its class says what it keeps.
    pub(crate) fn connect_out_as<T: Message>(
        &self,
        name: &str,
        options: Options,
        class: Class,
    ) -> Result<Out<T>, Error> {
        let (record, shape) = self.written(name, T::TYPE, &options, class)?;
        Ok(Out::new(RawOut::create(&self.domain, record, shape)?))
    }

    /// Connects for reading a topic whose type is only known by name.
    pub fn connect_in_dyn(&mut self, name: &str, ros_type: &str, options: Options) -> Result<DynIn, Error> {
        let raw = self.input(name, ros_type, &options)?;
        let codec = self.codec(name, ros_type)?;
        Ok(DynIn::new(raw, codec))
    }

    /// Connects for writing a topic whose type is only known by name.
    pub fn connect_out_dyn(&mut self, name: &str, ros_type: &str, options: Options) -> Result<DynOut, Error> {
        let (record, shape) = self.written(name, ros_type, &options, Class::Topic)?;
        let codec = self.codec(name, ros_type)?;
        Ok(DynOut::new(RawOut::create(&self.domain, record, shape)?, codec))
    }

    /// Connects for reading a topic as encoded bytes, with the type given by name.
    pub fn connect_in_bytes(&mut self, name: &str, ros_type: &str, options: Options) -> Result<BytesIn, Error> {
        let raw = self.input(name, ros_type, &options)?;
        // Its type, for the check of what a cycle accepts under a freshness contract (D-166).
        let codec = self.codec(name, ros_type)?;
        Ok(BytesIn::new(raw, codec))
    }

    /// Connects for writing a topic as encoded bytes, with the type given by name.
    pub fn connect_out_bytes(&mut self, name: &str, ros_type: &str, options: Options) -> Result<BytesOut, Error> {
        self.connect_out_bytes_as(name, ros_type, options, Class::Topic)
    }

    // Like `connect_out_bytes`, for what the library writes on behalf of a component: its
    // class says what it keeps.
    pub(crate) fn connect_out_bytes_as(
        &self,
        name: &str,
        ros_type: &str,
        options: Options,
        class: Class,
    ) -> Result<BytesOut, Error> {
        let (record, shape) = self.written(name, ros_type, &options, class)?;
        Ok(BytesOut::new(RawOut::create(&self.domain, record, shape)?))
    }

    /// The description of a type and of every type it uses, as the JSON text ROS 2
    /// hashes to identify it. Bindings build their message classes from it.
    pub fn type_description_json(&mut self, ros_type: &str) -> Result<String, Error> {
        Ok(self.registry().description(ros_type)?.hashable_json())
    }

    /// A type and every type it contains described as JSON: fields, constants and default
    /// values (see `crom_idl::describe`). Bindings that build messages at run time use it.
    pub fn describe_type(&mut self, ros_type: &str) -> Result<String, Error> {
        Ok(crom_idl::describe::describe(&mut self.registry(), ros_type)?)
    }

    /// Serves a service: the requests of every client arrive here. Several servers of
    /// one service all get every request; that is rarely what is wanted.
    pub fn serve<V: Service>(&mut self, name: &str) -> Result<Server<V>, Error> {
        self.serve_with(name, Options::default())
    }

    /// Like [`Component::serve`], with options: `capacity` is the largest request and
    /// the largest response.
    pub fn serve_with<V: Service>(&mut self, name: &str, options: Options) -> Result<Server<V>, Error> {
        Ok(Server::new(self.serve_bytes(name, V::TYPE, options)?))
    }

    /// Makes requests to a service. The service does not need to be served yet.
    pub fn client<V: Service>(&mut self, name: &str) -> Result<Client<V>, Error> {
        self.client_with(name, Options::default())
    }

    /// Like [`Component::client`], with options.
    pub fn client_with<V: Service>(&mut self, name: &str, options: Options) -> Result<Client<V>, Error> {
        Ok(Client::new(self.client_bytes(name, V::TYPE, options)?))
    }

    // The records of the hidden topics of a service (its requests; its replies, whose topic
    // each client's own reply topic is named under) and of the service itself.
    fn service_records(
        &self,
        direction: Direction,
        name: &str,
        service_type: &str,
        options: &Options,
    ) -> Result<ServiceRecords, Error> {
        let service = self.record(direction, name, service_type, options)?;
        let (ours, theirs) = match direction {
            Direction::ServiceServer => (Direction::Subscription, Direction::Publisher),
            _ => (Direction::Publisher, Direction::Subscription),
        };
        // Room for which request it is, before the message.
        let header = crate::service::HEADER;
        let mut request =
            self.unchecked_endpoint(ours, &service.topic, &format!("{service_type}_Request"), options, header)?;
        request.0.topic = format!("{}{}", service.topic, crom_core::endpoint::REQUEST_SUFFIX);
        let reply =
            self.unchecked_endpoint(theirs, &service.topic, &format!("{service_type}_Response"), options, header)?;
        Ok((service, request, reply))
    }

    // How large the messages of `ros_type` can be (see `shape::capacity`).
    fn capacity_of(&self, ros_type: &str, options: &Options, header: usize) -> Capacity {
        // What the type says is the limit even when the program declares where to start.
        let largest = Codec::new(&mut self.registry(), ros_type).ok().and_then(|codec| codec.max_size());
        crate::shape::capacity(options.capacity, largest, header)
    }

    /// Serves a service whose type is only known by name (`pkg/srv/Name`), as encoded messages.
    pub fn serve_bytes(&mut self, name: &str, service_type: &str, options: Options) -> Result<BytesServer, Error> {
        self.serve_bytes_as(name, service_type, options, Some(PortKind::Server))
    }

    // Like `serve_bytes`, for what the library serves on behalf of a component: it is not
    // rewired from outside.
    pub(crate) fn serve_bytes_shared(
        &self,
        name: &str,
        service_type: &str,
        options: Options,
    ) -> Result<BytesServer, Error> {
        self.serve_bytes_as(name, service_type, options, None)
    }

    fn serve_bytes_as(
        &self,
        name: &str,
        service_type: &str,
        options: Options,
        kind: Option<PortKind>,
    ) -> Result<BytesServer, Error> {
        let (service, (request, _), (reply, capacity)) =
            self.service_records(Direction::ServiceServer, name, service_type, &options)?;
        let shape = Shape::new(Class::Replies, capacity, &options, &reply.topic)?;
        // What was asked before this server was there is not its business: a server that
        // starts again must not do once more what another one may have done.
        let mut requests = RawIn::open(&self.domain, request)?;
        let _ = requests.take_each(&mut (), |_, _, _| Ok(()), |_, _, _| {});
        // Only then the reply topic of each client, which is what tells it that the server
        // is there: nothing asked once the server can be seen is thrown away (D-171).
        let file = crate::record::Announced::publish(&self.domain.endpoints_dir(), &service)?;
        let movable = Movable::new(&self.domain, service, Some(file), kind);
        Ok(BytesServer::new(&self.domain, requests, (reply, shape), movable))
    }

    /// Makes requests to a service whose type is only known by name, as encoded messages.
    pub fn client_bytes(&mut self, name: &str, service_type: &str, options: Options) -> Result<BytesClient, Error> {
        let (service, (request, capacity), (reply, _)) =
            self.service_records(Direction::ServiceClient, name, service_type, &options)?;
        let shape = Shape::new(Class::Requests, capacity, &options, &request.topic)?;
        served_as(&self.domain, &service)?;
        let requests = RawOut::create(&self.domain, request, shape)?;
        // Its own reply topic, named by the writer it asks with (D-171); all its servers
        // write there is for it, also what one that came first already wrote.
        let topic = crom_core::endpoint::reply_topic(&service.topic, requests.writer_id());
        let replies = RawIn::open(&self.domain, EndpointRecord { topic, transient_local: true, ..reply })?;
        let file = crate::record::Announced::publish(&self.domain.endpoints_dir(), &service)?;
        Ok(BytesClient::new(requests, replies, Movable::new(&self.domain, service, Some(file), Some(PortKind::Client))))
    }

    pub(crate) fn codec(&self, name: &str, ros_type: &str) -> Result<Codec, Error> {
        Codec::new(&mut self.registry(), ros_type).map_err(|e| match e {
            crom_idl::cdr::CdrError::Idl(e) => Error::Type(e),
            other => Error::Message { topic: name.to_string(), reason: other.to_string() },
        })
    }
}
