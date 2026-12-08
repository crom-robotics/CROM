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
use crate::io::{BytesIn, BytesOut, DynIn, DynOut, In, Message, Out, RawIn, RawOut};
use crate::param::ParamShared;
use crate::service::{BytesClient, BytesServer, Client, Server, Service};
use crate::Error;
use crom_core::domain::Domain;
use crom_core::endpoint::{Direction, EndpointFile, EndpointRecord};
use crom_core::names;
use crom_idl::cdr::Codec;
use crom_idl::{Registry, ShareDirs, Source, TypeHash};
use std::collections::BTreeSet;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

/// Per-connection settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Options {
    /// Largest message in bytes. Writers size their buffers with it.
    pub capacity: usize,
    /// How many readers a written topic admits at once.
    pub max_readers: u32,
    /// History depth announced on the ROS graph.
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
}

impl Default for Options {
    /// 64 KiB messages, 8 readers, ROS default QoS.
    fn default() -> Self {
        Options { capacity: 64 * 1024, max_readers: 8, depth: 10, reliable: true, transient_local: false, history: 0 }
    }
}

impl Options {
    /// Default options with another message capacity.
    pub fn with_capacity(capacity: usize) -> Self {
        Options { capacity, ..Self::default() }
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

    /// Where message definitions come from; by default the installed ROS packages.
    pub fn interfaces<T: Source>(self, source: T) -> ComponentBuilder<T> {
        ComponentBuilder {
            name: self.name,
            namespace: self.namespace,
            domain: self.domain,
            autostart: self.autostart,
            arguments: self.arguments,
            source,
        }
    }

    /// Creates the component.
    pub fn build(self) -> Result<Component<S>, Error> {
        names::node_fqn(&self.namespace, &self.name)?;
        let autostart = self.autostart.unwrap_or(self.domain.is_none());
        let domain = match self.domain {
            Some(d) => d,
            None => Domain::from_env()?,
        };
        domain.ensure_private()?;
        // A source of time that was killed left the clock claimed: it is the system's again.
        let _ = crom_shm::release_abandoned_clock(domain.shm_dir());
        if autostart {
            // It cannot fail the component: without a daemon, components still talk to each other.
            crate::daemon::ensure_running(&domain);
        }
        let node = names::node_fqn(&self.namespace, &self.name)?;
        let arguments = self.arguments.unwrap_or_else(|| std::env::args().collect());
        let params = Arc::new(ParamShared::new(node, &self.name, arguments.into_iter())?);
        Ok(Component {
            name: self.name,
            namespace: self.namespace,
            clock: Clock::of(&domain)?,
            domain,
            registry: Mutex::new(Registry::new(self.source)),
            params,
            life: Arc::new(AtomicU64::new(crate::State::Unconfigured as u64)),
            cycles: Arc::new(Mutex::new(BTreeSet::new())),
            follows: false,
        })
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
    // Its one life cycle, which its main cycle drives and its other cycles follow, and
    // the names of the cycles it has right now ("" is the main one).
    life: Arc<AtomicU64>,
    cycles: Arc<Mutex<BTreeSet<String>>>,
    // Its life cycle is the one of another component: see `follow`.
    follows: bool,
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

    /// The clock of the domain: the time of the application, which a simulator or a
    /// recording that is played back may drive. See [`Clock`].
    pub fn clock(&self) -> &Clock {
        &self.clock
    }

    /// What time it is, nanoseconds since the Unix epoch, by the clock of the domain.
    /// Inside a step, the instant of the cycle (`ctx.now_ns()`) is the one to use: it is
    /// the same for the whole step.
    pub fn now_ns(&self) -> i64 {
        self.clock.now_ns()
    }

    /// Resolves a topic name against this component's namespace and name.
    pub fn resolve(&self, name: &str) -> Result<String, Error> {
        Ok(names::resolve(&self.namespace, &self.name, name)?)
    }

    pub(crate) fn params(&self) -> &Arc<ParamShared> {
        &self.params
    }

    pub(crate) fn life(&self) -> &Arc<AtomicU64> {
        &self.life
    }

    pub(crate) fn cycles(&self) -> &Arc<Mutex<BTreeSet<String>>> {
        &self.cycles
    }

    pub(crate) fn follows(&self) -> bool {
        self.follows
    }

    /// Makes the life cycle of `leader` the life cycle of this component too: several
    /// components of one process that are configured, activated and shut down as one.
    ///
    /// From then on every cycle of this component follows where the main cycle of the
    /// leader takes it: their steps run while the leader is active, and they end when
    /// it is shut down. Whoever asks this component for a transition is told that it is
    /// not its to make. Call it before the component has any cycle.
    pub fn follow<T: Source>(&mut self, leader: &Component<T>) -> Result<(), Error> {
        let name = names::node_fqn(&self.namespace, &self.name)?;
        let wrong = |reason: &str| Error::Cycle { name: name.clone(), reason: reason.to_string() };
        if Arc::ptr_eq(&self.life, leader.life()) {
            return Err(wrong("it cannot follow itself, nor a component it already follows"));
        }
        if !self.cycles.lock().unwrap_or_else(|e| e.into_inner()).is_empty() {
            return Err(wrong("it already has cycles: whose life cycle it follows is said before"));
        }
        self.life = leader.life().clone();
        self.follows = true;
        Ok(())
    }

    /// Where the component is in its life: what its main cycle last made of it (or the
    /// main cycle of the component it follows). A component whose main cycle never
    /// started is unconfigured.
    pub fn state(&self) -> crate::State {
        crate::State::from_code(self.life.load(Ordering::SeqCst)).unwrap_or(crate::State::Unconfigured)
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
        let topic = self.resolve(name)?;
        let description = self.registry().description(ros_type)?;
        let type_hash: TypeHash = description.hash();
        Ok(EndpointRecord {
            direction,
            pid: std::process::id(),
            namespace: self.namespace.clone(),
            node: self.name.clone(),
            topic,
            ros_type: ros_type.to_string(),
            type_hash,
            capacity: options.capacity as u64,
            depth: options.depth,
            reliable: options.reliable,
            transient_local: options.transient_local,
            byte_buffer: description.has_byte_buffer(),
            // Given when the slot is created.
            slot: String::new(),
        })
    }

    /// Connects to a topic for reading, with default options.
    pub fn connect<T: Message>(&mut self, name: &str) -> Result<In<T>, Error> {
        self.connect_with(name, Options::default())
    }

    /// Connects to a topic for reading.
    ///
    /// The topic does not need to exist yet: [`In::get`] returns `None` until someone writes it.
    pub fn connect_with<T: Message>(&mut self, name: &str, options: Options) -> Result<In<T>, Error> {
        let record = self.record(Direction::Subscription, name, T::TYPE, &options)?;
        Ok(In::new(RawIn::open(&self.domain, record)?))
    }

    /// Connects to a topic for writing, with default options.
    pub fn connect_out<T: Message>(&mut self, name: &str) -> Result<Out<T>, Error> {
        self.connect_out_with(name, Options::default())
    }

    /// Connects to a topic for writing.
    ///
    /// A topic admits several writers, of this or other components; each one
    /// writes its own memory. Readers get the value published last, or one per writer.
    pub fn connect_out_with<T: Message>(&mut self, name: &str, options: Options) -> Result<Out<T>, Error> {
        let record = self.record(Direction::Publisher, name, T::TYPE, &options)?;
        Ok(Out::new(RawOut::create(&self.domain, record, &options)?))
    }

    /// Connects for reading a topic whose type is only known by name.
    pub fn connect_dyn(&mut self, name: &str, ros_type: &str, options: Options) -> Result<DynIn, Error> {
        let record = self.record(Direction::Subscription, name, ros_type, &options)?;
        let codec = self.codec(name, ros_type)?;
        Ok(DynIn::new(RawIn::open(&self.domain, record)?, codec))
    }

    /// Connects for writing a topic whose type is only known by name.
    pub fn connect_out_dyn(&mut self, name: &str, ros_type: &str, options: Options) -> Result<DynOut, Error> {
        let record = self.record(Direction::Publisher, name, ros_type, &options)?;
        let codec = self.codec(name, ros_type)?;
        Ok(DynOut::new(RawOut::create(&self.domain, record, &options)?, codec))
    }

    /// Connects for reading a topic as encoded bytes, with the type given by name.
    pub fn connect_bytes(&mut self, name: &str, ros_type: &str, options: Options) -> Result<BytesIn, Error> {
        let record = self.record(Direction::Subscription, name, ros_type, &options)?;
        Ok(BytesIn::new(RawIn::open(&self.domain, record)?))
    }

    /// Connects for writing a topic as encoded bytes, with the type given by name.
    pub fn connect_out_bytes(&mut self, name: &str, ros_type: &str, options: Options) -> Result<BytesOut, Error> {
        self.connect_out_bytes_shared(name, ros_type, options)
    }

    // Like `connect_out_bytes`, for what the library connects on behalf of a component.
    pub(crate) fn connect_out_bytes_shared(
        &self,
        name: &str,
        ros_type: &str,
        options: Options,
    ) -> Result<BytesOut, Error> {
        let record = self.record(Direction::Publisher, name, ros_type, &options)?;
        Ok(BytesOut::new(RawOut::create(&self.domain, record, &options)?))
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

    // The records of the two hidden topics of a service and of the service itself.
    fn service_records(
        &self,
        direction: Direction,
        name: &str,
        service_type: &str,
        options: &Options,
    ) -> Result<(EndpointRecord, EndpointRecord, EndpointRecord, Options), Error> {
        let service = self.record(direction, name, service_type, options)?;
        // Room for who asked and which request it is, before the message.
        let inner = Options { capacity: options.capacity + 16, ..*options };
        let (ours, theirs) = match direction {
            Direction::ServiceServer => (Direction::Subscription, Direction::Publisher),
            _ => (Direction::Publisher, Direction::Subscription),
        };
        let mut request = self.record(ours, &service.topic, &format!("{service_type}_Request"), &inner)?;
        request.topic = format!("{}{}", service.topic, crom_core::endpoint::REQUEST_SUFFIX);
        let mut reply = self.record(theirs, &service.topic, &format!("{service_type}_Response"), &inner)?;
        reply.topic = format!("{}{}", service.topic, crom_core::endpoint::REPLY_SUFFIX);
        Ok((service, request, reply, inner))
    }

    /// Serves a service whose type is only known by name (`pkg/srv/Name`), as encoded messages.
    pub fn serve_bytes(&mut self, name: &str, service_type: &str, options: Options) -> Result<BytesServer, Error> {
        self.serve_bytes_shared(name, service_type, options)
    }

    // Like `serve_bytes`, for what the library serves on behalf of a component.
    pub(crate) fn serve_bytes_shared(
        &self,
        name: &str,
        service_type: &str,
        options: Options,
    ) -> Result<BytesServer, Error> {
        let (service, request, reply, inner) =
            self.service_records(Direction::ServiceServer, name, service_type, &options)?;
        let history = if options.history == 0 { crate::service::REPLY_HISTORY } else { options.history };
        // What was asked before this server was there is not its business: a server that
        // starts again must not do once more what another one may have done.
        let mut requests = RawIn::open(&self.domain, request)?;
        let _ = requests.take_each(|_, _| Ok(()));
        // Only then the replies, which is what tells a client that the server is there:
        // nothing asked once the server can be seen is thrown away.
        let replies = RawOut::create(&self.domain, reply, &Options { history, ..inner })?;
        let file = EndpointFile::publish(&self.domain.endpoints_dir(), &service)?;
        Ok(BytesServer::new(requests, replies, service.topic, file))
    }

    /// Makes requests to a service whose type is only known by name, as encoded messages.
    pub fn client_bytes(&mut self, name: &str, service_type: &str, options: Options) -> Result<BytesClient, Error> {
        let (service, request, reply, inner) =
            self.service_records(Direction::ServiceClient, name, service_type, &options)?;
        let history = if options.history == 0 { crate::service::REQUEST_HISTORY } else { options.history };
        let replies = RawIn::open(&self.domain, reply)?;
        let requests = RawOut::create(&self.domain, request, &Options { history, ..inner })?;
        let file = EndpointFile::publish(&self.domain.endpoints_dir(), &service)?;
        Ok(BytesClient::new(requests, replies, service.topic, file))
    }

    pub(crate) fn codec(&self, name: &str, ros_type: &str) -> Result<Codec, Error> {
        Codec::new(&mut self.registry(), ros_type).map_err(|e| match e {
            crom_idl::cdr::CdrError::Idl(e) => Error::Type(e),
            other => Error::Message { topic: name.to_string(), reason: other.to_string() },
        })
    }
}
