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

//! The gateway: local endpoint records on one side, Zenoh on the other.

use crate::common::Common;
use crate::numbering::{Gaps, Numbering};
use crate::services::{Context, Services, SlotReader, Step};
use crate::slot::GatewaySlot;
use crate::timeline::{self, Change, Clocks};
use crom::blackbox::Kind;
use crom::shape::Class;
use crom::DomainTable as _;
use crom_core::domain::Domain;
use crom_core::endpoint::{lineage, scan, Direction, EndpointRecord};
use crom_core::graph::{GraphEntry, GraphKind, GraphSnapshot};
use crom_core::names::node_fqn;
use crom_idl::sha256;
use crom_shm::integrity::Verdict;
use crom_zenoh::protocol::{
    topic_key, Attachment, Durability, Endpoint, Entity, EntityKind, Liveliness, Qos, QosDuration, Reliability,
    CPU_BACKEND, LIVELINESS_PREFIX,
};
use crom_zenoh::session::{
    Config, Congestion, Publisher, Queryable, SampleKind, Session, SessionError, Subscriber, Token,
};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::fmt;
use std::path::PathBuf;

// Where a record is, as the key of the maps of records: its path as bytes, which compare at
// once (a `PathBuf` compares component by component, a cost the control thread paid on every
// look, D-135).
pub(crate) type RecordKey = std::ffi::OsString;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// How soon after a change outside the gateway looks again: at once for a person, and
/// long enough for the changes that come together to be seen together.
const REACT_AFTER: Duration = Duration::from_millis(2);
// The longest the control thread goes without looking at everything again, for what does not
// ring the bell of the domain (D-135).
const FULL_EVERY: Duration = Duration::from_secs(10);
/// How long a forwarder sleeps at most before checking whether it must stop.
const FORWARD_WAIT: Duration = Duration::from_secs(60);
// How long a forwarder waits at a time for a sample it lent to come back (D-115).
const GIVEN_BACK_SLICE: Duration = Duration::from_millis(50);
/// Pause between attempts to attach to a topic whose writer is not there.
const RETRY: Duration = Duration::from_millis(20);
/// How the writer ids of the gateway start in the topics it brings in: external
/// publishers share its slot.
pub const GATEWAY_WRITER: &str = crom_core::endpoint::GATEWAY_WRITER;
/// Where gateways tell each other which machine they are: `@crom/<domain>/<session>/<host>`.
pub const DAEMON_PREFIX: &str = "@crom";

/// Gateway settings.
#[derive(Debug, Clone)]
pub struct GatewayConfig {
    /// Domain served.
    pub domain: Domain,
    /// Zenoh session configuration.
    pub zenoh: Config,
    /// The longest the endpoint records go without a look (they are read at once when a
    /// program rings, D-96).
    pub scan_period: Duration,
    /// Print what happens to stderr.
    pub verbose: bool,
    /// Name of this machine for the other gateways; by default, the host name.
    pub host: Option<String>,
    /// Which clock the domain keeps when nobody pinned it (`crom clock pin`).
    pub clock: ClockPolicy,
    /// Where the definitions of the types are, to find the headers whose stamps are moved
    /// to this machine's clock; by default, the packages of the environment.
    pub interfaces: crom_idl::ShareDirs,
    /// This machine is the reference of the common time of the domain (D-27).
    pub time_reference: bool,
    /// What this daemon tells others its clock says is this far from it: a machine whose
    /// clock is off, to try the common time on one computer. Zero otherwise.
    pub pretend_clock_offset_ns: i64,
    /// Where the router is expected, for `crom why` and `crom security`; empty if nobody asks.
    pub router_at: String,
    /// The security this daemon started with: while it runs, a change of `crom security`
    /// is reported, to be taken at the next start.
    pub security: Option<crom_core::security::SessionSource>,
    /// What may leave and enter the machine; by default everything (D-77).
    pub policy: crate::policy::Policy,
    /// How long a world of Gazebo driven in lockstep may take to answer or to reach an
    /// instant, and the cycles to run theirs (D-62 (2)).
    pub conduct_patience: Duration,
    /// Its way in and out of ROS 2 under real-time scheduling, at [`RELAY_PRIORITY`], when the
    /// system allows it (D-193); on by default.
    pub realtime: bool,
}

/// The priority of the threads that carry messages between the domain and ROS 2 (D-193):
/// above every ordinary thread, below the steps of every component with a deadline shorter
/// than ten thousand seconds ([`crom_shm::rt::priority_for`]), so that ordinary load never
/// delays them and they never delay a cycle.
pub const RELAY_PRIORITY: i32 = 10;

/// Which clock the domain keeps.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ClockPolicy {
    /// The one of `/clock` while a node publishes it, as a node of ROS 2 with
    /// `use_sim_time` does; the one of the system otherwise.
    Auto,
    /// The one of the system, whoever publishes `/clock`.
    System,
    /// The one of `/clock`: it stands still at zero until somebody says what time it is.
    Sim,
    /// The one of a world of Gazebo, driven by the daemon in lockstep with the cycles
    /// (D-62 (2)): the world runs to the next instant a cycle is due, and waits for it.
    Gazebo(String),
}

impl ClockPolicy {
    /// The policy a pin names: `system`, `sim`, or `gazebo` with the name of its world
    /// (`gazebo:<world>` or `gazebo <world>`; `default` if none).
    pub fn from_pin(text: &str) -> Option<Self> {
        Some(match crom::clock::Pin::parse(text).ok()? {
            crom::clock::Pin::System => ClockPolicy::System,
            crom::clock::Pin::Sim => ClockPolicy::Sim,
            crom::clock::Pin::Gazebo(world) => ClockPolicy::Gazebo(world),
        })
    }
}

// How long `/clock` may be missing from the graph before the clock is the system's again:
// what is announced comes and goes for a moment while the graph is discovered.
const CLOCK_GRACE: Duration = Duration::from_secs(2);
// How long after a world of Gazebo could not be driven it is tried again.
const CONDUCT_RETRY: Duration = Duration::from_secs(5);

// How long after the thread of the modes failed to start it is tried again (D-168).
const MODES_RETRY: Duration = Duration::from_secs(1);
// The number of the daemon as a client of the world it drives.
const CONDUCT_ENTITY: u32 = u32::MAX - 1;

impl GatewayConfig {
    /// Default settings: told when records change (D-96) and looked at every second anyway,
    /// quiet.
    pub fn new(domain: Domain, zenoh: Config) -> Self {
        GatewayConfig {
            domain,
            zenoh,
            scan_period: Duration::from_secs(1),
            verbose: false,
            host: None,
            clock: ClockPolicy::Auto,
            interfaces: crom_idl::ShareDirs::from_env(),
            time_reference: false,
            pretend_clock_offset_ns: 0,
            router_at: String::new(),
            security: None,
            policy: crate::policy::Policy::default(),
            conduct_patience: crate::conduct::PATIENCE,
            realtime: true,
        }
    }
}

/// Why the gateway could not start.
#[derive(Debug)]
pub enum GatewayError {
    /// Zenoh session failure.
    Session(SessionError),
    /// File system failure.
    Io(std::io::Error),
    /// Another gateway already serves the domain on this machine.
    AlreadyRunning,
}

impl fmt::Display for GatewayError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            GatewayError::Session(e) => write!(f, "{e}"),
            GatewayError::Io(e) => write!(f, "{e}"),
            GatewayError::AlreadyRunning => write!(f, "another cromd already serves this domain"),
        }
    }
}

impl std::error::Error for GatewayError {}

// What the gateway counts, written once: the live counters and the snapshot made of them.
macro_rules! counters {
    ($($(#[doc = $doc:literal])* $name:ident,)*) => {
        #[derive(Debug, Default)]
        pub(crate) struct Counters {
            $(pub(crate) $name: AtomicU64,)*
        }

        /// A snapshot of what the gateway has done and currently holds.
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
        pub struct Stats {
            $($(#[doc = $doc])* pub $name: u64,)*
        }

        impl Counters {
            fn snapshot(&self) -> Stats {
                Stats { $($name: self.$name.load(Ordering::SeqCst),)* }
            }
        }
    };
}

counters! {
    /// Complete passes over the endpoint records.
    scans,
    /// Samples sent from shared memory to Zenoh.
    forwarded_out,
    /// Of those, the ones lent to Zenoh from the store, uncopied (D-115).
    lent_out,
    /// Samples written from Zenoh into shared memory.
    forwarded_in,
    /// External samples discarded (too large for the readers' capacity).
    dropped_in,
    /// Record files that could not be understood.
    bad_records,
    /// Other failures (declarations refused, shared memory errors).
    errors,
    /// Local nodes announced right now.
    nodes,
    /// Local endpoints announced right now.
    endpoints,
    /// Local writers being forwarded to Zenoh right now.
    outbound,
    /// External topics being brought into shared memory right now.
    inbound,
    /// Requests from outside handed to local servers of services.
    calls_in,
    /// Replies of local servers sent outside.
    replies_out,
    /// Requests of local clients asked outside.
    calls_out,
    /// Answers from outside handed to local clients.
    replies_in,
    /// Local services offered outside right now.
    services_served,
    /// Services served outside that local clients can ask right now.
    services_called,
    /// Samples of checked topics refused as they came, their check not matching (D-110).
    refused_in,
    /// Samples of checked topics not sent, their check not matching here (D-110).
    refused_out,
    /// Samples of a topic with a history that were gone before they could be sent: the
    /// writer kept its last ones and the forwarder fell further behind (said in the log).
    missed_out,
    /// Messages of writers outside that never came: jumps in their numbers, told to the
    /// readers here as lost (D-175).
    lost_in,
    /// Requests of local clients asked outside that got no answer (D-175): each told to its
    /// client as an answer lost.
    queries_lost,
    /// Requests of local clients overwritten in their histories before the gateway read them
    /// to ask outside: told to their clients as requests lost (D-171).
    requests_lost,
    /// Puts that waited for the link 50 ms or more (congestion control `Block`, D-175).
    puts_waited,
    /// The longest wait of a put for the link, in milliseconds.
    put_wait_max_ms,
}

/// A running gateway. Stops when dropped.
#[derive(Debug)]
pub struct Gateway {
    counters: Arc<Counters>,
    // Its thread of control: stopped (woken wherever it sleeps, D-96) and joined when dropped.
    _control: crom_shm::Worker,
    zid: String,
    // The other daemons of the domain, as the state hears them.
    hosts: Arc<Mutex<crate::rewire::Daemons>>,
}

// What time it is by the clock files are stamped with (coarser than the system's: a
// file written a moment later can carry an earlier time than SystemTime::now said).
fn file_time_now(dir: &std::path::Path) -> std::time::SystemTime {
    let mark = dir.join(format!(".cromd-start-{}", std::process::id()));
    let time = std::fs::write(&mark, b"").and_then(|()| std::fs::metadata(&mark)?.modified());
    let _ = std::fs::remove_file(&mark);
    // Nowhere to write: the system's clock, nearly as good.
    time.unwrap_or_else(|_| std::time::SystemTime::now())
}

// The pin a daemon before this one left. Only one written before this daemon started:
// a pin is only taken while a daemon holds the lock, so a newer one is for this daemon
// (`crom clock pin` asked while it was still opening its session), and stays.
// Whether the process of a record that is no longer alive died without closing: whoever
// removes the file decides it. A process that closed removed its records itself (perhaps
// between the scan and this), and then there is nothing to free nor to say.
fn died_without_closing(record: &std::path::Path) -> bool {
    std::fs::remove_file(record).is_ok()
}

fn remove_stale_pin(pin: &std::path::Path, started: std::time::SystemTime) {
    let written = std::fs::metadata(pin).and_then(|m| m.modified());
    // Stamped by the same clock as `started`: one written after it is not older.
    if written.is_ok_and(|w| w < started) {
        let _ = std::fs::remove_file(pin);
    }
}

// Opens the Zenoh session. With real time (D-193), from a thread under `SCHED_FIFO` at
// RELAY_PRIORITY, or at the priority the daemon was started with: the threads Zenoh makes for it, which receive from ROS 2 and send to it,
// inherit that scheduling, as Linux gives new threads that of their maker. The daemon's own
// threads are workers, which leave it. Refused by the system, the daemon says so once and goes
// on with ordinary scheduling.
fn open_session(config: &GatewayConfig) -> Result<(Session, Option<i32>), GatewayError> {
    // Started under real time by whoever started it (`cromd: realtime:` of crom deploy, which
    // systemd gives the whole process): its threads keep that priority, not a lower one.
    let given = crom_shm::rt::current_priority();
    if !config.realtime || given.is_some() {
        return Ok((Session::open(&config.zenoh).map_err(GatewayError::Session)?, given));
    }
    let (opened, entered) = crom_shm::run_under_priority("cromd-open", RELAY_PRIORITY, || Session::open(&config.zenoh));
    let refused = entered.err().map(|e| e.to_string());
    let session = opened.map_err(GatewayError::Session)?;
    match refused {
        Some(why) => {
            eprintln!("cromd: its way in and out of ROS 2 runs with ordinary scheduling, which load can delay: {why}");
            Ok((session, None))
        }
        None => Ok((session, Some(RELAY_PRIORITY))),
    }
}

impl Gateway {
    /// Opens the Zenoh session and starts serving the domain.
    pub fn start(config: GatewayConfig) -> Result<Self, GatewayError> {
        config.domain.ensure_private().map_err(|e| GatewayError::Io(std::io::Error::other(e.to_string())))?;
        // One gateway per domain and machine: two would announce everything twice. The
        // kernel releases the lock when this process ends, however it ends.
        let started = file_time_now(config.domain.shm_dir());
        let lock = crom_shm::FileLock::try_acquire(&config.domain.daemon_lock())
            .map_err(GatewayError::Io)?
            .ok_or(GatewayError::AlreadyRunning)?;
        // What a daemon that died said is not what this one says: taken away before anyone
        // reads it (D-118). Then what the processes that are gone left.
        let d = &config.domain;
        for said in [d.daemon_network(), d.daemon_clock(), d.daemon_mode(), d.daemon_restarts(), d.graph_file()] {
            let _ = std::fs::remove_file(said);
        }
        let swept = crom::sweep::domain(d);
        if swept.total() > 0 {
            eprintln!("cromd: took away {} file(s) that processes that are gone left", swept.total());
        }
        let (session, relay) = open_session(&config)?;
        let zid = session.zid();
        let counters = Arc::new(Counters::default());

        // What wakes the control thread (D-96): the bell of the domain, rung by whatever
        // changes (records, deaths, pins, and here what changes outside).
        let news = Arc::new(
            crom_shm::Epoch::open(config.domain.shm_dir())
                .map_err(|e| GatewayError::Io(std::io::Error::other(e.to_string())))?,
        );
        // Every graph entity that is not ours, by its token.
        let external: Arc<Mutex<BTreeMap<String, Entity>>> = Arc::new(Mutex::new(BTreeMap::new()));
        let (ext, own_zid, changed) = (external.clone(), zid.clone(), news.clone());
        let liveliness = session
            .declare_liveliness_subscriber(&format!("{LIVELINESS_PREFIX}/{}/**", config.domain.id()), true, move |s| {
                let Ok(entity) = Entity::parse(s.key) else { return };
                if entity.zid == own_zid {
                    return;
                }
                let mut map = ext.lock().unwrap_or_else(|e| e.into_inner());
                match s.kind {
                    SampleKind::Put => {
                        map.insert(s.key.to_string(), entity);
                    }
                    SampleKind::Delete => {
                        map.remove(s.key);
                    }
                }
                drop(map);
                // A subscriber that just arrived gets its data now, not a scan later.
                changed.ring_daemon();
            })
            .map_err(GatewayError::Session)?;

        // Which machine each of the other gateways is, by its session.
        let host = crom_core::host::machine_label(config.host.as_deref());
        let hosts: Arc<Mutex<crate::rewire::Daemons>> = Arc::default();
        let origins = crate::wire_check::Origins::default();
        let daemons_key = format!("{DAEMON_PREFIX}/{}", config.domain.id());
        let (known, own_zid, heard) = (hosts.clone(), zid.clone(), origins.clone());
        let daemons = session
            .declare_liveliness_subscriber(&format!("{daemons_key}/**"), true, move |s| {
                let mut parts = s.key.rsplitn(3, '/');
                let (Some(host), Some(session)) = (parts.next(), parts.next()) else { return };
                if session == own_zid {
                    return;
                }
                // What a CROM daemon sends always carries its check (D-185).
                heard.heard(session);
                let mut map = known.lock().unwrap_or_else(|e| e.into_inner());
                match s.kind {
                    SampleKind::Put => map.arrived(session, host),
                    SampleKind::Delete => map.left(session, std::time::Instant::now()),
                }
            })
            .map_err(GatewayError::Session)?;
        let presence = session.declare_token(&format!("{daemons_key}/{zid}/{host}")).map_err(GatewayError::Session)?;
        // Rewiring for the programs of this machine and the daemons of the others.
        let rewire = crate::rewire::Rewire::start(&session, &config.domain, &zid, &host, hosts.clone())
            .map_err(|e| GatewayError::Io(std::io::Error::other(e)))?;
        // Without it, the readers look at /proc as before: worth a warning, not a failure.
        let lifelines = match crom_shm::lifeline::Watcher::start(config.domain.shm_dir()) {
            Ok(watcher) => Some(watcher),
            Err(e) => {
                eprintln!("cromd: the writers of this machine are not watched ({e}): readers look at /proc");
                None
            }
        };

        // The clock of the domain: read to stamp what comes from outside, and driven by
        // `/clock` when it has to be (see `sync_clock`). A new daemon starts unpinned.
        let shm = |e: crom_shm::Error| GatewayError::Io(std::io::Error::other(e.to_string()));
        let clock = Arc::new(crom_shm::ClockReader::open(config.domain.shm_dir()).map_err(shm)?);
        remove_stale_pin(&config.domain.daemon_clock_pin(), started);
        // One voice for the daemon from here on: what it says goes to its log and its box.
        let voice = crate::blackbox::Voice::default();
        let common = Common::start(&session, &config, &zid, &host, clock.clone(), voice.clone())
            .map_err(GatewayError::Session)?;
        // The descriptions of the types of the nodes of this machine, for ROS 2 (Aud-31).
        let describer = crate::type_description::Describer::new(config.interfaces.clone()).map(Arc::new);

        let mut state = State {
            config,
            relay,
            clock,
            sim_clock: None,
            clock_missing: None,
            conductor: None,
            conduct_failed: None,
            modes: None,
            modes_unread: None,
            modes_failed: None,
            supervision: Arc::default(),
            supervisor: None,
            supervisor_unread: None,
            voice,
            blackbox: None,
            audit: None,
            given_back: None,
            outflow: Arc::default(),
            arrivals: Arc::default(),
            clock_status: String::new(),
            sources_written: None,
            kept_readers: BTreeSet::new(),
            kept_said: BTreeSet::new(),
            router_reached: None,
            network_written: None,
            security_changed: false,
            common,
            outside_clocks: Arc::new(Mutex::new(Clocks::default())),
            session,
            zid: zid.clone(),
            counters: counters.clone(),
            external,
            _liveliness: liveliness,
            hosts: hosts.clone(),
            origins,
            host,
            _daemons: daemons,
            _presence: presence,
            _rewire: rewire,
            _lifelines: lifelines,
            _lock: lock,
            written_graph: None,
            next_id: 0,
            nodes: BTreeMap::new(),
            describer,
            described_stale: true,
            locals: BTreeMap::new(),
            outbound: BTreeMap::new(),
            numbering: BTreeMap::new(),
            last_look: None,
            inbound: BTreeMap::new(),
            services: Services::default(),
            service_gid: None,
            reported: BTreeSet::new(),
            known_records: BTreeMap::new(),
            told_qos: BTreeSet::new(),
            orphans: BTreeSet::new(),
        };
        let control = crom_shm::Worker::spawn("cromd-control", move |stop_flag| {
            // An essential thread: it looks at least every scan period, and answers then (Aud-9).
            let pulse = crate::health::register("control", || {});
            // What changes rings the bell (records, deaths, the graph outside): then everything is
            // looked at again. Otherwise only what has its time (clock, modes, restarts, network),
            // and everything again at most every FULL_EVERY, for what does not ring (D-135).
            let mut rang = true;
            let mut again = false;
            let mut full_at: Option<Instant> = None;
            while !stop_flag.stopped() {
                pulse.answer();
                // Read before looking: what rings while it looks is not missed.
                let seen = news.daemon_bell();
                // A change is looked at twice, at once and on the next look: what it starts
                // ends after the first (a forwarder that stops leaves an orphan slot behind).
                let full = rang || again || full_at.map_or(true, |at| at.elapsed() >= FULL_EVERY);
                state.tick(full);
                again = rang;
                if full {
                    full_at = Some(Instant::now());
                }
                // Until something changes (the bell), at most a scan period (what has its
                // time: the network, the common clock).
                // Never back to back: a burst of changes is one look, a moment later.
                let wait =
                    state.common.wake_within().map_or(state.config.scan_period, |w| w.min(state.config.scan_period));
                rang = news.wait_daemon(seen, Some(stop_flag), wait);
                if rang {
                    std::thread::sleep(REACT_AFTER);
                }
            }
            // The modes are kept no more; what it said of them goes with it. The restarts too.
            state.modes = None;
            state.supervisor = None;
            let _ = std::fs::remove_file(state.config.domain.daemon_mode());
            // A pin lasts as long as the daemon; what it said of the clock too.
            let _ = std::fs::remove_file(state.config.domain.daemon_clock_pin());
            let _ = std::fs::remove_file(state.config.domain.daemon_clock());
            let _ = std::fs::remove_file(state.config.domain.daemon_network());
            // Dropping the state stops the forwarders and withdraws every token.
        })
        .map_err(GatewayError::Io)?;
        Ok(Gateway { counters, _control: control, zid, hosts })
    }

    /// Zenoh session id of the gateway.
    pub fn zid(&self) -> &str {
        &self.zid
    }

    /// What the gateway has done so far.
    pub fn stats(&self) -> Stats {
        self.counters.snapshot()
    }

    /// Whether the daemon of another machine of the domain is there (D-191): that machine
    /// is at work, and this daemon is the way to it.
    pub fn others_live(&self) -> bool {
        !self.hosts.lock().unwrap_or_else(|e| e.into_inner()).live.is_empty()
    }
}

struct NodeEntry {
    id: u32,
    refs: usize,
    _token: Token,
    // Its `get_type_description`, answered here (Aud-31): its token and its queryable.
    _described: Option<(Token, Queryable)>,
}

struct Local {
    record: EndpointRecord,
    node: String,
    entity_id: u32,
    _token: Token,
}

// A forwarder: its thread stopped and joined when dropped.
struct Outbound {
    _worker: crom_shm::Worker,
    // The record of the slot it reads, and how many times its writer had grown then.
    path: RecordKey,
    topic: String,
    grown: u32,
    // The processor its writer's cycles are tied to, plus one; 0: none. The forwarder runs
    // there (D-134).
    cpu: Arc<AtomicU64>,
    // Who writes it: the process and the node whose cycles are looked at.
    writer: (u32, String),
}

// What one look of the outbound side saw.
struct LastLook {
    // The ids of the local writers.
    writers: BTreeSet<String>,
    // What subscribers outside listened to: (topic, type).
    listened: BTreeSet<(String, String)>,
}

struct Inbound {
    ros_type: String,
    capacity: u64,
    depth: u32,
    // A local reader wants what was published before it arrived.
    latched: bool,
    // A local reader wants it checked (D-110).
    integrity: bool,
    // Where the samples travel on Zenoh, and the publishers outside already asked for
    // what they keep.
    key: String,
    asked: BTreeSet<String>,
    sink: Arc<InboundSink>,
    // Dropped first, so that no callback runs while the writer goes away.
    _subscriber: Subscriber,
}

struct State {
    // The real-time priority its way in and out of ROS 2 has, if the system gave it (D-193).
    relay: Option<i32>,
    config: GatewayConfig,
    clock: Arc<crom_shm::ClockReader>,
    // While the clock follows `/clock`; dropped, it is the one of the system again.
    // Before the session.
    sim_clock: Option<SimClock>,
    // Since when no node publishes `/clock`.
    clock_missing: Option<Instant>,
    // Driving a world of Gazebo (D-62 (2)); when it last failed, and why, said once.
    conductor: Option<crate::conduct::Conductor>,
    conduct_failed: Option<(Instant, String)>,
    // The modes of the machine (D-105), kept while the domain has a table of them.
    modes: Option<crate::modes::Manager>,
    // A table of modes that could not be read, said once.
    modes_unread: Option<String>,
    // When the thread of the modes last failed to start: tried again after MODES_RETRY.
    modes_failed: Option<Instant>,
    // The restarts of the machine (D-112), kept while the domain has a table of them; what
    // they share with the modes; a table that could not be read, said once.
    supervision: Arc<crate::supervise::Shared>,
    supervisor: Option<crate::supervise::Supervisor>,
    supervisor_unread: Option<String>,
    // How the daemon tells what happens (its log and the black box), and the archiver of the box.
    voice: crate::blackbox::Voice,
    blackbox: Option<crate::blackbox::Archiver>,
    // The record of who did what, kept on disk always (D-140).
    audit: Option<crate::audit::Keeper>,
    // The clock the conductor gave back when the pin changed, for whoever follows `/clock`.
    given_back: Option<crom::ClockDriver>,
    // What the forwarders sent and what came in, for the conductor.
    outflow: Arc<crate::conduct::Outflow>,
    arrivals: Arc<crate::conduct::Arrivals>,
    // What the daemon says of the clock, as it last said it.
    clock_status: String,
    // When what the clocks outside do was last written.
    sources_written: Option<Instant>,
    // Topics read here by endpoints that stay on this machine: what they read is not freed.
    kept_readers: BTreeSet<String>,
    // The endpoints kept here, already said in the log.
    kept_said: BTreeSet<RecordKey>,
    // Whether the router was reached when last said, and when that was written.
    router_reached: Option<bool>,
    network_written: Option<Instant>,
    security_changed: bool,
    // The common time of the machines of the domain (D-27). Before the session.
    common: Common,
    // The clocks of the publishers outside, shared by every topic that comes in (D-28).
    outside_clocks: Arc<Mutex<Clocks>>,
    session: Session,
    zid: String,
    counters: Arc<Counters>,
    external: Arc<Mutex<BTreeMap<String, Entity>>>,
    _liveliness: Subscriber,
    // The other gateways: machine of each, by session, and the machines that left.
    hosts: Arc<Mutex<crate::rewire::Daemons>>,
    // The CROM daemons heard of, whose messages carry their check (D-185).
    origins: crate::wire_check::Origins,
    host: String,
    _daemons: Subscriber,
    _presence: Token,
    // Rewiring for this machine's programs and the other daemons; goes with the state.
    _rewire: crate::rewire::Rewire,
    // Who of this machine dies, marked as soon as the kernel says it (D-47): the readers
    // know it without a system call while this runs. Stops with the state.
    _lifelines: Option<crom_shm::lifeline::Watcher>,
    // Held for as long as the gateway runs.
    _lock: crom_shm::FileLock,
    // Text of the graph snapshot on disk, to rewrite it only when it changes.
    written_graph: Option<String>,
    next_id: u32,
    nodes: BTreeMap<String, NodeEntry>,
    // What answers `get_type_description` for them; `None` without type_description_interfaces.
    describer: Option<Arc<crate::type_description::Describer>>,
    // Whether the local endpoints changed since the describer was told: told only then.
    described_stale: bool,
    locals: BTreeMap<RecordKey, Local>,
    // One forwarder per local writer, by its id (the slots it grows to share it).
    outbound: BTreeMap<String, Outbound>,
    // How each local writer is numbered on Zenoh, by its id, for as long as it lives (D-175).
    numbering: BTreeMap<String, Arc<Mutex<Numbering>>>,
    // What the last look saw: the local writers and what was listened to outside; `None` before
    // the first (what is there then is not new).
    last_look: Option<LastLook>,
    inbound: BTreeMap<String, Inbound>,
    // The services bridged, and who the gateway is when it asks outside for a local client.
    services: Services,
    service_gid: Option<[u8; 16]>,
    // Problems already printed, so a persistent one is not repeated every scan.
    reported: BTreeSet<String>,
    // The records as the last full look read them (D-135).
    known_records: BTreeMap<RecordKey, EndpointRecord>,
    // The endpoints outside whose QoS that CROM does not apply was told (D-132), by token.
    told_qos: BTreeSet<String>,
    // Slots of dead writers kept because someone was reading them: (topic, writer id).
    orphans: BTreeSet<(String, String)>,
}

impl State {
    // Said on the console when verbose; kept in the box always.
    fn log(&self, text: &str) {
        self.voice.log(self.config.verbose, Kind::Log, crom::Level::Warn, text);
    }

    fn problem(&mut self, key: String, text: &str) {
        if self.reported.insert(key) {
            self.counters.errors.fetch_add(1, Ordering::SeqCst);
            self.log(text);
        }
    }

    // One look. The records are read again only when `full` (something rang, or every
    // FULL_EVERY); every look works on what is known, so what has its time (bridges kept a
    // while, clock, modes, restarts, what dead processes left) keeps it (D-135).
    fn tick(&mut self, full: bool) {
        let (records, dead) = if full {
            let (all, dead) = self.read_records();
            (self.crossing(all), dead)
        } else {
            (std::mem::take(&mut self.known_records), Vec::new())
        };
        // A service can be asked before it is announced, and until after it stops being so.
        self.sync_services(Step::Open, &records);
        self.sync_locals(&records);
        self.sync_described();
        self.sync_services(Step::Close, &records);
        self.known_records = records;
        // What dead processes left is looked at every time: cheap, and what the restarts and
        // the cleaning after a death wait for, in more than one step.
        self.clean_after(&dead);
        self.clean_orphans();
        self.sweep();
        self.sync_outbound();
        self.sync_inbound();
        self.tell_unapplied_qos();
        self.write_graph();
        self.sync_clock();
        self.sync_blackbox();
        self.sync_audit();
        self.sync_supervisor();
        self.sync_modes();
        self.write_network();
        // The common time, while no simulator or recording drives the clock.
        let source = self.clock.state().source;
        let free = self.sim_clock.is_none()
            && (source == crom_shm::ClockSource::System
                || (source == crom_shm::ClockSource::Common && self.common.drives()));
        self.common.tick(&self.session, free);
        let c = &self.counters;
        c.nodes.store(self.nodes.len() as u64, Ordering::SeqCst);
        c.endpoints.store(self.locals.len() as u64, Ordering::SeqCst);
        c.outbound.store(self.outbound.len() as u64, Ordering::SeqCst);
        c.inbound.store(self.inbound.len() as u64, Ordering::SeqCst);
        let (served, called) = self.services.counts();
        c.services_served.store(served as u64, Ordering::SeqCst);
        c.services_called.store(called as u64, Ordering::SeqCst);
        c.scans.fetch_add(1, Ordering::SeqCst);
    }

    // Whether the router is reached, said in a file once a second and in the log when it changes.
    fn write_network(&mut self) {
        let due = self.network_written.map_or(true, |at| at.elapsed() >= Duration::from_secs(1));
        if !due {
            return;
        }
        self.network_written = Some(Instant::now());
        let reached = self.session.routers() > 0;
        if self.router_reached != Some(reached) {
            let first = self.router_reached.is_none();
            let verbose = self.config.verbose;
            if reached {
                self.voice.log(verbose, Kind::Router, crom::Level::Info, "reached the router");
            } else if !first {
                let text = "lost the router: ROS 2 nodes and other machines are out of reach";
                self.voice.log(verbose, Kind::Router, crom::Level::Warn, text);
            } else {
                self.voice.log(verbose, Kind::Router, crom::Level::Info, "the router is not reached yet");
            }
            self.router_reached = Some(reached);
        }
        let now = crom_core::security::session_source();
        let changed = self.config.security.as_ref().is_some_and(|at_start| *at_start != now);
        if changed && !self.security_changed {
            self.log(&format!(
                "security is now {}: it is taken when cromd starts again (crom daemon restart)",
                now.describe()
            ));
        }
        self.security_changed = changed;
        let said = crom::daemon_state::NetworkStatus {
            reached,
            at: self.config.router_at.clone(),
            security: self.config.security.as_ref().map(|s| s.describe()).unwrap_or_default(),
            restart: changed.then(|| now.describe()),
            policy: self.config.policy.clone(),
            machines: {
                let hosts = self.hosts.lock().unwrap_or_else(|e| e.into_inner());
                let machines: std::collections::BTreeSet<String> = hosts.live.values().cloned().collect();
                machines.into_iter().collect()
            },
        };
        if let Err(e) = said.write(&self.config.domain) {
            self.problem("network status".into(), &format!("cannot say whether it reaches the router: {e}"));
        }
    }

    // A node of outside that publishes `/clock`: its name.
    fn clock_publisher(&self) -> Option<String> {
        let map = self.external.lock().unwrap_or_else(|e| e.into_inner());
        map.values().find_map(|e| {
            let endpoint = e.endpoint.as_ref()?;
            (e.kind == EntityKind::Publisher && endpoint.name == "/clock" && endpoint.ros_type == CLOCK_TYPE)
                .then(|| node_fqn(&e.namespace, &e.node_name).unwrap_or_else(|_| e.node_name.clone()))
        })
    }

    // The clock of the domain follows `/clock` while a node publishes it, unless pinned
    // (`crom clock pin`): whoever gives the time is the source, with nothing to configure.
    fn sync_clock(&mut self) {
        let pinned = std::fs::read_to_string(self.config.domain.daemon_clock_pin())
            .ok()
            .and_then(|text| ClockPolicy::from_pin(&text));
        let policy = pinned.clone().unwrap_or_else(|| self.config.clock.clone());
        let publisher = self.clock_publisher();
        // What the conductor does (logged when it changes), and with its counts (the file).
        let (driving, detail) = self.sync_conductor(&policy).unzip();
        let mut given_back = self.given_back.take();
        match &publisher {
            Some(_) => self.clock_missing = None,
            None => {
                self.clock_missing.get_or_insert_with(Instant::now);
            }
        }
        let gone = self.clock_missing.is_some_and(|since| since.elapsed() >= CLOCK_GRACE);
        let want = match policy {
            ClockPolicy::Sim => true,
            ClockPolicy::System => false,
            ClockPolicy::Auto => publisher.is_some() || (self.sim_clock.is_some() && !gone),
            // While it cannot be driven, its time is followed.
            // Its conductor follows `/clock` itself while it cannot drive the world.
            ClockPolicy::Gazebo(_) => false,
        };
        let mut taken = false;
        if want && self.sim_clock.is_none() {
            // A simulator gives the time: the common one gives way.
            self.common.let_go();
            match follow_clock(&self.session, &self.config.domain, gid_prefix(&self.zid), given_back.take()) {
                Ok(following) => self.sim_clock = Some(following),
                // A recording played with its clock drives it: it is left alone.
                Err(None) => taken = true,
                Err(Some(e)) => self.problem("clock".into(), &format!("cannot follow /clock: {e}")),
            }
        } else if !want {
            self.sim_clock = None;
        }
        let from = publisher.as_deref().map_or(String::new(), |node| format!(", from {node}"));
        let how = if pinned.is_some() { "pinned" } else { "auto" };
        let status = match (&policy, self.sim_clock.is_some(), taken) {
            _ if driving.is_some() => driving.unwrap_or_default(),
            (_, _, true) => format!("{how}: /clock{from} is not followed: another source drives the clock"),
            (ClockPolicy::System, _, _) if publisher.is_some() => {
                format!("pinned to the system's: /clock{from} is ignored")
            }
            (ClockPolicy::System, _, _) => "pinned to the system's".to_string(),
            (_, true, _) if publisher.is_some() => format!("{how}: follows /clock{from}"),
            (ClockPolicy::Sim, true, _) => "pinned to /clock: it stands still until a node publishes it".to_string(),
            (_, true, _) => "auto: follows /clock, which is not published any more".to_string(),
            _ => "auto: the system's, until a node publishes /clock".to_string(),
        };
        // What the clocks outside do, said once a second: it changes all the time.
        let due = self.sources_written.map_or(true, |at| at.elapsed() >= Duration::from_secs(1));
        if status != self.clock_status || due {
            if status != self.clock_status {
                self.voice.say(Kind::Clock, crom::Level::Info, &status);
            }
            let report = crom::daemon_state::ClockReport {
                said: detail.clone().unwrap_or_else(|| status.clone()),
                common: Some(self.common.status().to_string()).filter(|s| !s.is_empty()),
                outside: self.outside_clocks.lock().unwrap_or_else(|e| e.into_inner()).report(),
            };
            if let Err(e) = report.write(&self.config.domain) {
                self.problem("clock status".into(), &format!("cannot say which clock it keeps: {e}"));
            }
            self.clock_status = status;
            self.sources_written = Some(Instant::now());
        }
    }

    // The record of who did what: kept on disk always, started again if its thread ended.
    fn sync_audit(&mut self) {
        if let Some(why) = self.audit.as_ref().and_then(crate::audit::Keeper::died) {
            self.voice.say(Kind::Log, crom::Level::Error, &format!("audit: its thread ended ({why}): started again"));
            self.audit = None;
        }
        if self.audit.is_none() {
            match crate::audit::Keeper::start(&self.config.domain) {
                Ok(k) => {
                    self.audit = Some(k);
                    self.reported.remove("audit");
                }
                Err(e) => self.problem("audit".into(), &format!("cannot keep the record of who did what: {e}")),
            }
        }
    }

    // The black box: archived while it is on (declared, or a ring a process opened).
    fn sync_blackbox(&mut self) {
        let domain = self.config.domain.clone();
        // An archiver that died is said and started again.
        if let Some(why) = self.blackbox.as_ref().and_then(crate::blackbox::Archiver::died) {
            self.voice.say(
                Kind::Log,
                crom::Level::Error,
                &format!("blackbox: its thread ended ({why}): started again"),
            );
            self.blackbox = None;
        }
        let wanted = crate::blackbox::Archiver::wanted(&domain);
        if wanted && self.blackbox.is_none() {
            match crate::blackbox::Archiver::start(&domain, &self.voice) {
                Ok(a) => {
                    self.blackbox = Some(a);
                    self.reported.remove("blackbox");
                    let text = format!("blackbox: on, kept in {}", crom::blackbox::disk::dir(&domain).display());
                    self.voice.say(Kind::Log, crom::Level::Info, &text);
                }
                Err(e) => self.problem("blackbox".into(), &format!("cannot keep the black box: {e}")),
            }
        } else if !wanted {
            if let Some(a) = self.blackbox.take() {
                a.stop(&domain, &self.voice);
                self.voice.say(Kind::Log, crom::Level::Info, "blackbox: off");
            }
        }
    }

    // The modes: kept while the domain has a table of them, started again when it changes;
    // told there is news at each look (a process gone, a page changed, a request).
    fn sync_modes(&mut self) {
        // A thread of the modes that ended without being asked (a panic, or its loop that
        // returned) is said, in the box too, and started again: the modes are never left
        // unkept without a word (D-118, D-168).
        if let Some(why) = self.modes.as_ref().and_then(crate::modes::Manager::died) {
            self.voice.say(
                Kind::Mode,
                crom::Level::Error,
                &format!("the thread of the modes ended ({why}): started again"),
            );
            self.modes = None;
        }
        let table = match crom::modes::Table::read(&self.config.domain) {
            Ok(table) => {
                self.modes_unread = None;
                table
            }
            Err(e) => {
                if self.modes_unread.as_deref() != Some(e.as_str()) {
                    self.voice.say(Kind::Mode, crom::Level::Error, &format!("{e}: left as they were"));
                    self.modes_unread = Some(e);
                }
                return;
            }
        };
        match table {
            None => {
                if self.modes.take().is_some() {
                    let text = "no table any more: the components are left as they are";
                    self.voice.say(Kind::Mode, crom::Level::Warn, text);
                    let _ = std::fs::remove_file(self.config.domain.daemon_mode());
                }
            }
            Some(table) if self.modes.as_ref().map_or(true, |m| m.table != table) => {
                self.modes = None;
                // One that could not start is tried again, not at every look.
                if self.modes_failed.is_some_and(|at| at.elapsed() < MODES_RETRY) {
                    return;
                }
                let (domain, voice, shared) =
                    (self.config.domain.clone(), self.voice.clone(), self.supervision.clone());
                match crate::modes::Manager::start(domain, table, &self.host, voice, shared) {
                    Ok(manager) => {
                        self.modes = Some(manager);
                        self.modes_failed = None;
                        self.reported.remove("modes");
                    }
                    Err(e) => {
                        self.modes_failed = Some(Instant::now());
                        let text = format!("cannot keep the modes: {e}; tried again every {} s", MODES_RETRY.as_secs());
                        self.problem("modes".into(), &text);
                    }
                }
            }
            Some(_) => {
                if let Some(m) = &self.modes {
                    m.poke();
                }
            }
        }
    }

    // The restarts (D-112): kept while the domain has a table of them, started again when it
    // changes; told there is news at each look.
    fn sync_supervisor(&mut self) {
        // The same for the restarts: what is known of the components stays for the new one.
        if let Some(why) = self.supervisor.as_ref().and_then(crate::supervise::Supervisor::died) {
            self.voice.say(
                Kind::Restart,
                crom::Level::Error,
                &format!("the thread of the restarts ended ({why}): started again"),
            );
            if let Some(dead) = self.supervisor.take() {
                dead.hand_over();
            }
        }
        let table = match crom::supervise::Table::read(&self.config.domain) {
            Ok(table) => {
                self.supervisor_unread = None;
                table
            }
            Err(e) => {
                if self.supervisor_unread.as_deref() != Some(e.as_str()) {
                    self.voice.say(Kind::Restart, crom::Level::Error, &format!("{e}: left as it was"));
                    self.supervisor_unread = Some(e);
                }
                return;
            }
        };
        match table {
            None => {
                if self.supervisor.take().is_some() {
                    let text = "no table any more: what falls stays down";
                    self.voice.say(Kind::Restart, crom::Level::Warn, text);
                }
            }
            Some(table) if self.supervisor.as_ref().map_or(true, |s| s.table != table) => {
                if let Some(old) = self.supervisor.take() {
                    old.hand_over();
                }
                let (domain, voice, shared) =
                    (self.config.domain.clone(), self.voice.clone(), self.supervision.clone());
                match crate::supervise::Supervisor::start(domain, table, shared, voice) {
                    Ok(supervisor) => self.supervisor = Some(supervisor),
                    Err(e) => self.problem("restart".into(), &format!("cannot look after the restarts: {e}")),
                }
            }
            Some(_) => {
                if let Some(s) = &self.supervisor {
                    s.poke();
                }
            }
        }
    }

    // With a world of Gazebo to drive, the conductor: started, said when it ends, tried again
    // a while later. What the clock does, while it drives.
    fn sync_conductor(&mut self, policy: &ClockPolicy) -> Option<(String, String)> {
        let ClockPolicy::Gazebo(world) = policy else {
            // Its clock, given back to whoever follows `/clock` next: no reset of time.
            self.given_back = self.conductor.take().and_then(crate::conduct::Conductor::into_driver);
            self.conduct_failed = None;
            return None;
        };
        if let Some(end) = self.conductor.as_mut().and_then(crate::conduct::Conductor::ended) {
            self.conductor = None;
            self.failed_to_drive(world, end.err().unwrap_or_else(|| "it stopped".into()));
        }
        let due = self.conduct_failed.as_ref().map_or(true, |(at, _)| at.elapsed() >= CONDUCT_RETRY);
        if self.conductor.is_none() && due {
            // The conductor takes the clock from whoever follows `/clock`, without letting
            // it go: no reader sees the clock of the system in between.
            let held = self.sim_clock.take().and_then(SimClock::into_driver);
            self.common.let_go();
            let own = gid_prefix(&self.zid);
            let prefix = format!("{}/clock/", self.config.domain.id());
            let context = crate::conduct::Context {
                session: self.session.clone(),
                domain: self.config.domain.clone(),
                world: world.clone(),
                gid: gid(&self.zid, CONDUCT_ENTITY),
                outflow: self.outflow.clone(),
                arrivals: self.arrivals.clone(),
                patience: self.config.conduct_patience,
                clock_key: format!("{prefix}**"),
                driver: held,
                read_clock: Box::new(move |s| clock_time(&prefix, own, s)),
                voice: self.voice.clone(),
            };
            match crate::conduct::Conductor::start(context) {
                Ok(conductor) => self.conductor = Some(conductor),
                Err(e) => self.failed_to_drive(world, e),
            }
        }
        match (&self.conductor, &self.conduct_failed) {
            (Some(conductor), _) => Some((conductor.status(), conductor.detail())),
            (None, Some((_, why))) => {
                let said = format!("cannot drive gazebo world '{world}': {why}");
                Some((said.clone(), said))
            }
            (None, None) => None,
        }
    }

    // Said once for each reason: tried again every few seconds, it would fill the log.
    fn failed_to_drive(&mut self, world: &str, why: String) {
        if self.conduct_failed.as_ref().map_or(true, |(_, before)| *before != why) {
            let text = format!("cannot drive gazebo world '{world}': {why}; tries again every {CONDUCT_RETRY:?}");
            self.voice.say(Kind::Clock, crom::Level::Warn, &text);
        }
        self.conduct_failed = Some((Instant::now(), why));
    }

    // Valid records of live processes, and the records of dead ones (already removed from disk).
    fn read_records(&mut self) -> (BTreeMap<RecordKey, EndpointRecord>, Vec<EndpointRecord>) {
        let mut out = BTreeMap::new();
        let mut dead = Vec::new();
        let found = match scan(&self.config.domain.endpoints_dir()) {
            Ok(f) => f,
            Err(e) => {
                self.problem("scan".into(), &format!("cannot read the endpoint records: {e}"));
                return (out, dead);
            }
        };
        for (path, record) in found {
            match record {
                Ok(r) if r.alive() => {
                    out.insert(path.into_os_string(), r);
                }
                Ok(r) => {
                    if died_without_closing(&path) {
                        self.log(&format!("removed the record of dead process {}: {}", r.pid, path.display()));
                        dead.push(r);
                    }
                }
                Err(e) => {
                    if self.reported.insert(path.to_string_lossy().into_owned()) {
                        self.counters.bad_records.fetch_add(1, Ordering::SeqCst);
                        self.log(&format!("{}: {e}", path.display()));
                    }
                }
            }
        }
        (out, dead)
    }

    // Frees what a process that died without cleaning up still holds in shared memory.
    fn clean_after(&mut self, dead: &[EndpointRecord]) {
        // A process gone without closing its endpoints died: said once for each.
        let mut gone: BTreeMap<u32, BTreeSet<String>> = BTreeMap::new();
        for r in dead {
            let ns = r.namespace.trim_end_matches('/');
            gone.entry(r.pid).or_default().insert(format!("{ns}/{}", r.node));
        }
        for (pid, nodes) in gone {
            let nodes: Vec<String> = nodes.into_iter().collect();
            let text = format!("{pid} ({}) died without closing: its endpoints are cleaned", nodes.join(", "));
            self.voice.say(Kind::Process, crom::Level::Error, &text);
        }
        let base = self.config.domain.shm_dir().to_path_buf();
        for record in dead {
            match record.direction {
                // Its place among the readers of every writer of the topic, and the buffers it had pinned.
                Direction::Subscription => {
                    let mut n = 0;
                    for writer in crom_shm::writers(&base, &record.topic).unwrap_or_default() {
                        if let Ok(slot) = crom_shm::slot_name(&record.topic, &writer) {
                            n += crom_shm::reclaim_dead_readers(&base, &slot).unwrap_or(0);
                        }
                    }
                    // And its places in slots that closed before it was found dead.
                    n += crom_shm::remove_orphan_hazards(&base, &record.topic).unwrap_or(0);
                    if n > 0 {
                        self.log(&format!("reclaimed {n} dead reader place(s) of {}", record.topic));
                    }
                }
                // Its slot of the topic, once no local reader holds its last value.
                Direction::Publisher => {
                    self.orphans.insert((record.topic.clone(), record.slot.clone()));
                }
                // A service holds nothing of its own: its hidden topics have their records.
                Direction::ServiceServer | Direction::ServiceClient => {}
            }
        }
    }

    fn is_read_locally(&self, topic: &str) -> bool {
        self.kept_readers.contains(topic)
            || self.locals.values().any(|l| l.record.direction == Direction::Subscription && l.record.topic == topic)
    }

    // The records of what crosses the border of the machine; what stays is said once in the log
    // and its readers are remembered. The hidden topics of a service go with their service.
    fn crossing(&mut self, all: BTreeMap<RecordKey, EndpointRecord>) -> BTreeMap<RecordKey, EndpointRecord> {
        self.kept_readers.clear();
        let mut out = BTreeMap::new();
        let mut kept_now = BTreeSet::new();
        for (path, record) in all {
            let kept =
                if crom_core::endpoint::is_internal(&record.topic) { None } else { self.config.policy.kept(&record) };
            match kept {
                None => {
                    out.insert(path, record);
                }
                Some(why) => {
                    if record.direction == Direction::Subscription {
                        self.kept_readers.insert(record.topic.clone());
                    }
                    if !self.kept_said.contains(&path) {
                        let node = node_fqn(&record.namespace, &record.node).unwrap_or_else(|_| record.node.clone());
                        self.log(&format!("{} of {node} stays on this machine: {}", record.topic, why.why()));
                    }
                    kept_now.insert(path);
                }
            }
        }
        self.kept_said = kept_now;
        out
    }

    // Takes away what processes that are gone left (D-118: one sweep for every kind).
    fn sweep(&mut self) {
        let swept = crom::sweep::domain(&self.config.domain);
        if swept.total() > 0 {
            self.log(&format!("took away what processes that are gone left: {swept:?}"));
        }
    }

    // Removes the slots of dead writers that nobody reads any more.
    fn clean_orphans(&mut self) {
        if self.orphans.is_empty() {
            return;
        }
        let base = self.config.domain.shm_dir().to_path_buf();
        let free: Vec<(String, String)> =
            self.orphans.iter().filter(|(topic, _)| !self.is_read_locally(topic)).cloned().collect();
        for orphan in free {
            let Ok(slot) = crom_shm::slot_name(&orphan.0, &orphan.1) else {
                self.orphans.remove(&orphan);
                continue;
            };
            match crom_shm::remove_stale(&base, &slot) {
                Ok(removed) => {
                    if removed {
                        self.log(&format!("removed the slot of a dead writer of {}", orphan.0));
                    }
                    // Removed, already gone, or a live writer's: nothing more to do with it.
                    self.orphans.remove(&orphan);
                }
                // Not forgotten: tried again on the next scan, said once.
                Err(e) => self.problem(format!("orphan {slot}"), &format!("cannot remove {slot}: {e}")),
            }
        }
    }

    // Keeps on disk what exists outside this machine, for the tools.
    fn write_graph(&mut self) {
        let hosts = self.hosts.lock().unwrap_or_else(|e| e.into_inner()).live.clone();
        let mut entries: Vec<GraphEntry> = {
            let external = self.external.lock().unwrap_or_else(|e| e.into_inner());
            external
                .values()
                .map(|e| GraphEntry {
                    kind: match e.kind {
                        EntityKind::Node => GraphKind::Node,
                        EntityKind::Publisher => GraphKind::Publisher,
                        EntityKind::Subscription => GraphKind::Subscription,
                        EntityKind::ServiceServer => GraphKind::ServiceServer,
                        EntityKind::ServiceClient => GraphKind::ServiceClient,
                    },
                    host: hosts.get(&e.zid).cloned().unwrap_or_default(),
                    session: e.zid.clone(),
                    node: e.node_fqn(),
                    name: e.endpoint.as_ref().map(|ep| ep.name.clone()).unwrap_or_default(),
                    ros_type: e.endpoint.as_ref().map(|ep| ep.ros_type.clone()).unwrap_or_default(),
                })
                .collect()
        };
        entries.sort();
        entries.dedup();
        let snapshot = GraphSnapshot { daemon_pid: std::process::id(), host: self.host.clone(), entries };
        let text = snapshot.to_text();
        if self.written_graph.as_deref() == Some(text.as_str()) {
            return;
        }
        match snapshot.write(self.config.domain.shm_dir()) {
            Ok(()) => self.written_graph = Some(text),
            Err(e) => self.problem("graph".into(), &format!("cannot write the graph snapshot: {e}")),
        }
    }

    fn next_id(&mut self) -> u32 {
        let id = self.next_id;
        self.next_id = self.next_id.wrapping_add(1);
        id
    }

    fn qos(record: &EndpointRecord) -> Qos {
        Qos {
            reliability: if record.reliable { Reliability::Reliable } else { Reliability::BestEffort },
            durability: if record.transient_local { Durability::TransientLocal } else { Durability::Volatile },
            depth: record.depth,
            // What a writer of CROM is good for, announced as rmw_zenoh does: not applied by ROS 2 (D-132).
            lifespan: (record.valid_for_ns > 0).then_some(QosDuration {
                sec: record.valid_for_ns / 1_000_000_000,
                nsec: record.valid_for_ns % 1_000_000_000,
            }),
            ..Qos::default()
        }
    }

    // Where the samples of an endpoint travel on Zenoh.
    fn data_key(domain_id: u32, record: &EndpointRecord) -> Result<String, crom_zenoh::protocol::ProtocolError> {
        let backend = record.byte_buffer.then_some(CPU_BACKEND);
        topic_key(domain_id, &record.topic, &record.ros_type, &record.type_hash, backend)
    }

    // Announces new endpoints (and their nodes) and withdraws the ones that are gone.
    // The types each node of this machine uses now, for `get_type_description` (Aud-31).
    fn sync_described(&mut self) {
        if !std::mem::take(&mut self.described_stale) {
            return;
        }
        let Some(describer) = &self.describer else { return };
        let mut nodes = crate::type_description::NodeTypes::new();
        for local in self.locals.values() {
            nodes.entry(local.node.clone()).or_default().insert(local.record.ros_type.clone(), local.record.type_hash);
        }
        describer.set_nodes(nodes);
    }

    fn sync_locals(&mut self, records: &BTreeMap<RecordKey, EndpointRecord>) {
        let gone: Vec<RecordKey> = self.locals.keys().filter(|p| !records.contains_key(*p)).cloned().collect();
        for path in gone {
            if let Some(local) = self.locals.remove(&path) {
                self.release_node(&local.node);
                self.described_stale = true;
            }
        }
        for (path, record) in records {
            if self.locals.contains_key(path) {
                continue;
            }
            // The hidden topics a service is made of stay inside the machine: outside, the
            // service is what is announced.
            if crom_core::endpoint::is_internal(&record.topic) {
                continue;
            }
            let Ok(node) = node_fqn(&record.namespace, &record.node) else { continue };
            let node_id = match self.acquire_node(&node, record) {
                Some(id) => id,
                None => continue,
            };
            let entity_id = self.next_id();
            let entity = Entity {
                domain_id: self.config.domain.id(),
                zid: self.zid.clone(),
                node_id,
                entity_id,
                kind: match record.direction {
                    Direction::Publisher => EntityKind::Publisher,
                    Direction::Subscription => EntityKind::Subscription,
                    Direction::ServiceServer => EntityKind::ServiceServer,
                    Direction::ServiceClient => EntityKind::ServiceClient,
                },
                enclave: "/".into(),
                namespace: record.namespace.clone(),
                node_name: record.node.clone(),
                endpoint: Some(Endpoint {
                    name: record.topic.clone(),
                    ros_type: record.ros_type.clone(),
                    type_hash: record.type_hash,
                    qos: Self::qos(record),
                    backends: if record.byte_buffer { vec![CPU_BACKEND.to_string()] } else { vec![] },
                }),
            };
            let token = entity.token().ok().and_then(|t| self.session.declare_token(&t).ok());
            match token {
                Some(token) => {
                    self.locals.insert(path.clone(), Local { record: record.clone(), node, entity_id, _token: token });
                    self.described_stale = true;
                }
                None => {
                    self.release_node(&node);
                    self.problem(
                        format!("token {}", std::path::Path::new(path).display()),
                        &format!("cannot announce {}", record.topic),
                    );
                }
            }
        }
    }

    fn acquire_node(&mut self, node: &str, record: &EndpointRecord) -> Option<u32> {
        if let Some(entry) = self.nodes.get_mut(node) {
            entry.refs += 1;
            return Some(entry.id);
        }
        let id = self.next_id();
        let entity = Entity {
            domain_id: self.config.domain.id(),
            zid: self.zid.clone(),
            node_id: id,
            entity_id: id,
            kind: EntityKind::Node,
            enclave: "/".into(),
            namespace: record.namespace.clone(),
            node_name: record.node.clone(),
            endpoint: None,
        };
        match entity.token().ok().and_then(|t| self.session.declare_token(&t).ok()) {
            Some(token) => {
                let described = self.describe(node, id, record);
                self.nodes.insert(node.to_string(), NodeEntry { id, refs: 1, _token: token, _described: described });
                Some(id)
            }
            None => {
                self.problem(format!("node {node}"), &format!("cannot announce node {node}"));
                None
            }
        }
    }

    // Offers `<node>/get_type_description` for a node of this machine, answered by the
    // daemon from the types the node uses (Aud-31). Nothing if it cannot: said once.
    fn describe(&mut self, node: &str, node_id: u32, record: &EndpointRecord) -> Option<(Token, Queryable)> {
        let describer = self.describer.clone()?;
        let name = format!("{node}/{}", crate::type_description::SERVICE);
        let entity = Entity {
            domain_id: self.config.domain.id(),
            zid: self.zid.clone(),
            node_id,
            entity_id: self.next_id(),
            kind: EntityKind::ServiceServer,
            enclave: "/".into(),
            namespace: record.namespace.clone(),
            node_name: record.node.clone(),
            endpoint: Some(Endpoint {
                name: name.clone(),
                ros_type: crate::type_description::SERVICE_TYPE.to_string(),
                type_hash: describer.hash,
                qos: Qos { reliability: Reliability::Reliable, durability: Durability::Volatile, ..Qos::default() },
                backends: vec![],
            }),
        };
        let key =
            topic_key(self.config.domain.id(), &name, crate::type_description::SERVICE_TYPE, &describer.hash, None);
        let (owner, replied) = (node.to_string(), key.clone());
        let served = key.ok().and_then(|key| {
            let queryable = self.session.declare_queryable(&key, move |query| {
                let asker = query.attachment.and_then(|a| Attachment::decode(a).ok());
                let (Some(asker), Some(pending), Ok(key)) = (asker, query.keep(), &replied) else { return };
                if let Some(answer) = describer.answer(&owner, query.payload) {
                    let attachment =
                        Attachment { sequence: asker.sequence, timestamp_ns: now_ns(), gid: asker.gid, check: None };
                    let _ = pending.reply(key, &answer, Some(&attachment.encode()));
                }
            });
            let token = entity.token().ok().and_then(|t| self.session.declare_token(&t).ok());
            Some((token?, queryable.ok()?))
        });
        if served.is_none() {
            self.problem(format!("described {node}"), &format!("cannot offer {name}"));
        }
        served
    }

    fn release_node(&mut self, node: &str) {
        let remove = match self.nodes.get_mut(node) {
            Some(entry) => {
                entry.refs -= 1;
                entry.refs == 0
            }
            None => false,
        };
        if remove {
            self.nodes.remove(node);
        }
    }

    // What subscribers outside listen to: (topic, type).
    fn listened_outside(&self) -> BTreeSet<(String, String)> {
        let map = self.external.lock().unwrap_or_else(|e| e.into_inner());
        map.values()
            .filter(|e| e.kind == EntityKind::Subscription)
            .filter_map(|e| e.endpoint.as_ref().map(|ep| (ep.name.clone(), ep.ros_type.clone())))
            .collect()
    }

    // A bridge per local service that can be asked from outside, and per outside service
    // that a local client asks.
    fn sync_services(&mut self, step: Step, records: &BTreeMap<RecordKey, EndpointRecord>) {
        let gid = match self.service_gid {
            Some(gid) => gid,
            None => {
                let id = self.next_id();
                let made = gid(&self.zid, id);
                self.service_gid = Some(made);
                made
            }
        };
        let external = self.external.lock().unwrap_or_else(|e| e.into_inner()).clone();
        let context = Context {
            session: &self.session,
            base: self.config.domain.shm_dir(),
            domain_id: self.config.domain.id(),
            gid,
            counters: &self.counters,
            origins: &self.origins,
        };
        for (key, text) in self.services.sync(step, &context, records, &external) {
            self.problem(key, &text);
        }
    }

    // A forwarder per local writer of a topic that someone outside subscribes to, reading the
    // newest slot of that writer. It sends from the first message of a writer that came after
    // someone outside listened (as a local reader reads a writer that comes after it, 14.2),
    // from where the forwarder of its last slot was when the writer grew (as D-165's readers),
    // and from now otherwise (from the oldest for a latched topic).
    fn sync_outbound(&mut self) {
        let listened = self.listened_outside();
        let mut wanted: BTreeMap<String, (RecordKey, EndpointRecord, u32)> = BTreeMap::new();
        let mut writers = BTreeSet::new();
        for (path, local) in &self.locals {
            let record = &local.record;
            if record.direction != Direction::Publisher {
                continue;
            }
            let writer = lineage(&record.slot).to_string();
            writers.insert(writer.clone());
            if !listened.contains(&(record.topic.clone(), record.ros_type.clone()))
                || wanted.get(&writer).is_some_and(|(_, w, _)| w.grown >= record.grown)
            {
                continue;
            }
            wanted.insert(writer, (path.clone(), record.clone(), local.entity_id));
        }
        // A writer gone, or no longer listened to outside, takes its forwarder with it; one
        // gone, its numbers too.
        self.outbound.retain(|writer, _| wanted.contains_key(writer));
        self.numbering.retain(|writer, _| writers.contains(writer));
        let before = self.last_look.replace(LastLook { writers, listened });
        for (writer, (path, record, entity_id)) in wanted {
            let grew = match self.outbound.get(&writer) {
                Some(out) if out.path == path => continue,
                Some(out) => out.topic == record.topic && out.grown < record.grown,
                None => false,
            };
            // The forwarder of its last slot stops (joined) before this one starts after it.
            self.outbound.remove(&writer);
            let numbering = self
                .numbering
                .entry(writer.clone())
                .or_insert_with(|| Arc::new(Mutex::new(Numbering::new(gid(&self.zid, entity_id)))));
            let numbering = numbering.clone();
            // New: not there at the last look, while someone outside already listened.
            let new = before.as_ref().is_some_and(|last| {
                !last.writers.contains(&writer)
                    && last.listened.contains(&(record.topic.clone(), record.ros_type.clone()))
            });
            let start = match grew {
                true => Some(numbering.lock().unwrap_or_else(|e| e.into_inner()).taken()),
                false => (new || record.transient_local).then_some(0),
            };
            let topic = record.topic.clone();
            let key = Self::data_key(self.config.domain.id(), &record);
            // A writer with a history: nothing it keeps may be dropped on the way, the forwarder
            // waits for the link instead (its writer never does). A latest value: dropped, a
            // newer one comes (D-175).
            let congestion = congestion_of(self.config.domain.shm_dir(), &record);
            let publisher = key.ok().and_then(|k| self.session.declare_publisher_with(&k, congestion).ok());
            let Some(publisher) = publisher else {
                self.problem(
                    format!("publisher {}", std::path::Path::new(&path).display()),
                    &format!("cannot publish {topic} on Zenoh"),
                );
                continue;
            };
            let wire = crom_shm::integrity::topic_id(&record.topic, &record.type_hash.0);
            let check = record.integrity.then_some(wire);
            let refused = Refusals::new(self.voice.clone(), &record.topic, "to send outside");
            let cpu = Arc::new(AtomicU64::new(0));
            let cycles = (record.pid, node_fqn(&record.namespace, &record.node).unwrap_or_default());
            let (topic_of, grown) = (record.topic.clone(), record.grown);
            let job = Forwarder {
                base: self.config.domain.shm_dir().to_path_buf(),
                cpu: cpu.clone(),
                record,
                start,
                numbering,
                publisher,
                counters: self.counters.clone(),
                outflow: self.outflow.clone(),
                check,
                wire,
                refused,
                voice: self.voice.clone(),
                missed_said: Mutex::new(crom::report::Rarely::new(REFUSALS_SAID_EVERY)),
                relay: self.relay,
            };
            match crom_shm::Worker::spawn("cromd-forward", move |stop| job.run(stop)) {
                Ok(worker) => {
                    let out = Outbound { _worker: worker, path, topic: topic_of, grown, cpu, writer: cycles };
                    self.outbound.insert(writer, out);
                }
                Err(e) => self.problem(format!("thread {topic}"), &format!("cannot start a forwarder: {e}")),
            }
        }
        self.place_forwarders();
    }

    // Each forwarder next to its writer: on the processor the writer's cycles are tied to, when
    // they are all tied to the same one; otherwise anywhere (D-134). Their pages of status say
    // it; a cycle ties itself when it starts, after its outputs were made, so this is looked at
    // on every look, not only when the records change.
    fn place_forwarders(&self) {
        if self.outbound.is_empty() {
            return;
        }
        let Ok(pages) = crom_shm::scan_status(&self.config.domain.status_dir()) else { return };
        for out in self.outbound.values() {
            let (pid, node) = &out.writer;
            out.cpu.store(writer_cpu(&pages, *pid, node), Ordering::Relaxed);
        }
    }

    // A Zenoh subscription per topic that is read locally. The gateway is one more
    // writer of the topic, next to the local ones.
    fn sync_inbound(&mut self) {
        let mut wanted: BTreeMap<String, EndpointRecord> = BTreeMap::new();
        for local in self.locals.values() {
            let r = &local.record;
            if r.direction != Direction::Subscription {
                continue;
            }
            match wanted.get_mut(&r.topic) {
                // Readers of one topic may ask for different sizes: the largest wins. One
                // that wants the past is enough for the past to be asked for.
                Some(first) if first.ros_type == r.ros_type => {
                    first.capacity = first.capacity.max(r.capacity);
                    first.limit = first.limit.max(r.limit);
                    first.depth = first.depth.max(r.depth);
                    first.transient_local |= r.transient_local;
                    // One reader that wants it checked is enough for what comes to be checked.
                    first.integrity |= r.integrity;
                }
                Some(_) => {}
                None => {
                    wanted.insert(r.topic.clone(), r.clone());
                }
            }
        }
        let stale: Vec<String> = self
            .inbound
            .iter()
            .filter(|(topic, i)| {
                wanted.get(*topic).map_or(true, |r| {
                    r.ros_type != i.ros_type
                        || r.capacity != i.capacity
                        || r.depth != i.depth
                        || r.transient_local != i.latched
                        || r.integrity != i.integrity
                })
            })
            .map(|(topic, _)| topic.clone())
            .collect();
        for topic in stale {
            self.inbound.remove(&topic);
        }
        for (topic, record) in wanted {
            if self.inbound.contains_key(&topic) {
                continue;
            }
            let Ok(key) = Self::data_key(self.config.domain.id(), &record) else {
                continue;
            };
            let sink = Arc::new(InboundSink {
                base: self.config.domain.shm_dir().to_path_buf(),
                record: record.clone(),
                inflow: Mutex::new(Inflow::default()),
                seen: Mutex::new(VecDeque::new()),
                told: std::sync::atomic::AtomicBool::new(false),
                own: gid_prefix(&self.zid),
                counters: self.counters.clone(),
                clock: self.clock.clone(),
                interfaces: self.config.interfaces.clone(),
                clocks: self.outside_clocks.clone(),
                headers: Mutex::new(Headers::Unknown),
                arrivals: self.arrivals.clone(),
                wire: crom_shm::integrity::topic_id(&record.topic, &record.type_hash.0),
                integrity: record.integrity,
                origins: self.origins.clone(),
                refused: Refusals::new(self.voice.clone(), &record.topic, "from outside"),
                voice: self.voice.clone(),
            });
            let live = sink.clone();
            match self.session.declare_subscriber_raw(&key, move |s| {
                if s.kind == SampleKind::Put {
                    let len = s.payload.len();
                    live.write(len, s.attachment, true, |buffer| s.payload.read_into(buffer) == len);
                }
            }) {
                Ok(subscriber) => {
                    self.inbound.insert(
                        topic,
                        Inbound {
                            ros_type: record.ros_type,
                            capacity: record.capacity,
                            depth: record.depth,
                            latched: record.transient_local,
                            integrity: record.integrity,
                            key,
                            asked: BTreeSet::new(),
                            sink,
                            _subscriber: subscriber,
                        },
                    );
                }
                Err(_) => self.problem(format!("subscriber {topic}"), &format!("cannot subscribe to {topic} on Zenoh")),
            }
        }
        self.ask_for_the_past();
    }

    // Deadline, lifespan and liveliness of an endpoint outside, on a topic of this machine:
    // not applied, as in rmw_zenoh; said once per endpoint, with what CROM has (D-132).
    fn tell_unapplied_qos(&mut self) {
        let external = self.external.lock().unwrap_or_else(|e| e.into_inner());
        let locals = &self.locals;
        let texts =
            still_untold_qos(&external, &mut self.told_qos, |topic| locals.values().any(|l| l.record.topic == topic));
        drop(external);
        for text in texts {
            self.voice.say(Kind::Log, crom::Level::Warn, &text);
        }
    }

    // A local reader that wants what was published before it arrived: every publisher
    // outside that keeps its messages is asked for them, once, as a subscriber of
    // rmw_zenoh does.
    fn ask_for_the_past(&mut self) {
        let external = self.external.lock().unwrap_or_else(|e| e.into_inner()).clone();
        let mut failed = Vec::new();
        for (topic, inbound) in self.inbound.iter_mut().filter(|(_, inbound)| inbound.latched) {
            let keepers: Vec<&String> = external
                .iter()
                .filter(|(_, e)| {
                    e.kind == EntityKind::Publisher
                        && e.endpoint.as_ref().is_some_and(|ep| {
                            ep.name == *topic
                                && ep.ros_type == inbound.ros_type
                                && ep.qos.durability == Durability::TransientLocal
                        })
                })
                .map(|(token, _)| token)
                .collect();
            // The ones that left may come back with something new to ask for.
            inbound.asked.retain(|token| external.contains_key(token));
            if keepers.iter().all(|token| inbound.asked.contains(*token)) {
                continue;
            }
            let sink = inbound.sink.clone();
            let asked = self.session.get_kept(
                &format!("{}/@adv/**", inbound.key),
                &format!("_max={}", inbound.depth.max(1)),
                None,
                move |reply| {
                    if reply.ok {
                        let bytes = reply.payload;
                        sink.write(bytes.len(), reply.attachment, false, |buffer| {
                            buffer.copy_from_slice(bytes);
                            true
                        });
                    }
                },
            );
            match asked {
                Ok(()) => inbound.asked.extend(keepers.into_iter().cloned()),
                Err(_) => failed.push(topic.clone()),
            }
        }
        for topic in failed {
            self.problem(format!("past {topic}"), &format!("cannot ask for what was published on {topic}"));
        }
    }
}

impl Drop for State {
    fn drop(&mut self) {
        // Without a daemon nobody keeps the snapshot true.
        if self.written_graph.is_some() {
            GraphSnapshot::remove(self.config.domain.shm_dir());
        }
    }
}

/// How many endpoints of live processes the domain has on this machine.
/// Whether a daemon started on demand is wanted by this machine: a process (other than itself)
/// has a component in the domain, with ports or with cycles only, or a tool looks outside
/// through it or did less than `within` ago (its lease, D-191). Another daemon of the domain, which only the gateway hears,
/// keeps it too ([`Gateway::others_live`]).
pub fn in_use(domain: &Domain, within: Duration) -> bool {
    let mut users = crom::users::of(domain);
    users.processes.remove(&std::process::id());
    !users.processes.is_empty() || crom::daemon::looked_within(domain, within)
}

/// Bytes of a publisher id that name the session.
pub(crate) const GID_SESSION_LEN: usize = 12;

// What every publisher id of one session starts with.
// What is to be told of the endpoints outside on topics `here` (D-132): each once while it
// is there; `told` forgets the ones that left, so one that comes back is told again.
fn still_untold_qos(
    external: &BTreeMap<String, Entity>,
    told: &mut BTreeSet<String>,
    here: impl Fn(&str) -> bool,
) -> Vec<String> {
    told.retain(|token| external.contains_key(token));
    let mut texts = Vec::new();
    for (token, entity) in external {
        let Some(ep) = entity.endpoint.as_ref() else { continue };
        if told.contains(token) || !here(&ep.name) {
            continue;
        }
        if let Some(text) = unapplied_qos(entity, ep) {
            told.insert(token.clone());
            texts.push(text);
        }
    }
    texts
}

// What an endpoint outside asks of its QoS that CROM does not apply, and what CROM has
// instead (D-132); `None` when it asks nothing of it.
fn unapplied_qos(entity: &Entity, ep: &Endpoint) -> Option<String> {
    let q = &ep.qos;
    let seconds = |d: &QosDuration| d.sec as f64 + d.nsec as f64 / 1e9;
    let mut asked = Vec::new();
    let mut instead = Vec::new();
    if let Some(d) = &q.deadline {
        asked.push(format!("deadline {}s", seconds(d)));
        instead.push("max_age where it is read");
    }
    if let Some(d) = &q.lifespan {
        asked.push(format!("lifespan {}s", seconds(d)));
        instead.push("valid_for where it is written, max_age where it is read");
    }
    if q.liveliness != Liveliness::Automatic || q.liveliness_lease.is_some() {
        asked.push("liveliness".to_string());
        instead.push("the watcher of each writer");
    }
    if asked.is_empty() {
        return None;
    }
    instead.dedup();
    let who = match entity.kind {
        EntityKind::Publisher => "publisher",
        EntityKind::Subscription => "subscription",
        _ => "endpoint",
    };
    Some(format!(
        "{} of {} in node {}/{} asks {}: not applied, as in rmw_zenoh; CROM has {}",
        who,
        ep.name,
        entity.namespace.trim_end_matches('/'),
        entity.node_name,
        asked.join(", "),
        instead.join("; "),
    ))
}

// What a put of the forwarder of `record` does on a congested link (D-175): a writer that keeps
// a history (its slot has one, a file or the link to its sealed memory) is waited for, a
// latest value is dropped.
fn congestion_of(base: &std::path::Path, record: &EndpointRecord) -> Congestion {
    let kept = crom_shm::slot_name(&record.topic, &record.slot)
        .and_then(|slot| crom_shm::history_path(base, &slot))
        .is_ok_and(|path| std::fs::symlink_metadata(path).is_ok());
    if kept {
        Congestion::Block
    } else {
        Congestion::Drop
    }
}

// The processor (plus one) the cycles of `node` of process `pid` are all tied to; 0 when they
// are not, are tied to different ones, or it has none (D-134).
fn writer_cpu(pages: &[(PathBuf, crom_shm::StatusInfo)], pid: u32, node: &str) -> u64 {
    let mut cpus = pages
        .iter()
        .filter(|(_, p)| p.alive && p.pid == pid)
        .filter(|(_, p)| p.name == node || p.name.strip_prefix(node).is_some_and(|rest| rest.starts_with(':')))
        .map(|(_, p)| p.status.cpu);
    let Some(first) = cpus.next() else { return 0 };
    if cpus.all(|c| c == first) {
        first
    } else {
        0
    }
}

pub(crate) fn gid_prefix(zid: &str) -> [u8; GID_SESSION_LEN] {
    let digest = sha256::digest(zid.as_bytes());
    let mut prefix = [0u8; GID_SESSION_LEN];
    prefix.copy_from_slice(&digest[..GID_SESSION_LEN]);
    prefix
}

// A stable 16-byte publisher id: the session, then the entity.
fn gid(zid: &str, entity_id: u32) -> [u8; 16] {
    let mut gid = [0u8; 16];
    gid[..GID_SESSION_LEN].copy_from_slice(&gid_prefix(zid));
    gid[GID_SESSION_LEN..].copy_from_slice(&entity_id.to_be_bytes());
    gid
}

pub(crate) fn now_ns() -> i64 {
    crom_shm::system_now_ns()
}

/// From what size a sample goes out without a copy (D-115): below, copying it costs less than
/// lending it.
const LEND_FROM: usize = 16 * 1024;

/// A put that took this long waited for the link: counted (`puts_waited`).
const PUT_WAITED: Duration = Duration::from_millis(50);

/// How often the gateway says that it keeps refusing messages of a topic, at most.
const REFUSALS_SAID_EVERY: Duration = Duration::from_secs(10);

// Messages of a checked topic the gateway refused because their check did not match (D-110):
// counted, said at most every `REFUSALS_SAID_EVERY` (the first at once), kept in the box.
struct Refusals {
    voice: crate::blackbox::Voice,
    // The topic, and which way: "from outside", "to send outside".
    topic: String,
    way: &'static str,
    rarely: Mutex<crom::report::Rarely>,
}

impl Refusals {
    fn new(voice: crate::blackbox::Voice, topic: &str, way: &'static str) -> Self {
        let rarely = Mutex::new(crom::report::Rarely::new(REFUSALS_SAID_EVERY));
        Refusals { voice, topic: topic.to_string(), way, rarely }
    }

    fn note(&self, verdict: crom_shm::integrity::Verdict) {
        let Some(why) = crom::integrity::Refusal::of(verdict) else { return };
        let Some(n) = self.rarely.lock().unwrap_or_else(|e| e.into_inner()).note() else { return };
        let text = crom::integrity::refusal_words(n, &self.topic, self.way, why, REFUSALS_SAID_EVERY).to_string();
        self.voice.say(Kind::Integrity, crom::Level::Error, &text);
    }
}

// Reads the slot of one local writer and publishes each new sample on Zenoh.
struct Forwarder {
    base: PathBuf,
    // Where its writer's cycles run, plus one (0: anywhere), as the control thread found it (D-134).
    cpu: Arc<AtomicU64>,
    record: EndpointRecord,
    // After which message it starts: `None` from now, `Some(0)` from the oldest it holds.
    start: Option<u64>,
    // How its writer is numbered on Zenoh, kept beyond this forwarder (D-175).
    numbering: Arc<Mutex<Numbering>>,
    publisher: Publisher,
    counters: Arc<Counters>,
    // How far it went, for whoever drives a simulator (D-62 (2)).
    outflow: Arc<crate::conduct::Outflow>,
    // For a checked topic (D-110): what it is in the checks, and what was refused.
    check: Option<u32>,
    // What it is in the check every message sent outside carries (D-185).
    wire: u32,
    refused: Refusals,
    // What it says when messages of a history were gone before they could be sent.
    voice: crate::blackbox::Voice,
    missed_said: Mutex<crom::report::Rarely>,
    // The real-time priority it carries messages with, if the daemon has one (D-193).
    relay: Option<i32>,
}

impl Forwarder {
    // Counts and says the messages of a history gone before they could be sent: in the place
    // of its reader too, where the tools look (D-171).
    fn note_missed(&self, reader: &SlotReader, n: u64) {
        if n == 0 {
            return;
        }
        reader.reader().note_lost(n);
        self.counters.missed_out.fetch_add(n, Ordering::SeqCst);
        let mut rarely = self.missed_said.lock().unwrap_or_else(|e| e.into_inner());
        rarely.count_many(n);
        if let Some(total) = rarely.due() {
            let text = format!(
                "{}: {total} message(s) of its history were gone before they could be sent outside: its writer \
                 keeps its last ones and the way out was slower (a larger history, or fewer messages)",
                self.record.topic
            );
            self.voice.say(Kind::Log, crom::Level::Warn, &text);
        }
    }
    fn run(self, stop: &crom_shm::Stop) {
        // Its worker started it ordinary; it carries messages as the daemon's way out does.
        let _relay = self.relay.and_then(|p| crom_shm::rt::Prioritized::enter(p).ok());
        let mut reader: Option<SlotReader> = None;
        // Connected again (its writer looked gone), it goes on after what it sent.
        let mut start = self.start;
        let Ok(slot) = crom_shm::slot_name(&self.record.topic, &self.record.slot) else { return };
        let flow = self.outflow.flow(self.base.clone(), slot.clone(), self.record.type_hash.0);
        // Next to its writer when it is tied to a processor (D-134): one load each turn, a
        // system call only when the processor changes.
        let (mut on, mut _pinned) = (0u64, None::<crom_shm::rt::Pinned>);
        while !stop.stopped() {
            let want = self.cpu.load(Ordering::Relaxed);
            if want != on {
                _pinned = None;
                if let Some(cpu) = want.checked_sub(1).and_then(|c| usize::try_from(c).ok()) {
                    _pinned = crom_shm::rt::Pinned::enter(cpu).ok();
                }
                on = want;
            }
            let Some(r) = reader.as_mut() else {
                match SlotReader::connect(&self.base, &slot, &self.record.type_hash.0, start.is_some()) {
                    Some(r) => {
                        let r = match start {
                            Some(after) => r.after(after),
                            None => r,
                        };
                        // What was there before it came is not for it to send.
                        self.outflow.forwarded(&flow, r.taken());
                        self.numbering.lock().unwrap_or_else(|e| e.into_inner()).start_at(r.taken(), r.keeps());
                        start = Some(r.taken());
                        reader = Some(r);
                    }
                    None => crate::services::until_slots_change(&self.base, stop),
                }
                continue;
            };
            // What was lent to Zenoh comes back before this slot is read again (D-115).
            // In slices: the stop is looked at between them, never 60 s blind.
            if r.reader().is_holding() && !r.reader().wait_given_back(GIVEN_BACK_SLICE) {
                continue;
            }
            // Until data comes, its writer closes, or the forwarder is stopped (D-96).
            let came =
                crom_shm::Reader::wait_any_or(&[r.reader()], None, Some(stop), &[], FORWARD_WAIT).unwrap_or(false);
            // Every message, not only the one that is there when we look, if the writer
            // keeps the ones before.
            let missed_before = r.missed();
            let keeps = r.keeps();
            let mut numbering = self.numbering.lock().unwrap_or_else(|e| e.into_inner());
            let gid = numbering.gid;
            let read = r.read_each(|m| {
                let (message, stamp, seq, check) = (m.bytes, m.stamp, m.seq, m.check);
                // Stopped while the link held it back: what is left is not handed on, and is a
                // jump in the numbers if someone outside still listens (D-175).
                if stop.stopped() {
                    return;
                }
                // Past what it is good for: no reader of CROM would take it, none outside either (D-132).
                if m.expired {
                    numbering.leave_out(seq, keeps);
                    return;
                }
                // What does not match its check here is not sent: it would be refused there.
                if let Some(topic) = self.check {
                    let verdict = check.verify(topic, seq, stamp, message);
                    if verdict != Verdict::Good {
                        numbering.leave_out(seq, keeps);
                        self.counters.refused_out.fetch_add(1, Ordering::Relaxed);
                        self.refused.note(verdict);
                        return;
                    }
                }
                // Its number on Zenoh: a jump is what never reaches whoever listens (D-175).
                let sequence = numbering.send(seq, keeps);
                // Checked for the way, with the number it travels with, as it is read here: what
                // changes on the way, or in a loan before it is sent, is refused there (D-185).
                let id = if self.check.is_some() { self.wire } else { crate::wire_check::of_the_way(self.wire) };
                let crc = crate::wire_check::seal(id, sequence, stamp, message);
                let attachment = Attachment { sequence, timestamp_ns: stamp, gid, check: crc };
                // A large sample of the slot itself goes without a copy: lent to Zenoh, which
                // gives it back when it is done (D-115). A small one, or one of the history, is
                // copied: cheaper than lending it. With a history the put waits while the link
                // is congested: this thread waits, never the writer.
                let lent = m.slot.filter(|_| message.len() >= LEND_FROM).and_then(crom_shm::Reader::hold);
                let began = Instant::now();
                let put = match lent {
                    Some(held) => {
                        self.counters.lent_out.fetch_add(1, Ordering::Relaxed);
                        self.publisher.put_owned(held, Some(&attachment.encode()))
                    }
                    None => self.publisher.put(message, Some(&attachment.encode())),
                };
                let waited = began.elapsed();
                if waited >= PUT_WAITED {
                    self.counters.puts_waited.fetch_add(1, Ordering::Relaxed);
                    let ms = u64::try_from(waited.as_millis()).unwrap_or(u64::MAX);
                    self.counters.put_wait_max_ms.fetch_max(ms, Ordering::Relaxed);
                }
                if put.is_ok() {
                    self.counters.forwarded_out.fetch_add(1, Ordering::Relaxed);
                } else {
                    self.counters.errors.fetch_add(1, Ordering::Relaxed);
                }
            });
            drop(numbering);
            self.outflow.forwarded(&flow, r.taken());
            start = Some(r.taken());
            self.note_missed(r, r.missed() - missed_before);
            // If the writer is gone, so will be its record, and this forwarder. While data comes,
            // what is known without looking (a closed slot, a death the daemon saw); the
            // process is looked at only when the wait ended without data (D-131).
            if read.is_err() || r.writer_known_gone() || (!came && !r.writer_alive()) {
                reader = None;
                std::thread::sleep(RETRY);
            }
        }
    }
}

// Writes the samples of one external topic into shared memory.
// Where the headers of a type are, to move their stamps.
enum Headers {
    // Not looked for yet.
    Unknown,
    // Its definition could not be read, at that time.
    Missing(Instant),
    Known(crom_idl::cdr::Codec, HeaderLayout),
}

// Where a type has its headers, known once from its definition: most messages need no walk
// to find the first one (D-131).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum HeaderLayout {
    // None at all: nothing to look for.
    Without,
    // Its first field is one: its stamp right after the encapsulation.
    First,
    // Somewhere else: found by walking the message.
    Inside,
}

// Where the stamp of a header that is the first field of a message is.
const FIRST_STAMP_AT: usize = 4;

fn header_layout(description: &crom_idl::TypeDescription) -> HeaderLayout {
    let main = &description.type_description;
    let is_header = |name: &str| name == HEADER_TYPE;
    let first_is = main.fields.first().is_some_and(|f| f.ty.type_id() == 1 && is_header(f.ty.nested_type_name()));
    if is_header(&main.type_name) || first_is {
        HeaderLayout::First
    } else if description.referenced_type_descriptions.iter().any(|t| is_header(&t.type_name)) {
        HeaderLayout::Inside
    } else {
        HeaderLayout::Without
    }
}

// How long a definition that could not be read waits before it is read again.
const HEADERS_RETRY: Duration = Duration::from_secs(5);

// What one external topic writes into shared memory, behind one lock.
#[derive(Default)]
struct Inflow {
    // Created with the first sample, so an external topic nobody publishes costs nothing.
    // With the last messages kept, where they fit: a reader that drains gets every one,
    // and one that wants the past finds it.
    slot: Option<GatewaySlot>,
    // The numbers of each writer outside, to count what never came (D-175).
    gaps: Gaps,
    // Counted before there was a slot to tell: told with its first message.
    lost: u64,
}

struct InboundSink {
    base: PathBuf,
    record: EndpointRecord,
    // Where what comes is written, and what never came is counted.
    inflow: Mutex<Inflow>,
    // The last samples written, by who published them and their number: one that comes
    // twice (live, and again as part of the past that was asked for) is written once.
    seen: Mutex<VecDeque<([u8; 16], i64)>>,
    // Start of the publisher ids of this gateway: what it sent comes back and is not external.
    own: [u8; GID_SESSION_LEN],
    counters: Arc<Counters>,
    clock: Arc<crom_shm::ClockReader>,
    interfaces: crom_idl::ShareDirs,
    // The clocks outside, shared with every other topic that comes in (D-28).
    clocks: Arc<Mutex<Clocks>>,
    // Where the headers of the type are, once its description was looked for.
    headers: Mutex<Headers>,
    // Whether it was said that its slot cannot be made: said once, never silent.
    told: std::sync::atomic::AtomicBool,
    // The stamps of what came, while a simulator is driven (D-62 (2)).
    arrivals: Arc<crate::conduct::Arrivals>,
    // What it is in the checks (D-110), which every message of a CROM daemon carries
    // (D-185); whether it is declared checked (no message without one is taken); the CROM
    // daemons heard of; and what was refused.
    wire: u32,
    integrity: bool,
    origins: crate::wire_check::Origins,
    refused: Refusals,
    // What it says, in the log and the box.
    voice: crate::blackbox::Voice,
}

/// The type of `/clock` as it appears in the key its samples travel on.
const CLOCK_DDS_TYPE: &str = "rosgraph_msgs::msg::dds_::Clock_";
/// The type of `/clock`.
const CLOCK_TYPE: &str = "rosgraph_msgs/msg/Clock";
// What changed in the clocks outside, said in the log of the daemon and the box.
fn say(voice: &crate::blackbox::Voice, changes: &[Change]) {
    for change in changes {
        let text = match change {
            Change::Started(by, topics) => format!(
                "a clock outside is {} ({}): the stamps of its headers are moved to this machine's",
                timeline::how_far(*by),
                topics.join(", ")
            ),
            Change::Corrected(from, to, topics) => format!(
                "a clock outside went from {} to {} ({}): its stamps are moved by that now",
                timeline::how_far(*from),
                timeline::how_far(*to),
                topics.join(", ")
            ),
            Change::Stopped(by, topics) => format!(
                "a clock outside is {} now ({}): its stamps are left as they come",
                timeline::how_far(*by),
                topics.join(", ")
            ),
        };
        voice.say(Kind::Clock, crom::Level::Warn, &text);
    }
}

/// The header whose stamps are moved to the clock of this machine.
const HEADER_TYPE: &str = "std_msgs/msg/Header";

// The clock of the domain following `/clock`; dropped, it is the one of the system again.
struct SimClock {
    // Dropped first: no sample moves the clock once it is handed over.
    subscriber: Option<Subscriber>,
    following: Arc<Following>,
    // Stops the clock when `/clock` says nothing new for too long.
    _watch: crom_shm::Worker,
}

// What the subscriber of `/clock` and the thread that watches over it share.
struct Following {
    state: Mutex<Followed>,
    woken: std::sync::Condvar,
}

struct Followed {
    driver: Option<crom::ClockDriver>,
    follower: crate::sim_clock::Follower,
    // The clock goes on by itself between messages: somebody has to see it stops.
    running: bool,
    over: bool,
}

impl Following {
    fn state(&self) -> std::sync::MutexGuard<'_, Followed> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    // A message of `/clock` says it is `now`.
    fn message(&self, now: i64) {
        use crate::sim_clock::Move;
        let mut state = self.state();
        let Followed { driver: Some(driver), follower, running, .. } = &mut *state else { return };
        let (shown, pace_now) = driver.shown();
        let pace = match follower.message(crom_shm::monotonic_now_ns(), now, shown.nanoseconds()) {
            Move::Set(time, pace) => {
                driver.advance(crom::Time::from_nanoseconds(time), pace);
                pace
            }
            Move::Pace(pace) => {
                // The same pace changes nothing: nobody is woken for it.
                if pace != pace_now {
                    driver.set_pace(pace);
                }
                pace
            }
            Move::Reset(time) => {
                driver.reset(crom::Time::from_nanoseconds(time), 0.0);
                0.0
            }
        };
        let was = std::mem::replace(running, pace > 0.0);
        if *running && !was {
            self.woken.notify_all();
        }
    }

    // Until the clock is handed over: asleep while the clock stands still, and looking
    // twice per horizon while it goes on by itself.
    fn watch(&self) {
        let look = Duration::from_nanos(crate::sim_clock::HORIZON_NS / 2);
        let mut state = self.state();
        while !state.over {
            state = if state.running {
                self.woken.wait_timeout(state, look).unwrap_or_else(|e| e.into_inner()).0
            } else {
                self.woken.wait(state).unwrap_or_else(|e| e.into_inner())
            };
            if state.running && state.follower.overdue(crom_shm::monotonic_now_ns()) {
                state.running = false;
                if let Some(driver) = &state.driver {
                    driver.set_pace(0.0);
                }
            }
        }
    }

    fn end(&self) -> Option<crom::ClockDriver> {
        let mut state = self.state();
        state.over = true;
        self.woken.notify_all();
        let driver = state.driver.take();
        // Standing where it is: whoever takes it starts from a clock that does not move.
        if let Some(driver) = &driver {
            driver.set_pace(0.0);
        }
        driver
    }
}

impl SimClock {
    // The clock it holds, for another to drive, standing where it is.
    fn into_driver(mut self) -> Option<crom::ClockDriver> {
        self.subscriber = None;
        self.following.end()
    }
}

impl Drop for SimClock {
    fn drop(&mut self) {
        self.subscriber = None;
        // Its thread is told before it is joined, with the worker.
        drop(self.following.end());
    }
}

// Makes the clock of the domain follow `/clock`: it stands still at zero until somebody
// says what time it is, and advances when they say so, as in ROS 2; once a steady stream
// of them shows how fast the simulator goes, it also goes on between two of them, for a
// short while (D-148: `sim_clock`). `Err(None)` if the clock already has a source.
// `held`: the clock as somebody gave it back (the conductor of a world), followed from
// where it stands.
fn follow_clock(
    session: &Session,
    domain: &Domain,
    own: [u8; GID_SESSION_LEN],
    held: Option<crom::ClockDriver>,
) -> Result<SimClock, Option<GatewayError>> {
    let failed = |e: crom::Error| Some(GatewayError::Io(std::io::Error::other(e.to_string())));
    let driver = match held {
        Some(driver) => driver,
        None => crom::ClockDriver::claim(domain, crom::ClockSource::Simulation, crom::Time::ZERO, 0.0)
            .map_err(failed)?
            .ok_or(None)?,
    };
    let following = Arc::new(Following {
        state: Mutex::new(Followed {
            driver: Some(driver),
            follower: crate::sim_clock::Follower::default(),
            running: false,
            over: false,
        }),
        woken: std::sync::Condvar::new(),
    });
    let told = following.clone();
    let prefix = format!("{}/clock/", domain.id());
    let subscriber = session
        .declare_subscriber(&format!("{prefix}**"), move |s| {
            if let Some(now) = clock_time(&prefix, own, &s) {
                told.message(now);
            }
        })
        .map_err(|e| Some(GatewayError::Session(e)))?;
    let watched = following.clone();
    let watch =
        crom_shm::Worker::spawn("cromd-sim-clock", move |_| watched.watch()).map_err(|e| Some(GatewayError::Io(e)))?;
    Ok(SimClock { subscriber: Some(subscriber), following, _watch: watch })
}

// The time a sample under `prefix` (`<domain>/clock/`) says, if it is one of `/clock` itself,
// with its type, and somebody outside said it.
fn clock_time(prefix: &str, own: [u8; GID_SESSION_LEN], s: &crom_zenoh::session::Sample<'_>) -> Option<i64> {
    let is_clock = s.key.strip_prefix(prefix).is_some_and(|rest| rest.starts_with(CLOCK_DDS_TYPE));
    if !is_clock || s.kind != SampleKind::Put {
        return None;
    }
    // What a component of this machine says about time it says to the clock itself.
    let ours = s.attachment.and_then(|a| Attachment::decode(a).ok());
    if ours.is_some_and(|a| a.gid[..GID_SESSION_LEN] == own) {
        return None;
    }
    // A `rosgraph_msgs/msg/Clock`: the CDR header, seconds and nanoseconds.
    let (header, sec, nanosec) = (s.payload.get(..4)?, s.payload.get(4..8)?, s.payload.get(8..12)?);
    let read = |b: &[u8]| <[u8; 4]>::try_from(b).unwrap_or_default();
    let little = header[1] & 1 == 1;
    let (sec, nanosec) = match little {
        true => (i32::from_le_bytes(read(sec)), u32::from_le_bytes(read(nanosec))),
        false => (i32::from_be_bytes(read(sec)), u32::from_be_bytes(read(nanosec))),
    };
    (nanosec < 1_000_000_000).then(|| i64::from(sec) * 1_000_000_000 + i64::from(nanosec))
}

/// Memory the last messages of an external topic may take, at most.
const INBOUND_HISTORY_BYTES: u64 = 8 * 1024 * 1024;
/// How many samples are remembered to tell the ones that come twice.
const INBOUND_SEEN: usize = 256;

impl InboundSink {
    // One copy: `fill` writes the sample straight into a shared memory buffer of `len`
    // bytes, and says whether it did.
    // `live`: it was just published, not part of the past that was asked for (whose delay
    // says nothing about the clock of who sent it).
    fn write(&self, len: usize, attachment: Option<&[u8]>, live: bool, fill: impl FnOnce(&mut [u8]) -> bool) {
        let attachment = attachment.and_then(|a| Attachment::decode(a).ok());
        if attachment.as_ref().is_some_and(|a| a.gid[..GID_SESSION_LEN] == self.own) {
            // Forwarded by this gateway for a local writer: local readers already have it.
            return;
        }
        // When it was sent, by the clock of this machine: the clock of whoever sent it is
        // its own (D-28). With a simulator or a recording as the source of time, what
        // arrives is stamped with the instant of that time it arrived at.
        // Real time: the system's, or the one common to the machines of the domain.
        let source = self.clock.state().source;
        let system = matches!(source, crom_shm::ClockSource::System | crom_shm::ClockSource::Common);
        let arrival = if source == crom_shm::ClockSource::Common { self.clock.now_ns() } else { now_ns() };
        let (stamp, offset) = match (system, &attachment) {
            (true, Some(a)) => {
                let mut clocks = self.clocks.lock().unwrap_or_else(|e| e.into_inner());
                let offset = if live {
                    let (offset, changes) = clocks.observe(a.gid, &self.record.topic, a.timestamp_ns, arrival);
                    say(&self.voice, &changes);
                    Some(offset)
                } else {
                    clocks.offset(&a.gid)
                };
                let stamp = offset.map_or(a.timestamp_ns, |o| a.timestamp_ns.saturating_add(o));
                (stamp.min(arrival), offset)
            }
            (true, None) => (arrival, None),
            (false, _) => (self.clock.now_ns(), None),
        };
        let mut guard = self.inflow.lock().unwrap_or_else(|e| e.into_inner());
        // What never came of its writer, by the jump of its number: lost to the readers here,
        // told as a gap in the numbers of this writer before this message (D-175). Only what
        // is published now: the past asked for comes as it is kept.
        // Whether its writer was heard from before: a message of it refused is a loss to tell.
        let known = attachment.as_ref().is_some_and(|a| guard.gaps.knows(&a.gid));
        if let (Some(a), true) = (&attachment, live) {
            let gap = guard.gaps.came(a.gid, a.sequence);
            if gap > 0 {
                self.counters.lost_in.fetch_add(gap, Ordering::SeqCst);
                guard.lost += gap;
            }
        }
        if let (Some(a), true) = (attachment, self.record.transient_local) {
            // Only where the past is asked for can a sample come twice.
            let mut seen = self.seen.lock().unwrap_or_else(|e| e.into_inner());
            if seen.contains(&(a.gid, a.sequence)) {
                return;
            }
            seen.push_back((a.gid, a.sequence));
            if seen.len() > INBOUND_SEEN {
                seen.pop_front();
            }
        }
        if guard.slot.is_none() {
            guard.slot = self.create();
        }
        let Inflow { slot, lost, .. } = &mut *guard;
        let Some(slot) = slot.as_mut() else {
            self.counters.errors.fetch_add(1, Ordering::SeqCst);
            return;
        };
        slot.lose(std::mem::take(lost));
        // A message larger than the slot makes it larger: nothing is dropped for its size.
        let mut first = None;
        let mut refused = None;
        let local_check = self.integrity.then_some(self.wire);
        let published = slot.publish(len, stamp, local_check, |buffer| {
            if !fill(buffer) {
                return false;
            }
            // What was sent, as it came, before anything here changes it: every message of a
            // CROM daemon carries its check (D-185), and a topic declared checked takes none
            // without one (D-110). Published, it is checked again for the readers here.
            let verdict = match &attachment {
                Some(a) => crate::wire_check::verify(self.wire, a, buffer, self.integrity, &self.origins),
                None if self.integrity => Verdict::Unchecked,
                None => Verdict::Good,
            };
            if verdict != Verdict::Good {
                refused = Some(verdict);
                return false;
            }
            if let (Some(a), Some(_)) = (&attachment, offset) {
                self.move_stamps(buffer, a, live);
            }
            if self.arrivals.active() {
                first = self.first_header(buffer).and_then(|at| timeline::stamp_at(buffer, at));
            }
            true
        });
        if let Some(verdict) = refused {
            // Never handed to a reader, and told lost before the next message of its writer
            // (D-185): a writer already heard from left a number unused.
            if known {
                slot.lose(1);
            }
            drop(guard);
            self.counters.refused_in.fetch_add(1, Ordering::SeqCst);
            self.refused.note(verdict);
            return;
        }
        if let (Ok(Some(_)), Some(first)) = (&published, first) {
            self.arrivals.note(&self.record.topic, first);
        }
        let counter = match published {
            Ok(Some(_)) => &self.counters.forwarded_in,
            // Larger than any message of its type, or than what may come from outside.
            Err(crom_shm::Error::PayloadTooLarge { .. }) => &self.counters.dropped_in,
            // A short read: nothing is published.
            Ok(None) | Err(_) => &self.counters.errors,
        };
        // What came and could not be written is lost to the readers here, and told so.
        if !matches!(published, Ok(Some(_))) {
            slot.lose(1);
        }
        counter.fetch_add(1, Ordering::SeqCst);
    }

    // Moves the stamps of the headers of a sample to this machine's clock, when its
    // publisher's goes by another one (see `timeline`): by the offset of that clock, the
    // same for every topic that comes from it.
    // Where the headers of a message of this topic are.
    // Where the headers of a message of this type are, the definition read the first time.
    fn with_headers<R>(&self, f: impl FnOnce(Option<(&crom_idl::cdr::Codec, HeaderLayout)>) -> R) -> R {
        let mut headers = self.headers.lock().unwrap_or_else(|e| e.into_inner());
        // A definition that could not be read (being installed, or written at that very
        // moment) is read again a while later, not given up for good.
        let retry = match &*headers {
            Headers::Unknown => true,
            Headers::Missing(since) => since.elapsed() >= HEADERS_RETRY,
            Headers::Known(..) => false,
        };
        if retry {
            let mut registry = crom_idl::Registry::new(self.interfaces.clone());
            let layout = registry.description(&self.record.ros_type).map(|d| header_layout(&d));
            *headers = match (crom_idl::cdr::Codec::new(&mut registry, &self.record.ros_type), layout) {
                (Ok(codec), Ok(layout)) => Headers::Known(codec, layout),
                _ => Headers::Missing(Instant::now()),
            };
        }
        match &*headers {
            Headers::Known(codec, layout) => f(Some((codec, *layout))),
            _ => f(None),
        }
    }

    // Every header of `bytes`: a walk of the message, for when their stamps are moved.
    fn headers_in(&self, bytes: &[u8]) -> Vec<usize> {
        self.with_headers(|known| match known {
            Some((_, HeaderLayout::Without)) | None => Vec::new(),
            Some((codec, _)) => codec.find(bytes, HEADER_TYPE).unwrap_or_default(),
        })
    }

    // The first header of `bytes`, without walking the message where its type has it first.
    fn first_header(&self, bytes: &[u8]) -> Option<usize> {
        self.with_headers(|known| match known? {
            (_, HeaderLayout::Without) => None,
            (_, HeaderLayout::First) => (bytes.len() >= FIRST_STAMP_AT + 8).then_some(FIRST_STAMP_AT),
            (codec, HeaderLayout::Inside) => codec.find(bytes, HEADER_TYPE).ok()?.first().copied(),
        })
    }

    fn move_stamps(&self, bytes: &mut [u8], attachment: &Attachment, live: bool) {
        let Some(first) = self.first_header(bytes) else { return };
        let shift = {
            let mut clocks = self.clocks.lock().unwrap_or_else(|e| e.into_inner());
            if live {
                let stamp = timeline::stamp_at(bytes, first);
                say(&self.voice, &clocks.judge(attachment.gid, stamp, attachment.timestamp_ns));
            }
            clocks.shift(&attachment.gid)
        };
        // Moved (a clock off by more than a little): every header, found by a walk.
        if let Some(shift) = shift {
            timeline::shift_stamps(bytes, &self.headers_in(bytes), shift);
        }
    }

    // As many of the last messages as the readers asked for, while they fit in what a
    // topic may take: a topic of large messages keeps fewer, or only the latest.
    fn create(&self) -> Option<GatewaySlot> {
        let r = &self.record;
        let limit = crate::slot::limit(r.limit);
        let (capacity, depth) = (r.capacity, r.depth);
        GatewaySlot::create(
            &self.base,
            &r.topic,
            &r.type_hash.0,
            Class::Topic,
            capacity,
            limit,
            depth,
            INBOUND_HISTORY_BYTES,
        )
        .map_err(|e| {
            // What comes from outside is dropped meanwhile: said once, with why.
            if !self.told.swap(true, Ordering::SeqCst) {
                let text = format!("cannot bring {} from outside: {e}", r.topic);
                self.voice.say(Kind::Process, crom::Level::Error, &text);
            }
        })
        .ok()
    }
}

#[cfg(test)]
mod tests {
    // A process that closed its endpoints while the daemon looked was not dead: found writing
    // the dynamics of the stress bench (D-164, churn).
    #[test]
    fn a_record_removed_by_its_process_is_not_a_death() {
        let dir = std::env::temp_dir().join(format!("cromd-died-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let record = dir.join("x.ep");
        std::fs::write(&record, b"r").unwrap();
        assert!(died_without_closing(&record), "left behind: it died without closing");
        assert!(!record.exists());
        assert!(!died_without_closing(&record), "already removed by its process: it closed");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_pin_of_a_daemon_before_goes_and_one_for_this_daemon_stays() {
        let dir = std::env::temp_dir().join(format!("cromd-pin-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let pin = dir.join("pin");
        // Left by a daemon before: written before this one started.
        std::fs::write(&pin, "sim\n").unwrap();
        let old = std::time::SystemTime::now() - std::time::Duration::from_secs(60);
        std::fs::File::options().write(true).open(&pin).unwrap().set_modified(old).unwrap();
        remove_stale_pin(&pin, std::time::SystemTime::now());
        assert!(!pin.exists());
        // Asked of this daemon while it was still starting, however soon: kept.
        let started = file_time_now(&dir);
        std::fs::write(&pin, "sim\n").unwrap();
        remove_stale_pin(&pin, started);
        assert_eq!(std::fs::read_to_string(&pin).unwrap(), "sim\n");
        // None: nothing to do.
        std::fs::remove_file(&pin).unwrap();
        remove_stale_pin(&pin, started);
        let _ = std::fs::remove_dir_all(&dir);
    }

    use super::*;

    #[test]
    fn gids_are_stable_and_distinct() {
        assert_eq!(gid("abc", 1), gid("abc", 1));
        assert_ne!(gid("abc", 1), gid("abc", 2));
        assert_ne!(gid("abc", 1), gid("abd", 1));
        // "ab" + 12 must not collide with "ab1" + 2.
        assert_ne!(gid("ab", 12), gid("ab1", 2));
        // Ids of one session share their start; other sessions do not.
        assert_eq!(gid("abc", 1)[..GID_SESSION_LEN], gid_prefix("abc"));
        assert_eq!(gid("abc", u32::MAX)[..GID_SESSION_LEN], gid_prefix("abc"));
        assert_ne!(gid("abd", 1)[..GID_SESSION_LEN], gid_prefix("abc"));
        assert_ne!(gid("abc", 1), gid("abc", 1 << 24));
    }

    #[test]
    fn record_qos_maps_to_ros_qos() {
        let record = |reliable, transient_local, depth| EndpointRecord {
            start: 0,
            direction: Direction::Publisher,
            pid: 1,
            namespace: "/".into(),
            node: "n".into(),
            topic: "/t".into(),
            ros_type: "a/msg/B".into(),
            type_hash: crom_idl::TypeHash([0; 32]),
            capacity: 1,
            limit: 0,
            fixed: false,
            grown: 0,
            depth,
            reliable,
            transient_local,
            byte_buffer: false,
            slot: "1-0".into(),
            local: false,
            integrity: false,
            valid_for_ns: 0,
        };
        assert_eq!(State::qos(&record(true, false, 10)), Qos::default());
        let q = State::qos(&record(false, true, 3));
        assert_eq!((q.reliability, q.durability, q.depth), (Reliability::BestEffort, Durability::TransientLocal, 3));
        assert_eq!(q.encode(), "2:1:,3:,:,:,,");
        // What a writer is good for goes as its lifespan (D-132), seconds and nanoseconds.
        let q = State::qos(&EndpointRecord { valid_for_ns: 2_500_000_000, ..record(true, false, 1) });
        assert_eq!(q.lifespan, Some(QosDuration { sec: 2, nsec: 500_000_000 }));
        assert_eq!((q.deadline, q.liveliness_lease), (None, None));
        assert_eq!(Qos::decode(&q.encode()).unwrap(), q);
    }

    #[test]
    fn a_forwarder_goes_where_all_the_cycles_of_its_writer_are_tied() {
        let page = |name: &str, pid: u32, cpu: u64, alive: bool| {
            let info = crom_shm::StatusInfo {
                name: name.into(),
                pid,
                alive,
                status: crom_shm::CycleStatus { cpu, ..Default::default() },
                cause: String::new(),
                role: String::new(),
                stuck: None,
            };
            (PathBuf::from(name), info)
        };
        // One cycle tied to processor 3 (said as 4).
        assert_eq!(writer_cpu(&[page("/pilot", 7, 4, true)], 7, "/pilot"), 4);
        // Its activities too, all on the same one.
        let same = [page("/pilot", 7, 4, true), page("/pilot:fast", 7, 4, true)];
        assert_eq!(writer_cpu(&same, 7, "/pilot"), 4);
        // On two processors, or one of them free: nowhere in particular.
        let two = [page("/pilot", 7, 4, true), page("/pilot:fast", 7, 2, true)];
        assert_eq!(writer_cpu(&two, 7, "/pilot"), 0);
        let free = [page("/pilot", 7, 4, true), page("/pilot:fast", 7, 0, true)];
        assert_eq!(writer_cpu(&free, 7, "/pilot"), 0);
        // Not tied, no cycles, or the cycles of another process or of another node.
        assert_eq!(writer_cpu(&[page("/pilot", 7, 0, true)], 7, "/pilot"), 0);
        assert_eq!(writer_cpu(&[], 7, "/pilot"), 0);
        assert_eq!(writer_cpu(&[page("/pilot", 8, 4, true)], 7, "/pilot"), 0);
        assert_eq!(writer_cpu(&[page("/pilot2", 7, 4, true)], 7, "/pilot"), 0);
        // A page left by a dead run says nothing.
        let dead = [page("/pilot", 7, 4, true), page("/pilot:old", 7, 2, false)];
        assert_eq!(writer_cpu(&dead, 7, "/pilot"), 4);
    }

    #[test]
    fn what_ros_2_asks_of_its_qos_and_crom_does_not_apply_is_told_with_what_crom_has() {
        let qos = |deadline, lifespan, liveliness, lease| Qos {
            deadline,
            lifespan,
            liveliness,
            liveliness_lease: lease,
            ..Qos::default()
        };
        let d = |sec, nsec| Some(QosDuration { sec, nsec });
        let at = |kind, qos| {
            let entity = Entity {
                domain_id: 0,
                zid: "1".into(),
                node_id: 1,
                entity_id: 2,
                kind,
                enclave: "/".into(),
                namespace: "/robot".into(),
                node_name: "planner".into(),
                endpoint: None,
            };
            let ep = Endpoint {
                name: "/plan".into(),
                ros_type: "a/msg/B".into(),
                type_hash: crom_idl::TypeHash([0; 32]),
                qos,
                backends: Vec::new(),
            };
            unapplied_qos(&entity, &ep)
        };
        // The default asks nothing.
        assert_eq!(at(EntityKind::Publisher, Qos::default()), None);
        assert_eq!(at(EntityKind::Subscription, qos(None, None, Liveliness::Automatic, None)), None);
        // Each one, alone, says what CROM has instead.
        let text = at(EntityKind::Subscription, qos(d(0, 250_000_000), None, Liveliness::Automatic, None)).unwrap();
        assert!(text.starts_with("subscription of /plan in node /robot/planner asks deadline 0.25s"), "{text}");
        assert!(text.ends_with("CROM has max_age where it is read"), "{text}");
        let text = at(EntityKind::Publisher, qos(None, d(1, 0), Liveliness::Automatic, None)).unwrap();
        assert!(
            text.contains("publisher of /plan") && text.contains("lifespan 1s") && text.contains("valid_for"),
            "{text}"
        );
        let text = at(EntityKind::Publisher, qos(None, None, Liveliness::ManualByTopic, None)).unwrap();
        assert!(text.contains("asks liveliness") && text.contains("the watcher of each writer"), "{text}");
        // A lease alone is asking for liveliness too.
        assert!(at(EntityKind::Publisher, qos(None, None, Liveliness::Automatic, d(5, 0)))
            .unwrap()
            .contains("liveliness"));
        // All of them, in one line, rmw_zenoh named.
        let text = at(EntityKind::Publisher, qos(d(1, 0), d(2, 0), Liveliness::ManualByTopic, d(3, 0))).unwrap();
        assert!(text.contains("deadline 1s, lifespan 2s, liveliness: not applied, as in rmw_zenoh"), "{text}");
        // A node in the root namespace.
        let entity = Entity {
            domain_id: 0,
            zid: "1".into(),
            node_id: 1,
            entity_id: 2,
            kind: EntityKind::ServiceClient,
            enclave: "/".into(),
            namespace: "/".into(),
            node_name: "n".into(),
            endpoint: None,
        };
        let ep = Endpoint {
            name: "/s".into(),
            ros_type: "a/srv/B".into(),
            type_hash: crom_idl::TypeHash([0; 32]),
            qos: qos(d(1, 0), None, Liveliness::Automatic, None),
            backends: Vec::new(),
        };
        assert!(unapplied_qos(&entity, &ep).unwrap().starts_with("endpoint of /s in node /n asks"));
    }

    #[test]
    fn what_is_not_applied_is_told_once_per_endpoint_of_a_topic_of_here() {
        let entity = |topic: &str, deadline: bool| Entity {
            domain_id: 0,
            zid: "1".into(),
            node_id: 1,
            entity_id: 2,
            kind: EntityKind::Publisher,
            enclave: "/".into(),
            namespace: "/".into(),
            node_name: "n".into(),
            endpoint: Some(Endpoint {
                name: topic.into(),
                ros_type: "a/msg/B".into(),
                type_hash: crom_idl::TypeHash([0; 32]),
                qos: Qos { deadline: deadline.then_some(QosDuration { sec: 1, nsec: 0 }), ..Qos::default() },
                backends: Vec::new(),
            }),
        };
        let node = Entity { kind: EntityKind::Node, endpoint: None, ..entity("/x", false) };
        let mut external: BTreeMap<String, Entity> = BTreeMap::new();
        external.insert("a".into(), entity("/here", true));
        external.insert("b".into(), entity("/elsewhere", true));
        external.insert("c".into(), entity("/here", false));
        external.insert("d".into(), node);
        let here = |topic: &str| topic == "/here";
        let mut told = BTreeSet::new();
        // Only the one on a topic of here that asks for something.
        let texts = still_untold_qos(&external, &mut told, here);
        assert_eq!(texts.len(), 1);
        assert!(texts[0].starts_with("publisher of /here"), "{texts:?}");
        assert_eq!(told, BTreeSet::from(["a".to_string()]));
        // Once.
        assert!(still_untold_qos(&external, &mut told, here).is_empty());
        // Gone, and back: told again.
        let back = external.remove("a").unwrap();
        assert!(still_untold_qos(&external, &mut told, here).is_empty());
        assert!(told.is_empty());
        external.insert("a".into(), back);
        assert_eq!(still_untold_qos(&external, &mut told, here).len(), 1);
        // A topic that becomes one of here.
        assert_eq!(still_untold_qos(&external, &mut told, |_| true).len(), 1);
        assert_eq!(told.len(), 2);
    }

    #[test]
    fn where_the_headers_of_a_type_are_is_known_once_and_agrees_with_a_walk() {
        let mut registry = crom_idl::Registry::new(crom_idl::ShareDirs::from_env());
        if registry.description("sensor_msgs/msg/Image").is_err() {
            eprintln!("the ROS 2 messages are not installed here: not tried");
            return;
        }
        for (ros_type, layout) in [
            ("std_msgs/msg/String", HeaderLayout::Without),
            ("geometry_msgs/msg/Twist", HeaderLayout::Without),
            ("std_msgs/msg/Header", HeaderLayout::First),
            ("sensor_msgs/msg/Image", HeaderLayout::First),
            ("nav_msgs/msg/Odometry", HeaderLayout::First),
            ("tf2_msgs/msg/TFMessage", HeaderLayout::Inside),
            ("visualization_msgs/msg/MarkerArray", HeaderLayout::Inside),
        ] {
            let description = registry.description(ros_type).unwrap();
            assert_eq!(header_layout(&description), layout, "{ros_type}");
            // Where it says the first stamp is, a walk of a message of that type says so too.
            let codec = crom_idl::cdr::Codec::new(&mut registry, ros_type).unwrap();
            let bytes = codec.encode(&codec.zero()).unwrap();
            let walked = codec.find(&bytes, HEADER_TYPE).unwrap();
            match layout {
                HeaderLayout::First => assert_eq!(walked.first(), Some(&FIRST_STAMP_AT), "{ros_type}"),
                HeaderLayout::Without => assert!(walked.is_empty(), "{ros_type}"),
                HeaderLayout::Inside => {}
            }
        }
    }

    #[test]
    fn data_keys_follow_the_byte_buffer_flag() {
        let record = |byte_buffer| EndpointRecord {
            start: 0,
            direction: Direction::Publisher,
            pid: 1,
            namespace: "/".into(),
            node: "n".into(),
            topic: "/camera/image".into(),
            ros_type: "sensor_msgs/msg/Image".into(),
            type_hash: crom_idl::TypeHash([0xab; 32]),
            capacity: 1,
            limit: 0,
            fixed: false,
            grown: 0,
            depth: 10,
            reliable: true,
            transient_local: false,
            byte_buffer,
            slot: "1-0".into(),
            local: false,
            integrity: false,
            valid_for_ns: 0,
        };
        let plain = State::data_key(7, &record(false)).unwrap();
        assert!(plain.starts_with("7/camera/image/sensor_msgs::msg::dds_::Image_/RIHS01_abab"), "{plain}");
        assert_eq!(State::data_key(7, &record(true)).unwrap(), format!("{plain}/_buf_cpu"));
    }

    #[test]
    fn errors_have_text() {
        assert!(!GatewayError::Session(SessionError::OpenFailed).to_string().is_empty());
        assert!(!GatewayError::Io(std::io::Error::other("x")).to_string().is_empty());
        let _ = format!("{:?}", GatewayConfig::new(Domain::new(0).unwrap(), Config::new()));
    }
}
