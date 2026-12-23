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

//! Gazebo in lockstep (D-62 (2)): the daemon drives the simulator instead of following its
//! `/clock`, so that simulated time never gets ahead of the cycles. Each round: the cycles
//! due at the instant run, one at a time (`crom::Lockstep`); what they wrote leaves for the
//! simulator; the simulator runs to the next instant a cycle is due and stops; what it
//! published up to there comes in; time advances to where it stopped. A slow machine takes
//! longer on the wall, and nothing else changes. Not bit by bit: the bridge of ROS 2 between
//! the two is asynchronous.

use crom::{ClockDriver, ClockSource, Domain, Lockstep, Time};
use crom_shm::Reader;
use crom_zenoh::protocol::Attachment;
use crom_zenoh::session::{Session, Subscriber};
use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, Weak};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// How long the simulator may take to answer, or to reach an instant, before it is given up.
pub(crate) const PATIENCE: Duration = Duration::from_secs(10);
/// The longest the simulator runs in one go when no cycle is due sooner: new cycles start soon.
const IDLE_STEP: i64 = 100_000_000;
/// How long after the world could not be driven it is tried again; its time is followed
/// meanwhile.
const RETRY: Duration = Duration::from_secs(5);
/// How long the world may take to answer when it is only told to go on by itself.
const LAST_WORD: Duration = Duration::from_secs(1);
/// How long what the cycles wrote may take to leave, and what the simulator published to
/// come in, before the round goes on without it.
const FLOW_PATIENCE: Duration = Duration::from_secs(1);
/// Samples in a row at the same interval before a topic is expected at its next one.
const REGULAR: u32 = 3;
/// The least a topic that came late before is waited for: a simulator may skip a sample
/// (a sensor that renders in a thread of its own), and then nothing comes.
const LEAST_WAIT: Duration = Duration::from_millis(20);
/// How many times the slowest it came, it is waited for.
const WAIT_FACTOR: u32 = 4;
/// The type of the service that stops and runs a world of Gazebo, as its key says it.
const CONTROL_DDS_TYPE: &str = "ros_gz_interfaces::srv::dds_::ControlWorld_";

fn locked<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// How far each forwarder of the daemon went: what the cycles wrote has left once every
/// one forwarded up to what its writer published.
#[derive(Default)]
pub(crate) struct Outflow {
    flows: Mutex<Vec<Weak<Flow>>>,
    moved: Condvar,
    // Who waits in `wait` (only while a simulator is driven): with none, a forwarder tells
    // how far it went with one store, no lock and no wake-up (the data path, D-131).
    waiting: AtomicUsize,
}

/// One forwarder: the slot it reads and the number of the last message it sent.
pub(crate) struct Flow {
    base: PathBuf,
    slot: String,
    type_hash: [u8; 32],
    forwarded: AtomicU64,
}

impl Outflow {
    /// A forwarder that reads `slot`: it tells with [`Outflow::forwarded`] how far it went.
    pub(crate) fn flow(&self, base: PathBuf, slot: String, type_hash: [u8; 32]) -> Arc<Flow> {
        let flow = Arc::new(Flow { base, slot, type_hash, forwarded: AtomicU64::new(0) });
        let mut flows = locked(&self.flows);
        flows.retain(|f| f.strong_count() > 0);
        flows.push(Arc::downgrade(&flow));
        flow
    }

    /// The forwarder of `flow` sent everything up to message `number`.
    pub(crate) fn forwarded(&self, flow: &Flow, number: u64) {
        flow.forwarded.store(number, Ordering::SeqCst);
        // A waiter counts itself, under the lock, before it looks: one not counted yet sees
        // this store when it looks (both SeqCst); one counted is woken under the lock.
        if self.waiting.load(Ordering::SeqCst) > 0 {
            let _flows = locked(&self.flows);
            self.moved.notify_all();
        }
    }

    // Waits until every forwarder sent what its writer published, for at most `patience`.
    // The slots still behind, if any. `readers` keeps what was opened, by slot.
    fn wait(&self, readers: &mut BTreeMap<String, Reader>, patience: Duration) -> Vec<String> {
        let live: Vec<Arc<Flow>> = locked(&self.flows).iter().filter_map(Weak::upgrade).collect();
        readers.retain(|slot, _| live.iter().any(|f| &f.slot == slot));
        let mut targets = Vec::new();
        for flow in &live {
            if !readers.contains_key(&flow.slot) {
                match Reader::connect(&flow.base, &flow.slot, &flow.type_hash) {
                    Ok(reader) => {
                        readers.insert(flow.slot.clone(), reader);
                    }
                    // Its writer is gone: nothing more leaves from it.
                    Err(_) => continue,
                }
            }
            if let Some(reader) = readers.get(&flow.slot) {
                targets.push((flow.clone(), reader.latest_seq()));
            }
        }
        let until = Instant::now() + patience;
        let mut flows = locked(&self.flows);
        // Counted while it waits, whatever way it leaves.
        struct Counted<'a>(&'a AtomicUsize);
        impl Drop for Counted<'_> {
            fn drop(&mut self) {
                self.0.fetch_sub(1, Ordering::SeqCst);
            }
        }
        self.waiting.fetch_add(1, Ordering::SeqCst);
        let _counted = Counted(&self.waiting);
        loop {
            let behind: Vec<String> = targets
                .iter()
                .filter(|(f, latest)| f.forwarded.load(Ordering::SeqCst) < *latest)
                .map(|(f, _)| f.slot.clone())
                .collect();
            let left = until.saturating_duration_since(Instant::now());
            if behind.is_empty() || left.is_zero() {
                return behind;
            }
            flows = self.moved.wait_timeout(flows, left).unwrap_or_else(|e| e.into_inner()).0;
        }
    }
}

/// What came from outside on each topic, by the stamps of its headers: a topic that comes
/// at regular instants is expected at its next one before the cycles of that instant run.
#[derive(Default)]
pub(crate) struct Arrivals {
    active: AtomicBool,
    topics: Mutex<BTreeMap<String, Arrival>>,
    came: Condvar,
}

#[derive(Default, Clone, Copy)]
struct Arrival {
    last: i64,
    period: i64,
    // Samples in a row at that period.
    regular: u32,
    // The longest it was waited for lately, on the wall, when it came.
    slowest: Option<Duration>,
}

impl Arrival {
    // Whether its next sample is due by `now`: its stamp is on the steps of the physics, as
    // the instants are, so it is exact; never before it can have been published.
    fn due(&self, now: i64) -> bool {
        self.regular >= REGULAR && self.period > 0 && self.last + self.period <= now
    }
}

impl Arrivals {
    /// Whether the stamps of what comes in are wanted: only while the simulator is driven.
    pub(crate) fn active(&self) -> bool {
        self.active.load(Ordering::Relaxed)
    }

    /// A sample of `topic` whose first header says `stamp` came in.
    pub(crate) fn note(&self, topic: &str, stamp: i64) {
        let mut topics = locked(&self.topics);
        let a = topics.entry(topic.to_string()).or_default();
        if stamp <= a.last {
            // The same instant again, or time that went back (the world was reset).
            if stamp < a.last {
                *a = Arrival { last: stamp, slowest: a.slowest, ..Arrival::default() };
            }
            return;
        }
        let gap = stamp - a.last;
        // The same interval, within what the steps of a clock make of it: a topic that comes
        // less evenly is not waited for (it would be waited for in vain).
        let same = a.period > 0 && (gap - a.period).abs() <= a.period / 50;
        if same {
            a.regular += 1;
        } else {
            a.regular = u32::from(a.last > 0);
        }
        a.period = if a.last > 0 { gap } else { 0 };
        a.last = stamp;
        self.came.notify_all();
    }

    // Waits until every regular topic due by `now` came: for at most `patience`, or for
    // WAIT_FACTOR times the slowest each came before (never less than LEAST_WAIT). The ones
    // that did not: they are not expected again until they are regular again.
    fn settle(&self, now: i64, patience: Duration) -> Vec<String> {
        let begun = Instant::now();
        let mut topics = locked(&self.topics);
        let waited: Vec<String> = topics.iter().filter(|(_, a)| a.due(now)).map(|(t, _)| t.clone()).collect();
        let wait = waited
            .iter()
            .filter_map(|t| topics.get(t))
            .map(|a| a.slowest.map_or(patience, |s| (s * WAIT_FACTOR).clamp(LEAST_WAIT, patience)))
            .max()
            .unwrap_or(Duration::ZERO);
        let until = begun + wait;
        let mut pending = waited;
        loop {
            let late: Vec<String> = topics.iter().filter(|(_, a)| a.due(now)).map(|(t, _)| t.clone()).collect();
            // How long the ones that came took, once: what they are waited for next time.
            let took = begun.elapsed();
            pending.retain(|topic| {
                if late.contains(topic) {
                    return true;
                }
                if let Some(a) = topics.get_mut(topic) {
                    // The slowest lately: older ones count less and less.
                    let older = a.slowest.map_or(Duration::ZERO, |s| s * 7 / 8);
                    a.slowest = Some(took.max(older));
                }
                false
            });
            let left = until.saturating_duration_since(Instant::now());
            if late.is_empty() {
                return late;
            }
            if left.is_zero() {
                for topic in &late {
                    if let Some(a) = topics.get_mut(topic) {
                        a.regular = 0;
                    }
                }
                return late;
            }
            topics = self.came.wait_timeout(topics, left).unwrap_or_else(|e| e.into_inner()).0;
        }
    }

    fn start(&self) {
        locked(&self.topics).clear();
        self.active.store(true, Ordering::Relaxed);
    }

    fn stop(&self) {
        self.active.store(false, Ordering::Relaxed);
    }
}

/// The time `/clock` last said, and what wakes whoever waits for it. While the world is
/// not driven, the clock of the domain follows it, as without lockstep.
#[derive(Default)]
struct SimTime {
    now: AtomicI64,
    seen: AtomicU64,
    lock: Mutex<()>,
    moved: Condvar,
    follow: Mutex<Option<ClockDriver>>,
}

impl SimTime {
    fn set(&self, now: i64) {
        let before = self.now.swap(now, Ordering::SeqCst);
        self.seen.fetch_add(1, Ordering::SeqCst);
        if let Some(driver) = locked(&self.follow).as_ref() {
            // A reset is the world going back, not the clock being a little ahead of it
            // (it may be, when it went on between two messages: D-148).
            if now < before {
                driver.reset(Time::from_nanoseconds(now), 0.0);
            } else {
                driver.advance(Time::from_nanoseconds(now), 0.0);
            }
        }
        let _held = locked(&self.lock);
        self.moved.notify_all();
    }

    // Waits for a time that `ok` takes, said after `after` samples, for at most `patience`
    // and never past a stop (`wake` tells it).
    fn wait(&self, after: u64, ok: impl Fn(i64) -> bool, patience: Duration, stop: &AtomicBool) -> Option<i64> {
        let until = Instant::now() + patience;
        let mut held = locked(&self.lock);
        loop {
            let now = self.now.load(Ordering::SeqCst);
            if self.seen.load(Ordering::SeqCst) > after && ok(now) {
                return Some(now);
            }
            let left = until.saturating_duration_since(Instant::now());
            if left.is_zero() || stop.load(Ordering::SeqCst) {
                return None;
            }
            held = self.moved.wait_timeout(held, left).unwrap_or_else(|e| e.into_inner()).0;
        }
    }

    // Wakes whoever waits: to see a stop.
    fn wake(&self) {
        let _held = locked(&self.lock);
        self.moved.notify_all();
    }
}

/// What the simulator is asked: stop, or run to an instant and stop there.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Control {
    Pause,
    Run,
    RunTo(i64),
}

/// The request of `ros_gz_interfaces/srv/ControlWorld`, in CDR: pause, step, multi_step,
/// reset (three flags), seed, and the instant to run to.
pub(crate) fn control_request(control: Control) -> Vec<u8> {
    let (pause, to) = match control {
        Control::Pause => (true, 0),
        Control::Run => (false, 0),
        Control::RunTo(to) => (false, to),
    };
    let mut out = vec![0, 1, 0, 0];
    out.extend_from_slice(&[u8::from(pause), 0, 0, 0]);
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&[0, 0, 0, 0]);
    out.extend_from_slice(&0u32.to_le_bytes());
    let (sec, nanosec) = crom::ns_to_msg(to);
    out.extend_from_slice(&sec.to_le_bytes());
    out.extend_from_slice(&nanosec.to_le_bytes());
    out
}

/// What the world said: `Some(success)`, or `None` for something that is not an answer.
fn control_response(payload: &[u8]) -> Option<bool> {
    payload.get(4).map(|b| *b != 0)
}

/// What reads the time a sample of `/clock` says, if it is one and not ours.
pub(crate) type ReadClock = dyn Fn(&crom_zenoh::session::Sample<'_>) -> Option<i64> + Send + Sync;

/// The daemon driving a world of Gazebo, in a thread of its own.
pub(crate) struct Conductor {
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<Result<(), String>>>,
    status: Arc<Mutex<Status>>,
    time: Arc<SimTime>,
    _clock: Subscriber,
}

/// What the conductor does (it changes seldom: the daemon logs it), and how its rounds went
/// (they change all the time: only `crom clock` says them).
#[derive(Default)]
struct Status {
    doing: String,
    counts: String,
}

/// What the conductor needs from the daemon.
pub(crate) struct Context {
    pub(crate) session: Session,
    pub(crate) domain: Domain,
    pub(crate) world: String,
    pub(crate) gid: [u8; 16],
    pub(crate) outflow: Arc<Outflow>,
    pub(crate) arrivals: Arc<Arrivals>,
    pub(crate) patience: Duration,
    /// Reads a sample of `/clock` as the daemon does: the time, if it is one and not ours.
    pub(crate) clock_key: String,
    pub(crate) read_clock: Box<ReadClock>,
    /// The clock of the domain, if the daemon held it already (following `/clock`): taken
    /// as it is, never let go in between.
    pub(crate) driver: Option<ClockDriver>,
    /// What it says, in the log and the box.
    pub(crate) voice: crate::blackbox::Voice,
}

impl Conductor {
    /// Holds the clock of the domain and drives the world of `context` with it, following
    /// its `/clock` while it cannot (the world is not there, does not answer, a cycle does
    /// not answer) and trying again. Ends on its own only if another source holds the
    /// clock. Dropped, the world runs on its own again.
    pub(crate) fn start(context: Context) -> Result<Self, String> {
        let time = Arc::new(SimTime::default());
        *locked(&time.follow) = context.driver;
        let heard = time.clone();
        let read = context.read_clock;
        let clock = context
            .session
            .declare_subscriber(&context.clock_key, move |s| {
                if let Some(now) = read(&s) {
                    heard.set(now);
                }
            })
            .map_err(|e| format!("cannot listen to /clock: {e}"))?;
        let stop = Arc::new(AtomicBool::new(false));
        let status = Arc::new(Mutex::new(Status {
            doing: format!("tries to drive gazebo world '{}'", context.world),
            counts: String::new(),
        }));
        let world = World {
            session: context.session,
            key: format!("{}/world/{}/control/{CONTROL_DDS_TYPE}/*", context.domain.id(), context.world),
            gid: context.gid,
            sequence: 0,
            patience: context.patience,
            stop: stop.clone(),
        };
        let round = Round {
            world,
            domain: context.domain,
            time: time.clone(),
            outflow: context.outflow,
            arrivals: context.arrivals,
            stop: stop.clone(),
            patience: context.patience,
            name: context.world,
            status: status.clone(),
            voice: context.voice,
        };
        let thread = std::thread::Builder::new()
            .name("cromd-conduct".into())
            .spawn(move || round.run())
            .map_err(|e| format!("cannot start the thread that drives it: {e}"))?;
        Ok(Conductor { stop, thread: Some(thread), status, time, _clock: clock })
    }

    /// What it does with the clock, said as the daemon says it.
    pub(crate) fn status(&self) -> String {
        locked(&self.status).doing.clone()
    }

    /// The same, with how its rounds went.
    pub(crate) fn detail(&self) -> String {
        let status = locked(&self.status);
        if status.counts.is_empty() {
            status.doing.clone()
        } else {
            format!("{}: {}", status.doing, status.counts)
        }
    }

    /// Why it ended, once it did: `Some(Ok(()))` when it was stopped.
    pub(crate) fn ended(&mut self) -> Option<Result<(), String>> {
        if !self.thread.as_ref().is_some_and(JoinHandle::is_finished) {
            return None;
        }
        let thread = self.thread.take()?;
        Some(thread.join().unwrap_or_else(|_| Err("the thread that drives it panicked".into())))
    }
}

impl Conductor {
    // Stops driving: the world runs by itself again.
    fn halt(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        self.time.wake();
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }

    /// Stops driving, and gives the clock of the domain back as it stands (to follow
    /// `/clock` again without a reset of time).
    pub(crate) fn into_driver(mut self) -> Option<ClockDriver> {
        self.halt();
        locked(&self.time.follow).take()
    }
}

impl Drop for Conductor {
    fn drop(&mut self) {
        self.halt();
    }
}

// The service of the world, as a client of ROS 2 asks it.
struct World {
    session: Session,
    key: String,
    gid: [u8; 16],
    sequence: i64,
    patience: Duration,
    stop: Arc<AtomicBool>,
}

// How often a wait for the world looks whether it was stopped.
const STOP_LOOK: Duration = Duration::from_millis(50);

impl World {
    // Asked while it drives: a stop ends the wait.
    fn ask(&mut self, control: Control) -> Result<(), String> {
        self.ask_within(control, self.patience, true)
    }

    // Its last word is waited for (`LAST_WORD`), stop or not.
    fn ask_within(&mut self, control: Control, patience: Duration, stoppable: bool) -> Result<(), String> {
        self.sequence += 1;
        let attachment =
            Attachment { sequence: self.sequence, timestamp_ns: crate::gateway::now_ns(), gid: self.gid, check: None };
        let (tx, rx) = std::sync::mpsc::sync_channel::<Option<bool>>(4);
        self.session
            .get_any(&self.key, &control_request(control), Some(&attachment.encode()), Some(patience), move |r| {
                let _ = tx.try_send(if r.ok { control_response(r.payload) } else { None });
            })
            .map_err(|e| format!("cannot ask the world: {e}"))?;
        let until = Instant::now() + patience;
        let answer = loop {
            let left = until.saturating_duration_since(Instant::now());
            let slice = if stoppable { left.min(STOP_LOOK) } else { left };
            match rx.recv_timeout(slice) {
                Err(std::sync::mpsc::RecvTimeoutError::Timeout)
                    if !left.is_zero() && !(stoppable && self.stop.load(Ordering::SeqCst)) => {}
                other => break other,
            }
        };
        match answer {
            Ok(Some(true)) => Ok(()),
            Ok(Some(false)) => Err(format!("the world refused {control:?}")),
            Ok(None) => Err("the world answered something that is not an answer".into()),
            Err(_) => {
                Err(format!("the world did not answer in {patience:?} (is Gazebo there, with its control bridged?)"))
            }
        }
    }
}

struct Round {
    world: World,
    domain: Domain,
    time: Arc<SimTime>,
    outflow: Arc<Outflow>,
    arrivals: Arc<Arrivals>,
    stop: Arc<AtomicBool>,
    patience: Duration,
    name: String,
    status: Arc<Mutex<Status>>,
    voice: crate::blackbox::Voice,
}

impl Round {
    fn stopped(&self) -> bool {
        self.stop.load(Ordering::SeqCst)
    }

    fn run(mut self) -> Result<(), String> {
        if locked(&self.time.follow).is_none() {
            let driver = ClockDriver::claim(&self.domain, ClockSource::Simulation, Time::ZERO, 0.0)
                .map_err(|e| e.to_string())?
                .ok_or("another source drives the clock of the domain")?;
            *locked(&self.time.follow) = Some(driver);
        }
        // What it does goes in its status: the daemon logs it when it changes.
        while !self.stopped() {
            let (why, stopped_it) = match self.drive() {
                Ok(()) => break,
                Err(failure) => failure,
            };
            self.arrivals.stop();
            if self.stopped() {
                break;
            }
            *locked(&self.status) = Status {
                doing: format!(
                    "cannot drive gazebo world '{}' ({why}): follows /clock, tries again every {RETRY:?}",
                    self.name
                ),
                counts: String::new(),
            };
            // Stopped by us: it goes on by itself meanwhile.
            if stopped_it {
                let _ = self.world.ask_within(Control::Run, LAST_WORD, false);
            }
            let until = Instant::now() + RETRY;
            while !self.stopped() && Instant::now() < until {
                std::thread::sleep(Duration::from_millis(50));
            }
        }
        self.arrivals.stop();
        // Never left stopped.
        let _ = self.world.ask_within(Control::Run, LAST_WORD, false);
        Ok(())
    }

    // Drives the world until it is stopped (`Ok`), or why it could not, and whether the
    // world was stopped by it.
    fn drive(&mut self) -> Result<(), (String, bool)> {
        // Stopped first, and its time as it stands.
        self.world.ask(Control::Pause).map_err(|e| (e, false))?;
        let seen = self.time.seen.load(Ordering::SeqCst);
        let start = self
            .time
            .wait(seen, |_| true, self.patience, &self.stop)
            .ok_or(("/clock says nothing".to_string(), true))?;
        let driver = locked(&self.time.follow).take().ok_or(("the clock is not held".to_string(), true))?;
        let mut lockstep = Lockstep::take_over(driver, &self.domain, Time::from_nanoseconds(start));
        lockstep.set_patience(self.patience);
        self.arrivals.start();
        *locked(&self.status) =
            Status { doing: format!("drives gazebo world '{}' in lockstep", self.name), counts: String::new() };
        let result = self.rounds(&mut lockstep, start);
        // Back to following its time, the clock never let go.
        *locked(&self.time.follow) = lockstep.into_driver();
        result.map_err(|e| (e, true))
    }

    // `world_at`: the time of the world, which the clock may be a little ahead of when it
    // is taken over (D-148): the first round brings the world there.
    fn rounds(&mut self, lockstep: &mut Lockstep, mut world_at: i64) -> Result<(), String> {
        let mut readers = BTreeMap::new();
        let mut said: BTreeSet<String> = BTreeSet::new();
        // Rounds, and those that went on without what they waited for: in its status.
        let (mut rounds, mut out_late, mut in_late) = (0u64, 0u64, 0u64);
        let stop = self.stop.clone();
        let stopped = move || stop.load(Ordering::SeqCst);
        loop {
            // The cycles due now, one at a time; then what they wrote leaves. `None` is no
            // cycle at all, or a stop.
            let next = lockstep.run_due(&stopped).map_err(|e| e.to_string())?;
            if stopped() {
                return Ok(());
            }
            let now = lockstep.now().nanoseconds();
            rounds += 1;
            let behind = self.outflow.wait(&mut readers, FLOW_PATIENCE);
            out_late += u64::from(!behind.is_empty());
            for slot in behind {
                if said.insert(format!("out {slot}")) {
                    self.voice.say(
                        crom::blackbox::Kind::Clock,
                        crom::Level::Warn,
                        &format!("gazebo: what {slot} wrote had not left in {FLOW_PATIENCE:?}: the world went on"),
                    );
                }
            }
            // The world runs to the next instant a cycle is due, and stops there.
            let target = next.map_or(now + IDLE_STEP, |t| t.nanoseconds()).min(now + IDLE_STEP).max(now + 1);
            let seen = self.time.seen.load(Ordering::SeqCst);
            let asked = self.world.ask(Control::RunTo(target));
            let reached = asked.and_then(|()| {
                self.time
                    .wait(seen, |t| t >= target || t < world_at, self.patience, &self.stop)
                    .ok_or_else(|| format!("/clock did not reach {target} ns in {:?}", self.patience))
            });
            // A stop ends any wait: not a failure.
            if stopped() {
                return Ok(());
            }
            let reached = reached?;
            // What the world published up to there comes in before the cycles see it.
            let late = self.arrivals.settle(reached, FLOW_PATIENCE);
            in_late += u64::from(!late.is_empty());
            if rounds % 100 == 0 || !late.is_empty() {
                locked(&self.status).counts =
                    format!("{rounds} rounds, {out_late} waited in vain for what left, {in_late} for what came");
            }
            for topic in late {
                if said.insert(format!("in {topic}")) {
                    self.voice.say(crom::blackbox::Kind::Clock, crom::Level::Warn, &format!("gazebo: {topic} did not come in {FLOW_PATIENCE:?} at its instant: not waited for until it is regular again"));
                }
            }
            let back = reached < world_at;
            world_at = reached;
            if back {
                // The world started again (reset): time does too, and everybody is told.
                self.voice.say(
                    crom::blackbox::Kind::Clock,
                    crom::Level::Warn,
                    &format!("gazebo: the world started again, at {reached} ns (it was at {now} ns)"),
                );
                lockstep.reset(Time::from_nanoseconds(reached));
            } else {
                lockstep.advance(Time::from_nanoseconds(reached));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_pin_or_an_option_names_the_world_to_drive() {
        use crate::gateway::ClockPolicy;
        let world = |w: &str| Some(ClockPolicy::Gazebo(w.into()));
        assert_eq!(ClockPolicy::from_pin("gazebo\n"), world("default"));
        assert_eq!(ClockPolicy::from_pin("gazebo small_house\n"), world("small_house"));
        assert_eq!(ClockPolicy::from_pin("gazebo:warehouse"), world("warehouse"));
        assert_eq!(ClockPolicy::from_pin("gazebo:"), None);
        assert_eq!(ClockPolicy::from_pin("gazebo 2w"), None);
        assert_eq!(ClockPolicy::from_pin("gazebos"), None);
        assert_eq!(ClockPolicy::from_pin("sim"), Some(ClockPolicy::Sim));
    }

    #[test]
    fn the_request_says_pause_or_where_to_run_to() {
        let pause = control_request(Control::Pause);
        assert_eq!(pause.len(), 4 + 24);
        assert_eq!(pause[4], 1);
        let to = control_request(Control::RunTo(1_033_000_000));
        assert_eq!(to[4], 0);
        assert_eq!(i32::from_le_bytes(to[20..24].try_into().unwrap()), 1);
        assert_eq!(u32::from_le_bytes(to[24..28].try_into().unwrap()), 33_000_000);
        assert_eq!(control_request(Control::Run)[20..28], [0; 8]);
        assert_eq!(control_response(&[0, 1, 0, 0, 1]), Some(true));
        assert_eq!(control_response(&[0, 1, 0, 0, 0]), Some(false));
        assert_eq!(control_response(&[0, 1]), None);
    }

    #[test]
    fn a_topic_is_expected_once_it_is_regular_and_not_after_it_failed() {
        let a = Arrivals::default();
        a.start();
        // 10 Hz from 1 s on.
        for i in 0..3 {
            a.note("/scan", 1_000_000_000 + i * 100_000_000);
        }
        let due = |now| locked(&a.topics)["/scan"].due(now);
        assert!(!due(1_250_000_000), "two intervals are not yet regular");
        a.note("/scan", 1_300_000_000);
        assert!(!due(1_350_000_000), "between two samples nothing is due");
        assert!(!due(1_395_000_000), "not before its instant: it cannot have been published");
        assert!(due(1_400_000_000) && due(1_420_000_000));
        // It comes: nothing is waited for.
        a.note("/scan", 1_400_000_000);
        assert!(a.settle(1_400_000_000, Duration::from_millis(10)).is_empty());
        // It does not: said once, then not waited for.
        assert_eq!(a.settle(1_500_000_000, Duration::from_millis(10)), vec!["/scan".to_string()]);
        assert!(a.settle(1_600_000_000, Duration::from_millis(10)).is_empty());
        // Regular again, and it comes 5 ms after it is waited for: a sample the simulator
        // skips later is waited for about that long, not for all the patience.
        for k in 0..4 {
            a.note("/scan", 1_700_000_000 + k * 100_000_000);
        }
        std::thread::scope(|threads| {
            threads.spawn(|| {
                std::thread::sleep(Duration::from_millis(5));
                a.note("/scan", 2_100_000_000);
            });
            assert!(a.settle(2_100_000_000, Duration::from_secs(1)).is_empty());
        });
        let begun = Instant::now();
        assert_eq!(a.settle(2_200_000_000, Duration::from_secs(1)), vec!["/scan".to_string()]);
        assert!(begun.elapsed() < Duration::from_millis(200), "{:?}", begun.elapsed());
        // Time goes back: it starts over.
        a.note("/scan", 5);
        assert_eq!(locked(&a.topics)["/scan"].regular, 0);
        // A first interval that is not the others does not stay as its period (a sensor
        // whose first sample is not on its grid).
        for stamp in [10_000_000, 200_000_000, 400_000_000, 600_000_000, 800_000_000] {
            a.note("/lidar", stamp);
        }
        let lidar = locked(&a.topics)["/lidar"];
        assert_eq!(lidar.period, 200_000_000);
        assert!(!lidar.due(975_000_000) && lidar.due(1_000_000_000));
        // Uneven, by more than the steps of a clock: never waited for.
        for stamp in [0, 33_000_000, 70_000_000, 100_000_000, 135_000_000, 165_000_000] {
            a.note("/uneven", stamp);
        }
        assert!(!locked(&a.topics)["/uneven"].due(1_000_000_000));
        // An irregular topic (a goal now and then) is never waited for.
        for stamp in [1_000_000_000, 3_000_000_000, 3_500_000_000, 9_000_000_000] {
            a.note("/goal", stamp);
        }
        assert!(!locked(&a.topics)["/goal"].due(20_000_000_000));
    }
}
