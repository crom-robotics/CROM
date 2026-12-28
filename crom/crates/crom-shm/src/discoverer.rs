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

//! The discoverer of a process (D-170): who joins is prepared off the threads that use it.
//!
//! One thread per process, started with its first port (a writer, or a job of the crom
//! crate), sleeps on the counters of its domains (a futex each: the slots, and the readers of
//! the slots) and does all the work of a change: reading the directory, opening and mapping
//! the slots of new writers and the hazard segments of new readers, closing those that left.
//! What it prepares is handed through [`crate::exchange`]: the hot paths only swap.
//!
//! Work is given to it as [`Job`]s: a writer's table of readers (here), the writers of an
//! input or the slots a trigger watches (the crom crate). A job runs once when it joins, and
//! then on each change of its domain, or when it is asked ([`poke`]).

use crate::topic::{Bell, Epoch, Stop};
use crate::{Error, Result, Worker};
use std::cell::RefCell;
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::AtomicU32;
use std::sync::atomic::Ordering::SeqCst;
use std::sync::{Arc, Mutex, OnceLock, Weak};
use std::time::{Duration, Instant};

/// The slots of a domain by topic key: the writer ids of each (see [`crate::slots`]).
pub type Listing = HashMap<String, Vec<String>>;

/// Work done by the discoverer when its domain changes.
pub trait Job: Send + Sync {
    /// Brings what it prepares in line with the domain. Asks to be run again after a while
    /// if it must look again without a change (something that failed and may not fail later).
    fn run(&self, change: &Change<'_>) -> Option<Duration>;
}

/// What changed since a job last ran.
pub struct Change<'a> {
    first: bool,
    slots: bool,
    readers: bool,
    asked: bool,
    due: bool,
    domain: &'a Round,
}

impl Change<'_> {
    /// It runs for the first time.
    pub fn first(&self) -> bool {
        self.first
    }

    /// Slots came or went in its domain (or it runs for the first time).
    pub fn slots(&self) -> bool {
        self.first || self.slots
    }

    /// Readers joined or left a slot of its domain (or it runs for the first time).
    pub fn readers(&self) -> bool {
        self.first || self.readers
    }

    /// Some job of the process asked the discoverer to run ([`poke`]).
    pub fn asked(&self) -> bool {
        self.asked
    }

    /// It runs because it asked to run again after a while ([`Job::run`]'s answer).
    pub fn due(&self) -> bool {
        self.due
    }

    /// The slots of its domain now: the directory is read once per change, whoever asks.
    pub fn listing(&self) -> Result<Arc<Listing>> {
        self.domain.listing()
    }
}

// A domain in one round of the discoverer: the directory is read when a job asks.
struct Round {
    base: PathBuf,
    listing: RefCell<Option<Arc<Listing>>>,
}

impl Round {
    fn listing(&self) -> Result<Arc<Listing>> {
        if let Some(listing) = self.listing.borrow().as_ref() {
            return Ok(listing.clone());
        }
        let read = Arc::new(crate::slots(&self.base)?);
        *self.listing.borrow_mut() = Some(read.clone());
        Ok(read)
    }
}

/// A domain the discoverer watches, as its jobs and ports see it.
pub struct Domain {
    base: PathBuf,
    epoch: Epoch,
    // The counters of the slots and of their readers as of the last round that ran its jobs:
    // what a port compares with the counters to know whether the discoverer caught up.
    processed: AtomicU32,
    processed_readers: AtomicU32,
    // Of the discoverer alone: the counters it last saw, and the slots read then.
    seen: Mutex<Seen>,
}

#[derive(Default)]
struct Seen {
    slots: Option<u32>,
    readers: Option<u32>,
    listing: Option<(u32, Arc<Listing>)>,
}

impl std::fmt::Debug for Domain {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Domain").field("base", &self.base).field("processed", &self.processed()).finish_non_exhaustive()
    }
}

impl Domain {
    /// Its counter of slots.
    pub fn epoch(&self) -> &Epoch {
        &self.epoch
    }

    /// The counter of slots as of the last round of the discoverer.
    pub fn processed(&self) -> u32 {
        self.processed.load(SeqCst)
    }

    /// Whether the discoverer ran a round on what the counter of slots said at `seen`.
    pub fn caught_up(&self, seen: u32) -> bool {
        self.processed().wrapping_sub(seen) < u32::MAX / 2
    }
}

// A job as one round runs it: its domain, itself, whether it is its first run and whether
// it asked to run again now.
type Due = (Arc<Domain>, Arc<dyn Job>, bool, bool);

struct Joined {
    domain: Arc<Domain>,
    job: Weak<dyn Job>,
    first: bool,
    again: Option<Instant>,
}

#[derive(Default)]
struct State {
    jobs: Vec<Joined>,
    worker: Option<Worker>,
}

struct Shared {
    state: Mutex<State>,
    // Rung after each round: who waits for something prepared looks again.
    rounds: Bell,
    // Rung to ask for a round.
    asked: Bell,
}

fn shared() -> &'static Shared {
    static SHARED: OnceLock<Shared> = OnceLock::new();
    SHARED.get_or_init(|| Shared { state: Mutex::default(), rounds: Bell::new(), asked: Bell::new() })
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

/// Gives `job`, of the domain at `base`, to the discoverer of this process, starting it if it
/// is not running. The discoverer keeps it while someone else holds it. Returns its domain.
pub fn join(base: &Path, job: &Arc<dyn Job>) -> Result<Arc<Domain>> {
    let epoch = Epoch::open(base)?;
    let shared = shared();
    let mut state = lock(&shared.state);
    let known = state.jobs.iter().map(|j| &j.domain).find(|d| d.epoch.id() == epoch.id()).cloned();
    let domain = known.unwrap_or_else(|| {
        Arc::new(Domain {
            base: base.to_path_buf(),
            epoch,
            processed: AtomicU32::new(0),
            processed_readers: AtomicU32::new(0),
            seen: Mutex::default(),
        })
    });
    state.jobs.push(Joined { domain: domain.clone(), job: Arc::downgrade(job), first: true, again: None });
    if state.worker.as_ref().map_or(true, Worker::finished) {
        // It never ends unasked (D-168): one that ended died, and is said and started again.
        if let Some(why) = state.worker.take().and_then(|dead| dead.died()) {
            eprintln!("crom: the discoverer of this process ended ({why}); started again");
        }
        let worker = Worker::start("crom-discoverer", Worker::READY_WITHIN, |_| Ok(()), |stop, ()| work(stop));
        match worker {
            Ok(worker) => state.worker = Some(worker),
            Err(why) => {
                state.jobs.pop();
                return Err(Error::Io(std::io::Error::other(why)));
            }
        }
    }
    drop(state);
    shared.asked.ring();
    Ok(domain)
}

/// Asks the discoverer for a round now: a job has something new to do (a port moved).
pub fn poke() {
    shared().asked.ring();
}

/// Rung after each round of the discoverer: what a port that waits for something prepared
/// sleeps on, with the count it saw before looking.
pub fn rounds() -> &'static Bell {
    &shared().rounds
}

// The domain at `base` the discoverer watches, if it watches it: found by its directory,
// opening nothing.
fn watched(base: &Path) -> Option<Arc<Domain>> {
    lock(&shared().state).jobs.iter().map(|j| &j.domain).find(|d| d.base == base).cloned()
}

/// Says a reader joined or left a slot of the domain at `base`, waking the discoverers that
/// wait on it: through the counter the discoverer of this process holds, if it holds it (no
/// file opened), else opening it.
pub fn readers_moved(base: &Path) {
    match watched(base) {
        Some(domain) => domain.epoch.bump_readers(),
        None => {
            if let Ok(epoch) = Epoch::open(base) {
                epoch.bump_readers();
            }
        }
    }
}

/// Waits, at most `within`, until the discoverer of this process has done what the domain at
/// `base` asks of it now (slots and readers that came and went, jobs that joined): what a
/// program does outside real time next finds it done, and the discoverer holds nothing open
/// meanwhile. At once when it does not watch that domain, or no longer does (its last job
/// went: no round runs it again). Whether it was done within `within`.
pub fn settle(base: &Path, within: Duration) -> bool {
    let Some(domain) = watched(base) else { return true };
    let start = Instant::now();
    let shared = shared();
    loop {
        let rung = shared.rounds.rung();
        // Looked at each time: a job dropped meanwhile takes its domain out of the rounds.
        let (alive, new) = {
            let state = lock(&shared.state);
            let mut mine =
                state.jobs.iter().filter(|j| Arc::ptr_eq(&j.domain, &domain) && j.job.strong_count() > 0).peekable();
            (mine.peek().is_some(), mine.any(|j| j.first))
        };
        let (slots, readers) = (domain.epoch.value(), domain.epoch.readers());
        if !alive || (!new && domain.processed() == slots && domain.processed_readers.load(SeqCst) == readers) {
            return true;
        }
        let left = within.saturating_sub(start.elapsed());
        if left.is_zero() || !running() {
            return false;
        }
        shared.rounds.sleeping(true);
        let slept = shared.rounds.rung() != rung
            || crate::futex::wait_many(&[(shared.rounds.futex_word(), rung)], left.min(POLL * 10)).unwrap_or(false);
        shared.rounds.sleeping(false);
        if !slept {
            std::thread::sleep(left.min(POLL));
        }
    }
}

/// Whether the discoverer of this process is running.
pub fn running() -> bool {
    lock(&shared().state).worker.as_ref().is_some_and(|w| !w.finished())
}

// The longest the discoverer sleeps without a change (it wakes on every change anyway).
const SLEEP: Duration = Duration::from_secs(3600);
// When the counters cannot all be slept on at once (an old kernel, too many domains).
const POLL: Duration = Duration::from_millis(10);

// The thread of the discoverer: a round on each change, until it is stopped. With no job it
// holds nothing and sleeps on the bell that asks (a new job rings it): it never ends unasked,
// so no thread of it is left unjoined (D-168).
fn work(stop: &Stop) {
    let shared = shared();
    let mut asked_seen = shared.asked.rung();
    let mut asked = true;
    while !stop.stopped() {
        // The jobs alive, and the domains they are in.
        let (jobs, domains) = {
            let mut state = lock(&shared.state);
            state.jobs.retain(|j| j.job.strong_count() > 0);
            let jobs: Vec<Due> = state
                .jobs
                .iter_mut()
                .filter_map(|j| {
                    let due = j.again.is_some_and(|at| Instant::now() >= at);
                    let first = std::mem::replace(&mut j.first, false);
                    if due {
                        j.again = None;
                    }
                    Some((j.domain.clone(), j.job.upgrade()?, first, due))
                })
                .collect();
            let mut domains: Vec<Arc<Domain>> = Vec::new();
            for (domain, ..) in &jobs {
                if !domains.iter().any(|d| Arc::ptr_eq(d, domain)) {
                    domains.push(domain.clone());
                }
            }
            (jobs, domains)
        };
        let mut agains: Vec<(Weak<dyn Job>, Duration)> = Vec::new();
        for domain in &domains {
            let (slots, readers) = (domain.epoch.value(), domain.epoch.readers());
            let mut seen = lock(&domain.seen);
            let slots_moved = seen.slots != Some(slots);
            let readers_moved = seen.readers != Some(readers);
            // The slots read in an earlier round still serve while the counter has not moved.
            let cached = seen.listing.as_ref().filter(|(at, _)| *at == slots).map(|(_, l)| l.clone());
            let round = Round { base: domain.base.clone(), listing: RefCell::new(cached) };
            for (_, job, first, due) in jobs.iter().filter(|(d, ..)| Arc::ptr_eq(d, domain)) {
                if !(*first || *due || slots_moved || readers_moved || asked) {
                    continue;
                }
                let change = Change {
                    first: *first,
                    slots: slots_moved,
                    readers: readers_moved,
                    asked,
                    due: *due,
                    domain: &round,
                };
                let ran = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| job.run(&change)));
                // A job that panics is looked at again in a while, as one that failed.
                let again = ran.unwrap_or(Some(Duration::from_secs(1)));
                if let Some(after) = again {
                    agains.push((Arc::downgrade(job), after));
                }
            }
            if let Some(listing) = round.listing.into_inner() {
                seen.listing = Some((slots, listing));
            }
            seen.slots = Some(slots);
            seen.readers = Some(readers);
            drop(seen);
            domain.processed_readers.store(readers, SeqCst);
            domain.processed.store(slots, SeqCst);
        }
        let next = {
            let mut state = lock(&shared.state);
            let now = Instant::now();
            for (job, after) in agains {
                if let Some(j) = state.jobs.iter_mut().find(|j| Weak::ptr_eq(&j.job, &job)) {
                    j.again = Some(now + after);
                }
            }
            state.jobs.iter().filter_map(|j| j.again).min()
        };
        drop(jobs);
        shared.rounds.ring();
        // Sleeps on every counter as it was read, the bell that asks, and the stop.
        let timeout = next.map_or(SLEEP, |at| at.saturating_duration_since(Instant::now()));
        let mut words: Vec<(&AtomicU32, u32)> = Vec::with_capacity(domains.len() * 2 + 2);
        for domain in &domains {
            let seen = lock(&domain.seen);
            words.push((domain.epoch.futex_word(), seen.slots.unwrap_or(0)));
            words.push((domain.epoch.readers_futex(), seen.readers.unwrap_or(0)));
        }
        words.push((shared.asked.futex_word(), asked_seen));
        words.push((stop.futex_word(), 0));
        shared.asked.sleeping(true);
        let moved = words.iter().any(|(word, seen)| word.load(SeqCst) != *seen);
        let slept = moved || timeout.is_zero() || crate::futex::wait_many(&words, timeout).unwrap_or(false);
        shared.asked.sleeping(false);
        if !slept {
            std::thread::sleep(timeout.min(POLL));
        }
        let now = shared.asked.rung();
        asked = now != asked_seen;
        asked_seen = now;
    }
}

/// Whether the discoverer has run every job joined so far at least once: for tests.
pub fn idle() -> bool {
    lock(&shared().state).jobs.iter().all(|j| !j.first)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicUsize;

    struct Counting {
        runs: AtomicUsize,
        slots: AtomicUsize,
        readers: AtomicUsize,
    }

    impl Job for Counting {
        fn run(&self, change: &Change<'_>) -> Option<Duration> {
            self.runs.fetch_add(1, SeqCst);
            if change.slots() && !change.first() {
                self.slots.fetch_add(1, SeqCst);
            }
            if change.readers() && !change.first() {
                self.readers.fetch_add(1, SeqCst);
            }
            None
        }
    }

    fn until(what: impl Fn() -> bool) {
        let start = Instant::now();
        while !what() {
            assert!(start.elapsed() < Duration::from_secs(5), "never happened");
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    #[test]
    fn a_job_runs_when_it_joins_and_on_each_change_of_its_domain() {
        let dir = std::env::temp_dir().join(format!("crom-discoverer-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let job =
            Arc::new(Counting { runs: AtomicUsize::new(0), slots: AtomicUsize::new(0), readers: AtomicUsize::new(0) });
        let dynamic: Arc<dyn Job> = job.clone();
        let domain = join(&dir, &dynamic).unwrap();
        assert!(running());
        until(|| job.runs.load(SeqCst) >= 1);
        domain.epoch().bump();
        until(|| job.slots.load(SeqCst) >= 1);
        domain.epoch().bump_readers();
        until(|| job.readers.load(SeqCst) >= 1);
        until(|| domain.caught_up(domain.epoch().value()));
        drop((dynamic, job));
        let _ = std::fs::remove_dir_all(&dir);
    }

    // A domain whose last job went is in no round again: settling it waits for nothing (it
    // waited its whole bound, a second at every drop of a component).
    #[test]
    fn settling_a_domain_whose_last_job_went_is_done_at_once() {
        let dir = std::env::temp_dir().join(format!("crom-discoverer-settle-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let job =
            Arc::new(Counting { runs: AtomicUsize::new(0), slots: AtomicUsize::new(0), readers: AtomicUsize::new(0) });
        let dynamic: Arc<dyn Job> = job.clone();
        let domain = join(&dir, &dynamic).unwrap();
        until(|| job.runs.load(SeqCst) >= 1 && domain.caught_up(domain.epoch().value()));
        assert!(settle(&dir, Duration::from_secs(5)), "caught up");
        drop((dynamic, job));
        // It changes after its last job went, as when the last port of a component closes.
        domain.epoch().bump();
        domain.epoch().bump_readers();
        assert!(settle(&dir, Duration::from_secs(5)), "nothing left to wait for");
        let _ = std::fs::remove_dir_all(&dir);
    }

    // With a job alive it still waits for its round, which comes at once and does what changed.
    #[test]
    fn settling_a_domain_with_a_job_alive_waits_for_its_round() {
        let dir = std::env::temp_dir().join(format!("crom-discoverer-alive-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let job =
            Arc::new(Counting { runs: AtomicUsize::new(0), slots: AtomicUsize::new(0), readers: AtomicUsize::new(0) });
        let dynamic: Arc<dyn Job> = job.clone();
        let domain = join(&dir, &dynamic).unwrap();
        until(|| job.runs.load(SeqCst) >= 1 && domain.caught_up(domain.epoch().value()));
        let before = job.slots.load(SeqCst);
        domain.epoch().bump();
        assert!(settle(&dir, Duration::from_secs(5)), "caught up");
        assert!(domain.caught_up(domain.epoch().value()) && job.slots.load(SeqCst) > before);
        drop((dynamic, job));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
