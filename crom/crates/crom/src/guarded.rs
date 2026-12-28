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

//! Large state shared by activities, without priority inversion (D-98).
//!
//! [`crate::Shared`] copies its whole value on every publication: right for a value of a
//! few kilobytes, too much for a costmap of 2000x2000 that one activity paints a few cells
//! of and another one reads. A `Guarded<T>` keeps the value in one place, behind a lock with
//! priority inheritance: while an activity of real time waits for it, the one that holds it
//! runs at its priority. The value is only reached inside [`Guarded::with`], which gives the
//! lock back when it returns (also on a panic); the activities that use it are declared when
//! it is made, `with` inside `with` is refused (no deadlock by construction), and how long
//! each waited and held it is measured.
//!
//! Rules of thumb: [`crate::Shared`] for the latest value of a small or medium state,
//! [`crate::Mailbox`] for notices, `Guarded` only for large state changed in parts. Inside
//! `with`, copy or write what is needed and nothing more: the expensive work goes outside.

use crate::activity::{self, Owner};
use crate::error::Error;
use crom_shm::PiLock;
use std::cell::{Cell, RefCell};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError, RwLock};
use std::time::{Duration, Instant};

thread_local! {
    // Whether this thread is inside a `with` now: another one inside is refused.
    static INSIDE: Cell<bool> = const { Cell::new(false) };
    // What the guarded states did to this thread, for the cycle it runs.
    static HERE: RefCell<Here> = const {
        RefCell::new(Here { waits: 0, max_wait_ns: 0, max_hold_ns: 0, step: None, over: None })
    };
}

// What the guarded states did to one thread: its status page, its trace and its warnings.
struct Here {
    waits: u64,
    max_wait_ns: u64,
    max_hold_ns: u64,
    // The longest wait since the cycle last asked.
    step: Option<Wait>,
    // The holds past their declared most since the cycle last asked: how many, and the
    // longest of them (D-139).
    over: Option<Over>,
}

/// Holds of guarded states longer than declared ([`Guarded::max_hold`]): how many, and the
/// one most over its limit.
#[derive(Debug, Clone)]
pub(crate) struct Over {
    pub(crate) count: u64,
    pub(crate) name: Arc<str>,
    pub(crate) held: Duration,
    pub(crate) limit: Duration,
}

impl Over {
    // The two as one: how many in all, and the worse of them (the longest past its most).
    // Nothing allocated: the name is shared.
    pub(crate) fn merged(self, newer: Over) -> Over {
        let count = self.count.saturating_add(newer.count);
        let worse = newer.held.saturating_sub(newer.limit) > self.held.saturating_sub(self.limit);
        let mut kept = if worse { newer } else { self };
        kept.count = count;
        kept
    }
}

/// One wait for a guarded state: what the cycle that waited says of it.
#[derive(Debug, Clone)]
pub(crate) struct Wait {
    /// Its name in the trace: `wait:<name>`.
    pub(crate) span: Arc<str>,
    pub(crate) name: Arc<str>,
    /// The activity that held it, when it was one of its users.
    pub(crate) holder: Option<Arc<Owner>>,
    /// From and to, on the monotonic clock.
    pub(crate) start_ns: u64,
    pub(crate) end_ns: u64,
}

/// Times this thread waited, its longest wait and its longest hold, in nanoseconds.
pub(crate) fn measures() -> (u64, u64, u64) {
    HERE.with(|h| {
        let h = h.borrow();
        (h.waits, h.max_wait_ns, h.max_hold_ns)
    })
}

/// The holds of this thread past their declared most since it was last asked.
pub(crate) fn take_over() -> Option<Over> {
    HERE.with(|h| h.borrow_mut().over.take())
}

/// The longest wait of this thread since it was last asked; none if it never waited.
pub(crate) fn take_wait() -> Option<Wait> {
    HERE.with(|h| h.borrow_mut().step.take())
}

/// What a [`Guarded`] measured since it was made.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct GuardedStats {
    /// How many times it was used.
    pub uses: u64,
    /// How many of them found it held by another and waited.
    pub waits: u64,
    /// The longest wait.
    pub max_wait: Duration,
    /// The longest it was held.
    pub max_hold: Duration,
    /// How many times it was held longer than [`Guarded::max_hold`] declared.
    pub hold_overruns: u64,
}

#[derive(Debug, Default)]
struct Measures {
    uses: AtomicU64,
    waits: AtomicU64,
    max_wait_ns: AtomicU64,
    max_hold_ns: AtomicU64,
    hold_overruns: AtomicU64,
}

#[derive(Debug)]
struct Inner<T> {
    name: Arc<str>,
    span: Arc<str>,
    lock: PiLock,
    // The activity inside now (its number), 0 for none or for a thread of no activity.
    holder: AtomicU64,
    // Never contended: the lock with priority inheritance is taken first. It only gives
    // the value to whoever holds that lock, in safe Rust.
    value: Mutex<T>,
    // Written only while none of them runs (share): read without waiting. Of a state of a
    // family, the users of its family (D-150).
    users: Users,
    measures: Measures,
    // The most it may be held, declared (0: not declared): what `crom check` counts on.
    limit_ns: AtomicU64,
    // The most each holder holds it, declared by its name (D-139), over `limit_ns`; zero: that
    // holder never holds it. Written only while none of its users runs.
    holds: RwLock<Vec<(Arc<str>, u64)>>,
    // A `with` that did not finish left the value half updated: refused until recovered.
    poisoned: AtomicBool,
}

// Who may use a state.
type Users = Arc<RwLock<Vec<Arc<Owner>>>>;

// Every guarded state of the process, for families (D-150): a state of a family is used by the
// users of its family, whenever either is made or shared.
static STATES: Mutex<Vec<Known>> = Mutex::new(Vec::new());

// A state the process made: its name and who may use it, while it lives.
type Known = (Arc<str>, std::sync::Weak<RwLock<Vec<Arc<Owner>>>>);

fn is_family(name: &str) -> bool {
    name.ends_with('*')
}

// The users of the live families `name` is of (all of them, once each); `None` if of none.
fn family_users(states: &[Known], name: &str) -> Option<Vec<Arc<Owner>>> {
    let mut found: Option<Vec<Arc<Owner>>> = None;
    for (_, users) in states.iter().filter(|(f, _)| **f != *name && crate::describe::in_family(name, f)) {
        let Some(users) = users.upgrade() else { continue };
        let all = found.get_or_insert_with(Vec::new);
        for user in users.read().unwrap_or_else(PoisonError::into_inner).iter() {
            if !all.iter().any(|u| Arc::ptr_eq(u, user)) {
                all.push(user.clone());
            }
        }
    }
    found
}

/// Large state shared by the activities declared when it is made, reached only inside
/// [`Guarded::with`], behind a lock with priority inheritance. Clones are the same state.
#[derive(Debug)]
pub struct Guarded<T> {
    inner: Arc<Inner<T>>,
}

impl<T> Clone for Guarded<T> {
    fn clone(&self) -> Self {
        Guarded { inner: self.inner.clone() }
    }
}

// When a hold began. In a real-time step, on the monotonic clock: no system call there, and
// its thread is preempted only by threads of more priority, whose interference the analysis
// counts apart (Linux has no processor clock of a thread without a system call). Elsewhere,
// on the processor clock of its thread: a holder preempted by the real-time ones holds for
// what it ran, not for what passed meanwhile.
enum Since {
    Wall(Instant),
    Ran(Duration),
}

impl Since {
    fn now() -> Since {
        if crate::run::in_realtime_step() {
            Since::Wall(Instant::now())
        } else {
            Since::Ran(crom_shm::rt::thread_cpu_now())
        }
    }

    fn held(&self) -> Duration {
        match self {
            Since::Wall(at) => at.elapsed(),
            Since::Ran(at) => crom_shm::rt::thread_cpu_now().saturating_sub(*at),
        }
    }
}

// Gives the lock back when `with` ends, however it ends, and measures how long it was held.
struct Holding<'a> {
    lock: &'a PiLock,
    holder: &'a AtomicU64,
    since: Since,
    measures: &'a Measures,
    // The most this holder may hold it, if declared.
    limit_ns: Option<u64>,
    name: &'a Arc<str>,
}

impl Drop for Holding<'_> {
    fn drop(&mut self) {
        let held = crom_shm::ns_of(self.since.held());
        self.measures.max_hold_ns.fetch_max(held, Ordering::Relaxed);
        let over = self.limit_ns.is_some_and(|limit| held > limit);
        if over {
            self.measures.hold_overruns.fetch_add(1, Ordering::Relaxed);
        }
        HERE.with(|h| {
            let mut h = h.borrow_mut();
            h.max_hold_ns = h.max_hold_ns.max(held);
            if over {
                // Counted, and said by the cycle once its step ends: nothing allocated here
                // but the name, shared.
                let limit = Duration::from_nanos(self.limit_ns.unwrap_or_default());
                let held = Duration::from_nanos(held);
                let this = Over { count: 1, name: self.name.clone(), held, limit };
                h.over = Some(match h.over.take() {
                    None => this,
                    Some(before) => before.merged(this),
                });
            }
        });
        self.holder.store(0, Ordering::Relaxed);
        INSIDE.with(|inside| inside.set(false));
        // Only its holder gives it back, which this thread is: it cannot fail.
        let _ = self.lock.unlock();
    }
}

// Poisons the state when dropped: forgotten once the code that holds it returns, so only a
// panic inside it drops it.
struct Unfinished<'a>(&'a AtomicBool, &'a Arc<str>);

impl Drop for Unfinished<'_> {
    fn drop(&mut self) {
        poison(self.0, self.1);
    }
}

fn poison(poisoned: &AtomicBool, name: &str) {
    if !poisoned.swap(true, Ordering::AcqRel) {
        say(name, crate::log::Level::Error, "poisoned: its code did not finish, it may be half updated");
    }
}

// Said in the log of the process (a guarded state belongs to no domain).
fn say(name: &str, level: crate::log::Level, what: &str) {
    let who = format!("guarded:{name}");
    crate::report::Teller::default().tell(crate::blackbox::Kind::Log, level, &who, crate::io::now_ns(), what);
}

impl<T> Guarded<T> {
    /// Makes it: its name (what errors and measures say), its value (all its memory taken
    /// now: nothing is reserved inside `with`), and who uses it: the activities given, as
    /// [`crate::Activity::owner`] or [`crate::Chain::owner`] say them. Before they run, and
    /// after, any thread may use it (to prepare the state, to read what is left).
    ///
    /// A name that ends with `*` stands for a family (D-150): this state and every other of
    /// its process whose name starts the same (`nav_state*`: `nav_state_pose`, `nav_state_map`),
    /// however many are made while it runs. The description says the family once, and
    /// `crom check` counts what waiting for any of them may take, with the most declared for
    /// the family ([`Guarded::max_hold`]). One of a family is used by the users of its family,
    /// whenever either is made or shared: it is made with no users of its own.
    pub fn new(name: &str, value: T, users: &[&Arc<Owner>]) -> Result<Self, Error> {
        crate::describe::guarded_name(name).map_err(Error::Argument)?;
        let mut states = STATES.lock().unwrap_or_else(PoisonError::into_inner);
        states.retain(|(_, users)| users.strong_count() > 0);
        // One of a family is used by the users of its family, never by others of its own.
        let users: Vec<Arc<Owner>> = match family_users(&states, name).filter(|_| !is_family(name)) {
            Some(_) if !users.is_empty() => {
                return Err(Error::Argument(format!(
                    "'{name}' is of a family of guarded states: its users are those of its family"
                )))
            }
            Some(of_family) => of_family,
            None => users.iter().map(|u| (*u).clone()).collect(),
        };
        described(name, users.iter());
        let users: Users = Arc::new(RwLock::new(users));
        states.push((Arc::from(name), Arc::downgrade(&users)));
        drop(states);
        Ok(Guarded {
            inner: Arc::new(Inner {
                name: Arc::from(name),
                span: Arc::from(format!("wait:{name}")),
                lock: PiLock::new(),
                holder: AtomicU64::new(0),
                value: Mutex::new(value),
                users,
                measures: Measures::default(),
                limit_ns: AtomicU64::new(0),
                holds: RwLock::new(Vec::new()),
                poisoned: AtomicBool::new(false),
            }),
        })
    }

    /// Its name.
    pub fn name(&self) -> &str {
        &self.inner.name
    }

    /// Runs `f` with the state, holding it: no other activity reaches it meanwhile, and one
    /// of higher priority that waits for it raises this one to its priority until `f`
    /// returns. Returns what `f` returns. [`Error::Activity`] from an activity that was not
    /// declared, from any other thread while the declared ones run, or inside another
    /// `with` (of this or of another `Guarded`): nothing runs then. A state nobody was
    /// declared for is anybody's, at any time: the description of the program gives it to
    /// every one of its cycles, and `crom check` counts it for all of them.
    pub fn with<R>(&self, f: impl FnOnce(&mut T) -> R) -> Result<R, Error> {
        let inner = &*self.inner;
        if INSIDE.with(Cell::get) {
            return Err(Error::Activity {
                port: inner.name.to_string(),
                what: "used inside another with(): guarded states are never nested, so they never lock each other"
                    .into(),
            });
        }
        let here = activity::current();
        // Nobody declared: anybody, at any time. Somebody declared: they, and any other
        // thread while none of them runs.
        self.allowed(here)?;
        if !inner.lock.try_lock() {
            // Who holds it, as it was before waiting: what a late cycle says. Its thread is in
            // the lock from the instant it took it; its activity, a moment later.
            let holder_thread = inner.lock.holder();
            let holder_id = inner.holder.load(Ordering::Relaxed);
            let start_ns = crom_shm::monotonic_now_ns();
            inner.lock.lock().map_err(Error::Io)?;
            let end_ns = crom_shm::monotonic_now_ns();
            let waited = end_ns.saturating_sub(start_ns);
            inner.measures.waits.fetch_add(1, Ordering::Relaxed);
            inner.measures.max_wait_ns.fetch_max(waited, Ordering::Relaxed);
            HERE.with(|h| {
                let mut h = h.borrow_mut();
                h.waits += 1;
                h.max_wait_ns = h.max_wait_ns.max(waited);
                if h.step.as_ref().map_or(true, |w| w.end_ns - w.start_ns < waited) {
                    let users = inner.users.read().unwrap_or_else(PoisonError::into_inner);
                    let holder = users
                        .iter()
                        .find(|u| holder_thread != 0 && u.thread() == holder_thread)
                        .or_else(|| users.iter().find(|u| holder_id != 0 && u.id() == holder_id))
                        .cloned();
                    h.step =
                        Some(Wait { span: inner.span.clone(), name: inner.name.clone(), holder, start_ns, end_ns });
                }
            });
        }
        let holding = self.hold(here);
        if inner.poisoned.load(Ordering::Acquire) {
            drop(holding);
            return Err(Error::Poisoned { name: inner.name.to_string() });
        }
        inner.measures.uses.fetch_add(1, Ordering::Relaxed);
        // Poisoned unless `f` returns: a panic leaves the value as it was then (D-168).
        let unfinished = Unfinished(&inner.poisoned, &inner.name);
        let mut value = inner.value.lock().unwrap_or_else(PoisonError::into_inner);
        let out = f(&mut value);
        std::mem::forget(unfinished);
        Ok(out)
    }

    /// Brings back a state that a panic inside [`Guarded::with`] poisoned: `f` gets it as the
    /// panic left it, to check it or build it again, and from then on it is reached as
    /// before; `f` that does not finish poisons it again. Said in the log, whether it was
    /// poisoned or not. Any thread that may use it (as `with`), never inside another `with`.
    pub fn recover<R>(&self, f: impl FnOnce(&mut T) -> R) -> Result<R, Error> {
        let inner = &*self.inner;
        if INSIDE.with(Cell::get) {
            return Err(Error::Activity {
                port: inner.name.to_string(),
                what: "recovered inside a with(): guarded states are never nested".into(),
            });
        }
        let here = activity::current();
        self.allowed(here)?;
        inner.lock.lock().map_err(Error::Io)?;
        let _holding = self.hold(here);
        // Cleared before `f`: code of `f` that does not finish poisons it again.
        let was = inner.poisoned.swap(false, Ordering::AcqRel);
        let unfinished = Unfinished(&inner.poisoned, &inner.name);
        let mut value = inner.value.lock().unwrap_or_else(PoisonError::into_inner);
        let out = f(&mut value);
        std::mem::forget(unfinished);
        if inner.poisoned.load(Ordering::Acquire) {
            return Ok(out);
        }
        let text = if was {
            "recovered: code that did not finish had left it half updated"
        } else {
            "recovered (it was not poisoned)"
        };
        say(&inner.name, crate::log::Level::Warn, text);
        Ok(out)
    }

    /// Whether a panic inside [`Guarded::with`] poisoned it ([`Guarded::recover`] brings it
    /// back).
    pub fn poisoned(&self) -> bool {
        self.inner.poisoned.load(Ordering::Acquire)
    }

    /// Poisons it from inside a `with` whose code did not finish, for a binding whose code
    /// fails with an exception instead of a panic. Only from inside its own `with`.
    #[doc(hidden)]
    pub fn poison_inside(&self) -> Result<(), Error> {
        let inner = &*self.inner;
        if !INSIDE.with(Cell::get) || !inner.lock.held_here() {
            return Err(Error::Activity {
                port: inner.name.to_string(),
                what: "poisoned from outside its with()".into(),
            });
        }
        poison(&inner.poisoned, &inner.name);
        Ok(())
    }

    // Who may use it here, as `with` says: its users; the code of the transitions of a
    // component one of them is of (its transitions use what its cycles use, 8.9); any other
    // thread while no run has any of them (D-179).
    fn allowed(&self, here: u64) -> Result<(), Error> {
        let inner = &*self.inner;
        let users = inner.users.read().unwrap_or_else(PoisonError::into_inner);
        let allowed = users.is_empty()
            || if here != 0 {
                users.iter().any(|u| u.id() == here)
            } else {
                activity::in_transitions_of(|c| users.iter().any(|u| u.is_of(c)).then_some(())).is_some()
                    || !users.iter().any(|u| u.taken())
            };
        if allowed {
            return Ok(());
        }
        Err(Error::Activity {
            port: inner.name.to_string(),
            what: format!("it is shared by {} only, and they run: used from elsewhere", names(&users)),
        })
    }

    // The lock is taken: this thread is inside until what this returns drops.
    fn hold(&self, here: u64) -> Holding<'_> {
        let inner = &*self.inner;
        INSIDE.with(|inside| inside.set(true));
        inner.holder.store(here, Ordering::Relaxed);
        Holding {
            lock: &inner.lock,
            holder: &inner.holder,
            limit_ns: self.limit_here(here),
            measures: &inner.measures,
            name: &inner.name,
            since: Since::now(),
        }
    }

    // The most this thread may hold it: what its holder declared, or what the state did.
    // Names compared, nothing allocated. The lock of the holds is taken before that of the
    // users, as everywhere.
    fn limit_here(&self, here: u64) -> Option<u64> {
        let inner = &*self.inner;
        let of_state = Some(inner.limit_ns.load(Ordering::Relaxed)).filter(|l| *l != 0);
        let holds = inner.holds.read().unwrap_or_else(PoisonError::into_inner);
        if holds.is_empty() {
            return of_state;
        }
        let find = |key: &str| holds.iter().find(|(h, _)| **h == *key).map(|(_, l)| *l);
        let declared = if here != 0 {
            let users = inner.users.read().unwrap_or_else(PoisonError::into_inner);
            users.iter().find(|u| u.id() == here).and_then(|u| find(u.key()))
        } else {
            activity::in_transitions_of(find)
        };
        declared.or(of_state)
    }

    /// What it measured: how many times it was used, waited for, and the longest wait and
    /// hold.
    pub fn stats(&self) -> GuardedStats {
        let m = &self.inner.measures;
        GuardedStats {
            uses: m.uses.load(Ordering::Relaxed),
            waits: m.waits.load(Ordering::Relaxed),
            max_wait: Duration::from_nanos(m.max_wait_ns.load(Ordering::Relaxed)),
            max_hold: Duration::from_nanos(m.max_hold_ns.load(Ordering::Relaxed)),
            hold_overruns: m.hold_overruns.load(Ordering::Relaxed),
        }
    }

    /// Declares the most any `with` holds it: the blocking `crom check` counts on for the
    /// activities of more priority that share it (D-139). Watched: a hold longer than this
    /// is counted ([`GuardedStats::hold_overruns`]) and said by the cycle of the step. More
    /// than zero. Declare it before its users run.
    pub fn max_hold(&self, most: Duration) -> Result<(), Error> {
        let name = &self.inner.name;
        if most.is_zero() {
            return Err(Error::Argument(format!("{name}: the most it is held must be more than zero")));
        }
        let users = self.inner.users.read().unwrap_or_else(PoisonError::into_inner);
        if users.iter().any(|u| u.taken()) {
            return Err(Error::Activity {
                port: name.to_string(),
                what: format!("its most held declared while {} run", names(&users)),
            });
        }
        self.inner.limit_ns.store(crom_shm::ns_of(most).max(1), Ordering::Relaxed);
        if crate::describe::requested() {
            crate::describe::guarded_hold(name, most);
        }
        Ok(())
    }

    /// Declares the most `holder` holds it, over [`Guarded::max_hold`] for that holder: what
    /// `crom check` counts for it (each holder's own section, D-139), and watched as
    /// `max_hold` is. `holder` is named as `crom ps` and the system file name it: an activity
    /// (`/component:activity`), a chain by its name, or a component (`/component`) for its own
    /// thread, its cycle or the one that makes its transitions. Zero: it never holds it. Before
    /// its users run; a holder that is not one of its users is refused when they are known.
    pub fn max_hold_of(&self, holder: &str, most: Duration) -> Result<(), Error> {
        let name = &self.inner.name;
        holder_name(holder).map_err(|e| Error::Argument(format!("{name}: {e}")))?;
        let users = self.inner.users.read().unwrap_or_else(PoisonError::into_inner);
        if users.iter().any(|u| u.taken()) {
            return Err(Error::Activity {
                port: name.to_string(),
                what: format!("the most {holder} holds it declared while {} run", names(&users)),
            });
        }
        if !users.is_empty() {
            holders_known(name, &users, [holder])?;
        }
        drop(users);
        let mut holds = self.inner.holds.write().unwrap_or_else(PoisonError::into_inner);
        let ns = crom_shm::ns_of(most);
        match holds.iter_mut().find(|(h, _)| **h == *holder) {
            Some(found) => found.1 = ns,
            None => holds.push((Arc::from(holder), ns)),
        }
        if crate::describe::requested() {
            crate::describe::guarded_hold_of(name, holder, most);
        }
        Ok(())
    }

    /// The most `holder` holds it, if declared for it ([`Guarded::max_hold_of`]).
    pub fn declared_hold_of(&self, holder: &str) -> Option<Duration> {
        let holds = self.inner.holds.read().unwrap_or_else(PoisonError::into_inner);
        holds.iter().find(|(h, _)| **h == *holder).map(|(_, ns)| Duration::from_nanos(*ns))
    }

    /// The most it is held, if declared.
    pub fn declared_hold(&self) -> Option<Duration> {
        match self.inner.limit_ns.load(Ordering::Relaxed) {
            0 => None,
            ns => Some(Duration::from_nanos(ns)),
        }
    }

    /// The names of the activities that use it.
    pub fn users(&self) -> Vec<String> {
        self.inner.users.read().unwrap_or_else(PoisonError::into_inner).iter().map(|u| u.name().to_string()).collect()
    }

    /// Says again who uses it, for a binding that makes its activities when they run (C++,
    /// Ada): refused while one of those it has runs.
    #[doc(hidden)]
    pub fn share(&self, users: &[&Arc<Owner>]) -> Result<(), Error> {
        let name = &*self.inner.name;
        let mut states = STATES.lock().unwrap_or_else(PoisonError::into_inner);
        // One of a family keeps the users of its family: none of its own is said again.
        if !is_family(name) && family_users(&states, name).is_some() {
            if users.is_empty() {
                return Ok(());
            }
            return Err(Error::Argument(format!(
                "'{name}' is of a family of guarded states: its users are those of its family"
            )));
        }
        // The holders declared, taken first: never the lock of the holds inside that of the users.
        let declared: Vec<Arc<str>> =
            self.inner.holds.read().unwrap_or_else(PoisonError::into_inner).iter().map(|(h, _)| h.clone()).collect();
        {
            let mut now = self.inner.users.write().unwrap_or_else(PoisonError::into_inner);
            if now.iter().any(|u| u.taken()) {
                return Err(Error::Activity {
                    port: name.to_string(),
                    what: format!("shared again while {} run", names(&now)),
                });
            }
            let given: Vec<Arc<Owner>> = users.iter().map(|u| (*u).clone()).collect();
            if !given.is_empty() {
                holders_known(name, &given, declared.iter().map(|h| &**h))?;
            }
            *now = given;
        }
        described(name, users.iter().copied());
        // A family: each of it made before is used by its users from now on.
        if is_family(name) {
            states.retain(|(_, users)| users.strong_count() > 0);
            for (member, users) in states.iter().filter(|(m, _)| !is_family(m) && crate::describe::in_family(m, name)) {
                let (Some(users), Some(of_family)) = (users.upgrade(), family_users(&states, member)) else { continue };
                *users.write().unwrap_or_else(PoisonError::into_inner) = of_family;
            }
        }
        Ok(())
    }
}

/// A guarded state of a component, whatever its value, as a run sees it: shared at its start
/// among the activities and chains of the component (D-161).
pub(crate) trait Sharing: Send + Sync + std::fmt::Debug {
    fn share_among(&self, users: &[&Arc<Owner>]) -> Result<(), Error>;
    // Which state it is: clones of one are the same, whichever components use it.
    fn key(&self) -> usize;
    fn boxed(&self) -> Box<dyn Sharing>;
}

impl<T: Send + std::fmt::Debug + 'static> Sharing for Guarded<T> {
    fn share_among(&self, users: &[&Arc<Owner>]) -> Result<(), Error> {
        self.share(users)
    }

    fn key(&self) -> usize {
        Arc::as_ptr(&self.inner).cast::<()>() as usize
    }

    fn boxed(&self) -> Box<dyn Sharing> {
        Box::new(self.clone())
    }
}

// Who shares it, for the description of the program (`--crom-describe`), if it is asked.
fn described<'a>(name: &str, users: impl Iterator<Item = &'a Arc<Owner>>) {
    if crate::describe::requested() {
        crate::describe::guarded(name, users.map(|u| u.described().clone()).collect());
    }
}

// The names of its users, for errors.
fn names(users: &[Arc<Owner>]) -> String {
    if users.is_empty() {
        return "no activity".to_string();
    }
    users.iter().map(|u| u.name()).collect::<Vec<_>>().join(", ")
}

// Whether `holder` names a holder of a guarded state: an activity or a component
// (`/component:activity`, `/component`), or a chain (letters, digits and `_`).
fn holder_name(holder: &str) -> Result<(), String> {
    if crom_core::names::Activity::parse(holder).is_ok() || crom_core::names::validate_token(holder).is_ok() {
        return Ok(());
    }
    Err(format!("'{holder}' names no holder (an activity /component:activity, a component /component, or a chain)"))
}

// Every holder named is one of `users`, or a component one of them is of (its own thread).
fn holders_known<'a>(
    name: &str,
    users: &[Arc<Owner>],
    holders: impl IntoIterator<Item = &'a str>,
) -> Result<(), Error> {
    for holder in holders {
        if !users.iter().any(|u| u.key() == holder || u.is_of(holder)) {
            return Err(Error::Argument(format!(
                "{name}: the most {holder} holds it is declared, and {holder} is not one of its users ({})",
                names(users)
            )));
        }
    }
    Ok(())
}

/// What a late cycle says of its wait, written without allocating: "; it waited 1.8 ms for
/// 'costmap', held by map", or nothing.
pub(crate) struct WaitText<'a>(pub(crate) Option<&'a Wait>);

impl std::fmt::Display for WaitText<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let Some(w) = self.0 else { return Ok(()) };
        // In microseconds, as the rest of the warning.
        let waited = crom_core::units::DurationText(Duration::from_micros(w.end_ns.saturating_sub(w.start_ns) / 1000));
        write!(f, "; it waited {waited} for '{}'", w.name)?;
        match &w.holder {
            Some(holder) => write!(f, ", held by {}", holder.name()),
            None => Ok(()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::Over;
    use std::sync::Arc;
    use std::time::Duration;

    fn over(name: &str, count: u64, held_us: u64, limit_us: u64) -> Over {
        Over {
            count,
            name: Arc::from(name),
            held: Duration::from_micros(held_us),
            limit: Duration::from_micros(limit_us),
        }
    }

    #[test]
    fn of_two_holds_over_their_most_the_worse_is_kept_and_both_counted() {
        // The newer is further past its most: it is kept.
        let kept = over("a", 2, 300, 200).merged(over("b", 1, 900, 500));
        assert_eq!((&*kept.name, kept.count, kept.held), ("b", 3, Duration::from_micros(900)));
        // The newer is longer but less past its most: the older stays.
        let kept = over("a", 1, 700, 100).merged(over("b", 4, 1000, 900));
        assert_eq!((&*kept.name, kept.count), ("a", 5));
        // Equal: the older stays; counts never wrap.
        let kept = over("a", u64::MAX, 2, 1).merged(over("b", 1, 2, 1));
        assert_eq!((&*kept.name, kept.count), ("a", u64::MAX));
    }
}
