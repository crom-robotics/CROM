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

//! A step that does not end (D-104). Its deadline is looked at when it ends: one that never
//! does would say nothing, ever. One thread per process looks at the steps in progress and
//! says the one that takes far longer than it may; declared so, it ends the process, the only
//! thing that brings a stuck thread back (systemd starts it again). A thread that is stuck
//! cannot be undone from outside, and no transition of the life cycle can be made while a
//! step is in progress: deactivating is not possible.
//!
//! The thread is born with the first component of the process, not with its first cycle: a
//! thread inherits the real time, the processor and the filters of whoever makes it, and a
//! cycle may run on a real-time thread. It frees itself of the first two at once. It never
//! sleeps a fixed time (D-168): it waits on a condition until the next step is due, computed
//! on the monotonic clock, and a new set of cycles wakes it at once (the generation of the
//! register); with nothing to look at it waits without waking. A step entering is one store
//! and wakes nobody, so while a set of cycles is outside a step it is looked at again after
//! its threshold (never more often than every [`LEAST_LOOK`]).

use crate::log::Level;
use crom_shm::{Stop, Worker};
use std::sync::atomic::{fence, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, OnceLock, Weak};
use std::time::Duration;

/// What a step that does not end makes the process do ([`crate::Schedule::on_stuck`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stuck {
    /// Say it, once, and leave the cause in its page of status (`crom ps`).
    Warn,
    /// Say it and end the process with [`STUCK_EXIT`]: under `crom deploy`, systemd starts it
    /// again.
    Exit,
}

/// The code a process ends with when a step of it was stuck and said `Stuck::Exit`.
pub const STUCK_EXIT: i32 = 70;

/// The least time between two looks at a set of cycles outside a step.
pub(crate) const LEAST_LOOK: Duration = Duration::from_millis(50);

// The bit of `started` that says the step in progress was said stuck.
const SAID: u64 = 1 << 63;

/// One set of cycles the thread looks at: when its step started (monotonic ns, 0 outside a
/// step; with `SAID` once it was said stuck), how long it may take, and what to do. The
/// value of `started` is the generation of the step: no two steps of a set share it.
#[derive(Debug)]
pub(crate) struct Watched {
    started: AtomicU64,
    after: Duration,
    deadline: Duration,
    stuck: Stuck,
    label: String,
    status: Option<Arc<crom_shm::StatusWriter>>,
    teller: crate::report::Teller,
}

impl Watched {
    /// A step starts: one store, no system call.
    pub(crate) fn enter(&self) {
        self.started.store(crom_shm::monotonic_now_ns().clamp(1, SAID - 1), Ordering::Release);
    }

    /// The step ended; if it was said stuck, that is said too, with how long it took, and
    /// it answers true: its page changed (the cycle tells the daemon).
    pub(crate) fn leave(&self) -> bool {
        let started = self.started.swap(0, Ordering::AcqRel);
        if started & SAID != 0 {
            // Pairs with the fence of `publish` (see there).
            fence(Ordering::SeqCst);
            let took = Duration::from_nanos(crom_shm::monotonic_now_ns().saturating_sub(started & !SAID));
            say(&self.teller, Level::Warn, &self.label, &format!("its step ended after all, after {}", text(took)));
            if let Some(status) = &self.status {
                status.set_stuck(None);
                status.set_cause("");
            }
            return true;
        }
        false
    }

    // Whether its step has been in progress for longer than it may, at `now`, and was not
    // said yet: then it is marked said, for that very step (D-118), and its generation is
    // given with how long it took. A step that ended (or another that started) since it was
    // looked at is not touched: the mark is set only on the value that was looked at.
    fn overdue(&self, now: u64) -> Option<(u64, Duration)> {
        let started = self.started.load(Ordering::Acquire);
        if started == 0 || started & SAID != 0 {
            return None;
        }
        let took = Duration::from_nanos(now.saturating_sub(started));
        if took <= self.after {
            return None;
        }
        self.started.compare_exchange(started, started | SAID, Ordering::AcqRel, Ordering::Acquire).ok()?;
        Some((started, took))
    }

    // When (monotonic ns) it is to be looked at next, seen at `now`: when its step in
    // progress is due, or, outside a step (or with its step already said), after its threshold.
    fn next_look(&self, now: u64) -> u64 {
        let started = self.started.load(Ordering::Acquire);
        if started != 0 && started & SAID == 0 {
            return started.saturating_add(crom_shm::ns_of(self.after)).saturating_add(1);
        }
        now.saturating_add(crom_shm::ns_of(self.after.max(LEAST_LOOK)))
    }

    // Says the step of generation `started` stuck in its page, and checks after writing it
    // that the step is still that one: one that ended meanwhile is undone (its end may have
    // cleared the page before this wrote it). Whether it is still stuck. `written` runs
    // between the writing and the check (a test forces the race there). The check and the
    // swap of `leave` are a store-buffering pair: a SeqCst fence on each side orders them, so
    // this sees the end or the end clears after this wrote (loom: `verify/tests/loom_watch.rs`).
    fn publish(&self, started: u64, took: Duration, written: impl FnOnce()) -> bool {
        let still = || {
            fence(Ordering::SeqCst);
            self.started.load(Ordering::Acquire) == started | SAID
        };
        let Some(status) = &self.status else {
            written();
            return still();
        };
        status.set_stuck(Some(took));
        status.set_cause(&format!("stuck in its step for {}", text(took)));
        written();
        let stuck = still();
        if !stuck {
            status.set_stuck(None);
            status.set_cause("");
        }
        // The daemon (restarts, modes) is told at once: this thread is in no step.
        let base = status.path().parent().and_then(std::path::Path::parent);
        if let Some(bell) = base.and_then(|base| crate::directory::Directory::of(base).ok()) {
            bell.epoch().ring_daemon();
        }
        stuck
    }
}

fn text(d: Duration) -> String {
    crate::describe::duration_text(Duration::from_millis(u64::try_from(d.as_millis()).unwrap_or(u64::MAX)))
}

fn say(teller: &crate::report::Teller, level: Level, label: &str, what: &str) {
    teller.tell(crate::blackbox::Kind::Stuck, level, label, crate::io::now_ns(), what);
}

#[derive(Default)]
struct Registry {
    watched: Vec<Weak<Watched>>,
    // Changes with every set of cycles registered: the thread looks again at once.
    generation: u64,
    // The thread that looks, once it was started.
    worker: Option<Worker>,
}

// The registry, and what wakes the thread when there is something new to look at.
fn shared() -> &'static (Mutex<Registry>, Condvar) {
    static SHARED: OnceLock<(Mutex<Registry>, Condvar)> = OnceLock::new();
    SHARED.get_or_init(Default::default)
}

// A list of weak references and a counter: no update of it can be seen half done.
fn registry() -> std::sync::MutexGuard<'static, Registry> {
    shared().0.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

/// Starts the thread that looks, once per process: from the making of a component, before
/// its cycles, so that it is not made by a thread that runs them. An error if it cannot be
/// made or does not say it is ready within its bound (D-168): never a process unwatched in
/// silence.
pub(crate) fn start() -> Result<(), crate::Error> {
    let mut r = registry();
    if r.worker.is_none() {
        let worker = Worker::start("crom-watch", Worker::READY_WITHIN, ready, |stop, ()| look(stop))
            .map_err(|why| crate::Error::Io(std::io::Error::other(format!("the watch of stuck steps: {why}"))))?;
        r.worker = Some(worker);
    }
    Ok(())
}

// Not with the real time or on the processor of the thread that made it: said if it cannot.
fn ready(_: &Stop) -> Result<(), String> {
    if let Err(e) = crom_shm::rt::ordinary() {
        say(
            &crate::report::Teller::default(),
            Level::Warn,
            "crom-watch",
            &format!("runs as the thread that made it: {e}"),
        );
    }
    Ok(())
}

/// How long a step may take before it is said stuck: what was declared, or ten times its
/// deadline and at least a second.
pub(crate) fn threshold(declared: Option<Duration>, deadline: Duration) -> Duration {
    declared.unwrap_or_else(|| deadline.saturating_mul(10).max(Duration::from_secs(1)))
}

/// Watches the steps of the cycles called `label`; the thread that looks is started if it
/// was not (a cycle made without a component), and an error if it cannot be.
pub(crate) fn watch(
    label: &str,
    after: Duration,
    deadline: Duration,
    stuck: Stuck,
    status: Option<Arc<crom_shm::StatusWriter>>,
    teller: crate::report::Teller,
) -> Result<Arc<Watched>, crate::Error> {
    start()?;
    let watched = Arc::new(Watched {
        started: AtomicU64::new(0),
        after,
        deadline,
        stuck,
        label: label.to_string(),
        status,
        teller,
    });
    let mut r = registry();
    r.watched.retain(|w| w.strong_count() > 0);
    r.watched.push(Arc::downgrade(&watched));
    r.generation = r.generation.wrapping_add(1);
    shared().1.notify_one();
    Ok(watched)
}

// The thread that looks: at each set of cycles when it is due, and nothing else.
fn look(stop: &Stop) {
    let (_, moved) = shared();
    let mut r = registry();
    while !stop.stopped() {
        r.watched.retain(|w| w.strong_count() > 0);
        let alive: Vec<Arc<Watched>> = r.watched.iter().filter_map(Weak::upgrade).collect();
        let generation = r.generation;
        drop(r);
        let now = crom_shm::monotonic_now_ns();
        let mut next: Option<u64> = None;
        for w in &alive {
            if let Some((started, took)) = w.overdue(now) {
                act(w, started, took);
            }
            let at = w.next_look(now);
            next = Some(next.map_or(at, |n| n.min(at)));
        }
        drop(alive);
        r = registry();
        // Until the first one is due, or a new set of cycles comes.
        let unchanged = |r: &mut Registry| r.generation == generation;
        r = match next {
            None => moved.wait_while(r, unchanged).unwrap_or_else(std::sync::PoisonError::into_inner),
            Some(at) => {
                let left = Duration::from_nanos(at.saturating_sub(crom_shm::monotonic_now_ns()));
                moved.wait_timeout_while(r, left, unchanged).unwrap_or_else(std::sync::PoisonError::into_inner).0
            }
        };
    }
}

// A step found stuck: said in its page, then in words, and the process ends if declared so;
// nothing of it if the step ended while it was being said.
fn act(w: &Watched, started: u64, took: Duration) {
    if !w.publish(started, took, || {}) {
        return;
    }
    let what =
        format!("stuck in its step for {} (deadline {}, said after {})", text(took), text(w.deadline), text(w.after));
    match w.stuck {
        Stuck::Warn => say(&w.teller, Level::Error, &w.label, &what),
        Stuck::Exit => {
            say(&w.teller, Level::Fatal, &w.label, &format!("{what}: the process ends ({STUCK_EXIT})"));
            // What was said reaches the console first, a bounded while (D-186).
            crate::console::flush();
            // At once: exit code (of the program, of a host such as Node) may wait for the
            // very thread that is stuck, and the process would never end.
            crom_shm::shutdown::exit_now(STUCK_EXIT);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn watched(status: Option<Arc<crom_shm::StatusWriter>>) -> Watched {
        Watched {
            started: AtomicU64::new(0),
            after: Duration::from_millis(1),
            deadline: Duration::from_millis(1),
            stuck: Stuck::Warn,
            label: "/w".into(),
            status,
            teller: crate::report::Teller::default(),
        }
    }

    // A step over its time is said once; one that ended is never said, however late the
    // look (D-118: the mark goes on the very step that was looked at).
    // Verifies SR-28.
    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn a_stuck_step_is_said_once_and_an_ended_one_never() {
        let dir = std::env::temp_dir().join(format!("crom-watch-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let status = Arc::new(crom_shm::StatusWriter::create(&dir, "/w").unwrap());
        let w = watched(Some(status.clone()));
        let later = |by: u64| crom_shm::monotonic_now_ns() + by;
        assert_eq!(w.overdue(later(1_000_000_000)), None, "outside a step");
        w.enter();
        assert_eq!(w.overdue(crom_shm::monotonic_now_ns()), None, "not yet");
        let (_, took) = w.overdue(later(10_000_000)).expect("over its time");
        assert!(took >= Duration::from_millis(10));
        assert_eq!(w.overdue(later(20_000_000)), None, "said once");
        status.set_stuck(Some(took));
        let read = |s: &crom_shm::StatusWriter| crom_shm::read_status(s.path()).unwrap().unwrap().stuck;
        assert!(read(&status).is_some());
        // It ends: the page says it is not stuck any more.
        assert!(w.leave(), "it was said stuck");
        assert_eq!(read(&status), None);
        // A step that ended before the look is not touched.
        w.enter();
        assert!(!w.leave(), "nothing to say");
        assert_eq!(w.overdue(later(1_000_000_000)), None);
        assert_eq!(w.started.load(Ordering::Acquire), 0);
        drop(status);
        let _ = std::fs::remove_dir_all(&dir);
    }

    // The audit's probe C (I03): a set of cycles with a short threshold registered while the
    // thread waits on a long one wakes it; its step is said stuck, not looked at only after
    // the long wait.
    #[test]
    #[cfg_attr(miri, ignore = "asks the scheduler, which Miri does not emulate")]
    fn a_short_step_registered_after_a_long_one_is_said() {
        let ms = Duration::from_millis;
        let add = |n| watch("probe-c", ms(n), ms(5), Stuck::Warn, None, Default::default()).unwrap();
        let slow = add(4000);
        std::thread::sleep(ms(120));
        let fast = add(20);
        fast.enter();
        std::thread::sleep(ms(200));
        assert!(fast.leave(), "a 20 ms step 200 ms in progress was said stuck");
        drop(slow);
    }

    // The race of the audit (I03): the step ends while the watch writes it stuck in its page.
    // The end cleared the page before the watch wrote it: the watch finds the step gone after
    // writing, and undoes it; the page never stays stuck.
    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn a_step_that_ends_while_it_is_said_stuck_leaves_the_page_clean() {
        let dir = std::env::temp_dir().join(format!("crom-watch-race-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let status = Arc::new(crom_shm::StatusWriter::create(&dir, "/w").unwrap());
        let read = |s: &crom_shm::StatusWriter| crom_shm::read_status(s.path()).unwrap().unwrap();
        let w = watched(Some(status.clone()));
        w.enter();
        let (started, took) = w.overdue(crom_shm::monotonic_now_ns() + 10_000_000).unwrap();
        // It ends between the writing and the check: its end clears a page not written yet.
        let mut ended = false;
        let stuck = w.publish(started, took, || ended = w.leave());
        assert!(ended && !stuck, "the end was said, and the watch saw the step gone");
        assert_eq!(read(&status).stuck, None, "the page is not left stuck");
        assert_eq!(read(&status).cause, "");
        // Another step that started in between is not this one either: undone too.
        w.enter();
        let (started, took) = w.overdue(crom_shm::monotonic_now_ns() + 10_000_000).unwrap();
        assert!(!w.publish(started, took, || {
            w.leave();
            w.enter();
        }));
        assert_eq!(read(&status).stuck, None);
        // Still in progress after the writing: it stays said.
        w.leave();
        w.enter();
        let (started, took) = w.overdue(crom_shm::monotonic_now_ns() + 10_000_000).unwrap();
        assert!(w.publish(started, took, || {}));
        assert!(read(&status).stuck.is_some());
        assert!(w.leave());
        assert_eq!(read(&status).stuck, None);
        drop(status);
        let _ = std::fs::remove_dir_all(&dir);
    }

    // When a set of cycles is looked at next: when its step is due, or after its threshold
    // outside a step (never more often than LEAST_LOOK).
    #[test]
    fn the_next_look_is_when_the_step_is_due() {
        let mut w = watched(None);
        w.after = Duration::from_secs(2);
        let now = crom_shm::monotonic_now_ns();
        assert_eq!(w.next_look(now), now + 2_000_000_000, "outside a step: after its threshold");
        w.enter();
        let started = w.started.load(Ordering::Acquire);
        assert_eq!(w.next_look(now), started + 2_000_000_001, "in a step: when it is due");
        w.after = Duration::from_millis(1);
        w.leave();
        assert_eq!(w.next_look(now), now + crom_shm::ns_of(LEAST_LOOK), "never more often");
    }
}
