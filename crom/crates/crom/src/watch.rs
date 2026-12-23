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
//! does would say nothing, ever. One thread per process looks at the steps in progress, a
//! few times a second, and says the one that takes far longer than it may; declared so, it
//! ends the process, the only thing that brings a stuck thread back (systemd starts it
//! again). A thread that is stuck cannot be undone from outside, and no transition of the
//! life cycle can be made while a step is in progress: deactivating is not possible.
//!
//! The thread is born with the first component of the process, not with its first cycle: a
//! thread inherits the real time, the processor and the filters of whoever makes it, and a
//! cycle may run on a real-time thread. It frees itself of the first two at once, and with
//! nothing to look at it waits without waking.

use crate::log::Level;
use std::sync::atomic::{AtomicU64, Ordering};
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

// The fewest milliseconds between two looks of the thread.
const LEAST_LOOK: Duration = Duration::from_millis(50);

// The bit of `started` that says the step in progress was said stuck.
const SAID: u64 = 1 << 63;

/// One set of cycles the thread looks at: when its step started (monotonic ns, 0 outside a
/// step; with `SAID` once it was said stuck), how long it may take, and what to do.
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
    // said yet: then it is marked said, for that very step (D-118). A step that ended (or
    // another that started) since it was looked at is not touched: the mark is set only on
    // the value that was looked at.
    fn overdue(&self, now: u64) -> Option<Duration> {
        let started = self.started.load(Ordering::Acquire);
        if started == 0 || started & SAID != 0 {
            return None;
        }
        let took = Duration::from_nanos(now.saturating_sub(started));
        if took <= self.after {
            return None;
        }
        self.started.compare_exchange(started, started | SAID, Ordering::AcqRel, Ordering::Acquire).ok()?;
        Some(took)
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
    // The thread that looks, once it was started.
    looking: bool,
}

// The registry, and what wakes the thread when there is something new to look at.
fn shared() -> &'static (Mutex<Registry>, Condvar) {
    static SHARED: OnceLock<(Mutex<Registry>, Condvar)> = OnceLock::new();
    SHARED.get_or_init(Default::default)
}

fn registry() -> std::sync::MutexGuard<'static, Registry> {
    shared().0.lock().unwrap_or_else(|e| e.into_inner())
}

/// Starts the thread that looks, once per process: from the making of a component, before
/// its cycles, so that it is not made by a thread that runs them.
pub(crate) fn start() {
    let mut r = registry();
    if !r.looking {
        let started = std::thread::Builder::new().name("crom-watch".into()).spawn(look);
        r.looking = started.is_ok();
    }
}

/// How long a step may take before it is said stuck: what was declared, or ten times its
/// deadline and at least a second.
pub(crate) fn threshold(declared: Option<Duration>, deadline: Duration) -> Duration {
    declared.unwrap_or_else(|| deadline.saturating_mul(10).max(Duration::from_secs(1)))
}

/// Watches the steps of the cycles called `label`.
pub(crate) fn watch(
    label: &str,
    after: Duration,
    deadline: Duration,
    stuck: Stuck,
    status: Option<Arc<crom_shm::StatusWriter>>,
    teller: crate::report::Teller,
) -> Arc<Watched> {
    let watched = Arc::new(Watched {
        started: AtomicU64::new(0),
        after,
        deadline,
        stuck,
        label: label.to_string(),
        status,
        teller,
    });
    // Started with the component; here only if it could not be then.
    start();
    let mut r = registry();
    r.watched.retain(|w| w.strong_count() > 0);
    r.watched.push(Arc::downgrade(&watched));
    shared().1.notify_one();
    watched
}

// The thread that looks: a quarter of the shortest time a step may take between two looks
// (never less than LEAST_LOOK), and nothing else; with no cycles, it waits until one comes.
fn look() {
    // Not with the real time or on the processor of the thread that made it.
    if let Err(e) = crom_shm::rt::ordinary() {
        say(
            &crate::report::Teller::default(),
            Level::Warn,
            "crom-watch",
            &format!("runs as the thread that made it: {e}"),
        );
    }
    loop {
        let alive: Vec<Arc<Watched>> = {
            let mut r = registry();
            loop {
                r.watched.retain(|w| w.strong_count() > 0);
                if !r.watched.is_empty() {
                    break;
                }
                r = shared().1.wait(r).unwrap_or_else(|e| e.into_inner());
            }
            r.watched.iter().filter_map(Weak::upgrade).collect()
        };
        let shortest = alive.iter().map(|w| w.after).min().unwrap_or(Duration::from_secs(1));
        let now = crom_shm::monotonic_now_ns();
        for w in &alive {
            let Some(took) = w.overdue(now) else { continue };
            let what = format!(
                "stuck in its step for {} (deadline {}, said after {})",
                text(took),
                text(w.deadline),
                text(w.after)
            );
            if let Some(status) = &w.status {
                status.set_stuck(Some(took));
                status.set_cause(&format!("stuck in its step for {}", text(took)));
                // The daemon (restarts, modes) is told at once: this thread is in no step.
                let base = status.path().parent().and_then(std::path::Path::parent);
                if let Some(bell) = base.and_then(|base| crate::directory::Directory::of(base).ok()) {
                    bell.epoch().ring_daemon();
                }
            }
            match w.stuck {
                Stuck::Warn => say(&w.teller, Level::Error, &w.label, &what),
                Stuck::Exit => {
                    say(&w.teller, Level::Fatal, &w.label, &format!("{what}: the process ends ({STUCK_EXIT})"));
                    std::process::exit(STUCK_EXIT);
                }
            }
        }
        drop(alive);
        std::thread::sleep((shortest / 4).max(LEAST_LOOK));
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
        let took = w.overdue(later(10_000_000)).expect("over its time");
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
}
