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

//! A thread that works in the background, one way (D-118, D-168): named, never with the real
//! time of whoever made it, stopped and joined when dropped. Starting is a handshake: the
//! thread says it is ready, or why it is not, within a bound, and the one that starts it gets
//! that as the result. An end nobody asked for is kept, not lost, panic or not: whoever owns
//! it asks [`Worker::died`] and says it (and starts it again).

use crate::topic::Stop;
use std::sync::mpsc;
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

thread_local! {
    // This thread is one of CROM's (made here).
    static OF_CROM: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Whether the calling thread is one CROM made (a worker, or a thread of a run).
pub fn of_crom() -> bool {
    OF_CROM.with(std::cell::Cell::get)
}

/// A thread working in the background until it is dropped.
pub struct Worker {
    name: String,
    stop: Arc<Stop>,
    died: Arc<Mutex<Option<String>>>,
    thread: Option<JoinHandle<()>>,
}

impl std::fmt::Debug for Worker {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Worker").field("name", &self.name).field("died", &self.died()).finish()
    }
}

// The text of a panic.
fn panic_text(panic: &(dyn std::any::Any + Send)) -> String {
    panic
        .downcast_ref::<&str>()
        .map(|s| (*s).to_string())
        .or_else(|| panic.downcast_ref::<String>().cloned())
        .unwrap_or_else(|| "it panicked".to_string())
}

/// Runs `f` on a thread of its own, called `name`, under `SCHED_FIFO` with `priority`, and
/// waits for it: the threads `f` makes there inherit that scheduling, as Linux gives a new
/// thread that of its maker (D-193: cromd opens Zenoh so). Not allowed the priority, `f` runs
/// there all the same, ordinary, and the second value says why. The thread that calls is not
/// touched. A thread that cannot be made runs `f` here, ordinary, said the same way.
pub fn run_under_priority<R: Send>(
    name: &str,
    priority: i32,
    f: impl FnOnce() -> R + Send,
) -> (R, Result<(), std::io::Error>) {
    let mut f = Some(f);
    let ran = std::thread::scope(|scope| {
        let f = &mut f;
        std::thread::Builder::new()
            .name(name.to_string())
            .spawn_scoped(scope, move || {
                // Not with the processors of whoever called; the priority asked, or none.
                let _ = crate::rt::ordinary();
                let entered = crate::rt::Prioritized::enter(priority);
                f.take().map(|f| (f(), entered.map(drop)))
            })
            .ok()
            .map(std::thread::ScopedJoinHandle::join)
    });
    match ran {
        Some(Ok(Some(done))) => done,
        // The work panicked there: so it does here, as a scoped thread would.
        Some(Err(panic)) => std::panic::resume_unwind(panic),
        // Not made: here, ordinary.
        Some(Ok(None)) | None => {
            let error = std::io::Error::other(format!("cannot start thread {name}"));
            (f.take().map_or_else(|| unreachable_work(name), |f| f()), Err(error))
        }
    }
}

// The work was taken by a thread that did not run it: never, as the thread takes it to run it.
#[cold]
fn unreachable_work<R>(name: &str) -> R {
    std::panic::resume_unwind(Box::new(format!("{name}: its work was taken and not run")))
}

impl Worker {
    /// How long a worker started with [`Worker::spawn`] may take to be running.
    pub const READY_WITHIN: Duration = Duration::from_secs(5);

    /// Starts `body` in a thread called `name`; `body` gets the stop it is to look at (and to
    /// wait on: [`Stop::sleep`], `wait_many`). An error if the thread cannot be made or is
    /// not running within [`Worker::READY_WITHIN`]. Dropped before `body` begins, `body`
    /// never runs: a worker is not for work that is waited for (`std::thread::scope` is).
    pub fn spawn(name: &str, body: impl FnOnce(&Stop) + Send + 'static) -> std::io::Result<Worker> {
        Worker::start(name, Worker::READY_WITHIN, |_| Ok(()), move |stop, ()| body(stop)).map_err(std::io::Error::other)
    }

    /// Starts a thread called `name` that first makes itself ready with `ready` and then
    /// works with `body` on what `ready` made. Returns once `ready` answered: its error (or
    /// its panic) is the error of the start, and so is a thread that cannot be made or does
    /// not answer within `within` (it is stopped, and never runs `body`).
    pub fn start<S: 'static>(
        name: &str,
        within: Duration,
        ready: impl FnOnce(&Stop) -> Result<S, String> + Send + 'static,
        body: impl FnOnce(&Stop, S) + Send + 'static,
    ) -> Result<Worker, String> {
        let stop = Arc::new(Stop::new());
        let died = Arc::new(Mutex::new(None));
        let (its_stop, its_death) = (stop.clone(), died.clone());
        let (answer, answered) = mpsc::sync_channel::<Result<(), String>>(1);
        let thread = std::thread::Builder::new()
            .name(name.to_string())
            .spawn(move || {
                // Not with the real time, nor on the processor, of the thread that made it.
                let _ = crate::rt::ordinary();
                OF_CROM.with(|of| of.set(true));
                let made = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| ready(&its_stop)))
                    .unwrap_or_else(|panic| Err(panic_text(&*panic)));
                let state = match made {
                    Ok(state) => state,
                    Err(why) => {
                        let _ = answer.send(Err(why));
                        return;
                    }
                };
                // Late: whoever started it gave up and stopped it.
                if answer.send(Ok(())).is_err() || its_stop.stopped() {
                    return;
                }
                let why = match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| body(&its_stop, state))) {
                    Err(panic) => panic_text(&*panic),
                    Ok(()) if its_stop.stopped() => return,
                    Ok(()) => "it ended without being asked".to_string(),
                };
                *its_death.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = Some(why);
            })
            .map_err(|e| format!("cannot make the thread {name}: {e}"))?;
        match answered.recv_timeout(within) {
            Ok(Ok(())) => Ok(Worker { name: name.to_string(), stop, died, thread: Some(thread) }),
            Ok(Err(why)) => {
                let _ = thread.join();
                Err(why)
            }
            Err(mpsc::RecvTimeoutError::Disconnected) => {
                let _ = thread.join();
                Err(format!("the thread {name} ended before it was ready"))
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {
                // Never joined: it may be stuck where it got to. It does nothing more.
                stop.stop();
                drop(answered);
                Err(format!("the thread {name} was not ready within {} ms", within.as_millis()))
            }
        }
    }

    /// Starts `body` in a thread called `name` of `scope`, for the program's work that is
    /// waited for (joined, never stopped: a run of activities, a run through turns). It keeps
    /// the scheduling of whoever made it (the processors a deployment gave the process); a
    /// cycle sets the real time and the processor its contract declares (D-167). An error, not
    /// a panic, if the thread cannot be made.
    pub fn scoped<'scope, T: Send + 'scope>(
        scope: &'scope std::thread::Scope<'scope, '_>,
        name: &str,
        body: impl FnOnce() -> T + Send + 'scope,
    ) -> std::io::Result<std::thread::ScopedJoinHandle<'scope, T>> {
        // Out of the real-time scheduling or pinned processor of whoever makes it: a cycle
        // asks for its own (D-167); the process's processors are kept.
        std::thread::Builder::new().name(name.to_string()).spawn_scoped(scope, move || {
            let _ = crate::rt::ordinary();
            OF_CROM.with(|of| of.set(true));
            body()
        })
    }

    /// Starts `body` in a thread called `name` for work that is waited for and outlives the
    /// caller's frame (joined, never stopped: a run through turns started by code that must
    /// not wait, D-161), as [`Worker::scoped`] does otherwise. An error, not a panic, if the
    /// thread cannot be made; `body` is then dropped without running.
    pub fn joined<T: Send + 'static>(
        name: &str,
        body: impl FnOnce() -> T + Send + 'static,
    ) -> std::io::Result<JoinHandle<T>> {
        std::thread::Builder::new().name(name.to_string()).spawn(move || {
            let _ = crate::rt::ordinary();
            OF_CROM.with(|of| of.set(true));
            body()
        })
    }

    /// Its name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Why it ended without being asked: a panic, or its work that returned on its own.
    /// `None` while it works, and once it ended because it was stopped.
    #[must_use]
    pub fn died(&self) -> Option<String> {
        self.died.lock().unwrap_or_else(std::sync::PoisonError::into_inner).clone()
    }

    /// Whether its thread ended, however it ended.
    #[must_use]
    pub fn finished(&self) -> bool {
        self.thread.as_ref().map_or(true, JoinHandle::is_finished)
    }

    /// The stop it looks at: stopped, it is to end.
    #[must_use]
    pub fn stop_handle(&self) -> &Stop {
        &self.stop
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        self.stop.stop();
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

impl Stop {
    /// Sleeps `timeout`, or until it is stopped: whether it is.
    pub fn sleep(&self, timeout: Duration) -> bool {
        let deadline = std::time::Instant::now() + timeout;
        while !self.stopped() {
            let left = deadline.saturating_duration_since(std::time::Instant::now());
            if left.is_zero() {
                break;
            }
            if crate::futex::wait(self.futex_word(), 0, left).is_err() {
                std::thread::sleep(left.min(Duration::from_millis(10)));
            }
        }
        self.stopped()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU32, Ordering};

    #[test]
    #[cfg_attr(miri, ignore = "asks the scheduler, which Miri does not emulate")]
    fn a_worker_is_named_stopped_at_once_and_joined() {
        let turns = Arc::new(AtomicU32::new(0));
        let seen = turns.clone();
        let w = Worker::spawn("crom-test-worker", move |stop| {
            assert_eq!(std::thread::current().name(), Some("crom-test-worker"));
            while !stop.sleep(Duration::from_secs(60)) {
                seen.fetch_add(1, Ordering::SeqCst);
            }
        })
        .unwrap();
        assert_eq!(w.name(), "crom-test-worker");
        assert!(!w.finished() && w.died().is_none());
        let start = std::time::Instant::now();
        drop(w);
        assert!(start.elapsed() < Duration::from_secs(5), "stopped at once, not after its sleep");
        assert_eq!(turns.load(Ordering::SeqCst), 0);
    }

    // A scoped thread is named, borrows, always does its work and gives back what it made.
    #[test]
    #[cfg_attr(miri, ignore = "asks the scheduler, which Miri does not emulate")]
    fn a_scoped_thread_is_named_and_always_does_its_work() {
        let made = AtomicU32::new(0);
        for _ in 0..100 {
            let name = std::thread::scope(|scope| {
                let thread = Worker::scoped(scope, "crom-test-scoped", || {
                    made.fetch_add(1, Ordering::SeqCst);
                    std::thread::current().name().map(str::to_string)
                })
                .unwrap();
                thread.join().unwrap()
            });
            assert_eq!(name.as_deref(), Some("crom-test-scoped"));
        }
        assert_eq!(made.load(Ordering::SeqCst), 100);
    }

    // A panic in it is kept, said by died(), and does not reach whoever owns it.
    #[test]
    #[cfg_attr(miri, ignore = "asks the scheduler, which Miri does not emulate")]
    fn a_worker_that_panics_says_why() {
        let w = Worker::spawn("crom-test-panic", |_| panic!("the thread of the restarts broke")).unwrap();
        let deadline = std::time::Instant::now() + Duration::from_secs(5);
        while !w.finished() {
            assert!(std::time::Instant::now() < deadline);
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(w.died().as_deref(), Some("the thread of the restarts broke"));
        let formatted = Worker::spawn("crom-test-panic2", |_| panic!("{} of {}", 3, 4)).unwrap();
        while !formatted.finished() {
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(formatted.died().as_deref(), Some("3 of 4"));
        // One that ends without being asked failed too, panic or not (D-168).
        let unasked = Worker::spawn("crom-test-fine", |_| {}).unwrap();
        while !unasked.finished() {
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(unasked.died().as_deref(), Some("it ended without being asked"));
        // One that ends because it was stopped did not.
        let asked = Worker::spawn("crom-test-asked", |stop| while !stop.sleep(Duration::from_secs(60)) {}).unwrap();
        asked.stop_handle().stop();
        while !asked.finished() {
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(asked.died(), None);
    }

    // Starting is a handshake (D-168): what the thread could not make ready, or a panic
    // while it did, is the error of the start, and its work never runs.
    #[test]
    #[cfg_attr(miri, ignore = "asks the scheduler, which Miri does not emulate")]
    fn a_worker_that_cannot_be_ready_fails_its_start() {
        let ran = Arc::new(AtomicU32::new(0));
        let r = ran.clone();
        let failed = Worker::start(
            "crom-test-failed",
            Duration::from_secs(5),
            |_| Err::<(), _>("no table".to_string()),
            move |_, ()| {
                r.fetch_add(1, Ordering::SeqCst);
            },
        );
        assert_eq!(failed.unwrap_err(), "no table");
        let panicked = Worker::start(
            "crom-test-ready-panic",
            Duration::from_secs(5),
            |_| -> Result<(), String> { panic!("broke") },
            |_, ()| {},
        );
        assert_eq!(panicked.unwrap_err(), "broke");
        // What it made reaches its work.
        let (tx, rx) = std::sync::mpsc::channel();
        let made = Worker::start(
            "crom-test-ready",
            Duration::from_secs(5),
            |_| Ok(41),
            move |stop, n: i32| {
                let _ = tx.send(n + 1);
                while !stop.sleep(Duration::from_secs(60)) {}
            },
        )
        .unwrap();
        assert_eq!(rx.recv_timeout(Duration::from_secs(5)).unwrap(), 42);
        drop(made);
        assert_eq!(ran.load(Ordering::SeqCst), 0);
    }

    // One that does not answer within its bound fails its start, is stopped, and never works.
    #[test]
    #[cfg_attr(miri, ignore = "asks the scheduler, which Miri does not emulate")]
    fn a_worker_not_ready_in_time_fails_and_never_works() {
        let ran = Arc::new(AtomicU32::new(0));
        let r = ran.clone();
        let started = std::time::Instant::now();
        let late = Worker::start(
            "crom-test-late",
            Duration::from_millis(50),
            |_| {
                std::thread::sleep(Duration::from_millis(300));
                Ok(())
            },
            move |_, ()| {
                r.fetch_add(1, Ordering::SeqCst);
            },
        );
        assert!(late.unwrap_err().contains("not ready within 50 ms"));
        assert!(started.elapsed() < Duration::from_millis(250), "bounded");
        std::thread::sleep(Duration::from_millis(500));
        assert_eq!(ran.load(Ordering::SeqCst), 0, "stopped before its work");
    }

    #[test]
    fn a_stop_sleeps_its_time_or_until_stopped() {
        let stop = Arc::new(Stop::new());
        let start = std::time::Instant::now();
        assert!(!stop.sleep(Duration::from_millis(30)));
        assert!(start.elapsed() >= Duration::from_millis(30));
        let s = stop.clone();
        let t = std::thread::spawn(move || s.sleep(Duration::from_secs(30)));
        std::thread::sleep(Duration::from_millis(20));
        stop.stop();
        assert!(t.join().unwrap());
        assert!(stop.sleep(Duration::from_secs(30)), "stopped: at once");
    }
}
