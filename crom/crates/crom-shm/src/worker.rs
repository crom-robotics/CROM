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

//! A thread that works in the background, one way (D-118): named, never with the real time of
//! whoever made it, stopped and joined when dropped, and a panic in it is kept, not lost:
//! whoever owns it asks [`Worker::died`] and says it (and starts it again).

use crate::topic::Stop;
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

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

impl Worker {
    /// Starts `body` in a thread called `name`; `body` gets the stop it is to look at (and to
    /// wait on: [`Stop::sleep`], `wait_many`).
    pub fn spawn(name: &str, body: impl FnOnce(&Stop) + Send + 'static) -> std::io::Result<Worker> {
        let stop = Arc::new(Stop::new());
        let died = Arc::new(Mutex::new(None));
        let (its_stop, its_death) = (stop.clone(), died.clone());
        let thread = std::thread::Builder::new().name(name.to_string()).spawn(move || {
            // Not with the real time, nor on the processor, of the thread that made it.
            let _ = crate::rt::ordinary();
            if let Err(panic) = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| body(&its_stop))) {
                let why = panic
                    .downcast_ref::<&str>()
                    .map(|s| (*s).to_string())
                    .or_else(|| panic.downcast_ref::<String>().cloned())
                    .unwrap_or_else(|| "it panicked".to_string());
                *its_death.lock().unwrap_or_else(|e| e.into_inner()) = Some(why);
            }
        })?;
        Ok(Worker { name: name.to_string(), stop, died, thread: Some(thread) })
    }

    /// Its name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Why it ended, if a panic ended it; `None` while it works (or once it ended well).
    #[must_use]
    pub fn died(&self) -> Option<String> {
        self.died.lock().unwrap_or_else(|e| e.into_inner()).clone()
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
        // One that ends well did not die.
        let fine = Worker::spawn("crom-test-fine", |_| {}).unwrap();
        while !fine.finished() {
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(fine.died(), None);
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
