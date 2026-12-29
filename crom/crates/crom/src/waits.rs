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

//! The waits of a program that must never wait inside a call (Node, D-120, D-168): each runs
//! in a thread of CROM of its own, made when it starts, so none waits for another to end; what
//! it says (news while it waits, then its end) is kept until taken, and a byte on a
//! [`crate::notify::Notifier`] tells that there is something to take. Every wait it runs has
//! its own deadline, or ends by its event (data, an answer) or when the process is asked to
//! stop, as the waits of the core do.

use std::collections::VecDeque;
use std::os::fd::OwnedFd;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, PoisonError};

/// What a wait said: whose (the token [`Waits::start`] gave) and what; `last` once it ended.
#[derive(Debug, Clone, PartialEq)]
pub struct Said<R> {
    /// Whose it is.
    pub token: u64,
    /// What it said.
    pub value: R,
    /// Its end (`false`: news while it goes on).
    pub last: bool,
}

// A wait handed to a thread that is free.
type Job<R> = Box<dyn FnOnce(&News<R>) -> R + Send>;
// Where a free thread is given its next wait.
type Giver<R> = std::sync::mpsc::Sender<(u64, Job<R>)>;

// The most threads kept free between waits, for the next ones; more are made when needed.
const KEPT_FREE: usize = 8;

struct Shared<R> {
    said: Mutex<VecDeque<Said<R>>>,
    notifier: crate::notify::Notifier,
    next: AtomicU64,
    running: AtomicUsize,
    // Threads that ended their wait and wait for the next one.
    free: Mutex<Vec<Giver<R>>>,
}

impl<R> Shared<R> {
    fn tell(&self, said: Said<R>) {
        self.said.lock().unwrap_or_else(PoisonError::into_inner).push_back(said);
        self.notifier.ring();
    }
}

/// The waits of one program: copies are the same.
pub struct Waits<R> {
    shared: Arc<Shared<R>>,
}

impl<R> Clone for Waits<R> {
    fn clone(&self) -> Self {
        Waits { shared: self.shared.clone() }
    }
}

/// What a wait in progress may tell before it ends: news of it (the feedback of a goal).
pub struct News<R> {
    token: u64,
    shared: Arc<Shared<R>>,
}

impl<R> News<R> {
    /// Tells `value` as news of the wait, never waiting.
    pub fn tell(&self, value: R) {
        self.shared.tell(Said { token: self.token, value, last: false });
    }
}

impl<R: Send + 'static> Waits<R> {
    /// None started; the socket of its notifier is given by [`Waits::watch`].
    pub fn new() -> Result<Self, crate::Error> {
        let shared = Shared {
            said: Mutex::new(VecDeque::new()),
            notifier: crate::notify::Notifier::new()?,
            next: AtomicU64::new(1),
            running: AtomicUsize::new(0),
            free: Mutex::new(Vec::new()),
        };
        Ok(Waits { shared: Arc::new(shared) })
    }

    /// The socket that becomes readable when a wait says something: read it dry, then
    /// [`Waits::take`] until nothing is left. Given once.
    pub fn watch(&self) -> Result<OwnedFd, crate::Error> {
        self.shared.notifier.take()
    }

    /// Starts `wait` in a thread of CROM of its own (one kept free by an earlier wait, or a
    /// new one) and gives its token at once; what it returns is its end, and it may tell news
    /// before. An error if no thread can be made (nothing is then said of it).
    pub fn start(&self, wait: impl FnOnce(&News<R>) -> R + Send + 'static) -> Result<u64, crate::Error> {
        let token = self.shared.next.fetch_add(1, Ordering::Relaxed);
        self.shared.running.fetch_add(1, Ordering::AcqRel);
        let mut job: (u64, Job<R>) = (token, Box::new(wait));
        // A thread kept free takes it, unless it is gone.
        loop {
            let free = self.shared.free.lock().unwrap_or_else(PoisonError::into_inner).pop();
            let Some(free) = free else { break };
            match free.send(job) {
                Ok(()) => return Ok(token),
                Err(std::sync::mpsc::SendError(back)) => job = back,
            }
        }
        let shared = self.shared.clone();
        let made = crate::Worker::joined("crom-wait", move || serve(shared, job));
        match made {
            // Not joined: it ends with its wait, or kept free for the next.
            Ok(_detached) => Ok(token),
            Err(e) => {
                self.shared.running.fetch_sub(1, Ordering::AcqRel);
                Err(crate::Error::Io(e))
            }
        }
    }

    /// What a wait said, oldest first; `None` if nothing is left. Never waits.
    pub fn take(&self) -> Option<Said<R>> {
        self.shared.said.lock().unwrap_or_else(PoisonError::into_inner).pop_front()
    }

    /// How many waits have not ended.
    pub fn running(&self) -> usize {
        self.shared.running.load(Ordering::Acquire)
    }
}

// What a thread of the waits does: its wait, then the next ones it is given while it is kept
// free; it ends when more than KEPT_FREE are free, or once the waits are gone (it keeps them
// only weakly while it is free, so they go when nobody else has them).
fn serve<R: Send + 'static>(mut shared: Arc<Shared<R>>, first: (u64, Job<R>)) {
    let (mut token, mut wait) = first;
    loop {
        let news = News { token, shared: shared.clone() };
        let value = wait(&news);
        drop(news);
        shared.running.fetch_sub(1, Ordering::AcqRel);
        shared.tell(Said { token, value, last: true });
        let (give, next) = std::sync::mpsc::channel();
        {
            let mut free = shared.free.lock().unwrap_or_else(PoisonError::into_inner);
            if free.len() >= KEPT_FREE {
                return;
            }
            free.push(give);
        }
        let weak = Arc::downgrade(&shared);
        drop(shared);
        let Ok((t, w)) = next.recv() else { return };
        let Some(strong) = weak.upgrade() else { return };
        (shared, token, wait) = (strong, t, w);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Read;
    use std::time::{Duration, Instant};

    // Fifty waits at once each end at its own deadline: none waits for a thread (the pool of
    // libuv had four), and each end is rung and taken once.
    #[test]
    fn fifty_waits_each_end_at_their_own_deadline_none_queued() {
        let waits: Waits<Duration> = Waits::new().unwrap();
        let mut heard = std::os::unix::net::UnixStream::from(waits.watch().unwrap());
        assert!(waits.watch().is_err(), "given once");
        heard.set_nonblocking(false).unwrap();
        heard.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
        let t0 = Instant::now();
        let mut deadlines = std::collections::HashMap::new();
        for i in 0..50u64 {
            let after = Duration::from_millis(200 + 10 * (i % 5));
            let token = waits
                .start(move |_| {
                    std::thread::sleep(after);
                    after
                })
                .unwrap();
            deadlines.insert(token, after);
        }
        let mut ended = 0;
        let mut buf = [0u8; 64];
        while ended < 50 {
            assert!(heard.read(&mut buf).unwrap() > 0, "rung");
            while let Some(said) = waits.take() {
                assert!(said.last);
                assert_eq!(deadlines.remove(&said.token), Some(said.value), "each once, its own");
                ended += 1;
            }
        }
        // All at once: about the longest one, nowhere near fifty times one.
        assert!(t0.elapsed() < Duration::from_secs(2), "{:?}", t0.elapsed());
        assert_eq!(waits.running(), 0);
        assert!(waits.take().is_none());
    }

    // News come before the end, in order, under the token of their wait.
    #[test]
    fn news_come_before_the_end_of_their_wait() {
        let waits: Waits<u32> = Waits::new().unwrap();
        let token = waits
            .start(|news| {
                for n in 1..=3 {
                    news.tell(n);
                }
                99
            })
            .unwrap();
        let deadline = Instant::now() + Duration::from_secs(10);
        let mut seen = Vec::new();
        while !seen.last().is_some_and(|s: &Said<u32>| s.last) {
            assert!(Instant::now() < deadline);
            match waits.take() {
                Some(said) => seen.push(said),
                None => std::thread::sleep(Duration::from_millis(1)),
            }
        }
        let values: Vec<(u32, bool)> = seen.iter().map(|s| (s.value, s.last)).collect();
        assert_eq!(values, [(1, false), (2, false), (3, false), (99, true)]);
        assert!(seen.iter().all(|s| s.token == token));
    }

    // Threads kept free are used again: many waits one after the other make few threads, and
    // the free ones end once the waits are gone.
    #[test]
    fn free_threads_are_used_again_and_end_with_the_waits() {
        let waits: Waits<String> = Waits::new().unwrap();
        let mut names = std::collections::HashSet::new();
        for _ in 0..50 {
            waits.start(|_| format!("{:?}", std::thread::current().id())).unwrap();
            let deadline = Instant::now() + Duration::from_secs(10);
            loop {
                if let Some(said) = waits.take() {
                    names.insert(said.value);
                    break;
                }
                assert!(Instant::now() < deadline);
                std::thread::yield_now();
            }
        }
        assert!(names.len() <= 3, "{} threads for fifty waits one after the other", names.len());
        let weak = Arc::downgrade(&waits.shared);
        drop(waits);
        let deadline = Instant::now() + Duration::from_secs(10);
        while weak.strong_count() > 0 {
            assert!(Instant::now() < deadline, "a free thread kept the waits alive");
            std::thread::sleep(Duration::from_millis(1));
        }
    }
}
