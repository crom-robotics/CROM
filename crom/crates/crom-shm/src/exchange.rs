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

//! How the discoverer of a process hands what it prepared to the threads that use it (D-170):
//! nothing that takes a table ever waits for the discoverer, enters the kernel or allocates.
//!
//! - [`Published`]: a value many threads read, that one thread replaces. Two copies: the one
//!   being read and the one being written. A reader takes a read lock of the current copy
//!   and checks it is still current (atomic operations; it never waits: if the writer is
//!   rewriting the copy it found, a newer one is current and it takes that); the writer writes the other copy, waiting for
//!   readers of a copy two versions old to leave it, and makes it current. The writer never
//!   sleeps on a lock, so unlocking never wakes anybody: no system call on either side.
//! - [`exchange`]: values handed from one thread to another, the one that takes them owning
//!   them while they are its own. Three places: the taker's, the one in between and the
//!   giver's. Giving puts the giver's in between (marked new); taking exchanges the taker's
//!   with the one in between when it is new. What the taker leaves (the old value, and what
//!   it no longer wants) goes back to the giver, who releases it: the taker frees nothing.

use std::sync::atomic::Ordering::SeqCst;
use std::sync::atomic::{AtomicU64, AtomicU8, AtomicUsize};
use std::sync::{Arc, Mutex, MutexGuard, RwLock, RwLockReadGuard, RwLockWriteGuard, TryLockError};

/// A value read by many threads and replaced by one: see the module.
#[derive(Debug)]
pub struct Published<T> {
    copies: [RwLock<T>; 2],
    current: AtomicUsize,
    // How many times it was replaced.
    version: AtomicU64,
}

impl<T> Published<T> {
    /// `value` is current; `spare` is the copy the first replacement writes into.
    pub fn new(value: T, spare: T) -> Self {
        Published {
            copies: [RwLock::new(value), RwLock::new(spare)],
            current: AtomicUsize::new(0),
            version: AtomicU64::new(0),
        }
    }

    /// Calls `f` with the current value. Never waits, never enters the kernel: a copy being
    /// rewritten is never the current one, and a newer one is taken instead.
    pub fn read<R>(&self, f: impl FnOnce(&T) -> R) -> R {
        let guard = loop {
            let at = self.current.load(SeqCst);
            let guard = match self.copies[at].try_read() {
                Ok(guard) => guard,
                Err(TryLockError::Poisoned(e)) => e.into_inner(),
                // Being rewritten: it is no longer current.
                Err(TryLockError::WouldBlock) => {
                    std::hint::spin_loop();
                    continue;
                }
            };
            // Still current while held: an index found before a flip may name a copy written
            // since and not made current yet.
            if self.current.load(SeqCst) == at {
                break guard;
            }
        };
        let read: RwLockReadGuard<'_, T> = guard;
        f(&read)
    }

    /// How many times it was replaced: one load.
    pub fn version(&self) -> u64 {
        self.version.load(SeqCst)
    }

    /// Replaces the value by what `f` makes of the spare copy (the value of two replacements
    /// ago, which `f` may reuse or put aside to release later). Only one thread replaces it.
    /// Waits for readers of that old copy to leave it, yielding the processor.
    pub fn replace(&self, f: impl FnOnce(&mut T)) {
        let spare = 1 - self.current.load(SeqCst);
        let mut guard: RwLockWriteGuard<'_, T> = loop {
            match self.copies[spare].try_write() {
                Ok(guard) => break guard,
                Err(TryLockError::Poisoned(e)) => break e.into_inner(),
                // A reader found it before it stopped being current: it reads a moment.
                Err(TryLockError::WouldBlock) => std::thread::yield_now(),
            }
        };
        f(&mut guard);
        drop(guard);
        self.current.store(spare, SeqCst);
        self.version.fetch_add(1, SeqCst);
    }
}

// The place in between holds a value the taker has not taken yet.
const NEW: u8 = 4;
const PLACE: u8 = 3;

#[derive(Debug)]
struct Places<T> {
    places: [Mutex<T>; 3],
    // The place in between, and NEW when the giver put a value there not taken yet.
    between: AtomicU8,
}

// A place locked by its owner, which nobody else locks but for an instant: see each use.
fn hold<T>(place: &Mutex<T>) -> Option<MutexGuard<'_, T>> {
    match place.try_lock() {
        Ok(guard) => Some(guard),
        Err(TryLockError::Poisoned(e)) => Some(e.into_inner()),
        Err(TryLockError::WouldBlock) => None,
    }
}

/// The giving side of an [`exchange`]: the discoverer.
#[derive(Debug)]
pub struct Giver<T> {
    places: Arc<Places<T>>,
    own: u8,
}

/// The taking side of an [`exchange`]: a port, between its cycles.
#[derive(Debug)]
pub struct Taker<T> {
    places: Arc<Places<T>>,
    own: u8,
}

/// Values handed from one thread to another (see the module): a giver and a taker, the
/// three places filled by `make`.
pub fn exchange<T>(mut make: impl FnMut() -> T) -> (Giver<T>, Taker<T>) {
    let places = [Mutex::new(make()), Mutex::new(make()), Mutex::new(make())];
    let places = Arc::new(Places { places, between: AtomicU8::new(1) });
    (Giver { places: places.clone(), own: 2 }, Taker { places, own: 0 })
}

impl<T> Giver<T> {
    /// Works on its own place. The taker may still be leaving it, for the instant of a take:
    /// waited for by yielding the processor.
    pub fn with<R>(&mut self, f: impl FnOnce(&mut T) -> R) -> R {
        let place = &self.places.places[usize::from(self.own)];
        let mut guard = loop {
            match hold(place) {
                Some(guard) => break guard,
                None => std::thread::yield_now(),
            }
        };
        f(&mut guard)
    }

    /// Puts its place in between, marked new; it gets what was there. Whether that was a
    /// value the taker had not taken (then it is the giver's again).
    pub fn give(&mut self) -> bool {
        let was = self.places.between.swap(self.own | NEW, SeqCst);
        self.own = was & PLACE;
        was & NEW != 0
    }

    /// Takes back what is in between (a value not taken yet, or what the taker left there),
    /// leaving its own place, not new. Whether it was a value not taken yet.
    pub fn take_back(&mut self) -> bool {
        let was = self.places.between.swap(self.own, SeqCst);
        self.own = was & PLACE;
        was & NEW != 0
    }

    /// Whether the taker took the last value given: one load.
    pub fn taken(&self) -> bool {
        self.places.between.load(SeqCst) & NEW == 0
    }
}

impl<T> Taker<T> {
    /// Whether a value is waiting to be taken: one load.
    pub fn waiting(&self) -> bool {
        self.places.between.load(SeqCst) & NEW != 0
    }

    /// Takes the value waiting, if any: `f` gets the place it leaves (its old value, where it
    /// puts what it no longer wants) and the new one. Never waits, never enters the kernel,
    /// allocates nothing. `None` if nothing was waiting.
    pub fn take<R>(&mut self, f: impl FnOnce(&mut T, &mut T) -> R) -> Option<R> {
        // Its own place: nobody else locks it while it is its own.
        let mut left = hold(&self.places.places[usize::from(self.own)])?;
        let mut was = self.places.between.load(SeqCst);
        let got = loop {
            if was & NEW == 0 {
                return None;
            }
            // The giver may give a newer one or take it back meanwhile: looked at again.
            match self.places.between.compare_exchange(was, self.own, SeqCst, SeqCst) {
                Ok(_) => break was & PLACE,
                Err(now) => was = now,
            }
        };
        // Given whole: the giver let it go before putting it in between.
        let mut new = hold(&self.places.places[usize::from(got)])?;
        self.own = got;
        // The place left is in between now: the giver waits for this to end before using it.
        Some(f(&mut left, &mut new))
    }

    /// Works on its own place.
    pub fn with<R>(&mut self, f: impl FnOnce(&mut T) -> R) -> Option<R> {
        hold(&self.places.places[usize::from(self.own)]).map(|mut guard| f(&mut guard))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_published_value_is_read_as_last_replaced() {
        let p = Published::new(1, 0);
        assert_eq!(p.read(|v| *v), 1);
        p.replace(|v| *v = 2);
        assert_eq!((p.read(|v| *v), p.version()), (2, 1));
        // The spare is the value of two replacements ago.
        p.replace(|v| {
            assert_eq!(*v, 1);
            *v = 3;
        });
        assert_eq!(p.read(|v| *v), 3);
    }

    #[test]
    fn readers_never_wait_while_it_is_replaced() {
        let p = Arc::new(Published::new(0u64, 0u64));
        let stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let readers: Vec<_> = (0..3)
            .map(|_| {
                let (p, stop) = (p.clone(), stop.clone());
                std::thread::spawn(move || {
                    let mut last = 0;
                    while !stop.load(SeqCst) {
                        let now = p.read(|v| *v);
                        assert!(now >= last, "went back from {last} to {now}");
                        last = now;
                    }
                })
            })
            .collect();
        for n in 1..=20_000u64 {
            p.replace(|v| *v = n);
        }
        stop.store(true, SeqCst);
        for r in readers {
            r.join().unwrap();
        }
        assert_eq!(p.read(|v| *v), 20_000);
    }

    #[test]
    fn a_value_given_is_taken_once_and_what_is_left_goes_back() {
        let (mut giver, mut taker) = exchange(Vec::<u32>::new);
        assert!(!taker.waiting() && taker.take(|_, _| ()).is_none());
        giver.with(|v| v.push(1));
        assert!(!giver.give());
        assert!(taker.waiting() && !giver.taken());
        let got = taker.take(|left, new| {
            left.push(99);
            std::mem::take(new)
        });
        assert_eq!(got, Some(vec![1]));
        assert!(giver.taken() && taker.take(|_, _| ()).is_none());
        // What the taker left comes back to the giver.
        assert!(!giver.take_back());
        assert_eq!(giver.with(std::mem::take), vec![99]);
    }

    #[test]
    fn a_value_not_taken_is_taken_back_and_given_again() {
        let (mut giver, mut taker) = exchange(Vec::<u32>::new);
        giver.with(|v| v.push(1));
        giver.give();
        assert!(giver.take_back());
        assert!(!taker.waiting());
        giver.with(|v| v.push(2));
        giver.give();
        assert_eq!(taker.take(|_, new| std::mem::take(new)), Some(vec![1, 2]));
        assert_eq!(taker.with(|v| v.len()), Some(0));
    }

    #[test]
    fn values_handed_between_threads_arrive_in_order_and_none_is_lost() {
        let (mut giver, mut taker) = exchange(Vec::<u64>::new);
        let done = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let ended = done.clone();
        let taking = std::thread::spawn(move || {
            let mut all = Vec::new();
            loop {
                let finished = ended.load(SeqCst);
                if let Some(got) = taker.take(|_, new| std::mem::take(new)) {
                    all.extend(got);
                } else if finished {
                    return all;
                }
            }
        });
        // The giver merges what was not taken into the next value.
        for next in 0..5_000u64 {
            let untaken = giver.take_back();
            giver.with(|v| {
                if !untaken {
                    v.clear();
                }
                v.push(next);
            });
            giver.give();
        }
        while !giver.taken() {
            std::thread::yield_now();
        }
        done.store(true, SeqCst);
        let all = taking.join().unwrap();
        assert_eq!(all, (0..5_000).collect::<Vec<_>>());
    }
}
