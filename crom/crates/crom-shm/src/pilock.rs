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

//! A lock with priority inheritance, between the threads of one process (D-98): while a
//! thread of high priority waits for it, its holder runs at that priority, so a thread of
//! middle priority cannot keep the high one waiting (priority inversion). Not taken by
//! anybody else, taking and giving it back are one atomic operation each, with no system
//! call; only a thread that has to wait, and the one that gives it to it, enter the kernel.

use crate::sys;
use std::cell::Cell;
use std::io;
use std::sync::atomic::{AtomicU32, Ordering};

// What the kernel puts in the word besides the thread id of the holder.
const TID_MASK: u32 = 0x3fff_ffff;

thread_local! {
    // The thread id of this thread, asked once.
    static TID: Cell<u32> = const { Cell::new(0) };
}

fn tid() -> u32 {
    TID.with(|t| {
        if t.get() == 0 {
            t.set(sys::gettid());
        }
        t.get()
    })
}

impl PiLock {
    /// The thread id a lock taken by this thread holds in its word (see [`PiLock::holder`]).
    #[must_use]
    pub fn this_thread() -> u32 {
        tid()
    }
}

/// A lock with priority inheritance. It does not hold data: whoever uses it keeps what it
/// protects, and takes it around every access. The same thread taking it twice without
/// giving it back first is refused by the kernel (`EDEADLK`), never a deadlock.
#[derive(Debug, Default)]
pub struct PiLock {
    // 0 free; otherwise the thread id of the holder, with the bit of waiters.
    word: AtomicU32,
}

impl PiLock {
    /// A lock nobody holds.
    pub const fn new() -> Self {
        PiLock { word: AtomicU32::new(0) }
    }

    /// Takes it, waiting as long as it takes; whoever holds it meanwhile runs at least at
    /// the priority of this thread.
    pub fn lock(&self) -> io::Result<()> {
        let me = tid();
        if self.word.compare_exchange(0, me, Ordering::Acquire, Ordering::Relaxed).is_ok() {
            return Ok(());
        }
        loop {
            match sys::futex_lock_pi(&self.word) {
                Ok(()) => return Ok(()),
                // Interrupted, or the word changed on the way in: tried again.
                Err(e) if matches!(e.raw_os_error(), Some(libc::EINTR | libc::EAGAIN)) => {}
                Err(e) => return Err(e),
            }
        }
    }

    /// Takes it if nobody holds it: whether it was taken. Never waits.
    pub fn try_lock(&self) -> bool {
        self.word.compare_exchange(0, tid(), Ordering::Acquire, Ordering::Relaxed).is_ok()
    }

    /// Gives it back. Only its holder may: anybody else is refused (`EPERM`).
    pub fn unlock(&self) -> io::Result<()> {
        let me = tid();
        if self.word.compare_exchange(me, 0, Ordering::Release, Ordering::Relaxed).is_ok() {
            return Ok(());
        }
        // Somebody waits (or it is not ours): the kernel hands it over, or says why not.
        sys::futex_unlock_pi(&self.word)
    }

    /// The thread id of its holder, 0 if free.
    pub fn holder(&self) -> u32 {
        self.word.load(Ordering::Relaxed) & TID_MASK
    }

    /// Whether this thread holds it.
    pub fn held_here(&self) -> bool {
        self.holder() == tid()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicU64;
    use std::sync::Arc;

    #[test]
    #[cfg_attr(miri, ignore = "waits on a futex, which Miri does not emulate")]
    fn taken_and_given_back_by_its_holder_only() {
        let lock = PiLock::new();
        assert_eq!(lock.holder(), 0);
        lock.lock().unwrap();
        assert!(lock.held_here() && lock.holder() == tid());
        assert!(!lock.try_lock(), "held: not taken again");
        // Twice by the same thread: refused, not a deadlock.
        let again = sys::futex_lock_pi(&lock.word).unwrap_err();
        assert_eq!(again.raw_os_error(), Some(libc::EDEADLK));
        // Another thread may not give it back.
        let lock = Arc::new(lock);
        let other = lock.clone();
        let refused = std::thread::spawn(move || other.unlock()).join().unwrap();
        assert_eq!(refused.unwrap_err().raw_os_error(), Some(libc::EPERM));
        lock.unlock().unwrap();
        assert_eq!(lock.holder(), 0);
        assert!(lock.try_lock());
        lock.unlock().unwrap();
    }

    // Verifies SR-22.
    #[test]
    #[cfg_attr(miri, ignore = "waits on a futex, which Miri does not emulate")]
    fn threads_that_contend_take_it_one_at_a_time() {
        let lock = Arc::new(PiLock::new());
        // A counter changed in two steps: torn if two held it at once.
        let (count, inside) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)));
        let threads: Vec<_> = (0..4)
            .map(|_| {
                let (lock, count, inside) = (lock.clone(), count.clone(), inside.clone());
                std::thread::spawn(move || {
                    for _ in 0..20_000 {
                        lock.lock().unwrap();
                        assert_eq!(inside.fetch_add(1, Ordering::SeqCst), 0, "two inside at once");
                        let n = count.load(Ordering::Relaxed);
                        count.store(n + 1, Ordering::Relaxed);
                        inside.fetch_sub(1, Ordering::SeqCst);
                        lock.unlock().unwrap();
                    }
                })
            })
            .collect();
        for t in threads {
            t.join().unwrap();
        }
        assert_eq!(count.load(Ordering::SeqCst), 80_000);
        assert_eq!(lock.holder(), 0);
    }

    #[test]
    #[cfg_attr(miri, ignore = "waits on a futex, which Miri does not emulate")]
    fn a_waiter_gets_it_when_given_back_with_waiters() {
        let lock = Arc::new(PiLock::new());
        lock.lock().unwrap();
        let other = lock.clone();
        let waiter = std::thread::spawn(move || {
            other.lock().unwrap();
            let got = other.held_here();
            other.unlock().unwrap();
            got
        });
        // It waits in the kernel: the word says so.
        let start = std::time::Instant::now();
        while lock.word.load(Ordering::SeqCst) & 0x8000_0000 == 0 {
            assert!(start.elapsed() < std::time::Duration::from_secs(5), "the waiter never waited");
            std::thread::yield_now();
        }
        lock.unlock().unwrap();
        assert!(waiter.join().unwrap(), "handed over to the waiter");
        assert_eq!(lock.holder(), 0);
    }
}
