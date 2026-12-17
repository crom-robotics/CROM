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

//! Asking another process through a page of shared memory, one way for every page (D-118):
//! a [`Claim`] makes the asker the only one, and a bell wakes whoever waits when the other
//! side changes something, instead of looking every few hundred microseconds. Whoever waits
//! still looks at least every [`LOOK`], to see that the other process lives and so that a
//! process of before, which never rings, is still answered.

use crate::futex;
use crate::proc;
use std::sync::atomic::Ordering::SeqCst;
use std::sync::atomic::{AtomicU32, AtomicU64};
use std::time::{Duration, Instant};

/// The longest a waiter sleeps without looking: whether the other side lives, and what a
/// process that does not ring changed.
pub(crate) const LOOK: Duration = Duration::from_millis(20);

/// Something changed: whoever waits on `bell` looks again.
pub(crate) fn ring(bell: &AtomicU32) {
    bell.fetch_add(1, SeqCst);
    futex::wake_all(bell);
}

/// How waiting ended.
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum Waited<T> {
    /// What was waited for.
    Got(T),
    /// The other side is gone.
    Dead,
    /// The time ran out.
    Late,
}

/// Waits until `look` gives something, the other side is no longer `alive`, or `deadline`.
/// Sleeps on `bell` between looks (at most [`LOOK`] at a time); never misses a ring that
/// came while looking, because the bell is read before.
pub(crate) fn until<T>(
    bell: &AtomicU32,
    deadline: Instant,
    alive: impl Fn() -> bool,
    mut look: impl FnMut() -> Option<T>,
) -> Waited<T> {
    loop {
        let rung = bell.load(SeqCst);
        if let Some(found) = look() {
            return Waited::Got(found);
        }
        if !alive() {
            return Waited::Dead;
        }
        let left = deadline.saturating_duration_since(Instant::now());
        if left.is_zero() {
            return Waited::Late;
        }
        if futex::wait(bell, rung, left.min(LOOK)).is_err() {
            // The bell cannot be slept on: looked at again soon instead.
            std::thread::sleep(left.min(Duration::from_millis(1)));
        }
    }
}

/// The right to ask through a page, held by one process at a time: its pid and when it
/// started. One that died holding it is not waited for. Given back when dropped, if it is
/// still ours, ringing the bell for whoever waits to take it.
pub(crate) struct Claim<'a> {
    word: &'a AtomicU64,
    bell: &'a AtomicU32,
    token: u64,
}

// What a claim holds: the pid and part of the start of the process, never zero.
fn token_of(pid: u32, start: u64) -> u64 {
    (u64::from(pid) << 32) | (start & 0xffff_ffff).max(1)
}

impl<'a> Claim<'a> {
    /// Takes the claim of `word` before `deadline`, while the owner of the page is `alive`.
    pub(crate) fn take(
        word: &'a AtomicU64,
        bell: &'a AtomicU32,
        deadline: Instant,
        alive: impl Fn() -> bool,
    ) -> Waited<Claim<'a>> {
        let me = proc::own_pid();
        let token = token_of(me, proc::start_time(me).unwrap_or(1));
        until(bell, deadline, alive, || {
            match word.compare_exchange(0, token, SeqCst, SeqCst) {
                Ok(_) => Some(Claim { word, bell, token }),
                Err(holder) => {
                    // A holder that died is not waited for. `then`, not `then_some`: a claim
                    // made and dropped would give back the one it did not take.
                    let pid = (holder >> 32) as u32;
                    let gone = proc::start_time(pid).map_or(true, |start| token_of(pid, start) != holder);
                    (gone && word.compare_exchange(holder, token, SeqCst, SeqCst).is_ok()).then(|| Claim {
                        word,
                        bell,
                        token,
                    })
                }
            }
        })
    }
}

impl Drop for Claim<'_> {
    fn drop(&mut self) {
        // Given back only if it is still ours.
        if self.word.compare_exchange(self.token, 0, SeqCst, SeqCst).is_ok() {
            ring(self.bell);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    #[test]
    fn a_ring_wakes_the_waiter_at_once_and_what_it_waits_for_is_seen() {
        let bell = Arc::new(AtomicU32::new(0));
        let value = Arc::new(AtomicU64::new(0));
        let (b, v) = (bell.clone(), value.clone());
        let other = std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(30));
            v.store(7, SeqCst);
            ring(&b);
        });
        let start = Instant::now();
        let got =
            until(&bell, start + Duration::from_secs(5), || true, || Some(value.load(SeqCst)).filter(|n| *n == 7));
        other.join().unwrap();
        assert_eq!(got, Waited::Got(7));
        assert!(start.elapsed() < Duration::from_secs(1));
    }

    #[test]
    fn without_a_ring_it_still_looks_and_it_ends_when_late_or_dead() {
        let bell = AtomicU32::new(0);
        let mut looks = 0;
        let start = Instant::now();
        let got: Waited<()> = until(
            &bell,
            start + Duration::from_millis(100),
            || true,
            || {
                looks += 1;
                None
            },
        );
        assert_eq!(got, Waited::Late);
        // Every LOOK at most, not hundreds of times.
        assert!((3..=12).contains(&looks), "{looks}");
        let got: Waited<()> = until(&bell, Instant::now() + Duration::from_secs(5), || false, || None);
        assert_eq!(got, Waited::Dead);
        // Something that changed without a ring is seen within a LOOK.
        let flag = AtomicU64::new(0);
        std::thread::scope(|s| {
            s.spawn(|| {
                std::thread::sleep(Duration::from_millis(10));
                flag.store(1, SeqCst);
            });
            let got = until(
                &bell,
                Instant::now() + Duration::from_secs(5),
                || true,
                || (flag.load(SeqCst) == 1).then_some(()),
            );
            assert_eq!(got, Waited::Got(()));
        });
    }

    #[test]
    fn one_holds_the_claim_the_next_takes_it_when_given_back_and_a_dead_holder_is_not_waited_for() {
        let (word, bell) = (AtomicU64::new(0), AtomicU32::new(0));
        let soon = || Instant::now() + Duration::from_millis(60);
        let first = match Claim::take(&word, &bell, soon(), || true) {
            Waited::Got(c) => c,
            other => panic!("{:?}", matches!(other, Waited::Late)),
        };
        // Held: another one waits, and runs out of time.
        assert!(matches!(Claim::take(&word, &bell, soon(), || true), Waited::Late));
        // Looking at it and not taking it gives nothing back: it is still the first one's.
        assert_ne!(word.load(SeqCst), 0);
        drop(first);
        assert_eq!(word.load(SeqCst), 0);
        assert!(bell.load(SeqCst) >= 1, "giving it back rings");
        assert!(matches!(Claim::take(&word, &bell, soon(), || true), Waited::Got(_)));
        // A holder that is gone (a pid that does not run) is taken over.
        word.store(token_of(u32::MAX - 7, 12345), SeqCst);
        let taken = Claim::take(&word, &bell, soon(), || true);
        assert!(matches!(taken, Waited::Got(_)));
        // The owner of the page gone: said, not waited for.
        word.store(0, SeqCst);
        drop(taken);
        assert!(matches!(Claim::take(&word, &bell, soon(), || false), Waited::Got(_)), "free: taken at once");
    }
}
