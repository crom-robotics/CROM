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

//! Every interleaving of the stuck watch (D-168, `crom/src/watch.rs`).
//!
//! - **Publish and leave.** The watch marks a step said (a compare-and-swap on the word of
//!   the step, its generation), writes "stuck" in its page and checks after writing that the
//!   step is still that one, undoing it if not; the step ends with a swap and clears the page
//!   if it had been said. Whatever the order, a step that ended leaves the word at zero and
//!   the page clean, and a later step is never marked for an earlier one.
//! - **Register and notify.** The watch waits on a condition until the generation of its
//!   register changes; registering bumps it and notifies under the lock. A set of cycles
//!   registered while the watch is between two looks wakes it (no lost wake-up: loom reports
//!   a deadlock otherwise).
//!
//! The words are those of `watch.rs` (`Watched::enter`, `leave`, `overdue`, `publish`;
//! `watch` and `look`), copied: that file is not built here (it needs the whole crate). Time
//! is left out: every step the watch looks at is taken as overdue. Each broken variant takes
//! out the one ordering the protocol depends on, and its test shows the model catches it.

#![cfg(loom)]

use loom::sync::atomic::{fence, AtomicU64};
// std's Arc: a lost wake-up ends the model with a deadlock, and loom's Arc cannot be dropped then.
use loom::sync::{Condvar, Mutex};
use loom::thread;
use std::sync::atomic::Ordering::{AcqRel, Acquire, Release, SeqCst};
use std::sync::Arc;

// The bit of `started` that says the step in progress was said stuck.
const SAID: u64 = 1 << 63;

#[derive(Clone, Copy, PartialEq, Debug)]
enum Watch {
    Correct,
    // Marks the step with a store instead of a compare-and-swap (the generation is not checked).
    MarksByStore,
    // Writes the page and does not look at the step again after writing.
    NoCheckAfterWriting,
    // The orderings the code names, read by the language's rules alone: the check after
    // writing is an Acquire load and `leave` an AcqRel swap, so nothing puts the two sides in
    // one total order (see `total`).
    LanguageOrderings,
}

// A store-load barrier on each side. On x86 the SeqCst store of `set_stuck` is an `xchg` and
// the swap of `leave` a locked instruction; on ARMv8 `stlr` is not passed by a later `ldar`;
// so the hardware gives it. The language does not: the Acquire load of `publish` and the AcqRel
// swap of `leave` are not SeqCst, and a store-buffering outcome is allowed (loom finds it,
// `the_language_alone_lets_the_page_stay_stuck`). SeqCst on both would make it the rule.
fn total(watch: Watch) {
    if watch != Watch::LanguageOrderings {
        fence(SeqCst);
    }
}

struct Watched {
    started: AtomicU64,
    // The page: how long the step took when said stuck, 0 when not stuck (`set_stuck`).
    page: AtomicU64,
}

impl Watched {
    fn enter(&self, generation: u64) {
        self.started.store(generation, Release);
    }

    // Whether the ended step had been said; its end clears the page.
    fn leave(&self, watch: Watch) -> bool {
        let started = self.started.swap(0, AcqRel);
        if started & SAID != 0 {
            total(watch);
            self.page.store(0, SeqCst);
            return true;
        }
        false
    }

    fn overdue(&self, watch: Watch) -> Option<u64> {
        let started = self.started.load(Acquire);
        if started == 0 || started & SAID != 0 {
            return None;
        }
        if watch == Watch::MarksByStore {
            self.started.store(started | SAID, Release);
            return Some(started);
        }
        self.started.compare_exchange(started, started | SAID, AcqRel, Acquire).ok()?;
        Some(started)
    }

    fn publish(&self, started: u64, watch: Watch) -> bool {
        self.page.store(started, SeqCst);
        if watch == Watch::NoCheckAfterWriting {
            return true;
        }
        total(watch);
        let still = self.started.load(Acquire) == started | SAID;
        if !still {
            self.page.store(0, SeqCst);
        }
        still
    }
}

// The watch looks once while the step runs, ends and a second step runs and ends.
fn publish_and_leave(watch: Watch) {
    loom::model(move || {
        let w = Arc::new(Watched { started: AtomicU64::new(0), page: AtomicU64::new(0) });
        w.enter(1);
        let watcher = {
            let w = w.clone();
            thread::spawn(move || w.overdue(watch).map(|started| (started, w.publish(started, watch))))
        };
        let first = w.leave(watch);
        w.enter(2);
        let second = w.leave(watch);
        let looked = watcher.join().unwrap();
        assert_eq!(w.started.load(SeqCst), 0, "a step that ended is still in progress");
        assert_eq!(w.page.load(SeqCst), 0, "the page says stuck after the steps ended");
        if let Some((started, still)) = looked {
            // The said step is the one that hears it at its end.
            let heard = if started == 1 { first } else { second };
            assert!(!still || heard, "said stuck while its end did not hear it");
        }
    });
}

#[test]
fn a_step_that_ends_while_it_is_said_stuck_leaves_word_and_page_clean() {
    publish_and_leave(Watch::Correct);
}

#[test]
#[should_panic(expected = "still in progress")]
fn broken_watch_marking_without_compare_and_swap_is_caught() {
    publish_and_leave(Watch::MarksByStore);
}

#[test]
#[should_panic(expected = "the page says stuck")]
fn broken_watch_not_checking_after_writing_is_caught() {
    publish_and_leave(Watch::NoCheckAfterWriting);
}

// A finding of this model, not a defect seen on any target (see `total`).
#[test]
#[should_panic(expected = "the page says stuck")]
fn the_language_alone_lets_the_page_stay_stuck() {
    publish_and_leave(Watch::LanguageOrderings);
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Wait {
    Correct,
    // Waits on the condition without comparing the generation it looked at.
    IgnoresGeneration,
}

struct Registry {
    // The thresholds of the sets of cycles registered (ms), and the generation.
    state: Mutex<(Vec<u64>, u64)>,
    moved: Condvar,
}

// The watch waits on a long threshold (taken as never due here); a short one registered
// meanwhile must wake it.
fn register_and_notify(wait: Wait) {
    loom::model(move || {
        let r = Arc::new(Registry { state: Mutex::new((vec![4000], 0)), moved: Condvar::new() });
        let looker = {
            let r = r.clone();
            thread::spawn(move || {
                let mut state = r.state.lock().unwrap();
                loop {
                    let (shortest, generation) = (state.0.iter().copied().min(), state.1);
                    if shortest == Some(20) {
                        return;
                    }
                    // It looks at the steps outside the lock.
                    drop(state);
                    state = r.state.lock().unwrap();
                    match wait {
                        // `wait_while(.., unchanged)` of `look`.
                        Wait::Correct => {
                            while state.1 == generation {
                                state = r.moved.wait(state).unwrap();
                            }
                        }
                        Wait::IgnoresGeneration => state = r.moved.wait(state).unwrap(),
                    }
                }
            })
        };
        {
            let mut state = r.state.lock().unwrap();
            state.0.push(20);
            state.1 += 1;
            r.moved.notify_one();
        }
        looker.join().unwrap();
    });
}

#[test]
fn a_short_step_registered_while_the_watch_waits_wakes_it() {
    register_and_notify(Wait::Correct);
}

#[test]
#[should_panic(expected = "deadlock")]
fn broken_wait_ignoring_the_generation_loses_the_wake() {
    register_and_notify(Wait::IgnoresGeneration);
}
