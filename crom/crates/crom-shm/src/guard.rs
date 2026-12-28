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

//! Code that runs on any way out of a block, a panic included: what the tests of every crate
//! use to tell the threads they started in a scope to stop (`crom::testing` gives it too).

/// Runs `f` when dropped, also when a panic unwinds: what a test started in a thread scope is
/// told to stop on any exit (`let _stop = defer(|| stop.store(true, SeqCst));` before the
/// threads are spawned), so the scope never waits for ever for threads nobody stops.
#[must_use = "it runs when dropped: keep it until the end of the scope"]
pub fn defer<F: FnOnce()>(f: F) -> Defer<F> {
    Defer(Some(f))
}

/// What [`defer`] gives: runs its code when dropped.
pub struct Defer<F: FnOnce()>(Option<F>);

impl<F: FnOnce()> Drop for Defer<F> {
    fn drop(&mut self) {
        if let Some(f) = self.0.take() {
            f();
        }
    }
}

impl<F: FnOnce()> std::fmt::Debug for Defer<F> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Defer").finish_non_exhaustive()
    }
}

#[cfg(test)]
mod tests {
    use super::defer;
    use std::sync::atomic::{AtomicBool, Ordering::SeqCst};

    // On the way out, a panic included: the threads of a scope are told to stop before it joins.
    #[test]
    fn what_is_deferred_runs_on_any_exit_and_unblocks_a_scope() {
        let stop = AtomicBool::new(false);
        let joined = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            std::thread::scope(|s| {
                let _stop = defer(|| stop.store(true, SeqCst));
                s.spawn(|| {
                    while !stop.load(SeqCst) {
                        std::thread::yield_now();
                    }
                });
                panic!("an assertion that failed");
            });
        }));
        assert!(joined.is_err() && stop.load(SeqCst));
    }
}
