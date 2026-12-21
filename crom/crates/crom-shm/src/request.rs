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

//! The protocol of a request to a component through its status page (D-108): asked,
//! taken, answered, or withdrawn before it was taken. A requester that gives up knows
//! whether the request will never be done or is being done.
//!
//! This module only uses `core`, and only touches words. Like [`crate::protocol`] it is
//! compiled a second time with loom's atomics to check every interleaving
//! (`verify/tests/loom_request.rs`).
//!
//! State: one word, `number << 2 | phase`: [`DONE`] (answered, or nothing asked yet),
//! [`POSTED`], [`TAKEN`], [`WITHDRAWN`]. Beside it the code of the request and its result.
//! One requester at a time (the claim of the mailbox, which is the caller's).
//!
//! **Requester**: [`next`] says the number of a new request, only when the last one was
//! answered or withdrawn (never over one being done); [`post`] writes the code and then
//! the state; [`answer`] reads the result once the state says it; out of time,
//! [`withdraw`] takes it back if the component has not taken it.
//! **Component**: [`take`] (a compare-and-swap from posted to taken), does it,
//! [`complete`] writes the result and then the state.
//!
//! The two compare-and-swaps act on the same word from the same state: either the
//! component takes it (and does it, and answers) or the requester withdraws it (and it is
//! never done), never both. All accesses are `SeqCst`.

#[cfg(not(loom))]
pub use core::sync::atomic::AtomicU64;
#[cfg(loom)]
pub use loom::sync::atomic::AtomicU64;

use core::sync::atomic::Ordering::SeqCst;

/// Answered, or nothing asked yet.
pub const DONE: u64 = 0;
/// Asked: waiting for the component.
pub const POSTED: u64 = 1;
/// Being done by the component.
pub const TAKEN: u64 = 2;
/// Taken back by the requester before the component took it: never done.
pub const WITHDRAWN: u64 = 3;

/// The state word of request `number` in `phase`.
#[must_use]
pub const fn word(number: u64, phase: u64) -> u64 {
    (number << 2) | phase
}

/// The number of a state word.
#[must_use]
pub const fn number_of(word: u64) -> u64 {
    word >> 2
}

/// The phase of a state word.
#[must_use]
pub const fn phase_of(word: u64) -> u64 {
    word & 3
}

/// The number for a new request, if one may be posted now: the last one was answered or
/// withdrawn. `None` while one is posted (by a requester that died) or being done.
pub fn next(state: &AtomicU64) -> Option<u64> {
    let w = state.load(SeqCst);
    matches!(phase_of(w), DONE | WITHDRAWN).then(|| number_of(w) + 1)
}

/// Posts request `number` with `code` (the number [`next`] gave).
pub fn post(state: &AtomicU64, code_word: &AtomicU64, number: u64, code: u64) {
    code_word.store(code, SeqCst);
    // Last: the component sees the code of this request once it sees it posted.
    state.store(word(number, POSTED), SeqCst);
}

/// The component takes the request posted, if any: its number and code.
pub fn take(state: &AtomicU64, code_word: &AtomicU64) -> Option<(u64, u64)> {
    let w = state.load(SeqCst);
    if phase_of(w) != POSTED {
        return None;
    }
    // Read before the swap: it cannot change while the request is posted.
    let code = code_word.load(SeqCst);
    state.compare_exchange(w, word(number_of(w), TAKEN), SeqCst, SeqCst).ok().map(|_| (number_of(w), code))
}

/// The component answers request `number`, which it took, with `result`.
pub fn complete(state: &AtomicU64, result_word: &AtomicU64, number: u64, result: u64) {
    result_word.store(result, SeqCst);
    // Last: whoever asked takes the result as there from here on.
    state.store(word(number, DONE), SeqCst);
}

/// The result of request `number`, once it was answered.
pub fn answer(state: &AtomicU64, result_word: &AtomicU64, number: u64) -> Option<u64> {
    (state.load(SeqCst) == word(number, DONE)).then(|| result_word.load(SeqCst))
}

/// What became of a request its requester tried to take back.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Withdrawn {
    /// Taken back: it will never be done.
    Yes,
    /// The component took it: it is being done, and will be answered.
    Taken,
    /// It was answered meanwhile: this is the result.
    Answered(u64),
}

/// The requester takes request `number` back, unless the component took it.
pub fn withdraw(state: &AtomicU64, result_word: &AtomicU64, number: u64) -> Withdrawn {
    match state.compare_exchange(word(number, POSTED), word(number, WITHDRAWN), SeqCst, SeqCst) {
        Ok(_) => Withdrawn::Yes,
        Err(w) if w == word(number, DONE) => Withdrawn::Answered(result_word.load(SeqCst)),
        // Taken (or, which cannot be with one requester at a time, anything else: it is not
        // the requester's any more).
        Err(_) => Withdrawn::Taken,
    }
}

#[cfg(all(test, not(loom)))]
mod tests {
    use super::*;

    fn words() -> (AtomicU64, AtomicU64, AtomicU64) {
        (AtomicU64::new(0), AtomicU64::new(0), AtomicU64::new(0))
    }

    #[test]
    fn asked_taken_answered() {
        let (state, code, result) = words();
        assert_eq!(take(&state, &code), None, "nothing asked");
        let n = next(&state).unwrap();
        assert_eq!(n, 1);
        post(&state, &code, n, 7);
        assert_eq!(answer(&state, &result, n), None);
        assert_eq!(next(&state), None, "never over one posted");
        assert_eq!(take(&state, &code), Some((1, 7)));
        assert_eq!(take(&state, &code), None, "taken once");
        assert_eq!(next(&state), None, "never over one being done");
        assert_eq!(withdraw(&state, &result, n), Withdrawn::Taken);
        complete(&state, &result, n, 14);
        assert_eq!(answer(&state, &result, n), Some(14));
        assert_eq!(next(&state), Some(2));
    }

    // Verifies SR-19.
    #[test]
    fn withdrawn_before_it_was_taken_is_never_done() {
        let (state, code, result) = words();
        post(&state, &code, 1, 7);
        assert_eq!(withdraw(&state, &result, 1), Withdrawn::Yes);
        assert_eq!(take(&state, &code), None);
        assert_eq!(answer(&state, &result, 1), None);
        assert_eq!(next(&state), Some(2), "a new one may follow");
        // Answered before the requester looked back: the result.
        post(&state, &code, 2, 9);
        let (n, c) = take(&state, &code).unwrap();
        complete(&state, &result, n, c + 1);
        assert_eq!(withdraw(&state, &result, 2), Withdrawn::Answered(10));
    }

    #[test]
    fn words_hold_number_and_phase() {
        for (n, p) in [(0, DONE), (1, POSTED), (u64::MAX >> 2, WITHDRAWN), (12345, TAKEN)] {
            assert_eq!((number_of(word(n, p)), phase_of(word(n, p))), (n, p));
        }
    }
}
