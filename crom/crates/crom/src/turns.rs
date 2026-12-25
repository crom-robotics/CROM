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

//! Turns of a run whose code is not called by the threads of CROM (D-161): JavaScript, in
//! the thread of Node. The activities and the life cycle run in the core as any other; when
//! a step or a transition is due, the thread of its activity (or the one that drives the
//! life cycle) hands it over here, under the id of who it is, and waits for the answer.
//! Whoever makes the steps takes the turns of all of them, one at a time, with
//! [`Turns::next`] (which waits: Node calls it away from its thread) and answers each with
//! [`Turns::done`] (which does not). A slow step keeps only its own activity waiting. The
//! run itself is made by [`Turns::run`], which ends the turns when it is over.

use std::collections::VecDeque;
use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use std::time::{Duration, Instant};

/// What is due, handed over under the id of whoever waits for it.
#[derive(Debug, Clone, PartialEq)]
pub enum Due<T> {
    /// A step: make it, then [`Turns::done`].
    Step(T),
    /// A transition of the life cycle: answer whether it is accepted.
    Transition(crate::Transition),
}

/// A turn: whose it is (the id given when its code was handed over) and what is due.
#[derive(Debug, Clone, PartialEq)]
pub struct Turn<T> {
    /// Whose turn it is.
    pub id: u64,
    /// What is due.
    pub due: Due<T>,
}

/// The answer to a turn.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Answer {
    /// The step was made, or the transition accepted.
    pub ok: bool,
    /// The step asked to stop the run.
    pub stop: bool,
    /// Not made, and why: a failure that ends the run (a transition, too), not a refusal.
    pub failed: Option<String>,
}

/// The most stretches one step names in the trace ([`Turns::trace_span`]).
pub const MAX_SPANS_PER_STEP: usize = 64;

// One turn handed over and not answered yet.
struct Waiting {
    id: u64,
    taken: bool,
    answer: Option<Answer>,
    spans: Vec<(Box<str>, u64, u64)>,
}

struct State<T> {
    // Handed over and not taken yet, oldest first.
    queue: VecDeque<Turn<T>>,
    waiting: Vec<Waiting>,
    over: bool,
}

struct Shared<T> {
    state: Mutex<State<T>>,
    changed: Condvar,
}

/// The turns of one run: copies are the same.
pub struct Turns<T> {
    shared: Arc<Shared<T>>,
}

impl<T> Clone for Turns<T> {
    fn clone(&self) -> Self {
        Turns { shared: self.shared.clone() }
    }
}

impl<T: Clone> Default for Turns<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Clone> Turns<T> {
    /// None handed over yet.
    pub fn new() -> Self {
        let state = State { queue: VecDeque::new(), waiting: Vec::new(), over: false };
        Turns { shared: Arc::new(Shared { state: Mutex::new(state), changed: Condvar::new() }) }
    }

    fn state(&self) -> MutexGuard<'_, State<T>> {
        self.shared.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Hands `due` over under `id` and waits for its answer, and gives the stretches the step
    /// named: called by a thread of the core. Once the turns are over (or if `id` already
    /// waits) the answer is no: a step failed, a transition refused.
    pub fn take(&self, id: u64, due: Due<T>) -> (Answer, Vec<(Box<str>, u64, u64)>) {
        let refused = (Answer::default(), Vec::new());
        let mut state = self.state();
        if state.over || state.waiting.iter().any(|w| w.id == id) {
            return refused;
        }
        state.waiting.push(Waiting { id, taken: false, answer: None, spans: Vec::new() });
        state.queue.push_back(Turn { id, due });
        drop(state);
        self.shared.changed.notify_all();
        let mut state = self.state();
        loop {
            let at = state.waiting.iter().position(|w| w.id == id);
            match at {
                Some(at) if state.waiting[at].answer.is_some() => {
                    let done = state.waiting.swap_remove(at);
                    return (done.answer.unwrap_or_default(), done.spans);
                }
                Some(_) if !state.over => {}
                // Over meanwhile: refused, and forgotten.
                _ => {
                    state.waiting.retain(|w| w.id != id);
                    state.queue.retain(|t| t.id != id);
                    return refused;
                }
            }
            state = self
                .shared
                .changed
                .wait_timeout(state, Duration::from_millis(100))
                .unwrap_or_else(|e| e.into_inner())
                .0;
        }
    }

    /// The next turn, waiting at most `timeout` (`None`: as long as it takes); `None` if none
    /// came in time or the turns are over (see [`Turns::over`]). Never in a thread of CROM.
    pub fn next(&self, timeout: Option<Duration>) -> Option<Turn<T>> {
        let deadline = timeout.map(|t| Instant::now() + t);
        let mut state = self.state();
        loop {
            if state.over {
                return None;
            }
            if let Some(turn) = state.queue.pop_front() {
                if let Some(w) = state.waiting.iter_mut().find(|w| w.id == turn.id) {
                    w.taken = true;
                }
                return Some(turn);
            }
            let left = match deadline {
                Some(d) => d.saturating_duration_since(Instant::now()),
                None => Duration::from_millis(500),
            };
            if left.is_zero() {
                return None;
            }
            state = self.shared.changed.wait_timeout(state, left).unwrap_or_else(|e| e.into_inner()).0;
        }
    }

    /// Answers the turn of `id` that was taken. Never waits; `false` if none is.
    pub fn done(&self, id: u64, answer: Answer) -> bool {
        let mut state = self.state();
        let Some(w) = state.waiting.iter_mut().find(|w| w.id == id && w.taken && w.answer.is_none()) else {
            return false;
        };
        w.answer = Some(answer);
        drop(state);
        self.shared.changed.notify_all();
        true
    }

    /// Names a stretch of the step of `id` in progress (taken, not answered) between two
    /// readings of [`crate::monotonic_now_ns`]: recorded in the trace of its cycle once it is
    /// answered. Refused outside such a step, with an empty name, or past
    /// [`MAX_SPANS_PER_STEP`] in one step.
    pub fn trace_span(&self, id: u64, name: &str, start_ns: u64, end_ns: u64) -> Result<(), crate::Error> {
        if name.is_empty() {
            return Err(crate::Error::Argument("the name of a span is empty".to_string()));
        }
        let mut state = self.state();
        let step = state.waiting.iter_mut().find(|w| w.id == id && w.taken && w.answer.is_none());
        let Some(w) = step else {
            return Err(crate::Error::Argument(format!("span '{name}': only inside a step")));
        };
        if w.spans.len() >= MAX_SPANS_PER_STEP {
            return Err(crate::Error::Argument(format!(
                "span '{name}': more than {MAX_SPANS_PER_STEP} stretches in one step"
            )));
        }
        w.spans.push((name.into(), start_ns, end_ns.max(start_ns)));
        Ok(())
    }

    /// Makes the run whose turns these are, `run`, in a thread of CROM (with the stack the
    /// core's threads have: the caller's may be small) and waits for it; the turns end once it
    /// is over, however it ended (returned, panicked, or its thread could not be made), so
    /// nothing is left waiting on [`Turns::next`] or [`Turns::take`] (D-168).
    pub fn run<R: Send>(&self, run: impl FnOnce() -> R + Send) -> Result<R, crate::Error> {
        // Ends the turns on every way out of here.
        struct Ends<'a, T: Clone>(&'a Turns<T>);
        impl<T: Clone> Drop for Ends<'_, T> {
            fn drop(&mut self) {
                self.0.end();
            }
        }
        let _ends = Ends(self);
        std::thread::scope(|scope| {
            let thread = crate::Worker::scoped(scope, "crom-run", run).map_err(crate::Error::Io)?;
            thread.join().map_err(|panic| {
                crate::Error::Argument(format!("the run: {}", crate::group::panic_text(panic.as_ref())))
            })
        })
    }

    /// Ends the turns: what waits is refused, [`Turns::next`] gives nothing more.
    pub fn end(&self) {
        self.state().over = true;
        self.shared.changed.notify_all();
    }

    /// Whether the turns are over.
    pub fn over(&self) -> bool {
        self.state().over
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn turns_of_two_are_taken_in_order_and_each_answer_goes_to_its_own() {
        let turns: Turns<u32> = Turns::new();
        let (a, b) = (turns.clone(), turns.clone());
        let first = std::thread::spawn(move || a.take(1, Due::Step(10)));
        while turns.state().queue.is_empty() {
            std::thread::yield_now();
        }
        let second = std::thread::spawn(move || b.take(2, Due::Transition(crate::Transition::Activate)));
        let one = turns.next(Some(Duration::from_secs(5))).unwrap();
        assert_eq!(one, Turn { id: 1, due: Due::Step(10) });
        turns.trace_span(1, "work", 5, 3).unwrap();
        assert!(turns.trace_span(2, "early", 1, 2).is_err(), "not taken yet");
        let two = turns.next(Some(Duration::from_secs(5))).unwrap();
        assert_eq!(two.id, 2);
        assert!(turns.done(2, Answer::default()));
        assert!(turns.done(1, Answer { ok: true, stop: true, failed: None }));
        assert!(!turns.done(1, Answer { ok: true, stop: false, failed: None }), "answered once");
        assert_eq!(first.join().unwrap(), (Answer { ok: true, stop: true, failed: None }, vec![("work".into(), 5, 5)]));
        assert_eq!(second.join().unwrap().0, Answer::default());
        assert!(turns.next(Some(Duration::from_millis(10))).is_none());
    }

    // The run is made once, in a thread of CROM, and the turns are over when `run` returns,
    // whatever its end: nobody is left waiting on next (the TypeScript hang of 2026-12-25).
    #[test]
    fn a_run_ends_its_turns_however_it_ends() {
        for _ in 0..200 {
            let turns: Turns<u32> = Turns::new();
            let made = std::sync::atomic::AtomicU32::new(0);
            let ran = turns.run(|| {
                made.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                std::thread::current().name().map(str::to_string)
            });
            assert_eq!(ran.unwrap().as_deref(), Some("crom-run"));
            assert_eq!(made.load(std::sync::atomic::Ordering::SeqCst), 1, "made once");
            assert!(turns.over() && turns.next(None).is_none());
        }
        let turns: Turns<u32> = Turns::new();
        let panicked = turns.run(|| -> u32 { panic!("the camera is gone") });
        assert!(panicked.unwrap_err().to_string().contains("the camera is gone"));
        assert!(turns.over(), "over after a panic too");
    }

    // Whoever takes the turns gets each step of the run and then the end, not a wait for ever;
    // a step handed over once the run ended is refused.
    #[test]
    fn the_taker_of_a_run_gets_its_steps_and_then_its_end() {
        let turns: Turns<u32> = Turns::new();
        let taker = turns.clone();
        let took = std::thread::spawn(move || {
            let mut seen = Vec::new();
            while let Some(turn) = taker.next(None) {
                seen.push(turn.id);
                assert!(taker.done(turn.id, Answer { ok: true, stop: false, failed: None }));
            }
            seen
        });
        let inner = turns.clone();
        let steps = turns.run(move || (0..50).filter(|i| inner.take(1, Due::Step(*i)).0.ok).count()).unwrap();
        assert_eq!(steps, 50);
        assert_eq!(took.join().unwrap(), vec![1; 50]);
        assert_eq!(turns.take(1, Due::Step(0)).0, Answer::default(), "refused once over");
    }

    #[test]
    fn ended_turns_refuse_what_waits_and_what_comes() {
        let turns: Turns<u32> = Turns::new();
        let t = turns.clone();
        let waiting = std::thread::spawn(move || t.take(7, Due::Step(1)));
        while turns.state().queue.is_empty() {
            std::thread::yield_now();
        }
        turns.end();
        assert_eq!(waiting.join().unwrap().0, Answer::default());
        assert_eq!(turns.take(8, Due::Step(2)).0, Answer::default());
        assert!(turns.over() && turns.next(None).is_none());
        assert!(turns.trace_span(7, "", 0, 0).is_err());
        let fresh: Turns<u32> = Turns::default();
        let f = fresh.clone();
        let twice = std::thread::spawn(move || f.take(3, Due::Step(0)));
        while fresh.state().queue.is_empty() {
            std::thread::yield_now();
        }
        assert!(!fresh.take(3, Due::Step(0)).0.ok, "an id waits once");
        let turn = fresh.next(Some(Duration::from_secs(5))).unwrap();
        for _ in 0..MAX_SPANS_PER_STEP {
            fresh.trace_span(turn.id, "s", 0, 1).unwrap();
        }
        assert!(fresh.trace_span(turn.id, "s", 0, 1).is_err());
        assert!(fresh.done(turn.id, Answer { ok: true, stop: false, failed: None }));
        assert_eq!(twice.join().unwrap().1.len(), MAX_SPANS_PER_STEP);
    }
}
