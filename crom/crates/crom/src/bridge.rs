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

//! A cycle whose step is made by someone that is not a thread of CROM (D-120): JavaScript,
//! in the thread of Node. A thread of the core runs the cycle as any other (`begin` and
//! `end`, untouched: deadlines, real time, lockstep, relays, transitions), and when a step
//! or a transition is due it hands it over and waits for the answer. Whoever makes the step
//! takes the turns with [`Bridge::next`] (which waits: Node calls it away from its thread)
//! and answers with [`Bridge::done`] (which does not). No thread of CROM ever calls the code
//! of the step; a slow step only keeps waiting the thread of its own cycle, whose deadline
//! counts it.

use crate::run::{Begin, Cycle, Ports, RunReport, Stop, Tick, Transition};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

/// What is due: a step, a transition, or the end of the run.
#[derive(Debug, Clone, PartialEq)]
pub enum Turn {
    /// A step: make it, then [`Bridge::done`].
    Step(Tick),
    /// A transition of the life cycle: answer whether it is accepted with [`Bridge::done`].
    Transition(Transition),
    /// The run is over, and why.
    Stop(Stop),
    /// The cycle failed: why.
    Failed(String),
}

/// The answer to a turn.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reply {
    /// The step was made; `false` if it is the last one (it failed, or asked to stop): the
    /// run ends after it, and no other step is handed over.
    Stepped(bool),
    /// The transition is accepted, or not.
    Transition(bool),
}

/// The most stretches one step names in the trace ([`Bridge::trace_span`]).
pub const MAX_SPANS_PER_STEP: usize = 64;

#[derive(Default)]
struct State {
    // Handed over and not taken yet; the last one stays once the run is over.
    turn: Option<Turn>,
    reply: Option<Reply>,
    // Code for the transition failed (`crom_transition_fail` in the thread that answered).
    failed: Option<String>,
    report: Option<RunReport>,
    over: bool,
    // A step was handed over and is not answered yet.
    stepping: bool,
    // Stretches of that step, recorded by the thread of the cycle once it is answered.
    spans: Vec<(Box<str>, u64, u64)>,
}

struct Shared {
    state: Mutex<State>,
    changed: Condvar,
    end: Arc<AtomicBool>,
    // Rung when a turn is handed over and when the run is over, once someone watches.
    notifier: crate::notify::OnDemand,
}

impl Shared {
    fn state(&self) -> std::sync::MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    // Tells whoever takes the turns that one is there.
    fn handed(&self) {
        self.changed.notify_all();
        self.notifier.ring();
    }
}

/// A cycle run by a thread of the core, its steps made elsewhere.
pub struct Bridge {
    shared: Arc<Shared>,
    _worker: crom_shm::Worker,
}

impl Bridge {
    /// Runs `cycle` with `ports` in a thread of its own. The ports are used by that thread
    /// in `begin` and `end`, and by whoever makes the step only between [`Bridge::next`] and
    /// [`Bridge::done`]: never at the same time.
    pub fn start<P: Ports + Send + 'static>(mut cycle: Cycle, mut ports: P) -> Result<Bridge, crate::Error> {
        let end = Arc::new(AtomicBool::new(false));
        cycle.end_with(&end);
        let state = State { spans: Vec::with_capacity(MAX_SPANS_PER_STEP), ..State::default() };
        let notifier = crate::notify::OnDemand::default();
        let shared = Arc::new(Shared { state: Mutex::new(state), changed: Condvar::new(), end, notifier });
        let working = shared.clone();
        let worker = crom_shm::Worker::spawn("crom-bridge", move |_| {
            loop {
                let turn = match cycle.begin(&mut ports) {
                    Ok(Begin::Step(tick)) => Turn::Step(tick),
                    Ok(Begin::Transition(t)) => Turn::Transition(t),
                    Ok(Begin::Stop(stop)) => Turn::Stop(stop),
                    // Nothing for the step to do: a held cycle, a stage at rest.
                    Ok(Begin::Held(_) | Begin::Rest) => continue,
                    Err(e) => Turn::Failed(e.to_string()),
                };
                let last = matches!(turn, Turn::Stop(_) | Turn::Failed(_));
                let mut state = working.state();
                state.turn = Some(turn.clone());
                state.reply = None;
                if last {
                    state.report = Some(cycle.report());
                    state.over = true;
                    drop(state);
                    working.handed();
                    return;
                }
                drop(state);
                working.handed();
                // The answer, or the end asked meanwhile (then the step counts as failed and a
                // transition as refused).
                let mut state = working.state();
                let mut failed = None;
                let reply = loop {
                    if let Some(reply) = state.reply.take() {
                        failed = state.failed.take();
                        // The stretches the step named: in the trace of its cycle.
                        for (name, start, end) in state.spans.drain(..) {
                            cycle.trace_span(&name, start, end);
                        }
                        break reply;
                    }
                    if working.end.load(Ordering::SeqCst) {
                        state.turn = None;
                        state.stepping = false;
                        state.spans.clear();
                        break match turn {
                            Turn::Transition(_) => Reply::Transition(false),
                            _ => Reply::Stepped(false),
                        };
                    }
                    state = working
                        .changed
                        .wait_timeout(state, Duration::from_millis(100))
                        .unwrap_or_else(|e| e.into_inner())
                        .0;
                };
                drop(state);
                match reply {
                    Reply::Stepped(goes_on) => {
                        if !goes_on {
                            cycle.stop();
                        }
                        cycle.end(&mut ports);
                    }
                    Reply::Transition(accepted) => {
                        // Said in the thread that answered; the core takes it in this one.
                        if let Some(reason) = failed {
                            crate::group::fail_transition(&reason);
                        }
                        cycle.transition_done(accepted);
                    }
                }
            }
        })
        .map_err(crate::Error::Io)?;
        Ok(Bridge { shared, _worker: worker })
    }

    /// The next turn, waiting at most `timeout` (`None`: as long as it takes). Once the run
    /// is over, its end again and again. Never in the thread of a cycle of CROM.
    pub fn next(&self, timeout: Option<Duration>) -> Option<Turn> {
        let deadline = timeout.map(|t| Instant::now() + t);
        let mut state = self.shared.state();
        loop {
            if state.over {
                return state.turn.clone();
            }
            if let Some(turn) = state.turn.take() {
                state.stepping = matches!(turn, Turn::Step(_));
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

    /// A socket that becomes readable each time a turn is handed over and when the run is
    /// over, for code that must not wait inside a call (D-168): it reads it dry and takes the
    /// turn with [`Bridge::next`] and a timeout of zero. Given once; rung right away, for a
    /// turn handed over before. Close it after the bridge is gone.
    pub fn watch(&self) -> Result<std::os::fd::OwnedFd, crate::Error> {
        self.shared.notifier.watch()
    }

    /// Answers the turn taken last. Never waits. Code for a transition that failed says it
    /// first in this thread (`fail_transition`): the transition then fails, as in the cycle.
    pub fn done(&self, reply: Reply) {
        // A failure said in this thread for the transition (an exception), as if said there.
        let failed = if matches!(reply, Reply::Transition(_)) { crate::group::take_failed() } else { None };
        let mut state = self.shared.state();
        state.failed = failed;
        state.reply = Some(reply);
        state.stepping = false;
        drop(state);
        self.shared.changed.notify_all();
    }

    /// Names a stretch of the step in progress (between [`Bridge::next`] and
    /// [`Bridge::done`]) in the trace of the cycle, between two readings of
    /// [`crate::monotonic_now_ns`]: recorded once the step is answered. Refused outside a
    /// step, with an empty name, or past [`MAX_SPANS_PER_STEP`] in one step.
    pub fn trace_span(&self, name: &str, start_ns: u64, end_ns: u64) -> Result<(), crate::Error> {
        if name.is_empty() {
            return Err(crate::Error::Argument("the name of a span is empty".to_string()));
        }
        let mut state = self.shared.state();
        if !state.stepping {
            return Err(crate::Error::Argument(format!("span '{name}': only inside a step")));
        }
        if state.spans.len() >= MAX_SPANS_PER_STEP {
            return Err(crate::Error::Argument(format!(
                "span '{name}': more than {MAX_SPANS_PER_STEP} stretches in one step"
            )));
        }
        state.spans.push((name.into(), start_ns, end_ns.max(start_ns)));
        Ok(())
    }

    /// Ends the run: [`Bridge::next`] then gives its end.
    pub fn stop(&self) {
        self.shared.end.store(true, Ordering::SeqCst);
        self.shared.changed.notify_all();
    }

    /// What the cycles did, once the run is over.
    pub fn report(&self) -> Option<RunReport> {
        self.shared.state().report.clone()
    }
}

impl Drop for Bridge {
    fn drop(&mut self) {
        // The thread ends at its next turn; the worker waits for it.
        self.stop();
    }
}
