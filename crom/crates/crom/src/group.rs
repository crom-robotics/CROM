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

//! The life cycle of a component and of the components that follow it: one state, and
//! the code each of them runs for its transitions, in their order.

use crate::run::{State, Transition};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

/// Code a follower runs for a transition of its group: whether it accepts it.
pub(crate) type Hook = Box<dyn FnMut(Transition) -> bool + Send>;

struct Member {
    id: u64,
    name: String,
    hook: Hook,
}

/// One life cycle: where the group is, its steps in progress and its followers' code.
pub(crate) struct Life {
    state: AtomicU64,
    // The state the run in progress takes it to first (D-183): what a chain of that run waits
    // for before its cycles begin.
    start: AtomicU64,
    // The run that drives it has not taken it to that state yet: no step enters, whatever
    // state an earlier run left it in.
    starting: std::sync::atomic::AtomicBool,
    // Steps of the group in progress, in any thread: going down waits for them.
    steps: AtomicU64,
    // Asked by whoever drives the group for something no step may overlap (a change of
    // parameters): steps that would start now are held instead, and never wait (D-87).
    barrier: AtomicU64,
    // Cycles that drive the life cycle of the group (a main cycle of its leader, a stage of
    // it): a transition by hand is only made without them, or in their work between cycles.
    drivers: AtomicU64,
    // Moved by hand since a run last took it: the next run goes on from where it is.
    moved: std::sync::atomic::AtomicBool,
    // The followers with code for the transitions, in the order they followed.
    members: Mutex<Vec<Member>>,
    // The parameters of its followers: the leader serves those of a follower that has no
    // main cycle to serve them (all its cycles are stages or activities with a name).
    followers: Mutex<Vec<std::sync::Weak<crate::param::ParamShared>>>,
    // Followers dropped by code for a transition, while their group held its members:
    // never called again, and taken out once the transition is over.
    gone: Mutex<Vec<u64>>,
    // The first code for a transition that failed, and why: the run of whoever drives the
    // group ends with it (`take_failure`).
    failure: Mutex<Option<String>>,
    // Finalized by an error processing that did not recover it, and why: nothing makes it
    // work again, it is made anew (ROS 2's ErrorProcessing).
    broken: Mutex<Option<String>>,
    // How many times the group became active: the rates a stage asks for are asked again.
    activations: AtomicU64,
    // Work to do with no step of the group in progress (D-147), and whether there is any.
    work: Mutex<std::collections::VecDeque<QuietWork>>,
    has_work: std::sync::atomic::AtomicBool,
    // The thread that does that work while a run drives the group, and the one that holds
    // its steps out for a transition now (`this_thread`, 0 for none, D-180).
    worker: AtomicUsize,
    holder: AtomicUsize,
    next_id: AtomicU64,
    teller: crate::report::Teller,
    // A reaction of a cycle that follows (an activity), for the cycle that drives the life
    // cycle to make (D-174): Error before Deactivate.
    reaction: Mutex<Option<Transition>>,
}

impl std::fmt::Debug for Life {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Life").field("state", &self.state()).field("members", &self.members().len()).finish()
    }
}

/// A transition that was made: from which state and to which.
pub(crate) type Made = (Transition, State, State);

/// Work to do with no step of a group in progress (D-147): code of the transitions of the
/// component that asked for it (D-180).
pub(crate) struct QuietWork {
    // The component that asked: its work uses what its cycles use, as its transitions do.
    who: String,
    code: Box<dyn FnOnce() -> Result<(), crate::Error> + Send>,
    // Someone waits for it (`in_quiet`): told by its own ticket if it is never done.
    waited: bool,
}

impl QuietWork {
    pub(crate) fn new(who: String, code: Box<dyn FnOnce() -> Result<(), crate::Error> + Send>) -> Self {
        QuietWork { who, code, waited: false }
    }
}

// The work of a group in progress in a thread, and the transitions it made.
struct Quiet {
    life: usize,
    made: Vec<Made>,
}

thread_local! {
    static QUIET: std::cell::RefCell<Option<Quiet>> = const { std::cell::RefCell::new(None) };
    // The group whose steps this thread holds out now (quiet work, a change of parameters).
    static HELD: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    // The group whose step this thread runs now, 0 for none.
    static STEP_OF: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    // Its address tells this thread from the others that live.
    static THREAD: u8 = const { 0 };
}

// What tells this thread from the others that live (never 0).
fn this_thread() -> usize {
    THREAD.with(|t| t as *const u8 as usize)
}

// Marks this thread as holding the steps of a group out, until it is dropped.
struct Held(usize);

impl Held {
    fn new(life: usize) -> Self {
        Held(HELD.with(|held| held.replace(life)))
    }
}

impl Drop for Held {
    fn drop(&mut self) {
        HELD.with(|held| held.set(self.0));
    }
}

/// The step of a group this thread ran before the one that begins, for [`step_ended`].
pub(crate) fn step_began(life: &Life) -> usize {
    STEP_OF.with(|step| step.replace(life.mark()))
}

/// The step that [`step_began`] marked ended: the thread is back in `before`.
pub(crate) fn step_ended(before: usize) {
    STEP_OF.with(|step| step.set(before));
}

// Where a work waited for is (D-180).
enum Turn<R> {
    Waiting(Box<dyn FnOnce() -> Result<R, crate::Error> + Send>),
    Running,
    Done(std::thread::Result<Result<R, crate::Error>>),
    // The run ended, or its caller stopped waiting, before it ran: it never will.
    Gone,
}

// A work and whoever waits for it.
struct Asked<R> {
    turn: Mutex<Turn<R>>,
    done: std::sync::Condvar,
}

impl<R> Asked<R> {
    fn turn(&self) -> MutexGuard<'_, Turn<R>> {
        self.turn.lock().unwrap_or_else(|e| e.into_inner())
    }

    // Takes the work out if it has not started: it will not run.
    fn take_waiting(turn: &mut Turn<R>) -> Option<Box<dyn FnOnce() -> Result<R, crate::Error> + Send>> {
        match std::mem::replace(turn, Turn::Gone) {
            Turn::Waiting(code) => Some(code),
            other => {
                *turn = other;
                None
            }
        }
    }
}

// What the queue holds of a work waited for: dropped before it ran, its waiter is told.
struct Ticket<R>(Arc<Asked<R>>);

impl<R> Ticket<R> {
    // Runs the work if it still waits; its panic too goes to the waiter.
    fn run(self) {
        let code = {
            let mut turn = self.0.turn();
            match std::mem::replace(&mut *turn, Turn::Running) {
                Turn::Waiting(code) => code,
                other => {
                    *turn = other;
                    return;
                }
            }
        };
        let done = catch_unwind(AssertUnwindSafe(code));
        *self.0.turn() = Turn::Done(done);
        self.0.done.notify_all();
    }
}

impl<R> Drop for Ticket<R> {
    fn drop(&mut self) {
        let code = Asked::take_waiting(&mut self.0.turn());
        if code.is_some() {
            self.0.done.notify_all();
        }
        // Dropped without the lock: it is code of the program.
        drop(code);
    }
}

/// Whether a step may start ([`Life::enter_step`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Entry {
    /// It started: counted in until it ends.
    Entered,
    /// The group is not active.
    Inactive,
    /// Something no step may overlap is under way: this cycle is held.
    Barrier,
}

/// The transition that undoes one made going up.
pub(crate) fn undo(transition: Transition) -> Option<Transition> {
    match transition {
        Transition::Configure => Some(Transition::Cleanup),
        Transition::Activate => Some(Transition::Deactivate),
        _ => None,
    }
}

/// Whether a transition takes the group down: everybody makes it, whoever refuses.
pub(crate) fn goes_down(transition: Transition) -> bool {
    undo(transition).is_none()
}

thread_local! {
    // Code for a transition is running in this thread: its group is busy with it.
    static IN_HOOK: std::cell::Cell<u32> = const { std::cell::Cell::new(0) };
}

/// Whether this thread is running code for a transition of a group.
pub(crate) fn in_hook() -> bool {
    IN_HOOK.with(std::cell::Cell::get) > 0
}

// Marks this thread as running code for a transition, until it is dropped.
struct InHook;

impl InHook {
    fn new() -> Self {
        IN_HOOK.with(|n| n.set(n.get() + 1));
        InHook
    }
}

impl Drop for InHook {
    fn drop(&mut self) {
        IN_HOOK.with(|n| n.set(n.get().saturating_sub(1)));
    }
}

thread_local! {
    // The code for the transition in progress in this thread failed (an exception of
    // another language, said with `fail_transition`): why.
    static FAILED: std::cell::RefCell<Option<String>> = const { std::cell::RefCell::new(None) };
}

/// Says that the code for the transition in progress in this thread failed, instead of
/// refusing it: an exception in another language. As a panic or an error, the transition is
/// not made, the component goes through the error processing of ROS 2, and the run of
/// whoever drives it ends with this error. For the bindings (`crom_transition_fail`).
#[doc(hidden)]
pub fn fail_transition(reason: &str) {
    FAILED.with(|failed| {
        failed.borrow_mut().get_or_insert_with(|| reason.to_string());
    });
}

/// What code for a transition answers with when it refuses it (D-136): the component stays in
/// the state it was in, and whoever asked is told why. Any other error of that code is a
/// failure, as a panic is: the transition is not made, the component goes through the error
/// processing of ROS 2 ([`crate::Transition::Error`]: accepted, unconfigured; refused or
/// failed, finalized, to be made anew) and the run that drives it ends with that error.
///
/// ```ignore
/// Event::Transition(Transition::Activate) if too_hot => Err(crom::refuse("still too hot")),
/// ```
pub fn refuse(why: impl Into<String>) -> crate::Error {
    crate::Error::Refused(why.into())
}

// What code for a transition said, as the core takes it (D-136): done, refused, or failed
// (a failure is a refusal kept to end the run, as `fail_transition` keeps it).
pub(crate) fn answer(result: Result<(), crate::Error>) -> bool {
    match result {
        Ok(()) => true,
        Err(crate::Error::Refused(_)) => false,
        Err(e) => {
            fail_transition(&e.to_string());
            false
        }
    }
}

// Runs code for a transition of whoever drives a life cycle, as the core takes its answer: a
// panic is a failure, as an error or `fail_transition` is, kept for `Cycle::transition_done`.
pub(crate) fn run_code(code: impl FnOnce() -> Result<(), crate::Error>) -> bool {
    match outcome(|| answer(code())) {
        Ok(accepted) => accepted,
        Err(reason) => {
            fail_transition(&reason);
            false
        }
    }
}

// What `fail_transition` said in this thread, taken.
pub(crate) fn take_failed() -> Option<String> {
    FAILED.with(|failed| failed.borrow_mut().take())
}

// Why a panic happened, as text.
pub(crate) fn panic_text(panic: &(dyn std::any::Any + Send)) -> String {
    match (panic.downcast_ref::<&str>(), panic.downcast_ref::<String>()) {
        (Some(text), _) => format!("it panicked: {text}"),
        (_, Some(text)) => format!("it panicked: {text}"),
        _ => "it panicked".to_string(),
    }
}

// Runs code for a transition: whether it accepts it, or why it failed (a panic, or
// `fail_transition`). A failure is never an acceptance.
fn outcome(code: impl FnOnce() -> bool) -> Result<bool, String> {
    let _busy = InHook::new();
    // What another call left unsaid is not this one's.
    let _ = take_failed();
    match catch_unwind(AssertUnwindSafe(code)) {
        Ok(accepted) => match take_failed() {
            Some(reason) => Err(reason),
            None => Ok(accepted),
        },
        Err(panic) => {
            let _ = take_failed();
            Err(panic_text(panic.as_ref()))
        }
    }
}

impl Life {
    pub(crate) fn new(teller: crate::report::Teller) -> Self {
        Life {
            teller,
            state: AtomicU64::new(State::Unconfigured as u64),
            start: AtomicU64::new(State::Active as u64),
            starting: std::sync::atomic::AtomicBool::new(false),
            steps: AtomicU64::new(0),
            barrier: AtomicU64::new(0),
            drivers: AtomicU64::new(0),
            moved: std::sync::atomic::AtomicBool::new(false),
            members: Mutex::new(Vec::new()),
            followers: Mutex::new(Vec::new()),
            gone: Mutex::new(Vec::new()),
            failure: Mutex::new(None),
            broken: Mutex::new(None),
            activations: AtomicU64::new(0),
            work: Mutex::new(std::collections::VecDeque::new()),
            has_work: std::sync::atomic::AtomicBool::new(false),
            worker: AtomicUsize::new(0),
            holder: AtomicUsize::new(0),
            next_id: AtomicU64::new(1),
            reaction: Mutex::new(None),
        }
    }

    // A cycle that follows asks for `reaction` (D-174); the more serious one is kept.
    pub(crate) fn post_reaction(&self, reaction: Transition) {
        let mut posted = self.reaction.lock().unwrap_or_else(|e| e.into_inner());
        if posted.is_none() || reaction == Transition::Error {
            *posted = Some(reaction);
        }
    }

    // The reaction a cycle that follows asked for, for the cycle that drives.
    pub(crate) fn take_reaction(&self) -> Option<Transition> {
        self.reaction.lock().unwrap_or_else(|e| e.into_inner()).take()
    }

    // Told as the core tells it (crate::report): the group cannot wait for a logger.
    fn report(&self, who: &str, text: &str) {
        self.teller.tell(crate::blackbox::Kind::Lifecycle, crate::Level::Error, who, crate::io::now_ns(), text);
    }

    // Runs a follower's code: a refusal is `false`; a failure is a refusal that is kept.
    fn call(&self, member: &mut Member, transition: Transition) -> bool {
        // Its code uses what the cycles of its own component use (8.9).
        let _in = crate::activity::InTransitions::enter(&member.name);
        match outcome(|| (member.hook)(transition)) {
            Ok(accepted) => accepted,
            Err(reason) => {
                self.fail(&member.name, transition, &reason);
                false
            }
        }
    }

    // Keeps the first failure of code for a transition, and says it.
    pub(crate) fn fail(&self, who: &str, transition: Transition, reason: &str) {
        let text = format!("its code for {} failed: {reason}", transition.name());
        self.report(who, &text);
        let mut failure = self.failure.lock().unwrap_or_else(|e| e.into_inner());
        failure.get_or_insert_with(|| format!("{who}: {text}"));
    }

    /// The first code for a transition of the group that failed, taken.
    pub(crate) fn take_failure(&self) -> Option<String> {
        self.failure.lock().unwrap_or_else(|e| e.into_inner()).take()
    }

    // Keeps `reason` as the first failure, taken out a moment before.
    fn keep_failure(&self, reason: String) {
        self.failure.lock().unwrap_or_else(|e| e.into_inner()).get_or_insert(reason);
    }

    /// Whether a failure of code for a transition is kept, not taken.
    pub(crate) fn has_failure(&self) -> bool {
        self.failure.lock().unwrap_or_else(|e| e.into_inner()).is_some()
    }

    /// Finalized by an error processing that did not recover it: why, for good.
    pub(crate) fn break_for(&self, why: &str) {
        self.broken.lock().unwrap_or_else(|e| e.into_inner()).get_or_insert_with(|| why.to_string());
    }

    /// Why it cannot be used again, if its error processing did not recover it.
    pub(crate) fn broken(&self) -> Option<String> {
        self.broken.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    fn members(&self) -> MutexGuard<'_, Vec<Member>> {
        self.members.lock().unwrap_or_else(|e| e.into_inner())
    }

    pub(crate) fn state(&self) -> State {
        State::from_code(self.state.load(Ordering::SeqCst)).unwrap_or(State::Unconfigured)
    }

    /// The state the run in progress takes it to first (D-183).
    pub(crate) fn start(&self) -> State {
        State::from_code(self.start.load(Ordering::SeqCst)).unwrap_or(State::Active)
    }

    /// Said by the run that drives it, before it lets its threads go.
    pub(crate) fn set_start(&self, start: State) {
        self.start.store(start as u64, Ordering::SeqCst);
    }

    /// Whether the run that drives it is still taking it to its starting state: said by its
    /// driver before the threads of the run go, and when it got there (or gave up).
    pub(crate) fn set_starting(&self, starting: bool) {
        self.starting.store(starting, Ordering::SeqCst);
    }

    pub(crate) fn starting(&self) -> bool {
        self.starting.load(Ordering::SeqCst)
    }

    pub(crate) fn store(&self, state: State) {
        if state == State::Active {
            self.activations.fetch_add(1, Ordering::SeqCst);
        }
        self.state.store(state as u64, Ordering::SeqCst);
    }

    pub(crate) fn activations(&self) -> u64 {
        self.activations.load(Ordering::SeqCst)
    }

    /// Leaves work for whoever drives the group, to be done between steps. Never waits for it.
    pub(crate) fn when_quiet(&self, work: QuietWork) {
        let mut waiting = self.work.lock().unwrap_or_else(|e| e.into_inner());
        waiting.push_back(work);
        self.has_work.store(true, Ordering::SeqCst);
    }

    // Leaves work for the run that drives the group; given back while none does. Looked at
    // under the lock that `drop_work` takes after the last driver ended: none is left behind.
    fn when_quiet_if_driven(&self, work: QuietWork) -> Option<QuietWork> {
        let mut waiting = self.work.lock().unwrap_or_else(|e| e.into_inner());
        if !self.has_drivers() {
            return Some(work);
        }
        waiting.push_back(work);
        self.has_work.store(true, Ordering::SeqCst);
        None
    }

    /// Does `code` as quiet work of `who` and waits for it (D-180): what it returns, its
    /// error, or its panic. At once in this thread while no run drives the group, or when
    /// this thread already holds its steps out. `Closed` if the run ends before it ran;
    /// `Unanswered` if it did not start within `timeout`, and then it never runs. Begun, it
    /// is waited for to its end.
    pub(crate) fn in_quiet<R: Send + 'static>(
        &self,
        who: &str,
        code: impl FnOnce() -> Result<R, crate::Error> + Send + 'static,
        timeout: Duration,
    ) -> Result<R, crate::Error> {
        let refused = |what: &str| crate::Error::Activity { port: who.to_string(), what: what.to_string() };
        if timeout.is_zero() {
            return Err(crate::Error::Argument(format!("{who}: in_quiet with a timeout of zero")));
        }
        if STEP_OF.with(std::cell::Cell::get) == self.mark() {
            return Err(refused("in_quiet from a step of its own group would wait for itself: use when_quiet"));
        }
        // Its steps already held out by this thread (its own quiet work, code for its
        // transitions, a change of parameters): done now.
        let me = this_thread();
        let held = HELD.with(std::cell::Cell::get) == self.mark() || self.holder.load(Ordering::SeqCst) == me;
        let would_block = |what: &str| crate::Error::WouldBlock { name: who.to_string(), what: what.to_string() };
        if !held && self.has_drivers() && self.worker.load(Ordering::SeqCst) == me {
            // The thread that would do it is this one, busy here: it could never start.
            return Err(would_block(
                "in_quiet from the thread that does the work of its group, outside it (code of another group): it \
                 would never start; use when_quiet",
            ));
        }
        if !held && crate::run::in_step() {
            return Err(would_block("in_quiet waits: use when_quiet"));
        }
        let asked = Arc::new(Asked { turn: Mutex::new(Turn::Waiting(Box::new(code))), done: Default::default() });
        let ticket = Ticket(asked.clone());
        let work = QuietWork {
            who: who.to_string(),
            code: Box::new(move || {
                ticket.run();
                Ok(())
            }),
            waited: true,
        };
        let now = if held { Some(work) } else { self.when_quiet_if_driven(work) };
        if let Some(work) = now {
            // No run drives the group (before or after one there is no step to wait for), or
            // this thread holds its steps out.
            let _ = self.run_as(work);
        }
        let deadline = Instant::now().checked_add(timeout);
        let mut turn = asked.turn();
        loop {
            // Taken to look at it, and put back while it is still to come.
            match std::mem::replace(&mut *turn, Turn::Gone) {
                Turn::Done(done) => {
                    drop(turn);
                    return done.unwrap_or_else(|panic| std::panic::resume_unwind(panic));
                }
                Turn::Gone => {
                    return Err(crate::Error::Closed {
                        reason: format!("{who}: the run ended before its work in quiet was done"),
                    })
                }
                Turn::Running => {
                    *turn = Turn::Running;
                    turn = asked.done.wait(turn).unwrap_or_else(|e| e.into_inner());
                }
                Turn::Waiting(code) => {
                    let left = deadline.map(|d| d.saturating_duration_since(Instant::now()));
                    if left.is_some_and(|left| left.is_zero()) {
                        // Left gone: the run that comes to it does nothing.
                        drop(turn);
                        drop(code);
                        return Err(crate::Error::Unanswered {
                            name: who.to_string(),
                            reason: format!("its work in quiet did not start within {timeout:?}: it will not be done"),
                        });
                    }
                    *turn = Turn::Waiting(code);
                    turn = match left {
                        Some(left) => asked.done.wait_timeout(turn, left).unwrap_or_else(|e| e.into_inner()).0,
                        None => asked.done.wait(turn).unwrap_or_else(|e| e.into_inner()),
                    };
                }
            }
        }
    }

    // Runs quiet work in this thread, as code of the transitions of whoever asked for it.
    fn run_as(&self, work: QuietWork) -> Result<(), crate::Error> {
        let _in = crate::activity::InTransitions::enter(&work.who);
        (work.code)()
    }

    /// The next work to do, if any: one atomic load when there is none.
    pub(crate) fn take_work(&self) -> Option<QuietWork> {
        if !self.has_work.load(Ordering::SeqCst) {
            return None;
        }
        let mut waiting = self.work.lock().unwrap_or_else(|e| e.into_inner());
        let next = waiting.pop_front();
        self.has_work.store(!waiting.is_empty(), Ordering::SeqCst);
        next
    }

    /// Nobody drives the group any more: what was left to do is not kept for another run.
    /// Whoever waits for some is told; the rest is counted and said once.
    pub(crate) fn drop_work(&self, who: &str) {
        let left = std::mem::take(&mut *self.work.lock().unwrap_or_else(|e| e.into_inner()));
        self.has_work.store(false, Ordering::SeqCst);
        self.worker.store(0, Ordering::SeqCst);
        let untold = left.iter().filter(|work| !work.waited).count();
        // Dropped without the lock: it is code of the program.
        drop(left);
        if untold > 0 {
            let text = format!("the run ended with {untold} work(s) asked with when_quiet not done: dropped");
            self.teller.tell(crate::blackbox::Kind::Lifecycle, crate::Level::Warn, who, crate::io::now_ns(), &text);
        }
    }

    // What tells this group from another one in the marks of a thread.
    pub(crate) fn mark(&self) -> usize {
        std::ptr::addr_of!(*self) as usize
    }

    /// Whether this thread is doing work of this group with no step in progress.
    pub(crate) fn in_quiet_work(&self) -> bool {
        QUIET.with(|quiet| quiet.borrow().as_ref().is_some_and(|q| q.life == self.mark()))
    }

    /// Does `work`, with the steps of the group already held out by the caller: how it went,
    /// and the transitions it made, for whoever drives the group to tell them.
    pub(crate) fn do_work(&self, work: QuietWork) -> (Result<(), String>, Vec<Made>) {
        QUIET.with(|quiet| *quiet.borrow_mut() = Some(Quiet { life: self.mark(), made: Vec::new() }));
        let _held = Held::new(self.mark());
        // What another call left unsaid is not this one's.
        let _ = take_failed();
        let done = catch_unwind(AssertUnwindSafe(|| self.run_as(work)));
        // Said with `fail_transition` (the exception of another language), or as an error.
        let result = match (done, take_failed()) {
            (Err(panic), _) => Err(panic_text(panic.as_ref())),
            (_, Some(reason)) => Err(reason),
            (Ok(done), None) => done.map_err(|e| e.to_string()),
        };
        let made = QUIET.with(|quiet| quiet.borrow_mut().take()).map(|quiet| quiet.made).unwrap_or_default();
        (result, made)
    }

    // A transition made by the work in progress in this thread, if there is one.
    fn made_in_work(&self, transition: Transition, before: State, after: State) {
        QUIET.with(|quiet| {
            if let Some(quiet) = quiet.borrow_mut().as_mut().filter(|q| q.life == self.mark()) {
                quiet.made.push((transition, before, after));
            }
        });
    }

    /// Whether the group has followers with code for its transitions.
    /// A component follows this life cycle: its parameters, for whoever leads it to serve.
    pub(crate) fn followed_by(&self, params: &Arc<crate::param::ParamShared>) {
        self.followers.lock().unwrap_or_else(|e| e.into_inner()).push(Arc::downgrade(params));
    }

    /// Calls `serve` with the parameters of each follower that has no main cycle.
    pub(crate) fn each_follower_without_main_cycle(&self, serve: &mut dyn FnMut(&crate::param::ParamShared)) {
        let mut followers = self.followers.lock().unwrap_or_else(|e| e.into_inner());
        followers.retain(|follower| follower.strong_count() > 0);
        for follower in followers.iter() {
            if let Some(params) = follower.upgrade().filter(|params| !params.has_main_cycle()) {
                serve(&params);
            }
        }
    }

    pub(crate) fn has_members(&self) -> bool {
        !self.members().is_empty()
    }

    pub(crate) fn add(&self, name: &str, hook: Hook) -> u64 {
        let id = self.next_id.fetch_add(1, Ordering::SeqCst);
        self.members().push(Member { id, name: name.to_string(), hook });
        id
    }

    pub(crate) fn remove(&self, id: u64) {
        if in_hook() {
            // This thread may hold the members: the follower is left out, not waited for.
            self.gone.lock().unwrap_or_else(|e| e.into_inner()).push(id);
            return;
        }
        self.members().retain(|m| m.id != id);
    }

    fn is_gone(&self, id: u64) -> bool {
        self.gone.lock().unwrap_or_else(|e| e.into_inner()).contains(&id)
    }

    // Takes out the followers dropped during a transition.
    fn sweep(&self, members: &mut Vec<Member>) {
        let gone = std::mem::take(&mut *self.gone.lock().unwrap_or_else(|e| e.into_inner()));
        members.retain(|m| !gone.contains(&m.id));
    }

    pub(crate) fn driver_started(&self) {
        self.drivers.fetch_add(1, Ordering::SeqCst);
    }

    pub(crate) fn driver_ended(&self) {
        self.drivers.fetch_sub(1, Ordering::SeqCst);
    }

    /// Whether a cycle drives the life cycle of the group: transitions are asked of it.
    pub(crate) fn has_drivers(&self) -> bool {
        self.drivers.load(Ordering::SeqCst) > 0
    }

    /// A transition was made by hand with nothing driving the group.
    pub(crate) fn moved_by_hand(&self) {
        self.moved.store(true, Ordering::SeqCst);
    }

    /// Whether it was moved by hand since a run last took it, and it is taken now.
    pub(crate) fn take_moved(&self) -> bool {
        self.moved.swap(false, Ordering::SeqCst)
    }

    /// A step starts, if the group is active and nothing is under way that no step may
    /// overlap. Counted first and looked at after, so whoever asks for quiet either sees
    /// it or is seen by it.
    pub(crate) fn enter_step(&self) -> Entry {
        self.steps.fetch_add(1, Ordering::SeqCst);
        let refused = if self.state() != State::Active || self.starting() {
            Entry::Inactive
        } else if self.barrier.load(Ordering::SeqCst) > 0 {
            Entry::Barrier
        } else {
            return Entry::Entered;
        };
        self.steps.fetch_sub(1, Ordering::SeqCst);
        refused
    }

    /// Runs `work` with no step of the group in progress, in any thread: steps that would
    /// start meanwhile are held, not made to wait. The caller is not in a step of its own.
    pub(crate) fn quiet<R>(&self, who: &str, work: impl FnOnce() -> R) -> R {
        self.barrier.fetch_add(1, Ordering::SeqCst);
        self.wait_steps(who);
        let held = Held::new(self.mark());
        let result = work();
        drop(held);
        self.barrier.fetch_sub(1, Ordering::SeqCst);
        result
    }

    /// Asks for quiet until [`Life::release`]: what `quiet` does, for a transition that
    /// is handed to the caller and answered later.
    pub(crate) fn hold(&self, who: &str) {
        self.barrier.fetch_add(1, Ordering::SeqCst);
        self.wait_steps(who);
        self.holder.store(this_thread(), Ordering::SeqCst);
    }

    pub(crate) fn release(&self) {
        self.holder.store(0, Ordering::SeqCst);
        self.barrier.fetch_sub(1, Ordering::SeqCst);
    }

    /// This thread does the quiet work of the group while its run drives it (D-180).
    pub(crate) fn works_here(&self) {
        let me = this_thread();
        if self.worker.load(Ordering::Relaxed) != me {
            self.worker.store(me, Ordering::SeqCst);
        }
    }

    fn wait_steps(&self, who: &str) {
        let started = Instant::now();
        let mut said = false;
        while self.steps.load(Ordering::SeqCst) > 0 {
            if !said && started.elapsed() > Duration::from_secs(1) {
                said = true;
                self.report(who, "a step of the group has run for more than 1 s; its transition waits for it");
            }
            std::thread::sleep(Duration::from_micros(50));
        }
    }

    pub(crate) fn leave_step(&self) {
        self.steps.fetch_sub(1, Ordering::SeqCst);
    }

    /// Stops new steps and waits for those in progress, in any thread: no code for a
    /// transition runs while a step of the group does.
    pub(crate) fn quiesce(&self, who: &str) {
        if self.state() == State::Active {
            self.store(State::Inactive);
        }
        self.wait_steps(who);
    }

    /// The followers' part of a transition up, after the leader made its own: in their
    /// order, all or none. Who refused, with the ones done undone in reverse order.
    pub(crate) fn up(&self, transition: Transition) -> Result<(), String> {
        let mut members = self.members();
        let result = self.up_with(&mut members, transition);
        self.sweep(&mut members);
        result
    }

    fn up_with(&self, members: &mut [Member], transition: Transition) -> Result<(), String> {
        for i in 0..members.len() {
            if self.is_gone(members[i].id) || self.call(&mut members[i], transition) {
                continue;
            }
            let refused = members[i].name.clone();
            // A failure is not undone: the group goes to its error processing instead.
            if self.has_failure() {
                return Err(refused);
            }
            if let Some(back) = undo(transition) {
                for member in members[..i].iter_mut().rev() {
                    if !self.is_gone(member.id) && !self.call(member, back) {
                        self.report(&member.name, &format!("refused to {} while undoing", back.name()));
                    }
                }
            }
            return Err(refused);
        }
        Ok(())
    }

    /// The followers' part of a transition down, before the leader makes its own: no
    /// step of the group in progress, in reverse order, and everybody, whoever refuses.
    /// The ones that refused.
    pub(crate) fn down(&self, transition: Transition, leader: &str) -> Vec<String> {
        self.quiesce(leader);
        let mut members = self.members();
        let mut refused = Vec::new();
        for member in members.iter_mut().rev() {
            if !self.is_gone(member.id) && !self.call(member, transition) {
                self.report(&member.name, &format!("refused to {}; the group made it all the same", transition.name()));
                refused.push(member.name.clone());
            }
        }
        self.sweep(&mut members);
        refused
    }
}

/// A transition of a group made by hand, with no cycle of it running: the leader's code
/// (`leader`) and its followers', in their order. Whether it was made.
pub(crate) fn transition(
    life: &Life,
    name: &str,
    transition: Transition,
    leader: &mut dyn FnMut(Transition) -> bool,
) -> bool {
    let before = life.state();
    let Some(target) = transition.from(before) else { return false };
    let mut lead = |t: Transition| match outcome(|| leader(t)) {
        Ok(accepted) => accepted,
        Err(reason) => {
            life.fail(name, t, &reason);
            false
        }
    };
    if goes_down(transition) {
        life.down(transition, name);
        let made = lead(transition);
        if !made && !life.has_failure() {
            life.report(name, &format!("refused to {}; the group made it all the same", transition.name()));
        }
        if life.has_failure() && transition != Transition::Error {
            return error_processing(life, name, before, &mut lead);
        }
        let target = if transition == Transition::Error && !made { State::Finalized } else { target };
        settle(life, transition, before, target);
        return true;
    }
    if !lead(transition) {
        return life.has_failure() && error_processing(life, name, before, &mut lead);
    }
    if let Err(refused) = life.up(transition) {
        if life.has_failure() {
            return error_processing(life, name, before, &mut lead);
        }
        life.report(name, &format!("{refused} refused to {}: nobody made it", transition.name()));
        if let Some(back) = undo(transition) {
            lead(back);
        }
        return false;
    }
    settle(life, transition, before, target);
    true
}

// The group is where `transition` took it, said to the work in progress; finalized by an
// error processing that did not recover it, for good.
fn settle(life: &Life, transition: Transition, before: State, target: State) {
    if transition == Transition::Error && target == State::Finalized {
        life.break_for(&format!("its error processing did not recover it from {}", before.name()));
    }
    life.store(target);
    life.made_in_work(transition, before, target);
}

// Code for a transition failed: the error processing of ROS 2, as a fault (D-82). Everybody
// is told, the followers first; recovered by the leader's code, unconfigured, otherwise
// finalized for good. The transition asked for was not made.
fn error_processing(life: &Life, name: &str, before: State, lead: &mut dyn FnMut(Transition) -> bool) -> bool {
    // The failure that started it is what the caller is told; one of the error processing
    // itself (already said) means it did not recover.
    let first = life.take_failure();
    life.down(Transition::Error, name);
    let recovered = lead(Transition::Error) && life.take_failure().is_none();
    if let Some(first) = first {
        life.keep_failure(first);
    }
    let target = if recovered { State::Unconfigured } else { State::Finalized };
    settle(life, Transition::Error, before, target);
    false
}

#[cfg(test)]
mod in_quiet_tests {
    use super::*;
    use std::sync::atomic::AtomicBool;

    const LONG: Duration = Duration::from_secs(20);

    // Waits until the life holds work, as a run would find it between its cycles.
    fn queued(life: &Life) {
        let deadline = Instant::now() + LONG;
        while !life.has_work.load(Ordering::SeqCst) {
            assert!(Instant::now() < deadline, "the work was never queued");
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    // Work waited for that the end of its run leaves undone: Closed, never done later.
    #[test]
    fn work_left_at_the_end_of_the_run_is_closed_and_never_done() {
        let life = Arc::new(Life::new(Default::default()));
        life.driver_started();
        let ran = Arc::new(AtomicBool::new(false));
        let waiter = {
            let (life, ran) = (life.clone(), ran.clone());
            std::thread::spawn(move || {
                life.in_quiet(
                    "/c",
                    move || {
                        ran.store(true, Ordering::SeqCst);
                        Ok(())
                    },
                    LONG,
                )
            })
        };
        queued(&life);
        life.driver_ended();
        life.drop_work("/c");
        let closed = waiter.join().unwrap().unwrap_err();
        assert!(matches!(&closed, crate::Error::Closed { reason } if reason.contains("the run ended")), "{closed:?}");
        assert!(!ran.load(Ordering::SeqCst));
        assert!(life.take_work().is_none());
    }

    // Not started within its timeout: Unanswered, and the run that finds it later does not run it.
    #[test]
    fn work_that_did_not_start_in_time_is_never_done() {
        let life = Life::new(Default::default());
        life.driver_started();
        let ran = Arc::new(AtomicBool::new(false));
        let flag = ran.clone();
        let started = Instant::now();
        let late = life.in_quiet(
            "/c",
            move || {
                flag.store(true, Ordering::SeqCst);
                Ok(())
            },
            Duration::from_millis(30),
        );
        assert!(started.elapsed() >= Duration::from_millis(30));
        assert!(
            matches!(&late, Err(crate::Error::Unanswered { name, reason }) if name == "/c" && reason.contains("will not be done")),
            "{late:?}"
        );
        // The run comes to it now: nothing is done, and nothing fails.
        let work = life.take_work().expect("the ticket stays in the queue");
        let (result, made) = life.do_work(work);
        assert_eq!((result, made.len()), (Ok(()), 0));
        assert!(!ran.load(Ordering::SeqCst));
        life.driver_ended();
    }

    // Begun before its timeout, it is waited for to its end, and what it returns is given.
    #[test]
    fn work_begun_is_waited_for_to_its_end() {
        let life = Arc::new(Life::new(Default::default()));
        life.driver_started();
        let waiter = {
            let life = life.clone();
            std::thread::spawn(move || {
                life.in_quiet(
                    "/c",
                    || {
                        std::thread::sleep(Duration::from_millis(80));
                        Ok(7)
                    },
                    Duration::from_millis(40),
                )
            })
        };
        queued(&life);
        let work = life.take_work().unwrap();
        assert_eq!(life.do_work(work).0, Ok(()));
        assert_eq!(waiter.join().unwrap().unwrap(), 7);
        life.driver_ended();
    }

    // Its error and its panic are the caller's; the run that did it goes on.
    #[test]
    fn errors_and_panics_go_to_the_caller_not_to_the_run() {
        let life = Arc::new(Life::new(Default::default()));
        life.driver_started();
        let ask = |code: fn() -> Result<u8, crate::Error>| {
            let asker = life.clone();
            let waiter = std::thread::spawn(move || asker.in_quiet("/c", code, LONG));
            queued(&life);
            let work = life.take_work().unwrap();
            assert_eq!(life.do_work(work).0, Ok(()), "the run fails with work waited for");
            waiter.join()
        };
        let refused = ask(|| Err(crate::Error::Argument("no".into()))).unwrap();
        assert!(matches!(refused, Err(crate::Error::Argument(ref why)) if why == "no"), "{refused:?}");
        let panicked = ask(|| panic!("boom")).unwrap_err();
        assert_eq!(panicked.downcast_ref::<&str>(), Some(&"boom"));
        life.driver_ended();
    }

    // With no run, at once in the caller's thread; a timeout of zero is not one.
    #[test]
    fn with_no_run_it_runs_at_once_here() {
        let life = Life::new(Default::default());
        let here = std::thread::current().id();
        assert!(life.in_quiet("/c", move || Ok(std::thread::current().id() == here), LONG).unwrap());
        let zero = life.in_quiet("/c", || Ok(()), Duration::ZERO).unwrap_err();
        assert!(matches!(zero, crate::Error::Argument(_)), "{zero:?}");
        // Inside its own quiet work, at once too: the group is already held by this thread.
        life.driver_started();
        let life = Arc::new(life);
        let inner = life.clone();
        life.when_quiet(QuietWork::new("/c".into(), Box::new(move || inner.in_quiet("/c", || Ok(()), LONG))));
        let work = life.take_work().unwrap();
        assert_eq!(life.do_work(work).0, Ok(()));
        life.driver_ended();
    }

    // From the thread that does the work of the group, outside it: it could never start, so
    // it is refused at once. Holding the steps out for a transition: done at once, here.
    #[test]
    fn what_could_never_start_is_refused_at_once_and_a_held_group_is_done_here() {
        let life = Life::new(Default::default());
        life.driver_started();
        life.works_here();
        let asked = Instant::now();
        let refused = life.in_quiet("/c", || Ok(()), LONG).unwrap_err();
        assert!(
            matches!(refused, crate::Error::WouldBlock { ref what, .. } if what.contains("never start")),
            "{refused:?}"
        );
        assert!(asked.elapsed() < Duration::from_secs(1));
        // Another thread waits for it, and this one does it between its cycles.
        let life = Arc::new(life);
        let waiter = {
            let life = life.clone();
            std::thread::spawn(move || life.in_quiet("/c", || Ok(3), LONG))
        };
        queued(&life);
        let work = life.take_work().unwrap();
        assert_eq!(life.do_work(work).0, Ok(()));
        assert_eq!(waiter.join().unwrap().unwrap(), 3);
        // Code for a transition of the group, with its steps held out: at once.
        life.hold("/c");
        let here = std::thread::current().id();
        assert!(life.in_quiet("/c", move || Ok(std::thread::current().id() == here), LONG).unwrap());
        life.release();
        life.driver_ended();
        life.drop_work("/c");
        // The run over, nobody does its work: at once again.
        assert_eq!(life.in_quiet("/c", || Ok(5), LONG).unwrap(), 5);
    }

    // Plain work left at the end is counted; work waited for is told to its waiter instead.
    #[test]
    fn plain_work_left_is_counted_apart_from_work_waited_for() {
        let life = Life::new(Default::default());
        life.when_quiet(QuietWork::new("/c".into(), Box::new(|| Ok(()))));
        life.when_quiet(QuietWork::new("/c".into(), Box::new(|| Ok(()))));
        let untold = life.work.lock().unwrap().iter().filter(|w| !w.waited).count();
        assert_eq!(untold, 2);
        life.drop_work("/c");
        assert!(life.take_work().is_none());
    }
}
