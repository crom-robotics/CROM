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
use std::sync::atomic::{AtomicU64, Ordering};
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

/// Work to do with no step of a group in progress (D-147).
pub(crate) type QuietWork = Box<dyn FnOnce() -> Result<(), crate::Error> + Send>;

// The work of a group in progress in a thread, and the transitions it made.
struct Quiet {
    life: usize,
    made: Vec<Made>,
}

thread_local! {
    static QUIET: std::cell::RefCell<Option<Quiet>> = const { std::cell::RefCell::new(None) };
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
    pub(crate) fn drop_work(&self) {
        let left = std::mem::take(&mut *self.work.lock().unwrap_or_else(|e| e.into_inner()));
        self.has_work.store(false, Ordering::SeqCst);
        // Dropped without the lock: it is code of the program.
        drop(left);
    }

    // What tells this group from another one in the marks of a thread.
    fn mark(&self) -> usize {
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
        // What another call left unsaid is not this one's.
        let _ = take_failed();
        let done = catch_unwind(AssertUnwindSafe(work));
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
        let refused = if self.state() != State::Active {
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
        let result = work();
        self.barrier.fetch_sub(1, Ordering::SeqCst);
        result
    }

    /// Asks for quiet until [`Life::release`]: what `quiet` does, for a transition that
    /// is handed to the caller and answered later.
    pub(crate) fn hold(&self, who: &str) {
        self.barrier.fetch_add(1, Ordering::SeqCst);
        self.wait_steps(who);
    }

    pub(crate) fn release(&self) {
        self.barrier.fetch_sub(1, Ordering::SeqCst);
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
