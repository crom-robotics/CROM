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

//! Activities, chains and what they share without locks, through the C interface (D-87):
//! the core runs them, and calls the code of each language back for each step and each
//! transition. The handles a run is given must outlive it and are used only by the
//! threads of the run while it lasts, as the header says.

use crate::{
    argument, bytes, crom_component_t, crom_in_t, crom_out_t, crom_run_report_t, crom_status_t, crom_tick_t, guard,
    handle, maybe_text, out, put_maybe, schedule_of, shared, stop_code, text, Fail, Out, TfList, CROM_OK,
    CROM_TICK_STEP,
};
use crom::{
    Activity, Chain, Ctx, Cycle, Error, Event, Guarded, MailboxBytes, MailboxBytesReceiver, MailboxBytesSender, Port,
    Ports, RunReport, SharedBytes, SharedBytesReader, SharedBytesWriter, State, Transition,
};
use std::ffi::{c_char, c_void};
use std::sync::PoisonError;
use std::time::Duration;

/// An input of a stage or an activity (a `crom_in_t`).
pub const CROM_PORT_IN: i32 = 1;
/// An output (a `crom_out_t`).
pub const CROM_PORT_OUT: i32 = 2;
/// A reader of a shared state (a `crom_shared_reader_t`).
pub const CROM_PORT_SHARED_READER: i32 = 3;
/// The writer of a shared state (a `crom_shared_writer_t`).
pub const CROM_PORT_SHARED_WRITER: i32 = 4;
/// The receiver of a mailbox (a `crom_mailbox_receiver_t`).
pub const CROM_PORT_MAILBOX_RECEIVER: i32 = 5;
/// A sender to a mailbox (a `crom_mailbox_sender_t`).
pub const CROM_PORT_MAILBOX_SENDER: i32 = 6;
/// The server of a service (a `crom_server_t`, 1.10): an activity on requests wakes when it
/// is asked (D-161).
pub const CROM_PORT_SERVER: i32 = 7;
/// The server of an action, one goal at a time (a `crom_action_server_t`, 1.10).
pub const CROM_PORT_ACTION_SERVER: i32 = 8;
/// The server of an action, several goals at once (a `crom_goals_server_t`, 1.10).
pub const CROM_PORT_GOALS_SERVER: i32 = 9;

/// A port given to a stage or an activity: what it is, and its handle. Fixed: it never grows
/// (a new kind of port is a new `kind`), so lists of them need no element size (Aud-23).
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct crom_port_t {
    /// One of the `CROM_PORT_` values.
    pub kind: i32,
    /// The handle, of the type the kind says.
    pub handle: *mut c_void,
}

/// What a step is given while it runs: to stop the run and to mark stretches in the trace.
pub struct crom_step_t {
    ctx: *const c_void,
}

/// The code of a step: `CROM_OK`, or a status that ends the run with an error.
pub type crom_step_fn =
    unsafe extern "C" fn(user: *mut c_void, step: *mut crom_step_t, tick: *const crom_tick_t) -> crom_status_t;
/// A rate in cycles per second, asked each time the component becomes active (1.4, D-147).
pub type crom_rate_fn = unsafe extern "C" fn(user: *mut c_void) -> f64;
/// The code of a transition: whether it accepts it (a `crom_transition_t`).
pub type crom_transition_fn = unsafe extern "C" fn(user: *mut c_void, transition: i32) -> bool;

/// One component in a chain, or what an activity does.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct crom_stage_t {
    /// Its size in bytes, as whoever made it knows it (Aud-23): `CROM_STAGE_INIT` sets it.
    pub size: usize,
    /// Whose cycles they are (a chain); ignored for an activity.
    pub component: *mut crom_component_t,
    /// Not its main cycles but others with this name (a chain); NULL for the main ones.
    pub cycle: *const c_char,
    /// Its own period (no shorter than the chain's); 0 for the chain's.
    pub period_ns: i64,
    /// Its own deadline; 0 for the chain's.
    pub deadline_ns: i64,
    /// The state it starts in (a `crom_state_t`); 0 for the chain's.
    pub start_state: i32,
    /// Its ports: they become the chain's or the activity's.
    pub ports: *const crom_port_t,
    /// How many.
    pub port_count: usize,
    /// Its step.
    pub step: Option<crom_step_fn>,
    /// Its code for the transitions (a chain); NULL: they are simply made.
    pub transition: Option<crom_transition_fn>,
    /// Given back to `step` and `transition`.
    pub user: *mut c_void,
    /// The triggers of its chain its step may raise (1.2, D-144); NULL: none.
    pub raises: *const *mut crom_trigger_t,
    /// How many.
    pub raises_count: usize,
    /// The triggers of its chain that make it run besides its own rate (1.2); NULL: none.
    pub on: *const *mut crom_trigger_t,
    /// How many.
    pub on_count: usize,
    /// The least time between two of its cycles, with triggers (1.2); 0: none.
    pub at_most_every_ns: i64,
    /// Its rate, asked with `user` (1.4), instead of `period_ns`; NULL: none.
    pub rate: Option<crom_rate_fn>,
    /// The most often it runs, asked with `user` (1.4), instead of `at_most_every_ns`; NULL:
    /// none.
    pub at_most_rate: Option<crom_rate_fn>,
    /// (1.9) It also runs on the data of its own inputs (D-156).
    pub on_new_data: bool,
}

/// A chain: components one after the other, in a thread of its own.
pub struct crom_chain_t {
    inner: Option<Chain<'static>>,
}

/// A trigger of a chain (D-144): a stage raises it in its step, and the stages after it that
/// listen to it run in that same cycle.
pub struct crom_trigger_t {
    inner: crom::Trigger,
}

/// An activity of a component, kept by its component until a run takes it (D-161).
pub struct crom_activity_t {
    // Where its component keeps it: emptied by the run that takes it, or when this goes.
    kept: crom::KeptActivity,
    // Who it is, for the guarded states it shares; and what its step is given.
    owner: std::sync::Arc<crom::Owner>,
    label: String,
    tfs: crate::TfList,
}

impl Drop for crom_activity_t {
    fn drop(&mut self) {
        // Destroyed before a run took it: its step, the caller's code, is never called.
        drop(self.kept.lock().unwrap_or_else(PoisonError::into_inner).take());
    }
}

impl crom_activity_t {
    // The activity, taken for a run: none if a run already took it.
    fn take(&self) -> Option<Activity<'static>> {
        self.kept.lock().unwrap_or_else(PoisonError::into_inner).take()
    }
}

// The shared triggers a stage raises and runs on, as its lists give them (D-161).
//
// SAFETY: the header's contract: the lists of `given` have as many handles made by this
// library as their counts say.
unsafe fn triggers_of(given: &crom_stage_t) -> Result<(Vec<crom::Trigger>, Vec<crom::Trigger>), Fail> {
    // SAFETY: as said above.
    unsafe {
        let raises = handles(given.raises, given.raises_count)?.iter().map(|t| (**t).inner.clone()).collect();
        let on = handles(given.on, given.on_count)?.iter().map(|t| (**t).inner.clone()).collect();
        Ok((raises, on))
    }
}

// Gives `activity` the step, the ports and the shared triggers of `stage` (D-161): the
// triggers first, as they are said before the step.
// Who makes the steps of an activity: the caller's code, called by its thread, or whoever
// takes the turns of the run (D-161: TypeScript, whose code no thread of CROM calls).
enum Stepper {
    Code,
    Turns(crom::turns::Turns<crom_tick_t>, u64),
}

fn give_step(
    activity: &mut Activity<'static>,
    stage: Stage<'_>,
    (raises, on): (Vec<crom::Trigger>, Vec<crom::Trigger>),
    label: &str,
    tfs: crate::TfList,
    stepper: Stepper,
) -> Result<(), Fail> {
    for trigger in &raises {
        activity.raises(trigger)?;
    }
    for trigger in &on {
        activity.on(trigger)?;
    }
    let given = stage.given;
    // Its rate and the most often it runs, asked of the caller when its component becomes active.
    if given.rate.is_some() || given.at_most_rate.is_some() {
        activity
            .rates_from(AskedRate::rate(given.rate, given.user), AskedRate::rate(given.at_most_rate, given.user))?;
    }
    let named = label.to_string();
    let ports = RawPorts { list: stage.ports, tfs };
    match stepper {
        Stepper::Code => {
            let step = stage.step.ok_or_else(|| argument("stage: step is null"))?;
            let code = Code { step, transition: None, user: given.user };
            activity.step(ports, move |ctx, _: &mut RawPorts| code.step(&named, ctx))?;
        }
        Stepper::Turns(turns, id) => {
            let owner = activity.owner().clone();
            activity.step(ports, move |ctx, _: &mut RawPorts| {
                // Its outputs are written by whoever makes the step, while this thread waits.
                let lent = owner.lend();
                let (answer, spans) = turns.take(id, crom::turns::Due::Step(tick_of_ctx(ctx)));
                drop(lent);
                for (name, start, end) in spans {
                    ctx.trace_span(&name, start, end);
                }
                if answer.stop {
                    ctx.stop();
                }
                match (answer.ok, answer.failed) {
                    (true, _) => Ok(()),
                    (false, why) => Err(Error::Cycle {
                        name: named.clone(),
                        reason: why.unwrap_or_else(|| "its step failed".into()),
                    }),
                }
            })?;
        }
    }
    Ok(())
}

// What a step is told of its cycle.
fn tick_of_ctx(ctx: &Ctx<'_>) -> crom_tick_t {
    crom_tick_t {
        size: std::mem::size_of::<crom_tick_t>(),
        kind: CROM_TICK_STEP,
        stop: 0,
        cycle: ctx.number(),
        now_ns: ctx.now().nanoseconds(),
        late_ns: crom::Duration::from(ctx.late()).nanoseconds(),
        time_reset: i32::from(ctx.time_reset()),
        mode_changed: i32::from(ctx.mode_changed()),
        deadline_misses: ctx.deadline_misses(),
        skipped: ctx.skipped(),
    }
}

// One port of a run, as the caller gave it.
#[derive(Clone, Copy)]
enum RawPort {
    In(*mut crom_in_t),
    Out(*mut crom_out_t),
    SharedReader(*mut crom_shared_reader_t),
    SharedWriter(*mut crom_shared_writer_t),
    MailboxReceiver(*mut crom_mailbox_receiver_t),
    MailboxSender(*mut crom_mailbox_sender_t),
    Server(*mut crate::crom_server_t),
    ActionServer(*mut crate::crom_action_server_t),
    GoalsServer(*mut crate::crom_goals_server_t),
}

// The ports of a stage or an activity, and the transforms of its component.
struct RawPorts {
    list: Vec<RawPort>,
    tfs: TfList,
}

// SAFETY: the handles are kept alive by the caller for the whole run and used only by the
// thread that runs this stage or activity while it lasts (the header says so).
unsafe impl Send for RawPorts {}

impl Ports for RawPorts {
    fn each(&mut self, f: &mut dyn FnMut(&mut dyn Port)) {
        for port in &self.list {
            // SAFETY: each pointer was checked to be non-null, came from this library, and is
            // used by this thread only while the run lasts.
            let port: Option<&mut dyn Port> = unsafe {
                match *port {
                    RawPort::In(p) => p.as_mut().map(|h| &mut h.inner as &mut dyn Port),
                    RawPort::Out(p) => p.as_mut().map(|h| &mut h.inner as &mut dyn Port),
                    RawPort::SharedReader(p) => p.as_mut().map(|h| &mut h.inner as &mut dyn Port),
                    RawPort::SharedWriter(p) => p.as_mut().map(|h| &mut h.inner as &mut dyn Port),
                    RawPort::MailboxReceiver(p) => p.as_mut().map(|h| &mut h.inner as &mut dyn Port),
                    RawPort::MailboxSender(p) => p.as_mut().map(|h| &mut h.inner as &mut dyn Port),
                    RawPort::Server(p) => p.as_mut().map(|h| &mut h.inner as &mut dyn Port),
                    RawPort::ActionServer(p) => p.as_mut().map(|h| &mut h.inner as &mut dyn Port),
                    RawPort::GoalsServer(p) => p.as_mut().map(|h| &mut h.inner as &mut dyn Port),
                }
            };
            if let Some(port) = port {
                f(port);
            }
        }
        self.tfs.each(f);
    }
}

// The code of a stage, as the caller gave it.
#[derive(Clone, Copy)]
struct Code {
    step: crom_step_fn,
    transition: Option<crom_transition_fn>,
    user: *mut c_void,
}

// SAFETY: the code and what it is given are the caller's, who lets them be called from the
// threads of the run (the header says so).
unsafe impl Send for Code {}

impl Code {
    fn step(&self, label: &str, ctx: &Ctx<'_>) -> Result<(), Error> {
        let tick = tick_of_ctx(ctx);
        let mut step = crom_step_t { ctx: (ctx as *const Ctx<'_>).cast() };
        // SAFETY: the caller's code, given what it asked for; `step` lives for the call.
        let status = unsafe { (self.step)(self.user, &mut step, &tick) };
        if status == CROM_OK {
            Ok(())
        } else {
            Err(Error::Cycle { name: label.to_string(), reason: format!("its step failed (status {status})") })
        }
    }

    fn event(&self, label: &str, event: Event<'_, '_>) -> Result<(), Error> {
        match event {
            Event::Step(ctx) => self.step(label, ctx),
            Event::Transition(transition) => match self.transition {
                // SAFETY: the caller's code, given what it asked for.
                Some(code) if !unsafe { code(self.user, transition as i32) } => {
                    Err(crom::refuse(format!("{label} refused to {}", transition.name())))
                }
                _ => Ok(()),
            },
        }
    }
}

// A rate asked with the code of the caller.
struct AskedRate {
    code: crom_rate_fn,
    user: *mut c_void,
}

// SAFETY: as the code of a stage (`Code`): the caller lets it be called from the thread of
// the chain (the header says so).
unsafe impl Send for AskedRate {}

impl AskedRate {
    fn rate(code: Option<crom_rate_fn>, user: *mut c_void) -> Option<crom::RateFn> {
        let asked = AskedRate { code: code?, user };
        Some(crom::RateFn::new(move || asked.ask()))
    }

    fn ask(&self) -> f64 {
        // SAFETY: the caller's code, given what it asked for.
        unsafe { (self.code)(self.user) }
    }
}

unsafe fn port_list(ports: *const crom_port_t, count: usize) -> Result<Vec<RawPort>, Fail> {
    if count == 0 {
        return Ok(Vec::new());
    }
    if ports.is_null() {
        return Err(argument("ports is null"));
    }
    if count > isize::MAX as usize / std::mem::size_of::<crom_port_t>() {
        return Err(argument("too many ports"));
    }
    // SAFETY: a non-null pointer refers to `count` ports, as the header requires.
    let given = unsafe { std::slice::from_raw_parts(ports, count) };
    given
        .iter()
        .map(|port| {
            if port.handle.is_null() {
                return Err(argument("a port is null"));
            }
            let h = port.handle;
            Ok(match port.kind {
                CROM_PORT_IN => RawPort::In(h.cast()),
                CROM_PORT_OUT => RawPort::Out(h.cast()),
                CROM_PORT_SHARED_READER => RawPort::SharedReader(h.cast()),
                CROM_PORT_SHARED_WRITER => RawPort::SharedWriter(h.cast()),
                CROM_PORT_MAILBOX_RECEIVER => RawPort::MailboxReceiver(h.cast()),
                CROM_PORT_MAILBOX_SENDER => RawPort::MailboxSender(h.cast()),
                CROM_PORT_SERVER => RawPort::Server(h.cast()),
                CROM_PORT_ACTION_SERVER => RawPort::ActionServer(h.cast()),
                CROM_PORT_GOALS_SERVER => RawPort::GoalsServer(h.cast()),
                other => return Err(argument(&format!("{other} is not a kind of port"))),
            })
        })
        .collect()
}

// What a stage asks for when its caller does not know a field: nothing at all.
pub(crate) fn stage_base() -> crom_stage_t {
    crom_stage_t {
        size: std::mem::size_of::<crom_stage_t>(),
        component: std::ptr::null_mut(),
        cycle: std::ptr::null(),
        period_ns: 0,
        deadline_ns: 0,
        start_state: 0,
        ports: std::ptr::null(),
        port_count: 0,
        step: None,
        transition: None,
        user: std::ptr::null_mut(),
        raises: std::ptr::null(),
        raises_count: 0,
        on: std::ptr::null(),
        on_count: 0,
        at_most_every_ns: 0,
        rate: None,
        at_most_rate: None,
        on_new_data: false,
    }
}

// What a stage gives, checked: its handles, texts and ports.
struct Stage<'a> {
    given: crom_stage_t,
    component: Option<&'a crom_component_t>,
    cycle: Option<&'a str>,
    // None for an activity whose turns are taken elsewhere (crom_activity_take_turns).
    step: Option<crom_step_fn>,
    ports: Vec<RawPort>,
}

// A stage of a chain (`in_chain`: its component and cycle too) or of an activity, checked in
// the order the header lists its fields.
unsafe fn stage_of<'a>(stage: *const crom_stage_t, in_chain: bool) -> Result<Stage<'a>, Fail> {
    // SAFETY: a non-null stage is readable, its component a handle made by this library, its
    // cycle a NUL-terminated text and its ports `port_count` of them, as the header requires.
    unsafe {
        if stage.is_null() {
            return Err(argument("stage is null"));
        }
        let given = crate::sized::read(stage).map_err(|e| argument(&format!("stage: {e}")))?;
        let (component, cycle) = if in_chain {
            (Some(shared(given.component, "stage: component")?), maybe_text(given.cycle, "stage: cycle")?)
        } else {
            (None, None)
        };
        let step = given.step;
        let ports = port_list(given.ports, given.port_count)?;
        Ok(Stage { given, component, cycle, step, ports })
    }
}

fn state_of(code: i32, what: &str) -> Result<Option<State>, Fail> {
    match code {
        0 => Ok(None),
        other => u64::try_from(other)
            .ok()
            .and_then(State::from_code)
            .map(Some)
            .ok_or_else(|| argument(&format!("{what}: {other} is not a state"))),
    }
}

fn duration_of(ns: i64, what: &str) -> Result<Option<Duration>, Fail> {
    match ns {
        0 => Ok(None),
        n if n < 0 => Err(argument(&format!("{what} cannot be negative"))),
        n => Ok(Some(Duration::from_nanos(n.unsigned_abs()))),
    }
}

/// Makes a chain called `name` with the rate, deadline and real time of `schedule`.
#[no_mangle]
pub unsafe extern "C" fn crom_chain_create(
    name: *const c_char,
    schedule: *const crate::crom_schedule_t,
    created: *mut *mut crom_chain_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a NUL-terminated text, a readable schedule and a
        // writable `created`.
        let (mut created, name, schedule) =
            unsafe { (out(created, "chain")?, text(name, "name")?, schedule_of(schedule)?) };
        let inner = Chain::new(name, schedule);
        created.put(Box::into_raw(Box::new(crom_chain_t { inner: Some(inner) })));
        Ok(())
    })
}

/// Adds a component at the end of a chain.
#[no_mangle]
pub unsafe extern "C" fn crom_chain_add(chained: *mut crom_chain_t, stage: *const crom_stage_t) -> crom_status_t {
    // SAFETY: the header's contract, passed on.
    unsafe { chain_add(chained, stage, false) }
}

/// Adds a component at the end of a chain, as crom_chain_add, whose step also runs as soon as
/// a server among its ports is asked (1.14, D-161, D-173).
#[no_mangle]
pub unsafe extern "C" fn crom_chain_add_on_request(
    chained: *mut crom_chain_t,
    stage: *const crom_stage_t,
) -> crom_status_t {
    // SAFETY: the header's contract, passed on.
    unsafe { chain_add(chained, stage, true) }
}

// Adds the stage `stage` to `chained`, also on the requests to its servers if `on_request`.
//
// SAFETY: the header's contract of crom_chain_add.
unsafe fn chain_add(chained: *mut crom_chain_t, stage: *const crom_stage_t, on_request: bool) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a readable stage.
        let (chained, stage) = unsafe { (handle(chained, "chain")?, stage_of(stage, true)) };
        let inner = chained.inner.as_mut().ok_or_else(|| argument("the chain already ran"))?;
        let Stage { given, component, cycle: cycle_name, step, ports: list } = stage?;
        let step = step.ok_or_else(|| argument("stage: step is null"))?;
        let component = component.ok_or_else(|| argument("stage: component is null"))?;
        let schedule = inner
            .schedule()
            .of_step(
                duration_of(given.period_ns, "stage: period")?,
                duration_of(given.deadline_ns, "stage: deadline")?,
                state_of(given.start_state, "stage: start state")?,
                given.transition.is_some(),
            )
            .map_err(|reason| argument(&format!("stage: {reason}")))?;
        let (cycle, tfs, label) = {
            let locked = component.locked();
            let mut label = crom_core_name(&locked)?;
            let cycle = match cycle_name {
                Some(name) => {
                    label = crom::names::Activity::name(&label, Some(name));
                    Cycle::for_component_as(&locked, name, schedule)?
                }
                None => Cycle::for_component(&locked, schedule)?,
            };
            (cycle, component.tfs_of(cycle_name.unwrap_or("")), label)
        };
        let mut cycle = cycle;
        // SAFETY: the header's contract: each list has as many handles made by this library
        // as its count says, alive until the chain has run.
        unsafe {
            for trigger in handles(given.raises, given.raises_count)? {
                cycle.raises(&(**trigger).inner);
            }
            for trigger in handles(given.on, given.on_count)? {
                cycle.on(&(**trigger).inner);
            }
        }
        if given.on_new_data {
            cycle.on_new_data();
        }
        if on_request {
            cycle.on_request();
        }
        if let Some(gap) = duration_of(given.at_most_every_ns, "stage: at most every")? {
            cycle.at_most_every(gap);
        }
        if (given.rate.is_some() && given.period_ns != 0)
            || (given.at_most_rate.is_some() && given.at_most_every_ns != 0)
        {
            return Err(argument("stage: a rate given twice, as a time and as a function"));
        }
        cycle.rates_from(AskedRate::rate(given.rate, given.user), AskedRate::rate(given.at_most_rate, given.user));
        let code = Code { step, transition: given.transition, user: given.user };
        let named = label.clone();
        inner.add_cycle(&label, cycle, RawPorts { list, tfs }, move |event, _: &mut RawPorts| {
            code.event(&named, event)
        })?;
        Ok(())
    })
}

/// Makes a trigger of a chain, called `name` in what is said about it.
#[no_mangle]
pub unsafe extern "C" fn crom_chain_trigger(
    chained: *mut crom_chain_t,
    name: *const c_char,
    created: *mut *mut crom_trigger_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated text
        // and a writable `created`.
        let (chained, name, mut created) =
            unsafe { (handle(chained, "chain")?, text(name, "name")?, out(created, "trigger")?) };
        let inner = chained.inner.as_mut().ok_or_else(|| argument("the chain already ran"))?;
        created.put(Box::into_raw(Box::new(crom_trigger_t { inner: inner.trigger(name) })));
        Ok(())
    })
}

/// Makes a trigger of a chain raised by the core when new data comes on `topics` (D-156, 1.9).
#[no_mangle]
pub unsafe extern "C" fn crom_chain_trigger_on(
    chained: *mut crom_chain_t,
    name: *const c_char,
    topics: *const *const c_char,
    count: usize,
    created: *mut *mut crom_trigger_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, NUL-terminated texts
        // (`count` of them in `topics`) and a writable `created`.
        let (chained, name, topics, mut created) = unsafe {
            let topics: Result<Vec<&str>, Fail> =
                crate::array(topics, count, "topics")?.iter().map(|t| text(*t, "a topic")).collect();
            (handle(chained, "chain")?, text(name, "name")?, topics?, out(created, "trigger")?)
        };
        let inner = chained.inner.as_mut().ok_or_else(|| argument("the chain already ran"))?;
        let data = inner.trigger_on(name, &topics)?;
        created.put(Box::into_raw(Box::new(crom_trigger_t { inner: data.trigger().clone() })));
        Ok(())
    })
}

/// Makes a trigger of a chain raised by the core when new data comes on what `inputs` read
/// (D-162, 1.11): it follows them when they move to another topic and does not own them.
#[no_mangle]
pub unsafe extern "C" fn crom_chain_trigger_on_ports(
    chained: *mut crom_chain_t,
    name: *const c_char,
    inputs: *const *const crom_in_t,
    count: usize,
    created: *mut *mut crom_trigger_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: handles made by this library (`count` of them in
        // `inputs`), a NUL-terminated name and a writable `created`.
        let (chained, name, inputs, mut created) = unsafe {
            // Shared, not unique: the same input may be given twice (refused by the core).
            let inputs: Vec<&crom_in_t> = handles(inputs.cast(), count)?.iter().map(|p| &**p).collect();
            (handle(chained, "chain")?, text(name, "name")?, inputs, out(created, "trigger")?)
        };
        let inner = chained.inner.as_mut().ok_or_else(|| argument("the chain already ran"))?;
        let ports: Vec<&dyn crom::InputPort> = inputs.iter().map(|i| &i.inner as &dyn crom::InputPort).collect();
        let data = inner.trigger_on_ports(name, &ports)?;
        created.put(Box::into_raw(Box::new(crom_trigger_t { inner: data.trigger().clone() })));
        Ok(())
    })
}

/// Whether the topic called `topic` of a trigger by data has data the stage whose step runs
/// has not had (1.13, D-163): by its name on the core's list. False for a name it has not.
#[no_mangle]
pub unsafe extern "C" fn crom_trigger_has_new_topic(
    trigger: *const crom_trigger_t,
    topic: *const c_char,
    has_new: *mut bool,
) -> crom_status_t {
    guard(|| {
        // SAFETY: a non-null trigger is a handle made by this library, a NUL-terminated name
        // and a writable `has_new`.
        let (trigger, topic, mut has_new) = unsafe {
            (
                trigger.as_ref().ok_or_else(|| argument("trigger is null"))?,
                text(topic, "topic")?,
                out(has_new, "has_new")?,
            )
        };
        has_new.put(trigger.inner.has_new_topic(topic));
        Ok(())
    })
}

/// Gives a trigger made by `crom_chain_trigger_on_ports` other inputs to watch, from any
/// thread (D-162, 1.11): none (count 0) wakes nothing.
#[no_mangle]
pub unsafe extern "C" fn crom_trigger_watch(
    trigger: *const crom_trigger_t,
    inputs: *const *const crom_in_t,
    count: usize,
) -> crom_status_t {
    guard(|| {
        // SAFETY: a non-null trigger is a handle made by this library, and `inputs` holds
        // `count` live input handles of it (shared: the same may come twice).
        let (trigger, inputs) = unsafe {
            let inputs: Vec<&crom_in_t> = handles(inputs.cast(), count)?.iter().map(|p| &**p).collect();
            (trigger.as_ref().ok_or_else(|| argument("trigger is null"))?, inputs)
        };
        let ports: Vec<&dyn crom::InputPort> = inputs.iter().map(|i| &i.inner as &dyn crom::InputPort).collect();
        trigger.inner.watch(&ports)?;
        Ok(())
    })
}

/// Whether a trigger by data has, for the stage whose step runs, data it has not had since
/// its last run (D-156, 1.9). Never waits, nothing allocated.
#[no_mangle]
pub unsafe extern "C" fn crom_trigger_fired(trigger: *const crom_trigger_t, fired: *mut bool) -> crom_status_t {
    guard(|| {
        // SAFETY: a non-null trigger is a handle made by this library, and `fired` writable.
        let (trigger, mut fired) =
            unsafe { (trigger.as_ref().ok_or_else(|| argument("trigger is null"))?, out(fired, "fired")?) };
        fired.put(trigger.inner.new_bits() != 0);
        Ok(())
    })
}

/// Whether the topic at `index` of a trigger by data has data the stage whose step runs has
/// not had (D-156, 1.9); false for a place it has not. Never waits, nothing allocated.
#[no_mangle]
pub unsafe extern "C" fn crom_trigger_has_new(
    trigger: *const crom_trigger_t,
    index: usize,
    has_new: *mut bool,
) -> crom_status_t {
    guard(|| {
        // SAFETY: a non-null trigger is a handle made by this library, and `has_new` writable.
        let (trigger, mut has_new) =
            unsafe { (trigger.as_ref().ok_or_else(|| argument("trigger is null"))?, out(has_new, "has_new")?) };
        has_new.put(index < crom::MOST_TOPICS && trigger.inner.new_bits() & (1 << index) != 0);
        Ok(())
    })
}

/// Raises a trigger for the cycle of its chain in progress: only in the step of a stage that
/// declared it, an error anywhere else. Never waits, nothing allocated.
#[no_mangle]
pub unsafe extern "C" fn crom_trigger_raise(trigger: *const crom_trigger_t) -> crom_status_t {
    guard(|| {
        // SAFETY: a non-null trigger is a handle made by this library, not destroyed yet.
        let trigger = unsafe { trigger.as_ref() }.ok_or_else(|| argument("trigger is null"))?;
        trigger.inner.raise()?;
        Ok(())
    })
}

/// Destroys a trigger: after its chain has run, or was destroyed.
#[no_mangle]
pub unsafe extern "C" fn crom_trigger_destroy(trigger: *mut crom_trigger_t) {
    if !trigger.is_null() {
        // SAFETY: a non-null handle was created by crom_chain_trigger and is not used again.
        drop(unsafe { Box::from_raw(trigger) });
    }
}

fn crom_core_name(component: &crom::Component) -> Result<String, Fail> {
    let ns = component.namespace();
    let name = component.name();
    Ok(if ns == "/" { format!("/{name}") } else { format!("{ns}/{name}") })
}

/// Runs a chain in this thread until it is told to stop: its report, and one per stage (up
/// to `stage_count`, in the order they were added). The chain is used up.
#[no_mangle]
pub unsafe extern "C" fn crom_chain_run(
    chained: *mut crom_chain_t,
    whole: *mut crom_run_report_t,
    stages: *mut crom_run_report_t,
    stage_count: usize,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, a writable `whole` if
        // not null and `stage_count` writable reports at `stages` if not null.
        let (chained, whole, stages) = unsafe {
            (handle(chained, "chain")?, crate::sized::Out::new(whole), crate::sized::OutList::new(stages, stage_count))
        };
        let mut stages = stages.map_err(|e| argument(&format!("stages: {e}")))?;
        let inner = chained.inner.take().ok_or_else(|| argument("the chain already ran"))?;
        let report = inner.run_alone()?;
        if let Some(mut whole) = whole {
            whole.put(&report_c(&report.whole)).map_err(|e| argument(&format!("whole: {e}")))?;
        }
        for (i, (_, stage)) in report.stages.iter().enumerate().take(stage_count) {
            if let Some(stages) = stages.as_mut() {
                stages.put(i, &report_c(stage));
            }
        }
        Ok(())
    })
}

/// Destroys a chain (one that ran, or never did).
#[no_mangle]
pub unsafe extern "C" fn crom_chain_destroy(chained: *mut crom_chain_t) {
    if !chained.is_null() {
        // SAFETY: a non-null handle was created by crom_chain_create and is not used again.
        drop(unsafe { Box::from_raw(chained) });
    }
}

/// Makes an activity of `component` called `name` (letters, digits and `_`), with its
/// schedule, its ports and its step (`stage.component`, `cycle`, `period_ns`,
/// `deadline_ns`, `start_state` and `transition` are not used).
#[no_mangle]
pub unsafe extern "C" fn crom_activity_create(
    component: *mut crom_component_t,
    name: *const c_char,
    schedule: *const crate::crom_schedule_t,
    stage: *const crom_stage_t,
    created: *mut *mut crom_activity_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated text,
        // a readable schedule, a readable stage and a writable `created`.
        let (mut created, component, name, schedule, stage) = unsafe {
            (
                out(created, "activity")?,
                if component.is_null() { crate::process()? } else { shared(component, "component")? },
                text(name, "name")?,
                schedule_of(schedule)?,
                // A null stage (1.10, D-161): made now, given its step later.
                if stage.is_null() {
                    None
                } else {
                    let stage = stage_of(stage, false)?;
                    let triggers = triggers_of(&stage.given)?;
                    Some((stage, triggers))
                },
            )
        };
        created.put(Box::into_raw(Box::new(make_activity(component, Some(name), schedule, stage)?)));
        Ok(())
    })
}

/// How `component` runs when it runs in one way (1.14, D-174): its one cycle, kept by it as an
/// activity, which drives its life cycle in a run.
#[no_mangle]
pub unsafe extern "C" fn crom_component_schedule(
    component: *mut crom_component_t,
    schedule: *const crate::crom_schedule_t,
    stage: *const crom_stage_t,
    created: *mut *mut crom_activity_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: as crom_activity_create, with a handle of a component (never NULL here).
        let (mut created, component, schedule, stage) = unsafe {
            (
                out(created, "activity")?,
                shared(component, "component")?,
                schedule_of(schedule)?,
                if stage.is_null() {
                    None
                } else {
                    let stage = stage_of(stage, false)?;
                    let triggers = triggers_of(&stage.given)?;
                    Some((stage, triggers))
                },
            )
        };
        created.put(Box::into_raw(Box::new(make_activity(component, None, schedule, stage)?)));
        Ok(())
    })
}

// A stage read from C and the shared triggers it raises and runs on.
type GivenStage<'a> = (Stage<'a>, (Vec<crom::Trigger>, Vec<crom::Trigger>));

// An activity of `component` called `name`, or its declared schedule (`None`, D-174), kept by
// the component; given its step now if `stage` says it.
fn make_activity(
    component: &crom_component_t,
    name: Option<&str>,
    schedule: crom::Schedule,
    stage: Option<GivenStage<'_>>,
) -> Result<crom_activity_t, Fail> {
    let (mut inner, label, own) = {
        let locked = component.locked();
        let made = match name {
            Some(name) => locked.activity(name, schedule)?,
            None => locked.schedule(schedule)?,
        };
        let label = made.label().to_string();
        // A declared schedule is the component's main cycle: its transforms are the component's.
        let own = if name.is_some() { made.name().to_string() } else { String::new() };
        (made, label, own)
    };
    let tfs = component.tfs_of(&own);
    if let Some((stage, triggers)) = stage {
        give_step(&mut inner, stage, triggers, &label, tfs.clone(), Stepper::Code)?;
    }
    let owner = inner.owner().clone();
    // Its component keeps it: a run of the component with no lists takes it (D-161).
    let kept = component.locked().keep_made(inner)?;
    Ok(crom_activity_t { kept, owner, label, tfs })
}

/// From now on, what this thread looks up in the transforms of a component is what the cycle
/// of `activity` took when it began: for a step of it made outside the threads of CROM
/// (crom_turns_next). Null: what the cycles of this thread took (ABI 1.14).
#[no_mangle]
pub unsafe extern "C" fn crom_tf_view_of(activity: *const crom_activity_t) {
    // SAFETY: a non-null handle was created by this library.
    let owner = unsafe { activity.as_ref() }.map(|a| &*a.owner);
    crom::tf::view_as(owner);
}

/// Destroys an activity (one that ran, or never did).
#[no_mangle]
pub unsafe extern "C" fn crom_activity_destroy(activity: *mut crom_activity_t) {
    if !activity.is_null() {
        // SAFETY: a non-null handle was created by crom_activity_create and is not used again.
        drop(unsafe { Box::from_raw(activity) });
    }
}

/// Gives an activity made with a null stage its step, its ports and its shared triggers
/// (1.10, D-161): once, before a run takes it.
#[no_mangle]
pub unsafe extern "C" fn crom_activity_set_step(
    activity: *mut crom_activity_t,
    stage: *const crom_stage_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a readable stage
        // whose lists have as many handles made by this library as their counts say.
        let (activity, stage, triggers) = unsafe {
            let stage = stage_of(stage, false)?;
            let triggers = triggers_of(&stage.given)?;
            (shared(activity, "activity")?, stage, triggers)
        };
        let mut kept = activity.kept.lock().unwrap_or_else(PoisonError::into_inner);
        let inner = kept.as_mut().ok_or_else(|| argument("the activity already ran"))?;
        give_step(inner, stage, triggers, &activity.label, activity.tfs.clone(), Stepper::Code)
    })
}

/// An activity made with a null stage also runs as soon as one of `inputs`, which it does
/// not own, has new data (1.14, D-162, D-173): `count` of them, at most 64, each once. They
/// go on being read where the program keeps them. Before its step.
#[no_mangle]
pub unsafe extern "C" fn crom_activity_on_new_data_of(
    activity: *mut crom_activity_t,
    inputs: *const *const crom_in_t,
    count: usize,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: handles made by this library (`count` of them in
        // `inputs`, alive while the activity is).
        let (activity, inputs) = unsafe {
            let inputs: Vec<&crom_in_t> = handles(inputs.cast(), count)?.iter().map(|p| &**p).collect();
            (shared(activity, "activity")?, inputs)
        };
        let ports: Vec<&dyn crom::InputPort> = inputs.iter().map(|i| &i.inner as &dyn crom::InputPort).collect();
        let mut kept = activity.kept.lock().unwrap_or_else(PoisonError::into_inner);
        let inner = kept.as_mut().ok_or_else(|| argument("the activity already ran"))?;
        inner.on_new_data_of(&ports)?;
        Ok(())
    })
}

/// An activity made with a null stage also runs as soon as one of `topics` (`count` names, at
/// most 64, each once) has new data, without reading them (1.14, D-161, D-173). Before its
/// step.
#[no_mangle]
pub unsafe extern "C" fn crom_activity_on_topics(
    activity: *mut crom_activity_t,
    topics: *const *const c_char,
    count: usize,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and `count`
        // NUL-terminated texts in `topics`.
        let (activity, topics) = unsafe {
            let topics: Result<Vec<&str>, Fail> =
                crate::array(topics, count, "topics")?.iter().map(|t| text(*t, "a topic")).collect();
            (shared(activity, "activity")?, topics?)
        };
        let mut kept = activity.kept.lock().unwrap_or_else(PoisonError::into_inner);
        let inner = kept.as_mut().ok_or_else(|| argument("the activity already ran"))?;
        inner.on_topics(&topics)?;
        Ok(())
    })
}

/// Turns of a run whose steps and transitions are made by the caller, outside the threads
/// of CROM (1.12, D-161): a program of Node. See crom_turns_next.
pub struct crom_turns_t {
    inner: crom::turns::Turns<crom_tick_t>,
    // The run started on them: its status and the text of its failure, once joined.
    run: std::sync::Mutex<Option<crom::turns::Started<(crom_status_t, String)>>>,
}

/// Makes turns, none handed over yet.
#[no_mangle]
pub unsafe extern "C" fn crom_turns_create(turns: *mut *mut crom_turns_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a writable `turns`.
        let mut made = unsafe { out(turns, "turns")? };
        let inner = crom::turns::Turns::new();
        made.put(Box::into_raw(Box::new(crom_turns_t { inner, run: std::sync::Mutex::new(None) })));
        Ok(())
    })
}

/// Gives an activity made with a null stage its ports and shared triggers, as
/// crom_activity_set_step, and steps made by whoever takes `turns`, under `id` (1.12): its
/// thread hands each step over and waits for crom_turns_done. The stage's step is not used.
#[no_mangle]
pub unsafe extern "C" fn crom_activity_take_turns(
    activity: *mut crom_activity_t,
    stage: *const crom_stage_t,
    turns: *const crom_turns_t,
    id: u64,
) -> crom_status_t {
    guard(|| {
        // SAFETY: as crom_activity_set_step, and `turns` a handle made by this library.
        let (activity, stage, triggers, turns) = unsafe {
            let stage = stage_of(stage, false)?;
            let triggers = triggers_of(&stage.given)?;
            (shared(activity, "activity")?, stage, triggers, shared(turns, "turns")?)
        };
        let mut kept = activity.kept.lock().unwrap_or_else(PoisonError::into_inner);
        let inner = kept.as_mut().ok_or_else(|| argument("the activity already ran"))?;
        let stepper = Stepper::Turns(turns.inner.clone(), id);
        give_step(inner, stage, triggers, &activity.label, activity.tfs.clone(), stepper)
    })
}

/// The transitions of `component` are answered by whoever takes `turns`, under `id` (1.12):
/// the thread that drives its life cycle hands each over and waits for crom_turns_done.
#[no_mangle]
pub unsafe extern "C" fn crom_component_take_turns(
    component: *mut crom_component_t,
    turns: *const crom_turns_t,
    id: u64,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: handles made by this library.
        let (component, turns) = unsafe { (shared(component, "component")?, shared(turns, "turns")?) };
        let turns = turns.inner.clone();
        component.locked().on_transition(move |t| {
            let answer = turns.take(id, crom::turns::Due::Transition(t)).0;
            match (answer.ok, answer.failed) {
                (true, _) => Ok(()),
                // A failure ends the run with its reason; a refusal leaves the state as it was.
                (false, Some(why)) => Err(Error::Argument(why)),
                (false, None) => Err(crom::refuse(format!("its code refused to {}", t.name()))),
            }
        });
        Ok(())
    })
}

/// The next turn, waiting at most `timeout_ns` (CROM_WAIT_FOREVER: no limit): whose (`id`)
/// and what (`tick`): CROM_TICK_STEP (make it, then crom_turns_done), CROM_TICK_TRANSITION
/// (the transition in `tick.stop`: accept it or not with crom_turns_done), CROM_TICK_STOP
/// once the turns ended, CROM_TICK_REST if none came in time. Never from a thread of CROM.
#[no_mangle]
pub unsafe extern "C" fn crom_turns_next(
    turns: *const crom_turns_t,
    timeout_ns: i64,
    id: *mut u64,
    tick: *mut crom_tick_t,
    error: *mut *mut c_char,
) -> crom_status_t {
    let mut told = None;
    let status = guard(|| {
        // SAFETY: the header's contract: a handle made by this library, a writable `id`, a
        // writable `tick` (a struct that starts with its size) and `error` if not null.
        let (turns, mut id, mut tick) = unsafe {
            told = crate::Out::new(error);
            (
                shared(turns, "turns")?,
                out(id, "id")?,
                crate::sized::Out::new(tick).ok_or_else(|| argument("tick is null"))?,
            )
        };
        let wait =
            if timeout_ns == crate::CROM_WAIT_FOREVER { None } else { Some(crate::timeout(timeout_ns, "timeout")?) };
        let quiet = |kind| crom_tick_t { kind, stop: crate::CROM_STOP_STEP, ..crom_tick_t::default() };
        let (whose, given) = match turns.inner.next(wait) {
            Some(crom::turns::Turn { id, due: crom::turns::Due::Step(t) }) => (id, t),
            Some(crom::turns::Turn { id, due: crom::turns::Due::Transition(t) }) => {
                (id, crom_tick_t { kind: crate::CROM_TICK_TRANSITION, stop: t as i32, ..crom_tick_t::default() })
            }
            None if turns.inner.over() => (0, quiet(crate::CROM_TICK_STOP)),
            None => (0, quiet(crate::CROM_TICK_REST)),
        };
        id.put(whose);
        tick.put(&given).map_err(|e| argument(&format!("tick: {e}")))
    });
    crate::tell(told, status)
}

/// Answers the turn of `id` taken last (1.12): the step was made (`ok`; false ends the run
/// with an error) and asks to stop the run (`stop`), or the transition is accepted (`ok`).
/// Never waits. CROM_ERR_ARGUMENT if `id` has no turn taken and not answered.
#[no_mangle]
pub unsafe extern "C" fn crom_turns_done(turns: *const crom_turns_t, id: u64, ok: bool, stop: bool) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library.
        let turns = unsafe { shared(turns, "turns")? };
        match turns.inner.done(id, crom::turns::Answer { ok, stop, failed: None }) {
            true => Ok(()),
            false => Err(no_turn(&turns.inner, id)),
        }
    })
}

// Why `id` could not be answered: the run is over (its answer comes late), or it has no turn.
fn no_turn(turns: &crom::turns::Turns<crom_tick_t>, id: u64) -> Fail {
    if turns.over() {
        return Fail(crate::CROM_ERR_CLOSED, format!("the turn of {id} came after the run was over"));
    }
    argument(&format!("{id} has no turn to answer"))
}

/// Answers the turn of `id` with a failure and its reason (1.12): a step that failed, or code
/// for a transition that failed (not a refusal): the run ends with that error. Never waits.
#[no_mangle]
pub unsafe extern "C" fn crom_turns_fail(turns: *const crom_turns_t, id: u64, reason: *const c_char) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a NUL-terminated text.
        let (turns, reason) = unsafe { (shared(turns, "turns")?, text(reason, "reason")?) };
        let failed = Some(if reason.is_empty() { "it failed".to_string() } else { reason.to_string() });
        match turns.inner.done(id, crom::turns::Answer { ok: false, stop: false, failed }) {
            true => Ok(()),
            false => Err(no_turn(&turns.inner, id)),
        }
    })
}

/// Runs `components` as crom_run_components with no lists (what each keeps), and ends
/// `turns` when the run is over, whatever its end (1.12): what waits on crom_turns_next then
/// gets CROM_TICK_STOP. `error` (may be NULL) gets why it failed: this call waits, and is
/// made away from the thread that reads crom_last_error. crom_turns_start and
/// crom_turns_join, in one call.
#[no_mangle]
pub unsafe extern "C" fn crom_turns_run(
    turns: *const crom_turns_t,
    components: *const *mut crom_component_t,
    count: usize,
    reports: *mut crom_run_report_t,
    report_count: usize,
    error: *mut *mut c_char,
) -> crom_status_t {
    // SAFETY: the header's contract, as crom_turns_start and crom_turns_join take them.
    unsafe {
        match crom_turns_start(turns, components, count, reports, report_count) {
            CROM_OK => crom_turns_join(turns, error),
            failed => {
                let told = crate::Out::new(error);
                crate::tell(told, failed)
            }
        }
    }
}

/// Starts `components` as crom_turns_run does, in a thread of CROM, and returns at once
/// (1.14): the turns end when the run is over, and crom_turns_join gives how it ended. The
/// components and the reports stay alive until crom_turns_join (or crom_turns_destroy)
/// returns. One run per turns.
#[no_mangle]
pub unsafe extern "C" fn crom_turns_start(
    turns: *const crom_turns_t,
    components: *const *mut crom_component_t,
    count: usize,
    reports: *mut crom_run_report_t,
    report_count: usize,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, and the rest as
        // crom_run_components takes them, alive until the run is joined.
        let turns = unsafe { shared(turns, "turns")? };
        let mut run = turns.run.lock().unwrap_or_else(PoisonError::into_inner);
        if run.is_some() || turns.inner.over() {
            return Err(argument("these turns already had their run"));
        }
        let (list, room) = (components as usize, reports as usize);
        // The text of its failure is read in the thread of the run, where it was said.
        let started = turns.inner.start(move || {
            let none = (std::ptr::null(), std::ptr::null());
            let (list, room) = (list as *const *mut crom_component_t, room as *mut crom_run_report_t);
            // SAFETY: what the caller gave, alive until this run is joined (the header says so).
            unsafe {
                let status = crom_run_components(list, count, none.0, 0, none.1, 0, room, report_count);
                (status, std::ffi::CStr::from_ptr(crate::crom_last_error()).to_string_lossy().into_owned())
            }
        })?;
        *run = Some(started);
        Ok(())
    })
}

/// Waits for the run crom_turns_start started, and gives how it ended (1.14): at once once
/// crom_turns_next said CROM_TICK_STOP. `error` (may be NULL) gets why it failed.
#[no_mangle]
pub unsafe extern "C" fn crom_turns_join(turns: *const crom_turns_t, error: *mut *mut c_char) -> crom_status_t {
    // SAFETY: the header's contract: a handle made by this library and `error` if not null.
    let (told, status) = unsafe {
        let told = crate::Out::new(error);
        let status = match shared(turns, "turns") {
            Ok(turns) => {
                let started = turns.run.lock().unwrap_or_else(PoisonError::into_inner).take();
                match started.map(crom::turns::Started::join) {
                    Some(Ok((status, text))) => {
                        crate::remember(&text);
                        status
                    }
                    Some(Err(e)) => guard(|| Err(Fail::from(e))),
                    None => guard(|| Err(argument("these turns have no run to wait for"))),
                }
            }
            Err(fail) => guard(|| Err(fail)),
        };
        (told, status)
    };
    crate::tell(told, status)
}

/// A socket that becomes readable each time a turn is handed over and when the turns end
/// (1.14): for code that must never wait inside a call (Node). It reads it dry, then takes the
/// turns with crom_turns_next and a timeout of 0 until CROM_TICK_REST (or CROM_TICK_STOP).
/// Given once, to the caller, who closes it after crom_turns_destroy.
#[no_mangle]
pub unsafe extern "C" fn crom_turns_watch(turns: *const crom_turns_t, fd: *mut i32) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `fd`.
        let (turns, mut fd) = unsafe { (shared(turns, "turns")?, out(fd, "fd")?) };
        fd.put(std::os::fd::IntoRawFd::into_raw_fd(turns.inner.watch()?));
        Ok(())
    })
}

/// A stretch of the step of `id` in progress, between two readings of the monotonic clock:
/// in the trace of its cycle once it is answered (1.12).
#[no_mangle]
pub unsafe extern "C" fn crom_turns_trace(
    turns: *const crom_turns_t,
    id: u64,
    name: *const c_char,
    start_ns: u64,
    end_ns: u64,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a NUL-terminated name.
        let (turns, name) = unsafe { (shared(turns, "turns")?, text(name, "name")?) };
        turns.inner.trace_span(id, name, start_ns, end_ns)?;
        Ok(())
    })
}

/// Ends the turns: what waits for an answer is refused (a step fails, a transition is
/// refused), and crom_turns_next gives CROM_TICK_STOP from then on (1.12).
#[no_mangle]
pub unsafe extern "C" fn crom_turns_end(turns: *const crom_turns_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library.
        unsafe { shared(turns, "turns")? }.inner.end();
        Ok(())
    })
}

/// Destroys turns once no crom_turns_next waits on them and the runs that use them ended.
#[no_mangle]
pub unsafe extern "C" fn crom_turns_destroy(turns: *mut crom_turns_t) {
    if !turns.is_null() {
        // SAFETY: a non-null handle was made by crom_turns_create and is not used again.
        let owned = unsafe { Box::from_raw(turns) };
        owned.inner.end();
        // A run started and not joined: the turns are over, so it ends now.
        if let Some(started) = owned.run.lock().unwrap_or_else(PoisonError::into_inner).take() {
            let _ = started.join();
        }
        drop(owned);
    }
}

/// Runs activities and chains, each in a thread of its own, until one of them ends; this
/// thread drives the life cycle of `component`, which starts in `start_state` (0: active),
/// calling `transition` for each transition (NULL: they are simply made). Reports go to
/// `reports`: one per activity, then for each chain its whole and one per stage, up to
/// `report_count`. The activities and chains are used up.
#[no_mangle]
pub unsafe extern "C" fn crom_run(
    component: *mut crom_component_t,
    start_state: i32,
    transition: Option<crom_transition_fn>,
    user: *mut c_void,
    activities: *const *mut crom_activity_t,
    activity_count: usize,
    chains: *const *mut crom_chain_t,
    chain_count: usize,
    reports: *mut crom_run_report_t,
    report_count: usize,
) -> crom_status_t {
    guard(|| {
        let start = state_of(start_state, "start state");
        // Each handle of the lists is borrowed only while it is taken: one repeated is found
        // already taken.
        // SAFETY: the header's contract: handles made by this library, `activity_count` and
        // `chain_count` of them in the lists, and `report_count` writable reports at `reports`
        // if not null.
        let (component, start, taken_activities, taken_chains, reports) = unsafe {
            let component = if component.is_null() { crate::process()? } else { shared(component, "component")? };
            let start = start?.unwrap_or(State::Active);
            let (activity_list, chain_list) = (handles(activities, activity_count)?, handles(chains, chain_count)?);
            let taken_activities = activity_list
                .iter()
                .map(|p| shared(*p, "activity")?.take().ok_or_else(|| argument("an activity already ran")))
                .collect::<Result<Vec<_>, _>>()?;
            let taken_chains = chain_list
                .iter()
                .map(|p| handle(*p, "chain")?.inner.take().ok_or_else(|| argument("a chain already ran")))
                .collect::<Result<Vec<_>, _>>()?;
            (component, start, taken_activities, taken_chains, crate::sized::OutList::new(reports, report_count))
        };
        let mut reports = reports.map_err(|e| argument(&format!("reports: {e}")))?;
        // No lists (1.10, D-161): every activity the component keeps, with the start state
        // and the code for the transitions given here.
        if taken_activities.is_empty() && taken_chains.is_empty() {
            {
                let locked = component.locked();
                locked.start_in(start);
                if let Some(code) = transition {
                    let code = CTransitions { code, user };
                    locked.on_transition(move |t| code.call(t));
                }
            }
            let done = run_of_components(&[component], Vec::new(), Vec::new())?;
            put_reports(&done, reports.as_mut(), report_count);
            return Ok(());
        }
        let driver = crom::driver(&component.locked(), start)?;
        let loops = component.locked().take_event_loops();
        let code = Transitions { code: transition, user };
        let done = crom::drive(
            driver,
            move |t: Transition| match code.code {
                // SAFETY: the caller's code, given what it asked for.
                Some(f) if !unsafe { f(code.user, t as i32) } => Err(crom::refuse(format!("refused to {}", t.name()))),
                _ => Ok(()),
            },
            taken_activities,
            taken_chains,
            loops,
        )?;
        put_reports(&done, reports.as_mut(), report_count);
        Ok(())
    })
}

// Each activity; then each chain, as a whole and then each of its stages: as many as fit.
fn put_reports(done: &crom::Reports, mut reports: Option<&mut crate::sized::OutList<crom_run_report_t>>, count: usize) {
    let all = done
        .activities
        .iter()
        .chain(done.chains.iter().flat_map(|l| std::iter::once(&l.whole).chain(l.stages.iter().map(|(_, r)| r))));
    for (i, report) in all.enumerate().take(count) {
        if let Some(reports) = reports.as_mut() {
            reports.put(i, &report_c(report));
        }
    }
}

// A run of components (D-161): each is locked only while the run is made ready and while
// its code for the transitions is given back, never while it runs, so that its steps may
// call it.
fn run_of_components(
    components: &[&crom_component_t],
    activities: Vec<Activity<'static>>,
    chains: Vec<crom::Chain<'static>>,
) -> Result<crom::Reports, Fail> {
    for (i, a) in components.iter().enumerate() {
        if components[..i].iter().any(|b| std::ptr::eq(*a, *b)) {
            return Err(argument("a component is given twice to one run"));
        }
    }
    let planned = {
        let locked: Vec<_> = components.iter().map(|c| c.locked()).collect();
        let refs: Vec<&crom::Component> = locked.iter().map(|guard| &**guard).collect();
        crom::plan_run(&refs, activities, chains)?
    };
    let (result, codes) = planned.run();
    let locked: Vec<_> = components.iter().map(|c| c.locked()).collect();
    let refs: Vec<&crom::Component> = locked.iter().map(|guard| &**guard).collect();
    codes.give_back(&refs);
    Ok(result?)
}

/// Runs several components (1.10, D-161): every activity each keeps, the activities and
/// chains given, each in a thread of its own (or one in this thread, if its schedule says
/// so), until one of them ends; this thread drives the life cycle of each component, from
/// the state and with the code it was given (`crom_component_start_in`,
/// `crom_component_on_transition`). Reports as `crom_run`: kept activities first.
#[no_mangle]
pub unsafe extern "C" fn crom_run_components(
    components: *const *mut crom_component_t,
    component_count: usize,
    activities: *const *mut crom_activity_t,
    activity_count: usize,
    chains: *const *mut crom_chain_t,
    chain_count: usize,
    reports: *mut crom_run_report_t,
    report_count: usize,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: handles made by this library, as many as each count
        // says, and `report_count` writable reports at `reports` if not null.
        let (components, taken_activities, taken_chains, reports) = unsafe {
            let components = handles(components, component_count)?
                .iter()
                .map(|p| shared(*p, "component"))
                .collect::<Result<Vec<_>, _>>()?;
            let taken_activities = handles(activities, activity_count)?
                .iter()
                .map(|p| shared(*p, "activity")?.take().ok_or_else(|| argument("an activity already ran")))
                .collect::<Result<Vec<_>, _>>()?;
            let taken_chains = handles(chains, chain_count)?
                .iter()
                .map(|p| handle(*p, "chain")?.inner.take().ok_or_else(|| argument("a chain already ran")))
                .collect::<Result<Vec<_>, _>>()?;
            (components, taken_activities, taken_chains, crate::sized::OutList::new(reports, report_count))
        };
        let mut reports = reports.map_err(|e| argument(&format!("reports: {e}")))?;
        let done = run_of_components(&components, taken_activities, taken_chains)?;
        put_reports(&done, reports.as_mut(), report_count);
        Ok(())
    })
}

// The code of a component for its transitions, as the caller gave it (1.10, D-161).
#[derive(Clone, Copy)]
struct CTransitions {
    code: crom_transition_fn,
    user: *mut c_void,
}

// SAFETY: the code and what it is given are the caller's, who lets them be called from the
// thread that drives the run (the header says so).
unsafe impl Send for CTransitions {}

impl CTransitions {
    fn call(&self, transition: Transition) -> Result<(), crom::Error> {
        // SAFETY: the caller's code, given what it asked for.
        if unsafe { (self.code)(self.user, transition as i32) } {
            Ok(())
        } else {
            Err(crom::refuse(format!("refused to {}", transition.name())))
        }
    }
}

/// The state a run of components starts this component in (1.10, D-161): a `CROM_STATE_`
/// value, or zero for active.
#[no_mangle]
pub unsafe extern "C" fn crom_component_start_in(component: *mut crom_component_t, state: i32) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library.
        let component = unsafe { shared(component, "component")? };
        let state = state_of(state, "start state")?.unwrap_or(State::Active);
        component.locked().start_in(state);
        Ok(())
    })
}

/// The code of this component for its transitions in a run of components (1.10, D-161),
/// called with `user` in the thread that drives the run, with no step of any of its
/// activities in progress: whether it accepts each. NULL: they are simply made.
#[no_mangle]
pub unsafe extern "C" fn crom_component_on_transition(
    component: *mut crom_component_t,
    transition: Option<crom_transition_fn>,
    user: *mut c_void,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library.
        let component = unsafe { shared(component, "component")? };
        match transition {
            Some(code) => {
                let code = CTransitions { code, user };
                component.locked().on_transition(move |t| code.call(t));
            }
            None => component.locked().no_transition_code(),
        }
        Ok(())
    })
}

/// A trigger of this component between its activities and the steps of chains that are of
/// it, each in its own thread (1.10, D-161): named in `raises` and `on` of their stages.
/// Destroyed with `crom_trigger_destroy`, after the runs that use it.
#[no_mangle]
pub unsafe extern "C" fn crom_component_trigger(
    component: *mut crom_component_t,
    name: *const c_char,
    created: *mut *mut crom_trigger_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated text
        // and a writable `created`.
        let (component, name, mut created) =
            unsafe { (shared(component, "component")?, text(name, "name")?, out(created, "trigger")?) };
        let inner = component.locked().trigger(name)?;
        created.put(Box::into_raw(Box::new(crom_trigger_t { inner })));
        Ok(())
    })
}

/// A guarded state of this component (1.10, D-161): a run of components shares it among
/// the activities of the component and the chains with a step of it, with no list of users.
/// Destroyed with `crom_guarded_destroy`.
#[no_mangle]
pub unsafe extern "C" fn crom_component_guarded(
    component: *mut crom_component_t,
    name: *const c_char,
    created: *mut *mut crom_guarded_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated text
        // and a writable `created`.
        let (component, name, mut created) =
            unsafe { (shared(component, "component")?, text(name, "name")?, out(created, "guarded")?) };
        let inner = component.locked().guarded(name, ())?;
        created.put(Box::into_raw(Box::new(crom_guarded_t { inner })));
        Ok(())
    })
}

/// This component uses `guarded` too (1.14, D-167): one made by another component or by
/// nobody. A run shares it among the activities and the chains with a step of every
/// component of the run that uses it. Said again, nothing changes.
#[no_mangle]
pub unsafe extern "C" fn crom_component_uses_guarded(
    component: *mut crom_component_t,
    guarded: *const crom_guarded_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: handles made by this library.
        let (component, guarded) = unsafe { (shared(component, "component")?, shared(guarded, "guarded")?) };
        component.locked().uses(&guarded.inner);
        Ok(())
    })
}

#[derive(Clone, Copy)]
struct Transitions {
    code: Option<crom_transition_fn>,
    user: *mut c_void,
}

unsafe fn handles<'a, T>(list: *const *mut T, count: usize) -> Result<&'a [*mut T], Fail> {
    if count == 0 {
        return Ok(&[]);
    }
    if list.is_null() {
        return Err(argument("a list of handles is null"));
    }
    // SAFETY: a non-null pointer refers to `count` handles, as the header requires.
    let all = unsafe { std::slice::from_raw_parts(list, count) };
    if all.iter().any(|p| p.is_null()) {
        return Err(argument("a handle in the list is null"));
    }
    Ok(all)
}

pub(crate) fn report_c(r: &RunReport) -> crom_run_report_t {
    let ns = |d: Duration| crom::Duration::from(d).nanoseconds();
    crom_run_report_t {
        size: std::mem::size_of::<crom_run_report_t>(),
        stop: stop_code(r.stop),
        steps: r.steps,
        held: r.held,
        deadline_misses: r.deadline_misses,
        skipped: r.skipped,
        max_step_ns: ns(r.max_step),
        max_late_ns: ns(r.max_late),
        realtime_priority: r.realtime.unwrap_or(0),
        budget_overruns: r.budget_overruns,
        allocations: r.allocations,
        name: crate::c_name(&r.name),
        withheld: r.withheld,
    }
}

/// Makes the run of the step in progress its last one: the run ends.
#[no_mangle]
pub unsafe extern "C" fn crom_step_stop(step: *mut crom_step_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: the handle of the step in progress, whose context
        // outlives the call.
        let ctx = unsafe { &*handle(step, "step")?.ctx.cast::<Ctx<'_>>() };
        ctx.stop();
        Ok(())
    })
}

/// Records in the execution trace a stretch of the step in progress, between two readings
/// of `crom_monotonic_ns`.
#[no_mangle]
pub unsafe extern "C" fn crom_step_trace(
    step: *mut crom_step_t,
    name: *const c_char,
    start_ns: u64,
    end_ns: u64,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: the handle of the step in progress, whose context
        // outlives the call, and a NUL-terminated text.
        let (ctx, name) = unsafe { (&*handle(step, "step")?.ctx.cast::<Ctx<'_>>(), text(name, "name")?) };
        if name.is_empty() {
            return Err(argument("the name of a span is empty"));
        }
        ctx.trace_span(name, start_ns, end_ns);
        Ok(())
    })
}

// ---- Shared states and mailboxes, in bytes ----

/// A shared state of encoded messages.
pub struct crom_shared_t {
    inner: SharedBytes,
}
/// Its writer.
pub struct crom_shared_writer_t {
    inner: SharedBytesWriter,
}
/// A reader of it.
pub struct crom_shared_reader_t {
    inner: SharedBytesReader,
}
/// A mailbox of encoded messages.
pub struct crom_mailbox_t {
    inner: MailboxBytes,
}
/// A sender to it.
pub struct crom_mailbox_sender_t {
    inner: MailboxBytesSender,
}
/// Its receiver.
pub struct crom_mailbox_receiver_t {
    inner: MailboxBytesReceiver,
}

macro_rules! destroy {
    ($name:ident, $type:ty) => {
        /// Destroys the handle.
        #[no_mangle]
        pub unsafe extern "C" fn $name(handle: *mut $type) {
            if !handle.is_null() {
                // SAFETY: a non-null handle was created by this library and is not used again.
                drop(unsafe { Box::from_raw(handle) });
            }
        }
    };
}

destroy!(crom_shared_destroy, crom_shared_t);
destroy!(crom_shared_writer_destroy, crom_shared_writer_t);
destroy!(crom_shared_reader_destroy, crom_shared_reader_t);
destroy!(crom_mailbox_destroy, crom_mailbox_t);
destroy!(crom_mailbox_sender_destroy, crom_mailbox_sender_t);
destroy!(crom_mailbox_receiver_destroy, crom_mailbox_receiver_t);

/// Large state shared by activities (D-98): the lock with priority inheritance, who may
/// use it and its measures. The state itself is the caller's, reached inside its `with`.
pub struct crom_guarded_t {
    inner: Guarded<()>,
}

/// What a guarded state measured.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct crom_guarded_stats_t {
    /// Its size in bytes (Aud-23): what the library wrote of it, or, where the caller
    /// gives the memory, how much of it the caller knows (its `CROM_..._INIT` sets it).
    pub size: usize,
    /// Times it was used.
    pub uses: u64,
    /// How many of them found it held by another and waited.
    pub waits: u64,
    /// The longest wait.
    pub max_wait_ns: i64,
    /// The longest it was held.
    pub max_hold_ns: i64,
    /// Holds longer than its declared most (ABI 1.1, D-139).
    pub hold_overruns: u64,
}

destroy!(crom_guarded_destroy, crom_guarded_t);

/// A guarded state called `name` (letters, digits and `_`), shared by nobody yet: any
/// thread may use it until `crom_guarded_share` says who.
#[no_mangle]
pub unsafe extern "C" fn crom_guarded_create(name: *const c_char, created: *mut *mut crom_guarded_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a NUL-terminated text and a writable `created`.
        let (mut created, name) = unsafe { (out(created, "guarded")?, text(name, "name")?) };
        let inner = Guarded::new(name, (), &[])?;
        created.put(Box::into_raw(Box::new(crom_guarded_t { inner })));
        Ok(())
    })
}

/// The activities and chains that use it, before they run: from then on, while they run,
/// only them. Said again only while none of those it had runs.
#[no_mangle]
pub unsafe extern "C" fn crom_guarded_share(
    guarded: *const crom_guarded_t,
    activities: *const *mut crom_activity_t,
    activity_count: usize,
    chains: *const *mut crom_chain_t,
    chain_count: usize,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: handles made by this library, `activity_count` and
        // `chain_count` of them in the lists (as `crom_run` takes them).
        let (guarded, users) = unsafe {
            let ran = || argument("an activity or a chain that already ran shares nothing any more");
            let mut users = Vec::with_capacity(activity_count.saturating_add(chain_count).min(64));
            for p in handles(activities, activity_count)? {
                let activity = shared(*p, "activity")?;
                if activity.kept.lock().unwrap_or_else(PoisonError::into_inner).is_none() {
                    return Err(ran());
                }
                users.push(&activity.owner);
            }
            for p in handles(chains, chain_count)? {
                users.push(shared(*p, "chain")?.inner.as_ref().ok_or_else(ran)?.owner());
            }
            (shared(guarded, "guarded")?, users)
        };
        guarded.inner.share(&users)?;
        Ok(())
    })
}

/// Calls `body(user)` holding the state: see [`crom::Guarded::with`]. `CROM_ERR_ACTIVITY`,
/// and `body` is not called, from an activity not declared, from another thread while they
/// run, or inside another `crom_guarded_with`.
#[no_mangle]
pub unsafe extern "C" fn crom_guarded_with(
    guarded: *const crom_guarded_t,
    body: Option<unsafe extern "C" fn(user: *mut c_void)>,
    user: *mut c_void,
) -> crom_status_t {
    guard(|| {
        // Used by several threads at once: only shared.
        // SAFETY: the header's contract: a handle made by this library, alive until destroyed.
        let guarded = unsafe { shared(guarded, "guarded")? };
        let body = body.ok_or_else(|| argument("body is null"))?;
        // SAFETY: the header's contract: `body` takes `user`, and returns (C++ catches inside).
        guarded.inner.with(|()| unsafe { body(user) })?;
        Ok(())
    })
}

/// From inside `body` of `crom_guarded_with`, for code that did not finish (an exception
/// caught by the binding): the state is poisoned, `CROM_ERR_POISONED` for whoever uses it
/// until `crom_guarded_recover` (1.14, D-168). `CROM_ERR_ACTIVITY` from outside its `body`.
#[no_mangle]
pub unsafe extern "C" fn crom_guarded_poison(guarded: *const crom_guarded_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, alive until destroyed.
        let guarded = unsafe { shared(guarded, "guarded")? };
        guarded.inner.poison_inside()?;
        Ok(())
    })
}

/// Calls `body(user)` holding the state, as it was left, to check it or build it again, and
/// then it is reached as before: see [`crom::Guarded::recover`] (1.14, D-168).
#[no_mangle]
pub unsafe extern "C" fn crom_guarded_recover(
    guarded: *const crom_guarded_t,
    body: Option<unsafe extern "C" fn(user: *mut c_void)>,
    user: *mut c_void,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, alive until destroyed.
        let guarded = unsafe { shared(guarded, "guarded")? };
        let body = body.ok_or_else(|| argument("body is null"))?;
        // SAFETY: the header's contract: `body` takes `user`, and returns (C++ catches inside).
        guarded.inner.recover(|()| unsafe { body(user) })?;
        Ok(())
    })
}

/// What it measured.
#[no_mangle]
pub unsafe extern "C" fn crom_guarded_stats(
    guarded: *const crom_guarded_t,
    stats: *mut crom_guarded_stats_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `stats`.
        let (guarded, mut stats) = unsafe {
            (shared(guarded, "guarded")?, crate::sized::Out::new(stats).ok_or_else(|| argument("stats is null"))?)
        };
        let s = guarded.inner.stats();
        let ns = |d: Duration| i64::try_from(d.as_nanos()).unwrap_or(i64::MAX);
        stats
            .put(&crom_guarded_stats_t {
                size: std::mem::size_of::<crom_guarded_stats_t>(),
                uses: s.uses,
                waits: s.waits,
                max_wait_ns: ns(s.max_wait),
                max_hold_ns: ns(s.max_hold),
                hold_overruns: s.hold_overruns,
            })
            .map_err(|e| argument(&format!("stats: {e}")))?;
        Ok(())
    })
}

/// Declares the most any `crom_guarded_with` holds it, `most_ns` > 0, before its users run:
/// see [`crom::Guarded::max_hold`] (ABI 1.1, D-139).
#[no_mangle]
pub unsafe extern "C" fn crom_guarded_set_max_hold(guarded: *const crom_guarded_t, most_ns: i64) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, alive until destroyed.
        let guarded = unsafe { shared(guarded, "guarded")? };
        let most = u64::try_from(most_ns)
            .ok()
            .filter(|&ns| ns > 0)
            .ok_or_else(|| argument("the most it is held must be more than zero"))?;
        guarded.inner.max_hold(Duration::from_nanos(most))?;
        Ok(())
    })
}

/// Declares the most `holder` holds it, `most_ns` >= 0 (0: it never holds it), before its
/// users run: see [`crom::Guarded::max_hold_of`] (ABI 1.14, D-139).
#[no_mangle]
pub unsafe extern "C" fn crom_guarded_set_max_hold_of(
    guarded: *const crom_guarded_t,
    holder: *const c_char,
    most_ns: i64,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a NUL-terminated text.
        let (guarded, holder) = unsafe { (shared(guarded, "guarded")?, text(holder, "holder")?) };
        let most = u64::try_from(most_ns).map_err(|_| argument("the most it is held cannot be negative"))?;
        guarded.inner.max_hold_of(holder, Duration::from_nanos(most))?;
        Ok(())
    })
}

/// A shared state called `name`, for messages of `capacity` bytes at most.
#[no_mangle]
pub unsafe extern "C" fn crom_shared_create(
    name: *const c_char,
    capacity: usize,
    shared: *mut *mut crom_shared_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a NUL-terminated text and a writable `shared`.
        let (mut shared, name) = unsafe { (out(shared, "shared")?, text(name, "name")?) };
        shared.put(Box::into_raw(Box::new(crom_shared_t { inner: SharedBytes::new(name, capacity)? })));
        Ok(())
    })
}

/// Its writer: there is one.
#[no_mangle]
pub unsafe extern "C" fn crom_shared_writer(
    shared: *mut crom_shared_t,
    writer: *mut *mut crom_shared_writer_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `writer`.
        let (mut writer, shared) = unsafe { (out(writer, "writer")?, handle(shared, "shared")?) };
        writer.put(Box::into_raw(Box::new(crom_shared_writer_t { inner: shared.inner.writer()? })));
        Ok(())
    })
}

/// One more reader (at most 16).
#[no_mangle]
pub unsafe extern "C" fn crom_shared_reader(
    shared: *mut crom_shared_t,
    reader: *mut *mut crom_shared_reader_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `reader`.
        let (mut reader, shared) = unsafe { (out(reader, "reader")?, handle(shared, "shared")?) };
        reader.put(Box::into_raw(Box::new(crom_shared_reader_t { inner: shared.inner.reader()? })));
        Ok(())
    })
}

/// Makes `len` bytes at `data` the latest message; its number in `seq` (may be NULL).
#[no_mangle]
pub unsafe extern "C" fn crom_shared_publish(
    writer: *mut crom_shared_writer_t,
    data: *const u8,
    len: usize,
    seq: *mut u64,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, `len` readable bytes
        // and a writable `seq` if not null.
        let (writer, data, seq) = unsafe { (handle(writer, "writer")?, bytes(data, len, "data")?, Out::new(seq)) };
        put_maybe(seq, writer.inner.publish(data)?);
        Ok(())
    })
}

// The latest message or the next one, if any: `data` and `len` are only written then.
fn give_message(
    got: Option<&[u8]>,
    mut data: Out<'_, *const u8>,
    mut len: Out<'_, usize>,
    mut available: Out<'_, bool>,
) {
    available.put(got.is_some());
    if let Some(bytes) = got {
        data.put(bytes.as_ptr());
        len.put(bytes.len());
    }
}

/// The latest message: `*available` false before the first. Inside a step it is the one
/// there was when the cycle began. Valid until the next call on this reader.
#[no_mangle]
pub unsafe extern "C" fn crom_shared_get(
    reader: *mut crom_shared_reader_t,
    data: *mut *const u8,
    len: *mut usize,
    seq: *mut u64,
    available: *mut bool,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, three writable
        // outputs and a writable `seq` if not null.
        let (data, len, available, reader, seq) = unsafe {
            (
                out(data, "data")?,
                out(len, "len")?,
                out(available, "available")?,
                handle(reader, "reader")?,
                Out::new(seq),
            )
        };
        give_message(reader.inner.get(), data, len, available);
        put_maybe(seq, reader.inner.seq());
        Ok(())
    })
}

/// A mailbox called `name` for `capacity` messages of `size` bytes at most.
#[no_mangle]
pub unsafe extern "C" fn crom_mailbox_create(
    name: *const c_char,
    capacity: usize,
    size: usize,
    mailbox: *mut *mut crom_mailbox_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a NUL-terminated text and a writable `mailbox`.
        let (mut mailbox, name) = unsafe { (out(mailbox, "mailbox")?, text(name, "name")?) };
        mailbox.put(Box::into_raw(Box::new(crom_mailbox_t { inner: MailboxBytes::new(name, capacity, size)? })));
        Ok(())
    })
}

/// A sender: as many as wanted.
#[no_mangle]
pub unsafe extern "C" fn crom_mailbox_sender(
    mailbox: *mut crom_mailbox_t,
    sender: *mut *mut crom_mailbox_sender_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `sender`.
        let (mut sender, mailbox) = unsafe { (out(sender, "sender")?, handle(mailbox, "mailbox")?) };
        sender.put(Box::into_raw(Box::new(crom_mailbox_sender_t { inner: mailbox.inner.sender() })));
        Ok(())
    })
}

/// Its receiver: there is one.
#[no_mangle]
pub unsafe extern "C" fn crom_mailbox_receiver(
    mailbox: *mut crom_mailbox_t,
    receiver: *mut *mut crom_mailbox_receiver_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `receiver`.
        let (mut receiver, mailbox) = unsafe { (out(receiver, "receiver")?, handle(mailbox, "mailbox")?) };
        receiver.put(Box::into_raw(Box::new(crom_mailbox_receiver_t { inner: mailbox.inner.receiver()? })));
        Ok(())
    })
}

/// Puts `len` bytes at `data` in the mailbox: `*sent` false if it is full. Never waits.
/// One sender may be used from several threads at once.
#[no_mangle]
pub unsafe extern "C" fn crom_mailbox_send(
    sender: *mut crom_mailbox_sender_t,
    data: *const u8,
    len: usize,
    sent: *mut bool,
) -> crom_status_t {
    guard(|| {
        // A sender may be used from several threads at once: only shared, never `&mut`.
        // SAFETY: the header's contract: a handle made by this library, alive until destroyed,
        // `len` readable bytes and a writable `sent`.
        let (mut sent, sender, data) =
            unsafe { (out(sent, "sent")?, shared(sender, "sender")?, bytes(data, len, "data")?) };
        sent.put(sender.inner.send(data)?);
        Ok(())
    })
}

/// The next message, in the order they were sent: `*available` false when there is none.
/// Valid until the next call on this receiver.
#[no_mangle]
pub unsafe extern "C" fn crom_mailbox_take(
    receiver: *mut crom_mailbox_receiver_t,
    data: *mut *const u8,
    len: *mut usize,
    available: *mut bool,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and three writable outputs.
        let (data, len, available, receiver) = unsafe {
            (out(data, "data")?, out(len, "len")?, out(available, "available")?, handle(receiver, "receiver")?)
        };
        give_message(receiver.inner.take()?, data, len, available);
        Ok(())
    })
}

/// The buffer to fill with the next value of a shared state whose values the program keeps
/// (made with `capacity` 0): no reader looks at it until `crom_shared_commit`.
#[no_mangle]
pub unsafe extern "C" fn crom_shared_begin(writer: *mut crom_shared_writer_t, idx: *mut u32) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `idx`.
        let (mut idx, writer) = unsafe { (out(idx, "idx")?, handle(writer, "writer")?) };
        idx.put(writer.inner.begin()?);
        Ok(())
    })
}

/// Makes the buffer of `crom_shared_begin` the latest; its number in `seq` (may be NULL).
#[no_mangle]
pub unsafe extern "C" fn crom_shared_commit(writer: *mut crom_shared_writer_t, seq: *mut u64) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `seq`
        // if not null.
        let (writer, seq) = unsafe { (handle(writer, "writer")?, Out::new(seq)) };
        put_maybe(seq, writer.inner.commit()?);
        Ok(())
    })
}

/// The buffer of the latest value of a shared state whose values the program keeps, and
/// its number: `*available` false before the first. It stays pinned until the next call
/// on this reader. Inside a step it is the one there was when the cycle began.
#[no_mangle]
pub unsafe extern "C" fn crom_shared_pin(
    reader: *mut crom_shared_reader_t,
    idx: *mut u32,
    seq: *mut u64,
    available: *mut bool,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, two writable outputs
        // and a writable `seq` if not null.
        let (mut idx, mut available, reader, seq) =
            unsafe { (out(idx, "idx")?, out(available, "available")?, handle(reader, "reader")?, Out::new(seq)) };
        let pinned = reader.inner.pin()?;
        available.put(pinned.is_some());
        if let Some((buffer, number)) = pinned {
            idx.put(buffer);
            put_maybe(seq, number);
        }
        Ok(())
    })
}

/// A cell for the next message of a mailbox whose messages the program keeps (made with
/// `size` 0): `*claimed` false if it is full. The cell is the caller's until it commits
/// `*pos`, which it must. One sender may be used from several threads at once.
#[no_mangle]
pub unsafe extern "C" fn crom_mailbox_claim(
    sender: *mut crom_mailbox_sender_t,
    pos: *mut u64,
    cell: *mut u32,
    claimed: *mut bool,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, alive until destroyed,
        // and three writable outputs.
        let (mut pos, mut cell, mut claimed, sender) =
            unsafe { (out(pos, "pos")?, out(cell, "cell")?, out(claimed, "claimed")?, shared(sender, "sender")?) };
        let got = sender.inner.claim()?;
        claimed.put(got.is_some());
        if let Some((at, index)) = got {
            pos.put(at);
            cell.put(u32::try_from(index).map_err(|_| argument("the mailbox is too large"))?);
        }
        Ok(())
    })
}

/// Sends the message put in the cell claimed for `pos`.
#[no_mangle]
pub unsafe extern "C" fn crom_mailbox_commit(sender: *mut crom_mailbox_sender_t, pos: u64) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, alive until destroyed.
        unsafe { shared(sender, "sender")? }.inner.commit(pos);
        Ok(())
    })
}

/// The cell of the next message of a mailbox whose messages the program keeps: `*available`
/// false when there is none. The same until `crom_mailbox_release`.
#[no_mangle]
pub unsafe extern "C" fn crom_mailbox_peek(
    receiver: *mut crom_mailbox_receiver_t,
    cell: *mut u32,
    available: *mut bool,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and two writable outputs.
        let (mut cell, mut available, receiver) =
            unsafe { (out(cell, "cell")?, out(available, "available")?, handle(receiver, "receiver")?) };
        let next = receiver.inner.peek()?;
        available.put(next.is_some());
        if let Some(index) = next {
            cell.put(u32::try_from(index).map_err(|_| argument("the mailbox is too large"))?);
        }
        Ok(())
    })
}

/// Takes the message of `crom_mailbox_peek`: its cell is free again. `*taken` (may be NULL)
/// false if there was none.
#[no_mangle]
pub unsafe extern "C" fn crom_mailbox_release(
    receiver: *mut crom_mailbox_receiver_t,
    taken: *mut bool,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `taken`
        // if not null.
        let (receiver, taken) = unsafe { (handle(receiver, "receiver")?, Out::new(taken)) };
        put_maybe(taken, receiver.inner.release()?);
        Ok(())
    })
}
