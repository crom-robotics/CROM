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

//! Activities, loops and what they share without locks, through the C interface (D-87):
//! the core runs them, and calls the code of each language back for each step and each
//! transition. The handles a run is given must outlive it and are used only by the
//! threads of the run while it lasts, as the header says.

use crate::{
    argument, crom_component_t, crom_in_t, crom_out_t, crom_run_report_t, crom_status_t, crom_tick_t, guard, handle,
    required, schedule_of, stop_code, text, Fail, TfList, CROM_OK, CROM_TICK_STEP,
};
use crom::{
    Activity, Ctx, Cycle, Error, Event, Loop, MailboxBytes, MailboxBytesReceiver, MailboxBytesSender, Port, Ports,
    RunReport, SharedBytes, SharedBytesReader, SharedBytesWriter, State, Transition,
};
use std::ffi::{c_char, c_void};
use std::sync::{PoisonError, Weak};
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

/// A port given to a stage or an activity: what it is, and its handle.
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
/// The code of a transition: whether it accepts it (a `crom_transition_t`).
pub type crom_transition_fn = unsafe extern "C" fn(user: *mut c_void, transition: i32) -> bool;

/// One component in a loop, or what an activity does.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct crom_stage_t {
    /// Whose cycles they are (a loop); ignored for an activity.
    pub component: *mut crom_component_t,
    /// Not its main cycles but others with this name (a loop); NULL for the main ones.
    pub cycle: *const c_char,
    /// Its own period (no shorter than the loop's); 0 for the loop's.
    pub period_ns: i64,
    /// Its own deadline; 0 for the loop's.
    pub deadline_ns: i64,
    /// The state it starts in (a `crom_state_t`); 0 for the loop's.
    pub start_state: i32,
    /// Its ports: they become the loop's or the activity's.
    pub ports: *const crom_port_t,
    /// How many.
    pub port_count: usize,
    /// Its step.
    pub step: Option<crom_step_fn>,
    /// Its code for the transitions (a loop); NULL: they are simply made.
    pub transition: Option<crom_transition_fn>,
    /// Given back to `step` and `transition`.
    pub user: *mut c_void,
}

/// A loop: components one after the other, in a thread of its own.
pub struct crom_loop_t {
    inner: Option<Loop<'static>>,
}

/// An activity of a component.
pub struct crom_activity_t {
    inner: Option<Activity<'static>>,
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
                }
            };
            if let Some(port) = port {
                f(port);
            }
        }
        let buffers = self.tfs.lock().unwrap_or_else(PoisonError::into_inner);
        for buffer in buffers.iter().filter_map(Weak::upgrade) {
            f(&mut *buffer.lock().unwrap_or_else(PoisonError::into_inner));
        }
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
        let tick = crom_tick_t {
            kind: CROM_TICK_STEP,
            stop: 0,
            cycle: ctx.cycle(),
            now_ns: ctx.now_ns(),
            late_ns: i64::try_from(ctx.late().as_nanos()).unwrap_or(i64::MAX),
        };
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
                    Err(Error::Argument(format!("{label} refused to {}", transition.name())))
                }
                _ => Ok(()),
            },
        }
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
                other => return Err(argument(&format!("{other} is not a kind of port"))),
            })
        })
        .collect()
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

/// Makes a loop called `name` with the rate, deadline and real time of `schedule`.
#[no_mangle]
pub unsafe extern "C" fn crom_loop_create(
    name: *const c_char,
    schedule: *const crate::crom_schedule_t,
    created: *mut *mut crom_loop_t,
) -> crom_status_t {
    guard(|| {
        let out = required(created, "loop")?;
        // SAFETY: forwarded from the caller.
        let (name, schedule) = unsafe { (text(name, "name")?, schedule_of(schedule)?) };
        let inner = Loop::new(name, schedule);
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(Box::into_raw(Box::new(crom_loop_t { inner: Some(inner) }))) };
        Ok(())
    })
}

/// Adds a component at the end of a loop.
#[no_mangle]
pub unsafe extern "C" fn crom_loop_add(looped: *mut crom_loop_t, stage: *const crom_stage_t) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        let looped = unsafe { handle(looped, "loop") }?;
        let inner = looped.inner.as_mut().ok_or_else(|| argument("the loop already ran"))?;
        // SAFETY: a non-null pointer refers to a readable stage, as the header requires.
        let stage = unsafe { stage.as_ref() }.ok_or_else(|| argument("stage is null"))?;
        // SAFETY: a non-null handle was created by this library and lives until it is destroyed.
        let component = unsafe { stage.component.as_ref() }.ok_or_else(|| argument("stage: component is null"))?;
        let cycle_name = if stage.cycle.is_null() {
            None
        } else {
            // SAFETY: forwarded from the caller.
            Some(unsafe { text(stage.cycle, "stage: cycle") }?)
        };
        let step = stage.step.ok_or_else(|| argument("stage: step is null"))?;
        // SAFETY: forwarded from the caller.
        let list = unsafe { port_list(stage.ports, stage.port_count) }?;
        let schedule = inner
            .schedule()
            .for_stage(
                duration_of(stage.period_ns, "stage: period")?,
                duration_of(stage.deadline_ns, "stage: deadline")?,
                state_of(stage.start_state, "stage: start state")?,
                stage.transition.is_some(),
            )
            .map_err(|reason| argument(&format!("stage: {reason}")))?;
        let (cycle, tfs, label) = {
            let locked = component.locked();
            let mut label = crom_core_name(&locked)?;
            let cycle = match cycle_name {
                Some(name) => {
                    label = format!("{label}:{name}");
                    Cycle::for_component_as(&locked, name, schedule)?
                }
                None => Cycle::for_component(&locked, schedule)?,
            };
            (cycle, component.tfs_of(cycle_name.unwrap_or("")), label)
        };
        let code = Code { step, transition: stage.transition, user: stage.user };
        let named = label.clone();
        inner.add_cycle(&label, cycle, RawPorts { list, tfs }, move |event, _: &mut RawPorts| {
            code.event(&named, event)
        })?;
        Ok(())
    })
}

fn crom_core_name(component: &crom::Component) -> Result<String, Fail> {
    let ns = component.namespace();
    let name = component.name();
    Ok(if ns == "/" { format!("/{name}") } else { format!("{ns}/{name}") })
}

/// Runs a loop in this thread until it is told to stop: its report, and one per stage (up
/// to `stage_count`, in the order they were added). The loop is used up.
#[no_mangle]
pub unsafe extern "C" fn crom_loop_run(
    looped: *mut crom_loop_t,
    whole: *mut crom_run_report_t,
    stages: *mut crom_run_report_t,
    stage_count: usize,
) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        let looped = unsafe { handle(looped, "loop") }?;
        let inner = looped.inner.take().ok_or_else(|| argument("the loop already ran"))?;
        let report = inner.run_alone()?;
        if !whole.is_null() {
            // SAFETY: a non-null pointer refers to a writable report, as the header requires.
            unsafe { whole.write(report_c(&report.whole)) };
        }
        if !stages.is_null() {
            for (i, (_, stage)) in report.stages.iter().enumerate().take(stage_count) {
                // SAFETY: a non-null pointer refers to `stage_count` writable reports.
                unsafe { stages.add(i).write(report_c(stage)) };
            }
        }
        Ok(())
    })
}

/// Destroys a loop (one that ran, or never did).
#[no_mangle]
pub unsafe extern "C" fn crom_loop_destroy(looped: *mut crom_loop_t) {
    if !looped.is_null() {
        // SAFETY: a non-null handle was created by crom_loop_create and is not used again.
        drop(unsafe { Box::from_raw(looped) });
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
        let out = required(created, "activity")?;
        // SAFETY: forwarded from the caller.
        let (component, name, schedule) =
            unsafe { (crate::shared(component)?, text(name, "name")?, schedule_of(schedule)?) };
        // SAFETY: a non-null pointer refers to a readable stage, as the header requires.
        let stage = unsafe { stage.as_ref() }.ok_or_else(|| argument("stage is null"))?;
        let step = stage.step.ok_or_else(|| argument("stage: step is null"))?;
        // SAFETY: forwarded from the caller.
        let list = unsafe { port_list(stage.ports, stage.port_count) }?;
        let (cycle, label) = {
            let locked = component.locked();
            let label = format!("{}:{name}", crom_core_name(&locked)?);
            let schedule = schedule.managed(false).handle_signals(false);
            (Cycle::for_component_as(&locked, name, schedule)?, label)
        };
        let mut inner = Activity::from_cycle(name, cycle);
        let code = Code { step, transition: None, user: stage.user };
        let ports = RawPorts { list, tfs: component.tfs_of(name) };
        inner.step(ports, move |ctx, _: &mut RawPorts| code.step(&label, ctx))?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(Box::into_raw(Box::new(crom_activity_t { inner: Some(inner) }))) };
        Ok(())
    })
}

/// Destroys an activity (one that ran, or never did).
#[no_mangle]
pub unsafe extern "C" fn crom_activity_destroy(activity: *mut crom_activity_t) {
    if !activity.is_null() {
        // SAFETY: a non-null handle was created by crom_activity_create and is not used again.
        drop(unsafe { Box::from_raw(activity) });
    }
}

/// Runs activities and loops, each in a thread of its own, until one of them ends; this
/// thread drives the life cycle of `component`, which starts in `start_state` (0: active),
/// calling `transition` for each transition (NULL: they are simply made). Reports go to
/// `reports`: one per activity, then for each loop its whole and one per stage, up to
/// `report_count`. The activities and loops are used up.
#[no_mangle]
pub unsafe extern "C" fn crom_run(
    component: *mut crom_component_t,
    start_state: i32,
    transition: Option<crom_transition_fn>,
    user: *mut c_void,
    activities: *const *mut crom_activity_t,
    activity_count: usize,
    loops: *const *mut crom_loop_t,
    loop_count: usize,
    reports: *mut crom_run_report_t,
    report_count: usize,
) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        let component = unsafe { crate::shared(component) }?;
        let start = state_of(start_state, "start state")?.unwrap_or(State::Active);
        // SAFETY: forwarded from the caller.
        let (activity_list, loop_list) = unsafe { (handles(activities, activity_count)?, handles(loops, loop_count)?) };
        let mut taken_activities = Vec::with_capacity(activity_list.len());
        for pointer in activity_list {
            // SAFETY: checked to be non-null; created by this library.
            let activity = unsafe { handle(*pointer, "activity") }?;
            taken_activities.push(activity.inner.take().ok_or_else(|| argument("an activity already ran"))?);
        }
        let mut taken_loops = Vec::with_capacity(loop_list.len());
        for pointer in loop_list {
            // SAFETY: checked to be non-null; created by this library.
            let looped = unsafe { handle(*pointer, "loop") }?;
            taken_loops.push(looped.inner.take().ok_or_else(|| argument("a loop already ran"))?);
        }
        if taken_activities.is_empty() && taken_loops.is_empty() {
            return Err(argument("a run needs at least one activity or loop"));
        }
        let driver = crom::driver(&component.locked(), start)?;
        let code = Transitions { code: transition, user };
        let done = crom::drive(
            driver,
            move |t: Transition| match code.code {
                // SAFETY: the caller's code, given what it asked for.
                Some(f) if !unsafe { f(code.user, t as i32) } => {
                    Err(Error::Argument(format!("refused to {}", t.name())))
                }
                _ => Ok(()),
            },
            taken_activities,
            taken_loops,
        )?;
        if !reports.is_null() {
            // Each activity; then each loop, as a whole and then each of its stages.
            let all = done.activities.iter().chain(
                done.loops.iter().flat_map(|l| std::iter::once(&l.whole).chain(l.stages.iter().map(|(_, r)| r))),
            );
            for (i, report) in all.enumerate().take(report_count) {
                // SAFETY: a non-null pointer refers to `report_count` writable reports.
                unsafe { reports.add(i).write(report_c(report)) };
            }
        }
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
    let ns = |d: Duration| i64::try_from(d.as_nanos()).unwrap_or(i64::MAX);
    crom_run_report_t {
        stop: stop_code(r.stop),
        steps: r.steps,
        held: r.held,
        deadline_misses: r.deadline_misses,
        skipped: r.skipped,
        max_step_ns: ns(r.max_step),
        max_late_ns: ns(r.max_late),
        realtime_priority: r.realtime.unwrap_or(0),
    }
}

/// Makes the run of the step in progress its last one: the run ends.
#[no_mangle]
pub unsafe extern "C" fn crom_step_stop(step: *mut crom_step_t) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller, during its step.
        let step = unsafe { handle(step, "step") }?;
        // SAFETY: `ctx` is the context of the step in progress, which outlives the call.
        unsafe { &*step.ctx.cast::<Ctx<'_>>() }.stop();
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
        // SAFETY: forwarded from the caller, during its step.
        let (step, name) = unsafe { (handle(step, "step")?, text(name, "name")?) };
        if name.is_empty() {
            return Err(argument("the name of a span is empty"));
        }
        // SAFETY: `ctx` is the context of the step in progress, which outlives the call.
        unsafe { &*step.ctx.cast::<Ctx<'_>>() }.trace_span(name, start_ns, end_ns);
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

fn give<T>(out: *mut *mut T, value: T) {
    // SAFETY: `out` was checked to be non-null by the caller of this.
    unsafe { out.write(Box::into_raw(Box::new(value))) };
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

/// A shared state called `name`, for messages of `capacity` bytes at most.
#[no_mangle]
pub unsafe extern "C" fn crom_shared_create(
    name: *const c_char,
    capacity: usize,
    shared: *mut *mut crom_shared_t,
) -> crom_status_t {
    guard(|| {
        let out = required(shared, "shared")?;
        // SAFETY: forwarded from the caller.
        let name = unsafe { text(name, "name") }?;
        give(out, crom_shared_t { inner: SharedBytes::new(name, capacity) });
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
        let out = required(writer, "writer")?;
        // SAFETY: forwarded from the caller.
        let shared = unsafe { handle(shared, "shared") }?;
        give(out, crom_shared_writer_t { inner: shared.inner.writer()? });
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
        let out = required(reader, "reader")?;
        // SAFETY: forwarded from the caller.
        let shared = unsafe { handle(shared, "shared") }?;
        give(out, crom_shared_reader_t { inner: shared.inner.reader()? });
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
        // SAFETY: forwarded from the caller.
        let (writer, bytes) = unsafe { (handle(writer, "writer")?, bytes(data, len)?) };
        let number = writer.inner.publish(bytes)?;
        if !seq.is_null() {
            // SAFETY: a non-null pointer refers to a writable u64.
            unsafe { seq.write(number) };
        }
        Ok(())
    })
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
        let (data, len, available) =
            (required(data, "data")?, required(len, "len")?, required(available, "available")?);
        // SAFETY: forwarded from the caller.
        let reader = unsafe { handle(reader, "reader") }?;
        let got = reader.inner.get().map(|bytes| (bytes.as_ptr(), bytes.len()));
        // SAFETY: the three were checked to be non-null.
        unsafe {
            available.write(got.is_some());
            if let Some((at, n)) = got {
                data.write(at);
                len.write(n);
            }
        }
        if !seq.is_null() {
            // SAFETY: a non-null pointer refers to a writable u64.
            unsafe { seq.write(reader.inner.seq()) };
        }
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
        let out = required(mailbox, "mailbox")?;
        // SAFETY: forwarded from the caller.
        let name = unsafe { text(name, "name") }?;
        give(out, crom_mailbox_t { inner: MailboxBytes::new(name, capacity, size)? });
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
        let out = required(sender, "sender")?;
        // SAFETY: forwarded from the caller.
        let mailbox = unsafe { handle(mailbox, "mailbox") }?;
        give(out, crom_mailbox_sender_t { inner: mailbox.inner.sender() });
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
        let out = required(receiver, "receiver")?;
        // SAFETY: forwarded from the caller.
        let mailbox = unsafe { handle(mailbox, "mailbox") }?;
        give(out, crom_mailbox_receiver_t { inner: mailbox.inner.receiver()? });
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
        let out = required(sent, "sent")?;
        // A sender may be used from several threads at once: only shared, never `&mut`.
        // SAFETY: a non-null handle was created by this library and lives until destroyed;
        // the bytes are forwarded from the caller.
        let (sender, bytes) =
            unsafe { (sender.as_ref().ok_or_else(|| argument("sender is null"))?, bytes(data, len)?) };
        let done = sender.inner.send(bytes)?;
        // SAFETY: checked to be non-null.
        unsafe { out.write(done) };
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
        let (data, len, available) =
            (required(data, "data")?, required(len, "len")?, required(available, "available")?);
        // SAFETY: forwarded from the caller.
        let receiver = unsafe { handle(receiver, "receiver") }?;
        let got = receiver.inner.take()?.map(|bytes| (bytes.as_ptr(), bytes.len()));
        // SAFETY: the three were checked to be non-null.
        unsafe {
            available.write(got.is_some());
            if let Some((at, n)) = got {
                data.write(at);
                len.write(n);
            }
        }
        Ok(())
    })
}

unsafe fn bytes<'a>(data: *const u8, len: usize) -> Result<&'a [u8], Fail> {
    match (data.is_null(), len) {
        (_, 0) => Ok(&[]),
        (true, _) => Err(argument("data is null")),
        // SAFETY: a non-null pointer refers to `len` readable bytes, as the header requires.
        (false, _) => Ok(unsafe { std::slice::from_raw_parts(data, len) }),
    }
}
