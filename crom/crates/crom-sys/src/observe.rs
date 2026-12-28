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

//! Other components and topics seen from a program, and asked things without waiting
//! (D-123): what `crom ps` and `crom top` read and what `crom lifecycle set` and `crom
//! param set` ask, from the core (`crom::observe`, `crom::manage::Manager`).

use crate::{
    argument, crom_component_t, crom_param_value_t, crom_status_t, guard, handle, maybe_text, out, param_value, shared,
    text, Fail, Kept, Out, CROM_ERR_ARGUMENT, CROM_ERR_IO, CROM_ERR_WOULD_BLOCK,
};
use crom::manage::{Asked, AskedOutcome, Manager, Refused};
use crom::observe::TopicWatch;
use std::ffi::{c_char, CString};

/// One cycle of a component (its page in `crom ps`).
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct crom_cycle_view_t {
    /// Its size in bytes (Aud-23): what the library wrote of it, or, where the caller
    /// gives the memory, how much of it the caller knows (its `CROM_..._INIT` sets it).
    pub size: usize,
    /// The name of its page: the component, or `component:activity`.
    pub name: *const c_char,
    /// Its role (`chain rt`), empty if none.
    pub role: *const c_char,
    /// Time between two cycles.
    pub period_ns: i64,
    /// How long a cycle may take.
    pub deadline_ns: i64,
    /// Number of the last cycle.
    pub cycle: u64,
    /// Cycles in which the step ran.
    pub steps: u64,
    /// Cycles held by a contract that broke: an input's freshness, a mandatory input (D-182).
    pub held: u64,
    /// Cycles that ended after their deadline.
    pub deadline_misses: u64,
    /// Cycles that never started.
    pub skipped: u64,
    /// Length of the last step.
    pub last_step_ns: i64,
    /// Longest step.
    pub max_step_ns: i64,
    /// Latest start of a cycle after its time.
    pub max_late_ns: i64,
    /// Real-time priority; 0 under ordinary scheduling.
    pub rt_priority: i32,
    /// Times a step waited for a guarded state (D-98).
    pub lock_waits: u64,
    /// The longest of those waits.
    pub lock_max_wait_ns: i64,
    /// The longest a step held a guarded state.
    pub lock_max_hold_ns: i64,
    /// Cycles given to the life cycle: a transition, a change of parameters, work in quiet
    /// (1.14, D-182).
    pub withheld: u64,
}

/// A component as its pages say it.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct crom_component_view_t {
    /// Its size in bytes (Aud-23): what the library wrote of it, or, where the caller
    /// gives the memory, how much of it the caller knows (its `CROM_..._INIT` sets it).
    pub size: usize,
    /// Its full name.
    pub node: *const c_char,
    /// Its life cycle: 1 unconfigured, 2 inactive, 3 active, 4 finalized; 0 if it says none.
    pub state: i32,
    /// Why a reaction took it out of work, or that its step is stuck; empty if none.
    pub cause: *const c_char,
    /// How long its stuck step had run when it was said; -1 if not stuck.
    pub stuck_ns: i64,
    /// The process it runs in.
    pub pid: u32,
    /// Its cycles: the main one and those of its activities.
    pub cycles: *const crom_cycle_view_t,
    /// How many.
    pub cycle_count: usize,
}

/// A topic as its slots say it on this machine.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct crom_topic_view_t {
    /// Its size in bytes (Aud-23): what the library wrote of it, or, where the caller
    /// gives the memory, how much of it the caller knows (its `CROM_..._INIT` sets it).
    pub size: usize,
    /// Live writers on this machine (the daemon, for what comes from outside, apart).
    pub writers: u32,
    /// Publications per second since the look before; -1 at the first look.
    pub hz: f64,
    /// How long ago its newest message was published; -1 if none.
    pub age_ns: i64,
    /// Size of its newest message in bytes; -1 if none.
    pub message_size: i64,
    /// Shared memory it takes, in bytes.
    pub memory: u64,
    /// How many messages its slowest live reader is behind; -1 if none reads.
    pub lag: i64,
}

/// What `crom_observe_component` hands out: owned by it until `crom_observed_free`.
pub struct crom_observed_t {
    kept: Kept,
    cycles: Vec<crom_cycle_view_t>,
    view: Vec<crom_component_view_t>,
}

/// Looks at a topic again and again without subscribing.
pub struct crom_topic_watch_t {
    inner: TopicWatch,
}

/// Asks things of other components without waiting.
pub struct crom_manager_t {
    inner: Manager,
}

/// A request to another component, to follow.
pub struct crom_asked_t {
    inner: Asked,
}

/// While a request to another component is made.
pub const CROM_ASKED_PENDING: i32 = 0;
/// It was done.
pub const CROM_ASKED_DONE: i32 = 1;
/// It was not: `how` and `why` say it.
pub const CROM_ASKED_NOT_DONE: i32 = 2;

fn ns(value: u64) -> i64 {
    i64::try_from(value).unwrap_or(i64::MAX)
}

fn refused(e: Refused) -> Fail {
    Fail(CROM_ERR_ARGUMENT, e.to_string())
}

/// The live component `node` (its full name) of the domain of `component`, now: its life
/// cycle and its cycles. Owned by `answer` until crom_observed_free(). Outside a step.
#[no_mangle]
pub unsafe extern "C" fn crom_observe_component(
    component: *const crom_component_t,
    node: *const c_char,
    answer: *mut *mut crom_observed_t,
    view: *mut *const crom_component_view_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated text
        // and two writable outputs.
        let (mut answer, mut view, component, node) = unsafe {
            (out(answer, "answer")?, out(view, "view")?, shared(component, "component")?, text(node, "node")?)
        };
        answer.put(std::ptr::null_mut());
        view.put(std::ptr::null());
        let domain = component.locked().domain().clone();
        let seen = crom::observe::component(&domain, node).map_err(refused)?;
        let mut built = Box::new(crom_observed_t { kept: Kept::default(), cycles: Vec::new(), view: Vec::new() });
        // Every cycle first: the array the view points into never moves after.
        built.cycles.reserve_exact(seen.cycles.len());
        for c in &seen.cycles {
            let s = c.status;
            let cycle = crom_cycle_view_t {
                size: std::mem::size_of::<crom_cycle_view_t>(),
                name: built.kept.keep(&c.name)?,
                role: built.kept.keep(&c.role)?,
                period_ns: ns(s.period_ns),
                deadline_ns: ns(s.deadline_ns),
                cycle: s.cycle,
                steps: s.steps,
                held: s.held,
                deadline_misses: s.deadline_misses,
                skipped: s.skipped,
                last_step_ns: ns(s.last_step_ns),
                max_step_ns: ns(s.max_step_ns),
                max_late_ns: ns(s.max_late_ns),
                rt_priority: i32::try_from(s.rt_priority).unwrap_or(0),
                lock_waits: s.lock_waits,
                lock_max_wait_ns: ns(s.lock_max_wait_ns),
                lock_max_hold_ns: ns(s.lock_max_hold_ns),
                withheld: s.withheld,
            };
            built.cycles.push(cycle);
        }
        let made = crom_component_view_t {
            size: std::mem::size_of::<crom_component_view_t>(),
            node: built.kept.keep(&seen.node)?,
            state: seen.state.map_or(0, |s| s as i32),
            cause: built.kept.keep(&seen.cause)?,
            stuck_ns: seen.stuck.map_or(-1, crate::nanos),
            pid: seen.pid,
            cycles: if built.cycles.is_empty() { std::ptr::null() } else { built.cycles.as_ptr() },
            cycle_count: built.cycles.len(),
        };
        built.view.push(made);
        view.put(built.view.as_ptr());
        answer.put(Box::into_raw(built));
        Ok(())
    })
}

/// Frees what crom_observe_component() handed out. NULL does nothing.
#[no_mangle]
pub unsafe extern "C" fn crom_observed_free(answer: *mut crom_observed_t) {
    if !answer.is_null() {
        // SAFETY: a non-null answer was made by this library and is freed once.
        drop(unsafe { Box::from_raw(answer) });
    }
}

/// A watch of `topic` (its full name) in the domain of `component`. Outside a step.
#[no_mangle]
pub unsafe extern "C" fn crom_topic_watch_create(
    component: *const crom_component_t,
    topic: *const c_char,
    watch: *mut *mut crom_topic_watch_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated text
        // and a writable `watch`.
        let (mut watch, component, topic) =
            unsafe { (out(watch, "watch")?, shared(component, "component")?, text(topic, "topic")?) };
        watch.put(std::ptr::null_mut());
        let inner = TopicWatch::new(component.locked().domain(), topic)?;
        watch.put(Box::into_raw(Box::new(crom_topic_watch_t { inner })));
        Ok(())
    })
}

/// The topic now; its rate since the look before. Outside a step.
#[no_mangle]
pub unsafe extern "C" fn crom_topic_watch_look(
    watch: *mut crom_topic_watch_t,
    view: *mut crom_topic_view_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `view`.
        let (mut view, watch) =
            unsafe { (crate::sized::Out::new(view).ok_or_else(|| argument("view is null"))?, handle(watch, "watch")?) };
        let seen = watch.inner.look();
        view.put(&crom_topic_view_t {
            size: std::mem::size_of::<crom_topic_view_t>(),
            writers: u32::try_from(seen.writers).unwrap_or(u32::MAX),
            hz: seen.hz.unwrap_or(-1.0),
            age_ns: seen.age.map_or(-1, crate::nanos),
            message_size: seen.size.map_or(-1, |s| i64::try_from(s).unwrap_or(i64::MAX)),
            memory: u64::try_from(seen.memory).unwrap_or(u64::MAX),
            lag: seen.lag.map_or(-1, ns),
        })
        .map_err(|e| argument(&format!("view: {e}")))?;
        Ok(())
    })
}

/// Destroys the watch. NULL does nothing.
#[no_mangle]
pub unsafe extern "C" fn crom_topic_watch_destroy(watch: *mut crom_topic_watch_t) {
    if !watch.is_null() {
        // SAFETY: a non-null handle was made by this library and is destroyed once.
        drop(unsafe { Box::from_raw(watch) });
    }
}

/// Something to ask other components of the domain of `component` without waiting, each
/// answering within `timeout_ns`. It has a thread of its own: made outside a step.
#[no_mangle]
pub unsafe extern "C" fn crom_manager_create(
    component: *const crom_component_t,
    timeout_ns: i64,
    manager: *mut *mut crom_manager_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: null or a handle made by this library, and a
        // writable `manager`.
        let (mut manager, component) = unsafe { (out(manager, "manager")?, component.as_ref()) };
        manager.put(std::ptr::null_mut());
        let timeout = crate::timeout(timeout_ns, "timeout")?;
        let inner = Manager::new(&domain_of(component)?, timeout)?;
        manager.put(Box::into_raw(Box::new(crom_manager_t { inner })));
        Ok(())
    })
}

/// Destroys the manager (requests still followed keep it working). NULL does nothing.
#[no_mangle]
pub unsafe extern "C" fn crom_manager_destroy(manager: *mut crom_manager_t) {
    if !manager.is_null() {
        // SAFETY: a non-null handle was made by this library and is destroyed once.
        drop(unsafe { Box::from_raw(manager) });
    }
}

/// Takes `node` through `transition` (a crom_transition_t), never waiting: also inside a
/// step. The request, to follow.
#[no_mangle]
pub unsafe extern "C" fn crom_manager_transition(
    manager: *const crom_manager_t,
    node: *const c_char,
    transition: i32,
    asked: *mut *mut crom_asked_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated text
        // and a writable `asked`.
        let (mut asked, manager, node) =
            unsafe { (out(asked, "asked")?, shared(manager, "manager")?, text(node, "node")?) };
        asked.put(std::ptr::null_mut());
        let t = u64::try_from(transition)
            .ok()
            .and_then(crom::Transition::from_code)
            .ok_or_else(|| argument(&format!("{transition} is not a transition")))?;
        let inner = manager.inner.transition(node, t);
        asked.put(Box::into_raw(Box::new(crom_asked_t { inner })));
        Ok(())
    })
}

/// Gives `node` the `count` parameters `names`/`values` in one request, never waiting:
/// also inside a step. The request, to follow.
#[no_mangle]
pub unsafe extern "C" fn crom_manager_set_parameters(
    manager: *const crom_manager_t,
    node: *const c_char,
    names: *const *const c_char,
    values: *const crom_param_value_t,
    count: usize,
    asked: *mut *mut crom_asked_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated text,
        // `count` texts and values, and a writable `asked`.
        let (mut asked, manager, node, given) = unsafe {
            let names = crate::array(names, count, "names")?;
            let values = crate::array(values, count, "values")?;
            let mut given = Vec::with_capacity(count.min(256));
            for (name, value) in names.iter().zip(values) {
                given.push((text(*name, "name")?.to_string(), param_value(value)?));
            }
            (out(asked, "asked")?, shared(manager, "manager")?, text(node, "node")?, given)
        };
        asked.put(std::ptr::null_mut());
        if given.is_empty() {
            return Err(argument("no parameters to give"));
        }
        let pairs: Vec<(&str, crom::ParamValue)> = given.iter().map(|(n, v)| (n.as_str(), v.clone())).collect();
        let inner = manager.inner.set_parameters(node, &pairs);
        asked.put(Box::into_raw(Box::new(crom_asked_t { inner })));
        Ok(())
    })
}

/// Asks what `crom <what> --json` says of the domain, never waiting: also inside a step
/// (D-151). The request, to follow: done, its `why` is that text.
#[no_mangle]
pub unsafe extern "C" fn crom_manager_system_view(
    manager: *const crom_manager_t,
    what: *const c_char,
    argument: *const c_char,
    asked: *mut *mut crom_asked_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated text,
        // another or null, and a writable `asked`.
        let (mut asked, manager, what, argument) = unsafe {
            (out(asked, "asked")?, shared(manager, "manager")?, text(what, "what")?, maybe_text(argument, "argument")?)
        };
        asked.put(std::ptr::null_mut());
        let inner = manager.inner.system_view(what, argument)?;
        asked.put(Box::into_raw(Box::new(crom_asked_t { inner })));
        Ok(())
    })
}

// How a request went, as the outputs of the interface say it.
fn said(answer: Option<AskedOutcome>, phase: &mut Out<i32>, how: Option<&mut Out<i32>>, why: &mut Out<*mut c_char>) {
    why.put(std::ptr::null_mut());
    let (p, h, w) = match answer {
        None => (CROM_ASKED_PENDING, 0, None),
        Some(AskedOutcome::Done) => (CROM_ASKED_DONE, 0, None),
        Some(AskedOutcome::Told(json)) => (CROM_ASKED_DONE, 0, Some(json)),
        Some(AskedOutcome::NotDone { how, why }) => (CROM_ASKED_NOT_DONE, crate::modes::how_code(how), Some(why)),
    };
    phase.put(p);
    if let Some(out) = how {
        out.put(h);
    }
    if let Some(text) = w {
        why.put(CString::new(text.replace('\0', " ")).unwrap_or_default().into_raw());
    }
}

/// How the request went, never waiting: `phase` CROM_ASKED_PENDING, DONE or NOT_DONE with
/// `how` (CROM_MODE_HOW_*; may be NULL) and `why` (to free with crom_string_free()).
#[no_mangle]
pub unsafe extern "C" fn crom_asked_outcome(
    asked: *const crom_asked_t,
    phase: *mut i32,
    how: *mut i32,
    why: *mut *mut c_char,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, two writable outputs
        // and a writable `how` if not null.
        let (mut phase, mut how, mut why, asked) =
            unsafe { (out(phase, "phase")?, Out::new(how), out(why, "why")?, shared(asked, "asked")?) };
        said(asked.inner.outcome(), &mut phase, how.as_mut(), &mut why);
        Ok(())
    })
}

/// Waits at most `timeout_ns` for how it went (outside a step), said as
/// crom_asked_outcome() does; CROM_ERR_UNANSWERED if no answer came in time.
#[no_mangle]
pub unsafe extern "C" fn crom_asked_wait(
    asked: *const crom_asked_t,
    timeout_ns: i64,
    phase: *mut i32,
    how: *mut i32,
    why: *mut *mut c_char,
    error: *mut *mut c_char,
) -> crom_status_t {
    let mut told = None;
    let status = guard(|| {
        // SAFETY: the header's contract: a handle made by this library, two writable outputs,
        // and `how` and `error` writable if not null.
        let (mut phase, mut how, mut why, asked) = unsafe {
            told = Out::new(error);
            (out(phase, "phase")?, Out::new(how), out(why, "why")?, shared(asked, "asked")?)
        };
        let answer = asked.inner.wait(crate::timeout(timeout_ns, "timeout")?)?;
        said(Some(answer), &mut phase, how.as_mut(), &mut why);
        Ok(())
    });
    crate::tell(told, status)
}

/// Destroys the request (it goes on; its answer is not kept). NULL does nothing.
#[no_mangle]
pub unsafe extern "C" fn crom_asked_destroy(asked: *mut crom_asked_t) {
    if !asked.is_null() {
        // SAFETY: a non-null handle was made by this library and is destroyed once.
        drop(unsafe { Box::from_raw(asked) });
    }
}

/// What the commands of `crom` say of a domain, as their `--json` says it (D-125): one
/// answer at a time, from the core (`crom::system`). Waiting for other machines, it is
/// refused inside a step.
fn system_failure(e: String) -> Fail {
    Fail(CROM_ERR_IO, e)
}

// The domain of `component`, or without one, that of the environment (a tool that looks
// without being a component, D-125 Ext-8).
pub(crate) fn domain_of(component: Option<&crom_component_t>) -> Result<crom::Domain, Fail> {
    match component {
        Some(c) => Ok(c.locked().domain().clone()),
        None => crom::Domain::from_env().map_err(|e| Fail::from(crom::Error::from(e))),
    }
}

fn outside_a_step(what: &str) -> Result<(), Fail> {
    if crom::in_step() {
        return Err(Fail(
            CROM_ERR_WOULD_BLOCK,
            format!("{what} asks the other machines of the domain: not inside a step, which must not wait"),
        ));
    }
    Ok(())
}

/// `crom <what> --json` of the domain of `component`, as JSON text: see `crom.h`.
#[no_mangle]
pub unsafe extern "C" fn crom_system_view(
    component: *const crom_component_t,
    what: *const c_char,
    argument: *const c_char,
    json: *mut *mut c_char,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: null or a handle made by this library, a
        // NUL-terminated text, another or null, and a writable `json`.
        let (mut json, component, what, argument) =
            unsafe { (out(json, "json")?, component.as_ref(), text(what, "what")?, maybe_text(argument, "argument")?) };
        json.put(std::ptr::null_mut());
        crom::system::asks_well(what, argument).map_err(|e| Fail(CROM_ERR_ARGUMENT, e))?;
        outside_a_step(what)?;
        let domain = domain_of(component)?;
        let said = crom::system::answer(&domain, what, argument).map_err(system_failure)?;
        let c = CString::new(said).map_err(|_| Fail(CROM_ERR_IO, "an answer with a NUL in it".into()))?;
        json.put(c.into_raw());
        Ok(())
    })
}

/// `crom top --json` (and `crom graph --json`), look after look.
pub struct crom_system_watch_t {
    inner: crom::system::Watch,
}

/// Takes the first picture of the domain of `component`: see `crom.h`.
#[no_mangle]
pub unsafe extern "C" fn crom_system_watch_create(
    component: *const crom_component_t,
    watch: *mut *mut crom_system_watch_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: null or a handle made by this library, and a
        // writable `watch`.
        let (mut watch, component) = unsafe { (out(watch, "watch")?, component.as_ref()) };
        watch.put(std::ptr::null_mut());
        outside_a_step("top")?;
        let domain = domain_of(component)?;
        let inner = crom::system::Watch::new(&domain).map_err(system_failure)?;
        watch.put(Box::into_raw(Box::new(crom_system_watch_t { inner })));
        Ok(())
    })
}

/// What changed since the last look, as `crom top --json`: see `crom.h`.
#[no_mangle]
pub unsafe extern "C" fn crom_system_watch_look(
    watch: *mut crom_system_watch_t,
    json: *mut *mut c_char,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `json`.
        let (mut json, watch) = unsafe { (out(json, "json")?, handle(watch, "watch")?) };
        json.put(std::ptr::null_mut());
        outside_a_step("top")?;
        let said = watch.inner.look().map_err(system_failure)?;
        let c = CString::new(said).map_err(|_| Fail(CROM_ERR_IO, "an answer with a NUL in it".into()))?;
        json.put(c.into_raw());
        Ok(())
    })
}

/// The map since the last look, as `crom graph --json` with its rates (D-149, 1.5): see
/// `crom.h`.
#[no_mangle]
pub unsafe extern "C" fn crom_system_watch_graph(
    watch: *mut crom_system_watch_t,
    all: bool,
    json: *mut *mut c_char,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `json`.
        let (mut json, watch) = unsafe { (out(json, "json")?, handle(watch, "watch")?) };
        json.put(std::ptr::null_mut());
        outside_a_step("graph")?;
        let said = watch.inner.graph(all).map_err(system_failure)?;
        let c = CString::new(said).map_err(|_| Fail(CROM_ERR_IO, "an answer with a NUL in it".into()))?;
        json.put(c.into_raw());
        Ok(())
    })
}

/// What each machine, process and cycle costs since the last look, as `crom usage --json`
/// (D-154, 1.7): see `crom.h`.
#[no_mangle]
pub unsafe extern "C" fn crom_system_watch_usage(
    watch: *mut crom_system_watch_t,
    json: *mut *mut c_char,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `json`.
        let (mut json, watch) = unsafe { (out(json, "json")?, handle(watch, "watch")?) };
        json.put(std::ptr::null_mut());
        outside_a_step("usage")?;
        let said = watch.inner.usage().map_err(system_failure)?;
        let c = CString::new(said).map_err(|_| Fail(CROM_ERR_IO, "an answer with a NUL in it".into()))?;
        json.put(c.into_raw());
        Ok(())
    })
}

/// Null is accepted.
#[no_mangle]
pub unsafe extern "C" fn crom_system_watch_destroy(watch: *mut crom_system_watch_t) {
    if !watch.is_null() {
        // SAFETY: a non-null handle was made by this library and is destroyed once.
        drop(unsafe { Box::from_raw(watch) });
    }
}
