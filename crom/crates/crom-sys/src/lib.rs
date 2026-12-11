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

//! CROM C interface: the stable boundary the C++ and Python APIs are built on.
//!
//! The contract is in `include/crom/crom.h`. This side keeps three promises
//! whatever the caller does: a bad argument is an error and not a crash, a
//! panic never unwinds into foreign code, and a failed call leaves its output
//! arguments untouched.

#![deny(clippy::undocumented_unsafe_blocks)]
#![allow(non_camel_case_types)]
// Every function here is the documented C interface: its safety contract is the header's.
#![allow(clippy::missing_safety_doc)]

use crom::{
    Begin, BytesActionClient, BytesActionServer, BytesClient, BytesGoalServer, BytesIn, BytesOut, BytesServer, Clock,
    Component, Cycle, Domain, Error, GoalId, GoalStatus, Level, Logger, MessageError, Options, Param, ParamOptions,
    ParamValue, Port, Ports, Realtime, SampleInfo, Schedule, State, Stop, TfBroadcaster, TfBuffer, Ticket, Transform,
    WhenBusy,
};
mod activities;
pub use activities::*;

use std::cell::RefCell;
use std::collections::HashMap;
use std::ffi::{c_char, c_void, CStr, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError, Weak};
use std::time::Duration;

/// Version of the interface; must match `CROM_ABI_VERSION` in the header.
pub const ABI_VERSION: u32 = 11;

/// Result of every call.
pub type crom_status_t = i32;
/// Success.
pub const CROM_OK: crom_status_t = 0;
/// A null pointer, text that is not UTF-8, or a value out of range.
pub const CROM_ERR_ARGUMENT: crom_status_t = 1;
/// A name breaks the ROS naming rules.
pub const CROM_ERR_NAME: crom_status_t = 2;
/// Bad domain configuration.
pub const CROM_ERR_DOMAIN: crom_status_t = 3;
/// Unknown or invalid message type.
pub const CROM_ERR_TYPE: crom_status_t = 4;
/// The topic exists with another type.
pub const CROM_ERR_TYPE_MISMATCH: crom_status_t = 5;
/// The message does not fit.
pub const CROM_ERR_TOO_LARGE: crom_status_t = 6;
/// The message could not be encoded.
pub const CROM_ERR_MESSAGE: crom_status_t = 7;
/// Shared memory failure.
pub const CROM_ERR_SHM: crom_status_t = 8;
/// File system failure.
pub const CROM_ERR_IO: crom_status_t = 9;
/// A defect inside CROM was contained.
pub const CROM_ERR_INTERNAL: crom_status_t = 10;
/// A request got no answer: nobody serves, or the answer did not come in time.
pub const CROM_ERR_UNANSWERED: crom_status_t = 11;
/// A call that waits was made inside a step, which must not wait.
pub const CROM_ERR_WOULD_BLOCK: crom_status_t = 12;
/// A transform between two frames is not known, or not at the instant asked for.
pub const CROM_ERR_TRANSFORM: crom_status_t = 13;
/// The system is sealed and this is not in what was sealed.
pub const CROM_ERR_CLOSED: crom_status_t = 14;
/// A port used outside the activity it belongs to.
pub const CROM_ERR_ACTIVITY: crom_status_t = 15;

// The transform buffers of a component: its cycles take in what arrived when they begin.
type TfList = Arc<Mutex<Vec<Weak<Mutex<TfBuffer>>>>>;

/// A component. Each of its cycles runs in its own thread, so what a step may call (the
/// time, saying something) does not wait for what another thread sets up.
pub struct crom_component_t {
    inner: Mutex<Component>,
    clock: Clock,
    // Made the first time the component says something.
    logger: Mutex<Option<Logger>>,
    // The buffers of transforms its cycles keep up to date, by the name of the cycles
    // ("" for the main ones).
    tfs: Mutex<HashMap<String, TfList>>,
    // Its name and namespace, as C text.
    name: CString,
    namespace: CString,
}

impl crom_component_t {
    fn locked(&self) -> MutexGuard<'_, Component> {
        self.inner.lock().unwrap_or_else(PoisonError::into_inner)
    }

    // The buffers of transforms of the cycles with a name.
    fn tfs_of(&self, cycle: &str) -> TfList {
        let mut all = self.tfs.lock().unwrap_or_else(PoisonError::into_inner);
        Arc::clone(all.entry(cycle.to_string()).or_default())
    }

    fn with_logger(&self, f: impl FnOnce(&mut Logger)) {
        let mut logger = self.logger.lock().unwrap_or_else(PoisonError::into_inner);
        f(logger.get_or_insert_with(|| self.locked().logger()));
    }
}

// A component: several threads may use it at once.
unsafe fn shared<'a>(pointer: *mut crom_component_t) -> Result<&'a crom_component_t, Fail> {
    // SAFETY: a non-null handle was created by this library and lives until it is destroyed.
    unsafe { pointer.as_ref() }.ok_or_else(|| argument("component is null"))
}

/// A topic open for reading.
pub struct crom_in_t {
    inner: BytesIn,
    topic: CString,
}

/// A topic open for writing.
pub struct crom_out_t {
    inner: BytesOut,
    topic: CString,
}

/// Settings of one connection.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct crom_options_t {
    /// Largest message in bytes.
    pub capacity: usize,
    /// Readers a written topic admits at once.
    pub max_readers: u32,
    /// History depth announced on the ROS graph.
    pub depth: u32,
    /// Reliable or best effort.
    pub reliable: bool,
    /// Transient local or volatile.
    pub transient_local: bool,
    /// Never leaves this machine.
    pub local: bool,
    /// For an output: how many of its last messages are kept for readers that drain.
    pub history: u32,
    /// Readers at once the writer never waits for.
    pub wait_free_readers: u32,
    /// Reserved whole, never made again.
    pub fixed: bool,
}

/// Where a sample comes from.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct crom_sample_info_t {
    /// Sequence number given by its writer.
    pub seq: u64,
    /// Source timestamp, nanoseconds since the Unix epoch.
    pub stamp_ns: i64,
    /// Which writer of the topic it comes from.
    pub writer: u64,
}

/// Fills a buffer with a message; returns its size or a negative number.
pub type crom_fill_fn = Option<unsafe extern "C" fn(buffer: *mut u8, capacity: usize, user: *mut c_void) -> i64>;
/// Receives one message, encoded.
pub type crom_bytes_fn = Option<unsafe extern "C" fn(data: *const u8, len: usize, user: *mut c_void)>;
/// Receives one sample.
pub type crom_sample_fn =
    Option<unsafe extern "C" fn(data: *const u8, len: usize, info: *const crom_sample_info_t, user: *mut c_void)>;

// An empty C string, for the calls that always return text.
static EMPTY: [u8; 1] = [0];

// A failure: its status and its text.
struct Fail(crom_status_t, String);

impl From<Error> for Fail {
    fn from(e: Error) -> Self {
        let status = match &e {
            Error::Name(_) | Error::Remap { .. } => CROM_ERR_NAME,
            Error::Domain(_) => CROM_ERR_DOMAIN,
            Error::Closed { .. } => CROM_ERR_CLOSED,
            Error::Activity { .. } => CROM_ERR_ACTIVITY,
            Error::Type(_) => CROM_ERR_TYPE,
            Error::TypeMismatch { .. } => CROM_ERR_TYPE_MISMATCH,
            Error::TooLarge { .. } => CROM_ERR_TOO_LARGE,
            Error::Message { .. } => CROM_ERR_MESSAGE,
            Error::Unanswered { .. } => CROM_ERR_UNANSWERED,
            Error::WouldBlock { .. } => CROM_ERR_WOULD_BLOCK,
            Error::Parameter { .. } | Error::Cycle { .. } | Error::Options { .. } | Error::Argument(_) => {
                CROM_ERR_ARGUMENT
            }
            Error::Shm(_) => CROM_ERR_SHM,
            Error::Io(_) => CROM_ERR_IO,
        };
        Fail(status, e.to_string())
    }
}

fn argument(what: &str) -> Fail {
    Fail(CROM_ERR_ARGUMENT, what.to_string())
}

thread_local! {
    static LAST_ERROR: RefCell<CString> = RefCell::new(CString::default());
}

fn remember(text: &str) {
    // Interior NULs cannot be in a C string: they are replaced.
    let clean = CString::new(text.replace('\0', " ")).unwrap_or_default();
    let _ = LAST_ERROR.try_with(|slot| *slot.borrow_mut() = clean);
}

// Runs the body of a call: failures become a status and a text, panics stay on this side.
fn guard(body: impl FnOnce() -> Result<(), Fail>) -> crom_status_t {
    match catch_unwind(AssertUnwindSafe(body)) {
        Ok(Ok(())) => CROM_OK,
        Ok(Err(Fail(status, text))) => {
            remember(&text);
            status
        }
        Err(panic) => {
            let text = panic
                .downcast_ref::<&str>()
                .map(|s| (*s).to_string())
                .or_else(|| panic.downcast_ref::<String>().cloned())
                .unwrap_or_else(|| "unknown failure".to_string());
            remember(&format!("internal error: {text}"));
            CROM_ERR_INTERNAL
        }
    }
}

// Borrowed text argument.
unsafe fn text<'a>(pointer: *const c_char, what: &str) -> Result<&'a str, Fail> {
    if pointer.is_null() {
        return Err(argument(&format!("{what} is null")));
    }
    // SAFETY: the caller passes a NUL-terminated string, as the header requires.
    unsafe { CStr::from_ptr(pointer) }.to_str().map_err(|_| argument(&format!("{what} is not valid UTF-8")))
}

unsafe fn handle<'a, T>(pointer: *mut T, what: &str) -> Result<&'a mut T, Fail> {
    // SAFETY: a non-null handle was created by this library and is used by one thread at a time.
    unsafe { pointer.as_mut() }.ok_or_else(|| argument(&format!("{what} is null")))
}

fn required<T>(pointer: *mut T, what: &str) -> Result<*mut T, Fail> {
    if pointer.is_null() {
        Err(argument(&format!("{what} is null")))
    } else {
        Ok(pointer)
    }
}

fn c_topic(topic: &str) -> CString {
    CString::new(topic).unwrap_or_default()
}

fn options(pointer: *const crom_options_t) -> Result<Options, Fail> {
    if pointer.is_null() {
        return Ok(Options::default());
    }
    // Field by field and the flags as bytes: a C caller may leave in a `bool` something
    // that is neither 0 nor 1, which Rust must never read as a `bool`.
    // SAFETY: a non-null pointer refers to a readable crom_options_t, as the header requires.
    let (history, capacity, max_readers, depth, reliable, transient_local, local) = unsafe {
        (
            std::ptr::addr_of!((*pointer).history).read(),
            std::ptr::addr_of!((*pointer).capacity).read(),
            std::ptr::addr_of!((*pointer).max_readers).read(),
            std::ptr::addr_of!((*pointer).depth).read(),
            std::ptr::addr_of!((*pointer).reliable).cast::<u8>().read(),
            std::ptr::addr_of!((*pointer).transient_local).cast::<u8>().read(),
            std::ptr::addr_of!((*pointer).local).cast::<u8>().read(),
        )
    };
    // SAFETY: as above.
    let (wait_free_readers, fixed) = unsafe {
        (
            std::ptr::addr_of!((*pointer).wait_free_readers).read(),
            std::ptr::addr_of!((*pointer).fixed).cast::<u8>().read(),
        )
    };
    if reliable > 1 || transient_local > 1 || local > 1 || fixed > 1 {
        return Err(argument("options: a flag is neither true nor false"));
    }
    Ok(Options {
        capacity,
        max_readers,
        depth,
        reliable: reliable == 1,
        transient_local: transient_local == 1,
        history,
        local: local == 1,
        wait_free_readers,
        fixed: fixed == 1,
    })
}

fn info(i: SampleInfo) -> crom_sample_info_t {
    crom_sample_info_t { seq: i.seq, stamp_ns: i.stamp_ns, writer: i.writer }
}

fn timeout(ns: i64) -> Duration {
    Duration::from_nanos(u64::try_from(ns).unwrap_or(0))
}

/// Version of the interface the library implements.
#[no_mangle]
pub extern "C" fn crom_abi_version() -> u32 {
    ABI_VERSION
}

/// Text of the last failure in this thread.
#[no_mangle]
pub extern "C" fn crom_last_error() -> *const c_char {
    LAST_ERROR.try_with(|slot| slot.borrow().as_ptr()).unwrap_or(EMPTY.as_ptr().cast())
}

/// Default connection settings.
#[no_mangle]
pub extern "C" fn crom_options_default() -> crom_options_t {
    let o = Options::default();
    crom_options_t {
        capacity: o.capacity,
        max_readers: o.max_readers,
        depth: o.depth,
        reliable: o.reliable,
        transient_local: o.transient_local,
        local: o.local,
        history: o.history,
        wait_free_readers: o.wait_free_readers,
        fixed: o.fixed,
    }
}

unsafe fn create(
    name: *const c_char,
    node_namespace: *const c_char,
    domain: Option<Domain>,
    arguments: Option<Vec<String>>,
    component: *mut *mut crom_component_t,
) -> Result<(), Fail> {
    let out = required(component, "component")?;
    // SAFETY: forwarded from the caller.
    let name = unsafe { text(name, "name") }?;
    let namespace = if node_namespace.is_null() {
        "/"
    } else {
        // SAFETY: forwarded from the caller.
        unsafe { text(node_namespace, "namespace") }?
    };
    let mut builder = Component::builder(name).namespace(namespace);
    if let Some(domain) = domain {
        builder = builder.domain(domain);
    }
    if let Some(arguments) = arguments {
        builder = builder.arguments(arguments);
    }
    let inner = builder.build()?;
    let made = crom_component_t {
        clock: inner.clock().clone(),
        name: CString::new(inner.name()).unwrap_or_default(),
        namespace: CString::new(inner.namespace()).unwrap_or_default(),
        inner: Mutex::new(inner),
        logger: Mutex::new(None),
        tfs: Mutex::new(HashMap::new()),
    };
    // SAFETY: `out` was checked to be non-null and points to a writable pointer.
    unsafe { out.write(Box::into_raw(Box::new(made))) };
    Ok(())
}

/// Creates a component in the domain given by the environment.
#[no_mangle]
pub unsafe extern "C" fn crom_component_create(
    name: *const c_char,
    node_namespace: *const c_char,
    component: *mut *mut crom_component_t,
) -> crom_status_t {
    // SAFETY: forwarded from the caller.
    guard(|| unsafe { create(name, node_namespace, None, None, component) })
}

/// Creates a component in a given domain and directory.
#[no_mangle]
pub unsafe extern "C" fn crom_component_create_in(
    name: *const c_char,
    node_namespace: *const c_char,
    domain_id: u32,
    shm_dir: *const c_char,
    component: *mut *mut crom_component_t,
) -> crom_status_t {
    guard(|| {
        let domain = if shm_dir.is_null() {
            Domain::new(domain_id)
        } else {
            // SAFETY: forwarded from the caller.
            Domain::with_dir(domain_id, unsafe { text(shm_dir, "shm_dir") }?)
        }
        .map_err(|e| Fail::from(Error::from(e)))?;
        // SAFETY: forwarded from the caller.
        unsafe { create(name, node_namespace, Some(domain), None, component) }
    })
}

/// Creates a component that takes its remappings and parameters from `arguments` instead
/// of from the command line of the process.
#[no_mangle]
pub unsafe extern "C" fn crom_component_create_with(
    name: *const c_char,
    node_namespace: *const c_char,
    arguments: *const *const c_char,
    count: usize,
    component: *mut *mut crom_component_t,
) -> crom_status_t {
    guard(|| {
        if arguments.is_null() && count > 0 {
            return Err(argument("arguments is null"));
        }
        let mut given = Vec::with_capacity(count);
        for i in 0..count {
            // SAFETY: the caller says `arguments` holds `count` pointers; each is checked.
            given.push(unsafe { text(*arguments.add(i), "an argument") }?.to_string());
        }
        // SAFETY: forwarded from the caller.
        unsafe { create(name, node_namespace, None, Some(given), component) }
    })
}

/// Makes the life cycle of `leader` the life cycle of `component` too.
#[no_mangle]
pub unsafe extern "C" fn crom_component_follow(
    component: *mut crom_component_t,
    leader: *mut crom_component_t,
) -> crom_status_t {
    guard(|| {
        if !component.is_null() && std::ptr::eq(component, leader) {
            return Err(argument("a component cannot follow itself"));
        }
        // SAFETY: forwarded from the caller.
        let component = unsafe { shared(component) }?;
        // SAFETY: a non-null handle was created by this library and lives until it is destroyed.
        let leader = unsafe { leader.as_ref() }.ok_or_else(|| argument("leader is null"))?;
        // Two components, checked above to be different: the two locks never wait for each other
        // in a circle, because nothing else holds both.
        let leader = leader.locked();
        component.locked().follow(&leader)?;
        Ok(())
    })
}

/// Code of a component for a transition of its life cycle (a `CROM_TRANSITION_` value):
/// whether it accepts it.
pub type crom_on_transition_t = Option<unsafe extern "C" fn(context: *mut c_void, transition: i32) -> bool>;

// The code and its context, called from whatever thread makes the transition.
struct OnTransition {
    code: unsafe extern "C" fn(*mut c_void, i32) -> bool,
    context: *mut c_void,
}

// SAFETY: whoever gives the code says it can be called from any thread (crom.h).
unsafe impl Send for OnTransition {}

impl OnTransition {
    fn call(&self, transition: crom::Transition) -> bool {
        // SAFETY: the code and its context are valid while the component lives (crom.h).
        unsafe { (self.code)(self.context, transition as i32) }
    }
}

/// Like `crom_component_follow`, with code of `component` for the transitions of the group.
#[no_mangle]
pub unsafe extern "C" fn crom_component_follow_with(
    component: *mut crom_component_t,
    leader: *mut crom_component_t,
    on_transition: crom_on_transition_t,
    context: *mut c_void,
) -> crom_status_t {
    guard(|| {
        let code = on_transition.ok_or_else(|| argument("on_transition is null"))?;
        if !component.is_null() && std::ptr::eq(component, leader) {
            return Err(argument("a component cannot follow itself"));
        }
        // SAFETY: forwarded from the caller.
        let component = unsafe { shared(component) }?;
        // SAFETY: a non-null handle was created by this library and lives until it is destroyed.
        let leader = unsafe { leader.as_ref() }.ok_or_else(|| argument("leader is null"))?;
        let leader = leader.locked();
        let hook = OnTransition { code, context };
        component.locked().follow_with(&leader, move |t| hook.call(t))?;
        Ok(())
    })
}

/// Makes a transition of the life cycle of `component` and its followers by hand.
#[no_mangle]
pub unsafe extern "C" fn crom_component_transition(
    component: *mut crom_component_t,
    transition: i32,
    on_transition: crom_on_transition_t,
    context: *mut c_void,
    made: *mut bool,
) -> crom_status_t {
    guard(|| {
        let out = required(made, "made")?;
        let wanted = u64::try_from(transition).ok().and_then(crom::Transition::from_code);
        let wanted = wanted.ok_or_else(|| argument(&format!("{transition} is not a transition")))?;
        // SAFETY: forwarded from the caller.
        let transitions = unsafe { shared(component) }?.locked().transitions()?;
        // Without holding the component: its code may use it.
        let hook = on_transition.map(|code| OnTransition { code, context });
        let done = transitions.make(wanted, |t| hook.as_ref().map_or(true, |h| h.call(t)))?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(done) };
        Ok(())
    })
}

/// Where a component is in its life.
#[no_mangle]
pub unsafe extern "C" fn crom_component_state(component: *mut crom_component_t, state: *mut i32) -> crom_status_t {
    guard(|| {
        let out = required(state, "state")?;
        // SAFETY: forwarded from the caller.
        let now = unsafe { shared(component) }?.locked().state();
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(now as i32) };
        Ok(())
    })
}

/// Name of a component; an empty string for a null handle.
#[no_mangle]
pub unsafe extern "C" fn crom_component_name(component: *const crom_component_t) -> *const c_char {
    // SAFETY: a non-null handle was created by this library.
    unsafe { component.as_ref() }.map_or(EMPTY.as_ptr().cast(), |c| c.name.as_ptr())
}

/// Namespace of a component; an empty string for a null handle.
#[no_mangle]
pub unsafe extern "C" fn crom_component_namespace(component: *const crom_component_t) -> *const c_char {
    // SAFETY: a non-null handle was created by this library.
    unsafe { component.as_ref() }.map_or(EMPTY.as_ptr().cast(), |c| c.namespace.as_ptr())
}

/// Destroys a component.
#[no_mangle]
pub unsafe extern "C" fn crom_component_destroy(component: *mut crom_component_t) {
    if !component.is_null() {
        // SAFETY: a non-null handle came from Box::into_raw in this library and is destroyed once.
        let _ = catch_unwind(AssertUnwindSafe(|| drop(unsafe { Box::from_raw(component) })));
    }
}

/// The JSON description of a type.
#[no_mangle]
pub unsafe extern "C" fn crom_type_description(
    component: *mut crom_component_t,
    ros_type: *const c_char,
    json: *mut *mut c_char,
) -> crom_status_t {
    guard(|| {
        let out = required(json, "json")?;
        // SAFETY: forwarded from the caller.
        let (component, ros_type) = unsafe { (shared(component)?, text(ros_type, "type")?) };
        let description = component.locked().type_description_json(ros_type)?;
        let c = CString::new(description).map_err(|_| Fail(CROM_ERR_TYPE, "description contains NUL".into()))?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(c.into_raw()) };
        Ok(())
    })
}

/// The one rule for the text of a CDR string (UTF-8 without NUL), for the codecs of every
/// language, and its characters (code points), which is what bounds count.
#[no_mangle]
pub unsafe extern "C" fn crom_cdr_text(data: *const c_char, size: usize, characters: *mut usize) -> crom_status_t {
    guard(|| {
        if data.is_null() && size > 0 {
            return Err(argument("data is null"));
        }
        let bytes = if size == 0 {
            &[][..]
        } else {
            // SAFETY: the caller passes `size` readable bytes, as the header requires.
            unsafe { std::slice::from_raw_parts(data.cast::<u8>(), size) }
        };
        let text = crom::msg::cdr::text(bytes).map_err(|e| Fail(CROM_ERR_MESSAGE, e.0))?;
        if !characters.is_null() {
            // SAFETY: a non-null pointer from the caller, to a size_t.
            unsafe { characters.write(text.chars().count()) };
        }
        Ok(())
    })
}

/// The fields, constants and defaults of an installed type, as JSON.
#[no_mangle]
pub unsafe extern "C" fn crom_describe_type(ros_type: *const c_char, json: *mut *mut c_char) -> crom_status_t {
    guard(|| {
        let out = required(json, "json")?;
        // SAFETY: forwarded from the caller.
        let ros_type = unsafe { text(ros_type, "type") }?;
        let description = crom::describe_type(ros_type)?;
        let c = CString::new(description).map_err(|_| Fail(CROM_ERR_TYPE, "description contains NUL".into()))?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(c.into_raw()) };
        Ok(())
    })
}

/// A port of a component, as [`crom_remote_ports`] gives it. The texts belong to the
/// answer.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct crom_remote_port_t {
    /// `in`, `out` (a topic it reads or writes), `server`, `client` (a service),
    /// `action_server` or `action_client` (an action, moved with all its parts).
    pub kind: *const c_char,
    /// The name it was declared with: what names it in a rule.
    pub declared: *const c_char,
    /// Where it points now.
    pub current: *const c_char,
    /// Its type.
    pub ros_type: *const c_char,
}

/// A component that can be rewired, and its ports.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct crom_remote_component_t {
    /// Its full name.
    pub node: *const c_char,
    /// Its process.
    pub pid: u32,
    /// The machine it runs on (`machine:/node` names it there).
    pub machine: *const c_char,
    /// Its ports.
    pub ports: *const crom_remote_port_t,
    /// How many.
    pub port_count: usize,
}

/// What a rule did.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct crom_remote_change_t {
    /// What the port is, as [`crom_remote_port_t::kind`] says.
    pub kind: *const c_char,
    /// The port, by the name it was declared with.
    pub port: *const c_char,
    /// Where it pointed.
    pub before: *const c_char,
    /// Where it points now.
    pub now: *const c_char,
}

/// A rule: point `port` (by the name it was declared with) to `topic`.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct crom_remote_rule_t {
    /// The port.
    pub port: *const c_char,
    /// Its new topic (or service, or action).
    pub topic: *const c_char,
}

/// What a remote call answered: it owns every text and array it hands out, until
/// [`crom_remote_free`].
pub struct crom_remote_t {
    texts: Vec<CString>,
    ports: Vec<crom_remote_port_t>,
    components: Vec<crom_remote_component_t>,
    changes: Vec<crom_remote_change_t>,
}

impl crom_remote_t {
    fn new() -> Box<Self> {
        Box::new(Self { texts: Vec::new(), ports: Vec::new(), components: Vec::new(), changes: Vec::new() })
    }

    // A text kept by the answer; its buffer does not move when the answer does.
    fn keep(&mut self, text: &str) -> Result<*const c_char, Fail> {
        let c = CString::new(text).map_err(|_| argument("a name contains NUL"))?;
        let pointer = c.as_ptr();
        self.texts.push(c);
        Ok(pointer)
    }

    fn of_ports(list: &[crom::remote::ComponentPorts]) -> Result<Box<Self>, Fail> {
        let mut answer = Self::new();
        // Every port first, so that the array the components point into never moves.
        answer.ports.reserve_exact(list.iter().map(|c| c.ports.len()).sum());
        for c in list {
            for p in &c.ports {
                let port = crom_remote_port_t {
                    kind: answer.keep(p.kind.name())?,
                    declared: answer.keep(&p.declared)?,
                    current: answer.keep(&p.current)?,
                    ros_type: answer.keep(&p.ros_type)?,
                };
                answer.ports.push(port);
            }
        }
        let mut first = 0;
        for c in list {
            let component = crom_remote_component_t {
                node: answer.keep(&c.node)?,
                pid: c.pid,
                machine: answer.keep(&c.machine)?,
                ports: if c.ports.is_empty() { std::ptr::null() } else { answer.ports[first..].as_ptr() },
                port_count: c.ports.len(),
            };
            first += c.ports.len();
            answer.components.push(component);
        }
        Ok(answer)
    }

    fn of_changes(done: &[crom::remote::Remapped]) -> Result<Box<Self>, Fail> {
        let mut answer = Self::new();
        for d in done {
            let change = crom_remote_change_t {
                kind: answer.keep(d.kind.name())?,
                port: answer.keep(&d.port)?,
                before: answer.keep(&d.before)?,
                now: answer.keep(&d.now)?,
            };
            answer.changes.push(change);
        }
        Ok(answer)
    }
}

// Hands an answer and its array over; nothing is written unless everything can be.
unsafe fn give_answer<T>(
    answer: Box<crom_remote_t>,
    items: impl Fn(&crom_remote_t) -> &[T],
    out: *mut *mut crom_remote_t,
    array: *mut *const T,
    count: *mut usize,
) {
    let (pointer, len) = {
        let list = items(&answer);
        (if list.is_empty() { std::ptr::null() } else { list.as_ptr() }, list.len())
    };
    // SAFETY: the three were checked to be non-null by the caller.
    unsafe {
        out.write(Box::into_raw(answer));
        array.write(pointer);
        count.write(len);
    }
}

// A wait from the caller: negative is a mistake, not "no wait".
fn wait_of(ns: i64, what: &str) -> Result<Duration, Fail> {
    u64::try_from(ns).map(Duration::from_nanos).map_err(|_| argument(&format!("{what} cannot be negative")))
}

/// The components of the domain (of `ROS_DOMAIN_ID` and `CROM_SHM_DIR`) that can be
/// rewired, on every machine if this one has a daemon, and their ports.
#[no_mangle]
pub unsafe extern "C" fn crom_remote_ports(
    answer: *mut *mut crom_remote_t,
    components: *mut *const crom_remote_component_t,
    count: *mut usize,
) -> crom_status_t {
    guard(|| {
        let (answer, components, count) = (
            required(answer, "answer")?,
            required(components.cast::<*const u8>(), "components")?,
            required(count, "count")?,
        );
        let domain = crom::Domain::from_env().map_err(crom::Error::from)?;
        let built = crom_remote_t::of_ports(&crom::remote::ports(&domain))?;
        // SAFETY: all three checked above.
        unsafe { give_answer(built, |a| &a.components, answer, components.cast(), count) };
        Ok(())
    })
}

/// Points ports of component `node` (`machine:/node` for one of another machine)
/// elsewhere while it runs. Inputs switch once their new topic has data within
/// `when_ready_ns` if it is positive. Waits `timeout_ns` at most. All or nothing.
#[no_mangle]
pub unsafe extern "C" fn crom_remote_remap(
    node: *const c_char,
    rules: *const crom_remote_rule_t,
    rule_count: usize,
    when_ready_ns: i64,
    timeout_ns: i64,
    answer: *mut *mut crom_remote_t,
    changes: *mut *const crom_remote_change_t,
    count: *mut usize,
) -> crom_status_t {
    guard(|| {
        let (answer, changes, count) =
            (required(answer, "answer")?, required(changes.cast::<*const u8>(), "changes")?, required(count, "count")?);
        // SAFETY: forwarded from the caller.
        let node = unsafe { self::text(node, "node") }?;
        if rules.is_null() && rule_count > 0 {
            return Err(argument("rules is null"));
        }
        let given = if rule_count == 0 {
            &[][..]
        } else {
            // SAFETY: the caller passes `rule_count` rules, as the header requires.
            unsafe { std::slice::from_raw_parts(rules, rule_count) }
        };
        let mut pairs = Vec::with_capacity(given.len());
        for rule in given {
            // SAFETY: forwarded from the caller.
            pairs.push(unsafe {
                (self::text(rule.port, "the port of a rule")?, self::text(rule.topic, "the topic of a rule")?)
            });
        }
        let ready = wait_of(when_ready_ns, "when_ready")?;
        let limit = wait_of(timeout_ns, "timeout")?;
        let domain = crom::Domain::from_env().map_err(crom::Error::from)?;
        let done = crom::remote::remap(&domain, node, &pairs, (!ready.is_zero()).then_some(ready), limit)?;
        let built = crom_remote_t::of_changes(&done)?;
        // SAFETY: all three checked above.
        unsafe { give_answer(built, |a| &a.changes, answer, changes.cast(), count) };
        Ok(())
    })
}

/// Points every port of component `node` back where it was declared; what changed, as
/// [`crom_remote_remap`] says it.
#[no_mangle]
pub unsafe extern "C" fn crom_remote_reset(
    node: *const c_char,
    timeout_ns: i64,
    answer: *mut *mut crom_remote_t,
    changes: *mut *const crom_remote_change_t,
    count: *mut usize,
) -> crom_status_t {
    guard(|| {
        let (answer, changes, count) =
            (required(answer, "answer")?, required(changes.cast::<*const u8>(), "changes")?, required(count, "count")?);
        // SAFETY: forwarded from the caller.
        let node = unsafe { self::text(node, "node") }?;
        let limit = wait_of(timeout_ns, "timeout")?;
        let domain = crom::Domain::from_env().map_err(crom::Error::from)?;
        let done = crom::remote::reset(&domain, node, limit)?;
        let built = crom_remote_t::of_changes(&done)?;
        // SAFETY: all three checked above.
        unsafe { give_answer(built, |a| &a.changes, answer, changes.cast(), count) };
        Ok(())
    })
}

/// Frees an answer of [`crom_remote_ports`], [`crom_remote_remap`] or
/// [`crom_remote_reset`], and everything it handed out.
#[no_mangle]
pub unsafe extern "C" fn crom_remote_free(answer: *mut crom_remote_t) {
    if !answer.is_null() {
        // SAFETY: a non-null answer came from Box::into_raw in this library and is freed once.
        drop(unsafe { Box::from_raw(answer) });
    }
}

/// Frees text returned by this library.
#[no_mangle]
pub unsafe extern "C" fn crom_string_free(text: *mut c_char) {
    if !text.is_null() {
        // SAFETY: a non-null text came from CString::into_raw in this library and is freed once.
        drop(unsafe { CString::from_raw(text) });
    }
}

/// Connects to a topic for reading.
#[no_mangle]
pub unsafe extern "C" fn crom_connect_in(
    component: *mut crom_component_t,
    topic: *const c_char,
    ros_type: *const c_char,
    opts: *const crom_options_t,
    input: *mut *mut crom_in_t,
) -> crom_status_t {
    guard(|| {
        let out = required(input, "input")?;
        // SAFETY: forwarded from the caller.
        let (component, topic, ros_type) =
            unsafe { (shared(component)?, text(topic, "topic")?, text(ros_type, "type")?) };
        let inner = component.locked().connect_bytes(topic, ros_type, options(opts)?)?;
        let topic = c_topic(inner.topic());
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(Box::into_raw(Box::new(crom_in_t { inner, topic }))) };
        Ok(())
    })
}

/// Connects to a topic for writing.
#[no_mangle]
pub unsafe extern "C" fn crom_connect_out(
    component: *mut crom_component_t,
    topic: *const c_char,
    ros_type: *const c_char,
    opts: *const crom_options_t,
    output: *mut *mut crom_out_t,
) -> crom_status_t {
    guard(|| {
        let out = required(output, "output")?;
        // SAFETY: forwarded from the caller.
        let (component, topic, ros_type) =
            unsafe { (shared(component)?, text(topic, "topic")?, text(ros_type, "type")?) };
        let inner = component.locked().connect_out_bytes(topic, ros_type, options(opts)?)?;
        let topic = c_topic(inner.topic());
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(Box::into_raw(Box::new(crom_out_t { inner, topic }))) };
        Ok(())
    })
}

/// Destroys an input.
#[no_mangle]
pub unsafe extern "C" fn crom_in_destroy(input: *mut crom_in_t) {
    if !input.is_null() {
        // SAFETY: a non-null handle came from Box::into_raw in this library and is destroyed once.
        let _ = catch_unwind(AssertUnwindSafe(|| drop(unsafe { Box::from_raw(input) })));
    }
}

/// Destroys an output.
#[no_mangle]
pub unsafe extern "C" fn crom_out_destroy(output: *mut crom_out_t) {
    if !output.is_null() {
        // SAFETY: a non-null handle came from Box::into_raw in this library and is destroyed once.
        let _ = catch_unwind(AssertUnwindSafe(|| drop(unsafe { Box::from_raw(output) })));
    }
}

/// Topic of an input; an empty string for a null handle.
#[no_mangle]
pub unsafe extern "C" fn crom_in_topic(input: *const crom_in_t) -> *const c_char {
    // SAFETY: a non-null handle was created by this library.
    unsafe { input.as_ref() }.map_or(EMPTY.as_ptr().cast(), |i| i.topic.as_ptr())
}

/// Topic of an output; an empty string for a null handle.
#[no_mangle]
pub unsafe extern "C" fn crom_out_topic(output: *const crom_out_t) -> *const c_char {
    // SAFETY: a non-null handle was created by this library.
    unsafe { output.as_ref() }.map_or(EMPTY.as_ptr().cast(), |o| o.topic.as_ptr())
}

/// Whether a newer sample is available.
#[no_mangle]
pub unsafe extern "C" fn crom_in_updated(input: *mut crom_in_t, updated: *mut bool) -> crom_status_t {
    guard(|| {
        let out = required(updated, "updated")?;
        // SAFETY: forwarded from the caller.
        let value = unsafe { handle(input, "input") }?.inner.updated()?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(value) };
        Ok(())
    })
}

/// Blocks until a newer sample is available.
#[no_mangle]
pub unsafe extern "C" fn crom_in_wait(input: *mut crom_in_t, timeout_ns: i64, updated: *mut bool) -> crom_status_t {
    guard(|| {
        let out = required(updated, "updated")?;
        // SAFETY: forwarded from the caller.
        let value = unsafe { handle(input, "input") }?.inner.wait(timeout(timeout_ns))?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(value) };
        Ok(())
    })
}

unsafe fn sample_out(
    found: Option<(&[u8], SampleInfo)>,
    data: *mut *const u8,
    len: *mut usize,
    sample_info: *mut crom_sample_info_t,
    available: *mut bool,
) {
    // SAFETY: the four pointers were checked to be non-null by the caller of this function.
    unsafe {
        match found {
            Some((bytes, i)) => {
                data.write(bytes.as_ptr());
                len.write(bytes.len());
                sample_info.write(info(i));
                available.write(true);
            }
            None => {
                data.write(std::ptr::null());
                len.write(0);
                available.write(false);
            }
        }
    }
}

fn sample_arguments(
    data: *mut *const u8,
    len: *mut usize,
    sample_info: *mut crom_sample_info_t,
    available: *mut bool,
) -> Result<(), Fail> {
    required(data, "data")?;
    required(len, "len")?;
    required(sample_info, "info")?;
    required(available, "available")?;
    Ok(())
}

/// The newest sample, if not taken yet.
#[no_mangle]
pub unsafe extern "C" fn crom_in_take(
    input: *mut crom_in_t,
    data: *mut *const u8,
    len: *mut usize,
    sample_info: *mut crom_sample_info_t,
    available: *mut bool,
) -> crom_status_t {
    guard(|| {
        sample_arguments(data, len, sample_info, available)?;
        // SAFETY: forwarded from the caller; the output pointers were checked above.
        unsafe {
            let found = handle(input, "input")?.inner.take()?;
            sample_out(found, data, len, sample_info, available);
        }
        Ok(())
    })
}

/// How old the sample handed out last is, by the clock of the domain.
#[no_mangle]
pub unsafe extern "C" fn crom_in_age(input: *const crom_in_t, age_ns: *mut i64, available: *mut bool) -> crom_status_t {
    guard(|| {
        let age_out = required(age_ns, "age_ns")?;
        let available_out = required(available, "available")?;
        // SAFETY: forwarded from the caller.
        let input = unsafe { input.as_ref() }.ok_or_else(|| argument("input is null"))?;
        let age = input.inner.age();
        // SAFETY: both checked to be non-null above.
        unsafe {
            age_out.write(age.map_or(0, |a| i64::try_from(a.as_nanos()).unwrap_or(i64::MAX)));
            available_out.write(age.is_some());
        }
        Ok(())
    })
}

/// The newest sample the topic holds.
#[no_mangle]
pub unsafe extern "C" fn crom_in_latest(
    input: *mut crom_in_t,
    data: *mut *const u8,
    len: *mut usize,
    sample_info: *mut crom_sample_info_t,
    available: *mut bool,
) -> crom_status_t {
    guard(|| {
        sample_arguments(data, len, sample_info, available)?;
        // SAFETY: forwarded from the caller; the output pointers were checked above.
        unsafe {
            let found = handle(input, "input")?.inner.latest()?;
            sample_out(found, data, len, sample_info, available);
        }
        Ok(())
    })
}

/// The new sample of every writer, oldest first.
#[no_mangle]
pub unsafe extern "C" fn crom_in_drain(
    input: *mut crom_in_t,
    receive: crom_sample_fn,
    user: *mut c_void,
    count: *mut usize,
) -> crom_status_t {
    guard(|| {
        let receive = receive.ok_or_else(|| argument("receive is null"))?;
        // SAFETY: forwarded from the caller.
        let input = unsafe { handle(input, "input") }?;
        let n = input.inner.drain(|bytes, i| {
            let i = info(i);
            // SAFETY: the callback gets a valid buffer and info for the duration of the call.
            unsafe { receive(bytes.as_ptr(), bytes.len(), &i, user) };
        })?;
        if !count.is_null() {
            // SAFETY: a non-null `count` points to a writable size_t.
            unsafe { count.write(n) };
        }
        Ok(())
    })
}

/// Points the input at another topic.
#[no_mangle]
pub unsafe extern "C" fn crom_in_remap(
    input: *mut crom_in_t,
    topic: *const c_char,
    wait_ns: i64,
    switched: *mut bool,
) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        let (input, topic) = unsafe { (handle(input, "input")?, text(topic, "topic")?) };
        let done = if wait_ns < 0 {
            input.inner.remap(topic)?;
            true
        } else {
            input.inner.remap_when_ready(topic, timeout(wait_ns))?
        };
        input.topic = c_topic(input.inner.topic());
        if !switched.is_null() {
            // SAFETY: a non-null `switched` points to a writable bool.
            unsafe { switched.write(done) };
        }
        Ok(())
    })
}

/// Whether the topic has a live writer.
#[no_mangle]
pub unsafe extern "C" fn crom_in_has_writer(input: *const crom_in_t) -> bool {
    // SAFETY: a non-null handle was created by this library.
    catch_unwind(AssertUnwindSafe(|| unsafe { input.as_ref() }.is_some_and(|i| i.inner.has_writer()))).unwrap_or(false)
}

/// How many live writers the topic has.
#[no_mangle]
pub unsafe extern "C" fn crom_in_writers(input: *const crom_in_t) -> usize {
    // SAFETY: a non-null handle was created by this library.
    catch_unwind(AssertUnwindSafe(|| unsafe { input.as_ref() }.map_or(0, |i| i.inner.writers()))).unwrap_or(0)
}

/// Largest message the topic accepts; 0 for a null handle.
#[no_mangle]
pub unsafe extern "C" fn crom_out_capacity(output: *const crom_out_t) -> usize {
    // SAFETY: a non-null handle was created by this library.
    unsafe { output.as_ref() }.map_or(0, |o| o.inner.capacity())
}

/// How many inputs read the output right now; 0 for a null handle.
#[no_mangle]
pub unsafe extern "C" fn crom_out_readers(output: *const crom_out_t) -> usize {
    // SAFETY: a non-null handle was created by this library.
    unsafe { output.as_ref() }.map_or(0, |o| o.inner.readers())
}

fn seq_out(seq: *mut u64, value: u64) {
    if !seq.is_null() {
        // SAFETY: a non-null `seq` points to a writable uint64_t.
        unsafe { seq.write(value) };
    }
}

/// Publishes a copy of `data`.
#[no_mangle]
pub unsafe extern "C" fn crom_out_set(
    output: *mut crom_out_t,
    data: *const u8,
    len: usize,
    seq: *mut u64,
) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        let output = unsafe { handle(output, "output") }?;
        if data.is_null() && len != 0 {
            return Err(argument("data is null"));
        }
        if len > isize::MAX as usize {
            return Err(argument("len is out of range"));
        }
        // SAFETY: `data` points to `len` readable bytes, as the header requires; an empty message needs none.
        let bytes = if len == 0 { &[][..] } else { unsafe { std::slice::from_raw_parts(data, len) } };
        seq_out(seq, output.inner.set(bytes)?);
        Ok(())
    })
}

/// Publishes what `fill` writes into a shared memory buffer.
#[no_mangle]
pub unsafe extern "C" fn crom_out_set_with(
    output: *mut crom_out_t,
    fill: crom_fill_fn,
    user: *mut c_void,
    seq: *mut u64,
) -> crom_status_t {
    guard(|| {
        let fill = fill.ok_or_else(|| argument("fill is null"))?;
        // SAFETY: forwarded from the caller.
        let output = unsafe { handle(output, "output") }?;
        let value = output.inner.set_with(|buffer| {
            // SAFETY: the callback gets a writable buffer of the stated size for the duration of the call.
            let written = unsafe { fill(buffer.as_mut_ptr(), buffer.len(), user) };
            usize::try_from(written).map_err(|_| MessageError("the fill callback reported a failure".into()))
        })?;
        seq_out(seq, value);
        Ok(())
    })
}

/// Moves the output to another topic name.
#[no_mangle]
pub unsafe extern "C" fn crom_out_remap(output: *mut crom_out_t, topic: *const c_char) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        let (output, topic) = unsafe { (handle(output, "output")?, text(topic, "topic")?) };
        output.inner.remap(topic)?;
        output.topic = c_topic(output.inner.topic());
        Ok(())
    })
}

/// When the cycles of a component run.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct crom_schedule_t {
    /// Time between two cycles, in nanoseconds: more than zero, at most a day.
    pub period_ns: i64,
    /// How long a cycle may take from its scheduled start; zero for the period.
    pub deadline_ns: i64,
    /// Stop after this many cycles; zero for no limit.
    pub max_cycles: u64,
    /// Whether SIGINT and SIGTERM end the cycles in order.
    pub handle_signals: bool,
    /// Whether the cycles are tied to processor `cpu`. Only with real time.
    pub pin_cpu: bool,
    /// One of the `CROM_REALTIME_` values.
    pub realtime: i32,
    /// The processor the cycles are tied to, if `pin_cpu`.
    pub cpu: u32,
    /// The state the component starts in: a `CROM_STATE_` value, or zero for active.
    pub start_state: i32,
    /// Whether the caller is told of every transition (`CROM_TICK_TRANSITION`).
    pub managed: bool,
    /// What to do when the deadline is missed `miss_after` times in the last `miss_within`
    /// cycles: a `CROM_MISS_` value (zero: warn, at most every ten seconds).
    pub on_miss: i32,
    /// See `on_miss`: from 1 to `miss_within`; zero (with `on_miss` warn and
    /// `miss_within` zero) is nothing declared.
    pub miss_after: u32,
    /// See `on_miss`: from 1 to 64.
    pub miss_within: u32,
    /// What to do when an input is stale `stale_after` cycles in a row: a `CROM_MISS_`
    /// value. Zero here and in `stale_after`: nothing more than holding the cycles.
    pub on_stale: i32,
    /// See `on_stale`: at least 1; zero with `CROM_MISS_WARN` is nothing declared.
    pub stale_after: u32,
}

/// Say it, at most every ten seconds, and go on.
pub const CROM_MISS_WARN: i32 = 0;
/// Go to inactive.
pub const CROM_MISS_DEACTIVATE: i32 = 1;
/// The error processing of ROS 2 (`CROM_TRANSITION_ERROR`): recovered, unconfigured; not,
/// finalized.
pub const CROM_MISS_FAULT: i32 = 2;
/// End the cycles (`CROM_STOP_DEADLINE_MISSED`, `CROM_STOP_STALE`).
pub const CROM_MISS_STOP: i32 = 3;

fn miss_of(code: i32, what: &str) -> Result<crom::Miss, Fail> {
    match code {
        CROM_MISS_WARN => Ok(crom::Miss::Warn),
        CROM_MISS_DEACTIVATE => Ok(crom::Miss::Deactivate),
        CROM_MISS_FAULT => Ok(crom::Miss::Fault),
        CROM_MISS_STOP => Ok(crom::Miss::Stop),
        other => Err(argument(&format!("schedule: {what}: {other} is not a CROM_MISS_ value"))),
    }
}

/// Ordinary scheduling.
pub const CROM_REALTIME_OFF: i32 = 0;
/// Real time if the system allows it.
pub const CROM_REALTIME_IF_PERMITTED: i32 = 1;
/// Real time, or the cycles do not start.
pub const CROM_REALTIME_REQUIRED: i32 = 2;

/// The step has to run, and then `crom_cycle_end` has to be called.
pub const CROM_TICK_STEP: i32 = 0;
/// An input broke its freshness contract: the cycle was held and is over.
pub const CROM_TICK_HELD: i32 = 1;
/// The cycles are over.
pub const CROM_TICK_STOP: i32 = 2;

/// The component is asked to make a transition of its life cycle: `stop` says which
/// (a `CROM_TRANSITION_` value). Answer with `crom_cycle_transition_done`.
pub const CROM_TICK_TRANSITION: i32 = 3;
/// Only for a stage of a sequence: it has nothing to do in this cycle of the sequence.
pub const CROM_TICK_REST: i32 = 4;

/// From unconfigured to inactive.
pub const CROM_TRANSITION_CONFIGURE: i32 = 1;
/// From inactive to active.
pub const CROM_TRANSITION_ACTIVATE: i32 = 3;
/// From active to inactive.
pub const CROM_TRANSITION_DEACTIVATE: i32 = 4;
/// From inactive to unconfigured.
pub const CROM_TRANSITION_CLEANUP: i32 = 2;
/// From any state to finalized.
pub const CROM_TRANSITION_SHUTDOWN: i32 = 5;

/// Just created.
pub const CROM_STATE_UNCONFIGURED: i32 = 1;
/// Set up and not working.
pub const CROM_STATE_INACTIVE: i32 = 2;
/// Working.
pub const CROM_STATE_ACTIVE: i32 = 3;
/// Over.
pub const CROM_STATE_FINALIZED: i32 = 4;

/// The component was shut down.
pub const CROM_STOP_FINALIZED: i32 = 3;

/// The step asked for the end.
pub const CROM_STOP_STEP: i32 = 0;
/// SIGINT, SIGTERM or `crom_shutdown_request`.
pub const CROM_STOP_SHUTDOWN: i32 = 1;
/// The cycles of the schedule were done.
pub const CROM_STOP_MAX_CYCLES: i32 = 2;
/// The deadline kept being missed, and the schedule said to stop.
pub const CROM_STOP_DEADLINE_MISSED: i32 = 4;
/// An input kept being stale, and the schedule said to stop.
pub const CROM_STOP_STALE: i32 = 5;
/// Another activity of the same run ended, and the run ended with it.
pub const CROM_STOP_TOGETHER: i32 = 6;

/// What `crom_cycle_begin` found.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct crom_tick_t {
    /// One of the `CROM_TICK_` values.
    pub kind: i32,
    /// With `CROM_TICK_STOP`, one of the `CROM_STOP_` values.
    pub stop: i32,
    /// Number of the cycle, starting at 1.
    pub cycle: u64,
    /// The time of the cycle, nanoseconds since the Unix epoch.
    pub now_ns: i64,
    /// How long after its scheduled time the cycle started, in nanoseconds.
    pub late_ns: i64,
}

/// What happened during the cycles so far.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct crom_run_report_t {
    /// Why they ended: one of the `CROM_STOP_` values.
    pub stop: i32,
    /// Cycles in which the step ran.
    pub steps: u64,
    /// Cycles held because an input broke its freshness contract.
    pub held: u64,
    /// Cycles that finished after their deadline.
    pub deadline_misses: u64,
    /// Scheduled cycles that never started because the previous ones took too long.
    pub skipped: u64,
    /// Longest step, in nanoseconds.
    pub max_step_ns: i64,
    /// Longest delay between the scheduled start of a cycle and its real start, in nanoseconds.
    pub max_late_ns: i64,
    /// Real-time priority the cycles ran with; zero under ordinary scheduling.
    pub realtime_priority: i32,
}

/// The cycles of a component.
pub struct crom_cycle_t {
    inner: Cycle,
    tfs: TfList,
}

// The inputs of a cycle, as the caller gave them.
struct Inputs<'a>(&'a [*mut crom_in_t]);

// What a cycle takes a picture of: the inputs given, and the transforms of its component.
struct CyclePorts<'a>(Inputs<'a>, TfList);

impl Ports for CyclePorts<'_> {
    fn each(&mut self, f: &mut dyn FnMut(&mut dyn Port)) {
        self.0.each(f);
        let buffers = self.1.lock().unwrap_or_else(PoisonError::into_inner);
        for buffer in buffers.iter().filter_map(Weak::upgrade) {
            f(&mut *buffer.lock().unwrap_or_else(PoisonError::into_inner));
        }
    }
}

impl Ports for Inputs<'_> {
    fn each(&mut self, f: &mut dyn FnMut(&mut dyn Port)) {
        for pointer in self.0 {
            // SAFETY: every pointer was checked to be non-null, comes from this library and is
            // used by this thread only; one reference at a time, also if a handle is repeated.
            if let Some(input) = unsafe { pointer.as_mut() } {
                f(&mut input.inner);
            }
        }
    }
}

unsafe fn inputs<'a>(pointer: *const *mut crom_in_t, count: usize) -> Result<Inputs<'a>, Fail> {
    if count == 0 {
        return Ok(Inputs(&[]));
    }
    if pointer.is_null() {
        return Err(argument("inputs is null"));
    }
    if count > isize::MAX as usize / std::mem::size_of::<*mut crom_in_t>() {
        return Err(argument("too many inputs"));
    }
    // SAFETY: a non-null pointer refers to `count` handles, as the header requires.
    let list = unsafe { std::slice::from_raw_parts(pointer, count) };
    if list.iter().any(|p| p.is_null()) {
        return Err(argument("an input is null"));
    }
    Ok(Inputs(list))
}

fn nanos(d: Duration) -> i64 {
    i64::try_from(d.as_nanos()).unwrap_or(i64::MAX)
}

fn stop_code(stop: Stop) -> i32 {
    match stop {
        Stop::Step => CROM_STOP_STEP,
        Stop::Shutdown => CROM_STOP_SHUTDOWN,
        Stop::MaxCycles => CROM_STOP_MAX_CYCLES,
        Stop::Finalized => CROM_STOP_FINALIZED,
        Stop::DeadlineMissed => CROM_STOP_DEADLINE_MISSED,
        Stop::Stale => CROM_STOP_STALE,
        Stop::Together => CROM_STOP_TOGETHER,
    }
}

/// The freshness contract of an input.
#[no_mangle]
pub unsafe extern "C" fn crom_in_set_max_age(input: *mut crom_in_t, max_age_ns: i64) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        let input = unsafe { handle(input, "input") }?;
        input.inner.set_max_age(u64::try_from(max_age_ns).ok().map(Duration::from_nanos));
        Ok(())
    })
}

/// Prepares the cycles of a schedule.
#[no_mangle]
pub unsafe extern "C" fn crom_cycle_create(
    component: *mut crom_component_t,
    schedule: *const crom_schedule_t,
    cycle: *mut *mut crom_cycle_t,
) -> crom_status_t {
    // SAFETY: forwarded from the caller.
    guard(|| unsafe { cycle_create(component, None, schedule, cycle) })
}

/// Prepares cycles of a component besides its main ones, with a name of their own.
#[no_mangle]
pub unsafe extern "C" fn crom_cycle_create_named(
    component: *mut crom_component_t,
    name: *const c_char,
    schedule: *const crom_schedule_t,
    cycle: *mut *mut crom_cycle_t,
) -> crom_status_t {
    guard(|| {
        if component.is_null() {
            return Err(argument("component is null"));
        }
        // SAFETY: forwarded from the caller.
        let name = unsafe { text(name, "name") }?;
        // SAFETY: forwarded from the caller.
        unsafe { cycle_create(component, Some(name), schedule, cycle) }
    })
}

/// The schedule a crom_schedule_t asks for, every field checked: what a cycle would run.
unsafe fn schedule_of(schedule: *const crom_schedule_t) -> Result<Schedule, Fail> {
    if schedule.is_null() {
        return Err(argument("schedule is null"));
    }
    // Field by field and the flags as bytes, as with the options.
    // SAFETY: a non-null pointer refers to a readable crom_schedule_t, as the header requires.
    let (start_state, managed) = unsafe {
        (
            std::ptr::addr_of!((*schedule).start_state).read(),
            std::ptr::addr_of!((*schedule).managed).cast::<u8>().read(),
        )
    };
    if managed > 1 {
        return Err(argument("schedule: managed is neither true nor false"));
    }
    let start = match start_state {
        // What a structure of zeroes asks for: a component that simply works.
        0 => State::Active,
        other => u64::try_from(other)
            .ok()
            .and_then(State::from_code)
            .ok_or_else(|| argument(&format!("schedule: {other} is not a state")))?,
    };
    // SAFETY: as above.
    let (period_ns, deadline_ns, max_cycles, signals, pin, realtime, cpu) = unsafe {
        (
            std::ptr::addr_of!((*schedule).period_ns).read(),
            std::ptr::addr_of!((*schedule).deadline_ns).read(),
            std::ptr::addr_of!((*schedule).max_cycles).read(),
            std::ptr::addr_of!((*schedule).handle_signals).cast::<u8>().read(),
            std::ptr::addr_of!((*schedule).pin_cpu).cast::<u8>().read(),
            std::ptr::addr_of!((*schedule).realtime).read(),
            std::ptr::addr_of!((*schedule).cpu).read(),
        )
    };
    if signals > 1 {
        return Err(argument("schedule: handle_signals is neither true nor false"));
    }
    if pin > 1 {
        return Err(argument("schedule: pin_cpu is neither true nor false"));
    }
    let realtime = match realtime {
        CROM_REALTIME_OFF => Realtime::Off,
        CROM_REALTIME_IF_PERMITTED => Realtime::IfPermitted,
        CROM_REALTIME_REQUIRED => Realtime::Required,
        other => return Err(argument(&format!("schedule: {other} is not a way of asking for real time"))),
    };
    let period = u64::try_from(period_ns).ok().map(Duration::from_nanos);
    let mut built = period
        .and_then(Schedule::every)
        .ok_or_else(|| argument("schedule: the period must be more than zero and at most a day"))?
        .handle_signals(signals == 1);
    match deadline_ns {
        0 => {}
        d if d > 0 => built = built.deadline(Duration::from_nanos(d.unsigned_abs())),
        _ => return Err(argument("schedule: the deadline is negative")),
    }
    if max_cycles > 0 {
        built = built.max_cycles(max_cycles);
    }
    built = built.realtime(realtime).start_in(start).managed(managed == 1);
    if pin == 1 {
        built = built.cpu(usize::try_from(cpu).unwrap_or(usize::MAX));
    }
    // SAFETY: as above.
    let (on_miss, after, within, on_stale, stale_after) = unsafe {
        (
            std::ptr::addr_of!((*schedule).on_miss).read(),
            std::ptr::addr_of!((*schedule).miss_after).read(),
            std::ptr::addr_of!((*schedule).miss_within).read(),
            std::ptr::addr_of!((*schedule).on_stale).read(),
            std::ptr::addr_of!((*schedule).stale_after).read(),
        )
    };
    // Zeroes are "nothing declared" (warn, once a cycle is missed); anything else is
    // checked as it is, never corrected.
    if on_miss != CROM_MISS_WARN || after != 0 || within != 0 {
        built = built.on_miss(miss_of(on_miss, "on_miss")?, after, within);
    }
    // Nothing declared: held cycles, and nothing more.
    if on_stale != CROM_MISS_WARN || stale_after != 0 {
        built = built.on_stale(miss_of(on_stale, "on_stale")?, stale_after);
    }
    built.validate()?;
    Ok(built)
}

unsafe fn cycle_create(
    component: *mut crom_component_t,
    name: Option<&str>,
    schedule: *const crom_schedule_t,
    cycle: *mut *mut crom_cycle_t,
) -> Result<(), Fail> {
    {
        let out = required(cycle, "cycle")?;
        // Without a component: cycles that only keep time, for a sequence of components.
        // SAFETY: a non-null handle was created by this library and lives until it is destroyed.
        let component = unsafe { component.as_ref() };
        // SAFETY: forwarded from the caller.
        let built = unsafe { schedule_of(schedule) }?;
        let (inner, tfs) = match (component, name) {
            (Some(component), None) => (Cycle::for_component(&component.locked(), built)?, component.tfs_of("")),
            (Some(component), Some(name)) => {
                (Cycle::for_component_as(&component.locked(), name, built)?, component.tfs_of(name))
            }
            (None, _) => (Cycle::new(built)?, TfList::default()),
        };
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(Box::into_raw(Box::new(crom_cycle_t { inner, tfs }))) };
        Ok(())
    }
}

/// Destroys the cycles. The inputs are not touched.
#[no_mangle]
pub unsafe extern "C" fn crom_cycle_destroy(cycle: *mut crom_cycle_t) {
    if !cycle.is_null() {
        // SAFETY: a non-null handle was created by crom_cycle_create and is not used again.
        let owned = unsafe { Box::from_raw(cycle) };
        let _ = catch_unwind(AssertUnwindSafe(move || drop(owned)));
    }
}

/// Waits for the next cycle and takes the picture of the inputs.
#[no_mangle]
pub unsafe extern "C" fn crom_cycle_begin(
    cycle: *mut crom_cycle_t,
    inputs_list: *const *mut crom_in_t,
    count: usize,
    tick: *mut crom_tick_t,
) -> crom_status_t {
    guard(|| {
        let out = required(tick, "tick")?;
        // SAFETY: forwarded from the caller.
        let given = unsafe { inputs(inputs_list, count) }?;
        // SAFETY: forwarded from the caller.
        let cycle = unsafe { handle(cycle, "cycle") }?;
        let mut ports = CyclePorts(given, Arc::clone(&cycle.tfs));
        let found = match cycle.inner.begin(&mut ports)? {
            Begin::Step(t) => (CROM_TICK_STEP, CROM_STOP_STEP, t.cycle, t.now_ns, nanos(t.late)),
            Begin::Held(t) => (CROM_TICK_HELD, CROM_STOP_STEP, t.cycle, t.now_ns, nanos(t.late)),
            Begin::Stop(stop) => (CROM_TICK_STOP, stop_code(stop), 0, 0, 0),
            Begin::Transition(t) => (CROM_TICK_TRANSITION, t as i32, 0, 0, 0),
            Begin::Rest => (CROM_TICK_REST, CROM_STOP_STEP, 0, 0, 0),
        };
        let (kind, stop, number, now_ns, late_ns) = found;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(crom_tick_t { kind, stop, cycle: number, now_ns, late_ns }) };
        Ok(())
    })
}

/// Like `crom_cycle_begin`, for a cycle that is one stage of the cycle in progress of `whole`.
#[no_mangle]
pub unsafe extern "C" fn crom_cycle_begin_within(
    cycle: *mut crom_cycle_t,
    whole: *const crom_cycle_t,
    inputs_list: *const *mut crom_in_t,
    count: usize,
    tick: *mut crom_tick_t,
) -> crom_status_t {
    guard(|| {
        let out = required(tick, "tick")?;
        if std::ptr::eq(cycle.cast_const(), whole) {
            return Err(argument("a cycle cannot be a stage of itself"));
        }
        // SAFETY: forwarded from the caller.
        let given = unsafe { inputs(inputs_list, count) }?;
        // SAFETY: a non-null handle was created by this library; it is only read here, and
        // it is not `cycle` (checked above).
        let whole = unsafe { whole.as_ref() }.ok_or_else(|| argument("whole is null"))?;
        // SAFETY: forwarded from the caller.
        let cycle = unsafe { handle(cycle, "cycle") }?;
        let mut ports = CyclePorts(given, Arc::clone(&cycle.tfs));
        let found = match cycle.inner.begin_within(&whole.inner, &mut ports)? {
            Begin::Step(t) => (CROM_TICK_STEP, CROM_STOP_STEP, t.cycle, t.now_ns, nanos(t.late)),
            Begin::Held(t) => (CROM_TICK_HELD, CROM_STOP_STEP, t.cycle, t.now_ns, nanos(t.late)),
            Begin::Stop(stop) => (CROM_TICK_STOP, stop_code(stop), 0, 0, 0),
            Begin::Transition(t) => (CROM_TICK_TRANSITION, t as i32, 0, 0, 0),
            Begin::Rest => (CROM_TICK_REST, CROM_STOP_STEP, 0, 0, 0),
        };
        let (kind, stop, number, now_ns, late_ns) = found;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(crom_tick_t { kind, stop, cycle: number, now_ns, late_ns }) };
        Ok(())
    })
}

/// Makes `cycle` keep time for `stage`, which starts with `crom_cycle_begin_within` it.
#[no_mangle]
pub unsafe extern "C" fn crom_cycle_lead(cycle: *mut crom_cycle_t, stage: *const crom_cycle_t) -> crom_status_t {
    guard(|| {
        if std::ptr::eq(cycle.cast_const(), stage) {
            return Err(argument("a cycle cannot be a stage of itself"));
        }
        // SAFETY: a non-null handle was created by this library; it is only read here, and
        // it is not `cycle` (checked above).
        let stage = unsafe { stage.as_ref() }.ok_or_else(|| argument("stage is null"))?;
        // SAFETY: forwarded from the caller.
        unsafe { handle(cycle, "cycle") }?.inner.lead(&stage.inner);
        Ok(())
    })
}

/// Closes the cycle whose step just ran.
#[no_mangle]
pub unsafe extern "C" fn crom_cycle_end(
    cycle: *mut crom_cycle_t,
    inputs_list: *const *mut crom_in_t,
    count: usize,
) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        let mut ports = unsafe { inputs(inputs_list, count) }?;
        // SAFETY: forwarded from the caller.
        unsafe { handle(cycle, "cycle") }?.inner.end(&mut ports);
        Ok(())
    })
}

/// Accepts or refuses the transition the last `crom_cycle_begin` handed out.
#[no_mangle]
pub unsafe extern "C" fn crom_cycle_transition_done(cycle: *mut crom_cycle_t, accepted: bool) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        unsafe { handle(cycle, "cycle") }?.inner.transition_done(accepted);
        Ok(())
    })
}

/// Says that the code for the transition in progress in this thread failed instead of
/// refusing it (an exception): it is refused, and the run that drives it ends with this
/// error. Called from that code, before it returns. Text that is not UTF-8 is shown as is.
#[no_mangle]
pub unsafe extern "C" fn crom_transition_fail(reason: *const c_char) -> crom_status_t {
    guard(|| {
        let reason = if reason.is_null() {
            std::borrow::Cow::Borrowed("an error")
        } else {
            // SAFETY: a non-null pointer is a NUL-terminated text, as the header requires.
            unsafe { std::ffi::CStr::from_ptr(reason) }.to_string_lossy()
        };
        crom::fail_transition(&reason);
        Ok(())
    })
}

/// The state of the life cycle of the component of these cycles.
#[no_mangle]
pub unsafe extern "C" fn crom_cycle_state(cycle: *mut crom_cycle_t, state: *mut i32) -> crom_status_t {
    guard(|| {
        let out = required(state, "state")?;
        // SAFETY: forwarded from the caller.
        let value = unsafe { handle(cycle, "cycle") }?.inner.state() as i32;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(value) };
        Ok(())
    })
}

/// Makes the cycle in progress the last one.
#[no_mangle]
pub unsafe extern "C" fn crom_cycle_stop(cycle: *mut crom_cycle_t) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        unsafe { handle(cycle, "cycle") }?.inner.stop();
        Ok(())
    })
}

/// What happened so far.
#[no_mangle]
pub unsafe extern "C" fn crom_cycle_report(cycle: *mut crom_cycle_t, report: *mut crom_run_report_t) -> crom_status_t {
    guard(|| {
        let out = required(report, "report")?;
        // SAFETY: forwarded from the caller.
        let r = unsafe { handle(cycle, "cycle") }?.inner.report();
        let value = crom_run_report_t {
            stop: stop_code(r.stop),
            steps: r.steps,
            held: r.held,
            deadline_misses: r.deadline_misses,
            skipped: r.skipped,
            max_step_ns: nanos(r.max_step),
            max_late_ns: nanos(r.max_late),
            realtime_priority: r.realtime.unwrap_or(0),
        };
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(value) };
        Ok(())
    })
}

/// Whether a shutdown was requested, by a signal or by `crom_shutdown_request`.
#[no_mangle]
pub extern "C" fn crom_shutdown_requested() -> bool {
    crom::shutdown::requested()
}

/// Makes SIGINT and SIGTERM request a shutdown, which every wait of the library sees.
#[no_mangle]
pub extern "C" fn crom_shutdown_take_signals() -> crom_status_t {
    guard(|| crom::shutdown::install().map_err(|e| Fail(CROM_ERR_IO, format!("cannot take the signals: {e}"))))
}

/// Requests a shutdown from the program itself.
#[no_mangle]
pub extern "C" fn crom_shutdown_request() {
    crom::shutdown::request();
}

/// Forgets a request to shut down.
#[no_mangle]
pub extern "C" fn crom_shutdown_clear() {
    crom::shutdown::clear();
}

/// The monotonic clock the execution traces use, in nanoseconds.
#[no_mangle]
pub extern "C" fn crom_monotonic_ns() -> u64 {
    crom::monotonic_now_ns()
}

/// Records a stretch of a step in the execution trace of the component.
#[no_mangle]
pub unsafe extern "C" fn crom_cycle_trace(
    cycle: *mut crom_cycle_t,
    name: *const c_char,
    start_ns: u64,
    end_ns: u64,
) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        let name = unsafe { text(name, "name") }?;
        if name.is_empty() {
            return Err(argument("the name of a span is empty"));
        }
        // SAFETY: forwarded from the caller.
        unsafe { handle(cycle, "cycle") }?.inner.trace_span(name, start_ns, end_ns);
        Ok(())
    })
}

/// For whoever is debugging.
pub const CROM_LOG_DEBUG: i32 = 10;
/// Things going as expected.
pub const CROM_LOG_INFO: i32 = 20;
/// Something odd that the component can live with.
pub const CROM_LOG_WARN: i32 = 30;
/// Something failed.
pub const CROM_LOG_ERROR: i32 = 40;
/// Something failed and the component cannot go on.
pub const CROM_LOG_FATAL: i32 = 50;

fn level(code: i32) -> Result<Level, Fail> {
    u8::try_from(code)
        .ok()
        .filter(|c| (1..=100).contains(c))
        .map(Level::from_code)
        .ok_or_else(|| argument(&format!("{code} is not a level of a message")))
}

/// A message of the component for people: on the console and on /rosout. The text ends
/// at its NUL; what is not UTF-8 shows as U+FFFD.
#[no_mangle]
pub unsafe extern "C" fn crom_log(
    component: *mut crom_component_t,
    log_level: i32,
    message: *const c_char,
) -> crom_status_t {
    if message.is_null() {
        return guard(|| Err(argument("message is null")));
    }
    // SAFETY: the caller passes a NUL-terminated string, as the header requires.
    let length = unsafe { CStr::from_ptr(message) }.to_bytes().len();
    // SAFETY: forwarded from the caller, with the length of its text.
    unsafe { crom_log_n(component, log_level, message, length) }
}

/// A message of `length` bytes, for languages whose texts carry their length: a NUL
/// shows as a space and what is not UTF-8 as U+FFFD, the same rule for all of them.
#[no_mangle]
pub unsafe extern "C" fn crom_log_n(
    component: *mut crom_component_t,
    log_level: i32,
    message: *const c_char,
    length: usize,
) -> crom_status_t {
    guard(|| {
        let log_level = level(log_level)?;
        if message.is_null() && length > 0 {
            return Err(argument("message is null"));
        }
        let text = if length == 0 {
            &[][..]
        } else {
            // SAFETY: the caller passes `length` readable bytes, as the header requires.
            unsafe { std::slice::from_raw_parts(message.cast::<u8>(), length) }
        };
        // SAFETY: forwarded from the caller.
        unsafe { shared(component) }?.with_logger(|logger| {
            logger.log_bytes(log_level, text);
        });
        Ok(())
    })
}

/// Leaves out the messages of the component that are less serious than `log_level`.
#[no_mangle]
pub unsafe extern "C" fn crom_log_set_level(component: *mut crom_component_t, log_level: i32) -> crom_status_t {
    guard(|| {
        let log_level = level(log_level)?;
        // SAFETY: forwarded from the caller.
        unsafe { shared(component) }?.with_logger(|logger| logger.set_level(log_level));
        Ok(())
    })
}

/// The server of a service.
pub struct crom_server_t {
    inner: BytesServer,
}

/// A client of a service.
pub struct crom_client_t {
    inner: BytesClient,
}

/// A request a server took: it goes back with the answer.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct crom_ticket_t {
    /// Who asked.
    pub client: u64,
    /// Which of its requests it is.
    pub seq: u64,
}

/// Serves a service.
#[no_mangle]
pub unsafe extern "C" fn crom_serve(
    component: *mut crom_component_t,
    name: *const c_char,
    service_type: *const c_char,
    opts: *const crom_options_t,
    server: *mut *mut crom_server_t,
) -> crom_status_t {
    guard(|| {
        let out = required(server, "server")?;
        // SAFETY: forwarded from the caller.
        let (name, service_type) = unsafe { (text(name, "name")?, text(service_type, "service_type")?) };
        let opts = options(opts)?;
        // SAFETY: forwarded from the caller.
        let inner = unsafe { shared(component) }?.locked().serve_bytes(name, service_type, opts)?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(Box::into_raw(Box::new(crom_server_t { inner }))) };
        Ok(())
    })
}

/// Destroys a server.
#[no_mangle]
pub unsafe extern "C" fn crom_server_destroy(server: *mut crom_server_t) {
    if !server.is_null() {
        // SAFETY: a non-null handle was created by crom_serve and is not used again.
        let owned = unsafe { Box::from_raw(server) };
        let _ = catch_unwind(AssertUnwindSafe(move || drop(owned)));
    }
}

/// The next request that was not taken yet.
#[no_mangle]
pub unsafe extern "C" fn crom_server_take(
    server: *mut crom_server_t,
    data: *mut *const u8,
    len: *mut usize,
    ticket: *mut crom_ticket_t,
    available: *mut bool,
) -> crom_status_t {
    guard(|| {
        required(data, "data")?;
        required(len, "len")?;
        required(ticket, "ticket")?;
        required(available, "available")?;
        // SAFETY: forwarded from the caller; the output pointers were checked above.
        unsafe {
            match handle(server, "server")?.inner.take()? {
                Some((bytes, taken)) => {
                    let (client, seq) = taken.parts();
                    data.write(bytes.as_ptr());
                    len.write(bytes.len());
                    ticket.write(crom_ticket_t { client, seq });
                    available.write(true);
                }
                None => {
                    data.write(std::ptr::null());
                    len.write(0);
                    available.write(false);
                }
            }
        }
        Ok(())
    })
}

/// Answers the request a ticket came with.
#[no_mangle]
pub unsafe extern "C" fn crom_server_reply(
    server: *mut crom_server_t,
    ticket: *const crom_ticket_t,
    data: *const u8,
    len: usize,
) -> crom_status_t {
    guard(|| {
        if ticket.is_null() {
            return Err(argument("ticket is null"));
        }
        if data.is_null() && len > 0 {
            return Err(argument("data is null"));
        }
        // SAFETY: a non-null pointer refers to a readable ticket, and `data` to `len` bytes.
        let (ticket, bytes) =
            unsafe { (ticket.read(), if len == 0 { &[][..] } else { std::slice::from_raw_parts(data, len) }) };
        // SAFETY: forwarded from the caller.
        unsafe { handle(server, "server") }?.inner.reply(Ticket::from_parts(ticket.client, ticket.seq), bytes)?;
        Ok(())
    })
}

/// Makes requests to a service.
#[no_mangle]
pub unsafe extern "C" fn crom_client_create(
    component: *mut crom_component_t,
    name: *const c_char,
    service_type: *const c_char,
    opts: *const crom_options_t,
    client: *mut *mut crom_client_t,
) -> crom_status_t {
    guard(|| {
        let out = required(client, "client")?;
        // SAFETY: forwarded from the caller.
        let (name, service_type) = unsafe { (text(name, "name")?, text(service_type, "service_type")?) };
        let opts = options(opts)?;
        // SAFETY: forwarded from the caller.
        let inner = unsafe { shared(component) }?.locked().client_bytes(name, service_type, opts)?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(Box::into_raw(Box::new(crom_client_t { inner }))) };
        Ok(())
    })
}

/// Destroys a client.
#[no_mangle]
pub unsafe extern "C" fn crom_client_destroy(client: *mut crom_client_t) {
    if !client.is_null() {
        // SAFETY: a non-null handle was created by crom_client_create and is not used again.
        let owned = unsafe { Box::from_raw(client) };
        let _ = catch_unwind(AssertUnwindSafe(move || drop(owned)));
    }
}

/// Whether a server of the service is there.
#[no_mangle]
pub unsafe extern "C" fn crom_client_ready(client: *mut crom_client_t, ready: *mut bool) -> crom_status_t {
    guard(|| {
        let out = required(ready, "ready")?;
        // SAFETY: forwarded from the caller.
        let value = unsafe { handle(client, "client") }?.inner.server_ready();
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(value) };
        Ok(())
    })
}

/// Sends a request.
#[no_mangle]
pub unsafe extern "C" fn crom_client_call(
    client: *mut crom_client_t,
    data: *const u8,
    len: usize,
    seq: *mut u64,
) -> crom_status_t {
    guard(|| {
        if data.is_null() && len > 0 {
            return Err(argument("data is null"));
        }
        // SAFETY: a non-null pointer refers to `len` readable bytes, as the header requires.
        let bytes = if len == 0 { &[][..] } else { unsafe { std::slice::from_raw_parts(data, len) } };
        // SAFETY: forwarded from the caller.
        let number = unsafe { handle(client, "client") }?.inner.call(bytes)?;
        seq_out(seq, number);
        Ok(())
    })
}

/// The next answer that arrived.
#[no_mangle]
pub unsafe extern "C" fn crom_client_take(
    client: *mut crom_client_t,
    data: *mut *const u8,
    len: *mut usize,
    seq: *mut u64,
    available: *mut bool,
) -> crom_status_t {
    guard(|| {
        required(data, "data")?;
        required(len, "len")?;
        required(seq, "seq")?;
        required(available, "available")?;
        // SAFETY: forwarded from the caller; the output pointers were checked above.
        unsafe {
            match handle(client, "client")?.inner.take()? {
                Some((number, bytes)) => {
                    data.write(bytes.as_ptr());
                    len.write(bytes.len());
                    seq.write(number);
                    available.write(true);
                }
                None => {
                    data.write(std::ptr::null());
                    len.write(0);
                    available.write(false);
                }
            }
        }
        Ok(())
    })
}

/// Asks and waits for the answer, all in one.
#[no_mangle]
pub unsafe extern "C" fn crom_client_ask(
    client: *mut crom_client_t,
    data: *const u8,
    len: usize,
    timeout_ns: i64,
    answer: *mut *const u8,
    answer_len: *mut usize,
) -> crom_status_t {
    guard(|| {
        required(answer, "answer")?;
        required(answer_len, "answer_len")?;
        if data.is_null() && len > 0 {
            return Err(argument("data is null"));
        }
        // SAFETY: a non-null pointer refers to `len` readable bytes, as the header requires.
        let request = if len == 0 { &[][..] } else { unsafe { std::slice::from_raw_parts(data, len) } };
        // SAFETY: forwarded from the caller; the output pointers were checked above.
        unsafe {
            let bytes = handle(client, "client")?.inner.ask(request, timeout(timeout_ns))?;
            answer.write(bytes.as_ptr());
            answer_len.write(bytes.len());
        }
        Ok(())
    })
}

/// Sends a request and waits for its answer, for at most `timeout_ns`.
#[no_mangle]
pub unsafe extern "C" fn crom_client_call_wait(
    client: *mut crom_client_t,
    data: *const u8,
    len: usize,
    timeout_ns: i64,
    answer: *mut *const u8,
    answer_len: *mut usize,
    available: *mut bool,
) -> crom_status_t {
    guard(|| {
        required(answer, "answer")?;
        required(answer_len, "answer_len")?;
        required(available, "available")?;
        // SAFETY: a non-null pointer refers to `len` readable bytes, as the header requires.
        let request = unsafe { given(data, len) }?;
        // SAFETY: forwarded from the caller; the output pointers were checked above.
        unsafe {
            let got = handle(client, "client")?.inner.call_wait(request, timeout(timeout_ns))?;
            lend(got, answer, answer_len, available);
        }
        Ok(())
    })
}

/// The answer to the last request sent, once, when it has arrived.
#[no_mangle]
pub unsafe extern "C" fn crom_client_answer(
    client: *mut crom_client_t,
    data: *mut *const u8,
    len: *mut usize,
    available: *mut bool,
) -> crom_status_t {
    guard(|| {
        required(data, "data")?;
        required(len, "len")?;
        required(available, "available")?;
        // SAFETY: forwarded from the caller; the output pointers were checked above.
        unsafe {
            match handle(client, "client")?.inner.answer()? {
                Some(bytes) => {
                    data.write(bytes.as_ptr());
                    len.write(bytes.len());
                    available.write(true);
                }
                None => {
                    data.write(std::ptr::null());
                    len.write(0);
                    available.write(false);
                }
            }
        }
        Ok(())
    })
}

/// Whether the calling thread is running the step of a component right now.
#[no_mangle]
pub extern "C" fn crom_in_step() -> bool {
    crom::in_step()
}

/// Blocks until an answer may have arrived.
#[no_mangle]
pub unsafe extern "C" fn crom_client_wait(
    client: *mut crom_client_t,
    timeout_ns: i64,
    arrived: *mut bool,
) -> crom_status_t {
    guard(|| {
        let out = required(arrived, "arrived")?;
        // SAFETY: forwarded from the caller.
        let value = unsafe { handle(client, "client") }?.inner.wait(timeout(timeout_ns))?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(value) };
        Ok(())
    })
}

/// The types of a parameter, with the numbers of `rcl_interfaces/msg/ParameterType`.
pub const CROM_PARAM_BOOL: u8 = 1;
/// A whole number.
pub const CROM_PARAM_INTEGER: u8 = 2;
/// A number.
pub const CROM_PARAM_DOUBLE: u8 = 3;
/// Text.
pub const CROM_PARAM_STRING: u8 = 4;
/// Bytes.
pub const CROM_PARAM_BYTE_ARRAY: u8 = 5;
/// Several of `true` or `false`, one per byte.
pub const CROM_PARAM_BOOL_ARRAY: u8 = 6;
/// Several whole numbers.
pub const CROM_PARAM_INTEGER_ARRAY: u8 = 7;
/// Several numbers.
pub const CROM_PARAM_DOUBLE_ARRAY: u8 = 8;
/// Several texts.
pub const CROM_PARAM_STRING_ARRAY: u8 = 9;

// More items than this in a parameter is a mistake of the caller, not a parameter.
const MAX_PARAM_ITEMS: usize = 1 << 20;

/// The value of a parameter.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct crom_param_value_t {
    /// One of `CROM_PARAM_*`: which of the other fields holds the value.
    pub type_: u8,
    /// 0 or 1.
    pub bool_value: u8,
    /// A whole number.
    pub integer_value: i64,
    /// A number.
    pub double_value: f64,
    /// Text, NUL terminated.
    pub string_value: *const c_char,
    /// The items of an array: bytes (also for `true` and `false`), `int64_t`, `double`
    /// or `const char *`.
    pub array: *const c_void,
    /// How many items.
    pub count: usize,
}

/// What a parameter admits.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct crom_param_options_t {
    /// What it is for; may be null.
    pub description: *const c_char,
    /// 1 if nobody changes it after it is declared.
    pub read_only: u8,
    /// 1 if `min` and `max` are its limits.
    pub has_range: u8,
    /// The smallest value.
    pub min: f64,
    /// The largest value.
    pub max: f64,
}

/// A parameter of a component.
pub struct crom_param_t {
    inner: Param<ParamValue>,
    // What the last `crom_param_get` lent: texts, their addresses, and flags as bytes.
    text: CString,
    texts: Vec<CString>,
    pointers: Vec<*const c_char>,
    flags: Vec<u8>,
}

// SAFETY (caller): a non-null pointer refers to a readable value whose pointers hold
// what its type and count say, as the header requires.
unsafe fn param_value(pointer: *const crom_param_value_t) -> Result<ParamValue, Fail> {
    if pointer.is_null() {
        return Err(argument("value is null"));
    }
    // SAFETY: guaranteed by the caller. Read as plain data: no field is a Rust `bool`.
    let v = unsafe { pointer.read() };
    let array = |what: &str| -> Result<(), Fail> {
        if v.count > MAX_PARAM_ITEMS {
            return Err(argument(&format!("value: {} {what} are too many", v.count)));
        }
        if v.array.is_null() && v.count > 0 {
            return Err(argument("value: the array is null"));
        }
        Ok(())
    };
    Ok(match v.type_ {
        CROM_PARAM_BOOL if v.bool_value <= 1 => ParamValue::Bool(v.bool_value == 1),
        CROM_PARAM_BOOL => return Err(argument("value: neither true nor false")),
        CROM_PARAM_INTEGER => ParamValue::Integer(v.integer_value),
        CROM_PARAM_DOUBLE => ParamValue::Double(v.double_value),
        CROM_PARAM_STRING => {
            // SAFETY: a text the caller gives, NUL terminated as the header requires.
            ParamValue::String(unsafe { text(v.string_value, "value: the text") }?.to_string())
        }
        CROM_PARAM_BYTE_ARRAY | CROM_PARAM_BOOL_ARRAY => {
            array("bytes")?;
            let bytes: &[u8] = if v.count == 0 {
                &[]
            } else {
                // SAFETY: `array` was checked to be there; it holds `count` items of the
                // type the caller said, as the header requires.
                unsafe { std::slice::from_raw_parts(v.array.cast(), v.count) }
            };
            if v.type_ == CROM_PARAM_BYTE_ARRAY {
                ParamValue::Bytes(bytes.to_vec())
            } else if bytes.iter().all(|b| *b <= 1) {
                ParamValue::Bools(bytes.iter().map(|b| *b == 1).collect())
            } else {
                return Err(argument("value: an item is neither true nor false"));
            }
        }
        CROM_PARAM_INTEGER_ARRAY => {
            array("whole numbers")?;
            let items: &[i64] = if v.count == 0 {
                &[]
            } else {
                // SAFETY: `array` was checked to be there; it holds `count` items of the
                // type the caller said, as the header requires.
                unsafe { std::slice::from_raw_parts(v.array.cast(), v.count) }
            };
            ParamValue::Integers(items.to_vec())
        }
        CROM_PARAM_DOUBLE_ARRAY => {
            array("numbers")?;
            let items: &[f64] = if v.count == 0 {
                &[]
            } else {
                // SAFETY: `array` was checked to be there; it holds `count` items of the
                // type the caller said, as the header requires.
                unsafe { std::slice::from_raw_parts(v.array.cast(), v.count) }
            };
            ParamValue::Doubles(items.to_vec())
        }
        CROM_PARAM_STRING_ARRAY => {
            array("texts")?;
            let items: &[*const c_char] = if v.count == 0 {
                &[]
            } else {
                // SAFETY: `array` was checked to be there; it holds `count` items of the
                // type the caller said, as the header requires.
                unsafe { std::slice::from_raw_parts(v.array.cast(), v.count) }
            };
            let texts: Result<Vec<String>, Fail> = items
                .iter()
                // SAFETY: each item is a text the caller gives, NUL terminated.
                .map(|item| unsafe { text(*item, "value: a text") }.map(str::to_string))
                .collect();
            ParamValue::Strings(texts?)
        }
        other => return Err(argument(&format!("value: {other} is not a type of parameter"))),
    })
}

/// Declares a parameter with its default value, which fixes its type.
#[no_mangle]
pub unsafe extern "C" fn crom_param_declare(
    component: *mut crom_component_t,
    name: *const c_char,
    default_value: *const crom_param_value_t,
    opts: *const crom_param_options_t,
    param: *mut *mut crom_param_t,
) -> crom_status_t {
    guard(|| {
        let out = required(param, "param")?;
        // SAFETY: forwarded from the caller.
        let (name, default) = unsafe { (text(name, "name")?, param_value(default_value)?) };
        let mut options = ParamOptions::new();
        if !opts.is_null() {
            // SAFETY: a non-null pointer refers to a readable crom_param_options_t.
            let given = unsafe { opts.read() };
            if given.read_only > 1 || given.has_range > 1 {
                return Err(argument("options: a flag is neither true nor false"));
            }
            if !given.description.is_null() {
                // SAFETY: a non-null description is NUL terminated, as the header requires.
                options = options.description(unsafe { text(given.description, "options: the description") }?);
            }
            if given.read_only == 1 {
                options = options.read_only();
            }
            if given.has_range == 1 {
                options = options.range(given.min, given.max);
            }
        }
        // SAFETY: forwarded from the caller.
        let inner = unsafe { shared(component) }?.locked().param_with(name, default, options)?;
        let made = crom_param_t {
            inner,
            text: CString::default(),
            texts: Vec::new(),
            pointers: Vec::new(),
            flags: Vec::new(),
        };
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(Box::into_raw(Box::new(made))) };
        Ok(())
    })
}

/// Destroys the handle of a parameter. The parameter stays declared.
#[no_mangle]
pub unsafe extern "C" fn crom_param_destroy(param: *mut crom_param_t) {
    if !param.is_null() {
        // SAFETY: a non-null handle was created by crom_param_declare and is not used again.
        let owned = unsafe { Box::from_raw(param) };
        let _ = catch_unwind(AssertUnwindSafe(move || drop(owned)));
    }
}

/// The value of a parameter.
#[no_mangle]
pub unsafe extern "C" fn crom_param_get(param: *mut crom_param_t, value: *mut crom_param_value_t) -> crom_status_t {
    guard(|| {
        let out = required(value, "value")?;
        // SAFETY: forwarded from the caller.
        let p = unsafe { handle(param, "param") }?;
        let mut lent = crom_param_value_t {
            type_: 0,
            bool_value: 0,
            integer_value: 0,
            double_value: 0.0,
            string_value: std::ptr::null(),
            array: std::ptr::null(),
            count: 0,
        };
        let clean = |s: &str| CString::new(s.replace('\0', " ")).unwrap_or_default();
        let current = p.inner.get();
        lent.type_ = current.type_code();
        match current {
            ParamValue::Bool(v) => lent.bool_value = u8::from(*v),
            ParamValue::Integer(v) => lent.integer_value = *v,
            ParamValue::Double(v) => lent.double_value = *v,
            ParamValue::String(v) => {
                p.text = clean(v);
                lent.string_value = p.text.as_ptr();
            }
            ParamValue::Bytes(v) => (lent.array, lent.count) = (v.as_ptr().cast(), v.len()),
            ParamValue::Bools(v) => {
                p.flags = v.iter().map(|b| u8::from(*b)).collect();
                (lent.array, lent.count) = (p.flags.as_ptr().cast(), p.flags.len());
            }
            ParamValue::Integers(v) => (lent.array, lent.count) = (v.as_ptr().cast(), v.len()),
            ParamValue::Doubles(v) => (lent.array, lent.count) = (v.as_ptr().cast(), v.len()),
            ParamValue::Strings(v) => {
                p.texts = v.iter().map(|s| clean(s)).collect();
                p.pointers = p.texts.iter().map(|s| s.as_ptr()).collect();
                (lent.array, lent.count) = (p.pointers.as_ptr().cast(), p.pointers.len());
            }
        }
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(lent) };
        Ok(())
    })
}

/// Whether a parameter changed since its value was last read.
#[no_mangle]
pub unsafe extern "C" fn crom_param_updated(param: *mut crom_param_t, updated: *mut bool) -> crom_status_t {
    guard(|| {
        let out = required(updated, "updated")?;
        // SAFETY: forwarded from the caller.
        let value = unsafe { handle(param, "param") }?.inner.updated();
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(value) };
        Ok(())
    })
}

/// Whether a value for a parameter was given from outside when the program started.
#[no_mangle]
pub unsafe extern "C" fn crom_param_given(
    component: *mut crom_component_t,
    name: *const c_char,
    given: *mut bool,
) -> crom_status_t {
    guard(|| {
        let out = required(given, "given")?;
        // SAFETY: forwarded from the caller.
        let name = unsafe { text(name, "name") }?;
        // SAFETY: forwarded from the caller.
        let value = unsafe { shared(component) }?.locked().param_given(name);
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(value) };
        Ok(())
    })
}

/// Changes a parameter from inside the component.
#[no_mangle]
pub unsafe extern "C" fn crom_param_set(param: *mut crom_param_t, value: *const crom_param_value_t) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        let value = unsafe { param_value(value) }?;
        // SAFETY: forwarded from the caller.
        unsafe { handle(param, "param") }?.inner.set(value)?;
        Ok(())
    })
}

/// Answers what was asked about the parameters of a component from outside.
#[no_mangle]
pub unsafe extern "C" fn crom_component_serve_parameters(component: *mut crom_component_t) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        unsafe { shared(component) }?.locked().serve_parameters();
        Ok(())
    })
}

/// A newer goal replaces the one being pursued: the server is told to stop it.
pub const CROM_BUSY_REPLACE: i32 = 0;
/// A goal that arrives while another is pursued waits its turn.
pub const CROM_BUSY_QUEUE: i32 = 1;
/// A goal that arrives while another is pursued is rejected.
pub const CROM_BUSY_REJECT: i32 = 2;
/// A goal that was reached.
pub const CROM_GOAL_SUCCEEDED: i32 = 4;
/// A goal given up because it was asked to stop.
pub const CROM_GOAL_CANCELED: i32 = 5;
/// A goal given up by the server.
pub const CROM_GOAL_ABORTED: i32 = 6;

/// The server of an action, one goal at a time.
pub struct crom_action_server_t {
    inner: BytesGoalServer,
}

/// A client of an action.
pub struct crom_action_client_t {
    inner: BytesActionClient,
}

// Hands out borrowed bytes, or says that there are none.
// SAFETY (caller): the three pointers are valid for writing.
unsafe fn lend(bytes: Option<&[u8]>, data: *mut *const u8, len: *mut usize, available: *mut bool) {
    // SAFETY: guaranteed by the caller.
    unsafe {
        data.write(bytes.map_or(std::ptr::null(), <[u8]>::as_ptr));
        len.write(bytes.map_or(0, <[u8]>::len));
        available.write(bytes.is_some());
    }
}

// SAFETY (caller): a non-null `data` refers to `len` readable bytes.
unsafe fn given<'a>(data: *const u8, len: usize) -> Result<&'a [u8], Fail> {
    if data.is_null() && len > 0 {
        return Err(argument("data is null"));
    }
    // SAFETY: guaranteed by the caller.
    Ok(if len == 0 { &[] } else { unsafe { std::slice::from_raw_parts(data, len) } })
}

/// Serves an action, one goal at a time.
#[no_mangle]
pub unsafe extern "C" fn crom_serve_action(
    component: *mut crom_component_t,
    name: *const c_char,
    action_type: *const c_char,
    opts: *const crom_options_t,
    server: *mut *mut crom_action_server_t,
) -> crom_status_t {
    guard(|| {
        let out = required(server, "server")?;
        // SAFETY: forwarded from the caller.
        let (name, action_type) = unsafe { (text(name, "name")?, text(action_type, "action_type")?) };
        let opts = options(opts)?;
        // SAFETY: forwarded from the caller.
        let inner = unsafe { shared(component) }?.locked().serve_goal_bytes(name, action_type, opts)?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(Box::into_raw(Box::new(crom_action_server_t { inner }))) };
        Ok(())
    })
}

/// Destroys the server of an action.
#[no_mangle]
pub unsafe extern "C" fn crom_action_server_destroy(server: *mut crom_action_server_t) {
    if !server.is_null() {
        // SAFETY: a non-null handle was created by crom_serve_action and is not used again.
        let owned = unsafe { Box::from_raw(server) };
        let _ = catch_unwind(AssertUnwindSafe(move || drop(owned)));
    }
}

/// What to do with a goal that arrives while another is pursued.
#[no_mangle]
pub unsafe extern "C" fn crom_action_server_when_busy(server: *mut crom_action_server_t, busy: i32) -> crom_status_t {
    guard(|| {
        let policy = match busy {
            CROM_BUSY_REPLACE => WhenBusy::Replace,
            CROM_BUSY_QUEUE => WhenBusy::Queue,
            CROM_BUSY_REJECT => WhenBusy::Reject,
            other => return Err(argument(&format!("{other} is not a way to deal with a goal while busy"))),
        };
        // SAFETY: forwarded from the caller.
        unsafe { handle(server, "server") }?.inner.when_busy(policy);
        Ok(())
    })
}

/// Looks at what arrived. Once per step, before anything else.
#[no_mangle]
pub unsafe extern "C" fn crom_action_server_poll(server: *mut crom_action_server_t) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        unsafe { handle(server, "server") }?.inner.poll()?;
        Ok(())
    })
}

/// While no goal is pursued: the next goal that was asked for, to be decided on.
#[no_mangle]
pub unsafe extern "C" fn crom_action_server_offer(
    server: *mut crom_action_server_t,
    data: *mut *const u8,
    len: *mut usize,
    available: *mut bool,
) -> crom_status_t {
    guard(|| {
        required(data, "data")?;
        required(len, "len")?;
        required(available, "available")?;
        // SAFETY: forwarded from the caller; the output pointers were checked above.
        unsafe { lend(handle(server, "server")?.inner.offer()?, data, len, available) };
        Ok(())
    })
}

/// Takes the goal that was offered, or tells whoever asked that it is not taken.
#[no_mangle]
pub unsafe extern "C" fn crom_action_server_decide(server: *mut crom_action_server_t, accept: bool) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        unsafe { handle(server, "server") }?.inner.decide(accept)?;
        Ok(())
    })
}

/// The goal being pursued, and whether it was taken in this step.
#[no_mangle]
pub unsafe extern "C" fn crom_action_server_goal(
    server: *mut crom_action_server_t,
    data: *mut *const u8,
    len: *mut usize,
    available: *mut bool,
    started: *mut bool,
) -> crom_status_t {
    guard(|| {
        required(data, "data")?;
        required(len, "len")?;
        required(available, "available")?;
        required(started, "started")?;
        // SAFETY: forwarded from the caller; the output pointers were checked above.
        unsafe {
            let inner = &handle(server, "server")?.inner;
            lend(inner.goal(), data, len, available);
            started.write(inner.goal().is_some() && inner.started());
        }
        Ok(())
    })
}

/// Whether the goal being pursued was asked to stop.
#[no_mangle]
pub unsafe extern "C" fn crom_action_server_stop_requested(
    server: *mut crom_action_server_t,
    requested: *mut bool,
) -> crom_status_t {
    guard(|| {
        let out = required(requested, "requested")?;
        // SAFETY: forwarded from the caller.
        let value = unsafe { handle(server, "server") }?.inner.stop_requested()?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(value) };
        Ok(())
    })
}

/// Says how the goal being pursued is going.
#[no_mangle]
pub unsafe extern "C" fn crom_action_server_feedback(
    server: *mut crom_action_server_t,
    data: *const u8,
    len: usize,
) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        unsafe { handle(server, "server")?.inner.feedback(given(data, len)?) }?;
        Ok(())
    })
}

/// Says how the goal being pursued ended, with its result.
#[no_mangle]
pub unsafe extern "C" fn crom_action_server_finish(
    server: *mut crom_action_server_t,
    status: i32,
    data: *const u8,
    len: usize,
) -> crom_status_t {
    guard(|| {
        let status = match status {
            CROM_GOAL_SUCCEEDED => GoalStatus::Succeeded,
            CROM_GOAL_CANCELED => GoalStatus::Canceled,
            CROM_GOAL_ABORTED => GoalStatus::Aborted,
            other => return Err(argument(&format!("{other} is not a way for a goal to end"))),
        };
        // SAFETY: forwarded from the caller.
        unsafe { handle(server, "server")?.inner.finish(status, given(data, len)?) }?;
        Ok(())
    })
}

/// A goal of an action, by its name (`unique_identifier_msgs/UUID`).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct crom_goal_id_t {
    /// The sixteen bytes of the name.
    pub bytes: [u8; 16],
}

/// Not known to the server.
pub const CROM_GOAL_UNKNOWN: i32 = 0;
/// Accepted, not pursued yet.
pub const CROM_GOAL_ACCEPTED: i32 = 1;
/// Being pursued.
pub const CROM_GOAL_EXECUTING: i32 = 2;
/// Being pursued, and asked to stop.
pub const CROM_GOAL_CANCELING: i32 = 3;

/// The server of an action that pursues several goals at once.
pub struct crom_goals_server_t {
    inner: BytesActionServer,
}

fn goal_id(id: *const crom_goal_id_t) -> Result<GoalId, Fail> {
    // SAFETY: a non-null pointer to a goal id, as the header asks.
    let id = unsafe { id.as_ref() }.ok_or_else(|| argument("id is null"))?;
    Ok(GoalId(id.bytes))
}

/// Serves an action, several goals at once.
#[no_mangle]
pub unsafe extern "C" fn crom_serve_action_goals(
    component: *mut crom_component_t,
    name: *const c_char,
    action_type: *const c_char,
    opts: *const crom_options_t,
    server: *mut *mut crom_goals_server_t,
) -> crom_status_t {
    guard(|| {
        let out = required(server, "server")?;
        // SAFETY: forwarded from the caller.
        let (name, action_type) = unsafe { (text(name, "name")?, text(action_type, "action_type")?) };
        let opts = options(opts)?;
        // SAFETY: forwarded from the caller.
        let inner = unsafe { shared(component) }?.locked().serve_action_bytes(name, action_type, opts)?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(Box::into_raw(Box::new(crom_goals_server_t { inner }))) };
        Ok(())
    })
}

/// Destroys the server.
#[no_mangle]
pub unsafe extern "C" fn crom_goals_server_destroy(server: *mut crom_goals_server_t) {
    if !server.is_null() {
        // SAFETY: a non-null handle was created by crom_serve_action_goals and is not used again.
        let owned = unsafe { Box::from_raw(server) };
        let _ = catch_unwind(AssertUnwindSafe(move || drop(owned)));
    }
}

/// Looks at what arrived.
#[no_mangle]
pub unsafe extern "C" fn crom_goals_server_poll(server: *mut crom_goals_server_t) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        unsafe { handle(server, "server") }?.inner.poll()?;
        Ok(())
    })
}

/// The next goal that was asked for and not looked at yet: its name and the goal.
#[no_mangle]
pub unsafe extern "C" fn crom_goals_server_take_goal(
    server: *mut crom_goals_server_t,
    id: *mut crom_goal_id_t,
    data: *mut *const u8,
    len: *mut usize,
    available: *mut bool,
) -> crom_status_t {
    guard(|| {
        let id = required(id, "id")?;
        required(data, "data")?;
        required(len, "len")?;
        required(available, "available")?;
        // SAFETY: forwarded from the caller.
        let taken = unsafe { handle(server, "server") }?.inner.take_goal()?;
        // SAFETY: the output pointers were checked above.
        unsafe {
            id.write(crom_goal_id_t { bytes: taken.as_ref().map_or([0; 16], |(goal, _)| goal.0) });
            lend(taken.map(|(_, bytes)| bytes), data, len, available);
        }
        Ok(())
    })
}

/// Accepts or rejects a goal taken with crom_goals_server_take_goal.
#[no_mangle]
pub unsafe extern "C" fn crom_goals_server_decide(
    server: *mut crom_goals_server_t,
    id: *const crom_goal_id_t,
    accept: bool,
) -> crom_status_t {
    guard(|| {
        let id = goal_id(id)?;
        // SAFETY: forwarded from the caller.
        let server = unsafe { handle(server, "server") }?;
        if accept {
            server.inner.accept(id)?;
        } else {
            server.inner.reject(id)?;
        }
        Ok(())
    })
}

/// Where a goal is: one of CROM_GOAL_*.
#[no_mangle]
pub unsafe extern "C" fn crom_goals_server_status(
    server: *mut crom_goals_server_t,
    id: *const crom_goal_id_t,
    status: *mut i32,
) -> crom_status_t {
    guard(|| {
        let out = required(status, "status")?;
        let id = goal_id(id)?;
        // SAFETY: forwarded from the caller.
        let now = unsafe { handle(server, "server") }?.inner.status(id) as i32;
        // SAFETY: checked above.
        unsafe { out.write(now) };
        Ok(())
    })
}

/// The next goal that was asked to stop and the component was not told about yet.
#[no_mangle]
pub unsafe extern "C" fn crom_goals_server_take_cancel(
    server: *mut crom_goals_server_t,
    id: *mut crom_goal_id_t,
    available: *mut bool,
) -> crom_status_t {
    guard(|| {
        let id = required(id, "id")?;
        let available = required(available, "available")?;
        // SAFETY: forwarded from the caller.
        let taken = unsafe { handle(server, "server") }?.inner.take_cancel()?;
        // SAFETY: checked above.
        unsafe {
            id.write(crom_goal_id_t { bytes: taken.map_or([0; 16], |goal| goal.0) });
            available.write(taken.is_some());
        }
        Ok(())
    })
}

/// The goals being pursued: up to `capacity` of them in `ids`, and how many there are.
#[no_mangle]
pub unsafe extern "C" fn crom_goals_server_pursued(
    server: *mut crom_goals_server_t,
    ids: *mut crom_goal_id_t,
    capacity: usize,
    count: *mut usize,
) -> crom_status_t {
    guard(|| {
        let count = required(count, "count")?;
        if ids.is_null() && capacity > 0 {
            return Err(argument("ids is null"));
        }
        // SAFETY: forwarded from the caller.
        let server = unsafe { handle(server, "server") }?;
        let mut n = 0;
        for goal in server.inner.pursued() {
            if n < capacity {
                // SAFETY: `ids` holds `capacity` entries, as the header asks.
                unsafe { ids.add(n).write(crom_goal_id_t { bytes: goal.0 }) };
            }
            n += 1;
        }
        // SAFETY: checked above.
        unsafe { count.write(n) };
        Ok(())
    })
}

/// Says how a goal is going.
#[no_mangle]
pub unsafe extern "C" fn crom_goals_server_feedback(
    server: *mut crom_goals_server_t,
    id: *const crom_goal_id_t,
    data: *const u8,
    len: usize,
) -> crom_status_t {
    guard(|| {
        let id = goal_id(id)?;
        // SAFETY: forwarded from the caller.
        unsafe { handle(server, "server")?.inner.feedback(id, given(data, len)?) }?;
        Ok(())
    })
}

/// Says how a goal ended (one of CROM_GOAL_SUCCEEDED, _CANCELED, _ABORTED), with its result.
#[no_mangle]
pub unsafe extern "C" fn crom_goals_server_finish(
    server: *mut crom_goals_server_t,
    id: *const crom_goal_id_t,
    status: i32,
    data: *const u8,
    len: usize,
) -> crom_status_t {
    guard(|| {
        let id = goal_id(id)?;
        // SAFETY: forwarded from the caller.
        let server = unsafe { handle(server, "server") }?;
        // SAFETY: forwarded from the caller.
        let result = unsafe { given(data, len) }?;
        match status {
            CROM_GOAL_SUCCEEDED => server.inner.succeed(id, result)?,
            CROM_GOAL_CANCELED => server.inner.canceled(id, result)?,
            CROM_GOAL_ABORTED => server.inner.abort(id, result)?,
            other => return Err(argument(&format!("{other} is not a way for a goal to end"))),
        }
        Ok(())
    })
}

/// Asks an action.
#[no_mangle]
pub unsafe extern "C" fn crom_action_client_create(
    component: *mut crom_component_t,
    name: *const c_char,
    action_type: *const c_char,
    opts: *const crom_options_t,
    client: *mut *mut crom_action_client_t,
) -> crom_status_t {
    guard(|| {
        let out = required(client, "client")?;
        // SAFETY: forwarded from the caller.
        let (name, action_type) = unsafe { (text(name, "name")?, text(action_type, "action_type")?) };
        let opts = options(opts)?;
        // SAFETY: forwarded from the caller.
        let inner = unsafe { shared(component) }?.locked().action_client_bytes(name, action_type, opts)?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(Box::into_raw(Box::new(crom_action_client_t { inner }))) };
        Ok(())
    })
}

/// Destroys a client of an action.
#[no_mangle]
pub unsafe extern "C" fn crom_action_client_destroy(client: *mut crom_action_client_t) {
    if !client.is_null() {
        // SAFETY: a non-null handle was created by crom_action_client_create and is not used again.
        let owned = unsafe { Box::from_raw(client) };
        let _ = catch_unwind(AssertUnwindSafe(move || drop(owned)));
    }
}

/// Whether a server of the action is there.
#[no_mangle]
pub unsafe extern "C" fn crom_action_client_ready(
    client: *mut crom_action_client_t,
    ready: *mut bool,
) -> crom_status_t {
    guard(|| {
        let out = required(ready, "ready")?;
        // SAFETY: forwarded from the caller.
        let value = unsafe { handle(client, "client") }?.inner.server_ready();
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(value) };
        Ok(())
    })
}

/// Sends a goal, which becomes the one this client follows.
#[no_mangle]
pub unsafe extern "C" fn crom_action_client_send(
    client: *mut crom_action_client_t,
    data: *const u8,
    len: usize,
) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        unsafe { handle(client, "client")?.inner.send(given(data, len)?) }?;
        Ok(())
    })
}

/// News of the goal this client follows, once.
#[no_mangle]
pub unsafe extern "C" fn crom_action_client_feedback(
    client: *mut crom_action_client_t,
    latest: bool,
    data: *mut *const u8,
    len: *mut usize,
    available: *mut bool,
) -> crom_status_t {
    guard(|| {
        required(data, "data")?;
        required(len, "len")?;
        required(available, "available")?;
        // SAFETY: forwarded from the caller; the output pointers were checked above.
        unsafe { lend(handle(client, "client")?.inner.feedback(latest)?, data, len, available) };
        Ok(())
    })
}

/// How the goal this client follows ended, once, when it has.
#[no_mangle]
pub unsafe extern "C" fn crom_action_client_result(
    client: *mut crom_action_client_t,
    status: *mut i32,
    data: *mut *const u8,
    len: *mut usize,
    available: *mut bool,
) -> crom_status_t {
    guard(|| {
        required(status, "status")?;
        required(data, "data")?;
        required(len, "len")?;
        required(available, "available")?;
        // SAFETY: forwarded from the caller; the output pointers were checked above.
        unsafe {
            let ended = handle(client, "client")?.inner.result()?;
            status.write(ended.map_or(0, |(how, _)| how as i32));
            lend(ended.map(|(_, result)| result), data, len, available);
        }
        Ok(())
    })
}

/// Asks for a goal and waits until it ends, giving each piece of news to `news`.
#[no_mangle]
pub unsafe extern "C" fn crom_action_client_ask(
    client: *mut crom_action_client_t,
    goal: *const u8,
    len: usize,
    timeout_ns: i64,
    news: crom_bytes_fn,
    user: *mut c_void,
    status: *mut i32,
    result: *mut *const u8,
    result_len: *mut usize,
) -> crom_status_t {
    guard(|| {
        required(status, "status")?;
        required(result, "result")?;
        required(result_len, "result_len")?;
        // SAFETY: a non-null pointer refers to `len` readable bytes, as the header requires.
        let goal = unsafe { given(goal, len) }?;
        // SAFETY: forwarded from the caller; the output pointers were checked above.
        unsafe {
            let (how, bytes) = handle(client, "client")?.inner.ask(goal, timeout(timeout_ns), |piece| {
                if let Some(news) = news {
                    // SAFETY: the callback gets a valid buffer for the duration of the call.
                    news(piece.as_ptr(), piece.len(), user);
                }
            })?;
            status.write(how as i32);
            result.write(bytes.as_ptr());
            result_len.write(bytes.len());
        }
        Ok(())
    })
}

/// Whether this client follows a goal that has not ended yet.
#[no_mangle]
pub unsafe extern "C" fn crom_action_client_busy(client: *mut crom_action_client_t, busy: *mut bool) -> crom_status_t {
    guard(|| {
        let out = required(busy, "busy")?;
        // SAFETY: forwarded from the caller.
        let value = unsafe { handle(client, "client") }?.inner.busy();
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(value) };
        Ok(())
    })
}

/// Asks the server to stop pursuing the goal this client follows.
#[no_mangle]
pub unsafe extern "C" fn crom_action_client_stop(client: *mut crom_action_client_t) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        unsafe { handle(client, "client") }?.inner.stop()?;
        Ok(())
    })
}

/// Blocks until something may have happened to the goal. Refused inside a step.
#[no_mangle]
pub unsafe extern "C" fn crom_action_client_wait(
    client: *mut crom_action_client_t,
    timeout_ns: i64,
    happened: *mut bool,
) -> crom_status_t {
    guard(|| {
        let out = required(happened, "happened")?;
        // SAFETY: forwarded from the caller.
        let value = unsafe { handle(client, "client") }?.inner.wait(timeout(timeout_ns))?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(value) };
        Ok(())
    })
}

/// What time it is by the clock of the domain of a component.
#[no_mangle]
pub unsafe extern "C" fn crom_now_ns(component: *mut crom_component_t, now_ns: *mut i64) -> crom_status_t {
    guard(|| {
        let out = required(now_ns, "now_ns")?;
        // SAFETY: forwarded from the caller.
        let now = unsafe { shared(component) }?.clock.now_ns();
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(now) };
        Ok(())
    })
}

/// A rigid transform: a rotation (a unit quaternion: x, y, z, w), then a translation.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct crom_transform_t {
    /// x, y, z.
    pub translation: [f64; 3],
    /// A unit quaternion: x, y, z, w.
    pub rotation: [f64; 4],
}

/// A transform between two frames at an instant.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct crom_stamped_transform_t {
    /// What takes data in the source frame to the target frame.
    pub transform: crom_transform_t,
    /// The instant it holds at; 0 between frames that never move.
    pub stamp_ns: i64,
    /// Whether it is a guess ahead of the latest transform known.
    pub extrapolated: bool,
}

/// The transforms between frames, as a component knows them.
pub struct crom_tf_t {
    inner: Arc<Mutex<TfBuffer>>,
}

/// What tells where frames are.
pub struct crom_tf_broadcaster_t {
    inner: TfBroadcaster,
}

unsafe fn transform_in(pointer: *const crom_transform_t, what: &str) -> Result<Transform, Fail> {
    if pointer.is_null() {
        return Err(argument(&format!("{what} is null")));
    }
    // SAFETY: a non-null pointer refers to a readable crom_transform_t; any bits are numbers.
    let given = unsafe { pointer.read() };
    Ok(Transform { translation: given.translation, rotation: given.rotation })
}

fn transform_out(t: Transform) -> crom_transform_t {
    crom_transform_t { translation: t.translation, rotation: t.rotation }
}

fn span(ns: i64, what: &str) -> Result<Duration, Fail> {
    u64::try_from(ns).map(Duration::from_nanos).map_err(|_| argument(&format!("{what} is negative")))
}

impl crom_tf_t {
    fn buffer(&self) -> std::sync::MutexGuard<'_, TfBuffer> {
        self.inner.lock().unwrap_or_else(PoisonError::into_inner)
    }
}

/// The transforms between frames, read from `/tf` and `/tf_static`.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_create(component: *mut crom_component_t, tf: *mut *mut crom_tf_t) -> crom_status_t {
    // SAFETY: forwarded from the caller.
    guard(|| unsafe { tf_create(component, "", tf) })
}

/// Like `crom_tf_create`, for the cycles of the component with that name: they are the
/// ones that keep this buffer up to date, and it holds still during their steps.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_create_for(
    component: *mut crom_component_t,
    cycle: *const c_char,
    tf: *mut *mut crom_tf_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        let cycle = unsafe { text(cycle, "cycle") }?;
        if cycle.is_empty() {
            return Err(argument("cycle is empty"));
        }
        // SAFETY: forwarded from the caller.
        unsafe { tf_create(component, cycle, tf) }
    })
}

unsafe fn tf_create(component: *mut crom_component_t, cycle: &str, tf: *mut *mut crom_tf_t) -> Result<(), Fail> {
    let out = required(tf, "tf")?;
    // SAFETY: `out` was checked to be non-null.
    unsafe { out.write(std::ptr::null_mut()) };
    // SAFETY: forwarded from the caller.
    let component = unsafe { shared(component) }?;
    let inner = Arc::new(Mutex::new(component.locked().tf()?));
    let tfs = component.tfs_of(cycle);
    let mut known = tfs.lock().unwrap_or_else(PoisonError::into_inner);
    known.retain(|buffer| buffer.strong_count() > 0);
    known.push(Arc::downgrade(&inner));
    // SAFETY: `out` was checked to be non-null.
    unsafe { out.write(Box::into_raw(Box::new(crom_tf_t { inner }))) };
    Ok(())
}

/// Destroys the buffer. Null is accepted.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_destroy(tf: *mut crom_tf_t) {
    if !tf.is_null() {
        // SAFETY: a non-null handle was created by crom_tf_create and is not used again.
        let owned = unsafe { Box::from_raw(tf) };
        let _ = catch_unwind(AssertUnwindSafe(move || drop(owned)));
    }
}

/// Takes in the transforms that arrived, for a program without cycles.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_update(tf: *mut crom_tf_t) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        unsafe { handle(tf, "tf") }?.buffer().update()?;
        Ok(())
    })
}

unsafe fn looked_up(
    out: *mut crom_stamped_transform_t,
    found: Result<crom::Stamped, crom::TfError>,
) -> Result<(), Fail> {
    let found = found.map_err(|e| Fail(CROM_ERR_TRANSFORM, e.to_string()))?;
    let value = crom_stamped_transform_t {
        transform: transform_out(found.transform),
        stamp_ns: found.stamp_ns,
        extrapolated: found.extrapolated,
    };
    // SAFETY: the caller checked `out` to be non-null.
    unsafe { out.write(value) };
    Ok(())
}

/// What takes data in `source` to `target` at an instant.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_at(
    tf: *mut crom_tf_t,
    target: *const c_char,
    source: *const c_char,
    when_ns: i64,
    found: *mut crom_stamped_transform_t,
) -> crom_status_t {
    guard(|| {
        let out = required(found, "found")?;
        // SAFETY: forwarded from the caller.
        let (target, source) = unsafe { (text(target, "target")?, text(source, "source")?) };
        // SAFETY: forwarded from the caller.
        let answer = unsafe { handle(tf, "tf") }?.buffer().at(target, source, when_ns);
        // SAFETY: `out` was checked to be non-null.
        unsafe { looked_up(out, answer) }
    })
}

/// The latest transform there is between two frames.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_latest(
    tf: *mut crom_tf_t,
    target: *const c_char,
    source: *const c_char,
    found: *mut crom_stamped_transform_t,
) -> crom_status_t {
    guard(|| {
        let out = required(found, "found")?;
        // SAFETY: forwarded from the caller.
        let (target, source) = unsafe { (text(target, "target")?, text(source, "source")?) };
        // SAFETY: forwarded from the caller.
        let answer = unsafe { handle(tf, "tf") }?.buffer().latest(target, source);
        // SAFETY: `out` was checked to be non-null.
        unsafe { looked_up(out, answer) }
    })
}

/// `source` at one instant to `target` at another, through a frame that does not move.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_at_through(
    tf: *mut crom_tf_t,
    target: *const c_char,
    target_ns: i64,
    source: *const c_char,
    source_ns: i64,
    fixed: *const c_char,
    found: *mut crom_stamped_transform_t,
) -> crom_status_t {
    guard(|| {
        let out = required(found, "found")?;
        // SAFETY: forwarded from the caller.
        let (target, source, fixed) =
            unsafe { (text(target, "target")?, text(source, "source")?, text(fixed, "fixed")?) };
        // SAFETY: forwarded from the caller.
        let answer =
            unsafe { handle(tf, "tf") }?.buffer().tree().at_through(target, target_ns, source, source_ns, fixed);
        // SAFETY: `out` was checked to be non-null.
        unsafe { looked_up(out, answer) }
    })
}

/// How far ahead of the latest transform a lookup is still answered; 0 turns it off.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_set_future_extrapolation(tf: *mut crom_tf_t, ahead_ns: i64) -> crom_status_t {
    guard(|| {
        let ahead = span(ahead_ns, "ahead_ns")?;
        // SAFETY: forwarded from the caller.
        unsafe { handle(tf, "tf") }?.buffer().tree_mut().set_future_extrapolation(ahead);
        Ok(())
    })
}

/// The stretch of the past the speed of the frames is measured over.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_set_extrapolation_window(tf: *mut crom_tf_t, window_ns: i64) -> crom_status_t {
    guard(|| {
        let window = span(window_ns, "window_ns")?;
        if window.is_zero() {
            return Err(argument("window_ns is zero"));
        }
        // SAFETY: forwarded from the caller.
        unsafe { handle(tf, "tf") }?.buffer().tree_mut().set_extrapolation_window(window);
        Ok(())
    })
}

/// Tells this buffer, and nobody else, where `child` is with respect to `parent`: what a
/// component knows before it comes back on `/tf`. `taken` says whether it was kept.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_set(
    tf: *mut crom_tf_t,
    parent: *const c_char,
    child: *const c_char,
    stamp_ns: i64,
    transform: *const crom_transform_t,
    fixed: bool,
    taken: *mut bool,
) -> crom_status_t {
    guard(|| {
        let out = required(taken, "taken")?;
        // SAFETY: forwarded from the caller.
        let (parent, child) = unsafe { (text(parent, "parent")?, text(child, "child")?) };
        // SAFETY: forwarded from the caller.
        let transform = unsafe { transform_in(transform, "transform") }?;
        // SAFETY: forwarded from the caller.
        let kept = unsafe { handle(tf, "tf") }?.buffer().tree_mut().set(parent, child, stamp_ns, transform, fixed);
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(kept) };
        Ok(())
    })
}

/// How long transforms are kept.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_set_cache(tf: *mut crom_tf_t, cache_ns: i64) -> crom_status_t {
    guard(|| {
        let cache = span(cache_ns, "cache_ns")?;
        if cache.is_zero() {
            return Err(argument("cache_ns is zero"));
        }
        // SAFETY: forwarded from the caller.
        unsafe { handle(tf, "tf") }?.buffer().tree_mut().set_cache(cache);
        Ok(())
    })
}

/// What tells where frames are, on `/tf` and `/tf_static`.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_broadcaster_create(
    component: *mut crom_component_t,
    broadcaster: *mut *mut crom_tf_broadcaster_t,
) -> crom_status_t {
    guard(|| {
        let out = required(broadcaster, "broadcaster")?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(std::ptr::null_mut()) };
        // SAFETY: forwarded from the caller.
        let inner = unsafe { shared(component) }?.locked().tf_broadcaster()?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(Box::into_raw(Box::new(crom_tf_broadcaster_t { inner }))) };
        Ok(())
    })
}

/// Destroys the broadcaster. Null is accepted.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_broadcaster_destroy(broadcaster: *mut crom_tf_broadcaster_t) {
    if !broadcaster.is_null() {
        // SAFETY: a non-null handle was created by crom_tf_broadcaster_create and is not used again.
        let owned = unsafe { Box::from_raw(broadcaster) };
        let _ = catch_unwind(AssertUnwindSafe(move || drop(owned)));
    }
}

// A transform that a tree would not take is refused where it is told.
fn sound(parent: &str, child: &str, transform: &Transform) -> Result<(), Fail> {
    let numbers = transform.translation.iter().chain(&transform.rotation).all(|v| v.is_finite());
    let length: f64 = transform.rotation.iter().map(|v| v * v).sum();
    if !numbers || length < 1e-12 {
        return Err(argument("transform: a translation or a rotation that is none"));
    }
    let (parent, child) = (parent.trim_start_matches('/'), child.trim_start_matches('/'));
    if parent.is_empty() || child.is_empty() || parent == child {
        return Err(argument("a transform needs two different frames with a name"));
    }
    Ok(())
}

/// Tells where `child` is with respect to `parent` at an instant.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_send(
    broadcaster: *mut crom_tf_broadcaster_t,
    parent: *const c_char,
    child: *const c_char,
    stamp_ns: i64,
    transform: *const crom_transform_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        let (parent, child) = unsafe { (text(parent, "parent")?, text(child, "child")?) };
        // SAFETY: forwarded from the caller.
        let transform = unsafe { transform_in(transform, "transform") }?;
        sound(parent, child, &transform)?;
        // SAFETY: forwarded from the caller.
        unsafe { handle(broadcaster, "broadcaster") }?.inner.send(parent, child, stamp_ns, transform)?;
        Ok(())
    })
}

/// Tells where `child` is with respect to `parent`, for good.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_send_static(
    broadcaster: *mut crom_tf_broadcaster_t,
    parent: *const c_char,
    child: *const c_char,
    transform: *const crom_transform_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        let (parent, child) = unsafe { (text(parent, "parent")?, text(child, "child")?) };
        // SAFETY: forwarded from the caller.
        let transform = unsafe { transform_in(transform, "transform") }?;
        sound(parent, child, &transform)?;
        // SAFETY: forwarded from the caller.
        unsafe { handle(broadcaster, "broadcaster") }?.inner.send_static(parent, child, transform)?;
        Ok(())
    })
}

/// `b` and then `a`: what takes a point through `b` and then through `a`.
#[no_mangle]
pub unsafe extern "C" fn crom_transform_then(
    a: *const crom_transform_t,
    b: *const crom_transform_t,
    out: *mut crom_transform_t,
) -> crom_status_t {
    guard(|| {
        let out = required(out, "out")?;
        // SAFETY: forwarded from the caller.
        let (a, b) = unsafe { (transform_in(a, "a")?, transform_in(b, "b")?) };
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(transform_out(a.then(&b))) };
        Ok(())
    })
}

/// The transform that undoes `transform`.
#[no_mangle]
pub unsafe extern "C" fn crom_transform_inverse(
    transform: *const crom_transform_t,
    out: *mut crom_transform_t,
) -> crom_status_t {
    guard(|| {
        let out = required(out, "out")?;
        // SAFETY: forwarded from the caller.
        let transform = unsafe { transform_in(transform, "transform") }?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(transform_out(transform.inverse())) };
        Ok(())
    })
}

/// Where a point (x, y, z) is after the transform; `point` is read and written.
#[no_mangle]
pub unsafe extern "C" fn crom_transform_apply(transform: *const crom_transform_t, point: *mut f64) -> crom_status_t {
    guard(|| {
        let point = required(point, "point")?.cast::<[f64; 3]>();
        // SAFETY: forwarded from the caller.
        let transform = unsafe { transform_in(transform, "transform") }?;
        // SAFETY: `point` is non-null and refers to three doubles, as the header requires.
        unsafe { point.write(transform.apply(point.read())) };
        Ok(())
    })
}

/// A transform in the plane: a place (x, y) and a heading.
#[no_mangle]
pub unsafe extern "C" fn crom_transform_from_xy_yaw(
    x: f64,
    y: f64,
    yaw: f64,
    out: *mut crom_transform_t,
) -> crom_status_t {
    guard(|| {
        let out = required(out, "out")?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(transform_out(Transform::from_xy_yaw(x, y, yaw))) };
        Ok(())
    })
}

/// The heading of a transform: its rotation about z. 0 for a null pointer.
#[no_mangle]
pub unsafe extern "C" fn crom_transform_yaw(transform: *const crom_transform_t) -> f64 {
    // SAFETY: forwarded from the caller.
    catch_unwind(|| unsafe { transform_in(transform, "transform") }.map_or(0.0, |t| t.yaw())).unwrap_or(0.0)
}

/// A drift-free rate (see `crom::Rate`).
pub struct crom_rate_t {
    inner: crom::Rate,
}

/// A rate of `hz` cycles per second.
#[no_mangle]
pub unsafe extern "C" fn crom_rate_create_hz(hz: f64, rate: *mut *mut crom_rate_t) -> crom_status_t {
    guard(|| {
        let out = required(rate, "rate")?;
        let inner = crom::Rate::try_new(hz)?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(Box::into_raw(Box::new(crom_rate_t { inner }))) };
        Ok(())
    })
}

/// A rate given by its period.
#[no_mangle]
pub unsafe extern "C" fn crom_rate_create(period_ns: i64, rate: *mut *mut crom_rate_t) -> crom_status_t {
    guard(|| {
        let out = required(rate, "rate")?;
        let period = u64::try_from(period_ns).map_err(|_| argument("the period of a rate is negative"))?;
        let inner = crom::Rate::try_from_period(Duration::from_nanos(period))?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(Box::into_raw(Box::new(crom_rate_t { inner }))) };
        Ok(())
    })
}

/// Sleeps until the next tick; see `crom::Rate::sleep`.
#[no_mangle]
pub unsafe extern "C" fn crom_rate_sleep(rate: *mut crom_rate_t) -> crom_status_t {
    guard(|| {
        // SAFETY: forwarded from the caller.
        unsafe { handle(rate, "rate") }?.inner.sleep();
        Ok(())
    })
}

/// Ticks that could not be kept; 0 for a null rate.
#[no_mangle]
pub unsafe extern "C" fn crom_rate_missed(rate: *const crom_rate_t) -> u64 {
    // SAFETY: a non-null handle was created by this library.
    unsafe { rate.as_ref() }.map_or(0, |r| r.inner.missed())
}

/// The period in nanoseconds; 0 for a null rate.
#[no_mangle]
pub unsafe extern "C" fn crom_rate_period_ns(rate: *const crom_rate_t) -> i64 {
    // SAFETY: a non-null handle was created by this library.
    unsafe { rate.as_ref() }.map_or(0, |r| i64::try_from(r.inner.period().as_nanos()).unwrap_or(i64::MAX))
}

/// Destroys a rate; null is nothing.
#[no_mangle]
pub unsafe extern "C" fn crom_rate_destroy(rate: *mut crom_rate_t) {
    if !rate.is_null() {
        // SAFETY: a non-null handle came from Box::into_raw in this library and is destroyed once.
        let _ = catch_unwind(AssertUnwindSafe(|| drop(unsafe { Box::from_raw(rate) })));
    }
}

/// Lets something through at most once per period (see `crom::Throttle`).
pub struct crom_throttle_t {
    inner: crom::Throttle,
}

/// A throttle of period `period_ns`.
#[no_mangle]
pub unsafe extern "C" fn crom_throttle_create(period_ns: i64, throttle: *mut *mut crom_throttle_t) -> crom_status_t {
    guard(|| {
        let out = required(throttle, "throttle")?;
        let period = u64::try_from(period_ns).map_err(|_| argument("the period of a throttle is negative"))?;
        let inner = crom::Throttle::new(Duration::from_nanos(period))?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(Box::into_raw(Box::new(crom_throttle_t { inner }))) };
        Ok(())
    })
}

/// Whether this one goes through; false for a null throttle. From any thread.
#[no_mangle]
pub unsafe extern "C" fn crom_throttle_allow(throttle: *const crom_throttle_t) -> bool {
    // SAFETY: a non-null handle was created by this library; allow() is for any thread.
    unsafe { throttle.as_ref() }.is_some_and(|t| t.inner.allow())
}

/// Destroys a throttle; null is nothing.
#[no_mangle]
pub unsafe extern "C" fn crom_throttle_destroy(throttle: *mut crom_throttle_t) {
    if !throttle.is_null() {
        // SAFETY: a non-null handle came from Box::into_raw in this library and is destroyed once.
        let _ = catch_unwind(AssertUnwindSafe(|| drop(unsafe { Box::from_raw(throttle) })));
    }
}

/// Checks a schedule as a cycle would, without making one: CROM_OK, or what is wrong.
#[no_mangle]
pub unsafe extern "C" fn crom_schedule_check(schedule: *const crom_schedule_t) -> crom_status_t {
    // SAFETY: forwarded from the caller.
    guard(|| unsafe { schedule_of(schedule) }.map(|_| ()))
}

// A schedule of that period, everything else as a structure of zeroes asks (but the
// signals, handled).
fn schedule_with(period: Duration) -> crom_schedule_t {
    crom_schedule_t {
        period_ns: i64::try_from(period.as_nanos()).unwrap_or(i64::MAX),
        deadline_ns: 0,
        max_cycles: 0,
        handle_signals: true,
        pin_cpu: false,
        realtime: CROM_REALTIME_OFF,
        cpu: 0,
        start_state: 0,
        managed: false,
        on_miss: CROM_MISS_WARN,
        miss_after: 0,
        miss_within: 0,
        on_stale: CROM_MISS_WARN,
        stale_after: 0,
    }
}

/// A schedule of `hz` cycles per second, the period as the core computes it.
#[no_mangle]
pub unsafe extern "C" fn crom_schedule_hz(hz: f64, schedule: *mut crom_schedule_t) -> crom_status_t {
    guard(|| {
        let out = required(schedule, "schedule")?;
        let built = Schedule::hz(hz).ok_or_else(|| {
            argument(&format!("a schedule of {hz} Hz: a positive number of hertz, from one cycle a day to 1e9"))
        })?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(schedule_with(built.period())) };
        Ok(())
    })
}

/// A schedule of one cycle every `period_ns`.
#[no_mangle]
pub unsafe extern "C" fn crom_schedule_every(period_ns: i64, schedule: *mut crom_schedule_t) -> crom_status_t {
    guard(|| {
        let out = required(schedule, "schedule")?;
        let built = u64::try_from(period_ns)
            .ok()
            .and_then(|ns| Schedule::every(Duration::from_nanos(ns)))
            .ok_or_else(|| argument("the period of a schedule must be more than zero and at most a day"))?;
        // SAFETY: `out` was checked to be non-null.
        unsafe { out.write(schedule_with(built.period())) };
        Ok(())
    })
}
