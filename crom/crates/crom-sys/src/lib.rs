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

// No panic outside tests (Aud-13): what would be an invariant is written so that it cannot
// fail, or is an error; the few allowed say why (docs/api-rust.md, Panics).
#![cfg_attr(
    not(test),
    deny(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::unreachable,
        clippy::todo,
        clippy::unimplemented
    )
)]
#![deny(clippy::undocumented_unsafe_blocks)]
#![allow(non_camel_case_types)]
// Every function here is the documented C interface: its safety contract is the header's.
#![allow(clippy::missing_safety_doc)]

use crom::{
    Begin, BytesActionClient, BytesActionServer, BytesClient, BytesGoalServer, BytesIn, BytesOut, BytesServer, Clock,
    Component, Cycle, Domain, Error, GoalId, GoalStatus, Level, Logger, MessageError, Options, Param, ParamOptions,
    ParamValue, Port, Ports, Realtime, SampleInfo, Schedule, State, Stop, TfBroadcaster, Ticket, Transform, WhenBusy,
};
mod activities;
mod event_loops;
mod modes;
mod observe;
mod waits;
pub use activities::*;
pub use event_loops::*;
pub use modes::*;
pub use observe::*;
pub use waits::*;

use std::cell::RefCell;
use std::collections::HashMap;
use std::ffi::{c_char, c_void, CStr, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::Duration;

/// Version of the interface (Aud-23), `CROM_ABI_MAJOR` and `CROM_ABI_MINOR` in the header. A
/// program built for 1.N runs with a library 1.M, M >= N: a minor version only adds functions
/// and fields at the end of the structs that start with their size.
pub const ABI_MAJOR: u32 = 1;
/// See [`ABI_MAJOR`].
pub const ABI_MINOR: u32 = 15;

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
/// The system is sealed and this is not in what was sealed, or the run it was for is over.
pub const CROM_ERR_CLOSED: crom_status_t = 14;
/// A port used outside the activity it belongs to.
pub const CROM_ERR_ACTIVITY: crom_status_t = 15;
/// The modes of the system: none, no such mode, nobody to take a change (D-105).
pub const CROM_ERR_MODE: crom_status_t = 16;
/// A guarded state that code which did not finish left half updated (1.14, D-168): refused
/// until `crom_guarded_recover`.
pub const CROM_ERR_POISONED: crom_status_t = 17;
/// Answers of a client were overwritten before it took them (D-171).
pub const CROM_ERR_LOST: crom_status_t = 18;

// The transform buffers made for some cycles of a component.
type TfBuffers = Arc<Mutex<Vec<crom::WeakTf>>>;

// The transform buffers a cycle takes in what arrived to when it begins: those made for it
// by name, and those of the whole component (crom_tf_create), whichever cycle runs, an
// activity's too (8.25, case 16).
#[derive(Clone, Default)]
struct TfList(Vec<TfBuffers>);

impl TfList {
    fn each(&self, f: &mut dyn FnMut(&mut dyn Port)) {
        for list in &self.0 {
            let buffers = list.lock().unwrap_or_else(PoisonError::into_inner);
            // Each cycle takes its own view of a buffer it shares with others (8.25, case 16).
            for mut buffer in buffers.iter().filter_map(crom::WeakTf::upgrade) {
                f(&mut buffer);
            }
        }
    }
}

/// A component. Each of its cycles runs in its own thread, so what a step may call (the
/// time, saying something) does not wait for what another thread sets up.
pub struct crom_component_t {
    inner: Mutex<Component>,
    clock: Clock,
    // The component's own logger, made with it (never at a first line, which may be a
    // real-time step's); none for the component of the process, which says as the process (D-189).
    logger: Mutex<Option<Logger>>,
    // The buffers of transforms its cycles keep up to date, by the name of the cycles
    // ("" for the main ones).
    tfs: Mutex<HashMap<String, TfBuffers>>,
    // Its name and namespace, as C text.
    name: CString,
    namespace: CString,
}

impl crom_component_t {
    fn locked(&self) -> MutexGuard<'_, Component> {
        self.inner.lock().unwrap_or_else(PoisonError::into_inner)
    }

    // The buffers made for the cycles with a name ("": for the whole component).
    fn buffers_of(&self, cycle: &str) -> TfBuffers {
        let mut all = self.tfs.lock().unwrap_or_else(PoisonError::into_inner);
        Arc::clone(all.entry(cycle.to_string()).or_default())
    }

    // The buffers the cycles with a name take in: theirs and the component's.
    fn tfs_of(&self, cycle: &str) -> TfList {
        let mut lists = vec![self.buffers_of("")];
        if !cycle.is_empty() {
            lists.push(self.buffers_of(cycle));
        }
        TfList(lists)
    }

    fn with_logger(&self, f: impl FnOnce(&mut Logger)) {
        match self.logger.lock().unwrap_or_else(PoisonError::into_inner).as_mut() {
            Some(logger) => f(logger),
            None => {
                let _ = crom::process::with_logger(f);
            }
        }
    }
}

/// A topic open for reading.
pub struct crom_in_t {
    inner: BytesIn,
    // Its topic as C text, and the generation it was made at: made again when it moved,
    // also by a remap from outside (D-166).
    topic: Mutex<(u64, CString)>,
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
    /// Its size in bytes, as whoever made it knows it (Aud-23): `crom_options_default()`
    /// and `CROM_OPTIONS_INIT` set it.
    pub size: usize,
    /// Largest message in bytes.
    pub capacity: usize,
    /// Readers a written topic admits at once.
    pub max_readers: u32,
    /// History depth announced on the ROS graph.
    pub depth: u32,
    /// Reliable or best effort.
    pub reliable: u8,
    /// Transient local or volatile.
    pub transient_local: u8,
    /// Never leaves this machine.
    pub local: u8,
    /// For an output: how many of its last messages are kept for readers that drain.
    pub history: u32,
    /// Readers at once the writer never waits for.
    pub wait_free_readers: u32,
    /// Reserved whole, never made again.
    pub fixed: u8,
    /// Checked (D-110).
    pub integrity: u8,
    /// For an output: how long each message is good for after it is published, in
    /// nanoseconds (Aud-8); 0: for ever.
    pub valid_for_ns: u64,
    /// For an input of a real-time cycle: reads only writers that help it (ABI 1.14, D-177).
    pub wait_free: u8,
}

/// Where a sample comes from.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct crom_sample_info_t {
    /// Its size in bytes (Aud-23): what the library wrote of it, or, where the caller
    /// gives the memory, how much of it the caller knows (its `CROM_..._INIT` sets it).
    pub size: usize,
    /// Sequence number given by its writer.
    pub seq: u64,
    /// Source timestamp, nanoseconds since the Unix epoch.
    pub stamp_ns: i64,
    /// Which writer of the topic it comes from.
    pub writer: u64,
    /// What the input was bound to when it was given (ABI 1.14, D-166): see `crom_in_settle`.
    pub generation: u64,
    /// Messages of the same writer lost just before it, overwritten in its history before
    /// they were read (ABI 1.14, D-171): only a drain says it.
    pub lost: u64,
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
            Error::Lost { .. } => CROM_ERR_LOST,
            Error::WouldBlock { .. } => CROM_ERR_WOULD_BLOCK,
            Error::Parameter { .. }
            | Error::Cycle { .. }
            | Error::Options { .. }
            | Error::Argument(_)
            | Error::Refused(_) => CROM_ERR_ARGUMENT,
            Error::Shm(_) => CROM_ERR_SHM,
            Error::Io(_) => CROM_ERR_IO,
            Error::Mode(_) => CROM_ERR_MODE,
            Error::Poisoned { .. } => CROM_ERR_POISONED,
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

// What a call that waits gives besides its status (D-120): the text of its failure in
// `error`, to free with crom_string_free() (null if it went well), for a caller that cannot
// read crom_last_error() in the thread that waited (a pool thread of Node).
fn tell(error: Option<Out<'_, *mut c_char>>, status: crom_status_t) -> crom_status_t {
    if let Some(mut error) = error {
        let text = if status == CROM_OK {
            std::ptr::null_mut()
        } else {
            LAST_ERROR.try_with(|slot| slot.borrow().clone()).unwrap_or_default().into_raw()
        };
        error.put(text);
    }
    status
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

// The pointer arguments of a call are turned, once at its entry, into references, slices
// and outputs; the rest of the call is safe code. These converters stay `unsafe fn`: the
// header's contract on each pointer is what makes them sound.

// Borrowed text argument.
unsafe fn text<'a>(pointer: *const c_char, what: &str) -> Result<&'a str, Fail> {
    if pointer.is_null() {
        return Err(argument(&format!("{what} is null")));
    }
    // SAFETY: the caller passes a NUL-terminated string, as the header requires.
    unsafe { CStr::from_ptr(pointer) }.to_str().map_err(|_| argument(&format!("{what} is not valid UTF-8")))
}

// Text argument that may be null.
unsafe fn maybe_text<'a>(pointer: *const c_char, what: &str) -> Result<Option<&'a str>, Fail> {
    // SAFETY: forwarded from the caller.
    (!pointer.is_null()).then(|| unsafe { text(pointer, what) }).transpose()
}

unsafe fn handle<'a, T>(pointer: *mut T, what: &str) -> Result<&'a mut T, Fail> {
    // SAFETY: a non-null handle was created by this library and is used by one thread at a time.
    unsafe { pointer.as_mut() }.ok_or_else(|| argument(&format!("{what} is null")))
}

// A handle only read, or one several threads may use at once (a component).
unsafe fn shared<'a, T>(pointer: *const T, what: &str) -> Result<&'a T, Fail> {
    // SAFETY: a non-null handle was created by this library and lives until it is destroyed.
    unsafe { pointer.as_ref() }.ok_or_else(|| argument(&format!("{what} is null")))
}

// A value the caller passes by pointer, copied.
unsafe fn value<T: Copy>(pointer: *const T, what: &str) -> Result<T, Fail> {
    // SAFETY: a non-null pointer refers to a readable value with no invalid bits, as the header requires.
    unsafe { shared(pointer, what) }.copied()
}

// `len` bytes at `data`; null is only admitted for none.
unsafe fn bytes<'a>(data: *const u8, len: usize, what: &str) -> Result<&'a [u8], Fail> {
    if len == 0 {
        return Ok(&[]);
    }
    if data.is_null() {
        return Err(argument(&format!("{what} is null")));
    }
    if len > isize::MAX as usize {
        return Err(argument("len is out of range"));
    }
    // SAFETY: a non-null `data` refers to `len` readable bytes, as the header requires.
    Ok(unsafe { std::slice::from_raw_parts(data, len) })
}

// `count` values at `pointer`; null is only admitted for none.
unsafe fn array<'a, T>(pointer: *const T, count: usize, what: &str) -> Result<&'a [T], Fail> {
    if count == 0 {
        return Ok(&[]);
    }
    if pointer.is_null() {
        return Err(argument(&format!("{what} is null")));
    }
    if count > isize::MAX as usize / std::mem::size_of::<T>().max(1) {
        return Err(argument(&format!("too many {what}")));
    }
    // SAFETY: a non-null `pointer` refers to `count` readable values, as the header requires.
    Ok(unsafe { std::slice::from_raw_parts(pointer, count) })
}

// An output argument that must be there.
unsafe fn out<'a, T: Copy>(pointer: *mut T, what: &str) -> Result<Out<'a, T>, Fail> {
    // SAFETY: forwarded from the caller.
    unsafe { Out::new(pointer) }.ok_or_else(|| argument(&format!("{what} is null")))
}

// The structs of the interface that grow (Aud-23): each starts with `size_t size`, how much of
// it whoever made it knows. A program built against an older 1.x passes a shorter one; the
// library reads what is there over its defaults and writes no further than that. This is
// the one place that copies them by bytes.
// The structs that start with their size, each with what the library takes for what its
// caller does not know: `plain` for those a caller fills (every field valid for any bits),
// `written` for those the library writes. The layout test checks, against the header, that
// each is `#[repr(C)]` as C sees it and starts with `size`.
macro_rules! sized {
    // `[since 1.0 before f]`: fields from `f` on were added in a 1.x; 1.0 callers stop there.
    ($($kind:ident $t:ty $([since 1.0 before $first_new:ident])? => $base:expr),* $(,)?) => {
        $(
            // SAFETY: `#[repr(C)]` with `size: usize` first (the layout test checks it against
            // the header); `$base` is a valid value; a `plain` one holds only integers,
            // pointers and `u8` flags, valid for any bits.
            unsafe impl sized::Sized for $t {
                fn base() -> Self {
                    $base
                }
                fn since_1_0() -> usize {
                    sized!(@since $t $(, $first_new)?)
                }
            }
            sized!(@$kind $t);
        )*
    };
    (@plain $t:ty) => {
        // SAFETY: as said above.
        unsafe impl sized::Plain for $t {}
    };
    (@written $t:ty) => {};
    (@since $t:ty) => {
        std::mem::size_of::<$t>()
    };
    // Where the first field added after 1.0 starts, measured on a real value (offset_of is
    // newer than the oldest Rust supported, 1.75).
    (@since $t:ty, $first_new:ident) => {{
        let value = <$t as sized::Sized>::base();
        std::ptr::addr_of!(value.$first_new) as usize - std::ptr::addr_of!(value) as usize
    }};
}

mod sized {
    use std::mem::{size_of, MaybeUninit};

    /// A struct that starts with its size. SAFETY (implementor): `#[repr(C)]`, `size: usize`
    /// its first field, and `base()` a valid value of it.
    pub(crate) unsafe trait Sized: Copy {
        /// What the library takes for what the caller does not know.
        fn base() -> Self;
        /// The smallest size it takes: the whole struct of 1.0. When fields are added at
        /// the end in a 1.x, this stays the size of 1.0.
        fn since_1_0() -> usize;
    }

    fn too_small(given: usize, at_least: usize) -> String {
        format!("a struct of {given} bytes, smaller than the {at_least} of CROM 1.0: is its size set?")
    }

    /// A struct the caller fills. SAFETY (implementor): every field is valid for any bits
    /// (its flags are `u8` here, the `bool` of C: whoever takes them checks 0 or 1).
    pub(crate) unsafe trait Plain: Sized {}

    // What the caller passes, as this side knows it: its first `size` bytes over `base()`.
    // SAFETY (caller): `at` is non-null, aligned, and readable for the `size` it starts with.
    pub(crate) unsafe fn read<T: Plain>(at: *const T) -> Result<T, String> {
        let mut copy = MaybeUninit::new(T::base());
        // SAFETY: the caller's contract: an aligned struct that starts with its size and has
        // that many bytes; at most that many, and at most this side's, are copied over a
        // valid value, and any bits are valid in it (Plain).
        unsafe {
            let given = at.cast::<usize>().read();
            if given < T::since_1_0() {
                return Err(too_small(given, T::since_1_0()));
            }
            let known = given.min(size_of::<T>());
            std::ptr::copy_nonoverlapping(at.cast::<u8>(), copy.as_mut_ptr().cast::<u8>(), known);
            copy.as_mut_ptr().cast::<usize>().write(size_of::<T>());
            Ok(copy.assume_init())
        }
    }

    /// Where a call writes up to `len` structs that start with their size, an array of the
    /// caller: the size of its first is the step from one to the next (the `sizeof` of the
    /// caller), and none is written further than that.
    pub(crate) struct OutList<'a, T: Sized> {
        at: *mut u8,
        len: usize,
        step: usize,
        lent: std::marker::PhantomData<&'a mut [T]>,
    }

    impl<T: Sized> OutList<'_, T> {
        // None for null or none. SAFETY (caller): a non-null `at` is aligned and refers to
        // `len` structs of the caller, each writable for the size the first starts with.
        pub(crate) unsafe fn new(at: *mut T, len: usize) -> Result<Option<Self>, String> {
            if at.is_null() || len == 0 {
                return Ok(None);
            }
            // SAFETY: forwarded from the caller: the first is there and starts with its size.
            let step = unsafe { at.cast::<usize>().read() };
            if step < T::since_1_0() || step % std::mem::align_of::<T>() != 0 {
                return Err(too_small(step, T::since_1_0()));
            }
            if len.checked_mul(step).map_or(true, |bytes| bytes > isize::MAX as usize) {
                return Err("too many of them".to_string());
            }
            Ok(Some(Self { at: at.cast::<u8>(), len, step, lent: std::marker::PhantomData }))
        }

        /// Writes the `i`th (nothing past the end), and its size: the step.
        pub(crate) fn put(&mut self, i: usize, value: &T) {
            if i >= self.len {
                return;
            }
            let known = self.step.min(size_of::<T>());
            let mut sized = *value;
            // SAFETY: `new` checked `len` structs of `step` bytes at `at`, aligned; the `i`th
            // takes `known` bytes of a valid `sized`, whose size is then the step.
            unsafe {
                let at = self.at.add(i * self.step);
                std::ptr::copy_nonoverlapping((&mut sized as *mut T).cast::<u8>(), at, known);
                at.cast::<usize>().write(self.step);
            }
        }
    }

    /// Where a call writes a struct that starts with its size: checked at its entry, written
    /// later without unsafe, no further than the size the caller set.
    pub(crate) struct Out<'a, T: Sized> {
        at: *mut T,
        lent: std::marker::PhantomData<&'a mut T>,
    }

    impl<T: Sized> Out<'_, T> {
        // None for null. SAFETY (caller): a non-null `at` is aligned and writable for the
        // size it starts with, for the call, as the header requires.
        pub(crate) unsafe fn new(at: *mut T) -> Option<Self> {
            (!at.is_null()).then_some(Self { at, lent: std::marker::PhantomData })
        }

        pub(crate) fn put(&mut self, value: &T) -> Result<(), String> {
            let skip = size_of::<usize>();
            // SAFETY: `new` was given an aligned struct, writable for the size it starts with;
            // bytes `skip..known` of a valid `value` go into it, its size stays.
            unsafe {
                let given = self.at.cast::<usize>().read();
                if given < T::since_1_0() {
                    return Err(too_small(given, T::since_1_0()));
                }
                let known = given.min(size_of::<T>());
                std::ptr::copy_nonoverlapping(
                    (value as *const T).cast::<u8>().add(skip),
                    self.at.cast::<u8>().add(skip),
                    known.saturating_sub(skip),
                );
            }
            Ok(())
        }
    }
}

mod outputs {
    use std::marker::PhantomData;

    // Where a call writes a value: checked at its entry, written later without unsafe.
    pub(crate) struct Out<'a, T: Copy> {
        at: *mut T,
        lent: PhantomData<&'a mut T>,
    }

    impl<T: Copy> Out<'_, T> {
        // None for null. SAFETY (caller): a non-null `at` is aligned and writable for `'a`
        // (the call), as the header requires.
        pub(crate) unsafe fn new(at: *mut T) -> Option<Self> {
            (!at.is_null()).then_some(Self { at, lent: PhantomData })
        }

        pub(crate) fn put(&mut self, value: T) {
            // SAFETY: `new` was given a writable pointer; only `new` makes an `Out`.
            unsafe { self.at.write(value) };
        }
    }

    // Where a call writes up to `len` values; null takes none.
    pub(crate) struct OutArray<'a, T: Copy> {
        at: *mut T,
        len: usize,
        lent: PhantomData<&'a mut [T]>,
    }

    impl<T: Copy> OutArray<'_, T> {
        // SAFETY (caller): a non-null `at` refers to `len` aligned, writable values for `'a`
        // (the call), as the header requires.
        pub(crate) unsafe fn new(at: *mut T, len: usize) -> Self {
            Self { at, len: if at.is_null() { 0 } else { len }, lent: PhantomData }
        }

        // Writes value `i`; nothing past the end.
        pub(crate) fn put(&mut self, i: usize, value: T) {
            if i < self.len {
                // SAFETY: `new` was given `len` writable values at `at`; `i` is below `len`.
                unsafe { self.at.add(i).write(value) };
            }
        }
    }
}
pub(crate) use outputs::{Out, OutArray};

fn c_topic(topic: &str) -> CString {
    CString::new(topic).unwrap_or_default()
}

sized! {
    // What a caller fills (Plain: integers, pointers and `u8` flags), and its defaults.
    plain crom_options_t [since 1.0 before wait_free] => options_default(),
    plain crom_schedule_t [since 1.0 before on_alloc] => schedule_with(Duration::from_secs(1)),
    plain activities::crom_stage_t [since 1.0 before raises] => activities::stage_base(),
    plain crom_param_options_t => param_options_base(),
    // What the library writes where its caller says, no further than its size.
    written crom_tick_t [since 1.0 before deadline_misses] => crom_tick_t { size: std::mem::size_of::<crom_tick_t>(), ..Default::default() },
    written crom_run_report_t [since 1.0 before allocations] => crom_run_report_t { size: std::mem::size_of::<crom_run_report_t>(), ..Default::default() },
    written crom_sample_info_t [since 1.0 before generation] => crom_sample_info_t { size: std::mem::size_of::<crom_sample_info_t>(), ..Default::default() },
    written activities::crom_guarded_stats_t [since 1.0 before hold_overruns] => activities::crom_guarded_stats_t { size: std::mem::size_of::<activities::crom_guarded_stats_t>(), ..Default::default() },
    written observe::crom_topic_view_t => observe::crom_topic_view_t { size: std::mem::size_of::<observe::crom_topic_view_t>(), ..Default::default() },
}

#[cfg(test)]
mod sizes_of_1_0 {
    use super::sized::Sized;

    // What a program built for 1.0 gives keeps being taken: these numbers never change. A
    // struct that grows says where 1.0 ended (`[since 1.0 before ..]`), or this fails.
    #[test]
    #[cfg(target_pointer_width = "64")]
    fn a_struct_that_grows_still_takes_the_size_it_had() {
        let sizes = [
            ("crom_options_t", super::crom_options_t::since_1_0(), 48),
            ("crom_schedule_t", super::crom_schedule_t::since_1_0(), 104),
            ("crom_stage_t", super::activities::crom_stage_t::since_1_0(), 88),
            ("crom_param_options_t", super::crom_param_options_t::since_1_0(), 40),
            ("crom_tick_t", super::crom_tick_t::since_1_0(), 48),
            ("crom_run_report_t", super::crom_run_report_t::since_1_0(), 80),
            ("crom_sample_info_t", super::crom_sample_info_t::since_1_0(), 32),
            ("crom_guarded_stats_t", super::activities::crom_guarded_stats_t::since_1_0(), 40),
            ("crom_topic_view_t", super::observe::crom_topic_view_t::since_1_0(), 56),
        ];
        for (name, now, in_1_0) in sizes {
            assert!(now <= in_1_0, "{name}: a program of 1.0 gives {in_1_0} bytes and {now} are asked");
        }
    }
}

// Options of a parameter that say nothing.
fn param_options_base() -> crom_param_options_t {
    crom_param_options_t {
        size: std::mem::size_of::<crom_param_options_t>(),
        description: std::ptr::null(),
        read_only: 0,
        has_range: 0,
        required: 0,
        min: 0.0,
        max: 0.0,
    }
}

// Null is the default options.
unsafe fn options(given: *const crom_options_t) -> Result<Options, Fail> {
    if given.is_null() {
        return Ok(Options::default());
    }
    // SAFETY: the header's contract: a struct of the size it starts with.
    let o = unsafe { sized::read(given) }.map_err(|e| argument(&format!("options: {e}")))?;
    let (history, capacity, max_readers, depth, valid_for_ns) =
        (o.history, o.capacity, o.max_readers, o.depth, o.valid_for_ns);
    let (reliable, transient_local, local, wait_free_readers, fixed, integrity, wait_free) =
        (o.reliable, o.transient_local, o.local, o.wait_free_readers, o.fixed, o.integrity, o.wait_free);
    if reliable > 1 || transient_local > 1 || local > 1 || fixed > 1 || integrity > 1 || wait_free > 1 {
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
        integrity: integrity == 1,
        valid_for: (valid_for_ns != 0).then(|| Duration::from_nanos(valid_for_ns)),
        wait_free: wait_free == 1,
    })
}

fn info(i: SampleInfo, generation: u64) -> crom_sample_info_t {
    crom_sample_info_t {
        size: std::mem::size_of::<crom_sample_info_t>(),
        seq: i.seq,
        stamp_ns: i.stamp.nanoseconds(),
        writer: i.writer,
        generation,
        lost: i.lost,
    }
}

/// `CROM_REMAP_AT_ONCE`: `crom_in_remap` switches without waiting for data.
pub const CROM_REMAP_AT_ONCE: i64 = -1;
/// `CROM_WAIT_FOREVER`: a wait without limit.
pub const CROM_WAIT_FOREVER: i64 = i64::MAX;

// The one rule of every wait of the interface (D-118): from 0 (do not wait) to
// CROM_WAIT_FOREVER; a negative one is an error, never read as "do not wait".
pub(crate) fn timeout(ns: i64, what: &str) -> Result<Duration, Fail> {
    u64::try_from(ns)
        .map(Duration::from_nanos)
        .map_err(|_| argument(&format!("{what} cannot be negative (0 does not wait, CROM_WAIT_FOREVER has no limit)")))
}

/// The major version of the interface the library implements.
#[no_mangle]
pub extern "C" fn crom_abi_major() -> u32 {
    ABI_MAJOR
}

/// The minor version of the interface the library implements.
#[no_mangle]
pub extern "C" fn crom_abi_minor() -> u32 {
    ABI_MINOR
}

/// Text of the last failure in this thread.
#[no_mangle]
pub extern "C" fn crom_last_error() -> *const c_char {
    LAST_ERROR.try_with(|slot| slot.borrow().as_ptr()).unwrap_or(EMPTY.as_ptr().cast())
}

/// Default connection settings.
#[no_mangle]
pub unsafe extern "C" fn crom_options_default(options: *mut crom_options_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a writable struct of the size it starts with.
        let mut options = unsafe { sized::Out::new(options) }.ok_or_else(|| argument("options is null"))?;
        options.put(&options_default()).map_err(|e| argument(&format!("options: {e}")))
    })
}

/// The defaults of a connection, as this side knows them (for the tests of this crate).
#[doc(hidden)]
pub fn options_default() -> crom_options_t {
    let o = Options::default();
    crom_options_t {
        size: std::mem::size_of::<crom_options_t>(),
        capacity: o.capacity,
        max_readers: o.max_readers,
        depth: o.depth,
        reliable: u8::from(o.reliable),
        transient_local: u8::from(o.transient_local),
        local: u8::from(o.local),
        history: o.history,
        wait_free_readers: o.wait_free_readers,
        fixed: u8::from(o.fixed),
        integrity: u8::from(o.integrity),
        valid_for_ns: o.valid_for.map_or(0, |d| u64::try_from(d.as_nanos()).unwrap_or(u64::MAX)),
        wait_free: u8::from(o.wait_free),
    }
}

fn create(
    name: &str,
    namespace: Option<&str>,
    domain: Option<Domain>,
    arguments: Option<Vec<String>>,
    mut component: Out<'_, *mut crom_component_t>,
) -> Result<(), Fail> {
    let mut builder = Component::builder(name).namespace(namespace.unwrap_or("/"));
    if let Some(domain) = domain {
        builder = builder.domain(domain);
    }
    if let Some(arguments) = arguments {
        builder = builder.arguments(arguments);
    }
    component.put(Box::into_raw(Box::new(wrapped(builder.build()?))));
    Ok(())
}

// A component as the interface holds it.
fn wrapped(mut inner: Component) -> crom_component_t {
    let logger = Mutex::new(inner.take_logger());
    crom_component_t {
        clock: inner.clock().clone(),
        name: CString::new(inner.name()).unwrap_or_default(),
        namespace: CString::new(inner.namespace()).unwrap_or_default(),
        inner: Mutex::new(inner),
        logger,
        tfs: Mutex::new(HashMap::new()),
    }
}

// The component of the process (D-124): what a NULL component means where the header says
// so. Made the first time it is needed, called as the program, without services (crom::process),
// and kept until the process ends.
pub(crate) fn process() -> Result<&'static crom_component_t, Fail> {
    static MADE: Mutex<Option<&'static crom_component_t>> = Mutex::new(None);
    let mut made = MADE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    if let Some(component) = *made {
        return Ok(component);
    }
    let inner = crom::process::builder().build()?;
    // What the process says, with a NULL component, is said as this one (crom_log).
    crom::process::adopt(&inner);
    let component: &'static crom_component_t = Box::leak(Box::new(wrapped(inner)));
    *made = Some(component);
    Ok(component)
}

/// Creates a component in the domain given by the environment.
#[no_mangle]
pub unsafe extern "C" fn crom_component_create(
    name: *const c_char,
    node_namespace: *const c_char,
    component: *mut *mut crom_component_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: NUL-terminated texts and a writable `component`.
        let (component, name, namespace) =
            unsafe { (out(component, "component")?, text(name, "name")?, maybe_text(node_namespace, "namespace")?) };
        create(name, namespace, None, None, component)
    })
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
        // SAFETY: the header's contract: NUL-terminated texts and a writable `component`.
        let (shm_dir, component, name, namespace) = unsafe {
            (
                maybe_text(shm_dir, "shm_dir"),
                out(component, "component"),
                text(name, "name"),
                maybe_text(node_namespace, "namespace"),
            )
        };
        // The domain is checked first, as it always was.
        let domain = match shm_dir? {
            None => Domain::new(domain_id),
            Some(dir) => Domain::with_dir(domain_id, dir),
        }
        .map_err(|e| Fail::from(Error::from(e)))?;
        let (component, name, namespace) = (component?, name?, namespace?);
        create(name, namespace, Some(domain), None, component)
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
        // SAFETY: the header's contract: `count` NUL-terminated texts in `arguments`, the
        // other texts NUL-terminated, and a writable `component`.
        let (given, component, name, namespace) = unsafe {
            let given: Result<Vec<String>, Fail> = array(arguments, count, "arguments")?
                .iter()
                .map(|a| text(*a, "an argument").map(str::to_string))
                .collect();
            (given?, out(component, "component")?, text(name, "name")?, maybe_text(node_namespace, "namespace")?)
        };
        create(name, namespace, None, Some(given), component)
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
        // SAFETY: the header's contract: handles made by this library, alive for the call.
        let (component, leader) = unsafe { (shared(component, "component")?, shared(leader, "leader")?) };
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
        // SAFETY: the header's contract: handles made by this library, alive for the call.
        let (component, leader) = unsafe { (shared(component, "component")?, shared(leader, "leader")?) };
        let leader = leader.locked();
        let hook = OnTransition { code, context };
        component.locked().follow_with_verdict(&leader, move |t| hook.call(t))?;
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
        let wanted = u64::try_from(transition).ok().and_then(crom::Transition::from_code);
        let wanted = wanted.ok_or_else(|| argument(&format!("{transition} is not a transition")));
        // SAFETY: the header's contract: a handle made by this library and a writable `made`.
        let (mut made, wanted, component) = unsafe { (out(made, "made")?, wanted?, shared(component, "component")?) };
        let transitions = component.locked().transitions()?;
        // Without holding the component: its code may use it. Without code, its own (the core's
        // choice: crom_component_on_transition), or none.
        made.put(match on_transition {
            Some(code) => {
                let hook = OnTransition { code, context };
                transitions.make(wanted, |t| hook.call(t))?
            }
            None => transitions.make_own(wanted)?,
        });
        Ok(())
    })
}

// The names of the states and transitions of the life cycle as C text, made once from the
// core's words.
fn life_name(
    code: i32,
    names: &'static std::sync::OnceLock<Vec<(i32, CString)>>,
    all: fn() -> Vec<(i32, &'static str)>,
) -> *const c_char {
    let names =
        names.get_or_init(|| all().into_iter().map(|(n, word)| (n, CString::new(word).unwrap_or_default())).collect());
    names.iter().find(|(n, _)| *n == code).map_or(std::ptr::null(), |(_, word)| word.as_ptr())
}

/// The word of the core for a state of the life cycle (a CROM_STATE_ value):
/// `unconfigured`, `inactive`, `active` or `finalized`; NULL for another number. Static text
/// (ABI 1.14).
#[no_mangle]
pub extern "C" fn crom_state_name(state: i32) -> *const c_char {
    static NAMES: std::sync::OnceLock<Vec<(i32, CString)>> = std::sync::OnceLock::new();
    life_name(state, &NAMES, || {
        (1..=4).filter_map(|n| crom::State::from_code(n).map(|s| (n as i32, s.name()))).collect()
    })
}

/// The word of the core for a transition (a CROM_TRANSITION_ value): `configure`, `cleanup`,
/// `activate`, `deactivate`, `shutdown` or `error`; NULL for another number. Static text
/// (ABI 1.14).
#[no_mangle]
pub extern "C" fn crom_transition_name(transition: i32) -> *const c_char {
    static NAMES: std::sync::OnceLock<Vec<(i32, CString)>> = std::sync::OnceLock::new();
    life_name(transition, &NAMES, || {
        (1..=60).filter_map(|n| crom::Transition::of_number(n).map(|t| (n as i32, t.name()))).collect()
    })
}

/// Work to do with no step in progress: a status other than `CROM_OK` ends the run if it was
/// left (`crom_component_when_quiet`), and is returned if it was waited for (`_in_quiet`).
pub type crom_quiet_fn = unsafe extern "C" fn(context: *mut c_void) -> crom_status_t;
/// Frees what a work was given.
pub type crom_drop_fn = unsafe extern "C" fn(context: *mut c_void);

// Work of the caller, which frees what it was given however it ends: done, or never.
struct Work {
    code: crom_quiet_fn,
    free: Option<crom_drop_fn>,
    context: *mut c_void,
}

// SAFETY: the caller lets its code be called from the thread that drives the life cycle (the
// header says so).
unsafe impl Send for Work {}

impl Work {
    // Calls the caller's code: its status.
    fn status(self) -> crom_status_t {
        // SAFETY: the caller's code, given what it asked for, once.
        unsafe { (self.code)(self.context) }
    }

    fn run(self) -> Result<(), crom::Error> {
        let status = self.status();
        if status == CROM_OK {
            Ok(())
        } else {
            Err(crom::Error::Argument(format!("status {status}")))
        }
    }
}

impl Drop for Work {
    fn drop(&mut self) {
        if let Some(free) = self.free {
            // SAFETY: the caller's code, given what it asked for; the work is over.
            unsafe { free(self.context) };
        }
    }
}

/// Leaves work to be done between cycles, with no step of the group in progress (D-147).
#[no_mangle]
pub unsafe extern "C" fn crom_component_when_quiet(
    component: *mut crom_component_t,
    work: Option<crom_quiet_fn>,
    free: Option<crom_drop_fn>,
    context: *mut c_void,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library.
        let component = unsafe { shared(component, "component")? };
        let code = work.ok_or_else(|| argument("work is null"))?;
        let work = Work { code, free, context };
        component.locked().when_quiet(move || work.run());
        Ok(())
    })
}

/// Does `work` as `crom_component_when_quiet` does and waits for it (ABI 1.14, D-180): its
/// status. The component is not held meanwhile: the work may use it.
#[no_mangle]
pub unsafe extern "C" fn crom_component_in_quiet(
    component: *mut crom_component_t,
    work: Option<crom_quiet_fn>,
    context: *mut c_void,
    timeout_ns: i64,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library.
        let component = unsafe { shared(component, "component")? };
        let code = work.ok_or_else(|| argument("work is null"))?;
        let timeout = u64::try_from(timeout_ns)
            .ok()
            .filter(|ns| *ns > 0)
            .ok_or_else(|| argument("timeout_ns must be positive"))?;
        let transitions = component.locked().transitions()?;
        // Never run once this returns: the caller's context needs to live no longer.
        let work = Work { code, free: None, context };
        match transitions.in_quiet(move || Ok(work.status()), std::time::Duration::from_nanos(timeout))? {
            CROM_OK => Ok(()),
            status => Err(Fail(status, format!("its work in quiet gave status {status}"))),
        }
    })
}

/// Where a component is in its life.
#[no_mangle]
pub unsafe extern "C" fn crom_component_state(component: *mut crom_component_t, state: *mut i32) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `state`.
        let (mut state, component) = unsafe { (out(state, "state")?, shared(component, "component")?) };
        state.put(component.locked().state() as i32);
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

/// How many times the system reached another mode (D-121), to compare with an earlier
/// look outside a cycle; 0 for a null handle.
#[no_mangle]
pub unsafe extern "C" fn crom_component_mode_epoch(component: *const crom_component_t) -> u32 {
    // SAFETY: a non-null handle was created by this library and lives until it is destroyed.
    unsafe { component.as_ref() }.map_or(0, |c| c.locked().mode_epoch())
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
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated
        // text and a writable `json`.
        let (mut json, component, ros_type) =
            unsafe { (out(json, "json")?, shared(component, "component")?, text(ros_type, "type")?) };
        let description = component.locked().type_description_json(ros_type)?;
        let c = CString::new(description).map_err(|_| Fail(CROM_ERR_TYPE, "description contains NUL".into()))?;
        json.put(c.into_raw());
        Ok(())
    })
}

/// The one rule for the text of a CDR string (UTF-8 without NUL), for the codecs of every
/// language, and its characters (code points), which is what bounds count.
#[no_mangle]
pub unsafe extern "C" fn crom_cdr_text(data: *const c_char, size: usize, characters: *mut usize) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: `size` readable bytes and a writable `characters` if not null.
        let (data, characters) = unsafe { (bytes(data.cast(), size, "data")?, Out::new(characters)) };
        let text = crom::msg::cdr::text(data).map_err(|e| Fail(CROM_ERR_MESSAGE, e.0))?;
        if let Some(mut characters) = characters {
            characters.put(text.chars().count());
        }
        Ok(())
    })
}

/// The fields, constants and defaults of an installed type, as JSON.
#[no_mangle]
pub unsafe extern "C" fn crom_describe_type(ros_type: *const c_char, json: *mut *mut c_char) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a NUL-terminated text and a writable `json`.
        let (mut json, ros_type) = unsafe { (out(json, "json")?, text(ros_type, "type")?) };
        let description = crom::describe_type(ros_type)?;
        let c = CString::new(description).map_err(|_| Fail(CROM_ERR_TYPE, "description contains NUL".into()))?;
        json.put(c.into_raw());
        Ok(())
    })
}

/// The text of an installed message type and of the types it contains, as `ros2 bag`
/// keeps it (D-125).
#[no_mangle]
pub unsafe extern "C" fn crom_type_definition(ros_type: *const c_char, text_out: *mut *mut c_char) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a NUL-terminated text and a writable `text_out`.
        let (mut text_out, ros_type) = unsafe { (out(text_out, "text")?, text(ros_type, "type")?) };
        text_out.put(std::ptr::null_mut());
        let definition = crom::types::installed_definition(ros_type)?;
        let c = CString::new(definition).map_err(|_| Fail(CROM_ERR_TYPE, "definition contains NUL".into()))?;
        text_out.put(c.into_raw());
        Ok(())
    })
}

/// The room of a shared value or a mailbox: the size given, or the largest message of its type.
#[no_mangle]
pub unsafe extern "C" fn crom_type_room(
    name: *const c_char,
    ros_type: *const c_char,
    given: usize,
    room: *mut usize,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: NUL-terminated texts and a writable `room`.
        let (mut room, name, ros_type) = unsafe { (out(room, "room")?, text(name, "name")?, text(ros_type, "type")?) };
        room.put(crom::types::room(name, ros_type, (given != 0).then_some(given))?);
        Ok(())
    })
}

/// The installed interfaces and message types, as JSON (D-125).
#[no_mangle]
pub unsafe extern "C" fn crom_types_installed(json: *mut *mut c_char) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a writable `json`.
        let mut json = unsafe { out(json, "json")? };
        let c = CString::new(crom::types::installed_json())
            .map_err(|_| Fail(CROM_ERR_IO, "a name with a NUL in it".into()))?;
        json.put(c.into_raw());
        Ok(())
    })
}

/// A port of a component, as [`crom_remote_ports`] gives it. The texts belong to the
/// answer.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct crom_remote_port_t {
    /// Its size in bytes (Aud-23): what the library wrote of it, or, where the caller
    /// gives the memory, how much of it the caller knows (its `CROM_..._INIT` sets it).
    pub size: usize,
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
    /// Its size in bytes (Aud-23): what the library wrote of it, or, where the caller
    /// gives the memory, how much of it the caller knows (its `CROM_..._INIT` sets it).
    pub size: usize,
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
    /// Its size in bytes (Aud-23): what the library wrote of it, or, where the caller
    /// gives the memory, how much of it the caller knows (its `CROM_..._INIT` sets it).
    pub size: usize,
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

// The texts and lists of texts an answer of the interface hands out: kept by it, their
// buffers never move while it lives (D-118, one for every answer).
#[derive(Default)]
pub(crate) struct Kept {
    texts: Vec<CString>,
    lists: Vec<Vec<*const c_char>>,
}

impl Kept {
    // A text kept; interior NULs cannot be in a C string.
    pub(crate) fn keep(&mut self, text: &str) -> Result<*const c_char, Fail> {
        let c = CString::new(text).map_err(|_| argument("a text of the answer contains NUL"))?;
        let pointer = c.as_ptr();
        self.texts.push(c);
        Ok(pointer)
    }

    // The same, or null for none.
    pub(crate) fn keep_maybe(&mut self, text: Option<&str>) -> Result<*const c_char, Fail> {
        text.map_or(Ok(std::ptr::null()), |t| self.keep(t))
    }

    // A list of texts kept: its first item (null for none) and its length.
    pub(crate) fn keep_list(&mut self, items: &[String]) -> Result<(*const *const c_char, usize), Fail> {
        let list: Vec<*const c_char> = items.iter().map(|i| self.keep(i)).collect::<Result<_, _>>()?;
        let pointer = if list.is_empty() { std::ptr::null() } else { list.as_ptr() };
        self.lists.push(list);
        Ok((pointer, items.len()))
    }
}

/// What a remote call answered: it owns every text and array it hands out, until
/// [`crom_remote_free`].
pub struct crom_remote_t {
    kept: Kept,
    ports: Vec<crom_remote_port_t>,
    components: Vec<crom_remote_component_t>,
    changes: Vec<crom_remote_change_t>,
}

impl crom_remote_t {
    fn new() -> Box<Self> {
        Box::new(Self { kept: Kept::default(), ports: Vec::new(), components: Vec::new(), changes: Vec::new() })
    }

    fn of_ports(list: &[crom::remote::ComponentPorts]) -> Result<Box<Self>, Fail> {
        let mut answer = Self::new();
        // Every port first, so that the array the components point into never moves.
        answer.ports.reserve_exact(list.iter().map(|c| c.ports.len()).sum());
        for c in list {
            for p in &c.ports {
                let port = crom_remote_port_t {
                    size: std::mem::size_of::<crom_remote_port_t>(),
                    kind: answer.kept.keep(p.kind.name())?,
                    declared: answer.kept.keep(&p.declared)?,
                    current: answer.kept.keep(&p.current)?,
                    ros_type: answer.kept.keep(&p.ros_type)?,
                };
                answer.ports.push(port);
            }
        }
        let mut first = 0;
        for c in list {
            let component = crom_remote_component_t {
                size: std::mem::size_of::<crom_remote_component_t>(),
                node: answer.kept.keep(&c.node)?,
                pid: c.pid,
                machine: answer.kept.keep(&c.machine)?,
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
                size: std::mem::size_of::<crom_remote_change_t>(),
                kind: answer.kept.keep(d.kind.name())?,
                port: answer.kept.keep(&d.port)?,
                before: answer.kept.keep(&d.before)?,
                now: answer.kept.keep(&d.now)?,
            };
            answer.changes.push(change);
        }
        Ok(answer)
    }
}

// Hands an answer and its array over; nothing is written unless everything can be.
fn give_answer<T>(
    answer: Box<crom_remote_t>,
    items: impl Fn(&crom_remote_t) -> &[T],
    mut out: Out<'_, *mut crom_remote_t>,
    mut array: Out<'_, *const T>,
    mut count: Out<'_, usize>,
) {
    let (pointer, len) = {
        let list = items(&answer);
        (if list.is_empty() { std::ptr::null() } else { list.as_ptr() }, list.len())
    };
    out.put(Box::into_raw(answer));
    array.put(pointer);
    count.put(len);
}

// A wait from the caller: negative is a mistake, not "no wait".

/// The components of the domain (of `ROS_DOMAIN_ID` and `CROM_SHM_DIR`) that can be
/// rewired, on every machine if this one has a daemon, and their ports.
#[no_mangle]
pub unsafe extern "C" fn crom_remote_ports(
    answer: *mut *mut crom_remote_t,
    components: *mut *const crom_remote_component_t,
    count: *mut usize,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: three writable outputs.
        let (answer, components, count) =
            unsafe { (out(answer, "answer")?, out(components, "components")?, out(count, "count")?) };
        let domain = crom::Domain::from_env().map_err(crom::Error::from)?;
        let built = crom_remote_t::of_ports(&crom::remote::ports(&domain))?;
        give_answer(built, |a| &a.components, answer, components, count);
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
        // SAFETY: the header's contract: three writable outputs, NUL-terminated texts, and
        // `rule_count` rules of two NUL-terminated texts each.
        let (answer, changes, count, node, pairs) = unsafe {
            let (answer, changes, count) = (out(answer, "answer")?, out(changes, "changes")?, out(count, "count")?);
            let node = text(node, "node")?;
            let pairs: Result<Vec<(&str, &str)>, Fail> = array(rules, rule_count, "rules")?
                .iter()
                .map(|rule| Ok((text(rule.port, "the port of a rule")?, text(rule.topic, "the topic of a rule")?)))
                .collect();
            (answer, changes, count, node, pairs?)
        };
        let ready = timeout(when_ready_ns, "when_ready")?;
        let limit = timeout(timeout_ns, "timeout")?;
        let domain = crom::Domain::from_env().map_err(crom::Error::from)?;
        let done = crom::remote::remap(&domain, node, &pairs, (!ready.is_zero()).then_some(ready), limit)?;
        let built = crom_remote_t::of_changes(&done)?;
        give_answer(built, |a| &a.changes, answer, changes, count);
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
        // SAFETY: the header's contract: three writable outputs and a NUL-terminated text.
        let (answer, changes, count, node) =
            unsafe { (out(answer, "answer")?, out(changes, "changes")?, out(count, "count")?, text(node, "node")?) };
        let limit = timeout(timeout_ns, "timeout")?;
        let domain = crom::Domain::from_env().map_err(crom::Error::from)?;
        let done = crom::remote::reset(&domain, node, limit)?;
        let built = crom_remote_t::of_changes(&done)?;
        give_answer(built, |a| &a.changes, answer, changes, count);
        Ok(())
    })
}

/// What [`crom_remote_remap`] would do with these rules, without doing it (D-149, 1.5): the
/// same checks, where the component runs; `changes` say what would change.
#[no_mangle]
pub unsafe extern "C" fn crom_remote_check(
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
        // SAFETY: the header's contract: three writable outputs, NUL-terminated texts, and
        // `rule_count` rules of two NUL-terminated texts each.
        let (answer, changes, count, node, pairs) = unsafe {
            let (answer, changes, count) = (out(answer, "answer")?, out(changes, "changes")?, out(count, "count")?);
            let node = text(node, "node")?;
            let pairs: Result<Vec<(&str, &str)>, Fail> = array(rules, rule_count, "rules")?
                .iter()
                .map(|rule| Ok((text(rule.port, "the port of a rule")?, text(rule.topic, "the topic of a rule")?)))
                .collect();
            (answer, changes, count, node, pairs?)
        };
        let ready = timeout(when_ready_ns, "when_ready")?;
        let limit = timeout(timeout_ns, "timeout")?;
        let domain = crom::Domain::from_env().map_err(crom::Error::from)?;
        let would = crom::remote::check(&domain, node, &pairs, (!ready.is_zero()).then_some(ready), limit)?;
        let built = crom_remote_t::of_changes(&would)?;
        give_answer(built, |a| &a.changes, answer, changes, count);
        Ok(())
    })
}

/// Frees an answer of [`crom_remote_ports`], [`crom_remote_remap`], [`crom_remote_check`]
/// or [`crom_remote_reset`], and everything it handed out.
#[no_mangle]
pub unsafe extern "C" fn crom_remote_free(answer: *mut crom_remote_t) {
    if !answer.is_null() {
        // SAFETY: a non-null answer came from Box::into_raw in this library and is freed once.
        drop(unsafe { Box::from_raw(answer) });
    }
}

/// Pins the clock of the domain of the environment while its daemon lives (D-125): `system`,
/// `sim`, `gazebo` or `gazebo <world>`; null takes the pin away.
#[no_mangle]
pub unsafe extern "C" fn crom_clock_pin(pin: *const c_char) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: null or a NUL-terminated text.
        let pin = unsafe { maybe_text(pin, "pin")? };
        let pin = pin.map(crom::clock::Pin::parse).transpose()?;
        let domain = crom::Domain::from_env().map_err(crom::Error::from)?;
        pin.as_ref().map_or_else(|| crom::clock::unpin(&domain), |pin| crom::clock::pin(&domain, pin))?;
        Ok(())
    })
}

/// The pin of the clock of the domain of the environment, or null if there is none.
#[no_mangle]
pub unsafe extern "C" fn crom_clock_pinned(pin: *mut *mut c_char) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a writable `pin`.
        let mut pin = unsafe { out(pin, "pin")? };
        pin.put(std::ptr::null_mut());
        let domain = crom::Domain::from_env().map_err(crom::Error::from)?;
        if let Some(pinned) = crom::clock::pinned(&domain) {
            let c = CString::new(pinned.to_string()).map_err(|_| Fail(CROM_ERR_IO, "a pin with a NUL in it".into()))?;
            pin.put(c.into_raw());
        }
        Ok(())
    })
}

/// Starts the time of the domain of the environment again, as the system's: the epochs of
/// its clock before and after.
#[no_mangle]
pub unsafe extern "C" fn crom_clock_restart(before: *mut u32, after: *mut u32) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: two writable outputs.
        let (mut before, mut after) = unsafe { (out(before, "before")?, out(after, "after")?) };
        let domain = crom::Domain::from_env().map_err(crom::Error::from)?;
        let done = crom::clock::restart(&domain)?;
        before.put(done.before);
        after.put(done.after);
        Ok(())
    })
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
        // SAFETY: the header's contract: a handle made by this library, NUL-terminated texts,
        // readable options if not null and a writable `input`.
        let (mut input, component, topic, ros_type, opts) = unsafe {
            (
                out(input, "input")?,
                shared(component, "component")?,
                text(topic, "topic")?,
                text(ros_type, "type")?,
                options(opts)?,
            )
        };
        let inner = component.locked().connect_in_bytes(topic, ros_type, opts)?;
        let topic = Mutex::new((inner.generation(), c_topic(inner.topic())));
        input.put(Box::into_raw(Box::new(crom_in_t { inner, topic })));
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
        // SAFETY: the header's contract: a handle made by this library, NUL-terminated texts,
        // readable options if not null and a writable `output`.
        let (mut output, component, topic, ros_type, opts) = unsafe {
            (
                out(output, "output")?,
                shared(component, "component")?,
                text(topic, "topic")?,
                text(ros_type, "type")?,
                options(opts)?,
            )
        };
        let inner = component.locked().connect_out_bytes(topic, ros_type, opts)?;
        let topic = c_topic(inner.topic());
        output.put(Box::into_raw(Box::new(crom_out_t { inner, topic })));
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
    unsafe { input.as_ref() }.map_or(EMPTY.as_ptr().cast(), crom_in_t::topic_now)
}

impl crom_in_t {
    // Its topic as C text, made again if the input moved since (its remap, one from outside).
    fn topic_now(&self) -> *const c_char {
        let mut topic = self.topic.lock().unwrap_or_else(PoisonError::into_inner);
        if topic.0 != self.inner.generation() {
            *topic = (self.inner.generation(), c_topic(self.inner.topic()));
        }
        // Freed only when it is made again, by a later call on the input.
        topic.1.as_ptr()
    }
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
        // SAFETY: the header's contract: a handle made by this library and a writable output.
        let (mut updated, input) = unsafe { (out(updated, "updated")?, handle(input, "input")?) };
        updated.put(input.inner.updated()?);
        Ok(())
    })
}

/// Blocks until a newer sample is available.
#[no_mangle]
pub unsafe extern "C" fn crom_in_wait(input: *mut crom_in_t, timeout_ns: i64, updated: *mut bool) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable output.
        let (mut updated, input) = unsafe { (out(updated, "updated")?, handle(input, "input")?) };
        updated.put(input.inner.wait(timeout(timeout_ns, "timeout")?)?);
        Ok(())
    })
}

// Where a call lends bytes: their address, their length, and whether there are any.
struct Lent<'a> {
    data: Out<'a, *const u8>,
    len: Out<'a, usize>,
    available: Out<'a, bool>,
}

impl Lent<'_> {
    fn put(mut self, bytes: Option<&[u8]>) {
        self.data.put(bytes.map_or(std::ptr::null(), <[u8]>::as_ptr));
        self.len.put(bytes.map_or(0, <[u8]>::len));
        self.available.put(bytes.is_some());
    }
}

// The three outputs of a loan, checked in this order.
unsafe fn lent<'a>(data: *mut *const u8, len: *mut usize, available: *mut bool) -> Result<Lent<'a>, Fail> {
    // SAFETY: forwarded from the caller.
    unsafe { Ok(Lent { data: out(data, "data")?, len: out(len, "len")?, available: out(available, "available")? }) }
}

// A sample handed out; its info only if there is one.
fn give_sample(
    found: Option<(&[u8], SampleInfo)>,
    generation: u64,
    lent: Lent<'_>,
    mut sample_info: sized::Out<'_, crom_sample_info_t>,
) -> Result<(), Fail> {
    if let Some((_, i)) = &found {
        sample_info.put(&info(*i, generation)).map_err(|e| argument(&format!("info: {e}")))?;
    }
    lent.put(found.map(|(bytes, _)| bytes));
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
        // SAFETY: the header's contract: a handle made by this library and four writable outputs.
        let (data, len, sample_info, available, input) = unsafe {
            (
                out(data, "data")?,
                out(len, "len")?,
                sized::Out::new(sample_info).ok_or_else(|| argument("info is null"))?,
                out(available, "available")?,
                handle(input, "input")?,
            )
        };
        let generation = input.inner.generation();
        give_sample(input.inner.take()?, generation, Lent { data, len, available }, sample_info)?;
        Ok(())
    })
}

/// How old the sample handed out last is, by the clock of the domain.
#[no_mangle]
pub unsafe extern "C" fn crom_in_age(input: *const crom_in_t, age_ns: *mut i64, available: *mut bool) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and two writable outputs.
        let (mut age_ns, mut available, input) =
            unsafe { (out(age_ns, "age_ns")?, out(available, "available")?, shared(input, "input")?) };
        let age = input.inner.age();
        age_ns.put(age.map_or(0, |a| crom::Duration::from(a).nanoseconds()));
        available.put(age.is_some());
        Ok(())
    })
}

/// Whether the sample handed out last is at most `max_age_ns` old.
#[no_mangle]
pub unsafe extern "C" fn crom_in_fresh(input: *const crom_in_t, max_age_ns: i64, fresh: *mut bool) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable output.
        let (mut fresh, input) = unsafe { (out(fresh, "fresh")?, shared(input, "input")?) };
        fresh.put(input.inner.fresh(timeout(max_age_ns, "max_age")?));
        Ok(())
    })
}

/// Whether the value handed out last is past what its writer said it is good for (Aud-8).
#[no_mangle]
pub unsafe extern "C" fn crom_in_expired(input: *const crom_in_t, expired: *mut bool) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable output.
        let (mut expired, input) = unsafe { (out(expired, "expired")?, shared(input, "input")?) };
        expired.put(input.inner.expired());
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
        // SAFETY: the header's contract: a handle made by this library and four writable outputs.
        let (data, len, sample_info, available, input) = unsafe {
            (
                out(data, "data")?,
                out(len, "len")?,
                sized::Out::new(sample_info).ok_or_else(|| argument("info is null"))?,
                out(available, "available")?,
                handle(input, "input")?,
            )
        };
        let generation = input.inner.generation();
        give_sample(input.inner.latest()?, generation, Lent { data, len, available }, sample_info)?;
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
        // SAFETY: the header's contract: a handle made by this library and a writable `count` if not null.
        let (input, count) = unsafe { (handle(input, "input")?, Out::new(count)) };
        let generation = input.inner.generation();
        let n = input.inner.drain(|bytes, i| {
            let i = info(i, generation);
            // SAFETY: the callback gets a valid buffer and info for the duration of the call.
            unsafe { receive(bytes.as_ptr(), bytes.len(), &i, user) };
        })?;
        if let Some(mut count) = count {
            count.put(n);
        }
        Ok(())
    })
}

/// Decides whether one sample of `crom_in_drain_each` is accepted (D-166).
pub type crom_decode_fn = Option<
    unsafe extern "C" fn(
        data: *const u8,
        len: usize,
        info: *const crom_sample_info_t,
        user: *mut c_void,
    ) -> crom_status_t,
>;

/// The new sample of every writer, each accepted only if `decode` returns `CROM_OK` (ABI 1.14).
#[no_mangle]
pub unsafe extern "C" fn crom_in_drain_each(
    input: *mut crom_in_t,
    decode: crom_decode_fn,
    user: *mut c_void,
    count: *mut usize,
) -> crom_status_t {
    guard(|| {
        let decode = decode.ok_or_else(|| argument("decode is null"))?;
        // SAFETY: the header's contract: a handle made by this library and a writable `count` if not null.
        let (input, count) = unsafe { (handle(input, "input")?, Out::new(count)) };
        let generation = input.inner.generation();
        let mut n = 0;
        // The core names the topic of a refusal, and only then (nothing allocated per call).
        let drained = input.inner.drain_decoding(|bytes, i| {
            let i = info(i, generation);
            // SAFETY: the callback gets a valid buffer and info for the duration of the call.
            match unsafe { decode(bytes.as_ptr(), bytes.len(), &i, user) } {
                CROM_OK => {
                    n += 1;
                    Ok(())
                }
                _ => Err(crom::MessageError("refused by its decoder".into())),
            }
        });
        // What the decoder refused, it knows: counted, not a failure of the call.
        match drained {
            Ok(_) | Err(Error::Message { .. }) => {}
            Err(e) => return Err(e.into()),
        }
        if let Some(mut count) = count {
            count.put(n);
        }
        Ok(())
    })
}

/// Ends the sample `crom_in_take` or `crom_in_latest` handed out, refusing it if `refuse`, and
/// gives what the input holds then (ABI 1.14, D-166).
#[no_mangle]
pub unsafe extern "C" fn crom_in_settle(
    input: *mut crom_in_t,
    refuse: bool,
    sample_info: *mut crom_sample_info_t,
    available: *mut bool,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and two writable outputs.
        let (mut sample_info, mut available, input) = unsafe {
            (
                sized::Out::new(sample_info).ok_or_else(|| argument("info is null"))?,
                out(available, "available")?,
                handle(input, "input")?,
            )
        };
        if refuse {
            input.inner.reject()?;
        }
        let held = input.inner.info();
        let given = held.unwrap_or(SampleInfo { seq: 0, stamp: crom::Time::from_nanoseconds(0), writer: 0, lost: 0 });
        sample_info.put(&info(given, input.inner.generation())).map_err(|e| argument(&format!("info: {e}")))?;
        available.put(held.is_some());
        Ok(())
    })
}

/// How long something lasts, from seconds: the one conversion of every language (ABI 1.14, D-166).
#[no_mangle]
pub unsafe extern "C" fn crom_duration_ns(seconds: f64, what: *const c_char, ns: *mut i64) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a NUL-terminated text and a writable output.
        let (mut ns, what) = unsafe { (out(ns, "ns")?, text(what, "what")?) };
        let lasting = crom::lasting(seconds, what)?;
        ns.put(i64::try_from(lasting.as_nanos()).unwrap_or(i64::MAX));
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
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated text
        // and a writable `switched` if not null.
        let (input, topic, switched) = unsafe { (handle(input, "input")?, text(topic, "topic")?, Out::new(switched)) };
        let done = if wait_ns == CROM_REMAP_AT_ONCE {
            input.inner.remap(topic)?;
            true
        } else {
            input.inner.remap_when_ready(topic, timeout(wait_ns, "wait")?)?
        };
        if let Some(mut switched) = switched {
            switched.put(done);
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

/// How many messages of its topic the input refused: a check that did not match, a damaged
/// header, or a decoder that could not read them (D-166). 0 for a null handle.
#[no_mangle]
pub unsafe extern "C" fn crom_in_refused(input: *const crom_in_t) -> u64 {
    // SAFETY: a non-null handle was created by this library.
    catch_unwind(AssertUnwindSafe(|| unsafe { input.as_ref() }.map_or(0, |i| i.inner.refused()))).unwrap_or(0)
}

/// The freshness contract of the input (crom_in_set_max_age), in nanoseconds: -1 for none,
/// and for a null handle (D-166: the bindings keep no copy of it).
#[no_mangle]
pub unsafe extern "C" fn crom_in_max_age(input: *const crom_in_t) -> i64 {
    // SAFETY: a non-null handle was created by this library.
    let max_age = catch_unwind(AssertUnwindSafe(|| unsafe { input.as_ref() }.and_then(|i| i.inner.max_age())));
    max_age.ok().flatten().map_or(-1, |d| i64::try_from(d.as_nanos()).unwrap_or(i64::MAX))
}

/// How many values the input accepted stamped ahead of the clock of the domain (D-166): kept,
/// never fresh. 0 for a null handle.
#[no_mangle]
pub unsafe extern "C" fn crom_in_invalid_times(input: *const crom_in_t) -> u64 {
    // SAFETY: a non-null handle was created by this library.
    catch_unwind(AssertUnwindSafe(|| unsafe { input.as_ref() }.map_or(0, |i| i.inner.invalid_times()))).unwrap_or(0)
}

/// How many messages of its topic the input lost: overwritten in their writer's history before
/// they were read (D-171). 0 for a null handle.
#[no_mangle]
pub unsafe extern "C" fn crom_in_lost(input: *const crom_in_t) -> u64 {
    // SAFETY: a non-null handle was created by this library.
    catch_unwind(AssertUnwindSafe(|| unsafe { input.as_ref() }.map_or(0, |i| i.inner.lost()))).unwrap_or(0)
}

/// How many of its real-time reads were overtaken by a writer without help at every try
/// (D-177). 0 for a null handle.
#[no_mangle]
pub unsafe extern "C" fn crom_in_busy(input: *const crom_in_t) -> u64 {
    // SAFETY: a non-null handle was created by this library.
    catch_unwind(AssertUnwindSafe(|| unsafe { input.as_ref() }.map_or(0, |i| i.inner.busy()))).unwrap_or(0)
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

// Writes an output the caller may leave out.
fn put_maybe<T: Copy>(out: Option<Out<'_, T>>, value: T) {
    if let Some(mut out) = out {
        out.put(value);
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
        // SAFETY: the header's contract: a handle made by this library, `len` readable bytes
        // and a writable `seq` if not null.
        let (output, data, seq) = unsafe { (handle(output, "output")?, bytes(data, len, "data")?, Out::new(seq)) };
        put_maybe(seq, output.inner.set(data)?);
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
        // SAFETY: the header's contract: a handle made by this library and a writable `seq` if not null.
        let (output, seq) = unsafe { (handle(output, "output")?, Out::new(seq)) };
        let value = output.inner.set_with(|buffer| {
            // SAFETY: the callback gets a writable buffer of the stated size for the duration of the call.
            let written = unsafe { fill(buffer.as_mut_ptr(), buffer.len(), user) };
            usize::try_from(written).map_err(|_| MessageError("the fill callback reported a failure".into()))
        })?;
        put_maybe(seq, value);
        Ok(())
    })
}

/// Publishes a copy of `data`, which a publisher outside CROM (`gid`, 16 bytes) sent at
/// `sent_ns` by the clock of its machine: the stamps of its headers are moved to the clock of
/// the domain when that clock is off (ABI 1.15, D-197). What was learnt of the clocks outside
/// goes to `said` (may be null), a line each, cut to `said_size` with its NUL.
#[no_mangle]
pub unsafe extern "C" fn crom_out_set_outside(
    output: *mut crom_out_t,
    data: *const u8,
    len: usize,
    gid: *const u8,
    sent_ns: i64,
    seq: *mut u64,
    said: *mut c_char,
    said_size: usize,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, `len` readable bytes,
        // 16 readable bytes of `gid`, a writable `seq` if not null and `said_size` writable bytes
        // of `said` if not null.
        let (output, data, gid, seq) =
            unsafe { (handle(output, "output")?, bytes(data, len, "data")?, bytes(gid, 16, "gid")?, Out::new(seq)) };
        let gid: [u8; 16] = gid.try_into().map_err(|_| argument("gid is not 16 bytes"))?;
        let (value, changes) = output.inner.set_from_outside(data, gid, sent_ns)?;
        put_maybe(seq, value);
        if !said.is_null() && said_size > 0 {
            let text: String = changes.iter().map(|c| c.text() + "\n").collect();
            let n = text.len().min(said_size - 1);
            // SAFETY: `said` has `said_size` writable bytes (the contract), and `n < said_size`.
            unsafe {
                std::ptr::copy_nonoverlapping(text.as_ptr(), said.cast::<u8>(), n);
                *said.add(n) = 0;
            }
        }
        Ok(())
    })
}

/// Moves the output to another topic name.
#[no_mangle]
pub unsafe extern "C" fn crom_out_remap(output: *mut crom_out_t, topic: *const c_char) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a NUL-terminated text.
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
    /// Its size in bytes, as whoever made it knows it (Aud-23): `CROM_SCHEDULE_INIT`,
    /// `crom_schedule_hz` and `crom_schedule_every` expect it set.
    pub size: usize,
    /// Time between two cycles, in nanoseconds: more than zero, at most a day.
    pub period_ns: i64,
    /// How long a cycle may take from its scheduled start; zero for the period.
    pub deadline_ns: i64,
    /// Stop after this many cycles; zero for no limit.
    pub max_cycles: u64,
    /// Whether SIGINT and SIGTERM end the cycles in order.
    pub handle_signals: u8,
    /// Whether the cycles are tied to processor `cpu`, with or without real time.
    pub pin_cpu: u8,
    /// One of the `CROM_REALTIME_` values.
    pub realtime: i32,
    /// The processor the cycles are tied to, if `pin_cpu`.
    pub cpu: u32,
    /// The state the component starts in: a `CROM_STATE_` value, or zero for active.
    pub start_state: i32,
    /// Whether the caller is told of every transition (`CROM_TICK_TRANSITION`).
    pub managed: u8,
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
    /// How long the step takes at most, in nanoseconds (D-99); zero: not said.
    pub budget_ns: i64,
    /// How long a step may go on before it is said stuck, in nanoseconds (D-104); zero: ten
    /// times the deadline, at least a second.
    pub stuck_after_ns: i64,
    /// What a stuck step does: `CROM_STUCK_WARN` (zero) or `CROM_STUCK_EXIT`.
    pub on_stuck: i32,
    /// What to do when the daemon of the domain is gone for `daemon_lost_after_ns`, once it
    /// was seen (Aud-9): a `CROM_MISS_` value; warn (zero) says it once.
    pub on_daemon_lost: i32,
    /// See `on_daemon_lost`, in nanoseconds; zero: 3 s. At least 500 ms.
    pub daemon_lost_after_ns: i64,
    /// What to do when a real-time step allocates (ABI 1.1, Aud-4): a `CROM_MISS_` value;
    /// zero: count it and say it.
    pub on_alloc: i32,
    /// Whether it offers the services of a ROS 2 managed node (ABI 1.8, D-157): a
    /// `CROM_LIFECYCLE_SERVICES_` value; zero: by the rule.
    pub lifecycle_services: i32,
    /// When it runs besides its clock, and where (ABI 1.10, D-161): `CROM_RUN_` flags. Zero:
    /// by its clock, in a thread of its own.
    pub run_flags: u32,
    /// With `CROM_RUN_ON_NEW_DATA`, `CROM_RUN_ON_REQUEST` or shared triggers, the least time
    /// between two runs for them, in nanoseconds (ABI 1.10); zero: none said.
    pub at_most_ns: i64,
    /// The real-time priority of its thread, from 1 to 90, with real time (1.14, D-179);
    /// zero: the one its deadline gives.
    pub priority: i32,
    /// Where its cycles fall in their period, after the origin of the run, in nanoseconds,
    /// less than the period (1.14, D-179); zero: on it.
    pub offset_ns: i64,
}

/// It also runs as soon as one of its own inputs has new data (D-161).
pub const CROM_RUN_ON_NEW_DATA: u32 = 1;
/// It also runs as soon as a server among its own ports is asked (D-161).
pub const CROM_RUN_ON_REQUEST: u32 = 2;
/// It has no clock: it runs only for data, requests or shared triggers (D-161).
pub const CROM_RUN_WITHOUT_CLOCK: u32 = 4;
/// It runs in the thread that calls the run, which makes the transitions between its
/// steps (D-161).
pub const CROM_RUN_IN_CALLING_THREAD: u32 = 8;
const CROM_RUN_ALL: u32 =
    CROM_RUN_ON_NEW_DATA | CROM_RUN_ON_REQUEST | CROM_RUN_WITHOUT_CLOCK | CROM_RUN_IN_CALLING_THREAD;

/// The services of a managed node by the rule: when managed or not starting active (D-157).
pub const CROM_LIFECYCLE_SERVICES_BY_RULE: i32 = 0;
/// The services of a managed node, always.
pub const CROM_LIFECYCLE_SERVICES_OFFERED: i32 = 1;
/// No services of a managed node: `crom lifecycle` still drives it.
pub const CROM_LIFECYCLE_SERVICES_NOT_OFFERED: i32 = 2;
/// (1.13, D-163) Offered unless it starts active, whatever `managed` says: a component
/// written as a class, managed because it may have code for its transitions.
pub const CROM_LIFECYCLE_SERVICES_BY_START: i32 = 3;

/// A stuck step is said, once (D-104).
pub const CROM_STUCK_WARN: i32 = 0;
/// A stuck step ends the process (`crom::STUCK_EXIT`).
pub const CROM_STUCK_EXIT: i32 = 1;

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
/// SIGINT, SIGTERM or `crom_shutdown`.
pub const CROM_STOP_SHUTDOWN: i32 = 1;
/// The cycles of the schedule were done.
pub const CROM_STOP_MAX_CYCLES: i32 = 2;
/// The deadline kept being missed, and the schedule said to stop.
pub const CROM_STOP_DEADLINE_MISSED: i32 = 4;
/// An input kept being stale, and the schedule said to stop.
pub const CROM_STOP_STALE: i32 = 5;
/// Another activity of the same run ended, and the run ended with it.
pub const CROM_STOP_TOGETHER: i32 = 6;
/// The daemon of the domain was gone, and the schedule said to stop.
pub const CROM_STOP_DAEMON_LOST: i32 = 7;
/// A real-time step allocated, and the schedule said to stop (ABI 1.1).
pub const CROM_STOP_ALLOCATED: i32 = 8;

/// What `crom_cycle_begin` found.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct crom_tick_t {
    /// Its size in bytes (Aud-23): what the library wrote of it, or, where the caller
    /// gives the memory, how much of it the caller knows (its `CROM_..._INIT` sets it).
    pub size: usize,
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
    /// 1 if the time of the domain started again since the step before (D-101), else 0.
    pub time_reset: i32,
    /// 1 if the system reached another mode since the step before (D-121), else 0.
    pub mode_changed: i32,
    /// In a step the core calls: cycles of its chain (or its own) that ended after their
    /// deadline since the run started (1.4). 0 in a cycle of the caller's.
    pub deadline_misses: u64,
    /// The same, for those that never started because the ones before took too long (1.4).
    pub skipped: u64,
}

/// What happened during the cycles so far.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct crom_run_report_t {
    /// Its size in bytes (Aud-23): what the library wrote of it, or, where the caller
    /// gives the memory, how much of it the caller knows (its `CROM_..._INIT` sets it).
    pub size: usize,
    /// Why they ended: one of the `CROM_STOP_` values.
    pub stop: i32,
    /// Cycles in which the step ran.
    pub steps: u64,
    /// Cycles in which the step did not run because a contract broke: an input's freshness,
    /// a mandatory input missing (D-182).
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
    /// Steps that took longer than the budget.
    pub budget_overruns: u64,
    /// Allocations inside real-time steps, when the process watches them (ABI 1.1).
    pub allocations: u64,
    /// What ran, NUL-terminated, cut at a character to fit (1.14, D-179): the activity,
    /// `/namespace/component:activity`; the schedule of a component, its one cycle, named as the component (`/talker`, 8.31); a chain,
    /// `/component:chain.name`.
    pub name: [c_char; CROM_RUN_REPORT_NAME_SIZE],
    /// Cycles in which the step did not run because they were given to the life cycle: a
    /// transition, a change of parameters or work in quiet under way (1.14, D-182).
    pub withheld: u64,
}

/// The room for the name of a run report, its NUL included (1.14, D-179).
pub const CROM_RUN_REPORT_NAME_SIZE: usize = 256;

impl Default for crom_run_report_t {
    fn default() -> Self {
        crom_run_report_t {
            size: 0,
            stop: 0,
            steps: 0,
            held: 0,
            deadline_misses: 0,
            skipped: 0,
            max_step_ns: 0,
            max_late_ns: 0,
            realtime_priority: 0,
            budget_overruns: 0,
            allocations: 0,
            name: [0; CROM_RUN_REPORT_NAME_SIZE],
            withheld: 0,
        }
    }
}

// `text` in a buffer of C, NUL-terminated, cut at a character to fit.
fn c_name<const N: usize>(text: &str) -> [c_char; N] {
    let mut out = [0 as c_char; N];
    let mut end = text.len().min(N.saturating_sub(1));
    while !text.is_char_boundary(end) {
        end -= 1;
    }
    for (to, from) in out.iter_mut().zip(&text.as_bytes()[..end]) {
        *to = *from as c_char;
    }
    out
}

/// The cycles of a component.
pub struct crom_cycle_t {
    inner: Cycle,
    tfs: TfList,
}

// The inputs of a cycle, as the caller gave them.
struct Inputs<'a>(&'a [*mut crom_in_t]);

// What a cycle takes a picture of: the inputs given, and the transforms of its component
// (borrowed: a cycle copies nothing to begin).
struct CyclePorts<'a>(Inputs<'a>, &'a TfList);

impl Ports for CyclePorts<'_> {
    fn each(&mut self, f: &mut dyn FnMut(&mut dyn Port)) {
        self.0.each(f);
        self.1.each(f);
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
    crom::Duration::from(d).nanoseconds()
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
        Stop::DaemonLost => CROM_STOP_DAEMON_LOST,
        Stop::Allocated => CROM_STOP_ALLOCATED,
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
    guard(|| {
        // Without a component: cycles that only keep time, for a sequence of components.
        // SAFETY: the header's contract: a handle made by this library if not null, a
        // readable schedule and a writable `cycle`.
        let (cycle, component, schedule) =
            unsafe { (out(cycle, "cycle")?, component.as_ref(), schedule_of(schedule)?) };
        cycle_create(component, None, schedule, cycle)
    })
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
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated
        // text, a readable schedule and a writable `cycle`.
        let (component, name, cycle, schedule) = unsafe {
            // NULL and NULL: the main cycles of the component of the process (D-124).
            let (component, name) = if component.is_null() {
                (process()?, maybe_text(name, "name")?)
            } else {
                (shared(component, "component")?, Some(text(name, "name")?))
            };
            (component, name, out(cycle, "cycle")?, schedule_of(schedule)?)
        };
        cycle_create(Some(component), name, schedule, cycle)
    })
}

/// The schedule a crom_schedule_t asks for, every field checked: what a cycle would run.
unsafe fn schedule_of(schedule: *const crom_schedule_t) -> Result<Schedule, Fail> {
    if schedule.is_null() {
        return Err(argument("schedule is null"));
    }
    // SAFETY: the header's contract: a struct of the size it starts with.
    let c = unsafe { sized::read(schedule) }.map_err(|e| argument(&format!("schedule: {e}")))?;
    let (start_state, managed, period_ns, deadline_ns, max_cycles) =
        (c.start_state, c.managed, c.period_ns, c.deadline_ns, c.max_cycles);
    let (signals, pin, realtime, cpu, on_miss, after, within) =
        (c.handle_signals, c.pin_cpu, c.realtime, c.cpu, c.on_miss, c.miss_after, c.miss_within);
    let (on_stale, stale_after, budget_ns, stuck_after_ns, on_stuck, on_daemon_lost, daemon_lost_after_ns) = (
        c.on_stale,
        c.stale_after,
        c.budget_ns,
        c.stuck_after_ns,
        c.on_stuck,
        c.on_daemon_lost,
        c.daemon_lost_after_ns,
    );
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
    // No period and no clock (D-163): the core's own look between wake-ups, not a copy of it.
    let clockless = period_ns == 0 && c.run_flags & CROM_RUN_WITHOUT_CLOCK != 0;
    let mut built = if clockless { Some(Schedule::on_triggers()) } else { period.map(Schedule::every) }
        .filter(|every| every.validate().is_ok())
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
    match budget_ns {
        0 => {}
        b if b > 0 => built = built.budget(Duration::from_nanos(b.unsigned_abs())),
        _ => return Err(argument("schedule: the budget is negative")),
    }
    let stuck = match on_stuck {
        CROM_STUCK_WARN => crom::Stuck::Warn,
        CROM_STUCK_EXIT => crom::Stuck::Exit,
        other => return Err(argument(&format!("schedule: {other} is not what a stuck step does"))),
    };
    match stuck_after_ns {
        0 if stuck == crom::Stuck::Warn => {}
        0 => return Err(argument("schedule: on_stuck exit needs stuck_after_ns")),
        a if a > 0 => built = built.on_stuck(Duration::from_nanos(a.unsigned_abs()), stuck),
        _ => return Err(argument("schedule: stuck_after_ns is negative")),
    }
    built = built.realtime(realtime).start_in(start).managed(managed == 1);
    if pin == 1 {
        built = built.cpu(usize::try_from(cpu).unwrap_or(usize::MAX));
    }
    // Zeroes are "nothing declared" (warn, once a cycle is missed); anything else is
    // checked as it is, never corrected.
    if on_miss != CROM_MISS_WARN || after != 0 || within != 0 {
        built = built.on_miss(miss_of(on_miss, "on_miss")?, after, within);
    }
    // Nothing declared: held cycles, and nothing more.
    if on_stale != CROM_MISS_WARN || stale_after != 0 {
        built = built.on_stale(miss_of(on_stale, "on_stale")?, stale_after);
    }
    // Zeroes: warn, after the default time.
    let lost_after = match daemon_lost_after_ns {
        0 => crom::DAEMON_LOST_AFTER,
        a if a > 0 => Duration::from_nanos(a.unsigned_abs()),
        _ => return Err(argument("schedule: daemon_lost_after_ns is negative")),
    };
    built = built.on_daemon_lost(miss_of(on_daemon_lost, "on_daemon_lost")?, lost_after);
    built = built.on_alloc(miss_of(c.on_alloc, "on_alloc")?);
    built = match c.lifecycle_services {
        CROM_LIFECYCLE_SERVICES_BY_RULE => built,
        CROM_LIFECYCLE_SERVICES_OFFERED => built.lifecycle_services(true),
        CROM_LIFECYCLE_SERVICES_NOT_OFFERED => built.lifecycle_services(false),
        CROM_LIFECYCLE_SERVICES_BY_START => built.lifecycle_services_by_start(),
        other => return Err(argument(&format!("schedule: {other} is not a choice of lifecycle services"))),
    };
    let flags = c.run_flags;
    if flags & !CROM_RUN_ALL != 0 {
        return Err(argument(&format!("schedule: {flags:#x} has flags that are no CROM_RUN_ value")));
    }
    let on = |flag: u32| flags & flag != 0;
    if on(CROM_RUN_ON_NEW_DATA) {
        built = built.on_new_data();
    }
    if on(CROM_RUN_ON_REQUEST) {
        built = built.on_request();
    }
    if on(CROM_RUN_WITHOUT_CLOCK) {
        built = built.without_clock();
    }
    if on(CROM_RUN_IN_CALLING_THREAD) {
        built = built.in_calling_thread();
    }
    match c.at_most_ns {
        0 => {}
        ns if ns < 0 => return Err(argument("schedule: at_most_ns cannot be negative")),
        ns => built = built.at_most_every(Duration::from_nanos(ns.unsigned_abs())),
    }
    // Zero: the one its deadline gives; anything else is the one used, checked as it is.
    if c.priority != 0 {
        built = built.priority(c.priority);
    }
    match c.offset_ns {
        0 => {}
        ns if ns < 0 => return Err(argument("schedule: offset_ns cannot be negative")),
        ns => built = built.offset(Duration::from_nanos(ns.unsigned_abs())),
    }
    built.validate()?;
    Ok(built)
}

fn cycle_create(
    component: Option<&crom_component_t>,
    name: Option<&str>,
    schedule: Schedule,
    mut cycle: Out<'_, *mut crom_cycle_t>,
) -> Result<(), Fail> {
    // Cycles driven by the program run by their clock: what else wakes a step is of an
    // activity, which the core runs (D-161); said, never ignored (D-173).
    if schedule.is_of_an_activity() {
        return Err(argument(
            "schedule: cycles driven by the program run by their clock; waking on data or requests and the \
             calling thread are of an activity (crom_activity_create, crom_component_schedule)",
        ));
    }
    let (inner, tfs) = match (component, name) {
        (Some(component), None) => (Cycle::for_component(&component.locked(), schedule)?, component.tfs_of("")),
        (Some(component), Some(name)) => {
            (Cycle::for_component_as(&component.locked(), name, schedule)?, component.tfs_of(name))
        }
        (None, _) => (Cycle::new(schedule)?, TfList::default()),
    };
    cycle.put(Box::into_raw(Box::new(crom_cycle_t { inner, tfs })));
    Ok(())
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

/// A cycle run by a thread of the core whose steps are made by the caller, outside the
/// threads of CROM (D-120): a program of Node.
pub struct crom_bridge_t {
    inner: crom::bridge::Bridge,
}

// The ports of a bridged cycle: its inputs and the transforms of its component, kept.
struct BridgePorts {
    inputs: Vec<*mut crom_in_t>,
    tfs: TfList,
}

// SAFETY: the inputs are used by the thread of the cycle in `begin` and `end`, and by the
// caller only between crom_bridge_next and crom_bridge_done, when that thread waits for its
// answer: never at the same time (the handshake orders them).
unsafe impl Send for BridgePorts {}

impl Ports for BridgePorts {
    fn each(&mut self, f: &mut dyn FnMut(&mut dyn Port)) {
        CyclePorts(Inputs(&self.inputs), &self.tfs).each(f);
    }
}

/// Runs `cycle` (and the `count` inputs it takes a picture of) in a thread of the core; the
/// steps are made by the caller: crom_bridge_next, then crom_bridge_done. The cycle is the
/// bridge's from now on: it is not used again, nor destroyed apart.
#[no_mangle]
pub unsafe extern "C" fn crom_bridge_start(
    cycle: *mut crom_cycle_t,
    inputs_list: *const *mut crom_in_t,
    count: usize,
    bridge: *mut *mut crom_bridge_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a cycle made by this library and given away, `count`
        // inputs in `inputs_list` that outlive the bridge, and a writable `bridge`.
        let (mut bridge, given) = unsafe { (out(bridge, "bridge")?, inputs(inputs_list, count)?) };
        bridge.put(std::ptr::null_mut());
        if cycle.is_null() {
            return Err(argument("cycle is null"));
        }
        let inputs = given.0.to_vec();
        // SAFETY: a non-null handle made by crom_cycle_create, given to the bridge for good.
        let owned = unsafe { Box::from_raw(cycle) };
        let crom_cycle_t { inner, tfs } = *owned;
        let inner = crom::bridge::Bridge::start(inner, BridgePorts { inputs, tfs })?;
        bridge.put(Box::into_raw(Box::new(crom_bridge_t { inner })));
        Ok(())
    })
}

/// The next turn, waiting at most `timeout_ns` (CROM_WAIT_FOREVER: no limit): a step
/// (CROM_TICK_STEP: make it, then crom_bridge_done), a transition (CROM_TICK_TRANSITION:
/// accept it or not with crom_bridge_done), the end (CROM_TICK_STOP, again and again), or
/// CROM_TICK_REST if none came in time. Never call it from the thread of a cycle of CROM.
#[no_mangle]
pub unsafe extern "C" fn crom_bridge_next(
    bridge: *const crom_bridge_t,
    timeout_ns: i64,
    tick: *mut crom_tick_t,
    error: *mut *mut c_char,
) -> crom_status_t {
    let mut told = None;
    let status = guard(|| {
        // SAFETY: the header's contract: a handle made by this library, a writable `tick` and
        // a writable `error` if not null.
        let (mut tick, bridge) = unsafe {
            told = Out::new(error);
            (sized::Out::new(tick).ok_or_else(|| argument("tick is null"))?, shared(bridge, "bridge")?)
        };
        let limit = if timeout_ns == CROM_WAIT_FOREVER { None } else { Some(timeout(timeout_ns, "timeout")?) };
        let found = match bridge.inner.next(limit) {
            None => Begin::Rest,
            Some(crom::bridge::Turn::Step(t)) => Begin::Step(t),
            Some(crom::bridge::Turn::Transition(t)) => Begin::Transition(t),
            Some(crom::bridge::Turn::Stop(s)) => Begin::Stop(s),
            Some(crom::bridge::Turn::Failed(why)) => return Err(Fail(CROM_ERR_INTERNAL, why)),
        };
        tick.put(&tick_of(found)).map_err(|e| argument(&format!("tick: {e}")))?;
        Ok(())
    });
    tell(told, status)
}

/// A non-blocking socket that becomes readable each time a turn is handed over and when the
/// run is over (1.14): for code that must never wait inside a call, which reads it dry and
/// takes the turn with crom_bridge_next and a timeout of 0. Given once, to the caller, who
/// closes it after crom_bridge_destroy.
#[no_mangle]
pub unsafe extern "C" fn crom_bridge_watch(bridge: *const crom_bridge_t, fd: *mut i32) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `fd`.
        let (bridge, mut fd) = unsafe { (shared(bridge, "bridge")?, out(fd, "fd")?) };
        fd.put(std::os::fd::IntoRawFd::into_raw_fd(bridge.inner.watch()?));
        Ok(())
    })
}

/// Answers the turn taken last, never waiting: for a step, whether the run goes on (false:
/// it was the last one, it failed or asked to stop); for a transition, whether it is accepted.
#[no_mangle]
pub unsafe extern "C" fn crom_bridge_done(bridge: *const crom_bridge_t, ok: bool, transition: bool) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library.
        let bridge = unsafe { shared(bridge, "bridge")? };
        bridge.inner.done(if transition {
            crom::bridge::Reply::Transition(ok)
        } else {
            crom::bridge::Reply::Stepped(ok)
        });
        Ok(())
    })
}

/// Ends the run: crom_bridge_next then gives its end. Never waits.
#[no_mangle]
pub unsafe extern "C" fn crom_bridge_stop(bridge: *const crom_bridge_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library.
        unsafe { shared(bridge, "bridge")? }.inner.stop();
        Ok(())
    })
}

/// Names a stretch of the step in progress (between crom_bridge_next and crom_bridge_done)
/// in the trace of the bridged cycle, between two readings of `crom_monotonic_ns` (ABI 1.1):
/// recorded once the step is answered. Refused outside a step, with an empty name, or past
/// 64 stretches in one step.
#[no_mangle]
pub unsafe extern "C" fn crom_bridge_trace(
    bridge: *const crom_bridge_t,
    name: *const c_char,
    start_ns: u64,
    end_ns: u64,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a NUL-terminated text.
        let (bridge, name) = unsafe { (shared(bridge, "bridge")?, text(name, "name")?) };
        bridge.inner.trace_span(name, start_ns, end_ns)?;
        Ok(())
    })
}

/// Destroys the bridge and its cycle, once no crom_bridge_next is waiting on it; what the
/// cycles did in `report` if not null. NULL does nothing.
#[no_mangle]
pub unsafe extern "C" fn crom_bridge_destroy(bridge: *mut crom_bridge_t, report: *mut crom_run_report_t) {
    if !bridge.is_null() {
        // SAFETY: a non-null handle was made by this library and is destroyed once; a
        // non-null `report` is writable.
        let (owned, report) = unsafe { (Box::from_raw(bridge), sized::Out::new(report)) };
        let _ = catch_unwind(AssertUnwindSafe(move || {
            owned.inner.stop();
            // Its end comes at its next turn: a cycle at work, or one that waits to be.
            let deadline = std::time::Instant::now() + Duration::from_secs(5);
            while owned.inner.report().is_none() && std::time::Instant::now() < deadline {
                let _ = owned.inner.next(Some(Duration::from_millis(100)));
            }
            let done = owned.inner.report();
            drop(owned);
            if let (Some(mut out), Some(r)) = (report, done) {
                let _ = out.put(&crate::activities::report_c(&r));
            }
        }));
    }
}

// What a cycle began with, as C sees it.
fn tick_of(found: Begin) -> crom_tick_t {
    let quiet = |kind, stop| crom_tick_t { kind, stop, ..crom_tick_t::default() };
    match found {
        Begin::Step(t) => crom_tick_t {
            size: std::mem::size_of::<crom_tick_t>(),
            kind: CROM_TICK_STEP,
            stop: CROM_STOP_STEP,
            cycle: t.cycle,
            now_ns: t.now.nanoseconds(),
            late_ns: nanos(t.late),
            time_reset: i32::from(t.time_reset),
            mode_changed: i32::from(t.mode_changed),
            deadline_misses: t.deadline_misses,
            skipped: t.skipped,
        },
        Begin::Held(t) => crom_tick_t {
            kind: CROM_TICK_HELD,
            stop: CROM_STOP_STEP,
            cycle: t.cycle,
            now_ns: t.now.nanoseconds(),
            late_ns: nanos(t.late),
            deadline_misses: t.deadline_misses,
            skipped: t.skipped,
            ..crom_tick_t::default()
        },
        Begin::Stop(stop) => quiet(CROM_TICK_STOP, stop_code(stop)),
        Begin::Transition(t) => quiet(CROM_TICK_TRANSITION, t as i32),
        Begin::Rest => quiet(CROM_TICK_REST, CROM_STOP_STEP),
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
        // SAFETY: the header's contract: handles made by this library, `count` inputs in
        // `inputs_list` and a writable `tick`.
        let (mut tick, given, cycle) = unsafe {
            (
                sized::Out::new(tick).ok_or_else(|| argument("tick is null"))?,
                inputs(inputs_list, count)?,
                handle(cycle, "cycle")?,
            )
        };
        let crom_cycle_t { inner, tfs } = cycle;
        let mut ports = CyclePorts(given, tfs);
        tick.put(&tick_of(inner.begin(&mut ports)?)).map_err(|e| argument(&format!("tick: {e}")))?;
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
        let itself = if std::ptr::eq(cycle.cast_const(), whole) {
            Err(argument("a cycle cannot be a stage of itself"))
        } else {
            Ok(())
        };
        // `whole` is only read, and it is not `cycle` (checked first).
        // SAFETY: the header's contract: handles made by this library, `count` inputs in
        // `inputs_list` and a writable `tick`.
        let (mut tick, (), given, whole, cycle) = unsafe {
            (
                sized::Out::new(tick).ok_or_else(|| argument("tick is null"))?,
                itself?,
                inputs(inputs_list, count)?,
                shared(whole, "whole")?,
                handle(cycle, "cycle")?,
            )
        };
        let crom_cycle_t { inner, tfs } = cycle;
        let mut ports = CyclePorts(given, tfs);
        tick.put(&tick_of(inner.begin_within(&whole.inner, &mut ports)?))
            .map_err(|e| argument(&format!("tick: {e}")))?;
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
        // `stage` is only read, and it is not `cycle` (checked above).
        // SAFETY: the header's contract: handles made by this library.
        let (stage, cycle) = unsafe { (shared(stage, "stage")?, handle(cycle, "cycle")?) };
        cycle.inner.lead(&stage.inner);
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
        // SAFETY: the header's contract: handles made by this library and `count` inputs in `inputs_list`.
        let (given, cycle) = unsafe { (inputs(inputs_list, count)?, handle(cycle, "cycle")?) };
        // The transforms too: the view its step had closes (8.25, case 16).
        let crom_cycle_t { inner, tfs } = cycle;
        inner.end(&mut CyclePorts(given, tfs));
        Ok(())
    })
}

/// Accepts or refuses the transition the last `crom_cycle_begin` handed out.
#[no_mangle]
pub unsafe extern "C" fn crom_cycle_transition_done(cycle: *mut crom_cycle_t, accepted: bool) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library.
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
        // SAFETY: the header's contract: a handle made by this library and a writable `state`.
        let (mut state, cycle) = unsafe { (out(state, "state")?, handle(cycle, "cycle")?) };
        state.put(cycle.inner.state() as i32);
        Ok(())
    })
}

/// Makes the cycle in progress the last one.
#[no_mangle]
pub unsafe extern "C" fn crom_cycle_stop(cycle: *mut crom_cycle_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library.
        unsafe { handle(cycle, "cycle") }?.inner.stop();
        Ok(())
    })
}

/// What happened so far.
#[no_mangle]
pub unsafe extern "C" fn crom_cycle_report(cycle: *mut crom_cycle_t, report: *mut crom_run_report_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `report`.
        let (mut report, cycle) =
            unsafe { (sized::Out::new(report).ok_or_else(|| argument("report is null"))?, handle(cycle, "cycle")?) };
        report.put(&activities::report_c(&cycle.inner.report())).map_err(|e| argument(&format!("report: {e}")))?;
        Ok(())
    })
}

/// Takes SIGINT and SIGTERM for an orderly stop (D-129), with `argv` (`argc` texts, or
/// none: those of the process) as the command line of the components.
#[no_mangle]
pub unsafe extern "C" fn crom_init(argc: i32, argv: *const *const c_char) -> crom_status_t {
    guard(|| {
        let count = usize::try_from(argc).map_err(|_| argument("argc is negative"))?;
        if argv.is_null() || count == 0 {
            crom::init();
            return Ok(());
        }
        // SAFETY: the header's contract: `argc` NUL-terminated texts in `argv`.
        let arguments = unsafe {
            std::slice::from_raw_parts(argv, count)
                .iter()
                .map(|&pointer| text(pointer, "argv").map(str::to_string))
                .collect::<Result<Vec<_>, _>>()?
        };
        crom::init_with(arguments);
        Ok(())
    })
}

/// Whether to go on: no stop was asked. The first call takes the signals if crom_init did not.
#[no_mangle]
pub extern "C" fn crom_ok() -> bool {
    crom::ok()
}

/// Asks the program to stop, saying why (null: nothing said).
#[no_mangle]
pub unsafe extern "C" fn crom_shutdown(reason: *const c_char) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: null or a NUL-terminated text.
        let reason = unsafe { maybe_text(reason, "reason")? };
        crom::shutdown(reason.unwrap_or(""));
        Ok(())
    })
}

/// What stopped the program: `kind` CROM_WHY_NONE, CROM_WHY_SIGNAL (`signal` its number) or
/// CROM_WHY_REQUESTED; `text` says it (free it with crom_string_free).
#[no_mangle]
pub unsafe extern "C" fn crom_why(kind: *mut i32, signal: *mut i32, text_out: *mut *mut c_char) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: three writable outputs.
        let (mut kind, mut signal, mut text_out) =
            unsafe { (out(kind, "kind")?, out(signal, "signal")?, out(text_out, "text")?) };
        text_out.put(std::ptr::null_mut());
        let why = crom::why();
        let (k, n, said) = match &why {
            None => (CROM_WHY_NONE, 0, String::new()),
            Some(crom::Why::Signal(n)) => {
                (CROM_WHY_SIGNAL, *n, why.as_ref().map(ToString::to_string).unwrap_or_default())
            }
            Some(crom::Why::Requested(reason)) => (CROM_WHY_REQUESTED, 0, reason.clone()),
        };
        kind.put(k);
        signal.put(n);
        if why.is_some() {
            let c = CString::new(said).map_err(|_| Fail(CROM_ERR_ARGUMENT, "a reason with a NUL in it".into()))?;
            text_out.put(c.into_raw());
        }
        Ok(())
    })
}

/// No stop asked.
pub const CROM_WHY_NONE: i32 = 0;
/// A signal.
pub const CROM_WHY_SIGNAL: i32 = 1;
/// The program asked (crom_shutdown).
pub const CROM_WHY_REQUESTED: i32 = 2;

/// Forgets a stop and its cause: for tests, and a program that handled it and goes on.
#[no_mangle]
pub extern "C" fn crom_shutdown_clear() {
    crom::clear_shutdown();
}

/// An allocation was made in this thread (Aud-4): counted if a real-time step runs in it.
/// Called by the interposer of `malloc` (`libcrom_watch`); it neither allocates nor waits.
#[no_mangle]
pub extern "C" fn crom_alloc_note() {
    crom::rt::note_allocation();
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
        // SAFETY: the header's contract: a handle made by this library and a NUL-terminated text.
        let (name, cycle) = unsafe { (text(name, "name")?, handle(cycle, "cycle")) };
        if name.is_empty() {
            return Err(argument("the name of a span is empty"));
        }
        cycle?.inner.trace_span(name, start_ns, end_ns);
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
    // SAFETY: the caller passes a NUL-terminated string, as the header requires; the rest
    // is forwarded, with the length of the text.
    unsafe { crom_log_n(component, log_level, message, CStr::from_ptr(message).to_bytes().len()) }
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
        // SAFETY: the header's contract: `length` readable bytes, and a handle made by this
        // library or NULL.
        let (text, component) = unsafe {
            let named = if component.is_null() { None } else { Some(shared(component, "component")?) };
            (bytes(message.cast(), length, "message")?, named)
        };
        match component {
            Some(component) => component.with_logger(|logger| {
                logger.log_bytes(log_level, text);
            }),
            // The component of the process says it (D-124): made first if it was not.
            None => {
                process()?;
                crom::process::log_bytes(log_level, text);
            }
        }
        Ok(())
    })
}

/// Leaves out the messages of the component that are less serious than `log_level`.
#[no_mangle]
pub unsafe extern "C" fn crom_log_set_level(component: *mut crom_component_t, log_level: i32) -> crom_status_t {
    guard(|| {
        let log_level = level(log_level)?;
        if component.is_null() {
            process()?;
            crom::process::set_log_level(log_level);
            return Ok(());
        }
        // SAFETY: the header's contract: a handle made by this library.
        unsafe { shared(component, "component") }?.with_logger(|logger| logger.set_level(log_level));
        Ok(())
    })
}

/// The server of a service.
pub struct crom_server_t {
    pub(crate) inner: BytesServer,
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
        // SAFETY: the header's contract: a handle made by this library, NUL-terminated texts,
        // readable options if not null and a writable `server`.
        let (mut server, name, service_type, opts, component) = unsafe {
            (
                out(server, "server")?,
                text(name, "name")?,
                text(service_type, "service_type")?,
                options(opts)?,
                shared(component, "component")?,
            )
        };
        let inner = component.locked().serve_bytes(name, service_type, opts)?;
        server.put(Box::into_raw(Box::new(crom_server_t { inner })));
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
        // SAFETY: the header's contract: a handle made by this library and four writable outputs.
        let (data, len, mut ticket, available, server) = unsafe {
            (
                out(data, "data")?,
                out(len, "len")?,
                out(ticket, "ticket")?,
                out(available, "available")?,
                handle(server, "server")?,
            )
        };
        let taken = server.inner.take()?;
        if let Some((_, taken)) = &taken {
            let (client, seq) = taken.parts();
            ticket.put(crom_ticket_t { client, seq });
        }
        Lent { data, len, available }.put(taken.map(|(bytes, _)| bytes));
        Ok(())
    })
}

/// Blocks until a request is there to be taken, for at most `timeout_ns` (D-136, B-3).
#[no_mangle]
pub unsafe extern "C" fn crom_server_wait(
    server: *mut crom_server_t,
    timeout_ns: i64,
    pending: *mut bool,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable output.
        let (mut pending, server) = unsafe { (out(pending, "pending")?, handle(server, "server")?) };
        pending.put(server.inner.wait(timeout(timeout_ns, "timeout")?)?);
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
        // SAFETY: the header's contract: a handle made by this library, a readable ticket and
        // `len` readable bytes.
        let (ticket, data, server) =
            unsafe { (value(ticket, "ticket")?, bytes(data, len, "data")?, handle(server, "server")?) };
        server.inner.reply(Ticket::from_parts(ticket.client, ticket.seq), data)?;
        Ok(())
    })
}

/// The response being written by the code of crom_server_serve (1.13, D-163).
pub struct crom_reply_t {
    bytes: *mut Vec<u8>,
}

/// The code that answers one request in crom_server_serve: CROM_OK with the response set
/// (crom_reply_set), CROM_ERR_MESSAGE if it could not read the request, another status if it
/// failed. Called in the thread that called crom_server_serve.
pub type crom_answer_fn =
    unsafe extern "C" fn(user: *mut c_void, request: *const u8, len: usize, reply: *mut crom_reply_t) -> crom_status_t;

/// Answers every request waiting, oldest first, with what `answer` sets (1.13, D-163): a
/// request it could not read or on which it failed is not answered, the others are, and the
/// first of those is the status returned (its reason in `error`); an error of the library
/// ends it at once. `served` (may be NULL) gets how many were answered.
#[no_mangle]
pub unsafe extern "C" fn crom_server_serve(
    server: *mut crom_server_t,
    answer: Option<crom_answer_fn>,
    user: *mut c_void,
    served: *mut usize,
    error: *mut *mut c_char,
) -> crom_status_t {
    // SAFETY: the header's contract: a handle made by this library, `answer` the caller's code
    // (called here, with a request valid for the call and a reply alive for it), `served` and
    // `error` writable if not null.
    let (told, status) = unsafe {
        let told = Out::new(error);
        let status = guard(|| {
            let server = handle(server, "server")?;
            let answer = answer.ok_or_else(|| argument("answer is null"))?;
            let mut failed_with = CROM_OK;
            let done = server.inner.serve_with(|request, response| {
                let mut reply = crom_reply_t { bytes: response as *mut Vec<u8> };
                match answer(user, request.as_ptr(), request.len(), &mut reply) {
                    CROM_OK => crom::Answered::Replied,
                    status => {
                        if failed_with == CROM_OK {
                            failed_with = status;
                        }
                        let why = if status == CROM_ERR_MESSAGE {
                            "the request could not be read"
                        } else {
                            "its code failed"
                        };
                        crom::Answered::Failed(format!("{why} (status {status})"))
                    }
                }
            })?;
            put_maybe(Out::new(served), done.answered);
            match done.failed {
                Some(crom::Answered::Failed(why) | crom::Answered::Unreadable(why)) => Err(Fail(failed_with, why)),
                _ => Ok(()),
            }
        });
        (told, status)
    };
    tell(told, status)
}

/// Sets the response the code of crom_server_serve answers with (1.13): `len` bytes, a CDR
/// message of the response type.
#[no_mangle]
pub unsafe extern "C" fn crom_reply_set(reply: *mut crom_reply_t, data: *const u8, len: usize) -> crom_status_t {
    guard(|| {
        // SAFETY: a reply given to the code of crom_server_serve, alive while it runs (and the
        // vector it points to outlives that call), and `len` readable bytes.
        let (response, data) = unsafe {
            let reply = handle(reply, "reply")?;
            (reply.bytes.as_mut().ok_or_else(|| argument("reply is not alive"))?, bytes(data, len, "data")?)
        };
        response.clear();
        response.extend_from_slice(data);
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
        // SAFETY: the header's contract: a handle made by this library, NUL-terminated texts,
        // readable options if not null and a writable `client`.
        let (mut client, name, service_type, opts, component) = unsafe {
            (
                out(client, "client")?,
                text(name, "name")?,
                text(service_type, "service_type")?,
                options(opts)?,
                shared(component, "component")?,
            )
        };
        let inner = component.locked().client_bytes(name, service_type, opts)?;
        client.put(Box::into_raw(Box::new(crom_client_t { inner })));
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
        // SAFETY: the header's contract: a handle made by this library and a writable `ready`.
        let (mut ready, client) = unsafe { (out(ready, "ready")?, handle(client, "client")?) };
        ready.put(client.inner.server_ready());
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
        // SAFETY: the header's contract: a handle made by this library, `len` readable bytes
        // and a writable `seq` if not null.
        let (data, client, seq) = unsafe { (bytes(data, len, "data")?, handle(client, "client")?, Out::new(seq)) };
        put_maybe(seq, client.inner.call(data)?);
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
        // SAFETY: the header's contract: a handle made by this library and four writable outputs.
        let (data, len, mut seq, available, client) = unsafe {
            (
                out(data, "data")?,
                out(len, "len")?,
                out(seq, "seq")?,
                out(available, "available")?,
                handle(client, "client")?,
            )
        };
        let taken = client.inner.take()?;
        if let Some((number, _)) = &taken {
            seq.put(*number);
        }
        Lent { data, len, available }.put(taken.map(|(_, bytes)| bytes));
        Ok(())
    })
}

/// How long a call to a service waits when no time is given, in nanoseconds (D-136).
#[no_mangle]
pub extern "C" fn crom_service_timeout() -> i64 {
    crom::SERVICE_TIMEOUT.as_nanos() as i64
}

/// How long an ask of an action waits when no time is given, in nanoseconds (D-136).
#[no_mangle]
pub extern "C" fn crom_action_timeout() -> i64 {
    crom::ACTION_TIMEOUT.as_nanos() as i64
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
    error: *mut *mut c_char,
) -> crom_status_t {
    let mut told = None;
    let status = guard(|| {
        // SAFETY: the header's contract: a handle made by this library, `len` readable bytes,
        // two writable outputs and a writable `error` if not null.
        let (mut answer, mut answer_len, request, client) = unsafe {
            told = Out::new(error);
            (
                out(answer, "answer")?,
                out(answer_len, "answer_len")?,
                bytes(data, len, "data")?,
                handle(client, "client")?,
            )
        };
        let bytes = client.inner.ask_within(request, timeout(timeout_ns, "timeout")?)?;
        answer.put(bytes.as_ptr());
        answer_len.put(bytes.len());
        Ok(())
    });
    tell(told, status)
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
        // SAFETY: the header's contract: a handle made by this library, `len` readable bytes
        // and three writable outputs.
        let (answer, request, client) = unsafe {
            (
                Lent {
                    data: out(answer, "answer")?,
                    len: out(answer_len, "answer_len")?,
                    available: out(available, "available")?,
                },
                bytes(data, len, "data")?,
                handle(client, "client")?,
            )
        };
        answer.put(client.inner.call_wait(request, timeout(timeout_ns, "timeout")?)?);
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
        // SAFETY: the header's contract: a handle made by this library and three writable outputs.
        let (answer, client) = unsafe { (lent(data, len, available)?, handle(client, "client")?) };
        answer.put(client.inner.answer()?);
        Ok(())
    })
}

/// Whether the calling thread is running the step of a component right now.
#[no_mangle]
pub extern "C" fn crom_in_step() -> bool {
    crom::in_step()
}

/// How many requests the server lost: overwritten in their clients' histories before it took
/// them (D-171); each client is told. 0 for a null handle.
#[no_mangle]
pub unsafe extern "C" fn crom_server_lost(server: *const crom_server_t) -> u64 {
    // SAFETY: a non-null handle was created by this library.
    catch_unwind(AssertUnwindSafe(|| unsafe { server.as_ref() }.map_or(0, |s| s.inner.lost()))).unwrap_or(0)
}

/// How many of its calls the client was told were lost (D-171). 0 for a null handle.
#[no_mangle]
pub unsafe extern "C" fn crom_client_lost(client: *const crom_client_t) -> u64 {
    // SAFETY: a non-null handle was created by this library.
    catch_unwind(AssertUnwindSafe(|| unsafe { client.as_ref() }.map_or(0, |c| c.inner.lost()))).unwrap_or(0)
}

/// Blocks until an answer may have arrived.
#[no_mangle]
pub unsafe extern "C" fn crom_client_wait(
    client: *mut crom_client_t,
    timeout_ns: i64,
    arrived: *mut bool,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `arrived`.
        let (mut arrived, client) = unsafe { (out(arrived, "arrived")?, handle(client, "client")?) };
        arrived.put(client.inner.wait(timeout(timeout_ns, "timeout")?)?);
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
    /// Its size in bytes, as whoever made it knows it (Aud-23): `CROM_PARAM_OPTIONS_INIT`
    /// sets it.
    pub size: usize,
    /// What it is for; may be null.
    pub description: *const c_char,
    /// 1 if nobody changes it after it is declared.
    pub read_only: u8,
    /// 1 if `min` and `max` are its limits.
    pub has_range: u8,
    /// 1 if it has no value of its own: one must be given from outside.
    pub required: u8,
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

// The `count` items of the array of a value, of the type its `type_` says.
// SAFETY (caller): `array` holds `count` items of that type, as the header requires.
unsafe fn items<'a, T>(v: &crom_param_value_t, what: &str) -> Result<&'a [T], Fail> {
    if v.count > MAX_PARAM_ITEMS {
        return Err(argument(&format!("value: {} {what} are too many", v.count)));
    }
    if v.array.is_null() && v.count > 0 {
        return Err(argument("value: the array is null"));
    }
    if v.count == 0 {
        return Ok(&[]);
    }
    // SAFETY: guaranteed by the caller; `array` was checked to be there.
    Ok(unsafe { std::slice::from_raw_parts(v.array.cast(), v.count) })
}

// SAFETY (caller): a non-null pointer refers to a readable value whose pointers hold
// what its type and count say, as the header requires.
unsafe fn param_value(pointer: *const crom_param_value_t) -> Result<ParamValue, Fail> {
    // SAFETY: guaranteed by the caller: the value (plain data, no field is a Rust `bool`),
    // its text and its array.
    unsafe {
        let v = value(pointer, "value")?;
        Ok(match v.type_ {
            CROM_PARAM_BOOL if v.bool_value <= 1 => ParamValue::Bool(v.bool_value == 1),
            CROM_PARAM_BOOL => return Err(argument("value: neither true nor false")),
            CROM_PARAM_INTEGER => ParamValue::Integer(v.integer_value),
            CROM_PARAM_DOUBLE => ParamValue::Double(v.double_value),
            CROM_PARAM_STRING => ParamValue::String(text(v.string_value, "value: the text")?.to_string()),
            CROM_PARAM_BYTE_ARRAY => ParamValue::Bytes(items::<u8>(&v, "bytes")?.to_vec()),
            CROM_PARAM_BOOL_ARRAY => {
                let bytes = items::<u8>(&v, "bytes")?;
                if bytes.iter().any(|b| *b > 1) {
                    return Err(argument("value: an item is neither true nor false"));
                }
                ParamValue::Bools(bytes.iter().map(|b| *b == 1).collect())
            }
            CROM_PARAM_INTEGER_ARRAY => ParamValue::Integers(items::<i64>(&v, "whole numbers")?.to_vec()),
            CROM_PARAM_DOUBLE_ARRAY => ParamValue::Doubles(items::<f64>(&v, "numbers")?.to_vec()),
            CROM_PARAM_STRING_ARRAY => {
                let texts: Result<Vec<String>, Fail> = items::<*const c_char>(&v, "texts")?
                    .iter()
                    .map(|item| text(*item, "value: a text").map(str::to_string))
                    .collect();
                ParamValue::Strings(texts?)
            }
            other => return Err(argument(&format!("value: {other} is not a type of parameter"))),
        })
    }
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
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated text,
        // a readable value, readable options if not null (their description NUL-terminated if
        // not null) and a writable `param`.
        let (mut param, name, default, given, description, component) = unsafe {
            let given = if opts.is_null() {
                None
            } else {
                Some(sized::read(opts).map_err(|e| argument(&format!("options: {e}")))?)
            };
            (
                out(param, "param")?,
                text(name, "name")?,
                param_value(default_value)?,
                given,
                given.map(|g| maybe_text(g.description, "options: the description")),
                shared(component, "component"),
            )
        };
        let mut options = ParamOptions::new();
        if let Some(given) = given {
            if given.read_only > 1 || given.has_range > 1 || given.required > 1 {
                return Err(argument("options: a flag is neither true nor false"));
            }
            if let Some(description) = description.transpose()?.flatten() {
                options = options.description(description);
            }
            if given.read_only == 1 {
                options = options.read_only();
            }
            if given.has_range == 1 {
                options = options.range(given.min, given.max);
            }
            if given.required == 1 {
                options = options.required();
            }
        }
        let inner = component?.locked().param_with(name, default, options)?;
        let made = crom_param_t {
            inner,
            text: CString::default(),
            texts: Vec::new(),
            pointers: Vec::new(),
            flags: Vec::new(),
        };
        param.put(Box::into_raw(Box::new(made)));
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
        // SAFETY: the header's contract: a handle made by this library and a writable `value`.
        let (mut value, p) = unsafe { (out(value, "value")?, handle(param, "param")?) };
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
        value.put(lent);
        Ok(())
    })
}

/// Whether a parameter changed since its value was last read.
#[no_mangle]
pub unsafe extern "C" fn crom_param_updated(param: *mut crom_param_t, updated: *mut bool) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `updated`.
        let (mut updated, param) = unsafe { (out(updated, "updated")?, handle(param, "param")?) };
        updated.put(param.inner.updated());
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
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated text
        // and a writable `given`.
        let (mut given, name, component) =
            unsafe { (out(given, "given")?, text(name, "name")?, shared(component, "component")?) };
        given.put(component.locked().param_given(name));
        Ok(())
    })
}

/// Changes a parameter from inside the component.
#[no_mangle]
pub unsafe extern "C" fn crom_param_set(param: *mut crom_param_t, value: *const crom_param_value_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a readable value and a handle made by this library.
        let (value, param) = unsafe { (param_value(value)?, handle(param, "param")?) };
        param.inner.set(value)?;
        Ok(())
    })
}

/// Answers what was asked about the parameters of a component from outside.
#[no_mangle]
pub unsafe extern "C" fn crom_component_serve_parameters(component: *mut crom_component_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library.
        unsafe { shared(component, "component") }?.locked().serve_parameters();
        Ok(())
    })
}

/// The names of the parameters of a component, one per line: see `crom.h` (D-146).
#[no_mangle]
pub unsafe extern "C" fn crom_component_parameter_names(
    component: *mut crom_component_t,
    names: *mut *mut c_char,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `names`.
        let (mut names, component) = unsafe { (out(names, "names")?, shared(component, "component")?) };
        names.put(std::ptr::null_mut());
        let listed = component.locked().param_names().join("\n");
        // The name of a parameter holds letters, digits, '_' and '.': never a NUL.
        let c = CString::new(listed).map_err(|_| Fail(CROM_ERR_IO, "a name with a NUL in it".into()))?;
        names.put(c.into_raw());
        Ok(())
    })
}

/// A handle of a parameter declared before, whatever its type: see `crom.h` (D-146).
#[no_mangle]
pub unsafe extern "C" fn crom_param_find(
    component: *mut crom_component_t,
    name: *const c_char,
    param: *mut *mut crom_param_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated text
        // and a writable `param`.
        let (mut param, name, component) =
            unsafe { (out(param, "param")?, text(name, "name")?, shared(component, "component")?) };
        param.put(std::ptr::null_mut());
        let inner = component.locked().param_declared(name)?;
        let made = crom_param_t {
            inner,
            text: CString::default(),
            texts: Vec::new(),
            pointers: Vec::new(),
            flags: Vec::new(),
        };
        param.put(Box::into_raw(Box::new(made)));
        Ok(())
    })
}

/// No parameter of the component changes from now on (`reason` says why to who asks), or,
/// with a null `reason`, they change again: see `crom.h` (D-146).
#[no_mangle]
pub unsafe extern "C" fn crom_component_freeze_parameters(
    component: *mut crom_component_t,
    reason: *const c_char,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, and a NUL-terminated
        // text or null.
        let (reason, component) = unsafe { (maybe_text(reason, "reason")?, shared(component, "component")?) };
        let component = component.locked();
        match reason {
            Some(reason) => component.freeze_parameters(reason),
            None => component.unfreeze_parameters(),
        }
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
    pub(crate) inner: BytesGoalServer,
}

/// A client of an action.
pub struct crom_action_client_t {
    inner: BytesActionClient,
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
        // SAFETY: the header's contract: a handle made by this library, NUL-terminated texts,
        // readable options if not null and a writable `server`.
        let (mut server, name, action_type, opts, component) = unsafe {
            (
                out(server, "server")?,
                text(name, "name")?,
                text(action_type, "action_type")?,
                options(opts)?,
                shared(component, "component")?,
            )
        };
        let inner = component.locked().serve_goal_bytes(name, action_type, opts)?;
        server.put(Box::into_raw(Box::new(crom_action_server_t { inner })));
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
        // SAFETY: the header's contract: a handle made by this library.
        unsafe { handle(server, "server") }?.inner.when_busy(policy);
        Ok(())
    })
}

/// Looks at what arrived. Once per step, before anything else.
#[no_mangle]
pub unsafe extern "C" fn crom_action_server_poll(server: *mut crom_action_server_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library.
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
        // SAFETY: the header's contract: a handle made by this library and three writable outputs.
        let (goal, server) = unsafe { (lent(data, len, available)?, handle(server, "server")?) };
        goal.put(server.inner.offer()?);
        Ok(())
    })
}

/// The code that decides on a goal in crom_action_server_accept: CROM_OK with `take` set
/// (true takes it), CROM_ERR_MESSAGE if it could not read it, another status if it failed
/// (refused either way, and said at the end).
pub type crom_decide_fn =
    unsafe extern "C" fn(user: *mut c_void, goal: *const u8, len: usize, take: *mut bool) -> crom_status_t;

/// While no goal is pursued, decides on the goals asked for, oldest first, until one is taken
/// (1.13, D-163): with `decide` NULL the first is taken without being read. `taken` gets
/// whether one was. A goal `decide` failed on is refused and the next offered; the first
/// failure is the status returned, its reason in `error`. An error of the library ends it.
#[no_mangle]
pub unsafe extern "C" fn crom_action_server_accept(
    server: *mut crom_action_server_t,
    decide: Option<crom_decide_fn>,
    user: *mut c_void,
    taken: *mut bool,
    error: *mut *mut c_char,
) -> crom_status_t {
    // SAFETY: the header's contract: a handle made by this library, `decide` the caller's code
    // (called here with a goal valid for the call), `taken` writable and `error` if not null.
    let (told, status) = unsafe {
        let told = Out::new(error);
        let status = guard(|| {
            let (server, mut taken) = (handle(server, "server")?, out(taken, "taken")?);
            let mut failed_with = CROM_OK;
            let done = server.inner.accept_with(|goal| match decide {
                None => crom::Verdict::Take,
                Some(code) => {
                    let mut take = false;
                    match code(user, goal.as_ptr(), goal.len(), &mut take) {
                        CROM_OK if take => crom::Verdict::Take,
                        CROM_OK => crom::Verdict::Refuse,
                        status => {
                            if failed_with == CROM_OK {
                                failed_with = status;
                            }
                            let why = if status == CROM_ERR_MESSAGE {
                                "a goal could not be read"
                            } else {
                                "deciding on a goal failed"
                            };
                            crom::Verdict::Failed(format!("{why} (status {status})"))
                        }
                    }
                }
            })?;
            taken.put(done.taken);
            match done.failed {
                Some(why) => Err(Fail(failed_with, why)),
                None => Ok(()),
            }
        });
        (told, status)
    };
    tell(told, status)
}

/// Takes the goal that was offered, or tells whoever asked that it is not taken.
#[no_mangle]
pub unsafe extern "C" fn crom_action_server_decide(server: *mut crom_action_server_t, accept: bool) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library.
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
        // SAFETY: the header's contract: a handle made by this library and four writable outputs.
        let (goal, mut started, server) =
            unsafe { (lent(data, len, available)?, out(started, "started")?, handle(server, "server")?) };
        let inner = &server.inner;
        goal.put(inner.goal());
        started.put(inner.goal().is_some() && inner.started());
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
        // SAFETY: the header's contract: a handle made by this library and a writable `requested`.
        let (mut requested, server) = unsafe { (out(requested, "requested")?, handle(server, "server")?) };
        requested.put(server.inner.stop_requested()?);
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
        // SAFETY: the header's contract: a handle made by this library and `len` readable bytes.
        let (server, data) = unsafe { (handle(server, "server")?, bytes(data, len, "data")?) };
        server.inner.feedback(data)?;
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
        // SAFETY: the header's contract: a handle made by this library and `len` readable bytes.
        let (server, data) = unsafe { (handle(server, "server")?, bytes(data, len, "data")?) };
        server.inner.finish(status, data)?;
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
    pub(crate) inner: BytesActionServer,
}

// The name of a goal the caller passes.
unsafe fn goal_id(id: *const crom_goal_id_t) -> Result<GoalId, Fail> {
    // SAFETY: forwarded from the caller.
    unsafe { value(id, "id") }.map(|id| GoalId(id.bytes))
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
        // SAFETY: the header's contract: a handle made by this library, NUL-terminated texts,
        // readable options if not null and a writable `server`.
        let (mut server, name, action_type, opts, component) = unsafe {
            (
                out(server, "server")?,
                text(name, "name")?,
                text(action_type, "action_type")?,
                options(opts)?,
                shared(component, "component")?,
            )
        };
        let inner = component.locked().serve_action_bytes(name, action_type, opts)?;
        server.put(Box::into_raw(Box::new(crom_goals_server_t { inner })));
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
        // SAFETY: the header's contract: a handle made by this library.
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
        // SAFETY: the header's contract: a handle made by this library and four writable outputs.
        let (mut id, goal, server) =
            unsafe { (out(id, "id")?, lent(data, len, available)?, handle(server, "server")?) };
        let taken = server.inner.take_goal()?;
        id.put(crom_goal_id_t { bytes: taken.as_ref().map_or([0; 16], |(goal, _)| goal.0) });
        goal.put(taken.map(|(_, bytes)| bytes));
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
        // SAFETY: the header's contract: a handle made by this library and a readable `id`.
        let (id, server) = unsafe { (goal_id(id)?, handle(server, "server")?) };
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
        // SAFETY: the header's contract: a handle made by this library, a readable `id` and a
        // writable `status`.
        let (mut status, id, server) = unsafe { (out(status, "status")?, goal_id(id)?, handle(server, "server")?) };
        status.put(server.inner.status(id) as i32);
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
        // SAFETY: the header's contract: a handle made by this library and two writable outputs.
        let (mut id, mut available, server) =
            unsafe { (out(id, "id")?, out(available, "available")?, handle(server, "server")?) };
        let taken = server.inner.take_cancel()?;
        id.put(crom_goal_id_t { bytes: taken.map_or([0; 16], |goal| goal.0) });
        available.put(taken.is_some());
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
        let missing = if ids.is_null() && capacity > 0 { Err(argument("ids is null")) } else { Ok(()) };
        // SAFETY: the header's contract: a handle made by this library, `capacity` writable
        // ids and a writable `count`.
        let (mut count, (), mut ids, server) =
            unsafe { (out(count, "count")?, missing?, OutArray::new(ids, capacity), handle(server, "server")?) };
        let mut n = 0;
        for goal in server.inner.pursued() {
            ids.put(n, crom_goal_id_t { bytes: goal.0 });
            n += 1;
        }
        count.put(n);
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
        // SAFETY: the header's contract: a handle made by this library, a readable `id` and
        // `len` readable bytes.
        let (id, server, data) = unsafe { (goal_id(id)?, handle(server, "server")?, bytes(data, len, "data")?) };
        server.inner.feedback(id, data)?;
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
        // SAFETY: the header's contract: a handle made by this library, a readable `id` and
        // `len` readable bytes.
        let (id, server, result) = unsafe { (goal_id(id)?, handle(server, "server")?, bytes(data, len, "data")?) };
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
        // SAFETY: the header's contract: a handle made by this library, NUL-terminated texts,
        // readable options if not null and a writable `client`.
        let (mut client, name, action_type, opts, component) = unsafe {
            (
                out(client, "client")?,
                text(name, "name")?,
                text(action_type, "action_type")?,
                options(opts)?,
                shared(component, "component")?,
            )
        };
        let inner = component.locked().action_client_bytes(name, action_type, opts)?;
        client.put(Box::into_raw(Box::new(crom_action_client_t { inner })));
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
        // SAFETY: the header's contract: a handle made by this library and a writable `ready`.
        let (mut ready, client) = unsafe { (out(ready, "ready")?, handle(client, "client")?) };
        ready.put(client.inner.server_ready());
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
        // SAFETY: the header's contract: a handle made by this library and `len` readable bytes.
        let (client, data) = unsafe { (handle(client, "client")?, bytes(data, len, "data")?) };
        client.inner.send(data)?;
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
        // SAFETY: the header's contract: a handle made by this library and three writable outputs.
        let (news, client) = unsafe { (lent(data, len, available)?, handle(client, "client")?) };
        news.put(client.inner.feedback(latest)?);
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
        // SAFETY: the header's contract: a handle made by this library and four writable outputs.
        let (mut status, result, client) =
            unsafe { (out(status, "status")?, lent(data, len, available)?, handle(client, "client")?) };
        let ended = client.inner.result()?;
        status.put(ended.map_or(0, |(how, _)| how as i32));
        result.put(ended.map(|(_, result)| result));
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
    error: *mut *mut c_char,
) -> crom_status_t {
    let mut told = None;
    let code = guard(|| {
        // SAFETY: the header's contract: a handle made by this library, `len` readable bytes,
        // three writable outputs and a writable `error` if not null.
        let (mut status, mut result, mut result_len, goal, client) = unsafe {
            told = Out::new(error);
            (
                out(status, "status")?,
                out(result, "result")?,
                out(result_len, "result_len")?,
                bytes(goal, len, "data")?,
                handle(client, "client")?,
            )
        };
        let (how, bytes) = client.inner.ask_within(goal, timeout(timeout_ns, "timeout")?, |piece| {
            if let Some(news) = news {
                // SAFETY: the callback gets a valid buffer for the duration of the call.
                unsafe { news(piece.as_ptr(), piece.len(), user) };
            }
        })?;
        status.put(how as i32);
        result.put(bytes.as_ptr());
        result_len.put(bytes.len());
        Ok(())
    });
    tell(told, code)
}

/// Whether this client follows a goal that has not ended yet.
#[no_mangle]
pub unsafe extern "C" fn crom_action_client_busy(client: *mut crom_action_client_t, busy: *mut bool) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `busy`.
        let (mut busy, client) = unsafe { (out(busy, "busy")?, handle(client, "client")?) };
        busy.put(client.inner.busy());
        Ok(())
    })
}

/// Asks the server to stop pursuing the goal this client follows.
#[no_mangle]
pub unsafe extern "C" fn crom_action_client_stop(client: *mut crom_action_client_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library.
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
        // SAFETY: the header's contract: a handle made by this library and a writable `happened`.
        let (mut happened, client) = unsafe { (out(happened, "happened")?, handle(client, "client")?) };
        happened.put(client.inner.wait(timeout(timeout_ns, "timeout")?)?);
        Ok(())
    })
}

/// What time it is by the clock of the domain of a component.
#[no_mangle]
pub unsafe extern "C" fn crom_now_ns(component: *mut crom_component_t, now_ns: *mut i64) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `now_ns`.
        let (mut now_ns, component) = unsafe {
            let component = if component.is_null() { process()? } else { shared(component, "component")? };
            (out(now_ns, "now_ns")?, component)
        };
        now_ns.put(component.clock.now().nanoseconds());
        Ok(())
    })
}

/// `a + b` nanoseconds, saturated instead of overflowing (D-92).
#[no_mangle]
pub extern "C" fn crom_ns_add(a: i64, b: i64) -> i64 {
    (crom::Duration::from_nanoseconds(a) + crom::Duration::from_nanoseconds(b)).nanoseconds()
}

/// `a - b` nanoseconds, saturated.
#[no_mangle]
pub extern "C" fn crom_ns_sub(a: i64, b: i64) -> i64 {
    (crom::Duration::from_nanoseconds(a) - crom::Duration::from_nanoseconds(b)).nanoseconds()
}

/// `ns` times `factor`, rounded to the nanosecond and saturated; a NaN factor is an error.
#[no_mangle]
pub unsafe extern "C" fn crom_ns_scale(ns: i64, factor: f64, scaled: *mut i64) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a writable `scaled`.
        let mut scaled = unsafe { out(scaled, "scaled") }?;
        let done = crom::Duration::from_nanoseconds(ns)
            .scaled(factor)
            .ok_or_else(|| argument("the factor is not a number"))?;
        scaled.put(done.nanoseconds());
        Ok(())
    })
}

/// Seconds as nanoseconds, rounded and saturated; NaN is an error.
#[no_mangle]
pub unsafe extern "C" fn crom_ns_from_seconds(seconds: f64, ns: *mut i64) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a writable `ns`.
        let mut ns = unsafe { out(ns, "ns") }?;
        let done = crom::Duration::from_seconds(seconds).ok_or_else(|| argument("the seconds are not a number"))?;
        ns.put(done.nanoseconds());
        Ok(())
    })
}

/// Nanoseconds as `builtin_interfaces/Time` and `Duration` have them: seconds and the
/// nanoseconds within the second, never negative; the nearest that fits beyond 32 bits.
#[no_mangle]
pub unsafe extern "C" fn crom_ns_to_msg(ns: i64, sec: *mut i32, nanosec: *mut u32) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: two writable outputs.
        let (mut sec, mut nanosec) = unsafe { (out(sec, "sec")?, out(nanosec, "nanosec")?) };
        let (s, n) = crom::Duration::from_nanoseconds(ns).to_msg();
        sec.put(s);
        nanosec.put(n);
        Ok(())
    })
}

/// The nanoseconds of what `builtin_interfaces/Time` or `Duration` say.
#[no_mangle]
pub extern "C" fn crom_ns_from_msg(sec: i32, nanosec: u32) -> i64 {
    crom::Duration::from_msg(sec, nanosec).nanoseconds()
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
    inner: crom::SharedTf,
}

/// What tells where frames are.
pub struct crom_tf_broadcaster_t {
    inner: TfBroadcaster,
}

unsafe fn transform_in(pointer: *const crom_transform_t, what: &str) -> Result<Transform, Fail> {
    // SAFETY: forwarded from the caller; any bits of a crom_transform_t are numbers.
    unsafe { value(pointer, what) }.map(|given| Transform { translation: given.translation, rotation: given.rotation })
}

fn transform_out(t: Transform) -> crom_transform_t {
    crom_transform_t { translation: t.translation, rotation: t.rotation }
}

fn span(ns: i64, what: &str) -> Result<Duration, Fail> {
    u64::try_from(ns).map(Duration::from_nanos).map_err(|_| argument(&format!("{what} is negative")))
}

/// The transforms between frames, read from `/tf` and `/tf_static`.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_create(component: *mut crom_component_t, tf: *mut *mut crom_tf_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `tf`.
        let (tf, component) = unsafe { (out(tf, "tf")?, shared(component, "component")) };
        tf_create(component, "", tf)
    })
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
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated text
        // and a writable `tf`.
        let (cycle, tf, component) = unsafe { (text(cycle, "cycle")?, out(tf, "tf"), shared(component, "component")) };
        if cycle.is_empty() {
            return Err(argument("cycle is empty"));
        }
        tf_create(component, cycle, tf?)
    })
}

// `tf` is null if the component is not there either.
fn tf_create(
    component: Result<&crom_component_t, Fail>,
    cycle: &str,
    mut tf: Out<'_, *mut crom_tf_t>,
) -> Result<(), Fail> {
    tf.put(std::ptr::null_mut());
    let component = component?;
    let inner = component.locked().tf()?.share();
    let tfs = component.buffers_of(cycle);
    let mut known = tfs.lock().unwrap_or_else(PoisonError::into_inner);
    known.retain(|buffer| !buffer.is_gone());
    known.push(inner.downgrade());
    tf.put(Box::into_raw(Box::new(crom_tf_t { inner })));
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
        // SAFETY: the header's contract: a handle made by this library.
        unsafe { handle(tf, "tf") }?.inner.update()?;
        Ok(())
    })
}

fn looked_up(
    mut out: Out<'_, crom_stamped_transform_t>,
    found: Result<crom::StampedTransform, crom::TfError>,
) -> Result<(), Fail> {
    let found = found.map_err(|e| Fail(CROM_ERR_TRANSFORM, e.to_string()))?;
    out.put(crom_stamped_transform_t {
        transform: transform_out(found.transform),
        stamp_ns: found.stamp.nanoseconds(),
        extrapolated: found.extrapolated,
    });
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
        // SAFETY: the header's contract: a handle made by this library, NUL-terminated texts
        // and a writable `found`.
        let (found, target, source, tf) =
            unsafe { (out(found, "found")?, text(target, "target")?, text(source, "source")?, handle(tf, "tf")?) };
        looked_up(found, tf.inner.view(|v| v.at(target, source, crom::Time::from_nanoseconds(when_ns))))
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
        // SAFETY: the header's contract: a handle made by this library, NUL-terminated texts
        // and a writable `found`.
        let (found, target, source, tf) =
            unsafe { (out(found, "found")?, text(target, "target")?, text(source, "source")?, handle(tf, "tf")?) };
        looked_up(found, tf.inner.view(|v| v.latest(target, source)))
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
        // SAFETY: the header's contract: a handle made by this library, NUL-terminated texts
        // and a writable `found`.
        let (found, target, source, fixed, tf) = unsafe {
            (
                out(found, "found")?,
                text(target, "target")?,
                text(source, "source")?,
                text(fixed, "fixed")?,
                handle(tf, "tf")?,
            )
        };
        looked_up(
            found,
            tf.inner.view(|v| {
                v.at_through(
                    target,
                    crom::Time::from_nanoseconds(target_ns),
                    source,
                    crom::Time::from_nanoseconds(source_ns),
                    fixed,
                )
            }),
        )
    })
}

/// How far ahead of the latest transform a lookup is still answered; 0 turns it off.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_set_future_extrapolation(tf: *mut crom_tf_t, ahead_ns: i64) -> crom_status_t {
    guard(|| {
        let ahead = span(ahead_ns, "ahead_ns")?;
        // SAFETY: the header's contract: a handle made by this library.
        unsafe { handle(tf, "tf") }?.inner.with_tree(|tree| tree.set_future_extrapolation(ahead));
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
        // SAFETY: the header's contract: a handle made by this library.
        unsafe { handle(tf, "tf") }?.inner.with_tree(|tree| tree.set_extrapolation_window(window));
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
        // SAFETY: the header's contract: a handle made by this library, NUL-terminated texts,
        // a readable transform and a writable `taken`.
        let (mut taken, parent, child, transform, tf) = unsafe {
            (
                out(taken, "taken")?,
                text(parent, "parent")?,
                text(child, "child")?,
                transform_in(transform, "transform")?,
                handle(tf, "tf")?,
            )
        };
        let stamp = crom::Time::from_nanoseconds(stamp_ns);
        taken.put(tf.inner.with_tree(|tree| tree.set(parent, child, stamp, transform, fixed)));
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
        // SAFETY: the header's contract: a handle made by this library.
        unsafe { handle(tf, "tf") }?.inner.with_tree(|tree| tree.set_cache(cache));
        Ok(())
    })
}

/// What tells where frames are, on `/tf` and `/tf_static`.
#[no_mangle]
pub unsafe extern "C" fn crom_tf_broadcaster_create(
    component: *mut crom_component_t,
    broadcaster: *mut *mut crom_tf_broadcaster_t,
) -> crom_status_t {
    // SAFETY: forwarded from the caller; null options are the defaults.
    unsafe { crom_tf_broadcaster_create_with(component, std::ptr::null(), broadcaster) }
}

/// [`crom_tf_broadcaster_create`] whose outputs take `options` (null: the defaults), so that
/// `/tf` can be fixed for real-time readers (D-177).
#[no_mangle]
pub unsafe extern "C" fn crom_tf_broadcaster_create_with(
    component: *mut crom_component_t,
    opts: *const crom_options_t,
    broadcaster: *mut *mut crom_tf_broadcaster_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, options of the size
        // they start with (or null) and a writable `broadcaster`.
        let (mut broadcaster, component, options) =
            unsafe { (out(broadcaster, "broadcaster")?, shared(component, "component"), options(opts)) };
        broadcaster.put(std::ptr::null_mut());
        let inner = component?.locked().tf_broadcaster_with(options?)?;
        broadcaster.put(Box::into_raw(Box::new(crom_tf_broadcaster_t { inner })));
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
        // SAFETY: the header's contract: a handle made by this library, NUL-terminated texts
        // and a readable transform.
        let (parent, child, transform, broadcaster) = unsafe {
            (
                text(parent, "parent")?,
                text(child, "child")?,
                transform_in(transform, "transform")?,
                handle(broadcaster, "broadcaster"),
            )
        };
        sound(parent, child, &transform)?;
        broadcaster?.inner.send(parent, child, crom::Time::from_nanoseconds(stamp_ns), transform)?;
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
        // SAFETY: the header's contract: a handle made by this library, NUL-terminated texts
        // and a readable transform.
        let (parent, child, transform, broadcaster) = unsafe {
            (
                text(parent, "parent")?,
                text(child, "child")?,
                transform_in(transform, "transform")?,
                handle(broadcaster, "broadcaster"),
            )
        };
        sound(parent, child, &transform)?;
        broadcaster?.inner.send_static(parent, child, transform)?;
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
        // SAFETY: the header's contract: two readable transforms and a writable `out`.
        let (mut out, a, b) = unsafe { (self::out(out, "out")?, transform_in(a, "a")?, transform_in(b, "b")?) };
        out.put(transform_out(a.then(&b)));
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
        // SAFETY: the header's contract: a readable transform and a writable `out`.
        let (mut out, transform) = unsafe { (self::out(out, "out")?, transform_in(transform, "transform")?) };
        out.put(transform_out(transform.inverse()));
        Ok(())
    })
}

/// Where a point (x, y, z) is after the transform; `point` is read and written.
#[no_mangle]
pub unsafe extern "C" fn crom_transform_apply(transform: *const crom_transform_t, point: *mut f64) -> crom_status_t {
    guard(|| {
        let point = point.cast::<[f64; 3]>();
        // SAFETY: the header's contract: a readable transform, and three doubles at `point`
        // to read and then write.
        let (mut moved, given, transform) =
            unsafe { (out(point, "point")?, value(point, "point")?, transform_in(transform, "transform")?) };
        moved.put(transform.apply(given));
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
        // SAFETY: the header's contract: a writable `out`.
        unsafe { self::out(out, "out") }?.put(transform_out(Transform::from_xy_yaw(x, y, yaw)));
        Ok(())
    })
}

/// The heading of a transform: its rotation about z. 0 for a null pointer.
#[no_mangle]
pub unsafe extern "C" fn crom_transform_yaw(transform: *const crom_transform_t) -> f64 {
    // SAFETY: forwarded from the caller.
    catch_unwind(|| unsafe { transform_in(transform, "transform") }.map_or(0.0, |t| t.yaw())).unwrap_or(0.0)
}

/// A vector or a point: x, y, z (ABI 1.14).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct crom_vector3_t {
    /// x.
    pub x: f64,
    /// y.
    pub y: f64,
    /// z.
    pub z: f64,
}

/// An orientation: x, y, z, w (ABI 1.14).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct crom_quaternion_t {
    /// x.
    pub x: f64,
    /// y.
    pub y: f64,
    /// z.
    pub z: f64,
    /// w.
    pub w: f64,
}

/// A force and a torque (ABI 1.14).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct crom_wrench_t {
    /// The force.
    pub force: crom_vector3_t,
    /// The torque.
    pub torque: crom_vector3_t,
}

/// The covariance of a pose: 6x6, row major (x, y, z, then the rotations about them) (ABI 1.14).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct crom_covariance_t {
    /// The 36 values.
    pub values: [f64; 36],
}

/// A pose (as a transform: position and orientation) and its covariance (ABI 1.14).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct crom_pose_with_covariance_t {
    /// The pose.
    pub pose: crom_transform_t,
    /// Its covariance.
    pub covariance: crom_covariance_t,
}

/// How fast a frame moves (ABI 1.14).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct crom_velocity_t {
    /// Linear velocity, m/s.
    pub linear: crom_vector3_t,
    /// Angular velocity, rad/s.
    pub angular: crom_vector3_t,
    /// The middle of the stretch it was measured over.
    pub stamp_ns: i64,
}

fn vector_in(v: crom_vector3_t) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn vector_out(v: [f64; 3]) -> crom_vector3_t {
    crom_vector3_t { x: v[0], y: v[1], z: v[2] }
}

fn transform_of(t: crom_transform_t) -> Transform {
    Transform { translation: t.translation, rotation: t.rotation }
}

/// A vector in the frame `transform` goes to: turned, not moved (ABI 1.14).
#[no_mangle]
pub extern "C" fn crom_transform_rotate(transform: crom_transform_t, vector: crom_vector3_t) -> crom_vector3_t {
    vector_out(transform_of(transform).rotate(vector_in(vector)))
}

/// An orientation in the frame `transform` goes to: the rotation of `transform` after it (ABI 1.14).
#[no_mangle]
pub extern "C" fn crom_transform_quaternion(
    transform: crom_transform_t,
    orientation: crom_quaternion_t,
) -> crom_quaternion_t {
    let q = crom::Quaternion([orientation.x, orientation.y, orientation.z, orientation.w]);
    let [x, y, z, w] = transform_of(transform).transform(&q).0;
    crom_quaternion_t { x, y, z, w }
}

/// A wrench in the frame `transform` goes to: force and torque turned, as tf2 does (ABI 1.14).
#[no_mangle]
pub extern "C" fn crom_transform_wrench(transform: crom_transform_t, wrench: crom_wrench_t) -> crom_wrench_t {
    let w = crom::Wrench { force: vector_in(wrench.force), torque: vector_in(wrench.torque) };
    let moved = transform_of(transform).transform(&w);
    crom_wrench_t { force: vector_out(moved.force), torque: vector_out(moved.torque) }
}

/// A covariance of a pose in the frame `transform` goes to: R C R' on each 3x3 block (ABI 1.14).
#[no_mangle]
pub extern "C" fn crom_transform_covariance(
    transform: crom_transform_t,
    covariance: crom_covariance_t,
) -> crom_covariance_t {
    crom_covariance_t { values: transform_of(transform).rotate_covariance(&covariance.values) }
}

/// A pose with its covariance in the frame `transform` goes to, as tf2 does (ABI 1.14).
#[no_mangle]
pub extern "C" fn crom_transform_pose_with_covariance(
    transform: crom_transform_t,
    value: crom_pose_with_covariance_t,
) -> crom_pose_with_covariance_t {
    let pose = crom::Pose { position: value.pose.translation, orientation: value.pose.rotation };
    let moved =
        transform_of(transform).transform(&crom::PoseWithCovariance { pose, covariance: value.covariance.values });
    crom_pose_with_covariance_t {
        pose: crom_transform_t { translation: moved.pose.position, rotation: moved.pose.orientation },
        covariance: crom_covariance_t { values: moved.covariance },
    }
}

/// How fast `tracking` moves with respect to `observation` at `time_ns` (0: the latest),
/// measured over `averaging_ns`, as tf2's lookupVelocity: of the point `point` of
/// `point_frame` (null: `tracking`) and in `reference` (null: `observation`) (ABI 1.14).
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn crom_tf_velocity(
    tf: *mut crom_tf_t,
    tracking: *const c_char,
    observation: *const c_char,
    reference: *const c_char,
    point: crom_vector3_t,
    point_frame: *const c_char,
    time_ns: i64,
    averaging_ns: i64,
    found: *mut crom_velocity_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, NUL-terminated texts
        // (two may be null) and a writable `found`.
        let (mut found, tracking, observation, reference, point_frame, tf) = unsafe {
            (
                out(found, "found")?,
                text(tracking, "tracking")?,
                text(observation, "observation")?,
                if reference.is_null() { None } else { Some(text(reference, "reference")?) },
                if point_frame.is_null() { None } else { Some(text(point_frame, "point_frame")?) },
                handle(tf, "tf")?,
            )
        };
        if averaging_ns <= 0 {
            return Err(argument("averaging_ns is not positive"));
        }
        let (time, averaging) = (crom::Time::from_nanoseconds(time_ns), span(averaging_ns, "averaging_ns")?);
        let (reference, point_frame) = (reference.unwrap_or(observation), point_frame.unwrap_or(tracking));
        let velocity = tf
            .inner
            .view(|v| {
                v.lookup_velocity_full(tracking, observation, reference, vector_in(point), point_frame, time, averaging)
            })
            .map_err(|e| Fail(CROM_ERR_TRANSFORM, e.to_string()))?;
        found.put(crom_velocity_t {
            linear: vector_out(velocity.linear),
            angular: vector_out(velocity.angular),
            stamp_ns: velocity.stamp.nanoseconds(),
        });
        Ok(())
    })
}

/// A drift-free rate (see `crom::Rate`).
pub struct crom_rate_t {
    inner: crom::Rate,
}

/// A rate of `hz` cycles per second.
#[no_mangle]
pub unsafe extern "C" fn crom_rate_create_hz(hz: f64, rate: *mut *mut crom_rate_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a writable `rate`.
        let mut rate = unsafe { out(rate, "rate") }?;
        let inner = crom::Rate::try_new(hz)?;
        rate.put(Box::into_raw(Box::new(crom_rate_t { inner })));
        Ok(())
    })
}

/// A rate given by its period.
#[no_mangle]
pub unsafe extern "C" fn crom_rate_create(period_ns: i64, rate: *mut *mut crom_rate_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a writable `rate`.
        let mut rate = unsafe { out(rate, "rate") }?;
        let period = u64::try_from(period_ns).map_err(|_| argument("the period of a rate is negative"))?;
        let inner = crom::Rate::try_from_period(Duration::from_nanos(period))?;
        rate.put(Box::into_raw(Box::new(crom_rate_t { inner })));
        Ok(())
    })
}

/// Sleeps until the next tick; see `crom::Rate::sleep`.
#[no_mangle]
pub unsafe extern "C" fn crom_rate_sleep(rate: *mut crom_rate_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library.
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
    unsafe { rate.as_ref() }.map_or(0, |r| crom::Duration::from(r.inner.period()).nanoseconds())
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
        // SAFETY: the header's contract: a writable `throttle`.
        let mut throttle = unsafe { out(throttle, "throttle") }?;
        let period = u64::try_from(period_ns).map_err(|_| argument("the period of a throttle is negative"))?;
        let inner = crom::Throttle::new(Duration::from_nanos(period))?;
        throttle.put(Box::into_raw(Box::new(crom_throttle_t { inner })));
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

/// `crom_schedule_set`: its deadline.
pub const CROM_SCHEDULE_DEADLINE: i32 = 1;
/// `crom_schedule_set`: its budget.
pub const CROM_SCHEDULE_BUDGET: i32 = 2;
/// `crom_schedule_set`: its most cycles.
pub const CROM_SCHEDULE_MAX_CYCLES: i32 = 3;
/// `crom_schedule_set`: after how long a step is said stuck (it warns).
pub const CROM_SCHEDULE_STUCK_WARN: i32 = 4;
/// `crom_schedule_set`: after how long a step is said stuck (the process ends).
pub const CROM_SCHEDULE_STUCK_EXIT: i32 = 5;

/// Gives a field of `schedule` whose zero means "not said" (D-118): the value must be more
/// than zero, and the schedule must still hold together; otherwise it is left as it was.
#[no_mangle]
pub unsafe extern "C" fn crom_schedule_set(schedule: *mut crom_schedule_t, what: i32, value: i64) -> crom_status_t {
    guard(|| {
        if schedule.is_null() {
            return Err(argument("schedule is null"));
        }
        let name = match what {
            CROM_SCHEDULE_DEADLINE => "the deadline",
            CROM_SCHEDULE_BUDGET => "the budget",
            CROM_SCHEDULE_MAX_CYCLES => "max_cycles",
            CROM_SCHEDULE_STUCK_WARN | CROM_SCHEDULE_STUCK_EXIT => "the time a step may go on",
            other => return Err(argument(&format!("schedule: {other} is not a field it sets"))),
        };
        if value <= 0 {
            return Err(argument(&format!("{name} must be more than zero (0 in a schedule is: not said)")));
        }
        let stuck = if what == CROM_SCHEDULE_STUCK_EXIT { CROM_STUCK_EXIT } else { CROM_STUCK_WARN };
        let p = schedule;
        // SAFETY: a non-null pointer refers to a writable crom_schedule_t, as the header
        // requires; only its integer fields are read and written, and schedule_of reads it
        // as crom_schedule_check does.
        unsafe {
            use std::ptr::{addr_of, addr_of_mut};
            // Only a schedule of 1.0 or later has every field it writes (Aud-23).
            let given = p.cast::<usize>().read();
            if given < <crom_schedule_t as sized::Sized>::since_1_0() {
                return Err(argument(&format!(
                    "schedule: {given} bytes, smaller than a schedule of 1.0: is its size set?"
                )));
            }
            let was = (
                addr_of!((*p).deadline_ns).read(),
                addr_of!((*p).budget_ns).read(),
                addr_of!((*p).max_cycles).read(),
                addr_of!((*p).stuck_after_ns).read(),
                addr_of!((*p).on_stuck).read(),
            );
            match what {
                CROM_SCHEDULE_DEADLINE => addr_of_mut!((*p).deadline_ns).write(value),
                CROM_SCHEDULE_BUDGET => addr_of_mut!((*p).budget_ns).write(value),
                CROM_SCHEDULE_MAX_CYCLES => addr_of_mut!((*p).max_cycles).write(value.unsigned_abs()),
                _ => {
                    addr_of_mut!((*p).stuck_after_ns).write(value);
                    addr_of_mut!((*p).on_stuck).write(stuck);
                }
            }
            if let Err(why) = schedule_of(p) {
                addr_of_mut!((*p).deadline_ns).write(was.0);
                addr_of_mut!((*p).budget_ns).write(was.1);
                addr_of_mut!((*p).max_cycles).write(was.2);
                addr_of_mut!((*p).stuck_after_ns).write(was.3);
                addr_of_mut!((*p).on_stuck).write(was.4);
                return Err(why);
            }
        }
        Ok(())
    })
}

// A schedule of that period, everything else as a structure of zeroes asks (but the
// signals, handled).
fn schedule_with(period: Duration) -> crom_schedule_t {
    crom_schedule_t {
        size: std::mem::size_of::<crom_schedule_t>(),
        period_ns: crom::Duration::from(period).nanoseconds(),
        deadline_ns: 0,
        max_cycles: 0,
        handle_signals: 1,
        pin_cpu: 0,
        realtime: CROM_REALTIME_OFF,
        cpu: 0,
        start_state: 0,
        managed: 0,
        on_miss: CROM_MISS_WARN,
        miss_after: 0,
        miss_within: 0,
        on_stale: CROM_MISS_WARN,
        stale_after: 0,
        budget_ns: 0,
        stuck_after_ns: 0,
        on_stuck: CROM_STUCK_WARN,
        on_daemon_lost: CROM_MISS_WARN,
        daemon_lost_after_ns: 0,
        on_alloc: CROM_MISS_WARN,
        lifecycle_services: CROM_LIFECYCLE_SERVICES_BY_RULE,
        run_flags: 0,
        at_most_ns: 0,
        priority: 0,
        offset_ns: 0,
    }
}

/// A schedule of `hz` cycles per second, the period as the core computes it.
#[no_mangle]
pub unsafe extern "C" fn crom_schedule_hz(hz: f64, schedule: *mut crom_schedule_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a writable `schedule`.
        let mut schedule = unsafe { sized::Out::new(schedule) }.ok_or_else(|| argument("schedule is null"))?;
        let built = Schedule::hz(hz);
        built.validate().map_err(|_| {
            argument(&format!("a schedule of {hz} Hz: a positive number of hertz, from one cycle a day to 1e9"))
        })?;
        schedule.put(&schedule_with(built.period())).map_err(|e| argument(&format!("schedule: {e}")))?;
        Ok(())
    })
}

/// Sets `at_most_ns` of `schedule` from a rate in cycles per second (1.13, D-163), checked
/// as crom_schedule_hz checks a rate: the bindings no longer turn hertz into nanoseconds.
#[no_mangle]
pub unsafe extern "C" fn crom_schedule_at_most_hz(schedule: *mut crom_schedule_t, hz: f64) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a readable and writable schedule that starts with its
        // size; one of before 1.10 has no `at_most_ns` and is refused.
        let (mut given, mut back) = unsafe {
            if schedule.is_null() {
                return Err(argument("schedule is null"));
            }
            if schedule.cast::<usize>().read() < std::mem::size_of::<crom_schedule_t>() {
                return Err(argument("schedule: one of before 1.10 has no at_most_ns"));
            }
            let given = sized::read(schedule).map_err(|e| argument(&format!("schedule: {e}")))?;
            (given, sized::Out::new(schedule).ok_or_else(|| argument("schedule is null"))?)
        };
        let rate = Schedule::hz(hz);
        rate.validate().map_err(|_| {
            argument(&format!("at most {hz} Hz: a positive number of hertz, from one cycle a day to 1e9"))
        })?;
        given.at_most_ns = i64::try_from(rate.period().as_nanos()).unwrap_or(i64::MAX);
        back.put(&given).map_err(|e| argument(&format!("schedule: {e}")))?;
        Ok(())
    })
}

/// A schedule of one cycle every `period_ns`.
#[no_mangle]
pub unsafe extern "C" fn crom_schedule_every(period_ns: i64, schedule: *mut crom_schedule_t) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a writable `schedule`.
        let mut schedule = unsafe { sized::Out::new(schedule) }.ok_or_else(|| argument("schedule is null"))?;
        let period = u64::try_from(period_ns)
            .ok()
            .map(|ns| Schedule::every(Duration::from_nanos(ns)))
            .filter(|built| built.validate().is_ok())
            .map(|built| built.period())
            .ok_or_else(|| argument("the period of a schedule must be more than zero and at most a day"))?;
        schedule.put(&schedule_with(period)).map_err(|e| argument(&format!("schedule: {e}")))?;
        Ok(())
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn said() -> String {
        LAST_ERROR.with(|slot| slot.borrow().to_string_lossy().into_owned())
    }

    // The name of a report fits its room, NUL-terminated, cut at a character (D-179).
    #[test]
    fn a_name_is_cut_at_a_character_to_fit() {
        let text = |n: &[c_char]| {
            let bytes: Vec<u8> = n.iter().take_while(|c| **c != 0).map(|c| *c as u8).collect();
            String::from_utf8(bytes).unwrap()
        };
        assert_eq!(text(&c_name::<8>("/a:b")), "/a:b");
        assert_eq!(text(&c_name::<8>("/abcdefgh")), "/abcdef");
        // Six bytes of room: the third ñ (two bytes) would be cut in half, so it goes.
        assert_eq!(text(&c_name::<7>("/ññññ")), "/ññ");
        assert_eq!(text(&c_name::<8>("/ññññ")), "/ñññ");
        assert_eq!(text(&c_name::<1>("/x")), "");
        assert_eq!(text(&c_name::<CROM_RUN_REPORT_NAME_SIZE>(&"x".repeat(400))).len(), CROM_RUN_REPORT_NAME_SIZE - 1);
    }

    // A panic of the library never unwinds into whoever called: it is an internal error that
    // says what it was, whatever was thrown.
    // Verifies SR-40.
    #[test]
    fn a_panic_in_a_call_is_an_internal_error_and_stays_on_this_side() {
        assert_eq!(guard(|| panic!("a text")), CROM_ERR_INTERNAL);
        assert_eq!(said(), "internal error: a text");
        assert_eq!(guard(|| panic!("{}", String::from("a string"))), CROM_ERR_INTERNAL);
        assert_eq!(said(), "internal error: a string");
        assert_eq!(guard(|| std::panic::panic_any(7u32)), CROM_ERR_INTERNAL);
        assert_eq!(said(), "internal error: unknown failure");
        // A failure is its status, a success leaves the text of the last failure.
        assert_eq!(guard(|| Err(argument("x is null"))), CROM_ERR_ARGUMENT);
        assert_eq!(guard(|| Ok(())), CROM_OK);
        assert_eq!(said(), "x is null");
        // A text with a NUL inside is still said, without it.
        remember("a\0b");
        assert_eq!(said(), "a b");
    }
}

/// A daemon of pretend for tests (1.13, D-163): it holds the lock of the daemon of a domain.
pub struct crom_fake_daemon_t {
    _inner: crom::testing::FakeDaemon,
}

/// A domain of its own for a test (1.13, D-163), as the core's tests make them: its directory
/// (made private; `dir` gets it, to free with crom_string_free, and the caller removes it)
/// and its number (`id`).
#[no_mangle]
pub unsafe extern "C" fn crom_testing_domain_create(dir: *mut *mut c_char, id: *mut u32) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: two writable outputs.
        let (mut dir, mut id) = unsafe { (out(dir, "dir")?, out(id, "id")?) };
        let (made, number) = crom::testing::TestDomain::new().keep();
        let text = CString::new(made.to_string_lossy().as_bytes()).map_err(|_| argument("dir contains NUL"))?;
        dir.put(text.into_raw());
        id.put(number);
        Ok(())
    })
}

/// Holds the lock of the daemon of the domain at `dir` (number `id`), as cromd does, so that
/// what needs a daemon finds one, without doing anything a daemon does (1.13, D-163).
#[no_mangle]
pub unsafe extern "C" fn crom_testing_fake_daemon_create(
    dir: *const c_char,
    id: u32,
    daemon: *mut *mut crom_fake_daemon_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a NUL-terminated text and a writable output.
        let (dir, mut daemon) = unsafe { (text(dir, "dir")?, out(daemon, "daemon")?) };
        let domain = crom::Domain::with_dir(id, dir).map_err(crom::Error::Domain)?;
        let inner = crom::testing::FakeDaemon::try_of(&domain)?;
        daemon.put(Box::into_raw(Box::new(crom_fake_daemon_t { _inner: inner })));
        Ok(())
    })
}

/// Lets the lock of the daemon go.
#[no_mangle]
pub unsafe extern "C" fn crom_testing_fake_daemon_destroy(daemon: *mut crom_fake_daemon_t) {
    if !daemon.is_null() {
        // SAFETY: a non-null handle made by crom_testing_fake_daemon_create, not used again.
        drop(unsafe { Box::from_raw(daemon) });
    }
}
