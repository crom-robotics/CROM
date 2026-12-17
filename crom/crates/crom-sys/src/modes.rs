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

//! The modes of the system for the other languages (D-105): what `crom::modes::Modes` and
//! `crom::modes::ModeRequest` do, adapted. Every rule is in the core.

use crate::{argument, crom_component_t, crom_status_t, guard, handle, maybe_text, out, shared, text, Fail, Out};
use crom::modes::{How, ModeRequest, Modes, Outcome, Phase};
use std::ffi::{c_char, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};

/// The modes of the system, to see and change them.
pub struct crom_modes_t {
    inner: Modes,
}

/// A change of mode asked, to follow.
pub struct crom_mode_request_t {
    inner: ModeRequest,
}

/// Where a change stands, or how it ended.
pub const CROM_MODE_CHANGING: i32 = 0;
/// The mode asked for was reached.
pub const CROM_MODE_REACHED: i32 = 1;
/// It failed.
pub const CROM_MODE_FAILED: i32 = 2;
/// Why a change failed (D-121): a component refused, failed or was not there.
pub const CROM_MODE_HOW_FAILED: i32 = 1;
/// A transition was not taken in time and was withdrawn: it will never be made.
pub const CROM_MODE_HOW_WITHDRAWN: i32 = 2;
/// A transition was taken and did not finish in time: it is being made.
pub const CROM_MODE_HOW_IN_PROGRESS: i32 = 3;
/// Another change was asked meanwhile.
pub const CROM_MODE_HOW_SUPERSEDED: i32 = 4;

fn how(h: How) -> i32 {
    match h {
        How::Failed => CROM_MODE_HOW_FAILED,
        How::Withdrawn => CROM_MODE_HOW_WITHDRAWN,
        How::InProgress => CROM_MODE_HOW_IN_PROGRESS,
        How::Superseded => CROM_MODE_HOW_SUPERSEDED,
    }
}

fn phase(p: Phase) -> i32 {
    match p {
        Phase::Changing => CROM_MODE_CHANGING,
        Phase::Reached => CROM_MODE_REACHED,
        Phase::Failed => CROM_MODE_FAILED,
    }
}

/// What the daemon says of the modes. Texts and arrays belong to the answer.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct crom_mode_status_t {
    /// The number of the last request.
    pub number: u64,
    /// The mode it asked for.
    pub asked: *const c_char,
    /// Null when no mode was reached.
    pub reached: *const c_char,
    /// Where the change stands (`CROM_MODE_*`).
    pub phase: i32,
    /// Why.
    pub cause: *const c_char,
    /// What is missing, line by line.
    pub missing: *const *const c_char,
    /// How many lines.
    pub missing_count: usize,
    /// The modes, from the most capable to the safest.
    pub names: *const *const c_char,
    /// How many modes.
    pub name_count: usize,
}

/// A change in the history. Texts and arrays belong to the answer.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct crom_mode_event_t {
    /// When, by the wall clock.
    pub wall_ns: i64,
    /// When, by the clock of the domain.
    pub domain_ns: i64,
    /// Null when it was in no mode.
    pub from: *const c_char,
    /// The mode it went to.
    pub to: *const c_char,
    /// Why.
    pub cause: *const c_char,
    /// How it ended (`CROM_MODE_*`).
    pub phase: i32,
    /// How long it took.
    pub took_ns: i64,
    /// What it said, line by line.
    pub detail: *const *const c_char,
    /// How many lines.
    pub detail_count: usize,
}

/// What a question about the modes answered: it owns every text and array it hands out.
pub struct crom_modes_answer_t {
    texts: Vec<CString>,
    lists: Vec<Vec<*const c_char>>,
    status: Vec<crom_mode_status_t>,
    events: Vec<crom_mode_event_t>,
}

impl crom_modes_answer_t {
    fn new() -> Box<Self> {
        Box::new(Self { texts: Vec::new(), lists: Vec::new(), status: Vec::new(), events: Vec::new() })
    }

    // A text kept by the answer; its buffer does not move when the answer does.
    fn keep(&mut self, text: &str) -> Result<*const c_char, Fail> {
        let c = CString::new(text).map_err(|_| argument("a text of the modes contains NUL"))?;
        let pointer = c.as_ptr();
        self.texts.push(c);
        Ok(pointer)
    }

    fn keep_maybe(&mut self, text: Option<&str>) -> Result<*const c_char, Fail> {
        text.map_or(Ok(std::ptr::null()), |t| self.keep(t))
    }

    // A list of texts kept by the answer: its first item (null for none) and its length.
    fn keep_list(&mut self, items: &[String]) -> Result<(*const *const c_char, usize), Fail> {
        let list: Vec<*const c_char> = items.iter().map(|i| self.keep(i)).collect::<Result<_, _>>()?;
        let pointer = if list.is_empty() { std::ptr::null() } else { list.as_ptr() };
        self.lists.push(list);
        Ok((pointer, items.len()))
    }
}

/// The modes of the system, for `component`: of `machine` if not null, otherwise of this
/// machine, or of the only one that has them. It has a thread of its own: made before the
/// component runs.
#[no_mangle]
pub unsafe extern "C" fn crom_modes_create(
    component: *mut crom_component_t,
    machine: *const c_char,
    modes: *mut *mut crom_modes_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated text
        // or null, and a writable `modes`.
        let (mut modes, component, machine) =
            unsafe { (out(modes, "modes")?, shared(component, "component")?, maybe_text(machine, "machine")?) };
        modes.put(std::ptr::null_mut());
        let made = component.locked().modes()?;
        let inner = match machine {
            Some(m) => made.on(m),
            None => made,
        };
        modes.put(Box::into_raw(Box::new(crom_modes_t { inner })));
        Ok(())
    })
}

/// Destroys the handle; null does nothing.
#[no_mangle]
pub unsafe extern "C" fn crom_modes_destroy(modes: *mut crom_modes_t) {
    if !modes.is_null() {
        // SAFETY: a non-null handle came from Box::into_raw in this library and is destroyed once.
        let owned = unsafe { Box::from_raw(modes) };
        let _ = catch_unwind(AssertUnwindSafe(move || drop(owned)));
    }
}

/// The modes and what the daemon says of them: asks it, so outside a step that must not
/// wait. `status` is null while the daemon has said nothing.
#[no_mangle]
pub unsafe extern "C" fn crom_modes_status(
    modes: *mut crom_modes_t,
    answer: *mut *mut crom_modes_answer_t,
    status: *mut *const crom_mode_status_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and two writable outputs.
        let (mut answer, mut status, modes) =
            unsafe { (out(answer, "answer")?, out(status, "status")?, handle(modes, "modes")?) };
        answer.put(std::ptr::null_mut());
        status.put(std::ptr::null());
        let names = modes.inner.names()?;
        let said = modes.inner.status()?;
        let mut built = crom_modes_answer_t::new();
        let (names, name_count) = built.keep_list(&names)?;
        if let Some(s) = said {
            let (missing, missing_count) = built.keep_list(&s.missing)?;
            let made = crom_mode_status_t {
                number: s.number,
                asked: built.keep(&s.asked)?,
                reached: built.keep_maybe(s.reached.as_deref())?,
                phase: phase(s.phase),
                cause: built.keep(&s.cause)?,
                missing,
                missing_count,
                names,
                name_count,
            };
            built.status.push(made);
        } else {
            let made = crom_mode_status_t {
                number: 0,
                asked: built.keep("")?,
                reached: std::ptr::null(),
                phase: CROM_MODE_CHANGING,
                cause: built.keep("")?,
                missing: std::ptr::null(),
                missing_count: 0,
                names,
                name_count,
            };
            built.status.push(made);
        }
        let pointer: *const crom_mode_status_t = &built.status[0];
        answer.put(Box::into_raw(built));
        status.put(pointer);
        Ok(())
    })
}

/// The last `last` changes, oldest first: asks the daemon, so outside a step that must not wait.
#[no_mangle]
pub unsafe extern "C" fn crom_modes_history(
    modes: *mut crom_modes_t,
    last: usize,
    answer: *mut *mut crom_modes_answer_t,
    events: *mut *const crom_mode_event_t,
    count: *mut usize,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and three writable outputs.
        let (mut answer, mut events, mut count, modes) =
            unsafe { (out(answer, "answer")?, out(events, "events")?, out(count, "count")?, handle(modes, "modes")?) };
        answer.put(std::ptr::null_mut());
        events.put(std::ptr::null());
        count.put(0);
        let history = modes.inner.history(last)?;
        let mut built = crom_modes_answer_t::new();
        for e in &history {
            let (detail, detail_count) = built.keep_list(&e.detail)?;
            let made = crom_mode_event_t {
                wall_ns: e.wall_ns,
                domain_ns: e.domain_ns,
                from: built.keep_maybe(e.from.as_deref())?,
                to: built.keep(&e.to)?,
                cause: built.keep(&e.cause)?,
                phase: phase(e.phase),
                took_ns: crom::Duration::from(e.took).nanos(),
                detail,
                detail_count,
            };
            built.events.push(made);
        }
        let (pointer, len) =
            (if built.events.is_empty() { std::ptr::null() } else { built.events.as_ptr() }, built.events.len());
        answer.put(Box::into_raw(built));
        events.put(pointer);
        count.put(len);
        Ok(())
    })
}

/// Frees an answer and everything it handed out; null does nothing.
#[no_mangle]
pub unsafe extern "C" fn crom_modes_answer_free(answer: *mut crom_modes_answer_t) {
    if !answer.is_null() {
        // SAFETY: a non-null answer came from Box::into_raw in this library and is freed once.
        let owned = unsafe { Box::from_raw(answer) };
        let _ = catch_unwind(AssertUnwindSafe(move || drop(owned)));
    }
}

/// Asks for `mode`, never waiting (also inside a step), saying why if `reason` is not null
/// (D-121): the request, to follow.
#[no_mangle]
pub unsafe extern "C" fn crom_modes_set(
    modes: *mut crom_modes_t,
    mode: *const c_char,
    reason: *const c_char,
    request: *mut *mut crom_mode_request_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, a NUL-terminated text,
        // another or null, and a writable `request`.
        let (mut request, modes, mode, reason) = unsafe {
            (out(request, "request")?, handle(modes, "modes")?, text(mode, "mode")?, maybe_text(reason, "reason")?)
        };
        request.put(std::ptr::null_mut());
        if mode.is_empty() {
            return Err(argument("mode is empty"));
        }
        let inner = modes.inner.set_because(mode, reason.unwrap_or_default());
        request.put(Box::into_raw(Box::new(crom_mode_request_t { inner })));
        Ok(())
    })
}

/// How the change ended, never waiting: `phase` is CROM_MODE_CHANGING while it is being
/// made; otherwise REACHED, or FAILED with `now` (the mode it is in; null for none), `why`
/// (texts to free with crom_string_free()) and `how` (CROM_MODE_HOW_*: failed, withdrawn,
/// in progress or superseded; may be null; 0 unless FAILED). An error if it could not even
/// be asked.
#[no_mangle]
pub unsafe extern "C" fn crom_mode_request_outcome(
    request: *mut crom_mode_request_t,
    phase: *mut i32,
    now: *mut *mut c_char,
    why: *mut *mut c_char,
    how: *mut i32,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, three writable outputs
        // and a writable `how` if not null.
        let (mut said_as, request) = unsafe {
            (
                Said { phase: out(phase, "phase")?, now: out(now, "now")?, why: out(why, "why")?, how: Out::new(how) },
                handle(request, "request")?,
            )
        };
        said_as.put(request.inner.outcome()?);
        Ok(())
    })
}

// Where a change is said: its outputs in the interface.
struct Said<'a> {
    phase: Out<'a, i32>,
    now: Out<'a, *mut c_char>,
    why: Out<'a, *mut c_char>,
    how: Option<Out<'a, i32>>,
}

impl Said<'_> {
    fn put(&mut self, outcome: Option<Outcome>) {
        self.phase.put(CROM_MODE_CHANGING);
        self.now.put(std::ptr::null_mut());
        self.why.put(std::ptr::null_mut());
        if let Some(how) = &mut self.how {
            how.put(0);
        }
        let owned = |t: &str| CString::new(t.replace('\0', " ")).unwrap_or_default().into_raw();
        match outcome {
            None => {}
            Some(Outcome::Reached) => self.phase.put(CROM_MODE_REACHED),
            Some(Outcome::NotReached { now: mode, why: reason, how: kind }) => {
                self.phase.put(CROM_MODE_FAILED);
                if let Some(m) = mode {
                    self.now.put(owned(&m));
                }
                self.why.put(owned(&reason));
                if let Some(out) = &mut self.how {
                    out.put(how(kind));
                }
            }
        }
    }
}

/// Waits at most `timeout_ns` for how the change ended (outside a step): the outputs of
/// [`crom_mode_request_outcome`]; CROM_ERR_MODE if no answer came in time.
#[no_mangle]
pub unsafe extern "C" fn crom_mode_request_wait(
    request: *mut crom_mode_request_t,
    timeout_ns: i64,
    phase: *mut i32,
    now: *mut *mut c_char,
    why: *mut *mut c_char,
    how: *mut i32,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, three writable outputs
        // and a writable `how` if not null.
        let (mut said_as, request) = unsafe {
            (
                Said { phase: out(phase, "phase")?, now: out(now, "now")?, why: out(why, "why")?, how: Out::new(how) },
                handle(request, "request")?,
            )
        };
        let done = request.inner.wait(crate::timeout(timeout_ns, "timeout")?)?;
        said_as.put(Some(done));
        Ok(())
    })
}

/// Destroys the request (the change goes on); null does nothing.
#[no_mangle]
pub unsafe extern "C" fn crom_mode_request_destroy(request: *mut crom_mode_request_t) {
    if !request.is_null() {
        // SAFETY: a non-null handle came from Box::into_raw in this library and is destroyed once.
        let owned = unsafe { Box::from_raw(request) };
        let _ = catch_unwind(AssertUnwindSafe(move || drop(owned)));
    }
}
