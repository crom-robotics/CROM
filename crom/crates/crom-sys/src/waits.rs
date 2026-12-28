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

//! The waits of a program that must never wait inside a call (Node), each in a thread of
//! CROM of its own (crom::waits), with a socket rung when one says something (1.14).

use crate::{
    argument, crom_action_client_ask, crom_action_client_t, crom_action_client_wait, crom_asked_t, crom_asked_wait,
    crom_client_ask, crom_client_t, crom_client_wait, crom_in_t, crom_in_wait, crom_mode_request_t,
    crom_mode_request_wait, crom_rate_sleep, crom_rate_t, crom_server_t, crom_server_wait, crom_status_t,
    crom_string_free, guard, out, shared, Fail,
};
use crom::waits::{News, Waits};
use std::ffi::{c_char, c_void, CStr, CString};
use std::sync::{Mutex, PoisonError};

/// `crom_in_wait` (`code`: whether something new came).
pub const CROM_WAIT_IN: i32 = 1;
/// `crom_server_wait` (`code`: whether a request is pending).
pub const CROM_WAIT_SERVER: i32 = 2;
/// `crom_client_wait` (`code`: whether an answer arrived).
pub const CROM_WAIT_CLIENT: i32 = 3;
/// `crom_client_ask` with `data` as the request (`data` of the end: the answer).
pub const CROM_WAIT_CLIENT_ASK: i32 = 4;
/// `crom_action_client_wait` (`code`: whether something happened to the goal).
pub const CROM_WAIT_ACTION_CLIENT: i32 = 5;
/// `crom_action_client_ask` with `data` as the goal: each news is said (`last` false, `data`
/// the feedback), then the end (`code` the goal's status, `data` the result).
pub const CROM_WAIT_ACTION_ASK: i32 = 6;
/// `crom_rate_sleep` (no timeout: its next tick).
pub const CROM_WAIT_RATE: i32 = 7;
/// `crom_mode_request_wait` (`code` the phase, `how`, `now`, `why`).
pub const CROM_WAIT_MODE_REQUEST: i32 = 8;
/// `crom_asked_wait` (`code` the phase, `how`, `why`).
pub const CROM_WAIT_ASKED: i32 = 9;

// What a wait said.
#[derive(Default)]
struct Told {
    status: crom_status_t,
    code: i32,
    how: i32,
    data: Vec<u8>,
    now: Option<String>,
    why: Option<String>,
    error: Option<String>,
}

/// The waits of a program (1.14): see crom_waits_create.
pub struct crom_waits_t {
    inner: Waits<Told>,
    // The bytes of what was taken last, lent until the next take.
    lent: Mutex<Vec<u8>>,
}

// A text of the library, taken and freed.
unsafe fn taken(text: *mut c_char) -> Option<String> {
    if text.is_null() {
        return None;
    }
    // SAFETY: a non-null text made by this library, freed once here.
    unsafe {
        let owned = CStr::from_ptr(text).to_string_lossy().into_owned();
        crom_string_free(text);
        Some(owned)
    }
}

// Bytes the library lent, copied.
unsafe fn copied(data: *const u8, len: usize) -> Vec<u8> {
    if data.is_null() || len == 0 {
        return Vec::new();
    }
    // SAFETY: the library lent `len` bytes at `data`, valid until its next call on the handle.
    unsafe { std::slice::from_raw_parts(data, len) }.to_vec()
}

// A news of a goal, told as it comes.
unsafe extern "C" fn on_news(data: *const u8, len: usize, user: *mut c_void) {
    // SAFETY: `user` is the News of the wait that asks, alive while the ask lasts.
    let news = unsafe { &*(user as *const News<Told>) };
    // SAFETY: the library lends `len` bytes at `data` for this call.
    news.tell(Told { data: unsafe { copied(data, len) }, ..Told::default() });
}

// Runs the wait of `kind` on `handle`: in a thread of CROM, never in the caller's.
unsafe fn run(kind: i32, handle: usize, timeout_ns: i64, data: &[u8], news: &News<Told>) -> Told {
    let mut told = Told::default();
    let mut flag = false;
    let mut error: *mut c_char = std::ptr::null_mut();
    // SAFETY: `handle` is a live handle of the kind `kind` says, kept alive and unused by the
    // caller until this wait ends (the header says so); outputs are local.
    unsafe {
        told.status = match kind {
            CROM_WAIT_IN => crom_in_wait(handle as *mut crom_in_t, timeout_ns, &mut flag),
            CROM_WAIT_SERVER => crom_server_wait(handle as *mut crom_server_t, timeout_ns, &mut flag),
            CROM_WAIT_CLIENT => crom_client_wait(handle as *mut crom_client_t, timeout_ns, &mut flag),
            CROM_WAIT_ACTION_CLIENT => {
                crom_action_client_wait(handle as *mut crom_action_client_t, timeout_ns, &mut flag)
            }
            CROM_WAIT_CLIENT_ASK => {
                let (mut answer, mut len) = (std::ptr::null(), 0usize);
                let status = crom_client_ask(
                    handle as *mut crom_client_t,
                    data.as_ptr(),
                    data.len(),
                    timeout_ns,
                    &mut answer,
                    &mut len,
                    &mut error,
                );
                told.data = copied(answer, len);
                status
            }
            CROM_WAIT_ACTION_ASK => {
                let (mut result, mut len) = (std::ptr::null(), 0usize);
                let user = news as *const News<Told> as *mut c_void;
                let status = crom_action_client_ask(
                    handle as *mut crom_action_client_t,
                    data.as_ptr(),
                    data.len(),
                    timeout_ns,
                    Some(on_news),
                    user,
                    &mut told.code,
                    &mut result,
                    &mut len,
                    &mut error,
                );
                told.data = copied(result, len);
                status
            }
            CROM_WAIT_RATE => crom_rate_sleep(handle as *mut crom_rate_t),
            CROM_WAIT_MODE_REQUEST => {
                let (mut now, mut why) = (std::ptr::null_mut(), std::ptr::null_mut());
                let status = crom_mode_request_wait(
                    handle as *mut crom_mode_request_t,
                    timeout_ns,
                    &mut told.code,
                    &mut now,
                    &mut why,
                    &mut told.how,
                    &mut error,
                );
                told.now = taken(now);
                told.why = taken(why);
                status
            }
            _ => {
                let mut why = std::ptr::null_mut();
                let status = crom_asked_wait(
                    handle as *const crom_asked_t,
                    timeout_ns,
                    &mut told.code,
                    &mut told.how,
                    &mut why,
                    &mut error,
                );
                told.why = taken(why);
                status
            }
        };
        if matches!(kind, CROM_WAIT_IN | CROM_WAIT_SERVER | CROM_WAIT_CLIENT | CROM_WAIT_ACTION_CLIENT) {
            told.code = i32::from(flag);
            if told.status != crate::CROM_OK {
                told.error = Some(CStr::from_ptr(crate::crom_last_error()).to_string_lossy().into_owned());
            }
        } else if kind == CROM_WAIT_RATE {
            if told.status != crate::CROM_OK {
                told.error = Some(CStr::from_ptr(crate::crom_last_error()).to_string_lossy().into_owned());
            }
        } else {
            told.error = taken(error);
        }
    }
    told
}

/// Makes the waits of a program and gives the socket rung when one of them says something
/// (1.14): `fd`, given to the caller, who closes it after crom_waits_destroy.
#[no_mangle]
pub unsafe extern "C" fn crom_waits_create(waits: *mut *mut crom_waits_t, fd: *mut i32) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: writable `waits` and `fd`.
        let (mut made, mut fd) = unsafe { (out(waits, "waits")?, out(fd, "fd")?) };
        let inner = Waits::new()?;
        fd.put(std::os::fd::IntoRawFd::into_raw_fd(inner.watch()?));
        made.put(Box::into_raw(Box::new(crom_waits_t { inner, lent: Mutex::new(Vec::new()) })));
        Ok(())
    })
}

/// Starts a wait of `kind` (`CROM_WAIT_*`) on `handle` in a thread of CROM of its own and
/// gives its `token` at once (1.14); `data` (`len` bytes, copied) is the request of an ask.
/// The handle is kept alive and not used otherwise until the wait ends.
#[no_mangle]
pub unsafe extern "C" fn crom_wait_start(
    waits: *const crom_waits_t,
    kind: i32,
    handle: *mut c_void,
    timeout_ns: i64,
    data: *const u8,
    len: usize,
    token: *mut u64,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library, `len` readable bytes
        // at `data` if not null, a writable `token`.
        let (waits, mut token, data) = unsafe {
            if data.is_null() && len != 0 {
                return Err(argument("data is null"));
            }
            (shared(waits, "waits")?, out(token, "token")?, copied(data, len))
        };
        if !(CROM_WAIT_IN..=CROM_WAIT_ASKED).contains(&kind) {
            return Err(argument(&format!("{kind} is not a kind of wait")));
        }
        if handle.is_null() {
            return Err(argument("handle is null"));
        }
        if timeout_ns < 0 && timeout_ns != crate::CROM_WAIT_FOREVER {
            return Err(argument("timeout cannot be negative"));
        }
        let handle = handle as usize;
        // SAFETY: as above: what the caller keeps alive for the wait.
        let started = waits.inner.start(move |news| unsafe { run(kind, handle, timeout_ns, &data, news) })?;
        token.put(started);
        Ok(())
    })
}

/// What a wait said, oldest first, never waiting (1.14): `taken` false when nothing is left.
/// `last` false for news (a goal's feedback in `data`); its end otherwise, with `status` (of
/// the wait), `code` (whether it happened, a goal's status or a phase), `how`, `data` (an
/// answer or a result, lent until the next take), and the texts `now`, `why` and `error`,
/// which the caller frees (crom_string_free). Each output may be NULL.
#[no_mangle]
pub unsafe extern "C" fn crom_wait_take(
    waits: *const crom_waits_t,
    token: *mut u64,
    last: *mut bool,
    status: *mut i32,
    code: *mut i32,
    how: *mut i32,
    data: *mut *const u8,
    len: *mut usize,
    now: *mut *mut c_char,
    why: *mut *mut c_char,
    error: *mut *mut c_char,
    taken_out: *mut bool,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and outputs that are
        // writable where not null, `taken_out` always.
        unsafe {
            let waits = shared(waits, "waits")?;
            let mut taken_out = out(taken_out, "taken")?;
            let Some(said) = waits.inner.take() else {
                taken_out.put(false);
                return Ok(());
            };
            let text = |t: Option<String>| -> *mut c_char {
                t.and_then(|t| CString::new(t.replace('\0', " ")).ok()).map_or(std::ptr::null_mut(), CString::into_raw)
            };
            let mut lent = waits.lent.lock().unwrap_or_else(PoisonError::into_inner);
            *lent = said.value.data;
            let put = |p: *mut i32, v: i32| {
                if !p.is_null() {
                    *p = v;
                }
            };
            if !token.is_null() {
                *token = said.token;
            }
            if !last.is_null() {
                *last = said.last;
            }
            put(status, said.value.status);
            put(code, said.value.code);
            put(how, said.value.how);
            if !data.is_null() {
                *data = lent.as_ptr();
            }
            if !len.is_null() {
                *len = lent.len();
            }
            for (to, t) in [(now, said.value.now), (why, said.value.why), (error, said.value.error)] {
                if !to.is_null() {
                    *to = text(t);
                }
            }
            taken_out.put(true);
            Ok::<(), Fail>(())
        }
    })
}

/// Destroys the waits once none is running (crom_waits_running says 0).
#[no_mangle]
pub unsafe extern "C" fn crom_waits_destroy(waits: *mut crom_waits_t) {
    if !waits.is_null() {
        // SAFETY: a non-null handle made by crom_waits_create and not used again.
        drop(unsafe { Box::from_raw(waits) });
    }
}

/// How many waits have not ended.
#[no_mangle]
pub unsafe extern "C" fn crom_waits_running(waits: *const crom_waits_t, running: *mut usize) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library and a writable `running`.
        let (waits, mut running) = unsafe { (shared(waits, "waits")?, out(running, "running")?) };
        running.put(waits.inner.running());
        Ok(())
    })
}
