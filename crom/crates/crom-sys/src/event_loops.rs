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

//! Event loops (1.14, D-178): a thread of a run for code that waits for events from outside
//! CROM, such as the executor of a ROS 2 client library.

use crate::{argument, crom_component_t, crom_status_t, guard, out, shared, text};
use std::ffi::{c_char, c_void};
use std::sync::PoisonError;

/// The code of an event loop: waits for events until it is asked to stop; false if it failed.
pub type crom_serve_fn = unsafe extern "C" fn(user: *mut c_void) -> bool;
/// Asks an event loop to stop; may be called more than once, from another thread.
pub type crom_stop_fn = unsafe extern "C" fn(user: *mut c_void);

/// An event loop kept by its component until a run takes it.
pub struct crom_event_loop_t {
    kept: crom::KeptEventLoop,
}

impl Drop for crom_event_loop_t {
    fn drop(&mut self) {
        // Destroyed before a run took it: its code is never called.
        drop(self.kept.lock().unwrap_or_else(PoisonError::into_inner).take());
    }
}

// The caller's code and what it is given.
#[derive(Clone, Copy)]
struct Code {
    serve: crom_serve_fn,
    stop: crom_stop_fn,
    user: *mut c_void,
}

// SAFETY: the header says both functions may be called from threads of CROM, the stop
// while the serve runs, with `user` alive until the run that takes the loop ends.
unsafe impl Send for Code {}
// SAFETY: as above: the stop is called from another thread than the serve.
unsafe impl Sync for Code {}

/// Makes an event loop of `component` (NULL: the component of the process) called `name`,
/// shown by `crom ps` with `role`: the next run of the component calls `serve(user)` in a
/// thread of its own; when the run ends, `stop(user)` is called, and again every 20 ms
/// until `serve` returns. `serve` returning ends the run (with an error if it returned
/// false). It follows no life cycle.
#[no_mangle]
pub unsafe extern "C" fn crom_event_loop_create(
    component: *mut crom_component_t,
    name: *const c_char,
    role: *const c_char,
    serve: Option<crom_serve_fn>,
    stop: Option<crom_stop_fn>,
    user: *mut c_void,
    created: *mut *mut crom_event_loop_t,
) -> crom_status_t {
    guard(|| {
        // SAFETY: the header's contract: a handle made by this library or NULL, two
        // NUL-terminated texts and a writable `created`.
        let (mut created, component, name, role) = unsafe {
            (
                out(created, "event loop")?,
                if component.is_null() { crate::process()? } else { shared(component, "component")? },
                text(name, "name")?,
                text(role, "role")?,
            )
        };
        let (Some(serve), Some(stop)) = (serve, stop) else {
            return Err(argument("an event loop needs its serve and its stop"));
        };
        let code = Code { serve, stop, user };
        let kept = component.locked().event_loop(
            name,
            role,
            move || {
                let code = code;
                // SAFETY: the caller's code, given what it asked for.
                if unsafe { (code.serve)(code.user) } {
                    Ok(())
                } else {
                    Err(crom::Error::Argument("its code failed".into()))
                }
            },
            move || {
                let code = code;
                // SAFETY: the caller's code, given what it asked for.
                unsafe { (code.stop)(code.user) }
            },
        )?;
        created.put(Box::into_raw(Box::new(crom_event_loop_t { kept })));
        Ok(())
    })
}

/// Destroys an event loop: one a run did not take yet is no longer run.
#[no_mangle]
pub unsafe extern "C" fn crom_event_loop_destroy(event_loop: *mut crom_event_loop_t) {
    if !event_loop.is_null() {
        // SAFETY: a non-null handle was created by crom_event_loop_create and is not used again.
        drop(unsafe { Box::from_raw(event_loop) });
    }
}
