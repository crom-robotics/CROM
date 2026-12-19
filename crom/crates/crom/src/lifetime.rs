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

//! Starting and stopping a program, as in ROS 2 (D-129): [`init`] takes Ctrl-C and SIGTERM,
//! [`ok`] says whether to go on, [`shutdown`] asks to stop, and [`why`] says what stopped it.
//!
//! ```no_run
//! crom::init();
//! while crom::ok() {
//!     // ... work, then wait: every wait of CROM wakes when a stop is asked
//! }
//! println!("stopped: {}", crom::why().map(|w| w.to_string()).unwrap_or_default());
//! ```
//!
//! The first signal asks for an orderly stop; a second one ends the process at once.

use crom_shm::shutdown::{self as flag, Cause};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, PoisonError};

static TAKEN: AtomicBool = AtomicBool::new(false);
static ARGUMENTS: Mutex<Option<Vec<String>>> = Mutex::new(None);

/// What stopped the program: the first cause, kept.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Why {
    /// A signal: SIGINT (Ctrl-C) or SIGTERM (`crom deploy stop`, systemd, `kill`).
    Signal(i32),
    /// The program asked, with [`shutdown`], saying this.
    Requested(String),
}

impl std::fmt::Display for Why {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Why::Signal(SIGINT) => f.write_str("SIGINT (Ctrl-C)"),
            Why::Signal(SIGTERM) => f.write_str("SIGTERM"),
            Why::Signal(n) => write!(f, "signal {n}"),
            Why::Requested(reason) if reason.is_empty() => f.write_str("asked by the program"),
            Why::Requested(reason) => write!(f, "asked by the program: {reason}"),
        }
    }
}

// The numbers of Linux.
const SIGINT: i32 = 2;
const SIGTERM: i32 = 15;

/// Takes SIGINT and SIGTERM for an orderly stop, with the command line of the process as
/// the one of its components. Optional ([`ok`] does it on first use) and may be called
/// again.
pub fn init() {
    take_signals(true);
}

/// The same, with `arguments` as the command line of the components made without one
/// (`--ros-args -r ...`, `-p name:=value`): for a program whose own arguments are not
/// those of the process.
pub fn init_with<A: Into<String>>(arguments: impl IntoIterator<Item = A>) {
    *ARGUMENTS.lock().unwrap_or_else(PoisonError::into_inner) = Some(arguments.into_iter().map(Into::into).collect());
    take_signals(true);
}

/// Whether to go on: no stop was asked (no signal, no [`shutdown`]). One atomic load; the
/// first call takes the signals if [`init`] did not.
pub fn ok() -> bool {
    if !TAKEN.load(Ordering::Relaxed) {
        take_signals(false);
    }
    !flag::requested()
}

/// Asks the program to stop, saying why: [`ok`] turns false, every wait of CROM wakes, and
/// [`why`] tells `reason` (unless something asked first).
pub fn shutdown(reason: &str) {
    flag::request_because(reason);
}

/// What stopped the program, if something did.
pub fn why() -> Option<Why> {
    flag::cause().map(|c| match c {
        Cause::Signal(n) => Why::Signal(n),
        Cause::Requested(reason) => Why::Requested(reason),
    })
}

/// The command line given to [`init_with`], or that of the process.
pub(crate) fn arguments() -> Vec<String> {
    ARGUMENTS.lock().unwrap_or_else(PoisonError::into_inner).clone().unwrap_or_else(|| std::env::args().collect())
}

/// Forgets a stop and its cause: for tests, and a program that handled it and goes on.
#[doc(hidden)]
pub fn clear() {
    flag::clear();
}

// `again`: take them even if taken before (init: after a first signal, or after a language
// took them back); otherwise only the first time (ok).
fn take_signals(again: bool) {
    if TAKEN.swap(true, Ordering::SeqCst) && !again {
        return;
    }
    if let Err(e) = flag::install() {
        TAKEN.store(false, Ordering::SeqCst);
        eprintln!("crom: cannot take SIGINT and SIGTERM: {e}");
    }
}
