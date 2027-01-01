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

//! Orderly shutdown: SIGINT and SIGTERM become a flag that loops look at.

use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicU64, Ordering};
use std::sync::{Mutex, PoisonError};
use std::time::Duration;

static REQUESTED: AtomicBool = AtomicBool::new(false);
// Rung with every request, for [`wait`].
static BELL: AtomicU32 = AtomicU32::new(0);
// The first cause, kept: 0 none, a signal number, or REQUEST.
static CAUSE: AtomicI32 = AtomicI32::new(0);
const REQUEST: i32 = -1;
// What the program said when it asked (D-129).
static REASON: Mutex<String> = Mutex::new(String::new());

/// Why a shutdown was requested: the first cause, kept.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Cause {
    /// A signal: SIGINT (Ctrl-C) or SIGTERM.
    Signal(i32),
    /// The program asked, with what it said.
    Requested(String),
}

// When the first signal came (monotonic, ns): 0 none.
static FIRST_SIGNAL_NS: AtomicU64 = AtomicU64::new(0);
// Signals this close to the first are the same request: a terminal gives Ctrl-C to the whole
// group and `ros2 run` passes it on to its child again, and so does systemd stopping a unit.
const SAME_REQUEST: Duration = Duration::from_millis(500);

extern "C" fn on_signal(signal: libc::c_int) {
    // Atomics, the clock (vDSO), sigaction, kill and a futex wake: all safe in a handler.
    let now = u64::try_from(crate::sys::monotonic().as_nanos()).unwrap_or(u64::MAX).max(1);
    let first = match FIRST_SIGNAL_NS.compare_exchange(0, now, Ordering::SeqCst, Ordering::SeqCst) {
        Ok(_) => now,
        Err(first) => first,
    };
    if u128::from(now.saturating_sub(first)) >= SAME_REQUEST.as_nanos() {
        // Asked again: it ends as usual (the handler left as this one came), once this returns.
        if let Ok(me) = libc::pid_t::try_from(std::process::id()) {
            let _ = crate::sys::kill(me, signal);
        }
        return;
    }
    // Taken once by the system: taken again, for the echoes of this request.
    let _ = crate::sys::on_signal_once(signal, on_signal);
    let _ = CAUSE.compare_exchange(0, signal, Ordering::SeqCst, Ordering::SeqCst);
    REQUESTED.store(true, Ordering::SeqCst);
    BELL.fetch_add(1, Ordering::SeqCst);
    crate::futex::wake_all(&BELL);
}

/// Blocks until a shutdown is requested or `timeout` passes; whether one was requested.
/// What a main thread sleeps in when it has nothing else to do (D-96).
pub fn wait(timeout: Duration) -> bool {
    let deadline = std::time::Instant::now() + timeout;
    loop {
        let seen = BELL.load(Ordering::SeqCst);
        if requested() {
            return true;
        }
        let left = deadline.saturating_duration_since(std::time::Instant::now());
        if left.is_zero() {
            return false;
        }
        if crate::futex::wait(&BELL, seen, left).is_err() {
            std::thread::sleep(left.min(Duration::from_millis(10)));
        }
    }
}

/// Makes SIGINT and SIGTERM request a shutdown instead of killing the process.
///
/// The first signal sets the flag read by [`requested`]. Those that come within
/// [`SAME_REQUEST`] of it are the same request, given twice (a terminal and `ros2 run`,
/// systemd): a later one terminates the process as usual. May be called any number of times.
pub fn install() -> std::io::Result<()> {
    // The handler only stores to an atomic: what is safe inside a signal handler.
    for signal in [libc::SIGINT, libc::SIGTERM] {
        crate::sys::on_signal_once(signal, on_signal)?;
    }
    Ok(())
}

/// Whether a shutdown was requested, by a signal or by [`request`].
pub fn requested() -> bool {
    REQUESTED.load(Ordering::SeqCst)
}

/// Requests a shutdown from the program itself.
pub fn request() {
    request_because("");
}

/// Requests a shutdown from the program itself, saying why. The first cause is kept.
pub fn request_because(reason: &str) {
    // Held across the swap: whoever reads REQUEST finds the reason written.
    let mut said = REASON.lock().unwrap_or_else(PoisonError::into_inner);
    if CAUSE.compare_exchange(0, REQUEST, Ordering::SeqCst, Ordering::SeqCst).is_ok() {
        *said = reason.to_string();
    }
    drop(said);
    REQUESTED.store(true, Ordering::SeqCst);
    BELL.fetch_add(1, Ordering::SeqCst);
    crate::futex::wake_all(&BELL);
}

/// The first cause of the shutdown, if one was requested.
pub fn cause() -> Option<Cause> {
    if !requested() {
        return None;
    }
    match CAUSE.load(Ordering::SeqCst) {
        0 => None,
        REQUEST => Some(Cause::Requested(REASON.lock().unwrap_or_else(PoisonError::into_inner).clone())),
        signal => Some(Cause::Signal(signal)),
    }
}

/// Forgets a request and its cause, for a program that handled it and goes on (and for tests).
pub fn clear() {
    REQUESTED.store(false, Ordering::SeqCst);
    CAUSE.store(0, Ordering::SeqCst);
    FIRST_SIGNAL_NS.store(0, Ordering::SeqCst);
    REASON.lock().unwrap_or_else(PoisonError::into_inner).clear();
}

/// Asks process `pid` for an orderly shutdown (SIGTERM), or ends it at once (`now`: SIGKILL).
pub fn ask(pid: u32, now: bool) -> std::io::Result<()> {
    let pid = libc::pid_t::try_from(pid).map_err(|_| std::io::Error::from(std::io::ErrorKind::InvalidInput))?;
    if pid <= 0 {
        return Err(std::io::Error::from(std::io::ErrorKind::InvalidInput));
    }
    let signal = if now { libc::SIGKILL } else { libc::SIGTERM };
    crate::sys::kill(pid, signal)
}

/// Asks `process` to end (SIGTERM) and waits up to `within` until it is gone, as the kernel
/// tells (a pidfd), never by looking again and again. `Ok(true)`: it is gone, or it was not
/// `process` any more (ended, its pid given to another), which is left alone. `Ok(false)`:
/// still running at the limit, or asked on a system without pidfds, where it is not waited for.
pub fn end(process: crate::Identity, within: Duration) -> std::io::Result<bool> {
    // With the pidfd held its pid goes to no other process: the one checked is the one asked.
    let pidfd = crate::sys::pidfd_open(process.pid);
    if !process.alive() {
        return Ok(true);
    }
    match ask(process.pid, false) {
        Err(e) if e.raw_os_error() == Some(libc::ESRCH) => return Ok(true),
        other => other?,
    }
    let Some(pidfd) = pidfd else { return Ok(false) };
    let deadline = crate::proc::monotonic_ns().saturating_add(u64::try_from(within.as_nanos()).unwrap_or(u64::MAX));
    loop {
        let left = deadline.saturating_sub(crate::proc::monotonic_ns()).div_ceil(1_000_000);
        let mut fds = [libc::pollfd { fd: std::os::fd::AsRawFd::as_raw_fd(&pidfd), events: libc::POLLIN, revents: 0 }];
        match crate::sys::poll(&mut fds, i32::try_from(left).unwrap_or(i32::MAX)) {
            Ok(ready) => return Ok(ready > 0),
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {}
            Err(e) => return Err(e),
        }
    }
}

/// Ends every process of the group `pgid` at once (SIGKILL): a command and whatever it
/// started. A group that is gone already is not an error.
pub fn kill_group(pgid: u32) -> std::io::Result<()> {
    let pgid = libc::pid_t::try_from(pgid).map_err(|_| std::io::Error::from(std::io::ErrorKind::InvalidInput))?;
    // Never 0 (our own group) or 1 (every process we may signal).
    if pgid <= 1 {
        return Err(std::io::Error::from(std::io::ErrorKind::InvalidInput));
    }
    // A negative pid names one process group.
    match crate::sys::kill(-pgid, libc::SIGKILL) {
        Err(e) if e.raw_os_error() != Some(libc::ESRCH) => Err(e),
        _ => Ok(()),
    }
}

/// Whether no process of the group `pgid` still runs. One that ended and was not collected
/// yet (a zombie) does not run: where nobody collects orphans (the first process of a
/// container), they stay so.
pub fn group_gone(pgid: u32) -> bool {
    if pgid <= 1 {
        return false;
    }
    let Ok(entries) = std::fs::read_dir("/proc") else { return false };
    for entry in entries.flatten() {
        let name = entry.file_name();
        let Some(pid) = name.to_str().filter(|n| n.bytes().all(|b| b.is_ascii_digit())) else { continue };
        let Ok(stat) = std::fs::read_to_string(format!("/proc/{pid}/stat")) else { continue };
        // A member that runs: a zombie or one exiting is gone (D-118: one way to say it).
        if crate::proc::group_of(&stat) == Some(pgid) {
            return false;
        }
    }
    true
}

/// Ends this process at once with `code`, from any thread: no exit handlers, no
/// destructors of the program, no buffers of the program flushed (flush what must be
/// written first). For a process whose other threads are in the middle of something
/// the program owns, where running its exit code could hang or crash.
pub fn exit_now(code: i32) -> ! {
    // Built to measure coverage (cargo llvm-cov says `--cfg coverage`): the profile of the
    // process is written by an exit handler, so the ordinary exit, or what ran is not counted.
    if cfg!(coverage) {
        std::process::exit(code);
    }
    crate::sys::exit_now(code)
}
