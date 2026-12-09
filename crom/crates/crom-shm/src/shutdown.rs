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

use std::sync::atomic::{AtomicBool, Ordering};

static REQUESTED: AtomicBool = AtomicBool::new(false);

extern "C" fn on_signal(_signal: libc::c_int) {
    // Only an atomic store: nothing else is safe inside a signal handler.
    REQUESTED.store(true, Ordering::SeqCst);
}

/// Makes SIGINT and SIGTERM request a shutdown instead of killing the process.
///
/// The first signal sets the flag read by [`requested`]; the handler then
/// removes itself, so a second signal terminates the process as usual. May be
/// called any number of times.
pub fn install() -> std::io::Result<()> {
    for signal in [libc::SIGINT, libc::SIGTERM] {
        // SAFETY: the struct is fully initialized before use, the handler only
        // stores to an atomic, and the pointers passed are valid for the call.
        let failed = unsafe {
            let mut action: libc::sigaction = std::mem::zeroed();
            action.sa_sigaction = on_signal as extern "C" fn(libc::c_int) as usize;
            action.sa_flags = libc::SA_RESETHAND;
            libc::sigemptyset(&mut action.sa_mask);
            libc::sigaction(signal, &action, std::ptr::null_mut()) != 0
        };
        if failed {
            return Err(std::io::Error::last_os_error());
        }
    }
    Ok(())
}

/// Whether a shutdown was requested, by a signal or by [`request`].
pub fn requested() -> bool {
    REQUESTED.load(Ordering::SeqCst)
}

/// Requests a shutdown from the program itself.
pub fn request() {
    REQUESTED.store(true, Ordering::SeqCst);
}

/// Forgets a request, for a program that handled it and goes on.
pub fn clear() {
    REQUESTED.store(false, Ordering::SeqCst);
}

/// Asks process `pid` for an orderly shutdown (SIGTERM), or ends it at once (`now`: SIGKILL).
pub fn ask(pid: u32, now: bool) -> std::io::Result<()> {
    let pid = libc::pid_t::try_from(pid).map_err(|_| std::io::Error::from(std::io::ErrorKind::InvalidInput))?;
    if pid <= 0 {
        return Err(std::io::Error::from(std::io::ErrorKind::InvalidInput));
    }
    let signal = if now { libc::SIGKILL } else { libc::SIGTERM };
    // SAFETY: kill takes plain integers; a positive pid names a single process.
    if unsafe { libc::kill(pid, signal) } == 0 {
        Ok(())
    } else {
        Err(std::io::Error::last_os_error())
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
    // SAFETY: kill takes plain integers; a negative pid names one process group.
    if unsafe { libc::kill(-pgid, libc::SIGKILL) } == 0 {
        return Ok(());
    }
    match std::io::Error::last_os_error() {
        e if e.raw_os_error() == Some(libc::ESRCH) => Ok(()),
        e => Err(e),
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
        // After the name in parentheses (which may hold anything): state, parent, group.
        let Some((_, rest)) = stat.rsplit_once(") ") else { continue };
        let mut fields = rest.split_whitespace();
        let (state, _, group) = (fields.next(), fields.next(), fields.next());
        if group.and_then(|g| g.parse::<u32>().ok()) == Some(pgid) && state != Some("Z") {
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
    // SAFETY: _exit takes a plain integer and does not return.
    unsafe { libc::_exit(code) }
}
