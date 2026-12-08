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

//! Sleeping on a word of shared memory (Linux futex).
//!
//! Platform module: the only place that knows how a process blocks until a
//! word changes. The futex is not private (the word is shared between
//! processes) and waiting only needs read access to it, so readers can sleep
//! on a word of the writer segment they map read-only.

use std::io;
use std::sync::atomic::AtomicU32;
use std::time::Duration;

/// Longest single sleep; longer waits are split (keeps `tv_sec` in range everywhere).
const MAX_SLEEP: Duration = Duration::from_secs(3600);

/// Blocks while `*word == expected`, for at most `timeout`.
///
/// Returns `Ok(())` when woken, when the word already differs, on a signal, on
/// timeout or spuriously: the caller must check its condition and its clock
/// again. Only real failures of the call are errors.
pub(crate) fn wait(word: &AtomicU32, expected: u32, timeout: Duration) -> io::Result<()> {
    let timeout = timeout.min(MAX_SLEEP);
    let ts =
        libc::timespec { tv_sec: timeout.as_secs() as libc::time_t, tv_nsec: timeout.subsec_nanos() as libc::c_long };
    // SAFETY: `word` is a valid, aligned 32-bit word for the whole call and
    // `ts` a valid relative timeout; FUTEX_WAIT only reads both.
    let rc = unsafe {
        libc::syscall(
            libc::SYS_futex,
            word.as_ptr(),
            libc::FUTEX_WAIT,
            expected,
            &ts as *const libc::timespec,
            std::ptr::null::<u32>(),
            0u32,
        )
    };
    if rc == 0 {
        return Ok(());
    }
    let err = io::Error::last_os_error();
    match err.raw_os_error() {
        // Word changed before sleeping, signal, or timeout: all "look again".
        Some(libc::EAGAIN) | Some(libc::EINTR) | Some(libc::ETIMEDOUT) => Ok(()),
        _ => Err(err),
    }
}

/// Wakes every thread of any process sleeping on `word`. Returns how many woke.
pub(crate) fn wake_all(word: &AtomicU32) -> usize {
    // SAFETY: `word` is a valid, aligned 32-bit word; FUTEX_WAKE does not access it.
    let rc = unsafe {
        libc::syscall(
            libc::SYS_futex,
            word.as_ptr(),
            libc::FUTEX_WAKE,
            i32::MAX,
            std::ptr::null::<libc::timespec>(),
            std::ptr::null::<u32>(),
            0u32,
        )
    };
    usize::try_from(rc).unwrap_or(0)
}

/// Most words one [`wait_many`] call accepts (a kernel limit).
pub(crate) const WAIT_MANY_MAX: usize = 128;

// One entry of futex_waitv(2).
#[repr(C)]
struct WaitV {
    val: u64,
    uaddr: u64,
    flags: u32,
    reserved: u32,
}

// FUTEX_32: the word is 32 bits wide (and shared between processes: no private flag).
const WAITV_U32: u32 = 2;

/// Blocks while every word holds its expected value, for at most `timeout`.
///
/// Like [`wait`] for several words at once: a wake-up on any of them ends the
/// sleep. Returns `Ok(false)` when the kernel cannot do it (older than Linux
/// 5.16, or more than [`WAIT_MANY_MAX`] words): the caller must poll instead.
pub(crate) fn wait_many(words: &[(&AtomicU32, u32)], timeout: Duration) -> io::Result<bool> {
    if words.is_empty() || words.len() > WAIT_MANY_MAX {
        return Ok(false);
    }
    let waiters: Vec<WaitV> = words
        .iter()
        .map(|(word, expected)| WaitV {
            val: u64::from(*expected),
            uaddr: word.as_ptr() as usize as u64,
            flags: WAITV_U32,
            reserved: 0,
        })
        .collect();
    // This call takes an absolute deadline.
    let timeout = timeout.min(MAX_SLEEP);
    let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    // SAFETY: ts is a valid out pointer; CLOCK_MONOTONIC always exists.
    unsafe {
        libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts);
    }
    ts.tv_sec += timeout.as_secs() as libc::time_t;
    ts.tv_nsec += timeout.subsec_nanos() as libc::c_long;
    if ts.tv_nsec >= 1_000_000_000 {
        ts.tv_sec += 1;
        ts.tv_nsec -= 1_000_000_000;
    }
    // SAFETY: `waiters` describes valid, aligned 32-bit words that outlive the
    // call, and `ts` is a valid deadline; the kernel only reads them.
    let rc = unsafe {
        libc::syscall(
            libc::SYS_futex_waitv,
            waiters.as_ptr(),
            waiters.len() as libc::c_uint,
            0 as libc::c_uint,
            &ts as *const libc::timespec,
            libc::CLOCK_MONOTONIC,
        )
    };
    if rc >= 0 {
        return Ok(true);
    }
    let err = io::Error::last_os_error();
    match err.raw_os_error() {
        Some(libc::EAGAIN) | Some(libc::EINTR) | Some(libc::ETIMEDOUT) => Ok(true),
        Some(libc::ENOSYS) => Ok(false),
        _ => Err(err),
    }
}
