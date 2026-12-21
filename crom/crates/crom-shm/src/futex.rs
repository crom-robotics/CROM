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
    match crate::sys::futex_wait(word, expected, timeout.min(MAX_SLEEP)) {
        Ok(()) => Ok(()),
        // Word changed before sleeping, signal, or timeout: all "look again".
        Err(e) if matches!(e.raw_os_error(), Some(libc::EAGAIN | libc::EINTR | libc::ETIMEDOUT)) => Ok(()),
        Err(e) => Err(e),
    }
}

/// Wakes every thread of any process sleeping on `word`. Returns how many woke.
pub(crate) fn wake_all(word: &AtomicU32) -> usize {
    crate::sys::futex_wake(word, i32::MAX).unwrap_or(0)
}

/// Most words one [`wait_many`] call accepts (a kernel limit).
pub(crate) const WAIT_MANY_MAX: usize = 128;

// Whether futex_waitv was refused once: not asked again in this process.
static NO_WAIT_MANY: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Blocks while every word holds its expected value, for at most `timeout`.
///
/// Like [`wait`] for several words at once: a wake-up on any of them ends the
/// sleep. Returns `Ok(false)` when the system cannot do it (older than Linux
/// 5.16, a container whose seccomp profile refuses it with EPERM, or more than
/// [`WAIT_MANY_MAX`] words): the caller must poll instead.
pub(crate) fn wait_many(words: &[(&AtomicU32, u32)], timeout: Duration) -> io::Result<bool> {
    use std::sync::atomic::Ordering::Relaxed;
    if words.is_empty() || words.len() > WAIT_MANY_MAX || NO_WAIT_MANY.load(Relaxed) {
        return Ok(false);
    }
    // This call takes an absolute deadline.
    let deadline = crate::sys::monotonic() + timeout.min(MAX_SLEEP);
    match crate::sys::futex_waitv(words, deadline) {
        Ok(()) => Ok(true),
        Err(e) if matches!(e.raw_os_error(), Some(libc::EAGAIN | libc::EINTR | libc::ETIMEDOUT)) => Ok(true),
        Err(e) if matches!(e.raw_os_error(), Some(libc::ENOSYS | libc::EPERM)) => {
            NO_WAIT_MANY.store(true, Relaxed);
            Ok(false)
        }
        Err(e) => Err(e),
    }
}
