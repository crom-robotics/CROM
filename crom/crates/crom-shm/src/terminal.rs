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

//! The terminal, for the tools that draw on it (`crom graph`): keys one at a time without
//! echo, its size, and waiting for a key with a limit.

use std::io::Read;
use std::time::Duration;

/// The terminal of standard input in raw mode (no line editing, no echo; Ctrl-C still
/// signals) for as long as it lives; it is given back as it was when dropped.
pub struct RawMode {
    saved: libc::termios,
}

impl RawMode {
    /// Raw mode, or an error if standard input is not a terminal.
    pub fn enter() -> std::io::Result<Self> {
        let saved = crate::sys::tcgetattr(0)?;
        let mut raw = saved;
        raw.c_lflag &= !(libc::ICANON | libc::ECHO);
        raw.c_cc[libc::VMIN] = 0;
        raw.c_cc[libc::VTIME] = 0;
        crate::sys::tcsetattr(0, &raw)?;
        Ok(RawMode { saved })
    }
}

impl Drop for RawMode {
    fn drop(&mut self) {
        // Nothing to do if it fails: the terminal is left as the program leaves it.
        let _ = crate::sys::tcsetattr(0, &self.saved);
    }
}

/// Columns and rows of the terminal of standard output, if it is one.
pub fn size() -> Option<(usize, usize)> {
    let (columns, rows) = crate::sys::window_size(1)?;
    (columns > 0 && rows > 0).then(|| (usize::from(columns), usize::from(rows)))
}

/// What was typed on standard input, waiting for it at most `wait`; empty if nothing was.
pub fn read_keys(wait: Duration) -> Vec<u8> {
    let mut poll = libc::pollfd { fd: 0, events: libc::POLLIN, revents: 0 };
    let ms = i32::try_from(wait.as_millis()).unwrap_or(i32::MAX);
    if crate::sys::poll(std::slice::from_mut(&mut poll), ms).unwrap_or(0) == 0 {
        return Vec::new();
    }
    let mut buf = [0u8; 64];
    std::io::stdin().read(&mut buf).map_or_else(|_| Vec::new(), |n| buf[..n].to_vec())
}
