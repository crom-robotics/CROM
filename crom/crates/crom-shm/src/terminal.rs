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
//! echo, its size, and waiting for a key with a limit. The unsafe calls stay here.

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
        // SAFETY: termios is plain data; tcgetattr fills it before it is used.
        let mut saved: libc::termios = unsafe { std::mem::zeroed() };
        // SAFETY: descriptor 0 belongs to this process and `saved` is valid for the call.
        if unsafe { libc::tcgetattr(0, &mut saved) } != 0 {
            return Err(std::io::Error::last_os_error());
        }
        let mut raw = saved;
        raw.c_lflag &= !(libc::ICANON | libc::ECHO);
        raw.c_cc[libc::VMIN] = 0;
        raw.c_cc[libc::VTIME] = 0;
        // SAFETY: as above, with a termios made from the one the terminal gave.
        if unsafe { libc::tcsetattr(0, libc::TCSANOW, &raw) } != 0 {
            return Err(std::io::Error::last_os_error());
        }
        Ok(RawMode { saved })
    }
}

impl Drop for RawMode {
    fn drop(&mut self) {
        // SAFETY: restores what tcgetattr gave, on the same descriptor.
        unsafe { libc::tcsetattr(0, libc::TCSANOW, &self.saved) };
    }
}

/// Columns and rows of the terminal of standard output, if it is one.
pub fn size() -> Option<(usize, usize)> {
    // SAFETY: winsize is plain data, filled by the ioctl or left alone.
    let mut ws: libc::winsize = unsafe { std::mem::zeroed() };
    // SAFETY: descriptor 1 belongs to this process and `ws` is valid for the call.
    let ok = unsafe { libc::ioctl(1, libc::TIOCGWINSZ, &mut ws) } == 0;
    (ok && ws.ws_col > 0 && ws.ws_row > 0).then(|| (usize::from(ws.ws_col), usize::from(ws.ws_row)))
}

/// What was typed on standard input, waiting for it at most `wait`; empty if nothing was.
pub fn read_keys(wait: Duration) -> Vec<u8> {
    let mut poll = libc::pollfd { fd: 0, events: libc::POLLIN, revents: 0 };
    let ms = i32::try_from(wait.as_millis()).unwrap_or(i32::MAX);
    // SAFETY: one pollfd, valid for the call.
    if unsafe { libc::poll(&mut poll, 1, ms) } <= 0 {
        return Vec::new();
    }
    let mut buf = [0u8; 64];
    std::io::stdin().read(&mut buf).map_or_else(|_| Vec::new(), |n| buf[..n].to_vec())
}
