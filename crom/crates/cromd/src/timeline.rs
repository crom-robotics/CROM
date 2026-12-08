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

//! The clocks of who publishes from outside (D-28).
//!
//! A ROS 2 node stamps what it publishes with its own clock, which CROM does not rule: a
//! robot base whose clock is 1.4 s behind gives scans that look 1.4 s old and transforms
//! that TF cannot place. Every sample carries the time it was sent by that clock (in the
//! attachment of rmw_zenoh), and arrives at a time of this one: the least difference over
//! the last seconds is how far that clock is from this one, plus the shortest delay of the
//! network, as NTP does it.
//!
//! With it, what comes from outside is stamped with the time of this machine. And when the
//! headers of a publisher go by the clock that sent them (they are close to the time of
//! sending) and that clock is off by more than a little, the stamps of its headers are moved
//! to this machine's: by the same amount for all of them, so that what was 10 s before is
//! still 10 s before. A stamp at zero ("the latest" for TF) is never moved, nor are headers
//! that go by another clock (simulated time, a recording).

use std::collections::VecDeque;

/// How long the least delay is looked for: a change of the clock over there is followed
/// within this time.
pub const WINDOW_SECONDS: i64 = 10;
/// Off by more than this, the stamps of the headers are moved.
pub const MOVE_ABOVE_NS: i64 = 20_000_000;
/// Moved, they stop being moved when the clock is off by less than this.
pub const STOP_BELOW_NS: i64 = 10_000_000;
/// A header stamped closer than this to the time of sending goes by the clock that sent it.
pub const SAME_CLOCK_NS: i64 = 1_000_000_000;
/// Messages in a row that decide which clock the headers go by.
pub const SAME_CLOCK_RUN: u32 = 3;

/// What the clock of one publisher outside does, as seen from here.
#[derive(Debug, Clone, Default)]
pub struct SourceClock {
    // The least (arrival - sending) of each second, the last ones.
    minima: VecDeque<(i64, i64)>,
    // Whether its headers go by its clock: decided by runs of messages.
    headers_same: Option<bool>,
    run: (bool, u32),
    moving: bool,
}

/// What changed in what is done with the stamps of a publisher.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Change {
    /// Its stamps are moved from now on, by this many nanoseconds.
    Started(i64),
    /// They are not any more; its clock is this far now.
    Stopped(i64),
}

impl SourceClock {
    /// Takes a sample sent at `sent` by its clock and arrived at `arrival` by this one;
    /// returns how far its clock is from this one (add it to go from there to here).
    pub fn observe(&mut self, sent: i64, arrival: i64) -> i64 {
        let difference = arrival.saturating_sub(sent);
        let second = arrival.div_euclid(1_000_000_000);
        match self.minima.back_mut() {
            Some((s, least)) if *s == second => *least = (*least).min(difference),
            _ => self.minima.push_back((second, difference)),
        }
        while self.minima.front().is_some_and(|(s, _)| *s <= second - WINDOW_SECONDS) {
            self.minima.pop_front();
        }
        // A clock that jumped back keeps old seconds ahead: they are not of this window.
        while self.minima.front().is_some_and(|(s, _)| *s > second) {
            self.minima.pop_front();
        }
        self.offset().unwrap_or(difference)
    }

    /// How far its clock is from this one, if anything was seen.
    pub fn offset(&self) -> Option<i64> {
        self.minima.iter().map(|(_, least)| *least).min()
    }

    /// Whether the stamps of its headers are being moved.
    pub fn moving(&self) -> bool {
        self.moving
    }

    /// Whether its headers go by its clock, once it is known.
    pub fn headers_same_clock(&self) -> Option<bool> {
        self.headers_same
    }

    /// Takes the stamp of the first header of a sample sent at `sent` (`None` if it has no
    /// header, or it is zero) and decides whether stamps are moved; says what changed.
    pub fn judge(&mut self, header: Option<i64>, sent: i64) -> Option<Change> {
        if let Some(stamp) = header {
            let same = stamp.saturating_sub(sent).abs() < SAME_CLOCK_NS;
            if self.run.0 == same {
                self.run.1 = self.run.1.saturating_add(1);
            } else {
                self.run = (same, 1);
            }
            if self.run.1 >= SAME_CLOCK_RUN {
                self.headers_same = Some(same);
            }
        }
        let offset = self.offset()?;
        let off = offset.abs();
        let want =
            self.headers_same == Some(true) && if self.moving { off >= STOP_BELOW_NS } else { off > MOVE_ABOVE_NS };
        match (self.moving, want) {
            (false, true) => {
                self.moving = true;
                Some(Change::Started(offset))
            }
            (true, false) => {
                self.moving = false;
                Some(Change::Stopped(offset))
            }
            _ => None,
        }
    }
}

// The two numbers of a `builtin_interfaces/Time` at `at`, in the byte order of the message.
fn read_time(bytes: &[u8], at: usize, little: bool) -> Option<(i32, u32)> {
    let sec: [u8; 4] = bytes.get(at..at + 4)?.try_into().ok()?;
    let nanosec: [u8; 4] = bytes.get(at + 4..at + 8)?.try_into().ok()?;
    Some(if little {
        (i32::from_le_bytes(sec), u32::from_le_bytes(nanosec))
    } else {
        (i32::from_be_bytes(sec), u32::from_be_bytes(nanosec))
    })
}

fn little_endian(bytes: &[u8]) -> bool {
    bytes.get(1).is_some_and(|b| b & 1 == 1)
}

/// The stamp at `at` (a header found in `bytes`), in nanoseconds; `None` if it is zero,
/// not a valid time, or not there.
pub fn stamp_at(bytes: &[u8], at: usize) -> Option<i64> {
    let (sec, nanosec) = read_time(bytes, at, little_endian(bytes))?;
    if (sec == 0 && nanosec == 0) || nanosec >= 1_000_000_000 {
        return None;
    }
    Some(i64::from(sec) * 1_000_000_000 + i64::from(nanosec))
}

/// Moves the stamps at `at` by `shift` nanoseconds; a stamp at zero, one that is not a
/// valid time, or one that would not fit stays as it is. Returns how many were moved.
pub fn shift_stamps(bytes: &mut [u8], at: &[usize], shift: i64) -> usize {
    let little = little_endian(bytes);
    let mut moved = 0;
    for &offset in at {
        let Some(stamp) = stamp_at(bytes, offset) else { continue };
        let Some(new) = stamp.checked_add(shift).filter(|n| *n > 0) else { continue };
        let Ok(sec) = i32::try_from(new.div_euclid(1_000_000_000)) else { continue };
        let nanosec = new.rem_euclid(1_000_000_000) as u32;
        let (s, n) = if little {
            (sec.to_le_bytes(), nanosec.to_le_bytes())
        } else {
            (sec.to_be_bytes(), nanosec.to_be_bytes())
        };
        bytes[offset..offset + 4].copy_from_slice(&s);
        bytes[offset + 4..offset + 8].copy_from_slice(&n);
        moved += 1;
    }
    moved
}

/// How far a clock is, in words: "1440 ms behind", "3 ms ahead".
pub fn how_far(offset: i64) -> String {
    let ms = offset.abs() as f64 / 1e6;
    let amount = if ms >= 10.0 { format!("{ms:.0} ms") } else { format!("{ms:.1} ms") };
    // Positive: add it to go from there to here, so the clock there is behind.
    format!("{amount} {}", if offset >= 0 { "behind" } else { "ahead" })
}
