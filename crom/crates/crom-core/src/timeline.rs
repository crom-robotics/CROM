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
//! A ROS 2 node stamps what it publishes with the clock of its machine, which CROM does not
//! rule: a robot base whose clock is 1.5 s behind gives scans that look 1.5 s old and
//! transforms that TF cannot place. Every sample carries the time it was sent by that clock
//! (in the attachment of rmw_zenoh), and arrives at a time of this one: the least difference
//! over the last seconds is how far that clock is from this one, plus the shortest delay of
//! the network, as NTP does it.
//!
//! **One offset for each clock, not for each publisher.** The scans and the transforms of a
//! base come from different publishers, each with its own delays: measured apart, they
//! would be moved by amounts a few milliseconds apart, and a scan would no longer meet its
//! transform. So the publishers whose clocks measure the same (within 10 ms) are one clock,
//! with one offset for all of them, the least any of them measured; and that offset is held:
//! it changes only when what is measured is more than 2 ms away (a clock that drifts, or is
//! set), and then for all of them at once. Between two changes, every stamp of a clock is
//! moved by exactly the same amount: what was 10 ms before something else, of any topic of
//! that machine, still is.
//!
//! With it, what comes from outside is stamped with the time of this machine; and when the
//! headers of a publisher go by the clock that sent them (they are close to the time of
//! sending) and that clock is off by more than a little, the stamps of its headers are
//! moved. A stamp at zero ("the latest" for TF) is never moved, nor are headers that go by
//! another clock (simulated time, a recording).

use std::collections::{BTreeMap, BTreeSet, HashMap, VecDeque};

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
/// Publishers whose clocks measure closer than this are one clock.
pub const SAME_SOURCE_NS: i64 = 10_000_000;
/// The offset of a clock is changed only when what is measured is further than this.
pub const HOLD_NS: i64 = 2_000_000;
/// A publisher that measures apart from the others of its clock for this long is of another.
pub const APART_SECONDS: i64 = 3;
/// A publisher not heard of for this long is forgotten.
pub const FORGET_SECONDS: i64 = 60;

// One publisher outside.
#[derive(Debug, Clone, Default)]
struct Publisher {
    // The least (arrival - sending) of each second, the last ones.
    minima: VecDeque<(i64, i64)>,
    // Whether its headers go by its clock: decided by runs of messages.
    headers_same: Option<bool>,
    run: (bool, u32),
    // Its clock, once it has one.
    clock: Option<u32>,
    // Since when it measures apart from the others of its clock.
    apart_since: Option<i64>,
    topics: BTreeSet<String>,
    last_second: i64,
}

impl Publisher {
    fn measured(&self) -> Option<i64> {
        self.minima.iter().map(|(_, least)| *least).min()
    }
}

// One clock outside: the publishers that go by it, and what is done with their stamps.
#[derive(Debug, Clone)]
struct Clock {
    // What its publishers measure: the least of them.
    measured: i64,
    // What is added to its stamps: held while it is close to what is measured.
    applied: i64,
    moving: bool,
}

/// What changed in what is done with the stamps of a clock outside.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Change {
    /// Its stamps are moved from now on, by this many nanoseconds; its topics.
    Started(i64, Vec<String>),
    /// They are moved by another amount now (it drifted, or was set): from, to.
    Corrected(i64, i64, Vec<String>),
    /// They are not moved any more; it is this far now.
    Stopped(i64, Vec<String>),
}

impl Change {
    /// What it is, in words: as `cromd` and `crom_dds_bridge` say it.
    pub fn text(&self) -> String {
        match self {
            Change::Started(by, topics) => format!(
                "a clock outside is {} ({}): the stamps of its headers are moved to this machine's",
                how_far(*by),
                topics.join(", ")
            ),
            Change::Corrected(from, to, topics) => format!(
                "a clock outside went from {} to {} ({}): its stamps are moved by that now",
                how_far(*from),
                how_far(*to),
                topics.join(", ")
            ),
            Change::Stopped(by, topics) => {
                format!(
                    "a clock outside is {} now ({}): its stamps are left as they come",
                    how_far(*by),
                    topics.join(", ")
                )
            }
        }
    }
}

/// The clocks outside, as seen from here.
#[derive(Debug, Clone, Default)]
pub struct Clocks {
    publishers: HashMap<[u8; 16], Publisher>,
    clocks: BTreeMap<u32, Clock>,
    next: u32,
    // The last second settled: what is measured goes by seconds, and so does what is
    // decided from it, once a second and not once a message (D-131).
    settled: Option<i64>,
}

impl Clocks {
    /// Takes a sample of `topic` sent by publisher `gid` at `sent` by its clock and arrived
    /// at `arrival` by this one; returns the offset of its clock (add it to go from there to
    /// here) and what changed.
    pub fn observe(&mut self, gid: [u8; 16], topic: &str, sent: i64, arrival: i64) -> (i64, Vec<Change>) {
        // What `settle` reads of this publisher, before this sample: settled again at once
        // if it changes, otherwise once a second.
        let before = self.publishers.get(&gid).map(|p| (p.measured(), p.clock));
        let difference = arrival.saturating_sub(sent);
        let second = arrival.div_euclid(1_000_000_000);
        let p = self.publishers.entry(gid).or_default();
        match p.minima.back_mut() {
            Some((s, least)) if *s == second => *least = (*least).min(difference),
            _ => p.minima.push_back((second, difference)),
        }
        while p.minima.front().is_some_and(|(s, _)| *s <= second - WINDOW_SECONDS || *s > second) {
            p.minima.pop_front();
        }
        p.last_second = second;
        if !p.topics.contains(topic) {
            p.topics.insert(topic.to_string());
        }
        let measured = p.measured().unwrap_or(difference);
        let own = p.clock.filter(|k| self.clocks.contains_key(k));
        // Its clock: the one it is in while it measures what that clock is taken to be, or for
        // a few seconds after it does not (when that machine's clock is set, its publishers
        // see it one after the other: they are corrected together, once all of them do).
        // Otherwise one that measures the same, or a new one.
        // Apart: far from what its clock is taken to be now. When every publisher of a clock
        // is apart, it is that clock that changed (it was set).
        let agrees =
            own.is_some_and(|k| self.clocks.get(&k).is_some_and(|c| (measured - c.applied).abs() <= SAME_SOURCE_NS));
        // It was put there above; entry() says so without a way to fail.
        let p = self.publishers.entry(gid).or_default();
        p.apart_since = if agrees || own.is_none() { None } else { Some(p.apart_since.unwrap_or(second)) };
        let stays = own.is_some() && p.apart_since.map_or(agrees, |since| second - since < APART_SECONDS);
        let clock = match own {
            Some(k) if stays => k,
            _ => match self.clocks.iter().find(|(_, c)| (measured - c.measured).abs() <= SAME_SOURCE_NS) {
                Some((k, _)) => *k,
                None => {
                    let k = self.next;
                    self.next += 1;
                    self.clocks.insert(k, Clock { measured, applied: measured, moving: false });
                    k
                }
            },
        };
        if let Some(p) = self.publishers.get_mut(&gid) {
            p.clock = Some(clock);
        }
        let after = self.publishers.get(&gid).map(|p| (p.measured(), p.clock));
        if after != before {
            self.settled = None;
        }
        let changes = self.settle_once(second);
        (self.clocks.get(&clock).map_or(measured, |c| c.applied), changes)
    }

    /// Takes the stamp of the first header of a sample of `gid` sent at `sent` (`None` if
    /// it has no header, or it is zero): whether its headers go by its clock.
    pub fn judge(&mut self, gid: [u8; 16], header: Option<i64>, sent: i64) -> Vec<Change> {
        let Some(p) = self.publishers.get_mut(&gid) else { return Vec::new() };
        if let Some(stamp) = header {
            let same = stamp.saturating_sub(sent).abs() < SAME_CLOCK_NS;
            if p.run.0 == same {
                p.run.1 = p.run.1.saturating_add(1);
            } else {
                p.run = (same, 1);
            }
            if p.run.1 >= SAME_CLOCK_RUN && p.headers_same != Some(same) {
                p.headers_same = Some(same);
                // What its headers go by changed: decided again now.
                self.settled = None;
            }
        }
        let Some(p) = self.publishers.get(&gid) else { return Vec::new() };
        let second = p.last_second;
        self.settle_once(second)
    }

    /// The offset of the clock of `gid`, if it was seen.
    pub fn offset(&self, gid: &[u8; 16]) -> Option<i64> {
        let p = self.publishers.get(gid)?;
        self.clocks.get(&p.clock?).map(|c| c.applied)
    }

    /// How much the stamps of the headers of `gid` are moved: `Some` when its clock is
    /// moved and its headers go by it.
    pub fn shift(&self, gid: &[u8; 16]) -> Option<i64> {
        let p = self.publishers.get(gid)?;
        let c = self.clocks.get(&p.clock?)?;
        (c.moving && p.headers_same == Some(true)).then_some(c.applied)
    }

    // `settle`, the first time each second is seen: nothing changes between two.
    fn settle_once(&mut self, second: i64) -> Vec<Change> {
        if self.settled == Some(second) {
            return Vec::new();
        }
        self.settled = Some(second);
        self.settle(second)
    }

    // Each clock: what its publishers measure, the offset held or changed, whether its
    // stamps are moved. Publishers long gone, and clocks without publishers, are forgotten;
    // two clocks that come to measure the same are one.
    fn settle(&mut self, second: i64) -> Vec<Change> {
        self.publishers.retain(|_, p| second - p.last_second < FORGET_SECONDS);
        // What a publisher measured long ago says nothing of its clock now.
        for p in self.publishers.values_mut() {
            while p.minima.front().is_some_and(|(s, _)| *s <= second - WINDOW_SECONDS) {
                p.minima.pop_front();
            }
        }
        let least = |clocks: &Self, k: u32| {
            clocks.publishers.values().filter(|p| p.clock == Some(k)).filter_map(|p| p.measured()).min()
        };
        let measured: Vec<(u32, i64)> = self.clocks.keys().filter_map(|k| Some((*k, least(self, *k)?))).collect();
        for (i, (a, ma)) in measured.iter().enumerate() {
            let Some((b, _)) = measured[i + 1..].iter().find(|(_, mb)| (ma - mb).abs() <= SAME_SOURCE_NS) else {
                continue;
            };
            // The first takes the publishers of the other, once a turn.
            for p in self.publishers.values_mut().filter(|p| p.clock == Some(*b)) {
                p.clock = Some(*a);
            }
            let moving = self.clocks.get(b).is_some_and(|c| c.moving);
            if let Some(c) = self.clocks.get_mut(a) {
                c.moving |= moving;
            }
            break;
        }
        let mut members: BTreeMap<u32, Vec<&Publisher>> = BTreeMap::new();
        for p in self.publishers.values() {
            if let Some(k) = p.clock {
                members.entry(k).or_default().push(p);
            }
        }
        self.clocks.retain(|k, _| members.contains_key(k));
        let mut changes = Vec::new();
        for (k, c) in self.clocks.iter_mut() {
            let ps = &members[k];
            // What the publishers that agree measure: one apart for a while (another clock,
            // or the first to see this one set) does not count yet.
            let apart = ps.iter().any(|p| p.apart_since.is_some());
            let agreeing = ps.iter().filter(|p| p.apart_since.is_none()).filter_map(|p| p.measured()).min();
            let Some(measured) = agreeing.or_else(|| ps.iter().filter_map(|p| p.measured()).min()) else { continue };
            c.measured = measured;
            let topics = || {
                let all: BTreeSet<&String> = ps.iter().flat_map(|p| p.topics.iter()).collect();
                all.into_iter().cloned().collect::<Vec<_>>()
            };
            // Less is a better measurement, or the clock set forward. More is believed when
            // all of its publishers say so (it was set back), not while some are apart and
            // others not: the one with the shortest delay may be the one missing.
            let mixed = apart && agreeing.is_some();
            let off = measured - c.applied;
            if off < -HOLD_NS || (off > HOLD_NS && !mixed) {
                if c.moving {
                    changes.push(Change::Corrected(c.applied, measured, topics()));
                }
                c.applied = measured;
            }
            let same = ps.iter().any(|p| p.headers_same == Some(true));
            let off = c.applied.abs();
            let want = same && if c.moving { off >= STOP_BELOW_NS } else { off > MOVE_ABOVE_NS };
            if want != c.moving {
                c.moving = want;
                changes.push(if want {
                    Change::Started(c.applied, topics())
                } else {
                    Change::Stopped(c.applied, topics())
                });
            }
        }
        changes
    }

    /// What each clock outside does: one line each, for `crom clock`.
    pub fn report(&self) -> Vec<String> {
        let mut out = Vec::new();
        for (k, c) in &self.clocks {
            let mut topics: BTreeSet<&String> = BTreeSet::new();
            let mut other = false;
            for p in self.publishers.values().filter(|p| p.clock == Some(*k)) {
                topics.extend(p.topics.iter());
                other |= p.headers_same == Some(false);
            }
            let mut list: Vec<&str> = topics.iter().take(6).map(|t| t.as_str()).collect();
            if topics.len() > 6 {
                list.push("...");
            }
            let what = match (c.moving, other) {
                (true, false) => ", the stamps of its headers are moved",
                (true, true) => ", the stamps of its headers are moved (not those on another clock)",
                (false, true) => ", some headers go by another clock",
                (false, false) => "",
            };
            out.push(format!("a clock {}{what}: {}", how_far(c.applied), list.join(", ")));
        }
        out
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
