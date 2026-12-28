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

//! What crosses machines is lost only where it is counted (D-175).
//!
//! Every message on Zenoh travels with a number per writer (the sequence of the `rmw_zenoh`
//! attachment). The sending gateway numbers what a local writer publishes so that a number
//! jumped over is a message lost ([`Numbering`]); the receiving gateway counts the jumps of
//! every writer outside ([`Gaps`]) and tells its local readers, as a gap in the numbers of
//! its own writer, which they count as they count what a history overwrote (D-171).

use std::collections::BTreeMap;

/// How a local writer is numbered on Zenoh, kept while it lives, whichever forwarder sends
/// it and whatever slot it grows to: one publisher outside.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct Numbering {
    /// Who it is outside: the publisher id of its first record.
    pub(crate) gid: [u8; 16],
    // The writer's number of the last message handed on (sent, or left out on purpose).
    taken: u64,
    // Of the writer's numbers up to `taken`, those that are no loss: left out on purpose, or
    // skipped by a writer without a history, whose readers want its latest value. A message
    // travels with its own number less these.
    unsent: u64,
}

impl Numbering {
    pub(crate) fn new(gid: [u8; 16]) -> Self {
        Numbering { gid, taken: 0, unsent: 0 }
    }

    /// The writer's number of the last message handed on: where a forwarder of the slot it
    /// grows to starts.
    pub(crate) fn taken(&self) -> u64 {
        self.taken
    }

    /// A forwarder starts from now, its writer at `seq`. What was not sent before is lost to
    /// whoever listened, if the writer `keeps` a history; of a latest value, nothing is.
    pub(crate) fn start_at(&mut self, seq: u64, keeps: bool) {
        if self.taken == 0 {
            // The first: what came before was never this publisher's.
            (self.taken, self.unsent) = (seq, seq);
        } else if seq > self.taken {
            if !keeps {
                self.unsent += seq - self.taken;
            }
            self.taken = seq;
        }
    }

    /// The number message `seq` of the writer travels with. One that was handed on already
    /// (sent again to a late subscriber of a latched topic) gets the number it had, if nothing
    /// was left out since.
    pub(crate) fn send(&mut self, seq: u64, keeps: bool) -> i64 {
        self.hand(seq, keeps);
        i64::try_from(seq.saturating_sub(self.unsent)).unwrap_or(i64::MAX)
    }

    /// Message `seq` is left out on purpose (expired, refused by its check): no loss.
    pub(crate) fn leave_out(&mut self, seq: u64, keeps: bool) {
        if seq > self.taken {
            self.hand(seq, keeps);
            self.unsent += 1;
        }
    }

    fn hand(&mut self, seq: u64, keeps: bool) {
        if self.taken == 0 {
            self.unsent = seq.saturating_sub(1);
        } else if seq > self.taken + 1 && !keeps {
            self.unsent += seq - self.taken - 1;
        }
        self.taken = self.taken.max(seq);
    }
}

/// Writers outside followed at most, per topic: past it the one heard from longest ago is
/// forgotten (its next jump is not seen).
pub(crate) const MAX_FOLLOWED: usize = 1024;

/// The last number of each writer outside of a topic, to count what never came.
#[derive(Debug, Default)]
pub(crate) struct Gaps {
    // Its last number, and when it was last heard from (a count of messages).
    last: BTreeMap<[u8; 16], (i64, u64)>,
    heard: u64,
}

impl Gaps {
    /// Whether writer `gid` is followed: it was heard from.
    pub(crate) fn knows(&self, gid: &[u8; 16]) -> bool {
        self.last.contains_key(gid)
    }

    /// Message `seq` of writer `gid` came: how many of that writer never came just before it.
    /// The first of a writer counts nothing (what came before was not for this reader), nor
    /// does one that is not after the last (sent twice, or again as part of the past).
    pub(crate) fn came(&mut self, gid: [u8; 16], seq: i64) -> u64 {
        self.heard += 1;
        let heard = self.heard;
        if let Some((last, when)) = self.last.get_mut(&gid) {
            *when = heard;
            if seq <= *last {
                return 0;
            }
            let gap = seq.saturating_sub(*last).saturating_sub(1);
            *last = seq;
            return u64::try_from(gap).unwrap_or(0);
        }
        if self.last.len() >= MAX_FOLLOWED {
            if let Some(oldest) = self.last.iter().min_by_key(|(_, (_, when))| *when).map(|(gid, _)| *gid) {
                self.last.remove(&oldest);
            }
        }
        self.last.insert(gid, (seq, heard));
        0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const GID: [u8; 16] = [3; 16];

    #[test]
    fn a_writer_with_history_travels_with_its_own_numbers_less_what_was_left_out() {
        let mut n = Numbering::new(GID);
        // From now: the writer was at 10; its first message sent is the first number.
        n.start_at(10, true);
        assert_eq!(n.send(11, true), 1);
        assert_eq!(n.send(12, true), 2);
        // Gone from its history before it could be sent: the numbers jump, a loss.
        assert_eq!(n.send(15, true), 5);
        // Expired, or refused here: left out, no loss.
        n.leave_out(16, true);
        assert_eq!(n.send(17, true), 6);
        assert_eq!(n.taken(), 17);
        // A forwarder that starts again from now: what it did not send is lost.
        n.start_at(20, true);
        assert_eq!(n.send(21, true), 10);
        // Sent again (a latched topic to a late subscriber): the number it had.
        assert_eq!(n.send(21, true), 10);
        assert_eq!(n.taken(), 21);
        // Starting where it already is changes nothing.
        n.start_at(21, true);
        assert_eq!(n.send(22, true), 11);
    }

    #[test]
    fn a_writer_of_a_latest_value_travels_with_numbers_one_by_one() {
        let mut n = Numbering::new(GID);
        // From the oldest (nothing held): its first message is the first number.
        assert_eq!(n.send(4, false), 1);
        // Skipped between two looks: no loss, its readers want the latest.
        assert_eq!(n.send(9, false), 2);
        n.leave_out(10, false);
        assert_eq!(n.send(12, false), 3);
        n.start_at(30, false);
        assert_eq!(n.send(31, false), 4);
        // Left out again, or before what was taken: nothing changes.
        n.leave_out(31, false);
        assert_eq!(n.send(32, false), 5);
    }

    #[test]
    fn a_writer_that_never_wrote_starts_at_one() {
        let mut n = Numbering::new(GID);
        n.start_at(0, true);
        assert_eq!(n.taken(), 0);
        assert_eq!(n.send(1, true), 1);
        let mut left = Numbering::new(GID);
        left.leave_out(5, true);
        assert_eq!(left.send(6, true), 1);
    }

    #[test]
    fn what_never_came_of_each_writer_is_counted_with_its_next_message() {
        let mut g = Gaps::default();
        let other = [4; 16];
        // The first of a writer counts nothing, whatever its number.
        assert_eq!(g.came(GID, 40), 0);
        assert_eq!(g.came(GID, 41), 0);
        assert_eq!(g.came(GID, 45), 3);
        // Each writer its own numbers.
        assert_eq!(g.came(other, 7), 0);
        assert_eq!(g.came(other, 9), 1);
        // Twice, or older: nothing, and the last stays.
        assert_eq!(g.came(GID, 45), 0);
        assert_eq!(g.came(GID, 42), 0);
        assert_eq!(g.came(GID, 46), 0);
        // Numbers at their limits never overflow.
        assert_eq!(g.came([5; 16], i64::MIN), 0);
        assert_eq!(g.came([5; 16], i64::MAX), (i64::MAX - 1) as u64);
    }

    #[test]
    fn past_the_writers_it_follows_the_one_heard_from_longest_ago_is_forgotten() {
        let mut g = Gaps::default();
        for k in 0..MAX_FOLLOWED {
            let mut gid = [0u8; 16];
            gid[..8].copy_from_slice(&(k as u64).to_le_bytes());
            assert_eq!(g.came(gid, 1), 0);
        }
        // The first is heard from again: the second is now the oldest.
        assert_eq!(g.came([0; 16], 3), 1);
        assert_eq!(g.came([9; 16], 1), 0);
        assert_eq!(g.last.len(), MAX_FOLLOWED);
        let mut second = [0u8; 16];
        second[0] = 1;
        assert_eq!(g.came(second, 5), 0, "forgotten: its first again");
        assert_eq!(g.came([0; 16], 5), 1, "kept");
    }
}
