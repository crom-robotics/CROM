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

//! What crosses machines is checked end to end (D-185): the gateway that sends a sample, a
//! query or a reply puts in its attachment the check D-110 defines (what it is, its number,
//! its stamp, its bytes), made as it reads the slot; the gateway that receives it verifies it
//! before anything is written or answered. What comes from outside CROM (a ROS 2 node) carries
//! no check and is taken with the attachment `rmw_zenoh` sends; a sample without an attachment
//! is no message and is refused; what a CROM daemon sends always carries a check.

use crom_shm::integrity::{topic_id, Check, Verdict};
use crom_zenoh::protocol::Attachment;
use std::collections::BTreeSet;
use std::sync::{Arc, Mutex};

/// The start of the publisher ids of every CROM daemon heard of: a message that says it comes
/// from one and carries no check is not taken (it lost its check on the way, or is not one).
#[derive(Debug, Clone, Default)]
pub(crate) struct Origins(Arc<Mutex<BTreeSet<[u8; crate::gateway::GID_SESSION_LEN]>>>);

impl Origins {
    /// A CROM daemon of session `zid` is there.
    pub(crate) fn heard(&self, zid: &str) {
        self.0.lock().unwrap_or_else(std::sync::PoisonError::into_inner).insert(crate::gateway::gid_prefix(zid));
    }

    /// Whether `gid` is of a CROM daemon heard of.
    pub(crate) fn of_crom(&self, gid: &[u8; 16]) -> bool {
        let prefix = &gid[..crate::gateway::GID_SESSION_LEN];
        self.0.lock().unwrap_or_else(std::sync::PoisonError::into_inner).iter().any(|p| p[..] == *prefix)
    }
}

/// What a service's requests (`"request"`) or replies (`"reply"`) are in the checks, by the key
/// they travel on: a reply does not pass for a request, nor one service for another.
pub(crate) fn service_id(key: &str, way: &str) -> u32 {
    topic_id(key, way.as_bytes())
}

/// What a message of `id` is in its check when only the way checked it: its writer did not
/// (a topic not declared with `integrity`). A topic that requires its writers' check (D-110)
/// does not take it for one.
pub(crate) fn of_the_way(id: u32) -> u32 {
    id.rotate_left(13) ^ 0x4C49_4E4B
}

/// The check that travels with message number `sequence` stamped `stamp` of `id`: `id` as it
/// is (D-110's, its writer checked it) or [`of_the_way`].
pub(crate) fn seal(id: u32, sequence: i64, stamp: i64, bytes: &[u8]) -> Option<u32> {
    Check::of(id, sequence as u64, stamp, bytes).value()
}

/// Whether what came, with `attachment`, is what was sent: its check matches, as its writer's
/// (D-110's `id`) or, unless its writer's is `required` (a topic declared with `integrity`), as
/// the way's ([`of_the_way`]); or it carries none, comes from outside CROM, and none is
/// required.
pub(crate) fn verify(id: u32, attachment: &Attachment, bytes: &[u8], required: bool, origins: &Origins) -> Verdict {
    let (sequence, stamp) = (attachment.sequence as u64, attachment.timestamp_ns);
    match attachment.check {
        Some(crc) => match Check::with_crc(crc).verify(id, sequence, stamp, bytes) {
            Verdict::Good => Verdict::Good,
            _ if Check::with_crc(crc).verify(of_the_way(id), sequence, stamp, bytes) == Verdict::Good => {
                // Whole, but checked by the way only: not what a topic that requires its writers'
                // check takes.
                if required {
                    Verdict::Unchecked
                } else {
                    Verdict::Good
                }
            }
            verdict => verdict,
        },
        None if required || origins.of_crom(&attachment.gid) => Verdict::Unchecked,
        None => Verdict::Good,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn attachment(sequence: i64, gid: [u8; 16], check: Option<u32>) -> Attachment {
        Attachment { sequence, timestamp_ns: 7, gid, check }
    }

    #[test]
    fn what_was_sent_passes_and_anything_changed_does_not() {
        let origins = Origins::default();
        let id = topic_id("/scan", &[1; 32]);
        let crc = seal(id, 5, 7, b"bytes");
        let good = attachment(5, [9; 16], crc);
        assert_eq!(verify(id, &good, b"bytes", false, &origins), Verdict::Good);
        // A byte, the number, the stamp, the length, the topic: each changes the check.
        assert_eq!(verify(id, &good, b"bytez", false, &origins), Verdict::Wrong);
        assert_eq!(verify(id, &attachment(6, [9; 16], crc), b"bytes", false, &origins), Verdict::Wrong);
        let stamped = Attachment { timestamp_ns: 8, ..good };
        assert_eq!(verify(id, &stamped, b"bytes", false, &origins), Verdict::Wrong);
        assert_eq!(verify(id, &good, b"byte", false, &origins), Verdict::Wrong);
        assert_eq!(verify(topic_id("/scan2", &[1; 32]), &good, b"bytes", false, &origins), Verdict::Wrong);
    }

    #[test]
    fn a_topic_that_requires_its_writers_check_does_not_take_the_ways() {
        let origins = Origins::default();
        let id = topic_id("/cmd", &[2; 32]);
        let ways = attachment(3, [9; 16], seal(of_the_way(id), 3, 7, b"go"));
        assert_eq!(verify(id, &ways, b"go", false, &origins), Verdict::Good);
        assert_eq!(verify(id, &ways, b"go", true, &origins), Verdict::Unchecked);
        assert_eq!(verify(id, &ways, b"gO", false, &origins), Verdict::Wrong);
        let writers = attachment(3, [9; 16], seal(id, 3, 7, b"go"));
        assert_eq!(verify(id, &writers, b"go", true, &origins), Verdict::Good);
    }

    #[test]
    fn without_a_check_only_what_comes_from_outside_crom_is_taken() {
        let origins = Origins::default();
        let id = service_id("9/add/test_srvs::srv::dds_::Add_/RIHS01_00", "request");
        assert_ne!(id, service_id("9/add/test_srvs::srv::dds_::Add_/RIHS01_00", "reply"));
        let mut gid = [0u8; 16];
        gid[..crate::gateway::GID_SESSION_LEN].copy_from_slice(&crate::gateway::gid_prefix("abc"));
        // A ROS 2 node: no check, taken; unless the topic requires one.
        assert_eq!(verify(id, &attachment(1, gid, None), b"x", false, &origins), Verdict::Good);
        assert_eq!(verify(id, &attachment(1, gid, None), b"x", true, &origins), Verdict::Unchecked);
        // A CROM daemon always sends its check: without it, it is not taken.
        origins.heard("abc");
        assert_eq!(verify(id, &attachment(1, gid, None), b"x", false, &origins), Verdict::Unchecked);
        assert_eq!(verify(id, &attachment(1, [3; 16], None), b"x", false, &origins), Verdict::Good);
    }
}
