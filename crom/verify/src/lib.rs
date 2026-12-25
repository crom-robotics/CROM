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

//! Heavy verification of `crom-shm`, kept out of the released workspace.
//!
//! - `tests/model.rs`: random operation sequences against a reference model (proptest).
//! - `tests/loom.rs`: every interleaving of the pin/publish protocol (loom), run with
//!   `RUSTFLAGS="--cfg loom"`.
//! - `tests/loom_ring.rs`: every interleaving of the mailbox ring (loom), the same way.
//! - `tests/ring_model.rs`: random sends and takes of the ring against a queue (proptest).
//! - `tests/loom_request.rs`: every interleaving of a request to a component and its
//!   withdrawal (loom, D-108).
//! - `tests/loom_box.rs`: every interleaving of the ring of the black box (loom, D-109).
//! - `tests/loom_reshape.rs`: a writer that moves twice and a reader that inherits by lineage
//!   (loom, D-165).
//! - `tests/loom_accept.rs`: the two-phase acceptance of an input against a writer (loom, D-166).
//! - `tests/loom_watch.rs`: the stuck watch, publish/leave and register/notify (loom, D-168).
//! - `tests/loom_clock.rs`: the seqlock of the domain clock and its futex wait (loom, D-168).
//! - `tests/loom_reply.rs`: the reply topic of a client, opened when seen and closed when it
//!   goes (loom, D-171).
//!
//! The last five copy the protocol words of files that need the whole crate (`io.rs`,
//! `watch.rs`, `service.rs`, `clock.rs`); each has broken variants whose tests show the model
//! fails when the ordering it depends on is taken out (D-164).
//!
//! The protocol source is compiled here a second time so that, under `cfg(loom)`,
//! its atomics are loom's. `crom-shm` itself never depends on loom.

#[allow(missing_docs, dead_code)]
#[path = "../../crates/crom-shm/src/protocol.rs"]
pub mod protocol;

#[allow(missing_docs, dead_code)]
#[path = "../../crates/crom-shm/src/ring.rs"]
pub mod ring;

#[allow(missing_docs, dead_code)]
#[path = "../../crates/crom-shm/src/request.rs"]
pub mod request;

#[allow(missing_docs, dead_code)]
#[path = "../../crates/crom-shm/src/boxring.rs"]
pub mod boxring;

// The checksum the black box shares with the integrity of messages (D-118).
#[allow(missing_docs, dead_code)]
#[path = "../../crates/crom-shm/src/integrity.rs"]
pub mod integrity;
