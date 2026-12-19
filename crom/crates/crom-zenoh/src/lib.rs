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

//! CROM gateway to Zenoh.
//!
//! [`protocol`] is the `rmw_zenoh` wire format as observed on ROS 2 Rolling:
//! key expressions, liveliness tokens, QoS text and the sample attachment.
//! It is plain data manipulation with no Zenoh dependency.
//!
//! [`session`] (feature `zenohc`, on by default) is a Zenoh session over
//! `libzenohc`, the library ROS ships in `zenoh_cpp_vendor`: the same Zenoh
//! version `rmw_zenoh` uses in that distribution.

// No panic outside tests (Aud-13): what would be an invariant is written so that it cannot
// fail, or is an error; the few allowed say why (docs/api-rust.md, Panics).
#![cfg_attr(
    not(test),
    deny(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::unreachable,
        clippy::todo,
        clippy::unimplemented
    )
)]
#![deny(clippy::undocumented_unsafe_blocks)]
#![deny(unsafe_code)]

pub mod protocol;
#[cfg(feature = "zenohc")]
pub mod session;
