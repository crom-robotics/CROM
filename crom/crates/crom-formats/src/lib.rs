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

//! The formats of CROM as a library (D-125): what other tools read and write, outside the
//! command line, so that a contributor's tool reads them as `crom` does.
//!
//! - [`mcap`]: recordings in MCAP with the profile of ROS 2 (`ros2 bag`).
//! - [`trace`]: execution traces as YAETS and as Perfetto's JSON trace events.
//! - [`blackbox`]: the black box on disk (`CRBX` records) and in the shared memory.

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
pub mod blackbox;
pub mod mcap;
pub mod trace;
