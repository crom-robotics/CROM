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

//! CROM core model, shared by components and by the daemon.
//!
//! - [`names`]: ROS name rules and resolution.
//! - [`domain`]: which CROM system a process belongs to and where its shared memory lives.
//! - [`endpoint`]: the records components leave for the daemon to find their endpoints.
//! - [`graph`]: what the daemon sees outside the machine, for the tools.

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
#![forbid(unsafe_code)]

pub mod domain;
pub mod endpoint;
pub mod graph;
pub mod headers;
pub mod host;
pub mod keys;
pub mod names;
pub mod policy;
pub mod record;
pub mod ros_args;
pub mod routers;
pub mod security;
pub mod settings;
pub mod table;
pub mod time;
pub mod timeline;
pub mod units;
pub mod yaml;
