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

//! The CROM daemon as a library: the gateway between a domain's shared memory and Zenoh.
//!
//! One gateway per machine and domain:
//!
//! - announces every local component and endpoint on the ROS graph, so that
//!   `ros2 node list` and `ros2 topic list` show them;
//! - forwards a locally written topic to Zenoh only while some external
//!   subscriber exists;
//! - brings an externally published topic into shared memory when a local
//!   component reads it and nobody writes it locally.
//!
//! - offers outside the services that local components serve, and lets local clients ask
//!   the services that are served outside.
//!
//! Data between local components never passes through here.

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

mod audit;
mod blackbox;
mod common;
pub mod common_time;
mod conduct;
mod gateway;
pub mod health;
mod modes;
mod numbering;
pub use crom_core::policy;
mod rewire;
mod services;
mod sim_clock;
mod slot;
mod supervise;
pub mod timeline;
mod type_description;
mod wire_check;

pub use gateway::{
    in_use, ClockPolicy, Gateway, GatewayConfig, GatewayError, Stats, DAEMON_PREFIX, GATEWAY_WRITER, RELAY_PRIORITY,
};
