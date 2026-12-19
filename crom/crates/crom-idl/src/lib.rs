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

//! CROM interface definitions.
//!
//! Reads ROS 2 `.msg`, `.srv` and `.action` files unchanged and computes the
//! same type description and `RIHS01` type hash as ROS 2, so CROM entities
//! are wire-compatible with `rmw_zenoh`.
//!
//! No third-party dependencies: the crate must build offline on the ROS
//! buildfarm with the stock distro toolchain.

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

pub mod ada;
pub mod cdr;
pub mod cpp;
pub mod describe;
mod error;
mod parse;
mod registry;
pub mod rust;
pub mod sha256;
mod spec;
pub mod ts;
mod typedesc;

pub use error::Error;
pub use parse::{parse_action, parse_msg, parse_srv, ActionSpec, ServiceSpec};
pub use registry::{MemorySource, Registry, ShareDirs, Source};
pub use spec::{
    Arity, BaseType, ConstValue, Constant, Field, FieldType, InterfaceKind, MessageSpec, Primitive, TypeName,
};
pub use typedesc::{IndividualTypeDescription, TypeDescription, TypeHash, EMPTY_STRUCT_FIELD};
