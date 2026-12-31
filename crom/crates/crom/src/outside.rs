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

//! What a program of this process writes into the domain for a publisher outside CROM, with
//! the clock of another machine (D-28, D-197): one estimate of the clocks outside per process,
//! shared by every output that writes what comes from outside, so that the stamps of one
//! machine are moved by one amount whatever topic they come on.

use std::sync::{Mutex, OnceLock};

use crom_core::timeline::Clocks;

/// The clocks outside, as this process sees them.
pub(crate) fn clocks() -> &'static Mutex<Clocks> {
    static CLOCKS: OnceLock<Mutex<Clocks>> = OnceLock::new();
    CLOCKS.get_or_init(|| Mutex::new(Clocks::default()))
}
