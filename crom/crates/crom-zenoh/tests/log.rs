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

//! Zenoh's log: set up once per process, with the filter CROM gives when RUST_LOG is unset.
//! In a file of its own: the log is global to the process.

#![cfg(feature = "zenohc")]

use crom_zenoh::session::{init_log, SessionError, LOG_FILTER};

#[test]
fn the_log_is_set_up_and_a_second_time_changes_nothing() {
    assert_eq!(LOG_FILTER, "warn,zenoh_link_tls::utils=error");
    assert_eq!(init_log(), Ok(()));
    assert_eq!(init_log(), Ok(()));
    assert_eq!(SessionError::Log.to_string(), "cannot set up Zenoh's log");
}
