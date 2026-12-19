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

//! The YAML of parameter and system files: read, or refused; never a panic. What `quoted`
//! writes, `unquoted` reads back. `cargo +nightly fuzz run yaml`.
#![no_main]

use crom_core::yaml::{node_patterns, parameters_for, parse, quoted, unquoted};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|bytes: &[u8]| {
    if let Ok(text) = std::str::from_utf8(bytes) {
        let _ = parse(text);
        let _ = parameters_for(text, "/node");
        let _ = node_patterns(text);
        assert_eq!(unquoted(&quoted(text)), text);
    }
});
