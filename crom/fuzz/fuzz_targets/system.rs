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

//! The system file (`crom.system.yaml`, its modes tables included), the description a program
//! writes (`--crom-describe`, versions 1 and 2, D-167) and the tables the daemon keeps of the
//! modes: read, or refused with what is wrong; never a panic. What a modes table encodes, it
//! decodes to the same. `cargo +nightly fuzz run system`.
#![no_main]

use crom::modes::Table;
use crom_cli::deploy::system::System;
use libfuzzer_sys::fuzz_target;

fuzz_target!(|bytes: &[u8]| {
    let Ok(text) = std::str::from_utf8(bytes) else { return };
    if let Ok(system) = System::parse(text) {
        if let Some(modes) = &system.modes {
            assert_eq!(Table::decode(&modes.encode()).as_ref(), Ok(modes), "a modes table of a system file");
        }
    }
    let _ = crom_cli::check::read(text, "fuzz");
    if let Ok(table) = Table::decode(text) {
        assert_eq!(Table::decode(&table.encode()), Ok(table), "a modes table read again");
    }
});
