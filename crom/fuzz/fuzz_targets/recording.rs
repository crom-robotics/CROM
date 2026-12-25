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

//! Recordings and what CROM keeps of a run: MCAP files (`crom bag`), the QoS a recording
//! carries, traces (yaets and CROM's own text) and the records of the black box. Read up to
//! where they are whole, or refused; never a panic, never memory taken for a length the bytes
//! do not have. `cargo +nightly fuzz run recording`.
#![no_main]

use crom_formats::mcap::{read_records, Qos, Record};
use libfuzzer_sys::fuzz_target;
use std::ops::ControlFlow;

fuzz_target!(|bytes: &[u8]| {
    let mut seen = 0usize;
    let mut sink = |record: Record<'_>| {
        if let Record::Message { data, .. } = record {
            seen += data.len();
        }
        Ok(ControlFlow::Continue(()))
    };
    // Its true size, and a size a little larger than the bytes (a file still written: its
    // size was asked before the last bytes came). A size far larger than the file is not
    // what `read_file` gives: it bounds what a length in the file may ask for.
    let _ = read_records(bytes, bytes.len() as u64, &mut sink);
    let _ = read_records(bytes, bytes.len() as u64 + 4096, &mut sink);
    assert!(seen <= 2 * bytes.len(), "more message bytes than the file holds");
    // What decodes encodes to the same frames.
    let records = crom::blackbox::disk::decode(bytes);
    let framed: Vec<u8> = records.iter().flat_map(crom::blackbox::disk::encode).collect();
    assert!(framed.len() <= bytes.len(), "the black box read more than its file holds");
    assert_eq!(crom::blackbox::disk::decode(&framed), records, "black box records read again");
    if let Ok(text) = std::str::from_utf8(bytes) {
        let _ = Qos::from_yaml(text);
        let _ = crom_formats::trace::from_yaets(text);
        let _ = crom::traces::from_text(text);
    }
});
