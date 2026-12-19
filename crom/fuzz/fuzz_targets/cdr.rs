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

//! CDR of a type with nesting, strings and sequences: decoded, or refused; never a panic.
//! What decodes encodes and decodes to the same. `cargo +nightly fuzz run cdr`.
#![no_main]

use crom_idl::cdr::Codec;
use crom_idl::{MemorySource, Registry};
use libfuzzer_sys::fuzz_target;
use std::sync::OnceLock;

fn codec() -> &'static Codec {
    static CODEC: OnceLock<Codec> = OnceLock::new();
    CODEC.get_or_init(|| {
        let mut source = MemorySource::new();
        source.insert("fuzz/msg/Inner", "int32 a\nstring b\nfloat64[3] c\n");
        source.insert(
            "fuzz/msg/Outer",
            "Inner[] items\nuint8[] data\nstring<=5 short\nint64[<=4] bounded\nbool flag\nInner one\nstring[] names\n",
        );
        Codec::new(&mut Registry::new(source), "fuzz/msg/Outer").expect("the type of the fuzzing")
    })
}

fuzz_target!(|bytes: &[u8]| {
    let c = codec();
    // Compared as bytes: a value may hold a NaN, which is not equal to itself.
    if let Ok(value) = c.decode(bytes) {
        let again = c.encode(&value).expect("what was decoded encodes");
        let decoded = c.decode(&again).expect("what was encoded decodes");
        assert_eq!(c.encode(&decoded).expect("and encodes again"), again);
    }
});
