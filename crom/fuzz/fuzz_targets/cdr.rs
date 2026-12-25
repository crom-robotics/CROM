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

//! CDR of types with every primitive, wide strings, nesting, strings and sequences, bounded and
//! fixed (the first byte says which): decoded, or refused; never a panic.
//! What decodes encodes and decodes to the same. `cargo +nightly fuzz run cdr`.
#![no_main]

use crom_idl::cdr::Codec;
use crom_idl::{MemorySource, Registry};
use libfuzzer_sys::fuzz_target;
use std::sync::OnceLock;

// The types decoded: the first byte of the input says which.
const TYPES: &[(&str, &str)] = &[
    (
        "fuzz/msg/Outer",
        "Inner[] items\nuint8[] data\nstring<=5 short\nint64[<=4] bounded\nbool flag\nInner one\nstring[] names\n",
    ),
    (
        "fuzz/msg/Prims",
        "byte b\nchar c\nint8 i8\nuint8 u8\nint16 i16\nuint16 u16\nint32 i32\nuint32 u32\nint64 i64\nuint64 u64\nfloat32 f\nfloat64 d\nbool t\n",
    ),
    ("fuzz/msg/Wide", "wstring w\nwstring<=4 short\nwstring[] many\n"),
    ("fuzz/msg/Nested", "Inner[2] two\nInner[<=3] few\nstring<=3[<=2] tiny\nfloat64[] wide\nOuter[] outers\n"),
    ("fuzz/msg/Empty", ""),
];

fn codecs() -> &'static [Codec] {
    static CODECS: OnceLock<Vec<Codec>> = OnceLock::new();
    CODECS.get_or_init(|| {
        let mut source = MemorySource::new();
        source.insert("fuzz/msg/Inner", "int32 a\nstring b\nfloat64[3] c\n");
        for (name, text) in TYPES {
            source.insert(name, text);
        }
        let mut registry = Registry::new(source);
        let codecs: Vec<Codec> = TYPES.iter().filter_map(|(name, _)| Codec::new(&mut registry, name).ok()).collect();
        assert!(!codecs.is_empty(), "the types of the fuzzing");
        codecs
    })
}

fuzz_target!(|bytes: &[u8]| {
    let Some((&which, bytes)) = bytes.split_first() else { return };
    let all = codecs();
    let c = &all[usize::from(which) % all.len()];
    // Compared as bytes: a value may hold a NaN, which is not equal to itself.
    if let Ok(value) = c.decode(bytes) {
        let again = c.encode(&value).expect("what was decoded encodes");
        let decoded = c.decode(&again).expect("what was encoded decodes");
        assert_eq!(c.encode(&decoded).expect("and encodes again"), again);
    }
});
