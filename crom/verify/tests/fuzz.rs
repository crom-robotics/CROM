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

//! Fuzzing of what reads data from outside (Aud-19), with proptest: random and mutated input
//! into the CDR decoder, the parser of `.msg` and the YAML of parameter and system files.
//! Whatever comes in, the answer is `Ok` or `Err`: never a panic, never memory taken for a
//! length that the bytes do not have. Longer runs, guided by coverage: `crom/fuzz`.
#![cfg(not(loom))]

use crom_idl::cdr::Codec;
use crom_idl::{parse_msg, MemorySource, Registry};
use proptest::prelude::*;

// Types with what a decoder must bound: nesting, strings, sequences, bounded and fixed.
const INNER: &str = "int32 a\nstring b\nfloat64[3] c\n";
const OUTER: &str =
    "Inner[] items\nuint8[] data\nstring<=5 short\nint64[<=4] bounded\nbool flag\nInner one\nstring[] names\n";

fn codec() -> Codec {
    let mut source = MemorySource::new();
    source.insert("fuzz/msg/Inner", INNER);
    source.insert("fuzz/msg/Outer", OUTER);
    Codec::new(&mut Registry::new(source), "fuzz/msg/Outer").unwrap()
}

// A message of the type with something in every field, to mutate.
fn sample(codec: &Codec) -> Vec<u8> {
    codec.encode(&codec.zero()).unwrap()
}

// Decoded, it encodes and decodes to the same: what a reader gets, a writer can say again.
fn decode_is_stable(codec: &Codec, bytes: &[u8]) {
    // Compared as bytes: a value may hold a NaN, which is not equal to itself.
    if let Ok(value) = codec.decode(bytes) {
        let again = codec.encode(&value).expect("what was decoded encodes");
        let decoded = codec.decode(&again).expect("what was encoded decodes");
        assert_eq!(codec.encode(&decoded).expect("and encodes again"), again);
    }
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 2000, ..ProptestConfig::default() })]

    #[test]
    fn cdr_of_random_bytes(bytes in proptest::collection::vec(any::<u8>(), 0..512)) {
        decode_is_stable(&codec(), &bytes);
    }

    #[test]
    fn cdr_mutated(flips in proptest::collection::vec((any::<usize>(), any::<u8>()), 1..8), cut in any::<usize>()) {
        let c = codec();
        let mut bytes = sample(&c);
        for (at, byte) in flips {
            let at = at % bytes.len();
            bytes[at] = byte;
        }
        let keep = cut % (bytes.len() + 1);
        decode_is_stable(&c, &bytes[..keep]);
        decode_is_stable(&c, &bytes);
    }

    #[test]
    fn msg_of_random_text(text in "[ -~\n\t]{0,200}") {
        let _ = parse_msg("fuzz", "M", &text);
    }

    #[test]
    fn msg_mutated(at in any::<usize>(), insert in "[ -~\n]{0,12}") {
        let mut text = OUTER.to_string();
        let mut at = at % (text.len() + 1);
        while !text.is_char_boundary(at) {
            at -= 1;
        }
        text.insert_str(at, &insert);
        let _ = parse_msg("fuzz", "M", &text);
    }

    #[test]
    fn yaml_of_random_text(text in "[ -~\n\t]{0,300}") {
        let _ = crom_core::yaml::parse(&text);
        let _ = crom_core::yaml::parameters_for(&text, "/node");
        let _ = crom_core::yaml::node_patterns(&text);
        let _ = crom_core::yaml::unquoted(&text);
    }

    #[test]
    fn yaml_mutated(at in any::<usize>(), insert in "[ -~\n]{0,16}") {
        let base = "system: s\nmachines:\n  m:\n    ssh: h\n    processes:\n      p: {run: 'x y', after: [a, \"b c\"]}\n\
                    /node:\n  ros__parameters:\n    l: [1, 'a, b', \"c\\\"d\"]\n    q: 'it''s'\n";
        let mut text = base.to_string();
        let mut at = at % (text.len() + 1);
        while !text.is_char_boundary(at) {
            at -= 1;
        }
        text.insert_str(at, &insert);
        let _ = crom_core::yaml::parse(&text);
        let _ = crom_core::yaml::parameters_for(&text, "/node");
    }

    #[test]
    fn quoted_text_reads_back(text in "\\PC{0,40}") {
        let written = crom_core::yaml::quoted(&text);
        prop_assert_eq!(crom_core::yaml::unquoted(&written), text);
    }
}

// The classic: a length far longer than the bytes. Refused, without taking memory for it.
#[test]
fn a_length_longer_than_the_message_takes_no_memory() {
    let c = codec();
    let mut bytes = crom_idl::cdr::HEADER_LE.to_vec();
    bytes.extend_from_slice(&u32::MAX.to_le_bytes());
    bytes.extend_from_slice(&[0; 16]);
    assert!(c.decode(&bytes).is_err());
}
