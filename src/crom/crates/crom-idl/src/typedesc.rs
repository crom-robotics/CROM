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

//! ROS 2 type descriptions and `RIHS01` type hashes.

use crate::sha256;
use crate::{Field, FieldType, MessageSpec, Primitive};
use std::fmt;

/// Field ROS adds to structures without members.
pub const EMPTY_STRUCT_FIELD: &str = "structure_needs_at_least_one_member";

/// Description of one structure, as `type_description_interfaces/msg/IndividualTypeDescription`.
#[derive(Debug, Clone, PartialEq)]
pub struct IndividualTypeDescription {
    /// Full type name.
    pub type_name: String,
    /// Fields; never empty.
    pub fields: Vec<Field>,
}

impl IndividualTypeDescription {
    /// Builds the description of a structure, adding the placeholder member if it is empty.
    pub fn from_spec(spec: &MessageSpec) -> Self {
        let mut fields = spec.fields.clone();
        if fields.is_empty() {
            fields.push(Field {
                name: EMPTY_STRUCT_FIELD.to_string(),
                ty: FieldType::primitive(Primitive::Uint8),
                default: None,
            });
        }
        IndividualTypeDescription { type_name: spec.name.clone(), fields }
    }

    fn write_json(&self, out: &mut String) {
        out.push_str("{\"type_name\": ");
        write_json_string(out, &self.type_name);
        out.push_str(", \"fields\": [");
        for (i, f) in self.fields.iter().enumerate() {
            if i > 0 {
                out.push_str(", ");
            }
            out.push_str("{\"name\": ");
            write_json_string(out, &f.name);
            out.push_str(", \"type\": {\"type_id\": ");
            out.push_str(&f.ty.type_id().to_string());
            out.push_str(", \"capacity\": ");
            out.push_str(&f.ty.capacity().to_string());
            out.push_str(", \"string_capacity\": ");
            out.push_str(&f.ty.string_capacity().to_string());
            out.push_str(", \"nested_type_name\": ");
            write_json_string(out, f.ty.nested_type_name());
            out.push_str("}}");
        }
        out.push_str("]}");
    }
}

/// A type with every type it references, as `type_description_interfaces/msg/TypeDescription`.
#[derive(Debug, Clone, PartialEq)]
pub struct TypeDescription {
    /// The type itself.
    pub type_description: IndividualTypeDescription,
    /// Transitively referenced types, sorted by name, without duplicates.
    pub referenced_type_descriptions: Vec<IndividualTypeDescription>,
}

impl TypeDescription {
    /// The exact text ROS 2 hashes: the description as JSON, without default
    /// values, with `", "` and `": "` separators and keys in declaration order.
    pub fn hashable_json(&self) -> String {
        let mut out = String::with_capacity(256);
        out.push_str("{\"type_description\": ");
        self.type_description.write_json(&mut out);
        out.push_str(", \"referenced_type_descriptions\": [");
        for (i, t) in self.referenced_type_descriptions.iter().enumerate() {
            if i > 0 {
                out.push_str(", ");
            }
            t.write_json(&mut out);
        }
        out.push_str("]}");
        out
    }

    /// True when the type holds, directly or in a nested type, an unbounded
    /// sequence of `uint8` (image pixels, point cloud data, raw buffers).
    ///
    /// ROS 2 Rolling moves such types over per-backend channels: see
    /// `crom_zenoh::protocol`. Observed, not specified: `byte[]`, `int8[]`,
    /// bounded sequences and arrays do not count.
    pub fn has_byte_buffer(&self) -> bool {
        const UINT8_UNBOUNDED_SEQUENCE: u8 = 3 + 144;
        std::iter::once(&self.type_description)
            .chain(&self.referenced_type_descriptions)
            .any(|t| t.fields.iter().any(|f| f.ty.type_id() == UINT8_UNBOUNDED_SEQUENCE))
    }

    /// ROS 2 type hash, version 1.
    pub fn hash(&self) -> TypeHash {
        TypeHash(sha256::digest(self.hashable_json().as_bytes()))
    }
}

/// A version-1 ROS interface hash (`RIHS01_<sha256 hex>`).
#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct TypeHash(pub [u8; 32]);

impl TypeHash {
    /// Prefix of the text form.
    pub const PREFIX: &'static str = "RIHS01_";

    /// Parses `RIHS01_<64 lowercase or uppercase hex digits>`.
    pub fn parse(s: &str) -> Option<Self> {
        let hex = s.strip_prefix(Self::PREFIX)?.as_bytes();
        if hex.len() != 64 {
            return None;
        }
        let nibble = |c: u8| match c {
            b'0'..=b'9' => Some(c - b'0'),
            b'a'..=b'f' => Some(c - b'a' + 10),
            b'A'..=b'F' => Some(c - b'A' + 10),
            _ => None,
        };
        let mut out = [0u8; 32];
        for (i, pair) in hex.chunks_exact(2).enumerate() {
            out[i] = (nibble(pair[0])? << 4) | nibble(pair[1])?;
        }
        Some(TypeHash(out))
    }
}

impl fmt::Display for TypeHash {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}{}", Self::PREFIX, sha256::to_hex(&self.0))
    }
}

impl fmt::Debug for TypeHash {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{self}")
    }
}

// JSON string with Python's `ensure_ascii=True` escaping.
fn write_json_string(out: &mut String, s: &str) {
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            '\u{08}' => out.push_str("\\b"),
            '\u{0c}' => out.push_str("\\f"),
            c if (c as u32) < 0x20 || (c as u32) > 0x7e => {
                let mut buf = [0u16; 2];
                for unit in c.encode_utf16(&mut buf) {
                    out.push_str(&format!("\\u{unit:04x}"));
                }
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::parse_msg;

    fn describe(text: &str) -> IndividualTypeDescription {
        IndividualTypeDescription::from_spec(&parse_msg("pkg", "Foo", text).unwrap())
    }

    // builtin_interfaces/msg/Time: JSON and hash taken from a ROS 2 Rolling install.
    #[test]
    fn time_matches_ros() {
        let spec = parse_msg("builtin_interfaces", "Time", "int32 sec\nuint32 nanosec\n").unwrap();
        let td = TypeDescription {
            type_description: IndividualTypeDescription::from_spec(&spec),
            referenced_type_descriptions: vec![],
        };
        assert_eq!(
            td.hashable_json(),
            concat!(
                "{\"type_description\": {\"type_name\": \"builtin_interfaces/msg/Time\", \"fields\": [",
                "{\"name\": \"sec\", \"type\": {\"type_id\": 6, \"capacity\": 0, \"string_capacity\": 0, ",
                "\"nested_type_name\": \"\"}}, ",
                "{\"name\": \"nanosec\", \"type\": {\"type_id\": 7, \"capacity\": 0, \"string_capacity\": 0, ",
                "\"nested_type_name\": \"\"}}]}, \"referenced_type_descriptions\": []}"
            )
        );
        assert_eq!(td.hash().to_string(), "RIHS01_b106235e25a4c5ed35098aa0a61a3ee9c9b18d197f398b0e4206cea9acf9c197");
    }

    #[test]
    fn empty_structure_gets_placeholder() {
        let d = describe("# nothing\n");
        assert_eq!(d.fields.len(), 1);
        assert_eq!(d.fields[0].name, EMPTY_STRUCT_FIELD);
        assert_eq!(d.fields[0].ty.type_id(), 3);
        // Constants alone do not count as members.
        assert_eq!(describe("int8 A=1").fields[0].name, EMPTY_STRUCT_FIELD);
        // A real field suppresses it.
        assert_eq!(describe("int8 a").fields.len(), 1);
        assert_eq!(describe("int8 a").fields[0].name, "a");
    }

    // Defaults and constants are not part of the hash; names, types and order are.
    #[test]
    fn hash_sensitivity() {
        let h = |text: &str| {
            TypeDescription { type_description: describe(text), referenced_type_descriptions: vec![] }.hash()
        };
        let base = h("int32 a\nfloat64 b");
        assert_eq!(base, h("int32 a 5\nfloat64 b 1.0\nint8 K=3\n# c"));
        assert_ne!(base, h("float64 b\nint32 a"));
        assert_ne!(base, h("int32 a\nfloat64 c"));
        assert_ne!(base, h("int32 a\nfloat32 b"));
        assert_ne!(base, h("int32 a\nfloat64[] b"));
        assert_ne!(base, h("int32 a\nfloat64[1] b"));
        assert_ne!(h("int8[2] a"), h("int8[3] a"));
        assert_ne!(h("int8[2] a"), h("int8[<=2] a"));
        assert_ne!(h("string<=2 a"), h("string<=3 a"));
        assert_ne!(h("string a"), h("wstring a"));
        // char and uint8 are the same type for ROS.
        assert_eq!(h("char a"), h("uint8 a"));
        assert_ne!(h("byte a"), h("uint8 a"));
    }

    #[test]
    fn referenced_types_change_the_hash() {
        let main = describe("Bar b");
        let bar = |text: &str| IndividualTypeDescription::from_spec(&parse_msg("pkg", "Bar", text).unwrap());
        let h = |r: IndividualTypeDescription| {
            TypeDescription { type_description: main.clone(), referenced_type_descriptions: vec![r] }.hash()
        };
        assert_ne!(h(bar("int8 x")), h(bar("int16 x")));
        assert_eq!(h(bar("int8 x")), h(bar("int8 x 3")));
    }

    #[test]
    fn byte_buffer_detection() {
        let has = |text: &str| {
            TypeDescription { type_description: describe(text), referenced_type_descriptions: vec![] }.has_byte_buffer()
        };
        assert!(has("uint8[] data"));
        assert!(has("int32 a\nuint8[] data\nbool b"));
        // char is uint8 for ROS.
        assert!(has("char[] data"));
        for no in [
            "",
            "uint8 data",
            "uint8[4] data",
            "uint8[<=4] data",
            "byte[] data",
            "int8[] data",
            "float32[] data",
            "string data",
            "Bar[] items",
        ] {
            assert!(!has(no), "{no:?}");
        }
        // Found in a nested type too.
        let nested = IndividualTypeDescription::from_spec(&parse_msg("pkg", "Bar", "uint8[] data").unwrap());
        let outer = TypeDescription { type_description: describe("Bar b"), referenced_type_descriptions: vec![nested] };
        assert!(outer.has_byte_buffer());
    }

    #[test]
    fn type_hash_text_round_trip() {
        let h = TypeHash(sha256::digest(b"x"));
        let s = h.to_string();
        assert_eq!(s.len(), 7 + 64);
        assert_eq!(TypeHash::parse(&s), Some(h));
        assert_eq!(format!("{h:?}"), s);
        let upper = format!("RIHS01_{}", s[7..].to_uppercase());
        assert_eq!(TypeHash::parse(&upper), Some(h));
    }

    #[test]
    fn type_hash_parse_rejects() {
        let good = TypeHash([0xab; 32]).to_string();
        for bad in [
            String::new(),
            "RIHS01_".to_string(),
            good[7..].to_string(),
            good.replace("RIHS01_", "RIHS02_"),
            good.replace("RIHS01_", "rihs01_"),
            good[..good.len() - 1].to_string(),
            format!("{good}0"),
            format!("{}g", &good[..good.len() - 1]),
            format!("{}é", &good[..good.len() - 2]),
        ] {
            assert_eq!(TypeHash::parse(&bad), None, "{bad:?}");
        }
        assert_eq!(TypeHash::parse(&TypeHash([0; 32]).to_string()), Some(TypeHash([0; 32])));
        assert_eq!(TypeHash::parse(&TypeHash([0xff; 32]).to_string()), Some(TypeHash([0xff; 32])));
    }

    #[test]
    fn json_string_escaping_matches_python() {
        let esc = |s: &str| {
            let mut o = String::new();
            write_json_string(&mut o, s);
            o
        };
        assert_eq!(esc(""), "\"\"");
        assert_eq!(esc("a/b_C1"), "\"a/b_C1\"");
        assert_eq!(esc("\"\\"), "\"\\\"\\\\\"");
        assert_eq!(esc("\n\r\t\u{8}\u{c}"), "\"\\n\\r\\t\\b\\f\"");
        assert_eq!(esc("\u{1}\u{1f}"), "\"\\u0001\\u001f\"");
        assert_eq!(esc("ñ€"), "\"\\u00f1\\u20ac\"");
        assert_eq!(esc("😀"), "\"\\ud83d\\ude00\"");
        assert_eq!(esc("\u{7f}"), "\"\\u007f\"");
        assert_eq!(esc("~ "), "\"~ \"");
    }
}
