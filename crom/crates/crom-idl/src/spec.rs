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

//! In-memory model of interface definitions.

use crate::Error;
use std::fmt;

/// Kind of interface a type name belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum InterfaceKind {
    /// `pkg/msg/Name`
    Msg,
    /// `pkg/srv/Name`
    Srv,
    /// `pkg/action/Name`
    Action,
}

impl InterfaceKind {
    /// Namespace segment and file extension (`msg`, `srv`, `action`).
    pub fn as_str(self) -> &'static str {
        match self {
            InterfaceKind::Msg => "msg",
            InterfaceKind::Srv => "srv",
            InterfaceKind::Action => "action",
        }
    }
}

/// A parsed `pkg/kind/Name` type name.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct TypeName {
    /// Package.
    pub package: String,
    /// Interface kind.
    pub kind: InterfaceKind,
    /// Name, possibly with derived suffixes (`SetBool_Request`).
    pub name: String,
}

impl TypeName {
    /// Parses `pkg/kind/Name`, validating every segment.
    pub fn parse(full: &str) -> Result<Self, Error> {
        let bad = || Error::InvalidTypeName(full.to_string());
        let mut it = full.split('/');
        let (Some(pkg), Some(kind), Some(name), None) = (it.next(), it.next(), it.next(), it.next()) else {
            return Err(bad());
        };
        let kind = match kind {
            "msg" => InterfaceKind::Msg,
            "srv" => InterfaceKind::Srv,
            "action" => InterfaceKind::Action,
            _ => return Err(bad()),
        };
        // Derived names join valid interface names with single underscores.
        if !is_valid_package_name(pkg) || name.is_empty() || !name.split('_').all(is_valid_interface_name) {
            return Err(bad());
        }
        Ok(TypeName { package: pkg.to_string(), kind, name: name.to_string() })
    }

    /// Name of the interface file that defines this type (`SetBool` for `SetBool_Request`).
    pub fn base_name(&self) -> &str {
        self.name.split('_').next().unwrap_or(&self.name)
    }
}

impl fmt::Display for TypeName {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}/{}/{}", self.package, self.kind.as_str(), self.name)
    }
}

/// Primitive types of the `.msg` language.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[allow(missing_docs)]
pub enum Primitive {
    Bool,
    Byte,
    Char,
    Float32,
    Float64,
    Int8,
    Uint8,
    Int16,
    Uint16,
    Int32,
    Uint32,
    Int64,
    Uint64,
}

impl Primitive {
    /// All primitives, in `.msg` keyword order.
    pub const ALL: [Primitive; 13] = [
        Primitive::Bool,
        Primitive::Byte,
        Primitive::Char,
        Primitive::Float32,
        Primitive::Float64,
        Primitive::Int8,
        Primitive::Uint8,
        Primitive::Int16,
        Primitive::Uint16,
        Primitive::Int32,
        Primitive::Uint32,
        Primitive::Int64,
        Primitive::Uint64,
    ];

    /// Keyword in `.msg` files.
    pub fn keyword(self) -> &'static str {
        match self {
            Primitive::Bool => "bool",
            Primitive::Byte => "byte",
            Primitive::Char => "char",
            Primitive::Float32 => "float32",
            Primitive::Float64 => "float64",
            Primitive::Int8 => "int8",
            Primitive::Uint8 => "uint8",
            Primitive::Int16 => "int16",
            Primitive::Uint16 => "uint16",
            Primitive::Int32 => "int32",
            Primitive::Uint32 => "uint32",
            Primitive::Int64 => "int64",
            Primitive::Uint64 => "uint64",
        }
    }

    /// Primitive for a `.msg` keyword.
    pub fn from_keyword(s: &str) -> Option<Self> {
        Primitive::ALL.into_iter().find(|p| p.keyword() == s)
    }

    /// `type_id` of `type_description_interfaces/msg/FieldType`.
    /// `char` is an alias of `uint8` in ROS 2; `byte` is an IDL octet.
    pub fn type_id(self) -> u8 {
        match self {
            Primitive::Int8 => 2,
            Primitive::Uint8 | Primitive::Char => 3,
            Primitive::Int16 => 4,
            Primitive::Uint16 => 5,
            Primitive::Int32 => 6,
            Primitive::Uint32 => 7,
            Primitive::Int64 => 8,
            Primitive::Uint64 => 9,
            Primitive::Float32 => 10,
            Primitive::Float64 => 11,
            Primitive::Bool => 15,
            Primitive::Byte => 16,
        }
    }

    /// Size in bytes; also the CDR alignment.
    pub fn size(self) -> usize {
        match self {
            Primitive::Bool | Primitive::Byte | Primitive::Char | Primitive::Int8 | Primitive::Uint8 => 1,
            Primitive::Int16 | Primitive::Uint16 => 2,
            Primitive::Int32 | Primitive::Uint32 | Primitive::Float32 => 4,
            Primitive::Int64 | Primitive::Uint64 | Primitive::Float64 => 8,
        }
    }
}

/// Element type of a field, without array information.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub enum BaseType {
    /// A primitive.
    Primitive(Primitive),
    /// `string` or `string<=N`.
    String {
        /// Maximum length, if bounded.
        bound: Option<u64>,
    },
    /// `wstring` or `wstring<=N`.
    WString {
        /// Maximum length, if bounded.
        bound: Option<u64>,
    },
    /// Another interface, as a full `pkg/kind/Name`.
    Nested(String),
}

/// How many elements a field holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Arity {
    /// One value.
    Single,
    /// `T[N]`
    Array(u64),
    /// `T[<=N]`
    BoundedSequence(u64),
    /// `T[]`
    UnboundedSequence,
}

/// Complete type of a field.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct FieldType {
    /// Element type.
    pub base: BaseType,
    /// Single value, array or sequence.
    pub arity: Arity,
}

impl FieldType {
    /// Shorthand for a single primitive.
    pub fn primitive(p: Primitive) -> Self {
        FieldType { base: BaseType::Primitive(p), arity: Arity::Single }
    }

    /// Shorthand for a single nested type.
    pub fn nested(full_name: impl Into<String>) -> Self {
        FieldType { base: BaseType::Nested(full_name.into()), arity: Arity::Single }
    }

    /// `type_id` as defined by `type_description_interfaces/msg/FieldType`.
    pub fn type_id(&self) -> u8 {
        let base = match &self.base {
            BaseType::Primitive(p) => p.type_id(),
            BaseType::Nested(_) => 1,
            BaseType::String { bound: None } => 17,
            BaseType::WString { bound: None } => 18,
            BaseType::String { bound: Some(_) } => 21,
            BaseType::WString { bound: Some(_) } => 22,
        };
        base + match self.arity {
            Arity::Single => 0,
            Arity::Array(_) => 48,
            Arity::BoundedSequence(_) => 96,
            Arity::UnboundedSequence => 144,
        }
    }

    /// Array length or sequence bound; 0 otherwise.
    pub fn capacity(&self) -> u64 {
        match self.arity {
            Arity::Array(n) | Arity::BoundedSequence(n) => n,
            Arity::Single | Arity::UnboundedSequence => 0,
        }
    }

    /// Bound of a bounded string; 0 otherwise.
    pub fn string_capacity(&self) -> u64 {
        match self.base {
            BaseType::String { bound: Some(n) } | BaseType::WString { bound: Some(n) } => n,
            _ => 0,
        }
    }

    /// Full name of the nested type; empty otherwise.
    pub fn nested_type_name(&self) -> &str {
        match &self.base {
            BaseType::Nested(n) => n,
            _ => "",
        }
    }

    /// True when a value of this type always has the same size.
    /// Nested types need the registry; this only looks at the field itself.
    pub fn is_bounded_shallow(&self) -> bool {
        let base_ok = !matches!(self.base, BaseType::String { bound: None } | BaseType::WString { bound: None });
        base_ok && self.arity != Arity::UnboundedSequence
    }
}

/// A field of a message.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Field {
    /// Field name.
    pub name: String,
    /// Field type.
    pub ty: FieldType,
    /// Default value text exactly as written, if any. Not part of the type hash.
    pub default: Option<String>,
}

/// Value of a constant.
#[derive(Debug, Clone, PartialEq)]
pub enum ConstValue {
    /// `bool`
    Bool(bool),
    /// Checked integers.
    Int(i64),
    /// Unsigned integers, `byte` and `char`.
    Uint(u64),
    /// `float32` and `float64`.
    Float(f64),
    /// `string` and `wstring`.
    Str(String),
}

/// A constant declared in a message.
#[derive(Debug, Clone, PartialEq)]
pub struct Constant {
    /// Constant name (upper case).
    pub name: String,
    /// Declared type; always single-valued, never nested.
    pub ty: BaseType,
    /// Parsed value.
    pub value: ConstValue,
}

/// One message-like structure: a `.msg`, or a derived part of a service or action.
#[derive(Debug, Clone, PartialEq)]
pub struct MessageSpec {
    /// Full name, `pkg/kind/Name`.
    pub name: String,
    /// Fields in declaration order. May be empty.
    pub fields: Vec<Field>,
    /// Constants in declaration order.
    pub constants: Vec<Constant>,
}

/// `[a-z][a-z0-9_]*` without `__` and without trailing `_`.
pub(crate) fn is_valid_package_name(s: &str) -> bool {
    is_valid_field_name(s)
}

/// Same rule as packages.
pub(crate) fn is_valid_field_name(s: &str) -> bool {
    let b = s.as_bytes();
    !b.is_empty()
        && b[0].is_ascii_lowercase()
        && b.iter().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || *c == b'_')
        && !s.contains("__")
        && !s.ends_with('_')
}

/// `[A-Z][A-Za-z0-9]*`
pub(crate) fn is_valid_interface_name(s: &str) -> bool {
    let b = s.as_bytes();
    !b.is_empty() && b[0].is_ascii_uppercase() && b.iter().all(u8::is_ascii_alphanumeric)
}

/// `[A-Z][A-Z0-9_]*` without `__` and without trailing `_`.
pub(crate) fn is_valid_constant_name(s: &str) -> bool {
    let b = s.as_bytes();
    !b.is_empty()
        && b[0].is_ascii_uppercase()
        && b.iter().all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || *c == b'_')
        && !s.contains("__")
        && !s.ends_with('_')
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn type_name_parse_ok() {
        let t = TypeName::parse("std_msgs/msg/Header").unwrap();
        assert_eq!((t.package.as_str(), t.kind, t.name.as_str()), ("std_msgs", InterfaceKind::Msg, "Header"));
        assert_eq!(t.to_string(), "std_msgs/msg/Header");
        assert_eq!(t.base_name(), "Header");
        let t = TypeName::parse("a/srv/SetBool_Request").unwrap();
        assert_eq!(t.base_name(), "SetBool");
        let t = TypeName::parse("a1_b/action/Fib_SendGoal_Event").unwrap();
        assert_eq!((t.kind, t.base_name()), (InterfaceKind::Action, "Fib"));
    }

    #[test]
    fn type_name_parse_rejects() {
        for bad in [
            "",
            "Header",
            "std_msgs/Header",
            "std_msgs/msg/",
            "/msg/Header",
            "std_msgs/foo/Header",
            "std_msgs/msg/Header/x",
            "Std/msg/Header",
            "std__msgs/msg/Header",
            "std_/msg/Header",
            "1std/msg/Header",
            "std_msgs/msg/header",
            "std_msgs/msg/He-ader",
            "std_msgs/msg/_Header",
            "std_msgs/msg/Header_",
            "std_msgs/msg/A__B",
            "std_msgs/msg/A_b",
            "std msgs/msg/A",
            "std_msgs/msg/Ñ",
        ] {
            assert_eq!(TypeName::parse(bad), Err(Error::InvalidTypeName(bad.to_string())), "{bad:?}");
        }
    }

    #[test]
    fn primitive_table_is_consistent() {
        for p in Primitive::ALL {
            assert_eq!(Primitive::from_keyword(p.keyword()), Some(p));
            assert!([1, 2, 4, 8].contains(&p.size()));
        }
        assert_eq!(Primitive::from_keyword("string"), None);
        assert_eq!(Primitive::from_keyword("Bool"), None);
        assert_eq!(Primitive::from_keyword(""), None);
        // char aliases uint8; every other id is distinct.
        assert_eq!(Primitive::Char.type_id(), Primitive::Uint8.type_id());
        let mut ids: Vec<u8> = Primitive::ALL.iter().filter(|p| **p != Primitive::Char).map(|p| p.type_id()).collect();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), 12);
    }

    // The ids are an external contract (FieldType.msg); pin every one.
    #[test]
    fn type_ids_match_ros() {
        let single = |b| FieldType { base: b, arity: Arity::Single };
        assert_eq!(single(BaseType::Nested("a/msg/B".into())).type_id(), 1);
        let expect = [
            (Primitive::Int8, 2),
            (Primitive::Uint8, 3),
            (Primitive::Int16, 4),
            (Primitive::Uint16, 5),
            (Primitive::Int32, 6),
            (Primitive::Uint32, 7),
            (Primitive::Int64, 8),
            (Primitive::Uint64, 9),
            (Primitive::Float32, 10),
            (Primitive::Float64, 11),
            (Primitive::Char, 3),
            (Primitive::Bool, 15),
            (Primitive::Byte, 16),
        ];
        for (p, id) in expect {
            assert_eq!(FieldType::primitive(p).type_id(), id, "{p:?}");
        }
        assert_eq!(single(BaseType::String { bound: None }).type_id(), 17);
        assert_eq!(single(BaseType::WString { bound: None }).type_id(), 18);
        assert_eq!(single(BaseType::String { bound: Some(3) }).type_id(), 21);
        assert_eq!(single(BaseType::WString { bound: Some(3) }).type_id(), 22);
        let f = |arity| FieldType { base: BaseType::Primitive(Primitive::Float64), arity };
        assert_eq!(f(Arity::Array(9)).type_id(), 59);
        assert_eq!(f(Arity::BoundedSequence(9)).type_id(), 107);
        assert_eq!(f(Arity::UnboundedSequence).type_id(), 155);
    }

    #[test]
    fn capacities() {
        let t = FieldType { base: BaseType::String { bound: Some(5) }, arity: Arity::BoundedSequence(7) };
        assert_eq!((t.capacity(), t.string_capacity(), t.nested_type_name()), (7, 5, ""));
        let t = FieldType { base: BaseType::Nested("a/msg/B".into()), arity: Arity::Array(u64::MAX) };
        assert_eq!((t.capacity(), t.string_capacity(), t.nested_type_name()), (u64::MAX, 0, "a/msg/B"));
        let t = FieldType { base: BaseType::WString { bound: None }, arity: Arity::UnboundedSequence };
        assert_eq!((t.capacity(), t.string_capacity()), (0, 0));
        assert_eq!(FieldType::primitive(Primitive::Bool).capacity(), 0);
    }

    #[test]
    fn shallow_boundedness() {
        let ft = |base, arity| FieldType { base, arity };
        assert!(FieldType::primitive(Primitive::Int8).is_bounded_shallow());
        assert!(ft(BaseType::String { bound: Some(1) }, Arity::BoundedSequence(2)).is_bounded_shallow());
        assert!(ft(BaseType::Nested("a/msg/B".into()), Arity::Array(2)).is_bounded_shallow());
        assert!(!ft(BaseType::String { bound: None }, Arity::Single).is_bounded_shallow());
        assert!(!ft(BaseType::WString { bound: None }, Arity::Array(2)).is_bounded_shallow());
        assert!(!ft(BaseType::Primitive(Primitive::Int8), Arity::UnboundedSequence).is_bounded_shallow());
    }

    #[test]
    fn name_rules() {
        for ok in ["a", "a1", "a_b", "abc_d1_e"] {
            assert!(is_valid_field_name(ok), "{ok}");
        }
        for bad in ["", "A", "1a", "_a", "a_", "a__b", "aB", "a-b", "a b", "ñ"] {
            assert!(!is_valid_field_name(bad), "{bad}");
        }
        for ok in ["A", "Ab", "A1", "ABc9"] {
            assert!(is_valid_interface_name(ok), "{ok}");
        }
        for bad in ["", "a", "1A", "A_b", "A-b", "A b"] {
            assert!(!is_valid_interface_name(bad), "{bad}");
        }
        for ok in ["A", "AB", "A_B", "A1", "A_1"] {
            assert!(is_valid_constant_name(ok), "{ok}");
        }
        for bad in ["", "a", "1A", "_A", "A_", "A__B", "Ab", "A-B"] {
            assert!(!is_valid_constant_name(bad), "{bad}");
        }
    }
}
