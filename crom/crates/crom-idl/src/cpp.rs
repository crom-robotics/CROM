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

//! C++ code generation for messages.
//!
//! For each type, and for every type it contains, one header where ROS 2 has its own
//! (`<package>/msg/<name in lower case>.hpp`, the type `<package>::msg::<Name>`): code
//! written for ROS 2 names its messages the same way. It is a plain structure: its
//! fields (as `std::string`,
//! `std::vector` and `std::array`), its constants, the default values of the
//! definition, comparison, and `encode`/`decode` in CDR over the small runtime
//! of `crom/cdr.hpp`. Headers only: there is nothing to link.
//!
//! The structures are not the ones `rosidl` generates (`<package>::msg::<Name>`):
//! both can be used in the same program.

use crate::{
    Arity, BaseType, ConstValue, Error, Field, InterfaceKind, MessageSpec, Primitive, Registry, Source, TypeName,
};
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

const KEYWORDS: &[&str] = &[
    "alignas",
    "alignof",
    "and",
    "and_eq",
    "asm",
    "auto",
    "bitand",
    "bitor",
    "bool",
    "break",
    "case",
    "catch",
    "char",
    "char8_t",
    "char16_t",
    "char32_t",
    "class",
    "compl",
    "concept",
    "const",
    "consteval",
    "constexpr",
    "constinit",
    "const_cast",
    "continue",
    "co_await",
    "co_return",
    "co_yield",
    "decltype",
    "default",
    "delete",
    "do",
    "double",
    "dynamic_cast",
    "else",
    "enum",
    "explicit",
    "export",
    "extern",
    "false",
    "float",
    "for",
    "friend",
    "goto",
    "if",
    "inline",
    "int",
    "long",
    "mutable",
    "namespace",
    "new",
    "noexcept",
    "not",
    "not_eq",
    "nullptr",
    "operator",
    "or",
    "or_eq",
    "private",
    "protected",
    "public",
    "register",
    "reinterpret_cast",
    "requires",
    "return",
    "short",
    "signed",
    "sizeof",
    "static",
    "static_assert",
    "static_cast",
    "struct",
    "switch",
    "template",
    "this",
    "thread_local",
    "throw",
    "true",
    "try",
    "typedef",
    "typeid",
    "typename",
    "union",
    "unsigned",
    "using",
    "virtual",
    "void",
    "volatile",
    "wchar_t",
    "while",
    "xor",
    "xor_eq",
    // Names the generated structure uses itself.
    "encode",
    "decode",
    "TYPE",
];

/// The number of the layout of the generated C++ types: part of their linker names (an inline
/// namespace), so that two libraries built with two layouts of one type do not link (D-198).
/// It changes only when the C++ generated from an unchanged definition changes shape.
pub const LAYOUT: u32 = 1;

// A field name as a C++ identifier.
fn ident(name: &str) -> String {
    if KEYWORDS.contains(&name) || name == "TYPE_HASH" {
        format!("{name}_")
    } else {
        name.to_string()
    }
}

fn prim_type(p: Primitive) -> &'static str {
    match p {
        Primitive::Bool => "bool",
        Primitive::Byte | Primitive::Char | Primitive::Uint8 => "std::uint8_t",
        Primitive::Int8 => "std::int8_t",
        Primitive::Int16 => "std::int16_t",
        Primitive::Uint16 => "std::uint16_t",
        Primitive::Int32 => "std::int32_t",
        Primitive::Uint32 => "std::uint32_t",
        Primitive::Int64 => "std::int64_t",
        Primitive::Uint64 => "std::uint64_t",
        Primitive::Float32 => "float",
        Primitive::Float64 => "double",
    }
}

fn err(interface: &str, message: String) -> Error {
    Error::Parse { interface: interface.to_string(), line: 0, message }
}

// A C++ string literal.
fn literal(text: &str) -> String {
    let mut out = String::from("\"");
    for b in text.bytes() {
        match b {
            b'"' => out.push_str("\\\""),
            b'\\' => out.push_str("\\\\"),
            b'\n' => out.push_str("\\n"),
            b'\t' => out.push_str("\\t"),
            // Octal escapes end after three digits whatever follows, unlike hexadecimal ones.
            0x20..=0x7e => out.push(b as char),
            other => {
                let _ = write!(out, "\\{other:03o}");
            }
        }
    }
    out.push('"');
    out
}

fn float_literal(v: f64, single: bool) -> String {
    if v.is_nan() {
        return format!("std::numeric_limits<{}>::quiet_NaN()", if single { "float" } else { "double" });
    }
    if v.is_infinite() {
        let sign = if v < 0.0 { "-" } else { "" };
        return format!("{sign}std::numeric_limits<{}>::infinity()", if single { "float" } else { "double" });
    }
    // `{:?}` always has a decimal point or an exponent: a valid floating literal.
    format!("{v:?}{}", if single { "f" } else { "" })
}

fn int_literal(v: i128, p: Primitive) -> String {
    match p {
        // The most negative 64-bit value has no literal of its own.
        Primitive::Int64 if v == i128::from(i64::MIN) => "(-9223372036854775807LL - 1)".to_string(),
        Primitive::Int64 => format!("{v}LL"),
        Primitive::Uint64 => format!("{v}ULL"),
        Primitive::Uint32 => format!("{v}U"),
        _ => v.to_string(),
    }
}

/// The name of a type as ROS 2 writes it in file names: `LaserScan` is `laser_scan`,
/// `PointCloud2` is `point_cloud2`, `TFMessage` is `tf_message`.
pub fn snake_case(name: &str) -> String {
    let chars: Vec<char> = name.chars().collect();
    // An underscore before an upper case letter followed by lower case ones, unless it
    // starts the name; then one between a lower case letter or digit and an upper case one.
    let mut first = String::with_capacity(name.len() + 4);
    for (i, c) in chars.iter().enumerate() {
        let starts_word = c.is_ascii_uppercase() && chars.get(i + 1).is_some_and(char::is_ascii_lowercase);
        if i > 0 && starts_word {
            first.push('_');
        }
        first.push(*c);
    }
    let chars: Vec<char> = first.chars().collect();
    let mut out = String::with_capacity(first.len() + 4);
    for (i, c) in chars.iter().enumerate() {
        let after_lower = i > 0 && (chars[i - 1].is_ascii_lowercase() || chars[i - 1].is_ascii_digit());
        if c.is_ascii_uppercase() && after_lower {
            out.push('_');
        }
        out.push(c.to_ascii_lowercase());
    }
    out
}

/// Where the header of a type goes, relative to the output directory: where ROS 2 puts
/// its own, under `crom/` (D-93): `crom/<package>/<kind>/<name in lower case>.hpp`, so that
/// a program can include both.
pub fn header_path(full_name: &str) -> Result<String, Error> {
    let t = TypeName::parse(full_name)?;
    Ok(format!("crom/{}/{}/{}.hpp", t.package, t.kind.as_str(), snake_case(&t.name)))
}

/// Where the conversions of a type to and from its ROS 2 (rosidl) one go:
/// `crom/ros/<package>/<kind>/<name in lower case>.hpp`.
pub fn ros_header_path(full_name: &str) -> Result<String, Error> {
    let t = TypeName::parse(full_name)?;
    Ok(format!("crom/ros/{}/{}/{}.hpp", t.package, t.kind.as_str(), snake_case(&t.name)))
}

// `::crom::<package>::<kind>::<Name>` (D-93): the name of ROS 2, inside `crom`.
fn cpp_name(full_name: &str) -> String {
    // Names come from the registry, which parsed them: the other way is only for its form.
    match TypeName::parse(full_name) {
        Ok(t) => format!("::crom::{}::{}::{}", t.package, t.kind.as_str(), t.name),
        Err(_) => format!("::crom::{}", full_name.replace('/', "::")),
    }
}

// `::<package>::<kind>::<Name>`: the type of ROS 2 (rosidl) with the same name.
fn ros_name(full_name: &str) -> String {
    match TypeName::parse(full_name) {
        Ok(t) => format!("::{}::{}::{}", t.package, t.kind.as_str(), t.name),
        Err(_) => format!("::{}", full_name.replace('/', "::")),
    }
}

struct Generator {
    specs: BTreeMap<String, MessageSpec>,
    hashes: BTreeMap<String, String>,
}

fn is_byte(base: &BaseType) -> bool {
    matches!(base, BaseType::Primitive(Primitive::Byte | Primitive::Char | Primitive::Uint8))
}

impl Generator {
    // Whether the view of a type borrows from the message: it has strings or byte buffers,
    // itself or in what it contains (D-128, as `View` in Rust).
    fn borrows(&self, name: &str) -> bool {
        self.specs.get(name).is_some_and(|spec| {
            spec.fields.iter().any(|f| match &f.ty.base {
                BaseType::String { .. } => true,
                // Decoded from UTF-16: never borrowed.
                BaseType::WString { .. } => false,
                b if is_byte(b) => f.ty.arity != Arity::Single,
                BaseType::Nested(n) => self.borrows(n),
                BaseType::Primitive(_) => false,
            })
        })
    }

    fn view_elem_type(base: &BaseType) -> String {
        match base {
            BaseType::String { .. } => "std::string_view".to_string(),
            BaseType::WString { .. } => "std::string".to_string(),
            BaseType::Nested(n) => format!("{}::View", cpp_name(n)),
            BaseType::Primitive(_) => Self::elem_type(base),
        }
    }

    fn view_field_type(f: &Field) -> String {
        if is_byte(&f.ty.base) && f.ty.arity != Arity::Single {
            return "::crom::cdr::Bytes".to_string();
        }
        let base = Self::view_elem_type(&f.ty.base);
        match f.ty.arity {
            Arity::Single => base,
            Arity::Array(n) => format!("std::array<{base}, {n}>"),
            Arity::BoundedSequence(_) | Arity::UnboundedSequence => format!("std::vector<{base}>"),
        }
    }

    // Reading a field of a view: byte buffers are borrowed; the rest reads as in the type,
    // with views for strings and contained types.
    fn view_read_field(f: &Field) -> String {
        let name = ident(&f.name);
        if !is_byte(&f.ty.base) || f.ty.arity == Arity::Single {
            return Self::read_field(f);
        }
        match f.ty.arity {
            Arity::Array(n) => format!("reader_.bytes({name}, {n}ULL);"),
            Arity::BoundedSequence(b) => {
                format!("reader_.bytes({name}); reader_.bound({name}.size(), {b}ULL, {});", literal(&f.name))
            }
            _ => format!("reader_.bytes({name});"),
        }
    }

    // The view of a type: its fields read in place, strings and byte buffers borrowing from
    // the message (valid while it is); `View` is the type itself when nothing borrows.
    fn view(&self, spec: &MessageSpec, name: &str) -> String {
        if !self.borrows(&spec.name) {
            return format!("  /// Read in place: nothing to borrow, so the value itself.\n  using View = {name};\n");
        }
        let mut out = String::from(
            "  /// Read in place: strings and byte buffers borrow from the message, which must outlive it.\n  \
             struct View\n  {\n",
        );
        for f in &spec.fields {
            let _ = writeln!(out, "    {} {}{{}};", Self::view_field_type(f), ident(&f.name));
        }
        out.push_str(
            "\n    /// Reads the fields from CDR without copying strings or byte buffers.\n    \
                      void decode(::crom::cdr::Reader & reader_)\n    {\n",
        );
        for f in &spec.fields {
            let _ = writeln!(out, "      {}", Self::view_read_field(f));
        }
        out.push_str("    }\n  };\n");
        out
    }

    fn elem_type(base: &BaseType) -> String {
        match base {
            BaseType::Primitive(p) => prim_type(*p).to_string(),
            BaseType::String { .. } | BaseType::WString { .. } => "std::string".to_string(),
            BaseType::Nested(n) => cpp_name(n),
        }
    }

    fn field_type(f: &Field) -> String {
        let base = Self::elem_type(&f.ty.base);
        match f.ty.arity {
            Arity::Single => base,
            Arity::Array(n) => format!("std::array<{base}, {n}>"),
            Arity::BoundedSequence(_) | Arity::UnboundedSequence => format!("std::vector<{base}>"),
        }
    }

    // Initialiser of a field: the default of the definition for a single primitive
    // or string, zero (or empty) otherwise.
    fn initialiser(type_name: &str, f: &Field) -> Result<String, Error> {
        let (Some(text), Arity::Single) = (&f.default, f.ty.arity) else { return Ok("{}".to_string()) };
        let bad = || err(type_name, format!("field '{}': cannot use the default value '{text}'", f.name));
        Ok(match &f.ty.base {
            BaseType::Primitive(Primitive::Bool) => match text.as_str() {
                "true" | "True" | "1" => "{true}".to_string(),
                "false" | "False" | "0" => "{false}".to_string(),
                _ => return Err(bad()),
            },
            BaseType::Primitive(p @ (Primitive::Float32 | Primitive::Float64)) => {
                let v: f64 = text.parse().map_err(|_| bad())?;
                format!("{{{}}}", float_literal(v, *p == Primitive::Float32))
            }
            BaseType::Primitive(p) => {
                let v: i128 = text.parse().map_err(|_| bad())?;
                format!("{{{}}}", int_literal(v, *p))
            }
            BaseType::String { .. } | BaseType::WString { .. } => {
                let t = text.as_str();
                let quoted = t.len() >= 2
                    && ((t.starts_with('"') && t.ends_with('"')) || (t.starts_with('\'') && t.ends_with('\'')));
                format!("{{{}}}", literal(if quoted { &t[1..t.len() - 1] } else { t }))
            }
            BaseType::Nested(_) => "{}".to_string(),
        })
    }

    fn constant(c: &crate::Constant) -> String {
        let name = ident(&c.name);
        match (&c.ty, &c.value) {
            (BaseType::Primitive(p), ConstValue::Bool(v)) => {
                format!("  static constexpr {} {name} = {v};\n", prim_type(*p))
            }
            (BaseType::Primitive(p), ConstValue::Int(v)) => {
                format!("  static constexpr {} {name} = {};\n", prim_type(*p), int_literal(i128::from(*v), *p))
            }
            (BaseType::Primitive(p), ConstValue::Uint(v)) => {
                format!("  static constexpr {} {name} = {};\n", prim_type(*p), int_literal(i128::from(*v), *p))
            }
            (BaseType::Primitive(p), ConstValue::Float(v)) => {
                // Not constexpr-friendly in every case (NaN, infinity go through <limits>, which is).
                format!(
                    "  static constexpr {} {name} = {};\n",
                    prim_type(*p),
                    float_literal(*v, *p == Primitive::Float32)
                )
            }
            (_, ConstValue::Str(v)) => format!("  static constexpr const char * {name} = {};\n", literal(v)),
            // The parser only pairs primitives with their own kind of value.
            (_, other) => format!("  static constexpr const char * {name} = {};\n", literal(&format!("{other:?}"))),
        }
    }

    // Statement writing one element named `x`. Names the generated code introduces end in
    // an underscore, which no field name can: a field may be called `w`, `r` or `x`.
    fn write_elem(base: &BaseType, x: &str, what: &str) -> String {
        match base {
            BaseType::Primitive(_) => format!("writer_.put({x});"),
            BaseType::String { bound: Some(b) } => {
                format!("writer_.bound(::crom::cdr::utf8_length({x}), {b}ULL, {}); writer_.string({x});", literal(what))
            }
            BaseType::String { .. } => format!("writer_.string({x});"),
            // A bound of a wstring counts its UTF-16 units.
            BaseType::WString { bound: Some(b) } => {
                format!(
                    "writer_.bound(::crom::cdr::utf16_length({x}), {b}ULL, {}); writer_.wstring({x});",
                    literal(what)
                )
            }
            BaseType::WString { .. } => format!("writer_.wstring({x});"),
            BaseType::Nested(_) => format!("{x}.encode(writer_);"),
        }
    }

    fn write_field(f: &Field) -> String {
        let name = ident(&f.name);
        let primitive = matches!(f.ty.base, BaseType::Primitive(_));
        let bound = match f.ty.arity {
            Arity::BoundedSequence(b) => format!("writer_.bound({name}.size(), {b}ULL, {}); ", literal(&f.name)),
            _ => String::new(),
        };
        match f.ty.arity {
            Arity::Single => Self::write_elem(&f.ty.base, &name, &f.name),
            // Blocks of numbers go in one piece.
            Arity::Array(_) if primitive => format!("writer_.put_array({name}.data(), {name}.size());"),
            Arity::Array(_) => {
                format!("for (const auto & item_ : {name}) {{ {} }}", Self::write_elem(&f.ty.base, "item_", &f.name))
            }
            _ if primitive => format!("{bound}writer_.put_sequence({name});"),
            _ => format!(
                "{bound}writer_.length({name}.size()); for (const auto & item_ : {name}) {{ {} }}",
                Self::write_elem(&f.ty.base, "item_", &f.name)
            ),
        }
    }

    fn read_elem(base: &BaseType, x: &str, what: &str) -> String {
        match base {
            BaseType::Primitive(_) => format!("reader_.get({x});"),
            BaseType::String { bound: Some(b) } => {
                format!("reader_.string({x}); reader_.bound(::crom::cdr::utf8_length({x}), {b}ULL, {});", literal(what))
            }
            BaseType::String { .. } => format!("reader_.string({x});"),
            BaseType::WString { bound: Some(b) } => {
                format!(
                    "reader_.wstring({x}); reader_.bound(::crom::cdr::utf16_length({x}), {b}ULL, {});",
                    literal(what)
                )
            }
            BaseType::WString { .. } => format!("reader_.wstring({x});"),
            BaseType::Nested(_) => format!("{x}.decode(reader_);"),
        }
    }

    fn min_size(base: &BaseType) -> usize {
        match base {
            BaseType::Primitive(p) => p.size(),
            BaseType::String { .. } | BaseType::WString { .. } => 4,
            BaseType::Nested(_) => 1,
        }
    }

    fn read_field(f: &Field) -> String {
        let name = ident(&f.name);
        let primitive = matches!(f.ty.base, BaseType::Primitive(_));
        let bound = match f.ty.arity {
            Arity::BoundedSequence(b) => format!(" reader_.bound({name}.size(), {b}ULL, {});", literal(&f.name)),
            _ => String::new(),
        };
        match f.ty.arity {
            Arity::Single => Self::read_elem(&f.ty.base, &name, &f.name),
            Arity::Array(_) if primitive => format!("reader_.get_array({name}.data(), {name}.size());"),
            Arity::Array(_) => {
                format!("for (auto & item_ : {name}) {{ {} }}", Self::read_elem(&f.ty.base, "item_", &f.name))
            }
            _ if primitive => format!("reader_.get_sequence({name});{bound}"),
            _ => format!(
                // Resized, not cleared: the elements kept reuse what their strings hold.
                "{name}.resize(reader_.count({})); for (auto & item_ : {name}) {{ {} }}{bound}",
                Self::min_size(&f.ty.base),
                Self::read_elem(&f.ty.base, "item_", &f.name)
            ),
        }
    }

    fn header(&self, spec: &MessageSpec) -> Result<String, Error> {
        let t = TypeName::parse(&spec.name)?;
        let (package, kind, file) = (t.package.to_uppercase(), t.kind.as_str().to_uppercase(), snake_case(&t.name));
        let guard = format!("CROM_GENERATED__{package}__{kind}__{}_HPP_", file.to_uppercase());
        let mut out = String::new();
        let _ = writeln!(out, "// Generated by crom-idl from {}. Do not edit.\n", spec.name);
        let _ = writeln!(out, "#ifndef {guard}\n#define {guard}\n");
        out.push_str(
            "#include <array>\n#include <cstdint>\n#include <limits>\n#include <memory>\n#include <string>\n\
             #include <string_view>\n#include <vector>\n\n",
        );
        out.push_str("#include \"crom/cdr.hpp\"\n");
        let mut nested: Vec<&str> = spec
            .fields
            .iter()
            .filter_map(|f| match &f.ty.base {
                BaseType::Nested(n) => Some(n.as_str()),
                _ => None,
            })
            .collect();
        nested.sort_unstable();
        nested.dedup();
        for n in nested {
            let _ = writeln!(out, "#include \"{}\"", header_path(n)?);
        }
        // The layout is part of the name the linker sees, never of the one a program writes (D-198).
        let _ = writeln!(
            out,
            "\nnamespace crom\n{{\nnamespace {}\n{{\nnamespace {}\n{{\ninline namespace v{LAYOUT}\n{{\n",
            t.package,
            t.kind.as_str()
        );
        let _ = writeln!(out, "/// `{}`\nstruct {}\n{{", spec.name, t.name);
        let _ =
            writeln!(out, "  /// ROS 2 type name.\n  static constexpr const char * TYPE = {};", literal(&spec.name));
        let _ = writeln!(
            out,
            "  /// ROS 2 type hash.\n  static constexpr const char * TYPE_HASH = {};",
            literal(&self.hashes[&spec.name])
        );
        // The pointers ROS 2 code names its messages with.
        let _ = writeln!(
            out,
            "  using SharedPtr = std::shared_ptr<{0}>;\n  using ConstSharedPtr = std::shared_ptr<const {0}>;\n  \
             using UniquePtr = std::unique_ptr<{0}>;",
            t.name
        );
        if t.kind == InterfaceKind::Srv && t.base_name() == t.name {
            // What crom::Server and crom::Client need to know of a service.
            let _ = writeln!(
                out,
                "  /// What is asked, and what is answered.\n  using Request = {0}_Request;\n  using Response = {0}_Response;",
                t.name
            );
        }
        if t.kind == InterfaceKind::Action && t.base_name() == t.name {
            // What crom::ActionServer and crom::ActionClient need to know of an action.
            let _ = writeln!(
                out,
                "  /// What is asked for, what comes at the end, and the news in between.\n  \
                 using Goal = {0}_Goal;\n  using Result = {0}_Result;\n  using Feedback = {0}_Feedback;",
                t.name
            );
        }
        if !spec.constants.is_empty() {
            out.push('\n');
        }
        for c in &spec.constants {
            out.push_str(&Self::constant(c));
        }
        if !spec.fields.is_empty() {
            out.push('\n');
        }
        for f in &spec.fields {
            let _ = writeln!(out, "  {} {}{};", Self::field_type(f), ident(&f.name), Self::initialiser(&spec.name, f)?);
        }

        out.push_str("\n  /// Writes the fields in CDR.\n  void encode(::crom::cdr::Writer & writer_) const\n  {\n");
        if spec.fields.is_empty() {
            // Placeholder member of an empty structure.
            out.push_str("    writer_.put(std::uint8_t{0});\n");
        }
        for f in &spec.fields {
            let _ = writeln!(out, "    {}", Self::write_field(f));
        }
        out.push_str("  }\n\n  /// Reads the fields from CDR.\n  void decode(::crom::cdr::Reader & reader_)\n  {\n");
        if spec.fields.is_empty() {
            out.push_str("    std::uint8_t placeholder_{0}; reader_.get(placeholder_);\n");
        }
        for f in &spec.fields {
            let _ = writeln!(out, "    {}", Self::read_field(f));
        }
        out.push_str("  }\n\n");
        out.push_str(&self.view(spec, &t.name));
        out.push('\n');

        let t_name = &t.name;
        if spec.fields.is_empty() {
            let _ = writeln!(out, "  bool operator==(const {t_name} &) const {{return true;}}");
        } else {
            let _ = writeln!(out, "  bool operator==(const {t_name} & other_) const\n  {{");
            let terms: Vec<String> = spec.fields.iter().map(|f| format!("{0} == other_.{0}", ident(&f.name))).collect();
            let _ = writeln!(out, "    return {};\n  }}", terms.join(" &&\n           "));
        }
        let _ = writeln!(out, "  bool operator!=(const {t_name} & other_) const {{return !(*this == other_);}}");
        let _ = writeln!(
            out,
            "}};\n\n}}  // namespace v{LAYOUT}\n}}  // namespace {}\n}}  // namespace {}\n}}  // namespace crom\n\n#endif  // {guard}",
            t.kind.as_str(),
            t.package
        );
        Ok(out)
    }
}

impl Generator {
    // The conversions of a type to and from the ROS 2 (rosidl) one with the same name, field
    // by field (D-93): specializations of what `crom/ros_convert.hpp` declares.
    fn ros_header(&self, spec: &MessageSpec) -> Result<String, Error> {
        let t = TypeName::parse(&spec.name)?;
        let (package, kind, file) = (t.package.to_uppercase(), t.kind.as_str().to_uppercase(), snake_case(&t.name));
        let guard = format!("CROM_GENERATED_ROS__{package}__{kind}__{}_HPP_", file.to_uppercase());
        let (ours, theirs) = (cpp_name(&spec.name), ros_name(&spec.name));
        let mut out = String::new();
        let _ = writeln!(out, "// Generated by crom-idl from {}. Do not edit.\n", spec.name);
        let _ = writeln!(
            out,
            "// {ours} and the {theirs} of ROS 2, one from the other, field by field: for a program\n\
             // that has rclcpp and CROM in it (D-93).\n"
        );
        let _ = writeln!(out, "#ifndef {guard}\n#define {guard}\n");
        let _ = writeln!(out, "#include \"{}\"", header_path(&spec.name)?);
        let _ = writeln!(out, "#include \"{}/{}/{}.hpp\"", t.package, t.kind.as_str(), file);
        out.push_str("#include \"crom/ros_convert.hpp\"\n");
        let mut nested: Vec<&str> = spec
            .fields
            .iter()
            .filter_map(|f| match &f.ty.base {
                BaseType::Nested(n) => Some(n.as_str()),
                _ => None,
            })
            .collect();
        nested.sort_unstable();
        nested.dedup();
        for n in nested {
            let _ = writeln!(out, "#include \"{}\"", ros_header_path(n)?);
        }
        let _ = writeln!(out, "\nnamespace crom\n{{\nnamespace ros_detail\n{{\n");
        let _ = writeln!(out, "template<>\nstruct CromOf<{theirs}>\n{{\n  using type = {ours};\n}};\n");
        let _ = writeln!(out, "template<>\nstruct Ros<{ours}>\n{{\n  using type = {theirs};\n");
        let _ = writeln!(out, "  static type to(const {ours} & from_)\n  {{\n    type to_;");
        for f in &spec.fields {
            let _ = writeln!(out, "    to_ros_into(from_.{0}, to_.{1});", ident(&f.name), f.name);
        }
        let _ = writeln!(out, "    (void)from_;\n    return to_;\n  }}\n");
        let _ = writeln!(out, "  static {ours} from(const type & from_)\n  {{\n    {ours} to_;");
        for f in &spec.fields {
            let _ = writeln!(out, "    from_ros_into(from_.{1}, to_.{0});", ident(&f.name), f.name);
        }
        let _ = writeln!(out, "    (void)from_;\n    return to_;\n  }}\n}};\n");
        let _ = writeln!(out, "}}  // namespace ros_detail\n}}  // namespace crom\n\n#endif  // {guard}");
        Ok(out)
    }
}

/// Generates the headers of `types` and of every type they contain.
///
/// Returns the text of each header by its path relative to an include directory
/// (`<package>/<Name>.hpp`). They include `crom/cdr.hpp`, the runtime of the C++ API.
pub fn generate<S: Source>(registry: &mut Registry<S>, types: &[&str]) -> Result<BTreeMap<String, String>, Error> {
    let mut g = Generator { specs: BTreeMap::new(), hashes: BTreeMap::new() };
    for name in types {
        let description = registry.description(name)?;
        let names = std::iter::once(&description.type_description).chain(&description.referenced_type_descriptions);
        for n in names.map(|t| t.type_name.clone()).collect::<Vec<_>>() {
            if g.specs.contains_key(&n) {
                continue;
            }
            let spec = registry.spec(&n)?.clone();
            g.hashes.insert(n.clone(), registry.hash(&n)?.to_string());
            g.specs.insert(n, spec);
        }
    }
    let mut out: BTreeMap<String, String> = BTreeMap::new();
    let mut owner: BTreeMap<String, String> = BTreeMap::new();
    for (name, spec) in &g.specs {
        let path = header_path(name)?;
        // A message and a part of a service or action of one package may not share a name.
        if let Some(other) = owner.insert(path.clone(), name.clone()) {
            return Err(err(name, format!("its header {path} is also the one of {other}")));
        }
        out.insert(path, g.header(spec)?);
        out.insert(ros_header_path(name)?, g.ros_header(spec)?);
    }
    Ok(out)
}

/// Generates the headers into `dir` (created if missing) and returns their paths.
/// A header whose text did not change is left alone, so that nothing is rebuilt for it.
pub fn generate_to_dir<S: Source>(
    registry: &mut Registry<S>,
    types: &[&str],
    dir: &Path,
) -> Result<Vec<PathBuf>, Box<dyn std::error::Error>> {
    let mut written = Vec::new();
    for (relative, text) in generate(registry, types)? {
        let path = dir.join(&relative);
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)?;
        }
        if std::fs::read_to_string(&path).ok().as_deref() != Some(text.as_str()) {
            std::fs::write(&path, text)?;
        }
        written.push(path);
    }
    Ok(written)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::MemorySource;

    fn registry() -> Registry<MemorySource> {
        let mut s = MemorySource::new();
        s.insert("a/msg/Time", "int32 sec\nuint32 nanosec")
            .insert("a/msg/Header", "Time stamp\nstring frame_id")
            .insert(
                "b/msg/Everything",
                "uint8 KIND_A=1\nint64 LOWEST=-9223372036854775808\nuint64 HIGHEST=18446744073709551615\n\
                 float32 HALF=0.5\nstring GREETING=\"hi there\"\nbool YES=true\n\
                 a/Header header\nbool flag true\nint8 small -3\nfloat64 ratio 1.5\nstring name \"abc\"\n\
                 string<=5 short_name\nfloat64[9] matrix\nuint8[] data\nuint8[4] quad\na/Time[] times\n\
                 a/Time[2] pair\nint32[<=3] few\nstring[] words\nstring<=2[<=4] codes\nuint32 class\nint16 namespace",
            )
            .insert("b/msg/Empty", "")
            .insert("b/msg/Wide", "wstring text")
            .insert("b/srv/Do", "int32 x\n---\nbool ok");
        Registry::new(s)
    }

    #[test]
    fn names_of_files_are_those_of_ros_2() {
        for (name, file) in [
            ("LaserScan", "laser_scan"),
            ("PointCloud2", "point_cloud2"),
            ("TFMessage", "tf_message"),
            ("NavSatFix", "nav_sat_fix"),
            ("UInt8MultiArray", "u_int8_multi_array"),
            ("String", "string"),
            ("PoseWithCovarianceStamped", "pose_with_covariance_stamped"),
            ("MultiDOFJointState", "multi_dof_joint_state"),
            ("Do_Request", "do__request"),
            ("GetMap_Response", "get_map__response"),
            ("Fibonacci_SendGoal_Request", "fibonacci__send_goal__request"),
            ("Float32", "float32"),
            ("RGBD", "rgbd"),
            ("Point32", "point32"),
            ("BatteryState", "battery_state"),
        ] {
            assert_eq!(snake_case(name), file, "{name}");
        }
        assert_eq!(header_path("sensor_msgs/msg/LaserScan").unwrap(), "crom/sensor_msgs/msg/laser_scan.hpp");
        assert_eq!(header_path("std_srvs/srv/SetBool").unwrap(), "crom/std_srvs/srv/set_bool.hpp");
        assert_eq!(header_path("a/action/GoTo").unwrap(), "crom/a/action/go_to.hpp");
    }

    #[test]
    fn each_type_converts_to_and_from_the_one_of_ros_2() {
        let headers = generate(&mut registry(), &["a/msg/Header"]).unwrap();
        let h = &headers["crom/ros/a/msg/header.hpp"];
        for expected in [
            "#include \"crom/a/msg/header.hpp\"\n#include \"a/msg/header.hpp\"\n#include \"crom/ros_convert.hpp\"\n",
            "#include \"crom/ros/a/msg/time.hpp\"\n",
            "struct CromOf<::a::msg::Header>\n{\n  using type = ::crom::a::msg::Header;\n};",
            "struct Ros<::crom::a::msg::Header>\n{\n  using type = ::a::msg::Header;",
            "    to_ros_into(from_.stamp, to_.stamp);\n    to_ros_into(from_.frame_id, to_.frame_id);\n",
            "    from_ros_into(from_.stamp, to_.stamp);\n    from_ros_into(from_.frame_id, to_.frame_id);\n",
        ] {
            assert!(h.contains(expected), "{expected:?} in\n{h}");
        }
    }

    #[test]
    fn one_header_per_type_and_per_contained_type() {
        let headers = generate(&mut registry(), &["b/msg/Everything"]).unwrap();
        assert_eq!(
            headers.keys().collect::<Vec<_>>(),
            [
                "crom/a/msg/header.hpp",
                "crom/a/msg/time.hpp",
                "crom/b/msg/everything.hpp",
                "crom/ros/a/msg/header.hpp",
                "crom/ros/a/msg/time.hpp",
                "crom/ros/b/msg/everything.hpp"
            ]
        );
        let h = &headers["crom/b/msg/everything.hpp"];
        assert!(h.starts_with("// Generated by crom-idl from b/msg/Everything. Do not edit.\n"));
        assert!(h.contains("#ifndef CROM_GENERATED__B__MSG__EVERYTHING_HPP_"));
        assert!(h.contains(
            "#include \"crom/cdr.hpp\"\n#include \"crom/a/msg/header.hpp\"\n#include \"crom/a/msg/time.hpp\"\n"
        ));
        assert!(h.contains("namespace crom\n{\nnamespace b\n{\nnamespace msg\n{\ninline namespace v1\n{"));
        assert!(h.contains("}  // namespace v1\n}  // namespace msg\n}  // namespace b\n}  // namespace crom"));
        assert!(h.contains("struct Everything\n{"));
        assert!(h.contains("static constexpr const char * TYPE = \"b/msg/Everything\";"));
        assert!(h.contains("static constexpr const char * TYPE_HASH = \"RIHS01_"));
        // Asking for a contained type too does not duplicate anything.
        let again = generate(&mut registry(), &["a/msg/Time", "b/msg/Everything", "a/msg/Header"]).unwrap();
        assert_eq!(again, headers);
        assert_eq!(header_path("b/srv/Do_Request").unwrap(), "crom/b/srv/do__request.hpp");
    }

    #[test]
    fn fields_constants_and_defaults() {
        let headers = generate(&mut registry(), &["b/msg/Everything"]).unwrap();
        let h = &headers["crom/b/msg/everything.hpp"];
        for expected in [
            "  static constexpr std::uint8_t KIND_A = 1;\n",
            "  static constexpr std::int64_t LOWEST = (-9223372036854775807LL - 1);\n",
            "  static constexpr std::uint64_t HIGHEST = 18446744073709551615ULL;\n",
            "  static constexpr float HALF = 0.5f;\n",
            "  static constexpr const char * GREETING = \"hi there\";\n",
            "  static constexpr bool YES = true;\n",
            "  ::crom::a::msg::Header header{};\n",
            "  bool flag{true};\n",
            "  std::int8_t small{-3};\n",
            "  double ratio{1.5};\n",
            "  std::string name{\"abc\"};\n",
            "  std::string short_name{};\n",
            "  std::array<double, 9> matrix{};\n",
            "  std::vector<std::uint8_t> data{};\n",
            "  std::array<std::uint8_t, 4> quad{};\n",
            "  std::vector<::crom::a::msg::Time> times{};\n",
            "  std::array<::crom::a::msg::Time, 2> pair{};\n",
            "  std::vector<std::int32_t> few{};\n",
            "  std::vector<std::string> words{};\n",
            // Names that are C++ keywords get a trailing underscore.
            "  std::uint32_t class_{};\n",
            "  std::int16_t namespace_{};\n",
        ] {
            assert!(h.contains(expected), "missing {expected:?} in:\n{h}");
        }
    }

    // D-128: what reads in place borrows strings and byte buffers; a type with neither, and
    // whose contained types have neither, is its own view.
    #[test]
    fn views_borrow_strings_and_bytes_and_are_the_type_itself_when_nothing_borrows() {
        let headers = generate(&mut registry(), &["b/msg/Everything", "a/msg/Time"]).unwrap();
        let time = &headers["crom/a/msg/time.hpp"];
        assert!(time.contains("  using View = Time;\n"), "{time}");
        assert!(headers["crom/a/msg/header.hpp"].contains("    ::crom::a::msg::Time::View stamp{};\n"));
        let h = &headers["crom/b/msg/everything.hpp"];
        for expected in [
            "  struct View\n",
            "    ::crom::a::msg::Header::View header{};\n",
            "    std::string_view name{};\n",
            "    std::string_view short_name{};\n",
            "    std::array<double, 9> matrix{};\n",
            "    ::crom::cdr::Bytes data{};\n",
            "    ::crom::cdr::Bytes quad{};\n",
            "    std::vector<::crom::a::msg::Time::View> times{};\n",
            "    std::vector<std::string_view> words{};\n",
            "      reader_.bytes(data);\n",
            "      reader_.bytes(quad, 4ULL);\n",
            "      reader_.string(short_name); reader_.bound(::crom::cdr::utf8_length(short_name), 5ULL, \"short_name\");\n",
            "#include <string_view>\n",
        ] {
            assert!(h.contains(expected), "missing {expected:?} in\n{h}");
        }
        // The empty type has nothing to borrow.
        let empty = generate(&mut registry(), &["b/msg/Empty"]).unwrap();
        assert!(empty["crom/b/msg/empty.hpp"].contains("  using View = Empty;\n"));
    }

    #[test]
    fn encoding_and_decoding_statements() {
        let headers = generate(&mut registry(), &["b/msg/Everything"]).unwrap();
        let h = &headers["crom/b/msg/everything.hpp"];
        for expected in [
            "    header.encode(writer_);\n",
            "    writer_.put(flag);\n",
            "    writer_.string(name);\n",
            "    writer_.bound(::crom::cdr::utf8_length(short_name), 5ULL, \"short_name\"); writer_.string(short_name);\n",
            "    writer_.put_array(matrix.data(), matrix.size());\n",
            "    writer_.put_sequence(data);\n",
            "    writer_.length(times.size()); for (const auto & item_ : times) { item_.encode(writer_); }\n",
            "    for (const auto & item_ : pair) { item_.encode(writer_); }\n",
            "    writer_.bound(few.size(), 3ULL, \"few\"); writer_.put_sequence(few);\n",
            "    writer_.bound(codes.size(), 4ULL, \"codes\"); writer_.length(codes.size()); for (const auto & item_ : codes) { writer_.bound(::crom::cdr::utf8_length(item_), 2ULL, \"codes\"); writer_.string(item_); }\n",
            "    header.decode(reader_);\n",
            "    reader_.get(flag);\n",
            "    reader_.string(short_name); reader_.bound(::crom::cdr::utf8_length(short_name), 5ULL, \"short_name\");\n",
            "    reader_.get_array(matrix.data(), matrix.size());\n",
            "    reader_.get_sequence(data);\n",
            "    times.resize(reader_.count(1)); for (auto & item_ : times) { item_.decode(reader_); }\n",
            "    reader_.get_sequence(few); reader_.bound(few.size(), 3ULL, \"few\");\n",
            "    words.resize(reader_.count(4)); for (auto & item_ : words) { reader_.string(item_); }\n",
            "    return header == other_.header &&\n           flag == other_.flag &&",
        ] {
            assert!(h.contains(expected), "missing {expected:?} in:\n{h}");
        }
    }

    #[test]
    fn an_empty_message_carries_its_placeholder_byte() {
        let headers = generate(&mut registry(), &["b/msg/Empty"]).unwrap();
        let h = &headers["crom/b/msg/empty.hpp"];
        assert!(h.contains("    writer_.put(std::uint8_t{0});\n"));
        assert!(h.contains("    std::uint8_t placeholder_{0}; reader_.get(placeholder_);\n"));
        assert!(h.contains("  bool operator==(const Empty &) const {return true;}\n"));
    }

    #[test]
    fn parts_of_services_are_types_too() {
        let headers = generate(&mut registry(), &["b/srv/Do_Request", "b/srv/Do_Response"]).unwrap();
        assert_eq!(
            headers.keys().collect::<Vec<_>>(),
            [
                "crom/b/srv/do__request.hpp",
                "crom/b/srv/do__response.hpp",
                "crom/ros/b/srv/do__request.hpp",
                "crom/ros/b/srv/do__response.hpp"
            ]
        );
        assert!(headers["crom/b/srv/do__response.hpp"].contains("struct Do_Response\n{"));
        assert!(headers["crom/b/srv/do__response.hpp"].contains("TYPE = \"b/srv/Do_Response\""));
    }

    #[test]
    fn a_service_names_its_request_and_its_response() {
        let mut s = MemorySource::new();
        s.insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec")
            .insert(
                "service_msgs/msg/ServiceEventInfo",
                "uint8 event_type\nbuiltin_interfaces/Time stamp\nchar[16] client_gid\nint64 sequence_number",
            )
            .insert("b/srv/Do", "int32 x\n---\nbool ok")
            .insert("b/msg/Plain", "int32 x");
        let mut r = Registry::new(s);
        let headers = generate(&mut r, &["b/srv/Do", "b/msg/Plain"]).unwrap();
        for part in [
            "crom/b/srv/do.hpp",
            "crom/b/srv/do__request.hpp",
            "crom/b/srv/do__response.hpp",
            "crom/b/srv/do__event.hpp",
        ] {
            assert!(headers.contains_key(part), "{part} in {:?}", headers.keys());
        }
        let h = &headers["crom/b/srv/do.hpp"];
        assert!(h.contains("TYPE = \"b/srv/Do\""));
        assert!(h.contains("#include \"crom/b/srv/do__request.hpp\""));
        assert!(h.contains("  using Request = Do_Request;\n  using Response = Do_Response;\n"));
        // Only a service has them.
        for other in ["crom/b/srv/do__request.hpp", "crom/b/srv/do__event.hpp", "crom/b/msg/plain.hpp"] {
            assert!(!headers[other].contains("using Request"), "{other}");
        }
    }

    #[test]
    fn what_cannot_be_generated_is_an_error() {
        // A wstring is UTF-8 text in a std::string, UTF-16 on the wire, never borrowed.
        let wide = generate(&mut registry(), &["b/msg/Wide"]).unwrap();
        let h = &wide["crom/b/msg/wide.hpp"];
        assert!(h.contains("  std::string text{};"), "{h}");
        assert!(h.contains("    writer_.wstring(text);"), "{h}");
        assert!(h.contains("    reader_.wstring(text);"), "{h}");
        assert!(h.contains("  using View = Wide;"), "{h}");
        assert!(generate(&mut registry(), &["b/msg/Nope"]).is_err());
        assert!(generate(&mut registry(), &["not a type"]).is_err());
        let mut s = MemorySource::new();
        s.insert("c/msg/Bad", "bool flag maybe").insert("c/msg/BadInt", "int8 x 1.5");
        let mut r = Registry::new(s);
        for t in ["c/msg/Bad", "c/msg/BadInt"] {
            let e = generate(&mut r, &[t]).unwrap_err();
            assert!(e.to_string().contains("default value"), "{e}");
        }
    }

    #[test]
    fn literals() {
        assert_eq!(literal("a\"b\\c\n\t"), "\"a\\\"b\\\\c\\n\\t\"");
        // Bytes outside printable ASCII become octal escapes of fixed width.
        assert_eq!(literal("é1"), "\"\\303\\2511\"");
        assert_eq!(literal("\u{1}"), "\"\\001\"");
        assert_eq!(float_literal(1.0, false), "1.0");
        assert_eq!(float_literal(1e300, false), "1e300");
        assert_eq!(float_literal(-0.25, true), "-0.25f");
        assert_eq!(float_literal(f64::NAN, true), "std::numeric_limits<float>::quiet_NaN()");
        assert_eq!(float_literal(f64::NEG_INFINITY, false), "-std::numeric_limits<double>::infinity()");
        assert_eq!(int_literal(-5, Primitive::Int8), "-5");
        assert_eq!(int_literal(4_000_000_000, Primitive::Uint32), "4000000000U");
        assert_eq!(ident("delete"), "delete_");
        assert_eq!(ident("encode"), "encode_");
        assert_eq!(ident("TYPE_HASH"), "TYPE_HASH_");
        assert_eq!(ident("range"), "range");
    }

    #[test]
    fn writing_to_a_directory_touches_only_what_changed() {
        let dir = std::env::temp_dir().join(format!("crom-idl-cpp-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let paths = generate_to_dir(&mut registry(), &["a/msg/Header"], &dir).unwrap();
        assert_eq!(
            paths,
            [
                dir.join("crom/a/msg/header.hpp"),
                dir.join("crom/a/msg/time.hpp"),
                dir.join("crom/ros/a/msg/header.hpp"),
                dir.join("crom/ros/a/msg/time.hpp")
            ]
        );
        let stamp = |p: &Path| std::fs::metadata(p).unwrap().modified().unwrap();
        let before = stamp(&paths[0]);
        std::thread::sleep(std::time::Duration::from_millis(20));
        generate_to_dir(&mut registry(), &["a/msg/Header"], &dir).unwrap();
        assert_eq!(stamp(&paths[0]), before, "an unchanged header must not be rewritten");
        std::fs::write(&paths[0], "stale").unwrap();
        generate_to_dir(&mut registry(), &["a/msg/Header"], &dir).unwrap();
        assert!(std::fs::read_to_string(&paths[0]).unwrap().contains("struct Header"));
        // A path that cannot be created is an error.
        std::fs::write(dir.join("file"), "x").unwrap();
        assert!(generate_to_dir(&mut registry(), &["a/msg/Header"], &dir.join("file")).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
