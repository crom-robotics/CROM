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

//! Generates Rust message types from interface definitions.
//!
//! For every requested type and every type it contains, the output has a struct
//! with public fields, its constants, a `Default` that honours the defaults
//! written in the definition, and implementations of `crom::Message` (CDR, with
//! in-place encoding) and `crom::Viewable`.
//!
//! Views borrow strings and `uint8` buffers from the message; everything else is
//! decoded. A type without strings or byte buffers is its own view.
//!
//! Every name the output uses from `std` or `crom` is written with its full path:
//! ROS has messages called `String`, `Empty` or `Time`, and a message may be
//! called anything.
//!
//! Typical use, from a `build.rs`:
//!
//! ```no_run
//! crom_idl::rust::generate_to_out_dir(&["sensor_msgs/msg/LaserScan"]).unwrap();
//! ```
//!
//! and in the crate: `include!(concat!(env!("OUT_DIR"), "/crom_messages.rs"));`

use crate::{
    Arity, BaseType, ConstValue, Error, Field, FieldType, MessageSpec, Primitive, Registry, ShareDirs, Source, TypeName,
};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::path::PathBuf;

/// Name of the file [`generate_to_out_dir`] writes.
pub const OUTPUT_FILE: &str = "crom_messages.rs";

const KEYWORDS: [&str; 51] = [
    "as", "break", "const", "continue", "crate", "else", "enum", "extern", "false", "fn", "for", "if", "impl", "in",
    "let", "loop", "match", "mod", "move", "mut", "pub", "ref", "return", "self", "Self", "static", "struct", "super",
    "trait", "true", "type", "unsafe", "use", "where", "while", "async", "await", "dyn", "abstract", "become", "box",
    "do", "final", "macro", "override", "priv", "typeof", "unsized", "virtual", "yield", "try",
];

// A field name as a Rust identifier.
fn ident(name: &str) -> String {
    match name {
        // These cannot be raw identifiers.
        "self" | "Self" | "super" | "crate" => format!("{name}_"),
        n if KEYWORDS.contains(&n) => format!("r#{n}"),
        n => n.to_string(),
    }
}

fn prim_type(p: Primitive) -> &'static str {
    match p {
        Primitive::Bool => "bool",
        Primitive::Byte | Primitive::Char | Primitive::Uint8 => "u8",
        Primitive::Int8 => "i8",
        Primitive::Int16 => "i16",
        Primitive::Uint16 => "u16",
        Primitive::Int32 => "i32",
        Primitive::Uint32 => "u32",
        Primitive::Int64 => "i64",
        Primitive::Uint64 => "u64",
        Primitive::Float32 => "f32",
        Primitive::Float64 => "f64",
    }
}

fn is_byte(base: &BaseType) -> bool {
    matches!(base, BaseType::Primitive(Primitive::Byte | Primitive::Char | Primitive::Uint8))
}

fn err(interface: &str, message: String) -> Error {
    Error::Parse { interface: interface.to_string(), line: 0, message }
}

struct Generator<'r, S> {
    registry: &'r mut Registry<S>,
    // Generating the crate of this package (`crom_<package>`): its types are `crate::...`,
    // those of the others `::crom_<other>::...`. `None`: everything in one file of modules.
    own: Option<String>,
    specs: BTreeMap<String, MessageSpec>,
    // Whether a view of the type borrows from the message.
    borrows: BTreeMap<String, bool>,
}

impl<S: Source> Generator<'_, S> {
    // Loads a type and everything it contains.
    fn add(&mut self, name: &str) -> Result<(), Error> {
        let description = self.registry.description(name)?;
        let names = std::iter::once(&description.type_description).chain(&description.referenced_type_descriptions);
        for n in names.map(|t| t.type_name.clone()).collect::<Vec<_>>() {
            if !self.specs.contains_key(&n) {
                let spec = self.registry.spec(&n)?.clone();
                self.specs.insert(n, spec);
            }
        }
        Ok(())
    }

    fn compute_borrows(&mut self) {
        fn visit(name: &str, specs: &BTreeMap<String, MessageSpec>, memo: &mut BTreeMap<String, bool>) -> bool {
            if let Some(b) = memo.get(name) {
                return *b;
            }
            let b = specs[name].fields.iter().any(|f| match &f.ty.base {
                BaseType::String { .. } => true,
                // Decoded from UTF-16: never borrowed.
                BaseType::WString { .. } => false,
                BaseType::Nested(n) => visit(n, specs, memo),
                base => is_byte(base) && f.ty.arity != Arity::Single,
            });
            memo.insert(name.to_string(), b);
            b
        }
        let names: Vec<String> = self.specs.keys().cloned().collect();
        for n in names {
            visit(&n, &self.specs, &mut self.borrows);
        }
    }

    // Path of a type from inside any generated `pkg::kind` module, or from the crate of a
    // package.
    fn path(&self, full: &str) -> String {
        // Names come from the registry, which parsed them: the other way is only for its form.
        match (TypeName::parse(full), &self.own) {
            (Ok(t), Some(own)) if &t.package == own => format!("crate::{}::{}", t.kind.as_str(), t.name),
            (Ok(t), Some(_)) => format!("::crom_{}::{}::{}", t.package, t.kind.as_str(), t.name),
            (Ok(t), None) => format!("super::super::{}::{}::{}", t.package, t.kind.as_str(), t.name),
            (Err(_), _) => format!("super::super::{}", full.replace('/', "::")),
        }
    }

    fn owned_base(&self, base: &BaseType) -> String {
        match base {
            BaseType::Primitive(p) => prim_type(*p).to_string(),
            BaseType::String { .. } | BaseType::WString { .. } => "::std::string::String".to_string(),
            BaseType::Nested(n) => self.path(n),
        }
    }

    fn owned_type(&self, ty: &FieldType) -> String {
        let base = self.owned_base(&ty.base);
        match ty.arity {
            Arity::Single => base,
            Arity::Array(n) => format!("[{base}; {n}]"),
            Arity::BoundedSequence(_) | Arity::UnboundedSequence => format!("::std::vec::Vec<{base}>"),
        }
    }

    fn view_base(&self, base: &BaseType) -> String {
        match base {
            BaseType::Primitive(p) => prim_type(*p).to_string(),
            BaseType::String { .. } => "&'a str".to_string(),
            BaseType::WString { .. } => "::std::string::String".to_string(),
            BaseType::Nested(n) if self.borrows[n] => format!("{}View<'a>", self.path(n)),
            BaseType::Nested(n) => self.path(n),
        }
    }

    fn view_type(&self, ty: &FieldType) -> String {
        match ty.arity {
            Arity::Single => self.view_base(&ty.base),
            _ if is_byte(&ty.base) => "&'a [u8]".to_string(),
            _ => format!("::std::vec::Vec<{}>", self.view_base(&ty.base)),
        }
    }

    // Statement writing one element. `place` names it (`self.x`, or `x` inside a
    // loop over references); `value` is the same element as a value, for primitives.
    fn write_elem(&self, base: &BaseType, place: &str, value: &str, what: &str) -> String {
        match base {
            BaseType::Primitive(p) => format!("w.{}({value});", prim_type(*p)),
            BaseType::String { bound: Some(b) } => {
                format!("w.bound({place}.chars().count(), {b}, \"{what}\")?; w.string(&{place})?;")
            }
            BaseType::String { .. } => format!("w.string(&{place})?;"),
            // A bound of a wstring counts its UTF-16 units.
            BaseType::WString { bound: Some(b) } => {
                format!("w.bound({place}.encode_utf16().count(), {b}, \"{what}\")?; w.wstring(&{place})?;")
            }
            BaseType::WString { .. } => format!("w.wstring(&{place})?;"),
            BaseType::Nested(_) => format!("{place}.write(w)?;"),
        }
    }

    fn write_field(&self, f: &Field) -> String {
        let name = ident(&f.name);
        let what = &f.name;
        let me = format!("self.{name}");
        let elem = self.write_elem(&f.ty.base, "x", "*x", what);
        let bound = match f.ty.arity {
            Arity::BoundedSequence(b) => format!("w.bound({me}.len(), {b}, \"{what}\")?; "),
            _ => String::new(),
        };
        match f.ty.arity {
            Arity::Single => self.write_elem(&f.ty.base, &me, &me, what),
            Arity::Array(_) if is_byte(&f.ty.base) => format!("w.raw(&{me});"),
            Arity::Array(_) => format!("for x in &{me} {{ {elem} }}"),
            _ if is_byte(&f.ty.base) => format!("{bound}w.bytes(&{me})?;"),
            _ => format!("{bound}w.len({me}.len())?; for x in &{me} {{ {elem} }}"),
        }
    }

    // Expression reading one element.
    fn read_elem(&self, base: &BaseType, view: bool, what: &str) -> String {
        match base {
            BaseType::Primitive(p) => format!("r.{}()?", prim_type(*p)),
            BaseType::WString { bound } => match bound {
                Some(b) => {
                    format!("{{ let s = r.wstring()?; r.bound(s.encode_utf16().count(), {b}, \"{what}\")?; s }}")
                }
                None => "r.wstring()?".to_string(),
            },
            BaseType::String { bound } => {
                let read = if view { "r.str()?" } else { "r.string()?" };
                match bound {
                    Some(b) => format!("{{ let s = {read}; r.bound(s.chars().count(), {b}, \"{what}\")?; s }}"),
                    None => read.to_string(),
                }
            }
            BaseType::Nested(n) if view && self.borrows[n] => format!("{}View::read(r)?", self.path(n)),
            BaseType::Nested(n) => format!("{}::read(r)?", self.path(n)),
        }
    }

    // Statement reading one element into `x` (a `&mut` to it), reusing what it holds.
    fn read_elem_into(base: &BaseType, what: &str) -> String {
        match base {
            BaseType::Primitive(p) => format!("*x = r.{}()?;", prim_type(*p)),
            BaseType::String { bound } => {
                let check = bound.map_or(String::new(), |b| format!("r.bound(s.chars().count(), {b}, \"{what}\")?; "));
                format!("{{ let s = r.str()?; {check}x.clear(); x.push_str(s); }}")
            }
            BaseType::WString { bound } => {
                let check =
                    bound.map_or(String::new(), |b| format!("r.bound(s.encode_utf16().count(), {b}, \"{what}\")?; "));
                format!("{{ let s = r.wstring()?; {check}*x = s; }}")
            }
            BaseType::Nested(_) => "x.read_into(r)?;".to_string(),
        }
    }

    // Statement reading a field into `self`, reusing the strings and sequences it holds:
    // once they are large enough, nothing is allocated.
    fn read_field_into(&self, f: &Field) -> String {
        let what = &f.name;
        let me = format!("self.{}", ident(&f.name));
        let elem = Self::read_elem_into(&f.ty.base, what);
        let byte = is_byte(&f.ty.base);
        let bound = |len: &str| match f.ty.arity {
            Arity::BoundedSequence(b) => format!("r.bound({len}, {b}, \"{what}\")?; "),
            _ => String::new(),
        };
        match f.ty.arity {
            Arity::Single => format!("{{ let x = &mut {me}; {elem} }}"),
            Arity::Array(n) if byte => format!("{me}.copy_from_slice(r.raw({n})?);"),
            Arity::Array(_) => format!("for x in {me}.iter_mut() {{ {elem} }}"),
            _ if byte => {
                format!("{{ let b = r.bytes()?; {}{me}.clear(); {me}.extend_from_slice(b); }}", bound("b.len()"))
            }
            _ => format!(
                "{{ let n = r.count({})?; {}{me}.truncate(n); {me}.resize_with(n, ::std::default::Default::default); \
                 for x in {me}.iter_mut() {{ {elem} }} }}",
                Self::min_size(&f.ty.base),
                bound("n")
            ),
        }
    }

    fn min_size(base: &BaseType) -> usize {
        match base {
            BaseType::Primitive(p) => p.size(),
            BaseType::String { .. } | BaseType::WString { .. } => 4,
            BaseType::Nested(_) => 1,
        }
    }

    fn read_field(&self, f: &Field, view: bool) -> String {
        let what = &f.name;
        let elem = self.read_elem(&f.ty.base, view, what);
        let byte = is_byte(&f.ty.base);
        let bound = |len: &str| match f.ty.arity {
            Arity::BoundedSequence(b) => format!("r.bound({len}, {b}, \"{what}\")?; "),
            _ => String::new(),
        };
        match f.ty.arity {
            Arity::Single => elem,
            Arity::Array(n) if byte && view => format!("r.raw({n})?"),
            Arity::Array(n) if byte => format!("{{ let mut a = [0u8; {n}]; a.copy_from_slice(r.raw({n})?); a }}"),
            Arity::Array(n) if view => {
                format!("{{ let mut v = ::std::vec::Vec::with_capacity({n}); for _ in 0..{n} {{ v.push({elem}); }} v }}")
            }
            Arity::Array(n) => {
                let ty = self.owned_base(&f.ty.base);
                format!(
                    "{{ let mut a: [{ty}; {n}] = ::std::array::from_fn(|_| ::std::default::Default::default()); \
                     for x in a.iter_mut() {{ *x = {elem}; }} a }}"
                )
            }
            _ if byte && view => format!("{{ let b = r.bytes()?; {}b }}", bound("b.len()")),
            _ if byte => format!("{{ let b = r.bytes()?; {}b.to_vec() }}", bound("b.len()")),
            _ => format!(
                "{{ let n = r.count({})?; {}let mut v = ::std::vec::Vec::with_capacity(n); for _ in 0..n {{ v.push({elem}); }} v }}",
                Self::min_size(&f.ty.base),
                bound("n")
            ),
        }
    }

    // Default value of a field, honouring the default written in the definition
    // when it is a single primitive or string.
    fn default_value(&self, type_name: &str, f: &Field) -> Result<String, Error> {
        let generic = match f.ty.arity {
            Arity::Array(_) => "::std::array::from_fn(|_| ::std::default::Default::default())",
            _ => "::std::default::Default::default()",
        };
        let (Some(text), Arity::Single) = (&f.default, f.ty.arity) else { return Ok(generic.to_string()) };
        let bad = || err(type_name, format!("field '{}': cannot use the default value '{text}'", f.name));
        Ok(match &f.ty.base {
            BaseType::Primitive(Primitive::Bool) => match text.as_str() {
                "true" | "True" | "1" => "true".to_string(),
                "false" | "False" | "0" => "false".to_string(),
                _ => return Err(bad()),
            },
            BaseType::Primitive(p @ (Primitive::Float32 | Primitive::Float64)) => {
                let v: f64 = text.parse().map_err(|_| bad())?;
                format!("{v:?}{}", prim_type(*p))
            }
            BaseType::Primitive(p) => {
                let v: i128 = text.parse().map_err(|_| bad())?;
                format!("{v}{}", prim_type(*p))
            }
            BaseType::String { .. } | BaseType::WString { .. } => {
                let t = text.as_str();
                let quoted = t.len() >= 2
                    && ((t.starts_with('"') && t.ends_with('"')) || (t.starts_with('\'') && t.ends_with('\'')));
                format!("::std::string::String::from({:?})", if quoted { &t[1..t.len() - 1] } else { t })
            }
            BaseType::Nested(_) => return Ok(generic.to_string()),
        })
    }

    fn constant(c: &crate::Constant) -> String {
        let (ty, value) = match (&c.ty, &c.value) {
            (BaseType::Primitive(p), ConstValue::Bool(v)) => (prim_type(*p).to_string(), v.to_string()),
            (BaseType::Primitive(p), ConstValue::Int(v)) => (prim_type(*p).to_string(), v.to_string()),
            (BaseType::Primitive(p), ConstValue::Uint(v)) => (prim_type(*p).to_string(), v.to_string()),
            (BaseType::Primitive(p), ConstValue::Float(v)) => (prim_type(*p).to_string(), format!("{v:?}")),
            (_, ConstValue::Str(v)) => ("&'static str".to_string(), format!("{v:?}")),
            // The parser only pairs primitives with their own kind of value.
            (_, other) => ("&'static str".to_string(), format!("{:?}", format!("{other:?}"))),
        };
        format!("    pub const {}: {ty} = {value};\n", c.name)
    }

    fn emit_struct(&mut self, out: &mut String, spec: &MessageSpec) -> Result<(), Error> {
        let t = TypeName::parse(&spec.name)?;
        let name = &t.name;
        let hash = self.registry.hash(&spec.name)?;
        let borrows = self.borrows[&spec.name];
        let w = |out: &mut String, s: String| out.push_str(&s);

        w(out, format!("/// `{}`\n#[derive(Debug, Clone, PartialEq)]\npub struct {name} {{\n", spec.name));
        for f in &spec.fields {
            w(out, format!("    pub {}: {},\n", ident(&f.name), self.owned_type(&f.ty)));
        }
        w(out, "}\n\n".to_string());

        w(out, format!("impl ::std::default::Default for {name} {{\n    fn default() -> Self {{\n        {name} {{\n"));
        for f in &spec.fields {
            w(out, format!("            {}: {},\n", ident(&f.name), self.default_value(&spec.name, f)?));
        }
        w(out, "        }\n    }\n}\n\n".to_string());

        w(
            out,
            format!("impl {name} {{\n    /// ROS 2 type hash.\n    pub const TYPE_HASH: &'static str = \"{hash}\";\n"),
        );
        for c in &spec.constants {
            w(out, Self::constant(c));
        }
        w(out, "\n    /// Writes the fields in CDR.\n    pub fn write<S: ::crom::msg::cdr::Sink>(&self, w: &mut ::crom::msg::cdr::Writer<'_, S>) -> ::std::result::Result<(), ::crom::MessageError> {\n".to_string());
        if spec.fields.is_empty() {
            // Placeholder member of an empty structure.
            w(out, "        w.u8(0);\n".to_string());
        }
        for f in &spec.fields {
            w(out, format!("        {}\n", self.write_field(f)));
        }
        w(out, "        ::std::result::Result::Ok(())\n    }\n\n    /// Reads the fields from CDR.\n    pub fn read(r: &mut ::crom::msg::cdr::Reader<'_>) -> ::std::result::Result<Self, ::crom::MessageError> {\n".to_string());
        if spec.fields.is_empty() {
            w(out, "        r.u8()?;\n".to_string());
        }
        w(out, format!("        ::std::result::Result::Ok({name} {{\n"));
        for f in &spec.fields {
            w(out, format!("            {}: {},\n", ident(&f.name), self.read_field(f, false)));
        }
        w(out, "        })\n    }\n\n    /// Reads the fields from CDR into this value, reusing its strings and sequences.\n    \
                  pub fn read_into(&mut self, r: &mut ::crom::msg::cdr::Reader<'_>) -> ::std::result::Result<(), ::crom::MessageError> {\n".to_string());
        if spec.fields.is_empty() {
            w(out, "        r.u8()?;\n".to_string());
        }
        for f in &spec.fields {
            w(out, format!("        {}\n", self.read_field_into(f)));
        }
        w(out, "        ::std::result::Result::Ok(())\n    }\n}\n\n".to_string());

        w(out, format!(
            "impl ::crom::Message for {name} {{\n    const TYPE: &'static str = \"{full}\";\n    const IN_PLACE: bool = true;\n\n    \
             fn encode(&self, out: &mut ::std::vec::Vec<u8>) -> ::std::result::Result<(), ::crom::MessageError> {{\n        \
             self.write(&mut ::crom::msg::cdr::Writer::new(out))\n    }}\n\n    \
             fn decode(bytes: &[u8]) -> ::std::result::Result<Self, ::crom::MessageError> {{\n        \
             Self::read(&mut ::crom::msg::cdr::Reader::new(bytes)?)\n    }}\n\n    \
             fn decode_into(&mut self, bytes: &[u8]) -> ::std::result::Result<(), ::crom::MessageError> {{\n        \
             self.read_into(&mut ::crom::msg::cdr::Reader::new(bytes)?)\n    }}\n\n    \
             fn encode_into(&self, buf: &mut [u8]) -> ::std::result::Result<usize, ::crom::MessageError> {{\n        \
             let mut sink = ::crom::msg::cdr::SliceSink::new(buf);\n        \
             self.write(&mut ::crom::msg::cdr::Writer::new(&mut sink))?;\n        \
             ::std::result::Result::Ok(::crom::msg::cdr::Sink::position(&sink))\n    }}\n}}\n\n",
            full = spec.name
        ));

        if borrows {
            w(out, format!("/// `{}` read in place: strings and byte buffers borrow from the message.\n#[derive(Debug, Clone, PartialEq)]\npub struct {name}View<'a> {{\n", spec.name));
            for f in &spec.fields {
                w(out, format!("    pub {}: {},\n", ident(&f.name), self.view_type(&f.ty)));
            }
            w(out, format!("}}\n\nimpl<'a> {name}View<'a> {{\n    /// Reads the fields from CDR without copying strings or byte buffers.\n    pub fn read(r: &mut ::crom::msg::cdr::Reader<'a>) -> ::std::result::Result<Self, ::crom::MessageError> {{\n        ::std::result::Result::Ok({name}View {{\n"));
            for f in &spec.fields {
                w(out, format!("            {}: {},\n", ident(&f.name), self.read_field(f, true)));
            }
            w(out, format!(
                "        }})\n    }}\n}}\n\nimpl ::crom::Viewable for {name} {{\n    type View<'a> = {name}View<'a>;\n\n    \
                 fn view(bytes: &[u8]) -> ::std::result::Result<{name}View<'_>, ::crom::MessageError> {{\n        \
                 {name}View::read(&mut ::crom::msg::cdr::Reader::new(bytes)?)\n    }}\n}}\n\n"
            ));
        } else {
            w(
                out,
                format!(
                    "impl ::crom::Viewable for {name} {{\n    type View<'a> = {name};\n\n    \
                 fn view(bytes: &[u8]) -> ::std::result::Result<{name}, ::crom::MessageError> {{\n        \
                 <Self as ::crom::Message>::decode(bytes)\n    }}\n}}\n\n"
                ),
            );
        }
        Ok(())
    }
}

/// Generates Rust code for `types` and every type they contain.
///
/// The result is a sequence of `pub mod <package> { pub mod <msg|srv|action> { ... } }`
/// items, meant to be included at the root of a module. It refers to the `crom` crate.
pub fn generate<S: Source>(registry: &mut Registry<S>, types: &[&str]) -> Result<String, Error> {
    let mut g = Generator { registry, own: None, specs: BTreeMap::new(), borrows: BTreeMap::new() };
    for t in types {
        g.add(t)?;
    }
    g.compute_borrows();

    let mut packages: BTreeMap<String, BTreeMap<&'static str, Vec<String>>> = BTreeMap::new();
    for name in g.specs.keys() {
        let t = TypeName::parse(name)?;
        packages.entry(t.package).or_default().entry(t.kind.as_str()).or_default().push(name.clone());
    }
    let mut out = String::from("// Generated by crom-idl. Do not edit.\n\n");
    for (package, kinds) in &packages {
        let _ = writeln!(out, "#[allow(non_camel_case_types, missing_docs, clippy::all)]\npub mod {package} {{");
        for (kind, names) in kinds {
            let _ = writeln!(out, "pub mod {} {{\n", ident(kind));
            for name in names {
                let spec = g.specs[name].clone();
                g.emit_struct(&mut out, &spec)?;
            }
            out.push_str("}\n");
        }
        out.push_str("}\n\n");
    }
    Ok(out)
}

/// The crate of one interface package (`crom_<package>`, D-136): the text of its `src/lib.rs`
/// and the other interface packages its types contain, whose crates it uses.
pub struct PackageCrate {
    /// `src/lib.rs`: `pub mod msg`, `srv` and `action` with the types of the package only.
    pub lib: String,
    /// The packages whose types these contain (their crates are `crom_<name>`).
    pub depends: BTreeSet<String>,
}

/// Generates the crate of `package` from `interfaces`, its whole interfaces (`pkg/msg/X`,
/// `pkg/srv/X`, `pkg/action/X`). A service gets its parts and a type `X` that is a
/// `crom::Service`; an action, its goal, result and feedback and a type `X` that is a
/// `crom::Action`. Its types refer to their own as `crate::...` and to those of other
/// packages as `::crom_<other>::...`.
pub fn generate_crate<S: Source>(
    registry: &mut Registry<S>,
    package: &str,
    interfaces: &[&str],
) -> Result<PackageCrate, Error> {
    let mut g =
        Generator { registry, own: Some(package.to_string()), specs: BTreeMap::new(), borrows: BTreeMap::new() };
    // What each kind adds: its parts, and its marker type.
    let mut markers: BTreeMap<&'static str, Vec<(String, String)>> = BTreeMap::new();
    for name in interfaces {
        let t = TypeName::parse(name)?;
        if t.package != package {
            return Err(err(name, format!("it is not an interface of {package}")));
        }
        let parts: &[&str] = match t.kind {
            crate::InterfaceKind::Msg => &[""],
            crate::InterfaceKind::Srv => &["_Request", "_Response"],
            crate::InterfaceKind::Action => &["_Goal", "_Result", "_Feedback"],
        };
        for part in parts {
            g.add(&format!("{name}{part}"))?;
        }
        if t.kind != crate::InterfaceKind::Msg {
            markers.entry(t.kind.as_str()).or_default().push((t.name.clone(), name.to_string()));
        }
    }
    g.compute_borrows();
    let mut kinds: BTreeMap<&'static str, Vec<String>> = BTreeMap::new();
    let mut depends = BTreeSet::new();
    for name in g.specs.keys() {
        let t = TypeName::parse(name)?;
        if t.package == package {
            kinds.entry(t.kind.as_str()).or_default().push(name.clone());
        } else {
            depends.insert(t.package);
        }
    }
    let mut lib = format!(
        "// Generated by crom-idl. Do not edit.\n\n//! The CROM types of the ROS 2 interfaces of `{package}`.\n\n\
         #![allow(non_camel_case_types, non_snake_case, missing_docs, clippy::all)]\n\n"
    );
    for (kind, names) in &kinds {
        let _ = writeln!(lib, "pub mod {} {{\n", ident(kind));
        for name in names {
            let spec = g.specs[name].clone();
            g.emit_struct(&mut lib, &spec)?;
        }
        for (marker, full) in markers.get(kind).map(Vec::as_slice).unwrap_or_default() {
            let _ = match *kind {
                "srv" => writeln!(
                    lib,
                    "/// `{full}`.\n#[derive(Debug, Clone, Copy, PartialEq, Eq)]\npub struct {marker};\n\n\
                     impl ::crom::Service for {marker} {{\n    const TYPE: &'static str = \"{full}\";\n    \
                     type Request = {marker}_Request;\n    type Response = {marker}_Response;\n}}\n"
                ),
                _ => writeln!(
                    lib,
                    "/// `{full}`.\n#[derive(Debug, Clone, Copy, PartialEq, Eq)]\npub struct {marker};\n\n\
                     impl ::crom::Action for {marker} {{\n    const TYPE: &'static str = \"{full}\";\n    \
                     type Goal = {marker}_Goal;\n    type Result = {marker}_Result;\n    type Feedback = {marker}_Feedback;\n}}\n"
                ),
            };
        }
        lib.push_str("}\n\n");
    }
    Ok(PackageCrate { lib, depends })
}

/// Every `pkg/msg/Name` type contained in the generated code for `types`, sorted.
pub fn closure<S: Source>(registry: &mut Registry<S>, types: &[&str]) -> Result<BTreeSet<String>, Error> {
    let mut all = BTreeSet::new();
    for t in types {
        let d = registry.description(t)?;
        all.insert(d.type_description.type_name);
        all.extend(d.referenced_type_descriptions.into_iter().map(|r| r.type_name));
    }
    Ok(all)
}

/// For a `build.rs`: generates `types` from the installed ROS packages into
/// `$OUT_DIR/crom_messages.rs` and returns its path.
pub fn generate_to_out_dir(types: &[&str]) -> Result<PathBuf, Box<dyn std::error::Error>> {
    println!("cargo:rerun-if-env-changed=AMENT_PREFIX_PATH");
    println!("cargo:rerun-if-env-changed=CONDA_PREFIX");
    let dirs = ShareDirs::from_env();
    if dirs.dirs().is_empty() {
        return Err("no ROS share directory found: set AMENT_PREFIX_PATH or CONDA_PREFIX".into());
    }
    let code = generate(&mut Registry::new(dirs), types)?;
    let path = PathBuf::from(std::env::var_os("OUT_DIR").ok_or("OUT_DIR is not set: call this from build.rs")?)
        .join(OUTPUT_FILE);
    std::fs::write(&path, code)?;
    Ok(path)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::MemorySource;

    fn registry() -> Registry<MemorySource> {
        let mut s = MemorySource::new();
        s.insert("a/msg/Time", "int32 sec\nuint32 nanosec")
            .insert("a/msg/Header", "Time stamp\nstring frame_id")
            .insert("a/msg/Empty", "")
            .insert(
                "a/msg/Everything",
                "uint8 KIND_A=1\nstring NAME=hello\nfloat64 PI=3.5\nHeader header\nbool flag true\nbyte b\nchar c\n\
                 float32 ratio 0.5\nint64 big -7\nstring label \"x y\"\nstring<=4 short\nuint8[] data\nuint8[16] uuid\n\
                 float64[36] covariance\nint32[] numbers\nint16[<=3] few\nstring[] names\nTime[] stamps\nHeader[2] two\n\
                 Empty nothing\nuint8 type\nbool self",
            )
            .insert("b/msg/Wide", "wstring w")
            .insert("b/msg/UsesWide", "Wide w")
            .insert("b/msg/BadDefault", "int32 x abc")
            .insert("b/srv/Do", "a/Time when\n---\nbool ok")
            .insert("b/action/Count", "int32 to\n---\nint32 last\n---\na/Header now");
        Registry::new(s)
    }

    #[test]
    fn the_crate_of_a_package_has_its_own_types_and_uses_the_others() {
        let c = generate_crate(&mut registry(), "b", &["b/msg/UsesWide", "b/srv/Do", "b/action/Count"]).unwrap();
        // Its own types, by kind, and nothing of another package.
        for item in [
            "pub mod msg {",
            "pub mod srv {",
            "pub mod action {",
            "pub struct UsesWide {",
            "pub struct Wide {",
            "pub struct Do_Request {",
            "pub struct Do_Response {",
            "pub struct Count_Goal {",
            "pub struct Count_Feedback {",
        ] {
            assert!(c.lib.contains(item), "{item} missing");
        }
        assert!(!c.lib.contains("pub struct Time {") && !c.lib.contains("pub mod a {"));
        // Its own by `crate::`, those of `a` from the crate `crom_a`.
        assert!(c.lib.contains("pub w: crate::msg::Wide,"), "{}", c.lib);
        assert!(c.lib.contains("pub when: ::crom_a::msg::Time,"), "{}", c.lib);
        assert!(c.lib.contains("::crom_a::msg::Header"), "{}", c.lib);
        assert_eq!(c.depends.iter().map(String::as_str).collect::<Vec<_>>(), ["a"]);
        // A service and an action are types the API takes as they are.
        assert!(c.lib.contains("impl ::crom::Service for Do {\n    const TYPE: &'static str = \"b/srv/Do\";"));
        assert!(c.lib.contains("type Request = Do_Request;\n    type Response = Do_Response;"));
        assert!(c.lib.contains("impl ::crom::Action for Count {"));
        assert!(c.lib.contains("type Feedback = Count_Feedback;"));
        // Only its own interfaces.
        assert!(generate_crate(&mut registry(), "b", &["a/msg/Time"]).is_err());
        // A package that uses nothing else depends on nothing.
        assert!(generate_crate(&mut registry(), "a", &["a/msg/Header"]).unwrap().depends.is_empty());
    }

    #[test]
    fn structure_of_the_output() {
        let code = generate(&mut registry(), &["a/msg/Everything"]).unwrap();
        // One module per package and kind, with every contained type.
        assert_eq!(code.matches("pub mod a {").count(), 1);
        assert_eq!(code.matches("pub mod msg {").count(), 1);
        for name in ["Time", "Header", "Empty", "Everything"] {
            assert_eq!(code.matches(&format!("pub struct {name} {{")).count(), 1, "{name}");
            assert!(code.contains(&format!("impl ::crom::Message for {name} {{")), "{name}");
            assert!(code.contains(&format!("impl ::crom::Viewable for {name} {{")), "{name}");
        }
        assert!(code.contains("const TYPE: &'static str = \"a/msg/Everything\";"));
        assert!(code.contains("pub const TYPE_HASH: &'static str = \"RIHS01_"));
        // Types unrelated to the request are not generated.
        assert!(!code.contains("Wide"));
    }

    #[test]
    fn field_types() {
        let code = generate(&mut registry(), &["a/msg/Everything"]).unwrap();
        for line in [
            "    pub header: super::super::a::msg::Header,",
            "    pub flag: bool,",
            "    pub b: u8,",
            "    pub c: u8,",
            "    pub ratio: f32,",
            "    pub big: i64,",
            "    pub label: ::std::string::String,",
            "    pub data: ::std::vec::Vec<u8>,",
            "    pub uuid: [u8; 16],",
            "    pub covariance: [f64; 36],",
            "    pub numbers: ::std::vec::Vec<i32>,",
            "    pub few: ::std::vec::Vec<i16>,",
            "    pub names: ::std::vec::Vec<::std::string::String>,",
            "    pub stamps: ::std::vec::Vec<super::super::a::msg::Time>,",
            "    pub two: [super::super::a::msg::Header; 2],",
            "    pub nothing: super::super::a::msg::Empty,",
            // Rust keywords become raw identifiers, or get a suffix when they cannot.
            "    pub r#type: u8,",
            "    pub self_: bool,",
        ] {
            assert!(code.contains(line), "missing: {line}");
        }
    }

    #[test]
    fn views_borrow_only_where_it_pays() {
        let code = generate(&mut registry(), &["a/msg/Everything"]).unwrap();
        // Time has nothing to borrow: it is its own view.
        assert!(code.contains("impl ::crom::Viewable for Time {\n    type View<'a> = Time;"));
        assert!(!code.contains("pub struct TimeView"));
        assert!(!code.contains("pub struct EmptyView"));
        // Header has a string; Everything has strings and buffers.
        assert!(code.contains("pub struct HeaderView<'a> {"));
        assert!(code.contains("    pub frame_id: &'a str,"));
        for line in [
            "    pub header: super::super::a::msg::HeaderView<'a>,",
            "    pub data: &'a [u8],",
            "    pub uuid: &'a [u8],",
            "    pub names: ::std::vec::Vec<&'a str>,",
            "    pub covariance: ::std::vec::Vec<f64>,",
            "    pub stamps: ::std::vec::Vec<super::super::a::msg::Time>,",
            "    pub two: ::std::vec::Vec<super::super::a::msg::HeaderView<'a>>,",
        ] {
            assert!(code.contains(line), "missing: {line}");
        }
    }

    #[test]
    fn constants_and_defaults() {
        let code = generate(&mut registry(), &["a/msg/Everything"]).unwrap();
        assert!(code.contains("    pub const KIND_A: u8 = 1;"));
        assert!(code.contains("    pub const NAME: &'static str = \"hello\";"));
        assert!(code.contains("    pub const PI: f64 = 3.5;"));
        assert!(code.contains("            flag: true,"));
        assert!(code.contains("            ratio: 0.5f32,"));
        assert!(code.contains("            big: -7i64,"));
        assert!(code.contains("            label: ::std::string::String::from(\"x y\"),"));
        assert!(code.contains("            covariance: ::std::array::from_fn(|_| ::std::default::Default::default()),"));
        assert!(code.contains("            data: ::std::default::Default::default(),"));
    }

    #[test]
    fn bounds_and_empty_structures_are_handled() {
        let code = generate(&mut registry(), &["a/msg/Everything"]).unwrap();
        assert!(code.contains("w.bound(self.short.chars().count(), 4, \"short\")?; w.string(&self.short)?;"));
        assert!(code.contains("w.bound(self.few.len(), 3, \"few\")?; w.len(self.few.len())?;"));
        assert!(code.contains("r.bound(n, 3, \"few\")?;"));
        // An empty structure is one placeholder byte on the wire.
        assert!(code.contains("        w.u8(0);\n        ::std::result::Result::Ok(())"));
        assert!(code.contains("        r.u8()?;\n        ::std::result::Result::Ok(Empty {"));
        // Sequence counts are checked against what is left of the message.
        assert!(code.contains("r.count(4)?"), "int32 elements take 4 bytes");
        assert!(code.contains("r.count(8)?") || code.contains("r.count(1)?"));
    }

    #[test]
    fn services_generate_their_parts() {
        let code = generate(&mut registry(), &["b/srv/Do_Request", "b/srv/Do_Response"]).unwrap();
        assert!(code.contains("pub mod srv {"));
        assert!(code.contains("pub struct Do_Request {"));
        assert!(code.contains("    pub when: super::super::a::msg::Time,"));
        assert!(code.contains("pub struct Do_Response {"));
        assert!(code.contains("pub mod a {"), "the request pulls in a/msg/Time");
    }

    #[test]
    fn errors() {
        let mut r = registry();
        assert!(matches!(generate(&mut r, &["nope/msg/Missing"]), Err(Error::NotFound(_))));
        assert!(matches!(generate(&mut r, &["not a type"]), Err(Error::InvalidTypeName(_))));
        // A wstring is a String, written and read as UTF-16, never borrowed by a view.
        let wide = generate(&mut r, &["b/msg/UsesWide"]).unwrap();
        assert!(wide.contains("    pub w: ::std::string::String,"), "{wide}");
        assert!(wide.contains("w.wstring(&self.w)?;"), "{wide}");
        assert!(wide.contains("r.wstring()?"), "{wide}");
        assert!(wide.contains("type View<'a> = Wide;"), "nothing to borrow: {wide}");
        match generate(&mut r, &["b/msg/BadDefault"]) {
            Err(Error::Parse { message, .. }) => assert!(message.contains("default value 'abc'"), "{message}"),
            other => panic!("expected a default-value error, got {other:?}"),
        }
        assert_eq!(generate(&mut r, &[]).unwrap(), "// Generated by crom-idl. Do not edit.\n\n");
    }

    #[test]
    fn output_is_deterministic_and_closure_matches() {
        let a = generate(&mut registry(), &["a/msg/Everything", "a/msg/Time"]).unwrap();
        let b = generate(&mut registry(), &["a/msg/Time", "a/msg/Everything", "a/msg/Everything"]).unwrap();
        assert_eq!(a, b, "order and repetition of the request do not matter");
        let all = closure(&mut registry(), &["a/msg/Everything"]).unwrap();
        assert_eq!(
            all.iter().map(String::as_str).collect::<Vec<_>>(),
            ["a/msg/Empty", "a/msg/Everything", "a/msg/Header", "a/msg/Time"]
        );
        for name in &all {
            assert!(a.contains(&format!("\"{name}\"")), "{name}");
        }
    }

    // ROS has messages named like standard Rust types; nothing generated may depend
    // on the short names being the standard ones.
    #[test]
    fn std_names_are_never_used_bare() {
        let mut s = MemorySource::new();
        s.insert("p/msg/String", "string data")
            .insert("p/msg/Vec", "String[] items\nuint8[] raw")
            .insert("p/msg/Result", "Vec v");
        let code = generate(&mut Registry::new(s), &["p/msg/Result"]).unwrap();
        for bare in [
            ": String,",
            ": Vec<",
            "-> Result<",
            " Ok(",
            "impl Message ",
            "impl Viewable ",
            "&mut Reader<",
            "&mut Writer<",
            "use ",
        ] {
            assert!(!code.contains(bare), "bare name in generated code: {bare:?}");
        }
        assert!(code.contains("    pub data: ::std::string::String,"));
        assert!(code.contains("    pub items: ::std::vec::Vec<super::super::p::msg::String>,"));
    }

    #[test]
    fn identifiers() {
        assert_eq!(ident("data"), "data");
        assert_eq!(ident("type"), "r#type");
        assert_eq!(ident("match"), "r#match");
        assert_eq!(ident("self"), "self_");
        assert_eq!(ident("super"), "super_");
        assert_eq!(ident("crate"), "crate_");
    }
}
