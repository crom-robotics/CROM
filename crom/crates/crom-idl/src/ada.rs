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

//! Ada code generation for messages.
//!
//! For each type, and for every type it contains, one package `<Package>.<Name>`
//! (files `<package>-<name>.ads` and `.adb`) with a record `Message`, its constants,
//! the default values of the definition, and `Encode`/`Decode` in CDR over the runtime
//! `Crom.CDR`. Each ROS package also gets its (empty) parent package.
//!
//! Strings are `Unbounded_String`, sequences are `Ada.Containers.Vectors`, fixed arrays
//! are constrained arrays and sequences of bytes are `Crom.Bytes.Buffer`. A name that
//! Ada reserves, or that would hide something the code needs, gets a suffix: the type
//! `sensor_msgs/msg/Range` is the package `Sensor_Msgs.Range_Msg`, a field `type` is
//! `type_Field`, a constant `ALL` is `ALL_Const`.

use crate::{Arity, BaseType, ConstValue, Error, Field, MessageSpec, Primitive, Registry, Source, TypeName};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

const RESERVED: &[&str] = &[
    "abort",
    "abs",
    "abstract",
    "accept",
    "access",
    "aliased",
    "all",
    "and",
    "array",
    "at",
    "begin",
    "body",
    "case",
    "constant",
    "declare",
    "delay",
    "delta",
    "digits",
    "do",
    "else",
    "elsif",
    "end",
    "entry",
    "exception",
    "exit",
    "for",
    "function",
    "generic",
    "goto",
    "if",
    "in",
    "interface",
    "is",
    "limited",
    "loop",
    "mod",
    "new",
    "not",
    "null",
    "of",
    "or",
    "others",
    "out",
    "overriding",
    "package",
    "parallel",
    "pragma",
    "private",
    "procedure",
    "protected",
    "raise",
    "range",
    "record",
    "rem",
    "renames",
    "requeue",
    "return",
    "reverse",
    "select",
    "separate",
    "some",
    "subtype",
    "synchronized",
    "tagged",
    "task",
    "terminate",
    "then",
    "type",
    "until",
    "use",
    "when",
    "while",
    "with",
    "xor",
];

// Names the generated packages use themselves, or that a declaration would hide.
const TAKEN: &[&str] = &[
    "message",
    "encode",
    "decode",
    "type_name",
    "type_hash",
    "standard",
    "interfaces",
    "ada",
    "system",
    "crom",
    "string",
    "boolean",
    "integer",
    "natural",
    "positive",
    "float",
    "character",
    "duration",
];

fn clashes(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    RESERVED.contains(&lower.as_str()) || TAKEN.contains(&lower.as_str())
}

fn err(interface: &str, message: String) -> Error {
    Error::Parse { interface: interface.to_string(), line: 0, message }
}

// An Ada identifier: letters, digits and single underscores, starting with a letter and
// not ending with an underscore.
fn valid_identifier(name: &str) -> bool {
    let bytes = name.as_bytes();
    !bytes.is_empty()
        && bytes[0].is_ascii_alphabetic()
        && bytes[bytes.len() - 1] != b'_'
        && bytes.iter().all(|b| b.is_ascii_alphanumeric() || *b == b'_')
        && !name.contains("__")
}

fn mangled(name: &str, suffix: &str) -> String {
    if clashes(name) {
        format!("{name}_{suffix}")
    } else {
        name.to_string()
    }
}

// `sensor_msgs` -> `Sensor_Msgs`.
fn capitalized(name: &str) -> String {
    name.split('_')
        .map(|part| {
            let mut chars = part.chars();
            chars.next().map(|c| c.to_ascii_uppercase().to_string() + chars.as_str()).unwrap_or_default()
        })
        .collect::<Vec<_>>()
        .join("_")
}

/// Ada package of a type: `sensor_msgs/msg/Image` is `Sensor_Msgs.Image`.
pub fn unit_name(full_name: &str) -> Result<String, Error> {
    let t = TypeName::parse(full_name)?;
    let (parent, child) = (mangled(&capitalized(&t.package), "Pkg"), mangled(&t.name, "Msg"));
    if !valid_identifier(&parent) || !valid_identifier(&child) {
        return Err(err(full_name, "its name cannot be an Ada identifier".to_string()));
    }
    Ok(format!("{parent}.{child}"))
}

// File name of a unit, the way GNAT expects it: lower case, dots as hyphens.
fn file_stem(unit: &str) -> String {
    unit.to_ascii_lowercase().replace('.', "-")
}

fn prim_type(p: Primitive) -> &'static str {
    match p {
        Primitive::Bool => "Boolean",
        Primitive::Byte | Primitive::Char | Primitive::Uint8 => "Interfaces.Unsigned_8",
        Primitive::Int8 => "Interfaces.Integer_8",
        Primitive::Int16 => "Interfaces.Integer_16",
        Primitive::Uint16 => "Interfaces.Unsigned_16",
        Primitive::Int32 => "Interfaces.Integer_32",
        Primitive::Uint32 => "Interfaces.Unsigned_32",
        Primitive::Int64 => "Interfaces.Integer_64",
        Primitive::Uint64 => "Interfaces.Unsigned_64",
        Primitive::Float32 => "Interfaces.IEEE_Float_32",
        Primitive::Float64 => "Interfaces.IEEE_Float_64",
    }
}

fn is_byte(base: &BaseType) -> bool {
    matches!(base, BaseType::Primitive(Primitive::Byte | Primitive::Char | Primitive::Uint8))
}

fn is_float(p: Primitive) -> bool {
    matches!(p, Primitive::Float32 | Primitive::Float64)
}

// An Ada string expression for arbitrary bytes: literals for what can be written,
// Character'Val for the rest.
fn string_expression(text: &str) -> String {
    let mut parts: Vec<String> = Vec::new();
    let mut literal = String::new();
    for b in text.bytes() {
        if (0x20..=0x7e).contains(&b) {
            if b == b'"' {
                literal.push('"');
            }
            literal.push(b as char);
        } else {
            if !literal.is_empty() {
                parts.push(format!("\"{literal}\""));
                literal.clear();
            }
            parts.push(format!("Character'Val ({b})"));
        }
    }
    if !literal.is_empty() || parts.is_empty() {
        parts.push(format!("\"{literal}\""));
    }
    // A lone Character'Val is a character, not a string.
    if parts.len() == 1 && parts[0].starts_with("Character") {
        return format!("(1 => {})", parts[0]);
    }
    parts.join(" & ")
}

// A real literal: Ada wants digits on both sides of the point.
fn float_literal(v: f64) -> Option<String> {
    if !v.is_finite() {
        return None;
    }
    let text = format!("{v:?}");
    let (mantissa, exponent) = match text.split_once('e') {
        Some((m, e)) => (m.to_string(), Some(e.to_string())),
        None => (text, None),
    };
    let mantissa = if mantissa.contains('.') { mantissa } else { format!("{mantissa}.0") };
    Some(match exponent {
        Some(e) => format!("{mantissa}E{e}"),
        None => mantissa,
    })
}

// A number as an expression of type `ty`. A negative one goes through a conversion: the
// minus of the type is not visible where the code is, the one of the literals is.
fn typed_number(ty: &str, literal: String) -> String {
    if literal.starts_with('-') {
        format!("{ty} ({literal})")
    } else {
        literal
    }
}

struct Generator {
    specs: BTreeMap<String, MessageSpec>,
    hashes: BTreeMap<String, String>,
    units: BTreeMap<String, String>,
}

impl Generator {
    fn field_name(f: &Field) -> String {
        mangled(&f.name, "Field")
    }

    fn elem_type(&self, base: &BaseType) -> String {
        match base {
            BaseType::Primitive(p) => prim_type(*p).to_string(),
            BaseType::String { .. } | BaseType::WString { .. } => "Ada.Strings.Unbounded.Unbounded_String".to_string(),
            BaseType::Nested(n) => format!("{}.Message", self.units[n]),
        }
    }

    // The equality of an element type, to instantiate containers with.
    fn elem_equal(&self, base: &BaseType) -> String {
        match base {
            BaseType::Primitive(Primitive::Bool) => "Standard.\"=\"".to_string(),
            BaseType::Primitive(_) => "Interfaces.\"=\"".to_string(),
            BaseType::String { .. } | BaseType::WString { .. } => "Ada.Strings.Unbounded.\"=\"".to_string(),
            BaseType::Nested(n) => format!("{}.\"=\"", self.units[n]),
        }
    }

    fn zero(base: &BaseType) -> Option<&'static str> {
        match base {
            BaseType::Primitive(Primitive::Bool) => Some("False"),
            BaseType::Primitive(p) if is_float(*p) => Some("0.0"),
            BaseType::Primitive(_) => Some("0"),
            _ => None,
        }
    }

    // Initial value of a single field: the default of the definition, or zero.
    fn initial(type_name: &str, f: &Field) -> Result<Option<String>, Error> {
        let Some(text) = &f.default else { return Ok(Self::zero(&f.ty.base).map(str::to_string)) };
        let bad = || err(type_name, format!("field '{}': cannot use the default value '{text}'", f.name));
        Ok(Some(match &f.ty.base {
            BaseType::Primitive(Primitive::Bool) => match text.as_str() {
                "true" | "True" | "1" => "True".to_string(),
                "false" | "False" | "0" => "False".to_string(),
                _ => return Err(bad()),
            },
            BaseType::Primitive(p) if is_float(*p) => {
                typed_number(prim_type(*p), float_literal(text.parse::<f64>().map_err(|_| bad())?).ok_or_else(bad)?)
            }
            BaseType::Primitive(p) => typed_number(prim_type(*p), text.parse::<i128>().map_err(|_| bad())?.to_string()),
            BaseType::String { .. } | BaseType::WString { .. } => {
                let t = text.as_str();
                let quoted = t.len() >= 2
                    && ((t.starts_with('"') && t.ends_with('"')) || (t.starts_with('\'') && t.ends_with('\'')));
                let inner = if quoted { &t[1..t.len() - 1] } else { t };
                format!("Ada.Strings.Unbounded.To_Unbounded_String ({})", string_expression(inner))
            }
            BaseType::Nested(_) => return Ok(None),
        }))
    }

    fn constant(type_name: &str, c: &crate::Constant) -> Result<String, Error> {
        let name = mangled(&c.name, "Const");
        if !valid_identifier(&name) {
            return Err(err(type_name, format!("constant '{}' cannot be an Ada identifier", c.name)));
        }
        let (ty, value) = match (&c.ty, &c.value) {
            (BaseType::Primitive(p), ConstValue::Bool(v)) => {
                (prim_type(*p), if *v { "True".to_string() } else { "False".to_string() })
            }
            (BaseType::Primitive(p), ConstValue::Int(v)) => (prim_type(*p), v.to_string()),
            (BaseType::Primitive(p), ConstValue::Uint(v)) => (prim_type(*p), v.to_string()),
            (BaseType::Primitive(p), ConstValue::Float(v)) => (
                prim_type(*p),
                float_literal(*v).ok_or_else(|| err(type_name, format!("constant '{}' has no Ada literal", c.name)))?,
            ),
            (_, ConstValue::Str(v)) => ("Standard.String", string_expression(v)),
            (_, other) => ("Standard.String", string_expression(&format!("{other:?}"))),
        };
        let value = if matches!(c.ty, BaseType::Primitive(_)) { typed_number(ty, value) } else { value };
        Ok(format!("   {name} : constant {ty} := {value};\n"))
    }

    // Statements that write the element `x`.
    fn put_elem(&self, base: &BaseType, x: &str, what: &str) -> String {
        match base {
            BaseType::Primitive(_) => format!("Crom.CDR.Put (W, {x});"),
            BaseType::String { bound: Some(b) } => {
                format!("Crom.CDR.Check_Bound (Crom.CDR.UTF8_Length ({x}), {b}, \"{what}\"); Crom.CDR.Put (W, {x});")
            }
            BaseType::String { .. } => format!("Crom.CDR.Put (W, {x});"),
            // A bound of a wstring counts its UTF-16 units.
            BaseType::WString { bound: Some(b) } => format!(
                "Crom.CDR.Check_Bound (Crom.CDR.UTF16_Length ({x}), {b}, \"{what}\"); Crom.CDR.Put_WString (W, {x});"
            ),
            BaseType::WString { .. } => format!("Crom.CDR.Put_WString (W, {x});"),
            BaseType::Nested(n) => format!("{}.Encode ({x}, W);", self.units[n]),
        }
    }

    fn get_elem(&self, base: &BaseType, x: &str, what: &str) -> String {
        match base {
            BaseType::Primitive(_) => format!("Crom.CDR.Get (R, {x});"),
            BaseType::String { bound: Some(b) } => {
                format!("Crom.CDR.Get (R, {x}); Crom.CDR.Check_Bound (Crom.CDR.UTF8_Length ({x}), {b}, \"{what}\");")
            }
            BaseType::String { .. } => format!("Crom.CDR.Get (R, {x});"),
            BaseType::WString { bound: Some(b) } => format!(
                "Crom.CDR.Get_WString (R, {x}); Crom.CDR.Check_Bound (Crom.CDR.UTF16_Length ({x}), {b}, \"{what}\");"
            ),
            BaseType::WString { .. } => format!("Crom.CDR.Get_WString (R, {x});"),
            BaseType::Nested(n) => format!("{}.Decode ({x}, R);", self.units[n]),
        }
    }

    fn min_size(base: &BaseType) -> usize {
        match base {
            BaseType::Primitive(p) => p.size(),
            BaseType::String { .. } | BaseType::WString { .. } => 4,
            BaseType::Nested(_) => 1,
        }
    }

    fn encode_field(&self, f: &Field) -> String {
        let name = Self::field_name(f);
        let me = format!("M.{name}");
        let bound = |length: String| match f.ty.arity {
            Arity::BoundedSequence(b) => format!("      Crom.CDR.Check_Bound ({length}, {b}, \"{}\");\n", f.name),
            _ => String::new(),
        };
        match f.ty.arity {
            Arity::Single => format!("      {}\n", self.put_elem(&f.ty.base, &me, &f.name)),
            Arity::Array(_) => {
                format!("      for Item of {me} loop\n         {}\n      end loop;\n", self.put_elem(&f.ty.base, "Item", &f.name))
            }
            _ if is_byte(&f.ty.base) => {
                format!("{}      Crom.CDR.Put (W, {me});\n", bound(format!("Crom.Bytes.Length ({me})")))
            }
            _ => format!(
                "{}      Crom.CDR.Put_Length (W, Natural ({me}.Length));\n      for Item of {me} loop\n         {}\n      end loop;\n",
                bound(format!("Natural ({me}.Length)")),
                self.put_elem(&f.ty.base, "Item", &f.name)
            ),
        }
    }

    fn decode_field(&self, f: &Field) -> String {
        let name = Self::field_name(f);
        let me = format!("M.{name}");
        let check = |length: &str| match f.ty.arity {
            Arity::BoundedSequence(b) => format!("Crom.CDR.Check_Bound ({length}, {b}, \"{}\");", f.name),
            _ => String::new(),
        };
        match f.ty.arity {
            Arity::Single => format!("      {}\n", self.get_elem(&f.ty.base, &me, &f.name)),
            Arity::Array(_) => {
                format!(
                    "      for Item of {me} loop\n         {}\n      end loop;\n",
                    self.get_elem(&f.ty.base, "Item", &f.name)
                )
            }
            _ if is_byte(&f.ty.base) => {
                let bound = check(&format!("Crom.Bytes.Length ({me})"));
                let bound = if bound.is_empty() { String::new() } else { format!("      {bound}\n") };
                format!("      Crom.CDR.Get (R, {me});\n{bound}")
            }
            _ => {
                let bound = check("Count");
                let bound = if bound.is_empty() { String::new() } else { format!("         {bound}\n") };
                format!(
                    "      declare\n         Count : Natural;\n      begin\n         Crom.CDR.Get_Count (R, {min}, Count);\n{bound}         {me}.Clear;\n         {me}.Reserve_Capacity (Ada.Containers.Count_Type (Count));\n         for Index in 1 .. Count loop\n            declare\n               Item : {elem};\n            begin\n               {get}\n               {me}.Append (Item);\n            end;\n         end loop;\n      end;\n",
                    min = Self::min_size(&f.ty.base),
                    elem = self.elem_type(&f.ty.base),
                    get = self.get_elem(&f.ty.base, "Item", &f.name),
                )
            }
        }
    }

    fn files(&self, spec: &MessageSpec) -> Result<(String, String), Error> {
        let unit = &self.units[&spec.name];
        let mut fields_seen: BTreeSet<String> = BTreeSet::new();
        let mut withs: BTreeSet<String> = BTreeSet::new();
        withs.insert("Crom.CDR".to_string());
        let (mut helpers, mut components) = (String::new(), String::new());
        for f in &spec.fields {
            let name = Self::field_name(f);
            if !valid_identifier(&name) || !fields_seen.insert(name.to_ascii_lowercase()) {
                return Err(err(&spec.name, format!("field '{}' cannot be an Ada component", f.name)));
            }
            // A sequence of bytes is a buffer: it does not name the element type.
            let buffer =
                is_byte(&f.ty.base) && matches!(f.ty.arity, Arity::BoundedSequence(_) | Arity::UnboundedSequence);
            match &f.ty.base {
                BaseType::Primitive(Primitive::Bool) => {}
                BaseType::Primitive(_) => {
                    if !buffer {
                        withs.insert("Interfaces".to_string());
                    }
                }
                BaseType::String { .. } | BaseType::WString { .. } => {
                    withs.insert("Ada.Strings.Unbounded".to_string());
                }
                BaseType::Nested(n) => {
                    withs.insert(self.units[n].clone());
                }
            }
            let elem = self.elem_type(&f.ty.base);
            let component = match f.ty.arity {
                Arity::Single => match Self::initial(&spec.name, f)? {
                    Some(value) => format!("{elem} := {value}"),
                    None => elem,
                },
                Arity::Array(n) => {
                    let _ = writeln!(helpers, "   type {name}_Array is array (1 .. {n}) of {elem};");
                    match Self::zero(&f.ty.base) {
                        Some(zero) => format!("{name}_Array := (others => {zero})"),
                        None => format!("{name}_Array"),
                    }
                }
                _ if is_byte(&f.ty.base) => {
                    withs.insert("Crom.Bytes".to_string());
                    "Crom.Bytes.Buffer".to_string()
                }
                _ => {
                    withs.insert("Ada.Containers.Vectors".to_string());
                    let _ = writeln!(
                        helpers,
                        "   package {name}_Vectors is new Ada.Containers.Vectors\n     (Positive, {elem}, {});",
                        self.elem_equal(&f.ty.base)
                    );
                    format!("{name}_Vectors.Vector")
                }
            };
            let _ = writeln!(components, "      {name} : {component};");
        }

        if spec.constants.iter().any(|c| matches!(c.ty, BaseType::Primitive(p) if p != Primitive::Bool)) {
            withs.insert("Interfaces".to_string());
        }
        let mut ads = format!("--  Generated by crom-idl from {}. Do not edit.\n\n", spec.name);
        for w in &withs {
            let _ = writeln!(ads, "with {w};");
        }
        let _ = writeln!(ads, "\npackage {unit} is\n");
        let _ = writeln!(ads, "   --  ROS 2 type name and type hash.");
        let _ = writeln!(ads, "   Type_Name : constant Standard.String := \"{}\";", spec.name);
        let _ = writeln!(ads, "   Type_Hash : constant Standard.String :=\n     \"{}\";", self.hashes[&spec.name]);
        if !spec.constants.is_empty() {
            ads.push('\n');
            let mut seen: BTreeSet<String> = BTreeSet::new();
            for c in &spec.constants {
                if !seen.insert(c.name.to_ascii_lowercase()) {
                    return Err(err(&spec.name, format!("constant '{}' differs from another only in case", c.name)));
                }
                ads.push_str(&Self::constant(&spec.name, c)?);
            }
        }
        if !helpers.is_empty() {
            // Containers of records get alignment padding; GNAT warns, and -gnatwe would fail.
            ads.push_str("\n   pragma Warnings (Off, \"component of * padded by *\");\n");
            ads.push_str(&helpers);
            ads.push_str("   pragma Warnings (On, \"component of * padded by *\");\n");
        }
        if spec.fields.is_empty() {
            ads.push_str("\n   type Message is null record;\n");
        } else {
            let _ = write!(ads, "\n   type Message is record\n{components}   end record;\n");
        }
        ads.push_str(
            "\n   --  Writes the fields in CDR.\n   procedure Encode (M : Message; W : in out Crom.CDR.Writer);\n",
        );
        ads.push_str("\n   --  Reads the fields from CDR. Raises Crom.Message_Error if they are not there.\n   procedure Decode (M : out Message; R : in out Crom.CDR.Reader);\n");
        let _ = writeln!(ads, "\nend {unit};");

        let mut adb = format!("--  Generated by crom-idl from {}. Do not edit.\n\n", spec.name);
        let uses_vectors = spec.fields.iter().any(|f| {
            matches!(f.ty.arity, Arity::BoundedSequence(_) | Arity::UnboundedSequence) && !is_byte(&f.ty.base)
        });
        if uses_vectors {
            adb.push_str("with Ada.Containers;\n");
        }
        if spec.fields.is_empty() && !withs.contains("Interfaces") {
            adb.push_str("with Interfaces;\n");
        }
        let _ = writeln!(adb, "\npackage body {unit} is\n");
        adb.push_str("   procedure Encode (M : Message; W : in out Crom.CDR.Writer) is\n");
        if spec.fields.is_empty() {
            // Placeholder member of an empty structure.
            adb.push_str(
                "      pragma Unreferenced (M);\n   begin\n      Crom.CDR.Put (W, Interfaces.Unsigned_8'(0));\n",
            );
        } else {
            adb.push_str("   begin\n");
            for f in &spec.fields {
                adb.push_str(&self.encode_field(f));
            }
        }
        adb.push_str("   end Encode;\n\n   procedure Decode (M : out Message; R : in out Crom.CDR.Reader) is\n");
        if spec.fields.is_empty() {
            adb.push_str("      Placeholder : Interfaces.Unsigned_8;\n   begin\n      Crom.CDR.Get (R, Placeholder);\n      M := (null record);\n");
        } else {
            adb.push_str("   begin\n");
            for f in &spec.fields {
                adb.push_str(&self.decode_field(f));
            }
        }
        let _ = writeln!(adb, "   end Decode;\n\nend {unit};");
        Ok((ads, adb))
    }
}

/// Generates the Ada sources of `types` and of every type they contain.
///
/// Returns the text of each file by its name: `<package>-<name>.ads` and `.adb` for each
/// type, and `<package>.ads` for the parent package of each ROS package. They use the
/// runtime of the Ada API (`Crom.CDR`, `Crom.Bytes`).
pub fn generate<S: Source>(registry: &mut Registry<S>, types: &[&str]) -> Result<BTreeMap<String, String>, Error> {
    let mut g = Generator { specs: BTreeMap::new(), hashes: BTreeMap::new(), units: BTreeMap::new() };
    for name in types {
        let description = registry.description(name)?;
        let names = std::iter::once(&description.type_description).chain(&description.referenced_type_descriptions);
        for n in names.map(|t| t.type_name.clone()).collect::<Vec<_>>() {
            if g.specs.contains_key(&n) {
                continue;
            }
            let spec = registry.spec(&n)?.clone();
            g.hashes.insert(n.clone(), registry.hash(&n)?.to_string());
            g.units.insert(n.clone(), unit_name(&n)?);
            g.specs.insert(n, spec);
        }
    }
    let mut out: BTreeMap<String, String> = BTreeMap::new();
    let mut owner: BTreeMap<String, String> = BTreeMap::new();
    // What is asked comes ready to use (D-136): its generic of the Ada API instantiated.
    for (unit, text) in instances(types)? {
        let stem = file_stem(&unit);
        if let Some(other) = owner.insert(stem.clone(), unit.clone()) {
            return Err(err(&unit, format!("its Ada package is also the one of {other}")));
        }
        out.insert(format!("{stem}.ads"), text);
    }
    for (name, spec) in &g.specs {
        let unit = &g.units[name];
        let stem = file_stem(unit);
        // Ada does not tell names apart by case, and files even less.
        if let Some(other) = owner.insert(stem.clone(), name.clone()) {
            return Err(err(name, format!("its Ada package {unit} is also the one of {other}")));
        }
        let (ads, adb) = g.files(spec)?;
        out.insert(format!("{stem}.ads"), ads);
        out.insert(format!("{stem}.adb"), adb);
        let parent = unit.split('.').next().unwrap_or(unit);
        out.entry(format!("{}.ads", parent.to_ascii_lowercase())).or_insert_with(|| {
            format!("--  Generated by crom-idl. Do not edit.\n\n--  Messages of the ROS 2 package {}.\npackage {parent} is\n   pragma Pure;\nend {parent};\n", TypeName::parse(name).map(|t| t.package).unwrap_or_default())
        });
    }
    Ok(out)
}

// The generic of the Ada API each asked type is used with, instantiated, by unit: a message
// gets `<unit>.Topics` (Crom.Topics); the parts of a service, `<package>.<name>_Service`
// (Crom.Services); those of an action, `<package>.<name>_Action` (Crom.Actions).
fn instances(types: &[&str]) -> Result<Vec<(String, String)>, Error> {
    let units: BTreeMap<String, String> =
        types.iter().filter_map(|t| unit_name(t).ok().map(|u| (t.to_string(), u))).collect();
    const HEAD: &str = "--  Generated by crom-idl. Do not edit.\n\n";
    let trio = |unit: &str| format!("{unit}.Message, {unit}.Encode, {unit}.Decode");
    let mut made = Vec::new();
    for name in types {
        let Some(unit) = units.get(*name) else { continue };
        let t = TypeName::parse(name)?;
        if t.kind == crate::InterfaceKind::Msg {
            made.push((
                format!("{unit}.Topics"),
                format!(
                    "{HEAD}with Crom.Topics;\n\n--  Topics of {name}.\npackage {unit}.Topics is new Crom.Topics\n  \
                     ({unit}.Message, {unit}.Type_Name, {unit}.Encode, {unit}.Decode);\n"
                ),
            ));
            continue;
        }
        let whole =
            |suffix: &str| t.name.strip_suffix(suffix).map(|base| format!("{}/{}/{base}", t.package, t.kind.as_str()));
        let part = |base: &str, suffix: &str| {
            units.get(&format!("{base}{suffix}")).filter(|_| types.contains(&format!("{base}{suffix}").as_str()))
        };
        let parent = unit.split('.').next().unwrap_or(unit);
        if let Some(service) = whole("_Request").filter(|_| t.kind == crate::InterfaceKind::Srv) {
            if let (Some(request), Some(response)) = (part(&service, "_Request"), part(&service, "_Response")) {
                let child =
                    format!("{parent}.{}", mangled(&format!("{}_Service", TypeName::parse(&service)?.name), "Srv"));
                made.push((
                    child.clone(),
                    format!(
                        "{HEAD}with Crom.Services;\nwith {request};\nwith {response};\n\n--  The service {service}.\n\
                         package {child} is new Crom.Services\n  (\"{service}\",\n   {},\n   {});\n",
                        trio(request),
                        trio(response)
                    ),
                ));
            }
        }
        if let Some(action) = whole("_Goal").filter(|_| t.kind == crate::InterfaceKind::Action) {
            if let (Some(goal), Some(result), Some(feedback)) =
                (part(&action, "_Goal"), part(&action, "_Result"), part(&action, "_Feedback"))
            {
                let child =
                    format!("{parent}.{}", mangled(&format!("{}_Action", TypeName::parse(&action)?.name), "Act"));
                made.push((
                    child.clone(),
                    format!(
                        "{HEAD}with Crom.Actions;\nwith {goal};\nwith {result};\nwith {feedback};\n\n--  The action {action}.\n\
                         package {child} is new Crom.Actions\n  (\"{action}\",\n   {},\n   {},\n   {});\n",
                        trio(goal),
                        trio(result),
                        trio(feedback)
                    ),
                ));
            }
        }
    }
    Ok(made)
}

/// Writes into `dir` the instances of [`generate`] for `types` together: a service gets its
/// `_Service` when both its parts are among them, an action its `_Action` when its three are.
/// For whoever generates the types one by one. Returns the paths.
pub fn instances_to_dir(types: &[&str], dir: &Path) -> Result<Vec<PathBuf>, Box<dyn std::error::Error>> {
    std::fs::create_dir_all(dir)?;
    let mut written = Vec::new();
    for (unit, text) in instances(types)? {
        let path = dir.join(format!("{}.ads", file_stem(&unit)));
        if std::fs::read_to_string(&path).ok().as_deref() != Some(text.as_str()) {
            std::fs::write(&path, text)?;
        }
        written.push(path);
    }
    Ok(written)
}

/// Generates the sources into `dir` (created if missing) and returns their paths. A file
/// whose text did not change is left alone, so that nothing is recompiled for it.
pub fn generate_to_dir<S: Source>(
    registry: &mut Registry<S>,
    types: &[&str],
    dir: &Path,
) -> Result<Vec<PathBuf>, Box<dyn std::error::Error>> {
    std::fs::create_dir_all(dir)?;
    let mut written = Vec::new();
    for (name, text) in generate(registry, types)? {
        let path = dir.join(&name);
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
        s.insert("a_b/msg/Time", "int32 sec\nuint32 nanosec")
            .insert("a_b/msg/Header", "Time stamp\nstring frame_id")
            .insert(
                "b/msg/Everything",
                "uint8 KIND_A=1\nint64 LOWEST=-9223372036854775808\nfloat32 HALF=0.5\nfloat64 BIG=1e300\n\
                 string GREETING=\"hi there\"\nbool YES=true\nuint8 ALL=7\n\
                 a_b/Header header\nbool flag true\nint8 small -3\nfloat64 ratio 1.5\nstring name \"abc\"\n\
                 string<=5 short_name\nfloat64[9] matrix\nuint8[] data\nuint8[4] quad\na_b/Time[] times\n\
                 a_b/Time[2] pair\nint32[<=3] few\nstring[] words\nuint8[<=8] limited\nuint32 type\nint16 range",
            )
            .insert("b/msg/Empty", "")
            .insert("b/msg/Range", "float32 range")
            .insert("b/msg/String", "string data")
            .insert("b/msg/Wide", "wstring text")
            .insert("b/srv/Do", "int32 x\n---\nbool ok")
            .insert("b/action/Count", "int32 to\n---\nint32 last\n---\nint32 now");
        Registry::new(s)
    }

    #[test]
    fn what_is_asked_comes_instantiated() {
        let asked = [
            "b/msg/Range",
            "b/srv/Do_Request",
            "b/srv/Do_Response",
            "b/action/Count_Goal",
            "b/action/Count_Result",
            "b/action/Count_Feedback",
        ];
        let parts = generate(&mut registry(), &asked).unwrap();
        assert_eq!(
            parts["b-range_msg-topics.ads"],
            "--  Generated by crom-idl. Do not edit.\n\nwith Crom.Topics;\n\n--  Topics of b/msg/Range.\n\
             package B.Range_Msg.Topics is new Crom.Topics\n  (B.Range_Msg.Message, B.Range_Msg.Type_Name, B.Range_Msg.Encode, B.Range_Msg.Decode);\n"
        );
        let service = &parts["b-do_service.ads"];
        assert!(service.contains("package B.Do_Service is new Crom.Services\n  (\"b/srv/Do\""), "{service}");
        assert!(service.contains("B.Do_Request.Message, B.Do_Request.Encode, B.Do_Request.Decode"), "{service}");
        assert!(service.contains("with B.Do_Response;"), "{service}");
        let action = &parts["b-count_action.ads"];
        assert!(action.contains("package B.Count_Action is new Crom.Actions\n  (\"b/action/Count\""), "{action}");
        assert!(
            action.contains("B.Count_Feedback.Message, B.Count_Feedback.Encode, B.Count_Feedback.Decode"),
            "{action}"
        );
        // Only what was asked: a service with one part asked, or a type only contained, has none.
        let half = generate(&mut registry(), &["b/srv/Do_Request", "b/msg/Everything"]).unwrap();
        assert!(!half.contains_key("b-do_service.ads"));
        assert!(half.contains_key("b-everything-topics.ads") && !half.contains_key("a_b-time-topics.ads"));
    }

    #[test]
    fn units_and_files() {
        assert_eq!(unit_name("sensor_msgs/msg/Image").unwrap(), "Sensor_Msgs.Image");
        assert_eq!(unit_name("sensor_msgs/msg/Range").unwrap(), "Sensor_Msgs.Range_Msg");
        assert_eq!(unit_name("std_msgs/msg/String").unwrap(), "Std_Msgs.String_Msg");
        assert_eq!(unit_name("std_srvs/srv/SetBool_Request").unwrap(), "Std_Srvs.SetBool_Request");
        assert_eq!(unit_name("interfaces/msg/Message").unwrap(), "Interfaces_Pkg.Message_Msg");
        assert!(unit_name("nonsense").is_err());

        let files = generate(&mut registry(), &["b/msg/Everything"]).unwrap();
        assert_eq!(
            files.keys().collect::<Vec<_>>(),
            [
                "a_b-header.adb",
                "a_b-header.ads",
                "a_b-time.adb",
                "a_b-time.ads",
                "a_b.ads",
                "b-everything-topics.ads",
                "b-everything.adb",
                "b-everything.ads",
                "b.ads"
            ]
        );
        assert!(files["a_b.ads"].contains("package A_B is\n   pragma Pure;\nend A_B;\n"));
        // Asking for a contained type too adds only its instance.
        let mut both = generate(&mut registry(), &["a_b/msg/Time", "b/msg/Everything"]).unwrap();
        assert!(both.remove("a_b-time-topics.ads").is_some());
        assert_eq!(both, files);
    }

    #[test]
    fn the_specification() {
        let files = generate(&mut registry(), &["b/msg/Everything"]).unwrap();
        let ads = &files["b-everything.ads"];
        for expected in [
            "with A_B.Header;\nwith A_B.Time;\nwith Ada.Containers.Vectors;\nwith Ada.Strings.Unbounded;\nwith Crom.Bytes;\nwith Crom.CDR;\nwith Interfaces;\n",
            "package B.Everything is\n",
            "   Type_Name : constant Standard.String := \"b/msg/Everything\";\n",
            "   Type_Hash : constant Standard.String :=\n     \"RIHS01_",
            "   KIND_A : constant Interfaces.Unsigned_8 := 1;\n",
            "   LOWEST : constant Interfaces.Integer_64 := Interfaces.Integer_64 (-9223372036854775808);\n",
            "   HALF : constant Interfaces.IEEE_Float_32 := 0.5;\n",
            "   BIG : constant Interfaces.IEEE_Float_64 := 1.0E300;\n",
            "   GREETING : constant Standard.String := \"hi there\";\n",
            "   YES : constant Boolean := True;\n",
            // A reserved word as a constant gets a suffix.
            "   ALL_Const : constant Interfaces.Unsigned_8 := 7;\n",
            "   pragma Warnings (Off, \"component of * padded by *\");\n   type matrix_Array",
            "   pragma Warnings (On, \"component of * padded by *\");\n\n   type Message is record\n",
            "   type matrix_Array is array (1 .. 9) of Interfaces.IEEE_Float_64;\n",
            "   package times_Vectors is new Ada.Containers.Vectors\n     (Positive, A_B.Time.Message, A_B.Time.\"=\");\n",
            "   package few_Vectors is new Ada.Containers.Vectors\n     (Positive, Interfaces.Integer_32, Interfaces.\"=\");\n",
            "   package words_Vectors is new Ada.Containers.Vectors\n     (Positive, Ada.Strings.Unbounded.Unbounded_String, Ada.Strings.Unbounded.\"=\");\n",
            "   type Message is record\n      header : A_B.Header.Message;\n      flag : Boolean := True;\n      small : Interfaces.Integer_8 := Interfaces.Integer_8 (-3);\n      ratio : Interfaces.IEEE_Float_64 := 1.5;\n",
            "      name : Ada.Strings.Unbounded.Unbounded_String := Ada.Strings.Unbounded.To_Unbounded_String (\"abc\");\n",
            "      short_name : Ada.Strings.Unbounded.Unbounded_String;\n",
            "      matrix : matrix_Array := (others => 0.0);\n",
            "      data : Crom.Bytes.Buffer;\n",
            "      quad : quad_Array := (others => 0);\n",
            "      times : times_Vectors.Vector;\n",
            "      pair : pair_Array;\n",
            "      limited_Field : Crom.Bytes.Buffer;\n",
            // Reserved words as fields get a suffix.
            "      type_Field : Interfaces.Unsigned_32 := 0;\n      range_Field : Interfaces.Integer_16 := 0;\n   end record;\n",
            "   procedure Encode (M : Message; W : in out Crom.CDR.Writer);\n",
            "   procedure Decode (M : out Message; R : in out Crom.CDR.Reader);\n",
            "end B.Everything;\n",
        ] {
            assert!(ads.contains(expected), "missing {expected:?} in:\n{ads}");
        }
    }

    #[test]
    fn the_body() {
        let files = generate(&mut registry(), &["b/msg/Everything"]).unwrap();
        let adb = &files["b-everything.adb"];
        for expected in [
            "with Ada.Containers;\n\npackage body B.Everything is\n",
            "      A_B.Header.Encode (M.header, W);\n      Crom.CDR.Put (W, M.flag);\n",
            "      Crom.CDR.Check_Bound (Crom.CDR.UTF8_Length (M.short_name), 5, \"short_name\"); Crom.CDR.Put (W, M.short_name);\n",
            "      for Item of M.matrix loop\n         Crom.CDR.Put (W, Item);\n      end loop;\n",
            "      Crom.CDR.Put (W, M.data);\n",
            "      Crom.CDR.Put_Length (W, Natural (M.times.Length));\n      for Item of M.times loop\n         A_B.Time.Encode (Item, W);\n      end loop;\n",
            "      Crom.CDR.Check_Bound (Natural (M.few.Length), 3, \"few\");\n      Crom.CDR.Put_Length (W, Natural (M.few.Length));\n",
            "      Crom.CDR.Check_Bound (Crom.Bytes.Length (M.limited_Field), 8, \"limited\");\n      Crom.CDR.Put (W, M.limited_Field);\n",
            "      A_B.Header.Decode (M.header, R);\n      Crom.CDR.Get (R, M.flag);\n",
            "      for Item of M.pair loop\n         A_B.Time.Decode (Item, R);\n      end loop;\n",
            "         Crom.CDR.Get_Count (R, 4, Count);\n         Crom.CDR.Check_Bound (Count, 3, \"few\");\n         M.few.Clear;\n         M.few.Reserve_Capacity (Ada.Containers.Count_Type (Count));\n",
            "               Item : A_B.Time.Message;\n            begin\n               A_B.Time.Decode (Item, R);\n               M.times.Append (Item);\n",
            "      Crom.CDR.Get (R, M.limited_Field);\n      Crom.CDR.Check_Bound (Crom.Bytes.Length (M.limited_Field), 8, \"limited\");\n",
            "      Crom.CDR.Get (R, M.type_Field);\n      Crom.CDR.Get (R, M.range_Field);\n   end Decode;\n\nend B.Everything;\n",
        ] {
            assert!(adb.contains(expected), "missing {expected:?} in:\n{adb}");
        }
    }

    #[test]
    fn empty_messages_and_names_that_need_a_suffix() {
        let files = generate(&mut registry(), &["b/msg/Empty", "b/msg/Range", "b/msg/String"]).unwrap();
        assert!(files["b-empty.ads"].contains("   type Message is null record;\n"));
        assert!(files["b-empty.adb"].contains("      Crom.CDR.Put (W, Interfaces.Unsigned_8'(0));\n"));
        assert!(files["b-empty.adb"].contains("      Crom.CDR.Get (R, Placeholder);\n"));
        assert!(files["b-range_msg.ads"].contains("package B.Range_Msg is\n"));
        assert!(files["b-range_msg.ads"].contains("      range_Field : Interfaces.IEEE_Float_32 := 0.0;\n"));
        assert!(files["b-string_msg.ads"].contains("package B.String_Msg is\n"));
        let parts = generate(&mut registry(), &["b/srv/Do_Request", "b/srv/Do_Response"]).unwrap();
        assert!(parts["b-do_response.ads"].contains("Type_Name : constant Standard.String := \"b/srv/Do_Response\";"));
    }

    #[test]
    fn what_cannot_be_generated_is_an_error() {
        // A wstring is UTF-8 text in an Unbounded_String, UTF-16 on the wire.
        let wide = generate(&mut registry(), &["b/msg/Wide"]).unwrap();
        let body = wide.iter().find(|(f, _)| f.ends_with("wide.adb")).map(|(_, t)| t.clone()).unwrap();
        assert!(body.contains("Crom.CDR.Put_WString (W, M.text);"), "{body}");
        assert!(body.contains("Crom.CDR.Get_WString (R, M.text);"), "{body}");
        assert!(generate(&mut registry(), &["b/msg/Nope"]).is_err());
        let mut s = MemorySource::new();
        s.insert("c/msg/Bad", "bool flag maybe")
            .insert("c/msg/Inf", "float64 x inf")
            .insert("c/msg/Same", "int8 x")
            .insert("c/msg/SAME", "int8 x");
        let mut r = Registry::new(s);
        for t in ["c/msg/Bad", "c/msg/Inf"] {
            assert!(generate(&mut r, &[t]).unwrap_err().to_string().contains("default value"), "{t}");
        }
        // Two types that Ada cannot tell apart.
        let e = generate(&mut r, &["c/msg/Same", "c/msg/SAME"]).unwrap_err();
        assert!(e.to_string().contains("is also the one of"), "{e}");
    }

    #[test]
    fn literals() {
        assert_eq!(string_expression("abc"), "\"abc\"");
        assert_eq!(string_expression(""), "\"\"");
        assert_eq!(string_expression("say \"hi\""), "\"say \"\"hi\"\"\"");
        assert_eq!(string_expression("a\nb"), "\"a\" & Character'Val (10) & \"b\"");
        assert_eq!(string_expression("\n"), "(1 => Character'Val (10))");
        assert_eq!(string_expression("é"), "Character'Val (195) & Character'Val (169)");
        assert_eq!(float_literal(1.0).unwrap(), "1.0");
        assert_eq!(float_literal(-0.25).unwrap(), "-0.25");
        assert_eq!(float_literal(1e300).unwrap(), "1.0E300");
        assert_eq!(float_literal(1.5e-7).unwrap(), "1.5E-7");
        assert!(float_literal(f64::NAN).is_none() && float_literal(f64::INFINITY).is_none());
        assert!(
            valid_identifier("a_b1") && !valid_identifier("a__b") && !valid_identifier("a_") && !valid_identifier("1a")
        );
        assert_eq!(capitalized("sensor_msgs"), "Sensor_Msgs");
    }

    #[test]
    fn instances_of_types_generated_one_by_one() {
        let dir = std::env::temp_dir().join(format!("crom-idl-ada-inst-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let paths = instances_to_dir(&["b/srv/Do_Request", "b/srv/Do_Response", "b/msg/Range"], &dir).unwrap();
        assert_eq!(paths, [dir.join("b-do_service.ads"), dir.join("b-range_msg-topics.ads")]);
        assert!(std::fs::read_to_string(&paths[0]).unwrap().contains("package B.Do_Service is new Crom.Services"));
        assert!(instances_to_dir(&["b/srv/Do_Request"], &dir).unwrap().is_empty(), "one part: no service");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn writing_to_a_directory_touches_only_what_changed() {
        let dir = std::env::temp_dir().join(format!("crom-idl-ada-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let paths = generate_to_dir(&mut registry(), &["a_b/msg/Time"], &dir).unwrap();
        assert_eq!(
            paths,
            [dir.join("a_b-time-topics.ads"), dir.join("a_b-time.adb"), dir.join("a_b-time.ads"), dir.join("a_b.ads")]
        );
        let stamp = |p: &Path| std::fs::metadata(p).unwrap().modified().unwrap();
        let before = stamp(&paths[1]);
        std::thread::sleep(std::time::Duration::from_millis(20));
        generate_to_dir(&mut registry(), &["a_b/msg/Time"], &dir).unwrap();
        assert_eq!(stamp(&paths[1]), before, "an unchanged file must not be rewritten");
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
