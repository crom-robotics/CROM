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

//! Parser of `.msg`, `.srv` and `.action` files.

use crate::spec::{is_valid_constant_name, is_valid_field_name, is_valid_interface_name, is_valid_package_name};
use crate::{Arity, BaseType, ConstValue, Constant, Error, Field, FieldType, MessageSpec, Primitive};

const SERVICE_EVENT_INFO: &str = "service_msgs/msg/ServiceEventInfo";
const UUID: &str = "unique_identifier_msgs/msg/UUID";
const TIME: &str = "builtin_interfaces/msg/Time";

/// The four structures a `.srv` file defines.
#[derive(Debug, Clone, PartialEq)]
pub struct ServiceSpec {
    /// `pkg/srv/Name`: request, response and event as nested fields.
    pub service: MessageSpec,
    /// `pkg/srv/Name_Request`
    pub request: MessageSpec,
    /// `pkg/srv/Name_Response`
    pub response: MessageSpec,
    /// `pkg/srv/Name_Event`
    pub event: MessageSpec,
}

impl ServiceSpec {
    /// All structures, the service itself first.
    pub fn into_specs(self) -> Vec<MessageSpec> {
        vec![self.service, self.request, self.response, self.event]
    }
}

/// Everything an `.action` file defines.
#[derive(Debug, Clone, PartialEq)]
pub struct ActionSpec {
    /// `pkg/action/Name`
    pub action: MessageSpec,
    /// `pkg/action/Name_Goal`
    pub goal: MessageSpec,
    /// `pkg/action/Name_Result`
    pub result: MessageSpec,
    /// `pkg/action/Name_Feedback`
    pub feedback: MessageSpec,
    /// `pkg/action/Name_SendGoal` service.
    pub send_goal: ServiceSpec,
    /// `pkg/action/Name_GetResult` service.
    pub get_result: ServiceSpec,
    /// `pkg/action/Name_FeedbackMessage`
    pub feedback_message: MessageSpec,
}

impl ActionSpec {
    /// All structures, the action itself first.
    pub fn into_specs(self) -> Vec<MessageSpec> {
        let mut v = vec![self.action, self.goal, self.result, self.feedback];
        v.extend(self.send_goal.into_specs());
        v.extend(self.get_result.into_specs());
        v.push(self.feedback_message);
        v
    }
}

/// Parses the text of `pkg/msg/Name`.
pub fn parse_msg(package: &str, name: &str, text: &str) -> Result<MessageSpec, Error> {
    let full = full_name(package, "msg", name)?;
    parse_body(package, &full, text, 1)
}

/// Parses the text of `pkg/srv/Name`.
pub fn parse_srv(package: &str, name: &str, text: &str) -> Result<ServiceSpec, Error> {
    let full = full_name(package, "srv", name)?;
    let parts = split_sections(&full, text, 2)?;
    let request = parse_body(package, &format!("{full}_Request"), parts[0].1, parts[0].0)?;
    let response = parse_body(package, &format!("{full}_Response"), parts[1].1, parts[1].0)?;
    Ok(make_service(&full, request, response))
}

/// Parses the text of `pkg/action/Name`.
pub fn parse_action(package: &str, name: &str, text: &str) -> Result<ActionSpec, Error> {
    let full = full_name(package, "action", name)?;
    let parts = split_sections(&full, text, 3)?;
    let goal = parse_body(package, &format!("{full}_Goal"), parts[0].1, parts[0].0)?;
    let result = parse_body(package, &format!("{full}_Result"), parts[1].1, parts[1].0)?;
    let feedback = parse_body(package, &format!("{full}_Feedback"), parts[2].1, parts[2].0)?;

    let field = |name: &str, ty: FieldType| Field { name: name.to_string(), ty, default: None };
    let msg = |name: String, fields: Vec<Field>| MessageSpec { name, fields, constants: vec![] };

    let send_goal = make_service(
        &format!("{full}_SendGoal"),
        msg(
            format!("{full}_SendGoal_Request"),
            vec![field("goal_id", FieldType::nested(UUID)), field("goal", FieldType::nested(&goal.name))],
        ),
        msg(
            format!("{full}_SendGoal_Response"),
            vec![field("accepted", FieldType::primitive(Primitive::Bool)), field("stamp", FieldType::nested(TIME))],
        ),
    );
    let get_result = make_service(
        &format!("{full}_GetResult"),
        msg(format!("{full}_GetResult_Request"), vec![field("goal_id", FieldType::nested(UUID))]),
        msg(
            format!("{full}_GetResult_Response"),
            vec![
                field("status", FieldType::primitive(Primitive::Int8)),
                field("result", FieldType::nested(&result.name)),
            ],
        ),
    );
    let feedback_message = msg(
        format!("{full}_FeedbackMessage"),
        vec![field("goal_id", FieldType::nested(UUID)), field("feedback", FieldType::nested(&feedback.name))],
    );
    let action = msg(
        full.clone(),
        vec![
            field("goal", FieldType::nested(&goal.name)),
            field("result", FieldType::nested(&result.name)),
            field("feedback", FieldType::nested(&feedback.name)),
            field("send_goal_service", FieldType::nested(&send_goal.service.name)),
            field("get_result_service", FieldType::nested(&get_result.service.name)),
            field("feedback_message", FieldType::nested(&feedback_message.name)),
        ],
    );
    Ok(ActionSpec { action, goal, result, feedback, send_goal, get_result, feedback_message })
}

fn full_name(package: &str, kind: &str, name: &str) -> Result<String, Error> {
    let full = format!("{package}/{kind}/{name}");
    if !is_valid_package_name(package) || !is_valid_interface_name(name) {
        return Err(Error::InvalidTypeName(full));
    }
    Ok(full)
}

// Service wrapper and event structures, as rosidl generates them.
fn make_service(full: &str, request: MessageSpec, response: MessageSpec) -> ServiceSpec {
    let field = |name: &str, ty: FieldType| Field { name: name.to_string(), ty, default: None };
    let one = |n: &str| FieldType { base: BaseType::Nested(n.to_string()), arity: Arity::BoundedSequence(1) };
    let event = MessageSpec {
        name: format!("{full}_Event"),
        fields: vec![
            field("info", FieldType::nested(SERVICE_EVENT_INFO)),
            field("request", one(&request.name)),
            field("response", one(&response.name)),
        ],
        constants: vec![],
    };
    let service = MessageSpec {
        name: full.to_string(),
        fields: vec![
            field("request_message", FieldType::nested(&request.name)),
            field("response_message", FieldType::nested(&response.name)),
            field("event_message", FieldType::nested(&event.name)),
        ],
        constants: vec![],
    };
    ServiceSpec { service, request, response, event }
}

// Splits on `---` lines. Returns (first line number, text) per section.
fn split_sections<'a>(full: &str, text: &'a str, expected: usize) -> Result<Vec<(usize, &'a str)>, Error> {
    let mut parts = Vec::new();
    let mut start = 0usize;
    let mut start_line = 1usize;
    let mut offset = 0usize;
    for (i, line) in text.split_inclusive('\n').enumerate() {
        if line.trim() == "---" {
            parts.push((start_line, &text[start..offset]));
            start = offset + line.len();
            start_line = i + 2;
        }
        offset += line.len();
    }
    parts.push((start_line, &text[start..]));
    if parts.len() != expected {
        return Err(Error::Parse {
            interface: full.to_string(),
            line: 1,
            message: format!("expected {} sections separated by '---', found {}", expected, parts.len()),
        });
    }
    Ok(parts)
}

fn parse_body(package: &str, full: &str, text: &str, first_line: usize) -> Result<MessageSpec, Error> {
    let mut spec = MessageSpec { name: full.to_string(), fields: vec![], constants: vec![] };
    for (i, raw) in text.lines().enumerate() {
        let line_no = first_line + i;
        let err = |message: String| Error::Parse { interface: full.to_string(), line: line_no, message };

        let raw = raw.trim_start_matches('\u{feff}');
        let (type_str, rest) = match split_first_token(raw.trim()) {
            Some(x) => x,
            None => continue,
        };
        if type_str.starts_with('#') {
            continue;
        }
        // A string constant keeps the rest of the line verbatim, '#' included.
        let rest = if is_string_constant(type_str, rest) { rest } else { strip_comment(rest).trim() };
        if rest.is_empty() {
            return Err(err(format!("missing name after type '{type_str}'")));
        }

        let eq = rest.find('=');
        let is_constant = matches!(eq, Some(p) if !rest[..p].trim().contains(char::is_whitespace));
        if is_constant {
            let p = eq.unwrap_or(0);
            let name = rest[..p].trim();
            let value = rest[p + 1..].trim();
            if !is_valid_constant_name(name) {
                return Err(err(format!("invalid constant name '{name}'")));
            }
            if spec.constants.iter().any(|c| c.name == name) {
                return Err(err(format!("duplicate constant '{name}'")));
            }
            let ty = parse_type(package, type_str).map_err(&err)?;
            if ty.arity != Arity::Single || matches!(ty.base, BaseType::Nested(_)) {
                return Err(err(format!("constant '{name}' must be a primitive or a string")));
            }
            let value = parse_const_value(&ty.base, value).map_err(&err)?;
            spec.constants.push(Constant { name: name.to_string(), ty: ty.base, value });
        } else {
            let (name, default) = match split_first_token(rest) {
                Some((n, d)) => (n, d.trim()),
                None => (rest, ""),
            };
            if !is_valid_field_name(name) {
                return Err(err(format!("invalid field name '{name}'")));
            }
            if spec.fields.iter().any(|f| f.name == name) {
                return Err(err(format!("duplicate field '{name}'")));
            }
            let ty = parse_type(package, type_str).map_err(&err)?;
            if !default.is_empty() && matches!(ty.base, BaseType::Nested(_)) {
                return Err(err(format!("field '{name}' of nested type cannot have a default")));
            }
            let default = if default.is_empty() { None } else { Some(default.to_string()) };
            spec.fields.push(Field { name: name.to_string(), ty, default });
        }
    }
    Ok(spec)
}

// (first whitespace-delimited token, remainder trimmed at the start). None if blank.
fn split_first_token(s: &str) -> Option<(&str, &str)> {
    let s = s.trim_start();
    if s.is_empty() {
        return None;
    }
    match s.find(char::is_whitespace) {
        Some(p) => Some((&s[..p], s[p..].trim_start())),
        None => Some((s, "")),
    }
}

fn is_string_constant(type_str: &str, rest: &str) -> bool {
    let base = type_str.split("<=").next().unwrap_or(type_str);
    (base == "string" || base == "wstring")
        && matches!(rest.find('='), Some(p) if !rest[..p].trim().contains(char::is_whitespace))
}

// Cuts at the first '#' that is not inside a quoted string.
fn strip_comment(s: &str) -> &str {
    let mut quote: Option<char> = None;
    let mut escaped = false;
    for (i, c) in s.char_indices() {
        if escaped {
            escaped = false;
            continue;
        }
        match (quote, c) {
            (Some(_), '\\') => escaped = true,
            (Some(q), c) if c == q => quote = None,
            (None, '"') | (None, '\'') => quote = Some(c),
            (None, '#') => return &s[..i],
            _ => {}
        }
    }
    s
}

fn parse_bound(s: &str, what: &str) -> Result<u64, String> {
    if s.is_empty() || !s.bytes().all(|b| b.is_ascii_digit()) {
        return Err(format!("invalid {what} '{s}'"));
    }
    match s.parse::<u64>() {
        Ok(0) => Err(format!("{what} must be greater than zero")),
        Ok(n) => Ok(n),
        Err(_) => Err(format!("{what} '{s}' is out of range")),
    }
}

pub(crate) fn parse_type(package: &str, s: &str) -> Result<FieldType, String> {
    let (base_str, arity) = match s.find('[') {
        None => (s, Arity::Single),
        Some(p) => {
            let inner = s[p + 1..].strip_suffix(']').ok_or_else(|| format!("malformed array in type '{s}'"))?;
            if inner.contains('[') || inner.contains(']') {
                return Err(format!("malformed array in type '{s}'"));
            }
            let arity = if inner.is_empty() {
                Arity::UnboundedSequence
            } else if let Some(b) = inner.strip_prefix("<=") {
                Arity::BoundedSequence(parse_bound(b, "sequence bound")?)
            } else {
                Arity::Array(parse_bound(inner, "array size")?)
            };
            (&s[..p], arity)
        }
    };
    if base_str.contains(']') {
        return Err(format!("malformed array in type '{s}'"));
    }

    let base = if let Some(p) = Primitive::from_keyword(base_str) {
        BaseType::Primitive(p)
    } else if base_str == "string" {
        BaseType::String { bound: None }
    } else if base_str == "wstring" {
        BaseType::WString { bound: None }
    } else if let Some(b) = base_str.strip_prefix("string<=") {
        BaseType::String { bound: Some(parse_bound(b, "string bound")?) }
    } else if let Some(b) = base_str.strip_prefix("wstring<=") {
        BaseType::WString { bound: Some(parse_bound(b, "string bound")?) }
    } else {
        let parts: Vec<&str> = base_str.split('/').collect();
        let (pkg, name) = match parts.as_slice() {
            [name] => (package, *name),
            [pkg, name] => (*pkg, *name),
            [pkg, "msg", name] => (*pkg, *name),
            _ => return Err(format!("invalid type '{base_str}'")),
        };
        if !is_valid_package_name(pkg) || !is_valid_interface_name(name) {
            return Err(format!("invalid type '{base_str}'"));
        }
        BaseType::Nested(format!("{pkg}/msg/{name}"))
    };
    Ok(FieldType { base, arity })
}

fn parse_const_value(ty: &BaseType, value: &str) -> Result<ConstValue, String> {
    let bad = || format!("invalid value '{value}'");
    match ty {
        BaseType::String { bound } | BaseType::WString { bound } => {
            let v = unquote(value);
            match bound {
                Some(b) if v.chars().count() as u64 > *b => Err(format!("string value longer than bound {b}")),
                _ => Ok(ConstValue::Str(v.to_string())),
            }
        }
        BaseType::Nested(_) => Err(bad()),
        BaseType::Primitive(p) => {
            if value.is_empty() {
                return Err("missing value".to_string());
            }
            match p {
                Primitive::Bool => match value {
                    "true" | "True" | "1" => Ok(ConstValue::Bool(true)),
                    "false" | "False" | "0" => Ok(ConstValue::Bool(false)),
                    _ => Err(bad()),
                },
                Primitive::Float32 | Primitive::Float64 => {
                    let v: f64 = value.parse().map_err(|_| bad())?;
                    if *p == Primitive::Float32 && v.is_finite() && v.abs() > f32::MAX as f64 {
                        return Err(format!("value '{value}' out of range for float32"));
                    }
                    Ok(ConstValue::Float(v))
                }
                Primitive::Int8 | Primitive::Int16 | Primitive::Int32 | Primitive::Int64 => {
                    let v = parse_int(value).ok_or_else(bad)?;
                    let bits = p.size() as u32 * 8;
                    let (min, max) = (-(1i128 << (bits - 1)), (1i128 << (bits - 1)) - 1);
                    if v < min || v > max {
                        return Err(format!("value '{value}' out of range for {}", p.keyword()));
                    }
                    Ok(ConstValue::Int(v as i64))
                }
                _ => {
                    let v = parse_int(value).ok_or_else(bad)?;
                    let max = (1i128 << (p.size() as u32 * 8)) - 1;
                    if v < 0 || v > max {
                        return Err(format!("value '{value}' out of range for {}", p.keyword()));
                    }
                    Ok(ConstValue::Uint(v as u64))
                }
            }
        }
    }
}

// Decimal, 0x, 0o and 0b integers with optional sign.
fn parse_int(s: &str) -> Option<i128> {
    let (neg, digits) = match s.strip_prefix('-') {
        Some(d) => (true, d),
        None => (false, s.strip_prefix('+').unwrap_or(s)),
    };
    let (radix, digits) = if let Some(d) = digits.strip_prefix("0x").or_else(|| digits.strip_prefix("0X")) {
        (16, d)
    } else if let Some(d) = digits.strip_prefix("0o").or_else(|| digits.strip_prefix("0O")) {
        (8, d)
    } else if let Some(d) = digits.strip_prefix("0b").or_else(|| digits.strip_prefix("0B")) {
        (2, d)
    } else {
        (10, digits)
    };
    if digits.is_empty() || digits.starts_with('+') || digits.starts_with('-') {
        return None;
    }
    let v = i128::from_str_radix(digits, radix).ok()?;
    Some(if neg { -v } else { v })
}

// Removes one pair of matching surrounding quotes, if present.
fn unquote(s: &str) -> &str {
    for q in ['"', '\''] {
        if s.len() >= 2 && s.starts_with(q) && s.ends_with(q) {
            return &s[1..s.len() - 1];
        }
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    fn msg(text: &str) -> Result<MessageSpec, Error> {
        parse_msg("pkg", "Foo", text)
    }

    fn err_at(text: &str) -> (usize, String) {
        match msg(text) {
            Err(Error::Parse { interface, line, message }) => {
                assert_eq!(interface, "pkg/msg/Foo");
                (line, message)
            }
            other => panic!("expected parse error for {text:?}, got {other:?}"),
        }
    }

    fn ty(s: &str) -> FieldType {
        parse_type("pkg", s).unwrap_or_else(|e| panic!("{s}: {e}"))
    }

    #[test]
    fn empty_inputs_give_empty_message() {
        for text in ["", "\n", "   \n\t\n", "# only a comment", "#a\n  # b\n\n", "\r\n\r\n"] {
            let m = msg(text).unwrap();
            assert_eq!(m.name, "pkg/msg/Foo");
            assert!(m.fields.is_empty() && m.constants.is_empty(), "{text:?}");
        }
    }

    #[test]
    fn fields_and_whitespace() {
        let m = msg("int32 a\n\tfloat64   b  \nstring c# comment\r\nbool d   # x\n").unwrap();
        let names: Vec<&str> = m.fields.iter().map(|f| f.name.as_str()).collect();
        assert_eq!(names, ["a", "b", "c", "d"]);
        assert_eq!(m.fields[1].ty, FieldType::primitive(Primitive::Float64));
        assert_eq!(m.fields[2].ty.base, BaseType::String { bound: None });
        assert!(m.fields.iter().all(|f| f.default.is_none()));
    }

    #[test]
    fn no_trailing_newline_and_bom() {
        let m = msg("\u{feff}int32 a\nint32 b").unwrap();
        assert_eq!(m.fields.len(), 2);
    }

    #[test]
    fn every_primitive_parses() {
        for p in Primitive::ALL {
            assert_eq!(ty(p.keyword()), FieldType::primitive(p));
        }
    }

    #[test]
    fn arrays_and_sequences() {
        assert_eq!(ty("int8[]").arity, Arity::UnboundedSequence);
        assert_eq!(ty("int8[1]").arity, Arity::Array(1));
        assert_eq!(ty("int8[36]").arity, Arity::Array(36));
        assert_eq!(ty("int8[<=1]").arity, Arity::BoundedSequence(1));
        assert_eq!(ty("int8[18446744073709551615]").arity, Arity::Array(u64::MAX));
        let t = ty("string<=5[<=10]");
        assert_eq!((t.type_id(), t.capacity(), t.string_capacity()), (21 + 96, 10, 5));
        let t = ty("wstring<=2[3]");
        assert_eq!((t.type_id(), t.capacity(), t.string_capacity()), (22 + 48, 3, 2));
        assert_eq!(ty("string[]").type_id(), 17 + 144);
    }

    #[test]
    fn malformed_types_are_rejected() {
        for bad in [
            "int8[",
            "int8]",
            "int8[]]",
            "int8[[]",
            "int8[][]",
            "int8[a]",
            "int8[-1]",
            "int8[0]",
            "int8[<=0]",
            "int8[<=]",
            "int8[<= 3]",
            "int8[<3]",
            "int8[1.5]",
            "int8[18446744073709551616]",
            "int8[+1]",
            "string<=",
            "string<=0",
            "string<=x",
            "string<=-1",
            "string<5",
            "wstring<=",
            "int8x/",
            "pkg/",
            "/Foo",
            "a/b/c/d",
            "a/srv/Foo",
            "pkg/foo",
            "Pkg/Foo",
            "foo",
            "pkg//Foo",
            "int8[3]x",
            "",
        ] {
            assert!(parse_type("pkg", bad).is_err(), "{bad:?} should be rejected");
        }
    }

    #[test]
    fn nested_type_resolution() {
        assert_eq!(ty("Bar").base, BaseType::Nested("pkg/msg/Bar".into()));
        assert_eq!(ty("other_pkg/Bar").base, BaseType::Nested("other_pkg/msg/Bar".into()));
        assert_eq!(ty("other_pkg/msg/Bar").base, BaseType::Nested("other_pkg/msg/Bar".into()));
        let t = ty("geometry_msgs/Point[<=3]");
        assert_eq!((t.type_id(), t.capacity(), t.nested_type_name()), (97, 3, "geometry_msgs/msg/Point"));
        // Not special in ROS 2: resolves in the current package.
        assert_eq!(ty("Header").base, BaseType::Nested("pkg/msg/Header".into()));
    }

    #[test]
    fn defaults_are_kept_verbatim() {
        let m =
            msg("float64 w 1.0\nint32[] v [1, 2, 3]  # c\nstring s \"a # b\"\nstring t 'x=y'\nbool b true").unwrap();
        let d: Vec<Option<&str>> = m.fields.iter().map(|f| f.default.as_deref()).collect();
        assert_eq!(d, [Some("1.0"), Some("[1, 2, 3]"), Some("\"a # b\""), Some("'x=y'"), Some("true")]);
        assert!(m.constants.is_empty());
    }

    #[test]
    fn default_on_nested_field_is_rejected() {
        assert_eq!(err_at("int8 a\nBar b 3").0, 2);
    }

    #[test]
    fn constants() {
        let m = msg(concat!(
            "int8 A=-128\nint8 B = 127\nuint8 C=255\nint64 D=-9223372036854775808\n",
            "uint64 E=18446744073709551615\nbool F=true\nbool G=0\nfloat32 H=1.5\nfloat64 I=-1e-3\n",
            "string J=hello world # not a comment\nstring K=\"quoted\"\nbyte L=0x1f\nchar M=65\n",
            "string<=3 N=abc\nint32 O=+7\nuint8 P=0b101\nstring Q=\nint16 R=0o17\n",
        ))
        .unwrap();
        let v = |n: &str| m.constants.iter().find(|c| c.name == n).unwrap().value.clone();
        assert_eq!(v("A"), ConstValue::Int(-128));
        assert_eq!(v("B"), ConstValue::Int(127));
        assert_eq!(v("C"), ConstValue::Uint(255));
        assert_eq!(v("D"), ConstValue::Int(i64::MIN));
        assert_eq!(v("E"), ConstValue::Uint(u64::MAX));
        assert_eq!(v("F"), ConstValue::Bool(true));
        assert_eq!(v("G"), ConstValue::Bool(false));
        assert_eq!(v("H"), ConstValue::Float(1.5));
        assert_eq!(v("I"), ConstValue::Float(-1e-3));
        assert_eq!(v("J"), ConstValue::Str("hello world # not a comment".into()));
        assert_eq!(v("K"), ConstValue::Str("quoted".into()));
        assert_eq!(v("L"), ConstValue::Uint(31));
        assert_eq!(v("M"), ConstValue::Uint(65));
        assert_eq!(v("N"), ConstValue::Str("abc".into()));
        assert_eq!(v("O"), ConstValue::Int(7));
        assert_eq!(v("P"), ConstValue::Uint(5));
        assert_eq!(v("Q"), ConstValue::Str(String::new()));
        assert_eq!(v("R"), ConstValue::Int(15));
        assert!(m.fields.is_empty());
    }

    #[test]
    fn constant_range_and_syntax_errors() {
        for bad in [
            "int8 A=128",
            "int8 A=-129",
            "uint8 A=256",
            "uint8 A=-1",
            "int16 A=32768",
            "uint16 A=65536",
            "int32 A=2147483648",
            "uint32 A=4294967296",
            "int64 A=9223372036854775808",
            "uint64 A=18446744073709551616",
            "int8 A=",
            "int8 A=x",
            "int8 A=1.0",
            "int8 A=--1",
            "int8 A=0x",
            "bool A=yes",
            "bool A=2",
            "float32 A=abc",
            "float32 A=1e39",
            "float64 A=",
            "string<=2 A=abc",
            "int8[] A=1",
            "int8[2] A=1",
            "Bar A=1",
            "pkg/Bar A=1",
            "byte A=256",
            "char A=-1",
        ] {
            let (line, _) = err_at(bad);
            assert_eq!(line, 1, "{bad}");
        }
    }

    #[test]
    fn name_errors_report_the_line() {
        assert_eq!(err_at("int8 ok\nint8 Bad").0, 2);
        assert_eq!(err_at("\n\nint8 a__b").0, 3);
        assert_eq!(err_at("int8 a_").0, 1);
        assert_eq!(err_at("int8 1a").0, 1);
        assert_eq!(err_at("int8 lower=3").0, 1);
        assert_eq!(err_at("int8 A_=3").0, 1);
        assert_eq!(err_at("int8").0, 1);
        assert_eq!(err_at("int8   # just a comment").0, 1);
        assert_eq!(err_at("int8 a\nint8 a").0, 2);
        assert_eq!(err_at("int8 A=1\nint8 A=2").0, 2);
        assert_eq!(err_at("int8 a\nnot_a_type b").0, 2);
        assert_eq!(err_at("int8 a\n=3").0, 2);
    }

    #[test]
    fn field_and_constant_may_share_nothing_but_coexist() {
        let m = msg("uint8 MODE_A=0\nuint8 MODE_B=1\nuint8 mode\n").unwrap();
        assert_eq!((m.constants.len(), m.fields.len()), (2, 1));
    }

    #[test]
    fn interface_names_are_validated() {
        assert!(matches!(parse_msg("Pkg", "Foo", ""), Err(Error::InvalidTypeName(_))));
        assert!(matches!(parse_msg("pkg", "foo", ""), Err(Error::InvalidTypeName(_))));
        assert!(matches!(parse_msg("pkg", "Foo_Bar", ""), Err(Error::InvalidTypeName(_))));
        assert!(matches!(parse_srv("pkg", "", "---"), Err(Error::InvalidTypeName(_))));
        assert!(matches!(parse_action("", "Foo", "---\n---"), Err(Error::InvalidTypeName(_))));
    }

    #[test]
    fn comment_stripping() {
        assert_eq!(strip_comment("a # b"), "a ");
        assert_eq!(strip_comment("\"a # b\" # c"), "\"a # b\" ");
        assert_eq!(strip_comment("'a # b'"), "'a # b'");
        assert_eq!(strip_comment("\"a \\\" # b\" # c"), "\"a \\\" # b\" ");
        assert_eq!(strip_comment("\"it's\" # c"), "\"it's\" ");
        assert_eq!(strip_comment("#"), "");
        assert_eq!(strip_comment(""), "");
        assert_eq!(strip_comment("\"unterminated # x"), "\"unterminated # x");
    }

    #[test]
    fn service_structure() {
        let s = parse_srv("pkg", "SetBool", "bool data # in\n---\nbool success\nstring message\n").unwrap();
        assert_eq!(s.request.name, "pkg/srv/SetBool_Request");
        assert_eq!(s.request.fields.len(), 1);
        assert_eq!(s.response.fields.len(), 2);
        let ev: Vec<(&str, u8, u64, &str)> = s
            .event
            .fields
            .iter()
            .map(|f| (f.name.as_str(), f.ty.type_id(), f.ty.capacity(), f.ty.nested_type_name()))
            .collect();
        assert_eq!(
            ev,
            [
                ("info", 1, 0, "service_msgs/msg/ServiceEventInfo"),
                ("request", 97, 1, "pkg/srv/SetBool_Request"),
                ("response", 97, 1, "pkg/srv/SetBool_Response"),
            ]
        );
        let sv: Vec<(&str, &str)> =
            s.service.fields.iter().map(|f| (f.name.as_str(), f.ty.nested_type_name())).collect();
        assert_eq!(
            sv,
            [
                ("request_message", "pkg/srv/SetBool_Request"),
                ("response_message", "pkg/srv/SetBool_Response"),
                ("event_message", "pkg/srv/SetBool_Event"),
            ]
        );
        assert_eq!(s.into_specs().len(), 4);
    }

    #[test]
    fn service_sections() {
        // Empty request and response are valid.
        let s = parse_srv("pkg", "Empty", "---").unwrap();
        assert!(s.request.fields.is_empty() && s.response.fields.is_empty());
        let s = parse_srv("pkg", "Empty", "---\n").unwrap();
        assert!(s.request.fields.is_empty() && s.response.fields.is_empty());
        let s = parse_srv("pkg", "Trig", "  ---  \r\nbool ok").unwrap();
        assert_eq!(s.response.fields.len(), 1);
        // Wrong number of separators.
        assert!(matches!(parse_srv("pkg", "Bad", "bool a"), Err(Error::Parse { .. })));
        assert!(matches!(parse_srv("pkg", "Bad", "---\n---"), Err(Error::Parse { .. })));
        // '----' is not a separator.
        assert!(parse_srv("pkg", "Bad", "bool a\n----\nbool b").is_err());
    }

    #[test]
    fn service_error_lines_are_file_relative() {
        let e = parse_srv("pkg", "Bad", "bool a\n# c\n---\nbool ok\nbool Bad\n").unwrap_err();
        assert_eq!(
            e,
            Error::Parse {
                interface: "pkg/srv/Bad_Response".into(),
                line: 5,
                message: "invalid field name 'Bad'".into()
            }
        );
        let e = parse_srv("pkg", "Bad", "bool a\nbool A a\n---\n").unwrap_err();
        assert!(matches!(e, Error::Parse { line: 2, .. }), "{e:?}");
    }

    #[test]
    fn same_field_name_in_request_and_response_is_fine() {
        let s = parse_srv("pkg", "Echo", "string data\n---\nstring data").unwrap();
        assert_eq!(s.request.fields[0].name, s.response.fields[0].name);
    }

    #[test]
    fn action_structure() {
        let a = parse_action("pkg", "Fib", "int32 order\n---\nint32[] sequence\n---\nint32[] partial\n").unwrap();
        assert_eq!(a.goal.name, "pkg/action/Fib_Goal");
        assert_eq!(a.result.fields[0].ty.type_id(), 150);
        let names: Vec<&str> = a.action.fields.iter().map(|f| f.ty.nested_type_name()).collect();
        assert_eq!(
            names,
            [
                "pkg/action/Fib_Goal",
                "pkg/action/Fib_Result",
                "pkg/action/Fib_Feedback",
                "pkg/action/Fib_SendGoal",
                "pkg/action/Fib_GetResult",
                "pkg/action/Fib_FeedbackMessage",
            ]
        );
        let req: Vec<(&str, &str)> =
            a.send_goal.request.fields.iter().map(|f| (f.name.as_str(), f.ty.nested_type_name())).collect();
        assert_eq!(req, [("goal_id", "unique_identifier_msgs/msg/UUID"), ("goal", "pkg/action/Fib_Goal")]);
        let resp: Vec<(&str, u8)> =
            a.get_result.response.fields.iter().map(|f| (f.name.as_str(), f.ty.type_id())).collect();
        assert_eq!(resp, [("status", 2), ("result", 1)]);
        assert_eq!(a.send_goal.event.name, "pkg/action/Fib_SendGoal_Event");
        let all = a.into_specs();
        assert_eq!(all.len(), 13);
        let mut unique: Vec<&str> = all.iter().map(|s| s.name.as_str()).collect();
        unique.sort_unstable();
        unique.dedup();
        assert_eq!(unique.len(), 13);
    }

    #[test]
    fn action_sections() {
        assert!(parse_action("pkg", "A", "---\n---").is_ok());
        assert!(parse_action("pkg", "A", "---").is_err());
        assert!(parse_action("pkg", "A", "---\n---\n---").is_err());
        let e = parse_action("pkg", "A", "int8 a\n---\nint8 b\n---\nint8 C\n").unwrap_err();
        assert!(matches!(e, Error::Parse { line: 5, .. }), "{e:?}");
    }
}
