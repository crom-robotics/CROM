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

//! A message type described as JSON, for languages that build their message
//! classes at run time (Python) instead of generating code.
//!
//! ```text
//! {"type": "pkg/msg/Name", "hash": "RIHS01_...",
//!  "types": {"pkg/msg/Name": {
//!     "fields": [{"name": "x", "base": "float64", "nested": null, "arity": "single",
//!                 "size": 0, "string_bound": null, "default": null}],
//!     "constants": [{"name": "KIND", "base": "uint8", "value": 1}]}}}
//! ```
//!
//! `base` is a `.msg` keyword (`bool`, `int32`, `string`...) or `"nested"`, with the
//! type in `nested`. `arity` is `single`, `array`, `bounded` or `unbounded`, with the
//! length or the bound in `size`. `types` holds the type and every type it contains.

use crate::{Arity, BaseType, ConstValue, Error, Registry, Source};
use std::fmt::Write as _;

/// A JSON string literal.
pub fn json_string(text: &str) -> String {
    let mut out = String::with_capacity(text.len() + 2);
    out.push('"');
    for c in text.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

fn base_keyword(base: &BaseType) -> (&'static str, Option<&str>, Option<u64>) {
    match base {
        BaseType::Primitive(p) => (p.keyword(), None, None),
        BaseType::String { bound } => ("string", None, *bound),
        BaseType::WString { bound } => ("wstring", None, *bound),
        BaseType::Nested(n) => ("nested", Some(n.as_str()), None),
    }
}

fn optional(value: Option<String>) -> String {
    value.unwrap_or_else(|| "null".to_string())
}

/// The description of `full_name` and of every type it contains.
pub fn describe<S: Source>(registry: &mut Registry<S>, full_name: &str) -> Result<String, Error> {
    let description = registry.description(full_name)?;
    let hash = description.hash();
    let mut names: Vec<String> = vec![description.type_description.type_name.clone()];
    names.extend(description.referenced_type_descriptions.iter().map(|t| t.type_name.clone()));

    let mut out =
        format!("{{\"type\": {}, \"hash\": {}, \"types\": {{", json_string(&names[0]), json_string(&hash.to_string()));
    for (i, name) in names.iter().enumerate() {
        let spec = registry.spec(name)?.clone();
        if i > 0 {
            out.push_str(", ");
        }
        let _ = write!(out, "{}: {{\"fields\": [", json_string(name));
        for (k, f) in spec.fields.iter().enumerate() {
            let (base, nested, string_bound) = base_keyword(&f.ty.base);
            let (arity, size) = match f.ty.arity {
                Arity::Single => ("single", 0),
                Arity::Array(n) => ("array", n),
                Arity::BoundedSequence(n) => ("bounded", n),
                Arity::UnboundedSequence => ("unbounded", 0),
            };
            if k > 0 {
                out.push_str(", ");
            }
            let _ = write!(
                out,
                "{{\"name\": {}, \"base\": \"{base}\", \"nested\": {}, \"arity\": \"{arity}\", \"size\": {size}, \
                 \"string_bound\": {}, \"default\": {}}}",
                json_string(&f.name),
                optional(nested.map(json_string)),
                optional(string_bound.map(|b| b.to_string())),
                optional(f.default.as_deref().map(json_string)),
            );
        }
        out.push_str("], \"constants\": [");
        for (k, c) in spec.constants.iter().enumerate() {
            let (base, _, _) = base_keyword(&c.ty);
            let value = match &c.value {
                ConstValue::Bool(v) => v.to_string(),
                ConstValue::Int(v) => v.to_string(),
                ConstValue::Uint(v) => v.to_string(),
                // JSON has no NaN or infinity: those travel as text.
                ConstValue::Float(v) if v.is_finite() => format!("{v:?}"),
                ConstValue::Float(v) => json_string(&v.to_string()),
                ConstValue::Str(v) => json_string(v),
            };
            if k > 0 {
                out.push_str(", ");
            }
            let _ = write!(out, "{{\"name\": {}, \"base\": \"{base}\", \"value\": {value}}}", json_string(&c.name));
        }
        out.push_str("]}");
    }
    out.push_str("}}");
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::MemorySource;

    fn registry() -> Registry<MemorySource> {
        let mut s = MemorySource::new();
        s.insert("a/msg/Time", "int32 sec\nuint32 nanosec")
            .insert(
                "b/msg/Thing",
                "uint8 KIND=1\nint64 LOW=-5\nfloat32 HALF=0.5\nstring HI=\"hi\"\nbool YES=true\n\
                 a/Time stamp\nfloat64 ratio 1.5\nstring<=5 short_name \"ab\"\nuint8[] data\nfloat64[9] matrix\n\
                 a/Time[<=2] few\nstring[] words",
            )
            .insert("b/msg/Empty", "");
        Registry::new(s)
    }

    #[test]
    fn a_type_with_everything() {
        let text = describe(&mut registry(), "b/msg/Thing").unwrap();
        assert!(text.starts_with("{\"type\": \"b/msg/Thing\", \"hash\": \"RIHS01_"), "{text}");
        for expected in [
            "\"types\": {\"b/msg/Thing\": {\"fields\": [",
            "{\"name\": \"stamp\", \"base\": \"nested\", \"nested\": \"a/msg/Time\", \"arity\": \"single\", \"size\": 0, \"string_bound\": null, \"default\": null}",
            "{\"name\": \"ratio\", \"base\": \"float64\", \"nested\": null, \"arity\": \"single\", \"size\": 0, \"string_bound\": null, \"default\": \"1.5\"}",
            "{\"name\": \"short_name\", \"base\": \"string\", \"nested\": null, \"arity\": \"single\", \"size\": 0, \"string_bound\": 5, \"default\": \"\\\"ab\\\"\"}",
            "{\"name\": \"data\", \"base\": \"uint8\", \"nested\": null, \"arity\": \"unbounded\", \"size\": 0, \"string_bound\": null, \"default\": null}",
            "{\"name\": \"matrix\", \"base\": \"float64\", \"nested\": null, \"arity\": \"array\", \"size\": 9, \"string_bound\": null, \"default\": null}",
            "{\"name\": \"few\", \"base\": \"nested\", \"nested\": \"a/msg/Time\", \"arity\": \"bounded\", \"size\": 2, \"string_bound\": null, \"default\": null}",
            "\"constants\": [{\"name\": \"KIND\", \"base\": \"uint8\", \"value\": 1}, {\"name\": \"LOW\", \"base\": \"int64\", \"value\": -5}, {\"name\": \"HALF\", \"base\": \"float32\", \"value\": 0.5}, {\"name\": \"HI\", \"base\": \"string\", \"value\": \"hi\"}, {\"name\": \"YES\", \"base\": \"bool\", \"value\": true}]}",
            // The contained type comes along.
            ", \"a/msg/Time\": {\"fields\": [{\"name\": \"sec\", \"base\": \"int32\"",
        ] {
            assert!(text.contains(expected), "missing {expected}\nin {text}");
        }
        assert!(text.ends_with("\"constants\": []}}}"), "{text}");
        // Brackets and braces balance: it is one JSON value.
        for (open, close) in [('{', '}'), ('[', ']')] {
            assert_eq!(text.matches(open).count(), text.matches(close).count());
        }
    }

    #[test]
    fn an_empty_type_and_errors() {
        let text = describe(&mut registry(), "b/msg/Empty").unwrap();
        assert!(text.ends_with("\"types\": {\"b/msg/Empty\": {\"fields\": [], \"constants\": []}}}"), "{text}");
        assert!(describe(&mut registry(), "b/msg/Missing").is_err());
        assert!(describe(&mut registry(), "nonsense").is_err());
    }

    #[test]
    fn strings_are_escaped() {
        assert_eq!(json_string("a\"b\\c\n\t\r\u{1}é"), "\"a\\\"b\\\\c\\n\\t\\r\\u0001é\"");
    }
}
