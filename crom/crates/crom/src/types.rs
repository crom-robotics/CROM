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

//! The types of messages (D-125): which are installed, the text of a definition as ROS 2
//! keeps it, and a message as `ros2 topic echo` prints it. What `crom topic echo`, `crom bag`
//! and the completion of names use, for any tool. The registry that reads the definitions
//! has a name here too, for a tool with definitions of its own ([`MemorySource`]).

pub use crom_idl::{Arity, BaseType, InterfaceKind, MemorySource, Registry, ShareDirs, Source, TypeName};

use crom_idl::cdr::Value;
use std::fmt::Write as _;

/// Largest sequence printed in full by [`format_message`].
pub const MAX_ITEMS: usize = 16;

/// Prints a message in the style of `ros2 topic echo`.
pub fn format_message<S: Source>(registry: &mut Registry<S>, ros_type: &str, value: &Value) -> Result<String, String> {
    let mut out = String::new();
    write_struct(registry, ros_type, value, 0, &mut out)?;
    Ok(out)
}

fn write_struct<S: Source>(
    registry: &mut Registry<S>,
    ros_type: &str,
    value: &Value,
    depth: usize,
    out: &mut String,
) -> Result<(), String> {
    let spec = registry.spec(ros_type).map_err(|e| e.to_string())?.clone();
    let Value::Struct(values) = value else { return Err(format!("{ros_type}: not a structure")) };
    let pad = "  ".repeat(depth);
    for (field, v) in spec.fields.iter().zip(values) {
        match (&field.ty.base, &field.ty.arity, v) {
            (BaseType::Nested(nested), Arity::Single, v) => {
                let _ = writeln!(out, "{pad}{}:", field.name);
                write_struct(registry, nested, v, depth + 1, out)?;
            }
            (BaseType::Nested(nested), _, Value::List(items)) => {
                if items.is_empty() {
                    let _ = writeln!(out, "{pad}{}: []", field.name);
                    continue;
                }
                let _ = writeln!(out, "{pad}{}:", field.name);
                for item in items.iter().take(MAX_ITEMS) {
                    // First line of each element starts with "- ".
                    let mut block = String::new();
                    write_struct(registry, nested, item, depth + 1, &mut block)?;
                    let marker = format!("{pad}- ");
                    out.push_str(&block.replacen(&"  ".repeat(depth + 1), &marker, 1));
                }
                if items.len() > MAX_ITEMS {
                    let _ = writeln!(out, "{pad}# ... {} elements in total", items.len());
                }
            }
            (_, _, v) => {
                let _ = writeln!(out, "{pad}{}: {}", field.name, scalar(v));
            }
        }
    }
    Ok(())
}

fn scalar(v: &Value) -> String {
    let list = |items: Vec<String>, total: usize| {
        let more = if total > MAX_ITEMS { format!(", ... ({total} in total)") } else { String::new() };
        format!("[{}{more}]", items.join(", "))
    };
    match v {
        Value::Bool(x) => x.to_string(),
        Value::I8(x) => x.to_string(),
        Value::U8(x) => x.to_string(),
        Value::I16(x) => x.to_string(),
        Value::U16(x) => x.to_string(),
        Value::I32(x) => x.to_string(),
        Value::U32(x) => x.to_string(),
        Value::I64(x) => x.to_string(),
        Value::U64(x) => x.to_string(),
        Value::F32(x) => format!("{x:?}"),
        Value::F64(x) => format!("{x:?}"),
        Value::String(s) => format!("{s:?}"),
        Value::Bytes(b) => list(b.iter().take(MAX_ITEMS).map(u8::to_string).collect(), b.len()),
        Value::List(l) => list(l.iter().take(MAX_ITEMS).map(scalar).collect(), l.len()),
        Value::Struct(_) => "{...}".to_string(),
    }
}

/// Every installed interface by its own name: messages, services and actions, whole.
pub fn installed_interfaces(dirs: &ShareDirs) -> Vec<String> {
    dirs.list().iter().map(ToString::to_string).collect()
}

/// Every message-like type installed: messages, and the parts of services and actions.
pub fn installed_types(dirs: &ShareDirs) -> Vec<String> {
    let mut out = Vec::new();
    for t in dirs.list() {
        match t.kind {
            InterfaceKind::Msg => out.push(t.to_string()),
            InterfaceKind::Srv => {
                out.push(format!("{t}_Request"));
                out.push(format!("{t}_Response"));
            }
            InterfaceKind::Action => {
                for part in ["Goal", "Result", "Feedback"] {
                    out.push(format!("{t}_{part}"));
                }
            }
        }
    }
    out
}

/// The definition of a message type and of the types it contains, as `ros2 bag` keeps
/// it; empty if the type is not installed.
pub fn definition<S: Source>(registry: &mut Registry<S>, ros_type: &str) -> String {
    let text = |registry: &Registry<S>, full: &str| {
        let name = TypeName::parse(full).ok()?;
        registry.source().read(&name.package, InterfaceKind::Msg, &name.name)
    };
    let Some(mut out) = text(registry, ros_type) else { return String::new() };
    let Ok(description) = registry.description(ros_type) else { return out };
    for nested in &description.referenced_type_descriptions {
        let Some(body) = text(registry, &nested.type_name) else { continue };
        if !out.ends_with('\n') {
            out.push('\n');
        }
        let _ = write!(out, "{}\nMSG: {}\n{body}", "=".repeat(80), nested.type_name.replacen("/msg/", "/", 1));
    }
    out
}

/// The definition of an installed message type, as [`definition`] gives it, from the
/// share directories of the environment; an error if it is not installed or has no text
/// of its own (a part of a service or action).
pub fn installed_definition(ros_type: &str) -> Result<String, crate::Error> {
    let mut registry = Registry::new(ShareDirs::from_env());
    registry.spec(ros_type)?;
    let text = definition(&mut registry, ros_type);
    if text.is_empty() {
        return Err(crate::Error::Argument(format!("{ros_type}: no .msg text (a part of a service or action)")));
    }
    Ok(text)
}

/// The largest a message of an installed type can be once encoded; `None` when it has no
/// limit (a string or a sequence without a bound).
pub fn max_size(ros_type: &str) -> Result<Option<usize>, crate::Error> {
    let codec = crom_idl::cdr::Codec::new(&mut Registry::new(ShareDirs::from_env()), ros_type)
        .map_err(|e| crate::Error::Argument(format!("{ros_type}: {e}")))?;
    Ok(codec.max_size())
}

/// The room in bytes of `name`, a shared value or a mailbox of `ros_type` (D-136): `given`
/// when the program gives it, otherwise the largest message of the type. A type without a
/// largest message, or one that is not installed, needs it given: the error says so.
pub fn room(name: &str, ros_type: &str, given: Option<usize>) -> Result<usize, crate::Error> {
    if let Some(given) = given {
        return Ok(given);
    }
    let reason = match max_size(ros_type) {
        Ok(Some(max)) => return Ok(max),
        Ok(None) => "it has no largest message (a string or a sequence without a bound)".to_string(),
        Err(e) => format!("its largest message is not known ({e})"),
    };
    Err(crate::Error::Argument(format!(
        "{name}: give the size of its largest message in bytes: {ros_type} does not say it, as {reason}"
    )))
}

/// What is installed in the environment, as JSON: `interfaces` ([`installed_interfaces`])
/// and `types` ([`installed_types`]), each sorted.
pub fn installed_json() -> String {
    use crate::system::json::Value;
    let dirs = ShareDirs::from_env();
    let list = |mut names: Vec<String>| {
        names.sort();
        names.dedup();
        Value::List(names.into_iter().map(Value::Str).collect())
    };
    Value::answer(vec![("interfaces", list(installed_interfaces(&dirs))), ("types", list(installed_types(&dirs)))])
        .line()
}
