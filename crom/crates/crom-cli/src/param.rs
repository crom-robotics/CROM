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

//! `crom param`: the parameters of the components, read and changed from outside
//! through the parameter services every ROS 2 tool uses.

use crate::monitor::View;
use crom::msg::cdr::{Reader, Writer};
use crom::param::wire;
use crom::{Component, MessageError, ParamValue};
use crom_core::endpoint::Direction;
use crom_core::graph::GraphKind;
use crom_idl::Source;
use std::collections::BTreeSet;
use std::fmt::Write as _;
use std::time::Duration;

/// What `crom param` is asked to do.
#[derive(Debug, Clone, PartialEq)]
pub enum ParamAction {
    /// `param list [<node>]`
    List {
        /// One node, or every node that has parameters.
        node: Option<String>,
    },
    /// `param get <node> <name>`
    Get {
        /// Node.
        node: String,
        /// Parameter.
        name: String,
    },
    /// `param set <node> <name> <value>`
    Set {
        /// Node.
        node: String,
        /// Parameter.
        name: String,
        /// The value, as text.
        value: String,
    },
    /// `param describe <node> <name>...`
    Describe {
        /// Node.
        node: String,
        /// Parameters.
        names: Vec<String>,
    },
}

const LIST: &str = "/list_parameters";

/// The nodes that have parameters: the components of this machine and the nodes
/// outside that serve the parameter services.
pub fn nodes_with_parameters(view: &View) -> Vec<String> {
    let mut nodes = BTreeSet::new();
    for record in view.services.iter().filter(|r| r.direction == Direction::ServiceServer) {
        if let Some(node) = record.topic.strip_suffix(LIST) {
            nodes.insert(node.to_string());
        }
    }
    for entry in view.outside_entries().iter().filter(|e| e.kind == GraphKind::ServiceServer) {
        if let Some(node) = entry.name.strip_suffix(LIST) {
            nodes.insert(node.to_string());
        }
    }
    nodes.into_iter().filter(|node| !node.is_empty()).collect()
}

fn bad_answer(e: MessageError) -> String {
    format!("an answer that cannot be read: {}", e.0)
}

// Asks service `name` of `node` and waits for its answer.
fn call<S: Source>(
    component: &mut Component<S>,
    node: &str,
    name: &str,
    service: &str,
    request: &[u8],
    timeout: Duration,
) -> Result<Vec<u8>, String> {
    crom::manage::parameter_service(component, node, name, service, request, timeout)
}

fn names_request(names: &[String]) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    let mut w = Writer::new(&mut out);
    w.len(names.len()).and_then(|()| names.iter().try_for_each(|name| w.string(name))).map_err(bad_answer)?;
    Ok(out)
}

// The names of the parameters of a node.
pub(crate) fn list<S: Source>(
    component: &mut Component<S>,
    node: &str,
    timeout: Duration,
) -> Result<Vec<String>, String> {
    let mut request = Vec::new();
    {
        // No prefixes, and all the way down.
        let mut w = Writer::new(&mut request);
        w.u32(0);
        w.u64(0);
    }
    let answer = call(component, node, "list_parameters", "ListParameters", &request, timeout)?;
    let mut r = Reader::new(&answer).map_err(bad_answer)?;
    let count = r.count(4).map_err(bad_answer)?;
    (0..count).map(|_| r.string().map_err(bad_answer)).collect()
}

fn type_name(code: u8) -> &'static str {
    match code {
        1 => "bool",
        2 => "integer",
        3 => "double",
        4 => "string",
        5 => "byte_array",
        6 => "bool_array",
        7 => "integer_array",
        8 => "double_array",
        9 => "string_array",
        _ => "not set",
    }
}

// The value of parameter `name` of `node`.
fn get<S: Source>(
    component: &mut Component<S>,
    node: &str,
    name: &str,
    timeout: Duration,
) -> Result<ParamValue, String> {
    let request = names_request(&[name.to_string()])?;
    let answer = call(component, node, "get_parameters", "GetParameters", &request, timeout)?;
    let mut r = Reader::new(&answer).map_err(bad_answer)?;
    let value = match r.count(1).map_err(bad_answer)? {
        0 => None,
        _ => wire::read_value(&mut r).map_err(bad_answer)?,
    };
    value.ok_or_else(|| format!("{node} has no parameter called '{name}'"))
}

/// `crom param list|get ... --json` (D-107): what `run` says, for programs.
pub fn run_json<S: Source>(
    component: &mut Component<S>,
    view: &View,
    action: &ParamAction,
    timeout: Duration,
) -> Result<crate::json::Value, String> {
    use crate::json::Value;
    let resolve = |node: &str| crom_core::names::resolve("/", "crom", node).map_err(|e| e.to_string());
    let names = |list: Vec<String>| Value::List(list.into_iter().map(Value::Str).collect());
    match action {
        ParamAction::List { node: Some(node) } => {
            let node = resolve(node)?;
            let list = list(component, &node, timeout)?;
            Ok(Value::answer(vec![(
                "nodes",
                Value::List(vec![Value::obj(vec![("node", Value::Str(node)), ("parameters", names(list))])]),
            )]))
        }
        ParamAction::List { node: None } => {
            let mut nodes = Vec::new();
            for node in nodes_with_parameters(view) {
                let (list, error) = match list(component, &node, timeout) {
                    Ok(list) => (names(list), Value::Null),
                    Err(e) => (Value::List(Vec::new()), Value::Str(e)),
                };
                nodes.push(Value::obj(vec![("node", Value::Str(node)), ("parameters", list), ("error", error)]));
            }
            Ok(Value::answer(vec![("nodes", Value::List(nodes))]))
        }
        ParamAction::Get { node, name } => {
            let node = resolve(node)?;
            let value = get(component, &node, name, timeout)?;
            let kind = match &value {
                ParamValue::Bool(_) => "bool",
                ParamValue::Integer(_) => "integer",
                ParamValue::Double(_) => "double",
                ParamValue::String(_) => "string",
                ParamValue::Bytes(_) => "byte_array",
                ParamValue::Bools(_) => "bool_array",
                ParamValue::Integers(_) => "integer_array",
                ParamValue::Doubles(_) => "double_array",
                ParamValue::Strings(_) => "string_array",
            };
            Ok(Value::answer(vec![
                ("node", Value::Str(node)),
                ("name", Value::Str(name.clone())),
                ("type", Value::Str(kind.into())),
                ("value", Value::Str(value.to_text())),
            ]))
        }
        _ => Err("--json is for crom param list and get".into()),
    }
}

/// Does what `crom param` was asked to, as `component`, and returns what to print.
pub fn run<S: Source>(
    component: &mut Component<S>,
    view: &View,
    action: &ParamAction,
    timeout: Duration,
) -> Result<String, String> {
    let resolve = |node: &str| crom_core::names::resolve("/", "crom", node).map_err(|e| e.to_string());
    let mut out = String::new();
    match action {
        ParamAction::List { node: Some(node) } => {
            let node = resolve(node)?;
            for name in list(component, &node, timeout)? {
                let _ = writeln!(out, "{name}");
            }
        }
        ParamAction::List { node: None } => {
            for node in nodes_with_parameters(view) {
                let _ = writeln!(out, "{node}:");
                match list(component, &node, timeout) {
                    Ok(names) => names.iter().for_each(|name| {
                        let _ = writeln!(out, "  {name}");
                    }),
                    Err(e) => {
                        let _ = writeln!(out, "  ({e})");
                    }
                }
            }
        }
        ParamAction::Get { node, name } => {
            let value = get(component, &resolve(node)?, name, timeout)?;
            let _ = writeln!(out, "{}", value.to_text());
        }
        ParamAction::Set { node, name, value } => {
            let node = resolve(node)?;
            let value = ParamValue::from_text(value);
            let text = value.to_text();
            crom::manage::set_parameters(component, &node, &[(name.as_str(), value)], timeout)?;
            let _ = writeln!(out, "{node}: {name} = {text}");
        }
        ParamAction::Describe { node, names } => {
            let node = resolve(node)?;
            let answer =
                call(component, &node, "describe_parameters", "DescribeParameters", &names_request(names)?, timeout)?;
            let mut r = Reader::new(&answer).map_err(bad_answer)?;
            for _ in 0..r.count(1).map_err(bad_answer)? {
                let d = wire::read_descriptor(&mut r).map_err(bad_answer)?;
                if d.type_code == 0 {
                    let _ = writeln!(out, "{}: not a parameter of {node}", d.name);
                    continue;
                }
                let _ = write!(out, "{}: {}", d.name, type_name(d.type_code));
                if let Some((min, max)) = d.range {
                    let _ = write!(out, ", {min} to {max}");
                }
                if d.read_only {
                    let _ = write!(out, ", read only");
                }
                let _ = writeln!(out);
                if !d.description.is_empty() {
                    let _ = writeln!(out, "  {}", d.description);
                }
            }
        }
    }
    Ok(out)
}
