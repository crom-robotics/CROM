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
use crom::picture::Direction;
use crom::system::GraphKind;
use crom::types::Source;
use crom::{Component, ParamValue};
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

// The names of the parameters of a node.
pub(crate) fn list<S: Source>(
    component: &mut Component<S>,
    node: &str,
    timeout: Duration,
) -> Result<Vec<String>, String> {
    crom::manage::list_parameters(component, node, timeout)
}

fn get<S: Source>(
    component: &mut Component<S>,
    node: &str,
    name: &str,
    timeout: Duration,
) -> Result<ParamValue, String> {
    crom::manage::get_parameter(component, node, name, timeout)
}

/// `crom param list`: the parameters of one node, or of every node that has some (with why
/// not, for one that does not answer).
pub struct ParamList {
    /// Each node and its parameters, or why they are not known.
    pub nodes: Vec<(String, Result<Vec<String>, String>)>,
    /// Asked of one node: its names alone.
    pub one: bool,
}

/// `crom param get`: the value of a parameter.
pub struct ParamGet {
    /// Its node.
    pub node: String,
    /// Its name.
    pub name: String,
    /// Its value.
    pub value: ParamValue,
}

impl crate::views::Answer for ParamList {
    fn shape(&self) -> &'static crate::shape::Shape {
        &crate::shape::PARAM_LIST
    }

    fn text(&self) -> String {
        let mut out = String::new();
        for (node, names) in &self.nodes {
            if !self.one {
                let _ = writeln!(out, "{node}:");
            }
            let indent = if self.one { "" } else { "  " };
            match names {
                Ok(names) => names.iter().for_each(|name| {
                    let _ = writeln!(out, "{indent}{name}");
                }),
                Err(e) => {
                    let _ = writeln!(out, "{indent}({e})");
                }
            }
        }
        out
    }

    fn json(&self) -> crate::json::Value {
        use crate::json::Value;
        let nodes = self
            .nodes
            .iter()
            .map(|(node, names)| {
                let (list, error) = match names {
                    Ok(list) => (Value::List(list.iter().cloned().map(Value::Str).collect()), Value::Null),
                    Err(e) => (Value::List(Vec::new()), Value::Str(e.clone())),
                };
                Value::obj(vec![("node", Value::Str(node.clone())), ("parameters", list), ("error", error)])
            })
            .collect();
        Value::answer(vec![("nodes", Value::List(nodes))])
    }
}

impl crate::views::Answer for ParamGet {
    fn shape(&self) -> &'static crate::shape::Shape {
        &crate::shape::PARAM_GET
    }

    fn text(&self) -> String {
        format!("{}\n", self.value.to_text())
    }

    fn json(&self) -> crate::json::Value {
        use crate::json::Value;
        Value::answer(vec![
            ("node", Value::Str(self.node.clone())),
            ("name", Value::Str(self.name.clone())),
            ("type", Value::Str(self.value.type_name().into())),
            ("value", Value::Str(self.value.to_text())),
        ])
    }
}

/// What `crom param list` or `get` says, gathered once; `None` for the other actions.
pub fn answer<S: Source>(
    component: &mut Component<S>,
    view: &View,
    action: &ParamAction,
    timeout: Duration,
) -> Result<Option<Box<dyn crate::views::Answer>>, String> {
    let resolve = |node: &str| crom::names::resolve("/", "crom", node).map_err(|e| e.to_string());
    Ok(Some(match action {
        ParamAction::List { node: Some(node) } => {
            let node = resolve(node)?;
            let names = list(component, &node, timeout)?;
            Box::new(ParamList { nodes: vec![(node, Ok(names))], one: true })
        }
        ParamAction::List { node: None } => {
            let nodes = nodes_with_parameters(view).into_iter().map(|n| {
                let names = list(component, &n, timeout);
                (n, names)
            });
            Box::new(ParamList { nodes: nodes.collect(), one: false })
        }
        ParamAction::Get { node, name } => {
            let node = resolve(node)?;
            let value = get(component, &node, name, timeout)?;
            Box::new(ParamGet { node, name: name.clone(), value })
        }
        _ => return Ok(None),
    }))
}

/// `crom param list|get ... --json` (D-107): what `run` says, for programs.
pub fn run_json<S: Source>(
    component: &mut Component<S>,
    view: &View,
    action: &ParamAction,
    timeout: Duration,
) -> Result<String, String> {
    match (answer(component, view, action, timeout)?, action) {
        (Some(a), _) => Ok(a.said()),
        // Every parameter with its value, as the core says it (D-149).
        (None, ParamAction::Describe { node, names }) if names.is_empty() => {
            crom::system::answer_asking(component, "param describe", Some(node), timeout)
        }
        (None, ParamAction::Describe { .. }) => Err("param describe --json says every parameter: name none".into()),
        _ => Err("--json is for crom param list, get and describe".into()),
    }
}

/// Does what `crom param` was asked to, as `component`, and returns what to print.
pub fn run<S: Source>(
    component: &mut Component<S>,
    view: &View,
    action: &ParamAction,
    timeout: Duration,
) -> Result<String, String> {
    if let Some(a) = answer(component, view, action, timeout)? {
        return Ok(a.text());
    }
    let resolve = |node: &str| crom::names::resolve("/", "crom", node).map_err(|e| e.to_string());
    let mut out = String::new();
    match action {
        ParamAction::List { .. } | ParamAction::Get { .. } => {}
        ParamAction::Set { node, name, value } => {
            let node = resolve(node)?;
            let value = ParamValue::from_text(value);
            let text = value.to_text();
            crom::manage::set_parameters(component, &node, &[(name.as_str(), value)], timeout)?;
            let _ = writeln!(out, "{node}: {name} = {text}");
        }
        ParamAction::Describe { node, names } => {
            let node = resolve(node)?;
            // None named: every one it has.
            let all =
                if names.is_empty() { crom::manage::list_parameters(component, &node, timeout)? } else { Vec::new() };
            let names: Vec<&str> = names.iter().chain(&all).map(String::as_str).collect();
            if names.is_empty() {
                return Ok(format!("{node} has no parameters\n"));
            }
            for d in crom::manage::describe_parameters(component, &node, &names, timeout)? {
                if d.type_code == 0 {
                    let _ = writeln!(out, "{}: not a parameter of {node}", d.name);
                    continue;
                }
                let _ = write!(out, "{}: {}", d.name, crom::param::type_name(d.type_code));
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
