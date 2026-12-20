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

//! `<node>/get_type_description` of the CROM nodes of this machine (Aud-31): the daemon
//! answers for all of them, as each ROS 2 node answers for itself, with the types the node
//! uses. Nothing per component: the daemon is how ROS 2 reaches them anyway.

use crom_idl::cdr::{Codec, Value};
use crom_idl::{IndividualTypeDescription, InterfaceKind, Registry, ShareDirs, Source, TypeDescription, TypeHash};
use std::collections::BTreeMap;
use std::sync::Mutex;

/// The service every ROS 2 node offers, after the name of the node.
pub(crate) const SERVICE: &str = "get_type_description";
/// Its type.
pub(crate) const SERVICE_TYPE: &str = "type_description_interfaces/srv/GetTypeDescription";

/// The types each node of this machine uses, by the full name of the node: type, and hash.
pub(crate) type NodeTypes = BTreeMap<String, BTreeMap<String, TypeHash>>;

/// What answers the descriptions of the types of the nodes of this machine.
pub(crate) struct Describer {
    registry: Mutex<Registry<ShareDirs>>,
    sources: ShareDirs,
    request: Codec,
    response: Codec,
    /// The hash of the type of the service.
    pub(crate) hash: TypeHash,
    nodes: Mutex<NodeTypes>,
}

impl Describer {
    /// `None` where `type_description_interfaces` is not installed: no ROS 2 to answer.
    pub(crate) fn new(sources: ShareDirs) -> Option<Self> {
        let mut registry = Registry::new(sources.clone());
        let request = Codec::new(&mut registry, &format!("{SERVICE_TYPE}_Request")).ok()?;
        let response = Codec::new(&mut registry, &format!("{SERVICE_TYPE}_Response")).ok()?;
        let hash = registry.hash(SERVICE_TYPE).ok()?;
        Some(Describer { registry: Mutex::new(registry), sources, request, response, hash, nodes: Mutex::default() })
    }

    /// The types the nodes use now (when their endpoints change, never per message).
    pub(crate) fn set_nodes(&self, nodes: NodeTypes) {
        *self.nodes.lock().unwrap_or_else(|e| e.into_inner()) = nodes;
    }

    /// The answer to `request`, asked of `node`, in CDR; `None` if the request does not read.
    pub(crate) fn answer(&self, node: &str, request: &[u8]) -> Option<Vec<u8>> {
        let Value::Struct(fields) = self.request.decode(request).ok()? else { return None };
        let (Some(Value::String(type_name)), Some(Value::String(asked)), Some(Value::Bool(sources))) =
            (fields.first(), fields.get(1), fields.get(2))
        else {
            return None;
        };
        let used =
            self.nodes.lock().unwrap_or_else(|e| e.into_inner()).get(node).and_then(|t| t.get(type_name)).copied();
        let value = match used {
            None => failure(&format!("node {node} does not use type {type_name}")),
            Some(hash) if !asked.is_empty() && hash.to_string() != *asked => {
                failure(&format!("type {type_name} of node {node} has hash {hash}, not {asked}"))
            }
            Some(_) => {
                let described = self.registry.lock().unwrap_or_else(|e| e.into_inner()).description(type_name);
                match described {
                    Ok(d) => {
                        let texts = if *sources { self.sources_of(&d) } else { Vec::new() };
                        success(&d, texts)
                    }
                    Err(e) => failure(&format!("type {type_name} cannot be described here: {e}")),
                }
            }
        };
        self.response.encode(&value).ok()
    }

    // The texts the types were written in, where each has a file of its own (a message, or
    // the service itself): `type_sources`, as rcl gives them.
    fn sources_of(&self, d: &TypeDescription) -> Vec<Value> {
        let all = std::iter::once(&d.type_description).chain(&d.referenced_type_descriptions);
        all.filter_map(|t| {
            let mut parts = t.type_name.splitn(3, '/');
            let (package, kind, name) = (parts.next()?, parts.next()?, parts.next()?);
            let kind = match kind {
                "msg" => InterfaceKind::Msg,
                "srv" => InterfaceKind::Srv,
                "action" => InterfaceKind::Action,
                _ => return None,
            };
            let text = self.sources.read(package, kind, name)?;
            Some(Value::Struct(vec![
                Value::String(t.type_name.clone()),
                Value::String(kind.as_str().to_string()),
                Value::String(text),
            ]))
        })
        .collect()
    }
}

fn individual(t: &IndividualTypeDescription) -> Value {
    let fields = t
        .fields
        .iter()
        .map(|f| {
            let ty = Value::Struct(vec![
                Value::U8(f.ty.type_id()),
                Value::U64(f.ty.capacity()),
                Value::U64(f.ty.string_capacity()),
                Value::String(f.ty.nested_type_name().to_string()),
            ]);
            Value::Struct(vec![Value::String(f.name.clone()), ty, Value::String(f.default.clone().unwrap_or_default())])
        })
        .collect();
    Value::Struct(vec![Value::String(t.type_name.clone()), Value::List(fields)])
}

fn success(d: &TypeDescription, sources: Vec<Value>) -> Value {
    let referenced = d.referenced_type_descriptions.iter().map(individual).collect();
    Value::Struct(vec![
        Value::Bool(true),
        Value::String(String::new()),
        Value::Struct(vec![individual(&d.type_description), Value::List(referenced)]),
        Value::List(sources),
        Value::List(Vec::new()),
    ])
}

fn failure(reason: &str) -> Value {
    let empty = Value::Struct(vec![Value::String(String::new()), Value::List(Vec::new())]);
    Value::Struct(vec![
        Value::Bool(false),
        Value::String(reason.to_string()),
        Value::Struct(vec![empty, Value::List(Vec::new())]),
        Value::List(Vec::new()),
        Value::List(Vec::new()),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn describer() -> Option<Describer> {
        let d = Describer::new(ShareDirs::from_env());
        if d.is_none() {
            eprintln!("type_description_interfaces is not installed here: not tried");
        }
        d
    }

    fn ask(d: &Describer, node: &str, type_name: &str, hash: &str, sources: bool) -> Vec<Value> {
        let request =
            Value::Struct(vec![Value::String(type_name.into()), Value::String(hash.into()), Value::Bool(sources)]);
        let bytes = d.answer(node, &d.request.encode(&request).unwrap()).unwrap();
        match d.response.decode(&bytes).unwrap() {
            Value::Struct(fields) => fields,
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn the_types_a_node_uses_are_described_and_no_others() {
        let Some(d) = describer() else { return };
        let hash = d.registry.lock().unwrap().hash("geometry_msgs/msg/Twist").unwrap();
        let mut nodes = NodeTypes::new();
        nodes.entry("/pilot".into()).or_default().insert("geometry_msgs/msg/Twist".into(), hash);
        d.set_nodes(nodes);
        // Asked with its hash, with no hash, and with its sources: described, with the types
        // it references (Vector3), as ROS 2 describes it.
        for asked in [hash.to_string(), String::new()] {
            let fields = ask(&d, "/pilot", "geometry_msgs/msg/Twist", &asked, false);
            assert_eq!(fields[0], Value::Bool(true), "{fields:?}");
            let Value::Struct(description) = &fields[2] else { panic!() };
            let Value::Struct(main) = &description[0] else { panic!() };
            assert_eq!(main[0], Value::String("geometry_msgs/msg/Twist".into()));
            let Value::List(referenced) = &description[1] else { panic!() };
            assert!(format!("{referenced:?}").contains("geometry_msgs/msg/Vector3"), "{referenced:?}");
            assert_eq!(fields[3], Value::List(Vec::new()), "no sources unless asked");
        }
        let fields = ask(&d, "/pilot", "geometry_msgs/msg/Twist", "", true);
        let text = format!("{:?}", fields[3]);
        assert!(
            text.contains("linear") && text.contains("geometry_msgs/msg/Vector3"),
            "the texts of Twist and Vector3: {text}"
        );
        // What the node does not use, another node, and a hash that does not match: refused,
        // saying why.
        for (node, type_name, asked, why) in [
            ("/pilot", "std_msgs/msg/String", String::new(), "does not use type std_msgs/msg/String"),
            ("/other", "geometry_msgs/msg/Twist", String::new(), "node /other does not use"),
            ("/pilot", "geometry_msgs/msg/Twist", format!("RIHS01_{}", "0".repeat(64)), "has hash RIHS01_"),
        ] {
            let fields = ask(&d, node, type_name, &asked, false);
            assert_eq!(fields[0], Value::Bool(false));
            assert!(matches!(&fields[1], Value::String(s) if s.contains(why)), "{:?}", fields[1]);
        }
        // A request that does not read gets no answer.
        assert_eq!(d.answer("/pilot", &[1, 2, 3]), None);
    }
}
