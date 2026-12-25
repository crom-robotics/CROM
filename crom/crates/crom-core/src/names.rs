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

//! ROS name rules: validation and resolution of relative and private names.

use std::fmt;

/// A name that breaks the ROS naming rules.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NameError(pub String);

impl fmt::Display for NameError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "invalid ROS name '{}'", self.0)
    }
}

impl std::error::Error for NameError {}

/// Checks one name token (a node name, or one segment of a topic): `[A-Za-z_][A-Za-z0-9_]*`.
pub fn validate_token(token: &str) -> Result<(), NameError> {
    let b = token.as_bytes();
    let ok = !b.is_empty() && !b[0].is_ascii_digit() && b.iter().all(|c| c.is_ascii_alphanumeric() || *c == b'_');
    if ok {
        Ok(())
    } else {
        Err(NameError(token.to_string()))
    }
}

/// Checks a fully qualified name: `/` or `/tok(/tok)*`.
pub fn validate_fqn(name: &str) -> Result<(), NameError> {
    let bad = || NameError(name.to_string());
    let rest = name.strip_prefix('/').ok_or_else(bad)?;
    if rest.is_empty() {
        return Ok(());
    }
    for token in rest.split('/') {
        validate_token(token).map_err(|_| bad())?;
    }
    Ok(())
}

/// Fully qualified name of a node: `/ns/node`, or `/node` in the root namespace.
pub fn node_fqn(namespace: &str, node: &str) -> Result<String, NameError> {
    validate_fqn(namespace)?;
    validate_token(node)?;
    Ok(if namespace == "/" { format!("/{node}") } else { format!("{namespace}/{node}") })
}

/// Resolves a topic or service name as ROS does:
///
/// - `/a/b` is absolute and stays as it is;
/// - `a/b` is relative to the node's namespace;
/// - `~` and `~/a` are private: relative to the node's own name.
pub fn resolve(namespace: &str, node: &str, name: &str) -> Result<String, NameError> {
    let bad = || NameError(name.to_string());
    let node_fqn = node_fqn(namespace, node)?;
    let resolved = if name.starts_with('/') {
        name.to_string()
    } else if name == "~" {
        node_fqn
    } else if let Some(rest) = name.strip_prefix("~/") {
        format!("{node_fqn}/{rest}")
    } else if name.is_empty() || name.starts_with('~') {
        return Err(bad());
    } else if namespace == "/" {
        format!("/{name}")
    } else {
        format!("{namespace}/{name}")
    };
    validate_fqn(&resolved).map_err(|_| bad())?;
    // The root alone names nothing.
    if resolved == "/" {
        return Err(bad());
    }
    Ok(resolved)
}

/// A full node name split in its namespace and its name: `/a/b/n` is (`/a/b`, `n`), `/n` is
/// (`/`, `n`). `None` if it is not a full node name.
pub fn split_fqn(fqn: &str) -> Option<(&str, &str)> {
    validate_fqn(fqn).ok()?;
    let (namespace, node) = fqn.rsplit_once('/')?;
    (!node.is_empty()).then_some((if namespace.is_empty() { "/" } else { namespace }, node))
}

/// An activity: a component, and the cycle of it when it is not its main one (`/c`,
/// `/c:rt`). Every tool reads and writes them here.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Activity<'a> {
    /// The full name of the component.
    pub component: &'a str,
    /// Its cycle, if not the main one.
    pub cycle: Option<&'a str>,
}

impl<'a> Activity<'a> {
    /// Reads `/c` or `/c:cycle`; the component a full name, the cycle a token.
    pub fn parse(text: &'a str) -> Result<Self, NameError> {
        let bad = || NameError(text.to_string());
        let (component, cycle) = match text.split_once(':') {
            Some((component, cycle)) => {
                validate_token(cycle).map_err(|_| bad())?;
                (component, Some(cycle))
            }
            None => (text, None),
        };
        split_fqn(component).ok_or_else(bad)?;
        Ok(Activity { component, cycle })
    }

    /// The component a name of an activity is of, without checking it: `/c:rt` is `/c`.
    pub fn component_of(text: &str) -> &str {
        text.split_once(':').map_or(text, |(component, _)| component)
    }

    /// How it is written: `/c` or `/c:cycle`.
    pub fn name(component: &str, cycle: Option<&str>) -> String {
        match cycle {
            Some(cycle) => format!("{component}:{cycle}"),
            None => component.to_string(),
        }
    }
}

impl std::fmt::Display for Activity<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&Activity::name(self.component, self.cycle))
    }
}

/// What a topic or service name is, by its name alone: one rule for every tool.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NameKind<'a> {
    /// One a component declares.
    Topic,
    /// One a component declares, hidden as ROS 2 hides it: a part of its name starts with `_`.
    Hidden,
    /// One of the hidden topics a CROM service travels on.
    ServicePart,
    /// One of the parts of an action, with the name of the action.
    ActionPart(&'a str),
    /// What ROS 2 gives every node: `/rosout`, `/parameter_events`.
    Ros,
}

impl NameKind<'_> {
    /// Whether a component declares it: it can be remapped and is checked.
    pub fn declared(self) -> bool {
        matches!(self, NameKind::Topic | NameKind::Hidden)
    }

    /// Whether lists show it without being asked (as `ros2 topic list` does).
    pub fn listed(self) -> bool {
        matches!(self, NameKind::Topic | NameKind::Ros)
    }
}

/// What `name` is (see [`NameKind`]).
pub fn kind_of(name: &str) -> NameKind<'_> {
    if crate::endpoint::is_internal(name) {
        NameKind::ServicePart
    } else if let Some(at) = name.find("/_action/") {
        NameKind::ActionPart(&name[..at])
    } else if matches!(name, "/rosout" | "/parameter_events") {
        NameKind::Ros
    } else if name.split('/').any(|part| part.starts_with('_')) {
        NameKind::Hidden
    } else {
        NameKind::Topic
    }
}

/// Ends of the services every ROS 2 node offers to tools (parameters, type descriptions and,
/// for lifecycle nodes, their states).
pub const NODE_SERVICES: [&str; 12] = [
    "/describe_parameters",
    "/get_parameter_types",
    "/get_parameters",
    "/list_parameters",
    "/set_parameters",
    "/set_parameters_atomically",
    "/get_type_description",
    "/get_state",
    "/get_available_states",
    "/get_available_transitions",
    "/change_state",
    "/get_transition_graph",
];

/// Whether a service is one every node offers to tools (see [`NODE_SERVICES`]).
pub fn is_node_service(service: &str) -> bool {
    NODE_SERVICES.iter().any(|end| service.ends_with(end))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_names_split_in_namespace_and_node() {
        assert_eq!(split_fqn("/n"), Some(("/", "n")));
        assert_eq!(split_fqn("/a/b/n"), Some(("/a/b", "n")));
        for bad in ["", "/", "n", "/a/", "//n", "/1n", "a/n"] {
            assert_eq!(split_fqn(bad), None, "{bad:?}");
        }
    }

    #[test]
    fn activities_are_read_and_written_one_way() {
        assert_eq!(Activity::parse("/c").unwrap(), Activity { component: "/c", cycle: None });
        assert_eq!(Activity::parse("/ns/c:rt").unwrap(), Activity { component: "/ns/c", cycle: Some("rt") });
        for bad in ["", "c", "/", "/c:", ":rt", "/c:r-t", "/c:a:b", "/c::a", "/c/:rt", "c:rt"] {
            assert!(Activity::parse(bad).is_err(), "{bad:?}");
        }
        for text in ["/c", "/ns/c:rt"] {
            assert_eq!(Activity::parse(text).unwrap().to_string(), text);
        }
        assert_eq!(Activity::name("/c", Some("rt")), "/c:rt");
        assert_eq!(Activity::component_of("/c:rt"), "/c");
        assert_eq!(Activity::component_of("/c"), "/c");
    }

    #[test]
    fn what_a_name_is_by_its_name() {
        assert_eq!(kind_of("/scan"), NameKind::Topic);
        assert_eq!(kind_of("/a/b_c"), NameKind::Topic);
        assert_eq!(kind_of("/_debug"), NameKind::Hidden);
        assert_eq!(kind_of("/robot/_state/x"), NameKind::Hidden);
        assert_eq!(kind_of("/add/_crom_request"), NameKind::ServicePart);
        assert_eq!(kind_of("/add/_crom_reply/c1_2"), NameKind::ServicePart);
        assert_eq!(kind_of("/fib/_action/send_goal"), NameKind::ActionPart("/fib"));
        assert_eq!(kind_of("/a/fib/_action/feedback"), NameKind::ActionPart("/a/fib"));
        assert_eq!(kind_of("/rosout"), NameKind::Ros);
        assert_eq!(kind_of("/parameter_events"), NameKind::Ros);
        assert_eq!(kind_of("/robot/rosout"), NameKind::Topic);
        // Declared: remapped and checked; listed: shown without asking.
        assert!(kind_of("/_debug").declared() && !kind_of("/_debug").listed());
        assert!(!kind_of("/rosout").declared() && kind_of("/rosout").listed());
        assert!(!kind_of("/fib/_action/status").declared() && !kind_of("/fib/_action/status").listed());
        assert!(kind_of("/scan").declared() && kind_of("/scan").listed());
        assert!(is_node_service("/talker/get_parameters") && is_node_service("/lc/change_state"));
        assert!(!is_node_service("/add_two_ints"));
    }

    #[test]
    fn tokens() {
        for ok in ["a", "A", "_", "a_1", "_a", "Abc_9"] {
            assert_eq!(validate_token(ok), Ok(()), "{ok}");
        }
        for bad in ["", "1", "1a", "a/b", "a-b", "a b", "~", "a%", "ñ", "a.b", "{a}"] {
            assert_eq!(validate_token(bad), Err(NameError(bad.into())), "{bad:?}");
        }
    }

    #[test]
    fn fully_qualified_names() {
        for ok in ["/", "/a", "/chatter", "/robot1/chatter", "/_a/b_1/C", "/a/b/c/d"] {
            assert_eq!(validate_fqn(ok), Ok(()), "{ok}");
        }
        for bad in ["", "a", "a/b", "//", "/a/", "/a//b", "/1a", "/a/1b", "/a b", "/a-b", "/a%b", "/~", "/ñ", "/a/~/b"]
        {
            assert_eq!(validate_fqn(bad), Err(NameError(bad.into())), "{bad:?}");
        }
    }

    #[test]
    fn node_names() {
        assert_eq!(node_fqn("/", "talker").unwrap(), "/talker");
        assert_eq!(node_fqn("/robot1", "talker").unwrap(), "/robot1/talker");
        assert_eq!(node_fqn("/a/b", "n").unwrap(), "/a/b/n");
        assert!(node_fqn("robot1", "talker").is_err());
        assert!(node_fqn("/", "a/b").is_err());
        assert!(node_fqn("/", "").is_err());
        assert!(node_fqn("", "n").is_err());
    }

    // Same cases as the ROS 2 design article on topic and service names.
    #[test]
    fn resolution_table() {
        let cases = [
            ("/", "node", "/chatter", "/chatter"),
            ("/ns", "node", "/chatter", "/chatter"),
            ("/", "node", "chatter", "/chatter"),
            ("/ns", "node", "chatter", "/ns/chatter"),
            ("/ns/sub", "node", "a/b", "/ns/sub/a/b"),
            ("/", "node", "~", "/node"),
            ("/ns", "node", "~", "/ns/node"),
            ("/", "node", "~/ping", "/node/ping"),
            ("/ns", "node", "~/ping/pong", "/ns/node/ping/pong"),
            ("/", "node", "a/b/c", "/a/b/c"),
        ];
        for (ns, node, name, expected) in cases {
            assert_eq!(resolve(ns, node, name).as_deref(), Ok(expected), "{ns} {node} {name}");
        }
    }

    #[test]
    fn resolution_rejects() {
        for bad in ["", "/", "~x", "~~", "~/", "~//a", "a/", "/a/", "a//b", "1a", "a b", "/a/~", "a/~/b", "{node}/x"] {
            assert_eq!(resolve("/ns", "node", bad), Err(NameError(bad.into())), "{bad:?}");
        }
        // A bad namespace or node name is reported as such.
        assert_eq!(resolve("ns", "node", "a"), Err(NameError("ns".into())));
        assert_eq!(resolve("/", "no de", "a"), Err(NameError("no de".into())));
    }

    #[test]
    fn error_text() {
        assert_eq!(NameError("x y".into()).to_string(), "invalid ROS name 'x y'");
        let _: &dyn std::error::Error = &NameError(String::new());
    }
}
