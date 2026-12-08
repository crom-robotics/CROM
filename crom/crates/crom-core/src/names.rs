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

#[cfg(test)]
mod tests {
    use super::*;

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
