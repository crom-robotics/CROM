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

//! Remapping from the command line, as in ROS 2: `--ros-args -r from:=to` points every
//! topic, service or action a component names `from` at `to`; `node:from:=to` only for
//! the node called `node`. Names are resolved as the component resolves them (relative,
//! absolute, `~`), and the first rule that matches wins.

use crate::Error;
use crom_core::names;

/// One rule of the command line.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct Rule {
    // Only for the node of this name, as the program gave it.
    node: Option<String>,
    from: String,
    to: String,
}

fn bad(rule: &str, reason: &str) -> Error {
    Error::Remap { rule: rule.to_string(), reason: reason.to_string() }
}

/// The remapping rules of a command line, for the node the program calls `node`, now at
/// `namespace`/`name` (after `__ns` and `__node`). `__ns` and `__node` are not rules of names: the
/// component takes them before. A rule that cannot be read is an error, never ignored.
pub(crate) fn rules(arguments: &[String], node: &str, namespace: &str, name: &str) -> Result<Vec<Rule>, Error> {
    let mut found = Vec::new();
    let (mut ros, mut it) = (false, arguments.iter());
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--ros-args" => ros = true,
            "--" => ros = false,
            "-r" | "--remap" if ros => {
                let Some(rule) = it.next() else { return Err(bad("", "-r needs from:=to after it")) };
                let Some((from, to)) = rule.split_once(":=") else {
                    return Err(bad(rule, "expected from:=to (or node:from:=to)"));
                };
                let (only, from) = match from.split_once(':') {
                    Some((only, from)) => {
                        names::validate_token(only)
                            .map_err(|_| bad(rule, "what comes before ':' is not a node name"))?;
                        (Some(only.to_string()), from)
                    }
                    None => (None, from),
                };
                if from.starts_with("__") {
                    // `__ns`, `__node`: the component took them already.
                    continue;
                }
                // The node by the name the program gave it, or by the one it has now.
                if only.as_deref().is_some_and(|only| only != node && only != name) {
                    continue;
                }
                let resolve = |text: &str, what: &str| {
                    names::resolve(namespace, name, text)
                        .map_err(|_| bad(rule, &format!("'{text}' is not a {what} name")))
                };
                found.push(Rule { node: only, from: resolve(from, "valid")?, to: resolve(to, "valid")? });
            }
            _ => {}
        }
    }
    Ok(found)
}

/// Where `resolved` goes by `rules`: the first one that names it, or nowhere else.
pub(crate) fn apply(rules: &[Rule], resolved: String) -> String {
    rules.iter().find(|r| r.from == resolved).map_or(resolved, |r| r.to.clone())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn a(text: &str) -> Vec<String> {
        text.split_whitespace().map(str::to_string).collect()
    }

    fn map(args: &str, name: &str) -> String {
        let rules = rules(&a(args), "me", "/robot", "me").unwrap();
        apply(&rules, names::resolve("/robot", "me", name).unwrap())
    }

    #[test]
    fn names_are_remapped_as_ros_2_remaps_them() {
        // Relative, absolute and private, on both sides.
        assert_eq!(map("p --ros-args -r chatter:=talk", "chatter"), "/robot/talk");
        assert_eq!(map("p --ros-args -r chatter:=talk", "/robot/chatter"), "/robot/talk");
        assert_eq!(map("p --ros-args -r chatter:=/talk", "chatter"), "/talk");
        assert_eq!(map("p --ros-args -r /chatter:=talk", "/chatter"), "/robot/talk");
        assert_eq!(map("p --ros-args --remap /chatter:=/talk", "/chatter"), "/talk");
        assert_eq!(map("p --ros-args -r ~/state:=/state", "~/state"), "/state");
        assert_eq!(map("p --ros-args -r a/b:=c/d", "a/b"), "/robot/c/d");
        // What it does not name stays.
        assert_eq!(map("p --ros-args -r chatter:=talk", "/chatter"), "/chatter");
        assert_eq!(map("p --ros-args -r chatter:=talk", "chatter2"), "/robot/chatter2");
        // The first that matches wins; a rule applies once, not again on its result.
        assert_eq!(map("p --ros-args -r a:=b -r a:=c", "a"), "/robot/b");
        assert_eq!(map("p --ros-args -r a:=b -r b:=c", "a"), "/robot/b");
        assert_eq!(map("p --ros-args -r a:=b -r b:=a", "b"), "/robot/a");
        // Only for this node; for another, nothing.
        assert_eq!(map("p --ros-args -r me:a:=b", "a"), "/robot/b");
        assert_eq!(map("p --ros-args -r you:a:=b", "a"), "/robot/a");
        // Only after --ros-args, and not after its end.
        assert_eq!(map("p -r a:=b", "a"), "/robot/a");
        assert_eq!(map("p --ros-args -r a:=b --", "a"), "/robot/b");
        assert_eq!(map("p --ros-args -- -r a:=b", "a"), "/robot/a");
        assert_eq!(map("p --ros-args -p a:=b", "a"), "/robot/a");
        // The node's own place is not a rule of names.
        assert!(rules(&a("p --ros-args -r __ns:=/x -r __node:=y -r me:__ns:=/z"), "me", "/", "me").unwrap().is_empty());
    }

    #[test]
    fn a_rule_that_cannot_be_read_is_an_error_that_says_it() {
        for (args, part) in [
            ("p --ros-args -r", "-r needs from:=to"),
            ("p --ros-args -r chatter", "expected from:=to"),
            ("p --ros-args -r chatter=talk", "expected from:=to"),
            ("p --ros-args -r :=talk", "'' is not a valid name"),
            ("p --ros-args -r chatter:=", "'' is not a valid name"),
            ("p --ros-args -r cha-tter:=talk", "'cha-tter' is not a valid name"),
            ("p --ros-args -r a:=/b//c", "'/b//c' is not a valid name"),
            ("p --ros-args -r 1me:a:=b", "before ':' is not a node name"),
            ("p --ros-args -r me:a:b:=c", "'a:b' is not a valid name"),
        ] {
            let e = rules(&a(args), "me", "/", "me").unwrap_err().to_string();
            assert!(e.contains(part), "{args}: {e}");
        }
        // A rule of another node is not read further than its node.
        assert!(rules(&a("p --ros-args -r you:x-y:=z"), "me", "/", "me").unwrap().is_empty());
    }
}
