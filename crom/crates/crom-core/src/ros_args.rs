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

//! The ROS 2 part of a command line, read once: what comes after `--ros-args` (until `--`).
//! Components, `crom check` and the tools all read it here, so what one predicts is what the
//! other applies.

use std::fmt;

use crate::names;

/// One thing the command line says, in the order it says it: what comes later wins.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RosArg {
    /// `-r [node:]from:=to`. `from` may be `__ns` or `__node` (the node itself).
    Remap {
        /// The node it is only for, if any.
        node: Option<String>,
        /// The name it moves.
        from: String,
        /// Where it goes.
        to: String,
    },
    /// `-p [node:]name:=value`.
    Param {
        /// The node it is only for, if any.
        node: Option<String>,
        /// The parameter.
        name: String,
        /// Its value, as written.
        value: String,
    },
    /// `--params-file path`.
    ParamsFile(String),
}

impl RosArg {
    /// Whether it is for the node known by any of `names` (or for every node).
    pub fn is_for(&self, names: &[&str]) -> bool {
        match self {
            RosArg::Remap { node, .. } | RosArg::Param { node, .. } => {
                node.as_deref().map_or(true, |n| names.contains(&n))
            }
            RosArg::ParamsFile(_) => true,
        }
    }
}

/// A part of the command line that cannot be read: the flag, what followed it and why.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RosArgsError {
    /// The flag: `-r`, `-p`, `--params-file`…
    pub flag: String,
    /// What followed it (empty if nothing).
    pub arg: String,
    /// What is wrong.
    pub why: String,
}

impl fmt::Display for RosArgsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.arg.is_empty() {
            write!(f, "{}: {}", self.flag, self.why)
        } else {
            write!(f, "{} {}: {}", self.flag, self.arg, self.why)
        }
    }
}

impl std::error::Error for RosArgsError {}

// ROS 2 flags that take a value CROM does not use: the value is not read as a flag.
const SKIPPED_WITH_VALUE: [&str; 5] = ["--log-level", "--log-config-file", "--log-file-name", "-e", "--enclave"];

/// Reads the ROS 2 arguments of `args` (the program name included or not). Only what comes
/// after `--ros-args` counts, until `--`; there may be several such parts. A rule that cannot
/// be read is an error, never ignored (as in ROS 2).
pub fn parse<S: AsRef<str>>(args: &[S]) -> Result<Vec<RosArg>, RosArgsError> {
    let mut found = Vec::new();
    let mut ros = false;
    let mut it = args.iter().map(AsRef::as_ref);
    while let Some(arg) = it.next() {
        match arg {
            "--ros-args" => ros = true,
            "--" => ros = false,
            _ if !ros => {}
            "-r" | "--remap" | "-p" | "--param" | "--params-file" => {
                let wrong = |given: &str, why: &str| RosArgsError {
                    flag: arg.to_string(),
                    arg: given.to_string(),
                    why: why.to_string(),
                };
                let Some(value) = it.next() else { return Err(wrong("", "needs a value after it")) };
                if arg == "--params-file" {
                    if value.is_empty() {
                        return Err(wrong(value, "needs a path"));
                    }
                    found.push(RosArg::ParamsFile(value.to_string()));
                    continue;
                }
                let remap = matches!(arg, "-r" | "--remap");
                let shape = if remap {
                    "expected from:=to (or node:from:=to)"
                } else {
                    "expected name:=value (or node:name:=value)"
                };
                let Some((left, right)) = value.split_once(":=") else { return Err(wrong(value, shape)) };
                let (node, left) = match left.split_once(':') {
                    Some((node, rest)) => {
                        names::validate_token(node)
                            .map_err(|_| wrong(value, &format!("'{node}' before ':' is not a node name")))?;
                        (Some(node.to_string()), rest)
                    }
                    None => (None, left),
                };
                if left.is_empty() {
                    return Err(wrong(value, shape));
                }
                found.push(if remap {
                    RosArg::Remap { node, from: left.to_string(), to: right.to_string() }
                } else {
                    RosArg::Param { node, name: left.to_string(), value: right.to_string() }
                });
            }
            _ if SKIPPED_WITH_VALUE.contains(&arg) => {
                it.next();
            }
            _ => {}
        }
    }
    Ok(found)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn a(text: &str) -> Vec<&str> {
        text.split(' ').collect()
    }

    fn remap(node: Option<&str>, from: &str, to: &str) -> RosArg {
        RosArg::Remap { node: node.map(str::to_string), from: from.into(), to: to.into() }
    }

    fn param(node: Option<&str>, name: &str, value: &str) -> RosArg {
        RosArg::Param { node: node.map(str::to_string), name: name.into(), value: value.into() }
    }

    #[test]
    fn reads_rules_in_order_and_only_after_ros_args() {
        let found = parse(&a("prog -p before:=1 -r x:=y --ros-args -p a:=1 --param b:=two -r me:c:=d --remap e:=f \
             --params-file f.yaml -p me:g:=h:=i -- -p after:=5 --ros-args -p again:=6"))
        .unwrap();
        assert_eq!(
            found,
            [
                param(None, "a", "1"),
                param(None, "b", "two"),
                remap(Some("me"), "c", "d"),
                remap(None, "e", "f"),
                RosArg::ParamsFile("f.yaml".into()),
                param(Some("me"), "g", "h:=i"),
                param(None, "again", "6"),
            ]
        );
        assert!(parse(&a("prog")).unwrap().is_empty());
        assert!(parse::<&str>(&[]).unwrap().is_empty());
        assert!(parse(&a("prog --ros-args")).unwrap().is_empty());
        // Values may be empty; `__ns` and `__node` are rules too, for the node itself.
        assert_eq!(parse(&a("p --ros-args -p s:=")).unwrap(), [param(None, "s", "")]);
        assert_eq!(parse(&a("p --ros-args -r __ns:=/x")).unwrap(), [remap(None, "__ns", "/x")]);
    }

    #[test]
    fn flags_with_values_crom_does_not_use_are_skipped_whole() {
        let found = parse(&a("p --ros-args --log-level -p -e -r --enclave /e --log-config-file c -p a:=1")).unwrap();
        assert_eq!(found, [param(None, "a", "1")]);
        // A flag CROM does not know is left alone.
        assert_eq!(parse(&a("p --ros-args --disable-rosout-logs -p a:=1")).unwrap(), [param(None, "a", "1")]);
    }

    #[test]
    fn what_cannot_be_read_is_an_error() {
        for (line, flag, why) in [
            ("p --ros-args -r", "-r", "needs a value"),
            ("p --ros-args -p", "-p", "needs a value"),
            ("p --ros-args --params-file", "--params-file", "needs a value"),
            ("p --ros-args --params-file ", "--params-file", "needs a path"),
            ("p --ros-args -r chatter", "-r", "expected from:=to"),
            ("p --ros-args -r chatter=talk", "-r", "expected from:=to"),
            ("p --ros-args -r :=talk", "-r", "expected from:=to"),
            ("p --ros-args -p e", "-p", "expected name:=value"),
            ("p --ros-args -p :=1", "-p", "expected name:=value"),
            ("p --ros-args -p me::=1", "-p", "expected name:=value"),
            ("p --ros-args -r 1me:a:=b", "-r", "before ':' is not a node name"),
            ("p --ros-args -p a-b:c:=1", "-p", "before ':' is not a node name"),
        ] {
            let error = parse(&a(line)).unwrap_err();
            assert_eq!(error.flag, flag, "{line}");
            assert!(error.why.contains(why), "{line}: {error}");
        }
        // The error says which flag and what followed it.
        let text = parse(&a("p --ros-args -p e")).unwrap_err().to_string();
        assert!(text.starts_with("-p e: expected"), "{text}");
        // After `--` nothing is read: there is nothing to refuse.
        assert!(parse(&a("p --ros-args -- -p e")).unwrap().is_empty());
    }

    #[test]
    fn each_rule_says_which_node_it_is_for() {
        let found = parse(&a("p --ros-args -p a:=1 -p me:b:=2 -p you:c:=3 --params-file f")).unwrap();
        let mine: Vec<&RosArg> = found.iter().filter(|r| r.is_for(&["me", "given"])).collect();
        assert_eq!(mine, [&found[0], &found[1], &found[3]]);
        assert!(found[2].is_for(&["you"]) && !found[2].is_for(&[]));
    }
}
