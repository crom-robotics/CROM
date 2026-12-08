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

//! Parameter files as ROS 2 programs take them (`--ros-args --params-file f.yaml`):
//!
//! ```yaml
//! /robot/controller:        # or `controller`, `/**`, `/*/controller`
//!   ros__parameters:
//!     max_speed: 0.5
//!     sensors: [front, rear]
//!     limits:
//!       acceleration: 2.0   # the parameter limits.acceleration
//! ```
//!
//! The part of YAML those files are written in is read here: mappings by indentation,
//! lists in brackets or with dashes, quotes and comments.

/// What a file holds under a key.
#[derive(Debug, Clone, PartialEq)]
pub enum Node {
    /// `key: value`, the value as it is written (quotes included; see [`unquoted`]).
    Scalar(String),
    /// A list, in brackets or with dashes, each item as it is written.
    List(Vec<String>),
    /// Names and what each holds, in the order of the file.
    Map(Vec<(String, Node)>),
}

struct Line {
    number: usize,
    indent: usize,
    text: String,
}

// A line without its comment and the spaces at its end. A `#` is a comment at the start
// of the line or after a space, outside quotes.
fn without_comment(line: &str) -> &str {
    let mut quote = None;
    let mut before = ' ';
    for (at, c) in line.char_indices() {
        match (quote, c) {
            (None, '"' | '\'') => quote = Some(c),
            (Some(q), _) if q == c => quote = None,
            (None, '#') if before.is_whitespace() => return line[..at].trim_end(),
            _ => {}
        }
        before = c;
    }
    line.trim_end()
}

// How many more brackets are opened than closed, outside quotes.
fn open_brackets(text: &str) -> i32 {
    let (mut quote, mut depth) = (None, 0);
    for c in text.chars() {
        match (quote, c) {
            (None, '"' | '\'') => quote = Some(c),
            (Some(q), _) if q == c => quote = None,
            (None, '[') => depth += 1,
            (None, ']') => depth -= 1,
            _ => {}
        }
    }
    depth
}

// The lines that say something, a list in brackets that goes on for several joined into one.
fn lines(text: &str) -> Result<Vec<Line>, String> {
    let mut found: Vec<Line> = Vec::new();
    let mut open = 0;
    for (index, raw) in text.lines().enumerate() {
        let number = index + 1;
        let line = without_comment(raw);
        if line.trim().is_empty() || line.trim() == "---" {
            continue;
        }
        if open > 0 {
            // The rest of a list that was opened above.
            let Some(last) = found.last_mut() else { continue };
            last.text.push(' ');
            last.text.push_str(line.trim());
            open += open_brackets(line);
            continue;
        }
        let indent = line.len() - line.trim_start_matches(' ').len();
        if line[indent..].starts_with('\t') {
            return Err(format!("line {number}: a tab where spaces are expected"));
        }
        open = open_brackets(line);
        found.push(Line { number, indent, text: line[indent..].to_string() });
    }
    match (open > 0, found.last()) {
        (true, Some(last)) => Err(format!("line {}: a list that is never closed", last.number)),
        _ => Ok(found),
    }
}

/// A value without its quotes and the spaces around it.
pub fn unquoted(text: &str) -> &str {
    let text = text.trim();
    for quote in ['"', '\''] {
        if let Some(inner) = text.strip_prefix(quote).and_then(|t| t.strip_suffix(quote)) {
            return inner;
        }
    }
    text
}

// `key: value` or `key:`: the key and what follows it. The colon that ends a key is
// followed by a space or by the end of the line, outside quotes.
fn key_of(text: &str) -> Option<(&str, &str)> {
    let mut quote = None;
    for (at, c) in text.char_indices() {
        match (quote, c) {
            (None, '"' | '\'') => quote = Some(c),
            (Some(q), _) if q == c => quote = None,
            (None, ':') if text[at + 1..].is_empty() || text[at + 1..].starts_with(' ') => {
                return Some((unquoted(&text[..at]), text[at + 1..].trim()));
            }
            _ => {}
        }
    }
    None
}

// The items of a list written in brackets, each as it is written.
fn items(inner: &str) -> Vec<String> {
    let (mut found, mut current) = (Vec::new(), String::new());
    let (mut quote, mut depth) = (None, 0);
    for c in inner.chars() {
        match (quote, c) {
            (None, '"' | '\'') => quote = Some(c),
            (Some(q), _) if q == c => quote = None,
            (None, '[') => depth += 1,
            (None, ']') => depth -= 1,
            (None, ',') if depth == 0 => {
                found.push(std::mem::take(&mut current).trim().to_string());
                continue;
            }
            _ => {}
        }
        current.push(c);
    }
    if !current.trim().is_empty() {
        found.push(current.trim().to_string());
    }
    found
}

fn value(text: &str) -> Node {
    match text.strip_prefix('[').and_then(|t| t.strip_suffix(']')) {
        Some(inner) => Node::List(items(inner)),
        None => Node::Scalar(text.to_string()),
    }
}

// What the lines from `*at` on hold at `indent`: a mapping, or a list with dashes.
fn block(lines: &[Line], at: &mut usize, indent: usize) -> Result<Node, String> {
    let is_list = lines[*at].text.starts_with("- ") || lines[*at].text == "-";
    let mut list = Vec::new();
    let mut map: Vec<(String, Node)> = Vec::new();
    while let Some(line) = lines.get(*at) {
        if line.indent < indent {
            break;
        }
        if line.indent > indent {
            return Err(format!("line {}: indented further than what it belongs to", line.number));
        }
        let item = line.text.strip_prefix('-').filter(|rest| rest.is_empty() || rest.starts_with(' '));
        match (is_list, item) {
            (true, Some(item)) => {
                if key_of(item.trim()).is_some_and(|_| !item.trim().starts_with(['"', '\''])) {
                    return Err(format!("line {}: a list of mappings is not supported", line.number));
                }
                list.push(item.trim().to_string());
                *at += 1;
            }
            (false, None) => {
                let Some((key, rest)) = key_of(&line.text) else {
                    return Err(format!("line {}: expected 'name: value'", line.number));
                };
                if key.is_empty() {
                    return Err(format!("line {}: a value without a name", line.number));
                }
                if map.iter().any(|(k, _)| k == key) {
                    return Err(format!("line {}: '{key}' is there twice", line.number));
                }
                *at += 1;
                let node = if !rest.is_empty() {
                    value(rest)
                } else {
                    // What it holds is below: further in, or a list at the same depth.
                    match lines.get(*at) {
                        Some(next) if next.indent > indent => block(lines, at, next.indent)?,
                        Some(next) if next.indent == indent && next.text.starts_with("- ") => block(lines, at, indent)?,
                        _ => Node::Scalar(String::new()),
                    }
                };
                map.push((key.to_string(), node));
            }
            // A list at the depth of the key it belongs to ends where the next key starts.
            (true, None) => break,
            (false, Some(_)) => return Err(format!("line {}: a list item among names", line.number)),
        }
    }
    Ok(if is_list { Node::List(list) } else { Node::Map(map) })
}

/// The YAML of `text`: mappings by indentation, lists in brackets or with dashes (of plain
/// values), quotes and comments. Errors say the line.
pub fn parse(text: &str) -> Result<Node, String> {
    let lines = lines(text)?;
    let Some(first) = lines.first() else { return Ok(Node::Map(Vec::new())) };
    let mut at = 0;
    let root = block(&lines, &mut at, first.indent)?;
    match lines.get(at) {
        Some(line) => Err(format!("line {}: indented less than where the file starts", line.number)),
        None => Ok(root),
    }
}

// Whether the name of a node as a file writes it (`/**`, `/ns/*`, `name`) is `node`.
fn names(pattern: &[&str], node: &[&str]) -> bool {
    match (pattern.first(), node.first()) {
        (None, None) => true,
        (Some(&"**"), _) => (0..=node.len()).any(|skipped| names(&pattern[1..], &node[skipped..])),
        (Some(&"*"), Some(_)) => names(&pattern[1..], &node[1..]),
        (Some(p), Some(n)) if p == n => names(&pattern[1..], &node[1..]),
        _ => false,
    }
}

// The parameters under `node`, with the names of the mappings they are in joined by dots.
fn flatten(prefix: &str, node: &Node, into: &mut Vec<(String, String)>) {
    match node {
        Node::Scalar(text) if text.is_empty() => {}
        Node::Scalar(text) => into.push((prefix.to_string(), text.clone())),
        Node::List(items) => into.push((prefix.to_string(), format!("[{}]", items.join(", ")))),
        Node::Map(entries) => {
            for (key, value) in entries {
                let name = if prefix.is_empty() { key.clone() } else { format!("{prefix}.{key}") };
                flatten(&name, value, into);
            }
        }
    }
}

// Goes down the mappings that are namespaces and nodes until their parameters.
fn collect(path: &mut Vec<String>, node: &Node, fqn: &[&str], into: &mut Vec<(String, String)>) {
    let Node::Map(entries) = node else { return };
    for (key, value) in entries {
        if key == "ros__parameters" {
            let pattern: Vec<&str> = path.iter().flat_map(|p| p.split('/')).filter(|p| !p.is_empty()).collect();
            if names(&pattern, fqn) {
                flatten("", value, into);
            }
        } else {
            path.push(key.clone());
            collect(path, value, fqn, into);
            path.pop();
        }
    }
}

/// The parameters a file gives to the node whose full name is `node_fqn`
/// (`/namespace/name`), as pairs of name and value as written, in the order of the file.
pub(crate) fn parameters_for(text: &str, node_fqn: &str) -> Result<Vec<(String, String)>, String> {
    let root = parse(text)?;
    let fqn: Vec<&str> = node_fqn.split('/').filter(|p| !p.is_empty()).collect();
    let mut found = Vec::new();
    collect(&mut Vec::new(), &root, &fqn, &mut found);
    Ok(found)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn given(text: &str, node: &str) -> Vec<(String, String)> {
        parameters_for(text, node).unwrap()
    }

    fn pair(name: &str, value: &str) -> (String, String) {
        (name.to_string(), value.to_string())
    }

    #[test]
    fn a_file_as_ros_2_writes_them() {
        let file = "\
# What the controller needs
controller_node:
  ros__parameters:
    use_sim_time: true
    robot_limits:
      max_linear_vel: 8.0   # metres per second
      # A car does not turn in place
      max_angular_vel: 1.0
    controller_types: [rpp]
    rpp:
      plugin: easynav_regulated_pp_controller/RegulatedPurePursuitController
      label: \"a name: with a colon # and a hash\"
      inner:
        deeper: -3

localizer_node:
  ros__parameters:
    frames: [\"map\", 'odom', base link]
";
        assert_eq!(
            given(file, "/controller_node"),
            [
                pair("use_sim_time", "true"),
                pair("robot_limits.max_linear_vel", "8.0"),
                pair("robot_limits.max_angular_vel", "1.0"),
                pair("controller_types", "[rpp]"),
                pair("rpp.plugin", "easynav_regulated_pp_controller/RegulatedPurePursuitController"),
                pair("rpp.label", "\"a name: with a colon # and a hash\""),
                pair("rpp.inner.deeper", "-3"),
            ]
        );
        assert_eq!(given(file, "/localizer_node"), [pair("frames", "[\"map\", 'odom', base link]")]);
        // A name without a namespace is a node of the root namespace, and no other.
        assert!(given(file, "/robot/controller_node").is_empty());
        assert!(given(file, "/planner_node").is_empty());
    }

    #[test]
    fn which_node_a_block_is_for() {
        let file = "\
/**:
  ros__parameters:
    all: 1
/*/arm:
  ros__parameters:
    one_level: 2
/**/arm:
  ros__parameters:
    any_level: 3
r1/arm:
  ros__parameters:
    slash_in_name: 4
r2:
  arm:
    ros__parameters:
      nested: 5
\"/quoted\":
  ros__parameters:
    quoted: 6
";
        let names = |node: &str| given(file, node).into_iter().map(|(n, _)| n).collect::<Vec<_>>();
        assert_eq!(names("/other"), ["all"]);
        assert_eq!(names("/arm"), ["all", "any_level"]);
        assert_eq!(names("/r1/arm"), ["all", "one_level", "any_level", "slash_in_name"]);
        assert_eq!(names("/r2/arm"), ["all", "one_level", "any_level", "nested"]);
        assert_eq!(names("/a/b/arm"), ["all", "any_level"]);
        assert_eq!(names("/quoted"), ["all", "quoted"]);
    }

    #[test]
    fn lists_in_every_way_they_are_written() {
        let file = "\
node:
  ros__parameters:
    flow: [1, 2,
           3,
      4]
    dashes:
      - 1.5
      - 2.5   # the second
    same_depth:
    - a
    - \"b, c\"
    nested: [[1, 2], [3]]
    empty: []
    after: done
    nothing:
";
        assert_eq!(
            given(file, "/node"),
            [
                pair("flow", "[1, 2, 3, 4]"),
                pair("dashes", "[1.5, 2.5]"),
                pair("same_depth", "[a, \"b, c\"]"),
                pair("nested", "[[1, 2], [3]]"),
                pair("empty", "[]"),
                pair("after", "done"),
            ]
        );
    }

    #[test]
    fn what_is_not_a_parameter_file_says_where() {
        for (text, why) in [
            ("node:\n\tros__parameters:\n", "line 2: a tab"),
            ("node:\n  ros__parameters:\n    a: [1, 2\n", "line 3: a list that is never closed"),
            ("node:\n  ros__parameters:\n    just words\n", "line 3: expected 'name: value'"),
            ("node:\n  ros__parameters:\n      a: 1\n    b: 2\n   c: 3\n", "line 4: indented further"),
            ("  node:\n    a: 1\nother: 2\n", "line 3: indented less"),
            ("node:\n  ros__parameters:\n    a: 1\n    a: 2\n", "line 4: 'a' is there twice"),
            ("node:\n  ros__parameters:\n    a: 1\n    - b\n", "line 4: a list item among names"),
            ("node:\n  ros__parameters:\n    a:\n      - name: x\n", "line 4: a list of mappings"),
            ("node:\n  ros__parameters:\n    : 1\n", "line 3: a value without a name"),
            // A launch file, given where a parameter file was expected.
            ("launch:\n- arg:\n    name: x\n", "line 2: a list of mappings"),
            ("node:\n  ros__parameters:\n    a: 1\n      b: 2\n", "line 4: indented further"),
        ] {
            let error = parameters_for(text, "/node").unwrap_err();
            assert!(error.starts_with(why), "{text:?}: {error}");
        }
        // Nothing at all, and things that are not parameters of anybody, are not errors.
        for text in ["", "# only a comment\n", "---\n", "a: 1\n", "node:\n  other: 2\n"] {
            assert_eq!(parameters_for(text, "/node"), Ok(vec![]), "{text:?}");
        }
        // Windows line ends are line ends.
        assert_eq!(given("node:\r\n  ros__parameters:\r\n    a: 1\r\n", "/node"), [pair("a", "1")]);
    }
}
