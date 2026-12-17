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
//! The part of YAML those files are written in is read here: mappings by indentation or in
//! braces, lists in brackets or with dashes, quotes and comments.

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

/// Follows the quotes of a line of YAML a character at a time. A quote opens a quoted
/// text only where a value starts (`don't` is plain text); in double quotes `\` escapes
/// the next character, in single quotes `''` is a quote.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Quotes {
    open: Option<char>,
    skip: bool,
    before: Option<char>,
}

impl Quotes {
    /// Takes `c`, followed by `next`: whether it is outside quotes (and not a quote).
    pub(crate) fn outside(&mut self, c: char, next: Option<char>) -> bool {
        let before = self.before.replace(c);
        if std::mem::take(&mut self.skip) {
            return false;
        }
        match self.open {
            None => {
                let starts_value = before.map_or(true, |b| b.is_whitespace() || matches!(b, '[' | ',' | '{'));
                if matches!(c, '"' | '\'') && starts_value {
                    self.open = Some(c);
                    return false;
                }
                true
            }
            Some('"') => {
                match c {
                    '\\' => self.skip = true,
                    '"' => self.open = None,
                    _ => {}
                }
                false
            }
            Some(_) => {
                if c == '\'' {
                    if next == Some('\'') {
                        self.skip = true;
                    } else {
                        self.open = None;
                    }
                }
                false
            }
        }
    }
}

// Each character of `text` with where it is and whether it is outside quotes.
fn outside_quotes(text: &str) -> impl Iterator<Item = (usize, char, bool)> + '_ {
    let mut quotes = Quotes::default();
    let mut chars = text.char_indices().peekable();
    std::iter::from_fn(move || {
        let (at, c) = chars.next()?;
        let next = chars.peek().map(|&(_, n)| n);
        Some((at, c, quotes.outside(c, next)))
    })
}

// A line without its comment and the spaces at its end. A `#` is a comment at the start
// of the line or after a space, outside quotes.
fn without_comment(line: &str) -> &str {
    let mut before = ' ';
    for (at, c, out) in outside_quotes(line) {
        if out && c == '#' && before.is_whitespace() {
            return line[..at].trim_end();
        }
        before = c;
    }
    line.trim_end()
}

// How many more brackets and braces are opened than closed, outside quotes.
fn open_brackets(text: &str) -> i32 {
    let mut depth = 0;
    for (_, c, out) in outside_quotes(text) {
        match (out, c) {
            (true, '[' | '{') => depth += 1,
            (true, ']' | '}') => depth -= 1,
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
            // The rest of a list or a mapping that was opened above.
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
        (true, Some(last)) => Err(format!("line {}: a list or mapping that is never closed", last.number)),
        _ => Ok(found),
    }
}

/// A value without its quotes and the spaces around it, read as YAML reads it: in
/// double quotes, its escapes (`\"`, `\\`, `\n`, `\t`, `\u00e9`...); in single quotes,
/// `''` is a quote. A text that is not quoted as a whole is as it is.
pub fn unquoted(text: &str) -> std::borrow::Cow<'_, str> {
    use std::borrow::Cow;
    let text = text.trim();
    // The text inside quotes `q` that open at its start and close at its end.
    let whole = |q: char| {
        let inner = text.strip_prefix(q)?.strip_suffix(q)?;
        let mut quotes = Quotes::default();
        let mut chars = text.char_indices().peekable();
        while let Some((at, c)) = chars.next() {
            let next = chars.peek().map(|&(_, n)| n);
            quotes.outside(c, next);
            if at > 0 && quotes.open.is_none() {
                return (at + c.len_utf8() == text.len()).then_some(inner);
            }
        }
        None
    };
    if let Some(inner) = whole('\'') {
        return if inner.contains("''") { Cow::Owned(inner.replace("''", "'")) } else { Cow::Borrowed(inner) };
    }
    let Some(inner) = whole('"') else { return Cow::Borrowed(text) };
    if !inner.contains('\\') {
        return Cow::Borrowed(inner);
    }
    let mut out = String::with_capacity(inner.len());
    let mut chars = inner.chars();
    while let Some(c) = chars.next() {
        if c != '\\' {
            out.push(c);
            continue;
        }
        let Some(e) = chars.next() else { break };
        let hex = |chars: &mut std::str::Chars<'_>, n: usize| -> Option<char> {
            let digits: String = chars.clone().take(n).collect();
            let code = (digits.len() == n).then(|| u32::from_str_radix(&digits, 16).ok()).flatten()?;
            let c = char::from_u32(code)?;
            for _ in 0..n {
                chars.next();
            }
            Some(c)
        };
        let decoded = match e {
            '0' => Some('\0'),
            'a' => Some('\u{7}'),
            'b' => Some('\u{8}'),
            't' | '\t' => Some('\t'),
            'n' => Some('\n'),
            'v' => Some('\u{b}'),
            'f' => Some('\u{c}'),
            'r' => Some('\r'),
            'e' => Some('\u{1b}'),
            ' ' | '"' | '/' | '\\' => Some(e),
            'N' => Some('\u{85}'),
            '_' => Some('\u{a0}'),
            'L' => Some('\u{2028}'),
            'P' => Some('\u{2029}'),
            'x' => hex(&mut chars, 2),
            'u' => hex(&mut chars, 4),
            'U' => hex(&mut chars, 8),
            _ => None,
        };
        match decoded {
            Some(d) => out.push(d),
            // Not an escape YAML knows: kept as written.
            None => {
                out.push('\\');
                out.push(e);
            }
        }
    }
    Cow::Owned(out)
}

/// `text` in double quotes, read back by [`unquoted`] (and by YAML) as `text`.
pub fn quoted(text: &str) -> String {
    let mut out = String::with_capacity(text.len() + 2);
    out.push('"');
    for c in text.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\t' => out.push_str("\\t"),
            '\r' => out.push_str("\\r"),
            c if (c as u32) < 0x20 || c == '\u{7f}' => out.push_str(&format!("\\x{:02x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

// `key: value` or `key:`: the key and what follows it. The colon that ends a key is
// followed by a space or by the end of the line, outside quotes.
fn key_of(text: &str) -> Option<(String, &str)> {
    for (at, c, out) in outside_quotes(text) {
        if out && c == ':' && (text[at + 1..].is_empty() || text[at + 1..].starts_with(' ')) {
            return Some((unquoted(&text[..at]).into_owned(), text[at + 1..].trim()));
        }
    }
    None
}

// The items of a list in brackets or a mapping in braces, each as it is written.
fn items(inner: &str) -> Vec<String> {
    let (mut found, mut current) = (Vec::new(), String::new());
    let mut depth = 0;
    for (_, c, out) in outside_quotes(inner) {
        match (out, c) {
            (true, '[' | '{') => depth += 1,
            (true, ']' | '}') => depth -= 1,
            (true, ',') if depth == 0 => {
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

// A value written on its line: a list in brackets, a mapping in braces
// (`{ size: 64M, dir: /var/box }`, as YAML writes one in a line), or a plain value.
fn value(text: &str) -> Result<Node, String> {
    if let Some(inner) = text.strip_prefix('[').and_then(|t| t.strip_suffix(']')) {
        return Ok(Node::List(items(inner)));
    }
    let Some(inner) = text.strip_prefix('{').and_then(|t| t.strip_suffix('}')) else {
        return Ok(Node::Scalar(text.to_string()));
    };
    let mut map: Vec<(String, Node)> = Vec::new();
    for item in items(inner) {
        let Some((key, rest)) = key_of(&item) else {
            return Err(format!("expected 'name: value' in braces, not '{item}'"));
        };
        if key.is_empty() {
            return Err("a value without a name in braces".to_string());
        }
        if map.iter().any(|(k, _)| *k == key) {
            return Err(format!("'{key}' is there twice"));
        }
        map.push((key, value(rest)?));
    }
    Ok(Node::Map(map))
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
                if map.iter().any(|(k, _)| *k == key) {
                    return Err(format!("line {}: '{key}' is there twice", line.number));
                }
                *at += 1;
                let node = if !rest.is_empty() {
                    value(rest).map_err(|e| format!("line {}: {e}", line.number))?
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

/// The YAML of `text`: mappings by indentation or in braces, lists in brackets or with
/// dashes (of plain values), quotes and comments. Errors say the line.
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

// The nodes a file gives parameters to, as written above each `ros__parameters`.
fn patterns(path: &mut Vec<String>, node: &Node, into: &mut Vec<String>) {
    let Node::Map(entries) = node else { return };
    for (key, value) in entries {
        if key == "ros__parameters" {
            into.push(format!(
                "/{}",
                path.iter().flat_map(|p| p.split('/')).filter(|p| !p.is_empty()).collect::<Vec<_>>().join("/")
            ));
        } else {
            path.push(key.clone());
            patterns(path, value, into);
            path.pop();
        }
    }
}

/// The nodes a file gives parameters to (`/controller_node`, `/**`), in its order.
pub(crate) fn node_patterns(text: &str) -> Result<Vec<String>, String> {
    let mut found = Vec::new();
    patterns(&mut Vec::new(), &parse(text)?, &mut found);
    Ok(found)
}

/// Whether the node pattern of a file (`/**`, `/robot/*`) names the node `node_fqn`.
pub(crate) fn pattern_names(pattern: &str, node_fqn: &str) -> bool {
    let pattern: Vec<&str> = pattern.split('/').filter(|p| !p.is_empty()).collect();
    let fqn: Vec<&str> = node_fqn.split('/').filter(|p| !p.is_empty()).collect();
    names(&pattern, &fqn)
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
    fn mappings_in_braces_as_yaml_writes_them_in_a_line() {
        let file = "\
node:
  ros__parameters:
    gains: { p: 1.5, i: 0, d: [1, 2] }
    deep: {a: {b: x, c: 'y, z'}, e: \"{not: a map}\"}
    long: {
      a: 1,
      b: 2 }
    empty: {}
    text: a {b} c
";
        assert_eq!(
            given(file, "/node"),
            [
                pair("gains.p", "1.5"),
                pair("gains.i", "0"),
                pair("gains.d", "[1, 2]"),
                pair("deep.a.b", "x"),
                pair("deep.a.c", "'y, z'"),
                pair("deep.e", "\"{not: a map}\""),
                pair("long.a", "1"),
                pair("long.b", "2"),
                pair("text", "a {b} c"),
            ]
        );
        // The same tree as written by indentation.
        let braces = parse("blackbox: { size: 64M, dir: /var/box }\n").unwrap();
        let indented = parse("blackbox:\n  size: 64M\n  dir: /var/box\n").unwrap();
        assert_eq!(braces, indented);
    }

    #[test]
    fn what_is_not_a_parameter_file_says_where() {
        for (text, why) in [
            ("node:\n\tros__parameters:\n", "line 2: a tab"),
            ("node:\n  ros__parameters:\n    a: [1, 2\n", "line 3: a list or mapping that is never closed"),
            ("node:\n  ros__parameters:\n    a: {b: 1\n", "line 3: a list or mapping that is never closed"),
            ("node:\n  ros__parameters:\n    a: {b: 1, b: 2}\n", "line 3: 'b' is there twice"),
            ("node:\n  ros__parameters:\n    a: {b}\n", "line 3: expected 'name: value' in braces, not 'b'"),
            ("node:\n  ros__parameters:\n    a: {: 1}\n", "line 3: a value without a name in braces"),
            ("node:\n  ros__parameters:\n    a: {b: {c}}\n", "line 3: expected 'name: value' in braces, not 'c'"),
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

    #[test]
    fn quoted_texts_are_read_as_yaml_reads_them() {
        let cases: &[(&str, &str)] = &[
            ("plain", "plain"),
            ("  spaced  ", "spaced"),
            ("\"double\"", "double"),
            ("'single'", "single"),
            ("\"\"", ""),
            ("''", ""),
            ("\"a \\\"b\\\" c\"", "a \"b\" c"),
            ("'it''s'", "it's"),
            ("'''quoted'''", "'quoted'"),
            ("\"back\\\\slash\"", "back\\slash"),
            ("\"line\\nnext\\ttab\\r\"", "line\nnext\ttab\r"),
            ("\"\\u00e9 \\x41 \\U0001F600 \\/\"", "é A 😀 /"),
            ("\"\\0\\a\\b\\v\\f\\e\\N\\_\\L\\P\"", "\0\u{7}\u{8}\u{b}\u{c}\u{1b}\u{85}\u{a0}\u{2028}\u{2029}"),
            // Escapes YAML does not know, or cut short, stay as written.
            ("\"\\q\"", "\\q"),
            ("\"\\u12\"", "\\u12"),
            ("\"\\uD800\"", "\\uD800"),
            // Single quotes have no escapes.
            ("'a\\nb'", "a\\nb"),
            // Not quoted as a whole: as it is.
            ("\"a\" b", "\"a\" b"),
            ("'a'b'", "'a'b'"),
            ("\"a\\\"", "\"a\\\""),
            ("don't", "don't"),
            ("\"", "\""),
            ("'", "'"),
        ];
        for (written, read) in cases {
            assert_eq!(unquoted(written), *read, "{written}");
        }
    }

    #[test]
    fn what_quoted_writes_is_read_back_the_same_also_in_a_file() {
        let texts = [
            "",
            "plain",
            "a \"quoted\" one",
            "it's",
            "back\\slash \\n not a newline",
            "line\nnext\ttab\rret",
            "\u{1}\u{1f}\u{7f}",
            "é 😀",
            "# not a comment",
            "key: value",
            "[1, 2], {a}",
            "'single'",
            "\"",
            "\\",
            "trailing space ",
        ];
        for text in texts {
            let written = quoted(text);
            assert_eq!(unquoted(&written), text, "{written}");
            let file =
                format!("node:\n  ros__parameters:\n    p: {written}  # a comment\n    l: [{written}, {written}]\n");
            let found = parameters_for(&file, "/node").unwrap();
            let value = |name: &str| found.iter().find(|(n, _)| n == name).unwrap().1.clone();
            assert_eq!(unquoted(&value("p")), text, "{file}");
            assert_eq!(crate::ParamValue::from_text(&value("p")), crate::ParamValue::String(text.to_string()));
            assert_eq!(
                crate::ParamValue::from_text(&value("l")),
                crate::ParamValue::Strings(vec![text.to_string(), text.to_string()]),
                "{file}"
            );
        }
    }

    #[test]
    fn quotes_hide_comments_colons_commas_and_brackets_and_only_open_a_value() {
        let file = "node:\n  ros__parameters:\n    a: \"x # y\"  # comment\n    b: don't # comment\n    \
                    c: 'it''s # no' # yes\n    \"d: e\": 1\n    f: [\"g, h\", 'i''j', \"k\\\"]l\"]\n    \
                    m: \"n\\\" # o\"\n";
        let found = parameters_for(file, "/node").unwrap();
        let value =
            |name: &str| found.iter().find(|(n, _)| n == name).unwrap_or_else(|| panic!("{name}: {found:?}")).1.clone();
        assert_eq!(unquoted(&value("a")), "x # y");
        assert_eq!(value("b"), "don't");
        assert_eq!(unquoted(&value("c")), "it's # no");
        assert_eq!(value("d: e"), "1");
        assert_eq!(
            crate::ParamValue::from_text(&value("f")),
            crate::ParamValue::Strings(vec!["g, h".into(), "i'j".into(), "k\"]l".into()])
        );
        assert_eq!(unquoted(&value("m")), "n\" # o");
    }
}
