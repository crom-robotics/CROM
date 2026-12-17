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

//! JSON for programs (D-107): what the commands that look at the system say with `--json`,
//! written always well escaped, and read back (by the tests, and by whoever wants it from
//! this crate). Every answer is an object with `"version"`, the version of its format.

use std::fmt::Write as _;

/// The version of the formats of `--json`.
pub const VERSION: u32 = 1;

/// A JSON value.
#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    /// `null`.
    Null,
    /// `true` or `false`.
    Bool(bool),
    /// A whole number.
    Int(i64),
    /// A number.
    Num(f64),
    /// Text.
    Str(String),
    /// A list.
    List(Vec<Value>),
    /// Names and values, in their order.
    Obj(Vec<(String, Value)>),
}

impl Value {
    /// An object from its fields.
    pub fn obj(fields: Vec<(&str, Value)>) -> Value {
        Value::Obj(fields.into_iter().map(|(k, v)| (k.to_string(), v)).collect())
    }

    /// An answer: `version` first, then `fields`.
    pub fn answer(fields: Vec<(&str, Value)>) -> Value {
        let mut all = vec![("version", Value::Int(i64::from(VERSION)))];
        all.extend(fields);
        Value::obj(all)
    }

    /// Text, or `null` for none.
    pub fn maybe(text: Option<&str>) -> Value {
        text.map_or(Value::Null, |t| Value::Str(t.to_string()))
    }

    /// The field `name` of an object.
    pub fn get(&self, name: &str) -> Option<&Value> {
        match self {
            Value::Obj(fields) => fields.iter().find(|(k, _)| k == name).map(|(_, v)| v),
            _ => None,
        }
    }

    /// As text, if it is.
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Value::Str(s) => Some(s),
            _ => None,
        }
    }

    /// As a list, if it is.
    pub fn as_list(&self) -> Option<&[Value]> {
        match self {
            Value::List(l) => Some(l),
            _ => None,
        }
    }

    /// As a number, if it is one.
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Value::Int(n) => Some(*n as f64),
            Value::Num(n) => Some(*n),
            _ => None,
        }
    }

    fn write(&self, out: &mut String) {
        match self {
            Value::Null => out.push_str("null"),
            Value::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
            Value::Int(n) => {
                let _ = write!(out, "{n}");
            }
            Value::Num(n) if n.is_finite() => {
                let _ = write!(out, "{n}");
            }
            Value::Num(_) => out.push_str("null"),
            Value::Str(s) => string(s, out),
            Value::List(items) => {
                out.push('[');
                for (i, item) in items.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    item.write(out);
                }
                out.push(']');
            }
            Value::Obj(fields) => {
                out.push('{');
                for (i, (k, v)) in fields.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    string(k, out);
                    out.push(':');
                    v.write(out);
                }
                out.push('}');
            }
        }
    }

    /// As one line of JSON, and a new line.
    pub fn line(&self) -> String {
        let mut out = String::new();
        self.write(&mut out);
        out.push('\n');
        out
    }
}

/// `text` as a JSON string, quotes included: the one escape of the CLI.
pub fn quoted(text: &str) -> String {
    let mut out = String::with_capacity(text.len() + 2);
    string(text, &mut out);
    out
}

fn string(s: &str, out: &mut String) {
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

/// Reads JSON text: the value, or where it stops being JSON.
pub fn parse(text: &str) -> Result<Value, String> {
    let mut p = Parser { chars: text.char_indices().peekable(), text };
    let v = p.value()?;
    p.space();
    match p.chars.next() {
        None => Ok(v),
        Some((at, _)) => Err(format!("more after the value at {at}")),
    }
}

struct Parser<'a> {
    chars: std::iter::Peekable<std::str::CharIndices<'a>>,
    text: &'a str,
}

impl Parser<'_> {
    fn space(&mut self) {
        while self.chars.peek().is_some_and(|(_, c)| c.is_whitespace()) {
            self.chars.next();
        }
    }

    fn expect(&mut self, want: char) -> Result<(), String> {
        match self.chars.next() {
            Some((_, c)) if c == want => Ok(()),
            Some((at, c)) => Err(format!("'{want}' expected at {at}, not '{c}'")),
            None => Err(format!("'{want}' expected at the end")),
        }
    }

    fn word(&mut self, word: &str, v: Value) -> Result<Value, String> {
        for want in word.chars() {
            self.expect(want)?;
        }
        Ok(v)
    }

    fn value(&mut self) -> Result<Value, String> {
        self.space();
        let Some(&(at, c)) = self.chars.peek() else { return Err("a value expected at the end".into()) };
        match c {
            'n' => self.word("null", Value::Null),
            't' => self.word("true", Value::Bool(true)),
            'f' => self.word("false", Value::Bool(false)),
            '"' => self.string().map(Value::Str),
            '[' => {
                self.chars.next();
                let mut items = Vec::new();
                self.space();
                if self.chars.peek().is_some_and(|(_, c)| *c == ']') {
                    self.chars.next();
                    return Ok(Value::List(items));
                }
                loop {
                    items.push(self.value()?);
                    self.space();
                    match self.chars.next() {
                        Some((_, ',')) => {}
                        Some((_, ']')) => return Ok(Value::List(items)),
                        _ => return Err(format!("',' or ']' expected in the list at {at}")),
                    }
                }
            }
            '{' => {
                self.chars.next();
                let mut fields = Vec::new();
                self.space();
                if self.chars.peek().is_some_and(|(_, c)| *c == '}') {
                    self.chars.next();
                    return Ok(Value::Obj(fields));
                }
                loop {
                    self.space();
                    let k = self.string()?;
                    self.space();
                    self.expect(':')?;
                    fields.push((k, self.value()?));
                    self.space();
                    match self.chars.next() {
                        Some((_, ',')) => {}
                        Some((_, '}')) => return Ok(Value::Obj(fields)),
                        _ => return Err(format!("',' or '}}' expected in the object at {at}")),
                    }
                }
            }
            c if c == '-' || c.is_ascii_digit() => {
                let start = at;
                let mut end = at;
                while let Some(&(i, c)) = self.chars.peek() {
                    if c.is_ascii_digit() || "+-.eE".contains(c) {
                        end = i + c.len_utf8();
                        self.chars.next();
                    } else {
                        break;
                    }
                }
                let n = &self.text[start..end];
                n.parse::<i64>()
                    .map(Value::Int)
                    .or_else(|_| n.parse::<f64>().map(Value::Num))
                    .map_err(|_| format!("'{n}' is not a number at {at}"))
            }
            c => Err(format!("'{c}' cannot start a value at {at}")),
        }
    }

    fn string(&mut self) -> Result<String, String> {
        self.expect('"')?;
        let mut out = String::new();
        loop {
            match self.chars.next() {
                Some((_, '"')) => return Ok(out),
                Some((_, '\\')) => match self.chars.next() {
                    Some((_, 'n')) => out.push('\n'),
                    Some((_, 't')) => out.push('\t'),
                    Some((_, 'r')) => out.push('\r'),
                    Some((_, 'b')) => out.push('\u{8}'),
                    Some((_, 'f')) => out.push('\u{c}'),
                    Some((_, 'u')) => {
                        let hex: String = (0..4).filter_map(|_| self.chars.next().map(|(_, c)| c)).collect();
                        let code = u32::from_str_radix(&hex, 16).map_err(|_| format!("bad escape \\u{hex}"))?;
                        out.push(char::from_u32(code).unwrap_or('\u{fffd}'));
                    }
                    Some((_, c)) => out.push(c),
                    None => return Err("a string not closed".into()),
                },
                Some((_, c)) => out.push(c),
                None => return Err("a string not closed".into()),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_is_written_reads_back() {
        let v = Value::answer(vec![
            ("name", Value::Str("a \"quoted\"\n\ttext \\ é \u{1}".into())),
            ("n", Value::Int(-42)),
            ("x", Value::Num(1.5)),
            ("nan", Value::Num(f64::NAN)),
            ("none", Value::Null),
            ("yes", Value::Bool(true)),
            ("list", Value::List(vec![Value::Int(1), Value::obj(vec![("k", Value::List(vec![]))])])),
            ("empty", Value::Obj(vec![])),
        ]);
        let back = parse(&v.line()).unwrap();
        assert_eq!(back.get("version"), Some(&Value::Int(1)));
        assert_eq!(back.get("name").unwrap().as_str(), v.get("name").unwrap().as_str());
        assert_eq!(back.get("nan"), Some(&Value::Null), "not a number is no JSON number");
        let mut expected = v.clone();
        if let Value::Obj(fields) = &mut expected {
            fields[4].1 = Value::Null;
        }
        assert_eq!(back, expected);
    }

    #[test]
    fn what_is_not_json_says_where() {
        for bad in ["", "{", "[1,", "{\"a\" 1}", "tru", "\"open", "1 2", "{\"a\":}", "@"] {
            assert!(parse(bad).is_err(), "{bad:?}");
        }
        assert_eq!(parse(" [ ] ").unwrap(), Value::List(vec![]));
        assert_eq!(parse("1e3").unwrap(), Value::Num(1000.0));
    }
}
