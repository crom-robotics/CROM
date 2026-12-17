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

//! The text CROM keeps in files and sends between processes and machines, one way (D-118):
//! lines of fields separated by tabs, every field escaped so that any text goes through
//! whole (a tab or a line break in a value never breaks a line), under a header that says
//! what it is and in which version. What does not read says what, where and why.

use std::fmt;

/// A text that does not read: what it is, which line (1 the first; 0 the whole), and why.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RecordError {
    /// What it is ("modes", "restart"...).
    pub kind: String,
    /// The line, 1 the first; 0 when it is not one line.
    pub line: usize,
    /// Why.
    pub why: String,
}

impl fmt::Display for RecordError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.line == 0 {
            write!(f, "{}: {}", self.kind, self.why)
        } else {
            write!(f, "{}: line {}: {}", self.kind, self.line, self.why)
        }
    }
}

impl std::error::Error for RecordError {}

impl RecordError {
    /// Where and why, without what it is: for whoever already says what (a table of a
    /// domain says its kind and its file).
    #[must_use]
    pub fn where_why(&self) -> String {
        if self.line == 0 {
            self.why.clone()
        } else {
            format!("line {}: {}", self.line, self.why)
        }
    }
}

/// A field as it goes in a line: `\` `\t` `\n` `\r` written `\\` `\t` `\n` `\r`.
pub fn escape(field: &str) -> String {
    let mut out = String::with_capacity(field.len());
    for c in field.chars() {
        match c {
            '\\' => out.push_str("\\\\"),
            '\t' => out.push_str("\\t"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            c => out.push(c),
        }
    }
    out
}

/// A field from a line; a `\` that escapes nothing CROM writes is an error.
pub fn unescape(field: &str) -> Result<String, String> {
    let mut out = String::with_capacity(field.len());
    let mut chars = field.chars();
    while let Some(c) = chars.next() {
        if c != '\\' {
            out.push(c);
            continue;
        }
        match chars.next() {
            Some('\\') => out.push('\\'),
            Some('t') => out.push('\t'),
            Some('n') => out.push('\n'),
            Some('r') => out.push('\r'),
            Some(other) => return Err(format!("'\\{other}' escapes nothing")),
            None => return Err("a '\\' at the end of a field".into()),
        }
    }
    Ok(out)
}

/// Text being written: a header, then lines of escaped fields.
#[derive(Debug, Clone)]
pub struct Writer {
    text: String,
}

impl Writer {
    /// A text of `kind`, version `version`.
    pub fn new(kind: &str, version: u32) -> Writer {
        Writer { text: format!("crom-{kind}\t{version}\n") }
    }

    /// Adds a line of `fields`.
    pub fn line<S: AsRef<str>>(&mut self, fields: &[S]) -> &mut Writer {
        let escaped: Vec<String> = fields.iter().map(|f| escape(f.as_ref())).collect();
        self.text.push_str(&escaped.join("\t"));
        self.text.push('\n');
        self
    }

    /// The text.
    pub fn finish(self) -> String {
        self.text
    }
}

/// A line read: its number (1 the first of the text) and its fields, unescaped.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Line {
    /// Its number in the text.
    pub number: usize,
    /// Its fields.
    pub fields: Vec<String>,
}

impl Line {
    /// Field `i`, or why not.
    pub fn field(&self, i: usize) -> Result<&str, String> {
        self.fields.get(i).map(String::as_str).ok_or_else(|| format!("field {} is missing", i + 1))
    }
}

/// A text of `kind` read: its version (1 for a text of before the headers, which has
/// none) and its lines; empty ones and those that start with `#` are left out.
pub fn read(text: &str, kind: &str, newest: u32) -> Result<(u32, Vec<Line>), RecordError> {
    let error = |line: usize, why: String| RecordError { kind: kind.to_string(), line, why };
    let mut lines = text.lines().enumerate().map(|(i, l)| (i + 1, l)).peekable();
    let version = match lines.peek() {
        Some((_, first)) if first.starts_with("crom-") => {
            let (what, version) =
                first.split_once('\t').ok_or_else(|| error(1, "a header without a version".into()))?;
            if what != format!("crom-{kind}") {
                return Err(error(1, format!("it is {what}, not crom-{kind}")));
            }
            let version: u32 = version.trim().parse().map_err(|_| error(1, format!("version '{version}'")))?;
            if version == 0 || version > newest {
                return Err(error(
                    1,
                    format!("version {version}, this program reads up to {newest}: written by another version of CROM"),
                ));
            }
            lines.next();
            version
        }
        _ => 1,
    };
    let mut out = Vec::new();
    for (number, line) in lines {
        if line.trim().is_empty() || line.starts_with('#') {
            continue;
        }
        let fields = line.split('\t').map(unescape).collect::<Result<Vec<_>, _>>().map_err(|why| error(number, why))?;
        out.push(Line { number, fields });
    }
    Ok((version, out))
}

/// Each line of `lines` made into a `T` with `make`; the first that does not says where.
pub fn each<T>(
    kind: &str,
    lines: &[Line],
    mut make: impl FnMut(&Line) -> Result<T, String>,
) -> Result<Vec<T>, RecordError> {
    lines.iter().map(|l| make(l).map_err(|why| RecordError { kind: kind.to_string(), line: l.number, why })).collect()
}

/// A number of nanoseconds, as every text of CROM writes a time.
pub fn ns(field: &str) -> Result<u64, String> {
    field.parse().map_err(|_| format!("'{field}' is not a number of nanoseconds"))
}

/// A yes or no, as every text of CROM writes one (`1` or `0`).
pub fn flag(field: &str) -> Result<bool, String> {
    match field {
        "1" => Ok(true),
        "0" => Ok(false),
        other => Err(format!("'{other}' is not 1 or 0")),
    }
}

/// How every text of CROM writes a yes or no.
pub fn flag_text(value: bool) -> &'static str {
    if value {
        "1"
    } else {
        "0"
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn any_text_goes_through_whole() {
        for text in ["", "plain", "a\tb", "line\nbreak", "back\\slash", "\\t literally", "\r\n", "ñandú 🤖", "\\"] {
            assert_eq!(unescape(&escape(text)).unwrap(), text, "{text:?}");
            assert!(!escape(text).contains(['\t', '\n']), "{text:?}");
        }
        assert!(unescape("bad\\x").unwrap_err().contains("escapes nothing"));
        assert!(unescape("end\\").unwrap_err().contains("at the end"));
    }

    #[test]
    fn a_text_says_what_it_is_and_its_version() {
        let mut w = Writer::new("modes", 2);
        w.line(&["mode", "nominal"]).line(&["param", "/a", "with\ttab\nand line"]).line::<&str>(&[]);
        let text = w.finish();
        assert!(text.starts_with("crom-modes\t2\n"));
        let (version, lines) = read(&text, "modes", 2).unwrap();
        assert_eq!(version, 2);
        assert_eq!(lines.len(), 2, "an empty line is left out");
        assert_eq!(lines[1].fields, ["param", "/a", "with\ttab\nand line"]);
        assert_eq!((lines[0].number, lines[1].number), (2, 3));
        assert_eq!(lines[1].field(2).unwrap(), "with\ttab\nand line");
        assert!(lines[0].field(5).unwrap_err().contains("field 6"));
        // Of before the headers: version 1.
        assert_eq!(read("mode\tnominal\n# a comment\n", "modes", 2).unwrap().0, 1);
        // Another kind, a version from the future, a header that does not read.
        let e = read(&text, "restart", 2).unwrap_err();
        assert_eq!((e.line, e.to_string().contains("not crom-restart")), (1, true));
        let e = read("crom-modes\t3\n", "modes", 2).unwrap_err();
        assert!(e.to_string().contains("written by another version"), "{e}");
        assert!(read("crom-modes\tx\n", "modes", 2).is_err());
        assert!(read("crom-modes\n", "modes", 2).is_err());
        let e = read("crom-modes\t1\nok\nbad\\q\n", "modes", 1).unwrap_err();
        assert_eq!(e.to_string(), "modes: line 3: '\\q' escapes nothing");
    }

    #[test]
    fn each_line_says_where_it_failed() {
        let (_, lines) = read("crom-x\t1\na\t1\nb\tz\n", "x", 1).unwrap();
        let e = each("x", &lines, |l| flag(l.field(1)?)).unwrap_err();
        assert_eq!(e, RecordError { kind: "x".into(), line: 3, why: "'z' is not 1 or 0".into() });
        assert_eq!((flag_text(true), flag_text(false)), ("1", "0"));
        assert_eq!(ns("15"), Ok(15));
        assert!(ns("1.5").is_err());
    }
}
