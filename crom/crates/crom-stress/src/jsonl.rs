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

//! JSON lines: what a worker writes of what it did and saw, and how it is read back.

pub use crom::system::json::{parse, Value};
use std::io::Write;
use std::path::Path;
use std::time::Instant;

/// A whole number.
pub fn int(v: u64) -> Value {
    Value::Int(i64::try_from(v).unwrap_or(i64::MAX))
}

/// Text.
pub fn text(v: impl Into<String>) -> Value {
    Value::Str(v.into())
}

/// A field as a whole number (0 if missing).
pub fn u64_of(v: &Value, name: &str) -> u64 {
    match v.get(name) {
        Some(Value::Int(n)) => u64::try_from(*n).unwrap_or(0),
        Some(Value::Num(n)) if *n >= 0.0 => *n as u64,
        _ => 0,
    }
}

/// A field as a number (0 if missing).
pub fn f64_of(v: &Value, name: &str) -> f64 {
    v.get(name).and_then(Value::as_f64).unwrap_or(0.0)
}

/// A field as a flag (false if missing).
pub fn bool_of(v: &Value, name: &str) -> bool {
    matches!(v.get(name), Some(Value::Bool(true)))
}

/// A field as text (empty if missing).
pub fn str_of<'a>(v: &'a Value, name: &str) -> &'a str {
    v.get(name).and_then(Value::as_str).unwrap_or("")
}

/// A field as a list (empty if missing).
pub fn list_of<'a>(v: &'a Value, name: &str) -> &'a [Value] {
    v.get(name).and_then(Value::as_list).unwrap_or(&[])
}

/// A value as a whole number (0 if not one).
pub fn as_u64(v: &Value) -> u64 {
    match v {
        Value::Int(n) => u64::try_from(*n).unwrap_or(0),
        Value::Num(n) if *n >= 0.0 => *n as u64,
        _ => 0,
    }
}

/// A file of JSON lines, each one flushed: what a killed process wrote is kept.
#[derive(Debug)]
pub struct Log {
    file: std::fs::File,
    start: Instant,
}

impl Log {
    /// Creates `path`.
    pub fn create(path: &Path) -> std::io::Result<Log> {
        Ok(Log { file: std::fs::File::create(path)?, start: Instant::now() })
    }

    /// One event: its time in ms, its name and its fields.
    pub fn event(&mut self, ev: &str, fields: Vec<(&str, Value)>) {
        let mut all = vec![("t_ms", int(self.start.elapsed().as_millis() as u64)), ("ev", text(ev))];
        all.extend(fields);
        let _ = self.file.write_all(Value::obj(all).line().as_bytes());
    }
}

/// Every line of `path` that is JSON (a killed writer may leave the last one half written).
pub fn read(path: &Path) -> Vec<Value> {
    std::fs::read_to_string(path).unwrap_or_default().lines().filter_map(|l| parse(l).ok()).collect()
}

/// The last event named `ev` of `path`.
pub fn last(path: &Path, ev: &str) -> Option<Value> {
    read(path).into_iter().rev().find(|v| str_of(v, "ev") == ev)
}
