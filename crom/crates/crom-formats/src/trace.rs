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

//! The execution traces of CROM as other tools read them (D-125): YAETS (one `name start end`
//! per line) and the JSON trace events that Perfetto and Chrome open. The traces themselves
//! are taken with `crom::traces::collect`.

use crom::traces::Rec;
use std::collections::BTreeMap;
use std::fmt::Write as _;

/// Keeps what ended in the last `seconds` of the trace.
pub fn keep_last(recs: &mut Vec<Rec>, seconds: f64) {
    let Some(last) = recs.iter().map(|r| r.end).max() else { return };
    let from = last.saturating_sub((seconds.max(0.0) * 1e9) as u64);
    recs.retain(|r| r.end >= from);
}

/// The trace in the format of YAETS: one `name start end` per line, nanoseconds from
/// the first span. Spaces in names become underscores.
pub fn to_yaets(recs: &[Rec]) -> String {
    let origin = recs.iter().map(|r| r.start).min().unwrap_or(0);
    let mut out = String::new();
    for r in recs {
        let _ = writeln!(out, "{} {} {}", r.row.replace(char::is_whitespace, "_"), r.start - origin, r.end - origin);
    }
    out
}

/// Reads a trace in the format of YAETS, written by `crom trace record` or by YAETS itself.
pub fn from_yaets(text: &str) -> Result<Vec<Rec>, String> {
    let mut recs = Vec::new();
    for (number, line) in text.lines().enumerate() {
        if line.trim().is_empty() {
            continue;
        }
        // The name is everything before the last two fields: YAETS names may hold spaces.
        let mut fields = line.rsplitn(3, char::is_whitespace);
        let (end, start, name) = (fields.next(), fields.next(), fields.next());
        let parsed = (|| Some((name?.trim(), start?.parse::<u64>().ok()?, end?.parse::<u64>().ok()?)))();
        match parsed {
            Some((name, start, end)) if !name.is_empty() && end >= start => {
                recs.push(Rec { row: name.to_string(), start, end, scheduled: None, pid: 0 });
            }
            _ => return Err(format!("line {}: expected `name start end`, got `{line}`", number + 1)),
        }
    }
    recs.sort_by(|a, b| (a.start, &a.row).cmp(&(b.start, &b.row)));
    Ok(recs)
}

fn json_text(text: &str) -> String {
    crom::system::json::quoted(text)
}

/// The trace as JSON trace events, which Perfetto (ui.perfetto.dev) and Chrome open.
pub fn to_perfetto(recs: &[Rec]) -> String {
    let origin = recs.iter().map(|r| r.start).min().unwrap_or(0);
    // One line of the picture per row, named after it.
    let rows: BTreeMap<&str, usize> = recs
        .iter()
        .map(|r| r.row.as_str())
        .collect::<std::collections::BTreeSet<_>>()
        .into_iter()
        .enumerate()
        .map(|(i, row)| (row, i + 1))
        .collect();
    let mut events = Vec::new();
    for (row, tid) in &rows {
        events.push(format!(
            "{{\"name\":\"thread_name\",\"ph\":\"M\",\"pid\":1,\"tid\":{tid},\"args\":{{\"name\":{}}}}}",
            json_text(row)
        ));
    }
    for r in recs {
        let (ts, dur) = ((r.start - origin) as f64 / 1e3, (r.end - r.start) as f64 / 1e3);
        events.push(format!(
            "{{\"name\":{},\"cat\":\"crom\",\"ph\":\"X\",\"ts\":{ts:.3},\"dur\":{dur:.3},\"pid\":1,\"tid\":{}}}",
            json_text(&r.row),
            rows[r.row.as_str()]
        ));
    }
    format!("{{\"displayTimeUnit\":\"ms\",\"traceEvents\":[\n{}\n]}}\n", events.join(",\n"))
}
