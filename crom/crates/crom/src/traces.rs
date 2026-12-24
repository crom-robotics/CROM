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

//! What the components of a machine executed, read from their trace rings: for `crom trace`
//! here, and for the daemon that answers it from another machine (D-95).

use crom_core::domain::Domain;
use std::collections::BTreeMap;
use std::time::{Duration, Instant};

/// One span of the trace of a system.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Rec {
    /// What it is: the component for its steps, `<component>:<name>` for the rest.
    pub row: String,
    /// When it started, nanoseconds.
    pub start: u64,
    /// When it ended.
    pub end: u64,
    /// For a step, when its cycle had to start.
    pub scheduled: Option<u64>,
    /// Process it comes from; zero when read from a file.
    pub pid: u32,
}

/// Reads the traces of the components of `domain`: what their rings hold now and,
/// with `follow`, what they add during that time. Returns the spans, oldest first, and
/// how many were overwritten before they could be read.
pub fn collect(domain: &Domain, follow: Duration, stop: Option<&crom_shm::Stop>) -> Result<(Vec<Rec>, u64), String> {
    let dir = domain.trace_dir();
    let mut readers: BTreeMap<std::path::PathBuf, crom_shm::TraceReader> = BTreeMap::new();
    let (mut recs, mut lost) = (Vec::new(), 0);
    let deadline = Instant::now() + follow;
    loop {
        // Components may start while we follow.
        let found = crom_shm::scan_traces(&dir).map_err(|e| format!("cannot read {}: {e}", dir.display()))?;
        for (path, reader) in found {
            readers.entry(path).or_insert(reader);
        }
        for reader in readers.values_mut() {
            let (owner, pid) = (reader.owner().to_string(), reader.pid());
            lost += reader.read(|span| {
                let (row, scheduled) = match span.name_id {
                    crom_shm::SPAN_STEP => (owner.clone(), Some(span.extra).filter(|s| *s > 0)),
                    _ => (format!("{owner}:{}", span.name), None),
                };
                recs.push(Rec { row, start: span.start_ns, end: span.end_ns.max(span.start_ns), scheduled, pid });
            });
        }
        let left = deadline.saturating_duration_since(Instant::now());
        if left.is_zero() || stop.is_some_and(crom_shm::Stop::stopped) {
            break;
        }
        // Stopped (the daemon leaves): what was read so far.
        let pause = left.min(Duration::from_millis(50));
        if stop.map_or_else(
            || {
                std::thread::sleep(pause);
                false
            },
            |s| s.sleep(pause),
        ) {
            break;
        }
    }
    recs.sort_by(|a, b| (a.start, &a.row).cmp(&(b.start, &b.row)));
    Ok((recs, lost))
}

/// The spans as they travel between machines: one per line, `row\tstart\tend\tscheduled\tpid`
/// (`scheduled` 0 when none), and a last line `lost\t<n>`.
pub fn to_text(recs: &[Rec], lost: u64) -> String {
    let mut out = String::with_capacity(recs.len() * 48);
    for r in recs {
        out.push_str(&format!(
            "{}\t{}\t{}\t{}\t{}\n",
            crom_core::record::escape(&r.row),
            r.start,
            r.end,
            r.scheduled.unwrap_or(0),
            r.pid
        ));
    }
    out.push_str(&format!("lost\t{lost}\n"));
    out
}

/// Reads what [`to_text`] wrote.
pub fn from_text(text: &str) -> Result<(Vec<Rec>, u64), String> {
    let (mut recs, mut lost) = (Vec::new(), 0);
    for (n, line) in text.lines().enumerate() {
        let f: Vec<&str> = line.split('\t').collect();
        let num = |s: &str| s.parse::<u64>().map_err(|_| format!("line {}: '{s}' is not a number", n + 1));
        match f.as_slice() {
            ["lost", count] => lost = num(count)?,
            [row, start, end, scheduled, pid] => {
                let scheduled = num(scheduled)?;
                recs.push(Rec {
                    row: crom_core::record::unescape(row).map_err(|e| format!("line {}: {e}", n + 1))?,
                    start: num(start)?,
                    end: num(end)?,
                    scheduled: (scheduled > 0).then_some(scheduled),
                    pid: u32::try_from(num(pid)?).map_err(|_| format!("line {}: a pid too large", n + 1))?,
                });
            }
            [""] => {}
            _ => return Err(format!("line {}: not a span", n + 1)),
        }
    }
    Ok((recs, lost))
}

fn percentile(sorted: &[u64], fraction: f64) -> u64 {
    let index = ((sorted.len() as f64 - 1.0) * fraction).round() as usize;
    sorted.get(index).copied().unwrap_or(0)
}

/// The figures of one span, in nanoseconds: what `crom trace stats` says of it.
#[derive(Debug, Clone, PartialEq)]
pub struct SpanStats<'a> {
    /// The span: a component's steps, or `<component>:<name>`.
    pub row: &'a str,
    /// How many times it ran.
    pub count: usize,
    /// How long it took, on average.
    pub time_avg: f64,
    /// The longest it took.
    pub time_max: u64,
    /// What 99 in 100 of its runs took at most.
    pub time_p99: u64,
    /// Between the start of one and the start of the next: average, least, most.
    pub period: Option<(f64, u64, u64)>,
    /// For a step, the most it started after its cycle had to.
    pub late_max: Option<u64>,
}

/// The figures of every span of `recs`, by span.
pub fn span_stats(recs: &[Rec]) -> Vec<SpanStats<'_>> {
    let mut rows: BTreeMap<&str, Vec<&Rec>> = BTreeMap::new();
    for r in recs {
        rows.entry(r.row.as_str()).or_default().push(r);
    }
    rows.into_iter()
        .map(|(row, spans)| {
            let mut times: Vec<u64> = spans.iter().map(|r| r.end - r.start).collect();
            times.sort_unstable();
            let gaps: Vec<u64> = spans.windows(2).map(|w| w[1].start.saturating_sub(w[0].start)).collect();
            let period = (!gaps.is_empty()).then(|| {
                let mean = gaps.iter().sum::<u64>() as f64 / gaps.len() as f64;
                (mean, *gaps.iter().min().unwrap_or(&0), *gaps.iter().max().unwrap_or(&0))
            });
            SpanStats {
                row,
                count: spans.len(),
                time_avg: times.iter().sum::<u64>() as f64 / times.len() as f64,
                time_max: *times.last().unwrap_or(&0),
                time_p99: percentile(&times, 0.99),
                period,
                late_max: spans.iter().filter_map(|r| r.scheduled.map(|s| r.start.saturating_sub(s))).max(),
            }
        })
        .collect()
}

/// `crom trace stats --json`: the figures of every span for programs, times in nanoseconds
/// (`null` where there is none: a span seen once has no period).
pub fn stats_json(recs: &[Rec]) -> String {
    use crate::system::json::Value;
    let ns = |v: Option<f64>| v.map_or(Value::Null, |v| Value::Int(v.round() as i64));
    let int = |n: u64| Value::Int(i64::try_from(n).unwrap_or(i64::MAX));
    let spans = span_stats(recs)
        .into_iter()
        .map(|s| {
            let hz = s.period.and_then(|(mean, _, _)| (mean > 0.0).then_some(1e9 / mean));
            Value::obj(vec![
                ("span", Value::Str(s.row.to_string())),
                ("count", int(s.count as u64)),
                ("hz", hz.map_or(Value::Null, Value::Num)),
                ("time_avg_ns", ns(Some(s.time_avg))),
                ("time_max_ns", int(s.time_max)),
                ("time_p99_ns", int(s.time_p99)),
                ("period_avg_ns", ns(s.period.map(|p| p.0))),
                ("period_min_ns", ns(s.period.map(|p| p.1 as f64))),
                ("period_max_ns", ns(s.period.map(|p| p.2 as f64))),
                ("late_max_ns", ns(s.late_max.map(|l| l as f64))),
            ])
        })
        .collect();
    crate::system::shape::say(&crate::system::shape::TRACE_STATS, &Value::answer(vec![("spans", Value::List(spans))]))
}

/// The most spans [`spans_json`] gives: the newest of them.
pub const MOST_SPANS: usize = 20_000;

/// The spans themselves, for a program that draws them (Crom Manager): the newest
/// [`MOST_SPANS`], oldest first, with how many were left out and how many the rings lost.
pub fn spans_json(recs: &[Rec], lost: u64) -> String {
    use crate::system::json::Value;
    let int = |n: u64| Value::Int(i64::try_from(n).unwrap_or(i64::MAX));
    let skip = recs.len().saturating_sub(MOST_SPANS);
    let spans = recs[skip..]
        .iter()
        .map(|r| {
            Value::obj(vec![
                ("span", Value::Str(r.row.clone())),
                ("start_ns", int(r.start)),
                ("end_ns", int(r.end)),
                ("scheduled_ns", r.scheduled.map_or(Value::Null, int)),
                ("pid", Value::Int(i64::from(r.pid))),
            ])
        })
        .collect();
    let answer =
        Value::answer(vec![("lost", int(lost)), ("left_out", int(skip as u64)), ("spans", Value::List(spans))]);
    crate::system::shape::say(&crate::system::shape::TRACE_SPANS, &answer)
}
