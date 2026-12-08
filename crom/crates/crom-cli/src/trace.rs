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

//! `crom trace`: what the components executed and when, from the traces they leave in
//! shared memory or from a file recorded before.

use crom::Domain;
use std::collections::BTreeMap;
use std::fmt::Write as _;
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
pub fn collect(domain: &Domain, follow: Duration) -> Result<(Vec<Rec>, u64), String> {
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
        if left.is_zero() {
            break;
        }
        std::thread::sleep(left.min(Duration::from_millis(50)));
    }
    recs.sort_by(|a, b| (a.start, &a.row).cmp(&(b.start, &b.row)));
    Ok((recs, lost))
}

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
    let mut out = String::from("\"");
    for c in text.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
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

fn by_row(recs: &[Rec]) -> BTreeMap<&str, Vec<&Rec>> {
    let mut rows: BTreeMap<&str, Vec<&Rec>> = BTreeMap::new();
    for r in recs {
        rows.entry(r.row.as_str()).or_default().push(r);
    }
    rows
}

// A time for a person, from nanoseconds.
fn human(ns: f64) -> String {
    if ns >= 1e9 {
        format!("{:.2} s", ns / 1e9)
    } else if ns >= 1e6 {
        format!("{:.2} ms", ns / 1e6)
    } else {
        format!("{:.1} us", ns / 1e3)
    }
}

fn table(rows: &[Vec<String>]) -> String {
    let columns = rows.iter().map(Vec::len).max().unwrap_or(0);
    let widths: Vec<usize> = (0..columns)
        .map(|c| rows.iter().filter_map(|r| r.get(c)).map(|s| s.chars().count()).max().unwrap_or(0))
        .collect();
    let mut out = String::new();
    for row in rows {
        let cells: Vec<String> = row.iter().enumerate().map(|(c, s)| format!("{s:<w$}", w = widths[c])).collect();
        let _ = writeln!(out, "{}", cells.join("  ").trim_end());
    }
    out
}

fn percentile(sorted: &[u64], fraction: f64) -> u64 {
    let index = ((sorted.len() as f64 - 1.0) * fraction).round() as usize;
    sorted.get(index).copied().unwrap_or(0)
}

// The figures of one span, nanoseconds.
struct SpanStats<'a> {
    row: &'a str,
    count: usize,
    time_avg: f64,
    time_max: u64,
    time_p99: u64,
    // Between the start of one and the start of the next: average, least, most.
    period: Option<(f64, u64, u64)>,
    late_max: Option<u64>,
}

fn span_stats(recs: &[Rec]) -> Vec<SpanStats<'_>> {
    by_row(recs)
        .into_iter()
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

/// `crom trace stats`: for every span, how often it ran, how long it took and how
/// regular it was.
pub fn stats(recs: &[Rec]) -> String {
    if recs.is_empty() {
        return "no spans: nothing traced in that time\n".to_string();
    }
    let head = ["SPAN", "COUNT", "HZ", "TIME avg", "max", "p99", "PERIOD avg", "min", "max", "LATE max"];
    let mut rows = vec![head.iter().map(|s| (*s).to_string()).collect::<Vec<_>>()];
    for s in span_stats(recs) {
        let dash = || "-".to_string();
        let (hz, period) = match s.period {
            Some((mean, low, high)) => (
                if mean > 0.0 { format!("{:.1}", 1e9 / mean) } else { dash() },
                [human(mean), human(low as f64), human(high as f64)],
            ),
            None => (dash(), [dash(), dash(), dash()]),
        };
        let [period_mean, period_min, period_max] = period;
        rows.push(vec![
            s.row.to_string(),
            s.count.to_string(),
            hz,
            human(s.time_avg),
            human(s.time_max as f64),
            human(s.time_p99 as f64),
            period_mean,
            period_min,
            period_max,
            s.late_max.map_or_else(dash, |l| human(l as f64)),
        ]);
    }
    table(&rows)
}

/// `crom trace stats --json`: the same figures for programs, one object per span, times in
/// nanoseconds (`null` where there is none: a span seen once has no period).
pub fn stats_json(recs: &[Rec]) -> String {
    let number = |v: Option<f64>| v.map_or("null".to_string(), |v| format!("{v:.0}"));
    let spans: Vec<String> = span_stats(recs)
        .into_iter()
        .map(|s| {
            let hz = s.period.and_then(|(mean, _, _)| (mean > 0.0).then(|| 1e9 / mean));
            format!(
                "{{\"span\":{},\"count\":{},\"hz\":{},\"time_avg_ns\":{:.0},\"time_max_ns\":{},\"time_p99_ns\":{},\"period_avg_ns\":{},\"period_min_ns\":{},\"period_max_ns\":{},\"late_max_ns\":{}}}",
                json_text(s.row),
                s.count,
                hz.map_or("null".to_string(), |h| format!("{h:.3}")),
                s.time_avg,
                s.time_max,
                s.time_p99,
                number(s.period.map(|p| p.0)),
                number(s.period.map(|p| p.1 as f64)),
                number(s.period.map(|p| p.2 as f64)),
                number(s.late_max.map(|l| l as f64)),
            )
        })
        .collect();
    format!("[{}]\n", spans.join(",\n"))
}

/// `crom trace gantt`: one line per span, time from left to right.
pub fn gantt(recs: &[Rec], width: usize) -> String {
    if recs.is_empty() {
        return "no spans: nothing traced in that time\n".to_string();
    }
    let width = width.clamp(10, 400);
    let from = recs.iter().map(|r| r.start).min().unwrap_or(0);
    let to = recs.iter().map(|r| r.end).max().unwrap_or(from).max(from + 1);
    let column = (to - from) as f64 / width as f64;
    let rows = by_row(recs);
    let label = rows.keys().map(|r| r.chars().count()).max().unwrap_or(0);
    let mut out = String::new();
    for (row, spans) in &rows {
        // How much of each column was covered, and whether anything happened in it at all.
        let mut covered = vec![0.0f64; width];
        let mut touched = vec![false; width];
        for r in spans {
            let (a, b) = ((r.start - from) as f64 / column, (r.end - from) as f64 / column);
            let (first, last) = ((a as usize).min(width - 1), (b as usize).min(width - 1));
            for (index, cell) in covered.iter_mut().enumerate().take(last + 1).skip(first) {
                *cell += (b.min(index as f64 + 1.0) - a.max(index as f64)).max(0.0);
                touched[index] = true;
            }
        }
        // Even the shortest span leaves a mark where it happened, and no more than a mark.
        let line: String = covered
            .iter()
            .zip(&touched)
            .map(|(c, touched)| match *c {
                _ if !touched => ' ',
                c if c < 0.25 => '▏',
                c if c < 0.5 => '▎',
                c if c < 0.75 => '▌',
                _ => '█',
            })
            .collect();
        let _ = writeln!(out, "{row:<label$}  |{line}|");
    }
    let span = human((to - from) as f64);
    let _ = writeln!(out, "{:<label$}  0{:>w$}", "", span, w = width + 1);
    let _ = writeln!(out, "each column is {}", human(column));
    out
}

/// `crom trace hist <span>`: how the execution times of a span (or, with `elapsed`,
/// the times between two of its starts) are spread.
pub fn hist(recs: &[Rec], name: &str, elapsed: bool) -> Result<String, String> {
    let rows = by_row(recs);
    let Some(spans) = rows.get(name) else {
        let known: Vec<&str> = rows.keys().copied().collect();
        return Err(format!("no span called `{name}`; there are: {}", known.join(", ")));
    };
    let mut values: Vec<u64> = if elapsed {
        spans.windows(2).map(|w| w[1].start.saturating_sub(w[0].start)).collect()
    } else {
        spans.iter().map(|r| r.end - r.start).collect()
    };
    if values.is_empty() {
        return Err(format!("`{name}` ran only once: there is no time between two starts"));
    }
    values.sort_unstable();
    let (low, high) = (values[0], values[values.len() - 1]);
    const BUCKETS: usize = 12;
    let step = ((high - low) as f64 / BUCKETS as f64).max(1.0);
    let mut counts = [0usize; BUCKETS];
    for v in &values {
        counts[(((*v - low) as f64 / step) as usize).min(BUCKETS - 1)] += 1;
    }
    let most = counts.iter().copied().max().unwrap_or(1).max(1);
    let what = if elapsed { "time between two starts" } else { "execution time" };
    let mean = values.iter().sum::<u64>() as f64 / values.len() as f64;
    let mut out = format!(
        "{name}: {what}, {} values, average {}, from {} to {}\n",
        values.len(),
        human(mean),
        human(low as f64),
        human(high as f64)
    );
    let mut lines = Vec::new();
    for (index, count) in counts.iter().enumerate() {
        let from = low as f64 + step * index as f64;
        let bar = "█".repeat((count * 40).div_ceil(most).min(40));
        lines.push(vec![format!("{} -", human(from)), human(from + step), count.to_string(), bar]);
    }
    out.push_str(&table(&lines));
    Ok(out)
}
