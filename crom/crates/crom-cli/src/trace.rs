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

use std::collections::BTreeMap;
use std::fmt::Write as _;

pub use crom::traces::{collect, span_stats, stats_json, Rec};

pub use crom_formats::trace::{from_yaets, keep_last, to_perfetto, to_yaets};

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
