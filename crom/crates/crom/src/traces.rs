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
