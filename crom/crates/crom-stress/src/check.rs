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

//! The invariants of what was written and read, from what the workers wrote.

use crate::fleet::Scn;
use crate::jsonl::{as_u64, int, list_of, str_of, u64_of, Value};
use std::collections::HashMap;

/// What every reader of a scenario saw, added up.
#[derive(Debug, Default)]
pub struct Reads {
    /// Messages read.
    pub got: u64,
    /// Messages skipped (latest-only reads may skip).
    pub gaps: u64,
    /// Torn or corrupt messages.
    pub bad: u64,
    /// Messages out of order or repeated.
    pub order: u64,
    /// Messages of another topic.
    pub wrong: u64,
    /// Messages that should have been refused.
    pub refused_seen: u64,
    /// Errors of reading, other than a place refused.
    pub errors: u64,
    /// Places refused (a writer with every place taken).
    pub crowded: u64,
    /// Last messages not seen.
    pub missing: Vec<String>,
    /// Last messages seen that are not the last one written.
    pub mismatched: Vec<String>,
    /// The first of each kind of failure, with who saw it.
    pub first: Vec<String>,
    /// Readers that left no summary.
    pub silent: Vec<String>,
    /// The largest message read per topic id.
    pub max_size: HashMap<u64, u64>,
    /// Messages the core counted lost (D-171), and what the drains said of them.
    pub lost: u64,
    /// Inputs whose losses do not add up: a drain that said more than the core counted, a
    /// latest value that counted a loss.
    pub unsaid: Vec<String>,
    /// Per input that drains, by topic id: (what it skipped, what the core counted lost).
    pub drained: Vec<(u64, u64, u64)>,
}

// The summary of a worker: at `done`, or when it exits.
fn summary(scn: &Scn, i: usize) -> Option<Value> {
    scn.event(i, "summary").or_else(|| scn.event(i, "final"))
}

/// The last message written per (writer id, topic id), by the writers that said.
pub fn finals(scn: &Scn, writers: &[usize]) -> HashMap<(u64, u64), u64> {
    let mut out = HashMap::new();
    for &i in writers {
        let Some(s) = summary(scn, i) else { continue };
        let id = u64_of(&s, "id");
        for o in list_of(&s, "outs") {
            out.insert((id, u64_of(o, "tid")), u64_of(o, "seq"));
        }
    }
    out
}

/// What `readers` saw, checked against what `writers` wrote last.
pub fn reads(scn: &Scn, readers: &[usize], writers: &[usize]) -> Reads {
    let last = finals(scn, writers);
    let mut r = Reads::default();
    for &i in readers {
        let name = scn.procs[i].name.clone();
        let Some(s) = summary(scn, i) else {
            r.silent.push(name);
            continue;
        };
        for m in list_of(&s, "missing_finals") {
            if let Some([t, w]) = m.as_list() {
                r.missing.push(format!("{name}: topic {} writer {}", as_u64(t), as_u64(w)));
            }
        }
        for input in list_of(&s, "ins") {
            let tid = u64_of(input, "tid");
            r.got += u64_of(input, "got");
            r.gaps += u64_of(input, "gaps");
            // A loss is never silent (D-171): a drain says no more than the core counted (a
            // loss is said with the next message of its writer), a latest value loses nothing.
            let (lost, said) = (u64_of(input, "lost"), u64_of(input, "said_lost"));
            r.lost += lost;
            let drain = matches!(input.get("drain"), Some(Value::Bool(true)));
            if (drain && said > lost) || (!drain && lost > 0) {
                r.unsaid.push(format!("{name} topic {tid}: {lost} lost, {said} said"));
            }
            if drain {
                r.drained.push((tid, u64_of(input, "gaps"), lost));
            }
            let bad: u64 = match input.get("bad") {
                Some(Value::Obj(kinds)) => kinds.iter().map(|(_, v)| as_u64(v)).sum(),
                _ => 0,
            };
            r.bad += bad;
            if bad > 0 {
                r.first.push(format!("{name} topic {tid}: {}", str_of(input, "first_bad")));
            }
            let order = u64_of(input, "dup") + u64_of(input, "back");
            r.order += order;
            if order > 0 {
                r.first.push(format!(
                    "{name} topic {tid}: {} repeated, {} back",
                    u64_of(input, "dup"),
                    u64_of(input, "back")
                ));
            }
            r.wrong += u64_of(input, "wrong_topic");
            r.refused_seen += u64_of(input, "refused_seen");
            r.errors += u64_of(input, "errors");
            r.crowded += u64_of(input, "crowded");
            if u64_of(input, "errors") > 0 {
                r.first.push(format!("{name} topic {tid}: {}", str_of(input, "first_error")));
            }
            let size = r.max_size.entry(tid).or_insert(0);
            *size = (*size).max(u64_of(input, "max_size"));
            for f in list_of(input, "finals") {
                if let Some([w, seq]) = f.as_list() {
                    let (w, seq) = (as_u64(w), as_u64(seq));
                    if let Some(&written) = last.get(&(w, tid)) {
                        if written != seq {
                            r.mismatched.push(format!("{name}: topic {tid} writer {w} read {seq} of {written}"));
                        }
                    }
                }
            }
        }
    }
    r
}

/// The invariants of reading, recorded in `scn`; `finals` says whether every reader must
/// have seen the last message of its writers.
pub fn judge_reads(scn: &mut Scn, r: &Reads, finals: bool) {
    let first = |r: &Reads| r.first.iter().take(4).cloned().collect::<Vec<_>>().join("; ");
    scn.check("no torn or corrupt message read", r.bad == 0, format!("{} read, {} bad {}", r.got, r.bad, first(r)));
    scn.check("sequences strictly increase per writer and topic", r.order == 0, format!("{} out of order", r.order));
    scn.check("no message read on another topic", r.wrong == 0, format!("{}", r.wrong));
    scn.check("no refused message ever read", r.refused_seen == 0, format!("{}", r.refused_seen));
    scn.check("no error reading", r.errors == 0, format!("{} errors {}", r.errors, first(r)));
    scn.check("every reader left its summary", r.silent.is_empty(), r.silent.join(", "));
    scn.check(
        "what the core counted lost, the drains said, and a latest value lost nothing",
        r.unsaid.is_empty(),
        r.unsaid.iter().take(4).cloned().collect::<Vec<_>>().join("; "),
    );
    if finals {
        let mut detail = r.missing.iter().take(6).cloned().collect::<Vec<_>>();
        detail.extend(r.mismatched.iter().take(6).cloned());
        scn.check(
            "every reader saw the last message of its writers",
            r.missing.is_empty() && r.mismatched.is_empty(),
            if detail.is_empty() {
                "all seen".to_string()
            } else {
                format!("{} missing, {} not the last: {}", r.missing.len(), r.mismatched.len(), detail.join("; "))
            },
        );
    }
    scn.metric("messages_read", int(r.got));
    scn.metric("messages_skipped_latest_only", int(r.gaps));
    scn.metric("messages_lost_in_histories", int(r.lost));
}

/// On the topics `tids`, whose writers live all along and keep a history: what each drain
/// skipped is exactly what the core counted lost (D-171).
pub fn judge_history_losses(scn: &mut Scn, r: &Reads, tids: &[u64]) {
    let off: Vec<String> = r
        .drained
        .iter()
        .filter(|(tid, gaps, lost)| tids.contains(tid) && gaps != lost)
        .map(|(tid, gaps, lost)| format!("topic {tid}: {gaps} skipped, {lost} counted"))
        .collect();
    scn.check(
        "what a drain skipped of a writer with history is what the core counted lost",
        off.is_empty(),
        off.join("; "),
    );
}

/// Writes that failed, by the writers that said; with the slowest write.
pub fn judge_writes(scn: &mut Scn, writers: &[usize]) -> u64 {
    let (mut errors, mut first, mut written, mut slowest) = (0u64, String::new(), 0u64, 0u64);
    for &i in writers {
        let Some(s) = summary(scn, i) else { continue };
        for o in list_of(&s, "outs") {
            errors += u64_of(o, "errors");
            written += u64_of(o, "written");
            slowest = slowest.max(u64_of(o, "max_set_us"));
            if first.is_empty() && u64_of(o, "errors") > 0 {
                first = format!("{}: {}", scn.procs[i].name, str_of(o, "first_error"));
            }
        }
    }
    scn.check("every write succeeded", errors == 0, format!("{written} written, {errors} failed {first}"));
    scn.metric("messages_written", int(written));
    scn.metric("slowest_write_us", int(slowest));
    slowest
}
