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

//! `crom audit`: who did what to the running system (Aud-36, D-140).

use crate::json::Value;
use crom::audit::Entry;
use crom_core::domain::Domain;
use std::time::Duration;

/// What `crom audit` asks.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Request {
    /// How far back.
    pub since: Option<Duration>,
    /// Of another machine, read by its daemon.
    pub machine: Option<String>,
}

/// The request of a parsed command line.
pub fn from(p: &crate::grammar::Parsed<'_>) -> Result<Request, String> {
    Ok(Request { since: p.time("--since"), machine: p.text("--machine").map(str::to_string) })
}

/// The entries of the last `since` (all of them if `None`), oldest first.
pub fn answer(request: &Request, domain: &Domain) -> Result<AuditAnswer, String> {
    let mut entries = match &request.machine {
        Some(machine) => crom::remote::audit(domain, machine)?,
        None => crom::audit::entries(domain),
    };
    if let Some(since) = request.since {
        let after = crom_shm::system_now_ns().saturating_sub(i64::try_from(since.as_nanos()).unwrap_or(i64::MAX));
        entries.retain(|e| e.wall_ns >= after);
    }
    Ok(AuditAnswer(entries))
}

/// What `crom audit` says.
pub struct AuditAnswer(pub Vec<Entry>);

/// One entry as a line: `<time>  <op> <target> (<detail>): <result>; by <who>[ for <actor>]`.
pub fn line(e: &Entry) -> String {
    let actor = e.actor.as_ref().map_or_else(String::new, |a| format!(" for {a}"));
    let detail = if e.detail.is_empty() { String::new() } else { format!(" ({})", e.detail) };
    format!(
        "{}  {} {}{detail}: {}; by {}{actor}\n",
        crom_core::time::log_stamp(e.wall_ns),
        e.op,
        e.target,
        e.result,
        e.by
    )
}

impl crate::views::Answer for AuditAnswer {
    fn shape(&self) -> &'static crate::shape::Shape {
        &crate::shape::AUDIT
    }

    fn text(&self) -> String {
        if self.0.is_empty() {
            return "nothing was changed in this domain (or not since then)\n".into();
        }
        self.0.iter().map(line).collect()
    }

    fn json(&self) -> Value {
        let entry = |e: &Entry| {
            Value::obj(vec![
                ("wall_ns", Value::Int(e.wall_ns)),
                ("domain_ns", Value::Int(e.domain_ns)),
                ("pid", Value::Int(i64::from(e.pid))),
                ("op", Value::Str(e.op.clone())),
                ("target", Value::Str(e.target.clone())),
                ("detail", Value::Str(e.detail.clone())),
                ("result", Value::Str(e.result.clone())),
                ("by", Value::Str(e.by.clone())),
                ("actor", e.actor.clone().map_or(Value::Null, Value::Str)),
            ])
        };
        Value::answer(vec![("entries", Value::List(self.0.iter().map(entry).collect()))])
    }
}
