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

//! What the domain kept: who changed what (`crom audit`), the modes and their changes
//! (`crom mode`), and the black box (`crom blackbox`). Each gathered once into an
//! [`Answer`], said as text by the commands and as JSON to any tool (D-125, D-149).

use crate::blackbox::{disk, Entry, Kind, Record, Ring};
use crate::modes::{Look, ModeEvent, ModeStatus, Phase, Table};
use crate::system::answers::Answer;
use crate::system::json::Value;
use crate::system::shape::{self, Shape};
use crate::Domain;
use std::path::{Path, PathBuf};
use std::time::Duration;

/// `crom audit`: who did what to the running system, oldest first (Aud-36, D-140).
pub struct AuditAnswer(pub Vec<crate::audit::Entry>);

impl AuditAnswer {
    /// The entries of the last `since` (all if `None`); of `machine`, through its daemon.
    pub fn take(domain: &Domain, machine: Option<&str>, since: Option<Duration>) -> Result<AuditAnswer, String> {
        let mut entries = match machine {
            Some(machine) => crate::remote::audit(domain, machine)?,
            None => crate::audit::entries(domain),
        };
        if let Some(since) = since {
            let after = crom_shm::system_now_ns().saturating_sub(crom_shm::signed_ns_of(since));
            entries.retain(|e| e.wall_ns >= after);
        }
        Ok(AuditAnswer(entries))
    }
}

/// One entry as a line: `<time>  <op> <target> (<detail>): <result>; by <who>[ for <actor>]`.
pub fn audit_line(e: &crate::audit::Entry) -> String {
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

impl Answer for AuditAnswer {
    fn shape(&self) -> &'static Shape {
        &shape::AUDIT
    }

    fn text(&self) -> String {
        if self.0.is_empty() {
            return "nothing was changed in this domain (or not since then)\n".into();
        }
        self.0.iter().map(audit_line).collect()
    }

    fn json(&self) -> Value {
        let entry = |e: &crate::audit::Entry| {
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

/// `crom mode` and `crom mode log`: the modes of each machine that has them (this one, or
/// through the daemons), what its daemon says, and its changes when asked for.
pub struct ModesAnswer {
    /// The machines and their modes.
    pub looks: Vec<Look>,
    /// They are this machine's.
    pub local: bool,
    /// A daemon serves this domain.
    pub daemon: bool,
    /// The changes are asked for.
    pub log: bool,
}

impl ModesAnswer {
    /// The modes of `machine`, or of this machine if it has them and none is named, or of
    /// every machine that has; with the last 20 changes (all with `Some(true)`) when `log`
    /// is said.
    pub fn take(domain: &Domain, machine: Option<&str>, log: Option<bool>) -> Result<ModesAnswer, String> {
        let host = crate::remote::machine_label(None);
        let here = if machine.is_none() { Look::here(domain, &host, log.is_some()) } else { None };
        let local = here.is_some();
        let mut looks = match (here, machine) {
            (Some(look), _) => vec![look],
            (None, Some(_)) => crate::remote::modes(domain, machine, log.is_some())?,
            // None here: what other machines have, if they can be asked.
            (None, None) => crate::remote::modes(domain, None, log.is_some())
                .map_err(|why| format!("no modes in this domain here (crom mode load); nor elsewhere: {why}"))?,
        };
        if looks.is_empty() {
            return Err(match machine {
                Some(m) => format!("{m} has no modes"),
                None => "no modes in this domain, here or on another machine (crom mode load)".into(),
            });
        }
        if log == Some(false) {
            for l in &mut looks {
                let skip = l.log.len().saturating_sub(20);
                l.log.drain(..skip);
            }
        }
        Ok(ModesAnswer { looks, local, daemon: crate::daemon::held(domain), log: log.is_some() })
    }
}

impl Answer for ModesAnswer {
    fn shape(&self) -> &'static Shape {
        &shape::MODE
    }

    fn text(&self) -> String {
        let mut out = String::new();
        for l in &self.looks {
            if !self.local {
                out.push_str(&format!("{}:\n", l.host));
            }
            if !self.log {
                out.push_str(&modes_text(&l.table, l.status.as_ref(), self.daemon || !self.local));
            } else if l.log.is_empty() && self.local {
                out.push_str("no changes of mode yet\n");
            } else {
                out.extend(l.log.iter().map(mode_event_line));
            }
        }
        out
    }

    fn json(&self) -> Value {
        crate::system::answers::modes_json(&self.looks, self.log)
    }
}

/// The modes, the one it is in, and how the last change went.
pub fn modes_text(table: &Table, status: Option<&ModeStatus>, daemon: bool) -> String {
    let mut out = String::new();
    if let Some(s) = status {
        let line = match (s.phase, &s.reached) {
            (Phase::Reached, _) => format!("mode: {} ({})\n", s.asked, s.cause),
            (Phase::Changing, Some(r)) => format!("mode: {r}, changing to {} ({})\n", s.asked, s.cause),
            (Phase::Changing, None) => format!("mode: changing to {} ({})\n", s.asked, s.cause),
            (Phase::Failed, r) => {
                format!("mode: {} failed ({}); in {}\n", s.asked, s.cause, r.as_deref().unwrap_or("no mode"))
            }
        };
        out.push_str(&line);
        for m in &s.missing {
            out.push_str(&format!("  {m}\n"));
        }
        for u in &s.unknown {
            out.push_str(&format!("  unknown: {u}\n"));
        }
    } else if daemon {
        out.push_str("mode: none yet (cromd has not taken the modes)\n");
    }
    let current = status.and_then(|s| s.reached.as_deref());
    for (i, m) in table.modes.iter().enumerate() {
        let mark = if current == Some(m.name.as_str()) { "*" } else { " " };
        let mut tags = Vec::new();
        if m.name == table.initial {
            tags.push("initial");
        }
        if m.name == table.safe {
            tags.push("safe");
        }
        let tags = if tags.is_empty() { String::new() } else { format!(" ({})", tags.join(", ")) };
        out.push_str(&format!("{mark} {}. {}{tags}: {}\n", i + 1, m.name, m.active.join(", ")));
        for (c, p, v) in &m.parameters {
            out.push_str(&format!("      {c} {p}={v}\n"));
        }
        if let Some(fallback) = &m.fallback {
            out.push_str(&format!("      failing, to {fallback}\n"));
        }
    }
    for rule in &table.rules {
        out.push_str(&format!("  when {} -> {}\n", rule.describe(), rule.go));
    }
    if !table.settle.is_zero() {
        out.push_str(&format!("  rules wait {} after a change\n", crate::describe::duration_text(table.settle)));
    }
    if !table.rules.is_empty() {
        let what = match table.on_unknown {
            crate::modes::OnUnknown::Keep => "the mode is kept, and said",
            crate::modes::OnUnknown::Act => "the rule acts as if it held",
        };
        out.push_str(&format!("  a rule whose input cannot be read: {what}\n"));
    }
    out
}

/// One change of the history in words.
pub fn mode_event_line(e: &ModeEvent) -> String {
    let took = e.took.as_secs_f64() * 1e3;
    let mut line = format!(
        "{}  {} -> {}  {}  {} in {took:.0} ms\n",
        crom_core::time::date_text(e.wall_ns),
        e.from.as_deref().unwrap_or("(none)"),
        e.to,
        e.cause,
        e.phase.word()
    );
    for d in &e.detail {
        line.push_str(&format!("    {d}\n"));
    }
    line
}

/// What `crom blackbox`, `incidents` and `show` say, gathered once (D-109).
pub enum BoxAnswer {
    /// The events of the last `since`, and whether the box is on.
    Events {
        /// Whether it is on.
        on: bool,
        /// Where it keeps.
        dir: PathBuf,
        /// How far back.
        since: Duration,
        /// What it kept.
        entries: Vec<Entry>,
    },
    /// The incidents kept: each file and its records.
    Incidents(Vec<(PathBuf, Vec<Record>)>),
    /// What one incident holds.
    Incident(Vec<Entry>),
}

impl BoxAnswer {
    /// The events of the last `since`: on disk, then what the ring holds that is not yet.
    pub fn events(domain: &Domain, since: Duration) -> BoxAnswer {
        let from = crom_shm::system_now_ns().saturating_sub(crom_shm::signed_ns_of(since));
        let mut entries: Vec<Entry> =
            crate::blackbox::records(domain).iter().map(Entry::of).filter(|e| e.wall_ns >= from).collect();
        entries.sort_by_key(|e| (e.wall_ns, e.mono_ns));
        BoxAnswer::Events { on: box_on(domain), dir: disk::dir(domain), since, entries }
    }

    /// The incidents kept in the box of `domain`.
    pub fn incidents(domain: &Domain) -> BoxAnswer {
        BoxAnswer::Incidents(
            disk::incidents(&disk::dir(domain))
                .into_iter()
                .map(|p| {
                    let records = std::fs::read(&p).map(|b| disk::decode(&b)).unwrap_or_default();
                    (p, records)
                })
                .collect(),
        )
    }

    /// What the incident `file` holds.
    pub fn incident_file(file: &Path) -> Result<BoxAnswer, String> {
        let bytes = std::fs::read(file).map_err(|e| format!("{}: {e}", file.display()))?;
        Ok(BoxAnswer::Incident(disk::decode(&bytes).iter().map(Entry::of).collect()))
    }

    /// What the incident `name` of the box of `domain` holds: a name of the list (or its
    /// start), never a path, so a tool that passes on what it is given reads only the box.
    pub fn incident(domain: &Domain, name: &str) -> Result<BoxAnswer, String> {
        Self::incident_file(&incident_named(domain, name)?)
    }
}

/// Whether the black box of `domain` is on now (declared, or a ring a process opened).
pub fn box_on(domain: &Domain) -> bool {
    domain.blackbox_settings().exists() || Ring::exists(domain)
}

/// The file of the incident `name` (or the first that starts so) in the box of `domain`.
pub fn incident_named(domain: &Domain, name: &str) -> Result<PathBuf, String> {
    let dir = disk::dir(domain);
    let bad = name.is_empty() || name.contains('/') || name == "." || name == "..";
    disk::incidents(&dir)
        .into_iter()
        .find(|p| {
            !bad && p.file_name().is_some_and(|f| f.to_string_lossy() == name || f.to_string_lossy().starts_with(name))
        })
        .ok_or(format!("no incident '{name}' in {} (crom blackbox incidents)", dir.join("incidents").display()))
}

/// One event in words: `<date time> [LEVEL] [who] <kind>: <text>`.
pub fn box_line(e: &Entry) -> String {
    let kind = e.kind.map_or("?", Kind::word);
    format!("{}  [{}] [{}] {kind}: {}\n", crom_core::time::log_stamp(e.wall_ns), e.level.name(), e.source, e.text)
}

fn box_entry(e: &Entry) -> Value {
    Value::obj(vec![
        ("wall_ns", Value::Int(e.wall_ns)),
        ("domain_ns", Value::Int(e.domain_ns)),
        ("mono_ns", Value::Int(i64::try_from(e.mono_ns).unwrap_or(i64::MAX))),
        ("kind", Value::Str(e.kind.map_or("?", Kind::word).into())),
        ("level", Value::Str(e.level.name().into())),
        ("pid", Value::Int(i64::from(e.pid))),
        ("source", Value::Str(e.source.clone())),
        ("text", Value::Str(e.text.clone())),
    ])
}

fn incident_line(p: &Path, records: &[Record]) -> String {
    let name = p.file_name().unwrap_or_default().to_string_lossy().into_owned();
    // What made it: the gravest event of the cause it is named after, the last of them.
    let cause = name.rsplit_once('-').map_or("", |(_, c)| c.trim_end_matches(".crombox"));
    let what = records
        .iter()
        .map(Entry::of)
        .filter(|e| e.kind.map_or("?", Kind::word) == cause && crate::blackbox::makes_incident(e.kind, e.level))
        .map(|e| format!("[{}] {}: {}", e.level.name(), e.source, e.text))
        .next()
        .unwrap_or_default();
    format!("{name}  {} events  {what}\n", records.len())
}

impl Answer for BoxAnswer {
    fn shape(&self) -> &'static Shape {
        match self {
            BoxAnswer::Events { .. } => &shape::BLACKBOX,
            BoxAnswer::Incidents(_) => &shape::BLACKBOX_INCIDENTS,
            BoxAnswer::Incident(_) => &shape::BLACKBOX_SHOW,
        }
    }

    fn text(&self) -> String {
        match self {
            BoxAnswer::Events { on: _, entries, .. } if !entries.is_empty() => entries.iter().map(box_line).collect(),
            BoxAnswer::Events { on: true, since, .. } => {
                format!("nothing in the black box in the last {}\n", crom_core::units::duration_text(*since))
            }
            BoxAnswer::Events { .. } => {
                "the black box is off (crom blackbox on, or blackbox: in the system file)\n".into()
            }
            BoxAnswer::Incidents(found) if found.is_empty() => "no incidents kept\n".into(),
            BoxAnswer::Incidents(found) => found.iter().map(|(p, records)| incident_line(p, records)).collect(),
            BoxAnswer::Incident(entries) => entries.iter().map(box_line).collect(),
        }
    }

    fn json(&self) -> Value {
        match self {
            BoxAnswer::Events { on, dir, entries, .. } => Value::answer(vec![
                ("on", Value::Bool(*on)),
                ("dir", Value::Str(dir.display().to_string())),
                ("events", Value::List(entries.iter().map(box_entry).collect())),
            ]),
            BoxAnswer::Incidents(found) => Value::answer(vec![(
                "incidents",
                Value::List(
                    found
                        .iter()
                        .map(|(p, records)| {
                            Value::obj(vec![
                                ("name", Value::Str(p.file_name().unwrap_or_default().to_string_lossy().into_owned())),
                                ("path", Value::Str(p.display().to_string())),
                                ("events", Value::Int(i64::try_from(records.len()).unwrap_or(i64::MAX))),
                            ])
                        })
                        .collect(),
                ),
            )]),
            BoxAnswer::Incident(entries) => {
                Value::answer(vec![("events", Value::List(entries.iter().map(box_entry).collect()))])
            }
        }
    }
}
