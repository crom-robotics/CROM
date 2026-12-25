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

//! What `schedule:` declares, checked against what the processes declare, and made into
//! the table of each machine (D-49 (2)).

use super::{duration_text, error, warning, Component, Cycle, Finding};
use crate::deploy::system::ScheduleDecl;
use crom::schedule::{Entry, Table};
use crom::DomainTable as _;
use std::collections::BTreeMap;
use std::time::Duration;

// The component and the cycle an activity names: `/c` its main one, `/c:a` the one named a.
fn find<'a>(cs: &'a [Component], activity: &str) -> Result<(&'a Component, &'a Cycle), String> {
    let crom::names::Activity { component: fqn, cycle: name } = crom::names::Activity::parse(activity)
        .map_err(|_| format!("'{activity}' is not an activity (as /c or /c:rt)"))?;
    let c = cs.iter().find(|c| c.fqn == fqn).ok_or_else(|| format!("{fqn} is not a component here"))?;
    let cycle = match name {
        Some(name) => c.cycles.iter().find(|y| y.name() == Some(name)),
        None => {
            c.cycles.iter().find(|y| y.name().is_none()).or_else(|| c.cycles.first().filter(|_| c.cycles.len() == 1))
        }
    };
    cycle.map(|y| (c, y)).ok_or_else(|| {
        let mut names: Vec<String> = c.cycles.iter().map(|y| crom::names::Activity::name(fqn, y.name())).collect();
        names.sort();
        if names.is_empty() {
            format!("{fqn} runs no cycles")
        } else {
            format!("{activity} is not an activity of {fqn} (it has: {})", names.join(", "))
        }
    })
}

fn note(text: String) -> Finding {
    Finding::note(text)
}

/// The findings of `decl` and the table of each machine (`""` for components of no machine).
pub fn check(decl: &ScheduleDecl, cs: &[Component]) -> (Vec<Finding>, BTreeMap<String, Table>) {
    let mut out = Vec::new();
    let mut tables: BTreeMap<String, Table> = BTreeMap::new();
    for order in &decl.orders {
        let at = format!("order {}", order.name);
        let mut found = Vec::new();
        for a in &order.activities {
            match find(cs, a) {
                Ok(pair) => found.push((a, pair)),
                Err(why) => out.push(error(format!("{at}: {why}"))),
            }
        }
        if found.len() != order.activities.len() || found.is_empty() {
            continue;
        }
        // An order is of activities with a clock: one woken only by data has no period.
        if let Some((a, _)) = found.iter().find(|(_, (_, y))| y.period().is_none()) {
            out.push(error(format!(
                "{at}: {a} runs only when woken, with no clock: an order is of periodic activities"
            )));
            continue;
        }
        let per = |y: &Cycle| y.period().unwrap_or_default();
        // One machine: an order between machines is not one (each has its clock).
        let machines: Vec<&str> = found.iter().map(|(_, (c, _))| c.machine.as_deref().unwrap_or("")).collect();
        if machines.iter().any(|m| *m != machines[0]) {
            let said: Vec<String> =
                found.iter().map(|(a, (c, _))| format!("{a} on {}", c.machine.as_deref().unwrap_or("?"))).collect();
            out.push(error(format!(
                "{at}: an order is of one machine (between machines: activation by data): {}",
                said.join(", ")
            )));
            continue;
        }
        // The period: the one the file says, imposed; otherwise the one they all declare.
        let period = match order.period {
            Some(p) => {
                for (a, (_, y)) in &found {
                    if per(y) != p {
                        out.push(note(format!(
                            "{at}: {a} declares {}, runs every {} in the order",
                            duration_text(per(y)),
                            duration_text(p)
                        )));
                    }
                }
                p
            }
            None => {
                let first = per(found[0].1 .1);
                if let Some((a, (_, y))) = found.iter().find(|(_, (_, y))| per(y) != first) {
                    out.push(error(format!(
                        "{at}: {} runs every {} and {a} every {}: one period for all (or say period:)",
                        found[0].0,
                        duration_text(first),
                        duration_text(per(y))
                    )));
                    continue;
                }
                first
            }
        };
        // Each starts when the one before must have ended: the deadlines must fit.
        if let Some((a, _)) = found.iter().find(|(_, (_, y))| y.deadline().is_none()) {
            out.push(error(format!("{at}: {a} has no deadline: each place of an order starts at the end of one")));
            continue;
        }
        let total: Duration = found.iter().filter_map(|(_, (_, y))| y.deadline()).sum();
        let parts: Vec<String> = found
            .iter()
            .map(|(a, (_, y))| format!("{a} {}", y.deadline().map_or_else(String::new, duration_text)))
            .collect();
        if total > period {
            out.push(error(format!(
                "{at}: the deadlines add up to {} and the period is {}: they do not fit ({})",
                duration_text(total),
                duration_text(period),
                parts.join(" + ")
            )));
            continue;
        }
        // One that reads what a later one writes sees it a period late.
        for (i, (a, (c, _))) in found.iter().enumerate() {
            for (b, (d, _)) in &found[i + 1..] {
                let late: Vec<&String> = c
                    .ports
                    .get("inputs")
                    .into_iter()
                    .flat_map(|p| p.keys())
                    .filter(|t| d.has("outputs", t) && c.fqn != d.fqn)
                    .collect();
                if let Some(topic) = late.first() {
                    out.push(warning(format!(
                        "{at}: {a} reads {topic}, written by {b} after it: it sees the value of the period before"
                    )));
                }
            }
        }
        let machine = machines[0].to_string();
        let table = tables.entry(machine).or_default();
        let mut offset = Duration::ZERO;
        for (place, (a, (_, y))) in found.iter().enumerate() {
            table.entries.push(Entry::Order {
                name: order.name.clone(),
                place,
                activity: (*a).clone(),
                period,
                offset,
            });
            offset += y.deadline().unwrap_or_default();
        }
        out.push(note(format!("{at}: every {}, {}", duration_text(period), parts.join(" → "))));
    }
    for crate::deploy::system::Activation { activity, topic, at_most } in &decl.activation {
        let at = format!("activation of {activity}");
        let (c, _) = match find(cs, activity) {
            Ok(pair) => pair,
            Err(why) => {
                out.push(error(format!("{at}: {why}")));
                continue;
            }
        };
        if !c.has("inputs", topic) {
            out.push(error(format!("{at}: {} does not read {topic}: it would never run", c.fqn)));
            continue;
        }
        if !cs.iter().any(|w| w.has("outputs", topic)) {
            out.push(warning(format!("{at}: nobody here writes {topic} (outside?): it runs when it comes")));
        }
        let machine = c.machine.clone().unwrap_or_default();
        tables.entry(machine).or_default().entries.push(Entry::On {
            activity: activity.clone(),
            topic: topic.clone(),
            at_most: *at_most,
        });
    }
    (out, tables)
}

/// How a stage of a chain follows the one before it (its writer, for the first).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Link {
    /// Not at all: the data may just miss its picture, and wait a period.
    Unchained,
    /// The place after it in an order of other processes: it starts at its offset, at the
    /// deadline of the one before (the time table).
    TimeTable,
    /// The place after it in an order of the same process: it starts as the one before ends.
    Relay,
    /// Woken by that data.
    OnData,
}

/// How the stage `activity`, which reads `input`, follows `before` (in the same process or
/// not), given the tables.
pub fn link(
    tables: &BTreeMap<String, Table>,
    before: Option<&str>,
    same_process: bool,
    input: &str,
    activity: &str,
) -> Link {
    let of = |a: &str| tables.values().find_map(|t| t.of(a));
    match (of(activity), before.and_then(of)) {
        (Some(Entry::On { topic, .. }), _) if topic == input => Link::OnData,
        (Some(Entry::Order { name, place, .. }), Some(Entry::Order { name: before_name, place: before_place, .. }))
            if name == before_name && *place == before_place + 1 =>
        {
            if same_process {
                Link::Relay
            } else {
                Link::TimeTable
            }
        }
        _ => Link::Unchained,
    }
}

/// What `crom schedule` was asked.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Request {
    /// The table of the domain, in words.
    Show,
    /// Check the system and write the table of one machine into the domain.
    Set {
        /// The description (`crom.system.yaml` by default).
        file: Option<std::path::PathBuf>,
        /// Which machine of it, when it has several.
        machine: Option<String>,
        /// How long each process may take to describe itself.
        timeout: Duration,
    },
    /// Take the table away.
    Clear,
}

/// Reads the arguments after `schedule`.
pub fn parse(args: &[&str]) -> Result<Request, String> {
    from(&crate::grammar::read(&[&["schedule"], args].concat())?)
}

/// What `crom schedule` asks for, from what the grammar read.
pub fn from(p: &crate::grammar::Parsed<'_>) -> Result<Request, String> {
    Ok(match p.path.get(1).copied() {
        Some("clear") => Request::Clear,
        Some("set") => Request::Set {
            file: p.arg(0).map(std::path::PathBuf::from),
            machine: p.text("--machine").map(str::to_string),
            timeout: p.time("--timeout").unwrap_or(Duration::from_secs(10)),
        },
        _ => Request::Show,
    })
}

/// The table of `domain` in words.
pub fn show(table: &Table) -> String {
    if table.entries.is_empty() {
        return "no schedule: each activity runs as its code says (crom schedule set)\n".to_string();
    }
    table.entries.iter().map(|e| format!("{}  {}\n", e.activity(), e.describe())).collect()
}

/// Which table of `tables` goes to a machine: the one asked for, or the only one there is.
pub fn pick(tables: &BTreeMap<String, Table>, machine: Option<&str>) -> Result<Table, String> {
    let named: Vec<&str> = tables.keys().filter(|m| !m.is_empty()).map(String::as_str).collect();
    match machine {
        Some(m) => tables.get(m).cloned().ok_or_else(|| {
            if named.is_empty() {
                format!("nothing is scheduled on {m}")
            } else {
                format!("nothing is scheduled on {m} (scheduled on: {})", named.join(", "))
            }
        }),
        None if tables.len() <= 1 => Ok(tables.values().next().cloned().unwrap_or_default()),
        None => Err(format!(
            "activities are scheduled on several machines ({}): say which with --machine",
            named.join(", ")
        )),
    }
}

/// `crom schedule`, of `domain`.
pub fn run(request: &Request, domain: &crom::Domain) -> Result<String, String> {
    match request {
        Request::Show => Ok(show(&Table::effective(domain)?)),
        Request::Clear => {
            Table::remove(domain).map_err(|e| format!("cannot take the schedule away: {e}"))?;
            Ok("no schedule: each activity runs as its code says (from its next start)\n".to_string())
        }
        Request::Set { file, machine, timeout } => {
            let file = file.clone().unwrap_or_else(|| std::path::PathBuf::from(crate::deploy::system::FILE));
            let system = crate::deploy::load(&file)?;
            let (report, errors, setup) = super::checked(Some(&system), &file, &[], *timeout)?;
            if errors > 0 {
                return Err(format!("{report}not scheduled: the system does not fit together"));
            }
            let (_, tables) = check(&setup.schedule, &setup.components);
            let table = pick(&tables, machine.as_deref())?;
            table.write(domain).map_err(|e| format!("cannot write the schedule: {e}"))?;
            Ok(format!("{}{}(each process takes it when it starts)\n", report, show(&table)))
        }
    }
}
