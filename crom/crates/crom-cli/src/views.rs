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

//! What the commands that look at the system say with `--json` (D-107): the same as their
//! text, for programs. Every answer has `"version"` ([`crate::json::VERSION`]).

use crate::json::Value;
use crate::monitor::View;
use crom::Domain;
use crom_core::endpoint::Direction;
use std::collections::{BTreeMap, BTreeSet};

fn texts(items: impl IntoIterator<Item = String>) -> Value {
    Value::List(items.into_iter().map(Value::Str).collect())
}

/// `crom topic list --json`: every topic and its types.
pub fn topic_list(domain: &Domain) -> Result<Value, String> {
    let mut topics: BTreeMap<String, BTreeSet<String>> = crate::monitor::outside_topics(&View::take(domain)?);
    for r in crate::topic_records(domain)? {
        topics.entry(r.topic).or_default().insert(r.ros_type);
    }
    topics.retain(|topic, _| !crate::monitor::hidden(topic));
    let list = topics
        .into_iter()
        .map(|(name, types)| Value::obj(vec![("name", Value::Str(name)), ("types", texts(types))]))
        .collect();
    Ok(Value::answer(vec![("topics", Value::List(list))]))
}

/// `crom topic info <topic> --json`: its type, and who writes and reads it here.
pub fn topic_info(domain: &Domain, topic: &str) -> Result<Value, String> {
    let all: Vec<_> = crate::topic_records(domain)?.into_iter().filter(|r| r.topic == topic).collect();
    if all.is_empty() {
        return Err(format!("no component of this domain declares '{topic}'"));
    }
    let types: BTreeSet<String> = all.iter().map(|r| r.ros_type.clone()).collect();
    let refused = crate::refused_by(domain, topic);
    let side = |direction: Direction| {
        Value::List(
            all.iter()
                .filter(|r| r.direction == direction)
                .map(|r| {
                    Value::obj(vec![
                        (
                            "node",
                            Value::Str(
                                crom_core::names::node_fqn(&r.namespace, &r.node).unwrap_or_else(|_| r.node.clone()),
                            ),
                        ),
                        ("pid", Value::Int(i64::from(r.pid))),
                        ("capacity", Value::Int(i64::try_from(r.capacity).unwrap_or(i64::MAX))),
                        ("fixed", Value::Bool(r.fixed)),
                        ("grown", Value::Int(i64::from(r.grown))),
                        ("reliable", Value::Bool(r.reliable)),
                        ("transient_local", Value::Bool(r.transient_local)),
                        ("depth", Value::Int(i64::from(r.depth))),
                        ("integrity", Value::Bool(r.integrity)),
                        ("refused", Value::Int(i64::try_from(*refused.get(&r.pid).unwrap_or(&0)).unwrap_or(i64::MAX))),
                    ])
                })
                .collect(),
        )
    };
    Ok(Value::answer(vec![
        ("topic", Value::Str(topic.to_string())),
        ("types", texts(types)),
        ("type_hash", Value::Str(all[0].type_hash.to_string())),
        ("publishers", side(Direction::Publisher)),
        ("subscribers", side(Direction::Subscription)),
    ]))
}

/// `crom graph --json`: the connections, as the table says them.
pub fn graph(view: &View) -> Value {
    let list = crate::monitor::connections(view)
        .into_iter()
        .map(|(from, topic, to, via)| {
            Value::obj(vec![
                ("from", Value::Str(from)),
                ("topic", Value::Str(topic)),
                ("to", Value::Str(to)),
                ("via", Value::Str(via)),
            ])
        })
        .collect();
    Value::answer(vec![("daemon", Value::Bool(view.outside.is_some())), ("connections", Value::List(list))])
}

/// `crom clock --json`: what time it is in the domain, and who says so.
pub fn clock(domain: &Domain) -> Result<Value, String> {
    let clock = crom::Clock::of(domain).map_err(|e| e.to_string())?;
    let (state, now) = (clock.state(), clock.now().nanos());
    let said = match crom_shm::FileLock::is_held(&domain.daemon_lock()) {
        Ok(true) => std::fs::read_to_string(domain.daemon_clock()).ok(),
        _ => None,
    };
    let lines: Vec<String> = said.as_deref().unwrap_or("").lines().map(str::to_string).collect();
    let common = lines.iter().find_map(|l| l.strip_prefix("common ")).map(str::to_string);
    let outside = lines.iter().filter_map(|l| l.strip_prefix("outside ")).map(str::to_string);
    Ok(Value::answer(vec![
        ("source", Value::Str(state.source.name().to_string())),
        ("now_ns", Value::Int(now)),
        ("pace", Value::Num(state.pace)),
        ("resets", Value::Int(i64::from(state.epoch))),
        ("daemon", Value::maybe(said.as_ref().map(|_| lines.first().map_or("running", |l| l.trim())))),
        ("common", Value::maybe(common.as_deref())),
        ("outside", texts(outside)),
    ]))
}

fn state_of(code: u64) -> Value {
    Value::Str(crom::State::from_code(code).map_or("unknown", crom::State::name).to_string())
}

/// `crom lifecycle list --json`: every component that runs cycles, and where it is.
pub fn lifecycle_list(view: &View) -> Value {
    let mut cycles: Vec<_> = view.cycles.iter().collect();
    cycles.sort_by(|a, b| (&a.name, a.pid).cmp(&(&b.name, b.pid)));
    let list = cycles
        .into_iter()
        .map(|i| {
            Value::obj(vec![
                ("node", Value::Str(i.name.clone())),
                ("pid", Value::Int(i64::from(i.pid))),
                ("state", state_of(i.status.lifecycle)),
            ])
        })
        .collect();
    Value::answer(vec![("components", Value::List(list))])
}

/// `crom lifecycle get <component> --json`.
pub fn lifecycle_get(view: &View, node: &str) -> Result<Value, String> {
    let state = crate::monitor::lifecycle_get(view, node)?;
    Ok(Value::answer(vec![("node", Value::Str(node.to_string())), ("state", Value::Str(state))]))
}

fn status(s: &crom::modes::Status) -> Value {
    Value::obj(vec![
        ("number", Value::Int(i64::try_from(s.number).unwrap_or(i64::MAX))),
        ("asked", Value::Str(s.asked.clone())),
        ("reached", Value::maybe(s.reached.as_deref())),
        ("phase", Value::Str(s.phase.word().to_string())),
        ("cause", Value::Str(s.cause.clone())),
        ("missing", texts(s.missing.clone())),
    ])
}

fn table(t: &crom::modes::Table) -> Value {
    let modes = t
        .modes
        .iter()
        .map(|m| {
            Value::obj(vec![
                ("name", Value::Str(m.name.clone())),
                ("active", texts(m.active.clone())),
                (
                    "parameters",
                    Value::List(
                        m.parameters
                            .iter()
                            .map(|(c, p, v)| {
                                Value::obj(vec![
                                    ("component", Value::Str(c.clone())),
                                    ("name", Value::Str(p.clone())),
                                    ("value", Value::Str(v.clone())),
                                ])
                            })
                            .collect(),
                    ),
                ),
            ])
        })
        .collect();
    let rules = t
        .rules
        .iter()
        .map(|r| Value::obj(vec![("when", Value::Str(r.describe())), ("go", Value::Str(r.go.clone()))]))
        .collect();
    Value::obj(vec![
        ("modes", Value::List(modes)),
        ("initial", Value::Str(t.initial.clone())),
        ("safe", Value::Str(t.safe.clone())),
        ("within_ms", Value::Int(i64::try_from(t.within.as_millis()).unwrap_or(i64::MAX))),
        ("rules", Value::List(rules)),
    ])
}

fn event(e: &crom::modes::Event) -> Value {
    Value::obj(vec![
        ("wall_ns", Value::Int(e.wall_ns)),
        ("domain_ns", Value::Int(e.domain_ns)),
        ("from", Value::maybe(e.from.as_deref())),
        ("to", Value::Str(e.to.clone())),
        ("cause", Value::Str(e.cause.clone())),
        ("phase", Value::Str(e.phase.word().to_string())),
        ("took_ms", Value::Num(e.took.as_secs_f64() * 1e3)),
        ("detail", texts(e.detail.clone())),
    ])
}

/// `crom mode --json` and `crom mode log --json`: the modes of each machine that has them
/// (this one, or through the daemons), what its daemon says, and its history if `log`.
pub fn modes(domain: &Domain, machine: Option<&str>, log: bool) -> Result<Value, String> {
    let host = crom::remote::machine_label(None);
    let here = if machine.is_none() { crom::modes::Look::here(domain, &host, log) } else { None };
    let looks = match here {
        Some(look) => vec![look],
        None => crom::remote::modes(domain, machine, log)?,
    };
    let list = looks
        .iter()
        .map(|l| {
            let mut fields = vec![
                ("machine", Value::Str(l.host.clone())),
                ("table", table(&l.table)),
                ("status", l.status.as_ref().map_or(Value::Null, status)),
            ];
            if log {
                fields.push(("log", Value::List(l.log.iter().map(event).collect())));
            }
            Value::obj(fields)
        })
        .collect();
    Ok(Value::answer(vec![("machines", Value::List(list))]))
}

/// `crom check --json`: what it found, and whether the system fits together.
pub fn check(request: &crate::check::Request) -> Result<(Value, usize), String> {
    let default = std::path::PathBuf::from(crate::deploy::system::FILE);
    let file = request.file.clone().unwrap_or_else(|| default.clone());
    let system = if request.file.is_some() || default.exists() { Some(crate::deploy::load(&file)?) } else { None };
    if system.is_none() && request.descriptions.is_empty() {
        return Err(format!("check: no {} here, and no descriptions", crate::deploy::system::FILE));
    }
    let (_, errors, setup) = crate::check::checked(system.as_ref(), &file, &request.descriptions, request.timeout)?;
    let findings: Vec<Value> = crate::check::check(&setup)
        .into_iter()
        .map(|f| {
            let level = if f.level == crate::check::Level::Error { "error" } else { "warning" };
            Value::obj(vec![("level", Value::Str(level.into())), ("text", Value::Str(f.text))])
        })
        .collect();
    let components = setup.components.iter().map(|c| Value::Str(c.fqn.clone())).collect();
    Ok((
        Value::answer(vec![
            ("fits", Value::Bool(errors == 0)),
            ("errors", Value::Int(i64::try_from(errors).unwrap_or(i64::MAX))),
            ("components", Value::List(components)),
            ("findings", Value::List(findings)),
        ]),
        errors,
    ))
}
