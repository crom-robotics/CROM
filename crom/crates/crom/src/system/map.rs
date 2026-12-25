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

//! The map of a system: a box per component or node, a link per connection, each with how
//! it is doing. Made from the same views `ps`, `top` and `why` read. `crom graph` draws it in
//! the terminal, `crom graph --json` says it (D-149), and Crom Manager draws it in a browser:
//! one judgement of health, in the core (D-88).

use crate::picture::Direction;
use crate::system::monitor::{self, is_gateway, CycleRow, LocalSlot, View, NOBODY};
use crate::system::GraphKind;
use crate::system::{service_part, ServicePart};
use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};

/// How something is doing, from best to worst; `Outside` is what the machine cannot judge.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Health {
    /// Working as it should.
    Ok,
    /// Nothing moves: not wrong in itself.
    Idle,
    /// A ROS 2 node or another machine: seen, not measured.
    Outside,
    /// Something to look at: held, late, not active, a reader behind, old data.
    Warn,
    /// Something is wrong: dead, stalled, without a writer, types that do not match.
    Bad,
}

/// What a box stands for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoxKind {
    /// A CROM component of this machine.
    Component,
    /// A ROS 2 node, through the daemon.
    Ros2,
    /// A component of another CROM system.
    OtherCrom,
    /// Nobody: the missing end of a connection.
    Nobody,
}

/// A box of the map.
#[derive(Debug, Clone, PartialEq)]
pub struct NodeBox {
    /// Its name, unique in the map.
    pub id: String,
    /// What it is.
    pub kind: BoxKind,
    /// What is written inside: the name first.
    pub lines: Vec<String>,
    /// How it is doing.
    pub health: Health,
    /// What the detail pane says of it.
    pub detail: Vec<String>,
}

/// What a link carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum LinkKind {
    /// Data from a writer to a reader.
    Topic,
    /// Requests from a client to a server, and their answers.
    Service,
    /// Goals from a client to a server, and their news and results.
    Action,
}

/// A link of the map, from `from` to `to` (writer to reader, client to server).
#[derive(Debug, Clone, PartialEq)]
pub struct Link {
    /// What it carries.
    pub kind: LinkKind,
    /// The topic, service or action.
    pub name: String,
    /// The box it leaves.
    pub from: String,
    /// The box it reaches.
    pub to: String,
    /// How it is doing.
    pub health: Health,
    /// Messages per second in its direction (data, requests, goals); 0 when quiet.
    pub rate: f64,
    /// Messages per second back (answers, news); 0 when quiet or for topics.
    pub back_rate: f64,
    /// What the detail pane says of it.
    pub detail: Vec<String>,
}

/// The map of a system.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Model {
    /// Its boxes, in the order of their names.
    pub boxes: Vec<NodeBox>,
    /// Its links.
    pub links: Vec<Link>,
    /// Whether the daemon is serving the domain (without it nothing outside is seen).
    pub daemon: bool,
    /// What hides the outside although cromd runs: it does not reach the router.
    pub unreached: Option<String>,
    /// The other machines that told nothing.
    pub silent: Vec<crate::remote::Silent>,
}

/// Topics every component has that say nothing of the system: hidden unless asked for.
pub fn is_infrastructure(topic: &str) -> bool {
    !crate::names::kind_of(topic).declared()
}

// Services every node offers to tools.
fn is_infrastructure_service(service: &str) -> bool {
    crate::names::is_node_service(service)
}

// A cycle of a component: its name, how it is now and how it was a moment ago.
type CycleOf<'a> = (&'a str, CycleRow, Option<CycleRow>);

// The component a cycle belongs to: `/controller:rt` is a cycle of `/controller`.
fn component_of(cycle: &str) -> &str {
    crate::names::Activity::component_of(cycle)
}

// Publications per second of a slot, between two views.
fn slot_rate(before: Option<&View>, now: &View, slots: fn(&View) -> &[LocalSlot], slot: &LocalSlot) -> f64 {
    let Some(before) = before else { return 0.0 };
    let seconds = now.mono_ns.saturating_sub(before.mono_ns) as f64 / 1e9;
    if seconds <= 0.0 {
        return 0.0;
    }
    let earlier = slots(before).iter().find(|s| s.topic == slot.topic && s.writer == slot.writer);
    let from = earlier.map_or(slot.info.seq, |s| s.info.seq);
    slot.info.seq.saturating_sub(from) as f64 / seconds
}

fn topic_slots(view: &View) -> &[LocalSlot] {
    &view.slots
}

fn service_slots(view: &View) -> &[LocalSlot] {
    &view.service_slots
}

fn human_rate(hz: f64) -> String {
    if hz >= 10.0 {
        format!("{hz:.0} Hz")
    } else {
        format!("{hz:.1} Hz")
    }
}

// A component restarted under the same name: what its dead processes left (records,
// services, cycles) is the earlier run, not part of the map; one all dead stays, as dead.
fn without_leftovers(view: &View) -> Cow<'_, View> {
    let mut alive: BTreeMap<String, bool> = BTreeMap::new();
    for r in view.records.iter().chain(&view.services) {
        *alive.entry(monitor::fqn(r)).or_default() |= view.is_alive(r.pid);
    }
    for c in &view.cycles {
        *alive.entry(component_of(&c.name).to_string()).or_default() |= view.is_alive(c.pid);
    }
    let left = |name: &str, pid: u32| alive.get(name) == Some(&true) && !view.is_alive(pid);
    let leftover = |r: &crate::picture::EndpointRecord| left(&monitor::fqn(r), r.pid);
    let any = view.records.iter().chain(&view.services).any(leftover)
        || view.cycles.iter().any(|c| left(component_of(&c.name), c.pid));
    if !any {
        return Cow::Borrowed(view);
    }
    let mut kept = view.clone();
    kept.records.retain(|r| !leftover(r));
    kept.services.retain(|r| !leftover(r));
    kept.cycles.retain(|c| !left(component_of(&c.name), c.pid));
    Cow::Owned(kept)
}

// Whether a node is hidden, as ROS 2 hides it: its name starts with `_` (the node of the
// modes of each daemon, `_crom_<machine>`, is one).
fn hidden_node(node: &str) -> bool {
    node.rsplit('/').next().is_some_and(|n| n.starts_with('_'))
}

/// The map of `now`; with `before`, how much flows between the two.
pub fn model(before: Option<&View>, now: &View, all: bool) -> Model {
    let now = &*without_leftovers(now);
    let mut boxes: BTreeMap<String, NodeBox> = BTreeMap::new();

    // Components of this machine: one box each, whatever cycles it has.
    let mut pids: BTreeMap<String, BTreeSet<u32>> = BTreeMap::new();
    for r in now.records.iter().chain(&now.services) {
        pids.entry(monitor::fqn(r)).or_default().insert(r.pid);
    }
    let mut cycles: BTreeMap<String, Vec<CycleOf<'_>>> = BTreeMap::new();
    for info in &now.cycles {
        let component = component_of(&info.name).to_string();
        pids.entry(component.clone()).or_default().insert(info.pid);
        let earlier = before.and_then(|b| b.cycles.iter().find(|c| c.name == info.name && c.pid == info.pid));
        cycles.entry(component).or_default().push((
            info.name.as_str(),
            CycleRow::new(info.status, now.mono_ns),
            earlier.map(|c| CycleRow::new(c.status, now.mono_ns)),
        ));
    }
    for (name, pids) in &pids {
        let alive = pids.iter().any(|pid| now.is_alive(*pid));
        let mine = cycles.get(name).map(Vec::as_slice).unwrap_or(&[]);
        let mut health = if alive { Health::Ok } else { Health::Bad };
        let mut detail = vec![format!(
            "{name}: CROM component, pid {}{}",
            pids.iter().map(u32::to_string).collect::<Vec<_>>().join(", "),
            if alive { "" } else { " (dead)" }
        )];
        let mut summary = if alive { "no cycles".to_string() } else { "dead".to_string() };
        for (index, (cycle, row, earlier)) in mine.iter().enumerate() {
            let s = &row.status;
            let held = earlier.as_ref().map_or(0, |e| s.held.saturating_sub(e.status.held));
            let late = earlier.as_ref().map_or(0, |e| s.deadline_misses.saturating_sub(e.status.deadline_misses));
            let skipped = earlier.as_ref().map_or(0, |e| s.skipped.saturating_sub(e.status.skipped));
            let worse = match (row.state(), row.lifecycle()) {
                ("stalled", _) => Health::Bad,
                (_, Some(crate::State::Finalized)) => Health::Idle,
                (_, Some(crate::State::Unconfigured | crate::State::Inactive)) => Health::Warn,
                ("held", _) => Health::Warn,
                _ if held > 0 || late > 0 || skipped > 0 => Health::Warn,
                _ => Health::Ok,
            };
            if alive {
                health = health.max(worse);
            }
            let rate = if s.period_ns == 0 { String::new() } else { human_rate(1e9 / s.period_ns as f64) };
            let rt = if s.rt_priority > 0 { format!(" rt{}", s.rt_priority) } else { String::new() };
            if index == 0 || worse > Health::Ok {
                summary = format!("{} {rate}{rt}", row.state());
            }
            let mut line = format!("  {cycle}: {}", row.text());
            if held + late + skipped > 0 {
                line.push_str(&format!(" (just now: {held} held, {late} late, {skipped} skipped)"));
            }
            detail.push(line);
        }
        if mine.len() > 1 {
            summary.push_str(&format!(" +{}", mine.len() - 1));
        }
        boxes.insert(
            name.clone(),
            NodeBox { id: name.clone(), kind: BoxKind::Component, lines: vec![name.clone(), summary], health, detail },
        );
    }

    // What the daemon sees outside.
    for e in now.outside_entries() {
        let id = monitor::outside_label(e);
        boxes.entry(id.clone()).or_insert_with(|| {
            let (kind, what) = if e.is_crom() {
                (BoxKind::OtherCrom, format!("CROM on {}", e.host))
            } else {
                (BoxKind::Ros2, "ROS 2".to_string())
            };
            NodeBox {
                id: id.clone(),
                kind,
                lines: vec![e.node.clone(), what.clone()],
                health: Health::Outside,
                detail: vec![format!("{}: {what} node, seen through cromd", e.node)],
            }
        });
    }

    let mut links = Vec::new();
    let nobody = |boxes: &mut BTreeMap<String, NodeBox>, what: &str, side: &str, health: Health| {
        // One box for each side: what nobody writes, what nobody serves.
        let id = format!("{NOBODY} {side}");
        let b = boxes.entry(id.clone()).or_insert_with(|| NodeBox {
            id: id.clone(),
            kind: BoxKind::Nobody,
            lines: vec!["nobody".to_string(), side.to_string()],
            health,
            detail: Vec::new(),
        });
        b.health = b.health.max(health);
        let line = format!("nobody {side} {what}");
        if !b.detail.contains(&line) {
            b.detail.push(line);
        }
        id
    };

    // Topics: the real connections, as `crom graph` finds them.
    for edge in monitor::edges(now) {
        if !all && is_infrastructure(&edge.topic) {
            continue;
        }
        // Kept on this machine while somebody outside waits for it: nothing flows, and why.
        if edge.via == "kept" {
            let mut detail = vec![format!("{}: {} -> {}, kept on this machine", edge.topic, edge.from, edge.to)];
            detail.extend(monitor::why(now, &edge.topic).lines().skip(1).map(|l| format!("  {}", l.trim_start())));
            links.push(Link {
                kind: LinkKind::Topic,
                name: format!("{} (kept here)", edge.topic),
                from: edge.from.clone(),
                to: edge.to.clone(),
                health: Health::Warn,
                rate: 0.0,
                back_rate: 0.0,
                detail,
            });
            continue;
        }
        // A topic that nobody reads is not a connection: it is told in its writer's detail.
        if edge.to == NOBODY {
            if let Some(b) = boxes.get_mut(&edge.from) {
                b.detail.push(format!("  writes {} (nobody reads it)", edge.topic));
            }
            continue;
        }
        // A reader that nothing feeds yet: its writers if there are some (a reader is
        // joined to them the first time it looks), nobody otherwise.
        let (sources, unread): (Vec<String>, bool) = if edge.from == NOBODY {
            let mut writers: Vec<String> = now
                .slots
                .iter()
                .filter(|s| s.topic == edge.topic && !is_gateway(&s.writer) && s.info.writer_alive)
                .map(|s| now.writer_node(s))
                .collect();
            writers.extend(now.outside_of(GraphKind::Publisher, &edge.topic).iter().map(|e| monitor::outside_label(e)));
            writers.dedup();
            if writers.is_empty() {
                (vec![nobody(&mut boxes, &edge.topic, "writes", Health::Idle)], false)
            } else {
                (writers, true)
            }
        } else {
            (vec![edge.from.clone()], false)
        };
        for from in sources {
            let types: BTreeSet<&str> = now
                .records
                .iter()
                .filter(|r| r.topic == edge.topic)
                .map(|r| r.ros_type.as_str())
                .chain(
                    now.outside_of(GraphKind::Publisher, &edge.topic)
                        .into_iter()
                        .chain(now.outside_of(GraphKind::Subscription, &edge.topic))
                        .map(|e| e.ros_type.as_str()),
                )
                .collect();
            // The slot this connection reads: its writer's, or the one the daemon brings in.
            let slot = now.slots.iter().find(|s| {
                s.topic == edge.topic
                    && if edge.via == "cromd" && edge.from != NOBODY && is_gateway(&s.writer) {
                        true
                    } else {
                        !is_gateway(&s.writer) && now.writer_node(s) == from
                    }
            });
            let rate = slot.map_or(0.0, |s| slot_rate(before, now, topic_slots, s));
            let age = slot
                .filter(|s| s.info.write_time != 0)
                .map(|s| now.mono_ns.saturating_sub(s.info.write_time) as f64 / 1e9);
            let behind = slot
                .map(|s| {
                    s.info
                        .readers
                        .iter()
                        .filter(|r| r.alive)
                        .map(|r| s.info.seq.saturating_sub(r.read_seq))
                        .max()
                        .unwrap_or(0)
                })
                .unwrap_or(0);
            let mut detail = vec![format!(
                "{} [{}]: {} -> {} via {}",
                edge.topic,
                types.iter().copied().collect::<Vec<_>>().join(", "),
                from,
                edge.to,
                edge.via
            )];
            let health = if types.len() > 1 {
                detail.push("  ! its endpoints do not agree on the type".to_string());
                Health::Bad
            } else if unread {
                detail.push("  has not read it yet".to_string());
                Health::Idle
            } else if from.starts_with(NOBODY) {
                detail.push("  nobody writes it".to_string());
                Health::Idle
            } else if rate > 0.0 {
                Health::Ok
            } else if age.is_some_and(|a| a > 5.0) {
                Health::Idle
            } else {
                Health::Ok
            };
            if rate > 0.0 {
                detail.push(format!("  {} of data", human_rate(rate)));
            }
            // A topic holds its latest value: a slower reader skips some, and that is no fault.
            if behind > 1 {
                detail.push(format!("  its slowest reader is {behind} values behind"));
            }
            if let Some(age) = age {
                detail.push(format!("  last value {age:.1} s old"));
            }
            detail.extend(monitor::why(now, &edge.topic).lines().skip(1).map(|l| format!("  {}", l.trim_start())));
            if let Some(b) = boxes.get_mut(&edge.to) {
                if health == Health::Bad {
                    b.health = b.health.max(Health::Warn);
                }
            }
            links.push(Link {
                kind: LinkKind::Topic,
                name: edge.topic.clone(),
                from,
                to: edge.to.clone(),
                health,
                rate,
                back_rate: 0.0,
                detail,
            });
        }
    }

    // Services and actions: from each client to each server.
    let mut servers: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    let mut clients: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    for r in &now.services {
        if !now.is_alive(r.pid) {
            continue;
        }
        let side = if r.direction == Direction::ServiceServer { &mut servers } else { &mut clients };
        side.entry(r.topic.clone()).or_default().insert(monitor::fqn(r));
    }
    for e in now.outside_entries() {
        let side = match e.kind {
            GraphKind::ServiceServer => &mut servers,
            GraphKind::ServiceClient => &mut clients,
            _ => continue,
        };
        side.entry(e.name.clone()).or_default().insert(monitor::outside_label(e));
    }
    for (service, who) in &clients {
        let (kind, name) = match service.strip_suffix("/_action/send_goal") {
            Some(action) => (LinkKind::Action, action.to_string()),
            None if service.contains("/_action/") => continue,
            None if !all && is_infrastructure_service(service) => continue,
            None => (LinkKind::Service, service.clone()),
        };
        // The requests of every client, and the replies to each one on its own topic (D-171).
        let traffic = |part: ServicePart| {
            now.service_slots
                .iter()
                .filter(|s| service_part(&s.topic) == Some((service.as_str(), part)))
                .map(|s| slot_rate(before, now, service_slots, s))
                .sum::<f64>()
        };
        let (rate, back_rate) = match kind {
            LinkKind::Action => {
                let feedback = format!("{name}/_action/feedback");
                let news: f64 = now
                    .slots
                    .iter()
                    .filter(|s| s.topic == feedback)
                    .map(|s| slot_rate(before, now, topic_slots, s))
                    .sum();
                (traffic(ServicePart::Requests), news + traffic(ServicePart::Replies))
            }
            _ => (traffic(ServicePart::Requests), traffic(ServicePart::Replies)),
        };
        let what = if kind == LinkKind::Action { "action" } else { "service" };
        for client in who {
            match servers.get(service) {
                Some(served_by) => {
                    for server in served_by {
                        let mut detail = vec![format!("{name}: {what}, {client} asks {server}")];
                        let health = if served_by.len() > 1 {
                            detail.push(format!("  ! {} servers answer it", served_by.len()));
                            Health::Warn
                        } else if rate + back_rate > 0.0 {
                            Health::Ok
                        } else {
                            Health::Idle
                        };
                        if rate + back_rate > 0.0 {
                            detail.push(format!("  {} out, {} back", human_rate(rate), human_rate(back_rate)));
                        }
                        links.push(Link {
                            kind,
                            name: name.clone(),
                            from: client.clone(),
                            to: server.clone(),
                            health,
                            rate,
                            back_rate,
                            detail,
                        });
                    }
                }
                None => {
                    let to = nobody(&mut boxes, &name, "serves", Health::Bad);
                    let detail = vec![format!("{name}: {what}, {client} asks, and nobody serves it")];
                    links.push(Link {
                        kind,
                        name: name.clone(),
                        from: client.clone(),
                        to,
                        health: Health::Bad,
                        rate,
                        back_rate,
                        detail,
                    });
                }
            }
        }
    }

    // The other machines, as their daemons tell (D-95): their components with their own
    // health, in place of the grey boxes cromd sees, and the links among them there. What
    // they have with the outside is drawn from here already, so it is not taken again.
    let mut told: BTreeSet<String> = BTreeSet::new();
    for machine in &now.machines {
        let Some(host) = machine.host.as_deref() else { continue };
        let was = before.and_then(|b| b.machines.iter().find(|m| m.host == machine.host));
        let theirs = model(was, machine, all);
        let named = |id: &str| format!("{id} [crom@{host}]");
        // A machine that stopped answering: what it said last, grey, saying so.
        let silent = machine.no_answer.as_deref();
        for b in theirs.boxes.into_iter().filter(|b| b.kind == BoxKind::Component) {
            let id = named(&b.id);
            let mut lines = b.lines;
            if let Some(summary) = lines.get_mut(1) {
                *summary = if silent.is_some() { format!("no answer @{host}") } else { format!("{summary} @{host}") };
            }
            let mut detail = b.detail;
            if let Some(first) = detail.first_mut() {
                *first = format!("{first} (on {host})");
            }
            if let Some(why) = silent {
                detail.insert(1, format!("no answer: {why}; this is what it said last"));
            }
            let health = if silent.is_some() { Health::Outside } else { b.health };
            told.insert(id.clone());
            boxes.insert(id.clone(), NodeBox { id, kind: BoxKind::OtherCrom, lines, health, detail });
        }
        for l in theirs.links {
            let (from, to) = (named(&l.from), named(&l.to));
            if told.contains(&from) && told.contains(&to) {
                let health = if silent.is_some() { Health::Outside } else { l.health };
                links.push(Link { from, to, health, ..l });
            }
        }
    }

    let mut links = merge(links);

    // A node ROS 2 hides is not drawn, nor its links, unless every topic is asked for: a node of
    // ROS 2 or a component (the supervisor of the modes in each daemon is one). What it writes
    // still counts as written (no "nobody writes" for it).
    if !all {
        let hidden: BTreeSet<String> = boxes
            .values()
            .filter(|b| b.kind != BoxKind::Nobody && b.lines.first().is_some_and(|n| hidden_node(n)))
            .map(|b| b.id.clone())
            .collect();
        links.retain(|l| !hidden.contains(&l.from) && !hidden.contains(&l.to));
        boxes.retain(|id, _| !hidden.contains(id));
    }

    // A box with nothing to say and nothing to connect is left out (a node of the tools).
    let linked: BTreeSet<&str> = links.iter().flat_map(|l| [l.from.as_str(), l.to.as_str()]).collect();
    let boxes = boxes
        .into_values()
        .filter(|b| b.kind == BoxKind::Component || told.contains(&b.id) || linked.contains(b.id.as_str()))
        .collect();
    let unreached = now.network.as_ref().filter(|n| !n.reached).map(|n| {
        let more = if n.security.starts_with("off") { "" } else { ", security on: crom security says how" };
        format!("cromd does not reach the router ({}): nothing outside this machine is seen{more}", n.at)
    });
    Model { boxes, links, daemon: now.outside.is_some(), unreached, silent: now.silent.clone() }
}

// Links of one kind between the same two boxes are one line: its label is the first name
// and how many more, its detail says them all, and it is as bad as the worst of them.
fn merge(links: Vec<Link>) -> Vec<Link> {
    let mut merged: Vec<Link> = Vec::new();
    let mut count: Vec<usize> = Vec::new();
    for link in links {
        match merged.iter().position(|m| m.kind == link.kind && m.from == link.from && m.to == link.to) {
            Some(i) => {
                let m = &mut merged[i];
                m.health = m.health.max(link.health);
                m.rate += link.rate;
                m.back_rate += link.back_rate;
                m.detail.push(String::new());
                m.detail.extend(link.detail);
                count[i] += 1;
            }
            None => {
                merged.push(link);
                count.push(1);
            }
        }
    }
    for (m, n) in merged.iter_mut().zip(count) {
        if n > 1 {
            m.name = format!("{} +{}", m.name, n - 1);
        }
    }
    merged
}
