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

//! The modes of a system against what its components declare (D-105): each mode runs
//! with what it needs, its parameters are taken, its rules name what exists; and the
//! order in which a mode activates its components (whoever writes before whoever reads).

use super::{error, matches_any, warning, Component, Finding, Setup};
use crom::modes::{Condition, Table};
use std::collections::{BTreeMap, BTreeSet};

/// The findings on the modes of `setup`.
pub fn check(table: &Table, setup: &Setup) -> Vec<Finding> {
    let mut out = Vec::new();
    let cs = &setup.components;
    let by_name: BTreeMap<&str, &Component> = cs.iter().map(|c| (c.fqn.as_str(), c)).collect();
    // A process whose ports are unknown may be any component: then a name not found is
    // only a warning.
    let missing = |what: String| if setup.unknown.is_empty() { error(what) } else { warning(what) };
    let named = table.components();
    for component in &named {
        if !by_name.contains_key(component.as_str()) {
            out.push(missing(format!("modes: {component} is named, and no process declares it")));
        }
    }
    // Who writes a topic in a mode: the components active in it, those no mode names (the
    // modes leave them as they are), what is written outside, and what an unknown process
    // may write.
    let writes = |c: &Component, topic: &str| c.ports.get("outputs").is_some_and(|p| p.contains_key(topic));
    let chained: BTreeSet<(&str, &str)> = setup
        .chains
        .iter()
        .flat_map(|chain| chain.path.windows(2).step_by(2).map(|w| (w[1].as_str(), w[0].as_str())))
        .collect();
    for mode in &table.modes {
        let active = |fqn: &str| mode.active.iter().any(|a| a == fqn) || !named.iter().any(|n| n == fqn);
        for component in &mode.active {
            let Some(c) = by_name.get(component.as_str()) else { continue };
            for (topic, port) in c.ports.get("inputs").into_iter().flatten() {
                // What it must have: an input with a freshness contract, or one in a chain.
                let needed = port.max_age.is_some() || chained.contains(&(component.as_str(), topic.as_str()));
                if !needed || matches_any(&setup.external, topic) || !setup.unknown.is_empty() {
                    continue;
                }
                let written = cs.iter().any(|w| active(&w.fqn) && writes(w, topic));
                if !written {
                    let writers: Vec<&str> = cs.iter().filter(|w| writes(w, topic)).map(|w| w.fqn.as_str()).collect();
                    let elsewhere = if writers.is_empty() {
                        String::new()
                    } else {
                        format!(" (it is written by {}, not active in it)", writers.join(", "))
                    };
                    out.push(error(format!(
                        "modes: in {}, {component} reads {topic} and nobody writes it{elsewhere}",
                        mode.name
                    )));
                }
            }
        }
        for (component, name, value) in &mode.parameters {
            let Some(c) = by_name.get(component.as_str()) else { continue };
            match c.params.get(name) {
                Some(declared) if declared.read_only => {
                    out.push(error(format!("modes: {} gives {component} {name}, which is read only", mode.name)))
                }
                Some(declared) => {
                    let Some(current) = &declared.value else { continue };
                    if let Some(why) = crom::param::refusal(name, current, declared.range, value) {
                        out.push(error(format!("modes: {} gives {component} {value}: {why}", mode.name)));
                    }
                }
                None if c.ros2 => {}
                None => {
                    out.push(error(format!("modes: {} gives {component} {name}, which it does not declare", mode.name)))
                }
            }
        }
    }
    for rule in &table.rules {
        match &rule.when {
            Condition::Lost(component) => {
                if !by_name.contains_key(component.as_str()) {
                    out.push(missing(format!(
                        "modes: rule {} names {component}, and no process declares it",
                        rule.describe()
                    )));
                }
            }
            Condition::Stale(topic, _) => {
                let used = cs.iter().any(|c| c.has("outputs", topic) || c.has("inputs", topic))
                    || matches_any(&setup.external, topic);
                if !used {
                    out.push(missing(format!(
                        "modes: rule {} watches {topic}, and nothing here reads or writes it",
                        rule.describe()
                    )));
                }
            }
        }
    }
    // Kept by one daemon, for now: the components of one machine.
    let mut machines: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
    for c in cs.iter().filter(|c| named.contains(&c.fqn)) {
        if let Some(m) = c.machine.as_deref() {
            machines.entry(m).or_default().push(&c.fqn);
        }
    }
    if machines.len() > 1 {
        let each: Vec<String> = machines.iter().map(|(m, c)| format!("{m}: {}", c.join(", "))).collect();
        out.push(error(format!(
            "modes: they name components of several machines ({}): the modes are kept by the daemon of one \
             machine for now",
            each.join("; ")
        )));
    }
    // The safe mode is reached by request, never only by a rule: always there.
    if let Some(safe) = table.mode(&table.safe) {
        if safe.active.is_empty() && safe.parameters.is_empty() && table.modes.len() > 1 {
            out.push(warning(format!(
                "modes: the safe mode {} activates nothing: is something there to stop the robot?",
                safe.name
            )));
        }
    }
    out
}

/// The machine of the components `table` names, when they are all on one (or none is
/// known: `None`).
pub fn machine_of(table: &Table, cs: &[Component]) -> Option<String> {
    let named = table.components();
    let machines: BTreeSet<&str> =
        cs.iter().filter(|c| named.contains(&c.fqn)).filter_map(|c| c.machine.as_deref()).collect();
    (machines.len() == 1).then(|| machines.into_iter().next().unwrap_or_default().to_string())
}

/// `table` with the components of each mode in the order they are activated: whoever
/// writes a topic before whoever reads it, among those active in the mode; where nothing
/// says, and in a loop, the order of the file.
pub fn ordered(table: &Table, cs: &[Component]) -> Table {
    let by_name: BTreeMap<&str, &Component> = cs.iter().map(|c| (c.fqn.as_str(), c)).collect();
    let feeds = |writer: &str, reader: &str| {
        let (Some(w), Some(r)) = (by_name.get(writer), by_name.get(reader)) else { return false };
        w.ports.get("outputs").into_iter().flat_map(|p| p.keys()).any(|t| r.has("inputs", t))
    };
    let mut out = table.clone();
    for mode in &mut out.modes {
        let mut left = mode.active.clone();
        let mut done = Vec::new();
        while !left.is_empty() {
            // The first in the file that nobody left feeds; in a loop, simply the first.
            let next = left.iter().position(|c| !left.iter().any(|other| other != c && feeds(other, c))).unwrap_or(0);
            done.push(left.remove(next));
        }
        mode.active = done;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::check::Port;

    fn component(fqn: &str, inputs: &[(&str, bool)], outputs: &[&str]) -> Component {
        let mut c = Component { fqn: fqn.into(), from: "test".into(), ..Component::default() };
        let port =
            |fresh: bool| Port { max_age: fresh.then(|| std::time::Duration::from_millis(100)), ..Port::default() };
        c.ports.insert("inputs".into(), inputs.iter().map(|(t, f)| (t.to_string(), port(*f))).collect());
        c.ports.insert("outputs".into(), outputs.iter().map(|t| (t.to_string(), Port::default())).collect());
        c
    }

    #[test]
    fn a_mode_activates_whoever_writes_before_whoever_reads() {
        let cs = vec![
            component("/pilot", &[("/scan", true), ("/image", false)], &["/cmd"]),
            component("/lidar", &[], &["/scan"]),
            component("/camera", &[], &["/image"]),
            component("/base", &[("/cmd", true)], &[]),
        ];
        let t = Table::decode("mode\ta\nactive\ta\t/base\nactive\ta\t/pilot\nactive\ta\t/lidar\nactive\ta\t/camera\n")
            .unwrap();
        assert_eq!(ordered(&t, &cs).modes[0].active, ["/lidar", "/camera", "/pilot", "/base"]);
        // A loop keeps the order of the file.
        let cs = vec![component("/a", &[("/y", false)], &["/x"]), component("/b", &[("/x", false)], &["/y"])];
        let t = Table::decode("mode\tm\nactive\tm\t/b\nactive\tm\t/a\n").unwrap();
        assert_eq!(ordered(&t, &cs).modes[0].active, ["/b", "/a"]);
        // Unknown components stay where they are.
        let t = Table::decode("mode\tm\nactive\tm\t/z\nactive\tm\t/a\n").unwrap();
        assert_eq!(ordered(&t, &cs).modes[0].active, ["/z", "/a"]);
    }
}
