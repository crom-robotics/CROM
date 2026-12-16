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

//! Parameters and memory, before anything runs (D-102). The parameters are those of a
//! ROS 2 node: what the command line of each process gives them (`-p`, `--params-file`) is
//! checked against what its components declare. The memory is that of the store, in
//! `/dev/shm`, which counts in the memory of the process that writes each slot.

use super::{error, warning, Component, Finding, Level};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

/// What the check knows of a process of the system file.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ProcessFacts {
    /// Its command line, as the file writes it.
    pub run: String,
    /// Its memory limit, bytes (`memory:` of the file).
    pub memory: Option<u64>,
}

/// What the check needs besides the components.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Resources {
    /// The processes of the file, by machine and name.
    pub processes: BTreeMap<(String, String), ProcessFacts>,
    /// The size of `/dev/shm` of each machine, bytes (empty name: this computer).
    pub shm: BTreeMap<String, u64>,
    /// Whether each machine seals the memory of its slots (D-113): then it is in the memory
    /// of its processes, not in `/dev/shm`. Known for this computer only (empty name).
    pub sealed: BTreeMap<String, bool>,
    /// Where the processes run from: relative parameter files are found from there.
    pub root: PathBuf,
}

// What a command line gives: (node it is for, if said; name; value as written; where).
type Given = (Option<String>, String, String, String);

// The words of a command line, quotes taken away as a shell would.
fn words(line: &str) -> Vec<String> {
    let mut out = Vec::new();
    let (mut word, mut quote, mut any) = (String::new(), None, false);
    for c in line.chars() {
        match (c, quote) {
            ('\'' | '"', None) => (quote, any) = (Some(c), true),
            (c, Some(q)) if c == q => quote = None,
            (c, None) if c.is_whitespace() => {
                if any {
                    out.push(std::mem::take(&mut word));
                    any = false;
                }
            }
            (c, _) => {
                word.push(c);
                any = true;
            }
        }
    }
    if any {
        out.push(word);
    }
    out
}

// What the command line of a process gives its parameters, in the order a component takes
// them (what comes later wins), and the parameter files it names.
fn given_by(run: &str) -> (Vec<Given>, Vec<String>) {
    let (mut given, mut files) = (Vec::new(), Vec::new());
    let (mut ros, mut param, mut file) = (false, false, false);
    for w in words(run) {
        match w.as_str() {
            _ if file => files.push(w.clone()),
            "--ros-args" => ros = true,
            "--" => ros = false,
            "--params-file" if ros => {
                file = true;
                continue;
            }
            "-p" | "--param" if ros => {
                param = true;
                continue;
            }
            _ if param => {
                if let Some((name, value)) = w.split_once(":=") {
                    let (node, name) = match name.split_once(':') {
                        Some((node, name)) => (Some(node.to_string()), name.to_string()),
                        None => (None, name.to_string()),
                    };
                    given.push((node, name, value.to_string(), "-p".to_string()));
                }
            }
            _ => {}
        }
        (param, file) = (false, false);
    }
    (given, files)
}

// How many single changes take one name to another.
fn distance(a: &str, b: &str) -> usize {
    let b: Vec<char> = b.chars().collect();
    let mut row: Vec<usize> = (0..=b.len()).collect();
    for (i, ca) in a.chars().enumerate() {
        let mut previous = row[0];
        row[0] = i + 1;
        for (j, cb) in b.iter().enumerate() {
            let here = row[j + 1];
            row[j + 1] = (previous + usize::from(ca != *cb)).min(row[j] + 1).min(here + 1);
            previous = here;
        }
    }
    row[b.len()]
}

// The name of `names` closest to `name`, if close enough to be what was meant.
fn closest<'a>(name: &str, names: impl Iterator<Item = &'a String>) -> Option<&'a String> {
    names.map(|n| (distance(name, n), n)).filter(|(d, _)| *d <= 2.max(name.len() / 4)).min().map(|(_, n)| n)
}

fn short_name(fqn: &str) -> &str {
    fqn.rsplit('/').next().unwrap_or(fqn)
}

/// The findings on parameters.
pub fn parameters(cs: &[Component], resources: &Resources) -> Vec<Finding> {
    let mut out = Vec::new();
    for ((machine, process), facts) in &resources.processes {
        let mine: Vec<&Component> = cs
            .iter()
            .filter(|c| c.from == format!("process {process}") && c.machine.as_deref().unwrap_or_default() == machine)
            .collect();
        if mine.is_empty() {
            continue;
        }
        let (command, files) = given_by(&facts.run);
        // What each file gives, file by file, as each component takes it.
        let mut texts: Vec<(String, String)> = Vec::new();
        for file in &files {
            let path = if Path::new(file).is_absolute() { PathBuf::from(file) } else { resources.root.join(file) };
            match std::fs::read_to_string(&path) {
                Ok(text) => {
                    // A node of the file that is none of this process: a mistake in its name.
                    match crom::param::file_nodes(&text) {
                        Ok(nodes) => {
                            for node in nodes {
                                if !mine.iter().any(|c| crom::param::file_node_names(&node, &c.fqn)) {
                                    let fqns: Vec<String> = mine.iter().map(|c| c.fqn.clone()).collect();
                                    let hint =
                                        closest(&node, fqns.iter()).map(|n| format!(" ({n}?)")).unwrap_or_default();
                                    out.push(warning(format!(
                                        "{file} gives parameters to {node}, which is not a component of process \
                                         {process}{hint}"
                                    )));
                                }
                            }
                        }
                        Err(e) => out.push(error(format!("{file}: not a parameter file: {e}"))),
                    }
                    texts.push((file.clone(), text));
                }
                Err(e) => out.push(error(format!("process {process}: cannot read its parameter file {file}: {e}"))),
            }
        }
        for c in &mine {
            let mut given: Vec<(String, String, String)> = Vec::new();
            for (file, text) in &texts {
                for (name, value) in crom::param::file_parameters(text, &c.fqn).unwrap_or_default() {
                    given.push((name, value, file.clone()));
                }
            }
            for (node, name, value, from) in &command {
                if node.as_deref().map_or(true, |n| n == short_name(&c.fqn)) {
                    given.push((name.clone(), value.clone(), from.clone()));
                }
            }
            // What comes later wins: each name judged by its last value.
            let mut last: BTreeMap<&str, (&str, &str)> = BTreeMap::new();
            for (name, value, from) in &given {
                last.insert(name, (value, from));
            }
            for (name, (value, from)) in &last {
                match c.params.get(*name) {
                    Some(declared) => {
                        let Some(current) = &declared.value else { continue };
                        if let Some(why) = crom::param::refusal(name, current, declared.range, value) {
                            out.push(error(format!("{}: {why} (given in {from}: {value})", c.fqn)));
                        }
                    }
                    // A ROS 2 node ignores it: almost always a mistake in its name.
                    None if !name.starts_with("qos_overrides.") && *name != "use_sim_time" => {
                        let hint = closest(name, c.params.keys()).map(|n| format!(" ({n}?)")).unwrap_or_default();
                        out.push(warning(format!(
                            "{name} is given to {} (in {from}), which does not declare it{hint}",
                            c.fqn
                        )));
                    }
                    None => {}
                }
            }
            for (name, declared) in &c.params {
                if declared.required && !last.contains_key(name.as_str()) {
                    out.push(error(format!(
                        "{} needs parameter {name}: give it with -p {name}:=<value> or in its parameter file",
                        c.fqn
                    )));
                }
            }
        }
        // A value for a node of the process that is not there (`-p controler:max:=1`).
        for (node, name, _, _) in &command {
            let Some(node) = node else { continue };
            if !mine.iter().any(|c| short_name(&c.fqn) == node) {
                let names: Vec<String> = mine.iter().map(|c| short_name(&c.fqn).to_string()).collect();
                let hint = closest(node, names.iter()).map(|n| format!(" ({n}?)")).unwrap_or_default();
                out.push(warning(format!(
                    "-p {node}:{name} is for {node}, which is not a component of process {process}{hint}"
                )));
            }
        }
    }
    out
}

/// A size for people: `412 MiB`.
pub fn size_text(bytes: u64) -> String {
    let b = bytes as f64;
    if b >= (1u64 << 30) as f64 {
        format!("{:.1} GiB", b / (1u64 << 30) as f64)
    } else if b >= (1u64 << 20) as f64 {
        format!("{:.0} MiB", b / (1u64 << 20) as f64)
    } else if b >= 1024.0 {
        format!("{:.0} KiB", b / 1024.0)
    } else {
        format!("{bytes} B")
    }
}

// What a component takes at most, and whether something of it grows with no bound.
fn most_of(c: &Component) -> (u64, bool) {
    match c.memory {
        Some((_, Some(most))) => (most, false),
        Some((now, None)) => (now, true),
        None => (0, false),
    }
}

/// The findings on memory.
pub fn memory(cs: &[Component], resources: &Resources) -> Vec<Finding> {
    let mut out = Vec::new();
    // An output of a real-time activity that cannot be fixed (D-85): said now, not when it starts.
    for c in cs {
        for y in c.cycles.iter().filter(|y| y.realtime) {
            for owned in &y.owns {
                let Some(topic) = owned.strip_prefix("output ") else { continue };
                let port = c.ports.get("outputs").and_then(|p| p.get(topic));
                if port.is_some_and(|p| p.bytes.is_some() && p.bytes_realtime.is_none()) {
                    let activity = y.name.as_ref().map_or_else(|| c.fqn.clone(), |n| format!("{}:{n}", c.fqn));
                    out.push(error(format!(
                        "{activity} writes {topic} in real time, and its type has no largest size: declare its capacity \
                         (Options::capacity), or make it fixed"
                    )));
                }
            }
        }
    }
    // Each process within its memory limit.
    for ((machine, process), facts) in &resources.processes {
        let Some(limit) = facts.memory else { continue };
        let mine: Vec<&Component> = cs
            .iter()
            .filter(|c| c.from == format!("process {process}") && c.machine.as_deref().unwrap_or_default() == machine)
            .collect();
        let (most, grows) = mine.iter().map(|c| most_of(c)).fold((0u64, false), |(a, g), (b, h)| (a + b, g || h));
        if most > limit {
            out.push(error(format!(
                "process {process} of {machine}: its slots take {}{} in the store, over its memory of {}: systemd would \
                 end it",
                size_text(most),
                if grows { " and grow" } else { "" },
                size_text(limit)
            )));
        } else if grows {
            out.push(warning(format!(
                "process {process} of {machine}: its slots take {} and some grow with nothing that bounds them, under \
                 a memory of {}",
                size_text(most),
                size_text(limit)
            )));
        }
    }
    // Each machine within its /dev/shm.
    let mut machines: BTreeMap<String, Vec<&Component>> = BTreeMap::new();
    for c in cs.iter().filter(|c| c.memory.is_some()) {
        machines.entry(c.machine.clone().unwrap_or_default()).or_default().push(c);
    }
    for (machine, mine) in machines {
        let at = if machine.is_empty() { "this computer".to_string() } else { machine.clone() };
        let (total, grows) = mine.iter().map(|c| most_of(c)).fold((0u64, false), |(a, g), (b, h)| (a + b, g || h));
        let mut largest: Vec<(u64, String, bool)> = mine
            .iter()
            .flat_map(|c| c.ports.get("outputs").into_iter().flatten())
            .filter_map(|(topic, p)| {
                let bytes = p.bytes_most.or(p.bytes)?;
                Some((bytes, topic.clone(), p.bytes_most.is_none()))
            })
            .collect();
        largest.sort_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
        largest.dedup_by(|a, b| a.1 == b.1);
        let list: Vec<String> = largest
            .iter()
            .take(5)
            .map(|(bytes, topic, grows)| {
                format!("{topic} {}{}", size_text(*bytes), if *grows { " and grows" } else { "" })
            })
            .collect();
        let plus = if grows { "+" } else { "" };
        // Sealed memory (D-113) is the memory of the processes, not of /dev/shm.
        if resources.sealed.get(&machine).copied().unwrap_or(false) {
            out.push(Finding {
                level: Level::Note,
                text: format!(
                    "memory of {at}: {}{plus} in the memory of its processes (sealed, not in /dev/shm); largest: {}",
                    size_text(total),
                    list.join(", ")
                ),
            });
            continue;
        }
        // Not known to seal: as if it did not (crom doctor says whether it does).
        let unless = if machine.is_empty() { "" } else { " (if it cannot seal its memory: crom doctor)" };
        match resources.shm.get(&machine) {
            Some(&shm) => {
                let share = total as f64 / shm as f64 * 100.0;
                let line = format!(
                    "memory of {at}: {}{plus} of {} of /dev/shm ({share:.0}%){unless}; largest: {}",
                    size_text(total),
                    size_text(shm),
                    list.join(", ")
                );
                out.push(if share > 100.0 {
                    error(format!("{line}: it does not fit"))
                } else if share > 80.0 {
                    warning(format!("{line}: little room left"))
                } else {
                    Finding { level: Level::Note, text: line }
                });
            }
            None => out.push(Finding {
                level: Level::Note,
                text: format!(
                    "memory of {at}: {}{plus} in the store (its /dev/shm is not known: shm: in the file); largest: {}",
                    size_text(total),
                    list.join(", ")
                ),
            }),
        }
    }
    out
}

/// The size of `/dev/shm` of this computer, bytes, as `df` says it.
pub fn local_shm() -> Option<u64> {
    let out = std::process::Command::new("df").args(["-B1", "--output=size", "/dev/shm"]).output().ok()?;
    String::from_utf8_lossy(&out.stdout).lines().nth(1)?.trim().parse().ok()
}
