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

//! `crom.system.yaml`: what runs where. Every mistake is found before anything is sent,
//! all of them at once, each with where it is and what is expected.

use crom::yaml::{parse, unquoted, Yaml};
use std::collections::{BTreeMap, BTreeSet};

/// The file name a system is described in, at the root of the workspace.
pub const FILE: &str = "crom.system.yaml";

/// Platforms of pixi a robot can be.
pub const PLATFORMS: &[&str] = &["linux-64", "linux-aarch64"];

/// A whole system.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct System {
    /// Its name: units, directories and logs are called after it.
    pub name: String,
    /// `ROS_DOMAIN_ID` of every process.
    pub domain: u32,
    /// The component that must reach Active for a release to be good.
    pub leader: Option<String>,
    /// How long the leader has to reach Active, in seconds.
    pub start_timeout: u32,
    /// The pixi environment packed for the robot.
    pub environment: String,
    /// The packages built on the robot, with what they need (`colcon --packages-up-to`);
    /// none means the whole workspace.
    pub build: Vec<String>,
    /// Where they are built: `robot` (there, with colcon: what changed builds fast) or
    /// `here` (as conda packages for the platform of the robot, which only unpacks them).
    pub build_on: String,
    /// Mutual TLS between the router, the ROS 2 nodes and cromd of every machine (`crom
    /// security`): deploy brings each machine its certificate, and every process its variables.
    pub security: bool,
    /// What the machines named in it may do on the secured network; the others, everything.
    pub access: crate::access::Access,
    /// The machines, in the order of the file.
    pub machines: Vec<Machine>,
    /// Topics, services and actions written or served outside the system (ROS 2 nodes,
    /// another system): `crom check` does not look for them here. `*` where anything goes.
    pub external: Vec<String>,
    /// Topics with several writers on purpose.
    pub multi: Vec<String>,
    /// Paths from a topic to a topic through components, each with the longest time it may take.
    pub chains: Vec<Chain>,
    /// Only what was checked runs (D-48): deploy checks, seals, and every cromd keeps to it.
    pub closed: bool,
    /// The seal of a closed system, made by `crom deploy` from `crom check` (not in the file).
    pub seal: Option<crom::sealed::Sealed>,
}

/// A path of data that must be quick enough: topic, component, topic, component, topic...
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Chain {
    /// Its name in the file.
    pub name: String,
    /// Topics at the even places, components at the odd ones.
    pub path: Vec<String>,
    /// The longest a value may take from the first topic to the last.
    pub max_latency: std::time::Duration,
}

/// How `crom check` learns what a process declares.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Describe {
    /// It runs the process with `CROM_DESCRIBE` (the default).
    Run,
    /// It reads this file (relative to the workspace): a description written before.
    File(String),
    /// It does not: what the process writes is unknown (a driver that only runs on the robot).
    No,
}

/// A machine of the system.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Machine {
    /// Its name in the file.
    pub name: String,
    /// `user@host`, `host` or an alias of `~/.ssh/config`, with `:port` if it is not 22.
    pub ssh: String,
    /// Its pixi platform.
    pub platform: String,
    /// Where releases and environments go; `~/` is the home of the ssh user.
    pub root: String,
    /// The clock its daemon keeps: `auto`, `system` or `sim`.
    pub clock: String,
    /// The other machines of the domain take their time from this one.
    pub time_reference: bool,
    /// The only names that leave it (`None`: all of them), and the only ones that enter.
    pub export: Option<Vec<String>>,
    /// See `export`.
    pub import: Option<Vec<String>>,
    /// What runs on it, in an order where each process comes after those it waits for.
    pub processes: Vec<Process>,
    /// How its daemon is scheduled: as any process by default.
    pub cromd: Scheduling,
}

/// How the daemon of a machine is scheduled and limited.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Scheduling {
    /// `SCHED_FIFO` priority, 1 to 99.
    pub realtime: Option<u32>,
    /// Niceness, -20 to 19.
    pub nice: Option<i32>,
    /// The CPUs it may run on.
    pub cpus: Vec<u32>,
    /// Its memory limit as systemd writes it (`512M`, `2G`).
    pub memory: Option<String>,
}

// What schedules and limits a process or the daemon, from its keys.
fn scheduling(at: &str, f: &Fields, errors: &mut Vec<String>) -> Scheduling {
    let realtime = f.number("realtime", (1u32, 99u32), errors);
    let nice = f.number("nice", (-20i32, 19i32), errors);
    if realtime.is_some() && nice.is_some() {
        errors.push(format!("{at}: realtime or nice, not both"));
    }
    let mut cpus = Vec::new();
    for cpu in f.list("cpus", errors) {
        match cpu.parse::<u32>() {
            Ok(c) if c < 1024 && !cpus.contains(&c) => cpus.push(c),
            _ => errors.push(format!("{at}.cpus: '{cpu}' is not a CPU number, or is there twice")),
        }
    }
    let memory = f.scalar("memory", errors);
    if let Some(m) = &memory {
        let digits = m.trim_end_matches(['K', 'M', 'G']);
        let unit = m.len() - digits.len();
        if unit > 1 || digits.is_empty() || !digits.chars().all(|c| c.is_ascii_digit()) || digits == "0" {
            errors.push(format!("{at}.memory: '{m}' is not as 512M or 2G"));
        }
    }
    Scheduling { realtime, nice, cpus, memory }
}

/// A process of a machine.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Process {
    /// Its name in the file.
    pub name: String,
    /// The command line, run by the shell from the root of the workspace.
    pub run: String,
    /// Processes of the same machine started before it.
    pub after: Vec<String>,
    /// `SCHED_FIFO` priority, 1 to 99.
    pub realtime: Option<u32>,
    /// Niceness, -20 to 19.
    pub nice: Option<i32>,
    /// The CPUs it may run on.
    pub cpus: Vec<u32>,
    /// Its memory limit as systemd writes it (`512M`, `2G`).
    pub memory: Option<String>,
    /// Variables added to its environment, in the order of the file.
    pub env: Vec<(String, String)>,
    /// How `crom check` learns what it declares.
    pub describe: Describe,
}

// Names of systems, machines and processes go into file and unit names.
fn is_name(text: &str) -> bool {
    !text.is_empty()
        && text.len() <= 64
        && text.chars().all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
        && !text.starts_with('-')
}

// The keys of a mapping, each checked against what may be there.
struct Fields<'a> {
    at: String,
    map: BTreeMap<&'a str, &'a Yaml>,
}

impl<'a> Fields<'a> {
    fn new(at: &str, node: &'a Yaml, allowed: &[&str], errors: &mut Vec<String>) -> Option<Self> {
        let Yaml::Map(entries) = node else {
            errors.push(format!("{at}: expected names and values below it"));
            return None;
        };
        let mut map = BTreeMap::new();
        for (key, value) in entries {
            if allowed.contains(&key.as_str()) {
                map.insert(key.as_str(), value);
            } else {
                errors.push(format!("{at}: unknown key '{key}' (expected one of: {})", allowed.join(", ")));
            }
        }
        Some(Fields { at: at.to_string(), map })
    }

    fn scalar(&self, key: &str, errors: &mut Vec<String>) -> Option<String> {
        match self.map.get(key)? {
            Yaml::Scalar(text) if !unquoted(text).is_empty() => Some(unquoted(text).to_string()),
            Yaml::Scalar(_) => {
                errors.push(format!("{}.{key}: empty", self.at));
                None
            }
            _ => {
                errors.push(format!("{}.{key}: expected a single value", self.at));
                None
            }
        }
    }

    fn required(&self, key: &str, errors: &mut Vec<String>) -> Option<String> {
        if !self.map.contains_key(key) {
            errors.push(format!("{}: '{key}' is missing", self.at));
            return None;
        }
        self.scalar(key, errors)
    }

    fn number<T: std::str::FromStr + PartialOrd + std::fmt::Display + Copy>(
        &self,
        key: &str,
        range: (T, T),
        errors: &mut Vec<String>,
    ) -> Option<T> {
        let text = self.scalar(key, errors)?;
        match text.parse::<T>() {
            Ok(n) if n >= range.0 && n <= range.1 => Some(n),
            _ => {
                errors.push(format!("{}.{key}: '{text}' is not a number from {} to {}", self.at, range.0, range.1));
                None
            }
        }
    }

    fn list(&self, key: &str, errors: &mut Vec<String>) -> Vec<String> {
        match self.map.get(key) {
            None => Vec::new(),
            Some(Yaml::List(items)) => items.iter().map(|i| unquoted(i).to_string()).collect(),
            // One value is a list of one.
            Some(Yaml::Scalar(text)) if !unquoted(text).is_empty() => vec![unquoted(text).to_string()],
            Some(_) => {
                errors.push(format!("{}.{key}: expected a list, as [a, b]", self.at));
                Vec::new()
            }
        }
    }
}

impl System {
    /// The system `text` describes, or every mistake in it.
    pub fn parse(text: &str) -> Result<System, Vec<String>> {
        let root = parse(text).map_err(|e| vec![e])?;
        let mut errors = Vec::new();
        let top = [
            "system",
            "domain",
            "leader",
            "start_timeout",
            "environment",
            "build",
            "build_on",
            "security",
            "access",
            "machines",
            "external",
            "multi",
            "chains",
            "closed",
        ];
        let Some(f) = Fields::new("the file", &root, &top, &mut errors) else { return Err(errors) };
        let name = f.required("system", &mut errors).unwrap_or_default();
        if !name.is_empty() && !is_name(&name) {
            errors.push(format!("system: '{name}' may only have letters, digits, '_' and '-'"));
        }
        let domain = f.number("domain", (0u32, 232u32), &mut errors).unwrap_or(0);
        let leader = f.scalar("leader", &mut errors);
        if let Some(l) = &leader {
            if l.contains(char::is_whitespace) {
                errors.push(format!("leader: '{l}' is not a component name"));
            }
        }
        let start_timeout = f.number("start_timeout", (1u32, 3600u32), &mut errors).unwrap_or(60);
        let environment = f.scalar("environment", &mut errors).unwrap_or_else(|| "default".to_string());
        let build = f.list("build", &mut errors);
        let build_on = f.scalar("build_on", &mut errors).unwrap_or_else(|| "robot".to_string());
        if !["robot", "here"].contains(&build_on.as_str()) {
            errors.push(format!("build_on: '{build_on}' is not robot or here"));
        }
        let security = match f.scalar("security", &mut errors).as_deref() {
            None | Some("off" | "false") => false,
            Some("on" | "true") => true,
            Some(other) => {
                errors.push(format!("security: '{other}' is not on or off"));
                false
            }
        };
        let mut access = crate::access::Access::new();
        match f.map.get("access") {
            None => {}
            Some(Yaml::Map(entries)) => {
                if !security {
                    errors.push("access: it needs security: on (the machines are known by their certificates)".into());
                }
                for (machine, node) in entries {
                    let at = format!("access.{machine}");
                    if crate::security::valid_member(machine).is_err() {
                        errors.push(format!("{at}: '{machine}' is not the name of a machine"));
                    }
                    let keys = ["publish", "subscribe", "call", "serve", "rewire"];
                    let Some(r) = Fields::new(&at, node, &keys, &mut errors) else { continue };
                    let mut lists: Vec<Vec<String>> = Vec::new();
                    for key in keys {
                        let names = r.list(key, &mut errors);
                        for name in &names {
                            if let Err(e) = crom_core::policy::valid_pattern(name) {
                                errors.push(format!("{at}.{key}: {e}"));
                            }
                        }
                        lists.push(names);
                    }
                    let [publish, subscribe, call, serve, rewire]: [Vec<String>; 5] =
                        lists.try_into().unwrap_or_default();
                    access
                        .insert(machine.to_string(), crate::access::Rights { publish, subscribe, call, serve, rewire });
                }
            }
            Some(_) => errors.push("access: expected machines by name, each with what it may do".into()),
        }
        let mut machines = Vec::new();
        match f.map.get("machines") {
            None => errors.push("the file: 'machines' is missing: where does the system run?".to_string()),
            Some(Yaml::Map(entries)) if !entries.is_empty() => {
                for (machine, node) in entries {
                    if let Some(m) = Machine::parse(machine, node, &mut errors) {
                        machines.push(m);
                    }
                }
            }
            Some(_) => errors.push("machines: expected one machine or more, by name".to_string()),
        }
        let mut names = |key: &str| {
            let names = f.list(key, &mut errors);
            for name in &names {
                if let Err(e) = crom_core::policy::valid_pattern(name) {
                    errors.push(format!("{key}: {e}"));
                }
            }
            names
        };
        let (external, multi) = (names("external"), names("multi"));
        let closed = match f.scalar("closed", &mut errors).as_deref() {
            None | Some("false" | "off") => false,
            Some("true" | "on") => true,
            Some(other) => {
                errors.push(format!("closed: '{other}' is not true or false"));
                false
            }
        };
        let mut chains = Vec::new();
        match f.map.get("chains") {
            None => {}
            Some(Yaml::Map(entries)) => {
                for (chain, node) in entries {
                    if let Some(c) = Chain::parse(chain, node, &mut errors) {
                        chains.push(c);
                    }
                }
            }
            Some(_) => errors.push("chains: expected chains by name, each with path and max_latency".into()),
        }
        let system = System {
            name,
            domain,
            leader,
            start_timeout,
            environment,
            build,
            build_on,
            security,
            access,
            machines,
            external,
            multi,
            chains,
            closed,
            seal: None,
        };
        if errors.is_empty() {
            Ok(system)
        } else {
            Err(errors)
        }
    }

    /// The machine called `name`, or the only one there is when no name is given.
    pub fn machine(&self, name: Option<&str>) -> Result<&Machine, String> {
        let names = || self.machines.iter().map(|m| m.name.as_str()).collect::<Vec<_>>().join(", ");
        match name {
            Some(name) => self
                .machines
                .iter()
                .find(|m| m.name == name)
                .ok_or_else(|| format!("no machine '{name}' in {FILE} (there are: {})", names())),
            None if self.machines.len() == 1 => Ok(&self.machines[0]),
            None => Err(format!("{FILE} has several machines ({}): say which with --target", names())),
        }
    }
}

impl Chain {
    fn parse(name: &str, node: &Yaml, errors: &mut Vec<String>) -> Option<Chain> {
        let at = format!("chains.{name}");
        let f = Fields::new(&at, node, &["path", "max_latency"], errors)?;
        let path = match f.map.get("path") {
            Some(Yaml::List(_)) => f.list("path", errors),
            None => {
                errors.push(format!("{at}: 'path' is missing"));
                Vec::new()
            }
            Some(_) => {
                errors.push(format!("{at}.path: expected [topic, component, topic, ...]"));
                Vec::new()
            }
        };
        if !path.is_empty() && (path.len() < 3 || path.len() % 2 == 0) {
            errors.push(format!("{at}.path: expected [topic, component, topic, ...]: it starts and ends with a topic"));
        }
        for (i, item) in path.iter().enumerate() {
            let what = if i % 2 == 0 { "topic" } else { "component" };
            if crom_core::names::resolve("/", "crom", item).ok().as_deref() != Some(item.as_str()) {
                errors.push(format!("{at}.path: '{item}' is not the full name of a {what} (as /scan)"));
            }
        }
        let max_latency = match f.required("max_latency", errors) {
            Some(text) => match crate::check::duration(&text) {
                Ok(d) if !d.is_zero() => d,
                _ => {
                    errors.push(format!("{at}.max_latency: '{text}' is not a duration, as 30ms"));
                    std::time::Duration::ZERO
                }
            },
            None => std::time::Duration::ZERO,
        };
        Some(Chain { name: name.to_string(), path, max_latency })
    }
}

impl Machine {
    fn parse(name: &str, node: &Yaml, errors: &mut Vec<String>) -> Option<Machine> {
        let at = format!("machines.{name}");
        if !is_name(name) {
            errors.push(format!("{at}: a machine name may only have letters, digits, '_' and '-'"));
        }
        let f = Fields::new(
            &at,
            node,
            &["ssh", "platform", "root", "clock", "time_reference", "network", "processes", "cromd"],
            errors,
        )?;
        let ssh = f.required("ssh", errors).unwrap_or_default();
        if let (false, Err(e)) = (ssh.is_empty(), super::remote::Target::parse(&ssh)) {
            errors.push(format!("{at}.ssh: {e}"));
        }
        let platform = f.scalar("platform", errors).unwrap_or_else(|| "linux-64".to_string());
        if !PLATFORMS.contains(&platform.as_str()) {
            errors.push(format!("{at}.platform: '{platform}' is not one of {}", PLATFORMS.join(", ")));
        }
        let root = f.scalar("root", errors).unwrap_or_else(|| "~/crom".to_string());
        if !(root.starts_with('/') || root.starts_with("~/"))
            || root.contains(['\'', '"', '\\', '$', '`', '%', '\n'])
            || root.contains(char::is_whitespace)
        {
            errors.push(format!(
                "{at}.root: '{root}' must be an absolute path or start with ~/, without spaces or quotes"
            ));
        }
        let clock = f.scalar("clock", errors).unwrap_or_else(|| "system".to_string());
        if !["auto", "system", "sim"].contains(&clock.as_str()) {
            errors.push(format!("{at}.clock: '{clock}' is not auto, system or sim"));
        }
        let time_reference = match f.scalar("time_reference", errors).as_deref() {
            None | Some("false") => false,
            Some("true") => true,
            Some(other) => {
                errors.push(format!("{at}.time_reference: '{other}' is not true or false"));
                false
            }
        };
        let (mut export, mut import) = (None, None);
        if let Some(node) = f.map.get("network") {
            if let Some(n) = Fields::new(&format!("{at}.network"), node, &["export", "import"], errors) {
                for (key, target) in [("export", &mut export), ("import", &mut import)] {
                    if !n.map.contains_key(key) {
                        continue;
                    }
                    let names = n.list(key, errors);
                    for name in &names {
                        if let Err(e) = crom_core::policy::valid_pattern(name) {
                            errors.push(format!("{at}.network.{key}: {e}"));
                        }
                    }
                    *target = Some(names);
                }
            }
        }
        let mut processes = Vec::new();
        match f.map.get("processes") {
            None => errors.push(format!("{at}: 'processes' is missing: what runs on it?")),
            Some(Yaml::Map(entries)) if !entries.is_empty() => {
                for (process, node) in entries {
                    if let Some(p) = Process::parse(&format!("{at}.processes.{process}"), process, node, errors) {
                        processes.push(p);
                    }
                }
            }
            Some(_) => errors.push(format!("{at}.processes: expected one process or more, by name")),
        }
        let processes = in_order(&at, processes, errors);
        let at_cromd = format!("{at}.cromd");
        let cromd = match f.map.get("cromd") {
            None => Scheduling::default(),
            Some(node) => match Fields::new(&at_cromd, node, &["realtime", "nice", "cpus", "memory"], errors) {
                Some(c) => scheduling(&at_cromd, &c, errors),
                None => Scheduling::default(),
            },
        };
        Some(Machine {
            name: name.to_string(),
            ssh,
            platform,
            root,
            clock,
            time_reference,
            export,
            import,
            processes,
            cromd,
        })
    }
}

impl Process {
    fn parse(at: &str, name: &str, node: &Yaml, errors: &mut Vec<String>) -> Option<Process> {
        if !is_name(name) {
            errors.push(format!("{at}: a process name may only have letters, digits, '_' and '-'"));
        }
        if name == "cromd" {
            errors.push(format!("{at}: 'cromd' is the daemon every machine has: choose another name"));
        }
        let keys = ["run", "after", "realtime", "nice", "cpus", "memory", "env", "describe"];
        let f = Fields::new(at, node, &keys, errors)?;
        let run = f.required("run", errors).unwrap_or_default();
        if run.contains('\n') {
            errors.push(format!("{at}.run: one line"));
        }
        let after = f.list("after", errors);
        let Scheduling { realtime, nice, cpus, memory } = scheduling(at, &f, errors);
        let mut env = Vec::new();
        match f.map.get("env") {
            None => {}
            Some(Yaml::Map(entries)) => {
                for (key, value) in entries {
                    let valid = !key.is_empty()
                        && !key.starts_with(|c: char| c.is_ascii_digit())
                        && key.chars().all(|c| c.is_ascii_alphanumeric() || c == '_');
                    match value {
                        Yaml::Scalar(v) if valid && !v.contains('\n') => {
                            env.push((key.clone(), unquoted(v).to_string()));
                        }
                        _ if !valid => errors.push(format!("{at}.env: '{key}' is not a variable name")),
                        _ => errors.push(format!("{at}.env.{key}: expected one value")),
                    }
                }
            }
            Some(_) => errors.push(format!("{at}.env: expected NAME: value below it")),
        }
        let describe = match f.scalar("describe", errors).as_deref() {
            None | Some("run" | "yes" | "true") => Describe::Run,
            Some("no" | "false") => Describe::No,
            Some(file) if file.contains('\n') => {
                errors.push(format!("{at}.describe: one line"));
                Describe::No
            }
            Some(file) => Describe::File(file.to_string()),
        };
        Some(Process { name: name.to_string(), run, after, realtime, nice, cpus, memory, env, describe })
    }
}

// The processes in an order where each one comes after those it waits for; the order of
// the file otherwise. Waiting for one that is not there, or in a circle, is an error.
fn in_order(at: &str, processes: Vec<Process>, errors: &mut Vec<String>) -> Vec<Process> {
    let names: BTreeSet<&str> = processes.iter().map(|p| p.name.as_str()).collect();
    let mut fine = true;
    for p in &processes {
        for a in &p.after {
            if a == &p.name {
                errors.push(format!("{at}.processes.{}: it cannot wait for itself", p.name));
                fine = false;
            } else if !names.contains(a.as_str()) {
                let known = names.iter().copied().collect::<Vec<_>>().join(", ");
                errors
                    .push(format!("{at}.processes.{}: waits for '{a}', which is not a process here ({known})", p.name));
                fine = false;
            }
        }
    }
    if !fine {
        return processes;
    }
    let mut placed: Vec<Process> = Vec::new();
    let mut left = processes;
    while !left.is_empty() {
        let ready = left.iter().position(|p| p.after.iter().all(|a| placed.iter().any(|q| &q.name == a)));
        match ready {
            Some(i) => placed.push(left.remove(i)),
            None => {
                let circle = left.iter().map(|p| p.name.as_str()).collect::<Vec<_>>().join(", ");
                errors.push(format!("{at}.processes: {circle} wait for each other in a circle"));
                placed.extend(left);
                break;
            }
        }
    }
    placed
}
