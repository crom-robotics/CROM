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
    /// The packages built, with what they need of the workspace; none means all of it.
    pub build: Vec<String>,
    /// Where they are built: `here` (the default: as conda packages for the platform of the
    /// robot, which only unpacks them) or `robot` (there, with colcon: what changed builds fast).
    pub build_on: String,
    /// Where its ROS 2 packages come from, when it says so (D-200).
    pub ros: Ros,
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
    /// The order and the activation of activities (D-49 (2)): nothing declared, each as
    /// its code says.
    pub schedule: ScheduleDecl,
    /// How long the step of each activity takes at most, measured where it runs (D-99).
    pub budgets: std::collections::BTreeMap<String, std::time::Duration>,
    /// The most each guarded state is held, by its name (D-139): the blocking crom check
    /// counts on, above what its code declares.
    pub sections: std::collections::BTreeMap<String, std::time::Duration>,
    /// The most each holder holds a guarded state, by the state and the holder (D-139): a
    /// section declared per holder (`nav_state*: {/system_node:goals: 100us, slow: 550us}`), over
    /// `sections` for that holder; zero: it never holds it.
    pub sections_by: Holds,
    /// The jitter of activations and the cost of a switch, for every machine that does not
    /// say its own (D-139).
    pub timing: Option<crate::check::timing::Timing>,
    /// The table of each machine, made by `crom check` when deploying (D-49 (2)).
    pub tables: std::collections::BTreeMap<String, crom::schedule::Table>,
    /// Only what was checked runs (D-48): deploy checks, seals, and every cromd keeps to it.
    pub closed: bool,
    /// The seal of a closed system, made by `crom deploy` from `crom check` (not in the file).
    pub seal: Option<crom::sealed::Sealed>,
    /// Its modes (D-105), active components in the order of the file.
    pub modes: Option<crom::modes::Table>,
    /// The machine whose daemon keeps the modes, found by `crom check` when deploying (not
    /// in the file).
    pub modes_machine: Option<String>,
    /// Its components take the faults `crom fault` declares, sealed or not (D-106).
    pub faults: bool,
    /// Its black box, on every machine (D-109); off if not declared.
    pub blackbox: Option<crom::blackbox::Settings>,
    /// Topics whose messages are checked, on every machine (D-110).
    pub integrity: Vec<String>,
    /// How long the messages of some topics are good for after they are published, on every
    /// machine (Aud-8): what `Options::valid_for` says, for every writer of the topic.
    pub valid_for: BTreeMap<String, std::time::Duration>,
    /// The components put back to work when they fall, and how often (D-112).
    pub restart: crom::supervise::Table,
    /// How often systemd may start each process again, by machine and process: found by
    /// `crom check` when deploying, from the components it runs (not in the file).
    pub restart_units: BTreeMap<(String, String), crom::supervise::Policy>,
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
    /// What the network adds where the chain goes from one machine to another (D-99).
    pub network: Option<std::time::Duration>,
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
    /// How many processors it has, when said (D-99: what crom check plans on).
    pub cores: Option<u32>,
    /// The size of its `/dev/shm`, as `2G` (D-102: what its slots fit in).
    pub shm: Option<u64>,
    /// Its jitter of activations and cost of a switch, measured there (D-139).
    pub timing: Option<crate::check::timing::Timing>,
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
    /// Its memory limit, in bytes.
    pub memory: Option<u64>,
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
    let memory = f.size("memory", (1, u64::MAX), errors);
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
    /// Its memory limit, in bytes.
    pub memory: Option<u64>,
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

    // Yes or no, as everywhere (`crom_core::units::flag`).
    fn flag(&self, key: &str, errors: &mut Vec<String>) -> Option<bool> {
        let text = self.scalar(key, errors)?;
        crom_core::units::flag(&text).map_err(|e| errors.push(format!("{}.{key}: {e}", self.at))).ok()
    }

    // A size from `range.0` to `range.1` bytes (`crom_core::units::size`).
    fn size(&self, key: &str, range: (u64, u64), errors: &mut Vec<String>) -> Option<u64> {
        let text = self.scalar(key, errors)?;
        crom_core::units::size_in(&text, range.0, range.1)
            .map_err(|e| errors.push(format!("{}.{key}: {e}", self.at)))
            .ok()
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

/// Where the ROS 2 packages of a system come from (`ros:`, D-200): in the workspace, so that
/// whoever deploys it sends the same release. What it does not say is read as before it
/// could: the `robostack-<distro>` channel of its `pixi.toml`.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Ros {
    /// Its ROS 2 distribution.
    pub distro: Option<String>,
    /// Its channels, first first; `{distro}` is the distribution. None: the defaults.
    pub channels: Vec<String>,
}

impl Ros {
    fn parse(node: &Yaml, errors: &mut Vec<String>) -> Ros {
        let Some(f) = Fields::new("ros", node, &["distro", "channels"], errors) else { return Ros::default() };
        let distro = f.scalar("distro", errors);
        if let Some(d) = distro.as_deref().filter(|d| !crom_core::settings::is_distro(d)) {
            errors.push(format!("ros.distro: '{d}' is not the name of a distribution (as jazzy, rolling)"));
        }
        let channels = f.list("channels", errors);
        if let Some(bad) = channels.iter().find(|c| !crom_core::settings::is_channel(c)) {
            errors.push(format!("ros.channels: '{bad}' is not a channel"));
        }
        Ros { distro, channels }
    }

    /// Its distribution: the one it says, else that of the RoboStack channel of `manifest`
    /// (the `pixi.toml` of the workspace).
    pub fn distro_in(&self, manifest: &str) -> Result<String, String> {
        self.distro.clone().or_else(|| super::packages::distro_of(manifest)).ok_or_else(|| {
            "no ROS 2 distribution: say `ros: {distro: <name>}` in crom.system.yaml, or use a              robostack-<distro> channel in pixi.toml"
                .to_string()
        })
    }

    /// Its channels for `distro`, as a manifest of pixi lists them.
    pub fn channels_for(&self, distro: &str) -> String {
        if self.channels.is_empty() {
            let defaults: Vec<String> = crom_core::settings::CHANNELS.iter().map(|c| c.to_string()).collect();
            return crom_core::settings::channels_for(&defaults, distro);
        }
        crom_core::settings::channels_for(&self.channels, distro)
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
            "ros",
            "security",
            "access",
            "machines",
            "external",
            "multi",
            "chains",
            "closed",
            "schedule",
            "budgets",
            "sections",
            "timing",
            "modes",
            "faults",
            "blackbox",
            "integrity",
            "valid_for",
            "restart",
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
        let build_on = f.scalar("build_on", &mut errors).unwrap_or_else(|| "here".to_string());
        if !["robot", "here"].contains(&build_on.as_str()) {
            errors.push(format!("build_on: '{build_on}' is not robot or here"));
        }
        let ros = f.map.get("ros").map(|node| Ros::parse(node, &mut errors)).unwrap_or_default();
        let security = f.flag("security", &mut errors).unwrap_or(false);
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
                    let mut allowed = keys.to_vec();
                    allowed.extend(["modes", "role"]);
                    let Some(r) = Fields::new(&at, node, &allowed, &mut errors) else { continue };
                    // A role (D-140): `viewer` sees everything and changes nothing; `operator`
                    // (the default) may do everything. What is listed wins over the role.
                    let role = r.scalar("role", &mut errors);
                    let viewer = match role.as_deref() {
                        None | Some("operator") => false,
                        Some("viewer") => true,
                        Some(other) => {
                            errors.push(format!("{at}.role: '{other}' is not a role (viewer or operator)"));
                            false
                        }
                    };
                    let given = |key: &str| r.map.contains_key(key);
                    if role.as_deref() == Some("operator") && !keys.iter().chain(["modes"].iter()).any(|k| given(k)) {
                        // An operator with nothing listed may do everything: as a machine not named.
                        continue;
                    }
                    // Machines whose mode it may change: their names, or `*`.
                    let modes = r.list("modes", &mut errors);
                    for m in &modes {
                        let plain = m.replace('*', "x");
                        if m != "*" && crate::security::valid_member(&plain).is_err() {
                            errors.push(format!("{at}.modes: '{m}' is not the name of a machine (or *)"));
                        }
                    }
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
                    let mut subscribe = subscribe;
                    let look = viewer && !given("call");
                    if viewer && !given("subscribe") {
                        subscribe = vec!["/*".to_string()];
                    }
                    access.insert(
                        machine.to_string(),
                        crate::access::Rights { publish, subscribe, call, serve, rewire, modes, look },
                    );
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
        let closed = f.flag("closed", &mut errors).unwrap_or(false);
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
        let schedule = match f.map.get("schedule") {
            None => ScheduleDecl::default(),
            Some(node) => ScheduleDecl::parse(node, &mut errors),
        };
        let budgets = match f.map.get("budgets") {
            None => std::collections::BTreeMap::new(),
            Some(node) => budgets(node, &mut errors),
        };
        let (sections, sections_by) = match f.map.get("sections") {
            None => Default::default(),
            Some(node) => sections(node, &mut errors),
        };
        let timing = f.map.get("timing").map(|node| timing("timing", node, &mut errors));
        let modes = f.map.get("modes").and_then(|node| modes(node, &mut errors));
        let faults = match f.scalar("faults", &mut errors).as_deref() {
            None => false,
            Some("allowed") => true,
            Some(other) => {
                errors.push(format!("faults: '{other}' is not allowed (or leave it out)"));
                false
            }
        };
        let blackbox = f.map.get("blackbox").and_then(|node| blackbox(node, &mut errors));
        // Topics by their full names: what is checked is said one by one, no patterns.
        let integrity = f.list("integrity", &mut errors);
        for topic in &integrity {
            if let Err(e) = crom::names::validate_fqn(topic) {
                errors.push(format!("integrity: '{topic}' is not the full name of a topic: {e}"));
            }
        }
        let valid_for = f.map.get("valid_for").map(|node| valid_for(node, &mut errors)).unwrap_or_default();
        let restart = f.map.get("restart").map(|node| restart(node, &mut errors)).unwrap_or_default();
        let system = System {
            name,
            domain,
            leader,
            start_timeout,
            environment,
            build,
            build_on,
            ros,
            security,
            access,
            machines,
            external,
            multi,
            chains,
            closed,
            schedule,
            budgets,
            sections,
            sections_by,
            timing,
            tables: std::collections::BTreeMap::new(),
            seal: None,
            modes,
            modes_machine: None,
            faults,
            blackbox,
            integrity,
            valid_for,
            restart,
            restart_units: BTreeMap::new(),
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

/// What `schedule:` declares (D-49 (2)).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ScheduleDecl {
    /// The orders, by name.
    pub orders: Vec<Order>,
    /// Activities run when their input has new data.
    pub activation: Vec<Activation>,
}

/// An activity run when its input has new data (`<activity>: on <topic>`, or with how often at
/// most: `{ on: <topic>, at_most: <hz> }`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Activation {
    /// `/component` or `/component:activity`.
    pub activity: String,
    /// The topic whose data wakes it.
    pub topic: String,
    /// The least time between two activations (`at_most`, times per second): what the analysis
    /// takes as its arrival, and what the runtime keeps; `None`: not said, not analysable.
    pub at_most: Option<std::time::Duration>,
}

/// Activities run one after another in every period.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Order {
    /// Its name in the file.
    pub name: String,
    /// The activities, in their order: `/component` or `/component:activity`.
    pub activities: Vec<String>,
    /// The period of all, if the file says it; otherwise the one they declare.
    pub period: Option<std::time::Duration>,
}

/// Whether `name` names an activity: the full name of a component, and `:activity` if not
/// its main one.
pub fn is_activity(name: &str) -> bool {
    crom::names::Activity::parse(name).is_ok()
}

impl ScheduleDecl {
    fn parse(node: &Yaml, errors: &mut Vec<String>) -> ScheduleDecl {
        let mut decl = ScheduleDecl::default();
        let Yaml::Map(entries) = node else {
            errors.push("schedule: expected orders by name (each with order: [...]) and activation".into());
            return decl;
        };
        let mut seen: Vec<String> = Vec::new();
        let mut once = |activity: &str, at: &str, errors: &mut Vec<String>| {
            if seen.iter().any(|s| s == activity) {
                errors.push(format!("{at}: {activity} is scheduled twice: one order or one activation each"));
            }
            seen.push(activity.to_string());
        };
        for (name, node) in entries {
            if name == "activation" {
                let Yaml::Map(items) = node else {
                    errors.push("schedule.activation: expected <activity>: on <topic>".into());
                    continue;
                };
                for (activity, how) in items {
                    let at = format!("schedule.activation.{activity}");
                    let (topic, at_most) = match how {
                        Yaml::Scalar(text) => (text.strip_prefix("on ").map(str::trim).map(str::to_string), None),
                        Yaml::Map(_) => match Fields::new(&at, how, &["on", "at_most"], errors) {
                            Some(f) => {
                                let at_most = f.scalar("at_most", errors).and_then(|t| match crom::contract::gap_of_hz(&t) {
                                    Ok(gap) => Some(gap),
                                    Err(_) => {
                                        errors.push(format!(
                                            "{at}.at_most: '{t}' is not a rate in hertz (times per second, one a day to 1e9)"
                                        ));
                                        None
                                    }
                                });
                                (f.required("on", errors), at_most)
                            }
                            None => continue,
                        },
                        _ => (None, None),
                    };
                    let Some(topic) = topic else {
                        // A mapping without `on` was already said.
                        if !matches!(how, Yaml::Map(_)) {
                            errors.push(format!(
                                "{at}: expected on <topic>, as on /goals, or {{ on: /goals, at_most: 20 }}"
                            ));
                        }
                        continue;
                    };
                    if !is_activity(activity) {
                        errors.push(format!("{at}: '{activity}' is not an activity (as /planner or /controller:rt)"));
                    }
                    if crom::names::resolve("/", "crom", &topic).ok().as_deref() != Some(topic.as_str()) {
                        errors.push(format!("{at}: '{topic}' is not the full name of a topic (as /goals)"));
                    }
                    once(activity, &at, errors);
                    decl.activation.push(Activation { activity: activity.clone(), topic, at_most });
                }
                continue;
            }
            let at = format!("schedule.{name}");
            if !is_name(name) {
                errors.push(format!("{at}: the name of an order may only have letters, digits, '_' and '-'"));
            }
            let Some(f) = Fields::new(&at, node, &["order", "period"], errors) else { continue };
            let activities = match f.map.get("order") {
                Some(Yaml::List(_)) => f.list("order", errors),
                _ => {
                    errors.push(format!("{at}: expected order: [activity, activity, ...]"));
                    Vec::new()
                }
            };
            if activities.len() == 1 {
                errors.push(format!("{at}.order: one activity is no order: at least two"));
            }
            for a in &activities {
                if !is_activity(a) {
                    errors.push(format!("{at}.order: '{a}' is not an activity (as /localizer or /controller:rt)"));
                }
                once(a, &at, errors);
            }
            let period = f.scalar("period", errors).and_then(|text| match crate::check::duration(&text) {
                Ok(d) if !d.is_zero() => Some(d),
                _ => {
                    errors.push(format!("{at}.period: '{text}' is not a duration, as 10ms"));
                    None
                }
            });
            decl.orders.push(Order { name: name.clone(), activities, period });
        }
        decl
    }
}

// `blackbox: on`, or with what it keeps: `{ size: 64M, incidents: 50, dir: /var/lib/box }`.
fn blackbox(node: &Yaml, errors: &mut Vec<String>) -> Option<crom::blackbox::Settings> {
    if let Yaml::Scalar(text) = node {
        return match crom_core::units::flag(&unquoted(text)) {
            Ok(true) => Some(crom::blackbox::Settings::default()),
            Ok(false) => None,
            Err(e) => {
                errors.push(format!("blackbox: {e} (or its size, incidents and dir)"));
                None
            }
        };
    }
    let f = Fields::new("blackbox", node, &["size", "incidents", "dir"], errors)?;
    let mut settings = crom::blackbox::Settings {
        size: f.size("size", (1 << 20, 64 << 30), errors),
        incidents: f.number("incidents", (1usize, 10_000), errors),
        ..Default::default()
    };
    if let Some(dir) = f.scalar("dir", errors) {
        if dir.starts_with('/') {
            settings.dir = Some(std::path::PathBuf::from(dir));
        } else {
            errors.push(format!("blackbox.dir: '{dir}' is not an absolute path (it is on the machine)"));
        }
    }
    Some(settings)
}

// `budgets: { /controller_node:rt: 2ms }`: activities and how long their step takes at most.
fn budgets(node: &Yaml, errors: &mut Vec<String>) -> std::collections::BTreeMap<String, std::time::Duration> {
    let mut out = std::collections::BTreeMap::new();
    let Yaml::Map(entries) = node else {
        errors.push("budgets: expected activities and durations, as /controller_node:rt: 2ms".into());
        return out;
    };
    for (activity, value) in entries {
        if !is_activity(activity) {
            errors.push(format!("budgets: '{activity}' is not an activity (/component or /component:activity)"));
            continue;
        }
        match value {
            Yaml::Scalar(text) => match crate::check::duration(&unquoted(text)) {
                Ok(d) if !d.is_zero() => {
                    out.insert(activity.clone(), d);
                }
                _ => errors.push(format!("budgets.{activity}: '{text}' is not a duration, as 2ms")),
            },
            _ => errors.push(format!("budgets.{activity}: expected a duration, as 2ms")),
        }
    }
    out
}

/// The most each holder holds each guarded state: by state, then by holder.
pub type Holds = std::collections::BTreeMap<String, std::collections::BTreeMap<String, std::time::Duration>>;

// `sections:` (D-139): guarded states by name, each with the most it is held by any holder
// (`costmap: 300us`) or by each holder named (`costmap: {/map:paint: 300us, slow: 0}`). A holder
// is named as everywhere: an activity `/component:activity`, a component `/component` (its own
// thread), or a chain by its name; zero says it never holds it.
fn sections(node: &Yaml, errors: &mut Vec<String>) -> (std::collections::BTreeMap<String, std::time::Duration>, Holds) {
    let (mut all, mut by) = (std::collections::BTreeMap::new(), Holds::new());
    let Yaml::Map(entries) = node else {
        errors.push("sections: expected guarded states and durations, as costmap: 300us".into());
        return (all, by);
    };
    for (name, value) in entries {
        if let Err(why) = crom::describe::guarded_name(name) {
            errors.push(format!("sections: {why}"));
            continue;
        }
        match value {
            Yaml::Scalar(text) => match crate::check::duration(&unquoted(text)) {
                Ok(d) if !d.is_zero() => {
                    all.insert(name.clone(), d);
                }
                _ => errors.push(format!("sections.{name}: '{text}' is not a duration, as 300us")),
            },
            Yaml::Map(holders) if !holders.is_empty() => {
                let mine = by.entry(name.clone()).or_default();
                for (holder, value) in holders {
                    let at = format!("sections.{name}.{holder}");
                    if !is_activity(holder) && crom::names::validate_token(holder).is_err() {
                        errors.push(format!(
                            "{at}: '{holder}' names no holder (an activity /component:activity, a component \
                             /component, or a chain)"
                        ));
                        continue;
                    }
                    let text = match value {
                        Yaml::Scalar(text) => unquoted(text).into_owned(),
                        _ => String::new(),
                    };
                    let hold =
                        if text.trim() == "0" { Ok(std::time::Duration::ZERO) } else { crate::check::duration(&text) };
                    match hold {
                        Ok(d) => {
                            mine.insert(holder.clone(), d);
                        }
                        Err(_) => errors.push(format!("{at}: '{text}' is not a duration, as 300us (0: never held)")),
                    }
                }
            }
            _ => errors.push(format!(
                "sections.{name}: expected a duration (300us), or holders and durations ({{/map:paint: 300us}})"
            )),
        }
    }
    (all, by)
}

// `timing:` (D-139): `jitter` and `switch`, each a duration (zero allowed: measured as none).
fn timing(at: &str, node: &Yaml, errors: &mut Vec<String>) -> crate::check::timing::Timing {
    let mut out = crate::check::timing::Timing::default();
    let Some(f) = Fields::new(at, node, &["jitter", "switch"], errors) else { return out };
    for (key, target) in [("jitter", &mut out.jitter), ("switch", &mut out.switch)] {
        if let Some(text) = f.scalar(key, errors) {
            match crate::check::duration(&text) {
                Ok(d) => *target = d,
                Err(_) => errors.push(format!("{at}.{key}: '{text}' is not a duration, as 50us")),
            }
        }
    }
    out
}

// `valid_for:` (Aud-8): topics by full name, each with how long its messages are good for.
fn valid_for(node: &Yaml, errors: &mut Vec<String>) -> BTreeMap<String, std::time::Duration> {
    let mut out = BTreeMap::new();
    let Yaml::Map(entries) = node else {
        errors.push("valid_for: expected topics and durations, as /cmd_vel: 300ms".into());
        return out;
    };
    for (topic, value) in entries {
        if let Err(e) = crom::names::validate_fqn(topic) {
            errors.push(format!("valid_for: '{topic}' is not the full name of a topic: {e}"));
            continue;
        }
        match value {
            Yaml::Scalar(text) => match crate::check::duration(&unquoted(text)) {
                Ok(d) if !d.is_zero() => {
                    out.insert(topic.clone(), d);
                }
                _ => errors.push(format!("valid_for.{topic}: '{text}' is not a duration, as 300ms")),
            },
            _ => errors.push(format!("valid_for.{topic}: expected a duration, as 300ms")),
        }
    }
    out
}

// `restart:` (D-112): components by full name, each with `max` restarts in `within`, and
// the `grace` its process has to come back (5 s if not said).
fn restart(node: &Yaml, errors: &mut Vec<String>) -> crom::supervise::Table {
    let mut table = crom::supervise::Table::default();
    let Yaml::Map(entries) = node else {
        errors.push("restart: expected components by name, each with max and within".into());
        return table;
    };
    for (component, value) in entries {
        let at = format!("restart.{component}");
        if let Err(e) = crom::names::validate_fqn(component) {
            errors.push(format!("{at}: not the full name of a component: {e}"));
            continue;
        }
        let Some(f) = Fields::new(&at, value, &["max", "within", "grace"], errors) else { continue };
        let duration = |key: &str, errors: &mut Vec<String>| match f.scalar(key, errors) {
            None => None,
            Some(text) => match crate::check::duration(&text) {
                Ok(d) => Some(d),
                Err(_) => {
                    errors.push(format!("{at}.{key}: '{text}' is not a duration, as 60s"));
                    None
                }
            },
        };
        let (max, within, grace) = (f.scalar("max", errors), duration("within", errors), duration("grace", errors));
        let (Some(max), Some(within)) = (max, within) else {
            errors.push(format!("{at}: it needs max and within (as max: 3, within: 60s)"));
            continue;
        };
        let Ok(max) = max.parse::<u32>() else {
            errors.push(format!("{at}.max: '{max}' is not a number"));
            continue;
        };
        let policy = crom::supervise::Policy { max, within, grace: grace.unwrap_or(crom::supervise::GRACE) };
        match policy.check() {
            Ok(()) => {
                table.components.insert(component.clone(), policy);
            }
            Err(e) => errors.push(format!("{at}: {e}")),
        }
    }
    table
}

// `modes:` (D-105): modes by name, from the most capable to the safest, each with what is
// active, the parameters it gives and where a failed change to it goes (`fallback`, D-121);
// and `initial`, `safe`, `within`, `settle`, what a rule whose input cannot be read does
// (`on_unknown: keep|act`, D-168) and the rules in `when` (`lost /camera: degraded`,
// `stale /scan 300ms: safe_stop`).
fn modes(node: &Yaml, errors: &mut Vec<String>) -> Option<crom::modes::Table> {
    use crom::modes::{Condition, Mode, Rule, Table};
    const SETTINGS: [&str; 6] = ["initial", "safe", "within", "settle", "on_unknown", "when"];
    let Yaml::Map(entries) = node else {
        errors.push("modes: expected modes by name, each with active and parameters".into());
        return None;
    };
    let before = errors.len();
    let full = |name: &str| crom::names::resolve("/", "crom", name).ok().as_deref() == Some(name);
    let mut table = Table {
        modes: Vec::new(),
        initial: String::new(),
        safe: String::new(),
        within: crom::modes::WITHIN,
        settle: std::time::Duration::ZERO,
        rules: Vec::new(),
        on_unknown: crom::modes::OnUnknown::Keep,
    };
    let scalar = |key: &str, value: &Yaml, errors: &mut Vec<String>| match value {
        Yaml::Scalar(text) if !unquoted(text).is_empty() => Some(unquoted(text).to_string()),
        _ => {
            errors.push(format!("modes.{key}: expected a single value"));
            None
        }
    };
    let mut when = None;
    for (name, value) in entries {
        match name.as_str() {
            "initial" => table.initial = scalar(name, value, errors).unwrap_or_default(),
            "safe" => table.safe = scalar(name, value, errors).unwrap_or_default(),
            "within" => match scalar(name, value, errors).map(|t| crate::check::duration(&t)) {
                Some(Ok(d)) if !d.is_zero() => table.within = d,
                Some(_) => errors.push("modes.within: not a duration, as 500ms".into()),
                None => {}
            },
            "settle" => match scalar(name, value, errors).map(|t| crate::check::duration(&t)) {
                Some(Ok(d)) => table.settle = d,
                Some(Err(_)) => errors.push("modes.settle: not a duration, as 300ms".into()),
                None => {}
            },
            "on_unknown" => match scalar(name, value, errors).map(|t| crom::modes::OnUnknown::from_word(&t)) {
                Some(Some(on)) => table.on_unknown = on,
                Some(None) => {
                    errors.push("modes.on_unknown: keep (the mode, and say it) or act (as if it held)".into())
                }
                None => {}
            },
            "when" => when = Some(value),
            _ => {
                let at = format!("modes.{name}");
                if !is_name(name) {
                    errors.push(format!("{at}: a mode name may only have letters, digits, '_' and '-'"));
                }
                let Some(f) = Fields::new(&at, value, &["active", "parameters", "fallback"], errors) else {
                    continue;
                };
                let fallback = f.scalar("fallback", errors);
                let active = f.list("active", errors);
                for c in &active {
                    if !full(c) {
                        errors.push(format!("{at}.active: '{c}' is not the full name of a component (as /pilot)"));
                    }
                }
                let mut parameters = Vec::new();
                match f.map.get("parameters") {
                    None => {}
                    Some(Yaml::Map(components)) => {
                        for (component, params) in components {
                            if !full(component) {
                                errors.push(format!(
                                    "{at}.parameters: '{component}' is not the full name of a component"
                                ));
                            }
                            let Yaml::Map(values) = params else {
                                errors.push(format!("{at}.parameters.{component}: expected parameters and values"));
                                continue;
                            };
                            for (param, v) in values {
                                let text = match v {
                                    Yaml::Scalar(t) => t.clone(),
                                    Yaml::List(items) => format!("[{}]", items.join(", ")),
                                    Yaml::Map(_) => {
                                        errors.push(format!("{at}.parameters.{component}.{param}: expected a value"));
                                        continue;
                                    }
                                };
                                if text.contains(['\t', '\n']) || param.contains(['\t', '\n']) {
                                    errors.push(format!("{at}.parameters.{component}.{param}: a tab or a new line"));
                                    continue;
                                }
                                parameters.push((component.clone(), param.clone(), text));
                            }
                        }
                    }
                    Some(_) => errors.push(format!("{at}.parameters: expected components, each with its parameters")),
                }
                table.modes.push(Mode { name: name.clone(), active, parameters, fallback });
            }
        }
    }
    if table.modes.is_empty() {
        errors.push(format!("modes: no mode (besides {})", SETTINGS.join(", ")));
        return None;
    }
    if table.initial.is_empty() {
        table.initial = table.modes[0].name.clone();
    }
    if table.safe.is_empty() {
        table.safe = table.modes[table.modes.len() - 1].name.clone();
    }
    match when {
        None => {}
        Some(Yaml::Map(rules)) => {
            for (condition, go) in rules {
                let at = format!("modes.when.{condition}");
                let go = match go {
                    Yaml::Scalar(t) if !unquoted(t).is_empty() => unquoted(t).to_string(),
                    _ => {
                        errors.push(format!("{at}: expected the mode it goes to"));
                        continue;
                    }
                };
                let words: Vec<&str> = condition.split_whitespace().collect();
                let when = match words.as_slice() {
                    ["lost", component] if full(component) => Condition::Lost(component.to_string()),
                    ["stale", topic, after] if full(topic) => match crate::check::duration(after) {
                        Ok(d) if !d.is_zero() => Condition::Stale(topic.to_string(), d),
                        _ => {
                            errors.push(format!("{at}: '{after}' is not a duration, as 300ms"));
                            continue;
                        }
                    },
                    _ => {
                        errors.push(format!("{at}: expected 'lost /component' or 'stale /topic 300ms'"));
                        continue;
                    }
                };
                table.rules.push(Rule { when, go });
            }
        }
        Some(_) => errors.push("modes.when: expected conditions and modes, as lost /camera: degraded".into()),
    }
    if errors.len() > before {
        return None;
    }
    match table.holds() {
        Ok(()) => Some(table),
        Err(e) => {
            errors.push(format!("modes: {e}"));
            None
        }
    }
}

impl Chain {
    fn parse(name: &str, node: &Yaml, errors: &mut Vec<String>) -> Option<Chain> {
        let at = format!("chains.{name}");
        let f = Fields::new(&at, node, &["path", "max_latency", "network"], errors)?;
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
            if crom::names::resolve("/", "crom", item).ok().as_deref() != Some(item.as_str()) {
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
        let network = f.scalar("network", errors).and_then(|text| match crate::check::duration(&text) {
            Ok(d) => Some(d),
            Err(_) => {
                errors.push(format!("{at}.network: '{text}' is not a duration, as 2ms"));
                None
            }
        });
        Some(Chain { name: name.to_string(), path, max_latency, network })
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
            &[
                "ssh",
                "platform",
                "root",
                "clock",
                "time_reference",
                "network",
                "processes",
                "cromd",
                "cores",
                "shm",
                "timing",
            ],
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
        let cores = f.number("cores", (1u32, 4096u32), errors);
        let shm = f.size("shm", (1, u64::MAX), errors);
        let timing = f.map.get("timing").map(|node| timing(&format!("{at}.timing"), node, errors));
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
            cores,
            shm,
            timing,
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
        if name == "reconcile" {
            errors.push(format!("{at}: 'reconcile' is the unit that finishes a switch at boot: choose another name"));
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
            None | Some("run") => Describe::Run,
            Some(word) if crom_core::units::flag(word) == Ok(true) => Describe::Run,
            Some(word) if crom_core::units::flag(word) == Ok(false) => Describe::No,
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
