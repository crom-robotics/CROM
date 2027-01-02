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

//! Completion of the `crom` command line, for every shell: `crom __complete <n> <words>`
//! says what the word `n` of `words` (the words after `crom`) may be. The scripts of bash,
//! zsh and fish only call it, so they never fall behind the command.
//!
//! Besides commands and flags it completes what lives in the system: topics, nodes,
//! components, parameters, types, and the machines and processes of `crom.system.yaml`.
//! It reads what is on disk and in shared memory; only the parameters of a node are asked
//! for, with a short limit, so a shell never waits.

use crom::DomainTable as _;
use std::path::{Path, PathBuf};
use std::time::Duration;

/// What a word may be.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Reply {
    /// These words (already those that start as the word does).
    Words(Vec<String>),
    /// A file, of this extension if given: the shell lists them.
    Files(Option<&'static str>),
    /// A directory: the shell lists them.
    Dirs,
}

impl Reply {
    /// As `crom __complete` prints it: one word per line, or `@files[:ext]`, or `@dirs`.
    pub fn render(&self) -> String {
        match self {
            Reply::Words(w) => w.iter().map(|w| format!("{w}\n")).collect(),
            Reply::Files(None) => "@files\n".to_string(),
            Reply::Files(Some(ext)) => format!("@files:{ext}\n"),
            Reply::Dirs => "@dirs\n".to_string(),
        }
    }
}

/// How long completion looks for robot profiles: it answers with what it found by then.
pub const PROFILES_WITHIN: std::time::Duration = std::time::Duration::from_millis(300);

/// Where the names of what lives come from (the system, or a test).
pub trait Live {
    /// Topics of the domain, here and outside.
    fn topics(&self) -> Vec<String>;
    /// The types a topic is declared with.
    fn topic_types(&self, topic: &str) -> Vec<String>;
    /// Components of this machine that run cycles (they have a life cycle).
    fn cycle_components(&self) -> Vec<String>;
    /// Nodes that serve parameters.
    fn parameter_nodes(&self) -> Vec<String>;
    /// The parameters of a node; nothing if it does not answer at once.
    fn parameters(&self, node: &str) -> Vec<String>;
    /// Message types installed.
    fn types(&self) -> Vec<String>;
    /// Packages with interfaces installed.
    fn packages(&self) -> Vec<String>;
    /// Machines of a system description, and the processes of each.
    fn machines(&self, file: &Path) -> Vec<(String, Vec<String>)>;
    /// The machines deployed to from this computer (`crom shell`).
    fn deployed(&self) -> Vec<String>;
    /// What `crom deploy init --robot` takes: the profiles found (under `from` only, if
    /// given) and the empty form (D-199).
    fn profiles(&self, _from: Option<&Path>) -> Vec<String> {
        Vec::new()
    }
    /// The modes of the domain (D-105).
    fn modes(&self) -> Vec<String> {
        Vec::new()
    }
    /// The frames told on `/tf` and `/tf_static` (D-90).
    fn frames(&self) -> Vec<String> {
        Vec::new()
    }
    /// The extensions installed (D-107): `foo` for `crom-foo`.
    fn extensions(&self) -> Vec<String> {
        Vec::new()
    }
    /// Components of this machine whose ports can be pointed elsewhere.
    fn remappable(&self) -> Vec<String>;
    /// The ports of one of them, by the name each was declared with.
    fn ports(&self, node: &str) -> Vec<String>;
}

use crate::grammar::{Cmd, Flag, Kind, ROOT};

fn find_flag<'a>(cmd: &'a Cmd, word: &str) -> Option<&'a Flag> {
    cmd.flags.iter().find(|f| f.names.contains(&word))
}

fn starting(words: impl IntoIterator<Item = String>, prefix: &str) -> Reply {
    let mut out: Vec<String> = words.into_iter().filter(|w| w.starts_with(prefix)).collect();
    out.sort();
    out.dedup();
    Reply::Words(out)
}

/// What the word `index` of `words` (the words after `crom`) may be.
pub fn complete(words: &[String], index: usize, live: &dyn Live) -> Reply {
    let current = words.get(index).map_or("", String::as_str);
    let before = &words[..index.min(words.len())];
    // Down the subcommands.
    let mut cmd = &ROOT;
    let mut at = 0;
    while at < before.len() {
        match cmd.subs.iter().find(|c| c.name == before[at]) {
            Some(sub) => {
                cmd = sub;
                at += 1;
            }
            None => break,
        }
    }
    // What was said after it: arguments, flags and their values.
    let mut args: Vec<&str> = Vec::new();
    let mut used: Vec<&'static str> = Vec::new();
    let mut expecting: Option<(Kind, bool)> = None;
    for word in &before[at..] {
        if let Some(f) = find_flag(cmd, word) {
            used.extend(f.names);
            expecting = f.value.map(|(k, _)| (k, f.many));
            continue;
        }
        match expecting {
            Some((_, false)) => expecting = None,
            Some((_, true)) => {}
            None => args.push(word),
        }
    }
    let value_of = |names: &[&str]| -> Option<&str> {
        before.windows(2).rev().find(|w| names.contains(&w[0].as_str())).map(|w| w[1].as_str())
    };
    let context = Context { args: &args, value_of: &value_of, live };
    // The value of a flag.
    if let Some((kind, many)) = expecting {
        if !(many && current.starts_with('-')) {
            let reply = kinds(kind, current, &context);
            return match (many, reply) {
                (true, Reply::Words(mut w)) => {
                    w.extend(flags_left(cmd, &used, current));
                    Reply::Words(w)
                }
                (_, reply) => reply,
            };
        }
    }
    // A flag.
    if current.starts_with('-') {
        return starting(flags_left(cmd, &used, current), current);
    }
    // A subcommand, or an argument (and the flags, when no argument is due).
    let mut words: Vec<String> = cmd.subs.iter().map(|c| c.name.to_string()).collect();
    // The first word: the extensions too (D-107).
    if std::ptr::eq(cmd, &ROOT) {
        words.extend(live.extensions());
    }
    let due = if args.len() < cmd.args.len() {
        Some(cmd.args[args.len()].kind)
    } else if cmd.rest {
        cmd.args.last().map(|a| a.kind)
    } else {
        None
    };
    // A subcommand comes first: after a word that is none, nothing; after flags, flags.
    if !cmd.subs.is_empty() {
        if !args.is_empty() {
            return Reply::Words(Vec::new());
        }
        if at < before.len() {
            return starting(flags_left(cmd, &used, ""), current);
        }
    }
    match due {
        Some(kind) if cmd.subs.is_empty() => kinds(kind, current, &context),
        _ => {
            if cmd.subs.is_empty() || !cmd.flags.is_empty() {
                words.extend(flags_left(cmd, &used, ""));
            }
            starting(words, current)
        }
    }
}

fn flags_left(cmd: &Cmd, used: &[&str], prefix: &str) -> Vec<String> {
    cmd.flags
        .iter()
        .filter(|f| !f.names.iter().any(|n| used.contains(n)))
        .flat_map(|f| f.names.iter())
        .filter(|n| n.starts_with(prefix))
        .map(|n| n.to_string())
        .collect()
}

struct Context<'a> {
    args: &'a [&'a str],
    value_of: &'a dyn Fn(&[&str]) -> Option<&'a str>,
    live: &'a dyn Live,
}

fn kinds(kind: Kind, current: &str, c: &Context<'_>) -> Reply {
    let file = || PathBuf::from((c.value_of)(&["--file"]).unwrap_or(crate::deploy::system::FILE));
    let words: Vec<String> = match kind {
        Kind::Nothing => Vec::new(),
        Kind::Topic => c.live.topics(),
        Kind::TopicType => match c.args.first() {
            Some(topic) => {
                let declared = c.live.topic_types(topic);
                if declared.is_empty() {
                    c.live.types()
                } else {
                    declared
                }
            }
            None => c.live.types(),
        },
        Kind::Cycle => c.live.cycle_components(),
        Kind::Remappable => c.live.remappable(),
        Kind::PortRule => match c.args.first() {
            Some(node) => {
                let given: Vec<&str> = c.args[1..].iter().filter_map(|a| a.split_once(":=").map(|(p, _)| p)).collect();
                c.live
                    .ports(node)
                    .into_iter()
                    .filter(|p| !given.contains(&p.as_str()))
                    .map(|p| format!("{p}:="))
                    .collect()
            }
            None => Vec::new(),
        },
        Kind::ParamNode => c.live.parameter_nodes(),
        // Of the node given first; the names already given are not offered again.
        Kind::Param => match c.args.first() {
            Some(node) => {
                let given = &c.args[1..];
                c.live.parameters(node).into_iter().filter(|p| !given.contains(&p.as_str())).collect()
            }
            None => Vec::new(),
        },
        Kind::Type => c.live.types(),
        Kind::Package => c.live.packages(),
        Kind::Machine => c.live.machines(&file()).into_iter().map(|(m, _)| m).collect(),
        Kind::Deployed => c.live.deployed(),
        Kind::Profile => c.live.profiles((c.value_of)(&["--from"]).map(Path::new)),
        Kind::Mode => c.live.modes(),
        Kind::Frame => c.live.frames(),
        Kind::Process => {
            let target = (c.value_of)(&["--target"]);
            let machines = c.live.machines(&file());
            let only_one = machines.len() == 1;
            machines
                .into_iter()
                .filter(|(m, _)| target.map_or(only_one, |t| t == m))
                .flat_map(|(_, p)| p)
                .chain(std::iter::once("cromd".to_string()))
                .collect()
        }
        Kind::Fixed(list) => list.iter().map(|w| w.to_string()).collect(),
        Kind::Files(ext) => return Reply::Files(ext),
        Kind::Dirs => return Reply::Dirs,
    };
    starting(words, current)
}

/// What lives in this domain and on this disk.
pub struct System {
    domain: Option<crom::Domain>,
    view: std::cell::OnceCell<Option<crate::monitor::View>>,
}

impl System {
    /// The domain of the environment, if it is valid.
    pub fn from_env() -> Self {
        System { domain: crom::Domain::from_env().ok(), view: std::cell::OnceCell::new() }
    }

    fn view(&self) -> Option<&crate::monitor::View> {
        self.view.get_or_init(|| self.domain.as_ref().and_then(|d| crate::monitor::View::take(d).ok())).as_ref()
    }
}

impl Live for System {
    fn topics(&self) -> Vec<String> {
        self.domain
            .as_ref()
            .and_then(|d| crate::topic_list(d, false).ok())
            .map_or_else(Vec::new, |t| t.lines().map(str::to_string).collect())
    }

    fn topic_types(&self, topic: &str) -> Vec<String> {
        let Some(text) = self.domain.as_ref().and_then(|d| crate::topic_list(d, true).ok()) else { return Vec::new() };
        text.lines()
            .filter_map(|l| l.strip_prefix(topic)?.strip_prefix(" [")?.strip_suffix(']').map(str::to_string))
            .flat_map(|types| types.split(", ").map(str::to_string).collect::<Vec<_>>())
            .collect()
    }

    fn cycle_components(&self) -> Vec<String> {
        self.view().map_or_else(Vec::new, |v| v.cycles.iter().map(|c| c.name.clone()).collect())
    }

    fn remappable(&self) -> Vec<String> {
        let Some(domain) = &self.domain else { return Vec::new() };
        crom::remote::ports(domain).into_iter().map(|c| c.node).collect()
    }

    fn ports(&self, node: &str) -> Vec<String> {
        let (Some(domain), Ok(node)) = (&self.domain, crom::names::resolve("/", "crom", node)) else {
            return Vec::new();
        };
        crom::remote::ports(domain)
            .into_iter()
            .filter(|c| c.node == node)
            .flat_map(|c| c.ports)
            .map(|p| p.declared)
            .collect()
    }

    fn parameter_nodes(&self) -> Vec<String> {
        self.view().map_or_else(Vec::new, crate::param::nodes_with_parameters)
    }

    fn frames(&self) -> Vec<String> {
        let Some(domain) = &self.domain else { return Vec::new() };
        let component = crom::Component::builder(&format!("crom_complete_{}", std::process::id()))
            .domain(domain.clone())
            .autostart(false)
            .build();
        // The static ones are there at once; the moving ones, told often, in a moment.
        match component {
            Ok(mut c) => crate::tf::listen(&mut c, Duration::from_millis(300))
                .map(|tf| tf.tree().frames().into_iter().map(str::to_string).collect())
                .unwrap_or_default(),
            Err(_) => Vec::new(),
        }
    }

    fn parameters(&self, node: &str) -> Vec<String> {
        let Some(domain) = &self.domain else { return Vec::new() };
        let Ok(node) = crom::names::resolve("/", "crom", node) else { return Vec::new() };
        let component = crom::Component::builder(&format!("crom_complete_{}", std::process::id()))
            .domain(domain.clone())
            .autostart(false)
            .build();
        match component {
            Ok(mut c) => crate::param::list(&mut c, &node, Duration::from_millis(300)).unwrap_or_default(),
            Err(_) => Vec::new(),
        }
    }

    fn types(&self) -> Vec<String> {
        crate::installed_types(&crom::types::ShareDirs::from_env())
    }

    fn packages(&self) -> Vec<String> {
        let mut out: Vec<String> = crate::installed_interfaces(&crom::types::ShareDirs::from_env())
            .into_iter()
            .filter_map(|t| t.split('/').next().map(str::to_string))
            .collect();
        out.dedup();
        out
    }

    fn extensions(&self) -> Vec<String> {
        crate::extension::all().into_keys().collect()
    }

    fn modes(&self) -> Vec<String> {
        let Some(domain) = &self.domain else { return Vec::new() };
        crom::modes::Table::read(domain)
            .ok()
            .flatten()
            .map_or_else(Vec::new, |t| t.modes.into_iter().map(|m| m.name).collect())
    }

    fn deployed(&self) -> Vec<String> {
        let mut names: Vec<String> = crom_core::routers::all().into_iter().map(|r| r.machine).collect();
        names.sort();
        names.dedup();
        names
    }

    // The search `--list` and `--robot` make, with a limit: a key never waits (D-199).
    fn profiles(&self, from: Option<&Path>) -> Vec<String> {
        use crate::deploy::profiles;
        let settings = crom_core::settings::load().unwrap_or_default();
        let here = std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."));
        let until = std::time::Instant::now() + PROFILES_WITHIN;
        let (found, _) = profiles::search(&profiles::roots_here(from, &settings), settings.depth, Some(until));
        let mut names = vec![profiles::EMPTY.to_string()];
        names.extend(profiles::labels(&found, &here));
        names
    }

    fn machines(&self, file: &Path) -> Vec<(String, Vec<String>)> {
        let Ok(text) = std::fs::read_to_string(file) else { return Vec::new() };
        let Ok(system) = crate::deploy::system::System::parse(&text) else { return Vec::new() };
        system.machines.into_iter().map(|m| (m.name, m.processes.into_iter().map(|p| p.name).collect())).collect()
    }
}

/// The commands of `crom` itself: an extension never takes the place of one (D-107).
pub fn commands() -> Vec<&'static str> {
    let mut names: Vec<&'static str> = ROOT.subs.iter().map(|c| c.name).collect();
    names.extend(["help", "completion", "__complete"]);
    names
}

/// `crom __complete <index> <words>...`: what to print.
pub fn run(args: &[String]) -> String {
    let Some(index) = args.first().and_then(|i| i.parse::<usize>().ok()) else { return String::new() };
    complete(&args[1..], index, &System::from_env()).render()
}

/// The script of a shell: `crom completion bash|zsh|fish`.
pub fn script(shell: &str) -> Option<&'static str> {
    match shell {
        "bash" => Some(include_str!("../completion/crom.bash")),
        "zsh" => Some(include_str!("../completion/crom.zsh")),
        "fish" => Some(include_str!("../completion/crom.fish")),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Fake;

    fn s(v: &[&str]) -> Vec<String> {
        v.iter().map(|w| w.to_string()).collect()
    }

    impl Live for Fake {
        fn topics(&self) -> Vec<String> {
            s(&["/chatter", "/cmd_vel", "/scan", "/tf"])
        }
        fn topic_types(&self, topic: &str) -> Vec<String> {
            match topic {
                "/scan" => s(&["sensor_msgs/msg/LaserScan"]),
                _ => Vec::new(),
            }
        }
        fn cycle_components(&self) -> Vec<String> {
            s(&["metronome", "planner"])
        }
        fn remappable(&self) -> Vec<String> {
            s(&["/fusion", "/listener"])
        }
        fn ports(&self, node: &str) -> Vec<String> {
            match node {
                "/fusion" => s(&["/scan", "/odom", "/fused"]),
                _ => Vec::new(),
            }
        }
        fn parameter_nodes(&self) -> Vec<String> {
            s(&["/planner", "/talker"])
        }
        fn parameters(&self, node: &str) -> Vec<String> {
            match node {
                "/planner" => s(&["max_speed", "max_accel", "frame"]),
                _ => Vec::new(),
            }
        }
        fn types(&self) -> Vec<String> {
            s(&["std_msgs/msg/String", "sensor_msgs/msg/LaserScan", "geometry_msgs/msg/Twist"])
        }
        fn packages(&self) -> Vec<String> {
            s(&["geometry_msgs", "sensor_msgs", "std_msgs"])
        }
        fn deployed(&self) -> Vec<String> {
            s(&["arm", "base"])
        }
        fn profiles(&self, from: Option<&Path>) -> Vec<String> {
            match from {
                Some(from) if from == Path::new("lab") => s(&["custom", "lab_arm"]),
                _ => s(&["custom", "arm", "src/robots/go2"]),
            }
        }
        fn modes(&self) -> Vec<String> {
            s(&["nominal", "degraded", "safe_stop"])
        }
        fn frames(&self) -> Vec<String> {
            s(&["base_link", "laser", "map", "odom"])
        }

        fn machines(&self, file: &Path) -> Vec<(String, Vec<String>)> {
            if file == Path::new("other.yaml") {
                return vec![("lab".into(), s(&["camera"]))];
            }
            vec![("base".into(), s(&["driver", "nav"])), ("laptop".into(), s(&["rviz"]))]
        }
    }

    // Completes the last word of `line` (an empty last word when it ends with a space).
    fn c(line: &str) -> Reply {
        let mut words: Vec<String> = line.split_whitespace().map(str::to_string).collect();
        if line.is_empty() || line.ends_with(' ') {
            words.push(String::new());
        }
        let index = words.len() - 1;
        complete(&words, index, &Fake)
    }

    fn w(line: &str) -> Vec<String> {
        match c(line) {
            Reply::Words(w) => w,
            other => panic!("{line:?}: {other:?}"),
        }
    }

    #[test]
    fn commands_and_subcommands() {
        let top = w("");
        for cmd in
            ["ps", "top", "graph", "why", "remap", "topic", "param", "deploy", "daemon", "security", "completion"]
        {
            assert!(top.contains(&cmd.to_string()), "{cmd}");
        }
        assert_eq!(w("t"), s(&["tf", "top", "topic", "trace"]));
        assert_eq!(w("tf "), s(&["echo", "list", "static", "tree"]));
        assert_eq!(w("tf static "), s(&["set"]));
        assert_eq!(w("topic "), s(&["echo", "hz", "info", "list"]));
        assert_eq!(w("topic e"), s(&["echo"]));
        assert_eq!(w("daemon "), s(&["restart", "status", "stop"]));
        // A terminal that sees a robot: the machines deployed to from here.
        assert_eq!(w("shell "), s(&["arm", "base"]));
        assert_eq!(w("shell a"), s(&["arm"]));
        assert_eq!(w("env b"), s(&["base"]));
        assert_eq!(w("run "), s(&["arm", "base"]));
        assert_eq!(w("schedule "), s(&["clear", "set"]));
        assert_eq!(w("security "), s(&["disable", "enable", "status"]));
        assert_eq!(w("clock "), s(&["--json", "pin", "unpin"]));
        assert_eq!(w("clock pin "), s(&["gazebo", "sim", "system"]));
        assert_eq!(w("mode "), s(&["--json", "--machine", "clear", "load", "log", "set"]));
        // The modes of the domain.
        assert_eq!(w("mode set "), s(&["degraded", "nominal", "safe_stop"]));
        // The frames told, for the frames of crom tf.
        assert_eq!(w("tf echo "), s(&["base_link", "laser", "map", "odom"]));
        assert_eq!(w("tf echo map b"), s(&["base_link"]));
        assert_eq!(w("tf tree --root o"), s(&["odom"]));
        assert_eq!(w("tf static set "), s(&["base_link", "laser", "map", "odom"]));
        assert_eq!(w("mode set d"), s(&["degraded"]));
        assert_eq!(w("completion "), s(&["bash", "fish", "zsh"]));
        // Nothing after a subcommand that is not one.
        assert!(w("topic nonsense ").is_empty());
        assert!(w("nonsense ").is_empty());
    }

    #[test]
    fn flags_once_each_and_only_those_of_the_command() {
        assert_eq!(w("graph "), s(&["--all", "--dot", "--json", "--once", "--period", "--table"]));
        assert_eq!(w("graph --once "), s(&["--all", "--dot", "--json", "--period", "--table"]));
        assert_eq!(w("top --"), s(&["--json", "--once", "--period"]));
        assert_eq!(w("ps -"), s(&["--json"]));
        assert_eq!(w("daemon stop -"), s(&["--timeout"]));
        // Two names of one flag: neither again once one is used.
        assert_eq!(w("deploy logs -f -"), s(&["--file", "--target", "-n"]));
        assert_eq!(w("bag record -a -"), s(&["--duration", "--output", "-o"]));
    }

    #[test]
    fn what_lives_topics_nodes_components_parameters() {
        assert_eq!(w("why "), s(&["/chatter", "/cmd_vel", "/scan", "/tf"]));
        assert_eq!(w("why /c"), s(&["/chatter", "/cmd_vel"]));
        assert!(w("why /chatter ").is_empty(), "one topic only");
        assert_eq!(w("topic hz /s"), s(&["/scan"]));
        // The type of the topic, if it is known; any type otherwise.
        assert_eq!(w("topic echo /scan "), s(&["sensor_msgs/msg/LaserScan"]));
        assert_eq!(w("topic echo /chatter std"), s(&["std_msgs/msg/String"]));
        assert_eq!(w("topic echo /scan sensor_msgs/msg/LaserScan "), s(&["--count", "--once", "--timeout"]));
        assert_eq!(w("lifecycle get "), s(&["metronome", "planner"]));
        assert_eq!(w("lifecycle set planner "), s(&["activate", "cleanup", "configure", "deactivate", "shutdown"]));
        assert_eq!(w("lifecycle set planner configure "), s(&["--timeout"]));
        // remap: components, then the ports of the one given (not those already given).
        assert_eq!(w("remap "), s(&["/fusion", "/listener"]));
        assert_eq!(w("remap /fusion "), s(&["/fused:=", "/odom:=", "/scan:="]));
        assert_eq!(w("remap /fusion /scan:=/back "), s(&["/fused:=", "/odom:="]));
        assert_eq!(
            w("remap /fusion --"),
            s(&["--check", "--json", "--machine", "--reset", "--timeout", "--when-ready"])
        );
        assert_eq!(w("param list "), s(&["/planner", "/talker"]));
        assert_eq!(w("param get /planner max"), s(&["max_accel", "max_speed"]));
        assert!(w("param set /planner max_speed ").is_empty(), "a value: nothing to offer");
        // Several names, none twice.
        assert_eq!(w("param describe /planner frame "), s(&["max_accel", "max_speed"]));
        assert_eq!(w("param get /planner --timeout 2 f"), s(&["frame"]));
        assert!(w("param get /talker ").is_empty());
    }

    #[test]
    fn several_topics_and_flags_with_many_values() {
        assert_eq!(w("bag record /chatter /s"), s(&["/scan"]));
        assert_eq!(c("bag play "), Reply::Files(Some(".mcap")));
        assert_eq!(c("bag info "), Reply::Files(Some(".mcap")));
        assert_eq!(w("bag play run.mcap --topics /t"), s(&["/tf"]));
        // After --topics: topics, and the flags still unused.
        let after = w("bag play run.mcap --topics /tf ");
        assert!(after.contains(&"/scan".to_string()) && after.contains(&"--loop".to_string()), "{after:?}");
        assert!(!after.contains(&"--topics".to_string()));
        assert_eq!(w("bag play run.mcap --topics /tf --l"), s(&["--lockstep", "--loop"]));
        // The value of a flag that takes one is not an argument.
        assert_eq!(w("bag record --duration 5 /c"), s(&["/chatter", "/cmd_vel"]));
        assert!(w("bag record --duration ").is_empty());
    }

    #[test]
    fn files_directories_types_packages() {
        assert_eq!(c("trace stats --file "), Reply::Files(None));
        assert_eq!(c("trace record --out "), Reply::Files(None));
        assert_eq!(w("trace record --format p"), s(&["perfetto"]));
        assert_eq!(c("generate cpp --out "), Reply::Dirs);
        assert_eq!(w("generate cpp --out x geo"), s(&["geometry_msgs/msg/Twist"]));
        assert_eq!(w("generate cpp --out x --package s"), s(&["sensor_msgs", "std_msgs"]));
        assert_eq!(c("deploy --file "), Reply::Files(Some(".yaml")));
        assert_eq!(c("deploy init --dir "), Reply::Dirs);
    }

    #[test]
    fn machines_and_processes_of_the_description() {
        let deploy = w("deploy ");
        for word in ["init", "check", "logs", "--target", "--dry-run", "--no-check", "--file"] {
            assert!(deploy.contains(&word.to_string()), "{word}: {deploy:?}");
        }
        assert_eq!(w("deploy --target "), s(&["base", "laptop"]));
        assert_eq!(w("doctor --target b"), s(&["base"]));
        assert_eq!(w("deploy --file other.yaml --target "), s(&["lab"]));
        // Of the machine given; of none when there are several and none is given.
        assert_eq!(w("deploy logs --target base "), s(&["cromd", "driver", "nav"]));
        assert_eq!(
            w("deploy --dry-run "),
            s(&["--file", "--json", "--no-check", "--target"]),
            "after a flag, no subcommand"
        );
        assert_eq!(w("deploy check "), s(&["--file", "--json", "--no-check"]));
        assert_eq!(w("check --"), s(&["--file", "--json", "--live", "--seal", "--timeout"]));
        assert_eq!(w("seal --"), s(&["--machine", "--off"]));
        assert_eq!(w("deploy logs --file other.yaml "), s(&["camera", "cromd"]));
        assert_eq!(w("deploy logs "), s(&["cromd"]));
        // The robots are the profiles found: under --from when it is on the line.
        assert_eq!(w("deploy init --robot "), s(&["arm", "custom", "src/robots/go2"]));
        assert_eq!(w("deploy init --robot s"), s(&["src/robots/go2"]));
        assert_eq!(w("deploy init --from lab --robot "), s(&["custom", "lab_arm"]));
        assert_eq!(c("deploy init --from "), Reply::Dirs);
        assert_eq!(w("deploy init --platform "), s(&["linux-64", "linux-aarch64"]));
        assert_eq!(w("deploy init --distro j"), s(&[]), "any distribution: no list here");
    }

    #[test]
    fn the_cursor_in_the_middle_and_odd_lines() {
        // Completing a word before others: only what is before it counts.
        let words = s(&["topic", "ec", "/scan"]);
        assert_eq!(complete(&words, 1, &Fake), Reply::Words(s(&["echo"])));
        // An index past the end is an empty word.
        assert_eq!(complete(&s(&["daemon"]), 1, &Fake), Reply::Words(s(&["restart", "status", "stop"])));
        assert_eq!(complete(&s(&[]), 0, &Fake), Reply::Words(w("")));
        assert!(complete(&s(&["daemon"]), 7, &Fake) == Reply::Words(s(&["restart", "status", "stop"])));
    }

    // What a real search finds is what `--list` shows, and the empty form; it answers within
    // its limit also where there is nothing.
    #[test]
    fn the_robots_are_the_profiles_on_disk() {
        let dir = std::env::temp_dir().join(format!("crom-complete-profiles-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let make = |path: &str| {
            let at = dir.join(path);
            std::fs::create_dir_all(&at).unwrap();
            let text = crate::deploy::init::empty("s", "a@b", None, "rolling", &Default::default());
            std::fs::write(at.join(crate::deploy::system::FILE), text).unwrap();
        };
        make("src/robots/go2");
        make("src/robots/arm");
        make("other/arm");
        let live = System { domain: None, view: std::cell::OnceCell::new() };
        let started = std::time::Instant::now();
        assert_eq!(live.profiles(Some(&dir.join("src"))), s(&["custom", "arm", "go2"]));
        let real = std::fs::canonicalize(&dir).unwrap();
        let repeated = live.profiles(Some(&dir));
        let paths: Vec<String> =
            ["other/arm", "src/robots/arm"].iter().map(|p| real.join(p).display().to_string()).collect();
        assert_eq!(repeated, [vec!["custom".to_string()], paths, s(&["go2"])].concat());
        assert_eq!(live.profiles(Some(&dir.join("nowhere"))), s(&["custom"]));
        assert!(started.elapsed() < 3 * PROFILES_WITHIN, "a key never waits: {:?}", started.elapsed());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn what_is_printed() {
        assert_eq!(Reply::Words(s(&["a", "b"])).render(), "a\nb\n");
        assert_eq!(Reply::Words(Vec::new()).render(), "");
        assert_eq!(Reply::Files(None).render(), "@files\n");
        assert_eq!(Reply::Files(Some(".mcap")).render(), "@files:.mcap\n");
        assert_eq!(Reply::Dirs.render(), "@dirs\n");
        assert_eq!(run(&s(&["x"])), "");
        assert_eq!(run(&[]), "");
        for shell in ["bash", "zsh", "fish"] {
            assert!(script(shell).unwrap().contains("__complete"), "{shell}");
        }
        assert!(script("tcsh").is_none());
    }

    #[test]
    fn every_command_of_the_usage_is_completed() {
        // The first word of each line of the usage, and its second if it is a word.
        for line in crate::usage().lines().filter(|l| l.starts_with("  ") && !l.starts_with("   ")) {
            // The command column only, not what it says of it.
            let mut parts = line.get(..36).unwrap_or(line).split_whitespace();
            let first = parts.next().unwrap();
            assert!(w("").contains(&first.to_string()), "{first} is not completed");
            if let Some(second) = parts.next() {
                let second = second.trim_start_matches('[');
                if second.chars().all(|c| c.is_ascii_lowercase()) && !second.is_empty() {
                    let subs = w(&format!("{first} "));
                    let ok =
                        subs.contains(&second.to_string()) || second.split('|').all(|s| subs.contains(&s.to_string()));
                    assert!(ok, "{first} {second} is not completed: {subs:?}");
                }
            }
        }
    }
}
