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

//! The grammar of `crom`, written once (D-118 I): every command, its arguments and flags,
//! what each value is and the help of each. Reading the command line ([`read`]), completing
//! it (`complete`) and helping (`usage`, [`help_for`]) all come from this table; each command
//! only turns what was read into what it does.

use crom_core::units::{self, Bare};
use std::time::Duration;

/// What an argument or the value of a flag names, for completing it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// Anything: nothing to offer.
    Nothing,
    /// A topic of the domain.
    Topic,
    /// The type of the topic given first.
    TopicType,
    /// A component that runs cycles.
    Cycle,
    /// A component whose ports can be pointed elsewhere.
    Remappable,
    /// `port:=` for each port of the component given first, not given yet.
    PortRule,
    /// A node that serves parameters.
    ParamNode,
    /// A parameter of the node given first.
    Param,
    /// A message type installed.
    Type,
    /// A package with interfaces.
    Package,
    /// A machine of the system file.
    Machine,
    /// A machine deployed to from here.
    Deployed,
    /// A process of the system file.
    Process,
    /// A mode of the domain.
    Mode,
    /// A frame of the transforms (`/tf`, `/tf_static`).
    Frame,
    /// A robot profile found on disk (`crom deploy init --robot`, D-199).
    Profile,
    /// One of these words, and nothing else.
    Fixed(&'static [&'static str]),
    /// A file, of this extension if given.
    Files(Option<&'static str>),
    /// A directory.
    Dirs,
}

/// How the value of a flag is read; what does not read is refused with why.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Value {
    /// As written.
    Text,
    /// A time (`2`, `500ms`, `5min`) from `min` to `max`.
    Time(Duration, Duration),
    /// A size (`16M`, `1G`) from `min` to `max` bytes.
    Size(u64, u64),
    /// A whole number from `min` to `max`.
    Count(u64, u64),
    /// A number from `min` to `max`.
    Real(f64, f64),
}

/// A flag: its names (the first is how it is known), how its value reads (none if it takes
/// none), and whether the words after it are values until the next flag (`--topics a b c`).
#[derive(Debug)]
pub struct Flag {
    /// `-f`, `--follow`.
    pub names: &'static [&'static str],
    /// Its value: what it names and how it reads.
    pub value: Option<(Kind, Value)>,
    /// Values until the next flag.
    pub many: bool,
}

/// An argument: what it names and whether it must be given.
#[derive(Debug)]
pub struct Arg {
    /// As the help names it.
    pub name: &'static str,
    /// What it names.
    pub kind: Kind,
    /// Whether it must be given.
    pub required: bool,
}

/// A command: its subcommands, or what it takes (arguments in order, the last one repeated
/// if `rest`), its flags and its help (each form and what it does).
#[derive(Debug)]
pub struct Cmd {
    /// Its word.
    pub name: &'static str,
    /// Its subcommands.
    pub subs: &'static [Cmd],
    /// Whether it runs without a subcommand too (with its own arguments and flags).
    pub alone: bool,
    /// Its arguments.
    pub args: &'static [Arg],
    /// The last argument may come many times.
    pub rest: bool,
    /// After `--`, the words are taken as they are (`crom run -- rviz2 -d x`).
    pub raw: bool,
    /// Its flags.
    pub flags: &'static [Flag],
    /// Each form (after `crom`) and what it does.
    pub help: &'static [(&'static str, &'static str)],
}

const fn flag(names: &'static [&'static str]) -> Flag {
    Flag { names, value: None, many: false }
}

const fn valued(names: &'static [&'static str], kind: Kind, value: Value) -> Flag {
    Flag { names, value: Some((kind, value)), many: false }
}

const fn text(names: &'static [&'static str], kind: Kind) -> Flag {
    valued(names, kind, Value::Text)
}

const fn arg(name: &'static str, kind: Kind) -> Arg {
    Arg { name, kind, required: true }
}

const fn opt(name: &'static str, kind: Kind) -> Arg {
    Arg { name, kind, required: false }
}

const NONE: Cmd = Cmd { name: "", subs: &[], alone: false, args: &[], rest: false, raw: false, flags: &[], help: &[] };

const fn leaf(
    name: &'static str,
    args: &'static [Arg],
    flags: &'static [Flag],
    help: &'static [(&'static str, &'static str)],
) -> Cmd {
    Cmd { name, args, flags, help, ..NONE }
}

const fn many(
    name: &'static str,
    args: &'static [Arg],
    flags: &'static [Flag],
    help: &'static [(&'static str, &'static str)],
) -> Cmd {
    Cmd { name, args, flags, help, rest: true, ..NONE }
}

const fn group(name: &'static str, subs: &'static [Cmd]) -> Cmd {
    Cmd { name, subs, ..NONE }
}

const N: Kind = Kind::Nothing;
const SOME: Duration = Duration::from_nanos(1);
const MINUTES_10: Duration = Duration::from_secs(600);
const HOUR: Duration = Duration::from_secs(3600);
const DAY: Duration = Duration::from_secs(86_400);
const fn timeout(max: Duration) -> Flag {
    valued(&["--timeout"], N, Value::Time(SOME, max))
}
const JSON: Flag = flag(&["--json"]);
// How long `crom tf` listens before it says what it saw.
const LISTEN: Flag = valued(&["--wait"], N, Value::Time(SOME, MINUTES_10));
const MACHINE: Flag = text(&["--machine"], N);
const SECONDS: Flag = valued(&["--seconds"], N, Value::Time(Duration::ZERO, DAY));
const TRACE_FILE: Flag = text(&["--file"], Kind::Files(None));
const SYSTEM_FILE: Flag = text(&["--file"], Kind::Files(Some(".yaml")));
const TARGET: Flag = text(&["--target"], Kind::Machine);
const NO_CHECK: Flag = flag(&["--no-check"]);
const FOLLOW: Flag = flag(&["-f", "--follow"]);
const TYPES: Flag = flag(&["-t"]);
const TRANSITIONS: &[&str] = &["configure", "activate", "deactivate", "cleanup", "shutdown"];
const MCAP: Kind = Kind::Files(Some(".mcap"));
const YAML: Kind = Kind::Files(Some(".yaml"));
const PARAM_FLAGS: &[Flag] = &[timeout(DAY)];
const PARAM_READ_FLAGS: &[Flag] = &[timeout(DAY), JSON];
const ON_MACHINE: &[Flag] = &[TARGET, SYSTEM_FILE];
const ON_MACHINE_JSON: &[Flag] = &[TARGET, SYSTEM_FILE, JSON];

/// Every command of `crom`.
pub static ROOT: Cmd = group(
    "crom",
    &[
        leaf("ps", &[], &[JSON], &[("ps [--json]", "components and nodes: where they run, state, inputs and outputs")]),
        leaf(
            "top",
            &[],
            &[flag(&["--once"]), valued(&["--period"], N, Value::Time(Duration::from_millis(10), HOUR)), JSON],
            &[("top [--once] [--period T] [--json]", "topics: writers, readers, rate, age, size, memory, reader lag")],
        ),
        leaf(
            "usage",
            &[],
            &[flag(&["--once"]), valued(&["--period"], N, Value::Time(Duration::from_millis(100), HOUR)), MACHINE, JSON],
            &[(
                "usage [--once] [--period T] [--machine M] [--json]",
                "what each machine, process and cycle costs: cores, memory, network, steps",
            )],
        ),
        leaf(
            "graph",
            &[],
            &[
                flag(&["--once"]),
                flag(&["--table"]),
                flag(&["--dot"]),
                flag(&["--all"]),
                JSON,
                valued(&["--period"], N, Value::Time(Duration::from_millis(10), HOUR)),
            ],
            &[(
                "graph [--once | --table | --dot] [--all] [--json [--period T]]",
                "the system as a live map: boxes coloured by health,\n─ topics, ═ services, ≡ actions, and what flows on them;\n--json: the map as boxes and links; --period: one every T",
            )],
        ),
        leaf("why", &[arg("topic", Kind::Topic)], &[], &[("why <topic>", "what is going on with a topic")]),
        many(
            "remap",
            &[opt("component", Kind::Remappable), opt("port:=topic", Kind::PortRule)],
            &[
                valued(&["--when-ready"], N, Value::Time(SOME, DAY)),
                timeout(DAY),
                flag(&["--reset"]),
                flag(&["--check"]),
                MACHINE,
                JSON,
            ],
            &[
                (
                    "remap [<component>] [--machine M] [--json]",
                    "what each port reads or writes, on every machine of\nthe domain: declared → now",
                ),
                (
                    "remap <component> <port>:=<topic>... [--when-ready T] [--timeout T] [--machine M] [--json]",
                    "point ports elsewhere while it runs, all together or\nnone; --when-ready: inputs switch once it has data;\n--machine: of another machine (or `machine:/component`)",
                ),
                (
                    "remap <component> <port>:=<topic>... --check [--json]",
                    "what the rules would do, checked where the component\nruns, and nothing changed",
                ),
                ("remap <component> --reset [--machine M] [--json]", "every port back where it was declared"),
            ],
        ),
        many(
            "check",
            &[opt("description", YAML)],
            &[SYSTEM_FILE, flag(&["--live"]), timeout(HOUR), text(&["--seal"], YAML), JSON],
            &[
                (
                    "check [--file F] [--timeout T] [<description>...] [--json]",
                    "whether the components of crom.system.yaml fit together,\nfrom what each process declares (CROM_DESCRIBE): writers,\ntypes, freshness, loops, chains; before anything runs",
                ),
                ("check ... <process>=<description>", "that process already said it: it is not asked"),
                ("check --live", "the same, of the running domain"),
                ("check --seal F ...", "and seal what fits together into F: only that may run"),
            ],
        ),
        leaf(
            "seal",
            &[opt("file", YAML)],
            &[MACHINE, flag(&["--off"])],
            &[
                (
                    "seal [<file> [--machine M]]",
                    "seal the domain (or say how it is): what is not in the\nseal is refused, with why; crom ps says if it is complete",
                ),
                ("seal --off", "lift the seal"),
            ],
        ),
        group(
            "node",
            &[leaf("list", &[], &[JSON], &[("node list [--json]", "nodes of the domain: of CROM and of ROS 2")])],
        ),
        group(
            "topic",
            &[
                leaf("list", &[], &[TYPES, JSON], &[("topic list [-t] [--json]", "topics; -t adds their types")]),
                leaf(
                    "info",
                    &[arg("topic", Kind::Topic)],
                    &[JSON],
                    &[("topic info <topic> [--json]", "type, publishers and subscribers of a topic")],
                ),
                leaf(
                    "echo",
                    &[arg("topic", Kind::Topic), opt("type", Kind::TopicType)],
                    &[flag(&["--once"]), valued(&["--count"], N, Value::Count(1, u64::MAX)), timeout(DAY)],
                    &[(
                        "topic echo <topic> [<type>] [--once | --count N] [--timeout T]",
                        "print the messages of a topic",
                    )],
                ),
                leaf(
                    "hz",
                    &[arg("topic", Kind::Topic), opt("type", Kind::TopicType)],
                    &[valued(&["--window"], N, Value::Count(1, u64::MAX)), timeout(DAY)],
                    &[(
                        "topic hz <topic> [<type>] [--window N] [--timeout T]",
                        "measure the publishing rate of a topic",
                    )],
                ),
            ],
        ),
        group(
            "tf",
            &[
                leaf(
                    "tree",
                    &[],
                    &[flag(&["--horizontal"]), text(&["--root"], Kind::Frame), LISTEN, JSON],
                    &[(
                        "tf tree [--horizontal] [--root <frame>] [--wait T] [--json]",
                        "the frames as trees: each with how it is told (static,\nits rate and age); --horizontal, from left to right",
                    )],
                ),
                leaf(
                    "list",
                    &[],
                    &[LISTEN, JSON],
                    &[("tf list [--wait T] [--json]", "one line per frame: its parent, static or its rate and age")],
                ),
                leaf(
                    "echo",
                    &[arg("source", Kind::Frame), arg("target", Kind::Frame)],
                    &[
                        valued(&["--rate"], N, Value::Real(0.01, 1000.0)),
                        valued(&["--count"], N, Value::Count(1, u64::MAX)),
                        timeout(DAY),
                        JSON,
                    ],
                    &[(
                        "tf echo <source> <target> [--rate HZ] [--count N] [--timeout T] [--json]",
                        "where <target> is in <source>, as tf2_echo: translation,\nrotation (quaternion and roll, pitch, yaw), age; 1 Hz",
                    )],
                ),
                group(
                    "static",
                    &[leaf(
                        "set",
                        &[arg("parent", Kind::Frame), arg("child", Kind::Nothing)],
                        &[
                            valued(&["--x"], N, Value::Real(-1e9, 1e9)),
                            valued(&["--y"], N, Value::Real(-1e9, 1e9)),
                            valued(&["--z"], N, Value::Real(-1e9, 1e9)),
                            valued(&["--roll"], N, Value::Real(-1e3, 1e3)),
                            valued(&["--pitch"], N, Value::Real(-1e3, 1e3)),
                            valued(&["--yaw"], N, Value::Real(-1e3, 1e3)),
                            timeout(DAY),
                        ],
                        &[(
                            "tf static set <parent> <child> [--x M] [--y M] [--z M]\n    [--roll R] [--pitch R] [--yaw R] [--timeout T]",
                            "tell where <child> is in <parent>, for good (radians), until\nCtrl-C: as static_transform_publisher",
                        )],
                    )],
                ),
            ],
        ),
        group(
            "service",
            &[leaf(
                "list",
                &[],
                &[TYPES, JSON],
                &[("service list [-t] [--json]", "services: of this machine, of ROS 2 nodes and of other machines")],
            )],
        ),
        group(
            "action",
            &[leaf(
                "list",
                &[],
                &[TYPES, JSON],
                &[("action list [-t] [--json]", "actions: of this machine, of ROS 2 nodes and of other machines")],
            )],
        ),
        group(
            "lifecycle",
            &[
                leaf(
                    "list",
                    &[],
                    &[JSON],
                    &[("lifecycle list [--json]", "the state of every component that runs cycles, here and on the\nmachines that answer")],
                ),
                leaf(
                    "get",
                    &[arg("component", Kind::Cycle)],
                    &[JSON],
                    &[("lifecycle get [<machine>:]<component> [--json]", "the state of one, on whichever machine it runs")],
                ),
                leaf(
                    "set",
                    &[arg("component", Kind::Cycle), arg("transition", Kind::Fixed(TRANSITIONS))],
                    &[timeout(DAY)],
                    &[(
                        "lifecycle set <component> configure|activate|deactivate|cleanup|shutdown [--timeout T]",
                        "ask a component for a transition and wait for its answer",
                    )],
                ),
            ],
        ),
        group(
            "param",
            &[
                leaf(
                    "list",
                    &[opt("node", Kind::ParamNode)],
                    PARAM_READ_FLAGS,
                    &[(
                        "param list [<node>] [--timeout T] [--json]",
                        "the parameters of every node that has some, or of one",
                    )],
                ),
                leaf(
                    "get",
                    &[arg("node", Kind::ParamNode), arg("name", Kind::Param)],
                    PARAM_READ_FLAGS,
                    &[("param get <node> <name> [--timeout T] [--json]", "the value of a parameter")],
                ),
                leaf(
                    "set",
                    &[arg("node", Kind::ParamNode), arg("name", Kind::Param), arg("value", N)],
                    PARAM_FLAGS,
                    &[(
                        "param set <node> <name> <value> [--timeout T]",
                        "change it: refused if it breaks what the node declared",
                    )],
                ),
                many(
                    "describe",
                    &[arg("node", Kind::ParamNode), opt("name", Kind::Param)],
                    PARAM_READ_FLAGS,
                    &[(
                        "param describe <node> [<name>...] [--timeout T] [--json]",
                        "type, limits, what it is for; --json: every one, with its value",
                    )],
                ),
            ],
        ),
        group(
            "trace",
            &[
                leaf(
                    "stats",
                    &[],
                    &[SECONDS, TRACE_FILE, MACHINE, JSON],
                    &[(
                        "trace stats [--seconds T] [--file F] [--machine M] [--json]",
                        "what the components executed: how often, how long, how regular",
                    )],
                ),
                leaf(
                    "gantt",
                    &[],
                    &[SECONDS, TRACE_FILE, MACHINE, valued(&["--width"], N, Value::Count(10, 400))],
                    &[(
                        "trace gantt [--seconds T] [--file F] [--machine M] [--width N]",
                        "the same along time, one line per component and span",
                    )],
                ),
                leaf(
                    "hist",
                    &[arg("span", N)],
                    &[flag(&["--elapsed"]), SECONDS, TRACE_FILE, MACHINE],
                    &[(
                        "trace hist <span> [--elapsed] [--seconds T] [--file F] [--machine M]",
                        "how the execution times of a span are spread",
                    )],
                ),
                leaf(
                    "record",
                    &[],
                    &[
                        text(&["--out"], Kind::Files(None)),
                        SECONDS,
                        text(&["--format"], Kind::Fixed(&["yaets", "perfetto"])),
                        MACHINE,
                    ],
                    &[(
                        "trace record --out F [--seconds T] [--format yaets|perfetto] [--machine M]",
                        "follow the system for T (5 s by default) and save its trace",
                    )],
                ),
            ],
        ),
        group(
            "generate",
            &[
                many(
                    "cpp",
                    &[opt("type", Kind::Type)],
                    &[text(&["--out"], Kind::Dirs), flag(&["--all"]), text(&["--package"], Kind::Package), flag(&["--quiet"])],
                    &[
                        ("generate cpp --out <dir> (<type>... | --all)", "C++ headers for message types and the\ntypes they contain"),
                        (
                            "generate cpp --out <dir> --package <package> [--quiet]",
                            "the C++ headers of every interface of one package, and\nonly of it; prints the packages its types contain",
                        ),
                    ],
                ),
                many(
                    "rust",
                    &[],
                    &[text(&["--out"], Kind::Dirs), text(&["--package"], Kind::Package), flag(&["--quiet"])],
                    &[(
                        "generate rust --out <dir> --package <package> [--quiet]",
                        "the Rust crate crom_<package> with the types of every\ninterface of one package; prints the packages its types contain",
                    )],
                ),
                many(
                    "ada",
                    &[opt("type", Kind::Type)],
                    &[text(&["--out"], Kind::Dirs), flag(&["--all"])],
                    &[("generate ada --out <dir> (<type>... | --all)", "Ada packages for message types and the\ntypes they contain")],
                ),
                many(
                    "ts",
                    &[opt("type", Kind::Type)],
                    &[text(&["--out"], Kind::Dirs), flag(&["--all"]), flag(&["--answers"])],
                    &[
                        (
                            "generate ts --out <dir> (<type>... | --all)",
                            "crom-types.d.ts: the TypeScript types of messages, services\nand actions, and of the types they contain",
                        ),
                        ("generate ts --out <dir> --answers", "answers.ts: the TypeScript types of what the commands\nsay with --json"),
                    ],
                ),
            ],
        ),
        group(
            "bag",
            &[
                leaf("info", &[arg("file", MCAP)], &[], &[("bag info <file>", "what a recording holds")]),
                many(
                    "record",
                    &[opt("topic", Kind::Topic)],
                    &[
                        text(&["-o", "--output"], Kind::Files(None)),
                        flag(&["-a", "--all"]),
                        valued(&["--duration"], N, Value::Time(SOME, Duration::from_secs(365 * 86_400))),
                    ],
                    &[(
                        "bag record [-o <file>] (-a | <topic>...) [--duration T]",
                        "write what the topics carry to an MCAP file, until Ctrl-C",
                    )],
                ),
                leaf(
                    "play",
                    &[arg("file", MCAP)],
                    &[
                        valued(&["--rate"], N, Value::Real(0.001, 1000.0)),
                        flag(&["--loop"]),
                        valued(&["--delay"], N, Value::Time(Duration::ZERO, HOUR)),
                        flag(&["--clock"]),
                        flag(&["--lockstep"]),
                        Flag { names: &["--topics"], value: Some((Kind::Topic, Value::Text)), many: true },
                    ],
                    &[(
                        "bag play <file> [--rate R] [--loop] [--delay T] [--clock | --lockstep] [--topics <topic>...]",
                        "publish a recording with the pace it was recorded at;\n--clock makes its time the time of the whole domain;\n--lockstep also waits for every component at each\ninstant: the same results every time, bit by bit",
                    )],
                ),
            ],
        ),
        Cmd {
            name: "deploy",
            subs: &[
                leaf(
                    "init",
                    &[],
                    &[
                        text(&["--ssh"], N),
                        text(&["--robot"], Kind::Profile),
                        text(&["--from"], Kind::Dirs),
                        text(&["--target"], N),
                        text(&["--distro"], N),
                        text(&["--name"], N),
                        text(&["--platform"], Kind::Fixed(crate::deploy::system::PLATFORMS)),
                        text(&["--dir"], Kind::Dirs),
                        flag(&["--force"]),
                        flag(&["--list"]),
                    ],
                    &[(
                        "deploy init --ssh user@robot [--robot R] [--from D] [--target M] [--name N] [--platform P] [--distro D] [--dir D] [--force] [--list]",
                        "a first crom.system.yaml (and pixi.toml): the empty form, or\nthat of a profile (--robot: a directory with a\ncrom.system.yaml, by its name or its path);\n--list says those found here, in the active workspace\nand where the settings say (--from D: under D only)",
                    )],
                ),
                leaf(
                    "check",
                    &[],
                    &[NO_CHECK, SYSTEM_FILE, JSON],
                    &[(
                        "deploy check [--file F] [--no-check] [--json]",
                        "read and check crom.system.yaml: what runs where, and\n(crom check) whether its components fit together",
                    )],
                ),
                leaf(
                    "status",
                    &[],
                    ON_MACHINE_JSON,
                    &[("deploy status [--target M] [--file F] [--json]", "what runs there, and the releases kept")],
                ),
                leaf(
                    "rollback",
                    &[],
                    ON_MACHINE_JSON,
                    &[(
                        "deploy rollback [--target M] [--file F] [--json]",
                        "back to the previous good release;
--json: what it does, a line each",
                    )],
                ),
                leaf("stop", &[], ON_MACHINE, &[("deploy stop [--target M] [--file F]", "the system stops now")]),
                leaf(
                    "start",
                    &[],
                    ON_MACHINE,
                    &[("deploy start [--target M] [--file F]", "the system starts now, and waits for it to come up")],
                ),
                leaf(
                    "enable",
                    &[],
                    ON_MACHINE,
                    &[("deploy enable [--target M] [--file F]", "it starts when the machine does")],
                ),
                leaf(
                    "disable",
                    &[],
                    ON_MACHINE,
                    &[("deploy disable [--target M] [--file F]", "it no longer starts when the machine does")],
                ),
                leaf(
                    "remove",
                    &[],
                    &[flag(&["--yes", "-y"]), TARGET, SYSTEM_FILE],
                    &[(
                        "deploy remove [--yes] [--target M] [--file F]",
                        "stop it and take away all deploy put on the machine",
                    )],
                ),
                leaf(
                    "core",
                    &[arg("process", Kind::Process)],
                    &[text(&["--to"], Kind::Dirs), TARGET, SYSTEM_FILE],
                    &[(
                        "deploy core <process> [--to DIR] [--target M] [--file F]",
                        "the last core of a process that crashed, brought here\nwith every file it had loaded, and how gdb reads it",
                    )],
                ),
                leaf(
                    "logs",
                    &[opt("process", Kind::Process)],
                    &[FOLLOW, valued(&["-n"], N, Value::Count(1, u32::MAX as u64)), TARGET, SYSTEM_FILE],
                    &[(
                        "deploy logs [<process>] [-f] [-n N] [--target M] [--file F]",
                        "what the processes said, from the journal of the machine",
                    )],
                ),
            ],
            alone: true,
            flags: &[TARGET, flag(&["--dry-run"]), NO_CHECK, SYSTEM_FILE, JSON],
            help: &[(
                "deploy [--target M] [--dry-run] [--no-check] [--file F] [--json]",
                "install the system on its machine and start it, after\ncrom check; --dry-run writes what would be installed, and\nsends nothing; --json: each step as it goes, a line each",
            )],
            ..NONE
        },
        leaf(
            "doctor",
            &[],
            ON_MACHINE_JSON,
            &[("doctor [--target M] [--file F] [--json]", "whether the machine can take the system, and what to change")],
        ),
        Cmd {
            name: "schedule",
            subs: &[
                leaf(
                    "set",
                    &[opt("file", YAML)],
                    &[MACHINE, timeout(MINUTES_10)],
                    &[(
                        "schedule set [<file>] [--machine M] [--timeout T]",
                        "check the system (crom check) and make the schedule: of\nits file (schedule:) into the domain, for each process to\ntake when it starts",
                    )],
                ),
                leaf("clear", &[], &[], &[("schedule clear", "no schedule: each activity runs as its code says")]),
            ],
            alone: true,
            help: &[("schedule", "the order and activation of the activities of this machine")],
            ..NONE
        },
        Cmd {
            name: "mode",
            subs: &[
                leaf(
                    "load",
                    &[opt("file", YAML)],
                    &[timeout(MINUTES_10)],
                    &[(
                        "mode load [<file>] [--timeout T]",
                        "check the system (crom check) and give its modes\n(modes:) to the domain: cromd goes to the initial one",
                    )],
                ),
                leaf(
                    "set",
                    &[arg("mode", Kind::Mode)],
                    &[timeout(MINUTES_10), MACHINE, text(&["--because"], N)],
                    &[(
                        "mode set <mode> [--because WHY] [--timeout T] [--machine M]",
                        "change to a mode, and wait to say how it went (a\nfailure goes to its fallback or the safe mode, and says\nwhy); --because goes into the log",
                    )],
                ),
                leaf(
                    "log",
                    &[],
                    &[flag(&["--all"]), FOLLOW, MACHINE, JSON],
                    &[(
                        "mode log [--all] [-f] [--machine M] [--json]",
                        "the changes of mode: when, from and to, why, how they\nended (the last 20; -f follows)",
                    )],
                ),
                leaf("clear", &[], &[], &[("mode clear", "no modes: the components are left as they are")]),
            ],
            alone: true,
            flags: &[MACHINE, JSON],
            help: &[("mode [--machine M] [--json]", "the modes of the system and the one it is in")],
            ..NONE
        },
        Cmd {
            name: "restart",
            subs: &[
                leaf(
                    "load",
                    &[opt("file", YAML)],
                    &[timeout(MINUTES_10)],
                    &[(
                        "restart load [<file>] [--timeout T]",
                        "check the system (crom check) and give its restarts\n(restart:) to the domain",
                    )],
                ),
                leaf("clear", &[], &[], &[("restart clear", "nothing restarted: what falls stays down")]),
            ],
            alone: true,
            help: &[(
                "restart",
                "the components cromd puts back to work when they fall,\nhow often it did, and which are lost",
            )],
            ..NONE
        },
        leaf(
            "sbom",
            &[opt("system file", YAML)],
            &[MACHINE, text(&["-o", "--output"], Kind::Files(None))],
            &[(
                "sbom [<system file>] [--machine M] [-o FILE]",
                "what CROM (and the environment of a machine of a system)\nis made of, as an SPDX 2.3 document",
            )],
        ),
        Cmd {
            name: "fault",
            subs: &[
                leaf("list", &[], &[], &[("fault list", "the faults made, and how long each has left")]),
                leaf("clear", &[opt("target", Kind::Topic)], &[], &[("fault clear [<target>]", "no faults any more")]),
                group("clock", &[leaf("reset", &[], &[], &[("fault clock reset", "the time of the domain starts again")])]),
            ],
            alone: true,
            args: &[arg("target", Kind::Topic), arg("fault", N), opt("value", N)],
            rest: true,
            flags: &[valued(&["--for"], N, Value::Time(SOME, DAY)), valued(&["--seed"], N, Value::Count(0, u64::MAX))],
            help: &[
                ("fault <topic> drop <n>%|every <n> | stop <time> | corrupt | stamp <+-time> | delay <time>", ""),
                (
                    "fault <component> slow <time> | stall | refuse <transition> | kill [--for T] [--seed N]",
                    "a fault on purpose, for the components that accept\nthem (CROM_FAULTS=1, or a seal with faults: allowed);\n--for how long, --seed which messages",
                ),
            ],
            ..NONE
        },
        Cmd {
            name: "blackbox",
            subs: &[
                leaf(
                    "on",
                    &[],
                    &[valued(&["--size"], N, Value::Size(1 << 20, 64 << 30)), text(&["--dir"], Kind::Dirs)],
                    &[(
                        "blackbox on [--size S] [--dir D]",
                        "turn it on (the processes that start from now on)",
                    )],
                ),
                leaf("off", &[], &[], &[("blackbox off", "turn it off")]),
                leaf(
                    "incidents",
                    &[],
                    &[JSON],
                    &[("blackbox incidents [--json]", "the incidents kept (a copy around each grave event)")],
                ),
                leaf("show", &[arg("name", N)], &[JSON], &[("blackbox show <name> [--json]", "what an incident holds")]),
                many("mark", &[arg("why", N)], &[], &[("blackbox mark <why>", "leave a mark: an incident is kept around it")]),
            ],
            alone: true,
            flags: &[valued(&["--since"], N, Value::Time(SOME, Duration::from_secs(30 * 86_400))), FOLLOW, JSON],
            help: &[(
                "blackbox [--since T] [-f] [--json]",
                "what the black box kept: lifecycle, reactions, late\ncycles, faults, modes, processes, warnings of loggers",
            )],
            ..NONE
        },
        leaf(
            "audit",
            &[],
            &[valued(&["--since"], N, Value::Time(SOME, Duration::from_secs(30 * 86_400))), MACHINE, JSON],
            &[(
                "audit [--since T] [--machine M] [--json]",
                "who did what to the running system: rewiring,\ntransitions, parameters, modes, restarts, the clock,\nfaults, the black box, the seal; asked and made",
            )],
        ),
        leaf(
            "shell",
            &[opt("machine", Kind::Deployed)],
            &[],
            &[(
                "shell [<machine>]",
                "a shell that sees a robot deployed to from here (its\ndomain, its router, its security): rviz2, ros2 ... just\nwork there; without a machine, the router of this computer\nif one listens, else the last robot deployed to",
            )],
        ),
        Cmd {
            name: "run",
            args: &[opt("machine", Kind::Deployed)],
            raw: true,
            help: &[("run [<machine>] -- <command>", "one command that sees it (crom run robot -- rviz2)")],
            ..NONE
        },
        leaf(
            "env",
            &[opt("machine", Kind::Deployed)],
            &[],
            &[("env [<machine>]", "the same variables, for eval \"$(crom env robot)\"")],
        ),
        Cmd {
            name: "daemon",
            subs: &[
                leaf("status", &[], &[], &[("daemon status", "which cromd serves the domain")]),
                leaf("stop", &[], &[timeout(HOUR)], &[("daemon stop [--timeout T]", "stop it in order")]),
                leaf(
                    "restart",
                    &[],
                    &[timeout(HOUR)],
                    &[("daemon restart [--timeout T]", "stop it and start another (it takes a change of security)")],
                ),
            ],
            alone: true,
            help: &[("daemon", "which cromd serves the domain")],
            ..NONE
        },
        group(
            "completion",
            &[
                leaf("bash", &[], &[], &[("completion bash|zsh|fish", "the completion script of a shell (the setup of the\nworkspace loads it for bash and zsh)")]),
                leaf("zsh", &[], &[], &[]),
                leaf("fish", &[], &[], &[]),
            ],
        ),
        leaf(
            "config",
            &[],
            &[flag(&["--init"])],
            &[(
                "config [--init]",
                "the settings of crom for this user (where ROS 2 packages\ncome from, where robot profiles are looked for) and where\neach comes from; --init writes the file, every key commented",
            )],
        ),
        Cmd {
            name: "security",
            subs: &[
                leaf("enable", &[], &[], &[("security enable", "make the certificates and configurations: mutual TLS")]),
                leaf("disable", &[], &[], &[("security disable", "turn it off")]),
                leaf("status", &[], &[], &[]),
            ],
            alone: true,
            help: &[(
                "security [status]",
                "whether the network is secured (mutual TLS), and what is\nmissing for every node to be seen",
            )],
            ..NONE
        },
        Cmd {
            name: "clock",
            subs: &[
                leaf(
                    "pin",
                    &[arg("source", Kind::Fixed(&["system", "sim", "gazebo"])), opt("world", N)],
                    &[],
                    &[
                        (
                            "clock pin system|sim",
                            "keep the clock of the domain the system's, or /clock's,\nwhile its cromd lives (by default it follows /clock\nwhile a node publishes it)",
                        ),
                        (
                            "clock pin gazebo [<world>]",
                            "drive the world of Gazebo (default: 'default') in lockstep\nwith the cycles: it runs to the next instant a cycle is\ndue and waits for them (its control service bridged)",
                        ),
                    ],
                ),
                leaf("unpin", &[], &[], &[("clock unpin", "back to following /clock while a node publishes it")]),
            ],
            alone: true,
            flags: &[JSON],
            help: &[("clock [--json]", "what time it is in the domain, and who says so")],
            ..NONE
        },
        leaf("help", &[], &[], &[]),
    ],
);

/// What a command line says, read by [`ROOT`].
#[derive(Debug)]
pub struct Parsed<'a> {
    /// The words of the command (`["mode", "set"]`).
    pub path: Vec<&'static str>,
    /// Its arguments, in order.
    pub args: Vec<&'a str>,
    /// What came after `--`, as it was.
    pub raw: Vec<&'a str>,
    /// Whether `--` was there.
    pub ended: bool,
    flags: Vec<(&'static Flag, Vec<&'a str>)>,
}

impl<'a> Parsed<'a> {
    fn find(&self, name: &str) -> Option<&(&'static Flag, Vec<&'a str>)> {
        self.flags.iter().find(|(f, _)| f.names.contains(&name))
    }

    /// Whether the flag was given.
    pub fn has(&self, name: &str) -> bool {
        self.find(name).is_some()
    }

    /// Its value, as written.
    pub fn text(&self, name: &str) -> Option<&'a str> {
        self.find(name).and_then(|(_, v)| v.first().copied())
    }

    /// Its values, as written (a flag of many values).
    pub fn texts(&self, name: &str) -> Vec<&'a str> {
        self.find(name).map(|(_, v)| v.clone()).unwrap_or_default()
    }

    /// Its value as a time (read when the line was).
    pub fn time(&self, name: &str) -> Option<Duration> {
        self.text(name).and_then(|t| units::duration(t, Bare::Seconds).ok())
    }

    /// Its value as a size (read when the line was).
    pub fn size(&self, name: &str) -> Option<u64> {
        self.text(name).and_then(|t| units::size(t).ok())
    }

    /// Its value as a whole number (read when the line was).
    pub fn count(&self, name: &str) -> Option<u64> {
        self.text(name).and_then(|t| t.parse().ok())
    }

    /// Its value as a number (read when the line was).
    pub fn real(&self, name: &str) -> Option<f64> {
        self.text(name).and_then(|t| t.parse().ok())
    }

    /// The argument `index`, if given.
    pub fn arg(&self, index: usize) -> Option<&'a str> {
        self.args.get(index).copied()
    }

    /// The words of the command, as `crom mode set` writes them in messages: `mode set`.
    pub fn name(&self) -> String {
        self.path.join(" ")
    }
}

// How many single changes take one word to another.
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

fn closest<'n>(word: &str, names: impl Iterator<Item = &'n str>) -> Option<&'n str> {
    names.map(|n| (distance(word, n), n)).filter(|(d, _)| *d <= 2.max(word.len() / 4)).min().map(|(_, n)| n)
}

// A flag, and not a value: `-x` or `--x`, but not a number (`-50ms`, `-1`).
fn is_flag(word: &str) -> bool {
    word.len() > 1 && word.starts_with('-') && !word[1..].starts_with(|c: char| c.is_ascii_digit() || c == '.')
}

/// What `value` of `flag` reads as, or why it does not.
fn check_value(flag: &str, value: &str, how: Value, kind: Kind) -> Result<(), String> {
    match how {
        Value::Text => {}
        Value::Time(min, max) => {
            units::duration_in(value, Bare::Seconds, min, max).map_err(|e| format!("{flag}: {e}"))?;
        }
        Value::Size(min, max) => {
            units::size_in(value, min, max).map_err(|e| format!("{flag}: {e}"))?;
        }
        Value::Count(min, max) => {
            value
                .parse::<u64>()
                .ok()
                .filter(|n| (min..=max).contains(n))
                .ok_or_else(|| format!("{flag}: '{value}' is not a whole number from {min} to {max}"))?;
        }
        Value::Real(min, max) => {
            value
                .parse::<f64>()
                .ok()
                .filter(|n| n.is_finite() && (min..=max).contains(n))
                .ok_or_else(|| format!("{flag}: '{value}' is not a number from {min} to {max}"))?;
        }
    }
    if let Kind::Fixed(words) = kind {
        if !words.contains(&value) {
            return Err(format!("{flag}: '{value}' is not one of: {}", words.join(", ")));
        }
    }
    Ok(())
}

fn needs(how: Value) -> &'static str {
    match how {
        Value::Time(..) => "a time (2, 500ms, 5min)",
        Value::Size(..) => "a size (16M, 1G)",
        Value::Count(..) | Value::Real(..) => "a number",
        Value::Text => "a value",
    }
}

/// Reads the words after `crom` by [`ROOT`]: the command and what it was given. Whatever
/// the command, the same mistakes are said the same way: a command that is not there (with
/// the one meant), a flag it does not take or given twice, a value missing or that does not
/// read, an argument missing or too many.
pub fn read<'a>(words: &[&'a str]) -> Result<Parsed<'a>, String> {
    let mut cmd = &ROOT;
    let mut path = Vec::new();
    let mut at = 0;
    // Flags of a group may come before its subcommand (`mode --machine robot log`): they
    // are taken by the subcommand if it has them too.
    let mut early: Vec<&'a str> = Vec::new();
    loop {
        if let Some(sub) = words.get(at).and_then(|w| cmd.subs.iter().find(|c| c.name == *w)) {
            cmd = sub;
            path.push(sub.name);
            at += 1;
            continue;
        }
        let flag = words.get(at).filter(|w| is_flag(w)).and_then(|w| cmd.flags.iter().find(|f| f.names.contains(w)));
        match flag {
            Some(f) if !cmd.subs.is_empty() => {
                let takes = usize::from(f.value.is_some());
                early.extend(&words[at..(at + 1 + takes).min(words.len())]);
                at += 1 + takes;
            }
            _ => break,
        }
    }
    let here = path.join(" ");
    let prefix = if here.is_empty() { String::new() } else { format!("{here}: ") };
    if !cmd.subs.is_empty() && !cmd.alone {
        let names: Vec<&str> = cmd.subs.iter().map(|c| c.name).filter(|n| *n != "help").collect();
        let list = names.join(", ");
        return Err(match words.get(at) {
            None => format!("{prefix}say which: {list}"),
            Some(w) if path.is_empty() => {
                let hint = closest(w, names.iter().copied()).map(|n| format!(" ({n}?)")).unwrap_or_default();
                format!("unknown command '{w}'{hint}: crom help says them")
            }
            Some(w) => {
                let hint = closest(w, names.iter().copied()).map(|n| format!(" ({n}?)")).unwrap_or_default();
                format!("{prefix}expected {list}, not '{w}'{hint}")
            }
        });
    }
    let mut parsed = Parsed { path, args: Vec::new(), raw: Vec::new(), ended: false, flags: Vec::new() };
    let after: Vec<&'a str> = early.iter().copied().chain(words[at.min(words.len())..].iter().copied()).collect();
    let mut rest = after.into_iter();
    while let Some(word) = rest.next() {
        if word == "--" && cmd.raw {
            parsed.ended = true;
            parsed.raw.extend(rest.by_ref());
            break;
        }
        if is_flag(word) {
            let Some(f) = cmd.flags.iter().find(|f| f.names.contains(&word)) else {
                let names = cmd.flags.iter().flat_map(|f| f.names.iter().copied());
                let hint = closest(word, names).map(|n| format!(" ({n}?)")).unwrap_or_default();
                return Err(format!("{prefix}unexpected argument '{word}'{hint}"));
            };
            if parsed.flags.iter().any(|(g, _)| std::ptr::eq(*g, f)) {
                return Err(format!("{prefix}{word} given twice"));
            }
            let mut values = Vec::new();
            if let Some((kind, how)) = f.value {
                // A flag is not a value: the value is missing.
                let value = rest
                    .next()
                    .filter(|v| !is_flag(v))
                    .ok_or_else(|| format!("{prefix}{word} needs {}", needs(how)))?;
                check_value(word, value, how, kind).map_err(|e| format!("{prefix}{e}"))?;
                values.push(value);
                if f.many {
                    while let Some(more) = rest.clone().next().filter(|w| !is_flag(w)) {
                        check_value(word, more, how, kind).map_err(|e| format!("{prefix}{e}"))?;
                        values.push(more);
                        rest.next();
                    }
                }
            }
            parsed.flags.push((f, values));
            continue;
        }
        let index = parsed.args.len();
        let Some(spec) = cmd.args.get(index).or_else(|| cmd.rest.then(|| cmd.args.last()).flatten()) else {
            // A group that runs alone and takes no words: a subcommand was meant.
            if !cmd.subs.is_empty() && cmd.args.is_empty() {
                let names: Vec<&str> = cmd.subs.iter().map(|c| c.name).collect();
                let hint = closest(word, names.iter().copied()).map(|n| format!(" ({n}?)")).unwrap_or_default();
                return Err(format!("{prefix}expected {}, not '{word}'{hint}", names.join(", ")));
            }
            return Err(format!("{prefix}unexpected argument '{word}'"));
        };
        if let Kind::Fixed(words) = spec.kind {
            if !words.contains(&word) {
                return Err(format!("{prefix}'{word}' is not one of: {}", words.join(", ")));
            }
        }
        parsed.args.push(word);
    }
    if let Some(missing) = cmd.args.iter().skip(parsed.args.len()).find(|a| a.required) {
        return Err(format!("{prefix}needs <{}>", missing.name));
    }
    Ok(parsed)
}

// The commands of the table, depth first, with their path.
fn each(cmd: &'static Cmd, path: &mut Vec<&'static str>, out: &mut Vec<(String, &'static Cmd)>) {
    if !cmd.help.is_empty() || cmd.subs.is_empty() || cmd.alone {
        out.push((path.join(" "), cmd));
    }
    for sub in cmd.subs {
        path.push(sub.name);
        each(sub, path, out);
        path.pop();
    }
}

/// Every command of the table with its path (`mode set`), depth first.
pub fn commands() -> Vec<(String, &'static Cmd)> {
    let mut out = Vec::new();
    each(&ROOT, &mut Vec::new(), &mut out);
    out
}

const COLUMN: usize = 36;

fn helped(cmd: &Cmd, out: &mut String) {
    for (form, what) in cmd.help {
        let mut lines = what.lines();
        if form.len() + 2 < COLUMN - 1 {
            out.push_str(&format!("  {form:<w$}{}\n", lines.next().unwrap_or(""), w = COLUMN - 2));
        } else {
            out.push_str(&format!("  {form}\n"));
        }
        for line in lines {
            out.push_str(&format!("{:COLUMN$}{line}\n", ""));
        }
    }
}

/// What `crom help` says: every command, each form and what it does.
pub fn usage() -> String {
    let mut out = String::from("usage: crom <command>\n\n");
    for (_, cmd) in commands() {
        helped(cmd, &mut out);
    }
    out.push_str(
        "\nTimes are 2 (seconds), 500ms, 5min; sizes 512K, 16M, 1G (crom help says them all).\n\
         Monitoring reads the shared memory of this machine: it subscribes to nothing.\n\
         What runs elsewhere (ROS 2 nodes, other machines) is listed while cromd is running.\n\
         The domain is taken from ROS_DOMAIN_ID and CROM_SHM_DIR.\n\
         <type> is only needed when no component of the domain declares the topic.\n",
    );
    out
}

/// What `crom <command> --help` says: the forms of that command and of those under it;
/// `None` if the words name no command.
pub fn help_for(words: &[&str]) -> Option<String> {
    let mut cmd = &ROOT;
    for w in words.iter().filter(|w| !is_flag(w)) {
        match cmd.subs.iter().find(|c| c.name == *w) {
            Some(sub) => cmd = sub,
            None => break,
        }
    }
    if std::ptr::eq(cmd, &ROOT) {
        return None;
    }
    let mut out = String::new();
    let mut found = Vec::new();
    each(cmd, &mut Vec::new(), &mut found);
    for (_, c) in found {
        helped(c, &mut out);
    }
    Some(out)
}

/// Whether the command of `words` says what it says as JSON with `--json`.
pub fn takes_json(words: &[&str]) -> bool {
    read(words).is_ok_and(|p| p.has("--json"))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn w(line: &str) -> Vec<&str> {
        line.split_whitespace().collect()
    }

    #[test]
    fn a_command_is_read_with_its_arguments_and_flags_in_any_order() {
        let p = read(&w("mode set nav --timeout 2s --machine robot")).unwrap();
        assert_eq!((p.path.clone(), p.args.clone()), (vec!["mode", "set"], vec!["nav"]));
        assert_eq!(p.time("--timeout"), Some(Duration::from_secs(2)));
        assert_eq!(p.text("--machine"), Some("robot"));
        let p = read(&w("mode set --machine robot nav")).unwrap();
        assert_eq!(p.args, ["nav"]);
        // A group that runs alone takes its own flags.
        let p = read(&w("mode --machine robot")).unwrap();
        assert_eq!((p.path.clone(), p.text("--machine")), (vec!["mode"], Some("robot")));
        // Another name of a flag is the same flag.
        assert!(read(&w("deploy logs --follow")).unwrap().has("-f"));
        // Values of many: until the next flag.
        let p = read(&w("bag play x.mcap --topics /a /b --loop")).unwrap();
        assert_eq!((p.texts("--topics"), p.has("--loop")), (vec!["/a", "/b"], true));
        // A number is not a flag.
        let p = read(&w("fault /scan stamp -50ms")).unwrap();
        assert_eq!(p.args, ["/scan", "stamp", "-50ms"]);
        // After `--`, as it is.
        let p = read(&w("run robot -- rviz2 -d x --json")).unwrap();
        assert_eq!((p.args.clone(), p.raw.clone()), (vec!["robot"], vec!["rviz2", "-d", "x", "--json"]));
    }

    #[test]
    fn every_mistake_is_said_the_same_way() {
        for (line, said) in [
            ("bogus", "unknown command 'bogus'"),
            ("mdoe", "unknown command 'mdoe' (mode?)"),
            ("topic", "topic: say which: list, info, echo, hz"),
            ("topic lst", "topic: expected list, info, echo, hz, not 'lst' (list?)"),
            ("ps --jsn", "ps: unexpected argument '--jsn' (--json?)"),
            ("ps extra", "ps: unexpected argument 'extra'"),
            ("mode set", "mode set: needs <mode>"),
            ("mode set a --timeout", "mode set: --timeout needs a time"),
            ("mode set a --timeout x", "mode set: --timeout: 'x' is not a duration"),
            ("mode set a --timeout 11min", "mode set: --timeout: '11min' is not a duration from 1ns to 10min"),
            ("mode set a --timeout 1 --timeout 2", "mode set: --timeout given twice"),
            ("topic echo /a --count 0", "topic echo: --count: '0' is not a whole number from 1"),
            ("bag play x --rate 0", "bag play: --rate: '0' is not a number from 0.001 to 1000"),
            ("blackbox on --size 10K", "blackbox on: --size: '10K' is not a size from 1M to 64G"),
            ("trace record --format svg", "trace record: --format: 'svg' is not one of: yaets, perfetto"),
            ("lifecycle set /c jump", "lifecycle set: 'jump' is not one of: configure"),
        ] {
            let e = read(&w(line)).unwrap_err();
            assert!(e.starts_with(said), "{line}: {e}");
        }
    }

    #[test]
    fn every_command_has_its_help_and_every_flag_is_in_it() {
        for (path, cmd) in commands() {
            if path.is_empty()
                || matches!(path.as_str(), "help" | "completion zsh" | "completion fish" | "security status")
            {
                continue;
            }
            assert!(!cmd.help.is_empty(), "'{path}' has no help");
            let forms: String = cmd.help.iter().map(|(f, _)| format!("{f} ")).collect();
            for f in cmd.flags {
                assert!(f.names.iter().any(|n| forms.contains(n)), "{path}: {:?} is not in its help: {forms}", f.names);
            }
            // What the help names, the table takes.
            for word in forms.split(|c: char| c.is_whitespace() || "[]()|".contains(c)) {
                if word != "--"
                    && (is_flag(word) && !matches!(word, "-a" | "-o" | "-t" | "-f" | "-n" | "-y")
                        || word.starts_with("--"))
                {
                    assert!(
                        cmd.flags.iter().any(|f| f.names.contains(&word)),
                        "{path}: its help says {word}, which it does not take"
                    );
                }
            }
        }
    }

    #[test]
    fn help_is_made_from_the_table() {
        let all = usage();
        assert!(all.starts_with("usage: crom <command>\n"));
        assert!(all.contains("  mode set <mode> [--because WHY] [--timeout T] [--machine M]\n"));
        let one = help_for(&w("mode set --help")).unwrap();
        assert!(one.starts_with("  mode set <mode>"), "{one}");
        assert!(!one.contains("mode load"));
        let group = help_for(&w("mode")).unwrap();
        assert!(group.contains("mode load") && group.contains("mode clear"));
        assert!(help_for(&w("bogus")).is_none());
        assert!(takes_json(&w("ps --json")) && takes_json(&w("mode log --json")));
        assert!(!takes_json(&w("bag info x")));
    }
}
