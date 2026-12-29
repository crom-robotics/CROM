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

//! The shape of every `--json` answer, written once (D-120, T6): each answer is checked
//! against it when it is said (in a debug build, so every test of a command checks it), and
//! the TypeScript types of `@crom/types` are written from it (`crom generate ts --answers`).

use crate::system::json::Value;
use std::collections::BTreeSet;
use std::fmt::Write as _;

/// What a value of an answer looks like.
#[derive(Debug)]
pub enum Shape {
    /// `true` or `false`.
    Bool,
    /// A whole number.
    Int,
    /// A number, whole or not.
    Num,
    /// Text.
    Str,
    /// Text, one of these words.
    Word(&'static [&'static str]),
    /// This, or `null`.
    Opt(&'static Shape),
    /// A list of these.
    List(&'static Shape),
    /// An object with these fields, in this order; a field marked `Absent` may be missing.
    Obj(&'static [(&'static str, Shape)]),
    /// A field that may be missing: only inside `Obj`.
    Absent(&'static Shape),
    /// A shape with a name, that TypeScript names too.
    Named(&'static str, &'static Shape),
}

/// Whether `value` has `shape`; where and why not, if it has not.
pub fn check(value: &Value, shape: &Shape) -> Result<(), String> {
    at(value, shape, "answer")
}

fn kind(v: &Value) -> &'static str {
    match v {
        Value::Null => "null",
        Value::Bool(_) => "a boolean",
        Value::Int(_) => "a whole number",
        Value::Num(_) => "a number",
        Value::Str(_) => "text",
        Value::List(_) => "a list",
        Value::Obj(_) => "an object",
    }
}

fn at(value: &Value, shape: &Shape, path: &str) -> Result<(), String> {
    let wrong = |what: &str| Err(format!("{path}: {what} expected, {} found", kind(value)));
    match (shape, value) {
        (Shape::Named(_, s) | Shape::Absent(s), _) => at(value, s, path),
        (Shape::Opt(_), Value::Null) => Ok(()),
        (Shape::Opt(s), _) => at(value, s, path),
        (Shape::Bool, Value::Bool(_)) | (Shape::Int, Value::Int(_)) | (Shape::Str, Value::Str(_)) => Ok(()),
        (Shape::Num, Value::Num(_) | Value::Int(_)) => Ok(()),
        (Shape::Word(words), Value::Str(s)) if words.contains(&s.as_str()) => Ok(()),
        (Shape::Word(words), Value::Str(s)) => Err(format!("{path}: '{s}' is none of {}", words.join(", "))),
        (Shape::List(s), Value::List(items)) => {
            items.iter().enumerate().try_for_each(|(i, item)| at(item, s, &format!("{path}[{i}]")))
        }
        (Shape::Obj(fields), Value::Obj(given)) => {
            let names: BTreeSet<&str> = fields.iter().map(|(n, _)| *n).collect();
            if let Some((extra, _)) = given.iter().find(|(n, _)| !names.contains(n.as_str())) {
                return Err(format!("{path}: '{extra}' is not one of its fields"));
            }
            for (name, s) in fields.iter() {
                match given.iter().find(|(n, _)| n == name) {
                    Some((_, v)) => at(v, s, &format!("{path}.{name}"))?,
                    None if matches!(s, Shape::Absent(_)) => {}
                    None => return Err(format!("{path}: '{name}' is missing")),
                }
            }
            Ok(())
        }
        (Shape::Bool, _) => wrong("a boolean"),
        (Shape::Int, _) => wrong("a whole number"),
        (Shape::Num, _) => wrong("a number"),
        (Shape::Str | Shape::Word(_), _) => wrong("text"),
        (Shape::List(_), _) => wrong("a list"),
        (Shape::Obj(_), _) => wrong("an object"),
    }
}

/// The line that says `value`. In a debug build, an answer that has not got its shape is a
/// bug of this crate: it stops there, so that every test of the command finds it.
// Only in a debug build: a bug of this crate, found by its tests.
#[allow(clippy::panic)]
pub fn say(shape: &Shape, value: &Value) -> String {
    if cfg!(debug_assertions) {
        if let Err(why) = check(value, shape) {
            panic!("an answer of --json does not have its shape: {why}");
        }
    }
    value.line()
}

const VERSION: (&str, Shape) = ("version", Shape::Int);

const SILENT: Shape = Shape::Named(
    "SilentMachine",
    &Shape::Obj(&[("host", Shape::Str), ("gone_for", Shape::Opt(&Shape::Num)), ("why", Shape::Str)]),
);

const CYCLE: Shape = Shape::Named(
    "CycleStatus",
    &Shape::Obj(&[
        ("state", Shape::Str),
        ("lifecycle", Shape::Opt(&Shape::Str)),
        ("rt_priority", Shape::Opt(&Shape::Int)),
        ("period", Shape::Num),
        ("deadline", Shape::Num),
        ("cycle", Shape::Int),
        ("steps", Shape::Int),
        ("held", Shape::Int),
        ("withheld", Shape::Int),
        ("late_cause", Shape::Opt(&Shape::Str)),
        ("late_cause_s", Shape::Num),
        ("deadline_misses", Shape::Int),
        ("skipped", Shape::Int),
        ("last_step", Shape::Num),
        ("max_step", Shape::Num),
        ("last_late", Shape::Num),
        ("max_late", Shape::Num),
        ("lock_waits", Shape::Int),
        ("lock_max_wait", Shape::Num),
        ("lock_max_hold", Shape::Num),
        ("allocations", Shape::Opt(&Shape::Int)),
        ("lost", Shape::Int),
        ("busy", Shape::Int),
        ("console_lost", Shape::Int),
        ("cause", Shape::Opt(&Shape::Str)),
        ("role", Shape::Opt(&Shape::Str)),
    ]),
);

/// `crom ps --json`.
pub const PS: Shape = Shape::Named(
    "PsAnswer",
    &Shape::Obj(&[
        VERSION,
        ("daemon", Shape::Bool),
        (
            "nodes",
            Shape::List(&Shape::Named(
                "PsNode",
                &Shape::Obj(&[
                    ("node", Shape::Str),
                    ("where", Shape::Str),
                    ("pid", Shape::Opt(&Shape::Int)),
                    ("alive", Shape::Bool),
                    ("inputs", Shape::Int),
                    ("outputs", Shape::Int),
                    ("services", Shape::Int),
                    ("retries", Shape::Int),
                    ("lost", Shape::Int),
                    ("cycle", Shape::Opt(&CYCLE)),
                ]),
            )),
        ),
        ("silent", Shape::List(&SILENT)),
    ]),
);

const TOPIC_ROW: Shape = Shape::Named(
    "TopTopic",
    &Shape::Obj(&[
        ("topic", Shape::Str),
        ("type", Shape::Str),
        ("writers", Shape::Int),
        ("outside_writers", Shape::Int),
        ("readers", Shape::Int),
        ("outside_readers", Shape::Int),
        ("hz", Shape::Opt(&Shape::Num)),
        ("age_s", Shape::Opt(&Shape::Num)),
        ("size", Shape::Opt(&Shape::Int)),
        ("memory", Shape::Int),
        ("lag", Shape::Opt(&Shape::Int)),
    ]),
);

/// `crom top --json`.
pub const TOP: Shape = Shape::Named(
    "TopAnswer",
    &Shape::Obj(&[
        VERSION,
        ("daemon", Shape::Bool),
        ("topics", Shape::List(&TOPIC_ROW)),
        ("machines", Shape::List(&Shape::Obj(&[("machine", Shape::Str), ("topics", Shape::List(&TOPIC_ROW))]))),
        ("silent", Shape::List(&SILENT)),
    ]),
);

/// `crom graph --json`.
pub const GRAPH: Shape = Shape::Named(
    "GraphAnswer",
    &Shape::Obj(&[
        VERSION,
        ("daemon", Shape::Bool),
        (
            "connections",
            Shape::List(&Shape::Obj(&[
                ("from", Shape::Str),
                ("topic", Shape::Str),
                ("to", Shape::Str),
                ("via", Shape::Str),
            ])),
        ),
        ("ends", Shape::List(&TOPIC_END)),
        ("boxes", Shape::List(&MAP_BOX)),
        ("links", Shape::List(&MAP_LINK)),
        ("unreached", Shape::Opt(&Shape::Str)),
        ("silent", Shape::List(&SILENT)),
    ]),
);

const HEALTH: Shape = Shape::Word(&["ok", "idle", "outside", "warn", "bad"]);

/// An end of a topic, with its own type. `kept`: nothing of it crosses to other machines.
const TOPIC_END: Shape = Shape::Named(
    "TopicEnd",
    &Shape::Obj(&[
        ("topic", Shape::Str),
        ("node", Shape::Str),
        ("writes", Shape::Bool),
        ("type", Shape::Str),
        ("origin", Shape::Word(&["here", "crom", "ros2"])),
        ("machine", Shape::Opt(&Shape::Str)),
        ("alive", Shape::Bool),
        ("kept", Shape::Bool),
    ]),
);

/// A box of the map: a component, a node, or the missing end of a connection.
const MAP_BOX: Shape = Shape::Named(
    "MapBox",
    &Shape::Obj(&[
        ("id", Shape::Str),
        ("kind", Shape::Word(&["component", "ros2", "crom", "nobody"])),
        ("lines", Shape::List(&Shape::Str)),
        ("health", HEALTH),
        ("detail", Shape::List(&Shape::Str)),
    ]),
);

/// A link of the map, from writer to reader or from client to server.
const MAP_LINK: Shape = Shape::Named(
    "MapLink",
    &Shape::Obj(&[
        ("kind", Shape::Word(&["topic", "service", "action"])),
        ("name", Shape::Str),
        ("from", Shape::Str),
        ("to", Shape::Str),
        ("health", HEALTH),
        ("rate", Shape::Opt(&Shape::Num)),
        ("back_rate", Shape::Opt(&Shape::Num)),
        ("detail", Shape::List(&Shape::Str)),
    ]),
);

const PORT_KIND: Shape = Shape::Word(&["in", "out", "server", "client", "action_server", "action_client"]);

/// `crom remap --json`.
pub const REMAP_PORTS: Shape = Shape::Named(
    "RemapPortsAnswer",
    &Shape::Obj(&[
        VERSION,
        (
            "components",
            Shape::List(&Shape::Named(
                "RemapComponent",
                &Shape::Obj(&[
                    ("machine", Shape::Str),
                    ("node", Shape::Str),
                    ("pid", Shape::Int),
                    (
                        "ports",
                        Shape::List(&Shape::Named(
                            "RemapPort",
                            &Shape::Obj(&[
                                ("kind", PORT_KIND),
                                ("declared", Shape::Str),
                                ("current", Shape::Str),
                                ("type", Shape::Str),
                            ]),
                        )),
                    ),
                ]),
            )),
        ),
    ]),
);

/// `crom remap <component> ... --json`, `--reset`, `--check`.
pub const REMAPPED: Shape = Shape::Named(
    "RemapAnswer",
    &Shape::Obj(&[
        VERSION,
        ("node", Shape::Str),
        ("done", Shape::Bool),
        (
            "rules",
            Shape::List(&Shape::Named(
                "RemapRule",
                &Shape::Obj(&[("port", Shape::Str), ("kind", PORT_KIND), ("before", Shape::Str), ("now", Shape::Str)]),
            )),
        ),
    ]),
);

/// `crom clock --json`.
pub const CLOCK: Shape = Shape::Named(
    "ClockAnswer",
    &Shape::Obj(&[
        VERSION,
        ("source", Shape::Str),
        ("now_ns", Shape::Int),
        ("pace", Shape::Num),
        ("resets", Shape::Int),
        ("daemon", Shape::Opt(&Shape::Str)),
        ("common", Shape::Opt(&Shape::Str)),
        ("outside", Shape::List(&Shape::Str)),
    ]),
);

/// `crom topic list --json`.
pub const TOPIC_LIST: Shape = Shape::Named(
    "TopicListAnswer",
    &Shape::Obj(&[
        VERSION,
        (
            "topics",
            Shape::List(&Shape::Obj(&[
                ("name", Shape::Str),
                ("types", Shape::List(&Shape::Str)),
                ("origins", Shape::List(&Shape::Str)),
            ])),
        ),
    ]),
);

/// `crom node list --json`: every node, where it comes from (`crom`, `ros2`) and its machine
/// when it is known.
pub const NODE_LIST: Shape = Shape::Named(
    "NodeListAnswer",
    &Shape::Obj(&[
        VERSION,
        (
            "nodes",
            Shape::List(&Shape::Obj(&[
                ("name", Shape::Str),
                ("origin", Shape::Str),
                ("machine", Shape::Opt(&Shape::Str)),
            ])),
        ),
    ]),
);

const SERVED: Shape = Shape::Named(
    "Served",
    &Shape::Obj(&[("name", Shape::Str), ("types", Shape::List(&Shape::Str)), ("origins", Shape::List(&Shape::Str))]),
);

/// `crom service list --json`: each service, its types and where its servers come from.
pub const SERVICE_LIST: Shape =
    Shape::Named("ServiceListAnswer", &Shape::Obj(&[VERSION, ("services", Shape::List(&SERVED))]));

/// `crom action list --json`: each action, its types and where its servers come from.
pub const ACTION_LIST: Shape =
    Shape::Named("ActionListAnswer", &Shape::Obj(&[VERSION, ("actions", Shape::List(&SERVED))]));

const ENDPOINT: Shape = Shape::Named(
    "TopicEndpoint",
    &Shape::Obj(&[
        ("node", Shape::Str),
        ("pid", Shape::Int),
        ("capacity", Shape::Int),
        ("fixed", Shape::Bool),
        ("grown", Shape::Int),
        ("reliable", Shape::Bool),
        ("transient_local", Shape::Bool),
        ("depth", Shape::Int),
        ("integrity", Shape::Bool),
        ("refused", Shape::Int),
    ]),
);

/// `crom topic info --json`.
pub const TOPIC_INFO: Shape = Shape::Named(
    "TopicInfoAnswer",
    &Shape::Obj(&[
        VERSION,
        ("topic", Shape::Str),
        ("types", Shape::List(&Shape::Str)),
        ("type_hash", Shape::Str),
        ("publishers", Shape::List(&ENDPOINT)),
        ("subscribers", Shape::List(&ENDPOINT)),
    ]),
);

/// `crom lifecycle list --json`.
pub const LIFECYCLE_LIST: Shape = Shape::Named(
    "LifecycleListAnswer",
    &Shape::Obj(&[
        VERSION,
        (
            "components",
            Shape::List(&Shape::Obj(&[
                ("node", Shape::Str),
                ("where", Shape::Str),
                ("pid", Shape::Int),
                ("state", Shape::Str),
            ])),
        ),
    ]),
);

/// `crom lifecycle get --json`.
pub const LIFECYCLE_GET: Shape = Shape::Named(
    "LifecycleGetAnswer",
    &Shape::Obj(&[VERSION, ("node", Shape::Str), ("where", Shape::Str), ("state", Shape::Str)]),
);

/// `crom param list --json`.
pub const PARAM_LIST: Shape = Shape::Named(
    "ParamListAnswer",
    &Shape::Obj(&[
        VERSION,
        (
            "nodes",
            Shape::List(&Shape::Obj(&[
                ("node", Shape::Str),
                ("parameters", Shape::List(&Shape::Str)),
                ("error", Shape::Opt(&Shape::Str)),
            ])),
        ),
    ]),
);

/// `crom param get --json`.
pub const PARAM_GET: Shape = Shape::Named(
    "ParamGetAnswer",
    &Shape::Obj(&[VERSION, ("node", Shape::Str), ("name", Shape::Str), ("type", Shape::Str), ("value", Shape::Str)]),
);

/// `crom param describe <node> --json`: each parameter of a node with what it says of it.
pub const PARAM_DESCRIBE: Shape = Shape::Named(
    "ParamDescribeAnswer",
    &Shape::Obj(&[
        VERSION,
        ("node", Shape::Str),
        (
            "parameters",
            Shape::List(&Shape::Named(
                "ParamDescribed",
                &Shape::Obj(&[
                    ("name", Shape::Str),
                    ("type", Shape::Str),
                    ("value", Shape::Opt(&Shape::Str)),
                    ("description", Shape::Str),
                    ("read_only", Shape::Bool),
                    ("range", Shape::Opt(&Shape::List(&Shape::Num))),
                ]),
            )),
        ),
    ]),
);

const MODE_TABLE: Shape = Shape::Named(
    "ModeTable",
    &Shape::Obj(&[
        (
            "modes",
            Shape::List(&Shape::Obj(&[
                ("name", Shape::Str),
                ("active", Shape::List(&Shape::Str)),
                (
                    "parameters",
                    Shape::List(&Shape::Obj(&[("component", Shape::Str), ("name", Shape::Str), ("value", Shape::Str)])),
                ),
                ("fallback", Shape::Str),
            ])),
        ),
        ("initial", Shape::Str),
        ("safe", Shape::Str),
        ("within_ms", Shape::Int),
        ("settle_ms", Shape::Int),
        ("rules", Shape::List(&Shape::Obj(&[("when", Shape::Str), ("go", Shape::Str)]))),
    ]),
);

const MODE_STATUS: Shape = Shape::Named(
    "ModeStatus",
    &Shape::Obj(&[
        ("number", Shape::Int),
        ("asked", Shape::Str),
        ("reached", Shape::Opt(&Shape::Str)),
        ("phase", Shape::Str),
        ("cause", Shape::Str),
        ("missing", Shape::List(&Shape::Str)),
    ]),
);

const MODE_EVENT: Shape = Shape::Named(
    "ModeEvent",
    &Shape::Obj(&[
        ("wall_ns", Shape::Int),
        ("domain_ns", Shape::Int),
        ("from", Shape::Opt(&Shape::Str)),
        ("to", Shape::Str),
        ("cause", Shape::Str),
        ("phase", Shape::Str),
        ("took_ms", Shape::Num),
        ("detail", Shape::List(&Shape::Str)),
    ]),
);

/// `crom mode --json` and `crom mode log --json` (with `log`).
pub const MODE: Shape = Shape::Named(
    "ModeAnswer",
    &Shape::Obj(&[
        VERSION,
        (
            "machines",
            Shape::List(&Shape::Obj(&[
                ("machine", Shape::Str),
                ("table", MODE_TABLE),
                ("status", Shape::Opt(&MODE_STATUS)),
                ("log", Shape::Absent(&Shape::List(&MODE_EVENT))),
            ])),
        ),
    ]),
);

const BOX_EVENT: Shape = Shape::Named(
    "BlackboxEvent",
    &Shape::Obj(&[
        ("wall_ns", Shape::Int),
        ("domain_ns", Shape::Int),
        ("mono_ns", Shape::Int),
        ("kind", Shape::Str),
        ("level", Shape::Str),
        ("pid", Shape::Int),
        ("source", Shape::Str),
        ("text", Shape::Str),
    ]),
);

/// `crom blackbox --json`.
pub const BLACKBOX: Shape = Shape::Named(
    "BlackboxAnswer",
    &Shape::Obj(&[VERSION, ("on", Shape::Bool), ("dir", Shape::Str), ("events", Shape::List(&BOX_EVENT))]),
);

/// `crom blackbox incidents --json`.
pub const BLACKBOX_INCIDENTS: Shape = Shape::Named(
    "BlackboxIncidentsAnswer",
    &Shape::Obj(&[
        VERSION,
        ("incidents", Shape::List(&Shape::Obj(&[("name", Shape::Str), ("path", Shape::Str), ("events", Shape::Int)]))),
    ]),
);

/// `crom blackbox show --json`.
pub const BLACKBOX_SHOW: Shape =
    Shape::Named("BlackboxShowAnswer", &Shape::Obj(&[VERSION, ("events", Shape::List(&BOX_EVENT))]));

/// `crom audit --json`: who did what (D-140).
pub const AUDIT: Shape = Shape::Named(
    "AuditAnswer",
    &Shape::Obj(&[
        VERSION,
        (
            "entries",
            Shape::List(&Shape::Named(
                "AuditEntry",
                &Shape::Obj(&[
                    ("wall_ns", Shape::Int),
                    ("domain_ns", Shape::Int),
                    ("pid", Shape::Int),
                    ("op", Shape::Str),
                    ("target", Shape::Str),
                    ("detail", Shape::Str),
                    ("result", Shape::Str),
                    ("by", Shape::Str),
                    ("actor", Shape::Opt(&Shape::Str)),
                ]),
            )),
        ),
    ]),
);

/// `crom check --json`.
pub const CHECK: Shape = Shape::Named(
    "CheckAnswer",
    &Shape::Obj(&[
        VERSION,
        ("fits", Shape::Bool),
        ("errors", Shape::Int),
        ("components", Shape::List(&Shape::Str)),
        (
            "findings",
            Shape::List(&Shape::Obj(&[("level", Shape::Word(&["error", "warning", "note"])), ("text", Shape::Str)])),
        ),
        ("sealed", Shape::Opt(&Shape::Str)),
    ]),
);

/// `crom trace stats --json`.
pub const TRACE_STATS: Shape = Shape::Named(
    "TraceStatsAnswer",
    &Shape::Obj(&[
        VERSION,
        (
            "spans",
            Shape::List(&Shape::Obj(&[
                ("span", Shape::Str),
                ("count", Shape::Int),
                ("hz", Shape::Opt(&Shape::Num)),
                ("time_avg_ns", Shape::Opt(&Shape::Int)),
                ("time_max_ns", Shape::Int),
                ("time_p99_ns", Shape::Int),
                ("period_avg_ns", Shape::Opt(&Shape::Int)),
                ("period_min_ns", Shape::Opt(&Shape::Int)),
                ("period_max_ns", Shape::Opt(&Shape::Int)),
                ("late_max_ns", Shape::Opt(&Shape::Int)),
            ])),
        ),
    ]),
);

/// `crom tf tree --json` and `crom tf list --json` (D-90).
pub const TF_FRAMES: Shape = Shape::Named(
    "TfFramesAnswer",
    &Shape::Obj(&[
        VERSION,
        (
            "frames",
            Shape::List(&Shape::Obj(&[
                ("frame", Shape::Str),
                ("parent", Shape::Opt(&Shape::Str)),
                ("static", Shape::Bool),
                ("hz", Shape::Opt(&Shape::Num)),
                ("age_s", Shape::Opt(&Shape::Num)),
            ])),
        ),
    ]),
);

/// Each line of `crom tf echo --json` (D-90).
pub const TF_ECHO: Shape = Shape::Named(
    "TfEchoAnswer",
    &Shape::Obj(&[
        VERSION,
        ("source", Shape::Str),
        ("target", Shape::Str),
        ("static", Shape::Bool),
        ("stamp_s", Shape::Opt(&Shape::Num)),
        ("age_s", Shape::Opt(&Shape::Num)),
        ("extrapolated", Shape::Bool),
        ("translation", Shape::List(&Shape::Num)),
        ("quaternion", Shape::List(&Shape::Num)),
        ("rpy", Shape::List(&Shape::Num)),
    ]),
);

/// The spans of a time, as a program draws them (`crom::traces::spans_json`).
pub const TRACE_SPANS: Shape = Shape::Named(
    "TraceSpansAnswer",
    &Shape::Obj(&[
        VERSION,
        ("lost", Shape::Int),
        ("left_out", Shape::Int),
        (
            "spans",
            Shape::List(&Shape::Named(
                "TraceSpan",
                &Shape::Obj(&[
                    ("span", Shape::Str),
                    ("start_ns", Shape::Int),
                    ("end_ns", Shape::Int),
                    ("scheduled_ns", Shape::Opt(&Shape::Int)),
                    ("pid", Shape::Int),
                ]),
            )),
        ),
    ]),
);

/// `crom deploy check --json`: the system a file describes, its machines, and how `crom
/// check` found it when it was asked.
pub const DEPLOY_TARGETS: Shape = Shape::Named(
    "DeployTargetsAnswer",
    &Shape::Obj(&[
        VERSION,
        ("system", Shape::Str),
        ("file", Shape::Str),
        ("build_on", Shape::Str),
        (
            "machines",
            Shape::List(&Shape::Named(
                "DeployMachine",
                &Shape::Obj(&[
                    ("name", Shape::Str),
                    ("ssh", Shape::Str),
                    ("platform", Shape::Str),
                    ("root", Shape::Str),
                    ("processes", Shape::List(&Shape::Str)),
                ]),
            )),
        ),
        ("checked", Shape::Opt(&Shape::Obj(&[("errors", Shape::Int), ("report", Shape::Str)]))),
    ]),
);

/// `crom doctor --json`: whether a machine can take the system, check by check.
pub const DOCTOR: Shape = Shape::Named(
    "DoctorAnswer",
    &Shape::Obj(&[
        VERSION,
        ("machine", Shape::Str),
        ("ssh", Shape::Str),
        ("ready", Shape::Bool),
        ("checks", Shape::List(&Shape::Obj(&[("level", Shape::Word(&["ok", "warn", "fail"])), ("text", Shape::Str)]))),
    ]),
);

/// `crom deploy status --json`: the release that runs on a machine, its units, and the
/// releases kept.
pub const DEPLOY_STATUS: Shape = Shape::Named(
    "DeployStatusAnswer",
    &Shape::Obj(&[
        VERSION,
        ("system", Shape::Str),
        ("machine", Shape::Str),
        ("ssh", Shape::Str),
        ("root", Shape::Str),
        ("release", Shape::Opt(&Shape::Int)),
        ("from", Shape::Opt(&Shape::Str)),
        ("workspace", Shape::Opt(&Shape::Str)),
        ("made", Shape::Opt(&Shape::Str)),
        ("environment", Shape::Opt(&Shape::Str)),
        ("signature", Shape::Opt(&Shape::Word(&["none", "valid", "invalid"]))),
        ("fingerprint", Shape::Opt(&Shape::Str)),
        ("covers", Shape::Opt(&Shape::Word(&["all", "configuration"]))),
        ("journal", Shape::Opt(&Shape::Str)),
        ("active", Shape::Opt(&Shape::Str)),
        ("boot", Shape::Opt(&Shape::Str)),
        (
            "units",
            Shape::List(&Shape::Obj(&[
                ("unit", Shape::Str),
                ("state", Shape::Str),
                ("restarts", Shape::Opt(&Shape::Int)),
                ("since", Shape::Opt(&Shape::Str)),
                ("crash", Shape::Opt(&Shape::Obj(&[("at", Shape::Str), ("signal", Shape::Str)]))),
            ])),
        ),
        (
            "releases",
            Shape::List(&Shape::Obj(&[
                ("number", Shape::Int),
                ("good", Shape::Bool),
                ("bad", Shape::Bool),
                ("current", Shape::Bool),
            ])),
        ),
        ("space", Shape::Opt(&Shape::Str)),
    ]),
);

/// `crom deploy --json` and `crom deploy rollback --json`: one of these per line, as it
/// goes: the start, each step begun and ended, how far a long one is (at most once a second:
/// `done` of `total` in `unit`, and the seconds nothing moved), a line it said, and how it ended.
pub const DEPLOY_EVENT: Shape = Shape::Named(
    "DeployEventAnswer",
    &Shape::Obj(&[
        VERSION,
        ("event", Shape::Word(&["start", "step", "progress", "stepped", "line", "done", "failed"])),
        ("system", Shape::Absent(&Shape::Str)),
        ("machine", Shape::Absent(&Shape::Str)),
        ("n", Shape::Absent(&Shape::Int)),
        ("done", Shape::Absent(&Shape::Int)),
        ("total", Shape::Absent(&Shape::Int)),
        ("unit", Shape::Absent(&Shape::Word(&["packages", "bytes", "processes"]))),
        ("what", Shape::Absent(&Shape::Str)),
        ("said", Shape::Absent(&Shape::Str)),
        ("seconds", Shape::Absent(&Shape::Num)),
        ("quiet_s", Shape::Absent(&Shape::Int)),
        ("text", Shape::Absent(&Shape::Str)),
        ("release", Shape::Absent(&Shape::Int)),
        ("why", Shape::Absent(&Shape::Str)),
    ]),
);

/// A core of a machine, in `crom usage --json`.
const USAGE_CORE: Shape = Shape::Named(
    "UsageCore",
    &Shape::Obj(&[
        ("core", Shape::Int),
        ("busy", Shape::Opt(&Shape::Num)),
        ("isolated", Shape::Bool),
        ("rt", Shape::Bool),
    ]),
);

/// A CROM process (or the daemon), in `crom usage --json`.
const USAGE_PROCESS: Shape = Shape::Named(
    "UsageProcess",
    &Shape::Obj(&[
        ("pid", Shape::Int),
        ("start", Shape::Int),
        ("nodes", Shape::List(&Shape::Str)),
        ("daemon", Shape::Bool),
        ("cpu", Shape::Opt(&Shape::Num)),
        ("memory", Shape::Opt(&Shape::Int)),
        ("threads", Shape::Opt(&Shape::Int)),
        ("switches", Shape::Opt(&Shape::Num)),
        ("faults", Shape::Opt(&Shape::Num)),
    ]),
);

/// The cycles of a component, in `crom usage --json`.
const USAGE_CYCLE: Shape = Shape::Named(
    "UsageCycle",
    &Shape::Obj(&[
        ("node", Shape::Str),
        ("role", Shape::Opt(&Shape::Str)),
        ("pid", Shape::Int),
        ("state", Shape::Str),
        ("period", Shape::Num),
        ("deadline", Shape::Num),
        ("core", Shape::Opt(&Shape::Int)),
        ("rt_priority", Shape::Opt(&Shape::Int)),
        ("steps", Shape::Opt(&Shape::Num)),
        ("held", Shape::Opt(&Shape::Num)),
        ("withheld", Shape::Opt(&Shape::Num)),
        ("deadline_misses", Shape::Opt(&Shape::Num)),
        ("skipped", Shape::Opt(&Shape::Num)),
        ("lock_waits", Shape::Opt(&Shape::Num)),
        ("allocations", Shape::Opt(&Shape::Num)),
        ("last_step", Shape::Num),
        ("last_late", Shape::Num),
        ("max_step", Shape::Num),
        ("max_late", Shape::Num),
    ]),
);

/// A machine, in `crom usage --json`.
const USAGE_MACHINE: Shape = Shape::Named(
    "UsageMachine",
    &Shape::Obj(&[
        ("machine", Shape::Str),
        ("local", Shape::Bool),
        ("interval", Shape::Opt(&Shape::Num)),
        ("cpu", Shape::Opt(&Shape::Num)),
        ("cores", Shape::List(&USAGE_CORE)),
        (
            "memory",
            Shape::Obj(&[
                ("total", Shape::Opt(&Shape::Int)),
                ("available", Shape::Opt(&Shape::Int)),
                ("shm", Shape::Opt(&Shape::Int)),
                ("crom", Shape::Int),
            ]),
        ),
        ("network", Shape::Obj(&[("in", Shape::Opt(&Shape::Num)), ("out", Shape::Opt(&Shape::Num))])),
        ("temperature", Shape::Opt(&Shape::Num)),
        ("processes", Shape::List(&USAGE_PROCESS)),
        ("cycles", Shape::List(&USAGE_CYCLE)),
    ]),
);

/// `crom usage --json` (D-154): what each machine, process and cycle costs.
pub const USAGE: Shape = Shape::Named(
    "UsageAnswer",
    &Shape::Obj(&[VERSION, ("machines", Shape::List(&USAGE_MACHINE)), ("silent", Shape::List(&SILENT))]),
);

/// Every answer, as TypeScript names them.
pub const ANSWERS: &[&Shape] = &[
    &PS,
    &TOP,
    &GRAPH,
    &REMAP_PORTS,
    &REMAPPED,
    &CLOCK,
    &TOPIC_LIST,
    &TOPIC_INFO,
    &NODE_LIST,
    &SERVICE_LIST,
    &ACTION_LIST,
    &LIFECYCLE_LIST,
    &LIFECYCLE_GET,
    &PARAM_LIST,
    &PARAM_GET,
    &PARAM_DESCRIBE,
    &MODE,
    &BLACKBOX,
    &BLACKBOX_INCIDENTS,
    &BLACKBOX_SHOW,
    &AUDIT,
    &CHECK,
    &TRACE_STATS,
    &TRACE_SPANS,
    &DEPLOY_TARGETS,
    &DOCTOR,
    &DEPLOY_STATUS,
    &DEPLOY_EVENT,
    &TF_FRAMES,
    &TF_ECHO,
    &USAGE,
];

// TypeScript of `shape`; its named parts are added to `named` (once each).
fn ts(shape: &Shape, named: &mut Vec<(&'static str, String)>) -> String {
    match shape {
        Shape::Bool => "boolean".into(),
        Shape::Int | Shape::Num => "number".into(),
        Shape::Str => "string".into(),
        Shape::Word(words) => words.iter().map(|w| format!("'{w}'")).collect::<Vec<_>>().join(" | "),
        Shape::Opt(s) => format!("{} | null", ts(s, named)),
        Shape::List(s) => match s {
            Shape::Opt(_) | Shape::Word(_) => format!("({})[]", ts(s, named)),
            _ => format!("{}[]", ts(s, named)),
        },
        Shape::Absent(s) => ts(s, named),
        Shape::Obj(fields) => {
            let mut out = String::from("{");
            for (name, s) in fields.iter() {
                let optional = if matches!(s, Shape::Absent(_)) { "?" } else { "" };
                // The version is that of the formats this was written from.
                let ty = if *name == "version" { crate::system::json::VERSION.to_string() } else { ts(s, named) };
                let _ = write!(out, " {name}{optional}: {ty};");
            }
            out.push_str(" }");
            out
        }
        Shape::Named(name, s) => {
            if !named.iter().any(|(n, _)| n == name) {
                // Reserved first, so that a shape inside itself would not loop.
                named.push((name, String::new()));
                let body = ts(s, named);
                if let Some(entry) = named.iter_mut().find(|(n, _)| n == name) {
                    entry.1 = body;
                }
            }
            (*name).to_string()
        }
    }
}

// Summaries of the named responses and nested records exported by @crom/types.
const ANSWER_DOCS: &[(&str, &str)] = &[
    ("PsAnswer", "Result of `crom ps --json`: components and daemon visibility in the domain."),
    ("PsNode", "A component's process, endpoints and most recent cycle observation."),
    ("CycleStatus", "Cycle counters and timing from the status page. Timing values are in seconds."),
    ("SilentMachine", "A machine that did not respond and how long it has been unreachable, if known."),
    ("TopAnswer", "Result of `crom top --json`: topic statistics grouped by machine."),
    ("TopTopic", "Observed topic counts, publication rate and shared-memory use."),
    ("GraphAnswer", "Result of `crom graph --json`: endpoints, logical connections and graph layout data."),
    ("TopicEnd", "A topic endpoint and the origin of its discovery information."),
    ("MapBox", "A node in the graph visualization, with labels and health information."),
    ("MapLink", "A topic, service or action edge in the graph visualization."),
    ("RemapPortsAnswer", "Result of listing ports that can be remapped."),
    ("RemapComponent", "A component and the communication ports it exposes for remapping."),
    ("RemapPort", "A port's declared and current names and its ROS type."),
    ("RemapAnswer", "Result of applying a set of remapping rules to one component."),
    ("RemapRule", "The old and new bindings of a port after a successfully applied rule."),
    ("ClockAnswer", "Result of `crom clock --json`: domain time, source and clock resets."),
    ("TopicListAnswer", "Result of `crom topic list --json`: names, types and origins of observed topics."),
    ("TopicInfoAnswer", "Result of `crom topic info --json` for one topic, including its endpoint settings."),
    ("TopicEndpoint", "A publisher or subscriber and the observed settings of its connection."),
    ("NodeListAnswer", "Result of `crom node list --json`: discovered nodes and their origins."),
    ("ServiceListAnswer", "Result of `crom service list --json`: discovered services and types."),
    ("Served", "A discovered service or action name and the types and origins reported for it."),
    ("ActionListAnswer", "Result of `crom action list --json`: discovered actions and types."),
    ("LifecycleListAnswer", "Result of `crom lifecycle list --json`: managed components and their states."),
    ("LifecycleGetAnswer", "Result of `crom lifecycle get --json` for one component."),
    ("ParamListAnswer", "Result of `crom param list --json`: declared parameters grouped by component."),
    ("ParamGetAnswer", "Result of `crom param get --json`. The current value is represented as text."),
    ("ParamDescribeAnswer", "Result of `crom param describe --json`: parameter metadata for one component."),
    ("ParamDescribed", "A parameter's name, type, value and constraints, as reported by its component."),
    ("ModeAnswer", "Mode tables, current state and optional change history grouped by machine."),
    ("ModeTable", "A machine's configured modes and the rules and timings of mode changes."),
    ("ModeStatus", "The state and outcome of the latest mode request."),
    ("ModeEvent", "A recorded mode transition, with wall and domain timestamps in nanoseconds."),
    ("BlackboxAnswer", "Black-box recorder configuration and the selected event history."),
    ("BlackboxEvent", "A recorded CROM event. The three clock readings are in nanoseconds."),
    ("BlackboxIncidentsAnswer", "The available black-box incident recordings and their event counts."),
    ("BlackboxShowAnswer", "The events stored in the selected black-box incident recording."),
    ("AuditAnswer", "The selected entries from the CROM audit log."),
    ("AuditEntry", "An operation recorded in the audit log, together with its outcome and timestamps."),
    ("CheckAnswer", "The result of checking a system: whether it fits and the findings for its components."),
    ("TraceStatsAnswer", "Aggregated execution trace statistics for the selected observation window."),
    ("TraceSpansAnswer", "Individual execution spans and counts of records lost or omitted."),
    ("TraceSpan", "One execution span, timed in nanoseconds on the monotonic clock."),
    ("DeployTargetsAnswer", "The machines and processes in a deployment plan and its optional check result."),
    ("DeployMachine", "The target machine, workspace and processes declared for deployment."),
    ("DoctorAnswer", "Readiness checks executed for a deployment target."),
    ("DeployStatusAnswer", "The active deployment, known releases and managed units on a target machine."),
    ("DeployEventAnswer", "A progress or terminal event emitted by a deployment operation."),
    ("TfFramesAnswer", "The observed coordinate frames and their relationships."),
    ("TfEchoAnswer", "The reported transform between the requested source and target frames."),
    ("UsageAnswer", "Resource use per machine, process and cycle, sampled over an observation interval."),
    ("UsageMachine", "CPU, memory, networking and process measurements for a machine."),
    ("UsageCore", "Resource use reported for an individual CPU core."),
    ("UsageProcess", "Resource use of one process and the cycles it runs."),
    ("UsageCycle", "Execution measurements of one cycle in a process."),
];

/// `answers.ts` of `@crom/types`: the TypeScript of every answer of `--json`.
pub fn typescript() -> String {
    let mut named = Vec::new();
    for shape in ANSWERS {
        ts(shape, &mut named);
    }
    let mut out = String::from(
        "// Generated by crom generate ts --answers, from the shapes of crom-cli. Do not edit.\n//\n\
         // What the commands of crom say with --json: the same in Node and in a browser.\n",
    );
    for (name, body) in &named {
        let _ = writeln!(out);
        if let Some((_, summary)) = ANSWER_DOCS.iter().find(|(documented, _)| documented == name) {
            let _ = writeln!(out, "/** {summary} */");
        }
        let _ = writeln!(out, "export interface {name} {body}");
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn obj(fields: Vec<(&str, Value)>) -> Value {
        Value::obj(fields)
    }

    const SMALL: Shape = Shape::Obj(&[
        ("a", Shape::Int),
        ("b", Shape::Opt(&Shape::Str)),
        ("c", Shape::Absent(&Shape::List(&Shape::Num))),
        ("d", Shape::Word(&["x", "y"])),
    ]);

    #[test]
    fn what_fits_and_what_does_not() {
        let good = obj(vec![("a", Value::Int(1)), ("b", Value::Null), ("d", Value::Str("x".into()))]);
        assert_eq!(check(&good, &SMALL), Ok(()));
        let with_c = obj(vec![
            ("a", Value::Int(1)),
            ("b", Value::Str("t".into())),
            ("c", Value::List(vec![Value::Int(2), Value::Num(2.5)])),
            ("d", Value::Str("y".into())),
        ]);
        assert_eq!(check(&with_c, &SMALL), Ok(()));
        for (bad, why) in [
            (obj(vec![("b", Value::Null), ("d", Value::Str("x".into()))]), "answer: 'a' is missing"),
            (
                obj(vec![("a", Value::Num(1.5)), ("b", Value::Null), ("d", Value::Str("x".into()))]),
                "answer.a: a whole number expected, a number found",
            ),
            (
                obj(vec![("a", Value::Int(1)), ("b", Value::Null), ("d", Value::Str("z".into())), ("e", Value::Null)]),
                "answer: 'e' is not one of its fields",
            ),
            (
                obj(vec![("a", Value::Int(1)), ("b", Value::Null), ("d", Value::Str("z".into()))]),
                "answer.d: 'z' is none of x, y",
            ),
            (
                obj(vec![
                    ("a", Value::Int(1)),
                    ("b", Value::Null),
                    ("c", Value::List(vec![Value::Str("no".into())])),
                    ("d", Value::Str("x".into())),
                ]),
                "answer.c[0]: a number expected, text found",
            ),
            (Value::List(vec![]), "answer: an object expected, a list found"),
        ] {
            assert_eq!(check(&bad, &SMALL), Err(why.to_string()));
        }
    }

    #[test]
    #[cfg(debug_assertions)]
    #[should_panic(expected = "does not have its shape: answer: 'a' is missing")]
    fn saying_a_wrong_answer_stops_a_debug_build() {
        let _ = say(&SMALL, &obj(vec![]));
    }

    #[test]
    #[cfg(not(debug_assertions))]
    fn a_release_says_the_answer_as_it_is() {
        assert_eq!(say(&SMALL, &obj(vec![])), "{}\n");
    }

    #[test]
    fn the_typescript_of_every_answer() {
        let text = typescript();
        for expected in [
            "export interface PsAnswer { version: 1; daemon: boolean; nodes: PsNode[]; silent: SilentMachine[]; }",
            "export interface CycleStatus { state: string; lifecycle: string | null; rt_priority: number | null;",
            "export interface ModeAnswer { version: 1; machines: { machine: string; table: ModeTable; \
             status: ModeStatus | null; log?: ModeEvent[]; }[]; }",
            "findings: { level: 'error' | 'warning' | 'note'; text: string; }[];",
            "export interface TraceStatsAnswer {",
        ] {
            assert!(text.contains(expected), "missing {expected}\nin {text}");
        }
        // Each named shape once, every answer there.
        for name in ["SilentMachine", "CycleStatus", "TopTopic", "BlackboxEvent"] {
            assert_eq!(text.matches(&format!("export interface {name} ")).count(), 1, "{name}");
        }
        assert_eq!(text.matches("Answer {").count(), ANSWERS.len());
        for (comment, line) in text.lines().zip(text.lines().skip(1)) {
            if line.starts_with("export interface ") {
                assert!(comment.starts_with("/** "), "missing documentation for {line}");
            }
        }
    }
}
