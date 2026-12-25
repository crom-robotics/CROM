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

//! Parameters: values of a component that are given a name, a type and limits when it
//! starts, and that can be read and changed from outside while it runs.
//!
//! There are no callbacks here either. A parameter is declared with its default value,
//! which fixes its type, and with what it admits (a range, or no change at all). The
//! component reads it when it wants to; a change asked from outside is checked against
//! what was declared, applied between cycles, never inside a step, and seen at the next
//! read. A change that breaks what was declared is refused and whoever asked is told why.
//!
//! Outside, they are the parameters of a ROS 2 node: `ros2 param list|get|set|describe`
//! work on them, through the services of `rcl_interfaces` that the component serves.

use crate::component::{Component, Options};
use crate::error::{Error, MessageError};
use crate::io::{now_ns, BytesOut};
use crate::msg::cdr::{Reader, Sink, Writer};
use crate::service::BytesServer;
use crom_core::ros_args::RosArg;
use crom_idl::Source;
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};

/// Longest name of a parameter.
pub const MAX_PARAM_NAME: usize = 255;

/// The value of a parameter: one of the types ROS 2 parameters have.
#[derive(Debug, Clone, PartialEq)]
pub enum ParamValue {
    /// `true` or `false`.
    Bool(bool),
    /// A whole number.
    Integer(i64),
    /// A number.
    Double(f64),
    /// Text.
    String(String),
    /// Bytes.
    Bytes(Vec<u8>),
    /// Several of each.
    Bools(Vec<bool>),
    /// Several whole numbers.
    Integers(Vec<i64>),
    /// Several numbers.
    Doubles(Vec<f64>),
    /// Several texts.
    Strings(Vec<String>),
}

impl ParamValue {
    /// The number `rcl_interfaces/msg/ParameterType` gives the type of this value.
    pub fn type_code(&self) -> u8 {
        match self {
            ParamValue::Bool(_) => 1,
            ParamValue::Integer(_) => 2,
            ParamValue::Double(_) => 3,
            ParamValue::String(_) => 4,
            ParamValue::Bytes(_) => 5,
            ParamValue::Bools(_) => 6,
            ParamValue::Integers(_) => 7,
            ParamValue::Doubles(_) => 8,
            ParamValue::Strings(_) => 9,
        }
    }

    /// The name of the type of this value, as `ros2 param describe` shows it.
    pub fn type_name(&self) -> &'static str {
        type_name(self.type_code())
    }

    /// The value as the text a person would write: `true`, `3`, `1.5`, `[1, 2]`.
    pub fn to_text(&self) -> String {
        fn list<T>(items: &[T], show: impl Fn(&T) -> String) -> String {
            format!("[{}]", items.iter().map(show).collect::<Vec<_>>().join(", "))
        }
        match self {
            ParamValue::Bool(v) => v.to_string(),
            ParamValue::Integer(v) => v.to_string(),
            ParamValue::Double(v) => double_text(*v),
            ParamValue::String(v) => v.clone(),
            ParamValue::Bytes(v) => list(v, u8::to_string),
            ParamValue::Bools(v) => list(v, bool::to_string),
            ParamValue::Integers(v) => list(v, i64::to_string),
            ParamValue::Doubles(v) => list(v, |d| double_text(*d)),
            ParamValue::Strings(v) => list(v, |s| crate::param_file::quoted(s)),
        }
    }

    /// The value a text stands for, as on a command line (`-p name:=value`): `true`,
    /// `3`, `1.5`, `.inf`, `-.inf`, `.nan` (as YAML writes them), `[1, 2]`, and anything
    /// else, text (quotes around it are taken off).
    pub fn from_text(text: &str) -> ParamValue {
        let text = text.trim();
        if let Some(inner) = text.strip_prefix('[').and_then(|t| t.strip_suffix(']')) {
            let items: Vec<ParamValue> =
                split_list(inner).into_iter().map(|item| ParamValue::from_text(&item)).collect();
            let all = |f: fn(&ParamValue) -> bool| !items.is_empty() && items.iter().all(f);
            return if all(|v| matches!(v, ParamValue::Bool(_))) {
                ParamValue::Bools(items.iter().filter_map(bool::from_value).collect())
            } else if all(|v| matches!(v, ParamValue::Integer(_))) {
                ParamValue::Integers(items.iter().filter_map(i64::from_value).collect())
            } else if all(|v| matches!(v, ParamValue::Integer(_) | ParamValue::Double(_))) {
                ParamValue::Doubles(items.iter().filter_map(f64::from_value).collect())
            } else {
                ParamValue::Strings(items.iter().map(ParamValue::to_text).collect())
            };
        }
        match text {
            "true" | "True" => return ParamValue::Bool(true),
            "false" | "False" => return ParamValue::Bool(false),
            ".inf" | ".Inf" | ".INF" | "+.inf" | "+.Inf" | "+.INF" => return ParamValue::Double(f64::INFINITY),
            "-.inf" | "-.Inf" | "-.INF" => return ParamValue::Double(f64::NEG_INFINITY),
            ".nan" | ".NaN" | ".NAN" => return ParamValue::Double(f64::NAN),
            _ => {}
        }
        if let Ok(v) = text.parse::<i64>() {
            return ParamValue::Integer(v);
        }
        // Only what looks like a number: `inf` and `nan` are words like any other.
        if text.bytes().any(|b| b.is_ascii_digit()) {
            if let Ok(v) = text.parse::<f64>() {
                return ParamValue::Double(v);
            }
        }
        ParamValue::String(crate::param_file::unquoted(text).into_owned())
    }

    // This value as one of the type of `like`, if it can be taken as one: the same
    // type, or a whole number where a number is expected.
    fn coerced_to(self, like: &ParamValue) -> Option<ParamValue> {
        match (self, like) {
            (v, like) if v.type_code() == like.type_code() => Some(v),
            (ParamValue::Integer(v), ParamValue::Double(_)) => Some(ParamValue::Double(v as f64)),
            (ParamValue::Integers(v), ParamValue::Doubles(_)) => {
                Some(ParamValue::Doubles(v.into_iter().map(|i| i as f64).collect()))
            }
            // `[]` says nothing about its items: it is an empty list of whatever is expected.
            (ParamValue::Strings(v), ParamValue::Bytes(_)) if v.is_empty() => Some(ParamValue::Bytes(Vec::new())),
            (ParamValue::Strings(v), ParamValue::Bools(_)) if v.is_empty() => Some(ParamValue::Bools(Vec::new())),
            (ParamValue::Strings(v), ParamValue::Integers(_)) if v.is_empty() => Some(ParamValue::Integers(Vec::new())),
            (ParamValue::Strings(v), ParamValue::Doubles(_)) if v.is_empty() => Some(ParamValue::Doubles(Vec::new())),
            _ => None,
        }
    }
}

// A double as text that is read back as the same double (YAML's names for the ones that
// are not finite).
fn double_text(d: f64) -> String {
    if d.is_nan() {
        ".nan".to_string()
    } else if d.is_infinite() {
        if d > 0.0 { ".inf" } else { "-.inf" }.to_string()
    } else {
        format!("{d:?}")
    }
}

// The items of a list written as text, split at the commas that are not inside quotes.
fn split_list(inner: &str) -> Vec<String> {
    let (mut items, mut current) = (Vec::new(), String::new());
    let mut quotes = crate::param_file::Quotes::default();
    let mut chars = inner.chars().peekable();
    while let Some(c) = chars.next() {
        if quotes.outside(c, chars.peek().copied()) && c == ',' {
            items.push(std::mem::take(&mut current));
        } else {
            current.push(c);
        }
    }
    if !current.trim().is_empty() || !items.is_empty() {
        items.push(current);
    }
    items.into_iter().map(|item| item.trim().to_string()).collect()
}

/// The name of a type of parameter by its number, as `rcl_interfaces` numbers them.
pub fn type_name(code: u8) -> &'static str {
    match code {
        1 => "bool",
        2 => "integer",
        3 => "double",
        4 => "string",
        5 => "byte_array",
        6 => "bool_array",
        7 => "integer_array",
        8 => "double_array",
        9 => "string_array",
        _ => "not set",
    }
}

/// A type a parameter can have.
pub trait ParamType: Clone + Sized {
    /// The value, as a parameter value.
    fn into_value(self) -> ParamValue;
    /// The value of this type a parameter value holds, if it is of this type.
    fn from_value(value: &ParamValue) -> Option<Self>;
}

macro_rules! param_type {
    ($type:ty, $variant:ident, $value:ident => $get:expr) => {
        impl ParamType for $type {
            fn into_value(self) -> ParamValue {
                ParamValue::$variant(self)
            }

            fn from_value(value: &ParamValue) -> Option<Self> {
                match value {
                    ParamValue::$variant($value) => Some($get),
                    _ => None,
                }
            }
        }
    };
}

param_type!(bool, Bool, v => *v);
param_type!(i64, Integer, v => *v);
param_type!(String, String, v => v.clone());
param_type!(Vec<u8>, Bytes, v => v.clone());
param_type!(Vec<bool>, Bools, v => v.clone());
param_type!(Vec<i64>, Integers, v => v.clone());
param_type!(Vec<f64>, Doubles, v => v.clone());
param_type!(Vec<String>, Strings, v => v.clone());

// Any type: for code that learns the type of a parameter while it runs.
impl ParamType for ParamValue {
    fn into_value(self) -> ParamValue {
        self
    }

    fn from_value(value: &ParamValue) -> Option<Self> {
        Some(value.clone())
    }
}

impl ParamType for f64 {
    fn into_value(self) -> ParamValue {
        ParamValue::Double(self)
    }

    fn from_value(value: &ParamValue) -> Option<Self> {
        match value {
            ParamValue::Double(v) => Some(*v),
            // A whole number is a number.
            ParamValue::Integer(v) => Some(*v as f64),
            _ => None,
        }
    }
}

/// What a parameter admits, said when it is declared.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ParamOptions {
    description: String,
    read_only: bool,
    range: Option<(f64, f64)>,
    required: bool,
}

impl ParamOptions {
    /// Nothing special: any value of its type, changed at any time.
    pub fn new() -> Self {
        Self::default()
    }

    /// What the parameter is for, for whoever looks at it from outside.
    pub fn description(mut self, text: &str) -> Self {
        self.description = text.to_string();
        self
    }

    /// The parameter keeps the value it starts with: nobody changes it afterwards.
    pub fn read_only(mut self) -> Self {
        self.read_only = true;
        self
    }

    /// The smallest and the largest value a number admits, both included. (For a
    /// parameter that is a whole number, the limits are whole numbers too.)
    pub fn range(mut self, min: f64, max: f64) -> Self {
        self.range = Some((min, max));
        self
    }

    /// The parameter has no value of its own: one must be given from outside (`-p` or a
    /// parameter file), or the component is not made, as a parameter declared without a
    /// default in rclcpp. The default given only says its type. `crom check` says it
    /// before anything runs (D-102).
    pub fn required(mut self) -> Self {
        self.required = true;
        self
    }
}

#[derive(Debug)]
struct Entry {
    value: ParamValue,
    options: ParamOptions,
    // Counts its changes: a handle knows whether it has the value of now.
    version: u64,
}

impl Entry {
    // Why `value` cannot be the value of this parameter, if it cannot. The value comes
    // back as one of the type of the parameter.
    fn check(&self, name: &str, value: ParamValue) -> Result<ParamValue, String> {
        if self.options.read_only {
            return Err(format!("parameter '{name}' cannot be changed: it is read only"));
        }
        self.fits(name, value)
    }

    fn fits(&self, name: &str, value: ParamValue) -> Result<ParamValue, String> {
        fits(name, &self.value, self.options.range, value)
    }
}

// Whether `value` can be the value of parameter `name`, which is now `current` and admits
// `range`: the value, made of the type of the parameter, or why not.
fn fits(name: &str, current: &ParamValue, range: Option<(f64, f64)>, value: ParamValue) -> Result<ParamValue, String> {
    let given = value.type_name();
    let value = value
        .coerced_to(current)
        .ok_or_else(|| format!("parameter '{name}' is of type {}, not {given}", current.type_name()))?;
    let number = match &value {
        ParamValue::Integer(v) => Some(*v as f64),
        ParamValue::Double(v) => Some(*v),
        _ => None,
    };
    if let Some(number) = number {
        if number.is_nan() {
            return Err(format!("parameter '{name}' cannot be set to something that is not a number"));
        }
        if let Some((min, max)) = range {
            if number < min || number > max {
                return Err(format!("parameter '{name}' must be between {min} and {max}: {number} is not"));
            }
        }
    }
    Ok(value)
}

/// Why the value written as `text` (as on the command line or in a parameter file) would
/// be refused for parameter `name`, declared with `declared` (its type) and `range`; `None`
/// if it would be taken. What `crom check` asks before anything runs (D-102).
pub fn refusal(name: &str, declared: &ParamValue, range: Option<(f64, f64)>, text: &str) -> Option<String> {
    fits(name, declared, range, ParamValue::from_text(text)).err()
}

/// The parameters the parameter file `text` gives to the node `node_fqn`, as name and value
/// as written, in its order (as a component takes them).
pub fn file_parameters(text: &str, node_fqn: &str) -> Result<Vec<(String, String)>, String> {
    crate::param_file::parameters_for(text, node_fqn)
}

/// The nodes the parameter file `text` gives parameters to, as written (`/controller`,
/// `/**`).
pub fn file_nodes(text: &str) -> Result<Vec<String>, String> {
    crate::param_file::node_patterns(text)
}

/// Whether a node of a parameter file (`/**`, `/robot/*`) is the node `node_fqn`.
pub fn file_node_names(pattern: &str, node_fqn: &str) -> bool {
    crate::param_file::pattern_names(pattern, node_fqn)
}

// The parameter services of a node, and where its changes are told.
#[derive(Debug)]
struct Services {
    describe: BytesServer,
    get_types: BytesServer,
    get: BytesServer,
    list: BytesServer,
    set: BytesServer,
    set_atomically: BytesServer,
    events: Option<BytesOut>,
    // How a change is told to the black box (D-109).
    teller: crate::report::Teller,
    // Where who changed what is written (D-140).
    domain: crom_core::domain::Domain,
}

#[derive(Debug)]
struct State {
    node: String,
    entries: BTreeMap<String, Entry>,
    services: Option<Services>,
    // The interfaces are not installed: not tried again.
    no_services: bool,
    // Values given on the command line, by name.
    overrides: Vec<(String, String)>,
    buffer: Vec<u8>,
    // Why no parameter changes now, if none does (D-146).
    frozen: Option<String>,
}

/// A parameter as a program declares it.
pub(crate) struct Declared {
    pub(crate) name: String,
    pub(crate) value: ParamValue,
    pub(crate) range: Option<(f64, f64)>,
    pub(crate) read_only: bool,
    pub(crate) required: bool,
}

/// The parameters of one component, shared by the component, the handles of its
/// parameters and the cycles that serve them.
#[derive(Debug)]
pub(crate) struct ParamShared {
    state: Mutex<State>,
    // Counts every change: reading a parameter that did not change costs one load.
    changes: AtomicU64,
    served: AtomicBool,
    // Whether the component has a main cycle: it serves them, and nobody else has to.
    main_cycle: AtomicBool,
}

impl ParamShared {
    pub(crate) fn new(node: String, node_names: &[&str], arguments: &[RosArg]) -> Result<Self, Error> {
        let overrides = command_line_overrides(arguments, node_names, &node)?;
        Ok(ParamShared {
            state: Mutex::new(State {
                node,
                entries: BTreeMap::new(),
                services: None,
                no_services: false,
                overrides,
                buffer: Vec::new(),
                frozen: None,
            }),
            changes: AtomicU64::new(0),
            served: AtomicBool::new(false),
            main_cycle: AtomicBool::new(false),
        })
    }

    /// The component has a main cycle, which serves its parameters.
    pub(crate) fn served_by_main_cycle(&self) {
        self.main_cycle.store(true, Ordering::Relaxed);
    }

    /// Whether the main cycle of the component serves them: otherwise its leader does.
    pub(crate) fn has_main_cycle(&self) -> bool {
        self.main_cycle.load(Ordering::Relaxed)
    }

    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Every parameter, as `--crom-describe` says it.
    pub(crate) fn declared(&self) -> Vec<Declared> {
        let state = self.lock();
        let each = |(name, e): (&String, &Entry)| Declared {
            name: name.clone(),
            value: e.value.clone(),
            range: e.options.range,
            read_only: e.options.read_only,
            required: e.options.required,
        };
        state.entries.iter().map(each).collect()
    }

    /// Whether there is anything to serve: a cycle does not look otherwise.
    pub(crate) fn served(&self) -> bool {
        self.served.load(Ordering::Relaxed)
    }

    /// Answers what was asked about the parameters and applies the changes asked for.
    pub(crate) fn poll(&self) {
        self.poll_quiet(&mut |apply| apply());
    }

    /// Like [`ParamShared::poll`], with the changes applied inside `quiet`: what keeps
    /// every step of the component out meanwhile (D-87). The lock is let go inside it, and
    /// the count of changes moves inside it too: a step that starts after sees the new
    /// values from its start, and does not wait for the lock.
    pub(crate) fn poll_quiet(&self, quiet: &mut dyn FnMut(&mut dyn FnMut())) {
        if !self.served() {
            return;
        }
        let asked = {
            let mut state = self.lock();
            state.serve_queries();
            state.changes_asked()
        };
        if asked {
            quiet(&mut || {
                // Counted before each answer goes: whoever is told it is done reads it (D-173).
                self.lock().serve_changes(&self.changes);
            });
        }
    }
}

// `-p name:=value` (or `--param`) and `--params-file <file>` after `--ros-args`, as ROS 2
// programs take them, in the order they are given: what comes later wins. A name may be
// qualified with the node it is for: `node:name:=value`. A file that cannot be read, or
// that is not a parameter file, is an error: a component that was told where its
// parameters are does not start without them.
fn command_line_overrides(
    args: &[RosArg],
    node_names: &[&str],
    node_fqn: &str,
) -> Result<Vec<(String, String)>, Error> {
    let mut found = Vec::new();
    for arg in args.iter().filter(|a| a.is_for(node_names)) {
        match arg {
            RosArg::ParamsFile(path) => {
                let wrong = |reason: String| Error::Parameter { name: path.clone(), reason };
                let text = std::fs::read_to_string(path).map_err(|e| wrong(format!("cannot read the file: {e}")))?;
                found.extend(crate::param_file::parameters_for(&text, node_fqn).map_err(wrong)?);
            }
            RosArg::Param { name, value, .. } => found.push((name.clone(), value.clone())),
            RosArg::Remap { .. } => {}
        }
    }
    Ok(found)
}

/// What the command line says of the node itself, as ROS 2 programs take it: `-r __ns:=/x`
/// (its namespace) and `-r __node:=name` (its name), also as `<node>:__ns:=/x` for one node
/// of the process. What comes later wins. A namespace without its leading `/` gets one.
pub(crate) fn node_remaps(args: &[RosArg], node_name: &str) -> (Option<String>, Option<String>) {
    let (mut namespace, mut name) = (None, None);
    for arg in args.iter().filter(|a| a.is_for(&[node_name])) {
        let RosArg::Remap { from, to, .. } = arg else { continue };
        match from.as_str() {
            "__ns" => namespace = Some(if to.starts_with('/') { to.clone() } else { format!("/{to}") }),
            "__node" | "__name" => name = Some(to.clone()),
            _ => {}
        }
    }
    (namespace, name)
}

fn parameter_error(name: &str, reason: String) -> Error {
    Error::Parameter { name: name.to_string(), reason }
}

fn valid_name(name: &str) -> bool {
    !name.is_empty()
        && name.len() <= MAX_PARAM_NAME
        && !name.starts_with('.')
        && !name.ends_with('.')
        && name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '.')
}

impl<S: Source> Component<S> {
    /// Declares a parameter with the value it has unless one is given from outside (on
    /// the command line: `--ros-args -p name:=value`). The default fixes its type.
    ///
    /// ```ignore
    /// let mut max_speed = component.param("max_speed", 1.0)?;
    /// // In the step:
    /// let limit = *max_speed.get();
    /// ```
    pub fn param<T: ParamType>(&mut self, name: &str, default: T) -> Result<Param<T>, Error> {
        self.param_with(name, default, ParamOptions::new())
    }

    /// Declares a parameter that has no value of its own: one must be given from outside
    /// (`--ros-args -p name:=value` or a parameter file), or the component is not made. As
    /// `declare_parameter<T>(name)` without a default in rclcpp.
    pub fn param_required<T: ParamType + Default>(&mut self, name: &str) -> Result<Param<T>, Error> {
        self.param_with(name, T::default(), ParamOptions::new().required())
    }

    /// Like [`Component::param`], saying what the parameter admits.
    pub fn param_with<T: ParamType>(
        &mut self,
        name: &str,
        default: T,
        options: ParamOptions,
    ) -> Result<Param<T>, Error> {
        if !valid_name(name) {
            return Err(parameter_error(name, "not a name for a parameter (letters, digits, '_' and '.')".into()));
        }
        let shared = self.params().clone();
        let mut state = shared.lock();
        let default = default.into_value();
        // Declared before, the same way: another handle of the same parameter, with the
        // value it has now. What a part of a component that is made again (a plugin, the
        // code of a transition) gets when it declares what it declared the first time.
        if let Some(entry) = state.entries.get(name) {
            if entry.value.type_code() != default.type_code() {
                return Err(parameter_error(
                    name,
                    format!("declared before as {}, not {}", entry.value.type_name(), default.type_name()),
                ));
            }
            if entry.options.range != options.range || entry.options.read_only != options.read_only {
                return Err(parameter_error(name, "declared before with other limits".into()));
            }
            let (value, version) = (entry.value.clone(), entry.version);
            drop(state);
            let value =
                T::from_value(&value).ok_or_else(|| parameter_error(name, "its value is of another type".into()))?;
            return Ok(Param { shared, name: name.to_string(), value, version, seen: 0 });
        }
        if let (Some((min, max)), ParamValue::Integer(_) | ParamValue::Double(_)) = (options.range, &default) {
            if min.is_nan() || max.is_nan() || min > max {
                return Err(parameter_error(name, format!("its range is empty: {min} to {max}")));
            }
        }
        // The limits hold for the first value too, wherever it comes from.
        let mut entry = Entry { value: default.clone(), options: ParamOptions::default(), version: 1 };
        entry.options.range = options.range;
        let given = state.overrides.iter().rev().find(|(n, _)| n == name).map(|(_, text)| text.clone());
        // Describing itself, a program goes on with what it can, so that everything it
        // declares is said: crom check judges what is given (D-102).
        let describing = crate::describe::requested();
        let first = match given {
            Some(text) => match entry.fits(name, ParamValue::from_text(&text)) {
                Ok(value) => value,
                Err(_) if describing => entry.fits(name, default).map_err(|reason| parameter_error(name, reason))?,
                Err(reason) => {
                    return Err(parameter_error(name, format!("the value given for it is refused: {reason}")))
                }
            },
            None if options.required && !describing => {
                return Err(parameter_error(
                    name,
                    format!(
                        "it has no value of its own and none was given: --ros-args -p {name}:=<value>, or in a \
                         parameter file"
                    ),
                ))
            }
            None => entry.fits(name, default).map_err(|reason| parameter_error(name, reason))?,
        };
        entry.value = first.clone();
        entry.options = options;
        state.entries.insert(name.to_string(), entry);
        crate::describe::declared();
        // The services come with the first parameter: a component without parameters
        // offers none.
        if state.services.is_none() && !state.no_services && !self.hidden() {
            state.services = Services::create(self, &state.node);
            state.no_services = state.services.is_none();
            shared.served.store(state.services.is_some(), Ordering::Relaxed);
        }
        state.tell(&[(name, &first)], &[]);
        drop(state);
        let value =
            T::from_value(&first).ok_or_else(|| parameter_error(name, "its value is of another type".into()))?;
        Ok(Param { shared, name: name.to_string(), value, version: 1, seen: 0 })
    }

    /// Whether a value for this parameter was given from outside when the program started
    /// (`-p name:=value` or a parameter file), declared or not: what tells a value that was
    /// chosen from a default.
    pub fn param_given(&self, name: &str) -> bool {
        self.params().lock().overrides.iter().any(|(given, _)| given == name)
    }

    /// The names of the parameters declared so far, in order (D-146).
    pub fn param_names(&self) -> Vec<String> {
        self.params().lock().entries.keys().cloned().collect()
    }

    /// A handle of a parameter declared before, whatever its type: what reads the whole
    /// configuration of a component, with [`Component::param_names`] (D-146).
    pub fn param_declared(&self, name: &str) -> Result<Param<ParamValue>, Error> {
        let shared = self.params().clone();
        let state = shared.lock();
        let entry = state.entries.get(name).ok_or_else(|| parameter_error(name, "not declared".into()))?;
        let (value, version) = (entry.value.clone(), entry.version);
        drop(state);
        Ok(Param { shared, name: name.to_string(), value, version, seen: 0 })
    }

    /// From now on no parameter of this component changes, from outside or from inside:
    /// every change is refused with `reason`. What a system whose configuration was
    /// checked and signed does before it moves (D-146). Parameters can still be declared.
    pub fn freeze_parameters(&self, reason: &str) {
        self.params().lock().frozen = Some(reason.to_string());
    }

    /// The parameters of this component change again.
    pub fn unfreeze_parameters(&self) {
        self.params().lock().frozen = None;
    }

    /// Whether the parameters of this component are frozen.
    pub fn parameters_frozen(&self) -> bool {
        self.params().lock().frozen.is_some()
    }

    /// Answers what was asked about the parameters of this component from outside, and
    /// applies the changes asked for. The cycles of the component do it between steps
    /// ([`Component::run`]); a component that runs a loop of its own calls it there.
    pub fn serve_parameters(&self) {
        self.params().poll();
    }
}

/// A parameter of a component.
#[derive(Debug)]
pub struct Param<T> {
    shared: Arc<ParamShared>,
    name: String,
    value: T,
    version: u64,
    // The count of changes of the component when this handle last looked.
    seen: u64,
}

impl<T: ParamType> Param<T> {
    /// The name of the parameter.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The value of the parameter. One atomic load when nothing changed.
    pub fn get(&mut self) -> &T {
        self.refresh();
        &self.value
    }

    /// Whether the parameter was changed since the last [`Param::get`].
    pub fn updated(&self) -> bool {
        if self.shared.changes.load(Ordering::SeqCst) == self.seen {
            return false;
        }
        self.shared.lock().entries.get(&self.name).is_some_and(|entry| entry.version != self.version)
    }

    /// Changes the parameter from inside the component. The value is checked like one
    /// that comes from outside: one that breaks what was declared is refused.
    pub fn set(&mut self, value: T) -> Result<(), Error> {
        let mut state = self.shared.lock();
        let name = self.name.clone();
        if let Some(reason) = state.frozen_refusal(&name) {
            return Err(parameter_error(&name, reason));
        }
        let entry = state.entries.get_mut(&name).ok_or_else(|| parameter_error(&name, "not declared".into()))?;
        let value = entry.check(&name, value.into_value()).map_err(|reason| parameter_error(&name, reason))?;
        entry.value = value.clone();
        entry.version += 1;
        state.tell(&[], &[(&name, &value)]);
        drop(state);
        self.shared.changes.fetch_add(1, Ordering::SeqCst);
        self.refresh();
        Ok(())
    }

    fn refresh(&mut self) {
        let changes = self.shared.changes.load(Ordering::SeqCst);
        if changes == self.seen {
            return;
        }
        self.seen = changes;
        let state = self.shared.lock();
        if let Some(entry) = state.entries.get(&self.name) {
            if entry.version != self.version {
                if let Some(value) = T::from_value(&entry.value) {
                    self.value = value;
                }
                self.version = entry.version;
            }
        }
    }
}

impl Services {
    // `None` where the interfaces of `rcl_interfaces` are not installed: the parameters
    // work all the same, seen and changed from inside the component only.
    fn create<S: Source>(component: &Component<S>, node: &str) -> Option<Self> {
        let options = Options::default();
        let serve = |name: &str, service: &str| {
            let service = format!("rcl_interfaces/srv/{service}");
            component.serve_bytes_shared(&format!("{node}/{name}"), &service, options).ok()
        };
        Some(Services {
            describe: serve("describe_parameters", "DescribeParameters")?,
            get_types: serve("get_parameter_types", "GetParameterTypes")?,
            get: serve("get_parameters", "GetParameters")?,
            list: serve("list_parameters", "ListParameters")?,
            set: serve("set_parameters", "SetParameters")?,
            set_atomically: serve("set_parameters_atomically", "SetParametersAtomically")?,
            // Telling the changes is a courtesy: the services work without it.
            events: component
                .connect_out_bytes_as(
                    "/parameter_events",
                    "rcl_interfaces/msg/ParameterEvent",
                    options,
                    crate::shape::Class::Events,
                )
                .ok(),
            teller: crate::report::Teller::of(component.domain()),
            domain: component.domain().clone(),
        })
    }
}

// Answers every request of `server` with what `answer` writes for it. A request that
// cannot be read gets no answer: it is the business of whoever sent it.
fn answer_each(
    server: &mut BytesServer,
    buffer: &mut Vec<u8>,
    mut answer: impl FnMut(&mut Reader<'_>, &mut Vec<u8>) -> Result<(), MessageError>,
) {
    answer_each_by(server, buffer, |r, out, _| answer(r, out));
}

// [`answer_each`], telling `answer` the process that asked (the client of a service carries
// its pid): who changed what (D-140).
fn answer_each_by(
    server: &mut BytesServer,
    buffer: &mut Vec<u8>,
    mut answer: impl FnMut(&mut Reader<'_>, &mut Vec<u8>, u32) -> Result<(), MessageError>,
) {
    while let Ok(Some((request, ticket))) = server.take() {
        buffer.clear();
        let pid = (ticket.parts().0 >> 32) as u32;
        let done = Reader::new(request).and_then(|mut reader| answer(&mut reader, buffer, pid));
        if done.is_ok() {
            let _ = server.reply(ticket, buffer);
        }
    }
}

fn read_names(r: &mut Reader<'_>) -> Result<Vec<String>, MessageError> {
    let count = r.count(4)?;
    (0..count).map(|_| r.string()).collect()
}

fn frozen_text(name: &str, reason: &str) -> String {
    format!("parameter '{name}' cannot be changed: {reason}")
}

impl State {
    // Why parameter `name` cannot change now, if the parameters are frozen.
    fn frozen_refusal(&self, name: &str) -> Option<String> {
        self.frozen.as_ref().map(|reason| frozen_text(name, reason))
    }

    // Whether a change was asked for: only then do the cycles of the component have to
    // stand still while it is applied.
    fn changes_asked(&mut self) -> bool {
        self.services.as_mut().is_some_and(|s| s.set.waiting() || s.set_atomically.waiting())
    }

    // Answers what was asked about the parameters, changing nothing.
    fn serve_queries(&mut self) {
        let Some(mut services) = self.services.take() else { return };
        let mut buffer = std::mem::take(&mut self.buffer);
        let entries = &self.entries;
        answer_each(&mut services.get, &mut buffer, |r, out| {
            let names = read_names(r)?;
            let mut w = Writer::new(out);
            w.len(names.len())?;
            names.iter().try_for_each(|name| wire::put_value(&mut w, entries.get(name).map(|e| &e.value)))
        });
        answer_each(&mut services.get_types, &mut buffer, |r, out| {
            let names = read_names(r)?;
            let mut w = Writer::new(out);
            w.len(names.len())?;
            for name in &names {
                w.u8(entries.get(name).map_or(0, |e| e.value.type_code()));
            }
            Ok(())
        });
        answer_each(&mut services.describe, &mut buffer, |r, out| {
            let names = read_names(r)?;
            let mut w = Writer::new(out);
            w.len(names.len())?;
            names.iter().try_for_each(|name| wire::put_descriptor(&mut w, name, entries.get(name)))
        });
        answer_each(&mut services.list, &mut buffer, |r, out| {
            let prefixes = read_names(r)?;
            let depth = r.u64()?;
            let (names, found) = list(entries.keys().map(String::as_str), &prefixes, depth);
            let mut w = Writer::new(out);
            w.len(names.len())?;
            names.iter().try_for_each(|name| w.string(name))?;
            w.len(found.len())?;
            found.iter().try_for_each(|prefix| w.string(prefix))
        });

        self.buffer = buffer;
        self.services = Some(services);
    }

    // Applies the changes asked for. Returns how many parameters changed.
    fn serve_changes(&mut self, changes: &AtomicU64) -> u64 {
        let Some(mut services) = self.services.take() else { return 0 };
        let mut buffer = std::mem::take(&mut self.buffer);
        // The changes: each on its own, or all of them or none.
        let mut changed: Vec<(String, ParamValue)> = Vec::new();
        // Who asked what, and how it went: for the audit, once the answers are given.
        let mut audited: Vec<(u32, String, String)> = Vec::new();
        let frozen = self.frozen.clone();
        let frozen = |name: &str| frozen.as_ref().map(|reason| frozen_text(name, reason));
        let entries = &mut self.entries;
        let text = |name: &str, value: &Option<ParamValue>| {
            format!("{name}:={}", value.as_ref().map_or_else(|| "(unset)".to_string(), ParamValue::to_text))
        };
        // A change is counted before its answer is given, while the state is still held: a
        // handle read by whoever was answered sees the new value (D-173, found under load).
        let count = |changed: &Vec<(String, ParamValue)>, before: usize| {
            if changed.len() > before {
                changes.fetch_add((changed.len() - before) as u64, Ordering::SeqCst);
            }
        };
        answer_each_by(&mut services.set, &mut buffer, |r, out, pid| {
            let asked = wire::read_parameters(r)?;
            let before = changed.len();
            let mut w = Writer::new(out);
            w.len(asked.len())?;
            for (name, value) in asked {
                let detail = text(&name, &value);
                let result = frozen(&name).map_or_else(|| apply(entries, &name, value, &mut changed), Err);
                audited.push((pid, detail, crate::audit::result_of(&result)));
                wire::put_result(&mut w, &result)?;
            }
            count(&changed, before);
            Ok(())
        });
        answer_each_by(&mut services.set_atomically, &mut buffer, |r, out, pid| {
            let asked = wire::read_parameters(r)?;
            let details: Vec<String> = asked.iter().map(|(n, v)| text(n, v)).collect();
            // Checked first, all of them; applied only if none is refused.
            let refused = asked.iter().find_map(|(name, value)| match (entries.get(name), value) {
                (Some(_), Some(_)) if frozen(name).is_some() => frozen(name),
                (Some(entry), Some(value)) => entry.check(name, value.clone()).err(),
                (None, _) => Some(format!("parameter '{name}' was not declared")),
                (_, None) => Some(format!("parameter '{name}' cannot be undeclared")),
            });
            let before = changed.len();
            if refused.is_none() {
                for (name, value) in asked {
                    let _ = apply(entries, &name, value, &mut changed);
                }
            }
            count(&changed, before);
            let result: Result<(), String> = refused.map_or(Ok(()), Err);
            audited.push((pid, details.join(" "), crate::audit::result_of(&result)));
            wire::put_result(&mut Writer::new(out), &result)
        });
        for (pid, detail, result) in &audited {
            crate::audit::note_for(
                &services.domain,
                "parameter",
                &self.node,
                detail,
                result,
                &crate::audit::process(*pid),
                None,
            );
        }
        for (name, value) in &changed {
            let text = crate::report::line(format_args!("{name} = {}", value.to_text()));
            services.teller.keep(crate::blackbox::Kind::Parameter, crate::log::Level::Info, &self.node, text.as_str());
        }
        self.buffer = buffer;
        self.services = Some(services);
        if !changed.is_empty() {
            let told: Vec<(&str, &ParamValue)> = changed.iter().map(|(n, v)| (n.as_str(), v)).collect();
            self.tell(&[], &told);
        }
        changed.len() as u64
    }

    // Tells on `/parameter_events` the parameters that are new and the ones that changed.
    fn tell(&mut self, new: &[(&str, &ParamValue)], changed: &[(&str, &ParamValue)]) {
        let Some(events) = self.services.as_mut().and_then(|s| s.events.as_mut()) else { return };
        self.buffer.clear();
        let mut w = Writer::new(&mut self.buffer);
        let now = now_ns();
        let (sec, nanosec) = crate::time::ns_to_msg(now);
        w.i32(sec);
        w.u32(nanosec);
        let written = w.string(&self.node).and_then(|()| {
            for list in [new, changed, &[]] {
                w.len(list.len())?;
                for (name, value) in list {
                    w.string(name)?;
                    wire::put_value(&mut w, Some(value))?;
                }
            }
            Ok(())
        });
        if written.is_ok() {
            let _ = events.set(&self.buffer);
        }
    }
}

// Changes one parameter if what was declared admits it.
fn apply(
    entries: &mut BTreeMap<String, Entry>,
    name: &str,
    value: Option<ParamValue>,
    changed: &mut Vec<(String, ParamValue)>,
) -> Result<(), String> {
    let entry = entries.get_mut(name).ok_or_else(|| format!("parameter '{name}' was not declared"))?;
    let value = value.ok_or_else(|| format!("parameter '{name}' cannot be undeclared"))?;
    let value = entry.check(name, value)?;
    if entry.value != value {
        entry.value = value.clone();
        entry.version += 1;
        changed.push((name.to_string(), value));
    }
    Ok(())
}

// The names that `list_parameters` gives for `prefixes` and `depth` (0: all the way
// down), and the prefixes of those names, as a ROS 2 node answers.
fn list<'a>(names: impl Iterator<Item = &'a str>, prefixes: &[String], depth: u64) -> (Vec<&'a str>, Vec<&'a str>) {
    let levels = |text: &str| text.matches('.').count() as u64;
    let (mut listed, mut found) = (Vec::new(), Vec::new());
    for name in names {
        let all = prefixes.is_empty() && (depth == 0 || levels(name) < depth);
        let under = prefixes.iter().any(|prefix| {
            name == prefix
                || name
                    .strip_prefix(prefix.as_str())
                    .and_then(|rest| rest.strip_prefix('.'))
                    .is_some_and(|rest| depth == 0 || levels(rest) < depth)
        });
        if all || under {
            listed.push(name);
            if let Some((prefix, _)) = name.rsplit_once('.') {
                if !found.contains(&prefix) {
                    found.push(prefix);
                }
            }
        }
    }
    (listed, found)
}

/// The messages of the parameter services of ROS 2 (`rcl_interfaces`), as bytes: what a
/// component answers, and what a tool asks.
pub mod wire {
    use super::{Entry, MessageError, ParamValue, Reader, Sink, Writer};

    /// Writes a `ParameterValue`; `None` is a parameter that is not set.
    pub fn put_value<S: Sink>(w: &mut Writer<'_, S>, value: Option<&ParamValue>) -> Result<(), MessageError> {
        use ParamValue as V;
        w.u8(value.map_or(0, ParamValue::type_code));
        w.bool(matches!(value, Some(V::Bool(true))));
        w.i64(if let Some(V::Integer(v)) = value { *v } else { 0 });
        w.f64(if let Some(V::Double(v)) = value { *v } else { 0.0 });
        w.string(if let Some(V::String(v)) = value { v } else { "" })?;
        w.bytes(if let Some(V::Bytes(v)) = value { v } else { &[] })?;
        let bools: &[bool] = if let Some(V::Bools(v)) = value { v } else { &[] };
        w.len(bools.len())?;
        bools.iter().for_each(|b| w.bool(*b));
        let integers: &[i64] = if let Some(V::Integers(v)) = value { v } else { &[] };
        w.len(integers.len())?;
        integers.iter().for_each(|i| w.i64(*i));
        let doubles: &[f64] = if let Some(V::Doubles(v)) = value { v } else { &[] };
        w.len(doubles.len())?;
        doubles.iter().for_each(|d| w.f64(*d));
        let strings: &[String] = if let Some(V::Strings(v)) = value { v } else { &[] };
        w.len(strings.len())?;
        strings.iter().try_for_each(|s| w.string(s))
    }

    /// Reads a `ParameterValue`; `None` for one that is not set.
    pub fn read_value(r: &mut Reader<'_>) -> Result<Option<ParamValue>, MessageError> {
        let code = r.u8()?;
        let (bool_value, integer, double, string) = (r.bool()?, r.i64()?, r.f64()?, r.string()?);
        let bytes = r.bytes()?.to_vec();
        let bools = (0..r.count(1)?).map(|_| r.bool()).collect::<Result<Vec<_>, _>>()?;
        let integers = (0..r.count(8)?).map(|_| r.i64()).collect::<Result<Vec<_>, _>>()?;
        let doubles = (0..r.count(8)?).map(|_| r.f64()).collect::<Result<Vec<_>, _>>()?;
        let strings = (0..r.count(4)?).map(|_| r.string()).collect::<Result<Vec<_>, _>>()?;
        Ok(match code {
            1 => Some(ParamValue::Bool(bool_value)),
            2 => Some(ParamValue::Integer(integer)),
            3 => Some(ParamValue::Double(double)),
            4 => Some(ParamValue::String(string)),
            5 => Some(ParamValue::Bytes(bytes)),
            6 => Some(ParamValue::Bools(bools)),
            7 => Some(ParamValue::Integers(integers)),
            8 => Some(ParamValue::Doubles(doubles)),
            9 => Some(ParamValue::Strings(strings)),
            _ => None,
        })
    }

    /// Reads a sequence of `Parameter`: names and values.
    pub fn read_parameters(r: &mut Reader<'_>) -> Result<Vec<(String, Option<ParamValue>)>, MessageError> {
        (0..r.count(8)?).map(|_| Ok((r.string()?, read_value(r)?))).collect()
    }

    /// Writes a sequence of `Parameter`.
    pub fn put_parameters<S: Sink>(
        w: &mut Writer<'_, S>,
        parameters: &[(&str, &ParamValue)],
    ) -> Result<(), MessageError> {
        w.len(parameters.len())?;
        parameters.iter().try_for_each(|(name, value)| {
            w.string(name)?;
            put_value(w, Some(value))
        })
    }

    /// Writes a `SetParametersResult`: done, or why not.
    pub fn put_result<S: Sink>(w: &mut Writer<'_, S>, result: &Result<(), String>) -> Result<(), MessageError> {
        w.bool(result.is_ok());
        w.string(result.as_ref().err().map_or("", String::as_str))
    }

    /// Reads a `SetParametersResult`.
    pub fn read_result(r: &mut Reader<'_>) -> Result<Result<(), String>, MessageError> {
        let (done, reason) = (r.bool()?, r.string()?);
        Ok(if done { Ok(()) } else { Err(reason) })
    }

    // A `ParameterDescriptor`; an entry that is not there is a parameter that is not set.
    pub(super) fn put_descriptor<S: Sink>(
        w: &mut Writer<'_, S>,
        name: &str,
        entry: Option<&Entry>,
    ) -> Result<(), MessageError> {
        w.string(name)?;
        w.u8(entry.map_or(0, |e| e.value.type_code()));
        w.string(entry.map_or("", |e| e.options.description.as_str()))?;
        // No constraints said in words; read only; the type never changes.
        w.string("")?;
        w.bool(entry.is_some_and(|e| e.options.read_only));
        w.bool(false);
        let range = entry.and_then(|e| e.options.range.map(|range| (range, &e.value)));
        match range {
            Some(((min, max), ParamValue::Double(_))) => {
                w.len(1)?;
                w.f64(min);
                w.f64(max);
                w.f64(0.0);
                w.len(0)
            }
            Some(((min, max), ParamValue::Integer(_))) => {
                w.len(0)?;
                w.len(1)?;
                w.i64(min as i64);
                w.i64(max as i64);
                w.u64(0);
                Ok(())
            }
            _ => {
                w.len(0)?;
                w.len(0)
            }
        }
    }

    /// What `describe_parameters` says of one parameter.
    #[derive(Debug, Clone, PartialEq)]
    pub struct Described {
        /// Its name.
        pub name: String,
        /// The number of its type; 0 for a parameter that is not set.
        pub type_code: u8,
        /// What it is for.
        pub description: String,
        /// Whether it keeps the value it started with.
        pub read_only: bool,
        /// The smallest and the largest value it admits, if it has limits.
        pub range: Option<(f64, f64)>,
    }

    /// Reads a `ParameterDescriptor`.
    pub fn read_descriptor(r: &mut Reader<'_>) -> Result<Described, MessageError> {
        let (name, type_code, description, _constraints) = (r.string()?, r.u8()?, r.string()?, r.string()?);
        let (read_only, _dynamic) = (r.bool()?, r.bool()?);
        let mut range = None;
        for _ in 0..r.count(24)? {
            range = Some((r.f64()?, r.f64()?));
            r.f64()?;
        }
        for _ in 0..r.count(24)? {
            range = Some((r.i64()? as f64, r.i64()? as f64));
            r.u64()?;
        }
        Ok(Described { name, type_code, description, read_only, range })
    }
}

#[cfg(test)]
mod tests {
    use crom_core::yaml::{parameters_for, quoted};

    // What the YAML of a file holds, read as the value of a parameter (the parser, in crom-core).
    #[test]
    fn quoted_texts_in_a_file_are_the_values_of_their_parameters() {
        use crate::ParamValue;
        for text in ["plain", "a # b", "x: y", "[1, 2]", "it's", "\"", "\\", "trailing space "] {
            let written = quoted(text);
            let file =
                format!("node:\n  ros__parameters:\n    p: {written}  # a comment\n    l: [{written}, {written}]\n");
            let found = parameters_for(&file, "/node").unwrap();
            let value = |name: &str| found.iter().find(|(n, _)| n == name).unwrap().1.clone();
            assert_eq!(ParamValue::from_text(&value("p")), ParamValue::String(text.to_string()), "{file}");
            assert_eq!(
                ParamValue::from_text(&value("l")),
                ParamValue::Strings(vec![text.to_string(), text.to_string()]),
                "{file}"
            );
        }
        let file = "node:\n  ros__parameters:\n    f: [\"g, h\", 'i''j', \"k\\\"]l\"]\n";
        let found = parameters_for(file, "/node").unwrap();
        assert_eq!(
            ParamValue::from_text(&found[0].1),
            ParamValue::Strings(vec!["g, h".into(), "i'j".into(), "k\"]l".into()])
        );
    }

    #[test]
    fn the_command_line_moves_a_node_as_ros_2_does() {
        let a = |text: &str| crom_core::ros_args::parse(&text.split_whitespace().collect::<Vec<_>>()).unwrap();
        assert_eq!(node_remaps(&a("prog"), "me"), (None, None));
        // Only after --ros-args, and only what is for this node.
        assert_eq!(node_remaps(&a("prog -r __ns:=/x"), "me"), (None, None));
        assert_eq!(node_remaps(&a("prog --ros-args -r __ns:=/robot1"), "me"), (Some("/robot1".into()), None));
        assert_eq!(node_remaps(&a("prog --ros-args --remap __ns:=robot1"), "me"), (Some("/robot1".into()), None));
        assert_eq!(
            node_remaps(&a("prog --ros-args -r __node:=you -r me:__ns:=/a -r other:__ns:=/b"), "me"),
            (Some("/a".into()), Some("you".into()))
        );
        assert_eq!(node_remaps(&a("prog --ros-args -r other:__ns:=/b -r x:=y -p __ns:=/c"), "me"), (None, None));
        // The last one wins; after -- nothing counts.
        assert_eq!(
            node_remaps(&a("prog --ros-args -r __ns:=/a -r __ns:=/b -- -r __ns:=/c"), "me"),
            (Some("/b".into()), None)
        );
    }

    use super::*;

    #[test]
    fn values_are_read_from_text_as_a_person_writes_them() {
        use ParamValue as V;
        let cases = [
            ("true", V::Bool(true)),
            ("False", V::Bool(false)),
            ("3", V::Integer(3)),
            ("-12", V::Integer(-12)),
            ("1.5", V::Double(1.5)),
            ("1e3", V::Double(1000.0)),
            (" 2.0 ", V::Double(2.0)),
            ("hello", V::String("hello".into())),
            ("'3'", V::String("3".into())),
            ("\"a b\"", V::String("a b".into())),
            ("", V::String(String::new())),
            ("inf", V::String("inf".into())),
            ("nan", V::String("nan".into())),
            (".inf", V::Double(f64::INFINITY)),
            ("+.Inf", V::Double(f64::INFINITY)),
            ("-.INF", V::Double(f64::NEG_INFINITY)),
            ("'.inf'", V::String(".inf".into())),
            ("[1.5, -.inf]", V::Doubles(vec![1.5, f64::NEG_INFINITY])),
            ("[1, 2, 3]", V::Integers(vec![1, 2, 3])),
            ("[1, 2.5]", V::Doubles(vec![1.0, 2.5])),
            ("[true,false]", V::Bools(vec![true, false])),
            ("[a, 'b, c', 3]", V::Strings(vec!["a".into(), "b, c".into(), "3".into()])),
            ("[]", V::Strings(vec![])),
        ];
        for (text, value) in cases {
            assert_eq!(ParamValue::from_text(text), value, "{text:?}");
        }
        assert_eq!(V::Double(2.0).to_text(), "2.0");
        for text in [".nan", ".NaN", ".NAN"] {
            assert!(matches!(ParamValue::from_text(text), V::Double(d) if d.is_nan()), "{text:?}");
        }
        // What is written is read back the same
        for d in [f64::INFINITY, f64::NEG_INFINITY, -0.5, 1e300] {
            assert_eq!(ParamValue::from_text(&V::Double(d).to_text()), V::Double(d), "{d}");
        }
        assert!(matches!(ParamValue::from_text(&V::Double(f64::NAN).to_text()), V::Double(d) if d.is_nan()));
        assert_eq!(V::Doubles(vec![f64::INFINITY, 1.0]).to_text(), "[.inf, 1.0]");
        assert_eq!(V::Integers(vec![1, 2]).to_text(), "[1, 2]");
        assert_eq!(V::Strings(vec!["a".into()]).to_text(), "[\"a\"]");
        assert_eq!(V::Bytes(vec![1, 255]).to_text(), "[1, 255]");
        for (code, value) in [V::Bool(true), V::Integer(1), V::Double(1.0), V::String("s".into())].iter().enumerate() {
            assert_eq!(value.type_code() as usize, code + 1);
        }
        assert_eq!((V::Bytes(vec![]).type_name(), V::Strings(vec![]).type_name()), ("byte_array", "string_array"));
        assert_eq!(type_name(0), "not set");
    }

    #[test]
    fn values_given_on_the_command_line() {
        let args = |text: &str| crom_core::ros_args::parse(&text.split(' ').collect::<Vec<_>>()).unwrap();
        let found = command_line_overrides(
            &args("prog -p before:=1 --ros-args -p a:=1 --param b:=two -p me:c:=3 -p other:d:=4 -r x:=y -p given:e:=5 -- -p after:=5"),
            &["me", "given"],
            "/me",
        )
        .unwrap();
        let expected = [("a", "1"), ("b", "two"), ("c", "3"), ("e", "5")];
        assert_eq!(found, expected.map(|(n, v)| (n.to_string(), v.to_string())));
        assert!(command_line_overrides(&args("prog"), &["me"], "/me").unwrap().is_empty());
    }

    #[test]
    fn values_given_in_files() {
        let dir = std::env::temp_dir().join(format!("crom-param-files-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = |name: &str| dir.join(name).to_str().unwrap().to_string();
        std::fs::write(path("a.yaml"), "me:\n  ros__parameters:\n    speed: 1.0\n    gains:\n      p: 2\nother:\n  ros__parameters:\n    speed: 9.0\n").unwrap();
        std::fs::write(path("b.yaml"), "/**:\n  ros__parameters:\n    speed: 3.0\n    frames: [map, odom]\n").unwrap();
        std::fs::write(path("bad.yaml"), "me:\n  ros__parameters:\n    speed 1.0\n").unwrap();
        let args = |words: &[&str]| crom_core::ros_args::parse(words).unwrap();
        let pairs =
            |found: Vec<(String, String)>| found.into_iter().map(|(n, v)| format!("{n}={v}")).collect::<Vec<_>>();
        // In the order they are given: a file, a value, another file.
        let (a, b) = (path("a.yaml"), path("b.yaml"));
        let found = command_line_overrides(
            &args(&["prog", "--ros-args", "--params-file", &a, "-p", "speed:=2.0", "--params-file", &b]),
            &["me"],
            "/me",
        )
        .unwrap();
        assert_eq!(pairs(found), ["speed=1.0", "gains.p=2", "speed=2.0", "speed=3.0", "frames=[map, odom]"]);
        // Only after --ros-args, and each node takes what is for it.
        assert!(command_line_overrides(&args(&["prog", "--params-file", &a]), &["me"], "/me").unwrap().is_empty());
        let found = command_line_overrides(&args(&["prog", "--ros-args", "--params-file", &a]), &["other"], "/other");
        assert_eq!(pairs(found.unwrap()), ["speed=9.0"]);
        let found = command_line_overrides(&args(&["prog", "--ros-args", "--params-file", &a]), &["me"], "/ns/me");
        assert!(found.unwrap().is_empty(), "a name without a namespace is of the root namespace");
        // A file not named is not read as none.
        assert!(crom_core::ros_args::parse(&["prog", "--ros-args", "--params-file"]).is_err());
        // A file that is not there, or is not a parameter file, says which and why.
        let missing = path("missing.yaml");
        let error = command_line_overrides(&args(&["prog", "--ros-args", "--params-file", &missing]), &["me"], "/me");
        let text = error.unwrap_err().to_string();
        assert!(text.contains("missing.yaml") && text.contains("cannot read the file"), "{text}");
        let bad = path("bad.yaml");
        let error = command_line_overrides(&args(&["prog", "--ros-args", "--params-file", &bad]), &["me"], "/me");
        let text = error.unwrap_err().to_string();
        assert!(text.contains("bad.yaml") && text.contains("line 3: expected 'name: value'"), "{text}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn names_of_parameters() {
        for good in ["a", "max_speed", "controller.gains.p", "A1"] {
            assert!(valid_name(good), "{good}");
        }
        let long = "x".repeat(MAX_PARAM_NAME + 1);
        for bad in ["", ".a", "a.", "a b", "a/b", "ñ", long.as_str()] {
            assert!(!valid_name(bad), "{bad}");
        }
    }

    #[test]
    fn listing_follows_prefixes_and_depth_as_ros_2_does() {
        let names = ["a", "b.c", "b.d.e", "bb.x", "z"];
        let ask = |prefixes: &[&str], depth: u64| {
            let prefixes: Vec<String> = prefixes.iter().map(|p| p.to_string()).collect();
            list(names.into_iter(), &prefixes, depth)
        };
        assert_eq!(ask(&[], 0), (names.to_vec(), vec!["b", "b.d", "bb"]));
        assert_eq!(ask(&[], 1), (vec!["a", "z"], vec![]));
        assert_eq!(ask(&[], 2), (vec!["a", "b.c", "bb.x", "z"], vec!["b", "bb"]));
        assert_eq!(ask(&["b"], 0), (vec!["b.c", "b.d.e"], vec!["b", "b.d"]));
        assert_eq!(ask(&["b"], 1), (vec!["b.c"], vec!["b"]));
        assert_eq!(ask(&["a", "bb"], 0), (vec!["a", "bb.x"], vec!["bb"]));
        assert_eq!(ask(&["nothing"], 0), (vec![], vec![]));
    }

    #[test]
    fn what_was_declared_is_what_is_admitted() {
        let entry = |value: ParamValue, options: ParamOptions| Entry { value, options, version: 1 };
        let speed = entry(ParamValue::Double(1.0), ParamOptions::new().range(0.0, 2.0));
        assert_eq!(speed.check("speed", ParamValue::Double(2.0)), Ok(ParamValue::Double(2.0)));
        // A whole number is a number.
        assert_eq!(speed.check("speed", ParamValue::Integer(1)), Ok(ParamValue::Double(1.0)));
        assert!(speed.check("speed", ParamValue::Double(2.5)).unwrap_err().contains("between 0 and 2"));
        assert!(speed.check("speed", ParamValue::Double(f64::NAN)).unwrap_err().contains("not a number"));
        assert!(speed
            .check("speed", ParamValue::String("fast".into()))
            .unwrap_err()
            .contains("of type double, not string"));
        let count = entry(ParamValue::Integer(3), ParamOptions::new().range(1.0, 5.0));
        assert!(count.check("count", ParamValue::Double(2.0)).is_err(), "a number is not a whole number");
        assert!(count.check("count", ParamValue::Integer(6)).is_err());
        assert_eq!(count.check("count", ParamValue::Integer(5)), Ok(ParamValue::Integer(5)));
        let fixed = entry(ParamValue::String("map".into()), ParamOptions::new().read_only());
        assert!(fixed.check("frame", ParamValue::String("odom".into())).unwrap_err().contains("read only"));
        assert_eq!(fixed.fits("frame", ParamValue::String("odom".into())), Ok(ParamValue::String("odom".into())));
        let gains = entry(ParamValue::Doubles(vec![1.0]), ParamOptions::new());
        assert_eq!(gains.check("gains", ParamValue::Integers(vec![1, 2])), Ok(ParamValue::Doubles(vec![1.0, 2.0])));
    }

    #[test]
    fn the_messages_survive_the_trip() {
        use ParamValue as V;
        let values = [
            V::Bool(true),
            V::Integer(-7),
            V::Double(2.5),
            V::String("héllo".into()),
            V::Bytes(vec![0, 1, 255]),
            V::Bools(vec![true, false, true]),
            V::Integers(vec![i64::MIN, 0, i64::MAX]),
            V::Doubles(vec![-1.5, 0.0]),
            V::Strings(vec!["a".into(), String::new(), "c d".into()]),
        ];
        for value in &values {
            let mut out = Vec::new();
            wire::put_value(&mut Writer::new(&mut out), Some(value)).unwrap();
            let mut r = Reader::new(&out).unwrap();
            assert_eq!(wire::read_value(&mut r).unwrap().as_ref(), Some(value));
            assert_eq!(r.remaining(), 0);
        }
        let mut out = Vec::new();
        wire::put_value(&mut Writer::new(&mut out), None).unwrap();
        assert_eq!(wire::read_value(&mut Reader::new(&out).unwrap()).unwrap(), None);

        // Several parameters, one after the other: the alignment of each holds.
        let named: Vec<(&str, &ParamValue)> = values.iter().map(|v| (v.type_name(), v)).collect();
        let mut out = Vec::new();
        wire::put_parameters(&mut Writer::new(&mut out), &named).unwrap();
        let read = wire::read_parameters(&mut Reader::new(&out).unwrap()).unwrap();
        assert_eq!(read.len(), values.len());
        for ((name, value), (expected_name, expected)) in read.iter().zip(&named) {
            assert_eq!((name.as_str(), value.as_ref()), (*expected_name, Some(*expected)));
        }

        for result in [Ok(()), Err("not that one".to_string())] {
            let mut out = Vec::new();
            wire::put_result(&mut Writer::new(&mut out), &result).unwrap();
            assert_eq!(wire::read_result(&mut Reader::new(&out).unwrap()).unwrap(), result);
        }

        let entry = |value: ParamValue, options: ParamOptions| Entry { value, options, version: 1 };
        let described = |name: &str, entry: Option<&Entry>| {
            let mut out = Vec::new();
            wire::put_descriptor(&mut Writer::new(&mut out), name, entry).unwrap();
            let mut r = Reader::new(&out).unwrap();
            let read = wire::read_descriptor(&mut r).unwrap();
            assert_eq!(r.remaining(), 0);
            read
        };
        let speed = entry(V::Double(1.0), ParamOptions::new().range(0.5, 2.0).description("how fast"));
        let d = described("speed", Some(&speed));
        assert_eq!((d.name.as_str(), d.type_code, d.description.as_str()), ("speed", 3, "how fast"));
        assert_eq!((d.read_only, d.range), (false, Some((0.5, 2.0))));
        let count = entry(V::Integer(1), ParamOptions::new().range(1.0, 9.0).read_only());
        let d = described("count", Some(&count));
        assert_eq!((d.type_code, d.read_only, d.range), (2, true, Some((1.0, 9.0))));
        let d = described("missing", None);
        assert_eq!((d.name.as_str(), d.type_code, d.range), ("missing", 0, None));
    }
}
