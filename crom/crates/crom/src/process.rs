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

//! The component of a process (D-124): what a program of ROS 2 gets from CROM (activities
//! with their schedule, deadlines, reactions, real time, `crom ps`) without writing a
//! component. It is one like any other, made when first needed, called as the program, and
//! without services ([`ComponentBuilder::hidden`]): the program has its own nodes for them. In
//! the graph of ROS 2 it is a node called as the program, with `/rosout` only (D-189).

use crate::log::{Level, Logger};
use crate::{Component, ComponentBuilder};
use crom_idl::ShareDirs;
use std::sync::{Mutex, PoisonError};

/// The name of the component of the process: that of the program, as a name of ROS 2 takes
/// it (letters, digits and `_`; a leading digit or nothing at all gets `p`). For a program
/// run by an interpreter (Python, Node), that of its script, or its module (`python3 -m`).
pub fn name() -> String {
    let args = crate::lifetime::arguments();
    name_of(&program(&args))
}

// The program the arguments run: the first, or the script of an interpreter.
fn program(args: &[String]) -> String {
    let first = args.first().map(String::as_str).unwrap_or("");
    let base = std::path::Path::new(first).file_name().and_then(|n| n.to_str()).unwrap_or("");
    let interpreter = base.starts_with("python") || base == "node" || base == "nodejs";
    if !interpreter {
        return first.to_string();
    }
    let mut rest = args.iter().skip(1);
    while let Some(arg) = rest.next() {
        if arg == "-m" {
            return rest.next().cloned().unwrap_or_else(|| first.to_string());
        }
        if !arg.starts_with('-') {
            return arg.clone();
        }
    }
    first.to_string()
}

fn name_of(program: &str) -> String {
    let base = std::path::Path::new(program).file_name().and_then(|n| n.to_str()).unwrap_or("");
    // A script is named without the extension of its language.
    let base = [".py", ".js", ".mjs", ".cjs", ".ts"].iter().find_map(|e| base.strip_suffix(e)).unwrap_or(base);
    let mut name: String = base.chars().map(|c| if c.is_ascii_alphanumeric() { c } else { '_' }).collect();
    // A name of ROS 2 neither doubles nor ends with `_`.
    while name.contains("__") {
        name = name.replace("__", "_");
    }
    let name = name.trim_matches('_').to_string();
    match name.chars().next() {
        Some(c) if c.is_ascii_alphabetic() => name,
        Some(_) => format!("p{name}"),
        None => "process".to_string(),
    }
}

/// How the component of the process is made: once per process, by [`component`] or by a
/// binding to another language (D-124).
pub fn builder() -> ComponentBuilder<ShareDirs> {
    Component::builder(&name()).hidden()
}

/// The component of the process, made the first time it is asked for, in the domain of the
/// environment, and kept until the process ends: its activities run with [`crate::run`].
///
/// ```no_run
/// let me = crom::process::component()?;
/// let every = crom::Schedule::every(std::time::Duration::from_millis(2));
/// let control = me.activity("control", every)?;
/// # Ok::<(), crom::Error>(())
/// ```
pub fn component() -> Result<&'static Component, crate::Error> {
    static MADE: std::sync::Mutex<Option<&'static Component>> = std::sync::Mutex::new(None);
    let mut made = MADE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    if let Some(component) = *made {
        return Ok(component);
    }
    let component: &'static Component = Box::leak(Box::new(builder().build()?));
    adopt(component);
    *made = Some(component);
    Ok(component)
}

// The logger of the process: the own logger of its component, made with it (D-189).
static LOGGER: Mutex<Option<Logger>> = Mutex::new(None);

/// Makes `component` the one the process says things as: [`component`] does it, and so does a
/// binding to another language that makes the component of the process itself.
#[doc(hidden)]
pub fn adopt<S: crom_idl::Source>(component: &Component<S>) {
    let mut logger = LOGGER.lock().unwrap_or_else(PoisonError::into_inner);
    if logger.is_none() {
        *logger = component.log.lock().unwrap_or_else(PoisonError::into_inner).take();
    }
}

/// Runs `f` with the logger of the process, its component made first if it was not.
#[doc(hidden)]
pub fn with_logger<R>(f: impl FnOnce(&mut Logger) -> R) -> Option<R> {
    let mut logger = LOGGER.lock().unwrap_or_else(PoisonError::into_inner);
    if logger.is_none() {
        drop(logger);
        component().ok()?;
        logger = LOGGER.lock().unwrap_or_else(PoisonError::into_inner);
    }
    logger.as_mut().map(f)
}

/// Says `text` at `level` as the component of the process, from anywhere: a step of an
/// activity of the process, a callback, `main`. As a component says things (D-189): on the
/// console, in the format of ROS 2, in the black box and on `/rosout`, as the node called as
/// the program. Allocates nothing and makes no system call, also in a step that runs in real
/// time (D-186), once the component of the process is made. Whether it was said (not below the
/// level).
///
/// ```no_run
/// crom::process::info("the order came");
/// ```
pub fn log(level: Level, text: &str) -> bool {
    with_logger(|logger| logger.log(level, text)).unwrap_or(false)
}

/// The same with the text as bytes, from another language: what is not UTF-8 shows as U+FFFD.
pub fn log_bytes(level: Level, text: &[u8]) -> bool {
    with_logger(|logger| logger.log_bytes(level, text)).unwrap_or(false)
}

/// Says `text` at level debug; see [`log`].
pub fn debug(text: &str) -> bool {
    log(Level::Debug, text)
}

/// Says `text` at level info; see [`log`].
pub fn info(text: &str) -> bool {
    log(Level::Info, text)
}

/// Says `text` at level warn; see [`log`].
pub fn warn(text: &str) -> bool {
    log(Level::Warn, text)
}

/// Says `text` at level error; see [`log`].
pub fn error(text: &str) -> bool {
    log(Level::Error, text)
}

/// Says `text` at level fatal; see [`log`].
pub fn fatal(text: &str) -> bool {
    log(Level::Fatal, text)
}

/// The level below which [`log`] says nothing (`CROM_LOG_LEVEL` sets the first).
pub fn set_log_level(level: Level) {
    let _ = with_logger(|logger| logger.set_level(level));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_name_of_the_program_as_a_name_of_ros_2() {
        for (program, name) in [
            ("/opt/ros/lib/my_pkg/motor_bridge", "motor_bridge"),
            ("motor", "motor"),
            ("./my-node.py", "my_node"),
            ("/x/2fast", "p2fast"),
            ("/x/__weird__name__", "weird_name"),
            ("/x/node.js", "node"),
            ("", "process"),
            ("/", "process"),
            ("/x/ñandú", "and"),
        ] {
            assert_eq!(name_of(program), name, "{program}");
            assert!(crom_core::names::node_fqn("/", &name_of(program)).is_ok(), "{program}");
        }
    }

    #[test]
    fn the_script_of_an_interpreter_names_it() {
        let named = |args: &[&str]| name_of(&program(&args.iter().map(|a| a.to_string()).collect::<Vec<_>>()));
        assert_eq!(named(&["/usr/bin/python3", "/home/me/motor_bridge.py", "--ros-args"]), "motor_bridge");
        assert_eq!(named(&["python3", "-u", "watchdog.py"]), "watchdog");
        assert_eq!(named(&["python3", "-m", "pytest", "-q"]), "pytest");
        assert_eq!(named(&["/usr/bin/node", "--test", "./lib/supervisor_ts"]), "supervisor_ts");
        assert_eq!(named(&["python3.12"]), "python3_12");
        assert_eq!(named(&["/opt/ros/lib/pkg/motor", "python3"]), "motor");
        assert_eq!(named(&[]), "process");
    }
}
