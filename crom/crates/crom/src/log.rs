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

//! Messages of a component for people: printed on the console and published on
//! `/rosout`, where the tools of ROS 2 show them.

use crate::component::{Component, Options};
use crate::io::{now_ns, Out};
use crate::msg::Log;
use crom_idl::Source;

/// How serious a message is, with the numbers of `rcl_interfaces/msg/Log`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    /// For whoever is debugging.
    Debug = 10,
    /// Things going as expected.
    Info = 20,
    /// Something odd that the component can live with.
    Warn = 30,
    /// Something failed.
    Error = 40,
    /// Something failed and the component cannot go on.
    Fatal = 50,
}

impl Level {
    /// `DEBUG`, `INFO`, `WARN`, `ERROR` or `FATAL`.
    pub fn name(self) -> &'static str {
        match self {
            Level::Debug => "DEBUG",
            Level::Info => "INFO",
            Level::Warn => "WARN",
            Level::Error => "ERROR",
            Level::Fatal => "FATAL",
        }
    }

    /// The level with that name, in any case; `None` if there is none.
    pub fn from_name(name: &str) -> Option<Self> {
        [Level::Debug, Level::Info, Level::Warn, Level::Error, Level::Fatal]
            .into_iter()
            .find(|l| l.name().eq_ignore_ascii_case(name))
    }

    /// The level a number stands for: the nearest one that is not above it, so that
    /// numbers in between are not lost.
    pub fn from_code(code: u8) -> Self {
        match code {
            0..=19 => Level::Debug,
            20..=29 => Level::Info,
            30..=39 => Level::Warn,
            40..=49 => Level::Error,
            _ => Level::Fatal,
        }
    }
}

/// Longest text of a message that is published; longer ones are cut (the console gets
/// them whole).
pub const MAX_LOG_TEXT: usize = 1000;

/// The messages of one component.
///
/// ```no_run
/// # fn main() -> Result<(), crom::Error> {
/// let mut component = crom::Component::new("planner")?;
/// let mut log = component.logger();
/// log.info("ready");
/// log.warn(&format!("the map is {} s old", 12));
/// # Ok(()) }
/// ```
///
/// A message goes to the standard error of the program, in the format of ROS 2, and to
/// `/rosout`. Logging never fails the component: if `/rosout` cannot be opened (its type
/// is not installed, say) the console still gets everything. In a step, also a real-time
/// one, it never waits, never allocates and makes no system call: the line goes into the
/// queue of the console of the process, which a thread of CROM writes (D-186). In a step,
/// say things with it: never with `eprintln!`/`println!`, which wait for the console.
#[derive(Debug)]
pub struct Logger {
    name: String,
    out: Option<Out<Log>>,
    // The message of /rosout, made once and filled in place: saying something allocates nothing.
    message: Log,
    level: Level,
    console: bool,
    // The clock of the domain, where it could be opened.
    clock: Option<crate::Clock>,
    // How it tells the console, and the black box if it is on (crate::report).
    teller: crate::report::Teller,
}

/// The line the console gets for a message: `[INFO] [1700000000.123456789] [name]: text`.
pub fn console_line(level: Level, stamp_ns: i64, name: &str, text: &str) -> String {
    let mut line = String::new();
    let _ = write_console_line(&mut line, level, stamp_ns, name, text);
    line
}

/// [`console_line`] written into `out`, which may be a buffer that does not allocate.
pub(crate) fn write_console_line(
    out: &mut impl std::fmt::Write,
    level: Level,
    stamp_ns: i64,
    name: &str,
    text: &str,
) -> std::fmt::Result {
    let (seconds, nanos) = (stamp_ns.div_euclid(1_000_000_000), stamp_ns.rem_euclid(1_000_000_000));
    write!(out, "[{}] [{seconds}.{nanos:09}] [{name}]: {text}", level.name())
}

// The name ROS 2 gives the logger of a node: its namespace and name, joined with dots.
fn logger_name(namespace: &str, node: &str) -> String {
    let mut parts: Vec<&str> = namespace.split('/').filter(|p| !p.is_empty()).collect();
    parts.push(node);
    parts.join(".")
}

// The longest prefix of `text` that fits, cut where a character ends.
fn fitted(text: &str) -> &str {
    let mut end = text.len().min(MAX_LOG_TEXT);
    while !text.is_char_boundary(end) {
        end -= 1;
    }
    &text[..end]
}

impl<S: Source> Component<S> {
    // Its own logger, made the first time: when the component is made (D-179), as a node of
    // ROS 2 opens its `/rosout`.
    pub(crate) fn own_logger(&mut self) -> &mut Logger {
        let had = self.log.get_mut().unwrap_or_else(|e| e.into_inner()).take();
        let log = match had {
            Some(log) => log,
            None => self.logger(),
        };
        self.log.get_mut().unwrap_or_else(|e| e.into_inner()).insert(log)
    }

    /// Says `text` at level debug, as ROS 2 does: on the console and in `/rosout`. Whether
    /// it was said (not below the level of the component).
    pub fn debug(&mut self, text: &str) -> bool {
        self.own_logger().debug(text)
    }

    /// Says `text` at level info; see [`Component::debug`].
    pub fn info(&mut self, text: &str) -> bool {
        self.own_logger().info(text)
    }

    /// Says `text` at level warn; see [`Component::debug`].
    pub fn warn(&mut self, text: &str) -> bool {
        self.own_logger().warn(text)
    }

    /// Says `text` at level error; see [`Component::debug`].
    pub fn error(&mut self, text: &str) -> bool {
        self.own_logger().error(text)
    }

    /// Says `text` at level fatal; see [`Component::debug`].
    pub fn fatal(&mut self, text: &str) -> bool {
        self.own_logger().fatal(text)
    }

    /// The level below which [`Component::info`] and the rest say nothing.
    pub fn set_log_level(&mut self, level: Level) {
        self.own_logger().set_level(level);
    }

    /// A logger of this component, for a step: the step has the component lent to its run,
    /// so it takes one made before (`let mut log = component.logger();`). Each is one more
    /// writer of `/rosout`: one per step that logs is enough. Messages below `info` are left out unless the
    /// environment says otherwise (`CROM_LOG_LEVEL=debug`, or `warn`, `error`, `fatal`).
    pub fn logger(&mut self) -> Logger {
        // What ROS 2 uses for /rosout: the last thousand messages for whoever comes late.
        // The last messages are kept: several in a row must all get through.
        let options = Options { depth: 1000, transient_local: true, ..Options::default() };
        let out = self.connect_out_as::<Log>("/rosout", options, crate::shape::Class::Log).ok();
        let level = std::env::var("CROM_LOG_LEVEL").ok().and_then(|l| Level::from_name(&l)).unwrap_or(Level::Info);
        let clock = Some(self.clock().clone());
        let teller = crate::report::Teller::of(self.domain());
        let name = logger_name(self.namespace(), self.name());
        let message = Log {
            stamp_ns: 0,
            level: 0,
            name: name.clone(),
            msg: String::with_capacity(MAX_LOG_TEXT),
            file: String::new(),
            function: String::new(),
            line: 0,
        };
        Logger { name, out, message, level, console: true, clock, teller }
    }
}

impl<S: Source> Component<S> {
    // The logger of the component of the process (D-124): on the console and in the black
    // box, not on `/rosout`, as the component stays out of the graph of ROS 2.
    pub(crate) fn process_logger(&self) -> Logger {
        let level = std::env::var("CROM_LOG_LEVEL").ok().and_then(|l| Level::from_name(&l)).unwrap_or(Level::Info);
        let name = logger_name(self.namespace(), self.name());
        let message = Log {
            stamp_ns: 0,
            level: 0,
            name: name.clone(),
            msg: String::new(),
            file: String::new(),
            function: String::new(),
            line: 0,
        };
        let teller = crate::report::Teller::of(self.domain());
        Logger { name, out: None, message, level, console: true, clock: Some(self.clock().clone()), teller }
    }
}

impl Logger {
    /// The name the messages carry: namespace and name of the component, with dots.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Whether the messages reach `/rosout`, besides the console.
    pub fn publishes(&self) -> bool {
        self.out.is_some()
    }

    /// The least serious level that is not left out.
    pub fn level(&self) -> Level {
        self.level
    }

    /// Leaves out the messages less serious than `level`.
    pub fn set_level(&mut self, level: Level) {
        self.level = level;
    }

    /// Whether the messages are also printed on the standard error (they are, by default).
    pub fn set_console(&mut self, console: bool) {
        self.console = console;
    }

    /// Says the text given as bytes, from another language: what is not UTF-8 shows as
    /// U+FFFD. Saying something never fails because of what it says.
    pub fn log_bytes(&mut self, level: Level, text: &[u8]) -> bool {
        if level < self.level {
            return false;
        }
        if let Ok(text) = std::str::from_utf8(text) {
            return self.log(level, text);
        }
        // Mended in a buffer of its own, without allocating.
        let mut mended = crate::report::Line::new();
        let mut rest = text;
        while let Err(e) = std::str::from_utf8(rest) {
            let (good, bad) = rest.split_at(e.valid_up_to());
            let good = std::str::from_utf8(good).unwrap_or_default();
            let _ = std::fmt::Write::write_fmt(&mut mended, format_args!("{good}\u{FFFD}"));
            rest = &bad[e.error_len().unwrap_or(bad.len())..];
        }
        let _ = std::fmt::Write::write_str(&mut mended, std::str::from_utf8(rest).unwrap_or_default());
        self.log(level, mended.as_str())
    }

    /// A message of the given level. Returns whether it was let through.
    pub fn log(&mut self, level: Level, text: &str) -> bool {
        if level < self.level {
            return false;
        }
        let stamp_ns = self.clock.as_ref().map_or_else(now_ns, |c| c.now().nanoseconds());
        // The one rule for its text, without copying unless it has a NUL: a space instead.
        let clean = text.contains('\0').then(|| {
            let mut line = crate::report::Line::new();
            for (i, part) in text.split('\0').enumerate() {
                let space = if i == 0 { "" } else { " " };
                let _ = std::fmt::Write::write_fmt(&mut line, format_args!("{space}{part}"));
            }
            line
        });
        let text = clean.as_ref().map_or(text, crate::report::Line::as_str);
        if self.console {
            self.teller.tell(crate::blackbox::Kind::Log, level, &self.name, stamp_ns, text);
        } else {
            self.teller.keep(crate::blackbox::Kind::Log, level, &self.name, text);
        }
        if let Some(out) = &mut self.out {
            self.message.stamp_ns = stamp_ns;
            self.message.level = level as u8;
            self.message.msg.clear();
            self.message.msg.push_str(fitted(text));
            let _ = out.set(&self.message);
        }
        true
    }

    /// For whoever is debugging.
    pub fn debug(&mut self, text: &str) -> bool {
        self.log(Level::Debug, text)
    }

    /// Things going as expected.
    pub fn info(&mut self, text: &str) -> bool {
        self.log(Level::Info, text)
    }

    /// Something odd that the component can live with.
    pub fn warn(&mut self, text: &str) -> bool {
        self.log(Level::Warn, text)
    }

    /// Something failed.
    pub fn error(&mut self, text: &str) -> bool {
        self.log(Level::Error, text)
    }

    /// Something failed and the component cannot go on.
    pub fn fatal(&mut self, text: &str) -> bool {
        self.log(Level::Fatal, text)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn levels_names_and_lines() {
        for level in [Level::Debug, Level::Info, Level::Warn, Level::Error, Level::Fatal] {
            assert_eq!(Level::from_name(level.name()), Some(level));
            assert_eq!(Level::from_name(&level.name().to_lowercase()), Some(level));
            assert_eq!(Level::from_code(level as u8), level);
        }
        assert_eq!((Level::from_name("loud"), Level::from_name("")), (None, None));
        assert_eq!(
            (Level::from_code(0), Level::from_code(25), Level::from_code(255)),
            (Level::Debug, Level::Info, Level::Fatal)
        );
        assert!(Level::Debug < Level::Info && Level::Error < Level::Fatal);
        assert_eq!(
            console_line(Level::Warn, 1_700_000_000_000_000_042, "robot.planner", "low battery"),
            "[WARN] [1700000000.000000042] [robot.planner]: low battery"
        );
        assert_eq!(console_line(Level::Info, -1, "n", ""), "[INFO] [-1.999999999] [n]: ");
        assert_eq!(logger_name("/", "talker"), "talker");
        assert_eq!(logger_name("/robot1/arm", "driver"), "robot1.arm.driver");
        assert_eq!(fitted("short"), "short");
        let long = "€".repeat(MAX_LOG_TEXT);
        assert!(
            fitted(&long).len() <= MAX_LOG_TEXT
                && fitted(&long).len() > MAX_LOG_TEXT - 3
                && long.starts_with(fitted(&long))
        );
    }
}
