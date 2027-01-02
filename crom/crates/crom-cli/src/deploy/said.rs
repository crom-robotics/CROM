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

//! What `crom deploy` and `crom doctor` say with `--json` (D-149): the machines of a system,
//! whether one can take it, what runs there, and a deploy as it goes. A console (Crom
//! Manager) runs the command and reads these; the text for a person comes from the same data.

use super::doctor::{Check, Level};
use super::far::{self, Far, Track};
use super::system::{Machine, System};
use crate::json::Value;
use crate::shape;
use std::io::Write;
use std::path::Path;
use std::time::{Duration, Instant};

fn text(s: &str) -> Value {
    Value::Str(s.to_string())
}

fn maybe(s: Option<&str>) -> Value {
    s.map_or(Value::Null, text)
}

/// `crom deploy check --json`: the system, its machines, and what `crom check` said if run.
pub fn targets(system: &System, file: &Path, checked: Option<(usize, &str)>) -> String {
    let machine = |m: &Machine| {
        Value::obj(vec![
            ("name", text(&m.name)),
            ("ssh", text(&m.ssh)),
            ("platform", text(&m.platform)),
            ("root", text(&m.root)),
            ("processes", Value::List(m.processes.iter().map(|p| text(&p.name)).collect())),
        ])
    };
    let checked = checked.map_or(Value::Null, |(errors, report)| {
        Value::obj(vec![("errors", Value::Int(errors as i64)), ("report", text(report))])
    });
    shape::say(
        &shape::DEPLOY_TARGETS,
        &Value::answer(vec![
            ("system", text(&system.name)),
            ("file", text(&file.display().to_string())),
            ("build_on", text(&system.build_on)),
            ("machines", Value::List(system.machines.iter().map(machine).collect())),
            ("checked", checked),
        ]),
    )
}

/// `crom doctor --json`: each check, and whether the machine is ready.
pub fn doctor(machine: &Machine, checks: &[Check]) -> String {
    let check = |c: &Check| {
        let level = match c.level {
            Level::Ok => "ok",
            Level::Warn => "warn",
            Level::Fail => "fail",
        };
        Value::obj(vec![("level", text(level)), ("text", text(&c.text))])
    };
    shape::say(
        &shape::DOCTOR,
        &Value::answer(vec![
            ("machine", text(&machine.name)),
            ("ssh", text(&machine.ssh)),
            ("ready", Value::Bool(checks.iter().all(|c| c.level != Level::Fail))),
            ("checks", Value::List(checks.iter().map(check).collect())),
        ]),
    )
}

/// A unit of the system on the machine, as `deploy status` finds it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Unit {
    /// Its name.
    pub unit: String,
    /// What systemd says of it: active, failed...
    pub state: String,
    /// How many times it was started again.
    pub restarts: Option<u64>,
    /// Since when it is active.
    pub since: Option<String>,
    /// Its last crash with a core since the release was made (D-192).
    pub crash: Option<Crash>,
}

/// A process that dumped core, as systemd said it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Crash {
    /// When, as the machine says it.
    pub at: String,
    /// The signal that ended it (`SEGV`, `ABRT`...).
    pub signal: String,
}

/// A release kept on the machine.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Kept {
    /// Its number.
    pub number: u32,
    /// It came up.
    pub good: bool,
    /// It did not.
    pub bad: bool,
    /// It is the one that runs.
    pub current: bool,
}

/// What `deploy status` finds on a machine, read once: said as text and as JSON.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Status {
    /// Where releases go on the machine.
    pub root: String,
    /// The release that runs; none if nothing was deployed.
    pub release: Option<u32>,
    /// Who deployed it, from where.
    pub from: Option<String>,
    /// The version of the workspace it was made from.
    pub workspace: Option<String>,
    /// When it was made, as the machine says it.
    pub made: Option<String>,
    /// The environment it runs in.
    pub environment: Option<String>,
    /// `none`, `valid` or `invalid`.
    pub signature: Option<String>,
    /// The start of the hash of what was signed, when valid.
    pub fingerprint: Option<String>,
    /// What the signature covers: `all` the release, or only its `configuration` (a release
    /// made before D-169).
    pub covers: Option<String>,
    /// The last line of the journal of its switch (D-169).
    pub journal: Option<String>,
    /// A switch is open there (cut, not yet finished).
    pub open: bool,
    /// Whether the system runs now (its target).
    pub active: Option<String>,
    /// Whether it starts at boot.
    pub boot: Option<String>,
    /// Its units.
    pub units: Vec<Unit>,
    /// The releases kept.
    pub kept: Vec<Kept>,
    /// The space all of it takes there.
    pub space: Option<String>,
}

impl Status {
    /// Reads what the status script printed.
    pub fn read(said: &str) -> Result<Status, String> {
        let mut s = Status::default();
        let some = |v: &str| (!v.is_empty()).then(|| v.to_string());
        for line in said.lines() {
            let Some((key, value)) = line.split_once('=') else { continue };
            match key {
                "root" => s.root = value.to_string(),
                "release" => s.release = Some(value.parse().map_err(|_| format!("status: release '{value}'"))?),
                "from" => s.from = some(value),
                "workspace" => s.workspace = some(value),
                "made" => s.made = some(value),
                "environment" => s.environment = some(value),
                "signature" => s.signature = some(value),
                "fingerprint" => s.fingerprint = some(value),
                "covers" => s.covers = some(value),
                "journal" => s.journal = some(value),
                "switch" => s.open = value == "open",
                "active" => s.active = some(value),
                "boot" => s.boot = some(value),
                "space" => s.space = some(value),
                "unit" => {
                    let f: Vec<&str> = value.split('\t').collect();
                    let [unit, state, restarts, since] = f[..] else { return Err(format!("status: unit '{value}'")) };
                    s.units.push(Unit {
                        unit: unit.to_string(),
                        state: state.to_string(),
                        restarts: restarts.parse().ok(),
                        since: (since != "-" && !since.is_empty()).then(|| since.to_string()),
                        crash: None,
                    });
                }
                "crash" => {
                    let f: Vec<&str> = value.split('\t').collect();
                    let [unit, at, signal] = f[..] else { return Err(format!("status: crash '{value}'")) };
                    if let Some(u) = s.units.iter_mut().find(|u| u.unit == unit) {
                        u.crash = Some(Crash { at: at.to_string(), signal: signal.to_string() });
                    }
                }
                "kept" => {
                    let f: Vec<&str> = value.split('\t').collect();
                    let [n, good, bad, now] = f[..] else { return Err(format!("status: release '{value}'")) };
                    let Ok(number) = n.parse() else { continue };
                    s.kept.push(Kept { number, good: good == "yes", bad: bad == "yes", current: now == "yes" });
                }
                _ => {}
            }
        }
        Ok(s)
    }

    /// As `crom deploy status` prints it.
    pub fn text(&self, target: &str) -> String {
        let Some(n) = self.release else { return format!("nothing deployed in {}\n", self.root) };
        let or = |v: &Option<String>| v.clone().unwrap_or_default();
        let mut out = format!("release {n}, from {}, workspace {}\n", or(&self.from), or(&self.workspace));
        out.push_str(&format!("made {}, environment {}\n", or(&self.made), or(&self.environment)));
        out.push_str(&match self.signature.as_deref() {
            Some("valid") if self.covers.as_deref() == Some("configuration") => format!(
                "signature: valid, by the authority it trusts ({}), of its configuration only (made before \
                 releases were signed whole)\n",
                or(&self.fingerprint)
            ),
            Some("valid") => format!("signature: valid, by the authority it trusts ({})\n", or(&self.fingerprint)),
            Some("invalid") => format!("signature: NOT VALID: release {n} is not what was signed\n"),
            _ => "signature: none (a release made before releases were signed)\n".to_string(),
        });
        if let Some(j) = &self.journal {
            out.push_str(&format!("last switch: {j}\n"));
        }
        if self.open {
            out.push_str("a switch was cut and is not finished: the next deploy or status finishes it\n");
        }
        out.push_str(&format!("{target}: {}, {} at boot\n", or(&self.active), or(&self.boot)));
        for u in &self.units {
            let restarts = u.restarts.map_or_else(String::new, |r| r.to_string());
            let since = u.since.as_deref().unwrap_or("-");
            out.push_str(&format!("  {:<40} {:<10} restarts {restarts}, since {since}\n", u.unit, u.state));
        }
        for u in &self.units {
            if let Some(c) = &u.crash {
                let prefix = format!("{}-", target.strip_suffix(".target").unwrap_or(target));
                let process = u.unit.strip_prefix(&prefix).unwrap_or(&u.unit);
                let process = process.strip_suffix(".service").unwrap_or(process);
                out.push_str(&format!("  ! {}\n", super::cores::crashed(process, &c.signal, &c.at)));
            }
        }
        out.push_str("releases:\n");
        for k in &self.kept {
            let mut marks: Vec<&str> = Vec::new();
            if k.good {
                marks.push("good");
            }
            if k.bad {
                marks.push("bad");
            }
            if k.current {
                marks.push("current");
            }
            out.push_str(&format!("  {} {}\n", k.number, marks.join(", ")));
        }
        out.push_str(&format!("space: {} in {}\n", or(&self.space), self.root));
        out
    }

    /// As `crom deploy status --json` says it.
    pub fn json(&self, system: &System, machine: &Machine) -> String {
        let unit = |u: &Unit| {
            Value::obj(vec![
                ("unit", text(&u.unit)),
                ("state", text(&u.state)),
                ("restarts", u.restarts.map_or(Value::Null, |r| Value::Int(r as i64))),
                ("since", maybe(u.since.as_deref())),
                (
                    "crash",
                    u.crash
                        .as_ref()
                        .map_or(Value::Null, |c| Value::obj(vec![("at", text(&c.at)), ("signal", text(&c.signal))])),
                ),
            ])
        };
        let kept = |k: &Kept| {
            Value::obj(vec![
                ("number", Value::Int(i64::from(k.number))),
                ("good", Value::Bool(k.good)),
                ("bad", Value::Bool(k.bad)),
                ("current", Value::Bool(k.current)),
            ])
        };
        let signature = match self.signature.as_deref() {
            Some(w @ ("none" | "valid" | "invalid")) => text(w),
            _ => Value::Null,
        };
        let covers = match self.covers.as_deref() {
            Some(w @ ("all" | "configuration")) => text(w),
            _ => Value::Null,
        };
        shape::say(
            &shape::DEPLOY_STATUS,
            &Value::answer(vec![
                ("system", text(&system.name)),
                ("machine", text(&machine.name)),
                ("ssh", text(&machine.ssh)),
                ("root", text(&self.root)),
                ("release", self.release.map_or(Value::Null, |n| Value::Int(i64::from(n)))),
                ("from", maybe(self.from.as_deref())),
                ("workspace", maybe(self.workspace.as_deref())),
                ("made", maybe(self.made.as_deref())),
                ("environment", maybe(self.environment.as_deref())),
                ("signature", signature),
                ("fingerprint", maybe(self.fingerprint.as_deref())),
                ("covers", covers),
                ("journal", maybe(self.journal.as_deref())),
                ("active", maybe(self.active.as_deref())),
                ("boot", maybe(self.boot.as_deref())),
                ("units", Value::List(self.units.iter().map(unit).collect())),
                ("releases", Value::List(self.kept.iter().map(kept).collect())),
                ("space", maybe(self.space.as_deref())),
            ]),
        )
    }
}

/// Where a deploy or a rollback says what it does: as text for a person, or as one JSON
/// event per line for a program (`crom deploy --json`).
pub struct Progress<'a> {
    out: &'a mut dyn Write,
    json: bool,
    // The columns of the terminal it is, whose last line is written over.
    columns: Option<usize>,
    // The step under way: how it was announced, how far it is, and whether something was
    // written below it.
    step: String,
    track: Option<Track>,
    below: bool,
}

impl<'a> Progress<'a> {
    /// To `out`: as text, or as JSON events.
    pub fn new(out: &'a mut dyn Write, json: bool) -> Progress<'a> {
        Progress { out, json, columns: None, step: String::new(), track: None, below: false }
    }

    /// `out` is a terminal of so many columns: how far a step is stays on its line.
    pub fn on_terminal(mut self, columns: Option<usize>) -> Progress<'a> {
        self.columns = columns.filter(|_| !self.json);
        self
    }

    /// Whether it says JSON.
    pub fn is_json(&self) -> bool {
        self.json
    }

    fn event(&mut self, fields: Vec<(&str, Value)>) {
        let mut all = vec![("version", Value::Int(1))];
        all.extend(fields);
        let _ = self.out.write_all(shape::say(&shape::DEPLOY_EVENT, &Value::obj(all)).as_bytes());
        let _ = self.out.flush();
    }

    /// It starts: what, where.
    pub fn start(&mut self, line: &str, system: &str, machine: &str, total: Option<usize>) {
        if self.json {
            let mut f = vec![("event", text("start")), ("system", text(system)), ("machine", text(machine))];
            if let Some(t) = total {
                f.push(("total", Value::Int(t as i64)));
            }
            self.event(f);
        } else {
            let _ = writeln!(self.out, "{line}");
        }
    }

    /// Step `n` of `total` begins.
    pub fn step(&mut self, n: usize, total: usize, what: &str) {
        self.track = Some(Track::new(Instant::now()));
        self.below = false;
        self.step = format!("  [{n}/{total}] {what} ... ");
        if self.json {
            self.event(vec![
                ("event", text("step")),
                ("n", Value::Int(n as i64)),
                ("total", Value::Int(total as i64)),
                ("what", text(what)),
            ]);
        } else {
            let _ = write!(self.out, "{}", self.step);
            let _ = self.out.flush();
        }
    }

    /// How far step `n` is: as an event at most once a second, on its line of the terminal,
    /// or as a line now and then where there is none (a file, a log).
    pub fn far(&mut self, n: usize, far: Far<'_>) {
        let (changed, same) = match (self.json, self.columns) {
            (true, _) => (1, 5),
            (_, Some(_)) => (1, 1),
            _ => (30, 30),
        };
        let Some(track) = self.track.as_mut() else { return };
        let Some(news) = track.at(far, Instant::now(), Duration::from_secs(changed), Duration::from_secs(same)) else {
            return;
        };
        if self.json {
            let mut f = vec![
                ("event", text("progress")),
                ("n", Value::Int(n as i64)),
                ("done", Value::Int(i64::try_from(far.done).unwrap_or(i64::MAX))),
            ];
            if let Some(t) = far.total {
                f.push(("total", Value::Int(i64::try_from(t).unwrap_or(i64::MAX))));
            }
            f.push(("unit", text(far.unit.word())));
            if !far.what.is_empty() {
                f.push(("what", text(far.what)));
            }
            f.push(("seconds", Value::Num(news.elapsed.as_secs() as f64)));
            f.push(("quiet_s", Value::Int(news.quiet.as_secs() as i64)));
            self.event(f);
            return;
        }
        let said = far::text(far, &news);
        let _ = match self.columns {
            // Cut to the line: one that wraps could not be written over.
            Some(columns) => {
                let line: String = format!("{}{said}", self.step).chars().take(columns.saturating_sub(1)).collect();
                write!(self.out, "\r\x1b[K{line}")
            }
            None => {
                let start = if self.below { "" } else { "\n" };
                self.below = true;
                writeln!(self.out, "{start}        {said}")
            }
        };
        let _ = self.out.flush();
    }

    /// Step `n` ended, saying `how`, after `seconds`.
    pub fn stepped(&mut self, n: usize, how: &str, seconds: f64) {
        self.track = None;
        if self.json {
            self.event(vec![
                ("event", text("stepped")),
                ("n", Value::Int(n as i64)),
                ("said", text(how)),
                ("seconds", Value::Num(seconds)),
            ]);
        } else {
            let start = match self.columns {
                Some(_) => format!("\r\x1b[K{}", self.step),
                None if self.below => "        ".to_string(),
                None => String::new(),
            };
            let _ = writeln!(self.out, "{start}{how} ({seconds:.1} s)");
        }
    }

    /// A line it says on the way.
    pub fn line(&mut self, line: &str) {
        if self.json {
            self.event(vec![("event", text("line")), ("text", text(line.trim_end_matches('\n')))]);
        } else {
            let _ = writeln!(self.out, "{line}");
        }
    }

    /// Release `release` runs: `line` for a person.
    pub fn done(&mut self, release: u32, line: &str) {
        if self.json {
            self.event(vec![("event", text("done")), ("release", Value::Int(i64::from(release)))]);
        } else {
            let _ = self.out.write_all(line.as_bytes());
            let _ = self.out.flush();
        }
    }

    /// It failed: why. Said only as JSON; a person reads it as the error of the command.
    pub fn failed(&mut self, why: &str) {
        if self.json {
            self.event(vec![("event", text("failed")), ("why", text(why))]);
        } else if self.track.take().is_some() && !self.below {
            // The step it was at stays on a line of its own, before the error.
            let _ = writeln!(self.out);
        }
    }
}

impl Write for Progress<'_> {
    // What is written to it as text (crom check, said on the way): a line event each.
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        if !self.json {
            return self.out.write(buf);
        }
        for line in String::from_utf8_lossy(buf).lines() {
            self.line(line);
        }
        Ok(buf.len())
    }

    fn flush(&mut self) -> std::io::Result<()> {
        self.out.flush()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAID: &str = "root=/home/crom/crom\nrelease=2\nfrom=ana@pc\nworkspace=abc123\nmade=2026-12-23 10:00:00\n\
        environment=robot\nsignature=valid\nfingerprint=0123456789abcdef\nactive=active\nboot=enabled\n\
        unit=crom-x-cromd.service\tactive\t0\tTue 2026-12-23 10:00:01 CET\nunit=crom-x-driver.service\tfailed\t3\t-\n\
        kept=1\tyes\tno\tno\nkept=2\tyes\tno\tyes\nkept=3\tno\tyes\tno\nspace=1.2G\n";

    #[test]
    fn a_status_is_read_once_and_said_as_text_as_it_was() {
        let s = Status::read(SAID).unwrap();
        assert_eq!(s.release, Some(2));
        assert_eq!(
            s.units[1],
            Unit {
                unit: "crom-x-driver.service".into(),
                state: "failed".into(),
                restarts: Some(3),
                since: None,
                crash: None
            }
        );
        assert_eq!(s.kept[2], Kept { number: 3, good: false, bad: true, current: false });
        let text = s.text("crom-x.target");
        assert!(
            text.starts_with("release 2, from ana@pc, workspace abc123\nmade 2026-12-23 10:00:00, environment robot\n")
        );
        assert!(text.contains("signature: valid, by the authority it trusts (0123456789abcdef)\n"));
        assert!(text.contains("crom-x.target: active, enabled at boot\n"));
        assert!(text.contains("  crom-x-driver.service                    failed     restarts 3, since -\n"), "{text}");
        assert!(text.contains("releases:\n  1 good\n  2 good, current\n  3 bad\n"), "{text}");
        assert!(text.ends_with("space: 1.2G in /home/crom/crom\n"));
        let none = Status::read("root=/r\n").unwrap();
        assert_eq!(none.text("t"), "nothing deployed in /r\n");
        assert!(Status::read("release=x\n").is_err());
        assert!(Status::read("unit=a\tb\n").is_err());
        let unsigned = Status::read("root=/r\nrelease=1\nsignature=none\n").unwrap().text("t");
        assert!(unsigned.contains("signature: none (a release made before releases were signed)"));
        let bad = Status::read("root=/r\nrelease=4\nsignature=invalid\n").unwrap().text("t");
        assert!(bad.contains("signature: NOT VALID: release 4 is not what was signed"));
    }

    #[test]
    fn a_process_that_dumped_core_is_said_with_how_to_bring_it() {
        // D-192: systemd's line of the crash, read by the status script.
        let said = format!(
            "{SAID}crash=crom-x-cromd.service\t2026-12-29T19:37:26+01:00\tSEGV\ncrash=crom-x-gone.service\tt\tABRT\n"
        );
        let s = Status::read(&said).unwrap();
        assert_eq!(s.units[0].crash, Some(Crash { at: "2026-12-29T19:37:26+01:00".into(), signal: "SEGV".into() }));
        assert_eq!(s.units[1].crash, None);
        let text = s.text("crom-x.target");
        assert!(
            text.contains("  ! cromd dumped core (SEGV) at 2026-12-29T19:37:26+01:00: crom deploy core cromd\n"),
            "{text}"
        );
        assert!(Status::read("crash=a\tb\n").is_err());
    }

    fn at(done: u64, what: &str) -> Far<'_> {
        Far { done, total: Some(4), unit: far::Unit::Packages, what, heard: true }
    }

    // What `p` writes of a step that began `ago` and is at `f`.
    fn told(json: bool, columns: Option<usize>, ago: u64, f: Far<'_>, end: bool) -> String {
        let mut out = Vec::new();
        let mut p = Progress::new(&mut out, json).on_terminal(columns);
        p.step(2, 8, "building");
        p.track = Some(Track::new(Instant::now() - Duration::from_secs(ago)));
        p.far(2, f);
        p.far(2, f);
        if end {
            p.stepped(2, "built", 40.0);
        } else {
            p.failed("why");
        }
        String::from_utf8(out).unwrap()
    }

    #[test]
    fn how_far_a_step_is_goes_where_it_is_read() {
        // A program: one event, not one for each time it is told.
        let json = told(true, Some(80), 40, at(1, "crom_cpp"), true);
        let progress: Vec<&str> = json.lines().filter(|l| l.contains("progress")).collect();
        assert_eq!(
            progress,
            [
                r#"{"version":1,"event":"progress","n":2,"done":1,"total":4,"unit":"packages","what":"crom_cpp","seconds":40,"quiet_s":0}"#
            ]
        );
        let bare = told(true, None, 40, Far { total: None, ..at(1, "") }, true);
        assert!(bare.contains(r#""done":1,"unit":"packages","seconds":40"#), "{bare}");
        // A terminal: its line, written over, and cut to its columns.
        assert_eq!(
            told(false, Some(80), 40, at(1, "crom_cpp"), true),
            "  [2/8] building ... \r\x1b[K  [2/8] building ... 1 of 4 packages, crom_cpp (25 %, 40 s)\
             \r\x1b[K  [2/8] building ... built (40.0 s)\n"
        );
        assert!(told(false, Some(20), 40, at(1, "x"), true).contains("\r\x1b[K  [2/8] building ..\r"));
        // A file: a line now and then, and none in a step that is short.
        assert_eq!(
            told(false, None, 40, at(1, "crom_cpp"), true),
            "  [2/8] building ... \n        1 of 4 packages, crom_cpp (25 %, 40 s)\n        built (40.0 s)\n"
        );
        assert_eq!(told(false, None, 5, at(1, "crom_cpp"), true), "  [2/8] building ... built (40.0 s)\n");
        // It fails: the error starts on a line of its own.
        assert_eq!(told(false, None, 5, at(1, "crom_cpp"), false), "  [2/8] building ... \n");
        assert!(told(false, None, 40, at(1, "crom_cpp"), false).ends_with("(25 %, 40 s)\n"));
        assert!(told(false, Some(80), 40, at(1, "crom_cpp"), false).ends_with("(25 %, 40 s)\n"));
    }

    #[test]
    fn progress_as_text_or_as_one_event_a_line() {
        let mut out = Vec::new();
        {
            let mut p = Progress::new(&mut out, false);
            p.start("deploying s to m (x)", "s", "m", Some(2));
            p.step(1, 2, "checking");
            p.far(1, at(0, "soon"));
            p.stepped(1, "ready", 0.25);
            p.far(1, at(1, "no step under way: nothing"));
            p.line("        warn low space");
            p.failed("ignored as text");
            p.done(3, "release 3 of s is on m\n");
        }
        assert_eq!(
            String::from_utf8(out).unwrap(),
            "deploying s to m (x)\n  [1/2] checking ... ready (0.2 s)\n        warn low space\nrelease 3 of s is on m\n"
        );
        let mut out = Vec::new();
        {
            let mut p = Progress::new(&mut out, true);
            assert!(p.is_json());
            p.start("", "s", "m", Some(2));
            p.step(1, 2, "checking");
            p.stepped(1, "ready", 0.25);
            let _ = p.write(b"crom check: fine\nsecond\n");
            p.failed("no room");
            p.done(3, "");
        }
        let lines: Vec<String> = String::from_utf8(out).unwrap().lines().map(str::to_string).collect();
        assert_eq!(lines[0], r#"{"version":1,"event":"start","system":"s","machine":"m","total":2}"#);
        assert_eq!(lines[1], r#"{"version":1,"event":"step","n":1,"total":2,"what":"checking"}"#);
        assert_eq!(lines[2], r#"{"version":1,"event":"stepped","n":1,"said":"ready","seconds":0.25}"#);
        assert_eq!(lines[3], r#"{"version":1,"event":"line","text":"crom check: fine"}"#);
        assert_eq!(lines[4], r#"{"version":1,"event":"line","text":"second"}"#);
        assert_eq!(lines[5], r#"{"version":1,"event":"failed","why":"no room"}"#);
        assert_eq!(lines[6], r#"{"version":1,"event":"done","release":3}"#);
    }
}
