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

//! The modes of a system (D-105): for each, which of the components it names are active and
//! which parameters they take. A table in the domain that `crom mode load` writes from the
//! file of the system and that the daemon reads; the daemon changes from one mode to
//! another, by request or by a rule.
//!
//! One line per fact, fields apart by tabs, the modes from the most capable to the safest:
//! `mode <name>`; `active <mode> <component>` (in the order they are activated: whoever
//! writes before whoever reads); `param <mode> <component> <name> <value>`; `initial
//! <mode>`; `safe <mode>`; `within <ns>`; `lost <component> <mode>`; `stale <topic> <ns>
//! <mode>`; since version 2, `fallback <mode> <mode>` and `settle <ns>` (D-121); since
//! version 3, `on_unknown keep|act` (D-168).

use crom_core::domain::Domain;
use crom_core::record::{self, Writer};
use crom_core::table::DomainTable;
use std::path::PathBuf;
use std::time::Duration;

/// What a change of mode may take when the system does not say.
pub const WITHIN: Duration = Duration::from_millis(500);

/// One mode.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Mode {
    /// Its name.
    pub name: String,
    /// The components active in it, in the order they are activated.
    pub active: Vec<String>,
    /// The parameters it gives: component, name and value (as in a parameter file).
    pub parameters: Vec<(String, String, String)>,
    /// Where a failed change to it goes, a safer mode; `None`: the safe mode (D-121).
    pub fallback: Option<String>,
}

/// What makes the daemon go to a safer mode by itself.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Condition {
    /// The component is lost: its process died, it is in fault or finalized, a reaction
    /// deactivated it, or its step is stuck.
    Lost(String),
    /// The topic had no new data for this long.
    Stale(String, Duration),
}

/// What a rule whose input cannot be read does (D-168): the input is unknown, for that rule
/// only, and the others are still looked at.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum OnUnknown {
    /// The mode is kept, and it is said (the status of the modes lists the unknown rules).
    #[default]
    Keep,
    /// The rule acts as if its condition held: it goes to its mode.
    Act,
}

impl OnUnknown {
    /// Its word: `keep` or `act`.
    pub fn word(self) -> &'static str {
        match self {
            OnUnknown::Keep => "keep",
            OnUnknown::Act => "act",
        }
    }

    /// The one of `word`.
    pub fn from_word(word: &str) -> Option<OnUnknown> {
        [OnUnknown::Keep, OnUnknown::Act].into_iter().find(|o| o.word() == word)
    }
}

/// A rule: when `when`, go to mode `go` (only ever a safer one).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Rule {
    /// The condition.
    pub when: Condition,
    /// The mode it goes to.
    pub go: String,
}

impl Rule {
    /// As the log and `crom mode` say it: `lost /camera`, `stale /scan 300ms`.
    pub fn describe(&self) -> String {
        match &self.when {
            Condition::Lost(component) => format!("lost {component}"),
            Condition::Stale(topic, after) => format!("stale {topic} {}ms", after.as_millis()),
        }
    }
}

/// The modes of a system.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Table {
    /// The modes, from the most capable to the safest.
    pub modes: Vec<Mode>,
    /// The one the system starts in.
    pub initial: String,
    /// Where any failure goes.
    pub safe: String,
    /// How long a change may take.
    pub within: Duration,
    /// How long after a mode is reached its rules wait before they act (D-121).
    pub settle: Duration,
    /// The rules, in their order.
    pub rules: Vec<Rule>,
    /// What a rule whose input cannot be read does (D-168).
    pub on_unknown: OnUnknown,
}

impl Table {
    /// The mode called `name`.
    pub fn mode(&self, name: &str) -> Option<&Mode> {
        self.modes.iter().find(|m| m.name == name)
    }

    /// Where a failed change to `name` goes: its fallback, or the safe mode.
    pub fn fallback_of(&self, name: &str) -> &str {
        self.mode(name).and_then(|m| m.fallback.as_deref()).unwrap_or(&self.safe)
    }

    /// Its place from the most capable (0): higher is safer.
    pub fn rank(&self, name: &str) -> Option<usize> {
        self.modes.iter().position(|m| m.name == name)
    }

    /// Every component some mode names, in the order they first appear.
    pub fn components(&self) -> Vec<String> {
        let mut out: Vec<String> = Vec::new();
        for mode in &self.modes {
            let named = mode.active.iter().chain(mode.parameters.iter().map(|(c, _, _)| c));
            for component in named {
                if !out.contains(component) {
                    out.push(component.clone());
                }
            }
        }
        out
    }

    /// As text, one line per fact.
    pub fn encode(&self) -> String {
        let mut w = Writer::new("modes", TABLE_VERSION);
        for mode in &self.modes {
            w.line(&["mode", &mode.name]);
            for component in &mode.active {
                w.line(&["active", &mode.name, component]);
            }
            for (component, name, value) in &mode.parameters {
                w.line(&["param", &mode.name, component, name, value]);
            }
            if let Some(fallback) = &mode.fallback {
                w.line(&["fallback", &mode.name, fallback]);
            }
        }
        w.line(&["initial", &self.initial]).line(&["safe", &self.safe]);
        w.line(&["within", &self.within.as_nanos().to_string()]);
        if !self.settle.is_zero() {
            w.line(&["settle", &self.settle.as_nanos().to_string()]);
        }
        if self.on_unknown != OnUnknown::Keep {
            w.line(&["on_unknown", self.on_unknown.word()]);
        }
        for rule in &self.rules {
            match &rule.when {
                Condition::Lost(component) => w.line(&["lost", component, &rule.go]),
                Condition::Stale(topic, after) => w.line(&["stale", topic, &after.as_nanos().to_string(), &rule.go]),
            };
        }
        w.finish()
    }

    /// Reads what [`Table::encode`] wrote, and checks it holds together: a line that does
    /// not read, or a table that does not, is an error that says why.
    pub fn decode(text: &str) -> Result<Table, String> {
        let (_, lines) = record::read(text, "modes", TABLE_VERSION).map_err(|e| e.where_why())?;
        let mut modes: Vec<Mode> = Vec::new();
        let (mut initial, mut safe, mut within, mut rules) = (None, None, WITHIN, Vec::new());
        let mut settle = Duration::ZERO;
        let mut on_unknown = OnUnknown::Keep;
        for line in &lines {
            let n = line.number;
            let bad = || format!("line {n}: '{}' is not a fact of a table of modes", line.fields.join(" "));
            let nanos = |s: &str| record::ns(s).map(Duration::from_nanos).map_err(|_| bad());
            let f: Vec<&str> = line.fields.iter().map(String::as_str).collect();
            match f.as_slice() {
                ["mode", name] => {
                    if modes.iter().any(|m| m.name == *name) {
                        return Err(format!("line {n}: mode '{name}' twice"));
                    }
                    modes.push(Mode { name: name.to_string(), ..Mode::default() });
                }
                ["active", mode, component] => {
                    named(&mut modes, mode).ok_or_else(bad)?.active.push(component.to_string())
                }
                ["param", mode, component, name, value] => named(&mut modes, mode).ok_or_else(bad)?.parameters.push((
                    component.to_string(),
                    name.to_string(),
                    value.to_string(),
                )),
                ["initial", mode] => initial = Some(mode.to_string()),
                ["safe", mode] => safe = Some(mode.to_string()),
                ["within", ns] => within = nanos(ns)?,
                ["settle", ns] => settle = nanos(ns)?,
                ["on_unknown", word] => on_unknown = OnUnknown::from_word(word).ok_or_else(bad)?,
                ["fallback", mode, to] => {
                    let mode = named(&mut modes, mode).ok_or_else(bad)?;
                    if mode.fallback.is_some() {
                        return Err(format!("line {n}: mode '{}' has two fallbacks", mode.name));
                    }
                    mode.fallback = Some(to.to_string());
                }
                ["lost", component, go] => {
                    rules.push(Rule { when: Condition::Lost(component.to_string()), go: go.to_string() })
                }
                ["stale", topic, ns, go] => {
                    rules.push(Rule { when: Condition::Stale(topic.to_string(), nanos(ns)?), go: go.to_string() })
                }
                _ => return Err(bad()),
            }
        }
        let first = modes.first().map(|m| m.name.clone());
        let last = modes.last().map(|m| m.name.clone());
        let table = Table {
            initial: initial.or(first).ok_or("a table of modes with no mode")?,
            safe: safe.or(last).unwrap_or_default(),
            within,
            settle,
            rules,
            modes,
            on_unknown,
        };
        table.holds()?;
        Ok(table)
    }

    /// Whether it holds together: modes that exist, rules only towards safer modes, a
    /// safe mode that is the safest, nothing named twice in a mode.
    pub fn holds(&self) -> Result<(), String> {
        let rank = |name: &str, what: &str| self.rank(name).ok_or_else(|| format!("{what}: no mode '{name}'"));
        rank(&self.initial, "initial")?;
        let safe = rank(&self.safe, "safe")?;
        if safe + 1 != self.modes.len() {
            return Err(format!(
                "safe: '{}' must be the last mode: the modes go from the most capable to the safest",
                self.safe
            ));
        }
        if self.within.is_zero() {
            return Err("within: a change of mode needs some time".into());
        }
        for mode in &self.modes {
            if let Some(twice) = mode.active.iter().enumerate().find(|(i, c)| mode.active[..*i].contains(c)) {
                return Err(format!("mode '{}': {} is active twice", mode.name, twice.1));
            }
            for (i, (component, name, _)) in mode.parameters.iter().enumerate() {
                if mode.parameters[..i].iter().any(|(c, p, _)| c == component && p == name) {
                    return Err(format!("mode '{}': {component} gets {name} twice", mode.name));
                }
            }
        }
        // A fallback is a safer mode: the chain of fallbacks ends in the safe mode, never in
        // a circle.
        for (i, mode) in self.modes.iter().enumerate() {
            if let Some(fallback) = &mode.fallback {
                let to = rank(fallback, &format!("mode '{}': fallback", mode.name))?;
                if to <= i {
                    return Err(format!(
                        "mode '{}': its fallback '{fallback}' is not a safer mode (the modes go from the most capable \
                         to the safest)",
                        mode.name
                    ));
                }
            }
        }
        for rule in &self.rules {
            let go = rank(&rule.go, &format!("rule {}", rule.describe()))?;
            if go == 0 {
                return Err(format!(
                    "rule {}: goes to '{}', the most capable mode: a rule only goes to a safer one",
                    rule.describe(),
                    rule.go
                ));
            }
        }
        Ok(())
    }

    /// What going from `from` to `to` takes: the components that stop being active
    /// (deactivated first, in the reverse of their order), the parameters `to` gives, and
    /// the components that become active (in their order). `None` if a mode does not exist.
    pub fn change(&self, from: Option<&str>, to: &str) -> Option<Change> {
        let to = self.mode(to)?;
        let before: &[String] = match from {
            Some(from) => &self.mode(from)?.active,
            None => &[],
        };
        let named = self.components();
        // From no mode (the start): whatever is named and not active in `to` goes too.
        let leaving: Vec<String> = match from {
            Some(_) => before.iter().rev().filter(|c| !to.active.contains(c)).cloned().collect(),
            None => named.iter().rev().filter(|c| !to.active.contains(c)).cloned().collect(),
        };
        let entering = to.active.iter().filter(|c| from.is_none() || !before.contains(c)).cloned().collect();
        Some(Change { leaving, parameters: to.parameters.clone(), entering })
    }
}

// The mode called `name`, to add to it.
fn named<'a>(modes: &'a mut [Mode], name: &str) -> Option<&'a mut Mode> {
    modes.iter_mut().find(|m| m.name == name)
}

/// The steps of a change of mode.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Change {
    /// Deactivated first, in this order.
    pub leaving: Vec<String>,
    /// Then set: component, name, value.
    pub parameters: Vec<(String, String, String)>,
    /// Then activated, in this order.
    pub entering: Vec<String>,
}

/// A change of mode asked of the daemon: its number (only grows), the mode, who asks.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Request {
    /// Its number: the daemon answers each once, and the highest wins.
    pub number: u64,
    /// The mode asked for.
    pub mode: String,
    /// Who asks: `crom mode set (user@host)`.
    pub by: String,
}

impl Request {
    /// As the file holds it.
    pub fn encode(&self) -> String {
        let mut w = Writer::new("mode-request", 1);
        w.line(&[self.number.to_string(), self.mode.clone(), self.by.clone()]);
        w.finish()
    }

    /// Reads what [`Request::encode`] wrote.
    pub fn decode(text: &str) -> Option<Request> {
        let (_, lines) = record::read(text, "mode-request", 1).ok()?;
        let line = lines.first()?;
        let number = line.field(0).ok()?.parse().ok()?;
        let mode = line.field(1).ok().filter(|m| !m.is_empty())?.to_string();
        Some(Request { number, mode, by: line.field(2).unwrap_or_default().to_string() })
    }
}

/// Where a change stands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Being made.
    Changing,
    /// Done: the mode asked for is the one there is.
    Reached,
    /// It failed: said why; the safe mode was asked for after it.
    Failed,
}

impl Phase {
    /// Its word.
    pub fn word(self) -> &'static str {
        match self {
            Phase::Changing => "changing",
            Phase::Reached => "reached",
            Phase::Failed => "failed",
        }
    }

    fn from_word(word: &str) -> Option<Phase> {
        [Phase::Changing, Phase::Reached, Phase::Failed].into_iter().find(|p| p.word() == word)
    }
}

/// Why a change did not reach the mode asked for (D-121).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModeHow {
    /// A component refused, failed or was not there.
    Failed,
    /// A component did not take its transition in time, and it was withdrawn: it will never
    /// happen (D-108).
    Withdrawn,
    /// A component took its transition and did not finish in time: it is still being made.
    InProgress,
    /// Another change was asked meanwhile.
    Superseded,
}

impl ModeHow {
    /// Its word.
    pub fn word(self) -> &'static str {
        match self {
            ModeHow::Failed => "failed",
            ModeHow::Withdrawn => "withdrawn",
            ModeHow::InProgress => "in_progress",
            ModeHow::Superseded => "superseded",
        }
    }

    fn from_word(word: &str) -> Option<ModeHow> {
        [ModeHow::Failed, ModeHow::Withdrawn, ModeHow::InProgress, ModeHow::Superseded]
            .into_iter()
            .find(|h| h.word() == word)
    }
}

/// What the daemon says of the modes (`.cromd.mode`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModeStatus {
    /// The number of the last request it took (0: none, the start).
    pub number: u64,
    /// The mode asked for.
    pub asked: String,
    /// The last mode reached whole, if any.
    pub reached: Option<String>,
    /// Where the change to `asked` stands.
    pub phase: Phase,
    /// Why it changed: `crom mode set (who)`, `rule lost /camera`, `start`.
    pub cause: String,
    /// What failed, or what is missing to be in `asked`: one line each.
    pub missing: Vec<String>,
    /// Why the change asked did not reach it, kept down the fallbacks (D-121).
    pub how: Option<ModeHow>,
    /// The rules whose input cannot be read now, each with why (D-168).
    pub unknown: Vec<String>,
}

/// The version of the text of the status of the modes (3: `unknown`, D-168).
const STATUS_VERSION: u32 = 3;

impl ModeStatus {
    /// As the file holds it.
    pub fn encode(&self) -> String {
        let mut w = Writer::new("mode-status", STATUS_VERSION);
        w.line(&["number", &self.number.to_string()])
            .line(&["asked", &self.asked])
            .line(&["reached", self.reached.as_deref().unwrap_or_default()])
            .line(&["phase", self.phase.word()])
            .line(&["cause", &self.cause]);
        for line in &self.missing {
            w.line(&["missing", line]);
        }
        if let Some(how) = self.how {
            w.line(&["how", how.word()]);
        }
        for line in &self.unknown {
            w.line(&["unknown", line]);
        }
        w.finish()
    }

    /// Reads what [`ModeStatus::encode`] wrote.
    pub fn decode(text: &str) -> Option<ModeStatus> {
        let mut status = ModeStatus {
            number: 0,
            asked: String::new(),
            reached: None,
            phase: Phase::Changing,
            cause: String::new(),
            missing: Vec::new(),
            how: None,
            unknown: Vec::new(),
        };
        let (_, lines) = record::read(text, "mode-status", STATUS_VERSION).ok()?;
        for line in &lines {
            let [key, value] = line.fields.as_slice() else { return None };
            let value = value.as_str();
            match key.as_str() {
                "number" => status.number = value.parse().ok()?,
                "asked" => status.asked = value.to_string(),
                "reached" => status.reached = Some(value.to_string()).filter(|v| !v.is_empty()),
                "phase" => status.phase = Phase::from_word(value)?,
                "cause" => status.cause = value.to_string(),
                "missing" => status.missing.push(value.to_string()),
                "how" => status.how = Some(ModeHow::from_word(value)?),
                "unknown" => status.unknown.push(value.to_string()),
                _ => return None,
            }
        }
        (!status.asked.is_empty()).then_some(status)
    }

    /// What the daemon of `domain` says, if it says anything.
    pub fn read(domain: &Domain) -> Option<ModeStatus> {
        ModeStatus::decode(&std::fs::read_to_string(domain.daemon_mode()).ok()?)
    }
}

/// A change of mode in the history (`crom mode log`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModeEvent {
    /// When, on the wall: nanoseconds since 1970.
    pub wall_ns: i64,
    /// When, on the clock of the domain.
    pub domain_ns: i64,
    /// From which mode (none at the start).
    pub from: Option<String>,
    /// To which.
    pub to: String,
    /// Why.
    pub cause: String,
    /// How it ended.
    pub phase: Phase,
    /// How long it took.
    pub took: Duration,
    /// What failed, and where each component stayed, if it failed.
    pub detail: Vec<String>,
}

impl ModeEvent {
    /// One line: fields apart by tabs, what failed apart by `; `.
    pub fn encode(&self) -> String {
        let mut fields = vec![
            self.wall_ns.to_string(),
            self.domain_ns.to_string(),
            self.from.clone().unwrap_or_else(|| "-".into()),
            self.to.clone(),
            self.cause.clone(),
            self.phase.word().to_string(),
            self.took.as_nanos().to_string(),
        ];
        // What failed: a field each, whole (D-118).
        fields.extend(self.detail.iter().cloned());
        let escaped: Vec<String> = fields.iter().map(|f| record::escape(f)).collect();
        escaped.join("\t") + "\n"
    }

    /// Reads one line [`ModeEvent::encode`] wrote.
    pub fn decode(line: &str) -> Option<ModeEvent> {
        let f: Vec<String> =
            line.trim_end_matches('\n').split('\t').map(record::unescape).collect::<Result<_, _>>().ok()?;
        let [wall, domain, from, to, cause, phase, took, detail @ ..] = f.as_slice() else { return None };
        Some(ModeEvent {
            wall_ns: wall.parse().ok()?,
            domain_ns: domain.parse().ok()?,
            from: Some(from.to_string()).filter(|f| f != "-"),
            to: to.to_string(),
            cause: cause.to_string(),
            phase: Phase::from_word(phase)?,
            took: Duration::from_nanos(took.parse().ok()?),
            detail: detail.iter().filter(|d| !d.is_empty()).cloned().collect(),
        })
    }
}

/// Asks the daemon of `domain` for mode `mode`, on behalf of `by`: the number of the
/// request, above every one asked and answered before (the highest wins). The daemon is
/// woken; how it went is in [`ModeStatus::read`] once its number reaches this one.
pub fn ask(domain: &Domain, mode: &str, by: &str) -> Result<u64, String> {
    // The number is taken and written under one lock: two asking at once get two numbers.
    let mut number = 0;
    crom_shm::files::update_atomic(&domain.daemon_mode_request(), crom_shm::files::Durable::No, |old| {
        let before = old.and_then(|b| Request::decode(&String::from_utf8_lossy(b)));
        let answered = ModeStatus::read(domain).map_or(0, |s| s.number);
        number = before.map_or(0, |r| r.number).max(answered) + 1;
        Request { number, mode: mode.to_string(), by: by.to_string() }.encode().into_bytes()
    })
    .map_err(|e| format!("cannot ask for the mode: {e}"))?;
    crate::daemon::tell(domain);
    Ok(number)
}

/// The modes of one machine as another sees them: its table, what its daemon says, and its
/// history if asked for.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Look {
    /// The machine.
    pub host: String,
    /// Its modes.
    pub table: Table,
    /// What its daemon says of them.
    pub status: Option<ModeStatus>,
    /// Its changes, oldest first (only when asked for).
    pub log: Vec<ModeEvent>,
}

impl Look {
    /// What `domain`, the domain of machine `host`, has; `None` without modes.
    pub fn here(domain: &Domain, host: &str, log: bool) -> Option<Look> {
        let table = Table::read(domain).ok().flatten()?;
        let log = if log { history(domain) } else { Vec::new() };
        Some(Look { host: host.to_string(), table, status: ModeStatus::read(domain), log })
    }

    /// As it travels: `machine\t<host>`, then each line of the table after `T\t`, of the
    /// status after `S\t`, of the history after `L\t`.
    pub fn encode(&self) -> String {
        let mut out = format!("machine\t{}\n", self.host);
        let mut add = |tag: &str, text: &str| {
            for line in text.lines() {
                out.push_str(&format!("{tag}\t{line}\n"));
            }
        };
        add("T", &self.table.encode());
        if let Some(s) = &self.status {
            add("S", &s.encode());
        }
        for e in &self.log {
            add("L", &e.encode());
        }
        out
    }

    /// What [`Look::encode`] wrote, one or several after each other; those that do not read
    /// are left out.
    pub fn decode_all(text: &str) -> Vec<Look> {
        let mut out = Vec::new();
        let mut block: Option<(String, String, String, Vec<ModeEvent>)> = None;
        let finish = |block: Option<(String, String, String, Vec<ModeEvent>)>, out: &mut Vec<Look>| {
            if let Some((host, table, status, log)) = block {
                if let Ok(table) = Table::decode(&table) {
                    out.push(Look { host, table, status: ModeStatus::decode(&status), log });
                }
            }
        };
        for line in text.lines() {
            let Some((tag, rest)) = line.split_once('\t') else { continue };
            match (tag, block.as_mut()) {
                ("machine", _) => {
                    finish(block.take(), &mut out);
                    block = Some((rest.to_string(), String::new(), String::new(), Vec::new()));
                }
                ("T", Some(b)) => {
                    b.1.push_str(rest);
                    b.1.push('\n');
                }
                ("S", Some(b)) => {
                    b.2.push_str(rest);
                    b.2.push('\n');
                }
                ("L", Some(b)) => b.3.extend(ModeEvent::decode(rest)),
                _ => {}
            }
        }
        finish(block, &mut out);
        out
    }
}

/// How a change asked by a program ended.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ModeOutcome {
    /// The mode asked for is the one there is.
    Reached,
    /// It is not: the mode it is in (if any) and why.
    NotReached {
        /// Where it is now (a fallback or the safe mode, after a failure), if anywhere.
        now: Option<String>,
        /// Why: what failed, or that another change was asked meanwhile.
        why: String,
        /// What kind of reason it is: withdrawn (never happens) or in progress when time
        /// ran out, a failure, or another change.
        how: ModeHow,
    },
}

/// How a change asked as `number` for `mode` ended, by what the daemon says; `None`
/// while it is being made.
pub fn outcome(status: Option<&ModeStatus>, mode: &str, number: u64) -> Option<ModeOutcome> {
    let status = status.filter(|s| s.number >= number)?;
    if status.number > number {
        return Some(ModeOutcome::NotReached {
            now: status.reached.clone(),
            why: format!("another change was asked meanwhile (to {})", status.asked),
            how: ModeHow::Superseded,
        });
    }
    let how = status.how.unwrap_or(ModeHow::Failed);
    match status.phase {
        Phase::Reached if status.asked == mode => Some(ModeOutcome::Reached),
        // It failed, and a fallback or the safe mode was reached instead.
        Phase::Reached => {
            Some(ModeOutcome::NotReached { now: Some(status.asked.clone()), why: status.cause.clone(), how })
        }
        Phase::Failed => {
            let mut why = status.cause.clone();
            for line in &status.missing {
                why.push_str("; ");
                why.push_str(line);
            }
            Some(ModeOutcome::NotReached { now: status.reached.clone(), why, how })
        }
        Phase::Changing => None,
    }
}

/// The modes of the system, for a program that manages them (D-105): see them, follow
/// them, change them; of this machine, or of another through the daemons. Made with
/// [`crate::Component::modes`], before the component runs.
///
/// Inside a step nothing waits: [`Modes::set`] leaves the request to a thread of its own,
/// born with this handle (out of any step, with ordinary scheduling), which sends it and
/// brings back how it went; [`ModeRequest::outcome`] reads what it brought. Outside a step,
/// [`ModeRequest::wait`] waits for it. The other calls ask the daemon or read the domain:
/// outside a step, or in one that may wait.
pub struct Modes {
    shared: Holder,
    machine: Option<String>,
}

// What keeps the thread: it leaves with the last handle or request that holds it.
struct Holder(std::sync::Arc<Shared>);

impl Holder {
    fn new(shared: &std::sync::Arc<Shared>) -> Holder {
        shared.holders.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        Holder(shared.clone())
    }
}

impl std::ops::Deref for Holder {
    type Target = Shared;
    fn deref(&self) -> &Shared {
        &self.0
    }
}

impl Drop for Holder {
    fn drop(&mut self) {
        if self.0.holders.fetch_sub(1, std::sync::atomic::Ordering::SeqCst) == 1 {
            self.0.work.lock().unwrap_or_else(|e| e.into_inner()).stop = true;
            self.0.woken.notify_all();
        }
    }
}

struct Shared {
    domain: Domain,
    by: String,
    holders: std::sync::atomic::AtomicUsize,
    work: std::sync::Mutex<Work>,
    woken: std::sync::Condvar,
}

impl Work {
    // Whether a held request was sent and has not ended.
    fn following(&self) -> bool {
        self.sent.values().any(|s| s.followed && s.at.is_some() && s.outcome.is_none() && s.failed.is_none())
    }
}

#[derive(Default)]
struct Work {
    // Requests to send: their key, machine, mode and who asks (with the reason, if given).
    to_send: Vec<(u64, Option<String>, String, String)>,
    // What each request is: sent (its machine and number), and how it ended.
    sent: std::collections::BTreeMap<u64, Sent>,
    next: u64,
    stop: bool,
}

#[derive(Clone, Default)]
struct Sent {
    // Its request is still held: someone may ask how it ended.
    followed: bool,
    at: Option<(String, u64)>,
    mode: String,
    outcome: Option<ModeOutcome>,
    failed: Option<String>,
}

impl Modes {
    pub(crate) fn new(domain: Domain, by: String) -> Result<Modes, crate::Error> {
        let shared = std::sync::Arc::new(Shared {
            domain,
            by,
            holders: std::sync::atomic::AtomicUsize::new(0),
            work: std::sync::Mutex::new(Work::default()),
            woken: std::sync::Condvar::new(),
        });
        let worker = shared.clone();
        std::thread::Builder::new().name("crom-modes".into()).spawn(move || worker.run()).map_err(crate::Error::Io)?;
        Ok(Modes { shared: Holder::new(&shared), machine: None })
    }

    /// For a tool that is not a component (a console, a script; D-149): the modes of
    /// `domain`, asked in the name of this program's actor ([`crate::audit::actor`]), or of
    /// this process if it has none.
    pub fn of_domain(domain: &Domain) -> Result<Modes, crate::Error> {
        Modes::new(domain.clone(), crate::audit::actor().unwrap_or_else(crate::audit::this_process))
    }

    /// The same, for the modes of `machine`.
    pub fn on(&self, machine: &str) -> Modes {
        Modes { shared: Holder::new(&self.shared.0), machine: Some(machine.to_string()) }
    }

    fn look(&self, log: bool) -> Result<Look, crate::Error> {
        look(&self.shared.domain, self.machine.as_deref(), log)
    }

    /// The modes, from the most capable to the safest.
    pub fn names(&self) -> Result<Vec<String>, crate::Error> {
        Ok(self.look(false)?.table.modes.into_iter().map(|m| m.name).collect())
    }

    /// The mode reached last, if any.
    pub fn current(&self) -> Result<Option<String>, crate::Error> {
        Ok(self.look(false)?.status.and_then(|s| s.reached))
    }

    /// What the daemon says: the mode asked for, the one reached, where the change stands,
    /// why, and what is missing.
    pub fn status(&self) -> Result<Option<ModeStatus>, crate::Error> {
        Ok(self.look(false)?.status)
    }

    /// The last `n` changes, oldest first.
    pub fn history(&self, n: usize) -> Result<Vec<ModeEvent>, crate::Error> {
        let log = self.look(true)?.log;
        Ok(log[log.len().saturating_sub(n)..].to_vec())
    }

    /// Asks for `mode`, without waiting (also inside a step): the request, to follow.
    pub fn set(&self, mode: &str) -> ModeRequest {
        self.set_because(mode, "")
    }

    /// The same, saying why (D-121): the reason goes with who asks into the cause of the
    /// change, `crom mode log` and the history, to link it with the records of whoever
    /// decided it. At most [`MAX_REASON`] bytes; longer, the request fails and says so.
    pub fn set_because(&self, mode: &str, reason: &str) -> ModeRequest {
        let mut work = self.shared.work.lock().unwrap_or_else(|e| e.into_inner());
        work.next += 1;
        let key = work.next;
        let mut sent = Sent { followed: true, mode: mode.to_string(), ..Sent::default() };
        if reason.len() > MAX_REASON {
            sent.failed = Some(format!("the reason is {} bytes, longer than {MAX_REASON}", reason.len()));
        } else {
            work.to_send.push((key, self.machine.clone(), mode.to_string(), with_reason(&self.shared.by, reason)));
        }
        work.sent.insert(key, sent);
        drop(work);
        self.shared.woken.notify_all();
        ModeRequest { shared: Holder::new(&self.shared.0), key }
    }
}

// The modes of `machine`, or of this machine if it has them, or of the only one that has.
fn look(domain: &Domain, machine: Option<&str>, log: bool) -> Result<Look, crate::Error> {
    let fail = |why: String| crate::Error::Mode(why);
    if machine.is_none() {
        let host = crate::remote::machine_label(None);
        if let Some(here) = Look::here(domain, &host, log) {
            return Ok(here);
        }
    }
    let mut found = crate::remote::modes(domain, machine, log).map_err(fail)?;
    match found.len() {
        0 => Err(fail(match machine {
            Some(m) => format!("{m} has no modes"),
            None => "no machine of the domain has modes".into(),
        })),
        1 => Ok(found.remove(0)),
        _ => {
            let hosts: Vec<&str> = found.iter().map(|l| l.host.as_str()).collect();
            Err(fail(format!("several machines have modes ({}): say which with on()", hosts.join(", "))))
        }
    }
}

impl Shared {
    // Sends what is asked and follows it until it ends; asleep when there is nothing.
    fn run(&self) {
        // Out of any real-time priority or tied processor of whoever made it.
        let _ = crom_shm::rt::ordinary();
        let mut work = self.work.lock().unwrap_or_else(|e| e.into_inner());
        loop {
            if work.stop {
                return;
            }
            if work.to_send.is_empty() && !work.following() {
                work = self.woken.wait(work).unwrap_or_else(|e| e.into_inner());
                continue;
            }
            let to_send = std::mem::take(&mut work.to_send);
            let pending: Vec<(u64, String, u64, String)> = work
                .sent
                .iter()
                .filter(|(_, s)| s.followed && s.outcome.is_none() && s.failed.is_none())
                .filter_map(|(k, s)| s.at.clone().map(|(h, n)| (*k, h, n, s.mode.clone())))
                .collect();
            drop(work);
            let mut sent = Vec::new();
            for (key, machine, mode, by) in to_send {
                sent.push((key, send(&self.domain, machine.as_deref(), &mode, &by)));
            }
            let mut ended = Vec::new();
            let mut gone = Vec::new();
            let here = crate::remote::machine_label(None);
            for (key, host, number, mode) in pending {
                let status = self.status_of(&host);
                let done = outcome(status.as_ref(), &mode, number);
                // Its daemon went away before it answered: it never will (Aud-9).
                if done.is_none() && host == here && !daemon_here(&self.domain) {
                    gone.push(key);
                }
                ended.push((key, done));
            }
            work = self.work.lock().unwrap_or_else(|e| e.into_inner());
            for (key, result) in sent {
                if let Some(s) = work.sent.get_mut(&key) {
                    match result {
                        Ok(at) => s.at = Some(at),
                        Err(why) => s.failed = Some(why),
                    }
                }
            }
            for (key, done) in ended {
                if let (Some(s), Some(done)) = (work.sent.get_mut(&key), done) {
                    s.outcome = Some(done);
                }
            }
            for key in gone {
                if let Some(s) = work.sent.get_mut(&key) {
                    s.failed = Some(NO_DAEMON.to_string());
                }
            }
            // Requests let go of are kept only until they are sent.
            let sending: std::collections::BTreeSet<u64> = work.to_send.iter().map(|(k, ..)| *k).collect();
            work.sent.retain(|k, s| s.followed || sending.contains(k));
            // Followed every 50 ms until it ends: a change takes what its mode says.
            if work.following() && work.to_send.is_empty() {
                work = self.woken.wait_timeout(work, Duration::from_millis(50)).unwrap_or_else(|e| e.into_inner()).0;
            }
        }
    }

    fn status_of(&self, host: &str) -> Option<ModeStatus> {
        look_of(&self.domain, host)?.status
    }
}

/// The longest reason a change of mode may give, in bytes.
pub const MAX_REASON: usize = 256;

/// Who asks for a change, with the reason if one is given: `crom mode set (me@pc): why`.
pub fn with_reason(by: &str, reason: &str) -> String {
    if reason.is_empty() {
        by.to_string()
    } else {
        format!("{by}: {reason}")
    }
}

/// Asks for `mode` on behalf of `by`: here if this machine has the modes and none other is
/// named, else through the daemons. The machine that took it and the number of the request.
/// Refused at once without such a mode. Here, a request waits for a daemon to take it: one
/// that starts later does.
pub fn send(domain: &Domain, machine: Option<&str>, mode: &str, by: &str) -> Result<(String, u64), String> {
    let host = crate::remote::machine_label(None);
    let here = Table::read(domain).ok().flatten();
    match (machine, here) {
        (None, Some(table)) | (Some(_), Some(table)) if machine.map_or(true, |m| m == host) => {
            if table.mode(mode).is_none() {
                let names: Vec<&str> = table.modes.iter().map(|m| m.name.as_str()).collect();
                return Err(format!("no mode '{mode}' (there are: {})", names.join(", ")));
            }
            // Nobody would take it: said now, not by a wait that never ends (Aud-9).
            if !daemon_here(domain) {
                return Err(NO_DAEMON.to_string());
            }
            ask(domain, mode, by).map(|n| (host, n))
        }
        _ => crate::remote::mode_set(domain, machine, mode, by),
    }
}

// What a request is told when the daemon of its machine, which keeps the modes, is not there.
const NO_DAEMON: &str = "no daemon to take it: the modes are kept by cromd, which is not running";

// Whether the daemon of `domain` runs on this machine (it holds its lock).
fn daemon_here(domain: &Domain) -> bool {
    crom_shm::FileLock::is_held(&domain.daemon_lock()).unwrap_or(false)
}

/// The modes of machine `host` as its daemon says them: read here if it is this machine.
pub fn look_of(domain: &Domain, host: &str) -> Option<Look> {
    if host == crate::remote::machine_label(None) {
        if let Some(here) = Look::here(domain, host, false) {
            return Some(here);
        }
    }
    crate::remote::modes(domain, Some(host), false).ok()?.into_iter().next()
}

/// Asks for `mode` and waits for how it ends (outside a step): the machine that took it and
/// how it went. Waits at most `timeout`, or what its modes allow a change and a little more.
/// The one way to change and wait: programs and `crom mode set` alike.
pub fn set_and_wait(
    domain: &Domain,
    machine: Option<&str>,
    mode: &str,
    by: &str,
    timeout: Option<Duration>,
) -> Result<(String, ModeOutcome), String> {
    let (host, number) = send(domain, machine, mode, by)?;
    let here = host == crate::remote::machine_label(None);
    let start = std::time::Instant::now();
    loop {
        let look = look_of(domain, &host);
        if let Some(done) = outcome(look.as_ref().and_then(|l| l.status.as_ref()), mode, number) {
            return Ok((host, done));
        }
        let patience = timeout.unwrap_or_else(|| {
            look.as_ref().map_or(Duration::from_secs(2), |l| l.table.within) + Duration::from_secs(3)
        });
        if start.elapsed() >= patience {
            return Err(format!("{mode}: not reached in {} ms", patience.as_millis()));
        }
        if here && !daemon_here(domain) {
            return Err(format!("{mode}: {NO_DAEMON}"));
        }
        std::thread::sleep(Duration::from_millis(if here { 20 } else { 100 }));
    }
}

impl ModeOutcome {
    /// In words, for `mode`: `reached`, or where it is and why not.
    pub fn text(&self, mode: &str) -> String {
        match self {
            ModeOutcome::Reached => format!("{mode}: reached"),
            ModeOutcome::NotReached { now: Some(now), why, .. } => format!("{mode}: not reached: in {now} ({why})"),
            ModeOutcome::NotReached { now: None, why, .. } => format!("{mode}: not reached ({why})"),
        }
    }
}

/// A change of mode asked by a program, to follow. Letting it go does not withdraw it: it is
/// still sent, and nobody follows how it ends.
pub struct ModeRequest {
    shared: Holder,
    key: u64,
}

impl Drop for ModeRequest {
    fn drop(&mut self) {
        let mut work = self.shared.work.lock().unwrap_or_else(|e| e.into_inner());
        let sending = work.to_send.iter().any(|(k, ..)| *k == self.key);
        // Still to send: kept, with it, until it is sent.
        if sending {
            work.sent.entry(self.key).and_modify(|s| s.followed = false);
        } else {
            work.sent.remove(&self.key);
        }
    }
}

impl ModeRequest {
    /// How it ended, if it did; never waits (also inside a step). An error if it could
    /// not even be asked (no modes, no such mode, no daemon to take it).
    pub fn outcome(&self) -> Result<Option<ModeOutcome>, crate::Error> {
        let work = self.shared.work.lock().unwrap_or_else(|e| e.into_inner());
        let s = work.sent.get(&self.key).cloned().unwrap_or_default();
        match s.failed {
            Some(why) => Err(crate::Error::Mode(why)),
            None => Ok(s.outcome),
        }
    }

    /// Waits at most `timeout` for how it ended: outside a step.
    pub fn wait(&self, timeout: Duration) -> Result<ModeOutcome, crate::Error> {
        let until = std::time::Instant::now() + timeout;
        loop {
            if let Some(done) = self.outcome()? {
                return Ok(done);
            }
            if std::time::Instant::now() >= until {
                return Err(crate::Error::Mode(format!("no answer in {} ms", timeout.as_millis())));
            }
            std::thread::sleep(Duration::from_millis(10));
        }
    }
}

/// The version of the text of a table of modes (D-118).
pub const TABLE_VERSION: u32 = 3;

/// How many changes the history keeps.
pub const LOG_KEPT: usize = 1000;

/// Adds `event` to the history of `domain`, which keeps the last [`LOG_KEPT`].
pub fn log(domain: &Domain, event: &ModeEvent) -> std::io::Result<()> {
    domain.ensure_private().map_err(std::io::Error::other)?;
    crom_shm::files::Journal::new(domain.modes_log(), LOG_KEPT).add(event.encode().trim_end_matches('\n'))
}

/// The history of `domain`, oldest first (lines that do not read are left out).
pub fn history(domain: &Domain) -> Vec<ModeEvent> {
    let text = std::fs::read_to_string(domain.modes_log()).unwrap_or_default();
    text.lines().filter_map(ModeEvent::decode).collect()
}

impl crom_core::table::DomainTable for Table {
    const KIND: &'static str = "modes";
    fn path(domain: &Domain) -> PathBuf {
        domain.modes_table()
    }
    fn encode(&self) -> String {
        Table::encode(self)
    }
    fn decode(text: &str) -> Result<Self, String> {
        Table::decode(text)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn table() -> Table {
        Table {
            modes: vec![
                Mode {
                    name: "nominal".into(),
                    active: vec!["/camera".into(), "/lidar".into(), "/pilot".into()],
                    parameters: vec![("/pilot".into(), "max_speed".into(), "1.0".into())],
                    fallback: Some("degraded".into()),
                },
                Mode {
                    name: "degraded".into(),
                    active: vec!["/lidar".into(), "/pilot".into()],
                    parameters: vec![("/pilot".into(), "max_speed".into(), "0.3".into())],
                    fallback: None,
                },
                Mode {
                    name: "safe_stop".into(),
                    active: vec!["/lidar".into(), "/stopper".into()],
                    parameters: vec![],
                    fallback: None,
                },
            ],
            initial: "nominal".into(),
            safe: "safe_stop".into(),
            within: Duration::from_millis(500),
            settle: Duration::ZERO,
            rules: vec![
                Rule { when: Condition::Lost("/camera".into()), go: "degraded".into() },
                Rule { when: Condition::Stale("/scan".into(), Duration::from_millis(300)), go: "safe_stop".into() },
            ],
            on_unknown: OnUnknown::Keep,
        }
    }

    #[test]
    fn a_table_reads_back_what_it_wrote() {
        let t = table();
        assert_eq!(Table::decode(&t.encode()).unwrap(), t);
        assert_eq!(t.rules[1].describe(), "stale /scan 300ms");
        assert_eq!(t.components(), ["/camera", "/lidar", "/pilot", "/stopper"]);
        // Says what it is and in which version (D-118).
        assert!(t.encode().starts_with(&format!("crom-modes\t{TABLE_VERSION}\n")));
        // What an unknown input does (D-168): kept unless the table says act.
        assert!(!t.encode().contains("on_unknown"));
        let acting = Table { on_unknown: OnUnknown::Act, ..t };
        assert!(acting.encode().contains("on_unknown\tact\n"));
        assert_eq!(Table::decode(&acting.encode()).unwrap(), acting);
        assert_eq!(Table::decode("mode\ta\non_unknown\tkeep\n").unwrap().on_unknown, OnUnknown::Keep);
        assert!(Table::decode("mode\ta\non_unknown\tmaybe\n").unwrap_err().contains("not a fact"));
    }

    // Any value of a parameter goes through whole: a tab or a line break in it once broke
    // the table, and the daemon refused it all (D-118).
    #[test]
    fn a_parameter_with_tabs_and_line_breaks_goes_through_whole() {
        let mut t = table();
        let odd = "a\tb\nc\\d \\t";
        t.modes[0].parameters.push(("/pilot".into(), "text".into(), odd.into()));
        let back = Table::decode(&t.encode()).unwrap();
        assert_eq!(back.modes[0].parameters.last().unwrap().2, odd);
        assert_eq!(back, t);
        // A table of another version of CROM says so.
        let e = Table::decode(&t.encode().replacen(&format!("\t{TABLE_VERSION}\n"), "\t99\n", 1)).unwrap_err();
        assert!(e.contains("another version of CROM"), "{e}");
    }

    #[test]
    fn initial_and_safe_are_the_first_and_the_last_unless_said() {
        let t = Table::decode("mode\ta\nmode\tb\nactive\tb\t/x\n").unwrap();
        assert_eq!((t.initial.as_str(), t.safe.as_str(), t.within), ("a", "b", WITHIN));
    }

    // Verifies SR-34, CK-69.
    #[test]
    fn a_table_that_does_not_hold_together_says_why() {
        let bad = |text: &str, says: &str| {
            let e = Table::decode(text).unwrap_err();
            assert!(e.contains(says), "{text:?}: {e}");
        };
        bad("", "no mode");
        bad("mode\ta\nmode\ta\n", "twice");
        bad("mode\ta\nactive\tb\t/x\n", "not a fact");
        bad("mode\ta\nmode\tb\nsafe\ta\n", "must be the last mode");
        bad("mode\ta\nmode\tb\ninitial\tc\n", "initial: no mode 'c'");
        bad("mode\ta\nmode\tb\nlost\t/x\ta\n", "only goes to a safer one");
        bad("mode\ta\nmode\tb\nlost\t/x\tz\n", "no mode 'z'");
        bad("mode\ta\nactive\ta\t/x\nactive\ta\t/x\n", "/x is active twice");
        bad("mode\ta\nparam\ta\t/x\tp\t1\nparam\ta\t/x\tp\t2\n", "gets p twice");
        bad("mode\ta\nwithin\t0\n", "needs some time");
        bad("mode\ta\nwithin\tsoon\n", "not a fact");
        bad("mode\ta\nwhat\n", "not a fact");
        // A fallback is a safer mode that exists, and one per mode (D-121).
        bad("mode\ta\nmode\tb\nfallback\tb\ta\n", "is not a safer mode");
        bad("mode\ta\nmode\tb\nfallback\ta\ta\n", "is not a safer mode");
        bad("mode\ta\nmode\tb\nfallback\ta\tz\n", "fallback: no mode 'z'");
        bad("mode\ta\nmode\tb\nmode\tc\nfallback\ta\tb\nfallback\ta\tc\n", "two fallbacks");
        bad("mode\ta\nfallback\tz\ta\n", "not a fact");
        bad("mode\ta\nsettle\tsoon\n", "not a fact");
        // Two parameters of one component, and the same one for two: fine.
        assert!(Table::decode("mode\ta\nmode\tb\nparam\ta\t/x\tp\t1\nparam\ta\t/x\tq\t2\nparam\ta\t/y\tp\t3\n").is_ok());
    }

    // What does not read is left out, never half taken: a status with a line of more or
    // fewer fields, a picture of machines with a line that is not tagged.
    // Verifies SR-34.
    #[test]
    fn a_status_or_a_picture_that_does_not_read_is_left_out() {
        assert_eq!(ModeStatus::decode("crom-mode-status\t1\nnumber\t3\textra\n"), None);
        assert_eq!(ModeStatus::decode("crom-mode-status\t1\nnumber\n"), None);
        assert!(Look::decode_all("not tagged\nneither\n").is_empty());
    }

    // Where a failed change goes (D-121): its fallback, or the safe mode; and the time the
    // rules wait after a change, kept.
    // Verifies SR-34.
    #[test]
    fn a_failed_change_goes_to_the_fallback_or_to_the_safe_mode() {
        let mut t = table();
        assert_eq!(t.fallback_of("nominal"), "degraded");
        assert_eq!(t.fallback_of("degraded"), "safe_stop");
        assert_eq!(t.fallback_of("safe_stop"), "safe_stop");
        assert_eq!(t.fallback_of("flying"), "safe_stop");
        t.settle = Duration::from_millis(250);
        let back = Table::decode(&t.encode()).unwrap();
        assert_eq!(back, t);
        assert_eq!(back.settle, Duration::from_millis(250));
        // A table of version 1, before them, reads: no fallbacks, no settling.
        let old = "crom-modes\t1\nmode\ta\nmode\tb\n";
        let t = Table::decode(old).unwrap();
        assert_eq!((t.fallback_of("a"), t.settle), ("b", Duration::ZERO));
    }

    // Verifies SR-34.
    #[test]
    fn a_change_deactivates_first_in_reverse_and_activates_in_order() {
        let t = table();
        let c = t.change(Some("nominal"), "safe_stop").unwrap();
        assert_eq!(c.leaving, ["/pilot", "/camera"]);
        assert_eq!(c.entering, ["/stopper"]);
        assert!(c.parameters.is_empty());
        let c = t.change(Some("nominal"), "degraded").unwrap();
        assert_eq!((c.leaving.as_slice(), c.entering.len()), (&["/camera".to_string()][..], 0));
        assert_eq!(c.parameters, [("/pilot".to_string(), "max_speed".to_string(), "0.3".to_string())]);
        // At the start everything the modes name is set as the mode says.
        let c = t.change(None, "degraded").unwrap();
        assert_eq!(c.leaving, ["/stopper", "/camera"]);
        assert_eq!(c.entering, ["/lidar", "/pilot"]);
        // To the same mode: only its parameters again.
        let c = t.change(Some("degraded"), "degraded").unwrap();
        assert!(c.leaving.is_empty() && c.entering.is_empty() && c.parameters.len() == 1);
        assert!(t.change(Some("nominal"), "flying").is_none());
        assert!(t.change(Some("flying"), "nominal").is_none());
    }

    #[test]
    fn a_request_a_status_and_an_event_read_back() {
        let r = Request { number: 7, mode: "degraded".into(), by: "crom mode set (ana@pc)".into() };
        assert_eq!(Request::decode(&r.encode()), Some(r));
        assert_eq!(Request::decode("x\tm\n"), None);
        assert_eq!(Request::decode("3\t\n"), None);
        let s = ModeStatus {
            number: 3,
            asked: "nominal".into(),
            reached: Some("degraded".into()),
            phase: Phase::Failed,
            cause: "crom mode set\t(x)".into(),
            missing: vec!["/camera: activate refused".into(), "/pilot: inactive".into()],
            how: Some(ModeHow::Withdrawn),
            unknown: vec!["rule stale /scan 300ms: the board of the components cannot be read".into()],
        };
        // Whole, tabs and all (D-118): it was cut before.
        assert_eq!(ModeStatus::decode(&s.encode()), Some(s.clone()));
        // Each reason by its word; a status of version 1 has none.
        for how in [ModeHow::Failed, ModeHow::Withdrawn, ModeHow::InProgress, ModeHow::Superseded] {
            let s = ModeStatus { how: Some(how), ..s.clone() };
            assert_eq!(ModeStatus::decode(&s.encode()).unwrap().how, Some(how));
        }
        let old = ModeStatus::decode("crom-mode-status\t1\nnumber\t1\nasked\tm\nphase\treached\n").unwrap();
        assert_eq!(old.how, None);
        assert_eq!(ModeStatus::decode("asked\tm\nhow\tmaybe\n"), None);
        assert_eq!(ModeStatus::decode("asked\tm\nphase\tlost\n"), None);
        assert_eq!(ModeStatus::decode("number\t1\n"), None);
        let e = ModeEvent {
            wall_ns: 1,
            domain_ns: 2,
            from: None,
            to: "nominal".into(),
            cause: "start".into(),
            phase: Phase::Reached,
            took: Duration::from_millis(12),
            detail: vec![],
        };
        assert_eq!(ModeEvent::decode(&e.encode()), Some(e.clone()));
        let e =
            ModeEvent { from: Some("a".into()), phase: Phase::Failed, detail: vec!["x; y".into(), "z".into()], ..e };
        let back = ModeEvent::decode(&e.encode()).unwrap();
        assert_eq!(back.detail, ["x; y", "z"], "each detail whole");
        assert_eq!(ModeEvent::decode("1\t2\n"), None);
    }

    // How a request ended, as a program is told (D-121): reached; in a fallback because a
    // transition was withdrawn or is in progress; failed; or another change came.
    #[test]
    fn a_request_is_told_what_kind_of_reason_kept_it_from_its_mode() {
        let status = |number, asked: &str, phase, how| ModeStatus {
            number,
            asked: asked.into(),
            reached: Some("degraded".into()),
            phase,
            cause: "failed going to nominal: /camera did not take activate in time".into(),
            missing: vec![],
            how,
            unknown: Vec::new(),
        };
        assert_eq!(
            outcome(Some(&status(3, "nominal", Phase::Reached, None)), "nominal", 3),
            Some(ModeOutcome::Reached)
        );
        assert_eq!(outcome(Some(&status(3, "nominal", Phase::Changing, None)), "nominal", 3), None);
        assert_eq!(outcome(Some(&status(2, "nominal", Phase::Reached, None)), "nominal", 3), None, "not taken yet");
        let ended = |s: ModeStatus| match outcome(Some(&s), "nominal", 3) {
            Some(ModeOutcome::NotReached { now, how, .. }) => (now, how),
            other => panic!("{other:?}"),
        };
        let in_degraded = Some("degraded".to_string());
        assert_eq!(
            ended(status(3, "degraded", Phase::Reached, Some(ModeHow::Withdrawn))),
            (in_degraded.clone(), ModeHow::Withdrawn)
        );
        assert_eq!(
            ended(status(3, "degraded", Phase::Reached, Some(ModeHow::InProgress))),
            (in_degraded.clone(), ModeHow::InProgress)
        );
        assert_eq!(ended(status(3, "nominal", Phase::Failed, None)), (in_degraded.clone(), ModeHow::Failed));
        assert_eq!(ended(status(4, "degraded", Phase::Reached, None)), (in_degraded, ModeHow::Superseded));
    }

    // A reason goes with who asks; one too long fails the request at once (D-121).
    #[test]
    #[cfg_attr(miri, ignore = "leaves a helper thread running when it ends, which Miri reports")]
    fn a_reason_goes_with_who_asks_and_one_too_long_is_refused() {
        assert_eq!(with_reason("crom mode set (me@pc)", ""), "crom mode set (me@pc)");
        assert_eq!(with_reason("planner", "camera lost"), "planner: camera lost");
        let dir = std::env::temp_dir().join(format!("crom-modes-reason-{}", std::process::id()));
        let modes = Modes::new(Domain::with_dir(9, &dir).unwrap(), "test".into()).unwrap();
        let request = modes.set_because("safe", &"x".repeat(MAX_REASON + 1));
        let e = request.outcome().unwrap_err().to_string();
        assert!(e.contains("longer than 256"), "{e}");
        drop((request, modes));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    #[cfg_attr(miri, ignore = "calls fcntl in a way Miri does not emulate")]
    fn the_history_keeps_the_last_changes() {
        let dir = std::env::temp_dir().join(format!("crom-modes-log-{}", std::process::id()));
        let domain = Domain::with_dir(9, &dir).unwrap();
        let event = |n: i64| ModeEvent {
            wall_ns: n,
            domain_ns: n,
            from: None,
            to: "m".into(),
            cause: "c".into(),
            phase: Phase::Reached,
            took: Duration::ZERO,
            detail: vec![],
        };
        for n in 0..(LOG_KEPT as i64 + LOG_KEPT as i64 / 10 + 5) {
            log(&domain, &event(n)).unwrap();
        }
        let h = history(&domain);
        assert!(h.len() <= LOG_KEPT + LOG_KEPT / 10 && h.len() >= LOG_KEPT, "{}", h.len());
        assert_eq!(h.last().unwrap().wall_ns, LOG_KEPT as i64 + LOG_KEPT as i64 / 10 + 4);
        // Oldest first, in order, none lost in between.
        assert!(h.windows(2).all(|w| w[1].wall_ns == w[0].wall_ns + 1));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn what_a_machine_has_travels_whole() {
        let t = table();
        let status = ModeStatus {
            number: 2,
            asked: "degraded".into(),
            reached: Some("degraded".into()),
            phase: Phase::Reached,
            cause: "rule lost /camera: its process is gone".into(),
            missing: vec![],
            how: None,
            unknown: Vec::new(),
        };
        let event = ModeEvent {
            wall_ns: 5,
            domain_ns: 6,
            from: Some("nominal".into()),
            to: "degraded".into(),
            cause: "c".into(),
            phase: Phase::Reached,
            took: Duration::from_millis(3),
            detail: vec![],
        };
        let robot = Look { host: "robot".into(), table: t.clone(), status: Some(status), log: vec![event] };
        let laptop = Look { host: "laptop".into(), table: t, status: None, log: vec![] };
        let text = format!("{}{}", robot.encode(), laptop.encode());
        assert_eq!(Look::decode_all(&text), [robot, laptop]);
        assert!(Look::decode_all("").is_empty());
        assert!(Look::decode_all("machine\tx\nT\tbroken\n").is_empty());
    }

    // A program that asks for modes all its life keeps nothing of the requests it no longer
    // follows. Found writing the dynamics of the stress bench (D-164): `Work::sent` only grows.
    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn the_requests_nobody_follows_are_not_kept() {
        let t = crate::testing::TestDomain::new();
        let domain = t.domain();
        // Modes here and no daemon: each request fails at once, as it is sent.
        table().write(&domain).unwrap();
        let modes = Modes::new(domain, "/asker".into()).unwrap();
        for _ in 0..1000 {
            drop(modes.set("degraded"));
        }
        // All are sent (and fail), and nothing of them stays.
        let deadline = std::time::Instant::now() + Duration::from_secs(10);
        let kept = || modes.shared.work.lock().unwrap().sent.len();
        while kept() > 0 && std::time::Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(kept(), 0, "requests kept after they were all dropped");
        // One still held is kept, and says how it ended.
        let held = modes.set("degraded");
        let deadline = std::time::Instant::now() + Duration::from_secs(10);
        while held.outcome().is_ok() && std::time::Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(1));
        }
        assert!(held.outcome().is_err(), "it failed: no daemon");
        assert_eq!(kept(), 1);
        drop(held);
        assert_eq!(kept(), 0);
        // Let go of before it is sent: kept until it is, unfollowed.
        modes.shared.work.lock().unwrap().stop = true;
        modes.shared.woken.notify_all();
        std::thread::sleep(Duration::from_millis(50));
        drop(modes.set("degraded"));
        let work = modes.shared.work.lock().unwrap();
        assert_eq!(work.to_send.len(), 1);
        assert!(work.sent.values().all(|s| !s.followed), "still to send, followed by nobody");
    }
}
