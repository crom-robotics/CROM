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

//! `crom mode` (D-105): the modes of the system in the domain, the one it is in, a change
//! asked of its daemon, and their history.

use crate::views::Answer as _;
use crom::modes::{ModeEvent, ModeStatus, Phase, Table};
use crom::Domain;
use crom::DomainTable as _;
use std::time::Duration;

/// What `crom mode` is asked.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Request {
    /// The modes and the one it is in: of this machine, or of another.
    Show {
        /// The machine, if not this one.
        machine: Option<String>,
    },
    /// Check the system and give its modes to the domain.
    Load {
        /// The file of the system (`crom.system.yaml` if none).
        file: Option<std::path::PathBuf>,
        /// How long each process has to say what it declares.
        timeout: Duration,
    },
    /// No modes any more.
    Clear,
    /// Change to a mode, and wait to say how it went.
    Set {
        /// The machine, if not this one.
        machine: Option<String>,
        /// The mode.
        mode: String,
        /// How long to wait (what the modes say a change takes, and 2 s, if none).
        timeout: Option<Duration>,
        /// Why, for the log (D-121).
        because: Option<String>,
    },
    /// The changes so far: the last 20, or all; and those that come.
    Log {
        /// The machine, if not this one.
        machine: Option<String>,
        /// All of it, not only the last 20.
        all: bool,
        /// And what comes, until interrupted.
        follow: bool,
    },
}

/// `crom mode ...` from its words.
pub fn parse(words: &[&str]) -> Result<Request, String> {
    from(&crate::grammar::read(&[&["mode"], words].concat())?)
}

/// What `crom mode` asks for, from what the grammar read.
pub fn from(p: &crate::grammar::Parsed<'_>) -> Result<Request, String> {
    let machine = p.text("--machine").map(str::to_string);
    Ok(match p.path.get(1).copied() {
        Some("clear") => Request::Clear,
        Some("load") => Request::Load {
            file: p.arg(0).map(std::path::PathBuf::from),
            timeout: p.time("--timeout").unwrap_or(Duration::from_secs(10)),
        },
        Some("set") => Request::Set {
            machine,
            mode: p.arg(0).unwrap_or_default().to_string(),
            timeout: p.time("--timeout"),
            because: p.text("--because").map(str::to_string),
        },
        Some("log") => Request::Log { machine, all: p.has("--all"), follow: p.has("-f") },
        _ => Request::Show { machine },
    })
}

fn daemon_runs(domain: &Domain) -> bool {
    crom::daemon::held(domain)
}

/// `crom mode` and `crom mode log`: the modes of each machine that has them (this one, or
/// through the daemons), what its daemon says, and its changes when asked for.
pub struct ModesAnswer {
    /// The machines and their modes.
    pub looks: Vec<crom::modes::Look>,
    /// They are this machine's.
    pub local: bool,
    /// A daemon serves this domain.
    pub daemon: bool,
    /// The changes are asked for.
    pub log: bool,
}

/// The modes of `machine`, or of this machine if it has them and none is named, or of every
/// machine that has; with the last 20 changes (all with `Some(true)`) when `log` is said.
pub fn answer(domain: &Domain, machine: Option<&str>, log: Option<bool>) -> Result<ModesAnswer, String> {
    let host = crom::remote::machine_label(None);
    let here = if machine.is_none() { crom::modes::Look::here(domain, &host, log.is_some()) } else { None };
    let local = here.is_some();
    let mut looks = match (here, machine) {
        (Some(look), _) => vec![look],
        (None, Some(_)) => crom::remote::modes(domain, machine, log.is_some())?,
        // None here: what other machines have, if they can be asked.
        (None, None) => crom::remote::modes(domain, None, log.is_some())
            .map_err(|why| format!("no modes in this domain here (crom mode load); nor elsewhere: {why}"))?,
    };
    if looks.is_empty() {
        return Err(match machine {
            Some(m) => format!("{m} has no modes"),
            None => "no modes in this domain, here or on another machine (crom mode load)".into(),
        });
    }
    if log == Some(false) {
        for l in &mut looks {
            let skip = l.log.len().saturating_sub(20);
            l.log.drain(..skip);
        }
    }
    Ok(ModesAnswer { looks, local, daemon: daemon_runs(domain), log: log.is_some() })
}

impl crate::views::Answer for ModesAnswer {
    fn shape(&self) -> &'static crate::shape::Shape {
        &crate::shape::MODE
    }

    fn text(&self) -> String {
        let mut out = String::new();
        for l in &self.looks {
            if !self.local {
                out.push_str(&format!("{}:\n", l.host));
            }
            if !self.log {
                out.push_str(&show(&l.table, l.status.as_ref(), self.daemon || !self.local));
            } else if l.log.is_empty() && self.local {
                out.push_str("no changes of mode yet\n");
            } else {
                out.extend(l.log.iter().map(event_line));
            }
        }
        out
    }

    fn json(&self) -> crate::json::Value {
        crate::views::modes_json(&self.looks, self.log)
    }
}

/// `crom mode`, of `domain`. What it says, or why not; a change that failed is an error.
pub fn run(request: &Request, domain: &Domain) -> Result<String, String> {
    // Without modes here, or for another machine: through the daemon, from whoever has them.
    let local = Table::read(domain)?.is_some();
    match request {
        Request::Show { machine } => Ok(answer(domain, machine.as_deref(), None)?.text()),
        Request::Clear => {
            Table::remove(domain).map_err(|e| format!("cannot take the modes away: {e}"))?;
            crom::daemon::tell(domain);
            Ok("no modes: the components are left as they are\n".to_string())
        }
        Request::Load { file, timeout } => {
            let file = file.clone().unwrap_or_else(|| std::path::PathBuf::from(crate::deploy::system::FILE));
            let system = crate::deploy::load(&file)?;
            if system.modes.is_none() {
                return Err(format!("{} declares no modes (modes:)", file.display()));
            }
            let (report, errors, setup) = crate::check::checked(Some(&system), &file, &[], *timeout)?;
            if errors > 0 {
                return Err(format!("{report}not loaded: the system does not fit together"));
            }
            let table = crate::check::modes::ordered(setup.modes.as_ref().ok_or("no modes")?, &setup.components);
            table.write(domain).map_err(|e| format!("cannot write the modes: {e}"))?;
            crom::daemon::tell(domain);
            let next = if daemon_runs(domain) {
                format!("cromd takes them now and goes to {}\n", table.initial)
            } else {
                format!("cromd takes them when it starts, and goes to {}\n", table.initial)
            };
            Ok(format!("{report}{}{next}", show(&table, None, false)))
        }
        Request::Set { machine, mode, timeout, because } => {
            set(domain, machine.as_deref(), local, mode, *timeout, because.as_deref().unwrap_or_default())
        }
        Request::Log { machine, all, follow: false } => Ok(answer(domain, machine.as_deref(), Some(*all))?.text()),
        Request::Log { machine, follow: true, .. } if machine.is_some() || !local => {
            Err("mode log -f follows the modes of this machine; of another, crom mode log --machine M".into())
        }
        Request::Log { all, follow, .. } => {
            let events = crom::modes::history(domain);
            let skip = if *all { 0 } else { events.len().saturating_sub(20) };
            let mut out: String = events[skip..].iter().map(event_line).collect();
            if events.is_empty() && !follow {
                out = "no changes of mode yet\n".to_string();
            }
            if *follow {
                print!("{out}");
                follow_log(domain, events.last().map_or(i64::MIN, |e| e.wall_ns));
            }
            Ok(out)
        }
    }
}

// A change, asked and followed as every program does it (`crom::modes::set_and_wait`); one of
// another machine is said with its name.
fn set(
    domain: &Domain,
    machine: Option<&str>,
    local: bool,
    mode: &str,
    timeout: Option<Duration>,
    because: &str,
) -> Result<String, String> {
    if because.len() > crom::modes::MAX_REASON {
        return Err(format!("--because: {} bytes, longer than {}", because.len(), crom::modes::MAX_REASON));
    }
    if local && machine.is_none() {
        let table = Table::read(domain)?.ok_or("no modes in this domain (crom mode load)")?;
        if table.mode(mode).is_none() {
            let names: Vec<&str> = table.modes.iter().map(|m| m.name.as_str()).collect();
            return Err(format!("no mode '{mode}' (there are: {})", names.join(", ")));
        }
        // A program's request waits for a daemon; the command says at once there is none.
        if !daemon_runs(domain) {
            return Err(format!(
                "no cromd serves domain {}: modes are changed by it, start a component first",
                domain.id()
            ));
        }
    }
    let by = crom::modes::with_reason(&format!("crom mode set ({})", who()), because);
    let named = |host: &str, text: String| if local && machine.is_none() { text } else { format!("{host}: {text}") };
    let (host, outcome) =
        crom::modes::set_and_wait(domain, machine, mode, &by, timeout).map_err(|e| match machine {
            Some(m) => format!("{m}: {e}"),
            None => e,
        })?;
    match outcome {
        crom::modes::ModeOutcome::Reached => Ok(format!("{}\n", named(&host, outcome.text(mode)))),
        _ => Err(named(&host, outcome.text(mode))),
    }
}

fn who() -> String {
    crom_core::host::operator()
}

/// The line of `crom ps` on the modes, when the domain has them.
pub fn ps_line(domain: &Domain) -> Option<String> {
    let table = Table::read(domain).ok().flatten()?;
    let status = ModeStatus::read(domain);
    let mut text = show(&table, status.as_ref(), daemon_runs(domain));
    // Its first line only: what it is in, and how the last change went.
    text.truncate(text.find('\n').map_or(text.len(), |n| n + 1));
    if !text.starts_with("mode:") {
        return Some("mode: none yet (no cromd keeps the modes)\n".to_string());
    }
    Some(text)
}

/// The modes, the one it is in, and how the last change went.
pub fn show(table: &Table, status: Option<&ModeStatus>, daemon: bool) -> String {
    let mut out = String::new();
    if let Some(s) = status {
        let line = match (s.phase, &s.reached) {
            (Phase::Reached, _) => format!("mode: {} ({})\n", s.asked, s.cause),
            (Phase::Changing, Some(r)) => format!("mode: {r}, changing to {} ({})\n", s.asked, s.cause),
            (Phase::Changing, None) => format!("mode: changing to {} ({})\n", s.asked, s.cause),
            (Phase::Failed, r) => {
                format!("mode: {} failed ({}); in {}\n", s.asked, s.cause, r.as_deref().unwrap_or("no mode"))
            }
        };
        out.push_str(&line);
        for m in &s.missing {
            out.push_str(&format!("  {m}\n"));
        }
    } else if daemon {
        out.push_str("mode: none yet (cromd has not taken the modes)\n");
    }
    let current = status.and_then(|s| s.reached.as_deref());
    for (i, m) in table.modes.iter().enumerate() {
        let mark = if current == Some(m.name.as_str()) { "*" } else { " " };
        let mut tags = Vec::new();
        if m.name == table.initial {
            tags.push("initial");
        }
        if m.name == table.safe {
            tags.push("safe");
        }
        let tags = if tags.is_empty() { String::new() } else { format!(" ({})", tags.join(", ")) };
        out.push_str(&format!("{mark} {}. {}{tags}: {}\n", i + 1, m.name, m.active.join(", ")));
        for (c, p, v) in &m.parameters {
            out.push_str(&format!("      {c} {p}={v}\n"));
        }
        if let Some(fallback) = &m.fallback {
            out.push_str(&format!("      failing, to {fallback}\n"));
        }
    }
    for rule in &table.rules {
        out.push_str(&format!("  when {} -> {}\n", rule.describe(), rule.go));
    }
    if !table.settle.is_zero() {
        out.push_str(&format!("  rules wait {} after a change\n", crom::describe::duration_text(table.settle)));
    }
    out
}

/// One change of the history in words.
pub fn event_line(e: &ModeEvent) -> String {
    let took = e.took.as_secs_f64() * 1e3;
    let mut line = format!(
        "{}  {} -> {}  {}  {} in {took:.0} ms\n",
        crom_core::time::date_text(e.wall_ns),
        e.from.as_deref().unwrap_or("(none)"),
        e.to,
        e.cause,
        e.phase.word()
    );
    for d in &e.detail {
        line.push_str(&format!("    {d}\n"));
    }
    line
}

// What comes after the changes already shown, as it comes, until interrupted; by the
// instant of the last one shown (the history is cut back now and then).
fn follow_log(domain: &Domain, mut last: i64) {
    use std::io::Write;
    loop {
        std::thread::sleep(Duration::from_millis(200));
        let since = last;
        for e in crom::modes::history(domain).iter().filter(|e| e.wall_ns > since) {
            print!("{}", event_line(e));
            last = e.wall_ns;
        }
        let _ = std::io::stdout().flush();
    }
}
