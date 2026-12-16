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

use crom::modes::{Event, Phase, Status, Table};
use crom::Domain;
use std::time::{Duration, Instant};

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
    let seconds = |what: &str, v: Option<&&str>| {
        let v = v.ok_or(format!("{what} needs seconds"))?;
        v.parse::<f64>()
            .ok()
            .filter(|s| s.is_finite() && *s > 0.0 && *s <= 600.0)
            .map(Duration::from_secs_f64)
            .ok_or(format!("{what} '{v}' is not seconds, up to 600"))
    };
    // `--machine M` anywhere for show, set and log.
    let mut machine = None;
    let mut rest: Vec<&str> = Vec::new();
    let mut it = words.iter();
    while let Some(word) = it.next() {
        if *word == "--machine" {
            machine = Some(it.next().ok_or("mode: --machine needs the name of a machine")?.to_string());
        } else {
            rest.push(word);
        }
    }
    let words = rest.as_slice();
    if machine.is_some() && matches!(words.first(), Some(&"load" | &"clear")) {
        return Err("mode: load and clear are for this machine (crom deploy gives a robot its modes)".into());
    }
    match words {
        [] => Ok(Request::Show { machine }),
        ["clear"] => Ok(Request::Clear),
        ["load", rest @ ..] => {
            let (mut file, mut timeout) = (None, Duration::from_secs(10));
            let mut it = rest.iter();
            while let Some(word) = it.next() {
                match *word {
                    "--timeout" => timeout = seconds("mode load: --timeout", it.next())?,
                    w if !w.starts_with('-') && file.is_none() => file = Some(std::path::PathBuf::from(w)),
                    w => return Err(format!("mode load: unexpected argument '{w}'")),
                }
            }
            Ok(Request::Load { file, timeout })
        }
        ["set", rest @ ..] => {
            let (mut mode, mut timeout) = (None, None);
            let mut it = rest.iter();
            while let Some(word) = it.next() {
                match *word {
                    "--timeout" => timeout = Some(seconds("mode set: --timeout", it.next())?),
                    w if !w.starts_with('-') && mode.is_none() => mode = Some(w.to_string()),
                    w => return Err(format!("mode set: unexpected argument '{w}'")),
                }
            }
            Ok(Request::Set { machine, mode: mode.ok_or("mode set: which mode?")?, timeout })
        }
        ["log", rest @ ..] => {
            let (mut all, mut follow) = (false, false);
            for word in rest {
                match *word {
                    "--all" => all = true,
                    "-f" | "--follow" => follow = true,
                    w => return Err(format!("mode log: unexpected argument '{w}'")),
                }
            }
            Ok(Request::Log { machine, all, follow })
        }
        [w, ..] => Err(format!("mode: expected load, set, log or clear, not '{w}'")),
    }
}

/// The daemon sleeps until something changes (D-96): told now.
fn tell(domain: &Domain) {
    if let Ok(bell) = crom_shm::Epoch::open(domain.shm_dir()) {
        bell.ring_daemon();
    }
}

fn daemon_runs(domain: &Domain) -> bool {
    crom_shm::FileLock::is_held(&domain.daemon_lock()).unwrap_or(false)
}

/// `crom mode`, of `domain`. What it says, or why not; a change that failed is an error.
pub fn run(request: &Request, domain: &Domain) -> Result<String, String> {
    // Without modes here, or for another machine: through the daemon, from whoever has them.
    let local = Table::read(domain)?.is_some();
    match request {
        Request::Show { machine } if machine.is_some() || !local => {
            let looks = crom::remote::modes(domain, machine.as_deref(), false)?;
            if looks.is_empty() {
                return Err(match machine {
                    Some(m) => format!("{m} has no modes"),
                    None => "no modes in this domain, here or on another machine (crom mode load)".into(),
                });
            }
            Ok(looks.iter().map(|l| format!("{}:\n{}", l.host, show(&l.table, l.status.as_ref(), true))).collect())
        }
        Request::Show { .. } => {
            let table = Table::read(domain)?.ok_or("no modes in this domain (crom mode load)")?;
            Ok(show(&table, Status::read(domain).as_ref(), daemon_runs(domain)))
        }
        Request::Clear => {
            Table::remove(domain).map_err(|e| format!("cannot take the modes away: {e}"))?;
            tell(domain);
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
            tell(domain);
            let next = if daemon_runs(domain) {
                format!("cromd takes them now and goes to {}\n", table.initial)
            } else {
                format!("cromd takes them when it starts, and goes to {}\n", table.initial)
            };
            Ok(format!("{report}{}{next}", show(&table, None, false)))
        }
        Request::Set { machine, mode, timeout } if machine.is_some() || !local => {
            set_there(domain, machine.as_deref(), mode, *timeout)
        }
        Request::Set { mode, timeout, .. } => set(domain, mode, *timeout),
        Request::Log { machine, all, follow: false } if machine.is_some() || !local => {
            let looks = crom::remote::modes(domain, machine.as_deref(), true)?;
            if looks.is_empty() {
                return Err("no modes in this domain, here or on another machine".into());
            }
            let mut out = String::new();
            for l in &looks {
                let skip = if *all { 0 } else { l.log.len().saturating_sub(20) };
                out.push_str(&format!("{}:\n", l.host));
                out.extend(l.log[skip..].iter().map(event_line));
            }
            Ok(out)
        }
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

fn set(domain: &Domain, mode: &str, timeout: Option<Duration>) -> Result<String, String> {
    let table = Table::read(domain)?.ok_or("no modes in this domain (crom mode load)")?;
    if table.mode(mode).is_none() {
        let names: Vec<&str> = table.modes.iter().map(|m| m.name.as_str()).collect();
        return Err(format!("no mode '{mode}' (there are: {})", names.join(", ")));
    }
    if !daemon_runs(domain) {
        return Err(format!(
            "no cromd serves domain {}: modes are changed by it, start a component first",
            domain.id()
        ));
    }
    // Above what was asked before and what was answered: the highest wins.
    let number = crom::modes::ask(domain, mode, &format!("crom mode set ({})", who()))?;
    let patience = timeout.unwrap_or(table.within + Duration::from_secs(2));
    let until = Instant::now() + patience;
    loop {
        if let Some(done) = outcome(Status::read(domain).as_ref(), mode, number) {
            return done;
        }
        if Instant::now() >= until {
            return Err(format!("{mode}: not reached in {patience:?} (crom mode says how it stands)"));
        }
        std::thread::sleep(Duration::from_millis(20));
    }
}

// How a change asked as `number` ended, once it did.
fn outcome(status: Option<&Status>, mode: &str, number: u64) -> Option<Result<String, String>> {
    let status = status.filter(|s| s.number >= number)?;
    if status.number > number {
        return Some(Err(format!("another change was asked meanwhile (to {})", status.asked)));
    }
    match status.phase {
        Phase::Reached if status.asked == mode => Some(Ok(format!("{mode}: reached\n"))),
        // It failed, and the safe mode was reached instead.
        Phase::Reached => Some(Err(format!("{mode}: not reached: in {} ({})", status.asked, status.cause))),
        Phase::Failed => {
            let mut out = format!("{mode}: failed ({})\n", status.cause);
            for line in &status.missing {
                out.push_str(&format!("  {line}\n"));
            }
            Some(Err(out.trim_end().to_string()))
        }
        Phase::Changing => None,
    }
}

// A change asked of the daemon of another machine, followed through the daemon of this one.
fn set_there(domain: &Domain, machine: Option<&str>, mode: &str, timeout: Option<Duration>) -> Result<String, String> {
    let (host, number) = crom::remote::mode_set(domain, machine, mode, &format!("crom mode set ({})", who()))?;
    let start = Instant::now();
    loop {
        let look = crom::remote::modes(domain, Some(&host), false)?.into_iter().next();
        let patience = timeout.unwrap_or_else(|| {
            look.as_ref().map_or(Duration::from_secs(2), |l| l.table.within) + Duration::from_secs(3)
        });
        if let Some(done) = outcome(look.as_ref().and_then(|l| l.status.as_ref()), mode, number) {
            return done.map(|text| format!("{host}: {text}")).map_err(|why| format!("{host}: {why}"));
        }
        if start.elapsed() >= patience {
            return Err(format!("{host}: {mode}: not reached in {patience:?} (crom mode --machine {host})"));
        }
        std::thread::sleep(Duration::from_millis(100));
    }
}

fn who() -> String {
    let user = std::env::var("USER").unwrap_or_default();
    let host = std::fs::read_to_string("/proc/sys/kernel/hostname").unwrap_or_default();
    format!("{user}@{}", host.trim())
}

/// The line of `crom ps` on the modes, when the domain has them.
pub fn ps_line(domain: &Domain) -> Option<String> {
    let table = Table::read(domain).ok().flatten()?;
    let status = Status::read(domain);
    let mut text = show(&table, status.as_ref(), daemon_runs(domain));
    // Its first line only: what it is in, and how the last change went.
    text.truncate(text.find('\n').map_or(text.len(), |n| n + 1));
    if !text.starts_with("mode:") {
        return Some("mode: none yet (no cromd keeps the modes)\n".to_string());
    }
    Some(text)
}

/// The modes, the one it is in, and how the last change went.
pub fn show(table: &Table, status: Option<&Status>, daemon: bool) -> String {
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
    }
    for rule in &table.rules {
        out.push_str(&format!("  when {} -> {}\n", rule.describe(), rule.go));
    }
    out
}

/// One change of the history in words.
pub fn event_line(e: &Event) -> String {
    let took = e.took.as_secs_f64() * 1e3;
    let mut line = format!(
        "{}  {} -> {}  {}  {} in {took:.0} ms\n",
        crate::bag::date_text(u64::try_from(e.wall_ns).unwrap_or(0)),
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
