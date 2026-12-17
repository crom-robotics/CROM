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

//! `crom fault` (D-106): faults made on purpose, to see that the system reacts as it was
//! declared to. The components that accept faults (`CROM_FAULTS=1`, or a seal with
//! `faults: allowed`) apply them; the others never see them.

use crom::faults::{Fault, Kind};
use crom::{Domain, Transition};
use std::time::Duration;

/// What `crom fault` is asked.
#[derive(Debug, Clone, PartialEq)]
pub enum Request {
    /// A fault more.
    Add {
        /// A topic or a component.
        target: String,
        /// What it does.
        kind: Kind,
        /// How long it lasts; until cleared if none.
        lasting: Option<Duration>,
        /// What chooses the messages a share of them falls on.
        seed: u64,
    },
    /// The faults declared, and how long each has left.
    List,
    /// No faults any more, or none on `target`.
    Clear(Option<String>),
    /// The time of the domain starts again.
    ClockReset,
}

const KINDS: &str = "drop <n>%|every <n>, stop <time>, corrupt, stamp <+-time>, delay <time>, slow <time>, stall, \
                     refuse <transition>, kill";

/// `crom fault ...` from its words.
pub fn parse(words: &[&str]) -> Result<Request, String> {
    from(&crate::grammar::read(&[&["fault"], words].concat())?)
}

/// What `crom fault` asks for, from what the grammar read.
pub fn from(p: &crate::grammar::Parsed<'_>) -> Result<Request, String> {
    match p.path.as_slice() {
        ["fault", "list"] => return Ok(Request::List),
        ["fault", "clear"] => return Ok(Request::Clear(p.arg(0).map(str::to_string))),
        ["fault", "clock", "reset"] => return Ok(Request::ClockReset),
        _ => {}
    }
    let mut request = made(&p.args)?;
    if let Request::Add { lasting, seed, .. } = &mut request {
        if let Some(d) = p.time("--for") {
            *lasting = Some(d);
        }
        *seed = p.count("--seed").unwrap_or(1);
    }
    Ok(request)
}

// A fault from its words: `<target> <kind> [<value>...]`.
fn made(words: &[&str]) -> Result<Request, String> {
    let time = |what: &str, w: Option<&&str>| {
        let w = w.ok_or(format!("fault: {what} needs a time, as 300ms"))?;
        crate::check::duration(w).map_err(|_| format!("fault: '{w}' is not a time, as 300ms"))
    };
    match words {
        [target, kind, rest @ ..] if target.starts_with('/') => {
            let mut it = rest.iter().peekable();
            let mut value = || it.next();
            let kind = match *kind {
                "drop" => match value() {
                    Some(&"every") => {
                        let n = it.next().ok_or("fault: drop every needs a number")?;
                        Kind::DropEvery(
                            n.parse().ok().filter(|n| *n > 0).ok_or(format!("fault: '{n}' is not a count"))?,
                        )
                    }
                    Some(share) => {
                        let p: f64 = share
                            .trim_end_matches('%')
                            .parse()
                            .ok()
                            .filter(|p: &f64| (0.0..=100.0).contains(p))
                            .ok_or(format!("fault: '{share}' is not a share, as 30%"))?;
                        Kind::Drop(p / 100.0)
                    }
                    None => return Err("fault: drop needs a share (30%) or every <n>".into()),
                },
                "stop" => Kind::Stop,
                "corrupt" => Kind::Corrupt,
                "stamp" => {
                    let w = value().ok_or("fault: stamp needs a time, as +50ms")?;
                    let (sign, rest) = match w.strip_prefix('-') {
                        Some(r) => (-1i64, r),
                        None => (1, w.trim_start_matches('+')),
                    };
                    let d =
                        crate::check::duration(rest).map_err(|_| format!("fault: '{w}' is not a time, as +50ms"))?;
                    Kind::Stamp(sign * crom_shm::signed_ns_of(d))
                }
                "delay" => Kind::Delay(time("delay", value())?),
                "slow" => Kind::Slow(time("slow", value())?),
                "stall" => Kind::Stall,
                "refuse" => {
                    let w = value().ok_or("fault: refuse needs a transition, as activate")?;
                    Kind::Refuse(Transition::from_name(w).ok_or(format!("fault: '{w}' is not a transition"))?)
                }
                "kill" => Kind::Kill,
                other => return Err(format!("fault: '{other}' is not a fault ({KINDS})")),
            };
            // `stop` takes its time first: how long the topic stops.
            let mut lasting = None;
            if kind == Kind::Stop {
                let w = it.next().ok_or("fault: stop needs a time, as 2s")?;
                lasting = Some(crate::check::duration(w).map_err(|_| format!("fault: '{w}' is not a time, as 2s"))?);
            }
            if let Some(w) = it.next() {
                return Err(format!("fault: unexpected argument '{w}'"));
            }
            Ok(Request::Add { target: target.to_string(), kind, lasting, seed: 1 })
        }
        [w, ..] => {
            Err(format!("fault: expected a topic or a component (as /scan), list, clear or clock reset, not '{w}'"))
        }
        [] => Err("fault: what? (crom help)".into()),
    }
}

// Faults are for a domain that takes them: a sealed one only if its seal says so.
fn may(domain: &Domain) -> Result<(), String> {
    match crom::sealed::of_domain(domain) {
        Ok(Some(seal)) if !seal.faults => Err(
            "the domain is sealed without faults: allowed: no fault can be made in it (crom check --seal of a system \
             file that says faults: allowed)"
                .into(),
        ),
        _ => Ok(()),
    }
}

fn left(f: &Fault, now: u64) -> String {
    match f.until_ns {
        0 => "until cleared".into(),
        until if until > now => format!("{:.1} s left", (until - now) as f64 / 1e9),
        _ => "over".into(),
    }
}

/// `crom fault`, in `domain`: what it says, or why not.
pub fn run(request: &Request, domain: &Domain) -> Result<String, String> {
    let now = crom_shm::monotonic_now_ns();
    match request {
        Request::List => {
            let faults: Vec<Fault> = crom::faults::declared(domain)?.into_iter().filter(|f| f.lasts(now)).collect();
            if faults.is_empty() {
                return Ok("no faults\n".into());
            }
            Ok(faults
                .iter()
                .map(|f| format!("{}  {} (seed {}), {}\n", f.target, f.kind.describe(), f.seed, left(f, now)))
                .collect())
        }
        Request::Clear(target) => {
            let faults = crom::faults::declared(domain)?;
            let kept: Vec<Fault> = match target {
                Some(t) => faults.into_iter().filter(|f| &f.target != t && f.lasts(now)).collect(),
                None => Vec::new(),
            };
            crom::faults::declare(domain, &kept)?;
            Ok(match target {
                Some(t) => format!("no faults on {t}\n"),
                None => "no faults\n".into(),
            })
        }
        Request::Add { target, kind, lasting, seed } => {
            may(domain)?;
            let until_ns = lasting.map_or(0, |d| now.saturating_add(crom_shm::ns_of(d)));
            let fault = Fault { target: target.clone(), kind: kind.clone(), seed: *seed, declared_ns: now, until_ns };
            // Those still lasting, and this one in place of one of the same kind on the same target.
            let mut faults: Vec<Fault> = crom::faults::declared(domain)?
                .into_iter()
                .filter(|f| f.lasts(now) && !(f.target == fault.target && f.kind.word() == fault.kind.word()))
                .collect();
            faults.push(fault.clone());
            crom::faults::declare(domain, &faults)?;
            let random = matches!(kind, Kind::Drop(_)).then(|| format!(" (seed {seed})")).unwrap_or_default();
            Ok(format!(
                "fault: {target} {}{random}, {}: made by the components that accept faults (CROM_FAULTS=1, or a seal \
                 with faults: allowed)\n",
                kind.describe(),
                left(&fault, now)
            ))
        }
        Request::ClockReset => {
            may(domain)?;
            let base = domain.shm_dir();
            let state = crom_shm::ClockReader::open(base).map(|c| c.state()).map_err(|e| e.to_string())?;
            let now_ns = crom_shm::system_now_ns();
            match crom_shm::ClockWriter::claim(base, crom_shm::ClockSource::System, now_ns, 1.0) {
                // Taken and let go: the time starts again, and is the system's.
                Ok(Some(writer)) => {
                    drop(writer);
                    let after = crom_shm::ClockReader::open(base).map(|c| c.state().epoch).unwrap_or(state.epoch);
                    Ok(format!("the time of domain {} started again (epoch {} -> {after})\n", domain.id(), state.epoch))
                }
                Ok(None) => Err(format!(
                    "the clock of domain {} is held by its source ({:?}): its time starts again when that source says \
                     so",
                    domain.id(),
                    state.source
                )),
                Err(e) => Err(e.to_string()),
            }
        }
    }
}
