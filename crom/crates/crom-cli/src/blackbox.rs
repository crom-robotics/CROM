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

//! `crom blackbox` (D-109): what the black box of the domain kept, its incidents, and
//! turning it on and off.

use crate::views::Answer as _;
use crom::blackbox::Ring;
use crom::blackbox::{disk, Entry, Kind};
use crom::DomainTable as _;
use crom::{Domain, Level};
use std::path::{Path, PathBuf};
use std::time::Duration;

/// What `crom blackbox` is asked.
#[derive(Debug, Clone, PartialEq)]
pub enum Request {
    /// The events of the last `since`, and those that come if `follow`.
    Show {
        /// How far back.
        since: Duration,
        /// And what comes, until interrupted.
        follow: bool,
    },
    /// Turn it on: for the processes that start from now on.
    On {
        /// How much to keep on disk, in bytes.
        size: Option<u64>,
        /// Where to keep it.
        dir: Option<PathBuf>,
    },
    /// Turn it off.
    Off,
    /// The incidents kept.
    Incidents,
    /// The events of one incident (its name, or a file).
    Incident(String),
    /// Leave a mark, with why: an incident is kept around it.
    Mark(String),
}

/// `crom blackbox ...` from its words.
pub fn parse(words: &[&str]) -> Result<Request, String> {
    from(&crate::grammar::read(&[&["blackbox"], words].concat())?)
}

/// What `crom blackbox` asks for, from what the grammar read.
pub fn from(p: &crate::grammar::Parsed<'_>) -> Result<Request, String> {
    Ok(match p.path.get(1).copied() {
        Some("on") => Request::On { size: p.size("--size"), dir: p.text("--dir").map(PathBuf::from) },
        Some("off") => Request::Off,
        Some("incidents") => Request::Incidents,
        Some("show") => Request::Incident(p.arg(0).unwrap_or_default().to_string()),
        Some("mark") => Request::Mark(p.args.join(" ")),
        _ => Request::Show { since: p.time("--since").unwrap_or(Duration::from_secs(30)), follow: p.has("-f") },
    })
}

pub use crom::system::journal::{box_line as line, BoxAnswer};

// The file of an incident: a name of the list, or (only here, for a person) a path.
fn incident_file(domain: &Domain, name: &str) -> Result<PathBuf, String> {
    let given = Path::new(name);
    if given.is_file() {
        return Ok(given.to_path_buf());
    }
    crom::system::journal::incident_named(domain, name)
}

/// What `crom blackbox --json` says: the events, or the incidents.
pub fn json(request: &Request, domain: &Domain) -> Result<String, String> {
    Ok(answer(request, domain)?.said())
}

/// What `request` (show, incidents or one incident) finds in the box of `domain`.
pub fn answer(request: &Request, domain: &Domain) -> Result<BoxAnswer, String> {
    match request {
        Request::Show { since, follow: false } => Ok(BoxAnswer::events(domain, *since)),
        Request::Incidents => Ok(BoxAnswer::incidents(domain)),
        Request::Incident(name) => BoxAnswer::incident_file(&incident_file(domain, name)?),
        _ => Err("--json is offered by crom blackbox, blackbox incidents and blackbox show".into()),
    }
}

/// `crom blackbox`, of `domain`.
pub fn run(request: &Request, domain: &Domain) -> Result<String, String> {
    let done = run_asked(request, domain);
    let changed = match request {
        Request::On { .. } => Some("on".to_string()),
        Request::Off => Some("off".to_string()),
        Request::Mark(why) => Some(format!("mark: {why}")),
        _ => None,
    };
    if let Some(detail) = changed {
        let result = crom::audit::result_of(&done);
        crom::audit::note(domain, "blackbox", "this domain", &detail, &result, &crom::audit::this_process());
    }
    done
}

fn run_asked(request: &Request, domain: &Domain) -> Result<String, String> {
    match request {
        Request::Show { follow: false, .. } | Request::Incidents | Request::Incident(_) => {
            Ok(answer(request, domain)?.text())
        }
        Request::Show { since, follow: true } => {
            if let BoxAnswer::Events { entries, .. } = BoxAnswer::events(domain, *since) {
                print!("{}", entries.iter().map(line).collect::<String>());
            }
            follow_ring(domain)
        }
        Request::On { size, dir } => {
            let dir = match dir {
                Some(d) if !d.is_absolute() => Some(std::env::current_dir().map_err(|e| e.to_string())?.join(d)),
                other => other.clone(),
            };
            let settings = crom::blackbox::Settings { size: *size, dir, ..Default::default() };
            settings.write(domain).map_err(|e| e.to_string())?;
            crom::daemon::tell(domain);
            Ok(format!(
                "the black box is on for the processes that start from now on; kept in {}\n",
                disk::dir_to_use(domain).display()
            ))
        }
        Request::Off => {
            if crom::sealed::of_domain(domain).ok().flatten().is_some_and(|s| s.blackbox) {
                return Err("the system is sealed with its black box on: it cannot be turned off".into());
            }
            let _ = std::fs::remove_file(domain.blackbox_settings());
            Ring::remove(domain).map_err(|e| e.to_string())?;
            crom::daemon::tell(domain);
            Ok(format!("the black box is off; what it kept stays in {}\n", disk::dir(domain).display()))
        }
        Request::Mark(why) => {
            if !crom::system::journal::box_on(domain) {
                return Err("the black box is off: nothing to mark (crom blackbox on)".into());
            }
            let teller = crom::report::Teller::fresh(domain);
            teller.keep(Kind::Mark, Level::Warn, &format!("crom blackbox mark ({})", who()), why);
            crom::daemon::tell(domain);
            Ok(format!("marked: an incident is kept in {} s\n", disk::INCIDENT_AFTER.as_secs()))
        }
    }
}

// Who marks: the actor, or the user and the machine.
fn who() -> String {
    crom::audit::operator()
}

// What comes into the ring, until interrupted: on the word of important events, or every
// half second.
fn follow_ring(domain: &Domain) -> Result<String, String> {
    use std::io::Write;
    let ring = loop {
        if let Some(ring) = Ring::open(domain).map_err(|e| e.to_string())? {
            break ring;
        }
        std::thread::sleep(Duration::from_millis(500));
    };
    let mut at = ring.end();
    loop {
        let seen = ring.important();
        let (records, next) = ring.read_from(at);
        at = next;
        let mut out = std::io::stdout().lock();
        for r in &records {
            let _ = out.write_all(line(&Entry::of(r)).as_bytes());
        }
        let _ = out.flush();
        drop(out);
        ring.wait_important(seen, Duration::from_millis(500));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn its_words_are_read() {
        assert_eq!(parse(&[]).unwrap(), Request::Show { since: Duration::from_secs(30), follow: false });
        assert_eq!(
            parse(&["--since", "5m", "-f"]).unwrap(),
            Request::Show { since: Duration::from_secs(300), follow: true }
        );
        assert_eq!(parse(&["on", "--size", "64M"]).unwrap(), Request::On { size: Some(64 << 20), dir: None });
        assert_eq!(parse(&["mark", "hit", "the", "door"]).unwrap(), Request::Mark("hit the door".into()));
        for bad in [
            &["--since"][..],
            &["--since", "5x"],
            &["--since", "-1"],
            &["--since", "40d"],
            &["on", "--size", "10"],
            &["on", "--size", "100G"],
            &["mark"],
            &["show"],
            &["what"],
        ] {
            assert!(parse(bad).is_err(), "{bad:?}");
        }
    }
}
