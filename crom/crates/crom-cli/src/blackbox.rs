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

use crate::json::Value;
use crate::views::Answer as _;
use crom::blackbox::{disk, Entry, Kind};
use crom::DomainTable as _;
use crom::{Domain, Level};
use crom_shm::blackbox::BoxRing;
use crom_shm::boxring::{Read, Record};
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

fn now_ns() -> i64 {
    crom_shm::system_now_ns()
}

// Whether the box of `domain` is on now (declared, or a ring a process opened).
fn on(domain: &Domain) -> bool {
    domain.blackbox_settings().exists() || BoxRing::exists(domain.shm_dir())
}

// Everything kept on disk, then what the ring holds that is not on disk yet.
fn all(domain: &Domain) -> Vec<Record> {
    let mut records = disk::read_all(&disk::dir(domain));
    if BoxRing::exists(domain.shm_dir()) {
        if let Ok(ring) = BoxRing::open(domain.shm_dir(), 0) {
            let (records_from, _) = ring_from(&ring, ring.archived());
            records.extend(records_from);
        }
    }
    records
}

// The good records of the ring from `at` on, and where it ends.
fn ring_from(ring: &BoxRing, mut at: u64) -> (Vec<Record>, u64) {
    let mut out = Vec::new();
    loop {
        match ring.read(at) {
            Read::Good(r, next) => {
                out.push(r);
                at = next;
            }
            Read::NotYet if at < ring.cursor() => match ring.resync(at + 1) {
                Some(next) => at = next,
                None => return (out, at),
            },
            Read::NotYet => return (out, at),
            Read::Bad => match ring.resync(at) {
                Some(next) => at = next,
                None => return (out, ring.cursor()),
            },
        }
    }
}

/// One event in words: `<date time> [LEVEL] [who] <kind>: <text>`.
pub fn line(e: &Entry) -> String {
    let kind = e.kind.map_or("?", Kind::word);
    format!("{}  [{}] [{}] {kind}: {}\n", crom_core::time::log_stamp(e.wall_ns), e.level.name(), e.source, e.text)
}

fn entry_json(e: &Entry) -> Value {
    Value::obj(vec![
        ("wall_ns", Value::Int(e.wall_ns)),
        ("domain_ns", Value::Int(e.domain_ns)),
        ("mono_ns", Value::Int(i64::try_from(e.mono_ns).unwrap_or(i64::MAX))),
        ("kind", Value::Str(e.kind.map_or("?", Kind::word).into())),
        ("level", Value::Str(e.level.name().into())),
        ("pid", Value::Int(i64::from(e.pid))),
        ("source", Value::Str(e.source.clone())),
        ("text", Value::Str(e.text.clone())),
    ])
}

// The events of the last `since`.
fn recent(domain: &Domain, since: Duration) -> Vec<Entry> {
    let from = now_ns().saturating_sub(crom_shm::signed_ns_of(since));
    let mut entries: Vec<Entry> = all(domain).iter().map(Entry::of).filter(|e| e.wall_ns >= from).collect();
    entries.sort_by_key(|e| (e.wall_ns, e.mono_ns));
    entries
}

// The file of an incident: a name of the list, or a path.
fn incident_file(domain: &Domain, name: &str) -> Result<PathBuf, String> {
    let given = Path::new(name);
    if given.is_file() {
        return Ok(given.to_path_buf());
    }
    let dir = disk::dir(domain);
    let found = disk::incidents(&dir);
    found
        .iter()
        .find(|p| p.file_name().is_some_and(|f| f.to_string_lossy() == name || f.to_string_lossy().starts_with(name)))
        .cloned()
        .ok_or(format!("no incident '{name}' in {} (crom blackbox incidents)", dir.join("incidents").display()))
}

/// `crom blackbox`, of `domain`.
pub fn run(request: &Request, domain: &Domain) -> Result<String, String> {
    match request {
        Request::Show { follow: false, .. } | Request::Incidents | Request::Incident(_) => {
            Ok(answer(request, domain)?.text())
        }
        Request::Show { since, follow: true } => {
            print!("{}", recent(domain, *since).iter().map(line).collect::<String>());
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
            BoxRing::remove(domain.shm_dir()).map_err(|e| e.to_string())?;
            crom::daemon::tell(domain);
            Ok(format!("the black box is off; what it kept stays in {}\n", disk::dir(domain).display()))
        }
        Request::Mark(why) => {
            if !on(domain) {
                return Err("the black box is off: nothing to mark (crom blackbox on)".into());
            }
            let teller = crom::report::Teller::fresh(domain);
            teller.keep(Kind::Mark, Level::Warn, &format!("crom blackbox mark ({})", who()), why);
            crom::daemon::tell(domain);
            Ok(format!("marked: an incident is kept in {} s\n", disk::INCIDENT_AFTER.as_secs()))
        }
    }
}

/// What `crom blackbox --json` says: the events, or the incidents.
pub fn json(request: &Request, domain: &Domain) -> Result<String, String> {
    use crate::views::Answer as _;
    Ok(answer(request, domain)?.said())
}

/// What `crom blackbox`, `incidents` and `show` say, gathered once.
pub enum BoxAnswer {
    /// The events of the last `since`, and whether the box is on.
    Events {
        /// Whether it is on.
        on: bool,
        /// Where it keeps.
        dir: PathBuf,
        /// How far back.
        since: Duration,
        /// What it kept.
        entries: Vec<Entry>,
    },
    /// The incidents kept: each file and its records.
    Incidents(Vec<(PathBuf, Vec<Record>)>),
    /// What one incident holds.
    Incident(Vec<Entry>),
}

/// What `request` (show, incidents or one incident) finds in the box of `domain`.
pub fn answer(request: &Request, domain: &Domain) -> Result<BoxAnswer, String> {
    match request {
        Request::Show { since, follow: false } => Ok(BoxAnswer::Events {
            on: on(domain),
            dir: disk::dir(domain),
            since: *since,
            entries: recent(domain, *since),
        }),
        Request::Incidents => Ok(BoxAnswer::Incidents(
            disk::incidents(&disk::dir(domain))
                .into_iter()
                .map(|p| {
                    let records = std::fs::read(&p).map(|b| disk::decode(&b)).unwrap_or_default();
                    (p, records)
                })
                .collect(),
        )),
        Request::Incident(name) => {
            let file = incident_file(domain, name)?;
            let bytes = std::fs::read(&file).map_err(|e| format!("{}: {e}", file.display()))?;
            Ok(BoxAnswer::Incident(disk::decode(&bytes).iter().map(Entry::of).collect()))
        }
        _ => Err("--json is offered by crom blackbox, blackbox incidents and blackbox show".into()),
    }
}

impl crate::views::Answer for BoxAnswer {
    fn shape(&self) -> &'static crate::shape::Shape {
        match self {
            BoxAnswer::Events { .. } => &crate::shape::BLACKBOX,
            BoxAnswer::Incidents(_) => &crate::shape::BLACKBOX_INCIDENTS,
            BoxAnswer::Incident(_) => &crate::shape::BLACKBOX_SHOW,
        }
    }

    fn text(&self) -> String {
        match self {
            BoxAnswer::Events { on: _, entries, .. } if !entries.is_empty() => entries.iter().map(line).collect(),
            BoxAnswer::Events { on: true, since, .. } => {
                format!("nothing in the black box in the last {}\n", crom_core::units::duration_text(*since))
            }
            BoxAnswer::Events { .. } => {
                "the black box is off (crom blackbox on, or blackbox: in the system file)\n".into()
            }
            BoxAnswer::Incidents(found) if found.is_empty() => "no incidents kept\n".into(),
            BoxAnswer::Incidents(found) => found.iter().map(|(p, records)| incident_line(p, records)).collect(),
            BoxAnswer::Incident(entries) => entries.iter().map(line).collect(),
        }
    }

    fn json(&self) -> Value {
        match self {
            BoxAnswer::Events { on, dir, entries, .. } => Value::answer(vec![
                ("on", Value::Bool(*on)),
                ("dir", Value::Str(dir.display().to_string())),
                ("events", Value::List(entries.iter().map(entry_json).collect())),
            ]),
            BoxAnswer::Incidents(found) => Value::answer(vec![(
                "incidents",
                Value::List(
                    found
                        .iter()
                        .map(|(p, records)| {
                            Value::obj(vec![
                                ("name", Value::Str(p.file_name().unwrap_or_default().to_string_lossy().into_owned())),
                                ("path", Value::Str(p.display().to_string())),
                                ("events", Value::Int(i64::try_from(records.len()).unwrap_or(i64::MAX))),
                            ])
                        })
                        .collect(),
                ),
            )]),
            BoxAnswer::Incident(entries) => {
                Value::answer(vec![("events", Value::List(entries.iter().map(entry_json).collect()))])
            }
        }
    }
}

fn incident_line(p: &Path, records: &[Record]) -> String {
    let name = p.file_name().unwrap_or_default().to_string_lossy().into_owned();
    // What made it: the gravest event of the cause it is named after, the last of them.
    let cause = name.rsplit_once('-').map_or("", |(_, c)| c.trim_end_matches(".crombox"));
    let what = records
        .iter()
        .map(Entry::of)
        .filter(|e| e.kind.map_or("?", Kind::word) == cause && crom::blackbox::makes_incident(e.kind, e.level))
        .map(|e| format!("[{}] {}: {}", e.level.name(), e.source, e.text))
        .next()
        .unwrap_or_default();
    format!("{name}  {} events  {what}\n", records.len())
}

// Who marks: the user and the machine.
fn who() -> String {
    crom_core::host::operator()
}

// What comes into the ring, until interrupted: on the word of important events, or every
// half second.
fn follow_ring(domain: &Domain) -> Result<String, String> {
    use std::io::Write;
    let ring = loop {
        if BoxRing::exists(domain.shm_dir()) {
            break BoxRing::open(domain.shm_dir(), 0).map_err(|e| e.to_string())?;
        }
        std::thread::sleep(Duration::from_millis(500));
    };
    let mut at = ring.cursor();
    loop {
        let seen = ring.important();
        let (records, next) = ring_from(&ring, at);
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
