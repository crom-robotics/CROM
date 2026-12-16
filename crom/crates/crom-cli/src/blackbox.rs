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
use crom::blackbox::{disk, Entry, Kind, CONFIG};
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

// Seconds or a duration with its unit: `30`, `30s`, `5m`, `2h`.
fn duration(what: &str, v: Option<&&str>) -> Result<Duration, String> {
    let v = v.ok_or(format!("{what} needs a duration (30s, 5m, 2h)"))?;
    let (number, unit) = match v.find(|c: char| c.is_ascii_alphabetic()) {
        Some(i) => v.split_at(i),
        None => (*v, "s"),
    };
    let scale = match unit {
        "s" => 1.0,
        "m" => 60.0,
        "h" => 3600.0,
        _ => return Err(format!("{what} '{v}': the unit is s, m or h")),
    };
    number
        .parse::<f64>()
        .ok()
        .filter(|n| n.is_finite() && *n > 0.0 && n * scale <= 30.0 * 86_400.0)
        .map(|n| Duration::from_secs_f64(n * scale))
        .ok_or(format!("{what} '{v}' is not a duration, up to 30 days"))
}

// A size with its unit: `16M`, `1G`, `512K`, or bytes.
fn size(v: Option<&&str>) -> Result<u64, String> {
    let v = v.ok_or("blackbox on: --size needs a size (16M, 1G)")?;
    let (number, scale) = match v.chars().last() {
        Some('K' | 'k') => (&v[..v.len() - 1], 1u64 << 10),
        Some('M' | 'm') => (&v[..v.len() - 1], 1 << 20),
        Some('G' | 'g') => (&v[..v.len() - 1], 1 << 30),
        _ => (*v, 1),
    };
    number
        .parse::<u64>()
        .ok()
        .and_then(|n| n.checked_mul(scale))
        .filter(|n| (1 << 20..=64 << 30).contains(n))
        .ok_or(format!("blackbox on: --size '{v}' is not a size from 1M to 64G"))
}

/// `crom blackbox ...` from its words.
pub fn parse(words: &[&str]) -> Result<Request, String> {
    match words {
        ["on", rest @ ..] => {
            let (mut size_asked, mut dir) = (None, None);
            let mut it = rest.iter();
            while let Some(word) = it.next() {
                match *word {
                    "--size" => size_asked = Some(size(it.next())?),
                    "--dir" => dir = Some(PathBuf::from(it.next().ok_or("blackbox on: --dir needs a directory")?)),
                    w => return Err(format!("blackbox on: unexpected argument '{w}'")),
                }
            }
            Ok(Request::On { size: size_asked, dir })
        }
        ["off"] => Ok(Request::Off),
        ["incidents"] => Ok(Request::Incidents),
        ["show", name] => Ok(Request::Incident(name.to_string())),
        ["show"] => Err("blackbox show: which incident? (crom blackbox incidents)".into()),
        ["mark", why @ ..] if !why.is_empty() => Ok(Request::Mark(why.join(" "))),
        ["mark"] => Err("blackbox mark: say why (crom blackbox mark \"the robot hit the door\")".into()),
        rest => {
            let (mut since, mut follow) = (Duration::from_secs(30), false);
            let mut it = rest.iter();
            while let Some(word) = it.next() {
                match *word {
                    "--since" => since = duration("blackbox: --since", it.next())?,
                    "-f" | "--follow" => follow = true,
                    w => {
                        return Err(format!(
                            "blackbox: expected on, off, incidents, show, mark, --since or -f, not '{w}'"
                        ))
                    }
                }
            }
            Ok(Request::Show { since, follow })
        }
    }
}

fn now_ns() -> i64 {
    crom_shm::system_now_ns()
}

// Whether the box of `domain` is on now (declared, or a ring a process opened).
fn on(domain: &Domain) -> bool {
    domain.shm_dir().join(CONFIG).exists() || BoxRing::exists(domain.shm_dir())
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
    let wall = u64::try_from(e.wall_ns).unwrap_or(0);
    let (y, mo, d, h, mi, s) = crom::describe::civil(wall);
    let ms = wall / 1_000_000 % 1000;
    let kind = e.kind.map_or("?", Kind::word);
    format!(
        "{y:04}-{mo:02}-{d:02} {h:02}:{mi:02}:{s:02}.{ms:03}  [{}] [{}] {kind}: {}\n",
        e.level.name(),
        e.source,
        e.text
    )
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
    let from = now_ns().saturating_sub(i64::try_from(since.as_nanos()).unwrap_or(i64::MAX));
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
        Request::Show { since, follow } => {
            let entries = recent(domain, *since);
            let mut out: String = entries.iter().map(line).collect();
            if !follow {
                if entries.is_empty() {
                    out = if on(domain) {
                        format!("nothing in the black box in the last {}\n", crom::describe::duration_text(*since))
                    } else {
                        "the black box is off (crom blackbox on, or blackbox: in the system file)\n".into()
                    };
                }
                return Ok(out);
            }
            print!("{out}");
            follow_ring(domain)
        }
        Request::On { size, dir } => {
            let dir = match dir {
                Some(d) if !d.is_absolute() => Some(std::env::current_dir().map_err(|e| e.to_string())?.join(d)),
                other => other.clone(),
            };
            let settings = crom::blackbox::Settings { size: *size, dir, ..Default::default() };
            settings.write(domain).map_err(|e| e.to_string())?;
            tell(domain);
            Ok(format!(
                "the black box is on for the processes that start from now on; kept in {}\n",
                disk::dir_to_use(domain).display()
            ))
        }
        Request::Off => {
            if crom::sealed::of_domain(domain).ok().flatten().is_some_and(|s| s.blackbox) {
                return Err("the system is sealed with its black box on: it cannot be turned off".into());
            }
            let _ = std::fs::remove_file(domain.shm_dir().join(CONFIG));
            BoxRing::remove(domain.shm_dir()).map_err(|e| e.to_string())?;
            tell(domain);
            Ok(format!("the black box is off; what it kept stays in {}\n", disk::dir(domain).display()))
        }
        Request::Incidents => {
            let found = disk::incidents(&disk::dir(domain));
            if found.is_empty() {
                return Ok("no incidents kept\n".into());
            }
            Ok(found.iter().map(|p| incident_line(p)).collect())
        }
        Request::Incident(name) => {
            let file = incident_file(domain, name)?;
            let bytes = std::fs::read(&file).map_err(|e| format!("{}: {e}", file.display()))?;
            Ok(disk::decode(&bytes).iter().map(|r| line(&Entry::of(r))).collect())
        }
        Request::Mark(why) => {
            if !on(domain) {
                return Err("the black box is off: nothing to mark (crom blackbox on)".into());
            }
            let teller = crom::report::Teller::fresh(domain);
            teller.keep(Kind::Mark, Level::Warn, &format!("crom blackbox mark ({})", who()), why);
            tell(domain);
            Ok(format!("marked: an incident is kept in {} s\n", disk::INCIDENT_AFTER.as_secs()))
        }
    }
}

/// What `crom blackbox --json` says: the events, or the incidents.
pub fn json(request: &Request, domain: &Domain) -> Result<Value, String> {
    match request {
        Request::Show { since, follow: false } => Ok(Value::answer(vec![
            ("on", Value::Bool(on(domain))),
            ("dir", Value::Str(disk::dir(domain).display().to_string())),
            ("events", Value::List(recent(domain, *since).iter().map(entry_json).collect())),
        ])),
        Request::Incidents => Ok(Value::answer(vec![(
            "incidents",
            Value::List(
                disk::incidents(&disk::dir(domain))
                    .iter()
                    .map(|p| {
                        let events = std::fs::read(p).map(|b| disk::decode(&b).len()).unwrap_or(0);
                        Value::obj(vec![
                            ("name", Value::Str(p.file_name().unwrap_or_default().to_string_lossy().into_owned())),
                            ("path", Value::Str(p.display().to_string())),
                            ("events", Value::Int(i64::try_from(events).unwrap_or(i64::MAX))),
                        ])
                    })
                    .collect(),
            ),
        )])),
        Request::Incident(name) => {
            let file = incident_file(domain, name)?;
            let bytes = std::fs::read(&file).map_err(|e| format!("{}: {e}", file.display()))?;
            Ok(Value::answer(vec![(
                "events",
                Value::List(disk::decode(&bytes).iter().map(|r| entry_json(&Entry::of(r))).collect()),
            )]))
        }
        _ => Err("--json is offered by crom blackbox, blackbox incidents and blackbox show".into()),
    }
}

fn incident_line(p: &Path) -> String {
    let name = p.file_name().unwrap_or_default().to_string_lossy().into_owned();
    let records = std::fs::read(p).map(|b| disk::decode(&b)).unwrap_or_default();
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
    let user = std::env::var("USER").unwrap_or_else(|_| "?".into());
    let host = std::fs::read_to_string("/proc/sys/kernel/hostname").unwrap_or_default();
    format!("{user}@{}", host.trim())
}

/// The daemon sleeps until something changes (D-96): told now.
fn tell(domain: &Domain) {
    if let Ok(bell) = crom_shm::Epoch::open(domain.shm_dir()) {
        bell.ring_daemon();
    }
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
