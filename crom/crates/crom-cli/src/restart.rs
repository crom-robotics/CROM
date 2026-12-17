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

//! `crom restart` (D-112): the components the daemon puts back to work when they fall, how
//! often it did, and which are lost.

use crom::supervise::{Said, Table};
use crom::Domain;
use crom::DomainTable as _;
use std::time::Duration;

/// What `crom restart` is asked.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Request {
    /// The components looked after, and how they are.
    Show,
    /// Check the system and give its restarts to the domain.
    Load {
        /// The file of the system (`crom.system.yaml` if none).
        file: Option<std::path::PathBuf>,
        /// How long each process has to say what it declares.
        timeout: Duration,
    },
    /// Nothing looked after any more.
    Clear,
}

/// `crom restart ...` from its words.
pub fn parse(words: &[&str]) -> Result<Request, String> {
    match words {
        [] => Ok(Request::Show),
        ["clear"] => Ok(Request::Clear),
        ["load", rest @ ..] => {
            let (mut file, mut timeout) = (None, Duration::from_secs(10));
            let mut it = rest.iter();
            while let Some(word) = it.next() {
                match *word {
                    "--timeout" => {
                        let v = it.next().ok_or("restart load: --timeout needs seconds")?;
                        timeout = v
                            .parse::<f64>()
                            .ok()
                            .filter(|s| s.is_finite() && *s > 0.0 && *s <= 600.0)
                            .map(Duration::from_secs_f64)
                            .ok_or(format!("restart load: --timeout '{v}' is not seconds, up to 600"))?;
                    }
                    w if !w.starts_with('-') && file.is_none() => file = Some(std::path::PathBuf::from(w)),
                    w => return Err(format!("restart load: unexpected argument '{w}'")),
                }
            }
            Ok(Request::Load { file, timeout })
        }
        [w, ..] => Err(format!("restart: expected load or clear, not '{w}'")),
    }
}

// The daemon sleeps until something changes (D-96): told now.
fn tell(domain: &Domain) {
    if let Ok(bell) = crom_shm::Epoch::open(domain.shm_dir()) {
        bell.ring_daemon();
    }
}

/// `crom restart`, of `domain`: what it says, or why not.
pub fn run(request: &Request, domain: &Domain) -> Result<String, String> {
    match request {
        Request::Show => {
            let table = Table::read(domain)?.ok_or("nothing is restarted in this domain (crom restart load)")?;
            Ok(show(&table, &Said::read(domain)))
        }
        Request::Clear => {
            Table::remove(domain).map_err(|e| format!("cannot take the restarts away: {e}"))?;
            tell(domain);
            Ok("nothing restarted any more: what falls stays down\n".to_string())
        }
        Request::Load { file, timeout } => {
            let file = file.clone().unwrap_or_else(|| std::path::PathBuf::from(crate::deploy::system::FILE));
            let system = crate::deploy::load(&file)?;
            if system.restart.components.is_empty() {
                return Err(format!("{} declares no restarts (restart:)", file.display()));
            }
            let (report, errors, _) = crate::check::checked(Some(&system), &file, &[], *timeout)?;
            if errors > 0 {
                return Err(format!("{report}not loaded: the system does not fit together"));
            }
            system.restart.write(domain).map_err(|e| format!("cannot write the restarts: {e}"))?;
            tell(domain);
            Ok(format!("{report}{}", show(&system.restart, &[])))
        }
    }
}

/// The components looked after: their policy and, as the daemon says, how they are.
pub fn show(table: &Table, said: &[Said]) -> String {
    let mut out = String::new();
    for (component, p) in &table.components {
        let now = match said.iter().find(|s| &s.component == component) {
            Some(Said { lost: Some(why), .. }) => format!("lost ({why})"),
            Some(s) => format!("{} restart(s) in the window", s.restarts),
            None => "not looked after yet (no cromd)".to_string(),
        };
        out.push_str(&format!(
            "{component}: up to {} restart(s) in {} s, {} s to come back: {now}\n",
            p.max,
            p.within.as_secs(),
            p.grace.as_secs()
        ));
    }
    out
}

/// The line `crom ps` adds when the daemon looks after restarts: how many in the window,
/// and which are lost.
pub fn ps_line(domain: &Domain) -> Option<String> {
    Table::read(domain).ok().flatten()?;
    let said = Said::read(domain);
    if said.is_empty() {
        return Some("restart: none yet (no cromd looks after them)\n".to_string());
    }
    Some(format!("restart: {}\n", said.iter().map(Said::text).collect::<Vec<_>>().join(", ")))
}
