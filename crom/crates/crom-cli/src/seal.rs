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

//! `crom seal`: a domain where only what was sealed runs (D-48), and what it says of itself.

use crom::sealed::{self, Sealed};
use crom::Domain;
use std::fmt::Write as _;
use std::path::PathBuf;

/// What `crom seal` was asked for.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Request {
    /// `seal`: how the domain is.
    Status,
    /// `seal <file> [--machine M]`.
    Seal {
        /// The seal (`crom check --seal`).
        file: PathBuf,
        /// The machine of the system this one is.
        machine: Option<String>,
    },
    /// `seal --off`.
    Off,
}

/// Reads the arguments after `seal`.
pub fn parse(args: &[&str]) -> Result<Request, String> {
    from(&crate::grammar::read(&[&["seal"], args].concat())?)
}

/// What `crom seal` asks for, from what the grammar read.
pub fn from(p: &crate::grammar::Parsed<'_>) -> Result<Request, String> {
    let (file, machine, off) = (p.arg(0).map(PathBuf::from), p.text("--machine").map(str::to_string), p.has("--off"));
    match (file, off) {
        (Some(_), true) => Err("seal: a file or --off, not both".into()),
        (None, _) if machine.is_some() => Err("seal: --machine goes with a file".into()),
        (None, true) => Ok(Request::Off),
        (Some(file), false) => Ok(Request::Seal { file, machine }),
        (None, false) => Ok(Request::Status),
    }
}

/// Runs a request: what it says.
pub fn run(request: &Request, domain: &Domain) -> Result<String, String> {
    let done = run_asked(request, domain);
    let changed = match request {
        Request::Off => Some("lift".to_string()),
        Request::Seal { file, .. } => Some(format!("seal with {}", file.display())),
        Request::Status => None,
    };
    if let Some(detail) = changed {
        let result = crom::audit::result_of(&done);
        crom::audit::note(domain, "seal", "this domain", &detail, &result, &crom::audit::this_process());
    }
    done
}

fn run_asked(request: &Request, domain: &Domain) -> Result<String, String> {
    match request {
        Request::Status => Ok(status(domain)),
        Request::Off => Ok(if sealed::unseal(domain)? {
            format!("domain {}: the seal is lifted: anything may run again\n", domain.id())
        } else {
            format!("domain {} was not sealed\n", domain.id())
        }),
        Request::Seal { file, machine } => {
            let text = std::fs::read_to_string(file).map_err(|e| format!("cannot read {}: {e}", file.display()))?;
            let s = Sealed::parse(&text).map_err(|e| format!("{}: {e}", file.display()))?;
            let machine =
                sealed::machine_for(&s, machine.as_deref()).map_err(|e| format!("seal: {e} with --machine"))?;
            sealed::seal(domain, &s, &machine)?;
            let mut said = format!("domain {} sealed as {machine}\n{}", domain.id(), status(domain));
            if !sealed::runs_on(&s, &machine) {
                let mut machines: Vec<&str> = s.components.values().map(|c| c.machine.as_str()).collect();
                machines.sort_unstable();
                machines.dedup();
                said.push_str(&format!(
                    "  ~ no component of the seal runs on {machine} (they run on: {}): every CROM component is refused \
                     here\n",
                    machines.join(", ")
                ));
            }
            Ok(said)
        }
    }
}

/// The line `crom ps` starts with in a sealed domain; `None` in one that is not.
pub fn ps_line(domain: &Domain) -> Option<String> {
    match sealed::of_domain(domain) {
        Ok(None) => None,
        Ok(Some(s)) => {
            let machine = s.machine.clone().unwrap_or_default();
            let missing = missing(domain, &s, &machine);
            let state = if missing.is_empty() {
                "complete".to_string()
            } else {
                format!("incomplete: {} not running", missing.join(", "))
            };
            let refused = sealed::refusals(domain).len();
            let refused = if refused == 0 { String::new() } else { format!("; {refused} refused (crom seal)") };
            Some(format!("sealed {} as {machine}: {state}{refused}\n", sealed::short(&s.fingerprint())))
        }
        Err(e) => Some(format!("sealed, and {e}: everything new is refused\n")),
    }
}

// The components of the seal that run on `machine` and are not running.
fn missing(domain: &Domain, s: &Sealed, machine: &str) -> Vec<String> {
    let running: Vec<String> = crom::remote::ports_here(domain, machine).into_iter().map(|c| c.node).collect();
    s.components
        .iter()
        .filter(|(_, c)| c.machine == machine)
        .map(|(n, _)| n.clone())
        .filter(|n| !running.contains(n))
        .collect()
}

/// `crom seal`: how the domain is, and the last things refused.
pub fn status(domain: &Domain) -> String {
    let Some(line) = ps_line(domain) else { return format!("domain {} is not sealed\n", domain.id()) };
    let mut out = line;
    if let Ok(Some(s)) = sealed::of_domain(domain) {
        let _ = writeln!(out, "  fingerprint {}", s.fingerprint());
    }
    let refused = sealed::refusals(domain);
    for (pid, node, why) in refused.iter().rev().take(5).rev() {
        let _ = writeln!(out, "  refused (pid {pid}) {node}: {why}");
    }
    out
}
