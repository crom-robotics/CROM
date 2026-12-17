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

//! What the daemon of a domain says of itself, for the tools (D-118): one type for whoever
//! writes it (cromd) and whoever reads it (`crom`), so that the two never read it apart.

use crate::Domain;
use crom_core::policy::Policy;
use crom_core::record::{self, Writer};

/// Whether the daemon reaches the router, where, with which security, and what it lets
/// leave and enter the machine.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct NetworkStatus {
    /// Whether it is connected to a router.
    pub reached: bool,
    /// Where it looks for it.
    pub at: String,
    /// The security it started with.
    pub security: String,
    /// The security it would take if started again, when it changed.
    pub restart: Option<String>,
    /// What it lets leave and enter the machine (D-77).
    pub policy: Policy,
}

fn list(l: &Option<Vec<String>>) -> String {
    match l {
        None => "all".to_string(),
        Some(l) if l.is_empty() => "nothing".to_string(),
        Some(l) => l.join(","),
    }
}

fn unlist(text: &str) -> Option<Vec<String>> {
    match text {
        "all" => None,
        "nothing" => Some(Vec::new()),
        names => Some(names.split(',').map(str::to_string).collect()),
    }
}

impl NetworkStatus {
    /// As its file holds it.
    pub fn encode(&self) -> String {
        let mut w = Writer::new("daemon-network", 1);
        w.line(&["router", record::flag_text(self.reached)])
            .line(&["at", &self.at])
            .line(&["security", &self.security])
            .line(&["export", &list(&self.policy.export)])
            .line(&["import", &list(&self.policy.import)]);
        if let Some(restart) = &self.restart {
            w.line(&["restart", restart]);
        }
        w.finish()
    }

    /// What [`NetworkStatus::encode`] wrote; `None` if it is not that.
    pub fn decode(text: &str) -> Option<NetworkStatus> {
        let (_, lines) = record::read(text, "daemon-network", 1).ok()?;
        let mut out = NetworkStatus::default();
        let mut seen = false;
        for line in &lines {
            let [key, value] = line.fields.as_slice() else { return None };
            match key.as_str() {
                "router" => {
                    seen = true;
                    out.reached = record::flag(value).ok()?;
                }
                "at" => out.at = value.clone(),
                "security" => out.security = value.clone(),
                "restart" => out.restart = Some(value.clone()),
                "export" => out.policy.export = unlist(value),
                "import" => out.policy.import = unlist(value),
                _ => return None,
            }
        }
        seen.then_some(out)
    }

    /// What the daemon of `domain` says, while one holds it (what a daemon that died said is
    /// not read).
    pub fn read(domain: &Domain) -> Option<NetworkStatus> {
        if !crate::daemon::held(domain) {
            return None;
        }
        NetworkStatus::decode(&std::fs::read_to_string(domain.daemon_network()).ok()?)
    }

    /// Says it in `domain` (the daemon).
    pub fn write(&self, domain: &Domain) -> std::io::Result<()> {
        crom_shm::files::write_atomic(&domain.daemon_network(), self.encode().as_bytes(), crom_shm::files::Durable::No)
    }
}

/// Which clock the daemon keeps and why, the time common to the machines, and how far the
/// clocks of the publishers outside are.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ClockReport {
    /// What it keeps, and why.
    pub said: String,
    /// The common time (D-27), when it takes part in it.
    pub common: Option<String>,
    /// One line per publisher outside whose clock it watches.
    pub outside: Vec<String>,
}

impl ClockReport {
    /// As its file holds it.
    pub fn encode(&self) -> String {
        let mut w = Writer::new("daemon-clock", 1);
        w.line(&["said", &self.said]);
        if let Some(common) = &self.common {
            w.line(&["common", common]);
        }
        for o in &self.outside {
            w.line(&["outside", o]);
        }
        w.finish()
    }

    /// What [`ClockReport::encode`] wrote; `None` if it is not that.
    pub fn decode(text: &str) -> Option<ClockReport> {
        let (_, lines) = record::read(text, "daemon-clock", 1).ok()?;
        let mut out = ClockReport::default();
        for line in &lines {
            let [key, value] = line.fields.as_slice() else { return None };
            match key.as_str() {
                "said" => out.said = value.clone(),
                "common" => out.common = Some(value.clone()),
                "outside" => out.outside.push(value.clone()),
                _ => return None,
            }
        }
        Some(out)
    }

    /// What the daemon of `domain` says, while one holds it.
    pub fn read(domain: &Domain) -> Option<ClockReport> {
        if !crate::daemon::held(domain) {
            return None;
        }
        ClockReport::decode(&std::fs::read_to_string(domain.daemon_clock()).ok()?)
    }

    /// Says it in `domain` (the daemon).
    pub fn write(&self, domain: &Domain) -> std::io::Result<()> {
        crom_shm::files::write_atomic(&domain.daemon_clock(), self.encode().as_bytes(), crom_shm::files::Durable::No)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_the_daemon_says_of_its_clock_reads_back() {
        let c = ClockReport {
            said: "auto: follows /clock\tfrom /sim".into(),
            common: Some("follows robot-a: 1.2 ms apart".into()),
            outside: vec!["/odom from robot-b: 3 ms behind".into(), "/scan".into()],
        };
        assert_eq!(ClockReport::decode(&c.encode()), Some(c));
        let bare = ClockReport { said: "pinned to the system's".into(), ..Default::default() };
        assert_eq!(ClockReport::decode(&bare.encode()), Some(bare));
        assert_eq!(ClockReport::decode("crom-daemon-network\t1\n"), None);
    }

    #[test]
    fn what_the_daemon_says_of_the_network_reads_back() {
        let n = NetworkStatus {
            reached: true,
            at: "tcp/10.0.0.2:7447".into(),
            security: "on (crom security)".into(),
            restart: Some("off".into()),
            policy: Policy { export: Some(vec!["/odom".into(), "/scan".into()]), import: Some(vec![]) },
        };
        assert_eq!(NetworkStatus::decode(&n.encode()), Some(n.clone()));
        let plain = NetworkStatus { reached: false, restart: None, policy: Policy::default(), ..n };
        assert_eq!(NetworkStatus::decode(&plain.encode()), Some(plain));
        assert_eq!(NetworkStatus::decode("crom-daemon-network\t1\nat\tx\n"), None, "no router line");
        assert_eq!(NetworkStatus::decode("router reached\n"), None, "the old text");
    }
}
