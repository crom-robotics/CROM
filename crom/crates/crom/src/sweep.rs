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

//! What processes that are gone left in a domain, taken away in one place (D-118): every
//! kind of leftover, and the rule that says it is one. The daemon sweeps when it starts and
//! as it runs; whoever lists never removes. (The endpoint records and the slots of dead
//! writers are the daemon's own: they also take back what it announced to the network.)

use crate::Domain;
use std::time::Duration;

/// How old the file of a trace asked of another machine is when nobody reads it any more.
const TRACE_FILE_LIFE: Duration = Duration::from_secs(600);

/// What a sweep took away.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Swept {
    /// Status pages of cycles of dead processes.
    pub status: usize,
    /// Traces of dead processes.
    pub traces: usize,
    /// Control pages of dead processes.
    pub controls: usize,
    /// Files half written by processes that died writing them.
    pub partials: usize,
    /// Other leftovers: marks of dead daemons, answers nobody waits for, old traces asked
    /// of other machines, leases of tools that are gone (D-191).
    pub others: usize,
}

impl Swept {
    /// How many files, in all.
    #[must_use]
    pub fn total(&self) -> usize {
        self.status + self.traces + self.controls + self.partials + self.others
    }
}

/// Takes away what processes that are gone left in `domain`.
pub fn domain(domain: &Domain) -> Swept {
    let mut swept = Swept::default();
    if let Ok(found) = crom_shm::scan_status(&domain.status_dir()) {
        swept.status = found.iter().filter(|(path, info)| !info.alive && std::fs::remove_file(path).is_ok()).count();
    }
    if let Ok(found) = crom_shm::scan_traces(&domain.trace_dir()) {
        swept.traces = found.iter().filter(|(path, r)| !r.alive() && std::fs::remove_file(path).is_ok()).count();
    }
    swept.controls = crom_shm::control::remove_dead_controls(&domain.control_dir());
    swept.partials =
        crom_shm::files::sweep_partials(domain.shm_dir()) + crom_shm::files::sweep_partials(&domain.endpoints_dir());
    swept.others = others(domain) + crate::daemon::sweep_observers(domain);
    swept
}

// The leftovers no other rule covers, at the top of the domain.
fn others(domain: &Domain) -> usize {
    let Ok(entries) = std::fs::read_dir(domain.shm_dir()) else { return 0 };
    let mailbox = domain.daemon_mailbox();
    let mailbox_name = mailbox.file_name().and_then(|n| n.to_str()).unwrap_or_default().to_string();
    let daemon_runs = crom_shm::FileLock::is_held(&domain.daemon_lock()).unwrap_or(true);
    let mut gone = 0;
    for entry in entries.flatten() {
        let name = entry.file_name();
        let Some(name) = name.to_str() else { continue };
        let leftover = if let Some(pid) = name.strip_prefix(".cromd-start-").and_then(|p| p.parse::<u32>().ok()) {
            // The mark of the time of a daemon that died before taking it away.
            !crom_shm::pid_runs(pid)
        } else if name.starts_with(&format!("{mailbox_name}.answer.")) {
            // Long answers of a daemon that is gone: nobody waits for them.
            !daemon_runs
        } else if name.starts_with(".cromd.trace.") {
            // A trace asked of another machine that its asker never took.
            entry
                .metadata()
                .and_then(|m| m.modified())
                .is_ok_and(|t| t.elapsed().is_ok_and(|age| age > TRACE_FILE_LIFE))
        } else {
            false
        };
        if leftover && std::fs::remove_file(entry.path()).is_ok() {
            gone += 1;
        }
    }
    gone
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_what_the_dead_left_is_taken_away() {
        let dir = std::path::PathBuf::from(format!("/dev/shm/crom-sweep-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let d = Domain::with_dir(0, &dir).unwrap();
        d.ensure_private().unwrap();
        let dead = 4_194_305u32;
        let mine = std::process::id();
        let touch = |name: &str| std::fs::write(dir.join(name), b"").unwrap();
        touch(&format!(".cromd-start-{dead}"));
        touch(&format!(".cromd-start-{mine}"));
        touch(".cromd.mailbox.answer.7");
        touch(".cromd.trace.123");
        touch(&format!(".cromd.mode.{dead}.0.partial"));
        touch(&format!(".cromd.mode.{mine}.0.partial"));
        std::fs::write(d.endpoints_dir().join(format!("x.ep.{dead}.4.partial")), b"").unwrap();
        touch(".modes");
        let swept = domain(&d);
        // No daemon holds the domain: its answers go; a recent trace stays.
        assert_eq!(swept, Swept { status: 0, traces: 0, controls: 0, partials: 2, others: 2 }, "{swept:?}");
        let mut left: Vec<String> =
            std::fs::read_dir(&dir).unwrap().flatten().map(|e| e.file_name().to_string_lossy().into_owned()).collect();
        left.retain(|n| !["endpoints", "status", "control", "lifelines", "observers", "trace"].contains(&n.as_str()));
        left.sort();
        let mut want = vec![
            format!(".cromd-start-{mine}"),
            format!(".cromd.mode.{mine}.0.partial"),
            ".cromd.trace.123".to_string(),
            ".modes".to_string(),
        ];
        want.sort();
        assert_eq!(left, want);
        assert_eq!(domain(&d).total(), 0, "a second sweep finds nothing");
        // An empty domain, or none at all.
        assert_eq!(domain(&Domain::with_dir(0, dir.join("none")).unwrap()), Swept::default());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
