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

//! Who uses a domain now (D-118): its daemon, and the processes alive with a component in
//! it, with ports or with cycles only. The one answer; each who asks decides what it means
//! (another format of the store refused, a daemon started on demand that stays...).

use crate::Domain;
use std::collections::BTreeSet;

/// Who uses a domain.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct Users {
    /// A daemon holds it.
    pub daemon: bool,
    /// The processes alive with a component in it.
    pub processes: BTreeSet<u32>,
}

impl Users {
    /// Whether anybody uses it.
    #[must_use]
    pub fn any(&self) -> bool {
        self.daemon || !self.processes.is_empty()
    }
}

/// Who uses `domain` now.
pub fn of(domain: &Domain) -> Users {
    let mut processes: BTreeSet<u32> = crom_core::endpoint::scan(&domain.endpoints_dir())
        .unwrap_or_default()
        .into_iter()
        .filter_map(|(_, r)| r.ok())
        .filter(crom_core::endpoint::EndpointRecord::alive)
        .map(|r| r.pid)
        .collect();
    // A component with cycles and no ports is in the domain too.
    processes.extend(
        crom_shm::scan_status(&domain.status_dir())
            .unwrap_or_default()
            .into_iter()
            .filter(|(_, s)| s.alive)
            .map(|(_, s)| s.pid),
    );
    // A lock that cannot be looked at: taken as held (in doubt, the domain is in use).
    let daemon = crom_shm::FileLock::is_held(&domain.daemon_lock()).unwrap_or(true);
    Users { daemon, processes }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crom_core::endpoint::{Direction, EndpointFile, EndpointRecord};

    fn record(pid: u32) -> EndpointRecord {
        let text = format!(
            "direction=sub\npid={pid}\nnamespace=/\nnode=n\ntopic=/t\ntype=a/msg/B\nhash=RIHS01_{}\n\
             capacity=8\ndepth=1\nreliable=true\ntransient_local=false\nbyte_buffer=false\nslot=\n",
            "0".repeat(64)
        );
        EndpointRecord::parse(&text).unwrap()
    }

    #[test]
    fn the_live_processes_with_a_component_use_the_domain() {
        let dir = std::path::PathBuf::from(format!("/dev/shm/crom-users-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let d = Domain::with_dir(0, &dir).unwrap();
        assert_eq!(of(&d), Users::default());
        d.ensure_private().unwrap();
        assert!(!of(&d).any());
        let dead = EndpointFile::publish(&d.endpoints_dir(), &record(4_194_305)).unwrap();
        assert!(!of(&d).any(), "a record of a dead process is nobody");
        let mine = EndpointFile::publish(&d.endpoints_dir(), &record(std::process::id())).unwrap();
        let users = of(&d);
        assert_eq!(users.processes.iter().copied().collect::<Vec<_>>(), [std::process::id()]);
        assert!(!users.daemon && users.any());
        assert_eq!(record(1).direction, Direction::Subscription);
        drop((dead, mine));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
