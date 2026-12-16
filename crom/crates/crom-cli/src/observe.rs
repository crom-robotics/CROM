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

//! The tools look outside this machine through the daemon of the domain (D-95): they
//! start it if it is not there, as a component does, and keep it while they are used,
//! so that watching a robot from a laptop needs nothing but the commands.

use crate::Command;
use crom_core::domain::Domain;
use std::time::{Duration, Instant};

/// Whether a command looks at what is outside this machine (ROS 2 nodes, other machines).
pub fn looks_outside(command: &Command) -> bool {
    matches!(
        command,
        Command::NodeList
            | Command::TopicList { .. }
            | Command::TopicInfo { .. }
            | Command::TopicEcho { .. }
            | Command::TopicHz { .. }
            | Command::Ps { .. }
            | Command::Top { .. }
            | Command::Graph { .. }
            | Command::Remap { .. }
            | Command::Why { .. }
            | Command::ServiceList { .. }
            | Command::ActionList { .. }
            | Command::Param { .. }
            | Command::LifecycleList
            | Command::LifecycleGet { .. }
            | Command::LifecycleSet { .. }
            | Command::BagRecord { .. }
            | Command::BagPlay(_)
            | Command::Clock
            | Command::Trace { machine: Some(_), .. }
            | Command::Mode(_)
    )
}

/// Says that the tools look outside now, and starts the daemon if there is none
/// (`CROM_AUTOSTART=0` still says no). One just started is given `ready_within` to reach
/// the router and hear of what is there; returns whether one was started.
pub fn observe(domain: &Domain, ready_within: Duration) -> bool {
    let _ = std::fs::create_dir_all(domain.shm_dir());
    touch(&domain.observed_mark());
    if !crom::daemon::ensure_running(domain) {
        return false;
    }
    wait_ready(domain, ready_within);
    true
}

/// Says that the tools have just looked when it goes: kept for the length of a command,
/// which may take a while (an echo, a recording), so that the daemon counts from its last
/// use, however the command ends.
pub struct Using(Domain);

impl Using {
    /// Kept while a command that looks outside runs.
    pub fn new(domain: &Domain) -> Self {
        Using(domain.clone())
    }
}

impl Drop for Using {
    fn drop(&mut self) {
        touch(&self.0.observed_mark());
    }
}

// The mark the daemon reads: its time is when the tools last looked.
fn touch(path: &std::path::Path) {
    if let Ok(file) = std::fs::OpenOptions::new().create(true).truncate(false).write(true).open(path) {
        let _ = file.set_modified(std::time::SystemTime::now());
    }
}

// A daemon just started is ready once it says whether it reaches the router and, if it
// does, a moment later (what is outside arrives right after the router is reached).
fn wait_ready(domain: &Domain, within: Duration) {
    let end = Instant::now() + within;
    let network = domain.daemon_network();
    while Instant::now() < end {
        // Waiting is using it: it must not leave meanwhile.
        touch(&domain.observed_mark());
        if let Ok(said) = std::fs::read_to_string(&network) {
            if said.contains("router reached") {
                std::thread::sleep(Duration::from_millis(700).min(end.saturating_duration_since(Instant::now())));
                return;
            }
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}
