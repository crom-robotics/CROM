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
//! start it if it is not there, as a component does, and keep it while they are used
//! (D-191), so that watching a robot from a laptop needs nothing but the commands.

use crate::Command;
use crom::Domain;
use std::time::Duration;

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

/// Looks outside for as long as it is kept (a lease, D-191): the daemon is started if
/// there is none (`CROM_AUTOSTART=0` still says no) and stays while the command runs, and
/// a while after. One just started is given `ready_within` to reach the router and hear
/// of what is there.
pub fn observe(domain: &Domain, ready_within: Duration) -> crom::daemon::Observing {
    let observing = crom::daemon::Observing::start(domain);
    observing.wait_ready(ready_within);
    observing
}
