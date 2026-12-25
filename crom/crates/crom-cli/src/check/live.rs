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

//! `crom check --live`: the components of a running domain, as descriptions would say
//! them. The ages each one accepts are not in the domain: freshness is not checked.

use super::{Component, Cycle, Port};
use crate::monitor::{fqn, View};
use crom::system::GraphKind;
use std::time::Duration;

// The components that are `crom` itself looking.
fn is_tool(fqn: &str) -> bool {
    fqn.starts_with("/crom_cli_")
}

fn program(pid: u32) -> Option<String> {
    std::fs::read_link(format!("/proc/{pid}/exe")).ok()?.file_name().map(|n| n.to_string_lossy().into_owned())
}

// What a port seen outside is in a description, as `crom::describe::port` says it of ours.
fn outside_port(kind: GraphKind, node: &str, name: &str, ros_type: &str) -> Option<(&'static str, String, String)> {
    let own = name.strip_prefix(node).is_some_and(|rest| rest.starts_with('/'));
    let standard = ["rcl_interfaces/", "lifecycle_msgs/"].iter().any(|p| ros_type.starts_with(p));
    if (own && standard) || matches!(name, "/rosout" | "/parameter_events") {
        return None;
    }
    let goal = |kind| {
        Some((
            kind,
            name.trim_end_matches("/_action/send_goal").to_string(),
            ros_type.trim_end_matches("_SendGoal").to_string(),
        ))
    };
    match (kind, name.contains("/_action/")) {
        (GraphKind::ServiceServer, true) if name.ends_with("/_action/send_goal") => goal("actions"),
        (GraphKind::ServiceClient, true) if name.ends_with("/_action/send_goal") => goal("action_clients"),
        (_, true) | (GraphKind::Node, _) => None,
        (GraphKind::Publisher, _) => Some(("outputs", name.to_string(), ros_type.to_string())),
        (GraphKind::Subscription, _) => Some(("inputs", name.to_string(), ros_type.to_string())),
        (GraphKind::ServiceServer, _) => Some(("services", name.to_string(), ros_type.to_string())),
        (GraphKind::ServiceClient, _) => Some(("clients", name.to_string(), ros_type.to_string())),
    }
}

/// The components of what `view` saw: those of this machine with their cycles, and the
/// ROS 2 nodes and components of other machines the daemon sees.
pub fn components(view: &View) -> Vec<Component> {
    let mut found: Vec<Component> = Vec::new();
    let place = |found: &mut Vec<Component>, fqn: &str, from: &str| -> usize {
        match found.iter().position(|c| c.fqn == fqn && c.from == from) {
            Some(i) => i,
            None => {
                found.push(Component { fqn: fqn.to_string(), from: from.to_string(), ..Component::default() });
                found.len() - 1
            }
        }
    };
    for r in view.records.iter().chain(&view.services).filter(|r| r.alive()) {
        let name = fqn(r);
        if is_tool(&name) {
            continue;
        }
        let i = place(&mut found, &name, &format!("pid {}", r.pid));
        found[i].program = found[i].program.take().or_else(|| program(r.pid));
        if let Some((kind, port, ros_type)) = crom::describe::port(r, &name) {
            let hash = if kind.starts_with("action") { String::new() } else { r.type_hash.to_string() };
            found[i]
                .ports
                .entry(kind.to_string())
                .or_default()
                .insert(port, Port { ros_type, hash, max_age: None, fixed: r.fixed, ..Port::default() });
        }
    }
    for info in &view.cycles {
        let i = place(&mut found, &info.name, &format!("pid {}", info.pid));
        let (period, deadline) =
            (Duration::from_nanos(info.status.period_ns), Duration::from_nanos(info.status.deadline_ns));
        if !period.is_zero() {
            // What crom ps shows of it, as a contract (D-167): its period, deadline, real time
            // (granted: whether it was asked as Try or Required is only in descriptions) and the
            // chain of a stage. What each cycle owns is only in descriptions.
            let mut contract = crom::contract::ExecutionContract::periodic(period);
            contract.deadline = Some(if deadline.is_zero() { period } else { deadline });
            if info.status.rt_priority > 0 {
                contract.executor.policy = crom::contract::Policy::Try;
                contract.executor.priority = i32::try_from(info.status.rt_priority).ok();
            }
            contract.identity.component = info.name.clone();
            contract.chains.extend(info.role.strip_prefix("chain ").map(str::to_string));
            found[i].cycles.push(Cycle {
                contract,
                // What it has taken at most so far: a measure, not a guarantee (D-99).
                measured: Some(Duration::from_nanos(info.status.max_step_ns)).filter(|d| !d.is_zero()),
                // And how late it started at most: what the declared jitter must cover (D-139).
                measured_late: Some(Duration::from_nanos(info.status.max_late_ns)).filter(|d| !d.is_zero()),
            });
        }
    }
    let local: Vec<String> = found.iter().map(|c| c.fqn.clone()).collect();
    for e in view.outside.iter().flat_map(|g| &g.entries) {
        if local.contains(&e.node) || is_tool(&e.node) {
            continue;
        }
        let from = if e.is_crom() { format!("machine {}", e.host) } else { "ROS 2".to_string() };
        let i = place(&mut found, &e.node, &from);
        found[i].ros2 = !e.is_crom();
        if let Some((kind, port, ros_type)) = outside_port(e.kind, &e.node, &e.name, &e.ros_type) {
            found[i].ports.entry(kind.to_string()).or_default().insert(port, Port { ros_type, ..Port::default() });
        }
    }
    found
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ports_seen_outside_are_named_as_descriptions_name_them() {
        let p = |k, n, t| outside_port(k, "/nav", n, t);
        assert_eq!(p(GraphKind::Publisher, "/cmd_vel", "geometry_msgs/msg/Twist").unwrap().0, "outputs");
        assert_eq!(p(GraphKind::Subscription, "/scan", "sensor_msgs/msg/LaserScan").unwrap().0, "inputs");
        assert_eq!(p(GraphKind::ServiceServer, "/reset", "std_srvs/srv/Empty").unwrap().0, "services");
        assert_eq!(p(GraphKind::ServiceClient, "/reset", "std_srvs/srv/Empty").unwrap().0, "clients");
        assert_eq!(
            p(GraphKind::ServiceServer, "/go/_action/send_goal", "a/action/Go_SendGoal"),
            Some(("actions", "/go".to_string(), "a/action/Go".to_string()))
        );
        assert_eq!(
            p(GraphKind::ServiceClient, "/go/_action/send_goal", "a/action/Go_SendGoal").unwrap().0,
            "action_clients"
        );
        // The rest of an action, what every node has, and the node itself: not ports.
        assert_eq!(p(GraphKind::Subscription, "/go/_action/feedback", "a/action/Go_FeedbackMessage"), None);
        assert_eq!(p(GraphKind::ServiceServer, "/go/_action/cancel_goal", "action_msgs/srv/CancelGoal"), None);
        assert_eq!(p(GraphKind::ServiceServer, "/nav/get_parameters", "rcl_interfaces/srv/GetParameters"), None);
        assert_eq!(p(GraphKind::Publisher, "/rosout", "rcl_interfaces/msg/Log"), None);
        assert_eq!(p(GraphKind::Publisher, "/parameter_events", "rcl_interfaces/msg/ParameterEvent"), None);
        assert_eq!(p(GraphKind::Node, "", ""), None);
        // Another node's parameter services are ports (a client of them).
        assert_eq!(
            p(GraphKind::ServiceClient, "/other/get_parameters", "rcl_interfaces/srv/GetParameters").unwrap().0,
            "clients"
        );
    }
}
