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

//! The keys CROM uses on Zenoh beyond the data of rmw_zenoh, and the patterns that cover them
//! (D-118): made in one place, for whoever uses them (the daemon) and whoever grants them (the
//! access rules of `crom security`). A key and the pattern that grants it never drift apart:
//! a test matches each against the other.

/// Where daemons rewire the components of their machine.
pub const REWIRE_PREFIX: &str = "@crom_rewire";
/// Where daemons say and change the mode of their machine.
pub const MODES_PREFIX: &str = "@crom_modes";
/// What the services of an action are called below its name.
pub const ACTION_PART: &str = "_action";

/// The key of rewiring `node` (its full name) through the daemon of session `session`.
pub fn rewire_key(domain: u32, session: &str, node: &str) -> String {
    format!("{REWIRE_PREFIX}/{domain}/{session}{node}")
}

/// The key of `what` (`look` or `set`) of the modes of machine `host`.
pub fn modes_key(domain: u32, session: &str, host: &str, what: &str) -> String {
    format!("{MODES_PREFIX}/{domain}/{session}/{host}/{what}")
}

/// The keys of the data of the ROS 2 names of a pattern under rmw_zenoh:
/// `<domain>/<name>/<dds type>/<hash>[/...]`. The chunk of the type (it always has `dds_`)
/// anchors it: allowing `/odom` does not allow `/odom/raw`. A `*` stays within one level of
/// the name, but a trailing one also covers the levels below (`/map*`, `/robot/*`).
pub fn data_pattern(pattern: &str) -> String {
    let name = pattern.trim_start_matches('/');
    // A chunk that is only `*` is `*` (Zenoh refuses a lone `$*`).
    let chunks: Vec<String> =
        name.split('/').map(|c| if c == "*" { "*".to_string() } else { c.replace('*', "$*") }).collect();
    let deeper = if pattern.ends_with('*') { "/**" } else { "" };
    format!("*/{}{deeper}/$*dds_$*/*/**", chunks.join("/"))
}

/// The keys of the service called `leaf` of any node, at any depth (`get_parameters` of
/// every node): what a role that only looks may call (D-140).
pub fn service_anywhere(leaf: &str) -> String {
    format!("*/**/{leaf}/$*dds_$*/*/**")
}

/// The names of the services (or topics) of the actions of a pattern of names.
pub fn action_pattern(pattern: &str) -> String {
    format!("{}/{ACTION_PART}/*", pattern.trim_end_matches('*'))
}

/// The keys of rewiring the components of a pattern of names (a `*` stays within one level,
/// a trailing one also covers the levels below: `/nav/*`).
pub fn rewire_pattern(pattern: &str) -> String {
    let name = pattern.trim_start_matches('/');
    let chunks: Vec<String> =
        name.split('/').map(|c| if c == "*" { "*".to_string() } else { c.replace('*', "$*") }).collect();
    let deeper = if pattern.ends_with('*') { "/**" } else { "" };
    format!("{REWIRE_PREFIX}/*/*/{}{deeper}", chunks.join("/"))
}

/// The keys of `what` of the modes of the machines of a pattern (`*`: all).
pub fn modes_pattern(machines: &str, what: &str) -> String {
    let machine = if machines == "*" { "*".to_string() } else { machines.replace('*', "$*") };
    format!("{MODES_PREFIX}/*/*/{machine}/{what}")
}

/// Every key of a prefix.
pub fn all_of(prefix: &str) -> String {
    format!("{prefix}/**")
}

/// Whether key expression `pattern` covers `key`, as Zenoh matches them: chunks between
/// `/`, `*` one chunk, `**` any number of them, `$*` any part of a chunk. For the tests that
/// hold the keys and their patterns together, and for whoever checks an access rule.
pub fn covers(pattern: &str, key: &str) -> bool {
    fn chunks(text: &str) -> Vec<&str> {
        text.split('/').collect()
    }
    fn chunk(p: &str, k: &str) -> bool {
        if p == "*" {
            return !k.is_empty() && !k.starts_with('@');
        }
        let parts: Vec<&str> = p.split("$*").collect();
        if parts.len() == 1 {
            return p == k;
        }
        let (first, last) = (parts[0], parts[parts.len() - 1]);
        if !k.starts_with(first) || !k[first.len()..].ends_with(last) || k.len() < first.len() + last.len() {
            return false;
        }
        let mut rest = &k[first.len()..k.len() - last.len()];
        for middle in &parts[1..parts.len() - 1] {
            match rest.find(middle) {
                Some(at) => rest = &rest[at + middle.len()..],
                None => return false,
            }
        }
        true
    }
    fn walk(p: &[&str], k: &[&str]) -> bool {
        match (p.first(), k.first()) {
            (None, None) => true,
            (Some(&"**"), _) => walk(&p[1..], k) || (!k.is_empty() && !k[0].starts_with('@') && walk(p, &k[1..])),
            (Some(pc), Some(kc)) => chunk(pc, kc) && walk(&p[1..], &k[1..]),
            _ => false,
        }
    }
    walk(&chunks(pattern), &chunks(key))
}

#[cfg(test)]
mod tests {
    use super::*;

    // Every pattern that grants a key covers the key the daemon makes, and nothing beside.
    // (The data keys of rmw_zenoh against their patterns: in crom-zenoh, which makes them.)
    #[test]
    fn the_keys_and_the_patterns_that_grant_them_go_together() {
        let data = |name: &str| format!("3/{name}/nav_msgs::msg::dds_::Odometry_/RIHS01_00");
        assert!(covers(&data_pattern("/odom"), &data("odom")));
        assert!(!covers(&data_pattern("/odom"), &data("odom/raw")), "a name is not its levels below");
        // Every name, at any depth (what a viewer reads), with no lone `$*` in it.
        assert!(covers(&data_pattern("/*"), &data("odom")) && covers(&data_pattern("/*"), &data("robot/arm/joints")));
        assert!(!data_pattern("/*").contains("/$*/") && !data_pattern("/robot/*/x").contains("/$*/"));
        assert!(
            covers(&data_pattern("/robot/*/x"), &data("robot/a/x"))
                && !covers(&data_pattern("/robot/*/x"), &data("robot/a/y"))
        );
        // A service of any node: get_parameters of any of them, not set_parameters.
        let service = |name: &str| format!("0/{name}/rcl_interfaces::srv::dds_::GetParameters_/RIHS01_00");
        assert!(covers(&service_anywhere("get_parameters"), &service("nav/planner/get_parameters")));
        assert!(covers(&service_anywhere("get_parameters"), &service("heater/get_parameters")));
        assert!(!covers(&service_anywhere("get_parameters"), &service("heater/set_parameters")));
        assert!(covers(&rewire_pattern("/nav/*"), &rewire_key(3, "abc", "/nav/planner")));
        assert!(covers(&rewire_pattern("/planner"), &rewire_key(0, "abc", "/planner")));
        assert!(!covers(&rewire_pattern("/planner"), &rewire_key(0, "abc", "/controller")));
        assert!(covers(&modes_pattern("robot-*", "set"), &modes_key(3, "s", "robot-a", "set")));
        assert!(!covers(&modes_pattern("robot-*", "set"), &modes_key(3, "s", "robot-a", "look")));
        assert!(covers(&modes_pattern("*", "look"), &modes_key(3, "s", "any", "look")));
        assert!(covers(&all_of(REWIRE_PREFIX), &rewire_key(1, "s", "/a/b")));
        assert!(covers(&all_of(MODES_PREFIX), &modes_key(1, "s", "h", "set")));
        // `**` and `*` do not cover a chunk that starts with `@`.
        assert!(!covers("**", &rewire_key(1, "s", "/a")));
        assert!(covers("a/$*b$*/c", "a/xxbyy/c") && !covers("a/$*b$*/c", "a/xxyy/c"));
    }
}
