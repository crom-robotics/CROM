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

//! What crosses the border of the machine (D-77): an endpoint declared local never does,
//! and, if the machine says so, only the names it exports leave and only those it imports
//! enter. By default everything crosses, as before.
//!
//! Patterns are names with `*` for any run of characters (`/map*`, `/robot/*`). A topic of
//! an action (`/navigate/_action/feedback`) and the services of a node (its parameters)
//! go by the name of the action or of the service.

use crate::endpoint::{Direction, EndpointRecord};

/// The names that may leave and enter; `None` is all of them.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Policy {
    /// What may leave: topics written here, services served here.
    pub export: Option<Vec<String>>,
    /// What may enter: topics read here, services called from here.
    pub import: Option<Vec<String>>,
}

/// Why an endpoint stays on this machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kept {
    /// Declared local by its component.
    Local,
    /// Not in the export list of the machine.
    NotExported,
    /// Not in the import list of the machine.
    NotImported,
}

impl Kept {
    /// In words, for logs.
    pub fn why(self) -> &'static str {
        match self {
            Kept::Local => "declared local by its component",
            Kept::NotExported => "not in what this machine exports",
            Kept::NotImported => "not in what this machine imports",
        }
    }
}

/// Whether `pattern` (with `*` for any run of characters) covers `name`.
pub fn matches(pattern: &str, name: &str) -> bool {
    let parts: Vec<&str> = pattern.split('*').collect();
    if parts.len() == 1 {
        return pattern == name;
    }
    let (first, last) = (parts[0], parts[parts.len() - 1]);
    if !name.starts_with(first) || !name[first.len()..].ends_with(last) || name.len() < first.len() + last.len() {
        return false;
    }
    let mut rest = &name[first.len()..name.len() - last.len()];
    for middle in &parts[1..parts.len() - 1] {
        match rest.find(middle) {
            Some(at) => rest = &rest[at + middle.len()..],
            None => return false,
        }
    }
    true
}

/// The name a topic or service goes by for the policy: the action it is part of, if any.
pub fn policy_name(topic: &str) -> &str {
    match crate::names::kind_of(topic) {
        crate::names::NameKind::ActionPart(action) => action,
        _ => topic,
    }
}

/// Checks a pattern: a name from the root, with `*` where anything goes.
pub fn valid_pattern(pattern: &str) -> Result<(), String> {
    let ok = pattern.starts_with('/')
        && pattern.len() > 1
        && pattern.chars().all(|c| c.is_ascii_alphanumeric() || matches!(c, '/' | '_' | '*' | '~'));
    if ok {
        Ok(())
    } else {
        Err(format!("'{pattern}' is not a name from the root, with * where anything goes (as /map*)"))
    }
}

impl Policy {
    /// Reads a comma-separated list of patterns; an empty text is an empty list.
    pub fn list(text: &str) -> Result<Vec<String>, String> {
        let mut out = Vec::new();
        for p in text.split(',').map(str::trim).filter(|p| !p.is_empty()) {
            valid_pattern(p)?;
            out.push(p.to_string());
        }
        Ok(out)
    }

    /// Why `record` stays here, or `None` if it crosses.
    pub fn kept(&self, record: &EndpointRecord) -> Option<Kept> {
        if record.local {
            return Some(Kept::Local);
        }
        let name = policy_name(&record.topic);
        let allowed = |list: &Option<Vec<String>>| list.as_ref().map_or(true, |l| l.iter().any(|p| matches(p, name)));
        match record.direction {
            Direction::Publisher | Direction::ServiceServer if !allowed(&self.export) => Some(Kept::NotExported),
            Direction::Subscription | Direction::ServiceClient if !allowed(&self.import) => Some(Kept::NotImported),
            _ => None,
        }
    }

    /// Lines for the status file: `export <patterns>`, `import <patterns>` (`all`, or
    /// `nothing` for an empty list).
    pub fn describe(&self) -> String {
        let one = |l: &Option<Vec<String>>| match l {
            None => "all".to_string(),
            Some(l) if l.is_empty() => "nothing".to_string(),
            Some(l) => l.join(","),
        };
        format!("export {}\nimport {}\n", one(&self.export), one(&self.import))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crom_idl::TypeHash;

    fn record(direction: Direction, topic: &str, local: bool) -> EndpointRecord {
        EndpointRecord {
            start: 0,
            direction,
            pid: 1,
            namespace: "/".into(),
            node: "n".into(),
            topic: topic.into(),
            ros_type: "std_msgs/msg/String".into(),
            type_hash: TypeHash::parse(&format!("RIHS01_{}", "0".repeat(64))).unwrap(),
            capacity: 1,
            limit: 0,
            fixed: false,
            grown: 0,
            depth: 1,
            reliable: true,
            transient_local: false,
            byte_buffer: false,
            slot: if direction == Direction::Publisher { "1-0".into() } else { String::new() },
            local,
            integrity: false,
            valid_for_ns: 0,
        }
    }

    #[test]
    fn patterns() {
        assert!(matches("/scan", "/scan"));
        assert!(!matches("/scan", "/scan2"));
        assert!(matches("/map*", "/map"));
        assert!(matches("/map*", "/map_updates"));
        assert!(matches("/robot/*", "/robot/odom"));
        assert!(!matches("/robot/*", "/robot"));
        assert!(matches("*", "/anything/at/all"));
        assert!(matches("/a*b*c", "/aXbYc"));
        assert!(!matches("/a*b*c", "/aXcYb"));
        assert!(!matches("/ab*ba", "/aba"), "the two ends may not overlap");
        assert!(matches("/a**", "/a"));
    }

    #[test]
    fn valid_patterns_and_lists() {
        assert_eq!(Policy::list("/odom, /scan ,/map*").unwrap(), ["/odom", "/scan", "/map*"]);
        assert!(Policy::list("").unwrap().is_empty());
        assert!(Policy::list(" , ").unwrap().is_empty());
        for bad in ["odom", "/", "/a b", "/x;y", "/é"] {
            assert!(Policy::list(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn what_stays_and_why() {
        let open = Policy::default();
        assert_eq!(open.kept(&record(Direction::Publisher, "/cmd_vel", false)), None);
        assert_eq!(open.kept(&record(Direction::Publisher, "/cmd_vel", true)), Some(Kept::Local));
        assert_eq!(open.kept(&record(Direction::Subscription, "/cmd_vel", true)), Some(Kept::Local));

        let p = Policy {
            export: Some(vec!["/odom".into(), "/map*".into(), "/navigate".into()]),
            import: Some(vec!["/goal_pose".into()]),
        };
        assert_eq!(p.kept(&record(Direction::Publisher, "/odom", false)), None);
        assert_eq!(p.kept(&record(Direction::Publisher, "/map_updates", false)), None);
        assert_eq!(p.kept(&record(Direction::Publisher, "/cmd_vel", false)), Some(Kept::NotExported));
        // Reading /odom is importing it: not in the list.
        assert_eq!(p.kept(&record(Direction::Subscription, "/odom", false)), Some(Kept::NotImported));
        assert_eq!(p.kept(&record(Direction::Subscription, "/goal_pose", false)), None);
        // Services: served is exported, called is imported.
        assert_eq!(p.kept(&record(Direction::ServiceServer, "/reset", false)), Some(Kept::NotExported));
        assert_eq!(p.kept(&record(Direction::ServiceClient, "/goal_pose", false)), None);
        // An action goes by its name.
        assert_eq!(p.kept(&record(Direction::Publisher, "/navigate/_action/feedback", false)), None);
        assert_eq!(p.kept(&record(Direction::ServiceServer, "/navigate/_action/send_goal", false)), None);
        // Local wins over any list.
        assert_eq!(p.kept(&record(Direction::Publisher, "/odom", true)), Some(Kept::Local));
        // Nothing in the list: nothing crosses.
        let closed = Policy { export: Some(vec![]), import: Some(vec![]) };
        assert_eq!(closed.kept(&record(Direction::Publisher, "/odom", false)), Some(Kept::NotExported));
        assert_eq!(closed.describe(), "export nothing\nimport nothing\n");
        assert_eq!(open.describe(), "export all\nimport all\n");
        assert_eq!(p.describe(), "export /odom,/map*,/navigate\nimport /goal_pose\n");
    }
}
