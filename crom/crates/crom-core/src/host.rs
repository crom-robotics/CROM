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

//! The name of this machine, one way (D-118): the certificate of the machine, its access
//! rules, the keys of its daemon and of its modes all say the same name.

/// The host name of this machine as the system says it, trimmed (empty if it says none).
pub fn raw_hostname() -> String {
    std::fs::read_to_string("/proc/sys/kernel/hostname").map(|h| h.trim().to_string()).unwrap_or_default()
}

/// The name of a machine as CROM says it: `given`, or this machine's host name, with
/// what does not fit in a key, a file name or a certificate (`[A-Za-z0-9._-]` only) turned
/// into `_`; `unknown` when there is nothing.
pub fn machine_label(given: Option<&str>) -> String {
    let name = given.map_or_else(raw_hostname, str::to_string);
    let label: String = name
        .trim()
        .chars()
        .map(|c| if c.is_ascii_alphanumeric() || c == '-' || c == '_' || c == '.' { c } else { '_' })
        .collect();
    if label.is_empty() {
        "unknown".to_string()
    } else {
        label
    }
}

/// Who acts from this machine: `<user>@<machine>` (`?` for a user the environment does not
/// say).
pub fn operator() -> String {
    let user = std::env::var("USER").ok().filter(|u| !u.is_empty()).unwrap_or_else(|| "?".into());
    format!("{user}@{}", machine_label(None))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_machine_has_one_name_that_fits_everywhere() {
        assert_eq!(machine_label(Some("robot-a.lab_1")), "robot-a.lab_1");
        assert_eq!(machine_label(Some(" my host/1*\n")), "my_host_1_");
        assert_eq!(machine_label(Some("")), "unknown");
        assert_eq!(machine_label(Some("  \n")), "unknown");
        let here = machine_label(None);
        assert!(!here.is_empty() && here.chars().all(|c| c.is_ascii_alphanumeric() || "-_.".contains(c)));
        assert!(operator().ends_with(&format!("@{here}")));
    }
}
