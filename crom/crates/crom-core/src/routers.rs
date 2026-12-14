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

//! The routers of the machines this user deployed to (D-95): `crom deploy` writes them
//! down, and a daemon of this computer with no router of its own reaches them, so that a
//! robot is seen from where it was deployed without saying where it is.
//!
//! One line per machine: `<domain> <endpoint> <machine>`, in
//! `$CROM_ROUTERS_FILE`, else `$XDG_CONFIG_HOME/crom/routers`, else `~/.config/crom/routers`.

use std::path::PathBuf;

/// A router written down: of which domain, where, and the machine it is on.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KnownRouter {
    /// ROS_DOMAIN_ID of the system deployed there.
    pub domain: u32,
    /// Zenoh endpoint: `tcp/<host>:7447`, or `tls/...` for a secured network.
    pub endpoint: String,
    /// The name of the machine in its `crom.system.yaml`.
    pub machine: String,
}

/// Where the routers are written down.
pub fn file() -> Option<PathBuf> {
    let var = |k: &str| std::env::var_os(k).filter(|v| !v.is_empty()).map(PathBuf::from);
    if let Some(f) = var("CROM_ROUTERS_FILE") {
        return Some(f);
    }
    let config = var("XDG_CONFIG_HOME").or_else(|| var("HOME").map(|h| h.join(".config")))?;
    Some(config.join("crom").join("routers"))
}

/// Reads what a file of routers says; lines that do not read are left out.
pub fn parse(text: &str) -> Vec<KnownRouter> {
    text.lines()
        .filter_map(|line| {
            let mut w = line.split_whitespace();
            let (domain, endpoint, machine) = (w.next()?.parse().ok()?, w.next()?, w.next()?);
            if w.next().is_some() || !endpoint.contains('/') {
                return None;
            }
            Some(KnownRouter { domain, endpoint: endpoint.to_string(), machine: machine.to_string() })
        })
        .collect()
}

/// The routers written down for `domain`, latest first.
pub fn known(domain: u32) -> Vec<KnownRouter> {
    let text = file().and_then(|f| std::fs::read_to_string(f).ok()).unwrap_or_default();
    let mut all: Vec<KnownRouter> = parse(&text).into_iter().filter(|r| r.domain == domain).collect();
    all.reverse();
    all
}

/// Writes down the router of `machine` (replacing what was said of it before).
pub fn remember(router: &KnownRouter) -> std::io::Result<()> {
    let path = file().ok_or_else(|| std::io::Error::other("no HOME to keep the routers in"))?;
    let text = std::fs::read_to_string(&path).unwrap_or_default();
    let mut lines: Vec<String> = parse(&text)
        .into_iter()
        .filter(|r| r.machine != router.machine)
        .map(|r| format!("{} {} {}", r.domain, r.endpoint, r.machine))
        .collect();
    lines.push(format!("{} {} {}", router.domain, router.endpoint, router.machine));
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    // Written whole and moved into place: a reader never sees half of it.
    let partial = path.with_extension("partial");
    std::fs::write(&partial, lines.join("\n") + "\n")?;
    std::fs::rename(&partial, &path)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lines_that_do_not_read_are_left_out() {
        let text = "0 tcp/192.168.1.56:7447 icreate3\n\
                    7 tls/robot.local:7447 kobuki\n\
                    x tcp/a:1 bad\n\
                    0 nohost icreate3\n\
                    0 tcp/a:1\n\
                    0 tcp/a:1 b extra\n\
                    \n";
        assert_eq!(
            parse(text),
            [
                KnownRouter { domain: 0, endpoint: "tcp/192.168.1.56:7447".into(), machine: "icreate3".into() },
                KnownRouter { domain: 7, endpoint: "tls/robot.local:7447".into(), machine: "kobuki".into() },
            ]
        );
    }

    #[test]
    fn a_machine_is_written_down_once_and_the_latest_comes_first() {
        let dir = std::env::temp_dir().join(format!("crom-routers-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let path = dir.join("crom").join("routers");
        std::env::set_var("CROM_ROUTERS_FILE", &path);
        assert!(known(0).is_empty());
        let r = |d: u32, e: &str, m: &str| KnownRouter { domain: d, endpoint: e.into(), machine: m.into() };
        remember(&r(0, "tcp/10.0.0.1:7447", "icreate3")).unwrap();
        remember(&r(0, "tcp/10.0.0.2:7447", "kobuki")).unwrap();
        remember(&r(5, "tcp/10.0.0.3:7447", "drone")).unwrap();
        // The same machine again (another address): replaced, not added.
        remember(&r(0, "tls/10.0.0.9:7447", "icreate3")).unwrap();
        assert_eq!(known(0), [r(0, "tls/10.0.0.9:7447", "icreate3"), r(0, "tcp/10.0.0.2:7447", "kobuki")]);
        assert_eq!(known(5), [r(5, "tcp/10.0.0.3:7447", "drone")]);
        assert!(!path.with_extension("partial").exists());
        std::env::remove_var("CROM_ROUTERS_FILE");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
