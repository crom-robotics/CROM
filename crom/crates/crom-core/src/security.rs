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

//! Where the security of the network lives, and which Zenoh configuration follows from it.
//!
//! Off by default: a secured router hides every node that has no certificate. `crom security
//! enable` makes a certificate authority and a certificate for this machine in
//! [`dir`], with the Zenoh configurations of the router and of the sessions; while the mark
//! [`enabled_mark`] is there, `cromd` uses them. `ZENOH_SESSION_CONFIG_URI`, the variable ROS 2
//! nodes take theirs from, always wins: `cromd` then uses what the nodes of that shell use.

use std::path::{Path, PathBuf};

/// The variable ROS 2 nodes under `rmw_zenoh` read their session configuration from.
pub const SESSION_VARIABLE: &str = "ZENOH_SESSION_CONFIG_URI";
/// The variable `rmw_zenohd` reads its configuration from.
pub const ROUTER_VARIABLE: &str = "ZENOH_ROUTER_CONFIG_URI";
/// Zenoh's log filter with security on, when `RUST_LOG` is not set: every warning and
/// error, but not the notice that the name of a TLS server is not checked (members are
/// trusted by their certificate from the authority, so it is expected, not a problem).
pub const LOG_FILTER: &str = "warn,zenoh_link_tls::utils=error";

/// Directory of the certificates and configurations: `$CROM_SECURITY_DIR`, else
/// `$XDG_CONFIG_HOME/crom/security`, else `~/.config/crom/security`.
pub fn dir() -> Option<PathBuf> {
    dir_from(|v| std::env::var_os(v).filter(|x| !x.is_empty()).map(PathBuf::from))
}

fn dir_from(var: impl Fn(&str) -> Option<PathBuf>) -> Option<PathBuf> {
    if let Some(d) = var("CROM_SECURITY_DIR") {
        return Some(d);
    }
    let config = var("XDG_CONFIG_HOME").or_else(|| var("HOME").map(|h| h.join(".config")))?;
    Some(config.join("crom").join("security"))
}

/// The mark that security is on.
pub fn enabled_mark(dir: &Path) -> PathBuf {
    dir.join("enabled")
}

/// The session configuration for ROS 2 nodes and `cromd`.
pub fn session_file(dir: &Path) -> PathBuf {
    dir.join("session.json5")
}

/// The router configuration for `rmw_zenohd`.
pub fn router_file(dir: &Path) -> PathBuf {
    dir.join("router.json5")
}

/// Where the Zenoh configuration of a session comes from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SessionSource {
    /// Nothing: CROM's own settings over Zenoh's defaults.
    Plain,
    /// `ZENOH_SESSION_CONFIG_URI` names it.
    Variable(PathBuf),
    /// `crom security enable` was run.
    Enabled(PathBuf),
}

impl SessionSource {
    /// The file to start from, if any.
    pub fn file(&self) -> Option<&Path> {
        match self {
            SessionSource::Plain => None,
            SessionSource::Variable(p) | SessionSource::Enabled(p) => Some(p),
        }
    }

    /// One line for logs and status files.
    pub fn describe(&self) -> String {
        match self {
            SessionSource::Plain => "off".to_string(),
            SessionSource::Variable(p) => format!("from {SESSION_VARIABLE}: {}", p.display()),
            SessionSource::Enabled(p) => format!("on (crom security): {}", p.display()),
        }
    }
}

/// The configuration a session of this process starts from.
pub fn session_source() -> SessionSource {
    let variable = std::env::var_os(SESSION_VARIABLE).filter(|v| !v.is_empty()).map(PathBuf::from);
    source_from(variable, dir().as_deref())
}

fn source_from(variable: Option<PathBuf>, dir: Option<&Path>) -> SessionSource {
    if let Some(v) = variable {
        // rmw_zenoh takes a path, also written as a file:// URI.
        let s = v.to_string_lossy();
        return SessionSource::Variable(s.strip_prefix("file://").map_or(v.clone(), PathBuf::from));
    }
    match dir {
        Some(d) if enabled_mark(d).exists() => SessionSource::Enabled(session_file(d)),
        _ => SessionSource::Plain,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_directory_follows_the_usual_variables() {
        let vars = |set: &'static [(&'static str, &'static str)]| {
            move |name: &str| set.iter().find(|(k, _)| *k == name).map(|(_, v)| PathBuf::from(v))
        };
        assert_eq!(dir_from(vars(&[("HOME", "/h")])), Some(PathBuf::from("/h/.config/crom/security")));
        assert_eq!(
            dir_from(vars(&[("HOME", "/h"), ("XDG_CONFIG_HOME", "/x")])),
            Some(PathBuf::from("/x/crom/security"))
        );
        assert_eq!(
            dir_from(vars(&[("HOME", "/h"), ("XDG_CONFIG_HOME", "/x"), ("CROM_SECURITY_DIR", "/s")])),
            Some(PathBuf::from("/s"))
        );
        assert_eq!(dir_from(vars(&[])), None);
    }

    #[test]
    fn the_variable_wins_then_the_mark() {
        let d = std::env::temp_dir().join(format!("crom-sec-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        assert_eq!(source_from(None, Some(&d)), SessionSource::Plain);
        assert_eq!(source_from(None, None), SessionSource::Plain);
        std::fs::write(enabled_mark(&d), "").unwrap();
        assert_eq!(source_from(None, Some(&d)), SessionSource::Enabled(session_file(&d)));
        let v = PathBuf::from("/etc/z.json5");
        assert_eq!(source_from(Some(v.clone()), Some(&d)), SessionSource::Variable(v.clone()));
        assert_eq!(source_from(Some(PathBuf::from("file:///etc/z.json5")), None), SessionSource::Variable(v.clone()));
        assert_eq!(SessionSource::Variable(v).file(), Some(Path::new("/etc/z.json5")));
        assert!(SessionSource::Plain.describe().starts_with("off"));
        std::fs::remove_dir_all(&d).unwrap();
    }
}
