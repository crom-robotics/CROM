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

//! The settings of the user (D-200): one optional YAML file, `$CROM_CONFIG_FILE`, else
//! `$XDG_CONFIG_HOME/crom/crom.yaml`, else `~/.config/crom/crom.yaml`.
//!
//! ```yaml
//! ros:
//!   distro: kilted
//!   channels: ["https://prefix.dev/robostack-{distro}", conda-forge]
//! profiles:
//!   dirs: [~/ros/crom_deployments]
//!   depth: 4
//! ```
//!
//! Facts about the world outside CROM (which distributions there are, who packages them) are
//! data with a default here, not lists in the code. What decides how a described workspace is
//! deployed is never here: it is in the workspace.

use crate::yaml::{parse as yaml, unquoted, Node};
use std::path::PathBuf;

/// The ROS 2 distribution a new `pixi.toml` is written for when none is said.
pub const DISTRO: &str = "rolling";
/// Where the ROS 2 packages come from when nothing says otherwise, first first; `{distro}`
/// is the distribution.
pub const CHANNELS: &[&str] = &["https://prefix.dev/robostack-{distro}", "conda-forge"];
/// How deep robot profiles are looked for below a directory.
pub const DEPTH: usize = 4;

/// The settings in force.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Settings {
    /// `ros.distro`.
    pub distro: String,
    /// `ros.channels`, in their order, `{distro}` not filled in.
    pub channels: Vec<String>,
    /// `profiles.dirs`: more places to look for robot profiles in, `~/` as written.
    pub profile_dirs: Vec<String>,
    /// `profiles.depth`.
    pub depth: usize,
    /// The keys the file sets (`ros.distro`...): the others are defaults.
    pub set: Vec<&'static str>,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            distro: DISTRO.to_string(),
            channels: CHANNELS.iter().map(|c| c.to_string()).collect(),
            profile_dirs: Vec::new(),
            depth: DEPTH,
            set: Vec::new(),
        }
    }
}

/// Whether `name` can be a distribution: what goes into a channel and a package name.
pub fn is_distro(name: &str) -> bool {
    !name.is_empty() && name.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
}

/// Whether `channel` can be one: a name or an address, nothing a manifest would read otherwise.
pub fn is_channel(channel: &str) -> bool {
    !channel.is_empty() && !channel.chars().any(|c| c.is_whitespace() || c.is_control() || "\"'\\,[]".contains(c))
}

/// `channels` for `distro`, as a manifest of pixi lists them: `"a", "b"`.
pub fn channels_for(channels: &[String], distro: &str) -> String {
    let filled: Vec<String> = channels.iter().map(|c| format!("\"{}\"", c.replace("{distro}", distro))).collect();
    filled.join(", ")
}

/// Where the settings are, if the user has a place for them.
pub fn file() -> Option<PathBuf> {
    let var = |k: &str| std::env::var_os(k).filter(|v| !v.is_empty()).map(PathBuf::from);
    if let Some(f) = var("CROM_CONFIG_FILE") {
        return Some(f);
    }
    let config = var("XDG_CONFIG_HOME").or_else(|| var("HOME").map(|h| h.join(".config")))?;
    Some(config.join("crom").join("crom.yaml"))
}

/// The settings in force: those of the file, the defaults without one. A file that does not
/// read is an error that names it: a setting misspelt is not a setting ignored.
pub fn load() -> Result<Settings, String> {
    let Some(path) = file() else { return Ok(Settings::default()) };
    match std::fs::read_to_string(&path) {
        Ok(text) => parse(&text).map_err(|e| format!("{}: {e}", path.display())),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(Settings::default()),
        Err(e) => Err(format!("cannot read {}: {e}", path.display())),
    }
}

// The line `key:` is written on, for an error to say; 0 if it is not found as a line.
fn line_of(text: &str, key: &str) -> usize {
    text.lines().position(|l| l.trim_start().strip_prefix(key).is_some_and(|r| r.starts_with(':'))).map_or(0, |i| i + 1)
}

fn wrong(text: &str, key: &str, path: &str, why: &str) -> String {
    match line_of(text, key) {
        0 => format!("{path}: {why}"),
        n => format!("line {n}: {path}: {why}"),
    }
}

fn scalar<'a>(text: &str, node: &'a Node, key: &str, path: &str) -> Result<std::borrow::Cow<'a, str>, String> {
    match node {
        Node::Scalar(value) if !unquoted(value).is_empty() => Ok(unquoted(value)),
        _ => Err(wrong(text, key, path, "expected one value")),
    }
}

fn list(text: &str, node: &Node, key: &str, path: &str) -> Result<Vec<String>, String> {
    match node {
        Node::List(items) => Ok(items.iter().map(|i| unquoted(i).to_string()).collect()),
        // One value is a list of one.
        Node::Scalar(value) if !unquoted(value).is_empty() => Ok(vec![unquoted(value).to_string()]),
        _ => Err(wrong(text, key, path, "expected a list, as [a, b]")),
    }
}

fn section<'a>(text: &str, node: &'a Node, name: &str, allowed: &[&str]) -> Result<&'a [(String, Node)], String> {
    let Node::Map(entries) = node else {
        return Err(wrong(text, name, name, "expected names and values below it"));
    };
    for (key, _) in entries {
        if !allowed.contains(&key.as_str()) {
            let why = format!("unknown key (expected one of: {})", allowed.join(", "));
            return Err(wrong(text, key, &format!("{name}.{key}"), &why));
        }
    }
    Ok(entries)
}

/// The settings `text` says; what it does not say is the default.
pub fn parse(text: &str) -> Result<Settings, String> {
    let mut settings = Settings::default();
    // A file of comments only says nothing.
    if text.lines().all(|l| l.trim().is_empty() || l.trim_start().starts_with('#')) {
        return Ok(settings);
    }
    let Node::Map(top) = yaml(text)? else { return Err("expected names and values".to_string()) };
    for (name, node) in &top {
        match name.as_str() {
            "ros" => {
                for (key, value) in section(text, node, "ros", &["distro", "channels"])? {
                    if key == "distro" {
                        let distro = scalar(text, value, key, "ros.distro")?;
                        if !is_distro(&distro) {
                            let why = format!("'{distro}' is not the name of a distribution (as jazzy, rolling)");
                            return Err(wrong(text, key, "ros.distro", &why));
                        }
                        settings.distro = distro.to_string();
                        settings.set.push("ros.distro");
                    } else {
                        let channels = list(text, value, key, "ros.channels")?;
                        if let Some(bad) = channels.iter().find(|c| !is_channel(c)) {
                            return Err(wrong(text, key, "ros.channels", &format!("'{bad}' is not a channel")));
                        }
                        if channels.is_empty() {
                            return Err(wrong(text, key, "ros.channels", "no channel"));
                        }
                        settings.channels = channels;
                        settings.set.push("ros.channels");
                    }
                }
            }
            "profiles" => {
                for (key, value) in section(text, node, "profiles", &["dirs", "depth"])? {
                    if key == "dirs" {
                        settings.profile_dirs = list(text, value, key, "profiles.dirs")?;
                        settings.set.push("profiles.dirs");
                    } else {
                        let depth = scalar(text, value, key, "profiles.depth")?;
                        settings.depth = depth.parse().ok().filter(|d| (1..=16).contains(d)).ok_or_else(|| {
                            wrong(text, key, "profiles.depth", &format!("'{depth}' is not a number from 1 to 16"))
                        })?;
                        settings.set.push("profiles.depth");
                    }
                }
            }
            other => {
                return Err(wrong(text, other, other, "unknown key (expected one of: ros, profiles)"));
            }
        }
    }
    Ok(settings)
}

/// The file with every key commented: what `crom config --init` writes.
pub fn template() -> String {
    let channels: Vec<String> = CHANNELS.iter().map(|c| format!("\"{c}\"")).collect();
    format!(
        "# The settings of crom for this user: every key is optional (crom config says what is in force).\n\
         # What decides how a workspace is deployed is in the workspace, not here.\n\
         # ros:\n\
         #   distro: {DISTRO}          # for a new pixi.toml, when --distro is not given\n\
         #   # Where the ROS 2 packages come from, the first first; {{distro}} is the distribution.\n\
         #   channels: [{}]\n\
         # profiles:\n\
         #   dirs: [~/crom_deployments]   # more places to look for robot profiles in (crom deploy init)\n\
         #   depth: {DEPTH}                     # how deep below a directory\n",
        channels.join(", ")
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_a_file_does_not_say_is_the_default() {
        assert_eq!(parse("").unwrap(), Settings::default());
        assert_eq!(parse("# nothing\n\n").unwrap(), Settings::default());
        assert_eq!(parse(&template()).unwrap(), Settings::default());
        let only = parse("ros:\n  distro: kilted\n").unwrap();
        assert_eq!((only.distro.as_str(), only.set.as_slice()), ("kilted", &["ros.distro"][..]));
        assert_eq!(only.channels, Settings::default().channels);
        let all = parse(
            "ros:\n  distro: jazzy\n  channels: [\"https://lab.example/ros-{distro}\", conda-forge]\n\
             profiles:\n  dirs: [~/robots, /opt/robots]\n  depth: 2\n",
        )
        .unwrap();
        assert_eq!(all.channels, ["https://lab.example/ros-{distro}", "conda-forge"]);
        assert_eq!((all.profile_dirs.as_slice(), all.depth), (&["~/robots".to_string(), "/opt/robots".into()][..], 2));
        assert_eq!(all.set, ["ros.distro", "ros.channels", "profiles.dirs", "profiles.depth"]);
        // One value is a list of one.
        assert_eq!(parse("ros:\n  channels: mine\n").unwrap().channels, ["mine"]);
    }

    #[test]
    fn the_channels_keep_their_order_and_take_the_distribution() {
        let s = parse("ros:\n  channels: [b, \"https://x/{distro}\", a]\n").unwrap();
        assert_eq!(channels_for(&s.channels, "kilted"), "\"b\", \"https://x/kilted\", \"a\"");
        let default = Settings::default();
        assert_eq!(channels_for(&default.channels, "jazzy"), "\"https://prefix.dev/robostack-jazzy\", \"conda-forge\"");
    }

    #[test]
    fn what_does_not_read_is_said_with_its_line() {
        for (text, said) in [
            ("ros:\n  distros: kilted\n", "line 2: ros.distros: unknown key"),
            ("robots: 3\n", "line 1: robots: unknown key"),
            ("ros:\n  distro: Kilted One\n", "line 2: ros.distro: 'Kilted One' is not the name"),
            ("ros:\n  distro: [a, b]\n", "line 2: ros.distro: expected one value"),
            ("ros:\n  channels: [\"a b\"]\n", "line 2: ros.channels: 'a b' is not a channel"),
            ("ros:\n  channels: []\n", "line 2: ros.channels: no channel"),
            ("profiles:\n  depth: 0\n", "line 2: profiles.depth: '0' is not a number from 1 to 16"),
            ("profiles:\n  depth: deep\n", "line 2: profiles.depth"),
            ("profiles:\n  dirs:\n    a: b\n", "line 2: profiles.dirs: expected a list"),
            ("ros: kilted\n", "line 1: ros: expected names and values"),
        ] {
            let e = parse(text).unwrap_err();
            assert!(e.contains(said), "{text:?}: {e}");
        }
        assert!(parse("ros:\n\tdistro: x\n").unwrap_err().contains("line 2"));
    }

    #[test]
    fn names_of_distributions_and_channels() {
        for good in ["jazzy", "rolling", "lyrical", "h2"] {
            assert!(is_distro(good), "{good}");
        }
        for bad in ["", "Jazzy", "a b", "a-b", "a/b", "{distro}"] {
            assert!(!is_distro(bad), "{bad}");
        }
        for good in ["conda-forge", "https://prefix.dev/robostack-{distro}", "file:///srv/channel"] {
            assert!(is_channel(good), "{good}");
        }
        for bad in ["", "a b", "a\"b", "a,b", "[a]"] {
            assert!(!is_channel(bad), "{bad}");
        }
    }
}
