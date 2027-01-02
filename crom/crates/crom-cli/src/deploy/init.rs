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

//! `crom deploy init`: a first `crom.system.yaml` (and `pixi.toml`) to start from (D-199):
//! that of a profile found on disk (`profiles`), or the empty form, the only description
//! this command carries: it names no robot, driver or application.

use super::profiles::{self, EMPTY};
use super::system::{System, FILE};
use crom_core::settings::{self, Settings};
use std::path::{Path, PathBuf};

// Raw: the spaces that start its first line are part of it.
const ROUTER: &str = r"      # The router of the ROS 2 nodes of the robot (rmw_zenoh), which cromd joins.
      router:
        run: ros2 run rmw_zenoh_cpp rmw_zenohd
        describe: no        # not CROM: crom check does not run it
";

const CUSTOM: &str = "\
# A robot of your own: what runs on it, in the order it needs.
# Each process is a command line, run from the root of the workspace in the environment
# packed from pixi.lock; `after` waits for others; realtime, nice, cpus and memory limit
# it. Then: pixi lock, crom doctor, crom deploy.
system: {SYSTEM}
domain: {DOMAIN}
# leader: /my_component     # the release is good when it is Active
start_timeout: 60
environment: robot
{ROS}# build: [my_package]       # only these and what they need; everything by default
machines:
  robot:
    ssh: {SSH}
    platform: {PLATFORM}
    clock: system
    processes:
{ROUTER}      # CHECK: your processes.
      my_component:
        run: ros2 run my_package my_component
        after: router
";

/// What `crom deploy init` was asked.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Ask {
    /// Where to write.
    pub dir: PathBuf,
    /// The profile to start from (a name or a path); none, or `custom`: the empty form.
    pub robot: Option<String>,
    /// How the robot is reached.
    pub ssh: String,
    /// The name of the system.
    pub name: Option<String>,
    /// The platform of the robot.
    pub platform: Option<String>,
    /// The ROS 2 distribution of a new `pixi.toml`; none: that of the settings.
    pub distro: Option<String>,
    /// Write over a description that is there.
    pub force: bool,
    /// Look for profiles under this directory only.
    pub from: Option<PathBuf>,
    /// The machine of the profile that `ssh` and `platform` are of, when it has several.
    pub target: Option<String>,
}

/// The empty form, filled in. `ros` are the channels of the user when they are not the
/// defaults: written in the workspace, where a deploy reads them (D-200).
pub fn empty(system: &str, ssh: &str, platform: Option<&str>, distro: &str, settings: &Settings) -> String {
    let ros = if settings.set.contains(&"ros.channels") {
        let channels: Vec<String> = settings.channels.iter().map(|c| format!("\"{c}\"")).collect();
        format!("ros:\n  distro: {distro}\n  channels: [{}]\n", channels.join(", "))
    } else {
        String::new()
    };
    CUSTOM
        .replace("{ROUTER}", ROUTER)
        .replace("{ROS}", &ros)
        .replace("{SYSTEM}", system)
        .replace("{SSH}", ssh)
        .replace("{PLATFORM}", platform.unwrap_or("linux-64"))
        .replace("{DOMAIN}", "0")
}

/// A pixi manifest with what a robot needs to run ROS 2 nodes and build the workspace;
/// `channels` as a manifest lists them.
pub fn pixi_manifest(name: &str, distro: &str, channels: &str) -> String {
    format!(
        r#"# The environment the robot runs in, packed by `crom deploy` from pixi.lock.
[workspace]
name = "{name}"
channels = [{channels}]
platforms = ["linux-64", "linux-aarch64"]

[dependencies]
ros-{distro}-ros-base = "*"
ros-{distro}-rmw-zenoh-cpp = "*"
# The drivers and tools your processes run, when the channels have them; the others go in src/.

# What it takes to build the workspace on the robot: only needed with build_on: robot;
# with here (the default) it can leave `robot` below, and the robot gets lighter.
[feature.build.dependencies]
rust = "*"
colcon-common-extensions = "*"
cmake = "*"
ninja = "*"
make = "*"
pkg-config = "*"
c-compiler = "*"
cxx-compiler = "*"

[environments]
robot = ["build"]
"#
    )
}

/// `crom deploy init --list`: the empty form and the profiles found, with where each is
/// and where they were looked for.
pub fn list(from: Option<&Path>, settings: &Settings) -> String {
    let here = std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."));
    let roots = profiles::roots_here(from, settings);
    listed(&roots, &here, settings.depth)
}

/// The same, of these roots, said from `here`.
pub fn listed(roots: &[PathBuf], here: &Path, depth: usize) -> String {
    let (found, _) = profiles::search(roots, depth, None);
    let labels = profiles::labels(&found, here);
    let width = labels.iter().map(String::len).chain([EMPTY.len()]).max().unwrap_or(0).min(40);
    let mut text = String::from("profiles for crom deploy init --robot:\n");
    text.push_str(&format!("  {EMPTY:<width$}  the empty form: what runs on the robot is yours to write\n"));
    for (profile, label) in found.iter().zip(&labels) {
        let place = profiles::shown(&profile.dir, here);
        let about = match &profile.error {
            Some(e) => format!("does not read: {e}"),
            None => profile.about.clone(),
        };
        let place = if *label == place { String::new() } else { format!("  ({place})") };
        text.push_str(format!("  {label:<width$}  {about}{place}").trim_end());
        text.push('\n');
    }
    let mut looked: Vec<String> = Vec::new();
    for root in roots {
        let root = profiles::shown(&std::fs::canonicalize(root).unwrap_or_else(|_| root.clone()), here);
        if !looked.contains(&root) {
            looked.push(root);
        }
    }
    text.push_str(&format!(
        "a profile is a directory with a {FILE}; looked for {depth} levels deep under: {}\n",
        looked.join(", ")
    ));
    text
}

// The description of `profile` with what was asked set in it: those lines only.
fn started_from(profile: &profiles::Profile, ask: &Ask) -> Result<String, String> {
    let file = profile.dir.join(FILE);
    let mut text = std::fs::read_to_string(&file).map_err(|e| format!("cannot read {}: {e}", file.display()))?;
    let system = System::parse(&text).map_err(|e| format!("{} does not read: {}", file.display(), e.join("; ")))?;
    let names: Vec<&str> = system.machines.iter().map(|m| m.name.as_str()).collect();
    let machine = match (&ask.target, names.as_slice()) {
        (Some(target), _) if names.contains(&target.as_str()) => target.as_str(),
        (Some(target), _) => return Err(format!("--target: no machine '{target}' in it ({})", names.join(", "))),
        (None, [one]) => one,
        (None, _) => {
            return Err(format!(
                "it has several machines ({}): say whose --ssh this is with --target",
                names.join(", ")
            ))
        }
    };
    if let Some(name) = &ask.name {
        text = profiles::set(&text, &["system"], name)?;
    }
    text = profiles::set(&text, &["machines", machine, "ssh"], &ask.ssh)?;
    if let Some(platform) = &ask.platform {
        text = profiles::set(&text, &["machines", machine, "platform"], platform)?;
    }
    Ok(text)
}

/// Writes `crom.system.yaml` (and `pixi.toml` if there is none) in `ask.dir`; says what it did.
pub fn init(ask: &Ask, settings: &Settings) -> Result<String, String> {
    let here = std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."));
    init_from(ask, settings, &profiles::roots_here(ask.from.as_deref(), settings), &here)
}

/// The same, with the profiles of these roots, named from `here`.
pub fn init_from(ask: &Ask, settings: &Settings, roots: &[PathBuf], here: &Path) -> Result<String, String> {
    let distro = ask.distro.as_deref().unwrap_or(&settings.distro);
    if !settings::is_distro(distro) {
        return Err(format!("--distro: '{distro}' is not the name of a distribution (as jazzy, rolling)"));
    }
    let profile = match ask.robot.as_deref() {
        None | Some(EMPTY) => None,
        Some(robot) => Some(profiles::find(robot, &profiles::search(roots, settings.depth, None).0, here)?),
    };
    let (text, what) = match &profile {
        Some(profile) => (started_from(profile, ask)?, format!("from {}", profile.dir.display())),
        None => {
            let name = ask.name.clone().unwrap_or_else(|| format!("{EMPTY}_system"));
            (empty(&name, &ask.ssh, ask.platform.as_deref(), distro, settings), "the empty form".to_string())
        }
    };
    // What is written must be a description that reads.
    let system = System::parse(&text).map_err(|e| format!("the description would not be valid: {}", e.join("; ")))?;
    let file = ask.dir.join(FILE);
    if file.exists() && !ask.force {
        return Err(format!("{} is there already: --force writes over it", file.display()));
    }
    std::fs::write(&file, &text).map_err(|e| format!("cannot write {}: {e}", file.display()))?;
    let mut said = format!("wrote {} ({what})\n", file.display());
    let manifest = ask.dir.join("pixi.toml");
    let theirs = profile.as_ref().map(|p| p.dir.join("pixi.toml")).filter(|m| m.is_file());
    if manifest.exists() {
        said.push_str(&format!(
            "{} is there: its environment '{}' needs ROS 2 and rmw_zenoh_cpp (and colcon, cmake and the \
             compilers with build_on: robot)\n",
            manifest.display(),
            system.environment
        ));
    } else if let Some(theirs) = theirs {
        let copy = |from: &Path, to: &Path| {
            std::fs::copy(from, to).map(|_| ()).map_err(|e| format!("cannot write {}: {e}", to.display()))
        };
        copy(&theirs, &manifest)?;
        let lock = theirs.with_file_name("pixi.lock");
        if lock.is_file() {
            copy(&lock, &ask.dir.join("pixi.lock"))?;
        }
        said.push_str(&format!("wrote {} (the environment of the profile)\n", manifest.display()));
    } else {
        let channels = settings::channels_for(&settings.channels, distro);
        std::fs::write(&manifest, pixi_manifest(&system.name, distro, &channels))
            .map_err(|e| format!("cannot write {}: {e}", manifest.display()))?;
        said.push_str(&format!("wrote {} (ROS 2 {distro})\n", manifest.display()));
    }
    if let Some(profile) = &profile {
        said.push_str(&format!(
            "what else its workspace holds (parameters, packages, a .repos file) is in {}: not copied\n",
            profile.dir.display()
        ));
    }
    said.push_str("next: check the lines marked CHECK, then `pixi lock`, `crom doctor` and `crom deploy`\n");
    Ok(said)
}
