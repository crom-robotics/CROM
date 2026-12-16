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

//! Commands of one's own (D-107): `crom foo args...`, if `foo` is not a command of `crom`,
//! runs `crom-foo args...`, found on the `PATH` or in `lib/<package>/` of the packages
//! installed (`AMENT_PREFIX_PATH`, `CONDA_PREFIX`): a colcon package that installs
//! `crom-foo` adds `crom foo`. It is given the context `crom` works in.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

/// What an extension's name starts with.
pub const PREFIX: &str = "crom-";

fn executable(path: &Path) -> bool {
    use std::os::unix::fs::PermissionsExt;
    std::fs::metadata(path).is_ok_and(|m| m.is_file() && m.permissions().mode() & 0o111 != 0)
}

// Where extensions are looked for, in order: the `PATH`, then `lib/*/` of each package.
fn places() -> Vec<PathBuf> {
    let mut out: Vec<PathBuf> =
        std::env::var_os("PATH").map(|p| std::env::split_paths(&p).collect()).unwrap_or_default();
    for variable in ["AMENT_PREFIX_PATH", "CONDA_PREFIX"] {
        let Some(value) = std::env::var_os(variable) else { continue };
        for prefix in std::env::split_paths(&value) {
            let Ok(packages) = std::fs::read_dir(prefix.join("lib")) else { continue };
            let mut dirs: Vec<PathBuf> =
                packages.filter_map(|e| e.ok()).map(|e| e.path()).filter(|p| p.is_dir()).collect();
            dirs.sort();
            out.extend(dirs);
        }
    }
    out
}

/// Every extension found, by name (`foo` for `crom-foo`): each place it is in, the first
/// one being the one run.
pub fn all() -> BTreeMap<String, Vec<PathBuf>> {
    let mut found: BTreeMap<String, Vec<PathBuf>> = BTreeMap::new();
    let own = crate::complete::commands();
    for dir in places() {
        let Ok(entries) = std::fs::read_dir(&dir) else { continue };
        for entry in entries.filter_map(|e| e.ok()) {
            let file = entry.file_name();
            let Some(name) = file.to_str().and_then(|f| f.strip_prefix(PREFIX)) else { continue };
            let path = entry.path();
            if name.is_empty() || own.contains(&name) || !executable(&path) {
                continue;
            }
            let places = found.entry(name.to_string()).or_default();
            if !places.contains(&path) {
                places.push(path);
            }
        }
    }
    found
}

/// The extension that runs `crom <name>`, if there is one and `name` is not a command of
/// `crom`.
pub fn find(name: &str) -> Option<PathBuf> {
    if name.is_empty() || name.starts_with('-') || crate::complete::commands().contains(&name) {
        return None;
    }
    let file = format!("{PREFIX}{name}");
    places().into_iter().map(|dir| dir.join(&file)).find(|p| executable(p))
}

/// The context an extension is given: the domain, its directory, the router and the
/// security as `crom` takes them, and `crom` itself to call it back.
pub fn context() -> Vec<(String, String)> {
    let mut out = Vec::new();
    if let Ok(domain) = crom::Domain::from_env() {
        out.push(("CROM_DOMAIN".into(), domain.id().to_string()));
        out.push(("CROM_DOMAIN_DIR".into(), domain.shm_dir().display().to_string()));
    }
    for variable in ["CROM_ZENOH_ROUTER", "CROM_SECURITY_DIR"] {
        if let Ok(value) = std::env::var(variable) {
            out.push((variable.into(), value));
        }
    }
    if let Ok(me) = std::env::current_exe() {
        out.push(("CROM_CLI".into(), me.display().to_string()));
    }
    out
}

/// Runs the extension at `path` with `args`, in place of this process: its exit is the
/// exit of `crom`. Returns only if it cannot be run.
pub fn run(path: &Path, args: &[String]) -> String {
    use std::os::unix::process::CommandExt;
    let error = std::process::Command::new(path).args(args).envs(context()).exec();
    format!("cannot run {}: {error}", path.display())
}

/// The first line of what `crom-foo --help` says, if it says it within a second.
pub fn summary(path: &Path) -> Option<String> {
    let mut child = std::process::Command::new(path)
        .arg("--help")
        .envs(context())
        .stdin(std::process::Stdio::null())
        .stdout(std::process::Stdio::piped())
        .stderr(std::process::Stdio::null())
        .spawn()
        .ok()?;
    let until = Instant::now() + Duration::from_secs(1);
    loop {
        match child.try_wait() {
            Ok(Some(_)) => break,
            Ok(None) if Instant::now() < until => std::thread::sleep(Duration::from_millis(10)),
            _ => {
                let _ = child.kill();
                let _ = child.wait();
                return None;
            }
        }
    }
    let mut text = String::new();
    std::io::Read::read_to_string(child.stdout.as_mut()?, &mut text).ok()?;
    text.lines().map(str::trim).find(|l| !l.is_empty()).map(str::to_string)
}

/// The extensions in words, for `crom help`: name and summary, and a warning when one is
/// found in several places.
pub fn help() -> String {
    let all = all();
    if all.is_empty() {
        return String::new();
    }
    let mut out = String::from("\nextensions (crom-<name> on the PATH or in an installed package):\n");
    for (name, places) in &all {
        let said = summary(&places[0]).unwrap_or_default();
        out.push_str(&format!("  {name:<32} {said}\n"));
        if places.len() > 1 {
            let others: Vec<String> = places[1..].iter().map(|p| p.display().to_string()).collect();
            out.push_str(&format!(
                "  {:<32} (runs {}; also found, not run: {})\n",
                "",
                places[0].display(),
                others.join(", ")
            ));
        }
    }
    out
}
