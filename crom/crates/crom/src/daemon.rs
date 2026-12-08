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

//! Starting the daemon of a domain when a component finds none.
//!
//! Components talk to each other without `cromd`; it is what makes them visible to
//! ROS 2 and cleans up after the ones that die. So that nobody has to remember to
//! run it, the first component of a domain starts it, and it leaves by itself when
//! the domain has been empty for a while. `CROM_AUTOSTART=0` turns this off: a
//! deployed system starts its daemon explicitly.
//!
//! Nothing here can fail a component: if the daemon cannot be started, the component
//! works exactly as it does without one.

use crom_core::domain::Domain;
use crom_shm::FileLock;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

/// Environment variable that turns autostart off (`0`).
pub const AUTOSTART: &str = "CROM_AUTOSTART";
/// Environment variable with the path of the daemon, for when it is not installed
/// where it is looked for.
pub const PROGRAM: &str = "CROM_CROMD";

fn is_program(path: &Path) -> bool {
    use std::os::unix::fs::PermissionsExt;
    std::fs::metadata(path).is_ok_and(|m| m.is_file() && m.permissions().mode() & 0o111 != 0)
}

/// Where the daemon is: `CROM_CROMD`, the `crom` package of the ROS environment, next
/// to this program, or the `PATH`.
pub fn find_program() -> Option<PathBuf> {
    if let Some(path) = std::env::var_os(PROGRAM) {
        let path = PathBuf::from(path);
        return is_program(&path).then_some(path);
    }
    let mut candidates: Vec<PathBuf> = Vec::new();
    for variable in ["AMENT_PREFIX_PATH", "CONDA_PREFIX"] {
        if let Some(value) = std::env::var_os(variable) {
            candidates.extend(std::env::split_paths(&value).map(|p| p.join("lib/crom/cromd")));
        }
    }
    if let Some(dir) = std::env::current_exe().ok().and_then(|exe| exe.parent().map(Path::to_path_buf)) {
        // Installed as lib/<package>/<program>, or built next to it.
        candidates.push(dir.join("../crom/cromd"));
        candidates.push(dir.join("cromd"));
    }
    if let Some(value) = std::env::var_os("PATH") {
        candidates.extend(std::env::split_paths(&value).map(|p| p.join("cromd")));
    }
    candidates.into_iter().find(|p| p.is_absolute() && is_program(p))
}

/// The clock the daemon of the domain keeps (`sim` or `system`), if one runs and says.
pub fn running_clock(domain: &Domain) -> Option<String> {
    if !FileLock::is_held(&domain.daemon_lock()).unwrap_or(false) {
        return None;
    }
    let text = std::fs::read_to_string(domain.daemon_clock()).ok()?;
    Some(text.trim().to_string())
}

/// What is wrong, if anything, with the clock a component asks for (`CROM_CLOCK`) and the
/// one the daemon of its domain keeps: the daemon was started before, without it, and the
/// time of the component would not be the one it asked for.
pub fn clock_mismatch(domain: &Domain) -> Option<String> {
    let wanted = std::env::var("CROM_CLOCK").ok().filter(|w| !w.is_empty())?;
    let running = running_clock(domain)?;
    (running != wanted).then(|| {
        format!(
            "CROM_CLOCK={wanted}, but the daemon of domain {} keeps the {running} clock: it was \
             started before, without it, and time here is not the one asked for. Stop that cromd \
             (`crom clock` tells who says the time) and start again",
            domain.id()
        )
    })
}

/// Starts the daemon of `domain` unless one is running. Returns whether it started one.
pub fn ensure_running(domain: &Domain) -> bool {
    if std::env::var(AUTOSTART).is_ok_and(|v| v == "0") {
        return false;
    }
    // Held by the daemon while it lives. If two components look at once, both start
    // one and the second leaves at once: the lock admits a single daemon.
    if FileLock::is_held(&domain.daemon_lock()).unwrap_or(true) {
        return false;
    }
    let Some(program) = find_program() else { return false };
    let log = std::fs::OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(true)
        .open(domain.daemon_log())
        .map_or_else(|_| Stdio::null(), Stdio::from);
    // Through a shell that leaves at once: the daemon is then nobody's child (no zombie
    // is left in this process when it ends), and being in its own process group it does
    // not get the Ctrl-C meant for the component.
    use std::os::unix::process::CommandExt;
    let started = Command::new("/bin/sh")
        .arg("-c")
        .arg("\"$0\" --autostarted &")
        .arg(&program)
        .env("ROS_DOMAIN_ID", domain.id().to_string())
        .env("CROM_SHM_DIR", domain.shm_dir())
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(log)
        .process_group(0)
        .status();
    started.is_ok_and(|s| s.success())
}
