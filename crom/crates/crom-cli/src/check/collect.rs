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

//! What the processes of a system declare: each one is run with `CROM_DESCRIBE`, all at
//! once, every one in a group of its own that ends with it.

use super::{error, read, warning, Component, Finding};
use crate::deploy::system::{Describe, System};
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};

/// How long a process has to describe itself, by default.
pub const TIMEOUT: Duration = Duration::from_secs(15);

/// What the processes of a system said.
#[derive(Debug, Default)]
pub struct Collected {
    /// Their components.
    pub components: Vec<Component>,
    /// What went wrong while asking.
    pub findings: Vec<Finding>,
    /// Processes in the system.
    pub processes: usize,
    /// Processes that were not described, or only in part: what they write is unknown.
    pub unknown: Vec<String>,
}

// A process being asked.
struct Asked {
    name: String,
    child: Child,
    dir: PathBuf,
    ended: Option<std::process::ExitStatus>,
    machine: String,
    process: String,
}

// Components that run on `machine`, in `process`: fields, never parsed back from text (I12).
fn on(found: Vec<Component>, machine: &str, process: &str) -> Vec<Component> {
    found.into_iter().map(|c| c.placed(Some(machine), Some(process))).collect()
}

// A directory of our own for the answers, gone with it.
struct Scratch(PathBuf);

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn scratch() -> Result<Scratch, String> {
    static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!("crom-check-{}-{n}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
    Ok(Scratch(dir))
}

// The variables of a process that describes itself: its own, the answer's directory, and
// no way to reach the network of the real system (its ROS 2 nodes, a router running).
fn environment(env: &[(String, String)], dir: &Path) -> Vec<(String, String)> {
    let mut all: Vec<(String, String)> = env.to_vec();
    all.push((crom::describe::VARIABLE.to_string(), format!("{}/", dir.display())));
    all.push(("ROS_AUTOMATIC_DISCOVERY_RANGE".into(), "OFF".into()));
    all.push((
        "ZENOH_CONFIG_OVERRIDE".into(),
        "connect/endpoints=[];listen/endpoints=[];scouting/multicast/enabled=false".into(),
    ));
    all
}

// The last lines a process wrote on its error output.
fn tail(path: &Path) -> String {
    let text = std::fs::read_to_string(path).unwrap_or_default();
    let lines: Vec<&str> = text.lines().map(str::trim).filter(|l| !l.is_empty()).collect();
    lines[lines.len().saturating_sub(3)..].join(" / ")
}

/// Asks every process of `system` that is to be asked, from `workspace`, waiting `timeout`
/// at most; reads the files of those that have one.
pub fn collect(system: &System, workspace: &Path, timeout: Duration) -> Result<Collected, String> {
    let scratch = scratch()?;
    let mut out = Collected::default();
    let mut asked = Vec::new();
    for machine in &system.machines {
        for p in &machine.processes {
            out.processes += 1;
            // Two machines may have processes of the same name.
            let name = if system.machines.len() > 1 { format!("{}/{}", machine.name, p.name) } else { p.name.clone() };
            match &p.describe {
                Describe::No => out.unknown.push(name),
                Describe::File(file) => {
                    let path = workspace.join(file);
                    let from = format!("{file} (process {name})");
                    match std::fs::read_to_string(&path).map_err(|e| format!("cannot read {}: {e}", path.display())) {
                        Ok(text) => match read(&text, &from) {
                            Ok(found) => out.components.extend(on(found, &machine.name, &p.name)),
                            Err(e) => out.findings.push(error(e)),
                        },
                        Err(e) => {
                            out.findings.push(error(format!("process {name}: {e}")));
                            out.unknown.push(name);
                        }
                    }
                }
                Describe::Run => {
                    let dir = scratch.0.join(asked.len().to_string());
                    std::fs::create_dir_all(&dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
                    let open = |file: &str| {
                        std::fs::File::create(dir.join(file)).map_err(|e| format!("cannot create {file}: {e}"))
                    };
                    let script = format!(
                        "if [ -f install/setup.bash ]; then source install/setup.bash >/dev/null 2>&1; fi\nexec {}\n",
                        p.run
                    );
                    let answers = dir.join("answers");
                    std::fs::create_dir_all(&answers)
                        .map_err(|e| format!("cannot create {}: {e}", answers.display()))?;
                    let child = Command::new("bash")
                        .arg("-c")
                        .arg(script)
                        .current_dir(workspace)
                        .envs(environment(&p.env, &answers))
                        .stdin(Stdio::null())
                        .stdout(open("stdout")?)
                        .stderr(open("stderr")?)
                        .process_group(0)
                        .spawn()
                        .map_err(|e| format!("process {name}: cannot start bash: {e}"))?;
                    asked.push(Asked {
                        name,
                        child,
                        dir,
                        ended: None,
                        machine: machine.name.clone(),
                        process: p.name.clone(),
                    });
                }
            }
        }
    }
    // All of them at once: each in a domain of its own, none sees the others.
    let deadline = Instant::now() + timeout;
    while asked.iter().any(|a| a.ended.is_none()) && Instant::now() < deadline {
        for a in asked.iter_mut().filter(|a| a.ended.is_none()) {
            a.ended = a.child.try_wait().ok().flatten();
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    for a in &mut asked {
        // Whatever it started goes with it, ended or not.
        let _ = crom::signals::kill_group(a.child.id());
        if a.ended.is_none() {
            let _ = a.child.wait();
        }
    }
    // And is gone before this returns: a killed process takes a moment to end.
    let until = Instant::now() + Duration::from_secs(5);
    while asked.iter().any(|a| !crom::signals::group_gone(a.child.id())) && Instant::now() < until {
        std::thread::sleep(Duration::from_millis(5));
    }
    for a in asked {
        let mut files: Vec<PathBuf> = std::fs::read_dir(a.dir.join("answers"))
            .map(|d| d.flatten().map(|e| e.path()).collect())
            .unwrap_or_default();
        files.retain(|f| f.extension().is_some_and(|e| e == "yaml"));
        files.sort();
        for file in &files {
            let text = std::fs::read_to_string(file).unwrap_or_default();
            match read(&text, &format!("process {}", a.name)) {
                Ok(found) => out.components.extend(on(found, &a.machine, &a.process)),
                Err(e) => out.findings.push(error(e)),
            }
        }
        let said = match (files.is_empty(), a.ended) {
            (false, Some(_)) => continue,
            (false, None) => format!(
                "{} program(s) described themselves; the rest said nothing in {} s: not CROM programs, \
                 or slower (--timeout)",
                files.len(),
                timeout.as_secs()
            ),
            (true, None) => format!(
                "said nothing in {} s: not a CROM program, or one that takes longer (--timeout); \
                 describe: no in the file skips it",
                timeout.as_secs()
            ),
            (true, Some(status)) if status.success() => {
                "ended without saying what it declares: not a CROM program, or one that ends before its cycles"
                    .to_string()
            }
            (true, Some(status)) => {
                let code = status.code().map_or_else(|| "a signal".to_string(), |c| format!("code {c}"));
                let why = tail(&a.dir.join("stderr"));
                let why = if why.is_empty() { String::new() } else { format!(": {why}") };
                format!("ended with {code} before saying what it declares{why}")
            }
        };
        out.findings.push(warning(format!("process {}: {said}", a.name)));
        out.unknown.push(a.name);
    }
    Ok(out)
}
