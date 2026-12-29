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

//! `crom shell`, `crom env`, `crom run` (D-97): a terminal of this computer that sees a
//! robot (its domain, its router as a Zenoh client, its security) without typing the
//! variables. What it reaches and which variables, the core says (`crom_core::routers`).

use crom_core::routers::{self, Reach};
use std::process::Command;

/// The variable a terminal of `crom shell` has: the machine it reaches.
pub const SHELL_VARIABLE: &str = "CROM_SHELL";

/// What a terminal reaches, asked for `machine` or not, from the domain of this one.
pub fn reach(machine: Option<&str>) -> Result<Reach, String> {
    let domain = std::env::var("ROS_DOMAIN_ID").ok().and_then(|d| d.trim().parse().ok()).unwrap_or(0);
    // The local router is only looked for when no machine is named (it costs a connection).
    let local = machine.is_none() && routers::local_listens();
    routers::choose(machine, domain, local, &routers::all())
}

/// The variables for `reach`, with the security of this computer.
pub fn variables(reach: &Reach) -> Result<Vec<(String, Option<String>)>, String> {
    let session = crom_core::security::session_source();
    let log = std::env::var("RUST_LOG").ok().filter(|l| !l.is_empty());
    let mut vars = routers::environment(reach, session.file(), log.as_deref())?;
    vars.push((SHELL_VARIABLE.to_string(), Some(routers::reach_name(reach))));
    Ok(vars)
}

// A value as one word of the shell.
fn quoted(value: &str) -> String {
    format!("'{}'", value.replace('\'', "'\\''"))
}

/// `crom env`: the variables as lines of the shell, for `eval "$(crom env robot)"`.
pub fn env_text(vars: &[(String, Option<String>)]) -> String {
    vars.iter()
        .map(|(name, value)| match value {
            Some(v) => format!("export {name}={}\n", quoted(v)),
            None => format!("unset {name}\n"),
        })
        .collect()
}

// The variables that decide what a ROS 2 program sees: all but the one of the shell.
fn seeing(vars: &[(String, Option<String>)]) -> Vec<(String, Option<String>)> {
    vars.iter().filter(|(name, _)| name != SHELL_VARIABLE).cloned().collect()
}

/// Before ROS 2 programs run with `vars`: the ROS 2 daemon of the domain that sees otherwise
/// is ended (`ros2 topic list` would ask it), and the next `ros2` command starts one that sees
/// as they do. Says so when it ended one.
pub fn retire_daemons(reach: &Reach, vars: &[(String, Option<String>)]) {
    let ended = routers::retire_ros2_daemons(routers::reach_domain(reach), &seeing(vars));
    if ended > 0 {
        eprintln!(
            "crom: stopped the ROS 2 daemon that saw another router; the next ros2 command starts one that sees {}",
            routers::reach_name(reach)
        );
    }
}

// After them: the daemon they started sees what they saw, not what this terminal sees.
fn retire_daemons_after(reach: &Reach, vars: &[(String, Option<String>)]) {
    routers::retire_ros2_daemons(routers::reach_domain(reach), &routers::as_now(&seeing(vars)));
}

fn apply(command: &mut Command, vars: &[(String, Option<String>)]) {
    for (name, value) in vars {
        match value {
            Some(v) => command.env(name, v),
            None => command.env_remove(name),
        };
    }
}

/// In words: what the terminal reaches, for the line `crom shell` says first.
pub fn describe(reach: &Reach, vars: &[(String, Option<String>)]) -> String {
    let secured = vars.iter().any(|(n, v)| n == crom_core::security::SESSION_VARIABLE && v.is_some());
    let security = if secured { "security on" } else { "security off" };
    match reach {
        Reach::Local { domain } => format!("this computer (domain {domain}, its router, {security})"),
        Reach::Machine(r) => format!("{} (domain {}, router {}, {security})", r.machine, r.domain, r.endpoint),
    }
}

/// `crom run`: runs `args` seeing what `machine` reaches; its exit code.
pub fn run(machine: Option<&str>, args: &[String]) -> Result<i32, String> {
    let (program, rest) = args.split_first().ok_or("run: what to run comes after --")?;
    let reach = reach(machine)?;
    let vars = variables(&reach)?;
    let mut command = Command::new(program);
    command.args(rest);
    apply(&mut command, &vars);
    retire_daemons(&reach, &vars);
    let status = command.status();
    retire_daemons_after(&reach, &vars);
    let status = status.map_err(|e| format!("run: cannot run {program}: {e}"))?;
    Ok(status.code().unwrap_or(1))
}

/// `crom shell`: a shell that sees what `machine` reaches, until `exit`; its exit code.
pub fn shell(machine: Option<&str>) -> Result<i32, String> {
    if let Ok(inside) = std::env::var(SHELL_VARIABLE) {
        return Err(format!("this terminal is a crom shell of {inside} already: exit it first"));
    }
    let reach = reach(machine)?;
    let vars = variables(&reach)?;
    let name = routers::reach_name(&reach);
    let program = std::env::var("SHELL").ok().filter(|s| !s.is_empty()).unwrap_or_else(|| "/bin/bash".to_string());
    let mut command = Command::new(&program);
    apply(&mut command, &vars);
    // Bash says where the terminal points in its prompt; other shells only get the variables.
    let rc = std::path::Path::new(&program).file_name().is_some_and(|n| n == "bash").then(|| {
        let dir = std::env::var_os("XDG_RUNTIME_DIR").map_or_else(std::env::temp_dir, std::path::PathBuf::from);
        dir.join(format!("crom-shell-{}.rc", std::process::id()))
    });
    if let Some(rc) = &rc {
        let text = format!(
            "[ -f \"$HOME/.bashrc\" ] && . \"$HOME/.bashrc\"\nPS1={}\"$PS1\"\n",
            quoted(&format!("(crom@{name}) "))
        );
        std::fs::write(rc, text).map_err(|e| format!("shell: cannot write {}: {e}", rc.display()))?;
        command.arg("--rcfile").arg(rc).arg("-i");
    }
    eprintln!("crom shell: {}; exit to leave", describe(&reach, &vars));
    retire_daemons(&reach, &vars);
    let status = command.status();
    retire_daemons_after(&reach, &vars);
    if let Some(rc) = &rc {
        let _ = std::fs::remove_file(rc);
    }
    let status = status.map_err(|e| format!("shell: cannot run {program}: {e}"))?;
    Ok(status.code().unwrap_or(0))
}

/// Reads `[machine] [-- <command>...]` after `run`.
pub fn parse_run(args: &[&str]) -> Result<(Option<String>, Vec<String>), String> {
    run_of(&crate::grammar::read(&[&["run"], args].concat())?)
}

/// The machine and the command of `crom run`, from what the grammar read.
pub fn run_of(p: &crate::grammar::Parsed<'_>) -> Result<(Option<String>, Vec<String>), String> {
    if !p.ended {
        return Err("run: usage: crom run [machine] -- <command> [args...]".to_string());
    }
    if p.raw.is_empty() {
        return Err("run: what to run comes after --".to_string());
    }
    Ok((p.arg(0).map(str::to_string), p.raw.iter().map(|a| (*a).to_string()).collect()))
}
