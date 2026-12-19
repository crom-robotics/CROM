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

//! What a release holds besides its code: a script per process and the systemd user units
//! that run them.
//!
//! A release is a directory: `src` (the workspace), `install` (what was built), `env` (a
//! link to the environment it was built in), `bin` (the scripts) and `units`. The units
//! run `<root>/current/bin/<process>`: switching `current` and installing the units of
//! the release switches everything, commands and limits included.

use super::system::{Machine, Process, System};
use crom_core::security::{LOG_FILTER, ROUTER_VARIABLE, SESSION_VARIABLE};

/// The name units of `system` start with.
pub fn prefix(system: &System) -> String {
    format!("crom-{}", system.name)
}

/// The target that starts and stops the whole system.
pub fn target_name(system: &System) -> String {
    format!("{}.target", prefix(system))
}

/// The unit of a process (`cromd` for the daemon).
pub fn service_name(system: &System, process: &str) -> String {
    format!("{}-{process}.service", prefix(system))
}

/// A name in single quotes for the shell.
pub fn quoted_name(text: &str) -> String {
    quoted(text)
}

// A value in single quotes for the shell.
fn quoted(text: &str) -> String {
    format!("'{}'", text.replace('\'', "'\\''"))
}

// The root as systemd writes it: `%h` is the home of the user.
fn unit_root(machine: &Machine) -> String {
    match machine.root.strip_prefix("~/") {
        Some(rest) => format!("%h/{rest}"),
        None => machine.root.clone(),
    }
}

// The first lines of every script: where the release is, its environment, what it built.
fn preamble(system: &System, what: &str) -> String {
    format!(
        "#!/bin/bash\n\
         # {what} of system {name}: written by crom deploy.\n\
         set -e\n\
         release=\"$(cd \"$(dirname \"$0\")/..\" && pwd -P)\"\n\
         source \"$release/env/activate.sh\"\n\
         set +u\n\
         if [ -f \"$release/install/setup.bash\" ]; then source \"$release/install/setup.bash\"; fi\n\
         export ROS_DOMAIN_ID={domain}\n{security}\
         if [ -f \"$release/crom.schedule\" ]; then export CROM_SCHEDULE=\"$release/crom.schedule\"; fi\n",
        name = system.name,
        domain = system.domain,
        security = if system.security { security() } else { String::new() },
    )
}

// With security on: the certificates of the machine, the configurations made on it, and
// Zenoh's log without the expected notice about TLS names, unless RUST_LOG says otherwise.
fn security() -> String {
    format!(
        "export CROM_SECURITY_DIR=\"$release/security\"\n\
         export {SESSION_VARIABLE}=\"$release/security/session.json5\"\n\
         export {ROUTER_VARIABLE}=\"$release/security/router.json5\"\n\
         export RUST_LOG=\"${{RUST_LOG:-{LOG_FILTER}}}\"\n"
    )
}

/// The script of a process: its environment, then its command, from the root of the
/// workspace.
pub fn script(system: &System, process: &Process) -> String {
    let mut out = preamble(system, &format!("Process {}", process.name));
    for (key, value) in &process.env {
        out.push_str(&format!("export {key}={}\n", quoted(value)));
    }
    out.push_str("cd \"$release/src\"\n");
    out.push_str(&format!("exec {}\n", process.run));
    out
}

/// A script that runs any command in the environment of its release:
/// `~/crom/current/bin/run crom graph`.
pub fn run_script(system: &System) -> String {
    let mut out = preamble(system, "Any command in the environment");
    out.push_str("exec \"$@\"\n");
    out
}

/// The script of the daemon of a machine, with the clock it keeps.
pub fn cromd_script(system: &System, machine: &Machine) -> String {
    let mut out = preamble(system, "The daemon");
    // Before anything: the release is what was signed (D-114). Required with rigor.
    let check = crate::security::verify_script("\"$anchor\"", "\"$release\"");
    let refuse = if system.closed { "exit 1" } else { "true" };
    out.push_str(&format!(
        "anchor=\"$(cd \"$release/../..\" && pwd -P)/trust/ca.pem\"\n\
         if [ ! -f \"$anchor\" ]; then\n  \
           echo \"cromd: no authority to check the release against ($anchor)\" >&2; {refuse}\n\
         elif ! {check}then\n  \
           echo \"cromd: the release is not what was signed\" >&2; {refuse}\n\
         fi\n",
        check = check.trim_end().to_string() + "\n"
    ));
    // From the workspace or from the environment, wherever crom is installed.
    out.push_str(&format!(
        "for prefix in ${{AMENT_PREFIX_PATH//:/ }}; do\n  \
         if [ -x \"$prefix/lib/crom/cromd\" ]; then exec \"$prefix/lib/crom/cromd\" --clock {}{}; fi\n\
         done\n\
         echo \"cromd not found: crom is neither in the workspace nor in the environment\" >&2\n\
         exit 1\n",
        machine.clock,
        {
            // What may leave and enter (names checked when the file was read: no quotes in them).
            let mut flags = String::from(if machine.time_reference { " --time-reference" } else { "" });
            // A closed system: only what was sealed runs here (crom deploy writes the seal).
            if system.closed {
                flags.push_str(&format!(" --sealed \"$release/crom.sealed.yaml\" --machine {}", quoted(&machine.name)));
            }
            // Its modes, kept by the daemon from the start (D-105).
            if system.modes.is_some() && system.modes_machine.as_deref() == Some(machine.name.as_str()) {
                flags.push_str(" --modes \"$release/crom.modes\"");
            }
            // Its black box, on from the start (D-109).
            if system.blackbox.is_some() {
                flags.push_str(" --blackbox \"$release/crom.blackbox\"");
            }
            // The components it puts back to work, from the start (D-112).
            if !system.restart.components.is_empty() {
                flags.push_str(" --restart \"$release/crom.restart\"");
            }
            // Its checked topics, from the start (D-110).
            if !system.integrity.is_empty() {
                flags.push_str(" --integrity \"$release/crom.integrity\"");
            }
            // How long the messages of its topics are good for, from the start (Aud-8).
            if !system.valid_for.is_empty() {
                flags.push_str(" --valid-for \"$release/crom.valid_for\"");
            }
            for (flag, list) in [("--export", &machine.export), ("--import", &machine.import)] {
                if let Some(names) = list {
                    flags.push_str(&format!(" {flag} '{}'", names.join(",")));
                }
            }
            flags
        }
    ));
    out
}

// How a unit is scheduled and limited.
fn scheduling(realtime: Option<u32>, nice: Option<i32>, cpus: &[u32], memory: Option<u64>) -> String {
    let mut out = String::new();
    if let Some(priority) = realtime {
        out.push_str(&format!("CPUSchedulingPolicy=fifo\nCPUSchedulingPriority={priority}\nLimitRTPRIO={priority}\n"));
    }
    if let Some(nice) = nice {
        out.push_str(&format!("Nice={nice}\n"));
    }
    if !cpus.is_empty() {
        let cpus: Vec<String> = cpus.iter().map(u32::to_string).collect();
        out.push_str(&format!("CPUAffinity={}\n", cpus.join(" ")));
    }
    if let Some(memory) = memory {
        // systemd reads K, M, G and T as powers of 1024, as CROM does.
        out.push_str(&format!("MemoryMax={}\n", crom_core::units::size_text(memory)));
    }
    out
}

/// The unit of the daemon.
pub fn cromd_unit(system: &System, machine: &Machine) -> String {
    let c = &machine.cromd;
    let mut out = format!(
        "[Unit]\n\
         Description=CROM daemon of {name}\n\
         PartOf={target}\n\
         \n\
         [Service]\n\
         Type=notify\n\
         NotifyAccess=main\n\
         WatchdogSec=15\n\
         ExecStart={root}/current/bin/cromd\n\
         Restart=always\n\
         RestartSec=2\n\
         KillSignal=SIGINT\n\
         TimeoutStopSec=10\n",
        name = system.name,
        target = target_name(system),
        root = unit_root(machine),
    );
    out.push_str(&scheduling(c.realtime, c.nice, &c.cpus, c.memory));
    out
}

/// The unit of a process.
pub fn process_unit(system: &System, machine: &Machine, process: &Process) -> String {
    let mut after = vec![service_name(system, "cromd")];
    after.extend(process.after.iter().map(|a| service_name(system, a)));
    let mut out = format!(
        "[Unit]\n\
         Description={process} of CROM system {name}\n\
         PartOf={target}\n\
         Requires={cromd}\n\
         After={after}\n\
         \n\
         [Service]\n\
         ExecStart={root}/current/bin/{process}\n\
         Restart=on-failure\n\
         RestartSec=2\n\
         KillSignal=SIGINT\n\
         TimeoutStopSec=10\n",
        process = process.name,
        name = system.name,
        target = target_name(system),
        cromd = service_name(system, "cromd"),
        after = after.join(" "),
        root = unit_root(machine),
    );
    // A process that runs supervised components is started again only as often as they may
    // be (D-112): its first start and `max` more in `within`; past that, systemd leaves it.
    if let Some(p) = system.restart_units.get(&(machine.name.clone(), process.name.clone())) {
        let limit = format!("StartLimitBurst={}\nStartLimitIntervalSec={}\n", p.max + 1, p.within.as_secs());
        out = out.replacen("\n\n[Service]", &format!("\n{limit}\n[Service]"), 1);
    }
    out.push_str(&scheduling(process.realtime, process.nice, &process.cpus, process.memory));
    out
}

/// The target of the system: everything it has.
pub fn target_unit(system: &System, machine: &Machine) -> String {
    let mut wants = vec![service_name(system, "cromd")];
    wants.extend(machine.processes.iter().map(|p| service_name(system, &p.name)));
    format!(
        "[Unit]\n\
         Description=CROM system {name} on {machine}\n\
         Wants={wants}\n\
         \n\
         [Install]\n\
         WantedBy=default.target\n",
        name = system.name,
        machine = machine.name,
        wants = wants.join(" "),
    )
}

/// Every file of a release besides its code, as (path in the release, contents,
/// executable).
pub fn files(system: &System, machine: &Machine) -> Vec<(String, String, bool)> {
    let mut out = vec![
        ("bin/cromd".to_string(), cromd_script(system, machine), true),
        ("bin/run".to_string(), run_script(system), true),
        (format!("units/{}", service_name(system, "cromd")), cromd_unit(system, machine), false),
        (format!("units/{}", target_name(system)), target_unit(system, machine), false),
    ];
    for p in &machine.processes {
        out.push((format!("bin/{}", p.name), script(system, p), true));
        out.push((format!("units/{}", service_name(system, &p.name)), process_unit(system, machine, p), false));
    }
    out
}
