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
         # A crash leaves its core, as large as the machine allows (D-192): never above the hard\n\
         # limit, which would keep it from starting.\n\
         ulimit -c \"$(ulimit -H -c)\" 2>/dev/null || true\n\
         release=\"$(cd \"$(dirname \"$0\")/..\" && pwd -P)\"\n\
         source \"$release/env/activate.sh\"\n\
         set +u\n\
         if [ -f \"$release/install/setup.bash\" ]; then source \"$release/install/setup.bash\"; fi\n\
         export ROS_DOMAIN_ID={domain}\n\
         export {clock}=\"${{{clock}:-{delta}}}\"\n{security}\
         if [ -f \"$release/crom.schedule\" ]; then export CROM_SCHEDULE=\"$release/crom.schedule\"; fi\n",
        name = system.name,
        domain = system.domain,
        clock = crom_core::routers::CLOCK_DELTA_VARIABLE,
        delta = crom_core::routers::CLOCK_DELTA_MS,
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
    // A ROS 2 node of rmw_zenoh as a client of the router, not a peer: a peer hears another
    // only over a direct link, which Zenoh makes by gossip and does not make again when it
    // fails, and the router carries nothing between two peers; cromd then saw neither the node
    // nor its data, with nothing said (a Unitree Go2, 2026-12-31). The router carries
    // everything of a client, which waits for its router (it may start before it listens).
    // Not the router itself; `env:` of the process may say otherwise.
    if !process.run.contains("rmw_zenohd") {
        out.push_str(
            "export ZENOH_CONFIG_OVERRIDE=\"${ZENOH_CONFIG_OVERRIDE:+$ZENOH_CONFIG_OVERRIDE;}mode=\\\"client\\\";connect/timeout_ms=-1;connect/exit_on_failure=false\"\n",
        );
    }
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
            // Asked for a niceness, it stays ordinary: its way in and out of ROS 2 too (D-193).
            if machine.cromd.nice.is_some() {
                flags.push_str(" --no-realtime");
            }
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

// What a unit runs: the verifier outside the releases checks the release `current` points
// to, then hands over to the script of the process (D-169). With rigor, a release that is not
// what was signed does not start.
fn exec_start(system: &System, machine: &Machine, process: &str) -> String {
    let root = unit_root(machine);
    let required = if system.closed { " --required" } else { "" };
    format!("ExecStart={root}/{} start {root} {process}{required}\n", crate::security::VERIFIER)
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
         {exec}\
         Restart=always\n\
         RestartSec=2\n\
         KillSignal=SIGINT\n\
         TimeoutStopSec=10\n",
        name = system.name,
        target = target_name(system),
        exec = exec_start(system, machine, "cromd"),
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
         {exec}\
         Restart=on-failure\n\
         RestartSec=2\n\
         KillSignal=SIGINT\n\
         TimeoutStopSec=10\n",
        process = process.name,
        name = system.name,
        target = target_name(system),
        cromd = service_name(system, "cromd"),
        after = after.join(" "),
        exec = exec_start(system, machine, &process.name),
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

/// The unit that finishes, at boot, a switch a reboot cut (D-169): back to the release it
/// came from, or committed if it was verified.
pub fn reconcile_unit(system: &System, machine: &Machine) -> String {
    format!(
        "[Unit]\n\
         Description=Finishes a switch of releases of CROM system {name} that was cut\n\
         \n\
         [Service]\n\
         Type=oneshot\n\
         ExecStart={root}/{switch} {root} {prefix} reconcile\n\
         \n\
         [Install]\n\
         WantedBy=default.target\n",
        name = system.name,
        root = unit_root(machine),
        switch = super::switch::SWITCH,
        prefix = prefix(system),
    )
}

/// How the switch judges a release good (see [`super::switch`]): its leader, whether
/// everything sealed must run, and how long it has to come up.
pub fn start_file(system: &System) -> String {
    format!(
        "leader={}\nclosed={}\nstart_timeout={}\n",
        system.leader.as_deref().unwrap_or(""),
        if system.closed { "yes" } else { "no" },
        system.start_timeout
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
        (format!("units/{}", service_name(system, "reconcile")), reconcile_unit(system, machine), false),
        (super::switch::START.to_string(), start_file(system), false),
    ];
    for p in &machine.processes {
        out.push((format!("bin/{}", p.name), script(system, p), true));
        out.push((format!("units/{}", service_name(system, &p.name)), process_unit(system, machine, p), false));
    }
    out
}
