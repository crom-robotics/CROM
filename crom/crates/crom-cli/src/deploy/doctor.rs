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

//! `crom doctor`: whether a machine can take the system, and what to change if not.
//!
//! One `ssh` runs a probe that answers `key=value` lines; what they mean is decided here,
//! so that every case can be tried without a machine.

use super::remote::{self, Target};
use super::system::{Machine, System};
use std::collections::BTreeMap;
use std::time::Duration;

/// How a check came out.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    /// Fine.
    Ok,
    /// It would work, not as well as it should.
    Warn,
    /// It would not work.
    Fail,
}

/// One check.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Check {
    /// How it came out.
    pub level: Level,
    /// What was found, and what to do when it is not fine.
    pub text: String,
}

/// The least free space for a release and its environment, and what is too little.
const FREE_WARN_KB: u64 = 4 * 1024 * 1024;
const FREE_FAIL_KB: u64 = 1024 * 1024;
// A navigation stack took more than 512 MiB of it.
const SHM_WARN_KB: u64 = 1024 * 1024;

/// The root of a machine as the shell on it writes it.
pub fn shell_root(machine: &Machine) -> String {
    match machine.root.strip_prefix("~/") {
        Some(rest) => format!("\"$HOME\"/'{rest}'"),
        None => format!("'{}'", machine.root),
    }
}

/// The probe run on the machine.
pub fn probe(machine: &Machine) -> String {
    format!(
        r#"root={root}
echo "user=$(id -un)"
echo "uid=$(id -u)"
echo "machine=$(uname -m)"
echo "kernel=$(uname -r)"
echo "ptrace_scope=$(cat /proc/sys/kernel/yama/ptrace_scope 2>/dev/null)"
echo "systemd=$(systemctl --user is-system-running 2>/dev/null)"
if [ -e "/var/lib/systemd/linger/$(id -un)" ]; then echo linger=yes; else echo "linger=$(loginctl show-user "$(id -un)" -p Linger --value 2>/dev/null)"; fi
d="$root"; while [ ! -e "$d" ]; do d="$(dirname "$d")"; done
echo "free_kb=$(df -Pk "$d" | awk 'NR==2 {{print $4}}')"
if mkdir -p "$root" 2>/dev/null && touch "$root/.crom-doctor" 2>/dev/null; then rm -f "$root/.crom-doctor"; echo writable=yes; else echo writable=no; fi
echo "ntp=$(timedatectl show -p NTPSynchronized --value 2>/dev/null)"
echo "shm_kb=$(df -Pk /dev/shm 2>/dev/null | awk 'NR==2 {{print $2}}')"
manager=$(pgrep -u "$(id -u)" -x systemd | head -1)
if [ -n "$manager" ]; then echo "rtprio=$(awk '/Max realtime priority/ {{print $5}}' /proc/$manager/limits)"; echo "nice=$(awk '/Max nice priority/ {{print $5}}' /proc/$manager/limits)"; fi
echo "cpus=$(nproc --all)"
echo "controllers=$(cat /sys/fs/cgroup/user.slice/user-$(id -u).slice/user@$(id -u).service/cgroup.controllers 2>/dev/null)"
{cores}for t in rsync tar bash openssl sha256sum; do if command -v $t >/dev/null; then echo "has_$t=yes"; else echo "has_$t=no"; fi; done
echo done=yes
"#,
        root = shell_root(machine),
        cores = super::cores::PROBE,
    )
}

// Whether a kernel `uname -r` can seal memory as CROM needs (Linux 5.1, F_SEAL_FUTURE_WRITE).
fn sealing_kernel(release: &str) -> Option<bool> {
    let mut parts = release.split(|c: char| !c.is_ascii_digit());
    let major: u32 = parts.next()?.parse().ok()?;
    let minor: u32 = parts.next()?.parse().ok()?;
    Some((major, minor) >= (5, 1))
}

fn platform_of(uname: &str) -> Option<&'static str> {
    match uname {
        "x86_64" | "amd64" => Some("linux-64"),
        "aarch64" | "arm64" => Some("linux-aarch64"),
        _ => None,
    }
}

fn kb(n: u64) -> String {
    if n >= 1024 * 1024 {
        format!("{:.1} GiB", n as f64 / (1024.0 * 1024.0))
    } else {
        format!("{} MiB", n / 1024)
    }
}

/// What the answers of the probe mean for `machine` of `system`.
pub fn evaluate(system: &System, machine: &Machine, answers: &str) -> Vec<Check> {
    let found: BTreeMap<&str, &str> = answers.lines().filter_map(|l| l.split_once('=')).collect();
    let get = |k: &str| found.get(k).copied().unwrap_or("").trim();
    let mut out = Vec::new();
    let mut say = |level, text: String| out.push(Check { level, text });
    if get("done") != "yes" {
        say(Level::Fail, "the probe did not finish: is bash the shell of the user?".to_string());
        return out;
    }
    let user = get("user");
    say(Level::Ok, format!("reached by ssh as {user}"));

    match platform_of(get("machine")) {
        Some(p) if p == machine.platform => say(Level::Ok, format!("{p}, as described")),
        Some(p) => say(Level::Fail, format!("it is {p}, not {}: write `platform: {p}`", machine.platform)),
        None => say(
            Level::Fail,
            format!("a {} machine: only {} are supported", get("machine"), super::system::PLATFORMS.join(", ")),
        ),
    }

    // Sealed memory (D-113): what one component writes no other process of the user writes.
    match sealing_kernel(get("kernel")) {
        Some(true) => say(Level::Ok, format!("Linux {}: it seals the memory of its components", get("kernel"))),
        Some(false) => say(
            if system.closed { Level::Fail } else { Level::Warn },
            format!(
                "Linux {}: it cannot seal memory (5.1 or newer can): a process of the user could write what \
                 another one writes{}",
                get("kernel"),
                if system.closed { "; a closed system needs it" } else { "" }
            ),
        ),
        None => say(Level::Warn, format!("its kernel '{}' does not say its version", get("kernel"))),
    }
    match get("ptrace_scope") {
        "" => say(Level::Warn, "no Yama: a process of the user may debug another, and write its memory".into()),
        "0" => say(
            Level::Warn,
            "kernel.yama.ptrace_scope is 0: a process of the user may debug another, and write its memory \
             (1 or more: only who started it)"
                .into(),
        ),
        scope => {
            say(Level::Ok, format!("kernel.yama.ptrace_scope {scope}: a process is debugged only by who started it"))
        }
    }

    match get("systemd") {
        "running" => say(Level::Ok, format!("systemd runs services for {user}")),
        "degraded" => {
            say(Level::Warn, format!("systemd runs services for {user}, but some failed: systemctl --user --failed"))
        }
        other => {
            let state = if other.is_empty() { "none" } else { other };
            say(
                Level::Fail,
                format!(
                    "systemd does not run services for {user} (state: {state}): log in once, or enable lingering below"
                ),
            )
        }
    }
    if get("linger") == "yes" {
        say(Level::Ok, "its services keep running when nobody is logged in".to_string());
    } else {
        say(Level::Fail, format!("its services would stop when {user} logs out: sudo loginctl enable-linger {user}"));
    }

    match get("writable") {
        "yes" => say(Level::Ok, format!("{} can be written", machine.root)),
        _ => say(
            Level::Fail,
            format!(
                "{} cannot be created or written by {user}: choose another root, or give it to {user}",
                machine.root
            ),
        ),
    }
    match get("free_kb").parse::<u64>() {
        Ok(n) if n < FREE_FAIL_KB => say(
            Level::Fail,
            format!("{} free where {} goes: an environment needs more than 1 GiB", kb(n), machine.root),
        ),
        Ok(n) if n < FREE_WARN_KB => {
            say(Level::Warn, format!("{} free where {} goes: a few releases fit, not many", kb(n), machine.root))
        }
        Ok(n) => say(Level::Ok, format!("{} free", kb(n))),
        Err(_) => say(Level::Warn, "how much space is free is unknown".to_string()),
    }

    match get("ntp") {
        "yes" => say(Level::Ok, "its clock is synchronized".to_string()),
        // Nothing of CROM needs it (D-27, D-197): the machines of the domain keep one time
        _ => say(
            Level::Ok,
            "its clock is not synchronized by the system: CROM keeps one time for the machines of the domain"
                .to_string(),
        ),
    }
    match get("shm_kb").parse::<u64>() {
        Ok(n) if n < SHM_WARN_KB => {
            say(Level::Warn, format!("/dev/shm holds {}: a navigation stack, images or clouds need more (it is half of the memory by default)", kb(n)))
        }
        Ok(n) => say(Level::Ok, format!("/dev/shm holds {}", kb(n))),
        Err(_) => say(Level::Fail, "there is no /dev/shm: CROM keeps its topics there".to_string()),
    }

    // What each process asks for, and the daemon.
    let daemon = "cromd".to_string();
    let asked = || {
        machine.processes.iter().map(|p| (&p.name, p.realtime, p.nice, &p.cpus)).chain(std::iter::once((
            &daemon,
            machine.cromd.realtime,
            machine.cromd.nice,
            &machine.cromd.cpus,
        )))
    };
    let wanted = asked().filter_map(|(name, realtime, _, _)| realtime.map(|r| (r, name))).max();
    if let Some((priority, process)) = wanted {
        match get("rtprio").parse::<u32>() {
            Ok(n) if n >= priority => say(Level::Ok, format!("realtime priorities up to {n} allowed")),
            Ok(n) => say(
                Level::Fail,
                format!(
                    "{process} asks for realtime {priority}, {user} may have up to {n}: add `{user} - rtprio 99` to \
                     /etc/security/limits.d/crom.conf, then sudo systemctl restart user@{}",
                    get("uid")
                ),
            ),
            Err(_) => say(Level::Warn, "the realtime limit of the services is unknown".to_string()),
        }
    }
    // A niceness below zero needs the limit too (RLIMIT_NICE n allows down to 20 - n).
    let lowest = asked().filter_map(|(name, _, nice, _)| nice.filter(|n| *n < 0).map(|n| (n, name))).min();
    if let Some((nice, process)) = lowest {
        match get("nice").parse::<i32>() {
            Ok(n) if 20 - n <= nice => say(Level::Ok, format!("niceness down to {} allowed", 20 - n)),
            Ok(n) => say(
                Level::Fail,
                format!(
                    "{process} asks for nice {nice}, {user} may go down to {}: add `{user} - nice -20` to \
                     /etc/security/limits.d/crom.conf, then sudo systemctl restart user@{}",
                    20 - n,
                    get("uid")
                ),
            ),
            Err(_) => say(Level::Warn, "the niceness limit of the services is unknown".to_string()),
        }
    }
    let highest = asked().flat_map(|(name, _, _, cpus)| cpus.iter().map(move |c| (*c, name))).max();
    match (highest, get("cpus").parse::<u32>()) {
        (Some((cpu, process)), Ok(n)) if cpu >= n => say(
            Level::Fail,
            format!("{process} is given CPU {cpu}, and the machine has {n} (0 to {})", n.saturating_sub(1)),
        ),
        (_, Ok(n)) => say(Level::Ok, format!("{n} CPUs")),
        _ => {}
    }
    if machine.processes.iter().any(|p| p.memory.is_some()) {
        if get("controllers").split_whitespace().any(|c| c == "memory") {
            say(Level::Ok, "memory limits are applied".to_string());
        } else {
            say(
                Level::Warn,
                "memory limits would be ignored: the memory controller is not delegated to user services".to_string(),
            );
        }
    }
    // Where a crash leaves its core (D-192): asked of a probe that knows; an older one does not.
    if found.contains_key("core_pattern") {
        let kept =
            super::cores::kept(get("core_pattern"), get("core_uses_pid") == "1", get("apport_unpackaged") == "yes");
        let (level, text) = super::cores::check(&kept);
        say(level, text);
        if let Some((level, text)) = super::cores::hard_limit(get("core_hard")) {
            say(level, text);
        }
    }
    for tool in ["rsync", "tar", "bash"] {
        if get(&format!("has_{tool}")) != "yes" {
            say(Level::Fail, format!("{tool} is not installed: sudo apt install {tool}"));
        }
    }
    // What checks that a release is what was signed (D-114): required with rigor.
    for (tool, package) in [("openssl", "openssl"), ("sha256sum", "coreutils")] {
        if get(&format!("has_{tool}")) != "yes" {
            let level = if system.closed { Level::Fail } else { Level::Warn };
            say(level, format!("{tool} is not installed: its releases cannot be checked (sudo apt install {package})"));
        }
    }
    let _ = system;
    out
}

/// Checks a machine.
pub fn doctor(system: &System, machine: &Machine) -> Result<Vec<Check>, String> {
    let target = Target::parse(&machine.ssh)?;
    let answer = match remote::script(&target, &probe(machine), Duration::from_secs(40)) {
        Ok(answer) => answer,
        Err(e) => return Ok(vec![Check { level: Level::Fail, text: format!("{e}: install openssh-client here") }]),
    };
    if answer.timed_out {
        return Ok(vec![Check { level: Level::Fail, text: format!("{} did not answer in 40 s", machine.ssh) }]);
    }
    if !answer.ok() && !answer.stdout.contains("done=yes") {
        let why = answer.stderr.lines().rev().find(|l| !l.trim().is_empty()).unwrap_or("no answer").trim();
        let port = target.port.map(|p| format!("-p {p} ")).unwrap_or_default();
        return Ok(vec![Check {
            level: Level::Fail,
            text: format!(
                "cannot reach {} by ssh ({why}): it must let you in with a key, without a password \
                 (ssh-copy-id {port}{})",
                machine.ssh, target.destination
            ),
        }]);
    }
    Ok(evaluate(system, machine, &answer.stdout))
}

/// The checks as `crom doctor` prints them, and whether none failed.
pub fn report(machine: &Machine, checks: &[Check]) -> (String, bool) {
    let mut out = format!("{} ({}):\n", machine.name, machine.ssh);
    for c in checks {
        let mark = match c.level {
            Level::Ok => "ok  ",
            Level::Warn => "warn",
            Level::Fail => "FAIL",
        };
        out.push_str(&format!("  {mark} {}\n", c.text));
    }
    let fails = checks.iter().filter(|c| c.level == Level::Fail).count();
    let warns = checks.iter().filter(|c| c.level == Level::Warn).count();
    match (fails, warns) {
        (0, 0) => out.push_str("ready\n"),
        (0, w) => out.push_str(&format!("ready, with {w} warning(s)\n")),
        (f, _) => out.push_str(&format!("not ready: {f} problem(s) to fix first\n")),
    }
    (out, fails == 0)
}
