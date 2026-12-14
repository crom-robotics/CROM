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

//! Talking to a machine: `ssh` and `rsync`, never waiting forever, never asking for a
//! password.

use std::io::{Read, Write};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

/// Extra `ssh` options, separated by spaces (a key, a known hosts file).
pub const OPTIONS_VARIABLE: &str = "CROM_SSH_OPTIONS";

/// Where a machine is reached.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Target {
    /// `user@host`, `host` or an alias.
    pub destination: String,
    /// The port, when one is given.
    pub port: Option<u16>,
}

impl Target {
    /// `user@host`, `host`, an alias, any of them with `:port`; `[addr]:port` for IPv6.
    pub fn parse(ssh: &str) -> Result<Target, String> {
        let bad = || format!("'{ssh}' is not user@host[:port]");
        if ssh.is_empty() || ssh.starts_with('-') || ssh.contains(char::is_whitespace) {
            return Err(bad());
        }
        let (user, host) = match ssh.rsplit_once('@') {
            Some((u, h)) if !u.is_empty() => (Some(u), h),
            Some(_) => return Err(bad()),
            None => (None, ssh),
        };
        let with_user = |h: &str| match user {
            Some(u) => format!("{u}@{h}"),
            None => h.to_string(),
        };
        let (host, port) = if let Some(rest) = host.strip_prefix('[') {
            let (addr, after) = rest.split_once(']').ok_or_else(bad)?;
            match after.strip_prefix(':') {
                Some(p) => (addr.to_string(), Some(p)),
                None if after.is_empty() => (addr.to_string(), None),
                None => return Err(bad()),
            }
        } else if host.matches(':').count() == 1 {
            let (h, p) = host.split_once(':').ok_or_else(bad)?;
            (h.to_string(), Some(p))
        } else {
            // No port, or an IPv6 address without brackets.
            (host.to_string(), None)
        };
        if host.is_empty() {
            return Err(bad());
        }
        let port = match port {
            Some(p) => Some(p.parse::<u16>().ok().filter(|p| *p > 0).ok_or_else(bad)?),
            None => None,
        };
        Ok(Target { destination: with_user(&host), port })
    }

    /// The options of `ssh` for this machine: no questions, no endless waits.
    pub fn ssh_options(&self) -> Vec<String> {
        let mut out: Vec<String> = [
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=10",
            "-o",
            "ServerAliveInterval=5",
            "-o",
            "ServerAliveCountMax=3",
            "-o",
            "StrictHostKeyChecking=accept-new",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        if let Some(port) = self.port {
            out.extend(["-p".to_string(), port.to_string()]);
        }
        if let Ok(extra) = std::env::var(OPTIONS_VARIABLE) {
            out.extend(extra.split_whitespace().map(str::to_string));
        }
        out
    }

    /// `rsync -e` for this machine.
    pub fn rsync_shell(&self) -> String {
        let mut words = vec!["ssh".to_string()];
        words.extend(self.ssh_options());
        words.join(" ")
    }
}

/// What a command said and how it ended.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Output {
    /// Its exit code; `None` when it was killed or did not end in time.
    pub code: Option<i32>,
    /// Its standard output.
    pub stdout: String,
    /// Its standard error.
    pub stderr: String,
    /// Whether it was killed for taking too long.
    pub timed_out: bool,
}

impl Output {
    /// Whether it ended well.
    pub fn ok(&self) -> bool {
        self.code == Some(0)
    }
}

/// Runs `command` with `input` on its standard input, killed after `limit`.
pub fn run(mut command: Command, input: &str, limit: Duration) -> Result<Output, String> {
    let name = format!("{:?}", command.get_program());
    let mut child = command
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| format!("cannot run {name}: {e}"))?;
    let mut stdin = child.stdin.take();
    let input = input.to_string();
    let writer = std::thread::spawn(move || {
        if let Some(s) = stdin.as_mut() {
            let _ = s.write_all(input.as_bytes());
        }
    });
    let reader = |mut pipe: Box<dyn Read + Send>| {
        std::thread::spawn(move || {
            let mut buffer = Vec::new();
            let _ = pipe.read_to_end(&mut buffer);
            String::from_utf8_lossy(&buffer).into_owned()
        })
    };
    let out = child.stdout.take().map(|p| reader(Box::new(p)));
    let err = child.stderr.take().map(|p| reader(Box::new(p)));
    let deadline = Instant::now() + limit;
    let mut timed_out = false;
    let status = loop {
        match child.try_wait() {
            Ok(Some(status)) => break Some(status),
            Ok(None) if Instant::now() >= deadline => {
                let _ = child.kill();
                timed_out = true;
                break child.wait().ok();
            }
            Ok(None) => std::thread::sleep(Duration::from_millis(20)),
            Err(e) => return Err(format!("waiting for {name}: {e}")),
        }
    };
    let _ = writer.join();
    let stdout = out.map(|t| t.join().unwrap_or_default()).unwrap_or_default();
    let stderr = err.map(|t| t.join().unwrap_or_default()).unwrap_or_default();
    Ok(Output { code: if timed_out { None } else { status.and_then(|s| s.code()) }, stdout, stderr, timed_out })
}

/// What every command on the machine starts with: where the systemd of its user is. A
/// command run by ssh is not always given it (Ubuntu on a Raspberry Pi is not), and without
/// it `systemctl --user` sees no manager even when one runs.
pub const USER_SYSTEMD: &str = "export XDG_RUNTIME_DIR=\"${XDG_RUNTIME_DIR:-/run/user/$(id -u)}\"; \
[ -n \"${DBUS_SESSION_BUS_ADDRESS:-}\" ] || export DBUS_SESSION_BUS_ADDRESS=\"unix:path=$XDG_RUNTIME_DIR/bus\"\n";

/// The host a target reaches, as ssh resolves it (an alias of `~/.ssh/config` gives its
/// `HostName`); the part after `user@` if ssh cannot say.
pub fn host_of(target: &Target) -> String {
    let given = target.destination.rsplit('@').next().unwrap_or(&target.destination).to_string();
    let mut ssh = Command::new("ssh");
    ssh.args(["-G", &target.destination]);
    run(ssh, "", Duration::from_secs(10))
        .ok()
        .filter(Output::ok)
        .and_then(|o| o.stdout.lines().find_map(|l| l.strip_prefix("hostname ").map(|h| h.trim().to_string())))
        .filter(|h| !h.is_empty())
        .unwrap_or(given)
}

/// The Zenoh endpoint of the router of a machine at `host` (rmw_zenohd listens on 7447),
/// over TLS when the system is secured.
pub fn router_endpoint(host: &str, secured: bool) -> String {
    let host = host.trim_start_matches('[').trim_end_matches(']');
    let proto = if secured { "tls" } else { "tcp" };
    if host.contains(':') {
        format!("{proto}/[{host}]:7447")
    } else {
        format!("{proto}/{host}:7447")
    }
}

/// Runs a bash script on the machine.
pub fn script(target: &Target, script: &str, limit: Duration) -> Result<Output, String> {
    let mut command = Command::new("ssh");
    command.args(target.ssh_options()).arg(&target.destination).arg("bash -s");
    run(command, &format!("{USER_SYSTEMD}{script}"), limit)
}
