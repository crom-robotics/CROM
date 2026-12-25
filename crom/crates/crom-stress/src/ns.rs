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

//! Namespaces without root: in a user namespace of its own the bench is root there, so it
//! makes machines (a network and a host name each) joined by veth pairs, puts netem on their
//! links and cuts them, and mounts a small tmpfs of its own. Nothing of the real machine is
//! touched; everything ends with the processes that hold it.

use std::os::unix::process::CommandExt;
use std::path::Path;
use std::process::{Child, Command, Stdio};
use std::sync::OnceLock;
use std::time::{Duration, Instant};

/// Runs `c` at most `timeout`; its output, or why it failed.
pub fn run(c: &mut Command, timeout: Duration) -> Result<String, String> {
    let what = format!("{:?}", c);
    let mut child = c
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| format!("{what}: {e}"))?;
    let deadline = Instant::now() + timeout;
    loop {
        match child.try_wait() {
            Ok(Some(_)) => break,
            Ok(None) if Instant::now() < deadline => std::thread::sleep(Duration::from_millis(5)),
            _ => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(format!("{what}: no answer in {timeout:?}"));
            }
        }
    }
    let out = child.wait_with_output().map_err(|e| format!("{what}: {e}"))?;
    let text = String::from_utf8_lossy(&out.stdout).into_owned();
    if out.status.success() {
        Ok(text)
    } else {
        Err(format!("{what}: {} {}", out.status, String::from_utf8_lossy(&out.stderr).trim()))
    }
}

// The PATH of the commands run as root of the namespaces: `ip` and `tc` live in sbin.
fn admin_path() -> String {
    let path = std::env::var("PATH").unwrap_or_default();
    format!("{path}:/usr/sbin:/sbin")
}

/// Why machines (network namespaces, veth, netem) cannot be made here; probed once.
pub fn net_unavailable() -> Option<String> {
    static WHY: OnceLock<Option<String>> = OnceLock::new();
    WHY.get_or_init(|| {
        let mut c = Command::new("unshare");
        c.args(["--user", "--map-root-user", "--net", "--uts", "--"]);
        c.args([
            "sh",
            "-c",
            "ip link add name x0 type veth peer name x1 && tc qdisc add dev x0 root netem delay 1ms && hostname x",
        ]);
        c.env("PATH", admin_path());
        run(&mut c, Duration::from_secs(10))
            .err()
            .map(|e| format!("no network namespaces for the user here (unshare -rn, veth, netem): {e}"))
    })
    .clone()
}

/// Why a tmpfs of its own cannot be mounted here; probed once.
pub fn mount_unavailable() -> Option<String> {
    static WHY: OnceLock<Option<String>> = OnceLock::new();
    WHY.get_or_init(|| {
        let mut c = Command::new("unshare");
        c.args(["--user", "--map-root-user", "--mount", "--"]);
        c.args(["sh", "-c", "mount -t tmpfs -o size=1m crom-stress /mnt"]);
        run(&mut c, Duration::from_secs(10))
            .err()
            .map(|e| format!("no mount namespaces for the user here (unshare -rm, tmpfs): {e}"))
    })
    .clone()
}

/// `command` run inside a mount namespace of its own where a tmpfs of `size` bytes is
/// mounted at `at` (an empty directory): what it sees there is gone with it.
pub fn in_own_tmpfs(at: &Path, size: u64, command: &mut Command) -> Command {
    let mut c = Command::new("unshare");
    c.args(["--user", "--map-root-user", "--mount", "--", "sh", "-c"]);
    c.arg(format!("mount -t tmpfs -o size={}k,mode=1777 crom-stress \"$1\" && shift && exec \"$@\"", size >> 10));
    c.arg("sh").arg(at).arg(command.get_program()).args(command.get_args());
    c
}

/// Machines: a user namespace where the bench is root, and per machine a network and a host
/// name of its own. Held by sleeping processes; gone when dropped.
pub struct Lab {
    // Holder of each machine; the first one made the user namespace.
    holders: Vec<Child>,
}

fn ns_of(pid: u32, what: &str) -> String {
    std::fs::read_link(format!("/proc/{pid}/ns/{what}")).map(|p| p.to_string_lossy().into_owned()).unwrap_or_default()
}

impl Lab {
    /// `names.len()` machines, each with its host name, alive at most `life`.
    pub fn new(names: &[&str], life: Duration) -> Result<Lab, String> {
        if let Some(why) = net_unavailable() {
            return Err(why);
        }
        let mut lab = Lab { holders: Vec::new() };
        let secs = life.as_secs().max(10).to_string();
        let ours = ns_of(std::process::id(), "net");
        for (m, name) in names.iter().enumerate() {
            let mut c = if m == 0 {
                let mut c = Command::new("unshare");
                c.args(["--user", "--map-root-user", "--net", "--uts", "--", "sleep", &secs]);
                c
            } else {
                let mut c = Command::new("nsenter");
                c.args(["-t", &lab.holders[0].id().to_string(), "-U", "--preserve-credentials", "--"]);
                c.args(["unshare", "--net", "--uts", "--", "sleep", &secs]);
                c
            };
            c.stdin(Stdio::null()).stdout(Stdio::null()).stderr(Stdio::null()).process_group(0);
            lab.holders.push(c.spawn().map_err(|e| format!("cannot make machine {name}: {e}"))?);
            let pid = lab.holders[m].id();
            // In its own network once its unshare took place.
            let deadline = Instant::now() + Duration::from_secs(5);
            let taken = |n: &str| !n.is_empty() && n != ours && (m == 0 || n != ns_of(lab.holders[0].id(), "net"));
            while !taken(&ns_of(pid, "net")) {
                if Instant::now() > deadline {
                    return Err(format!("machine {name} did not get a network of its own"));
                }
                std::thread::sleep(Duration::from_millis(5));
            }
            lab.sh(m, &format!("hostname {name} && ip link set lo up"))?;
        }
        Ok(lab)
    }

    /// The prefix that runs a program on machine `m`.
    pub fn enter(&self, m: usize) -> Vec<String> {
        let pid = self.holders[m].id().to_string();
        ["nsenter", "-t", &pid, "-U", "-n", "-u", "--preserve-credentials", "--"]
            .iter()
            .map(|s| s.to_string())
            .collect()
    }

    /// Runs `script` on machine `m`, as its root; its output.
    pub fn sh(&self, m: usize, script: &str) -> Result<String, String> {
        let enter = self.enter(m);
        let mut c = Command::new(&enter[0]);
        c.args(&enter[1..]).args(["sh", "-c", script]).env("PATH", admin_path());
        run(&mut c, Duration::from_secs(10))
    }

    /// Joins machines `a` and `b` with a veth pair: `dev_a` with `ip_a`, `dev_b` with `ip_b`
    /// (`/24`).
    pub fn link(&self, a: (usize, &str, &str), b: (usize, &str, &str)) -> Result<(), String> {
        let peer = self.holders[b.0].id();
        self.sh(a.0, &format!("ip link add name {} type veth peer name {} netns {peer}", a.1, b.1))?;
        for (m, dev, ip) in [a, b] {
            self.sh(m, &format!("ip addr add {ip}/24 dev {dev} && ip link set {dev} up"))?;
        }
        Ok(())
    }

    /// Puts netem `spec` (as `tc` takes it: `delay 20ms 5ms loss 2% ...`) on what `dev` of
    /// machine `m` sends; an empty spec takes it away.
    pub fn netem(&self, m: usize, dev: &str, spec: &str) -> Result<(), String> {
        if spec.is_empty() {
            self.sh(m, &format!("tc qdisc del dev {dev} root 2>/dev/null; true")).map(|_| ())
        } else {
            self.sh(m, &format!("tc qdisc replace dev {dev} root netem {spec}")).map(|_| ())
        }
    }

    /// Takes `dev` of machine `m` down (the link is cut both ways) or up again.
    pub fn set_link(&self, m: usize, dev: &str, up: bool) -> Result<(), String> {
        self.sh(m, &format!("ip link set {dev} {}", if up { "up" } else { "down" })).map(|_| ())
    }

    /// Waits until something listens on TCP `port` of machine `m`.
    pub fn wait_listen(&self, m: usize, port: u16, timeout: Duration) -> Result<(), String> {
        let deadline = Instant::now() + timeout;
        loop {
            let out = self.sh(m, "ss -Hltn")?;
            if out.lines().any(|l| l.split_whitespace().nth(3).is_some_and(|a| a.ends_with(&format!(":{port}")))) {
                return Ok(());
            }
            if Instant::now() > deadline {
                return Err(format!("nothing listens on port {port} of machine {m} after {timeout:?}"));
            }
            std::thread::sleep(Duration::from_millis(50));
        }
    }
}

impl Drop for Lab {
    fn drop(&mut self) {
        // The namespaces go with the last process in them.
        for h in self.holders.iter_mut().rev() {
            let _ = h.kill();
            let _ = h.wait();
        }
    }
}
