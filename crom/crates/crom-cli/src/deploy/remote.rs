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

/// What a command said since the last look at it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Heard<'a> {
    /// The whole lines that came on its standard output.
    pub lines: &'a str,
    /// Whether it said anything at all, on either output.
    pub any: bool,
}

/// How often a command that runs is looked at, for whoever follows it.
const FOLLOW_EVERY: Duration = Duration::from_millis(500);

/// Runs `command` with `input` on its standard input, killed after `limit`.
pub fn run(command: Command, input: &str, limit: Duration) -> Result<Output, String> {
    run_followed(command, input, limit, &mut |_| {})
}

// What a pipe gave so far, for its reader and whoever looks meanwhile.
type Said = std::sync::Mutex<Vec<u8>>;

fn drain(pipe: Option<impl Read>, said: &Said) {
    let mut chunk = [0u8; 8192];
    let Some(mut pipe) = pipe else { return };
    loop {
        match pipe.read(&mut chunk) {
            Ok(0) => return,
            Ok(n) => said.lock().unwrap_or_else(|e| e.into_inner()).extend_from_slice(&chunk[..n]),
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {}
            Err(_) => return,
        }
    }
}

/// [`run`], telling `on` what it says while it runs, a few times a second (also when it
/// says nothing: who follows it knows it still runs).
pub fn run_followed(
    mut command: Command,
    input: &str,
    limit: Duration,
    on: &mut dyn FnMut(Heard<'_>),
) -> Result<Output, String> {
    let name = format!("{:?}", command.get_program());
    let mut child = command
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| format!("cannot run {name}: {e}"))?;
    let mut stdin = child.stdin.take();
    let (stdout, stderr) = (child.stdout.take(), child.stderr.take());
    let deadline = Instant::now() + limit;
    // The pipes are fed and drained by threads of this call, joined before it returns.
    let (out, err) = (Said::default(), Said::default());
    let (mut told, mut seen, mut next) = (0, 0, Instant::now() + FOLLOW_EVERY);
    let mut follow = || {
        let errors = err.lock().unwrap_or_else(|e| e.into_inner()).len();
        let (lines, all) = {
            let said = out.lock().unwrap_or_else(|e| e.into_inner());
            let end = said[told..].iter().rposition(|b| *b == b'\n').map_or(told, |i| told + i + 1);
            let lines = String::from_utf8_lossy(&said[told..end]).into_owned();
            told = end;
            (lines, said.len() + errors)
        };
        on(Heard { lines: &lines, any: all > seen });
        seen = all;
    };
    let (status, timed_out) = std::thread::scope(|scope| {
        scope.spawn(|| {
            if let Some(s) = stdin.as_mut() {
                let _ = s.write_all(input.as_bytes());
            }
            drop(stdin.take());
        });
        scope.spawn(|| drain(stdout, &out));
        scope.spawn(|| drain(stderr, &err));
        let mut timed_out = false;
        let status = loop {
            match child.try_wait() {
                Ok(Some(status)) => break Ok(Some(status)),
                Ok(None) if Instant::now() >= deadline => {
                    let _ = child.kill();
                    timed_out = true;
                    break Ok(child.wait().ok());
                }
                Ok(None) => {
                    if Instant::now() >= next {
                        follow();
                        next = Instant::now() + FOLLOW_EVERY;
                    }
                    std::thread::sleep(Duration::from_millis(20));
                }
                Err(e) => {
                    let _ = child.kill();
                    break Err(format!("waiting for {name}: {e}"));
                }
            }
        };
        (status, timed_out)
    });
    let status = status?;
    let text = |said: Said| String::from_utf8_lossy(&said.into_inner().unwrap_or_else(|e| e.into_inner())).into_owned();
    let (stdout, stderr) = (text(out), text(err));
    Ok(Output { code: if timed_out { None } else { status.and_then(|s| s.code()) }, stdout, stderr, timed_out })
}

/// What every command on the machine starts with: where the systemd of its user is. A
/// command run by ssh is not always given it (Ubuntu on a Raspberry Pi is not), and without
/// it `systemctl --user` sees no manager even when one runs.
pub const USER_SYSTEMD: &str = "export XDG_RUNTIME_DIR=\"${XDG_RUNTIME_DIR:-/run/user/$(id -u)}\"; \
[ -n \"${DBUS_SESSION_BUS_ADDRESS:-}\" ] || export DBUS_SESSION_BUS_ADDRESS=\"unix:path=$XDG_RUNTIME_DIR/bus\"\n";

/// How often a long step of the machine is asked how it goes.
pub const LOOK_EVERY: std::time::Duration = std::time::Duration::from_secs(5);

/// The script that starts `script` as job `name` under `root` on the machine, apart from
/// the session that starts it: it goes on if the link drops, and leaves its exit code.
pub fn job_start_script(root: &str, name: &str, script: &str) -> String {
    format!(
        r#"root={root}
job="$root/jobs/{name}"
# One of the same name that still runs is never replaced.
if [ -e "$job/pid" ] && [ ! -e "$job/exit" ] && {JOB_ALIVE} "$(cat "$job/pid")"; then echo started=busy; exit 0; fi
rm -rf "$job" && mkdir -p "$job"
cat > "$job/run.sh" <<'CROM_JOB_END'
{USER_SYSTEMD}{script}
CROM_JOB_END
setsid nohup bash -c 'echo $$ > "$1/pid"; bash "$1/run.sh" > "$1/out" 2>&1; echo $? > "$1/exit.new"; mv "$1/exit.new" "$1/exit"' \
  _ "$job" < /dev/null > /dev/null 2>&1 &
echo started=yes
"#
    )
}

/// A shell test that a process lives: a zombie (killed, and nobody collected it, as in a
/// container without init) does not.
pub const JOB_ALIVE: &str =
    "sh -c 's=$(sed -n \"s/.*) \\(.\\).*/\\1/p\" /proc/$0/stat 2>/dev/null); [ -n \"$s\" ] && [ \"$s\" != Z ]'";

/// The script that says how job `name` goes: `exit=<code>` and its output once it ended,
/// `running` and what `far` (a script, `$root` set) says of how far it is, or `lost` (gone
/// without saying: the machine started again).
pub fn job_look_script(root: &str, name: &str, far: &str) -> String {
    format!(
        r#"root={root}
job="$root/jobs/{name}"
if [ -e "$job/exit" ]; then echo "exit=$(cat "$job/exit")"; cat "$job/out" 2>/dev/null
elif [ -e "$job/pid" ] && {JOB_ALIVE} "$(cat "$job/pid")"; then echo running
{far}
elif [ -e "$job/pid" ]; then echo lost
else echo starting
fi
"#
    )
}

/// What a look at a job said.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum JobState {
    /// It goes on; what was said of how far it is.
    Running(String),
    /// It ended: its exit code and what it wrote.
    Ended(i32, String),
    /// Gone without an exit code: the machine started again, or it was killed.
    Lost,
}

/// Reads what [`job_look_script`] said; `None` if it said nothing that reads.
pub fn parse_job(said: &str) -> Option<JobState> {
    let first = said.lines().next()?.trim();
    let rest = said.split_once('\n').map_or("", |(_, r)| r).to_string();
    match first {
        "running" | "starting" => Some(JobState::Running(rest)),
        "lost" => Some(JobState::Lost),
        // An exit that could not be written (a full disk leaves it empty): ended, nobody knows how.
        _ => {
            Some(first.strip_prefix("exit=")?.trim().parse().map_or(JobState::Lost, |code| JobState::Ended(code, rest)))
        }
    }
}

/// Runs a long `script` on the machine (unpacking, building) apart from the ssh session:
/// a link that drops, or a machine too busy to answer for a while, does not end it; it is
/// asked how it goes every [`LOOK_EVERY`] until it ends or `limit` passes. Its output comes
/// back as the standard output. What `far` prints there at each look goes to `on`.
pub fn long_script(
    target: &Target,
    root: &str,
    (name, text): (&str, &str),
    limit: Duration,
    far: &str,
    on: &mut dyn FnMut(&str),
) -> Result<Output, String> {
    let deadline = std::time::Instant::now() + limit;
    start_job(target, root, name, text)?;
    poll_job(target, root, name, deadline, far, on)
}

/// [`long_script`] whose output is followed as it comes, over one connection, for a step
/// that says how far it is line by line (a switch, D-169); if that connection is lost, the
/// step goes on there and is asked how it goes as [`long_script`] does.
pub fn long_script_live(
    target: &Target,
    root: &str,
    (name, text): (&str, &str),
    limit: Duration,
    on: &mut dyn FnMut(Heard<'_>),
) -> Result<Output, String> {
    let deadline = std::time::Instant::now() + limit;
    start_job(target, root, name, text)?;
    let follow = follow_script(root, name);
    if let Ok(out) = script_followed(target, &follow, limit, on) {
        if let Some(ended) = ended_job(&out.stdout) {
            return Ok(ended);
        }
    }
    let far = "tail -n 1 \"$job/out\" 2>/dev/null";
    poll_job(target, root, name, deadline, far, &mut |said| on(Heard { lines: said, any: true }))
}

/// The script that follows job `name` as it writes, until it ends (its exit written, or it
/// no longer lives: a zombie nobody collects, as in a container without init, does not). The
/// shell itself shows what is new every 0.2 s with commands that end at once: nothing of it
/// outlives it when it is killed (a link cut), where a `tail -F` would hold the session open
/// and wait for ever. Then the exit code and, read whole, the output (see [`ended_job`]).
/// What it shows is for the eyes only: it may stop short.
pub fn follow_script(root: &str, name: &str) -> String {
    format!(
        "root={root}\njob=\"$root/jobs/{name}\"\n\
         for _ in $(seq 50); do [ -s \"$job/pid\" ] && break; sleep 0.2; done\n\
         pid=\"$(cat \"$job/pid\" 2>/dev/null)\"\n\
         shown=0\n\
         while :; do\n\
         size=$(stat -c %s \"$job/out\" 2>/dev/null || echo 0)\n\
         if [ \"$size\" -gt \"$shown\" ]; then tail -c +$((shown + 1)) \"$job/out\" | head -c $((size - shown)); shown=$size; fi\n\
         [ -e \"$job/exit\" ] && break\n\
         [ -n \"$pid\" ] && {JOB_ALIVE} \"$pid\" || break\n\
         sleep 0.2\n\
         done\n\
         [ -e \"$job/exit\" ] && {{ echo; echo \"{EXIT}$(cat \"$job/exit\")\"; cat \"$job/out\"; }}\n"
    )
}

// What follows a job says once it ended, with its exit code, before its whole output.
const EXIT: &str = "crom-job-exit=";

/// The exit code and whole output [`follow_script`] said once the job ended: what comes after
/// the last line with its exit code (what tail showed before it is not the result). `None`
/// if the job had not ended.
pub fn ended_job(said: &str) -> Option<Output> {
    let at = said.rfind(&format!("\n{EXIT}"))? + 1;
    let (line, out) = said[at..].split_once('\n').unwrap_or((&said[at..], ""));
    let code = line.strip_prefix(EXIT)?.trim().parse().ok()?;
    Some(Output { code: Some(code), stdout: out.to_string(), stderr: String::new(), timed_out: false })
}

// Starts job `name` on the machine; refused while one of that name runs.
fn start_job(target: &Target, root: &str, name: &str, text: &str) -> Result<(), String> {
    let started = script_once(target, &job_start_script(root, name, text))?;
    if started.stdout.contains("started=busy") {
        return Err(format!("a {name} step of an earlier command still runs there: try again when it ends"));
    }
    if !started.ok() || !started.stdout.contains("started=yes") {
        return Err(format!("cannot start {name} on the machine: {}", started.stderr.trim()));
    }
    Ok(())
}

// Asks job `name` how it goes every LOOK_EVERY until it ends or `deadline` passes.
fn poll_job(
    target: &Target,
    root: &str,
    name: &str,
    deadline: std::time::Instant,
    far: &str,
    on: &mut dyn FnMut(&str),
) -> Result<Output, String> {
    let started = std::time::Instant::now();
    let mut unanswered = 0u32;
    loop {
        std::thread::sleep(LOOK_EVERY);
        let said = script(target, &job_look_script(root, name, far), Duration::from_secs(30));
        match said.ok().filter(Output::ok).and_then(|o| parse_job(&o.stdout)) {
            Some(JobState::Ended(code, out)) => {
                return Ok(Output { code: Some(code), stdout: out, stderr: String::new(), timed_out: false })
            }
            Some(JobState::Lost) => {
                return Err(format!(
                    "{name} ended on the machine without saying how: did it start again, or is its disk full?"
                ))
            }
            Some(JobState::Running(far)) => {
                unanswered = 0;
                on(&far);
            }
            None => unanswered += 1,
        }
        if std::time::Instant::now() >= deadline {
            let why = if unanswered > 0 { ", and the machine does not answer" } else { "" };
            return Err(format!("{name}: not done after {} s{why}", deadline.duration_since(started).as_secs()));
        }
    }
}

// A script that must not be lost: tried again if the link fails before it ran.
fn script_once(target: &Target, text: &str) -> Result<Output, String> {
    let mut last = String::new();
    for _ in 0..3 {
        match script(target, text, Duration::from_secs(60)) {
            Ok(out) if out.code != Some(255) => return Ok(out),
            Ok(out) => last = out.stderr,
            Err(e) => last = e,
        }
        std::thread::sleep(LOOK_EVERY);
    }
    Err(format!("the machine does not answer: {}", last.trim()))
}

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
    script_followed(target, script, limit, &mut |_| {})
}

/// [`script`], telling `on` what it says while it runs.
pub fn script_followed(
    target: &Target,
    script: &str,
    limit: Duration,
    on: &mut dyn FnMut(Heard<'_>),
) -> Result<Output, String> {
    let mut command = Command::new("ssh");
    command.args(target.ssh_options()).arg(&target.destination).arg("bash -s");
    run_followed(command, &format!("{USER_SYSTEMD}{script}"), limit, on)
}
