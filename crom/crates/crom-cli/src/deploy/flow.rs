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

//! `crom deploy`, step by step: each says what it does and how long it took, and the
//! first that fails stops the deploy with what to do.

use super::doctor::{self, shell_root, Level};
use super::environment;
use super::far::{Far, Tell, Unit};
use super::release::{self, Before};
use super::remote::{self, Heard, Target};
use super::said::{Progress, Status};
use super::start::{self, Came};
use super::system::{Machine, System};
use std::collections::HashMap;
use std::path::Path;
use std::time::{Duration, Instant};

const STEPS: usize = 7;
// Built here: one step more.
const STEPS_HERE: usize = 8;

/// Good releases kept on a machine, to go back to.
pub const KEEP: usize = 5;

struct Steps<'a, 'b> {
    out: &'a mut Progress<'b>,
    n: usize,
    total: usize,
    started: Instant,
}

impl Steps<'_, '_> {
    fn begin(&mut self, what: &str) {
        self.n += 1;
        self.started = Instant::now();
        self.out.step(self.n, self.total, what);
    }

    fn end(&mut self, how: &str) {
        self.out.stepped(self.n, how, self.started.elapsed().as_secs_f64());
    }

    fn line(&mut self, text: &str) {
        self.out.line(text);
    }

    fn far(&mut self, far: Far<'_>) {
        self.out.far(self.n, far);
    }
}

// Runs a script on the machine; a failure says its last lines.
fn on_machine(target: &Target, script: &str, limit: Duration, what: &str) -> Result<String, String> {
    on_machine_followed(target, script, limit, what, &mut |_| {})
}

fn on_machine_followed(
    target: &Target,
    script: &str,
    limit: Duration,
    what: &str,
    on: &mut dyn FnMut(Heard<'_>),
) -> Result<String, String> {
    let out = remote::script_followed(target, script, limit, on)?;
    if out.timed_out {
        return Err(format!("{what}: no answer after {} s", limit.as_secs()));
    }
    if !out.ok() {
        let mut tail: Vec<&str> = out.stdout.lines().chain(out.stderr.lines()).rev().take(20).collect();
        tail.reverse();
        return Err(format!("{what} failed on the machine:\n  {}", tail.join("\n  ")));
    }
    Ok(out.stdout)
}

// Waits for the release that was started, telling how many of its processes run.
fn wait_up(target: &Target, system: &System, machine: &Machine, tell: Tell<'_>) -> Result<Came, String> {
    // cromd too.
    let units = machine.processes.len() as u64 + 1;
    let (mut done, mut what) = (0, String::new());
    let waited = on_machine_followed(
        target,
        &start::wait_script(system, machine),
        Duration::from_secs(u64::from(system.start_timeout) + 60),
        "waiting for the system",
        &mut |heard| {
            let last = heard.lines.lines().rev().find_map(|l| start::parse_up(l, system.leader.as_deref(), units));
            if let Some(last) = last {
                (done, what) = last;
            }
            tell(Far { done, total: Some(units), unit: Unit::Processes, what: &what, heard: heard.any });
        },
    )?;
    Ok(start::parse_wait(&waited))
}

// A long step, apart from the ssh session (see `remote::long_script`); its output, or why not.
fn long_on_machine(
    target: &Target,
    machine: &Machine,
    (name, script): (&str, &str),
    limit: Duration,
    far: &str,
    on: &mut dyn FnMut(&str),
) -> Result<String, String> {
    let out = remote::long_script(target, &shell_root(machine), (name, script), limit, far, on)?;
    if !out.ok() {
        let mut tail: Vec<&str> = out.stdout.lines().rev().take(20).collect();
        tail.reverse();
        return Err(format!("{name} failed on the machine:\n  {}", tail.join("\n  ")));
    }
    Ok(out.stdout)
}

// `1 package`, `2 packages`.
fn packages(n: usize) -> String {
    format!("{n} package{}", if n == 1 { "" } else { "s" })
}

// The file of a line of rsync (`sent <bytes> <file>`); none for a directory.
fn sent_file(line: &str) -> Option<&str> {
    let (_, file) = line.strip_prefix("sent ")?.split_once(' ')?;
    (!file.ends_with('/')).then_some(file)
}

/// Lets the machine take another deploy, whatever happened to this one.
struct Unlock<'a> {
    target: &'a Target,
    machine: &'a Machine,
}

impl Drop for Unlock<'_> {
    fn drop(&mut self) {
        let script = format!("rm -rf {}/deploying\n", shell_root(self.machine));
        let _ = remote::script(self.target, &script, Duration::from_secs(30));
    }
}

/// Deploys `system` from `workspace` to `machine`.
pub fn deploy(system: &System, machine: &Machine, workspace: &Path, out: &mut Progress<'_>) -> Result<u32, String> {
    let target = Target::parse(&machine.ssh)?;
    let total = if system.build_on == "here" { STEPS_HERE } else { STEPS };
    let started = format!("deploying {} to {} ({})", system.name, machine.name, machine.ssh);
    out.start(&started, &system.name, &machine.name, Some(total));
    let mut steps = Steps { out, n: 0, total, started: Instant::now() };

    steps.begin("checking the machine");
    let checks = doctor::doctor(system, machine)?;
    let fails = checks.iter().filter(|c| c.level == Level::Fail).count();
    let warns: Vec<&doctor::Check> = checks.iter().filter(|c| c.level == Level::Warn).collect();
    if fails > 0 {
        steps.end("not ready");
        let (report, _) = doctor::report(machine, &checks);
        steps.line(&report);
        return Err(format!("{} is not ready: fix what `crom doctor` says first", machine.name));
    }
    steps.end(if warns.is_empty() { "ready" } else { "ready, with warnings" });
    for w in warns {
        steps.line(&format!("        warn {}", w.text));
    }

    let here = system.build_on == "here";
    let gathering = format!("gathering environment '{}' for {}", system.environment, machine.platform);
    let (lock, environment) = if here {
        steps.begin(&format!("building the packages here for {}", machine.platform));
        let stage = workspace.join("build/crom_deploy/packages");
        let (packages, changed) =
            super::packages::build_here(&system.build, workspace, &machine.platform, &stage, &mut |far| {
                steps.far(far)
            })?;
        if packages.is_empty() {
            steps.end("nothing to build in src/");
        } else {
            steps.end(&format!("{} conda packages, {changed} built again", packages.len()));
        }
        steps.begin(&gathering);
        (release::solve_with(system, machine, workspace, &stage, &packages, changed > 0)?, "default")
    } else {
        let lock = std::fs::read_to_string(workspace.join("pixi.lock")).map_err(|_| {
            format!(
                "no pixi.lock in {}: the robot gets the environment of the lock file (run `pixi lock`)",
                workspace.display()
            )
        })?;
        steps.begin(&gathering);
        (lock, system.environment.as_str())
    };
    let env = environment::of_lock(&lock, environment, &machine.platform)?;
    let id = release::environment_id(env.lock.as_bytes(), &system.environment, &machine.platform);
    let channel = workspace.join("build/crom_deploy/channel");
    let fetched = environment::gather(&env.archives, &channel, &mut |far| steps.far(far))?;
    steps.end(&format!("{}, {fetched} fetched", packages(env.archives.len())));

    let me = release::deployer();
    let prepare =
        || on_machine(&target, &release::prepare_script(machine, &id, &me), Duration::from_secs(60), "preparing");
    let mut said = prepare()?;
    // A deploy of this computer that died (killed) left its lock: taken, and said.
    if let Some(owner) = release::busy_owner(&said) {
        let host = me.split_whitespace().next().unwrap_or_default().to_string();
        if release::stale_lock(&owner, &host, crom_shm::pid_runs) {
            steps.line(&format!("the lock of a deploy from here that is gone ({owner}) is taken"));
            on_machine(
                &target,
                &format!("rm -rf {}/deploying\n", shell_root(machine)),
                Duration::from_secs(30),
                "taking the lock",
            )?;
            said = prepare()?;
        }
    }
    let before: Before = release::parse_before(&said)?;
    let _unlock = Unlock { target: &target, machine };
    let n = before.release;

    steps.begin("sending the environment");
    if before.has_environment {
        steps.end("already there");
    } else {
        let need = environment::room(env.new_bytes(&before.known), env.bytes());
        let mut free = before.free;
        if free.is_some_and(|f| f < need) {
            let said = on_machine(
                &target,
                &release::make_room_script(machine, &id, need),
                Duration::from_secs(300),
                "making room",
            )?;
            let get = |k: &str| said.lines().find_map(|l| l.strip_prefix(&format!("{k}="))).map(str::trim);
            if let Some(r) = get("dropped") {
                steps.line(&format!(
                    "the environment of release {r} went to make room: going back by hand reaches only the current \
                     release"
                ));
            }
            free = get("free").and_then(|f| f.parse().ok());
        }
        release::room_for(need, free, &machine.name)?;
        let root = release::rsync_root(machine);
        let version = environment::pixi_version()?;
        if before.pixi.as_deref() != Some(version.as_str()) {
            let tool = environment::pixi_for(&machine.platform, &version, &workspace.join("build/crom_deploy/tools"))?;
            let to = format!("{root}/tools/pixi");
            release::rsync(&target, &[tool.to_string_lossy().to_string()], &to, &[], Duration::from_secs(600))?;
        }
        // The files the machine lacks, to its channel; then the lock and its lists.
        let staged = workspace.join("build/crom_deploy/envs").join(&id);
        let (lock_sha, sums_sha) = environment::stage(&env, &machine.platform, &staged)?;
        let cache = workspace.join("build/crom_deploy/channel");
        let files = format!("--files-from={}", staged.join("files").display());
        // `%b` makes it say each file once it is sent, not when it begins.
        let said = ["--outbuf=L", "--out-format=sent %b %n"].map(str::to_string);
        let options: Vec<String> = ["-z".to_string(), "--partial".to_string(), files].into_iter().chain(said).collect();
        let sizes: HashMap<String, u64> = env.archives.iter().map(|a| (a.path(), a.size.unwrap_or(0))).collect();
        let total = Some(env.new_bytes(&before.known));
        let (mut done, mut what) = (0, String::new());
        let out = release::rsync_followed(
            &target,
            &[format!("{}/", cache.display())],
            &format!("{root}/channel/"),
            &options,
            Duration::from_secs(7200),
            &mut |heard| {
                for file in heard.lines.lines().filter_map(sent_file) {
                    done += sizes.get(file).copied().unwrap_or(0);
                    what = file.rsplit('/').next().unwrap_or(file).to_string();
                }
                steps.far(Far { done, total, unit: Unit::Bytes, what: &what, heard: heard.any });
            },
        )?;
        let sent = out.stdout.lines().filter_map(sent_file).count();
        let mut files = Vec::new();
        for name in ["pixi.lock", "pixi.toml", "SHA256SUMS"] {
            files.push(staged.join(name).to_string_lossy().to_string());
        }
        release::rsync(&target, &files, &format!("{root}/packs/{id}/"), &[], Duration::from_secs(300))?;
        let count = env.archives.len() as u64;
        let answer = remote::long_script(
            &target,
            &shell_root(machine),
            ("install", &environment::install_script(machine, &id, &lock_sha, &sums_sha, !here)),
            Duration::from_secs(3600),
            &environment::installed_script(&id),
            &mut |said| {
                let done = said.trim().parse().unwrap_or(0);
                let what = if done == 0 { "checking what came" } else { "installing" };
                steps.far(Far { done, total: Some(count), unit: Unit::Packages, what, heard: false });
            },
        )?;
        if let Some(tool) = answer.stdout.lines().find_map(|l| l.strip_prefix("missing=")) {
            return Err(format!(
                "environment '{}' has no {tool}: the robot builds the workspace with colcon and cmake; add \
                 colcon-common-extensions, cmake and the compilers to it",
                system.environment
            ));
        }
        if !answer.ok() {
            let mut tail: Vec<&str> = answer.stdout.lines().chain(answer.stderr.lines()).rev().take(20).collect();
            tail.reverse();
            return Err(format!("installing the environment failed:\n  {}", tail.join("\n  ")));
        }
        steps.end(&format!("{sent} of {} sent, installed", packages(env.archives.len())));
    }

    steps.begin("sending the sources");
    let root = release::rsync_root(machine);
    let from = format!("{}/", workspace.display());
    release::rsync(
        &target,
        &[from],
        &format!("{root}/work/src/"),
        &release::source_options(),
        Duration::from_secs(3600),
    )?;
    steps.end("sent");

    let (what, script) = if here {
        (format!("putting release {n} together"), release::prebuilt_script(machine, n, &id))
    } else {
        (format!("building release {n} on the machine"), release::build_script(system, machine, n, &id))
    };
    steps.begin(&what);
    let built = long_on_machine(
        &target,
        machine,
        ("build", &script),
        Duration::from_secs(4 * 3600),
        &release::built_script(n),
        &mut |said| {
            let mut lines = said.lines();
            if let Some(done) = lines.next().and_then(|l| l.trim().parse().ok()) {
                let what = lines.next().unwrap_or("").trim();
                steps.far(Far { done, total: None, unit: Unit::Packages, what, heard: false });
            }
        },
    )?;
    if !built.lines().any(|l| l == "built=yes") {
        steps.end("FAILED");
        let failed = format!("r={}/releases; mv \"$r/{n}\" \"$r/{n}-failed-$(date +%s)\"\n", shell_root(machine));
        let _ = remote::script(&target, &failed, Duration::from_secs(30));
        let log: Vec<&str> = built.lines().filter(|l| *l != "built=no").collect();
        return Err(format!("the build failed on {}; its last lines:\n  {}", machine.name, log.join("\n  ")));
    }
    steps.end(if here { "together" } else { "built" });

    steps.begin("writing the release");
    let mut notes_before: Vec<String> = Vec::new();
    let local = workspace.join("build/crom_deploy").join(&machine.name).join(n.to_string());
    let _ = std::fs::remove_dir_all(&local);
    super::write_release_files(system, &machine.name, &local)?;
    std::fs::write(local.join("release.txt"), release::release_note(system, machine, n, &id, workspace))
        .map_err(|e| format!("cannot write the release note: {e}"))?;
    if system.security {
        crate::security::stage_machine(&machine.name, &local.join("security"))?;
        if !system.access.is_empty() {
            crate::security::stage_access(system, &local.join("security"))?;
        }
    }
    // What it is made of, and the signed manifest of what it is (D-114).
    let sbom = crate::sbom::of(Some((system, &machine.name, &workspace.join(super::system::FILE))))?;
    std::fs::write(local.join("sbom.spdx.json"), sbom.line()).map_err(|e| format!("cannot write the SBOM: {e}"))?;
    super::sign_release(&local)?;
    let from = format!("{}/", local.display());
    release::rsync(&target, &[from], &format!("{root}/releases/{n}/"), &[], Duration::from_secs(300))?;
    // The authority the machine trusts: given the first time, kept out of the releases.
    let trusted = trust(&target, machine)?;
    if let Some(problem) = trusted {
        if system.closed {
            return Err(problem);
        }
        notes_before.push(problem);
    }
    let check = format!(
        "{}\n",
        crate::security::verify_script(
            &format!("{}/trust/ca.pem", shell_root(machine)),
            &format!("{}/releases/{n}", shell_root(machine))
        )
        .trim_end()
    );
    let checked = remote::script(&target, &check, Duration::from_secs(120))
        .map_err(|e| format!("cannot check the release on {}: {e}", machine.name))?;
    if !checked.ok() {
        let why = format!(
            "release {n} on {} is not what was signed: {}",
            machine.name,
            checked.stderr.trim().replace('\n', "; ")
        );
        if system.closed {
            return Err(why);
        }
        notes_before.push(why);
    }
    // The configurations are made there, from the rmw_zenoh it has.
    let mut notes = Vec::new();
    if system.security {
        let said =
            on_machine(&target, &release::security_script(machine, n), Duration::from_secs(60), "setting up security")?;
        notes.extend(said.lines().filter_map(|l| l.trim().strip_prefix("! ")).map(str::to_string));
    }
    steps.end(&format!("release {n} is ready, signed"));
    for note in notes_before.into_iter().chain(notes) {
        steps.line(&format!("        warn {note}"));
    }

    steps.begin(&format!("starting release {n}"));
    on_machine(&target, &start::switch_script(system, machine, n), Duration::from_secs(120), "starting")?;
    let came = wait_up(&target, system, machine, &mut |far| steps.far(far))?;
    if came == Came::Up {
        let how = match &system.leader {
            Some(l) => format!("up: {l} is Active and every process ran for {} s", start::STEADY_SECONDS),
            None => format!("up: every process ran for {} s", start::STEADY_SECONDS),
        };
        steps.end(&how);
        on_machine(&target, &start::good_script(machine, n, KEEP), Duration::from_secs(300), "keeping the release")?;
        // Where its router is, written down: this computer sees it from now on (D-95).
        let router = crom_core::routers::KnownRouter {
            domain: system.domain,
            endpoint: remote::router_endpoint(&remote::host_of(&target), system.security),
            machine: machine.name.clone(),
        };
        if let Err(e) = crom_core::routers::remember(&router) {
            steps.line(&format!(
                "its router could not be written down ({e}): CROM_ZENOH_ROUTER={} to see it",
                router.endpoint
            ));
        }
        return Ok(n);
    }
    steps.end("FAILED");
    let (why, unit) = match &came {
        Came::Failed(unit) => (format!("{unit} failed or was started again"), unit.clone()),
        Came::Stopped(unit) => (format!("{unit} was not running after {} s", system.start_timeout), unit.clone()),
        Came::Late(state) => (
            format!(
                "{} was not Active after {} s (it is {state})",
                system.leader.as_deref().unwrap_or("the leader"),
                system.start_timeout
            ),
            super::units::service_name(system, "cromd"),
        ),
        Came::Incomplete(seal) => (
            format!("not everything sealed for {} ran after {} s ({seal})", machine.name, system.start_timeout),
            super::units::service_name(system, "cromd"),
        ),
        // Up returned above; said as it is, if it ever came here.
        Came::Up => ("it came up after all".to_string(), super::units::service_name(system, "cromd")),
    };
    let logs = remote::script(&target, &start::bad_script(system, machine, n, &unit), Duration::from_secs(60))
        .map(|o| o.stdout)
        .unwrap_or_default();
    let back = match before.current.filter(|_| before.current_good) {
        Some(previous) => {
            let switched = on_machine(
                &target,
                &start::switch_script(system, machine, previous),
                Duration::from_secs(120),
                "going back",
            );
            match switched {
                Ok(_) => format!("went back to release {previous}, which runs again"),
                Err(e) => format!("could not go back to release {previous}: {e}"),
            }
        }
        None => {
            let _ = remote::script(&target, &start::stop_script(system), Duration::from_secs(60));
            "there is no good release to go back to: the system is stopped".to_string()
        }
    };
    let mut text = format!("release {n} did not come up: {why}; {back}");
    if !logs.trim().is_empty() {
        text.push_str(&format!("\nthe last lines of {unit}:\n  {}", logs.trim_end().replace('\n', "\n  ")));
    }
    text.push_str(&format!("\n(everything it said is in {}/releases/{n}/start.log there)", machine.root));
    Err(text)
}

/// `deploy status`: what runs on the machine, read once (said as text or JSON).
pub fn status(system: &System, machine: &Machine) -> Result<Status, String> {
    let target = Target::parse(&machine.ssh)?;
    let out = on_machine(&target, &start::status_script(system, machine), Duration::from_secs(60), "status")?;
    Status::read(&out)
}

/// `deploy stop|start|enable|disable`: the system now (stop, start) or at boot (enable,
/// disable). `start` waits for it to come up, as a deploy does.
pub fn control(system: &System, machine: &Machine, verb: &str) -> Result<String, String> {
    let target = Target::parse(&machine.ssh)?;
    let said = on_machine(&target, &start::control_script(system, machine, verb), Duration::from_secs(120), verb)?;
    let get = |k: &str| said.lines().find_map(|l| l.strip_prefix(&format!("{k}="))).map(str::trim).unwrap_or("");
    if get("deployed") == "no" {
        return Err(format!("nothing is deployed on {}", machine.name));
    }
    if get("failed") == "yes" {
        return Err(format!("{verb} failed on {}:\n  {}", machine.name, said.trim_end().replace('\n', "\n  ")));
    }
    if verb == "start" {
        match wait_up(&target, system, machine, &mut |_| {})? {
            Came::Up => {}
            Came::Failed(unit) | Came::Stopped(unit) => {
                return Err(format!("{} started, but {unit} does not run: crom deploy logs", system.name))
            }
            Came::Late(state) => {
                return Err(format!("{} started, but its leader is {state}: crom deploy logs", system.name))
            }
            Came::Incomplete(seal) => return Err(format!("{} started, but {seal}: crom deploy logs", system.name)),
        }
    }
    let at_boot = match get("boot") {
        "enabled" => "starts at boot",
        "disabled" => "does not start at boot",
        other => other,
    };
    Ok(format!("{} on {}: {}, {at_boot}\n", system.name, machine.name, get("active")))
}

/// `deploy remove`: the system stops, its units go and so does everything deploy put in
/// its root there. Refused when the root holds what is not of the system.
pub fn remove(system: &System, machine: &Machine) -> Result<String, String> {
    let target = Target::parse(&machine.ssh)?;
    let said = on_machine(&target, &start::remove_script(system, machine), Duration::from_secs(600), "removing")?;
    let get = |k: &str| said.lines().find_map(|l| l.strip_prefix(&format!("{k}="))).map(str::trim);
    if let Some(why) = get("refused") {
        return Err(format!("nothing removed from {}: {why}", machine.name));
    }
    match get("removed") {
        Some("nothing") => Ok(format!("nothing of {} is on {} ({})\n", system.name, machine.name, machine.root)),
        Some(space) => Ok(format!(
            "{} removed from {}: stopped, no longer started at boot, its units and {} ({space}) gone\n",
            system.name, machine.name, machine.root
        )),
        None => Err(format!("{} did not say what it removed:\n  {}", machine.name, said.trim_end())),
    }
}

/// `deploy rollback`: the last good release before the current one runs again.
pub fn rollback(system: &System, machine: &Machine, out: &mut Progress<'_>) -> Result<u32, String> {
    let target = Target::parse(&machine.ssh)?;
    let said = on_machine(&target, &start::previous_script(machine), Duration::from_secs(60), "looking for releases")?;
    let get = |k: &str| said.lines().find_map(|l| l.strip_prefix(&format!("{k}="))).map(str::trim).unwrap_or("");
    let current = get("current");
    if current.is_empty() {
        return Err(format!("nothing is deployed on {}", machine.name));
    }
    let previous: u32 = get("previous").parse().map_err(|_| {
        format!("release {current} is the oldest good one on {}: there is nothing to go back to", machine.name)
    })?;
    let going = format!("going back from release {current} to release {previous} on {}", machine.name);
    out.start(&going, &system.name, &machine.name, None);
    on_machine(&target, &start::switch_script(system, machine, previous), Duration::from_secs(120), "going back")?;
    match wait_up(&target, system, machine, &mut |_| {})? {
        Came::Up => Ok(previous),
        Came::Failed(unit) | Came::Stopped(unit) => {
            Err(format!("release {previous} runs, but {unit} does not: crom deploy logs"))
        }
        Came::Late(state) => Err(format!("release {previous} runs, but its leader is {state}: crom deploy logs")),
        Came::Incomplete(seal) => Err(format!("release {previous} runs, but {seal}: crom deploy logs")),
    }
}

/// `deploy logs`: what the processes said, from the journal of the machine.
pub fn logs(system: &System, machine: &Machine, process: Option<&str>, follow: bool, lines: u32) -> Result<(), String> {
    if let Some(p) = process {
        if p != "cromd" && !machine.processes.iter().any(|q| q.name == p) {
            let known: Vec<&str> = machine.processes.iter().map(|q| q.name.as_str()).collect();
            return Err(format!("no process '{p}' on {} (there are: cromd, {})", machine.name, known.join(", ")));
        }
    }
    let target = Target::parse(&machine.ssh)?;
    // Followed until Ctrl-C: the terminal is the one of ssh.
    let status = std::process::Command::new("ssh")
        .args(target.ssh_options())
        .arg(&target.destination)
        .arg(format!("{}{}", remote::USER_SYSTEMD, start::logs_command(system, process, follow, lines)))
        .status()
        .map_err(|e| format!("cannot run ssh: {e}"))?;
    if status.success() || follow {
        Ok(())
    } else {
        Err(format!("the journal of {} could not be read", machine.name))
    }
}

// Gives `machine` the certificate of the authority of the user, the first time, where the
// releases do not reach (`<root>/trust/ca.pem`). A problem to say if it trusts another one.
fn trust(target: &Target, machine: &Machine) -> Result<Option<String>, String> {
    let files = crate::security::Files::of_user()?;
    let ours = std::fs::read_to_string(files.authority())
        .map_err(|e| format!("cannot read the certificate of the authority: {e}"))?;
    let anchor = format!("{}/trust/ca.pem", shell_root(machine));
    let script = format!(
        "mkdir -p \"$(dirname {anchor})\"\nif [ -f {anchor} ]; then cat {anchor}; else cat > {anchor} <<'CROM_AUTHORITY'\n{ours}CROM_AUTHORITY\nchmod 600 {anchor}; cat {anchor}; fi\n"
    );
    let answer = remote::script(target, &script, Duration::from_secs(60))
        .map_err(|e| format!("cannot give {} the authority: {e}", machine.name))?;
    if answer.stdout.trim() == ours.trim() {
        return Ok(None);
    }
    Ok(Some(format!(
        "{} trusts another authority ({}/trust/ca.pem): its releases are checked against that one; remove the \
         file there to trust this one",
        machine.name, machine.root
    )))
}
