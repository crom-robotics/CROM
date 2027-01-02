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
use super::switch::{self, Back, Ended, Outcome, Stop, STEADY_SECONDS};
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
    // Where apport keeps the cores, it is let keep these programs' (D-192).
    if on_machine(&target, super::cores::ALLOW_APPORT, Duration::from_secs(60), "letting apport keep cores")?
        .contains("allowed=yes")
    {
        steps.line("        apport now keeps the cores of these programs too (~/.config/apport/settings)");
    }
    // A switch a cut left open there is finished before anything else (D-169).
    if let Some(note) = settle(&target, system, machine)?.filter(|n| n != NOTHING) {
        steps.line(&note);
    }

    let here = system.build_on == "here";
    let gathering = format!("gathering environment '{}' for {}", system.environment, machine.platform);
    let (lock, environment) = if here {
        steps.begin(&format!("building the packages here for {}", machine.platform));
        let stage = workspace.join("build/crom_deploy/packages");
        let (packages, changed) = super::packages::build_here(
            &system.ros,
            &system.build,
            workspace,
            &machine.platform,
            &stage,
            &mut |far| steps.far(far),
        )?;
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
    // What it is made of (D-114).
    let sbom = crate::sbom::of(Some((system, &machine.name, &workspace.join(super::system::FILE))))?;
    std::fs::write(local.join("sbom.spdx.json"), sbom.line()).map_err(|e| format!("cannot write the SBOM: {e}"))?;
    let from = format!("{}/", local.display());
    release::rsync(&target, &[from], &format!("{root}/releases/{n}/"), &[], Duration::from_secs(300))?;
    // The authority the machine trusts: made here the first time, given to the machine the
    // first time, kept out of the releases.
    crate::security::ready(&crate::security::Files::of_user()?)?;
    let trusted = trust(&target, machine)?;
    if let Some(problem) = trusted {
        if system.closed {
            return Err(problem);
        }
        notes_before.push(problem);
    }
    // The configurations are made there, from the rmw_zenoh it has.
    let mut notes = Vec::new();
    if system.security {
        let said =
            on_machine(&target, &release::security_script(machine, n), Duration::from_secs(60), "setting up security")?;
        notes.extend(said.lines().filter_map(|l| l.trim().strip_prefix("! ")).map(str::to_string));
    }
    // What is signed is what runs (D-169): the machine lists the release as it is, what was
    // written here must be in it as it was written, and the list is signed here.
    let list = format!("\"$root/{}\" list \"$root/releases/{n}\"\n", crate::security::VERIFIER);
    let listed =
        on_machine(&target, &switch::with_tools(machine, &list), Duration::from_secs(1800), "listing the release")?;
    let manifest = crom::release::Manifest::parse(&listed)
        .map_err(|e| format!("the manifest of release {n} made on {} is not one: {e}", machine.name))?;
    let differs = manifest.differs(&written(&local)?);
    if !differs.is_empty() {
        return Err(format!(
            "release {n} did not arrive on {} as it was written: {}",
            machine.name,
            differs.join("; ")
        ));
    }
    let signed = local.with_extension("signed");
    let _ = std::fs::remove_dir_all(&signed);
    super::sign_manifest(&listed, &signed)?;
    release::rsync(
        &target,
        &[format!("{}/", signed.display())],
        &format!("{root}/releases/{n}/"),
        &[],
        Duration::from_secs(120),
    )?;
    let check =
        format!("\"$root/{}\" check \"$root/trust/ca.pem\" \"$root/releases/{n}\"\n", crate::security::VERIFIER);
    let checked = remote::script(&target, &format!("root={}\n{check}", shell_root(machine)), Duration::from_secs(1800))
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
    steps.end(&format!("release {n} is ready, signed ({} entries)", manifest.entries.len()));
    for note in notes_before.into_iter().chain(notes) {
        steps.line(&format!("        warn {note}"));
    }

    steps.begin(&format!("starting release {n}"));
    let ended = switch_on(&target, system, machine, &switch::to(n, KEEP), Some(n), &mut |far| steps.far(far))?;
    if ended.outcome == Outcome::Committed {
        steps.end(&format!("up: {}", up_text(system)));
        for w in &ended.warn {
            steps.line(&format!("        warn {w}"));
        }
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
    Err(failure(system, machine, &ended))
}

// The SHA-256 of every file under `dir` (the files of a release written here), by its path.
fn written(dir: &Path) -> Result<Vec<(String, String)>, String> {
    let mut out = Vec::new();
    let mut pending = vec![dir.to_path_buf()];
    while let Some(at) = pending.pop() {
        let entries = std::fs::read_dir(&at).map_err(|e| format!("cannot read {}: {e}", at.display()))?;
        for entry in entries {
            let path = entry.map_err(|e| e.to_string())?.path();
            if path.is_dir() {
                pending.push(path);
            } else {
                let rel = path.strip_prefix(dir).unwrap_or(&path).to_string_lossy().to_string();
                let sha =
                    crom::release::hash_file(&path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
                out.push((rel, sha));
            }
        }
    }
    out.sort();
    Ok(out)
}

// What a good release is, as the switch judged it.
fn up_text(system: &System) -> String {
    match &system.leader {
        Some(l) => format!("{l} is Active and every process ran for {STEADY_SECONDS} s"),
        None => format!("every process ran for {STEADY_SECONDS} s"),
    }
}

// Why a release did not come up, and the unit to look at.
fn came_why(system: &System, came: &Came) -> String {
    match came {
        Came::Up => "it came up".to_string(),
        Came::Failed(unit) => format!("{unit} failed or was started again"),
        Came::Stopped(unit) => format!("{unit} was not running after {} s", system.start_timeout),
        Came::Late(state) => format!(
            "{} was not Active after {} s (it is {state})",
            system.leader.as_deref().unwrap_or("the leader"),
            system.start_timeout
        ),
        Came::Incomplete(seal) => format!("not everything sealed ran after {} s ({seal})", system.start_timeout),
        Came::Unknown => "its units could not be read: systemd did not answer".to_string(),
    }
}

// What a switch that did not commit says: why, where it went back to and how that went, and
// the last lines of what failed.
fn failure(system: &System, machine: &Machine, ended: &Ended) -> String {
    let to = ended.to.map_or("the new release".to_string(), |n| format!("release {n}"));
    let intervention = "the machine needs someone to look at it (crom deploy status, crom deploy logs)";
    let mut text = match (&ended.trial, &ended.why) {
        (Some(came), _) if *came != Came::Up => format!("{to} did not come up: {}", came_why(system, came)),
        (_, Some(why)) => why.clone(),
        _ => format!("{to} did not come up"),
    };
    let from = ended.from.map_or("the release before".to_string(), |n| format!("release {n}"));
    let back = || match (&ended.back, &ended.back_why) {
        (_, Some(why)) => why.clone(),
        (Some(came), _) => came_why(system, came),
        _ => "it said nothing".to_string(),
    };
    text.push_str(&match ended.outcome {
        Outcome::Committed | Outcome::Nothing => String::new(),
        Outcome::Reverted(Back::Restored) => format!("; went back to {from}, which runs again: {}", up_text(system)),
        Outcome::Reverted(Back::Failed) => format!("; going back to {from} failed too ({}): {intervention}", back()),
        Outcome::Reverted(Back::Unknown) => {
            format!("; whether {from} runs again is not known ({}): {intervention}", back())
        }
        Outcome::Stopped(Stop::Stopped) => {
            "; there is no good release to go back to: the system is stopped (its units read back stopped)".to_string()
        }
        Outcome::Stopped(Stop::Failed) => {
            format!("; there is no good release to go back to, and stopping the system failed: {intervention}")
        }
        Outcome::Stopped(Stop::Unknown) => {
            format!("; there is no good release to go back to, and whether the system stopped is not known: {intervention}")
        }
        Outcome::Unknown => {
            format!("; how the switch to {to} ended is not known: crom deploy status reads it, and finishes it if it was cut")
        }
    });
    if let Some(unit) = &ended.unit {
        if !ended.log.is_empty() {
            text.push_str(&format!("\nthe last lines of {unit}:\n  {}", ended.log.join("\n  ")));
        }
        if let Some(n) = ended.to {
            text.push_str(&format!("\n(everything it said is in {}/releases/{n}/start.log there)", machine.root));
        }
    }
    text
}

// A switch on the machine (`crom-switch <words>`), followed as it goes. When the connection
// does not say how it ended, it is read from the machine, and a switch left open is finished.
fn switch_on(
    target: &Target,
    system: &System,
    machine: &Machine,
    words: &str,
    to: Option<u32>,
    tell: Tell<'_>,
) -> Result<Ended, String> {
    // cromd too.
    let units = machine.processes.len() as u64 + 1;
    let limit = Duration::from_secs(2 * u64::from(system.start_timeout + STEADY_SECONDS) + 600);
    let script = switch::with_tools(machine, &switch::command(system, machine, words));
    let ran = {
        let (mut done, mut what) = (0, String::new());
        remote::long_script_live(target, &shell_root(machine), ("switch", &script), limit, &mut |heard| {
            let last = heard.lines.lines().rev().find_map(|l| start::parse_up(l, system.leader.as_deref(), units));
            if let Some(last) = last {
                (done, what) = last;
            }
            tell(Far { done, total: Some(units), unit: Unit::Processes, what: &what, heard: heard.any });
        })
    };
    let said = ran.as_ref().map(|o| o.stdout.clone()).unwrap_or_default();
    if said.lines().any(|l| l == "busy=yes") {
        return Err(format!("another switch is going on on {}: try again when it ends", machine.name));
    }
    if said.lines().any(|l| l == "open=yes") {
        return Err(format!("a switch cut on {} is not finished yet: crom deploy status finishes it", machine.name));
    }
    if said.lines().any(|l| l == "deployed=no") {
        return Err(format!("nothing is deployed on {}", machine.name));
    }
    if said.lines().any(|l| l == "previous=none") {
        let current = said.lines().find_map(|l| l.strip_prefix("current=")).unwrap_or("?");
        return Err(format!(
            "release {current} is the oldest good one on {}: there is nothing to go back to",
            machine.name
        ));
    }
    let ended = Ended::read(&said);
    if ended.outcome != Outcome::Unknown {
        return Ok(ended);
    }
    let why = ran.err().unwrap_or_else(|| "the switch said nothing of how it ended".to_string());
    let to = ended.to.or(to);
    let state = to.map_or("state".to_string(), |n| format!("state {n}"));
    match on_machine(target, &switch::command(system, machine, &state), Duration::from_secs(60), "reading the switch") {
        Ok(read) if read.lines().any(|l| l == "open=yes") && words != "reconcile" => {
            switch_on(target, system, machine, "reconcile", to, tell)
        }
        Ok(read) => Ok(read
            .lines()
            .find_map(|l| l.strip_prefix("journal="))
            .and_then(Ended::of_journal)
            .unwrap_or_else(|| Ended::unknown(why, to))),
        Err(e) => Ok(Ended::unknown(format!("{why}; {e}"), to)),
    }
}

// What `settle` says when nothing was ever deployed there.
const NOTHING: &str = "nothing deployed";

// A switch a cut left open on the machine (a lost connection, a reboot), finished before
// anything else is done there; what it came to, to say, or NOTHING.
fn settle(target: &Target, system: &System, machine: &Machine) -> Result<Option<String>, String> {
    let state = switch::with_tools(machine, &switch::command(system, machine, "state"));
    let read = on_machine(target, &state, Duration::from_secs(60), "reading the switch")?;
    if read.lines().any(|l| l == "deployed=no") {
        return Ok(Some(NOTHING.to_string()));
    }
    if !read.lines().any(|l| l == "open=yes") {
        return Ok(None);
    }
    let ended = switch_on(target, system, machine, "reconcile", None, &mut |_| {})?;
    let to = ended.to.map_or("a release".to_string(), |n| format!("release {n}"));
    let at = ended.reconciled.as_deref().unwrap_or("a step");
    Ok(Some(match ended.outcome {
        Outcome::Committed => format!("the switch to {to} was cut after it was verified: it is committed"),
        Outcome::Nothing => format!("the switch to {to} was cut ({at}): nothing to finish"),
        _ => format!("the switch to {to} was cut ({at}), and finished: {}", failure(system, machine, &ended)),
    }))
}

/// `deploy status`: what runs on the machine, read once (said as text or JSON). A switch a
/// cut left open there is finished first.
pub fn status(system: &System, machine: &Machine) -> Result<Status, String> {
    let target = Target::parse(&machine.ssh)?;
    let script = switch::with_tools(machine, &start::status_script(system, machine));
    let read = || on_machine(&target, &script, Duration::from_secs(60), "status").and_then(|o| Status::read(&o));
    let status = read()?;
    if !status.open {
        return Ok(status);
    }
    match switch_on(&target, system, machine, "reconcile", None, &mut |_| {}) {
        Ok(_) => read(),
        // One still going on: said as it is.
        Err(_) => Ok(status),
    }
}

/// `deploy stop|start|enable|disable`: the system now (stop, start) or at boot (enable,
/// disable). A stop is read back from the units; `start` waits for the system to come up,
/// as a deploy does.
pub fn control(system: &System, machine: &Machine, verb: &str) -> Result<String, String> {
    let target = Target::parse(&machine.ssh)?;
    let get = |said: &str, k: &str| {
        said.lines().find_map(|l| l.strip_prefix(&format!("{k}="))).map(str::trim).unwrap_or("").to_string()
    };
    let refused = |said: &str| -> Option<String> {
        if get(said, "deployed") == "no" {
            Some(format!("nothing is deployed on {}", machine.name))
        } else if get(said, "busy") == "yes" {
            Some(format!("a switch is going on on {}: try again when it ends", machine.name))
        } else {
            None
        }
    };
    match verb {
        "stop" => {
            match settle(&target, system, machine).map_err(|e| stop_unknown(system, machine, &e))? {
                Some(n) if n == NOTHING => return Err(format!("nothing is deployed on {}", machine.name)),
                Some(note) => eprintln!("{note}"),
                None => {}
            }
            let script = switch::with_tools(machine, &switch::command(system, machine, "stop"));
            let said = on_machine(&target, &script, Duration::from_secs(120), "stop")
                .map_err(|e| stop_unknown(system, machine, &e))?;
            if let Some(why) = refused(&said) {
                return Err(why);
            }
            match get(&said, "stop").as_str() {
                "stopped" => {
                    Ok(format!("{} on {}: stopped, every unit read back inactive\n", system.name, machine.name))
                }
                "failed" => {
                    Err(format!("stopping {} on {} failed: some of its units still run", system.name, machine.name))
                }
                _ => Err(stop_unknown(system, machine, "its units could not be read")),
            }
        }
        "start" => {
            match settle(&target, system, machine)? {
                Some(n) if n == NOTHING => return Err(format!("nothing is deployed on {}", machine.name)),
                Some(note) => eprintln!("{note}"),
                None => {}
            }
            let script = switch::with_tools(machine, &switch::command(system, machine, "start"));
            let limit = Duration::from_secs(u64::from(system.start_timeout + STEADY_SECONDS) + 60);
            let said = on_machine(&target, &script, limit, "start")?;
            if let Some(why) = refused(&said) {
                return Err(why);
            }
            let came: String = said.lines().filter_map(|l| l.strip_prefix("came.")).map(|l| format!("{l}\n")).collect();
            match start::parse_wait(&came) {
                Came::Up => Ok(format!("{} on {}: active, {}\n", system.name, machine.name, up_text(system))),
                Came::Failed(unit) | Came::Stopped(unit) => {
                    Err(format!("{} started, but {unit} does not run: crom deploy logs", system.name))
                }
                Came::Late(state) => {
                    Err(format!("{} started, but its leader is {state}: crom deploy logs", system.name))
                }
                Came::Incomplete(seal) => Err(format!("{} started, but {seal}: crom deploy logs", system.name)),
                Came::Unknown => {
                    Err(format!("whether {} started is not known: its units could not be read", system.name))
                }
            }
        }
        _ => {
            let said =
                on_machine(&target, &start::control_script(system, machine, verb), Duration::from_secs(120), verb)?;
            if let Some(why) = refused(&said) {
                return Err(why);
            }
            if get(&said, "failed") == "yes" {
                return Err(format!("{verb} failed on {}:\n  {}", machine.name, said.trim_end().replace('\n', "\n  ")));
            }
            let at_boot = match get(&said, "boot").as_str() {
                "enabled" => "starts at boot".to_string(),
                "disabled" => "does not start at boot".to_string(),
                other => other.to_string(),
            };
            Ok(format!("{} on {}: {}, {at_boot}\n", system.name, machine.name, get(&said, "active")))
        }
    }
}

// A stop whose result could not be read: never said as done (D-169).
fn stop_unknown(system: &System, machine: &Machine, why: &str) -> String {
    format!("whether {} stopped on {} is not known ({why}): crom deploy status reads it", system.name, machine.name)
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

/// `deploy rollback`: the last good release before the current one runs again, switched to as
/// a deploy switches (D-169): checked as a deploy checks a release, and back to the current
/// one if it does not come up.
pub fn rollback(system: &System, machine: &Machine, out: &mut Progress<'_>) -> Result<u32, String> {
    let target = Target::parse(&machine.ssh)?;
    let note = settle(&target, system, machine)?;
    if note.as_deref() == Some(NOTHING) {
        return Err(format!("nothing is deployed on {}", machine.name));
    }
    let going = format!("going back to the good release before the current one on {}", machine.name);
    out.start(&going, &system.name, &machine.name, None);
    if let Some(note) = note {
        out.line(&note);
    }
    let ended = switch_on(&target, system, machine, &format!("rollback {KEEP}"), None, &mut |_| {})?;
    match ended.outcome {
        Outcome::Committed => {
            let (from, to) = (ended.from, ended.to.ok_or("the switch did not say the release it went to")?);
            if let Some(from) = from {
                out.line(&format!("went back from release {from} to release {to}: {}", up_text(system)));
            }
            Ok(to)
        }
        Outcome::Nothing => Err(ended.why.unwrap_or_else(|| "nothing was switched".to_string())),
        _ => Err(failure(system, machine, &ended)),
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
