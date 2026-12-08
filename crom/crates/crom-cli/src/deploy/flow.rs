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
use super::release::{self, Before};
use super::remote::{self, Target};
use super::system::{Machine, System};
use std::io::Write;
use std::path::Path;
use std::time::{Duration, Instant};

const STEPS: usize = 7;

struct Steps<'a> {
    out: &'a mut dyn Write,
    n: usize,
    started: Instant,
}

impl Steps<'_> {
    fn begin(&mut self, what: &str) {
        self.n += 1;
        self.started = Instant::now();
        let _ = write!(self.out, "  [{}/{STEPS}] {what} ... ", self.n);
        let _ = self.out.flush();
    }

    fn end(&mut self, how: &str) {
        let _ = writeln!(self.out, "{how} ({:.1} s)", self.started.elapsed().as_secs_f64());
    }

    fn line(&mut self, text: &str) {
        let _ = writeln!(self.out, "{text}");
    }
}

// Runs a script on the machine; a failure says its last lines.
fn on_machine(target: &Target, script: &str, limit: Duration, what: &str) -> Result<String, String> {
    let out = remote::script(target, script, limit)?;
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
pub fn deploy(system: &System, machine: &Machine, workspace: &Path, out: &mut dyn Write) -> Result<u32, String> {
    let target = Target::parse(&machine.ssh)?;
    let _ = writeln!(out, "deploying {} to {} ({})", system.name, machine.name, machine.ssh);
    let mut steps = Steps { out, n: 0, started: Instant::now() };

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

    steps.begin(&format!("packing environment '{}' for {}", system.environment, machine.platform));
    let cache = workspace.join("build/crom_deploy/packs");
    let (id, pack, made) = release::pack(system, machine, workspace, &cache)?;
    let size = std::fs::metadata(&pack).map(|m| m.len()).unwrap_or(0);
    steps.end(&format!("{} {} MiB", if made { "packed" } else { "already packed," }, size / (1024 * 1024)));

    let before: Before = release::parse_before(&on_machine(
        &target,
        &release::prepare_script(machine, &id),
        Duration::from_secs(60),
        "preparing",
    )?)?;
    let _unlock = Unlock { target: &target, machine };
    let n = before.release;

    steps.begin("sending the environment");
    if before.has_environment {
        steps.end("already there");
    } else {
        let root = release::rsync_root(machine);
        let file = pack.to_string_lossy().to_string();
        let to = format!("{root}/packs/{id}.sh");
        release::rsync(&target, &[file], &to, &["-z".to_string(), "--partial".to_string()], Duration::from_secs(7200))?;
        let answer = remote::script(&target, &release::unpack_script(machine, &id), Duration::from_secs(1800))?;
        if let Some(tool) = answer.stdout.lines().find_map(|l| l.strip_prefix("missing=")) {
            return Err(format!(
                "environment '{}' has no {tool}: the robot builds the workspace with colcon and cmake; add \
                 colcon-common-extensions, cmake and the compilers to it",
                system.environment
            ));
        }
        if !answer.ok() {
            return Err(format!("unpacking the environment failed:\n  {}", answer.stderr.trim()));
        }
        steps.end("sent and unpacked");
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

    steps.begin(&format!("building release {n} on the machine"));
    let built = on_machine(
        &target,
        &release::build_script(system, machine, n, &id),
        Duration::from_secs(4 * 3600),
        "building",
    )?;
    if !built.lines().any(|l| l == "built=yes") {
        steps.end("FAILED");
        let failed = format!("r={}/releases; mv \"$r/{n}\" \"$r/{n}-failed-$(date +%s)\"\n", shell_root(machine));
        let _ = remote::script(&target, &failed, Duration::from_secs(30));
        let log: Vec<&str> = built.lines().filter(|l| *l != "built=no").collect();
        return Err(format!("the build failed on {}; its last lines:\n  {}", machine.name, log.join("\n  ")));
    }
    steps.end("built");

    steps.begin("writing the release");
    let local = workspace.join("build/crom_deploy").join(&machine.name).join(n.to_string());
    let _ = std::fs::remove_dir_all(&local);
    super::write_release_files(system, &machine.name, &local)?;
    std::fs::write(local.join("release.txt"), release::release_note(system, machine, n, &id, workspace))
        .map_err(|e| format!("cannot write the release note: {e}"))?;
    let from = format!("{}/", local.display());
    release::rsync(&target, &[from], &format!("{root}/releases/{n}/"), &[], Duration::from_secs(300))?;
    steps.end(&format!("release {n} is ready"));

    steps.begin("starting it");
    steps.end("not yet: crom deploy builds releases, starting them comes next");
    Ok(n)
}
