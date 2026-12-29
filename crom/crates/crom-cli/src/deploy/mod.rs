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

//! `crom deploy`: a system, described in `crom.system.yaml`, installed and started on the
//! machines it runs on, with the way back if it does not come up.

pub mod cores;
pub mod doctor;
pub mod environment;
pub mod far;
pub mod flow;
pub mod init;
pub mod packages;
pub mod release;
pub mod remote;
pub mod said;
pub mod start;
pub mod switch;
pub mod system;
pub mod units;

use std::io::Write;
use std::path::{Path, PathBuf};
use system::{System, FILE};

/// What `crom deploy` was asked for.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Request {
    /// `deploy check [--file F] [--no-check]`: the description, read and checked, and
    /// whether its components fit together (`crom check`).
    Check {
        /// The description.
        file: PathBuf,
        /// Run `crom check` on its processes.
        check: bool,
        /// Said as JSON: the system and its machines.
        json: bool,
    },
    /// `deploy [--target M] [--dry-run] [--no-check] [--file F]`.
    Deploy {
        /// The description.
        file: PathBuf,
        /// The machine; the only one when there is one.
        target: Option<String>,
        /// Write what would be installed into a local directory, and send nothing.
        dry_run: bool,
        /// Run `crom check` first, and send nothing if it fails.
        check: bool,
        /// Each step as it goes, as a JSON event a line.
        json: bool,
    },
    /// `deploy status [--target M] [--file F]`: what runs there.
    Status {
        /// The description.
        file: PathBuf,
        /// The machine.
        target: Option<String>,
        /// Said as JSON.
        json: bool,
    },
    /// `deploy rollback [--target M] [--file F]`: back to the previous good release.
    Rollback {
        /// The description.
        file: PathBuf,
        /// The machine.
        target: Option<String>,
        /// What it does as it goes, as a JSON event a line.
        json: bool,
    },
    /// `deploy stop|start|enable|disable [--target M] [--file F]`: the system now (stop,
    /// start) or at boot (enable, disable).
    Control {
        /// The description.
        file: PathBuf,
        /// The machine.
        target: Option<String>,
        /// stop, start, enable or disable.
        verb: String,
    },
    /// `deploy remove [--yes] [--target M] [--file F]`: everything deploy put there goes.
    Remove {
        /// The description.
        file: PathBuf,
        /// The machine.
        target: Option<String>,
        /// Without asking.
        yes: bool,
    },
    /// `deploy logs [<process>] [-f] [-n N] [--target M] [--file F]`.
    Logs {
        /// The description.
        file: PathBuf,
        /// The machine.
        target: Option<String>,
        /// One process (or `cromd`); all of them by default.
        process: Option<String>,
        /// Keep printing what comes.
        follow: bool,
        /// How many lines of the past.
        lines: u32,
    },
    /// `deploy core <process> [--to DIR] [--target M] [--file F]`: the last core of a process,
    /// brought here with what it had loaded (D-192).
    Core {
        /// The description.
        file: PathBuf,
        /// The machine.
        target: Option<String>,
        /// The process (or `cromd`).
        process: String,
        /// Where to put it; `crom-cores/<machine>-<process>-<time>` by default.
        to: Option<PathBuf>,
    },
    /// `deploy init --ssh S [--robot R] [--name N] [--platform P] [--distro D] [--force] [--dir D]`.
    Init {
        /// Where to write.
        dir: PathBuf,
        /// The profile.
        robot: String,
        /// How the robot is reached.
        ssh: String,
        /// The name of the system.
        name: Option<String>,
        /// The platform, when not the profile's.
        platform: Option<String>,
        /// The ROS 2 distribution of the environment.
        distro: String,
        /// Write over a description that is there.
        force: bool,
    },
    /// `deploy init --list`: the profiles there are.
    Profiles,
    /// `doctor [--target M] [--file F]`: whether the machine can take the system.
    Doctor {
        /// The description.
        file: PathBuf,
        /// The machine; the only one when there is one.
        target: Option<String>,
        /// Said as JSON.
        json: bool,
    },
}

// `deploy init ...`
/// Reads the arguments after `deploy` (`doctor` first for `crom doctor`).
pub fn parse(args: &[&str]) -> Result<Request, String> {
    let words: Vec<&str> = match args.first() {
        Some(&"doctor") => args.to_vec(),
        _ => [&["deploy"], args].concat(),
    };
    from(&crate::grammar::read(&words)?)
}

/// What `crom deploy` (or `crom doctor`) asks for, from what the grammar read.
pub fn from(p: &crate::grammar::Parsed<'_>) -> Result<Request, String> {
    let file = PathBuf::from(p.text("--file").unwrap_or(FILE));
    let target = p.text("--target").map(str::to_string);
    let json = p.has("--json");
    let verb = match p.path.as_slice() {
        ["doctor"] => "doctor",
        [_, verb] => verb,
        _ => "deploy",
    };
    Ok(match verb {
        "init" if p.has("--list") => Request::Profiles,
        "init" => Request::Init {
            dir: PathBuf::from(p.text("--dir").unwrap_or(".")),
            robot: p.text("--robot").unwrap_or("custom").to_string(),
            ssh: p.text("--ssh").ok_or("init: --ssh user@robot is needed: how the robot is reached")?.to_string(),
            name: p.text("--name").map(str::to_string),
            platform: p.text("--platform").map(str::to_string),
            distro: p.text("--distro").unwrap_or("rolling").to_string(),
            force: p.has("--force"),
        },
        "check" => Request::Check { file, check: !p.has("--no-check"), json },
        "doctor" => Request::Doctor { file, target, json },
        "status" => Request::Status { file, target, json },
        "rollback" => Request::Rollback { file, target, json },
        "logs" => Request::Logs {
            file,
            target,
            process: p.arg(0).map(str::to_string),
            follow: p.has("-f"),
            lines: p.count("-n").map_or(100, |n| n as u32),
        },
        "stop" | "start" | "enable" | "disable" => Request::Control { file, target, verb: verb.to_string() },
        "core" => Request::Core {
            file,
            target,
            process: p.arg(0).ok_or("core: which process: crom deploy core <process>")?.to_string(),
            to: p.text("--to").map(PathBuf::from),
        },
        "remove" => Request::Remove { file, target, yes: p.has("--yes") },
        _ => Request::Deploy { file, target, dry_run: p.has("--dry-run"), check: !p.has("--no-check"), json },
    })
}

/// The system a file describes, or what is wrong with it, line by line.
pub fn load(file: &Path) -> Result<System, String> {
    let text = std::fs::read_to_string(file).map_err(|e| {
        if e.kind() == std::io::ErrorKind::NotFound {
            format!("no {} here: write one, or start from a robot with `crom deploy init`", file.display())
        } else {
            format!("cannot read {}: {e}", file.display())
        }
    })?;
    System::parse(&text).map_err(|errors| {
        let mut out = format!("{} has {} problem(s):\n", file.display(), errors.len());
        for e in errors {
            out.push_str(&format!("  ! {e}\n"));
        }
        out.trim_end().to_string()
    })
}

// How something is scheduled, in words.
fn scheduling_words(realtime: Option<u32>, nice: Option<i32>, cpus: &[u32], memory: Option<u64>) -> Vec<String> {
    let mut how = Vec::new();
    if let Some(r) = realtime {
        how.push(format!("realtime {r}"));
    }
    if let Some(n) = nice {
        how.push(format!("nice {n}"));
    }
    if !cpus.is_empty() {
        how.push(format!("cpus {}", cpus.iter().map(u32::to_string).collect::<Vec<_>>().join(",")));
    }
    if let Some(m) = memory {
        how.push(format!("memory {}", crom_core::units::size_text(m)));
    }
    how
}

/// What a checked description holds, as `deploy check` says it.
pub fn summary(system: &System) -> String {
    let mut out = format!("system {} (domain {})", system.name, system.domain);
    match &system.leader {
        Some(l) => out.push_str(&format!(", good when {l} is Active within {} s\n", system.start_timeout)),
        None => out.push_str(", no leader: good when every process keeps running\n"),
    }
    let build = if system.build.is_empty() { "the whole workspace".to_string() } else { system.build.join(", ") };
    let place = if system.build_on == "here" { "here, as conda packages for the robot" } else { "on the robot" };
    out.push_str(&format!("environment '{}', builds {build} {place}\n", system.environment));
    if system.security {
        out.push_str(
            "security on: each machine gets a certificate of your authority (crom security), and the router, \
             the ROS 2 nodes and cromd use it\n",
        );
    }
    for m in &system.machines {
        out.push_str(&format!("machine {} ({}, {}) at {}, clock {}\n", m.name, m.ssh, m.platform, m.root, m.clock));
        let names = |l: &Option<Vec<String>>| match l {
            None => "everything".to_string(),
            Some(l) if l.is_empty() => "nothing".to_string(),
            Some(l) => l.join(", "),
        };
        if m.export.is_some() || m.import.is_some() {
            out.push_str(&format!("  network: exports {}; imports {}\n", names(&m.export), names(&m.import)));
        }
        let c = &m.cromd;
        let daemon = scheduling_words(c.realtime, c.nice, &c.cpus, c.memory);
        if !daemon.is_empty() {
            out.push_str(&format!("  cromd: {}\n", daemon.join("; ")));
        }
        for p in &m.processes {
            let mut how = Vec::new();
            if !p.after.is_empty() {
                how.push(format!("after {}", p.after.join(", ")));
            }
            how.extend(scheduling_words(p.realtime, p.nice, &p.cpus, p.memory));
            let how = if how.is_empty() { String::new() } else { format!(" ({})", how.join("; ")) };
            out.push_str(&format!("  {}: {}{how}\n", p.name, p.run));
        }
    }
    out
}

/// Writes the files of a release of `machine` (scripts and units) under `dir`.
pub fn write_release_files(system: &System, machine: &str, dir: &Path) -> Result<Vec<PathBuf>, String> {
    let machine = system.machine(Some(machine))?;
    let mut written = Vec::new();
    let mut files = units::files(system, machine);
    if let Some(seal) = &system.seal {
        files.push(("crom.sealed.yaml".to_string(), seal.text(), false));
    }
    if let Some(table) = system.modes.as_ref().filter(|_| system.modes_machine.as_deref() == Some(&machine.name)) {
        files.push(("crom.modes".to_string(), table.encode(), false));
    }
    if !system.restart.components.is_empty() {
        files.push(("crom.restart".to_string(), system.restart.encode(), false));
    }
    if !system.integrity.is_empty() {
        files.push((
            "crom.integrity".to_string(),
            crom::DomainTable::encode(&crom::integrity::Checked(system.integrity.clone())),
            false,
        ));
    }
    if !system.valid_for.is_empty() {
        files.push((
            "crom.valid_for".to_string(),
            crom::DomainTable::encode(&crom::validity::ValidFor(system.valid_for.clone())),
            false,
        ));
    }
    if let Some(settings) = &system.blackbox {
        files.push(("crom.blackbox".to_string(), settings.encode(), false));
    }
    if let Some(table) = system.tables.get(&machine.name).filter(|t| !t.entries.is_empty()) {
        files.push(("crom.schedule".to_string(), table.encode(), false));
    }
    for (path, contents, executable) in files {
        let path = dir.join(path);
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
        std::fs::write(&path, contents).map_err(|e| format!("cannot write {}: {e}", path.display()))?;
        if executable {
            use std::os::unix::fs::PermissionsExt;
            std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o755))
                .map_err(|e| format!("cannot make {} executable: {e}", path.display()))?;
        }
        written.push(path);
    }
    Ok(written)
}

// What goes to the terminal: a failed write (a closed pipe) is not a failed deploy.
fn say(out: &mut dyn Write, text: &str) {
    let _ = out.write_all(text.as_bytes());
    let _ = out.flush();
}

// `crom check` of the processes of `system`, said to `out`. What it finds stops a deploy
// only in a system that declares rigor (`closed: true`, chains): otherwise it is advice,
// and the deploy goes on, as with ROS 2. A closed system gets its seal from it.
fn checked(system: &mut System, file: &Path, out: &mut dyn Write) -> Result<(), String> {
    let (text, errors, setup) = crate::check::checked(Some(system), file, &[], crate::check::collect::TIMEOUT)?;
    say(out, &text);
    if errors > 0 {
        if !declares_rigor(system) && setup.demanded == 0 {
            say(
                out,
                &format!(
                    "going on all the same: {} declares no rigor (closed: true or chains: make these stop a \
                     deploy)\n",
                    file.display()
                ),
            );
            return Ok(());
        }
        return Err(format!(
            "crom check found {errors} error(s) in {}, which declares rigor: fix them, or skip the check with \
             --no-check",
            file.display()
        ));
    }
    // The schedule it declares goes with the release, for its processes to take (D-49 (2)).
    system.tables = crate::check::schedule::check(&setup.schedule, &setup.components).1;
    // Its modes too, each activating whoever writes before whoever reads (D-105).
    if let Some(table) = system.modes.take() {
        // Kept by the daemon of the machine whose components they name (one, for now).
        system.modes_machine = crate::check::modes::machine_of(&table, &setup.components);
        system.modes = Some(crate::check::modes::ordered(&table, &setup.components));
    }
    // How often systemd may start again each process that runs a supervised component (D-112).
    system.restart_units = restart_units(&system.restart, &setup.components);
    if system.closed {
        let seal = crate::check::seal_of(&setup);
        say(out, &format!("closed: sealed (fingerprint {})\n", crom::sealed::short(&seal.fingerprint())));
        system.seal = Some(seal);
    }
    Ok(())
}

/// Whether `system` asks to be held to what `crom check` finds: closed, with chains that
/// must be quick enough, or with modes (a mode that does not fit is no safe mode). Simple by
/// default, strict when declared.
pub fn declares_rigor(system: &System) -> bool {
    system.closed || !system.chains.is_empty() || system.modes.is_some()
}

// A closed system is sealed from its check: it cannot go without it.
fn closed_needs_check(system: &System, check: bool) -> Result<(), String> {
    if system.closed && !check {
        return Err("closed: true is sealed from crom check: --no-check cannot go with it".into());
    }
    if system.modes.is_some() && !check {
        return Err("modes: crom check says which machine keeps them and in which order: --no-check cannot go \
                    with them"
            .into());
    }
    Ok(())
}

/// Runs a request, saying what it does to `out` as it goes.
pub fn run(request: &Request, out: &mut dyn Write) -> Result<(), String> {
    match request {
        Request::Check { file, check, json: true } => {
            let system = load(file)?;
            closed_needs_check(&system, *check)?;
            let report = if *check {
                let (text, errors, _) =
                    crate::check::checked(Some(&system), file, &[], crate::check::collect::TIMEOUT)?;
                Some((errors, text))
            } else {
                None
            };
            say(out, &said::targets(&system, file, report.as_ref().map(|(e, t)| (*e, t.as_str()))));
            Ok(())
        }
        Request::Check { file, check, json: false } => {
            let mut system = load(file)?;
            say(out, &format!("{}{} is fine\n", summary(&system), file.display()));
            closed_needs_check(&system, *check)?;
            if *check {
                checked(&mut system, file, out)?;
            }
            Ok(())
        }
        Request::Status { file, target, json } => {
            let system = load(file)?;
            let machine = system.machine(target.as_deref())?;
            let status = flow::status(&system, machine)?;
            if *json {
                say(out, &status.json(&system, machine));
            } else {
                let head = format!("{} on {} ({}):\n", system.name, machine.name, machine.ssh);
                say(out, &(head + &status.text(&units::target_name(&system))));
            }
            Ok(())
        }
        Request::Rollback { file, target, json } => {
            let system = load(file)?;
            let machine = system.machine(target.as_deref())?;
            let mut progress = said::Progress::new(out, *json);
            match flow::rollback(&system, machine, &mut progress) {
                Ok(n) => {
                    progress.done(n, &format!("release {n} of {} runs again on {}\n", system.name, machine.name));
                    Ok(())
                }
                Err(why) => {
                    progress.failed(&why);
                    Err(why)
                }
            }
        }
        Request::Control { file, target, verb } => {
            let system = load(file)?;
            let machine = system.machine(target.as_deref())?;
            say(out, &flow::control(&system, machine, verb)?);
            Ok(())
        }
        Request::Remove { file, target, yes } => {
            let system = load(file)?;
            let machine = system.machine(target.as_deref())?;
            if !yes
                && !confirmed(&format!(
                    "remove {} from {} ({}): stop it and delete {} there? [y/N] ",
                    system.name, machine.name, machine.ssh, machine.root
                ))
            {
                return Err("nothing removed (--yes to remove without asking)".to_string());
            }
            say(out, &flow::remove(&system, machine)?);
            Ok(())
        }
        Request::Logs { file, target, process, follow, lines } => {
            let system = load(file)?;
            let machine = system.machine(target.as_deref())?;
            flow::logs(&system, machine, process.as_deref(), *follow, *lines)
        }
        Request::Core { file, target, process, to } => {
            let system = load(file)?;
            let machine = system.machine(target.as_deref())?;
            say(out, &cores::core(&system, machine, process, to.as_deref())?);
            Ok(())
        }
        Request::Init { dir, robot, ssh, name, platform, distro, force } => {
            let said = init::init(dir, robot, ssh, name.as_deref(), platform.as_deref(), distro, *force)?;
            say(out, &said);
            Ok(())
        }
        Request::Profiles => {
            let mut text = String::from("profiles for crom deploy init --robot:\n");
            for p in init::PROFILES {
                text.push_str(&format!("  {:<12} {}\n", p.name, p.about));
            }
            say(out, &text);
            Ok(())
        }
        Request::Doctor { file, target, json } => {
            let system = load(file)?;
            let machine = system.machine(target.as_deref())?;
            let checks = doctor::doctor(&system, machine)?;
            let (text, ready) = doctor::report(machine, &checks);
            say(out, &if *json { said::doctor(machine, &checks) } else { text });
            if ready {
                Ok(())
            } else {
                Err(format!("{} is not ready for {}", machine.name, system.name))
            }
        }
        Request::Deploy { file, target, dry_run: true, check, .. } => {
            let mut system = load(file)?;
            system.machine(target.as_deref())?;
            closed_needs_check(&system, *check)?;
            if *check {
                checked(&mut system, file, out)?;
            }
            let machine = system.machine(target.as_deref())?;
            let dir = file.parent().unwrap_or(Path::new(".")).join("build/crom_deploy").join(&machine.name);
            let _ = std::fs::remove_dir_all(&dir);
            let written = write_release_files(&system, &machine.name, &dir)?;
            let mut text = summary(&system);
            text.push_str(&format!(
                "dry run: what a release of {} would install, in {}:\n",
                machine.name,
                dir.display()
            ));
            for path in written {
                text.push_str(&format!("  {}\n", path.strip_prefix(&dir).unwrap_or(&path).display()));
            }
            if system.security {
                text.push_str(
                    "  security/ (the certificate of the authority and one for the machine, made when deployed)\n",
                );
                if !system.access.is_empty() {
                    crate::security::stage_access(&system, &dir.join("security"))?;
                    text.push_str("  security/access.json5, security/access.txt (who may do what)\n");
                }
            }
            say(out, &text);
            Ok(())
        }
        Request::Deploy { file, target, dry_run: false, check, json } => {
            let mut progress = said::Progress::new(out, *json).on_terminal(terminal_columns());
            let done = deploy_to(file, target.as_deref(), *check, &mut progress);
            if let Err(why) = &done {
                progress.failed(why);
            }
            done
        }
    }
}

// The columns of the terminal the standard output is, if it can write over a line.
fn terminal_columns() -> Option<usize> {
    use std::io::IsTerminal;
    if !std::io::stdout().is_terminal() || std::env::var_os("TERM").map_or(true, |t| t == "dumb") {
        return None;
    }
    crom_shm::terminal::size().map(|(columns, _)| columns)
}

// `crom deploy`: checked, then sent and started, said to `progress` as it goes.
fn deploy_to(file: &Path, target: Option<&str>, check: bool, progress: &mut said::Progress<'_>) -> Result<(), String> {
    let mut system = load(file)?;
    system.machine(target)?;
    closed_needs_check(&system, check)?;
    if check {
        checked(&mut system, file, progress)?;
    }
    let machine = system.machine(target)?;
    let workspace =
        std::fs::canonicalize(file.parent().filter(|p| !p.as_os_str().is_empty()).unwrap_or(Path::new(".")))
            .map_err(|e| format!("cannot find the workspace of {}: {e}", file.display()))?;
    let n = flow::deploy(&system, machine, &workspace, progress)?;
    progress.done(n, &format!("release {n} of {} is on {}\n", system.name, machine.name));
    Ok(())
}

// Asks on the terminal; anything but yes (or no terminal) is no.
fn confirmed(question: &str) -> bool {
    use std::io::IsTerminal;
    if !std::io::stdin().is_terminal() {
        return false;
    }
    eprint!("{question}");
    let mut answer = String::new();
    std::io::stdin().read_line(&mut answer).is_ok() && matches!(answer.trim(), "y" | "Y" | "yes" | "s" | "si" | "sí")
}

/// For each process (by machine and name) that runs supervised components, the strictest of
/// their policies: the fewest restarts, in the longest window (D-112). What `crom check`
/// learnt of which process runs which component says it.
pub fn restart_units(
    table: &crom::supervise::Table,
    components: &[crate::check::Component],
) -> std::collections::BTreeMap<(String, String), crom::supervise::Policy> {
    let mut out: std::collections::BTreeMap<(String, String), crom::supervise::Policy> = Default::default();
    for c in components {
        let (Some(policy), Some(machine), Some(process)) =
            (table.components.get(&c.fqn), c.machine.as_ref(), c.from.strip_prefix("process "))
        else {
            continue;
        };
        out.entry((machine.clone(), process.to_string()))
            .and_modify(|p| {
                p.max = p.max.min(policy.max);
                p.within = p.within.max(policy.within);
            })
            .or_insert(*policy);
    }
    out
}

/// Signs `manifest`, the manifest the machine made of a release (D-169), with the authority
/// of the user, and writes it and its signature in `dir`, to send back to the release.
/// Nothing of the release is read here: what is signed is what the machine has.
pub fn sign_manifest(manifest: &str, dir: &Path) -> Result<(), String> {
    crom::release::Manifest::parse(manifest)
        .map_err(|e| format!("the machine made no manifest of the release: {e}"))?;
    std::fs::create_dir_all(dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
    let path = dir.join(crom::release::MANIFEST);
    std::fs::write(&path, manifest).map_err(|e| format!("cannot write {}: {e}", path.display()))?;
    let files = crate::security::Files::of_user()?;
    crate::security::sign(&files, &path, &dir.join(crom::release::SIGNATURE))
}
