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

//! The packages of a workspace as conda packages built here for the robot (`build_on:
//! here`): which packages, in which order, and the pixi manifest each is built with.
//!
//! The manifests are written apart from the sources (in the build directory of the
//! workspace), each pointing to its package: nothing is added to the code of the user.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

/// A package of the workspace.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Package {
    /// Its name, as `package.xml` says.
    pub name: String,
    /// Its directory.
    pub dir: PathBuf,
    /// Every package it depends on to build or to run (not for its tests or docs).
    pub depends: BTreeSet<String>,
    /// It builds Rust with cargo.
    pub cargo: bool,
    /// What its tests need (`test_depend`): pixi-build-ros puts them in the environment it
    /// builds in, so those of the workspace must come from their sources too.
    pub test_depends: BTreeSet<String>,
}

// What is not looked into for packages: what tools make, and what says to be left alone.
const SKIPPED: &[&str] = &["build", "install", "log", "target", ".git", ".pixi", "node_modules"];

/// The packages under `src`, as colcon finds them: a directory with a `package.xml` is a
/// package (and nothing below it is looked at); one with `COLCON_IGNORE` is not looked at.
/// Links are followed, once.
pub fn discover(src: &Path) -> Result<Vec<Package>, String> {
    let mut found: Vec<Package> = Vec::new();
    let mut seen: BTreeSet<PathBuf> = BTreeSet::new();
    let mut pending = vec![src.to_path_buf()];
    while let Some(dir) = pending.pop() {
        let real = std::fs::canonicalize(&dir).map_err(|e| format!("cannot read {}: {e}", dir.display()))?;
        if !seen.insert(real.clone()) || real.join("COLCON_IGNORE").exists() {
            continue;
        }
        let manifest = real.join("package.xml");
        if manifest.is_file() {
            let text =
                std::fs::read_to_string(&manifest).map_err(|e| format!("cannot read {}: {e}", manifest.display()))?;
            let mut package = parse_manifest(&text).map_err(|e| format!("{}: {e}", manifest.display()))?;
            package.dir = real;
            found.push(package);
            continue;
        }
        let entries = std::fs::read_dir(&real).map_err(|e| format!("cannot read {}: {e}", real.display()))?;
        let mut children: Vec<PathBuf> = entries
            .filter_map(|e| e.ok())
            .filter(|e| {
                let name = e.file_name();
                let name = name.to_string_lossy();
                !SKIPPED.contains(&name.as_ref()) && !name.starts_with('.')
            })
            .map(|e| e.path())
            .filter(|p| p.is_dir())
            .collect();
        children.sort();
        pending.extend(children.into_iter().rev());
    }
    let mut names: BTreeMap<&str, &Path> = BTreeMap::new();
    for p in &found {
        if let Some(other) = names.insert(&p.name, &p.dir) {
            return Err(format!("two packages called {} ({} and {})", p.name, other.display(), p.dir.display()));
        }
    }
    found.sort_by(|a, b| a.name.cmp(&b.name));
    Ok(found)
}

// The text between `<tag ...>` and `</tag>`, for every one of them.
fn elements<'a>(text: &'a str, tag: &str) -> Vec<&'a str> {
    let (open, close) = (format!("<{tag}"), format!("</{tag}>"));
    let mut out = Vec::new();
    let mut rest = text;
    while let Some(at) = rest.find(&open) {
        let after = &rest[at + open.len()..];
        // `<depend>` but not `<depends_on>`: the tag ends here.
        if !after.starts_with(['>', ' ', '\t', '\n', '\r']) {
            rest = after;
            continue;
        }
        let Some(gt) = after.find('>') else { break };
        let body = &after[gt + 1..];
        let Some(end) = body.find(&close) else { break };
        out.push(body[..end].trim());
        rest = &body[end + close.len()..];
    }
    out
}

/// What a `package.xml` says that matters here.
pub fn parse_manifest(text: &str) -> Result<Package, String> {
    // Without comments: a dependency commented out is no dependency.
    let mut clean = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(at) = rest.find("<!--") {
        clean.push_str(&rest[..at]);
        match rest[at..].find("-->") {
            Some(end) => rest = &rest[at + end + 3..],
            None => return Err("a comment that is never closed".to_string()),
        }
    }
    clean.push_str(rest);
    let name = elements(&clean, "name").first().map(|n| n.to_string()).filter(|n| !n.is_empty());
    let name = name.ok_or("no <name>")?;
    let mut depends = BTreeSet::new();
    let mut cargo = false;
    for tag in ["depend", "build_depend", "buildtool_depend", "build_export_depend", "exec_depend", "run_depend"] {
        for dep in elements(&clean, tag) {
            if dep == "cargo" || dep == "rust" {
                cargo = true;
            }
            if !dep.is_empty() {
                depends.insert(dep.to_string());
            }
        }
    }
    depends.remove(&name);
    let mut test_depends: BTreeSet<String> =
        elements(&clean, "test_depend").into_iter().filter(|d| !d.is_empty()).map(str::to_string).collect();
    test_depends.remove(&name);
    test_depends.retain(|d| !depends.contains(d));
    Ok(Package { name, dir: PathBuf::new(), depends, cargo, test_depends })
}

/// The packages to build for `wanted` (all of them when it is empty), with the packages of
/// the workspace they depend on, each after those it needs.
pub fn closure<'a>(packages: &'a [Package], wanted: &[String]) -> Result<Vec<&'a Package>, String> {
    let by_name: BTreeMap<&str, &Package> = packages.iter().map(|p| (p.name.as_str(), p)).collect();
    let roots: Vec<&'a str> = if wanted.is_empty() {
        by_name.keys().copied().collect()
    } else {
        let mut roots = Vec::new();
        for w in wanted {
            match by_name.get_key_value(w.as_str()) {
                Some((key, _)) => roots.push(*key),
                None => return Err(format!("build: '{w}' is not a package of the workspace")),
            }
        }
        roots
    };
    // Depth first: a package after everything it depends on; a circle is an error.
    let mut order: Vec<&Package> = Vec::new();
    let mut state: BTreeMap<&str, bool> = BTreeMap::new(); // false: on the way, true: done
    fn visit<'a>(
        name: &'a str,
        by_name: &BTreeMap<&'a str, &'a Package>,
        state: &mut BTreeMap<&'a str, bool>,
        order: &mut Vec<&'a Package>,
        path: &mut Vec<&'a str>,
    ) -> Result<(), String> {
        match state.get(name) {
            Some(true) => return Ok(()),
            Some(false) => {
                let from = path.iter().position(|p| *p == name).unwrap_or(0);
                let mut circle: Vec<&str> = path[from..].to_vec();
                circle.push(name);
                return Err(format!("packages that depend on each other: {}", circle.join(" -> ")));
            }
            None => {}
        }
        let Some(package) = by_name.get(name) else { return Ok(()) };
        state.insert(name, false);
        path.push(name);
        // What its tests need is in its build environment too: built before it.
        for dep in package.depends.iter().chain(&package.test_depends) {
            if let Some((key, _)) = by_name.get_key_value(dep.as_str()) {
                visit(key, by_name, state, order, path)?;
            }
        }
        path.pop();
        state.insert(name, true);
        order.push(package);
        Ok(())
    }
    for root in roots {
        visit(root, &by_name, &mut state, &mut order, &mut Vec::new())?;
    }
    Ok(order)
}

/// The conda name of a ROS package of `distro`: `ros-<distro>-<name with dashes>`.
pub fn conda_name(distro: &str, package: &str) -> String {
    format!("ros-{distro}-{}", package.replace('_', "-"))
}

/// The ROS distribution of the RoboStack channel a pixi manifest uses.
pub fn distro_of(manifest: &str) -> Option<String> {
    let at = manifest.find("robostack-")? + "robostack-".len();
    let distro: String = manifest[at..].chars().take_while(|c| c.is_ascii_alphanumeric()).collect();
    (!distro.is_empty()).then_some(distro)
}

/// The versions the workspace fixes in its `build` feature (`[feature.build.dependencies]`
/// of `pixi.toml`, those that are not `"*"`): every package built here is built with them
/// too. For what conda-forge breaks until it mends it (a `fast_float` that VTK does not find).
pub fn build_pins(manifest: &str) -> Vec<(String, String)> {
    let mut pins = Vec::new();
    let mut inside = false;
    for line in manifest.lines() {
        let line = line.split('#').next().unwrap_or("").trim();
        if line.starts_with('[') {
            inside = line == "[feature.build.dependencies]";
            continue;
        }
        let Some((name, spec)) = line.split_once('=').filter(|_| inside) else { continue };
        let (name, spec) = (name.trim(), spec.trim());
        let quoted = spec.len() >= 2 && spec.starts_with('"') && spec.ends_with('"');
        let spec = if quoted { &spec[1..spec.len() - 1] } else { continue };
        let valid = |c: char| c.is_ascii_alphanumeric() || "-_.".contains(c);
        if spec != "*" && !spec.is_empty() && !name.is_empty() && name.chars().all(valid) && !spec.contains('"') {
            pins.push((name.to_string(), spec.to_string()));
        }
    }
    pins
}

/// The platform of this computer, as conda names it.
pub fn here_platform() -> &'static str {
    match std::env::consts::ARCH {
        "aarch64" => "linux-aarch64",
        _ => "linux-64",
    }
}

/// The pixi manifest a package is built with: its sources where they are, and the packages
/// of the workspace it depends on built from theirs. `cross_to` is the platform of the robot
/// when it is not the one of this computer.
/// `pins` are versions the workspace fixes for every build (see [`build_pins`]).
pub fn manifest(
    package: &Package,
    distro: &str,
    siblings: &BTreeSet<String>,
    cross_to: Option<&str>,
    pins: &[(String, String)],
) -> String {
    let source = package.dir.display().to_string().replace('\\', "\\\\").replace('"', "\\\"");
    let mut out = format!(
        "# Written by crom deploy: {name}, built here for the robot.\n\
         [package]\n\
         publish = true\n\
         \n\
         [package.build]\n\
         source = {{ path = \"{source}\" }}\n\
         \n\
         [package.build.backend]\n\
         name = \"pixi-build-ros\"\n\
         version = \"*\"\n",
        name = package.name
    );
    // Interfaces generate their Python code too, which needs NumPy where it is built (to
    // find it) and for the platform it is built for (its headers), as RoboStack does.
    let interfaces = package.depends.iter().any(|d| d == "rosidl_default_generators" || d == "rosidl_generator_py");
    if interfaces && cross_to.is_some() {
        // Cross compiling, CMake only looks for headers inside the prefix of the robot, and
        // the Python here gives the NumPy of the build: let it look there too.
        out.push_str(
            "\n[package.build.config]\nenv = { EXTRA_CMAKE_ARGS = \"-DCMAKE_FIND_ROOT_PATH_MODE_INCLUDE=BOTH\" }\n",
        );
    }
    let local: Vec<&String> = package.depends.iter().filter(|d| siblings.contains(*d)).collect();
    // What its tests need, of the workspace: to build with, never to run with (the backend
    // would take the published package otherwise, another version of the same code).
    let tests: Vec<&String> = package.test_depends.iter().filter(|d| siblings.contains(*d)).collect();
    for section in ["host-dependencies", "run-dependencies"] {
        let host = section == "host-dependencies";
        let mut lines: Vec<String> = local
            .iter()
            .chain(tests.iter().filter(|_| host))
            .map(|dep| format!("{} = {{ path = \"../{dep}\" }}", conda_name(distro, dep)))
            .collect();
        if interfaces && host {
            lines.push("numpy = \"*\"".to_string());
        }
        if host {
            lines.extend(pins.iter().map(|(name, spec)| format!("{name} = \"{spec}\"")));
        }
        if !lines.is_empty() {
            out.push_str(&format!("\n[package.{section}]\n{}\n", lines.join("\n")));
        }
    }
    // The CROM macros run the crom command while building: the one of this machine.
    let generates = ["crom", "crom_idl", "crom_cpp", "crom_py", "crom_ada"];
    let mut build: Vec<String> = Vec::new();
    if package.name != "crom" && package.depends.iter().any(|d| generates.contains(&d.as_str())) {
        let crom = conda_name(distro, "crom");
        build.push(if siblings.contains("crom") {
            format!("{crom} = {{ path = \"../crom\" }}")
        } else {
            format!("{crom} = \"*\"")
        });
    }
    if package.cargo {
        build.push("rust = \"*\"".to_string());
    }
    if interfaces {
        build.push("numpy = \"*\"".to_string());
        // Built for another platform: the Python here answers as the one of the robot (and
        // finds NumPy), as RoboStack builds its interfaces.
        if let Some(platform) = cross_to {
            build.push("python = \"*\"".to_string());
            build.push(format!("cross-python_{platform} = \"*\""));
        }
    }
    if !build.is_empty() {
        out.push_str(&format!("\n[package.build-dependencies]\n{}\n", build.join("\n")));
    }
    if package.cargo {
        // Cargo runs here; for a robot of another platform, with its standard library.
        out.push_str(
            "\n[package.target.linux-aarch64.build-dependencies]\nrust-std-aarch64-unknown-linux-gnu = \"*\"\n",
        );
        out.push_str("\n[package.target.linux-64.build-dependencies]\nrust-std-x86_64-unknown-linux-gnu = \"*\"\n");
    }
    out
}

/// The pixi workspace the packages are built in: the channels of the workspace of the user.
pub fn workspace_manifest(distro: &str) -> String {
    format!(
        "# Written by crom deploy: where the packages of the workspace are built for the robot.\n\
         [workspace]\n\
         name = \"crom-deploy-packages\"\n\
         channels = [\"https://prefix.dev/robostack-{distro}\", \"conda-forge\"]\n\
         platforms = [\"linux-64\", \"linux-aarch64\"]\n\
         preview = [\"pixi-build\"]\n"
    )
}

/// A name for what is in a directory now: every file below it (but what tools make), its
/// path and its contents. Another name is another package to build.
pub fn source_hash(dir: &Path) -> Result<String, String> {
    let mut files: Vec<PathBuf> = Vec::new();
    let mut pending = vec![dir.to_path_buf()];
    while let Some(d) = pending.pop() {
        let entries = std::fs::read_dir(&d).map_err(|e| format!("cannot read {}: {e}", d.display()))?;
        for e in entries.filter_map(|e| e.ok()) {
            let name = e.file_name().to_string_lossy().to_string();
            let path = e.path();
            if path.is_dir() {
                if !SKIPPED.contains(&name.as_str()) && name != ".git" {
                    pending.push(path);
                }
            } else {
                files.push(path);
            }
        }
    }
    files.sort();
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut eat = |bytes: &[u8]| {
        for b in bytes {
            hash ^= u64::from(*b);
            hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    for f in files {
        eat(f.strip_prefix(dir).unwrap_or(&f).to_string_lossy().as_bytes());
        eat(&[0]);
        eat(&std::fs::read(&f).map_err(|e| format!("cannot read {}: {e}", f.display()))?);
        eat(&[0]);
    }
    Ok(format!("{hash:016x}"))
}

/// The conda packages pixi-build-ros makes of a ROS package.
pub fn conda_names(distro: &str, package: &str) -> [String; 2] {
    [conda_name(distro, package), format!("ros2-{}", package.replace('_', "-"))]
}

// Runs a tool here, its output kept in `log`; a failure says the lines that matter.
fn tool(command: &mut std::process::Command, log: &Path, limit: std::time::Duration, what: &str) -> Result<(), String> {
    let out = super::remote::run(std::mem::replace(command, std::process::Command::new("true")), "", limit)
        .map_err(|e| if e.contains("cannot run") { format!("{what}: {e} (pixi is needed here)") } else { e })?;
    let text = format!("{}{}", out.stdout, out.stderr);
    let _ = std::fs::write(log, &text);
    if out.ok() {
        return Ok(());
    }
    if out.timed_out {
        return Err(format!("{what}: no end after {} s (its log: {})", limit.as_secs(), log.display()));
    }
    // Errors of the compilers and of CMake, without the noise of the build log.
    let wanted: Vec<&str> = text
        .lines()
        .filter(|l| {
            let l = l.trim();
            (l.contains("error") || l.contains("Error") || l.contains("FAILED"))
                && !l.starts_with("× error")
                && !l.starts_with("+")
                || l.starts_with("× error")
                    && l.len() > 9
                    && !l.contains("Script")
                    && !l.contains("To run")
                    && !l.contains("cd \"")
        })
        .take(15)
        .collect();
    Err(format!("{what} failed:\n  {}\n(all of it: {})", wanted.join("\n  "), log.display()))
}

/// Builds the packages of `workspace` that `system` asks for (and those of the workspace they
/// need) as conda packages for `platform`, in `stage`; returns the package files. What did
/// not change is not built again.
pub fn build_here(
    system_build: &[String],
    workspace: &Path,
    platform: &str,
    stage: &Path,
) -> Result<(Vec<PathBuf>, usize), String> {
    let user_manifest = std::fs::read_to_string(workspace.join("pixi.toml"))
        .map_err(|_| format!("no pixi.toml in {}", workspace.display()))?;
    let distro = distro_of(&user_manifest)
        .ok_or("pixi.toml: no RoboStack channel (robostack-<distro>) to build ROS packages with")?;
    let pins = build_pins(&user_manifest);
    let src = workspace.join("src");
    // Nothing to build: the environment goes as it is.
    if !src.is_dir() {
        return Ok((Vec::new(), 0));
    }
    let all = discover(&src)?;
    let order = closure(&all, system_build)?;
    if order.is_empty() {
        return Ok((Vec::new(), 0));
    }
    let names: BTreeSet<String> = order.iter().map(|p| p.name.clone()).collect();
    std::fs::create_dir_all(stage.join("manifests")).map_err(|e| format!("cannot create {}: {e}", stage.display()))?;
    let write = |path: &Path, text: &str| -> Result<(), String> {
        if std::fs::read_to_string(path).ok().as_deref() != Some(text) {
            std::fs::write(path, text).map_err(|e| format!("cannot write {}: {e}", path.display()))?;
        }
        Ok(())
    };
    write(&stage.join("pixi.toml"), &workspace_manifest(&distro))?;
    // What changed since the last build, and what depends on it: built again. The cache of
    // pixi does not see every file of a package.
    let hashes = stage.join("sources").join(platform);
    std::fs::create_dir_all(&hashes).map_err(|e| format!("cannot create {}: {e}", hashes.display()))?;
    let mut changed: BTreeSet<String> = BTreeSet::new();
    let mut now: BTreeMap<String, String> = BTreeMap::new();
    for p in &order {
        let dir = stage.join("manifests").join(&p.name);
        std::fs::create_dir_all(&dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
        let cross_to = (platform != here_platform()).then_some(platform);
        let text = manifest(p, &distro, &names, cross_to, &pins);
        write(&dir.join("pixi.toml"), &text)?;
        // The sources, and how they are built (pixi keeps files of its own next to it).
        let how =
            text.bytes().fold(0xcbf2_9ce4_8422_2325u64, |h, b| (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3));
        let h = format!("{}-{how:016x}", source_hash(&p.dir)?);
        if std::fs::read_to_string(hashes.join(&p.name)).ok().as_deref() != Some(h.as_str())
            || p.depends.iter().any(|d| changed.contains(d))
        {
            changed.insert(p.name.clone());
        }
        now.insert(p.name.clone(), h);
    }
    for name in &changed {
        for conda in conda_names(&distro, name) {
            for cache in ["artifacts-v0", "bld"] {
                let _ = std::fs::remove_dir_all(stage.join(".pixi").join(cache).join(&conda));
            }
        }
        let _ = std::fs::remove_file(hashes.join(name));
    }
    // A channel of their own: the environment of the robot asks for them as for any other.
    let channel = stage.join("channel");
    let out = channel.join(platform);
    let _ = std::fs::remove_dir_all(&out);
    std::fs::create_dir_all(&out).map_err(|e| format!("cannot create {}: {e}", out.display()))?;
    std::fs::create_dir_all(channel.join("noarch")).map_err(|e| format!("cannot create the channel: {e}"))?;
    let logs = stage.join("logs");
    std::fs::create_dir_all(&logs).map_err(|e| format!("cannot create {}: {e}", logs.display()))?;
    for p in &order {
        let mut command = std::process::Command::new("pixi");
        command
            .current_dir(stage)
            .arg("build")
            .arg("--path")
            .arg(stage.join("manifests").join(&p.name))
            .arg("--target-platform")
            .arg(platform)
            .arg("--output-dir")
            .arg(&out)
            // What is installed for the user of this computer (~/.local) or put in the path
            // of Python stays out of a build for the robot: its NumPy hid the one of the
            // build when cross compiling interfaces.
            .env("PYTHONNOUSERSITE", "1")
            .env_remove("PYTHONPATH");
        let log = logs.join(format!("{}-{platform}.log", p.name));
        tool(&mut command, &log, std::time::Duration::from_secs(4 * 3600), &format!("building {}", p.name))?;
        let _ = std::fs::write(hashes.join(&p.name), &now[&p.name]);
    }
    let mut index = std::process::Command::new("pixi");
    index.args(["exec", "rattler-index", "fs"]).arg(&channel);
    tool(&mut index, &logs.join("index.log"), std::time::Duration::from_secs(600), "indexing the packages")?;
    let mut files: Vec<PathBuf> = std::fs::read_dir(&out)
        .map_err(|e| format!("cannot read {}: {e}", out.display()))?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().is_some_and(|e| e == "conda"))
        .collect();
    files.sort();
    Ok((files, changed.len()))
}

/// The Rust target that names a pixi platform in the releases of pixi-unpack.
pub fn unpacker_name(platform: &str) -> Option<&'static str> {
    match platform {
        "linux-64" => Some("pixi-unpack-x86_64-unknown-linux-musl"),
        "linux-aarch64" => Some("pixi-unpack-aarch64-unknown-linux-musl"),
        _ => None,
    }
}

/// pixi-unpack for the machine, of the version of pixi-pack here: fetched once and kept.
pub fn unpacker(platform: &str, cache: &Path) -> Result<PathBuf, String> {
    let name = unpacker_name(platform).ok_or_else(|| format!("no pixi-unpack for {platform}"))?;
    let version = std::process::Command::new("pixi-pack")
        .arg("--version")
        .output()
        .ok()
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .and_then(|v| v.split_whitespace().last().map(str::to_string))
        .ok_or("pixi-pack is not installed here: pixi global install pixi-pack")?;
    let file = cache.join(format!("{name}-{version}"));
    if file.is_file() {
        return Ok(file);
    }
    std::fs::create_dir_all(cache).map_err(|e| format!("cannot create {}: {e}", cache.display()))?;
    let url = format!("https://github.com/Quantco/pixi-pack/releases/download/v{version}/{name}");
    let partial = cache.join(format!("{name}-{version}.partial"));
    let mut curl = std::process::Command::new("curl");
    curl.args(["--fail", "--silent", "--show-error", "--location", "--max-time", "300", "--output"])
        .arg(&partial)
        .arg(&url);
    let out = super::remote::run(curl, "", std::time::Duration::from_secs(320))?;
    if !out.ok() {
        return Err(format!("cannot fetch {url}: {}", out.stderr.trim()));
    }
    use std::os::unix::fs::PermissionsExt;
    std::fs::set_permissions(&partial, std::fs::Permissions::from_mode(0o755)).map_err(|e| e.to_string())?;
    std::fs::rename(&partial, &file).map_err(|e| e.to_string())?;
    Ok(file)
}

/// The dependencies the user asked for in an environment (not what they bring), with the
/// version the lock file has: `pixi list --explicit`.
pub fn explicit_dependencies(
    workspace: &Path,
    environment: &str,
    platform: &str,
) -> Result<Vec<(String, String)>, String> {
    let mut command = std::process::Command::new("pixi");
    command.current_dir(workspace).args([
        "list",
        "--explicit",
        "--json",
        "--environment",
        environment,
        "--platform",
        platform,
    ]);
    let out = super::remote::run(command, "", std::time::Duration::from_secs(300))?;
    if !out.ok() {
        return Err(format!("pixi list of environment '{environment}' failed: {}", out.stderr.trim()));
    }
    Ok(parse_list(&out.stdout))
}

// Name and version of each object of the JSON pixi list prints (an array of flat objects).
fn parse_list(json: &str) -> Vec<(String, String)> {
    let field = |object: &str, key: &str| {
        let at = object.find(&format!("\"{key}\""))?;
        let rest = &object[at + key.len() + 2..];
        let rest = rest.trim_start().strip_prefix(':')?.trim_start().strip_prefix('"')?;
        Some(rest[..rest.find('"')?].to_string())
    };
    json.split('}')
        .filter_map(|object| {
            let kind = field(object, "kind");
            if kind.as_deref().is_some_and(|k| k != "conda") {
                return None;
            }
            Some((field(object, "name")?, field(object, "version")?))
        })
        .collect()
}

/// The pixi workspace the environment of the robot is packed from: the packages built here
/// (from their own channel) and what the user asked for, at the versions of their lock.
pub fn pack_manifest(
    distro: &str,
    platform: &str,
    channel: &Path,
    explicit: &[(String, String)],
    ours: &[String],
) -> String {
    // The channel of the packages built here, only when there are some.
    let local = if ours.is_empty() { String::new() } else { format!("\"file://{}\", ", channel.display()) };
    let mut out = format!(
        "# Written by crom deploy: the environment of the robot, with the packages built here.\n\
         [workspace]\n\
         name = \"crom-deploy-robot\"\n\
         channels = [{local}\"https://prefix.dev/robostack-{distro}\", \"conda-forge\"]\n\
         platforms = [\"{platform}\"]\n\
         \n\
         [dependencies]\n"
    );
    for (name, version) in explicit {
        if !ours.contains(name) {
            out.push_str(&format!("{name} = \"=={version}\"\n"));
        }
    }
    for name in ours {
        out.push_str(&format!("{name} = \"*\"\n"));
    }
    out
}
