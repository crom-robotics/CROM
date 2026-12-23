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

//! A release made on the machine: its environment installed there once for each lock file
//! (see [`super::environment`]), the sources sent, built there, and the release written.
//!
//! On the machine, under its root:
//!
//! ```text
//! envs/<id>/        an environment (env/ and activate.sh), shared by the releases built in it
//! channel/, pkgs/    the packages of the environments kept, as they came and unpacked
//! work/src          the sources as last sent; work/build, what colcon keeps between builds
//! releases/<N>/     src (hard links), install, env -> ../../envs/<id>, bin, units, release.txt
//! current           -> releases/<N>, what runs
//! ```

use super::doctor::shell_root;
use super::remote::{self, Output, Target};
use super::system::{Machine, System};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::Duration;

/// What `crom deploy` never sends: what is built, and what tools keep.
pub const EXCLUDED: &[&str] = &["/build/", "/install/", "/log/", ".pixi/", ".git/", "target/", "__pycache__/"];

/// The name of an environment: the lock file, the environment and the platform it is for.
/// A new lock file is a new environment; the same one is never sent twice.
pub fn environment_id(lock: &[u8], environment: &str, platform: &str) -> String {
    // FNV-1a: a name, not a protection.
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for byte in
        lock.iter().chain([0u8].iter()).chain(environment.as_bytes()).chain([0u8].iter()).chain(platform.as_bytes())
    {
        hash ^= u64::from(*byte);
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    format!("{environment}-{platform}-{hash:016x}")
}

/// The root as `rsync` writes it after `host:` (relative to the home of the user).
pub fn rsync_root(machine: &Machine) -> String {
    match machine.root.strip_prefix("~/") {
        Some(rest) => rest.to_string(),
        None => machine.root.clone(),
    }
}

/// `host:path` for rsync, with brackets around an IPv6 address.
pub fn rsync_destination(target: &Target, path: &str) -> String {
    let (user, host) = match target.destination.rsplit_once('@') {
        Some((u, h)) => (format!("{u}@"), h.to_string()),
        None => (String::new(), target.destination.clone()),
    };
    let host = if host.contains(':') { format!("[{host}]") } else { host };
    format!("{user}{host}:{path}")
}

/// What the machine said about itself before a release.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Before {
    /// The number of the new release.
    pub release: u32,
    /// The release that runs now, if any.
    pub current: Option<u32>,
    /// Whether that release came up well: only a good one is gone back to.
    pub current_good: bool,
    /// Whether the environment is already there.
    pub has_environment: bool,
    /// The pixi there (`pixi <version>`), if any.
    pub pixi: Option<String>,
    /// The packages its channel has, checked: lines of `sha256sum`.
    pub known: std::collections::HashSet<String>,
    /// Free space where the system lives, in bytes, once what failed deploys left is gone.
    pub free: Option<u64>,
}

/// Whether `need` bytes fit in `free` bytes there; if not, why.
pub fn room_for(need: u64, free: Option<u64>, machine: &str) -> Result<(), String> {
    let Some(free) = free else { return Ok(()) };
    if free >= need {
        return Ok(());
    }
    let gib = |b: u64| b as f64 / (1u64 << 30) as f64;
    Err(format!(
        "{machine} has {:.1} GiB free and the environment needs about {:.1} GiB: free space there \
         (crom keeps the environments of the current release and of the good one before it)",
        gib(free),
        gib(need)
    ))
}

/// Who deploys: this computer and this process (`<host> <pid>`), written in the lock.
pub fn deployer() -> String {
    format!("{} {}", crom_core::host::machine_label(None), std::process::id())
}

/// Whether a lock held by `owner` (`<host> <pid>`, as [`deployer`] says) is from a deploy
/// of this computer (`host`) that is no longer running: it died, killed, and left it.
pub fn stale_lock(owner: &str, host: &str, alive: impl Fn(u32) -> bool) -> bool {
    let mut words = owner.split_whitespace();
    match (words.next(), words.next().and_then(|p| p.parse::<u32>().ok()), words.next()) {
        (Some(h), Some(pid), None) => h == host && !alive(pid),
        _ => false,
    }
}

// The current release and the good one before it (what a failed release goes back to).
const KEPT: &str = r#"current=$(readlink "$root/current" 2>/dev/null | sed -n 's|^releases/\([0-9]*\)$|\1|p')
previous=""
for r in $(ls "$root/releases" | grep -E '^[0-9]+$' | sort -rn); do
  if [ -n "$current" ] && [ "$r" -lt "$current" ] && [ -e "$root/releases/$r/.good" ]; then previous=$r; break; fi
done
"#;

/// The script that takes the deploy lock (for `me`, see [`deployer`]) and says what is there.
pub fn prepare_script(machine: &Machine, environment: &str, me: &str) -> String {
    let me = me.replace(|c: char| !(c.is_ascii_alphanumeric() || " .-_".contains(c)), "_");
    format!(
        r#"set -e
root={root}
mkdir -p "$root/envs" "$root/releases" "$root/work/src" "$root/packs" "$root/tmp" "$root/tools"
# A long step of an earlier deploy that still runs (its link dropped): nothing is touched.
for job in "$root"/jobs/*; do
  [ -e "$job/pid" ] && [ ! -e "$job/exit" ] && {alive} "$(cat "$job/pid")" || continue
  echo "busy=yes"; echo "step=$(basename "$job")"; exit 0
done
# One deploy at a time, said by who holds it; a lock older than two hours is from a deploy
# that died.
if ! mkdir "$root/deploying" 2>/dev/null; then
  if [ -n "$(find "$root/deploying" -maxdepth 0 -mmin +120)" ]; then rm -rf "$root/deploying"; mkdir "$root/deploying"
  else echo "busy=yes"; echo "owner=$(cat "$root/deploying/owner" 2>/dev/null)"; exit 0; fi
fi
echo '{me}' > "$root/deploying/owner"
# What failed deploys left, with the lock in hand: nobody else uses it.
rm -rf "$root/tmp" && mkdir -p "$root/tmp"
for e in "$root"/envs/*; do [ -d "$e" ] && [ ! -e "$e/.complete" ] && rm -rf "$e"; done
# Environments take gigabytes, and a small robot has few: kept, those of the current
# release, of the good one before it (what a failed release goes back to) and of this deploy.
{kept}removed=no
for e in "$root"/envs/*; do
  [ -d "$e" ] || continue
  name=$(basename "$e"); used=no
  [ "$name" = '{environment}' ] && used=yes
  for r in $current $previous; do
    [ "$(readlink "$root/releases/$r/env")" = "../../envs/$name" ] && used=yes
  done
  [ $used = no ] && {{ rm -rf "$e"; removed=yes; }}
done
if [ $removed = yes ]; then
{prune}fi
echo "free=$(df -Pk "$root" | awk 'NR==2 {{print $4 * 1024}}')"
last=$(ls "$root/releases" | grep -E '^[0-9]+$' | sort -n | tail -1)
echo "release=$(( ${{last:-0}} + 1 ))"
current=$(readlink "$root/current" 2>/dev/null | sed -n 's|^releases/\([0-9]*\)$|\1|p')
echo "current=$current"
if [ -n "$current" ] && [ -e "$root/releases/$current/.good" ]; then echo current_good=yes; fi
if [ -e "$root/envs/{environment}/.complete" ]; then echo env=yes; else echo env=no; fi
echo "pixi=$("$root/tools/pixi" --version 2>/dev/null | head -n 1)"
[ -f "$root/channel/.sums" ] && sed 's/^/sum=/' "$root/channel/.sums"
exit 0
"#,
        root = shell_root(machine),
        alive = super::remote::JOB_ALIVE,
        kept = KEPT,
        prune = super::environment::PRUNE,
    )
}

/// The script that makes `need` bytes of room for environment `environment`: the
/// environment of the good release before the current one goes, if it is another one
/// (going back by hand then reaches only the current one; a failed release still goes back
/// to it), and what only it used. Says what went and the room there is.
pub fn make_room_script(machine: &Machine, environment: &str, need: u64) -> String {
    format!(
        r#"set -e
root={root}
mkdir -p "$root/tmp"
{kept}free() {{ df -Pk "$root" | awk 'NR==2 {{print $4 * 1024}}'; }}
if [ -n "$previous" ] && [ "$(free)" -lt {need} ]; then
  e=$(readlink "$root/releases/$previous/env" | sed 's|^\.\./\.\./envs/||')
  if [ -n "$e" ] && [ -d "$root/envs/$e" ] && [ "$e" != '{environment}' ] && [ "$(readlink "$root/releases/$current/env")" != "../../envs/$e" ]; then
    rm -rf "$root/envs/$e"; echo "dropped=$previous"
{prune}  fi
fi
echo "free=$(free)"
"#,
        root = shell_root(machine),
        kept = KEPT,
        prune = super::environment::PRUNE,
    )
}

/// What the prepare script said; `Err` when another deploy holds the machine.
pub fn parse_before(answer: &str) -> Result<Before, String> {
    let get = |k: &str| answer.lines().find_map(|l| l.strip_prefix(&format!("{k}="))).map(str::trim);
    if let (Some("yes"), Some(step)) = (get("busy"), get("step")) {
        return Err(format!(
            "a step of an earlier deploy still runs there ({step}): this one waits for it to end; try again in a while"
        ));
    }
    if get("busy") == Some("yes") {
        let by = match get("owner") {
            Some(o) if !o.is_empty() => {
                let mut w = o.split_whitespace();
                format!(", by {} (pid {})", w.next().unwrap_or("?"), w.next().unwrap_or("?"))
            }
            _ => String::new(),
        };
        return Err(format!(
            "another deploy is going on there{by} (or one died less than two hours ago: remove <root>/deploying)"
        ));
    }
    let release = get("release").and_then(|r| r.parse().ok()).ok_or("the machine did not say the next release")?;
    let current = get("current").and_then(|c| c.parse().ok());
    Ok(Before {
        release,
        current,
        current_good: get("current_good") == Some("yes"),
        has_environment: get("env") == Some("yes"),
        pixi: get("pixi").filter(|p| !p.is_empty()).map(str::to_string),
        known: answer.lines().filter_map(|l| l.strip_prefix("sum=")).map(str::to_string).collect(),
        free: get("free").and_then(|f| f.parse().ok()),
    })
}

// How work/ is built; a new way starts the build anew.
const LAYOUT: &str = "install-in-work";

/// The script that builds release `n` from `work/src` in environment `id`.
pub fn build_script(system: &System, machine: &Machine, n: u32, id: &str) -> String {
    let packages =
        if system.build.is_empty() { String::new() } else { format!(" --packages-up-to {}", system.build.join(" ")) };
    format!(
        r#"set -e
root={root}
release="$root/releases/{n}"
mkdir -p "$release"
ln -sfn "../../envs/{id}" "$release/env"
set +u
source "$release/env/activate.sh"
cd "$root/work"
# What was built in another environment (or by another way of building) keeps its paths:
# it builds anew.
if [ "$(cat build/.environment 2>/dev/null)" != "{id} {LAYOUT}" ]; then
  rm -rf build install && mkdir -p build && echo "{id} {LAYOUT}" > build/.environment
fi
# What runs on a robot: optimized, without its tests. It is always built in the same place,
# work/build and work/install (CMake keeps where it found each package), and the release
# gets a copy of what was installed.
if colcon build --base-paths src --build-base build --install-base install{packages} \
     --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release \
     --event-handlers console_direct- > "$release/build.log" 2>&1 \
   && [ -f install/setup.bash ]; then
  echo built=yes
else
  echo built=no
  tail -n 40 "$release/build.log"
  exit 0
fi
cp -a install "$release/install"
cp -al src "$release/src"
# Files that name the place they were installed in (setup scripts, the ament index) would
# follow the next build: in text, the place becomes the release's, as conda relocates.
work_install="$(cd install && pwd -P)"
release_install="$(cd "$release/install" && pwd -P)"
# Binaries name it only where their sources were (panic messages, debug information).
grep -rIlZ -F "$work_install" "$release/install" 2>/dev/null | xargs -0 -r sed -i "s|$work_install|$release_install|g"
"#,
        root = shell_root(machine)
    )
}

// Runs a local tool, saying what failed.
fn local(
    command: Command,
    limit: Duration,
    what: &str,
    on: &mut dyn FnMut(remote::Heard<'_>),
) -> Result<Output, String> {
    let out = remote::run_followed(command, "", limit, on)?;
    if out.timed_out {
        return Err(format!("{what}: no end after {} s", limit.as_secs()));
    }
    if !out.ok() {
        let tail: Vec<&str> = out.stderr.lines().rev().take(15).collect();
        let tail: Vec<&str> = tail.into_iter().rev().collect();
        return Err(format!("{what} failed:\n  {}", tail.join("\n  ")));
    }
    Ok(out)
}

/// Sends a file or a directory with rsync.
pub fn rsync(target: &Target, from: &[String], to: &str, extra: &[String], limit: Duration) -> Result<Output, String> {
    rsync_followed(target, from, to, extra, limit, &mut |_| {})
}

/// [`rsync`], telling `on` what it says while it runs.
pub fn rsync_followed(
    target: &Target,
    from: &[String],
    to: &str,
    extra: &[String],
    limit: Duration,
    on: &mut dyn FnMut(remote::Heard<'_>),
) -> Result<Output, String> {
    let mut command = Command::new("rsync");
    command.arg("-a").arg("-e").arg(target.rsync_shell()).args(extra).args(from).arg(rsync_destination(target, to));
    local(command, limit, "rsync", on).map_err(|e| {
        if e.contains("cannot run") {
            "rsync is not installed here: sudo apt install rsync".to_string()
        } else {
            e
        }
    })
}

/// The options that send the sources of a workspace: everything but what is built.
pub fn source_options() -> Vec<String> {
    let mut out = vec!["--delete".to_string(), "--delete-excluded".to_string(), "--copy-unsafe-links".to_string()];
    // A `.cromignore` says what of its directory is not sent, as a `.gitignore` does: a
    // repository with deploy workspaces inside says that they stay here.
    out.push("--filter=:- .cromignore".to_string());
    out.extend(EXCLUDED.iter().map(|e| format!("--exclude={e}")));
    out
}

/// What says how far a build on the machine is (see `remote::long_script`): the packages
/// built, and the one it began last.
pub fn built_script(n: u32) -> String {
    format!(
        "log=\"$root/releases/{n}/build.log\"\n\
         grep -c '^Finished <<<' \"$log\" 2>/dev/null\n\
         sed -n 's/^Starting >>> //p' \"$log\" 2>/dev/null | tail -n 1"
    )
}

/// The script that makes the configurations of a secured release on its machine, with the
/// certificates deploy brought, as `crom security enable` makes them for a member.
pub fn security_script(machine: &Machine, n: u32) -> String {
    format!(
        "set -e\nrelease={root}/releases/{n}\nchmod 700 \"$release/security\"\n\
         chmod 600 \"$release/security/machine.key\"\n\
         \"$release/bin/run\" crom security enable\n",
        root = super::doctor::shell_root(machine)
    )
}

/// What the release says about itself.
pub fn release_note(system: &System, machine: &Machine, n: u32, id: &str, workspace: &Path) -> String {
    let version = Command::new("git")
        .arg("-C")
        .arg(workspace)
        .args(["describe", "--always", "--dirty", "--tags"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .unwrap_or_else(|| "-".to_string());
    let from = crom_core::host::operator();
    let since = crom_shm::system_now_ns().div_euclid(1_000_000_000);
    format!(
        "release={n}\nsystem={}\nmachine={}\nenvironment={id}\nworkspace_version={version}\nfrom={from}\nmade_at={since}\n",
        system.name,
        machine.name,
    )
}

/// The lock of the environment of `system` for `machine` with the packages built here in
/// it: the packages from their own channel, what the user asked for at the versions of the
/// lock, and what the solver adds for them (environment `default`).
pub fn solve_with(
    system: &System,
    machine: &Machine,
    workspace: &Path,
    stage: &Path,
    packages: &[PathBuf],
    changed: bool,
) -> Result<String, String> {
    let user = std::fs::read_to_string(workspace.join("pixi.toml"))
        .map_err(|_| format!("no pixi.toml in {}", workspace.display()))?;
    let distro = super::packages::distro_of(&user).ok_or("pixi.toml: no RoboStack channel (robostack-<distro>)")?;
    let explicit = super::packages::explicit_dependencies(workspace, &system.environment, &machine.platform)?;
    // The packages asked for: `ros-<distro>-<name>-<version>-<build>.conda`.
    let ours: Vec<String> = packages
        .iter()
        .filter_map(|p| p.file_name()?.to_str()?.strip_suffix(".conda").map(str::to_string))
        .filter_map(|f| {
            let mut parts = f.rsplitn(3, '-');
            let (_build, _version, name) = (parts.next()?, parts.next()?, parts.next()?);
            name.starts_with(&format!("ros-{distro}-")).then(|| name.to_string())
        })
        .collect();
    let dir = stage.join("pack").join(&machine.platform);
    std::fs::create_dir_all(&dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
    let manifest = super::packages::pack_manifest(&distro, &machine.platform, &stage.join("channel"), &explicit, &ours);
    let path = dir.join("pixi.toml");
    // A package built again keeps its name (its version and build do not change with its
    // sources): solved again, the lock takes its new SHA-256.
    if changed || std::fs::read_to_string(&path).ok().as_deref() != Some(manifest.as_str()) {
        std::fs::write(&path, &manifest).map_err(|e| format!("cannot write {}: {e}", path.display()))?;
        let _ = std::fs::remove_file(dir.join("pixi.lock"));
    }
    let mut lock = Command::new("pixi");
    lock.arg("lock").arg("--manifest-path").arg(&path);
    local(lock, Duration::from_secs(1200), "solving the environment of the robot", &mut |_| {}).map_err(|e| {
        format!(
            "{e}\nwhat the packages built here need where they run does not fit with environment '{}'",
            system.environment
        )
    })?;
    std::fs::read_to_string(dir.join("pixi.lock")).map_err(|e| format!("no lock for the robot: {e}"))
}

/// The script that makes release `n` of what was built here: its environment, and the
/// sources (parameters and maps are read from them).
pub fn prebuilt_script(machine: &Machine, n: u32, id: &str) -> String {
    format!(
        r#"set -e
root={root}
release="$root/releases/{n}"
mkdir -p "$release"
ln -sfn "../../envs/{id}" "$release/env"
cp -al "$root/work/src" "$release/src"
echo built=yes
"#,
        root = shell_root(machine)
    )
}

/// Who holds the lock, when the prepare script found it taken.
pub fn busy_owner(answer: &str) -> Option<String> {
    let busy = answer.lines().any(|l| l.trim() == "busy=yes");
    let owner = answer.lines().find_map(|l| l.strip_prefix("owner=")).map(str::trim).filter(|o| !o.is_empty());
    if busy {
        owner.map(str::to_string)
    } else {
        None
    }
}
