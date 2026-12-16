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

//! A release made on the machine: the environment packed here and unpacked there once for
//! each lock file, the sources sent, built there, and the release written.
//!
//! On the machine, under its root:
//!
//! ```text
//! envs/<id>/        an environment (env/ and activate.sh), shared by the releases built in it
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
    /// Whether pixi-unpack is there (for environments packed with packages built here).
    pub has_unpacker: bool,
    /// Free space where the system lives, in bytes, once what failed deploys left is gone.
    pub free: Option<u64>,
    /// The good release before the current one whose environment went to make room.
    pub dropped: Option<u32>,
}

/// How much room unpacking an environment takes, for each byte of its pack: measured on a
/// Raspberry Pi (a pack of 0.7 GB: 2.5 GB of cache and 3.4 GB of environment at once).
pub const UNPACK_ROOM: u64 = 9;

/// Whether an environment packed in `pack` bytes fits in `free` bytes there; if not, why.
pub fn room_for(pack: u64, free: Option<u64>, machine: &str) -> Result<(), String> {
    let Some(free) = free else { return Ok(()) };
    let need = pack.saturating_mul(UNPACK_ROOM);
    if free >= need {
        return Ok(());
    }
    let gib = |b: u64| b as f64 / (1u64 << 30) as f64;
    Err(format!(
        "{machine} has {:.1} GiB free and the environment needs about {:.1} GiB to unpack: free space there \
         (crom keeps the environments of the current release and of the good one before it)",
        gib(free),
        gib(need)
    ))
}

/// Who deploys: this computer and this process (`<host> <pid>`), written in the lock.
pub fn deployer() -> String {
    let host = std::fs::read_to_string("/proc/sys/kernel/hostname").unwrap_or_default();
    let host = host.trim();
    format!("{} {}", if host.is_empty() { "unknown" } else { host }, std::process::id())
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

/// The script that takes the deploy lock (for `me`, see [`deployer`]) and says what is there.
/// `need` is the room the environment takes to unpack, if it is not there yet: to make it,
/// the environment of the good release before the current one goes (going back by hand
/// then reaches only the current one; a failed release still goes back to it).
pub fn prepare_script(machine: &Machine, environment: &str, me: &str, need: u64) -> String {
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
current=$(readlink "$root/current" 2>/dev/null | sed -n 's|^releases/\([0-9]*\)$|\1|p')
previous=""
for r in $(ls "$root/releases" | grep -E '^[0-9]+$' | sort -rn); do
  if [ -n "$current" ] && [ "$r" -lt "$current" ] && [ -e "$root/releases/$r/.good" ]; then previous=$r; break; fi
done
for e in "$root"/envs/*; do
  [ -d "$e" ] || continue
  name=$(basename "$e"); used=no
  [ "$name" = '{environment}' ] && used=yes
  for r in $current $previous; do
    [ "$(readlink "$root/releases/$r/env")" = "../../envs/$name" ] && used=yes
  done
  [ $used = no ] && rm -rf "$e"
done
free() {{ df -Pk "$root" | awk 'NR==2 {{print $4 * 1024}}'; }}
if [ -n "$previous" ] && [ ! -e "$root/envs/{environment}/.complete" ] && [ "$(free)" -lt {need} ]; then
  e=$(readlink "$root/releases/$previous/env" | sed 's|^\.\./\.\./envs/||')
  if [ -n "$e" ] && [ -d "$root/envs/$e" ] && [ "$e" != '{environment}' ] && [ "$(readlink "$root/releases/$current/env")" != "../../envs/$e" ]; then
    rm -rf "$root/envs/$e"; echo "dropped=$previous"
  fi
fi
echo "free=$(free)"
last=$(ls "$root/releases" | grep -E '^[0-9]+$' | sort -n | tail -1)
echo "release=$(( ${{last:-0}} + 1 ))"
current=$(readlink "$root/current" 2>/dev/null | sed -n 's|^releases/\([0-9]*\)$|\1|p')
echo "current=$current"
if [ -n "$current" ] && [ -e "$root/releases/$current/.good" ]; then echo current_good=yes; fi
if [ -e "$root/envs/{environment}/.complete" ]; then echo env=yes; else echo env=no; fi
if [ -x "$root/tools/pixi-unpack" ]; then echo unpacker=yes; else echo unpacker=no; fi
"#,
        root = shell_root(machine),
        alive = super::remote::JOB_ALIVE,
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
        has_unpacker: get("unpacker") == Some("yes"),
        free: get("free").and_then(|f| f.parse().ok()),
        dropped: get("dropped").and_then(|d| d.parse().ok()),
    })
}

/// The script that unpacks an environment sent to `packs/<id>.sh`, in its final place
/// (its paths are written into it), and marks it complete at the end.
pub fn unpack_script(machine: &Machine, id: &str, sha256: Option<&str>) -> String {
    format!(
        r#"set -e
root={root}
rm -rf "$root/envs/{id}"
{check}
# Failed half way: nothing of it stays to fill the disk.
trap 'rm -rf "$root/envs/{id}" "$root/tmp"; mkdir -p "$root/tmp"' ERR
# Gently: the robot, and the release that runs on it, keep answering meanwhile.
gentle="nice -n 19"; command -v ionice >/dev/null && gentle="$gentle ionice -c3"
TMPDIR="$root/tmp" $gentle bash "$root/packs/{id}.sh" -o "$root/envs/{id}" -q
rm -f "$root/packs/{id}.sh"
rm -rf "$root/tmp" && mkdir -p "$root/tmp"
source "$root/envs/{id}/activate.sh"
for tool in colcon cmake; do
  command -v $tool >/dev/null || {{ echo "missing=$tool"; exit 3; }}
done
touch "$root/envs/{id}/.complete"
"#,
        root = shell_root(machine),
        check = pack_check(sha256, &format!("$root/packs/{id}.sh")),
    )
}

// The environment is the one that was sent (D-114): its SHA-256, computed where it was packed,
// checked before it is unpacked, with the tool of the system.
fn pack_check(sha256: Option<&str>, pack: &str) -> String {
    match sha256 {
        None => String::new(),
        Some(hash) => format!(
            "if command -v sha256sum >/dev/null && ! echo \"{hash}  {pack}\" | sha256sum -c --quiet --strict >/dev/null 2>&1; then\n  \
             echo \"the environment that came is not the one that was sent: not unpacked\" >&2; exit 4\nfi\n"
        ),
    }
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
fn local(command: Command, limit: Duration, what: &str) -> Result<Output, String> {
    let out = remote::run(command, "", limit)?;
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

/// Packs the environment of `system` for `machine`, once for each lock file; the pack is
/// kept in `cache`. Returns its id and file.
pub fn pack(
    system: &System,
    machine: &Machine,
    workspace: &Path,
    cache: &Path,
) -> Result<(String, PathBuf, bool), String> {
    let lock_path = workspace.join("pixi.lock");
    let lock = std::fs::read(&lock_path).map_err(|_| {
        format!(
            "no pixi.lock in {}: the robot gets the environment of the lock file (run `pixi lock`)",
            workspace.display()
        )
    })?;
    let id = environment_id(&lock, &system.environment, &machine.platform);
    let file = cache.join(format!("{id}.sh"));
    if file.is_file() {
        return Ok((id, file, false));
    }
    std::fs::create_dir_all(cache).map_err(|e| format!("cannot create {}: {e}", cache.display()))?;
    // pixi-pack ends the name of an executable pack with .sh whatever it is told.
    let partial = cache.join(format!("{id}.partial.sh"));
    let mut command = Command::new("pixi-pack");
    command
        .arg("--environment")
        .arg(&system.environment)
        .arg("--platform")
        .arg(&machine.platform)
        .arg("--create-executable")
        .arg("--output-file")
        .arg(&partial)
        .arg("--use-cache")
        .arg(cache.join("packages"))
        .arg(workspace);
    local(command, Duration::from_secs(3600), "pixi-pack").map_err(|e| {
        if e.contains("cannot run") {
            "pixi-pack is not installed here: pixi global install pixi-pack".to_string()
        } else {
            e
        }
    })?;
    std::fs::rename(&partial, &file).map_err(|e| format!("cannot keep the pack: {e}"))?;
    Ok((id, file, true))
}

/// Sends a file or a directory with rsync.
pub fn rsync(target: &Target, from: &[String], to: &str, extra: &[String], limit: Duration) -> Result<Output, String> {
    let mut command = Command::new("rsync");
    command.arg("-a").arg("-e").arg(target.rsync_shell()).args(extra).args(from).arg(rsync_destination(target, to));
    local(command, limit, "rsync").map_err(|e| {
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
    let from = std::env::var("USER").unwrap_or_default();
    let host = std::fs::read_to_string("/proc/sys/kernel/hostname").unwrap_or_default();
    let since =
        std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or_default();
    format!(
        "release={n}\nsystem={}\nmachine={}\nenvironment={id}\nworkspace_version={version}\nfrom={from}@{}\nmade_at={since}\n",
        system.name,
        machine.name,
        host.trim()
    )
}

/// Packs the environment of `system` for `machine` with the packages built here in it: the
/// packages from their own channel, what the user asked for at the versions of the lock,
/// and what the solver adds for them. A plain tar, always at the same place on the
/// machine: rsync sends only what changed from the last one.
pub fn pack_with(
    system: &System,
    machine: &Machine,
    workspace: &Path,
    stage: &Path,
    packages: &[PathBuf],
    changed: bool,
) -> Result<(String, PathBuf, bool), String> {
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
    if changed || std::fs::read_to_string(&path).ok().as_deref() != Some(manifest.as_str()) {
        std::fs::write(&path, &manifest).map_err(|e| format!("cannot write {}: {e}", path.display()))?;
        let _ = std::fs::remove_file(dir.join("pixi.lock"));
    }
    let mut lock = Command::new("pixi");
    lock.arg("lock").arg("--manifest-path").arg(&path);
    local(lock, Duration::from_secs(1200), "solving the environment of the robot").map_err(|e| {
        format!(
            "{e}\nwhat the packages built here need where they run does not fit with environment '{}'",
            system.environment
        )
    })?;
    let bytes = std::fs::read(dir.join("pixi.lock")).map_err(|e| format!("no lock for the robot: {e}"))?;
    let id = environment_id(&bytes, "here", &machine.platform);
    let cache = workspace.join("build/crom_deploy/packs");
    let file = cache.join(format!("{id}.tar"));
    if file.is_file() {
        return Ok((id, file, false));
    }
    std::fs::create_dir_all(&cache).map_err(|e| format!("cannot create {}: {e}", cache.display()))?;
    // A package built again keeps its name (its version and build do not change with its
    // sources): the copy pixi-pack keeps of the last one would be packed instead.
    for p in packages {
        if let Some(name) = p.file_name() {
            for subdir in [machine.platform.as_str(), "noarch"] {
                let _ = std::fs::remove_file(cache.join("packages").join(subdir).join(name));
            }
        }
    }
    let partial = cache.join(format!("{id}.partial.tar"));
    let mut command = Command::new("pixi-pack");
    command
        .arg("--platform")
        .arg(&machine.platform)
        .arg("--output-file")
        .arg(&partial)
        .arg("--use-cache")
        .arg(cache.join("packages"))
        .arg(&dir);
    local(command, Duration::from_secs(3600), "pixi-pack")?;
    std::fs::rename(&partial, &file).map_err(|e| format!("cannot keep the pack: {e}"))?;
    Ok((id, file, true))
}

/// The script that unpacks a plain pack (`packs/environment.tar`) with pixi-unpack.
pub fn unpack_tar_script(machine: &Machine, id: &str, sha256: Option<&str>) -> String {
    format!(
        r#"set -e
root={root}
rm -rf "$root/envs/{id}"
{check}
# Failed half way: nothing of it stays to fill the disk.
trap 'rm -rf "$root/envs/{id}" "$root/tmp"; mkdir -p "$root/tmp"' ERR
# Gently: the robot, and the release that runs on it, keep answering meanwhile.
gentle="nice -n 19"; command -v ionice >/dev/null && gentle="$gentle ionice -c3"
TMPDIR="$root/tmp" $gentle "$root/tools/pixi-unpack" -o "$root/envs/{id}" -q "$root/packs/environment.tar"
touch "$root/envs/{id}/.complete"
rm -rf "$root/tmp" && mkdir -p "$root/tmp"
"#,
        root = shell_root(machine),
        check = pack_check(sha256, "$root/packs/environment.tar"),
    )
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
