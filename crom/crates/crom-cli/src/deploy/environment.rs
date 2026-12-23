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

//! The environment of a machine (D-141): a lock and the files of its packages. The files
//! are gathered here once, sent to a channel the machine keeps (only what it does not have
//! travels), checked there, and installed by `pixi` with a cache the machine keeps too:
//! what it already had is linked, only what is new is unpacked.
//!
//! On the machine, under its root:
//!
//! ```text
//! channel/<subdir>/<file>   the packages of the environments kept; .sums, those checked
//! pkgs/                     the cache of pixi: the packages unpacked
//! envs/<id>/                pixi.toml, pixi.lock, .pixi/envs/default, env -> it, activate.sh
//! tools/pixi                pixi, of the version here
//! ```

use super::doctor::shell_root;
use super::far::{Far, Tell, Unit};
use super::remote::Heard;
use super::system::Machine;
use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::Duration;

/// Where the packages are in the lock sent: the machine writes its channel there.
pub const CHANNEL: &str = "file:///__CROM_CHANNEL__";

/// The file of a package, as the lock says it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Archive {
    /// Where it comes from.
    pub url: String,
    /// Its subdirectory (`linux-64`, `noarch`...).
    pub subdir: String,
    /// Its name.
    pub file: String,
    /// Its SHA-256, in hexadecimal.
    pub sha256: String,
    /// Its size in bytes, when the lock says it.
    pub size: Option<u64>,
}

impl Archive {
    /// Its path in a channel: `<subdir>/<file>`.
    pub fn path(&self) -> String {
        format!("{}/{}", self.subdir, self.file)
    }

    /// The file it is, for one of a channel on this computer: pixi writes those as a path,
    /// as it is; a URL has its `%xx`.
    fn local(&self) -> Option<PathBuf> {
        match self.url.strip_prefix("file://") {
            Some(path) => Some(PathBuf::from(unescape(path))),
            None => self.url.starts_with('/').then(|| PathBuf::from(&self.url)),
        }
    }

    /// Its line in a `sha256sum` list.
    pub fn sum(&self) -> String {
        format!("{}  {}", self.sha256, self.path())
    }
}

/// The environment a machine installs: its lock and the files of its packages.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Environment {
    /// The lock: one environment (`default`), one platform, its packages in [`CHANNEL`].
    pub lock: String,
    /// The files of its packages.
    pub archives: Vec<Archive>,
}

impl Environment {
    /// The `sha256sum` list of its files.
    pub fn sums(&self) -> String {
        self.archives.iter().map(|a| a.sum() + "\n").collect()
    }

    /// The bytes its files take.
    pub fn bytes(&self) -> u64 {
        self.archives.iter().filter_map(|a| a.size).sum()
    }

    /// The bytes of its files a machine that checked `known` (lines of `.sums`) lacks.
    pub fn new_bytes(&self, known: &HashSet<String>) -> u64 {
        self.archives.iter().filter(|a| !known.contains(&a.sum())).filter_map(|a| a.size).sum()
    }
}

/// The room an environment takes on its machine: what comes new is kept as it came and
/// unpacked into the cache (about four times it), and what pixi copies instead of linking
/// is a part of the whole (measured: a third).
pub fn room(new_bytes: u64, all_bytes: u64) -> u64 {
    new_bytes.saturating_mul(6).saturating_add(all_bytes / 2)
}

/// The manifest the machine installs the lock with: the lock says everything.
pub fn manifest(platform: &str) -> String {
    format!("[workspace]\nname = \"crom-deploy\"\nchannels = []\nplatforms = [\"{platform}\"]\n")
}

/// The environment `environment` of `lock` for `platform`, as its machine installs it.
pub fn of_lock(lock: &str, environment: &str, platform: &str) -> Result<Environment, String> {
    use crate::pixi_lock;
    let version = pixi_lock::version(lock).ok_or("pixi.lock: no version")?;
    if !(6..=7).contains(&version) {
        return Err(format!("pixi.lock is of version {version}: crom deploy reads versions 6 and 7"));
    }
    let wanted = pixi_lock::wanted(lock, environment, platform)?;
    let pypi: Vec<&str> = wanted.iter().filter(|(_, p)| *p).map(|(u, _)| u.rsplit('/').next().unwrap_or(u)).collect();
    if !pypi.is_empty() {
        return Err(format!(
            "environment '{environment}' has PyPI packages ({}): crom deploy sends conda packages only; take them \
             from conda-forge",
            pypi.join(", ")
        ));
    }
    let entries = pixi_lock::entries(lock);
    let mut archives: Vec<Archive> = Vec::new();
    let mut body = String::new();
    for (url, _) in &wanted {
        let entry = entries
            .iter()
            .find(|e| e.url == *url && !e.pypi)
            .ok_or_else(|| format!("pixi.lock does not describe {url}"))?;
        let archive = archive(url, entry)?;
        if let Some(same) = archives.iter().find(|a| a.path() == archive.path()) {
            if same.sha256 != archive.sha256 {
                return Err(format!(
                    "{} comes from two places with different contents ({} and {url})",
                    archive.file, same.url
                ));
            }
            continue;
        }
        body.push_str(&format!("- conda: {CHANNEL}/{}\n", archive.path()));
        for line in &entry.lines {
            body.push_str(line);
            body.push('\n');
        }
        if entry.get("subdir").is_none() {
            // Out of a channel the lock does not see the subdirectory in the URL.
            body.push_str(&format!("  subdir: {}\n", archive.subdir));
        }
        archives.push(archive);
    }
    let mut out = format!("version: {version}\n");
    let block = pixi_lock::platform_block(lock, platform);
    if !block.is_empty() {
        out.push_str("platforms:\n");
        for line in block {
            out.push_str(&line);
            out.push('\n');
        }
    }
    out.push_str(&format!(
        "environments:\n  default:\n    channels:\n    - url: {CHANNEL}/\n    packages:\n      {platform}:\n"
    ));
    for a in &archives {
        out.push_str(&format!("      - conda: {CHANNEL}/{}\n", a.path()));
    }
    out.push_str("packages:\n");
    out.push_str(&body);
    Ok(Environment { lock: out, archives })
}

// The file of a package from its URL and what the lock says of it.
fn archive(url: &str, entry: &crate::pixi_lock::Entry) -> Result<Archive, String> {
    let built = url.ends_with(".conda") || url.ends_with(".tar.bz2");
    let known = ["https://", "http://", "file://"].iter().any(|s| url.starts_with(s));
    if !known && !(url.starts_with('/') && built) {
        return Err(format!(
            "'{url}' is built from its sources by pixi: crom deploy sends built packages (`build:` in the system \
             builds the packages of the workspace)"
        ));
    }
    let mut parts = url.rsplit('/');
    let (Some(file), Some(subdir)) = (parts.next(), parts.next()) else {
        return Err(format!("'{url}' does not name a package file"));
    };
    let plain = |s: &str| !s.is_empty() && !s.starts_with('.') && s.chars().all(|c| c.is_ascii_graphic() && c != '/');
    if !plain(file) || !plain(subdir) || !built {
        return Err(format!("'{url}' does not name a package file"));
    }
    let sha256 = entry
        .get("sha256")
        .filter(|s| s.len() == 64 && s.chars().all(|c| c.is_ascii_hexdigit()))
        .ok_or_else(|| format!("pixi.lock gives no SHA-256 for {url}: what is sent could not be checked"))?;
    Ok(Archive {
        url: url.to_string(),
        subdir: subdir.to_string(),
        file: file.to_string(),
        sha256: sha256.to_ascii_lowercase(),
        size: entry.get("size").and_then(|s| s.parse().ok()),
    })
}

/// Brings the files of `archives` to `cache` (`<subdir>/<file>`), each checked against its
/// SHA-256; what was checked before (`.sums`) is not brought again. How many were brought.
/// `tell` is told how far it is, by bytes.
pub fn gather(archives: &[Archive], cache: &Path, tell: Tell<'_>) -> Result<usize, String> {
    std::fs::create_dir_all(cache).map_err(|e| format!("cannot create {}: {e}", cache.display()))?;
    let sums = cache.join(".sums");
    let mut known: Vec<String> = std::fs::read_to_string(&sums).unwrap_or_default().lines().map(String::from).collect();
    let here = |a: &Archive| {
        let size = std::fs::metadata(cache.join(a.path())).map(|m| m.len()).ok();
        known.contains(&a.sum()) && size.is_some() && (a.size.is_none() || a.size == size)
    };
    let missing: Vec<&Archive> = archives.iter().filter(|a| !here(a)).collect();
    if missing.is_empty() {
        return Ok(0);
    }
    let partial = |a: &Archive| cache.join(format!("{}.partial", a.path()));
    let mut downloads: Vec<&Archive> = Vec::new();
    for a in &missing {
        let dir = cache.join(&a.subdir);
        std::fs::create_dir_all(&dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
        match a.local() {
            Some(from) => {
                std::fs::copy(&from, partial(a)).map_err(|e| format!("cannot copy {}: {e}", from.display()))?;
            }
            None => downloads.push(a),
        }
    }
    // Known when the lock gives the size of all of them.
    let total = missing.iter().map(|a| a.size).sum::<Option<u64>>();
    let mut far = |what: &str, heard: bool| {
        let done = missing.iter().filter_map(|a| std::fs::metadata(partial(a)).ok()).map(|m| m.len()).sum();
        tell(Far { done, total, unit: Unit::Bytes, what, heard });
    };
    download(&downloads, &partial, cache, &mut |heard| far("downloading", heard.any))?;
    far("checking", true);
    for a in &missing {
        let file = partial(a);
        let sha = crom::release::hash_file(&file).map_err(|e| format!("cannot read {}: {e}", file.display()))?;
        if sha != a.sha256 {
            let _ = std::fs::remove_file(&file);
            return Err(format!("{}: what came is not what pixi.lock says (its SHA-256): not used", a.url));
        }
        std::fs::rename(&file, cache.join(a.path())).map_err(|e| format!("cannot keep {}: {e}", a.file))?;
        known.retain(|line| line.split_once("  ").map(|(_, p)| p) != Some(a.path().as_str()));
        known.push(a.sum());
    }
    let text: String = known.iter().map(|l| format!("{l}\n")).collect();
    let writing = cache.join(".sums.writing");
    std::fs::write(&writing, text).and_then(|_| std::fs::rename(&writing, &sums)).map_err(|e| e.to_string())?;
    Ok(missing.len())
}

// `%xx` of a file URL, as bytes.
fn unescape(path: &str) -> String {
    let bytes = path.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        let hex = |b: u8| (b as char).to_digit(16);
        match (bytes[i], bytes.get(i + 1).and_then(|b| hex(*b)), bytes.get(i + 2).and_then(|b| hex(*b))) {
            (b'%', Some(h), Some(l)) => {
                out.push((h * 16 + l) as u8);
                i += 3;
            }
            (b, _, _) => {
                out.push(b);
                i += 1;
            }
        }
    }
    String::from_utf8_lossy(&out).into_owned()
}

// Downloads with curl, several at once.
fn download(
    archives: &[&Archive],
    partial: &dyn Fn(&Archive) -> PathBuf,
    cache: &Path,
    on: &mut dyn FnMut(Heard<'_>),
) -> Result<(), String> {
    if archives.is_empty() {
        return Ok(());
    }
    let quote = |s: &str| s.replace('\\', "\\\\").replace('"', "\\\"");
    let mut config = String::new();
    for a in archives {
        config.push_str(&format!(
            "url = \"{}\"\noutput = \"{}\"\n",
            quote(&a.url),
            quote(&partial(a).to_string_lossy())
        ));
    }
    let list = cache.join(".fetch");
    std::fs::write(&list, config).map_err(|e| format!("cannot write {}: {e}", list.display()))?;
    let mut curl = Command::new("curl");
    curl.args(["--fail", "--silent", "--show-error", "--location", "--retry", "2", "--max-time", "1800"])
        .args(["--parallel", "--parallel-max", "8", "--config"])
        .arg(&list);
    let out = super::remote::run_followed(curl, "", Duration::from_secs(3 * 3600), on).map_err(|e| {
        if e.contains("cannot run") {
            "curl is not installed here: sudo apt install curl".to_string()
        } else {
            e
        }
    })?;
    let _ = std::fs::remove_file(&list);
    if !out.ok() {
        return Err(format!("cannot download the packages of the environment: {}", out.stderr.trim()));
    }
    Ok(())
}

/// Writes what goes to the machine with the environment in `dir`: its lock, its manifest,
/// the `sha256sum` list of its files and the list rsync sends (`files`). The SHA-256 of
/// the lock and of the list, which the machine checks.
pub fn stage(env: &Environment, platform: &str, dir: &Path) -> Result<(String, String), String> {
    let _ = std::fs::remove_dir_all(dir);
    std::fs::create_dir_all(dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
    let files: String = env.archives.iter().map(|a| a.path() + "\n").collect();
    for (name, text) in [
        ("pixi.lock", env.lock.clone()),
        ("pixi.toml", manifest(platform)),
        ("SHA256SUMS", env.sums()),
        ("files", files),
    ] {
        std::fs::write(dir.join(name), text).map_err(|e| format!("cannot write {name}: {e}"))?;
    }
    let hash = |name: &str| crom::release::hash_file(&dir.join(name)).map_err(|e| format!("cannot read {name}: {e}"));
    Ok((hash("pixi.lock")?, hash("SHA256SUMS")?))
}

/// The pixi of this computer: `pixi <version>`.
pub fn pixi_version() -> Result<String, String> {
    let out = Command::new("pixi")
        .arg("--version")
        .output()
        .map_err(|_| "pixi is not installed here: https://pixi.sh".to_string())?;
    let line = String::from_utf8_lossy(&out.stdout).lines().next().unwrap_or_default().trim().to_string();
    match line.split_whitespace().nth(1) {
        Some(_) if out.status.success() => Ok(line),
        _ => Err("pixi --version said nothing".to_string()),
    }
}

/// The Rust target that names a platform in the releases of pixi.
pub fn pixi_target(platform: &str) -> Option<&'static str> {
    match platform {
        "linux-64" => Some("x86_64-unknown-linux-musl"),
        "linux-aarch64" => Some("aarch64-unknown-linux-musl"),
        _ => None,
    }
}

/// pixi for a machine of `platform`, of the version here (`version` as [`pixi_version`]
/// says it): this computer's own when the platform is the same; else the one of its
/// release, checked against its SHA-256, fetched once and kept in `cache`.
pub fn pixi_for(platform: &str, version: &str, cache: &Path) -> Result<PathBuf, String> {
    if platform == super::packages::here_platform() {
        let path = std::env::var_os("PATH").unwrap_or_default();
        return std::env::split_paths(&path)
            .map(|d| d.join("pixi"))
            .find(|p| p.is_file())
            .ok_or_else(|| "pixi is not installed here: https://pixi.sh".to_string());
    }
    let target = pixi_target(platform).ok_or_else(|| format!("no pixi for {platform}"))?;
    let number = version.split_whitespace().nth(1).unwrap_or(version);
    let file = cache.join(format!("pixi-{target}-{number}"));
    if file.is_file() {
        return Ok(file);
    }
    std::fs::create_dir_all(cache).map_err(|e| format!("cannot create {}: {e}", cache.display()))?;
    let url = format!("https://github.com/prefix-dev/pixi/releases/download/v{number}/pixi-{target}.tar.gz");
    let tar = cache.join(format!("pixi-{target}-{number}.tar.gz"));
    let fetch = |url: &str, to: &Path| -> Result<(), String> {
        let mut curl = Command::new("curl");
        curl.args(["--fail", "--silent", "--show-error", "--location", "--max-time", "300", "--output"])
            .arg(to)
            .arg(url);
        let out = super::remote::run(curl, "", Duration::from_secs(320))?;
        if out.ok() {
            Ok(())
        } else {
            Err(format!("cannot fetch {url}: {}", out.stderr.trim()))
        }
    };
    fetch(&url, &tar)?;
    let sum = cache.join(format!("pixi-{target}-{number}.sha256"));
    fetch(&format!("{url}.sha256"), &sum)?;
    let expected = std::fs::read_to_string(&sum).unwrap_or_default();
    let expected = expected.split_whitespace().next().unwrap_or_default().to_ascii_lowercase();
    let got = crom::release::hash_file(&tar).map_err(|e| e.to_string())?;
    let _ = std::fs::remove_file(&sum);
    if got != expected {
        let _ = std::fs::remove_file(&tar);
        return Err(format!("{url}: what came is not what its release says (its SHA-256): not used"));
    }
    let dir = cache.join(format!("pixi-{target}-{number}.d"));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    let mut untar = Command::new("tar");
    untar.arg("-xzf").arg(&tar).arg("-C").arg(&dir);
    let out = super::remote::run(untar, "", Duration::from_secs(120))?;
    let _ = std::fs::remove_file(&tar);
    if !out.ok() || !dir.join("pixi").is_file() {
        return Err(format!("{url}: no pixi in it"));
    }
    std::fs::rename(dir.join("pixi"), &file).map_err(|e| e.to_string())?;
    let _ = std::fs::remove_dir_all(&dir);
    Ok(file)
}

/// What removes from the channel and the cache of the machine the packages no environment
/// there uses (`$root` set, `$root/tmp` there).
pub const PRUNE: &str = r#"export LC_ALL=C
: > "$root/tmp/keep"
for l in "$root"/envs/*/pixi.lock; do [ -f "$l" ] && sed -n 's|^- conda: file://.*/channel/||p' "$l" >> "$root/tmp/keep"; done
sort -u -o "$root/tmp/keep" "$root/tmp/keep"
if [ -d "$root/channel" ]; then
  (cd "$root/channel" && find . -mindepth 2 -type f | sed 's|^\./||' | sort | comm -23 - "$root/tmp/keep" | while read -r f; do rm -f "./$f"; done)
  touch "$root/channel/.sums"
  awk 'NR == FNR { k[$1] = 1; next } ($2 in k)' "$root/tmp/keep" "$root/channel/.sums" > "$root/tmp/sums"
  mv "$root/tmp/sums" "$root/channel/.sums"
fi
if [ -d "$root/pkgs/pkgs" ]; then
  sed 's|.*/||; s|\.conda$||; s|\.tar\.bz2$||' "$root/tmp/keep" | sort -u > "$root/tmp/names"
  (cd "$root/pkgs/pkgs" && ls -A | grep -v '^CACHEDIR.TAG$' | sed 's|\.lock$||' | sort -u | comm -23 - "$root/tmp/names" | while read -r n; do rm -rf "./$n" "./$n.lock"; done)
fi
rm -f "$root/tmp/keep" "$root/tmp/names"
"#;

/// What says how far the installation of environment `id` is (see `remote::long_script`):
/// the packages in it.
pub fn installed_script(id: &str) -> String {
    format!("ls \"$root/envs/{id}/.pixi/envs/default/conda-meta\" 2>/dev/null | grep -c '\\.json$'")
}

/// The script that installs environment `id` from what was sent to `packs/<id>/` and the
/// channel: the files that came new checked against the list sent (whose SHA-256, as the
/// lock's, is checked first), pixi with the cache of the machine, the activation, and
/// what no environment uses any more removed. With `tools`, colcon and cmake must be in it.
pub fn install_script(machine: &Machine, id: &str, lock_sha: &str, sums_sha: &str, tools: bool) -> String {
    let check = |sha: &str, file: &str| {
        format!(
            "echo \"{sha}  $in/{file}\" | sha256sum -c --quiet --strict >/dev/null 2>&1 || \
             {{ echo \"the environment that came is not the one that was sent ({file}): not installed\" >&2; exit 4; }}\n"
        )
    };
    let tools = if tools {
        "source \"$e/activate.sh\"\nfor tool in colcon cmake; do\n  command -v $tool >/dev/null || { echo \"missing=$tool\"; exit 3; }\ndone\n"
    } else {
        ""
    };
    format!(
        r#"set -e
root={root}
root=$(cd "$root" && pwd)
case "$root" in *[\|\&\\]*) echo "the root of crom there has a | & or \\ in its path: not installed" >&2; exit 5 ;; esac
in="$root/packs/{id}"
e="$root/envs/{id}"
rm -rf "$e"
{check_lock}{check_sums}mkdir -p "$root/channel" "$root/pkgs" "$root/tmp"
touch "$root/channel/.sums"
# What came and was not checked yet is checked now; an unpacked copy of an older file of
# the same name goes from the cache.
grep -vxF -f "$root/channel/.sums" "$in/SHA256SUMS" > "$root/tmp/new" || true
if [ -s "$root/tmp/new" ]; then
  (cd "$root/channel" && sha256sum -c --quiet --strict "$root/tmp/new" >/dev/null 2>&1) || \
    {{ echo "a package that came is not the one that was sent: not installed" >&2; exit 4; }}
  while read -r _ p; do n=${{p##*/}}; n=${{n%.conda}}; n=${{n%.tar.bz2}}; rm -rf "$root/pkgs/pkgs/$n" "$root/pkgs/pkgs/$n.lock"; done < "$root/tmp/new"
  awk 'NR == FNR {{ n[$2] = 1; next }} !($2 in n)' "$root/tmp/new" "$root/channel/.sums" > "$root/tmp/sums"
  cat "$root/tmp/new" >> "$root/tmp/sums"
  mv "$root/tmp/sums" "$root/channel/.sums"
fi
# Failed half way: nothing of it stays.
trap 'rm -rf "$e"' ERR
mkdir -p "$e"
sed "s|{channel}|file://$root/channel|g" "$in/pixi.lock" > "$e/pixi.lock"
cp "$in/pixi.toml" "$e/pixi.toml"
# Gently: the robot, and the release that runs on it, keep answering meanwhile.
gentle="nice -n 19"; command -v ionice >/dev/null && gentle="$gentle ionice -c3"
PIXI_CACHE_DIR="$root/pkgs" PIXI_HOME="$root/tools/pixi-home" TMPDIR="$root/tmp" \
  $gentle "$root/tools/pixi" install --frozen --manifest-path "$e/pixi.toml" --quiet --color never
p="$e/.pixi/envs/default"
ln -sfn .pixi/envs/default "$e/env"
{{
  echo "export PATH=\"$p/bin:\${{PATH}}\""
  echo "export CONDA_SHLVL=1"
  echo "export CONDA_PREFIX=\"$p\""
  for f in "$p"/etc/conda/activate.d/*.sh; do [ -e "$f" ] && echo ". \"$f\""; done
}} > "$e/activate.sh"
{tools}touch "$e/.complete"
trap - ERR
rm -rf "$in"
{prune}rm -rf "$root/tmp" && mkdir -p "$root/tmp"
"#,
        root = shell_root(machine),
        check_lock = check(lock_sha, "pixi.lock"),
        check_sums = check(sums_sha, "SHA256SUMS"),
        channel = CHANNEL,
        prune = PRUNE,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_file_url_is_read_as_its_bytes() {
        assert_eq!(unescape("/a%20b/c%2Fd/%zz%4"), "/a b/c/d/%zz%4");
        assert_eq!(unescape("/plain"), "/plain");
    }

    #[test]
    fn the_room_grows_with_what_is_new() {
        assert_eq!(room(0, 1000), 500);
        assert_eq!(room(10, 1000), 560);
        assert_eq!(room(u64::MAX, 1), u64::MAX);
    }

    #[test]
    fn pixi_has_a_build_for_the_platforms_of_robots() {
        assert_eq!(pixi_target("linux-aarch64"), Some("aarch64-unknown-linux-musl"));
        assert_eq!(pixi_target("linux-64"), Some("x86_64-unknown-linux-musl"));
        assert_eq!(pixi_target("osx-arm64"), None);
    }
}
