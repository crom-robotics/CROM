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

//! The environment of a machine (D-141): the lock it installs, the files gathered here and
//! checked, and the script that installs it there with the packages it already has.

#[path = "support/executable.rs"]
mod executable;
use crom_cli::deploy::environment::{self, Environment, CHANNEL};
use crom_cli::deploy::system::System;
use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::process::Output;

struct Dir(PathBuf);

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn dir(name: &str) -> Dir {
    let d = std::env::temp_dir().join(format!("crom-deploy-env-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    Dir(d)
}

fn sha(path: &Path) -> String {
    crom::release::hash_file(path).unwrap()
}

// A channel of `(subdir, file, contents)` under `dir`, and a lock (version 7) of environment
// `robot` for linux-64 with them, plus one for linux-aarch64 and an environment `other`.
fn channel(dir: &Path, files: &[(&str, &str, &str)]) -> String {
    let mut env = String::new();
    let mut packages = String::new();
    for (subdir, file, contents) in files {
        let path = dir.join(subdir).join(file);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, contents).unwrap();
        let url = format!("file://{}", path.display());
        env.push_str(&format!("      - conda: {url}\n"));
        packages.push_str(&format!(
            "- conda: {url}\n  sha256: {}\n  depends:\n  - python >=3.11\n  size: {}\n",
            sha(&path),
            contents.len()
        ));
    }
    format!(
        "version: 7\nplatforms:\n- name: linux-64\n  virtual-packages:\n  - __glibc=2.28\n- name: linux-aarch64\n\
         environments:\n  robot:\n    channels:\n    - url: https://prefix.dev/conda-forge/\n    packages:\n      \
         linux-64:\n{env}      linux-aarch64:\n      - conda: https://x/linux-aarch64/arm-1-0.conda\n  other:\n    \
         packages:\n      linux-64:\n      - conda: https://x/linux-64/other-1-0.conda\npackages:\n{packages}\
         - conda: https://x/linux-aarch64/arm-1-0.conda\n  sha256: {z}\n- conda: https://x/linux-64/other-1-0.conda\n  \
         sha256: {z}\n",
        z = "0".repeat(64)
    )
}

const FILES: &[(&str, &str, &str)] =
    &[("linux-64", "a-1.0-h0.conda", "package a"), ("noarch", "b-2.0-py_0.tar.bz2", "package b")];

#[test]
fn the_machine_gets_one_environment_of_one_platform_from_its_channel() {
    let d = dir("lock");
    let lock = channel(&d.0, FILES);
    let env = environment::of_lock(&lock, "robot", "linux-64").unwrap();
    assert_eq!(env.archives.len(), 2);
    assert_eq!((env.archives[0].subdir.as_str(), env.archives[0].file.as_str()), ("linux-64", "a-1.0-h0.conda"));
    assert_eq!(env.archives[1].path(), "noarch/b-2.0-py_0.tar.bz2");
    assert_eq!(env.archives[0].size, Some(9));
    assert_eq!(env.bytes(), 18);
    let l = &env.lock;
    assert!(
        l.starts_with(
            "version: 7\nplatforms:\n- name: linux-64\n  virtual-packages:\n  - __glibc=2.28\nenvironments:\n"
        ),
        "{l}"
    );
    assert!(!l.contains("linux-aarch64") && !l.contains("other"), "one platform, one environment: {l}");
    assert!(l.contains(&format!("  default:\n    channels:\n    - url: {CHANNEL}/\n")), "{l}");
    assert!(l.contains(&format!("      - conda: {CHANNEL}/linux-64/a-1.0-h0.conda\n")), "{l}");
    assert!(
        l.contains(&format!(
            "- conda: {CHANNEL}/noarch/b-2.0-py_0.tar.bz2\n  sha256: {}\n  depends:\n  - python >=3.11\n  size: 9\n  \
             subdir: noarch\n",
            sha(&d.0.join("noarch/b-2.0-py_0.tar.bz2"))
        )),
        "the lock keeps what it says of each, and says its subdirectory: {l}"
    );
    assert!(!l.contains("file:///tmp") && !l.contains(&d.0.display().to_string()), "nothing of here: {l}");
    assert!(env.sums().lines().all(|s| s.len() > 66 && &s[64..66] == "  "), "{}", env.sums());
    // The same lock, the same environment.
    assert_eq!(environment::of_lock(&lock, "robot", "linux-64").unwrap(), env);
    // What the machine already checked is not new.
    let known: HashSet<String> = [env.archives[0].sum()].into_iter().collect();
    assert_eq!(env.new_bytes(&known), 9);
    assert_eq!(env.new_bytes(&HashSet::new()), 18);
    assert!(environment::manifest("linux-64").contains("channels = []\nplatforms = [\"linux-64\"]"));
}

#[test]
fn a_lock_crom_cannot_send_is_said() {
    let d = dir("refused");
    let lock = channel(&d.0, FILES);
    let refuse = |text: &str, why: &str| {
        let e = environment::of_lock(text, "robot", "linux-64").unwrap_err();
        assert!(e.contains(why), "{e}");
    };
    let e = environment::of_lock(&lock, "robot", "osx-64").unwrap_err();
    assert!(e.contains("no environment 'robot' for osx-64"), "{e}");
    refuse(&lock.replace("version: 7", "version: 5"), "version 5: crom deploy reads versions 6 and 7");
    refuse(&lock.replace("version: 7\n", ""), "no version");
    let pypi = lock.replace(
        "      linux-aarch64:\n",
        "      - pypi: https://files/req-2-py3-none-any.whl\n      linux-aarch64:\n",
    );
    refuse(&pypi, "has PyPI packages (req-2-py3-none-any.whl)");
    // A package pixi builds from sources.
    let source = lock.replace("      linux-aarch64:\n", "      - conda: ./src/pkg\n      linux-aarch64:\n")
        + "- conda: ./src/pkg\n  name: pkg\n";
    refuse(&source, "is built from its sources by pixi");
    // One the lock does not describe, one without its SHA-256, one that is not a package.
    let lost = lock
        .replace("      linux-aarch64:\n", "      - conda: https://x/linux-64/lost-1-0.conda\n      linux-aarch64:\n");
    refuse(&lost, "does not describe https://x/linux-64/lost-1-0.conda");
    let first = lock.find("  sha256: ").unwrap();
    let unsure = format!("{}  sha256: nothex\n{}", &lock[..first], &lock[first + 75..]);
    refuse(&unsure, "gives no SHA-256");
    let odd = lock.replace("a-1.0-h0.conda", "a-1.0-h0.zip");
    refuse(&odd, "does not name a package file");
    // The same file from two places: once if it is the same, refused if not.
    let twice = lock.replace(
        "      linux-aarch64:\n",
        "      - conda: https://mirror/linux-64/a-1.0-h0.conda\n      linux-aarch64:\n",
    );
    let a = sha(&d.0.join("linux-64/a-1.0-h0.conda"));
    let same = format!("{twice}- conda: https://mirror/linux-64/a-1.0-h0.conda\n  sha256: {a}\n");
    assert_eq!(environment::of_lock(&same, "robot", "linux-64").unwrap().archives.len(), 2);
    let other = format!("{twice}- conda: https://mirror/linux-64/a-1.0-h0.conda\n  sha256: {}\n", "1".repeat(64));
    refuse(&other, "a-1.0-h0.conda comes from two places with different contents");
    // A lock of version 6 has no platforms: none are written.
    let six = environment::of_lock(&lock.replace("version: 7", "version: 6"), "robot", "linux-64").unwrap();
    assert!(six.lock.starts_with("version: 6\nplatforms:\n"), "{}", six.lock);
    let bare = lock.replace(
        "version: 7\nplatforms:\n- name: linux-64\n  virtual-packages:\n  - __glibc=2.28\n- name: linux-aarch64\n",
        "version: 6\n",
    );
    let bare = environment::of_lock(&bare, "robot", "linux-64").unwrap();
    assert!(bare.lock.starts_with("version: 6\nenvironments:\n"), "{}", bare.lock);
}

#[test]
fn packages_are_gathered_once_and_checked_against_the_lock() {
    let d = dir("gather");
    let source = d.0.join("source");
    let cache = d.0.join("cache");
    let lock = channel(&source, FILES);
    let env = environment::of_lock(&lock, "robot", "linux-64").unwrap();
    assert_eq!(environment::gather(&env.archives, &cache, &mut |_| {}).unwrap(), 2);
    assert_eq!(std::fs::read_to_string(cache.join("linux-64/a-1.0-h0.conda")).unwrap(), "package a");
    assert_eq!(std::fs::read_to_string(cache.join(".sums")).unwrap(), env.sums());
    // Again: nothing brought.
    assert_eq!(environment::gather(&env.archives, &cache, &mut |_| {}).unwrap(), 0);
    // A package built again with the same name: the lock has its new SHA-256, it comes again
    // and its line in the sums is the new one, only.
    let rebuilt = channel(&source, &[FILES[0], ("noarch", "b-2.0-py_0.tar.bz2", "package b, again")]);
    let env2 = environment::of_lock(&rebuilt, "robot", "linux-64").unwrap();
    assert_eq!(environment::gather(&env2.archives, &cache, &mut |_| {}).unwrap(), 1);
    assert_eq!(std::fs::read_to_string(cache.join("noarch/b-2.0-py_0.tar.bz2")).unwrap(), "package b, again");
    let sums = std::fs::read_to_string(cache.join(".sums")).unwrap();
    assert_eq!(sums.lines().count(), 2, "{sums}");
    assert!(sums.contains(&env2.archives[1].sum()) && !sums.contains(&env.archives[1].sum()), "{sums}");
    // A file in the cache that lost its tail is brought again.
    std::fs::write(cache.join("linux-64/a-1.0-h0.conda"), "pack").unwrap();
    assert_eq!(environment::gather(&env2.archives, &cache, &mut |_| {}).unwrap(), 1);
    assert_eq!(std::fs::read_to_string(cache.join("linux-64/a-1.0-h0.conda")).unwrap(), "package a");
    // What came is not what the lock says: refused, and nothing of it kept.
    std::fs::write(source.join("noarch/b-2.0-py_0.tar.bz2"), "package B, again").unwrap();
    let fresh = d.0.join("fresh");
    let e = environment::gather(&env2.archives, &fresh, &mut |_| {}).unwrap_err();
    assert!(e.contains("b-2.0-py_0.tar.bz2: what came is not what pixi.lock says (its SHA-256): not used"), "{e}");
    assert!(
        !fresh.join("noarch/b-2.0-py_0.tar.bz2").exists() && !fresh.join("noarch/b-2.0-py_0.tar.bz2.partial").exists()
    );
    // A file that is not there.
    std::fs::remove_file(source.join("noarch/b-2.0-py_0.tar.bz2")).unwrap();
    let e = environment::gather(&env2.archives, &d.0.join("fresh2"), &mut |_| {}).unwrap_err();
    assert!(e.contains("cannot copy"), "{e}");
    // A file named with escapes in its URL.
    let spaced = d.0.join("with space");
    let lock = channel(&spaced, &FILES[..1]).replace("with space", "with%20space");
    let env3 = environment::of_lock(&lock, "robot", "linux-64").unwrap();
    assert_eq!(environment::gather(&env3.archives, &d.0.join("cache3"), &mut |_| {}).unwrap(), 1);
}

#[test]
fn packages_of_a_channel_here_come_as_paths() {
    // What pixi writes for a channel of this computer (`build_on: here`): the path as it
    // is, with no `file://` and nothing escaped.
    let d = dir("paths");
    let source = d.0.join("a b/ch \u{e9}%20+x");
    let lock = channel(&source, FILES).replace("- conda: file:///", "- conda: /");
    assert!(lock.contains(&format!("- conda: {}/linux-64/a-1.0-h0.conda\n", source.display())), "{lock}");
    let env = environment::of_lock(&lock, "robot", "linux-64").unwrap();
    assert_eq!(
        env.archives.iter().map(|a| a.path()).collect::<Vec<_>>(),
        ["linux-64/a-1.0-h0.conda", "noarch/b-2.0-py_0.tar.bz2"]
    );
    assert!(!env.lock.contains(&d.0.display().to_string()), "nothing of here: {}", env.lock);
    let cache = d.0.join("cache");
    assert_eq!(environment::gather(&env.archives, &cache, &mut |_| {}).unwrap(), 2);
    assert_eq!(std::fs::read_to_string(cache.join("linux-64/a-1.0-h0.conda")).unwrap(), "package a");
    // A directory of sources, by its path, is still refused.
    let sources = lock.replace("/linux-64/a-1.0-h0.conda", "/src/a");
    let e = environment::of_lock(&sources, "robot", "linux-64").unwrap_err();
    assert!(e.contains("is built from its sources by pixi"), "{e}");
}

#[test]
fn what_goes_to_the_machine_is_staged_with_its_hashes() {
    let d = dir("stage");
    let env = environment::of_lock(&channel(&d.0.join("src"), FILES), "robot", "linux-64").unwrap();
    let staged = d.0.join("staged");
    std::fs::create_dir_all(staged.join("old")).unwrap();
    let (lock_sha, sums_sha) = environment::stage(&env, "linux-64", &staged).unwrap();
    assert!(!staged.join("old").exists(), "staged anew");
    assert_eq!(std::fs::read_to_string(staged.join("pixi.lock")).unwrap(), env.lock);
    assert_eq!(std::fs::read_to_string(staged.join("SHA256SUMS")).unwrap(), env.sums());
    assert_eq!(std::fs::read_to_string(staged.join("pixi.toml")).unwrap(), environment::manifest("linux-64"));
    assert_eq!(
        std::fs::read_to_string(staged.join("files")).unwrap(),
        "linux-64/a-1.0-h0.conda\nnoarch/b-2.0-py_0.tar.bz2\n"
    );
    assert_eq!((lock_sha, sums_sha), (sha(&staged.join("pixi.lock")), sha(&staged.join("SHA256SUMS"))));
}

// pixi, as the machine runs it: each package of the lock unpacked into the cache once (and
// said), linked after; an environment with an activation script. `$PIXI_CACHE_DIR/fail`
// makes it fail half way.
const PIXI: &str = r##"#!/bin/bash
[ "$1" = --version ] && { echo "pixi 0.0.9"; exit 0; }
m=""; while [ $# -gt 0 ]; do case "$1" in --manifest-path) m=$2; shift 2 ;; *) shift ;; esac; done
d=$(dirname "$m"); p="$d/.pixi/envs/default"
mkdir -p "$p/bin" "$p/etc/conda/activate.d" "$PIXI_CACHE_DIR/pkgs"
[ -f "$PIXI_CACHE_DIR/fail" ] && exit 1
echo 'export FROM_ACTIVATE=1' > "$p/etc/conda/activate.d/x.sh"
[ -f "$PIXI_CACHE_DIR/tools" ] && printf '#!/bin/bash\n' > "$p/bin/colcon" && printf '#!/bin/bash\n' > "$p/bin/cmake" && chmod +x "$p/bin/"*
for f in $(sed -n 's|^- conda: file://||p' "$d/pixi.lock"); do
  [ -f "$f" ] || { echo "no $f" >&2; exit 1; }
  n=$(basename "$f"); n=${n%.conda}; n=${n%.tar.bz2}
  if [ -d "$PIXI_CACHE_DIR/pkgs/$n" ]; then echo "linked $n" >> "$PIXI_CACHE_DIR/log"
  else mkdir -p "$PIXI_CACHE_DIR/pkgs/$n"; cp "$f" "$PIXI_CACHE_DIR/pkgs/$n/content"; echo "unpacked $n" >> "$PIXI_CACHE_DIR/log"; fi
done
"##;

// What the scripts of the machine use.
const TOOLS: &[&str] = &[
    "bash",
    "sh",
    "sed",
    "awk",
    "grep",
    "sha256sum",
    "find",
    "sort",
    "comm",
    "nice",
    "ionice",
    "ln",
    "cp",
    "mkdir",
    "rm",
    "cat",
    "mv",
    "touch",
    "dirname",
    "basename",
    "ls",
    "chmod",
    "head",
    "df",
    "readlink",
];

struct Robot {
    dir: Dir,
}

impl Robot {
    fn new(name: &str) -> Self {
        let dir = dir(name);
        for sub in ["root/tools", "root/envs", "root/tmp", "root/packs"] {
            std::fs::create_dir_all(dir.0.join(sub)).unwrap();
        }
        executable::write_executable(&dir.0.join("root/tools/pixi"), PIXI);
        // A machine with the tools of a base system only: not the colcon of this computer.
        let bin = dir.0.join("bin");
        std::fs::create_dir_all(&bin).unwrap();
        for tool in TOOLS {
            if let Some(path) = ["/usr/bin", "/bin"].iter().map(|d| Path::new(d).join(tool)).find(|p| p.exists()) {
                std::os::unix::fs::symlink(path, bin.join(tool)).unwrap();
            }
        }
        Robot { dir }
    }

    fn root(&self) -> PathBuf {
        self.dir.0.join("root")
    }

    // Sends `env` as deploy does (its files to the channel, the rest to packs/<id>) and
    // installs it as `id`.
    fn install(&self, env: &Environment, id: &str, tools: bool) -> Output {
        let (lock_sha, sums_sha) = self.send(env, id);
        self.run(&environment::install_script(&machine(), id, &lock_sha, &sums_sha, tools))
    }

    fn send(&self, env: &Environment, id: &str) -> (String, String) {
        let staged = self.dir.0.join("staged").join(id);
        let hashes = environment::stage(env, "linux-64", &staged).unwrap();
        let cache = self.dir.0.join("cache");
        environment::gather(&env.archives, &cache, &mut |_| {}).unwrap();
        for a in &env.archives {
            let to = self.root().join("channel").join(a.path());
            std::fs::create_dir_all(to.parent().unwrap()).unwrap();
            std::fs::copy(cache.join(a.path()), to).unwrap();
        }
        let packs = self.root().join("packs").join(id);
        std::fs::create_dir_all(&packs).unwrap();
        for name in ["pixi.lock", "pixi.toml", "SHA256SUMS"] {
            std::fs::copy(staged.join(name), packs.join(name)).unwrap();
        }
        hashes
    }

    fn run(&self, script: &str) -> Output {
        let line = script.lines().nth(1).unwrap().to_string();
        let script = script.replacen(&line, &format!("root='{}'", self.root().display()), 1);
        std::process::Command::new("bash").arg("-c").arg(script).env("PATH", self.dir.0.join("bin")).output().unwrap()
    }

    fn log(&self) -> String {
        std::fs::read_to_string(self.root().join("pkgs/log")).unwrap_or_default()
    }

    fn has(&self, path: &str) -> bool {
        self.root().join(path).exists()
    }
}

fn machine() -> crom_cli::deploy::system::Machine {
    let s =
        System::parse("system: a\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n").unwrap();
    s.machines[0].clone()
}

fn said(out: &Output) -> String {
    format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr))
}

#[test]
fn the_machine_installs_what_came_and_links_what_it_had() {
    let r = Robot::new("install");
    let src = r.dir.0.join("src");
    let env = environment::of_lock(&channel(&src, FILES), "robot", "linux-64").unwrap();
    let out = r.install(&env, "e1", false);
    assert!(out.status.success(), "{}", said(&out));
    assert!(r.has("envs/e1/.complete") && !r.has("packs/e1"), "installed, what came is gone");
    assert_eq!(std::fs::read_link(r.root().join("envs/e1/env")).unwrap(), Path::new(".pixi/envs/default"));
    let lock = std::fs::read_to_string(r.root().join("envs/e1/pixi.lock")).unwrap();
    assert!(lock.contains(&format!("file://{}/channel/linux-64/a-1.0-h0.conda", r.root().display())), "{lock}");
    assert!(!lock.contains(CHANNEL));
    // The activation, as pixi-unpack wrote it: it works from anywhere.
    let activate = r.root().join("envs/e1/activate.sh");
    let out = std::process::Command::new("bash")
        .arg("-c")
        .arg(format!("cd / && source '{}' && echo \"$FROM_ACTIVATE $CONDA_PREFIX $PATH\"", activate.display()))
        .output()
        .unwrap();
    let p = r.root().join("envs/e1/.pixi/envs/default");
    assert_eq!(
        String::from_utf8_lossy(&out.stdout).split_whitespace().take(2).collect::<Vec<_>>(),
        ["1", &p.display().to_string()]
    );
    assert!(String::from_utf8_lossy(&out.stdout).contains(&format!("{}/bin:", p.display())));
    assert_eq!(r.log(), "unpacked a-1.0-h0\nunpacked b-2.0-py_0\n");
    assert_eq!(std::fs::read_to_string(r.root().join("channel/.sums")).unwrap(), env.sums());

    // The next lock: b built again with the same name, c new. a is linked; the old b is
    // not used: it came again, its unpacked copy goes and it is unpacked anew.
    let files = [FILES[0], ("noarch", "b-2.0-py_0.tar.bz2", "package b, again"), ("linux-64", "c-3-0.conda", "c")];
    let env2 = environment::of_lock(&channel(&src, &files), "robot", "linux-64").unwrap();
    let out = r.install(&env2, "e2", false);
    assert!(out.status.success(), "{}", said(&out));
    assert_eq!(
        r.log(),
        "unpacked a-1.0-h0\nunpacked b-2.0-py_0\nlinked a-1.0-h0\nunpacked b-2.0-py_0\nunpacked c-3-0\n"
    );
    assert_eq!(std::fs::read_to_string(r.root().join("pkgs/pkgs/b-2.0-py_0/content")).unwrap(), "package b, again");
    let sums = std::fs::read_to_string(r.root().join("channel/.sums")).unwrap();
    assert_eq!(sums.lines().count(), 3, "one line for each file: {sums}");
    assert!(r.has("envs/e1/.complete"), "the one before stays");

    // e1 goes (a release went): installing e3 removes what only it used.
    std::fs::remove_dir_all(r.root().join("envs/e1")).unwrap();
    let env3 = environment::of_lock(&channel(&src, &files[..2]), "robot", "linux-64").unwrap();
    let out = r.install(&env3, "e3", false);
    assert!(out.status.success(), "{}", said(&out));
    assert!(r.has("channel/linux-64/c-3-0.conda") && r.has("pkgs/pkgs/c-3-0"), "e2 uses c");
    std::fs::remove_dir_all(r.root().join("envs/e2")).unwrap();
    let out = r.install(&env3, "e3", false);
    assert!(out.status.success(), "{}", said(&out));
    assert!(!r.has("channel/linux-64/c-3-0.conda") && !r.has("pkgs/pkgs/c-3-0"), "nobody uses c: gone");
    assert!(r.has("pkgs/pkgs/a-1.0-h0") && r.has("channel/linux-64/a-1.0-h0.conda"));
    let sums = std::fs::read_to_string(r.root().join("channel/.sums")).unwrap();
    assert_eq!(sums, env3.sums(), "the sums say what the channel has");
}

#[test]
fn the_machine_installs_only_what_was_sent() {
    let r = Robot::new("checked");
    let src = r.dir.0.join("src");
    let env = environment::of_lock(&channel(&src, FILES), "robot", "linux-64").unwrap();
    // The lock touched on the way: nothing installed.
    let (lock_sha, sums_sha) = r.send(&env, "e1");
    std::fs::write(r.root().join("packs/e1/pixi.lock"), env.lock.replace("size: 9", "size: 8")).unwrap();
    let out = r.run(&environment::install_script(&machine(), "e1", &lock_sha, &sums_sha, false));
    assert_eq!(out.status.code(), Some(4), "{}", said(&out));
    assert!(said(&out).contains("not the one that was sent (pixi.lock): not installed"));
    assert!(!r.has("envs/e1"));
    // The list of sums touched.
    let (lock_sha, sums_sha) = r.send(&env, "e1");
    std::fs::write(r.root().join("packs/e1/SHA256SUMS"), "").unwrap();
    let out = r.run(&environment::install_script(&machine(), "e1", &lock_sha, &sums_sha, false));
    assert!(said(&out).contains("(SHA256SUMS): not installed"), "{}", said(&out));
    // A package touched on the way: refused, and not taken as checked.
    let (lock_sha, sums_sha) = r.send(&env, "e1");
    std::fs::write(r.root().join("channel/linux-64/a-1.0-h0.conda"), "package A").unwrap();
    let out = r.run(&environment::install_script(&machine(), "e1", &lock_sha, &sums_sha, false));
    assert_eq!(out.status.code(), Some(4), "{}", said(&out));
    assert!(said(&out).contains("a package that came is not the one that was sent"), "{}", said(&out));
    assert!(!r.has("envs/e1") && r.log().is_empty(), "nothing installed");
    assert!(std::fs::read_to_string(r.root().join("channel/.sums")).unwrap_or_default().is_empty());
    // Sent again, right: installed.
    let out = r.install(&env, "e1", false);
    assert!(out.status.success(), "{}", said(&out));
    // pixi that fails half way: nothing of the environment stays.
    std::fs::write(r.root().join("pkgs/fail"), "").unwrap();
    let out = r.install(&env, "e2", false);
    assert!(!out.status.success());
    assert!(!r.has("envs/e2") && r.has("envs/e1/.complete"), "{}", said(&out));
    std::fs::remove_file(r.root().join("pkgs/fail")).unwrap();
    // A robot that builds needs colcon and cmake in its environment.
    let out = r.install(&env, "e3", true);
    assert_eq!(out.status.code(), Some(3), "{}", said(&out));
    assert!(String::from_utf8_lossy(&out.stdout).contains("missing=colcon"));
    assert!(!r.has("envs/e3/.complete"));
    std::fs::write(r.root().join("pkgs/tools"), "").unwrap();
    let out = r.install(&env, "e3", true);
    assert!(out.status.success() && r.has("envs/e3/.complete"), "{}", said(&out));
}

#[test]
fn a_root_whose_path_would_break_the_lock_is_refused() {
    let r = Robot::new("odd&root");
    let env = environment::of_lock(&channel(&r.dir.0.join("src"), FILES), "robot", "linux-64").unwrap();
    let out = r.install(&env, "e1", false);
    assert_eq!(out.status.code(), Some(5), "{}", said(&out));
    assert!(said(&out).contains("has a | & or \\ in its path"));
}
