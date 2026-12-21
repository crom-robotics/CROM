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

//! The completion scripts in their shells: bash, zsh and fish, each where it is installed
//! (the others say so and pass). `crom` is the one built; the domain is one of the test,
//! with a topic of its own.

use crom::{Component, Domain};
use std::path::{Path, PathBuf};
use std::process::Command;

struct Place {
    dir: PathBuf,
    shm: PathBuf,
}

impl Place {
    fn new(shell: &str) -> Self {
        let base = std::env::var_os("CARGO_TARGET_TMPDIR").map_or_else(std::env::temp_dir, PathBuf::from);
        let dir = base.join(format!("completion-{shell}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("maps")).unwrap();
        for f in ["run.mcap", "notes.txt", "crom.system.yaml"] {
            std::fs::write(dir.join(f), "").unwrap();
        }
        std::fs::write(
            dir.join("crom.system.yaml"),
            "system: s\nmachines:\n  kobuki:\n    ssh: crom@robot\n    processes:\n      driver:\n        run: d\n",
        )
        .unwrap();
        let shm = PathBuf::from(format!("/dev/shm/crom-completion-{shell}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&shm);
        Place { dir, shm }
    }

    // Runs `script` in `shell`, in the place, with the crom built first in the PATH and no
    // installed packages (their extensions would change what is completed).
    fn run(&self, shell: &Path, args: &[&str], script: &str) -> String {
        let crom = Path::new(env!("CARGO_BIN_EXE_crom"));
        let path = format!("{}:{}", crom.parent().unwrap().display(), std::env::var("PATH").unwrap_or_default());
        let out = Command::new(shell)
            .args(args)
            .arg(script)
            .current_dir(&self.dir)
            .env("PATH", path)
            .env("ROS_DOMAIN_ID", "97")
            .env("CROM_SHM_DIR", &self.shm)
            .env("CROM_AUTOSTART", "0")
            // Only the commands of crom: no extension the machine happens to have installed
            // (a package of the workspace that installs `crom-topics` would add `topics`).
            .env_remove("AMENT_PREFIX_PATH")
            .env_remove("CONDA_PREFIX")
            .output()
            .unwrap();
        let text = String::from_utf8_lossy(&out.stdout).to_string();
        assert!(out.status.success(), "{script}\n{text}\n{}", String::from_utf8_lossy(&out.stderr));
        text
    }

    fn script(&self, shell: &str) -> PathBuf {
        let path = self.dir.join(format!("crom.{shell}"));
        std::fs::write(&path, crom_cli::complete::script(shell).unwrap()).unwrap();
        path
    }

    fn component(&self) -> Component {
        Component::builder("talker").domain(Domain::with_dir(97, &self.shm).unwrap()).autostart(false).build().unwrap()
    }
}

impl Drop for Place {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
        let _ = std::fs::remove_dir_all(&self.shm);
    }
}

fn shell(name: &str) -> Option<PathBuf> {
    let found = std::env::split_paths(&std::env::var_os("PATH").unwrap_or_default())
        .map(|d| d.join(name))
        .find(|p| p.is_file());
    if found.is_none() {
        eprintln!("no {name} here: its completion is not tried");
    }
    found
}

fn lines(text: &str) -> Vec<&str> {
    let mut v: Vec<&str> = text.lines().filter(|l| !l.is_empty()).collect();
    v.sort();
    v
}

#[test]
fn bash() {
    let Some(bash) = shell("bash") else { return };
    let p = Place::new("bash");
    let mut talker = p.component();
    let _out = talker.connect_out::<crom::testing::msg::ExampleString>("/chatter").unwrap();
    let script = p.script("bash");
    let ask = |words: &str, cword: usize| {
        p.run(
            &bash,
            &["--norc", "-c"],
            &format!(
                "source '{}'; COMP_WORDS=({words}); COMP_CWORD={cword}; _crom; printf '%s\\n' \"${{COMPREPLY[@]}}\"",
                script.display()
            ),
        )
    };
    assert_eq!(lines(&ask("crom topic e", 2)), ["echo"]);
    assert_eq!(lines(&ask("crom daemon ''", 2)), ["restart", "status", "stop"]);
    assert_eq!(lines(&ask("crom why /c", 2)), ["/chatter"]);
    assert_eq!(lines(&ask("crom deploy --target ''", 3)), ["kobuki"]);
    assert_eq!(lines(&ask("crom deploy logs ''", 3)), ["cromd", "driver"]);
    // Files of an extension, and directories to go into.
    assert_eq!(lines(&ask("crom bag info ''", 3)), ["maps", "run.mcap"]);
    assert_eq!(lines(&ask("crom generate cpp --out ''", 4)), ["maps"]);
    assert_eq!(lines(&ask("crom trace stats --file n", 4)), ["notes.txt"]);
    // Completing a word with others after it.
    assert_eq!(lines(&ask("crom top /chatter", 1)), ["top", "topic"]);
    // Registered for crom.
    let registered = p.run(&bash, &["--norc", "-c"], &format!("source '{}'; complete -p crom", script.display()));
    assert!(registered.contains("-F _crom crom"), "{registered}");
}

#[test]
fn zsh() {
    let Some(zsh) = shell("zsh") else { return };
    let p = Place::new("zsh");
    let mut talker = p.component();
    let _out = talker.connect_out::<crom::testing::msg::ExampleString>("/chatter").unwrap();
    let script = p.script("zsh");
    // What the completion system would do, shown instead.
    let stubs = "compadd() { while [[ $1 == -* ]]; do [[ $1 == -- ]] && { shift; break; }; shift; done; \
                 print -l -- \"$@\"; }; _files() { print -- \"files $*\"; }; compdef() { print -- \"compdef $*\"; };";
    let ask = |words: &str, current: usize| {
        p.run(
            &zsh,
            &["-f", "-c"],
            // No matches is a status of 1, as zsh expects of a completion.
            &format!("{stubs} source '{}'; words=({words}); CURRENT={current}; _crom; true", script.display()),
        )
    };
    assert_eq!(lines(&ask("crom topic e", 3)), ["compdef _crom crom", "echo"]);
    assert_eq!(lines(&ask("crom why ''", 3)), ["/chatter", "compdef _crom crom"]);
    assert_eq!(lines(&ask("crom bag play ''", 4)), ["compdef _crom crom", "files -g *.mcap"]);
    assert_eq!(lines(&ask("crom generate ada --out ''", 5)), ["compdef _crom crom", "files -/"]);
    assert_eq!(lines(&ask("crom why /chatter ''", 4)), ["compdef _crom crom"], "nothing to offer, nothing added");
    // Without compinit yet: registered at the next prompt.
    let later = p.run(&zsh, &["-f", "-c"], &format!("source '{}'; print -l -- $precmd_functions", script.display()));
    assert_eq!(lines(&later), ["_crom_register"]);
}

#[test]
fn fish() {
    let Some(fish) = shell("fish") else { return };
    let p = Place::new("fish");
    let mut talker = p.component();
    let _out = talker.connect_out::<crom::testing::msg::ExampleString>("/chatter").unwrap();
    let script = p.script("fish");
    let ask = |line: &str| {
        let out = p.run(&fish, &["--no-config", "-c"], &format!("source '{}'; complete -C '{line}'", script.display()));
        // fish adds a description after a tab.
        out.lines().map(|l| l.split('\t').next().unwrap_or("").to_string()).collect::<Vec<_>>().join("\n")
    };
    assert_eq!(lines(&ask("crom topic e")), ["echo"]);
    assert_eq!(lines(&ask("crom daemon ")), ["restart", "status", "stop"]);
    assert_eq!(lines(&ask("crom why /c")), ["/chatter"]);
    assert_eq!(lines(&ask("crom deploy --target ")), ["kobuki"]);
    let mcap = ask("crom bag info ");
    assert!(lines(&mcap).contains(&"run.mcap") && !mcap.contains("notes.txt"), "{mcap}");
}

#[test]
fn the_command_prints_its_scripts() {
    let crom = env!("CARGO_BIN_EXE_crom");
    for shell in ["bash", "zsh", "fish"] {
        let out = Command::new(crom).args(["completion", shell]).output().unwrap();
        assert!(out.status.success());
        assert_eq!(String::from_utf8_lossy(&out.stdout), crom_cli::complete::script(shell).unwrap());
    }
    let bad = Command::new(crom).args(["completion", "tcsh"]).output().unwrap();
    assert!(!bad.status.success());
    assert!(String::from_utf8_lossy(&bad.stderr).contains("bash, zsh or fish"));
    assert!(!Command::new(crom).arg("completion").output().unwrap().status.success());
    // Asked nonsense, it says nothing and does not fail: a shell is waiting.
    for args in [&["__complete"][..], &["__complete", "x"], &["__complete", "9", "zzz"]] {
        let out = Command::new(crom).args(args).env("ROS_DOMAIN_ID", "999").output().unwrap();
        assert!(out.status.success(), "{args:?}");
        assert!(out.stdout.is_empty() && out.stderr.is_empty(), "{args:?}");
    }
}
