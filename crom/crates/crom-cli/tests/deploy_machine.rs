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

//! `crom deploy` on a machine that is this computer: an `ssh` first in the PATH runs what
//! it is given here, in a home of its own, with a `systemctl` and a `journalctl` that keep
//! the state of the units in files. Status, stop, start, boot, rollback, logs and remove,
//! as they are typed, end to end.

use std::os::unix::fs::PermissionsExt;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicU32, Ordering};

const SYSTEM: &str = "\
system: kobuki_nav
domain: 7
start_timeout: 20
environment: robot
build: [kobuki_driver]
machines:
  kobuki:
    ssh: crom@kobuki.fake
    platform: linux-64
    root: ~/crom
    processes:
      driver:
        run: kobuki_ros_node
      lidar:
        run: rplidar_node
        after: driver
";

// ssh: its options and destination dropped, what is left run here as the machine would.
const SSH: &str = r#"#!/bin/bash
while [ $# -gt 0 ]; do
  case "$1" in
    -o|-p) shift 2 ;;
    -G) echo "hostname kobuki.fake"; exit 0 ;;
    -*) shift ;;
    *) break ;;
  esac
done
shift
export HOME="$FAKE_HOME" PATH="$FAKE_HOME/bin:/usr/bin:/bin"
cd "$HOME"
exec bash -c "$*"
"#;

// systemctl --user: what it is asked, written down; the state of the system in files; a unit
// named in .failing fails.
const SYSTEMCTL: &str = r#"#!/bin/bash
echo "$*" >> "$HOME/systemctl.log"
[ "$1" = --user ] && shift
verb=$1; shift
s="$HOME/.units"; mkdir -p "$s"
case $verb in
  start) echo active > "$s/active" ;;
  stop) echo inactive > "$s/active" ;;
  enable) echo enabled > "$s/boot" ;;
  disable) echo disabled > "$s/boot" ;;
  is-active)
    if [ -f "$HOME/.failing" ] && [ "$1" = "$(cat "$HOME/.failing")" ]; then echo failed; exit 3; fi
    a=$(cat "$s/active" 2>/dev/null || echo inactive); echo $a; [ $a = active ] ;;
  is-enabled) cat "$s/boot" 2>/dev/null || echo disabled ;;
  show) [ "$2" = NRestarts ] && echo 0 || echo "" ;;
  is-system-running) [ -f "$HOME/.no_systemd" ] && echo offline || echo running ;;
esac
exit 0
"#;

const JOURNALCTL: &str = "#!/bin/bash\necho \"journal of $*\"\n";

// loginctl: the user lingers, unless .no_systemd says this machine has no systemd for it.
const LOGINCTL: &str = "#!/bin/bash\n[ -f \"$HOME/.no_systemd\" ] && echo no || echo yes\n";

struct Machine {
    dir: PathBuf,
}

impl Machine {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let n = N.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!("crom-deploy-machine-{}-{n}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        for (path, text) in [
            ("here/ssh", SSH),
            ("home/bin/systemctl", SYSTEMCTL),
            ("home/bin/journalctl", JOURNALCTL),
            ("home/bin/loginctl", LOGINCTL),
        ] {
            let path = dir.join(path);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(&path, text).unwrap();
            std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o755)).unwrap();
        }
        std::fs::write(dir.join("crom_system.yaml"), SYSTEM).unwrap();
        Machine { dir }
    }

    fn home(&self) -> PathBuf {
        self.dir.join("home")
    }

    fn root(&self) -> PathBuf {
        self.home().join("crom")
    }

    // Releases 1 and 2, both good with their environment, 2 the current one.
    fn deployed(&self) {
        let root = self.root();
        for n in ["1", "2"] {
            let release = root.join("releases").join(n);
            std::fs::create_dir_all(release.join("units")).unwrap();
            std::fs::create_dir_all(release.join("env")).unwrap();
            std::fs::write(release.join("env/.complete"), "").unwrap();
            std::fs::write(release.join(".good"), "").unwrap();
            std::fs::write(release.join("units/crom-kobuki_nav.target"), "").unwrap();
            std::fs::write(
                release.join("release.txt"),
                format!("release={n}\nsystem=kobuki_nav\nfrom=laptop\nworkspace_version=v{n}\nenvironment=robot\n"),
            )
            .unwrap();
        }
        std::os::unix::fs::symlink("releases/2", root.join("current")).unwrap();
    }

    fn current(&self) -> String {
        std::fs::read_link(self.root().join("current")).unwrap().display().to_string()
    }

    fn asked(&self) -> String {
        std::fs::read_to_string(self.home().join("systemctl.log")).unwrap_or_default()
    }

    // `crom <words>`: whether it went well, and what it said (out and err).
    fn crom(&self, words: &str) -> (bool, String) {
        let path = format!("{}:{}", self.dir.join("here").display(), std::env::var("PATH").unwrap_or_default());
        let out = Command::new(env!("CARGO_BIN_EXE_crom"))
            .args(words.split_whitespace())
            .args(["--file", &self.dir.join("crom_system.yaml").display().to_string()])
            .current_dir(&self.dir)
            .env("PATH", path)
            .env("FAKE_HOME", self.home())
            .env_remove("CROM_SSH_OPTIONS")
            .output()
            .unwrap();
        let said = format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr));
        (out.status.success(), said)
    }

    fn says(&self, words: &str, what: &[&str]) -> String {
        let (ok, said) = self.crom(words);
        assert!(ok, "crom {words} failed: {said}");
        for w in what {
            assert!(said.contains(w), "crom {words} does not say '{w}':\n{said}");
        }
        said
    }

    fn refuses(&self, words: &str, why: &str) -> String {
        let (ok, said) = self.crom(words);
        assert!(!ok && said.contains(why), "crom {words}: {said}");
        said
    }
}

impl Drop for Machine {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn exists(path: &Path) -> bool {
    path.exists() || path.symlink_metadata().is_ok()
}

#[test]
fn nothing_deployed_is_said_by_every_command() {
    let m = Machine::new();
    m.says("deploy status", &["kobuki_nav on kobuki (crom@kobuki.fake):", "nothing deployed in"]);
    for verb in ["stop", "start", "enable", "disable"] {
        m.refuses(&format!("deploy {verb}"), "nothing is deployed on kobuki");
    }
    m.refuses("deploy rollback", "nothing is deployed on kobuki");
    m.says("deploy remove --yes", &["nothing of kobuki_nav is on kobuki (~/crom)"]);
    assert_eq!(m.asked(), "", "systemd is not asked when there is nothing");
}

#[test]
fn a_deployed_system_is_stopped_started_and_kept_from_boot() {
    let m = Machine::new();
    m.deployed();
    m.says("deploy enable", &["kobuki_nav on kobuki: inactive, starts at boot"]);
    m.says("deploy disable", &["kobuki_nav on kobuki: inactive, does not start at boot"]);
    // Started, and waited for: every process ran for a while.
    m.says("deploy start", &["kobuki_nav on kobuki: active"]);
    let status = m.says(
        "deploy status",
        &[
            "release 2, from laptop, workspace v2",
            "signature: none",
            "crom-kobuki_nav.target: active, disabled at boot",
            "releases:\n  1 good\n  2 good, current",
            "space: ",
        ],
    );
    assert!(status.contains("crom-kobuki_nav-driver.service") && status.contains("restarts 0"), "{status}");
    m.says("deploy stop", &["kobuki_nav on kobuki: inactive"]);
    for call in ["--user enable crom-kobuki_nav.target", "--user start crom-kobuki_nav.target", "--user stop"] {
        assert!(m.asked().contains(call), "{call}: {}", m.asked());
    }
    // A process that fails once started: said, with where to look.
    std::fs::write(m.home().join(".failing"), "crom-kobuki_nav-lidar.service").unwrap();
    m.refuses("deploy start", "kobuki_nav started, but crom-kobuki_nav-lidar.service does not run: crom deploy logs");
}

#[test]
fn rollback_goes_back_to_the_good_release_before_and_no_further() {
    let m = Machine::new();
    m.deployed();
    m.says("deploy rollback", &["going back from release 2 to release 1 on kobuki"]);
    assert_eq!(m.current(), "releases/1");
    assert!(m.asked().contains("--user start crom-kobuki_nav.target"), "{}", m.asked());
    m.refuses("deploy rollback", "release 1 is the oldest good one on kobuki: there is nothing to go back to");
    // Named, the same machine; a release whose environment went is not gone back to.
    m.refuses("deploy rollback --target kobuki", "release 1 is the oldest good one");
    std::fs::remove_file(m.root().join("current")).unwrap();
    std::os::unix::fs::symlink("releases/2", m.root().join("current")).unwrap();
    std::fs::remove_file(m.root().join("releases/1/env/.complete")).unwrap();
    m.refuses("deploy rollback", "release 2 is the oldest good one");
    m.refuses("deploy rollback --target robot", "robot");
}

#[test]
fn rollback_to_a_release_that_does_not_come_up_says_so() {
    let m = Machine::new();
    m.deployed();
    std::fs::write(m.home().join(".failing"), "crom-kobuki_nav-driver.service").unwrap();
    m.refuses("deploy rollback", "release 1 runs, but crom-kobuki_nav-driver.service does not: crom deploy logs");
    assert_eq!(m.current(), "releases/1", "it was switched; what runs is said");
}

#[test]
fn logs_come_from_the_journal_of_the_machine() {
    let m = Machine::new();
    m.deployed();
    m.says("deploy logs", &["journal of --user --no-pager -o short-iso -n 100 -u crom-kobuki_nav-*"]);
    m.says("deploy logs driver -n 7", &["-n 7 -u crom-kobuki_nav-driver.service"]);
    m.says("deploy logs cromd", &["-u crom-kobuki_nav-cromd.service"]);
    m.refuses("deploy logs camera", "no process 'camera' on kobuki (there are: cromd, driver, lidar)");
}

#[test]
fn remove_takes_away_what_deploy_put_and_refuses_what_it_did_not() {
    let m = Machine::new();
    m.deployed();
    std::fs::write(m.root().join("notes.txt"), "mine").unwrap();
    m.refuses("deploy remove --yes", "nothing removed from kobuki: ");
    assert!(exists(&m.root().join("current")), "nothing touched");
    std::fs::remove_file(m.root().join("notes.txt")).unwrap();
    m.says("deploy remove --yes", &["kobuki_nav removed from kobuki: stopped, no longer started at boot"]);
    assert!(!exists(&m.root()));
    // Without --yes and no terminal to ask: nothing done.
    let again = Machine::new();
    again.deployed();
    let (_, said) = again.crom("deploy remove");
    assert!(exists(&again.root().join("current")), "{said}");
}

#[test]
fn the_doctor_examines_the_machine_through_ssh_and_a_deploy_stops_where_it_finds_a_problem() {
    let m = Machine::new();
    let user = std::env::var("USER").unwrap_or_default();
    // What this test makes of the machine; the rest is of the computer that runs it.
    let (_, said) = m.crom("doctor");
    for line in ["kobuki (crom@kobuki.fake):", "ok   linux-64, as described", "ok   ~/crom can be written"] {
        assert!(said.contains(line), "{line}: {said}");
    }
    assert!(!said.contains("systemd does not run services") && !said.contains("logs out"), "{said}");
    // No systemd for the user: two problems, said with what to do, and no deploy.
    std::fs::write(m.home().join(".no_systemd"), "").unwrap();
    let said = m.refuses("doctor", "kobuki is not ready for kobuki_nav");
    assert!(said.contains("FAIL systemd does not run services") && said.contains("log in once"), "{said}");
    assert!(user.is_empty() || said.contains(&format!("as {user}")), "{said}");
    let said = m.refuses("deploy", "kobuki is not ready: fix what `crom doctor` says first");
    assert!(said.contains("deploying kobuki_nav to kobuki (crom@kobuki.fake)"), "{said}");
    assert!(said.contains("[1/8] checking the machine ... not ready"), "{said}");
    assert!(!exists(&m.root().join("releases")), "nothing sent: {said}");
    // A machine that cannot be reached: said, nothing else tried.
    std::fs::write(
        m.dir.join("here/ssh"),
        "#!/bin/bash\necho 'ssh: connect to host kobuki.fake: refused' >&2\nexit 255\n",
    )
    .unwrap();
    m.refuses("deploy status", "refused");
}
