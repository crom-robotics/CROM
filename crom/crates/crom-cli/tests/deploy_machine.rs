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

#[path = "support/executable.rs"]
mod executable;
use std::os::unix::fs::PermissionsExt;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicU32, Ordering};

const SYSTEM: &str = "\
system: kobuki_nav
domain: 7
start_timeout: 20
environment: robot
build_on: robot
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

// The same system, its packages built here and sent ready to run.
const SYSTEM_HERE: &str = "\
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
";

const PIXI_TOML: &str = "[workspace]\nchannels = [\"https://prefix.dev/robostack-jazzy\", \"conda-forge\"]\n";

// pixi: builds a package into a .conda named as conda names it, lists what the user asked
// for, solves (a lock of the packages of the fixture and of the channel of the manifest, by
// their paths, as pixi writes those of this computer),
// indexes nothing, and installs as the machine does (an environment with a colcon that
// fails while .build_fails is in the home there, a cmake and a crom); what it is asked,
// written down.
const PIXI: &str = r##"#!/bin/bash
[ "$1" = --version ] && { echo "pixi 0.0.9"; exit 0; }
echo "$*" >> "$FAKE_LOG"
case "$1" in
  build)
    path=""; out=""
    while [ $# -gt 0 ]; do case "$1" in --path) path=$2; shift 2 ;; --output-dir) out=$2; shift 2 ;; *) shift ;; esac; done
    [ -f "$FAKE_HOME/.slow" ] && { echo "compiling"; sleep 1.7; }
    name=$(basename "$path"); echo "$name" > "$out/ros-jazzy-${name//_/-}-1.0.0-h0_0.conda" ;;
  list) echo '[{"name":"ros-jazzy-ros-base","version":"0.11.0","kind":"conda"},{"name":"pip","version":"24","kind":"pypi"}]' ;;
  lock) m=""; while [ $# -gt 0 ]; do case "$1" in --manifest-path) m=$2; shift 2 ;; *) shift ;; esac; done
    ch=$(sed -n 's|^channels = \["file://\([^"]*\)".*|\1|p' "$m")
    files=$(ls "$FAKE_HOME"/../fixture/linux-64/*.conda; [ -n "$ch" ] && find "$ch" -name '*.conda' | sort)
    { echo "version: 7"; echo "environments:"; echo "  default:"; echo "    packages:"; echo "      linux-64:"
      for f in $files; do echo "      - conda: $f"; done
      echo "packages:"
      for f in $files; do echo "- conda: $f"; echo "  sha256: $(sha256sum "$f" | cut -d' ' -f1)"; done
    } > "$(dirname "$m")/pixi.lock" ;;
  install) m=""; while [ $# -gt 0 ]; do case "$1" in --manifest-path) m=$2; shift 2 ;; *) shift ;; esac; done
    dir="$(dirname "$m")/.pixi/envs/default"
    mkdir -p "$dir/bin" "$dir/etc/conda/activate.d"
    printf '#!/bin/bash\n[ -f "$HOME/.build_fails" ] && { echo "error: kobuki_driver does not build"; exit 1; }\nmkdir -p install; echo "# setup" > install/setup.bash\n' > "$dir/bin/colcon"
    printf '#!/bin/bash\n' > "$dir/bin/cmake"
    printf '#!/bin/bash\necho "$*" >> "$HOME/crom.log"\n' > "$dir/bin/crom"
    chmod +x "$dir/bin/colcon" "$dir/bin/cmake" "$dir/bin/crom" ;;
esac
exit 0
"##;

// ssh: its options and destination dropped, what is left run here as the machine would.
const SSH: &str = r#"#!/bin/bash
while [ $# -gt 0 ]; do
  case "$1" in
    -o|-p|-l|-i|-F) shift 2 ;;
    -G) echo "hostname kobuki.fake"; exit 0 ;;
    -*) shift ;;
    *) break ;;
  esac
done
shift
[ -f "$FAKE_HOME/.ssh_down" ] && { echo "ssh: connect to host kobuki.fake: timed out" >&2; exit 255; }
export HOME="$FAKE_HOME" PATH="$FAKE_HOME/bin:/usr/bin:/bin"
cd "$HOME"
[ -f "$HOME/.cuts" ] || exec bash -c "$*"
# A link that can be cut: when .ssh_down appears, the session ends as a dropped one does.
bash -c "$*" <&0 &
pid=$!
while kill -0 $pid 2>/dev/null; do
  [ -f "$HOME/.ssh_down" ] && { kill $pid; exit 255; }
  sleep 0.2
done
wait $pid
"#;

// systemctl --user: what it is asked, written down; each unit installed in its own state; a
// unit named in .failing (or `<release> <unit>`) fails when started; .cuts makes a start cut the link for 8 s.
const SYSTEMCTL: &str = r#"#!/bin/bash
echo "$*" >> "$HOME/systemctl.log"
[ "$1" = --user ] && shift
verb=$1; shift
s="$HOME/.units"; mkdir -p "$s"
units_dir="$HOME/.config/systemd/user"
services() { for u in "$units_dir"/crom-*.service; do [ -e "$u" ] || continue; case "$u" in *-reconcile.service) ;; *) basename "$u" ;; esac; done; }
case $verb in
  start)
    for u in $(services); do
      r=$(readlink "$HOME/crom/current" | sed 's|releases/||'); f=$(cat "$HOME/.failing" 2>/dev/null)
      if [ "$f" = "$u" ] || [ "$f" = "$r $u" ]; then echo failed; else echo active; fi > "$s/$u"
    done
    if [ -f "$HOME/.cuts" ]; then touch "$HOME/.ssh_down"; ( sleep 8; rm -f "$HOME/.ssh_down" ) > /dev/null 2>&1 & fi ;;
  stop) for u in $(services) "$@"; do case "$u" in *.service) echo inactive > "$s/$u" ;; esac; done ;;
  enable|disable) for u in "$@"; do echo "${verb}d" > "$s/$u.boot"; done ;;
  is-active)
    case "$1" in
      *.target) a=inactive; for u in $(services); do [ "$(cat "$s/$u" 2>/dev/null)" = active ] && a=active; done ;;
      *) a=$(cat "$s/$1" 2>/dev/null || echo inactive) ;;
    esac
    echo $a; [ $a = active ] ;;
  is-enabled) cat "$s/$1.boot" 2>/dev/null || echo disabled ;;
  show) [ "$2" = NRestarts ] && echo 0 || echo "" ;;
  is-system-running) [ -f "$HOME/.no_systemd" ] && echo offline || echo running ;;
esac
exit 0
"#;

// The lock of the workspace: environment robot, one package of the fixture (`{zlib}`, with
// its SHA-256), as the SBOM and deploy read it.
const LOCK: &str = "version: 6
environments:
  robot:
    channels:
    - url: https://conda.anaconda.org/conda-forge/
    packages:
      linux-64:
      - conda: file://{zlib}
packages:
- conda: file://{zlib}
  sha256: {sha}
  md5: 57aa7f1b4b3a1b8e5c2d9f0e6a7b8c9d
  license: Zlib
";

const JOURNALCTL: &str = "#!/bin/bash\necho \"journal of $*\"\n";

// loginctl: the user lingers, unless .no_systemd says this machine has no systemd for it.
const LOGINCTL: &str = "#!/bin/bash\n[ -f \"$HOME/.no_systemd\" ] && echo no || echo yes\n";

struct Machine {
    dir: PathBuf,
}

// As the init of a container that never collects orphans (that of the CI): what a deploy
// leaves orphaned stays a zombie here, and nothing of a deploy may wait for it to go.
fn orphans_stay_zombies() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    // SAFETY: a plain system call with valid arguments, for this test process only.
    ONCE.call_once(|| assert_eq!(unsafe { libc::prctl(libc::PR_SET_CHILD_SUBREAPER, 1, 0, 0, 0) }, 0));
}

impl Machine {
    fn new() -> Self {
        Self::with(SYSTEM)
    }

    fn with(system: &str) -> Self {
        orphans_stay_zombies();
        static N: AtomicU32 = AtomicU32::new(0);
        let n = N.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!("crom-deploy-machine-{}-{n}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        for (path, text) in [
            ("here/ssh", SSH),
            ("home/bin/systemctl", SYSTEMCTL),
            ("home/bin/journalctl", JOURNALCTL),
            ("home/bin/loginctl", LOGINCTL),
            ("here/pixi", PIXI),
        ] {
            let path = dir.join(path);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            executable::write_executable(&path, text);
        }
        // The workspace deployed from, apart from the machine and this computer's home.
        let ws = dir.join("ws");
        std::fs::create_dir_all(ws.join("src/kobuki_driver")).unwrap();
        std::fs::write(ws.join("crom_system.yaml"), system).unwrap();
        std::fs::write(ws.join("pixi.toml"), PIXI_TOML).unwrap();
        std::fs::create_dir_all(ws.join("src/kobuki_msgs")).unwrap();
        std::fs::write(ws.join("src/kobuki_msgs/package.xml"), "<package><name>kobuki_msgs</name></package>\n")
            .unwrap();
        // The package of the environment, in a channel of files.
        let zlib = dir.join("fixture/linux-64/zlib-1.3.1-h4ab18f5_1.conda");
        std::fs::create_dir_all(zlib.parent().unwrap()).unwrap();
        std::fs::write(&zlib, "zlib").unwrap();
        let sha = crom::release::hash_file(&zlib).unwrap();
        std::fs::write(
            ws.join("pixi.lock"),
            LOCK.replace("{zlib}", &zlib.display().to_string()).replace("{sha}", &sha),
        )
        .unwrap();
        let driver = "<package><name>kobuki_driver</name><depend>kobuki_msgs</depend></package>\n";
        std::fs::write(ws.join("src/kobuki_driver/package.xml"), driver).unwrap();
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
            for unit in ["target", "cromd.service", "driver.service", "lidar.service"] {
                let name =
                    if unit == "target" { "crom-kobuki_nav.target".into() } else { format!("crom-kobuki_nav-{unit}") };
                std::fs::write(release.join("units").join(name), format!("[Unit]\n# release {n}\n")).unwrap();
            }
            std::fs::write(
                release.join("release.txt"),
                format!("release={n}\nsystem=kobuki_nav\nfrom=laptop\nworkspace_version=v{n}\nenvironment=robot\n"),
            )
            .unwrap();
        }
        std::os::unix::fs::symlink("releases/2", root.join("current")).unwrap();
        // Its units installed, as the switch to release 2 left them.
        let units = self.home().join(".config/systemd/user");
        std::fs::create_dir_all(&units).unwrap();
        for u in std::fs::read_dir(root.join("releases/2/units")).unwrap() {
            let u = u.unwrap().path();
            std::fs::copy(&u, units.join(u.file_name().unwrap())).unwrap();
        }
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
            .args(["--file", &self.dir.join("ws/crom_system.yaml").display().to_string()])
            .current_dir(self.dir.join("ws"))
            .env("PATH", path)
            .env("FAKE_HOME", self.home())
            .env("FAKE_LOG", self.dir.join("pixi.log"))
            // This computer's own files (the authority that signs, the routers it knows) in the test.
            .env("HOME", self.dir.join("local"))
            .env_remove("XDG_CONFIG_HOME")
            .env_remove("XDG_STATE_HOME")
            .env_remove("CROM_SECURITY_DIR")
            .env_remove("CROM_ROUTERS_FILE")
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
    m.says("deploy stop", &["kobuki_nav on kobuki: stopped, every unit read back inactive"]);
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
    m.says("deploy rollback", &["went back from release 2 to release 1: every process ran for 5 s"]);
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
    std::fs::write(m.home().join(".failing"), "1 crom-kobuki_nav-driver.service").unwrap();
    let said = m.refuses("deploy rollback", "release 1 did not come up: crom-kobuki_nav-driver.service failed");
    assert!(said.contains("went back to release 2, which runs again"), "the same switch: {said}");
    assert_eq!(m.current(), "releases/2", "back where it was, checked");
}

// D-169: a cut link does not leave a switch half done, a cut switch is finished by the next
// command, and a stop that cannot be read back is never said as done.
#[test]
fn a_switch_outlives_a_cut_link_and_a_cut_switch_is_finished_by_the_next_status() {
    let m = Machine::new();
    m.deployed();
    m.says("deploy start", &["active"]);
    // The link drops for 8 s right after the switch started the release: it goes on there.
    std::fs::write(m.home().join(".cuts"), "").unwrap();
    m.says("deploy rollback", &["went back from release 2 to release 1"]);
    std::fs::remove_file(m.home().join(".cuts")).unwrap();
    assert_eq!(m.current(), "releases/1");
    let journal = std::fs::read_to_string(m.root().join("releases/1/journal")).unwrap();
    assert!(journal.lines().last().unwrap().starts_with("committed from=2 to=1 "), "{journal}");
    // A switch a reboot cut after it started release 2: the next status finishes it, back to 1.
    std::os::unix::fs::symlink("releases/2", m.root().join("switching")).unwrap();
    std::fs::write(m.root().join("releases/2/journal"), "started from=1 to=2 at=1\n").unwrap();
    std::fs::remove_file(m.root().join("current")).unwrap();
    std::os::unix::fs::symlink("releases/2", m.root().join("current")).unwrap();
    m.says("deploy status", &["release 1, from", "last switch: reverted from=1 to=2 ", "restore=restored"]);
    assert_eq!(m.current(), "releases/1");
    assert!(!exists(&m.root().join("switching")), "finished");
    // A stop with the machine out of reach: not known, never stopped.
    std::fs::write(m.home().join(".ssh_down"), "").unwrap();
    m.refuses("deploy stop", "whether kobuki_nav stopped on kobuki is not known");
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
    assert!(said.contains("[1/7] checking the machine ... not ready"), "{said}");
    assert!(!exists(&m.root().join("releases")), "nothing sent: {said}");
    // A machine that cannot be reached: said, nothing else tried.
    std::fs::write(
        m.dir.join("here/ssh"),
        "#!/bin/bash\necho 'ssh: connect to host kobuki.fake: refused' >&2\nexit 255\n",
    )
    .unwrap();
    m.refuses("deploy status", "refused");
}

// Whether the machine is ready apart from what this test makes of it (the kernel, /dev/shm
// and the clock are of the computer that runs it); said when not.
fn ready(m: &Machine) -> bool {
    let (ok, said) = m.crom("doctor");
    if !ok {
        eprintln!("this computer is not a machine ready for a deploy; not tried:\n{said}");
    }
    ok && which("openssl") && which("rsync")
}

fn which(tool: &str) -> bool {
    Command::new("sh").args(["-c", &format!("command -v {tool}")]).output().is_ok_and(|o| o.status.success())
}

#[test]
fn a_whole_deploy_sends_builds_signs_starts_and_keeps_its_releases() {
    let m = Machine::new();
    if !ready(&m) {
        return;
    }
    let said = m.says(
        "deploy",
        &[
            "deploying kobuki_nav to kobuki (crom@kobuki.fake)",
            "[1/7] checking the machine ... ready",
            "[2/7] gathering environment 'robot' for linux-64 ... 1 package, 1 fetched",
            "sending the environment ... 1 of 1 package sent, installed",
            "sending the sources ... sent",
            "building release 1 on the machine ... built",
            "writing the release ... release 1 is ready, signed",
            "[7/7] starting release 1 ... up: every process ran for 5 s",
            "release 1 of kobuki_nav is on kobuki",
        ],
    );
    assert!(!said.contains("        warn "), "{said}");
    let release = m.root().join("releases/1");
    assert_eq!(m.current(), "releases/1");
    for file in [
        ".good",
        "release.txt",
        "sbom.spdx.json",
        "install/setup.bash",
        "src/crom_system.yaml",
        "src/src/kobuki_driver/package.xml",
    ] {
        assert!(exists(&release.join(file)), "{file} in the release");
    }
    assert!(exists(&m.root().join("trust/ca.pem")), "the machine trusts the authority from now on");
    assert!(!exists(&m.root().join("deploying")), "the lock is given back");
    // Its router is written down here: this computer sees it from now on.
    let routers = std::fs::read_to_string(m.dir.join("local/.config/crom/routers")).unwrap_or_default();
    assert_eq!(routers, "7 tcp/kobuki.fake:7447 kobuki\n");
    m.says("deploy status", &["release 1, from", "signature: valid, by the authority it trusts", "1 good, current"]);

    // Again: the environment is there and its package kept here, only the sources go.
    let said = m.says(
        "deploy",
        &["1 package, 0 fetched", "sending the environment ... already there", "release 2 of kobuki_nav"],
    );
    let installs = std::fs::read_to_string(m.dir.join("pixi.log")).unwrap_or_default();
    assert_eq!(installs.lines().filter(|l| l.starts_with("install")).count(), 1, "{said}");
    assert_eq!(m.current(), "releases/2");

    // A build that fails: said with its last lines, the release set apart, the old one runs on.
    std::fs::write(m.home().join(".build_fails"), "").unwrap();
    let said = m.refuses("deploy", "the build failed on kobuki; its last lines:");
    assert!(said.contains("kobuki_driver does not build"), "{said}");
    assert_eq!(m.current(), "releases/2");
    let failed = std::fs::read_dir(m.root().join("releases")).unwrap().filter_map(Result::ok);
    assert!(failed.into_iter().any(|e| e.file_name().to_string_lossy().starts_with("3-failed-")));
    std::fs::remove_file(m.home().join(".build_fails")).unwrap();

    // One that does not come up: back to the good one before it, which runs again.
    std::fs::write(m.home().join(".failing"), "3 crom-kobuki_nav-lidar.service").unwrap();
    let said = m.refuses("deploy", "did not come up: crom-kobuki_nav-lidar.service failed or was started again");
    assert!(said.contains("went back to release 2, which runs again"), "{said}");
    assert_eq!(m.current(), "releases/2");
    assert!(!exists(&m.root().join("deploying")), "the lock is given back after a failure too");
}

#[test]
fn built_here_only_what_changed_is_built_again_and_sent_ready_to_run() {
    let m = Machine::with(SYSTEM_HERE);
    if !ready(&m) {
        return;
    }
    let pixi = || std::fs::read_to_string(m.dir.join("pixi.log")).unwrap_or_default();
    m.says(
        "deploy",
        &[
            "[2/8] building the packages here for linux-64 ... 2 conda packages, 2 built again",
            "[3/8] gathering environment 'robot' for linux-64 ... 3 packages, 3 fetched",
            "[4/8] sending the environment ... 3 of 3 packages sent, installed",
            "[6/8] putting release 1 together ... together",
            "release 1 of kobuki_nav is on kobuki",
        ],
    );
    let built: Vec<String> = pixi().lines().filter(|l| l.starts_with("build")).map(str::to_string).collect();
    assert_eq!(built.len(), 2, "{built:?}");
    assert!(built[0].contains("manifests/kobuki_msgs") && built[1].contains("manifests/kobuki_driver"), "in order");
    assert!(exists(&m.root().join("tools/pixi")), "pixi went");
    assert!(exists(&m.root().join("channel/linux-64/zlib-1.3.1-h4ab18f5_1.conda")), "the channel keeps the packages");
    assert!(
        exists(&m.root().join("releases/1/env/activate.sh"))
            && exists(&m.root().join("releases/1/src/crom_system.yaml"))
    );
    let manifest =
        std::fs::read_to_string(m.dir.join("ws/build/crom_deploy/packages/pack/linux-64/pixi.toml")).unwrap();
    assert!(
        manifest.contains("ros-jazzy-ros-base = \"==0.11.0\"") && manifest.contains("ros-jazzy-kobuki-driver = \"*\""),
        "{manifest}"
    );
    assert!(!manifest.contains("pip"), "only conda packages: {manifest}");

    // Nothing changed: nothing built, the same pack, nothing sent but the sources.
    m.says(
        "deploy",
        &["2 conda packages, 0 built again", "3 packages, 0 fetched", "sending the environment ... already there"],
    );
    assert_eq!(pixi().lines().filter(|l| l.starts_with("build")).count(), 4, "pixi is asked, its cache keeps them");

    // A message changes: it and what depends on it are built again.
    std::fs::write(m.dir.join("ws/src/kobuki_msgs/Status.msg"), "uint8 battery\n").unwrap();
    m.says("deploy", &["2 conda packages, 2 built again", "release 3 of kobuki_nav is on kobuki"]);
    assert_eq!(m.current(), "releases/3");
}

#[test]
fn a_secured_system_takes_its_certificates_and_who_may_do_what() {
    let secured = SYSTEM.replace(
        "machines:\n",
        "security: on\naccess:\n  laptop:\n    publish: [/goal_pose]\n    subscribe: [/odom]\nmachines:\n",
    );
    let m = Machine::with(&secured);
    if !ready(&m) {
        return;
    }
    m.says("deploy", &["release 1 is ready, signed", "release 1 of kobuki_nav is on kobuki"]);
    let security = m.root().join("releases/1/security");
    for file in ["ca.pem", "machine.pem", "machine.key", "access.json5", "access.txt"] {
        assert!(exists(&security.join(file)), "{file} in the release");
    }
    let mode = |f: &str| std::fs::metadata(security.join(f)).unwrap().permissions().mode() & 0o777;
    assert_eq!((mode(""), mode("machine.key")), (0o700, 0o600), "only for its user");
    let rules = std::fs::read_to_string(security.join("access.txt")).unwrap();
    assert!(rules.contains("laptop") && rules.contains("/goal_pose"), "{rules}");
    // The configurations are made there, by the crom of the release.
    let asked = std::fs::read_to_string(m.home().join("crom.log")).unwrap_or_default();
    assert!(asked.contains("security enable"), "{asked}");
    // Here, the authority and the certificate of the machine, kept for the next release.
    let mine = m.dir.join("local/.config/crom/security");
    assert!(exists(&mine.join("ca.pem")) && exists(&mine.join("ca.key")), "the authority of this user");
    let again = m.says("deploy", &["release 2 of kobuki_nav is on kobuki"]);
    let first = std::fs::read(security.join("machine.pem")).unwrap();
    let second = std::fs::read(m.root().join("releases/2/security/machine.pem")).unwrap();
    assert_eq!(first, second, "the same certificate for the same machine: {again}");
}

// D-149: what a console reads, as JSON: the machines, whether one can take the system, what
// runs there, and a deploy or a rollback as it goes, an event a line, ending in how it ended.
#[test]
fn what_a_console_reads_of_a_deploy_is_said_as_json() {
    use crom_cli::json::{parse, Value};
    let m = Machine::new();
    let one = |words: &str| {
        let (ok, said) = m.crom(words);
        let first = said.lines().next().unwrap_or_default().to_string();
        (ok, parse(&first).unwrap_or_else(|e| panic!("crom {words}: {e}: {said}")))
    };
    let (ok, targets) = one("deploy check --no-check --json");
    assert!(ok);
    assert_eq!(targets.get("system").and_then(Value::as_str), Some("kobuki_nav"));
    assert_eq!(targets.get("checked"), Some(&Value::Null));
    let machines = targets.get("machines").and_then(Value::as_list).unwrap();
    assert_eq!(machines[0].get("ssh").and_then(Value::as_str), Some("crom@kobuki.fake"));
    let processes: Vec<&str> =
        machines[0].get("processes").and_then(Value::as_list).unwrap().iter().filter_map(Value::as_str).collect();
    assert_eq!(processes, ["driver", "lidar"]);
    // Nothing yet.
    let (ok, status) = one("deploy status --json");
    assert!(ok);
    assert_eq!(status.get("release"), Some(&Value::Null));
    assert_eq!(status.get("releases").and_then(Value::as_list).map(<[Value]>::len), Some(0));
    // Deployed and started: the release, its units, those kept.
    m.deployed();
    m.says("deploy start", &["active"]);
    let (_, status) = one("deploy status --json");
    assert_eq!(status.get("release"), Some(&Value::Int(2)));
    assert_eq!(status.get("from").and_then(Value::as_str), Some("laptop"));
    assert_eq!(status.get("signature").and_then(Value::as_str), Some("none"));
    assert_eq!(status.get("active").and_then(Value::as_str), Some("active"));
    let units = status.get("units").and_then(Value::as_list).unwrap();
    assert!(
        units.iter().any(|u| u.get("unit").and_then(Value::as_str) == Some("crom-kobuki_nav-driver.service")
            && u.get("restarts") == Some(&Value::Int(0))),
        "{}",
        status.line()
    );
    let kept = status.get("releases").and_then(Value::as_list).unwrap();
    assert_eq!(kept.len(), 2);
    assert_eq!(kept[1].get("current"), Some(&Value::Bool(true)));
    // A rollback, an event a line: it starts, says, and ends in the release that runs.
    let (ok, said) = m.crom("deploy rollback --json");
    assert!(ok, "{said}");
    let events: Vec<Value> = said.lines().filter(|l| l.starts_with('{')).map(|l| parse(l).unwrap()).collect();
    assert_eq!(events[0].get("event").and_then(Value::as_str), Some("start"));
    assert_eq!(events.last().unwrap().get("event").and_then(Value::as_str), Some("done"));
    assert_eq!(events.last().unwrap().get("release"), Some(&Value::Int(1)));
    // One that cannot go on ends in `failed`, with why; the command fails too.
    let (ok, said) = m.crom("deploy rollback --json");
    assert!(!ok);
    let last = said.lines().rfind(|l| l.starts_with('{')).map(|l| parse(l).unwrap()).unwrap();
    assert_eq!(last.get("event").and_then(Value::as_str), Some("failed"));
    assert!(last.get("why").and_then(Value::as_str).unwrap().contains("nothing to go back to"), "{said}");
    // The doctor, check by check; a machine that cannot take it, not ready, and no deploy.
    std::fs::write(m.home().join(".no_systemd"), "").unwrap();
    let (ok, doctor) = one("doctor --json");
    assert!(!ok);
    assert_eq!(doctor.get("ready"), Some(&Value::Bool(false)));
    let checks = doctor.get("checks").and_then(Value::as_list).unwrap();
    assert!(checks.iter().any(|c| c.get("level").and_then(Value::as_str) == Some("fail")
        && c.get("text").and_then(Value::as_str).unwrap().contains("systemd does not run services")));
    let (ok, said) = m.crom("deploy --no-check --json");
    assert!(!ok);
    let events: Vec<Value> = said.lines().filter(|l| l.starts_with('{')).map(|l| parse(l).unwrap()).collect();
    let words: Vec<&str> = events.iter().filter_map(|e| e.get("event").and_then(Value::as_str)).collect();
    assert_eq!(&words[..3], ["start", "step", "stepped"], "{said}");
    assert_eq!(events[1].get("what").and_then(Value::as_str), Some("checking the machine"));
    assert_eq!(events[2].get("said").and_then(Value::as_str), Some("not ready"));
    assert_eq!(words.last(), Some(&"failed"));
}

// How far a long step is, while it goes: the packages built, the processes that run.
#[test]
fn a_long_step_says_how_far_it_is() {
    use crom_cli::json::{parse, Value};
    let m = Machine::with(SYSTEM_HERE);
    if !ready(&m) {
        return;
    }
    std::fs::write(m.home().join(".slow"), "").unwrap();
    let said = m.says("deploy --no-check --json", &[]);
    let events: Vec<Value> = said.lines().filter(|l| l.starts_with('{')).map(|l| parse(l).unwrap()).collect();
    let word = |e: &Value, k: &str| e.get(k).and_then(Value::as_str).unwrap_or("").to_string();
    let int = |e: &Value, k: &str| match e.get(k) {
        Some(Value::Int(n)) => *n,
        other => panic!("{k}: {other:?} in {}", e.line()),
    };
    let progress: Vec<&Value> = events.iter().filter(|e| word(e, "event") == "progress").collect();
    let built: Vec<_> = progress
        .iter()
        .filter(|e| int(e, "n") == 2)
        .map(|e| (int(e, "done"), int(e, "total"), word(e, "unit"), word(e, "what")))
        .collect();
    let at = |n: i64, what: &str| (n, 2, "packages".to_string(), what.to_string());
    assert!(built.contains(&at(0, "kobuki_msgs")) && built.contains(&at(1, "kobuki_driver")), "{said}");
    // cromd and the driver, then the seconds they must keep running.
    let up: Vec<&&Value> = progress.iter().filter(|e| int(e, "n") == 8).collect();
    assert!(!up.is_empty(), "{said}");
    for e in &up {
        assert_eq!((int(e, "done"), int(e, "total"), word(e, "unit").as_str()), (2, 2, "processes"), "{said}");
        assert!(word(e, "what").starts_with("steady for ") && word(e, "what").ends_with(" of 5 s"), "{said}");
    }
    // Always inside its step.
    let mut step = None;
    for e in &events {
        match word(e, "event").as_str() {
            "step" => step = Some(int(e, "n")),
            "stepped" => step = None,
            "progress" => assert_eq!(Some(int(e, "n")), step, "{said}"),
            _ => {}
        }
    }
    // For a person, in a file: a deploy this short says no more than it did.
    let text = m.says("deploy --no-check", &["building the packages here for linux-64 ... 2 conda packages"]);
    assert!(!text.contains('\r') && !text.contains(" of 2 packages"), "{text}");
}
