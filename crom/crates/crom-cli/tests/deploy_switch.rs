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

//! The switch of releases as a transaction (D-169), run as the machine runs it: the program
//! `crom-switch` with a `systemctl` that keeps each unit in files (and fails, or reboots the
//! machine, when told, after a given step of the journal), and a monotonic clock that only
//! `sleep` moves. Whatever fails, and wherever, a switch ends in the old release verified,
//! the new one verified, or an explicit need of intervention, and a cut one is finished.

#[path = "support/executable.rs"]
mod executable;
use crom_cli::deploy::start::Came;
use crom_cli::deploy::switch::{self, Back, Ended, Outcome, Stop};
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicU32, Ordering};

const PREFIX: &str = "crom-s";

// systemctl --user: each unit in files under $HOME/.units (state, restarts, since). The
// release that runs is where `current` points. `.failing` names `<release> <unit>` that fails
// when started; `.dies` `<release> <unit> <hundredths>`, a unit that systemd restarts that
// long after it started; `.sticks` a unit a stop does not stop; `.bus_down` a systemd that
// does not answer. `.fault` `<step> systemctl|reboot` acts on the first call after the switch
// wrote that step: the call fails, or the machine reboots (the switch dies with every unit).
const SYSTEMCTL: &str = r#"#!/bin/bash
echo "$*" >> "$HOME/systemctl.log"
[ "$1" = --user ] && shift
verb=$1; shift
s="$HOME/.units"; mkdir -p "$s"
root="$HOME/crom"; units_dir="$HOME/.config/systemd/user"
now() { local up; read -r up _ < "$CROM_UPTIME_FILE"; up=${up/./}; echo $((10#$up)); }
release=$(readlink "$root/current" 2>/dev/null | sed 's|releases/||')
if [ -f "$HOME/.fault" ] && [ -L "$root/switching" ]; then
  read -r step kind < "$HOME/.fault"
  last=$(tail -n 1 "$root/switching/journal" 2>/dev/null | cut -d' ' -f1)
  if [ "$last" = "$step" ]; then
    rm -f "$HOME/.fault"
    if [ "$kind" = reboot ]; then
      for f in "$s"/*.state; do [ -e "$f" ] && echo inactive > "$f"; done
      echo rebooted >> "$HOME/systemctl.log"
      kill -9 -"$(ps -o pgid= $$ | tr -d ' ')"
    fi
    exit 1
  fi
fi
[ -f "$HOME/.bus_down" ] && exit 1
# A unit of `.dies` is started again by systemd once its time came.
died() {
  [ -f "$HOME/.dies" ] && [ "$(cat "$s/$1.state" 2>/dev/null)" = active ] || return 0
  while read -r r unit after; do
    if [ "$unit" = "$1" ] && [ "$r" = "$(cat "$s/$1.release")" ] && [ $(( $(now) - $(cat "$s/$1.since") )) -ge "$after" ]; then
      echo 1 > "$s/$1.restarts"
    fi
  done < "$HOME/.dies"
}
units() { for u in "$units_dir/$PREFIX"-*.service; do [ -e "$u" ] || continue; case "$u" in *-reconcile.service) ;; *) basename "$u" ;; esac; done; }
case $verb in
  start)
    for u in $(units); do
      if grep -qx "$release $u" "$HOME/.failing" 2>/dev/null; then echo failed > "$s/$u.state"; else echo active > "$s/$u.state"; fi
      echo 0 > "$s/$u.restarts"; now > "$s/$u.since"; echo "$release" > "$s/$u.release"
    done ;;
  stop)
    for u in "$@" $(units); do
      case "$u" in *.service) grep -qx "$u" "$HOME/.sticks" 2>/dev/null || echo inactive > "$s/$u.state" ;; esac
    done ;;
  enable|disable) for u in "$@"; do echo "$verb" > "$s/$u.boot"; done ;;
  is-active)
    u=$1; a=$(cat "$s/$u.state" 2>/dev/null || echo inactive)
    died "$u"; echo "$a"; [ "$a" = active ] ;;
  show) u=${@: -1}; died "$u"; cat "$s/$u.restarts" 2>/dev/null || echo 0 ;;
  is-enabled) cat "$s/$1.boot" 2>/dev/null || echo disabled ;;
esac
exit 0
"#;

// sleep: the clock of the machine moves, nothing waits.
const SLEEP: &str = r#"#!/bin/bash
read -r up _ < "$CROM_UPTIME_FILE"; up=${up/./}
add=$(awk -v s="$1" 'BEGIN { printf "%d", s * 100 }')
t=$((10#$up + add)); printf '%d.%02d 0\n' $((t / 100)) $((t % 100)) > "$CROM_UPTIME_FILE"
"#;

const JOURNALCTL: &str = "#!/bin/bash\necho \"journal of $*\"\n";

struct Robot {
    dir: PathBuf,
}

impl Robot {
    // A machine with release 1 good and running, and release 2 written, not started.
    fn new() -> Robot {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = std::env::temp_dir().join(format!(
            "crom-deploy-switch-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        for (path, text) in [("bin/systemctl", SYSTEMCTL), ("bin/sleep", SLEEP), ("bin/journalctl", JOURNALCTL)] {
            let p = dir.join(path);
            std::fs::create_dir_all(p.parent().unwrap()).unwrap();
            executable::write_executable(&p, text);
        }
        let switch = dir.join("crom").join(switch::SWITCH);
        std::fs::create_dir_all(switch.parent().unwrap()).unwrap();
        executable::write_executable(&switch, &switch::program());
        std::fs::write(dir.join("uptime"), "1000.00 0\n").unwrap();
        let r = Robot { dir };
        r.release(1);
        r.release(2);
        std::fs::write(r.root().join("releases/1/.good"), "").unwrap();
        r.run("switch 1 5");
        assert_eq!(r.current(), "releases/1");
        std::fs::write(r.dir.join("systemctl.log"), "").unwrap();
        r
    }

    fn root(&self) -> PathBuf {
        self.dir.join("crom")
    }

    // Release `n`: the daemon and a process, the target, the reconcile unit, its environment.
    fn release(&self, n: u32) {
        let r = self.root().join("releases").join(n.to_string());
        std::fs::create_dir_all(r.join("units")).unwrap();
        std::fs::create_dir_all(r.join("env")).unwrap();
        std::fs::write(r.join("env/.complete"), "").unwrap();
        for u in ["crom-s.target", "crom-s-cromd.service", "crom-s-p.service", "crom-s-reconcile.service"] {
            std::fs::write(r.join("units").join(u), format!("[Unit]\nDescription={u} of release {n}\n")).unwrap();
        }
        std::fs::write(r.join(switch::START), "leader=\nclosed=no\nstart_timeout=10\n").unwrap();
    }

    // `crom-switch <words>` as the machine runs it, in a session of its own (a reboot kills
    // it whole): what it said.
    fn run(&self, words: &str) -> String {
        let out = Command::new("setsid")
            .arg("-w")
            .arg(self.root().join(switch::SWITCH))
            .arg(self.root())
            .arg(PREFIX)
            .args(words.split_whitespace())
            .env("PATH", format!("{}:/usr/bin:/bin", self.dir.join("bin").display()))
            .env("HOME", &self.dir)
            .env("PREFIX", PREFIX)
            .env("CROM_UPTIME_FILE", self.dir.join("uptime"))
            .env_remove("XDG_CONFIG_HOME")
            .output()
            .unwrap();
        String::from_utf8_lossy(&out.stdout).into_owned()
    }

    fn current(&self) -> String {
        std::fs::read_link(self.root().join("current")).map(|p| p.display().to_string()).unwrap_or_default()
    }

    fn state(&self, unit: &str) -> String {
        std::fs::read_to_string(self.dir.join(".units").join(format!("{unit}.state"))).unwrap_or_default().trim().into()
    }

    fn running(&self, n: u32) -> bool {
        ["crom-s-cromd.service", "crom-s-p.service"].iter().all(|u| {
            self.state(u) == "active"
                && std::fs::read_to_string(self.dir.join(".units").join(format!("{u}.release")))
                    .unwrap_or_default()
                    .trim()
                    == n.to_string()
        })
    }

    fn installed(&self, n: u32) -> bool {
        let units = self.dir.join(".config/systemd/user");
        ["crom-s.target", "crom-s-cromd.service", "crom-s-p.service"]
            .iter()
            .all(|u| std::fs::read_to_string(units.join(u)).unwrap_or_default().ends_with(&format!("of release {n}\n")))
    }

    fn journal(&self, n: u32) -> String {
        std::fs::read_to_string(self.root().join(format!("releases/{n}/journal"))).unwrap_or_default()
    }

    fn open(&self) -> bool {
        self.root().join("switching").symlink_metadata().is_ok()
    }

    fn mark(&self, file: &str, text: &str) {
        std::fs::write(self.dir.join(file), text).unwrap();
    }

    fn boot(&self) -> String {
        std::fs::read_to_string(self.dir.join(".units/crom-s.target.boot")).unwrap_or_default().trim().into()
    }
}

impl Drop for Robot {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

// One of the three ends a switch may have; anything else fails the test.
fn settled(r: &Robot, to: u32, from: u32, ended: &Ended, case: &str) -> &'static str {
    assert!(!r.open(), "{case}: the switch is left open");
    match ended.outcome {
        Outcome::Committed => {
            assert_eq!(r.current(), format!("releases/{to}"), "{case}");
            assert!(r.running(to) && r.installed(to), "{case}: the new release runs, verified");
            assert!(r.root().join(format!("releases/{to}/.good")).exists(), "{case}");
            assert!(r.journal(to).lines().last().unwrap().starts_with("committed "), "{case}");
            "new"
        }
        Outcome::Reverted(Back::Restored) => {
            assert_eq!(r.current(), format!("releases/{from}"), "{case}");
            assert!(r.running(from) && r.installed(from), "{case}: the old release runs, verified");
            assert!(r.journal(to).lines().last().unwrap().contains("restore=restored"), "{case}");
            assert_eq!(r.boot(), "enable", "{case}: what runs starts at boot");
            "old"
        }
        Outcome::Reverted(_) | Outcome::Stopped(_) => "intervention",
        Outcome::Unknown | Outcome::Nothing => panic!("{case}: no end said: {ended:?}"),
    }
}

#[test]
fn a_good_release_is_committed_after_five_seconds_of_the_monotonic_clock() {
    let r = Robot::new();
    let said = r.run(&switch::to(2, 5));
    let ended = Ended::read(&said);
    assert_eq!(ended.outcome, Outcome::Committed, "{said}");
    assert_eq!((ended.from, ended.to, ended.trial.clone()), (Some(1), Some(2), Some(Came::Up)));
    let journal = r.journal(2);
    let steps: Vec<&str> = journal.lines().map(|l| l.split(' ').next().unwrap()).collect();
    assert_eq!(steps, ["prepared", "stopped", "switched", "started", "verified", "committed"]);
    assert!(r.journal(2).lines().all(|l| l.contains(" from=1 to=2 at=")), "{}", r.journal(2));
    assert!(said.contains("up=2 state=- steady=4"), "it says how far it is: {said}");
    assert_eq!(r.boot(), "enable");
    // While it was open nothing started at boot; the boot unit finishes what a reboot cuts.
    let log = std::fs::read_to_string(r.dir.join("systemctl.log")).unwrap();
    assert!(log.find("disable crom-s.target").unwrap() < log.find("start crom-s.target").unwrap(), "{log}");
    assert!(log.contains("enable crom-s-reconcile.service"), "{log}");
}

#[test]
fn steady_is_five_seconds_from_the_first_good_reading_not_five_readings() {
    // A process systemd starts again 4.9 s after it came up: the release is not good.
    let r = Robot::new();
    r.mark(".dies", "2 crom-s-p.service 490\n");
    let ended = Ended::read(&r.run(&switch::to(2, 5)));
    assert_eq!(ended.trial, Some(Came::Failed("crom-s-p.service".into())));
    assert_eq!(settled(&r, 2, 1, &ended, "4.9 s"), "old");
    // At 5.1 s it already was.
    let r = Robot::new();
    r.mark(".dies", "2 crom-s-p.service 510\n");
    let ended = Ended::read(&r.run(&switch::to(2, 5)));
    assert_eq!(settled(&r, 2, 1, &ended, "5.1 s"), "new");
}

#[test]
fn a_release_that_does_not_come_up_goes_back_to_the_old_one_checked_as_a_deploy_checks() {
    let r = Robot::new();
    r.mark(".failing", "2 crom-s-p.service\n");
    let said = r.run(&switch::to(2, 5));
    let ended = Ended::read(&said);
    assert_eq!(settled(&r, 2, 1, &ended, "failing"), "old");
    assert_eq!(ended.trial, Some(Came::Failed("crom-s-p.service".into())));
    assert_eq!(ended.back, Some(Came::Up), "the old release was waited for: {said}");
    assert_eq!(ended.unit.as_deref(), Some("crom-s-p.service"));
    assert!(ended.log.iter().any(|l| l.contains("journal of --user -u crom-s-p.service")), "{said}");
    assert!(r.root().join("releases/2/.bad").exists() && r.root().join("releases/2/start.log").exists());
    let journal = r.journal(2);
    let steps: Vec<&str> = journal.lines().map(|l| l.split(' ').next().unwrap()).collect();
    assert_eq!(steps, ["prepared", "stopped", "switched", "started", "reverting", "reverted"]);
}

// Verifies TL-3.
#[test]
fn an_old_release_that_comes_up_and_dies_a_second_later_is_not_called_restored() {
    let r = Robot::new();
    r.mark(".failing", "2 crom-s-p.service\n");
    r.mark(".dies", "1 crom-s-p.service 100\n");
    let said = r.run(&switch::to(2, 5));
    let ended = Ended::read(&said);
    assert_eq!(ended.outcome, Outcome::Reverted(Back::Failed), "{said}");
    assert_eq!(ended.back, Some(Came::Failed("crom-s-p.service".into())));
    assert_eq!(settled(&r, 2, 1, &ended, "dies"), "intervention");
    assert_eq!(r.boot(), "disable", "what is known not to run is not started at boot");
}

#[test]
fn without_a_good_release_before_a_failed_one_leaves_the_system_stopped_and_says_how() {
    let r = Robot::new();
    std::fs::remove_file(r.root().join("releases/1/.good")).unwrap();
    r.mark(".failing", "2 crom-s-p.service\n");
    let ended = Ended::read(&r.run(&switch::to(2, 5)));
    assert_eq!(ended.outcome, Outcome::Stopped(Stop::Stopped));
    assert!(!r.open() && r.journal(2).lines().last().unwrap().starts_with("stopped-unverified "));
    // A unit that does not stop: said, never assumed.
    let r = Robot::new();
    std::fs::remove_file(r.root().join("releases/1/.good")).unwrap();
    r.mark(".failing", "2 crom-s-cromd.service\n");
    r.mark(".sticks", "crom-s-p.service\n");
    let ended = Ended::read(&r.run(&switch::to(2, 5)));
    assert_eq!(ended.outcome, Outcome::Stopped(Stop::Failed));
}

#[test]
fn a_stop_is_read_back_from_the_units() {
    let r = Robot::new();
    assert!(r.run("stop").contains("stop=stopped"));
    assert_eq!(r.state("crom-s-p.service"), "inactive");
    r.run("start");
    r.mark(".sticks", "crom-s-p.service\n");
    assert!(r.run("stop").contains("stop=failed"), "one still runs");
    std::fs::remove_file(r.dir.join(".sticks")).unwrap();
    r.mark(".bus_down", "");
    assert!(r.run("stop").contains("stop=unknown"), "systemd does not answer");
    std::fs::remove_file(r.dir.join(".bus_down")).unwrap();
    // A start is waited for as a deploy waits.
    let came: String = r.run("start").lines().filter_map(|l| l.strip_prefix("came.")).collect();
    assert_eq!(came, "good=yes");
}

#[test]
fn rollback_is_the_same_switch_to_the_good_release_before() {
    let r = Robot::new();
    assert_eq!(Ended::read(&r.run(&switch::to(2, 5))).outcome, Outcome::Committed);
    let ended = Ended::read(&r.run("rollback 5"));
    assert_eq!((settled(&r, 1, 2, &ended, "rollback"), ended.from, ended.to), ("new", Some(2), Some(1)));
    assert!(r.run("rollback 5").contains("previous=none"), "nothing before the oldest");
    // Back to one that does not come up: back again to where it was.
    assert_eq!(Ended::read(&r.run(&switch::to(2, 5))).outcome, Outcome::Committed);
    r.mark(".failing", "1 crom-s-p.service\n");
    let ended = Ended::read(&r.run("rollback 5"));
    assert_eq!(settled(&r, 1, 2, &ended, "rollback to a bad one"), "old");
    assert_eq!(r.current(), "releases/2");
    // A good release whose environment is gone is not gone back to.
    std::fs::remove_file(r.root().join("releases/1/env/.complete")).unwrap();
    assert!(r.run("rollback 5").contains("previous=none"));
}

#[test]
fn one_switch_at_a_time_and_none_while_one_is_open() {
    let r = Robot::new();
    std::os::unix::fs::symlink("releases/2", r.root().join("switching")).unwrap();
    std::fs::write(r.root().join("releases/2/journal"), "started from=1 to=2 at=1\n").unwrap();
    assert!(r.run(&switch::to(2, 5)).contains("open=yes"), "an open switch is finished first");
    assert!(r.run("state").contains("open=yes"));
    // Held by a switch that runs: busy. Held by one that died: taken.
    let lock = r.root().join(".switch.lock");
    std::fs::create_dir_all(&lock).unwrap();
    let mut held = Command::new("bash").args(["-c", "exec -a crom-switch sleep 5"]).spawn().unwrap();
    std::fs::write(lock.join("pid"), held.id().to_string()).unwrap();
    std::thread::sleep(std::time::Duration::from_millis(200));
    assert!(r.run("reconcile").contains("busy=yes"));
    let _ = held.kill();
    let _ = held.wait();
    assert!(lock.exists(), "a dead switch's lock stays until the next one takes it");
    let ended = Ended::read(&r.run("reconcile"));
    assert_eq!(ended.reconciled.as_deref(), Some("started"));
    assert_eq!(settled(&r, 2, 1, &ended, "reconciled"), "old");
    assert!(r.run("reconcile").contains("outcome=none"), "nothing left to finish");
    assert!(!lock.exists(), "a switch gives its lock back");
}

// Verifies TL-3.
#[test]
fn a_fault_after_any_step_twice_in_a_row_ends_verified_old_verified_new_or_intervention() {
    let mut cases = 0;
    let mut ends = Vec::new();
    for step in ["prepared", "stopped", "switched", "started", "verified", "reverting"] {
        for kind in ["systemctl", "reboot"] {
            let r = Robot::new();
            let mut from = 1;
            for (attempt, to) in [2u32, 3].iter().enumerate() {
                let case = format!("{kind} after {step}, attempt {}", attempt + 1);
                r.release(*to);
                if step == "reverting" {
                    r.mark(".failing", &format!("{to} crom-s-p.service\n"));
                }
                r.mark(".fault", &format!("{step} {kind}\n"));
                let mut said = r.run(&switch::to(*to, 5));
                if kind == "reboot"
                    && std::fs::read_to_string(r.dir.join("systemctl.log")).unwrap().contains("rebooted")
                {
                    // The machine came back: the boot unit finishes the switch.
                    assert!(r.open(), "{case}: a reboot leaves the switch open");
                    said = r.run("reconcile");
                    std::fs::write(r.dir.join("systemctl.log"), "").unwrap();
                }
                let _ = std::fs::remove_file(r.dir.join(".failing"));
                let ended = Ended::read(&said);
                let end = settled(&r, *to, from, &ended, &case);
                ends.push(format!("{kind} {step} {end}"));
                match end {
                    "new" => from = *to,
                    "old" => {}
                    _ => {
                        // Said as needing someone; then made right by hand for the next attempt.
                        assert!(
                            matches!(
                                ended.outcome,
                                Outcome::Reverted(Back::Failed | Back::Unknown) | Outcome::Stopped(_)
                            ),
                            "{case}: {said}"
                        );
                        r.run("stop");
                        std::fs::remove_file(r.root().join("current")).unwrap();
                        std::os::unix::fs::symlink(format!("releases/{from}"), r.root().join("current")).unwrap();
                        assert!(r.run("start").contains("came.good=yes"), "{case}: by hand");
                    }
                }
                cases += 1;
            }
        }
    }
    assert_eq!(cases, 24);
    // What each fault comes to, the same both times: a failed step goes back, a reboot is
    // finished at boot (back, or committed once verified), a failure while going back is said.
    let expected = [
        "systemctl prepared new",
        "reboot prepared old",
        "systemctl stopped old",
        "reboot stopped old",
        "systemctl switched old",
        "reboot switched old",
        "systemctl started new",
        "reboot started old",
        "systemctl verified new",
        "reboot verified new",
        "systemctl reverting intervention",
        "reboot reverting old",
    ];
    for e in expected {
        assert_eq!(ends.iter().filter(|x| *x == e).count(), 2, "{e} twice in {ends:?}");
    }
}

#[test]
fn a_committed_release_is_kept_with_the_last_good_ones_and_the_rest_goes() {
    let r = Robot::new();
    let root = r.root();
    let env = |n: u32, e: &str| {
        let link = root.join(format!("releases/{n}/env"));
        let _ = std::fs::remove_dir_all(&link);
        std::fs::create_dir_all(root.join("envs").join(e)).unwrap();
        std::fs::write(root.join("envs").join(e).join(".complete"), "").unwrap();
        std::os::unix::fs::symlink(format!("../../envs/{e}"), link).unwrap();
    };
    std::fs::create_dir_all(root.join("envs/unused")).unwrap();
    // Good ones 1..=7 (old and mid environments), a bad one, a failed build, the new one, and
    // one being written after it.
    for n in 1..=11 {
        r.release(n);
        env(
            n,
            if n < 3 {
                "old"
            } else if n < 10 {
                "mid"
            } else {
                "new"
            },
        );
        if n <= 7 {
            std::fs::write(root.join(format!("releases/{n}/.good")), "").unwrap();
        }
    }
    std::fs::write(root.join("releases/8/.bad"), "").unwrap();
    std::fs::create_dir_all(root.join("releases/9-failed-1700000000")).unwrap();
    assert_eq!(Ended::read(&r.run(&switch::to(10, 5))).outcome, Outcome::Committed);
    let mut left: Vec<String> = std::fs::read_dir(root.join("releases"))
        .unwrap()
        .map(|e| e.unwrap().file_name().into_string().unwrap())
        .collect();
    left.sort_by_key(|n| n.parse::<u32>().unwrap_or(u32::MAX));
    // The last five good ones (7 is gone back to: kept; 10 is good now), and 11.
    assert_eq!(left, ["4", "5", "6", "7", "10", "11"]);
    let mut envs: Vec<String> =
        std::fs::read_dir(root.join("envs")).unwrap().map(|e| e.unwrap().file_name().into_string().unwrap()).collect();
    envs.sort();
    assert_eq!(envs, ["mid", "new"], "environments no release uses go");
}

#[test]
fn what_the_switch_says_is_read() {
    let ended = Ended::read("from=1\nto=2\nwhy=release 2 did not come up\ntrial.failed=crom-s-p.service\nunit=crom-s-p.service\nlog a\nlog b\nback.good=yes\noutcome=reverted\nrestore=restored\n");
    assert_eq!(ended.outcome, Outcome::Reverted(Back::Restored));
    assert_eq!((ended.from, ended.to), (Some(1), Some(2)));
    assert_eq!(ended.log, ["a", "b"]);
    assert_eq!(ended.back, Some(Came::Up));
    let ended = Ended::read("back.why=release 2 did not stop\noutcome=reverted\nrestore=failed\n");
    assert_eq!((ended.back, ended.back_why.as_deref()), (None, Some("release 2 did not stop")));
    assert_eq!(Ended::read("outcome=stopped\nstop=unknown\n").outcome, Outcome::Stopped(Stop::Unknown));
    assert_eq!(Ended::read("outcome=reverted\n").outcome, Outcome::Reverted(Back::Unknown), "not said: not known");
    assert_eq!(Ended::read("").outcome, Outcome::Unknown);
    assert_eq!(Ended::read("outcome=none\n").outcome, Outcome::Nothing);
    // How a switch ended, from the last line of its journal.
    let j = Ended::of_journal("reverted from=1 to=2 at=55 restore=failed").unwrap();
    assert_eq!((j.outcome, j.from, j.to), (Outcome::Reverted(Back::Failed), Some(1), Some(2)));
    assert_eq!(Ended::of_journal("committed from=- to=1 at=5").unwrap().outcome, Outcome::Committed);
    assert_eq!(
        Ended::of_journal("stopped-unverified from=- to=1 at=5 stop=stopped").unwrap().outcome,
        Outcome::Stopped(Stop::Stopped)
    );
    assert!(Ended::of_journal("started from=1 to=2 at=5").is_none(), "open: not an end");
    assert!(Ended::of_journal("").is_none());
    let u = Ended::unknown("lost".into(), Some(4));
    assert_eq!((u.outcome, u.why.as_deref(), u.to), (Outcome::Unknown, Some("lost"), Some(4)));
}

#[test]
fn the_programs_of_the_machine_are_shell_that_bash_reads() {
    for text in [switch::program(), crom_cli::security::verifier()] {
        let out = Command::new("bash").args(["-n", "-c", &text]).output().unwrap();
        assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    }
    let s = crom_cli::deploy::system::System::parse(
        "system: s\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n",
    )
    .unwrap();
    let m = &s.machines[0];
    let script = switch::with_tools(m, &switch::command(&s, m, "state"));
    let out = Command::new("bash").args(["-n", "-c", &script]).output().unwrap();
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    assert!(script.contains("\"$root/tools/crom-switch\" \"$root\" 'crom-s' state"), "{script}");
}
