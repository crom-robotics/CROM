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

//! Starting a release, knowing whether it came up, and going back when it did not.
//!
//! A release is good when its leader is Active within the time given (or, without a
//! leader, when every process keeps running for a few seconds) and no process had to be
//! started again. A good release is marked (`.good`); `rollback` goes to the last good
//! one before the current.

use super::doctor::shell_root;
use super::system::{Machine, System};
use super::units::{service_name, target_name};

/// How long every process must keep running, without a leader, for a release to be good.
pub const STEADY_SECONDS: u32 = 5;

// The units of a machine, as a list for the shell.
fn unit_list(system: &System, machine: &Machine) -> String {
    let mut units = vec![service_name(system, "cromd")];
    units.extend(machine.processes.iter().map(|p| service_name(system, &p.name)));
    units.join(" ")
}

/// The script that makes release `n` the current one and starts it: the system stops,
/// the units of the old release go, those of `n` come, `current` points to `n` (atomically),
/// and the system starts. It also starts at boot.
pub fn switch_script(system: &System, machine: &Machine, n: u32) -> String {
    format!(
        r#"set -e
root={root}
units_dir="${{XDG_CONFIG_HOME:-$HOME/.config}}/systemd/user"
mkdir -p "$units_dir"
systemctl --user stop {target} 2>/dev/null || true
systemctl --user disable {target} 2>/dev/null || true
if [ -d "$root/current/units" ]; then
  for unit in "$root/current/units"/*; do rm -f "$units_dir/$(basename "$unit")"; done
fi
cp "$root/releases/{n}/units/"* "$units_dir/"
ln -sfn "releases/{n}" "$root/current.new"
mv -T "$root/current.new" "$root/current"
systemctl --user daemon-reload
systemctl --user reset-failed {units} 2>/dev/null || true
systemctl --user enable {target} 2>/dev/null
systemctl --user start {target}
echo switched={n}
"#,
        root = shell_root(machine),
        target = target_name(system),
        units = unit_list(system, machine),
    )
}

/// The script that waits for the release to come up, and says how it went:
/// `good=yes` (the leader is Active, and every process ran for a while without being
/// started again), `failed=<unit>`, or `timeout=yes` with the state of the leader and the
/// first process that is not running.
pub fn wait_script(system: &System, machine: &Machine) -> String {
    let leader_check = match &system.leader {
        Some(leader) => format!(
            r#"  state=$("$root/current/bin/run" crom lifecycle get '{leader}' 2>/dev/null || true)
  [ "${{state,,}}" = active ] || ready=no"#
        ),
        None => String::new(),
    };
    // A closed system is good only if everything sealed for this machine runs.
    let seal_check = if system.closed {
        r#"  sealed=$("$root/current/bin/run" crom seal 2>/dev/null | head -1 || true)
  case "$sealed" in *": complete"*) ;; *) ready=no ;; esac"#
            .to_string()
    } else {
        String::new()
    };
    format!(
        r#"root={root}
units="{units}"
state=""
sealed=""
steady=0
end=$((SECONDS + {timeout}))
while [ $SECONDS -lt $end ]; do
  ready=yes
  stopped=""
  up=0
  for unit in $units; do
    restarts=$(systemctl --user show -p NRestarts --value $unit 2>/dev/null)
    active=$(systemctl --user is-active $unit)
    if [ "$active" = failed ] || [ "${{restarts:-0}}" -gt 0 ]; then echo "failed=$unit"; exit 0; fi
    if [ "$active" != active ]; then ready=no; stopped=${{stopped:-$unit}}; else up=$((up + 1)); fi
  done
{leader_check}
{seal_check}
  # Up is not enough: a process that dies a moment after starting makes the release bad.
  if [ $ready = yes ]; then steady=$((steady + 1)); else steady=0; fi
  if [ $steady -ge {STEADY_SECONDS} ]; then echo good=yes; exit 0; fi
  echo "up=$up state=${{state:--}} steady=$steady"
  sleep 1
done
echo timeout=yes
echo "leader_state=$state"
echo "sealed=$sealed"
echo "stopped=$stopped"
"#,
        root = shell_root(machine),
        units = unit_list(system, machine),
        timeout = system.start_timeout + STEADY_SECONDS,
    )
}

/// How starting a release came out.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Came {
    /// It is good.
    Up,
    /// A process failed or was started again.
    Failed(String),
    /// A process was not running when the time ran out.
    Stopped(String),
    /// The leader was not Active in time; its state when the time ran out.
    Late(String),
    /// A closed system: not everything sealed for the machine ran; what its seal said.
    Incomplete(String),
}

/// What the wait script says on the way: the processes that run, and what it waits for.
pub fn parse_up(line: &str, leader: Option<&str>, units: u64) -> Option<(u64, String)> {
    let mut words = line.strip_prefix("up=")?.split(' ');
    let up = words.next()?.parse().ok()?;
    let state = words.next()?.strip_prefix("state=")?;
    let steady: u32 = words.next()?.strip_prefix("steady=")?.parse().ok()?;
    let what = match leader {
        _ if steady > 0 => format!("steady for {steady} of {STEADY_SECONDS} s"),
        Some(l) if up == units => {
            let state = if state == "-" { "not running cycles" } else { state };
            format!("waiting for {l} ({state})")
        }
        _ => String::new(),
    };
    Some((up, what))
}

/// What the wait script said.
pub fn parse_wait(answer: &str) -> Came {
    let get = |k: &str| answer.lines().find_map(|l| l.strip_prefix(&format!("{k}="))).map(str::trim);
    if get("good") == Some("yes") {
        Came::Up
    } else if let Some(unit) = get("failed") {
        Came::Failed(unit.to_string())
    } else if let Some(unit) = get("stopped").filter(|u| !u.is_empty()) {
        Came::Stopped(unit.to_string())
    } else if let Some(seal) = get("sealed").filter(|s| !s.is_empty() && !s.contains(": complete")) {
        Came::Incomplete(seal.to_string())
    } else {
        Came::Late(get("leader_state").filter(|s| !s.is_empty()).unwrap_or("not running cycles").to_string())
    }
}

/// The script that keeps what a release left in the journal, marks it bad, and says the
/// last lines of `unit`.
pub fn bad_script(system: &System, machine: &Machine, n: u32, unit: &str) -> String {
    format!(
        r#"root={root}
for u in {units}; do
  echo "=== $u"; journalctl --user -u $u -n 200 --no-pager -o short-monotonic 2>/dev/null
done > "$root/releases/{n}/start.log"
touch "$root/releases/{n}/.bad"
journalctl --user -u {unit} -n 25 --no-pager -o cat 2>/dev/null
"#,
        root = shell_root(machine),
        units = unit_list(system, machine),
    )
}

/// The script that marks release `n` good and forgets what is old: the last `keep` good
/// releases stay (and the current one), the others go, and environments no release uses.
pub fn good_script(machine: &Machine, n: u32, keep: usize) -> String {
    format!(
        r#"root={root}
touch "$root/releases/{n}/.good"
rm -f "$root/releases/{n}/.bad"
cd "$root/releases"
current=$(readlink "$root/current" | sed 's|^releases/||')
kept=$(ls | grep -E '^[0-9]+$' | sort -n | while read r; do [ -e "$r/.good" ] && echo $r; done | tail -n {keep} | tr '\n' ' ')
for r in $(ls); do
  case " $kept $current " in *" $r "*) continue;; esac
  rm -rf "$r"
done
cd "$root/envs"
for e in $(ls); do
  used=no
  for r in "$root/releases"/*; do [ "$(readlink "$r/env")" = "../../envs/$e" ] && used=yes; done
  [ $used = no ] && rm -rf "$e"
done
true
"#,
        root = shell_root(machine)
    )
}

/// The script that says which good release comes before the current one.
pub fn previous_script(machine: &Machine) -> String {
    format!(
        r#"root={root}
current=$(readlink "$root/current" 2>/dev/null | sed -n 's|^releases/\([0-9]*\)$|\1|p')
echo "current=$current"
for r in $(ls "$root/releases" 2>/dev/null | grep -E '^[0-9]+$' | sort -rn); do
  # Only one whose environment is still there (deploy keeps the one before the current).
  if [ -n "$current" ] && [ "$r" -lt "$current" ] && [ -e "$root/releases/$r/.good" ] \
     && [ -e "$root/releases/$r/env/.complete" ]; then echo "previous=$r"; break; fi
done
"#,
        root = shell_root(machine)
    )
}

/// The script of `deploy status`: what runs there, as `key=value` lines (the units and
/// the releases kept tab-separated) for [`super::said::Status`] to read.
pub fn status_script(system: &System, machine: &Machine) -> String {
    format!(
        r#"root={root}
echo "root=$root"
current=$(readlink "$root/current" 2>/dev/null | sed -n 's|^releases/\([0-9]*\)$|\1|p')
if [ -z "$current" ]; then exit 0; fi
note="$root/releases/$current/release.txt"
echo "release=$current"
echo "from=$(sed -n 's/^from=//p' "$note")"
echo "workspace=$(sed -n 's/^workspace_version=//p' "$note")"
echo "made=$(date -d @$(sed -n 's/^made_at=//p' "$note") '+%F %T' 2>/dev/null)"
echo "environment=$(sed -n 's/^environment=//p' "$note")"
if [ ! -f "$root/releases/$current/release.sha256" ]; then echo "signature=none"
elif {check}then echo "signature=valid"; echo "fingerprint=$(sha256sum "$root/releases/$current/release.sha256" | cut -c1-16)"
else echo "signature=invalid"; fi
echo "active=$(systemctl --user is-active {target})"
echo "boot=$(systemctl --user is-enabled {target} 2>/dev/null)"
for unit in {units}; do
  since=$(systemctl --user show -p ActiveEnterTimestamp --value $unit)
  printf "unit=%s\t%s\t%s\t%s\n" "$unit" "$(systemctl --user is-active $unit)" \
    "$(systemctl --user show -p NRestarts --value $unit)" "${{since:--}}"
done
for r in $(ls "$root/releases" | sort -n); do
  good=no; bad=no; now=no
  [ -e "$root/releases/$r/.good" ] && good=yes; [ -e "$root/releases/$r/.bad" ] && bad=yes
  [ "$r" = "$current" ] && now=yes
  printf "kept=%s\t%s\t%s\t%s\n" "$r" "$good" "$bad" "$now"
done
echo "space=$(du -sh "$root" 2>/dev/null | cut -f1)"
"#,
        root = shell_root(machine),
        target = target_name(system),
        units = unit_list(system, machine),
        // Whether the release that runs is still what was signed (D-114).
        check = crate::security::verify_script("\"$root/trust/ca.pem\"", "\"$root/releases/$current\"")
            .trim_end()
            .to_string()
            + " 2>/dev/null\n",
    )
}

/// The command line of `deploy logs` on the machine.
pub fn logs_command(system: &System, process: Option<&str>, follow: bool, lines: u32) -> String {
    let units: Vec<String> = match process {
        Some(p) => vec![service_name(system, p)],
        None => vec![format!("{}-*", super::units::prefix(system))],
    };
    let mut out = format!("journalctl --user --no-pager -o short-iso -n {lines}");
    for u in units {
        out.push_str(&format!(" -u '{u}'"));
    }
    if follow {
        out.push_str(" -f");
    }
    out
}

/// The script that stops the system and leaves nothing started (no release to go back to).
pub fn stop_script(system: &System) -> String {
    format!("systemctl --user stop {t}; systemctl --user disable {t} 2>/dev/null; true\n", t = target_name(system))
}

/// What `deploy stop|start|enable|disable` does on the machine: now (stop, start) or at
/// boot (enable, disable), never both. Says `deployed=no` when nothing is deployed, and
/// after it `active=` and `boot=` as systemd has them.
pub fn control_script(system: &System, machine: &Machine, verb: &str) -> String {
    let action = match verb {
        "stop" | "start" | "enable" | "disable" => verb,
        _ => "status",
    };
    format!(
        r#"root={root}
if [ ! -e "$root/current" ]; then echo deployed=no; exit 0; fi
systemctl --user {action} {target} 2>&1 || echo failed=yes
echo "active=$(systemctl --user is-active {target} 2>/dev/null)"
echo "boot=$(systemctl --user is-enabled {target} 2>/dev/null)"
"#,
        root = shell_root(machine),
        target = target_name(system),
    )
}

/// What `deploy remove` does on the machine: the system stops, it no longer starts at boot,
/// its units go and so does everything `crom deploy` put in the root. It refuses, saying
/// why, when the root holds something that is not of the system (`refused=`): a release
/// of another system, a file it did not make, or the root is the home itself.
pub fn remove_script(system: &System, machine: &Machine) -> String {
    format!(
        r#"root={root}
units_dir="${{XDG_CONFIG_HOME:-$HOME/.config}}/systemd/user"
if [ ! -d "$root" ]; then echo removed=nothing; exit 0; fi
real=$(cd "$root" && pwd -P)
if [ "$real" = "/" ] || [ "$real" = "$(cd "$HOME" && pwd -P)" ]; then echo "refused=the root is $real"; exit 0; fi
for entry in "$root"/* "$root"/.[!.]*; do
  [ -e "$entry" ] || [ -L "$entry" ] || continue
  case "$(basename "$entry")" in
    envs|packs|releases|tmp|tools|work|current|current.new|deploying|.crom) ;;
    *) echo "refused=$entry is not of crom deploy"; exit 0 ;;
  esac
done
for note in "$root"/releases/*/release.txt; do
  [ -e "$note" ] || continue
  of=$(sed -n 's/^system=//p' "$note")
  if [ "$of" != {name} ]; then echo "refused=$(dirname "$note") is of system $of"; exit 0; fi
done
systemctl --user stop {target} 2>/dev/null || true
systemctl --user disable {target} 2>/dev/null || true
for unit in "$units_dir"/{prefix}.target "$units_dir"/{prefix}-*.service; do
  [ -e "$unit" ] && rm -f "$unit"
done
systemctl --user daemon-reload 2>/dev/null || true
systemctl --user reset-failed 2>/dev/null || true
space=$(du -sh "$root" 2>/dev/null | cut -f1)
rm -rf "$root"
echo "removed=$space"
"#,
        root = shell_root(machine),
        target = target_name(system),
        prefix = super::units::prefix(system),
        name = super::units::quoted_name(&system.name),
    )
}
