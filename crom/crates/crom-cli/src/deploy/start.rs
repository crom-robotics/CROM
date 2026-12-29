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

//! What runs on a machine, how a start came out, its logs, and taking a system away.
//!
//! Switching, starting and stopping are made on the machine by `crom-switch` (see
//! [`super::switch`]); this module reads what it says and what runs.

use super::doctor::shell_root;
use super::switch::STEADY_SECONDS;
use super::system::{Machine, System};
use super::units::{service_name, target_name};

// The units of a machine, as a list for the shell.
fn unit_list(system: &System, machine: &Machine) -> String {
    let mut units = vec![service_name(system, "cromd")];
    units.extend(machine.processes.iter().map(|p| service_name(system, &p.name)));
    units.join(" ")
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
    /// Its units could not be read (systemd did not answer).
    Unknown,
}

/// What the switch says on the way while it waits: the processes that run, and what it waits for.
pub fn parse_up(line: &str, leader: Option<&str>, units: u64) -> Option<(u64, String)> {
    let mut words = line.strip_prefix("up=")?.split(' ');
    let up = words.next()?.parse().ok()?;
    let state = words.next()?.strip_prefix("state=")?;
    let steady: u32 = words.next()?.strip_prefix("steady=")?.parse().ok()?;
    // Steady is counted from the first reading where all was well (D-169).
    let what = match leader {
        _ if steady > 0 => format!("steady for {steady} of {STEADY_SECONDS} s"),
        Some(l) if up == units && !state.eq_ignore_ascii_case("active") => {
            let state = if state == "-" { "not running cycles" } else { state };
            format!("waiting for {l} ({state})")
        }
        _ if up == units => format!("steady for 0 of {STEADY_SECONDS} s"),
        _ => String::new(),
    };
    Some((up, what))
}

/// What the wait script said.
pub fn parse_wait(answer: &str) -> Came {
    let get = |k: &str| answer.lines().find_map(|l| l.strip_prefix(&format!("{k}="))).map(str::trim);
    if get("good") == Some("yes") {
        Came::Up
    } else if get("unread") == Some("yes") {
        Came::Unknown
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

/// The script of `deploy status`: what runs there, as `key=value` lines (the units and
/// the releases kept tab-separated) for [`super::said::Status`] to read.
pub fn status_script(system: &System, machine: &Machine) -> String {
    format!(
        r#"root={root}
echo "root=$root"
if [ -L "$root/switching" ]; then echo "switch=open"; fi
current=$(readlink "$root/current" 2>/dev/null | sed -n 's|^releases/\([0-9]*\)$|\1|p')
if [ -z "$current" ]; then exit 0; fi
note="$root/releases/$current/release.txt"
echo "release=$current"
echo "from=$(sed -n 's/^from=//p' "$note")"
echo "workspace=$(sed -n 's/^workspace_version=//p' "$note")"
echo "made=$(date -d @$(sed -n 's/^made_at=//p' "$note") '+%F %T' 2>/dev/null)"
echo "environment=$(sed -n 's/^environment=//p' "$note")"
r="$root/releases/$current"
if [ -f "$r/{manifest}" ]; then signed="$r/{manifest}"; else signed="$r/{legacy}"; fi
if [ ! -f "$signed" ]; then echo "signature=none"
elif "$root/{verifier}" check "$root/trust/ca.pem" "$r" 2>/dev/null; then echo "signature=valid"; echo "fingerprint=$(sha256sum "$signed" | cut -c1-16)"
else echo "signature=invalid"; fi
last=$(ls -t "$root"/releases/*/journal 2>/dev/null | head -n 1)
echo "journal=$([ -n "$last" ] && tail -n 1 "$last")"
echo "active=$(systemctl --user is-active {target})"
echo "boot=$(systemctl --user is-enabled {target} 2>/dev/null)"
made_at=$(sed -n 's/^made_at=//p' "$note")
for unit in {units}; do
  since=$(systemctl --user show -p ActiveEnterTimestamp --value $unit)
  printf "unit=%s\t%s\t%s\t%s\n" "$unit" "$(systemctl --user is-active $unit)" \
    "$(systemctl --user show -p NRestarts --value $unit)" "${{since:--}}"
  # Its last crash with a core since the release was made (D-192), as systemd said it.
  dumped=$(journalctl --user -u "$unit" ${{made_at:+-S @$made_at}} -o short-iso --no-pager 2>/dev/null | grep 'code=dumped' | tail -n 1)
  if [ -n "$dumped" ]; then
    printf "crash=%s\t%s\t%s\n" "$unit" "${{dumped%% *}}" "$(echo "$dumped" | sed -n 's/.*status=[0-9]*\/\([A-Z0-9]*\).*/\1/p')"
  fi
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
        manifest = crom::release::MANIFEST,
        legacy = crom::release::LEGACY_MANIFEST,
        verifier = crate::security::VERIFIER,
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

/// What `deploy enable|disable` does on the machine: whether it starts at boot (stop and
/// start are `crom-switch`'s, see [`super::switch`]). Says `deployed=no` when nothing is
/// deployed, and after it `active=` and `boot=` as systemd has them.
pub fn control_script(system: &System, machine: &Machine, verb: &str) -> String {
    let action = match verb {
        "enable" | "disable" => verb,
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
    envs|packs|releases|tmp|tools|work|current|current.new|deploying|.crom|channel|pkgs|jobs|trust|switching|switching.new|.switch.lock|.verified) ;;
    *) echo "refused=$entry is not of crom deploy"; exit 0 ;;
  esac
done
for note in "$root"/releases/*/release.txt; do
  [ -e "$note" ] || continue
  of=$(sed -n 's/^system=//p' "$note")
  if [ "$of" != {name} ]; then echo "refused=$(dirname "$note") is of system $of"; exit 0; fi
done
systemctl --user stop {target} 2>/dev/null || true
systemctl --user disable {target} {prefix}-reconcile.service 2>/dev/null || true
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
