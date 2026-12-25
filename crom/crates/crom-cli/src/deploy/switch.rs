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

//! Switching releases is a transaction kept on the robot (D-169).
//!
//! One program there, `<root>/tools/crom-switch`, makes every switch (a deploy, a rollback),
//! every start and every stop. Before each step of a switch it writes the step in a journal
//! in the directory of the release it goes to: `prepared`, `stopped`, `switched`, `started`,
//! `verified`, `committed`, or, once anything failed after the old release was asked to stop,
//! `reverting` and `reverted` (back to the release it came from), or `stopped-unverified`
//! (there was none). Every step can be made again, so a switch cut in the middle (a lost
//! connection, a reboot) is finished by the next `crom deploy`, `deploy status` or boot (a
//! unit of the system runs `crom-switch reconcile`): an interrupted switch always goes back,
//! one that was verified is started and checked again, and committed. Going back is one operation, checked as a deploy is
//! (the same wait), and it says `restored`, `failed` or `unknown`. Stopping is read back from
//! the units: `stopped`, `failed` (one still runs) or `unknown`. One switch at a time: the lock
//! is the pid of the switch that runs, so one killed holds nothing. A release is good once every
//! process has run for [`STEADY_SECONDS`] on the monotonic clock of the machine since the
//! first reading where all was well, with no restart, its leader Active and, when closed,
//! everything sealed running.

use super::doctor::shell_root;
use super::start::Came;
use super::system::{Machine, System};
use super::units::prefix;

/// How long every process must keep running for a release to be good.
pub const STEADY_SECONDS: u32 = 5;
/// Where the program is installed on a machine, under its root.
pub const SWITCH: &str = "tools/crom-switch";
/// The file of a release that says how it is judged good: `leader=`, `closed=`,
/// `start_timeout=`.
pub const START: &str = "crom.start";

/// What `crom-switch` is asked: a switch to a new release, keeping so many good ones.
pub fn to(n: u32, keep: usize) -> String {
    format!("switch {n} {keep}")
}

/// The script that installs the programs of the machine (the verifier and the switch) under
/// its root, outside the releases, when they are not those of this `crom`; then `script`.
pub fn with_tools(machine: &Machine, script: &str) -> String {
    // Nothing is made where nothing was deployed.
    let mut out = format!("root={}\nif [ -d \"$root\" ]; then\nmkdir -p \"$root/tools\"\n", shell_root(machine));
    for (path, text) in [(crate::security::VERIFIER, crate::security::verifier()), (SWITCH, program())] {
        out.push_str(&format!(
            "if [ \"$(cat \"$root/{path}\" 2>/dev/null)\" != \"$(cat <<'CROM_TOOL_END'\n{text}CROM_TOOL_END\n)\" ]; then\n\
             cat > \"$root/{path}.new\" <<'CROM_TOOL_END'\n{text}CROM_TOOL_END\n\
             chmod 755 \"$root/{path}.new\" && mv -f \"$root/{path}.new\" \"$root/{path}\"\nfi\n"
        ));
    }
    out.push_str("fi\n");
    out.push_str(script);
    out
}

/// The command line that asks `crom-switch` for `words` about the releases of `system`.
pub fn command(system: &System, machine: &Machine, words: &str) -> String {
    format!(
        "root={root}\nif [ ! -x \"$root/{SWITCH}\" ]; then echo deployed=no; echo open=no; exit 0; fi\n\
         \"$root/{SWITCH}\" \"$root\" '{prefix}' {words}\n",
        root = shell_root(machine),
        prefix = prefix(system)
    )
}

/// The program `crom-switch <root> <prefix> <command>`: `switch <n> <keep>`, `rollback
/// <keep>`, `start`, `stop`, `reconcile` and `state`.
pub fn program() -> String {
    PROGRAM.replace("{steady}", &STEADY_SECONDS.to_string()).replace("{start}", START)
}

const PROGRAM: &str = r#"#!/bin/bash
# Switches, starts and stops the releases of one system, as a transaction with a journal
# (D-169). Written by crom deploy, outside the releases.
root=$1 prefix=$2 command=$3
shift 3
units_dir="${XDG_CONFIG_HOME:-$HOME/.config}/systemd/user"
target="$prefix.target"
steady={steady}
# The monotonic clock of the machine, in hundredths of a second.
uptime="${CROM_UPTIME_FILE:-/proc/uptime}"
now() { local up; read -r up _ < "$uptime"; up=${up/./}; echo $((10#$up)); }
release_of() { readlink "$root/$1" 2>/dev/null | sed -n 's|^releases/\([0-9][0-9]*\)$|\1|p'; }
param() { sed -n "s/^$2=//p" "$root/releases/$1/{start}" 2>/dev/null | head -n 1; }
units_of() {
  local u
  for u in "$root/releases/$1/units"/*.service; do
    [ -e "$u" ] || continue
    case "$u" in *-reconcile.service) ;; *) basename "$u" ;; esac
  done
}
# What a switch writes before each step, in the release it goes to.
journal() {
  echo "$1 from=${from:--} to=$to at=$(now)${2:+ $2}" >> "$root/releases/$to/journal" || return 1
  sync "$root/releases/$to/journal" 2>/dev/null
  return 0
}

# Stops the system and reads its units back: stopped, failed (one still runs) or unknown.
stop_all() {
  local u a units="" running=no unread=no
  for u in "$units_dir/$prefix"-*.service; do
    [ -e "$u" ] || continue
    case "$u" in *-reconcile.service) ;; *) units="$units $(basename "$u")" ;; esac
  done
  systemctl --user stop "$target" $units >/dev/null 2>&1
  for u in $units; do
    a=$(systemctl --user is-active "$u" 2>/dev/null)
    case "$a" in inactive|failed) ;; "") unread=yes ;; *) running=yes ;; esac
  done
  if [ $running = yes ]; then echo failed; elif [ $unread = yes ]; then echo unknown; else echo stopped; fi
}

# Puts the units of release $1 in place, and current at it.
install() {
  local r="$root/releases/$1" f name
  [ -d "$r/units" ] && mkdir -p "$units_dir" || return 1
  for f in "$r/units"/*; do
    [ -e "$f" ] || continue
    name=$(basename "$f")
    cp "$f" "$units_dir/.$name.new" && mv -f "$units_dir/.$name.new" "$units_dir/$name" || return 1
  done
  for f in "$units_dir/$prefix.target" "$units_dir/$prefix"-*.service; do
    [ -e "$f" ] && [ ! -e "$r/units/$(basename "$f")" ] && { rm -f "$f" || return 1; }
  done
  ln -sfn "releases/$1" "$root/current.new" && mv -T "$root/current.new" "$root/current" || return 1
  systemctl --user daemon-reload || return 1
  systemctl --user reset-failed $(units_of "$1") >/dev/null 2>&1
  if [ -e "$r/units/$prefix-reconcile.service" ]; then
    systemctl --user enable "$prefix-reconcile.service" >/dev/null 2>&1 || return 1
  fi
  return 0
}

# Waits until release $1 is good, or not, and writes how it came out in $2. Good: every
# process has run for $steady s since the first reading where all was well, none started again.
wait_release() {
  local n=$1 out=$2 r="$root/releases/$1" leader closed timeout units end t since="" s
  local u a restarts ready stopped up unread state="" sealed=""
  leader=$(param "$n" leader); closed=$(param "$n" closed); timeout=$(param "$n" start_timeout)
  units=$(units_of "$n")
  end=$(( $(now) + (${timeout:-30} + steady) * 100 ))
  while :; do
    ready=yes stopped="" up=0 unread=no
    for u in $units; do
      restarts=$(systemctl --user show -p NRestarts --value "$u" 2>/dev/null)
      a=$(systemctl --user is-active "$u" 2>/dev/null)
      if [ "$a" = failed ] || [ "${restarts:-0}" -gt 0 ] 2>/dev/null; then echo "failed=$u" > "$out"; return; fi
      if [ "$a" = active ]; then up=$((up + 1)); else ready=no; stopped=${stopped:-$u}; [ -z "$a" ] && unread=yes; fi
    done
    if [ -n "$leader" ]; then
      state=$("$r/bin/run" crom lifecycle get "$leader" 2>/dev/null)
      [ "${state,,}" = active ] || ready=no
    fi
    if [ "$closed" = yes ]; then
      sealed=$("$r/bin/run" crom seal 2>/dev/null | head -n 1)
      case "$sealed" in *": complete"*) ;; *) ready=no ;; esac
    fi
    t=$(now)
    if [ $ready = yes ]; then
      since=${since:-$t}
      if [ $((t - since)) -ge $((steady * 100)) ]; then echo good=yes > "$out"; return; fi
    else
      since=""
    fi
    s=0; [ -n "$since" ] && s=$(( (t - since) / 100 ))
    echo "up=$up state=${state:--} steady=$s"
    [ "$t" -ge "$end" ] && break
    sleep 1
  done
  { echo timeout=yes; echo "leader_state=$state"; echo "sealed=$sealed"; echo "stopped=$stopped"
    [ $unread = yes ] && echo unread=yes; } > "$out"
}

# Keeps what release $to said, marks it bad, and says the last lines of the unit that failed.
keep_logs() {
  local r="$root/releases/$to" u unit
  for u in $(units_of "$to"); do
    echo "=== $u"; journalctl --user -u "$u" -n 200 --no-pager -o short-monotonic 2>/dev/null
  done > "$r/start.log"
  touch "$r/.bad"
  unit=$(sed -n 's/^\(failed\|stopped\)=\(..*\)$/\2/p' "$r/start.result" | head -n 1)
  echo "unit=${unit:-$prefix-cromd.service}"
  journalctl --user -u "${unit:-$prefix-cromd.service}" -n 25 --no-pager -o cat 2>/dev/null | sed 's/^/log /'
}

# The new release is good: marked, started at boot, the old ones beyond $keep forgotten.
commit() {
  local r="$root/releases/$to" e used
  touch "$r/.good" && rm -f "$r/.bad"
  systemctl --user enable "$target" >/dev/null 2>&1 || echo "warn=it was not enabled at boot: crom deploy enable"
  journal committed
  rm -f "$root/switching"
  ( cd "$root/releases" || exit 0
    kept=$(ls | grep -E '^[0-9]+$' | sort -n | while read -r n; do [ -e "$n/.good" ] && echo "$n"; done | tail -n "${keep:-5}" | tr '\n' ' ')
    for n in $(ls); do
      case " $kept $to " in *" $n "*) continue ;; esac
      # A newer release (being written) is not this switch's to forget.
      case "$n" in *[!0-9]*) ;; *) [ "$n" -gt "$to" ] && continue ;; esac
      rm -rf "$n"
    done
    cd "$root/envs" 2>/dev/null || exit 0
    for e in $(ls); do
      used=no
      for n in "$root/releases"/*; do [ "$(readlink "$n/env")" = "../../envs/$e" ] && used=yes; done
      [ $used = no ] && rm -rf "$e"
    done )
  echo outcome=committed
}

# Anything failed after the old release was asked to stop: back to it, checked as a deploy
# checks a release; or, without one, stopped. $1 says why.
revert() {
  local s back
  journal reverting "why=$1"
  echo "why=$1"
  s=$(stop_all)
  if [ -z "$from" ]; then
    systemctl --user disable "$target" >/dev/null 2>&1
    journal stopped-unverified "stop=$s"
    rm -f "$root/switching"
    echo outcome=stopped; echo "stop=$s"; return
  fi
  if [ "$s" != stopped ]; then
    back=$s; [ "$back" = failed ] && echo "back.why=release $to did not stop"
  elif ! install "$from"; then
    back=failed; echo "back.why=the units of release $from could not be put back"
  elif ! systemctl --user start "$target" >/dev/null 2>&1; then
    back=failed; echo "back.why=systemd could not start release $from"
  else
    wait_release "$from" "$root/releases/$from/start.result"
    sed 's/^/back./' "$root/releases/$from/start.result"
    if grep -qx good=yes "$root/releases/$from/start.result"; then back=restored
    elif grep -qx unread=yes "$root/releases/$from/start.result"; then back=unknown
    else back=failed; fi
  fi
  # At boot starts what is known to run; nothing otherwise.
  if [ $back = restored ]; then systemctl --user enable "$target" >/dev/null 2>&1
  else systemctl --user disable "$target" >/dev/null 2>&1; fi
  journal reverted "restore=$back"
  rm -f "$root/switching"
  echo outcome=reverted; echo "restore=$back"
}

# From release $from (the one that runs, if good) to release $to.
transact() {
  ln -sfn "releases/$to" "$root/switching.new" && mv -T "$root/switching.new" "$root/switching" \
    || { echo "why=the switch could not be begun"; echo outcome=none; return; }
  echo "from=${from:--}"; echo "to=$to"
  journal prepared
  # Nothing starts at boot while the switch is open: the boot finishes it.
  systemctl --user disable "$target" >/dev/null 2>&1
  local s
  s=$(stop_all)
  [ "$s" = stopped ] || { revert "the release that ran did not stop (its units read back: $s)"; return; }
  journal stopped
  install "$to" || { revert "the units of release $to could not be put in place"; return; }
  journal switched
  systemctl --user start "$target" >/dev/null 2>&1 || { revert "systemd could not start release $to"; return; }
  journal started
  wait_release "$to" "$root/releases/$to/start.result"
  sed 's/^/trial./' "$root/releases/$to/start.result"
  if grep -qx good=yes "$root/releases/$to/start.result"; then
    journal verified
    commit
  else
    keep_logs
    revert "release $to did not come up"
  fi
}

# Finishes a switch left open: back if it was cut before being verified, committed if verified.
reconcile() {
  local last state
  to=$(release_of switching)
  if [ -z "$to" ]; then rm -f "$root/switching"; echo outcome=none; return; fi
  last=$(tail -n 1 "$root/releases/$to/journal" 2>/dev/null)
  state=${last%% *}
  from=$(echo "$last" | sed -n 's/^[^ ]* from=\([0-9]*\) .*/\1/p')
  echo "from=${from:--}"; echo "to=$to"; echo "reconciled=${state:-none}"
  case "$state" in
    verified)
      # Verified before the cut; after a reboot nothing runs: started and verified again.
      systemctl --user start "$target" >/dev/null 2>&1
      wait_release "$to" "$root/releases/$to/start.result"
      sed 's/^/trial./' "$root/releases/$to/start.result"
      if grep -qx good=yes "$root/releases/$to/start.result"; then commit; else keep_logs; revert "release $to did not come up again"; fi ;;
    committed) rm -f "$root/switching"; echo outcome=committed ;;
    reverted|stopped-unverified)
      rm -f "$root/switching"
      if [ "$state" = reverted ]; then echo outcome=reverted; echo "restore=$(echo "$last" | sed -n 's/.* restore=\([a-z]*\).*/\1/p')"
      else echo outcome=stopped; echo "stop=$(echo "$last" | sed -n 's/.* stop=\([a-z]*\).*/\1/p')"; fi ;;
    *) revert "the switch to release $to was cut at '${state:-the beginning}'" ;;
  esac
}

good() { [ -e "$root/releases/$1/.good" ] && [ -e "$root/releases/$1/env/.complete" ]; }

# What a switch came to: read, never waited for.
if [ "$command" = state ]; then
  n=$1; [ -n "$n" ] || n=$(release_of switching)
  if [ -L "$root/switching" ]; then echo open=yes; else echo open=no; fi
  [ -n "$n" ] && echo "journal=$(tail -n 1 "$root/releases/$n/journal" 2>/dev/null)"
  exit 0
fi
# One at a time. The lock is the switch that runs (its pid), not an open file that what it
# started would keep: a switch that dies (killed, a reboot) holds nothing.
lock="$root/.switch.lock"
holder() { local p; p=$(cat "$lock/pid" 2>/dev/null); [ -n "$p" ] && tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null | grep -q crom-switch; }
take() { mkdir "$lock" 2>/dev/null && echo $$ > "$lock/pid"; }
if ! take; then
  if [ -e "$lock/pid" ] && ! holder && mv "$lock" "$lock.gone.$$" 2>/dev/null; then rm -rf "$lock.gone.$$"; fi
  take || { echo busy=yes; exit 0; }
fi
trap 'rm -rf "$lock"' EXIT
if [ -L "$root/switching" ] && [ "$command" != reconcile ]; then echo open=yes; exit 0; fi
current=$(release_of current)
case "$command" in
  switch)
    to=$1 keep=$2 from=""
    [ -n "$current" ] && [ -e "$root/releases/$current/.good" ] && from=$current
    transact ;;
  rollback)
    keep=$1
    [ -n "$current" ] || { echo deployed=no; exit 0; }
    to=""
    for n in $(ls "$root/releases" | grep -E '^[0-9]+$' | sort -rn); do
      if [ "$n" -lt "$current" ] && good "$n"; then to=$n; break; fi
    done
    [ -n "$to" ] || { echo "previous=none"; echo "current=$current"; exit 0; }
    from=""; [ -e "$root/releases/$current/.good" ] && from=$current
    transact ;;
  start)
    [ -n "$current" ] || { echo deployed=no; exit 0; }
    systemctl --user start "$target" >/dev/null 2>&1 || echo "why=systemd could not start release $current"
    wait_release "$current" "$root/releases/$current/start.result"
    sed 's/^/came./' "$root/releases/$current/start.result" ;;
  stop)
    [ -n "$current" ] || { echo deployed=no; exit 0; }
    echo "stop=$(stop_all)" ;;
  reconcile) reconcile ;;
  *) echo "crom-switch <root> <prefix> switch <n> <keep> | rollback <keep> | start | stop | reconcile | state [<n>]" >&2; exit 2 ;;
esac
exit 0
"#;

/// How a stop came out, read back from the units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stop {
    /// Every unit reads inactive or failed.
    Stopped,
    /// One still runs.
    Failed,
    /// They could not be read (systemd or the machine did not answer).
    Unknown,
}

/// How going back to the release before came out, checked as a deploy checks a release.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Back {
    /// It runs again, and is good.
    Restored,
    /// It does not.
    Failed,
    /// Whether it does could not be read.
    Unknown,
}

/// How a switch ended.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Outcome {
    /// The new release is good and is the current one.
    Committed,
    /// It was not, and the release before was gone back to.
    Reverted(Back),
    /// It was not, there was no good release to go back to, and the system was stopped.
    Stopped(Stop),
    /// Not known: what the machine said, if anything.
    Unknown,
    /// Nothing was switched (nothing to go back to, nothing open).
    Nothing,
}

/// What a switch said.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Ended {
    /// How it ended.
    pub outcome: Outcome,
    /// The release it came from.
    pub from: Option<u32>,
    /// The release it went to.
    pub to: Option<u32>,
    /// How the new release came out, when it was waited for.
    pub trial: Option<Came>,
    /// Why it went back, when a step failed.
    pub why: Option<String>,
    /// How the release before came out, when it was gone back to.
    pub back: Option<Came>,
    /// Why going back failed before it could be waited for.
    pub back_why: Option<String>,
    /// The unit whose last lines are said.
    pub unit: Option<String>,
    /// Those lines.
    pub log: Vec<String>,
    /// What else to say.
    pub warn: Vec<String>,
    /// The step a switch left open was at, when this one finished it.
    pub reconciled: Option<String>,
}

fn word<T>(value: Option<&str>, words: &[(&str, T)]) -> Option<T>
where
    T: Copy,
{
    words.iter().find(|(w, _)| Some(*w) == value).map(|(_, t)| *t)
}

impl Ended {
    /// Reads what `crom-switch` said.
    pub fn read(said: &str) -> Ended {
        let get = |k: &str| said.lines().rev().find_map(|l| l.strip_prefix(&format!("{k}="))).map(str::trim);
        let prefixed = |p: &str| -> Option<Came> {
            let lines: String = said.lines().filter_map(|l| l.strip_prefix(p)).map(|l| format!("{l}\n")).collect();
            (!lines.is_empty()).then(|| super::start::parse_wait(&lines))
        };
        let number = |k: &str| get(k).and_then(|v| v.parse().ok());
        let stop =
            word(get("stop"), &[("stopped", Stop::Stopped), ("failed", Stop::Failed), ("unknown", Stop::Unknown)]);
        let back =
            word(get("restore"), &[("restored", Back::Restored), ("failed", Back::Failed), ("unknown", Back::Unknown)]);
        let outcome = match get("outcome") {
            Some("committed") => Outcome::Committed,
            Some("reverted") => Outcome::Reverted(back.unwrap_or(Back::Unknown)),
            Some("stopped") => Outcome::Stopped(stop.unwrap_or(Stop::Unknown)),
            Some("none") => Outcome::Nothing,
            _ => Outcome::Unknown,
        };
        Ended {
            outcome,
            from: number("from"),
            to: number("to"),
            trial: prefixed("trial."),
            why: get("why").map(str::to_string),
            back: prefixed("back.")
                .filter(|_| said.lines().any(|l| l.starts_with("back.") && !l.starts_with("back.why="))),
            back_why: get("back.why").map(str::to_string),
            unit: get("unit").map(str::to_string),
            log: said.lines().filter_map(|l| l.strip_prefix("log ")).map(str::to_string).collect(),
            warn: said.lines().filter_map(|l| l.strip_prefix("warn=")).map(str::to_string).collect(),
            reconciled: get("reconciled").map(str::to_string),
        }
    }

    /// What a journal line says of how a switch ended (`state=` of `crom-switch state`).
    pub fn of_journal(line: &str) -> Option<Ended> {
        let mut words = line.split(' ');
        let state = words.next()?;
        let mut said = String::new();
        for w in line.split(' ').skip(1) {
            if let Some((k, v)) = w.split_once('=') {
                if ["from", "to", "restore", "stop"].contains(&k) {
                    said.push_str(&format!("{k}={v}\n"));
                }
            }
        }
        let outcome = match state {
            "committed" => "committed",
            "reverted" => "reverted",
            "stopped-unverified" => "stopped",
            _ => return None,
        };
        said.push_str(&format!("outcome={outcome}\n"));
        Some(Ended::read(&said))
    }
}

impl Ended {
    /// A switch whose end is not known, and why.
    pub fn unknown(why: String, to: Option<u32>) -> Ended {
        let mut e = Ended::read("");
        e.why = Some(why);
        e.to = to;
        e
    }
}
