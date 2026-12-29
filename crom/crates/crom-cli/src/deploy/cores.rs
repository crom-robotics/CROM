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

//! A crash on the robot leaves its evidence (D-192): where the machine keeps a core, and
//! `crom deploy core`, which brings the last one of a process here with every file it had
//! loaded, for gdb.

use super::doctor::shell_root;
use super::doctor::Level;
use super::remote::{self, Target};
use super::system::{Machine, System};
use std::io::{Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};
use std::time::Duration;

/// Where the cores of a machine go, as its `kernel.core_pattern` says.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Kept {
    /// Written as a file: in `dir`, or in the working directory of the process (the sources
    /// of the release) when `None`. `per_process`: its name has the pid of the process.
    File {
        /// The directory of the pattern, if it has one.
        dir: Option<String>,
        /// Two processes that crash write two files.
        per_process: bool,
    },
    /// systemd-coredump keeps it (`coredumpctl`).
    Coredumpctl,
    /// apport keeps it in `/var/crash`, for a program outside its packages only if the user
    /// allows it (`unpackaged = true` in `~/.config/apport/settings`).
    Apport {
        /// The user allows it.
        unpackaged: bool,
    },
    /// Nowhere a deploy can reach: why.
    Lost(String),
}

/// Where the cores go, from the pattern, `kernel.core_uses_pid`, and whether apport is
/// allowed to keep programs outside its packages.
#[must_use]
pub fn kept(pattern: &str, uses_pid: bool, apport_unpackaged: bool) -> Kept {
    let pattern = pattern.trim();
    if let Some(program) = pattern.strip_prefix('|') {
        let exe = program.split_whitespace().next().unwrap_or_default();
        return match exe.rsplit('/').next().unwrap_or(exe) {
            "systemd-coredump" => Kept::Coredumpctl,
            "apport" => Kept::Apport { unpackaged: apport_unpackaged },
            _ => Kept::Lost(format!("it gives them to {exe}")),
        };
    }
    if pattern.is_empty() {
        return Kept::Lost("its pattern is empty".to_string());
    }
    let dir = pattern.rfind('/').map(|at| if at == 0 { "/".to_string() } else { pattern[..at].to_string() });
    Kept::File { dir, per_process: uses_pid || pattern.contains("%p") }
}

/// What `crom doctor` says of where the cores go.
#[must_use]
pub fn check(kept: &Kept) -> (Level, String) {
    const FOR_ROOT: &str = "for a core: sudo sysctl kernel.core_pattern=core";
    match kept {
        Kept::File { dir: None, per_process: true } => {
            (Level::Ok, "a crash leaves its core in the release".to_string())
        }
        Kept::File { dir: None, per_process: false } => (
            Level::Warn,
            "a crash leaves its core in the release, and two that crash write the same file: sudo sysctl \
             kernel.core_uses_pid=1"
                .to_string(),
        ),
        Kept::File { dir: Some(dir), .. } => (Level::Ok, format!("a crash leaves its core in {dir}")),
        Kept::Coredumpctl => (Level::Ok, "systemd-coredump keeps the core of a crash".to_string()),
        Kept::Apport { unpackaged: true } => (Level::Ok, "apport keeps the core of a crash".to_string()),
        Kept::Apport { unpackaged: false } => (
            Level::Ok,
            "apport keeps only packaged programs: crom deploy lets it keep these (~/.config/apport/settings)"
                .to_string(),
        ),
        Kept::Lost(why) => (Level::Warn, format!("a crash leaves no core: {why}; {FOR_ROOT}")),
    }
}

/// What `crom doctor` says when the services of the user may not dump core at all: the hard
/// limit of their manager (`core_hard`, as `/proc/<pid>/limits` says it) is 0.
#[must_use]
pub fn hard_limit(hard: &str) -> Option<(Level, String)> {
    (hard.trim() == "0").then(|| {
        (
            Level::Warn,
            "a crash leaves no core: the hard limit of the user's services is 0 (DefaultLimitCORE of systemd)"
                .to_string(),
        )
    })
}

/// What the probe of `crom doctor` asks about cores.
pub const PROBE: &str = r#"echo "core_pattern=$(cat /proc/sys/kernel/core_pattern 2>/dev/null)"
m=$(pgrep -u "$(id -u)" -x systemd | head -1); [ -n "$m" ] && echo "core_hard=$(awk '/Max core file size/ {print $6}' /proc/$m/limits)"
echo "core_uses_pid=$(cat /proc/sys/kernel/core_uses_pid 2>/dev/null)"
if grep -qsE '^[[:space:]]*unpackaged[[:space:]]*=[[:space:]]*(true|1)' "$HOME/.config/apport/settings"; then echo apport_unpackaged=yes; else echo apport_unpackaged=no; fi
"#;

/// Run by `crom deploy` on the machine: when apport keeps its cores, it is let keep these
/// programs too, in the user's own settings. Says `allowed=yes` when it changed them.
pub const ALLOW_APPORT: &str = r#"case "$(cat /proc/sys/kernel/core_pattern 2>/dev/null)" in
'|'*apport*)
  f="$HOME/.config/apport/settings"
  if ! grep -qsE '^[[:space:]]*unpackaged[[:space:]]*=[[:space:]]*(true|1)' "$f"; then
    mkdir -p "$(dirname "$f")"
    if grep -qs '^\[main\]' "$f"; then sed -i '/^\[main\]/a unpackaged = true' "$f"; else printf '[main]\nunpackaged = true\n' >> "$f"; fi
    echo allowed=yes
  fi ;;
esac
"#;

/// The line `crom deploy core` and the status say of a process that dumped core.
#[must_use]
pub fn crashed(process: &str, signal: &str, at: &str) -> String {
    format!("{process} dumped core ({signal}) at {at}: crom deploy core {process}")
}

// The script that finds the last core of `unit` on the machine and says where it is
// (`core=`), when the crash was (`at=`, seconds), and what to take away once it is here.
// systemd says when the process of the unit dumped core; a program it started (as `ros2 run`
// starts one) dumps core without that line: then the newest core since the release was made
// is the one (`child=yes`).
fn find_script(machine: &Machine, unit: &str) -> String {
    format!(
        r#"root={root}
unit='{unit}'
made_at=$(sed -n 's/^made_at=//p' "$root/current/release.txt" 2>/dev/null)
line=$(journalctl --user -u "$unit" ${{made_at:+-S @$made_at}} -o short-unix --no-pager 2>/dev/null | grep 'code=dumped' | tail -n 1)
if [ -n "$line" ]; then
  at=${{line%%.*}}; lo=$((at - 60)); hi=$((at + 60))
  echo "at=$at"
  echo "signal=$(echo "$line" | sed -n 's/.*status=[0-9]*\/\([A-Z0-9]*\).*/\1/p')"
else
  at=$(date +%s); lo=${{made_at:-0}}; hi=$at
  echo "child=yes"
fi
near() {{ find "$1" -maxdepth 1 -type f -name "$2" -newermt "@$lo" ! -newermt "@$hi" -printf '%T@ %p\n' 2>/dev/null | sort -n | tail -n 1 | cut -d' ' -f2-; }}
mkdir -p "$root/tmp"
pattern=$(cat /proc/sys/kernel/core_pattern 2>/dev/null)
case "$pattern" in
'|'*systemd-coredump*)
  f="$root/tmp/core.$at"
  if coredumpctl -q dump "COREDUMP_USER_UNIT=$unit" -o "$f" >/dev/null 2>&1; then echo "core=$f"; echo "remove=$f"; else echo "none=coredumpctl has no core of $unit"; fi ;;
'|'*apport*)
  c=$(near /var/crash "*.$(id -u).crash")
  if [ -z "$c" ]; then echo "none=apport kept no core of the crash at $at"; exit 0; fi
  if ! command -v apport-unpack >/dev/null; then echo "none=apport-unpack is not installed there: sudo apt install apport"; exit 0; fi
  d="$root/tmp/apport.$at"; rm -rf "$d"
  if apport-unpack "$c" "$d" >/dev/null 2>&1 && [ -f "$d/CoreDump" ]; then echo "core=$d/CoreDump"; echo "remove=$d"; echo "remove=$c"; else echo "none=$c has no core"; fi ;;
'|'*) echo "none=the machine gives its cores to ${{pattern%% *}}" ;;
*)
  case "$pattern" in */*) dir=$(dirname "$pattern"); case "$dir" in /*) ;; *) dir="$root/current/src/$dir" ;; esac ;; *) dir="$root/current/src" ;; esac
  name=$(basename "$pattern"); name="${{name%%%*}}*"
  f=$(near "$dir" "$name")
  if [ -n "$f" ]; then echo "core=$f"; else echo "none=no core near $at in $dir"; fi ;;
esac
"#,
        root = shell_root(machine),
    )
}

/// What was found of the last crash of a process.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Found {
    /// The core on the machine.
    pub core: Option<String>,
    /// When it crashed (seconds since the epoch, the machine's clock).
    pub at: Option<u64>,
    /// The signal that ended it.
    pub signal: Option<String>,
    /// Why there is no core.
    pub none: Option<String>,
    /// What to take away there once the core is here.
    pub remove: Vec<String>,
    /// systemd said no crash of the process of the unit: the core is the newest since the
    /// release was made, of a program it started.
    pub child: bool,
}

impl Found {
    /// Reads what [`find_script`] said.
    #[must_use]
    pub fn read(said: &str) -> Found {
        let mut out = Found::default();
        for line in said.lines() {
            let Some((key, value)) = line.split_once('=') else { continue };
            match key {
                "core" => out.core = Some(value.to_string()),
                "at" => out.at = value.parse().ok(),
                "signal" => out.signal = Some(value.to_string()).filter(|s| !s.is_empty()),
                "none" => out.none = Some(value.to_string()),
                "remove" => out.remove.push(value.to_string()),
                "child" => out.child = value == "yes",
                _ => {}
            }
        }
        out
    }
}

/// The type of the note of an ELF core that lists the files it had mapped.
const NT_FILE: u32 = 0x4649_4c45;
// The most a note segment is read: a core's notes are small beside its memory.
const MOST_NOTES: u64 = 64 << 20;

fn u16_at(b: &[u8], at: usize) -> Option<u16> {
    Some(u16::from_le_bytes(b.get(at..at + 2)?.try_into().ok()?))
}
fn u32_at(b: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(b.get(at..at + 4)?.try_into().ok()?))
}
fn u64_at(b: &[u8], at: usize) -> Option<u64> {
    Some(u64::from_le_bytes(b.get(at..at + 8)?.try_into().ok()?))
}

/// The files a core had mapped, each once, in the order of their addresses (the program
/// first), from its `NT_FILE` note. Only 64-bit little-endian cores: the platforms of CROM.
pub fn mapped_files(core: &Path) -> Result<Vec<String>, String> {
    let fail = |why: &str| format!("{}: {why}", core.display());
    let mut file = std::fs::File::open(core).map_err(|e| fail(&e.to_string()))?;
    let mut head = [0u8; 64];
    file.read_exact(&mut head).map_err(|_| fail("too short for an ELF file"))?;
    if &head[..4] != b"\x7fELF" || head[4] != 2 || head[5] != 1 {
        return Err(fail("not a 64-bit little-endian ELF file"));
    }
    if u16_at(&head, 16) != Some(4) {
        return Err(fail("an ELF file, not a core"));
    }
    let (phoff, phentsize, phnum) = (u64_at(&head, 32), u16_at(&head, 54), u16_at(&head, 56));
    let (Some(phoff), Some(phentsize), Some(phnum)) = (phoff, phentsize, phnum) else {
        return Err(fail("a broken ELF header"));
    };
    let mut headers = vec![0u8; usize::from(phentsize) * usize::from(phnum)];
    file.seek(SeekFrom::Start(phoff))
        .and_then(|_| file.read_exact(&mut headers))
        .map_err(|_| fail("broken program headers"))?;
    for h in headers.chunks(usize::from(phentsize)) {
        // PT_NOTE
        if u32_at(h, 0) != Some(4) {
            continue;
        }
        let (Some(offset), Some(size)) = (u64_at(h, 8), u64_at(h, 32)) else { continue };
        if size > MOST_NOTES {
            return Err(fail("a note segment too large to be one"));
        }
        let mut notes = vec![0u8; usize::try_from(size).map_err(|_| fail("a note segment too large"))?];
        file.seek(SeekFrom::Start(offset))
            .and_then(|_| file.read_exact(&mut notes))
            .map_err(|_| fail("broken notes"))?;
        if let Some(files) = files_in_notes(&notes) {
            return Ok(files);
        }
    }
    Err(fail("no list of mapped files (NT_FILE) in its notes"))
}

// The files of the NT_FILE note among `notes`, each once.
fn files_in_notes(notes: &[u8]) -> Option<Vec<String>> {
    let align = |n: usize| n.div_ceil(4) * 4;
    let mut at = 0;
    while at + 12 <= notes.len() {
        let name = usize::try_from(u32_at(notes, at)?).ok()?;
        let desc = usize::try_from(u32_at(notes, at + 4)?).ok()?;
        let kind = u32_at(notes, at + 8)?;
        let start = at + 12 + align(name);
        let body = notes.get(start..start.checked_add(desc)?)?;
        if kind == NT_FILE {
            return nt_file(body);
        }
        at = start + align(desc);
    }
    None
}

// The body of an NT_FILE note: a count, the page size, (start, end, offset) per mapping,
// then the names, each ended by NUL.
fn nt_file(body: &[u8]) -> Option<Vec<String>> {
    let count = usize::try_from(u64_at(body, 0)?).ok()?;
    let names = body.get(16usize.checked_add(count.checked_mul(24)?)?..)?;
    let mut out: Vec<String> = Vec::new();
    for name in names.split(|b| *b == 0).take(count) {
        let name = String::from_utf8_lossy(name).into_owned();
        if !name.is_empty() && !out.contains(&name) {
            out.push(name);
        }
    }
    (out.len() <= count).then_some(out)
}

/// `crom deploy core <process> [--to DIR]`: brings the last core of `process` here, with
/// every file it had loaded, and says how gdb reads it.
pub fn core(system: &System, machine: &Machine, process: &str, to: Option<&Path>) -> Result<String, String> {
    if process != "cromd" && !machine.processes.iter().any(|q| q.name == process) {
        let known: Vec<&str> = machine.processes.iter().map(|q| q.name.as_str()).collect();
        return Err(format!("no process '{process}' on {} (there are: cromd, {})", machine.name, known.join(", ")));
    }
    let target = Target::parse(&machine.ssh)?;
    let unit = super::units::service_name(system, process);
    let script = format!("{}{}", remote::USER_SYSTEMD, find_script(machine, &unit));
    let said = remote::script(&target, &script, Duration::from_secs(300)).map_err(|e| format!("core: {e}"))?;
    let found = Found::read(&said.stdout);
    let Some(remote_core) = found.core.clone() else {
        return Err(format!("no core of {process} on {}: {}", machine.name, found.none.unwrap_or_default()));
    };
    let at = found.at.unwrap_or_default();
    let dir =
        to.map_or_else(|| PathBuf::from(format!("crom-cores/{}-{process}-{at}", machine.name)), Path::to_path_buf);
    std::fs::create_dir_all(&dir).map_err(|e| format!("cannot make {}: {e}", dir.display()))?;
    let local_core = dir.join("core");
    fetch(&target, std::slice::from_ref(&remote_core), &local_core, &[])?;
    let files = mapped_files(&local_core)?;
    let sysroot = dir.join("sysroot");
    let list = dir.join("files.txt");
    std::fs::write(&list, files.iter().map(|f| format!("{f}\n")).collect::<String>())
        .map_err(|e| format!("cannot write {}: {e}", list.display()))?;
    std::fs::create_dir_all(&sysroot).map_err(|e| format!("cannot make {}: {e}", sysroot.display()))?;
    // Every file as it is there, under the same path: gdb's sysroot. With the links that lead
    // to them (`/lib`, a library by its soname): the loader of the process named them so.
    let links = remote::script(&target, &links_script(machine, &files), Duration::from_secs(300))
        .map_err(|e| format!("core: {e}"))?;
    let mut found_links: Vec<String> =
        links.stdout.lines().filter(|l| l.starts_with('/')).map(str::to_string).collect();
    found_links.sort();
    found_links.dedup();
    let _ = std::fs::write(dir.join("links.txt"), found_links.iter().map(|l| format!("{l}\n")).collect::<String>());
    let mut wanted = files.clone();
    wanted.extend(found_links);
    std::fs::write(&list, wanted.iter().map(|f| format!("{f}\n")).collect::<String>())
        .map_err(|e| format!("cannot write {}: {e}", list.display()))?;
    let files_from = format!("--files-from={}", list.display());
    fetch(&target, &["/".to_string()], &sysroot, &[files_from, "--ignore-missing-args".to_string()])?;
    std::fs::write(&list, files.iter().map(|f| format!("{f}\n")).collect::<String>())
        .map_err(|e| format!("cannot write {}: {e}", list.display()))?;
    // Taken: what was made to bring it, and apport's file, which keeps it from keeping the next.
    if !found.remove.is_empty() {
        let quoted: Vec<String> = found.remove.iter().map(|r| format!("'{}'", r.replace('\'', "'\\''"))).collect();
        let _ = remote::script(&target, &format!("rm -rf {}\n", quoted.join(" ")), Duration::from_secs(60));
    }
    let program = files.first().cloned().unwrap_or_default();
    let how = if found.child {
        "the newest core since its release was made: systemd saw no crash of its own process, so it is of a program \
         it started (as ros2 run starts one)"
            .to_string()
    } else {
        format!(
            "it died of {} at {at}, the clock of the machine",
            found.signal.unwrap_or_else(|| "a signal".to_string())
        )
    };
    Ok(format!(
        "the core of {process} on {} ({how}), with the {} files it had loaded, is in {}\nread it with:\n  \
         gdb-multiarch -iex 'set sysroot {}' {}{} {}\n",
        machine.name,
        files.len(),
        dir.display(),
        sysroot.display(),
        sysroot.display(),
        program,
        local_core.display()
    ))
}

// The other names on the machine of `files`, as the loader of the process named them: the
// links at the top of its root (`/lib64` to `usr/lib64`); every link that resolves to one
// of the files, in the directories those lead to, in the directories of the files and in
// the environment of the release; and, in that environment, every hard link to one (its
// files are hard links to its packages, and a core names one of the names). In bulk.
fn links_script(machine: &Machine, files: &[String]) -> String {
    let list: String = files.iter().filter(|f| !f.contains('\n')).map(|f| format!("{f}\n")).collect();
    format!(
        r#"root={root}
list=$(mktemp); want=$(mktemp); links=$(mktemp); resolved=$(mktemp)
cat > "$list" <<'CROM_FILES'
{list}CROM_FILES
cp "$list" "$want"
env=$(readlink -f "$root/current/env" 2>/dev/null)
# Hard links first: a link by a soname may lead to one of them.
if [ -n "$env" ]; then
  while read -r f; do stat -c '%d:%i' -- "$f" 2>/dev/null; done < "$list" > "$resolved"
  find "$env" -type f -links +1 -printf '%D:%i %p\n' 2>/dev/null | awk 'NR == FNR {{ want[$0]; next }} ($1 in want) {{ sub(/^[^ ]* /, ""); print }}' "$resolved" - | tee -a "$want"
fi
top=$(find / -maxdepth 1 -type l 2>/dev/null)
echo "$top"
{{
  for l in $top; do find "$(readlink -f "$l")" -maxdepth 1 -type l -print0 2>/dev/null; done
  sed 's|/[^/]*$||' "$want" | sort -u | while read -r d; do find "$d" -maxdepth 1 -type l -print0 2>/dev/null; done
  [ -n "$env" ] && find "$env" -type l -print0 2>/dev/null
}} > "$links"
xargs -0 -r realpath -m -- < "$links" > "$resolved" 2>/dev/null
tr '\0' '\n' < "$links" | paste - "$resolved" | awk -F'\t' 'NR == FNR {{ want[$0]; next }} ($2 in want) {{ print $1 }}' "$want" -
rm -f "$list" "$want" "$links" "$resolved"
"#,
        root = shell_root(machine),
    )
}

// Brings `from` (paths on the machine) to `to` here, with rsync.
fn fetch(target: &Target, from: &[String], to: &Path, extra: &[String]) -> Result<(), String> {
    let mut command = std::process::Command::new("rsync");
    command.arg("-a").arg("-e").arg(target.rsync_shell()).args(extra);
    for f in from {
        command.arg(super::release::rsync_destination(target, f));
    }
    command.arg(to);
    let said = remote::run(command, "", Duration::from_secs(1800)).map_err(|e| format!("core: {e}"))?;
    if said.ok() {
        Ok(())
    } else {
        Err(format!("core: rsync could not bring it: {}", said.stderr.trim()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn where_the_cores_go_is_read_from_the_pattern() {
        assert_eq!(kept("core", true, false), Kept::File { dir: None, per_process: true });
        assert_eq!(kept("core", false, false), Kept::File { dir: None, per_process: false });
        assert_eq!(kept("core.%e.%p", false, false), Kept::File { dir: None, per_process: true });
        assert_eq!(
            kept("/var/cores/core.%p\n", false, false),
            Kept::File { dir: Some("/var/cores".into()), per_process: true }
        );
        assert_eq!(kept("/core", false, false), Kept::File { dir: Some("/".into()), per_process: false });
        assert_eq!(kept("|/usr/lib/systemd/systemd-coredump %P %u %g %s %t %c %h", false, false), Kept::Coredumpctl);
        let apport = "|/usr/share/apport/apport -p%p -s%s -c%c -d%d -P%P -u%u -g%g -F%F -- %E";
        assert_eq!(kept(apport, false, false), Kept::Apport { unpackaged: false });
        assert_eq!(kept(apport, false, true), Kept::Apport { unpackaged: true });
        assert_eq!(kept("|/bin/false", false, false), Kept::Lost("it gives them to /bin/false".into()));
        assert_eq!(kept("  ", false, false), Kept::Lost("its pattern is empty".into()));
    }

    #[test]
    fn the_doctor_warns_only_where_a_crash_would_leave_nothing_usable() {
        let level = |k: Kept| check(&k).0;
        assert_eq!(level(Kept::File { dir: None, per_process: true }), Level::Ok);
        assert_eq!(level(Kept::File { dir: None, per_process: false }), Level::Warn);
        assert_eq!(level(Kept::Coredumpctl), Level::Ok);
        assert_eq!(level(Kept::Apport { unpackaged: false }), Level::Ok, "deploy allows it");
        let (l, text) = check(&Kept::Lost("it gives them to /bin/false".into()));
        assert!(l == Level::Warn && text.contains("sysctl kernel.core_pattern=core"), "{text}");
        // The hard limit of the services: only 0 keeps every core away.
        assert_eq!(hard_limit("0\n").map(|w| w.0), Some(Level::Warn));
        assert!(hard_limit("unlimited").is_none() && hard_limit("1024").is_none() && hard_limit("").is_none());
    }

    #[test]
    fn what_the_machine_said_of_a_crash_is_read() {
        let f = Found::read("at=1798569446\nsignal=SEGV\ncore=/r/tmp/apport.1/CoreDump\nremove=/r/tmp/apport.1\nremove=/var/crash/x.crash\n");
        assert_eq!(f.at, Some(1_798_569_446));
        assert_eq!(f.signal.as_deref(), Some("SEGV"));
        assert_eq!(f.core.as_deref(), Some("/r/tmp/apport.1/CoreDump"));
        assert_eq!(f.remove, ["/r/tmp/apport.1", "/var/crash/x.crash"]);
        assert!(!f.child);
        let none = Found::read("child=yes\nnone=no core near 5 in /r\n");
        assert!(none.core.is_none() && none.none.is_some() && none.child);
        assert_eq!(
            crashed("cromd", "SEGV", "19:37:26"),
            "cromd dumped core (SEGV) at 19:37:26: crom deploy core cromd"
        );
    }

    // An ELF64 little-endian core with one note segment holding `notes`.
    fn core_with(notes: &[u8]) -> Vec<u8> {
        let mut out = vec![0u8; 64];
        out[..4].copy_from_slice(b"\x7fELF");
        out[4] = 2;
        out[5] = 1;
        out[16..18].copy_from_slice(&4u16.to_le_bytes());
        out[32..40].copy_from_slice(&64u64.to_le_bytes());
        out[54..56].copy_from_slice(&56u16.to_le_bytes());
        out[56..58].copy_from_slice(&1u16.to_le_bytes());
        let mut ph = vec![0u8; 56];
        ph[..4].copy_from_slice(&4u32.to_le_bytes());
        ph[8..16].copy_from_slice(&120u64.to_le_bytes());
        ph[32..40].copy_from_slice(&(notes.len() as u64).to_le_bytes());
        out.extend(ph);
        out.extend(notes);
        out
    }

    fn note(kind: u32, name: &[u8], desc: &[u8]) -> Vec<u8> {
        let pad = |v: &mut Vec<u8>| v.resize(v.len().div_ceil(4) * 4, 0);
        let mut out = Vec::new();
        out.extend((name.len() as u32).to_le_bytes());
        out.extend((desc.len() as u32).to_le_bytes());
        out.extend(kind.to_le_bytes());
        out.extend(name);
        pad(&mut out);
        out.extend(desc);
        pad(&mut out);
        out
    }

    fn nt_file_body(names: &[&str]) -> Vec<u8> {
        let mut out = Vec::new();
        out.extend((names.len() as u64).to_le_bytes());
        out.extend(4096u64.to_le_bytes());
        for i in 0..names.len() as u64 {
            for v in [i * 4096, i * 4096 + 4096, 0] {
                out.extend(v.to_le_bytes());
            }
        }
        for n in names {
            out.extend(n.as_bytes());
            out.push(0);
        }
        out
    }

    #[test]
    fn the_files_a_core_had_loaded_are_read_from_its_notes() {
        let dir = std::env::temp_dir().join(format!("crom-cores-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("core");
        // Another note first, then NT_FILE; a library mapped twice is listed once.
        let mut notes = note(1, b"CORE\0", &[0u8; 20]);
        notes.extend(note(
            NT_FILE,
            b"CORE\0",
            &nt_file_body(&["/env/lib/crom/cromd", "/lib/libc.so.6", "/lib/libc.so.6"]),
        ));
        std::fs::write(&path, core_with(&notes)).unwrap();
        assert_eq!(mapped_files(&path).unwrap(), ["/env/lib/crom/cromd", "/lib/libc.so.6"]);
        // Not a core, not ELF, no list, too short.
        std::fs::write(&path, core_with(&note(1, b"CORE\0", &[0u8; 8]))).unwrap();
        assert!(mapped_files(&path).unwrap_err().contains("no list of mapped files"));
        let mut program = core_with(&notes);
        program[16] = 2;
        std::fs::write(&path, program).unwrap();
        assert!(mapped_files(&path).unwrap_err().contains("not a core"));
        std::fs::write(&path, b"#!/bin/sh\n").unwrap();
        assert!(mapped_files(&path).unwrap_err().contains("too short"));
        std::fs::write(&path, [0u8; 64]).unwrap();
        assert!(mapped_files(&path).unwrap_err().contains("not a 64-bit"));
        // A note that says it is longer than what there is.
        let mut broken = note(NT_FILE, b"CORE\0", &nt_file_body(&["/a"]));
        broken[4..8].copy_from_slice(&10_000u32.to_le_bytes());
        std::fs::write(&path, core_with(&broken)).unwrap();
        assert!(mapped_files(&path).is_err());
        assert!(mapped_files(&dir.join("missing")).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
