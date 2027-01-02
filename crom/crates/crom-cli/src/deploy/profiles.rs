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

//! Robot profiles (D-199): a profile is a directory that holds a `crom.system.yaml`, found
//! on disk. One search serves `crom deploy init --list`, `--robot` and completion; the command
//! carries no robot of its own.

use super::system::{System, FILE};
use crom_core::settings::Settings;
use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::time::Instant;

/// The name of the empty form, which is not on disk.
pub const EMPTY: &str = "custom";

/// A described system to start from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Profile {
    /// The name of its directory.
    pub name: String,
    /// Its directory.
    pub dir: PathBuf,
    /// The first comment line of its file.
    pub about: String,
    /// Why its file does not read, if it does not: listed, never started from.
    pub error: Option<String>,
}

impl Profile {
    /// The profile in `dir`, if it holds a description. Its file is read, nothing is run.
    pub fn at(dir: &Path) -> Option<Profile> {
        let text = std::fs::read_to_string(dir.join(FILE)).ok()?;
        let real = std::fs::canonicalize(dir).unwrap_or_else(|_| dir.to_path_buf());
        let name = real.file_name().map_or_else(|| "system".to_string(), |n| n.to_string_lossy().to_string());
        let about = about(&text);
        let error = System::parse(&text).err().map(|e| e.join("; "));
        Some(Profile { name, dir: real, about, error })
    }
}

// What a description says of itself: its first comment line, after the notice of a licence
// (a first block of comments that starts with "Copyright"), cut to what fits a list.
fn about(text: &str) -> String {
    let comment = |l: &str| l.strip_prefix('#').map(|c| c.trim().to_string());
    let mut lines = text.lines().peekable();
    if lines.peek().and_then(|l| comment(l)).is_some_and(|c| c.starts_with("Copyright")) {
        while lines.peek().is_some_and(|l| l.starts_with('#')) {
            lines.next();
        }
    }
    let first = lines.find_map(comment).unwrap_or_default();
    match first.char_indices().nth(ABOUT) {
        Some((at, _)) => format!("{}...", first[..at].trim_end()),
        None => first,
    }
}

// The most characters said of a profile in a list.
const ABOUT: usize = 72;

/// `~/x` as the directory it names.
fn expanded(dir: &str, home: Option<&Path>) -> PathBuf {
    match (dir.strip_prefix("~/"), dir, home) {
        (Some(rest), _, Some(home)) => home.join(rest),
        (_, "~", Some(home)) => home.to_path_buf(),
        _ => PathBuf::from(dir),
    }
}

/// Where profiles are looked for: under `from` only if given; else under `here` (where the
/// command runs), the workspaces that are active (the parent of each entry of `prefixes`,
/// `COLCON_PREFIX_PATH`) and the directories of the settings.
pub fn roots(
    from: Option<&Path>,
    here: &Path,
    prefixes: Option<&std::ffi::OsStr>,
    settings: &Settings,
    home: Option<&Path>,
) -> Vec<PathBuf> {
    if let Some(from) = from {
        return vec![from.to_path_buf()];
    }
    let mut roots = vec![here.to_path_buf()];
    if let Some(prefixes) = prefixes {
        roots.extend(std::env::split_paths(prefixes).filter_map(|p| p.parent().map(Path::to_path_buf)));
    }
    roots.extend(settings.profile_dirs.iter().map(|d| expanded(d, home)));
    roots
}

/// The roots of this process: its directory, its environment and the settings of the user.
pub fn roots_here(from: Option<&Path>, settings: &Settings) -> Vec<PathBuf> {
    let here = std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."));
    let home = std::env::var_os("HOME").map(PathBuf::from);
    roots(from, &here, std::env::var_os("COLCON_PREFIX_PATH").as_deref(), settings, home.as_deref())
}

/// The profiles under `roots`, `depth` levels below each at most, in the order of the roots
/// and by path below each; and whether everything was looked at (`until` passed: not all).
/// Links are not followed, what tools make is not looked into, and nothing below a profile
/// is: a deployment that holds the sources of CROM does not list what is inside them.
pub fn search(roots: &[PathBuf], depth: usize, until: Option<Instant>) -> (Vec<Profile>, bool) {
    let mut found: Vec<Profile> = Vec::new();
    let mut seen: BTreeSet<PathBuf> = BTreeSet::new();
    for root in roots {
        let mut pending = vec![(root.clone(), 0usize)];
        while let Some((dir, level)) = pending.pop() {
            if until.is_some_and(|t| Instant::now() >= t) {
                return (found, false);
            }
            let Ok(real) = std::fs::canonicalize(&dir) else { continue };
            if !seen.insert(real.clone()) {
                continue;
            }
            if let Some(profile) = Profile::at(&real) {
                found.push(profile);
                continue;
            }
            if level == depth {
                continue;
            }
            let Ok(entries) = std::fs::read_dir(&real) else { continue };
            let mut children: Vec<PathBuf> = entries
                .filter_map(|e| e.ok())
                .filter(|e| {
                    let name = e.file_name();
                    let name = name.to_string_lossy();
                    !super::packages::SKIPPED.contains(&name.as_ref()) && !name.starts_with('.')
                })
                // The kind of the entry itself: a link is not a directory.
                .filter(|e| e.file_type().is_ok_and(|t| t.is_dir()))
                .map(|e| e.path())
                .collect();
            children.sort();
            pending.extend(children.into_iter().rev().map(|c| (c, level + 1)));
        }
    }
    (found, true)
}

/// `dir` as it is said from `here`: below it, as a path from it.
pub fn shown(dir: &Path, here: &Path) -> String {
    let here = std::fs::canonicalize(here).unwrap_or_else(|_| here.to_path_buf());
    match dir.strip_prefix(&here) {
        Ok(rest) if rest.as_os_str().is_empty() => ".".to_string(),
        Ok(rest) => rest.display().to_string(),
        Err(_) => dir.display().to_string(),
    }
}

/// What `--robot` takes for each profile: its name, or its path where the name is of more
/// than one (or is the name of the empty form).
pub fn labels(profiles: &[Profile], here: &Path) -> Vec<String> {
    profiles
        .iter()
        .map(|p| {
            let alone = p.name != EMPTY && profiles.iter().filter(|o| o.name == p.name).count() == 1;
            if alone {
                p.name.clone()
            } else {
                shown(&p.dir, here)
            }
        })
        .collect()
}

/// The profile `robot` names among `profiles`: a name, or a path (one of those listed, or any
/// directory with a description).
pub fn find(robot: &str, profiles: &[Profile], here: &Path) -> Result<Profile, String> {
    let labels = labels(profiles, here);
    let found = match labels.iter().position(|l| l == robot) {
        Some(at) => profiles[at].clone(),
        None => {
            let named: Vec<&str> = profiles
                .iter()
                .zip(&labels)
                .filter_map(|(p, label)| (p.name == robot).then_some(label.as_str()))
                .collect();
            if !named.is_empty() {
                return Err(format!("more than one profile '{robot}': say which by its path ({})", named.join(", ")));
            }
            Profile::at(&here.join(robot)).ok_or_else(|| {
                let mut there: Vec<&str> = vec![EMPTY];
                there.extend(labels.iter().map(String::as_str));
                format!(
                    "no profile '{robot}' (there are: {}; a profile is a directory with a {FILE}: \
                     crom deploy init --list says where they are looked for)",
                    there.join(", ")
                )
            })?
        }
    };
    match &found.error {
        Some(e) => Err(format!("{} does not read: {e}", found.dir.join(FILE).display())),
        None => Ok(found),
    }
}

// Where the comment of the rest of a line starts: a `#` at its start or after a space,
// outside quotes.
fn comment_at(rest: &str) -> Option<usize> {
    let (mut single, mut double, mut before) = (false, false, ' ');
    for (at, c) in rest.char_indices() {
        match c {
            '\'' if !double => single = !single,
            '"' if !single => double = !double,
            '#' if !single && !double && before.is_whitespace() => return Some(at),
            _ => {}
        }
        before = c;
    }
    None
}

/// `text` with the value at `path` (`["machines", "robot", "ssh"]`) replaced by `value`: that
/// line only, its comment kept. A key that is not there is added under what holds it. Only
/// what is written by indentation: what is in braces is for its writer to change.
pub fn set(text: &str, path: &[&str], value: &str) -> Result<String, String> {
    let mut lines: Vec<String> = text.lines().map(str::to_string).collect();
    let indent_of = |l: &str| l.len() - l.trim_start().len();
    let content = |l: &str| !l.trim().is_empty() && !l.trim_start().starts_with('#');
    let said = path.join(".");
    // The line that holds the block looked into, and its indentation (none: the top).
    let (mut holder, mut holder_indent): (Option<usize>, Option<usize>) = (None, None);
    for (depth, key) in path.iter().enumerate() {
        let last = depth + 1 == path.len();
        let start = holder.map_or(0, |h| h + 1);
        let mut child_indent = None;
        let mut at = None;
        for (i, line) in lines.iter().enumerate().skip(start) {
            if !content(line) {
                continue;
            }
            let indent = indent_of(line);
            if holder_indent.is_some_and(|h| indent <= h) {
                break;
            }
            let child = *child_indent.get_or_insert(indent);
            if indent == child && line.trim_start().strip_prefix(key).is_some_and(|r| r.starts_with(':')) {
                at = Some(i);
                break;
            }
        }
        let Some(i) = at else {
            if !last {
                return Err(format!("{said}: no '{key}' to set it in"));
            }
            let indent = child_indent.unwrap_or_else(|| holder_indent.map_or(0, |h| h + 2));
            lines.insert(start, format!("{}{key}: {value}", " ".repeat(indent)));
            break;
        };
        let indent = indent_of(&lines[i]);
        let rest = lines[i].trim_start()[key.len() + 1..].to_string();
        let comment = comment_at(&rest);
        let written = comment.map_or(rest.as_str(), |c| &rest[..c]).trim();
        if !last {
            if !written.is_empty() {
                return Err(format!("{said}: '{key}' is written on one line: set it by hand"));
            }
            (holder, holder_indent) = (Some(i), Some(indent));
            continue;
        }
        if written.is_empty() || written.starts_with('{') || written.starts_with('[') {
            return Err(format!("{said}: not a single value there: set it by hand"));
        }
        // The comment stays where it was when the value is no longer.
        let tail = match comment {
            Some(c) => {
                let gap = rest[..c].len().saturating_sub(1 + value.len()).max(1);
                format!("{}{}", " ".repeat(gap), &rest[c..])
            }
            None => String::new(),
        };
        lines[i] = format!("{}{key}: {value}{tail}", " ".repeat(indent));
    }
    let mut out = lines.join("\n");
    if text.ends_with('\n') {
        out.push('\n');
    }
    Ok(out)
}
