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

//! `crom config`: the settings of crom for this user (D-200), each value with where it
//! comes from; `--init` writes the file with every key commented.

use crom_core::settings::{self, Settings};
use std::path::Path;

/// What is in force: each setting, its value, and whether the file says it.
pub fn text(settings: &Settings, file: Option<&Path>, there: bool) -> String {
    let place = match (file, there) {
        (Some(f), true) => f.display().to_string(),
        (Some(f), false) => format!("{} (not there: the defaults; crom config --init writes it)", f.display()),
        (None, _) => "no HOME to keep them in: the defaults".to_string(),
    };
    let dirs = if settings.profile_dirs.is_empty() { "(none)".to_string() } else { settings.profile_dirs.join(", ") };
    let rows = [
        ("ros.distro", settings.distro.clone()),
        ("ros.channels", settings.channels.join(", ")),
        ("profiles.dirs", dirs),
        ("profiles.depth", settings.depth.to_string()),
    ];
    let mut out = format!("settings: {place}\n");
    for (key, value) in rows {
        let from = if settings.set.contains(&key) { "the file" } else { "default" };
        out.push_str(&format!("  {key:<15} {value}  ({from})\n"));
    }
    out
}

/// `crom config [--init]`: what to print.
pub fn run(init: bool) -> Result<String, String> {
    let file = settings::file();
    if !init {
        let there = file.as_deref().is_some_and(Path::is_file);
        return Ok(text(&settings::load()?, file.as_deref(), there));
    }
    let file = file.ok_or("no HOME to keep the settings in (CROM_CONFIG_FILE names a file)")?;
    if file.exists() {
        return Err(format!("{} is there already: it is yours to change", file.display()));
    }
    if let Some(dir) = file.parent() {
        std::fs::create_dir_all(dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
    }
    std::fs::write(&file, settings::template()).map_err(|e| format!("cannot write {}: {e}", file.display()))?;
    Ok(format!("wrote {} (every key commented: the defaults are in force)\n", file.display()))
}
