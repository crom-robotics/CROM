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

//! The cromd built next to `crom`, for the tests that run it. `cargo test -p crom-cli` builds
//! `crom` but not `cromd`: one left from before a change runs old code, and fails far from
//! here (it never takes its lock). Refused at once instead, saying how to build it.

use std::path::{Path, PathBuf};
use std::time::SystemTime;

// The crates cromd is made of, next to this one.
const SOURCES: &[&str] = &["cromd", "crom", "crom-core", "crom-idl", "crom-shm", "crom-zenoh"];

// A source only the tests of its crate compile (`#[cfg(test)] mod tests;`): cromd is not
// built from it, and a change in it does not make cromd old.
fn only_for_tests(path: &Path) -> bool {
    path.file_name().is_some_and(|n| n == "tests.rs")
}

// The newest source file under `dir` (Rust sources and manifests), if any.
fn newest(dir: &Path) -> Option<(SystemTime, PathBuf)> {
    let mut best: Option<(SystemTime, PathBuf)> = None;
    for entry in std::fs::read_dir(dir).ok()?.flatten() {
        let path = entry.path();
        let found = if path.is_dir() {
            newest(&path)
        } else if (path.extension().is_some_and(|e| e == "rs") && !only_for_tests(&path))
            || path.file_name().is_some_and(|n| n == "Cargo.toml")
        {
            entry.metadata().ok().and_then(|m| m.modified().ok()).map(|t| (t, path))
        } else {
            None
        };
        if let Some(f) = found.filter(|f| best.as_ref().map_or(true, |b| f.0 > b.0)) {
            best = Some(f);
        }
    }
    best
}

/// The cromd next to `crom`, or `None` if it was not built (the test says so and passes).
/// Panics if it is older than a source it is built from.
pub fn cromd() -> Option<PathBuf> {
    let cromd = Path::new(env!("CARGO_BIN_EXE_crom")).with_file_name("cromd");
    let Ok(built) = std::fs::metadata(&cromd).and_then(|m| m.modified()) else {
        eprintln!("no cromd next to crom ({}): build it (cargo build -p cromd); not tried", cromd.display());
        return None;
    };
    let crates = Path::new(env!("CARGO_MANIFEST_DIR")).parent().expect("the crates directory");
    let changed = SOURCES.iter().filter_map(|c| newest(&crates.join(c).join("src"))).max_by_key(|f| f.0);
    if let Some((when, file)) = changed.filter(|f| f.0 > built) {
        let ago = when.duration_since(built).unwrap_or_default().as_secs();
        panic!(
            "{} is older than {} ({ago} s): it would run old code. cargo build -p cromd (cargo test --workspace \
             builds it)",
            cromd.display(),
            file.display()
        );
    }
    Some(cromd)
}
