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

//! The manifest of a release (D-114): the SHA-256 of each of its files, in the form `sha256sum
//! -c` reads, so that the robot checks it with the tools of its system and not with code of
//! the release it checks. `crom deploy` signs it; what signs is not here.

use std::io::Read;
use std::path::{Path, PathBuf};

/// The manifest of a release, in its directory.
pub const MANIFEST: &str = "release.sha256";
/// Its signature.
pub const SIGNATURE: &str = "release.sha256.sig";

/// The SHA-256 of a file, read in pieces (a file may be large).
pub fn hash_file(path: &Path) -> std::io::Result<String> {
    let mut file = std::fs::File::open(path)?;
    let mut sha = crom_idl::sha256::Sha256::new();
    let mut buf = vec![0u8; 1 << 20];
    loop {
        let n = file.read(&mut buf)?;
        if n == 0 {
            break;
        }
        sha.update(&buf[..n]);
    }
    Ok(crom_idl::sha256::to_hex(&sha.finalize()))
}

// Every file under `dir`, by its path from it, but the manifest and its signature.
fn files(dir: &Path) -> std::io::Result<Vec<PathBuf>> {
    let mut out = Vec::new();
    let mut pending = vec![dir.to_path_buf()];
    while let Some(at) = pending.pop() {
        for entry in std::fs::read_dir(&at)? {
            let entry = entry?;
            let kind = entry.file_type()?;
            let path = entry.path();
            if kind.is_dir() {
                pending.push(path);
            } else {
                let rel = path.strip_prefix(dir).unwrap_or(&path).to_path_buf();
                if rel != Path::new(MANIFEST) && rel != Path::new(SIGNATURE) {
                    out.push(rel);
                }
            }
        }
    }
    out.sort();
    Ok(out)
}

/// The manifest of the release in `dir`: a line `<sha256>  <path>` per file, sorted.
pub fn make(dir: &Path) -> std::io::Result<String> {
    let mut out = String::new();
    for rel in files(dir)? {
        let text = rel.to_str().ok_or_else(|| std::io::Error::other(format!("{} is not text", rel.display())))?;
        if text.contains('\n') {
            return Err(std::io::Error::other(format!("{text:?} has a new line in its name")));
        }
        out.push_str(&format!("{}  {text}\n", hash_file(&dir.join(&rel))?));
    }
    Ok(out)
}

/// What does not match `manifest` in `dir`: files changed, missing, or that it does not list.
/// Empty when the release is what was made.
pub fn check(dir: &Path, manifest: &str) -> Vec<String> {
    let mut problems = Vec::new();
    let mut listed = Vec::new();
    for line in manifest.lines().filter(|l| !l.is_empty()) {
        let Some((hash, rel)) = line.split_once("  ") else {
            problems.push(format!("'{line}' is not a line of a manifest"));
            continue;
        };
        listed.push(PathBuf::from(rel));
        match hash_file(&dir.join(rel)) {
            Ok(found) if found == hash => {}
            Ok(_) => problems.push(format!("{rel} changed")),
            Err(_) => problems.push(format!("{rel} is missing")),
        }
    }
    for extra in files(dir).unwrap_or_default().into_iter().filter(|f| !listed.contains(f)) {
        problems.push(format!("{} is not in the manifest", extra.display()));
    }
    problems
}

#[cfg(test)]
mod tests {
    use super::*;

    fn release(tag: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("crom-release-unit-{}-{tag}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(d.join("units")).unwrap();
        std::fs::write(d.join("crom.modes"), "mode\tnominal\n").unwrap();
        std::fs::write(d.join("units/robot-cromd.service"), "[Service]\n").unwrap();
        d
    }

    #[test]
    fn a_release_matches_its_manifest_until_a_byte_changes() {
        let d = release("check");
        let m = make(&d).unwrap();
        assert_eq!(m.lines().count(), 2);
        assert!(m.lines().all(|l| l.len() > 66 && &l[64..66] == "  "), "{m}");
        assert!(check(&d, &m).is_empty());
        // The manifest and its signature are not part of what they say.
        std::fs::write(d.join(MANIFEST), &m).unwrap();
        std::fs::write(d.join(SIGNATURE), b"sig").unwrap();
        assert!(check(&d, &m).is_empty());
        assert_eq!(make(&d).unwrap(), m);
        // A byte changed, a file missing, one added.
        std::fs::write(d.join("crom.modes"), "mode\tnominaL\n").unwrap();
        assert_eq!(check(&d, &m), ["crom.modes changed"]);
        std::fs::remove_file(d.join("units/robot-cromd.service")).unwrap();
        std::fs::write(d.join("extra"), "x").unwrap();
        let p = check(&d, &m);
        assert!(p.iter().any(|line| line == "units/robot-cromd.service is missing"), "{p:?}");
        assert!(p.iter().any(|line| line == "extra is not in the manifest"), "{p:?}");
        assert!(check(&d, "nonsense\n")[0].contains("is not a line of a manifest"));
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    #[cfg_attr(miri, ignore = "hashes megabytes, far too slow under Miri")]
    fn a_large_file_is_hashed_in_pieces_as_at_once() {
        let d = release("large");
        let big: Vec<u8> = (0..3_000_000u32).map(|i| (i % 251) as u8).collect();
        std::fs::write(d.join("big"), &big).unwrap();
        assert_eq!(hash_file(&d.join("big")).unwrap(), crom_idl::sha256::to_hex(&crom_idl::sha256::digest(&big)));
        let _ = std::fs::remove_dir_all(&d);
    }
}
