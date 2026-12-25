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

//! The manifest of a release (D-114, D-169): the whole release tree as it is on the robot
//! after building, `install/`, `src/`, scripts, units and tables, each file with its mode and
//! SHA-256, links as links, and the digest of the environment it runs in. The robot makes it
//! and checks it with the tools of its system (`crom-verify`, outside the releases), never
//! with code of the release it checks; `crom deploy` signs it. This module is its format.
//!
//! ```text
//! crom release manifest 1
//! environment <sha256 of env/pixi.lock, or none>
//! d<TAB>755<TAB>-<TAB>bin
//! f<TAB>755<TAB><sha256><TAB>bin/cromd
//! l<TAB>-<TAB>../../envs/robot-linux-64-0123456789abcdef<TAB>env
//! ```
//!
//! Entries are sorted by their bytes (`LC_ALL=C sort`). What a running release writes in its
//! own directory is not signed, and only that: [`UNSIGNED`] at its top, and [`UNSIGNED_ANYWHERE`].

use std::io::Read;
use std::path::Path;

/// The manifest of a release, in its directory.
pub const MANIFEST: &str = "release.manifest";
/// Its signature.
pub const SIGNATURE: &str = "release.manifest.sig";
/// The first line of a manifest, with its version.
pub const HEADER: &str = "crom release manifest 1";
/// The manifest of releases made before D-169 (`sha256sum` lines of the files written by
/// the computer only): still read, and said to cover only the configuration.
pub const LEGACY_MANIFEST: &str = "release.sha256";
/// Its signature.
pub const LEGACY_SIGNATURE: &str = "release.sha256.sig";

/// What a release has at its top that is not signed: the manifest and its signature, and
/// what the switch writes of how it went (its journal, what its processes said, its marks).
pub const UNSIGNED: &[&str] = &[MANIFEST, SIGNATURE, "journal", "start.log", "start.result", ".good", ".bad"];
/// Directories not signed wherever they are: caches a running program writes.
pub const UNSIGNED_ANYWHERE: &[&str] = &["__pycache__"];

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

/// One entry of a manifest.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Entry {
    /// `f` a file, `l` a link, `d` a directory (as `find -printf %y` says).
    pub kind: char,
    /// Its permissions in octal; `-` for a link.
    pub mode: String,
    /// The SHA-256 of a file, the target of a link, `-` for a directory.
    pub digest: String,
    /// Its path from the release.
    pub path: String,
}

/// A manifest, read.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Manifest {
    /// The digest of the environment the release runs in (`none` without one).
    pub environment: String,
    /// Its entries, in their order.
    pub entries: Vec<Entry>,
}

impl Manifest {
    /// Reads a manifest; what is not one says why.
    pub fn parse(text: &str) -> Result<Manifest, String> {
        let mut lines = text.lines();
        if lines.next() != Some(HEADER) {
            return Err(format!("not a release manifest (it does not begin with '{HEADER}')"));
        }
        let environment = lines
            .next()
            .and_then(|l| l.strip_prefix("environment "))
            .filter(|e| !e.is_empty())
            .ok_or("the manifest does not say its environment")?
            .to_string();
        let mut entries = Vec::new();
        for line in lines {
            let f: Vec<&str> = line.split('\t').collect();
            let [kind, mode, digest, path] = f[..] else { return Err(format!("'{line}' is not an entry")) };
            let mut k = kind.chars();
            let (Some(kind), None) = (k.next(), k.next()) else { return Err(format!("'{line}' is not an entry")) };
            if path.is_empty() || mode.is_empty() || digest.is_empty() {
                return Err(format!("'{line}' is not an entry"));
            }
            entries.push(Entry { kind, mode: mode.into(), digest: digest.into(), path: path.into() });
        }
        if entries.windows(2).any(|w| w[0].path.as_bytes() >= w[1].path.as_bytes()) {
            return Err("the entries of the manifest are not sorted, or one is twice".into());
        }
        Ok(Manifest { environment, entries })
    }

    /// The entry of `path`, if it lists it.
    pub fn get(&self, path: &str) -> Option<&Entry> {
        self.entries.binary_search_by(|e| e.path.as_bytes().cmp(path.as_bytes())).ok().map(|i| &self.entries[i])
    }

    /// What of `local` (the files of the release written on this computer, by their path in
    /// the release, with their SHA-256) the manifest made on the machine does not list the
    /// same: empty when what arrived is what was written.
    pub fn differs(&self, local: &[(String, String)]) -> Vec<String> {
        let mut out = Vec::new();
        for (path, sha) in local {
            match self.get(path) {
                Some(e) if e.kind == 'f' && &e.digest == sha => {}
                Some(_) => out.push(format!("{path} is not what was written here")),
                None => out.push(format!("{path} did not arrive")),
            }
        }
        out
    }
}

/// Whether a path of a release is signed: all but what a running release writes.
pub fn signed(path: &str) -> bool {
    !UNSIGNED.contains(&path) && !path.split('/').any(|part| UNSIGNED_ANYWHERE.contains(&part))
}

#[cfg(test)]
mod tests {
    use super::*;

    const SHA: &str = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";

    fn text(entries: &[&str]) -> String {
        let mut out = format!("{HEADER}\nenvironment none\n");
        for e in entries {
            out.push_str(e);
            out.push('\n');
        }
        out
    }

    #[test]
    fn a_manifest_is_read_with_its_files_links_and_directories() {
        let m = Manifest::parse(&text(&[
            "d\t755\t-\tbin",
            &format!("f\t755\t{SHA}\tbin/cromd"),
            "l\t-\t../../envs/e\tenv",
        ]))
        .unwrap();
        assert_eq!(m.environment, "none");
        assert_eq!(m.entries.len(), 3);
        assert_eq!(m.get("env").map(|e| (e.kind, e.digest.as_str())), Some(('l', "../../envs/e")));
        assert_eq!(m.get("bin/cromd").map(|e| e.mode.as_str()), Some("755"));
        assert!(m.get("bin/run").is_none());
        // What arrived of what was written here: the same, changed, missing, or not a file.
        assert!(m.differs(&[("bin/cromd".into(), SHA.into())]).is_empty());
        assert_eq!(m.differs(&[("bin/cromd".into(), "b".repeat(64))]), ["bin/cromd is not what was written here"]);
        assert_eq!(m.differs(&[("bin/run".into(), SHA.into())]), ["bin/run did not arrive"]);
        assert_eq!(m.differs(&[("env".into(), SHA.into())]), ["env is not what was written here"]);
    }

    #[test]
    fn what_is_not_a_manifest_says_why() {
        assert!(Manifest::parse("").unwrap_err().contains("not a release manifest"));
        assert!(Manifest::parse(&format!("{HEADER}\n")).unwrap_err().contains("does not say its environment"));
        assert!(Manifest::parse(&format!("{HEADER}\nenvironment \n")).unwrap_err().contains("environment"));
        for bad in ["f\t644\tbin", "ff\t644\tx\tbin", "f\t\tx\tbin", "f\t644\tx\t", "f\t644\tx\ty\tz"] {
            assert!(Manifest::parse(&text(&[bad])).unwrap_err().contains("is not an entry"), "{bad}");
        }
        let unsorted = text(&["d\t755\t-\tz", "d\t755\t-\ta"]);
        assert!(Manifest::parse(&unsorted).unwrap_err().contains("not sorted"));
        let twice = text(&["d\t755\t-\ta", "d\t755\t-\ta"]);
        assert!(Manifest::parse(&twice).unwrap_err().contains("twice"));
    }

    #[test]
    fn only_what_a_running_release_writes_is_not_signed() {
        for path in ["journal", "start.log", ".good", ".bad", MANIFEST, SIGNATURE, "install/a/__pycache__/x.pyc"] {
            assert!(!signed(path), "{path}");
        }
        for path in ["bin/cromd", "src/journal", "install/lib/libx.so", "units/a.service", "release.txt"] {
            assert!(signed(path), "{path}");
        }
    }

    #[test]
    #[cfg_attr(miri, ignore = "hashes megabytes, far too slow under Miri")]
    fn a_large_file_is_hashed_in_pieces_as_at_once() {
        let d = std::env::temp_dir().join(format!("crom-release-unit-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        let big: Vec<u8> = (0..3_000_000u32).map(|i| (i % 251) as u8).collect();
        std::fs::write(d.join("big"), &big).unwrap();
        assert_eq!(hash_file(&d.join("big")).unwrap(), crom_idl::sha256::to_hex(&crom_idl::sha256::digest(&big)));
        let _ = std::fs::remove_dir_all(&d);
    }
}
