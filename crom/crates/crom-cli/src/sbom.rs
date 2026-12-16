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

//! `crom sbom` (D-114): what a system is made of, as an SPDX 2.3 document in JSON, the
//! standard the tools that look for vulnerabilities read. Of CROM, its crates (`Cargo.lock`);
//! of a system, also every package of the environment of a machine (`pixi.lock`), each with
//! its version, where it comes from and the SHA-256 of what was downloaded.

use crate::json::Value;
use std::path::{Path, PathBuf};

/// One package of the document.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Package {
    /// Its name.
    pub name: String,
    /// Its version.
    pub version: String,
    /// Where it is downloaded from; `None` when it is built from these sources.
    pub location: Option<String>,
    /// The SHA-256 of what is downloaded, in hexadecimal.
    pub sha256: Option<String>,
    /// The license it declares, as given.
    pub license: Option<String>,
    /// `cargo` or `conda`: what its package URL says.
    pub kind: &'static str,
}

/// The crates of a `Cargo.lock`: those of crates.io with where they come from and their
/// checksum, and those of the workspace.
pub fn cargo_packages(lock: &str) -> Vec<Package> {
    let mut out = Vec::new();
    for block in lock.split("[[package]]").skip(1) {
        let field = |key: &str| {
            block.lines().find_map(|l| {
                let (k, v) = l.split_once(" = ")?;
                (k.trim() == key).then(|| v.trim().trim_matches('"').to_string())
            })
        };
        let (Some(name), Some(version)) = (field("name"), field("version")) else { continue };
        let registry = field("source").is_some_and(|s| s.starts_with("registry+"));
        out.push(Package {
            location: registry.then(|| format!("https://crates.io/api/v1/crates/{name}/{version}/download")),
            sha256: field("checksum"),
            license: None,
            kind: "cargo",
            name,
            version,
        });
    }
    out
}

/// The packages of environment `environment` for `platform` in a `pixi.lock`: what is
/// installed on a machine of that platform.
pub fn pixi_packages(lock: &str, environment: &str, platform: &str) -> Result<Vec<Package>, String> {
    // The URLs the environment installs on the platform (`environments:`).
    let mut wanted: Vec<String> = Vec::new();
    let (mut in_env, mut in_platform) = (false, false);
    for line in lock.lines() {
        if line == "packages:" {
            break;
        }
        let indent = line.len() - line.trim_start().len();
        let text = line.trim();
        match indent {
            2 => in_env = text == format!("{environment}:"),
            // A platform heads its list, at the same indentation as its items.
            6 if in_env && !text.starts_with("- ") => in_platform = text == format!("{platform}:"),
            4 if in_env => in_platform = false,
            _ => {}
        }
        if in_env && in_platform {
            if let Some(url) = text.strip_prefix("- conda: ").or_else(|| text.strip_prefix("- pypi: ")) {
                wanted.push(url.to_string());
            }
        }
    }
    if wanted.is_empty() {
        return Err(format!("the lock has no environment '{environment}' for {platform}"));
    }
    // What the lock says of each (`packages:`).
    let mut out = Vec::new();
    let mut lines = lock.lines().skip_while(|l| *l != "packages:").skip(1).peekable();
    while let Some(line) = lines.next() {
        let Some(url) = line.strip_prefix("- conda: ").or_else(|| line.strip_prefix("- pypi: ")) else { continue };
        let mut fields: Vec<(String, String)> = Vec::new();
        while let Some(next) = lines.peek() {
            if next.starts_with("- ") {
                break;
            }
            if let Some((k, v)) = next.strip_prefix("  ").and_then(|l| l.split_once(": ")) {
                if !k.starts_with(' ') {
                    fields.push((k.to_string(), v.trim().to_string()));
                }
            }
            lines.next();
        }
        if !wanted.iter().any(|w| w == url) {
            continue;
        }
        let get = |k: &str| fields.iter().find(|(key, _)| key == k).map(|(_, v)| v.clone());
        let built_here = !url.contains("://");
        let (name, version) = match (get("name"), get("version")) {
            (Some(n), Some(v)) => (n, v),
            _ => name_and_version(url).ok_or_else(|| format!("'{url}' does not say its name and version"))?,
        };
        out.push(Package {
            name,
            version,
            location: (!built_here).then(|| url.to_string()),
            sha256: get("sha256"),
            license: get("license"),
            kind: "conda",
        });
    }
    Ok(out)
}

// The name and version of a conda file: `<name>-<version>-<build>.conda`.
fn name_and_version(url: &str) -> Option<(String, String)> {
    let file = url.rsplit('/').next()?;
    let stem = file.strip_suffix(".conda").or_else(|| file.strip_suffix(".tar.bz2"))?;
    let (rest, _build) = stem.rsplit_once('-')?;
    let (name, version) = rest.rsplit_once('-')?;
    Some((name.to_string(), version.to_string()))
}

// A license as SPDX takes it: identifiers joined by AND, OR, WITH and parentheses; anything
// else is said in a comment instead.
fn spdx_license(text: &str) -> Option<String> {
    // Identifiers and operators, one after the other: two identifiers together are not one.
    let mut want_id = true;
    for word in text.split_whitespace().map(|w| w.trim_matches(|c| c == '(' || c == ')')).filter(|w| !w.is_empty()) {
        let operator = matches!(word, "AND" | "OR" | "WITH");
        let id = word.chars().all(|c| c.is_ascii_alphanumeric() || c == '.' || c == '-' || c == '+');
        match (want_id, operator, id) {
            (true, false, true) => want_id = false,
            (false, true, _) => want_id = true,
            _ => return None,
        }
    }
    (!want_id).then(|| text.to_string())
}

/// The SPDX 2.3 document of `name` made of `packages`. `created` is an RFC 3339 instant
/// (`SOURCE_DATE_EPOCH`, for a document that is the same every time).
pub fn document(name: &str, packages: &[Package], created: &str) -> Value {
    let id = |n: usize| format!("SPDXRef-Package-{n}");
    let mut listed = Vec::new();
    let mut relationships = Vec::new();
    for (n, p) in packages.iter().enumerate() {
        let mut fields = vec![
            ("SPDXID", Value::Str(id(n))),
            ("name", Value::Str(p.name.clone())),
            ("versionInfo", Value::Str(p.version.clone())),
            ("downloadLocation", Value::Str(p.location.clone().unwrap_or_else(|| "NOASSERTION".into()))),
            ("filesAnalyzed", Value::Bool(false)),
            ("licenseConcluded", Value::Str("NOASSERTION".into())),
            (
                "licenseDeclared",
                Value::Str(p.license.as_deref().and_then(spdx_license).unwrap_or_else(|| "NOASSERTION".into())),
            ),
            ("copyrightText", Value::Str("NOASSERTION".into())),
            (
                "externalRefs",
                Value::List(vec![Value::obj(vec![
                    ("referenceCategory", Value::Str("PACKAGE-MANAGER".into())),
                    ("referenceType", Value::Str("purl".into())),
                    ("referenceLocator", Value::Str(format!("pkg:{}/{}@{}", p.kind, p.name, p.version))),
                ])]),
            ),
        ];
        if let Some(sha) = &p.sha256 {
            fields.push((
                "checksums",
                Value::List(vec![Value::obj(vec![
                    ("algorithm", Value::Str("SHA256".into())),
                    ("checksumValue", Value::Str(sha.clone())),
                ])]),
            ));
        }
        if let Some(license) = p.license.as_deref().filter(|l| spdx_license(l).is_none()) {
            fields.push(("comment", Value::Str(format!("license as its package says it: {license}"))));
        }
        listed.push(Value::obj(fields));
        relationships.push(Value::obj(vec![
            ("spdxElementId", Value::Str("SPDXRef-DOCUMENT".into())),
            ("relationshipType", Value::Str("DESCRIBES".into())),
            ("relatedSpdxElement", Value::Str(id(n))),
        ]));
    }
    // A name for the document that is its own: what it lists.
    let listing: String = packages.iter().map(|p| format!("{}@{}:{:?}\n", p.name, p.version, p.sha256)).collect();
    let digest = crom_idl::sha256::to_hex(&crom_idl::sha256::digest(listing.as_bytes()));
    Value::obj(vec![
        ("spdxVersion", Value::Str("SPDX-2.3".into())),
        ("dataLicense", Value::Str("CC0-1.0".into())),
        ("SPDXID", Value::Str("SPDXRef-DOCUMENT".into())),
        ("name", Value::Str(name.to_string())),
        ("documentNamespace", Value::Str(format!("https://crom-robotics.github.io/spdx/{name}/{}", &digest[..32]))),
        (
            "creationInfo",
            Value::obj(vec![
                ("created", Value::Str(created.to_string())),
                ("creators", Value::List(vec![Value::Str(format!("Tool: crom-{}", env!("CARGO_PKG_VERSION")))])),
                (
                    "comment",
                    Value::Str(
                        "libzenohc comes from zenoh_cpp_vendor of the ROS 2 installation: its version is that of \
                         the package of that name"
                            .into(),
                    ),
                ),
            ]),
        ),
        ("packages", Value::List(listed)),
        ("relationships", Value::List(relationships)),
    ])
}

/// When a document is made: `SOURCE_DATE_EPOCH` if set (the same document every time),
/// otherwise now; RFC 3339, UTC.
pub fn created() -> String {
    let seconds = std::env::var("SOURCE_DATE_EPOCH").ok().and_then(|s| s.parse::<i64>().ok()).unwrap_or_else(|| {
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| i64::try_from(d.as_secs()).unwrap_or(0))
    });
    let (y, mo, d, h, mi, s) = crom::describe::civil(u64::try_from(seconds).unwrap_or(0) * 1_000_000_000);
    format!("{y:04}-{mo:02}-{d:02}T{h:02}:{mi:02}:{s:02}Z")
}

/// Where the `Cargo.lock` of the CROM this program comes from is: next to its sources, as
/// installed (`share/crom/cargo`), above the program in the tree it was built in, or in the
/// directory it runs in (a checkout of CROM). Never a path written into the program when it
/// was built: that would make the same sources give other binaries elsewhere.
pub fn crom_lock() -> Option<PathBuf> {
    let mut candidates = Vec::new();
    if let Ok(exe) = std::env::current_exe() {
        for up in exe.ancestors().skip(1).take(8) {
            candidates.push(up.join("share/crom/cargo/Cargo.lock"));
            candidates.push(up.join("Cargo.lock"));
        }
    }
    if let Ok(here) = std::env::current_dir() {
        for up in here.ancestors().take(4) {
            candidates.push(up.join("Cargo.lock"));
            candidates.push(up.join("crom/Cargo.lock"));
        }
    }
    candidates.into_iter().find(|p| p.is_file() && is_crom_lock(p))
}

fn is_crom_lock(path: &Path) -> bool {
    std::fs::read_to_string(path).is_ok_and(|t| t.contains("name = \"crom-shm\""))
}

/// The SBOM of CROM, and of the environment of `machine` of `system` (its file `file`) if
/// given.
pub fn of(system: Option<(&crate::deploy::system::System, &str, &Path)>) -> Result<Value, String> {
    let mut packages = match crom_lock() {
        Some(lock) => cargo_packages(&std::fs::read_to_string(&lock).map_err(|e| format!("{}: {e}", lock.display()))?),
        None => Vec::new(),
    };
    let name = match system {
        None => format!("crom-{}", env!("CARGO_PKG_VERSION")),
        Some((s, machine, file)) => {
            let m = s.machine(Some(machine))?;
            let dir = file.parent().filter(|p| !p.as_os_str().is_empty()).unwrap_or(Path::new("."));
            let lock_path = dir.join("pixi.lock");
            let lock = std::fs::read_to_string(&lock_path)
                .map_err(|e| format!("{}: {e} (run `pixi lock` there)", lock_path.display()))?;
            packages.extend(pixi_packages(&lock, &s.environment, &m.platform)?);
            format!("{}-{}", s.name, m.name)
        }
    };
    if packages.is_empty() {
        return Err("no Cargo.lock of CROM found, and no system given".into());
    }
    Ok(document(&name, &packages, &created()))
}

/// What `crom sbom` is asked.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Request {
    /// A system file: its environment too, for a machine of it.
    pub system: Option<PathBuf>,
    /// The machine (the only one if none).
    pub machine: Option<String>,
    /// Where to write it (the standard output if none).
    pub out: Option<PathBuf>,
}

/// `crom sbom ...` from its words.
pub fn parse(words: &[&str]) -> Result<Request, String> {
    let mut r = Request::default();
    let mut it = words.iter();
    while let Some(word) = it.next() {
        match *word {
            "--machine" => r.machine = Some(it.next().ok_or("sbom: --machine needs a name")?.to_string()),
            "-o" | "--output" => r.out = Some(PathBuf::from(it.next().ok_or("sbom: -o needs a file")?)),
            w if !w.starts_with('-') && r.system.is_none() => r.system = Some(PathBuf::from(w)),
            w => return Err(format!("sbom: unexpected argument '{w}'")),
        }
    }
    Ok(r)
}

/// `crom sbom`: the document, or where it was written and what it holds.
pub fn run(request: &Request) -> Result<String, String> {
    let system = match &request.system {
        Some(file) => Some((crate::deploy::load(file)?, file.clone())),
        None => None,
    };
    let doc = match &system {
        Some((s, file)) => {
            let machine = s.machine(request.machine.as_deref())?.name.clone();
            of(Some((s, &machine, file)))?
        }
        None => of(None)?,
    };
    let text = doc.line();
    match &request.out {
        None => Ok(text),
        Some(path) => {
            std::fs::write(path, &text).map_err(|e| format!("cannot write {}: {e}", path.display()))?;
            let n = doc.get("packages").and_then(Value::as_list).map_or(0, <[Value]>::len);
            Ok(format!("{}: {n} packages (SPDX 2.3)\n", path.display()))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LOCK: &str = "version: 7\nenvironments:\n  default:\n    channels:\n    - url: https://x/\n    packages:\n      \
                        linux-64:\n      - conda: https://prefix.dev/conda-forge/linux-64/zlib-1.3.1-hb9d3cd8_2.conda\n      \
                        - conda: https://prefix.dev/conda-forge/noarch/ros-rolling-x-py-0.1.0-np2py312_0.conda\n      \
                        - conda: .\n      linux-aarch64:\n      - conda: https://prefix.dev/conda-forge/linux-aarch64/zlib-1.3.1-h86ecc28_2.conda\n  \
                        other:\n    packages:\n      linux-64:\n      - conda: https://prefix.dev/conda-forge/linux-64/other-1-h_0.conda\n\
                        packages:\n- conda: https://prefix.dev/conda-forge/linux-64/zlib-1.3.1-hb9d3cd8_2.conda\n  sha256: aa11\n  \
                        license: Zlib\n  depends:\n  - libgcc\n- conda: https://prefix.dev/conda-forge/linux-aarch64/zlib-1.3.1-h86ecc28_2.conda\n  \
                        sha256: bb22\n- conda: https://prefix.dev/conda-forge/noarch/ros-rolling-x-py-0.1.0-np2py312_0.conda\n  \
                        sha256: cc33\n  license: Apache 2.0 or something\n- conda: .\n  name: my_robot\n  version: 0.2.0\n- conda: \
                        https://prefix.dev/conda-forge/linux-64/other-1-h_0.conda\n  sha256: dd44\n";

    #[test]
    fn the_packages_of_an_environment_for_a_platform() {
        let p = pixi_packages(LOCK, "default", "linux-64").unwrap();
        let names: Vec<(&str, &str)> = p.iter().map(|p| (p.name.as_str(), p.version.as_str())).collect();
        assert_eq!(names, [("zlib", "1.3.1"), ("ros-rolling-x-py", "0.1.0"), ("my_robot", "0.2.0")]);
        assert_eq!(p[0].sha256.as_deref(), Some("aa11"));
        assert_eq!(p[0].license.as_deref(), Some("Zlib"));
        assert!(p[0].location.as_deref().unwrap().ends_with("zlib-1.3.1-hb9d3cd8_2.conda"));
        assert_eq!(p[2].location, None, "built from these sources");
        let arm = pixi_packages(LOCK, "default", "linux-aarch64").unwrap();
        assert_eq!(arm.len(), 1);
        assert_eq!(arm[0].sha256.as_deref(), Some("bb22"));
        assert!(pixi_packages(LOCK, "nope", "linux-64").unwrap_err().contains("no environment 'nope'"));
    }

    #[test]
    fn the_crates_of_a_cargo_lock() {
        let lock =
            "version = 3\n\n[[package]]\nname = \"crom\"\nversion = \"0.0.1\"\ndependencies = [\n \"libc\",\n]\n\n\
                    [[package]]\nname = \"libc\"\nversion = \"0.2.177\"\nsource = \
                    \"registry+https://github.com/rust-lang/crates.io-index\"\nchecksum = \"abcd\"\n";
        let p = cargo_packages(lock);
        assert_eq!(p.len(), 2);
        assert_eq!((p[0].name.as_str(), p[0].location.as_deref(), p[0].sha256.as_deref()), ("crom", None, None));
        assert_eq!(p[1].location.as_deref(), Some("https://crates.io/api/v1/crates/libc/0.2.177/download"));
        assert_eq!(p[1].sha256.as_deref(), Some("abcd"));
    }

    #[test]
    fn a_document_has_what_spdx_asks_for() {
        let mut p = pixi_packages(LOCK, "default", "linux-64").unwrap();
        p.extend(cargo_packages("[[package]]\nname = \"crom\"\nversion = \"0.0.1\"\n"));
        let doc = document("robot-base", &p, "2026-12-16T00:00:00Z");
        let text = doc.line();
        let back = crate::json::parse(&text).unwrap();
        for key in ["spdxVersion", "dataLicense", "SPDXID", "name", "documentNamespace", "creationInfo", "packages"] {
            assert!(back.get(key).is_some(), "{key}");
        }
        assert_eq!(back.get("spdxVersion").and_then(Value::as_str), Some("SPDX-2.3"));
        let packages = back.get("packages").and_then(Value::as_list).unwrap();
        assert_eq!(packages.len(), 4);
        for p in packages {
            for key in ["SPDXID", "name", "versionInfo", "downloadLocation", "licenseConcluded", "copyrightText"] {
                assert!(p.get(key).is_some(), "{key} in {p:?}");
            }
        }
        // A license as SPDX takes it, or said apart.
        assert_eq!(packages[0].get("licenseDeclared").and_then(Value::as_str), Some("Zlib"));
        assert_eq!(packages[1].get("licenseDeclared").and_then(Value::as_str), Some("NOASSERTION"));
        assert!(packages[1].get("comment").and_then(Value::as_str).unwrap().contains("Apache 2.0 or something"));
        assert_eq!(
            packages[0].get("externalRefs").and_then(Value::as_list).unwrap()[0]
                .get("referenceLocator")
                .and_then(Value::as_str),
            Some("pkg:conda/zlib@1.3.1")
        );
        // The same packages, the same document.
        assert_eq!(document("robot-base", &p, "2026-12-16T00:00:00Z").line(), text);
        assert_eq!(
            spdx_license("(MIT OR Apache-2.0) AND BSD-3-Clause").as_deref(),
            Some("(MIT OR Apache-2.0) AND BSD-3-Clause")
        );
        assert_eq!(spdx_license("GPL v2"), None);
        assert_eq!(spdx_license("MIT OR"), None);
        assert_eq!(spdx_license(""), None);
    }

    #[test]
    fn a_date_as_spdx_wants_it() {
        let c = created();
        assert_eq!(c.len(), 20, "{c}");
        assert!(c.ends_with('Z') && c.as_bytes()[10] == b'T', "{c}");
    }
}
