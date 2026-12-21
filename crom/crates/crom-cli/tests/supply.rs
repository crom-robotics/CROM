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

//! The supply chain of a release (D-114): signed by the authority of the user, checked on the
//! machine with the tools of its system (openssl, sha256sum) by the very script the machine
//! runs, before the release is started and each time cromd starts.

use crom_cli::deploy::system::System;
use std::path::{Path, PathBuf};
use std::process::Command;

const BASE: &str = "system: s\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n";

fn dir(tag: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("crom-supply-{}-{tag}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

fn has_openssl() -> bool {
    Command::new("openssl").arg("version").output().is_ok_and(|o| o.status.success())
}

// Runs the check the machine runs, against `anchor`: whether it passes, and what it said.
fn check(anchor: &Path, release: &Path) -> (bool, String) {
    let script =
        crom_cli::security::verify_script(&format!("'{}'", anchor.display()), &format!("'{}'", release.display()));
    let out = Command::new("bash").args(["-c", &script]).output().unwrap();
    (out.status.success(), String::from_utf8_lossy(&out.stderr).into_owned())
}

// Verifies TL-3.
#[test]
fn a_signed_release_is_what_runs_and_nothing_else() {
    if !has_openssl() {
        eprintln!("no openssl here: not tried");
        return;
    }
    let root = dir("sign");
    // The authority of the user, made by the first signature.
    std::env::set_var("CROM_SECURITY_DIR", root.join("security"));
    let s = System::parse(&format!("{BASE}restart:\n  /p:\n    max: 2\n    within: 60s\n")).unwrap();
    let release = root.join("releases/1");
    crom_cli::deploy::write_release_files(&s, "m", &release).unwrap();
    crom_cli::deploy::sign_release(&release).unwrap();
    let anchor = root.join("security/ca.pem");
    assert!(anchor.is_file() && root.join("security/ca.key").is_file(), "an authority was made");
    let manifest = std::fs::read_to_string(release.join(crom::release::MANIFEST)).unwrap();
    assert!(manifest.contains("  crom.restart\n") && manifest.contains("  bin/cromd\n"), "{manifest}");
    assert_eq!(check(&anchor, &release), (true, String::new()));

    // A file changed on the machine: refused, and which.
    let modes = release.join("crom.restart");
    let kept = std::fs::read(&modes).unwrap();
    std::fs::write(&modes, b"/p\t100\t60000000000\t5000000000\n").unwrap();
    let (ok, said) = check(&anchor, &release);
    assert!(!ok && said.contains("crom.restart: FAILED"), "{said}");
    std::fs::write(&modes, &kept).unwrap();
    // A file missing.
    let script = release.join("bin/cromd");
    let kept = std::fs::read(&script).unwrap();
    std::fs::remove_file(&script).unwrap();
    let (ok, said) = check(&anchor, &release);
    assert!(!ok && said.contains("bin/cromd"), "{said}");
    std::fs::write(&script, &kept).unwrap();
    assert!(check(&anchor, &release).0);
    // The manifest changed to match a changed file: its signature no longer does.
    std::fs::write(release.join(crom::release::MANIFEST), manifest.replacen('a', "b", 1)).unwrap();
    let (ok, said) = check(&anchor, &release);
    assert!(!ok && said.contains("not signed by the authority this machine trusts"), "{said}");
    std::fs::write(release.join(crom::release::MANIFEST), &manifest).unwrap();
    // Signed by another authority: refused.
    std::env::set_var("CROM_SECURITY_DIR", root.join("other"));
    crom_cli::deploy::sign_release(&release).unwrap();
    let (ok, said) = check(&anchor, &release);
    assert!(!ok && said.contains("not signed by the authority this machine trusts"), "{said}");
    std::env::remove_var("CROM_SECURITY_DIR");
    let _ = std::fs::remove_dir_all(&root);
}

// Verifies TL-3.
#[test]
fn cromd_checks_its_release_each_time_it_starts_and_with_rigor_refuses_to() {
    let plain = System::parse(BASE).unwrap();
    let script = crom_cli::deploy::units::cromd_script(&plain, &plain.machines[0]);
    assert!(script.contains("/trust/ca.pem"), "{script}");
    assert!(script.contains("sha256sum -c --quiet --strict release.sha256"), "{script}");
    // Without rigor it says so and starts; with it, it does not start.
    assert!(script.contains("the release is not what was signed\" >&2; true"), "{script}");
    let mut closed = System::parse(BASE).unwrap();
    closed.closed = true;
    let script = crom_cli::deploy::units::cromd_script(&closed, &closed.machines[0]);
    assert!(script.contains("the release is not what was signed\" >&2; exit 1"), "{script}");
    assert!(script.contains("no authority to check the release against ($anchor)\" >&2; exit 1"), "{script}");
    // And the script is shell that bash reads.
    let out = Command::new("bash").args(["-n", "-c", &script]).output().unwrap();
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
}

#[test]
fn crom_sbom_says_what_crom_is_made_of() {
    let text = crom_cli::sbom::run(&crom_cli::sbom::Request::default()).unwrap();
    let doc = crom_cli::json::parse(&text).unwrap();
    let packages = doc.get("packages").and_then(crom_cli::json::Value::as_list).unwrap();
    let names: Vec<&str> =
        packages.iter().filter_map(|p| p.get("name").and_then(crom_cli::json::Value::as_str)).collect();
    for crate_ in ["crom", "crom-shm", "cromd", "libc"] {
        assert!(names.contains(&crate_), "{crate_} in {names:?}");
    }
    // What comes from crates.io says where and its checksum.
    let libc = packages.iter().find(|p| p.get("name").and_then(crom_cli::json::Value::as_str) == Some("libc")).unwrap();
    assert!(libc.get("checksums").is_some(), "{libc:?}");
    let words = ["sbom", "--machine"];
    assert!(crom_cli::sbom::parse(&words).is_err(), "--machine needs a name");
}
