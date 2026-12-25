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

//! The supply chain of a release (D-114, D-169): the whole release tree as the machine has
//! it, signed by the authority of the user, checked on the machine with the tools of its
//! system by the very verifier the machine runs, outside the release, before anything of the
//! release runs: every byte, link, mode and file, and nothing more.

use crom_cli::deploy::system::System;
use std::os::unix::fs::PermissionsExt;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::Mutex;

const BASE: &str = "system: s\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n";

// The authority that signs is chosen by a variable of the process: one test at a time.
static AUTHORITY: Mutex<()> = Mutex::new(());

fn dir(tag: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("crom-supply-{}-{tag}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

fn has_tools() -> bool {
    let has = |t: &str| {
        Command::new("sh").args(["-c", &format!("command -v {t}")]).output().is_ok_and(|o| o.status.success())
    };
    has("openssl") && has("sha256sum") && has("find")
}

// A machine as deploy leaves it: the verifier and the authority outside the releases, and
// release 1 with what a build leaves (a binary, a library, the setup script, sources), its
// environment as a link, and the files written by the computer. Its processes say they ran.
fn machine(tag: &str, security: &Path) -> PathBuf {
    let root = dir(tag);
    let release = root.join("releases/1");
    let s = System::parse(&format!("{BASE}restart:\n  /p:\n    max: 2\n    within: 60s\n")).unwrap();
    crom_cli::deploy::write_release_files(&s, "m", &release).unwrap();
    let ran = "#!/bin/bash\necho \"$(basename \"$0\")\" >> \"$(dirname \"$0\")/../../../ran\"\n";
    for (path, text, exec) in [
        ("bin/cromd", ran, true),
        ("bin/p", ran, true),
        ("install/bin/node", "\x7fELF node", true),
        ("install/lib/libnode.so", "\x7fELF library", false),
        ("install/setup.bash", "export AMENT_PREFIX_PATH=x\n", false),
        ("src/pkg/main.py", "print('hi')\n", false),
    ] {
        let p = release.join(path);
        std::fs::create_dir_all(p.parent().unwrap()).unwrap();
        std::fs::write(&p, text).unwrap();
        std::fs::set_permissions(&p, std::fs::Permissions::from_mode(if exec { 0o755 } else { 0o644 })).unwrap();
    }
    for e in ["e", "other"] {
        std::fs::create_dir_all(root.join("envs").join(e)).unwrap();
        std::fs::write(root.join("envs").join(e).join("pixi.lock"), format!("lock {e}\n")).unwrap();
    }
    std::os::unix::fs::symlink("../../envs/e", release.join("env")).unwrap();
    std::os::unix::fs::symlink("releases/1", root.join("current")).unwrap();
    std::fs::create_dir_all(root.join("tools")).unwrap();
    let verifier = root.join(crom_cli::security::VERIFIER);
    std::fs::write(&verifier, crom_cli::security::verifier()).unwrap();
    std::fs::set_permissions(&verifier, std::fs::Permissions::from_mode(0o755)).unwrap();
    // Listed there, signed here, as a deploy does.
    let listed = verify(&root, &["list", &release.display().to_string()]);
    assert!(listed.0, "{}", listed.1);
    std::env::set_var("CROM_SECURITY_DIR", security);
    crom_cli::deploy::sign_manifest(&listed.2, &release).unwrap();
    std::fs::create_dir_all(root.join("trust")).unwrap();
    std::fs::copy(security.join("ca.pem"), root.join("trust/ca.pem")).unwrap();
    root
}

// Runs the verifier of `root`: whether it passed, what it said on its error, and its output.
fn verify(root: &Path, words: &[&str]) -> (bool, String, String) {
    let out = Command::new(root.join(crom_cli::security::VERIFIER))
        .args(words)
        .env("XDG_CONFIG_HOME", root.join("config"))
        .output()
        .unwrap();
    (
        out.status.success(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
    )
}

fn check(root: &Path) -> (bool, String) {
    let release = root.join("releases/1").display().to_string();
    let (ok, err, out) = verify(root, &["check", &root.join("trust/ca.pem").display().to_string(), &release]);
    (ok && out.trim() == "covers=all", err)
}

// Verifies TL-3.
#[test]
fn a_signed_release_is_its_whole_tree_and_nothing_else() {
    if !has_tools() {
        eprintln!("no openssl, sha256sum or find here: not tried");
        return;
    }
    let _one = AUTHORITY.lock().unwrap_or_else(|e| e.into_inner());
    let security = dir("sign-authority");
    let root = machine("sign", &security);
    let release = root.join("releases/1");
    assert!(security.join("ca.key").is_file(), "an authority was made by the first signature");
    let manifest = std::fs::read_to_string(release.join(crom::release::MANIFEST)).unwrap();
    let m = crom::release::Manifest::parse(&manifest).unwrap();
    for path in [
        "install/bin/node",
        "install/lib/libnode.so",
        "install/setup.bash",
        "src/pkg/main.py",
        "units/crom-s-p.service",
    ] {
        assert_eq!(m.get(path).map(|e| e.kind), Some('f'), "{path} in {manifest}");
    }
    assert_eq!(m.get("env").map(|e| (e.kind, e.digest.as_str())), Some(('l', "../../envs/e")));
    assert_eq!(m.get("bin/cromd").map(|e| e.mode.as_str()), Some("755"));
    assert_eq!(m.environment, crom::release::hash_file(&root.join("envs/e/pixi.lock")).unwrap(), "its digest");
    assert_eq!(check(&root), (true, String::new()));

    // Each change refused, saying what: a binary, a library, the setup script, a link, a
    // unit, a mode, a file added, a file missing.
    let byte = |path: &str| {
        let p = release.join(path);
        let mut b = std::fs::read(&p).unwrap();
        b[0] ^= 1;
        std::fs::write(&p, b).unwrap();
    };
    type Case<'a> = (&'a str, Box<dyn Fn() + 'a>, Box<dyn Fn() + 'a>);
    let cases: Vec<Case> = vec![
        ("install/bin/node changed", Box::new(|| byte("install/bin/node")), Box::new(|| byte("install/bin/node"))),
        (
            "install/lib/libnode.so changed",
            Box::new(|| byte("install/lib/libnode.so")),
            Box::new(|| byte("install/lib/libnode.so")),
        ),
        (
            "install/setup.bash changed",
            Box::new(|| byte("install/setup.bash")),
            Box::new(|| byte("install/setup.bash")),
        ),
        (
            "units/crom-s-p.service changed",
            Box::new(|| byte("units/crom-s-p.service")),
            Box::new(|| byte("units/crom-s-p.service")),
        ),
        (
            "env changed",
            Box::new(|| {
                std::fs::remove_file(release.join("env")).unwrap();
                std::os::unix::fs::symlink("../../envs/other", release.join("env")).unwrap();
            }),
            Box::new(|| {
                std::fs::remove_file(release.join("env")).unwrap();
                std::os::unix::fs::symlink("../../envs/e", release.join("env")).unwrap();
            }),
        ),
        (
            "bin/p changed",
            Box::new(|| {
                std::fs::set_permissions(release.join("bin/p"), std::fs::Permissions::from_mode(0o777)).unwrap()
            }),
            Box::new(|| {
                std::fs::set_permissions(release.join("bin/p"), std::fs::Permissions::from_mode(0o755)).unwrap()
            }),
        ),
        (
            "install/lib/extra.so is not in the manifest",
            Box::new(|| std::fs::write(release.join("install/lib/extra.so"), "evil").unwrap()),
            Box::new(|| std::fs::remove_file(release.join("install/lib/extra.so")).unwrap()),
        ),
        (
            "src/pkg/main.py is missing",
            Box::new(|| std::fs::rename(release.join("src/pkg/main.py"), root.join("main.py")).unwrap()),
            Box::new(|| std::fs::rename(root.join("main.py"), release.join("src/pkg/main.py")).unwrap()),
        ),
    ];
    for (said, change, undo) in &cases {
        change();
        let (ok, why) = check(&root);
        assert!(!ok && why.contains(said), "{said}: {why}");
        undo();
        assert_eq!(check(&root), (true, String::new()), "{said}, undone");
    }
    // The environment it was signed with changed under it (its lock): said.
    std::fs::write(root.join("envs/e/pixi.lock"), "lock changed\n").unwrap();
    let (ok, why) = check(&root);
    assert!(!ok && why.contains("the environment of the release changed"), "{why}");
    std::fs::write(root.join("envs/e/pixi.lock"), "lock e\n").unwrap();
    // What a running release writes is not signed: its journal, logs, marks and caches.
    for f in ["journal", "start.log", ".good", "install/lib/__pycache__/m.pyc"] {
        let p = release.join(f);
        std::fs::create_dir_all(p.parent().unwrap()).unwrap();
        std::fs::write(p, "x").unwrap();
    }
    assert_eq!(check(&root), (true, String::new()));
    // A name that cannot be listed is refused when listing, not signed.
    std::fs::write(release.join("src/a\\b"), "x").unwrap();
    let (ok, why, _) = verify(&root, &["list", &release.display().to_string()]);
    assert!(!ok && why.contains("cannot be signed"), "{why}");
    std::fs::remove_file(release.join("src/a\\b")).unwrap();
    // The manifest changed to match a changed file: its signature no longer does.
    std::fs::write(release.join(crom::release::MANIFEST), manifest.replacen('a', "b", 1)).unwrap();
    let (ok, why) = check(&root);
    assert!(!ok && why.contains("not signed by the authority this machine trusts"), "{why}");
    std::fs::write(release.join(crom::release::MANIFEST), &manifest).unwrap();
    // Signed by another authority: refused.
    std::env::set_var("CROM_SECURITY_DIR", root.join("other"));
    crom_cli::deploy::sign_manifest(&manifest, &release).unwrap();
    let (ok, why) = check(&root);
    assert!(!ok && why.contains("not signed by the authority this machine trusts"), "{why}");
    // What is not a manifest is not signed.
    assert!(crom_cli::deploy::sign_manifest("nonsense\n", &root.join("x")).unwrap_err().contains("no manifest"));
    std::env::remove_var("CROM_SECURITY_DIR");
    let _ = std::fs::remove_dir_all(&root);
    let _ = std::fs::remove_dir_all(&security);
}

// A release made before D-169 is still checked as it was signed, and said to cover only its
// configuration.
#[test]
fn a_release_signed_before_is_read_and_said_to_cover_its_configuration() {
    if !has_tools() {
        return;
    }
    let _one = AUTHORITY.lock().unwrap_or_else(|e| e.into_inner());
    let security = dir("legacy-authority");
    let root = machine("legacy", &security);
    let release = root.join("releases/1");
    std::fs::remove_file(release.join(crom::release::MANIFEST)).unwrap();
    std::fs::remove_file(release.join(crom::release::SIGNATURE)).unwrap();
    std::fs::write(
        release.join(crom::release::LEGACY_MANIFEST),
        format!("{}  crom.restart\n", crom::release::hash_file(&release.join("crom.restart")).unwrap()),
    )
    .unwrap();
    let files = crom_cli::security::Files { dir: security.clone() };
    crom_cli::security::sign(
        &files,
        &release.join(crom::release::LEGACY_MANIFEST),
        &release.join(crom::release::LEGACY_SIGNATURE),
    )
    .unwrap();
    let anchor = root.join("trust/ca.pem").display().to_string();
    let (ok, why, out) = verify(&root, &["check", &anchor, &release.display().to_string()]);
    assert!(ok && out.trim() == "covers=configuration", "{why}{out}");
    std::fs::write(release.join("crom.restart"), "changed").unwrap();
    let (ok, why, _) = verify(&root, &["check", &anchor, &release.display().to_string()]);
    assert!(!ok && why.contains("crom.restart: FAILED"), "{why}");
    let _ = std::fs::remove_dir_all(&root);
    let _ = std::fs::remove_dir_all(&security);
}

// Verifies TL-3.
#[test]
fn every_unit_checks_its_release_before_any_of_it_runs_and_with_rigor_refuses_to() {
    if !has_tools() {
        return;
    }
    let _one = AUTHORITY.lock().unwrap_or_else(|e| e.into_inner());
    let security = dir("units-authority");
    let root = machine("units", &security);
    let release = root.join("releases/1");
    // The units installed are those of the release.
    let units = root.join("config/systemd/user");
    std::fs::create_dir_all(&units).unwrap();
    for u in std::fs::read_dir(release.join("units")).unwrap() {
        let u = u.unwrap().path();
        std::fs::copy(&u, units.join(u.file_name().unwrap())).unwrap();
    }
    let ran = || std::fs::read_to_string(root.join("ran")).unwrap_or_default();
    let start = |process: &str, required: bool| {
        let mut words = vec!["start", root.to_str().unwrap(), process];
        if required {
            words.push("--required");
        }
        let _ = std::fs::remove_file(root.join("ran"));
        verify(&root, &words)
    };
    // As it was signed: the daemon checks all of it and runs; a process after it too.
    assert!(start("cromd", true).0 && ran() == "cromd\n");
    assert!(start("p", true).0 && ran() == "p\n");
    // A library changed: with rigor nothing of the release runs, and what changed is said.
    let lib = release.join("install/lib/libnode.so");
    std::fs::write(&lib, "\x7fELF library, changed").unwrap();
    for process in ["cromd", "p"] {
        let (ok, why, _) = start(process, true);
        assert!(!ok && ran().is_empty() && why.contains("install/lib/libnode.so changed"), "{process}: {why}");
    }
    // Without rigor it is said, and the release runs (simple by default).
    let (ok, why, _) = start("cromd", false);
    assert!(ok && ran() == "cromd\n" && why.contains("is not what was signed"), "{why}");
    std::fs::write(&lib, "\x7fELF library").unwrap();
    assert!(start("cromd", true).0);
    // A unit edited where systemd reads it: the daemon does not start.
    std::fs::write(units.join("crom-s-p.service"), "[Service]\nExecStart=/bin/evil\n").unwrap();
    let (ok, why, _) = start("cromd", true);
    assert!(!ok && ran().is_empty() && why.contains("the unit crom-s-p.service installed"), "{why}");
    std::fs::copy(release.join("units/crom-s-p.service"), units.join("crom-s-p.service")).unwrap();
    // No authority to check against: refused with rigor.
    std::fs::remove_file(root.join("trust/ca.pem")).unwrap();
    let (ok, why, _) = start("cromd", true);
    assert!(!ok && ran().is_empty() && why.contains("no authority to check the release against"), "{why}");
    // The units call the verifier outside the release; the scripts no longer check anything.
    let mut closed = System::parse(BASE).unwrap();
    closed.closed = true;
    let m = &closed.machines[0];
    let unit = crom_cli::deploy::units::cromd_unit(&closed, m);
    assert!(unit.contains("ExecStart=%h/crom/tools/crom-verify start %h/crom cromd --required\n"), "{unit}");
    let plain = System::parse(BASE).unwrap();
    let unit = crom_cli::deploy::units::process_unit(&plain, &plain.machines[0], &plain.machines[0].processes[0]);
    assert!(unit.contains("ExecStart=%h/crom/tools/crom-verify start %h/crom p\n"), "{unit}");
    assert!(!crom_cli::deploy::units::cromd_script(&closed, m).contains("ca.pem"));
    let _ = std::fs::remove_dir_all(&root);
    let _ = std::fs::remove_dir_all(&security);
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
