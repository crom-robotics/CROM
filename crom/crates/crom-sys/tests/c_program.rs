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

//! Compiles a real C program against the header and the library, and runs it: the header is
//! valid C (and C++), it matches what the library exports, and the calling convention agrees.

use std::path::{Path, PathBuf};
use std::process::Command;

// Directory of an up-to-date libcrom_c.so: the one the package's build made when the test is
// told where it is; otherwise, as `cargo test` alone does not produce the shared
// library, and one left by an earlier `cargo build` may be stale. It is built here into a
// target directory of its own next to the one of the tests: never into the one the running
// `cargo test` uses, which a build with other settings would rewrite under it (the doctests
// after it then fail to load their crates). No network is used.
fn library_dir() -> PathBuf {
    // The one the build of the package made (colcon: CROM_C_LIBRARY_DIR), from these sources.
    if let Some(dir) = std::env::var_os("CROM_C_LIBRARY_DIR").map(PathBuf::from) {
        if dir.join("libcrom_c.so").exists() {
            return dir;
        }
    }
    let exe = std::env::current_exe().unwrap();
    let profile = exe
        .ancestors()
        .find(|dir| matches!(dir.file_name().and_then(|n| n.to_str()), Some("debug" | "release")))
        .unwrap_or_else(|| panic!("cannot tell the profile directory of {}", exe.display()));
    let target = profile.parent().unwrap().join("c_program");
    let out = target.join(profile.file_name().unwrap());
    let mut build = Command::new(std::env::var("CARGO").unwrap_or_else(|_| "cargo".to_string()));
    // From the crates vendored in the repository: with no network and no cache (CI, the
    // buildfarm) as well; its own directory keeps them apart from the running build.
    let vendor = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../vendor");
    build.args(["build", "--offline", "--locked", "-p", "crom-sys", "--lib", "--target-dir"]).arg(&target);
    build.args(["--config", "source.crates-io.replace-with=\"crom-vendor\"", "--config"]);
    build.arg(format!("source.crom-vendor.directory=\"{}\"", vendor.display()));
    if profile.ends_with("release") {
        build.arg("--release");
    }
    let built = build.current_dir(env!("CARGO_MANIFEST_DIR")).output().expect("cargo runs");
    if !built.status.success() || !out.join("libcrom_c.so").exists() {
        panic!("building libcrom_c.so into {} failed:\n{}", target.display(), String::from_utf8_lossy(&built.stderr));
    }
    out
}

fn build_and_run(compiler: &str, extra: &[&str], tag: &str) {
    let manifest = Path::new(env!("CARGO_MANIFEST_DIR"));
    let lib = library_dir();
    // Removed at the end even when an assertion fails.
    struct Work(PathBuf);
    impl Drop for Work {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }
    // The program in the target directory: /dev/shm is often mounted noexec (Docker does).
    let name = format!("crom-sys-c-{}-{tag}", std::process::id());
    let guard = Work(Path::new(env!("CARGO_TARGET_TMPDIR")).join(&name));
    let work = guard.0.clone();
    let _ = std::fs::remove_dir_all(&work);
    std::fs::create_dir_all(&work).unwrap();
    // The store where it belongs.
    let shm_guard = Work(PathBuf::from(format!("/dev/shm/{name}")));
    let shm = shm_guard.0.clone();
    let _ = std::fs::remove_dir_all(&shm);
    let program = work.join("smoke");
    let compiled = Command::new(compiler)
        .args(extra)
        .args(["-Wall", "-Wextra", "-Werror", "-pedantic"])
        .arg("-I")
        .arg(manifest.join("include"))
        .arg(manifest.join("tests/c/smoke.c"))
        .arg("-L")
        .arg(&lib)
        .args(["-lcrom_c", "-o"])
        .arg(&program)
        .output()
        .unwrap_or_else(|e| panic!("cannot run {compiler}: {e}"));
    assert!(compiled.status.success(), "{compiler} failed:\n{}", String::from_utf8_lossy(&compiled.stderr));
    // The program asks for the versioned name; an installation provides it, here a link does.
    std::os::unix::fs::symlink(lib.join("libcrom_c.so"), work.join("libcrom_c.so.0")).unwrap();
    let run = Command::new(&program).arg(&shm).env("LD_LIBRARY_PATH", &work).output().unwrap();
    let (out, err) = (String::from_utf8_lossy(&run.stdout), String::from_utf8_lossy(&run.stderr));
    assert!(run.status.success() && out.trim() == "ok", "the C program failed: {out}{err}");
    // It cleaned up after itself: no slot is left.
    let left: Vec<_> = std::fs::read_dir(&shm)
        .unwrap()
        .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
        .filter(|n| n.ends_with(".data"))
        .collect();
    assert!(left.is_empty(), "{left:?}");
}

#[test]
fn a_c_program_uses_the_library() {
    let cc = std::env::var("CC").unwrap_or_else(|_| "cc".to_string());
    build_and_run(&cc, &["-std=c99"], "c");
}

#[test]
fn the_header_is_valid_cpp_too() {
    let cxx = std::env::var("CXX").unwrap_or_else(|_| "c++".to_string());
    build_and_run(&cxx, &["-x", "c++", "-std=c++17", "-Wno-pedantic"], "cpp");
}
