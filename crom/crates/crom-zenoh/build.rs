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

//! Compiles the C shim over libzenohc and links both.
//!
//! No build dependencies: the C compiler and `ar` are called directly, so the
//! crate builds offline with what the ROS buildfarm provides.

use std::env;
use std::path::{Path, PathBuf};
use std::process::Command;

fn main() {
    println!("cargo:rerun-if-changed=shim/crom_zenoh_shim.c");
    println!("cargo:rerun-if-changed=shim/crom_zenoh_shim.h");
    for var in ["CROM_ZENOHC_PREFIX", "AMENT_PREFIX_PATH", "CONDA_PREFIX", "CC", "AR"] {
        println!("cargo:rerun-if-env-changed={var}");
    }
    if env::var_os("CARGO_FEATURE_ZENOHC").is_none() {
        return;
    }

    let prefix = find_zenohc().unwrap_or_else(|| {
        panic!(
            "libzenohc not found. Install the ROS package zenoh_cpp_vendor, set CROM_ZENOHC_PREFIX to a \
             prefix with include/zenoh.h and lib/libzenohc, or disable the `zenohc` feature."
        )
    });
    let out = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR"));
    let object = out.join("crom_zenoh_shim.o");
    let archive = out.join("libcrom_zenoh_shim.a");

    let cc = env::var("CC").unwrap_or_else(|_| "cc".to_string());
    run(Command::new(&cc)
        .args(["-c", "-O2", "-fPIC", "-Wall", "-Wextra"])
        .arg("-I")
        .arg(prefix.join("include"))
        .arg("shim/crom_zenoh_shim.c")
        .arg("-o")
        .arg(&object));
    let _ = std::fs::remove_file(&archive);
    let ar = env::var("AR").unwrap_or_else(|_| "ar".to_string());
    run(Command::new(&ar).arg("crs").arg(&archive).arg(&object));

    let lib = prefix.join("lib");
    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-search=native={}", lib.display());
    println!("cargo:rustc-link-lib=static=crom_zenoh_shim");
    println!("cargo:rustc-link-lib=dylib=zenohc");
    // Lets this crate's own tests and examples find libzenohc without LD_LIBRARY_PATH.
    println!("cargo:rustc-link-arg=-Wl,-rpath,{}", lib.display());
    // For dependents: DEP_CROM_ZENOH_SHIM_LIBDIR.
    println!("cargo:libdir={}", lib.display());
}

// First prefix that has both the header and the library.
fn find_zenohc() -> Option<PathBuf> {
    let mut candidates: Vec<PathBuf> = Vec::new();
    for var in ["CROM_ZENOHC_PREFIX", "AMENT_PREFIX_PATH", "CONDA_PREFIX"] {
        if let Some(value) = env::var_os(var) {
            candidates.extend(env::split_paths(&value));
        }
    }
    // ROS apt packages install zenoh-c under <prefix>/opt/zenoh_cpp_vendor.
    candidates.into_iter().flat_map(|p| [p.clone(), p.join("opt").join("zenoh_cpp_vendor")]).find(|p| has_zenohc(p))
}

fn has_zenohc(prefix: &Path) -> bool {
    let header = prefix.join("include").join("zenoh.h").is_file();
    let lib = ["libzenohc.so", "libzenohc.dylib", "zenohc.lib"].iter().any(|l| prefix.join("lib").join(l).is_file());
    header && lib
}

fn run(cmd: &mut Command) {
    let status = cmd.status().unwrap_or_else(|e| panic!("cannot run {cmd:?}: {e}"));
    assert!(status.success(), "{cmd:?} failed with {status}");
}
