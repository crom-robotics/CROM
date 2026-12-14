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

//! `build_on: here`: the packages of a workspace, their order, and how each is built here
//! for the robot.

use crom_cli::deploy::packages::{
    closure, conda_name, conda_names, discover, distro_of, manifest, pack_manifest, parse_manifest, source_hash,
    unpacker_name, workspace_manifest, Package,
};
use crom_cli::deploy::release;
use crom_cli::deploy::remote;
use crom_cli::deploy::system::System;
use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::time::Duration;

struct Dir(PathBuf);

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn dir(name: &str) -> Dir {
    let d = std::env::temp_dir().join(format!("crom-packages-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    Dir(d)
}

fn package(root: &Path, at: &str, name: &str, depends: &[&str]) {
    let d = root.join(at);
    std::fs::create_dir_all(&d).unwrap();
    let deps: String = depends.iter().map(|x| format!("  <depend>{x}</depend>\n")).collect();
    std::fs::write(
        d.join("package.xml"),
        format!("<?xml version=\"1.0\"?>\n<package format=\"3\">\n  <name>{name}</name>\n{deps}</package>\n"),
    )
    .unwrap();
}

#[test]
fn what_a_package_xml_says() {
    let p = parse_manifest(
        r#"<?xml version="1.0"?>
<package format="3">
  <name>my_robot</name>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <build_depend>cargo</build_depend>
  <depend>rclcpp</depend>
  <depend condition="$ROS_VERSION == 2">sensor_msgs</depend>
  <exec_depend>my_driver</exec_depend>
  <test_depend>ament_lint_auto</test_depend>
  <doc_depend>doxygen</doc_depend>
  <!-- <depend>commented_out</depend> -->
  <depends_on>not_a_tag</depends_on>
  <depend>my_robot</depend>
</package>"#,
    )
    .unwrap();
    assert_eq!(p.name, "my_robot");
    let deps: Vec<&str> = p.depends.iter().map(String::as_str).collect();
    assert_eq!(
        deps,
        ["ament_cmake", "cargo", "my_driver", "rclcpp", "sensor_msgs"],
        "not tests, docs, comments or itself"
    );
    assert!(p.cargo);
    assert!(parse_manifest("<package><description>x</description></package>").unwrap_err().contains("<name>"));
    assert!(parse_manifest("<package><name>a</name><!-- open").unwrap_err().contains("comment"));
}

#[test]
fn the_packages_of_a_workspace_as_colcon_finds_them() {
    let d = dir("discover");
    let src = d.0.join("src");
    package(&src, "repo/a", "a", &[]);
    package(&src, "repo/b", "b", &["a"]);
    // Below a package nothing is a package; a COLCON_IGNORE hides a tree; build dirs too.
    package(&src, "repo/b/test/fake", "fake", &[]);
    package(&src, "repo/deploy/example/src/x", "x", &[]);
    std::fs::write(src.join("repo/deploy/COLCON_IGNORE"), "").unwrap();
    package(&src, "repo/build/c", "c", &[]);
    // A link back up is followed once, and a link to a package elsewhere counts.
    std::os::unix::fs::symlink(&src, src.join("repo/loop")).unwrap();
    package(&d.0, "elsewhere/e", "e", &["b"]);
    std::os::unix::fs::symlink(d.0.join("elsewhere"), src.join("linked")).unwrap();
    let found = discover(&src).unwrap();
    let names: Vec<&str> = found.iter().map(|p| p.name.as_str()).collect();
    assert_eq!(names, ["a", "b", "e"]);
    // Two of the same name: which, and where.
    package(&src, "other/a", "a", &[]);
    let e = discover(&src).unwrap_err();
    assert!(e.contains("two packages called a"), "{e}");
}

fn ws(packages: &[(&str, &[&str])]) -> Vec<Package> {
    packages
        .iter()
        .map(|(name, deps)| Package {
            name: name.to_string(),
            dir: PathBuf::from(format!("/src/{name}")),
            depends: deps.iter().map(|d| d.to_string()).collect(),
            cargo: false,
            test_depends: BTreeSet::new(),
        })
        .collect()
}

#[test]
fn what_to_build_and_in_which_order() {
    let all = ws(&[("app", &["lib", "msgs", "rclcpp"]), ("lib", &["msgs"]), ("msgs", &["std_msgs"]), ("tool", &[])]);
    let order = |wanted: &[&str]| -> Vec<String> {
        let w: Vec<String> = wanted.iter().map(|s| s.to_string()).collect();
        closure(&all, &w).unwrap().iter().map(|p| p.name.clone()).collect()
    };
    assert_eq!(order(&["app"]), ["msgs", "lib", "app"], "what it needs first, nothing else");
    assert_eq!(order(&["lib", "app"]), ["msgs", "lib", "app"]);
    let everything = order(&[]);
    assert_eq!(everything.len(), 4);
    let at = |n: &str| everything.iter().position(|x| x == n).unwrap();
    assert!(at("msgs") < at("lib") && at("lib") < at("app"));
    assert!(closure(&all, &["nope".to_string()]).unwrap_err().contains("'nope' is not a package"));
    let circle = ws(&[("a", &["b"]), ("b", &["c"]), ("c", &["a"])]);
    let e = closure(&circle, &["a".to_string()]).unwrap_err();
    assert!(e.contains("a -> b -> c -> a"), "{e}");
}

#[test]
fn the_manifest_each_package_is_built_with() {
    let mut app = ws(&[("my_app", &["crom_cpp", "my_msgs", "rclcpp"])]).remove(0);
    let siblings: BTreeSet<String> = ["crom", "crom_cpp", "my_msgs", "my_app"].iter().map(|s| s.to_string()).collect();
    let m = manifest(&app, "jazzy", &siblings, None);
    assert!(m.contains("publish = true"));
    assert!(m.contains("source = { path = \"/src/my_app\" }"));
    assert!(m.contains("name = \"pixi-build-ros\""));
    // Its siblings from their sources, to build against and to run with; ROS from RoboStack.
    assert!(m.contains("[package.host-dependencies]\nros-jazzy-crom-cpp = { path = \"../crom_cpp\" }\nros-jazzy-my-msgs = { path = \"../my_msgs\" }\n"), "{m}");
    assert!(m.contains("[package.run-dependencies]\nros-jazzy-crom-cpp"), "{m}");
    assert!(!m.contains("rclcpp"), "what is not in the workspace comes from the channels: {m}");
    // It uses the CROM macros: the crom command of this machine to build it.
    assert!(m.contains("[package.build-dependencies]\nros-jazzy-crom = { path = \"../crom\" }"), "{m}");
    assert!(!m.contains("rust"));
    // With Rust: cargo here, and the standard library of the robot.
    app.cargo = true;
    let m = manifest(&app, "jazzy", &siblings, None);
    assert!(
        m.contains("rust = \"*\"")
            && m.contains("[package.target.linux-aarch64.build-dependencies]\nrust-std-aarch64-unknown-linux-gnu"),
        "{m}"
    );
    // CROM itself does not need itself; without crom in the workspace it comes from the channels.
    let crom = ws(&[("crom", &["cargo"])]).remove(0);
    assert!(!manifest(&crom, "jazzy", &siblings, None).contains("ros-jazzy-crom ="));
    let none = BTreeSet::new();
    assert!(manifest(&app, "jazzy", &none, None).contains("ros-jazzy-crom = \"*\""));
    assert!(!m.contains("numpy"), "only interfaces need NumPy: {m}");
    // Interfaces generate Python too: NumPy to build them, here and for the robot.
    let msgs = ws(&[("my_msgs", &["rosidl_default_generators", "std_msgs"])]).remove(0);
    let m = manifest(&msgs, "jazzy", &siblings, None);
    assert!(m.contains("[package.host-dependencies]\nnumpy = \"*\""), "{m}");
    assert!(m.contains("[package.build-dependencies]\nnumpy = \"*\""), "{m}");
    assert!(!m.contains("[package.run-dependencies]"), "{m}");
    assert!(!m.contains("cross-python"), "built for this platform: {m}");
    // For a robot of another platform, the Python here answers as its own.
    let m = manifest(&msgs, "jazzy", &siblings, Some("linux-aarch64"));
    assert!(m.contains("python = \"*\"\ncross-python_linux-aarch64 = \"*\""), "{m}");
    assert!(m.contains("EXTRA_CMAKE_ARGS = \"-DCMAKE_FIND_ROOT_PATH_MODE_INCLUDE=BOTH\""), "{m}");
    assert!(!manifest(&msgs, "jazzy", &siblings, None).contains("EXTRA_CMAKE_ARGS"));
    assert!(!manifest(&app, "jazzy", &siblings, Some("linux-aarch64")).contains("cross-python"));
    assert!(
        workspace_manifest("kilted").contains("robostack-kilted")
            && workspace_manifest("kilted").contains("pixi-build")
    );
}

#[test]
fn names_distros_and_lists() {
    assert_eq!(conda_name("rolling", "crom_cpp"), "ros-rolling-crom-cpp");
    assert_eq!(conda_names("jazzy", "my_pkg"), ["ros-jazzy-my-pkg".to_string(), "ros2-my-pkg".to_string()]);
    assert_eq!(
        distro_of("channels = [\"https://prefix.dev/robostack-kilted\", \"conda-forge\"]"),
        Some("kilted".into())
    );
    assert_eq!(distro_of("channels = [\"conda-forge\"]"), None);
    assert_eq!(unpacker_name("linux-aarch64"), Some("pixi-unpack-aarch64-unknown-linux-musl"));
    assert_eq!(unpacker_name("osx-arm64"), None);
    let explicit = vec![
        ("ros-jazzy-ros-base".to_string(), "0.11.0".to_string()),
        ("ros-jazzy-crom".to_string(), "0.0.1".to_string()),
    ];
    let ours = vec!["ros-jazzy-crom".to_string(), "ros-jazzy-my-app".to_string()];
    let m = pack_manifest("jazzy", "linux-aarch64", Path::new("/ws/build/channel"), &explicit, &ours);
    assert!(
        m.contains(
            "channels = [\"file:///ws/build/channel\", \"https://prefix.dev/robostack-jazzy\", \"conda-forge\"]"
        ),
        "{m}"
    );
    assert!(m.contains("platforms = [\"linux-aarch64\"]"));
    assert!(m.contains("ros-jazzy-ros-base = \"==0.11.0\""), "what the user asked for, as locked: {m}");
    assert!(m.contains("ros-jazzy-crom = \"*\"") && !m.contains("ros-jazzy-crom = \"==0.0.1\""), "ours, as built: {m}");
}

#[test]
fn a_new_name_for_what_changed() {
    let d = dir("hash");
    std::fs::create_dir_all(d.0.join("src/sub")).unwrap();
    std::fs::write(d.0.join("src/a.cpp"), "int a;").unwrap();
    std::fs::write(d.0.join("src/sub/b.cpp"), "int b;").unwrap();
    let first = source_hash(&d.0).unwrap();
    assert_eq!(first, source_hash(&d.0).unwrap());
    // What tools make does not count.
    std::fs::create_dir_all(d.0.join("build")).unwrap();
    std::fs::write(d.0.join("build/out.o"), "x").unwrap();
    assert_eq!(first, source_hash(&d.0).unwrap());
    std::fs::write(d.0.join("src/sub/b.cpp"), "int b2;").unwrap();
    let changed = source_hash(&d.0).unwrap();
    assert_ne!(first, changed);
    // A file moved is another package too.
    std::fs::rename(d.0.join("src/a.cpp"), d.0.join("src/sub/a.cpp")).unwrap();
    assert_ne!(changed, source_hash(&d.0).unwrap());
}

#[test]
fn where_it_is_built_is_in_the_description() {
    let base = "system: a\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n";
    assert_eq!(System::parse(base).unwrap().build_on, "robot");
    assert_eq!(System::parse(&format!("build_on: here\n{base}")).unwrap().build_on, "here");
    let e = System::parse(&format!("build_on: cloud\n{base}")).unwrap_err();
    assert!(e.iter().any(|x| x.contains("build_on: 'cloud' is not robot or here")), "{e:?}");
    let s = System::parse(base).unwrap();
    for (name, script) in [
        ("unpack", release::unpack_tar_script(&s.machines[0], "e1")),
        ("prebuilt", release::prebuilt_script(&s.machines[0], 3, "e1")),
    ] {
        let mut bash = std::process::Command::new("bash");
        bash.arg("-n");
        let out = remote::run(bash, &script, Duration::from_secs(10)).unwrap();
        assert!(out.ok(), "{name}: {}", out.stderr);
    }
    let prebuilt = release::prebuilt_script(&s.machines[0], 3, "e1");
    assert!(
        prebuilt.contains("ln -sfn \"../../envs/e1\" \"$release/env\"") && !prebuilt.contains("colcon"),
        "{prebuilt}"
    );
    let unpack = release::unpack_tar_script(&s.machines[0], "e1");
    assert!(
        unpack.contains("\"$root/tools/pixi-unpack\" -o \"$root/envs/e1\"") && unpack.contains("packs/environment.tar"),
        "{unpack}"
    );
}

#[test]
fn what_the_tests_of_a_package_need_comes_from_the_workspace_too() {
    // pixi-build-ros builds in an environment with the test dependencies of package.xml:
    // one of the workspace must be its own sources, not a published version of it.
    let p = parse_manifest(
        "<package><name>mpc</name><depend>core</depend><test_depend>controller</test_depend>\
         <test_depend>core</test_depend><test_depend>ament_lint_auto</test_depend></package>",
    )
    .unwrap();
    assert_eq!(p.test_depends.iter().collect::<Vec<_>>(), ["ament_lint_auto", "controller"]);
    let mut all = ws(&[("core", &[]), ("controller", &["core"]), ("mpc", &["core"])]);
    all[2].test_depends = ["controller".to_string(), "ament_lint_auto".to_string()].into_iter().collect();
    // Built before it, though only its tests need it.
    let order: Vec<String> = closure(&all, &["mpc".to_string()]).unwrap().iter().map(|p| p.name.clone()).collect();
    assert_eq!(order, ["core", "controller", "mpc"]);
    let siblings: BTreeSet<String> = ["core", "controller", "mpc"].iter().map(|s| s.to_string()).collect();
    let m = manifest(&all[2], "rolling", &siblings, None);
    let host = &m[m.find("[package.host-dependencies]").unwrap()..m.find("[package.run-dependencies]").unwrap()];
    assert!(host.contains("ros-rolling-controller = { path = \"../controller\" }"), "{m}");
    let run = &m[m.find("[package.run-dependencies]").unwrap()..];
    assert!(!run.contains("controller"), "tests do not run on the robot: {m}");
    assert!(!m.contains("ament-lint-auto"), "what is not of the workspace comes from the channels: {m}");
    // A circle through tests is said as any other.
    let mut circle = ws(&[("a", &[]), ("b", &["a"])]);
    circle[0].test_depends = ["b".to_string()].into_iter().collect();
    assert!(closure(&circle, &["a".to_string()]).unwrap_err().contains("a -> b -> a"));
}
