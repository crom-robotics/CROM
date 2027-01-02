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

use crom_cli::deploy::environment;
use crom_cli::deploy::packages::{
    build_pins, closure, conda_name, conda_names, discover, distro_of, manifest, pack_manifest, parse_manifest,
    source_hash, workspace_manifest, Package,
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
    let m = manifest(&app, "jazzy", &siblings, None, &[]);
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
    let m = manifest(&app, "jazzy", &siblings, None, &[]);
    assert!(
        m.contains("rust = \"*\"")
            && m.contains("[package.target.linux-aarch64.build-dependencies]\nrust-std-aarch64-unknown-linux-gnu"),
        "{m}"
    );
    // CROM itself does not need itself; without crom in the workspace it comes from the channels.
    let crom = ws(&[("crom", &["cargo"])]).remove(0);
    assert!(!manifest(&crom, "jazzy", &siblings, None, &[]).contains("ros-jazzy-crom ="));
    let none = BTreeSet::new();
    assert!(manifest(&app, "jazzy", &none, None, &[]).contains("ros-jazzy-crom = \"*\""));
    assert!(!m.contains("numpy"), "only interfaces need NumPy: {m}");
    // Interfaces generate Python too: NumPy to build them, here and for the robot.
    let msgs = ws(&[("my_msgs", &["rosidl_default_generators", "std_msgs"])]).remove(0);
    let m = manifest(&msgs, "jazzy", &siblings, None, &[]);
    assert!(m.contains("[package.host-dependencies]\nnumpy = \"*\""), "{m}");
    assert!(m.contains("[package.build-dependencies]\nnumpy = \"*\""), "{m}");
    assert!(!m.contains("[package.run-dependencies]"), "{m}");
    assert!(!m.contains("cross-python"), "built for this platform: {m}");
    // For a robot of another platform, the Python here answers as its own.
    let m = manifest(&msgs, "jazzy", &siblings, Some("linux-aarch64"), &[]);
    assert!(m.contains("python = \"*\"\ncross-python_linux-aarch64 = \"*\""), "{m}");
    assert!(m.contains("EXTRA_CMAKE_ARGS = \"-DCMAKE_FIND_ROOT_PATH_MODE_INCLUDE=BOTH\""), "{m}");
    assert!(!manifest(&msgs, "jazzy", &siblings, None, &[]).contains("EXTRA_CMAKE_ARGS"));
    assert!(!manifest(&app, "jazzy", &siblings, Some("linux-aarch64"), &[]).contains("cross-python"));
    assert!(
        workspace_manifest("\"a\", \"b\"").contains("channels = [\"a\", \"b\"]")
            && workspace_manifest("\"a\"").contains("pixi-build")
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
    let explicit = vec![
        ("ros-jazzy-ros-base".to_string(), "0.11.0".to_string()),
        ("ros-jazzy-crom".to_string(), "0.0.1".to_string()),
    ];
    let ours = vec!["ros-jazzy-crom".to_string(), "ros-jazzy-my-app".to_string()];
    let channels = "\"https://prefix.dev/robostack-jazzy\", \"conda-forge\"";
    let m = pack_manifest(channels, "linux-aarch64", Path::new("/ws/build/channel"), &explicit, &ours);
    assert!(
        m.contains(
            "channels = [\"file:///ws/build/channel\", \"https://prefix.dev/robostack-jazzy\", \"conda-forge\"]"
        ),
        "{m}"
    );
    assert!(m.contains("platforms = [\"linux-aarch64\"]"));
    // Nothing built here: no channel of ours, which would be empty.
    let plain = pack_manifest(channels, "linux-aarch64", Path::new("/ws/build/channel"), &explicit, &[]);
    assert!(plain.contains("channels = [\"https://prefix.dev/robostack-jazzy\", \"conda-forge\"]"), "{plain}");
    assert!(plain.contains("ros-jazzy-crom = \"==0.0.1\""), "{plain}");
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
    // Here by default: the robot only unpacks.
    assert_eq!(System::parse(base).unwrap().build_on, "here");
    assert_eq!(System::parse(&format!("build_on: robot\n{base}")).unwrap().build_on, "robot");
    assert_eq!(System::parse(&format!("build_on: here\n{base}")).unwrap().build_on, "here");
    let e = System::parse(&format!("build_on: cloud\n{base}")).unwrap_err();
    assert!(e.iter().any(|x| x.contains("build_on: 'cloud' is not robot or here")), "{e:?}");
    let s = System::parse(base).unwrap();
    for (name, script) in [
        ("install", environment::install_script(&s.machines[0], "e1", "aa", "bb", false)),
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
    let install = environment::install_script(&s.machines[0], "e1", "aa", "bb", false);
    assert!(
        install.contains("$gentle \"$root/tools/pixi\" install --frozen --manifest-path \"$e/pixi.toml\"")
            && install.contains("gentle=\"nice -n 19\"")
            && install.contains("PIXI_CACHE_DIR=\"$root/pkgs\"")
            && !install.contains("colcon"),
        "{install}"
    );
    assert!(environment::install_script(&s.machines[0], "e1", "aa", "bb", true).contains("for tool in colcon cmake"));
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
    let m = manifest(&all[2], "rolling", &siblings, None, &[]);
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

#[test]
fn a_robot_without_room_is_told_before_sending_and_failed_deploys_leave_nothing() {
    let gib = 1u64 << 30;
    // The iCreate3 of 2026-12-14: 1.9 GiB free; a first environment of 0.66 GiB of packages.
    let need = environment::room(gib * 2 / 3, gib * 2 / 3);
    let e = release::room_for(need, Some(gib * 19 / 10), "icreate3").unwrap_err();
    assert!(e.contains("icreate3 has 1.9 GiB free") && e.contains("about 4.3 GiB"), "{e}");
    assert!(e.contains("the current release and of the good one before it"), "{e}");
    // The next one, with a package new: it fits.
    assert!(release::room_for(environment::room(gib / 100, gib * 2 / 3), Some(gib * 19 / 10), "icreate3").is_ok());
    // Exactly enough is enough; nothing said of the room, nothing checked.
    assert!(release::room_for(gib, Some(gib), "m").is_ok());
    assert!(release::room_for(gib, Some(gib - 1), "m").is_err());
    assert!(release::room_for(u64::MAX, None, "m").is_ok());
    assert!(release::room_for(0, Some(0), "m").is_ok());
    // The machine says its free space, its pixi and what its channel has; a garbled free is
    // not believed.
    let said = "release=2\ncurrent=1\nenv=no\npixi=pixi 0.81.0\nfree=2040109465\nsum=aa  linux-64/a.conda\n\
                sum=bb  noarch/b.conda\n";
    let before = release::parse_before(said).unwrap();
    assert_eq!(before.free, Some(2_040_109_465));
    assert_eq!(before.pixi.as_deref(), Some("pixi 0.81.0"));
    assert!(before.known.contains("aa  linux-64/a.conda") && before.known.len() == 2);
    let bare = release::parse_before("release=2\npixi=\nfree=lots\n").unwrap();
    assert_eq!((bare.free, bare.pixi, bare.known.len()), (None, None, 0));
    assert_eq!(release::parse_before("release=2\n").unwrap().free, None);
}

// Runs a script of the deploy against a root of its own.
fn run_in_root(script: &str, root: &std::path::Path) -> std::process::Output {
    let script = script.replacen(&script.lines().nth(1).unwrap().to_string(), &format!("root={}", root.display()), 1);
    std::process::Command::new("bash").arg("-c").arg(script).output().unwrap()
}

#[test]
fn the_scripts_of_the_robot_clean_what_failed_and_keep_what_is_good() {
    let s =
        System::parse("system: a\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n").unwrap();
    let m = &s.machines[0];
    let root = std::env::temp_dir().join(format!("crom-deploy-clean-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    for d in
        ["envs/good", "envs/half", "envs/old", "envs/older", "envs/failed", "envs/now", "tmp/.tmpABC", "tools", "packs"]
    {
        std::fs::create_dir_all(root.join(d)).unwrap();
    }
    for e in ["good", "old", "older", "failed", "now"] {
        std::fs::write(root.join(format!("envs/{e}/.complete")), "").unwrap();
    }
    // Release 1 good (on "older"), 2 good (on "old"), 4 current (on "good"), 5 failed.
    for (r, e, good) in [(1, "older", true), (2, "old", true), (4, "good", false), (5, "failed", false)] {
        let dir = root.join(format!("releases/{r}"));
        std::fs::create_dir_all(&dir).unwrap();
        std::os::unix::fs::symlink(format!("../../envs/{e}"), dir.join("env")).unwrap();
        if good {
            std::fs::write(dir.join(".good"), "").unwrap();
        }
    }
    std::os::unix::fs::symlink("releases/4", root.join("current")).unwrap();
    std::fs::write(root.join("tmp/.tmpABC/big"), "x").unwrap();
    // Prepare: the lock, the leftovers gone, the good one kept, the room said.
    let out = run_in_root(&release::prepare_script(m, "now", "here 1"), &root);
    let said = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    assert!(root.join("envs/good/.complete").exists(), "the current one stays");
    assert!(root.join("envs/old/.complete").exists(), "the one of the good release before stays");
    assert!(!root.join("envs/older").exists(), "older ones go: gigabytes a small robot lacks");
    assert!(root.join("releases/1").is_dir(), "its release stays, for its log");
    assert!(root.join("envs/now/.complete").exists(), "the one this deploy brings stays");
    assert!(!root.join("envs/failed").exists(), "one only a failed release used is gone");
    assert!(root.join("releases/5").is_dir(), "the failed release stays, for its log");
    assert!(!root.join("envs/half").exists(), "a half environment is gone");
    assert!(root.join("tmp").is_dir() && std::fs::read_dir(root.join("tmp")).unwrap().next().is_none());
    let before = release::parse_before(&said).unwrap();
    assert!(before.has_environment && before.free.is_some_and(|f| f > 0), "{said}");
    // Room enough: nothing more goes.
    let out = run_in_root(&release::make_room_script(m, "brand-new", 0), &root);
    let said = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.success() && !said.contains("dropped=") && said.contains("free="), "{said}");
    assert!(root.join("envs/old/.complete").exists());
    // Without room for a new environment, the one of the release before goes; the current stays.
    let out = run_in_root(&release::make_room_script(m, "brand-new", u64::MAX / 2), &root);
    let said = String::from_utf8_lossy(&out.stdout);
    assert!(said.contains("dropped=2\n"), "{said}{}", String::from_utf8_lossy(&out.stderr));
    assert!(!root.join("envs/old").exists() && root.join("envs/good/.complete").exists());
    // With nothing more to drop, nothing more goes, and it says nothing.
    let out = run_in_root(&release::make_room_script(m, "brand-new", u64::MAX / 2), &root);
    assert!(out.status.success() && !String::from_utf8_lossy(&out.stdout).contains("dropped="));
    assert!(root.join("envs/good/.complete").exists(), "the current one never goes");
    let _ = std::fs::remove_dir_all(&root);
}

#[test]
fn the_versions_the_workspace_fixes_for_building_go_into_every_build() {
    let user = "[dependencies]\nfast_float = \"<9\"\n\n[feature.build.dependencies]\nrust = \"*\"\n\
                fast_float = \"<9\"   # VTK 9.7 does not find fast_float 9\ncmake = \">=3.20,<4\"\n\
                bad name = \"1\"\nquote = \"a\\\"b\"\nbare = 3\n\n[environments]\nrobot = [\"build\"]\n";
    let pins = build_pins(user);
    assert_eq!(
        pins,
        vec![("fast_float".to_string(), "<9".to_string()), ("cmake".to_string(), ">=3.20,<4".to_string())]
    );
    assert!(build_pins("").is_empty());
    assert!(build_pins("[dependencies]\nfast_float = \"<9\"\n").is_empty(), "only the build feature");
    let app = parse_manifest("<package><name>app</name><depend>pcl</depend></package>").unwrap();
    let m = manifest(&app, "rolling", &BTreeSet::new(), None, &pins);
    let host = &m[m.find("[package.host-dependencies]").expect("a host section for them")..];
    assert!(host.contains("fast_float = \"<9\"\ncmake = \">=3.20,<4\""), "{m}");
    assert!(!m[m.find("[package.run-dependencies]").unwrap_or(m.len())..].contains("fast_float"), "{m}");
}

fn bash(script: &str) -> std::process::Output {
    std::process::Command::new("bash").arg("-c").arg(script).output().unwrap()
}

fn look(root: &std::path::Path, name: &str) -> remote::JobState {
    let out = bash(&remote::job_look_script(&root.display().to_string(), name, "echo \"far of $(basename $job)\""));
    remote::parse_job(&String::from_utf8_lossy(&out.stdout)).expect("a look that reads")
}

fn until_state(root: &std::path::Path, name: &str, want: fn(&remote::JobState) -> bool) -> remote::JobState {
    let deadline = std::time::Instant::now() + Duration::from_secs(10);
    loop {
        let s = look(root, name);
        if want(&s) || std::time::Instant::now() > deadline {
            return s;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}

#[test]
fn a_long_step_runs_apart_from_its_session_and_leaves_how_it_ended() {
    let root = std::env::temp_dir().join(format!("crom-deploy-jobs-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    std::fs::create_dir_all(&root).unwrap();
    let r = root.display().to_string();
    // It goes on after the session that started it ended.
    let started = bash(&remote::job_start_script(&r, "unpack", "sleep 1\necho unpacked\n"));
    assert!(String::from_utf8_lossy(&started.stdout).contains("started=yes"));
    // Until it is there it is only starting; then, with how far it is.
    until_state(&root, "unpack", |s| *s == remote::JobState::Running("far of unpack\n".into()));
    until_pid(&root.join("jobs/unpack/pid"));
    // While it runs, a deploy is told so and touches nothing.
    std::fs::create_dir_all(root.join("tmp/.tmpKEEP")).unwrap();
    let s =
        System::parse("system: a\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n").unwrap();
    let prepare = release::prepare_script(&s.machines[0], "e", "here 1").replacen(
        &release::prepare_script(&s.machines[0], "e", "here 1").lines().nth(1).unwrap().to_string(),
        &format!("root={r}"),
        1,
    );
    let said = String::from_utf8_lossy(&bash(&prepare).stdout).to_string();
    let e = release::parse_before(&said).unwrap_err();
    assert!(e.contains("a step of an earlier deploy still runs there (unpack)"), "{e}");
    assert!(root.join("tmp/.tmpKEEP").exists() && !root.join("deploying").exists());
    // It ends: its code and what it wrote.
    let ended = until_state(&root, "unpack", |s| matches!(s, remote::JobState::Ended(..)));
    assert_eq!(ended, remote::JobState::Ended(0, "unpacked\n".into()));
    // Then a deploy goes on.
    assert!(release::parse_before(&String::from_utf8_lossy(&bash(&prepare).stdout)).is_ok());
    // One that fails says its code.
    bash(&remote::job_start_script(&r, "build", "echo broken >&2\nexit 3\n"));
    let failed = until_state(&root, "build", |s| matches!(s, remote::JobState::Ended(..)));
    assert_eq!(failed, remote::JobState::Ended(3, "broken\n".into()));
    // One killed half way (the machine went down) is lost, not running for ever.
    bash(&remote::job_start_script(&r, "slow", "sleep 30\n"));
    until_state(&root, "slow", |s| matches!(s, remote::JobState::Running(_)));
    let pid = until_pid(&root.join("jobs/slow/pid"));
    // Its whole group at once (setsid made it the leader): a child killed first lets it write an exit.
    bash(&format!("kill -KILL -- -{pid}"));
    assert_eq!(until_state(&root, "slow", |s| *s == remote::JobState::Lost), remote::JobState::Lost);
    // Killed and never collected (a container without init): a zombie is not running.
    let mut zombie = std::process::Command::new("true").spawn().unwrap();
    std::fs::create_dir_all(root.join("jobs/zombie")).unwrap();
    std::fs::write(root.join("jobs/zombie/pid"), zombie.id().to_string()).unwrap();
    let ended = std::time::Instant::now() + Duration::from_secs(5);
    while std::fs::read_to_string(format!("/proc/{}/stat", zombie.id())).is_ok_and(|s| !s.contains(") Z "))
        && std::time::Instant::now() < ended
    {
        std::thread::sleep(Duration::from_millis(10));
    }
    assert_eq!(look(&root, "zombie"), remote::JobState::Lost);
    let said = String::from_utf8_lossy(&bash(&prepare).stdout).to_string();
    assert!(!said.contains("step=zombie"), "a zombie does not hold the robot: {said}");
    zombie.wait().unwrap();
    // Nothing that reads, nothing believed.
    assert_eq!(remote::parse_job(""), None);
    // An exit code that could not be written (a full disk): ended without saying how.
    assert_eq!(remote::parse_job("exit=\n"), Some(remote::JobState::Lost));
    assert_eq!(remote::parse_job("exit=x\n"), Some(remote::JobState::Lost));
    assert_eq!(remote::parse_job("hello\n"), None);
    let _ = std::fs::remove_dir_all(&root);
}

// A switch followed as it writes: what tail showed is not the result, the job's file is. A
// tail that stops short (a watch the system refuses, a writer gone before its last lines
// were read) cut the end of a switch, which then said nothing of how it ended.
#[test]
fn a_followed_step_says_all_it_wrote_even_when_tail_stops_short() {
    let root = std::env::temp_dir().join(format!("crom-deploy-follow-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    std::fs::create_dir_all(root.join("bin")).unwrap();
    let r = root.display().to_string();
    // A tail that shows the first line, and gives up once the step has ended.
    let tail = root.join("bin/tail");
    let job = root.join("jobs/switch");
    std::fs::write(
        &tail,
        format!(
            "#!/bin/bash\nwhile [ ! -s {o} ]; do sleep 0.05; done\nhead -n 1 {o}\n\
             while [ ! -e {e} ]; do sleep 0.05; done\nexit 1\n",
            o = job.join("out").display(),
            e = job.join("exit").display()
        ),
    )
    .unwrap();
    std::fs::set_permissions(&tail, std::os::unix::fs::PermissionsExt::from_mode(0o755)).unwrap();
    let step = "echo from=2\nsleep 0.5\necho to=1\necho outcome=committed\n";
    assert!(
        String::from_utf8_lossy(&bash(&remote::job_start_script(&r, "switch", step)).stdout).contains("started=yes")
    );
    let followed = std::process::Command::new("bash")
        .arg("-c")
        .arg(remote::follow_script(&r, "switch"))
        .env("PATH", format!("{}:{}", root.join("bin").display(), std::env::var("PATH").unwrap_or_default()))
        .output()
        .unwrap();
    let said = String::from_utf8_lossy(&followed.stdout).to_string();
    let ended = remote::ended_job(&said).unwrap_or_else(|| panic!("ended: {said}"));
    assert_eq!((ended.code, ended.stdout.as_str()), (Some(0), "from=2\nto=1\noutcome=committed\n"), "{said}");
    // Before it ended, or with nothing that reads, nothing is believed.
    assert!(remote::ended_job("from=2\n").is_none());
    assert!(remote::ended_job("from=2\n\ncrom-job-exit=x\n").is_none());
    let _ = std::fs::remove_dir_all(&root);
}

fn until_pid(file: &std::path::Path) -> u32 {
    let deadline = std::time::Instant::now() + Duration::from_secs(5);
    loop {
        if let Some(pid) = std::fs::read_to_string(file).ok().and_then(|t| t.trim().parse().ok()) {
            return pid;
        }
        assert!(std::time::Instant::now() < deadline, "no pid in {}", file.display());
        std::thread::sleep(Duration::from_millis(20));
    }
}
