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

//! `crom deploy init` (D-199, D-200): profiles found on disk, the empty form, the settings of
//! the user and what a workspace says of where its ROS 2 packages come from.

use crom_cli::deploy::init::{self, Ask};
use crom_cli::deploy::profiles::{self, Profile};
use crom_cli::deploy::system::{Ros, System};
use crom_cli::deploy::{self, Request};
use crom_core::settings::{self, Settings};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};

// A directory of its own, removed when the test ends.
struct Dir(PathBuf);

impl Dir {
    fn new() -> Dir {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = std::env::temp_dir().join(format!(
            "crom-init-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        Dir(std::fs::canonicalize(&dir).unwrap())
    }

    fn make(&self, path: &str) -> PathBuf {
        let dir = self.0.join(path);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    // A profile in `path`: the empty form with a first line of its own.
    fn profile(&self, path: &str, about: &str) -> PathBuf {
        let dir = self.make(path);
        let text = init::empty("its_system", "crom@there", None, "rolling", &Settings::default());
        std::fs::write(dir.join("crom.system.yaml"), format!("# {about}\n{text}")).unwrap();
        dir
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn ask(dir: &Path, robot: Option<&str>) -> Ask {
    Ask {
        dir: dir.to_path_buf(),
        robot: robot.map(str::to_string),
        ssh: "ir@robot".into(),
        name: None,
        platform: None,
        distro: None,
        force: false,
        from: None,
        target: None,
    }
}

fn names(found: &[Profile]) -> Vec<&str> {
    found.iter().map(|p| p.name.as_str()).collect()
}

#[test]
fn profiles_are_the_directories_with_a_description() {
    let t = Dir::new();
    t.profile("src/robots/go2", "a quadruped");
    t.profile("src/robots/arm", "an arm");
    t.profile("deep/a/b/c/d/far", "too deep");
    // What tools make, and what is hidden, is not looked into.
    for made in ["build/x", "install/x", "log/x", "target/x", ".pixi/x", "node_modules/x", ".hidden/x"] {
        t.profile(made, "made by a tool");
    }
    // Nothing below a profile is: a deployment holds sources that hold descriptions.
    t.profile("src/robots/go2/src/examples", "inside another");
    // COLCON_IGNORE says it is not a package: it is a profile all the same.
    std::fs::write(t.0.join("src/robots/COLCON_IGNORE"), "").unwrap();
    // A link is not followed.
    let elsewhere = Dir::new();
    elsewhere.profile("linked", "behind a link");
    std::os::unix::fs::symlink(elsewhere.0.join("linked"), t.0.join("src/link")).unwrap();

    let (found, all) = profiles::search(std::slice::from_ref(&t.0), 4, None);
    assert!(all);
    assert_eq!(names(&found), ["arm", "go2"], "{found:?}");
    assert_eq!(found[1].about, "a quadruped");
    assert_eq!(found[1].dir, t.0.join("src/robots/go2"));
    assert_eq!(found[1].error, None);
    // Deeper when asked; the levels are those below the root.
    assert_eq!(names(&profiles::search(std::slice::from_ref(&t.0), 6, None).0), ["far", "arm", "go2"]);
    assert_eq!(names(&profiles::search(std::slice::from_ref(&t.0), 2, None).0), [""; 0]);
    assert_eq!(names(&profiles::search(std::slice::from_ref(&t.0), 3, None).0), ["arm", "go2"]);
    // A root that is a profile is one, and nothing below it is looked at.
    assert_eq!(names(&profiles::search(&[t.0.join("src/robots/go2")], 4, None).0), ["go2"]);
    // Roots in their order, what two of them reach said once; one that is not there is nothing.
    let roots = [t.0.join("src/robots/go2"), t.0.clone(), t.0.join("nowhere"), elsewhere.0.clone()];
    assert_eq!(names(&profiles::search(&roots, 4, None).0), ["go2", "arm", "linked"]);
    // Out of time: what was found by then, and that it is not all.
    let past = std::time::Instant::now() - std::time::Duration::from_secs(1);
    assert_eq!(profiles::search(std::slice::from_ref(&t.0), 4, Some(past)), (Vec::new(), false));
    let later = std::time::Instant::now() + std::time::Duration::from_secs(60);
    assert_eq!(profiles::search(std::slice::from_ref(&t.0), 4, Some(later)).0.len(), 2);
}

#[test]
fn they_are_looked_for_here_in_the_active_workspace_and_where_the_settings_say() {
    let here = Path::new("/work/here");
    let settings =
        Settings { profile_dirs: vec!["~/robots".into(), "/opt/robots".into(), "~".into()], ..Settings::default() };
    let prefixes = std::ffi::OsString::from("/ws/a/install:/ws/b/install");
    let roots = profiles::roots(None, here, Some(&prefixes), &settings, Some(Path::new("/home/u")));
    let expected: Vec<PathBuf> = ["/work/here", "/ws/a", "/ws/b", "/home/u/robots", "/opt/robots", "/home/u"]
        .iter()
        .map(PathBuf::from)
        .collect();
    assert_eq!(roots, expected);
    // Nothing active, nothing said: here only.
    assert_eq!(profiles::roots(None, here, None, &Settings::default(), None), [PathBuf::from("/work/here")]);
    // Without a home, `~/` stays as it is written: a directory that is not there.
    assert_eq!(profiles::roots(None, here, None, &settings, None)[1], PathBuf::from("~/robots"));
    // --from: there only.
    let from = profiles::roots(Some(Path::new("/x")), here, Some(&prefixes), &settings, Some(Path::new("/home/u")));
    assert_eq!(from, [PathBuf::from("/x")]);
}

#[test]
fn a_profile_is_named_by_its_directory_or_by_its_path_when_the_name_repeats() {
    let t = Dir::new();
    t.profile("a/kobuki", "one");
    t.profile("b/kobuki", "another");
    t.profile("a/arm", "an arm");
    t.profile("a/custom", "named as the empty form");
    let broken = t.make("a/broken");
    std::fs::write(broken.join("crom.system.yaml"), "# half written\nsystem: x\nmachines: 3\n").unwrap();
    let outside = Dir::new();
    let unlisted = outside.profile("mine", "not under any root");

    let (found, _) = profiles::search(std::slice::from_ref(&t.0), 4, None);
    let labels = profiles::labels(&found, &t.0);
    assert_eq!(labels, ["arm", "broken", "a/custom", "a/kobuki", "b/kobuki"]);
    // From elsewhere, a path is said whole.
    assert_eq!(profiles::labels(&found, &outside.0)[3], t.0.join("a/kobuki").display().to_string());
    assert_eq!(profiles::shown(&t.0, &t.0), ".");

    assert_eq!(profiles::find("arm", &found, &t.0).unwrap().about, "an arm");
    assert_eq!(profiles::find("b/kobuki", &found, &t.0).unwrap().about, "another");
    let e = profiles::find("kobuki", &found, &t.0).unwrap_err();
    assert!(e.contains("more than one profile 'kobuki'") && e.contains("a/kobuki, b/kobuki"), "{e}");
    // A path to a directory with a description, listed or not.
    assert_eq!(profiles::find(unlisted.to_str().unwrap(), &found, &t.0).unwrap().about, "not under any root");
    assert_eq!(profiles::find("./a/arm", &found, &t.0).unwrap().name, "arm");
    let e = profiles::find("nao", &found, &t.0).unwrap_err();
    assert!(e.contains("no profile 'nao'") && e.contains("custom, arm, broken") && e.contains("--list"), "{e}");
    // One that does not read is listed with why, and cannot be started from.
    assert!(found[1].error.as_deref().is_some_and(|e| e.contains("machines")), "{:?}", found[1].error);
    let e = profiles::find("broken", &found, &t.0).unwrap_err();
    assert!(e.contains("does not read") && e.contains("a/broken/crom.system.yaml"), "{e}");

    let text = init::listed(&[t.0.clone(), outside.0.clone()], &t.0, 4);
    for said in [
        "profiles for crom deploy init --robot:\n",
        "  custom    the empty form",
        "  arm       an arm  (a/arm)\n",
        "  broken    does not read: ",
        "  a/custom  named as the empty form\n",
        "  b/kobuki  another\n",
        "  mine      not under any root  (",
        "looked for 4 levels deep under: ., ",
    ] {
        assert!(text.contains(said), "no {said:?} in\n{text}");
    }
    // The notice of a licence is not what a description says of itself; a long line is cut.
    let licensed = t.make("a/licensed");
    let long = "It does a great many things, one after the other, and says every one of them here at length.";
    let text = init::empty("s", "a@b", None, "rolling", &Settings::default());
    std::fs::write(
        licensed.join("crom.system.yaml"),
        format!("# Copyright 2026 Someone\n#\n# Licensed under a licence.\n\n# {long}\n{text}"),
    )
    .unwrap();
    let about = Profile::at(&licensed).unwrap().about;
    assert_eq!(about, format!("{}...", long[..72].trim_end()));
    std::fs::write(licensed.join("crom.system.yaml"), &text).unwrap();
    assert!(Profile::at(&licensed).unwrap().about.starts_with("A robot of your own"));
    // A root said twice is looked in, and said, once.
    let twice = init::listed(&[t.0.clone(), t.0.join(".")], &t.0, 4);
    assert!(twice.ends_with("under: .\n"), "{twice}");
    // None found: the empty form, and where it looked.
    let none = init::listed(&[outside.make("empty")], &outside.0, 4);
    assert_eq!(none.lines().count(), 3, "{none}");
}

#[test]
fn a_value_is_set_in_its_line_and_the_rest_is_kept() {
    let text = "# A robot.\nsystem: old      # its name\ndomain: 3\nmachines:\n  # The robot.\n  robot:\n    ssh: a@b            # how it is reached\n    platform: linux-64\n    processes:\n      p:\n        run: x\n  laptop:\n    ssh: \"me@lap#top\"  # quoted\n";
    let named = profiles::set(text, &["system"], "new").unwrap();
    assert!(named.contains("system: new      # its name\n"), "{named}");
    assert_eq!(named.replace("system: new", "system: old"), text, "only that line changes");
    let reached = profiles::set(text, &["machines", "robot", "ssh"], "ir@192.168.1.56:2222").unwrap();
    assert!(reached.contains("    ssh: ir@192.168.1.56:2222 # how it is reached\n"), "{reached}");
    assert!(reached.contains("    ssh: \"me@lap#top\"  # quoted\n"), "the other machine is as it was: {reached}");
    let other = profiles::set(text, &["machines", "laptop", "ssh"], "u@h").unwrap();
    assert!(other.contains("    ssh: u@h           # quoted\n") && other.contains("    ssh: a@b "), "{other}");
    assert!(profiles::set(text, &["machines", "robot", "platform"], "linux-aarch64")
        .unwrap()
        .contains("    platform: linux-aarch64\n"));
    // A key that is not there is added under what holds it.
    let added = profiles::set(text, &["machines", "laptop", "platform"], "linux-64").unwrap();
    assert!(added.contains("  laptop:\n    platform: linux-64\n    ssh: \"me@lap#top\""), "{added}");
    assert!(profiles::set("domain: 0\n", &["system"], "s").unwrap().starts_with("system: s\n"));
    // What cannot be set is said, never guessed.
    for (text, path, said) in [
        ("machines: {robot: {ssh: a@b}}\n", &["machines", "robot", "ssh"][..], "'machines' is written on one line"),
        ("machines:\n  robot: {ssh: a@b}\n", &["machines", "robot", "ssh"], "'robot' is written on one line"),
        ("machines:\n  robot:\n    ssh: [a, b]\n", &["machines", "robot", "ssh"], "not a single value"),
        ("machines:\n  robot:\n    ssh:\n      a: b\n", &["machines", "robot", "ssh"], "not a single value"),
        ("machines:\n  robot:\n    ssh: a\n", &["machines", "arm", "ssh"], "no 'arm' to set it in"),
        ("system: x\n", &["machines", "robot", "ssh"], "no 'machines' to set it in"),
    ] {
        let e = profiles::set(text, path, "v").unwrap_err();
        assert!(e.contains(said), "{text:?}: {e}");
    }
    // A file without a last line end keeps none.
    assert_eq!(profiles::set("system: a", &["system"], "b").unwrap(), "system: b");
}

#[test]
fn the_empty_form_names_no_robot_and_takes_any_distribution() {
    let t = Dir::new();
    let settings = Settings::default();
    let said = init::init_from(&ask(&t.0, None), &settings, &[], &t.0).unwrap();
    assert!(said.contains("the empty form") && said.contains("ROS 2 rolling") && said.contains("pixi lock"), "{said}");
    let s = deploy::load(&t.0.join("crom.system.yaml")).unwrap();
    assert_eq!(
        (s.name.as_str(), s.machines[0].ssh.as_str(), s.machines[0].platform.as_str()),
        ("custom_system", "ir@robot", "linux-64")
    );
    assert_eq!(s.machines[0].processes[0].name, "router");
    assert_eq!(s.ros, Ros::default(), "nothing said: read as before");
    let text = std::fs::read_to_string(t.0.join("crom.system.yaml")).unwrap();
    assert!(!text.contains('{'), "something left to fill:\n{text}");
    let manifest = std::fs::read_to_string(t.0.join("pixi.toml")).unwrap();
    for part in [
        "name = \"custom_system\"",
        "channels = [\"https://prefix.dev/robostack-rolling\", \"conda-forge\"]",
        "ros-rolling-ros-base",
        "ros-rolling-rmw-zenoh-cpp",
        "colcon-common-extensions",
        "robot = [\"build\"]",
    ] {
        assert!(manifest.contains(part), "no {part} in\n{manifest}");
    }
    // Nothing of a robot, a driver or an application in what the command carries.
    for word in ["easynav", "kobuki", "create", "turtlebot", "lidar"] {
        assert!(!text.to_lowercase().contains(word) && !manifest.to_lowercase().contains(word), "{word}");
    }
    // `custom` is its name; a description that is there is kept, unless told; a pixi.toml, always.
    let custom = Ask { robot: Some("custom".into()), ..ask(&t.0, None) };
    assert!(init::init_from(&custom, &settings, &[], &t.0).unwrap_err().contains("--force"));
    std::fs::write(t.0.join("pixi.toml"), "mine").unwrap();
    let again = Ask { force: true, name: Some("home_nav".into()), platform: Some("linux-aarch64".into()), ..custom };
    let said = init::init_from(&again, &settings, &[], &t.0).unwrap();
    assert!(said.contains("is there: its environment 'robot' needs"), "{said}");
    assert_eq!(std::fs::read_to_string(t.0.join("pixi.toml")).unwrap(), "mine");
    let s = deploy::load(&t.0.join("crom.system.yaml")).unwrap();
    assert_eq!((s.name.as_str(), s.machines[0].platform.as_str()), ("home_nav", "linux-aarch64"));
    // Any distribution: no list here. One that cannot be a name is refused.
    for distro in ["lyrical", "jazzy", "humble", "h2"] {
        let d = Dir::new();
        init::init_from(&Ask { distro: Some(distro.into()), ..ask(&d.0, None) }, &settings, &[], &d.0).unwrap();
        let manifest = std::fs::read_to_string(d.0.join("pixi.toml")).unwrap();
        assert!(
            manifest.contains(&format!("robostack-{distro}\"")) && manifest.contains(&format!("ros-{distro}-ros-base"))
        );
    }
    let bad = |a: Ask| init::init_from(&Ask { force: true, ..a }, &settings, &[], &t.0).unwrap_err();
    assert!(bad(Ask { distro: Some("Iron Irwini".into()), ..ask(&t.0, None) }).contains("--distro"));
    assert!(bad(Ask { ssh: "a b".into(), ..ask(&t.0, None) }).contains("would not be valid"));
    assert!(bad(Ask { name: Some("bad name".into()), ..ask(&t.0, None) }).contains("would not be valid"));
    assert!(bad(Ask { platform: Some("win-64".into()), ..ask(&t.0, None) }).contains("would not be valid"));
    assert!(bad(ask(&t.0, Some("nao"))).contains("no profile 'nao'"));
}

#[test]
fn the_settings_of_the_user_decide_a_new_environment_and_go_into_the_workspace() {
    let t = Dir::new();
    let settings = settings::parse(
        "ros:\n  distro: kilted\n  channels: [\"https://lab.example/{distro}\", \"https://prefix.dev/robostack-{distro}\", conda-forge]\n",
    )
    .unwrap();
    init::init_from(&ask(&t.0, None), &settings, &[], &t.0).unwrap();
    let manifest = std::fs::read_to_string(t.0.join("pixi.toml")).unwrap();
    assert!(
        manifest.contains(
            "channels = [\"https://lab.example/kilted\", \"https://prefix.dev/robostack-kilted\", \"conda-forge\"]"
        ) && manifest.contains("ros-kilted-ros-base"),
        "{manifest}"
    );
    // The channels, in their order, are written in the workspace: a deploy reads them there.
    let s = deploy::load(&t.0.join("crom.system.yaml")).unwrap();
    assert_eq!(s.ros.distro.as_deref(), Some("kilted"));
    assert_eq!(
        s.ros.channels,
        ["https://lab.example/{distro}", "https://prefix.dev/robostack-{distro}", "conda-forge"]
    );
    assert_eq!(
        s.ros.channels_for("kilted"),
        "\"https://lab.example/kilted\", \"https://prefix.dev/robostack-kilted\", \"conda-forge\""
    );
    // --distro over the settings.
    let d = Dir::new();
    init::init_from(&Ask { distro: Some("jazzy".into()), ..ask(&d.0, None) }, &settings, &[], &d.0).unwrap();
    assert_eq!(deploy::load(&d.0.join("crom.system.yaml")).unwrap().ros.distro.as_deref(), Some("jazzy"));
    assert!(std::fs::read_to_string(d.0.join("pixi.toml")).unwrap().contains("https://lab.example/jazzy"));
    // A distribution alone changes the new environment, and nothing in the description.
    let only = settings::parse("ros:\n  distro: jazzy\n").unwrap();
    let o = Dir::new();
    init::init_from(&ask(&o.0, None), &only, &[], &o.0).unwrap();
    assert_eq!(deploy::load(&o.0.join("crom.system.yaml")).unwrap().ros, Ros::default());
    assert!(std::fs::read_to_string(o.0.join("pixi.toml")).unwrap().contains("robostack-jazzy"));
}

#[test]
fn where_the_ros_packages_of_a_workspace_come_from() {
    let robostack = "channels = [\"https://prefix.dev/robostack-kilted\", \"conda-forge\"]";
    // Nothing said: the RoboStack channel of its pixi.toml, and the default channels.
    let none = Ros::default();
    assert_eq!(none.distro_in(robostack).unwrap(), "kilted");
    assert_eq!(none.channels_for("kilted"), "\"https://prefix.dev/robostack-kilted\", \"conda-forge\"");
    let e = none.distro_in("channels = [\"https://lab.example/ros\"]").unwrap_err();
    assert!(e.contains("ros: {distro: <name>}") && e.contains("robostack-<distro>"), "{e}");
    // What it says, over what its pixi.toml shows.
    let base = init::empty("s", "a@b", None, "rolling", &Settings::default());
    let with = |ros: &str| System::parse(&base.replace("environment: robot\n", &format!("environment: robot\n{ros}")));
    let said =
        with("ros:\n  distro: jazzy\n  channels: [\"https://lab.example/{distro}\", conda-forge]\n").unwrap().ros;
    assert_eq!(said.distro_in(robostack).unwrap(), "jazzy");
    assert_eq!(said.distro_in("channels = []").unwrap(), "jazzy");
    assert_eq!(said.channels_for("jazzy"), "\"https://lab.example/jazzy\", \"conda-forge\"");
    // One of the two.
    let only = with("ros:\n  channels: mine\n").unwrap().ros;
    assert_eq!((only.distro_in(robostack).unwrap().as_str(), only.channels_for("x").as_str()), ("kilted", "\"mine\""));
    assert_eq!(with("ros: {distro: lyrical}\n").unwrap().ros.channels_for("lyrical"), none.channels_for("lyrical"));
    // What does not read.
    for (ros, why) in [
        ("ros:\n  distro: Not A Name\n", "ros.distro: 'Not A Name' is not the name of a distribution"),
        ("ros:\n  channels: [\"a b\"]\n", "ros.channels: 'a b' is not a channel"),
        ("ros:\n  channel: x\n", "ros: unknown key 'channel'"),
        ("ros: kilted\n", "ros: expected names and values"),
    ] {
        let e = with(ros).unwrap_err().join("; ");
        assert!(e.contains(why), "{ros:?}: {e}");
    }
}

#[test]
fn init_starts_from_a_profile_and_sets_only_what_was_asked() {
    let t = Dir::new();
    let go2 = t.profile("robots/go2", "A quadruped with a lidar on its back.");
    std::fs::write(go2.join("pixi.toml"), "their manifest").unwrap();
    std::fs::write(go2.join("pixi.lock"), "their lock").unwrap();
    std::fs::write(go2.join("params.yaml"), "theirs").unwrap();
    let original = std::fs::read_to_string(go2.join("crom.system.yaml")).unwrap();
    let settings = Settings::default();
    let roots = [t.0.clone()];
    let out = t.make("mine");

    let said = init::init_from(&ask(&out, Some("go2")), &settings, &roots, &t.0).unwrap();
    assert!(
        said.contains(&format!("from {}", go2.display())) && said.contains("the environment of the profile"),
        "{said}"
    );
    assert!(said.contains("not copied") && said.contains("CHECK"), "{said}");
    let written = std::fs::read_to_string(out.join("crom.system.yaml")).unwrap();
    // Only the line of how it is reached changed: its comments and the rest are the profile's.
    assert_eq!(written.replace("ssh: ir@robot", "ssh: crom@there"), original);
    assert!(written.starts_with("# A quadruped with a lidar on its back.\n"));
    assert_eq!(std::fs::read_to_string(out.join("pixi.toml")).unwrap(), "their manifest");
    assert_eq!(std::fs::read_to_string(out.join("pixi.lock")).unwrap(), "their lock");
    assert!(!out.join("params.yaml").exists(), "the sources of its workspace are not copied");
    // Name and platform when asked; an environment that is there is kept, with its lock.
    std::fs::write(out.join("pixi.toml"), "mine").unwrap();
    std::fs::remove_file(out.join("pixi.lock")).unwrap();
    let more = Ask {
        name: Some("my_go2".into()),
        platform: Some("linux-aarch64".into()),
        force: true,
        ..ask(&out, Some("robots/go2"))
    };
    let said = init::init_from(&more, &settings, &roots, &t.0).unwrap();
    assert!(said.contains("is there: its environment 'robot'"), "{said}");
    let s = deploy::load(&out.join("crom.system.yaml")).unwrap();
    assert_eq!((s.name.as_str(), s.machines[0].platform.as_str()), ("my_go2", "linux-aarch64"));
    assert_eq!(std::fs::read_to_string(out.join("pixi.toml")).unwrap(), "mine");
    assert!(!out.join("pixi.lock").exists(), "a lock is of its manifest");
    // The profile is as it was.
    assert_eq!(std::fs::read_to_string(go2.join("crom.system.yaml")).unwrap(), original);
    // A profile without an environment gets the one of the empty form.
    t.profile("robots/bare", "no environment");
    let bare = t.make("bare_out");
    let said = init::init_from(&ask(&bare, Some("bare")), &settings, &roots, &t.0).unwrap();
    assert!(said.contains("ROS 2 rolling"), "{said}");
    assert!(std::fs::read_to_string(bare.join("pixi.toml")).unwrap().contains("name = \"its_system\""));
    // What was asked must leave a description that reads.
    let e = init::init_from(&Ask { ssh: "a b".into(), force: true, ..ask(&out, Some("go2")) }, &settings, &roots, &t.0);
    assert!(e.unwrap_err().contains("would not be valid"));
}

#[test]
fn a_profile_of_several_machines_needs_to_be_told_which() {
    let t = Dir::new();
    let fleet = t.profile("fleet", "Two machines.");
    let file = fleet.join("crom.system.yaml");
    let mut text = std::fs::read_to_string(&file).unwrap();
    text.push_str("  laptop:\n    ssh: me@laptop   # the operator's\n    platform: linux-64\n    clock: system\n    processes:\n      viewer:\n        run: rviz2\n        describe: no\n");
    std::fs::write(&file, &text).unwrap();
    assert_eq!(System::parse(&text).unwrap().machines.len(), 2, "the profile of this test reads");
    let (settings, roots, out) = (Settings::default(), [t.0.clone()], t.make("out"));
    let e = init::init_from(&ask(&out, Some("fleet")), &settings, &roots, &t.0).unwrap_err();
    assert!(e.contains("several machines (robot, laptop)") && e.contains("--target"), "{e}");
    let e = init::init_from(&Ask { target: Some("arm".into()), ..ask(&out, Some("fleet")) }, &settings, &roots, &t.0);
    assert!(e.unwrap_err().contains("no machine 'arm' in it (robot, laptop)"));
    assert!(!out.join("crom.system.yaml").exists(), "nothing written of what could not be");
    init::init_from(&Ask { target: Some("laptop".into()), ..ask(&out, Some("fleet")) }, &settings, &roots, &t.0)
        .unwrap();
    let s = deploy::load(&out.join("crom.system.yaml")).unwrap();
    assert_eq!((s.machines[0].ssh.as_str(), s.machines[1].ssh.as_str()), ("crom@there", "ir@robot"));
    assert!(std::fs::read_to_string(out.join("crom.system.yaml")).unwrap().contains("# the operator's"));
}

#[test]
fn what_is_asked_of_init_is_read_from_the_command_line() {
    assert_eq!(deploy::parse(&["init", "--list"]).unwrap(), Request::Profiles { from: None });
    assert_eq!(
        deploy::parse(&["init", "--list", "--from", "/robots"]).unwrap(),
        Request::Profiles { from: Some(PathBuf::from("/robots")) }
    );
    assert_eq!(
        deploy::parse(&["init", "--ssh", "ir@pi"]).unwrap(),
        Request::Init(Ask { ssh: "ir@pi".into(), ..ask(Path::new("."), None) })
    );
    assert_eq!(
        deploy::parse(&[
            "init",
            "--robot",
            "src/robots/go2",
            "--ssh",
            "ir@pi",
            "--distro",
            "lyrical",
            "--force",
            "--from",
            "/r",
            "--target",
            "robot",
            "--name",
            "n",
            "--platform",
            "linux-aarch64",
            "--dir",
            "d",
        ])
        .unwrap(),
        Request::Init(Ask {
            dir: PathBuf::from("d"),
            robot: Some("src/robots/go2".into()),
            ssh: "ir@pi".into(),
            name: Some("n".into()),
            platform: Some("linux-aarch64".into()),
            distro: Some("lyrical".into()),
            force: true,
            from: Some(PathBuf::from("/r")),
            target: Some("robot".into()),
        })
    );
    assert!(deploy::parse(&["init", "--robot", "go2"]).unwrap_err().contains("--ssh"));
    assert!(deploy::parse(&["init", "--ssh"]).is_err());
    assert!(deploy::parse(&["init", "--what"]).is_err());
}

#[test]
fn crom_config_says_what_is_in_force_and_where_it_comes_from() {
    let file = Path::new("/home/u/.config/crom/crom.yaml");
    let defaults = crom_cli::config::text(&Settings::default(), Some(file), false);
    assert_eq!(
        defaults,
        "settings: /home/u/.config/crom/crom.yaml (not there: the defaults; crom config --init writes it)\n  \
         ros.distro      rolling  (default)\n  \
         ros.channels    https://prefix.dev/robostack-{distro}, conda-forge  (default)\n  \
         profiles.dirs   (none)  (default)\n  \
         profiles.depth  4  (default)\n"
    );
    let some = settings::parse("ros:\n  channels: [mine, conda-forge]\nprofiles:\n  dirs: [~/robots]\n").unwrap();
    let said = crom_cli::config::text(&some, Some(file), true);
    assert!(said.starts_with("settings: /home/u/.config/crom/crom.yaml\n"), "{said}");
    assert!(said.contains("ros.distro      rolling  (default)\n"), "{said}");
    assert!(said.contains("ros.channels    mine, conda-forge  (the file)\n"), "{said}");
    assert!(said.contains("profiles.dirs   ~/robots  (the file)\n"), "{said}");
    assert!(crom_cli::config::text(&Settings::default(), None, false).contains("no HOME"));
    assert_eq!(crom_cli::parse(&["config".to_string()]).unwrap(), crom_cli::Command::Config { init: false });
    assert_eq!(
        crom_cli::parse(&["config".to_string(), "--init".to_string()]).unwrap(),
        crom_cli::Command::Config { init: true }
    );
}
