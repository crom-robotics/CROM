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

//! `crom tf` (D-90): the frames drawn, listed and echoed, and a static transform told,
//! as text and as JSON, against transforms told by components of the test.

use crom::{Component, Domain, FrameInfo, StampedTransform, Time, Transform};
use crom_cli::tf::{echo_json, echo_text, frames_json, list_text, tree_text};
use std::path::PathBuf;
use std::process::{Command, Output, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

fn frame(name: &str, parent: Option<&str>, fixed: bool, hz: Option<f64>, newest: Option<i64>) -> FrameInfo {
    FrameInfo {
        name: name.into(),
        parent: parent.map(str::to_string),
        fixed,
        hz,
        newest: newest.map(Time::from_nanoseconds),
    }
}

// Two trees: a robot with branches and a frame of its own.
fn forest() -> Vec<FrameInfo> {
    vec![
        frame("base_link", Some("odom"), false, Some(20.0), Some(9_990_000_000)),
        frame("camera", Some("base_link"), true, None, None),
        frame("gps", None, false, None, None),
        frame("gps_antenna", Some("gps"), false, None, Some(8_000_000_000)),
        frame("laser", Some("base_link"), true, None, None),
        frame("map", None, false, None, None),
        frame("odom", Some("map"), true, None, None),
        frame("wheel", Some("base_link"), false, Some(50.0), Some(9_999_000_000)),
    ]
}

const NOW: i64 = 10_000_000_000;

#[test]
fn the_frames_are_drawn_down_and_across_from_every_root_or_from_one() {
    let now = Time::from_nanoseconds(NOW);
    let down = tree_text(&forest(), None, false, now).unwrap();
    assert_eq!(
        down,
        "gps\n└── gps_antenna  told once, 2.0 s old\n\n\
         map\n└── odom  static\n    └── base_link  20.0 Hz, 10 ms old\n        ├── camera  static\n        \
         ├── laser  static\n        └── wheel  50.0 Hz, 1 ms old\n\n\
         2 trees that are not joined: gps, map\n"
    );
    let across = tree_text(&forest(), None, true, now).unwrap();
    assert_eq!(
        across,
        "gps ── gps_antenna\n\n\
         map ── odom ── base_link ─┬─ camera\n                          ├─ laser\n                          └─ wheel\n\n\
         2 trees that are not joined: gps, map\n"
    );
    // From one frame, with or without its slash: only its tree, and nothing about the others.
    for root in ["base_link", "/base_link"] {
        assert_eq!(
            tree_text(&forest(), Some(root), false, now).unwrap(),
            "base_link\n├── camera  static\n├── laser  static\n└── wheel  50.0 Hz, 1 ms old\n"
        );
    }
    assert_eq!(tree_text(&forest(), Some("camera"), true, now).unwrap(), "camera\n");
    let e = tree_text(&forest(), Some("nowhere"), false, now).unwrap_err();
    assert!(e.starts_with("no frame 'nowhere': there are base_link, camera, gps"), "{e}");
    assert_eq!(tree_text(&[], None, false, now).unwrap_err(), "no transforms were told on /tf or /tf_static");
}

#[test]
fn a_branch_with_branches_keeps_its_lines_across() {
    // A child that has several children, under a parent with several children.
    let frames = vec![
        frame("a", Some("root"), false, None, None),
        frame("a1", Some("a"), false, None, None),
        frame("a2", Some("a"), false, None, None),
        frame("b", Some("root"), false, None, None),
        frame("root", None, false, None, None),
    ];
    let text = tree_text(&frames, None, true, Time::from_nanoseconds(0)).unwrap();
    assert_eq!(text, "root ─┬─ a ─┬─ a1\n      │     └─ a2\n      └─ b\n");
    let text = tree_text(&frames, None, false, Time::from_nanoseconds(0)).unwrap();
    assert_eq!(text, "root\n├── a\n│   ├── a1\n│   └── a2\n└── b\n");
}

#[test]
fn the_list_has_a_line_per_frame_and_json_says_the_same() {
    let now = Time::from_nanoseconds(NOW);
    let text = list_text(&forest(), now).unwrap();
    let lines: Vec<&str> = text.lines().collect();
    assert_eq!(lines[0], "frame        parent     told");
    assert_eq!(lines[1], "base_link    odom       20.0 Hz, 10 ms old");
    assert_eq!(lines[3], "gps          -          root");
    assert_eq!(lines.len(), 9);
    assert!(list_text(&[], now).is_err());
    let json = crom_cli::json::parse(&frames_json(&forest(), now)).unwrap();
    assert_eq!(json.get("version").unwrap().as_f64(), Some(1.0));
    let frames = json.get("frames").unwrap().as_list().unwrap();
    assert_eq!(frames.len(), 8);
    let base = &frames[0];
    assert_eq!(base.get("frame").unwrap().as_str(), Some("base_link"));
    assert_eq!(base.get("parent").unwrap().as_str(), Some("odom"));
    assert_eq!(base.get("hz").unwrap().as_f64(), Some(20.0));
    assert!((base.get("age_s").unwrap().as_f64().unwrap() - 0.01).abs() < 1e-9);
    let map = &frames[5];
    assert_eq!(map.get("parent"), Some(&crom_cli::json::Value::Null));
}

#[test]
fn echo_says_where_the_target_is_in_the_source_with_its_age() {
    let moving = StampedTransform {
        transform: Transform::from_xyz_rpy([1.0, -2.0, 0.5], 0.0, 0.0, std::f64::consts::FRAC_PI_2),
        stamp: Time::from_nanoseconds(9_750_000_000),
        extrapolated: false,
    };
    let text = echo_text("map", "base_link", &moving, Time::from_nanoseconds(NOW));
    assert_eq!(
        text,
        "At 9.750 s (250 ms old), base_link in map:\n\
         - Translation: [1.000, -2.000, 0.500]\n\
         - Rotation: in Quaternion [0.000, 0.000, 0.707, 0.707]\n\
         \x20           in RPY (radian) [0.000, 0.000, 1.571]\n\
         \x20           in RPY (degree) [0.000, 0.000, 90.000]\n"
    );
    let guessed = StampedTransform { extrapolated: true, ..moving };
    assert!(echo_text("map", "base_link", &guessed, Time::from_nanoseconds(NOW))
        .starts_with("At 9.750 s (250 ms old), extrapolated,"));
    let fixed = StampedTransform { stamp: Time::from_nanoseconds(0), ..moving };
    assert!(echo_text("base_link", "laser", &fixed, Time::from_nanoseconds(NOW))
        .starts_with("Static, laser in base_link:\n"));
    let json = crom_cli::json::parse(&echo_json("map", "base_link", &moving, Time::from_nanoseconds(NOW))).unwrap();
    assert_eq!(json.get("static"), Some(&crom_cli::json::Value::Bool(false)));
    assert_eq!(json.get("stamp_s").unwrap().as_f64(), Some(9.75));
    assert!((json.get("age_s").unwrap().as_f64().unwrap() - 0.25).abs() < 1e-9);
    let rpy = json.get("rpy").unwrap().as_list().unwrap();
    assert!((rpy[2].as_f64().unwrap() - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
    let json = crom_cli::json::parse(&echo_json("base_link", "laser", &fixed, Time::from_nanoseconds(NOW))).unwrap();
    assert_eq!(json.get("stamp_s"), Some(&crom_cli::json::Value::Null));
    assert_eq!(json.get("age_s"), Some(&crom_cli::json::Value::Null));
}

// A domain of its own for each test that runs `crom`.
struct World {
    dir: PathBuf,
    id: u32,
}

impl World {
    fn new(id: u32) -> Self {
        let dir = PathBuf::from(format!("/dev/shm/crom-tf-cli-{}-{id}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        World { dir, id }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(self.id, self.dir.clone()).unwrap()
    }

    fn command(&self, words: &str) -> Command {
        let mut c = Command::new(env!("CARGO_BIN_EXE_crom"));
        c.args(words.split_whitespace())
            .env("ROS_DOMAIN_ID", self.id.to_string())
            .env("CROM_SHM_DIR", &self.dir)
            .env("CROM_AUTOSTART", "0")
            .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
            .env("CROM_SECURITY_DIR", self.dir.join("no-security"))
            .env("XDG_STATE_HOME", self.dir.join("state"))
            .env_remove("ZENOH_SESSION_CONFIG_URI");
        c
    }

    fn crom(&self, words: &str) -> (bool, String, String) {
        let out: Output = self.command(words).output().unwrap();
        let (o, e) =
            (String::from_utf8_lossy(&out.stdout).into_owned(), String::from_utf8_lossy(&out.stderr).into_owned());
        eprintln!("=== crom {words} ({}):\n{o}--- err:\n{e}", out.status);
        (out.status.success(), o, e)
    }
}

impl Drop for World {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

// Tells map → odom → base_link (static) and base_link → wheel at 50 Hz until `stop`.
fn robot(world: &World, stop: Arc<AtomicBool>) -> std::thread::JoinHandle<()> {
    let mut c = Component::builder("robot").domain(world.domain()).autostart(false).build().unwrap();
    let mut tell = c.tf_broadcaster().unwrap();
    tell.send_static("map", "odom", Transform::from_translation(1.0, 2.0, 0.0)).unwrap();
    tell.send_static(
        "odom",
        "base_link",
        Transform::from_xyz_rpy([0.0, 0.0, 0.1], 0.0, 0.0, std::f64::consts::FRAC_PI_2),
    )
    .unwrap();
    std::thread::spawn(move || {
        let _c = c;
        while !stop.load(Ordering::Relaxed) {
            tell.send("base_link", "wheel", _c.now(), Transform::from_translation(0.2, 0.0, 0.0)).unwrap();
            std::thread::sleep(Duration::from_millis(20));
        }
    })
}

#[test]
fn crom_tf_shows_what_components_tell_as_text_and_json() {
    let world = World::new(201);
    let stop = Arc::new(AtomicBool::new(false));
    let teller = robot(&world, stop.clone());
    let (ok, tree, _) = world.crom("tf tree --wait 500ms");
    assert!(ok);
    let lines: Vec<&str> = tree.lines().collect();
    assert_eq!(&lines[..3], ["map", "└── odom  static", "    └── base_link  static"]);
    assert!(lines[3].starts_with("        └── wheel  ") && lines[3].contains(" Hz, "), "{tree}");
    let (ok, across, _) = world.crom("tf tree --horizontal --root odom --wait 300ms");
    assert!(ok);
    assert_eq!(across, "odom ── base_link ── wheel\n");
    let (ok, list, _) = world.crom("tf list --wait 300ms --json");
    assert!(ok);
    let json = crom_cli::json::parse(&list).unwrap();
    let frames = json.get("frames").unwrap().as_list().unwrap();
    let wheel = frames.iter().find(|f| f.get("frame").unwrap().as_str() == Some("wheel")).unwrap();
    let hz = wheel.get("hz").unwrap().as_f64().unwrap();
    assert!((20.0..=60.0).contains(&hz), "{hz} Hz");
    // As tf2_echo: where the target is in the source.
    let (ok, echo, _) = world.crom("tf echo map wheel --count 2 --rate 10");
    assert!(ok);
    assert_eq!(echo.matches(", wheel in map:").count(), 2, "{echo}");
    assert!(echo.contains("- Translation: [1.000, 2.200, 0.100]"), "{echo}");
    assert!(echo.contains("in RPY (degree) [0.000, 0.000, 90.000]"), "{echo}");
    let (ok, echo, _) = world.crom("tf echo map base_link --count 1 --json");
    assert!(ok);
    let json = crom_cli::json::parse(&echo).unwrap();
    assert_eq!(json.get("static"), Some(&crom_cli::json::Value::Bool(true)));
    stop.store(true, Ordering::Relaxed);
    teller.join().unwrap();
}

#[test]
fn echo_says_why_it_waits_once_and_fails_if_nothing_comes() {
    let world = World::new(202);
    let started = Instant::now();
    let (ok, out, err) = world.crom("tf echo map base_link --timeout 1");
    assert!(!ok);
    assert_eq!(out, "");
    assert_eq!(err.matches("waiting for base_link in map").count(), 1, "{err}");
    assert!(err.contains("no transform from map to base_link"), "{err}");
    assert!(started.elapsed() < Duration::from_secs(8));
    let (ok, _, err) = world.crom("tf tree --wait 200ms");
    assert!(!ok && err.contains("no transforms were told on /tf or /tf_static"), "{err}");
    for bad in
        ["tf echo map", "tf echo a b --rate 0", "tf tree --wait 0", "tf static set a", "tf static set a b --x one"]
    {
        let (ok, _, err) = world.crom(bad);
        assert!(!ok && !err.is_empty(), "{bad}");
    }
}

#[test]
fn a_static_transform_is_told_until_ctrl_c_and_seen_by_components() {
    let world = World::new(203);
    let mut child = world
        .command("tf static set base_link laser --x 0.2 --z 0.3 --yaw 0.5")
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let mut c = Component::builder("viewer").domain(world.domain()).autostart(false).build().unwrap();
    let mut tf = c.tf().unwrap();
    let deadline = Instant::now() + Duration::from_secs(10);
    let seen = loop {
        let _ = tf.update();
        if let Ok(s) = tf.latest("base_link", "laser") {
            break s;
        }
        assert!(Instant::now() < deadline, "the static transform never came");
        std::thread::sleep(Duration::from_millis(20));
    };
    assert_eq!(seen.stamp, Time::from_nanoseconds(0));
    let t = seen.transform;
    assert!((t.translation[0] - 0.2).abs() < 1e-12 && (t.translation[2] - 0.3).abs() < 1e-12);
    assert!((t.rpy()[2] - 0.5).abs() < 1e-12);
    // Ctrl-C: it ends at once, in order.
    std::thread::sleep(Duration::from_millis(200));
    let asked = Instant::now();
    Command::new("kill").args(["-INT", &child.id().to_string()]).status().unwrap();
    let status = child.wait().unwrap();
    assert!(status.success(), "{status}");
    assert!(asked.elapsed() < Duration::from_secs(2));
    let mut out = String::new();
    std::io::Read::read_to_string(child.stdout.as_mut().unwrap(), &mut out).unwrap();
    assert_eq!(out, "telling laser in base_link, for good; Ctrl-C to stop\n");
    // With a timeout it ends by itself.
    let started = Instant::now();
    let (ok, _, _) = world.crom("tf static set map odom --timeout 300ms");
    assert!(ok);
    assert!(started.elapsed() < Duration::from_secs(5));
}
