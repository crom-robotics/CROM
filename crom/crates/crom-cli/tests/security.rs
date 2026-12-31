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

//! `crom security`: what it writes, what it keeps, and that what it writes lets in the
//! members of the network and nobody else. Without openssl, the tests say so and pass.

use crom_zenoh::session::{Config, Session};
use std::net::TcpListener;
use std::os::unix::fs::PermissionsExt;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::mpsc::channel;
use std::time::Duration;

struct Dir(PathBuf);

impl Dir {
    fn new(what: &str) -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let base = std::env::var_os("CARGO_TARGET_TMPDIR").map_or_else(std::env::temp_dir, PathBuf::from);
        let dir = base.join(format!("sec-{what}-{}-{}", std::process::id(), N.fetch_add(1, Ordering::Relaxed)));
        let _ = std::fs::remove_dir_all(&dir);
        Dir(dir)
    }

    fn file(&self, name: &str) -> PathBuf {
        self.0.join(name)
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn have_openssl() -> bool {
    let ok = Command::new("openssl").arg("version").output().is_ok_and(|o| o.status.success());
    // With CROM_REQUIRE_OPENSSL set (the CI), a machine without it is a failure, not a skip.
    assert!(ok || std::env::var_os("CROM_REQUIRE_OPENSSL").is_none(), "CROM_REQUIRE_OPENSSL: no openssl here");
    if !ok {
        eprintln!("no openssl here: not tried");
    }
    ok
}

// `crom security ...` with its files in `dir`; `template` false hides rmw_zenoh's own.
fn crom(dir: &Path, args: &[&str], template: bool) -> Output {
    let mut c = Command::new(env!("CARGO_BIN_EXE_crom"));
    c.arg("security").args(args).env("CROM_SECURITY_DIR", dir).env_remove("ZENOH_SESSION_CONFIG_URI");
    // A domain nobody serves, so the status does not look at a real cromd.
    c.env("ROS_DOMAIN_ID", "201").env("CROM_SHM_DIR", dir.join("no-domain"));
    if !template {
        c.env("AMENT_PREFIX_PATH", "").env_remove("CONDA_PREFIX");
    }
    c.output().expect("crom runs")
}

fn text(o: &Output) -> String {
    format!("{}{}", String::from_utf8_lossy(&o.stdout), String::from_utf8_lossy(&o.stderr))
}

fn mode(p: &Path) -> u32 {
    std::fs::metadata(p).unwrap().permissions().mode() & 0o777
}

#[test]
fn enable_writes_private_keys_and_keeps_them_disable_keeps_them_too() {
    if !have_openssl() {
        return;
    }
    let d = Dir::new("files");
    let off = crom(&d.0, &[], false);
    assert!(off.status.success());
    assert!(text(&off).starts_with("security is off"), "{}", text(&off));

    let on = crom(&d.0, &["enable"], false);
    assert!(on.status.success(), "{}", text(&on));
    let said = text(&on);
    assert!(said.contains("a new authority and this machine's"), "{said}");
    assert!(said.contains("only the settings that matter"), "without rmw_zenoh's file, said: {said}");
    assert!(said.contains(&format!("ZENOH_ROUTER_CONFIG_URI={}", d.file("router.json5").display())));
    assert!(said.contains(&format!("export ZENOH_SESSION_CONFIG_URI={}", d.file("session.json5").display())));
    // How to hide the expected notice about TLS names, and only that one.
    assert!(said.contains("export RUST_LOG=warn,zenoh_link_tls::utils=error   (optional"), "{said}");
    assert!(said.contains("verification of TLS server\", expected: members are checked by certificate"), "{said}");
    assert_eq!(mode(&d.0), 0o700);
    assert_eq!(mode(&d.file("ca.key")), 0o600);
    assert_eq!(mode(&d.file("machine.key")), 0o600);
    for f in ["ca.pem", "machine.pem", "session.json5", "router.json5", "enabled"] {
        assert!(d.file(f).exists(), "{f}");
    }
    let leftovers: Vec<String> = std::fs::read_dir(&d.0)
        .unwrap()
        .filter_map(|e| e.ok()?.file_name().into_string().ok())
        .filter(|n| n.ends_with(".new") || n.ends_with(".csr") || n.ends_with(".srl"))
        .collect();
    assert!(leftovers.is_empty(), "{leftovers:?}");

    // Again: nothing new is made, the members keep working.
    let ca = std::fs::read(d.file("ca.pem")).unwrap();
    let machine = std::fs::read(d.file("machine.pem")).unwrap();
    let again = crom(&d.0, &["enable"], false);
    assert!(text(&again).contains("certificates in") && text(&again).contains(": kept"), "{}", text(&again));
    assert_eq!(std::fs::read(d.file("ca.pem")).unwrap(), ca);
    assert_eq!(std::fs::read(d.file("machine.pem")).unwrap(), machine);

    let status = text(&crom(&d.0, &[], false));
    assert!(status.starts_with("security is on"), "{status}");
    assert!(status.contains("authority valid until"), "{status}");
    let host = std::fs::read_to_string("/proc/sys/kernel/hostname").unwrap().trim().to_string();
    assert!(status.contains(&format!("this machine, known to the others as {host}, valid until")), "{status}");
    assert_eq!(crom_cli::security::common_name(&d.file("machine.pem")).as_deref(), Some(host.as_str()));
    assert!(status.contains("ZENOH_SESSION_CONFIG_URI is not set"), "{status}");
    assert!(status.contains("cromd: not running"), "{status}");

    let disabled = crom(&d.0, &["disable"], false);
    assert!(disabled.status.success());
    assert!(text(&disabled).contains("security is off (the certificates stay"), "{}", text(&disabled));
    assert!(!d.file("enabled").exists());
    assert!(d.file("ca.key").exists() && d.file("machine.pem").exists());
    assert!(text(&crom(&d.0, &["disable"], false)).contains("off already"));
    assert!(text(&crom(&d.0, &[], false)).starts_with("security is off"));

    // On again: the same certificates.
    assert!(crom(&d.0, &["enable"], false).status.success());
    assert_eq!(std::fs::read(d.file("machine.pem")).unwrap(), machine);
}

#[test]
fn a_new_authority_gets_a_new_member_certificate_and_half_an_authority_is_refused() {
    if !have_openssl() {
        return;
    }
    let d = Dir::new("renew");
    assert!(crom(&d.0, &["enable"], false).status.success());
    let machine = std::fs::read(d.file("machine.pem")).unwrap();
    // Without the key of the authority but with its own certificate: a member, as crom
    // deploy leaves a robot. It writes its configurations and makes nothing.
    let key = std::fs::read(d.file("ca.key")).unwrap();
    std::fs::remove_file(d.file("ca.key")).unwrap();
    let member = crom(&d.0, &["enable"], false);
    assert!(member.status.success(), "{}", text(&member));
    assert!(text(&member).contains("given by the authority"), "{}", text(&member));
    assert_eq!(std::fs::read(d.file("machine.pem")).unwrap(), machine);
    assert!(!d.file("ca.key").exists());

    // Without its own certificate either: it cannot make one.
    std::fs::rename(d.file("machine.pem"), d.file("machine.pem.kept")).unwrap();
    let lost = crom(&d.0, &["enable"], false);
    assert!(!lost.status.success());
    assert!(text(&lost).contains("the machine that has the key gives them"), "{}", text(&lost));
    std::fs::rename(d.file("machine.pem.kept"), d.file("machine.pem")).unwrap();

    // A key without its certificate is half an authority.
    std::fs::write(d.file("ca.key"), key).unwrap();
    std::fs::remove_file(d.file("ca.pem")).unwrap();
    let half = crom(&d.0, &["enable"], false);
    assert!(!half.status.success());
    assert!(text(&half).contains("half an authority"), "{}", text(&half));
    std::fs::remove_file(d.file("ca.key")).unwrap();

    // Without an authority at all, a new one; the old certificate is not signed by it.
    let renewed = crom(&d.0, &["enable"], false);
    assert!(text(&renewed).contains("a new authority"), "{}", text(&renewed));
    assert_ne!(std::fs::read(d.file("machine.pem")).unwrap(), machine);
    let verified = Command::new("openssl")
        .args(["verify", "-CAfile"])
        .arg(d.file("ca.pem"))
        .arg(d.file("machine.pem"))
        .output()
        .unwrap();
    assert!(verified.status.success(), "{}", text(&verified));
}

#[test]
fn without_openssl_it_says_what_to_install() {
    let d = Dir::new("no-openssl");
    let empty = Dir::new("empty-path");
    std::fs::create_dir_all(&empty.0).unwrap();
    let out = Command::new(env!("CARGO_BIN_EXE_crom"))
        .args(["security", "enable"])
        .env("CROM_SECURITY_DIR", &d.0)
        .env("PATH", &empty.0)
        .output()
        .unwrap();
    assert!(!out.status.success());
    assert!(text(&out).contains("cannot run openssl"), "{}", text(&out));
    assert!(!d.file("enabled").exists(), "not marked on when it could not be made");
}

#[test]
fn bad_arguments_are_refused() {
    let d = Dir::new("args");
    let out = crom(&d.0, &["on"], false);
    assert!(!out.status.success());
    assert!(text(&out).contains("security: expected enable, disable, status, not 'on'"), "{}", text(&out));
}

// A router from the router configuration on a free port, a member from the session one, and
// a stranger with the certificates of another authority: the member's data arrives, the
// stranger's does not.
fn members_get_in_strangers_do_not(template: bool) {
    if !have_openssl() {
        return;
    }
    let (ours, theirs) = (Dir::new("ours"), Dir::new("theirs"));
    assert!(crom(&ours.0, &["enable"], template).status.success());
    assert!(crom(&theirs.0, &["enable"], template).status.success());
    if template {
        let head = std::fs::read_to_string(ours.file("session.json5")).unwrap();
        if !head.starts_with("// Made by crom security from") {
            eprintln!("rmw_zenoh's configuration is not installed here: only the fallback was tried");
        }
    }
    let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
    let path = |d: &Dir, f: &str| d.file(f).to_string_lossy().into_owned();
    let router = Session::open(
        &Config::new()
            .with_file(&path(&ours, "router.json5"))
            .set("listen/endpoints", &format!("[\"tls/127.0.0.1:{port}\"]")),
    )
    .expect("the router of the secured configuration");
    let (tx, rx) = channel();
    let tx = std::sync::Mutex::new(tx);
    let _sub = router
        .declare_subscriber("secure/**", move |s| {
            let _ = tx.lock().unwrap().send(s.payload.to_vec());
        })
        .unwrap();
    let endpoint = format!("tls/127.0.0.1:{port}");

    let member = Session::open(&Config::new().with_file(&path(&ours, "session.json5")).connecting_to(&endpoint))
        .expect("a member");
    let publisher = member.declare_publisher("secure/data").unwrap();
    let got = (0..100).find_map(|_| {
        publisher.put(b"member", None).unwrap();
        rx.recv_timeout(Duration::from_millis(100)).ok()
    });
    assert_eq!(got.as_deref(), Some(&b"member"[..]), "a member reaches the router");
    assert!(member.routers() >= 1);

    while rx.try_recv().is_ok() {}
    if let Ok(stranger) =
        Session::open(&Config::new().with_file(&path(&theirs, "session.json5")).connecting_to(&endpoint))
    {
        let p = stranger.declare_publisher("secure/data").unwrap();
        for _ in 0..20 {
            p.put(b"stranger", None).unwrap();
            std::thread::sleep(Duration::from_millis(50));
        }
        assert_eq!(stranger.routers(), 0, "a stranger is not connected");
        assert!(rx.try_iter().all(|v| v != b"stranger"), "a stranger got through");
    }
    // Nor a plain session, without TLS.
    if let Ok(plain) = Session::open(&Config::ros_peer(&format!("tcp/127.0.0.1:{port}"))) {
        std::thread::sleep(Duration::from_millis(300));
        assert_eq!(plain.routers(), 0, "a plain session is not connected");
    }
}

#[test]
fn members_get_in_strangers_do_not_with_rmw_zenohs_configuration() {
    members_get_in_strangers_do_not(true);
}

#[test]
fn members_get_in_strangers_do_not_with_the_fallback_configuration() {
    members_get_in_strangers_do_not(false);
}

// The key of the data of a ROS 2 topic under rmw_zenoh, in domain 0.
fn ros_key(topic: &str) -> String {
    format!("0{topic}/example_interfaces::msg::dds_::String_/RIHS01_{}", "a".repeat(64))
}

// A session of member `member` (its files as `machines/<name>`), a router or a node: it
// listens on `listen` and connects to `connect`, with the rules `access` if any.
fn member_session(
    files: &crom_cli::security::Files,
    member: &str,
    router: bool,
    listen: &str,
    connect: Option<&str>,
    access: Option<&str>,
) -> Session {
    let (text, _) = crom_cli::security::configuration(router, files, &format!("machines/{member}"), None);
    let text = match access {
        Some(a) => crom_cli::access::inject(&text, a).unwrap(),
        None => text,
    };
    let path = files.dir.join(format!("{member}-{router}.json5"));
    std::fs::write(&path, text).unwrap();
    let mut config =
        Config::new().with_file(&path.to_string_lossy()).set("listen/endpoints", &format!("[\"{listen}\"]"));
    config = match connect {
        Some(c) => config.connecting_to(c),
        None => config.set("connect/endpoints", "[]"),
    };
    Session::open(&config).unwrap_or_else(|e| panic!("{member}: {e}"))
}

// Whether what `from` puts on `topic` reaches `to`, within a second or so.
fn flows(from: &Session, to: &Session, topic: &str) -> bool {
    let (tx, rx) = channel();
    let tx = std::sync::Mutex::new(tx);
    let _sub = to
        .declare_subscriber(&ros_key(topic), move |s| {
            let _ = tx.lock().unwrap().send(s.payload.to_vec());
        })
        .unwrap();
    let publisher = from.declare_publisher(&ros_key(topic)).unwrap();
    (0..30).any(|_| {
        publisher.put(b"x", None).unwrap();
        rx.recv_timeout(Duration::from_millis(50)).is_ok()
    })
}

// How long a rewiring that must pass may take to: the answer crosses three routers with
// TLS, and a busy machine propagates what was just declared slowly. It returns as soon as
// it passes.
const MAY_PASS: Duration = Duration::from_secs(20);
// How long one that must not pass is given, once that way was seen to work.
const MUST_NOT: Duration = Duration::from_secs(3);

// Whether `asker` gets an answer within `patience` from a daemon of `server` asked to
// rewire `node` (the keys of `cromd::rewire`).
fn rewired(asker: &Session, server: &Session, server_id: &str, node: &str, patience: Duration) -> bool {
    answered(asker, server, &format!("@crom_rewire/0/{server_id}{node}"), patience)
}

// Whether `asker` gets an answer within `patience` from `server` asked on `key`.
fn answered(asker: &Session, server: &Session, key: &str, patience: Duration) -> bool {
    let key = key.to_string();
    let reply_key = key.clone();
    let _queryable = server
        .declare_queryable(&key, move |q| {
            if let Some(p) = q.keep() {
                let _ = p.reply(&reply_key, b"ok", None);
            }
        })
        .unwrap();
    let deadline = std::time::Instant::now() + patience;
    while std::time::Instant::now() < deadline {
        let (tx, rx) = channel();
        let tx = std::sync::Mutex::new(tx);
        asker
            .get(&key, b"remap", None, Some(Duration::from_millis(300)), move |r| {
                let _ = tx.lock().unwrap().send(r.ok);
            })
            .unwrap();
        if rx.recv_timeout(Duration::from_millis(400)).unwrap_or(false) {
            return true;
        }
    }
    false
}

fn port() -> String {
    format!("tls/127.0.0.1:{}", TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port())
}

#[test]
fn a_restricted_machine_may_do_only_what_it_is_given_and_the_others_everything() {
    if !have_openssl() {
        return;
    }
    let d = Dir::new("access");
    std::fs::create_dir_all(&d.0).unwrap();
    let files = crom_cli::security::Files { dir: d.0.clone() };
    crom_cli::security::ensure_authority(&files).unwrap();
    for m in ["robot", "laptop", "lab"] {
        crom_cli::security::ensure_machine(&files, m).unwrap();
    }
    let mut access = crom_cli::access::Access::new();
    access.insert(
        "laptop".into(),
        crom_cli::access::Rights {
            publish: vec!["/goal_pose".into()],
            subscribe: vec!["/odom".into(), "/map*".into()],
            rewire: vec!["/nav/*".into()],
            modes: vec!["lab".into()],
            ..Default::default()
        },
    );
    let rules = crom_cli::access::control(&access, &["robot".into(), "lab".into()]);
    // A router per machine, as with rmw_zenoh on several machines; the robot's has the rules,
    // and so has its node. The others join the robot's router.
    let robot_router_at = port();
    let _robot_router = member_session(&files, "robot", true, &robot_router_at, None, Some(&rules));
    let robot = member_session(&files, "robot", false, &port(), Some(&robot_router_at), Some(&rules));
    let laptop_router_at = port();
    let _laptop_router = member_session(&files, "laptop", true, &laptop_router_at, Some(&robot_router_at), None);
    let laptop = member_session(&files, "laptop", false, &port(), Some(&laptop_router_at), None);
    let lab_router_at = port();
    let _lab_router = member_session(&files, "lab", true, &lab_router_at, Some(&robot_router_at), None);
    let lab = member_session(&files, "lab", false, &port(), Some(&lab_router_at), None);

    // The restricted machine: what it is given, and nothing else, either way.
    assert!(flows(&laptop, &robot, "/goal_pose"), "the laptop may publish /goal_pose");
    assert!(!flows(&laptop, &robot, "/cmd_vel"), "the laptop may not publish /cmd_vel");
    assert!(flows(&robot, &laptop, "/odom"), "the laptop may read /odom");
    assert!(flows(&robot, &laptop, "/map_updates"), "the laptop may read /map*");
    assert!(!flows(&robot, &laptop, "/odom/raw"), "/odom does not open /odom/raw");
    assert!(!flows(&robot, &laptop, "/secret"), "the laptop may not read /secret");
    // A member that is not named: everything, as without rules.
    assert!(flows(&lab, &robot, "/cmd_vel"), "the lab machine may publish anything");
    assert!(flows(&robot, &lab, "/secret"), "the lab machine may read anything");
    // Rewiring: the laptop only what it is given, the lab anything, and every daemon answers
    // for its own components.
    assert!(rewired(&laptop, &robot, "robotzid", "/nav/planner", MAY_PASS), "the laptop may rewire /nav/*");
    // That way works: a refusal on it is the rules, not the network.
    assert!(!rewired(&laptop, &robot, "robotzid", "/arm", MUST_NOT), "the laptop may not rewire /arm");
    assert!(rewired(&lab, &robot, "robotzid", "/arm", MAY_PASS), "the lab machine may rewire anything");
    assert!(rewired(&robot, &laptop, "laptopzid", "/viewer", MAY_PASS), "the laptop's daemon answers for its own");
    // Modes: everybody sees them; the laptop changes those of the lab only, the lab anyone's.
    let modes = |machine: &str, what: &str| format!("@crom_modes/0/{machine}zid/{machine}/{what}");
    assert!(answered(&laptop, &robot, &modes("robot", "look"), MAY_PASS), "the laptop sees the robot's modes");
    assert!(answered(&laptop, &lab, &modes("lab", "set"), MAY_PASS), "the laptop may change the lab's mode");
    assert!(!answered(&laptop, &robot, &modes("robot", "set"), MUST_NOT), "the laptop may not change the robot's");
    assert!(answered(&lab, &robot, &modes("robot", "set"), MAY_PASS), "the lab may change the robot's mode");
    assert!(answered(&robot, &laptop, &modes("laptop", "look"), MAY_PASS), "the laptop's daemon answers for its own");
    // What exists passes for everybody: the laptop's node is seen by the robot.
    let (tx, rx) = channel();
    let tx = std::sync::Mutex::new(tx);
    let _seen = robot
        .declare_liveliness_subscriber("@ros2_lv/**", true, move |s| {
            let _ = tx.lock().unwrap().send(s.key.to_string());
        })
        .unwrap();
    let _token = laptop.declare_token("@ros2_lv/0/laptopzid/0/0/NN/%/%/teleop").unwrap();
    let seen = (0..40).any(|_| rx.recv_timeout(Duration::from_millis(50)).is_ok_and(|k| k.ends_with("/teleop")));
    assert!(seen, "the robot sees the laptop's node");
}

// The key of the service `name` of rmw_zenoh, as `ros_key` for a topic.
fn service_key(name: &str) -> String {
    format!("0{name}/rcl_interfaces::srv::dds_::GetParameters_/RIHS01_{}", "b".repeat(64))
}

// Verifies SR-47.
#[test]
fn a_viewer_sees_everything_and_changes_nothing() {
    if !have_openssl() {
        return;
    }
    let d = Dir::new("viewer");
    std::fs::create_dir_all(&d.0).unwrap();
    let files = crom_cli::security::Files { dir: d.0.clone() };
    crom_cli::security::ensure_authority(&files).unwrap();
    for m in ["robot", "screen"] {
        crom_cli::security::ensure_machine(&files, m).unwrap();
    }
    // What `role: viewer` becomes when nothing else is listed (crom.system.yaml).
    let mut access = crom_cli::access::Access::new();
    access.insert(
        "screen".into(),
        crom_cli::access::Rights { subscribe: vec!["/*".into()], look: true, ..Default::default() },
    );
    let rules = crom_cli::access::control(&access, &["robot".into()]);
    let robot_router_at = port();
    let _robot_router = member_session(&files, "robot", true, &robot_router_at, None, Some(&rules));
    let robot = member_session(&files, "robot", false, &port(), Some(&robot_router_at), Some(&rules));
    let screen_router_at = port();
    let _screen_router = member_session(&files, "screen", true, &screen_router_at, Some(&robot_router_at), None);
    let screen = member_session(&files, "screen", false, &port(), Some(&screen_router_at), None);
    // It reads every topic, at any depth; it writes none.
    assert!(flows(&robot, &screen, "/odom"), "a viewer reads /odom");
    assert!(flows(&robot, &screen, "/robot/arm/joint_states"), "a viewer reads at any depth");
    assert!(!flows(&screen, &robot, "/cmd_vel"), "a viewer may not publish");
    // It asks what only looks, of any node; nothing that changes.
    assert!(answered(&screen, &robot, &service_key("/nav/planner/get_parameters"), MAY_PASS), "get_parameters");
    assert!(answered(&screen, &robot, &service_key("/heater/get_state"), MAY_PASS), "get_state");
    assert!(!answered(&screen, &robot, &service_key("/nav/planner/set_parameters"), MUST_NOT), "set_parameters");
    assert!(!answered(&screen, &robot, &service_key("/heater/change_state"), MUST_NOT), "change_state");
    // No rewiring, no modes to change; seeing the modes, yes.
    assert!(!rewired(&screen, &robot, "robotzid", "/nav/planner", MUST_NOT), "a viewer may not rewire");
    let modes = |what: &str| format!("@crom_modes/0/robotzid/robot/{what}");
    assert!(answered(&screen, &robot, &modes("look"), MAY_PASS), "a viewer sees the modes");
    assert!(!answered(&screen, &robot, &modes("set"), MUST_NOT), "a viewer may not change them");
}

fn ros_program(package: &str, name: &str) -> Option<PathBuf> {
    let mut prefixes = Vec::new();
    for var in ["AMENT_PREFIX_PATH", "CONDA_PREFIX"] {
        if let Some(v) = std::env::var_os(var) {
            prefixes.extend(std::env::split_paths(&v));
        }
    }
    prefixes.into_iter().map(|p| p.join("lib").join(package).join(name)).find(|p| p.is_file())
}

struct Kill(std::process::Child);

impl Drop for Kill {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

#[test]
#[ignore = "needs a ROS 2 environment with rmw_zenoh_cpp and demo_nodes_cpp"]
fn with_ros_2_a_restricted_laptop_publishes_and_reads_only_what_it_is_given() {
    if !have_openssl() {
        return;
    }
    let (zenohd, talker, listener) = (
        ros_program("rmw_zenoh_cpp", "rmw_zenohd").expect("rmw_zenohd"),
        ros_program("demo_nodes_cpp", "talker").expect("talker"),
        ros_program("demo_nodes_cpp", "listener").expect("listener"),
    );
    // The authority, and the robot and the laptop as deploy leaves them: members.
    let d = Dir::new("access-ros");
    let auth = crom_cli::security::Files { dir: d.0.join("authority") };
    std::fs::create_dir_all(&auth.dir).unwrap();
    crom_cli::security::ensure_authority(&auth).unwrap();
    let mut access = crom_cli::access::Access::new();
    access.insert(
        "laptop".into(),
        crom_cli::access::Rights {
            publish: vec!["/goal_pose".into()],
            subscribe: vec!["/odom".into()],
            ..Default::default()
        },
    );
    for m in ["robot", "laptop"] {
        crom_cli::security::ensure_machine(&auth, m).unwrap();
        let dir = d.0.join(m);
        std::fs::create_dir_all(&dir).unwrap();
        let (cert, key) = crom_cli::security::machine_files(&auth, m);
        std::fs::copy(auth.authority(), dir.join("ca.pem")).unwrap();
        std::fs::copy(cert, dir.join("machine.pem")).unwrap();
        std::fs::copy(key, dir.join("machine.key")).unwrap();
        if m == "robot" {
            std::fs::write(dir.join("access.json5"), crom_cli::access::control(&access, &["robot".into()])).unwrap();
        }
        let out = crom(&dir, &["enable"], true);
        assert!(text(&out).contains("given by the authority"), "{}", text(&out));
    }
    let port = |_| TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
    let (rp, lp) = (port(0), port(1));
    let ros = |program: &PathBuf, side: &str, args: &[&str], connect: Option<u16>, log: &str| {
        let mut c = Command::new(program);
        c.args(args)
            .env("ROS_DOMAIN_ID", "64")
            .env("RMW_IMPLEMENTATION", "rmw_zenoh_cpp")
            .env("ROS_LOG_DIR", d.0.join("log"))
            .env("ZENOH_SESSION_CONFIG_URI", d.0.join(side).join("session.json5"))
            .env("ZENOH_ROUTER_CONFIG_URI", d.0.join(side).join("router.json5"))
            .stdin(std::process::Stdio::null())
            // ROS 2 logs on stderr.
            .stdout(std::process::Stdio::null())
            .stderr(std::fs::File::create(d.0.join(log)).unwrap());
        if let Some(p) = connect {
            c.env("ZENOH_CONFIG_OVERRIDE", format!("connect/endpoints=[\"tls/127.0.0.1:{p}\"]"));
        }
        Kill(c.spawn().unwrap())
    };
    let mut keep = Vec::new();
    let router = |side: &str, listen: u16, connect: Option<u16>| {
        let mut c = Command::new(&zenohd);
        let over = match connect {
            Some(p) => {
                format!("listen/endpoints=[\"tls/127.0.0.1:{listen}\"];connect/endpoints=[\"tls/127.0.0.1:{p}\"]")
            }
            None => format!("listen/endpoints=[\"tls/127.0.0.1:{listen}\"]"),
        };
        c.env("ZENOH_ROUTER_CONFIG_URI", d.0.join(side).join("router.json5"))
            .env("ZENOH_CONFIG_OVERRIDE", over)
            .env("ROS_LOG_DIR", d.0.join("log"))
            .stdout(std::process::Stdio::null())
            .stderr(std::process::Stdio::null());
        Kill(c.spawn().unwrap())
    };
    keep.push(router("robot", rp, None));
    std::thread::sleep(Duration::from_secs(1));
    keep.push(router("laptop", lp, Some(rp)));
    std::thread::sleep(Duration::from_secs(1));
    let remap = |t: &str| ["--ros-args".to_string(), "-r".into(), format!("chatter:={t}")];
    let args = |t: &str| remap(t);
    let mut run = |program: &PathBuf, side: &str, topic: &str, p: u16, log: &str| {
        let a = args(topic);
        let a: Vec<&str> = a.iter().map(String::as_str).collect();
        keep.push(ros(program, side, &a, Some(p), log));
    };
    run(&talker, "laptop", "goal_pose", lp, "t1.log");
    run(&talker, "laptop", "cmd_vel", lp, "t2.log");
    run(&talker, "robot", "odom", rp, "t3.log");
    run(&talker, "robot", "secret", rp, "t4.log");
    run(&listener, "robot", "goal_pose", rp, "goal_pose.log");
    run(&listener, "robot", "cmd_vel", rp, "cmd_vel.log");
    run(&listener, "laptop", "odom", lp, "odom.log");
    run(&listener, "laptop", "secret", lp, "secret.log");
    let heard = |log: &str| std::fs::read_to_string(d.0.join(log)).unwrap_or_default().matches("I heard").count();
    let deadline = std::time::Instant::now() + Duration::from_secs(30);
    while (heard("goal_pose.log") < 3 || heard("odom.log") < 3) && std::time::Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(200));
    }
    assert!(heard("goal_pose.log") >= 3, "the laptop may publish /goal_pose");
    assert!(heard("odom.log") >= 3, "the laptop may read /odom");
    std::thread::sleep(Duration::from_secs(2));
    assert_eq!(heard("cmd_vel.log"), 0, "the laptop may not publish /cmd_vel");
    assert_eq!(heard("secret.log"), 0, "the laptop may not read /secret");
    drop(keep);
}

#[test]
fn the_log_filter_told_to_ros_2_nodes_is_the_one_cromd_uses() {
    assert_eq!(crom_core::security::LOG_FILTER, crom_zenoh::session::LOG_FILTER);
}

// What openssl says of a certificate: `-startdate`, `-pubkey`...
fn x509(cert: &Path, what: &str) -> String {
    let o = Command::new("openssl").args(["x509", "-noout", what, "-in"]).arg(cert).output().unwrap();
    String::from_utf8_lossy(&o.stdout).trim().to_string()
}

// Whether `cert` is taken by a machine whose clock says `at` (seconds since 1970).
fn verifies_at(ca: &Path, cert: &Path, at: i64) -> bool {
    let at = at.to_string();
    let mut c = Command::new("openssl");
    c.args(["verify", "-attime", &at, "-CAfile"]).arg(ca).arg(cert);
    c.output().unwrap().status.success()
}

#[test]
fn a_machine_whose_clock_says_1970_takes_the_certificates() {
    if !have_openssl() {
        return;
    }
    // An authority and a member made before D-197: valid from the day they were made
    let d = Dir::new("from1970");
    std::fs::create_dir_all(&d.0).unwrap();
    let ossl = |args: &[&str]| {
        let o = Command::new("openssl").current_dir(&d.0).args(args).output().unwrap();
        assert!(o.status.success(), "{}", text(&o));
    };
    ossl(&[
        "req",
        "-x509",
        "-newkey",
        "ec",
        "-pkeyopt",
        "ec_paramgen_curve:P-256",
        "-nodes",
        "-keyout",
        "ca.key",
        "-out",
        "ca.pem",
        "-days",
        "3650",
        "-subj",
        "/CN=CROM authority of before",
    ]);
    let host = std::fs::read_to_string("/proc/sys/kernel/hostname").unwrap().trim().to_string();
    ossl(&[
        "req",
        "-newkey",
        "ec",
        "-pkeyopt",
        "ec_paramgen_curve:P-256",
        "-nodes",
        "-keyout",
        "old.key",
        "-out",
        "old.csr",
        "-subj",
        &format!("/CN={host}"),
    ]);
    ossl(&[
        "x509",
        "-req",
        "-in",
        "old.csr",
        "-CA",
        "ca.pem",
        "-CAkey",
        "ca.key",
        "-set_serial",
        "7",
        "-out",
        "old.pem",
        "-days",
        "3650",
    ]);
    let (ca, old) = (d.file("ca.pem"), d.file("old.pem"));
    let key_before = x509(&ca, "-pubkey");
    let day_one = 86_400;
    assert!(!verifies_at(&ca, &old, day_one), "before D-197 a machine in 1970 refused them");

    let on = crom(&d.0, &["enable"], false);
    assert!(on.status.success(), "{}", text(&on));
    // The authority, signed again: from 1970, with the same key and name
    assert!(x509(&ca, "-startdate").ends_with("1970 GMT"), "{}", x509(&ca, "-startdate"));
    assert_eq!(x509(&ca, "-pubkey"), key_before);
    assert!(x509(&ca, "-subject").contains("CROM authority of before"));
    // What it signed before is still good today
    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_secs() as i64;
    assert!(verifies_at(&ca, &old, now));
    // This machine's own certificate: from 1970, taken by a machine whose clock says so
    let mine = d.file("machine.pem");
    assert!(x509(&mine, "-startdate").ends_with("1970 GMT"));
    assert!(verifies_at(&ca, &mine, day_one));
    assert!(verifies_at(&ca, &mine, now));

    // Enabled again: nothing is made again
    let (ca_bytes, mine_bytes) = (std::fs::read(&ca).unwrap(), std::fs::read(&mine).unwrap());
    assert!(crom(&d.0, &["enable"], false).status.success());
    assert_eq!(std::fs::read(&ca).unwrap(), ca_bytes);
    assert_eq!(std::fs::read(&mine).unwrap(), mine_bytes);
}
