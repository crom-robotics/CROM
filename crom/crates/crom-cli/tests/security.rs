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
    assert!(text(&out).contains("expected enable, disable or status"), "{}", text(&out));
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
