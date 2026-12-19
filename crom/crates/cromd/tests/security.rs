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

//! `cromd` with security: which configuration it takes, whether it reaches a secured router,
//! and what it says when security changes under it. Certificates are made with openssl;
//! without it, the tests say so and pass.

use crom_zenoh::session::{Config, Session};
use std::io::Read;
use std::net::TcpListener;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const CROMD: &str = env!("CARGO_BIN_EXE_cromd");
const TIMEOUT: Duration = Duration::from_secs(20);

struct Proc(Child);

impl Proc {
    // Whether it still runs, or how it ended: for what a failed test says.
    fn state(&self) -> String {
        let pid = self.0.id();
        match std::fs::read_to_string(format!("/proc/{pid}/stat")) {
            Ok(stat) => format!("cromd {pid} runs ({})", stat.split(' ').nth(2).unwrap_or("?")),
            Err(_) => format!("cromd {pid} is gone"),
        }
    }
}

impl Drop for Proc {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

struct Dir(PathBuf);

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn unique(what: &str) -> String {
    static N: AtomicU32 = AtomicU32::new(0);
    format!("cromd-sec-{what}-{}-{}", std::process::id(), N.fetch_add(1, Ordering::Relaxed))
}

fn openssl(dir: &Path, args: &[&str]) -> bool {
    Command::new("openssl").current_dir(dir).args(args).output().is_ok_and(|o| o.status.success())
}

// An authority and a member certificate, as `crom security enable` makes them.
fn certificates(dir: &Path) -> bool {
    let ec = ["-newkey", "ec", "-pkeyopt", "ec_paramgen_curve:P-256", "-nodes"];
    let ca = [&["req", "-x509"][..], &ec, &["-keyout", "ca.key", "-out", "ca.pem", "-days", "2", "-subj", "/CN=ca"]];
    std::fs::write(dir.join("ext.cnf"), "subjectAltName=DNS:localhost,IP:127.0.0.1\n").unwrap();
    openssl(dir, &ca.concat())
        && openssl(dir, &[&["req"][..], &ec, &["-keyout", "machine.key", "-out", "m.csr", "-subj", "/CN=m"]].concat())
        && openssl(
            dir,
            &[
                "x509",
                "-req",
                "-in",
                "m.csr",
                "-CA",
                "ca.pem",
                "-CAkey",
                "ca.key",
                "-set_serial",
                "7",
                "-out",
                "machine.pem",
                "-days",
                "2",
                "-extfile",
                "ext.cnf",
            ],
        )
}

fn tls(dir: &Path) -> String {
    let d = dir.display();
    format!(
        "transport: {{ link: {{ tls: {{ root_ca_certificate: \"{d}/ca.pem\", enable_mtls: true, \
         verify_name_on_connect: false, listen_private_key: \"{d}/machine.key\", listen_certificate: \
         \"{d}/machine.pem\", connect_private_key: \"{d}/machine.key\", connect_certificate: \"{d}/machine.pem\" }} }} }}"
    )
}

// A secured network: certificates, the session configuration, and a router listening with TLS.
struct Network {
    dir: Dir,
    endpoint: String,
    _router: Session,
}

impl Network {
    fn start() -> Option<Self> {
        let dir = Dir(std::env::temp_dir().join(unique("certs")));
        std::fs::create_dir_all(&dir.0).unwrap();
        if !certificates(&dir.0) {
            // With CROM_REQUIRE_OPENSSL set (the CI), a failure, not a skip.
            assert!(
                std::env::var_os("CROM_REQUIRE_OPENSSL").is_none(),
                "CROM_REQUIRE_OPENSSL: no openssl here, or it cannot make certificates"
            );
            eprintln!("no openssl here, or it cannot make certificates: not tried");
            return None;
        }
        let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
        let endpoint = format!("tls/127.0.0.1:{port}");
        let router_file = dir.0.join("router.json5");
        let listen = format!("listen: {{ endpoints: [\"{endpoint}\"] }}");
        std::fs::write(
            &router_file,
            format!(
                "{{ mode: \"router\", {listen}, scouting: {{ multicast: {{ enabled: false }} }}, {} }}",
                tls(&dir.0)
            ),
        )
        .unwrap();
        let session = format!(
            "{{ mode: \"peer\", connect: {{ endpoints: [\"{endpoint}\"] }}, listen: {{ endpoints: \
             [\"tls/127.0.0.1:0\"] }}, scouting: {{ multicast: {{ enabled: false }} }}, {} }}",
            tls(&dir.0)
        );
        std::fs::write(dir.0.join("session.json5"), session).unwrap();
        let router = Session::open(&Config::new().with_file(&router_file.to_string_lossy())).expect("the router");
        Some(Network { dir, endpoint, _router: router })
    }

    fn mark(&self, on: bool) {
        let mark = self.dir.0.join("enabled");
        if on {
            std::fs::write(mark, "").unwrap();
        } else {
            let _ = std::fs::remove_file(mark);
        }
    }
}

// A cromd of a domain of its own, with the security files of `dir`.
struct Daemon {
    shm: Dir,
    proc: Proc,
    // What it writes, read as it comes so that a full pipe never stops it.
    err: Arc<Mutex<String>>,
}

impl Daemon {
    fn start(security_dir: &Path, env: &[(&str, &str)]) -> Self {
        let shm = Dir(PathBuf::from("/dev/shm").join(unique("shm")));
        let mut c = Command::new(CROMD);
        c.env("ROS_DOMAIN_ID", "77")
            .env("CROM_SHM_DIR", &shm.0)
            .env("CROM_SECURITY_DIR", security_dir)
            .env_remove("ZENOH_SESSION_CONFIG_URI")
            .env_remove("CROM_ZENOH_ROUTER")
            .env_remove("RUST_LOG")
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        for (k, v) in env {
            c.env(k, v);
        }
        let mut child = c.spawn().expect("cromd");
        let err = Arc::new(Mutex::new(String::new()));
        // Zenoh writes its log on stdout, cromd on stderr: both kept, together.
        let pipes: [Box<dyn Read + Send>; 2] =
            [Box::new(child.stdout.take().unwrap()), Box::new(child.stderr.take().unwrap())];
        for mut pipe in pipes {
            let sink = err.clone();
            std::thread::spawn(move || {
                let mut chunk = [0u8; 4096];
                while let Ok(n @ 1..) = pipe.read(&mut chunk) {
                    sink.lock().unwrap().push_str(&String::from_utf8_lossy(&chunk[..n]));
                }
            });
        }
        Daemon { proc: Proc(child), shm, err }
    }

    // Without the colours Zenoh puts in its log.
    fn output(&self) -> String {
        let raw = self.err.lock().unwrap().clone();
        let mut out = String::with_capacity(raw.len());
        let mut chars = raw.chars();
        while let Some(c) = chars.next() {
            if c == '\u{1b}' {
                chars.by_ref().find(|c| c.is_ascii_alphabetic());
            } else {
                out.push(c);
            }
        }
        out
    }

    // Waits until it writes `what`, and gives all it wrote.
    fn wait_output(&self, what: &str) -> String {
        let deadline = Instant::now() + TIMEOUT;
        loop {
            let now = self.output();
            if now.contains(what) {
                return now;
            }
            assert!(Instant::now() < deadline, "cromd never wrote '{what}' ({}); it wrote: {now:?}", self.proc.state());
            std::thread::sleep(Duration::from_millis(50));
        }
    }

    // What it says of the network, read as the tools read it, in lines `key value`.
    fn network(&self) -> String {
        let text = std::fs::read_to_string(self.shm.0.join(".cromd.network")).unwrap_or_default();
        crom::daemon_state::NetworkStatus::decode(&text).map_or_else(String::new, |n| {
            let router = if n.reached { "reached" } else { "not reached" };
            let restart = n.restart.map(|r| format!("restart {r}\n")).unwrap_or_default();
            format!("router {router}\nat {}\nsecurity {}\n{restart}", n.at, n.security)
        })
    }

    fn wait_for(&self, what: &str) -> String {
        let deadline = Instant::now() + TIMEOUT;
        loop {
            let now = self.network();
            if now.contains(what) {
                return now;
            }
            assert!(
                Instant::now() < deadline,
                "cromd never said '{what}' ({}); it said: {now:?}; it wrote: {}",
                self.proc.state(),
                self.output()
            );
            std::thread::sleep(Duration::from_millis(50));
        }
    }
}

#[test]
fn with_security_on_cromd_reaches_a_secured_router_and_says_so() {
    let Some(net) = Network::start() else { return };
    net.mark(true);
    let d = Daemon::start(&net.dir.0, &[]);
    let said = d.wait_for("router reached");
    let file = net.dir.0.join("session.json5");
    assert!(said.contains(&format!("security on (crom security): {}", file.display())), "{said}");
    assert!(said.contains(&format!("at as {} says", file.display())), "{said}");

    // Turned off while it runs: it keeps what it has and says it takes the change at its next start.
    net.mark(false);
    let said = d.wait_for("restart off");
    assert!(said.contains("router reached"), "{said}");
    net.mark(true);
    let deadline = Instant::now() + TIMEOUT;
    while d.network().contains("restart") {
        assert!(Instant::now() < deadline, "the restart note did not go away when security came back");
        std::thread::sleep(Duration::from_millis(50));
    }
}

#[test]
fn with_security_off_cromd_does_not_reach_a_secured_router_and_says_so() {
    let Some(net) = Network::start() else { return };
    net.mark(false);
    let plain_router = net.endpoint.replace("tls/", "tcp/");
    let d = Daemon::start(&net.dir.0, &[("CROM_ZENOH_ROUTER", &plain_router)]);
    let said = d.wait_for("router not reached");
    assert!(said.contains("security off"), "{said}");
    assert!(said.contains(&format!("at {plain_router}")), "{said}");
    // It stays so.
    std::thread::sleep(Duration::from_secs(2));
    assert!(d.network().contains("router not reached"));
}

#[test]
fn the_variable_of_ros_2_nodes_wins_and_the_router_given_goes_over_the_file() {
    let Some(net) = Network::start() else { return };
    // The mark points at a file that does not work: the variable must be the one taken.
    net.mark(true);
    let theirs = net.dir.0.join("theirs.json5");
    std::fs::copy(net.dir.0.join("session.json5"), &theirs).unwrap();
    std::fs::write(net.dir.0.join("session.json5"), "{ broken").unwrap();
    let variable = format!("file://{}", theirs.display());
    let d = Daemon::start(&net.dir.0, &[("ZENOH_SESSION_CONFIG_URI", &variable)]);
    let said = d.wait_for("router reached");
    assert!(said.contains(&format!("security from ZENOH_SESSION_CONFIG_URI: {}", theirs.display())), "{said}");

    // The file connects somewhere else; CROM_ZENOH_ROUTER says where the router is.
    std::fs::write(&theirs, std::fs::read_to_string(&theirs).unwrap().replace(&net.endpoint, "tls/127.0.0.1:9"))
        .unwrap();
    let d = Daemon::start(
        &net.dir.0,
        &[("ZENOH_SESSION_CONFIG_URI", &theirs.to_string_lossy()), ("CROM_ZENOH_ROUTER", &net.endpoint)],
    );
    let said = d.wait_for("router reached");
    assert!(said.contains(&format!("at {}", net.endpoint)), "{said}");
}

#[test]
fn a_configuration_that_cannot_be_read_stops_cromd_with_its_name() {
    let dir = Dir(std::env::temp_dir().join(unique("bad")));
    std::fs::create_dir_all(&dir.0).unwrap();
    std::fs::write(dir.0.join("enabled"), "").unwrap();
    let mut d = Daemon::start(&dir.0, &[]);
    let deadline = Instant::now() + TIMEOUT;
    let status = loop {
        if let Some(s) = d.proc.0.try_wait().unwrap() {
            break s;
        }
        assert!(Instant::now() < deadline, "cromd went on without its configuration");
        std::thread::sleep(Duration::from_millis(50));
    };
    assert_eq!(status.code(), Some(1));
    d.wait_output(&dir.0.join("session.json5").display().to_string());
}

const NAME_NOTICE: &str = "Skipping name verification of TLS server";

#[test]
fn cromd_shows_zenohs_warnings_but_not_the_expected_notice_about_tls_names() {
    let Some(net) = Network::start() else { return };
    net.mark(true);

    // Secured and well: it reaches the router and says nothing about names.
    let d = Daemon::start(&net.dir.0, &[]);
    d.wait_for("router reached");
    let quiet = d.wait_output("cromd: router: reached the router");
    assert!(!quiet.contains(NAME_NOTICE), "{quiet}");
    assert!(!quiet.contains("cannot set up Zenoh's log"), "{quiet}");

    // A RUST_LOG of the user goes over the filter: there it is.
    let d = Daemon::start(&net.dir.0, &[("RUST_LOG", "warn")]);
    d.wait_for("router reached");
    d.wait_output(NAME_NOTICE);

    // Something wrong is not silent: a router that does not speak TLS gets Zenoh's warning.
    let plain = TcpListener::bind("127.0.0.1:0").unwrap();
    let plain_router = format!("tcp/{}", plain.local_addr().unwrap());
    drop(plain);
    let d = Daemon::start(&net.dir.0, &[("CROM_ZENOH_ROUTER", &plain_router)]);
    d.wait_for("router not reached");
    let said = d.wait_output(" WARN ");
    assert!(said.contains("zenoh"), "{said}");
    assert!(!said.contains(NAME_NOTICE), "{said}");

    // A RUST_LOG that cannot be read: Zenoh takes the filter, so the warning is still there.
    for bad in ["zenoh=nonsense[", "=", "warn,,=x"] {
        let d = Daemon::start(&net.dir.0, &[("RUST_LOG", bad), ("CROM_ZENOH_ROUTER", &plain_router)]);
        d.wait_for("router not reached");
        let said = d.wait_output(" WARN ");
        assert!(!said.contains(NAME_NOTICE), "{bad}: {said}");
    }
}

fn ros_executable(package: &str, name: &str) -> PathBuf {
    let mut prefixes = Vec::new();
    for var in ["AMENT_PREFIX_PATH", "CONDA_PREFIX"] {
        if let Some(v) = std::env::var_os(var) {
            prefixes.extend(std::env::split_paths(&v));
        }
    }
    prefixes
        .into_iter()
        .map(|p| p.join("lib").join(package).join(name))
        .find(|p| p.is_file())
        .unwrap_or_else(|| panic!("{package}/{name} not found: this test needs a ROS 2 environment"))
}

#[test]
#[ignore = "needs a ROS 2 environment with rmw_zenoh_cpp and demo_nodes_cpp"]
fn a_secured_rmw_zenohd_lets_in_the_nodes_with_certificates_and_nobody_else() {
    let Some(net) = Network::start() else { return };
    // The router of the test is not needed: rmw_zenohd takes its place, on another port.
    let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
    let endpoint = format!("tls/127.0.0.1:{port}");
    let router_file = net.dir.0.join("rmw_router.json5");
    std::fs::write(
        &router_file,
        format!(
            "{{ mode: \"router\", listen: {{ endpoints: [\"{endpoint}\"] }}, scouting: {{ multicast: {{ enabled: \
             false }} }}, {} }}",
            tls(&net.dir.0)
        ),
    )
    .unwrap();
    let session_file = net.dir.0.join("session.json5");
    let text = std::fs::read_to_string(&session_file).unwrap().replace(&net.endpoint, &endpoint);
    std::fs::write(&session_file, text).unwrap();
    net.mark(true);
    let ros = |program: PathBuf| {
        let mut c = Command::new(program);
        c.env("ROS_DOMAIN_ID", "77")
            .env("RMW_IMPLEMENTATION", "rmw_zenoh_cpp")
            .env("ROS_LOG_DIR", net.dir.0.join("log"))
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null());
        c
    };
    let _router = Proc(
        ros(ros_executable("rmw_zenoh_cpp", "rmw_zenohd"))
            .env("ZENOH_ROUTER_CONFIG_URI", &router_file)
            .spawn()
            .unwrap(),
    );
    let deadline = Instant::now() + TIMEOUT;
    while std::net::TcpStream::connect(("127.0.0.1", port)).is_err() {
        assert!(Instant::now() < deadline, "the router did not start");
        std::thread::sleep(Duration::from_millis(50));
    }
    let talker = |topic: &str, secured: bool| {
        let mut c = ros(ros_executable("demo_nodes_cpp", "talker"));
        c.args(["--ros-args", "-r", &format!("chatter:={topic}")]);
        if secured {
            c.env("ZENOH_SESSION_CONFIG_URI", &session_file);
        } else {
            c.env("ZENOH_CONFIG_OVERRIDE", format!("connect/endpoints=[\"tcp/127.0.0.1:{port}\"]"));
        }
        Proc(c.spawn().unwrap())
    };
    let _secured = talker("secured_chatter", true);
    let _plain = talker("plain_chatter", false);
    let d = Daemon::start(&net.dir.0, &[]);
    d.wait_for("router reached");

    let topics = |d: &Daemon| -> Vec<String> {
        crom_core::graph::GraphSnapshot::read(&d.shm.0)
            .ok()
            .flatten()
            .map(|g| g.entries.into_iter().map(|e| e.name).collect())
            .unwrap_or_default()
    };
    let deadline = Instant::now() + TIMEOUT;
    while !topics(&d).iter().any(|t| t == "/secured_chatter") {
        assert!(Instant::now() < deadline, "the node with a certificate was not seen: {:?}", topics(&d));
        std::thread::sleep(Duration::from_millis(100));
    }
    std::thread::sleep(Duration::from_secs(2));
    assert!(!topics(&d).iter().any(|t| t == "/plain_chatter"), "a node without a certificate got in");
}
