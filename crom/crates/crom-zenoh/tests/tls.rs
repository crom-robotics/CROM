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

//! A session that starts from a configuration file: mutual TLS, as a secured ROS 2 system
//! has it. Certificates are made with openssl; without it, the test says so and passes.

#![cfg(feature = "zenohc")]

use crom_zenoh::session::{Config, Session, SessionError};
use std::net::TcpListener;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::mpsc::channel;
use std::time::Duration;

struct Dir(PathBuf);

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn openssl(dir: &Path, args: &[&str]) -> bool {
    Command::new("openssl").current_dir(dir).args(args).output().is_ok_and(|o| o.status.success())
}

// A certificate authority and, signed by it, the certificate of a machine.
fn certificates(dir: &Path) -> bool {
    let ca = openssl(
        dir,
        &[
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
            "2",
            "-subj",
            "/CN=crom test ca",
        ],
    );
    let ext = "subjectAltName=DNS:localhost,IP:127.0.0.1";
    std::fs::write(dir.join("ext.cnf"), ext).unwrap();
    let machine = |name: &str| {
        openssl(
            dir,
            &[
                "req",
                "-newkey",
                "ec",
                "-pkeyopt",
                "ec_paramgen_curve:P-256",
                "-nodes",
                "-keyout",
                &format!("{name}.key"),
                "-out",
                &format!("{name}.csr"),
                "-subj",
                &format!("/CN={name}"),
            ],
        ) && openssl(
            dir,
            &[
                "x509",
                "-req",
                "-in",
                &format!("{name}.csr"),
                "-CA",
                "ca.pem",
                "-CAkey",
                "ca.key",
                "-CAcreateserial",
                "-out",
                &format!("{name}.pem"),
                "-days",
                "2",
                "-extfile",
                "ext.cnf",
            ],
        )
    };
    ca && machine("server") && machine("client")
}

fn tls_config(dir: &Path, name: &str, mode: &str, endpoint: &str, with_certificate: bool) -> PathBuf {
    let side = if mode == "listen" { "listen" } else { "connect" };
    let mine = if with_certificate {
        format!("{side}_private_key: \"{d}/{name}.key\", {side}_certificate: \"{d}/{name}.pem\",", d = dir.display())
    } else {
        String::new()
    };
    let text = format!(
        "{{\n  mode: \"peer\",\n  {mode}: {{ endpoints: [\"{endpoint}\"] }},\n  scouting: {{ multicast: {{ enabled: false }} }},\n  \
         transport: {{ link: {{ tls: {{ root_ca_certificate: \"{d}/ca.pem\", {mine} enable_mtls: true }} }} }}\n}}\n",
        d = dir.display()
    );
    let path = dir.join(format!("{name}-{with_certificate}.json5"));
    std::fs::write(&path, text).unwrap();
    path
}

#[test]
fn a_session_with_mutual_tls_from_a_configuration_file() {
    let dir = Dir(std::env::temp_dir().join(format!("crom-tls-{}", std::process::id())));
    std::fs::create_dir_all(&dir.0).unwrap();
    if !certificates(&dir.0) {
        eprintln!("no openssl here, or it cannot make certificates: not tried");
        return;
    }
    let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
    let endpoint = format!("tls/localhost:{port}");
    let server = tls_config(&dir.0, "server", "listen", &endpoint, true);
    let a = Session::open(&Config::new().with_file(server.to_str().unwrap())).expect("the listening side");
    let (tx, rx) = channel();
    let tx = std::sync::Mutex::new(tx);
    let _sub = a
        .declare_subscriber("secure/**", move |s| {
            let _ = tx.lock().unwrap().send(s.payload.to_vec());
        })
        .unwrap();

    // With its certificate, signed by the same authority: in.
    let client = tls_config(&dir.0, "client", "connect", &endpoint, true);
    let b = Session::open(&Config::new().with_file(client.to_str().unwrap())).expect("the connecting side");
    let publisher = b.declare_publisher("secure/data").unwrap();
    let got = (0..100).find_map(|_| {
        publisher.put(b"hello", None).unwrap();
        rx.recv_timeout(Duration::from_millis(100)).ok()
    });
    assert_eq!(got.as_deref(), Some(&b"hello"[..]), "data over mutual TLS");

    // Without one: whether it opens or not, nothing of it arrives.
    while rx.try_recv().is_ok() {}
    let stranger = tls_config(&dir.0, "stranger", "connect", &endpoint, false);
    if let Ok(c) = Session::open(&Config::new().with_file(stranger.to_str().unwrap())) {
        let p = c.declare_publisher("secure/data").unwrap();
        for _ in 0..20 {
            p.put(b"intruder", None).unwrap();
            std::thread::sleep(Duration::from_millis(50));
        }
        let leaked: Vec<Vec<u8>> = rx.try_iter().filter(|v| v == b"intruder").collect();
        assert!(leaked.is_empty(), "a session without a certificate got through");
    }

    // The entries still apply over the file, and a file that is not there says so.
    let err = Session::open(&Config::new().with_file("/nonexistent/zenoh.json5")).err().unwrap();
    assert!(matches!(err, SessionError::ConfigFile(_)), "{err:?}");
    assert!(err.to_string().contains("/nonexistent/zenoh.json5"));
    std::fs::write(dir.0.join("bad.json5"), "{ this is not json").unwrap();
    let bad = Session::open(&Config::new().with_file(dir.0.join("bad.json5").to_str().unwrap()));
    assert!(matches!(bad, Err(SessionError::ConfigFile(_))));
}
