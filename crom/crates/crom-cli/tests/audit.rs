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

//! `crom audit` (Aud-36, D-140): who did what, as the commands that change a system write
//! it, in words and as JSON.

use std::path::PathBuf;
use std::process::Command;

struct Dir(PathBuf);

impl Dir {
    fn new(tag: &str) -> Self {
        let d = PathBuf::from(format!("/dev/shm/crom-audit-cli-{}-{tag}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        Dir(d)
    }

    // The crom command in this domain, on behalf of `actor` if given.
    fn crom(&self, args: &[&str], actor: Option<&str>) -> (bool, String) {
        let mut c = Command::new(env!("CARGO_BIN_EXE_crom"));
        c.args(args)
            .env("CROM_SHM_DIR", &self.0)
            .env("ROS_DOMAIN_ID", "58")
            .env("CROM_AUTOSTART", "0")
            .env_remove("CROM_ACTOR");
        if let Some(a) = actor {
            c.env("CROM_ACTOR", a);
        }
        let out = c.output().unwrap();
        (
            out.status.success(),
            format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr)),
        )
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

// Verifies SR-47.
#[test]
fn the_commands_that_change_a_system_say_who_did_it_and_crom_audit_shows_it() {
    let d = Dir::new("cmds");
    // Nothing done yet.
    let (ok, said) = d.crom(&["audit"], None);
    assert!(ok && said.contains("nothing was changed in this domain"), "{said}");
    // On behalf of somebody, and by itself; one refused.
    assert!(d.crom(&["blackbox", "on"], Some("crom-web:alice")).0);
    assert!(d.crom(&["blackbox", "off"], None).0);
    let (refused, _) = d.crom(&["blackbox", "mark", "lost"], None);
    assert!(!refused, "marking a box that is off is refused");
    let (ok, said) = d.crom(&["audit"], None);
    assert!(ok, "{said}");
    let lines: Vec<&str> = said.lines().collect();
    assert_eq!(lines.len(), 3, "{said}");
    assert!(
        lines[0].contains("blackbox this domain (on): made; by crom (pid ")
            && lines[0].ends_with(" for crom-web:alice")
    );
    assert!(lines[1].contains("blackbox this domain (off): made; by crom (pid ") && !lines[1].contains(" for "));
    assert!(lines[2].contains("(mark: lost): refused: the black box is off"), "{said}");
    // As JSON, with every field.
    let (ok, json) = d.crom(&["audit", "--json"], None);
    assert!(ok, "{json}");
    for field in [
        "\"version\":",
        "\"entries\":",
        "\"op\":\"blackbox\"",
        "\"detail\":\"on\"",
        "\"actor\":\"crom-web:alice\"",
        "\"actor\":null",
    ] {
        assert!(json.contains(field), "{field} in {json}");
    }
    // Only the last moments: what was done long ago is left out.
    std::thread::sleep(std::time::Duration::from_millis(1100));
    let (ok, said) = d.crom(&["audit", "--since", "1s"], None);
    assert!(ok && said.contains("nothing was changed"), "{said}");
}
