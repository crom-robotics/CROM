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

//! A running cromd follows the tables of its domain as they change: kept, said when one
//! does not read (once, and left as it was), let go when it is taken away. And the clock
//! it was told to keep.

use crom::DomainTable;
use crom_core::domain::Domain;
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};

const CROMD: &str = env!("CARGO_BIN_EXE_cromd");

struct Daemon {
    dir: PathBuf,
    domain: Domain,
    child: Child,
}

impl Daemon {
    fn start(id: u32, args: &[&str]) -> Self {
        let dir = PathBuf::from(format!("/dev/shm/cromd-tables-{}-{id}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let domain = Domain::with_dir(id, dir.join("shm")).unwrap();
        let said = std::fs::File::create(dir.join("said")).unwrap();
        let child = Command::new(CROMD)
            .args(args)
            .env("ROS_DOMAIN_ID", id.to_string())
            .env("CROM_SHM_DIR", dir.join("shm"))
            .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
            .env("CROM_SECURITY_DIR", dir.join("no-security"))
            .env("HOME", &dir)
            .env_remove("ZENOH_SESSION_CONFIG_URI")
            .env_remove("NOTIFY_SOCKET")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(said)
            .spawn()
            .unwrap();
        Daemon { dir, domain, child }
    }

    fn said(&self) -> String {
        std::fs::read_to_string(self.dir.join("said")).unwrap_or_default()
    }

    // Waits until it has said `text` `times` times; what it said.
    fn says(&self, text: &str, times: usize) -> String {
        let deadline = Instant::now() + Duration::from_secs(20);
        loop {
            let said = self.said();
            if said.matches(text).count() >= times {
                return said;
            }
            assert!(Instant::now() < deadline, "cromd did not say '{text}' ({times}):\n{said}");
            std::thread::sleep(Duration::from_millis(50));
        }
    }
}

impl Drop for Daemon {
    fn drop(&mut self) {
        let _ = Command::new("kill").args(["-TERM", &self.child.id().to_string()]).status();
        let deadline = Instant::now() + Duration::from_secs(10);
        while self.child.try_wait().ok().flatten().is_none() && Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(20));
        }
        let _ = self.child.kill();
        let _ = self.child.wait();
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn write(path: PathBuf, text: &str) {
    std::fs::create_dir_all(path.parent().unwrap()).unwrap();
    std::fs::write(path, text).unwrap();
}

#[test]
fn the_modes_are_kept_said_when_they_do_not_read_and_let_go() {
    let d = Daemon::start(61, &[]);
    d.says("cromd: ", 1);
    let path = crom::modes::Table::path(&d.domain);
    write(path.clone(), "not a table of modes\n");
    let said = d.says(": left as they were", 1);
    assert!(said.contains("modes"), "{said}");
    // A table that does not read is said once, however long it stays so.
    write(path.clone(), "mode\tnominal\nmode\tsafe_stop\n");
    d.says("(none) -> nominal (start): reached", 1);
    write(path.clone(), "not a table of modes\n");
    d.says(": left as they were", 2);
    write(path.clone(), "mode\tnominal\nmode\tsafe_stop\n");
    std::fs::remove_file(&path).unwrap();
    let said = d.says("no table any more: the components are left as they are", 1);
    assert_eq!(said.matches(": left as they were").count(), 2, "{said}");
}

#[test]
fn the_restarts_are_kept_said_when_they_do_not_read_and_let_go() {
    let d = Daemon::start(62, &[]);
    d.says("cromd: ", 1);
    let path = crom::supervise::Table::path(&d.domain);
    write(path.clone(), "not a table of restarts\n");
    d.says(": left as it was", 1);
    let policy = crom::supervise::Policy { max: 3, within: Duration::from_secs(60), grace: Duration::from_secs(5) };
    let table = crom::supervise::Table { components: [("/pilot".to_string(), policy)].into() };
    write(path.clone(), &table.encode());
    // Kept: what it says of each component it looks after names the one of the table.
    let deadline = Instant::now() + Duration::from_secs(20);
    let told = crom::supervise::Said::path(&d.domain);
    while !std::fs::read_to_string(&told).unwrap_or_default().contains("/pilot") {
        assert!(Instant::now() < deadline, "the restarts of /pilot are not looked after: {}", d.said());
        std::thread::sleep(Duration::from_millis(50));
    }
    std::fs::remove_file(&path).unwrap();
    let said = d.says("no table any more: what falls stays down", 1);
    assert_eq!(said.matches(": left as it was").count(), 1, "{said}");
}

#[test]
fn a_clock_pinned_to_the_system_is_said() {
    let d = Daemon::start(63, &["--clock", "system"]);
    d.says("pinned to the system's", 1);
}

// Verifies SR-47.
#[test]
fn the_record_of_who_did_what_is_kept_on_disk_and_outlives_the_ring() {
    let d = Daemon::start(64, &[]);
    d.says("cromd: ", 1);
    for n in 0..3 {
        crom::audit::note(&d.domain, "parameter", "/pilot", &format!("max_speed:={n}"), "made", "a test");
    }
    // A domain in a directory of its own keeps its record in it.
    let kept = crom::audit::dir(&d.domain);
    assert!(kept.starts_with(d.domain.shm_dir()), "{kept:?}");
    let deadline = Instant::now() + Duration::from_secs(10);
    while crom::blackbox::disk::read_all(&kept).len() < 3 {
        assert!(Instant::now() < deadline, "not kept on disk: {:?}", std::fs::read_dir(&kept).map(|d| d.count()));
        std::thread::sleep(Duration::from_millis(20));
    }
    // Read once: from the disk, and from the ring only what is not there.
    let all = crom::audit::entries(&d.domain);
    assert_eq!(
        all.iter().map(|e| e.detail.as_str()).collect::<Vec<_>>(),
        ["max_speed:=0", "max_speed:=1", "max_speed:=2"]
    );
    // The ring gone (the memory of the machine started again): what was done stays.
    std::fs::remove_file(d.domain.shm_dir().join(crom_shm::names::AUDIT)).unwrap();
    assert_eq!(crom::audit::entries(&d.domain).len(), 3);
}
