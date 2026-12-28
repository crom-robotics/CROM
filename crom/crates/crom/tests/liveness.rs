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

//! A writer that dies is seen gone by its readers (D-47): inside a step without a system
//! call, as found out between cycles or by the daemon as soon as it happens.

use crom::{Component, Domain, Options, Schedule, Value};
use crom_idl::MemorySource;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::{Duration, Instant};

const TEXT: &str = "t/msg/Text";

fn component(dir: &Path, name: &str) -> Component<MemorySource> {
    let mut s = MemorySource::new();
    s.insert(TEXT, "string data");
    Component::builder(name).domain(Domain::with_dir(7, dir).unwrap()).interfaces(s).build().unwrap()
}

// In a process of its own: writes /t once, then waits to be killed.
#[test]
fn writer_program() {
    let Ok(dir) = std::env::var("CROM_LIVENESS_WRITER") else { return };
    let mut c = component(Path::new(&dir), "writer");
    let mut out = c.connect_out_dyn("/t", TEXT, Options::default()).unwrap();
    out.set(&Value::Struct(vec![Value::String("hi".into())])).unwrap();
    std::thread::sleep(Duration::from_secs(60));
}

// In a process of its own: a writer of /t of another type, until killed.
#[test]
fn other_type_writer_program() {
    let Ok(dir) = std::env::var("CROM_LIVENESS_OTHER") else { return };
    let slot = crom_shm::slot_name("/t", &format!("{}-0", std::process::id())).unwrap();
    let mut w = crom_shm::Writer::create(Path::new(&dir), &slot, &[7; 32], crom_shm::WriterConfig::new(64, 4)).unwrap();
    w.set(b"other", 1).unwrap();
    w.announce();
    std::thread::sleep(Duration::from_secs(60));
}

struct Writer {
    child: std::process::Child,
    dir: PathBuf,
}

impl Writer {
    fn start(tag: &str) -> Self {
        let dir = PathBuf::from(format!("/dev/shm/crom-liveness-{}-{tag}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let child = Command::new(std::env::current_exe().unwrap())
            .args(["--exact", "writer_program", "--nocapture", "--test-threads", "1", "--quiet"])
            .env("CROM_LIVENESS_WRITER", &dir)
            .spawn()
            .unwrap();
        Writer { child, dir }
    }
}

impl Drop for Writer {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

// Runs cycles of 2 ms that read /t, kills the writer once a step sees it, and returns how
// long after that a step saw it gone. It is killed only once `ready` says so.
fn seen_gone_after(writer: &mut Writer, ready: impl Fn() -> bool) -> Duration {
    let mut c = component(&writer.dir, "reader");
    let mut input = c.connect_in_dyn("/t", TEXT, Options::default()).unwrap();
    let start = Instant::now();
    let mut killed: Option<Instant> = None;
    let mut gone = None;
    c.run(Schedule::every(Duration::from_millis(2)).handle_signals(false), &mut input, |ctx, input| {
        assert!(start.elapsed() < Duration::from_secs(20), "never seen gone");
        let writers = input.writers();
        match killed {
            None if writers == 1 && input.get()?.is_some() && ready() => {
                writer.child.kill().unwrap();
                writer.child.wait().unwrap();
                killed = Some(Instant::now());
            }
            Some(at) if writers == 0 => {
                assert!(!input.has_writer());
                gone = Some(at.elapsed());
                ctx.stop();
            }
            _ => {}
        }
        Ok(())
    })
    .unwrap();
    gone.unwrap()
}

// Whether the watcher of `dir` has in hand every process with a lifeline there.
fn in_hand(dir: &Path) -> bool {
    let Some(view) = crom_shm::lifeline::WatchView::open(dir) else { return false };
    let listed = crom_shm::lifeline::listed(dir);
    !listed.is_empty()
        && listed.iter().all(|&(pid, start)| {
            crom_shm::lifeline::Lifeline::open(dir, pid, start).is_some_and(|l| l.watched_by(view.watching()))
        })
}

// Verifies SR-6.
#[test]
fn without_the_daemon_a_dead_writer_is_seen_between_cycles() {
    let mut writer = Writer::start("alone");
    let after = seen_gone_after(&mut writer, || true);
    // Looked at every 100 ms, between cycles.
    assert!(after < Duration::from_millis(500), "{after:?}");
}

// Verifies SR-6.
#[test]
fn with_the_daemon_a_dead_writer_is_seen_at_once() {
    let mut writer = Writer::start("watched");
    let watcher = crom_shm::lifeline::Watcher::start(&writer.dir).unwrap();
    // Killed once the daemon has every process in hand: before, it is found as without it.
    let dir = writer.dir.clone();
    let after = seen_gone_after(&mut writer, || in_hand(&dir));
    // The kernel tells the daemon; the step sees it in the next cycles.
    assert!(after < Duration::from_millis(100), "{after:?}");
    drop(watcher);
}

#[test]
fn outside_cycles_a_dead_writer_is_seen_as_before() {
    let mut writer = Writer::start("outside");
    let mut c = component(&writer.dir, "reader");
    let mut input = c.connect_in_dyn("/t", TEXT, Options::default()).unwrap();
    let start = Instant::now();
    // Writers are found when the topic is read.
    while input.get().unwrap().is_none() || input.writers() != 1 {
        assert!(start.elapsed() < Duration::from_secs(20), "the writer never came");
        std::thread::sleep(Duration::from_millis(5));
    }
    writer.child.kill().unwrap();
    writer.child.wait().unwrap();
    let killed = Instant::now();
    while input.has_writer() {
        assert!(killed.elapsed() < Duration::from_secs(2), "never seen gone");
        std::thread::sleep(Duration::from_millis(5));
    }
}

// A writer of another type is a clash, looked at again while it stays; once it dies the clash
// goes with it, though its slot is still listed when it is looked at.
#[test]
fn a_writer_of_another_type_that_dies_is_no_clash_any_more() {
    let dir = PathBuf::from(format!("/dev/shm/crom-liveness-{}-other", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut c = component(&dir, "reader");
    let mut input = c.connect_in_dyn("/t", TEXT, Options::default()).unwrap();
    let child = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "other_type_writer_program", "--nocapture", "--test-threads", "1", "--quiet"])
        .env("CROM_LIVENESS_OTHER", &dir)
        .spawn()
        .unwrap();
    let mut writer = Writer { child, dir };
    let start = Instant::now();
    while input.get().is_ok() {
        assert!(start.elapsed() < Duration::from_secs(20), "the writer of another type never seen");
        std::thread::sleep(Duration::from_millis(5));
    }
    // Looked at again while it stays: still a clash.
    std::thread::sleep(Duration::from_millis(100));
    assert!(input.get().is_err());
    writer.child.kill().unwrap();
    writer.child.wait().unwrap();
    let killed = Instant::now();
    while input.get().is_err() {
        assert!(killed.elapsed() < Duration::from_secs(5), "still a clash after its writer died");
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(!input.has_writer());
}
