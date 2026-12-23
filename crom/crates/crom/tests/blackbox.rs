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

//! The black box in the components (D-109): off unless declared, and what the core tells
//! (crate::report) goes in when it is on.

use crom::blackbox::{Entry, Kind};
use crom::{Begin, Component, Cycle, Domain, Level, Schedule};
use std::path::{Path, PathBuf};
use std::time::Duration;

struct Dir(PathBuf);

impl Dir {
    fn new(tag: &str) -> Dir {
        let d = PathBuf::from(format!("/dev/shm/crom-box-{}-{tag}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        Dir(d)
    }

    fn on(self) -> Dir {
        std::fs::write(crom::Domain::file_in(&self.0, crom::Domain::blackbox_settings), "ring\t262144\n").unwrap();
        self
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn component(dir: &Path, name: &str) -> Component {
    Component::builder(name).domain(Domain::with_dir(7, dir).unwrap()).build().unwrap()
}

// Everything in the ring of `dir`, in order.
fn entries(dir: &Path) -> Vec<Entry> {
    let ring = crom_shm::blackbox::BoxRing::open(dir, 0).unwrap();
    let mut out = Vec::new();
    let mut pos = 0;
    while let crom_shm::boxring::Read::Good(record, next) = ring.read(pos) {
        out.push(Entry::of(&record));
        pos = next;
    }
    out
}

#[test]
fn off_unless_declared_nothing_is_made() {
    let dir = Dir::new("off");
    let mut c = component(&dir.0, "quiet");
    let mut log = c.logger();
    log.set_console(false);
    log.error("this goes nowhere but the log");
    assert!(!dir.0.join("blackbox").exists(), "a black box nobody declared");
}

#[test]
fn a_logger_keeps_warnings_and_worse_not_the_rest() {
    let dir = Dir::new("log").on();
    let mut c = component(&dir.0, "talker");
    let mut log = c.logger();
    log.set_console(false);
    log.set_level(Level::Debug);
    for (level, text) in
        [(Level::Debug, "d"), (Level::Info, "i"), (Level::Warn, "w"), (Level::Error, "e"), (Level::Fatal, "f")]
    {
        log.log(level, text);
    }
    // A text with a tab and one too long for a line: kept, cut where a character ends.
    log.warn(&format!("a\tb {}", "ñ".repeat(2000)));
    let kept: Vec<_> = entries(&dir.0).into_iter().filter(|e| e.kind == Some(Kind::Log)).collect();
    let said: Vec<_> = kept.iter().take(3).map(|e| (e.level, e.source.as_str(), e.text.as_str())).collect();
    assert_eq!(said, [(Level::Warn, "talker", "w"), (Level::Error, "talker", "e"), (Level::Fatal, "talker", "f")]);
    assert_eq!(kept.len(), 4);
    let long = &kept[3];
    assert!(long.text.starts_with("a\tb ñ") && long.text.len() < 1024, "{} bytes", long.text.len());
    assert!(kept.iter().all(|e| e.pid == std::process::id() && e.wall_ns > 0 && e.mono_ns > 0));
}

#[test]
fn a_component_with_more_ports_than_its_page_holds_says_so_once() {
    let dir = Dir::new("ports").on();
    let mut types = crom_idl::MemorySource::new();
    types.insert("t/msg/N", "int64 n");
    let mut c =
        Component::builder("hub").domain(Domain::with_dir(7, &dir.0).unwrap()).interfaces(types).build().unwrap();
    let fits = crom_shm::control::MAX_CONTROL_PORTS;
    let mut all = Vec::new();
    for i in 0..fits + 3 {
        all.push(c.connect_in_dyn(&format!("/t{i}"), "t/msg/N", crom::Options::default()).unwrap());
        assert_eq!(entries(&dir.0).iter().filter(|e| e.source == "/hub").count(), usize::from(i >= fits), "at {i}");
    }
    let said = entries(&dir.0).into_iter().find(|e| e.source == "/hub").unwrap();
    assert_eq!((said.level, said.kind), (Level::Warn, Some(Kind::Log)));
    assert!(said.text.starts_with(&format!("/t{fits} and what is declared after it")), "{}", said.text);
}

#[test]
fn late_cycles_are_kept_with_their_component() {
    let dir = Dir::new("late").on();
    let c = component(&dir.0, "slow");
    let schedule = Schedule::every(Duration::from_millis(2)).handle_signals(false);
    let mut cycle = Cycle::for_component(&c, schedule).unwrap();
    for _ in 0..5 {
        match cycle.begin(&mut ()).unwrap() {
            Begin::Step(_) => {
                std::thread::sleep(Duration::from_millis(6));
                cycle.end(&mut ());
            }
            other => panic!("unexpected {other:?}"),
        }
    }
    drop(cycle);
    let late: Vec<_> = entries(&dir.0).into_iter().filter(|e| e.kind == Some(Kind::Late)).collect();
    assert!(!late.is_empty(), "late cycles not kept");
    assert_eq!((late[0].level, late[0].source.as_str()), (Level::Warn, "/slow"));
    assert!(late[0].text.contains("over their deadline"), "{}", late[0].text);
    // The transitions that took it to work, kept too.
    let made: Vec<String> =
        entries(&dir.0).into_iter().filter(|e| e.kind == Some(Kind::Lifecycle)).map(|e| e.text).collect();
    assert_eq!(made, ["configure: unconfigured -> inactive", "activate: inactive -> active"], "{made:?}");
}

#[test]
fn several_processes_share_one_ring_of_the_domain() {
    let dir = Dir::new("shared").on();
    let mut a = component(&dir.0, "a");
    let mut b = component(&dir.0, "b");
    let (mut la, mut lb) = (a.logger(), b.logger());
    la.set_console(false);
    lb.set_console(false);
    let threads: Vec<_> = [(la, "a"), (lb, "b")]
        .into_iter()
        .map(|(mut log, who)| {
            std::thread::spawn(move || {
                for n in 0..500 {
                    log.warn(&format!("{who} {n}"));
                }
            })
        })
        .collect();
    for t in threads {
        t.join().unwrap();
    }
    let kept = entries(&dir.0);
    for who in ["a", "b"] {
        let mine: Vec<u32> = kept.iter().filter(|e| e.source == who).map(|e| e.text[2..].parse().unwrap()).collect();
        assert_eq!(mine, (0..500).collect::<Vec<_>>(), "{who}: lost or out of order");
    }
}
